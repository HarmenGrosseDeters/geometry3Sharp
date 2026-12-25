using g3;
using gs;

namespace PrintSplit.Core;

/// <summary>
/// The one frame of all cuts: a point v of the repaired model is (v·X, v·Y, v·Z) in the frame the pieces are cut in.
/// </summary>
public readonly record struct CutFrame(Vector3d X, Vector3d Y, Vector3d Z)
{
    public static readonly CutFrame File = new(Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ);

    public Vector3d Apply(Vector3d v) => new(v.Dot(X), v.Dot(Y), v.Dot(Z));
}

public sealed record PreparedSolid(
    DMesh3 Mesh,
    CutFrame Frame,
    IReadOnlyList<DMesh3> LeftOutSpecks,
    IReadOnlyList<string> Warnings);

/// <summary>
/// Between repair and cutting: leave out specks that cannot be printed, then turn the solid once so that every cut is
/// across a coordinate axis. SolidPlaneCut gives both halves the same cut face; corners on an oblique plane are rounded
/// at every cut, so oblique cuts made one after the other do not fit (CutSolidByPlanesExample, #3922).
/// </summary>
public static class CutPreparation
{
    public static PreparedSolid Prepare(DMesh3 repaired, SplitOptions options)
    {
        var warnings = new List<string>();
        DMesh3 solid = LeaveOutSpecks(repaired, options.MinWall, out List<DMesh3> specks);
        if (specks.Count > 0)
        {
            double volume = specks.Sum(s => MeshMeasurements.VolumeArea(s, s.TriangleIndices(), s.GetVertex).x);
            double size = specks.Max(s => s.GetBounds().DiagonalLength);
            warnings.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"Left out {specks.Count} speck(s) too small to print (largest {size:G3} mm across, {volume:G3} mm^3 in total)."));
        }

        (Vector3d u0, Vector3d u1, Vector3d u2, _) = PieceOrientation.ComputeCutFrame(solid);
        // A frame of coordinate axes would only rename the axes: keep the file's then.
        if (IsAxis(u0) && IsAxis(u1) && IsAxis(u2))
            return new PreparedSolid(solid, CutFrame.File, specks, warnings);

        var frame = new CutFrame(u0, u1, u2);
        var turned = new DMesh3(solid, bCompact: true);
        foreach (int vid in turned.VertexIndices())
            turned.SetVertex(vid, frame.Apply(turned.GetVertex(vid)));

        // Turning rounds every corner once; a nearly degenerate triangle can fold. Then the file's axes are used.
        string reason = MeshRobustRepair.NotCleanReason(turned);
        if (reason != "")
        {
            warnings.Add($"Cuts are made across the axes of the file: turned into its own frame the model is not clean ({reason}).");
            return new PreparedSolid(solid, CutFrame.File, specks, warnings);
        }
        return new PreparedSolid(turned, frame, specks, warnings);
    }

    /// <summary>
    /// A speck is a separate solid, not the largest one, whose mean thickness (2 V / A) is below the minimum wall and
    /// whose diagonal is below ten minimum walls. Larger thin parts stay: they are visible, the report shows them.
    /// </summary>
    static DMesh3 LeaveOutSpecks(DMesh3 mesh, double minWall, out List<DMesh3> specks)
    {
        specks = new List<DMesh3>();
        var parts = new MeshConnectedComponents(mesh);
        parts.FindConnectedT();
        if (parts.Count <= 1)
            return mesh;

        var solids = new List<(DMesh3 mesh, int[] triangles, double volume, double area)>();
        var keep = new List<int>(mesh.TriangleCount);
        foreach (MeshConnectedComponents.Component part in parts)
        {
            DMesh3 sub = CutPlanner.ExtractSubmesh(mesh, part.Indices);
            Vector2d va = MeshMeasurements.VolumeArea(sub, sub.TriangleIndices(), sub.GetVertex);
            if (va.x > 0)
                solids.Add((sub, part.Indices, va.x, va.y));
            else
                keep.AddRange(part.Indices);      // the wall of a hollow space
        }

        double largest = solids.Count > 0 ? solids.Max(s => s.volume) : 0;
        foreach (var s in solids)
        {
            bool speck = s.volume < largest && 2 * s.volume / s.area < minWall && s.mesh.GetBounds().DiagonalLength < 10 * minWall;
            if (speck)
                specks.Add(s.mesh);
            else
                keep.AddRange(s.triangles);
        }
        if (specks.Count == 0)
            return mesh;
        keep.Sort();
        return CutPlanner.ExtractSubmesh(mesh, keep);
    }

    static bool IsAxis(Vector3d u) => u.MaxAbs >= 1 - 1e-12;
}
