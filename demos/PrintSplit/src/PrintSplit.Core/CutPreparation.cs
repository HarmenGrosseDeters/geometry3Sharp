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

        (Vector3d u0, Vector3d u1, Vector3d u2, Vector3d extents) = PieceOrientation.ComputeCutFrame(solid);
        // The box fit is a principal axis fit and can lie some degrees off the faces; a cut would then slice them.
        if (TryFaceFrame(solid, extents.x * extents.y * extents.z, out Vector3d f0, out Vector3d f1, out Vector3d f2))
            (u0, u1, u2) = (f0, f1, f2);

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

    /// <summary>
    /// The frame that follows the model's flat faces, instead of the fitted one. A frame's score is the surface along its
    /// axes; it needs a fifth of the whole and a box at most 5 % larger than the fitted one. Tried are the frames of each
    /// of the eight directions with the most area together with the largest one square to it (not only the largest: a
    /// ramp's slope is its largest face, but its legs hold more). The file's axes win unless a frame has clearly more:
    /// 2 % of the surface, and 15 % of what lies along none of the file's axes (a few facets of a round part are not
    /// enough to turn it).
    /// </summary>
    static bool TryFaceFrame(DMesh3 mesh, double fittedVolume, out Vector3d u0, out Vector3d u1, out Vector3d u2)
    {
        u0 = Vector3d.AxisX;
        u1 = Vector3d.AxisY;
        u2 = Vector3d.AxisZ;
        // Summed area vectors of triangles by direction, either sign.
        var directions = new Dictionary<(int, int, int), Vector3d>();
        double total = 0;
        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a);
            Vector3d n = (mesh.GetVertex(t.b) - a).Cross(mesh.GetVertex(t.c) - a);
            double length = n.Length;
            if (!(length > 0))
                continue;
            total += length;
            Vector3d d = n / length;
            if (d.x + 1e-3 * d.y + 1e-6 * d.z < 0)
            {
                d = -d;
                n = -n;
            }
            var key = ((int)Math.Round(500 * d.x), (int)Math.Round(500 * d.y), (int)Math.Round(500 * d.z));
            directions[key] = directions.TryGetValue(key, out Vector3d sum) ? sum + n : n;
        }
        if (directions.Count == 0)
            return false;

        var largest = directions.OrderByDescending(p => p.Value.LengthSquared).ThenBy(p => p.Key).Select(p => p.Value).ToList();
        // Faces along the file's axes, up to the rounding of a float file.
        double fileAligned = largest.Where(v => v.Normalized.MaxAbs > 1 - 1e-8).Sum(v => v.Length);

        Vector3d[]? best = null;
        double[] bestExtent = [];
        double bestAligned = 0;
        foreach (Vector3d face in largest.Take(8))
        {
            Vector3d first = face.Normalized;
            Vector3d second = largest.Select(v => v.Normalized).FirstOrDefault(v => Math.Abs(v.Dot(first)) < 0.02);
            if (second == Vector3d.Zero)
                continue;
            second = (second - second.Dot(first) * first).Normalized;
            Vector3d[] axes = [first, second, first.Cross(second).Normalized];
            double aligned = largest.Where(v => axes.Any(x => Math.Abs(v.Normalized.Dot(x)) > 0.99996)).Sum(v => v.Length);
            if (!(aligned >= 0.2 * total && aligned > bestAligned + 1e-9 * total))
                continue;
            double[] extent = axes.Select(x => mesh.VertexIndices().Max(v => mesh.GetVertex(v).Dot(x)) - mesh.VertexIndices().Min(v => mesh.GetVertex(v).Dot(x))).ToArray();
            if (extent[0] * extent[1] * extent[2] <= 1.05 * fittedVolume)
                (best, bestExtent, bestAligned) = (axes, extent, aligned);
        }

        double more = bestAligned - fileAligned;
        if (best != null && more > 0.02 * total && more > 0.15 * (total - fileAligned))
        {
            // Longest first, each axis pointing to its positive side, right-handed.
            int[] order = [.. Enumerable.Range(0, 3).OrderByDescending(i => bestExtent[i])];
            u0 = Positive(best[order[0]]);
            u1 = Positive(best[order[1]]);
            u2 = u0.Cross(u1).Normalized;
            return true;
        }

        AxisAlignedBox3d box = mesh.GetBounds();
        return fileAligned >= 0.2 * total && box.Width * box.Height * box.Depth <= 1.05 * fittedVolume;

        static Vector3d Positive(Vector3d v)
        {
            double main = Math.Abs(v.x) >= Math.Abs(v.y) && Math.Abs(v.x) >= Math.Abs(v.z) ? v.x
                : Math.Abs(v.y) >= Math.Abs(v.z) ? v.y : v.z;
            return main < 0 ? -v : v;
        }
    }
}
