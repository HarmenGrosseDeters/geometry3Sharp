using g3;

namespace PrintPrep.Core.Probes;

/// <summary>Result of the independent maximum inscribed radius measurement of a closed mesh.</summary>
public sealed record InscribedRadius(
    double Diagonal,
    double LowerBound,
    double GridMax,
    double GridCell,
    double UpperBound);

/// <summary>
/// Step 0 of #3126. Measures the largest distance from the surface of any interior point (the maximum inscribed
/// radius r), independently of MeshOffset: the inward offset by t leaves something iff r &gt; t.
/// LowerBound is attained: a point inside the mesh (parity test) whose exact distance to the mesh is LowerBound.
/// UpperBound = largest sampled inside distance on a signed distance grid + the half cell diagonal (distance is 1-Lipschitz).
/// </summary>
public static class InscribedRadiusProbe
{
    public static InscribedRadius Measure(DMesh3 mesh, double cell, int seed = 1)
    {
        var tree = new DMeshAABBTree3(mesh, true);
        AxisAlignedBox3d box = mesh.CachedBounds;
        double diag = box.DiagonalLength;

        var sdf = new MeshSignedDistanceGrid(mesh, cell, tree)
        {
            ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid,
            ComputeSigns = true,
            UseParallel = true,
            InsideMode = MeshSignedDistanceGrid.InsideModes.ParityCount
        };
        sdf.Compute();
        Vector3i dim = sdf.Dimensions;
        var cand = new List<(double d, Vector3d p)>();
        double gridMax = 0;
        for (int k = 0; k < dim.z; k++)
        for (int j = 0; j < dim.y; j++)
        for (int i = 0; i < dim.x; i++)
        {
            double v = -sdf[i, j, k];
            if (v > gridMax) gridMax = v;
            if (v > 0)
                cand.Add((v, (Vector3d)sdf.CellCenter(i, j, k)));
        }
        // refine: hill climb from the best grid nodes with exact distances; the parity test decides inside
        var rng = new Random(seed);
        double Dist(Vector3d p)
        {
            int tid = tree.FindNearestTriangle(p, out double d2);
            return Math.Sqrt(d2);
        }
        double lo = 0;
        foreach (var (d0, p0) in cand.OrderByDescending(c => c.d).Take(40))
        {
            Vector3d p = p0;
            double best = Dist(p);
            if (!tree.IsInside(p)) continue;
            double step = cell;
            for (int it = 0; it < 400 && step > cell * 1e-3; it++)
            {
                bool moved = false;
                for (int tr = 0; tr < 12; tr++)
                {
                    Vector3d dir = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                    Vector3d q = p + dir * step;
                    if (!tree.IsInside(q)) continue;
                    double dq = Dist(q);
                    if (dq > best) { best = dq; p = q; moved = true; }
                }
                if (!moved) step *= 0.6;
            }
            if (best > lo) lo = best;
        }
        double half = 0.5 * Math.Sqrt(3) * sdf.CellSize;
        return new InscribedRadius(diag, lo, gridMax, sdf.CellSize, gridMax + half);
    }
}
