using g3;

namespace PrintPrep.Core.Checks;

/// <summary>
/// How much of the input that can be seen from outside is in the result? A cross-check of the shape limits (#3248) that uses no
/// triangle direction and no winding number, so a part that is inside out cannot hide a loss. A point counts as visible if one of
/// 64 fixed directions leaves the input from it; the inside of an open part seen through its hole counts too.
/// </summary>
public static class VisibleSurface
{
    private const int Samples = 20000, Directions = 64;

    /// <summary>Per tolerance the share of the visible input within it of the result; NaN if nothing is visible.</summary>
    public static double[] Kept(DMesh3 input, DMesh3 result, double[] tolerances)
    {
        int[] tids = input.TriangleIndices().ToArray();
        double total = tids.Sum(input.GetTriArea), diag = input.GetBounds().DiagonalLength, most = tolerances.Max();
        if (!(total > 0)) return tolerances.Select(_ => double.NaN).ToArray();
        var rnd = new Random(1);
        var points = new Vector3d[Samples];
        int at = 0;
        double sum = input.GetTriArea(tids[0]);
        for (int i = 0; i < Samples; i++)
        {
            double target = (i + rnd.NextDouble()) / Samples * total;
            while (sum < target && at + 1 < tids.Length) sum += input.GetTriArea(tids[++at]);
            double u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
            points[i] = (1 - u) * input.GetTriVertex(tids[at], 0) + u * (1 - v) * input.GetTriVertex(tids[at], 1) + u * v * input.GetTriVertex(tids[at], 2);
        }
        // directions spread evenly over the sphere (Fibonacci lattice)
        var dirs = new Vector3d[Directions];
        for (int k = 0; k < Directions; k++)
        {
            double z = 1 - (2 * k + 1.0) / Directions, r = Math.Sqrt(1 - z * z), a = k * Math.PI * (3 - Math.Sqrt(5));
            dirs[k] = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
        }
        var inputTree = new DMeshAABBTree3(input, true);
        var resultTree = new DMeshAABBTree3(result, true);
        var distance = new double[Samples];   // -1: not visible
        Parallel.For(0, Samples, i =>
        {
            Vector3d p = points[i];
            distance[i] = -1;
            if (!dirs.Any(d => inputTree.FindNearestHitTriangle(new Ray3d(p + 1e-6 * diag * d, d)) == DMesh3.InvalidID)) return;
            distance[i] = resultTree.FindNearestTriangle(p, out double squared, most * 1.001) == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(squared);
        });
        double visible = distance.Count(d => d >= 0);
        return tolerances.Select(tol => distance.Count(d => d >= 0 && d <= tol) / visible).ToArray();
    }
}
