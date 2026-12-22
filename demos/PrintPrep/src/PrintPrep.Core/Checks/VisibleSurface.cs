using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// How much of the input that can be seen from outside is in the result? A cross-check of the shape limits (#3248) that uses no
/// triangle direction and no winding number, so a part that is inside out cannot hide a loss. A point counts as visible if one of
/// 64 fixed directions leaves the input from it; the inside of an open part seen through its hole counts too.
/// </summary>
public static class VisibleSurface
{
    public const double MinSolid = 0.5;

    private const int Samples = 20000, Directions = 64;

    /// <summary>Per tolerance the share of the visible input within it of the result; NaN if nothing is visible.</summary>
    public static double[] Kept(DMesh3 input, DMesh3 result, double[] tolerances)
    {
        double most = tolerances.Max();
        var resultTree = new DMeshAABBTree3(result, true);
        double[] distance = OfVisible(input, (p, _) => resultTree.FindNearestTriangle(p, out double squared, most * 1.001) == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(squared));
        return tolerances.Select(tol => distance.Length == 0 ? double.NaN : distance.Count(d => d <= tol) / (double)distance.Length).ToArray();
    }

    /// <summary>
    /// The share of the visible surface that bounds a solid: outside on one side, inside on the other by the generalized winding number
    /// (at most 0.25 and at least 0.75, without its sign). An open sheet has about 0.5 on both sides. Below <see cref="MinSolid"/> a file is no solid.
    /// </summary>
    public static double SolidShare(DMesh3 input)
    {
        DMesh3 welded = Weld(input);
        new MeshRepairOrientation(welded).OrientComponents();
        var tree = new DMeshAABBTree3(welded, true);
        tree.FastWindingNumber(Vector3d.Zero);   // builds its cache before the parallel use
        double offset = 1e-5 * welded.GetBounds().DiagonalLength;
        double[] bounds = OfVisible(welded, (p, n) =>
        {
            double a = Math.Abs(tree.FastWindingNumber(p + offset * n)), b = Math.Abs(tree.FastWindingNumber(p - offset * n));
            return Math.Min(a, b) <= 0.25 && Math.Max(a, b) >= 0.75 ? 1 : 0;
        });
        return bounds.Length == 0 ? 0 : bounds.Average();
    }

    // Joins triangles at equal positions whatever their direction (MergeCoincidentEdges needs opposite edges): a glTF file repeats vertices where
    // the texture jumps, and that hides which triangles belong together. A triangle that would make a third one at an edge stays loose.
    private static DMesh3 Weld(DMesh3 input)
    {
        var welded = new DMesh3();
        var at = new Dictionary<Vector3d, int>();
        foreach (int t in input.TriangleIndices())
        {
            Vector3d a = input.GetTriVertex(t, 0), b = input.GetTriVertex(t, 1), c = input.GetTriVertex(t, 2);
            if (a == b || b == c || c == a) continue;
            if (welded.AppendTriangle(Vertex(a), Vertex(b), Vertex(c)) < 0)
                welded.AppendTriangle(welded.AppendVertex(a), welded.AppendVertex(b), welded.AppendVertex(c));
        }
        return welded;

        int Vertex(Vector3d p) => at.TryGetValue(p, out int v) ? v : at[p] = welded.AppendVertex(p);
    }

    // value(point, normal) at the visible ones of the area-stratified samples
    private static double[] OfVisible(DMesh3 input, Func<Vector3d, Vector3d, double> value)
    {
        int[] tids = input.TriangleIndices().ToArray();
        double total = tids.Sum(input.GetTriArea), diag = input.GetBounds().DiagonalLength;
        if (!(total > 0)) return [];
        var rnd = new Random(1);
        var points = new Vector3d[Samples];
        var normals = new Vector3d[Samples];
        int at = 0;
        double sum = input.GetTriArea(tids[0]);
        for (int i = 0; i < Samples; i++)
        {
            double target = (i + rnd.NextDouble()) / Samples * total;
            while (sum < target && at + 1 < tids.Length) sum += input.GetTriArea(tids[++at]);
            double u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
            points[i] = (1 - u) * input.GetTriVertex(tids[at], 0) + u * (1 - v) * input.GetTriVertex(tids[at], 1) + u * v * input.GetTriVertex(tids[at], 2);
            normals[i] = input.GetTriNormal(tids[at]);
        }
        // directions spread evenly over the sphere (Fibonacci lattice)
        var dirs = new Vector3d[Directions];
        for (int k = 0; k < Directions; k++)
        {
            double z = 1 - (2 * k + 1.0) / Directions, r = Math.Sqrt(1 - z * z), a = k * Math.PI * (3 - Math.Sqrt(5));
            dirs[k] = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
        }
        var inputTree = new DMeshAABBTree3(input, true);
        var values = new double[Samples];   // NaN: not visible
        Parallel.For(0, Samples, i =>
        {
            Vector3d p = points[i];
            values[i] = double.NaN;
            if (!dirs.Any(d => inputTree.FindNearestHitTriangle(new Ray3d(p + 1e-6 * diag * d, d)) == DMesh3.InvalidID)) return;
            values[i] = value(p, normals[i]);
        });
        return values.Where(d => !double.IsNaN(d)).ToArray();
    }
}
