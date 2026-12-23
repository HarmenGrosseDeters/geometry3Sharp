using g3;
using gs;

namespace PrintPrep.Core.Checks;

/// <summary>
/// How much of the input that can be seen from outside is in the result? A cross-check of the shape limits (#3248) that uses no
/// triangle direction and no winding number, so a part that is inside out cannot hide a loss. A point counts as visible if one of
/// 64 fixed directions leaves the input from it; the inside of an open part seen through its hole counts too.
/// The strict reading looks at a point that the result misses from 2048 directions before it counts as hidden: then also what is seen only through
/// a pinhole or at the bottom of a deep hole counts as visible. It is harder only for the smallest
/// tolerance: a point it adds can be within a larger one.
/// </summary>
public static class VisibleSurface
{
    public const double MinSolid = 0.5;

    private const int Samples = 20000, Directions = 64, LostDirections = 2048;

    /// <summary>Per tolerance the share of the visible input within it of the result; NaN if nothing is visible.</summary>
    public static double[] Kept(DMesh3 input, DMesh3 result, double[] tolerances, bool strict = false) => Kept(input, result, tolerances, strict, threads: -1);

    /// <summary>With at most so many threads (-1: no limit). The answer does not depend on it.</summary>
    internal static double[] Kept(DMesh3 input, DMesh3 result, double[] tolerances, bool strict, int threads)
    {
        double most = tolerances.Max(), least = tolerances.Min();
        var resultTree = new DMeshAABBTree3(result, true);
        double[] distance = OfVisible(input, (p, _) => resultTree.FindNearestTriangle(p, out double squared, most * 1.001) == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(squared), strict ? d => d > least : null, threads);
        return tolerances.Select(tol => distance.Length == 0 ? double.NaN : distance.Count(d => d <= tol) / (double)distance.Length).ToArray();
    }

    /// <summary>
    /// The share of the visible surface that bounds a solid: outside on one side, inside on the other by the generalized winding number
    /// (at most 0.25 and at least 0.75, without its sign). An open sheet has about 0.5 on both sides. Below <see cref="MinSolid"/> a file is no solid. With fewer samples it is faster and rougher.
    /// </summary>
    public static double SolidShare(DMesh3 input, int samples = Samples)
    {
        (DMesh3 welded, DMeshAABBTree3 tree) = Oriented(input);
        double offset = 1e-5 * welded.GetBounds().DiagonalLength;
        double[] bounds = OfVisible(welded, (p, n) =>
        {
            double a = Math.Abs(tree.FastWindingNumber(p + offset * n)), b = Math.Abs(tree.FastWindingNumber(p - offset * n));
            return Math.Min(a, b) <= 0.25 && Math.Max(a, b) >= 0.75 ? 1 : 0;
        }, samples: samples);
        return bounds.Length == 0 ? 0 : bounds.Average();
    }

    /// <summary>
    /// The volume that the input surely encloses (winding number at least 0.75, without its sign, as in <see cref="SolidShare"/>) and that is empty in the result:
    /// as a share of that volume, and in units of the result's own volume. 0 and 0 if the input encloses nothing.
    /// </summary>
    public static (double OfInput, double ToResult) Emptied(DMesh3 input, DMesh3 result)
    {
        DMeshAABBTree3 tree = Oriented(input).Tree;
        AxisAlignedBox3d box = input.GetBounds();
        box.Contain(result.GetBounds());
        MeshRepairMetrics.VolumeIoU(p => Math.Abs(tree.FastWindingNumber(p)) >= 0.75, box, result, out double missing, out double extra, samples: 20000);
        return missing > 0 ? (missing, missing / Math.Max(1 - missing + extra, 1e-9)) : (0, 0);   // (not for NaN)
    }

    private static (DMesh3 Welded, DMeshAABBTree3 Tree) Oriented(DMesh3 input)
    {
        DMesh3 welded = Weld(input);
        new MeshRepairOrientation(welded).OrientComponents();
        var tree = new DMeshAABBTree3(welded, true);
        tree.FastWindingNumber(Vector3d.Zero);   // builds its cache before the parallel use
        return (welded, tree);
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

    // value(point, normal) at the visible ones of the area-stratified samples; where lost(value), more directions decide what is visible
    private static double[] OfVisible(DMesh3 input, Func<Vector3d, Vector3d, double> value, Func<double, bool>? lost = null, int threads = -1, int samples = Samples)
    {
        int[] tids = input.TriangleIndices().ToArray();
        double total = tids.Sum(input.GetTriArea), diag = input.GetBounds().DiagonalLength;
        if (!(total > 0)) return [];
        var rnd = new Random(1);
        var points = new Vector3d[samples];
        var normals = new Vector3d[samples];
        int at = 0;
        double sum = input.GetTriArea(tids[0]);
        for (int i = 0; i < samples; i++)
        {
            double target = (i + rnd.NextDouble()) / samples * total;
            while (sum < target && at + 1 < tids.Length) sum += input.GetTriArea(tids[++at]);
            double u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
            points[i] = (1 - u) * input.GetTriVertex(tids[at], 0) + u * (1 - v) * input.GetTriVertex(tids[at], 1) + u * v * input.GetTriVertex(tids[at], 2);
            normals[i] = input.GetTriNormal(tids[at]);
        }
        Vector3d[] dirs = Sphere(Directions), more = lost == null ? [] : Sphere(LostDirections);
        var inputTree = new DMeshAABBTree3(input, true);
        var values = new double[samples];   // NaN: not visible
        // a neighbouring sample is mostly blocked by the same triangle: per direction the last one is tried before the tree. Any hit blocks, so the answer
        // is the same whichever samples a thread gets
        Parallel.For(0, samples, new ParallelOptions { MaxDegreeOfParallelism = threads }, () => (new int[dirs.Length], new int[more.Length]), (i, _, blocks) =>
        {
            Vector3d p = points[i];
            values[i] = double.NaN;
            bool Seen(Vector3d[] from, int[] block)
            {
                for (int k = 0; k < from.Length; k++)
                {
                    var ray = new Ray3d(p + 1e-6 * diag * from[k], from[k]);
                    if (block[k] > 0 && Hits(block[k] - 1, ray)) continue;
                    int hit = inputTree.FindNearestHitTriangle(ray);
                    if (hit == DMesh3.InvalidID) return true;
                    block[k] = hit + 1;
                }
                return false;
            }
            bool seen = Seen(dirs, blocks.Item1);
            if (!seen && lost == null) return blocks;
            double found = value(p, normals[i]);
            if (seen || (lost!(found) && Seen(more, blocks.Item2))) values[i] = found;
            return blocks;
        }, _ => { });

        bool Hits(int tid, Ray3d ray)
        {
            Vector3d a = default, b = default, c = default;
            input.GetTriVertices(tid, ref a, ref b, ref c);
            return IntrRay3Triangle3.Intersects(ref ray, ref a, ref b, ref c, out _);
        }
        return values.Where(d => !double.IsNaN(d)).ToArray();
    }

    // directions spread evenly over the sphere (Fibonacci lattice)
    private static Vector3d[] Sphere(int count)
    {
        var dirs = new Vector3d[count];
        for (int k = 0; k < count; k++)
        {
            double z = 1 - (2 * k + 1.0) / count, r = Math.Sqrt(1 - z * z), a = k * Math.PI * (3 - Math.Sqrt(5));
            dirs[k] = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
        }
        return dirs;
    }
}
