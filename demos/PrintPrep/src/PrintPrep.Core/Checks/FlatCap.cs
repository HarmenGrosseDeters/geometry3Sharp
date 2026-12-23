using g3;

namespace PrintPrep.Core.Checks;

/// <summary>
/// The fourth automatic correction (decision on #3248, rule in comment 7983678680): a file that lacks its flat bottom, such as a statue made of its visible surface. The repair closes it, which the
/// verdict refuses as a large cap, because that surface is not in the file. As a correction it counts if nothing else is wrong and all of the new surface is one outer plane
/// that faces down (z is up). An opening anywhere else may be meant: 7 of the first 10 models looked at were vases, open at the top.
/// </summary>
public static class FlatCap
{
    /// <summary>At least this share of the new area is in the plane.</summary>
    public const double MinInPlane = 0.99;
    /// <summary>In units of the file's diagonal: how far from the plane a point may be.</summary>
    public const double PlaneTolerance = 1e-3;
    private const double MinCos = 0.99985;   // 1 degree
    private const int Samples = 20000;

    /// <summary>r: the verdict on result against input.</summary>
    public static bool IsAllThatIsWrong(DMesh3 input, DMesh3 result, PrintableCheck.Result r)
    {
        if (r.Reason != "large_cap" || !(r.ThinArea <= PrintableCheck.MaxThinArea)) return false;
        double diagonal = input.GetBounds().DiagonalLength, far = PrintableCheck.ShapeTolerance * diagonal, tolerance = PlaneTolerance * diagonal;
        var tree = new DMeshAABBTree3(input, true);
        // the area-stratified samples of the result that are not near the file
        var added = new List<(Vector3d Point, Vector3d Normal)>();
        int[] tids = result.TriangleIndices().ToArray();
        double total = tids.Sum(result.GetTriArea), sum = result.GetTriArea(tids[0]);
        var rnd = new Random(1);
        for (int i = 0, at = 0; i < Samples; i++)
        {
            double target = (i + rnd.NextDouble()) / Samples * total, u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
            while (sum < target && at + 1 < tids.Length) sum += result.GetTriArea(tids[++at]);
            Vector3d p = (1 - u) * result.GetTriVertex(tids[at], 0) + u * (1 - v) * result.GetTriVertex(tids[at], 1) + u * v * result.GetTriVertex(tids[at], 2);
            if (tree.FindNearestTriangle(p, far) == DMesh3.InvalidID) added.Add((p, result.GetTriNormal(tids[at])));
        }
        if (added.Count == 0) return false;
        // 1 % may lie elsewhere, so one of a few samples is in the plane if there is one
        for (int k = 0; k < 5; k++)
        {
            (Vector3d at, Vector3d n) = added[(int)((k + 0.5) / 5 * added.Count)];
            if (n.z > -MinCos) continue;
            if (added.Count(a => a.Normal.Dot(n) >= MinCos && Math.Abs((a.Point - at).Dot(n)) <= tolerance) >= MinInPlane * added.Count)
                return result.Vertices().All(v => (v - at).Dot(n) <= tolerance);
        }
        return false;
    }
}
