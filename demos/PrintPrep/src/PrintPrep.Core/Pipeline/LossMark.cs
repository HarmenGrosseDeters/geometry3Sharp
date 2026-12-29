using System.Reflection;
using g3;
using gs;
using PrintPrep.Core.Checks;

namespace PrintPrep.Core.Pipeline;

/// <summary>
/// Verdict run of the alpha wrap's loss mark (#4466, not for merge): the wrap at the 3D-print values of run 1 or at its own defaults, with what the mark says
/// and the independent check of filled space of benchmarks/WrapLossProbe.
/// </summary>
internal static class LossMark
{
    public static Dictionary<string, object>? Last;

    public static (DMesh3?, string, double[]?) Wrap(DMesh3 input, bool plainDefaults)
    {
        var wrap = new MeshAlphaWrap(input);
        if (!plainDefaults)
        {
            double unit = 1 / WrapCorrection.Unit(input, 0);
            wrap.Alpha = WrapCorrection.CoarseDetailMm * unit;
            wrap.Offset = WrapCorrection.DistanceMm * unit;
        }
        string[] different = Differences(wrap, new MeshAlphaWrap(input));
        string[] registered = plainDefaults ? [] : ["Alpha", "Offset"];
        if (different.Except(registered).Any()) throw new InvalidOperationException("settings differ from the default: " + string.Join(",", different));
        bool ok = wrap.Compute() && wrap.Status == MeshAlphaWrap.WrapStatus.Success;
        double diag = MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
        Last = new() { ["differs"] = string.Join(",", different), ["diag_mm"] = diag * WrapCorrection.Unit(input, 0) };
        if (!ok) return (null, wrap.Status.ToString(), null);
        Last["alpha_d"] = wrap.UsedAlpha / diag;
        Last["offset_d"] = wrap.UsedOffset / diag;
        Last["share"] = wrap.LostSurfaceShare;
        Last["lost"] = wrap.LostSurface;
        var check = System.Diagnostics.Stopwatch.StartNew();     // not part of the wrap's time
        Last["buried"] = Buried(input, wrap.Result, wrap.UsedOffset + 0.005 * diag, diag, out double oneSide, out double twoSided);
        Last["one_side"] = oneSide;
        Last["two_sided"] = twoSided;
        Last["check_s"] = check.Elapsed.TotalSeconds;
        return (wrap.Result, "", null);
    }

    // every public settable field and property that is not what a fresh object has
    private static string[] Differences(object used, object fresh)
    {
        const BindingFlags all = BindingFlags.Public | BindingFlags.Instance;
        var settings = used.GetType().GetFields(all).Where(f => !f.IsInitOnly).Select(f => (f.Name, Get: (Func<object, object?>)f.GetValue))
            .Concat(used.GetType().GetProperties(all).Where(q => q.CanWrite && q.CanRead && q.GetSetMethod() != null && q.GetIndexParameters().Length == 0)
                .Select(q => (q.Name, Get: (Func<object, object?>)q.GetValue))).ToList();
        if (settings.Count == 0) throw new InvalidOperationException("no settings found to compare");
        return settings.Where(x =>
        {
            object? a = x.Get(used), b = x.Get(fresh);
            if (Equals(a, b) || a is DMesh3 && b is DMesh3) return false;
            return !(a is System.Collections.IEnumerable p && b is System.Collections.IEnumerable q && p.Cast<object>().SequenceEqual(q.Cast<object>()));
        }).Select(x => x.Name).ToArray();
    }

    // a second way to tell what was closed over, with nothing of the library's measure: from random points, along each random direction in which the input lets one out, how far is it until one leaves the wrap?
    // share of the points one can see from where that is more than reach in every such direction
    private static double Buried(DMesh3 input, DMesh3 wrap, double reach, double diag, out double oneSide, out double twoSided)
    {
        var rnd = new Random(7);
        int[] ids = input.TriangleIndices().ToArray();
        var upTo = new double[ids.Length];
        double total = 0;
        for (int i = 0; i < ids.Length; ++i) { double a = input.GetTriArea(ids[i]); if (a > 0) total += a; upTo[i] = total; }
        var directions = new Vector3d[200];
        for (int i = 0; i < directions.Length; ++i) { double z = 2 * rnd.NextDouble() - 1, t = 2 * Math.PI * rnd.NextDouble(), h = Math.Sqrt(1 - z * z); directions[i] = new Vector3d(h * Math.Cos(t), h * Math.Sin(t), z); directions[i].Normalize(); }
        var points = new Vector3d[10000];
        var normals = new Vector3d[10000];
        for (int i = 0; i < points.Length; ++i)
        {
            int k = Array.BinarySearch(upTo, rnd.NextDouble() * total);
            if (k < 0) k = Math.Min(~k, ids.Length - 1);
            normals[i] = input.GetTriNormal(ids[k]);
            double u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
            points[i] = (1 - u) * input.GetTriVertex(ids[k], 0) + u * (1 - v) * input.GetTriVertex(ids[k], 1) + u * v * input.GetTriVertex(ids[k], 2);
        }
        var inputTree = new DMeshAABBTree3(input, true);
        var wrapTree = new DMeshAABBTree3(wrap, true);
        int seen = 0, buried = 0, one = 0, two = 0;
        Parallel.For(0, points.Length, i =>
        {
            // for each side of the triangle: does one see out, and is the wrap within reach there (straight ahead, or in a direction that leads out)?
            var sees = new bool[2];
            var near = new bool[2];
            for (int side = 0; side < 2; ++side)
            {
                Vector3d n = side == 0 ? normals[i] : -normals[i];
                var ray = new Ray3d(points[i] + 1e-6 * diag * n, n, true);
                int t = wrapTree.FindNearestHitTriangle(ray, reach);
                if (t != DMesh3.InvalidID)
                {
                    double way = MeshQueries.TriangleIntersection(wrap, t, ray).RayParameter;
                    near[side] = inputTree.FindNearestHitTriangle(ray, way) == DMesh3.InvalidID;
                }
            }
            foreach (Vector3d d in directions)
            {
                int side = d.Dot(normals[i]) > 0 ? 0 : 1;
                if (sees[side] && near[side]) continue;
                var ray = new Ray3d(points[i] + 1e-6 * diag * d, d, true);
                if (inputTree.FindNearestHitTriangle(ray) != DMesh3.InvalidID) continue;
                sees[side] = true;
                if (wrapTree.FindNearestHitTriangle(ray, reach) != DMesh3.InvalidID) near[side] = true;
            }
            bool lost0 = sees[0] && !near[0], lost1 = sees[1] && !near[1], any = sees[0] || sees[1];
            if (any) Interlocked.Increment(ref seen);
            if (any && !(sees[0] && near[0]) && !(sees[1] && near[1])) Interlocked.Increment(ref buried);
            if (sees[0] && sees[1]) Interlocked.Increment(ref two);
            if (sees[0] && sees[1] && lost0 != lost1) Interlocked.Increment(ref one);
        });
        oneSide = seen == 0 ? -1 : (double)one / seen;
        twoSided = seen == 0 ? -1 : (double)two / seen;
        return seen == 0 ? -1 : (double)buried / seen;
    }
}
