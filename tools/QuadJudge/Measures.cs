using System;
using System.Collections.Generic;
using g3;

namespace QuadJudging
{
    /// <summary> Measures for the comparison of quad tools (#2535): the class of the input, and volume and sharp edges of a result. Not for master. </summary>
    static class Measures
    {
        const double SharpDeg = 35, FollowDistance = 0.25, FollowDeg = 25;

        /// <summary> thin_frac: share of the area whose inward ray leaves the solid within half a target edge; sharp_len: length of the edges bent by more than 35 degrees, in target edges </summary>
        public static void Classify(DMesh3 mesh, double edge, Dictionary<string, object> row)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            double diag = mesh.GetBounds().DiagonalLength, total = 0, thin = 0;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriInfo(t, out Vector3d n, out double area, out Vector3d c);
                total += area;
                var ray = new Ray3d(c - n * (1e-7 * diag), -n);
                int hit = tree.FindNearestHitTriangle(ray, 0.5 * edge);
                if (hit < 0 || hit == t) continue;
                if (mesh.GetTriNormal(hit).Dot(ray.Direction) > 0) thin += area;
            }
            row["thin_frac"] = Math.Round(thin / total, 4);
            double len = 0;
            foreach (var (a, b) in Sharp(mesh)) len += a.Distance(b);
            row["sharp_len"] = Math.Round(len / edge, 2);
        }

        static IEnumerable<(Vector3d, Vector3d)> Sharp(DMesh3 mesh)
        {
            double limit = Math.Cos(SharpDeg * MathUtil.Deg2Rad);
            foreach (int e in mesh.EdgeIndices()) {
                Index4i ei = mesh.GetEdge(e);
                if (ei.d >= 0 && mesh.GetTriNormal(ei.c).Dot(mesh.GetTriNormal(ei.d)) < limit)
                    yield return (mesh.GetVertex(ei.a), mesh.GetVertex(ei.b));
            }
        }

        /// <summary> vol: signed volume of the result over that of the input; sharp_follow: share of the sharp input length that has a result edge within a quarter target edge and 25 degrees </summary>
        public static void Result(DMesh3 mesh, DPolyMesh result, double edge, Dictionary<string, object> row)
        {
            Vector3d o = mesh.GetBounds().Center;
            double vin = 0, vout = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                vin += (mesh.GetVertex(tv.a) - o).Dot((mesh.GetVertex(tv.b) - o).Cross(mesh.GetVertex(tv.c) - o));
            }
            var segments = new List<(Vector3d, Vector3d)>();
            var seen = new HashSet<long>();
            for (int f = 0; f < result.FaceCount; ++f) {
                int[] fv = result.GetFace(f);
                for (int k = 0; k < fv.Length; ++k) {
                    int a = fv[k], b = fv[(k + 1) % fv.Length];
                    if (seen.Add(((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b))) segments.Add((result.GetVertex(a), result.GetVertex(b)));
                    if (k > 0 && k + 1 < fv.Length)
                        vout += (result.GetVertex(fv[0]) - o).Dot((result.GetVertex(a) - o).Cross(result.GetVertex(b) - o));
                }
            }
            double ratio = vout / vin;
            if (double.IsFinite(ratio)) row["vol"] = Math.Round(ratio, 4);

            double cell = edge, reach = FollowDistance * edge, cosFollow = Math.Cos(FollowDeg * MathUtil.Deg2Rad);
            var grid = new Dictionary<(long, long, long), List<int>>();
            var big = new List<int>();
            (long, long, long) Key(Vector3d p) => ((long)Math.Floor((p.x - o.x) / cell), (long)Math.Floor((p.y - o.y) / cell), (long)Math.Floor((p.z - o.z) / cell));
            for (int i = 0; i < segments.Count; ++i) {
                var (a, b) = segments[i];
                var lo = Key(new Vector3d(Math.Min(a.x, b.x) - reach, Math.Min(a.y, b.y) - reach, Math.Min(a.z, b.z) - reach));
                var hi = Key(new Vector3d(Math.Max(a.x, b.x) + reach, Math.Max(a.y, b.y) + reach, Math.Max(a.z, b.z) + reach));
                if ((double)(hi.Item1 - lo.Item1 + 1) * (hi.Item2 - lo.Item2 + 1) * (hi.Item3 - lo.Item3 + 1) > 512) { big.Add(i); continue; }
                for (long x = lo.Item1; x <= hi.Item1; ++x)
                    for (long y = lo.Item2; y <= hi.Item2; ++y)
                        for (long z = lo.Item3; z <= hi.Item3; ++z) {
                            if (!grid.TryGetValue((x, y, z), out var list)) grid[(x, y, z)] = list = new List<int>();
                            list.Add(i);
                        }
            }
            bool Near(int i, Vector3d p, Vector3d dir)
            {
                var (a, b) = segments[i];
                Vector3d d = b - a;
                double l2 = d.LengthSquared;
                if (!(l2 > 0) || Math.Abs(d.Dot(dir)) < cosFollow * Math.Sqrt(l2)) return false;
                double s = MathUtil.Clamp((p - a).Dot(d) / l2, 0, 1);
                return (a + d * s).Distance(p) <= reach;
            }
            var sharp = new List<(Vector3d, Vector3d)>(Sharp(mesh));
            double length = 0;
            foreach (var (a, b) in sharp) length += a.Distance(b);
            if (!(length > 0)) return;
            double step = Math.Max(0.1 * edge, length / 100000), followed = 0;
            foreach (var (a, b) in sharp) {
                double l = a.Distance(b);
                if (!(l > 0)) continue;
                Vector3d dir = (b - a) / l;
                int n = Math.Max(1, (int)Math.Ceiling(l / step)), hits = 0;
                for (int k = 0; k < n; ++k) {
                    Vector3d p = a + (b - a) * ((k + 0.5) / n);
                    bool found = grid.TryGetValue(Key(p), out var list) && list.Exists(i => Near(i, p, dir));
                    if (found || big.Exists(i => Near(i, p, dir))) ++hits;
                }
                followed += l * hits / n;
            }
            row["sharp_follow"] = Math.Round(followed / length, 4);
        }
    }
}
