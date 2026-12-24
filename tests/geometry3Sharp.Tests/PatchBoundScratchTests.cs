using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TriangleDeviationBounds.patch_bound keeps its working memory per thread and leaves out the clipping and the segment tests of what is clearly
    /// beyond a side (#3755). Reference is the plain version before that: every value must be the same bit for bit
    /// </summary>
    public class PatchBoundScratchTests
    {
        const double MinPatchShape = 1e-4, MaxPatchSlope = 1000;

        static double Reference(TriangleDeviationBounds bounds, Vector3d p0, Vector3d p1, Vector3d p2, int n0, int n1, int n2)
        {
            DMesh3 target = bounds.Target;
            Vector3d e1 = p1 - p0, e2 = p2 - p0;
            Vector3d nrm = e1.Cross(e2);
            double len1 = e1.Length, nlen = nrm.Length;
            double scale = Math.Max(len1, Math.Max(e2.Length, (p2 - p1).Length));
            if (!(nlen > MinPatchShape * scale * scale) || !(len1 > 0))
                return double.PositiveInfinity;
            nrm /= nlen;
            Vector3d ux = e1 / len1, uy = nrm.Cross(ux);
            Vector2d q0 = Vector2d.Zero, q1 = new Vector2d(len1, 0), q2 = new Vector2d(e2.Dot(ux), e2.Dot(uy));
            double margin = 1e-9 * scale;
            AxisAlignedBox2d box = new AxisAlignedBox2d(q0); box.Contain(q1); box.Contain(q2);
            box.Expand(margin);
            var state = new Dictionary<int, byte>();
            var inS = new List<int>();
            var stack = new Stack<int>();
            foreach (int s in new int[] { n0, n1, n2 })
                if (s >= 0 && target.IsTriangle(s) && state.ContainsKey(s) == false) { state[s] = 0; stack.Push(s); }
            double hmax = 0, rmax = 0;
            bool hasHeight = false;
            Vector2d centroid = (q0 + q1 + q2) / 3;
            bool centroidCovered = false;
            var clipped = new List<Vector3d>(9);
            var tmp = new List<Vector3d>(9);
            while (stack.Count > 0) {
                int tid = stack.Pop();
                Index3i tv = target.GetTriangle(tid);
                Vector3d a = target.GetVertex(tv.a) - p0, b = target.GetVertex(tv.b) - p0, c = target.GetVertex(tv.c) - p0;
                Vector3d ta = new Vector3d(a.Dot(ux), a.Dot(uy), a.Dot(nrm)), tb = new Vector3d(b.Dot(ux), b.Dot(uy), b.Dot(nrm)),
                    tc = new Vector3d(c.Dot(ux), c.Dot(uy), c.Dot(nrm));
                AxisAlignedBox2d tbox = new AxisAlignedBox2d(ta.xy); tbox.Contain(tb.xy); tbox.Contain(tc.xy);
                double area2 = (tb.x - ta.x) * (tc.y - ta.y) - (tb.y - ta.y) * (tc.x - ta.x);
                double tscale = Math.Max(tbox.Width, tbox.Height);
                Vector3d tn = (tb - ta).Cross(tc - ta);
                double slope = Math.Sqrt(tn.x * tn.x + tn.y * tn.y);
                if (tbox.Intersects(box) == false || !(area2 > 1e-9 * tscale * tscale) || !(slope <= MaxPatchSlope * area2)) {
                    state[tid] = 2;
                    continue;
                }
                state[tid] = 1;
                inS.Add(tid);
                rmax = Math.Max(rmax, Math.Max(a.Length, Math.Max(b.Length, c.Length)));
                if (inS.Count > bounds.MaxPatchTriangles)
                    return double.PositiveInfinity;
                clipped.Clear(); clipped.Add(ta); clipped.Add(tb); clipped.Add(tc);
                clip2(clipped, tmp, q0, q1); clip2(tmp, clipped, q1, q2); clip2(clipped, tmp, q2, q0);
                foreach (Vector3d v in tmp) {
                    hmax = Math.Max(hmax, Math.Abs(v.z));
                    hasHeight = true;
                }
                if (TriangleDeviationBounds.edge_side(ta.xy, tb.xy, centroid) >= 0 && TriangleDeviationBounds.edge_side(tb.xy, tc.xy, centroid) >= 0 && TriangleDeviationBounds.edge_side(tc.xy, ta.xy, centroid) >= 0)
                    centroidCovered = true;
                Index3i nb = target.GetTriNeighbourTris(tid);
                for (int k = 0; k < 3; ++k)
                    if (nb[k] >= 0 && state.ContainsKey(nb[k]) == false) { state[nb[k]] = 0; stack.Push(nb[k]); }
            }
            if (hasHeight == false)
                return double.PositiveInfinity;
            bool touching = false;
            foreach (int tid in inS) {
                Index3i tv = target.GetTriangle(tid);
                Index3i nb = target.GetTriNeighbourTris(tid);
                for (int k = 0; k < 3; ++k) {
                    byte st;
                    if (nb[k] >= 0 && state.TryGetValue(nb[k], out st) && st == 1 && TriangleDeviationBounds.traverses(target.GetTriangle(nb[k]), tv[(k + 1) % 3], tv[k]))
                        continue;
                    Vector3d a = target.GetVertex(tv[k]) - p0, b = target.GetVertex(tv[(k + 1) % 3]) - p0;
                    Vector2d sa = new Vector2d(a.Dot(ux), a.Dot(uy)), sb = new Vector2d(b.Dot(ux), b.Dot(uy));
                    if (TriangleDeviationBounds.segment_meets_triangle(sa, sb, q0, q1, q2, margin) == false)
                        continue;
                    if (bounds.PatchTouchingEdges == false || centroidCovered == false
                        || !(TriangleDeviationBounds.outside_edge(q0, q1, sa, sb, margin) || TriangleDeviationBounds.outside_edge(q1, q2, sa, sb, margin) || TriangleDeviationBounds.outside_edge(q2, q0, sa, sb, margin)))
                        return double.PositiveInfinity;
                    touching = true;
                }
            }
            double shape = scale * scale / nlen;
            double bound = hmax + 16 * MaxPatchSlope * shape * MathUtil.Epsilon * (scale + rmax + hmax);
            return touching ? bound + 2 * margin * shape : bound;
        }

        static void clip2(List<Vector3d> poly, List<Vector3d> outPoly, Vector2d a, Vector2d b)
        {
            outPoly.Clear();
            int n = poly.Count;
            for (int k = 0; k < n; ++k) {
                Vector3d p = poly[k], r = poly[(k + 1) % n];
                double dp = TriangleDeviationBounds.edge_side(a, b, p.xy), dr = TriangleDeviationBounds.edge_side(a, b, r.xy);
                if (dp >= 0) outPoly.Add(p);
                if ((dp > 0 && dr < 0) || (dp < 0 && dr > 0))
                    outPoly.Add(p + (dp / (dp - dr)) * (r - p));
            }
        }

        // an n x n grid of about unit cells: corners moved by up to jitter, waves, cells left out, cells the other way round, a part folded back
        static DMesh3 Sheet(int n, Random rnd, double jitter, double wave, int holes, int flips, bool fold)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = i + jitter * (rnd.NextDouble() - 0.5), y = j + jitter * (rnd.NextDouble() - 0.5), z = wave * Math.Sin(0.7 * i) * Math.Cos(0.9 * j);
                    m.AppendVertex(fold && 2 * i > n + 2 ? new Vector3d(n + 2 - x, y, z + 0.1) : new Vector3d(x, y, z));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    if (rnd.Next(n * n) < holes) continue;
                    int a = (n + 1) * j + i, b = a + n + 1;
                    bool flip = rnd.Next(n * n) < flips;
                    m.AppendTriangle(flip ? new Index3i(a, b + 1, a + 1) : new Index3i(a, a + 1, b + 1));
                    m.AppendTriangle(flip ? new Index3i(a, b, b + 1) : new Index3i(a, b + 1, b));
                }
            // (turned: then corners on the line of a side are on it only up to rounding)
            Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), 1).Normalized, 360 * rnd.NextDouble());
            if (rnd.Next(2) == 0) MeshTransforms.PerVertexTransform(m, v => turn * v);
            return m;
        }

        // the triangles of one mesh and their values by Reference: corners on vertices (sides along edges and borders), near them and anywhere
        static List<(Vector3d a, Vector3d b, Vector3d c, Index3i near, double value)> Queries(TriangleDeviationBounds bounds, int n, Random rnd, int count)
        {
            DMesh3 m = bounds.Target;
            var tree = new DMeshAABBTree3(m, true);
            var ids = m.VertexIndices().ToList();
            var res = new List<(Vector3d, Vector3d, Vector3d, Index3i, double)>();
            for (int q = 0; q < count; ++q) {
                double size = 1 + (n - 1) * rnd.NextDouble();
                Vector3d o = m.GetVertex(ids[rnd.Next(ids.Count)]);
                Vector3d point()
                {
                    Vector3d p = m.GetVertex(ids[rnd.Next(ids.Count)]);
                    for (int k = 0; k < 20 && p.Distance(o) > size; ++k) p = m.GetVertex(ids[rnd.Next(ids.Count)]);
                    return q % 3 == 0 ? p : p + (q % 3 == 1 ? 1e-9 : 0.5) * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 0.2 * rnd.NextDouble());
                }
                Vector3d a = point(), b = point(), c = point();
                var near = new Index3i(tree.FindNearestTriangle(a), tree.FindNearestTriangle(b), tree.FindNearestTriangle(c));
                res.Add((a, b, c, near, Reference(bounds, a, b, c, near.a, near.b, near.c)));
            }
            return res;
        }

        static void AssertSame(TriangleDeviationBounds bounds, List<(Vector3d a, Vector3d b, Vector3d c, Index3i near, double value)> queries, string what)
        {
            foreach (var q in queries)
                Assert.True(BitConverter.DoubleToInt64Bits(q.value) == BitConverter.DoubleToInt64Bits(bounds.patch_bound(q.a, q.b, q.c, q.near.a, q.near.b, q.near.c)), what);
        }

        [Fact]
        public void SameValuesAsWithoutTheWorkingMemory()
        {
            var rnd = new Random(3755);
            int finite = 0, touching = 0, infinite = 0;
            for (int scene = 0; scene < 144; ++scene) {
                int n = 4 + scene % 13;
                DMesh3 m = Sheet(n, rnd, scene % 2 == 0 ? 0 : 0.4, scene % 3 == 0 ? 0 : 0.2, scene % 4 == 1 ? 3 : 0, scene % 5 == 2 ? 3 : 0, scene % 6 == 4);
                var bounds = new TriangleDeviationBounds(m) { PatchTouchingEdges = scene % 4 != 3, MaxPatchTriangles = scene % 7 == 6 ? 20 : 256 };
                var queries = Queries(bounds, n, rnd, 200);
                AssertSame(bounds, queries, $"scene {scene}");
                finite += queries.Count(q => q.value < double.MaxValue);
                infinite += queries.Count(q => !(q.value < double.MaxValue));
                // (with a limit: the same value up to it, no other finite value below it)
                foreach (var q in queries) {
                    double low = bounds.patch_bound(q.a, q.b, q.c, q.near.a, q.near.b, q.near.c, 0.9 * q.value), at = bounds.patch_bound(q.a, q.b, q.c, q.near.a, q.near.b, q.near.c, q.value);
                    Assert.True(at.Equals(q.value) && (low.Equals(q.value) || double.IsPositiveInfinity(low)), $"scene {scene}: {q.value} {at} {low}");
                }
                bounds.PatchTouchingEdges = false;
                touching += queries.Count(q => q.value < double.MaxValue && !(bounds.patch_bound(q.a, q.b, q.c, q.near.a, q.near.b, q.near.c) < double.MaxValue));
            }
            Assert.True(finite > 6000 && touching > 1500 && infinite > 6000, $"{finite} {touching} {infinite}");
        }

        /// <summary>
        /// the quick test for border edges says yes only where the full one says no, also for edges on the line of a side beyond its end, where
        /// the full one can read rounding as a crossing
        /// </summary>
        [Fact]
        public void ClearlyApart_ImpliesTheFullTest()
        {
            var rnd = new Random(37551);
            int apart = 0, crossings = 0;
            for (int k = 0; k < 300000; ++k) {
                double turn = 2 * Math.PI * rnd.NextDouble();
                Vector2d x = new Vector2d(Math.Cos(turn), Math.Sin(turn)), y = new Vector2d(-x.y, x.x);
                Vector2d[] q = { Vector2d.Zero, (1 + rnd.NextDouble()) * x, (2 * rnd.NextDouble() - 0.5) * x + (0.2 + rnd.NextDouble()) * y };
                double margin = 1e-9 * Math.Max(q[0].Distance(q[1]), Math.Max(q[1].Distance(q[2]), q[2].Distance(q[0])));
                double[] far = new double[3];
                for (int i = 0; i < 3; ++i) far[i] = 2 * margin * q[i].Distance(q[(i + 1) % 3]);
                Vector2d a = new Vector2d(4 * rnd.NextDouble() - 2, 4 * rnd.NextDouble() - 2), b = new Vector2d(4 * rnd.NextDouble() - 2, 4 * rnd.NextDouble() - 2);
                if (k % 2 == 0) {
                    // on the line of a side, before or behind it
                    int i = rnd.Next(3);
                    Vector2d o = q[i], d = q[(i + 1) % 3] - o;
                    double t = 1 + rnd.NextDouble(), u = 1 + rnd.NextDouble();
                    if (rnd.Next(2) == 0) { t = 1 - t; u = 1 - u; }
                    a = o + t * d; b = o + u * d;
                }
                bool meets = TriangleDeviationBounds.segment_meets_triangle(a, b, q[0], q[1], q[2], margin);
                if (TriangleDeviationBounds.clearly_apart(a, b, q[0], q[1], q[2], far[0], far[1], far[2])) {
                    ++apart;
                    Assert.False(meets, $"{k}");
                } else if (meets && k % 2 == 0)
                    ++crossings;
            }
            Assert.True(apart > 50000 && crossings > 10, $"{apart} {crossings}");
        }

        /// <summary> meshes of other sizes and other limits in turn on the same threads, and one instance on several threads </summary>
        [Fact]
        public void ReuseAndThreads()
        {
            var rnd = new Random(37550);
            var all = new List<(TriangleDeviationBounds bounds, List<(Vector3d a, Vector3d b, Vector3d c, Index3i near, double value)> queries)>();
            foreach (var (n, max) in new[] { (5, 20), (40, 4096), (9, 256), (40, 256), (3, 1) }) {
                var bounds = new TriangleDeviationBounds(Sheet(n, rnd, 0.3, 0.1, 2, 0, false)) { PatchTouchingEdges = true, MaxPatchTriangles = max };
                all.Add((bounds, Queries(bounds, n, rnd, 60)));
            }
            for (int round = 0; round < 3; ++round)
                foreach (var x in all) AssertSame(x.bounds, x.queries, $"round {round}, {x.bounds.Target.TriangleCount} triangles");
            gParallel.ForRange(40, k => AssertSame(all[k % all.Count].bounds, all[k % all.Count].queries, $"task {k}"));
        }
    }
}
