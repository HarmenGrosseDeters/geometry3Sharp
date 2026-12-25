using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #2429: WindingContouring.InsideOutAsAWhole looks up only the edges that have no partner in the mesh. Its volume and its bound are those of the version that kept every edge in a table, bit for bit </summary>
    public class WindingContouringInsideOutSpeedTests
    {
        static DMesh3 Box(Vector3d center, double half, int n = 5)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n }.Generate().MakeDMesh();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);         // (its six sides are not joined)
        }
        static DMesh3 Ball(Vector3d center, double radius, int n = 6)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return new DMesh3(m, false, MeshComponents.None);
        }
        static DMesh3 Joined(DMesh3 m) { m = new DMesh3(m); new MergeCoincidentEdges(m).Apply(); return m; }

        // the triangles with corners of their own where loose says so, turned where turned says so; their ids have gaps
        static DMesh3 Changed(DMesh3 m, Func<int, bool> loose, Func<int, bool> turned, Func<int, bool> missing)
        {
            var r = new DMesh3(false, false, false, false);
            var ids = new Dictionary<int, int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t), w = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    if (loose(t))
                        w[k] = r.AppendVertex(m.GetVertex(v[k]));
                    else if (ids.TryGetValue(v[k], out int id))
                        w[k] = id;
                    else
                        ids[v[k]] = w[k] = r.AppendVertex(m.GetVertex(v[k]));
                }
                r.AppendTriangle(turned(t) ? new Index3i(w.a, w.c, w.b) : w);
            }
            foreach (int t in r.TriangleIndices().ToArray())
                if (missing(t))
                    r.RemoveTriangle(t);
            return r;
        }

        static void Same(DMesh3 m, string what)
        {
            double before = Before(m, out double boundBefore), now = WindingContouring.CappedVolume(m, out double bound);
            Assert.True(BitConverter.DoubleToInt64Bits(before) == BitConverter.DoubleToInt64Bits(now), what + ": volume " + before + ", " + now);
            Assert.True(BitConverter.DoubleToInt64Bits(boundBefore) == BitConverter.DoubleToInt64Bits(bound), what + ": bound " + boundBefore + ", " + bound);
            Assert.Equal(before < -boundBefore, WindingContouring.InsideOutAsAWhole(m));
        }

        [Fact]
        public void RandomDamagedMeshes()
        {
            int insideOut = 0, open = 0;
            for (int seed = 1; seed <= 300; ++seed) {
                var rnd = new Random(seed);
                DMesh3 m = rnd.Next(2) == 0 ? Box(Vector3d.Zero, 1) : Ball(Vector3d.Zero, 1);
                if (rnd.Next(2) == 0)
                    m = Joined(m);
                if (rnd.Next(2) == 0)
                    MeshEditor.Append(m, rnd.Next(2) == 0 ? Box(new Vector3d(2, 0, 0), 1) : Ball(new Vector3d(1.5, 0.3, 0), 0.7));     // (the boxes share a side: positions of one are corners of the other)
                double loose = rnd.Next(3) == 0 ? 0 : rnd.NextDouble(), turned = rnd.Next(3) == 0 ? 0 : rnd.NextDouble(), missing = rnd.Next(3) == 0 ? 0 : 0.3 * rnd.NextDouble();
                var draw = new Random(seed);
                bool[] l = Enumerable.Range(0, m.MaxTriangleID).Select(t => draw.NextDouble() < loose).ToArray(), f = l.Select(t => draw.NextDouble() < turned).ToArray(), g = l.Select(t => draw.NextDouble() < missing).ToArray();
                m = Changed(m, t => l[t], t => f[t], t => g[t]);
                if (rnd.Next(3) == 0)
                    m = Invariance.Permuted(m, seed);
                Same(m, "seed " + seed);
                insideOut += WindingContouring.InsideOutAsAWhole(m) ? 1 : 0;
                open += m.IsClosed() ? 0 : 1;
            }
            Assert.InRange(insideOut, 30, 270);
            Assert.InRange(open, 150, 299);
        }

        [Fact]
        public void EveryFrameAndSpecialCases()
        {
            DMesh3 ball = Ball(Vector3d.Zero, 1), holed = Changed(ball, t => t % 7 == 0, t => t % 5 == 0, t => t % 11 == 0);
            foreach (Similarity s in Similarity.All())
                Same(Invariance.Transformed(holed, s), s.Name);
            Same(new DMesh3(), "empty");
            var zero = new DMesh3();
            zero.AppendTriangle(zero.AppendVertex(Vector3d.Zero), zero.AppendVertex(Vector3d.Zero), zero.AppendVertex(Vector3d.Zero));
            Same(zero, "one point");
            // (-0 and 0 are one position; an edge whose ends lie at one position; corners in no triangle, one of them far away)
            var flat = new DMesh3();
            int a = flat.AppendVertex(new Vector3d(0.0, 0, 0)), b = flat.AppendVertex(new Vector3d(1, 0, 0)), c = flat.AppendVertex(new Vector3d(0, 1, 0)), d = flat.AppendVertex(new Vector3d(-0.0, -0.0, 0)), e = flat.AppendVertex(new Vector3d(0, 0, 1));
            flat.AppendVertex(new Vector3d(1e6, 0, 0));
            flat.AppendTriangle(a, b, c); flat.AppendTriangle(b, d, e); flat.AppendTriangle(d, a, e); flat.AppendTriangle(c, d, e);
            Same(flat, "zero with two signs");
            var bad = new DMesh3(ball);
            bad.SetVertex(3, new Vector3d(double.NaN, 0, 0));
            Same(bad, "NaN");
            bad.SetVertex(3, new Vector3d(double.PositiveInfinity, 0, 0));
            Same(bad, "infinite");
        }

        // the version before, as it was
        static double Before(DMesh3 mesh, out double bound)
        {
            bound = 0;
            const double u = 1.0 / 9007199254740992.0;        // 2^-53
            double max = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = mesh.GetVertex(tv[k]);
                    max = Math.Max(max, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
                }
            }
            if (!(max > 0) || double.IsInfinity(max))
                return 0;
            int e = binary_exponent(max);
            int e1 = e / 2, e2 = e - e1;
            double f1 = power_of_two(-e1), f2 = power_of_two(-e2);
            Func<Vector3d, Vector3d> frame = (p) => new Vector3d(p.x * f1 * f2, p.y * f1 * f2, p.z * f1 * f2);
            var ids = new Dictionary<(double, double, double), int>();
            var pos = new List<Vector3d>();
            var tris = new List<Index3i>();
            var box = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid), w = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = frame(mesh.GetVertex(tv[k]));
                    var key = (p.x + 0.0, p.y + 0.0, p.z + 0.0);
                    if (ids.TryGetValue(key, out int id) == false) {
                        ids[key] = id = pos.Count;
                        pos.Add(p);
                    }
                    w[k] = id;
                    box.Contain(p);
                }
                tris.Add(w);
            }
            Vector3d c = box.Center;
            double cm = Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z)));
            double volume = 0, sumAbs = 0, termErrors = 0;
            long terms = 0;
            Action<int, int, int> add = (i0, i1, i2) => {
                Vector3d p0 = pos[i0], p1 = pos[i1], p2 = pos[i2];
                Vector3d x = p0 - c, y = p1 - c, z = p2 - c;
                double t = x.Dot(y.Cross(z)) / 6;
                volume += t; sumAbs += Math.Abs(t); ++terms;
                termErrors += 8 * u * x.Length * y.Length * z.Length / 6;
                termErrors += 4 * u * (Math.Max(Magnitude(p0), cm) * y.Cross(z).Length + Math.Max(Magnitude(p1), cm) * z.Cross(x).Length + Math.Max(Magnitude(p2), cm) * x.Cross(y).Length) / 6;
            };
            var count = new Dictionary<(int, int), int>();
            foreach (Index3i w in tris)
                for (int k = 0; k < 3; ++k) {
                    var edge = (w[k], w[(k + 1) % 3]);
                    count.TryGetValue(edge, out int n);
                    count[edge] = n + 1;
                }
            var openFrom = new List<(int a, int b)>();
            var starts = new Dictionary<int, List<int>>();
            foreach (Index3i w in tris) {
                add(w.a, w.b, w.c);
                for (int k = 0; k < 3; ++k) {
                    int a = w[k], b = w[(k + 1) % 3];
                    if (a == b || count.ContainsKey((b, a)))
                        continue;
                    if (starts.TryGetValue(a, out List<int> list) == false)
                        starts[a] = list = new List<int>();
                    list.Add(openFrom.Count);
                    openFrom.Add((a, b));
                }
            }
            var used = new bool[openFrom.Count];
            for (int first = 0; first < openFrom.Count; ++first) {
                if (used[first])
                    continue;
                var chain = new List<int>();
                int e0 = first;
                while (true) {
                    used[e0] = true; chain.Add(e0);
                    int next = -1;
                    if (starts.TryGetValue(openFrom[e0].b, out List<int> leaving))
                        foreach (int cand in leaving)
                            if (used[cand] == false) { next = cand; break; }
                    if (next < 0)
                        break;
                    e0 = next;
                }
                Vector3d q = Vector3d.Zero;
                foreach (int ce in chain)
                    q += pos[openFrom[ce].a];
                q /= chain.Count;
                int qi = pos.Count;
                pos.Add(q);
                foreach (int ce in chain)                        // the cap runs the other way round than the edge: (b, a, q)
                    add(openFrom[ce].b, openFrom[ce].a, qi);
            }
            bound = termErrors + (terms + 1) * u * sumAbs;
            return volume;
        }

        static double Magnitude(Vector3d p) { return Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))); }
        static int binary_exponent(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int e = (int)((bits >> 52) & 0x7FF);
            if (e == 0)
                return binary_exponent(v * 18014398509481984.0) - 54;     // (subnormal: 2^54 v)
            return e - 1023;
        }
        static double power_of_two(int e) { return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52); }
    }
}
