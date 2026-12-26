using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // A hole that touches itself: the surface has two corners at the same place, and its rim passes the place twice, often along one line. The fill then has triangles without area, and the
    // minimal fill swapped the edge between the two corners for one across the place: the repair of a box without two triangles that touch at a corner left flat triangles and crossings
    public class HoleFillTouchingRimTests
    {
        static DMesh3 Box()
        {
            return new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1.1, 1.2)), EdgeVertices = 5, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        // the triangles around a vertex in order
        static List<int> Fan(DMesh3 m, int v)
        {
            var fan = new List<int> { m.VtxTrianglesItr(v).Min() };
            for (; ; ) {
                Index3i t = m.GetTriangle(fan[fan.Count - 1]);
                int far = t.a == v ? t.c : t.b == v ? t.a : t.b;
                Index2i beside = m.GetEdgeT(m.FindEdge(v, far));
                int next = beside.a == fan[fan.Count - 1] ? beside.b : beside.a;
                if (next == fan[0])
                    return fan;
                fan.Add(next);
            }
        }

        // the box without two triangles that meet at vertex v only; loose: no triangle is joined to another
        static DMesh3 WithTouchingHoles(int v, bool loose)
        {
            DMesh3 m = Box();
            List<int> fan = Fan(m, v);
            if (fan.Count < 4)
                return null;
            m.RemoveTriangle(fan[0]);
            m.RemoveTriangle(fan[fan.Count / 2]);
            if (loose == false)
                return new DMesh3(m, true);
            var soup = new DMesh3();
            foreach (Index3i t in m.Triangles())
                soup.AppendTriangle(soup.AppendVertex(m.GetVertex(t.a)), soup.AppendVertex(m.GetVertex(t.b)), soup.AppendVertex(m.GetVertex(t.c)));
            return soup;
        }

        [Theory]
        [InlineData(MeshAutoRepair.HoleFillModes.Minimal, true)]
        [InlineData(MeshAutoRepair.HoleFillModes.Minimal, false)]
        [InlineData(MeshAutoRepair.HoleFillModes.Smoothed, true)]
        public void TwoTrianglesThatTouch_AreFilled(MeshAutoRepair.HoleFillModes mode, bool loose)
        {
            Similarity[] frames = Similarity.All().ToArray();
            int vertices = Box().VertexCount, tried = 0;
            // (every frame, each with other vertices)
            for (int v = 0; v < vertices; ++v) {
                DMesh3 given = WithTouchingHoles(v, loose);
                if (given == null)
                    continue;
                Similarity s = frames[v % frames.Length];
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m) { HoleFillMode = mode }.Apply());
                Assert.True("" == MeshRobustRepair.NotCleanReason(m), v + " " + s.Name + " " + MeshRobustRepair.NotCleanReason(m));
                Assert.Equal(1, Invariance.Volume(m) / Math.Pow(s.Scale, 3) / Invariance.Volume(Box()), 6);
                ++tried;
            }
            Assert.True(tried > 80);
        }

        // coordinates in single precision, as most files have them: corners on a line are off it by about 1e-7 of its length, so the flat triangles have an area
        [Fact]
        public void TwoTrianglesThatTouch_AreFilled_InSinglePrecision()
        {
            int tried = 0;
            for (int v = 0; v < Box().VertexCount; ++v) {
                DMesh3 m = WithTouchingHoles(v, true);
                if (m == null)
                    continue;
                var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 10 + 7 * v);
                foreach (int i in m.VertexIndices())
                    m.SetVertex(i, (Vector3d)(Vector3f)(turn * m.GetVertex(i) + new Vector3d(0.3, -0.7, 5)));
                Assert.True(new MeshAutoRepair(m).Apply());
                Assert.True("" == MeshRobustRepair.NotCleanReason(m), v + " " + MeshRobustRepair.NotCleanReason(m));
                Assert.Equal(Invariance.Volume(Box()), Invariance.Volume(m), 4);
                ++tried;
            }
            Assert.True(tried > 80);
        }

        // 2 to 8 triangles missing around a corner of a coarser box: where three corners of a rim lie on a line, a triangle stays flat whichever way its edge is flipped, and the shorter edge is the better one.
        // (Four cases that the flips by the ratios alone leave with crossings, then four that need the shorter edge: with "a flat edge stays" they keep flat triangles or crossings)
        [Theory]
        [InlineData(1041)]
        [InlineData(1849)]
        [InlineData(1895)]
        [InlineData(2345)]
        [InlineData(190)]
        [InlineData(1154)]
        [InlineData(2123)]
        [InlineData(2588)]
        public void SeveralTrianglesAroundACorner_AreFilled(int seed)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1.1, 1.2)), EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh();
            var random = new Random(seed);
            int count = random.Next(2, 9), v = random.Next(m.VertexCount);
            var around = new HashSet<int>(m.VtxTrianglesItr(v));
            foreach (int w in m.VtxVerticesItr(v))
                foreach (int t in m.VtxTrianglesItr(w))
                    around.Add(t);
            foreach (int t in around.OrderBy(t => t).OrderBy(_ => random.Next()).Take(count).ToArray())
                m.RemoveTriangle(t);
            if (seed % 3 > 0) {
                var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 10 + 7 * (seed % 50));
                foreach (int i in m.VertexIndices()) {
                    Vector3d p = turn * m.GetVertex(i) + new Vector3d(0.3, -0.7, 5);
                    m.SetVertex(i, seed % 3 == 1 ? p : (Vector3d)(Vector3f)p);
                }
            }
            var soup = new DMesh3();
            foreach (Index3i t in m.Triangles())
                soup.AppendTriangle(soup.AppendVertex(m.GetVertex(t.a)), soup.AppendVertex(m.GetVertex(t.b)), soup.AppendVertex(m.GetVertex(t.c)));
            Assert.True(new MeshAutoRepair(soup).Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(soup));
        }

        // 2 to 8 triangles missing around a corner of a thin plate. A flip that turns two triangles with an area into one without, or the other way round, goes by the ratios (+infinity is the worst), not by
        // the length of the edge: that rule is for flips with a flat triangle before and after. With it for either of the two these fills keep flat triangles
        [Theory]
        [InlineData(10)]
        [InlineData(86)]
        [InlineData(87)]
        [InlineData(119)]
        [InlineData(182)]
        [InlineData(207)]
        [InlineData(220)]
        public void SeveralTrianglesOfAThinPlate_AreFilled(int seed)
        {
            var random = new Random(seed);
            double height = new[] { 0.001, 0.005, 0.02, 0.05 }[random.Next(4)];
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, height / 2)), EdgeVertices = random.Next(3, 6), NoSharedVertices = false }.Generate().MakeDMesh();
            int count = random.Next(2, 9), v = random.Next(m.VertexCount);
            var around = new HashSet<int>(m.VtxTrianglesItr(v));
            foreach (int w in m.VtxVerticesItr(v))
                foreach (int t in m.VtxTrianglesItr(w))
                    around.Add(t);
            foreach (int t in around.OrderBy(t => t).OrderBy(_ => random.Next()).Take(count).ToArray())
                m.RemoveTriangle(t);
            var soup = new DMesh3(false, false, false, false);
            foreach (Index3i t in m.Triangles())
                soup.AppendTriangle(soup.AppendVertex(m.GetVertex(t.a)), soup.AppendVertex(m.GetVertex(t.b)), soup.AppendVertex(m.GetVertex(t.c)));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 r = Invariance.Transformed(soup, s);
                Assert.True(new MeshAutoRepair(r).Apply(), s.Name);
                Assert.True("" == MeshRobustRepair.NotCleanReason(r), s.Name + " " + MeshRobustRepair.NotCleanReason(r));
                Assert.Equal(1, Invariance.Volume(r) / Math.Pow(s.Scale, 3) / height, 3);
            }
        }

        // the unit box with a slit in its upper side, 1e-9 high and 0.6 long, both rims with 2 to 7 corners between its ends
        static DMesh3 WithASlit(int seed)
        {
            var random = new Random(seed);
            bool even = random.Next(2) == 0, straight = random.Next(2) == 0;
            var m = new DMesh3();
            int vertex(double x, double y, double z) { return m.AppendVertex(new Vector3d(x, y, z)); }
            int[] p = { vertex(0, 0, 1), vertex(1, 0, 1), vertex(1, 1, 1), vertex(0, 1, 1) }, q = { vertex(0, 0, 0), vertex(1, 0, 0), vertex(1, 1, 0), vertex(0, 1, 0) };
            int left = vertex(0.2, 0.5, 1), right = vertex(0.8, 0.5, 1);
            int[] rim(int side)
            {
                int n = random.Next(2, 8);
                double[] x = Enumerable.Range(0, n).Select(i => even ? (i + 0.5) / n : random.NextDouble()).OrderBy(d => d).ToArray();
                var r = new List<int> { left };
                foreach (double d in x)
                    r.Add(vertex(0.21 + 0.58 * d, 0.5 + side * 1e-9 * 0.3 * (even && straight ? 1 : 1 + random.NextDouble()), 1));
                r.Add(right);
                return r.ToArray();
            }
            int[] lower = rim(-1), upper = rim(1);
            int a = random.Next(1, lower.Length - 1), b = random.Next(1, upper.Length - 1);
            m.AppendTriangle(p[3], p[0], left); m.AppendTriangle(p[1], p[2], right);
            m.AppendTriangle(p[0], p[1], lower[a]); m.AppendTriangle(p[2], p[3], upper[b]);
            for (int i = 0; i + 1 < lower.Length; ++i) m.AppendTriangle(i < a ? p[0] : p[1], lower[i + 1], lower[i]);
            for (int i = 0; i + 1 < upper.Length; ++i) m.AppendTriangle(i < b ? p[3] : p[2], upper[i], upper[i + 1]);
            m.AppendTriangle(q[0], q[2], q[1]); m.AppendTriangle(q[0], q[3], q[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(q[i], q[j], p[j]); m.AppendTriangle(q[i], p[j], p[i]);
            }
            return m;
        }

        // the ratios of the thin triangles in a slit must be right: with the formula from before PR 4030 about half of these fills are refused, as they cross the surface or have a triangle without area
        [Fact]
        public void ANarrowSlit_IsFilled()
        {
            foreach (int seed in new[] { 1, 2, 3, 6, 9, 10, 11, 14, 16, 23 })
                foreach (Similarity s in Similarity.All()) {
                    if (s.Translation.Length > 0)
                        continue; // so far from the origin the coordinates have no room for a slit of this height
                    DMesh3 m = Invariance.Transformed(WithASlit(seed), s);
                    var loops = new MeshBoundaryLoops(m);
                    Assert.Single(loops);
                    Assert.True(new MinimalHoleFill(m, loops[0]).Apply(), seed + " " + s.Name);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(m) ?? "");
                    Assert.InRange(Invariance.Volume(m) / Math.Pow(s.Scale, 3), 1 - 1e-6, 1 + 1e-6);
                }
        }

        // a 2^k scale gives the same triangles
        [Fact]
        public void TheFill_IsTheSameAtEveryPowerOfTwo()
        {
            for (int v = 0; v < 98; v += 7) {
                DMesh3 given = WithTouchingHoles(v, true);
                if (given == null)
                    continue;
                var expected = new DMesh3(given);
                Assert.True(new MeshAutoRepair(expected).Apply());
                foreach (Similarity s in Similarity.All().Where(s => s.IsExact)) {
                    DMesh3 m = Invariance.Transformed(given, s);
                    Assert.True(new MeshAutoRepair(m).Apply());
                    Assert.Equal("", Invariance.Difference(Invariance.Transformed(expected, s), m));
                }
            }
        }
    }
}
