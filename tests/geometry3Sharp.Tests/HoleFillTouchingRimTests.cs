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
