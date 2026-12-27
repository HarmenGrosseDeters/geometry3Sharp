using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4098, a door frame of a real model: the front of a frame is missing around its opening. The hole is long and narrow and runs around the opening, and its fill covered the opening
    // twice, there and back
    public class MeshAutoRepairFoldsTests
    {
        // a frame of 10 x 10, width w and depth 1; without: how many of the four sides of its front are missing, all in one hole. bend: how far the front of the inner edge lies back
        static DMesh3 Frame(double w, int without, double bend)
        {
            var m = new DMesh3();
            var at = new int[4, 4];
            for (int i = 0; i < 4; ++i) {
                double x = i == 1 || i == 2 ? 1 : 0, y = i >= 2 ? 1 : 0;
                double u = w + (10 - 2 * w) * x, v = w + (10 - 2 * w) * y;
                at[0, i] = m.AppendVertex(new Vector3d(10 * x, 10 * y, 0));
                at[1, i] = m.AppendVertex(new Vector3d(u, v, bend));
                at[2, i] = m.AppendVertex(new Vector3d(u, v, 1));
                at[3, i] = m.AppendVertex(new Vector3d(10 * x, 10 * y, 1));
            }
            for (int r = 0; r < 4; ++r)
                for (int i = 0; i < 4; ++i) {
                    if (r == 0 && i < without)
                        continue;
                    int a = at[r, i], b = at[r, (i + 1) % 4], c = at[(r + 1) % 4, (i + 1) % 4], d = at[(r + 1) % 4, i];
                    m.AppendTriangle(a, c, b);
                    m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static Vector2d VolumeArea(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex);

        public static IEnumerable<object[]> Frames()
        {
            foreach (double w in new[] { 0.1, 0.5, 1.5 })
                foreach (int without in new[] { 1, 2, 3 })
                    foreach (double bend in new[] { 0, 0.05, 0.3 })
                        yield return new object[] { w, without, bend };
        }

        static void AssertFrame(DMesh3 clean, DMesh3 result)
        {
            Vector2d c = VolumeArea(clean), r = VolumeArea(result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
            Assert.InRange(r.x / c.x, 1 - 1e-6, 1 + 1e-6);
            Assert.InRange(r.y / c.y, 1 - 1e-6, 1 + 1e-6);
        }

        // (on the old code the frames of width 0.5 with two sides missing and a bend had 1.8 times the area)
        [Theory]
        [MemberData(nameof(Frames))]
        public void AHoleAroundAnOpening_IsFilledWithoutCoveringIt(double w, int without, double bend)
        {
            var repair = new MeshAutoRepair(Frame(w, without, bend));
            Assert.True(repair.Apply());
            AssertFrame(Frame(w, 0, bend), repair.Mesh);
        }

        [Fact]
        public void AHoleAroundAnOpening_IsFilledTheSameInEveryFrame()
        {
            DMesh3 reference = null;
            foreach (Similarity s in Similarity.All()) {
                var repair = new MeshAutoRepair(Invariance.Transformed(Frame(0.5, 2, 0.3), s));
                Assert.True(repair.Apply());
                Assert.True(repair.FoldedFillsForTests > 0 || s.IsExact == false);      // (in a turned frame the first fill can be another one)
                AssertFrame(Invariance.Transformed(Frame(0.5, 0, 0.3), s), repair.Mesh);
                reference = reference ?? repair.Mesh;
                Assert.Equal(reference.TriangleCount, repair.Mesh.TriangleCount);
                if (s.IsExact)
                    foreach (int t in reference.TriangleIndices())
                        Assert.Equal(reference.GetTriangle(t), repair.Mesh.GetTriangle(t));
            }
        }

        // a tube whose ends are slits: the way along three sides of a rectangle of 100 x width and back beside it. A narrow one covers no opening, and its fill stays as it is: with the
        // smallest fill of such slits a real model got gaps without a volume inside its solids
        [Theory]
        [InlineData(1.0, 0.01, 0)]
        [InlineData(40.0, 0.01, 2)]
        [InlineData(40.0, 10.0, 2)]      // (a flat hole whose fill has four times its area)
        public void OnlyAWideOpening_CountsAsCovered(double width, double g, int replaced)
        {
            var p = new[] { new Vector2d(0, 0), new Vector2d(width, 0), new Vector2d(width, 100), new Vector2d(0, 100), new Vector2d(0, 100 - g), new Vector2d(width - g, 100 - g),
                new Vector2d(width - g, g), new Vector2d(0, g) };
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                foreach (Vector2d q in p)
                    m.AppendVertex(new Vector3d(q.x, q.y, 5 * k));
            for (int i = 0; i < p.Length; ++i) {
                int j = (i + 1) % p.Length;
                m.AppendTriangle(i, j, p.Length + j);
                m.AppendTriangle(i, p.Length + j, p.Length + i);
            }
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.Equal(replaced, repair.FoldedFillsForTests);
        }

        // the smallest triangulation of a dented square runs from the dent to the opposite corner; where the mesh has that edge already it takes another way
        [Fact]
        public void AnEdgeThatTheMeshHas_IsNoChordOfTheFill()
        {
            var p = new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 4, 0), new Vector3d(1, 1, 0.5) };
            var loop = new[] { 0, 1, 2, 3 };
            foreach (bool edge in new[] { false, true }) {
                var m = new DMesh3();
                foreach (Vector3d q in p)
                    m.AppendVertex(q);
                int side = m.AppendVertex(new Vector3d(2, 0, -3));
                if (edge)
                    m.AppendTriangle(1, 3, side);
                List<Index3i> fill = new MeshAutoRepair(m).least_area_fill(loop, p, new HashSet<int>(), out _);
                Assert.Equal(2, fill.Count);
                Assert.Equal(edge == false, fill.TrueForAll(t => t.array.Contains(1) && t.array.Contains(3)));
            }
        }
    }
}
