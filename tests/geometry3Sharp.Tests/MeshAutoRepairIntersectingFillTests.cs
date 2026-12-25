using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3810: the minimal fill of a concave, curved hole cuts through the surface; the repair takes a fill that does not
    public class MeshAutoRepairIntersectingFillTests
    {
        // a prism over a C-shaped outline without its top, the rim of the top bent in z
        static DMesh3 IndentedOpenBox()
        {
            var poly = new Vector2d[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 1), new Vector2d(1, 1),
                new Vector2d(1, 3), new Vector2d(4, 3), new Vector2d(4, 4), new Vector2d(0, 4)
            };
            int n = poly.Length;
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 0));
            for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 2));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            int[,] bottom = { { 0, 2, 1 }, { 0, 3, 2 }, { 0, 4, 3 }, { 0, 7, 4 }, { 4, 6, 5 }, { 4, 7, 6 } };
            for (int k = 0; k < 6; ++k) m.AppendTriangle(bottom[k, 0], bottom[k, 1], bottom[k, 2]);
            m.SetVertex(n + 2, new Vector3d(4, 1, 1.5));
            m.SetVertex(n + 5, new Vector3d(4, 3, 1.5));
            m.SetVertex(n + 3, new Vector3d(1, 1, 2.5));
            m.SetVertex(n + 4, new Vector3d(1, 3, 2.5));
            return m;
        }

        static DMesh3 Repair(DMesh3 input, bool cleanup)
        {
            var repair = new MeshAutoRepair(new DMesh3(input)) { PostRepairCleanup = cleanup };
            Assert.True(repair.Apply());
            return repair.Mesh;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ConcaveHole_IsFilledWithoutIntersections(bool cleanup)
        {
            DMesh3 result = Repair(IndentedOpenBox(), cleanup);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result) ?? "");
            Assert.Equal(28, result.TriangleCount);
        }

        [Fact]
        public void ConcaveHole_IsFilledTheSameInEveryFrame()
        {
            DMesh3 reference = Repair(IndentedOpenBox(), false);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = IndentedOpenBox();
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
                DMesh3 result = Repair(moved, false);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(result) ?? "");
                Assert.Equal(reference.TriangleCount, result.TriangleCount);
                if (s.IsExact)
                    foreach (int t in reference.TriangleIndices())
                        Assert.Equal(reference.GetTriangle(t), result.GetTriangle(t));
            }
        }

        // the open box with a flat rim (the hole and its fill lie in one plane, so their bounding boxes have no height), and a
        // second solid in the notch that ends in that plane: a fill that bridges the notch lies on it
        static DMesh3 FlatOpenBoxWithABlockInTheNotch()
        {
            DMesh3 m = IndentedOpenBox();
            foreach (int v in new[] { 10, 11, 12, 13 }) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d(p.x, p.y, 2));
            }
            var block = new TrivialBox3Generator { Box = new Box3d(new Vector3d(2.75, 2, 1.5), new Vector3d(1, 0.75, 0.5)) };
            MeshEditor.Append(m, block.Generate().MakeDMesh());
            return m;
        }

        [Fact]
        public void FlatHole_IsFilledWithoutIntersections()
        {
            DMesh3 input = FlatOpenBoxWithABlockInTheNotch();
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(input));
            DMesh3 result = Repair(input, false);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result) ?? "");
        }
    }
}
