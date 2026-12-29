using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3810: the minimal fill of a concave, curved hole cuts through the surface; the repair takes a fill that does not
    public class MeshAutoRepairIntersectingFillTests
    {
        // a prism over a C-shaped outline without its top, the rim of the top bent in z
        internal static DMesh3 IndentedOpenBox()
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

        static DMesh3 Block(double x, double y, double z, double hx, double hy, double hz)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, y, z), new Vector3d(hx, hy, hz)) };
            return g.Generate().MakeDMesh();
        }

        // a box without its top, the rim heights 2, 2.6, 2, 2.6, and a block where one diagonal of the rim passes
        [Fact]
        public void HoleOfFourCorners_IsFilledWithoutIntersections()
        {
            var m = new DMesh3();
            double[] x = { 0, 4, 4, 0 }, y = { 0, 0, 4, 4 }, top = { 2, 2.6, 2, 2.6 };
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(x[i], y[i], 0));
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(x[i], y[i], top[i]));
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(i, j, 4 + j);
                m.AppendTriangle(i, 4 + j, 4 + i);
            }
            m.AppendTriangle(0, 2, 1);
            m.AppendTriangle(0, 3, 2);
            MeshEditor.Append(m, Block(2, 2, 2, 0.1, 0.12, 0.04));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(Repair(m, false)));
        }

        static DMesh3 OpenHexagonalPrism(params double[] top)
        {
            double[] x = { 0, 2, 4, 4, 2, 0 }, y = { 0, -0.5, 0, 4, 4.5, 4 };
            var m = new DMesh3();
            for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(x[i], y[i], 0));
            for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(x[i], y[i], top[i]));
            for (int i = 0; i < 6; ++i) {
                int j = (i + 1) % 6;
                m.AppendTriangle(i, j, 6 + j);
                m.AppendTriangle(i, 6 + j, 6 + i);
            }
            for (int i = 1; i < 5; ++i) m.AppendTriangle(0, i + 1, i);
            return m;
        }

        // only the fill that meets the mesh is replaced: a second box beside the first one keeps the triangles it gets alone
        [Fact]
        public void OtherFills_AreLeftAsTheyAre()
        {
            // (a hexagonal rim whose minimal fill is clean and is not the Liepa fill)
            DMesh3 other = OpenHexagonalPrism(2.3, 2, 2.6, 3, 3, 2.6);
            MeshTransforms.Translate(other, new Vector3d(10, 0, 0));
            DMesh3 both = IndentedOpenBox();
            MeshEditor.Append(both, other);
            DMesh3 result = Repair(both, false), alone = Repair(other, false);
            var triangles = new HashSet<(Vector3d, Vector3d, Vector3d)>(result.TriangleIndices().Select(t => Corners(result, t)));
            Assert.All(alone.TriangleIndices(), t => Assert.Contains(Corners(alone, t), triangles));
        }

        static (Vector3d, Vector3d, Vector3d) Corners(DMesh3 m, int t)
        {
            var v = new Vector3d[3];
            m.GetTriVertices(t, ref v[0], ref v[1], ref v[2]);
            Array.Sort(v, (a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y != b.y ? a.y.CompareTo(b.y) : a.z.CompareTo(b.z));
            return (v[0], v[1], v[2]);
        }

        // a spike through the spine of the C: every fill meets it, so the old fill is put back, in its group
        [Fact]
        public void HoleWithoutACleanFill_KeepsItsFill_AndTheGroups()
        {
            DMesh3 m = IndentedOpenBox();
            MeshEditor.Append(m, Block(0.5, 2, 2.25, 0.05, 0.05, 0.75));
            m.EnableTriangleGroups(1);
            foreach (int t in m.TriangleIndices()) m.SetTriangleGroup(t, 1);
            DMesh3 result = Repair(m, false);
            Assert.True(result.IsClosed());
            Assert.True(MeshRepairMetrics.SelfIntersections(result) > 0);
            Assert.All(result.TriangleIndices(), t => Assert.True(result.GetTriangleGroup(t) >= 0));
        }

        [Fact]
        public void RobustRepair_KeepsTheMinimalFills()
        {
            var kept = new List<bool>();
            var repair = new MeshRobustRepair(IndentedOpenBox()) { ConfigureRepair = r => { if (r.Mesh.TriangleCount > 0) kept.Add(r.KeepIntersectingFills); } };
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.NotEmpty(kept);
            Assert.DoesNotContain(false, kept);
        }

        // the pipeline's repaired copy keeps the minimal fill, so it still crosses itself here, which the pipeline refuses
        [Fact]
        public void Pipeline_KeepsTheMinimalFills()
        {
            var p = new SolidBooleanPipeline(IndentedOpenBox(), Block(10, 0, 0, 1, 1, 1), ExactMeshBoolean.Operations.Union) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair };
            Assert.False(p.Compute());
            Assert.Contains("self-intersecting", p.Error);
        }

        // a coarse ring of 18 triangles with five removed: the minimal fill that cuts has a new vertex, which goes with it
        [Fact]
        public void FillWithANewVertex_IsReplaced_AndItsVertexRemoved()
        {
            var m = new DMesh3();
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) {
                    double u = 2 * Math.PI * i / 3, v = 2 * Math.PI * j / 3, r = 1 + 0.4 * Math.Cos(v);
                    m.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), 0.4 * Math.Sin(v)));
                }
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) {
                    int a = i * 3 + j, b = (i + 1) % 3 * 3 + j, c = (i + 1) % 3 * 3 + (j + 1) % 3, d = i * 3 + (j + 1) % 3;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            foreach (int t in new[] { 0, 1, 2, 3, 17 })
                m.RemoveTriangle(t, false, false);
            DMesh3 result = Repair(m, false);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(result));
            Assert.Equal(9, result.VertexCount);
            Assert.All(result.VertexIndices(), v => Assert.True(result.GetVtxEdgeCount(v) > 0));
        }
    }
}
