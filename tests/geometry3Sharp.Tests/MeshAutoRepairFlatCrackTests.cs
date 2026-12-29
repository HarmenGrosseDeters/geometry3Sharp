using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3809: a crack along a box edge whose two sides are split at different places was filled with triangles without area
    public class MeshAutoRepairFlatCrackTests
    {
        static DMesh3 CreaseTJunctionBox()
        {
            var m = new DMesh3();
            Vector3d[] pts = {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1),
                new Vector3d(0.3, 0, 1),    // on the front face, on the edge between it and the top
                new Vector3d(0.7, 0, 1),    // on the top face, on the same edge
            };
            foreach (var p in pts) m.AppendVertex(p);
            int[,] tris = {
                { 0, 2, 1 }, { 0, 3, 2 }, { 2, 3, 7 }, { 2, 7, 6 }, { 1, 2, 6 }, { 1, 6, 5 }, { 3, 0, 4 }, { 3, 4, 7 },
                { 0, 1, 8 }, { 0, 8, 4 }, { 1, 5, 8 }, { 4, 9, 7 }, { 9, 5, 6 }, { 9, 6, 7 }
            };
            for (int k = 0; k < tris.GetLength(0); ++k)
                m.AppendTriangle(tris[k, 0], tris[k, 1], tris[k, 2]);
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
        public void CrackSplitAtDifferentPlaces_IsClosedWithoutDegenerateTriangles(bool cleanup)
        {
            DMesh3 result = Repair(CreaseTJunctionBox(), cleanup);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result) ?? "");
        }

        [Fact]
        public void Crack_IsClosedTheSameInEveryFrame()
        {
            DMesh3 reference = Repair(CreaseTJunctionBox(), false);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = CreaseTJunctionBox();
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

        // the boundary of a triangle without area is a loop on one line, too, but no crack
        [Fact]
        public void TriangleWithoutAreaBesideASolid_LeavesACleanResult()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            int a = m.AppendVertex(new Vector3d(5, 0, 0)), b = m.AppendVertex(new Vector3d(6, 0, 0)), c = m.AppendVertex(new Vector3d(8, 0, 0));
            m.AppendTriangle(a, b, c);
            DMesh3 result = Repair(m, false);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result) ?? "");
            Assert.Equal(12, result.TriangleCount);
        }

        // two points on one side of the edge against one on the other: a split half is split again
        [Fact]
        public void CrackWithTwoPointsAgainstOne_IsClosedWithoutDegenerateTriangles()
        {
            DMesh3 m = CreaseTJunctionBox();
            int second = m.AppendVertex(new Vector3d(0.5, 0, 1));
            // the front side of the edge: 0 - 0.3 - 0.5 - 1 in place of 0 - 0.3 - 1
            foreach (int t in m.TriangleIndices().ToArray()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a == 1 && tv.b == 5 && tv.c == 8) {
                    m.RemoveTriangle(t, false, false);
                    break;
                }
            }
            m.AppendTriangle(1, 5, second);
            m.AppendTriangle(1, second, 8);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Repair(m, false)) ?? "");
        }

        // MeshRobustRepair and SolidBooleanPipeline set the flag: it keeps fills that cross the surface, but a crack is closed for them too (#4098)
        [Fact]
        public void ExactPipelines_GetTheCrackClosedToo()
        {
            var repair = new MeshAutoRepair(CreaseTJunctionBox()) { KeepIntersectingFills = true };
            Assert.True(repair.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh) ?? "");
        }
    }
}
