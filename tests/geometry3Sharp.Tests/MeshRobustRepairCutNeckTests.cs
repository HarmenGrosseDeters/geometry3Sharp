using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // where MeshRobustRepair does not cut a neck of the surface (cut_neck)
    public class MeshRobustRepairCutNeckTests
    {
        // a neck with a real cross section holds the parts together
        [Fact]
        public void ANeckWithAnAreaStays()
        {
            DMesh3 m = MeshRobustRepairNeckTests.Hourglass(2e-5);
            int n = m.TriangleCount;
            Assert.False(MeshRobustRepair.cut_neck(m, new Index2i(6, 7), 1e-4, 1e-12));
            Assert.Equal(n, m.TriangleCount);
            Assert.False(MeshRobustRepair.cut_neck(m, new Index2i(6, 7), 1e-5, 1e-8));      // (too long to be collapsed)
            Assert.True(MeshRobustRepair.cut_neck(m, new Index2i(6, 7), 1e-4, 1e-8));
            Assert.Equal(n + 2, m.TriangleCount);
            // (closed, and all triangles run the same way)
            Assert.True(m.IsClosed());
            foreach (int e in m.EdgeIndices()) {
                Index2i v = m.GetEdgeV(e), t = m.GetEdgeT(e);
                Assert.NotEqual(Runs(m, t.a, v), Runs(m, t.b, v));
            }
        }

        // the triangle has the edge in this direction
        static bool Runs(DMesh3 m, int tid, Index2i edge)
        {
            Index3i t = m.GetTriangle(tid);
            return Enumerable.Range(0, 3).Any(k => t[k] == edge.a && t[(k + 1) % 3] == edge.b);
        }

        // each side keeps its triangle groups, and its lid gets the group of that side
        [Theory]
        [InlineData(6, 7)]
        [InlineData(7, 6)]
        public void EachSideKeepsItsTriangleGroups(int a, int b)
        {
            DMesh3 m = MeshRobustRepairNeckTests.Hourglass(1e-9);
            m.EnableTriangleGroups();
            foreach (int t in m.TriangleIndices())
                m.SetTriangleGroup(t, m.GetTriCentroid(t).z < 0 ? 1 : 2);
            Assert.True(MeshRobustRepair.cut_neck(m, new Index2i(a, b), 1e-4, 1e-12));
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            Assert.Equal(2, parts.Count);
            foreach (var part in parts.Components) {
                int side = part.Indices.Sum(t => m.GetTriCentroid(t).z) < 0 ? 1 : 2;
                Assert.All(part.Indices, t => Assert.Equal(side, m.GetTriangleGroup(t)));
            }
        }

        // at an open edge there are no two sides to close
        [Fact]
        public void ANeckAtAnOpenEdgeStays()
        {
            DMesh3 m = MeshRobustRepairNeckTests.Hourglass(1e-9);
            m.RemoveTriangle(m.VtxTrianglesItr(8).First(t => m.GetTriangle(t).array.Count(v => v >= 6 && v <= 8) == 1));
            Assert.False(m.IsClosed());
            int n = m.TriangleCount;
            Assert.False(MeshRobustRepair.cut_neck(m, new Index2i(6, 7), 1e-4, 1e-12));
            Assert.Equal(n, m.TriangleCount);
        }

        // three edges that are a triangle of the surface are no neck
        [Fact]
        public void ASmallTriangleOfTheSurfaceStays()
        {
            // (the small one as the first and as the last of the triangles)
            var triangles = new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(2, 0, 3) };
            foreach (bool last in new[] { false, true }) {
                var m = new DMesh3();
                foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(1e-9, 0, 0), new Vector3d(0, 1e-9, 0), new Vector3d(0, 0, 1) })
                    m.AppendVertex(v);
                foreach (var t in last ? triangles.Reverse() : triangles)
                    m.AppendTriangle(t);
                foreach (var ends in new[] { new Index2i(0, 1), new Index2i(1, 0), new Index2i(1, 2), new Index2i(2, 1), new Index2i(2, 0), new Index2i(0, 2) })
                    Assert.False(MeshRobustRepair.cut_neck(m, ends, 1e-4, 1e-12));
                Assert.Equal(4, m.TriangleCount);
            }
        }

        // three bodies that touch in a ring, each at one point of the next: the edges between the points go around nothing (without the check the way around a point never ends)
        [Fact]
        public void ThreeBodiesThatTouchInARingStay()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(1e-9, 0, 0), new Vector3d(0, 1e-9, 0) })
                m.AppendVertex(v);
            for (int k = 0; k < 3; ++k) {
                int a = k, b = (k + 1) % 3, c = m.AppendVertex(new Vector3d(k, 1, 1)), d = m.AppendVertex(new Vector3d(k, 2, 1));
                foreach (var t in new[] { new Index3i(a, b, c), new Index3i(b, a, d), new Index3i(c, b, d), new Index3i(a, c, d) })
                    Assert.True(m.AppendTriangle(t) >= 0);
            }
            Assert.True(m.IsClosed());
            Assert.False(MeshRobustRepair.cut_neck(m, new Index2i(0, 1), 1e-4, 1e-12));
            Assert.Equal(12, m.TriangleCount);
        }
    }
}
