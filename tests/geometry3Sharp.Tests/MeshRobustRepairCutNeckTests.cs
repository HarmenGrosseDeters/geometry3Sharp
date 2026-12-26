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
    }
}
