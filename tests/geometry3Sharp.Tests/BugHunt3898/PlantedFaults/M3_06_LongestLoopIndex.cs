using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_06_LongestLoopIndex
    {
        // MaxVerticesLoopIndex: "Index of Loop with largest vertex count". Three separate parts of a grid are selected: one
        // triangle (3 border vertices), a 3 x 3 block (12) and a 1 x 1 block (4). The largest count is 12.
        [Fact]
        public void MaxVerticesLoopIndex_IsTheLoopWithMostVertices()
        {
            DMesh3 m = BugHuntMeshes.Grid(10);
            Func<double, double, double, int[]> block = (x, y, s) => m.TriangleIndices().Where(t => {
                Vector3d c = m.GetTriCentroid(t);
                return c.x > x && c.x < x + s && c.y > y && c.y < y + s;
            }).ToArray();
            int[] region = block(0, 0, 1).Take(1).Concat(block(2, 2, 3)).Concat(block(7, 7, 1)).ToArray();
            var loops = new MeshRegionBoundaryLoops(m, region);
            Assert.Equal(new[] { 3, 4, 12 }, loops.Select(l => l.VertexCount).OrderBy(n => n));
            Assert.Equal(12, loops[loops.MaxVerticesLoopIndex].VertexCount);
        }
    }
}
