using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_11_LoopVisitsVertexTwice
    {
        // MeshRegionBoundaryLoops: "Each loop is a simple cycle (bowtie vertices split walks into simple loops)": no loop has a
        // vertex twice. The region is 8 triangles of a consistently oriented 5 x 5 grid; three of its corners meet at vertex 19.
        [Fact]
        public void Compute_EveryLoopIsASimpleCycle()
        {
            DMesh3 m = BugHuntMeshes.Grid(5);
            var loops = new MeshRegionBoundaryLoops(m, new[] { 20, 24, 26, 30, 32, 35, 36, 46 });
            foreach (EdgeLoop loop in loops)
                Assert.True(loop.Vertices.Distinct().Count() == loop.Vertices.Length, "loop " + string.Join(" ", loop.Vertices));
        }
    }
}
