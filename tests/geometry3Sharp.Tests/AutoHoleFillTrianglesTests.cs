using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // AutoHoleFill.FillTriangles was declared but never assigned (#4683)
    public class AutoHoleFillTrianglesTests
    {
        static DMesh3 SphereWithHole()
        {
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 8 };
            DMesh3 m = g.Generate().MakeDMesh();
            foreach (int t in m.VtxTrianglesItr(0).ToArray())
                m.RemoveTriangle(t, true, false);
            return m;
        }

        [Theory]
        [InlineData(false, null, "minimal")]
        [InlineData(true, null, "liepa")]
        [InlineData(true, 3, "smoothed")]
        public void FillTrianglesAreTheNewTriangles(bool skipMinimal, int? liepaMaxLoop, string filler)
        {
            DMesh3 m = SphereWithHole();
            var before = m.TriangleIndices().Select(t => m.GetTriangle(t)).ToHashSet();
            var fill = new AutoHoleFill(m, new MeshBoundaryLoops(m).Loops[0]) { SkipMinimal = skipMinimal, LiepaMaxLoopVertices = liepaMaxLoop };
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Equal(filler, fill.UsedFill);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.NotEmpty(fill.FillTriangles);
            var added = m.TriangleIndices().Where(t => before.Contains(m.GetTriangle(t)) == false).OrderBy(t => t);
            Assert.Equal(added, fill.FillTriangles.OrderBy(t => t));
            Assert.Equal(0, fill.FlatTriangleCount);
        }
    }
}
