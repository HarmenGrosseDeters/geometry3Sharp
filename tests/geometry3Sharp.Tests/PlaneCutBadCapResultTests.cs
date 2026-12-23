using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3366: MeshPlaneCut.FillHoles returned true for caps that lie on each other. Uses only the API from before CapNotClean, so that it
    /// also compiles against the older library and fails there; the other cases are in PlaneCutBadCapTests.
    /// </summary>
    public class PlaneCutBadCapResultTests
    {
        static bool FillCut(double x0, double x1)
        {
            var mesh = new DMesh3();
            foreach (AxisAlignedBox3d box in new[] { new AxisAlignedBox3d(0, 0, 0, 4, 4, 2), new AxisAlignedBox3d(x0, 1, -1, x1, 2, 2) })
                MeshEditor.Append(mesh, new TrivialBox3Generator() { Box = new Box3d(box), NoSharedVertices = false }.Generate().MakeDMesh());
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 1), Vector3d.AxisZ);
            Assert.True(cut.Cut());
            return cut.FillHoles();
        }

        [Theory]
        [InlineData(1, 3)]      // one section inside the other
        [InlineData(3, 6)]      // partly over each other
        public void FillHoles_ReturnsFalse_WhereCapsLieOnEachOther(double x0, double x1)
        {
            Assert.False(FillCut(x0, x1));
        }

        [Fact]
        public void FillHoles_ReturnsTrue_ForBoxesSideBySide()
        {
            Assert.True(FillCut(4, 6));
        }
    }
}
