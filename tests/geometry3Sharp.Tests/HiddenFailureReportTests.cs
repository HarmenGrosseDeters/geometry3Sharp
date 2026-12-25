using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> failures that were swallowed are named </summary>
    public class HiddenFailureReportTests
    {
        [Fact]
        public void SolidPlaneCut_NamesWhyTheMergedSolidIsMissing()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3 broken = new DMesh3(box);
            broken.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            var cut = new SolidPlaneCut(broken, Vector3d.Zero, Vector3d.AxisZ);
            Assert.False(cut.has_volume_of_merged(box, Vector3d.AxisZ, box.CachedBounds));
            Assert.Contains("could not be computed: ", cut.MergedProblem);
            Assert.False(cut.MergedProblem.EndsWith(": "), cut.MergedProblem);
        }

        [Fact]
        public void SolidPlaneCut_ForgetsTheReasonOnTheNextCompute()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            var cut = new SolidPlaneCut(box, Vector3d.Zero, Vector3d.AxisZ) { MergedProblem = "old" };
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal("", cut.MergedProblem);
        }

        [Theory]
        [InlineData(false, 0)]
        [InlineData(true, 1)]
        public void RemoveOccludedTriangles_CountsUnfilledHoles(bool fail, int expected)
        {
            DMesh3 open = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            open.RemoveTriangle(0);
            var remove = new RemoveOccludedTriangles(open) { InsideMode = RemoveOccludedTriangles.CalculationMode.RayParity, FailHoleFills = fail };
            Assert.True(remove.Apply());
            Assert.Equal(expected, remove.UnfilledHoles);
        }
    }
}
