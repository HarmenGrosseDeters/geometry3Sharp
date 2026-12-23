using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3463 by the result alone (RoundingPartJumpTests: the repair and its edits): a small separate part beside the surface of a Boolean result stays
    /// where it is. One edit of the rounding repair could move the surface across it, and the result overlapped itself with RoundingClean true.
    /// </summary>
    public class RoundingPartJumpResultTests
    {
        // (111694: the rounding makes the part cross the surface, and the repair moved the surface to the wrong side of it. The others: a jump)
        [Theory]
        [InlineData(101533)] [InlineData(300681)] [InlineData(1000289)] [InlineData(1002377)] [InlineData(1003648)] [InlineData(1004556)] [InlineData(1004598)]
        [InlineData(1004666)] [InlineData(1005326)] [InlineData(3003262)] [InlineData(3004159)] [InlineData(111694)]
        // (a part of numerically zero volume at the jump, to which later edits give a volume again: right before, too)
        [InlineData(1003735)] [InlineData(1002883, ExactMeshBoolean.Operations.Difference)]
        public void TheResultWithThinSolids_DoesNotOverlapItself(int seed, ExactMeshBoolean.Operations op = ExactMeshBoolean.Operations.Union)
        {
            DMesh3[] solids = ThinPartCases.Make(seed);
            foreach (bool strict in new[] { false, true }) {
                var b = new ExactMeshBoolean(solids[0], solids[1], op) { StrictRounding = strict };
                Assert.True(b.Compute(), b.Status + " " + b.Error);
                Assert.True(b.RoundingClean);
                Assert.True(b.Result.IsClosed());
                Assert.Equal("", ThinPartCases.WrongPlaces(b.Result));
                // (once more on the same instance: the same result)
                var first = new DMesh3(b.Result);
                Assert.True(b.Compute(), b.Status + " " + b.Error);
                Assert.True(first.IsSameMesh(b.Result, true, Epsilon: 0));
            }
        }
    }
}
