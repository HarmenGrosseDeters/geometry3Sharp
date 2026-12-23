using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3379 by the result alone (RoundingContactOrderTests: the repair and its counts): the rounded boundary of solids that touch
    /// along an edge does not cross itself in that edge. The exact union of the result with itself is the second judge.
    /// </summary>
    public class RoundingCrossedContactTests
    {
        [Theory]
        [InlineData("near", 2120)] [InlineData("near", 2311)] [InlineData("hollow", 2080)]
        public void TheUnionOfTouchingSolids_DoesNotCrossItselfInAnEdge(string family, int seed)
        {
            DMesh3[] solids = BooleanManySolidsCases.Make(family, seed, out _);
            var b = new ExactMeshBoolean(solids, w => w.Any(x => x > 0));
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            Assert.True(b.RoundingClean);
            Assert.Equal("", BooleanOracle.CleanReason(b.Result));
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(b.Result));

            var self = new ExactMeshBoolean(new[] { new DMesh3(b.Result) }, w => w[0] > 0) { SafeRounding = false, ComputeExactVertices = true };
            Assert.True(self.Compute(), self.Status + " " + self.Error);
            Assert.Equal("", SurfaceFingerprint.Difference(SurfaceFingerprint.Of(self.Result, self.ResultExactVertices), SurfaceFingerprint.Of(b.Result)));
        }
    }
}
