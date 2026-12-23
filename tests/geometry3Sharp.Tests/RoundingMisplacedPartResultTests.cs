using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3463 by the result alone (RoundingMisplacedPartTests: the step of the repair): the rounding of the coordinates put a part far thinner than a unit in
    /// the last place on the wrong side of the surface beside it, or turned it over. No triangles meet, so nothing was repaired, and the result overlapped
    /// itself with RoundingClean true.
    /// </summary>
    public class RoundingMisplacedPartResultTests
    {
        [Theory]
        [InlineData(20896, false)] [InlineData(27445, false)] [InlineData(157777, true)] [InlineData(222766, true)] [InlineData(253753, true)] [InlineData(259066, true)]
        public void AThinPartBesideTheSurface_DoesNotOverlapIt(int seed, bool above)
        {
            DMesh3[] solids = ThinPartCases.Beside(seed, above);
            ExactMeshBoolean.Operations op = above ? ExactMeshBoolean.Operations.Union : ExactMeshBoolean.Operations.Difference;
            foreach (bool strict in new[] { false, true }) {
                var b = new ExactMeshBoolean(solids[0], solids[1], op) { StrictRounding = strict };
                Assert.True(b.Compute(), b.Status + " " + b.Error);
                Assert.True(b.RoundingClean);
                Assert.True(b.Result.IsClosed());
                Assert.True(b.Result.TriangleCount >= solids[0].TriangleCount);
                Assert.Equal("", ExactPlaces.Wrong(b.Result));
                // (once more on the same instance: the same result)
                var first = new DMesh3(b.Result);
                Assert.True(b.Compute(), b.Status + " " + b.Error);
                Assert.True(first.IsSameMesh(b.Result, true, Epsilon: 0));
            }
        }

        // the same in every frame: a rotation rounds anew, so only the place is compared; the scales by 2^k bit for bit
        [Fact]
        public void InEveryFrame_NoPartOverlaps()
        {
            DMesh3[] solids = ThinPartCases.Beside(27445, false);
            DMesh3 plain = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3[] moved = solids.Select(m => {
                    var c = new DMesh3(m);
                    foreach (int v in c.VertexIndices())
                        c.SetVertex(v, s.Apply(c.GetVertex(v)));
                    return c;
                }).ToArray();
                var b = new ExactMeshBoolean(moved[0], moved[1], ExactMeshBoolean.Operations.Difference);
                Assert.True(b.Compute(), s + " " + b.Status + " " + b.Error);
                Assert.True(b.RoundingClean, s.Name);
                Assert.Equal("", ExactPlaces.Wrong(b.Result));
                if (s.Name == Similarity.Identity.Name)
                    plain = b.Result;
                if (s.IsExact) {
                    var back = new DMesh3(b.Result);
                    foreach (int v in back.VertexIndices())
                        back.SetVertex(v, back.GetVertex(v) / s.Scale);
                    Assert.True(plain.IsSameMesh(back, true, Epsilon: 0), s.Name);
                }
            }
        }
    }
}
