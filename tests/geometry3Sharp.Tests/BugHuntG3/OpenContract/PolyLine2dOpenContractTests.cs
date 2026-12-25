using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class PolyLine2dOpenContractTests
    {
        [Fact]
        public void GetTangent_RepeatedStartVertex_ShouldReturnOutgoingDirection()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(1, 0)
            });

            Vector2d t = pline.GetTangent(0);

            Assert.Equal(new Vector2d(1, 0), t);
        }

        [Fact]
        public void MakeBoxSpiral_ZeroLength_ShouldNotCreateLongSpiral()
        {
            PolyLine2d spiral = PolyLine2d.MakeBoxSpiral(Vector2d.Zero, len: 0.0, spacing: 2.0);

            Assert.True(spiral.ArcLength == 0.0,
                $"Expected ArcLength=0 for len=0, got ArcLength={spiral.ArcLength} (VertexCount={spiral.VertexCount}).");
        }
    }
}
