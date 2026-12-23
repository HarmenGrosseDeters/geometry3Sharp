using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class LigniteClipmapTests
    {
        /// <summary> the default fine area keeps the rings the demo always drew on the 10 km region </summary>
        [Fact]
        public void TheDefaultDrawsTheSameRingsAsBefore()
        {
            Assert.Equal(128, ClipmapLayout.CenterCells(ClipmapLayout.DefaultFineRadius));
            Assert.Equal(new float[] { 1, 2, 4, 8, 16, 32, 64, 128, 256 }, ClipmapLayout.Steps(64, 10000));
        }

        /// <summary> a wider centre drops the rings inside it, leaves no gap to the first ring and still reaches the edge </summary>
        [Theory]
        [InlineData(64)]
        [InlineData(128)]
        [InlineData(256)]
        public void RingsJoinTheCentreAndReachTheEdge(int radius)
        {
            var steps = ClipmapLayout.Steps(radius, 10000);
            Assert.Equal(2 * radius, ClipmapLayout.CenterCells(radius));
            Assert.Equal(1f, steps[0]);
            // a ring has its hole from -(cells/4 - 2) to +(cells/4 - 2) steps and is snapped to its own step
            float hole = (ClipmapLayout.RingCells / 4 - 2) * steps[1];
            Assert.True(hole + steps[1] / 2 + 0.5f < radius, "gap between centre and first ring");
            Assert.True(ClipmapLayout.RingCells / 2 * steps[1] > radius, "first ring lies inside the centre");
            for (int i = 2; i < steps.Count; ++i) Assert.Equal(2 * steps[i - 1], steps[i]);
            Assert.True(ClipmapLayout.RingCells / 2 * steps[steps.Count - 1] >= 10000);
        }
    }
}
