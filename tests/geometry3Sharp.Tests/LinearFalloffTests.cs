using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> A falloff that is constant over the whole range (issue 3916, wave 3 package 3: N1) </summary>
    public class LinearFalloffTests
    {
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.5)]
        [InlineData(1.0)]
        [InlineData(2.0)]
        public void ConstantRangeOne_IsOneEverywhere(double t)
        {
            Assert.Equal(1.0, new LinearFalloff { ConstantRange = 1 }.FalloffT(t));
        }

        [Fact]
        public void ConstantRangeBelowOne_FallsToZeroAtTheEnd()
        {
            var falloff = new LinearFalloff { ConstantRange = 0.5 };
            Assert.Equal(1.0, falloff.FalloffT(0.5));
            Assert.Equal(0.5, falloff.FalloffT(0.75));
            Assert.Equal(0.0, falloff.FalloffT(1));
        }
    }
}
