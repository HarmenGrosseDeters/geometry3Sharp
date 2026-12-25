using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class Circle2dOpenContractTests
    {
        [Fact]
        public void SampleDegAndSampleRad_ReversedCircle_MatchReversedOrientation()
        {
            // Circle2d documents IsReversed as "use cw orientation instead of ccw".
            // SampleT and SampleArcLength negate the angle when IsReversed is true, so at a quarter-turn
            // they return (0, -5). SampleDeg(90) and SampleRad(pi/2) ignore IsReversed and return (0, +5),
            // and their comments do not specify whether angles follow IsReversed or fixed CCW polar angle.
            Circle2d circle = new Circle2d(Vector2d.Zero, 5.0);
            circle.Reverse();

            Vector2d expectedQuarterCW = circle.SampleT(0.25); // (0, -5)
            Assert.Equal(0.0, expectedQuarterCW.x, 12);
            Assert.Equal(-5.0, expectedQuarterCW.y, 12);

            Vector2d fromDeg = circle.SampleDeg(90.0);
            Vector2d fromRad = circle.SampleRad(Math.PI * 0.5);

            Assert.Equal(expectedQuarterCW.x, fromDeg.x, 12);
            Assert.Equal(expectedQuarterCW.y, fromDeg.y, 12);
            Assert.Equal(expectedQuarterCW.x, fromRad.x, 12);
            Assert.Equal(expectedQuarterCW.y, fromRad.y, 12);
        }
    }
}
