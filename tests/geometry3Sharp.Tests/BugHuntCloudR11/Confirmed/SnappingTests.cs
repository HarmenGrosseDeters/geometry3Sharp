using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise: the name, "SnapToIncrement" (the nearest multiple of the increment; the code rounds up only if the remainder is above half).
    // Input: 1.0 with increment 0.1. Exact: 1.0 = 10 * 0.1 is on the grid, so 1.0 (|error| of any nearest multiple <= 0.05).
    // Code: (long)(1.0 / 0.1) = 10, but 1.0 % 0.1 = 0.09999999999999995 > 0.05, so 11 increments: 1.1.
    // Not rounding: 1.0 plus or minus one ulp gives 1.0.
    public class HelpA_01_SnapToIncrementOneTooHigh
    {
        [Theory]
        [InlineData(1.0, 0.1)]      // code: 1.1
        [InlineData(0.5, 0.1)]      // code: 0.6
        [InlineData(-1.0, 0.1)]     // code: -1.1
        [InlineData(0.25, 0.05)]    // code: 0.3
        [InlineData(3.0, 0.2)]      // code: 3.2
        public void MultipleOfTheIncrementStays(double value, double increment)
        {
            double actual = Snapping.SnapToIncrement(value, increment);
            Assert.True(Math.Abs(actual - value) < 1e-9,
                "SnapToIncrement(" + value.ToString("R", CultureInfo.InvariantCulture) + ", " + increment.ToString("R", CultureInfo.InvariantCulture)
                + "): expected " + value.ToString("R", CultureInfo.InvariantCulture) + ", actual " + actual.ToString("R", CultureInfo.InvariantCulture));
        }
    }
}
