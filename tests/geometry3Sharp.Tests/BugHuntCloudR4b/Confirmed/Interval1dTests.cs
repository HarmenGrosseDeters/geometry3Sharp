using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    // Promise: interval * f is the interval of all x * f; for the empty interval that is empty (Empty * 2, Empty * -1, Empty + 1 stay empty).
    // Input: Interval1d.Empty * 0. Exact: no point, so Contains(0) is false, and Contain(5) afterwards gives [5,5].
    // Returned: (MaxValue * 0, -MaxValue * 0) = [0,-0], Contains(0) is true, Contain(5) gives [0,5].
    // Sibling Interval1i: Empty * 2 = (2 * int.MaxValue, -2 * int.MaxValue) wraps to [-2,2]; Empty + 1 wraps to [int.MinValue, int.MinValue + 2].
    public class IntervalA_02_EmptyTimesFactor
    {
        [Fact]
        public void EmptyTimesZero_StaysEmpty()
        {
            Interval1d scaled = Interval1d.Empty * 0.0;
            bool containsZero = scaled.Contains(0);
            scaled.Contain(5);
            Assert.True(containsZero == false && scaled.a == 5 && scaled.b == 5,
                "expected Contains(0) = false, then [5,5]; actual Contains(0) = " + containsZero + ", then " + scaled);
        }

        [Fact]
        public void IntegerSibling_EmptyTimesTwoAndPlusOne_StayEmpty()
        {
            int timesTwo = (Interval1i.Empty * 2).Count();
            int plusOne = (Interval1i.Empty + 1).Take(10).Count();
            Assert.True(timesTwo == 0 && plusOne == 0,
                "expected 0 and 0 integers in the interval, actual " + timesTwo + " and " + plusOne);
        }
    }
}
