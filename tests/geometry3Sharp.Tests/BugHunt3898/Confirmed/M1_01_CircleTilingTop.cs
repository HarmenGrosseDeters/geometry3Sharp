using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M1_01_CircleTilingTop
    {
        // XML doc of BoundedCircleTiling2: "hex-grid tiling of circles inside bounds"; only a single row may overflow.
        // Circles of diameter 2 in a box 3.5 high: two hex rows are sqrt(3) apart and need 2 + sqrt(3) = 3.73, so one row fits.
        [Fact]
        public void CircleRows_StayInsideTheBoundsAtTheTop()
        {
            var element = new AxisAlignedBox2d(0, 0, 2, 2);
            var bounds = new AxisAlignedBox2d(0, 0, 6, 3.5);
            List<Vector2d> t = TilingUtil.BoundedCircleTiling2(element, bounds, 0);
            double top = t.Max(v => v.y) + 2;
            Assert.True(top <= 3.5 + 1e-9, $"the top of the last row is at {top}, the bounds end at 3.5");
        }
    }
}
