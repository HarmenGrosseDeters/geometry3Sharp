using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M1_02_CircleTilingRight
    {
        // XML doc of BoundedCircleTiling2: "hex-grid tiling of circles inside bounds"; only a single column may overflow.
        // Circles of diameter 2 in a box 6 wide: 3 fit in an even row, a row shifted by half a step holds 2 (1 + 2 * 2 = 5 <= 6 < 7).
        [Fact]
        public void ShiftedCircleRows_StayInsideTheBoundsOnTheRight()
        {
            var element = new AxisAlignedBox2d(0, 0, 2, 2);
            var bounds = new AxisAlignedBox2d(0, 0, 6, 10);
            List<Vector2d> t = TilingUtil.BoundedCircleTiling2(element, bounds, 0);
            double right = t.Max(v => v.x) + 2;
            Assert.True(right <= 6 + 1e-9, $"the right end of the longest row is at {right}, the bounds end at 6");
        }
    }
}
