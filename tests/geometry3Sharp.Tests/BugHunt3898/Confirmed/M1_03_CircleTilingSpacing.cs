using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M1_03_CircleTilingSpacing
    {
        // XML doc of BoundedCircleTiling2: tiling of circles "with spacing between elements".
        // The gap between two circles is the distance of their centres minus the diameter; it must be at least the spacing for every pair.
        [Fact]
        public void EveryPairOfCircles_KeepsTheSpacing()
        {
            var element = new AxisAlignedBox2d(0, 0, 2, 2);
            var bounds = new AxisAlignedBox2d(0, 0, 20, 20);
            List<Vector2d> t = TilingUtil.BoundedCircleTiling2(element, bounds, 1);
            double gap = double.MaxValue;
            for (int i = 0; i < t.Count; ++i)
                for (int j = 0; j < i; ++j) gap = Math.Min(gap, (t[i] - t[j]).Length - 2);
            Assert.True(gap >= 1 - 1e-9, $"the smallest gap is {gap}, the spacing is 1");
        }
    }
}
