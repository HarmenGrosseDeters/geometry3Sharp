using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M1_11_NeedleTriangle
    {
        // The lowest vertex p of b is 1e-5 above a point inside the needle a (100 long, 1e-3 wide, in the plane z = 0) and the rest of b is
        // higher: the distance is 1e-5. The needle's angle, 1e-5, is above the sliver limit of 1e-6 named in DistPoint3Triangle3.
        [Fact]
        public void TriangleHoveringOverANeedle_HasTheHeightAsDistance()
        {
            var a = new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(100, 0, 0), new Vector3d(100, 1e-3, 0));
            var p = new Vector3d(70.3, 3.5e-4, 1e-5);
            var b = new Triangle3d(p, new Vector3d(71.3, 3.5e-4, 1), new Vector3d(70.3, 1, 1));
            double d = new DistTriangle3Triangle3(a, b).Get();
            Assert.True(Math.Abs(d - 1e-5) < 1e-6, $"distance {d}, the height is 1e-5");
        }
    }
}
