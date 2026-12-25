using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    // Box2d(Segment2d): a zero-length segment gives a box whose two axes are (0,0).
    // Promise (Box2.cs, top of the struct): "A box has center C, axis directions U[0] and U[1] (perpendicular and unit-length vectors)".
    public class Box2B_01_SegmentPointBox
    {
        static Box2d PointBox(double x, double y)
        {
            Vector2d p = new Vector2d(x, y);
            return new Box2d(new Segment2d(p, p));
        }

        // Input: segment (3,4)-(3,4). Exact: both axes have length 1 (any direction). Code: length 0.
        [Fact]
        public void AxesAreUnitLength()
        {
            Box2d box = PointBox(3, 4);
            Assert.True(Math.Abs(box.AxisX.Length - 1) < 1e-12 && Math.Abs(box.AxisY.Length - 1) < 1e-12,
                "axis lengths: expected 1 and 1, actual " + box.AxisX.Length + " and " + box.AxisY.Length);
        }

        // Promise: "Returns distance to box, or 0 if point is inside box."
        // Input: box of the point (3,4), query (3,9). Exact: 0^2 + 5^2 = 25. Code: 0.
        [Fact]
        public void DistanceSquaredToPointBox()
        {
            double d = PointBox(3, 4).DistanceSquared(new Vector2d(3, 9));
            Assert.True(Math.Abs(d - 25) < 1e-9, "DistanceSquared: expected 25, actual " + d);
        }

        // Promise: X is "inside or on the box whenever |y[i]| <= e[i]"; the box is the single point (3,4).
        // Input: query (3,9), 5 away. Exact: false. Code: true.
        [Fact]
        public void PointBoxDoesNotContainFarPoint()
        {
            bool inside = PointBox(3, 4).Contains(new Vector2d(3, 9));
            Assert.False(inside, "Contains((3,9)): expected False, actual " + inside);
        }

        // Promise (Merge): "Construct a box that contains the input boxes."
        // Input: point boxes at (0,0) and (10,0). Exact: every box that holds both has corners with min x <= 0 and max x >= 10.
        // Code: all four corners at (5,0).
        [Fact]
        public void MergeOfTwoPointBoxesContainsBoth()
        {
            Box2d a = PointBox(0, 0), b = PointBox(10, 0);
            Vector2d[] v = Box2d.Merge(ref a, ref b).ComputeVertices();
            double min = v.Min(p => p.x), max = v.Max(p => p.x);
            Assert.True(min <= 1e-9 && max >= 10 - 1e-9,
                "x range of the merged box: expected to cover [0,10], actual [" + min + "," + max + "]");
        }
    }

    // Box2d(AxisAlignedBox2d) and Box2f(AxisAlignedBox2f): the empty box gives extents of -infinity and an area of +infinity.
    // Promise (Box2.cs): "extents e[0] and e[1] (nonnegative numbers)". Sibling Box3d(AxisAlignedBox3d): "this should produce Empty for aaBox.Empty".
    public class Box2B_02_EmptyAxisAlignedBox
    {
        // Input: AxisAlignedBox2d.Empty. Exact: extents 0, area 0 (AxisAlignedBox2d.Empty.Area = 0 * 0).
        // Code: Extent = 0.5 * (MinValue - MaxValue) = -infinity, Area = 2*(-inf)*2*(-inf) = +infinity.
        [Fact]
        public void DoubleBox()
        {
            Box2d box = new Box2d(AxisAlignedBox2d.Empty);
            Assert.True(box.Extent.x == 0 && box.Extent.y == 0 && box.Area == 0,
                "expected extents 0, 0 and area 0, actual " + box.Extent.x + ", " + box.Extent.y + " and " + box.Area);
        }

        // Same input and values in float.
        [Fact]
        public void FloatBox()
        {
            Box2f box = new Box2f(AxisAlignedBox2f.Empty);
            Assert.True(box.Extent.x == 0 && box.Extent.y == 0 && box.Area == 0,
                "expected extents 0, 0 and area 0, actual " + box.Extent.x + ", " + box.Extent.y + " and " + box.Area);
        }
    }
}
