using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    // Promise (Box2.cs, comment of the struct): "A box has center C, axis directions U[0] and U[1] (perpendicular and unit-length
    // vectors) [...] point X = C+y[0]*U[0]+y[1]*U[1] is inside or on the box whenever |y[i]| <= e[i] for all i."
    // Input: the segment from (1,2) to (1,2). Its box is the single point (1,2).
    // Cause: Segment2d.Direction is (0,0) for equal endpoints and Box2d(Segment2d) copies it into both axes.
    public class Box2A_01_PointSegmentAxes
    {
        static Box2d PointBox(double x, double y)
        {
            Vector2d p = new Vector2d(x, y);
            return new Box2d(new Segment2d(p, p));
        }

        // Exact: only X = (1,2) is in the box, so (100,100) is outside. Code: |0| <= 0 on both axes, returns true.
        [Fact]
        public void Contains_FarPoint_IsFalse()
        {
            Box2d box = PointBox(1, 2);
            Assert.True(box.Contains(new Vector2d(1, 2)), "the point itself must be inside");
            bool inside = box.Contains(new Vector2d(100, 100));
            Assert.False(inside, "box of the point segment (1,2): Contains((100,100)) expected False, actual " + inside);
        }

        // Exact: a box that holds (1,2) and (4,6), whatever its axes, has two vertices at least |(3,4)| = 5 apart (its diagonal).
        // Code: both projections are 0, the box does not grow, the largest vertex distance is 0.
        [Fact]
        public void Contain_GrowsTheBox()
        {
            Box2d box = PointBox(1, 2);
            box.Contain(new Vector2d(4, 6));
            double diag = LargestVertexDistance(box);
            Assert.True(diag >= 5 - 1e-9, "after Contain((4,6)): diagonal expected >= 5, actual " + diag);
        }

        // "Construct a box that contains the input boxes": points (1,2) and (9,2), so the diagonal is at least 8.
        // Code: merged axis is (0,0), box of size 0 at (5,2), diagonal 0.
        [Fact]
        public void Merge_OfTwoPointBoxes_HoldsBoth()
        {
            Box2d a = PointBox(1, 2), b = PointBox(9, 2);
            Box2d m = Box2d.Merge(ref a, ref b);
            double diag = LargestVertexDistance(m);
            Assert.True(diag >= 8 - 1e-9, "Merge of the points (1,2) and (9,2): diagonal expected >= 8, actual " + diag);
        }

        static double LargestVertexDistance(Box2d box)
        {
            Vector2d[] v = box.ComputeVertices();
            double max = 0;
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j)
                    max = Math.Max(max, v[i].Distance(v[j]));
            return max;
        }
    }

    // Promise (Box2.cs, comment of the struct): "extents e[0] and e[1] (nonnegative numbers)"; the 3D sibling Box3d(AxisAlignedBox3d) says
    // "this should produce Empty for aaBox.Empty..." and gives extents 0.
    // Input: AxisAlignedBox2d.Empty (the bounds of no points, or the intersection of disjoint boxes).
    // Exact: an empty box has extents 0 and area 0. Code: 0.5*(Max-Min) = 0.5*(-MaxValue-MaxValue) = -infinity, area = +infinity.
    public class Box2A_02_EmptyAxisAlignedBox
    {
        [Fact]
        public void Box2d_OfEmptyBounds_HasZeroSize()
        {
            Box2d box = new Box2d(AxisAlignedBox2d.Empty);
            Assert.True(box.Extent.x == 0 && box.Extent.y == 0 && box.Area == 0,
                "Box2d(Empty): expected extent 0 0 and area 0, actual extent " + box.Extent.x + " " + box.Extent.y + ", area " + box.Area);
        }

        [Fact]
        public void Box2f_OfEmptyBounds_HasZeroSize()
        {
            Box2f box = new Box2f(AxisAlignedBox2f.Empty);
            Assert.True(box.Extent.x == 0 && box.Extent.y == 0 && box.Area == 0,
                "Box2f(Empty): expected extent 0 0 and area 0, actual extent " + box.Extent.x + " " + box.Extent.y + ", area " + box.Area);
        }
    }
}
