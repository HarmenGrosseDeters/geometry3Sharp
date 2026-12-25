using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class AxisAlignedBox2dConfirmedTests
    {
        [Fact]
        public void Distance_OutsidePointNearLargeBox_ReturnsZeroDueToCenterCancellation()
        {
            AxisAlignedBox2d box = new AxisAlignedBox2d(0.0, 0.0, 1e9, 1e9);
            Vector2d v = new Vector2d(-2e-8, 0.5);

            double d = box.Distance(v);

            // Hand calculation: v.y is inside [0, 1e9], v.x is 2e-8 to the left of Min.x = 0.
            Assert.InRange(d, 2e-8 - 1e-12, 2e-8 + 1e-12);
        }

        [Fact]
        public void Distance_PointOnMaxEdgeOfSmallBoxAtLargeCoords_ReturnsPositiveDistance()
        {
            // 1 ULP at 1e9 is 2^-23 ~= 1.1920928955078125e-7, well within realistic size [1e-9, 1e9].
            double u = Math.Pow(2.0, -23);
            AxisAlignedBox2d box = new AxisAlignedBox2d(1e9, 0.0, 1e9 + u, 1.0);
            Vector2d onMaxEdge = new Vector2d(box.Max.x, 0.5);

            double d = box.Distance(onMaxEdge);

            // Hand calculation: point lies directly on the box's Max.x edge, so distance must be 0.
            Assert.Equal(0.0, d);
        }

        [Fact]
        public void Distance_EmptyBox_ReturnsFiniteDistanceToOrigin()
        {
            double dOrigin = AxisAlignedBox2d.Empty.Distance(Vector2d.Zero);

            // Distance to the empty set is +Infinity (matching AxisAlignedBox3d.Empty.Distance), not 0.0.
            Assert.True(double.IsPositiveInfinity(dOrigin),
                string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "Expected +Infinity for Empty.Distance((0,0)), got {0:R}", dOrigin));
        }

        [Fact]
        public void Distance_NaNPoint_ReturnsZero()
        {
            double d = AxisAlignedBox2d.UnitPositive.Distance(new Vector2d(double.NaN, double.NaN));

            Assert.True(double.IsNaN(d),
                string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "Expected NaN for UnitPositive.Distance((NaN,NaN)), got {0:R}", d));
        }

        [Fact]
        public void Intersects_EmptyAndInfinite_ReturnsTrue()
        {
            AxisAlignedBox2d empty = AxisAlignedBox2d.Empty;
            AxisAlignedBox2d infinite = AxisAlignedBox2d.Infinite;

            bool byVal = empty.Intersects(infinite);
            bool byRef = empty.Intersects(ref infinite);

            Assert.False(byVal);
            Assert.False(byRef);
        }

        [Fact]
        public void Intersects_InvertedBoxAndContainingBox_ReturnsTrue()
        {
            // Inverted box has Width == 0, Height == 0, Area == 0, and empty Intersect(outer).
            AxisAlignedBox2d inverted = new AxisAlignedBox2d(8.0, 8.0, 2.0, 2.0);
            AxisAlignedBox2d outer = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);

            bool byVal = inverted.Intersects(outer);
            bool byRef = inverted.Intersects(ref outer);

            Assert.False(byVal);
            Assert.False(byRef);
        }

        [Fact]
        public void Intersects_NaNBox_ReturnsTrue()
        {
            AxisAlignedBox2d nanBox = new AxisAlignedBox2d(double.NaN, double.NaN, double.NaN, double.NaN);

            bool byVal = AxisAlignedBox2d.UnitPositive.Intersects(nanBox);
            bool byRef = AxisAlignedBox2d.UnitPositive.Intersects(ref nanBox);

            Assert.False(byVal);
            Assert.False(byRef);
        }

        [Fact]
        public void ContainList_EmptyBoxWithLeadingNaN_CorruptsMaxToMinValue()
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
            List<Vector2d> points = new List<Vector2d>
            {
                new Vector2d(double.NaN, double.NaN),
                new Vector2d(5.0, 5.0),
                new Vector2d(2.0, 2.0)
            };

            box.Contain(points);

            // Under either NaN policy (propagate NaN, or skip NaN consistently with per-point Contain),
            // Max must never remain double.MinValue with Width == 0 after containing (5,5) and (2,2).
            bool propagatedNaN = double.IsNaN(box.Min.x) || double.IsNaN(box.Max.x);
            bool skippedConsistently = box.Min.x == 2.0 && box.Max.x == 5.0 && box.Min.y == 2.0 && box.Max.y == 5.0;
            Assert.True(propagatedNaN || skippedConsistently,
                string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "Corrupted box after Contain(IList): Min=({0:R},{1:R}), Max=({2:R},{3:R}), Width={4:R}",
                    box.Min.x, box.Min.y, box.Max.x, box.Max.y, box.Width));
        }

        [Fact]
        public void DiagonalLength_EmptyBox_ReturnsPositiveInfinity()
        {
            double diag = AxisAlignedBox2d.Empty.DiagonalLength;

            // Empty has Width == 0, Height == 0, Area == 0, MaxDim == 0, MinDim == 0.
            Assert.Equal(0.0, diag);
        }

        [Fact]
        public void DiagonalLength_InvertedBox_ReturnsPositiveLengthWhenDimensionsAreZero()
        {
            AxisAlignedBox2d inverted = new AxisAlignedBox2d(4.0, 3.0, 0.0, 0.0);

            double diag = inverted.DiagonalLength;

            // Inverted box has Width == 0, Height == 0, MaxDim == 0, so sqrt(Width^2 + Height^2) == 0.
            Assert.Equal(0.0, diag);
        }

        [Fact]
        public void Scale_EmptyBoxByZero_TurnsEmptyIntoZeroPointBox()
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
            box.Scale(0.0);

            // Scaling an empty set by 0 must remain empty (Min > Max), not become the point box [0,0]x[0,0].
            Assert.True(box.Min.x > box.Max.x && box.Min.y > box.Max.y,
                string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "Expected Empty to remain empty after Scale(0.0), got Min=({0:R},{1:R}), Max=({2:R},{3:R})",
                    box.Min.x, box.Min.y, box.Max.x, box.Max.y));
        }
    }
}
