using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G8_R1_ConfirmedTests
    {
        static bool IsFiniteDouble(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }

        [Fact]
        public void IntrLine2Line2_ReuseWithInvalidLine_ResetsQuantity()
        {
            var l1 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            var l2 = new Line2d(new Vector2d(2.0, 3.0), Vector2d.AxisY);
            var intr = new IntrLine2Line2(l1, l2);

            Assert.True(intr.Find());
            Assert.Equal(1, intr.Quantity);

            intr.Line1 = new Line2d(Vector2d.Zero, Vector2d.Zero);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
        }

        [Fact]
        public void IntrLine2Line2_SharedOriginSmallSlopeNormalDirections_FindsOrigin()
        {
            double eps = Math.Pow(2.0, -1022);
            double u = 1.0 - Math.Pow(2.0, -53);
            var d1 = new Vector2d(1.0, eps);
            var d2 = new Vector2d(u, eps);
            Assert.True(d1.IsNormalized);
            Assert.True(d2.IsNormalized);

            var intr = new IntrLine2Line2(new Line2d(Vector2d.Zero, d1), new Line2d(Vector2d.Zero, d2));
            Assert.True(intr.Find());
            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(1, intr.Quantity);
            Assert.Equal(0.0, intr.Point.x);
            Assert.Equal(0.0, intr.Point.y);
            Assert.Equal(0.0, intr.Segment1Parameter);
            Assert.Equal(0.0, intr.Segment2Parameter);
        }

        [Fact]
        public void IntrLine2Line2_MixedMagnitudeAxisAlignedOrigins_FindsExactPoint()
        {
            var l1 = new Line2d(new Vector2d(1e170, 0.0), Vector2d.AxisY);
            var l2 = new Line2d(new Vector2d(1e170, 1e-170), Vector2d.AxisX);

            var intr = new IntrLine2Line2(l1, l2);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(1e170, intr.Point.x);
            Assert.True(Math.Abs(intr.Point.y - 1e-170) <= 1e-182);
            Assert.True(Math.Abs(intr.Segment1Parameter - 1e-170) <= 1e-182);
            Assert.Equal(0.0, intr.Segment2Parameter);
        }

        [Fact]
        public void IntrLine2Line2_SmallOffsetSmallSlopeNormalDirections_FindsParameters()
        {
            var l1 = new Line2d(new Vector2d(0.0, 1.0), new Vector2d(1.0, 1e-200));
            var l2 = new Line2d(new Vector2d(1e-200, 1.0), new Vector2d(1.0, 2e-200));
            Assert.True(l1.Direction.IsNormalized);
            Assert.True(l2.Direction.IsNormalized);

            var intr = new IntrLine2Line2(l1, l2);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.True(Math.Abs(intr.Segment1Parameter - 2e-200) <= 1e-212);
            Assert.True(Math.Abs(intr.Segment2Parameter - 1e-200) <= 1e-212);
            Assert.True(Math.Abs(intr.Point.x - 2e-200) <= 1e-212);
            Assert.Equal(1.0, intr.Point.y);
        }

        [Fact]
        public void IntrLine2Line2_LargeOriginOffset_PointMatchesBothLinesAndSwap()
        {
            var l1 = new Line2d(new Vector2d(1e18, 0.0), Vector2d.AxisX);
            var l2 = new Line2d(new Vector2d(50.0, 1.0), Vector2d.AxisY);

            var a = new IntrLine2Line2(l1, l2).Compute();
            var b = new IntrLine2Line2(l2, l1).Compute();

            Assert.Equal(IntersectionType.Point, a.Type);
            Assert.Equal(IntersectionType.Point, b.Type);
            Assert.True(Math.Abs(a.Point.x - 50.0) <= 1e-9);
            Assert.True(Math.Abs(a.Point.y) <= 1e-9);
            Assert.True(Math.Abs(a.Point.x - b.Point.x) <= 1e-9);
            Assert.True(Math.Abs(a.Point.y - b.Point.y) <= 1e-9);
        }

        [Fact]
        public void IntrLine2Line2_Classify_ZeroThreshold_ExtremeSeparations()
        {
            Vector2d sLarge = Vector2d.Zero;
            IntersectionType tLarge = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(0.0, 1e160), Vector2d.AxisX,
                0.0, ref sLarge);

            Vector2d sSmall = Vector2d.Zero;
            IntersectionType tSmall = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(0.0, 1e-17), Vector2d.AxisX,
                0.0, ref sSmall);

            Assert.Equal(IntersectionType.Empty, tLarge);
            Assert.Equal(IntersectionType.Empty, tSmall);
        }

        [Fact]
        public void IntrLine2Line2_Classify_CollinearLines_LargeOriginSeparation()
        {
            Vector2d s = Vector2d.Zero;
            IntersectionType t = IntrLine2Line2.Classify(
                new Vector2d(-1e308, 0.0), Vector2d.AxisX,
                new Vector2d(1e308, 0.0), Vector2d.AxisX,
                0.0, ref s);

            Assert.Equal(IntersectionType.Line, t);
        }

        [Fact]
        public void IntrLine2Line2_Classify_NearParallelLines_OrderSymmetry()
        {
            double theta = 0.9e-8;
            double phi = 1.5e-8;
            var p0 = Vector2d.Zero;
            var d0 = Vector2d.AxisX;
            var p1 = new Vector2d(Math.Cos(phi), Math.Sin(phi));
            var d1 = new Vector2d(Math.Cos(theta), Math.Sin(theta));

            Vector2d s01 = Vector2d.Zero;
            Vector2d s10 = Vector2d.Zero;
            IntersectionType t01 = IntrLine2Line2.Classify(p0, d0, p1, d1, MathUtil.ZeroTolerance, ref s01);
            IntersectionType t10 = IntrLine2Line2.Classify(p1, d1, p0, d0, MathUtil.ZeroTolerance, ref s10);

            Assert.Equal(t01, t10);
        }

        [Fact]
        public void IntrLine2Line2_Classify_ZeroThresholdSmallCross_FiniteParameters()
        {
            double eps = 1e-310;
            var p0 = Vector2d.Zero;
            var d0 = Vector2d.AxisX;
            var p1 = new Vector2d(0.0, eps);
            var d1 = new Vector2d(1.0, eps);

            Vector2d s = Vector2d.Zero;
            IntersectionType t = IntrLine2Line2.Classify(p0, d0, p1, d1, 0.0, ref s);

            Assert.Equal(IntersectionType.Point, t);
            Assert.True(IsFiniteDouble(s.x));
            Assert.True(IsFiniteDouble(s.y));
            Assert.True(Math.Abs(s.x - (-1.0)) <= 1e-12);
            Assert.True(Math.Abs(s.y - (-1.0)) <= 1e-12);
        }
}
}
