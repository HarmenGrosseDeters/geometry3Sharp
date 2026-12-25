using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G8_R2_ConfirmedTests
    {
        [Fact]
        public void IntrLine2Line2_Find_ReuseWithInvalidDirection()
        {
            Line2d l1 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Line2d l2 = new Line2d(Vector2d.Zero, Vector2d.AxisY);
            IntrLine2Line2 intr = new IntrLine2Line2(l1, l2);

            Assert.True(intr.Find());
            Assert.Equal(1, intr.Quantity);

            intr.Line2 = new Line2d(Vector2d.Zero, Vector2d.Zero);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
        }

        [Fact]
        public void IntrLine2Line2_Find_PerpendicularMixedMagnitudeOrigins()
        {
            Line2d l1 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Line2d l2 = new Line2d(new Vector2d(1e-150, 1e200), Vector2d.AxisY);
            IntrLine2Line2 intr = new IntrLine2Line2(l1, l2);

            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.True(Math.Abs(intr.Point.x - 1e-150) <= 1e-160);
            Assert.Equal(0.0, intr.Point.y);
            Assert.True(Math.Abs(intr.Segment1Parameter - 1e-150) <= 1e-160);
        }

        [Fact]
        public void IntrLine2Line2_Find_SharedOriginSmallAngleDirections()
        {
            double y = BitConverter.Int64BitsToDouble(1L << 52);
            double x2 = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) - 1);
            Line2d l1 = new Line2d(Vector2d.Zero, new Vector2d(1.0, y));
            Line2d l2 = new Line2d(Vector2d.Zero, new Vector2d(x2, y));
            IntrLine2Line2 intr = new IntrLine2Line2(l1, l2);

            Assert.True(intr.Find());
            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(0.0, intr.Segment1Parameter);
            Assert.Equal(0.0, intr.Segment2Parameter);
            Assert.Equal(Vector2d.Zero, intr.Point);
        }

        [Fact]
        public void IntrLine2Line2_Find_OffsetSmallAngleDirections()
        {
            double minNorm = BitConverter.Int64BitsToDouble(1L << 52);
            double y = BitConverter.Int64BitsToDouble((1L << 52) | (1L << 51));
            double x2 = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) - 1);
            Line2d l1 = new Line2d(Vector2d.Zero, new Vector2d(1.0, y));
            Line2d l2 = new Line2d(new Vector2d(0.0, minNorm), new Vector2d(x2, y));
            IntrLine2Line2 intr = new IntrLine2Line2(l1, l2);

            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);

            double expectedParam1 = -(2.0 / 3.0) * (9007199254740992.0 - 1.0);
            Assert.True(Math.Abs(intr.Segment1Parameter - expectedParam1) <= Math.Abs(expectedParam1) * 1e-12);
            Assert.True(Math.Abs(intr.Point.x - expectedParam1) <= Math.Abs(expectedParam1) * 1e-12);
        }

        [Fact]
        public void IntrLine2Line2_Find_OrderInvarianceNearMaxValue()
        {
            Line2d l1 = new Line2d(new Vector2d(1.0e308, 0.0), new Vector2d(1.0 + 4.0e-9, 0.0));
            Line2d l2 = new Line2d(new Vector2d(-0.797693136e308, 0.0), Vector2d.AxisY);
            IntrLine2Line2 intr12 = new IntrLine2Line2(l1, l2);
            IntrLine2Line2 intr21 = new IntrLine2Line2(l2, l1);

            bool found12 = intr12.Find();
            bool found21 = intr21.Find();

            Assert.Equal(found21, found12);
            Assert.Equal(intr21.Result, intr12.Result);
            Assert.Equal(intr21.Type, intr12.Type);
        }

        [Fact]
        public void IntrLine2Line2_Classify_ParallelLargeSeparation()
        {
            Vector2d s = Vector2d.Zero;
            IntersectionType type = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(0.0, 1.0e200), Vector2d.AxisX,
                0.0, ref s);

            Assert.Equal(IntersectionType.Empty, type);
        }

        [Fact]
        public void IntrLine2Line2_Classify_ParallelSmallSeparationZeroThreshold()
        {
            Vector2d s = Vector2d.Zero;
            IntersectionType type = IntrLine2Line2.Classify(
                Vector2d.Zero, Vector2d.AxisX,
                new Vector2d(0.0, 1.0e-16), Vector2d.AxisX,
                0.0, ref s);

            Assert.Equal(IntersectionType.Empty, type);
        }

        [Fact]
        public void IntrLine2Line2_Classify_NearlyParallelOrderInvariance()
        {
            double angle = 9.0e-9;
            Vector2d p0 = Vector2d.Zero;
            Vector2d d0 = Vector2d.AxisX;
            Vector2d p1 = new Vector2d(1.0, -5.0e-9);
            Vector2d d1 = new Vector2d(Math.Cos(angle), Math.Sin(angle));
            Vector2d s12 = Vector2d.Zero;
            Vector2d s21 = Vector2d.Zero;

            IntersectionType t12 = IntrLine2Line2.Classify(p0, d0, p1, d1, MathUtil.ZeroTolerance, ref s12);
            IntersectionType t21 = IntrLine2Line2.Classify(p1, d1, p0, d0, MathUtil.ZeroTolerance, ref s21);

            Assert.Equal(t12, t21);
        }
}
}
