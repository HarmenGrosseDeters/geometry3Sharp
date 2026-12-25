using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G2_R1_OpenContractTests
    {
        [Fact]
        public void NearParallelSegments_NaNExtent_ReturnsNaNDistance()
        {
            double t = 2.5e-5;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, 2.0 * t / denom);

            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, double.NaN);
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 1.0), d1, 1.0);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1);

            Assert.True(double.IsNaN(dist.GetSquared()));
        }

        [Fact]
        public void ZeroExtentSegments_NaNDirection_ReturnsNaNDistance()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(double.NaN, 0.0), 0.0);
            Segment2d seg1 = new Segment2d(new Vector2d(3.0, 4.0), Vector2d.AxisX, 0.0);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1);

            Assert.True(double.IsNaN(dist.GetSquared()));
        }

        [Fact]
        public void DegenerateZeroDirectionSegment_OtherNaNExtent_ReturnsNaNDistance()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.Zero, 0.0);
            Segment2d seg1 = new Segment2d(new Vector2d(3.0, 4.0), Vector2d.AxisX, double.NaN);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1);

            Assert.True(double.IsNaN(dist.GetSquared()));
        }
}
}
