using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G2_R2_OpenContractTests
    {
        [Fact]
        public void DegenerateSegmentAndNaNExtentSegment_ReturnsNaN()
        {
            Segment2d seg1 = new Segment2d(new Vector2d(10.0, 0.0), new Vector2d(10.0, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, double.NaN);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.True(double.IsNaN(dist.DistanceSquared));
        }

        [Fact]
        public void NearParallelWithNaNExtentSegment_ReturnsNaN()
        {
            double t = 5e-6;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, (2.0 * t) / denom);

            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, double.NaN);
            Segment2d seg2 = new Segment2d(new Vector2d(0.0, 1.0), d1, 1.0);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.True(double.IsNaN(dist.DistanceSquared));
        }
}
}
