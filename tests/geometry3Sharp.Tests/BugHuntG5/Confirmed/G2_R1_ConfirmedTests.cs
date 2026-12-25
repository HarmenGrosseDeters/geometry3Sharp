using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G2_R1_ConfirmedTests
    {
        [Fact]
        public void PerpendicularSegments_LargeExtentSmallGap_DistanceAndClosestPointsMatch()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e6, 0.0));
            Segment2d seg1 = new Segment2d(new Vector2d(1e6 + 1e-3, -1e6), new Vector2d(1e6 + 1e-3, 1e6));

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();
            double d = dist.Get();

            Assert.True(Math.Abs(d - 1e-3) < 1e-6);
            Assert.True(Math.Abs(dist.DistanceSquared - 1e-6) < 1e-9);
            Assert.True(Math.Abs(dist.DistanceSquared - dist.Segment1Closest.DistanceSquared(dist.Segment2Closest)) < 1e-9);
        }

        [Fact]
        public void SmallAngleSegments_NearEndpointGap_DistanceMatchesAnalyticValue()
        {
            double t = 5.05e-5;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, 2.0 * t / denom);

            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, 1e6);
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 1e6 * d1.y + 1e-3), d1, 1e6);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();
            double d = dist.Get();

            Assert.True(Math.Abs(d - 1e-3) < 1e-6);
            Assert.True(Math.Abs(d - dist.Segment1Closest.Distance(dist.Segment2Closest)) < 1e-6);
        }

        [Fact]
        public void SmallAngleCrossingSegments_LargeExtent_ClosestPointsMatchIntersection()
        {
            double t = 5.05e-5;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, 2.0 * t / denom);
            double scale = 1e6;

            Segment2d seg0 = new Segment2d(new Vector2d(scale, 0.0), Vector2d.AxisX, scale + 100.0);
            Segment2d seg1 = new Segment2d(new Vector2d(scale * d1.x, scale * d1.y), d1, scale + 100.0);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();

            Assert.True(dist.DistanceSquared < 1e-12);
            Assert.True(dist.Segment1Closest.Distance(Vector2d.Zero) < 1e-5);
            Assert.True(dist.Segment2Closest.Distance(Vector2d.Zero) < 1e-5);
            Assert.True(dist.Segment1Closest.Distance(dist.Segment2Closest) < 1e-8);
        }

        [Fact]
        public void CollinearOverlappingSegments_DiagonalLargeScale_ZeroDistance()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e6, 2.2e6));
            Segment2d seg1 = new Segment2d(new Vector2d(5e5, 1.1e6), new Vector2d(1.5e6, 3.3e6));

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();
            double d = dist.Get();

            Assert.True(d < 1e-6);
            Assert.True(dist.DistanceSquared < 1e-12);
        }

        [Fact]
        public void ParallelDisjointSegments_ShiftedCentersLargeExtent_DistanceMatchesGap()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e6, 0.0));
            Segment2d seg1 = new Segment2d(new Vector2d(5e5, 1e-3), new Vector2d(1.5e6, 1e-3));

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();
            double d = dist.Get();

            Assert.True(Math.Abs(d - 1e-3) < 1e-6);
            Assert.True(Math.Abs(dist.DistanceSquared - 1e-6) < 1e-9);
        }

        [Fact]
        public void ParallelSegments_MismatchedExtents_ParametersWithinExtentBounds()
        {
            double e0 = 6e-11;
            double e1 = 1e6;
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, e0);
            Segment2d seg1 = new Segment2d(new Vector2d(e1 + 10.0, 0.0), Vector2d.AxisX, e1);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();

            Assert.True(Math.Abs(dist.Segment1Parameter) <= e0 * (1.0 + 1e-9));
            Assert.True(Math.Abs(dist.Segment2Parameter) <= e1 * (1.0 + 1e-9));
        }

        [Fact]
        public void NearParallelSegments_TranslatedToLargeCoordinates_TranslationInvariantDistance()
        {
            double t = 2.5e-5;
            double denom = 1.0 + t * t;
            double ct = (1.0 - t * t) / denom;
            double st = 2.0 * t / denom;
            Vector2d d0 = new Vector2d(0.6, 0.8);
            Vector2d d1 = new Vector2d(0.6 * ct - 0.8 * st, 0.8 * ct + 0.6 * st).Normalized;
            double dy = 1.0 / (1L << 33);
            double ext = 1e-6;
            double expected = dy * 0.6 - ext * st;

            Segment2d seg0 = new Segment2d(new Vector2d(1e6, 1e6), d0, ext);
            Segment2d seg1 = new Segment2d(new Vector2d(1e6, 1e6 + dy), d1, ext);

            double d = DistSegment2Segment2.MinDistance(seg0, seg1);

            Assert.True(Math.Abs(d - expected) < 1e-13);
        }

        [Fact]
        public void CornerRegionSegments_SwappedOrder_SymmetricDistance()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, 5e5);
            Segment2d seg1 = new Segment2d(new Vector2d(8e5 + 0.001, 4e5 + 0.001), new Vector2d(0.6, 0.8), 5e5);
            double expected = Math.Sqrt(2.0) * 1e-3;

            double d01 = DistSegment2Segment2.MinDistance(seg0, seg1);
            double d10 = DistSegment2Segment2.MinDistance(seg1, seg0);

            Assert.True(Math.Abs(d01 - d10) < 1e-6);
            Assert.True(Math.Abs(d01 - expected) < 1e-6);
        }

        [Fact]
        public void ParallelSegments_VeryLargeFiniteExtent_FiniteDistanceAndParameters()
        {
            Segment2d seg0 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, 1e160);
            Segment2d seg1 = new Segment2d(new Vector2d(1e155, 1.0), Vector2d.AxisX, 1e160);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg0, seg1).Compute();

            Assert.True(!double.IsNaN(dist.DistanceSquared) && !double.IsInfinity(dist.DistanceSquared));
            Assert.True(Math.Abs(dist.DistanceSquared - 1.0) < 1e-9);
            Assert.True(!double.IsNaN(dist.Segment1Parameter) && !double.IsInfinity(dist.Segment1Parameter));
            Assert.True(!double.IsNaN(dist.Segment2Parameter) && !double.IsInfinity(dist.Segment2Parameter));
        }
}
}
