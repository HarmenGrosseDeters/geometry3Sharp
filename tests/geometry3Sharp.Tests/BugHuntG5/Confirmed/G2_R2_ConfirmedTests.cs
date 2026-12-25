using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G2_R2_ConfirmedTests
    {
        [Fact]
        public void OrthogonalLongSegments_SmallGap_DistanceMatchesGap()
        {
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e6, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(1e6 + 1e-3, 0.0), new Vector2d(1e6 + 1e-3, 1e6));

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.InRange(dist.Get(), 1e-3 - 1e-7, 1e-3 + 1e-7);
            Assert.InRange(dist.DistanceSquared, 1e-6 - 1e-10, 1e-6 + 1e-10);
            Assert.InRange(Math.Abs(dist.DistanceSquared - dist.Segment1Closest.DistanceSquared(dist.Segment2Closest)), 0.0, 1e-10);
        }

        [Fact]
        public void TouchingLongSegments_SharedEndpoint_DistanceIsZero()
        {
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e6, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(1e6, 0.0), new Vector2d(1e6 + 24390.0 * 40.0, 24390.0 * 9.0));

            double d12 = DistSegment2Segment2.MinDistance(seg1, seg2);
            double d21 = DistSegment2Segment2.MinDistance(seg2, seg1);

            Assert.InRange(d12, 0.0, 1e-6);
            Assert.InRange(d21, 0.0, 1e-6);
        }

        [Fact]
        public void ParallelOverlappingLongSegments_SmallSeparation_DistanceMatchesSeparation()
        {
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1.5e6, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(1e6, 1e-3), new Vector2d(2.5e6, 1e-3));

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.InRange(dist.Get(), 1e-3 - 1e-7, 1e-3 + 1e-7);
            Assert.InRange(dist.DistanceSquared, 1e-6 - 1e-10, 1e-6 + 1e-10);
        }

        [Fact]
        public void ShallowAngleCrossingSegments_ClosestPointsMatchIntersection()
        {
            double t = 5.25e-5;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, (2.0 * t) / denom);

            Segment2d seg1 = new Segment2d(new Vector2d(499999.0, 0.0), Vector2d.AxisX, 5e5);
            Segment2d seg2 = new Segment2d(499999.0 * d1, d1, 5e5);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.Equal(0.0, dist.DistanceSquared);
            Assert.InRange(dist.Segment1Closest.Distance(Vector2d.Zero), 0.0, 1e-5);
            Assert.InRange(dist.Segment2Closest.Distance(Vector2d.Zero), 0.0, 1e-5);
        }

        [Fact]
        public void ShallowAngleSeparatedSegments_DistanceMatchesEndpointSeparation()
        {
            double t = 5.05e-5;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, (2.0 * t) / denom);

            Segment2d seg1 = new Segment2d(new Vector2d(5e5, 0.0), Vector2d.AxisX, 5e5);
            Segment2d seg2 = new Segment2d(new Vector2d(5e5 * d1.x, 1e-2 + 5e5 * d1.y), d1, 5e5);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.InRange(dist.Get(), 1e-2 - 1e-5, 1e-2 + 1e-5);
        }

        [Fact]
        public void ParallelMixedExtentSegments_ParametersStayWithinExtents()
        {
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, 1e-9);
            Segment2d seg2 = new Segment2d(new Vector2d(1e6 + 0.3, 0.0), Vector2d.AxisX, 1e6);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.InRange(dist.Segment1Parameter, -seg1.Extent, seg1.Extent);
            Assert.InRange(dist.Segment2Parameter, -seg2.Extent, seg2.Extent);
        }

        [Fact]
        public void ZeroExtentSegment_UnitDirectionMatchesZeroDirection()
        {
            Segment2d seg1ZeroDir = new Segment2d(new Vector2d(1e6, 1e-3), new Vector2d(1e6, 1e-3));
            Segment2d seg1UnitDir = new Segment2d(new Vector2d(1e6, 1e-3), Vector2d.AxisX, 0.0);
            Segment2d seg2 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e6, 0.0));

            double dZeroDir = DistSegment2Segment2.MinDistance(seg1ZeroDir, seg2);
            double dUnitDir = DistSegment2Segment2.MinDistance(seg1UnitDir, seg2);

            Assert.InRange(dZeroDir, 1e-3 - 1e-7, 1e-3 + 1e-7);
            Assert.InRange(dUnitDir, 1e-3 - 1e-7, 1e-3 + 1e-7);
        }

        [Fact]
        public void LargeScaleOverlappingCollinearSegments_DistanceIsZero()
        {
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, 1e160);
            Segment2d seg2 = new Segment2d(new Vector2d(1e155, 0.0), Vector2d.AxisX, 1e160);

            DistSegment2Segment2 dist = new DistSegment2Segment2(seg1, seg2).Compute();

            Assert.False(double.IsNaN(dist.DistanceSquared));
            Assert.Equal(0.0, dist.DistanceSquared);
        }

        [Fact]
        public void NearParallelShortSegments_TranslatedOrigin_DistanceIsInvariant()
        {
            double t = 5e-6;
            double denom = 1.0 + t * t;
            double cs = (1.0 - t * t) / denom;
            double sn = (2.0 * t) / denom;
            Vector2d d0 = new Vector2d(0.6, 0.8);
            Vector2d d1 = new Vector2d(d0.x * cs - d0.y * sn, d0.x * sn + d0.y * cs);

            Segment2d seg1Origin = new Segment2d(new Vector2d(0.0, 0.0), d0, 1e-6);
            Segment2d seg2Origin = new Segment2d(new Vector2d(0.0, 1e-6), d1, 1e-6);
            Segment2d seg1Shifted = new Segment2d(new Vector2d(1e10, 0.0), d0, 1e-6);
            Segment2d seg2Shifted = new Segment2d(new Vector2d(1e10, 1e-6), d1, 1e-6);

            double dOrigin = DistSegment2Segment2.MinDistance(seg1Origin, seg2Origin);
            double dShifted = DistSegment2Segment2.MinDistance(seg1Shifted, seg2Shifted);

            Assert.InRange(dOrigin, 5.9e-7, 6.1e-7);
            Assert.InRange(dShifted, 5.9e-7, 6.1e-7);
            Assert.InRange(Math.Abs(dShifted - dOrigin), 0.0, 1e-9);
        }

        [Fact]
        public void VeryShallowAngleSharedEndpointSegments_DistanceIsZero()
        {
            double t = 4.5e-9;
            double denom = 1.0 + t * t;
            Vector2d d1 = new Vector2d((1.0 - t * t) / denom, (2.0 * t) / denom);

            Segment2d seg1 = new Segment2d(new Vector2d(5e5, 0.0), Vector2d.AxisX, 5e5);
            Segment2d seg2 = new Segment2d(5e5 * d1, d1, 5e5);

            double d = DistSegment2Segment2.MinDistance(seg1, seg2);

            Assert.InRange(d, 0.0, 1e-6);
        }
}
}
