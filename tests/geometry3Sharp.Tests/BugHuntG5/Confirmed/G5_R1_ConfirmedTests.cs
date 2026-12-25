using System;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G5_R1_ConfirmedTests
    {
        [Fact]
        public void CollinearAxisAlignedLongSegment_DistanceIsZero()
        {
            var ray = new Ray3d(new Vector3d(-1.0, 0.0, 0.0), Vector3d.AxisX);
            var seg = new Segment3d(new Vector3d(-1e8, 0.0, 0.0), new Vector3d(1e8, 0.0, 0.0));

            var dist = new DistRay3Segment3(ray, seg).Compute();

            Assert.True(dist.DistanceSquared <= 1e-12);
            Assert.True(dist.Get() <= 1e-6);
            Assert.True(DistRay3Segment3.MinDistance(ray, seg) <= 1e-6);
            Assert.True(Math.Abs(dist.Get() - dist.RayClosest.Distance(dist.SegmentClosest)) <= 1e-6);
        }

        [Fact]
        public void ParallelDiagonalLongSegment_MatchesAnalyticDistance()
        {
            var rayA = new Ray3d(Vector3d.Zero, new Vector3d(2.0, 3.0, 6.0));
            var segA = new Segment3d(new Vector3d(-2e6, -3e6, -6e6), new Vector3d(2e6, 3e6, 6e6));

            var distA = new DistRay3Segment3(rayA, segA).Compute();

            Assert.True(distA.Get() <= 1e-6);
            Assert.True(DistRay3Segment3.MinDistance(rayA, segA) <= 1e-6);

            Vector3d dir = new Vector3d(1.0, 1.0, 1.0).Normalized;
            Vector3d perp = new Vector3d(1.0, -1.0, 0.0).Normalized;
            var rayB = new Ray3d(Vector3d.Zero, dir, true);
            var segB = new Segment3d(0.03 * perp, dir, 1e6);

            var distB = new DistRay3Segment3(rayB, segB).Compute();

            Assert.True(Math.Abs(distB.Get() - 0.03) <= 1e-6);
            Assert.True(Math.Abs(distB.Get() - distB.RayClosest.Distance(distB.SegmentClosest)) <= 1e-6);
        }

        [Fact]
        public void PointSegmentAtLargeOffset_MatchesAnalyticDistance()
        {
            var ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
            var p = new Vector3d(1e6, 1e-3, 0.0);
            var seg = new Segment3d(p, p);

            var dist = new DistRay3Segment3(ray, seg).Compute();

            Assert.True(Math.Abs(dist.Get() - 1e-3) <= 1e-7);
            Assert.True(Math.Abs(DistRay3Segment3.MinDistance(ray, seg) - 1e-3) <= 1e-7);
            Assert.True(Math.Abs(dist.Get() - dist.RayClosest.Distance(dist.SegmentClosest)) <= 1e-7);
        }

        [Fact]
        public void LargeFiniteIntersectingRaySegment_DistanceIsZero()
        {
            var ray = new Ray3d(new Vector3d(-1e155, 0.0, 0.0), Vector3d.AxisX);
            var segPerp = new Segment3d(new Vector3d(1e155, -5.0, 0.0), new Vector3d(1e155, 5.0, 0.0));

            var distPerp = new DistRay3Segment3(ray, segPerp).Compute();

            Assert.True(!double.IsNaN(distPerp.DistanceSquared) && !double.IsInfinity(distPerp.DistanceSquared));
            Assert.True(distPerp.DistanceSquared == 0.0);

            var segPar = new Segment3d(new Vector3d(1e155, 0.0, 0.0), Vector3d.AxisX, 5.0);

            var distPar = new DistRay3Segment3(ray, segPar).Compute();

            Assert.True(!double.IsNaN(distPar.DistanceSquared) && !double.IsInfinity(distPar.DistanceSquared));
            Assert.True(distPar.DistanceSquared == 0.0);
        }
}
}
