using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G5_R2_ConfirmedTests
    {
        [Fact]
        public void CollinearRayAndLongSegment_OriginOnSegment_ReturnsZeroDistance()
        {
            var ray = new Ray3d(new Vector3d(1.0, 0.0, 0.0), Vector3d.AxisX);
            var seg = new Segment3d(new Vector3d(-1e8, 0.0, 0.0), new Vector3d(1e8, 0.0, 0.0));

            var dist = new DistRay3Segment3(ray, seg).Compute();
            Assert.True(dist.DistanceSquared <= 1e-12);
            Assert.True(dist.Get() <= 1e-6);
            Assert.True(DistRay3Segment3.MinDistance(ray, seg) <= 1e-6);

            double dsqr = DistRay3Segment3.SquaredDistance(ref ray, ref seg, out double rayT, out double segT);
            Assert.True(dsqr <= 1e-12);
            Assert.True(rayT >= 0.0);
            Assert.True(Math.Abs(segT) <= seg.Extent);
        }

        [Fact]
        public void ZeroLengthSegmentFarAlongRay_ReturnsPerpendicularDistance()
        {
            var ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
            var p = new Vector3d(1e6, 1e-3, 0.0);
            var seg = new Segment3d(p, p);

            var dist = new DistRay3Segment3(ray, seg).Compute();
            double expectedSqr = 1e-6;
            Assert.True(Math.Abs(dist.DistanceSquared - expectedSqr) <= 1e-10);
            Assert.True(Math.Abs(dist.Get() - 1e-3) <= 1e-7);
            Assert.True(Math.Abs(DistRay3Segment3.MinDistance(ray, seg) - 1e-3) <= 1e-7);
        }

        [Fact]
        public void ParallelRayAndSegmentAtLargeCoordinates_MatchesAnalyticDistance()
        {
            double step = 1.0 / 1073741824.0;
            Vector3d dir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            var ray = new Ray3d(new Vector3d(500000.0, 5700000.0, 100.0), dir, true);
            var seg = new Segment3d(new Vector3d(500010.0, 5700010.0 + step, 100.0), dir, 1.0);

            double expected = step / Math.Sqrt(2.0);
            var dist = new DistRay3Segment3(ray, seg).Compute();
            double relErr = Math.Abs(dist.Get() - expected) / expected;
            Assert.True(relErr < 1e-6);
        }

        [Fact]
        public void SkewRayAndSegmentAtLargeCoordinates_MatchesAnalyticDistance()
        {
            double step = 1.0 / 1073741824.0;
            Vector3d rayDir = new Vector3d(1.0, 2.0, 1.0).Normalized;
            Vector3d segDir = new Vector3d(1.0, 2.0, -1.0).Normalized;
            var ray = new Ray3d(new Vector3d(500000.0, 5700000.0, 100.0), rayDir, true);
            var seg = new Segment3d(new Vector3d(500010.0 - step, 5700020.0, 110.0), segDir, 5.0);

            double expected = step * 2.0 / Math.Sqrt(5.0);
            var dist = new DistRay3Segment3(ray, seg).Compute();
            double relErr = Math.Abs(dist.Get() - expected) / expected;
            Assert.True(relErr < 1e-6);
        }

        [Fact]
        public void NearParallelRayAndSegmentAtLargeCoordinates_SelectsCloserEndpoint()
        {
            double step = 1.0 / 1073741824.0;
            Vector3d rayDir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Vector3d perp = new Vector3d(-1.0, 1.0, 0.0).Normalized;
            Vector3d segDir = (rayDir + 2e-8 * perp).Normalized;
            var ray = new Ray3d(new Vector3d(500000.0, 5700000.0, 100.0), rayDir, true);
            var seg = new Segment3d(new Vector3d(500010.0, 5700010.0 - 9.0 * step, 100.0), segDir, 0.01);

            var dist = new DistRay3Segment3(ray, seg).Compute();
            Assert.True(Math.Abs(dist.SegmentParameter - 0.01) <= 1e-6);
            Assert.True(Math.Abs(DistRay3Segment3.MinDistanceSegmentParam(ray, seg) - 0.01) <= 1e-6);
        }

        [Fact]
        public void LargeCoordinateRayAndSegmentWithUnitSeparation_ReturnsUnitDistance()
        {
            var ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX, true);
            var seg = new Segment3d(new Vector3d(1e155, 0.0, 1.0), Vector3d.AxisY, 10.0);

            var dist = new DistRay3Segment3(ray, seg).Compute();
            Assert.True(MathUtil.IsFinite(dist.DistanceSquared));
            Assert.True(Math.Abs(dist.DistanceSquared - 1.0) <= 1e-9);
            Assert.True(Math.Abs(DistRay3Segment3.MinDistance(ray, seg) - 1.0) <= 1e-9);
        }
}
}
