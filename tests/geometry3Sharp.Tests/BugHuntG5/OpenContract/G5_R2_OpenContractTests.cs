using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G5_R2_OpenContractTests
    {
        [Fact]
        public void ZeroDirectionRayNearLongSegment_ReturnsPerpendicularDistance()
        {
            var ray = new Ray3d(new Vector3d(1e6, 1e-3, 0.0), Vector3d.Zero);
            var seg = new Segment3d(Vector3d.Zero, new Vector3d(1e6, 0.0, 0.0));

            var dist = new DistRay3Segment3(ray, seg).Compute();
            double expectedSqr = 1e-6;
            Assert.True(Math.Abs(dist.DistanceSquared - expectedSqr) <= 1e-10);
            Assert.True(Math.Abs(dist.Get() - 1e-3) <= 1e-7);
            Assert.True(Math.Abs(DistRay3Segment3.MinDistance(ray, seg) - 1e-3) <= 1e-7);
        }

        [Fact]
        public void SegmentWithNaNExtent_RayOriginPastSegment_ReturnsNaN()
        {
            var ray = new Ray3d(new Vector3d(10.0, 0.0, 0.0), Vector3d.AxisX, true);
            var seg = new Segment3d(new Vector3d(5.0, 1.0, 0.0), Vector3d.AxisY, double.NaN);

            var dist = new DistRay3Segment3(ray, seg).Compute();
            Assert.True(double.IsNaN(dist.DistanceSquared));
            Assert.True(double.IsNaN(DistRay3Segment3.MinDistance(ray, seg)));
        }

        [Fact]
        public void VerySmallScaleRayAndSegment_ReturnsExpectedDistance()
        {
            double scale = 1e-170;
            var ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX, true);
            var seg = new Segment3d(new Vector3d(2.0 * scale, 0.0, scale), Vector3d.AxisY, scale);

            var dist = new DistRay3Segment3(ray, seg).Compute();
            double relErr = Math.Abs(dist.Get() - scale) / scale;
            Assert.True(relErr < 1e-9);
            double minRelErr = Math.Abs(DistRay3Segment3.MinDistance(ray, seg) - scale) / scale;
            Assert.True(minRelErr < 1e-9);
        }
}
}
