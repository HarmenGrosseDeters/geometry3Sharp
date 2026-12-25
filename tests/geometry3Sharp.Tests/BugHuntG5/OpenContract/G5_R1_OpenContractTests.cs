using System;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G5_R1_OpenContractTests
    {
        [Fact]
        public void ZeroDirectionRayAtLargeOffset_MatchesAnalyticDistance()
        {
            var ray = new Ray3d(new Vector3d(1e6, 1e-3, 0.0), Vector3d.Zero);
            var seg = new Segment3d(Vector3d.Zero, new Vector3d(1e6, 0.0, 0.0));

            var dist = new DistRay3Segment3(ray, seg).Compute();

            Assert.True(Math.Abs(dist.Get() - 1e-3) <= 1e-7);
            Assert.True(Math.Abs(DistRay3Segment3.MinDistance(ray, seg) - 1e-3) <= 1e-7);
            Assert.True(Math.Abs(dist.Get() - dist.RayClosest.Distance(dist.SegmentClosest)) <= 1e-7);
        }

        [Fact]
        public void NaNSegmentExtent_ProducesNaNDistance()
        {
            var rayA = new Ray3d(new Vector3d(10.0, 0.0, 0.0), Vector3d.AxisX);
            var segA = new Segment3d(new Vector3d(5.0, 3.0, 0.0), Vector3d.AxisY, double.NaN);

            var distA = new DistRay3Segment3(rayA, segA).Compute();

            Assert.True(double.IsNaN(distA.DistanceSquared));
            Assert.True(double.IsNaN(DistRay3Segment3.MinDistance(rayA, segA)));

            var rayB = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
            var segB = new Segment3d(
                new Vector3d(5.0, 3.0, 0.0),
                new Vector3d(Math.Cos(1e-3), Math.Sin(1e-3), 0.0),
                double.NaN);

            var distB = new DistRay3Segment3(rayB, segB).Compute();

            Assert.True(double.IsNaN(distB.DistanceSquared));
            Assert.True(double.IsNaN(DistRay3Segment3.MinDistance(rayB, segB)));
        }
}
}
