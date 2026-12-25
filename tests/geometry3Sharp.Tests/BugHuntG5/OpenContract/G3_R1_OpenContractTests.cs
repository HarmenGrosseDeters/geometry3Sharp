using System;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G3_R1_OpenContractTests
    {
        [Fact]
        public void Line3Ray3_ZeroDirectionRayAtLargeLineParam_DistanceMatchesClosestPoints()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(1e6, 0.0, 1e-3), Vector3d.Zero);

            DistLine3Ray3 d = new DistLine3Ray3(ray, line).Compute();

            Assert.True(Math.Abs(d.Get() - 1e-3) < 1e-9);
            Assert.True(Math.Abs(d.DistanceSquared - (d.LineClosest - d.RayClosest).LengthSquared) < 1e-12);
        }

        [Fact]
        public void Line3Ray3_NaNRayDirection_PropagatesNaN()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, 5.0, 0.0), new Vector3d(double.NaN, 0.0, 0.0), true);

            DistLine3Ray3 d = new DistLine3Ray3(ray, line).Compute();

            Assert.True(double.IsNaN(d.DistanceSquared));
            Assert.True(double.IsNaN(d.Get()));
        }

        [Fact]
        public void Line3Segment3_NaNSegmentDirection_PropagatesNaN()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Segment3d seg = new Segment3d(new Vector3d(0.0, 5.0, 0.0), new Vector3d(double.NaN, 0.0, 0.0), 1.0);

            DistLine3Segment3 d = new DistLine3Segment3(line, seg).Compute();

            Assert.True(double.IsNaN(d.DistanceSquared));
            Assert.True(double.IsNaN(d.Get()));
        }
}
}
