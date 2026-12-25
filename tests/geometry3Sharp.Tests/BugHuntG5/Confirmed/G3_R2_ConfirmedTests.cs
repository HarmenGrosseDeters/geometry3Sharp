using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G3_R2_ConfirmedTests
    {
        [Fact]
        public void Line3Ray3_SmallAngleConverging()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, 1e-3, 0.0), new Vector3d(1.0, -5e-9, 0.0).Normalized);
            DistLine3Ray3 q = new DistLine3Ray3(ray, line).Compute();
            double dist = q.Get();
            Assert.True(dist <= 1e-9);
            Assert.True(Math.Abs(q.RayParameter - 2e5) <= 1.0);
            Assert.True(Math.Abs(q.LineParameter - 2e5) <= 1.0);
        }

        [Fact]
        public void Line3Segment3_SmallAngleEndpointOnLine()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Segment3d seg = new Segment3d(new Vector3d(0.0, 1e-3, 0.0), new Vector3d(2e5, 0.0, 0.0));
            DistLine3Segment3 q = new DistLine3Segment3(line, seg).Compute();
            double dist = q.Get();
            Assert.True(dist <= 1e-9);
            Assert.True(Math.Abs(q.SegmentParameter - seg.Extent) <= 1.0);
        }

        [Fact]
        public void Line3Ray3_NearParallelSkewInterior()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, 100.0, 1e-6), new Vector3d(1.0, -2e-8, 0.0).Normalized);
            DistLine3Ray3 q = new DistLine3Ray3(ray, line).Compute();
            double dist = q.Get();
            Assert.True(Math.Abs(dist - 1e-6) <= 1e-9);
        }

        [Fact]
        public void Line3Segment3_NearParallelSkewInterior()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Segment3d seg = new Segment3d(new Vector3d(0.0, 100.0, 1e-6), new Vector3d(1.0, -2e-8, 0.0).Normalized, 1e10);
            DistLine3Segment3 q = new DistLine3Segment3(line, seg).Compute();
            double dist = q.Get();
            Assert.True(Math.Abs(dist - 1e-6) <= 1e-9);
        }

        [Fact]
        public void Line3Ray3_ParallelLargeOriginOffset()
        {
            Vector3d dir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Line3d line = new Line3d(new Vector3d(1e10, 0.0, 0.0), dir);
            Ray3d ray = new Ray3d(new Vector3d(1e10 + 100.0, 100.0 + 1e-6, 0.0), dir);
            double dist = new DistLine3Ray3(ray, line).Get();
            double expected = 1e-6 / Math.Sqrt(2.0);
            Assert.True(Math.Abs(dist - expected) <= 1e-9);
        }

        [Fact]
        public void Line3Segment3_ParallelLargeOriginOffset()
        {
            Vector3d dir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Line3d line = new Line3d(new Vector3d(1e10, 0.0, 0.0), dir);
            Segment3d seg = new Segment3d(new Vector3d(1e10 + 100.0, 100.0 + 1e-6, 0.0), dir, 1.0);
            double dist = new DistLine3Segment3(line, seg).Get();
            double expected = 1e-6 / Math.Sqrt(2.0);
            Assert.True(Math.Abs(dist - expected) <= 1e-9);
        }

        [Fact]
        public void Line3Ray3_BoundaryClampedLargeOriginOffset()
        {
            Vector3d dir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Line3d line = new Line3d(new Vector3d(1e10, 0.0, 0.0), dir);
            Ray3d ray = new Ray3d(new Vector3d(1e10 + 100.0, 100.0 + 1e-6, 1e-7), Vector3d.AxisZ);
            double dist = new DistLine3Ray3(ray, line).Get();
            double expected = Math.Sqrt(0.5e-12 + 1e-14);
            Assert.True(Math.Abs(dist - expected) <= 1e-9);
        }

        [Fact]
        public void Line3Segment3_BoundaryClampedLargeOriginOffset()
        {
            Vector3d dir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Line3d line = new Line3d(new Vector3d(1e10, 0.0, 0.0), dir);
            Segment3d seg = new Segment3d(new Vector3d(1e10 + 100.0, 100.0 + 1e-6, 1.0 + 1e-7), Vector3d.AxisZ, 1.0);
            double dist = new DistLine3Segment3(line, seg).Get();
            double expected = Math.Sqrt(0.5e-12 + 1e-14);
            Assert.True(Math.Abs(dist - expected) <= 1e-9);
        }

        [Fact]
        public void Line3Segment3_ZeroLengthSegmentFarAlongLine()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Vector3d p = new Vector3d(1e6, 5e-3, 0.0);
            Segment3d seg = new Segment3d(p, p);
            DistLine3Segment3 q = new DistLine3Segment3(line, seg).Compute();
            double dist = q.Get();
            Assert.True(Math.Abs(dist - 5e-3) <= 1e-9);
            Assert.True(Math.Abs(q.DistanceSquared - q.LineClosest.DistanceSquared(q.SegmentClosest)) <= 1e-9);
        }

        [Fact]
        public void Line3Ray3_LargeOriginAlongLineDirection()
        {
            Line3d line = new Line3d(new Vector3d(1e160, 0.0, 0.0), Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, 1.0, 0.0), Vector3d.AxisY);
            DistLine3Ray3 q = new DistLine3Ray3(ray, line).Compute();
            double dist = q.Get();
            Assert.True(!double.IsNaN(dist) && !double.IsInfinity(dist));
            Assert.True(Math.Abs(dist - 1.0) <= 1e-9);
        }

        [Fact]
        public void Line3Segment3_LargeOriginAlongLineDirection()
        {
            Line3d line = new Line3d(new Vector3d(1e160, 0.0, 0.0), Vector3d.AxisX);
            Segment3d seg = new Segment3d(new Vector3d(0.0, 1.0, 0.0), new Vector3d(0.0, 2.0, 0.0));
            DistLine3Segment3 q = new DistLine3Segment3(line, seg).Compute();
            double dist = q.Get();
            Assert.True(!double.IsNaN(dist) && !double.IsInfinity(dist));
            Assert.True(Math.Abs(dist - 1.0) <= 1e-9);
        }

        [Fact]
        public void Line3Ray3_RayConstructorNearUnitDirection()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, -1e6, 5000.0), new Vector3d(0.0, 1.0 + 4.9e-9, 0.0));
            DistLine3Ray3 q = new DistLine3Ray3(ray, line).Compute();
            double dist = q.Get();
            Assert.True(Math.Abs(dist - 5000.0) <= 1e-3);
            Assert.True(Math.Abs(dist - q.LineClosest.Distance(q.RayClosest)) <= 1e-3);
        }

        [Fact]
        public void Line3Segment3_ImplicitFloatSegmentConversion()
        {
            Vector3f dirF = new Vector3f(19.0f, 20.0f, 20.0f).Normalized;
            Segment3f segF = new Segment3f(Vector3f.Zero, dirF, 2e6f);
            Segment3d seg = segF;
            Vector3d u = seg.Direction.Normalized;
            Vector3d ld = new Vector3d(-u.y, u.x, 0.0).Normalized;
            Vector3d n = ld.Cross(u).Normalized;
            Line3d line = new Line3d(1e6 * u + 5000.0 * n, ld);
            DistLine3Segment3 q = new DistLine3Segment3(line, seg).Compute();
            double dist = q.Get();
            Assert.True(Math.Abs(dist - 5000.0) <= 1e-2);
            Assert.True(Math.Abs(dist - q.LineClosest.Distance(q.SegmentClosest)) <= 1e-2);
        }

        [Fact]
        public void Line3Ray3_SmallScaleSeparation()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, 1e-170, 0.0), Vector3d.AxisY);
            double dist = new DistLine3Ray3(ray, line).Get();
            Assert.True(Math.Abs(dist - 1e-170) <= 1e-176);
        }

        [Fact]
        public void Line3Segment3_SmallScaleSeparation()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Segment3d seg = new Segment3d(new Vector3d(0.0, 1.5e-170, 0.0), Vector3d.AxisY, 0.5e-170);
            double dist = new DistLine3Segment3(line, seg).Get();
            Assert.True(Math.Abs(dist - 1e-170) <= 1e-176);
        }
}
}
