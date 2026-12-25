using System;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G3_R1_ConfirmedTests
    {
        [Fact]
        public void Line3Segment3_SmallAngleSkewOffset_EndpointAndReversal()
        {
            double theta = 1e-5;
            Line3d line = new Line3d(new Vector3d(0.0, 5e-5, 1e4), Vector3d.AxisX);
            Vector3d segDir = new Vector3d(Math.Cos(theta), Math.Sin(theta), 0.0).Normalized;
            Segment3d seg = new Segment3d(Vector3d.Zero, segDir, 1.0);
            Segment3d segRev = new Segment3d(seg.P1, seg.P0);

            DistLine3Segment3 dFwd = new DistLine3Segment3(line, seg).Compute();
            DistLine3Segment3 dRev = new DistLine3Segment3(line, segRev).Compute();

            Assert.True(Math.Abs(dFwd.SegmentParameter - 1.0) < 1e-9);
            Assert.True((dFwd.SegmentClosest - seg.P1).Length < 1e-9);
            Assert.True((dFwd.SegmentClosest - dRev.SegmentClosest).Length < 1e-9);
        }

        [Fact]
        public void Line3Segment3_LargeOffsetSkewAngle_EndpointSelection()
        {
            double invSqrt2 = 1.0 / Math.Sqrt(2.0);
            Vector3d segDir = new Vector3d(invSqrt2, invSqrt2, 0.0).Normalized;
            Line3d line = new Line3d(new Vector3d(1e7, 1e-5, 1e4), Vector3d.AxisX);
            Segment3d seg = new Segment3d(Vector3d.Zero, segDir, 1e-6);

            DistLine3Segment3 d = new DistLine3Segment3(line, seg).Compute();

            Assert.True(Math.Abs(d.SegmentParameter - 1e-6) < 1e-12);
            Assert.True((d.SegmentClosest - seg.P1).Length < 1e-12);
        }

        [Fact]
        public void Line3Ray3_CoplanarSmallAngleCrossing_DistanceZero()
        {
            double theta = 2e-8;
            double offset = 1e6;
            for (int i = 0; i < 16; ++i) {
                double phi = 0.2 + 0.37 * i;
                Vector3d d0 = new Vector3d(Math.Cos(phi), Math.Sin(phi), 0.0).Normalized;
                Vector3d d1 = new Vector3d(Math.Cos(phi - theta), Math.Sin(phi - theta), 0.0).Normalized;
                Vector3d perp = new Vector3d(-d0.y, d0.x, 0.0);

                Line3d line = new Line3d(Vector3d.Zero, d0);
                Ray3d ray = new Ray3d(offset * perp, d1, true);

                double dist = DistLine3Ray3.MinDistance(ray, line);
                Assert.True(dist < 1e-6);
            }
        }

        [Fact]
        public void Line3Segment3_CoplanarSmallAngleCrossing_DistanceZero()
        {
            double theta = 2e-8;
            double offset = 1e6;
            for (int i = 0; i < 16; ++i) {
                double phi = 0.2 + 0.37 * i;
                Vector3d d0 = new Vector3d(Math.Cos(phi), Math.Sin(phi), 0.0).Normalized;
                Vector3d d1 = new Vector3d(Math.Cos(phi - theta), Math.Sin(phi - theta), 0.0).Normalized;
                Vector3d perp = new Vector3d(-d0.y, d0.x, 0.0);

                Line3d line = new Line3d(Vector3d.Zero, d0);
                Segment3d seg = new Segment3d(offset * perp, d1, 1e14);

                double dist = DistLine3Segment3.MinDistance(line, seg);
                Assert.True(dist < 1e-6);
            }
        }

        [Fact]
        public void Line3Segment3_ZeroLengthSegmentAtLargeLineParam_DistanceMatchesClosestPoints()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Vector3d p = new Vector3d(1e6, 0.0, 1e-3);
            Segment3d seg = new Segment3d(p, p);

            DistLine3Segment3 d = new DistLine3Segment3(line, seg).Compute();

            Assert.True(Math.Abs(d.Get() - 1e-3) < 1e-9);
            Assert.True(Math.Abs(d.DistanceSquared - (d.LineClosest - d.SegmentClosest).LengthSquared) < 1e-12);
        }

        [Fact]
        public void Line3Ray3_LargeFiniteOriginOffset_FiniteDistance()
        {
            Line3d line = new Line3d(new Vector3d(1e155, 0.0, 0.0), Vector3d.AxisX);
            Ray3d[] rays = new Ray3d[] {
                new Ray3d(new Vector3d(0.0, -1.0, 1.0), Vector3d.AxisY),
                new Ray3d(new Vector3d(0.0, 1.0, 0.0), Vector3d.AxisY),
                new Ray3d(new Vector3d(0.0, 1.0, 0.0), Vector3d.AxisX)
            };

            for (int i = 0; i < rays.Length; ++i) {
                DistLine3Ray3 d = new DistLine3Ray3(rays[i], line).Compute();
                Assert.True(!double.IsNaN(d.DistanceSquared) && !double.IsInfinity(d.DistanceSquared));
                Assert.True(Math.Abs(d.Get() - 1.0) < 1e-12);
            }
        }

        [Fact]
        public void Line3Segment3_LargeFiniteOriginOffset_FiniteDistance()
        {
            Line3d line = new Line3d(new Vector3d(1e155, 0.0, 0.0), Vector3d.AxisX);
            Segment3d[] segs = new Segment3d[] {
                new Segment3d(new Vector3d(0.0, -1.0, 1.0), new Vector3d(0.0, 1.0, 1.0)),
                new Segment3d(new Vector3d(0.0, 1.0, 0.0), new Vector3d(0.0, 2.0, 0.0)),
                new Segment3d(new Vector3d(0.0, 1.0, 0.0), new Vector3d(2.0, 1.0, 0.0))
            };

            for (int i = 0; i < segs.Length; ++i) {
                DistLine3Segment3 d = new DistLine3Segment3(line, segs[i]).Compute();
                Assert.True(!double.IsNaN(d.DistanceSquared) && !double.IsInfinity(d.DistanceSquared));
                Assert.True(Math.Abs(d.Get() - 1.0) < 1e-12);
            }
        }

        [Fact]
        public void Line3Ray3_UltraSmallConvergingAngle_DistanceAtIntersection()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(0.0, 1.0, 0.0), new Vector3d(1.0, -5e-9, 0.0));

            double witnessDist = (ray.PointAt(2e8) - line.PointAt(2e8)).Length;
            Assert.True(witnessDist < 1e-12);

            double dist = DistLine3Ray3.MinDistance(ray, line);
            Assert.True(dist < 1e-6);
        }

        [Fact]
        public void Line3Segment3_UltraSmallAngleEndpointOnLine_DistanceZero()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Segment3d seg = new Segment3d(new Vector3d(0.0, 2.0, 0.0), new Vector3d(4e8, 0.0, 0.0));

            double endpointDist = Math.Sqrt(line.DistanceSquared(seg.P1));
            Assert.True(endpointDist < 1e-12);

            double dist = DistLine3Segment3.MinDistance(line, seg);
            Assert.True(dist < 1e-6);
        }
}
}
