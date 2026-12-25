using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G1_R1_ConfirmedTests
    {
        [Fact]
        public void DistLine2Line2_SmallAngleAboveThreshold_ClosestPointsMatchIntersection()
        {
            Line2d line1 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Vector2d exactCross = new Vector2d(1e6, 0.0);

            for (int i = 0; i < 20; ++i)
            {
                double theta = (1.01 + 0.02 * i) * 1e-4;
                Vector2d dir2 = new Vector2d(Math.Cos(theta), Math.Sin(theta));

                Line2d line2 = new Line2d(exactCross, dir2);
                DistLine2Line2 dist = new DistLine2Line2(line1, line2).Compute();

                Assert.Equal(0.0, dist.DistanceSquared);
                Assert.True(dist.Line1Closest.Distance(dist.Line2Closest) <= 1e-5);
                Assert.True(dist.Line1Closest.Distance(exactCross) <= 1e-5);

                Line2d line2Offset = new Line2d(new Vector2d(0.0, 1e6), dir2);
                DistLine2Line2 distOffset = new DistLine2Line2(line1, line2Offset).Compute();

                Assert.Equal(0.0, distOffset.DistanceSquared);
                Assert.True(distOffset.Line1Closest.Distance(distOffset.Line2Closest) <= 1e-5);
            }
        }

        [Fact]
        public void DistLine2Line2_SmallAngleRandomSweep_ClosestPointsConsistent()
        {
            Random rng = new Random(12345);

            for (int i = 0; i < 50; ++i)
            {
                double phi = rng.NextDouble() * 2.0 * Math.PI;
                double theta = (1.01 + 0.5 * rng.NextDouble()) * 1e-4;
                Vector2d d1 = new Vector2d(Math.Cos(phi), Math.Sin(phi));
                Vector2d d2 = new Vector2d(Math.Cos(phi + theta), Math.Sin(phi + theta));
                Vector2d pCross = new Vector2d((rng.NextDouble() - 0.5) * 2e4, (rng.NextDouble() - 0.5) * 2e4);
                double offset = 5e6 * (0.5 + rng.NextDouble());

                Line2d line1 = new Line2d(pCross + offset * d1, d1);
                Line2d line2 = new Line2d(pCross, d2);

                DistLine2Line2 dist = new DistLine2Line2(line1, line2).Compute();

                Assert.Equal(0.0, dist.DistanceSquared);
                Assert.True(dist.Line1Closest.Distance(pCross) <= 1e-3);
                Assert.True(dist.Line2Closest.Distance(pCross) <= 1e-3);
            }
        }

        [Fact]
        public void DistLine2Line2_ParallelFarOriginSeparation_ReturnsFiniteDistance()
        {
            Line2d line1 = new Line2d(new Vector2d(1e160, 0.0), Vector2d.AxisX);
            Line2d line2 = new Line2d(new Vector2d(0.0, 3.0), Vector2d.AxisX);

            DistLine2Line2 dist = new DistLine2Line2(line1, line2).Compute();

            Assert.True(!double.IsNaN(dist.DistanceSquared) && !double.IsInfinity(dist.DistanceSquared));
            Assert.InRange(dist.DistanceSquared, 9.0 - 1e-9, 9.0 + 1e-9);
            Assert.InRange(dist.Get(), 3.0 - 1e-9, 3.0 + 1e-9);
        }

        [Fact]
        public void DistLine2Line2_VerySmallAngleIntersectingLines_OrderInvariance()
        {
            Line2d line1 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Line2d line2 = new Line2d(new Vector2d(1e9, 0.0), new Vector2d(1.0, 5e-9).Normalized);

            double d12 = DistLine2Line2.MinDistance(line1, line2);
            double d21 = DistLine2Line2.MinDistance(line2, line1);

            Assert.InRange(d12, 0.0, 1e-6);
            Assert.InRange(d21, 0.0, 1e-6);
            Assert.True(Math.Abs(d12 - d21) <= 1e-6);
        }

        [Fact]
        public void DistLine2Segment2_NonParallelEndpointsFarOrLong_MatchesAnalyticDistance()
        {
            Line2d xAxis = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            Segment2d segFarE0 = new Segment2d(new Vector2d(1e9, 3.0), new Vector2d(1e9, 5.0));
            DistLine2Segment2 distFarE0 = new DistLine2Segment2(xAxis, segFarE0).Compute();
            Assert.InRange(distFarE0.DistanceSquared, 9.0 - 1e-6, 9.0 + 1e-6);
            Assert.InRange(distFarE0.Get(), 3.0 - 1e-6, 3.0 + 1e-6);

            Segment2d segFarE1 = new Segment2d(new Vector2d(1e9, 5.0), new Vector2d(1e9, 3.0));
            DistLine2Segment2 distFarE1 = new DistLine2Segment2(xAxis, segFarE1).Compute();
            Assert.InRange(distFarE1.DistanceSquared, 9.0 - 1e-6, 9.0 + 1e-6);
            Assert.InRange(distFarE1.Get(), 3.0 - 1e-6, 3.0 + 1e-6);

            Segment2d segFarOver = new Segment2d(new Vector2d(1e9, 2.0), new Vector2d(1e9, 14.2));
            DistLine2Segment2 distFarOver = new DistLine2Segment2(xAxis, segFarOver).Compute();
            Assert.InRange(distFarOver.DistanceSquared, 4.0 - 1e-6, 4.0 + 1e-6);
            Assert.InRange(distFarOver.Get(), 2.0 - 1e-6, 2.0 + 1e-6);

            Line2d lineOffset = new Line2d(new Vector2d(1000.0, 0.0), Vector2d.AxisX);
            Segment2d segSmall = new Segment2d(new Vector2d(0.0, 1e-6), new Vector2d(0.0, 2e-6));
            DistLine2Segment2 distSmall = new DistLine2Segment2(lineOffset, segSmall).Compute();
            Assert.InRange(distSmall.Get(), 1e-6 - 1e-9, 1e-6 + 1e-9);

            Segment2d segLong = new Segment2d(new Vector2d(0.0, 1e-3), new Vector2d(0.0, 2e6 + 1e-3));
            DistLine2Segment2 distLong = new DistLine2Segment2(xAxis, segLong).Compute();
            Assert.InRange(distLong.Get(), 1e-3 - 1e-6, 1e-3 + 1e-6);

            Segment2d segZeroExt = new Segment2d(new Vector2d(1e9, 3.0), Vector2d.AxisY, 0.0);
            DistLine2Segment2 distZeroExt = new DistLine2Segment2(xAxis, segZeroExt).Compute();
            Assert.InRange(distZeroExt.Get(), 3.0 - 1e-6, 3.0 + 1e-6);
        }

        [Fact]
        public void DistLine2Segment2_FarOriginRandomSweep_MatchesBruteForceAndAnalytic()
        {
            Random rng = new Random(67890);

            for (int i = 0; i < 50; ++i)
            {
                double phi = rng.NextDouble() * 2.0 * Math.PI;
                Vector2d dir = new Vector2d(Math.Cos(phi), Math.Sin(phi));
                Vector2d perp = new Vector2d(-dir.y, dir.x);
                double offset = (0.5 + 0.5 * rng.NextDouble()) * 1e9;

                Line2d line = new Line2d(offset * dir, dir);

                double d0 = 1.0 + 4.0 * rng.NextDouble();
                double d1 = d0 + 1.0 + 7.0 * rng.NextDouble();
                double along = (rng.NextDouble() - 0.5) * 6.0;

                Vector2d p0 = d0 * perp;
                Vector2d p1 = along * dir + d1 * perp;
                Segment2d seg = (i % 2 == 0) ? new Segment2d(p0, p1) : new Segment2d(p1, p0);

                double expectedDist = Math.Min(
                    Math.Abs((seg.P0 - line.Origin).Cross(line.Direction)),
                    Math.Abs((seg.P1 - line.Origin).Cross(line.Direction)));

                double minSampleDist = double.PositiveInfinity;
                for (int k = 0; k <= 100; ++k)
                {
                    Vector2d q = seg.PointBetween(k / 100.0);
                    double sampleDist = Math.Abs((q - line.Origin).Cross(line.Direction));
                    if (sampleDist < minSampleDist)
                        minSampleDist = sampleDist;
                }

                DistLine2Segment2 dist = new DistLine2Segment2(line, seg).Compute();
                double computedDist = dist.Get();

                Assert.True(!double.IsNaN(computedDist) && !double.IsInfinity(computedDist));
                Assert.True(Math.Abs(computedDist - expectedDist) <= 1e-3);
                Assert.True(computedDist <= minSampleDist + 1e-3);
                Assert.True(Math.Abs(computedDist - dist.LineClosest.Distance(dist.SegmentClosest)) <= 1e-3);
            }
        }

        [Fact]
        public void DistLine2Segment2_FarOriginSeparation_ReturnsFiniteDistance()
        {
            Line2d line = new Line2d(new Vector2d(1e160, 0.0), Vector2d.AxisX);

            Segment2d segParallel = new Segment2d(new Vector2d(0.0, 3.0), Vector2d.AxisX, 1.0);
            DistLine2Segment2 distParallel = new DistLine2Segment2(line, segParallel).Compute();
            Assert.True(!double.IsNaN(distParallel.DistanceSquared) && !double.IsInfinity(distParallel.DistanceSquared));
            Assert.InRange(distParallel.DistanceSquared, 9.0 - 1e-9, 9.0 + 1e-9);
            Assert.InRange(distParallel.Get(), 3.0 - 1e-9, 3.0 + 1e-9);

            Segment2d segPerpE0 = new Segment2d(new Vector2d(0.0, 3.0), new Vector2d(0.0, 5.0));
            DistLine2Segment2 distPerpE0 = new DistLine2Segment2(line, segPerpE0).Compute();
            Assert.True(!double.IsNaN(distPerpE0.DistanceSquared) && !double.IsInfinity(distPerpE0.DistanceSquared));
            Assert.InRange(distPerpE0.DistanceSquared, 9.0 - 1e-9, 9.0 + 1e-9);

            Segment2d segPerpE1 = new Segment2d(new Vector2d(0.0, 5.0), new Vector2d(0.0, 3.0));
            DistLine2Segment2 distPerpE1 = new DistLine2Segment2(line, segPerpE1).Compute();
            Assert.True(!double.IsNaN(distPerpE1.DistanceSquared) && !double.IsInfinity(distPerpE1.DistanceSquared));
            Assert.InRange(distPerpE1.DistanceSquared, 9.0 - 1e-9, 9.0 + 1e-9);
        }

        [Fact]
        public void DistLine2Segment2_SmallAngleAboveThreshold_CrossingAccuracy()
        {
            Line2d xAxis = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Vector2d exactCross = new Vector2d(1e6, 0.0);

            for (int i = 0; i < 20; ++i)
            {
                double theta = (1.01 + 0.02 * i) * 1e-4;
                Vector2d d1 = new Vector2d(Math.Cos(theta), Math.Sin(theta));
                Segment2d seg = new Segment2d(exactCross, d1, 1.0);

                DistLine2Segment2 dist = new DistLine2Segment2(xAxis, seg).Compute();

                Assert.Equal(0.0, dist.DistanceSquared);
                Assert.True(dist.LineClosest.Distance(dist.SegmentClosest) <= 1e-5);
                Assert.True(dist.LineClosest.Distance(exactCross) <= 1e-5);
            }

            double phi = 0.7;
            Vector2d d0 = new Vector2d(Math.Cos(phi), Math.Sin(phi));
            Line2d rotLine = new Line2d(Vector2d.Zero, d0);
            Vector2d center = 1e7 * d0;

            for (int i = 0; i < 20; ++i)
            {
                double theta = (1.01 + 0.02 * i) * 1e-4;
                Vector2d d1 = new Vector2d(Math.Cos(phi + theta), Math.Sin(phi + theta));
                Segment2d shortSeg = new Segment2d(center, d1, 0.01);

                DistLine2Segment2 dist = new DistLine2Segment2(rotLine, shortSeg).Compute();

                Assert.Equal(0.0, dist.DistanceSquared);
                Assert.True(Math.Abs(dist.SegmentParameter) <= 1e-3);
            }
        }
}
}
