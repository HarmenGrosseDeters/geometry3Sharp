using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G1_R2_ConfirmedTests
    {
        [Fact]
        public void DistLine2Line2_ParallelFloatConvertedLines_ReportsSeparation()
        {
            Vector2f dirF = new Vector2f(1.0f, 1.0f).Normalized;
            Line2f lf1 = new Line2f(new Vector2f(0.0f, 0.0f), dirF);
            Line2f lf2 = new Line2f(new Vector2f(0.0f, 10.0f), dirF);
            Line2d l1 = lf1;
            Line2d l2 = lf2;

            double expectedDist = 10.0 * Math.Abs(l1.Direction.x) / l1.Direction.Length;
            DistLine2Line2 dist = new DistLine2Line2(l1, l2).Compute();

            Assert.True(Math.Abs(dist.Get() - expectedDist) < 1e-5);
            Assert.True(Math.Abs(dist.DistanceSquared - expectedDist * expectedDist) < 1e-4);

            Vector2d dNorm = new Vector2d(Math.Sqrt(1.0 + 6e-9), 0.0);
            Assert.True(dNorm.IsNormalized);
            DistLine2Line2 distNorm = new DistLine2Line2(
                new Line2d(Vector2d.Zero, dNorm),
                new Line2d(new Vector2d(0.0, 5.0), dNorm)).Compute();

            Assert.True(Math.Abs(distNorm.Get() - 5.0) < 1e-6);
            Assert.True(Math.Abs(distNorm.DistanceSquared - 25.0) < 1e-5);
        }

        [Fact]
        public void DistLine2Line2_ParallelLargeFiniteOriginOffset_ReturnsSeparation()
        {
            Line2d l1 = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Line2d l2 = new Line2d(new Vector2d(1e155, 3.0), Vector2d.AxisX);

            DistLine2Line2 dist = new DistLine2Line2(l1, l2).Compute();

            Assert.True(!double.IsNaN(dist.DistanceSquared) && !double.IsInfinity(dist.DistanceSquared));
            Assert.True(Math.Abs(dist.DistanceSquared - 9.0) < 1e-9);
            Assert.True(Math.Abs(dist.Get() - 3.0) < 1e-9);
        }

        [Fact]
        public void DistLine2Line2_SmallAngleAboveZeroTolerance_CrossingPointPrecision()
        {
            double alpha = 0.6;
            double theta = 1.01e-4;
            Vector2d d1 = new Vector2d(Math.Cos(alpha), Math.Sin(alpha)).Normalized;
            Vector2d d2 = new Vector2d(Math.Cos(alpha + theta), Math.Sin(alpha + theta)).Normalized;

            Line2d l1 = new Line2d(1e6 * d1, d1);
            Line2d l2 = new Line2d(1e6 * d2, d2);

            DistLine2Line2 dist = new DistLine2Line2(l1, l2).Compute();

            Assert.True(dist.DistanceSquared == 0.0);
            Assert.True(dist.Line1Closest.Length < 1e-4);
            Assert.True(dist.Line2Closest.Length < 1e-4);
            Assert.True(dist.Line1Closest.Distance(dist.Line2Closest) < 1e-6);
        }

        [Fact]
        public void DistLine2Line2_FixedSeedSmallAngleSweep_CrossingPointsAccurate()
        {
            Random rng = new Random(505);
            for (int i = 0; i < 50; ++i)
            {
                double alpha = rng.NextDouble() * 2.0 * Math.PI;
                double theta = 1.01e-4 + rng.NextDouble() * 2.0e-4;
                Vector2d d1 = new Vector2d(Math.Cos(alpha), Math.Sin(alpha)).Normalized;
                Vector2d d2 = new Vector2d(Math.Cos(alpha + theta), Math.Sin(alpha + theta)).Normalized;
                Vector2d crossing = new Vector2d(rng.NextDouble() * 20.0 - 10.0, rng.NextDouble() * 20.0 - 10.0);
                double k1 = (rng.Next(2) == 0 ? 1.0 : -1.0) * 1e6;
                double k2 = (rng.Next(2) == 0 ? 1.0 : -1.0) * 1e6;

                Line2d l1 = new Line2d(crossing + k1 * d1, d1);
                Line2d l2 = new Line2d(crossing + k2 * d2, d2);

                DistLine2Line2 dist = new DistLine2Line2(l1, l2).Compute();

                Assert.True(dist.Line1Closest.Distance(crossing) < 1e-4);
                Assert.True(dist.Line2Closest.Distance(crossing) < 1e-4);
                Assert.True(dist.Line1Closest.Distance(dist.Line2Closest) < 1e-6);
            }
        }

        [Fact]
        public void DistLine2Line2_VerySmallAngleIntersectingLines_SymmetricAndZero()
        {
            double theta = 5e-9;
            Vector2d d1 = Vector2d.AxisX;
            Vector2d d2 = new Vector2d(Math.Cos(theta), Math.Sin(theta)).Normalized;

            Line2d l1 = new Line2d(Vector2d.Zero, d1);
            Line2d l2 = new Line2d(new Vector2d(1e6, 0.0), d2);

            double d12 = DistLine2Line2.MinDistance(l1, l2);
            double d21 = DistLine2Line2.MinDistance(l2, l1);

            Assert.True(d12 < 1e-9);
            Assert.True(d21 < 1e-9);
            Assert.True(Math.Abs(d12 - d21) < 1e-9);
        }

        [Fact]
        public void DistLine2Segment2_NonParallelEndpointsFarAlongLine_MatchesTrueDistance()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            Segment2d segE0 = new Segment2d(new Vector2d(1e6, 1e-3), new Vector2d(1e6 + 1.0, 1.0 + 1e-3));
            DistLine2Segment2 distE0 = new DistLine2Segment2(line, segE0).Compute();
            Assert.True(Math.Abs(distE0.Get() - 1e-3) < 1e-6);
            Assert.True(Math.Abs(distE0.DistanceSquared - 1e-6) < 1e-9);
            Assert.True(Math.Abs(distE0.Get() - distE0.LineClosest.Distance(distE0.SegmentClosest)) < 1e-6);

            Segment2d segE1 = new Segment2d(new Vector2d(1e6 + 1.0, 1.0 + 1e-3), new Vector2d(1e6, 1e-3));
            DistLine2Segment2 distE1 = new DistLine2Segment2(line, segE1).Compute();
            Assert.True(Math.Abs(distE1.Get() - 1e-3) < 1e-6);
            Assert.True(Math.Abs(distE1.DistanceSquared - 1e-6) < 1e-9);
            Assert.True(Math.Abs(distE1.Get() - distE1.LineClosest.Distance(distE1.SegmentClosest)) < 1e-6);

            Segment2d segPerp = new Segment2d(new Vector2d(1e9, 3.0), new Vector2d(1e9, 5.0));
            DistLine2Segment2 distPerp = new DistLine2Segment2(line, segPerp).Compute();
            Assert.True(Math.Abs(distPerp.Get() - 3.0) < 1e-6);
            Assert.True(Math.Abs(distPerp.DistanceSquared - 9.0) < 1e-5);
            Assert.True(Math.Abs(distPerp.Get() - distPerp.LineClosest.Distance(distPerp.SegmentClosest)) < 1e-6);
        }

        [Fact]
        public void DistLine2Segment2_FixedSeedScale1e6Sweep_MatchesAnalyticAndSampledBound()
        {
            Random rng = new Random(707);
            for (int i = 0; i < 100; ++i)
            {
                double alpha = rng.NextDouble() * 2.0 * Math.PI;
                Vector2d ld = new Vector2d(Math.Cos(alpha), Math.Sin(alpha)).Normalized;
                Vector2d perp = new Vector2d(-ld.y, ld.x);
                Vector2d lo = new Vector2d(rng.NextDouble() * 100.0 - 50.0, rng.NextDouble() * 100.0 - 50.0);
                Line2d line = new Line2d(lo, ld);

                double along = 1e6 + rng.NextDouble() * 1e6;
                double sign = rng.Next(2) == 0 ? 1.0 : -1.0;
                double h0 = sign * (1e-3 + rng.NextDouble() * 0.5);
                double h1 = sign * (1e-3 + rng.NextDouble() * 1.5);
                double dt = 0.2 + rng.NextDouble() * 2.0;

                Vector2d basePt = lo + along * ld;
                Vector2d p0 = basePt + h0 * perp;
                Vector2d p1 = basePt + dt * ld + h1 * perp;
                Segment2d seg = new Segment2d(p0, p1);

                double expected = Math.Min(Math.Abs(h0), Math.Abs(h1));
                DistLine2Segment2 dist = new DistLine2Segment2(line, seg).Compute();
                double got = dist.Get();

                double minSampled = double.PositiveInfinity;
                for (int k = 0; k <= 64; ++k)
                {
                    Vector2d q = seg.PointBetween((double)k / 64.0);
                    double dSample = Math.Abs((q - lo).Cross(ld));
                    if (dSample < minSampled)
                        minSampled = dSample;
                }

                Assert.True(!double.IsNaN(dist.DistanceSquared) && !double.IsInfinity(dist.DistanceSquared));
                Assert.True(Math.Abs(got - expected) < 1e-5);
                Assert.True(got <= minSampled + 1e-5);
                Assert.True(Math.Abs(got - dist.LineClosest.Distance(dist.SegmentClosest)) < 1e-5);
            }
        }

        [Fact]
        public void DistLine2Segment2_ParallelFloatConvertedLine_ReportsSeparation()
        {
            Vector2f df = new Vector2f(1.0f, 3.0f).Normalized;
            Line2f lf = new Line2f(Vector2f.Zero, df);
            Line2d line = lf;

            Vector2d u = new Vector2d(df.x, df.y).Normalized;
            Vector2d perp = new Vector2d(-u.y, u.x);
            Vector2d center = 10.0 * perp;
            Segment2d seg = new Segment2d(center - 2.0 * u, center + 2.0 * u);

            DistLine2Segment2 dist = new DistLine2Segment2(line, seg).Compute();

            Assert.True(Math.Abs(dist.Get() - 10.0) < 1e-5);
            Assert.True(Math.Abs(dist.DistanceSquared - 100.0) < 1e-4);
        }

        [Fact]
        public void DistLine2Segment2_SmallAngleAboveZeroTolerance_CrossingClassification()
        {
            double alpha = 0.6;
            double theta = 1.01e-4;
            Vector2d ld = new Vector2d(Math.Cos(alpha), Math.Sin(alpha)).Normalized;
            Vector2d sd = new Vector2d(Math.Cos(alpha + theta), Math.Sin(alpha + theta)).Normalized;

            Line2d line = new Line2d(Vector2d.Zero, ld);
            Vector2d crossPt = 1e6 * ld;

            Segment2d crossingSeg = new Segment2d(crossPt, sd, 0.005);
            DistLine2Segment2 distCrossing = new DistLine2Segment2(line, crossingSeg).Compute();
            Assert.True(distCrossing.Get() < 1e-7);

            Segment2d disjointSeg = new Segment2d(crossPt + 0.01 * sd, sd, 0.005);
            double expectedDisjoint = 0.005 * Math.Sin(theta);
            DistLine2Segment2 distDisjoint = new DistLine2Segment2(line, disjointSeg).Compute();
            Assert.True(Math.Abs(distDisjoint.Get() - expectedDisjoint) < 1e-7);
        }

        [Fact]
        public void DistLine2Segment2_VerySmallAngleLongSegment_CrossingAndNonCrossing()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            Segment2d crossingSeg = new Segment2d(new Vector2d(0.0, -1.0), new Vector2d(1e9, 4.0));
            DistLine2Segment2 distCrossing = new DistLine2Segment2(line, crossingSeg).Compute();
            Assert.True(distCrossing.Get() < 1e-6);

            Segment2d nonCrossingSeg = new Segment2d(new Vector2d(0.0, 1.0), new Vector2d(1e9, 6.0));
            DistLine2Segment2 distNonCrossing = new DistLine2Segment2(line, nonCrossingSeg).Compute();
            Assert.True(Math.Abs(distNonCrossing.Get() - 1.0) < 1e-6);
        }

        [Fact]
        public void DistLine2Segment2_LargeFiniteOriginOffset_ReturnsSeparation()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            Segment2d segPar = new Segment2d(new Vector2d(1e155, 3.0), Vector2d.AxisX, 1.0);
            DistLine2Segment2 distPar = new DistLine2Segment2(line, segPar).Compute();
            Assert.True(!double.IsNaN(distPar.DistanceSquared) && !double.IsInfinity(distPar.DistanceSquared));
            Assert.True(Math.Abs(distPar.DistanceSquared - 9.0) < 1e-9);
            Assert.True(Math.Abs(distPar.Get() - 3.0) < 1e-9);

            Segment2d segPerp = new Segment2d(new Vector2d(1e155, 3.0), new Vector2d(1e155, 5.0));
            DistLine2Segment2 distPerp = new DistLine2Segment2(line, segPerp).Compute();
            Assert.True(!double.IsNaN(distPerp.DistanceSquared) && !double.IsInfinity(distPerp.DistanceSquared));
            Assert.True(Math.Abs(distPerp.DistanceSquared - 9.0) < 1e-9);
            Assert.True(Math.Abs(distPerp.Get() - 3.0) < 1e-9);
        }

        [Fact]
        public void Distance_ClosestPointOnLineT_OrthogonalLargeDifference_ReturnsZero()
        {
            Vector3f p0 = new Vector3f(-3e38f, 0.0f, 0.0f);
            Vector3f dir = Vector3f.AxisY;
            Vector3f pt = new Vector3f(3e38f, 0.0f, 0.0f);

            float t = Distance.ClosestPointOnLineT(p0, dir, pt);

            Assert.True(!float.IsNaN(t) && !float.IsInfinity(t));
            Assert.True(Math.Abs(t) < 1e-5f);
        }
}
}
