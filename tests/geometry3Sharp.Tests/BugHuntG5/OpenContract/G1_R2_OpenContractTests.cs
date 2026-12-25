using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G1_R2_OpenContractTests
    {
        [Fact]
        public void DistLine2Line2_ZeroDirectionLine_MatchesPointToLineDistance()
        {
            Line2d line1 = Line2d.FromPoints(new Vector2d(0.0, 5.0), new Vector2d(0.0, 5.0));
            Line2d line2 = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            DistLine2Line2 dist = new DistLine2Line2(line1, line2).Compute();

            Assert.True(Math.Abs(dist.DistanceSquared - 25.0) < 1e-9);
            Assert.True(Math.Abs(dist.Get() - 5.0) < 1e-9);
            Assert.True(Math.Abs(dist.Line1Closest.DistanceSquared(dist.Line2Closest) - dist.DistanceSquared) < 1e-9);

            Line2d pA = Line2d.FromPoints(Vector2d.Zero, Vector2d.Zero);
            Line2d pB = Line2d.FromPoints(new Vector2d(3.0, 4.0), new Vector2d(3.0, 4.0));
            DistLine2Line2 distPts = new DistLine2Line2(pA, pB).Compute();

            Assert.True(Math.Abs(distPts.DistanceSquared - 25.0) < 1e-9);
            Assert.True(Math.Abs(distPts.Get() - 5.0) < 1e-9);
        }

        [Fact]
        public void DistLine2Line2_NaNOriginOrthogonalLines_ReturnsNaN()
        {
            Line2d l1 = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Line2d l2 = new Line2d(Vector2d.Zero, Vector2d.AxisY);

            DistLine2Line2 dist = new DistLine2Line2(l1, l2).Compute();

            Assert.True(double.IsNaN(dist.DistanceSquared));
            Assert.True(double.IsNaN(dist.Get()));
        }

        [Fact]
        public void DistLine2Segment2_ZeroDirectionLine_MatchesPointToSegmentDistance()
        {
            Line2d lineA = Line2d.FromPoints(new Vector2d(5.0, 4.0), new Vector2d(5.0, 4.0));
            Segment2d segA = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(10.0, 0.0));
            DistLine2Segment2 distA = new DistLine2Segment2(lineA, segA).Compute();

            Assert.True(Math.Abs(distA.DistanceSquared - 16.0) < 1e-9);
            Assert.True(Math.Abs(distA.Get() - 4.0) < 1e-9);
            Assert.True(Math.Abs(distA.LineClosest.Distance(distA.SegmentClosest) - distA.Get()) < 1e-9);

            Line2d lineB = Line2d.FromPoints(new Vector2d(3.0, 4.0), new Vector2d(3.0, 4.0));
            Segment2d segB = new Segment2d(Vector2d.Zero, Vector2d.Zero);
            DistLine2Segment2 distB = new DistLine2Segment2(lineB, segB).Compute();

            Assert.True(Math.Abs(distB.DistanceSquared - 25.0) < 1e-9);
            Assert.True(Math.Abs(distB.Get() - 5.0) < 1e-9);
        }

        [Fact]
        public void Distance_ClosestPointOnLineT_NonUnitDirection_ReturnsMinimizingParameter()
        {
            Vector3f p0 = Vector3f.Zero;
            Vector3f dir = new Vector3f(2.0f, 0.0f, 0.0f);
            Vector3f pt = new Vector3f(4.0f, 3.0f, 0.0f);

            float t = Distance.ClosestPointOnLineT(p0, dir, pt);

            Assert.True(Math.Abs(t - 2.0f) < 1e-5f);
            Assert.True(Math.Abs(((p0 + t * dir) - pt).Length - 3.0f) < 1e-4f);
        }
}
}
