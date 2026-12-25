using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G1_R1_OpenContractTests
    {
        [Fact]
        public void DistLine2Line2_ZeroDirectionLine_DistanceAndClosestPoints()
        {
            Line2d line1 = Line2d.FromPoints(new Vector2d(0.0, 0.0), new Vector2d(0.0, 0.0));
            Line2d line2 = new Line2d(new Vector2d(10.0, 5.0), Vector2d.AxisX);

            DistLine2Line2 dist = new DistLine2Line2(line1, line2).Compute();

            Assert.InRange(dist.DistanceSquared, 25.0 - 1e-9, 25.0 + 1e-9);
            Assert.InRange(dist.Get(), 5.0 - 1e-9, 5.0 + 1e-9);
            Assert.InRange(dist.Line1Closest.Distance(dist.Line2Closest), 5.0 - 1e-9, 5.0 + 1e-9);

            Line2d line3 = Line2d.FromPoints(new Vector2d(3.0, 4.0), new Vector2d(3.0, 4.0));
            DistLine2Line2 distBoth = new DistLine2Line2(line1, line3).Compute();

            Assert.InRange(distBoth.DistanceSquared, 25.0 - 1e-9, 25.0 + 1e-9);
            Assert.InRange(distBoth.Get(), 5.0 - 1e-9, 5.0 + 1e-9);
        }

        [Fact]
        public void DistLine2Line2_NonFiniteOriginNonParallel_DistanceIsNaN()
        {
            Line2d lineNaN = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Line2d lineY = new Line2d(Vector2d.Zero, Vector2d.AxisY);

            DistLine2Line2 distNaN = new DistLine2Line2(lineNaN, lineY).Compute();
            Assert.True(double.IsNaN(distNaN.DistanceSquared));
            Assert.True(double.IsNaN(distNaN.Get()));

            Line2d lineInf = new Line2d(new Vector2d(double.PositiveInfinity, 0.0), Vector2d.AxisX);
            DistLine2Line2 distInf = new DistLine2Line2(lineInf, lineY).Compute();
            Assert.True(double.IsNaN(distInf.DistanceSquared));
            Assert.True(double.IsNaN(distInf.Get()));
        }

        [Fact]
        public void DistLine2Segment2_ZeroDirectionLine_DistanceAndClosestPoints()
        {
            Line2d line = Line2d.FromPoints(new Vector2d(0.0, 5.0), new Vector2d(0.0, 5.0));
            Segment2d seg = new Segment2d(new Vector2d(-2.0, 0.0), new Vector2d(2.0, 0.0));

            DistLine2Segment2 dist = new DistLine2Segment2(line, seg).Compute();

            Assert.InRange(dist.DistanceSquared, 25.0 - 1e-9, 25.0 + 1e-9);
            Assert.InRange(dist.Get(), 5.0 - 1e-9, 5.0 + 1e-9);
            Assert.InRange(dist.LineClosest.Distance(dist.SegmentClosest), 5.0 - 1e-9, 5.0 + 1e-9);

            Segment2d zeroSeg = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(0.0, 0.0));
            DistLine2Segment2 distBoth = new DistLine2Segment2(line, zeroSeg).Compute();

            Assert.InRange(distBoth.DistanceSquared, 25.0 - 1e-9, 25.0 + 1e-9);
            Assert.InRange(distBoth.Get(), 5.0 - 1e-9, 5.0 + 1e-9);
        }

        [Fact]
        public void DistLine2Segment2_NaNExtentParallel_ReturnsNaN()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d seg = new Segment2d(new Vector2d(0.0, 3.0), Vector2d.AxisX, double.NaN);

            DistLine2Segment2 dist = new DistLine2Segment2(line, seg).Compute();

            Assert.True(double.IsNaN(dist.DistanceSquared));
            Assert.True(double.IsNaN(dist.Get()));
        }

        [Fact]
        public void Distance_ClosestPointOnLineT_NonUnitDirection_ReturnsParameterMinimizingDistance()
        {
            Vector3f p0 = new Vector3f(1.0f, 2.0f, 3.0f);
            Vector3f dir = new Vector3f(2.0f, 0.0f, 0.0f);
            Vector3f pt = new Vector3f(5.0f, 6.0f, 3.0f);

            float t = Distance.ClosestPointOnLineT(p0, dir, pt);
            Vector3f closest = p0 + t * dir;

            Assert.InRange(t, 2.0f - 1e-5f, 2.0f + 1e-5f);
            Assert.True(closest.Distance(new Vector3f(5.0f, 2.0f, 3.0f)) <= 1e-4f);
        }
}
}
