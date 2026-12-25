using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The 2D classes share upstream's quadratic form with DistPoint3Triangle3 (#3898, package 8): small gaps read as 0 </summary>
    public class DistSegment2SmallGapTests
    {
        // an end of one segment at a gap from the inside of the other, at an angle of 20 to 160 degrees
        static void Case(Random r, double gap, out Segment2d stem, out Segment2d bar, out double exact)
        {
            double turn = 2 * Math.PI * r.NextDouble(), angle = Math.PI * (20 + 140 * r.NextDouble()) / 180;
            var u = new Vector2d(Math.Cos(turn), Math.Sin(turn));
            Vector2d n = u.Perp;
            Vector2d foot = (0.8 * r.NextDouble() - 0.4) * u;
            Vector2d end = foot + gap * n;
            bar = new Segment2d(-0.5 * u, 0.5 * u);
            stem = new Segment2d(end, end + 0.7 * (Math.Cos(angle) * u + Math.Sin(angle) * n));
            // the coordinates of the end are rounded: its distance to the line of the bar as stored
            exact = Math.Abs((stem.P0 - bar.Center).Dot(bar.Direction.Perp));
        }

        [Fact]
        public void SmallGap_IsNotReadAsZero()
        {
            var r = new Random(8);
            for (int i = 0; i < 3000; ++i) {
                double gap = Math.Pow(10, -1 - 12 * r.NextDouble());
                Case(r, gap, out Segment2d stem, out Segment2d bar, out double exact);
                double[] d = { new DistSegment2Segment2(stem, bar).Get(), new DistSegment2Segment2(bar, stem).Get(),
                               new DistLine2Segment2(new Line2d(bar.Center, bar.Direction), stem).Get() };
                foreach (double got in d)
                    Assert.True(Math.Abs(got - exact) < 1e-15 + 1e-10 * exact, "gap " + exact + ", distance " + got);
            }
        }

        [Fact]
        public void Crossing_StaysExactlyZero()
        {
            var r = new Random(9);
            for (int i = 0; i < 3000; ++i) {
                double gap = -Math.Pow(10, -1 - 12 * r.NextDouble());
                Case(r, gap, out Segment2d stem, out Segment2d bar, out _);
                Assert.Equal(0, new DistSegment2Segment2(stem, bar).GetSquared());
                Assert.Equal(0, new DistLine2Segment2(new Line2d(bar.Center, bar.Direction), stem).GetSquared());
            }
            // nearly parallel (an angle of 1e-5)
            var flat = new Segment2d(new Vector2d(-1, 0), new Vector2d(1, 0));
            var tilted = new Segment2d(new Vector2d(-1, -1e-5 + 3e-7), new Vector2d(1, 1e-5 + 3e-7));
            Assert.Equal(0, new DistSegment2Segment2(flat, tilted).GetSquared());
        }

        [Fact]
        public void Similarity_InThePlane_GivesTheSameDistance()
        {
            var r = new Random(10);
            for (int i = 0; i < 200; ++i) {
                Case(r, Math.Pow(10, -1 - 12 * r.NextDouble()), out Segment2d stem, out Segment2d bar, out _);
                double d = new DistSegment2Segment2(stem, bar).Get(), l = new DistLine2Segment2(new Line2d(bar.Center, bar.Direction), stem).Get();
                foreach (Similarity sim in Similarity.All()) {
                    if (sim.IsExact == false) continue;     // (the others turn out of the plane)
                    double k = sim.Scale;
                    var s2 = new Segment2d(k * stem.Center, stem.Direction, k * stem.Extent);
                    var b2 = new Segment2d(k * bar.Center, bar.Direction, k * bar.Extent);
                    Assert.Equal(k * d, new DistSegment2Segment2(s2, b2).Get());
                    Assert.Equal(k * l, new DistLine2Segment2(new Line2d(b2.Center, b2.Direction), s2).Get());
                }
            }
        }
    }
}
