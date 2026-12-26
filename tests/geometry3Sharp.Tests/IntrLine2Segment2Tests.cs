using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Parallel line and segment with an IntervalThreshold, and reuse (issue 3916, wave 2 package 5: C40, C32) </summary>
    public class IntrLine2Segment2Tests
    {
        [Theory]
        [InlineData(0.0)]
        [InlineData(-5.7e6)]
        public void SegmentFiveCentimetresBeside_IsNotOnTheLine(double originX)
        {
            var seg = new Segment2d(new Vector2d(100, 0.05), new Vector2d(102, 0.05));
            var q = new IntrLine2Segment2(new Line2d(new Vector2d(originX, 0), Vector2d.AxisX), seg) { IntervalThreshold = 1e-6 };
            Assert.False(q.Find());
            Assert.Equal(IntersectionType.Empty, q.Type);
            Assert.Equal(0, q.Quantity);
        }

        [Fact]
        public void SegmentAtTheOrigin_SeenFromFar_NoLongerDependsOnTheLineOrigin()
        {
            var seg = new Segment2d(new Vector2d(0, 0.05), new Vector2d(2, 0.05));
            var q = new IntrLine2Segment2(new Line2d(new Vector2d(-5.7e6, 0), Vector2d.AxisX), seg) { IntervalThreshold = 1e-6 };
            Assert.False(q.Find());
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(-5.7e6)]
        public void SegmentOnTheLine_OrWithinTheThreshold_IsOnIt(double originX)
        {
            var line = new Line2d(new Vector2d(originX, 0), Vector2d.AxisX);
            var on = new IntrLine2Segment2(line, new Segment2d(new Vector2d(100, 0), new Vector2d(102, 0))) { IntervalThreshold = double.Epsilon };
            Assert.True(on.Find());
            Assert.Equal(IntersectionType.Segment, on.Type);
            var near = new IntrLine2Segment2(line, new Segment2d(new Vector2d(100, 0.001), new Vector2d(102, 0.001))) { IntervalThreshold = 0.01 };
            // (the direction test is relative to the distance to the segment center: far from the origin a gap of a millimetre passes it)
            Assert.Equal(originX != 0, near.Find());
        }

        /// <summary> a sloped line through UTM coordinates, and a thousand times farther out: the gap of a segment on it is rounding only </summary>
        [Theory]
        [InlineData(1.0)]
        [InlineData(1000.0)]
        public void SegmentOnASlopedLineAtUtm_IsOnIt(double scale)
        {
            var origin = scale * new Vector2d(632117.25, 5712043.5);
            var dir = new Vector2d(3, 7).Normalized;
            for (int i = 1; i < 500; i++) {
                // (long enough that the rounding of the ends leaves the direction within DotThreshold)
                var seg = new Segment2d(origin + (scale * 10 * i) * dir, origin + (scale * (10 * i + 3)) * dir);
                var q = new IntrLine2Segment2(new Line2d(origin, dir), seg) { IntervalThreshold = double.Epsilon };
                Assert.True(q.Find() && q.Type == IntersectionType.Segment, $"segment {i}: {q.Type}");
            }
        }

        /// <summary> answers that were right stay: a gap below the default threshold, and a long segment that crosses the line at a tiny angle </summary>
        [Fact]
        public void TinyGap_AndCrossingAtATinyAngle_AreStillOnTheLine()
        {
            var tiny = new IntrLine2Segment2(new Line2d(Vector2d.Zero, Vector2d.AxisX),
                new Segment2d(new Vector2d(1, 5e-9), new Vector2d(1e3, 5e-9))) { IntervalThreshold = double.Epsilon };
            Assert.True(tiny.Find());

            var crossing = new IntrLine2Segment2(new Line2d(new Vector2d(-1e7, 0), Vector2d.AxisX),
                new Segment2d(new Vector2d(0, 2e-3), new Vector2d(1, 5e-9).Normalized, 1e6)) { IntervalThreshold = 1e-6 };
            Assert.True(crossing.Find());
            Assert.Equal(IntersectionType.Segment, crossing.Type);
        }

        [Fact]
        public void InvalidQueryAfterAHit_LeavesNoQuantity()
        {
            var line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            var q = new IntrLine2Segment2(line, new Segment2d(new Vector2d(2, -1), new Vector2d(2, 1)));
            Assert.True(q.Find());
            q.Line = new Line2d(new Vector2d(double.NaN, 0), Vector2d.AxisX);
            Assert.False(q.Find());
            Assert.Equal(0, q.Quantity);
        }
    }
}
