using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class IntrSegment2Segment2BugHuntTests
    {
        [Fact]
        public void FindAndCompute_ExactProperCrossingWithShortRoundedSegment2_Point0AndParameter0MatchActualCrossing()
        {
            // Both segments are built with the standard Segment2d(p0, p1) constructor at realistic
            // coordinates (1e8) and lengths (~4.7e-8 and ~632).
            // At 1e8, 1 ulp = 2^-26. Rounding of seg2.P0/P1 yields the exact vertical segment
            // [(1e8, 1e8), (1e8, 1e8 + 4*u)], while seg2.Direction is (1, 3).Normalized (18.43 deg tilted).
            // seg1 runs in direction (1, 3) through (1e8, 1e8 + 3*u), crossing [seg2.P0, seg2.P1]
            // cleanly at 18.43 degrees right at its midpoint (Parameter0 ~ 0).
            // find_exact() decides the crossing on [seg2.P0, seg2.P1] via exact Orient2d, then passes
            // (seg2.Center, seg2.Direction) to FractionOnSegment instead of [seg2.P0, seg2.P1]. Because
            // seg1 is parallel to seg2.Direction, dp and dq have the same sign and Point0 snaps to an
            // endpoint of seg1, ~316 units away from the actual crossing and from seg2.
            double baseCoord = 1e8;
            double u = Math.Pow(2.0, -26);

            Segment2d seg2 = new Segment2d(
                new Vector2d(baseCoord, baseCoord),
                new Vector2d(baseCoord + u, baseCoord + 3.0 * u));

            Segment2d seg1 = new Segment2d(
                new Vector2d(baseCoord - 100.0, baseCoord - 300.0 + 3.0 * u),
                new Vector2d(baseCoord + 100.0, baseCoord + 300.0 + 3.0 * u));

            // Independently confirm the actual rounded segments [P0, P1] cross cleanly at (1e8, 1e8 + 3*u).
            Vector2d a = seg1.P0, b = seg1.P1, c = seg2.P0, d = seg2.P1;
            Assert.NotEqual(a, b);
            Assert.NotEqual(c, d);
            Assert.Equal(baseCoord, c.x);
            Assert.Equal(baseCoord, d.x);
            Assert.True(c.y < baseCoord + 3.0 * u && baseCoord + 3.0 * u < d.y);

            Vector2d expectedPoint = new Vector2d(baseCoord, baseCoord + 3.0 * u);

            IntrSegment2Segment2 intrFind = new IntrSegment2Segment2(seg1, seg2);
            bool hit = intrFind.Find();
            Assert.True(hit);
            Assert.Equal(IntersectionResult.Intersects, intrFind.Result);
            Assert.Equal(IntersectionType.Point, intrFind.Type);
            Assert.Equal(1, intrFind.Quantity);
            Assert.True(intrFind.Point0.Distance(expectedPoint) < 1e-4,
                "Find() Point0 should be near the actual crossing " + expectedPoint + ", got " + intrFind.Point0 +
                " (distance " + intrFind.Point0.Distance(expectedPoint) + ")");
            Assert.True(Math.Abs(intrFind.Parameter0) < 1e-4,
                "Find() Parameter0 should be near 0, got " + intrFind.Parameter0);

            IntrSegment2Segment2 intrCompute = new IntrSegment2Segment2(seg1, seg2).Compute();
            Assert.True(intrCompute.Point0.Distance(expectedPoint) < 1e-4,
                "Compute() Point0 should be near the actual crossing " + expectedPoint + ", got " + intrCompute.Point0);
        }

        [Fact]
        public void FindAndCompute_CollinearSegmentsWithinIntervalThreshold_IntersectsEnlargedIntervals()
        {
            // IntervalThreshold is documented to enlarge the segment intervals so segments with
            // tiny endpoint gaps (e.g. from center-extent round-off) are reported as intersecting.
            // In find_tolerant(), the crossing branch uses Extent + intervalThresh, but the collinear
            // branch calls Intersector1(-segment1.Extent, segment1.Extent, t1 - segment2.Extent, t1 + segment2.Extent)
            // and completely omits intervalThresh.
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(1.0 + 5e-9, 0.0), new Vector2d(2.0, 0.0));

            IntrSegment2Segment2 intr = new IntrSegment2Segment2(seg1, seg2) {
                IntervalThreshold = MathUtil.ZeroTolerance // 1e-8 > gap 5e-9
            };

            bool hit = intr.Find();
            Assert.True(hit, "Collinear segments separated by 5e-9 should intersect when IntervalThreshold is 1e-8");
            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.True(intr.Quantity >= 1);

            IntrSegment2Segment2 intrCompute = new IntrSegment2Segment2(seg1, seg2) {
                IntervalThreshold = 1e-3
            }.Compute();
            Assert.Equal(IntersectionResult.Intersects, intrCompute.Result);
        }

        [Fact]
        public void FindAndCompute_ParallelDisjointSegmentsFarApart_DoesNotReportIntersection()
        {
            // Two strictly parallel horizontal segments separated vertically by 0.5 units
            // (far larger than IntervalThreshold = double.Epsilon or MathUtil.ZeroTolerance = 1e-8).
            // Because IntrLine2Line2.Classify normalizes diff = Center2 - Center1 before DotPerp(D1),
            // perpendicular separation 0.5 divided by center distance 1e8 is 5e-9 <= DotThreshold (1e-8),
            // so find_tolerant() falsely classifies them as collinear and intersecting (even as a simple
            // Point intersection when their X ranges touch at 1e8, or Segment when their X ranges overlap).
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e8, 0.0));
            Segment2d seg2OverlapX = new Segment2d(new Vector2d(5e7, 0.2), new Vector2d(1.5e8, 0.2));
            Segment2d seg2TouchX = new Segment2d(new Vector2d(1e8, 0.5), new Vector2d(2e8, 0.5));

            IntrSegment2Segment2 intrOverlap = new IntrSegment2Segment2(seg1, seg2OverlapX) {
                IntervalThreshold = double.Epsilon
            };
            Assert.False(intrOverlap.Find(),
                "Parallel segments 0.2 units apart must not intersect (got Type=" + intrOverlap.Type +
                ", Quantity=" + intrOverlap.Quantity + ")");

            IntrSegment2Segment2 intrTouch = new IntrSegment2Segment2(seg1, seg2TouchX) {
                IntervalThreshold = MathUtil.ZeroTolerance
            }.Compute();
            Assert.Equal(IntersectionResult.NoIntersection, intrTouch.Result);
            Assert.False(intrTouch.IsSimpleIntersection);

            // Also reachable with default IntervalThreshold = 0 when one segment has zero length (P0 == P1),
            // triggering the find_exact() fallback to find_tolerant().
            Segment2d pointSeg = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisX, 0.0);
            Segment2d farParallel = new Segment2d(new Vector2d(0.0, 0.05), new Vector2d(2e7, 0.05));
            IntrSegment2Segment2 intrZero = new IntrSegment2Segment2(pointSeg, farParallel);
            Assert.False(intrZero.Find(),
                "Point at (0,0) and horizontal segment at y=0.05 must not intersect with IntervalThreshold=0");
        }

        [Fact]
        public void FindAndCompute_ReuseWithDegenerateZeroLengthSegment_ResetsQuantityToZero()
        {
            // After a previous intersection sets Quantity = 2 (or 1), updating Segment2 via the public
            // property to a degenerate zero-length segment new Segment2d(p, p) (whose Direction is (0,0))
            // and calling Find()/Compute() sets Type = Empty and Result = InvalidQuery, but fails to
            // reset Quantity to 0, contradicting the documented invariant "q = 0: Type is Empty".
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(1.0, 0.0), new Vector2d(3.0, 0.0));

            IntrSegment2Segment2 intr = new IntrSegment2Segment2(seg1, seg2);
            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);
            Assert.Equal(IntersectionType.Segment, intr.Type);

            intr.Segment2 = new Segment2d(new Vector2d(10.0, 10.0), new Vector2d(10.0, 10.0));
            bool secondHit = intr.Find();
            Assert.False(secondHit);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);

            // Verify Compute() exhibits the same stale Quantity after a point intersection.
            IntrSegment2Segment2 intr2 = new IntrSegment2Segment2(
                new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0)),
                new Segment2d(new Vector2d(1.0, -1.0), new Vector2d(1.0, 1.0)));
            intr2.Compute();
            Assert.Equal(1, intr2.Quantity);

            intr2.Segment1 = new Segment2d(new Vector2d(10.0, 10.0), new Vector2d(10.0, 10.0));
            intr2.Compute();
            Assert.Equal(IntersectionType.Empty, intr2.Type);
            Assert.Equal(0, intr2.Quantity);
        }
    }
}
