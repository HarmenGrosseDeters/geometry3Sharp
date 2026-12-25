using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    public class Everyday_03_CollinearNeighbours
    {
        // Segments 0.1-0.2 and 0.2-0.4 on one line in a tilted direction, given by centre, direction, extent; threshold 1e-6 far above rounding.
        [Fact] public void SharedEndPointIsAnIntersection()
        {
            int missed = 0, total = 0;
            for (int i = 1; i <= 20; ++i) for (int j = i + 1; j <= 21; ++j) for (int k = j + 1; k <= 22; ++k) {
                var s1 = new Segment2d(new Vector2d(0.1 * i, 0), new Vector2d(0.1 * j, 0));
                var s2 = new Segment2d(new Vector2d(0.1 * j, 0), new Vector2d(0.1 * k, 0));
                total++;
                if (!s1.Intersects(ref s2, intervalThresh: 1e-6)) missed++;
            }
            Assert.True(missed == 0, "neighbours that share an end point: " + missed + " of " + total + " are reported as not intersecting");
        }
    }

    // Promise (IntrSegment2Segment2): "you may specify a small positive threshold that slightly enlarges the intervals for the segments",
    // "use an IntervalThreshold above 0 for that, which selects the old tolerance route (the segments are enlarged by the threshold ...)".
    // Input: [0,1] and [1.0005,2] on the x axis, gap 0.0005, threshold 0.001. Exact: enlarged [-0.001,1.001] and [0.9995,2.001] overlap: true.
    // Returned: false; the collinear case compares [-0.5,0.5] with tmin = 0.5005 without the threshold.
    // The crossing case with the same gap (second segment vertical at x = 1.0005) gives true: |s| = 0.5005 <= 0.501.
    public class IntervalA_03_CollinearThreshold
    {
        static readonly Segment2d First = new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0));
        static readonly Segment2d Collinear = new Segment2d(new Vector2d(1.0005, 0), new Vector2d(2, 0));
        static readonly Segment2d Crossing = new Segment2d(new Vector2d(1.0005, -1), new Vector2d(1.0005, 1));

        [Fact]
        public void Segment2dIntersects_UsesThresholdForCollinear()
        {
            bool crossing = First.Intersects(Crossing, 1e-8, 1e-3);
            bool collinear = First.Intersects(Collinear, 1e-8, 1e-3);
            Assert.True(crossing && collinear,
                "gap 0.0005, threshold 0.001: expected true and true, actual crossing " + crossing + ", collinear " + collinear);
        }

        [Fact]
        public void IntrSegment2Segment2_UsesThresholdForCollinear()
        {
            bool crossing = new IntrSegment2Segment2(First, Crossing) { IntervalThreshold = 1e-3 }.Find();
            bool collinear = new IntrSegment2Segment2(First, Collinear) { IntervalThreshold = 1e-3 }.Find();
            Assert.True(crossing && collinear,
                "gap 0.0005, threshold 0.001: expected true and true, actual crossing " + crossing + ", collinear " + collinear);
        }
    }
}
