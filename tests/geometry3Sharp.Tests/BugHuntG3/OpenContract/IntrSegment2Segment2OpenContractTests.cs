using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class IntrSegment2Segment2OpenContractTests
    {
        [Fact]
        public void FindAndCompute_ShallowAngleInteriorCrossingWithPositiveIntervalThreshold_DoesNotDropIntersection()
        {
            // seg1 runs along y = 0 from x = 0 to x = 1e8.
            // seg2 runs from (4e7, -0.02) to (6e7, +0.08): angle is 5e-9 rad (>= 1e-9 rad),
            // endpoints are 0.02 below and 0.08 above seg1, and the segments cross cleanly at (4.4e7, 0),
            // 4e6 units away from every endpoint.
            // With default IntervalThreshold = 0 (exact route), Find() reports the exact crossing at (4.4e7, 0).
            // Enlarging IntervalThreshold to double.Epsilon (as Arrangement2d, Polygon2d.FindIntersections,
            // and MeshInsertUVPolyCurve do) or MathUtil.ZeroTolerance (as SegmentSet2d.FindAllIntersections does)
            // activates the tolerance route where default DotThreshold = 1e-8 classifies the 5e-9 rad crossing
            // as parallel and distinct, silently returning NoIntersection.
            Segment2d seg1 = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1e8, 0.0));
            Segment2d seg2 = new Segment2d(new Vector2d(4e7, -0.02), new Vector2d(6e7, 0.08));

            IntrSegment2Segment2 exact = new IntrSegment2Segment2(seg1, seg2);
            Assert.True(exact.Find());
            Assert.Equal(IntersectionType.Point, exact.Type);
            Assert.True(exact.Point0.Distance(new Vector2d(4.4e7, 0.0)) < 1e-6);

            IntrSegment2Segment2 enlarged = new IntrSegment2Segment2(seg1, seg2) {
                IntervalThreshold = double.Epsilon
            };
            bool hit = enlarged.Find();

            IntrSegment2Segment2 enlargedTol = new IntrSegment2Segment2(seg1, seg2) {
                IntervalThreshold = MathUtil.ZeroTolerance
            }.Compute();

            // Same cause via Polygon2d.FindIntersections (uses Segment2d.Intersects prefilter with
            // dotThresh=double.Epsilon, then IntrSegment2Segment2 with IntervalThreshold=double.Epsilon
            // and default DotThreshold=1e-8):
            Polygon2d polyA = new Polygon2d(new[]
            {
                new Vector2d(-1, -2),
                new Vector2d(1, -2),
                new Vector2d(1, 0),
                new Vector2d(-1, 0)
            });
            Polygon2d polyB = new Polygon2d(new[]
            {
                new Vector2d(-0.5, -1e-9),
                new Vector2d(0.5, 3e-9),
                new Vector2d(0.5, 1.0),
                new Vector2d(-0.5, 1.0)
            });
            Assert.True(polyA.Intersects(polyB));
            List<Vector2d> polyPts = polyA.FindIntersections(polyB);
            bool polyFoundShallow = polyPts.Any(p => p.Distance(new Vector2d(-0.25, 0.0)) < 1e-6);

            Assert.True(
                hit && enlarged.Type == IntersectionType.Point &&
                enlargedTol.Result == IntersectionResult.Intersects &&
                enlargedTol.Type == IntersectionType.Point &&
                polyFoundShallow,
                $"Enlarging IntervalThreshold dropped clean shallow-angle crossings: " +
                $"epsFind={hit} ({enlarged.Result}/{enlarged.Type}), tolCompute={enlargedTol.Result}/{enlargedTol.Type}, " +
                $"polygonFindIntersectionsFoundShallow={polyFoundShallow} (returned {polyPts.Count} pt(s)).");
        }

        [Fact]
        public void FindAndCompute_DegenerateZeroLengthEndpointSegmentOnOtherSegment_ReturnsPointIntersection()
        {
            // A zero-length segment constructed via Segment2d(p, p) represents the single point {p},
            // identical geometrically to Segment2d(p, Vector2d.AxisX, 0). Segment2d.Intersects explicitly
            // handles zero-length segments (returning true here), and IntrSegment2Segment2 handles
            // Segment2d(p, AxisX, 0) (returning Point at p). However, because Segment2d(p, p) leaves
            // Direction == (0, 0), IntrSegment2Segment2.Find() rejects it as InvalidQuery and returns false,
            // which callers checking only Find() (e.g. Polygon2d.FindIntersections) treat as no intersection.
            Vector2d p = new Vector2d(1.0, 0.0);
            Segment2d segPointFromEndpoints = new Segment2d(p, p);
            Segment2d segPointWithDir = new Segment2d(p, Vector2d.AxisX, 0.0);
            Segment2d segTarget = new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0));

            Assert.True(segPointFromEndpoints.Intersects(segTarget));
            Assert.True(new IntrSegment2Segment2(segPointWithDir, segTarget).Find());

            IntrSegment2Segment2 intr = new IntrSegment2Segment2(segPointFromEndpoints, segTarget);
            bool hit = intr.Find();

            IntrSegment2Segment2 intrTol = new IntrSegment2Segment2(segPointFromEndpoints, segTarget) {
                IntervalThreshold = double.Epsilon
            }.Compute();

            // Same cause via Polygon2d.FindIntersections on a 1-vertex contact polygon:
            Polygon2d square = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(2, 0),
                new Vector2d(2, 2),
                new Vector2d(0, 2)
            });
            Polygon2d pointPoly = new Polygon2d(new[] { p });
            Assert.True(square.Intersects(pointPoly));
            List<Vector2d> polyPts = square.FindIntersections(pointPoly);

            Assert.True(
                hit && intr.Type == IntersectionType.Point && intr.Point0 == p &&
                intrTol.Result == IntersectionResult.Intersects && intrTol.Type == IntersectionType.Point && intrTol.Point0 == p &&
                polyPts.Count > 0,
                $"Zero-length segment at (1,0) on [(0,0),(2,0)] failed: exactFind={hit} ({intr.Result}/{intr.Type}), " +
                $"tolCompute={intrTol.Result}/{intrTol.Type}, polygonFindIntersectionsCount={polyPts.Count}.");
        }
    }
}
