using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    // Promise: "Length" of an interval, Interval1d.Empty is the empty interval (IntersectionWith returns it for disjoint intervals).
    // The length of the empty set is 0; AxisAlignedBox2d/3d.Width/Height/Depth clamp the same sentinel with Math.Max(.., 0).
    // Input: [0,1] and [2,3], no common point. Exact: length 0, squared length 0.
    // Returned: Length = -MaxValue - MaxValue = -infinity, LengthSquared = +infinity.
    public class IntervalA_01_EmptyLength
    {
        [Fact]
        public void DisjointIntersection_HasLengthZero()
        {
            Interval1d second = new Interval1d(2.0, 3.0);
            Interval1d common = new Interval1d(0.0, 1.0).IntersectionWith(ref second);
            Assert.True(common.Length == 0 && common.LengthSquared == 0,
                "expected Length 0 and LengthSquared 0, actual " + common.Length + " and " + common.LengthSquared);
        }

        [Fact]
        public void ExtentsOfEmptyMesh_HaveLengthZero()
        {
            Interval1d extents = MeshMeasurements.ExtentsOnAxis(new DMesh3(), new Vector3d(1, 0, 0));
            Assert.True(extents.Length == 0, "expected 0, actual " + extents.Length);
        }
    }


    // Promise: interval * f is the interval of all x * f; for the empty interval that is empty (Empty * 2, Empty * -1, Empty + 1 stay empty).
    // Input: Interval1d.Empty * 0. Exact: no point, so Contains(0) is false, and Contain(5) afterwards gives [5,5].
    // Returned: (MaxValue * 0, -MaxValue * 0) = [0,-0], Contains(0) is true, Contain(5) gives [0,5].
    // Sibling Interval1i: Empty * 2 = (2 * int.MaxValue, -2 * int.MaxValue) wraps to [-2,2]; Empty + 1 wraps to [int.MinValue, int.MinValue + 2].
    public class IntervalA_02_EmptyTimesFactor
    {
        [Fact]
        public void EmptyTimesZero_StaysEmpty()
        {
            Interval1d scaled = Interval1d.Empty * 0.0;
            bool containsZero = scaled.Contains(0);
            scaled.Contain(5);
            Assert.True(containsZero == false && scaled.a == 5 && scaled.b == 5,
                "expected Contains(0) = false, then [5,5]; actual Contains(0) = " + containsZero + ", then " + scaled);
        }

        [Fact]
        public void IntegerSibling_EmptyTimesTwoAndPlusOne_StayEmpty()
        {
            int timesTwo = (Interval1i.Empty * 2).Count();
            int plusOne = (Interval1i.Empty + 1).Take(10).Count();
            Assert.True(timesTwo == 0 && plusOne == 0,
                "expected 0 and 0 integers in the interval, actual " + timesTwo + " and " + plusOne);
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


    // Promise (SculptCurveMove.Apply): "returns max edge length of moved vertices, after deformation".
    // Input: open curve (0,0,0),(1,0,0), weight 1 everywhere, brush moved by (0,5,0): both vertices move, the curve is translated.
    // Exact: the edge has squared length 1 before and after. Returned: 26 = 1 + 25, from the new vertex to the old neighbour (min and max).
    public class IntervalA_04_SculptEdgeToOldNeighbour
    {
        [Fact]
        public void TranslatedCurve_KeepsItsEdgeLength()
        {
            DCurve3 curve = new DCurve3(new List<Vector3d>() { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0) }, false);
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 10, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3d(0, 0, 0)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3d(0, 5, 0)));

            double expected = curve[0].DistanceSquared(curve[1]);
            Assert.True(Math.Abs(expected - 1) < 1e-5, "setup: the curve must be translated, edge length squared " + expected);
            Assert.True(Math.Abs(info.maxEdgeLenSqr - 1) < 1e-5 && Math.Abs(info.minEdgeLenSqr - 1) < 1e-5,
                "expected min and max 1, actual " + info.minEdgeLenSqr + " and " + info.maxEdgeLenSqr);
        }
    }


    // Promise (SculptCurveMove.Apply): "returns max edge length of moved vertices, after deformation".
    // Input: closed curve x = 0,1,2,3, only vertex 0 is in the brush and moves to (0,0,1). Its edges: to vertex 1 with 1 + 1 = 2, to vertex 3 with 9 + 1 = 10.
    // Exact: 10. Returned: 2, the closing edge is skipped (i > 0 and i < N-1, without looking at Closed).
    public class IntervalA_05_SculptClosingEdge
    {
        [Fact]
        public void ClosedCurve_MeasuresTheClosingEdge()
        {
            DCurve3 curve = new DCurve3(new List<Vector3d>() {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(3, 0, 0) }, true);
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 0.5, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3d(0, 0, 0)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3d(0, 0, 1)));
            Assert.True(Math.Abs(info.maxEdgeLenSqr - 10) < 1e-5, "expected 10, actual " + info.maxEdgeLenSqr);
        }
    }


    // Promise: the fields "bNoChange" and "maxEdgeLenSqr" (a squared length, so >= 0). When the brush did not move, SculptCurveMove.Apply returns
    // bNoChange = true, maxEdgeLenSqr = 0. Input: the brush moves by 1, but the curve is 100 away (radius 0.5): no vertex changes.
    // Exact: nothing changed: bNoChange = true (or at least max 0). Returned: bNoChange = false, maxEdgeLenSqr = -MaxValue (Interval1d.Empty.b).
    public class IntervalA_06_SculptNothingInBrush
    {
        [Fact]
        public void NoVertexInBrush_IsNoChange()
        {
            DCurve3 curve = new DCurve3(new List<Vector3d>() { new Vector3d(100, 0, 0), new Vector3d(101, 0, 0) }, false);
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 0.5 };
            op.BeginDeformation(new Frame3f(new Vector3d(0, 0, 0)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3d(0, 1, 0)));
            Assert.True(info.bNoChange || info.maxEdgeLenSqr >= 0,
                "expected bNoChange = true or maxEdgeLenSqr >= 0, actual bNoChange = " + info.bNoChange + ", maxEdgeLenSqr = " + info.maxEdgeLenSqr);
        }
    }


    // Promise: "Intersect ray with sphere and return intersection info (# hits, ray parameters)", "Test if line intersects sphere".
    // Input: sphere at the origin, r = 0.05, ray from (1e7, y, 0) along -x.
    //   y = 0: through the centre. Exact: 2 hits, t = 1e7 -/+ 0.05, chord 0.1.
    //   y = 0.08 > r: exact: a miss (distance of the line to the centre 0.08).
    // Returned: discr = 1e14 - (1e14 + y^2 - 0.0025); y^2 and 0.0025 are below half an ulp of 1e14 (0.0078), so discr = 0 in both cases:
    //   1 hit with chord 0, and a hit for the miss. One ulp of the input is 1.9e-9, the error is 0.05.
    public class IntervalA_07_RaySphereFarOrigin
    {
        [Fact]
        public void ThroughTheCentre_HasTwoHits()
        {
            Vector3d origin = new Vector3d(1e7, 0, 0), direction = new Vector3d(-1, 0, 0), center = new Vector3d(0, 0, 0);
            LinearIntersection hit = IntersectionUtil.RaySphere(ref origin, ref direction, ref center, 0.05);
            Assert.True(hit.numIntersections == 2 && Math.Abs(hit.parameter.Length - 0.1) < 1e-6,
                "expected 2 hits with chord 0.1, actual " + hit.numIntersections + " with chord " + hit.parameter.Length);
        }

        [Fact]
        public void LineBesideTheSphere_IsAMiss()
        {
            Vector3d origin = new Vector3d(1e7, 0.08, 0), direction = new Vector3d(-1, 0, 0), center = new Vector3d(0, 0, 0);
            bool line = IntersectionUtil.LineSphereTest(ref origin, ref direction, ref center, 0.05);
            bool ray = IntersectionUtil.RaySphereTest(ref origin, ref direction, ref center, 0.05);
            Assert.True(line == false && ray == false,
                "the line passes at 0.08 > r = 0.05: expected false and false, actual line " + line + ", ray " + ray);
        }
    }
}
