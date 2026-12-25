using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    public class QueryB_01_TupleSortParity
    {
        // Promise (QueryTuple2d.cs, above Sort): "The output indices are either positively ordered (an even number of transpositions occurs
        // during sorting) or negatively ordered (an odd number ...). The functions return 'true' for a positive ordering".
        // Input (2,0,1). Swap the first two: (0,2,1), swap the last two: (0,1,2). Two transpositions, even: true.
        // The code returns false (the sibling QueryBase.Sort returns true).
        [Fact]
        public void SortOfCyclicShiftIsPositive()
        {
            int[][] orders = {
                new[] { 0, 1, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 },    // even
                new[] { 0, 2, 1 }, new[] { 2, 1, 0 }, new[] { 1, 0, 2 }     // odd
            };
            for (int k = 0; k < orders.Length; ++k) {
                int a = orders[k][0], b = orders[k][1], c = orders[k][2];
                bool positive = QueryTuple2d.Sort(ref a, ref b, ref c);
                bool expected = k < 3;
                string name = "(" + orders[k][0] + "," + orders[k][1] + "," + orders[k][2] + ")";
                Assert.True(a == 0 && b == 1 && c == 2, name + " sorted to (" + a + "," + b + "," + c + "), expected (0,1,2)");
                Assert.True(positive == expected, "Sort" + name + ": expected " + expected + ", actual " + positive);
            }
        }

        // Promise (QueryTuple2d.cs, above ToCircumcircle): "+1, outside circumcircle of triangle; -1, inside circumcircle of triangle".
        // Counter-clockwise triangle (0,0),(1,0),(0,1): circumcentre (0.5,0.5), squared radius 0.5.
        // (0.25,0.25): squared distance 0.125 < 0.5, inside, -1. (10,10): 180.5 > 0.5, outside, +1.
        // The three cyclic shifts name the same counter-clockwise triangle. The code gives +1 and -1 for the shift (2,0,1).
        [Fact]
        public void CircumcircleSameForCyclicShifts()
        {
            var query = new QueryTuple2d(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1));
            for (int k = 0; k < 3; ++k) {
                int a = k, b = (k + 1) % 3, c = (k + 2) % 3;
                int inside = query.ToCircumcircle(new Vector2d(0.25, 0.25), a, b, c);
                int outside = query.ToCircumcircle(new Vector2d(10, 10), a, b, c);
                Assert.True(inside == -1 && outside == +1, "triangle (" + a + "," + b + "," + c + "): (0.25,0.25) expected -1, actual " + inside
                    + "; (10,10) expected +1, actual " + outside);
            }
        }
    }


    public class QueryB_02_ToTriangleCollapsed
    {
        // Promise (Query2.cs and QueryTuple2d.cs, above ToTriangle): "+1, outside triangle; -1, inside triangle; 0, on triangle".
        // The triangle (0,0),(1,0),(2,0) is the segment from x = 0 to x = 2. The point (5,0) is 3 away from it: outside, +1.
        // The code returns 0, because the point is on the lines of all three edges.
        [Fact]
        public void PointBeyondFlatTriangleIsOutside()
        {
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(1, 0), c = new Vector2d(2, 0);
            Vector2d test = new Vector2d(5, 0);
            int list = new Query2d(new List<Vector2d>() { a, b, c }).ToTriangle(ref test, 0, 1, 2);
            int tuple = new QueryTuple2d(a, b, c).ToTriangle(test, 0, 1, 2);
            Assert.True(list == +1 && tuple == +1, "expected +1 (outside), actual Query2d " + list + ", QueryTuple2d " + tuple);
        }

        // Three equal corners (1,1): the point (5,7) is sqrt(16+36) = 7.2 away, outside, +1. The code returns 0.
        [Fact]
        public void PointFarFromPointTriangleIsOutside()
        {
            Vector2d a = new Vector2d(1, 1);
            Vector2d test = new Vector2d(5, 7);
            int list = new Query2d(new List<Vector2d>() { a, a, a }).ToTriangle(ref test, 0, 1, 2);
            int tuple = new QueryTuple2d(a, a, a).ToTriangle(test, 0, 1, 2);
            Assert.True(list == +1 && tuple == +1, "expected +1 (outside), actual Query2d " + list + ", QueryTuple2d " + tuple);
        }
    }


    // OpenContract: no comment says that the triangle must be counter-clockwise.
    public class QueryB_03_ClockwiseTriangle
    {
        // Promise: "+1, outside triangle; -1, inside triangle" and "-1, inside circumcircle of triangle".
        // Clockwise triangle (0,0),(0,1),(1,0), point (0.25,0.25): x > 0, y > 0, x + y = 0.5 < 1, so inside: -1.
        // Circumcentre (0.5,0.5), squared radius 0.5, squared distance 0.125: inside, -1. The code returns +1 for both.
        [Fact]
        public void InteriorPointIsInside()
        {
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(0, 1), c = new Vector2d(1, 0);
            Vector2d test = new Vector2d(0.25, 0.25);
            var list = new Query2d(new List<Vector2d>() { a, b, c });
            var tuple = new QueryTuple2d(a, b, c);
            int listTri = list.ToTriangle(ref test, 0, 1, 2), tupleTri = tuple.ToTriangle(test, 0, 1, 2);
            int listCircle = list.ToCircumcircle(ref test, 0, 1, 2), tupleCircle = tuple.ToCircumcircle(test, 0, 1, 2);
            Assert.True(listTri == -1 && tupleTri == -1 && listCircle == -1 && tupleCircle == -1,
                "expected -1 (inside) four times, actual ToTriangle " + listTri + " / " + tupleTri + ", ToCircumcircle " + listCircle + " / " + tupleCircle);
        }
    }


    // OpenContract: the limit "uniform scale" stands only in a debug assert (run in Release; a Debug build stops in Util.gDevAssert).
    public class QueryB_04_SegmentNonUniformScale
    {
        // Promise (TransformSequence2.cs): TransformScalar: "Apply transforms to scalar dimension, eg a length or radius";
        // Segment2d.IsTransformable is true.
        // The segment (0,0)-(0,2) under Scale(3,1): (0*3,0*1) = (0,0) and (0*3,2*1) = (0,2), so it stays.
        // The code scales the half length 1 with Scale.x = 3 and gives (0,-2)-(0,4).
        [Fact]
        public void SegmentEndpointsFollowTheTransform()
        {
            var xform = new TransformSequence2().Scale(new Vector2d(3, 1));
            var segment = new Segment2d(new Vector2d(0, 0), new Vector2d(0, 2));
            segment.Transform(xform);
            Vector2d p0 = segment.P0, p1 = segment.P1;
            double error = Math.Max(p0.Distance(new Vector2d(0, 0)), p1.Distance(new Vector2d(0, 2)));
            Assert.True(error < 1e-9, "expected (0,0)-(0,2), actual (" + p0.x + "," + p0.y + ")-(" + p1.x + "," + p1.y + ")");
        }
    }
}
