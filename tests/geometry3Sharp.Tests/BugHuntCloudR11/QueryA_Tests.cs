using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    // Promise (QueryTuple2d.cs): "+1, outside circumcircle of triangle / -1, inside circumcircle of triangle", and for Sort:
    // "positively ordered (an even number of transpositions occurs during sorting) ... return 'true' for a positive ordering".
    // Input: the counterclockwise triangle (0,0), (4,0), (0,4); its circle has the center (2,2) and the squared radius 8.
    // (1,1) has the squared distance 2 (inside, -1), (9,9) has 98 (outside, +1). The index orders (0,1,2), (1,2,0) and
    // (2,0,1) name the same counterclockwise triangle. The code is expected to return +1 and -1 for (2,0,1).
    public class QueryA_01_TupleCircumcircleCyclicOrder
    {
        [Theory]
        [InlineData(0, 1, 2)]
        [InlineData(1, 2, 0)]
        [InlineData(2, 0, 1)]
        public void SameTriangleSameAnswer(int a, int b, int c)
        {
            var query = new QueryTuple2d(new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(0, 4));
            int inside = query.ToCircumcircle(new Vector2d(1, 1), a, b, c);
            int outside = query.ToCircumcircle(new Vector2d(9, 9), a, b, c);
            Assert.True(inside == -1 && outside == 1,
                "order " + a + "," + b + "," + c + ": expected -1 for (1,1) and +1 for (9,9), got " + inside + " and " + outside);
        }

        // (2,0,1) sorts to (0,1,2) with two transpositions: even, so true. The code is expected to return false.
        [Fact]
        public void SortParity()
        {
            int v0 = 2, v1 = 0, v2 = 1;
            bool positive = QueryTuple2d.Sort(ref v0, ref v1, ref v2);
            Assert.True(v0 == 0 && v1 == 1 && v2 == 2 && positive,
                "expected 0,1,2 and true, got " + v0 + "," + v1 + "," + v2 + " and " + positive);
        }
    }


    // Promise (Query2.cs): "+1, outside circumcircle of triangle / -1, inside circumcircle of triangle"; Query2Integer.cs:
    // "2D queries for integer coordinates". Input: the counterclockwise triangle (0,0), (S,0), (0,S); center (S/2,S/2),
    // squared radius S^2/2.
    // S = 100000, (10000,10000): squared distance 2 * 40000^2 = 3.2e9 < 5e9, inside, -1. The determinant is 1.8e19 > 2^63 and
    //   wraps to -446744073709551616: the code is expected to return +1.
    // S = 100000, (200000,200000): 2 * 150000^2 = 4.5e10 > 5e9, outside, +1. The determinant -4e20 wraps to a positive value: -1.
    // S = 2^20 (the grid ConvexHull2 uses with this class), (2^18,2^18): 2 * 2^36 = 2^37 < 2^39, inside, -1. The determinant is
    //   a multiple of 2^64 and wraps to 0: the code is expected to return 0.
    public class QueryA_02_Int64CircumcircleOverflow
    {
        [Theory]
        [InlineData(100000, 10000, -1)]
        [InlineData(100000, 200000, 1)]
        [InlineData(1048576, 262144, -1)]
        public void IntegerPoints(int size, int t, int expected)
        {
            var vertices = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(size, 0), new Vector2d(0, size) };
            var test = new Vector2d(t, t);
            int actual = new Query2Int64(vertices).ToCircumcircle(ref test, 0, 1, 2);
            Assert.True(actual == expected, "size " + size + ", point (" + t + "," + t + "): expected " + expected + ", got " + actual);
        }
    }


    // Promise (Query2.cs, QueryTuple2d.cs): "+1, outside triangle / -1, inside triangle / 0, on triangle".
    // Input: the collapsed triangle (0,0), (1,0), (2,0), which is the segment from x = 0 to x = 2, and the point (5,0), 3 away from it:
    // outside, +1. All three ToLine calls give 0, so the code is expected to return 0 (on the triangle).
    public class QueryA_03_ToTriangleCollapsed
    {
        [Fact]
        public void Query2dPointBeyondTheSegment()
        {
            var vertices = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0) };
            var test = new Vector2d(5, 0);
            int actual = new Query2d(vertices).ToTriangle(ref test, 0, 1, 2);
            Assert.True(actual == 1, "expected +1 (outside), got " + actual);
        }

        [Fact]
        public void QueryTuple2dPointBeyondTheSegment()
        {
            var query = new QueryTuple2d(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0));
            int actual = query.ToTriangle(new Vector2d(5, 0), 0, 1, 2);
            Assert.True(actual == 1, "expected +1 (outside), got " + actual);
        }
    }
}
