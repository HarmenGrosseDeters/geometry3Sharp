using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.OpenContract
{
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
}
