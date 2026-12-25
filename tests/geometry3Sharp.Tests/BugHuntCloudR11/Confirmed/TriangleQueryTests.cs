using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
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
