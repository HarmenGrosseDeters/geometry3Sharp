using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_13_SortedVtxEdgesClockwise
    {
        // SortedVtxEdges: "return edges around vID sorted by angle, in clockwise order". Clockwise (y up) is east, south, west, north;
        // the first edge may be any of them.
        [Fact]
        public void SortedVtxEdges_IsClockwise()
        {
            var g = new DGraph2();
            int c = g.AppendVertex(Vector2d.Zero);
            int east = g.AppendEdge(c, g.AppendVertex(new Vector2d(1, 0)));
            int north = g.AppendEdge(c, g.AppendVertex(new Vector2d(0, 1)));
            int west = g.AppendEdge(c, g.AppendVertex(new Vector2d(-1, 0)));
            int south = g.AppendEdge(c, g.AppendVertex(new Vector2d(0, -1)));
            int[] s = g.SortedVtxEdges(c);
            int k = Array.IndexOf(s, east);
            Assert.Equal(new[] { east, south, west, north }, Enumerable.Range(0, 4).Select(i => s[(k + i) % 4]).ToArray());
        }
    }
}
