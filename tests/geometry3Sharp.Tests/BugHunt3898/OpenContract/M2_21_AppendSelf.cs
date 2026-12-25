using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M2_21_AppendSelf
    {
        // Appending a graph to itself doubles it: each vertex and edge twice, also when some vertex ids are free.
        [Fact]
        public void AppendGraph_ToItself_WithFreeIds_Doubles()
        {
            var g = new DGraph2();
            int[] v = Enumerable.Range(0, 5).Select(i => g.AppendVertex(new Vector2d(i, 0))).ToArray();
            g.AppendEdge(v[0], v[1]); g.AppendEdge(v[2], v[3]); g.AppendEdge(v[3], v[4]);
            g.RemoveVertex(v[4], true);
            g.AppendGraph(g);
            Assert.Equal((8, 4), (g.VertexCount, g.EdgeCount));
        }
    }
}
