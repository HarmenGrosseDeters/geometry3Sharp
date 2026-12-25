using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_05_CollapseSameVertex
    {
        // There is no edge a-a, so the operators that take two vertices report Failed_NotAnEdge and leave the graph as it was.
        [Fact]
        public void CollapseEdge_OfAVertexWithItself_FailsAndKeepsTheGraph()
        {
            var g = new DGraphN();
            int a = g.AppendVertex(), b = g.AppendVertex(), c = g.AppendVertex();
            g.AppendEdge(a, b); g.AppendEdge(b, c);
            MeshResult r = g.CollapseEdge(b, b, out DGraph.EdgeCollapseInfo _);
            Assert.Equal((MeshResult.Failed_NotAnEdge, 3, 2), (r, g.VertexCount, g.EdgeCount));
        }

        [Fact]
        public void SplitEdge_OfAVertexWithItself_FailsAndKeepsTheGraph()
        {
            var g = new DGraphN();
            int a = g.AppendVertex(), b = g.AppendVertex();
            g.AppendEdge(a, b);
            MeshResult r = g.SplitEdge(b, b, out DGraph.EdgeSplitInfo _);
            Assert.Equal((MeshResult.Failed_NotAnEdge, 2, 1), (r, g.VertexCount, g.EdgeCount));
        }
    }
}
