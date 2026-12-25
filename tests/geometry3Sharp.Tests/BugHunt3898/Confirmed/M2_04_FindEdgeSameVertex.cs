using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_04_FindEdgeSameVertex
    {
        // A DGraph has no edge from a vertex to itself (AppendEdge: "InvalidID if ... v0 == v1"), so there is none to find.
        [Fact]
        public void FindEdge_OfAVertexWithItself_IsInvalid()
        {
            var g = new DGraphN();
            int a = g.AppendVertex(), b = g.AppendVertex();
            g.AppendEdge(a, b);
            Assert.Equal(DGraph.InvalidID, g.FindEdge(a, a));
        }
    }
}
