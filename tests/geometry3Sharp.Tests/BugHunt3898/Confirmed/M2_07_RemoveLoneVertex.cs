using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_07_RemoveLoneVertex
    {
        // RemoveVertex that returns Ok has removed the vertex, also one without edges.
        [Fact]
        public void RemoveVertex_WithoutEdges_RemovesTheVertex()
        {
            var g = new DGraphN();
            int a = g.AppendVertex();
            Assert.Equal(MeshResult.Ok, g.RemoveVertex(a, true));
            Assert.False(g.IsVertex(a), "RemoveVertex returned Ok, but the vertex is still there");
        }
    }
}
