using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_06_RemoveVertexKeepIsolated
    {
        // RemoveVertex(vid, bRemoveIsolatedVertices) that returns Ok has removed vid; the flag says what happens to the
        // other vertices that lose their last edge (DMesh3.RemoveVertex, which this class mirrors, removes the vertex).
        [Fact]
        public void RemoveVertex_KeepingIsolatedNeighbours_RemovesTheVertex()
        {
            var g = new DGraphN();
            int a = g.AppendVertex(), b = g.AppendVertex();
            g.AppendEdge(a, b);
            Assert.Equal(MeshResult.Ok, g.RemoveVertex(a, false));
            Assert.True(g.IsVertex(b));
            Assert.False(g.IsVertex(a), "RemoveVertex returned Ok, but the vertex is still there");
        }
    }
}
