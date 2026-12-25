using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_11_DisconnectJunctionLeaf
    {
        // DisconnectJunction: "foreach edge [vid,b] connected to junction vertex vid, remove, add new vertex c, and then add new edge [b,c]".
        // So a star of three edges becomes three loose edges, each as long as before (shrinkFactor 1).
        [Fact]
        public void DisconnectJunction3_KeepsEdgesThatEndAtALeaf()
        {
            var g = new DGraph3();
            int c = g.AppendVertex(Vector3d.Zero);
            foreach (Vector3d d in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ })
                g.AppendEdge(c, g.AppendVertex(d));
            DGraph3Util.DisconnectJunction(g, c);
            Assert.Equal((6, 3), (g.VertexCount, g.EdgeCount));
        }

        [Fact]
        public void DisconnectJunction2_KeepsEdgesThatEndAtALeaf()
        {
            var g = new DGraph2();
            int c = g.AppendVertex(Vector2d.Zero);
            foreach (Vector2d d in new[] { Vector2d.AxisX, Vector2d.AxisY, -Vector2d.AxisX })
                g.AppendEdge(c, g.AppendVertex(d));
            DGraph2Util.DisconnectJunction(g, c);
            Assert.Equal((6, 3), (g.VertexCount, g.EdgeCount));
        }

        // DisconnectJunctions: "the pair of best-aligned edges are left connected, and all the other edges are disconnected" (not deleted).
        [Fact]
        public void DisconnectJunctions2_KeepsEdgesThatEndAtALeaf()
        {
            var g = new DGraph2();
            int c = g.AppendVertex(Vector2d.Zero);
            foreach (Vector2d d in new[] { Vector2d.AxisX, Vector2d.AxisY, -Vector2d.AxisX })
                g.AppendEdge(c, g.AppendVertex(d));
            DGraph2Util.DisconnectJunctions(g);
            Assert.Equal((5, 3), (g.VertexCount, g.EdgeCount));
        }
    }
}
