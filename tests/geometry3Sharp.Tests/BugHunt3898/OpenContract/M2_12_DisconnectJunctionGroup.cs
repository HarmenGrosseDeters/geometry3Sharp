using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M2_12_DisconnectJunctionGroup
    {
        // The new edge [b,c] stands for the old edge [vid,b] ("remove, add new vertex c, and then add new edge [b,c]"), which had a group.
        [Fact]
        public void DisconnectJunction_KeepsTheEdgeGroups()
        {
            var g = new DGraph3();
            int c = g.AppendVertex(Vector3d.Zero);
            int k = 0;
            foreach (Vector3d d in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) {
                int near = g.AppendVertex(d), far = g.AppendVertex(2 * d);
                g.AppendEdge(c, near, k); g.AppendEdge(near, far, k);
                k++;
            }
            DGraph3Util.DisconnectJunction(g, c);
            Assert.Equal(new[] { 0, 0, 1, 1, 2, 2 }, g.EdgeIndices().Select(e => g.GetEdgeGroup(e)).OrderBy(x => x).ToArray());
        }
    }
}
