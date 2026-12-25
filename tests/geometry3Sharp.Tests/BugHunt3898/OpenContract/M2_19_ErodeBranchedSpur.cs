using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M2_19_ErodeBranchedSpur
    {
        // ErodeOpenSpurs: "Erode inwards from open boundary vertices of graph (ie vtx with single edge)". A ring with a Y-shaped spur:
        // after the erosion no open spur is left, only the ring.
        [Fact]
        public void ErodeOpenSpurs_BranchedSpur_LeavesTheRing()
        {
            var g = new DGraph3();
            int[] v = new[] { (0, 0), (1, 0), (0, 1), (-1, 0), (-2, 1), (-2, -1) }.Select(p => g.AppendVertex(new Vector3d(p.Item1, p.Item2, 0))).ToArray();
            g.AppendEdge(v[0], v[1]); g.AppendEdge(v[1], v[2]); g.AppendEdge(v[2], v[0]);
            g.AppendEdge(v[0], v[3]); g.AppendEdge(v[3], v[4]); g.AppendEdge(v[3], v[5]);
            DGraph3Util.ErodeOpenSpurs(g);
            Assert.Equal((0, 3), (g.VertexIndices().Count(i => g.IsBoundaryVertex(i)), g.EdgeCount));
        }
    }
}
