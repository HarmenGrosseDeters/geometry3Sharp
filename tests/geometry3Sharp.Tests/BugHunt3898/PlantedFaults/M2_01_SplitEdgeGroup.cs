using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_01_SplitEdgeGroup
    {
        // Both halves of a split edge are parts of that edge, so both keep its group
        // (DGraph: "Each edge can have an integer GroupID"; Arrangement2d.Insert(a, b, gid): the inserted segment "becomes multiple graph edges").
        [Fact]
        public void SplitEdge_BothHalvesKeepTheEdgeGroup()
        {
            var g = new DGraph2();
            int a = g.AppendVertex(new Vector2d(0, 0)), b = g.AppendVertex(new Vector2d(2, 0));
            int e = g.AppendEdge(a, b, 7);
            Assert.Equal(MeshResult.Ok, g.SplitEdge(e, out DGraph.EdgeSplitInfo info));
            Assert.Equal(new[] { 7, 7 }, new[] { g.GetEdgeGroup(e), g.GetEdgeGroup(info.eNewBN) });
        }

        [Fact]
        public void Arrangement2d_CrossedSegmentKeepsItsGroupOnBothSides()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 2, 2));
            arr.Insert(new Vector2d(-1, 0), new Vector2d(1, 0), 5);
            arr.Insert(new Vector2d(0, -1), new Vector2d(0, 1), 6);
            var groups = arr.Graph.EdgeIndices().Select(e => arr.Graph.GetEdgeGroup(e)).OrderBy(x => x).ToArray();
            Assert.Equal(new[] { 5, 5, 6, 6 }, groups);
        }
    }
}
