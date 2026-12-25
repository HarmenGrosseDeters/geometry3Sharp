using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M2_20_SplitEdgeOrder
    {
        // EdgeSplitInfo.eNewBN: "new edge [vNew,vB] (original was AB)"; the caller of SplitEdge(vA, vB) names vA and vB.
        [Fact]
        public void SplitEdge_ByVertices_NewEdgeIsAtVB()
        {
            var g = new DGraphN();
            int lo = g.AppendVertex(), hi = g.AppendVertex();
            g.AppendEdge(lo, hi);
            g.SplitEdge(hi, lo, out DGraph.EdgeSplitInfo info);      // vA = hi, vB = lo
            Assert.Equal(new Index2i(lo, info.vNew), g.GetEdgeV(info.eNewBN));
        }
    }
}
