using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DGraphOpenContractTests
    {
        [Fact]
        public void SplitEdge_ByVertexPairReversedOrder_ENewBNShouldConnectVNewAndVB()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            g.AppendEdge(v0, v1);

            DGraph.EdgeSplitInfo split;
            MeshResult res = g.SplitEdge(v1, v0, out split);
            Assert.Equal(MeshResult.Ok, res);

            Index2i bnVerts = g.GetEdgeV(split.eNewBN);
            bool hasVB = (bnVerts.a == v0 || bnVerts.b == v0);
            bool hasVNew = (bnVerts.a == split.vNew || bnVerts.b == split.vNew);

            Assert.True(hasVB && hasVNew,
                $"Expected eNewBN ({split.eNewBN}) to connect vNew={split.vNew} and vB={v0}, but GetEdgeV(eNewBN)=({bnVerts.a}, {bnVerts.b}).");
        }
    }
}
