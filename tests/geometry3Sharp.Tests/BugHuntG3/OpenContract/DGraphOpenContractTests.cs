using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DGraphOpenContractTests
    {
        private sealed class InspectableDGraph : DGraph
        {
            public int AppendVertex() => append_vertex_internal();

            protected override int append_new_split_vertex(int a, int b) => AppendVertex();

            public void SetRawVertexRefCount(int vid, short raw)
            {
                vertices_refcount.set_Unsafe(vid, raw);
            }
        }

        [Fact]
        public void FindEdge_DeletedLowerVertexID_ShouldReturnInvalidID()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int v2 = g.AppendVertex();
            int e01 = g.AppendEdge(v0, v1);
            g.AppendEdge(v1, v2);
            Assert.Equal(MeshResult.Ok, g.RemoveEdge(e01, bRemoveIsolatedVertices: true));
            Assert.False(g.IsVertex(v0));
            Assert.True(g.IsVertex(v2));

            int found = g.FindEdge(v0, v2);
            Assert.Equal(DGraph.InvalidID, found);
        }

        [Fact]
        public void FindEdge_NegativeOrOutOfRangeVertexID_ShouldReturnInvalidID()
        {
            var g = new DGraphN();

            Assert.Equal(DGraph.InvalidID, g.FindEdge(0, 1));
            Assert.Equal(DGraph.InvalidID, g.FindEdge(-1, 0));
            Assert.Equal(DGraph.InvalidID, g.FindEdge(5000, 5001));
        }

        [Fact]
        public void SplitEdge_ByVertexPairReversedOrder_ENewBNShouldConnectVNewAndVB()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            g.AppendEdge(v0, v1);

            // Call SplitEdge(vA: v1, vB: v0): EdgeSplitInfo.eNewBN comment says "new edge [vNew,vB] (original was AB)"
            DGraph.EdgeSplitInfo split;
            MeshResult res = g.SplitEdge(v1, v0, out split);
            Assert.Equal(MeshResult.Ok, res);

            Index2i bnVerts = g.GetEdgeV(split.eNewBN);
            bool hasVB = (bnVerts.a == v0 || bnVerts.b == v0);
            bool hasVNew = (bnVerts.a == split.vNew || bnVerts.b == split.vNew);

            Assert.True(hasVB && hasVNew,
                $"Expected eNewBN ({split.eNewBN}) to connect vNew={split.vNew} and vB={v0}, but GetEdgeV(eNewBN)=({bnVerts.a}, {bnVerts.b}).");
        }

        [Fact]
        public void CheckValidity_CorruptedNegativeRefCount_ShouldReturnFalse()
        {
            var g = new InspectableDGraph();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int e0 = g.AppendEdge(v0, v1);
            Assert.Equal(MeshResult.Ok, g.RemoveEdge(e0, bRemoveIsolatedVertices: true));

            // Simulate corrupted refcount (< -1, as produced by decrementing an already-deleted vertex)
            g.SetRawVertexRefCount(v0, -4);

            bool valid = g.CheckValidity(DGraph.FailMode.ReturnOnly);
            Assert.False(valid,
                "CheckValidity(ReturnOnly) returned true despite corrupted raw vertex refcount -4 (only -1 is RefCountVector.invalid).");
        }
    }
}
