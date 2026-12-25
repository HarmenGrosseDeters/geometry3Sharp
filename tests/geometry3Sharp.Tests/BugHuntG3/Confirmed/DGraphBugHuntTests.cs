using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class DGraphBugHuntTests
    {
        private sealed class InspectableDGraph : DGraph
        {
            public int AppendVertex() => append_vertex_internal();

            protected override int append_new_split_vertex(int a, int b) => AppendVertex();

            public void RemoveEdgeFromVertexListsOnly(int eid)
            {
                Index2i ev = GetEdgeV(eid);
                vertex_edges[ev.a].Remove(eid);
                vertex_edges[ev.b].Remove(eid);
                vertices_refcount.decrement(ev.a);
                vertices_refcount.decrement(ev.b);
            }

            public void InjectInvalidEdgeIntoVertexList(int vid, int fakeEid)
            {
                vertex_edges[vid].Add(fakeEid);
                vertices_refcount.increment(vid);
            }

            public void DuplicateEdgeInVertexList(int vid, int eid)
            {
                vertex_edges[vid].Add(eid);
                vertices_refcount.increment(vid);
            }
        }

        [Fact]
        public void FindEdge_SplitEdge_CollapseEdge_SameVertex_ShouldRejectSelfEdge()
        {
            // One root cause: FindEdge(v, v) returns an unrelated incident edge instead of InvalidID,
            // causing SplitEdge(v, v) to split an unrelated edge and CollapseEdge(v, v) to delete v
            // and all incident edges while corrupting refcounts and returning MeshResult.Ok.
            var g1 = new DGraphN();
            int a0 = g1.AppendVertex(), a1 = g1.AppendVertex();
            g1.AppendEdge(a0, a1);
            int foundSelf = g1.FindEdge(a0, a0);

            DGraph.EdgeSplitInfo split;
            MeshResult splitRes = g1.SplitEdge(a0, a0, out split);

            var g2 = new DGraphN();
            int b0 = g2.AppendVertex(), b1 = g2.AppendVertex(), b2 = g2.AppendVertex();
            g2.AppendEdge(b0, b1);
            g2.AppendEdge(b1, b2);
            g2.AppendEdge(b2, b0);
            DGraph.EdgeCollapseInfo collapse;
            MeshResult collapseRes = g2.CollapseEdge(b0, b0, out collapse);

            Assert.True(
                foundSelf == DGraph.InvalidID && splitRes == MeshResult.Failed_NotAnEdge && collapseRes == MeshResult.Failed_NotAnEdge,
                $"Expected FindEdge(v,v)==-1, SplitEdge(v,v)==Failed_NotAnEdge, CollapseEdge(v,v)==Failed_NotAnEdge, but got FindEdge={foundSelf}, SplitEdge={splitRes} (EdgeCount={g1.EdgeCount}), CollapseEdge={collapseRes} (IsVertex(0)={g2.IsVertex(b0)}, EdgeCount={g2.EdgeCount}).");
        }

        [Fact]
        public void RemoveVertex_ShouldActuallyRemoveTargetVertex()
        {
            // Case 1: bRemoveIsolatedVertices = false never removes target vertex in any graph.
            var g1 = new DGraphN();
            int v0 = g1.AppendVertex(), v1 = g1.AppendVertex(), v2 = g1.AppendVertex();
            g1.AppendEdge(v0, v1);
            g1.AppendEdge(v1, v2);
            g1.AppendEdge(v2, v0);
            MeshResult res1 = g1.RemoveVertex(v1, bRemoveIsolatedVertices: false);

            // Case 2: isolated vertex is not removed even with bRemoveIsolatedVertices = true.
            var g2 = new DGraphN();
            int iso = g2.AppendVertex();
            MeshResult res2 = g2.RemoveVertex(iso, bRemoveIsolatedVertices: true);

            Assert.Equal(MeshResult.Ok, res1);
            Assert.Equal(MeshResult.Ok, res2);
            Assert.True(
                !g1.IsVertex(v1) && !g2.IsVertex(iso),
                $"RemoveVertex returned Ok but left target vertices alive: non-isolated(false) IsVertex={g1.IsVertex(v1)} (VertexCount={g1.VertexCount}); isolated(true) IsVertex={g2.IsVertex(iso)} (VertexCount={g2.VertexCount}).");
        }

        [Fact]
        public void RemoveVertex_InvalidOrDeletedVertexID_ShouldReturnFailedNotAVertex()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int e0 = g.AppendEdge(v0, v1);
            Assert.Equal(MeshResult.Ok, g.RemoveEdge(e0, bRemoveIsolatedVertices: true));
            Assert.False(g.IsVertex(v0));

            MeshResult rDeleted = g.RemoveVertex(v0, bRemoveIsolatedVertices: true);
            Assert.Equal(MeshResult.Failed_NotAVertex, rDeleted);
        }

        [Fact]
        public void SplitEdge_ByDeletedLowerVertexID_ShouldReturnFailedNotAnEdge()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int v2 = g.AppendVertex();
            int e01 = g.AppendEdge(v0, v1);
            g.AppendEdge(v1, v2);
            Assert.Equal(MeshResult.Ok, g.RemoveEdge(e01, bRemoveIsolatedVertices: true));
            Assert.False(g.IsVertex(v0));

            DGraph.EdgeSplitInfo split;
            MeshResult rDeleted = g.SplitEdge(v0, v2, out split);
            Assert.Equal(MeshResult.Failed_NotAnEdge, rDeleted);
        }

        [Fact]
        public void CheckValidity_ShouldDetectVertexEdgeInconsistenciesWithoutThrowingInReturnOnly()
        {
            // Case 1: valid edge missing from vertex_edges lists.
            var gOrphan = new InspectableDGraph();
            int a0 = gOrphan.AppendVertex(), a1 = gOrphan.AppendVertex();
            int ae = gOrphan.AppendEdge(a0, a1);
            gOrphan.RemoveEdgeFromVertexListsOnly(ae);
            bool orphanValid = gOrphan.CheckValidity(DGraph.FailMode.ReturnOnly);

            // Case 2: duplicate edge ID inside vertex_edges[0].
            var gDup = new InspectableDGraph();
            int b0 = gDup.AppendVertex(), b1 = gDup.AppendVertex();
            int be = gDup.AppendEdge(b0, b1);
            gDup.DuplicateEdgeInVertexList(b0, be);
            bool dupValid = gDup.CheckValidity(DGraph.FailMode.ReturnOnly);

            // Case 3: mismatched edge in vertex_edges[0] throws in ReturnOnly instead of returning false.
            var gBad = new InspectableDGraph();
            int c0 = gBad.AppendVertex(), c1 = gBad.AppendVertex(), c2 = gBad.AppendVertex();
            int ce = gBad.AppendEdge(c1, c2);
            gBad.InjectInvalidEdgeIntoVertexList(c0, ce);
            Exception badEx = Record.Exception(() => gBad.CheckValidity(DGraph.FailMode.ReturnOnly));

            Assert.True(
                !orphanValid && !dupValid && badEx == null,
                $"Expected CheckValidity(ReturnOnly) to return false without throwing, but got orphanValid={orphanValid}, dupValid={dupValid}, mismatchedEntryEx={badEx?.GetType().Name}.");
        }
    }
}
