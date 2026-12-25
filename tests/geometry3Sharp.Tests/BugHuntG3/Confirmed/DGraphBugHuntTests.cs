using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class DGraphBugHuntTests
    {
        /// <summary>
        /// Minimal concrete DGraph subclass exposing protected internal storage
        /// so CheckValidity can be tested directly on structurally inconsistent graphs.
        /// </summary>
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
        public void FindEdge_SameVertexWithIncidentEdge_ShouldReturnInvalidID()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int e0 = g.AppendEdge(v0, v1);
            Assert.True(e0 >= 0);

            int self0 = g.FindEdge(v0, v0);
            int self1 = g.FindEdge(v1, v1);

            Assert.True(self0 == DGraph.InvalidID,
                $"Expected FindEdge({v0}, {v0}) == InvalidID ({DGraph.InvalidID}) because DGraph forbids self-loops, got {self0}.");
            Assert.True(self1 == DGraph.InvalidID,
                $"Expected FindEdge({v1}, {v1}) == InvalidID ({DGraph.InvalidID}) because DGraph forbids self-loops, got {self1}.");
        }

        [Fact]
        public void RemoveVertex_RemoveIsolatedFalse_ShouldStillRemoveTargetVertex()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int v2 = g.AppendVertex();
            g.AppendEdge(v0, v1);
            g.AppendEdge(v1, v2);
            g.AppendEdge(v2, v0);

            MeshResult res = g.RemoveVertex(v1, bRemoveIsolatedVertices: false);

            Assert.Equal(MeshResult.Ok, res);
            Assert.False(g.IsVertex(v1),
                $"RemoveVertex({v1}, bRemoveIsolatedVertices: false) returned Ok but vertex {v1} is still present (VertexCount={g.VertexCount}).");
            Assert.Equal(2, g.VertexCount);
            Assert.Equal(1, g.EdgeCount);
            Assert.True(g.IsVertex(v0));
            Assert.True(g.IsVertex(v2));
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly));
        }

        [Fact]
        public void RemoveVertex_IsolatedVertex_ShouldRemoveVertexAndBumpTimestamps()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int tsBefore = g.Timestamp;
            int stsBefore = g.ShapeTimestamp;

            MeshResult res = g.RemoveVertex(v0, bRemoveIsolatedVertices: true);

            Assert.Equal(MeshResult.Ok, res);
            Assert.False(g.IsVertex(v0),
                $"RemoveVertex({v0}, true) on isolated vertex returned Ok but IsVertex({v0}) is still true (VertexCount={g.VertexCount}).");
            Assert.Equal(0, g.VertexCount);
            Assert.True(g.Timestamp > tsBefore, $"Expected Timestamp > {tsBefore}, got {g.Timestamp}.");
            Assert.True(g.ShapeTimestamp > stsBefore, $"Expected ShapeTimestamp > {stsBefore}, got {g.ShapeTimestamp}.");
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly));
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
            MeshResult rNeg = g.RemoveVertex(-1, bRemoveIsolatedVertices: false);
            MeshResult rOob = g.RemoveVertex(100, bRemoveIsolatedVertices: true);

            Assert.Equal(MeshResult.Failed_NotAVertex, rDeleted);
            Assert.Equal(MeshResult.Failed_NotAVertex, rNeg);
            Assert.Equal(MeshResult.Failed_NotAVertex, rOob);
        }

        [Fact]
        public void SplitEdge_BySameVertexID_ShouldReturnFailedNotAnEdgeAndLeaveGraphUnchanged()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int e0 = g.AppendEdge(v0, v1, gid: 7);
            int tsBefore = g.Timestamp;

            DGraph.EdgeSplitInfo split;
            MeshResult res = g.SplitEdge(v0, v0, out split);

            Assert.True(res == MeshResult.Failed_NotAnEdge,
                $"Expected SplitEdge({v0}, {v0}) to return Failed_NotAnEdge, got {res} (VertexCount={g.VertexCount}, EdgeCount={g.EdgeCount}, vNew={split.vNew}, eNewBN={split.eNewBN}).");
            Assert.Equal(2, g.VertexCount);
            Assert.Equal(1, g.EdgeCount);
            Assert.Equal(new Index2i(v0, v1), g.GetEdgeV(e0));
            Assert.Equal(tsBefore, g.Timestamp);
        }

        [Fact]
        public void SplitEdge_ByInvalidOrDeletedVertexID_ShouldReturnFailedNotAnEdge()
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
            MeshResult rNeg = g.SplitEdge(-1, v2, out split);
            MeshResult rOob = g.SplitEdge(5000, 5001, out split);

            Assert.Equal(MeshResult.Failed_NotAnEdge, rDeleted);
            Assert.Equal(MeshResult.Failed_NotAnEdge, rNeg);
            Assert.Equal(MeshResult.Failed_NotAnEdge, rOob);
        }

        [Fact]
        public void CollapseEdge_SameVertexWithIncidentEdge_ShouldReturnFailedNotAnEdgeAndNotCorruptGraph()
        {
            var g = new DGraphN();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int v2 = g.AppendVertex();
            int e01 = g.AppendEdge(v0, v1);
            int e12 = g.AppendEdge(v1, v2);
            int e20 = g.AppendEdge(v2, v0);
            int tsBefore = g.Timestamp;

            DGraph.EdgeCollapseInfo collapse;
            MeshResult res = g.CollapseEdge(v0, v0, out collapse);

            Assert.True(res == MeshResult.Failed_NotAnEdge,
                $"Expected CollapseEdge({v0}, {v0}) to return Failed_NotAnEdge, got {res}; IsVertex({v0})={g.IsVertex(v0)}, VertexCount={g.VertexCount}, EdgeCount={g.EdgeCount}, eCollapsed={collapse.eCollapsed}.");
            Assert.True(g.IsVertex(v0));
            Assert.Equal(3, g.VertexCount);
            Assert.Equal(3, g.EdgeCount);
            Assert.True(g.IsEdge(e01) && g.IsEdge(e12) && g.IsEdge(e20));
            Assert.Equal(tsBefore, g.Timestamp);
        }

        [Fact]
        public void CheckValidity_OrphanEdgeMissingFromVertexEdges_ShouldReturnFalse()
        {
            var g = new InspectableDGraph();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int e0 = g.AppendEdge(v0, v1);

            // Corrupt graph so e0 remains valid in edges/edges_refcount but is absent from vertex_edges[v0] and vertex_edges[v1]
            g.RemoveEdgeFromVertexListsOnly(e0);
            Assert.True(g.IsEdge(e0));
            Assert.Equal(0, g.GetVtxEdgeCount(v0));
            Assert.Equal(0, g.GetVtxEdgeCount(v1));

            bool valid = g.CheckValidity(DGraph.FailMode.ReturnOnly);
            Assert.False(valid,
                "CheckValidity(ReturnOnly) returned true even though valid edge e0=(0,1) is completely missing from vertex_edges[0] and vertex_edges[1].");
        }

        [Fact]
        public void CheckValidity_ReturnOnly_CorruptedVertexEdgeEntry_ShouldReturnFalseWithoutThrowing()
        {
            var g = new InspectableDGraph();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int v2 = g.AppendVertex();
            int e12 = g.AppendEdge(v1, v2);

            // Corrupt vertex_edges[v0] so it references e12, which does not contain v0 (edge_other_v returns InvalidID = -1)
            g.InjectInvalidEdgeIntoVertexList(v0, e12);

            bool valid = g.CheckValidity(DGraph.FailMode.ReturnOnly);
            Assert.False(valid,
                "CheckValidity(ReturnOnly) should return false without throwing when vertex_edges contains an edge not incident to the vertex.");
        }

        [Fact]
        public void CheckValidity_DuplicateEdgeInVertexEdgesList_ShouldReturnFalse()
        {
            var g = new InspectableDGraph();
            int v0 = g.AppendVertex();
            int v1 = g.AppendVertex();
            int e0 = g.AppendEdge(v0, v1);

            // Duplicate e0 in vertex_edges[v0] and increment v0 refcount to match l.Count + 1
            g.DuplicateEdgeInVertexList(v0, e0);
            Assert.Equal(2, g.GetVtxEdgeCount(v0));
            Assert.Equal(1, g.EdgeCount);

            bool valid = g.CheckValidity(DGraph.FailMode.ReturnOnly);
            Assert.False(valid,
                "CheckValidity(ReturnOnly) returned true even though vertex_edges[0] contains duplicate edge ID e0 twice (GetVtxEdgeCount(0)==2 while EdgeCount==1).");
        }
    }
}
