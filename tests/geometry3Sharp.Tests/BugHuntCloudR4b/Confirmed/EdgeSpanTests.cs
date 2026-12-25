using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    internal static class SpanA_Meshes
    {
        // unit square, triangles (0,1,2) and (0,2,3)
        // edge ids: 0 = (0,1), 1 = (1,2), 2 = (0,2) internal, 3 = (2,3), 4 = (0,3)
        public static DMesh3 Quad()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(1, 1, 0));
            m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 3);
            return m;
        }

        public static string Join(IEnumerable<int> v) { return "[" + string.Join(",", v.Select(i => i.ToString()).ToArray()) + "]"; }
    }

    public class SpanA_01_RepeatedVertexIsNotAnEdge
    {
        // Promise: FromVertices throws "EdgeSpan.FromVertices: vertices are not connected by edge!"; DMesh3.FindEdge: "Find edgeid for edge [a,b]".
        // Input: [0,2,2,3]. No edge joins vertex 2 to itself, so the step 2 -> 2 is not an edge: an exception is due (as [1,0,0,3] already gives).
        // Code: find_edge(2,2) takes the first edge of vertex 2 whose larger vertex is 2, that is edge 1 = (1,2). No exception, Edges = [2,1,3].
        [Fact]
        public void FromVertices_refuses_a_repeated_vertex()
        {
            DMesh3 mesh = SpanA_Meshes.Quad();
            // control: the same shape of input at vertex 0 is refused
            Assert.NotNull(Record.Exception(() => EdgeSpan.FromVertices(mesh, new int[] { 1, 0, 0, 3 })));

            EdgeSpan span = null;
            Exception ex = Record.Exception(() => { span = EdgeSpan.FromVertices(mesh, new int[] { 0, 2, 2, 3 }); });
            Assert.True(ex != null, "expected: exception (no edge joins vertex 2 to itself); actual: span with Edges "
                + (span == null ? "null" : SpanA_Meshes.Join(span.Edges)));
        }

        // Promise: "Exhaustively check that verts and edges of this EdgeSpan are consistent".
        // Input: Vertices [0,2,2,3], Edges [2,1,3]. Edge 1 is (1,2); the span has it between vertex 2 and vertex 2, so it is not consistent: false.
        // Code: true (2 is an end of edge 1 twice, FindEdge(2,2) is valid, and both inner positions count two different edges).
        [Fact]
        public void CheckValidity_refuses_a_repeated_vertex()
        {
            DMesh3 mesh = SpanA_Meshes.Quad();
            var span = new EdgeSpan(mesh, new int[] { 0, 2, 2, 3 }, new int[] { 2, 1, 3 }, true);
            bool ok = span.CheckValidity(FailMode.ReturnOnly);
            Assert.False(ok, "expected: false (edge 1 joins vertices 1 and 2, not 2 and 2); actual: " + ok);
        }
    }

    public class SpanA_02_CheckValidityReturnOnlyThrows
    {
        // Promise: FailMode.ReturnOnly and the bool result: an inconsistent span gives false, no exception.
        // Input: the arrays of the loop 0-1-2 (3 vertices, 3 edges; a span needs vertices = edges + 1); and 3 vertices with 1 edge.
        // Code: goes on after the length check and reads Vertices[3], or Edges[1]: IndexOutOfRangeException.
        [Theory]
        [InlineData(3)]
        [InlineData(1)]
        public void Wrong_edge_count_returns_false(int edgeCount)
        {
            DMesh3 mesh = SpanA_Meshes.Quad();
            int[] edges = new int[] { 0, 1, 2 }.Take(edgeCount).ToArray();
            var span = new EdgeSpan(mesh, new int[] { 0, 1, 2 }, edges, true);
            bool ok = true;
            Exception ex = Record.Exception(() => { ok = span.CheckValidity(FailMode.ReturnOnly); });
            Assert.True(ex == null, "expected: false; actual: " + (ex == null ? "" : ex.GetType().Name));
            Assert.False(ok, "expected: false (3 vertices, " + edgeCount + " edges); actual: true");
        }
    }

    public class SpanA_03_CheckValidityShortSpanStale
    {
        // Promise: "Exhaustively check that verts and edges of this EdgeSpan are consistent".
        // Input: span [0,1] with edge 0. Both triangles are removed (ids 0..5 are freed in this order, the last one is used first) and (0,1,2) is added
        // again: (0,1) is now edge 5, and 0 is not an edge of the mesh. The span still has Edges [0], so false.
        // Code: true. The freed edge 0 still stores (0,1), FindEdge(0,1) is valid (5), and nothing asks IsEdge(0) or 5 == 0.
        [Fact]
        public void Edge_id_that_no_longer_exists_is_invalid()
        {
            var mesh = new DMesh3();
            for (int i = 0; i < 2; ++i) {
                mesh.AppendVertex(new Vector3d(3 * i, 0, 0));
                mesh.AppendVertex(new Vector3d(3 * i + 1, 0, 0));
                mesh.AppendVertex(new Vector3d(3 * i, 1, 0));
            }
            int t0 = mesh.AppendTriangle(0, 1, 2);
            int t1 = mesh.AppendTriangle(3, 4, 5);
            EdgeSpan span = EdgeSpan.FromVertices(mesh, new int[] { 0, 1 });
            Assert.True(span.CheckValidity(FailMode.ReturnOnly));

            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(t0, false));
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(t1, false));
            mesh.AppendTriangle(0, 1, 2);
            Assert.False(mesh.IsEdge(span.Edges[0]));       // (the premise)

            bool ok = span.CheckValidity(FailMode.ReturnOnly);
            Assert.False(ok, "expected: false (edge " + span.Edges[0] + " is not in the mesh, (0,1) is edge " + mesh.FindEdge(0, 1) + "); actual: " + ok);
        }

        // Input: the span of the one vertex 1; triangle (0,1,2) is removed and takes vertex 1 with it. Right: false.
        // Code: true, the vertex loop runs to Vertices.Length - 1 = 0 and never looks at the vertex.
        [Fact]
        public void Single_vertex_that_no_longer_exists_is_invalid()
        {
            DMesh3 mesh = SpanA_Meshes.Quad();
            EdgeSpan span = EdgeSpan.FromVertices(mesh, new int[] { 1 });
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(0));
            Assert.False(mesh.IsVertex(1));       // (the premise)

            bool ok = span.CheckValidity(FailMode.ReturnOnly);
            Assert.False(ok, "expected: false (vertex 1 is not in the mesh); actual: " + ok);
        }
    }
}
