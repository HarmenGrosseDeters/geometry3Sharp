using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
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

    public class SpanA_04_FromEdgesNotContinuous
    {
        // Promise: "An EdgeSpan is a continous set of edges in a Mesh"; "construct EdgeSpan from a list of edges of mesh"; the sibling FromVertices throws
        // if two neighbours are not connected.
        // Input: [0,3,1] = (0,1),(2,3),(1,2), a chain in the wrong order; [1,2,3] = (1,2),(0,2),(2,3), three edges that all meet at vertex 2.
        // Right: an exception, or (first case) the sorted chain. In any result, step i of Vertices must be the two ends of Edges[i].
        // Code: Vertices [-1,-1,2,1] and [1,2,2,3], no error. (OpenContract: no comment says what a list that is not a chain gives.)
        [Theory]
        [InlineData(0, 3, 1)]
        [InlineData(1, 2, 3)]
        public void Edges_that_do_not_follow_each_other(int e0, int e1, int e2)
        {
            DMesh3 mesh = SpanA_Meshes.Quad();
            EdgeSpan span = null;
            Exception ex = Record.Exception(() => { span = EdgeSpan.FromEdges(mesh, new int[] { e0, e1, e2 }); });
            if (ex != null)
                return;     // refused: right
            for (int i = 0; i < span.Edges.Length; ++i) {
                Index2i ev = mesh.GetEdgeV(span.Edges[i]);
                int a = span.Vertices[i], b = span.Vertices[i + 1];
                Assert.True((a == ev.a && b == ev.b) || (a == ev.b && b == ev.a),
                    "expected: exception or a chain; actual: Vertices " + SpanA_Meshes.Join(span.Vertices) + ", Edges " + SpanA_Meshes.Join(span.Edges)
                    + ": edge " + span.Edges[i] + " is (" + ev.a + "," + ev.b + "), the span has (" + a + "," + b + ")");
            }
        }
    }

    public class SpanA_05_CountWithinToleranceExcludesTheTolerance
    {
        // Promise: "count # of vertices in loop that are within tol of v". IsSameSpan takes a distance equal to the tolerance as the same position.
        // Input: span 0-1 of the unit square, v = (0,0,0). Distances are exactly 0 and 1.
        // tol 0: vertex 0 is at distance 0 <= 0: count 1, last 0. tol 1: both: count 2, last 1.
        // Code: `<`, so 0 (last -1) and 1 (last 0). (OpenContract: "within" can be read as strict.)
        [Theory]
        [InlineData(0.0, 1, 0)]
        [InlineData(1.0, 2, 1)]
        public void Distance_equal_to_tol_counts(double tol, int expected, int expectedLast)
        {
            DMesh3 mesh = SpanA_Meshes.Quad();
            EdgeSpan span = EdgeSpan.FromVertices(mesh, new int[] { 0, 1 });
            int last;
            int n = span.CountWithinTolerance(new Vector3d(0, 0, 0), tol, out last);
            Assert.True(n == expected && last == expectedLast,
                "expected: count " + expected + ", last " + expectedLast + "; actual: count " + n + ", last " + last);
        }
    }
}
