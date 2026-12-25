using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    internal static class LoopsB_Util
    {
        public static DMesh3 Build(double[] xy, int[] tris)
        {
            var m = new DMesh3();
            for (int i = 0; i < xy.Length; i += 2)
                m.AppendVertex(new Vector3d(xy[i], xy[i + 1], 0));
            for (int i = 0; i < tris.Length; i += 3)
                Assert.True(m.AppendTriangle(tris[i], tris[i + 1], tris[i + 2]) >= 0, "test mesh: triangle refused");
            return m;
        }

        public static string Text(IEnumerable<int> a) { return "[" + string.Join(",", a) + "]"; }

        /// <summary> edge j must be the mesh edge between vertices j and j+1 </summary>
        public static void AssertEdgesMatchVertices(DMesh3 m, EdgeLoop loop)
        {
            int N = loop.Vertices.Length;
            var expected = new int[N];
            for (int j = 0; j < N; ++j)
                expected[j] = m.FindEdge(loop.Vertices[j], loop.Vertices[(j + 1) % N]);
            Assert.True(expected.SequenceEqual(loop.Edges),
                "loop vertices " + Text(loop.Vertices) + ": expected edges " + Text(expected) + ", actual " + Text(loop.Edges));
        }
    }


    public class LoopsB_01_ReversedLoopEdgesShifted
    {
        // Promise: MeshBoundaryLoops.cs, comment of add_loop: "loop edge j connects vertices j and j+1" (EdgeLoop.CheckValidity checks the same).
        // Input: fan of 5 triangles around vertex 0 with rim 1..5, the first triangle flipped. Boundary edges by id: 0 = (2,1), 3 = (2,3), 5 = (3,4),
        // 7 = (4,5), 9 = (5,1). The walk starts at edge 0 as 2->1 and runs 2,1,5,4,3 with edges 0,9,7,5,3: 1 of 5 edges forward, so the loop is reversed.
        // Exact: vertices 3,4,5,1,2 need edges (3,4),(4,5),(5,1),(1,2),(2,3) = 5,7,9,0,3.
        // The code returns 3,5,7,9,0 (shifted by one: edge 0 of the loop is (2,3)).
        [Fact]
        public void NoFilter_FirstTriangleFlipped_EdgesMatchVertices()
        {
            var xy = new List<double> { 0, 0 };
            for (int i = 0; i < 5; ++i) {
                xy.Add(Math.Cos(2 * Math.PI * i / 5));
                xy.Add(Math.Sin(2 * Math.PI * i / 5));
            }
            DMesh3 m = LoopsB_Util.Build(xy.ToArray(), new[] { 2, 1, 0, 0, 2, 3, 0, 3, 4, 0, 4, 5, 0, 5, 1 });
            var loops = new MeshBoundaryLoops(m);
            Assert.True(loops.Count == 1 && loops[0].VertexCount == 5, "expected one loop of 5 vertices");
            LoopsB_Util.AssertEdgesMatchVertices(m, loops[0]);
        }

        // Promise: as above, and IsConsistentlyOriented: "true if every edge of the loop runs in its boundary orientation".
        // Input: consistently oriented triangles (0,1,2) and (3,4,2) that touch at vertex 2. Filter: the 3 edges of the first triangle and the edge 2->3.
        // Exact: the loop 0->1->2 with edges (0,1),(1,2),(2,0), ids 0,1,2, consistently oriented, and the span 2->3.
        // The code returns vertices 0,1,2 with edges 2,0,1, and IsConsistentlyOriented is false.
        [Fact]
        public void Filter_ConsistentMesh_EdgesMatchVertices()
        {
            DMesh3 m = LoopsB_Util.Build(new double[] { -1, -1, 1, -1, 0, 0, 1, 1, -1, 1 }, new[] { 0, 1, 2, 3, 4, 2 });
            int e34 = m.FindEdge(3, 4), e42 = m.FindEdge(4, 2);
            var loops = new MeshBoundaryLoops(m, false) { EdgeFilterF = eid => eid != e34 && eid != e42 };
            loops.Compute();
            Assert.True(loops.Count == 1 && loops[0].VertexCount == 3 && loops.SpanCount == 1, "expected one loop of 3 vertices and one span");
            LoopsB_Util.AssertEdgesMatchVertices(m, loops[0]);
            Assert.True(loops.IsConsistentlyOriented(loops[0]), "IsConsistentlyOriented: expected true, actual false");
        }
    }


    public class LoopsB_02_FilteredLoopVisitsVertexTwice
    {
        // Promise: class comment: "Each loop is a simple cycle (bowtie vertices split walks into simple loops)".
        // Input: counter-clockwise triangles (1,2,0), (0,3,4), (0,5,6) that touch at vertex 0, and a fan of 5 triangles (4,7,8) .. (4,11,12) that touches the second one
        // at vertex 4. All 16 boundary edges pass the filter.
        // The walk is 1,2,0,3,4,7,8,9,10,11,12,4,0,5,6,0. Exact: its four simple loops {0,1,2}, {0,3,4}, {0,5,6} and {4,7,8,9,10,11,12} (3 + 3 + 3 + 7 = 16 edges).
        // The code returns 3 loops, one of them 0,5,6,0,1,2: the part from the 2nd to the 1st visit of vertex 0 has 6 vertices, less than the 7 of the loop at 4,
        // and is taken as simple although it passes 0 a third time. Without a filter the four loops come out right.
        [Fact]
        public void ThreeCornersAtOneVertex_LoopsAreSimple()
        {
            var xy = new List<double> { 0, 0, 1, -2, 3, 0, 1, 3, -1, 3, -3, 0, -1, -2 };
            for (int i = 0; i < 6; ++i) {
                double a = (90 + 18 * i) * Math.PI / 180;
                xy.Add(-1 + 2 * Math.Cos(a));
                xy.Add(3 + 2 * Math.Sin(a));
            }
            var tris = new List<int> { 1, 2, 0, 0, 3, 4, 0, 5, 6 };
            for (int i = 0; i < 5; ++i) { tris.Add(4); tris.Add(7 + i); tris.Add(8 + i); }
            DMesh3 m = LoopsB_Util.Build(xy.ToArray(), tris.ToArray());

            var loops = new MeshBoundaryLoops(m, false) { EdgeFilterF = eid => true };
            loops.Compute();
            string actual = string.Join(" ", loops.Select(l => LoopsB_Util.Text(l.Vertices)));
            foreach (EdgeLoop loop in loops)
                Assert.True(loop.Vertices.Distinct().Count() == loop.Vertices.Length,
                    "expected loops that visit each vertex once, actual " + actual);
            Assert.True(loops.Count == 4, "expected 4 loops, actual " + loops.Count + ": " + actual);
        }
    }


    public class LoopsB_03_ClosedLoopThrowsOpenSpan
    {
        // Promise: "What should we do if we encounter open spans" (SpanBehaviors), SawOpenSpans "set to true if any open spans were found", and FailureBehaviors:
        // "bowties and inconsistent edges are resolved by fallback".
        // Input: quad 0,1,2,3 of the triangles (0,1,2) and (0,3,2) (the second one flipped), and a triangle (0,4,5) at corner 0. Filter: the 4 outer edges of the quad.
        // Exact: they form the closed loop 0,1,2,3, every vertex has 2 of them, so there is no open span and nothing to throw.
        // The code finds that with the default SpanBehavior (1 loop, 0 spans, SawOpenSpans false), but with SpanBehaviors.ThrowException
        // it throws "found open span at vertex 0", since both edges at the bowtie vertex 0 point away from it.
        [Fact]
        public void ClosedLoopThroughBowtie_FlippedTriangle_DoesNotThrow()
        {
            DMesh3 m = LoopsB_Util.Build(new double[] { 0, 0, 1, 0, 1, 1, 0, 1, -1, 0, 0, -1 }, new[] { 0, 1, 2, 0, 3, 2, 0, 4, 5 });
            Func<int, bool> quadEdge = eid => { Index2i ev = m.GetEdgeV(eid); return Math.Max(ev.a, ev.b) <= 3; };

            var normal = new MeshBoundaryLoops(m, false) { EdgeFilterF = quadEdge };
            normal.Compute();
            Assert.True(normal.Count == 1 && normal[0].VertexCount == 4 && normal.SpanCount == 0 && normal.SawOpenSpans == false,
                "default SpanBehavior: expected one loop of 4 vertices and no span");

            var strict = new MeshBoundaryLoops(m, false) { EdgeFilterF = quadEdge, SpanBehavior = MeshBoundaryLoops.SpanBehaviors.ThrowException };
            string thrown = "";
            try { strict.Compute(); } catch (MeshBoundaryLoopsException ex) { thrown = ex.Message; }
            Assert.True(thrown == "", "expected no exception (the 4 edges form a closed loop), actual: " + thrown);
            Assert.True(strict.Count == 1, "expected 1 loop, actual " + strict.Count);
        }
    }
}
