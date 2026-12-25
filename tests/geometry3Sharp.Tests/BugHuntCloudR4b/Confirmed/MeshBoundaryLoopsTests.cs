using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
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

    // Promise: class comment of MeshBoundaryLoops: "Each loop is a simple cycle (bowtie vertices split walks into simple loops)".
    // Input: the triangles (1,2,0), (0,3,4), (0,5,6) share vertex 0; a fan of six triangles at vertex 3 has the rim 3,7,8,...,13.
    // All are counter-clockwise and meet only at the vertices 0 and 3. EdgeFilterF accepts every edge.
    // Exact: each piece has its own boundary, so 4 loops with 3, 3, 3 and 8 vertices.
    // The walk is 1,2,0,3,7..13,3,4,0,5,6. Vertex 0 is passed three times, and the part from its second pass round the end to its first
    // is taken as simple although it crosses the third. The code gives 3 loops: [0,5,6,0,1,2], [3,7,...,13], [0,3,4].
    public class LoopsA_02_FilteredLoopNotSimple
    {
        [Fact]
        public void ThreeCornersAtOneVertex()
        {
            double[,] p = {
                { 0, 0 }, { -2, 1 }, { -2, -1 }, { 3, -1 }, { 3, 1 }, { -1, 3 }, { -2.5, 2.5 },
                { 4, -4 }, { 5, -4 }, { 6, -3.5 }, { 7, -3 }, { 7, -2 }, { 6, -1.2 }, { 5, -1 }
            };
            DMesh3 mesh = new DMesh3();
            for (int i = 0; i < p.GetLength(0); ++i)
                mesh.AppendVertex(new Vector3d(p[i, 0], p[i, 1], 0));
            Assert.Equal(0, mesh.AppendTriangle(1, 2, 0));
            Assert.Equal(1, mesh.AppendTriangle(0, 3, 4));
            Assert.Equal(2, mesh.AppendTriangle(0, 5, 6));
            for (int i = 7; i < 13; ++i)
                Assert.Equal(i - 4, mesh.AppendTriangle(3, i, i + 1));

            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh, false);
            loops.EdgeFilterF = (eid) => true;
            loops.Compute();

            string actual = string.Join(" ", loops.Loops.Select(l => "[" + string.Join(",", l.Vertices) + "]"));
            Assert.True(loops.Loops.All(l => l.Vertices.Distinct().Count() == l.Vertices.Length),
                "expected 4 simple loops, actual " + loops.Count + " with a repeated vertex: " + actual);
            int[] sizes = loops.Loops.Select(l => l.Vertices.Length).OrderBy(n => n).ToArray();
            Assert.True(sizes.SequenceEqual(new int[] { 3, 3, 3, 8 }), "expected loops of 3, 3, 3 and 8 vertices, actual " + actual);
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
