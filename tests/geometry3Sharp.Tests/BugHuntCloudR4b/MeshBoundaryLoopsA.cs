using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    // Promise: MeshBoundaryLoops.cs, add_loop: "loop edge j connects vertices j and j+1. Orient along the majority of its
    // boundary edges." EdgeLoop.CheckValidity demands the same, and EdgeLoop.Reverse() keeps the closing edge last.
    // BuildOrientedLoop reverses the complete edge list, so every edge is one place off when a loop is reversed.
    public class LoopsA_01_ReversedLoopEdgesShifted
    {
        static string Str(IEnumerable<int> a) { return "[" + string.Join(",", a) + "]"; }

        static void CheckEdges(DMesh3 mesh, EdgeLoop loop)
        {
            int n = loop.Vertices.Length;
            int[] expected = new int[n];
            for (int j = 0; j < n; ++j)
                expected[j] = mesh.FindEdge(loop.Vertices[j], loop.Vertices[(j + 1) % n]);
            Assert.True(expected.SequenceEqual(loop.Edges),
                "vertices " + Str(loop.Vertices) + ": expected edges " + Str(expected) + ", actual " + Str(loop.Edges));
        }

        // Pentagon fan, the first triangle flipped. Edge ids: 0 = {0,2}, 1 = {1,2}, 2 = {0,1}, 3 = {2,3}, 4 = {0,3}, 5 = {3,4}, 6 = {0,4}.
        static DMesh3 FlippedPentagon()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(2, 0, 0));
            mesh.AppendVertex(new Vector3d(3, 2, 0));
            mesh.AppendVertex(new Vector3d(1, 3, 0));
            mesh.AppendVertex(new Vector3d(-1, 2, 0));
            Assert.Equal(0, mesh.AppendTriangle(0, 2, 1));
            Assert.Equal(1, mesh.AppendTriangle(0, 2, 3));
            Assert.Equal(2, mesh.AppendTriangle(0, 3, 4));
            return mesh;
        }

        // The walk 2-1-0-4-3 (edges 1,2,6,5,3) has 2 of 5 edges forward, so it is reversed to the vertices [3,4,0,1,2].
        // Exact: {3,4} = 5, {4,0} = 6, {0,1} = 2, {1,2} = 1, {2,3} = 3, so [5,6,2,1,3]. The code gives [3,5,6,2,1].
        [Fact]
        public void NoFilter_FlippedTriangle()
        {
            DMesh3 mesh = FlippedPentagon();
            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh);
            Assert.True(loops.Count == 1, "expected 1 loop, actual " + loops.Count);
            Assert.Equal(5, loops[0].Vertices.Distinct().Count());
            CheckEdges(mesh, loops[0]);
        }

        // Consistently oriented: two triangles (1,5,2) and (3,0,5) that touch at vertex 5; the filter drops the edges 3-0 and 0-5.
        // Edge ids: 0 = {1,5}, 1 = {2,5}, 2 = {1,2}, 3 = {0,3}, 4 = {0,5}, 5 = {3,5}.
        // Exact: the loop 2-1-5 with {2,1} = 2, {1,5} = 0, {5,2} = 1, so [2,0,1] (or a rotation of both lists), and the span 5-3.
        // The code gives the vertices [2,1,5] with the edges [1,2,0].
        [Fact]
        public void Filter_ConsistentMesh()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(4, 0, 0));
            mesh.AppendVertex(new Vector3d(-4, -2, 0));
            mesh.AppendVertex(new Vector3d(-4, 2, 0));
            mesh.AppendVertex(new Vector3d(2, -4, 0));
            mesh.AppendVertex(new Vector3d(9, 9, 0));
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            Assert.Equal(0, mesh.AppendTriangle(1, 5, 2));
            Assert.Equal(1, mesh.AppendTriangle(3, 0, 5));
            int drop0 = mesh.FindEdge(3, 0), drop1 = mesh.FindEdge(0, 5);

            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh, false);
            loops.EdgeFilterF = (eid) => eid != drop0 && eid != drop1;
            loops.Compute();
            Assert.True(loops.Count == 1, "expected 1 loop, actual " + loops.Count);
            Assert.True(loops.SpanCount == 1, "expected 1 span, actual " + loops.SpanCount);
            Assert.Equal(3, loops[0].Vertices.Distinct().Count());
            CheckEdges(mesh, loops[0]);
        }

        // Sibling with the same cause: MeshRegionBoundaryLoops calls BuildOrientedLoop. The region is the whole pentagon,
        // the exact value and the returned value are those of NoFilter_FlippedTriangle.
        [Fact]
        public void Region_FlippedTriangle()
        {
            DMesh3 mesh = FlippedPentagon();
            MeshRegionBoundaryLoops loops = new MeshRegionBoundaryLoops(mesh, new int[] { 0, 1, 2 });
            Assert.True(loops.Count == 1, "expected 1 loop, actual " + loops.Count);
            Assert.Equal(5, loops[0].Vertices.Distinct().Count());
            CheckEdges(mesh, loops[0]);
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
}
