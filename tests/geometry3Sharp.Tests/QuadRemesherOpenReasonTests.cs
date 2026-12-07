using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2338 (M3): QuadRemesher.OpenReason, the closed guard's judgement of a result, on hand-built polygon meshes. It uses a member the fix adds, so
    /// it is apart from QuadRemesherTriangulatedResultTests (the end-to-end case, which runs against the old library too)
    /// </summary>
    public class QuadRemesherOpenReasonTests
    {
        // M3 in its smallest form: a dart quad (0, 1, 2, 3) with the reflex corner 2, so its only ears (corners 1 and 3) cut the diagonal 0-2, and
        // the other side of the pillow: the triangles (2, 1, 0) and (0, 3, 2), which share the edge 0-2. As polygons it is closed and every edge has
        // two faces; ToDMesh3 passes over the cut 0-2 (an edge of the mesh), finds no other ear, cuts it anyway (its documented case 1), and DMesh3
        // refuses both back triangles (each would be the third on 0-2), which leaves the dart's 4 sides open
        static DPolyMesh FoldedDart()
        {
            var pm = new DPolyMesh();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(2, -1, 0), new Vector3d(1, 0, 0), new Vector3d(2, 1, 0) })
                pm.AppendVertex(p);
            pm.AppendFace(new[] { 0, 1, 2, 3 });
            pm.AppendTriangle(2, 1, 0);
            pm.AppendTriangle(0, 3, 2);
            return pm;
        }

        [Fact]
        public void FoldedFace_IsClosedAsPolygons_ButNotAsTriangles()
        {
            DPolyMesh pm = FoldedDart();
            PolyMeshMetrics m = PolyMeshMetrics.Compute(pm);
            Assert.Equal(0, m.BoundaryVertices);
            Assert.Equal(0, m.NonManifoldEdges);
            var skipped = new List<int>();
            DMesh3 t = pm.ToDMesh3(out int[] _, skipped);
            Assert.Equal(new[] { 1, 2 }, skipped);
            Assert.Equal(4, t.BoundaryEdgeIndices().Count());
            string reason = QuadRemesher.OpenReason(pm);
            Assert.Equal("closed as polygons, but their triangulation (DPolyMesh.ToDMesh3) is open: skipped faces 2, open edges 4", reason);
        }

        // the same verdict and reason in every frame (topology only; the ear clipping's comparisons are the same at every power-of-two scale,
        // and the dart's reflex corner and its blocked ears do not depend on a rigid motion)
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void FoldedFace_HasTheSameReasonInEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DPolyMesh a = FoldedDart();
            var b = new DPolyMesh();
            for (int v = 0; v < a.VertexCount; ++v) b.AppendVertex(sim.Apply(a.GetVertex(v)));
            b.AppendFace(new[] { 0, 1, 2, 3 });
            b.AppendTriangle(2, 1, 0);
            b.AppendTriangle(0, 3, 2);
            Assert.Equal(QuadRemesher.OpenReason(a), QuadRemesher.OpenReason(b));
        }

        // a skipped face without an open edge: a closed tetrahedron plus a copy of one of its faces (same orientation). Every edge has a face on
        // each side, so the polygon mesh has no boundary vertex (its edges are non-manifold); ToDMesh3 refuses the copy (each of its edges
        // would get a second triangle in the same direction), which leaves no edge open. Only the count of the skipped faces sees it
        // (review of #2353: without it, OpenReason called this closed)
        [Fact]
        public void DuplicateFace_IsSkipped_WithoutAnOpenEdge()
        {
            var pm = new DPolyMesh();
            pm.AppendVertex(new Vector3d(0, 0, 0)); pm.AppendVertex(new Vector3d(1, 0, 0)); pm.AppendVertex(new Vector3d(0, 1, 0)); pm.AppendVertex(new Vector3d(0, 0, 1));
            pm.AppendTriangle(0, 2, 1); pm.AppendTriangle(0, 1, 3); pm.AppendTriangle(1, 2, 3); pm.AppendTriangle(2, 0, 3);
            pm.AppendTriangle(1, 2, 3);
            Assert.Equal(0, PolyMeshMetrics.Compute(pm).BoundaryVertices);
            var skipped = new List<int>();
            DMesh3 t = pm.ToDMesh3(out int[] _, skipped);
            Assert.Equal(new[] { 4 }, skipped);
            Assert.True(t.IsClosed());
            Assert.Equal("closed as polygons, but their triangulation (DPolyMesh.ToDMesh3) is open: skipped faces 1, open edges 0", QuadRemesher.OpenReason(pm));
        }

        [Fact]
        public void ClosedMesh_HasNoReason_AndAnOpenOne_NamesItsBoundary()
        {
            Assert.Null(QuadRemesher.OpenReason(null));
            // a closed quad box: no reason
            var box = new DPolyMesh();
            for (int i = 0; i < 8; ++i) box.AppendVertex(new Vector3d(i & 1, (i >> 1) & 1, (i >> 2) & 1));
            int[][] faces = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
            foreach (int[] f in faces) box.AppendFace(f);
            Assert.Equal(0, PolyMeshMetrics.Compute(box).BoundaryVertices);
            Assert.True(box.ToDMesh3(out int[] _).IsClosed());
            Assert.Null(QuadRemesher.OpenReason(box));
            // the box without its top: the polygon boundary is the reason (the triangulation is not looked at)
            var open = new DPolyMesh();
            for (int i = 0; i < 8; ++i) open.AppendVertex(box.GetVertex(i));
            foreach (int[] f in faces.Skip(1)) open.AppendFace(f);
            Assert.Equal("4 boundary vertices", QuadRemesher.OpenReason(open));
        }
    }
}
