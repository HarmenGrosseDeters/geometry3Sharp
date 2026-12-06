using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2212: the result of QuadRemesher for a closed input is a closed polygon mesh, but DPolyMesh.ToDMesh3 ear-clipped each face on
    /// its own: a cut (the diagonal of a quad) that is already an edge of other faces, or the cut of an earlier face, got three or four
    /// triangles, DMesh3 refused one and the face was missing (2 faces per case, 4 to 8 boundary edges). ToDMesh3 now passes over such
    /// a cut for another ear. The chains are those of the nightlies of 2026-12-02 to 12-06 (found by the pipeline fuzzer).
    /// </summary>
    public class QuadRemesherClosedResultTests
    {
        // the tetrahedron a, c, x, y with the faces (a,x,y) and (c,y,x) merged into the skew quad (a,x,c,y): the quad's diagonal a-c is
        // an edge of the triangles (a,c,x) and (a,y,c). A closed, manifold, consistently oriented polygon mesh of three faces
        static DPolyMesh QuadWithTheEdgeOfItsDiagonal(Func<Vector3d, Vector3d> map = null)
        {
            map = map ?? (p => p);
            var m = new DPolyMesh();
            foreach (Vector3d p in new[] { new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1) })
                m.AppendVertex(map(p));       // a = 0, c = 1, x = 2, y = 3
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 3, 1);
            m.AppendQuad(0, 2, 1, 3);
            return m;
        }

        static DMesh3 Triangulate(DPolyMesh m, out List<int> skipped)
        {
            skipped = new List<int>();
            return m.ToDMesh3(out int[] _, skipped);
        }

        [Fact]
        public void ToDMesh3_QuadWhoseDiagonalIsAnEdge_UsesTheOtherDiagonal()
        {
            DPolyMesh m = QuadWithTheEdgeOfItsDiagonal();
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(4, t.TriangleCount);
            Assert.True(t.IsClosed());
            Assert.True(t.CheckValidity(true, FailMode.ReturnOnly));
            // the quad's own rule is unchanged where no mesh is given (the diagonal a-c)
            var own = new List<Index3i>();
            Assert.Equal(2, m.TriangulateFace(2, own));
            Assert.True(own.All(tri => tri.a == 0 || tri.b == 0 || tri.c == 0) && own.All(tri => tri.a == 1 || tri.b == 1 || tri.c == 1));
        }

        [Fact]
        public void ToDMesh3_QuadWhoseDiagonalIsAnEdge_SameTrianglesInEveryFrame()
        {
            // 2^k frames: the same triangles (they depend on comparisons of coordinate differences only); the others: the corners are far from degenerate
            DMesh3 baseline = Triangulate(QuadWithTheEdgeOfItsDiagonal(), out List<int> _);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 t = Triangulate(QuadWithTheEdgeOfItsDiagonal(p => s.Apply(p)), out List<int> skipped);
                Assert.True(skipped.Count == 0 && t.IsClosed(), s.Name);
                Assert.Equal(baseline.TriangleIndices().Select(baseline.GetTriangle).OrderBy(x => x.a).ThenBy(x => x.b).ThenBy(x => x.c).ToArray(),
                    t.TriangleIndices().Select(t.GetTriangle).OrderBy(x => x.a).ThenBy(x => x.b).ThenBy(x => x.c).ToArray());
            }
        }

        [Fact]
        public void ToDMesh3_TwoQuadsWithTheSameDiagonal_AvoidTheCutOfTheEarlierFace()
        {
            // two quads (a,p,c,q) and (a,r,c,s) on opposite sides of a-c, sharing no edge: both would cut a-c. A closed mesh: the
            // quads are the two halves of an octahedron-like double pyramid with equator p,r? Simpler: the closed surface of the
            // two quads glued along a-p-c ... here the mesh is the "double pillow": the quads (a,p,c,q) and (a,q,c,p), the same
            // four vertices, opposite orientation (two faces on four edges: closed). The first takes the cut p-q, the second must
            // not take a-c either (a-c is free) but p-q is used: it takes a-c
            var m = new DPolyMesh();
            foreach (Vector3d p in new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0.3), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0.3) })
                m.AppendVertex(p);
            m.AppendQuad(0, 1, 2, 3);
            m.AppendQuad(0, 3, 2, 1);
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(4, t.TriangleCount);
            Assert.True(t.IsClosed());
            // the first quad is cut as ever, from its vertex 0 (the diagonal 0-2); the second may not use it again: the diagonal 1-3
            Assert.NotEqual(-1, t.FindEdge(0, 2));
            Assert.NotEqual(-1, t.FindEdge(1, 3));
        }

        [Fact]
        public void ToDMesh3_ChordIsAnEdgeOfAFaceThatTraversesItTheOtherWayRound_IsAvoided()
        {
            // the quad (p,a,q,b)'s first ear cuts the chord p-q, from prev = p to next = q; the triangle (q,p,r) has that edge
            // as q -> p, so a key that depends on the order of the two vertices misses it, and the chord would get three triangles
            // (an open mesh: the triangle on the other side of p-q is not part of this test, the count of triangles on the edge is)
            var m = new DPolyMesh();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0), new Vector3d(-1, -1, 0.5) })
                m.AppendVertex(v);          // p = 0, a = 1, q = 2, b = 3, r = 4
            m.AppendFace(new[] { 0, 1, 2, 3 });
            m.AppendTriangle(2, 0, 4);
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(3, t.TriangleCount);
            Assert.NotEqual(-1, t.FindEdge(1, 3));     // the other diagonal
            // and with the vertex ids the other way round (the chord from the larger id to the smaller)
            var m2 = new DPolyMesh();
            foreach (Vector3d v in new[] { new Vector3d(-1, -1, 0.5), new Vector3d(0, 1, 0), new Vector3d(1, 1, 0), new Vector3d(1, 0, 0), new Vector3d(0, 0, 0) })
                m2.AppendVertex(v);         // r = 0, b = 1, q = 2, a = 3, p = 4
            m2.AppendFace(new[] { 4, 3, 2, 1 });
            m2.AppendTriangle(2, 4, 0);
            DMesh3 t2 = Triangulate(m2, out skipped);
            Assert.Empty(skipped);
            Assert.Equal(3, t2.TriangleCount);
            Assert.NotEqual(-1, t2.FindEdge(3, 1));
        }

        [Fact]
        public void ToDMesh3_TwoQuadsThatTraverseTheChordInOppositeDirections_AvoidTheCutOfTheEarlierFace()
        {
            // the same four vertices as two faces of opposite orientation, the second starting so that its first ear is the chord of the
            // first face traversed the other way round (2 -> 0, the first face cut 0 -> 2)
            var m = new DPolyMesh();
            foreach (Vector3d v in new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0.3), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0.3) })
                m.AppendVertex(v);
            m.AppendQuad(0, 1, 2, 3);
            m.AppendQuad(2, 3, 0, 1);
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(4, t.TriangleCount);
            Assert.NotEqual(-1, t.FindEdge(0, 2));
            Assert.NotEqual(-1, t.FindEdge(1, 3));
            Assert.True(t.IsClosed());
        }

        [Fact]
        public void ToDMesh3_WithoutAConflict_IsTheTriangulationOfEveryFace()
        {
            // a grid of quads, some cut into triangles: no cut is an edge, so ToDMesh3 gives the triangles of TriangulateFace, in order
            var m = new DPolyMesh();
            int n = 6;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0.1 * ((i * j) % 3)));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int v00 = j * (n + 1) + i, v10 = v00 + 1, v01 = v00 + n + 1, v11 = v01 + 1;
                    if ((i + j) % 4 == 0) { m.AppendTriangle(v00, v10, v11); m.AppendTriangle(v00, v11, v01); }
                    else m.AppendQuad(v00, v10, v11, v01);
                }
            var expected = new List<Index3i>();
            for (int f = 0; f < m.FaceCount; ++f) m.TriangulateFace(f, expected);
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(expected.Select(x => (x.a, x.b, x.c)).ToArray(), t.TriangleIndices().Select(id => t.GetTriangle(id)).Select(x => (x.a, x.b, x.c)).ToArray());
        }

        // the tetrahedron mesh with midpoints on the edges a-x and c-y: the triangles (a,c,x) and (a,y,c) become quads, the quad a
        // hexagon (a, m1, x, c, m2, y) whose opposite corners a and c are joined by an edge of the two quads. The first cut (corner m1,
        // the chord a-x) is free; the cut a-c comes later in the ring
        static DPolyMesh HexagonWhoseChordIsAnEdge()
        {
            var m = new DPolyMesh();
            Vector3d a = new Vector3d(1, 1, 1), c = new Vector3d(1, -1, -1), x = new Vector3d(-1, 1, -1), y = new Vector3d(-1, -1, 1);
            foreach (Vector3d p in new[] { a, c, x, y, 0.5 * (a + x) + new Vector3d(0.1, 0.2, 0.3), 0.5 * (c + y) + new Vector3d(-0.2, 0.1, 0.2) })
                m.AppendVertex(p);          // a = 0, c = 1, x = 2, y = 3, m1 = 4, m2 = 5
            m.AppendFace(new[] { 0, 1, 2, 4 });
            m.AppendFace(new[] { 0, 3, 5, 1 });
            m.AppendFace(new[] { 0, 4, 2, 1, 5, 3 });
            return m;
        }

        [Fact]
        public void ToDMesh3_HexagonWhoseChordIsAnEdge_StaysClosed()
        {
            DPolyMesh m = HexagonWhoseChordIsAnEdge();
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(8, t.TriangleCount);
            Assert.True(t.IsClosed());
            Assert.True(t.CheckValidity(true, FailMode.ReturnOnly));
            // by the old rule alone (every face on its own) the mesh is open: the test has something to test
            var plain = new DMesh3(false, false, false, true);
            for (int i = 0; i < m.VertexCount; ++i) plain.AppendVertex(m.GetVertex(i));
            var list = new List<Index3i>();
            for (int f = 0; f < m.FaceCount; ++f) { list.Clear(); m.TriangulateFace(f, list); foreach (Index3i tri in list) plain.AppendTriangle(tri, 0); }
            Assert.False(plain.IsClosed());
        }

        [Fact]
        public void ToDMesh3_EveryEarBlocked_IsAsBefore_TheFaceIsSkipped()
        {
            // the dart of the test above with two more triangles on its only diagonal 1-3: nothing can be done, the face is skipped as it
            // always was (documented: the rule makes a closed result likely, not certain)
            var m = new DPolyMesh();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 2, 0), new Vector3d(2, 0, 0), new Vector3d(1, 0.5, 0), new Vector3d(1, 3, 1), new Vector3d(1, 3, -1) })
                m.AppendVertex(p);
            m.AppendTriangle(1, 3, 4);
            m.AppendTriangle(3, 1, 5);
            m.AppendFace(new[] { 0, 1, 2, 3 });
            DMesh3 t = Triangulate(m, out List<int> skipped);
            Assert.Equal(new[] { 2 }, skipped.ToArray());
        }

        // a mesh without a conflict: 9 x 9 cells with jittered corners (skew and some concave quads, a quarter of the cells as two triangles)
        // and a pentagon and a hexagon of their own
        static DPolyMesh MixedMeshWithoutAConflict(Func<Vector3d, Vector3d> map = null)
        {
            map = map ?? (p => p);
            var m = new DPolyMesh();
            const int n = 9;
            Func<int, int, int, double> jit = (i, j, k) => ((((i * 73856093) ^ (j * 19349663) ^ (k * 83492791)) & 1023) / 1023.0 - 0.5);
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(map(new Vector3d(i + 0.9 * jit(i, j, 1), j + 0.9 * jit(i, j, 2), 0.7 * jit(i, j, 3))));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int v00 = j * (n + 1) + i, v10 = v00 + 1, v01 = v00 + n + 1, v11 = v01 + 1;
                    if ((i * 7 + j * 3) % 4 == 1) { m.AppendTriangle(v00, v10, v11); m.AppendTriangle(v00, v11, v01); }
                    else m.AppendQuad(v00, v10, v11, v01);
                }
            foreach (int k in new[] { 5, 6 }) {
                int b = m.VertexCount;
                for (int a = 0; a < k; ++a) {
                    double r = 1 + 0.35 * (a % 2 == 0 ? 1 : -1);
                    m.AppendVertex(map(new Vector3d(20 + k * 3 + r * Math.Cos(2 * Math.PI * a / k), r * Math.Sin(2 * Math.PI * a / k), 0.1 * a)));
                }
                m.AppendFace(Enumerable.Range(b, k).ToArray());
            }
            return m;
        }

        static ulong Hash(IEnumerable<Index3i> triangles)
        {
            ulong h = 14695981039346656037UL;
            foreach (Index3i t in triangles)
                foreach (int v in new[] { t.a, t.b, t.c }) { h ^= (uint)v; h *= 1099511628211UL; }
            return h;
        }

        [Fact]
        public void ToDMesh3_WithoutAConflict_IsBitIdenticalToTheOldTriangulation()
        {
            // the hash of the triangles (in order) as master's ToDMesh3 gave them (real DLL of master, 103 faces, 169 triangles)
            const ulong OnMaster = 6800408475257111255UL;
            DMesh3 t = Triangulate(MixedMeshWithoutAConflict(), out List<int> skipped);
            Assert.Empty(skipped);
            Assert.Equal(169, t.TriangleCount);
            Assert.Equal(OnMaster, Hash(t.TriangleIndices().Select(t.GetTriangle)));
            // and for the 2^k frames and the others: the same triangles (the rule compares coordinate differences)
            foreach (Similarity s in Similarity.All()) {
                DMesh3 ts = Triangulate(MixedMeshWithoutAConflict(p => s.Apply(p)), out List<int> sk);
                Assert.Empty(sk);
                if (s.IsExact) Assert.Equal(OnMaster, Hash(ts.TriangleIndices().Select(ts.GetTriangle)));
                else Assert.Equal(169, ts.TriangleCount);
            }
        }

        // ---- the nightly chains ----

        public static readonly string[] Chains = {
            "profile 9 0 | ExactBoolean 8969 | Smooth 128613 | QuadRemesh 916967 | QuadRemesh 389563",
            "torus 7 19 | SolidBoolean 131900 | Offset 623938 | QuadRemesh 211000",
            "torus 6 0 | SolidBoolean 402474 | QuadRemesh 713528",
        };

        public static TheoryData<string> ChainData() { var d = new TheoryData<string>(); foreach (string c in Chains) d.Add(c); return d; }

        [Theory]
        [MemberData(nameof(ChainData))]
        public void NightlyChain_StaysClosed(string chain)
        {
            PipelineFailure f = PipelineFuzzer.Run(PipelineChain.Parse(chain), new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }

        [Fact]
        public void NightlyChain_RotatedFrame_StaysClosed()
        {
            PipelineFailure f = PipelineFuzzer.Run(PipelineChain.Parse("torus 6 0 | QuadRemesh 26483"), new PipelineOptions { ForcedFrame = "rotated", ForcedStep = "QuadRemesh" });
            Assert.True(f == null, f?.ToString());
        }
    }
}
