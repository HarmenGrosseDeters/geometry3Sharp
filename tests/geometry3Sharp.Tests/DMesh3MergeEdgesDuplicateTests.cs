using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3288: MergeEdges returned Ok and left two edges between the same vertices
    public class DMesh3MergeEdgesDuplicateTests
    {
        // the edges a-b and c-d of two triangles; b and d are both corners of two more triangles each, and share the neighbours x and y over boundary edges
        internal static DMesh3 SharedNeighbours(double scale, bool atFirstEnd, bool withX = true)
        {
            var m = new DMesh3();
            foreach (var p in new (double, double, double)[] { (0, 0, 0), (1, 0, 0), (0, 0, .1), (1, 0, .1), (.5, 1, 0), (.5, -1, 0), (2, -1, 0), (2, 1, 0), (2, 0, 1), (2, 0, -1) })
                m.AppendVertex(new Vector3d(p.Item1, p.Item2, p.Item3) * scale);
            int a = 0, b = 1, c = 2, d = 3, p4 = 4, q = 5, x = 6, y = 7, z1 = 8, z2 = 9;
            // the same mesh with the orientation of every triangle reversed has the shared neighbours at the first end of the merged edge
            void Tri(int i, int j, int k) { if (atFirstEnd) m.AppendTriangle(i, k, j); else m.AppendTriangle(i, j, k); }
            Tri(a, b, p4); Tri(d, c, q);
            if (withX) Tri(b, x, z1);
            Tri(b, z1, y); Tri(d, y, z2);
            if (withX) Tri(d, z2, x);
            return m;
        }

        internal static void NoDuplicateEdge(DMesh3 m)
        {
            Assert.Equal(m.EdgeCount, m.EdgeIndices().Select(e => m.GetEdgeV(e)).Distinct().Count());
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void TwoSharedBoundaryNeighbours_LeaveNoDuplicateEdge(bool atFirstEnd)
        {
            foreach (int k in new[] { 0, -300, 10, 300 }) {
                DMesh3 m = SharedNeighbours(Math.Pow(2, k), atFirstEnd);
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
                int edges = m.EdgeCount;
                Assert.Equal(MeshResult.Ok, m.MergeEdges(m.FindEdge(0, 1), m.FindEdge(2, 3), out _));
                NoDuplicateEdge(m);
                Assert.Equal(edges - 3, m.EdgeCount);
                Assert.False(m.IsBoundaryEdge(m.FindEdge(1, 6)));
                Assert.False(m.IsBoundaryEdge(m.FindEdge(1, 7)));
            }
        }

        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void EdgeAcrossTheTwoEdges_IsRefused(bool ad)
        {
            // a = 0, b = 1, c = 2, d = 3, and an edge a-d or b-c: it would be a second edge a-b, with a third triangle
            var m = new DMesh3();
            foreach (var p in new (double, double, double)[] { (0, 0, 0), (1, 0, 0), (0, 0, .1), (1, 0, .1), (.5, 1, 0), (.5, -1, 0), (.5, 0, 2) })
                m.AppendVertex(new Vector3d(p.Item1, p.Item2, p.Item3));
            m.AppendTriangle(0, 1, 4); m.AppendTriangle(3, 2, 5);
            if (ad) m.AppendTriangle(0, 3, 6); else m.AppendTriangle(1, 2, 6);
            var before = new DMesh3(m);
            Assert.Equal(MeshResult.Failed_InvalidNeighbourhood, m.MergeEdges(m.FindEdge(0, 1), m.FindEdge(2, 3), out _));
            Unchanged(before, m);
        }

        static void Unchanged(DMesh3 before, DMesh3 m)
        {
            Assert.Equal(before.VertexIndices(), m.VertexIndices());
            Assert.Equal(before.TriangleIndices().Select(t => (t, before.GetTriangle(t), before.GetTriEdges(t))), m.TriangleIndices().Select(t => (t, m.GetTriangle(t), m.GetTriEdges(t))));
            Assert.Equal(before.EdgeIndices().Select(e => (e, before.GetEdge(e))), m.EdgeIndices().Select(e => (e, m.GetEdge(e))));
        }

        // every pair of boundary edges of small random meshes with many open edges and bowties, against the triangle list with the vertices replaced:
        // a merge is done exactly if no triangle collapses and no edge gets a third triangle, and the result is then the mesh of that list
        [Fact]
        public void AllPairs_OfRandomMeshes_AgreeWithTheTriangleList()
        {
            int merged = 0, refused = 0, severalPairs = 0;
            for (int seed = 0; seed < 150; ++seed) {
                DMesh3 m = RandomMesh(new Random(seed));
                List<int> boundary = m.BoundaryEdgeIndices().ToList();
                foreach (int keep in boundary) foreach (int discard in boundary) {
                    if (keep == discard) continue;
                    var r = new DMesh3(m);
                    MeshResult result = r.MergeEdges(keep, discard, out _);
                    if (result == MeshResult.Failed_SameOrientation) { Unchanged(m, r); continue; }
                    // the vertices that belong together: the edges run in opposite directions in their triangles
                    Index2i ab = Oriented(m, keep), dc = Oriented(m, discard);
                    Index3i Map(int t) { Index3i v = m.GetTriangle(t); for (int j = 0; j < 3; ++j) v[j] = v[j] == dc.b ? ab.a : v[j] == dc.a ? ab.b : v[j]; return v; }
                    List<Index3i> list = m.TriangleIndices().Select(Map).ToList();
                    var count = new Dictionary<(int, int), int>();
                    foreach (Index3i v in list) for (int j = 0; j < 3; ++j) {
                        var key = (Math.Min(v[j], v[(j + 1) % 3]), Math.Max(v[j], v[(j + 1) % 3]));
                        count[key] = count.TryGetValue(key, out int n) ? n + 1 : 1;
                    }
                    bool possible = count.Values.All(n => n <= 2) && list.All(v => v.a != v.b && v.b != v.c && v.c != v.a);
                    Assert.True(possible == (result == MeshResult.Ok), $"seed {seed}, edges {keep} {discard}: {result}");
                    if (!possible) { Assert.Equal(MeshResult.Failed_InvalidNeighbourhood, result); Unchanged(m, r); refused++; continue; }
                    merged++;
                    if (r.EdgeCount < m.EdgeCount - 3) severalPairs++;       // (the merged edge, and at most one more at each end before #3288)
                    Assert.Equal(list, r.TriangleIndices().Select(t => r.GetTriangle(t)));
                    Assert.Equal(count.Keys.OrderBy(k => k), r.EdgeIndices().Select(e => (r.GetEdgeV(e).a, r.GetEdgeV(e).b)).OrderBy(k => k));
                    foreach (int e in r.EdgeIndices()) {
                        Assert.Equal(count[(r.GetEdgeV(e).a, r.GetEdgeV(e).b)], r.IsBoundaryEdge(e) ? 1 : 2);
                        foreach (int t in new[] { r.GetEdgeT(e).a, r.GetEdgeT(e).b }) if (t >= 0) Assert.Contains(e, r.GetTriEdges(t).array);
                    }
                    foreach (int v in r.VertexIndices()) Assert.Equal(count.Keys.Count(k => k.Item1 == v || k.Item2 == v), r.GetVtxEdgeCount(v));
                }
            }
            Assert.True(merged > 500 && refused > 500 && severalPairs > 5, $"{merged} {refused} {severalPairs}");
        }

        static Index2i Oriented(DMesh3 m, int e)
        {
            Index2i v = m.GetEdgeV(e); int a = v.a, b = v.b;
            IndexUtil.orient_tri_edge(ref a, ref b, m.GetTriangle(m.GetEdgeT(e).a));
            return new Index2i(a, b);
        }

        static DMesh3 RandomMesh(Random q)
        {
            int np = 4 + q.Next(5);
            Vector3d[] pos = Enumerable.Range(0, np).Select(_ => new Vector3d(q.NextDouble(), q.NextDouble(), q.NextDouble())).ToArray();
            var ids = pos.Select(_ => new List<int>()).ToArray();
            var m = new DMesh3();
            for (int i = 2 + q.Next(9); i > 0; --i) {
                int[] c = { q.Next(np), q.Next(np), q.Next(np) };
                if (c.Distinct().Count() < 3) continue;
                int[] t = c.Select(p => {
                    if (ids[p].Count == 0 || (ids[p].Count < 3 && q.Next(4) == 0)) ids[p].Add(m.AppendVertex(pos[p]));
                    return ids[p][q.Next(ids[p].Count)];
                }).ToArray();
                m.AppendTriangle(t[0], t[1], t[2]);     // (refused if an edge has two triangles already)
            }
            foreach (int v in m.VertexIndices().ToList()) if (m.GetVtxEdgeCount(v) == 0) m.RemoveVertex(v);
            return m;
        }
    }
}
