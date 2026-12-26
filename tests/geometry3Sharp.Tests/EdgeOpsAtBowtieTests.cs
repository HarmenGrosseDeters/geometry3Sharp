using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DMesh3.CollapseEdge and SplitEdge on meshes that DMesh3 allows but a clean solid does not have: bowtie vertices, and neighbours that are
    /// turned against each other (package 14 of the bug hunt, issue 3898). The expected results come from the triangle list alone.
    /// </summary>
    public class EdgeOpsAtBowtieTests
    {
        static (int, int, int) Key(Index3i t)
        {
            int[] v = t.array;
            Array.Sort(v);
            return (v[0], v[1], v[2]);
        }

        // the triangle as it runs, starting at its smallest vertex
        static (int, int, int) Run(Index3i t)
        {
            int j = t.a < t.b && t.a < t.c ? 0 : (t.b < t.c ? 1 : 2);
            return (t[j], t[(j + 1) % 3], t[(j + 2) % 3]);
        }

        static Index3i Replace(Index3i t, int from, int to) =>
            new Index3i(t.a == from ? to : t.a, t.b == from ? to : t.b, t.c == from ? to : t.c);

        static bool Has(Index3i t, int v) => t.a == v || t.b == v || t.c == v;

        static List<Index3i> Triangles(DMesh3 m) => m.TriangleIndices().Select(m.GetTriangle).ToList();

        // edges, their triangles and the counts of the vertices agree with the triangle list
        static void CheckAdjacency(DMesh3 m)
        {
            var uses = new Dictionary<Index2i, List<int>>();
            var count = new int[m.MaxVertexID];
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
                for (int j = 0; j < 3; ++j) {
                    count[tv[j]]++;
                    var side = new Index2i(Math.Min(tv[j], tv[(j + 1) % 3]), Math.Max(tv[j], tv[(j + 1) % 3]));
                    Assert.Equal(side, m.GetEdgeV(te[j]));
                    if (uses.TryGetValue(side, out List<int> list) == false) uses[side] = list = new List<int>();
                    list.Add(t);
                }
            }
            Assert.Equal(uses.Count, m.EdgeCount);
            foreach (int e in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(e);
                Assert.Equal(uses[m.GetEdgeV(e)].OrderBy(t => t), new[] { et.a, et.b }.Where(t => t != DMesh3.InvalidID).OrderBy(t => t));
            }
            foreach (int v in m.VertexIndices()) {
                Assert.Equal(count[v] + 1, m.VerticesRefCounts.refCount(v));
                Assert.Equal(uses.Keys.Count(k => k.a == v || k.b == v), m.VtxEdgesItr(v).Distinct().Count());
            }
        }

        // up to n triangles on few vertices: closed pieces, bowties, open rims and turned neighbours all appear
        static DMesh3 RandomMesh(Random rand, int vertices, int n)
        {
            var m = new DMesh3(false, false, false, true);
            for (int i = 0; i < vertices; ++i)
                m.AppendVertex(new Vector3d(rand.NextDouble(), rand.NextDouble(), rand.NextDouble()));
            var keys = new HashSet<(int, int, int)>();
            for (int i = 0; i < n; ++i) {
                var t = new Index3i(rand.Next(vertices), rand.Next(vertices), rand.Next(vertices));
                if (t.a != t.b && t.b != t.c && t.c != t.a && keys.Contains(Key(t)) == false && m.AppendTriangle(t, i) >= 0)
                    keys.Add(Key(t));
            }
            return m;
        }

        // two tetrahedra with the common vertex 0; the one on the vertices 1, 2, 3 has edges of about this size
        static DMesh3 TwoTetrahedra(double size)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            foreach (double s in new[] { size, -1.0 })
                foreach (Vector3d axis in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ })
                    m.AppendVertex(s * axis);
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(0, 3, 2); m.AppendTriangle(1, 2, 3);
            m.AppendTriangle(0, 4, 5); m.AppendTriangle(0, 6, 4); m.AppendTriangle(0, 5, 6); m.AppendTriangle(4, 6, 5);
            return m;
        }

        // ---- CollapseEdge ----

        [Fact]
        public void CollapseEdge_OfATetrahedronAtABowtie_IsRefusedInBothDirections()
        {
            DMesh3 m = TwoTetrahedra(1);
            foreach (int e in m.EdgeIndices().ToArray()) {
                Index2i ev = m.GetEdgeV(e);
                foreach (var (keep, remove) in new[] { (ev.a, ev.b), (ev.b, ev.a) }) {
                    var before = Triangles(m);
                    Assert.Equal(MeshResult.Failed_CollapseTetrahedron, m.CollapseEdge(keep, remove, out _));
                    Assert.False(Reducer.MeshAcceptsCollapse(m, keep, remove));
                    Assert.Equal(before, Triangles(m));
                }
            }
        }

        // Every edge of many random meshes, both directions. A collapse is refused as that of a tetrahedron exactly where the four triangles
        // are there; one that is made gives the triangle list with the vertex replaced, and no triangle twice.
        [Fact]
        public void CollapseEdge_OnRandomMeshes_FollowsTheTriangleList()
        {
            var rand = new Random(14);
            int made = 0, tetrahedra = 0, atBowtie = 0;
            for (int k = 0; k < 1500; ++k) {
                DMesh3 m = RandomMesh(rand, 5 + k % 4, 10 + rand.Next(200));
                List<Index3i> triangles = Triangles(m);
                var keys = new HashSet<(int, int, int)>(triangles.Select(Key));
                foreach (int e in m.EdgeIndices().ToArray()) {
                    Index2i ev = m.GetEdgeV(e), et = m.GetEdgeT(e);
                    foreach (var (keep, remove) in new[] { (ev.a, ev.b), (ev.b, ev.a) }) {
                        var copy = new DMesh3(m);
                        MeshResult result = copy.CollapseEdge(keep, remove, out _);
                        Assert.Equal(result == MeshResult.Ok, Reducer.MeshAcceptsCollapse(m, keep, remove));
                        if (result == MeshResult.Failed_CollapseTetrahedron) {
                            int c = IndexUtil.find_tri_other_vtx(keep, remove, m.GetTriangle(et.a)), d = IndexUtil.find_tri_other_vtx(keep, remove, m.GetTriangle(et.b));
                            Assert.Contains(Key(new Index3i(keep, c, d)), keys);
                            Assert.Contains(Key(new Index3i(remove, c, d)), keys);
                            tetrahedra++;
                            if (triangles.Count(t => Has(t, remove)) > 3) atBowtie++;
                        }
                        if (result != MeshResult.Ok) {
                            Assert.Equal(triangles, Triangles(copy));
                            continue;
                        }
                        made++;
                        var expected = triangles.Where(t => (Has(t, keep) && Has(t, remove)) == false).Select(t => Replace(t, remove, keep)).ToList();
                        Assert.Equal(expected.Select(Run).OrderBy(x => x), Triangles(copy).Select(Run).OrderBy(x => x));
                        Assert.Equal(expected.Count, expected.Select(Key).Distinct().Count());
                        CheckAdjacency(copy);
                    }
                }
            }
            Assert.True(made > 1000 && tetrahedra > 100 && atBowtie > 20, made + " " + tetrahedra + " " + atBowtie);
        }

        // MeshAutoRepair collapses short edges: a tiny tetrahedron at a vertex of a body must not become two triangles on top of each other
        [Theory]
        [InlineData(1e-7)]
        [InlineData(1e-8)]
        public void MeshAutoRepair_OfATinyTetrahedronAtAVertex_LeavesNoDoubledTriangle(double size)
        {
            for (int turn = 0; turn < 8; ++turn) {
                DMesh3 m = TwoTetrahedra(size);
                MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 45 * turn));
                var repair = new MeshAutoRepair(m);
                Assert.True(repair.Apply());
                Assert.True(repair.Mesh.IsClosed());
                Assert.Equal(repair.Mesh.TriangleCount, Triangles(repair.Mesh).Select(Key).Distinct().Count());
                Assert.Equal(1.0 / 6, MeshMeasurements.VolumeArea(repair.Mesh, repair.Mesh.TriangleIndices(), repair.Mesh.GetVertex).x, 1e-12);
            }
        }

        // ---- SplitEdge ----

        // every edge of random meshes: each triangle at the edge becomes its two halves, which run as it did
        [Fact]
        public void SplitEdge_OnRandomMeshes_KeepsTheWayEachTriangleRuns()
        {
            var rand = new Random(15);
            int turned = 0;
            for (int k = 0; k < 600; ++k) {
                DMesh3 m = RandomMesh(rand, 5 + k % 4, 5 + rand.Next(100));
                List<Index3i> triangles = Triangles(m);
                foreach (int e in m.EdgeIndices().ToArray()) {
                    Index2i ev = m.GetEdgeV(e);
                    var copy = new DMesh3(m);
                    Index2i et = m.GetEdgeT(e);
                    bool interior = et.b != DMesh3.InvalidID;
                    if (interior && Key(m.GetTriangle(et.a)) == Key(m.GetTriangle(et.b)))
                        continue;
                    double at = 0.1 + 0.8 * rand.NextDouble();
                    Assert.Equal(MeshResult.Ok, copy.SplitEdge(e, out DMesh3.EdgeSplitInfo split, at));
                    var expected = new List<Index3i>();
                    foreach (Index3i t in triangles) {
                        if (Has(t, ev.a) && Has(t, ev.b)) {
                            expected.Add(Replace(t, ev.a, split.vNew));
                            expected.Add(Replace(t, ev.b, split.vNew));
                        } else {
                            expected.Add(t);
                        }
                    }
                    Assert.Equal(expected.Select(Run).OrderBy(x => x), Triangles(copy).Select(Run).OrderBy(x => x));
                    CheckAdjacency(copy);
                    Assert.Equal(m.GetTriangleGroup(et.a), copy.GetTriangleGroup(split.eNewT2));
                    if (interior) {
                        Assert.Equal(m.GetTriangleGroup(et.b), copy.GetTriangleGroup(split.eNewT3));
                        Index3i ta = m.GetTriangle(et.a), tb = m.GetTriangle(et.b);
                        if (IndexUtil.is_ordered(ev.a, ev.b, ref ta) == IndexUtil.is_ordered(ev.a, ev.b, ref tb)) turned++;
                    }
                }
            }
            Assert.True(turned > 500, turned.ToString());
        }

        // a plane cut splits the edges that it crosses: the part of a turned triangle that stays is turned as a whole
        [Fact]
        public void MeshPlaneCut_ThroughATurnedTriangle_KeepsItTurned()
        {
            const int n = 5;
            var grid = new DMesh3();
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x)
                    grid.AppendVertex(new Vector3d(x, y, 0));
            for (int y = 0; y + 1 < n; ++y) {
                for (int x = 0; x + 1 < n; ++x) {
                    int a = y * n + x;
                    grid.AppendTriangle(a, a + 1, a + n + 1);
                    grid.AppendTriangle(a, a + n + 1, a + n);
                }
            }
            foreach (int tid in grid.TriangleIndices().ToArray()) {
                var m = new DMesh3(grid);
                m.ReverseTriOrientation(tid);
                var cut = new MeshPlaneCut(m, new Vector3d(1.7, 0, 0), new Vector3d(1, 0.1, 0).Normalized);
                Assert.True(cut.Cut());
                // the area of the turned triangle on the side that is kept, by clipping it
                Vector3d a = grid.GetTriVertex(tid, 0), b = grid.GetTriVertex(tid, 1), c = grid.GetTriVertex(tid, 2);
                var clipped = new List<Vector3d>();
                var corners = new[] { a, b, c };
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = corners[j], q = corners[(j + 1) % 3];
                    double dp = (p - cut.PlaneOrigin).Dot(cut.PlaneNormal), dq = (q - cut.PlaneOrigin).Dot(cut.PlaneNormal);
                    if (dp <= 0) clipped.Add(p);
                    if (dp * dq < 0) clipped.Add(p + dp / (dp - dq) * (q - p));
                }
                double kept = 0;
                for (int j = 1; j + 1 < clipped.Count; ++j)
                    kept += 0.5 * (clipped[j] - clipped[0]).Cross(clipped[j + 1] - clipped[0]).z;
                double down = m.TriangleIndices().Where(t => m.GetTriNormal(t).z < 0).Sum(t => m.GetTriArea(t));
                Assert.Equal(kept, down, 1e-9);
            }
        }
    }
}
