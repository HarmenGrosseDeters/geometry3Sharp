using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Edits of DGraph2/DGraph3 keep the rest of the graph and its data, and curves taken from a graph follow the direction the caller asks for (#3898).
    /// </summary>
    public class GraphEditAndCurvesTests
    {
        static readonly Vector3f Red = new Vector3f(1, 0, 0), Blue = new Vector3f(0, 0, 1);

        static DGraph Path(bool is3d, int n)
        {
            DGraph2 g2 = new DGraph2(); DGraph3 g3 = new DGraph3();
            for (int i = 0; i < n; ++i) {
                if (is3d) g3.AppendVertex(new Vector3d(i, 0, 0)); else g2.AppendVertex(new Vector2d(i, 0));
            }
            DGraph g = is3d ? (DGraph)g3 : g2;
            for (int i = 0; i + 1 < n; ++i) g.AppendEdge(i, i + 1, i);
            return g;
        }

        static void Check(DGraph g)
        {
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly));
        }

        // ------------------------------------------------------------------ edges and vertices

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void VertexWithItself_IsNoEdge(bool is3d)
        {
            DGraph g = Path(is3d, 3);
            for (int v = 0; v < 3; ++v) {
                Assert.Equal(DGraph.InvalidID, g.FindEdge(v, v));
                Assert.Equal(MeshResult.Failed_NotAnEdge, g.CollapseEdge(v, v, out DGraph.EdgeCollapseInfo _));
                Assert.Equal(MeshResult.Failed_NotAnEdge, g.SplitEdge(v, v, out DGraph.EdgeSplitInfo _));
            }
            Assert.Equal((3, 2), (g.VertexCount, g.EdgeCount));
            Assert.Equal(0, g.FindEdge(0, 1));
            Assert.Equal(0, g.FindEdge(1, 0));
            Check(g);
        }

        // bRemoveIsolatedVertices is about the neighbours: the vertex itself is gone when RemoveVertex returns Ok.
        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void RemoveVertex_RemovesIt_AndNeighboursOnlyOnRequest(bool is3d, bool removeIsolated)
        {
            DGraph g = Path(is3d, 4); // 0-1-2-3
            int stamp = g.Timestamp;
            Assert.Equal(MeshResult.Ok, g.RemoveVertex(1, removeIsolated));
            Assert.False(g.IsVertex(1));
            Assert.Equal(!removeIsolated, g.IsVertex(0)); // it had no other edge
            Assert.True(g.IsVertex(2) && g.IsVertex(3));
            Assert.Equal(1, g.EdgeCount);
            Assert.NotEqual(stamp, g.Timestamp);
            Check(g);

            Assert.Equal(MeshResult.Failed_NotAVertex, g.RemoveVertex(1, removeIsolated));
            Assert.Equal(MeshResult.Failed_NotAVertex, g.RemoveVertex(-1, removeIsolated));
            Assert.Equal(MeshResult.Failed_NotAVertex, g.RemoveVertex(99, removeIsolated));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RemoveVertex_WithoutEdges(bool removeIsolated)
        {
            var g = new DGraph3();
            int a = g.AppendVertex(Vector3d.Zero), b = g.AppendVertex(Vector3d.AxisX);
            int stamp = g.Timestamp;
            Assert.Equal(MeshResult.Ok, g.RemoveVertex(a, removeIsolated));
            Assert.False(g.IsVertex(a));
            Assert.Equal(1, g.VertexCount);
            Assert.NotEqual(stamp, g.Timestamp);
            Check(g);
            // the id is free again and the new vertex has no edges of the old one
            int c = g.AppendVertex(Vector3d.AxisY);
            Assert.Equal(0, g.GetVtxEdgeCount(c));
            Assert.NotEqual(DGraph.InvalidID, g.AppendEdge(b, c));
            Check(g);
        }

        // Random edits against a plain model of the graph.
        [Fact]
        public void RandomEdits_MatchAModel()
        {
            for (int seed = 0; seed < 20; ++seed) {
                var rnd = new Random(seed);
                var g = new DGraph2();
                var V = new HashSet<int>(); var E = new HashSet<(int, int)>();
                for (int op = 0; op < 300; ++op) {
                    int[] vs = V.OrderBy(v => v).ToArray();
                    int k = rnd.Next(4);
                    if (vs.Length < 3 || k == 0) {
                        V.Add(g.AppendVertex(new Vector2d(op, 0)));
                    } else if (k <= 2) {
                        int a = vs[rnd.Next(vs.Length)], b = vs[rnd.Next(vs.Length)];
                        if (g.AppendEdge(a, b) != DGraph.InvalidID) E.Add((Math.Min(a, b), Math.Max(a, b)));
                    } else {
                        int a = vs[rnd.Next(vs.Length)];
                        bool isolated = rnd.Next(2) == 0;
                        List<int> nbrs = E.Where(e => e.Item1 == a || e.Item2 == a).Select(e => e.Item1 == a ? e.Item2 : e.Item1).ToList();
                        Assert.Equal(MeshResult.Ok, g.RemoveVertex(a, isolated));
                        E.RemoveWhere(e => e.Item1 == a || e.Item2 == a);
                        V.Remove(a);
                        if (isolated) V.ExceptWith(nbrs.Where(n => !E.Any(e => e.Item1 == n || e.Item2 == n)));
                    }
                    Assert.True(V.SetEquals(g.VertexIndices()), $"seed {seed}, step {op}: vertices");
                    Assert.True(E.SetEquals(g.Edges().Select(e => (Math.Min(e.a, e.b), Math.Max(e.a, e.b)))), $"seed {seed}, step {op}: edges");
                }
                Check(g);
            }
        }

        // ------------------------------------------------------------------ copies

        [Fact]
        public void Copy_KeepsColorsAndGroups()
        {
            var g = new DGraph2(); g.EnableVertexColors(Vector3f.One);
            var h = new DGraph3(); h.EnableVertexColors(Vector3f.One);
            for (int i = 0; i < 3; ++i) {
                g.AppendVertex(new Vector2d(i, 1), i == 1 ? Red : Blue);
                h.AppendVertex(new Vector3d(i, 1, 2), i == 1 ? Red : Blue);
            }
            g.AppendEdge(1, 2, 7); h.AppendEdge(1, 2, 7);
            g.RemoveVertex(0, false); h.RemoveVertex(0, false); // the copy has other ids
            var g2 = new DGraph2(g); var h2 = new DGraph3(h);
            Assert.True(g2.HasVertexColors && h2.HasVertexColors);
            for (int i = 0; i < 2; ++i) {
                Assert.Equal((g.GetVertex(i + 1), g.GetVertexColor(i + 1)), (g2.GetVertex(i), g2.GetVertexColor(i)));
                Assert.Equal((h.GetVertex(i + 1), h.GetVertexColor(i + 1)), (h2.GetVertex(i), h2.GetVertexColor(i)));
            }
            Assert.Equal((7, 7), (g2.GetEdgeGroup(0), h2.GetEdgeGroup(0)));
            Assert.False(new DGraph2(new DGraph2()).HasVertexColors);
            Assert.False(new DGraph3(new DGraph3()).HasVertexColors);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void AppendGraph_KeepsColors_IfTheTargetHasThem(bool sourceColors, bool targetColors)
        {
            var g = new DGraph2(); var into = new DGraph2();
            var h = new DGraph3(); var into3 = new DGraph3();
            if (sourceColors) { g.EnableVertexColors(Vector3f.One); h.EnableVertexColors(Vector3f.One); }
            if (targetColors) { into.EnableVertexColors(Vector3f.One); into3.EnableVertexColors(Vector3f.One); }
            g.AppendVertex(new Vector2d(1, 2), Red); h.AppendVertex(new Vector3d(1, 2, 3), Red);
            into.AppendVertex(Vector2d.Zero, Blue); into3.AppendVertex(Vector3d.Zero, Blue);
            into.AppendGraph(g); into3.AppendGraph(h);
            Assert.Equal((targetColors, targetColors), (into.HasVertexColors, into3.HasVertexColors));
            if (targetColors) {
                Vector3f expected = sourceColors ? Red : Vector3f.One;
                Assert.Equal((Blue, expected), (into.GetVertexColor(0), into.GetVertexColor(1)));
                Assert.Equal((Blue, expected), (into3.GetVertexColor(0), into3.GetVertexColor(1)));
            }
        }

        // ------------------------------------------------------------------ junctions

        // Star of n edges, each with its own group; every second arm goes on to a second edge.
        static DGraph2 Star2(int n, Similarity s, out int center)
        {
            var g = new DGraph2(); g.EnableVertexColors(Vector3f.One);
            center = g.AppendVertex(s.Apply2d(Vector2d.Zero), Red);
            for (int k = 0; k < n; ++k) {
                Vector2d d = new Vector2d(Math.Cos(k * 2.1), Math.Sin(k * 2.1));
                int a = g.AppendVertex(s.Apply2d(d), Blue);
                g.AppendEdge(center, a, k);
                if (k % 2 == 1) g.AppendEdge(a, g.AppendVertex(s.Apply2d(2 * d), Blue), k);
            }
            return g;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void DisconnectJunction_KeepsEveryEdge_AllSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (double shrink in new[] { 1.0, 0.75 }) {
                DGraph2 g = Star2(5, s, out int c);
                DGraph2Util.DisconnectJunction(g, c, shrink);
                Check(g);
                Assert.Equal((7, 12), (g.EdgeCount, g.VertexCount)); // 5 arms and 2 further edges; 7 old vertices without the center, 5 new ones
                for (int k = 0; k < 5; ++k) {
                    int[] arm = g.EdgeIndices().Where(e => g.GetEdgeGroup(e) == k).ToArray();
                    Assert.Equal(1 + k % 2, arm.Length);
                    Vector2d end = s.Apply2d((1 - shrink) * new Vector2d(Math.Cos(k * 2.1), Math.Sin(k * 2.1)));
                    int[] ends = arm.SelectMany(e => new[] { g.GetEdgeV(e).a, g.GetEdgeV(e).b }).Where(v => g.GetVertexColor(v) == Red).ToArray();
                    int v0 = Assert.Single(ends); // the new end has the color of the junction
                    Assert.True(g.GetVertex(v0).Distance(end) <= (s.IsExact ? 1e-15 : 64 * s.Resolution(4)) * s.Scale, $"{g.GetVertex(v0)}, expected {end}");
                    Assert.Equal(1, g.GetVtxEdgeCount(v0));
                }
            }
        }

        [Fact]
        public void DisconnectJunction3_KeepsLeavesGroupsAndColors()
        {
            var g = new DGraph3(); g.EnableVertexColors(Vector3f.One);
            int c = g.AppendVertex(Vector3d.Zero, Red);
            Vector3d[] dirs = { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
            for (int k = 0; k < 3; ++k) g.AppendEdge(c, g.AppendVertex(dirs[k], Blue), k);
            DGraph3Util.DisconnectJunction(g, c, 0.75);
            Check(g);
            Assert.Equal((6, 3), (g.VertexCount, g.EdgeCount));
            foreach (int e in g.EdgeIndices()) {
                Index2i ev = g.GetEdgeV(e);
                int near = g.GetVertexColor(ev.a) == Red ? ev.a : ev.b, far = ev.a + ev.b - near;
                Assert.Equal((Red, Blue), (g.GetVertexColor(near), g.GetVertexColor(far)));
                Assert.Equal((0.25 * dirs[g.GetEdgeGroup(e)], dirs[g.GetEdgeGroup(e)]), (g.GetVertex(near), g.GetVertex(far)));
            }
        }

        // The two edges in line stay connected; the others end just before the junction, also those that lead to a leaf.
        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void DisconnectJunctions_KeepsEveryEdge_AllSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            var g = new DGraph2(); g.EnableVertexColors(Vector3f.One);
            int c = g.AppendVertex(s.Apply2d(Vector2d.Zero), Red);
            Vector2d[] dirs = { new Vector2d(1, 0), new Vector2d(0, 1), new Vector2d(-1, 0) };
            for (int k = 0; k < 3; ++k) g.AppendEdge(c, g.AppendVertex(s.Apply2d(dirs[k]), Blue), k);
            DGraph2Util.DisconnectJunctions(g);
            Check(g);
            Assert.Equal((5, 3), (g.VertexCount, g.EdgeCount));
            Assert.Equal(new[] { 0, 2 }, g.GetVtxEdges(c).Select(e => g.GetEdgeGroup(e)).OrderBy(x => x));
            int loose = g.EdgeIndices().Single(e => g.GetEdgeGroup(e) == 1);
            Index2i ev = g.GetEdgeV(loose);
            int end = g.GetVertexColor(ev.a) == Red ? ev.a : ev.b;
            Assert.Equal(Red, g.GetVertexColor(end));
            Assert.True(g.GetVertex(end).Distance(s.Apply2d(new Vector2d(0, 0.01))) <= (s.IsExact ? 1e-15 : 64 * s.Resolution(4)) * s.Scale);
        }

        [Fact]
        public void SortedVtxEdges_IsCounterClockwise()
        {
            var g = new DGraph2();
            int c = g.AppendVertex(Vector2d.Zero);
            var angle = new Dictionary<int, double>();
            foreach (double deg in new[] { 200.0, 10, 350, 95, 180.5 })
                angle[g.AppendEdge(c, g.AppendVertex(new Vector2d(Math.Cos(deg * MathUtil.Deg2Rad), Math.Sin(deg * MathUtil.Deg2Rad))))] = deg;
            Assert.Equal(new[] { 10, 95, 180.5, 200, 350 }, g.SortedVtxEdges(c).Select(e => angle[e]));
        }

        // ------------------------------------------------------------------ curves from a graph

        // The wanted direction of an edge is stored as its group: 1 if it runs from the higher to the lower vertex of GetEdgeV.
        static DGraph3 Directed(int nv, IEnumerable<Index2i> edges, Func<int, Vector3d> position, Random rnd)
        {
            var g = new DGraph3();
            int[] slot = Enumerable.Range(0, nv).OrderBy(_ => rnd.Next()).ToArray(); // slot[i]: which point the i-th vertex is
            var id = new int[nv];
            foreach (int i in slot) id[i] = g.AppendVertex(position(i));
            foreach (Index2i e in edges.OrderBy(_ => rnd.Next())) {
                int eid = g.AppendEdge(id[e.a], id[e.b], 0);
                g.SetEdgeGroup(eid, g.GetEdgeV(eid).a == id[e.a] ? 0 : 1);
            }
            return g;
        }

        static void CheckCurves(DGraph3 g, int paths, int loops)
        {
            DGraph3Util.Curves c = DGraph3Util.ExtractCurves(g, true, e => g.GetEdgeGroup(e) == 1);
            Assert.Equal((paths, loops), (c.Paths.Count, c.Loops.Count));
            var seen = new List<int>();
            foreach (bool loop in new[] { false, true }) {
                List<DCurve3> curves = loop ? c.Loops : c.Paths;
                List<List<int>> edges = loop ? c.LoopEdges : c.PathEdges;
                for (int k = 0; k < curves.Count; ++k) {
                    Vector3d[] v = curves[k].Vertices.ToArray();
                    Assert.Equal(loop, curves[k].Closed);
                    Assert.Equal(loop ? v.Length : v.Length - 1, edges[k].Count);
                    for (int i = 0; i < edges[k].Count; ++i) { // edge i runs from point i to the next one, in its own direction
                        Index2i ev = g.GetEdgeV(edges[k][i]);
                        if (g.GetEdgeGroup(edges[k][i]) == 1) ev = new Index2i(ev.b, ev.a);
                        Assert.Equal((v[i], v[(i + 1) % v.Length]), (g.GetVertex(ev.a), g.GetVertex(ev.b)));
                    }
                    seen.AddRange(edges[k]);
                }
            }
            Assert.Equal(g.EdgeIndices().OrderBy(e => e), seen.OrderBy(e => e));
        }

        static IEnumerable<Index2i> Chain(params int[] v)
        {
            for (int i = 0; i + 1 < v.Length; ++i) yield return new Index2i(v[i], v[i + 1]);
        }

        [Fact]
        public void ExtractCurves_FollowTheWantedDirection()
        {
            Func<int, Vector3d> at = i => new Vector3d(i, i * i, 1.0 / (1 + i));
            for (int seed = 0; seed < 40; ++seed) {
                var rnd = new Random(seed);
                CheckCurves(Directed(2, Chain(0, 1), at, rnd), 1, 0);
                CheckCurves(Directed(5, Chain(0, 1, 2, 3, 4), at, rnd), 1, 0);
                CheckCurves(Directed(5, Chain(0, 1, 2, 3, 4, 0), at, rnd), 0, 1);
                // three paths between two junctions, one of them a single edge
                CheckCurves(Directed(5, Chain(0, 2, 3, 1).Concat(Chain(1, 4, 0)).Concat(Chain(0, 1)), at, rnd), 3, 0);
                // two loops at one junction and a tail
                CheckCurves(Directed(7, Chain(0, 1, 2, 0).Concat(Chain(0, 3, 4, 0)).Concat(Chain(5, 6, 0)), at, rnd), 1, 2);
            }
        }

        // Without a wanted direction: every edge is in one curve and matches its place there.
        [Fact]
        public void ExtractCurves_WithoutDirection_StartsAtTheFirstVertex()
        {
            var g = new DGraph3();
            for (int i = 0; i < 3; ++i) g.AppendVertex(new Vector3d(i, 0, 0));
            g.AppendEdge(2, 1); g.AppendEdge(1, 0);
            DCurve3 path = Assert.Single(DGraph3Util.ExtractCurves(g).Paths);
            Assert.Equal(new[] { 0.0, 1, 2 }, path.Vertices.Select(v => v.x));
        }

        static DMesh3 Grid(int n, Similarity s, Random rnd)
        {
            var mesh = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    mesh.AppendVertex(s.Apply(new Vector3d(-1 + 2.0 * i / (n - 1), -1 + 2.0 * j / (n - 1), 0)));
            var tris = new List<Index3i>();
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    int v = j * n + i;
                    tris.Add(new Index3i(v, v + 1, v + n + 1)); tris.Add(new Index3i(v, v + n + 1, v + n));
                }
            foreach (Index3i t in tris.OrderBy(_ => rnd.Next()).ToArray())
                mesh.AppendTriangle(t);
            return mesh;
        }

        // On a flat, oriented mesh every edge of a level line has the larger values on its right, seen from above: on lines between the vertices,
        // through vertices, and along mesh edges, open and closed.
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void IsoCurves_HaveTheLargerValuesOnTheRight_AllSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            const int n = 9; // vertices at multiples of 1/4
            var fields = new (string name, Func<Vector3d, double> f, int paths, int loops)[] {
                ("two lines", p => p.x * p.x - 0.31, 2, 0), ("round", p => p.x * p.x + p.y * p.y - 0.31, 0, 1),
                ("round, through vertices", p => p.x * p.x + p.y * p.y - 0.3125, 0, 1), ("slanted, through vertices", p => p.x + 0.5 * p.y, 1, 0), ("falling", p => -p.x - 0.5 * p.y, 1, 0),
                ("along edges", p => p.x - 0.25, 1, 0), ("along edges, falling", p => 0.25 - p.x, 1, 0), ("along diagonals", p => p.x - p.y, 1, 0) };
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 mesh = Grid(n, s, new Random(seed));
                foreach (bool precompute in new[] { false, true })
                    foreach (var field in fields) {
                        // the values at the vertices are those of the grid, not of the rounded positions
                        Func<Vector3d, double> f = q => { Vector3d p = s.Inverse(q); return field.f(new Vector3d(Snap(p.x), Snap(p.y), 0)); };
                        var iso = new MeshIsoCurves(mesh, f) { WantGraphEdgeInfo = true, PrecomputeVertexValues = precompute };
                        iso.Compute();
                        DGraph3Util.Curves c = DGraph3Util.ExtractCurves(iso.Graph, true, iso.ShouldReverseGraphEdge);
                        Assert.True((field.paths, field.loops) == (c.Paths.Count, c.Loops.Count), $"{field.name}: {c.Paths.Count} paths, {c.Loops.Count} loops");
                        foreach (int eid in iso.Graph.EdgeIndices()) {
                            Index2i ev = iso.Graph.GetEdgeV(eid);
                            if (iso.ShouldReverseGraphEdge(eid)) ev = new Index2i(ev.b, ev.a);
                            CheckRight(s.Inverse(iso.Graph.GetVertex(ev.a)), s.Inverse(iso.Graph.GetVertex(ev.b)), field.f, $"{field.name}, seed {seed}, edge");
                        }
                        foreach (DCurve3 curve in c.Paths.Concat(c.Loops))
                            for (int i = 0; i + 1 < curve.VertexCount; ++i)
                                CheckRight(s.Inverse(curve[i]), s.Inverse(curve[i + 1]), field.f, $"{field.name}, seed {seed}, curve");
                    }
            }
        }

        static double Snap(double x)
        {
            double r = Math.Round(4 * x) / 4;
            return Math.Abs(x - r) < 1e-6 ? r : x;
        }

        static void CheckRight(Vector3d a, Vector3d b, Func<Vector3d, double> f, string what)
        {
            Vector3d d = b - a, m = 0.5 * (a + b);
            if (d.Length < 1e-4) return; // no direction left far from the origin
            Vector3d right = 0.05 * new Vector3d(d.y, -d.x, 0).Normalized;
            Assert.True(f(m + right) > f(m - right), $"{what} from {a} to {b}");
        }

        // A flat field in a part of the mesh: its border is on the level, and only the triangle outside knows the larger side.
        [Fact]
        public void IsoCurve_AroundAFlatTriangle_TakesTheSideFromOutside()
        {
            foreach (double outside in new[] { 1.0, -1.0 })
                foreach (bool flatFirst in new[] { true, false }) {
                    var mesh = new DMesh3();
                    foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, -1, outside) }) mesh.AppendVertex(v);
                    if (flatFirst) mesh.AppendTriangle(0, 1, 2);
                    mesh.AppendTriangle(1, 0, 3);
                    if (!flatFirst) mesh.AppendTriangle(0, 1, 2);
                    var iso = new MeshIsoCurves(mesh, p => p.z) { WantGraphEdgeInfo = true };
                    iso.Compute();
                    DCurve3 path = Assert.Single(DGraph3Util.ExtractCurves(iso.Graph, false, iso.ShouldReverseGraphEdge).Paths);
                    Assert.Equal(outside > 0 ? new[] { 0.0, 1 } : new[] { 1.0, 0 }, path.Vertices.Select(v => v.x)); // the outside is below the x axis
                }
            // only the flat triangle is computed: nothing outside it is read, and the direction is that of the triangle
            foreach (int source in new[] { 0, 1, 2 }) {
                var mesh = new DMesh3();
                foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, -1, -1) }) mesh.AppendVertex(v);
                mesh.AppendTriangle(0, 1, 2); mesh.AppendTriangle(1, 0, 3);
                foreach (bool both in new[] { false, true }) {
                    var part = new MeshIsoCurves(mesh, p => p.z) { WantGraphEdgeInfo = true, PrecomputeVertexValues = source == 1 };
                    if (source == 2) part.VertexValueF = v => v < 3 || both ? mesh.GetVertex(v).z : throw new InvalidOperationException("vertex " + v);
                    part.Compute(both ? new[] { 0, 1 } : new[] { 0 });
                    DCurve3 path = Assert.Single(DGraph3Util.ExtractCurves(part.Graph, false, part.ShouldReverseGraphEdge).Paths);
                    Assert.Equal(both ? new[] { 1.0, 0 } : new[] { 0.0, 1 }, path.Vertices.Select(v => v.x));
                }
            }
            // the flat triangle comes first but has the higher id
            var reordered = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, -1, -1) }) reordered.AppendVertex(v);
            reordered.AppendTriangle(1, 0, 3); reordered.AppendTriangle(0, 1, 2);
            var flatFirstIso = new MeshIsoCurves(reordered, p => p.z) { WantGraphEdgeInfo = true };
            flatFirstIso.Compute(new[] { 1, 0 });
            Assert.Equal(new[] { 1.0, 0 }, Assert.Single(DGraph3Util.ExtractCurves(flatFirstIso.Graph, false, flatFirstIso.ShouldReverseGraphEdge).Paths).Vertices.Select(v => v.x));

            // without a triangle outside there is no larger side, but a direction
            var alone = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY }) alone.AppendVertex(v);
            alone.AppendTriangle(0, 1, 2);
            var flat = new MeshIsoCurves(alone, p => 0) { WantGraphEdgeInfo = true };
            flat.Compute();
            Assert.Single(DGraph3Util.ExtractCurves(flat.Graph, false, flat.ShouldReverseGraphEdge).Paths);
        }

        [Fact]
        public void DisconnectJunction_OfNoVertex_DoesNothing()
        {
            DGraph2 g = Star2(3, Similarity.Identity, out int _);
            var h = new DGraph3(); h.EnableVertexColors(Red);
            int gone = h.AppendVertex(Vector3d.Zero);
            h.AppendEdge(h.AppendVertex(Vector3d.Zero), h.AppendVertex(Vector3d.AxisX));
            h.RemoveVertex(gone, false);
            DGraph2Util.DisconnectJunction(g, -1);
            DGraph2Util.DisconnectJunction(g, 5000);
            DGraph3Util.DisconnectJunction(h, gone);
            Assert.Equal((5, 4, 2, 1), (g.VertexCount, g.EdgeCount, h.VertexCount, h.EdgeCount));
        }

        [Fact]
        public void VertexColors_SwitchedOnOrOff_CountTheTimestampOnly()
        {
            var g2 = new DGraph2(); g2.AppendVertex(Vector2d.Zero);
            var g3d = new DGraph3(); g3d.AppendVertex(Vector3d.Zero);
            int t2 = g2.Timestamp, s2 = g2.ShapeTimestamp, t3 = g3d.Timestamp, s3 = g3d.ShapeTimestamp;
            g2.DiscardVertexColors(); g3d.DiscardVertexColors();      // there are none
            Assert.Equal(t2, g2.Timestamp);
            Assert.Equal(t3, g3d.Timestamp);
            g2.EnableVertexColors(Vector3f.AxisX); g3d.EnableVertexColors(Vector3f.AxisX);
            Assert.True(g2.Timestamp > t2 && g3d.Timestamp > t3);
            t2 = g2.Timestamp; t3 = g3d.Timestamp;
            g2.DiscardVertexColors(); g3d.DiscardVertexColors();
            Assert.True(g2.Timestamp > t2 && g3d.Timestamp > t3);
            Assert.Equal(s2, g2.ShapeTimestamp);
            Assert.Equal(s3, g3d.ShapeTimestamp);
        }
    }
}
