using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainBasins (docs/internal/design/TERRAIN_BASINS.md): the tree against a brute-force sublevel-set flood and an exact rational volume, on procedural terrains.
    /// The oracle shares no code with the library: components by breadth-first search over the mesh edges, spill by re-running the flood on every prefix of the
    /// height order, volumes by integrating the area function of each triangle in BigInteger fractions.
    /// </summary>
    public class TerrainBasinsTests
    {
        /// <summary> memory budget (#2704, owner 2026-12-15): Compute allocates at most 300 bytes per vertex (plus 16 MB) on top of the input; measured about 250 to 275 </summary>
        [Fact]
        public void Compute_AllocatesWithinThePerVertexBudget()
        {
#if !NETFRAMEWORK
            DMesh3 m = GridMesh(300, 300, (i, j) => Math.Floor((20 * Math.Sin(i * 0.05) * Math.Cos(j * 0.07) + 3 * Math.Sin(i * 0.9 + j * 0.4)) * 2) / 2);
            new TerrainBasins { Terrain = m }.Compute();   // warm-up: JIT and static data
            long before = GC.GetAllocatedBytesForCurrentThread();
            var tb = new TerrainBasins { Terrain = m };
            Assert.True(tb.Compute(), tb.Message);
            double allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            double perVertex = allocated / m.VertexCount;
            Assert.True(allocated <= 300.0 * m.VertexCount + 16 * 1048576.0, $"{perVertex:F0} bytes per vertex allocated: above the budget of 300 (+ 16 MB)");
            // tighter than the 16 MB allowance on a 90k-vertex mesh: a normal run measures about 270 bytes per vertex, so a doubling (about 540) fails here
            Assert.True(perVertex < 400, $"{perVertex:F0} bytes per vertex");
#endif
        }

        // ------------------------------------------------------------------ terrains

        /// <summary> a grid of (nx + 1) x (ny + 1) nodes at integer positions with z = f(i, j); the diagonal alternates </summary>
        static DMesh3 GridMesh(int nx, int ny, Func<int, int, double> f, Func<int, int, bool> skipCell = null)
        {
            var m = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    m.AppendVertex(new Vector3d(i, j, f(i, j)));
            int Id(int i, int j) => j * (nx + 1) + i;
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    if (skipCell != null && skipCell(i, j)) continue;
                    int a = Id(i, j), b = Id(i + 1, j), c = Id(i + 1, j + 1), d = Id(i, j + 1);
                    if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        /// <summary> interior heights from f, a rim of height `rim` all around so that nothing drains until the level reaches the rim </summary>
        static DMesh3 RimmedGrid(int n, Func<int, int, double> f, double rim = 100.0)
            => GridMesh(n, n, (i, j) => (i == 0 || j == 0 || i == n || j == n) ? rim : f(i, j));

        static Func<int, int, double> RandomField(int seed, int range)
        {
            var rnd = new Random(seed);
            var cache = new Dictionary<(int, int), double>();
            return (i, j) => {
                if (cache.TryGetValue((i, j), out double v) == false) cache[(i, j)] = v = rnd.Next(0, range);
                return v;
            };
        }

        static DMesh3 Permuted(DMesh3 mesh, TerrainUpAxis up)
        {
            var c = new DMesh3(mesh, false, false, false, false);
            foreach (int v in c.VertexIndices()) {
                Vector3d p = c.GetVertex(v);
                // the inverse of the cyclic permutation of TerrainVolumeDifference: heights go to y (Y) or x (X)
                c.SetVertex(v, up == TerrainUpAxis.Y ? new Vector3d(p.y, p.z, p.x) : new Vector3d(p.z, p.x, p.y));
            }
            return c;
        }

        static TerrainBasins Run(DMesh3 mesh, TerrainUpAxis up = TerrainUpAxis.Z)
        {
            var b = new TerrainBasins { Terrain = mesh, UpAxis = up };
            Assert.True(b.Compute(), b.Message);
            return b;
        }

        // ------------------------------------------------------------------ the oracle

        readonly struct Rat
        {
            public readonly BigInteger N, D;
            public Rat(BigInteger n, BigInteger d)
            {
                if (d.Sign < 0) { n = -n; d = -d; }
                BigInteger g = BigInteger.GreatestCommonDivisor(n, d);
                if (g > 1) { n /= g; d /= g; }
                N = n; D = d;
            }
            public static Rat Of(double v)
            {
                // every finite double is exactly mantissa * 2^exponent
                Assert.True(!double.IsNaN(v) && !double.IsInfinity(v));
                long bits = BitConverter.DoubleToInt64Bits(v);
                bool neg = bits < 0;
                int exp = (int)((bits >> 52) & 0x7FF);
                long man = bits & 0xFFFFFFFFFFFFFL;
                if (exp == 0) exp++; else man |= 1L << 52;
                exp -= 1075;
                BigInteger num = new BigInteger(man) * (neg ? -1 : 1);
                return exp >= 0 ? new Rat(num * BigInteger.Pow(2, exp), 1) : new Rat(num, BigInteger.Pow(2, -exp));
            }
            public static Rat operator +(Rat a, Rat b) => new Rat(a.N * b.D + b.N * a.D, a.D * b.D);
            public static Rat operator -(Rat a, Rat b) => new Rat(a.N * b.D - b.N * a.D, a.D * b.D);
            public static Rat operator *(Rat a, Rat b) => new Rat(a.N * b.N, a.D * b.D);
            public static Rat operator /(Rat a, Rat b) => new Rat(a.N * b.D, a.D * b.N);
            public double ToDouble() => (double)((N << 200) / D) * Math.Pow(2.0, -200);   // 200 extra bits: exact enough for any ratio the tests use
            public static bool Less(Rat a, Rat b) => (a - b).N.Sign < 0;
            public static Rat Min(Rat a, Rat b) => Less(a, b) ? a : b;
        }

        sealed class Oracle
        {
            public readonly int V;
            public readonly double[] Z;
            public readonly List<int>[] Adj;
            public readonly bool[] Boundary;
            public readonly List<(int a, int b, int c)> Tris = new List<(int, int, int)>();
            public readonly double[] X, Y;
            public readonly int[] Order, Pos;

            public Oracle(DMesh3 mesh)
            {
                V = mesh.MaxVertexID;
                Z = new double[V]; X = new double[V]; Y = new double[V];
                Adj = new List<int>[V];
                Boundary = new bool[V];
                for (int v = 0; v < V; ++v) { Adj[v] = new List<int>(); Vector3d p = mesh.GetVertex(v); X[v] = p.x; Y[v] = p.y; Z[v] = p.z; }
                var edgeCount = new Dictionary<(int, int), int>();
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i tr = mesh.GetTriangle(t);
                    Tris.Add((tr.a, tr.b, tr.c));
                    foreach (var (p, q) in new[] { (tr.a, tr.b), (tr.b, tr.c), (tr.c, tr.a) }) {
                        var k = p < q ? (p, q) : (q, p);
                        edgeCount[k] = edgeCount.TryGetValue(k, out int c) ? c + 1 : 1;
                    }
                }
                foreach (var kv in edgeCount) {
                    Adj[kv.Key.Item1].Add(kv.Key.Item2); Adj[kv.Key.Item2].Add(kv.Key.Item1);
                    if (kv.Value == 1) { Boundary[kv.Key.Item1] = true; Boundary[kv.Key.Item2] = true; }
                }
                Order = Enumerable.Range(0, V).Where(v => Adj[v].Count > 0).OrderBy(v => Z[v]).ThenBy(v => v).ToArray();
                Pos = new int[V];
                for (int i = 0; i < V; ++i) Pos[i] = -1;
                for (int i = 0; i < Order.Length; ++i) Pos[Order[i]] = i;
            }

            int[] flatId; int[] flatRep; bool[] flatExit, flatBoundary;
            void LabelFlats()
            {
                if (flatId != null) return;
                flatId = new int[V]; flatRep = new int[V];
                for (int i = 0; i < V; ++i) flatId[i] = -1;
                var exits = new List<bool>(); var bnds = new List<bool>(); var reps = new List<int>();
                foreach (int v0 in Order) {   // in the order: the first vertex of a flat is its representative
                    if (flatId[v0] >= 0) continue;
                    int id = exits.Count; bool ex = false, bd = false; var q = new Queue<int>(); q.Enqueue(v0); flatId[v0] = id;
                    while (q.Count > 0) { int x = q.Dequeue(); if (Boundary[x]) bd = true; foreach (int u in Adj[x]) { if (Z[u] < Z[x]) ex = true; else if (Z[u] == Z[x] && flatId[u] < 0) { flatId[u] = id; q.Enqueue(u); } } }
                    exits.Add(ex); bnds.Add(bd); reps.Add(v0);
                }
                flatExit = exits.ToArray(); flatBoundary = bnds.ToArray();
                foreach (int v in Order) flatRep[v] = reps[flatId[v]];
            }

            /// <summary> a minimum: the representative (lowest in the order) of a flat of equal height without a lower neighbour; a flat is one unit, whatever the vertex ids </summary>
            public bool IsLocalMin(int v) { LabelFlats(); return flatRep[v] == v && !flatExit[flatId[v]]; }

            /// <summary> the vertices connected to `start` through vertices with z &lt; level </summary>
            public HashSet<int> Component(int start, double level)
            {
                var set = new HashSet<int>();
                if (!(Z[start] < level)) return set;
                var q = new Queue<int>(); q.Enqueue(start); set.Add(start);
                while (q.Count > 0) {
                    int v = q.Dequeue();
                    foreach (int u in Adj[v]) if (Z[u] < level && set.Add(u)) q.Enqueue(u);
                }
                return set;
            }

            /// <summary> the vertices connected to `start` through the first `count` vertices of the order </summary>
            HashSet<int> Prefix(int start, int count)
            {
                var set = new HashSet<int> { start };
                var q = new Queue<int>(); q.Enqueue(start);
                while (q.Count > 0) {
                    int v = q.Dequeue();
                    foreach (int u in Adj[v]) if (Pos[u] < count && set.Add(u)) q.Enqueue(u);
                }
                return set;
            }

            /// <summary> the vertex at which the depression of the local minimum m first connects to another local minimum or to the boundary </summary>
            public int SpillVertexOfMinimum(int m)
            {
                LabelFlats();
                if (flatBoundary[flatId[m]]) return m;
                for (int count = Pos[m] + 1; count <= Order.Length; ++count) {
                    // flats are added as a whole when their representative is reached
                    var comp = new HashSet<int> { m }; var q = new Queue<int>(); q.Enqueue(m);
                    while (q.Count > 0) {
                        int v = q.Dequeue();
                        foreach (int u in Adj[v]) if (Pos[flatRep[u]] < count && comp.Add(u)) q.Enqueue(u);
                    }
                    foreach (int v in comp) if (flatId[v] != flatId[m] && (!flatExit[flatId[v]] || flatBoundary[flatId[v]])) return Order[count - 1];
                }
                return -1;
            }

            // ---- exact volume of the triangles of the components in `comps` below a level

            static Rat ExactVolume(Rat a, Rat z1, Rat z2, Rat z3, Rat h, bool volume)
            {
                // by the area function A(t) of {z < t} in the triangle: piecewise quadratic, integrated from z1 to h
                var zero = new Rat(0, 1); var one = new Rat(1, 1);
                Rat Area(Rat t)
                {
                    if (!Rat.Less(z1, t)) return zero;
                    if (!Rat.Less(z2, t)) return a * ((t - z1) * (t - z1)) / ((z2 - z1) * (z3 - z1));
                    if (Rat.Less(t, z3)) return a * (one - ((z3 - t) * (z3 - t)) / ((z3 - z1) * (z3 - z2)));
                    return a;
                }
                if (!volume) return Area(h);
                if (!Rat.Less(z1, h)) return zero;
                Rat total = zero;
                var three = new Rat(3, 1);
                if (Rat.Less(z1, z2)) {
                    Rat T = Rat.Min(h, z2);
                    total = total + a * ((T - z1) * (T - z1) * (T - z1)) / (three * (z2 - z1) * (z3 - z1));
                }
                if (Rat.Less(z2, z3) && Rat.Less(z2, h)) {
                    Rat T = Rat.Min(h, z3);
                    Rat s = (z3 - z2) * (z3 - z2) * (z3 - z2) - (z3 - T) * (z3 - T) * (z3 - T);
                    total = total + a * ((T - z2) - s / (three * (z3 - z1) * (z3 - z2)));
                }
                if (Rat.Less(z3, h)) total = total + a * (h - z3);
                return total;
            }

            /// <summary> the exact area of the triangle in the plane (half the absolute cross product of exact differences of the coordinates) </summary>
            Rat TriArea(int a, int b, int c)
            {
                Rat cross = (Rat.Of(X[b]) - Rat.Of(X[a])) * (Rat.Of(Y[c]) - Rat.Of(Y[a])) - (Rat.Of(Y[b]) - Rat.Of(Y[a])) * (Rat.Of(X[c]) - Rat.Of(X[a]));
                return new Rat(BigInteger.Abs(cross.N), cross.D * 2);
            }

            /// <summary>
            /// the same exact measure with another way to pick the triangles of a lake: a triangle belongs to it when ANY of its corners below the level is a vertex of the lake
            /// (the part of a triangle below a level is convex, so all its corners below the level lie in one lake). The library and <see cref="Measure"/> use the lowest corner.
            /// </summary>
            public (double volume, double area) MeasureByTouch(IEnumerable<HashSet<int>> comps, double level)
            {
                var inSet = new HashSet<int>(comps.SelectMany(c => c));
                Rat vol = new Rat(0, 1), area = new Rat(0, 1);
                Rat h = Rat.Of(level);
                foreach (var (a, b, c) in Tris) {
                    bool touches = (Z[a] < level && inSet.Contains(a)) || (Z[b] < level && inSet.Contains(b)) || (Z[c] < level && inSet.Contains(c));
                    if (!touches) continue;
                    Rat ar = TriArea(a, b, c);
                    if (ar.N.IsZero) continue;
                    var zs = new[] { Z[a], Z[b], Z[c] }.OrderBy(z => z).ToArray();
                    vol = vol + ExactVolume(ar, Rat.Of(zs[0]), Rat.Of(zs[1]), Rat.Of(zs[2]), h, true);
                    area = area + ExactVolume(ar, Rat.Of(zs[0]), Rat.Of(zs[1]), Rat.Of(zs[2]), h, false);
                }
                return (vol.ToDouble(), area.ToDouble());
            }

            public (double volume, double area) Measure(IEnumerable<HashSet<int>> comps, double level)
            {
                var inSet = new HashSet<int>(comps.SelectMany(c => c));
                Rat vol = new Rat(0, 1), area = new Rat(0, 1);
                foreach (var (a, b, c) in Tris) {
                    int low = new[] { a, b, c }.OrderBy(v => Pos[v]).First();
                    if (!inSet.Contains(low)) continue;
                    Rat ar = TriArea(a, b, c);
                    if (ar.N.IsZero) continue;
                    var zs = new[] { Z[a], Z[b], Z[c] }.OrderBy(z => z).ToArray();
                    Rat h = Rat.Of(level);
                    vol = vol + ExactVolume(ar, Rat.Of(zs[0]), Rat.Of(zs[1]), Rat.Of(zs[2]), h, true);
                    area = area + ExactVolume(ar, Rat.Of(zs[0]), Rat.Of(zs[1]), Rat.Of(zs[2]), h, false);
                }
                return (vol.ToDouble(), area.ToDouble());
            }
        }

        static List<int> LeafMinimaUnder(TerrainBasins b, int node)
        {
            var res = new List<int>();
            var st = new Stack<int>(); st.Push(node);
            while (st.Count > 0) {
                var n = b.Nodes[st.Pop()];
                if (n.IsOutside) continue;
                if (n.IsLeaf) res.Add(n.MinVertex); else foreach (int c in n.Children) st.Push(c);
            }
            return res;
        }

        // ------------------------------------------------------------------ hand-made terrains

        [Fact]
        public void PyramidPit_HasTheClosedFormVolume_AndSpillsOverTheRim()
        {
            // centre (0,0,0), rim corners (+-1,+-1) at height 1: the area below t is 4 t^2, the volume below h is 4 h^3 / 3
            var m = new DMesh3();
            int c = m.AppendVertex(new Vector3d(0, 0, 0));
            int[] r = { m.AppendVertex(new Vector3d(1, 1, 1)), m.AppendVertex(new Vector3d(-1, 1, 1)), m.AppendVertex(new Vector3d(-1, -1, 1)), m.AppendVertex(new Vector3d(1, -1, 1)) };
            for (int i = 0; i < 4; ++i) m.AppendTriangle(c, r[i], r[(i + 1) % 4]);
            var b = Run(m);
            Assert.Equal(1, b.LeafCount);
            int leaf = b.Nodes.First(n => n.IsLeaf && !n.IsOutside).Id;
            Assert.Equal(1.0, b.Nodes[leaf].SpillLevel);
            Assert.True(b.Nodes[b.Nodes[leaf].Parent].IsOpen);
            Assert.Equal(4.0 * 0.125 / 3.0, b.VolumeBelow(leaf, 0.5), 14);
            Assert.Equal(4.0 * 0.25, b.AreaBelow(leaf, 0.5), 14);
            Assert.Equal(4.0 / 3.0, b.Capacity(leaf), 14);
            Assert.True(b.TryLevelForVolume(leaf, 4.0 * 0.125 / 3.0, out double lvl));
            Assert.Equal(0.5, lvl, 9);
            Assert.False(b.TryLevelForVolume(leaf, 2.0, out double over));
            Assert.Equal(1.0, over);
            Assert.Equal(0.0, b.VolumeBelow(leaf, 0.0));
            Assert.Equal(0.0, b.VolumeBelow(leaf, -3.0));
        }

        /// <summary> two pits of depth 5 and 7 behind a ridge of 20; the boundary rim is 100 high (profile along x, constant in y) </summary>
        static DMesh3 TwoPitsBehindARidge()
        {
            double[] profile = { 100, 60, 20, 8, 20, 50, 20, 30, 50, 20, 16, 30, 100 };    // x = 0..12
            // pit A at x = 3 (8), ridge x = 5 (50), pit B at x = 6 (20 is not a minimum: 20 > 8?) -> use explicit design below
            return GridMesh(12, 6, (i, j) => (i == 0 || i == 12 || j == 0 || j == 6) ? 100.0 : profile[i]);
        }

        [Fact]
        public void TwoPits_SpillOverTheirSharedRidge_ThenOverTheRim()
        {
            // interior profile along x: ..., 20, 8, 20 | 50 | 20, 30, 50, 20, 16, 30 ... : pits at x = 3 (8) and x = 10 (16), a pit at x = 6 (20)
            var m = TwoPitsBehindARidge();
            var b = Run(m);
            var o = new Oracle(m);
            // every local minimum of the mesh not on the boundary is a leaf, with the oracle's spill vertex
            var minima = Enumerable.Range(0, o.V).Where(v => o.Adj[v].Count > 0 && o.IsLocalMin(v) && !o.Boundary[v]).ToList();
            var leaves = b.Nodes.Where(n => n.IsLeaf && !n.IsOutside).ToList();
            Assert.Equal(minima.Count, leaves.Count);
            foreach (var leaf in leaves) {
                Assert.Contains(leaf.MinVertex, minima);
                Assert.Equal(o.SpillVertexOfMinimum(leaf.MinVertex), leaf.SpillVertex);
                Assert.Equal(o.Z[leaf.SpillVertex], leaf.SpillLevel);
            }
            // the rim at 100 closes everything: the root is open at exactly 100 and no lake below it is open
            var root = b.Nodes[b.Roots[0]];
            Assert.Equal(100.0, root.Level);
            Assert.True(root.IsOpen);
            Assert.All(b.Nodes.Where(n => !n.IsOutside && n.Id != root.Id), n => Assert.False(n.IsOpen));
        }

        [Fact]
        public void DeepestPitFillsFirst_SpillGoesIntoTheNeighbourThroughTheSaddle()
        {
            // two pits 0 and 3 on a line, ridge 10 between, rim 100: the shallow one (3) spills over 10 into the deep one, the lakes merge at 10
            double[] profile = { 100, 5, 0, 5, 10, 5, 3, 5, 100 };
            var m = GridMesh(8, 4, (i, j) => (i == 0 || i == 8 || j == 0 || j == 4) ? 100.0 : profile[i]);
            var b = Run(m);
            Assert.Equal(2, b.LeafCount);
            var leaves = b.Nodes.Where(n => n.IsLeaf && !n.IsOutside).OrderBy(n => n.MinHeight).ToList();
            Assert.Equal(0.0, leaves[0].MinHeight); Assert.Equal(3.0, leaves[1].MinHeight);
            Assert.Equal(10.0, leaves[0].SpillLevel); Assert.Equal(10.0, leaves[1].SpillLevel);
            Assert.Equal(leaves[0].Parent, leaves[1].Parent);
            var merge = b.Nodes[leaves[0].Parent];
            Assert.Equal(10.0, merge.Level);
            Assert.Equal(new[] { leaves[0].Id, leaves[1].Id }.OrderBy(x => x), merge.Children);
            Assert.Equal(100.0, b.Nodes[merge.Parent].Level);
            // capacities: the deep pit holds more than the shallow one up to the ridge; the lakes of both below the saddle are separate
            Assert.True(b.Capacity(leaves[0].Id) > b.Capacity(leaves[1].Id));
            double both = b.VolumeBelow(merge.Id, 9.5);
            Assert.Equal(b.VolumeBelow(leaves[0].Id, 9.5) + b.VolumeBelow(leaves[1].Id, 9.5), both, 9);
            // above the saddle each leaf reports the merged lake
            Assert.Equal(b.VolumeBelow(merge.Id, 12.5), b.VolumeBelow(leaves[1].Id, 12.5), 9);
        }

        /// <summary> like <see cref="GridMesh"/> with the vertices inserted in a random order (the vertex ids break the ties of equal heights) </summary>
        static DMesh3 ShuffledGrid(int nx, int ny, Func<int, int, double> f, int seed)
        {
            int count = (nx + 1) * (ny + 1);
            var perm = Enumerable.Range(0, count).ToArray();
            var rnd = new Random(seed);
            for (int i = count - 1; i > 0; --i) { int k = rnd.Next(i + 1); (perm[i], perm[k]) = (perm[k], perm[i]); }
            var m = new DMesh3();
            var id = new int[count];
            foreach (int cell in perm) {
                int i = cell % (nx + 1), j = cell / (nx + 1);
                id[cell] = m.AppendVertex(new Vector3d(i, j, f(i, j)));
            }
            int Id(int i, int j) => id[j * (nx + 1) + i];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = Id(i, j), b = Id(i + 1, j), c = Id(i + 1, j + 1), d = Id(i, j + 1);
                    if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        [Fact]
        public void FlatFloor_IsOneUnit_OneLeaf_WhateverTheVertexIds()
        {
            // a 5 x 5 floor at height 0 inside a rim at 10: the floor is a flat of equal height, one depression, whatever the vertex ids are
            Func<int, int, double> floor = (i, j) => (i >= 2 && i <= 6 && j >= 2 && j <= 6) ? 0.0 : 10.0;
            foreach (int seed in new[] { 3, 4, 5 }) {
                var m = ShuffledGrid(8, 8, (i, j) => (i == 0 || j == 0 || i == 8 || j == 8) ? 10.0 : floor(i, j), seed);
                var b = Run(m);
                var leaves = b.Nodes.Where(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0).ToList();
                Assert.Single(leaves);
                // the lake of the floor stands from 0 and spills at the rim, where the flat of the rim is a plateau at 10 that reaches the boundary
                int lake = b.NodeAtLevel(leaves[0].MinVertex, 5.0);
                Assert.Equal(leaves[0].Id, lake);
                var o = new Oracle(m);
                var comp = o.Component(leaves[0].MinVertex, 5.0);
                Assert.Equal(25, comp.Count);
                Assert.Equal(o.Measure(new[] { comp }, 5.0).volume, b.VolumeBelow(lake, 5.0), 9);
                Assert.Equal(10.0, leaves[0].SpillLevel);
            }
        }

        [Fact]
        public void SpillVertexOnAFlatSaddle_IsTheLowestVertexOfTheFlatInTheOrder()
        {
            // two pits, a ridge of two vertices at height 5 between them (a flat saddle), rims of 10; the saddle vertex is the ridge vertex with the lower id, in either id order
            double[] zs = { 10, 0, 5, 5, 0, 10 };
            foreach (bool reverseIds in new[] { false, true }) {
                var m = new DMesh3();
                var id = new int[3, 6];
                for (int j = 0; j <= 2; ++j) {
                    var cols = Enumerable.Range(0, 6).ToList(); if (reverseIds && j == 1) cols.Reverse();
                    foreach (int i in cols) id[j, i] = m.AppendVertex(new Vector3d(i, j, j == 1 ? zs[i] : 10.0));
                }
                for (int j = 0; j < 2; ++j) for (int i = 0; i < 5; ++i) { m.AppendTriangle(id[j, i], id[j, i + 1], id[j + 1, i + 1]); m.AppendTriangle(id[j, i], id[j + 1, i + 1], id[j + 1, i]); }
                var b = Run(m);
                int expect = Math.Min(id[1, 2], id[1, 3]);
                var pits = b.Nodes.Where(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0).ToList();
                Assert.Equal(2, pits.Count);
                foreach (var p in pits) { Assert.Equal(5.0, p.SpillLevel); Assert.Equal(expect, p.SpillVertex); Assert.Equal(expect, b.Nodes[p.Parent].SaddleVertex); }
            }
        }

        [Fact]
        public void EqualHeightPair_IsOneFlat_WhicheverEdgeOfTheTriangleConnectsIt()
        {
            // one triangle, two corners at equal height: the flat is that edge (a, b), (b, c) or (c, a), and it is one leaf, never two
            foreach (double[] z in new[] { new[] { 1.0, 1.0, 5.0 }, new[] { 5.0, 1.0, 1.0 }, new[] { 1.0, 5.0, 1.0 } }) {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, 0, z[0])); m.AppendVertex(new Vector3d(1, 0, z[1])); m.AppendVertex(new Vector3d(0, 1, z[2]));
                m.AppendTriangle(0, 1, 2);
                var b = Run(m);
                Assert.Equal(1, b.LeafCount);
            }
        }

        [Fact]
        public void FlatThatTouchesTheBoundaryAtAnyMember_DrainsAtOnce()
        {
            // a floor at 0 on the rows 3 to 5 from column 5 to the east edge: its lowest vertex id is interior, a later member lies on the boundary
            var m = GridMesh(8, 8, (i, j) => (i == 0 || j == 0 || j == 8) ? 10.0 : ((i >= 5 && j >= 3 && j <= 5) ? 0.0 : 10.0));
            var b = Run(m);
            var leaf = b.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0);
            Assert.False(m.IsBoundaryVertex(leaf.MinVertex));
            Assert.Equal(0.0, leaf.SpillLevel);
            Assert.True(b.Nodes[leaf.Parent].IsOpen);
        }

        [Fact]
        public void RimShelf_IsNotASpill_TheLakeSpillsOverTheWalls()
        {
            // z = 10, 9, 5, 5, 0, 8, 10 along the middle row between rims of 10: the shelf {5, 5} touches the pit and is a dead end (walls 9 and 8 behind it);
            // the lowest vertex of the shelf has no lower neighbour, but it is no depression of its own. Vertex by vertex it used to look like a depth-0 leaf
            // that the pit "spills into" at 5; the pit really overflows at 10 (the boundary), whatever the vertex ids on the shelf are.
            double[] zs = { 10, 9, 5, 5, 0, 8, 10 };
            foreach (var (flip, rot) in new[] { (false, 0), (true, 0), (false, 1), (true, 1), (false, 2), (true, 2) }) {   // rot: the corner order of every triangle is rotated, so each edge kind connects the flat in some run
                var m = new DMesh3();
                for (int j = 0; j <= 2; ++j) for (int i = 0; i <= 6; ++i) m.AppendVertex(new Vector3d(i, j, j == 1 ? zs[flip ? 6 - i : i] : 10.0));
                void Tri(int p, int q, int r) { var c = new[] { p, q, r }; m.AppendTriangle(c[rot % 3], c[(rot + 1) % 3], c[(rot + 2) % 3]); }
                for (int j = 0; j < 2; ++j) for (int i = 0; i < 6; ++i) { int a = j * 7 + i, bb = a + 1, c = bb + 7, d = a + 7; Tri(a, bb, c); Tri(a, c, d); }
                var b = Run(m);
                var leaf = b.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0);
                Assert.Equal(10.0, leaf.SpillLevel);
                Assert.Single(b.Nodes.Where(n => n.IsLeaf && !n.IsOutside));
                Assert.True(b.TryLevelForVolume(leaf.Id, b.Capacity(leaf.Id) * 0.99, out double lvl) && lvl > 8.0);
            }
        }

        [Fact]
        public void LocalMinimumOnTheBoundary_DrainsAtOnce()
        {
            // z = x + small bump: the lowest vertices lie on the left edge of the grid
            var m = GridMesh(6, 6, (i, j) => i * 10.0 + ((i == 3 && j == 3) ? -35.0 : 0.0));
            var b = Run(m);
            foreach (var n in b.Nodes.Where(n => n.IsLeaf && !n.IsOutside))
                if (m.IsBoundaryVertex(n.MinVertex)) { Assert.Equal(0.0, n.Depth); Assert.True(b.Nodes[n.Parent].IsOpen); }
            // the interior bump at (3, 3) has height -5: a depression that overflows the saddle on its way to the left
            var bump = b.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == -5.0);
            Assert.False(bump.IsOpen);
            Assert.True(b.Nodes[bump.Parent].IsOpen);
        }

        [Fact]
        public void HoleInTheMesh_IsAnOpenBoundary()
        {
            var closed = RimmedGrid(8, (i, j) => (i == 4 && j == 4) ? 0.0 : 20.0);
            var holed = GridMesh(8, 8, (i, j) => (i == 0 || j == 0 || i == 8 || j == 8) ? 100.0 : ((i == 4 && j == 4) ? 0.0 : 20.0), (ci, cj) => ci == 3 && cj == 3);   // a hole cell touching the pit vertex
            var b1 = Run(closed); var b2 = Run(holed);
            var pit1 = b1.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0);
            var pit2 = b2.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0);
            Assert.Equal(100.0, pit1.SpillLevel);      // the floor at 20 is a flat shelf around the pit: the water spills only over the rim at 100
            Assert.True(b1.Nodes[pit1.Parent].IsOpen);
            Assert.Equal(0.0, pit2.SpillLevel);        // the pit vertex lies on the border of the hole: it drains at its own height
            Assert.True(b2.Nodes[pit2.Parent].IsOpen);
        }

        [Fact]
        public void VerticalWalls_ConnectButAddNoVolume()
        {
            // a pit 4 wide, 6 deep with vertical sides (the wall triangles have no overlay area): V(h) = 16 h
            var m = new DMesh3();
            // build explicit geometry: ground ring at 6 around a floor at 0 with walls: use a grid on x 0..10 where the wall is a column of triangles
            // between x = 3 and 3 (zero width): duplicate the ring vertices at the wall (one at 6, one at 0)
            var o = new List<Vector3d> { new Vector3d(0, 0, 6), new Vector3d(10, 0, 6), new Vector3d(10, 10, 6), new Vector3d(0, 10, 6),
                                          new Vector3d(3, 3, 6), new Vector3d(7, 3, 6), new Vector3d(7, 7, 6), new Vector3d(3, 7, 6),
                                          new Vector3d(3, 3, 0), new Vector3d(7, 3, 0), new Vector3d(7, 7, 0), new Vector3d(3, 7, 0) };
            foreach (var p in o) m.AppendVertex(p);
            // ground: ring between the outer square (0..3) and the inner square at height 6
            int[][] ring = { new[] { 0, 1, 5 }, new[] { 0, 5, 4 }, new[] { 1, 2, 6 }, new[] { 1, 6, 5 }, new[] { 2, 3, 7 }, new[] { 2, 7, 6 }, new[] { 3, 0, 4 }, new[] { 3, 4, 7 } };
            foreach (var t in ring) m.AppendTriangle(t[0], t[1], t[2]);
            // floor
            m.AppendTriangle(8, 9, 10); m.AppendTriangle(8, 10, 11);
            // walls: each wall is two vertical triangles (zero overlay area)
            for (int i = 0; i < 4; ++i) {
                int a = 4 + i, b = 4 + (i + 1) % 4, c = 8 + (i + 1) % 4, d = 8 + i;
                m.AppendTriangle(a, d, c); m.AppendTriangle(a, c, b);
            }
            var bs = Run(m);
            var leaf = bs.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0);   // the other leaf is the boundary corner at 6, which drains at once
            Assert.Equal(6.0, leaf.SpillLevel);
            Assert.Equal(16.0 * 3.0, bs.VolumeBelow(leaf.Id, 3.0), 12);
            Assert.Equal(16.0 * 6.0, bs.Capacity(leaf.Id), 12);
            Assert.Equal(16.0, bs.AreaBelow(leaf.Id, 3.0), 12);
        }

        // ------------------------------------------------------------------ against the oracle

        public static IEnumerable<object[]> Seeds() { foreach (int s in new[] { 1, 2, 3, 4, 5, 6 }) yield return new object[] { s }; }

        [Theory]
        [MemberData(nameof(Seeds))]
        public void RandomTerrain_MatchesTheBruteForceFloodAndTheExactVolume(int seed)
        {
            var f = RandomField(seed, 12);
            var m = GridMesh(11, 9, (i, j) => (i == 0 || j == 0 || i == 11 || j == 9) ? 12.0 : f(i, j));
            var b = Run(m);
            var o = new Oracle(m);

            // H2: leaves and their spill vertices
            var minima = Enumerable.Range(0, o.V).Where(v => o.Adj[v].Count > 0 && o.IsLocalMin(v)).ToList();
            var leaves = b.Nodes.Where(n => n.IsLeaf && !n.IsOutside).ToList();
            Assert.Equal(minima.OrderBy(v => v), leaves.Select(l => l.MinVertex).OrderBy(v => v));
            foreach (var leaf in leaves) {
                int sv = o.SpillVertexOfMinimum(leaf.MinVertex);
                Assert.Equal(sv, leaf.SpillVertex);
                Assert.Equal(o.Z[sv], leaf.SpillLevel);
            }

            // H1 and H3 for every node at levels strictly between heights (halves): the lake of the node at a level
            foreach (var node in b.Nodes.Where(n => !n.IsOutside)) {
                var minsUnder = LeafMinimaUnder(b, node.Id);
                // the lowest vertex of the lake (height, then id) and its height; the saddle of an inner node is a vertex at the node's level
                if (node.SpillLevel > node.Level + 0.5) {
                    HashSet<int> own = o.Component(node.MinVertex, node.Level + 0.5);
                    Assert.Equal(own.OrderBy(v => o.Pos[v]).First(), node.MinVertex);
                    Assert.Equal(o.Z[node.MinVertex], node.MinHeight);
                }
                if (!node.IsLeaf) Assert.Equal(o.Z[node.SaddleVertex], node.Level);
                foreach (double level in new[] { node.Level + 0.5, node.Level + 1.5, 6.5, 9.5, 13.5 }) {
                    // the lakes at the level that contain a minimum of the subtree (minima below the level only)
                    var comps = new List<HashSet<int>>();
                    foreach (int mv in minsUnder) {
                        if (!(o.Z[mv] < level)) continue;
                        HashSet<int> c = o.Component(mv, level);
                        if (comps.All(x => !x.Contains(mv))) comps.Add(c);
                    }
                    var expected = o.Measure(comps, level);
                    double v = b.VolumeBelow(node.Id, level), a = b.AreaBelow(node.Id, level);
                    Assert.True(Math.Abs(v - expected.volume) <= 1e-12 * Math.Max(1.0, expected.volume), "volume node " + node.Id + " level " + level + ": " + v + " vs " + expected.volume);
                    Assert.True(Math.Abs(a - expected.area) <= 1e-12 * Math.Max(1.0, expected.area), "area node " + node.Id + " level " + level);
                    // the vertices of each lake are owned by one node, the lake's top node
                    foreach (var c in comps) {
                        var tops = c.Select(vv => b.NodeAtLevel(vv, level)).Distinct().ToList();
                        Assert.Single(tops);
                    }
                }
            }
            // a level equal to a vertex height does not contain that vertex (the sublevel set is strict)
            int someVertex = Enumerable.Range(0, o.V).First(v => o.Adj[v].Count > 0 && !o.Boundary[v]);
            Assert.Equal(-1, b.NodeAtLevel(someVertex, o.Z[someVertex]));
            Assert.True(b.NodeAtLevel(someVertex, o.Z[someVertex] + 0.5) >= 0);
            // every vertex below a level lies in exactly one lake of the tree and NodeAtLevel is -1 above
            foreach (double level in new[] { 3.5, 8.5 })
                for (int v = 0; v < o.V; ++v) {
                    if (o.Adj[v].Count == 0) continue;
                    int nd = b.NodeAtLevel(v, level);
                    if (o.Z[v] < level) { Assert.True(nd >= 0); Assert.Contains(b.Nodes[nd].MinVertex, o.Component(v, level)); }
                    else Assert.Equal(-1, nd);
                }
        }

        /// <summary> the whole tree against the oracle: leaves are the local minima, spill vertices by minimax search, every vertex in one lake, and the volume and area of every node at several levels with both ways of assigning triangles </summary>
        static TerrainBasins VerifyWholeTree(DMesh3 m)
        {
            var b = Run(m);
            var o = new Oracle(m);
            var minima = Enumerable.Range(0, o.V).Where(v => o.Adj[v].Count > 0 && o.IsLocalMin(v)).ToList();
            var leaves = b.Nodes.Where(n => n.IsLeaf && !n.IsOutside).ToList();
            Assert.Equal(minima.OrderBy(v => v), leaves.Select(l => l.MinVertex).OrderBy(v => v));
            foreach (var leaf in leaves) {
                int sv = o.SpillVertexOfMinimum(leaf.MinVertex);
                Assert.Equal(sv, leaf.SpillVertex);
                Assert.Equal(o.Z[sv], leaf.SpillLevel);
            }
            foreach (var node in b.Nodes.Where(n => !n.IsOutside)) {
                var minsUnder = LeafMinimaUnder(b, node.Id);
                foreach (double level in new[] { node.Level + 0.25, node.Level + 0.5, node.Level + 1.5, node.Level + 6.0 }) {
                    var comps = new List<HashSet<int>>();
                    foreach (int mv in minsUnder) {
                        if (!(o.Z[mv] < level)) continue;
                        if (comps.All(x => !x.Contains(mv))) comps.Add(o.Component(mv, level));
                    }
                    var lowest = o.Measure(comps, level);
                    var touch = o.MeasureByTouch(comps, level);
                    Assert.Equal(lowest.volume, touch.volume);   // the two assignments are the same exact number
                    Assert.Equal(lowest.area, touch.area);
                    double v = b.VolumeBelow(node.Id, level), a = b.AreaBelow(node.Id, level);
                    Assert.True(Math.Abs(v - touch.volume) <= 1e-12 * Math.Max(1.0, touch.volume), $"volume node {node.Id} level {level}: {v} vs {touch.volume}");
                    Assert.True(Math.Abs(a - touch.area) <= 1e-12 * Math.Max(1.0, touch.area), $"area node {node.Id} level {level}: {a} vs {touch.area}");
                    foreach (var c in comps) Assert.Single(c.Select(vv => b.NodeAtLevel(vv, level)).Distinct());
                }
            }
            return b;
        }

        /// <summary> a jittered grid (irregular triangles, non-integer heights, a high rim) </summary>
        static DMesh3 JitteredTin(int n, int seed)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    bool rim = i == 0 || j == 0 || i == n || j == n;
                    double jx = rim ? 0.0 : 0.4 * (rnd.NextDouble() - 0.5), jy = rim ? 0.0 : 0.4 * (rnd.NextDouble() - 0.5);
                    m.AppendVertex(new Vector3d(i + jx, j + jy, rim ? 12.0 : 10.0 * rnd.NextDouble()));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 2, d = a + n + 1;
                    if (((i * 7 + j * 3) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void IrregularTin_TheLowestCornerAndTheAnyCornerAssignmentsAgreeWithTheLibrary(int seed)
        {
            VerifyWholeTree(JitteredTin(9, seed));
        }

        [Fact]
        public void BowtieVertex_TwoFansSharingOneVertex_AreTwoPitsThatMeetAtThatVertex()
        {
            // two pyramids with floors at 0 and 1 and rims at 10; they share the rim vertex S (height 4), which is a bowtie vertex of the mesh
            var m = new DMesh3();
            int cA = m.AppendVertex(new Vector3d(0, 0, 0));
            int s = m.AppendVertex(new Vector3d(2, 0, 4));
            int[] ra = { m.AppendVertex(new Vector3d(0, 2, 10)), m.AppendVertex(new Vector3d(-2, 0, 10)), m.AppendVertex(new Vector3d(0, -2, 10)) };
            int cB = m.AppendVertex(new Vector3d(4, 0, 1));
            int[] rb = { m.AppendVertex(new Vector3d(4, 2, 10)), m.AppendVertex(new Vector3d(6, 0, 10)), m.AppendVertex(new Vector3d(4, -2, 10)) };
            int[] fa = { s, ra[0], ra[1], ra[2], s }, fb = { s, rb[2], rb[1], rb[0], s };
            for (int i = 0; i < 4; ++i) Assert.True(m.AppendTriangle(cA, fa[i], fa[i + 1]) >= 0);
            for (int i = 0; i < 4; ++i) Assert.True(m.AppendTriangle(cB, fb[i], fb[i + 1]) >= 0);
            // the fans touch only at S: no edge is shared, so S has two separate triangle fans around it
            var b = VerifyWholeTree(m);
            Assert.Equal(2, b.LeafCount - b.Nodes.Count(n => n.IsLeaf && !n.IsOutside && n.MinHeight >= 10));   // the two floors are the only depressions that matter
            int lakeA = b.NodeAtLevel(cA, 3.9), lakeB = b.NodeAtLevel(cB, 3.9);
            Assert.True(lakeA >= 0 && lakeB >= 0 && lakeA != lakeB);   // below S the pits are separate lakes
            Assert.NotEqual(-1, b.NodeAtLevel(s, 4.5));
            Assert.Equal(b.NodeAtLevel(cA, 4.5), b.NodeAtLevel(cB, 4.5));   // above S (a mesh vertex both fans share) one lake
        }

        [Fact]
        public void NonManifoldEdge_IsNotRepresentableInADMesh3_SoTheTreeIsBuiltFromWhatIsThere()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 3)), c = m.AppendVertex(new Vector3d(0, 1, 3));
            int d = m.AppendVertex(new Vector3d(0, -1, 3)), e = m.AppendVertex(new Vector3d(0, 0, 5));
            Assert.True(m.AppendTriangle(a, b, c) >= 0);
            Assert.True(m.AppendTriangle(b, a, d) >= 0);
            Assert.True(m.AppendTriangle(a, b, e) < 0);   // a third triangle on the edge a-b: DMesh3 refuses it, so a non-manifold edge cannot reach TerrainBasins
            var t = Run(m);
            Assert.Equal(TerrainBasinsStatus.Ok, t.Status);
            Assert.Equal(1, t.LeafCount);
        }

        [Fact]
        public void VertexIdGaps_RemovedVerticesChangeNothing_NotTheTreeNorABitOfAVolume()
        {
            var plain = JitteredTin(9, 5);
            // the same terrain with a removed vertex between every two vertices: MaxVertexID is about twice the vertex count and ids keep their order
            var gapped = new DMesh3();
            var map = new int[plain.MaxVertexID];
            var dummies = new List<int>();
            for (int v = 0; v < plain.MaxVertexID; ++v) {
                map[v] = gapped.AppendVertex(plain.GetVertex(v));
                dummies.Add(gapped.AppendVertex(new Vector3d(1000 + v, 1000, 0)));
            }
            foreach (int t in plain.TriangleIndices()) { var tr = plain.GetTriangle(t); Assert.True(gapped.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]) >= 0); }
            foreach (int dv in dummies) Assert.Equal(MeshResult.Ok, gapped.RemoveVertex(dv));
            Assert.True(gapped.MaxVertexID >= 2 * gapped.VertexCount - 1);
            var bp = VerifyWholeTree(plain);
            var bg = VerifyWholeTree(gapped);
            Assert.Equal(bp.Nodes.Count, bg.Nodes.Count);
            foreach (var n in bp.Nodes.Where(n => !n.IsOutside)) {
                int g = bg.NodeAtLevel(map[n.MinVertex], n.Level + 1.0), p = bp.NodeAtLevel(n.MinVertex, n.Level + 1.0);
                Assert.True(g >= 0 && p >= 0);
                foreach (double level in new[] { n.Level + 0.5, n.Level + 1.0, 7.0 })
                    Assert.Equal(BitConverter.DoubleToInt64Bits(bp.VolumeBelow(p, level)), BitConverter.DoubleToInt64Bits(bg.VolumeBelow(g, level)));
            }
        }

        [Theory]
        [MemberData(nameof(Seeds))]
        public void LevelForVolume_InvertsTheVolume(int seed)
        {
            var f = RandomField(seed, 12);
            var m = GridMesh(11, 9, (i, j) => (i == 0 || j == 0 || i == 11 || j == 9) ? 12.0 : f(i, j));
            var b = Run(m);
            foreach (var node in b.Nodes.Where(n => !n.IsOutside && !double.IsInfinity(n.SpillLevel) && !double.IsNaN(n.SpillLevel))) {
                double cap = b.Capacity(node.Id);
                if (!(cap > 0)) continue;
                foreach (double frac in new[] { 0.1, 0.5, 0.99 }) {
                    double floor = node.IsLeaf ? 0.0 : b.VolumeBelow(node.Id, node.Level);
                    double vol = floor + frac * (cap - floor);
                    Assert.True(b.TryLevelForVolume(node.Id, vol, out double lvl));
                    Assert.InRange(lvl, node.IsLeaf ? node.MinHeight : node.Level, node.SpillLevel);
                    Assert.True(Math.Abs(b.VolumeBelow(node.Id, lvl) - vol) <= 1e-9 * cap + 1e-12);
                }
                if (!node.IsLeaf && b.VolumeBelow(node.Id, node.Level) > 0) {
                    Assert.False(b.TryLevelForVolume(node.Id, 0.5 * b.VolumeBelow(node.Id, node.Level), out double under));
                    Assert.Equal(node.Level, under);
                }
                Assert.False(b.TryLevelForVolume(node.Id, cap * 1.01, out double over), "node " + node.Id + " cap " + cap + " spill " + node.SpillLevel);
                Assert.Equal(node.SpillLevel, over);
            }
        }

        // ------------------------------------------------------------------ invariance, reuse, determinism, axes

        static string Fingerprint(TerrainBasins b)
        {
            var sb = new System.Text.StringBuilder();
            foreach (var n in b.Nodes)
                sb.Append(n.Id).Append(':').Append(n.Parent).Append(':').Append(string.Join(",", n.Children)).Append(':').Append(n.MinVertex).Append(':').Append(n.SaddleVertex).Append(':').Append(n.IsOpen ? 1 : 0).Append(';');
            return sb.ToString();
        }

        static DMesh3 Transformed(DMesh3 mesh, Similarity s)
        {
            var c = new DMesh3(mesh, false, false, false, false);
            foreach (int v in c.VertexIndices()) c.SetVertex(v, s.Apply(c.GetVertex(v)));
            return c;
        }

        [Fact]
        public void Invariance_TreeIsTheSameUnderTheFramesOfThePlane_AndPowersOfTwoScaleExactly()
        {
            // heights are multiples of 1/8, so a scaling, a translation and a rotation about z keep which heights are equal and their order
            var rnd = new Random(7);
            var cache = new Dictionary<(int, int), double>();
            double F(int i, int j) { if (!cache.TryGetValue((i, j), out double v)) cache[(i, j)] = v = rnd.Next(0, 24) / 8.0; return v; }
            var m = GridMesh(10, 8, (i, j) => (i == 0 || j == 0 || i == 10 || j == 8) ? 4.0 : F(i, j));
            var reference = Run(m);
            string fp = Fingerprint(reference);
            foreach (var s in Similarity.All2D()) {
                var b = Run(Transformed(m, s));
                Assert.True(fp == Fingerprint(b), "tree differs in frame " + s.Name);
                foreach (var n in reference.Nodes.Where(n => !n.IsOutside)) {
                    double lvl = n.Level + 1.0;   // the areas come from differences of rounded coordinates: the bound below is the frame's Resolution per unit cell
                    double v0 = reference.VolumeBelow(n.Id, lvl);
                    double v1 = b.VolumeBelow(n.Id, s.Scale * lvl + s.Translation.z);
                    if (s.IsExact) Assert.Equal(v0 * s.Scale * s.Scale * s.Scale, v1);
                    else Assert.True(Math.Abs(v1 - v0 * s.Scale * s.Scale * s.Scale) <= (1e-9 + 64 * s.Resolution(10)) * v0 * s.Scale * s.Scale * s.Scale, s.Name + " node " + n.Id + ": " + v1 + " vs " + v0 * s.Scale * s.Scale * s.Scale);
                    if (n.IsLeaf == false) continue;
                    Assert.Equal(n.SpillLevel, (b.Nodes[n.Id].SpillLevel - s.Translation.z) / s.Scale, 6);
                }
            }
        }

        [Fact]
        public void Reuse_ComputeTwiceOnOneInstance_GivesTheSameResult_AndFollowsAChangedTerrain()
        {
            var f = RandomField(3, 12);
            var m = GridMesh(11, 9, (i, j) => (i == 0 || j == 0 || i == 11 || j == 9) ? 12.0 : f(i, j));
            var b = new TerrainBasins { Terrain = m };
            Assert.True(b.Compute());
            string fp1 = Fingerprint(b); double v1 = b.VolumeBelow(b.Roots[0], 11.5);
            Assert.True(b.Compute());
            Assert.Equal(fp1, Fingerprint(b));
            Assert.Equal(v1, b.VolumeBelow(b.Roots[0], 11.5));
            // another terrain on the same instance: no state of the first remains
            b.Terrain = GridMesh(6, 6, (i, j) => (i == 0 || j == 0 || i == 6 || j == 6) ? 9.0 : 1.0);
            Assert.True(b.Compute());
            Assert.Equal(Fingerprint(Run(b.Terrain)), Fingerprint(b));
            // a failed Compute leaves no tree to query
            b.Terrain = null;
            Assert.False(b.Compute());
            Assert.Empty(b.Nodes);
            Assert.Throws<InvalidOperationException>(() => b.VolumeBelow(0, 1.0));
        }

        [Fact]
        public void Determinism_RepeatedRunsAreBitIdentical()
        {
            var f = RandomField(11, 40);
            var m = GridMesh(30, 30, (i, j) => (i == 0 || j == 0 || i == 30 || j == 30) ? 40.0 : f(i, j));
            var b1 = Run(m);
            for (int k = 0; k < 3; ++k) {
                var b2 = Run(m);
                Assert.Equal(Fingerprint(b1), Fingerprint(b2));
                foreach (var n in b1.Nodes.Where(n => !n.IsOutside))
                    Assert.Equal(BitConverter.DoubleToInt64Bits(b1.VolumeBelow(n.Id, n.Level + 0.5)), BitConverter.DoubleToInt64Bits(b2.VolumeBelow(n.Id, n.Level + 0.5)));
            }
        }

        [Fact]
        public void TriangleInsertionOrder_ChangesNothing_NotTheTreeNorTheLastBitOfAVolume()
        {
            var f = RandomField(21, 40);
            CheckOrderIndependence(GridMesh(30, 30, (i, j) => (i == 0 || j == 0 || i == 30 || j == 30) ? 40.0 : f(i, j)));
            // a flat floor (many ties in height) with irregular plan positions, so the areas are not exact and a sum depends on its order
            var flat = GridMesh(24, 24, (i, j) => (i == 0 || j == 0 || i == 24 || j == 24) ? 40.0 : 0.1);
            foreach (int v in flat.VertexIndices()) { var p = flat.GetVertex(v); flat.SetVertex(v, new Vector3d(p.x + 0.37 * Math.Sin(v * 1.7), p.y + 0.29 * Math.Cos(v * 2.3), p.z)); }
            CheckOrderIndependence(flat);
        }

        static void CheckOrderIndependence(DMesh3 m)
        {
            // the same vertices (same ids), the triangles appended in reverse order: adjacency lists come out in another order
            var r = new DMesh3();
            foreach (int v in m.VertexIndices()) r.AppendVertex(m.GetVertex(v));
            var tris = m.TriangleIndices().Reverse().ToList();
            foreach (int t in tris) { var tri = m.GetTriangle(t); r.AppendTriangle(tri.a, tri.c, tri.b); }
            var b1 = Run(m); var b2 = Run(r);
            Assert.Equal(Fingerprint(b1), Fingerprint(b2));
            foreach (var n in b1.Nodes.Where(n => !n.IsOutside))
                foreach (double dl in new[] { 0.5, 5.2 })
                    Assert.Equal(BitConverter.DoubleToInt64Bits(b1.VolumeBelow(n.Id, n.Level + dl)), BitConverter.DoubleToInt64Bits(b2.VolumeBelow(n.Id, n.Level + dl)));
        }

        [Theory]
        [InlineData(TerrainUpAxis.Y)]
        [InlineData(TerrainUpAxis.X)]
        public void UpAxis_GivesTheSameResultAsAPermutedCopy(TerrainUpAxis up)
        {
            var f = RandomField(5, 12);
            var m = GridMesh(11, 9, (i, j) => (i == 0 || j == 0 || i == 11 || j == 9) ? 12.0 : f(i, j));
            var z = Run(m);
            var other = Run(Permuted(m, up), up);
            Assert.Equal(Fingerprint(z), Fingerprint(other));
            foreach (var n in z.Nodes.Where(n => !n.IsOutside))
                Assert.Equal(BitConverter.DoubleToInt64Bits(z.VolumeBelow(n.Id, n.Level + 0.5)), BitConverter.DoubleToInt64Bits(other.VolumeBelow(n.Id, n.Level + 0.5)));
        }

        // ------------------------------------------------------------------ refusals

        [Fact]
        public void UnusedVertex_IsNotPartOfAnyLake()
        {
            var m = new DMesh3();
            int c = m.AppendVertex(new Vector3d(0, 0, 0));
            int[] r = { m.AppendVertex(new Vector3d(1, 1, 1)), m.AppendVertex(new Vector3d(-1, 1, 1)), m.AppendVertex(new Vector3d(-1, -1, 1)), m.AppendVertex(new Vector3d(1, -1, 1)) };
            for (int i = 0; i < 4; ++i) m.AppendTriangle(c, r[i], r[(i + 1) % 4]);
            int iso = m.AppendVertex(new Vector3d(5, 5, 50));
            int low = m.AppendVertex(new Vector3d(7, 7, -3));   // lower than everything, still unused
            var b = Run(m);
            foreach (double level in new[] { 1.0, 20.0, 100.0 }) {
                Assert.Equal(-1, b.NodeAtLevel(iso, level));
                Assert.Equal(-1, b.NodeAtLevel(low, level));
            }
            Assert.Equal(1, b.LeafCount);
            Assert.True(b.NodeAtLevel(c, 0.5) >= 0);
        }

        [Fact]
        public void ClippedVolume_FarWallDoesNotCancel_AndStaysMonotoneAndPositive()
        {
            // a triangle with two vertices on the floor and one far above: the part below h is a thin quadrilateral; exact value a h^2 / z3 (1 - h / (3 z3)) for z1 = z2 = 0
            double z3 = 1e6, prev = 0.0;
            foreach (double h in new[] { 1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1.0, 1e3 }) {
                double v = TerrainBasins.ClippedVolume(1.0, 0.0, 0.0, z3, h);
                decimal exact = (decimal)h * (decimal)h / (decimal)z3 * (1m - (decimal)h / (3m * (decimal)z3));
                Assert.True(v > prev, $"h={h}: {v} after {prev}");
                Assert.True(Math.Abs((decimal)v - exact) <= exact * 1e-12m, $"h={h}: {v} against {exact}");
                prev = v;
            }
            // with the floor edge tilted (z1 < z2 < h < z3) the quadrilateral formula equals the closed form of the old split (a h-mean + tip) where that does not cancel
            Assert.Equal(0.2083333333333333, TerrainBasins.ClippedVolume(1.0, 0.0, 0.0, 1.0, 0.5), 14);
        }

        [Fact]
        public void InvalidInput_IsRefusedWithAStatus()
        {
            var b = new TerrainBasins();
            Assert.False(b.Compute()); Assert.Equal(TerrainBasinsStatus.InvalidInput, b.Status);
            b.Terrain = new DMesh3();
            Assert.False(b.Compute()); Assert.Equal(TerrainBasinsStatus.InvalidInput, b.Status);
            b.Terrain = RimmedGrid(6, (i, j) => 1.0);
            b.UpAxis = (TerrainUpAxis)7;
            Assert.False(b.Compute()); Assert.Equal(TerrainBasinsStatus.InvalidInput, b.Status);
            b.UpAxis = TerrainUpAxis.Z;
            b.Terrain.SetVertex(10, new Vector3d(1, 1, double.NaN));
            Assert.False(b.Compute()); Assert.Equal(TerrainBasinsStatus.NonFiniteCoordinate, b.Status);
            b.Terrain = RimmedGrid(6, (i, j) => 1.0);
            b.CancelF = () => true;
            Assert.False(b.Compute()); Assert.Equal(TerrainBasinsStatus.Cancelled, b.Status);
        }

        [Fact]
        public void TwoSeparatelyDrainingValleys_AreTwoOutletsAndTwoOpenLakes_NotOne()
        {
            // a strip z = 0, 1, 5, 1, 0 between rims: both ends drain on their own; they never meet below 5
            double[] z = { 0, 1, 5, 1, 0 };
            var m = GridMesh(4, 2, (i, j) => j == 1 ? z[i] : 100.0);
            var b = Run(m);
            int left = 1 * 5 + 0, right = 1 * 5 + 4;
            Assert.True(b.Nodes.Count(n => n.IsOutside) >= 2);
            int a = b.NodeAtLevel(left, 2.0), c = b.NodeAtLevel(right, 2.0);
            Assert.True(a >= 0 && c >= 0 && a != c);
            Assert.True(b.Nodes[a].IsOpen && b.Nodes[c].IsOpen);
            // above the ridge they are one lake
            Assert.Equal(b.NodeAtLevel(left, 6.0), b.NodeAtLevel(right, 6.0));
        }

        [Fact]
        public void TryLevelForVolume_RefusesNaN_OpenAndOutletNodes_AndCancelFNullIsTolerated()
        {
            var b = new TerrainBasins { Terrain = RimmedGrid(8, (i, j) => (i == 4 && j == 4) ? 0.0 : 20.0), CancelF = null };
            Assert.True(b.Compute(), b.Message);
            var pit = b.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0.0);
            Assert.False(b.TryLevelForVolume(pit.Id, double.NaN, out _));
            Assert.True(b.TryLevelForVolume(pit.Id, 1.0, out double lvl)); Assert.True(lvl > 0.0 && lvl < 20.0);
            foreach (var n in b.Nodes.Where(n => n.IsOpen || n.IsOutside)) Assert.False(b.TryLevelForVolume(n.Id, 1.0, out _));
            // a sloping terrain: the node above the bump is open terrain, whatever volume is asked
            var sl = Run(GridMesh(6, 6, (i, j) => i * 10.0 + ((i == 3 && j == 3) ? -35.0 : 0.0)));
            var bump = sl.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == -5.0);
            var op = sl.Nodes[bump.Parent]; Assert.True(op.IsOpen);
            Assert.False(sl.TryLevelForVolume(op.Id, sl.VolumeBelow(op.Id, op.Level + 5.0), out _));
        }

        [Fact]
        public void RootCapacityIsInfinite_AndAClosedRootSolvesTheLevelUpToTheHighestVertex()
        {
            var b = Run(RimmedGrid(8, (i, j) => (i == 4 && j == 4) ? 0.0 : 20.0, 100.0));
            var open = b.Nodes.First(n => n.Parent < 0);
            Assert.True(double.IsPositiveInfinity(b.Capacity(open.Id)));
            // a surface without a boundary (a tetrahedron): its only root is a closed node, and the search range ends at the highest vertex
            var t = new DMesh3();
            t.AppendVertex(new Vector3d(0, 0, 0)); t.AppendVertex(new Vector3d(4, 0, 1)); t.AppendVertex(new Vector3d(0, 4, 2)); t.AppendVertex(new Vector3d(1, 1, 5));
            t.AppendTriangle(0, 2, 1); t.AppendTriangle(0, 1, 3); t.AppendTriangle(1, 2, 3); t.AppendTriangle(2, 0, 3);
            var bt = Run(t);
            var root = bt.Nodes[bt.Roots[0]];
            Assert.False(root.IsOpen);
            double target = bt.VolumeBelow(root.Id, 3.0);
            Assert.True(target > 0.0);
            Assert.True(bt.TryLevelForVolume(root.Id, target, out double lvl, 1e-10));
            Assert.InRange(lvl, 3.0 - 1e-6, 3.0 + 1e-6);
        }

        [Fact]
        public void FarSplitProbe_TieKeyOfEqualHeightsDoesNotDependOnTheTriangleOrder()
        {
            // heights in {0,1}, rim 3, jittered plan positions, triangles reversed: many equal heights, so the tie order of the last sort key matters
            for (int seed = 1; seed <= 6; ++seed) {
                var rnd = new Random(seed);
                var m = GridMesh(12, 12, (i, j) => (i == 0 || j == 0 || i == 12 || j == 12) ? 3.0 : rnd.Next(0, 2));
                foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x + 0.6 * (rnd.NextDouble() - 0.5), p.y + 0.6 * (rnd.NextDouble() - 0.5), p.z)); }
                CheckOrderIndependence(m);
            }
        }

        [Fact]
        public void DeepNestedBasins_NodeAtLevelAgreesWithTheLinearClimb()
        {
            // pits at odd i, ridges at even i with growing heights: the tree is a chain of depth ~D
            int D = 1500, nx = 2 * D;
            var m = GridMesh(nx, 2, (i, j) => (j != 1 || i == 0 || i == nx) ? 1e6 : ((i & 1) == 1 ? 0.0 : i / 2.0));
            var b = Run(m);
            var rnd = new Random(3);
            for (int t = 0; t < 400; ++t) {
                int i = 1 + 2 * rnd.Next(0, D);
                int v = 1 * (nx + 1) + i;
                double level = rnd.Next(0, D + 1) + 0.5;
                int node = b.NodeAtLevel(v, level);
                // linear climb from the leaf that owns the vertex
                int x = b.Nodes.First(n => n.IsLeaf && !n.IsOutside && n.MinVertex == v).Id;
                while (b.Nodes[x].Parent >= 0 && b.Nodes[b.Nodes[x].Parent].Level < level) x = b.Nodes[x].Parent;
                Assert.Equal(x, node);
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+TerrainBasinsTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class TerrainBasinsTests
            {
                [Fact]
                [Trait("Category", "Slow")]   // two 10^6-vertex terrains: the run time of the flat case is compared with the same terrain without a flat
                public void LargePlateauWithManyPits_RunsInLinearTime()
                {
                    // an egg crate: a plateau at height 1 with an isolated pit every third node. The plateau is one flat that touches ~1.1e5 lakes (333 x 333 pits); a quadratic list search would cost
                    // about 5x the run time of the same terrain with the plateau tilted a little (no flat)
                    const int n = 1000;
                    DMesh3 Crate(bool flat) => GridMesh(n, n, (i, j) => (i == 0 || j == 0 || i == n || j == n) ? 5.0 : ((i % 3 == 1 && j % 3 == 1) ? 0.0 : (flat ? 1.0 : 1.0 + 1e-3 * (((i * 7 + j * 13) % 17) + 1))));
                    var warm = Run(GridMesh(60, 60, (i, j) => ((i % 3 == 1 && j % 3 == 1) ? 0.0 : 1.0)));
                    var mFlat = Crate(true); var mRough = Crate(false);
                    var sw = System.Diagnostics.Stopwatch.StartNew(); var bf = Run(mFlat); double tFlat = sw.Elapsed.TotalSeconds;
                    sw.Restart(); var br = Run(mRough); double tRough = sw.Elapsed.TotalSeconds;
                    Assert.Equal(333 * 333, bf.Nodes.Count(x => x.IsLeaf && !x.IsOutside && x.MinHeight == 0.0));
                    Assert.True(tFlat < 3.0 * tRough + 0.5, $"flat {tFlat:F2} s against rough {tRough:F2} s");
                }

                [Fact]
                public void JumpPointers_FollowTheSkewBinaryRule_AndAClimbOverTenToTheFiveLevelsTakesLogSteps()
                {
                    int D = 100000, nx = 2 * D;
                    var m = GridMesh(nx, 2, (i, j) => (j != 1 || i == 0 || i == nx) ? 1e9 : ((i & 1) == 1 ? 0.0 : i / 2.0));
                    var b = Run(m);
                    // the rule, recomputed from the parents alone: jump = jump(jump(p)) if the two gaps below p are equal, else p; a root jumps to itself
                    int n = b.Nodes.Count;
                    var depth = new int[n]; var jump = new int[n];
                    for (int i = n - 1; i >= 0; --i) {
                        int p = b.Nodes[i].Parent;
                        if (p < 0) { jump[i] = i; continue; }
                        depth[i] = depth[p] + 1;
                        int jp = jump[p];
                        jump[i] = (depth[p] - depth[jp] == depth[jp] - depth[jump[jp]]) ? jump[jp] : p;
                    }
                    int maxDepth = 0;
                    for (int i = 0; i < n; ++i) { Assert.Equal(jump[i], b.JumpOf(i)); maxDepth = Math.Max(maxDepth, depth[i]); }
                    Assert.True(maxDepth >= D - 1, "the staircase is a chain of depth ~D");
                    // a climb from the deepest leaf to the top is O(log depth) steps, not O(depth)
                    int worst = 0;
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    for (int i = 1; i < nx; i += 2) {
                        int v = (nx + 1) + i;
                        worst = Math.Max(worst, b.ClimbSteps(v, D + 0.5));
                        Assert.True(b.NodeAtLevel(v, D + 0.5) >= 0);
                    }
                    Assert.True(sw.Elapsed.TotalSeconds < 10.0, "NodeAtLevel for every vertex of a 10^5-deep chain: " + sw.Elapsed.TotalSeconds + " s");
                    Assert.True(worst <= 4 * 17 + 4, "climb steps " + worst + " for depth " + maxDepth);
                }
            }
        }
    }
}
