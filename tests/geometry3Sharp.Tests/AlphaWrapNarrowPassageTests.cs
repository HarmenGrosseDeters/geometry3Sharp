using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAlphaWrap.GuardNarrowPassages (#2965, #3027): the carving does not slip through a gap of the input that is narrower than
    /// the alpha ball. Before, it could enter a closed sampled body between two points closer than Alpha, carve it out and have it filled
    /// again as a pocket, with the vertices of both sides; which bodies it entered changed with the last bit of the input.
    /// </summary>
    public class AlphaWrapNarrowPassageTests
    {
        const double Alpha = 10, Offset = 1;

        static List<Vector3d> Block(int seed, double h) => AlphaWrapLeakTests.Block(seed, h);

        static MeshAlphaWrap Wrap(IEnumerable<Vector3d> points, bool guard = true, double scale = 1)
        {
            var w = new MeshAlphaWrap(points.ToList()) { Alpha = Alpha * scale, Offset = Offset * scale, GuardNarrowPassages = guard };
            Assert.True(w.Compute(), w.Status + " " + w.Error);
            return w;
        }

        static long Count(MeshAlphaWrap w, string key) { return w.Counts.TryGetValue(key, out long n) ? n : 0; }

        // the two blocks that the unguarded carving enters
        [Theory]
        [InlineData(5, 24.0)]
        [InlineData(2, 60.0)]
        public void SampledBlock_IsNotEntered(int seed, double h)
        {
            List<Vector3d> pts = Block(seed, h);
            MeshAlphaWrap off = Wrap(pts, false), on = Wrap(pts);
            // the power of the test: without the guard the block is carved out and filled again
            Assert.True(Count(off, "pocket_cells") > 1000);
            Assert.True(off.Result.TriangleCount > 1.4 * on.Result.TriangleCount);
            Assert.Equal(0, Count(off, "steiner_passage"));
            Assert.Equal(0, Count(on, "pocket_cells"));
            Assert.True(Count(on, "steiner_passage") > 0);
            AlphaWrapTests.CheckWrap(on, pts);
        }

        // a box shell (edge L, thickness 0) with one square hole of width w in the top, not at the centre
        internal static DMesh3 BoxWithHole(double w, double L = 60)
        {
            var m = new DMesh3();
            void Quad(Vector3d o, Vector3d u, Vector3d v, int n) {
                var id = new int[n + 1, n + 1];
                for (int i = 0; i <= n; i++)
                    for (int j = 0; j <= n; j++)
                        id[i, j] = m.AppendVertex(o + u * (i / (double)n) + v * (j / (double)n));
                for (int i = 0; i < n; i++)
                    for (int j = 0; j < n; j++) {
                        m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                        m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                    }
            }
            Vector3d O = Vector3d.Zero, X = new Vector3d(L, 0, 0), Y = new Vector3d(0, L, 0), Z = new Vector3d(0, 0, L);
            Quad(O, Y, X, 20); Quad(O, X, Z, 20); Quad(O, Z, Y, 20); Quad(X, Y, Z, 20); Quad(Y, Z, X, 20);
            double x0 = 0.47 * L - w / 2, x1 = 0.47 * L + w / 2, y0 = 0.52 * L - w / 2, y1 = 0.52 * L + w / 2;
            void Rect(double ax, double ay, double bx, double by) { Quad(new Vector3d(ax, ay, L), new Vector3d(bx - ax, 0, 0), new Vector3d(0, by - ay, 0), 10); }
            Rect(0, 0, L, y0); Rect(0, y1, L, L); Rect(0, y0, x0, y1); Rect(x1, y0, L, y1);
            return m;
        }

        // the guard closes nothing that the ball fits through: an opening whose center keeps more than alpha + offset (11) from the input is
        // entered, one narrower than the ball (10) is not
        // (these holes are not entered without the guard either: the power against the leak is in SampledBlock_IsNotEntered)
        [Theory]
        [InlineData(14.0, false)]
        [InlineData(18.0, false)]
        [InlineData(19.8, false)]
        [InlineData(22.4, true)]
        [InlineData(24.0, true)]
        [InlineData(40.0, true)]
        public void Hole_IsEnteredIfTheBallFits(double width, bool entered)
        {
            DMesh3 box = BoxWithHole(width);
            var w = new MeshAlphaWrap(box) { Alpha = Alpha, Offset = Offset };
            Assert.True(w.Compute(), w.Error);
            AlphaWrapTests.CheckWrap(w, AlphaWrapTests.Vertices(box));
            double volume = MeshMeasurements.VolumeArea(w.Result, w.Result.TriangleIndices(), w.Result.GetVertex).x;
            // (the wrap of the closed box has about 62^3, a wrap of its shell about 2 offsets times 6 faces, more in the corners)
            Assert.True(entered ? volume < 0.45 * 216000 : volume > 216000, $"volume {volume}");
        }

        // closed rooms (n x n, edge L) under a slab of thickness 10 with one square tunnel of width w into each room, none centred
        static DMesh3 RoomsWithTunnels(double w, int n = 3, double L = 44, double T = 10)
        {
            var m = new DMesh3();
            void Quad(Vector3d o, Vector3d u, Vector3d v, int k) {
                var id = new int[k + 1, k + 1];
                for (int i = 0; i <= k; i++)
                    for (int j = 0; j <= k; j++) id[i, j] = m.AppendVertex(o + u * (i / (double)k) + v * (j / (double)k));
                for (int i = 0; i < k; i++)
                    for (int j = 0; j < k; j++) {
                        m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                        m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                    }
            }
            Vector3d X = new Vector3d(n * L, 0, 0), Y = new Vector3d(0, n * L, 0), Z = new Vector3d(0, 0, L + T);
            Quad(Vector3d.Zero, Y, X, 8 * n);
            for (int i = 0; i <= n; i++) { Quad(new Vector3d(i * L, 0, 0), Y, Z, 8 * n); Quad(new Vector3d(0, i * L, 0), X, Z, 8 * n); }
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    double x0 = (i + 0.5) * L + 0.7 * i - 0.4 * j - w / 2, y0 = (j + 0.5) * L - 0.3 * i + 0.6 * j - w / 2, x1 = x0 + w, y1 = y0 + w;
                    foreach (double z in new[] { L, L + T }) {
                        void Rect(double ax, double ay, double bx, double by) { Quad(new Vector3d(ax, ay, z), new Vector3d(bx - ax, 0, 0), new Vector3d(0, by - ay, 0), 5); }
                        Rect(i * L, j * L, (i + 1) * L, y0); Rect(i * L, y1, (i + 1) * L, (j + 1) * L);
                        Rect(i * L, y0, x0, y1); Rect(x1, y0, (i + 1) * L, y1);
                    }
                    Vector3d h = new Vector3d(0, 0, T), u = new Vector3d(w, 0, 0), v = new Vector3d(0, w, 0);
                    Quad(new Vector3d(x0, y0, L), u, h, 4); Quad(new Vector3d(x0, y1, L), u, h, 4);
                    Quad(new Vector3d(x0, y0, L), v, h, 4); Quad(new Vector3d(x1, y0, L), v, h, 4);
                }
            return m;
        }

        // where the ball fits, the guard changes nothing, although the dual edges in the tunnels come closer than alpha to the walls (the guard
        // that looked at the dual edge alone stopped here, and one of 150 real models got a different shape at every setting for it)
        [Theory]
        [InlineData(20.4)]
        [InlineData(21.2)]
        [InlineData(21.6)]
        [InlineData(22.4)]
        public void Tunnels_WideEnoughForTheBall_AreLeftAlone(double width)
        {
            DMesh3 rooms = RoomsWithTunnels(width);
            MeshAlphaWrap Run(DMesh3 m, bool guard, double s = 1, int threads = 0, int window = 256) {
                var w = new MeshAlphaWrap(m) { Alpha = Alpha * s, Offset = Offset * s, GuardNarrowPassages = guard, MaxThreads = threads, RoundWindow = window };
                Assert.True(w.Compute(), w.Error);
                return w;
            }
            MeshAlphaWrap on = Run(rooms, true), off = Run(rooms, false);
            Assert.Equal(0, Count(on, "steiner_passage"));
            string hash = AlphaWrapManifoldStepTests.Hash(on.Result);
            Assert.Equal(AlphaWrapManifoldStepTests.Hash(off.Result), hash);
            Assert.Equal(hash, AlphaWrapManifoldStepTests.Hash(Run(rooms, true, 1, 1).Result));
            Assert.Equal(AlphaWrapManifoldStepTests.Hash(Run(rooms, false, 1, 1, 0).Result), AlphaWrapManifoldStepTests.Hash(Run(rooms, true, 1, 1, 0).Result));
            Similarity big = Similarity.ByName(Similarity.Names().Select(o => (string)o[0]).First(n => Similarity.ByName(n).IsExact && Similarity.ByName(n).Scale != 1));
            var moved = new DMesh3(rooms);
            foreach (int v in moved.VertexIndices()) moved.SetVertex(v, big.Apply(moved.GetVertex(v)));
            Assert.Equal("", Invariance.Difference(on.Result, Invariance.MappedBack(Run(moved, true, big.Scale).Result, big)));
        }

        // and tunnels narrower than the ball stay closed
        [Fact]
        public void Tunnels_NarrowerThanTheBall_StayClosed()
        {
            foreach (double width in new[] { 18.8, 19.8 })
                foreach (double e in new[] { 0, 4.5e-16, 1e-9, 1e-6 }) {
                    var w = new MeshAlphaWrap(RoomsWithTunnels(width)) { Alpha = Alpha * (1 + e), Offset = Offset };
                    Assert.True(w.Compute(), w.Error);
                    double volume = MeshMeasurements.VolumeArea(w.Result, w.Result.TriangleIndices(), w.Result.GetVertex).x;
                    Assert.True(volume > 0.98 * 132 * 132 * 54, width + " " + volume);
                }
        }

        // the search on its own, between random places among random points and triangles: a way it returns starts and ends where it was asked and keeps
        // r on every segment (by brute force over the primitives), also where the last allowed split is not enough; the 2^k scales agree
        [Fact]
        public void WayAround_EveryWayKeepsTheDistance()
        {
            var rnd = new Random(7);
            int found = 0, split = 0, refused = 0;
            for (int trial = 0; trial < 60; ++trial) {
                Vector3d Next() => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * 10;
                List<Vector3d> points = Enumerable.Range(0, 40).Select(_ => Next()).ToList(), tris = new List<Vector3d>();
                for (int k = 0; k < 6; ++k) { Vector3d o = Next(); tris.Add(o); tris.Add(o + 0.1 * Next()); tris.Add(o + 0.1 * Next()); }
                const double s = 1024;
                var oracle = new AlphaWrapOracle(tris, points);
                var scaled = new AlphaWrapOracle(tris.Select(p => s * p).ToList(), points.Select(p => s * p).ToList());
                for (int k = 0; k < 60; ++k) {
                    Vector3d a = Next(), b = Next();
                    double r = 0.6 + 0.8 * rnd.NextDouble();
                    if (oracle.IsCloserThan(a, r) || oracle.IsCloserThan(b, r)) continue;
                    int depth = k % (MeshAlphaWrap.PassageWayDepth + 1);
                    List<Vector3d> way = new List<Vector3d> { a }, big = new List<Vector3d> { s * a };
                    bool ok = MeshAlphaWrap.WayAround(oracle, a, b, r, depth, way);
                    Assert.Equal(ok, MeshAlphaWrap.WayAround(scaled, s * a, s * b, s * r, depth, big));
                    if (!ok) { refused++; continue; }
                    found++;
                    if (way.Count > 2) split++;
                    Assert.Equal(b, way[way.Count - 1]);
                    Assert.True(way.Count <= 1 + (1 << depth));
                    Assert.Equal(way.Select(p => s * p), big);
                    for (int i = 0; i + 1 < way.Count; ++i) Assert.True(oracle.FirstEntryBruteForce(way[i], way[i + 1], r * (1 - 1e-12)) < 0, "a segment comes too close");
                }
            }
            // an end that is not finite is no way (the oracle finds nothing near such a segment)
            var one = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { Vector3d.Zero });
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
                foreach (Vector3d end in new[] { new Vector3d(bad, 0, 0), new Vector3d(5, 5, bad) }) {
                    Assert.False(MeshAlphaWrap.WayAround(one, end, new Vector3d(5, 0, 0), 1, 4, null));
                    Assert.False(MeshAlphaWrap.WayAround(one, new Vector3d(5, 0, 0), end, 1, 4, null));
                }
            Assert.True(found > 100 && split > 50 && refused > 100, found + " " + split + " " + refused);
        }

        // the guard measures with the local alpha of AlphaField: with a field of 6 the hole of 15 is entered (7.5 > 6 + 1), that of 11.4 is not
        [Theory]
        [InlineData(15.0, true)]
        [InlineData(11.4, false)]
        public void Hole_LocalAlphaOfTheField(double width, bool entered)
        {
            DMesh3 box = BoxWithHole(width, 44);
            var w = new MeshAlphaWrap(box) { Alpha = Alpha, Offset = Offset, AlphaField = p => 6 };
            Assert.True(w.Compute(), w.Error);
            AlphaWrapTests.CheckWrap(w, AlphaWrapTests.Vertices(box));
            double volume = MeshMeasurements.VolumeArea(w.Result, w.Result.TriangleIndices(), w.Result.GetVertex).x;
            Assert.True(entered ? volume < 0.45 * 85000 : volume > 85000, $"volume {volume}");
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void InvariantOverSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            List<Vector3d> pts = Block(5, 24), moved = pts.Select(s.Apply).ToList();
            MeshAlphaWrap w0 = Wrap(pts), w = Wrap(moved, true, s.Scale);
            Assert.True(Count(w0, "steiner_passage") > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result, true));
            Assert.Equal(0, Count(w, "pocket_cells"));
            if (s.IsExact) {
                Assert.Equal(Count(w0, "steiner_passage"), Count(w, "steiner_passage"));
                Assert.Equal("", Invariance.Difference(w0.Result, Invariance.MappedBack(w.Result, s)));
            } else
                Assert.InRange(w.Result.TriangleCount, 0.95 * w0.Result.TriangleCount, 1.05 * w0.Result.TriangleCount);
        }

        // the points of the guard are placed in the parallel rounds: the same result for every thread count, on a reused instance, and
        // each round equals the serial order (ValidateRounds); the serial loop (RoundWindow 0) has the guard too
        [Fact]
        public void DeterministicReusableAndSerialLoop()
        {
            List<Vector3d> pts = Block(5, 24);
            MeshAlphaWrap w0 = Wrap(pts);
            string h = AlphaWrapManifoldStepTests.Hash(w0.Result);
            long points = Count(w0, "steiner_passage");
            Assert.True(points > 0);
            Assert.True(w0.Compute());
            Assert.Equal(h, AlphaWrapManifoldStepTests.Hash(w0.Result));
            Assert.Equal(points, Count(w0, "steiner_passage"));
            foreach (int threads in new[] { 1, 2, 4 }) {
                var w = new MeshAlphaWrap(pts) { Alpha = Alpha, Offset = Offset, MaxThreads = threads, ValidateRounds = threads == 4 };
                Assert.True(w.Compute(), w.Error);
                Assert.Equal(h, AlphaWrapManifoldStepTests.Hash(w.Result));
                if (threads == 4) Assert.Equal(0, w.Counts["round_check_mismatches"]);
            }
            var serial = new MeshAlphaWrap(pts) { Alpha = Alpha, Offset = Offset, RoundWindow = 0 };
            Assert.True(serial.Compute(), serial.Error);
            Assert.True(Count(serial, "steiner_passage") > 0);
            Assert.Equal(0, Count(serial, "pocket_cells"));
            AlphaWrapTests.CheckWrap(serial, pts);
        }

        // the option can change between two runs of one instance: each run gives the wrap of a new instance
        [Theory]
        [InlineData(0)]
        [InlineData(256)]
        public void TheOptionChangesOnAReusedInstance(int roundWindow)
        {
            List<Vector3d> small = Block(5, 24), large = Block(5, 36);
            string New(List<Vector3d> pts, bool guard)
            {
                var n = new MeshAlphaWrap(pts) { Alpha = Alpha, Offset = Offset, RoundWindow = roundWindow, GuardNarrowPassages = guard };
                Assert.True(n.Compute(), n.Error);
                return AlphaWrapManifoldStepTests.Hash(n.Result);
            }
            var w = new MeshAlphaWrap(small) { Alpha = Alpha, Offset = Offset, RoundWindow = roundWindow };
            foreach (var (pts, guard) in new[] { (small, false), (small, true), (large, false), (large, true), (small, true) }) {
                w.Points = pts; w.GuardNarrowPassages = guard;
                Assert.True(w.Compute(), w.Error);
                Assert.Equal(New(pts, guard), AlphaWrapManifoldStepTests.Hash(w.Result));
            }
            Assert.True(Count(w, "steiner_passage") > 0);
        }

        // the points of the guard keep the separation of the other rules (the angle bound of the class doc)
        [Theory]
        [InlineData(2)]
        [InlineData(3)]
        public void Block_KeepsTheSeparationBound(int seed)
        {
            MeshAlphaWrap w = Wrap(Block(seed, 60));
            Assert.True(Count(w, "steiner_passage") > 5);
            Assert.Equal(0, Count(w, "rejected_points"));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result, true));
            AlphaWrapTests.AssertSeparationBound(w, "block " + seed);
        }

        // without a gap the guard changes nothing: a dead end (a concave corner) is no gap, and a gate that only looks like one waits
        // until the open space is carved. (Before, the wrap of these inputs was the same: the pins of AlphaWrapRoundsTests)
        [Theory]
        [InlineData(1, 20.0)]
        [InlineData(1, 60.0)]
        [InlineData(17, 20.0)]
        [InlineData(17, 60.0)]
        [InlineData(42, 20.0)]
        [InlineData(42, 60.0)]
        public void NoGap_BitIdentical(int seed, double relAlpha)
        {
            DMesh3 soup = AlphaWrapTests.RandomSoup(seed);
            var on = new MeshAlphaWrap(soup) { RelativeAlpha = relAlpha, RelativeOffset = 10 * relAlpha };
            var off = new MeshAlphaWrap(soup) { RelativeAlpha = relAlpha, RelativeOffset = 10 * relAlpha, GuardNarrowPassages = false };
            Assert.True(on.Compute(), on.Error);
            Assert.True(off.Compute(), off.Error);
            Assert.Equal(0, Count(on, "steiner_passage"));
            Assert.Equal(AlphaWrapManifoldStepTests.Hash(off.Result), AlphaWrapManifoldStepTests.Hash(on.Result));
        }

        // concave edges are dead ends: no point of the guard in a slot, over adjacent alphas
        [Fact]
        public void ConcaveEdges_GetNoPoints()
        {
            DMesh3 slot = TetMeshCreaseTests.BuildSlotUnion();
            long ways = 0;
            for (int k = 0; k < 4; ++k) {
                var w = new MeshAlphaWrap(slot) { RelativeAlpha = 40 * (1 + 0.004 * k), RelativeOffset = 600 };
                w.PassageWayF = way => System.Threading.Interlocked.Increment(ref ways);
                Assert.True(w.Compute(), w.Error);
                Assert.Equal(0, Count(w, "steiner_passage"));
            }
            Assert.True(ways > 0);     // (the power of the test: without the search and the wait these gates would get points)
        }

        // the rule itself, at every decision of the guard. A gate whose cell's circumcenter keeps alpha from the input is carved only if its
        // whole dual edge does. Otherwise the point belongs to the first point m of the edge at alpha (or to its start if that is closer): at
        // most alpha - offset from m, so at least the offset inside the empty ball around m
        [Theory]
        [InlineData("soup 5", 20.0, false)]
        [InlineData("soup 5", 20.0, true)]
        [InlineData("soup 17", 20.0, false)]
        [InlineData("tunnels 19.8", 0, false)]
        [InlineData("tunnels 21.2", 0, false)]
        [InlineData("tunnels 21.2", 0, true)]
        [InlineData("block", 0.0, false)]
        [InlineData("block", 0.0, true)]
        public void EveryDecision_KeepsTheRuleAndTheSeparation(string input, double relAlpha, bool serialLoop)
        {
            // (the test measures in the frame of the input)
            MeshAlphaWrap w;
            Func<Vector3d, double> distance;
            if (input == "block") {
                List<Vector3d> pts = Block(5, 24);
                w = new MeshAlphaWrap(pts) { Alpha = Alpha, Offset = Offset, MaxThreads = 1, CenterInput = false };
                var grid = new PointHashGrid3d<int>(Alpha, -1);
                for (int k = 0; k < pts.Count; ++k) grid.InsertPoint(k, pts[k]);
                distance = x => {
                    KeyValuePair<int, double> near = grid.FindNearestInRadius(x, 1.5 * Alpha, k => x.Distance(pts[k]));
                    return near.Key < 0 ? 1.5 * Alpha : near.Value;
                };
            } else {
                bool tunnels = input.StartsWith("tunnels");
                DMesh3 soup = tunnels ? RoomsWithTunnels(double.Parse(input.Substring(8), System.Globalization.CultureInfo.InvariantCulture))
                    : AlphaWrapTests.RandomSoup(int.Parse(input.Substring(5)));
                w = tunnels ? new MeshAlphaWrap(soup) { Alpha = Alpha, Offset = Offset, MaxThreads = 1, CenterInput = false }
                    : new MeshAlphaWrap(soup) { RelativeAlpha = relAlpha, RelativeOffset = 10 * relAlpha, MaxThreads = 1, CenterInput = false };
                var tree = new DMeshAABBTree3(soup, true);
                distance = x => { tree.FindNearestTriangle(x, out double d2); return Math.Sqrt(d2); };
            }
            if (serialLoop) w.RoundWindow = 0;
            var decisions = new List<(Vector3d from, Vector3d to, bool stop, Vector3d p)>();
            // a way found by the guard: it starts where the ball has been (a center that kept alpha, or outside), it keeps alpha, and it
            // ends in the center of the next decision
            var reached = new HashSet<Vector3d>();
            List<Vector3d> way = null;
            var ways = new List<(List<Vector3d> points, Vector3d to, bool stop)>();
            w.PassageWayF = v => way = v;
            w.PassageTestF = (from, to, stop, p) => {
                if (way != null) {
                    Assert.True(reached.Contains(way[0]) || distance(way[0]) >= w.UsedAlpha && way[0] == from, "the start of a way was not reached");
                    ways.Add((way, to, stop));
                }
                if (way == null) decisions.Add((from, to, stop, p));
                if (!stop) reached.Add(to);
                way = null;
            };
            Assert.True(w.Compute(), w.Error);
            double a = w.UsedAlpha, d = w.UsedOffset, eps = 1e-6 * a;
            foreach (var x in ways) {
                Assert.False(x.stop);
                Assert.Equal(x.to, x.points[x.points.Count - 1]);
                for (int i = 0; i + 1 < x.points.Count; ++i)
                    for (int k = 0; k <= 32; ++k)
                        Assert.True(distance(x.points[i] + k / 32.0 * (x.points[i + 1] - x.points[i])) >= a - eps, "a way comes too close");
            }
            int stopped = 0, free = 0, deadEnds = 0;
            foreach (var x in decisions) {
                const int n = 64;
                double length = x.from.Distance(x.to), least = double.MaxValue;
                int first = -1;
                for (int k = 0; k <= n; ++k) {
                    double dk = distance(x.from + k / (double)n * (x.to - x.from));
                    least = Math.Min(least, dk);
                    if (dk < a - eps && first < 0) first = k;
                }
                if (!x.stop) {
                    if (first < 0) { free++; continue; }
                    deadEnds++;
                    Assert.True(distance(x.to) < a, "carved through a gap");
                    continue;
                }
                stopped++;
                Assert.True(distance(x.to) >= a - eps, "a dead end was stopped");
                Assert.InRange(distance(x.p), d - eps, d + eps);
                // m: the start, or by bisection between the last sample that keeps alpha and the first that does not
                double tm = 0;
                if (distance(x.from) > a) {
                    if (first < 0) {    // (the edge reaches alpha between two samples)
                        Assert.True(least <= a + 0.5 * length / n + eps);
                        continue;
                    }
                    double lo = (first - 1) / (double)n, hi = first / (double)n;
                    for (int k = 0; k < 40; ++k) {
                        double mid = 0.5 * (lo + hi);
                        if (distance(x.from + mid * (x.to - x.from)) > a) lo = mid; else hi = mid;
                    }
                    tm = hi;
                }
                Assert.InRange((x.from + tm * (x.to - x.from)).Distance(x.p), 0, a - d + eps);
            }
            Assert.True(free > 100 && deadEnds > 10, free + " " + deadEnds);
            if (input == "block") Assert.True(stopped > 0);
            if (input == "soup 5" || input == "tunnels 21.2") Assert.True(ways.Count > 0, ways.Count + " ways");
        }

        // a postponed gate is decided only when no other gate is left: no round of the parallel loop mixes both, also if a round takes every
        // gate, and a gate that has to wait stays in the queue
        [Theory]
        [InlineData(1, 24.0)]
        [InlineData(9, 60.0)]       // (gates of one round clash here)
        public void PostponedGates_WaitForTheOthersInTheRounds(int seed, double h)
        {
            var w = new MeshAlphaWrap(Block(seed, h)) { Alpha = Alpha, Offset = Offset, RoundQueueDivisor = 1 };
            int ordinary = 0, postponed = 0;
            w.RoundKindsF = (o, p, lost) => {
                Assert.True(o == 0 || p == 0, o + " and " + p);
                Assert.Equal(0, lost);
                if (o > 0) ordinary++;
                if (p > 0) postponed++;
            };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(0, Count(w, "rejected_points"));
            Assert.True(ordinary > 10 && postponed > 0, ordinary + " " + postponed);
        }

        // the guard also works where the offset is a large part of alpha, down to alpha = 2 * offset
        [Theory]
        [InlineData(2.5)]
        [InlineData(4)]
        public void LargeOffsets_BelowHalfOfAlpha_AreGuarded(double offset)
        {
            var w = new MeshAlphaWrap(Block(2, 60)) { SkipNearFacets = false, Alpha = Alpha, Offset = offset };
            Assert.True(w.Compute(), w.Error);
            Assert.True(Count(w, "steiner_passage") > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result, true));
            AlphaWrapTests.AssertSeparationBound(w, "offset " + offset);
        }

        // no effect where the offset is not small against alpha (the separation argument needs it)
        [Fact]
        public void LargeOffset_NoEffect()
        {
            List<Vector3d> pts = Block(2, 60);
            var on = new MeshAlphaWrap(pts) { Alpha = Alpha, Offset = Alpha / 2 };
            var off = new MeshAlphaWrap(pts) { Alpha = Alpha, Offset = Alpha / 2, GuardNarrowPassages = false };
            Assert.True(on.Compute(), on.Error);
            Assert.True(off.Compute(), off.Error);
            Assert.Equal(0, Count(on, "steiner_passage"));
            Assert.Equal(0, Count(on, "gates_postponed"));
            Assert.Equal(AlphaWrapManifoldStepTests.Hash(off.Result), AlphaWrapManifoldStepTests.Hash(on.Result));
        }

        // MeshRobustRepair hands its option on
        [Fact]
        public void RobustRepair_HandsTheOptionOn()
        {
            Assert.True(new MeshRobustRepair(new DMesh3()).WrapGuardNarrowPassages);
            foreach (bool guard in new[] { true, false }) {
                var r = new MeshRobustRepair(AlphaWrapTests.RandomSoup(17)) { ExactResolve = false, SolidifyResolution = 4, SkipSolidifyForTests = true, RepairF = x => new DMesh3(),
                    WrapRelativeAlpha = 20, WrapRelativeOffset = 200, MinVolumeIoU = 0, WrapGuardNarrowPassages = guard };
                r.Apply();
                Assert.NotNull(r.AlphaWrap);
                Assert.Equal(guard, r.AlphaWrap.GuardNarrowPassages);
            }
        }
    }
}
