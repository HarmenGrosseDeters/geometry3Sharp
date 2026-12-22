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

        // a closed block of 60 x 60 cells of 6 with height h as a point cloud: one point at a random place in every cell of the top and
        // the bottom, a lattice on the walls. No gap lets a ball of radius 10 through (two points of neighbouring cells are at most
        // 6 sqrt(5) = 13.4 apart).
        internal static List<Vector3d> Block(int seed, double h)
        {
            const int n = 60; const double s = 6;
            var rnd = new Random(seed);
            var p = new List<Vector3d>();
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    foreach (double z in new[] { 0.0, h })
                        p.Add(new Vector3d((i + rnd.NextDouble()) * s, (j + rnd.NextDouble()) * s, z + 0.05 * rnd.NextDouble()));
            for (int i = 0; i <= n; i++)
                for (double z = 0; z <= h; z += s) {
                    p.Add(new Vector3d(i * s, 0, z)); p.Add(new Vector3d(i * s, n * s, z));
                    p.Add(new Vector3d(0, i * s, z)); p.Add(new Vector3d(n * s, i * s, z));
                }
            return p;
        }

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

        // the size does not switch with the frame or the last bits of alpha (#2965, #3027): one state over translations and adjacent alphas
        [Theory]
        [InlineData(0, 0, 0)]
        [InlineData(-123.4, -765.4, 10.1)]
        [InlineData(324123.4, 5642765.4, -10.1)]
        [InlineData(0.3, 0.7, 0.1)]
        public void SampledBlock_OneSizeOverTranslationsAndAdjacentAlphas(double x, double y, double z)
        {
            List<Vector3d> pts = Block(2, 60);
            var t = new Vector3d(x, y, z);
            var sizes = new List<int> { Wrap(pts).Result.TriangleCount };
            foreach (long ulps in new long[] { -1, 0, 1 }) {
                MeshAlphaWrap w = Wrap(pts.Select(p => p + t), true, BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + ulps));
                Assert.Equal(0, Count(w, "pocket_cells"));
                sizes.Add(w.Result.TriangleCount);
            }
            Assert.True(sizes.Max() <= 1.05 * sizes.Min(), string.Join(" ", sizes));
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
            long postponed = 0;
            for (int k = 0; k < 4; ++k) {
                var w = new MeshAlphaWrap(slot) { RelativeAlpha = 40 * (1 + 0.004 * k), RelativeOffset = 600 };
                Assert.True(w.Compute(), w.Error);
                Assert.Equal(0, Count(w, "steiner_passage"));
                postponed += Count(w, "gates_postponed");
            }
            Assert.True(postponed > 0);     // (the power of the test: without the wait these gates would get points)
        }

        // the rule itself, at every decision of the guard. A gate whose cell's circumcenter keeps alpha from the input is carved only if its
        // whole dual edge does. Otherwise the point belongs to the first point m of the edge at alpha (or to its start if that is closer): at
        // most alpha - offset from m, so at least the offset inside the empty ball around m
        [Theory]
        [InlineData("soup 5", 20.0)]
        [InlineData("soup 17", 20.0)]
        [InlineData("block", 0.0)]
        public void EveryDecision_KeepsTheRuleAndTheSeparation(string input, double relAlpha)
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
                DMesh3 soup = AlphaWrapTests.RandomSoup(int.Parse(input.Substring(5)));
                w = new MeshAlphaWrap(soup) { RelativeAlpha = relAlpha, RelativeOffset = 10 * relAlpha, MaxThreads = 1, CenterInput = false };
                var tree = new DMeshAABBTree3(soup, true);
                distance = x => { tree.FindNearestTriangle(x, out double d2); return Math.Sqrt(d2); };
            }
            var decisions = new List<(Vector3d from, Vector3d to, bool stop, Vector3d p)>();
            w.PassageTestF = (from, to, stop, p) => decisions.Add((from, to, stop, p));
            Assert.True(w.Compute(), w.Error);
            double a = w.UsedAlpha, d = w.UsedOffset, eps = 1e-6 * a;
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
            if (input != "soup 17") Assert.True(stopped > 0);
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
            var w = new MeshAlphaWrap(Block(2, 60)) { Alpha = Alpha, Offset = offset };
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
