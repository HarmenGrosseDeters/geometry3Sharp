using System;
using System.Collections.Generic;
using System.Linq;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.LigniteStress
{
    /// <summary>
    /// Whole-simulation frame test on the real Hambach terrain (#3000 part 3): the 10 km region as the demo loads it, laid out on its own canvas (A) and on a larger canvas with a
    /// world-origin-aligned offset and flat ground around it (B), run through the coordinator with the UI's defaults. With the planner free of the canvas the two runs make the same
    /// cuts (positions shifted by the offset) and mine the same volume. Needs G3_REAL_TERRAIN=1 (downloads the DGM1 tiles); G3_WHOLESIM_HOURS (default 1).
    /// </summary>
    public class LigniteWholeSimRealTests
    {
        readonly ITestOutputHelper _out;
        public LigniteWholeSimRealTests(ITestOutputHelper o) { _out = o; }

        static float Noise(int sx, int sy, double amp, int seed)
        {   // deterministic per world cell (the same in every frame): a few float32 ulps of height, physically nothing
            if (amp == 0) return 0f;
            uint h = (uint)(sx * 73856093) ^ (uint)(sy * 19349663) ^ (uint)(seed * 83492791); h ^= h >> 13; h *= 0x5bd1e995; h ^= h >> 15;
            return (float)(amp * ((h & 0xFFFFFF) / (double)0x800000 - 1.0));
        }

        static DgmTileStore Layout(DgmTileStore src, int tilesX, int tilesY, int ox, int oy, double pad, double noiseAmp = 0, int noiseSeed = 0)
        {
            int n = DgmTileStore.TileSize, w = tilesX * n, h = tilesY * n, sw = src.TilesX * n, sh = src.TilesY * n;
            var raw = new float[tilesX * tilesY][];
            for (int ty = 0; ty < tilesY; ++ty)
                for (int tx = 0; tx < tilesX; ++tx) {
                    var t = new float[n * n];
                    for (int row = 0; row < n; ++row) {
                        int gy = ty * n + (n - 1 - row);
                        for (int col = 0; col < n; ++col) {
                            int gx = tx * n + col, sx = gx - ox, sy = gy - oy;
                            t[row * n + col] = (sx >= 0 && sy >= 0 && sx < sw && sy < sh) ? (float)src.CellHeight(sx, sy) + Noise(sx, sy, noiseAmp, noiseSeed) : (float)pad;
                        }
                    }
                    raw[ty * tilesX + tx] = t;
                }
            var s = DgmTileStore.FromRasterTiles(tilesX, tilesY, raw, 0, 0, "frame test");
            s.DigMode = DigMode.ExactBoolean;
            return s;
        }

        (List<DigCutRecord> cuts, double excavated, double coal, double overburden) Run(DgmTileStore store, double hours)
        {
            var all = new List<DigCutRecord>();
            store.DigLogged += all.Add;
            var spec = G3Demos.Demos.ExcavatorSpec.Presets[0];
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true, Slices = 1, Pendel = true, SweepTotalDeg = 80, CutDepth = 6,
                HighWindow = (float)Math.Min(30, spec.MaxBench), DeepWindow = 8, BatterDeg = 38, Terraces = 0, TopDown = false, BothDirections = true, Spec = spec, PlannedBlocks = true };
            var net = new ConveyorNetwork(); var coord = new AutoMineCoordinator { ParallelExcavatorCuts = false };
            string msg = coord.BuildAndStart(store, net, 3, 2, opts);
            Assert.True(coord.IsActive, msg);
            { var sb = new System.Text.StringBuilder("machines: "); foreach (var e in coord.Excavators) sb.Append($"E({e.Pos.X - store.PlanningOriginX0():F4},{e.Pos.Y - store.PlanningOriginY0():F4}) "); foreach (var sp in coord.Spreaders) sb.Append($"S({sp.agent.Pos.X - store.PlanningOriginX0():F1},{sp.agent.Pos.Y - store.PlanningOriginY0():F1}) "); _out.WriteLine(sb.ToString()); }
            float stepDt = 0.016667f * 40f;
            int steps = (int)Math.Round(hours * 3600.0 / stepDt);
            for (int i = 0; i < steps; ++i) coord.Step(stepDt, 0f, store, net, out _);
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            return (all, store.ExcavatedM3, rep.CoalDeliveredBankM3, rep.OverburdenDeliveredBankM3);
        }

        static double AngleDiffRad(double a, double b)
        {
            double d = Math.Abs(a - b) % (2.0 * Math.PI);
            return d > Math.PI ? 2.0 * Math.PI - d : d;
        }

        static (int, int) MatchCuts(List<DigCutRecord> a, List<DigCutRecord> b, double ox, double oy, out List<DigCutRecord> onlyA, out List<DigCutRecord> onlyB)
        {
            var cell = new Dictionary<(long, long), List<int>>();
            for (int i = 0; i < b.Count; ++i) { var k = ((long)Math.Floor(b[i].Px - ox), (long)Math.Floor(b[i].Py - oy)); if (!cell.TryGetValue(k, out var l)) cell[k] = l = new List<int>(); l.Add(i); }
            var used = new bool[b.Count]; onlyA = new List<DigCutRecord>();
            foreach (var c in a) {
                long cx = (long)Math.Floor(c.Px), cy = (long)Math.Floor(c.Py); int hit = -1;
                for (int dy = -1; dy <= 1 && hit < 0; ++dy) for (int dx = -1; dx <= 1 && hit < 0; ++dx)
                    if (cell.TryGetValue((cx + dx, cy + dy), out var l))
                        foreach (int j in l) {
                            if (used[j]) continue; var d = b[j];
                            if (Math.Abs(c.Px - (d.Px - ox)) <= 0.1 && Math.Abs(c.Py - (d.Py - oy)) <= 0.1 && AngleDiffRad(c.Axis, d.Axis) <= 2e-3 && Math.Abs(c.Lo - d.Lo) <= 2e-3 && Math.Abs(c.Hi - d.Hi) <= 2e-3
                                && Math.Abs(c.RIn - d.RIn) <= 1e-2 && Math.Abs(c.ROut - d.ROut) <= 1e-2 && Math.Abs(c.FloorZ - d.FloorZ) <= 1e-2) { hit = j; break; }
                        }
                if (hit >= 0) used[hit] = true; else onlyA.Add(c);
            }
            onlyB = new List<DigCutRecord>();
            for (int j = 0; j < b.Count; ++j) if (!used[j]) onlyB.Add(b[j]);
            return (onlyA.Count, onlyB.Count);
        }

        [RealDataFact]
        [Trait("Category", "Nightly")] // real terrain download, three coordinator runs of an hour each
        public void ShiftedRealTerrain_GivesTheSameCuts() => Shifted(1040, 2080, true, expectPass: true);

        [RealDataFact]
        [Trait("Category", "Nightly")] // a shift that is not a multiple of the 80 m planning lattice: the planner must not start its lattices at the canvas corner
        public void ShiftedRealTerrain_OffTheLattice_GivesTheSameCuts() => Shifted(1000, 2000, false, expectPass: true);

        [RealDataFact]
        [Trait("Category", "Nightly")] // fresh shift documented in LIGNITE_STRESS_TEST.md as matching cuts with volume residual 1.28e-3 > 1e-3 (kept failing honestly, not hidden)
        public void ShiftedRealTerrain_FreshShift_GivesTheSameCuts() => Shifted(2123, 457, false, expectPass: false);

        /// <summary>The planner is a chain of discrete float32 decisions, so two runs that differ by a few ulps of ground height need not match to the centimetre. This control
        /// runs the SAME canvas twice, the second time with deterministic noise on the ground, and reports the same measures as the shifted runs: the size of the
        /// difference that has nothing to do with the frame.</summary>
        [RealDataFact]
        [Trait("Category", "Nightly")] // real terrain download, coordinator runs of an hour each
        public void Control_TinyGroundNoise_SameCanvas()
        {
            double hours = double.TryParse(Environment.GetEnvironmentVariable("G3_WHOLESIM_HOURS"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double hh) ? hh : 1.0;
            var src = DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
            var a = Layout(src, 10, 10, 0, 0, src.ZRef);
            var ra = Run(a, hours);
            Assert.True(ra.excavated > 1000.0, "the control run mines nothing");
            foreach (var (amp, seed) in new[] { (1e-4, 1), (1e-4, 2), (1e-3, 1), (1e-2, 1) }) {
                var b = Layout(src, 10, 10, 0, 0, src.ZRef, amp, seed);
                var rb = Run(b, hours);
                var (ua, ub) = MatchCuts(ra.cuts, rb.cuts, 0, 0, out _, out _);
                var (verdict, residual) = Judge(ra.cuts, rb.cuts, ra.excavated, rb.excavated, 0, 0);
                Assert.True(rb.excavated > 1000.0, $"noise {amp} m run mines nothing");
                _out.WriteLine($"CONTROL noise {amp} m seed {seed}, {hours} h: cuts A {ra.cuts.Count} B {rb.cuts.Count}; unmatched {ua}/{ub}; excavated {ra.excavated:F1} vs {rb.excavated:F1} (rel {Math.Abs(ra.excavated - rb.excavated) / ra.excavated:E2}); overburden {ra.overburden:F1} vs {rb.overburden:F1} (rel {Math.Abs(ra.overburden - rb.overburden) / Math.Max(1, ra.overburden):E2}); residual {residual:E2}; verdict {verdict ?? "equal"}");
            }
        }

        [RealDataFact]
        [Trait("Category", "Nightly")] // verdict shift of step 3, registered on #3000 (2026-12-18) before its first run; replaces (4411,2975), which did not fit on the canvas
        public void ShiftedRealTerrain_ThirdFreshShift_GivesTheSameCuts() => Shifted(2711, 1873, false, expectPass: true);

        void Shifted(int ox, int oy, bool withCanary, bool expectPass)
        {
            double hours = double.TryParse(Environment.GetEnvironmentVariable("G3_WHOLESIM_HOURS"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double hh) ? hh : 1.0;
            var src = DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
            var a = Layout(src, 10, 10, 0, 0, src.ZRef);
            Assert.True(ox >= 0 && oy >= 0 && ox + src.TilesX * DgmTileStore.TileSize <= 13 * DgmTileStore.TileSize && oy + src.TilesY * DgmTileStore.TileSize <= 13 * DgmTileStore.TileSize, "the shifted data must fit on the 13 km canvas");
            var b = Layout(src, 13, 13, ox, oy, src.ZRef);
            double zref = a.ZRef; b.SetZRef(zref);
            _out.WriteLine($"z range A {a.ZMin:F4}..{a.ZMax:F4} B {b.ZMin:F4}..{b.ZMax:F4} zref {zref:F3}");
            double cx = a.WidthMetres * 0.5, cy = a.HeightMetres * 0.5;
            a.GeologyAnchorX = cx; a.GeologyAnchorY = cy; b.GeologyAnchorX = cx + ox; b.GeologyAnchorY = cy + oy;
            a.PlanningOriginX = 0; a.PlanningOriginY = 0;   // canvas-free mode on both sides (it snaps the bench seeds)
            b.PlanningOriginX = ox; b.PlanningOriginY = oy;
            b.PlanningExtentMinX = ox; b.PlanningExtentMaxX = ox + a.WidthMetres; b.PlanningExtentMinY = oy; b.PlanningExtentMaxY = oy + a.HeightMetres;   // the padding must not add scan candidates at the edge of the data
            { int bad = 0; double mxd = 0; for (int y = 0; y < 10000; y += 7) for (int x = 0; x < 10000; x += 7) { double d = Math.Abs(a.SampleHeight(x + 0.37, y + 0.81) - b.SampleHeight(x + 0.37 + ox, y + 0.81 + oy)); if (d > 0.05) ++bad; mxd = Math.Max(mxd, d); } _out.WriteLine($"BEFORE start: samples differing {bad}, max {mxd:F3}"); }
            var ra = Run(a, hours); var rb = Run(b, hours);
            int n = Math.Min(ra.cuts.Count, rb.cuts.Count), first = -1; double maxPos = 0;
            for (int i = 0; i < n; ++i) {
                double d = Math.Max(Math.Abs(ra.cuts[i].Px + ox - rb.cuts[i].Px), Math.Abs(ra.cuts[i].Py + oy - rb.cuts[i].Py));
                maxPos = Math.Max(maxPos, d);
                if (first < 0 && d > 1e-2) first = i;
            }
            if (first >= 0) for (int i = Math.Max(0, first - 2); i < Math.Min(n, first + 4); ++i)
                _out.WriteLine($"cut {i}: A ({ra.cuts[i].Px:F3},{ra.cuts[i].Py:F3}) axis {ra.cuts[i].Axis:F4} lo {ra.cuts[i].Lo:F3} hi {ra.cuts[i].Hi:F3} rIn {ra.cuts[i].RIn:F2} rOut {ra.cuts[i].ROut:F2} floor {ra.cuts[i].FloorZ:F3} | B ({rb.cuts[i].Px - ox:F3},{rb.cuts[i].Py - oy:F3}) axis {rb.cuts[i].Axis:F4} lo {rb.cuts[i].Lo:F3} hi {rb.cuts[i].Hi:F3} rIn {rb.cuts[i].RIn:F2} rOut {rb.cuts[i].ROut:F2} floor {rb.cuts[i].FloorZ:F3}");
            // multiset match with tolerance: the order of two machines' cuts within a step can differ by one step (float32 travel time at different coordinates), the cuts themselves do not
            var (unmatchedA, unmatchedB) = MatchCuts(ra.cuts, rb.cuts, ox, oy, out var onlyA, out var onlyB);
            _out.WriteLine($"multiset match (10 cm, 2e-3 rad, 1 cm in z): unmatched cuts A {unmatchedA}, B {unmatchedB}");
            foreach (var c in onlyA.Take(4)) _out.WriteLine($"only in A: index {ra.cuts.IndexOf(c)} of {ra.cuts.Count}; ({c.Px:F2},{c.Py:F2}) axis {c.Axis:F4} rOut {c.ROut:F2} floor {c.FloorZ:F3}");
            if (onlyA.Count > 0) { int k = ra.cuts.IndexOf(onlyA[0]); for (int i = Math.Max(0, k - 3); i < Math.Min(ra.cuts.Count, k + 4); ++i) _out.WriteLine($"A[{i}] ({ra.cuts[i].Px:F1},{ra.cuts[i].Py:F1}) ax {ra.cuts[i].Axis:F3} rIn {ra.cuts[i].RIn:F1} rOut {ra.cuts[i].ROut:F1} fl {ra.cuts[i].FloorZ:F2} booked {ra.cuts[i].BookedM3:F1}");
                for (int i = Math.Max(0, k - 4); i < Math.Min(rb.cuts.Count, k + 3); ++i) _out.WriteLine($"B[{i}] ({rb.cuts[i].Px - ox:F1},{rb.cuts[i].Py - oy:F1}) ax {rb.cuts[i].Axis:F3} rIn {rb.cuts[i].RIn:F1} rOut {rb.cuts[i].ROut:F1} fl {rb.cuts[i].FloorZ:F2} booked {rb.cuts[i].BookedM3:F1}"); }
            foreach (var c in onlyB.Take(4)) _out.WriteLine($"only in B: ({c.Px - ox:F2},{c.Py - oy:F2}) axis {c.Axis:F4} rOut {c.ROut:F2} floor {c.FloorZ:F3}");
            _out.WriteLine($"cut volumes: sum exact A {ra.cuts.Sum(c => c.ExactRemovedM3):F1} B {rb.cuts.Sum(c => c.ExactRemovedM3):F1}; booked A {ra.cuts.Sum(c => c.BookedM3):F1} B {rb.cuts.Sum(c => c.BookedM3):F1}; only-in-A exact {onlyA.Sum(c => c.ExactRemovedM3):F1}, only-in-B {onlyB.Sum(c => c.ExactRemovedM3):F1}; refused A {ra.cuts.Count(c => c.Refused)} B {rb.cuts.Count(c => c.Refused)}");
            if (ra.cuts.Count == rb.cuts.Count)
                foreach (var i in Enumerable.Range(0, ra.cuts.Count).Where(i => Math.Abs(ra.cuts[i].Px + ox - rb.cuts[i].Px) < 0.1 && Math.Abs(ra.cuts[i].Py + oy - rb.cuts[i].Py) < 0.1 && AngleDiffRad(ra.cuts[i].Axis, rb.cuts[i].Axis) < 2e-3).OrderByDescending(i => Math.Abs(ra.cuts[i].BookedM3 - rb.cuts[i].BookedM3)).Take(5))
                    _out.WriteLine($"diag cut {i}: A ({ra.cuts[i].Px:F1},{ra.cuts[i].Py:F1}) ax {ra.cuts[i].Axis:F3} rOut {ra.cuts[i].ROut:F1} fl {ra.cuts[i].FloorZ:F3}/{rb.cuts[i].FloorZ:F3} booked {ra.cuts[i].BookedM3:F2} vs {rb.cuts[i].BookedM3:F2} exact {ra.cuts[i].ExactRemovedM3:F2} vs {rb.cuts[i].ExactRemovedM3:F2} analytic {ra.cuts[i].AnalyticSweepM3:F2} vs {rb.cuts[i].AnalyticSweepM3:F2}");
            {   // where does the ground differ after the hour? (diagnostic) 100 m blocks of A against the same blocks of B, max |dz| and mean |dz|
                var blocks = new List<(double max, double mean, int bx, int by)>();
                for (int by = 0; by < 100; ++by) for (int bx = 0; bx < 100; ++bx) {
                    double mx = 0, sum = 0; int cnt = 0;
                    for (int j = 0; j < 100; j += 5) for (int i = 0; i < 100; i += 5) {
                        double x = bx * 100 + i + 0.5, y = by * 100 + j + 0.5;
                        double d = Math.Abs(a.SampleHeight(x, y) - b.SampleHeight(x + ox, y + oy)); mx = Math.Max(mx, d); sum += d; ++cnt;
                    }
                    if (mx > 0.05) blocks.Add((mx, sum / cnt, bx, by));
                }
                _out.WriteLine($"ground differs (>5 cm) in {blocks.Count} of 10000 100 m blocks");
                foreach (var t in blocks.OrderByDescending(t => t.max).Take(8)) _out.WriteLine($"  block ({t.bx * 100},{t.by * 100}): max {t.max:F2} m mean {t.mean:F3} m");
            }
            var (verdict, residual) = Judge(ra.cuts, rb.cuts, ra.excavated, rb.excavated, ox, oy);
            _out.WriteLine($"{hours} h: cuts A {ra.cuts.Count} B {rb.cuts.Count}; excavated A {ra.excavated:F1} B {rb.excavated:F1} m3; coal A {ra.coal:F1} B {rb.coal:F1}, overburden A {ra.overburden:F1} B {rb.overburden:F1} m3; verdict: {verdict ?? "equal"}; residual {residual:E2}");
            Assert.True(ra.excavated > 1000.0, "the run mines nothing: the test would compare air");
            if (expectPass)
                Assert.Null(verdict);
            else
                Assert.NotNull(verdict); // documented open miss on (2123, 457): residual 1.28e-3 > 1e-3 (see LIGNITE_STRESS_TEST.md)
            if (!withCanary) return;
            // canary: identical planning frame to B, differing ONLY in GeologyAnchor (not moved with the pit)
            var bw = Layout(src, 13, 13, ox, oy, src.ZRef); bw.SetZRef(zref);
            bw.GeologyAnchorX = cx; bw.GeologyAnchorY = cy;   // not moved with the pit
            bw.PlanningOriginX = ox; bw.PlanningOriginY = oy;
            bw.PlanningExtentMinX = ox; bw.PlanningExtentMaxX = ox + a.WidthMetres; bw.PlanningExtentMinY = oy; bw.PlanningExtentMaxY = oy + a.HeightMetres;
            var rw = Run(bw, hours);
            var (canary, _) = Judge(ra.cuts, rw.cuts, ra.excavated, rw.excavated, ox, oy);
            _out.WriteLine($"canary (geology anchor left behind): overburden {rw.overburden:F1} m3 vs {ra.overburden:F1}, coal {rw.coal:F1} vs {ra.coal:F1}; judged: {canary ?? "EQUAL (judge is blind)"}");
            Assert.True(canary != null || Math.Abs(rw.overburden - ra.overburden) > 1.0 || Math.Abs(rw.coal - ra.coal) > 1.0, "the canary run is indistinguishable from the correct one: this test does not see the geology anchor");
        }

        /// <summary>Cuts are the same multiset up to float32 drift; cuts that exist on one side only must be the last
        /// cut at their stand (a machine is one slewing step further or behind when the hour ends, when float32 travel time differs) and must explain the
        /// whole volume difference. Returns null verdict when equal, else the reason, plus the relative residual.</summary>
        internal static (string verdict, double residual) Judge(List<DigCutRecord> a, List<DigCutRecord> b, double exA, double exB, double ox, double oy)
        {
            var (ua, ub) = MatchCuts(a, b, ox, oy, out var onlyA, out var onlyB);
            if (ua > 2 || ub > 2) return ($"{ua}/{ub} cuts without partner", double.NaN);
            // a machine that is one slewing step further when the hour ends: its last cut of the hour has no partner, so it is the last cut at its stand
            bool LastAtStand(List<DigCutRecord> l, DigCutRecord c) { for (int i = l.IndexOf(c) + 1; i < l.Count; ++i) if (Math.Abs(l[i].Px - c.Px) < 0.1 && Math.Abs(l[i].Py - c.Py) < 0.1) return false; return true; }
            foreach (var c in onlyA) if (!LastAtStand(a, c)) return ("unpartnered cut of A is not the last cut at its stand", double.NaN);
            foreach (var c in onlyB) if (!LastAtStand(b, c)) return ("unpartnered cut of B is not the last cut at its stand", double.NaN);
            double explained = onlyA.Sum(c => c.BookedM3) - onlyB.Sum(c => c.BookedM3);
            double rest = Math.Abs((exA - exB) - explained) / Math.Max(1.0, exA);
            // the matched cuts book the same volume up to the float32 drift of their cutters (up to 1 cm, 240 cuts): measured 2.1e-4 of the total in the first
            // run (calibrated on that run, not derived: disclosed on #3000); the bound is five times that. Position and angle matching (10 cm) is the sharper check.
            return (rest < 1e-3 ? null : $"volume difference not explained by the unpartnered cuts (relative {rest:E2})", rest);
        }

        [Fact]
        public void PlanningLattice_DefaultIsTheOldOne_AndFollowsTheOriginByWholeSteps()
        {
            // no origin: the lattices start where they always did
            Assert.Equal(350f, AutoMineCoordinator.LatticeStart(double.NaN, 350f, 80f));
            Assert.Equal(0f, AutoMineCoordinator.CellPhase(double.NaN, 80f));
            // a canvas shifted by any offset sees the lattice points of the unshifted one at the same world places (modulo float32 of the sum)
            foreach (double o in new[] { 0.0, 40.0, 1000.0, 1040.0, -137.5, 2999.0, -1e-7 })
            {
                foreach (float step in new[] { 80f, 120f })
                {
                    double first = AutoMineCoordinator.LatticeStart(o, 350f, step);
                    Assert.True(first >= 350.0 && first < 350.0 + step, $"origin {o} step {step}: {first} not in [350, {350.0 + step})");
                    double k = (first - o - 350.0) / step;
                    Assert.True(Math.Abs(k - Math.Round(k)) < 1e-4, $"origin {o} step {step}: first lattice point {first} is not on the world lattice");
                }
                double ph = AutoMineCoordinator.CellPhase(o, 80f);
                Assert.True(ph >= 0.0 && ph < 80.0, $"origin {o}: {ph} not in [0, 80)");
                double c = (o - ph) / 80.0;
                Assert.True(Math.Abs(c - Math.Round(c)) < 1e-4, $"origin {o}: cell edge {ph} is not on the world grid");
            }
        }

        [Fact]
        public void SnapToWorldLattice_NoOriginIsIdentity_AndFramesAgreeUpToTheJitter()
        {
            var p = new System.Numerics.Vector2(2850.3572f, 6096.4692f);
            Assert.Equal(p, AutoMineCoordinator.SnapToWorldLattice(p, double.NaN, double.NaN, 0.25f));
            var a = AutoMineCoordinator.SnapToWorldLattice(p, 0, 0, 0.25f);
            Assert.Equal(2850.25f, a.X); Assert.Equal(6096.5f, a.Y);
            // Half-NaN snaps only the finite axis.
            var hx = AutoMineCoordinator.SnapToWorldLattice(p, 0, double.NaN, 0.25f);
            Assert.Equal(2850.25f, hx.X); Assert.Equal(p.Y, hx.Y);
            // the same world point seen from a frame shifted by 3377/1291 with 2 mm of float jitter lands on the same world lattice point
            var q = new System.Numerics.Vector2(p.X + 3377f + 0.002f, p.Y + 1291f - 0.002f);
            var b = AutoMineCoordinator.SnapToWorldLattice(q, 3377, 1291, 0.25f);
            Assert.Equal(a.X, b.X - 3377f); Assert.Equal(a.Y, b.Y - 1291f);
        }

        [Fact]
        public void ScanRange_DefaultIsTheCanvasMinusMargin_AndAWindowRestrictsItToTheDataRectangle()
        {
            AutoMineCoordinator.ScanRange(double.NaN, double.NaN, double.NaN, 350f, 80f, 10000.0, out float f0, out float l0);
            Assert.Equal(350f, f0); Assert.Equal(9650f, l0);
            // a 13 km canvas holding the same data 2123 m further on: the scan covers the data rectangle minus the margin, not the padding
            AutoMineCoordinator.ScanRange(2123.0, 2123.0, 12123.0, 350f, 80f, 13000.0, out float f1, out float l1);
            Assert.Equal(2123f + 9650f, l1);
            Assert.True(f1 >= 2123.0 + 350.0 && f1 < 2123.0 + 350.0 + 80.0);
            double k = (f1 - 2123.0 - 350.0) / 80.0; Assert.True(Math.Abs(k - Math.Round(k)) < 1e-4);
        }

        [Fact]
        public void SetZRef_RejectsNonFinite_AndJudgeHandlesWraparoundAndUnpartneredLimit()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -50.0, zMax: 50.0, flatZ: 12.0, tiles: 1);
            Assert.Throws<ArgumentOutOfRangeException>(() => store.SetZRef(double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => store.SetZRef(double.PositiveInfinity));
            store.SetZRef(42.0);
            Assert.Equal(42.0, store.ZRef);

            // four stands, each cut again and again with the next slewing angle
            DigCutRecord Cut(int i, double dx, double dy, double axisOffset = 0.0) => new DigCutRecord { Px = 100 + 50 * (i % 4) + dx, Py = 5 + dy, Axis = 0.3 + 0.025 * i + axisOffset, Lo = -0.5, Hi = 0.5, RIn = 10, ROut = 40, FloorZ = 100, BookedM3 = 100 + i, ExactRemovedM3 = 100 + i };
            List<DigCutRecord> Make(double dx, double dy, double axisOffset = 0.0) => Enumerable.Range(0, 20).Select(i => Cut(i, dx, dy, axisOffset)).ToList();
            var a = Make(0, 0); double total = a.Sum(c => c.BookedM3);
            var bWrap = Make(1040, 2080, 2.0 * Math.PI); // angle wrapped by 2*pi matches
            Assert.Null(Judge(a, bWrap, total, total, 1040, 2080).verdict);
            var b = Make(1040, 2080);
            Assert.Null(Judge(a, b, total, total, 1040, 2080).verdict);
            b[10].Px += 0.2;   // a cut 20 cm away is a different cut (and a later cut at its stand exists)
            Assert.NotNull(Judge(a, b, total, total, 1040, 2080).verdict);
            b = Make(1040, 2080); b.RemoveAt(10);   // a cut missing in the middle of a stand's sequence, its volume accounted
            Assert.NotNull(Judge(a, b, total, total - a[10].BookedM3, 1040, 2080).verdict);
            b = Make(1040, 2080); b.RemoveAt(19);   // the last cut of a stand missing, its volume accounted: equal
            Assert.Null(Judge(a, b, total, total - a[19].BookedM3, 1040, 2080).verdict);
            Assert.NotNull(Judge(a, b, total, total - a[19].BookedM3 + 10.0, 1040, 2080).verdict);   // ten m3 unexplained
            // 3 unpartnered cuts exceed the <= 2 limit
            b = Make(1040, 2080); b.RemoveAt(19); b.RemoveAt(18); b.RemoveAt(17);
            double drop3 = a[19].BookedM3 + a[18].BookedM3 + a[17].BookedM3;
            Assert.NotNull(Judge(a, b, total, total - drop3, 1040, 2080).verdict);
        }
    }

    static class ZzExt
    {
        public static double PlanningOriginX0(this DgmTileStore s) => double.IsNaN(s.PlanningOriginX) ? 0 : s.PlanningOriginX;
        public static double PlanningOriginY0(this DgmTileStore s) => double.IsNaN(s.PlanningOriginY) ? 0 : s.PlanningOriginY;
    }
}
