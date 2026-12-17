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
    /// 2-metre-multiple-of-80 offset and flat ground around it (B), run through the coordinator with the UI's defaults. With the planner free of the canvas the two runs make the same
    /// cuts (positions shifted by the offset) and mine the same volume. Needs G3_REAL_TERRAIN=1 (downloads the DGM1 tiles); G3_WHOLESIM_HOURS (default 1).
    /// </summary>
    public class LigniteWholeSimRealTests
    {
        readonly ITestOutputHelper _out;
        public LigniteWholeSimRealTests(ITestOutputHelper o) { _out = o; }

        static DgmTileStore Layout(DgmTileStore src, int tilesX, int tilesY, int ox, int oy, double pad)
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
                            t[row * n + col] = (sx >= 0 && sy >= 0 && sx < sw && sy < sh) ? (float)src.CellHeight(sx, sy) : (float)pad;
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
            float stepDt = 0.016667f * 40f;
            int steps = (int)Math.Round(hours * 3600.0 / stepDt);
            for (int i = 0; i < steps; ++i) coord.Step(stepDt, 0f, store, net, out _);
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            return (all, store.ExcavatedM3, rep.CoalDeliveredBankM3, rep.OverburdenDeliveredBankM3);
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
                            if (Math.Abs(c.Px - (d.Px - ox)) <= 0.1 && Math.Abs(c.Py - (d.Py - oy)) <= 0.1 && Math.Abs(c.Axis - d.Axis) <= 2e-3 && Math.Abs(c.Lo - d.Lo) <= 2e-3 && Math.Abs(c.Hi - d.Hi) <= 2e-3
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
        public void ShiftedRealTerrain_GivesTheSameCuts() => Shifted(1040, 2080, true);

        [RealDataFact]
        [Trait("Category", "Nightly")] // a shift that is not a multiple of the 80 m planning lattice: the planner must not start its lattices at the canvas corner
        public void ShiftedRealTerrain_OffTheLattice_GivesTheSameCuts() => Shifted(1000, 2000, false);

        [RealDataFact]
        [Trait("Category", "Nightly")] // fresh shift, not used to set the volume bound of the judge (pre-registered on #3000)
        public void ShiftedRealTerrain_FreshShift_GivesTheSameCuts() => Shifted(2123, 457, false);

        void Shifted(int ox, int oy, bool withCanary)
        {
            double hours = double.TryParse(Environment.GetEnvironmentVariable("G3_WHOLESIM_HOURS"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double hh) ? hh : 1.0;
            var src = DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
            var a = Layout(src, 10, 10, 0, 0, src.ZRef);
            var b = Layout(src, 13, 13, ox, oy, src.ZRef);
            double zref = a.ZRef; b.SetZRef(zref);
            double cx = a.WidthMetres * 0.5, cy = a.HeightMetres * 0.5;
            a.GeologyAnchorX = cx; a.GeologyAnchorY = cy; b.GeologyAnchorX = cx + ox; b.GeologyAnchorY = cy + oy;
            b.PlanningOriginX = ox; b.PlanningOriginY = oy;   // the planner's lattices start at the same world point as in A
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
                foreach (var i in Enumerable.Range(0, ra.cuts.Count).Where(i => Math.Abs(ra.cuts[i].Px + ox - rb.cuts[i].Px) < 0.1 && Math.Abs(ra.cuts[i].Py + oy - rb.cuts[i].Py) < 0.1 && Math.Abs(ra.cuts[i].Axis - rb.cuts[i].Axis) < 2e-3).OrderByDescending(i => Math.Abs(ra.cuts[i].BookedM3 - rb.cuts[i].BookedM3)).Take(5))
                    _out.WriteLine($"diag cut {i}: A ({ra.cuts[i].Px:F1},{ra.cuts[i].Py:F1}) ax {ra.cuts[i].Axis:F3} rOut {ra.cuts[i].ROut:F1} fl {ra.cuts[i].FloorZ:F3}/{rb.cuts[i].FloorZ:F3} booked {ra.cuts[i].BookedM3:F2} vs {rb.cuts[i].BookedM3:F2} exact {ra.cuts[i].ExactRemovedM3:F2} vs {rb.cuts[i].ExactRemovedM3:F2} analytic {ra.cuts[i].AnalyticSweepM3:F2} vs {rb.cuts[i].AnalyticSweepM3:F2}");
            string verdict = Judge(ra.cuts, rb.cuts, ra.excavated, rb.excavated, ox, oy);
            _out.WriteLine($"{hours} h: cuts A {ra.cuts.Count} B {rb.cuts.Count}; excavated A {ra.excavated:F1} B {rb.excavated:F1} m3; coal A {ra.coal:F1} B {rb.coal:F1}, overburden A {ra.overburden:F1} B {rb.overburden:F1} m3; verdict: {verdict ?? "equal"}; residual {LastResidual:E2}");
            Assert.True(ra.excavated > 1000.0, "the run mines nothing: the test would compare air");
            Assert.Null(verdict);
            if (!withCanary) return;
            // canary: the same run with the geology anchored at the wrong place must be judged different (otherwise the judge sees nothing)
            var bw = Layout(src, 13, 13, ox, oy, src.ZRef); bw.SetZRef(zref);
            bw.GeologyAnchorX = cx; bw.GeologyAnchorY = cy;   // not moved with the pit
            var rw = Run(bw, hours);
            string canary = Judge(ra.cuts, rw.cuts, ra.excavated, rw.excavated, ox, oy);
            _out.WriteLine($"canary (geology anchor left behind): overburden {rw.overburden:F1} m3 vs {ra.overburden:F1}, coal {rw.coal:F1} vs {ra.coal:F1}; judged: {canary ?? "EQUAL (judge is blind)"}");
            Assert.True(canary != null || Math.Abs(rw.overburden - ra.overburden) > 1.0 || Math.Abs(rw.coal - ra.coal) > 1.0, "the canary run is indistinguishable from the correct one: this test does not see the geology anchor");
        }

        /// <summary>Cuts are the same multiset up to float32 drift; cuts that exist on one side only must be the last
        /// cut at their stand (a machine is one slewing step further or behind when the hour ends, when float32 travel time differs) and must explain the
        /// whole volume difference. Returns null when equal, else the reason.</summary>
        internal static double LastResidual;
        internal static string Judge(List<DigCutRecord> a, List<DigCutRecord> b, double exA, double exB, double ox, double oy)
        {
            var (ua, ub) = MatchCuts(a, b, ox, oy, out var onlyA, out var onlyB);
            if (ua > 2 || ub > 2) return $"{ua}/{ub} cuts without partner";
            // a machine that is one slewing step further when the hour ends: its last cut of the hour has no partner, so it is the last cut at its stand
            bool LastAtStand(List<DigCutRecord> l, DigCutRecord c) { for (int i = l.IndexOf(c) + 1; i < l.Count; ++i) if (Math.Abs(l[i].Px - c.Px) < 0.1 && Math.Abs(l[i].Py - c.Py) < 0.1) return false; return true; }
            foreach (var c in onlyA) if (!LastAtStand(a, c)) return "unpartnered cut of A is not the last cut at its stand";
            foreach (var c in onlyB) if (!LastAtStand(b, c)) return "unpartnered cut of B is not the last cut at its stand";
            double explained = onlyA.Sum(c => c.BookedM3) - onlyB.Sum(c => c.BookedM3);
            double rest = Math.Abs((exA - exB) - explained) / Math.Max(1.0, exA);
            // the matched cuts book the same volume up to the float32 drift of their cutters (up to 1 cm, 240 cuts): measured 2.1e-4 of the total in the first
            // run (calibrated on that run, not derived: disclosed on #3000); the bound is five times that. Position and angle matching (10 cm) is the sharper check.
            LastResidual = rest;
            return rest < 1e-3 ? null : $"volume difference not explained by the unpartnered cuts (relative {rest:E2})";
        }

        [Fact]
        public void PlanningLattice_DefaultIsTheOldOne_AndFollowsTheOriginByWholeSteps()
        {
            // no origin: the lattices start where they always did
            Assert.Equal(350f, AutoMineCoordinator.LatticeStart(double.NaN, 350f, 80f));
            Assert.Equal(0f, AutoMineCoordinator.CellPhase(double.NaN, 80f));
            // a canvas shifted by any offset sees the lattice points of the unshifted one at the same world places (modulo float32 of the sum)
            foreach (double o in new[] { 0.0, 40.0, 1000.0, 1040.0, -137.5, 2999.0 })
            {
                foreach (float step in new[] { 80f, 120f })
                {
                    double first = AutoMineCoordinator.LatticeStart(o, 350f, step);
                    Assert.InRange(first, 350.0, 350.0 + step);
                    double k = (first - o - 350.0) / step;
                    Assert.True(Math.Abs(k - Math.Round(k)) < 1e-4, $"origin {o} step {step}: first lattice point {first} is not on the world lattice");
                }
                double ph = AutoMineCoordinator.CellPhase(o, 80f);
                Assert.InRange(ph, 0.0, 80.0);
                double c = (o - ph) / 80.0;
                Assert.True(Math.Abs(c - Math.Round(c)) < 1e-4, $"origin {o}: cell edge {ph} is not on the world grid");
            }
        }

        [Fact]
        public void Judge_SeesAMovedCutAndAMiddleCutWithoutPartner()
        {
            // four stands, each cut again and again with the next slewing angle
            DigCutRecord Cut(int i, double dx, double dy) => new DigCutRecord { Px = 100 + 50 * (i % 4) + dx, Py = 5 + dy, Axis = 0.3 + 0.025 * i, Lo = -0.5, Hi = 0.5, RIn = 10, ROut = 40, FloorZ = 100, BookedM3 = 100 + i, ExactRemovedM3 = 100 + i };
            List<DigCutRecord> Make(double dx, double dy) => Enumerable.Range(0, 20).Select(i => Cut(i, dx, dy)).ToList();
            var a = Make(0, 0); double total = a.Sum(c => c.BookedM3);
            var b = Make(1040, 2080);
            Assert.Null(Judge(a, b, total, total, 1040, 2080));
            b[10].Px += 0.2;   // a cut 20 cm away is a different cut (and a later cut at its stand exists)
            Assert.NotNull(Judge(a, b, total, total, 1040, 2080));
            b = Make(1040, 2080); b.RemoveAt(10);   // a cut missing in the middle of a stand's sequence, its volume accounted
            Assert.NotNull(Judge(a, b, total, total - a[10].BookedM3, 1040, 2080));
            b = Make(1040, 2080); b.RemoveAt(19);   // the last cut of a stand missing, its volume accounted: equal
            Assert.Null(Judge(a, b, total, total - a[19].BookedM3, 1040, 2080));
            Assert.NotNull(Judge(a, b, total, total - a[19].BookedM3 + 10.0, 1040, 2080));   // ten m3 unexplained (4.6e-3 of the total)
        }
    }
}
