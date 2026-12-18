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
            { var sb = new System.Text.StringBuilder("stations/phase: "); foreach (var e in coord.Excavators) { var s0 = e.Stations[0]; var sl = e.Stations[e.Stations.Count - 1]; sb.Append($"[{e.Stations.Count} st, pos ({e.Pos.X:F0},{e.Pos.Y:F0}) z {e.Z:F1}, first pivot ({s0.Pivot.X:F0},{s0.Pivot.Y:F0}) zp {store.SampleHeight(s0.Pivot.X, s0.Pivot.Y):F1}, last pivot ({sl.Pivot.X:F0},{sl.Pivot.Y:F0}) zp {store.SampleHeight(sl.Pivot.X, sl.Pivot.Y):F1}, crest {e.StationCrestZ:F1} floor {e.ActiveTerraceFloorZ:F1} terraces {e.TerraceCount}] "); } _out.WriteLine(sb.ToString()); }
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

        /// <summary>The planner is a chain of discrete float32 decisions, so two runs that differ by a few ulps of ground height need not match to the centimetre. This control
        /// runs the SAME canvas twice, the second time with 0.1 mm of deterministic noise on the ground, and reports the same measures as the shifted runs: the size of the
        /// difference that has nothing to do with the frame.</summary>
        [RealDataFact]
        [Trait("Category", "Nightly")] // real terrain download, two coordinator runs of an hour each
        public void Control_TinyGroundNoise_SameCanvas()
        {
            double hours = double.TryParse(Environment.GetEnvironmentVariable("G3_WHOLESIM_HOURS"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double hh) ? hh : 1.0;
            var src = DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
            var a = Layout(src, 10, 10, 0, 0, src.ZRef);
            var ra = Run(a, hours);
            foreach (var (amp, seed) in new[] { (1e-4, 1), (1e-4, 2), (1e-3, 1), (1e-2, 1) }) {
                var b = Layout(src, 10, 10, 0, 0, src.ZRef, amp, seed);
                var rb = Run(b, hours);
                var (ua, ub) = MatchCuts(ra.cuts, rb.cuts, 0, 0, out _, out _);
                string verdict = Judge(ra.cuts, rb.cuts, ra.excavated, rb.excavated, 0, 0);
                _out.WriteLine($"CONTROL noise {amp} m seed {seed}, {hours} h: cuts A {ra.cuts.Count} B {rb.cuts.Count}; unmatched {ua}/{ub}; excavated {ra.excavated:F1} vs {rb.excavated:F1} (rel {Math.Abs(ra.excavated - rb.excavated) / ra.excavated:E2}); overburden {ra.overburden:F1} vs {rb.overburden:F1} (rel {Math.Abs(ra.overburden - rb.overburden) / Math.Max(1, ra.overburden):E2}); verdict {verdict ?? "equal"}");
            }
        }

        [RealDataFact]
        [Trait("Category", "Nightly")] // verdict shift of step 4 (smoothed bench-line trace, snap off), registered on #3000 (2026-12-18) before its first run
        public void ShiftedRealTerrain_FourthFreshShift_GivesTheSameCuts() => Shifted(2381, 1597, false);

        [RealDataFact]
        [Trait("Category", "Nightly")] // verdict shift of step 3, registered on #3000 (2026-12-18) before its first run; replaces (4411,2975), which did not fit on the canvas
        public void ShiftedRealTerrain_ThirdFreshShift_GivesTheSameCuts() => Shifted(2711, 1873, false);

        [RealDataFact]
        [Trait("Category", "Nightly")] // real terrain download; measurement for the bench-line design (#3000)
        public void ContourTrace_SeedJitterGain_ByRadius()
        {
            var src = DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
            { var so = Layout(src, 10, 10, 0, 0, src.ZRef); var sn = Layout(src, 10, 10, 0, 0, src.ZRef); sn.PlanningOriginX = 0; sn.PlanningOriginY = 0; sn.PlanningSmoothTraceRadiusM = 100;
              foreach (var sd in new[] { new System.Numerics.Vector2(2850.357f, 6096.469f), new System.Numerics.Vector2(7088.354f, 1505.7247f), new System.Numerics.Vector2(7726.876f, 2636.232f) }) {
                var lo = AutoMineCoordinator.TraceContourLine(so, sd, 450f, 80f); var ln = AutoMineCoordinator.TraceContourLine(sn, sd, 450f, 80f);
                foreach (var (nm, ln_) in new[] { ("old", lo), ("new", ln) }) {
                    var dirW = ln_[^1] - ln_[0]; var rt = System.Numerics.Vector2.Normalize(new System.Numerics.Vector2(dirW.Y, -dirW.X)); var mid = ln_[ln_.Count / 2];
                    var d0 = ln_[1] - ln_[0]; var rt0 = System.Numerics.Vector2.Normalize(new System.Numerics.Vector2(d0.Y, -d0.X));
                    _out.WriteLine($"FACE {nm} seed {sd}: faceRight(mid,end-start dir) {so.SampleHeight(mid.X + rt.X * 60f, mid.Y + rt.Y * 60f) >= so.SampleHeight(mid.X - rt.X * 60f, mid.Y - rt.Y * 60f)}  faceRight(at seed, first segment) {so.SampleHeight(ln_[0].X + rt0.X * 60f, ln_[0].Y + rt0.Y * 60f) >= so.SampleHeight(ln_[0].X - rt0.X * 60f, ln_[0].Y - rt0.Y * 60f)}  z right/left of seed {so.SampleHeight(ln_[0].X + rt0.X * 60f, ln_[0].Y + rt0.Y * 60f):F0}/{so.SampleHeight(ln_[0].X - rt0.X * 60f, ln_[0].Y - rt0.Y * 60f):F0}");
                }
                _out.WriteLine("LINE seed " + sd + " old: " + string.Join(" ", lo.Select(p => $"({p.X:F0},{p.Y:F0},{so.SampleHeight(p.X, p.Y):F0})")) + " | new: " + string.Join(" ", ln.Select(p => $"({p.X:F0},{p.Y:F0},{so.SampleHeight(p.X, p.Y):F0})")));
              } }
            foreach (double radius in new[] { 0.0, 50.0, 100.0, 150.0 }) {
                var s = Layout(src, 10, 10, 0, 0, src.ZRef); s.PlanningOriginX = 0; s.PlanningOriginY = 0; s.PlanningSmoothTraceRadiusM = radius;
                double worst1 = 0, worst10 = 0;
                foreach (var sd in new[] { new System.Numerics.Vector2(2850.357f, 6096.469f), new System.Numerics.Vector2(7088.354f, 1505.7247f), new System.Numerics.Vector2(7726.876f, 2636.232f) })
                    foreach (var (jx, jy, big) in new[] { (0.001f, 0f, false), (0f, 0.001f, false), (0.001f, 0.001f, false), (0.01f, 0f, true), (0f, 0.01f, true), (0.01f, 0.01f, true) }) {
                        double d = System.Numerics.Vector2.Distance(AutoMineCoordinator.TraceContourLine(s, sd, 450f, 80f)[^1], AutoMineCoordinator.TraceContourLine(s, new System.Numerics.Vector2(sd.X + jx, sd.Y + jy), 450f, 80f)[^1]);
                        if (big) worst10 = Math.Max(worst10, d); else worst1 = Math.Max(worst1, d);
                    }
                _out.WriteLine($"RADIUS {radius}: worst end move for 1 mm jitter {worst1 * 1000:F2} mm, for 1 cm jitter {worst10 * 1000:F1} mm");
            }
        }

        [RealDataFact]
        [Trait("Category", "Nightly")] // real terrain; measurement: sizes of the cuts, old trace against the crest line (#3000)
        public void CutBlocks_SizeDistribution_OldTraceAgainstCrestLine()
        {
            var src = DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
            var spec = G3Demos.Demos.ExcavatorSpec.Presets[0];
            _out.WriteLine($"SPEC {spec.Name}: wheel {spec.Wheel} m, reach {spec.Reach} m, max bench {spec.MaxBench:F1} m, width {spec.Width} m, capacity {spec.CapacityLooseM3PerHour} loose m3/h; run options: sweep 80 deg, cut depth 6 m, high window {Math.Min(30, spec.MaxBench):F0} m, deep window 8 m");
            foreach (var (name, radius, snap, flip) in new[] { ("old line, old side (+snap)", 0.0, true, false), ("old line, FLIPPED side (+snap)", 0.0, true, true), ("crest line R=100, flipped side", 100.0, false, true), ("crest line R=100, old side", 100.0, false, false) }) {
                var s = Layout(src, 10, 10, 0, 0, src.ZRef); s.PlanningOriginX = 0; s.PlanningOriginY = 0; s.PlanningSmoothTraceRadiusM = radius; s.PlanningSnapSeeds = snap; s.PlanningFlipRaisedFace = flip;
                var r = Run(s, 1.0);
                if (r.cuts.Count == 0) { _out.WriteLine($"CUTS {name}: 0 cuts"); continue; }
                double Pct(IEnumerable<double> v, double p) { var l = v.OrderBy(q => q).ToList(); return l.Count == 0 ? double.NaN : l[Math.Min(l.Count - 1, (int)(p * l.Count))]; }
                string Row(string what, IEnumerable<double> v) => $"  {what}: min {Pct(v, 0):F1} p10 {Pct(v, 0.1):F1} median {Pct(v, 0.5):F1} p90 {Pct(v, 0.9):F1} max {Pct(v, 0.9999):F1}";
                var c = r.cuts.Where(q => !q.Refused).ToList();
                var stands = c.GroupBy(q => ((long)Math.Round(q.Px), (long)Math.Round(q.Py))).ToList();
                _out.WriteLine($"CUTS {name}: {c.Count} cuts, {stands.Count} stands, excavated {r.excavated:F0} m3, mean {c.Average(q => q.BookedM3):F0} m3 per cut, {r.excavated / Math.Max(1, stands.Count):F0} m3 per stand");
                _out.WriteLine(Row("arc (deg)", c.Select(q => (q.Lo + q.Hi) * 180.0 / Math.PI)));
                _out.WriteLine(Row("radial depth ROut-RIn (m)", c.Select(q => q.ROut - q.RIn)));
                _out.WriteLine(Row("outer radius (m)", c.Select(q => q.ROut)));
                _out.WriteLine(Row("window height (m)", c.Select(q => q.Window)));
                _out.WriteLine(Row("booked m3 per cut", c.Select(q => q.BookedM3)));
                _out.WriteLine(Row("cuts per stand", stands.Select(g => (double)g.Count())));
                _out.WriteLine(Row("m3 per stand", stands.Select(g => g.Sum(q => q.BookedM3))));
                _out.WriteLine(Row("m3 per cut / (arc deg)", c.Select(q => q.BookedM3 / Math.Max(1e-6, (q.Lo + q.Hi) * 180.0 / Math.PI))));
                int tiny = c.Count(q => q.BookedM3 < 0.05 * c.Average(z => z.BookedM3));
                _out.WriteLine($"  cuts under 5 % of the mean volume: {tiny}; per machine (by cut order of first appearance not available): ExactRemoved/Booked ratio median {Pct(c.Select(q => q.ExactRemovedM3 / Math.Max(1e-9, q.BookedM3)), 0.5):F3}");
            }
        }

        void Shifted(int ox, int oy, bool withCanary)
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
            double smoothR = double.TryParse(Environment.GetEnvironmentVariable("G3_SMOOTH_R"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double sr) ? sr : 0.0;
            bool noSnap = Environment.GetEnvironmentVariable("G3_NOSNAP") != null;
            a.PlanningSmoothTraceRadiusM = smoothR; b.PlanningSmoothTraceRadiusM = smoothR; a.PlanningFlipRaisedFace = smoothR > 0; b.PlanningFlipRaisedFace = smoothR > 0; if (noSnap) { a.PlanningSnapSeeds = false; b.PlanningSnapSeeds = false; }
            b.PlanningOriginX = ox; b.PlanningOriginY = oy;
            b.PlanningExtentMinX = ox; b.PlanningExtentMaxX = ox + a.WidthMetres; b.PlanningExtentMinY = oy; b.PlanningExtentMaxY = oy + a.HeightMetres;   // the padding must not add scan candidates at the edge of the data   // the planner's lattices start at the same world point as in A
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
                foreach (var i in Enumerable.Range(0, ra.cuts.Count).Where(i => Math.Abs(ra.cuts[i].Px + ox - rb.cuts[i].Px) < 0.1 && Math.Abs(ra.cuts[i].Py + oy - rb.cuts[i].Py) < 0.1 && Math.Abs(ra.cuts[i].Axis - rb.cuts[i].Axis) < 2e-3).OrderByDescending(i => Math.Abs(ra.cuts[i].BookedM3 - rb.cuts[i].BookedM3)).Take(5))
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
        public void SnapToWorldLattice_NoOriginIsIdentity_AndFramesAgreeUpToTheJitter()
        {
            var p = new System.Numerics.Vector2(2850.3572f, 6096.4692f);
            Assert.Equal(p, AutoMineCoordinator.SnapToWorldLattice(p, double.NaN, double.NaN, 0.25f));
            var a = AutoMineCoordinator.SnapToWorldLattice(p, 0, 0, 0.25f);
            Assert.Equal(2850.25f, a.X); Assert.Equal(6096.5f, a.Y);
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
            Assert.InRange(f1, 2123.0 + 350.0, 2123.0 + 350.0 + 80.0);
            double k = (f1 - 2123.0 - 350.0) / 80.0; Assert.True(Math.Abs(k - Math.Round(k)) < 1e-4);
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

namespace geometry3Sharp.Tests.LigniteStress { static class ZzExt { public static double PlanningOriginX0(this LigniteDesktop.DgmTileStore s) => double.IsNaN(s.PlanningOriginX) ? 0 : s.PlanningOriginX; public static double PlanningOriginY0(this LigniteDesktop.DgmTileStore s) => double.IsNaN(s.PlanningOriginY) ? 0 : s.PlanningOriginY; } }
