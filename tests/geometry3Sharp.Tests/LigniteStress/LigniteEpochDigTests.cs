using System;
using System.Collections.Generic;
using System.Linq;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary> Issue 3000, part 1. Procedural canaries and the harness checks run everywhere; the real-epoch run needs G3_EPOCH_DIR (see tools/epoch_rasters.py) and G3_REAL_TERRAIN=1. </summary>
    public class LigniteEpochDigTests
    {
        readonly ITestOutputHelper _out;
        public LigniteEpochDigTests(ITestOutputHelper o) { _out = o; }

        static (LignitePatchWorld, (int, int, int, int)) World()
        {
            var w = LignitePatchWorld.Build(1, 128, 288, 288, null);
            return (w, (288 / 16, 288 / 16, (288 + 128) / 16 - 1, (288 + 128) / 16 - 1));
        }

        // canary 2 (known result): the target is the first epoch itself: nothing is cut or filled
        [Trait("Category", "Slow")]   // 64 chunks, three exact Booleans per chunk (reconciliation twice, dug state once); 5 s
        [Fact]
        public void Canary_SameEpoch_CutAndFillAreZero()
        {
            var (w, range) = World();
            var r = LigniteEpochDig.Run(w.Store, (x, y) => w.Store.CellHeight(x, y), range);
            _out.WriteLine(r.ToString());
            Assert.Equal(0, r.Failed);
            Assert.True(r.CutM3 <= 1e-9 && r.FillM3 <= 1e-9, r.ToString());
            Assert.True(r.ShapeMaxM <= 1e-9 && r.ShapeMisses == 0 && r.ShapeChunksFailed == 0, r.ToString());
        }

        // canary 3 (known result): a rectangle of the target 2 m lower; the volume is analytic (sum of the cell volumes of the cell split), independent of both the Boolean and the prism code
        [Trait("Category", "Slow")]   // 64 chunks, three exact Booleans per chunk (reconciliation twice, dug state once); 5 s
        [Fact]
        public void Canary_LoweredRectangle_VolumeIsAnalytic()
        {
            var (w, range) = World();
            // a rectangle 2 m lower and a diagonal band (x - y = 5 or 6) 1 m lower: the band is not symmetric under the swap of the two diagonal corners of a cell, which a rectangle alone would hide
            Func<int, int, double> t = (x, y) => (x >= 288 + 30 && x <= 288 + 67 && y >= 288 + 40 && y <= 288 + 85 ? w.Store.CellHeight(x, y) - 2.0 : w.Store.CellHeight(x, y))
                - (x >= 288 + 75 && x <= 288 + 115 && (x - y == 5 || x - y == 6) ? 1.0 : 0.0);
            var r = LigniteEpochDig.Run(w.Store, t, range);
            _out.WriteLine(r.ToString());
            w.Store.EnsureExactWorld().ChunkRange(range.Item1, range.Item2, out int x0, out _, out int y0, out _);
            w.Store.EnsureExactWorld().ChunkRange(range.Item3, range.Item4, out _, out int x1, out _, out int y1);
            double analytic = LigniteEpochDig.AnalyticLoweredVolume(w.Store.CellHeight, t, x0, x1, y0, y1);
            Assert.Equal(0, r.Failed);
            Assert.InRange(r.CutM3 / analytic, 1 - 1e-9, 1 + 1e-9);
            Assert.InRange(r.RefCutM3 / analytic, 1 - 1e-9, 1 + 1e-9);
            Assert.True(r.FillM3 <= 1e-9);
            Assert.True(r.ShapeMaxM <= 1e-9, r.ToString());
            Assert.True(analytic > 2.0 * 37 * 45 * 0.99 + 40, "the lowered rectangle and band must be about 2 m x the area plus the band: " + analytic);
        }

        // both signs: a smooth difference field (cut and fill, coplanar-ish where it crosses zero), the Boolean and the prism reference agree and the dug state is the minimum of both surfaces
        [Trait("Category", "Slow")]   // 64 chunks, three exact Booleans per chunk (reconciliation twice, dug state once); 5 s
        [Fact]
        public void MixedDifference_BooleanAgreesWithPrismReference_AndShapeIsTheMinimum()
        {
            var (w, range) = World();
            var rng = new StressRng(3);
            Func<int, int, double> t = (x, y) => w.Store.CellHeight(x, y) + 1.5 * Math.Sin((x - 288) * 0.07) * Math.Cos((y - 288) * 0.05) + 0.02 * (((x * 31 + y * 17) % 7) - 3);
            var r = LigniteEpochDig.Run(w.Store, t, range);
            _out.WriteLine(r.ToString());
            Assert.Equal(0, r.Failed);
            Assert.True(r.CutM3 > 100 && r.FillM3 > 100);
            Assert.InRange(r.CutM3 / r.RefCutM3, 1 - 1e-6, 1 + 1e-6);
            Assert.InRange(r.FillM3 / r.RefFillM3, 1 - 1e-6, 1 + 1e-6);
            Assert.True(r.ShapeMaxM <= 1e-8 && r.ShapeMisses == 0 && r.ShapeChunksFailed == 0, r.ToString());
            Assert.InRange(r.GridCutM3 / r.CutM3, 0.5, 2.0);   // a rough control only
        }

        // the real epoch pair: E0 = DGM1 2022 (exact-dig world), E2 = bDOM50 2025 resampled to 1 m by tools/epoch_rasters.py. The verdict of issue 3000 part 1 comes from this run on a runner.
        [RealDataFact]
        public void Real_Hambach_EpochDig_2022_To_2025()
        {
            string dir = Environment.GetEnvironmentVariable("G3_EPOCH_DIR");
            Assert.False(string.IsNullOrEmpty(dir), "G3_EPOCH_DIR is not set (tools/epoch_rasters.py writes the rasters)");
            int km = 6, e0 = 324 - km / 2, n0 = 5642 - km / 2;
            var store = DgmTileStore.DownloadHambach1mAsync(km).GetAwaiter().GetResult();
            store.DigMode = DigMode.ExactBoolean;
            var tr = new LigniteEpochDig.TileRasters(dir, "bdom2025", e0, n0, km, km);
            _out.WriteLine($"E2 tiles loaded: {tr.Loaded} of {km * km}");
            Assert.True(tr.Loaded > 0, "no target tiles in " + dir);
            // data noise floor (H1.0): cells where both epochs are valid and E0 is unchanged between DGM1 and E1 are not available here; report the quantiles of E2 - E0 over a flat far corner instead
            var diffs = new List<double>();
            for (int y = 100; y < 400; y += 3) for (int x = 100; x < 400; x += 3) { double t = tr[x, y]; if (!double.IsNaN(t)) diffs.Add(t - store.CellHeight(x, y)); }
            diffs.Sort();
            // survey noise band, fixed from the published product accuracies before the verdict run (#3000): 95 % half-width 0.7 m = quadrature of
            // ALS DOM1 +-0.10 m + 20 % of the 1 m raster on steep ground = 0.30 m (AdV DOM standard) and image matching 3 x 20 cm GSD = 0.60 m (upper end of 2-3 x GSD)
            const double SurveyNoiseBand95M = 0.7;
            if (diffs.Count > 0) {
                int within = diffs.Count(d => Math.Abs(d) <= SurveyNoiseBand95M);
                _out.WriteLine($"H1.0 noise band +-{SurveyNoiseBand95M} m: {100.0 * within / diffs.Count:F1} % of corner-window samples within (published spec: 95 %) -> {(within >= 0.95 * diffs.Count ? "PASS" : "FAIL (data noise above the product spec, e.g. vegetation or machines; reported, not asserted)")}");
            }
            if (diffs.Count > 0) _out.WriteLine($"E2 - E0 in the 300 m x 300 m corner window ({diffs.Count} samples): p5 {diffs[diffs.Count / 20]:F2} p50 {diffs[diffs.Count / 2]:F2} p95 {diffs[diffs.Count * 19 / 20]:F2} m");
            // addendum of #3000 (pre-registered before this code ran): the same statistic on stable ground only. Mask from E0 alone: DGM1 slope <= 5 degrees, outside the primary pit mask and
            // its 100 m rim buffer, at least 50 m from the block edge. Share within the band, median, p5, p95 over all such cells (stride 3 m).
            {
                var pit = AutoMineCoordinator.BuildPrimaryPitMask(store);
                var near = new bool[km * 10, km * 10];   // pit or rim buffer on a 100 m grid: a cell is near when any of its corners +- 100 m is in the pit mask
                for (int j = 0; j < near.GetLength(1); ++j) for (int i = 0; i < near.GetLength(0); ++i) {
                    for (int oy = -1; oy <= 1 && !near[i, j]; ++oy) for (int ox = -1; ox <= 1; ++ox)
                        if (pit.ContainsOrNearRim((i + ox + 0.5f) * 100f, (j + oy + 0.5f) * 100f)) { near[i, j] = true; break; }
                }
                var st = new List<double>(); int cells = 0;
                // registered on #3000 (2026-12-20): with DOM1 2022 present, two more statistics on the same cells (object-free mask, and surface to surface)
                var d22 = new LigniteEpochDig.TileRasters(dir, "dom2022", e0, n0, km, km);
                var stFree = new List<double>(); var stSurf = new List<double>(); int removed = 0;
                const double MaxSlopeTan = 0.0874886635;   // tan(5 degrees)
                for (int y = 50; y < km * 1000 - 50; y += 3) for (int x = 50; x < km * 1000 - 50; x += 3) {
                    if (near[x / 100, y / 100]) continue;
                    double gx = (store.CellHeight(x + 1, y) - store.CellHeight(x - 1, y)) * 0.5, gy = (store.CellHeight(x, y + 1) - store.CellHeight(x, y - 1)) * 0.5;
                    if (Math.Sqrt(gx * gx + gy * gy) > MaxSlopeTan) continue;
                    ++cells; double t = tr[x, y]; if (!double.IsNaN(t)) st.Add(t - store.CellHeight(x, y));
                    double o = d22[x, y];
                    if (!double.IsNaN(o)) {
                        if (o - store.CellHeight(x, y) <= 0.5) { if (!double.IsNaN(t)) stFree.Add(t - store.CellHeight(x, y)); } else ++removed;
                        if (!double.IsNaN(t)) stSurf.Add(t - o);
                    }
                }
                _out.WriteLine($"DOM2022 tiles loaded: {d22.Loaded} of {km * km}");
                foreach (var (label, list) in new[] { ("stable ground, object-free in 2022 (DOM2022 - DGM1 <= 0.5 m; mask removed " + removed + " cells)", stFree), ("stable ground, E2 - DOM2022 (surface to surface)", stSurf) }) {
                    if (list.Count == 0) { _out.WriteLine(label + ": no samples"); continue; }
                    list.Sort();
                    int wi = list.Count(d => Math.Abs(d) <= SurveyNoiseBand95M); double md = list[list.Count / 2];
                    _out.WriteLine($"{label}, {list.Count} samples: within +-{SurveyNoiseBand95M} m {100.0 * wi / list.Count:F1} %, median {md:F2} m, p5 {list[list.Count / 20]:F2}, p95 {list[list.Count * 19 / 20]:F2} m -> {(Math.Abs(md) > 0.15 ? "SYSTEMATIC OFFSET" : wi >= 0.95 * list.Count ? "explained by objects on the ground" : "partial")}");
                }
                st.Sort();
                if (st.Count > 0) {
                    int w = st.Count(d => Math.Abs(d) <= SurveyNoiseBand95M);
                    double med = st[st.Count / 2];
                    _out.WriteLine($"stable ground (slope <= 5 deg, outside pit + 100 m, {cells} cells, {st.Count} with E2): within +-{SurveyNoiseBand95M} m {100.0 * w / st.Count:F1} %, median {med:F2} m, p5 {st[st.Count / 20]:F2}, p95 {st[st.Count * 19 / 20]:F2} m -> {(Math.Abs(med) <= 0.15 && w >= 0.95 * st.Count ? "explained by objects on the ground" : Math.Abs(med) > 0.15 ? "SYSTEMATIC OFFSET not explained by vegetation (open data issue)" : "partial")}");
                }
            }
            // three windows of 640 m x 640 m, chosen on a 160 m stride by their change: the largest cut, the largest fill, and the quietest window with data (control)
            double bestCut = -1, bestFill = -1, bestQuiet = double.MaxValue; (int, int) wc = (0, 0), wf = (0, 0), wq = (0, 0);
            for (int y = 0; y + 640 <= km * 1000; y += 160) for (int x = 0; x + 640 <= km * 1000; x += 160) {
                double cut = 0, fill = 0; int n = 0;
                for (int yy = y; yy < y + 640; yy += 32) for (int xx = x; xx < x + 640; xx += 32) { double t = tr[xx, yy]; if (double.IsNaN(t)) continue; double d = store.CellHeight(xx, yy) - t; ++n; if (d > 0) cut += d; else fill -= d; }
                if (n < 300) continue;
                if (cut > bestCut) { bestCut = cut; wc = (x, y); }
                if (fill > bestFill) { bestFill = fill; wf = (x, y); }
                if (cut + fill < bestQuiet) { bestQuiet = cut + fill; wq = (x, y); }
            }
            foreach (var (name, w) in new[] { ("largest cut", wc), ("largest fill", wf), ("quiet control", wq) }) {
                var range = (w.Item1 / 16, w.Item2 / 16, (w.Item1 + 640) / 16 - 1, (w.Item2 + 640) / 16 - 1);
                var res = LigniteEpochDig.Run(store, (x, y) => tr[x, y], range);
                _out.WriteLine($"window '{name}' at sample ({w.Item1}, {w.Item2}), 640 m x 640 m");
                _out.WriteLine(res.ToString());
                _out.WriteLine(FormattableString.Invariant($"   per year over 3.1 years (E0 2022-02 to E2 2025-03): cut {res.CutM3 / 3.1 / 1e6:F3} Mio m3/a, fill {res.FillM3 / 3.1 / 1e6:F3} Mio m3/a"));
                foreach (var f in res.Failures.Take(10)) _out.WriteLine("FAILED " + f);
                Assert.True(res.Failed <= res.Chunks / 100, $"{name}: {res.Failed} of {res.Chunks} chunks failed");
                Assert.InRange(res.CutM3 / Math.Max(1.0, res.RefCutM3), 1 - 1e-6, 1 + 1e-6);
                Assert.InRange(res.FillM3 / Math.Max(1.0, res.RefFillM3), 1 - 1e-6, 1 + 1e-6);
                Assert.True(res.ShapeMaxM <= 1e-6 && res.ShapeMisses == 0, $"{name}: dug-state top surface off by {res.ShapeMaxM:G3} m, {res.ShapeMisses} misses");
            }
        }
    }
}
