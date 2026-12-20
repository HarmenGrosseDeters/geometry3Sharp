using System;
using System.IO;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class SurfaceChangeRadarTests
    {
        readonly ITestOutputHelper _out;
        public SurfaceChangeRadarTests(ITestOutputHelper o) { _out = o; }

        [Fact]
        public void SyntheticCanary_RecoversExactCutFillVolumes_AndMasksCanopySpike()
        {
            // 1000 x 1000 m area at 10 m cells (100 x 100 = 10,000 cells), flat baseline z = 100.0.
            // Inject:
            //   - cut rectangle [200, 300) x [200, 300): -10.0 m => exact 100,000 m3
            //   - fill pad      [500, 600) x [200, 300): +5.0 m  => exact  50,000 m3
            //   - veg spike     [200, 300) x [600, 700): +15.0 m with mask above-ground = +15.0 m => 100% Masked, 0 Fill!
            Func<double, double, double> epochA = (x, y) => 100.0;
            Func<double, double, double> epochB = (x, y) => {
                if (x >= 200.0 && x < 300.0 && y >= 200.0 && y < 300.0) return 90.0;
                if (x >= 500.0 && x < 600.0 && y >= 200.0 && y < 300.0) return 105.0;
                if (x >= 200.0 && x < 300.0 && y >= 600.0 && y < 700.0) return 115.0;
                return 100.0 + 0.1 * Math.Sin(x * 0.05) * Math.Cos(y * 0.05);
            };
            Func<double, double, double> agMask = (x, y) =>
                (x >= 200.0 && x < 300.0 && y >= 600.0 && y < 700.0) ? 15.0 : 0.0;

            var opts = new SurfaceChangeRadarOptions {
                EpochAName = "A", EpochBName = "B", MaskName = "CanaryMask",
                VegBuildingThresholdM = 1.0, MinNoiseM = 0.7, MaxStableSlopeDeg = 5.0, StableBorderMarginM = 50.0
            };
            var res = SurfaceChangeRadar.Compare(epochA, epochB, 0.0, 0.0, 1000.0, 1000.0, 10.0, opts, agMask,
                excludeFromStableMask: (x, y) => (x >= 180.0 && x < 620.0 && y >= 180.0 && y < 320.0));

            Assert.Equal(100, res.Nx);
            Assert.Equal(100, res.Ny);
            Assert.Equal(100, res.CutCells);
            Assert.Equal(100, res.FillCells);
            Assert.Equal(100, res.MaskedVegBuildingCells);
            Assert.Equal(0, res.MaskedNonFiniteCells);
            Assert.Equal(100_000.0, res.CutVolumeM3, 6);
            Assert.Equal(50_000.0, res.FillVolumeM3, 6);
            Assert.Equal(-50_000.0, res.NetVolumeM3, 6);
            Assert.Equal(0.7, res.ThresholdM, 12);
            Assert.Equal(RadarMaskVerdict.Pass, res.MaskVerdict);
            Assert.True(res.StableGroundStats.P95Abs <= 0.1 + 1e-12);

            // Verify every synthetic spike cell is Masked (never Fill)
            for (int iy = 60; iy < 70; ++iy) {
                for (int ix = 20; ix < 30; ++ix) {
                    Assert.Equal(RadarChangeClass.Masked, res.Classes[ix + iy * res.Nx]);
                    Assert.True(double.IsNaN(res.DeltaZ[ix + iy * res.Nx]));
                }
            }
        }

        [Fact]
        public void RobustStats_ExactQuantiles_Determinism_AndCompareWithSurfaceMask()
        {
            double[] vals = { -10.0, -1.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 100.0 };
            var st1 = RadarRobustStats.Compute(vals, noiseBandM: 0.7);
            var st2 = RadarRobustStats.Compute(vals, noiseBandM: 0.7);

            Assert.Equal(10, st1.Count);
            Assert.Equal(0.15, st1.Median, 12);
            Assert.Equal(st1.Median, st2.Median);
            Assert.Equal(st1.MadSigma, st2.MadSigma);
            Assert.Equal(st1.P95, st2.P95);
            Assert.Equal(st1.P95Abs, st2.P95Abs);
            Assert.Equal(0.7, st1.ShareWithinNoiseBand, 12); // 7 of 10 within +-0.7

            // CompareWithSurfaceMask handles non-finite mask samples by failing closed as MaskedNonFiniteCells
            var r = SurfaceChangeRadar.CompareWithSurfaceMask(
                epochA: (x, y) => 10.0,
                epochB: (x, y) => 25.0,
                maskSurfaceZ: (x, y) => x < 10.0 ? double.NaN : (x < 20.0 ? 25.0 : 10.2),
                maskGroundZ: (x, y) => 10.0,
                x0: 0.0, y0: 0.0, widthM: 100.0, heightM: 100.0, cellM: 10.0,
                options: new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, MinNoiseM = 0.7 });
            Assert.Equal(10, r.MaskedNonFiniteCells);
            Assert.Equal(10, r.MaskedVegBuildingCells);
            Assert.Equal(80, r.FillCells);
            Assert.Equal(80 * 100.0 * 15.0, r.FillVolumeM3, 6);
        }

        [Fact]
        public void SimilarityAll2D_ExactPow2_AndValidationGuards()
        {
            Func<double, double, double> baseA = (x, y) => 50.0;
            Func<double, double, double> baseB = (x, y) => (x >= 20.0 && x < 60.0 && y >= 20.0 && y < 60.0) ? 42.0 : 50.0;
            var baseOpts = new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, MinNoiseM = 0.7, StableBorderMarginM = 5.0 };
            var baseRes = SurfaceChangeRadar.Compare(baseA, baseB, 0.0, 0.0, 100.0, 100.0, 10.0, baseOpts);

            // Determinism
            var baseRes2 = SurfaceChangeRadar.Compare(baseA, baseB, 0.0, 0.0, 100.0, 100.0, 10.0, baseOpts);
            Assert.Equal(baseRes.DeltaZ, baseRes2.DeltaZ);
            Assert.Equal(baseRes.Classes, baseRes2.Classes);
            Assert.Equal(baseRes.CutVolumeM3, baseRes2.CutVolumeM3);

            // Exact 2^k scale + translation invariance (aligned axis frame)
            foreach (double sc in new[] { 1.0 / 1024.0, 1024.0 }) {
                double ox = 327_000.0 * sc, oy = 5_642_000.0 * sc, oz = -150.0 * sc;
                var scaledOpts = new SurfaceChangeRadarOptions { FixedThresholdM = 0.7 * sc, MinNoiseM = 0.7 * sc, StableBorderMarginM = 5.0 * sc };
                var sr = SurfaceChangeRadar.Compare(
                    (x, y) => baseA((x - ox) / sc, (y - oy) / sc) * sc + oz,
                    (x, y) => baseB((x - ox) / sc, (y - oy) / sc) * sc + oz,
                    ox, oy, 100.0 * sc, 100.0 * sc, 10.0 * sc, scaledOpts);
                Assert.Equal(baseRes.Classes, sr.Classes);
                Assert.InRange(sr.CutVolumeM3 / (baseRes.CutVolumeM3 * sc * sc * sc), 1.0 - 1e-12, 1.0 + 1e-12);
            }

            // Similarity.All2D() invariance: shifted/scaled frames exercise x0/y0/cellM/slope directly; rotated frames verify inverse-mapped sampling.
            foreach (var s in Similarity.All2D()) {
                var inv = s.Inverse;
                double relTol = s.IsExact ? 1e-12 : 1e-8;
                bool isAxisAligned = (s.Rotation * Vector3d.AxisX - Vector3d.AxisX).Length < 1e-15 && (s.Rotation * Vector3d.AxisY - Vector3d.AxisY).Length < 1e-15;
                if (isAxisAligned) {
                    var o = s.Apply2d(new Vector2d(0.0, 0.0));
                    var sr2 = SurfaceChangeRadar.Compare(
                        (x, y) => { var q = inv(new Vector3d(x, y, 0.0)); return baseA(q.x, q.y) * s.Scale + s.Translation.z; },
                        (x, y) => { var q = inv(new Vector3d(x, y, 0.0)); return baseB(q.x, q.y) * s.Scale + s.Translation.z; },
                        o.x, o.y, 100.0 * s.Scale, 100.0 * s.Scale, 10.0 * s.Scale,
                        new SurfaceChangeRadarOptions { FixedThresholdM = 0.7 * s.Scale, MinNoiseM = 0.7 * s.Scale, StableBorderMarginM = 5.0 * s.Scale });
                    Assert.Equal(baseRes.Classes, sr2.Classes);
                    Assert.InRange(sr2.CutVolumeM3 / (baseRes.CutVolumeM3 * s.Scale * s.Scale * s.Scale), 1.0 - relTol, 1.0 + relTol);
                } else {
                    var rr = SurfaceChangeRadar.Compare(
                        (lx, ly) => { var p = s.Apply2d(new Vector2d(lx, ly)); var q = inv(new Vector3d(p.x, p.y, 0.0)); return baseA(q.x, q.y) * s.Scale + s.Translation.z; },
                        (lx, ly) => { var p = s.Apply2d(new Vector2d(lx, ly)); var q = inv(new Vector3d(p.x, p.y, 0.0)); return baseB(q.x, q.y) * s.Scale + s.Translation.z; },
                        0.0, 0.0, 100.0, 100.0, 10.0,
                        new SurfaceChangeRadarOptions { FixedThresholdM = 0.7 * s.Scale, MinNoiseM = 0.7 * s.Scale, StableBorderMarginM = 5.0 });
                    Assert.Equal(baseRes.Classes, rr.Classes);
                    Assert.InRange(rr.CutVolumeM3 / (baseRes.CutVolumeM3 * s.Scale), 1.0 - relTol, 1.0 + relTol);
                }
            }

            // Validation guards (including tight MaxCells + 1 boundary)
            Assert.Throws<ArgumentNullException>(() => SurfaceChangeRadar.Compare(null, baseB, 0, 0, 100, 100, 10));
            Assert.Throws<ArgumentNullException>(() => SurfaceChangeRadar.Compare(baseA, null, 0, 0, 100, 100, 10));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(baseA, baseB, 0, 0, 5001, 5000, 1.0)); // 25,005,000 > MaxCells
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(baseA, baseB, 0, 0, 100, 100, 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(baseA, baseB, 0, 0, 100, 100, 10.0,
                new SurfaceChangeRadarOptions { VegBuildingThresholdM = 0.0 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(baseA, baseB, 0, 0, 100, 100, 10.0,
                new SurfaceChangeRadarOptions { PassMinShareWithinNoise = 1.5 }));
            Assert.Throws<InvalidOperationException>(() => SurfaceChangeRadar.Compare(
                (x, y) => double.NaN, (x, y) => double.NaN, 0, 0, 100, 100, 10.0)); // all-masked, no auto threshold
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_10x10km_DriftRadar_2022_vs_2025()
        {
            string dir = Environment.GetEnvironmentVariable("G3_EPOCH_DIR") ?? "";
            Assert.True(Directory.Exists(dir), "G3_EPOCH_DIR not set");
            int km = 10, cxKm = 327, cyKm = 5642, e0Km = cxKm - km / 2, n0Km = cyKm - km / 2;
            var e0 = DgmTileStore.DownloadHambach1mAsync(km, centreEastingKm: cxKm, centreNorthingKm: cyKm).GetAwaiter().GetResult();
            var bdom25 = new LigniteEpochDig.TileRasters(dir, "bdom2025", e0Km, n0Km, km, km);
            var dom22 = new LigniteEpochDig.TileRasters(dir, "dom2022", e0Km, n0Km, km, km);
            var ndom23 = new LigniteEpochDig.TileRasters(dir, "ndom2023", e0Km, n0Km, km, km);
            Assert.True(bdom25.Loaded >= km * km - 5, $"bdom2025 loaded {bdom25.Loaded}");
            Assert.True(dom22.Loaded >= km * km - 5, $"dom2022 loaded {dom22.Loaded}");
            Assert.True(ndom23.Loaded >= km * km - 5, $"ndom23 loaded {ndom23.Loaded}");

            Func<double, double, double> e0Fn = (x, y) => e0.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
            Func<double, double, double> bdom25Fn = (x, y) => bdom25[(int)Math.Floor(x), (int)Math.Floor(y)];
            Func<double, double, double> dom22Fn = (x, y) => dom22[(int)Math.Floor(x), (int)Math.Floor(y)];
            Func<double, double, double> ndom23Fn = (x, y) => ndom23[(int)Math.Floor(x), (int)Math.Floor(y)];

            // 2022-only primary pit mask + 100 m rim buffer (low pit region below median-derived rim).
            // Compute exact elevation threshold purely from E0 (no 2025 data touched).
            var e0Samples = new System.Collections.Generic.List<double>(10_000);
            for (int y = 0; y < e0.HeightMetres; y += 100)
                for (int x = 0; x < e0.WidthMetres; x += 100) {
                    double h = e0Fn(x, y);
                    if (double.IsFinite(h)) e0Samples.Add(h);
                }
            var e0Stats = RadarRobustStats.Compute(e0Samples);
            double pitMaxZ = e0Stats.Median - 5.0; // strictly 2022-derived pit depression below surrounding plateau
            int pgNx = km * 100, pgNy = km * 100;
            var pitExclude = new bool[pgNx * pgNy];
            for (int iy = 0; iy < pgNy; ++iy)
                for (int ix = 0; ix < pgNx; ++ix) {
                    double h = e0Fn(ix * 10.0 + 5.0, iy * 10.0 + 5.0);
                    if (!double.IsFinite(h) || h < pitMaxZ) {
                        for (int dy = -10; dy <= 10; ++dy) {
                            int ny = iy + dy;
                            if (ny < 0 || ny >= pgNy) continue;
                            for (int dx = -10; dx <= 10; ++dx) {
                                int nx = ix + dx;
                                if (nx >= 0 && nx < pgNx && dx * dx + dy * dy <= 100)
                                    pitExclude[nx + ny * pgNx] = true;
                            }
                        }
                    }
                }
            Func<double, double, bool> excludePit = (x, y) => {
                int ix = (int)Math.Floor(x / 10.0), iy = (int)Math.Floor(y / 10.0);
                if (ix < 0 || iy < 0 || ix >= pgNx || iy >= pgNy) return true;
                return pitExclude[ix + iy * pgNx];
            };

            // 1. Unmasked baseline (slope-only, matches PR #3024 concept)
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var unmasked = SurfaceChangeRadar.Compare(
                e0Fn, bdom25Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, 10.0,
                new SurfaceChangeRadarOptions { EpochAName = "DGM1_2022", EpochBName = "bDOM50_2025", MaskName = "unmasked", MinNoiseM = 0.7 },
                aboveGroundMask: null, excludeFromStableMask: excludePit);
            _out.WriteLine($"[{sw.ElapsedMilliseconds} ms] {unmasked.Summary()}");
            Assert.True(unmasked.StableGroundStats.Count > 0);
            Assert.True(double.IsFinite(unmasked.CutVolumeM3) && double.IsFinite(unmasked.FillVolumeM3));

            // 2. Primary mask: DOM1_2022 - DGM1_2022 > 1.0 m (2022-only, non-circular)
            sw.Restart();
            var primary = SurfaceChangeRadar.CompareWithSurfaceMask(
                e0Fn, bdom25Fn, dom22Fn, e0Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, 10.0,
                new SurfaceChangeRadarOptions { EpochAName = "DGM1_2022", EpochBName = "bDOM50_2025", MaskName = "DOM1_2022-DGM1_2022>1m", VegBuildingThresholdM = 1.0, MinNoiseM = 0.7 },
                excludeFromStableMask: excludePit);
            _out.WriteLine($"[{sw.ElapsedMilliseconds} ms] {primary.Summary()}");
            Assert.True(primary.StableGroundStats.Count > 0);
            Assert.True(double.IsFinite(primary.CutVolumeM3) && double.IsFinite(primary.FillVolumeM3));

            // 3. Secondary mask: nDOM50_2023 > 1.0 m (2023 bDOM - DGM1, non-circular)
            sw.Restart();
            var secondary = SurfaceChangeRadar.Compare(
                e0Fn, bdom25Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, 10.0,
                new SurfaceChangeRadarOptions { EpochAName = "DGM1_2022", EpochBName = "bDOM50_2025", MaskName = "nDOM50_2023>1m", VegBuildingThresholdM = 1.0, MinNoiseM = 0.7 },
                aboveGroundMask: ndom23Fn, excludeFromStableMask: excludePit);
            _out.WriteLine($"[{sw.ElapsedMilliseconds} ms] {secondary.Summary()}");
            Assert.True(secondary.StableGroundStats.Count > 0);
            Assert.True(double.IsFinite(secondary.CutVolumeM3) && double.IsFinite(secondary.FillVolumeM3));

            // 4. Pre-registered Canary on a copy of the real 10x10 km raster (placed inside a verified unmasked Stable patch)
            int cyCut = -1, cxCut = -1;
            for (int iy = 100; iy + 30 < primary.Ny && cxCut < 0; iy += 10)
                for (int ix = 100; ix + 60 < primary.Nx && cxCut < 0; ix += 10) {
                    bool ok = true;
                    for (int dy = 0; dy < 30 && ok; ++dy)
                        for (int dx = 0; dx < 60 && ok; ++dx) {
                            int idx = (ix + dx) + (iy + dy) * primary.Nx;
                            if (primary.Classes[idx] != RadarChangeClass.Stable || !primary.StableGroundMask[idx])
                                ok = false;
                        }
                    if (ok) { cxCut = ix; cyCut = iy; }
                }
            Assert.True(cxCut >= 0, "Could not find a 600x300 m unmasked stable patch for the real-data canary.");
            double xCut0 = cxCut * 10.0, yCut0 = cyCut * 10.0;
            double xFill0 = (cxCut + 20) * 10.0, yFill0 = cyCut * 10.0;
            double xSpike0 = (cxCut + 40) * 10.0, ySpike0 = cyCut * 10.0;

            var canary = SurfaceChangeRadar.Compare(
                e0Fn,
                (x, y) => {
                    if (x >= xCut0 && x < xCut0 + 100.0 && y >= yCut0 && y < yCut0 + 100.0) return e0Fn(x, y) - 10.0;
                    if (x >= xFill0 && x < xFill0 + 100.0 && y >= yFill0 && y < yFill0 + 100.0) return e0Fn(x, y) + 5.0;
                    if (x >= xSpike0 && x < xSpike0 + 100.0 && y >= ySpike0 && y < ySpike0 + 100.0) return e0Fn(x, y) + 15.0;
                    return bdom25Fn(x, y);
                },
                0.0, 0.0, e0.WidthMetres, e0.HeightMetres, 10.0,
                new SurfaceChangeRadarOptions {
                    EpochAName = "DGM1_2022", EpochBName = "bDOM50_2025_canary", MaskName = "DOM1_2022-DGM1_2022>1m+spike",
                    VegBuildingThresholdM = 1.0, MinNoiseM = 0.7, FixedThresholdM = primary.ThresholdM
                },
                aboveGroundMask: (x, y) => {
                    if (x >= xSpike0 && x < xSpike0 + 100.0 && y >= ySpike0 && y < ySpike0 + 100.0) return 15.0;
                    double s = dom22Fn(x, y), g = e0Fn(x, y);
                    return double.IsFinite(s) && double.IsFinite(g) ? s - g : double.NaN;
                },
                excludeFromStableMask: excludePit);

            double dCut = canary.CutVolumeM3 - primary.CutVolumeM3;
            double dFill = canary.FillVolumeM3 - primary.FillVolumeM3;
            int spikeMasked = 0, spikeFill = 0;
            for (int iy = cyCut; iy < cyCut + 10; ++iy)
                for (int ix = cxCut + 40; ix < cxCut + 50; ++ix) {
                    var cls = canary.Classes[ix + iy * canary.Nx];
                    if (cls == RadarChangeClass.Masked) spikeMasked++;
                    if (cls == RadarChangeClass.Fill) spikeFill++;
                }
            int perturbedOther = 0;
            for (int iy = 0; iy < primary.Ny; ++iy)
                for (int ix = 0; ix < primary.Nx; ++ix) {
                    bool inCut = ix >= cxCut && ix < cxCut + 10 && iy >= cyCut && iy < cyCut + 10;
                    bool inFill = ix >= cxCut + 20 && ix < cxCut + 30 && iy >= cyCut && iy < cyCut + 10;
                    bool inSpike = ix >= cxCut + 40 && ix < cxCut + 50 && iy >= cyCut && iy < cyCut + 10;
                    if (inCut || inFill || inSpike) continue;
                    int idx = ix + iy * primary.Nx;
                    if (canary.Classes[idx] != primary.Classes[idx]) perturbedOther++;
                }

            _out.WriteLine($"Canary at ({cxCut * 10},{cyCut * 10}): dCut={dCut:F1} m3 (expect 100000), dFill={dFill:F1} m3 (expect 50000), spikeMasked={spikeMasked}/100, spikeFill={spikeFill}, otherChanged={perturbedOther}");
            Assert.InRange(dCut / 100_000.0, 0.999, 1.001);
            Assert.InRange(dFill / 50_000.0, 0.999, 1.001);
            Assert.Equal(100, spikeMasked);
            Assert.Equal(0, spikeFill);
            Assert.Equal(0, perturbedOther);
        }
    }
}
