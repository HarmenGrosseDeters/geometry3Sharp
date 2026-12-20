using System;
using System.IO;
using System.Text.Json;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class LigniteEvalScorecardTests
    {
        readonly ITestOutputHelper _out;
        public LigniteEvalScorecardTests(ITestOutputHelper output) { _out = output; }

        [Fact]
        public void Canary_MatchesAnalyticalGroundTruth_AndPassesChecks()
        {
            var (card, check) = LigniteEvalRunner.RunCanary(x0: 0.0, y0: 0.0, z0: 100.0, cellM: 25.0);
            _out.WriteLine(card.ToMarkdown());

            Assert.True(check.Passed, check.Detail);
            Assert.True(card.Canary.Executed && card.Canary.Passed);
            Assert.True(card.DeclaredNonCircular);

            // Analytical volumes: cut = 400 * 400 * 10 = 1,600,000 m3, fill = 200 * 200 * 5 = 200,000 m3
            Assert.Equal(1_600_000.0, card.DesignVolumes.CutM3, 6);
            Assert.Equal(200_000.0, card.DesignVolumes.FillM3, 6);
            Assert.Equal(-1_400_000.0, card.DesignVolumes.NetM3, 6);
            Assert.Equal(card.DesignVolumes.CutM3, card.ActualVolumes.CutM3, 6);
            Assert.Equal(card.DesignVolumes.FillM3, card.ActualVolumes.FillM3, 6);

            Assert.Equal(1.0, card.VsEpochB.DesignCutIoU, 12);
            Assert.Equal(1.0, card.VsEpochB.DesignCutIoURaw, 12);
            Assert.Equal(0.0, card.VsEpochB.DesignVsE2RmsM, 12);
            Assert.Equal(0.0, card.VsEpochB.DesignVsE2MaxAbsM, 12);
            Assert.True(card.VsEpochB.HausdorffComputed);
            Assert.InRange(card.VsEpochB.HausdorffUpperM, 0.0, 1e-2);

            Assert.True(card.Radar.StableCount > 0);
            Assert.Equal(0.0, card.Radar.StableP5M, 12);
            Assert.Equal(0.0, card.Radar.StableP95M, 12);
            Assert.Equal(0.0, card.Radar.StableP95AbsM, 12);

            Assert.Equal(200_000.0, card.MassHaul.AllocatedM3, 6);
            Assert.Equal(1_400_000.0, card.MassHaul.SpoilM3, 6);
            Assert.Equal(0.0, card.MassHaul.BorrowM3, 6);
            Assert.Equal(50_000_000.0, card.MassHaul.PureHaulWork, 6);
            Assert.Equal(50_000_000.0, card.MassHaul.TotalHaulWork, 6);
            Assert.Equal(250.0, card.MassHaul.MeanHaulDistanceM, 6);
            Assert.True(card.RuntimeMs.TotalMs >= 0.0);

            // Other valid 100 m macro-block divisors (20 m, 50 m) hit the exact same analytical values; invalid divisors throw.
            var (_, c20) = LigniteEvalRunner.RunCanary(cellM: 20.0);
            var (_, c50) = LigniteEvalRunner.RunCanary(cellM: 50.0);
            Assert.True(c20.Passed, c20.Detail);
            Assert.True(c50.Passed, c50.Detail);
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.BuildCanaryScenario(cellM: 30.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.BuildCanaryScenario(cellM: 10.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.BuildCanaryScenario(cellM: 500.0));
        }

        [Fact]
        public void PartialMatch_ReportsNonTrivialIoU_AndAsymmetricHausdorff()
        {
            // E0 flat at 0 m. Design cuts [100, 300) x [100, 300) down 10 m.
            // E2 cuts [200, 400) x [100, 300) down 10 m (50% overlap -> IoU = 1/3).
            Func<double, double, double> e0 = (x, y) => 0.0;
            Func<double, double, double> dFn = (x, y) => (x >= 100.0 && x < 300.0 && y >= 100.0 && y < 300.0) ? -10.0 : 0.0;
            Func<double, double, double> e2 = (x, y) => (x >= 200.0 && x < 400.0 && y >= 100.0 && y < 300.0) ? -10.0 : 0.0;
            var design = DesignSurface.FromFunction(dFn, kind: DesignSurfaceKind.Mixed, existingZ: e0, name: "PartialBox", baseEpochName: "E0", floorZ: -10.0);

            var card = LigniteEvalRunner.Evaluate(e0, design, e2, new LigniteEvalOptions
            {
                Mode = "eval",
                Label = "partial-match",
                X0 = 0.0, Y0 = 0.0, WidthM = 500.0, HeightM = 400.0, CellM = 25.0,
                NoiseBandM = 0.5,
                HausdorffToleranceM = 0.05
            });

            Assert.Equal(1.0 / 3.0, card.VsEpochB.DesignCutIoU, 9);
            Assert.Equal(10.0, card.VsEpochB.DesignVsE2MaxAbsM, 9);
            Assert.True(card.VsEpochB.HausdorffComputed);
            Assert.InRange(card.VsEpochB.HausdorffLowerM, 9.5, 10.1);
            Assert.InRange(card.VsEpochB.HausdorffUpperM, 9.9, 10.2);
            // Stable band around edges is 0; overall all-valid has cut (-10) in p5 and 0 in p95.
            Assert.Equal(-10.0, card.Radar.AllValidP5M, 9);
            Assert.Equal(10.0, card.Radar.AllValidP95AbsM, 9);
        }

        [Fact]
        public void Scorecard_IsTranslationInvariant_AndDeterministic()
        {
            var (baseCard, baseCheck) = LigniteEvalRunner.RunCanary(x0: 0.0, y0: 0.0, z0: 100.0, cellM: 25.0);
            var (shiftCard, shiftCheck) = LigniteEvalRunner.RunCanary(x0: 322_000.0, y0: 5_637_000.0, z0: -250.0, cellM: 25.0);
            var (repeatCard, _) = LigniteEvalRunner.RunCanary(x0: 0.0, y0: 0.0, z0: 100.0, cellM: 25.0);

            Assert.True(baseCheck.Passed, baseCheck.Detail);
            Assert.True(shiftCheck.Passed, shiftCheck.Detail);

            Assert.Equal(baseCard.DesignVolumes.CutM3, shiftCard.DesignVolumes.CutM3, 6);
            Assert.Equal(baseCard.DesignVolumes.FillM3, shiftCard.DesignVolumes.FillM3, 6);
            Assert.Equal(baseCard.DesignVolumes.NetM3, shiftCard.DesignVolumes.NetM3, 6);
            Assert.Equal(baseCard.VsEpochB.DesignCutIoU, shiftCard.VsEpochB.DesignCutIoU, 12);
            Assert.Equal(baseCard.MassHaul.PureHaulWork, shiftCard.MassHaul.PureHaulWork, 6);
            Assert.Equal(baseCard.Radar.StableP95AbsM, shiftCard.Radar.StableP95AbsM, 12);

            // Determinism (numeric metrics match exactly across runs, excluding wall-clock RuntimeMs).
            Assert.Equal(baseCard.DesignVolumes.CutM3, repeatCard.DesignVolumes.CutM3, 12);
            Assert.Equal(baseCard.VsEpochB.HausdorffLowerM, repeatCard.VsEpochB.HausdorffLowerM, 12);
            Assert.Equal(baseCard.VsEpochB.HausdorffUpperM, repeatCard.VsEpochB.HausdorffUpperM, 12);
            Assert.Equal(baseCard.MassHaul.TotalRelaxations, repeatCard.MassHaul.TotalRelaxations);
            Assert.Equal(baseCard.Radar.AllValidP5M, repeatCard.Radar.AllValidP5M, 12);
            Assert.Equal(baseCard.Radar.AllValidP95M, repeatCard.Radar.AllValidP95M, 12);
        }

        [Fact]
        public void JsonAndMarkdown_ContainAllRequiredMetrics_AndHandleNaNSafely()
        {
            var (card, _) = LigniteEvalRunner.RunCanary();
            string json = card.ToJson();
            string md = card.ToMarkdown();

            using var doc = JsonDocument.Parse(json);
            var root = doc.RootElement;
            Assert.Equal("1.0", root.GetProperty("schemaVersion").GetString());
            Assert.True(root.TryGetProperty("designVolumes", out _));
            Assert.True(root.TryGetProperty("actualVolumes", out _));
            Assert.True(root.TryGetProperty("vsEpochB", out var vs));
            Assert.True(vs.TryGetProperty("designCutIoU", out _));
            Assert.True(vs.TryGetProperty("hausdorffUpperM", out _));
            Assert.True(root.TryGetProperty("radar", out var rad));
            Assert.True(rad.TryGetProperty("stableP5M", out _));
            Assert.True(rad.TryGetProperty("stableP95M", out _));
            Assert.True(rad.TryGetProperty("stableP95AbsM", out _));
            Assert.True(root.TryGetProperty("massHaul", out var mh));
            Assert.True(mh.TryGetProperty("pureHaulWork", out _));
            Assert.True(root.TryGetProperty("exactDig", out var ed));
            Assert.True(ed.TryGetProperty("fallbacks", out _));
            Assert.True(root.TryGetProperty("runtimeMs", out _));
            Assert.True(root.TryGetProperty("canary", out _));

            Assert.Contains("Design cut / fill / net", md);
            Assert.Contains("Cut IoU", md);
            Assert.Contains("Hausdorff", md);
            Assert.Contains("Radar stable", md);
            Assert.Contains("Mass haul work", md);
            Assert.Contains("Exact-dig fallbacks", md);
            Assert.Contains("Runtime total", md);
            Assert.Contains("synthetic geology", md);

            // Missing/NaN E2 must serialize cleanly without throwing.
            Func<double, double, double> e0 = (x, y) => 0.0;
            var design = DesignSurface.FromFunction(e0, kind: DesignSurfaceKind.Mixed, existingZ: e0, name: "NanCheck", baseEpochName: "E0", floorZ: -10.0);
            var nanCard = LigniteEvalRunner.Evaluate(e0, design, (x, y) => double.NaN, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0
            });
            Assert.False(nanCard.VsEpochB.HausdorffComputed);
            Assert.Contains("NaN", nanCard.ToJson());

            // Atomic file write check.
            string tmpDir = Path.Combine(Path.GetTempPath(), "g3_lignite_eval_" + Guid.NewGuid().ToString("N"));
            try
            {
                string jp = Path.Combine(tmpDir, "score.json");
                string mp = Path.Combine(tmpDir, "score.md");
                card.WriteOutputs(jp, mp);
                Assert.True(File.Exists(jp) && new FileInfo(jp).Length > 100);
                Assert.True(File.Exists(mp) && new FileInfo(mp).Length > 100);
            }
            finally
            {
                if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
            }
        }

        [Fact]
        public void Guards_RejectFutureEpoch_MaxCells_HealthLogCounts_AndBadTiles()
        {
            Func<double, double, double> flat = (x, y) => 0.0;
            var badDesign = DesignSurface.FromFunction(flat, kind: DesignSurfaceKind.Mixed, existingZ: flat, name: "PlanFrom2025", baseEpochName: "E2", floorZ: -10.0);
            Assert.Throws<InvalidOperationException>(() => LigniteEvalRunner.Evaluate(flat, badDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0
            }));

            var okDesign = DesignSurface.FromFunction(flat, kind: DesignSurfaceKind.Mixed, existingZ: flat, name: "ValidRule", baseEpochName: "E0", floorZ: -10.0);
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 1000.0, HeightM = 1000.0, CellM = 1.0, MaxCells = 100
            }));

            // Health log accounting populates exact-dig fallback counters.
            var log = new BooleanHealthLog();
            log.Record(new BooleanHealthEntry { Source = "test", Succeeded = true, RoundingClean = true });
            log.Record(new BooleanHealthEntry { Source = "test", Succeeded = false, RoundingClean = false, NotCleanReason = "refused" });
            var card = LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0
            }, healthLog: log);
            Assert.Equal("health-log", card.ExactDig.Source);
            Assert.Equal(2, card.ExactDig.TotalCuts);
            Assert.Equal(1, card.ExactDig.Fallbacks);
            Assert.Equal(0.5, card.ExactDig.FallbackRate, 12);

            // Corrupt .f32 tile length throws InvalidDataException.
            string tmpDir = Path.Combine(Path.GetTempPath(), "g3_lignite_tile_" + Guid.NewGuid().ToString("N"));
            try
            {
                Directory.CreateDirectory(tmpDir);
                File.WriteAllBytes(Path.Combine(tmpDir, "e2_322_5637.f32"), new byte[123]);
                Assert.Throws<InvalidDataException>(() => new EvalTileRaster(tmpDir, "e2", 322, 5637, 1, 1));
            }
            finally
            {
                if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
            }
        }

        [Fact]
        public void ScaleInvariance_Pow2_PreservesAllDimensionlessAndScaledMetrics()
        {
            LigniteEvalScorecard RunAtScale(double s)
            {
                Func<double, double, double> e0 = (x, y) => 10.0 * s;
                Func<double, double, double> dFn = (x, y) =>
                {
                    if (x >= 200.0 * s && x < 600.0 * s && y >= 200.0 * s && y < 600.0 * s)
                        return 0.0;
                    if (x >= 700.0 * s && x < 900.0 * s && y >= 200.0 * s && y < 400.0 * s)
                        return 15.0 * s;
                    return 10.0 * s;
                };
                // Add deterministic non-zero stable noise (2.0 * s) in an interior patch so Radar.Verdict is exercised.
                Func<double, double, double> e2 = (x, y) =>
                {
                    double baseZ = dFn(x, y);
                    if (x >= 100.0 * s && x < 175.0 * s && y >= 100.0 * s && y < 500.0 * s)
                        return baseZ + 2.0 * s;
                    return baseZ;
                };
                var design = DesignSurface.FromFunction(dFn, kind: DesignSurfaceKind.Mixed, existingZ: e0, name: "ScaleBox", baseEpochName: "E0", floorZ: 0.0);
                return LigniteEvalRunner.Evaluate(e0, design, e2, new LigniteEvalOptions
                {
                    X0 = 0.0, Y0 = 0.0, WidthM = 1000.0 * s, HeightM = 1000.0 * s, CellM = 25.0 * s,
                    NoiseBandM = 0.7 * s,
                    HausdorffToleranceM = 0.05 * s,
                    StableBorderMarginM = 50.0 * s,
                    VegBuildingThresholdM = 1.0 * s,
                    RadarPassMaxP95AbsM = 1.5 * s,
                    RadarPartialMaxP95AbsM = 3.0 * s,
                    RadarPassMaxAbsMedianM = 0.25 * s
                });
            }

            var c1 = RunAtScale(1.0);
            foreach (double s in new[] { 0.125, 8.0 })
            {
                var cs = RunAtScale(s);
                double s3 = s * s * s;
                double s4 = s3 * s;
                Assert.Equal(c1.DesignVolumes.CutM3 * s3, cs.DesignVolumes.CutM3, 6);
                Assert.Equal(c1.DesignVolumes.FillM3 * s3, cs.DesignVolumes.FillM3, 6);
                Assert.Equal(c1.DesignVolumes.NetM3 * s3, cs.DesignVolumes.NetM3, 6);
                Assert.Equal(c1.VsEpochB.DesignCutIoU, cs.VsEpochB.DesignCutIoU, 12);
                Assert.Equal(c1.VsEpochB.DesignVsE2RmsM * s, cs.VsEpochB.DesignVsE2RmsM, 9);
                Assert.Equal(c1.VsEpochB.DesignVsE2MaxAbsM * s, cs.VsEpochB.DesignVsE2MaxAbsM, 9);
                Assert.InRange(cs.VsEpochB.HausdorffUpperM / s, c1.VsEpochB.HausdorffLowerM - 0.1, c1.VsEpochB.HausdorffUpperM + 0.1);
                Assert.Equal(c1.Radar.AllValidP5M * s, cs.Radar.AllValidP5M, 9);
                Assert.Equal(c1.Radar.AllValidP95M * s, cs.Radar.AllValidP95M, 9);
                Assert.Equal(c1.Radar.StableP95AbsM * s, cs.Radar.StableP95AbsM, 9);
                Assert.Equal(c1.Radar.Verdict, cs.Radar.Verdict);
                Assert.Equal(c1.MassHaul.MeanHaulDistanceM * s, cs.MassHaul.MeanHaulDistanceM, 9);
                Assert.Equal(c1.MassHaul.PureHaulWork * s4, cs.MassHaul.PureHaulWork, 4);
            }
        }

        [Fact]
        public void ZeroStableCells_And_DownsampledHausdorff_And_VegMask_WorkCleanly()
        {
            Func<double, double, double> flat = (x, y) => 10.0;
            var design = DesignSurface.FromFunction(flat, kind: DesignSurfaceKind.Mixed, existingZ: flat, name: "Flat", baseEpochName: "E0", floorZ: 0.0);

            // Narrow 100x100 m domain with default 50 m border margin -> 0 stable cells, must NOT crash.
            var narrow = LigniteEvalRunner.Evaluate(flat, design, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 100.0, HeightM = 100.0, CellM = 25.0, StableBorderMarginM = 50.0, NoiseBandM = 0.7
            });
            Assert.Equal(0, narrow.Radar.StableCount);
            Assert.Equal("NotEvaluated", narrow.Radar.Verdict);

            // Uniform steep slope (> 5 deg) -> 0 stable cells, must NOT crash.
            Func<double, double, double> steep = (x, y) => 0.25 * x; // ~14 deg
            var steepDesign = DesignSurface.FromFunction(steep, kind: DesignSurfaceKind.Mixed, existingZ: steep, name: "Steep", baseEpochName: "E0", floorZ: -100.0);
            var steepCard = LigniteEvalRunner.Evaluate(steep, steepDesign, steep, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 500.0, HeightM = 500.0, CellM = 25.0, MaxStableSlopeDeg = 5.0
            });
            Assert.Equal(0, steepCard.Radar.StableCount);
            Assert.Equal("NotEvaluated", steepCard.Radar.Verdict);

            // Downsampled Hausdorff (stride > 1) and vegetation/building masking.
            Func<double, double, double> vegMask = (x, y) => (x >= 100.0 && x < 200.0 && y >= 100.0 && y < 200.0) ? 5.0 : 0.0;
            var strideCard = LigniteEvalRunner.Evaluate(flat, design, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 500.0, HeightM = 500.0, CellM = 25.0,
                HausdorffMaxGridSide = 5, VegBuildingThresholdM = 1.0
            }, aboveGroundMask: vegMask);
            Assert.True(strideCard.VsEpochB.HausdorffComputed);
            Assert.Contains("stride=", strideCard.VsEpochB.HausdorffMethod);
            Assert.Equal("bdom-above-ground", strideCard.Radar.MaskName);
            Assert.True(strideCard.Radar.MaskedFraction > 0.0);

            // IncludeHausdorff = false disables Hausdorff cleanly.
            var noH = LigniteEvalRunner.Evaluate(flat, design, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 25.0, IncludeHausdorff = false
            });
            Assert.False(noH.VsEpochB.HausdorffComputed);
            Assert.Equal("disabled", noH.VsEpochB.HausdorffMethod);
        }

        [Fact]
        public void ComputeCellCountOverflow_And_OptionValidation_And_TileSecurity()
        {
            Func<double, double, double> flat = (x, y) => 0.0;
            var okDesign = DesignSurface.FromFunction(flat, kind: DesignSurfaceKind.Mixed, existingZ: flat, name: "Ok", baseEpochName: "E0", floorZ: -10.0);

            // Huge span/cell overflow (must NOT silently wrap to 1x1).
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 1e20, HeightM = 100.0, CellM = 1.0
            }));
            // Sub-cell span (< 1 cell).
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 5.0, HeightM = 100.0, CellM = 10.0
            }));
            // Unvalidated options.
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, MaxCells = (long)int.MaxValue + 1
            }));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, HausdorffToleranceM = 0.0
            }));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, HausdorffMaxSubdivisions = 0
            }));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, HausdorffMaxGridSide = 1
            }));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, MaxHaulZonesPerSide = 1
            }));
            Assert.Throws<ArgumentOutOfRangeException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, ExactDigTotalCuts = 2, ExactDigFallbacks = 3
            }));
            // Conflicting healthLog + CLI counters must throw.
            var log = new BooleanHealthLog();
            log.Record(new BooleanHealthEntry { Source = "t", Succeeded = true, RoundingClean = true });
            Assert.Throws<ArgumentException>(() => LigniteEvalRunner.Evaluate(flat, okDesign, flat, new LigniteEvalOptions
            {
                X0 = 0.0, Y0 = 0.0, WidthM = 200.0, HeightM = 200.0, CellM = 50.0, ExactDigTotalCuts = 5, ExactDigFallbacks = 1
            }, healthLog: log));

            // EvalTileRaster path traversal rejection + valid Y-flip read + non-finite Sample safety.
            string tmpDir = Path.Combine(Path.GetTempPath(), "g3_lignite_yflip_" + Guid.NewGuid().ToString("N"));
            try
            {
                Directory.CreateDirectory(tmpDir);
                Assert.Throws<ArgumentException>(() => new EvalTileRaster(tmpDir, "../evil", 322, 5637, 1, 1));
                Assert.Throws<ArgumentException>(() => new EvalTileRaster(tmpDir, "sub/tile", 322, 5637, 1, 1));
                Assert.Throws<ArgumentException>(() => new EvalTileRaster(tmpDir, @"sub\tile", 322, 5637, 1, 1));
                Assert.Throws<ArgumentOutOfRangeException>(() => new EvalTileRaster(tmpDir, "e2", 322, 5637, 1000, 1000));

                int n = DgmTileStore.TileSize;
                var vals = new float[n * n];
                // Row 0 in file is north (gy = n - 1); row n - 1 in file is south (gy = 0).
                vals[(n - 1 - 0) * n + 7] = 42.5f;     // (gx=7, gy=0)
                vals[(n - 1 - 13) * n + 5] = 99.25f;   // (gx=5, gy=13)
                byte[] bytes = new byte[4 * n * n];
                Buffer.BlockCopy(vals, 0, bytes, 0, bytes.Length);
                File.WriteAllBytes(Path.Combine(tmpDir, "e2_322_5637.f32"), bytes);

                var raster = new EvalTileRaster(tmpDir, "e2", 322, 5637, 1, 1);
                Assert.Equal(1, raster.LoadedTiles);
                Assert.Equal(42.5, raster.Sample(7.2, 0.9), 6);
                Assert.Equal(99.25, raster.Sample(5.0, 13.0), 6);
                Assert.True(double.IsNaN(raster.Sample(double.NaN, 0.0)));
                Assert.True(double.IsNaN(raster.Sample(double.PositiveInfinity, 0.0)));
                Assert.True(double.IsNaN(raster.Sample(-1.0, 0.0)));
                Assert.True(double.IsNaN(raster.Sample(n, 0.0)));
            }
            finally
            {
                if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
            }
        }
    }
}
