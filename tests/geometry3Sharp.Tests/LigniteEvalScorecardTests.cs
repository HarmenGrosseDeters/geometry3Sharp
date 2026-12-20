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
            Assert.True(card.MassHaul.PureHaulWork > 0.0);
            Assert.True(card.MassHaul.MeanHaulDistanceM > 200.0 && card.MassHaul.MeanHaulDistanceM < 700.0);
            Assert.True(card.RuntimeMs.TotalMs >= 0.0);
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
    }
}
