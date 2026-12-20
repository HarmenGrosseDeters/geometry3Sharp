using System;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Phase 2 non-circular 3-way comparison tests (stacked on PR #3095).
    /// Procedural oracle tests run in CI; the real Hambach run requires G3_REAL_TERRAIN=1 and G3_EPOCH_DIR (tools/epoch_rasters.py).
    /// </summary>
    public class DesignSurfaceEpochComparisonTests
    {
        readonly ITestOutputHelper _out;
        public DesignSurfaceEpochComparisonTests(ITestOutputHelper o) { _out = o; }

        [Fact]
        public void PerfectMatch_Viable_IoUOne_ZeroRms()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            Func<double, double, double> e2 = (x, y) => (x >= 200 && x < 600 && y >= 200 && y < 600) ? 70.0 : 100.0;
            var d = DesignSurface.FromFunction(e2, DesignSurfaceKind.CutOnly, e0, name: "RuleTarget", baseEpochName: "E0");

            var rep = DesignSurfaceEpochComparison.Compare(e0, d, e2, e2, 0, 0, 1000, 1000, cellM: 20.0);
            _out.WriteLine(rep.Summary());

            Assert.True(rep.NonCircular);
            Assert.False(rep.TriggerPivotToPitShell);
            Assert.Equal("RULE_DESIGN_VIABLE", rep.Verdict);
            Assert.Equal(1.0, rep.DesignCutIoU, 12);
            Assert.Equal(1.0, rep.DesignCutIoURaw, 12);
            Assert.Equal(1.0, rep.SimCutIoU, 12);
            Assert.Equal(0.0, rep.DesignVsE2Dz.RmsM, 12);
            Assert.Equal(0.0, rep.SimVsDesignDz.RmsM, 12);
            Assert.Equal(1.0, rep.DesignRmsImprovementOverE0, 12);
            Assert.Equal(1.0, rep.SimRmsImprovementOverE0, 12);
        }

        [Fact]
        public void WrongDirection_TriggersPivotByLowIoU()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            Func<double, double, double> e2 = (x, y) => (x >= 600 && x < 900 && y >= 200 && y < 600) ? 70.0 : 100.0;
            Func<double, double, double> wrongRaw = (x, y) => (x >= 100 && x < 400 && y >= 200 && y < 600) ? 70.0 : 100.0;
            var d = DesignSurface.FromFunction(wrongRaw, DesignSurfaceKind.CutOnly, e0, name: "WrongDir", baseEpochName: "E0");

            var rep = DesignSurfaceEpochComparison.Compare(e0, d, wrongRaw, e2, 0, 0, 1000, 1000, cellM: 20.0);
            _out.WriteLine(rep.Summary());

            Assert.True(rep.TriggerPivotToPitShell);
            Assert.Equal("PIVOT_TO_PIT_SHELL", rep.Verdict);
            Assert.Equal(0.0, rep.DesignCutIoU, 12);
            Assert.True(rep.DesignRmsImprovementOverE0 < 0.0);
            Assert.True(rep.SimRmsImprovementOverE0 < 0.0);
        }

        [Fact]
        public void HighIoUButWorseRms_StillTriggersPivot()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            // E2 cuts 20 m, D cuts 40 m: IoU = 20/40 = 0.50 >= 0.30, yet |D-E2| = 20 == |E0-E2| = 20 (no RMS improvement)
            Func<double, double, double> e2 = (x, y) => (x >= 200 && x < 600 && y >= 200 && y < 600) ? 80.0 : 100.0;
            Func<double, double, double> overDug = (x, y) => (x >= 200 && x < 600 && y >= 200 && y < 600) ? 60.0 : 100.0;
            var d = DesignSurface.FromFunction(overDug, DesignSurfaceKind.CutOnly, e0, name: "OverDug", baseEpochName: "E0");

            var rep = DesignSurfaceEpochComparison.Compare(e0, d, overDug, e2, 0, 0, 1000, 1000, cellM: 20.0);
            _out.WriteLine(rep.Summary());

            Assert.True(rep.DesignCutIoU >= 0.3, $"expected IoU >= 0.3, got {rep.DesignCutIoU:F3}");
            Assert.True(rep.TriggerPivotToPitShell);
            Assert.Equal("PIVOT_TO_PIT_SHELL", rep.Verdict);
        }

        [Fact]
        public void ExecutionLimited_SeparatesDesignSuccessFromMachineShortfall()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            Func<double, double, double> e2 = (x, y) => (x >= 200 && x < 600 && y >= 200 && y < 600) ? 70.0 : 100.0;
            Func<double, double, double> simPartial = (x, y) => (x >= 200 && x < 240 && y >= 200 && y < 600) ? 70.0 : 100.0;
            var d = DesignSurface.FromFunction(e2, DesignSurfaceKind.CutOnly, e0, name: "GoodDesign", baseEpochName: "E0");

            var rep = DesignSurfaceEpochComparison.Compare(e0, d, simPartial, e2, 0, 0, 1000, 1000, cellM: 20.0);
            _out.WriteLine(rep.Summary());

            Assert.False(rep.TriggerPivotToPitShell);
            Assert.Equal("EXECUTION_LIMITED", rep.Verdict);
            Assert.Equal(1.0, rep.DesignCutIoU, 12);
            Assert.True(rep.SimVsDesignDz.RmsM > rep.DesignVsE2Dz.RmsM);
        }

        [Fact]
        public void PivotThresholdAndNoiseBand_ExactSensitivity()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            // Noise-band separation: 0.5 m cut is within 0.7 m noise band (masked out of DesignCutIoU, visible in DesignCutIoURaw)
            Func<double, double, double> e2Small = (x, y) => x < 100 ? 99.5 : 100.0;
            Func<double, double, double> dSmall = (x, y) => x >= 100 && x < 200 ? 99.5 : 100.0;
            var repSmall = DesignSurfaceEpochComparison.Compare(e0, DesignSurface.FromFunction(dSmall, DesignSurfaceKind.CutOnly, e0, baseEpochName: "E0"),
                dSmall, e2Small, 0, 0, 400, 20, cellM: 20.0);
            Assert.Equal(1.0, repSmall.DesignCutIoU, 12);    // both zero above 0.7 m band
            Assert.Equal(0.0, repSmall.DesignCutIoURaw, 12); // disjoint at 0.0 m threshold

            // Threshold boundary: E2 cuts x in [0, 400), D cuts x in [0, 100) by same depth -> IoU = 0.25 < 0.30 (pivot)
            Func<double, double, double> e2Band = (x, y) => x < 400 ? 80.0 : 100.0;
            Func<double, double, double> d25 = (x, y) => x < 100 ? 80.0 : 100.0;
            var rep25 = DesignSurfaceEpochComparison.Compare(e0, DesignSurface.FromFunction(d25, DesignSurfaceKind.CutOnly, e0, baseEpochName: "E0"),
                d25, e2Band, 0, 0, 400, 20, cellM: 20.0);
            Assert.Equal(0.25, rep25.DesignCutIoU, 12);
            Assert.True(rep25.TriggerPivotToPitShell);

            // IoU = 0.30 exactly (>= 0.30) and RMS improves -> does NOT pivot
            Func<double, double, double> d30 = (x, y) => x < 120 ? 80.0 : 100.0;
            var rep30 = DesignSurfaceEpochComparison.Compare(e0, DesignSurface.FromFunction(d30, DesignSurfaceKind.CutOnly, e0, baseEpochName: "E0"),
                d30, e2Band, 0, 0, 400, 20, cellM: 20.0);
            Assert.Equal(0.30, rep30.DesignCutIoU, 12);
            Assert.False(rep30.TriggerPivotToPitShell);
        }

        [Fact]
        public void CircularDesign_AndInvalidArguments_AreRefused()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            Func<double, double, double> e2 = (x, y) => 80.0;

            foreach (string badName in new[] { "E2", "e2", "bdom_e2", "bdom2025", "epoch_2025", "nDOM2023", "E1" }) {
                var bad = DesignSurface.FromFunction(e2, DesignSurfaceKind.CutOnly, e0, baseEpochName: badName);
                Assert.Throws<InvalidOperationException>(() => DesignSurfaceEpochComparison.Compare(e0, bad, e0, e2, 0, 0, 200, 200, 20.0));
            }

            var ok = DesignSurface.FromFunction(e2, DesignSurfaceKind.CutOnly, e0, baseEpochName: "E0");
            Assert.Throws<ArgumentOutOfRangeException>(() => DesignSurfaceEpochComparison.Compare(e0, ok, e0, e2, 0, 0, 200, 200, 20.0, noiseBandM: -0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => DesignSurfaceEpochComparison.Compare(e0, ok, e0, e2, 0, 0, 200, 200, 20.0, noiseBandM: double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => DesignSurfaceEpochComparison.Compare(e0, ok, e0, e2, 0, 0, 200, 200, 20.0, pivotIoUThreshold: 1.5));
            Assert.Throws<ArgumentOutOfRangeException>(() => DesignSurfaceEpochComparison.Compare(e0, ok, e0, e2, 0, 0, 10_000, 10_000, 1.0));

            // Benign names containing "e1/e2/e3" or longer numeric ids must NOT be rejected by word-bounded matching
            foreach (string goodName in new[] { "E0", "phase2", "zone2", "stage3", "baseline1", "DGM1_2022", "id20250" }) {
                var good = DesignSurface.FromFunction(e2, DesignSurfaceKind.CutOnly, e0, baseEpochName: goodName);
                var rep = DesignSurfaceEpochComparison.Compare(e0, good, e0, e2, 0, 0, 200, 200, 20.0);
                Assert.True(rep.NonCircular);
            }

            // Zero baseline RMS (E0 == E2) has undefined relative improvement -> NaN, not -1.0
            var zeroBaseRep = DesignSurfaceEpochComparison.Compare(e0, ok, e0, e0, 0, 0, 200, 200, 20.0);
            Assert.Equal(0.0, zeroBaseRep.BaselineDz.RmsM);
            Assert.True(double.IsNaN(zeroBaseRep.DesignRmsImprovementOverE0));
            Assert.True(double.IsNaN(zeroBaseRep.SimRmsImprovementOverE0));
        }

        [Fact]
        public void SharedNaNMask_AndNoValidData_FailClosed()
        {
            Func<double, double, double> e0 = (x, y) => 100.0;
            Func<double, double, double> dRaw = (x, y) => (x >= 200 && x < 800 && y >= 200 && y < 600) ? 70.0 : 100.0;
            // E2 is missing on x >= 500 -> every one of the 6 grids must share the exact same InvalidCells count
            Func<double, double, double> e2 = (x, y) => x >= 500 ? double.NaN : dRaw(x, y);
            var d = DesignSurface.FromFunction(dRaw, DesignSurfaceKind.CutOnly, e0, baseEpochName: "E0");

            var rep = DesignSurfaceEpochComparison.Compare(e0, d, dRaw, e2, 0, 0, 1000, 1000, cellM: 20.0);
            Assert.Equal(1.0, rep.DesignCutIoU, 12);
            int inv = rep.BaselineE0VsE2.InvalidCells;
            Assert.True(inv > 0);
            Assert.Equal(inv, rep.MissingE2Cells);
            Assert.Equal(inv, rep.DesignCutE0VsD.InvalidCells);
            Assert.Equal(inv, rep.DesignVsE2.InvalidCells);
            Assert.Equal(inv, rep.SimVsDesign.InvalidCells);
            Assert.Equal(inv, rep.SimCutE0VsS.InvalidCells);
            Assert.Equal(inv, rep.SimVsE2.InvalidCells);

            // Broken design returning NaN everywhere must give NO_VALID_DATA (NOT RULE_DESIGN_VIABLE!)
            var nanDesign = DesignSurface.FromFunction((x, y) => double.NaN, DesignSurfaceKind.CutOnly, e0, baseEpochName: "E0");
            var repNanD = DesignSurfaceEpochComparison.Compare(e0, nanDesign, e0, (x, y) => 70.0, 0, 0, 200, 200, cellM: 20.0);
            Assert.Equal("NO_VALID_DATA", repNanD.Verdict);
            Assert.True(double.IsNaN(repNanD.DesignCutIoU));
            Assert.True(double.IsNaN(repNanD.DesignCutIoURaw));
            Assert.True(double.IsNaN(repNanD.SimCutIoU));
            Assert.True(repNanD.MissingDesignCells > 0);

            // Broken simulator returning NaN everywhere must give NO_VALID_DATA (NOT RULE_DESIGN_VIABLE!)
            var repNanS = DesignSurfaceEpochComparison.Compare(e0, d, (x, y) => double.NaN, e2, 0, 0, 1000, 1000, cellM: 20.0);
            Assert.Equal("NO_VALID_DATA", repNanS.Verdict);
            Assert.True(repNanS.MissingSimCells > 0);
        }

        [Fact]
        public void DzSummary_QuantilesAreMonotonicAndSymmetric_AndChecksNoiseBand()
        {
            // n = 2: P05 <= P50 <= P95 (old code gave P95 = 0 < P50 = 100!)
            var g2 = CutFillGrid.Compute((x, y) => x < 10 ? 0.0 : 100.0, (x, y) => 0.0, 0, 0, 20, 10, 10.0);
            var s2 = DzSummary.FromGrid(g2, noiseBandM: 0.7);
            Assert.Equal(2, s2.Count);
            Assert.True(s2.P05M <= s2.P50M && s2.P50M <= s2.P95M, s2.ToString());
            Assert.Equal(5.0, s2.P05M, 12);
            Assert.Equal(50.0, s2.P50M, 12);
            Assert.Equal(95.0, s2.P95M, 12);
            Assert.Equal(50.0, s2.MeanM, 12);
            Assert.Equal(100.0, s2.MaxAbsM, 12);
            Assert.Equal(0.5, s2.WithinNoiseBandShare, 12);

            // Symmetric n = 10: P95 == -P05 and P50 == 0
            double[] vals = { -5, -4, -3, -2, -1, 1, 2, 3, 4, 5 };
            var g10 = CutFillGrid.Compute((x, y) => vals[(int)Math.Floor(x / 10.0)], (x, y) => 0.0, 0, 0, 100, 10, 10.0);
            var s10 = DzSummary.FromGrid(g10, noiseBandM: 1.5);
            Assert.Equal(0.0, s10.P50M, 12);
            Assert.Equal(-s10.P05M, s10.P95M, 12);
            Assert.Equal(0.2, s10.WithinNoiseBandShare, 12);

            Assert.Throws<ArgumentOutOfRangeException>(() => DzSummary.FromGrid(g2, double.NaN));
        }

        [RealDataFact]
        public void Real_Hambach_Phase2_ThreeWay_E0_D_S_vs_E2()
        {
            string dir = Environment.GetEnvironmentVariable("G3_EPOCH_DIR");
            Assert.False(string.IsNullOrEmpty(dir), "G3_EPOCH_DIR is not set (tools/epoch_rasters.py writes the rasters)");
            // Centre on the full unclipped Hambach pit (deepest floor ~-325 m near 328 E, 5642 N; 6x6 km at 324 E cuts the pit edge)
            int km = 10, cxKm = 327, cyKm = 5642, e0Km = cxKm - km / 2, n0Km = cyKm - km / 2;
            var e0 = DgmTileStore.DownloadHambach1mAsync(km, centreEastingKm: cxKm, centreNorthingKm: cyKm).GetAwaiter().GetResult();
            var tr = new LigniteEpochDig.TileRasters(dir, "bdom2025", e0Km, n0Km, km, km);
            Assert.True(tr.Loaded > 0, "no E2 tiles in " + dir);

            // Align both rasters on the exact same texel index (avoid 0.5 m shift on even cellM)
            Func<double, double, double> e0Fn = (x, y) => e0.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
            Func<double, double, double> e2Fn = (x, y) => tr[(int)Math.Floor(x), (int)Math.Floor(y)];

            // Rule-based design built strictly from E0 (never reads E2!)
            var dp = new DirectionalPitParameters {
                Base = new PitDesignParameters { BenchHeightM = 30.0, BatterDeg = 26.0, FloorZ = -280.0, BenchCount = 12 },
                MiningDirectionRad = 0.0,
                FinalWallBermM = 48.0
            };
            var d = DesignSurface.FromTerrainRules(e0, dp, cellM: 25.0, narrowDown: false, baseEpochName: "E0");
            _out.WriteLine($"Design valid={d.Valid} source={d.Provenance.Source} base={d.Provenance.BaseEpochName} floorZ={d.Provenance.FloorZ:F1} benches={d.Provenance.BenchCount} topZ={d.TopZ:F1} workBerm={d.WorkingBermM:F1} finalBerm={d.FinalWallBermM:F1} note={d.Provenance.Note}");
            Assert.True(d.Valid, string.Join("; ", d.Issues));

            // Report D vs E2 first (with S = E0 as pre-dig baseline, so S vs D = full planned cut)
            var rep = DesignSurfaceEpochComparison.Compare(e0Fn, d, e0Fn, e2Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, cellM: 25.0);
            _out.WriteLine(rep.Summary());

            // Diagnostic sensitivity only (does NOT change the pre-registered primary verdict above)
            foreach (var (label, rad) in new[] { ("E(0)", 0.0), ("N(+90)", Math.PI * 0.5), ("W(180)", Math.PI), ("S(-90)", -Math.PI * 0.5) }) {
                var dpi = new DirectionalPitParameters {
                    Base = new PitDesignParameters { BenchHeightM = 30.0, BatterDeg = 26.0, FloorZ = -280.0, BenchCount = 12 },
                    MiningDirectionRad = rad,
                    FinalWallBermM = 48.0
                };
                var di = DesignSurface.FromTerrainRules(e0, dpi, cellM: 25.0, narrowDown: false, baseEpochName: "E0");
                var ri = DesignSurfaceEpochComparison.Compare(e0Fn, di, e0Fn, e2Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, cellM: 25.0);
                _out.WriteLine($"  [sensitivity {label}] predCut={ri.DesignCutE0VsD.CutM3:F0} m3, IoU={ri.DesignCutIoU:F3}, D-vs-E2 RMS={ri.DesignVsE2Dz.RmsM:F2} m (gain {ri.DesignRmsImprovementOverE0 * 100.0:F1}%), verdict={ri.Verdict}");
            }
            Assert.True(rep.NonCircular);
            Assert.True(rep.BaselineDz.Count > 0);
            Assert.True(rep.DesignVsE2Dz.Count > 0);
            Assert.True(double.IsFinite(rep.DesignCutIoU));
        }
    }
}
