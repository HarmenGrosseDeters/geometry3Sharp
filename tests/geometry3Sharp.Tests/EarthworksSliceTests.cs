using System;
using System.Numerics;
using System.Text.Json.Nodes;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class EarthworksSliceTests
    {
        static void AssertValidOverlay(SubsurfaceMesh m, bool expectNonEmpty)
        {
            Assert.NotNull(m);
            Assert.Equal(m.Positions.Length, m.Colors.Length);
            Assert.Equal(0, m.Indices.Length % 3);
            if (expectNonEmpty)
                Assert.True(m.Indices.Length > 0, "Expected non-empty overlay mesh");
            for (int i = 0; i < m.Positions.Length; ++i) {
                Vector3 p = m.Positions[i];
                Vector3 c = m.Colors[i];
                Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z));
                Assert.True(c.X >= 0f && c.X <= 1f && c.Y >= 0f && c.Y <= 1f && c.Z >= 0f && c.Z <= 1f);
            }
            foreach (uint idx in m.Indices)
                Assert.True(idx < (uint)m.Positions.Length);
        }

        [Fact]
        public void Evaluate_SyntheticTerrain_ProducesNonCertifiedSlice_ExactIoUAndValidOverlays()
        {
            double E0(double x, double y) => 100.0;
            var opts = new EarthworksSliceOptions {
                CellM = 100.0,
                BenchHeightM = 20.0,
                BenchCount = 2,
                BatterDeg = 26.0,
                FloorZ = 60.0,
                FloorRadiusFraction = 0.14,
                MiningDirectionDeg = 0.0,
                SyntheticSeamThicknessM = 30.0,
                NoiseBandM = 0.5,
                StableBorderMarginM = 100.0,
                OverlayLiftM = 1.5,
                BuildOverlays = true,
                OverlayMode = EarthworksOverlayMode.PlannedVsActual
            };

            var planOnly = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts);
            Assert.False(planOnly.Certified);
            Assert.True(planOnly.NonCertified);
            Assert.True(planOnly.SyntheticGeology);
            Assert.Contains("NON-CERTIFIED", planOnly.Disclaimer);
            Assert.True(planOnly.DesignOk, string.Join("; ", planOnly.DesignIssues));
            Assert.True(planOnly.PlannedCutM3 > 0.0);
            Assert.Equal(0.0, planOnly.PlannedFillM3, 6);
            Assert.True(planOnly.PushbackCount >= 1);
            Assert.True(planOnly.PushbackAllClosureFeasible);
            Assert.False(planOnly.HasActualEpoch);
            Assert.False(planOnly.UsedFixedThresholdFallback);
            AssertValidOverlay(planOnly.DesignSurfaceOverlay, expectNonEmpty: true);
            AssertValidOverlay(planOnly.PushbackPhasesOverlay, expectNonEmpty: true);
            Assert.Null(planOnly.RadarOverlay);

            // Verify design overlay Z sits at TargetZ + OverlayLiftM and uses cyan for cut cells
            var dp0 = planOnly.DesignSurfaceOverlay.Positions[0];
            float expectedTz = (float)(planOnly.Design.TargetZ(dp0.X + 50.0, dp0.Y + 50.0) + opts.OverlayLiftM);
            Assert.Equal(expectedTz, dp0.Z, 3);
            Assert.Equal(new Vector3(0.10f, 0.72f, 0.96f), planOnly.DesignSurfaceOverlay.Colors[0]);

            // E2 == DesignTarget => CutVolumeIoU == 1.0 and hit cells are green
            var match = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: planOnly.Design.TargetZ);
            Assert.True(match.HasActualEpoch);
            Assert.Equal(1.0, match.PlannedVsActualCutIoU, 9);
            Assert.Equal(match.PlannedCutM3, match.ActualCutM3, 1);
            AssertValidOverlay(match.RadarOverlay, expectNonEmpty: true);
            Assert.Contains(match.RadarOverlay.Colors, c => c == new Vector3(0.12f, 0.86f, 0.38f));

            // E2 == E0 => CutVolumeIoU == 0.0 and planned-only cells are blue
            var unchanged = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: E0);
            Assert.Equal(0.0, unchanged.PlannedVsActualCutIoU, 9);
            Assert.Equal(0.0, unchanged.ActualCutM3, 6);
            Assert.Equal(0.0, unchanged.RadarStableP95AbsM, 9);
            Assert.Contains(unchanged.RadarOverlay.Colors, c => c == new Vector3(0.16f, 0.52f, 0.96f));

            // Verify ChangeClass & SignedDelta modes with real E0Grid
            var ovClass = EarthworksSliceRunner.BuildRadarOverlay(match.RadarResult, match.PlannedCutFill, match.E0Grid, EarthworksOverlayMode.ChangeClass, match.OverlayLiftM);
            var ovSigned = EarthworksSliceRunner.BuildRadarOverlay(match.RadarResult, match.PlannedCutFill, match.E0Grid, EarthworksOverlayMode.SignedDelta, match.OverlayLiftM);
            AssertValidOverlay(ovClass, expectNonEmpty: true);
            AssertValidOverlay(ovSigned, expectNonEmpty: true);
            Assert.Contains(ovClass.Colors, c => c == new Vector3(0.92f, 0.22f, 0.18f));
            Assert.Equal((float)(100.0 + match.OverlayLiftM), ovClass.Positions[0].Z, 4);

            // Determinism check: identical repeat run yields bit-identical totals
            var repeat = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: planOnly.Design.TargetZ);
            Assert.Equal(match.PlannedCutM3, repeat.PlannedCutM3);
            Assert.Equal(match.ActualCutM3, repeat.ActualCutM3);
            Assert.Equal(match.PushbackTotalCutM3, repeat.PushbackTotalCutM3);
            Assert.Equal(match.PlannedVsActualCutIoU, repeat.PlannedVsActualCutIoU);
        }

        [Fact]
        public void Evaluate_IsNonCircular_VaryingE2NeverChangesDesignPushbackOrStableMask()
        {
            double E0(double x, double y) => 100.0;
            double E2A(double x, double y) => 100.0;
            double E2B(double x, double y) => 100.0 + (x < 300.0 ? 5.0 : -12.0);
            var opts = new EarthworksSliceOptions {
                CellM = 100.0,
                BenchHeightM = 15.0,
                BenchCount = 2,
                FloorZ = 70.0,
                StableBorderMarginM = 100.0,
                BuildOverlays = false
            };

            var rA = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: E2A);
            var rB = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: E2B);

            Assert.Equal(rA.PlannedCutM3, rB.PlannedCutM3);
            Assert.Equal(rA.PlannedFillM3, rB.PlannedFillM3);
            Assert.Equal(rA.PushbackTotalCutM3, rB.PushbackTotalCutM3);
            Assert.Equal(rA.PushbackCount, rB.PushbackCount);
            Assert.Equal(rA.RadarResult.StableGroundMask, rB.RadarResult.StableGroundMask);
        }

        [Fact]
        public void EvaluateSinceOlderSurvey_CountsGroundDugSinceTheSurveyAsCut_AndDrapesOnTheLoadedTerrain()
        {
            // Since the older survey a 600 x 400 m pit was dug 30 m deep and a 400 x 400 m heap of 10 m was dumped.
            double Older(double x, double y) => x > 1900.0 ? double.NaN : 100.0;   // last column outside the older raster
            double Loaded(double x, double y)
                => x > 700.0 && x < 1300.0 && y > 800.0 && y < 1200.0 ? 70.0
                 : x < 400.0 && y < 400.0 ? 110.0 : 100.0;
            var opts = new EarthworksSliceOptions {
                CellM = 100.0,
                BenchHeightM = 20.0,
                BenchCount = 2,
                FloorZ = 60.0,
                NoiseBandM = 0.5,
                StableBorderMarginM = 400.0,
                OverlayMode = EarthworksOverlayMode.ChangeClass
            };

            var r = EarthworksSliceRunner.EvaluateSinceOlderSurvey(Loaded, Older, 0.0, 0.0, 2000.0, 2000.0, opts);
            Assert.Equal(600.0 * 400.0 * 30.0, r.ActualCutM3, 3);
            Assert.Equal(400.0 * 400.0 * 10.0, r.ActualFillM3, 3);
            Assert.Equal(20.0 / 400.0, r.RadarMaskedFraction, 9);
            Assert.True(r.PlannedVsActualCutIoU > 0.0 && r.PlannedVsActualCutIoU < 1.0, $"IoU {r.PlannedVsActualCutIoU}");

            // The plan starts from the older surface: digging since then must not change it.
            var planOnly = EarthworksSliceRunner.Evaluate(Older, 0.0, 0.0, 2000.0, 2000.0, opts);
            Assert.Equal(planOnly.PlannedCutM3, r.PlannedCutM3);
            Assert.Equal(planOnly.PushbackTotalCutM3, r.PushbackTotalCutM3);

            // The drapes lie on the terrain that is on screen: every quad at the loaded height plus the lift.
            foreach (var overlay in new[] { r.RadarOverlay, r.PushbackPhasesOverlay }) {
                AssertValidOverlay(overlay, expectNonEmpty: true);
                bool inPit = false;
                for (int v = 0; v < overlay.Positions.Length; v += 4) {
                    double cx = 0.5 * (overlay.Positions[v].X + overlay.Positions[v + 2].X);
                    double cy = 0.5 * (overlay.Positions[v].Y + overlay.Positions[v + 2].Y);
                    double ground = Loaded(cx, cy);
                    inPit |= ground == 70.0;
                    Assert.Equal((float)(ground + opts.OverlayLiftM), overlay.Positions[v].Z, 3);
                }
                Assert.True(inPit, "no overlay quad inside the dug pit");
            }
            Assert.Equal(70.0, r.DrapeGrid[10 * r.Nx + 10]);
            Assert.Equal(100.0, r.E0Grid[10 * r.Nx + 10]);

            Assert.Throws<ArgumentNullException>(() => EarthworksSliceRunner.EvaluateSinceOlderSurvey(null, Older, 0, 0, 1000, 1000));
            Assert.Throws<ArgumentNullException>(() => EarthworksSliceRunner.EvaluateSinceOlderSurvey(Loaded, null, 0, 0, 1000, 1000));
        }

        [Fact]
        public void FixedChangeThreshold_CountsAPitThatCoversMostOfTheGroundTakenAsStable()
        {
            // The pit covers most of the block, far beyond the planned cut, so the derived threshold is its own depth.
            double Older(double x, double y) => 100.0;
            double Loaded(double x, double y) => x < 1500.0 ? 70.0 : 95.0;   // 30 m dug, elsewhere 5 m lower: below the threshold
            var opts = new EarthworksSliceOptions { CellM = 100.0, BenchHeightM = 20.0, BenchCount = 1, FloorZ = 80.0, StableBorderMarginM = 100.0, BuildOverlays = false };
            var derived = EarthworksSliceRunner.EvaluateSinceOlderSurvey(Loaded, Older, 0.0, 0.0, 2000.0, 2000.0, opts);
            Assert.Equal(30.0, derived.RadarThresholdM, 9);
            Assert.Equal(0.0, derived.ActualCutM3, 6);

            opts.FixedChangeThresholdM = 8.0;
            var r = EarthworksSliceRunner.EvaluateSinceOlderSurvey(Loaded, Older, 0.0, 0.0, 2000.0, 2000.0, opts);
            Assert.Equal(8.0, r.RadarThresholdM);
            Assert.Equal(1500.0 * 2000.0 * 30.0, r.ActualCutM3, 3);
            Assert.Equal(0.0, r.ActualFillM3);
            Assert.False(r.UsedFixedThresholdFallback);

            foreach (double bad in new[] { -1.0, double.NaN, double.PositiveInfinity })
                Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(Older, 0, 0, 1000, 1000, new EarthworksSliceOptions { FixedChangeThresholdM = bad }));
        }

        [Fact]
        public void EvaluateSinceCopernicus_TakesItAsTheOlderEpoch_IgnoresChangesBelowItsHeightError_AndCarriesTheCredit()
        {
            double Copernicus(double x, double y) => 100.0;
            // 30 m dug in 600 x 400 m; everywhere else 5 m lower (canopy, radar noise): no digging
            double Loaded(double x, double y) => x > 700.0 && x < 1300.0 && y > 800.0 && y < 1200.0 ? 70.0 : 95.0;
            double LoadedNoNoise(double x, double y) => Loaded(x, y) == 95.0 ? 100.0 : 70.0;
            EarthworksSliceOptions Opts(double noise) => new EarthworksSliceOptions { CellM = 100.0, BenchHeightM = 20.0, BenchCount = 2, FloorZ = 60.0, NoiseBandM = noise, StableBorderMarginM = 100.0, BuildOverlays = false };

            var r = EarthworksSliceRunner.EvaluateSinceCopernicus(Loaded, Copernicus, 0.0, 0.0, 2000.0, 2000.0, Opts(0.7));
            Assert.Equal(EpochDifference.DefaultThresholdM, r.RadarThresholdM);
            Assert.Equal(600.0 * 400.0 * 30.0, r.ActualCutM3, 3);
            Assert.Equal(0.0, r.ActualFillM3);
            Assert.Equal("Copernicus_GLO30", r.EpochE0Name);
            Assert.Equal("LoadedTerrain", r.EpochE2Name);
            Assert.Equal(CopernicusDem.Credit, r.DataCredit);
            Assert.Equal(70.0, r.DrapeGrid[10 * r.Nx + 10]);

            // the overlap of plan and digging does not see the 5 m either
            var clean = EarthworksSliceRunner.EvaluateSinceCopernicus(LoadedNoNoise, Copernicus, 0.0, 0.0, 2000.0, 2000.0, Opts(0.7));
            Assert.InRange(clean.PlannedVsActualCutIoU, 0.01, 0.99);
            Assert.Equal(clean.PlannedVsActualCutIoU, r.PlannedVsActualCutIoU);

            // a plan of 5 m cuts lies below the threshold: no overlap to report where nothing was dug, 0 where something was
            var small = Opts(0.7); small.BenchCount = 1; small.BenchHeightM = 5.0; small.FloorZ = 95.0;
            var undug = EarthworksSliceRunner.EvaluateSinceCopernicus(Copernicus, Copernicus, 0.0, 0.0, 2000.0, 2000.0, small);
            Assert.True(undug.PlannedCutM3 > 0.0);
            Assert.True(double.IsNaN(undug.PlannedVsActualCutIoU), $"IoU {undug.PlannedVsActualCutIoU}");
            Assert.Equal(0.0, EarthworksSliceRunner.EvaluateSinceCopernicus(Loaded, Copernicus, 0.0, 0.0, 2000.0, 2000.0, small).PlannedVsActualCutIoU);

            // a larger noise band wins; without the comparison there is no credit
            Assert.Equal(12.0, EarthworksSliceRunner.EvaluateSinceCopernicus(Loaded, Copernicus, 0.0, 0.0, 2000.0, 2000.0, Opts(12.0)).RadarThresholdM);
            Assert.Null(EarthworksSliceRunner.Evaluate(Loaded, 0.0, 0.0, 2000.0, 2000.0, Opts(0.7)).DataCredit);
        }

        [Fact]
        public void Evaluate_IsInvariantUnder2DSimilarity()
        {
            const double w = 1600.0, h = 1600.0, cell = 100.0;
            double LocalE0(double lx, double ly)
            {
                double dx = (lx - 800.0) / 400.0, dy = (ly - 800.0) / 400.0;
                return 100.0 - 15.0 * Math.Exp(-(dx * dx + dy * dy));
            }
            // Add non-zero deterministic stable-ground ripple so RadarStableP95AbsM scaling is non-vacuous
            double LocalE2(double lx, double ly)
            {
                double ripple = (Math.Sin(lx * 0.01) * 0.25);
                double cut = (lx > 500.0 && lx < 1100.0 && ly > 600.0 && ly < 1000.0 ? -8.0 : 0.0);
                return LocalE0(lx, ly) + ripple + cut;
            }

            EarthworksSliceReport Run(double x0, double y0, double scale)
            {
                double E0(double x, double y) => scale * LocalE0((x - x0) / scale, (y - y0) / scale);
                double E2(double x, double y) => scale * LocalE2((x - x0) / scale, (y - y0) / scale);
                var opts = new EarthworksSliceOptions {
                    CellM = cell * scale,
                    PushbackCellM = 200.0 * scale,
                    BenchHeightM = 15.0 * scale,
                    BenchCount = 2,
                    BatterDeg = 26.0,
                    FloorZ = 70.0 * scale,
                    MiningDirectionDeg = 0.0,
                    SyntheticSeamThicknessM = 30.0 * scale,
                    PeriodCutBudgetM3 = 1_500_000.0 * scale * scale * scale,
                    NoiseBandM = 0.5 * scale,
                    VegBuildingThresholdM = 2.0 * scale,
                    StableBorderMarginM = 100.0 * scale,
                    OnTargetTolM = 0.05 * scale,
                    OverlayLiftM = 1.5 * scale,
                    BuildOverlays = false
                };
                return EarthworksSliceRunner.Evaluate(E0, x0, y0, w * scale, h * scale, opts, E2);
            }

            var rBase = Run(0.0, 0.0, 1.0);
            var rUtm = Run(325000.0, 5642000.0, 1.0);
            var rScaled = Run(0.0, 0.0, 2.0);

            Assert.True(rBase.RadarStableP95AbsM > 0.05, "Expected non-zero stable P95Abs");
            Assert.Equal(rBase.PlannedCutM3, rUtm.PlannedCutM3, 3);
            Assert.Equal(rBase.ActualCutM3, rUtm.ActualCutM3, 3);
            Assert.Equal(rBase.PushbackTotalCutM3, rUtm.PushbackTotalCutM3, 3);
            Assert.Equal(rBase.PlannedVsActualCutIoU, rUtm.PlannedVsActualCutIoU, 9);
            Assert.Equal(rBase.RadarStableP95AbsM, rUtm.RadarStableP95AbsM, 9);

            Assert.Equal(rBase.ActualCutM3 * 8.0, rScaled.ActualCutM3, 1);
            Assert.Equal(rBase.PushbackTotalCutM3 * 8.0, rScaled.PushbackTotalCutM3, 1);
            Assert.Equal(rBase.RadarStableP95AbsM * 2.0, rScaled.RadarStableP95AbsM, 9);
            Assert.True(rScaled.DesignOk);
        }

        [Fact]
        public void Evaluate_HandlesZeroStableCells_Masks_ThinStrip_AndOverlayGuards()
        {
            double E0(double x, double y) => 100.0;
            // Zero stable cells (StableBorderMarginM larger than half window) -> fixed threshold fallback
            var narrowOpts = new EarthworksSliceOptions {
                CellM = 100.0,
                BenchHeightM = 15.0,
                BenchCount = 1,
                FloorZ = 85.0,
                StableBorderMarginM = 5000.0,
                NoiseBandM = 1.0,
                BuildOverlays = false
            };
            var narrow = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 1000.0, 1000.0, narrowOpts, epochE2: (x, y) => 95.0);
            Assert.True(narrow.UsedFixedThresholdFallback);
            Assert.Equal(1.0, narrow.RadarThresholdM, 9);

            // aboveGroundMask masks half the grid as vegetation/building
            var masked = EarthworksSliceRunner.Evaluate(
                E0, 0.0, 0.0, 1000.0, 1000.0, narrowOpts,
                epochE2: (x, y) => 95.0,
                aboveGroundMask: (x, y) => x < 500.0 ? 10.0 : 0.0);
            Assert.True(masked.RadarMaskedFraction > 0.4);

            // Thin strip window (high aspect ratio) must not throw in PushbackCellM sizing
            var strip = EarthworksSliceRunner.Evaluate(
                E0, 0.0, 0.0, 10000.0, 100.0,
                new EarthworksSliceOptions { CellM = 100.0, BenchHeightM = 15.0, BenchCount = 1, FloorZ = 85.0, MaxPushbackColumns = 16, BuildOverlays = false });
            Assert.True(strip.Nx == 100 && strip.Ny == 1);

            // All-NaN E0 must fail loudly
            Assert.Throws<InvalidOperationException>(() =>
                EarthworksSliceRunner.Evaluate((x, y) => double.NaN, 0, 0, 1000, 1000));

            // MaxGridCells boundary: exact equality passes, +1 fails
            var exact = EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000,
                new EarthworksSliceOptions { CellM = 100.0, MaxGridCells = 100, BenchHeightM = 15.0, BenchCount = 1, FloorZ = 85.0, BuildOverlays = false });
            Assert.Equal(100, exact.Nx * exact.Ny);
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000,
                    new EarthworksSliceOptions { CellM = 100.0, MaxGridCells = 99, BenchHeightM = 15.0, BenchCount = 1, FloorZ = 85.0, BuildOverlays = false }));

            // Mismatched grid origin throws in BuildRadarOverlay PlannedVsActual mode
            var full = EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000,
                new EarthworksSliceOptions { CellM = 100.0, BenchHeightM = 15.0, BenchCount = 1, FloorZ = 85.0, StableBorderMarginM = 100.0, BuildOverlays = false },
                epochE2: (x, y) => 95.0);
            var shiftedPlan = CutFillGrid.Compute(E0, E0, 100.0, 0.0, 1100.0, 1000.0, 100.0);
            Assert.Throws<ArgumentException>(() =>
                EarthworksSliceRunner.BuildRadarOverlay(full.RadarResult, shiftedPlan, full.E0Grid, EarthworksOverlayMode.PlannedVsActual));
        }

        [Fact]
        public void Evaluate_RejectsInvalidAndNonFiniteInputs()
        {
            double E0(double x, double y) => 100.0;
            Assert.Throws<ArgumentNullException>(() => EarthworksSliceRunner.Evaluate(null, 0, 0, 1000, 1000));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, double.NaN, 0, 1000, 1000));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, 0, double.PositiveInfinity, 1000, 1000));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, 0, 0, 0, 1000));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000, new EarthworksSliceOptions { CellM = double.NaN }));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000, new EarthworksSliceOptions { CellM = 1.0, MaxGridCells = 100 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000, new EarthworksSliceOptions { NoiseBandM = -1.0 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => EarthworksSliceRunner.Evaluate(E0, 0, 0, 1000, 1000, new EarthworksSliceOptions { FloorZ = double.PositiveInfinity }));

            // MCP schema range bounds are enforced instead of silently clamped
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["cellM"] = 5.0 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["cellM"] = 501.0 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["benchHeightM"] = 4.0 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["benchCount"] = 11 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["batterDeg"] = 75.0 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["vegThresholdM"] = 0.05 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["noiseBandM"] = -0.1 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("evaluate_earthworks_slice", new JsonObject { ["overlayMode"] = "Bogus" }, out _));
        }
    }
}
