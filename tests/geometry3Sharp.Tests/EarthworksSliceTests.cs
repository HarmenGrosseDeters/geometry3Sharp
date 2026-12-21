using System;
using System.Numerics;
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
            // Flat terrain at Z = 100 m with a synthetic pit design centered at (1000, 1000)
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
                BuildOverlays = true,
                OverlayMode = EarthworksOverlayMode.PlannedVsActual
            };

            // First run without E2 to get the rule-based design target
            var planOnly = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts);
            Assert.False(planOnly.Certified);
            Assert.True(planOnly.NonCertified);
            Assert.True(planOnly.SyntheticGeology);
            Assert.Contains("NON-CERTIFIED", planOnly.Disclaimer);
            Assert.Contains("synthetic", planOnly.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.True(planOnly.DesignOk, string.Join("; ", planOnly.DesignIssues));
            Assert.True(planOnly.PlannedCutM3 > 0.0);
            Assert.Equal(0.0, planOnly.PlannedFillM3, 6);
            Assert.True(planOnly.PushbackCount >= 1);
            Assert.True(planOnly.PushbackAllClosureFeasible);
            Assert.False(planOnly.HasActualEpoch);
            AssertValidOverlay(planOnly.DesignSurfaceOverlay, expectNonEmpty: true);
            AssertValidOverlay(planOnly.PushbackPhasesOverlay, expectNonEmpty: true);
            Assert.Null(planOnly.RadarOverlay);

            // Second run with E2 == DesignTarget => CutVolumeIoU must be 1.0
            var match = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: planOnly.Design.TargetZ);
            Assert.True(match.HasActualEpoch);
            Assert.Equal(1.0, match.PlannedVsActualCutIoU, 9);
            Assert.Equal(match.PlannedCutM3, match.ActualCutM3, 1);
            AssertValidOverlay(match.RadarOverlay, expectNonEmpty: true);

            // Third run with E2 == E0 => CutVolumeIoU must be 0.0, stable stats zero
            var unchanged = EarthworksSliceRunner.Evaluate(E0, 0.0, 0.0, 2000.0, 2000.0, opts, epochE2: E0);
            Assert.Equal(0.0, unchanged.PlannedVsActualCutIoU, 9);
            Assert.Equal(0.0, unchanged.ActualCutM3, 6);
            Assert.Equal(0.0, unchanged.RadarStableP95AbsM, 9);

            // Exercise the other two radar colour modes
            var ovClass = EarthworksSliceRunner.BuildRadarOverlay(match.RadarResult, match.PlannedCutFill, new double[match.Nx * match.Ny], EarthworksOverlayMode.ChangeClass);
            var ovSigned = EarthworksSliceRunner.BuildRadarOverlay(match.RadarResult, match.PlannedCutFill, new double[match.Nx * match.Ny], EarthworksOverlayMode.SignedDelta);
            AssertValidOverlay(ovClass, expectNonEmpty: true);
            AssertValidOverlay(ovSigned, expectNonEmpty: true);
        }

        [Fact]
        public void Evaluate_IsInvariantUnder2DSimilarity()
        {
            const double w = 1600.0, h = 1600.0, cell = 100.0;
            // Smooth synthetic hill + depression (rotated/translated/scaled cleanly)
            double LocalE0(double lx, double ly)
            {
                double dx = (lx - 800.0) / 400.0, dy = (ly - 800.0) / 400.0;
                return 100.0 - 15.0 * Math.Exp(-(dx * dx + dy * dy));
            }
            double LocalE2(double lx, double ly) => LocalE0(lx, ly) - (lx > 500.0 && lx < 1100.0 && ly > 600.0 && ly < 1000.0 ? 8.0 : 0.0);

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

            // Exact translation invariance to UTM coordinates
            Assert.Equal(rBase.PlannedCutM3, rUtm.PlannedCutM3, 3);
            Assert.Equal(rBase.ActualCutM3, rUtm.ActualCutM3, 3);
            Assert.Equal(rBase.PushbackTotalCutM3, rUtm.PushbackTotalCutM3, 3);
            Assert.Equal(rBase.PlannedVsActualCutIoU, rUtm.PlannedVsActualCutIoU, 9);
            Assert.Equal(rBase.RadarStableP95AbsM, rUtm.RadarStableP95AbsM, 9);

            // Volumes scale as s^3, lengths scale as s (DesignSurface keeps physical Bagger288 machine clearances in metres)
            Assert.Equal(rBase.ActualCutM3 * 8.0, rScaled.ActualCutM3, 1);
            Assert.Equal(rBase.PushbackTotalCutM3 * 8.0, rScaled.PushbackTotalCutM3, 1);
            Assert.Equal(rBase.RadarStableP95AbsM * 2.0, rScaled.RadarStableP95AbsM, 9);
            Assert.True(rScaled.DesignOk);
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
        }
    }
}
