using System;
using System.Collections.Generic;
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
            Assert.Equal(0, res.MaskedExplicitCells);
            Assert.Equal(100_000.0, res.CutVolumeM3, 6);
            Assert.Equal(50_000.0, res.FillVolumeM3, 6);
            Assert.Equal(-50_000.0, res.NetVolumeM3, 6);
            Assert.Equal(0.7, res.FixedBandM, 12);
            Assert.Equal(100_000.0, res.FixedBandCutVolumeM3, 6);
            Assert.Equal(50_000.0, res.FixedBandFillVolumeM3, 6);
            Assert.Equal(-50_000.0, res.FixedBandNetVolumeM3, 6);
            Assert.Equal(0.7, res.ThresholdM, 12);
            Assert.Equal(RadarMaskVerdict.Pass, res.MaskVerdict);
            Assert.True(res.StableGroundStats.P95Abs <= 0.1 + 1e-12);

            // Verify every synthetic spike cell is Masked (never Fill)
            for (int iy = 60; iy < 70; ++iy) {
                for (int ix = 20; ix < 30; ++ix) {
                    Assert.Equal(RadarChangeClass.Masked, res.Classes[ix + iy * res.Nx]);
                    Assert.True(double.IsNaN(res.DeltaZ[ix + iy * res.Nx]));
                    Assert.False(res.StableGroundMask[ix + iy * res.Nx]);
                }
            }
        }

        [Fact]
        public void RobustStats_ExactQuantiles_EdgeCases_AndCompareWithSurfaceMask()
        {
            double[] vals = { -10.0, -1.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 100.0 };
            var st1 = RadarRobustStats.Compute(vals, noiseBandM: 0.7);
            var st2 = RadarRobustStats.Compute(vals, noiseBandM: 0.7);

            // Exact analytic expectations (linear interpolation at pos = p * (n - 1), n = 10):
            //   P5     (pos=0.45): 0.55 * (-10) + 0.45 * (-1) = -5.95
            //   Median (pos=4.50): 0.50 * 0.1   + 0.50 * 0.2  = 0.15
            //   P95    (pos=8.55): 0.45 * 0.5   + 0.55 * 100  = 55.225
            //   P95Abs (pos=8.55): 0.45 * 10.0  + 0.55 * 100  = 59.5
            //   MAD    (|x-0.15| sorted mid = (0.15 + 0.25)/2 = 0.20): 0.20 * 1.4826 = 0.29652
            Assert.Equal(10, st1.Count);
            Assert.Equal(-10.0, st1.Min, 12);
            Assert.Equal(100.0, st1.Max, 12);
            Assert.Equal(-5.95, st1.P5, 12);
            Assert.Equal(0.15, st1.Median, 12);
            Assert.Equal(55.225, st1.P95, 12);
            Assert.Equal(59.5, st1.P95Abs, 12);
            Assert.Equal(0.29652, st1.MadSigma, 12);
            Assert.Equal(0.7, st1.ShareWithinNoiseBand, 12); // 7 of 10 within +-0.7

            // Determinism
            Assert.Equal(st1.Min, st2.Min);
            Assert.Equal(st1.Max, st2.Max);
            Assert.Equal(st1.P5, st2.P5);
            Assert.Equal(st1.Median, st2.Median);
            Assert.Equal(st1.P95, st2.P95);
            Assert.Equal(st1.MadSigma, st2.MadSigma);
            Assert.Equal(st1.P95Abs, st2.P95Abs);

            // Edge cases: n=0, n=1, null, non-finite elements, invalid noiseBandM, extreme ±1e308 overflow safety
            var empty = RadarRobustStats.Compute(Array.Empty<double>(), noiseBandM: 0.5);
            Assert.Equal(0, empty.Count);
            Assert.Equal("n=0", empty.Summary());
            Assert.True(double.IsNaN(empty.Min) && double.IsNaN(empty.Max) && double.IsNaN(empty.P5)
                && double.IsNaN(empty.Median) && double.IsNaN(empty.P95) && double.IsNaN(empty.MadSigma)
                && double.IsNaN(empty.P95Abs) && double.IsNaN(empty.ShareWithinNoiseBand));

            var single = RadarRobustStats.Compute(new[] { -0.5 }, noiseBandM: 0.7);
            Assert.Equal(1, single.Count);
            Assert.Equal(-0.5, single.Min);
            Assert.Equal(-0.5, single.Max);
            Assert.Equal(-0.5, single.P5);
            Assert.Equal(-0.5, single.Median);
            Assert.Equal(-0.5, single.P95);
            Assert.Equal(0.5, single.P95Abs);
            Assert.Equal(0.0, single.MadSigma);
            Assert.Equal(1.0, single.ShareWithinNoiseBand);

            Assert.Throws<ArgumentNullException>(() => RadarRobustStats.Compute(null));
            Assert.Throws<ArgumentException>(() => RadarRobustStats.Compute(new[] { 0.0, double.NaN }));
            Assert.Throws<ArgumentException>(() => RadarRobustStats.Compute(new[] { double.PositiveInfinity }));
            Assert.Throws<ArgumentException>(() => RadarRobustStats.Compute(new[] { double.NegativeInfinity }));
            Assert.Throws<ArgumentOutOfRangeException>(() => RadarRobustStats.Compute(vals, noiseBandM: -0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => RadarRobustStats.Compute(vals, noiseBandM: double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => RadarRobustStats.Compute(vals, noiseBandM: double.PositiveInfinity));

            // QuantileSorted convex interpolation avoids s[hi] - s[lo] overflow on {-1e308, +1e308}
            var extreme = RadarRobustStats.Compute(new[] { -1e308, 1e308 }, noiseBandM: 0.7);
            Assert.Equal(0.0, extreme.Median);
            Assert.True(double.IsFinite(extreme.P5) && double.IsFinite(extreme.P95) && double.IsFinite(extreme.MadSigma));
            Assert.InRange(extreme.P5 / -0.9e308, 1.0 - 1e-12, 1.0 + 1e-12);
            Assert.InRange(extreme.P95 / 0.9e308, 1.0 - 1e-12, 1.0 + 1e-12);
            Assert.InRange(extreme.MadSigma / 1.4826e308, 1.0 - 1e-12, 1.0 + 1e-12);
            Assert.Throws<OverflowException>(() => RadarRobustStats.Compute(new[] { -1.5e308, 1.5e308 }));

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
        public void AutoThreshold_FixedBand_Masks_AndAllVerdicts()
        {
            // 1. Auto-derived threshold (P95Abs = 1.2 > MinNoiseM = 0.7) vs FixedBand* side-by-side reporting
            Func<double, double, double> flat = (x, y) => 0.0;
            Func<double, double, double> noisy = (x, y) => {
                int ix = (int)Math.Floor(x / 10.0), iy = (int)Math.Floor(y / 10.0);
                if (ix == 0 || ix == 9 || iy == 0 || iy == 9) return 0.0; // border
                if (iy == 2 && ix == 2) return -1.0; // cut below auto-tau (1.2), above fixed (0.7)
                if (iy == 2 && ix == 3) return -5.0; // cut above both
                if (iy == 2 && ix == 4) return +1.0; // fill below auto-tau (1.2), above fixed (0.7)
                if (iy == 2 && ix == 5) return +4.0; // fill above both
                return ((ix + iy) % 2 == 0) ? -1.2 : 1.2; // 60 interior stable cells
            };
            var autoRes = SurfaceChangeRadar.Compare(
                flat, noisy, 0.0, 0.0, 100.0, 100.0, 10.0,
                new SurfaceChangeRadarOptions { MinNoiseM = 0.7, StableBorderMarginM = 10.0 },
                excludeFromStableMask: (x, y) => {
                    int ix = (int)Math.Floor(x / 10.0), iy = (int)Math.Floor(y / 10.0);
                    return iy == 2 && ix >= 2 && ix <= 5;
                });
            Assert.Equal(60, autoRes.StableGroundStats.Count);
            Assert.Equal(1.2, autoRes.StableGroundStats.P95Abs, 12);
            Assert.Equal(1.2, autoRes.ThresholdM, 12);
            Assert.Equal(0.7, autoRes.FixedBandM, 12);
            Assert.Equal(1, autoRes.CutCells);
            Assert.Equal(1, autoRes.FillCells);
            Assert.Equal(500.0, autoRes.CutVolumeM3, 6);
            Assert.Equal(400.0, autoRes.FillVolumeM3, 6);
            Assert.Equal(-100.0, autoRes.NetVolumeM3, 6);
            Assert.Equal(4200.0, autoRes.FixedBandCutVolumeM3, 6);  // (30*1.2 + 1.0 + 5.0) * 100
            Assert.Equal(4100.0, autoRes.FixedBandFillVolumeM3, 6); // (30*1.2 + 1.0 + 4.0) * 100
            Assert.Equal(-100.0, autoRes.FixedBandNetVolumeM3, 6);
            Assert.Equal(RadarMaskVerdict.Partial, autoRes.MaskVerdict); // okP95 + okMed (hits=2)

            // 2. explicitExcludeMask & MaskedExplicitCells in Summary()
            var expRes = SurfaceChangeRadar.Compare(
                flat, (x, y) => 10.0, 0.0, 0.0, 100.0, 100.0, 10.0,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, MinNoiseM = 0.7, StableBorderMarginM = 0.0 },
                explicitExcludeMask: (x, y) => x < 20.0 && y < 20.0);
            Assert.Equal(4, expRes.MaskedExplicitCells);
            Assert.Equal(0, expRes.MaskedNonFiniteCells);
            Assert.Equal(96, expRes.FillCells);
            Assert.Equal(400.0, expRes.MaskedAreaM2, 6);
            Assert.Contains("maskedExp=4", expRes.Summary());
            for (int iy = 0; iy < 2; ++iy)
                for (int ix = 0; ix < 2; ++ix) {
                    int idx = ix + iy * expRes.Nx;
                    Assert.Equal(RadarChangeClass.Masked, expRes.Classes[idx]);
                    Assert.True(double.IsNaN(expRes.DeltaZ[idx]));
                    Assert.False(expRes.StableGroundMask[idx]);
                }

            // 3. MaxStableSlopeDeg & StableBorderMarginM filtering
            Func<double, double, double> ramp = (x, y) => x < 50.0 ? 0.25 * x : 12.5 + 0.03 * (x - 50.0);
            var slopeRes = SurfaceChangeRadar.Compare(
                ramp, ramp, 0.0, 0.0, 100.0, 100.0, 10.0,
                new SurfaceChangeRadarOptions { MaxStableSlopeDeg = 5.0, StableBorderMarginM = 20.0, FixedThresholdM = 0.7 });
            for (int iy = 0; iy < 10; ++iy)
                for (int ix = 0; ix < 10; ++ix) {
                    bool isBorder = ix <= 1 || ix >= 8 || iy <= 1 || iy >= 8;
                    bool isSteep = ix <= 4; // central diff at ix=4 is 0.195 > tan(5°)=0.0875; ix=5 is 0.085 <= 0.0875
                    bool expectStable = !isBorder && !isSteep;
                    Assert.Equal(expectStable, slopeRes.StableGroundMask[ix + iy * 10]);
                }

            // 4. All MaskVerdict clauses + PartialMaxP95AbsM scale invariance (F1)
            // 4a. Partial via hits == 2 (P95Abs=4.0 >= 3.0, Median=0.0, Share=0.80)
            var vHits2 = SurfaceChangeRadar.Compare(
                flat, (x, y) => {
                    int ix = (int)Math.Floor(x / 10.0), iy = (int)Math.Floor(y / 10.0);
                    int k = (ix - 1) + (iy - 1) * 10; // 0..99 interior
                    if (ix >= 1 && ix <= 10 && iy >= 1 && iy <= 10) {
                        if (k < 10) return -4.0;
                        if (k < 20) return +4.0;
                    }
                    return 0.0;
                },
                0.0, 0.0, 120.0, 120.0, 10.0,
                new SurfaceChangeRadarOptions { MinNoiseM = 0.7, StableBorderMarginM = 10.0 });
            Assert.Equal(4.0, vHits2.StableGroundStats.P95Abs, 12);
            Assert.Equal(0.0, vHits2.StableGroundStats.Median, 12);
            Assert.Equal(0.8, vHits2.StableGroundStats.ShareWithinNoiseBand, 12);
            Assert.Equal(RadarMaskVerdict.Partial, vHits2.MaskVerdict);

            // 4b. Partial via hits == 1 && P95Abs < PartialMaxP95AbsM && okMed, invariant under 2^10 scaling
            foreach (double sc in new[] { 1.0, 1024.0 }) {
                var vHits1 = SurfaceChangeRadar.Compare(
                    flat, (x, y) => {
                        int ix = (int)Math.Floor(x / (10.0 * sc)), iy = (int)Math.Floor(y / (10.0 * sc));
                        return ((ix + iy) % 2 == 0 ? -2.0 : 2.0) * sc;
                    },
                    0.0, 0.0, 100.0 * sc, 100.0 * sc, 10.0 * sc,
                    new SurfaceChangeRadarOptions {
                        MinNoiseM = 0.7 * sc,
                        StableBorderMarginM = 10.0 * sc,
                        PassMaxP95AbsM = 1.5 * sc,
                        PartialMaxP95AbsM = 3.0 * sc,
                        PassMaxAbsMedianM = 0.25 * sc,
                        PassMinShareWithinNoise = 0.75
                    });
                Assert.Equal(2.0 * sc, vHits1.StableGroundStats.P95Abs);
                Assert.Equal(0.0, vHits1.StableGroundStats.Median);
                Assert.Equal(0.0, vHits1.StableGroundStats.ShareWithinNoiseBand);
                Assert.Equal(RadarMaskVerdict.Partial, vHits1.MaskVerdict);
            }

            // Custom tighter PartialMaxP95AbsM flips Partial -> Miss
            var vTightPartial = SurfaceChangeRadar.Compare(
                flat, (x, y) => {
                    int ix = (int)Math.Floor(x / 10.0), iy = (int)Math.Floor(y / 10.0);
                    return (ix + iy) % 2 == 0 ? -2.0 : 2.0;
                },
                0.0, 0.0, 100.0, 100.0, 10.0,
                new SurfaceChangeRadarOptions { MinNoiseM = 0.7, StableBorderMarginM = 10.0, PartialMaxP95AbsM = 1.8 });
            Assert.Equal(RadarMaskVerdict.Miss, vTightPartial.MaskVerdict);

            // 4c. Miss (hits == 0: biased +2.0 everywhere)
            var vMiss = SurfaceChangeRadar.Compare(
                flat, (x, y) => 2.0, 0.0, 0.0, 100.0, 100.0, 10.0,
                new SurfaceChangeRadarOptions { MinNoiseM = 0.7, StableBorderMarginM = 10.0 });
            Assert.Equal(RadarMaskVerdict.Miss, vMiss.MaskVerdict);

            // 4d. NotEvaluated (FixedThresholdM set with 0 stable cells)
            var vNotEval = SurfaceChangeRadar.Compare(
                flat, (x, y) => 2.0, 0.0, 0.0, 100.0, 100.0, 10.0,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, MinNoiseM = 0.7 },
                excludeFromStableMask: (x, y) => true);
            Assert.Equal(0, vNotEval.StableGroundStats.Count);
            Assert.Equal(RadarMaskVerdict.NotEvaluated, vNotEval.MaskVerdict);
        }

        [Fact]
        public void SimilarityAll2D_SlopedMaskedAutoThreshold_AndRotations()
        {
            // Sloped Epoch A (atan(sqrt(0.05^2 + 0.03^2)) = 3.34° < 5.0°), cut patch, fill patch, veg spike,
            // and non-tied stable noise (44 cells at ±0.6, 4 cells at ±1.0 -> P95Abs = 0.86 > MinNoiseM = 0.7,
            // strictly between 0.6 and 1.0 so no cell sits on the threshold boundary under UTM rounding).
            Func<double, double, double> baseA = (x, y) => 50.0 + 0.05 * x + 0.03 * y;
            Func<double, double, double> deltaB = (x, y) => {
                if (x >= 20.0 && x < 40.0 && y >= 20.0 && y < 40.0) return -8.0;  // 4 cut cells
                if (x >= 60.0 && x < 80.0 && y >= 20.0 && y < 40.0) return +6.0;  // 4 fill cells
                if (x >= 20.0 && x < 40.0 && y >= 60.0 && y < 80.0) return +15.0; // 4 veg-masked cells
                int ix = (int)Math.Floor(x / 10.0), iy = (int)Math.Floor(y / 10.0);
                if ((ix == 1 && iy == 1) || (ix == 8 && iy == 1) || (ix == 8 && iy == 8))
                    return ((ix + iy) % 2 == 0) ? -1.0 : 1.0; // 3/48 stable outliers -> P95Abs = 0.86 in (0.7, 1.0)
                return ((ix + iy) % 2 == 0) ? -0.6 : 0.6;
            };
            Func<double, double, double> baseB = (x, y) => baseA(x, y) + deltaB(x, y);
            Func<double, double, double> baseAg = (x, y) =>
                (x >= 20.0 && x < 40.0 && y >= 60.0 && y < 80.0) ? 15.0 : 0.0;
            Func<double, double, bool> baseExcl = (x, y) =>
                x >= 18.0 && x < 82.0 && y >= 18.0 && y < 42.0;

            SurfaceChangeRadarOptions ScaledOpts(double sc) => new SurfaceChangeRadarOptions {
                VegBuildingThresholdM = 1.0 * sc,
                MinNoiseM = 0.7 * sc,
                FixedThresholdM = null, // exercise auto-threshold
                MaxStableSlopeDeg = 5.0,
                StableBorderMarginM = 10.0 * sc,
                PassMaxP95AbsM = 1.5 * sc,
                PartialMaxP95AbsM = 3.0 * sc,
                PassMaxAbsMedianM = 0.25 * sc,
                PassMinShareWithinNoise = 0.75
            };

            var baseRes = SurfaceChangeRadar.Compare(baseA, baseB, 0.0, 0.0, 100.0, 100.0, 10.0,
                ScaledOpts(1.0), baseAg, baseExcl);
            Assert.True(baseRes.ThresholdM > 0.7 && baseRes.ThresholdM < 1.0, $"Expected auto-tau in (0.7, 1.0), got {baseRes.ThresholdM}");
            Assert.Equal(4, baseRes.MaskedVegBuildingCells);

            // Determinism
            var baseRes2 = SurfaceChangeRadar.Compare(baseA, baseB, 0.0, 0.0, 100.0, 100.0, 10.0,
                ScaledOpts(1.0), baseAg, baseExcl);
            Assert.Equal(baseRes.DeltaZ, baseRes2.DeltaZ);
            Assert.Equal(baseRes.Classes, baseRes2.Classes);
            Assert.Equal(baseRes.StableGroundMask, baseRes2.StableGroundMask);
            Assert.Equal(baseRes.CutVolumeM3, baseRes2.CutVolumeM3);

            // Axis-aligned members of Similarity.All2D()
            foreach (var s in Similarity.All2D()) {
                bool isAxisAligned = (s.Rotation * Vector3d.AxisX - Vector3d.AxisX).Length < 1e-15
                                  && (s.Rotation * Vector3d.AxisY - Vector3d.AxisY).Length < 1e-15;
                if (!isAxisAligned) continue;

                var o = s.Apply2d(new Vector2d(0.0, 0.0));
                double sc = s.Scale;
                var sr = SurfaceChangeRadar.Compare(
                    (x, y) => { var q = s.Inverse2d(new Vector2d(x, y)); return baseA(q.x, q.y) * sc + s.Translation.z; },
                    (x, y) => { var q = s.Inverse2d(new Vector2d(x, y)); return baseB(q.x, q.y) * sc + s.Translation.z; },
                    o.x, o.y, 100.0 * sc, 100.0 * sc, 10.0 * sc,
                    ScaledOpts(sc),
                    (x, y) => { var q = s.Inverse2d(new Vector2d(x, y)); return baseAg(q.x, q.y) * sc; },
                    (x, y) => { var q = s.Inverse2d(new Vector2d(x, y)); return baseExcl(q.x, q.y); });

                Assert.Equal(10, sr.Nx);
                Assert.Equal(10, sr.Ny);
                Assert.Equal(baseRes.Classes, sr.Classes);
                Assert.Equal(baseRes.StableGroundMask, sr.StableGroundMask);
                Assert.Equal(baseRes.MaskVerdict, sr.MaskVerdict);
                if (s.IsExact) {
                    // Pure 2^k scaling with zero translation is bit-exact in IEEE-754 double.
                    Assert.Equal(baseRes.ThresholdM * sc, sr.ThresholdM);
                    Assert.Equal(baseRes.CutVolumeM3 * sc * sc * sc, sr.CutVolumeM3);
                    Assert.Equal(baseRes.FillVolumeM3 * sc * sc * sc, sr.FillVolumeM3);
                    Assert.Equal(baseRes.NetVolumeM3 * sc * sc * sc, sr.NetVolumeM3);
                    Assert.Equal(baseRes.StableGroundStats.Median * sc, sr.StableGroundStats.Median);
                    Assert.Equal(baseRes.StableGroundStats.P95Abs * sc, sr.StableGroundStats.P95Abs);
                } else {
                    double relTol = 1e-8;
                    Assert.InRange(sr.ThresholdM / (baseRes.ThresholdM * sc), 1.0 - relTol, 1.0 + relTol);
                    Assert.InRange(sr.CutVolumeM3 / (baseRes.CutVolumeM3 * sc * sc * sc), 1.0 - relTol, 1.0 + relTol);
                    Assert.InRange(sr.FillVolumeM3 / (baseRes.FillVolumeM3 * sc * sc * sc), 1.0 - relTol, 1.0 + relTol);
                }
            }

            // Grid-preserving 90°/180°/270° rotations (at scales 1 and 2^10): exact cell permutation & volume invariance
            foreach (double sc in new[] { 1.0, 1024.0 }) {
                foreach (int k in new[] { 1, 2, 3 }) {
                    // Forward map: R_k(x, y) around (0, 0), translated so rotated [0, 100)^2 sits in [0, 100)^2
                    (double x, double y) InvRot(double wx, double wy) {
                        double lx = wx / sc, ly = wy / sc;
                        return k switch {
                            1 => (ly, 100.0 - lx),          // 90° CCW
                            2 => (100.0 - lx, 100.0 - ly),  // 180°
                            _ => (100.0 - ly, lx)           // 270° CCW
                        };
                    }
                    var rr = SurfaceChangeRadar.Compare(
                        (x, y) => { var (qx, qy) = InvRot(x, y); return baseA(qx, qy) * sc; },
                        (x, y) => { var (qx, qy) = InvRot(x, y); return baseB(qx, qy) * sc; },
                        0.0, 0.0, 100.0 * sc, 100.0 * sc, 10.0 * sc,
                        ScaledOpts(sc),
                        (x, y) => { var (qx, qy) = InvRot(x, y); return baseAg(qx, qy) * sc; },
                        (x, y) => { var (qx, qy) = InvRot(x, y); return baseExcl(qx, qy); });

                    Assert.Equal(baseRes.CutVolumeM3 * sc * sc * sc, rr.CutVolumeM3);
                    Assert.Equal(baseRes.FillVolumeM3 * sc * sc * sc, rr.FillVolumeM3);
                    Assert.Equal(baseRes.ThresholdM * sc, rr.ThresholdM);
                    Assert.Equal(baseRes.MaskVerdict, rr.MaskVerdict);
                    for (int iy = 0; iy < 10; ++iy)
                        for (int ix = 0; ix < 10; ++ix) {
                            var (rix, riy) = k switch {
                                1 => (9 - iy, ix),
                                2 => (9 - ix, 9 - iy),
                                _ => (iy, 9 - ix)
                            };
                            int src = ix + iy * 10, dst = rix + riy * 10;
                            Assert.Equal(baseRes.Classes[src], rr.Classes[dst]);
                            Assert.Equal(baseRes.StableGroundMask[src], rr.StableGroundMask[dst]);
                        }
                }
            }

            // Arbitrary-angle rotations (RotatedZ, RotatedZUtmMillimetre): an axis-aligned raster cannot preserve
            // cell-by-cell identity under non-90° rotation, so test a radially symmetric cut disk + fill annulus
            // directly in the rotated, UTM-shifted, scaled world frame with cellM * s.Scale.
            Func<double, double, double> radA = (x, y) => 20.0;
            Func<double, double, double> radB = (x, y) => {
                double r = Math.Sqrt(x * x + y * y);
                if (r < 25.0) return 12.0;  // -8 m cut disk
                if (r < 40.0 && r >= 30.0) return 25.0; // +5 m fill annulus
                return 20.0;
            };
            var radOpts = new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, MinNoiseM = 0.7, StableBorderMarginM = 2.0 };
            var radBase = SurfaceChangeRadar.Compare(radA, radB, -50.0, -50.0, 100.0, 100.0, 1.0, radOpts);
            foreach (var s in Similarity.All2D()) {
                bool isAxisAligned = (s.Rotation * Vector3d.AxisX - Vector3d.AxisX).Length < 1e-15
                                  && (s.Rotation * Vector3d.AxisY - Vector3d.AxisY).Length < 1e-15;
                if (isAxisAligned) continue;

                var c = s.Apply2d(new Vector2d(0.0, 0.0));
                double half = 50.0 * s.Scale;
                double sc = s.Scale;
                var rr = SurfaceChangeRadar.Compare(
                    (x, y) => { var q = s.Inverse2d(new Vector2d(x, y)); return radA(q.x, q.y) * sc + s.Translation.z; },
                    (x, y) => { var q = s.Inverse2d(new Vector2d(x, y)); return radB(q.x, q.y) * sc + s.Translation.z; },
                    c.x - half, c.y - half, 2.0 * half, 2.0 * half, 1.0 * sc,
                    new SurfaceChangeRadarOptions {
                        FixedThresholdM = 0.7 * sc,
                        MinNoiseM = 0.7 * sc,
                        StableBorderMarginM = 2.0 * sc,
                        PassMaxP95AbsM = 1.5 * sc,
                        PartialMaxP95AbsM = 3.0 * sc,
                        PassMaxAbsMedianM = 0.25 * sc
                    });
                double s3 = sc * sc * sc;
                Assert.InRange(rr.CutVolumeM3 / (radBase.CutVolumeM3 * s3), 0.99, 1.01);
                Assert.InRange(rr.FillVolumeM3 / (radBase.FillVolumeM3 * s3), 0.99, 1.01);
                Assert.Equal(radBase.MaskVerdict, rr.MaskVerdict);
            }
        }

        [Fact]
        public void GridSnap_OverflowGuards_AndValidation()
        {
            Func<double, double, double> z0 = (x, y) => 0.0;

            // Non-dyadic exact integer multiples must never drop a column or row
            var nd = SurfaceChangeRadar.Compare(z0, z0, 0.0, 0.0, 0.3, 0.6, 0.1,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, StableBorderMarginM = 0.0 });
            Assert.Equal(3, nd.Nx);
            Assert.Equal(6, nd.Ny);

            // All 999 decimal scales s = 0.01..9.99 keep exact 10x10 dimensions
            for (int k = 1; k <= 999; ++k) {
                double sc = k * 0.01;
                var r = SurfaceChangeRadar.Compare(z0, z0, 0.0, 0.0, 100.0 * sc, 100.0 * sc, 10.0 * sc,
                    new SurfaceChangeRadarOptions { FixedThresholdM = 0.7 * sc, StableBorderMarginM = 0.0 });
                Assert.True(r.Nx == 10 && r.Ny == 10, $"scale={sc}: got {r.Nx}x{r.Ny}");
            }

            // Genuine fractional extents still floor cleanly
            var frac = SurfaceChangeRadar.Compare(z0, z0, 0.0, 0.0, 9.9, 10.5, 1.0,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, StableBorderMarginM = 0.0 });
            Assert.Equal(9, frac.Nx);
            Assert.Equal(10, frac.Ny);

            // Overflow guards fail loudly instead of returning NaN/Infinity
            Assert.Throws<OverflowException>(() => SurfaceChangeRadar.Compare(
                z0, z0, 0.0, 0.0, 1e308, 1e308, 1e308,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, StableBorderMarginM = 0.0 }));
            Assert.Throws<OverflowException>(() => SurfaceChangeRadar.Compare(
                z0, z0, 0.0, 0.0, 3e154, 3e154, 1.4e154,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, StableBorderMarginM = 0.0 }));
            Assert.Throws<OverflowException>(() => SurfaceChangeRadar.Compare(
                z0, (x, y) => x < 2.0 ? -1e308 : 0.0, 0.0, 0.0, 3.0, 1.0, 1.0,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, StableBorderMarginM = 0.0 }));

            // Slope overflow (finite cellM=1e150, ax1-ax0 overflows to ±Infinity -> NaN slope) fails closed
            Func<double, double, double> altHuge = (x, y) => ((((int)Math.Floor(x / 1e150) + 1) / 2) % 2 == 0) ? -1e308 : 1e308;
            var hugeSlope = SurfaceChangeRadar.Compare(
                altHuge, altHuge,
                0.0, 0.0, 5e150, 5e150, 1e150,
                new SurfaceChangeRadarOptions { FixedThresholdM = 0.7, StableBorderMarginM = 0.0 });
            Assert.Equal(0, hugeSlope.StableGroundStats.Count);

            // Validation guards (including exact MaxCells + 1 boundary)
            Assert.Throws<ArgumentNullException>(() => SurfaceChangeRadar.Compare(null, z0, 0, 0, 100, 100, 10));
            Assert.Throws<ArgumentNullException>(() => SurfaceChangeRadar.Compare(z0, null, 0, 0, 100, 100, 10));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 25_000_001, 1, 1.0)); // exact MaxCells + 1
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 100, 100, 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 100, 100, 10.0,
                new SurfaceChangeRadarOptions { VegBuildingThresholdM = 0.0 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 100, 100, 10.0,
                new SurfaceChangeRadarOptions { PartialMaxP95AbsM = -1.0 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 100, 100, 10.0,
                new SurfaceChangeRadarOptions { PartialMaxP95AbsM = double.NaN }));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 100, 100, 10.0,
                new SurfaceChangeRadarOptions { PartialMaxP95AbsM = double.PositiveInfinity }));
            Assert.Throws<ArgumentOutOfRangeException>(() => SurfaceChangeRadar.Compare(z0, z0, 0, 0, 100, 100, 10.0,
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
            Assert.True(ndom23.Loaded >= km * km - 5, $"ndom2023 loaded {ndom23.Loaded}");

            Func<double, double, double> e0Fn = (x, y) => e0.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
            Func<double, double, double> bdom25Fn = (x, y) => bdom25[(int)Math.Floor(x), (int)Math.Floor(y)];
            Func<double, double, double> dom22Fn = (x, y) => dom22[(int)Math.Floor(x), (int)Math.Floor(y)];
            Func<double, double, double> ndom23Fn = (x, y) => ndom23[(int)Math.Floor(x), (int)Math.Floor(y)];

            // 2022-only primary pit mask + 100 m rim buffer (low pit region below median-derived rim).
            // Compute exact elevation threshold purely from E0 (no 2025 data touched).
            var e0Samples = new List<double>(10_000);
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
