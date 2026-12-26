using System;
using System.Collections.Generic;
using System.Linq;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Pre-registered checks of docs/internal/design/MINE_PIT_LAKE.md section 5.
    /// <summary> Fact that is skipped (shown as skipped, not passed) unless the environment variable is 1; real-data checks run on a runner or with network access. </summary>
    public sealed class RealTerrainFactAttribute : FactAttribute
    {
        public RealTerrainFactAttribute() { if (Environment.GetEnvironmentVariable("G3_REAL_TERRAIN") != "1") Skip = "needs the NRW DGM1 download: set G3_REAL_TERRAIN=1"; }
    }

    public class PitLakeTests
    {
        /// <summary> paraboloid bowl: n cells, volume at the rim = depth * area / 2 </summary>
        static PitLakeBasin Bowl(double volumeAtRim, double floorZ, double rimZ, double finalZ, ShoreDesign shore = null, int n = 1500)
        {
            double depth = rimZ - floorZ, area = 2.0 * volumeAtRim / depth, cell = area / n;
            var e = Enumerable.Range(0, n).Select(i => floorZ + depth * (i + 0.5) / n);   // r^2 uniform in the disc: elevation uniform in [floor, rim]
            return new PitLakeBasin(e, cell, rimZ, finalZ, shore ?? new ShoreDesign());
        }

        static PitLakeOptions Quiet(PitLakeOptions o)
        {
            o.RainMmPerYear = 0; o.EvapMmPerYear = 0; o.GroundwaterExchangeEnabled = false; o.WellInflowM3PerYear = 0; o.SeasonalSwing = 0;
            return o;
        }

        [Fact]
        public void Canary_ConstantInflowIntoPrism_FillsInVolumeOverRate()
        {
            // flat-floored prism: all cells at the floor, no wedge (cut wall flatter than the design), only the transfer: time = V / Q exactly
            var shore = new ShoreDesign { CutWallRun = 100.0 };
            var basin = new PitLakeBasin(Enumerable.Repeat(0.0, 100), 1e6, 200.0, 100.0, shore);
            Assert.Equal(0.0, basin.WedgeVolumeM3, 6);
            double v = basin.FinalVolumeM3; Assert.Equal(1e10, v, 3);
            var o = Quiet(new PitLakeOptions { Years = 30, TransferMeanAvailability = 1.0, ScaleTransferToVolume = false });
            o.TransferCapacityM3PerS = v / 10.0 / (365.25 * 86400.0);                      // exactly ten years
            var rep = PitLakeSimulator.Run(basin, o);
            Assert.True(rep.Filled);
            Assert.Equal(10, rep.FillYears);
            Assert.True(Math.Abs(rep.MassBalanceResidualM3) < 1e-9 * v);
            // once the final level is held and nothing is lost, the transfer stops: no water, no spill
            Assert.All(rep.Years.Where(y => y.Year > 10), y => { Assert.Equal(0.0, y.TransferInM3, 3); Assert.Equal(0.0, y.SpillM3, 3); });
        }


        static PitLakeBasin Reference() => Bowl(6.0e9, -290, 110, 65);

        [Fact]
        public void Darcy_Exchange_HydrostaticIsZero_AndSignFollowsTheHeadDifference()
        {
            var g = new ShoreDesign().Polyline(110, -290, 65);
            var sec = new ShoreSection(g, 1e-5, 1e-4);
            double[] h = sec.SolveSteady(65, 65, out double q0, out bool c0);
            Assert.True(c0); Assert.True(Math.Abs(q0) < 1e-12, $"{q0}");                          // canary: no head difference, no flow
            Assert.Equal(65.0, sec.Head(h)(100, 0), 3);
            sec.SolveSteady(65, 100, out double qIn, out _); Assert.True(qIn > 1e-5, $"{qIn}");     // aquifer above the lake: the lake gains
            sec.SolveSteady(65, 20, out double qOut, out _); Assert.True(qOut < -1e-5, $"{qOut}"); // aquifer below the lake: the lake loses
            sec.SolveSteady(65, 100, out double qIn2, out _); Assert.Equal(qIn, qIn2, 12);          // deterministic
            var s2 = new ShoreSection(g, 2e-5, 1e-4); s2.SolveSteady(65, 100, out double qK, out _);
            Assert.InRange(qK / qIn, 1.95, 2.05);                                                   // linear in the permeability
            // seepage face: with the aquifer above the crest the water may not stand above the slope surface
            var hs = sec.Head(sec.SolveSteady(65, 200, out _, out _));
            foreach (double x in new[] { 40.0, 80.0 }) { double gz = 110 + (67 - 110) * x / 129.0; Assert.True(hs(x, gz - 1e-3) <= gz + 1e-3, $"x {x}: head {hs(x, gz - 1e-3)} above ground {gz}"); }
        }

        [Fact]
        public void Darcy_PoreField_AquiferAboveLake_LowersTheDeepSlopeFactor()
        {
            var g = new ShoreDesign().Polyline(110, -290, 65); var m = SlopeStability3D.LayerPropsForClass(PitSlopeSizing.DumpClass);
            var sec = new ShoreSection(g, 1e-5, 1e-4);
            double chord = 0.3 * g[g.Count - 2].x;
            double hydro = ShoreStability.MinFs(g, m, 20.5, 65, 65, out _, chord, sec.Head(sec.SolveSteady(65, 65, out _, out _)));
            double seep = ShoreStability.MinFs(g, m, 20.5, 65, 65, out _, chord, sec.Head(sec.SolveSteady(65, 110, out _, out _)));
            Assert.True(seep < 0.97 * hydro, $"{seep} vs {hydro}");
        }

        [Fact]
        public void FinalState_RegionalHeadAboveTheLake_LowersTheDeepFactor()
        {
            var basin = Reference();
            var hydro = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 2 });
            var seep = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 2, RegionalHeadZ = basin.FinalZ + 40.0 });
            Assert.True(seep.DeepFsFinal < 0.97 * hydro.DeepFsFinal, $"{seep.DeepFsFinal} vs {hydro.DeepFsFinal}");
        }

        [Fact]
        public void Drawdown_Transient_DoesNotFallBelowTheInstantBound()
        {
            var rep = PitLakeSimulator.Run(Reference(), new PitLakeOptions { Years = 3, DrawdownM = 20 });
            Assert.True(rep.FsDrawdown24h >= rep.FsDrawdown - 1e-6, $"{rep.FsDrawdown24h} vs {rep.FsDrawdown}");
            Assert.True(rep.DeepFsDrawdown < rep.DeepCurve.Last().fs);                              // a drawdown lowers the deep-seated factor
        }

        [Fact]
        public void Dump_HoldsTheTransferBack_WaterNeverStandsHigherThanTheDumpedShore()
        {
            var basin = Reference();
            var o = new PitLakeOptions { Years = 40, TransferMeanAvailability = 1.0, SeasonalSwing = 0, SpreaderUtilisation = 0.12 };   // plenty of water, slow dump
            var rep = PitLakeSimulator.Run(basin, o);
            Assert.True(rep.FillHeldMonths > 0 && rep.HeldTransferM3 > 0);
            Assert.True(rep.FillYears >= 25, $"{rep.FillYears}");                                    // the shore up to the final level takes about 30 years at this dump rate; without the hold the lake is full in about 10
            double cum = 0;
            foreach (var y in rep.Years) {
                cum += y.Year <= rep.Dump.Count ? rep.Dump[y.Year - 1].VolumeBankM3 : 0.0;
                Assert.True(y.LevelZ <= basin.LevelReachedByWedge(cum) + 0.5, $"year {y.Year}: level {y.LevelZ} dumped to {basin.LevelReachedByWedge(cum)}");
            }
            Assert.True(Math.Abs(rep.MassBalanceResidualM3) < 1e-8 * basin.FinalVolumeM3);
        }

        [Fact]
        public void Dump_LimitedByTheOverburdenSupply_TakesLongerAndSaysSo()
        {
            var basin = Reference();
            var free = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 3 });
            var lim = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 3, DumpSupplyM3PerYear = 2e7 });
            Assert.False(free.DumpSupplyLimited); Assert.True(lim.DumpSupplyLimited);
            Assert.True(lim.Dump.Count > free.Dump.Count);
            Assert.Equal(basin.WedgeVolumeM3, lim.Dump.Sum(d => d.VolumeBankM3), 3);
            Assert.All(lim.Dump, d => Assert.True(d.VolumeBankM3 <= 2e7 + 1e-6));
        }

        [Fact, Trait("Category", "Slow")] // Slow (about 5.5 s): two 200-year runs with the Darcy shore section, the only way to see the storage effect on the fill year
        public void Aquifer_StoresTheExchange_MoreStorageMeansMoreLossAndALaterFill()
        {
            var basin = Reference();
            int small = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 200, SpecificYield = 0.03 }).FillYears;
            int large = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 200, SpecificYield = 0.5 }).FillYears;
            Assert.True(large > small, $"{large} vs {small}");
        }


        [Fact]
        public void Drawdown_Benchmark_FullDrawdownOfAStaticLake_IsTheInfiniteSlopeWithWaterAtTheSurface()
        {
            // closed form (Skempton B = 1, Morgenstern 1963; infinite slope, water table at the ground, phi only): F = (1 - gw/gsat) tan(phi) / tan(beta) = 1.328 for 1:5, phi 27, gsat 20.5.
            // The finite circles of the model give a little less (a finite slope with a toe is not the infinite slope).
            var gs = new List<(double x, double z)> { (-400, 400), (0, 400), (2000, 0), (2400, 0) };
            var m = new GeotechLayerProps(18.5, 0.0, 27.0, 22000, 0.33);
            var sec = new ShoreSection(gs, 1e-5, 1e-4);
            double[] h0 = sec.SolveSteady(300, 300, out _, out _);
            double reference = (1 - ShoreStability.GammaW / 20.5) * Math.Tan(27.0 * Math.PI / 180) / 0.2;
            double full = ShoreStability.MinFs(gs, m, 20.5, -50, -50, out _, 0.0, sec.Head(sec.AfterLoadRemoval(h0, 300, -50, 1.0)));
            Assert.InRange(full / reference, 0.93, 1.02);
            // no response to the load removal (B = 0) keeps the full old head as excess pore pressure: no effective stress on the submerged face, factor near zero
            double none = ShoreStability.MinFs(gs, m, 20.5, -50, -50, out _, 0.0, sec.Head(sec.AfterLoadRemoval(h0, 300, -50, 0.0)));
            Assert.True(none < 0.15 * full, $"{none} vs {full}");
            // a response stronger than the load removal cannot pull the head below the ground (no suction): B = 10 stays within 2 % of B = 1 (without the clamp the head goes far below the ground)
            double strong = ShoreStability.MinFs(gs, m, 20.5, -50, -50, out _, 0.0, sec.Head(sec.AfterLoadRemoval(h0, 300, -50, 10.0)));
            Assert.InRange(strong / full, 0.98, 1.02);
            // no drop, no change
            var same = sec.AfterLoadRemoval(h0, 300, 300, 1.0);
            for (int i = 0; i < h0.Length; ++i) Assert.True(Math.Abs(same[i] - h0[i]) < 1e-9);
        }

        [Fact]
        public void Drawdown_InstantFactorWithResponse_IsAboveTheNoResponseBound_AndFallsWithTheDrop()
        {
            var basin = Reference();
            var a = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 2, DrawdownM = 5 });
            var b = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 2, DrawdownM = 40 });
            Assert.True(a.FsDrawdown > a.FsDrawdownNoResponse + 0.3, $"{a.FsDrawdown} vs {a.FsDrawdownNoResponse}");
            Assert.True(b.FsDrawdown < a.FsDrawdown);
            Assert.True(b.FsDrawdown24h >= b.FsDrawdown - 1e-6);
        }

        [Fact]
        public void Rain_OnTheCatchment_AddsWater_WhenNothingSpills()
        {
            var basin = Bowl(1e9, -150, 60, 20);
            var dry = Quiet(new PitLakeOptions { Years = 200, TransferMeanAvailability = 0.12 });
            var wet = Quiet(new PitLakeOptions { Years = 200, TransferMeanAvailability = 0.12 }); wet.RainMmPerYear = 800; wet.CatchmentM2 = 5e7;   // Quiet() zeroes the rain, so set it after
            var rd = PitLakeSimulator.Run(basin, dry); var rw = PitLakeSimulator.Run(basin, wet);
            Assert.Equal(0.0, rd.CumSpillM3, 3);
            Assert.True(rw.Years[19].VolumeM3 > rd.Years[19].VolumeM3 * 1.3, $"{rw.Years[19].VolumeM3} vs {rd.Years[19].VolumeM3}");   // the rain shows in the stored volume (the dump hold may fix the fill year)
            Assert.True(rw.Years[0].NetSurfaceM3 > 3.9e7);                                           // 0.8 m of rain on 5e7 m2 is 4e7 m3 per year
        }

        [Fact]
        public void YearlyRecords_AddUpToTheLakeVolume_Independently()
        {
            var basin = Reference();
            var rep = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 60, CatchmentM2 = 1e7, WellInflowM3PerYear = 1e7, ExtraInflowM3PerYear = 5e6 });
            double sum = rep.Years.Sum(y => y.TransferInM3 + y.WellInM3 + y.ExtraInM3 + y.GroundwaterNetM3 + y.NetSurfaceM3 - y.SpillM3);
            Assert.InRange(sum / rep.Years[^1].VolumeM3, 0.999999, 1.000001);                        // a sum of the printed yearly terms, not of the internal accumulator
        }

        [RealTerrainFact]
        public void RealHambachPit_LakeOfTheDemoLifecycle_KeepsTheInvariants_ManualMeasurement()
        {
            // real-data check (DGM1 of the pit, 6 km window; the demo's own loader): the numbers are a manual measurement, only the cheap invariants are asserted
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            var rep = MineLifecycleEvaluator.Evaluate(store, new PlanWater(), null, new MineLifecycleOptions { Periods = 4, LakeRecoveryYears = 120 });
            Assert.NotNull(rep.Lake);
            Console.WriteLine($"PITLAKE real pit: floor {rep.PitFloorZ:F1} rim {rep.PitRimZ:F1} final level {rep.Lake.FinalLevelZ:F1} final volume {rep.Lake.FinalVolumeM3:E2} wedge {rep.Lake.WedgeVolumeM3:E2} fill {rep.Lake.FillYears} yr (filled {rep.Lake.Filled}) dump {rep.Lake.Dump.Count} yr (supply limited {rep.Lake.DumpSupplyLimited}) Fs fill {rep.Lake.MinFsFilling:F2} final {rep.Lake.FsFinal:F2} drawdown {rep.Lake.FsDrawdown:F2} violations: {string.Join("; ", rep.Lake.Violations)}");
            Assert.True(Math.Abs(rep.Lake.MassBalanceResidualM3) < 1e-8 * Math.Max(1.0, rep.Lake.FinalVolumeM3));
            Assert.All(rep.Lake.Years, y => Assert.True(y.LevelZ <= rep.Lake.FinalLevelZ + 1e-6 && y.LevelZ <= rep.PitRimZ));
            Assert.All(rep.Lake.Dump, d => Assert.True(d.VolumeBankM3 <= d.CapacityBankM3 + 1e-6));
            Assert.Equal(rep.Lake.WedgeVolumeM3, rep.Lake.Dump.Sum(d => d.VolumeBankM3), 3);
            Assert.True(rep.Lake.FillYears >= 10, "a lake of a pit this size is not full within a decade");
        }

        [Fact]
        public void Wedge_OfASingleSlopeAgainstASteeperWall_IsTheTriangleTimesTheShore()
        {
            var s = new ShoreDesign { GeneralRun = 5, WaveZoneRun = 5, AboveWaterRun = 5, CutWallRun = 4 };
            Assert.Equal(0.5 * 200 * 200, s.WedgeAreaBelow(200, 0, 100, 200), 3);              // H^2 / 2 per metre of shore, (5 - 4) x H wide at the foot
            Assert.Equal(200 * 100 - 0.5 * 100 * 100, s.WedgeAreaBelow(200, 0, 100, 100), 3);   // the part below z = 100: widths 200 .. 100
            var basin = new PitLakeBasin(Enumerable.Repeat(0.0, 100), 1e6, 200.0, 100.0, s);   // prism: constant perimeter
            Assert.InRange(basin.WedgeVolumeM3 / (basin.ShoreLengthM * 0.5 * 200 * 200), 0.9999, 1.0001);
            Assert.Equal(0.0, new PitLakeBasin(Enumerable.Repeat(0.0, 100), 1e6, 200.0, 100.0, new ShoreDesign { GeneralRun = 5, WaveZoneRun = 5, AboveWaterRun = 5, CutWallRun = 5 }).WedgeVolumeM3, 6);
        }

        [Fact]
        public void WaterBalance_ClosesAndLevelNeverExceedsFinalLevelOrRim()
        {
            var basin = Bowl(4.3e9, -290, 110, 65);
            var o = new PitLakeOptions { Years = 80, CatchmentM2 = 5e6, WellInflowM3PerYear = 4e7, TransferMeanAvailability = 0.6 };   // generous inflow: spills
            var rep = PitLakeSimulator.Run(basin, o);
            Assert.True(rep.CumSpillM3 > 0);
            Assert.True(Math.Abs(rep.MassBalanceResidualM3) < 1e-8 * basin.FinalVolumeM3);
            double prev = double.NegativeInfinity;
            foreach (var y in rep.Years) {
                Assert.True(y.LevelZ <= basin.FinalZ + 1e-6 && y.LevelZ <= basin.RimZ);
                Assert.True(y.LevelZ >= prev - 1e-6); prev = y.LevelZ;
                Assert.True(y.VolumeM3 <= basin.FinalVolumeM3 + 1e-3);
            }
            Assert.Empty(rep.Violations.Where(s => s.Contains("above")));
        }

        [Fact]
        public void FillTime_PublishedReferenceLake_IsDecades_NotAYear()
        {
            // consistency with the published ~40 years (availability is calibrated to it, so this is not an independent prediction)
            var rep = PitLakeSimulator.Run(Bowl(4.3e9, -290, 110, 65), new PitLakeOptions());
            Assert.InRange(rep.FillYears, 30, 50);
            // a demo cut-out with 5 % of the volume gets the transfer scaled to it: same decades, not one year
            var small = PitLakeSimulator.Run(Bowl(2.0e8, -40, 60, 25), new PitLakeOptions { CatchmentM2 = 0 });
            Assert.InRange(small.FillYears, 25, 60);
            Assert.True(small.Years[0].VolumeM3 < 0.1 * small.FinalVolumeM3);
        }

        [Fact]
        public void FillTime_FallsWithMoreInflow_AndRisesWithSeepage()
        {
            var b = Bowl(1e9, -150, 60, 20);
            int t1 = PitLakeSimulator.Run(b, Quiet(new PitLakeOptions { TransferMeanAvailability = 0.2 })).FillYears;
            int t2 = PitLakeSimulator.Run(b, Quiet(new PitLakeOptions { TransferMeanAvailability = 0.4 })).FillYears;
            Assert.True(t2 < t1);
            var seep = Quiet(new PitLakeOptions { TransferMeanAvailability = 0.2, GroundwaterExchange = (lev, aq) => -2e7 });
            Assert.True(PitLakeSimulator.Run(b, seep).FillYears > t1);
        }

        [Fact]
        [Trait("Category", "Slow")]   // (runs PitLakeSimulator.Run twice on a 4.3e9 m3 basin with stability checks; ~5.6 s CI / ~12 s under load)
        public void DumpSchedule_SumsToWedge_AndNeverExceedsSpreaderCapacity()
        {
            var basin = Bowl(4.3e9, -290, 110, 65);
            var rep = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 5 });
            Assert.True(rep.WedgeVolumeM3 > 0);
            Assert.Equal(rep.WedgeVolumeM3, rep.Dump.Sum(d => d.VolumeBankM3), 3);
            Assert.All(rep.Dump, d => Assert.True(d.VolumeBankM3 <= d.CapacityBankM3 + 1e-6));
            Assert.True(rep.Dump.Count >= 2);
            // more spreaders: fewer years
            var fast = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 5, SpreaderCount = 6 });
            Assert.True(fast.Dump.Count < rep.Dump.Count);
        }

        [Fact]
        public void Stability_Canary_InfiniteSlope_DryAndSubmerged()
        {
            double run = 5.0, phi = 27.0, tb = 1.0 / run;
            var g = new List<(double x, double z)> { (-2000, 400), (0, 400), (2000, 0), (6000, 0) };
            g = new List<(double x, double z)> { (-3000, 400), (0, 400), (run * 400, 0), (run * 400 + 3000, 0) };
            var m = new GeotechLayerProps(18.5, 0.0, phi, 22000, 0.33);
            double dry = ShoreStability.MinFs(g, m, 20.5, -50, -50, out _);
            double refDry = Math.Tan(phi * Math.PI / 180) / tb;
            Assert.InRange(dry / refDry, 0.95, 1.30);
            // static lake above the crest, water table at the lake level: buoyancy lowers weight and normal force alike, so F = tan(phi)/tan(beta) as dry (no seepage force);
            // with seepage parallel to the slope it would be (1 - gw/gsat) times that, which is the case the rising water avoids when the groundwater is pumped below the lake
            double sub = ShoreStability.MinFs(g, m, 20.5, 500, 500, out _);
            Assert.InRange(sub / refDry, 0.95, 1.30);
            // rapid drawdown: the water table stays 40 m above the lowered lake, excess pore pressure on the base: F falls
            double dd = ShoreStability.MinFs(g, m, 20.5, 100, 140, out _);
            Assert.True(dd < 0.9 * ShoreStability.MinFs(g, m, 20.5, 140, 140, out _));
            Assert.True(dd > 0.0);
            // one fixed deep circle (no search noise): a water table 40 m above the lake puts 40 m of excess head on the whole base
            double lakeAt = ShoreStability.BishopCircle(g, m, 20.5, 500, 500, 1000, 2000, 1900);
            double excess = ShoreStability.BishopCircle(g, m, 20.5, 500, 540, 1000, 2000, 1900);
            Assert.True(excess < 0.8 * lakeAt, $"{excess} vs {lakeAt}");
            // cohesive soil under a static lake: buoyancy lowers the driving weight but not the cohesion, so the same circle is safer than dry
            var cohesive = new GeotechLayerProps(18.5, 100.0, phi, 22000, 0.33);
            double cDry = ShoreStability.BishopCircle(g, cohesive, 20.5, -50, -50, 1000, 2000, 1900);
            double cSub = ShoreStability.BishopCircle(g, cohesive, 20.5, 500, 500, 1000, 2000, 1900);
            Assert.True(cSub > 1.05 * cDry, $"{cSub} vs {cDry}");
        }

        [Fact]
        public void Stability_DesignedShoreHolds_SteepShoreIsFlagged()
        {
            var basin = Bowl(1e9, -150, 60, 20);
            var ok = PitLakeSimulator.Run(basin, new PitLakeOptions { Years = 5 });
            Assert.Empty(ok.Violations);
            Assert.True(ok.StabilityCurve.Count >= 10);
            Assert.True(ok.MinFsFilling >= 1.15 && ok.FsFinal >= 1.25 && ok.FsDrawdown >= 1.10);
            var steep = Bowl(1e9, -150, 60, 20, new ShoreDesign { GeneralRun = 1.2, WaveZoneRun = 1.2, AboveWaterRun = 1.2, CutWallRun = 0.5 });
            var bad = PitLakeSimulator.Run(steep, new PitLakeOptions { Years = 5 });
            Assert.NotEmpty(bad.Violations);
            Assert.True(bad.FsFinal < ok.FsFinal);
        }

        [Fact]
        public void ShoreDesign_UsesPublishedGeometry()
        {
            var s = new ShoreDesign();
            Assert.Equal(2.0, s.WaveHalfHeightM, 9);                    // 100 m / 25 / 2: +63 .. +67 m NHN around +65
            var p = s.Polyline(110, -290, 65);
            Assert.Equal(110, p.Max(q => q.z), 9);
            Assert.Equal(-290, p.Min(q => q.z), 9);
            double xFloor = p.First(q => q.z == -290).x;
            Assert.Equal((110 - 67) * 3.0 + 100.0 + (63 + 290) * 5.0, xFloor, 6);
        }

        [Fact]
        public void ClosedBasinLakeAndBackfill_NeverSpillIntoLowerExteriorPlain()
        {
            // 1000 m x 1000 m procedural terrain:
            // - outer plain at +20 m (lower than requested lake level +50 m)
            // - circular volcanic-like pit rim at r in [240..320] m rising to +80 m
            // - deep central pit bowl at r < 240 m down to -100 m
            var store = DgmTileStore.CreateFlatForTest(zMin: -200.0, zMax: 150.0, flatZ: 20.0, tiles: 1);
            ushort[] tile = store.Tiles[0];
            int ts = DgmTileStore.TileSize;
            for (int y = 0; y < ts; ++y) {
                double dy = y - 500.0;
                for (int x = 0; x < ts; ++x) {
                    double dx = x - 500.0;
                    double r = Math.Sqrt(dx * dx + dy * dy);
                    double z;
                    if (r < 240.0) {
                        double t = r / 240.0;
                        z = -100.0 + 180.0 * t * t; // -100 at centre up to +80 at r = 240
                    } else if (r <= 320.0) {
                        z = 80.0; // continuous +80 m rim wall
                    } else {
                        z = 20.0; // lower exterior plain that must never flood
                    }
                    ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / (store.ZMax - store.ZMin) * 32767.0), 0, 32767) << 1);
                    tile[y * ts + x] = q;
                }
            }

            // Lake at +50 m: must stay strictly inside the closed rim (r <= 240 + 1 grid step), never touching the +20 m exterior plain
            var lake = MineLifecycleEvaluator.BuildPitLakeSurface(store, lakeLevelZ: 50.0, gridN: 64);
            Assert.NotNull(lake.Indices);
            Assert.NotEmpty(lake.Indices);
            double cellStep = 1000.0 / 64.0;
            foreach (uint vi in lake.Indices) {
                var p = lake.Positions[vi];
                Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z));
                Assert.Equal(50.0f, p.Z, 3);
                double r = Math.Sqrt((p.X - 500.0) * (p.X - 500.0) + (p.Y - 500.0) * (p.Y - 500.0));
                Assert.True(r < 260.0 + cellStep * 1.5, $"Lake leaked past closed rim to r={r:F1} m");
            }

            // Even if requested level (+110 m) exceeds the +80 m spill saddle, the closed-basin check must cap at SpillZ - 0.15
            var over = MineLifecycleEvaluator.BuildPitLakeSurface(store, lakeLevelZ: 110.0, gridN: 64);
            Assert.NotEmpty(over.Indices);
            foreach (uint vi in over.Indices) {
                var p = over.Positions[vi];
                double r = Math.Sqrt((p.X - 500.0) * (p.X - 500.0) + (p.Y - 500.0) * (p.Y - 500.0));
                Assert.True(r < 320.0 + cellStep * 1.5, $"Overfilled lake leaked onto exterior plain at r={r:F1} m");
            }

            // Backfill surface (Verkippung) inside the closed basin: empty below floor, finite & contained inside rim when placed
            var emptyFill = MineLifecycleEvaluator.BuildPitLakeBackfillSurface(store, rimZ: 80.0, finalLakeZ: 50.0, wedgeLevelZ: -105.0, lakeLevelZ: -95.0, gridN: 64);
            Assert.True(emptyFill.Indices == null || emptyFill.Indices.Length == 0);

            var fill = MineLifecycleEvaluator.BuildPitLakeBackfillSurface(store, rimZ: 80.0, finalLakeZ: 50.0, wedgeLevelZ: 60.0, lakeLevelZ: 20.0, gridN: 64);
            Assert.NotNull(fill.Indices);
            Assert.NotEmpty(fill.Indices);
            foreach (uint vi in fill.Indices) {
                var p = fill.Positions[vi];
                Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z));
                double r = Math.Sqrt((p.X - 500.0) * (p.X - 500.0) + (p.Y - 500.0) * (p.Y - 500.0));
                Assert.True(r < 320.0 + cellStep * 1.5, $"Backfill leaked onto exterior plain at r={r:F1} m");
            }
        }
    }
}
