using System;
using System.Collections.Generic;
using System.Linq;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Pre-registered checks of docs/design/MINE_PIT_LAKE.md section 5.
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
            o.RainMmPerYear = 0; o.EvapMmPerYear = 0; o.TransmissivityM2PerDay = 0; o.WellInflowM3PerYear = 0; o.SeasonalSwing = 0;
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
            var seep = Quiet(new PitLakeOptions { TransferMeanAvailability = 0.2, GroundwaterExchange = (lev, t) => -2e7 });
            Assert.True(PitLakeSimulator.Run(b, seep).FillYears > t1);
        }

        [Fact]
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
    }
}
