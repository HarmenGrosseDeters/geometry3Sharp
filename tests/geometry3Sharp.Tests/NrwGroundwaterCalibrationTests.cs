using System;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Net.Http;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class NrwGroundwaterCalibrationTests
    {
        [Fact]
        public void ParseOpenHygrisC_FiltersByBoxPublicFlagAndKeepsLatestMeasurement()
        {
            string stations =
                "sl_nr;messstelle_id;name;e32;n32;gw_stockwerk;grundstueck;gemeinde_id;gemeinde_name;gwhorizont_id;gwhorizont;gwleiter_id;gwleiter;einrichtungsgrund;gwk_lage_auf_id;gwk_lage_id;gwk_monitoring_auf_id;gwk_monitoring_id;messprogramm;turnus_wasserstand;freigabe_wstd;freigabe_chemie;freigabe_lage;wasserstandsmessstelle;guetemessstelle;im_wrrl_messnetz_chemie;im_wrrl_messnetz_wasserstand;messstellenart;wasserart;labor;beobachtung_wasserstand;eigentuemer;betreiber;filterlaenge_cm;sumpfrohrlaenge_cm;ausbaudurchmesser_mm;historischer_ruhe_wsp;einbaulaenge_cm;oberkante_filter_cm;unterkante_filter_cm\n" +
                "1;0100001;\"Buir; South\";325000;5640000;1;;05358;Buir;19;Hauptterrasse;;;;;;;;;;ja;ja;ja;ja;nein;nein;nein;;;;;;Erftverband;;;;;;7200;6800\n" +
                "2;0100002;Private Masked;325XXX;5640XXX;1;;;;;;;;;;;;;;;ja;;ja;;;;;;;;;;;;;;;;;\n" +
                "3;0100003;Not Released;325100;5640100;1;;;;;;;;;;;;;;;nein;;ja;;;;;;;;;;;;;;;;;\n" +
                "4;0100004;Outside Box;350000;5640000;1;;;;;;;;;;;;;;;ja;;ja;;;;;;;;;;;;;;;;;\n" +
                "5;0100005;NaN Coord;NaN;5640000;1;;;;;;;;;;;;;;;ja;;ja;;;;;;;;;;;;;;;;;\n" +
                "6;0100006;Loc Hidden;325200;5640200;1;;;;;;;;;;;;;;;ja;;nein;;;;;;;;;;;;;;;;;\n";

            // Include valid measurements for every excluded station (0100003..0100006) so each filter gate is actively tested (kills M2 & F3)
            string levels =
                "sl_nr;messstelle_id;messstelle_sl_nr;datum_messung;abstich_m;hinweis;wasserstd_m;flurabstd_m;mph_m;gok_m;wwj\n" +
                "10;0100001;1;2021-05-01;12,50;-;68,40;12,00;80,90;80,40;2021\n" +
                "11;0100001;1;2024-09-15;14,10;-;66,80;13,60;80,90;80,40;2024\n" +
                "12;0100001;1;2024-10-01;;nicht gemessen;;;80,90;80,40;2024\n" +
                "13;0100003;3;2024-09-15;10,00;-;70,00;10,00;80,00;80,00;2024\n" +
                "14;0100004;4;2024-09-15;10,00;-;70,00;10,00;80,00;80,00;2024\n" +
                "15;0100005;5;2024-09-15;10,00;-;70,00;10,00;80,00;80,00;2024\n" +
                "16;0100006;6;2024-09-15;10,00;-;70,00;10,00;80,00;80,00;2024\n";

            using var sSt = new MemoryStream(Encoding.UTF8.GetBytes(stations));
            using var sLv = new MemoryStream(Encoding.UTF8.GetBytes(levels));
            var list = NrwGroundwaterCalibration.ParseOpenHygrisC(sSt, sLv, 314000, 5632000, 20000, 20000);

            var g = Assert.Single(list);
            Assert.Equal("0100001", g.StationId);
            Assert.Equal("Buir; South", g.Name);
            Assert.Equal(11000.0, g.LocalX, 6);
            Assert.Equal(8000.0, g.LocalY, 6);
            Assert.Equal("2024-09-15", g.LatestDate);
            Assert.Equal(66.80, g.ObservedHeadZ, 4);
            Assert.Equal(72.0, g.FilterTopZ, 4);
            Assert.Equal(68.0, g.FilterBotZ, 4);
            Assert.Equal(70.0, g.FilterMidZ, 4);
        }

        [Fact]
        public void ParseOpenHygrisC_ResolvesReorderedHeaderColumnsByName()
        {
            string stations =
                "freigabe_wstd;n32;e32;messstelle_id;name;oberkante_filter_cm;unterkante_filter_cm\n" +
                "ja;5640000;325000;99001;Reordered Gauge;6500;6100\n";
            string levels =
                "wasserstd_m;datum_messung;messstelle_id\n" +
                "64,25;2025-02-01;99001\n";
            using var sSt = new MemoryStream(Encoding.UTF8.GetBytes(stations));
            using var sLv = new MemoryStream(Encoding.UTF8.GetBytes(levels));
            var list = NrwGroundwaterCalibration.ParseOpenHygrisC(sSt, sLv, 314000, 5632000, 20000, 20000);
            var g = Assert.Single(list);
            Assert.Equal("99001", g.StationId);
            Assert.Equal("Reordered Gauge", g.Name);
            Assert.Equal(64.25, g.ObservedHeadZ, 4);
            Assert.Equal(63.0, g.FilterMidZ, 4);
        }

        [Fact]
        public void BuildOsmRimWellGallery_PlacesEvenlySpacedRimSinksWithMatchingPumps()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            var ring = new List<(double X, double Y)> { (200, 200), (800, 200), (800, 800), (200, 800) };
            var (wells, pumps) = NrwGroundwaterCalibration.BuildOsmRimWellGallery(store, new[] { ring }, wellCount: 16, totalRateM3PerH: 16000.0);

            Assert.Equal(16, wells.Count);
            Assert.Equal(16, pumps.Count);
            for (int i = 0; i < 16; ++i) {
                Assert.Equal(i, pumps[i].WellIndex);
                Assert.Equal(1000.0, wells[i].QM3PerH, 2);
                Assert.InRange(wells[i].X, 200.0, 800.0);
                Assert.InRange(wells[i].Y, 200.0, 800.0);
            }
        }

        [Fact]
        public void SolveStratifiedDarcy_MaintainsVerticalHeadSeparationAcrossClayAquitards()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, -220.0, 140.0, 0.8, out _);
            var gauges = new List<NrwGroundwaterGauge> {
                new NrwGroundwaterGauge { StationId = "S1", Stockwerk = "1", LocalX = 900, LocalY = 900, ObservedHeadZ = 72.0, FilterTopZ = 60.0, FilterBotZ = 50.0 },
                new NrwGroundwaterGauge { StationId = "S2", Stockwerk = "1", LocalX = 100, LocalY = 900, ObservedHeadZ = 74.0, FilterTopZ = 60.0, FilterBotZ = 50.0 },
                new NrwGroundwaterGauge { StationId = "S3", Stockwerk = "1", LocalX = 100, LocalY = 100, ObservedHeadZ = 70.0, FilterTopZ = 60.0, FilterBotZ = 50.0 },
                new NrwGroundwaterGauge { StationId = "D1", Stockwerk = "5", LocalX = 900, LocalY = 900, ObservedHeadZ = -150.0, FilterTopZ = -190.0, FilterBotZ = -210.0 },
                new NrwGroundwaterGauge { StationId = "D2", Stockwerk = "6", LocalX = 100, LocalY = 900, ObservedHeadZ = -155.0, FilterTopZ = -220.0, FilterBotZ = -240.0 },
            };

            var res = NrwGroundwaterCalibration.SolveStratifiedDarcy(store, new PlanWater(), gauges, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6, useFaultBarrier: true, nx: 10, ny: 10);
            Assert.True(res.Darcy.Ok);
            Assert.True(res.Darcy.Converged);
            Assert.Equal(0, res.Darcy.DegenerateTetCount);
            Assert.True(res.Darcy.Mesh.Tets.Count > 1000 && res.Darcy.Mesh.Tets.Count <= 10 * 10 * 8 * 5);

            // At the exact same X/Y (900, 900), shallow Stockwerk 1 must stay high while deep Stockwerk 5 is deeply drained!
            double hShallow = NrwGroundwaterCalibration.SampleDarcyHead3D(res.Darcy, 900.0, 900.0, 55.0, res);
            double hDeep = NrwGroundwaterCalibration.SampleDarcyHead3D(res.Darcy, 900.0, 900.0, -200.0, res);
            Assert.True(hShallow - hDeep > 120.0, $"Expected > 120 m vertical head separation across clay aquitards, got {hShallow:F1} vs {hDeep:F1}");

            var cal = NrwGroundwaterCalibration.EvaluateAgainstGauges(store, res.Darcy, gauges, res);
            Assert.NotNull(cal.Shallow);
            Assert.NotNull(cal.Deep);
            Assert.Equal(3, cal.Shallow.Count);
            Assert.Equal(2, cal.Deep.Count);
            Assert.True(cal.RmseM < 35.0, $"Expected calibrated multi-storey RMSE < 35 m, got {cal.RmseM:F1} m");
            Assert.NotNull(res.Darcy.CustomHeadSampler3D);
        }

        [Fact]
        public void SolveStratifiedDarcy_ShallowInfiltrationRimProtectsUpperTerrace()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, -220.0, 140.0, 0.8, out _);
            var gauges = new List<NrwGroundwaterGauge> {
                new NrwGroundwaterGauge { StationId = "S1", Stockwerk = "1", LocalX = 900, LocalY = 900, ObservedHeadZ = 72.0, FilterTopZ = 60.0, FilterBotZ = 50.0 },
                new NrwGroundwaterGauge { StationId = "S2", Stockwerk = "1", LocalX = 100, LocalY = 900, ObservedHeadZ = 74.0, FilterTopZ = 60.0, FilterBotZ = 50.0 },
                new NrwGroundwaterGauge { StationId = "S3", Stockwerk = "1", LocalX = 100, LocalY = 100, ObservedHeadZ = 70.0, FilterTopZ = 60.0, FilterBotZ = 50.0 },
                new NrwGroundwaterGauge { StationId = "D1", Stockwerk = "5", LocalX = 900, LocalY = 900, ObservedHeadZ = -150.0, FilterTopZ = -190.0, FilterBotZ = -210.0 },
                new NrwGroundwaterGauge { StationId = "D2", Stockwerk = "6", LocalX = 100, LocalY = 900, ObservedHeadZ = -155.0, FilterTopZ = -220.0, FilterBotZ = -240.0 },
            };

            var withRim = NrwGroundwaterCalibration.SolveStratifiedDarcy(store, new PlanWater(), gauges, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6, useFaultBarrier: true, nx: 10, ny: 10, useShallowInfiltrationRim: true);
            var withoutRim = NrwGroundwaterCalibration.SolveStratifiedDarcy(store, new PlanWater(), gauges, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6, useFaultBarrier: true, nx: 10, ny: 10, useShallowInfiltrationRim: false);

            Assert.True(withRim.Darcy.Ok && withoutRim.Darcy.Ok);
            double hWithRim = NrwGroundwaterCalibration.SampleDarcyHead3D(withRim.Darcy, 720.0, 500.0, 55.0, withRim);
            double hNoRim = NrwGroundwaterCalibration.SampleDarcyHead3D(withoutRim.Darcy, 720.0, 500.0, 55.0, withoutRim);
            Assert.True(hWithRim >= hNoRim + 1.0, $"Expected shallow infiltration rim to hold upper-terrace head higher near pit wall ({hWithRim:F1} vs {hNoRim:F1})");
        }

        [Fact]
        public void SolveStratifiedTransientDarcy_ProducesFiniteReboundAndCustom3DSampler()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, -220.0, 140.0, 0.8, out _);
            var water = new PlanWater();
            water.Wells.Add(new WaterWell { Name = "W1", X = 750, Y = 500, DepthM = 280, ScreenTopM = 160, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            water.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 1500, WellIndex = 0, Enabled = true });

            var (tr, strat) = NrwGroundwaterCalibration.SolveStratifiedTransientDarcy(
                store, water, null, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6,
                useFaultBarrier: true, totalDays: 730.0, timeSteps: 6, post2030Rebound: true, nx: 10, ny: 10);

            Assert.True(tr.Ok);
            Assert.True(tr.Converged);
            Assert.Equal(0, tr.DegenerateTetCount);
            Assert.Equal(6, tr.Steps.Count);
            Assert.True(tr.Steps[^1].TotalWellSinkM3PerDay < tr.Steps[0].TotalWellSinkM3PerDay,
                $"Expected post-2030 rebound to ramp well pumping down ({tr.Steps[0].TotalWellSinkM3PerDay:F0} -> {tr.Steps[^1].TotalWellSinkM3PerDay:F0})");
            Assert.NotNull(tr.CustomHeadSampler3D);
            Assert.NotNull(strat.Darcy.CustomHeadSampler3D);
            double hSh = tr.CustomHeadSampler3D(900.0, 900.0, 55.0);
            double hDp = tr.CustomHeadSampler3D(900.0, 900.0, -200.0);
            Assert.True(double.IsFinite(hSh) && double.IsFinite(hDp));
            Assert.True(hSh - hDp > 50.0, $"Expected vertical separation preserved in transient rebound ({hSh:F1} vs {hDp:F1})");
        }

        [Fact]
        public void ComputeLiftingEnergyGWh_MatchesAnalyticalHydraulicWorkFormula()
        {
            // E = (1e9 kg * 9.81 m/s^2 * 100 m) / (0.70 * 3.6e12 J/GWh) = 0.3892857... GWh
            double e100 = NrwGroundwaterCalibration.ComputeLiftingEnergyGWh(1.0, 100.0, 0.70);
            Assert.InRange(e100, 0.3892, 0.3894);

            // 340 Mm3/yr at 250 m lift @ eta=0.70 -> ~330.9 GWh/yr
            double eHambachRef = NrwGroundwaterCalibration.ComputeLiftingEnergyGWh(340.0, 250.0, 0.70);
            Assert.InRange(eHambachRef, 330.0, 332.0);
            Assert.Equal(0.0, NrwGroundwaterCalibration.ComputeLiftingEnergyGWh(0.0, 100.0, 0.70));
        }

        [Fact]
        public void EvaluateHydroEconomics_ComputesThreePhasesAndFiniteLakeVolume()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 100.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -200.0, 140.0, 0.8, out _);
            var water = new PlanWater { PumpEfficiency = 0.70 };
            water.Wells.Add(new WaterWell { Name = "W1", X = 780, Y = 500, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 5000, StartDay = -365 });
            water.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 6000, WellIndex = 0, Enabled = true });

            var steady = NrwGroundwaterCalibration.SolveStratifiedDarcy(store, water, null, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6, nx: 10, ny: 10);
            var rep = NrwGroundwaterCalibration.EvaluateHydroEconomics(store, water, null, steady, electricityEurPerKWh: 0.14, rhineFeeEurPerM3: 0.08);

            Assert.Equal(3, rep.Phases.Count);
            Assert.True(rep.Phases[0].EnergyGWhPerYr > 0.0);
            Assert.True(rep.Phases[0].PowerCostLowMEurPerYr < rep.Phases[0].PowerCostBaseMEurPerYr);
            Assert.True(rep.Phases[0].PowerCostBaseMEurPerYr < rep.Phases[0].PowerCostHighMEurPerYr);
            Assert.True(rep.PitLakeVolumeBillionM3 > 0.0);
            Assert.True(rep.RhineWaterFeeTotalMEur > 0.0);
            Assert.True(rep.DynamicDispatch10PctSavingsMEurPerYr > 0.0);
        }

        [Fact]
        public void SolveCoupledLakeFillingRebound_RaisesLakeSuppressesDrySeepageAndTracksSlopeFs()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 100.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -200.0, 140.0, 0.8, out _);
            var water = new PlanWater { PumpEfficiency = 0.70 };
            water.Wells.Add(new WaterWell { Name = "W1", X = 780, Y = 500, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 3000, StartDay = -365 });
            water.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 4000, WellIndex = 0, Enabled = true });

            var rep = NrwGroundwaterCalibration.SolveCoupledLakeFillingRebound(
                store, water, null, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6,
                targetLakeZ: 65.0, rhineInflowMm3PerYr: 40.0, totalYears: 20.0, timeSteps: 5, nx: 10, ny: 10);

            Assert.True(rep.Converged);
            Assert.Equal(0, rep.DegenerateTetCount);
            Assert.Equal(6, rep.Steps.Count); // year 0 + 5 steps
            Assert.True(rep.Steps[^1].LakeLevelZ > rep.Steps[0].LakeLevelZ + 20.0,
                $"Expected rising lake level ({rep.Steps[0].LakeLevelZ:F1} -> {rep.Steps[^1].LakeLevelZ:F1})");
            Assert.True(rep.Steps[^1].SubmergedPitNodes > rep.Steps[0].SubmergedPitNodes);
            Assert.True(rep.Steps[^1].DrySeepageMm3PerYr <= rep.Steps[0].DrySeepageMm3PerYr + 1e-6);
            Assert.All(rep.Steps, s => Assert.True(double.IsFinite(s.SlopeBishopFs) && s.SlopeBishopFs > 0.0));
            Assert.All(rep.Steps, s => Assert.True(double.IsFinite(s.ReslopedBishopFs) && s.ReslopedBishopFs > 0.0));
            Assert.All(rep.Steps, s => Assert.True(s.WaterTableSurface != null && s.WaterTableSurface.Indices.Length > 0));
            Assert.NotNull(rep.FinalStratified?.Darcy?.CustomHeadSampler3D);
        }

        [Fact]
        public void EvaluateOptimalDispatchComparison_VerifiesNonlinearSavingsAndSlopeSafety()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 100.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, -200.0, 140.0, 0.8, out _);
            var water = new PlanWater { PumpEfficiency = 0.70 };
            water.Wells.Add(new WaterWell { Name = "NearRim", X = 730, Y = 500, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            water.Wells.Add(new WaterWell { Name = "MidRim", X = 260, Y = 500, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            water.Wells.Add(new WaterWell { Name = "FarCorn", X = 120, Y = 120, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            for (int i = 0; i < 3; ++i)
                water.Pumps.Add(new WaterPump { Name = $"P{i + 1}", CapacityM3PerH = 1500, WellIndex = i, Enabled = true });

            var rep = NrwGroundwaterCalibration.EvaluateOptimalDispatchComparison(store, water, null, curtailFraction: 0.33, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6, nx: 10, ny: 10);

            Assert.Single(rep.CurtailedWellNames);
            Assert.Equal("FarCorn", rep.CurtailedWellNames[0]);
            Assert.True(rep.GrossWellPowerSavingsMEurPerYr > 0.0);
            Assert.True(rep.NetPowerSavingsMEurPerYr > 0.0, $"Expected positive net power savings after sump pumping ({rep.NetPowerSavingsMEurPerYr:F3})");
            Assert.True(double.IsFinite(rep.BeforeSlopeBishopFs) && double.IsFinite(rep.AfterSlopeBishopFs));
            Assert.NotNull(rep.AfterStratified?.Darcy);
        }

        [Fact]
        public void RankWellDispatchValue_RanksActiveWellsBySeepageInterceptedPerKWh()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 100.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, -200.0, 140.0, 0.8, out _);
            var water = new PlanWater { PumpEfficiency = 0.70 };
            // Near-rim well vs far-corner well: near-rim well must intercept more pit seepage per kWh!
            water.Wells.Add(new WaterWell { Name = "NearRim", X = 730, Y = 500, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            water.Wells.Add(new WaterWell { Name = "FarCorn", X = 120, Y = 120, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            water.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 1500, WellIndex = 0, Enabled = true });
            water.Pumps.Add(new WaterPump { Name = "P2", CapacityM3PerH = 1500, WellIndex = 1, Enabled = true });

            var rep = NrwGroundwaterCalibration.RankWellDispatchValue(store, water, null, kSand: 5e-5, kClay: 1e-8, kCoal: 5e-6, nx: 10, ny: 10);

            Assert.Equal(2, rep.Wells.Count);
            Assert.Equal(1, rep.Wells[0].Rank);
            Assert.Equal(2, rep.Wells[1].Rank);
            Assert.Equal("NearRim", rep.Wells[0].Name);
            Assert.True(rep.Wells[0].SeepageM3PerKWh > rep.Wells[1].SeepageM3PerKWh,
                $"Expected NearRim ({rep.Wells[0].SeepageM3PerKWh:F3}) > FarCorn ({rep.Wells[1].SeepageM3PerKWh:F3}) m3/kWh");
            Assert.True(rep.TotalWellEnergyGWhPerYr > 0.0);
            Assert.True(rep.Bottom20PctCurtailSavingsMEurPerYr > 0.0);
        }

        [Fact]
        public void SimulateLakeSulfateTransport_DilutesHighSpoilSulfateWithRhineWater()
        {
            var fill = new CoupledLakeFillingReport { TargetLakeZ = 65.0, RhineInflowMm3PerYr = 100.0 };
            fill.Steps.Add(new LakeFillingStep { Year = 0, LakeVolumeBillionM3 = 0.0, RhineInflowMm3PerYr = 0, DrySeepageMm3PerYr = 150 });
            fill.Steps.Add(new LakeFillingStep { Year = 5, LakeVolumeBillionM3 = 0.8, RhineInflowMm3PerYr = 100, DrySeepageMm3PerYr = 120, SubmergedExchangeMm3PerYr = -40 });
            fill.Steps.Add(new LakeFillingStep { Year = 20, LakeVolumeBillionM3 = 2.5, RhineInflowMm3PerYr = 100, DrySeepageMm3PerYr = 10, SubmergedExchangeMm3PerYr = -20 });
            fill.Steps.Add(new LakeFillingStep { Year = 40, LakeVolumeBillionM3 = 4.2, RhineInflowMm3PerYr = 100, DrySeepageMm3PerYr = 0, SubmergedExchangeMm3PerYr = -20 });

            var rep = NrwGroundwaterCalibration.SimulateLakeSulfateTransport(fill);

            Assert.Equal(4, rep.Steps.Count);
            Assert.True(rep.PeakSulfateMgPerL > rep.FinalSulfateMgPerL,
                $"Expected Rhine dilution to reduce SO4 from peak ({rep.PeakSulfateMgPerL:F0}) to year 40 ({rep.FinalSulfateMgPerL:F0})");
            Assert.True(rep.FinalSulfateMgPerL > 60.0 && rep.FinalSulfateMgPerL < 1400.0);
            Assert.True(rep.FinalIronMgPerL < 55.0);
            Assert.True(rep.CumulativeSulfateLoadKt > 0.0);
            Assert.True(rep.IndicativeTreatmentCostMEur > 0.0);

            // Discrete mass conservation check with aquifer outflow (kills M5: flipping outflow sign would push finalMass > totalLoad!)
            double finalMassKt = rep.FinalSulfateMgPerL * fill.Steps[^1].LakeVolumeBillionM3; // (mg/L) * (Bn m3) = kt
            Assert.True(finalMassKt < rep.CumulativeSulfateLoadKt - 10.0,
                $"Deep aquifer outflow must export sulfate mass: final={finalMassKt:F1} kt vs load={rep.CumulativeSulfateLoadKt:F1} kt");
            var noOutflowFill = new CoupledLakeFillingReport { TargetLakeZ = 65.0, RhineInflowMm3PerYr = 100.0 };
            noOutflowFill.Steps.Add(new LakeFillingStep { Year = 0, LakeVolumeBillionM3 = 1.0, RhineInflowMm3PerYr = 0, DrySeepageMm3PerYr = 0, SubmergedExchangeMm3PerYr = 0 });
            noOutflowFill.Steps.Add(new LakeFillingStep { Year = 10, LakeVolumeBillionM3 = 2.0, RhineInflowMm3PerYr = 100, DrySeepageMm3PerYr = 0, SubmergedExchangeMm3PerYr = 0 });
            var closedRep = NrwGroundwaterCalibration.SimulateLakeSulfateTransport(noOutflowFill, rhineSulfateMgPerL: 100.0);
            double closedMassKt = closedRep.FinalSulfateMgPerL * 2.0;
            Assert.Equal(closedRep.CumulativeSulfateLoadKt, closedMassKt, 6);
            // With 50 Mm3/yr outflow at step 2 (year 10..20) starting from 50 mg/L in 2 Bn m3, outflow exports 50 * 50 * 10 / 1000 = 25 kt
            var outFill = new CoupledLakeFillingReport { TargetLakeZ = 65.0, RhineInflowMm3PerYr = 100.0 };
            outFill.Steps.Add(new LakeFillingStep { Year = 0, LakeVolumeBillionM3 = 1.0, RhineInflowMm3PerYr = 0, DrySeepageMm3PerYr = 0, SubmergedExchangeMm3PerYr = 0 });
            outFill.Steps.Add(new LakeFillingStep { Year = 10, LakeVolumeBillionM3 = 2.0, RhineInflowMm3PerYr = 100, DrySeepageMm3PerYr = 0, SubmergedExchangeMm3PerYr = 0 });
            outFill.Steps.Add(new LakeFillingStep { Year = 20, LakeVolumeBillionM3 = 2.0, RhineInflowMm3PerYr = 0, DrySeepageMm3PerYr = 0, SubmergedExchangeMm3PerYr = -50 });
            var outRep = NrwGroundwaterCalibration.SimulateLakeSulfateTransport(outFill, rhineSulfateMgPerL: 100.0);
            double expectedAfterOutKt = 100.0 - 25.0; // 100 kt loaded yr 0..10 (c=50 mg/L in 2 Bn m3), then 25 kt exported yr 10..20
            Assert.Equal(expectedAfterOutKt, outRep.FinalSulfateMgPerL * 2.0, 4);
        }

        [Fact]
        public void OptimizeEpexHourlyDispatch_ConservesVolumeInPureShiftAndSavesPower()
        {
            var ranking = new WellDispatchReport();
            ranking.Wells.Add(new WellDispatchRankRow { Rank = 1, Name = "E1", EnergyGWhPerYr = 100.0, DispatchTier = "Essential (24/7)" });
            ranking.Wells.Add(new WellDispatchRankRow { Rank = 2, Name = "F1", EnergyGWhPerYr = 60.0, DispatchTier = "Flexible (EPEX shift)" });
            ranking.Wells.Add(new WellDispatchRankRow { Rank = 3, Name = "C1", EnergyGWhPerYr = 40.0, DispatchTier = "Curtail / Retire first" });

            var rep = NrwGroundwaterCalibration.OptimizeEpexHourlyDispatch(ranking, meanTariffEurPerKWh: 0.14);

            Assert.Equal(24, rep.HourlyProfile.Count);
            double flatMWh = 0, shiftMWh = 0;
            foreach (var h in rep.HourlyProfile) { flatMWh += h.FlatPowerMW; shiftMWh += h.ShiftOnlyPowerMW; }
            Assert.InRange(Math.Abs(flatMWh - shiftMWh), 0.0, 1e-6); // 100% daily energy/volume conserved in pure shift!
            Assert.True(rep.PureShiftSavingsMEurPerYr > 0.5, $"Expected > 0.5 MEUR/yr pure load-shift savings, got {rep.PureShiftSavingsMEurPerYr:F2}");
            Assert.True(rep.CombinedShiftShaveSavingsMEurPerYr > rep.PureShiftSavingsMEurPerYr);
            Assert.True(rep.EffectiveShiftTariffEurPerKWh < rep.MeanTariffEurPerKWh);
        }

        [Fact]
        public void WellScheduleCsvAndModflowWel_RoundTripsLosslesslyAndFormatsNegativeExtraction()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 100.0);
            var water = new PlanWater();
            water.Wells.Add(new WaterWell { Name = "Rim_A", X = 420, Y = 680, DepthM = 310, ScreenTopM = 130, ScreenBottomM = 290, QM3PerH = 1400 });
            water.Wells.Add(new WaterWell { Name = "Rim_B", X = 780, Y = 220, DepthM = 280, ScreenTopM = 110, ScreenBottomM = 260, QM3PerH = 950 });
            water.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 1600, WellIndex = 0, Enabled = true });
            water.Pumps.Add(new WaterPump { Name = "P2", CapacityM3PerH = 1200, WellIndex = 1, Enabled = false });

            string csv = NrwGroundwaterCalibration.ExportWellsToCsv(store, water);
            var (impWells, impPumps) = NrwGroundwaterCalibration.ImportWellsFromCsv(store, csv);
            Assert.Equal(2, impWells.Count);
            Assert.Equal("Rim_A", impWells[0].Name);
            Assert.Equal(420.0, impWells[0].X, 1);
            Assert.Equal(1400.0, impWells[0].QM3PerH, 1);
            Assert.True(impPumps[0].Enabled);
            Assert.False(impPumps[1].Enabled);

            string wel = NrwGroundwaterCalibration.ExportModflowWelPackage(store, water, gridN: 20);
            Assert.Contains("MODFLOW WEL", wel);
            Assert.Contains("-33600.00", wel); // 1400 m3/h * 24h = -33600 m3/day (P2 disabled so excluded!)
            Assert.DoesNotContain("Rim_B", wel);
        }

        [Fact]
        public void InspectNearestGauge_ReturnsColocatedMultiStoreyStack()
        {
            var gauges = new List<NrwGroundwaterGauge> {
                new NrwGroundwaterGauge { StationId = "101", Name = "Schloss Paffendorf", Stockwerk = "5", LocalX = 17949, LocalY = 16716, ObservedHeadZ = -182.3 },
                new NrwGroundwaterGauge { StationId = "100", Name = "Schloss Paffendorf", Stockwerk = "1", LocalX = 17949, LocalY = 16716, ObservedHeadZ = 28.8 },
                new NrwGroundwaterGauge { StationId = "200", Name = "Far Away", Stockwerk = "1", LocalX = 2000, LocalY = 2000, ObservedHeadZ = 115.0 }
            };

            var hit = NrwGroundwaterCalibration.InspectNearestGauge(null, null, null, gauges, 18000, 16750, maxDistM: 300.0);
            Assert.Equal(2, hit.Count);
            Assert.Equal("1", hit[0].Stockwerk);
            Assert.Equal("5", hit[1].Stockwerk);
        }

        sealed class StubHttpHandler : HttpMessageHandler
        {
            readonly Func<HttpRequestMessage, HttpResponseMessage> _responder;
            public StubHttpHandler(Func<HttpRequestMessage, HttpResponseMessage> responder) => _responder = responder;
            protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken cancellationToken)
                => Task.FromResult(_responder(request));
        }

        [Fact]
        public void DownloadBytesSafeAsync_RefusesCrossHostRedirectAndOversizedBody() => SyncAsync.Run(DownloadBytesSafeAsync_RefusesCrossHostRedirectAndOversizedBodyAsync);   // (#2752: no test method returns a Task)

        async Task DownloadBytesSafeAsync_RefusesCrossHostRedirectAndOversizedBodyAsync()
        {
            // 302 redirect to disallowed host must throw InvalidDataException (F2)
            using var redirHandler = new StubHttpHandler(_ => {
                var r = new HttpResponseMessage(HttpStatusCode.Found);
                r.Headers.Location = new Uri("https://evil.example.com/payload.zip");
                return r;
            });
            await Assert.ThrowsAsync<InvalidDataException>(() =>
                NrwGroundwaterCalibration.DownloadBytesSafeAsync(
                    new Uri("https://www.opengeodata.nrw.de/test.zip"),
                    NrwGroundwaterCalibration.OpenGeodataNrwHosts,
                    maxBytes: 1024,
                    testHandler: redirHandler));

            // Plain HTTP to non-loopback host must throw
            Assert.Throws<InvalidDataException>(() =>
                NrwGroundwaterCalibration.ValidateDownloadUri(
                    new Uri("http://www.opengeodata.nrw.de/test.zip"),
                    NrwGroundwaterCalibration.OpenGeodataNrwHosts));

            // Oversized streaming body must throw InvalidDataException
            using var bigHandler = new StubHttpHandler(_ => new HttpResponseMessage(HttpStatusCode.OK) {
                Content = new ByteArrayContent(new byte[2048])
            });
            await Assert.ThrowsAsync<InvalidDataException>(() =>
                NrwGroundwaterCalibration.DownloadBytesSafeAsync(
                    new Uri("https://www.opengeodata.nrw.de/test.zip"),
                    NrwGroundwaterCalibration.OpenGeodataNrwHosts,
                    maxBytes: 1024,
                    testHandler: bigHandler));
        }

        [Fact]
        public void NonFiniteInputsAndClosedBasinHypsometry_AreSafeAndDeterministic()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 100.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, -200.0, 140.0, 0.8, out _);
            var water = new PlanWater { PumpEfficiency = 0.70 };
            water.Wells.Add(new WaterWell { Name = "W1;bad\nname", X = 730, Y = 500, DepthM = 280, ScreenTopM = 140, ScreenBottomM = 270, QM3PerH = 1200, StartDay = -365 });
            water.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 1500, WellIndex = 0, Enabled = true });

            // Determinism of SolveStratifiedDarcy across two independent calls (F12)
            var s1 = NrwGroundwaterCalibration.SolveStratifiedDarcy(store, water, null, nx: 8, ny: 8);
            var s2 = NrwGroundwaterCalibration.SolveStratifiedDarcy(store, water, null, nx: 8, ny: 8);
            Assert.True(s1.Darcy.Ok && s2.Darcy.Ok);
            Assert.Equal(s1.Darcy.TotalSeepageM3PerDay, s2.Darcy.TotalSeepageM3PerDay, 12);
            Assert.Equal(s1.Darcy.MaxDrawdownM, s2.Darcy.MaxDrawdownM, 12);
            Assert.Equal(s1.Darcy.HeadM, s2.Darcy.HeadM);

            // SampleDarcyHead3D must return NaN cleanly (never throw IndexOutOfRangeException) on non-finite coordinates (F3)
            Assert.True(double.IsNaN(NrwGroundwaterCalibration.SampleDarcyHead3D(s1.Darcy, double.NaN, 500.0, 0.0, s1)));
            Assert.True(double.IsNaN(NrwGroundwaterCalibration.SampleDarcyHead3D(s1.Darcy, 500.0, double.PositiveInfinity, 0.0, s1)));

            // Huge/NaN targetLakeZ must be bounded cleanly without OOM (F3)
            var fillBig = NrwGroundwaterCalibration.SolveCoupledLakeFillingRebound(
                store, water, null, targetLakeZ: 1e9, rhineInflowMm3PerYr: double.NaN, totalYears: 10.0, timeSteps: 2, nx: 8, ny: 8);
            Assert.True(fillBig.Converged);
            Assert.True(double.IsFinite(fillBig.TargetLakeZ) && fillBig.TargetLakeZ < 100.0);

            // CSV export strips delimiters/newlines and import reports truncation + malformed skips (F11)
            string exported = NrwGroundwaterCalibration.ExportWellsToCsv(store, water);
            Assert.DoesNotContain(";", exported);
            var sb = new StringBuilder("name,local_x,local_y,q_m3_per_h\n");
            for (int i = 0; i < 23; ++i) sb.AppendLine($"W{i},{100 + i * 10},200,500");
            sb.AppendLine("BadRow,NaN,200,500");
            var (impW, _) = NrwGroundwaterCalibration.ImportWellsFromCsv(store, sb.ToString(), out int truncated, out int skipped);
            Assert.Equal(20, impW.Count);
            Assert.Equal(3, truncated);
            Assert.Equal(1, skipped);
        }
    }
}
