using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Water management of the lignite demo (docs/internal/design/MINE_WATER_MANAGEMENT.md): well function, Theis drawdown, pit balance, energy, determinism, plan JSON </summary>
    public class MineWaterTests
    {
        static DgmTileStore PitTerrain()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            return store;
        }

        static MinePlan Plan(PlanWater w) => new MinePlan {
            Name = "w", Excavators = 1, Spreaders = 1,
            Options = new PlanOptions { HighWindow = 24f, DeepWindow = 8f },
            Simulation = new PlanSimulation { StepS = 2f, Steps = 300 },
            Water = w
        };

        static PlanWater Water(int wells, double pumpCapacityM3PerH = 12000.0)
        {
            var w = new PlanWater { HorizonDays = 120, Storms = { new WaterStorm { Day = 30, Mm = 80 } } };
            for (int i = 0; i < wells; ++i) w.Wells.Add(new WaterWell { X = 300 + 150 * i, Y = 300, QM3PerH = 400, StartDay = -365 });
            w.Pumps.Add(new WaterPump { CapacityM3PerH = pumpCapacityM3PerH });
            return w;
        }

        [Theory]   // E1(x), tables of the exponential integral (Abramowitz and Stegun 5.1)
        [InlineData(0.01, 4.0379295765)]
        [InlineData(0.1, 1.8229239584)]
        [InlineData(0.5, 0.5597735948)]
        [InlineData(1.0, 0.2193839344)]
        [InlineData(2.0, 0.0489005107)]
        [InlineData(5.0, 0.0011482956)]
        [InlineData(10.0, 4.1569689e-6)]
        public void WellFunction_MatchesTheExponentialIntegral(double u, double expected)
            => Assert.Equal(expected, MineWater.WellFunction(u), 8);

        [Fact]
        public void WellFunction_IsMonotone_AndContinuousAtTheSwitch()
        {
            double prev = double.PositiveInfinity;
            for (double u = 1e-6; u < 50; u *= 1.05) { double v = MineWater.WellFunction(u); Assert.True(v < prev); prev = v; }
            Assert.Equal(MineWater.WellFunction(1.0), MineWater.WellFunction(1.0 + 1e-12), 9);
            Assert.Equal(0.0, MineWater.WellFunction(800.0));
            Assert.True(double.IsPositiveInfinity(MineWater.WellFunction(0.0)));
        }

        [Fact]
        public void Theis_LateTimeDifferenceOfTwoDistances_EqualsThiem()
        {
            // Cooper-Jacob: s(r1) - s(r2) = Q / (2 pi T) ln(r2 / r1) once u is small
            double Q = 0.1, T = 0.01, S = 1e-3, t = 5 * 365.25 * 86400.0;
            double d = MineWater.Theis(Q, 200, t, T, S) - MineWater.Theis(Q, 800, t, T, S);
            Assert.Equal(Q / (2 * Math.PI * T) * Math.Log(800.0 / 200.0), d, 3);
        }

        [Fact]
        public void Drawdown_GrowsWithTime_ShrinksWithDistance_AndSuperposes()
        {
            var one = new PlanWater(); one.Wells.Add(new WaterWell { X = 0, Y = 0, QM3PerH = 300, StartDay = 0 });
            Assert.Equal(0.0, MineWater.Drawdown(one, 100, 0, 0));
            Assert.True(MineWater.Drawdown(one, 100, 0, 400) > MineWater.Drawdown(one, 100, 0, 40));
            Assert.True(MineWater.Drawdown(one, 100, 0, 400) > MineWater.Drawdown(one, 400, 0, 400));
            var two = new PlanWater(); two.Wells.Add(one.Wells[0]); two.Wells.Add(new WaterWell { X = 0, Y = 300, QM3PerH = 300, StartDay = 0 });
            var b = new PlanWater(); b.Wells.Add(two.Wells[1]);
            Assert.Equal(MineWater.Drawdown(one, 100, 0, 200) + MineWater.Drawdown(b, 100, 0, 200), MineWater.Drawdown(two, 100, 0, 200), 12);
            Assert.True(MineWater.Drawdown(two, 0, 150, 200) > MineWater.Drawdown(one, 0, 150, 200));   // between two wells the cones add up
            one.ThicknessM = 1.0;                                                                        // the cap
            Assert.Equal(1.0, MineWater.Drawdown(one, 0.3, 0, 3650));
        }

        [Fact]
        public void Evaluate_BalanceCloses_AndEnergyFollowsFromTheLift()
        {
            var wl = Water(0); wl.SumpLossM = 50.0;
            var m = PlanEvaluator.Evaluate(PitTerrain(), Plan(wl)).Water;
            Assert.NotNull(m);
            Assert.True(m.PitFootprintM2 > 1e4 && m.PitVoidM3 > 1e5, m.Note);
            // rain + seepage = pumped + overflow + water left in the pit
            Assert.Equal(m.RainInM3 + m.SeepageInM3, m.SumpPumpedM3 + m.OverflowM3 + m.StandingWaterEndM3, 4);
            Assert.True(m.RainInM3 > 0 && m.SeepageInM3 > 0);
            Assert.Equal(m.SeepageWithoutWellsM3, m.SeepageInM3, 6);           // no wells: nothing changes
            // energy bounds: the daily inflow stands only a few metres deep, so the lift is the pit depth plus the loss, less those metres
            double depth = m.RimZ - m.SumpFloorZ;
            double kwhPerM3 = m.SumpEnergyKWh / m.SumpPumpedM3;
            double lo = 1000 * 9.81 * (depth + 50 - 10) / (0.65 * 3.6e6), hi = 1000 * 9.81 * (depth + 50) / (0.65 * 3.6e6);
            Assert.InRange(kwhPerM3, lo * 0.999, hi * 1.001);
            Assert.Equal(m.SumpEnergyKWh, m.TotalEnergyKWh, 9);
            Assert.Equal(0.0, m.WellPumpedM3);
        }

        [Fact]
        public void Evaluate_WellsLowerTheSeepage_AndCostEnergyAndWater()
        {
            var none = PlanEvaluator.Evaluate(PitTerrain(), Plan(Water(0))).Water;
            var some = PlanEvaluator.Evaluate(PitTerrain(), Plan(Water(4))).Water;
            Assert.True(some.SeepageInM3 < some.SeepageWithoutWellsM3);
            Assert.Equal(none.SeepageInM3, some.SeepageWithoutWellsM3, 6);
            Assert.True(some.DrawdownAtPitM > 1.0);
            Assert.True(some.WellPumpedM3 > 0 && some.WellEnergyKWh > 0);
            double pumped = some.WellPumpedM3 + some.SumpPumpedM3;
            Assert.Equal(0.18 * pumped, some.ToEcologicalInfiltrationM3, 6);
            Assert.Equal(0.24 * pumped, some.ToProcessM3, 6);
            Assert.Equal(0.58 * pumped, some.ToRiversM3, 6);
            Assert.Equal(some.WellPumpedM3 + some.SumpPumpedM3, some.ToRiversM3 + some.ToEcologicalInfiltrationM3 + some.ToProcessM3, 6);
            Assert.True(some.SlopeRiskIndex <= none.SlopeRiskIndex);
            Assert.InRange(some.SlopeRiskIndex, 0.0, 1.0);
        }

        [Fact]
        public void Evaluate_PumpsAtTheirLimit_LeaveStandingWater_AndWithoutPumpsThePitOverflows()
        {
            var weak = PlanEvaluator.Evaluate(PitTerrain(), Plan(Water(0, 200.0))).Water;
            Assert.True(weak.DaysPumpsAtLimit > 100, System.Text.Json.JsonSerializer.Serialize(weak));
            Assert.True(weak.StandingWaterEndM3 > 0 && weak.WaterLevelEndZ > weak.SumpFloorZ && weak.PeakDepthOnFloorM > 0);
            Assert.True(weak.SumpPumpedM3 <= weak.SumpPumpCapacityM3PerDay * 120 + 1e-6);
            // Unmodified PitTerrain() Day-30 storm + seepage inflow is ~293,000 m3/d (~12,204 m3/h); 13,000 m3/h = 312,000 m3/d clears it without hitting pump limit
            var strong = PlanEvaluator.Evaluate(PitTerrain(), Plan(Water(0, 13000.0))).Water;
            Assert.Equal(0, strong.DaysPumpsAtLimit);
            Assert.True(strong.StandingWaterEndM3 < 1e-6);
            var w0 = Water(0); w0.Pumps.Clear(); w0.HorizonDays = 1500;
            var none = PlanEvaluator.Evaluate(PitTerrain(), Plan(w0)).Water;
            Assert.Equal(0.0, none.SumpPumpedM3);
            Assert.True(none.OverflowM3 > 0);
            Assert.Equal(none.RainInM3 + none.SeepageInM3, none.OverflowM3 + none.StandingWaterEndM3, 4);
        }

        [Fact]
        public void Evaluate_StormRaisesTheWaterLevelOnItsDay()
        {
            var w = Water(0, 100.0); w.RainMmPerYear = 0; w.KMps = 1e-9;        // almost no seepage, a weak pump: the storm is what is left
            var dry = PlanEvaluator.Evaluate(PitTerrain(), Plan(w)).Water;
            Assert.True(dry.RainInM3 > 1000 && dry.RainInM3 < dry.PitFootprintM2 * 0.081);
            Assert.Equal(dry.PitFootprintM2 * 0.080, dry.RainInM3, 3);          // 80 mm on the footprint
            Assert.True(dry.StandingWaterPeakM3 > 0);
        }

        [Fact]
        public void Evaluate_WellEnergy_IsTheLiftOfTheWaterTable_ForAWeakWell()
        {
            var w = new PlanWater { HorizonDays = 30 };
            w.Wells.Add(new WaterWell { X = 500, Y = 500, QM3PerH = 0.5, StartDay = -10 });   // almost no drawdown: lift = water table depth + losses
            var m = PlanEvaluator.Evaluate(PitTerrain(), Plan(w)).Water;
            Assert.Equal(0.5 * 24 * 30, m.WellPumpedM3, 6);
            double expected = 1000 * 9.81 * (10 + 20) / (0.65 * 3.6e6);
            Assert.InRange(m.WellEnergyKWh / m.WellPumpedM3, expected, expected * 1.05);
        }

        [Fact]
        public void Evaluate_StormCountsOnItsDayOnly()
        {
            double Rain(int day) {
                var w = Water(0); w.RainMmPerYear = 0; w.HorizonDays = 10; w.Storms.Clear(); w.Storms.Add(new WaterStorm { Day = day, Mm = 50 });
                return PlanEvaluator.Evaluate(PitTerrain(), Plan(w)).Water.RainInM3;
            }
            Assert.Equal(0.0, Rain(0)); Assert.True(Rain(1) > 0); Assert.True(Rain(10) > 0); Assert.Equal(0.0, Rain(11));
        }

        [Fact]
        public void Evaluate_PermitLineEncloses_TheWellsAndGrowsWithPumping()
        {
            var w = Water(2); w.KMps = 1e-5; w.Storativity = 0.2; foreach (var k in w.Wells) k.QM3PerH = 100;   // a cone that fits the 1 km test field
            var m = PlanEvaluator.Evaluate(PitTerrain(), Plan(w));
            Assert.True(m.Water.PermitAreaKm2 > 0 && m.Water.MaxDrawdownM > 1.0 && m.Water.PermitMaxRadiusM > 100, System.Text.Json.JsonSerializer.Serialize(m.Water));
            Assert.NotEmpty(m.WaterContour);
            // every segment of the line lies where the drawdown is the permit line (linear interpolation: within a few percent)
            foreach (var seg in m.WaterContour.Where((_, i) => i % 7 == 0)) {
                double mx = (seg[0] + seg[2]) / 2.0, my = (seg[1] + seg[3]) / 2.0;
                Assert.InRange(MineWater.Drawdown(w, mx, my, w.HorizonDays), 0.6, 1.5);
            }
            foreach (var k in w.Wells) k.QM3PerH *= 4;
            var more = PlanEvaluator.Evaluate(PitTerrain(), Plan(w)).Water;
            Assert.True(more.PermitAreaKm2 > m.Water.PermitAreaKm2 && more.PermitMaxRadiusM >= m.Water.PermitMaxRadiusM);
        }

        [Fact]
        public void Evaluate_IsDeterministic_AndThePlanWithoutWaterIsUnchanged()
        {
            var terrain = PitTerrain();
            var a = PlanEvaluator.Evaluate(terrain, Plan(Water(3)));
            var b = PlanEvaluator.Evaluate(terrain, Plan(Water(3)));
            Assert.Equal(System.Text.Json.JsonSerializer.Serialize(a), System.Text.Json.JsonSerializer.Serialize(b));
            Assert.Equal(a.WaterContour.Count, b.WaterContour.Count);
            for (int i = 0; i < a.WaterContour.Count; ++i) Assert.Equal(a.WaterContour[i], b.WaterContour[i]);
            var noWater = Plan(null);
            var c = PlanEvaluator.Evaluate(terrain, noWater);
            Assert.Null(c.Water);
            Assert.Equal(a.TerrainFingerprint, c.TerrainFingerprint);           // the water section does not change the excavation
            Assert.Equal(a.ExcavatedBankM3, c.ExcavatedBankM3);
        }

        [Fact]
        public void PlanJson_CarriesTheWaterLayout_AndVersionOneStillLoads()
        {
            var p = Plan(Water(2));
            var q = MinePlan.FromJson(p.ToJson());
            Assert.Equal(p.ToJson(), q.ToJson());
            Assert.Equal(2, q.Water.Wells.Count);
            Assert.Contains("\"wells\"", p.ToJson());
            Assert.Null(MinePlan.FromJson("{\"schemaVersion\": 1}").Water);
        }

        [Theory]
        [InlineData("{\"water\": {\"kMps\": 0}}")]
        [InlineData("{\"water\": {\"pumpEfficiency\": 0}}")]
        [InlineData("{\"water\": {\"ecoShare\": 0.8, \"processShare\": 0.5}}")]
        [InlineData("{\"water\": {\"wells\": [{\"x\": 1, \"y\": 1, \"qM3PerH\": -5}]}}")]
        [InlineData("{\"water\": {\"wells\": [null]}}")]
        [InlineData("{\"water\": {\"storativity\": 0}}")]
        public void PlanJson_RejectsInvalidWater(string json) => Assert.Throws<System.IO.InvalidDataException>(() => MinePlan.FromJson(json));

        [Fact]
        public void Evaluate_WithoutAPit_HasNoBalanceButStillGivesTheWellsAndTheCone()
        {
            var flat = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var m = MineWater.Evaluate(flat, flat.Clone(), Water(1), out var contour);
            Assert.Equal(0.0, m.PitFootprintM2);
            Assert.Contains("no pit", m.Note);
            Assert.Equal(0.0, m.SumpPumpedM3);
            Assert.Equal(0.0, m.SeepageInM3);
            Assert.True(m.WellPumpedM3 > 0 && m.WellEnergyKWh > 0 && m.MaxDrawdownM > 0);
            // No Similarity test here: MineWater.Evaluate core algorithm is unchanged and the terrain grid is axis-aligned.
            Assert.Equal(m.WellPumpedM3, m.PerWell.Sum(p => p.PumpedM3), 6);
            Assert.Equal(m.WellEnergyKWh, m.PerWell.Sum(p => p.EnergyKWh), 6);
        }

        [Fact]
        public void WellPumpAssignment_ControlsWellRateAndRespectsEnabledFlag()
        {
            var w = new PlanWater();
            w.Wells.Add(new WaterWell { Name = "W1", X = 400, Y = 400, QM3PerH = 300 });
            w.Wells.Add(new WaterWell { Name = "W2", X = 600, Y = 400, QM3PerH = 1200 });
            Assert.Equal(300.0, MineWater.EffectiveWellRateM3PerH(w, 0));
            Assert.Equal(1200.0, MineWater.EffectiveWellRateM3PerH(w, 1));

            // Demand-limited: QM3PerH=300 < assigned pumps (500+200) => 300
            w.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 500, Enabled = true, WellIndex = 0 });
            w.Pumps.Add(new WaterPump { Name = "P2", CapacityM3PerH = 200, Enabled = true, WellIndex = 0 });
            // All assigned pumps disabled => 0 (does not fall back to QM3PerH)
            w.Pumps.Add(new WaterPump { Name = "P3", CapacityM3PerH = 900, Enabled = false, WellIndex = 1 });
            Assert.Equal(300.0, MineWater.EffectiveWellRateM3PerH(w, 0));
            Assert.Equal(0.0, MineWater.EffectiveWellRateM3PerH(w, 1));

            // Capacity-limited: QM3PerH=1200 > enabled pump capacity (900) => 900
            w.Pumps[2].Enabled = true;
            Assert.Equal(900.0, MineWater.EffectiveWellRateM3PerH(w, 1));
        }

        [Fact]
        public void PumpEnergy_MatchesFlowTimesHeadDividedByEfficiency_TotalAndPerWell()
        {
            var flat = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var w = new PlanWater { HorizonDays = 10, PumpEfficiency = 0.5, WellLossM = 5.0 };
            w.Wells.Add(new WaterWell { Name = "W1", X = 500, Y = 500, DepthM = 120, ScreenTopM = 40, ScreenBottomM = 110, QM3PerH = 500, StartDay = 0 });
            w.Pumps.Add(new WaterPump { Name = "PW1", CapacityM3PerH = 400, Enabled = true, WellIndex = 0 });

            var m = MineWater.EvaluateLive(flat, w, out _);
            Assert.Single(m.PerWell);
            var pw = m.PerWell[0];
            Assert.Equal(400.0, pw.EffectiveQM3PerH);
            Assert.Equal(400.0 * 24.0 * 10.0, pw.PumpedM3, 6);
            double independentEnergyKWh = 1000.0 * 9.81 * pw.MeanHeadM * pw.PumpedM3 / (0.5 * 3.6e6);
            Assert.Equal(independentEnergyKWh, pw.EnergyKWh, 6);
            Assert.Equal(m.WellEnergyKWh, pw.EnergyKWh, 6);
            Assert.Equal(m.TotalEnergyKWh, m.WellEnergyKWh + m.SumpEnergyKWh, 6);
        }

        [Fact]
        public void ComputeEnergyKWh_MatchesHandComputedValue_AndRejectsNonPositiveOrNonFinite()
        {
            // 1 m3 lifted by 10 m at 65% efficiency = 1000 * 9.81 * 10 / (0.65 * 3.6e6) kWh
            double expected = 9.81e4 / (0.65 * 3.6e6);
            Assert.Equal(expected, MineWater.ComputeEnergyKWh(1.0, 10.0, 0.65), 12);
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(0.0, 10.0, 0.65));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(-5.0, 10.0, 0.65));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(10.0, 0.0, 0.65));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(10.0, -2.0, 0.65));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(10.0, 10.0, 0.0));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(double.NaN, 10.0, 0.65));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(10.0, double.PositiveInfinity, 0.65));
            Assert.Equal(0.0, MineWater.ComputeEnergyKWh(10.0, 10.0, double.NaN));
        }

        [Fact]
        public void SumpPumpCapacity_CountsOnlyEnabledUnassignedPumps()
        {
            var flat = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var w = new PlanWater { HorizonDays = 5 };
            w.Wells.Add(new WaterWell { Name = "W1", X = 500, Y = 500, QM3PerH = 300 });
            w.Pumps.Add(new WaterPump { Name = "S1", CapacityM3PerH = 250, Enabled = true, WellIndex = -1 });
            w.Pumps.Add(new WaterPump { Name = "S2-Off", CapacityM3PerH = 400, Enabled = false, WellIndex = -1 });
            w.Pumps.Add(new WaterPump { Name = "W-Assigned", CapacityM3PerH = 600, Enabled = true, WellIndex = 0 });

            var m = MineWater.EvaluateLive(flat, w, out _);
            Assert.Equal(250.0 * 24.0, m.SumpPumpCapacityM3PerDay, 6);
        }

        [Fact]
        public void Drawdown_UsesEffectiveWellRateFromAssignedPumps()
        {
            var w = new PlanWater();
            w.Wells.Add(new WaterWell { Name = "W1", X = 0, Y = 0, QM3PerH = 800, StartDay = 0 });
            double fullRate = MineWater.Drawdown(w, 100, 0, 100);

            w.Pumps.Add(new WaterPump { Name = "P1", CapacityM3PerH = 400, Enabled = true, WellIndex = 0 });
            double halfRate = MineWater.Drawdown(w, 100, 0, 100);
            Assert.Equal(0.5 * fullRate, halfRate, 9);

            w.Pumps[0].Enabled = false;
            Assert.Equal(0.0, MineWater.Drawdown(w, 100, 0, 100));
        }

        [Fact]
        public void PlanWater_Validate_RejectsOutOfRangeWellAndPumpFields()
        {
            void ExpectInvalid(Action<PlanWater> setup)
            {
                var w = new PlanWater();
                setup(w);
                Assert.Throws<System.IO.InvalidDataException>(() => w.Validate());
            }

            ExpectInvalid(w => w.Pumps.Add(new WaterPump { CapacityM3PerH = 500, WellIndex = -2 }));
            ExpectInvalid(w => w.Pumps.Add(new WaterPump { CapacityM3PerH = 500, WellIndex = 0 }));
            ExpectInvalid(w => w.Pumps.Add(new WaterPump { CapacityM3PerH = 25000, WellIndex = -1 }));
            ExpectInvalid(w => w.Wells.Add(new WaterWell { DepthM = 1200 }));
            ExpectInvalid(w => w.Wells.Add(new WaterWell { DepthM = 0.5, ScreenTopM = 0, ScreenBottomM = 0.2 }));
            ExpectInvalid(w => w.Wells.Add(new WaterWell { DepthM = 100, ScreenTopM = 50, ScreenBottomM = 40 }));
            ExpectInvalid(w => w.Wells.Add(new WaterWell { DepthM = 100, ScreenTopM = 20, ScreenBottomM = 120 }));
            ExpectInvalid(w => w.Wells.Add(new WaterWell { QM3PerH = 25000 }));
            ExpectInvalid(w => { for (int i = 0; i < 101; ++i) w.Wells.Add(new WaterWell()); });
            ExpectInvalid(w => { for (int i = 0; i < 21; ++i) w.Pumps.Add(new WaterPump { WellIndex = -1 }); });
        }

        [Fact]
        public void EvaluateLive_MultiWellPerWellSums_NoPitHandling_AndDeterminism()
        {
            var flat = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var w = new PlanWater { HorizonDays = 30, PumpEfficiency = 0.7 };
            w.Wells.Add(new WaterWell { Name = "W1", X = 300, Y = 400, QM3PerH = 500, StartDay = -10 });
            w.Wells.Add(new WaterWell { Name = "W2", X = 500, Y = 500, QM3PerH = 600, StartDay = 5 });
            w.Wells.Add(new WaterWell { Name = "W3", X = 700, Y = 600, QM3PerH = 250, StartDay = 40 }); // starts after horizon
            w.Pumps.Add(new WaterPump { Name = "PW1", CapacityM3PerH = 300, Enabled = true, WellIndex = 0 });

            var m1 = MineWater.EvaluateLive(flat, w, out var c1);
            var m2 = MineWater.EvaluateLive(flat, w, out var c2);

            Assert.Equal(3, m1.PerWell.Count);
            Assert.Equal(300.0 * 24.0 * 30.0, m1.PerWell[0].PumpedM3, 6);
            Assert.Equal(600.0 * 24.0 * 25.0, m1.PerWell[1].PumpedM3, 6);
            Assert.Equal(0.0, m1.PerWell[2].PumpedM3);
            Assert.Equal(m1.WellPumpedM3, m1.PerWell.Sum(pw => pw.PumpedM3), 6);
            Assert.Equal(m1.WellEnergyKWh, m1.PerWell.Sum(pw => pw.EnergyKWh), 6);

            Assert.Equal(0.0, m1.PitFootprintM2);
            Assert.Equal(0.0, m1.PeakDepthOnFloorM);
            Assert.Contains("no pit", m1.Note);

            Assert.Equal(System.Text.Json.JsonSerializer.Serialize(m1), System.Text.Json.JsonSerializer.Serialize(m2));
            Assert.Equal(c1.Count, c2.Count);
            for (int i = 0; i < c1.Count; ++i) Assert.Equal(c1[i], c2[i]);
        }

        [Fact]
        public void WellDepthScreenAndPumpAssignment_RoundTripJson_AndValidateRanges()
        {
            var p = Plan(new PlanWater());
            p.Water.Wells.Add(new WaterWell { Name = "North-1", X = 320, Y = 540, DepthM = 140, ScreenTopM = 55, ScreenBottomM = 130, QM3PerH = 450, StartDay = -30 });
            p.Water.Pumps.Add(new WaterPump { Name = "Sub-1", CapacityM3PerH = 600, Enabled = false, WellIndex = 0 });

            var round = MinePlan.FromJson(p.ToJson());
            Assert.Single(round.Water.Wells);
            Assert.Equal("North-1", round.Water.Wells[0].Name);
            Assert.Equal(140, round.Water.Wells[0].DepthM);
            Assert.Equal(55, round.Water.Wells[0].ScreenTopM);
            Assert.Equal(130, round.Water.Wells[0].ScreenBottomM);
            Assert.Single(round.Water.Pumps);
            Assert.Equal("Sub-1", round.Water.Pumps[0].Name);
            Assert.False(round.Water.Pumps[0].Enabled);
            Assert.Equal(0, round.Water.Pumps[0].WellIndex);

            Assert.Throws<System.IO.InvalidDataException>(() => MinePlan.FromJson("{\"water\": {\"wells\": [{\"x\": 1, \"y\": 1, \"depthM\": 50, \"screenTopM\": 40, \"screenBottomM\": 60}]}}"));
            Assert.Throws<System.IO.InvalidDataException>(() => MinePlan.FromJson("{\"water\": {\"pumps\": [{\"capacityM3PerH\": 500, \"wellIndex\": 0}]}}"));
        }

        static TetMesh3 BuildColumnTetMesh(int nx, int ny, int nz, double lx, double ly, double lz)
        {
            var mesh = new TetMesh3();
            int Id(int i, int j, int k) => (k * (ny + 1) + j) * (nx + 1) + i;
            for (int k = 0; k <= nz; ++k)
                for (int j = 0; j <= ny; ++j)
                    for (int i = 0; i <= nx; ++i)
                        mesh.Vertices.Add(new Vector3d(lx * i / nx, ly * j / ny, lz * k / nz));

            void AddPositiveTet(int a, int b, int c, int d)
            {
                Vector3d va = mesh.Vertices[a], vb = mesh.Vertices[b], vc = mesh.Vertices[c], vd = mesh.Vertices[d];
                if ((vb - va).Cross(vc - va).Dot(vd - va) < 0) (c, d) = (d, c);
                mesh.Tets.Add(new Index4i(a, b, c, d));
            }

            // 6 Kuhn tetrahedra per hexahedral cell along the (0,0,0)-(1,1,1) diagonal
            int[,] perms = {
                { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 }
            };
            for (int k = 0; k < nz; ++k)
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        for (int p = 0; p < 6; ++p) {
                            int[] cur = { i, j, k };
                            int[] v = new int[4];
                            v[0] = Id(cur[0], cur[1], cur[2]);
                            for (int s = 0; s < 3; ++s) {
                                cur[perms[p, s]] += 1;
                                v[s + 1] = Id(cur[0], cur[1], cur[2]);
                            }
                            AddPositiveTet(v[0], v[1], v[2], v[3]);
                        }
                    }
            return mesh;
        }

        [Fact]
        public void Darcy_1DColumnUniformK_MatchesAnalyticLinearHeadAndFlux()
        {
            double L = 100.0, W = 20.0, H = 20.0, K = 1e-4, h0 = 100.0, hL = 60.0;
            var mesh = BuildColumnTetMesh(10, 2, 2, L, W, H);
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                if (mesh.Vertices[i].x < 1e-9) { dirNodes.Add(i); dirHead.Add(h0); }
                else if (mesh.Vertices[i].x > L - 1e-9) { dirNodes.Add(i); dirHead.Add(hL); }
            }

            double[] h = DarcyGroundwater.SolveSteadyDarcy(
                mesh, tetK, dirNodes, dirHead, new double[mesh.Vertices.Count],
                null, null, 1, 0.05, out double[] flux, out _, out int iters, out bool conv);

            Assert.True(conv);
            Assert.Equal(1, iters);
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                double expected = h0 + (hL - h0) * (mesh.Vertices[i].x / L);
                Assert.Equal(expected, h[i], 9);
            }

            double area = W * H;
            double expectedFlux = K * area * (h0 - hL) / L;
            double inflowLeft = dirNodes.Where(v => mesh.Vertices[v].x < 1e-9).Sum(v => flux[v]);
            double outflowRight = -dirNodes.Where(v => mesh.Vertices[v].x > L - 1e-9).Sum(v => flux[v]);
            Assert.Equal(expectedFlux, inflowLeft, 9);
            Assert.Equal(expectedFlux, outflowRight, 9);
        }

        [Fact]
        public void Darcy_1DColumnLayeredK_MatchesHarmonicMeanAnalyticSolution()
        {
            double L = 100.0, W = 20.0, H = 20.0, K1 = 2e-4, K2 = 2e-6, h0 = 100.0, hL = 60.0;
            var mesh = BuildColumnTetMesh(10, 2, 2, L, W, H);
            var tetK = new double[mesh.Tets.Count];
            for (int c = 0; c < mesh.Tets.Count; ++c) {
                Index4i t = mesh.Tets[c];
                double cx = 0.25 * (mesh.Vertices[t.a].x + mesh.Vertices[t.b].x + mesh.Vertices[t.c].x + mesh.Vertices[t.d].x);
                tetK[c] = cx < 50.0 ? K1 : K2;
            }
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                if (mesh.Vertices[i].x < 1e-9) { dirNodes.Add(i); dirHead.Add(h0); }
                else if (mesh.Vertices[i].x > L - 1e-9) { dirNodes.Add(i); dirHead.Add(hL); }
            }

            double[] h = DarcyGroundwater.SolveSteadyDarcy(
                mesh, tetK, dirNodes, dirHead, new double[mesh.Vertices.Count],
                null, null, 1, 0.05, out double[] flux, out _, out _, out bool conv);

            Assert.True(conv);
            double r1 = 50.0 / K1, r2 = 50.0 / K2;
            double expectedFlux = (W * H) * (h0 - hL) / (r1 + r2);
            double hMidExpected = h0 - (h0 - hL) * (r1 / (r1 + r2));
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                double x = mesh.Vertices[i].x;
                double hExp = x <= 50.0
                    ? h0 + (hMidExpected - h0) * (x / 50.0)
                    : hMidExpected + (hL - hMidExpected) * ((x - 50.0) / 50.0);
                Assert.Equal(hExp, h[i], 9);
            }
            double inflowLeft = dirNodes.Where(v => mesh.Vertices[v].x < 1e-9).Sum(v => flux[v]);
            Assert.Equal(expectedFlux, inflowLeft, 9);
        }

        [Fact]
        public void Darcy_TerrainWithWellsAndPit_LowersHeadAndBuildsSurfaces()
        {
            var terrain = PitTerrain();
            var noWells = new PlanWater { WaterTableDepthM = 15.0 };
            var withWells = Water(2, pumpCapacityM3PerH: 8000.0);
            withWells.WaterTableDepthM = 15.0;
            withWells.Wells[0].X = 420; withWells.Wells[0].Y = 500;
            withWells.Wells[1].X = 580; withWells.Wells[1].Y = 500;

            var r0 = DarcyGroundwater.SolveDarcyForTerrain(terrain, noWells, new DarcyOptions { TargetTets = 900, DomainGridN = 10 });
            var r1 = DarcyGroundwater.SolveDarcyForTerrain(terrain, withWells, new DarcyOptions { TargetTets = 900, DomainGridN = 10 });

            Assert.True(r0.Converged, string.Join(" | ", r0.Diagnostics));
            Assert.True(r1.Converged, string.Join(" | ", r1.Diagnostics));
            Assert.NotNull(r1.Mesh);
            Assert.True(r1.Mesh.Tets.Count > 100);
            Assert.True(double.IsFinite(r1.PitWaterLevelZ));
            Assert.InRange(r1.PitWaterLevelZ, r1.MinPitFloorZ - 1e-6, r1.FarFieldHeadZ + 1e-6);
            Assert.True(r1.TotalWellSinkM3PerDay > 0.0);
            Assert.True(r1.DrawdownM.Average() > r0.DrawdownM.Average());
            Assert.True(r1.TotalSeepageM3PerDay < r0.TotalSeepageM3PerDay);
            Assert.NotEmpty(r1.WaterTableSurface.Indices);
            Assert.NotEmpty(r1.DrawdownMapSurface.Indices);
            Assert.All(r1.WaterTableSurface.Positions, p => Assert.True(double.IsFinite(p.Z)));
            Assert.False(r1.Certified);
            Assert.True(r1.Synthetic);
            Assert.Contains("NON-CERTIFIED", r1.Disclaimer);
        }

        [Fact]
        public void Darcy_SeepageNodeReleasedWhenSinkPullsHeadBelow_AndActivatedWhenInjectionPushesHeadAbove()
        {
            // Mutant B killer (seepage released when nodalFlux > 0, i.e. air would feed water in):
            // 1D column x in [0, 100], Dirichlet x=0 at h=50 (maxDirHead=50), seepage node at x=100 with z_seep=20 (< 50, so starts ACTIVE).
            // A strong sink at x=50 pulls the head below z_seep=20 so pinned node x=100 would inject water into domain -> must RELEASE!
            double L = 100.0, W = 10.0, H = 10.0, K = 1e-4;
            var meshB = BuildColumnTetMesh(4, 1, 1, L, W, H);
            var tetKB = Enumerable.Repeat(K, meshB.Tets.Count).ToArray();
            var dirNodesB = new List<int>();
            var dirHeadB = new List<double>();
            var seepNodesB = new List<int>();
            var seepZB = new List<double>();
            var srcB = new double[meshB.Vertices.Count];
            for (int i = 0; i < meshB.Vertices.Count; ++i) {
                double x = meshB.Vertices[i].x;
                if (x < 1e-9) { dirNodesB.Add(i); dirHeadB.Add(50.0); }
                else if (x > L - 1e-9) { seepNodesB.Add(i); seepZB.Add(20.0); }
                else if (Math.Abs(x - 50.0) < 1e-9) { srcB[i] = -0.05; }
            }

            double[] hB = DarcyGroundwater.SolveSteadyDarcy(
                meshB, tetKB, dirNodesB, dirHeadB, srcB, seepNodesB, seepZB,
                maxSeepageIter: 8, seepageTolM: 0.05, out _, out bool[] activeB, out int iterB, out bool convB);

            Assert.True(convB);
            Assert.True(iterB >= 2);
            foreach (int vid in seepNodesB) {
                Assert.False(activeB[vid]);
                Assert.True(hB[vid] < 20.0, $"Expected released seepage head < 20, got {hB[vid]}");
            }

            // Mutant D killer (seepage activated when h > z_seep + tol):
            // Same mesh, x=0 Dirichlet h=10 (maxDirHead=10), x=100 seepage node z_seep=20 (>= 10, so starts INACTIVE).
            // Internal injection source at x=50 pushes head above z_seep=20 -> must ACTIVATE and clamp h=20 with outflow q < 0!
            var dirNodesD = new List<int>();
            var dirHeadD = new List<double>();
            var seepNodesD = new List<int>();
            var seepZD = new List<double>();
            var srcD = new double[meshB.Vertices.Count];
            for (int i = 0; i < meshB.Vertices.Count; ++i) {
                double x = meshB.Vertices[i].x;
                if (x < 1e-9) { dirNodesD.Add(i); dirHeadD.Add(10.0); }
                else if (x > L - 1e-9) { seepNodesD.Add(i); seepZD.Add(20.0); }
                else if (Math.Abs(x - 50.0) < 1e-9) { srcD[i] = 0.05; }
            }

            double[] hD = DarcyGroundwater.SolveSteadyDarcy(
                meshB, tetKB, dirNodesD, dirHeadD, srcD, seepNodesD, seepZD,
                maxSeepageIter: 8, seepageTolM: 0.05, out double[] fluxD, out bool[] activeD, out int iterD, out bool convD);

            Assert.True(convD);
            Assert.True(iterD >= 2);
            foreach (int vid in seepNodesD) {
                Assert.True(activeD[vid]);
                Assert.Equal(20.0, hD[vid], 9);
                Assert.True(fluxD[vid] < 0.0, $"Expected outflow q < 0, got {fluxD[vid]}");
            }
        }

        [Fact]
        public void Darcy_SilentFailurePaths_ReturnNullOnFailedCholesky_AndCountDegenerateTets()
        {
            // Failed Cholesky: 0 Dirichlet nodes -> singular stiffness matrix -> Factorize() fails -> null heads + converged=false
            var mesh = BuildColumnTetMesh(2, 1, 1, 10.0, 10.0, 10.0);
            var tetK = Enumerable.Repeat(1e-4, mesh.Tets.Count).ToArray();
            var diagFail = new List<string>();
            double[] failH = DarcyGroundwater.SolveSteadyDarcy(
                mesh, tetK, new List<int>(), new List<double>(), new double[mesh.Vertices.Count],
                null, null, 1, 0.05, out _, out _, out _, out bool convFail, out int degenFail, diagFail);

            Assert.Null(failH);
            Assert.False(convFail);
            Assert.Equal(0, degenFail);
            Assert.NotEmpty(diagFail);

            // Degenerate zero-volume tet appended -> counted explicitly instead of silently skipped
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                if (mesh.Vertices[i].x < 1e-9) { dirNodes.Add(i); dirHead.Add(50.0); }
                else if (mesh.Vertices[i].x > 10.0 - 1e-9) { dirNodes.Add(i); dirHead.Add(40.0); }
            }
            mesh.Tets.Add(new Index4i(0, 1, 2, 0)); // degenerate zero-volume tet
            var tetKWithDegen = Enumerable.Repeat(1e-4, mesh.Tets.Count).ToArray();
            var diagDegen = new List<string>();
            double[] okH = DarcyGroundwater.SolveSteadyDarcy(
                mesh, tetKWithDegen, dirNodes, dirHead, new double[mesh.Vertices.Count],
                null, null, 1, 0.05, out _, out _, out _, out bool convDegen, out int degenCount, diagDegen);

            Assert.NotNull(okH);
            Assert.True(convDegen);
            Assert.Equal(1, degenCount);
            Assert.Contains(diagDegen, d => d.Contains("1 degenerate"));
        }

        [Fact]
        public void Darcy_SimilarityAll_ReuseAndDeterminism()
        {
            double L = 10.0, K = 1e-4, h0 = 100.0, hL = 60.0;
            TetMesh3 RunFrame(Similarity s, out double[] headOut, out int degenOut)
            {
                var baseMesh = BuildColumnTetMesh(4, 1, 1, L, 4.0, 4.0);
                var mesh = new TetMesh3();
                var dirNodes = new List<int>();
                var dirHead = new List<double>();
                for (int i = 0; i < baseMesh.Vertices.Count; ++i) {
                    Vector3d p = baseMesh.Vertices[i];
                    mesh.Vertices.Add(s.Apply(p));
                    if (p.x < 1e-9) { dirNodes.Add(i); dirHead.Add(h0); }
                    else if (p.x > L - 1e-9) { dirNodes.Add(i); dirHead.Add(hL); }
                }
                foreach (var t in baseMesh.Tets) mesh.Tets.Add(t);
                var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
                headOut = DarcyGroundwater.SolveSteadyDarcy(
                    mesh, tetK, dirNodes, dirHead, new double[mesh.Vertices.Count],
                    null, null, 1, 0.05, out _, out _, out _, out bool conv, out degenOut);
                Assert.True(conv);
                return mesh;
            }

            RunFrame(Similarity.Identity, out double[] refH1, out int refDegen);
            RunFrame(Similarity.Identity, out double[] refH2, out _);
            Assert.Equal(0, refDegen);
            // Exact bit-for-bit determinism / reuse
            for (int i = 0; i < refH1.Length; ++i)
                Assert.Equal(BitConverter.DoubleToInt64Bits(refH1[i]), BitConverter.DoubleToInt64Bits(refH2[i]));

            foreach (Similarity s in Similarity.All()) {
                RunFrame(s, out double[] simH, out int degen);
                Assert.Equal(0, degen);
                double tol = s.IsExact ? 1e-12 : 1e-6;
                for (int i = 0; i < refH1.Length; ++i)
                    Assert.True(Math.Abs(refH1[i] - simH[i]) <= tol, $"{s.Name} node {i}: ref={refH1[i]}, got={simH[i]}");
            }
        }

        [Fact]
        public void DarcyTransient_1DColumn_MonotonicallyApproachesSteadyAnalyticSolution()
        {
            double L = 100.0, W = 20.0, H = 20.0, K = 1e-3, Ss = 1e-4, h0 = 100.0, hL = 60.0;
            var mesh = BuildColumnTetMesh(10, 2, 2, L, W, H);
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                if (mesh.Vertices[i].x < 1e-9) { dirNodes.Add(i); dirHead.Add(h0); }
                else if (mesh.Vertices[i].x > L - 1e-9) { dirNodes.Add(i); dirHead.Add(hL); }
            }

            var steady = DarcyGroundwater.SolveSteadyDarcy(mesh, tetK, dirNodes, dirHead, new double[mesh.Vertices.Count],
                null, null, 1, 0.05, out _, out _, out _, out _);
            var hInit = Enumerable.Repeat(h0, mesh.Vertices.Count).ToArray();

            double[][] hist = DarcyGroundwater.SolveTransientDarcy(mesh, tetK, Ss, hInit, dirNodes, dirHead,
                _ => new double[mesh.Vertices.Count], null, null, 86400.0 * 5.0, 10, 1, 0.05,
                out _, out _, out bool conv);

            Assert.True(conv);
            double prevErr = double.PositiveInfinity;
            for (int s = 0; s < hist.Length; ++s) {
                double l2 = 0.0;
                for (int i = 0; i < mesh.Vertices.Count; ++i) {
                    double d = hist[s][i] - steady[i];
                    l2 += d * d;
                }
                Assert.True(l2 < prevErr + 1e-12);
                prevErr = l2;
            }
            Assert.True(prevErr < 1.0);
        }

        [Fact]
        public void DarcyTransient_PumpCurveAndDelayedWells_ShowProgressiveDrawdown()
        {
            double q0 = 500.0;
            Assert.Equal(500.0, DarcyGroundwater.PumpCurveRateM3PerH(q0, 0.0, 250.0), 9);
            Assert.Equal(0.0, DarcyGroundwater.PumpCurveRateM3PerH(q0, 300.0, 250.0), 9);
            Assert.Equal(375.0, DarcyGroundwater.PumpCurveRateM3PerH(q0, 125.0, 250.0), 6);

            var terrain = PitTerrain();
            var water = Water(2, pumpCapacityM3PerH: 8000.0);
            water.WaterTableDepthM = 15.0;
            water.Wells[0].StartDay = 0; water.Wells[0].X = 420; water.Wells[0].Y = 500;
            water.Wells[1].StartDay = 100; water.Wells[1].X = 580; water.Wells[1].Y = 500;

            var tRes = DarcyGroundwater.SolveTransientForTerrain(terrain, water, new DarcyTransientOptions {
                TotalDays = 200, TimeSteps = 4, TargetTets = 800, DomainGridN = 10
            });
            Assert.True(tRes.Ok);
            Assert.False(tRes.Certified);
            Assert.True(tRes.Synthetic);
            Assert.Contains("NON-CERTIFIED", tRes.Disclaimer);
            Assert.True(tRes.Converged);
            Assert.Equal(4, tRes.Steps.Count);
            Assert.True(tRes.Steps[^1].TotalWellSinkM3PerDay > tRes.Steps[0].TotalWellSinkM3PerDay);
            Assert.True(tRes.Steps[^1].MaxDrawdownM >= tRes.Steps[0].MaxDrawdownM);
            Assert.NotEmpty(tRes.WaterTableSurface.Indices);
        }

        [Fact]
        public void DarcyTransient_1DDiffusionDecay_MatchesAnalyticTimeScale()
        {
            const int nx = 20;
            double L = 100.0, W = 10.0, H = 10.0, K = 1e-3, Ss = 1e-4;
            var mesh = BuildColumnTetMesh(nx, 1, 1, L, W, H);
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            var midNodes = new List<int>();
            var hInit = new double[mesh.Vertices.Count];
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                double x = mesh.Vertices[i].x;
                hInit[i] = Math.Sin(Math.PI * x / L);
                if (x < 1e-9 || x > L - 1e-9) {
                    dirNodes.Add(i);
                    dirHead.Add(0.0);
                    hInit[i] = 0.0;
                } else if (Math.Abs(x - 0.5 * L) < 1e-6) {
                    midNodes.Add(i);
                }
            }

            double tau = (L * L) / (Math.PI * Math.PI * (K / Ss));
            double dt = 25.0;
            int steps = 4;
            double[][] hist1 = DarcyGroundwater.SolveTransientDarcy(mesh, tetK, Ss, hInit, dirNodes, dirHead,
                null, null, null, dt, steps, 1, 0.05, out _, out _, out bool conv1, out int degen1);
            Assert.NotNull(hist1);
            Assert.True(conv1);
            Assert.Equal(0, degen1);

            double mid1 = midNodes.Average(v => hist1[steps - 1][v]);
            double rDiscrete = 1.0 / (1.0 + dt / tau);
            double expectedMid1 = Math.Pow(rDiscrete, steps);
            Assert.InRange(Math.Abs(mid1 - expectedMid1), 0.0, 0.03);

            double[][] hist2 = DarcyGroundwater.SolveTransientDarcy(mesh, tetK, 2.0 * Ss, hInit, dirNodes, dirHead,
                null, null, null, dt, steps, 1, 0.05, out _, out _, out bool conv2, out _);
            Assert.NotNull(hist2);
            Assert.True(conv2);
            double mid2 = midNodes.Average(v => hist2[steps - 1][v]);
            double expectedMid2 = Math.Pow(1.0 / (1.0 + dt / (2.0 * tau)), steps);
            Assert.InRange(Math.Abs(mid2 - expectedMid2), 0.0, 0.03);
            Assert.True(mid2 > mid1 + 0.10, $"Expected slower decay with 2*Ss: mid2={mid2}, mid1={mid1}");
        }

        [Fact]
        public void DarcyTransient_SilentFailurePaths_ReturnNullOnFailedCholesky_AndCountDegenerateTets()
        {
            double L = 40.0, W = 20.0, H = 20.0;
            var mesh = BuildColumnTetMesh(2, 1, 1, L, W, H);
            var hInit = Enumerable.Repeat(10.0, mesh.Vertices.Count).ToArray();
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                if (mesh.Vertices[i].x < 1e-9) { dirNodes.Add(i); dirHead.Add(10.0); }
                else if (mesh.Vertices[i].x > L - 1e-9) { dirNodes.Add(i); dirHead.Add(0.0); }
            }

            mesh.Tets.Add(new Index4i(0, 1, 2, 0));
            var tetK = Enumerable.Repeat(1e-4, mesh.Tets.Count).ToArray();
            var diag1 = new List<string>();
            double[][] okHist = DarcyGroundwater.SolveTransientDarcy(mesh, tetK, 1e-4, hInit, dirNodes, dirHead,
                null, null, null, 86400.0, 2, 1, 0.05, out _, out _, out bool okConv, out int degenCount, diag1);
            Assert.NotNull(okHist);
            Assert.True(okConv);
            Assert.Equal(1, degenCount);
            Assert.Contains(diag1, d => d.Contains("degenerate", StringComparison.OrdinalIgnoreCase));

            mesh.Vertices.Add(new Vector3d(999.0, 0.0, 0.0));
            var hInitSing = Enumerable.Repeat(10.0, mesh.Vertices.Count).ToArray();
            var diag2 = new List<string>();
            double[][] badHist = DarcyGroundwater.SolveTransientDarcy(mesh, tetK, 1e-4, hInitSing, dirNodes, dirHead,
                null, null, null, 86400.0, 2, 1, 0.05, out _, out _, out bool badConv, out _, diag2);
            Assert.Null(badHist);
            Assert.False(badConv);
            Assert.Contains(diag2, d => d.Contains("Factorize failed", StringComparison.OrdinalIgnoreCase));
        }

        [Fact]
        public void DarcyTransient_SimilarityAll_ReuseAndDeterminism()
        {
            var terrain = PitTerrain();
            var water = Water(1, pumpCapacityM3PerH: 4000.0);
            var opts = new DarcyTransientOptions { TotalDays = 60, TimeSteps = 3, TargetTets = 700, DomainGridN = 10 };
            var r1 = DarcyGroundwater.SolveTransientForTerrain(terrain, water, opts);
            var r2 = DarcyGroundwater.SolveTransientForTerrain(terrain, water, opts);
            Assert.True(r1.Ok);
            Assert.False(r1.Certified);
            Assert.True(r1.Synthetic);
            Assert.Contains("NON-CERTIFIED", r1.Disclaimer);
            Assert.Equal(r1.Steps.Count, r2.Steps.Count);
            Assert.Equal(r1.FinalPitWaterLevelZ, r2.FinalPitWaterLevelZ);
            Assert.Equal(r1.FinalHeadM, r2.FinalHeadM);

            double L = 60.0, W = 20.0, H = 20.0, K = 1e-3, Ss = 1e-4;
            var baseMesh = BuildColumnTetMesh(6, 2, 2, L, W, H);
            var tetK = Enumerable.Repeat(K, baseMesh.Tets.Count).ToArray();
            var dirNodes = new List<int>();
            var dirHead = new List<double>();
            var hInit = new double[baseMesh.Vertices.Count];
            for (int i = 0; i < baseMesh.Vertices.Count; ++i) {
                double x = baseMesh.Vertices[i].x;
                hInit[i] = Math.Sin(Math.PI * x / L);
                if (x < 1e-9 || x > L - 1e-9) { dirNodes.Add(i); dirHead.Add(0.0); hInit[i] = 0.0; }
            }
            double[][] refHist = DarcyGroundwater.SolveTransientDarcy(baseMesh, tetK, Ss, hInit, dirNodes, dirHead,
                null, null, null, 20.0, 3, 1, 0.05, out _, out _, out bool refConv, out _);
            Assert.True(refConv);

            foreach (var s in Similarity.All()) {
                var tm = new TetMesh3();
                foreach (Vector3d v in baseMesh.Vertices) tm.Vertices.Add(s.Apply(v));
                foreach (Index4i t in baseMesh.Tets) tm.Tets.Add(t);
                double ssScaled = Ss / (s.Scale * s.Scale);
                double[][] simHist = DarcyGroundwater.SolveTransientDarcy(tm, tetK, ssScaled, hInit, dirNodes, dirHead,
                    null, null, null, 20.0, 3, 1, 0.05, out _, out _, out bool simConv, out _);
                Assert.True(simConv, s.Name);
                double tol = s.IsExact ? 1e-12 : 1e-6;
                for (int step = 0; step < refHist.Length; ++step)
                    for (int i = 0; i < refHist[step].Length; ++i)
                        Assert.True(Math.Abs(refHist[step][i] - simHist[step][i]) <= tol, $"{s.Name} step {step} node {i}");
            }
        }

        [Fact]
        public void SlopeStability3D_DryPlanarCohesionlessSlope_MatchesAnalyticTanPhiOverTanBeta()
        {
            double phiDeg = 32.0, betaDeg = 20.0;
            double tanBeta = Math.Tan(betaDeg * Math.PI / 180.0);
            double expectedFs = Math.Tan(phiDeg * Math.PI / 180.0) / tanBeta;

            var r = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 100.0, 60.0, 12, 8,
                (x, y) => 80.0 - x * tanBeta,
                (x, y) => 60.0 - x * tanBeta,
                slideAzimuthRad: 0.0,
                (_, _, _) => (20.0, 0.0, phiDeg),
                (_, _, _) => 0.0,
                DesignSituation.Permanent_BS_P);

            Assert.True(r.ActiveColumns > 0);
            Assert.True(r.BishopConverged && r.JanbuConverged);
            Assert.False(r.FsClamped);
            Assert.False(r.ZeroDrivingForce);
            Assert.Equal(expectedFs, r.HovlandFs, 5);
            Assert.Equal(expectedFs, r.BishopFs, 5);
            Assert.Equal(expectedFs, r.JanbuFs, 5);
            Assert.Equal(1.25 / expectedFs, r.Geo3Utilization, 4);
            Assert.Contains("NON-CERTIFIED", r.Disclaimer, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void SlopeStability3D_CoupledDarcyPumping_RaisesSafetyFactor()
        {
            var terrain = PitTerrain();
            var withWells = Water(2, pumpCapacityM3PerH: 8000.0);
            withWells.WaterTableDepthM = 15.0;
            withWells.Wells[0].X = 420; withWells.Wells[0].Y = 500; withWells.Wells[0].QM3PerH = 600;
            withWells.Wells[1].X = 580; withWells.Wells[1].Y = 500; withWells.Wells[1].QM3PerH = 600;

            var darcy = DarcyGroundwater.SolveDarcyForTerrain(terrain, withWells, new DarcyOptions { TargetTets = 800, DomainGridN = 10 });
            var slope = SlopeStability3D.EvaluateCriticalSlopeForTerrain(terrain, withWells, darcy, DesignSituation.Transient_BS_T);

            Assert.False(slope.Certified);
            Assert.True(slope.Synthetic);
            Assert.Contains("NON-CERTIFIED", slope.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("NON-CERTIFIED", slope.PumpedFemSsr.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.True(slope.PumpedLem.ActiveColumns > 0);
            Assert.True(slope.PumpedLem.BishopFs > slope.UnpumpedLem.BishopFs);
            Assert.True(slope.DeltaFsFromPumping > 0.0);
            Assert.True(slope.PumpedLem.MeanPorePressureKPa < slope.UnpumpedLem.MeanPorePressureKPa);
            Assert.True(slope.PumpedFemSsr.Ok && slope.UnpumpedFemSsr.Ok);
            Assert.NotEmpty(slope.SlipSurfaceMesh.Indices);
        }

        [Fact]
        public void SlopeStability3D_FemSsr_ConvergesAndDropsWithHigherPorePressure()
        {
            var mesh = BuildColumnTetMesh(4, 2, 3, 80.0, 40.0, 40.0);
            var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 18.0, 28.0, 50_000.0, 0.30), mesh.Tets.Count).ToList();
            var dryU = new double[mesh.Vertices.Count];
            var wetU = Enumerable.Repeat(220.0, mesh.Vertices.Count).ToArray();

            var ssrDry = SlopeStability3D.EvaluateFemSsr(mesh, props, dryU);
            var ssrWet = SlopeStability3D.EvaluateFemSsr(mesh, props, wetU);

            Assert.True(ssrDry.Ok && ssrWet.Ok);
            Assert.True(ssrDry.Converged && ssrWet.Converged);
            Assert.True(ssrDry.StrengthReductionFactor > ssrWet.StrengthReductionFactor);
            Assert.True(ssrWet.MaxDisplacementM >= 0.0 && double.IsFinite(ssrWet.StrengthReductionFactor));
        }

        [Fact]
        public void SlopeStability3D_EvaluateSlopeAtPoint_ReturnsFiniteNonCertifiedReport()
        {
            var terrain = PitTerrain();
            var water = Water(2, pumpCapacityM3PerH: 8000.0);
            water.WaterTableDepthM = 15.0;
            water.Wells[0].X = 420; water.Wells[0].Y = 500;
            water.Wells[1].X = 580; water.Wells[1].Y = 500;

            var darcy = DarcyGroundwater.SolveDarcyForTerrain(terrain, water, new DarcyOptions { TargetTets = 240, DomainGridN = 6 });
            var slope = SlopeStability3D.EvaluateSlopeAtPoint(terrain, water, darcy, 360.0, 500.0, DesignSituation.Transient_BS_T);

            Assert.False(slope.Certified);
            Assert.True(slope.Synthetic);
            Assert.Contains("NON-CERTIFIED", slope.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.True(slope.PumpedLem.ActiveColumns > 0);
            Assert.True(double.IsFinite(slope.PumpedLem.BishopFs) && slope.PumpedLem.BishopFs > 0.0);
            Assert.True(double.IsFinite(slope.UnpumpedLem.BishopFs) && slope.UnpumpedLem.BishopFs > 0.0);
            Assert.True(slope.PumpedFemSsr.Ok && slope.PumpedFemSsr.Converged);
            Assert.NotEmpty(slope.SlipSurfaceMesh.Indices);
            Assert.Contains(slope.Diagnostics, d => d.Contains("Point inspection", StringComparison.OrdinalIgnoreCase));
        }

        // Janbu (1973) f0 = 1 + b1 (d/L - 1.4 (d/L)^2), b1 = 0.69 (c only), 0.31 (c-phi), 0.15 (phi only); Abramson et al., Slope Stability and Stabilization Methods.
        // The published chart anchors are the formula values; no worked example with a full slope (and its Fs) was found that could be reproduced here.
        static List<(double s, double zb)> ParabolicBase(double len, double depth, int n, double rotationRad = 0.0)
        {
            var pts = new List<(double, double)>();
            for (int i = 0; i <= n; ++i) {
                double t = (double)i / n, s = t * len, z = -4.0 * depth * t * (1.0 - t);
                pts.Add((s * Math.Cos(rotationRad) - z * Math.Sin(rotationRad), s * Math.Sin(rotationRad) + z * Math.Cos(rotationRad)));
            }
            return pts;
        }

        [Theory]
        [InlineData(100.0, 0.0, 1.0)]       // c only: resistance has no friction part
        [InlineData(50.0, 50.0, 0.31)]      // c-phi
        [InlineData(0.0, 100.0, 0.15)]      // phi only
        public void JanbuF0_FollowsThePublishedFormulaForEachSoilType(double cohesive, double frictional, double b1Marker)
        {
            double b1 = cohesive > 0 && frictional == 0 ? 0.69 : b1Marker;
            // base on a parabola 10 m deep over a 100 m chord: d/L = 0.1 exactly (the parabola's largest distance from its chord is its sagitta)
            double f0 = SlopeStability3D.JanbuF0(ParabolicBase(100.0, 10.0, 200), cohesive, frictional, out double dOverL);
            Assert.Equal(0.1, dOverL, 9);
            Assert.Equal(1.0 + b1 * (0.1 - 1.4 * 0.01), f0, 9);
            // the same slide rotated in its plane gives the same d/L and f0
            double f0r = SlopeStability3D.JanbuF0(ParabolicBase(100.0, 10.0, 200, 0.12), cohesive, frictional, out double dOverLr);
            Assert.Equal(dOverL, dOverLr, 9);
            Assert.Equal(f0, f0r, 9);
        }

        [Fact]
        public void JanbuF0_IsOneWithoutAChord_AndFlatOrPlanarBasesHaveNoDepth()
        {
            Assert.Equal(1.0, SlopeStability3D.JanbuF0(null, 1, 1, out _));
            Assert.Equal(1.0, SlopeStability3D.JanbuF0(new List<(double, double)> { (3.0, 1.0) }, 1, 1, out _));
            Assert.Equal(1.0, SlopeStability3D.JanbuF0(new List<(double, double)> { (3.0, 1.0), (3.0, 5.0) }, 1, 1, out double d0));   // no extent along the slide
            Assert.Equal(0.0, d0);
            double f0 = SlopeStability3D.JanbuF0(new List<(double, double)> { (0.0, 0.0), (10.0, -4.0), (20.0, -8.0) }, 1, 1, out double dl);
            Assert.Equal(1.0, f0, 12); Assert.Equal(0.0, dl, 12);
            // a base with no resistance at all still gets the c-phi value (no division by zero)
            Assert.Equal(1.0 + 0.31 * (0.1 - 0.014), SlopeStability3D.JanbuF0(ParabolicBase(100.0, 10.0, 20), 0.0, 0.0, out _), 9);
        }

        [Fact]
        public void SlopeStability3D_Janbu_AppliesF0ToTheSimplifiedResult_AndExposesTheParts()
        {
            // concave (bowl) slip base along x: 100 m long over 12 m depth
            Func<double, double> bowl = x => 40.0 - 0.12 * x - 4.0 * 12.0 * (x / 100.0) * (1.0 - x / 100.0);   // tilted so the driving force is not zero (a symmetric bowl has none now that passive-toe columns count)
            var r = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 100.0, 40.0, 25, 4,
                (x, y) => 60.0 + 0.0 * x, (x, y) => bowl(x), 0.0,
                (_, _, _) => (20.0, 25.0, 25.0), (_, _, _) => 0.0, DesignSituation.Transient_BS_T);
            Assert.True(r.JanbuConverged);
            Assert.True(r.JanbuDepthToLength > 0.0);
            Assert.True(r.JanbuF0 > 1.0 && r.JanbuF0 < 1.35);
            Assert.Equal(r.JanbuFsUncorrected * r.JanbuF0, r.JanbuFs, 9);
            Assert.False(r.FsClamped);
        }

        [Fact]
        public void SlopeStability3D_Hovland_CohesionActsOnTheSlopedBaseArea()
        {
            // planar base at beta, phi = 0, dry: Fs = c / (cos(beta) * gamma * h * sin(beta)) (base area = plan area / cos(beta); W = gamma * h * plan area)
            double beta = 20.0 * Math.PI / 180.0, tanB = Math.Tan(beta), c = 30.0, gamma = 20.0, h = 20.0;
            var r = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 100.0, 60.0, 20, 12,
                (x, _) => 80.0 - x * tanB, (x, _) => 60.0 - x * tanB, 0.0,
                (_, _, _) => (gamma, c, 0.0), (_, _, _) => 0.0, DesignSituation.Permanent_BS_P);
            double expected = c / (Math.Cos(beta) * gamma * h * Math.Sin(beta));
            Assert.Equal(expected, r.HovlandFs, 6);
        }

        [Fact]
        public void JanbuF0_ChordEndsAreTheFirstLowestAndFirstHighestS_OnTies()
        {
            // two base points at the highest s: the first one in the list ends the chord (deterministic rule); the other has a distance from it
            var pts = new List<(double, double)> { (0.0, 0.0), (10.0, -5.0), (10.0, 3.0), (5.0, -4.0) };
            SlopeStability3D.JanbuF0(pts, 1, 1, out double dl);
            var swapped = new List<(double, double)> { (0.0, 0.0), (10.0, 3.0), (10.0, -5.0), (5.0, -4.0) };
            SlopeStability3D.JanbuF0(swapped, 1, 1, out double dl2);
            // chord (0,0)-(10,-5), L^2 = 125; the farthest point (10,3) is 80 / L away: d / L = 80 / 125; swapped: chord (0,0)-(10,3), L^2 = 109, point (10,-5): 80 / L
            Assert.Equal(80.0 / 125.0, dl, 12);
            Assert.Equal(80.0 / 109.0, dl2, 12);
        }

        [Fact]
        public void Reports_CarryTheNonCertifiedLabel()
        {
            Assert.Contains("NON-CERTIFIED", new DarcyResult().Disclaimer);
            Assert.Contains("NON-CERTIFIED", new DarcyTransientResult().Disclaimer);
            Assert.Contains("NON-CERTIFIED", new SlopeColumnMethodResult().Disclaimer);
            Assert.Contains("NON-CERTIFIED", new SlopeStabilityReport().Disclaimer);
            Assert.Contains("NON-CERTIFIED", new MineLifecycleReport().Disclaimer);
            Assert.Contains("toy", new MineLifecycleReport().SubsidenceDisclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("NON-CERTIFIED", new CoupledScheduleReport().Disclaimer);
            Assert.Contains("NON-CERTIFIED", new PlanComparisonReport().Disclaimer);
        }

        [Fact]
        public void Slope_BishopWithCohesion_MatchesAnalyticFixedPoint()
        {
            double gamma = 20.0, H = 20.0, c = 35.0, phiDeg = 25.0, betaDeg = 25.0;
            double beta = betaDeg * Math.PI / 180.0;
            double sinB = Math.Sin(beta), cosB = Math.Cos(beta), tanB = Math.Tan(beta);
            double tanPhi = Math.Tan(phiDeg * Math.PI / 180.0);

            var rCohesive = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 100.0, 60.0, 10, 6,
                (x, y) => 80.0 - x * tanB,
                (x, y) => 80.0 - H - x * tanB,
                slideAzimuthRad: 0.0,
                (_, _, _) => (gamma, c, phiDeg),
                (_, _, _) => 0.0,
                DesignSituation.Permanent_BS_P);

            var rZeroCohesion = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 100.0, 60.0, 10, 6,
                (x, y) => 80.0 - x * tanB,
                (x, y) => 80.0 - H - x * tanB,
                slideAzimuthRad: 0.0,
                (_, _, _) => (gamma, 0.0, phiDeg),
                (_, _, _) => 0.0,
                DesignSituation.Permanent_BS_P);

            // Analytic solution of F_b = (c + gamma*H*tanPhi) / (gamma*H*sinB * (cosB + sinB*tanPhi/F_b))
            double R = (c + gamma * H * tanPhi) / (gamma * H * sinB);
            double expectedBishop = (R - sinB * tanPhi) / cosB;
            Assert.True(rCohesive.BishopConverged);
            Assert.True(rCohesive.JanbuConverged);
            Assert.Equal(expectedBishop, rCohesive.BishopFs, 4);
            Assert.True(rCohesive.BishopFs > rZeroCohesion.BishopFs + 0.15,
                $"Cohesion must increase Fs: coh={rCohesive.BishopFs}, zeroC={rZeroCohesion.BishopFs}");
        }

        [Fact]
        public void Slope_PartialFactors_BS_P_BS_T_BS_A_AndStrictSituationParse()
        {
            Assert.Equal(1.25, SlopeStability3D.PartialSafetyFactor(DesignSituation.Permanent_BS_P), 12);
            Assert.Equal(1.15, SlopeStability3D.PartialSafetyFactor(DesignSituation.Transient_BS_T), 12);
            Assert.Equal(1.10, SlopeStability3D.PartialSafetyFactor(DesignSituation.Accidental_BS_A), 12);

            double tanB = Math.Tan(20.0 * Math.PI / 180.0);
            SlopeColumnMethodResult Eval(DesignSituation sit) => SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 80.0, 40.0, 8, 4,
                (x, y) => 70.0 - x * tanB,
                (x, y) => 55.0 - x * tanB,
                0.0, (_, _, _) => (20.0, 10.0, 28.0), (_, _, _) => 0.0, sit);

            var rP = Eval(DesignSituation.Permanent_BS_P);
            var rT = Eval(DesignSituation.Transient_BS_T);
            var rA = Eval(DesignSituation.Accidental_BS_A);
            Assert.Equal(rP.BishopFs, rT.BishopFs, 9);
            Assert.Equal(1.25 / rP.BishopFs, rP.Geo3Utilization, 9);
            Assert.Equal(1.15 / rT.BishopFs, rT.Geo3Utilization, 9);
            Assert.Equal(1.10 / rA.BishopFs, rA.Geo3Utilization, 9);
            Assert.True(rP.Geo3Utilization > rT.Geo3Utilization && rT.Geo3Utilization > rA.Geo3Utilization);

            Assert.True(SlopeStability3D.TryParseDesignSituation("BS-P", out var sP) && sP == DesignSituation.Permanent_BS_P);
            Assert.True(SlopeStability3D.TryParseDesignSituation("Transient_BS_T", out var sT) && sT == DesignSituation.Transient_BS_T);
            Assert.True(SlopeStability3D.TryParseDesignSituation("bs_a", out var sA) && sA == DesignSituation.Accidental_BS_A);
            Assert.False(SlopeStability3D.TryParseDesignSituation("P-invalid", out _));
            Assert.False(SlopeStability3D.TryParseDesignSituation("A-foo", out _));
            Assert.False(SlopeStability3D.TryParseDesignSituation("0", out _));
            Assert.False(SlopeStability3D.TryParseDesignSituation("", out _));
        }

        [Fact]
        public void Slope_SilentPaths_ExposeConvergenceClampZeroDrivingAndDegenerateTets()
        {
            // Horizontal slip base -> zero driving force -> flagged ZeroDrivingForce & FsClamped
            var flat = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 50.0, 30.0, 5, 3,
                (_, _) => 80.0, (_, _) => 60.0, 0.0,
                (_, _, _) => (20.0, 15.0, 30.0), (_, _, _) => 0.0,
                DesignSituation.Transient_BS_T);
            Assert.True(flat.ZeroDrivingForce);
            Assert.True(flat.FsClamped);
            Assert.Equal(99.0, flat.BishopFs, 9);
            Assert.False(flat.BishopConverged);

            // Ultra-weak steep slope -> lower clamp [0.05] flagged FsClamped
            double tan45 = 1.0;
            var weak = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 50.0, 30.0, 5, 3,
                (x, _) => 90.0 - x * tan45, (x, _) => 75.0 - x * tan45, 0.0,
                (_, _, _) => (22.0, 0.0, 0.5), (_, _, _) => 0.0,
                DesignSituation.Transient_BS_T);
            Assert.True(weak.FsClamped);
            Assert.Equal(0.05, weak.HovlandFs, 9);

            // FEM SSR with 1 coplanar degenerate tet must count it explicitly instead of silently ignoring
            var mesh = BuildColumnTetMesh(3, 2, 2, 60.0, 30.0, 30.0);
            mesh.Tets.Add(new Index4i(0, 1, 2, 0));
            var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 18.0, 28.0, 50_000.0, 0.30), mesh.Tets.Count).ToList();
            var ssrDegen = SlopeStability3D.EvaluateFemSsr(mesh, props, new double[mesh.Vertices.Count]);
            Assert.True(ssrDegen.Ok);
            Assert.Equal(1, ssrDegen.DegenerateTetCount);

            // FEM SSR with disconnected free vertex -> Cholesky failure sets FactorizationFailed & Ok=false (no silent fallback)
            mesh.Vertices.Add(new Vector3d(30.0, 15.0, 29.0));
            var ssrFail = SlopeStability3D.EvaluateFemSsr(mesh, props, new double[mesh.Vertices.Count]);
            Assert.False(ssrFail.Ok);
            Assert.True(ssrFail.FactorizationFailed);
            Assert.False(ssrFail.Converged);
            Assert.True(double.IsNaN(ssrFail.StrengthReductionFactor));
            Assert.False(string.IsNullOrWhiteSpace(ssrFail.Error));
        }

        [Fact]
        public void Slope_SimilarityAll_ReuseAndDeterminism()
        {
            // Determinism & reuse on EvaluateCriticalSlopeForTerrain
            var terrain = PitTerrain();
            var water = Water(2, pumpCapacityM3PerH: 6000.0);
            var darcy = DarcyGroundwater.SolveDarcyForTerrain(terrain, water, new DarcyOptions { TargetTets = 700, DomainGridN = 10 });
            var s1 = SlopeStability3D.EvaluateCriticalSlopeForTerrain(terrain, water, darcy, DesignSituation.Transient_BS_T);
            var s2 = SlopeStability3D.EvaluateCriticalSlopeForTerrain(terrain, water, darcy, DesignSituation.Transient_BS_T);
            Assert.Equal(s1.PumpedLem.BishopFs, s2.PumpedLem.BishopFs);
            Assert.Equal(s1.PumpedLem.JanbuFs, s2.PumpedLem.JanbuFs);
            Assert.Equal(s1.PumpedFemSsr.StrengthReductionFactor, s2.PumpedFemSsr.StrengthReductionFactor);

            // LEM horizontal similarity + uniform scale invariance (c' = scale * c keeps dimensionless c/(gamma*H) fixed)
            double tanB = Math.Tan(20.0 * Math.PI / 180.0);
            var refLem = SlopeStability3D.EvaluateColumns3D(
                0.0, 0.0, 80.0, 60.0, 8, 6,
                (x, _) => 70.0 - x * tanB, (x, _) => 50.0 - x * tanB, 0.0,
                (_, _, _) => (20.0, 25.0, 28.0), (_, _, _) => 0.0, DesignSituation.Transient_BS_T);

            foreach (double az in new[] { 0.0, 0.5 * Math.PI, Math.PI, 1.5 * Math.PI }) {
                foreach (double scale in new[] { 0.5, 2.5 }) {
                    double dxOff = 120.0, dyOff = -85.0, dzOff = 40.0;
                    double cA = Math.Cos(az), sA = Math.Sin(az);
                    double S0(double X, double Y) {
                        double lx = ((X - dxOff) * cA + (Y - dyOff) * sA) / scale;
                        return dzOff + scale * (70.0 - lx * tanB);
                    }
                    double B0(double X, double Y) {
                        double lx = ((X - dxOff) * cA + (Y - dyOff) * sA) / scale;
                        return dzOff + scale * (50.0 - lx * tanB);
                    }
                    // Bounding box containing the rotated [0,80]x[0,60] patch under scale
                    double span = 120.0 * scale;
                    var simLem = SlopeStability3D.EvaluateColumns3D(
                        dxOff - span, dyOff - span, dxOff + span, dyOff + span, 24, 24,
                        S0, B0, az,
                        (_, _, _) => (20.0, 25.0 * scale, 28.0), (_, _, _) => 0.0, DesignSituation.Transient_BS_T);
                    Assert.Equal(refLem.BishopFs, simLem.BishopFs, 4);
                    Assert.Equal(refLem.JanbuFs, simLem.JanbuFs, 4);
                    Assert.Equal(refLem.HovlandFs, simLem.HovlandFs, 4);
                }
            }

            // FEM SSR Similarity.All() for vertical-preserving similarity transforms
            var baseMesh = BuildColumnTetMesh(3, 2, 2, 60.0, 30.0, 30.0);
            var refProps = Enumerable.Repeat(new GeotechLayerProps(20.0, 18.0, 28.0, 50_000.0, 0.30), baseMesh.Tets.Count).ToList();
            var refSsr = SlopeStability3D.EvaluateFemSsr(baseMesh, refProps, new double[baseMesh.Vertices.Count]);
            Assert.True(refSsr.Ok);

            foreach (var sim in Similarity.All()) {
                Vector3d zDir = (sim.Apply(Vector3d.AxisZ) - sim.Apply(Vector3d.Zero)) / sim.Scale;
                if (Math.Abs(zDir.z - 1.0) > 1e-6) continue; // FEM gravity is fixed along -Z
                var tm = new TetMesh3();
                foreach (Vector3d v in baseMesh.Vertices) tm.Vertices.Add(sim.Apply(v));
                foreach (Index4i t in baseMesh.Tets) tm.Tets.Add(t);
                var scaledProps = Enumerable.Repeat(
                    new GeotechLayerProps(20.0, 18.0 * sim.Scale, 28.0, 50_000.0 * sim.Scale, 0.30), tm.Tets.Count).ToList();
                var simSsr = SlopeStability3D.EvaluateFemSsr(tm, scaledProps, new double[tm.Vertices.Count]);
                Assert.True(simSsr.Ok, sim.Name);
                Assert.Equal(refSsr.StrengthReductionFactor, simSsr.StrengthReductionFactor, sim.IsExact ? 12 : 6);
            }
        }

        [Fact]
        public void SlopeStability3D_RotationalSlip_IncludesPassiveToeResistance()
        {
            // Bench slope descending along +X from z=100 m (x<=45) to z=70 m (x>=85) with a rotational ellipsoid slip bowl
            // whose upslope scarp has tanA > 0 and downslope passive toe rises with tanA < 0.
            double TopZ(double x, double y) => x <= 45.0 ? 100.0 : (x >= 85.0 ? 70.0 : 100.0 - 30.0 * (x - 45.0) / 40.0);
            double cx = 68.0, cy = 50.0, cz = 112.0, rx = 50.0, ry = 50.0, rz = 46.0;
            double SlipZ(double x, double y)
            {
                double dx = (x - cx) / rx, dy = (y - cy) / ry;
                double r2 = dx * dx + dy * dy;
                return r2 >= 1.0 ? 500.0 : cz - rz * Math.Sqrt(1.0 - r2);
            }

            // Use EvaluateColumns3D with azimuthal grid where downslope toe columns have tanA < 0
            var lem = SlopeStability3D.EvaluateColumns3D(
                cx - rx, cy - ry, cx + rx, cy + ry, 20, 20,
                TopZ, SlipZ, 0.0,
                (_, _, _) => (19.0, 12.0, 31.0),
                (_, _, _) => 0.0,
                DesignSituation.Transient_BS_T);

            Assert.True(lem.ActiveColumns > 50);
            Assert.False(lem.ZeroDrivingForce);
            Assert.False(lem.FsClamped);
            Assert.True(lem.BishopConverged);
            // With passive toe resistance included, dry 37 deg stepped bench with phi=31 deg and c=12 kPa yields plausible Fs > 1.0
            Assert.InRange(lem.BishopFs, 1.0, 5.0);
        }

        [Fact]
        public void SlopeStability3D_EvaluateCriticalSlopeForTerrain_PopulatesDiagnosticsAndActiveOnlySlipMesh()
        {
            var terrain = PitTerrain();
            var report = SlopeStability3D.EvaluateCriticalSlopeForTerrain(terrain, Water(0), null, DesignSituation.Transient_BS_T);

            Assert.InRange(report.CenterX, 0.0, terrain.WidthMetres);
            Assert.InRange(report.CenterY, 0.0, terrain.HeightMetres);
            Assert.True(report.LocalSlopeDeg > 0.0, $"Expected positive local slope, got {report.LocalSlopeDeg}");
            Assert.False(string.IsNullOrWhiteSpace(report.DominantLayerName));
            Assert.False(report.DarcyCoupled);
            Assert.NotNull(report.SlipSurfaceMesh);
            Assert.NotEmpty(report.SlipSurfaceMesh.Indices);

            // Verify every vertex referenced by SlipSurfaceMesh stays at/below local terrain + 0.05 m tolerance
            // and check the color bucket reflects BishopFs (red < 1.0, amber [1.0, 1.3), green >= 1.3).
            var seen = new HashSet<uint>();
            foreach (uint vi in report.SlipSurfaceMesh.Indices) {
                if (!seen.Add(vi)) continue;
                var p = report.SlipSurfaceMesh.Positions[vi];
                double zt = terrain.SampleHeight(Math.Clamp((double)p.X, 0.0, terrain.WidthMetres - 1.0),
                                                 Math.Clamp((double)p.Y, 0.0, terrain.HeightMetres - 1.0));
                Assert.True(p.Z <= zt + 0.05, $"Slip surface vertex ({p.X},{p.Y},{p.Z}) protruded above terrain z={zt}");

                var c = report.SlipSurfaceMesh.Colors[vi];
                if (report.PumpedLem.BishopFs >= 1.30)
                    Assert.True(c.Y > c.X && c.Y > c.Z, $"Expected green color for Fs={report.PumpedLem.BishopFs:F2}, got ({c.X:F2},{c.Y:F2},{c.Z:F2})");
                else if (report.PumpedLem.BishopFs >= 1.00)
                    Assert.True(c.X >= 0.8f && c.Y >= 0.5f, $"Expected amber color for Fs={report.PumpedLem.BishopFs:F2}, got ({c.X:F2},{c.Y:F2},{c.Z:F2})");
                else
                    Assert.True(c.X > c.Y && c.X > c.Z, $"Expected red color for Fs={report.PumpedLem.BishopFs:F2}, got ({c.X:F2},{c.Y:F2},{c.Z:F2})");
            }
        }
    }
}
