using System;
using System.Linq;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Water management of the lignite demo (docs/design/MINE_WATER_MANAGEMENT.md): well function, Theis drawdown, pit balance, energy, determinism, plan JSON </summary>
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
            var strong = PlanEvaluator.Evaluate(PitTerrain(), Plan(Water(0, 12000.0))).Water;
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
    }
}
