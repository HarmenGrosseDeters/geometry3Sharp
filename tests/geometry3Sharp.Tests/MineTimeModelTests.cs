using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Time model of the lignite demo: canaries with known results, accounting identity, determinism, statistics, wiring into the excavator. </summary>
    public class MineTimeModelTests
    {
        const double Day = 86400.0;

        /// <summary> no stop of any kind, no run-up, full rate: the canary of the model </summary>
        static MineTimeModelOptions Bare() => new MineTimeModelOptions {
            PerformanceFactor = 1.0, DemandFactor = 1.0, ShiftChangeMinutes = 0, ServiceHours = 0, OverhaulDays = 0,
            MtbfHours = 0, MttrHours = 0, WeatherEventsPerYear = 0, RampUpMinutes = 0, ColdStart = false
        };

        [Fact]
        public void Canary_NoStops_GivesWallTime_AndHalfRateGivesHalf()
        {
            var o = Bare();
            var tl = new MineTimeModel(o).For("a");
            double wall = 400 * Day;
            Assert.Equal(wall, tl.EffectiveSeconds(0, wall), 6);
            Assert.Equal(1.0, tl.CapacityFactorAt(12345.0));

            o.PerformanceFactor = 0.5;
            var half = new MineTimeModel(o).For("a");
            Assert.Equal(0.5 * wall, half.EffectiveSeconds(0, wall), 6);
            o.PerformanceFactor = 1.0; o.DemandFactor = 0.25;
            Assert.Equal(0.25 * wall, new MineTimeModel(o).For("a").EffectiveSeconds(0, wall), 6);
        }

        [Fact]
        public void Account_PartsAddUpToWallTime_OnAnyWindow()
        {
            var tl = new MineTimeModel(new MineTimeModelOptions { Seed = 7 }).For("Bagger_1");
            foreach (var (t0, t1) in new[] { (0.0, 400 * Day), (13.3 * Day, 15.2 * Day), (59.9 * Day, 82.1 * Day), (0.0, 1800.0), (100.0, 100.5) }) {
                var a = tl.Account(t0, t1);
                double sum = a.TotalStopSeconds + a.RampLossSeconds + a.DemandLossSeconds + a.PerformanceLossSeconds + a.EffectiveSeconds;
                Assert.Equal(a.WallSeconds, sum, 6);
                Assert.True(a.EffectiveSeconds >= 0 && a.RampLossSeconds >= 0);
            }
        }

        [Fact]
        public void Account_IsAdditiveOverSplitWindows()
        {
            var tl = new MineTimeModel(new MineTimeModelOptions { Seed = 3 }).For("x");
            double a = 0, m = 41.37 * Day, b = 200 * Day;
            var whole = tl.Account(a, b);
            var parts = tl.Account(a, m); parts.Add(tl.Account(m, b));
            Assert.Equal(whole.EffectiveSeconds, parts.EffectiveSeconds, 4);
            Assert.Equal(whole.RampLossSeconds, parts.RampLossSeconds, 4);
            for (int i = 1; i < 6; ++i) Assert.Equal(whole.StopSeconds[i], parts.StopSeconds[i], 4);
        }

        [Fact]
        public void Account_MatchesNumericIntegralOfCapacityFactor()
        {
            var tl = new MineTimeModel(new MineTimeModelOptions { Seed = 11, RampUpMinutes = 120 }).For("n");
            double t0 = 0, t1 = 20 * Day, h = 5.0, sum = 0;
            for (double t = t0 + h / 2; t < t1; t += h) sum += tl.CapacityFactorAt(t) * h;
            Assert.InRange(tl.EffectiveSeconds(t0, t1) - sum, -100.0, 100.0);   // midpoint rule at 5 s, a few seconds off over 20 days
        }

        [Fact]
        public void Ramp_LosesHalfTheRampTimePerRestart()
        {
            // only a weekly service stop, no cold start: each restart loses Ramp/2 seconds
            var o = Bare(); o.ServiceHours = 8; o.ServiceIntervalDays = 7; o.RampUpMinutes = 60;
            var tl = new MineTimeModel(o).For("r");
            double t0 = 0, t1 = 70 * Day;
            var a = tl.Account(t0, t1);
            int stops = tl.StopsIn(t0, t1).Count(s => s.reason == DowntimeReason.PlannedService);
            Assert.Equal(10, stops);
            Assert.Equal(stops * 8 * 3600.0, a.StopSeconds[(int)DowntimeReason.PlannedService], 6);
            Assert.Equal(stops * 1800.0, a.RampLossSeconds, 6);
        }

        [Fact]
        public void ColdStart_RampsFromZero()
        {
            var o = Bare(); o.ColdStart = true; o.RampUpMinutes = 60;
            var tl = new MineTimeModel(o).For("c");
            Assert.Equal(0.0, tl.CapacityFactorAt(0));
            Assert.Equal(0.5, tl.CapacityFactorAt(1800), 12);
            Assert.Equal(1.0, tl.CapacityFactorAt(7200));
            Assert.Equal(1800.0, tl.Account(0, Day).RampLossSeconds, 6);
        }

        [Fact]
        public void ShiftChange_StopsEveryShift_AndNeedsNoRampUp()
        {
            var o = Bare(); o.ShiftChangeMinutes = 30; o.ShiftHours = 8; o.RampUpMinutes = 60;
            var tl = new MineTimeModel(o).For("s");
            var a = tl.Account(Day, 11 * Day);   // 10 days = 30 shifts
            Assert.Equal(30 * 1800.0, a.StopSeconds[(int)DowntimeReason.ShiftChange], 6);
            Assert.Equal(0.0, a.RampLossSeconds, 9);
            Assert.Equal(DowntimeReason.ShiftChange, tl.ReasonAt(8 * 3600.0 + 10.0));
            Assert.Equal(DowntimeReason.None, tl.ReasonAt(8 * 3600.0 + 1801.0));
        }

        [Fact]
        public void Failures_GiveTheAvailabilityOfTheRenewalProcess()
        {
            var o = Bare(); o.MtbfHours = 100; o.MttrHours = 10;
            double expected = 100.0 / 110.0;
            double sumAvail = 0;
            for (int seed = 1; seed <= 8; ++seed) {
                o.Seed = seed;
                var a = new MineTimeModel(o).For("f").Account(0, 3000 * Day);
                sumAvail += a.Availability;
            }
            Assert.InRange(sumAvail / 8, expected * 0.98, expected * 1.02);
        }

        [Fact]
        public void Weather_IsSharedByAllMachines_AndWinterIsWetterThanSummer()
        {
            var o = Bare(); o.WeatherEventsPerYear = 60; o.WeatherMeanHours = 4; o.WeatherWinterAmplitude = 0.8; o.Seed = 5;
            var m = new MineTimeModel(o);
            var a = m.For("a"); var b = m.For("b");
            var sa = a.StopsIn(0, 3650 * Day); var sb = b.StopsIn(0, 3650 * Day);
            Assert.Equal(sa.Count, sb.Count);
            for (int i = 0; i < sa.Count; ++i) { Assert.Equal(sa[i].start, sb[i].start); Assert.Equal(sa[i].end, sb[i].end); }
            // January against July, summed over 10 years (event starts)
            int jan = 0, jul = 0;
            foreach (var s in sa) {
                double doy = (s.start / Day) % 365.0;
                if (doy < 31) ++jan; else if (doy >= 181 && doy < 212) ++jul;
            }
            Assert.True(jan > 2 * jul, $"jan {jan} jul {jul}");
            Assert.All(sa, s => Assert.InRange(s.end - s.start, 0.0, 48 * 3600.0 + 1e-6));
        }

        [Fact]
        public void Schedules_AreDeterministic_AndIndependentOfTheQueryOrder()
        {
            var o = new MineTimeModelOptions { Seed = 42 };
            var m1 = new MineTimeModel(o); var a1 = m1.For("A"); var b1 = m1.For("B");
            var m2 = new MineTimeModel(o); var a2 = m2.For("A"); var b2 = m2.For("B");
            // m1 reads far ahead first, m2 walks forward in small steps
            double far = a1.Account(0, 900 * Day).EffectiveSeconds;
            double walked = 0;
            for (double t = 0; t < 900 * Day; t += 3 * 3600.0) walked += a2.Account(t, Math.Min(900 * Day, t + 3 * 3600.0)).EffectiveSeconds;
            Assert.Equal(far, walked, 3);
            Assert.True(a1.StopsIn(0, 900 * Day).SequenceEqual(a2.StopsIn(0, 900 * Day)));
            Assert.True(b1.StopsIn(0, 900 * Day).SequenceEqual(b2.StopsIn(0, 900 * Day)));
            // another seed gives another failure history
            var c = new MineTimeModel(new MineTimeModelOptions { Seed = 43 }).For("A");
            Assert.False(a1.StopsIn(0, 900 * Day).SequenceEqual(c.StopsIn(0, 900 * Day)));
            // the machines differ from each other (own failures, staggered service)
            Assert.False(a1.StopsIn(0, 100 * Day).SequenceEqual(b1.StopsIn(0, 100 * Day)));
        }

        [Fact]
        public void StopsAreSortedAndDoNotOverlap()
        {
            var tl = new MineTimeModel(new MineTimeModelOptions { Seed = 9, MtbfHours = 20, MttrHours = 12 }).For("o");
            var s = tl.StopsIn(0, 1000 * Day);
            Assert.True(s.Count > 1000);
            for (int i = 1; i < s.Count; ++i) Assert.True(s[i].start >= s[i - 1].end - 1e-9, $"{i}: {s[i - 1]} {s[i]}");
            Assert.All(s, x => Assert.True(x.end > x.start));
        }

        [Fact]
        public void Overhaul_StopsTheMachineForItsDays_StaggeredPerMachine()
        {
            var o = Bare(); o.OverhaulDays = 21; var m = new MineTimeModel(o);
            var a = m.For("a"); var b = m.For("b");
            Assert.Equal(DowntimeReason.None, a.ReasonAt(59 * Day));
            Assert.Equal(DowntimeReason.Overhaul, a.ReasonAt(60 * Day + 1));
            Assert.Equal(DowntimeReason.Overhaul, a.ReasonAt(80 * Day));
            Assert.Equal(DowntimeReason.None, a.ReasonAt(82 * Day));
            Assert.Equal(DowntimeReason.None, b.ReasonAt(70 * Day));
            Assert.Equal(DowntimeReason.Overhaul, b.ReasonAt(100 * Day));
            Assert.Equal(21 * Day, a.Account(0, 365 * Day).StopSeconds[(int)DowntimeReason.Overhaul], 6);
        }

        [Fact]
        public void OverlappingStops_AreAttributedByPriority_NotCountedTwice()
        {
            var o = Bare(); o.OverhaulDays = 21; o.ServiceHours = 8; o.ServiceIntervalDays = 7; o.ShiftChangeMinutes = 20;
            var a = new MineTimeModel(o).For("p").Account(0, 365 * Day);
            Assert.Equal(21 * Day, a.StopSeconds[(int)DowntimeReason.Overhaul], 6);
            Assert.True(a.TotalStopSeconds < 365 * Day);
            Assert.Equal(a.WallSeconds, a.TotalStopSeconds + a.RampLossSeconds + a.EffectiveSeconds, 6);
        }

        [Fact]
        public void Options_RejectNonsense()
        {
            Assert.Throws<ArgumentException>(() => new MineTimeModel(new MineTimeModelOptions { PerformanceFactor = 0 }));
            Assert.Throws<ArgumentException>(() => new MineTimeModel(new MineTimeModelOptions { ShiftChangeMinutes = 600 }));
            Assert.Throws<ArgumentException>(() => new MineTimeModel(new MineTimeModelOptions { OverhaulDays = 400 }));
            Assert.Throws<ArgumentException>(() => new MineTimeModel(new MineTimeModelOptions { WeatherWinterAmplitude = 2 }));
        }

        // ---- the excavator ----------------------------------------------------------------------------------------------

        static (AutoExcavatorUnit unit, DgmTileStore store, ConveyorNetwork net) CapLimitedUnit(MachineTimeline timeline)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var slow = new G3Demos.Demos.ExcavatorSpec { Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach, CapacityLooseM3PerHour = 300 };
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = slow, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            var unit = new AutoExcavatorUnit("e", "e", null, slow, line, stations, opts) { Timeline = timeline };
            net.BuildTopology(store, new Vector2(300f, 500f), null);
            return (unit, store, net);
        }

        [Fact]
        public void Excavator_NeverDigsMoreThanNameplateTimesEffectiveTime()
        {
            var o = Bare(); o.PerformanceFactor = 0.5; o.MtbfHours = 1.0; o.MttrHours = 0.5;
            var tl = new MineTimeModel(o).For("e");
            var (unit, store, net) = CapLimitedUnit(tl);
            var touched = new HashSet<int>();
            const float dt = 2f; const int steps = 3000;
            for (int i = 0; i < steps; ++i) unit.Step(dt, 0.05f, store, net, touched);
            double loose = unit.ExcavatedBankM3 * SpreaderAgent.SwellFactor;
            // the unit may dig a strip ahead of its budget and owes the dig-off time (CooldownSeconds, at the full rate); that debt counts as allowed
            double allowed = 300.0 * (unit.TimeUse.EffectiveSeconds + unit.CooldownSeconds) / 3600.0;
            Assert.Equal(steps * (double)dt, unit.TimeUse.WallSeconds, 6);
            Assert.True(unit.TimeUse.TotalStopSeconds > 0, "the canary needs stops in the window");
            Assert.True(loose > 0, "the unit must dig");
            // budget at the end of the run may still be owed (dig-off time), never more dug than allowed
            Assert.True(loose <= allowed * 1.0001 + 1e-6, $"{loose:F1} loose m3 against {allowed:F1} allowed");
        }

        [Fact]
        public void Excavator_WithHalfRate_DigsAboutHalfOfTheNameplateRun()
        {
            var (plain, s0, n0) = CapLimitedUnit(null);
            var o = Bare(); o.PerformanceFactor = 0.5;
            var (slowed, s1, n1) = CapLimitedUnit(new MineTimeModel(o).For("e"));
            var t0 = new HashSet<int>(); var t1 = new HashSet<int>();
            for (int i = 0; i < 3000; ++i) { plain.Step(2f, 0.05f, s0, n0, t0); slowed.Step(2f, 0.05f, s1, n1, t1); }
            Assert.True(plain.ExcavatedBankM3 > 0);
            double ratio = slowed.ExcavatedBankM3 / plain.ExcavatedBankM3;
            Assert.InRange(ratio, 0.45, 0.55);
        }

        [Fact]
        public void Excavator_WithoutTimeline_IsUnchanged_AndBooksNoTime()
        {
            var (unit, store, net) = CapLimitedUnit(null);
            var t = new HashSet<int>();
            for (int i = 0; i < 200; ++i) unit.Step(2f, 0.05f, store, net, t);
            Assert.Equal(0.0, unit.TimeUse.WallSeconds);
            Assert.Equal(DowntimeReason.None, unit.CurrentDowntime);
            Assert.Equal(400.0, unit.SimClockSeconds, 9);
        }

        [Fact]
        public void Coordinator_GivesEveryExcavatorItsOwnTimeline_AndMovesLessThanWithoutOne()
        {
            double Run(MineTimeModel model, out AutoMineCoordinator c)
            {
                var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
                var net = new ConveyorNetwork();
                c = new AutoMineCoordinator { TimeModel = model };
                var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
                string msg = c.BuildAndStart(store, net, 3, 2, opts);
                Assert.True(c.IsActive, msg);
                for (int i = 0; i < 400; ++i) c.Step(2.0f, 0.05f, store, net, out _);
                return c.Excavators.Sum(e => e.ExcavatedBankM3);
            }
            double plain = Run(null, out var c0);
            double timed = Run(new MineTimeModel(new MineTimeModelOptions { Seed = 2 }), out var c1);
            Assert.All(c0.Excavators, e => Assert.Null(e.Timeline));
            Assert.Equal(3, c1.Excavators.Select(e => e.Timeline).Distinct().Count());
            Assert.All(c1.Excavators, e => Assert.Equal(800.0, e.TimeUse.WallSeconds, 6));
            Assert.True(plain > 0);
            // the first 13 minutes of a cold start: the timed fleet digs less (the run-up alone costs 90 min of ramp)
            Assert.True(timed < plain, $"{timed} vs {plain}");
        }
    }
}
