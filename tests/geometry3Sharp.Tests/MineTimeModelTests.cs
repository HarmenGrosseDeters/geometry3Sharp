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
        public void ColdStart_WorksWithTheDefaultOptions_ThoughAShiftChangeStartsAtTimeZero()
        {
            var tl = new MineTimeModel(new MineTimeModelOptions()).For("d");   // 20 min handover at t = 0, 90 min run-up counted from time zero
            Assert.Equal(0.0, tl.CapacityFactorAt(600));                        // handover
            double at40min = tl.CapacityFactorAt(2400);                          // running, 40 of 90 min into the run-up
            Assert.Equal(2400.0 / 5400.0 * 0.80, at40min, 12);
            Assert.Equal(0.80, tl.CapacityFactorAt(6000), 12);                   // past the run-up
        }

        [Fact]
        public void ShiftChange_PausesARunUp_ItDoesNotCancelIt()
        {
            // a service stop 07:00 to 07:50 on day 0, run-up 90 min: the handover at 08:00 to 08:20 falls into the run-up
            var o = Bare(); o.ColdStart = false; o.ShiftChangeMinutes = 20; o.ServiceHours = 0; o.RampUpMinutes = 90; o.MtbfHours = 0;
            o.OverhaulDays = 0;
            // use a long-interval service so only the first one matters: first service of machine 0 starts at day 0 + 10 h
            o.ServiceHours = 7.0 / 6.0 * 0 + 8.0; o.ServiceIntervalDays = 30;
            var tl = new MineTimeModel(o).For("p");
            var stops = tl.StopsIn(0, 3 * Day);
            var svc = stops.First(s => s.reason == DowntimeReason.PlannedService);
            double end = svc.end;                                                // 10:00 + 8 h = 18:00
            // the next handover is at 24:00: well after the 90 min run-up, so use a point inside it: 17 min after the service ends
            Assert.Equal(17 * 60.0 / 5400.0, tl.CapacityFactorAt(end + 17 * 60.0), 12);
            // a handover that begins inside the run-up must not reset the factor to 1: build it with a shorter shift
            var o2 = Bare(); o2.ColdStart = false; o2.ShiftHours = 1.0; o2.ShiftChangeMinutes = 5; o2.ServiceHours = 8; o2.ServiceIntervalDays = 30; o2.RampUpMinutes = 90;
            var t2 = new MineTimeModel(o2).For("q");
            double e2 = t2.StopsIn(0, 3 * Day).First(s => s.reason == DowntimeReason.PlannedService).end;   // 18:00, a handover starts at 18:00 too
            double next = Math.Ceiling(e2 / 3600.0) * 3600.0;                    // next full hour = handover start, inside the run-up
            double after = next + 5 * 60.0 + 60.0;                               // one minute after the handover ended
            Assert.Equal((after - e2) / 5400.0, t2.CapacityFactorAt(after), 9);
            Assert.True(t2.CapacityFactorAt(after) < 0.5);
        }

        [Fact]
        public void ReasonAt_EqualsAnIndependentGridModel_AcrossBlockBoundariesAndOverlaps()
        {
            // service, overhaul and shift changes only (no randomness): an independent per-second formula must agree at random times, including the 30-day block edges
            var o = Bare(); o.ShiftChangeMinutes = 25; o.ShiftHours = 8; o.ServiceHours = 9; o.ServiceIntervalDays = 5; o.OverhaulDays = 40; o.OverhaulIntervalDays = 120;
            var m = new MineTimeModel(o);
            for (int idx = 0; idx < 2; ++idx) {
                var tl = m.For("m" + idx);
                double serviceOff = (idx % 5) * Day + 10 * 3600.0, overOff = ((60.0 + 30 * idx) % 120) * Day;
                DowntimeReason Oracle(double t)
                {
                    double ov = ((t - overOff) % (120 * Day) + 120 * Day) % (120 * Day);
                    if (t >= overOff && ov < 40 * Day) return DowntimeReason.Overhaul;
                    double sv = ((t - serviceOff) % (5 * Day) + 5 * Day) % (5 * Day);
                    if (t >= serviceOff && sv < 9 * 3600.0) return DowntimeReason.PlannedService;
                    if (t % (8 * 3600.0) < 25 * 60.0) return DowntimeReason.ShiftChange;
                    return DowntimeReason.None;
                }
                var rng = new Random(77 + idx);
                var times = Enumerable.Range(0, 3000).Select(_ => rng.NextDouble() * 400 * Day).ToList();
                for (int k = 1; k <= 13; ++k) { times.Add(k * 30 * Day - 1); times.Add(k * 30 * Day); times.Add(k * 30 * Day + 1); }
                foreach (double t in times) Assert.True(Oracle(t) == tl.ReasonAt(t), $"machine {idx} t={t}: oracle {Oracle(t)} model {tl.ReasonAt(t)}");
            }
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
            // a 16 m face, inside the 24 m high window: the planner never digs under ground above the wheel's reach (no undercut), so a 120 m face would
            // leave this unit skipping strips, limited by planning rather than by capacity
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 64.0, 120.0, 0.8, out _);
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
            const float dt = 2f; const int steps = 15000;   // 250 steps (500 s) were the time of one strip cut ahead of the 300 m3/h wheel; strips now wait for the dig budget (I5): the first one takes hours at half rate with stops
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
            for (int i = 0; i < 9000; ++i) { plain.Step(2f, 0.05f, s0, n0, t0); slowed.Step(2f, 0.05f, s1, n1, t1); }   // 3000 steps ended inside the first strip's wait (I5 sizes strips to the dig budget): 9000 steps hold several strips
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

        // Slow: 7 s alone (two runs of 250 steps with three excavators and two spreaders; the half-rate difference shows after about 200 steps) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Coordinator_GivesEveryExcavatorItsOwnTimeline_AndMovesLessThanWithoutOne()
        {
            const int steps = 250;
            double Run(MineTimeModel model, out AutoMineCoordinator c)
            {
                var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);   // a 20 m face, inside the 24 m reach: planned blocks cut it (a 120 m face is skipped at plan time)
                var net = new ConveyorNetwork();
                // throttle off: with it both runs dig exactly what the belts take off (1,069 m3 each, belt-limited), so the machine rate would not show
                c = new AutoMineCoordinator { TimeModel = model, ThrottleExcavatorsToBelt = false };
                var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
                string msg = c.BuildAndStart(store, net, 3, 2, opts);
                Assert.True(c.IsActive, msg);
                for (int i = 0; i < steps; ++i) c.Step(2.0f, 0.05f, store, net, out _);   // 400 steps before #1928
                return c.Excavators.Sum(e => e.ExcavatedBankM3);
            }
            double plain = Run(null, out var c0);
            var half = Bare(); half.PerformanceFactor = 0.5;   // no stop at time zero: the budget path is exercised from the first step
            double timed = Run(new MineTimeModel(half), out var c1);
            Assert.All(c0.Excavators, e => Assert.Null(e.Timeline));
            Assert.Equal(3, c1.Excavators.Select(e => e.Timeline).Distinct().Count());
            Assert.All(c1.Excavators, e => Assert.Equal(2.0 * steps, e.TimeUse.WallSeconds, 6));
            Assert.True(plain > 0);
            Assert.True(timed < plain, $"{timed} vs {plain}");
            Assert.True(timed > 0.2 * plain, $"{timed} vs {plain}");
        }

        [Fact]
        public void TimelineWins_FlowModelAvailabilityAndPerformanceAreNotStacked()
        {
            // flow model with a harsh up/down process and a low performance factor; the timeline (no stops, full rate) must override both
            var harsh = new FlowModelOptions { Interlocks = false, UseAvailability = true, ExcavatorPerformanceFactor = 0.3, ExcavatorMtbfHours = 0.2, ExcavatorMttrHours = 1e6 };
            double Dig(MachineTimeline tl, FlowModelOptions flow)
            {
                var (unit, store, net) = CapLimitedUnit(tl);
                unit.ConfigureFlow(flow);
                var touched = new HashSet<int>();
                for (int i = 0; i < 3000; ++i) unit.Step(2f, 0.05f, store, net, touched);
                if (tl != null) Assert.False(unit.IsDown);
                return unit.ExcavatedBankM3;
            }
            var tl0 = new MineTimeModel(Bare()).For("e");
            var tl1 = new MineTimeModel(Bare()).For("e");
            double reference = Dig(tl0, FlowModelOptions.Nameplate);
            double withHarshFlow = Dig(tl1, harsh);
            Assert.True(reference > 0);
            Assert.Equal(reference, withHarshFlow, 6);
            // without a timeline the flow model's own layer still applies (canary: the harsh process stops the machine)
            Assert.True(Dig(null, harsh) < 0.5 * reference);
            // availability alone (performance factor 1) also stops a machine without a timeline, so the layer is really there to be bypassed
            var availOnly = new FlowModelOptions { Interlocks = false, UseAvailability = true, ExcavatorPerformanceFactor = 1.0, ExcavatorMtbfHours = 0.2, ExcavatorMttrHours = 1e6 };
            Assert.True(Dig(null, availOnly) < 0.5 * reference);
            Assert.Equal(reference, Dig(new MineTimeModel(Bare()).For("e"), availOnly), 6);
        }
    }
}
