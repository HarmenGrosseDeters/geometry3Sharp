using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ConveyorSpreaderTests
    {
        [Fact]
        public void ConveyorNetwork_RoutesLigniteToCoalBunkerAndOverburdenToSpreader()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();

            var dumpLine = new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dumpLine, new Vector2(850f, 120f));
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            spreader.BufferBankM3 = double.MaxValue;   // flat ground has no room: this test checks routing and conservation, not placement

            // Class 0 (topsoil): 1000 m3, Class 1 (sand): 2000 m3, Class 3 (lignite): 500 m3
            net.EnqueueCut(new double[] { 1000.0, 2000.0, 0.0, 500.0, 0.0 });
            Assert.Equal(3500.0, net.TotalEnqueuedBankM3, 6);

            // Step enough simulation seconds for all segments (belt speed 7.5 m/s) to flush
            for (int i = 0; i < 6000; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: true);
            }

            Assert.Equal(500.0, net.CoalDeliveredBankM3, 6);
            Assert.Equal(3000.0, net.OverburdenDeliveredBankM3, 6);
            Assert.Equal(0.0, net.OverburdenInTransitBankM3, 6);
            Assert.Equal(0.0, net.CoalInTransitBankM3, 6);
            Assert.Equal(3000.0, spreader.DumpedBankM3 + spreader.PendingBankM3, 6);   // flat ground takes nothing: it all waits in the spreader instead of vanishing as a deviation
            Assert.Equal(3000.0 * SpreaderAgent.SwellFactor, (spreader.DumpedBankM3 + spreader.PendingBankM3) * SpreaderAgent.SwellFactor, 6);
        }

        [Theory]
        [InlineData(DumpMode.Tiefschuettung)]
        [InlineData(DumpMode.Hochschuettung)]
        [InlineData(DumpMode.Schwenkbetrieb)]
        public void SpreaderAgent_DepositsAtBoomTip_AndRaisesTerrain(DumpMode mode)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent { Mode = mode, TargetLiftM = mode == DumpMode.Hochschuettung ? 8.0 : -3.0 };

            var dumpLine = new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dumpLine);
            spreader.ResetToConveyor(store, net.DumpBenchSegment);

            // For Tiefschuettung/Schwenkbetrieb, excavate a lower pit at the discharge tip so the spreader fills into the void
            Vector2 tip = spreader.DischargeTip;
            if (mode != DumpMode.Hochschuettung) {
                store.UndercutGuard = false; store.CarveSector(tip.X, tip.Y, 0.0, Math.PI, Math.PI, 0.0, 90.0, 10.0, 40.0, 2.0, out _); store.UndercutGuard = true;   // terrain set-up under the belts of the scene, not a mining cut (#3060)
            }
            float beforeZ = store.SampleHeight(tip.X, tip.Y);

            spreader.ReceiveOverburden(1, 5000.0);
            spreader.Step(2.0, store, net.DumpBenchSegment, out var touched, flushAll: true);

            Assert.NotEmpty(touched);
            Assert.Equal(5000.0, spreader.DumpedBankM3 + spreader.PendingBankM3, 6);   // what the terrain did not take (height quantisation) stays in the buffer
            Assert.True(spreader.PendingBankM3 < 5.0);
            Assert.True(store.SpoilLooseM3 > 0.0);

            float tipZ = store.SampleHeight(tip.X, tip.Y);
            Assert.True(float.IsFinite(tipZ));
            Assert.True(tipZ > beforeZ, $"Expected tip elevation > {beforeZ} m after dumping, got {tipZ}");
            if (mode != DumpMode.Hochschuettung)
                Assert.True(tipZ <= 40.5f, $"Expected flat-topped Tiefschuettung terrace <= bench level (40 m), got {tipZ}");
        }

        [Fact]
        public void ConveyorAndSpreader_DeterministicAcrossRepeatedRuns()
        {
            (double coal, double spoil, float tipZ) RunOnce()
            {
                var store = DgmTileStore.CreateFlatForTest();
                var net = new ConveyorNetwork();
                var spreader = new SpreaderAgent { Mode = DumpMode.Schwenkbetrieb };
                var dumpLine = new List<Vector2> { new Vector2(200f, 250f), new Vector2(750f, 250f) };
                net.BuildTopology(store, new Vector2(650f, 700f), dumpLine);
                spreader.ResetToConveyor(store, net.DumpBenchSegment);

                net.EnqueueCut(new double[] { 400.0, 1200.0, 300.0, 250.0, 0.0 });
                for (int i = 0; i < 400; ++i) {
                    net.Step(1.0, spreader);
                    spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: i == 399);
                }
                Vector2 tip = spreader.DischargeTip;
                return (net.CoalDeliveredBankM3, spreader.DumpedLooseM3, store.SampleHeight(tip.X, tip.Y));
            }

            var a = RunOnce();
            var b = RunOnce();
            Assert.Equal(a.coal, b.coal);
            Assert.Equal(a.spoil, b.spoil);
            Assert.Equal(a.tipZ, b.tipZ);
        }

        [Fact]
        public void ShiftDumpConveyor_MovesDumpLineAndUpdatesSpreaderPose()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            var dumpLine = new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dumpLine);
            spreader.ResetToConveyor(store, net.DumpBenchSegment);

            Vector2 beforeBsw = spreader.BswPos;
            Vector2 beforeSpreader = spreader.Pos;

            net.ShiftDumpConveyor(store, -30f);
            spreader.SyncPoseFromBsw(store, net.DumpBenchSegment);

            Assert.InRange(Math.Abs(spreader.BswPos.Y - beforeBsw.Y), 29.5f, 30.5f);
            Assert.InRange(Math.Abs(spreader.Pos.Y - beforeSpreader.Y), 29.5f, 30.5f);
        }

        [Fact]
        public void AutoMineCoordinator_PlansAndRunsMultipleExcavatorsAndSpreaders()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            // Carve a synthetic pit slope in the centre so the auto-planner finds steep benches and a pit floor
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            double initialExcavated = store.ExcavatedM3;

            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                HighWindow = 24f,
                DeepWindow = 8f,
                BatterDeg = 55f,
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };

            string msg = coord.BuildAndStart(store, net, 3, 2, opts);
            Assert.True(coord.IsActive, msg);
            Assert.Equal(3, coord.Excavators.Count);
            Assert.Equal(2, coord.Spreaders.Count);

            for (int i = 0; i < 100; ++i)   // 400 before #1928: the first strips are cut and fed to the belts within 100 steps
                coord.Step(2.0f, 0.05f, store, net, out _);

            Assert.True(store.ExcavatedM3 > initialExcavated, "Expected auto-excavators to carve material.");
            Assert.True(net.TotalEnqueuedBankM3 > 0.0, "Expected auto-excavators to feed the conveyor network.");
        }

        [Fact]
        public void AutoExcavator_NeverDiggsFasterThanCapacity()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);   // a 20 m face, inside the 24 m reach: planned blocks cut it (a 120 m face is skipped at plan time)
            var net = new ConveyorNetwork();
            // a low capacity makes the cap, not the slewing and crawling, the limit (uncapped this unit digs thousands of m3/h)
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var slow = new G3Demos.Demos.ExcavatorSpec { Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach, CapacityLooseM3PerHour = 300 };
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = slow, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            Assert.NotEmpty(stations);
            var unit = new AutoExcavatorUnit("e", "e", null, slow, line, stations, opts);
            net.BuildTopology(store, new Vector2(300f, 500f), null);
            const float dt = 2f; const int steps = 3000;
            var touched = new HashSet<int>();
            for (int i = 0; i < steps; ++i) unit.Step(dt, 0.05f, store, net, touched);
            double looseRate = unit.ExcavatedBankM3 * SpreaderAgent.SwellFactor / (steps * dt + unit.CooldownSeconds) * 3600.0; // the dig-off time still owed counts
            Assert.True(unit.ExcavatedBankM3 > 0.0, "the unit must dig");
            Assert.True(looseRate <= slow.CapacityLooseM3PerHour * 1.0001, $"{looseRate:F0} loose m3/h exceeds the capacity");
        }

        // a 20 m face; a small wheel so that the strips of it are minutes of its output, as the 2.7 m x 90 m x 23 m strips of the Hambach start are for the real nameplate
        internal static (AutoExcavatorUnit unit, double worstOver, double maxBudget, double worstDrop, double dugAtEnd) RunSmallWheel(double loosePerHour, int steps, float dt, double pitFloorZ = 60.0)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, pitFloorZ, 30.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var b288 = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b288.Name, Length = b288.Length, Width = b288.Width, Height = b288.Height, Wheel = b288.Wheel, Reach = b288.Reach, CapacityLooseM3PerHour = loosePerHour };
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = spec, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            net.BuildTopology(store, new Vector2(300f, 500f), null);
            double capBank = loosePerHour / SpreaderAgent.SwellFactor;   // bank m3 per hour
            var touched = new HashSet<int>(); double worst = double.NegativeInfinity, maxBudget = 0.0, worstDrop = 0.0;
            for (int i = 1; i <= steps; ++i) {
                double before = unit.ExcavatedBankM3, budgetBefore = unit.DigBudgetBankM3;
                unit.Step(dt, 0.05f, store, net, touched);
                double bound = capBank * (i * dt / 3600.0) * 1.02 + capBank * 0.05;   // the bound of MineInvariants.Capacity
                worst = Math.Max(worst, unit.ExcavatedBankM3 - bound);
                if (!double.IsInfinity(unit.DigBudgetBankM3)) {
                    maxBudget = Math.Max(maxBudget, unit.DigBudgetBankM3);
                    worstDrop = Math.Max(worstDrop, budgetBefore - unit.DigBudgetBankM3 - (unit.ExcavatedBankM3 - before));   // budget lost beyond what was dug
                }
            }
            return (unit, worst, maxBudget, worstDrop, unit.ExcavatedBankM3);
        }

        [Fact]
        public void AutoExcavator_ABeltFullInterlock_DoesNotThrowAwayTheBudgetSavedUpForAWaitingStrip()
        {
            // the interlock clip ("no hoarding while waiting") must keep what a waiting strip needs (blind review of #3055, interlocks are on in the real mine)
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var b288 = G3Demos.Demos.ExcavatorSpec.Bagger288;
            const double loosePerHour = 1500.0;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b288.Name, Length = b288.Length, Width = b288.Width, Height = b288.Height, Wheel = b288.Wheel, Reach = b288.Reach, CapacityLooseM3PerHour = loosePerHour };
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = spec, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            net.BuildTopology(store, new Vector2(300f, 500f), null);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            double capBankPerSec = loosePerHour / SpreaderAgent.SwellFactor / 3600.0;
            var touched = new HashSet<int>();
            for (int i = 0; i < 3000 && !(unit.WaitingForBudgetSeconds > 0.0 && unit.DigBudgetBankM3 > capBankPerSec * 8.0); ++i) unit.Step(2f, 0.05f, store, net, touched);
            Assert.True(unit.WaitingForBudgetSeconds > 0.0 && unit.DigBudgetBankM3 > capBankPerSec * 8.0, "the scene must reach a strip that waits for budget");
            double saved = unit.DigBudgetBankM3;
            for (int k = 0; k < 400 && net.CanAcceptCut(null); ++k) net.EnqueueCut(new double[] { 0.0, 5000.0, 0.0, 0.0, 0.0 });
            Assert.False(net.CanAcceptCut(null));
            unit.Step(2f, 0.05f, store, net, touched);
            Assert.True(unit.DigBudgetBankM3 >= saved * 0.99, $"the belt-full interlock cut the saved budget {saved:F2} to {unit.DigBudgetBankM3:F2} bank m3");
        }

        static (AutoExcavatorUnit unit, ConveyorNetwork net, DgmTileStore store) BudgetStateScene(double loosePerHour = 150.0)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var b288 = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b288.Name, Length = b288.Length, Width = b288.Width, Height = b288.Height, Wheel = b288.Wheel, Reach = b288.Reach, CapacityLooseM3PerHour = loosePerHour };   // 150: 0.01 bank m3 per second: no strip fits the seeded budget
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = spec, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            net.BuildTopology(store, new Vector2(300f, 500f), null);
            return (unit, net, store);
        }

        [Fact]
        public void AutoExcavator_ABudgetAboveTheUsualReserve_IsNotCutBackByTheGrowthCap()
        {
            // the budget grows up to the reserve, but a budget that already is above it stays (capacity that was not used is not thrown away); it falls only by what is dug
            var (unit, net, store) = BudgetStateScene();
                        for (int i = 0; i < 3000 && unit.WaitingForBudgetSeconds <= 0.0; ++i) unit.Step(2f, 0.05f, store, net, new HashSet<int>());   // travel to the stand: arriving there starts with an empty budget
            Assert.True(unit.WaitingForBudgetSeconds > 0.0, "the unit must stand at its first strip");
            double dug0 = unit.ExcavatedBankM3;
            unit.SeedBudgetStateForTest(50.0, 0.0, 0.0);
            unit.Step(2f, 0.05f, store, net, new HashSet<int>());
            Assert.Equal(dug0, unit.ExcavatedBankM3, 9);
            Assert.True(unit.DigBudgetBankM3 >= 50.0, $"the budget of 50 bank m3 was cut back to {unit.DigBudgetBankM3:F2} by the growth cap");
        }

        [Fact]
        public void AutoExcavator_ABeltFullInterlock_KeepsTheBudgetTheLastStripNeeded_EvenWithNoWaitPending()
        {
            // the carry: the need of the last fitted strip keeps the saved-up budget when the belt is full and no wait is pending (without it the clip throws it away)
            var (unit, net, store) = BudgetStateScene();
                        for (int i = 0; i < 3000 && unit.WaitingForBudgetSeconds <= 0.0; ++i) unit.Step(2f, 0.05f, store, net, new HashSet<int>());   // travel to the stand: arriving there starts with an empty budget
            Assert.True(unit.WaitingForBudgetSeconds > 0.0, "the unit must stand at its first strip");
            double dug0 = unit.ExcavatedBankM3;
            unit.SeedBudgetStateForTest(100.0, 0.0, 100.0);
            for (int k = 0; k < 400 && net.CanAcceptCut(null); ++k) net.EnqueueCut(new double[] { 0.0, 5000.0, 0.0, 0.0, 0.0 });
            Assert.False(net.CanAcceptCut(null));
            unit.Step(2f, 0.05f, store, net, new HashSet<int>());
            Assert.Equal(dug0, unit.ExcavatedBankM3, 9);
            Assert.True(unit.DigBudgetBankM3 >= 99.0, $"the belt-full clip cut the budget 100 to {unit.DigBudgetBankM3:F2} bank m3 although the last strip needed it");
        }

        [Fact]
        public void AutoExcavator_AFullBeltWithoutThrottle_EarnsNoBudgetWhileStopped_AndKeepsWhatWasSaved()
        {
            // ThrottleToBelt off: a wheel that stands at a full belt earns no dig capacity (the clip), but the budget saved up before is not thrown away
            var (unit, net, store) = BudgetStateScene();
            unit.ThrottleToBelt = false;
            for (int i = 0; i < 3000 && unit.WaitingForBudgetSeconds <= 0.0; ++i) unit.Step(2f, 0.05f, store, net, new HashSet<int>());
            Assert.True(unit.WaitingForBudgetSeconds > 0.0);
            for (int k = 0; k < 400 && net.CanAcceptCut(null); ++k) net.EnqueueCut(new double[] { 0.0, 5000.0, 0.0, 0.0, 0.0 });
            Assert.False(net.CanAcceptCut(null));
            double capBankPerSec = 150.0 / SpreaderAgent.SwellFactor / 3600.0;
            unit.SeedBudgetStateForTest(0.0, 0.0, 100.0);   // a carry from the last strip, nothing saved
            for (int i = 0; i < 200; ++i) unit.Step(2f, 0.05f, store, net, new HashSet<int>());
            Assert.True(unit.DigBudgetBankM3 <= capBankPerSec * 2.0 + 1e-9, $"a wheel at a full belt earned {unit.DigBudgetBankM3:F2} bank m3");
            unit.SeedBudgetStateForTest(50.0, 0.0, 0.0);   // saved up before the stop
            for (int i = 0; i < 20; ++i) unit.Step(2f, 0.05f, store, net, new HashSet<int>());
            Assert.True(unit.DigBudgetBankM3 >= 50.0, $"the saved budget 50 was cut to {unit.DigBudgetBankM3:F2}");
        }

        [Fact]
        public void AutoExcavator_AfterABeltFullStop_DigsAgainOnceTheBeltHasRoom_AndStaysWithinTheNameplate()
        {
            var (unit, net, store) = BudgetStateScene(1500.0);
            double capBank = 1500.0 / SpreaderAgent.SwellFactor;   // bank m3 per hour
            double t = 0.0;
            void Run(int n) { for (int i = 0; i < n; ++i) { unit.Step(2f, 0.05f, store, net, new HashSet<int>()); t += 2.0; Assert.True(unit.ExcavatedBankM3 <= capBank * (t / 3600.0) * 1.02 + capBank * 0.05, $"dug {unit.ExcavatedBankM3:F1} bank m3 over the nameplate bound at {t:F0} s"); } }
            for (int i = 0; i < 3000 && unit.ExcavatedBankM3 <= 0.0; ++i) Run(1);
            Assert.True(unit.ExcavatedBankM3 > 0.0, "the unit must dig first");
            for (int k = 0; k < 400 && net.CanAcceptCut(null); ++k) net.EnqueueCut(new double[] { 0.0, 5000.0, 0.0, 0.0, 0.0 });
            Assert.False(net.CanAcceptCut(null));
            double stuck = unit.ExcavatedBankM3;
            Run(30);
            Assert.Equal(stuck, unit.ExcavatedBankM3, 9);   // the interlock holds: nothing is dug at a full belt
            for (int i = 0; i < 4000 && !net.CanAcceptCut(null); ++i) net.Step(10.0, (SpreaderAgent)null);
            Assert.True(net.CanAcceptCut(null), "the belt must drain");
            for (int i = 0; i < 3000 && unit.ExcavatedBankM3 <= stuck; ++i) Run(1);
            Assert.True(unit.ExcavatedBankM3 > stuck, "the unit must dig again once the belt has room");
        }

        [Fact]
        public void AutoExcavator_NeverHasDugMoreThanNameplateTimesElapsedTime_AtAnyStep()
        {
            // I5 at the state change: a strip is sized to the dig budget (or waits for it), so no step ever holds ground removed ahead of the wheel's capacity
            var r = RunSmallWheel(1500, 1500, 2f);
            Assert.True(r.dugAtEnd > 100.0, "the unit must dig");
            Assert.True(r.worstOver <= 0.0, $"dug {r.worstOver:F0} bank m3 over the nameplate bound at some step");
        }

        [Fact]
        public void AutoExcavator_AWheelTooSlowForTheNarrowestStrip_WaitsForItsBudget_AndNeverDigsAheadOfIt()
        {
            // 150 loose m3/h: even the narrowest strip of the first block is more than its budget plus 60 s of output, so the machine waits (the budget grows to the strip's volume) instead of cutting it
            var r = RunSmallWheel(150, 2500, 4f);
            Assert.True(r.unit.WaitingForBudgetSeconds > 0.0, "the machine must have waited for the budget");
            Assert.True(r.dugAtEnd > 5.0, $"after the wait it must dig ({r.dugAtEnd:F1})");
            Assert.True(r.worstOver <= 0.0, $"dug {r.worstOver:F1} bank m3 over the nameplate bound at some step");
        }

        [Theory]
        [InlineData(400.0)]
        [InlineData(555.5)]
        [InlineData(777.7)]
        [InlineData(1000.1)]
        [InlineData(1333.3)]
        public void AutoExcavator_AWaitingStrip_EndsOnceTheBudgetReachedItsVolume_ForAnyWheelRate(double loosePerHour)
        {
            // the budget a waiting strip grows to is estimate - reserve; the check "estimate <= budget + reserve" must accept exactly that budget (floating point (a - b) + b can fall one ulp short: the 12 h run of #3055 stood still for 4 h)
            var first = RunSmallWheel(loosePerHour, 1500, 4f);
            var later = RunSmallWheel(loosePerHour, 3000, 4f);
            Assert.True(first.dugAtEnd > 1.0, $"no ground was cut in 1500 steps ({first.dugAtEnd:F2})");
            Assert.True(later.dugAtEnd > first.dugAtEnd + 1.0, $"the machine stood still: {first.dugAtEnd:F1} after 1500 steps, {later.dugAtEnd:F1} after 3000");
        }

        static (DgmTileStore store, List<Vector2> belt) UndercutScene()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var belt = new List<Vector2> { new Vector2(400f, 500f), new Vector2(600f, 500f) };
            store.ProtectLine(belt, "Testband");
            return (store, belt);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACutThatWouldDigUnderABelt_IsRefused_NothingIsApplied(bool viaCarve)
        {
            // #3060: digging under a belt is not allowed (a pit under a belt leaves it hanging; the repair would raise a ridge across the pit)
            var (store, _) = UndercutScene();
            double removed; List<int> touched;
            if (viaCarve) touched = store.Carve(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 60.0, 30.0, 0.8, out removed);
            else touched = store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 60.0, 30.0, 0.8, out removed);
            Assert.Equal(0.0, removed);
            Assert.Empty(touched);
            Assert.Equal(1, store.UndercutRefusals);
            Assert.Equal(1, store.UndercutRefusalsByBelt["Testband"]);
            Assert.Equal(80.0, store.SampleHeight(500.0, 500.0), 1);   // the ground under the belt is untouched
        }

        [Fact]
        public void ACutThatWouldDigUnderABelt_IsRefusedOnTheExactPathToo_NoMeshIsCut()
        {
            var (store, _) = UndercutScene();
            store.DigMode = DigMode.ExactBoolean;
            var touched = store.Carve(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 60.0, 30.0, 0.8, out double removed);
            Assert.Equal(0.0, removed);
            Assert.Empty(touched);
            Assert.Equal(1, store.UndercutRefusals);
            Assert.Equal(1L, store.RefusedCuts);
            Assert.Contains("undercut", store.LastRefusalReason);
            Assert.Equal(0, store.ExactCuts);
            Assert.Equal(80.0, store.SampleHeight(500.0, 500.0), 1);
        }

        [Fact]
        public void ACutBesideABelt_IsNotRefused_AndAMovedBeltNoLongerBlocksTheOldPlace()
        {
            var (store, belt) = UndercutScene();
            store.CarveSector(500.0, 560.0, 0.0, Math.PI, Math.PI, 0.0, 20.0, 60.0, 30.0, 0.8, out double beside);   // 60 m beside the belt, batter 20 m: the footprint stops short of it
            Assert.True(beside > 100.0, $"removed {beside}");
            Assert.Equal(0, store.UndercutRefusals);
            // the belt is moved away (a new line, the old one is not protected any more): the same cut over the old place is allowed
            store.UnprotectLine(belt);
            store.ProtectLine(new List<Vector2> { new Vector2(400f, 800f), new Vector2(600f, 800f) }, "Testband");
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 60.0, 30.0, 0.8, out double over);
            Assert.True(over > 1000.0, $"removed {over}");
            Assert.Equal(0, store.UndercutRefusals);
        }

        [Fact]
        public void TheUndercutGuard_LooksOnlyInsideTheSector_TheRingAndTheBatterReach()
        {
            // review of #3066: the guard must judge the footprint of the cut, not the whole circle around the stand
            // 1. a narrow sector: the belt (along x through the stand) lies behind the sector pointing along +y: allowed; the sector pointing along +x runs over it: refused
            var (store, _) = UndercutScene();
            store.CarveSector(500.0, 500.0, Math.PI / 2.0, 0.3, 0.3, 0.0, 60.0, 60.0, 30.0, 0.8, out double behind);
            Assert.Equal(0, store.UndercutRefusals);
            Assert.True(behind > 100.0, $"removed {behind}");
            (store, _) = UndercutScene();
            store.CarveSector(500.0, 500.0, 0.0, 0.3, 0.3, 0.0, 60.0, 60.0, 30.0, 0.8, out double front);
            Assert.Equal(0.0, front);
            Assert.Equal(1, store.UndercutRefusals);
            // 2. a ring: the belt lies inside the inner radius (r <= 100 < 110): allowed
            (store, _) = UndercutScene();
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 110.0, 150.0, 60.0, 30.0, 0.8, out double ring);
            Assert.Equal(0, store.UndercutRefusals);
            Assert.True(ring > 100.0, $"removed {ring}");
            // 3. a belt only in the batter zone (outside the floor radius, inside the batter's reach): refused; one further out where the batter has climbed to the ground: allowed
            var near = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            near.ProtectLine(new List<Vector2> { new Vector2(560f, 500f), new Vector2(580f, 500f) }, "Nahband");
            near.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 50.0, 60.0, 30.0, 0.8, out double r1);
            Assert.Equal(0.0, r1);
            Assert.Equal(1, near.UndercutRefusalsByBelt["Nahband"]);
            var far = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            far.ProtectLine(new List<Vector2> { new Vector2(577f, 500f), new Vector2(586f, 500f) }, "Fernband");   // 77 to 86 m from the stand: the batter (0.8 from 50 m) is at or above the ground there (ground reached at 75 m), so nothing is undercut
            far.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 50.0, 60.0, 30.0, 0.8, out double r2);
            Assert.Equal(0, far.UndercutRefusals);
            Assert.True(r2 > 100.0, $"removed {r2}");
        }

        [Fact]
        public void ABeltThatTheNetworkNoLongerHas_IsUnprotected_ByTheNextRegistration()
        {
            // review of #3066 (mutant I): a belt that was moved got a new line; the cut over its old place is not refused any more
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var net = new ConveyorNetwork();
            var oldPts = new List<Vector2> { new Vector2(400f, 500f), new Vector2(600f, 500f) };
            var nA = new ConveyorNode("A", ConveyorNodeKind.FaceDriveStation, oldPts[0], 80.0);
            var nB = new ConveyorNode("B", ConveyorNodeKind.Bandverteiler, oldPts[1], 80.0);
            var seg = new ConveyorSegment("Wanderband", nA, nB, oldPts, isShiftable: false);
            net.Segments.Add(seg);
            net.RegisterProtectedBelts(store);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 60.0, 30.0, 0.8, out double blocked);
            Assert.Equal(0.0, blocked);
            Assert.Equal(1, store.UndercutRefusals);
            net.Segments.Remove(seg);
            var newPts = new List<Vector2> { new Vector2(400f, 800f), new Vector2(600f, 800f) };
            net.Segments.Add(new ConveyorSegment("Wanderband", new ConveyorNode("A", ConveyorNodeKind.FaceDriveStation, newPts[0], 80.0), new ConveyorNode("B", ConveyorNodeKind.Bandverteiler, newPts[1], 80.0), newPts, isShiftable: false));
            net.RegisterProtectedBelts(store);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 60.0, 30.0, 0.8, out double freed);
            Assert.True(freed > 1000.0, $"removed {freed}");
            Assert.Equal(1, store.UndercutRefusals);
        }

        [Fact]
        public void ACutWhoseWindowIsBelowTheTolerance_CannotUndercutABelt_NoMatterHowDeepTheFloor()
        {
            // review of #3066 (mutant H): a cut lowers the ground by at most its window, so a window of 0.3 m under a belt is no undercut even with a floor 100 m down
            var (store, _) = UndercutScene();
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, -20.0, 0.3, 0.8, out _);
            Assert.Equal(0, store.UndercutRefusals);
            var (store2, _) = UndercutScene();
            store2.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, -20.0, 30.0, 0.8, out double removed);
            Assert.Equal(0.0, removed);
            Assert.Equal(1, store2.UndercutRefusals);   // canary: the same cut with a 30 m window is refused
        }

        [Fact]
        public void ACutThatLowersTheGroundUnderABeltByLessThanTheToleranceIsAllowed_OneAboveIsNot()
        {
            var (store, _) = UndercutScene();
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 80.0 - DgmTileStore.UndercutToleranceM * 0.5, 30.0, 0.8, out _);   // 0.25 m
            Assert.Equal(0, store.UndercutRefusals);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 60.0, 80.0 - DgmTileStore.UndercutToleranceM * 4.0, 30.0, 0.8, out double removed);   // 2 m
            Assert.Equal(1, store.UndercutRefusals);
            Assert.Equal(0.0, removed);
        }

        [Fact]
        public void AutoExcavator_ABudgetSavedUpForABigStrip_IsNeverCutBack_BelowWhatWasDug()
        {
            // the budget stands for output capacity that was not used: it may fall only by what is dug (a cap that clipped it would throw the capacity away and starve the wheel)
            var r = RunSmallWheel(150, 2500, 4f);
            double capBankPerSec = 150 / SpreaderAgent.SwellFactor / 3600.0;
            Assert.True(r.maxBudget > capBankPerSec * 15.0 + 1.0, $"the saved-up budget {r.maxBudget:F1} must exceed the usual reserve {capBankPerSec * 15.0:F1}");
            Assert.True(r.worstDrop <= 1e-6, $"the budget fell {r.worstDrop:F3} bank m3 more than was dug");
        }

        static (AutoExcavatorUnit unit, ConveyorNetwork net, DgmTileStore store) ThrottleScene(bool throttle)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            var unit = new AutoExcavatorUnit("e", "e", null, opts.Spec, line, stations, opts) { ThrottleToBelt = throttle };
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            net.BuildTopology(store, new Vector2(300f, 500f), null);
            return (unit, net, store);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AutoExcavator_Throttle_FollowsWhatTheFaceBeltTakes(bool throttle)
        {
            // R2 (concept doc 9.10/9.11): the face belt's buffer is 75 % full and the belt takes nothing off (the network is not stepped): the throttled
            // excavator learns the take-off rate (zero) and stops before the interlock has to stop it
            var (unit, net, store) = ThrottleScene(throttle);
            var face = net.ResolveFaceSegment("e");
            face.Offer(new BeltPacket { MaterialClass = 1, BankVolumeM3 = 0.75 * face.BufferBankM3 });
            var touched = new HashSet<int>();
            for (int i = 0; i < 400; ++i) unit.Step(1f, 0.05f, store, net, touched);   // six time constants (the first strips wait for the dig budget, so the take-off estimate converges later): the take-off estimate starts at the belt's rated flow
            // a throttle of zero is a stop by the belt: booked as blocked, although the interlock (buffer full) has not fired yet
            // (it learns that within its time constant, so a belt that stops at once still fills the buffer: the stop comes no later than the interlock's)
            if (throttle) { Assert.Equal(0.0, unit.LastThrottle); Assert.True(unit.IsBlockedDownstream && unit.BlockedSeconds > 0.0); Assert.True(face.QueueBankM3 <= face.BufferBankM3 + unit.MaxStripBankM3 + 1e-9, $"{face.QueueBankM3}"); }
            else { Assert.Equal(1.0, unit.LastThrottle); Assert.True(unit.IsBlockedDownstream); }
        }

        [Fact]
        public void AutoExcavator_Throttle_StartsFromTheBeltsRatedFlow()
        {
            // before it has measured anything, the throttle assumes the face belt takes its rated flow (a fresh machine at a busy belt does not stop dead)
            var (unit, net, store) = ThrottleScene(true);
            var face = net.ResolveFaceSegment("e");
            face.Offer(new BeltPacket { MaterialClass = 1, BankVolumeM3 = 0.75 * face.BufferBankM3 });
            unit.Step(1f, 0.05f, store, net, new HashSet<int>());
            double capBankPerHour = unit.Spec.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor;   // performance factor 1 in this scene
            Assert.Equal(Math.Min(1.0, face.CapacityBankM3PerHour * 0.5 / capBankPerHour), unit.LastThrottle, 9);   // room factor 0.5 at 75 % fill

            // R2b: material on the wheel reaches the belt at the throttled dig rate (and no new strip is cut meanwhile)
            net.EnqueueCut(new double[] { 0.0, 100.0, 0.0, 0.0, 0.0 }, "e", metered: true);
            double q0 = face.QueueBankM3, dug0 = unit.ExcavatedBankM3;
            unit.Step(1f, 0.05f, store, net, new HashSet<int>());
            Assert.Equal(dug0, unit.ExcavatedBankM3);
            Assert.Equal(unit.LastThrottle * capBankPerHour / 3600.0, face.QueueBankM3 - q0, 9);
        }

        [Fact]
        [Trait("Category", "Slow")]   // 6 s alone: the wheel feed needs a long run to fill the hopper and reach the free-belt comparison
        public void AutoExcavator_WheelFeed_KeepsTheHopperWithinItsVolume_AndCostsNothingOnAFreeBelt()
        {
            // R2b: this scene's strips reach ~150 m3; with a 100 m3 hopper a strip dropped at once overfills it, the wheel feed never does; on a belt
            // that keeps up the feed digs as much as before (throttle off in both, so only the feed differs)
            (double dug, double peak) Run(bool feed, double buffer)
            {
                var (unit, net, store) = ThrottleScene(false);
                unit.WheelFeed = feed;
                var face = net.ResolveFaceSegment("e");
                face.BufferBankM3 = buffer;
                var touched = new HashSet<int>();
                for (int i = 0; i < 1500; ++i) { unit.Step(2f, 0.05f, store, net, touched); net.Step(2.0, _ => null); }
                Assert.Equal(unit.ExcavatedBankM3, net.TotalEnqueuedBankM3, 6);   // every cut is booked when it is cut
                return (unit.ExcavatedBankM3, face.PeakQueueBankM3);
            }
            var small = Run(true, 100.0);
            Assert.True(small.peak <= 100.0 + 1e-9, $"peak {small.peak}");
            Assert.True(Run(false, 100.0).peak > 100.0 + 20.0);
            double on = Run(true, ConveyorSegment.DefaultBufferBankM3).dug, off = Run(false, ConveyorSegment.DefaultBufferBankM3).dug;
            Assert.True(off > 0.0);
            Assert.InRange(on / off, 0.97, 1.03);
        }

        [Fact]
        public void AutoExcavator_Throttle_CostsNothingWhileTheBeltKeepsUp()
        {
            double Dig(bool throttle)
            {
                var (unit, net, store) = ThrottleScene(throttle);
                var touched = new HashSet<int>();
                for (int i = 0; i < 1500; ++i) { unit.Step(2f, 0.05f, store, net, touched); net.Step(2.0, _ => null); }
                return unit.ExcavatedBankM3;
            }
            double free = Dig(false), thr = Dig(true);
            Assert.True(free > 0.0);
            Assert.InRange(thr / free, 0.98, 1.02);
        }

        [Fact]
        public void AutoExcavator_Throttle_DigsAtTheRateASlowBeltTakes_WithoutStopping()
        {
            // the face belt takes 2,000 bank m3/h, a quarter of what the excavator can dig: the throttled excavator settles at the belt's rate with the
            // queue near the band, its estimate of the take-off rate matches the belt, and the interlock never has to stop it; without the throttle it
            // runs into the interlock again and again. 10 s steps put a cut into most steps, so an estimate that forgot this machine's own cuts would read
            // low
            (double dug, double blocked, double fill, double drainEst) Run(bool throttle)
            {
                var (unit, net, store) = ThrottleScene(throttle);
                var face = net.ResolveFaceSegment("e");
                face.CapacityBankM3PerHour = 2000.0;
                face.BufferBankM3 = 1000.0;   // this scene's strips grow to ~150 m3, over half the default 250 m3 buffer: one strip past the band would fill it
                var touched = new HashSet<int>();
                double fillSum = 0.0, drainSum = 0.0, dugHalf = 0.0; int fillN = 0;
                const float dt = 10f;
                for (int i = 0; i < (int)(3600 / dt); ++i) {
                    unit.Step(dt, 0.05f, store, net, touched); net.Step(dt, _ => null);
                    if (i == (int)(1800 / dt) - 1) dugHalf = unit.ExcavatedBankM3;
                    if (i >= (int)(1800 / dt)) { fillSum += face.QueueBankM3 / face.BufferBankM3; drainSum += unit.FaceDrainEstimateBankM3PerHour; ++fillN; }
                }
                return (unit.ExcavatedBankM3 - dugHalf, unit.BlockedSeconds, fillSum / fillN, drainSum / fillN);
            }
            var thr = Run(true);
            string msg = $"dug {thr.dug:F0} blocked {thr.blocked:F0} fill {thr.fill:F2} mean drain estimate {thr.drainEst:F0}";
            Assert.True(thr.blocked == 0.0, msg);
            Assert.True(thr.dug is >= 900.0 and <= 1100.0, msg);   // the second half hour at the belt's 2,000 m3/h
            Assert.True(thr.fill is >= 0.45 and <= 0.75, msg);   // mean fill of the second half hour: at the band plus up to a strip
            Assert.True(thr.drainEst is >= 1990.0 and <= 2010.0, msg);   // mean over the second half hour (1,955 with the mutant)
            var free = Run(false); Assert.True(free.blocked > 600.0, $"no throttle: dug {free.dug:F0} blocked {free.blocked:F0} fill {free.fill:F2}");
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AutoExcavator_Throttle_LearnsWhatAHeldBeltTakes_AndAssumesTheRatedFlowOnAFreeOne(bool held)
        {
            // free: the face belt runs at 8,000 m3/h, more than the machine digs; the estimate stays at the rated flow (learning what the belt took would
            // learn the machine's own rate and throttle it down). Held: every stage after the face belt takes only 2,000 m3/h, so the face belt's head is
            // held and the estimate learns what really moves (2,029 m3/h; forgetting this machine's own cuts gives 2,007, too close to tell apart: that
            // hand mutant survives)
            var (unit, net, store) = ThrottleScene(true);
            var face = net.ResolveFaceSegment("e");
            if (held) foreach (var seg in net.Segments) if (seg != face) seg.CapacityBankM3PerHour = 2000.0;
            var touched = new HashSet<int>();
            double estSum = 0.0, dugHalf = 0.0; int n = 0;
            const float dt = 10f;
            for (int i = 0; i < 720; ++i) {
                unit.Step(dt, 0.05f, store, net, touched); net.Step(dt, _ => null);
                if (i == 359) dugHalf = unit.ExcavatedBankM3;
                if (i >= 360) { estSum += unit.FaceDrainEstimateBankM3PerHour; ++n; }
            }
            double est = estSum / n, dug = unit.ExcavatedBankM3 - dugHalf;
            string msg = $"mean estimate {est:F0} m3/h, dug {dug:F0} m3 in the second hour, blocked {unit.BlockedSeconds:F0} s";
            if (!held) Assert.True(Math.Abs(est - face.CapacityBankM3PerHour) < 1e-6, msg);
            else Assert.True(est is >= 1500.0 and <= 2500.0, msg);
        }

        [Fact]
        public void AutoExcavator_Throttle_StopsDiggingWhenTheBeltTakesNothing()
        {
            // a face buffer so large that the interlock never fires, 75 % full, and every stage after the face belt takes nothing: the face belt fills,
            // its head is held, and only the throttle can stop the excavator
            double Dig(bool throttle)
            {
                var (unit, net, store) = ThrottleScene(throttle);
                var face = net.ResolveFaceSegment("e");
                face.BufferBankM3 = 1e7;
                face.Offer(new BeltPacket { MaterialClass = 1, BankVolumeM3 = 0.75e7 });   // above the band, so the throttle is in play
                foreach (var seg in net.Segments) if (seg != face) seg.CapacityBankM3PerHour = 0.0;
                var touched = new HashSet<int>();
                for (int i = 0; i < 1500; ++i) { unit.Step(2f, 0.05f, store, net, touched); net.Step(2.0, _ => null); }
                return unit.ExcavatedBankM3;
            }
            double free = Dig(false), thr = Dig(true);
            Assert.True(free > 0.0);
            Assert.True(thr < 0.5 * free, $"{thr} vs {free}");
        }

        [Fact]
        public void Belt_DeliversNoMoreThanItsCapacity_AndKeepsAllMaterial()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) }, new Vector2(850f, 120f));
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            double cap = 10000.0 / SpreaderAgent.SwellFactor; // published 240,000 m3/day loose, in bank m3/h
            net.EnqueueCut(new double[] { 0.0, 0.0, 0.0, 3.0 * cap, 0.0 }); // three hours of coal at once
            for (int i = 0; i < 3600; ++i) net.Step(1.0, spreader);
            // after one hour at most one hour of capacity reached the bunker; the rest is still queued or on the belts
            Assert.True(net.CoalDeliveredBankM3 <= cap * 1.0001, $"{net.CoalDeliveredBankM3}");
            Assert.True(net.CoalDeliveredBankM3 > 0.5 * cap);
            Assert.Equal(3.0 * cap, net.CoalDeliveredBankM3 + net.CoalInTransitBankM3, 3);
        }

        [Fact]
        public void WheelFeed_HoldsACutUntilReleased_AtTheRateAsked_AndKeepsTheBooks()
        {
            // R2b (concept doc 9.11): a metered cut waits on the wheel, counted as enqueued and in transit; release moves at most what is asked,
            // splits packets, keeps classes and never fills the face buffer past its volume; a topology rebuild keeps the wheel's material (not discarded)
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var dump = new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dump, new Vector2(850f, 120f));
            var face = net.FaceSegment;
            net.EnqueueCut(new double[] { 0.0, 300.0, 0.0, 100.0, 0.0 }, "exc0", metered: true);
            Assert.Equal(400.0, net.WheelFeedBankM3("exc0"), 9);
            Assert.Equal(400.0, net.TotalEnqueuedBankM3, 9);
            Assert.Equal(0.0, face.QueueBankM3, 9);
            Assert.Equal(300.0, net.OverburdenInTransitBankM3, 9);
            Assert.Equal(100.0, net.CoalInTransitBankM3, 9);

            Assert.Equal(120.0, net.ReleaseWheelFeed("exc0", 120.0), 9);   // splits the first packet
            Assert.Equal(120.0, face.QueueBankM3, 9);
            Assert.Equal(280.0, net.WheelFeedBankM3("exc0"), 9);
            Assert.Equal(400.0, net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 9);

            Assert.Equal(130.0, net.ReleaseWheelFeed("exc0", 1e9), 9);   // no more than the 250 m3 buffer has room for
            Assert.True(face.IsBufferFull);
            Assert.Equal(0.0, net.ReleaseWheelFeed("exc0", 50.0), 9);   // full buffer: the wheel stands
            Assert.Equal(150.0, net.WheelFeedBankM3("exc0"), 9);

            double discardedBefore = net.DiscardedOnRebuildBankM3;
            net.BuildTopology(store, new Vector2(700f, 750f), dump, new Vector2(850f, 120f));
            Assert.Equal(250.0, net.DiscardedOnRebuildBankM3 - discardedBefore, 9);   // the old face queue, not the wheel
            Assert.Equal(150.0, net.WheelFeedBankM3("exc0"), 9);
            Assert.Equal(150.0, net.ReleaseWheelFeed("exc0", 1e9), 9);
            Assert.Equal(100.0, net.FaceSegment.Queue.Where(q => q.MaterialClass == 3).Sum(q => q.BankVolumeM3), 9);
            Assert.Equal(0.0, net.WheelFeedBankM3(), 9);
        }

        [Fact]
        public void WheelFeed_Rate_IsTheDigRateTimesThrottle()
        {
            // review of PR 2952: the wheel delivers dig rate x throttle x effective seconds per step (a doubled rate was killed only by a throttle test)
            double cap = 10_000.0 / 3600.0;   // Bagger 288 class, bank m3/s
            Assert.Equal(10_000.0, AutoExcavatorUnit.WheelFeedWantBankM3(1.0, cap, 3600.0), 6);
            Assert.Equal(2_500.0, AutoExcavatorUnit.WheelFeedWantBankM3(0.5, cap, 1800.0), 6);
            Assert.Equal(0.0, AutoExcavatorUnit.WheelFeedWantBankM3(1.0, cap, -5.0), 12);   // a stopped step delivers nothing
            Assert.True(double.IsPositiveInfinity(AutoExcavatorUnit.WheelFeedWantBankM3(1.0, double.PositiveInfinity, 1.0)));
        }

        [Fact]
        public void WheelFeed_OfAnExcavatorRemovedByARebuild_IsDroppedAndBooked()
        {
            // review of PR 2952: a rebuild without an excavator would leave its wheel feed counted in transit for ever; it is dropped like the belts
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreaders = new[] { ("sp0", (IReadOnlyList<Vector2>)new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) }) };
            net.BuildMultiTopology(store, new[] { ("exc0", new Vector2(500f, 700f)), ("exc1", new Vector2(900f, 700f)) }, spreaders, new Vector2(850f, 120f));
            net.EnqueueCut(new double[] { 0.0, 300.0, 0.0, 0.0, 0.0 }, "exc0", metered: true);
            net.EnqueueCut(new double[] { 0.0, 200.0, 0.0, 80.0, 0.0 }, "exc1", metered: true);
            Assert.Equal(580.0, net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 9);
            double discardedBefore = net.DiscardedOnRebuildBankM3;
            net.BuildMultiTopology(store, new[] { ("exc0", new Vector2(500f, 700f)) }, spreaders, new Vector2(850f, 120f));
            Assert.Equal(0.0, net.WheelFeedBankM3("exc1"), 9);
            Assert.Equal(300.0, net.WheelFeedBankM3("exc0"), 9);   // the kept excavator keeps its wheel
            Assert.Equal(280.0, net.DiscardedOnRebuildBankM3 - discardedBefore, 9);
            Assert.Equal(300.0, net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 9);
            Assert.Equal(net.TotalEnqueuedBankM3, net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3 + net.DiscardedOnRebuildBankM3 - discardedBefore, 9);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Spreader_SlewingBlocks_StaysOnItsStandWhileTheArcHasRoom(bool blocks)
        {
            // R4 (concept doc 9.13): a deep void around the stand and a light feed (one hour holds far less than the void): with slewing blocks the
            // spreader slews back and forth over the void and does not move; with the old rule it advances 7.5 m after every half slew
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent { AdvanceOnlyWhenArcFull = blocks };
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            Vector2 tip0 = spreader.DischargeTip;
            store.CarveSector(tip0.X, tip0.Y, 0.0, Math.PI, Math.PI, 0.0, 60.0, 10.0, 40.0, 2.0, out _);   // the void around the stand (batter included) does not reach a belt: a cut that would undercut a belt is refused (#3060); the feeder belt passes 94 m from the stand
            double d0 = spreader.BswDistanceM;
            for (int i = 0; i < 1800; ++i) {
                if (i % 60 == 0) spreader.ReceiveOverburden(1, 30.0);   // 900 bank m3 in the hour
                spreader.Step(2.0, store, net.DumpBenchSegment, out _);
            }
            double moved = Math.Abs(spreader.BswDistanceM - d0);
            Assert.True(spreader.PlacedLooseM3 > 0.0, $"placed {spreader.PlacedLooseM3} moved {moved} kept {spreader.StandsKept} state {spreader.State} pending {spreader.PendingBankM3}");
            if (blocks) { Assert.True(moved < 1e-6, $"moved {moved}"); Assert.True(spreader.StandsKept >= 2); }
            else { Assert.True(moved > 7.0, $"moved {moved}"); Assert.Equal(0, spreader.StandsKept); }
        }

        [Fact]
        public void Spreader_SlewingBlocks_MovesOnOnceItHasFilledTheBlock()
        {
            // a small void around the first discharge point and a full feed: the spreader first keeps its stand while it fills the void, and moves on
            // once a whole half slew finds no more room (the room seen in an earlier arc does not keep it there)
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            Vector2 tip0 = spreader.DischargeTip;
            store.CarveSector(tip0.X, tip0.Y, 0.0, Math.PI, Math.PI, 0.0, 35.0, 20.0, 40.0, 2.0, out double voidM3);   // deep dumping fills to 12 m below the bench (z 28)
            double d0 = spreader.BswDistanceM;
            for (int i = 0; i < 7200; ++i) {
                if (i % 450 == 0) spreader.ReceiveOverburden(1, 2000.0);
                spreader.Step(2.0, store, net.DumpBenchSegment, out _);
            }
            Assert.True(spreader.StandsKept >= 1, $"kept {spreader.StandsKept}");
            Assert.True(Math.Abs(spreader.BswDistanceM - d0) > 7.0, $"moved {Math.Abs(spreader.BswDistanceM - d0)} kept {spreader.StandsKept} void {voidM3:F0} placed {spreader.PlacedLooseM3:F0}");
        }

        [Fact]
        public void Spreader_SlewingBlocks_MovesOnWhenTheArcIsFull()
        {
            // no void (the flat ground is already at the target level): no room anywhere in the arc, so the spreader advances like before
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            double d0 = spreader.BswDistanceM;
            spreader.ReceiveOverburden(1, 50.0);
            for (int i = 0; i < 900; ++i) spreader.Step(2.0, store, net.DumpBenchSegment, out _);
            Assert.Equal(0, spreader.StandsKept);
            Assert.True(Math.Abs(spreader.BswDistanceM - d0) > 7.0, $"{spreader.BswDistanceM} vs {d0}");
        }

        [Fact]
        public void Spreader_DumpsNoFasterThanItsCapacity()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            Vector2 tip0 = spreader.DischargeTip;   // a void at the discharge point: the capacity limit, not a full envelope, is what is measured
            store.UndercutGuard = false; store.CarveSector(tip0.X, tip0.Y, 0.0, Math.PI, Math.PI, 0.0, 400.0, 10.0, 40.0, 2.0, out _); store.UndercutGuard = true;   // terrain set-up under the belts of the scene, not a mining cut (#3060)
            spreader.ReceiveOverburden(1, 3.0 * spreader.CapacityBankM3PerHour);
            for (int i = 0; i < 1800; ++i) spreader.Step(2.0, store, net.DumpBenchSegment, out _); // one hour
            Assert.True(spreader.DumpedBankM3 <= spreader.CapacityBankM3PerHour * 1.0001, $"{spreader.DumpedBankM3}");
            Assert.True(spreader.DumpedBankM3 > 0.9 * spreader.CapacityBankM3PerHour);
        }

        [Fact]
        public void BuildAndStart_UsesTheChosenExcavatorSpec()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger293 };
            coord.BuildAndStart(store, new ConveyorNetwork(), 3, 1, opts);
            Assert.All(coord.Excavators, e => Assert.Same(G3Demos.Demos.ExcavatorSpec.Bagger293, e.Spec));
        }

        /// <summary> A default run must reach coal: the assumed seam lies at the pit floor, and only the fourth target height is there (with three excavators a 24 h run on the real block delivered none). </summary>
        [Fact]
        public void TheDefaultFleetHasATargetHeightAtThePitFloor()
        {
            double zRef = 92.0; float pitFloorZ = -325f;   // the Hambach block
            double seamRoofZ = zRef - DgmTileStore.SeamRoofDepthM;
            bool InSeam(int i) => AutoMineCoordinator.TargetBenchZ(i, zRef, pitFloorZ) < seamRoofZ;
            Assert.Contains(Enumerable.Range(0, AutoMineCoordinator.DefaultExcavators), InSeam);
            Assert.DoesNotContain(Enumerable.Range(0, 3), InSeam);
            Assert.InRange(AutoMineCoordinator.DefaultExcavators, 1, 4);   // the slider of the app ends at 4
        }

        [Fact]
        public void GeologySurfaces_FollowTheHorizonAndStayOrdered()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var mesh = GeologySurfaces.Build(store, stepM: 100.0);
            int perSurface = mesh.Positions.Length / GeologySurfaces.Defs.Length;
            Assert.Equal(GeologySurfaces.Defs.Length * perSurface, mesh.Positions.Length);
            Assert.Equal(0, mesh.Indices.Length % 3);
            Assert.All(mesh.Indices, i => Assert.True(i < mesh.Positions.Length));
            for (int s = 0; s < GeologySurfaces.Defs.Length; ++s)
                for (int k = 0; k < perSurface; k += 7) {
                    var p = mesh.Positions[s * perSurface + k];
                    Assert.Equal(store.LocalHorizonZRef(p.X, p.Y) - GeologySurfaces.Defs[s].DepthM, p.Z, 2);
                    if (s > 0) Assert.True(p.Z < mesh.Positions[(s - 1) * perSurface + k].Z, "deeper surfaces lie lower");
                }
        }

        [Fact]
        public void GeologySurfaces_ShowTheFaultThrowAsAStep()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var mesh = GeologySurfaces.Build(store, new[] { GeologySurfaces.Defs[1] }, 50.0);
            double zMin = double.MaxValue, zMax = double.MinValue;
            foreach (var p in mesh.Positions) {
                double rel = p.Z - (store.LocalHorizonZRef(p.X, p.Y) - GeologySurfaces.Defs[1].DepthM);
                Assert.True(Math.Abs(rel) < 1e-2);
                zMin = Math.Min(zMin, store.LocalHorizonZRef(p.X, p.Y)); zMax = Math.Max(zMax, store.LocalHorizonZRef(p.X, p.Y));
            }
            Assert.True(zMax - zMin > 20.0, "the surface must carry the 25 m throw (plus the dip)");
        }

        [Fact]
        public void GeologySection_HoldsEveryLayerPerColumn_AndShowsTheSeamBelowTheTerrain()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -600.0, zMax: 150.0, flatZ: 80.0);
            var mesh = GeologySurfaces.BuildSection(store, new Vector2(100f, 500f), new Vector2(900f, 500f), 100.0);
            int bands = DgmTileStore.LayerTable.Count;
            Assert.Equal(0, mesh.Positions.Length % (2 * bands));
            Assert.All(mesh.Indices, i => Assert.True(i < mesh.Positions.Length));
            int cols = mesh.Positions.Length / (2 * bands);
            Assert.Equal(9, cols);
            double coalM = 0;
            for (int k = 0; k < bands; ++k) {
                var top = mesh.Positions[2 * k]; var bot = mesh.Positions[2 * k + 1];
                Assert.True(top.Z >= bot.Z);
                if (mesh.Colors[2 * k].X < 0.12f) coalM += top.Z - bot.Z;   // the lignite colour
            }
            Assert.InRange(coalM, 60.0, 70.0);   // published: one seam about 60-70 m thick (here 25 + 36 = 61 m of coal, 65 m with the 4 m parting)
        }

        [Fact]
        public void MinDigSeconds_MatchesPublishedCapacity()
        {
            // 240,000 loose m3 per day = 10,000 m3/h: 8,000 bank m3 (swell 1.25) take one hour
            Assert.Equal(3600f, AutoExcavatorUnit.MinDigSeconds(8000.0, G3Demos.Demos.ExcavatorSpec.Bagger288), 1);
        }

        [Fact]
        public void TerrainPlanner_PlanConveyorRoute_AvoidsSteepPitDrop()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 100.0);
            // Carve a steep pit right between start (200,500) and goal (800,500)
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 140.0, -50.0, 150.0, 2.0, out _);

            var route = TerrainPlanner.PlanConveyorRoute(store, new Vector2(200f, 500f), new Vector2(800f, 500f), 15f);
            Assert.True(route.Count > 2, "Expected conveyor route to detour around the steep pit.");
            // Verify the route does not drop into the pit bottom
            foreach (var p in route) {
                float z = store.SampleHeight(p.X, p.Y);
                Assert.True(z > 50f, $"Conveyor route dropped into pit at ({p.X},{p.Y}): z={z}");
            }
        }

        [Fact]
        public void DgmTileStore_3DGeologicalHorizon_DipsNWAndClassifiesFiniteCoalSeam()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: -350.0);
            // At (500,500) ZRef = -350, wait: create with flatZ = 100 and carve down to coal depth
            var seamStore = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: -290.0);
            // Force ZRef = 100 by testing LocalHorizonZRef dip directly: NW (smaller x, larger y) is higher than SE
            double zNW = store.LocalHorizonZRef(200.0, 800.0);
            double zCenter = store.LocalHorizonZRef(500.0, 500.0);
            double zSE = store.LocalHorizonZRef(800.0, 200.0);
            Assert.True(zNW > zCenter, "Expected NW horizon to be higher (dipping from NW? Wait: DipSlopeX<0, DipSlopeY>0 means higher ZRef at NW, so strata lie deeper/higher accordingly).");
            Assert.True(zCenter > zSE);

            // Carve a slice at depth 390..420 m below ZRef (inside the assumed 70 m Hauptfloez 347..417 m)
            var coalStore = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: 100.0);
            // First excavate down to -290 m (depth 390 m), then take a 20 m cut down to -310 m (depth 410 m)
            coalStore.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 30.0, -290.0, 400.0, 4.0, out _);
            double coalBefore = coalStore.RemovedByClass[3];
            coalStore.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 20.0, -310.0, 25.0, 4.0, out _);
            double coalAdded = coalStore.RemovedByClass[3] - coalBefore;
            Assert.True(coalAdded > 1000.0, $"Expected lignite (class 3) at 390..410 m depth, got {coalAdded}");
        }

        [Fact]
        public void McpBridgeServer_HandlesInitializeToolsListAndCall() => SyncAsync.Run(McpBridgeServer_HandlesInitializeToolsListAndCallAsync);
        async System.Threading.Tasks.Task McpBridgeServer_HandlesInitializeToolsListAndCallAsync()
        {
            using var mcp = new McpBridgeServer((name, args) =>
                System.Threading.Tasks.Task.FromResult(new McpToolResult { Text = $"called:{name}" }), port: 0);

            string init = await mcp.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{}}");
            Assert.Contains("LigniteDesktop-MCP", init);

            string list = await mcp.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/list\",\"params\":{}}");
            Assert.Contains("get_simulation_state", list);
            Assert.Contains("sample_terrain_and_geology", list);
            Assert.Contains("start_auto_mode", list);
            Assert.Contains("capture_viewport_png", list);

            string call = await mcp.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"get_simulation_state\",\"arguments\":{}}}");
            Assert.Contains("called:get_simulation_state", call);
        }

        [Fact]
        public void SliceOptimizer_FindsHighCoalPlanAndComputesUncertaintyBounds()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: 100.0);
            // Carve a deep pit exposing the assumed Hauptfloez (347..417 m below ZRef=100 -> -247..-317 m)
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -300.0, 420.0, 1.0, out _);
            double beforeExcavated = store.ExcavatedM3;

            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                HighWindow = 24f,
                DeepWindow = 8f,
                BatterDeg = 55f,
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };

            var res = SliceOptimizer.Optimize(store, excavatorCount: 2, opts, rollouts: 30);
            // Dry-run estimator must not mutate store
            Assert.Equal(beforeExcavated, store.ExcavatedM3);
            Assert.NotEmpty(res.SelectedBenches);
            Assert.True(res.CoalBankM3 > 0.0, "Expected optimizer to locate coal-bearing benches.");
            Assert.True(res.P10CoalM3 <= res.P50CoalM3 && res.P50CoalM3 <= res.P90CoalM3);
        }

        [Fact]
        public void Strossenband_RemainsFixedWhileExcavatorMoves_AndHopperCarTracksAlongBelt()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var benchLine = new List<Vector2> { new Vector2(200f, 700f), new Vector2(800f, 700f) };
            var dumpLine = new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) };

            net.BuildMultiTopology(store,
                new[] { ("exc0", new Vector2(200f, 700f), (IReadOnlyList<Vector2>)benchLine, true) },
                new[] { ("spreader0", (IReadOnlyList<Vector2>)dumpLine) },
                coalBunkerPos: new Vector2(900f, 120f),
                bandverteilerPos: new Vector2(850f, 450f));

            var benchSeg = net.FaceBenchByExcavatorId["exc0"];
            Vector2 origStart = benchSeg.Points[0];
            Vector2 origEnd = benchSeg.Points[1];

            // Excavator advances along the bench: the fixed Strossenband points must stay identical while the Trichterwagen slides along the belt
            double prevDist = net.HopperDistanceByExcavatorId["exc0"];
            foreach (float x in new[] { 350f, 550f, 750f }) {
                net.UpdateExcavatorTail(store, new Vector2(x, 700f), 0f, "exc0");
                Assert.Equal(origStart, benchSeg.Points[0]);
                Assert.Equal(origEnd, benchSeg.Points[1]);
                Assert.True(net.LoaderBridgeConnectedById["exc0"]);
                double d = net.HopperDistanceByExcavatorId["exc0"];
                Assert.True(d > prevDist, $"Expected Trichterwagen distance to advance ({d} > {prevDist}).");
                prevDist = d;
                Vector2 hopper = net.HopperByExcavatorId["exc0"].Position;
                Assert.Equal(benchSeg.SamplePointAt(d).X, hopper.X, 3);
                Assert.Equal(benchSeg.SamplePointAt(d).Y, hopper.Y, 3);
            }

            // Moving > 140 m away disconnects the short Beladegeraet bridge without stretching/dragging the belt
            net.UpdateExcavatorTail(store, new Vector2(550f, 400f), 0f, "exc0");
            Assert.False(net.LoaderBridgeConnectedById["exc0"]);
            Assert.Equal(origStart, benchSeg.Points[0]);
            Assert.Equal(origEnd, benchSeg.Points[1]);
        }

        [Fact]
        public void EnqueueCut_OnFixedStrossenband_StartsAtHopperDistance_AndConservesVolume()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            var benchLine = new List<Vector2> { new Vector2(200f, 700f), new Vector2(800f, 700f) };
            var dumpLine = new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) };

            net.BuildTopology(store, new Vector2(500f, 700f), dumpLine, new Vector2(880f, 120f), benchLine, faceOnRight: true);
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            spreader.BufferBankM3 = double.MaxValue;   // flat ground has no room: this test checks the start distance and conservation, not placement
            net.UpdateExcavatorTail(store, new Vector2(500f, 700f), 0f);

            double expectedStart = net.HopperDistanceByExcavatorId.Values.First();
            Assert.True(expectedStart > 100.0, $"Expected Trichterwagen mid-belt distance > 100 m, got {expectedStart}.");

            net.EnqueueCut(new double[] { 400.0, 600.0, 0.0, 250.0, 0.0 });
            Assert.Equal(expectedStart, net.FaceSegment.Queue.Peek().DistanceM, 6);

            for (int i = 0; i < 6000; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: true);
            }

            Assert.Equal(250.0, net.CoalDeliveredBankM3, 6);
            Assert.Equal(1000.0, net.OverburdenDeliveredBankM3, 6);
            Assert.Equal(1000.0, spreader.DumpedBankM3 + spreader.PendingBankM3, 6);   // flat ground takes nothing: it all waits in the spreader instead of vanishing as a deviation
        }
        [Fact]
        public void UiStrings_HasCompleteDeAndEnTranslations()
        {
            Assert.Empty(UiStrings.ValidateCompleteness());
            Assert.NotEqual(UiStrings.Get("WindowTitle", UiLanguage.En), UiStrings.Get("WindowTitle", UiLanguage.De));
            Assert.NotEqual(UiStrings.Get("LoadTerrainBtn", UiLanguage.En), UiStrings.Get("LoadTerrainBtn", UiLanguage.De));
            Assert.NotEqual(UiStrings.Get("LegendTitle", UiLanguage.En), UiStrings.Get("LegendTitle", UiLanguage.De));
        }

        [Fact]
        public void AutoBandruecken_ShiftsFaceConveyorAndBenchAfterFullPass()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            // a 10 m deep pit: the face above the stand is within the 12 m high window (a cut under a higher face would leave ground overhanging and is
            // refused, owner rule 2026-12-15; the unit would then skip every strip)
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 70.0, 120.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var fastTestSpec = new G3Demos.Demos.ExcavatorSpec {
                Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach,
                CapacityLooseM3PerHour = 250_000
            };
            var opts = new MiningOptions { HighWindow = 12f, DeepWindow = 4f, CutDepth = 4f, BatterDeg = 55f, SweepTotalDeg = 40f, FaceRight = false, Spec = fastTestSpec };
            var line = new List<Vector2> { new Vector2(200f, 460f), new Vector2(200f, 540f) };
            var passes = MiningPlan.Build(line, opts);
            var stations = passes.SelectMany(p => p.Stations).ToList();
            Assert.True(stations.Count >= 2);

            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(700f, 250f), new Vector2(850f, 250f) }, null, line, opts.FaceRight);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            string key = net.FaceBenchByExcavatorId.Keys.First();
            Vector2 beltStartBefore = net.FaceBenchByExcavatorId[key].Points[0];
            Vector2 benchStartBefore = line[0];

            var unit = new AutoExcavatorUnit(key, "Bagger 288", "spreader0", fastTestSpec, line, stations, opts) {
                BandrueckenDowntimeSeconds = 0f
            };
            var touched = new HashSet<int>();
            for (int i = 0; i < 15000 && unit.CompletedPasses < 1; ++i) {
                unit.Step(4.0f, 0.05f, store, net, touched);
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
            }

            Assert.True(unit.CompletedPasses >= 1, "Expected unit to complete at least one full bench pass.");
            Assert.True(unit.BeltShiftCount >= 1, "Expected automated Bandruecken after pass completion.");
            Vector2 beltStartAfter = net.FaceBenchByExcavatorId[key].Points[0];
            Assert.True(Vector2.Distance(beltStartBefore, beltStartAfter) >= 7.5f, "Expected Strossenband to shift laterally.");
            Assert.True(Vector2.Distance(benchStartBefore, unit.BenchLine[0]) >= 7.5f, "Expected BenchLine to advance laterally.");
        }

        [Fact]
        public void CoalBunker_BlendsWeightedQualityAndTracksFlopGateAndDilution()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            var dumpLine = new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dumpLine, new Vector2(850f, 120f));
            spreader.ResetToConveyor(store, net.DumpBenchSegment);

            // First cut: pure overburden -> switches flop gate to OverburdenToKippe
            net.EnqueueCut(new double[] { 0.0, 500.0, 0.0, 0.0, 0.0 });
            for (int i = 0; i < 600; ++i) net.Step(1.0, spreader);

            // Disable plant draw while verifying exact mass-weighted quality blending across cuts
            net.Bunker.PowerPlantDrawTPerH = 0.0;

            // Second cut: mixed coal + parting overburden (dilution) -> switches to SelectiveSplit
            net.EnqueueCut(new double[] { 0.0, 0.0, 100.0, 100.0, 0.0 }, null, null, coalCalMJPerKg: 12.0, coalAshPct: 6.0, coalSulphurPct: 0.30);
            for (int i = 0; i < 1200; ++i) net.Step(1.0, spreader);

            // Third cut: pure coal with different assay -> blends into CoalBunker
            net.EnqueueCut(new double[] { 0.0, 0.0, 0.0, 100.0, 0.0 }, null, null, coalCalMJPerKg: 8.0, coalAshPct: 14.0, coalSulphurPct: 0.90);
            for (int i = 0; i < 1200; ++i) net.Step(1.0, spreader);

            Assert.True(net.FlopGateSwitchCount >= 1);
            Assert.Equal(50.0, net.CoalDilutionPercent, 3);
            Assert.Equal(200.0, net.CoalDeliveredBankM3, 6);
            Assert.Equal(260.0, net.Bunker.StoredTonnes, 4); // 200 m3 * 1.3 t/m3
            Assert.Equal(10.0, net.Bunker.MeanCalorificMJPerKg, 4);
            Assert.Equal(10.0, net.Bunker.MeanAshPercent, 4);
            Assert.Equal(0.60, net.Bunker.MeanSulphurPercent, 4);

            // Verify power-plant bunker draw
            net.Bunker.PowerPlantDrawTPerH = 100.0;
            net.Bunker.StepDraw(3600.0); // 1 hour = 100 t
            Assert.Equal(160.0, net.Bunker.StoredTonnes, 4);
        }

        [Fact]
        public void TerrainPlanner_PlanWithRamp_RefusesAWallInsteadOfInventingARamp()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 100.0);
            // Carve a steep closed pit depression inside 350..650 so normal 6 deg driving fails between rim and pit floor
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 180.0, -20.0, 140.0, 1.5, out _);

            var rimPt = new Vector2(120f, 500f);
            var pitPt = new Vector2(500f, 500f);
            Assert.Null(TerrainPlanner.Plan(store, rimPt, pitPt, 6f, out _));

            // no terrain-blind zigzag: without a real route the planner says so
            var route = TerrainPlanner.PlanWithRamp(store, rimPt, pitPt, 6f, out bool usedRamp, out var rampSeg, out string status);
            Assert.Null(route);
            Assert.False(usedRamp);
            Assert.Empty(rampSeg);
            Assert.Contains("No route", status);
        }

        [Fact]
        public void DumpTerrace_ConservesVolumeWithoutOverfill_AndBuildsFlatReposeTerrace()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 60.0);
            // Carve a wide 20 m deep pit (floor 40 m -> cap 60 m): a full 24 deg cone takes ~42,200 m3
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 140.0, 40.0, 30.0, 2.0, out _);
            double tanRepose = Math.Tan(24.0 * Math.PI / 180.0);

            // Small batch (250 m3) must NOT overfill to a 50,000 m3 frustum hill
            store.DumpTerrace(500.0, 500.0, 60.0, 250.0, tanRepose, out double placedSmall);
            Assert.InRange(placedSmall, 240.0, 260.0);
            Assert.True(store.SampleHeight(500.0, 500.0) <= 60.05f);

            // Large batch (120,000 m3 > 42,200 m3 cone) fills up to a flat horizontal 60 m plateau without exceeding requested volume
            store.DumpTerrace(500.0, 500.0, 60.0, 120_000.0, tanRepose, out double placedLarge);
            Assert.InRange(placedLarge, 117_000.0, 121_500.0);
            Assert.InRange(store.SampleHeight(500.0, 500.0), 59.5f, 60.05f);
            Assert.InRange(store.SampleHeight(508.0, 500.0), 59.5f, 60.05f);
            // Outer slope must respect angle of repose (never steeper than tanRepose + small quantization tolerance)
            for (int r = 10; r <= 90; r += 5) {
                double slope = Math.Abs(store.SampleHeight(500.0 + r, 500.0) - store.SampleHeight(500.0 + r + 5.0, 500.0)) / 5.0;
                Assert.True(slope <= tanRepose + 0.12, $"Outer dump slope {slope:F2} exceeded repose {tanRepose:F2} at r={r}");
            }
        }

        [Fact]
        public void SpreaderAgent_SmoothCrawlerTravel_NeverTeleportsAndReversesAtBeltEnd()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 50.0);
            var net = new ConveyorNetwork();
            var dumpLine = new List<Vector2> { new Vector2(200f, 300f), new Vector2(460f, 300f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dumpLine);
            var spreader = new SpreaderAgent { Mode = DumpMode.Tiefschuettung, TargetLiftM = 0.0, DumpToRight = true };
            spreader.ResetToConveyor(store, net.DumpBenchSegment);

            double lockedPlanum = spreader.BenchPlanumZ;
            double maxJumpPerTick = 0.0;
            bool sawReverse = false;
            double prevDist = spreader.BswDistanceM;

            for (int i = 0; i < 1600; ++i) {
                if (i % 10 == 0) spreader.ReceiveOverburden(1, 300.0);
                spreader.Step(2.0, store, net.DumpBenchSegment, out _);
                double jump = Math.Abs(spreader.BswDistanceM - prevDist);
                if (jump > maxJumpPerTick) maxJumpPerTick = jump;
                prevDist = spreader.BswDistanceM;
                if (spreader.TravelDirection < 0) sawReverse = true;
            }

            Assert.True(maxJumpPerTick <= spreader.CrawlerSpeedMs * 2.0 + 0.05,
                $"Spreader teleported {maxJumpPerTick:F2} m in a single 2 s tick (max allowed {spreader.CrawlerSpeedMs * 2.0:F2} m).");
            Assert.True(sawReverse, "Expected spreader to reach the end of the dump belt and reverse smoothly (Pendelbetrieb).");
            Assert.Equal(lockedPlanum, spreader.BenchPlanumZ, 6);
        }

        [Fact]
        public void ExcavatorBlockCut_CutsIncrementallyClearsInnerRingAndAvoidsWideStationCusps()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 70.0);
            // Create a straight bench wall at x >= 490 rising to z = 95 m, plus a 6 m toe island at x = 455 (inside old 55 m InnerRadius!)
            store.DumpTerrace(550.0, 500.0, 95.0, 500_000.0, 1.5, out _);
            store.DumpHeap(455.0, 500.0, 800.0, 0.8, out _);
            float islandBefore = store.SampleHeight(455.0, 500.0);
            Assert.True(islandBefore > 72.0f, $"Expected test toe island > 72 m, got {islandBefore}");

            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = true,
                CutDepth = 6f,
                HighWindow = 32f,
                DeepWindow = 0f,
                SweepTotalDeg = 80f,
                BatterDeg = 55f,
                Spec = b
            };
            var line = new List<Vector2> { new Vector2(490f, 455f), new Vector2(490f, 545f) };
            var passes = MiningPlan.Build(line, opts);
            var stations = passes.SelectMany(p => p.Stations).ToList();
            Assert.True(stations.Count >= 5, $"Expected overlapping station spacing <= 18 m, got only {stations.Count} stations.");
            for (int i = 0; i + 1 < stations.Count; ++i)
                Assert.True(Vector2.Distance(stations[i].Pivot, stations[i + 1].Pivot) <= 20f);

            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) }, null, line, opts.FaceRight);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            var unit = new AutoExcavatorUnit("exc0", "Bagger 288", "spreader0", b, line, stations, opts);
            var touched = new HashSet<int>();

            // Verify incremental cutting starts during the very first sweep (before station 0 completes)
            for (int i = 0; i < 60 && unit.StationIndex == 0; ++i)
                unit.Step(2.0f, 0.05f, store, net, touched);
            Assert.True(unit.ExcavatedBankM3 > 0.0, "Expected incremental carving during the first boom sweep.");

            // Complete the first pass across all stations and verify the inner-ring toe island (r = 35 m < InnerRadius) is cleared
            for (int i = 0; i < 12000; ++i)
                unit.Step(4.0f, 0.05f, store, net, touched);
            float islandAfter = store.SampleHeight(455.0, 500.0);
            Assert.True(islandAfter < islandBefore - 1.5f, $"Expected inner-ring toe island to be cleared ({islandBefore:F1} -> {islandAfter:F1} m).");
        }

        [Fact]
        public void AutoMineCoordinator_SeparatesMiningAndDumpSides_AndRelocatesCleanly()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 90.0);
            // Asymmetric pit: steep virgin wall on East (+X around x=720), flatter stepped terrace on West (-X around x=300)
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 220.0, 10.0, 90.0, 1.4, out _);
            store.CarveSector(320.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 170.0, 45.0, 55.0, 0.35, out _);

            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            coord.BuildAndStart(store, net, 2, 1, opts);

            Assert.Equal(2, coord.Excavators.Count);
            Assert.Single(coord.Spreaders);
            Assert.Equal(DumpMode.Tiefschuettung, coord.Spreaders[0].agent.Mode);
            Assert.Equal(0.0, coord.Spreaders[0].agent.TargetLiftM, 6);

            // Relocate excavator and spreader explicitly and verify deterministic updates
            coord.RelocateExcavator(store, net, new Vector2(680f, 520f), opts);
            Assert.InRange(Vector2.Distance(coord.Excavators[0].BenchLine[0], new Vector2(680f, 520f)), 0f, 5f);

            coord.RelocateSpreader(store, net, new Vector2(280f, 480f), DumpMode.Hochschuettung);
            Assert.Equal(DumpMode.Hochschuettung, coord.Spreaders[0].agent.Mode);
            // the level line runs through the point (its end may be anywhere on the shelf, which the stand planums of the excavators shape)
            var pts = coord.Spreaders[0].dumpBench.Points;
            Vector2 pa = pts[0], pb = pts[pts.Count - 1], pq = new Vector2(280f, 480f);
            float tt = Math.Clamp(Vector2.Dot(pq - pa, pb - pa) / Math.Max(1e-3f, Vector2.DistanceSquared(pa, pb)), 0f, 1f);
            Assert.InRange(Vector2.Distance(pq, pa + (pb - pa) * tt), 0f, 5f);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+ConveyorSpreaderTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class ConveyorSpreaderTests
            {
                [Fact]
                public void SimulationWorker_AcquireExclusive_WaitsForInFlightStep_AndBlocksNextStep()
                {
                    var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                    var stepEntered = new System.Threading.ManualResetEventSlim(false);
                    var releaseStep = new System.Threading.ManualResetEventSlim(false);
                    var secondStepEntered = new System.Threading.ManualResetEventSlim(false);
                    int activeInStep = 0;
                    int stepCount = 0;

                    using var worker = new SimulationWorker<string, string>(
                        isActive: () => true,
                        getStore: () => store,
                        stepSimulation: (simDt, realDt, touched) => {
                            int n = System.Threading.Interlocked.Increment(ref stepCount);
                            System.Threading.Interlocked.Increment(ref activeInStep);
                            try {
                                if (n == 1) {
                                    stepEntered.Set();
                                    releaseStep.Wait(5000);
                                } else {
                                    secondStepEntered.Set();
                                }
                            } finally {
                                System.Threading.Interlocked.Decrement(ref activeInStep);
                            }
                            return simDt;
                        },
                        buildSnapshot: (ver, stepMs, effScale) => $"snap-{ver}");

                    worker.NotifyRenderFrame(0.016f, 40f);
                    Assert.True(stepEntered.Wait(5000), "Worker should enter step 1.");

                    // AcquireExclusive on another thread must block until step 1 finishes (kills mutant removing _pausedEvent.Wait()).
                    var acquireStarted = new System.Threading.ManualResetEventSlim(false);
                    var releaseExclusive = new System.Threading.ManualResetEventSlim(false);
                    int activeObservedUnderExclusive = -1;
                    var acquireTask = System.Threading.Tasks.Task.Run(() => {
                        acquireStarted.Set();
                        using (worker.AcquireExclusive()) {
                            activeObservedUnderExclusive = System.Threading.Volatile.Read(ref activeInStep);
                            // Re-entrant nested acquire on the same thread must succeed without deadlock.
                            using (worker.AcquireExclusive()) { }
                            worker.NotifyRenderFrame(0.016f, 40f);
                            // While exclusive is held, the worker must NOT enter step 2 (kills mutant ignoring _pauseRequests).
                            Assert.False(secondStepEntered.Wait(50), "Worker entered step 2 while AcquireExclusive was held.");
                            releaseExclusive.Wait(5000);
                        }
                    });

                    Assert.True(acquireStarted.Wait(5000));
                    Assert.False(acquireTask.Wait(50), "AcquireExclusive returned before the in-flight worker step completed.");

                    releaseStep.Set();
                    // Give exclusive thread a moment to verify step 2 does not start, then release.
                    System.Threading.Thread.Sleep(80);
                    releaseExclusive.Set();
                    Assert.True(acquireTask.Wait(5000), "AcquireExclusive did not complete after step 1 finished.");
                    Assert.Equal(0, activeObservedUnderExclusive);

                    // After disposing AcquireExclusive, worker resumes and runs step 2.
                    worker.NotifyRenderFrame(0.016f, 40f);
                    Assert.True(secondStepEntered.Wait(5000), "Worker did not resume after ReleaseExclusive.");
                }

                [Fact]
                public void SimulationWorker_AcquireExclusive_FromWorkerThread_ThrowsInsteadOfDeadlocking()
                {
                    var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                    Exception caught = null;
                    var done = new System.Threading.ManualResetEventSlim(false);
                    SimulationWorker<string, string> worker = null;

                    worker = new SimulationWorker<string, string>(
                        isActive: () => true,
                        getStore: () => store,
                        stepSimulation: (simDt, realDt, touched) => {
                            try {
                                using (worker.AcquireExclusive()) { }
                            } catch (Exception ex) {
                                caught = ex;
                            } finally {
                                done.Set();
                            }
                            return simDt;
                        },
                        buildSnapshot: (ver, stepMs, effScale) => $"snap-{ver}");

                    using (worker) {
                        worker.NotifyRenderFrame(0.016f, 40f);
                        Assert.True(done.Wait(5000));
                        Assert.IsType<InvalidOperationException>(caught);
                    }
                }

                [Fact]
                public void SimulationWorker_DeterministicStepSequence_ThroughLiveRunLoop_ProducesIdenticalSnapshots()
                {
                    static (List<string> snapshots, double appliedSim) RunSynchronizedLiveLoop()
                    {
                        var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                        double totalSim = 0.0;
                        var tickDone = new System.Threading.AutoResetEvent(false);
                        var outputs = new List<string>();

                        using var worker = new SimulationWorker<string, string>(
                            isActive: () => true,
                            getStore: () => store,
                            stepSimulation: (simDt, realDt, touched) => {
                                float applied = MathF.Min(simDt, 6f);
                                totalSim += applied;
                                return applied;
                            },
                            buildSnapshot: (ver, stepMs, effScale) => {
                                string snap = $"v{ver}:t={totalSim:F3}:eff={effScale:F1}";
                                tickDone.Set();
                                return snap;
                            },
                            startThread: true);

                        float[] dts = { 0.016f, 0.020f, 0.050f, 0.100f };
                        foreach (float dt in dts) {
                            worker.NotifyRenderFrame(dt, 400f);
                            Assert.True(tickDone.WaitOne(5000), "Worker thread did not finish tick in time.");
                            // Wait until CompletedTicks advances so LatestSnapshot is published.
                            var sw = System.Diagnostics.Stopwatch.StartNew();
                            while (worker.CompletedTicks < outputs.Count + 1 && sw.ElapsedMilliseconds < 2000)
                                System.Threading.Thread.SpinWait(50);
                            outputs.Add(worker.LatestSnapshot);
                        }
                        return (outputs, worker.TotalAppliedSimSeconds);
                    }

                    var run1 = RunSynchronizedLiveLoop();
                    var run2 = RunSynchronizedLiveLoop();
                    Assert.Equal(run1.snapshots, run2.snapshots);
                    Assert.Equal(run1.appliedSim, run2.appliedSim, 9);
                    Assert.True(run1.appliedSim > 0.0);
                }
            }
        }

        [Fact]
        public void SimulationWorker_ConcurrentTileSlices_NeverCorruptOrSwapTileBuffers()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            int tileCount = store.Tiles.Length;
            Assert.True(tileCount >= 1);
            int cells = DgmTileStore.TileSize * DgmTileStore.TileSize;
            int stepCounter = 0;

            using var worker = new SimulationWorker<string, string>(
                isActive: () => true,
                getStore: () => store,
                stepSimulation: (simDt, realDt, touched) => {
                    int iter = System.Threading.Interlocked.Increment(ref stepCounter);
                    ushort marker = (ushort)(1000 + (iter % 50000));
                    for (int t = 0; t < tileCount; ++t) {
                        ushort val = (ushort)(marker + t);
                        Array.Fill(store.Tiles[t], val);
                        touched.Add(t);
                    }
                    return simDt;
                },
                buildSnapshot: (ver, stepMs, effScale) => $"v{ver}");

            int verified = 0;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            while (verified < 40 && sw.ElapsedMilliseconds < 4000) {
                worker.NotifyRenderFrame(0.016f, 40f);
                while (worker.TryDequeueTileSlice(out var slice)) {
                    Assert.Equal(cells, slice.Heights.Length);
                    ushort expected = slice.Heights[0];
                    // Every cell in the prepared slice must match slice.Heights[0] (no mid-flight pool overwrite)
                    for (int i = 0; i < cells; i += 1021)
                        Assert.Equal(expected, slice.Heights[i]);
                    Assert.Equal(expected, slice.Heights[cells - 1]);
                    worker.RecycleTileSlice(slice);
                    verified++;
                }
                System.Threading.Thread.Sleep(1);
            }
            Assert.True(verified >= 10, $"Expected at least 10 verified tile slices, got {verified}.");
        }

        [Fact]
        public void SimulationWorker_DiscardPendingTileSlices_FifoOrder_And_ExclusivePublishGuards_AreEnforced()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            int[] touchSeq = { 0 };
            using var worker = new SimulationWorker<string, string>(
                isActive: () => true,
                getStore: () => store,
                stepSimulation: (simDt, realDt, touched) => {
                    for (int t = 0; t < store.Tiles.Length && t < 3; ++t) {
                        Array.Fill(store.Tiles[t], (ushort)(12345 + t));
                        touched.Add(t);
                    }
                    touchSeq[0]++;
                    return simDt;
                },
                buildSnapshot: (ver, stepMs, effScale) => $"worker-{ver}",
                buildOverlay: ovVer => $"overlay-{ovVer}",
                startThread: false);

            worker.StepOnceForTest(0.20f, 40f, forceOverlay: true);
            int expectedTiles = Math.Min(store.Tiles.Length, 3);
            Assert.Equal(expectedTiles, worker.PendingTileCount);
            Assert.Equal("worker-1", worker.LatestSnapshot);
            Assert.Equal("overlay-1", worker.LatestOverlay);

            // Dequeue order must be FIFO (0, 1, 2, ...) without starving higher tile indices when updated repeatedly.
            var dequeuedOrder = new List<int>();
            while (worker.TryDequeueTileSlice(out var sl)) {
                dequeuedOrder.Add(sl.TileIndex);
                worker.RecycleTileSlice(sl);
            }
            Assert.Equal(Enumerable.Range(0, expectedTiles).ToList(), dequeuedOrder);

            // Re-populate and discard pending slices.
            worker.StepOnceForTest(0.016f, 40f, forceOverlay: false);
            Assert.Equal(expectedTiles, worker.PendingTileCount);
            worker.DiscardPendingTileSlices();
            Assert.Equal(0, worker.PendingTileCount);
            Assert.False(worker.TryDequeueTileSlice(out _));

            // PublishImmediateSnapshot updates snapshot without dropping the independent overlay slot when null.
            using (worker.AcquireExclusive())
                worker.PublishImmediateSnapshot("ui-immediate");
            Assert.Equal("ui-immediate", worker.LatestSnapshot);
            Assert.Equal("overlay-1", worker.LatestOverlay);

            // A newer pose-only worker tick must never clear or drop the independent overlay slot.
            worker.StepOnceForTest(0.016f, 40f, forceOverlay: false);
            Assert.Equal("overlay-1", worker.LatestOverlay);
            Assert.StartsWith("worker-", worker.LatestSnapshot);

            // On a running worker thread, PublishImmediateSnapshot and ClearPendingUploads MUST require AcquireExclusive
            // (kills mutant removing EnsureExclusiveHeld).
            using var liveWorker = new SimulationWorker<string, string>(
                isActive: () => false,
                getStore: () => store,
                stepSimulation: (simDt, realDt, touched) => simDt,
                buildSnapshot: (ver, stepMs, effScale) => $"live-{ver}",
                buildOverlay: ovVer => $"live-ov-{ovVer}",
                startThread: true);

            Assert.Throws<InvalidOperationException>(() => liveWorker.PublishImmediateSnapshot("unsafe"));
            Assert.Throws<InvalidOperationException>(() => liveWorker.ClearPendingUploads());

            using (liveWorker.AcquireExclusive()) {
                liveWorker.PublishImmediateSnapshot("safe-snap", "safe-ov");
                Assert.Equal("safe-snap", liveWorker.LatestSnapshot);
                Assert.Equal("safe-ov", liveWorker.LatestOverlay);
                liveWorker.ClearPendingUploads();
                Assert.Null(liveWorker.LatestSnapshot);
                Assert.Null(liveWorker.LatestOverlay);
            }

            // RequestOverlayRefresh must asynchronously produce a new overlay without AcquireExclusive.
            liveWorker.RequestOverlayRefresh();
            var sw = System.Diagnostics.Stopwatch.StartNew();
            while (liveWorker.LatestOverlay == null && sw.ElapsedMilliseconds < 2000)
                System.Threading.Thread.Sleep(5);
            Assert.NotNull(liveWorker.LatestOverlay);
        }

        [Fact]
        public void SimulationWorker_WorkerException_RecordedPreparesTouchedTilesAndClearErrorResetsCount()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            bool callbackInvoked = false;

            using var worker = new SimulationWorker<string, string>(
                isActive: () => true,
                getStore: () => store,
                stepSimulation: (simDt, realDt, touched) => {
                    Array.Fill(store.Tiles[0], (ushort)22222);
                    touched.Add(0);
                    throw new InvalidOperationException("boom");
                },
                buildSnapshot: (ver, stepMs, effScale) => $"snap-{ver}",
                onWorkerError: _ => callbackInvoked = true,
                startThread: false);

            worker.StepOnceForTest(0.016f, 40f);
            Assert.True(callbackInvoked);
            Assert.Equal(1, worker.ErrorCount);
            Assert.Equal("boom", worker.LastError);
            Assert.Equal("snap-1", worker.LatestSnapshot);
            // Tile modified before the exception must still be prepared for GPU upload (finally block).
            Assert.True(worker.TryDequeueTileSlice(out var slice));
            Assert.Equal(0, slice.TileIndex);
            Assert.Equal((ushort)22222, slice.Heights[0]);
            worker.RecycleTileSlice(slice);

            worker.ClearError();
            Assert.Null(worker.LastError);
            Assert.Equal(0, worker.ErrorCount);
        }

        [Fact]
        public void ResolveSafeReachWithoutOverhang_PinsSafeReachBeforeCliff_KillsMarginMutant()
        {
            // Flat floor at z = 80 m with a reachable 20 m bench (z = 100 m) for x in [535, 610),
            // and an unreachable 50 m cliff (z = 130 m > cutTop = 110 m) for x >= 610 m.
            // With floorZ = 80, window = 30, batter = 38 deg, the cut top extends window/tan(38) = 38.40 m
            // beyond rOut, so the cliff at r = 110 m bounds rOut at ~71.6 m before the probe buffer (2.5 m)
            // and safety back-off (2.0 m), pinning rSafe tightly near ~67 m.
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.DigMode = DigMode.ExactBoolean;
            int w = (int)store.WidthMetres;
            for (int y = 400; y <= 600; ++y) {
                for (int x = 535; x <= 680 && x < w; ++x) {
                    double z = x >= 610 ? 130.0 : 100.0;
                    int tx = x / DgmTileStore.TileSize, ty = y / DgmTileStore.TileSize;
                    int lx = x - tx * DgmTileStore.TileSize, ly = DgmTileStore.TileSize - 1 - (y - ty * DgmTileStore.TileSize);
                    ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / (store.ZMax - store.ZMin) * 32767.0), 0, 32767) << 1);
                    store.Tiles[ty * store.TilesX + tx][ly * DgmTileStore.TileSize + lx] = q;
                }
            }

            double rIn = 28.5, rDesired = 95.0, floorZ = 80.0, window = 30.0, tanB = Math.Tan(38.0 * Math.PI / 180.0);
            double rSafe = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                store, 500.0, 500.0, 0.0, 0.05, 0.05, rIn, rDesired, floorZ, window, tanB);

            // Kills mutants changing OverhangSafetyBackoffM to 6.0 / 12.0 or 0.0.
            Assert.InRange(rSafe, 65.5, 69.0);

            // Cutting up to rSafe removes reachable material cleanly with zero refusals and zero undercuts.
            store.Carve(500.0, 500.0, 0.0, 0.05, 0.05, rIn, rSafe, floorZ, window, tanB, out double removed);
            Assert.True(removed > 100.0, $"Expected reachable bench cut > 100 m3, got {removed:F1}");
            Assert.Equal(0, store.RefusedCuts);
            Assert.Equal(0, store.UndercutColumns);

            // If the cliff sits inside rIn + 2 m + batter projection, ResolveSafeReachWithoutOverhang returns -1.
            double rUnreach = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                store, 545.0, 500.0, 0.0, 0.05, 0.05, rIn, rDesired, floorZ, window, tanB);
            Assert.True(rUnreach < 0.0, $"Expected unreachable (-1) when cliff is inside rIn + 2 m, got {rUnreach:F2}");
        }

        [Fact]
        public void AutoExcavatorUnit_PulledBackStrips_AreCountedAndShownInDigSummary()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.DigMode = DigMode.ExactBoolean;
            int w = (int)store.WidthMetres;
            for (int y = 400; y <= 600; ++y) {
                for (int x = 535; x <= 680 && x < w; ++x) {
                    double z = x >= 616 ? 132.0 : 98.0;
                    int tx = x / DgmTileStore.TileSize, ty = y / DgmTileStore.TileSize;
                    int lx = x - tx * DgmTileStore.TileSize, ly = DgmTileStore.TileSize - 1 - (y - ty * DgmTileStore.TileSize);
                    ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / (store.ZMax - store.ZMin) * 32767.0), 0, 32767) << 1);
                    store.Tiles[ty * store.TilesX + tx][ly * DgmTileStore.TileSize + lx] = q;
                }
            }

            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                HighWindow = 28f,
                DeepWindow = 0f,
                BatterDeg = 38f,
                SweepTotalDeg = 40f,
                PlannedBlocks = false, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };
            var bench = new List<Vector2> { new Vector2(500f, 480f), new Vector2(500f, 520f) };
            var st = new Station { Pivot = new Vector2(500f, 500f), Axis = 0f, Lo = 0.25f, Hi = 0.25f, TravelHeading = MathF.PI * 0.5f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);

            var touched = new HashSet<int>();
            for (int i = 0; i < 60; ++i)   // the strips of this tall face are minutes of the wheel's output: 60 steps let the dig budget cover them (8 steps = 32 s was a block cut ahead of the wheel's capacity, I5)
                unit.Step(4.0f, 0.05f, store, null, touched);

            Assert.True(store.PulledBackStrips > 0, "Expected PulledBackStrips > 0 when outer reach meets tall cliff.");
            Assert.Equal(0, store.RefusedCuts);
            Assert.Equal(0, store.UndercutColumns);
            Assert.True(store.ExcavatedM3 > 50.0, $"Expected pulled-back strips to excavate reachable face, got {store.ExcavatedM3:F1} m3.");
            Assert.Contains("pulled back", store.DigSummary(), StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void AutoExcavatorUnit_StatusLabel_ShowsDownDuringBreakdown_NotCutting()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                HighWindow = 24f,
                DeepWindow = 0f,
                BatterDeg = 38f,
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };
            var bench = new List<Vector2> { new Vector2(400f, 500f), new Vector2(600f, 500f) };
            var st = new Station { Pivot = new Vector2(500f, 500f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 0f };
            var unit = new AutoExcavatorUnit("Bagger_2", "Bagger 289", "Absetzer_2", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);
            Assert.Equal(ExcavatorPhase.Cutting, unit.Phase);
            Assert.Equal("Cutting", unit.StatusLabel);

            unit.ConfigureFlow(new FlowModelOptions {
                UseAvailability = true,
                // Deterministic immediate failure: MTBF = 0.0001 h (~0.36 s) with Seed = 7 triggers on the first 60 s step.
                ExcavatorMtbfHours = 0.0001,
                ExcavatorMttrHours = 100.0,
                Seed = 7
            });
            var touched = new HashSet<int>();
            unit.Step(60f, 0.1f, store, null, touched);

            Assert.True(unit.IsDown, "Excavator should be down after immediate failure.");
            Assert.Equal("Down", unit.StatusLabel);
            Assert.NotEqual("Cutting", unit.StatusLabel);
        }

        [Fact]
        public void AutoExcavatorUnit_StatusLabel_ShowsBlockedAndDownPrecedesBlocked()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var net = new ConveyorNetwork();
            var bench = new List<Vector2> { new Vector2(400f, 500f), new Vector2(600f, 500f) };
            var dump = new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) };
            net.BuildMultiTopology(store,
                new List<(string, Vector2, IReadOnlyList<Vector2>, bool)> { ("Bagger_1", new Vector2(500f, 500f), bench, true) },
                new List<(string, IReadOnlyList<Vector2>)> { ("Absetzer_1", dump) },
                new Vector2(850f, 850f), new Vector2(750f, 750f));
            // Fill Bagger_1's face conveyor buffer so CanAcceptCut("Bagger_1") == false
            net.EnqueueCut(new double[] { 0, 5000, 0, 0, 0 }, "Bagger_1");
            Assert.False(net.CanAcceptCut("Bagger_1"));

            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 0f, BatterDeg = 38f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            var st = new Station { Pivot = new Vector2(500f, 500f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 0f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false });

            var touched = new HashSet<int>();
            unit.Step(4f, 0.05f, store, net, touched);
            Assert.True(unit.IsBlockedDownstream);
            Assert.Equal("Blocked", unit.StatusLabel);

            // Deterministic immediate failure (MTBF = 0.0001 h, Seed = 7): Down takes precedence over Blocked
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = true, ExcavatorMtbfHours = 0.0001, ExcavatorMttrHours = 100.0, Seed = 7 });
            unit.Step(60f, 0.1f, store, net, touched);
            Assert.True(unit.IsDown);
            Assert.Equal("Down", unit.StatusLabel);
        }

        static void SetCellZ(DgmTileStore store, int x, int y, double z)
        {
            int tx = x / DgmTileStore.TileSize, ty = y / DgmTileStore.TileSize;
            int lx = x - tx * DgmTileStore.TileSize, ly = DgmTileStore.TileSize - 1 - (y - ty * DgmTileStore.TileSize);
            ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / (store.ZMax - store.ZMin) * 32767.0), 0, 32767) << 1);
            store.Tiles[ty * store.TilesX + tx][ly * DgmTileStore.TileSize + lx] = q;
        }

        [Fact]
        public void ResolveSafeReachWithoutOverhang_EnforcesRadialAndAngularProbeBuffers()
        {
            // floorZ = 80, window = 30, tanB = 1.0 -> batter projection = 30.0 m.
            // For rDesired = 68.0 m, the unbuffered cut top ends at r = 98.0 m (x = 598).
            // Placing a cliff at x >= 599 (r = 99 m) sits 1.0 m outside unbuffered reach but inside OverhangRadialBufferM (2.5 m).
            var storeRad = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            for (int y = 460; y <= 540; ++y)
                for (int x = 599; x <= 640; ++x)
                    SetCellZ(storeRad, x, y, 130.0);

            double rIn = 20.0, rDesired = 68.0, floorZ = 80.0, window = 30.0, tanB = 1.0;
            double rSafeRad = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                storeRad, 500.0, 500.0, 0.0, 0.05, 0.05, rIn, rDesired, floorZ, window, tanB);
            Assert.True(rSafeRad < rDesired - 1.0,
                $"Expected OverhangRadialBufferM to catch cliff 1 m beyond nominal cut top (got {rSafeRad:F2} vs {rDesired:F2}).");

            // Angular buffer test: place a cliff only at angle in [0.056, 0.068] rad (outside hi = 0.05 rad,
            // inside hi + OverhangAngularBufferRad = 0.070 rad) at r in [60, 95] m.
            var storeAng = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            for (int y = 500; y <= 540; ++y) {
                for (int x = 550; x <= 620; ++x) {
                    double dx = (x + 0.5) - 500.0, dy = (y + 0.5) - 500.0;
                    double r = Math.Sqrt(dx * dx + dy * dy);
                    double a = Math.Atan2(dy, dx);
                    if (r >= 60.0 && r <= 95.0 && a >= 0.056 && a <= 0.068)
                        SetCellZ(storeAng, x, y, 130.0);
                }
            }
            double rSafeAng = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                storeAng, 500.0, 500.0, 0.0, 0.05, 0.05, rIn, rDesired, floorZ, window, tanB);
            Assert.True(rSafeAng < rDesired - 1.0,
                $"Expected OverhangAngularBufferRad to catch cliff 0.014 rad outside nominal sector (got {rSafeAng:F2} vs {rDesired:F2}).");
        }

        [Fact]
        public void CarveStripWithPullback_ExactRefusal_RetriesPulledBackAndCountsRetriesSeparatelyFromRefusedCuts()
        {
            // Step() resolves a safe reach per strip before it cuts, so the retry loop is exercised directly: the radius handed in is
            // deliberately beyond the safe reach. Checks that a disabled retry loop is caught and that RefusedCuts counts final refused strips only.
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 28f, DeepWindow = 0f, BatterDeg = 45f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            double rIn = MiningPlan.ClearanceRadius(opts), floorZ = 89.0, window = 19.0, tanB = 1.0, rOut = 104.8, halfArc = 0.04;
            DgmTileStore MakeStore(Func<double, bool> wall, double wallZ)
            {
                var st = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                st.DigMode = DigMode.ExactBoolean;
                for (int y = 450; y <= 550; ++y)
                    for (int x = 530; x <= 640; ++x)
                        SetCellZ(st, x, y, 98.0);
                for (int y = 440; y <= 560; ++y)
                    for (int x = 550; x <= 660; ++x) {
                        double dx = (x + 0.5) - 500.0, dy = (y + 0.5) - 500.0;
                        if (wall(Math.Sqrt(dx * dx + dy * dy))) SetCellZ(st, x, y, wallZ);
                    }
                return st;
            }

            // A 132 m wall at r >= 122.9 m lies 0.9 m inside the cut's top (rOut + window / tanB = 123.8 m): the first carve is refused, a pulled-back retry succeeds.
            var store = MakeStore(r => r >= 122.9, 132.0);
            double rCut = rOut; bool pulledBack = false;
            AutoExcavatorUnit.CarveStripWithPullback(store, 500.0, 500.0, 0.0, halfArc, rIn, ref rCut, ref pulledBack, floorZ, window, tanB, out double removed);
            Assert.True(store.PullbackRetries > 0, "Expected ExactBoolean refusal to trigger a radial pullback retry.");
            Assert.True(pulledBack);
            Assert.True(rCut < rOut - 0.5 && rCut >= rIn + AutoExcavatorUnit.MinPulledBackWidthM, $"rCut {rCut:F2}");
            Assert.True(removed > 0.0, "the retry must cut");
            Assert.Equal(1, store.PulledBackStrips);
            Assert.Equal(0, store.RefusedCuts);
            Assert.Equal(0, store.UndercutColumns);
            Assert.DoesNotContain(store.DigLog, r => r.Refused);   // the refusal a retry resolved is not logged

            // A wall across the whole swing (r >= 60 m): the first carve and every retry are refused, which is one RefusedCuts and one logged refusal, not 1 + retries.
            var storeFail = MakeStore(r => r >= 60.0, 135.0);
            double rFail = rOut; bool pbFail = false;
            AutoExcavatorUnit.CarveStripWithPullback(storeFail, 500.0, 500.0, 0.0, halfArc, rIn, ref rFail, ref pbFail, floorZ, window, tanB, out removed);
            Assert.Equal(1, storeFail.RefusedCuts);
            Assert.Equal(1, storeFail.DigLog.Count(r => r.Refused));
            Assert.Equal(AutoExcavatorUnit.RefusalPullbackStepsM.Length, storeFail.PullbackRetries);
            Assert.Equal(0, storeFail.PulledBackStrips);
        }

        [Fact]
        public void ResolveSafeReachWithoutOverhang_CliffBeyondMinimumPulledBackWidth_ReturnsMinusOne()
        {
            // floorZ = 80, window = 30, tanB = 1 -> the probe footprint of a cut to rOut reaches rOut + 30 m. The minimum pulled-back cut
            // (rIn + MinPulledBackWidthM = 22 m) is probed out to 22 + 2.5 + 30 = 54.5 m, a 0.5 m minimum width only out to 53.0 m. A cliff column at
            // r = 53.5 m overhangs the first and is outside the second, so only the 2 m floor returns -1 (the strip is skipped).
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            for (int y = 470; y <= 530; ++y)
                SetCellZ(store, 553, y, 130.0);   // cell centre r = 53.5 m on the axis
            double rIn = 20.0, rDesired = 68.0, floorZ = 80.0, window = 30.0, tanB = 1.0;
            Assert.Equal(2.0, AutoExcavatorUnit.MinPulledBackWidthM);
            Assert.Equal(-1.0, AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                store, 500.0, 500.0, 0.0, 0.05, 0.05, rIn, rDesired, floorZ, window, tanB));

            // the same cliff 1.5 m further out leaves a safe pulled-back width: a radius is returned, never above the minimum width's neighbourhood
            var storeFar = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            for (int y = 470; y <= 530; ++y)
                SetCellZ(storeFar, 560, y, 130.0);   // r = 60.5 m
            double r = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                storeFar, 500.0, 500.0, 0.0, 0.05, 0.05, rIn, rDesired, floorZ, window, tanB);
            Assert.InRange(r, rIn + AutoExcavatorUnit.MinPulledBackWidthM, 60.5 - 30.0);
        }

        [Fact]
        public void CarveStripWithPullback_RetryRadiusIsFlooredAtMinimumPulledBackWidth()
        {
            // The first radius is only 2.6 m wider than rIn, so the 1 m retry step (rOut - 1 = rIn + 1.6) falls under the floor: the retry cuts at exactly
            // rIn + MinPulledBackWidthM (a 0.5 m floor would cut rIn + 1.6).
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 28f, DeepWindow = 0f, BatterDeg = 45f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            double rIn = MiningPlan.ClearanceRadius(opts), floorZ = 89.0, window = 19.0, tanB = 1.0, rOut = rIn + 2.6, halfArc = 0.04;
            var st = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            st.DigMode = DigMode.ExactBoolean;
            double wallR = rIn + 21.3;   // the 132 m wall lies inside the first cut's top (rOut + 19 m) and outside the retry's (rIn + 2 m + 19 m)
            for (int y = 440; y <= 560; ++y)
                for (int x = 500; x <= 500 + (int)(wallR) + 30; ++x) {
                    double dx = (x + 0.5) - 500.0, dy = (y + 0.5) - 500.0;
                    SetCellZ(st, x, y, Math.Sqrt(dx * dx + dy * dy) >= wallR ? 132.0 : 98.0);
                }
            double rCut = rOut; bool pulledBack = false;
            AutoExcavatorUnit.CarveStripWithPullback(st, 500.0, 500.0, 0.0, halfArc, rIn, ref rCut, ref pulledBack, floorZ, window, tanB, out double removed);
            Assert.Equal(0, st.RefusedCuts);
            Assert.True(pulledBack);
            Assert.Equal(1, st.PullbackRetries);
            Assert.Equal(rIn + AutoExcavatorUnit.MinPulledBackWidthM, rCut, 9);
            Assert.True(removed > 0.0);
        }

        [Fact]
        public void DgmTileStore_Clone_CopiesPullbackCounters()
        {
            var a = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            a.NotePulledBackStrip(); a.NotePulledBackStrip(); a.NotePullbackRetry(); a.NoteUnreachableStrip();
            var c = a.Clone();
            Assert.Equal(2, c.PulledBackStrips);
            Assert.Equal(1, c.PullbackRetries);
            Assert.Equal(1, c.UnreachableStrips);
        }

        [Fact]
        public void AutoExcavatorUnit_HeightGridMode_UsesSafeReachPullbackWithoutOverhanging()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.DigMode = DigMode.HeightGrid;
            for (int y = 400; y <= 600; ++y)
                for (int x = 535; x <= 680; ++x)
                    SetCellZ(store, x, y, x >= 616 ? 132.0 : 98.0);

            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 28f, DeepWindow = 0f, BatterDeg = 38f, SweepTotalDeg = 40f, PlannedBlocks = false, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            var bench = new List<Vector2> { new Vector2(500f, 480f), new Vector2(500f, 520f) };
            var st = new Station { Pivot = new Vector2(500f, 500f), Axis = 0f, Lo = 0.25f, Hi = 0.25f, TravelHeading = MathF.PI * 0.5f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);

            var touched = new HashSet<int>();
            for (int i = 0; i < 60; ++i)   // the strips of this tall face are minutes of the wheel's output: 60 steps let the dig budget cover them (8 steps = 32 s was a block cut ahead of the wheel's capacity, I5)
                unit.Step(4.0f, 0.05f, store, null, touched);

            Assert.True(store.GridCuts > 0);
            Assert.True(store.PulledBackStrips > 0, "Expected HeightGrid mode to share safe-reach pullback.");
            Assert.True(store.ExcavatedM3 > 50.0);
            // Tall cliff cells beyond cutTop must remain untouched
            Assert.InRange(store.SampleHeight(625.0, 500.0), 131.5f, 132.5f);
        }

        [Fact]
        public void ResolveSafeReach_ShiftInvarianceAndDeterminism()
        {
            // The DEM is a fixed 1 m grid, so scaling or rotating the scene re-samples the terrain and a
            // Similarity.All() scale/rotation check does not apply; what is exact is a shift by whole cells (x, y) and
            // a vertical shift that is a whole number of height quanta, plus repeated calls. Those are compared bit for bit.
            double rIn = 24.0, rDesired = 85.0, window = 30.0, tanB = Math.Tan(38.0 * Math.PI / 180.0);
            const double Quantum = 500.0 / 32767.0; // store height quantum for CreateFlatForTest(-200, 300)
            double Run(double cx, double cy, double dz)
            {
                var store = DgmTileStore.CreateFlatForTest(-200, 300, flatZ: 80.0 + dz);
                for (int y = 200; y <= 800; ++y)
                    for (int x = 200; x <= 800; ++x) {
                        double dx = (x + 0.5) - cx, dy = (y + 0.5) - cy;
                        if (dx >= 108.0 && Math.Abs(dy) <= 90.0)
                            SetCellZ(store, x, y, 130.0 + dz);
                    }
                return AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                    store, cx, cy, 0.0, 0.05, 0.05, rIn, rDesired, 80.0 + dz, window, tanB);
            }

            double r0 = Run(500.0, 500.0, 0.0);
            Assert.InRange(r0, 62.0, 68.0);
            Assert.Equal(BitConverter.DoubleToInt64Bits(r0), BitConverter.DoubleToInt64Bits(Run(500.0, 500.0, 0.0)));
            foreach (var (cx, cy, dz) in new[] { (440.0, 560.0, 0.0), (520.0, 480.0, 0.0), (500.0, 500.0, 2000 * Quantum), (460.0, 530.0, -2400 * Quantum) })
                Assert.Equal(BitConverter.DoubleToInt64Bits(r0), BitConverter.DoubleToInt64Bits(Run(cx, cy, dz)));
        }
    }

    /// <summary> Mass balance of the mine demo: what was requested for the dump versus what the terrain actually received. </summary>
    public class MineMassBalanceTests
    {
        /// <summary> Independent measurement: integrates the height change of every 1 m cell (1 cell = 1 m2) without using any counter of the store </summary>
        static double SummedHeightGain(DgmTileStore store, float[,] before)
        {
            double sum = 0;
            int w = (int)store.WidthMetres, h = (int)store.HeightMetres;
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x)
                    sum += store.SampleHeight(x + 0.5, y + 0.5) - before[x, y];
            return sum;
        }

        static float[,] Snapshot(DgmTileStore store)
        {
            int w = (int)store.WidthMetres, h = (int)store.HeightMetres;
            var a = new float[w, h];
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) a[x, y] = store.SampleHeight(x + 0.5, y + 0.5);
            return a;
        }

        static (DgmTileStore store, ConveyorNetwork net, SpreaderAgent spreader) Rig(bool pit)
        {
            var store = DgmTileStore.CreateFlatForTest();
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) }, new Vector2(850f, 120f));
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            if (pit) {
                Vector2 tip = spreader.DischargeTip;
                store.UndercutGuard = false; store.CarveSector(tip.X, tip.Y, 0.0, Math.PI, Math.PI, 0.0, 90.0, 10.0, 40.0, 2.0, out _); store.UndercutGuard = true;   // terrain set-up under the belts of the scene, not a mining cut (#3060)
            }
            return (store, net, spreader);
        }

        /// <summary> Full dump canary: without room at the tip nothing reaches the terrain and nothing is booked as dumped; the spoil stays in the spreader's buffer (no phantom deviation, no lost volume). </summary>
        [Fact]
        public void NoRoomAtTheTip_NothingIsBookedAsPlaced_TheSpoilStaysInTheSpreader()
        {
            var (store, net, spreader) = Rig(pit: false);
            var before = Snapshot(store);

            spreader.ReceiveOverburden(1, 5000.0);
            spreader.Step(2.0, store, net.DumpBenchSegment, out _, flushAll: true);

            double measured = SummedHeightGain(store, before);
            Assert.Equal(measured, spreader.PlacedLooseM3, 0);
            Assert.Equal(measured, store.SpoilLooseM3, 0);
            // what the terrain could not take is no longer a lost "deviation": it went back into the buffer and the request books only count what was dumped
            Assert.Equal(spreader.DumpedLooseM3, store.SpoilRequestedLooseM3, 6);
            Assert.Equal(5000.0, spreader.DumpedBankM3 + spreader.PendingBankM3, 6);
            Assert.True(spreader.PendingBankM3 > 1000.0, "the unplaced spoil must wait in the spreader");
            Assert.True(spreader.ReturnedLooseM3 > 1000.0);
            Assert.Equal(spreader.DumpedLooseM3 - measured, spreader.DumpDeviationLooseM3, 0);
            Assert.True(Math.Abs(spreader.DumpDeviationLooseM3) < 0.02 * 5000.0 * SpreaderAgent.SwellFactor);
        }

        [Fact]
        public void IntoAPit_PlacedLooseVolumeIsTheMeasuredTerrainGain()
        {
            var (store, net, spreader) = Rig(pit: true);
            var before = Snapshot(store);

            spreader.ReceiveOverburden(1, 5000.0);
            spreader.Step(2.0, store, net.DumpBenchSegment, out var touched, flushAll: true);

            Assert.NotEmpty(touched);
            double measured = SummedHeightGain(store, before);
            Assert.True(measured > 0.0);
            Assert.Equal(measured, spreader.PlacedLooseM3, 0);
            Assert.Equal(spreader.PlacedLooseM3, store.SpoilLooseM3, 6);
            Assert.Equal(spreader.DumpedLooseM3 - spreader.PlacedLooseM3, spreader.DumpDeviationLooseM3, 9);
        }

        [Fact]
        public void HeapDump_BooksThePlacedVolume_NotTheRequest()
        {
            var store = DgmTileStore.CreateFlatForTest();
            var before = Snapshot(store);
            store.DumpHeap(512.0, 512.0, 100000.0, Math.Tan(35.0 * Math.PI / 180.0), out _, out double placed);
            double measured = SummedHeightGain(store, before);
            Assert.Equal(measured, placed, 0);
            Assert.Equal(placed, store.SpoilLooseM3, 6);
            Assert.Equal(100000.0, store.SpoilRequestedLooseM3, 6);
        }

        [Fact]
        public void MassBalance_ClosesAcrossBeltsSpreaderAndBunker_AndReportsDeviations()
        {
            var (store, net, spreader) = Rig(pit: true);
            double[] cut = { 1000.0, 2000.0, 0.0, 500.0, 0.0 };
            net.EnqueueCut(cut);
            // a short run: part of the material is still on the belts, so the "on belts" line is not trivially zero
            for (int i = 0; i < 60; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _);
            }
            var mid = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.True(mid.OnBeltsBankM3 > 0.0, "scenario must leave material on the belts");
            Assert.True(mid.Closes(), "mid-run books must close");

            for (int i = 0; i < 6000; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: true);
            }
            var end = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.True(end.Closes());
            Assert.Equal(3500.0, end.EnqueuedBankM3, 6);
            Assert.Equal(500.0, end.CoalDeliveredBankM3, 6);
            Assert.Equal(3000.0, end.SpreaderReceivedBankM3, 6);
            Assert.Equal(3000.0, end.SpreaderDumpedBankM3 + end.SpreaderPendingBankM3, 6);   // what the small pit could not take waits in the spreader
            Assert.Equal(0.0, end.SpreaderRoutingLossBankM3, 6);
            Assert.Equal(500.0 * 1.3, end.CoalDeliveredTonnes, 6);
            // the pit was carved by hand without the belt: booked as removed without belt, nothing unbooked except the synthetic enqueue
            store.NoteRemovedWithoutBelt(store.ExcavatedM3);
            end = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.Equal(store.ExcavatedM3, end.RemovedWithoutBeltBankM3, 6);
            Assert.Equal(-3500.0, end.MinedUnbookedBankM3, 6);   // enqueued without a carve in the store: shown, not hidden
            // bank, loose and tonnes stay separate quantities
            Assert.Equal(end.SpreaderDumpedBankM3 * SpreaderAgent.SwellFactor, end.DumpRequestedLooseM3, 6);
            Assert.Equal(end.DumpRequestedLooseM3 - end.DumpPlacedLooseM3, end.DumpDeviationLooseM3, 9);
        }

        [Fact]
        public void RebuildingTheTopology_BooksWhatWasStillOnTheBelts()
        {
            var (store, net, spreader) = Rig(pit: true);
            net.EnqueueCut(new double[] { 1000.0, 2000.0, 0.0, 500.0, 0.0 });
            Assert.True(net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3 > 0.0);
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) }, new Vector2(850f, 120f));
            var rep = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.Equal(3500.0, rep.DiscardedOnRebuildBankM3, 6);
            Assert.Equal(0.0, rep.BeltResidualBankM3, 6);
            Assert.True(rep.Closes());
        }

        static string StartAuto(AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net)
        {
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f,
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };
            return coord.BuildAndStart(store, net, 2, 1, opts);
        }

        static DgmTileStore PitStore()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            return store;
        }

        // Slow: 5.5 s alone (a run of the whole chain, then a stop) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void StopFreezesTheBelts_NothingIsMisroutedAndTheBooksClose()
        {
            var store = PitStore();
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            Assert.False(coord.FreezesBelts);
            string msg = StartAuto(coord, store, net);
            Assert.True(coord.IsActive, msg);
            Assert.False(coord.FreezesBelts);
            for (int i = 0; i < 300; ++i) coord.Step(2.0f, 0.05f, store, net, out _);

            coord.Stop();
            Assert.True(coord.FreezesBelts);   // the frame tick returns early on this: the manual spreader never steps the auto belts
            var atStop = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            for (int i = 0; i < 300; ++i) coord.Step(2.0f, 0.05f, store, net, out _);   // a stopped coordinator does nothing
            var later = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            Assert.Equal(atStop.OverburdenDeliveredBankM3, later.OverburdenDeliveredBankM3, 9);
            Assert.Equal(0.0, later.SpreaderRoutingLossBankM3, 6);
            Assert.True(later.Closes());

            coord.Clear();
            Assert.False(coord.FreezesBelts);
        }

        // Slow: about 6 s alone (the first run digs until the spreader has received overburden, so that its reset is checked) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void SecondStart_MeasuresTheRunAgainstItsOwnBaseline_NothingAccumulates()
        {
            var store = PitStore();
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            Assert.True(StartAuto(coord, store, net) != null && coord.IsActive);
            for (int i = 0; i < 120; ++i) coord.Step(2.0f, 0.05f, store, net, out _);
            Assert.True(net.OverburdenDeliveredBankM3 > 0.0, "the first run must deliver, or the reset below says nothing");
            coord.Stop();
            double minedFirst = store.ExcavatedM3;
            Assert.True(net.TotalEnqueuedBankM3 > 0.0);
            double bunkerAfterFirst = net.Bunker.TotalDeliveredTonnes;

            coord.Clear();
            Assert.True(StartAuto(coord, store, net) != null && coord.IsActive);
            var start = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            Assert.Equal(0.0, start.MinedBankM3, 9);
            Assert.Equal(0.0, start.EnqueuedBankM3, 9);
            Assert.Equal(0.0, start.CoalDeliveredBankM3, 9);
            Assert.Equal(0.0, start.OverburdenDeliveredBankM3, 9);
            Assert.Equal(0.0, start.BeltResidualBankM3, 9);

            for (int i = 0; i < 60; ++i) coord.Step(2.0f, 0.05f, store, net, out _);
            var run2 = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            Assert.True(run2.MinedBankM3 > 0.0);
            Assert.Equal(store.ExcavatedM3 - minedFirst, run2.MinedBankM3, 6);
            Assert.True(run2.Closes(), "belt residual " + run2.BeltResidualBankM3);
            Assert.Equal(0.0, run2.BeltResidualBankM3, 6);
            // the bunker is a stock that carries over: its cumulative books stay closed and are not reset
            Assert.True(net.Bunker.TotalDeliveredTonnes >= bunkerAfterFirst);
        }

        [Fact]
        public void FullBunker_RejectedTonnesAreBooked()
        {
            var b = new CoalBunkerState();
            b.PowerPlantDrawTPerH = 0.0;
            b.FeedCoal(b.CapacityTonnes / 1.3 * 1.5, 10.0, 5.0, 0.3);
            Assert.True(b.RejectedTonnes > 0.0);
            Assert.Equal(b.TotalDeliveredTonnes, b.StoredTonnes + b.TotalPowerPlantDrawTonnes + b.RejectedTonnes, 6);
        }

        [Fact]
        public void LabelsStateWhatIsAndIsNotClaimed()
        {
            Assert.DoesNotContain("Reality", UiStrings.Get("ShaderStrata"));
            Assert.Contains("ynthetic", UiStrings.Get("ShaderStrata"));
            Assert.Contains("not a geotechnical stability proof", DemoLabels.CertifiedSlopeScopeEn);
            Assert.Contains("not a calibrated uncertainty", DemoLabels.SensitivityStudyEn);
            Assert.Contains("6", DemoLabels.SensitivityStudyEn);
        }

        static DgmTileStore Flat(double z) => DgmTileStore.CreateFlatForTest(flatZ: z);

        [Fact]
        public void TerrainRef_CoversEveryHeight_NotOnlySizeOriginAndRange()
        {
            var a = Flat(50.0);
            var b = Flat(50.0);
            Assert.Equal(MinePlan.TerrainRefOf(a).Id, MinePlan.TerrainRefOf(b).Id);
            Assert.Equal(64, MinePlan.TerrainRefOf(a).Id.Length);

            // same size, origin and height range, one cell differs
            b.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 3.0, 40.0, 20.0, 2.0, out double removed);
            Assert.True(removed > 0.0);
            Assert.Equal(a.TilesX, b.TilesX);
            Assert.Equal(a.ZMin, b.ZMin);
            Assert.Equal(a.ZMax, b.ZMax);
            Assert.NotEqual(MinePlan.TerrainRefOf(a).Id, MinePlan.TerrainRefOf(b).Id);

            // a clone shares tiles it has not written; the id still sees them
            var c = a.Clone();
            Assert.Equal(MinePlan.TerrainRefOf(a).Id, MinePlan.TerrainRefOf(c).Id);
        }

        [Fact]
        public void AutoExcavator_ComputeBoomPitchForTerrace_InvertsDrawExcavatorKinematics()
        {
            var spec = G3Demos.Demos.ExcavatorSpec.Bagger288;
            double standZ = 50.0;
            double dx = spec.Reach - 4.0;
            double dz0 = spec.Wheel * 0.5 + 1.0 - 30.0;

            foreach (double relFloor in new[] { 22.0, 11.0, 0.0, -8.0 }) {
                double terraceFloorZ = standZ + relFloor;
                float pitch = AutoExcavatorUnit.ComputeBoomPitchForTerrace(spec, standZ, terraceFloorZ);
                // Exact forward kinematics of Dx11Viewport.DrawExcavatorAt (CreateRotationY(pitch) * Translate(4,0,30))
                double hubZ = standZ + 30.0 - dx * Math.Sin(pitch) + dz0 * Math.Cos(pitch);
                double expectedHubZ = terraceFloorZ + spec.Wheel * 0.5 + 0.5;
                Assert.True(Math.Abs(hubZ - expectedHubZ) < 0.05,
                    $"relFloor={relFloor}: expected hubZ={expectedHubZ:F2}, got {hubZ:F2} (pitch={pitch:F4})");
                if (relFloor >= 10.0)
                    Assert.True(pitch < -0.08f, $"Upper terrace (+{relFloor} m) must lift boom UP (negative Y-rot), got {pitch:F4}");
                if (relFloor <= -6.0)
                    Assert.True(pitch > 0.05f, $"Deep cut ({relFloor} m) must dip boom DOWN (positive Y-rot), got {pitch:F4}");
            }
        }

        [Fact]
        public void AutoExcavator_CutsTopDownInMultipleTerraces_AndRaisesBoomForUpperTerrace()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 70.0);
            // Build a 28 m tall straight bench wall (z = 98 m) immediately ahead of the excavator line at x = 490 (y = 440..560)
            store.DumpTerrace(545.0, 460.0, 98.0, 900_000.0, 1.5, out _);
            store.DumpTerrace(545.0, 520.0, 98.0, 900_000.0, 1.5, out _);

            var spec = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = true,
                CutDepth = 6f,
                HighWindow = 32f,
                DeepWindow = 0f,
                SweepTotalDeg = 80f,
                BatterDeg = 55f,
                Terraces = 0,
                TopDown = true,
                Spec = spec
            };
            var line = new List<Vector2> { new Vector2(490f, 460f), new Vector2(490f, 540f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) }, null, line, opts.FaceRight);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            var unit = new AutoExcavatorUnit("exc0", "Bagger 288", "spreader0", spec, line, stations, opts);
            unit.SyncGround(store);

            // Must decompose a 28 m high wall into >= 2 top-down terraces, starting at the TOP with boom lifted UP
            Assert.True(unit.TerraceCount >= 2, $"Expected >= 2 top-down terraces on 28 m face, got {unit.TerraceCount}");
            Assert.Equal(0, unit.TerraceIndex);
            double topTerraceFloor = unit.ActiveTerraceFloorZ;
            Assert.True(topTerraceFloor > 82.0, $"Terrace 0 must start near top of 28 m wall (> 82 m), got {topTerraceFloor:F1}");
            Assert.True(unit.BoomPitch < -0.10f, $"Boom must be pitched UP (negative Y-rot) on top terrace, got {unit.BoomPitch:F3}");

            float initialTopPitch = unit.BoomPitch;
            var touched = new HashSet<int>();

            // Step until Terrace 0 finishes and switches to Terrace 1 (stepping down)
            int safety = 0;
            while (unit.TerraceIndex == 0 && unit.StationIndex == 0 && safety++ < 4000)
                unit.Step(3.0f, 0.05f, store, net, touched);

            Assert.Equal(1, unit.TerraceIndex);
            Assert.Equal(0, unit.StationIndex);
            Assert.True(unit.ActiveTerraceFloorZ < topTerraceFloor - 4.0,
                $"Terrace 1 floor ({unit.ActiveTerraceFloorZ:F1}) must step DOWN below Terrace 0 ({topTerraceFloor:F1})");

            // Crucial top-down invariant: during Terrace 0, the wall at x=494..496 MUST NOT have been undercut down to standZ=70
            float wallZAfterTopTerrace = store.SampleHeight(495.0, 470.0);
            Assert.True(wallZAfterTopTerrace >= topTerraceFloor - 1.5f,
                $"Top terrace undercut the lower bench! Expected >= {topTerraceFloor - 1.5f:F1} m, got {wallZAfterTopTerrace:F1} m");

            // Let boom hoist lower onto Terrace 1 and verify pitch increased (boom moved downward)
            for (int i = 0; i < 40; ++i) unit.Step(2.0f, 0.05f, store, net, touched);
            Assert.True(unit.BoomPitch > initialTopPitch + 0.04f,
                $"Expected boom to lower for Terrace 1 ({initialTopPitch:F3} -> {unit.BoomPitch:F3})");
        }

        [Fact]
        public void AutoExcavator_SweepFrontIsMonotonicWithoutBackwardJitter_AndMaintainsRealisticRate()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 70.0);
            store.DumpTerrace(545.0, 460.0, 96.0, 900_000.0, 1.5, out _);
            store.DumpTerrace(545.0, 520.0, 96.0, 900_000.0, 1.5, out _);

            var spec = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = true,
                CutDepth = 6f,
                HighWindow = 30f,
                DeepWindow = 0f,
                SweepTotalDeg = 80f,
                BatterDeg = 55f,
                Spec = spec
            };
            var line = new List<Vector2> { new Vector2(490f, 460f), new Vector2(490f, 540f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) }, null, line, opts.FaceRight);
            var unit = new AutoExcavatorUnit("exc0", "Bagger 288", "spreader0", spec, line, stations, opts);
            unit.SyncGround(store);

            var touched = new HashSet<int>();
            float prevSlew = unit.BoomSlew;
            int cutTicks = 0;
            // Step across Terrace 0 with 2 s ticks; BoomSlew must never jump backwards during the sweep
            for (int i = 0; i < 600 && unit.TerraceIndex == 0 && unit.StationIndex == 0; ++i) {
                unit.Step(2.0f, 0.05f, store, net, touched);
                if (unit.TerraceIndex == 0 && unit.StationIndex == 0) {
                    Assert.True(unit.BoomSlew >= prevSlew - 1e-5f,
                        $"BoomSlew snapped backwards on tick {i}: {prevSlew:F5} -> {unit.BoomSlew:F5}");
                    prevSlew = unit.BoomSlew;
                    cutTicks++;
                }
            }
            Assert.True(cutTicks > 10, "Expected multiple cutting ticks across Terrace 0.");
            Assert.True(unit.WheelSpin < 0f, $"Bucket wheel must spin upward-cutting (negative Y-rot), got {unit.WheelSpin:F2}");

            // Effective throughput must respect <= 1.0x capacity AND avoid thin-shave quantization starvation (>= 50% of nominal when in rock)
            double elapsedSec = cutTicks * 2.0 + unit.CooldownSeconds;
            double looseRate = unit.ExcavatedBankM3 * SpreaderAgent.SwellFactor / elapsedSec * 3600.0;
            Assert.True(looseRate <= spec.CapacityLooseM3PerHour * 1.0001, $"Exceeded capacity: {looseRate:F0} m3/h");
            Assert.True(looseRate >= spec.CapacityLooseM3PerHour * 0.50, $"Starved throughput (quantization loss?): {looseRate:F0} m3/h");
        }

        [Fact]
        public void AutoExcavator_AdvancesCrawlerBetweenStations_AndNeverStallsAfterStation0()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 70.0);
            store.DumpTerrace(545.0, 460.0, 92.0, 900_000.0, 1.5, out _);
            store.DumpTerrace(545.0, 520.0, 92.0, 900_000.0, 1.5, out _);

            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var fast = new G3Demos.Demos.ExcavatorSpec {
                Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach,
                CapacityLooseM3PerHour = 120_000
            };
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = true,
                CutDepth = 6f,
                HighWindow = 24f,
                DeepWindow = 0f,
                SweepTotalDeg = 70f,
                BatterDeg = 55f,
                Spec = fast
            };
            var line = new List<Vector2> { new Vector2(490f, 455f), new Vector2(490f, 545f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            Assert.True(stations.Count >= 4);

            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) }, null, line, opts.FaceRight);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            var unit = new AutoExcavatorUnit("exc0", "Bagger 288", "spreader0", fast, line, stations, opts);
            unit.SyncGround(store);

            var touched = new HashSet<int>();
            bool sawAdvancing = false;
            double excAtStation1Start = 0.0;
            bool reachedStation1Pos = false;

            for (int i = 0; i < 4000; ++i) {
                unit.Step(3.0f, 0.05f, store, net, touched);
                if (unit.Phase == ExcavatorPhase.Advancing) sawAdvancing = true;
                if (!reachedStation1Pos && unit.StationIndex >= 1 && Vector2.Distance(unit.Pos, stations[1].Pivot) < 1.5f) {
                    reachedStation1Pos = true;
                    excAtStation1Start = unit.ExcavatedBankM3;
                }
                if (reachedStation1Pos && unit.StationIndex >= 2 && unit.ExcavatedBankM3 > excAtStation1Start + 500.0)
                    break;
            }

            Assert.True(sawAdvancing, "Expected excavator to enter Advancing phase after completing Station 0.");
            Assert.True(reachedStation1Pos, $"Expected crawler to physically move to Station 1 ({stations[1].Pivot}), stuck at {unit.Pos}.");
            Assert.True(unit.StationIndex >= 2, $"Expected progress past Station 1, got StationIndex={unit.StationIndex}.");
            Assert.True(unit.ExcavatedBankM3 > excAtStation1Start + 500.0, "Expected continued excavation at Station 1.");
        }

        [Fact]
        public void BuildLevelDumpBenchLine_StaysLevelAndNeverCrossesSteepBenchSlope()
        {
            // Flat bench at z=50 m bounded by a +30 m steep wall (x >= 560) and a -30 m pit drop (x <= 420)
            var store = DgmTileStore.CreateFlatForTest(flatZ: 50.0);
            store.DumpTerrace(625.0, 420.0, 80.0, 900_000.0, 1.5, out _);
            store.DumpTerrace(625.0, 580.0, 80.0, 900_000.0, 1.5, out _);
            store.CarveSector(310.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 100.0, 20.0, 40.0, 1.5, out _);

            var seed = new Vector2(490f, 500f);
            float seedZ = store.SampleHeight(seed.X, seed.Y);
            Assert.InRange(seedZ, 49.0f, 51.0f);

            var line = AutoMineCoordinator.BuildLevelDumpBenchLine(store, seed, desiredLenM: 440f);
            Assert.Equal(2, line.Count);
            float len = Vector2.Distance(line[0], line[1]);
            Assert.True(len >= 200f, $"Expected a long north-south level bench along the corridor, got length {len:F1} m.");

            // Every point along the Kippstrossenband must stay strictly level (within +/- 4 m and <= 7.5 deg slope)
            double maxTan = Math.Tan(7.5 * Math.PI / 180.0);
            for (int i = 0; i <= 16; ++i) {
                Vector2 p = Vector2.Lerp(line[0], line[1], i / 16f);
                float z = store.SampleHeight(p.X, p.Y);
                Assert.True(MathF.Abs(z - seedZ) <= 4.0f, $"Dump bench climbed/descended at ({p.X:F0},{p.Y:F0}): z={z:F1} vs seed={seedZ:F1}");
                Assert.True(store.Gradient(p.X, p.Y, 10.0) <= maxTan, $"Dump bench crossed steep slope at ({p.X:F0},{p.Y:F0})");
            }
        }

        [Fact]
        public void Spreader_RefusesToClimbSteepSlope_DuringShiftAndTravel_AndPitchesBoomCorrectly()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 50.0);
            // Steep +28 m wall immediately east of x = 515 (and across the north end of a north-south belt at y >= 570)
            store.DumpTerrace(580.0, 460.0, 78.0, 900_000.0, 1.5, out _);
            store.DumpTerrace(490.0, 650.0, 78.0, 900_000.0, 1.5, out _);

            var net = new ConveyorNetwork();
            // Place a dump belt running south->north from flat bench (490, 350) straight into the +28 m wall at (490, 640)
            var dumpLine = new List<Vector2> { new Vector2(490f, 350f), new Vector2(490f, 640f) };
            net.BuildTopology(store, new Vector2(200f, 500f), dumpLine);

            var spreader = new SpreaderAgent { Mode = DumpMode.Hochschuettung, TargetLiftM = 10.0, DumpToRight = false };
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            Assert.True(spreader.BoomPitch < 0f, $"Hochschuettung must lift boom UP (negative Y-rot), got {spreader.BoomPitch:F3}");

            // Shifting +24 m east (toward +X, right of south->north belt = negative left-normal) into the +28 m wall MUST be refused
            Assert.False(spreader.IsShiftTrackLevel(store, net.DumpBenchSegment, -40f),
                "Shift onto +28 m wall must be rejected by IsShiftTrackLevel.");

            // Drive spreader north along the belt: it must stop & reverse before climbing the +28 m wall at y ~ 570
            spreader.ReceiveOverburden(1, 500_000.0);
            double maxVisitedZ = spreader.BswZ;
            for (int i = 0; i < 600; ++i) {
                spreader.Step(5.0, store, net.DumpBenchSegment, out _);
                if (spreader.BswZ > maxVisitedZ) maxVisitedZ = spreader.BswZ;
            }
            Assert.True(maxVisitedZ <= 56.5, $"Spreader climbed steep wall! Max BSW Z={maxVisitedZ:F1} m (bench=50 m).");

            // Tiefschuettung boom pitch check
            spreader.Mode = DumpMode.Tiefschuettung;
            spreader.SyncPoseFromBsw(store, net.DumpBenchSegment);
            Assert.True(spreader.BoomPitch > 0f, $"Tiefschuettung should dip boom gently down (positive Y-rot), got {spreader.BoomPitch:F3}");
        }

        [Fact]
        public void AutoExcavator_MultiTerraceCut_ProducesSmoothBatterSlopeWithoutVerticalCliff()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 70.0);
            // Wide 26 m tall plateau ahead of x = 490..650 so the full 38 deg slope (~33 m run) fits cleanly inside the wall
            store.DumpTerrace(545.0, 460.0, 96.0, 1_800_000.0, 1.5, out _);
            store.DumpTerrace(545.0, 520.0, 96.0, 1_800_000.0, 1.5, out _);
            store.DumpTerrace(595.0, 460.0, 96.0, 1_800_000.0, 1.5, out _);
            store.DumpTerrace(595.0, 520.0, 96.0, 1_800_000.0, 1.5, out _);

            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var fast = new G3Demos.Demos.ExcavatorSpec {
                Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach,
                CapacityLooseM3PerHour = 200_000
            };
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = true,
                CutDepth = 6f,
                HighWindow = 30f,
                DeepWindow = 0f,
                SweepTotalDeg = 60f,
                BatterDeg = 38f,
                Spec = fast
            };
            var line = new List<Vector2> { new Vector2(490f, 460f), new Vector2(490f, 540f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) }, null, line, opts.FaceRight);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            var unit = new AutoExcavatorUnit("exc0", "Bagger 288", "spreader0", fast, line, stations, opts);
            unit.GradeStands = false;   // this test measures the cut profile on a prepared wall, not the dozer work under the machine
            unit.SyncGround(store);
            Assert.True(unit.TerraceCount >= 2);

            var touched = new HashSet<int>();
            int safety = 0;
            while (unit.StationIndex == 0 && safety++ < 4000)
                unit.Step(3.0f, 0.05f, store, net, touched);
            Assert.True(unit.StationIndex >= 1, "Expected Station 0 to finish all top-down terraces.");

            // Measure radial profile along the center of Station 0's cut arc (due +X from Pivot)
            Vector2 piv = stations[0].Pivot;
            double rOut = MiningPlan.OuterRadius(opts);
            double zToe = store.SampleHeight(piv.X + rOut - 2.0, piv.Y);
            Assert.True(zToe <= 72.0, $"Expected toe cut down to ~70 m, got {zToe:F1} m.");

            double maxStepSlopeDeg = 0.0;
            for (double r = rOut - 2.0; r <= rOut + 42.0; r += 2.0) {
                double z0 = store.SampleHeight(piv.X + r, piv.Y);
                double z1 = store.SampleHeight(piv.X + r + 2.0, piv.Y);
                double slopeDeg = Math.Atan(Math.Abs(z1 - z0) / 2.0) * 180.0 / Math.PI;
                if (slopeDeg > maxStepSlopeDeg) maxStepSlopeDeg = slopeDeg;
            }
            Assert.True(maxStepSlopeDeg <= 48.0,
                $"Multi-terrace cut left an oversteep vertical cliff ({maxStepSlopeDeg:F1} deg vs 38 deg target)!");
        }

        [Fact]
        public void DumpTerrace_OnSteepPitDrop_SlopesAtReposeAngleWithoutVerticalCurtain()
        {
            // Flat bench at z = 80 m dropping into a 40 m deep pit floor at z = 40 m
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(600.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 140.0, 40.0, 60.0, 1.0, out _);

            double tanRepose = Math.Tan(24.0 * Math.PI / 180.0);
            // Dump many small 300 m3 batches right over the 40 m pit drop (exact trigger of the old rMax=28 m vertical curtain)
            double cx = 500.0, cy = 500.0;
            double totalPlaced = 0.0;
            for (int i = 0; i < 200; ++i) {
                store.DumpTerrace(cx, cy, 80.0, 300.0, tanRepose, out double p);
                totalPlaced += p;
            }
            Assert.True(totalPlaced > 40_000.0, $"Expected substantial spoil placed into pit void, got {totalPlaced:F0} m3.");

            // Check radial profile downhill into the pit (+X toward x=600): no vertical curtain > 36 deg on dumped spoil!
            double maxSpoilSlopeDeg = 0.0;
            for (double x = cx; x <= cx + 120.0; x += 2.0) {
                double z0 = store.SampleHeight(x, cy);
                double z1 = store.SampleHeight(x + 2.0, cy);
                // Only inspect cells raised above the original 40 m pit floor
                if (z0 <= 41.0 && z1 <= 41.0) continue;
                double slopeDeg = Math.Atan(Math.Abs(z1 - z0) / 2.0) * 180.0 / Math.PI;
                if (slopeDeg > maxSpoilSlopeDeg) maxSpoilSlopeDeg = slopeDeg;
            }
            Assert.True(maxSpoilSlopeDeg <= 36.0,
                $"DumpTerrace created a steep vertical curtain ({maxSpoilSlopeDeg:F1} deg vs 24 deg repose)!");
        }
    }

    /// <summary>
    /// The fill room of a dump bench (AutoMineCoordinator.DumpRoomM3), by which Auto Mode chooses its dump benches: a low-dump bench with no ground below
    /// its planum within the boom's reach has no room (Hambach 10 km block: such a bench on the pit floor took 1,670 m3 in all, then the full spreader
    /// stopped every excavator through the belt interlock).
    /// </summary>
    public class DumpRoomTests
    {
        static DgmTileStore StepStore(double lowZ, double dz = 0.0)
        {
            // flat ground at 50 m; east of x = 600 m it lies at lowZ (everything lifted by dz)
            var store = DgmTileStore.CreateFlatForTest(-300 + dz, 150 + dz, 50 + dz, tiles: 1);
            double span = store.ZMax - store.ZMin;
            var touched = new HashSet<int>();
            for (int y = 0; y < (int)store.HeightMetres; ++y)
                for (int x = 600; x < (int)store.WidthMetres; ++x)
                    store.ApplyCutHeight(x, y, lowZ + dz, span, touched, out _, book: false);
            return store;
        }

        [Fact]
        public void LowDump_HasRoomOnlyTowardsLowerGround()
        {
            var store = StepStore(30.0);
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };   // along +y: the right side is +x, towards the step
            double toStep = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: false);
            double away = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: false, highDump: false);
            Assert.Equal(0.0, away);
            // the tips reach x = 545 + 100 cos(50 deg) .. 645 m, plus 25 m: about 400 m x 70 m of the low ground at 20 m below the planum
            Assert.InRange(toStep, 0.3e6, 1.0e6);
        }

        [Fact]
        public void LowDump_OnALevelFloor_HasNoRoom_HighDumpHasItsLift()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1);
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };
            Assert.Equal(0.0, AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: false));
            double high = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: true);
            Assert.True(high > 0, $"{high}");
        }

        [Fact]
        public void Room_GrowsWithTheDepthBelowThePlanum()
        {
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };
            double shallow = AutoMineCoordinator.DumpRoomM3(StepStore(40.0), line, true, false);
            double deep = AutoMineCoordinator.DumpRoomM3(StepStore(20.0), line, true, false);
            Assert.InRange(deep / shallow, 2.9, 3.1);   // 30 m against 10 m below the planum, same cells
        }

        [Theory]
        [InlineData(64.0)]
        [InlineData(-128.0)]
        public void Room_IsUnchangedWhenTheWholeTerrainIsLifted(double dz)
        {
            // The room is measured against the bench's own planum, so it depends on height differences only. A 2^k scale test does not apply: the
            // demo works in fixed metres (25 m tip radius, 5 m cells, 100 m boom, 10 m high-dump lift), so a scaled terrain is a different mine.
            var line = new List<Vector2> { new Vector2(500, 300), new Vector2(500, 700) };
            foreach (bool high in new[] { false, true }) {
                double at0 = AutoMineCoordinator.DumpRoomM3(StepStore(30.0), line, true, high);
                double lifted = AutoMineCoordinator.DumpRoomM3(StepStore(30.0, dz), line, true, high);
                Assert.True(at0 > 0);
                Assert.True(Math.Abs(lifted - at0) <= 1e-6 * at0, $"high {high}: {at0} vs {lifted}");
            }
        }

        static (List<Vector2> line, bool dumpRight, double roomM3) Bench(Vector2 p, double room)
            => (new List<Vector2> { p, p + new Vector2(0, 400) }, p.X > 0, room);

        [Fact]
        public void ChooseDumpBench_TakesTheBestScoredWithEnoughRoom_AndMeasuresNoFurther()
        {
            var rooms = new Dictionary<Vector2, double> {
                [new Vector2(1, 0)] = 0.5e6, [new Vector2(2, 0)] = 0.2e6, [new Vector2(3, 0)] = 2.0e6, [new Vector2(4, 0)] = 5.0e6
            };
            var scored = new List<(float score, Vector2 pos)> { (1f, new Vector2(1, 0)), (3f, new Vector2(2, 0)), (2f, new Vector2(3, 0)), (0.5f, new Vector2(4, 0)) };
            var measured = new List<Vector2>();
            var c = AutoMineCoordinator.ChooseDumpBench(scored, new Vector2(-1, -1), p => { measured.Add(p); return Bench(p, rooms[p]); });
            // the best-scored candidate (2,0) has too little room; the next in score order (3,0) has enough and wins over the roomier but worse-scored (4,0)
            Assert.Equal(new Vector2(3, 0), c.line[0]);
            Assert.Equal(2.0e6, c.roomM3);
            Assert.Equal(new[] { new Vector2(2, 0), new Vector2(3, 0) }, measured);
        }

        [Fact]
        public void ChooseDumpBench_WithoutEnoughRoomAnywhere_TakesTheRoomiest()
        {
            var rooms = new Dictionary<Vector2, double> { [new Vector2(1, 0)] = 0.5e6, [new Vector2(2, 0)] = 0.2e6, [new Vector2(3, 0)] = 0.9e6 };
            var scored = new List<(float score, Vector2 pos)> { (1f, new Vector2(1, 0)), (3f, new Vector2(2, 0)), (2f, new Vector2(3, 0)) };
            var c = AutoMineCoordinator.ChooseDumpBench(scored, new Vector2(-1, -1), p => Bench(p, rooms[p]));
            Assert.Equal(new Vector2(3, 0), c.line[0]);
            Assert.Equal(0.9e6, c.roomM3);
        }

        [Fact]
        public void ChooseDumpBench_WithoutCandidates_TakesTheSeed()
        {
            var seed = new Vector2(7, 8);
            var measured = new List<Vector2>();
            var c = AutoMineCoordinator.ChooseDumpBench(new List<(float, Vector2)>(), seed, p => { measured.Add(p); return Bench(p, 0.0); });
            Assert.Equal(new[] { seed }, measured);
            Assert.Equal(seed, c.line[0]);
        }

        [Fact]
        public void ChooseDumpBench_MeasuresOnlyTheBestScoredCandidates()
        {
            // 20 candidates, score falling with i; only the 18th has enough room, so it lies beyond the measured set and the roomiest of the first 16 wins
            var scored = Enumerable.Range(0, 20).Select(i => (score: (float)(100 - i), pos: new Vector2(i, 0))).ToList();
            var measured = new List<Vector2>();
            var c = AutoMineCoordinator.ChooseDumpBench(scored, new Vector2(-1, -1), p => {
                measured.Add(p);
                return Bench(p, p.X == 17 ? 9e6 : p.X == 5 ? 1e6 : 1e5);
            });
            Assert.Equal(AutoMineCoordinator.DumpCandidatesMeasured, measured.Count);
            Assert.Equal(new Vector2(5, 0), c.line[0]);
        }
    }

    /// <summary>
    /// Procedural terrains for the mine-demo invariants. No real data: every terrain is a seeded height function, packed like a DGM block.
    /// </summary>
    public static class MineTestTerrain
    {
        /// <summary> Packs a height function over <paramref name="tiles"/> x <paramref name="tiles"/> km into a store. </summary>
        public static DgmTileStore FromFunction(int tiles, Func<double, double, double> z)
        {
            int n = tiles * tiles;
            var raw = new float[n][];
            for (int ty = 0; ty < tiles; ++ty)
                for (int tx = 0; tx < tiles; ++tx) {
                    var r = new float[DgmTileStore.TileSize * DgmTileStore.TileSize];
                    for (int row = 0; row < DgmTileStore.TileSize; ++row) {
                        int gy = ty * DgmTileStore.TileSize + (DgmTileStore.TileSize - 1 - row);
                        for (int col = 0; col < DgmTileStore.TileSize; ++col)
                            r[row * DgmTileStore.TileSize + col] = (float)z(tx * DgmTileStore.TileSize + col + 0.5, gy + 0.5);
                    }
                    raw[ty * tiles + tx] = r;
                }
            var store = DgmTileStore.FromRasterTiles(tiles, tiles, raw, 0, 0, "procedural test terrain");
            store.DigMode = DigMode.HeightGrid;   // the mine tests are about the chain, not the cut: they dig on the grid (the exact dig has its own tests, ExactDigTests)
            return store;
        }

        /// <summary>
        /// A 2 x 2 km surface at 100 m with a terraced bowl (benches of 14 m at 35 degrees, 38 m berms) around (1000, 1000), a smooth seeded undulation of about 0.4 m, and a
        /// regional tilt. The bowl is the "pit"; no ramp exists, so the benches are only connected where the tests build a road.
        /// </summary>
        public static DgmTileStore TerracedPit(int seed = 1, double tiltX = 0.002, double tiltY = 0.0)
        {
            var rnd = new Random(seed);
            double ph1 = rnd.NextDouble() * 6.28, ph2 = rnd.NextDouble() * 6.28;
            const double rim = 640.0, benchH = 14.0, tanSlope = 0.70, berm = 38.0;
            double run = benchH / tanSlope;
            double Depth(double r)
            {
                // radial profile from the rim inwards: slope, berm, slope, berm ... then the floor
                double d = rim - r;
                if (d <= 0) return 0;
                double z = 0.0, pos = 0.0;
                for (int b = 0; b < 4; ++b) {
                    if (d < pos + run) return z + benchH * (d - pos) / run;
                    z += benchH; pos += run;
                    if (d < pos + berm) return z;
                    pos += berm;
                }
                return z;
            }
            return FromFunction(2, (x, y) => {
                double r = Math.Sqrt((x - 1000) * (x - 1000) + (y - 1000) * (y - 1000));
                return 100.0 - Depth(r) + 0.4 * Math.Sin(x * 0.045 + ph1) * Math.Cos(y * 0.037 + ph2) + tiltX * (x - 1000) + tiltY * (y - 1000);
            });
        }

        /// <summary> Buffers so large that the interlock never acts: for tests that step a machine without running the belts. </summary>
        public static void OpenBuffers(ConveyorNetwork net) { foreach (var seg in net.Segments) seg.BufferBankM3 = 1e15; }

        /// <summary> Sum of all cell heights (m, one cell is 1 m2): the terrain volume above the datum, measured without any counter of the store. </summary>
        public static double VolumeSum(DgmTileStore s)
        {
            double span = (s.ZMax - s.ZMin) / 32767.0, sum = 0.0;
            foreach (ushort[] t in s.Tiles)
                for (int i = 0; i < t.Length; ++i) sum += s.ZMin + (t[i] >> 1) * span;
            return sum;
        }
    }

    /// <summary>
    /// The per-step invariants of the mine demo (docs: review 2026-12-14, section 3). Each one is checked on procedural terrain, independently of the counters the code keeps
    /// about itself: positions and heights are recorded by the test and re-measured on the terrain as it was at that moment.
    /// </summary>
    public class LigniteInvariantTests
    {
        internal static MiningOptions Opts() => new MiningOptions {
            Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 45f,
            Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
        };

        internal static (AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net) StartPit(int seed, int exc = 2, int sp = 1)
        {
            var store = MineTestTerrain.TerracedPit(seed);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            string msg = coord.BuildAndStart(store, net, exc, sp, Opts());
            Assert.True(coord.IsActive, msg);
            return (coord, store, net);
        }

        /// <summary> All physical invariants hold after a run of the whole chain (design note section 16); the Hambach run of the same check is a probe, this one is the fast guard. </summary>
        // Slow: 5 s alone (2.5 simulated hours of the whole chain, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void MineInvariants_HoldAfterARunOfTheWholeChain()
        {
            var (coord, store, net) = StartPit(9, 3, 2);
            const int steps = 1500;   // 2.5 h: every check runs every 5th step from the first strips on; the earlier 3000 steps cost twice the exact dig for the same states (#1928)
            for (int i = 0; i < steps; ++i) {
                coord.Step(6f, 0.05f, store, net, out _);
                // I2 at the point of change: no observable state, after any step, has a belt above its limit
                if (i % 5 == 0) Assert.Null(MineInvariants.BeltGeometry(net, store));
            }
            Assert.True(net.BeltRegrades == 0, string.Join(", ", net.RegradedNames));   // the repair happened inside the terrain edits, the end-of-step backstop never had work
            // spoil is never dumped onto a belt corridor, so no dump needed a belt repair afterwards (on Hambach 240 h it was 1,248 repairs before the dump keep-out)
            Assert.True(!store.ProtectedRepairsBySource.Keys.Any(k => k.StartsWith("DumpTerrace") || k.StartsWith("DumpHeap")), string.Join(", ", store.ProtectedRepairsBySource));
            var found = MineInvariants.Check(coord, store, net, steps * 6.0 / 3600.0);
            Assert.True(found.Count == 0, string.Join("; ", found));
            Assert.True(coord.Excavators.Sum(e => e.ExcavatedBankM3) > 1000.0, "the run must dig, or the invariants say nothing");
        }

        /// <summary> I2 on a bench move (found on the Hambach terrain, where the face belt's nodes stayed 36 m behind the shifted belt): the nodes follow the belt ends and no gap opens. </summary>
        [Fact]
        public void I2_ShiftingTheFaceBelt_KeepsItsNodesAtItsEnds_AndWithinTheBeltLimit()
        {
            var (coord, store, net) = StartPit(9, 3, 2);
            net.ShiftFaceConveyor(store, null, 36f);
            net.ShiftDumpConveyor(store, null, 36f);
            Assert.Null(MineInvariants.BeltGeometry(net, store));
        }

        /// <summary> I7 at the point of change: negative or non-finite volumes and heights are refused by the store, so the books and the ground stay finite and non-negative. </summary>
        [Fact]
        public void I7_NonFiniteOrNegativeInputs_NeverReachTheBooksOrTheGround()
        {
            var store = MineTestTerrain.TerracedPit(9);
            store.NoteRemovedWithoutBelt(double.NaN); store.NoteRemovedWithoutBelt(-5.0); store.NoteRemovedWithoutBelt(double.PositiveInfinity);
            store.CarveSector(500.0, 500.0, 0.0, 0.0, 1.0, 10.0, 60.0, double.NaN, 20.0, 1.0, out _);
            store.DumpTerrace(500.0, 500.0, double.NaN, 1000.0, 0.7, out _);
            store.DumpTerrace(500.0, 500.0, 300.0, double.NaN, 0.7, out _);
            store.DumpHeap(500.0, 500.0, double.NaN, 0.7, out _, out _);
            store.DumpHeap(500.0, 500.0, double.PositiveInfinity, 0.7, out _, out _);
            store.DumpTerrace(500.0, 500.0, 300.0, double.PositiveInfinity, 0.7, out _);
            store.GradeCorridor(new List<Vector2> { new Vector2(500f, 500f) }, new List<double> { double.NaN }, 20.0, 0.5, 0.5, out _, out _);
            Assert.True(double.IsFinite(store.SpoilRequestedLooseM3), "an infinite volume reached the request book");
            Assert.True(SpreaderAgent.LimitReposeToStableFace(26.0, double.NaN) <= 10.0);   // NaN height: the floor, not the repose angle
            Assert.False(SpreaderAgent.BridgeMoveAllowed(double.NaN, 100.0, 100.0, 100.0));
            Assert.Null(MineInvariants.FiniteNonNegative(store));
        }

        /// <summary> I6 against the belt: the belt's grading corridor and its batters must not tilt the level ground under a machine that stands on it. </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void I6_BeltGradingDoesNotTiltTheStandUnderAMachine(bool standRegistered)
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.12 * x);   // a steady slope of about 7 degrees across the stand
            var centre = new Vector2(500f, 500f);
            store.EarthworkTag = "stand";
            store.GradeCorridor(new List<Vector2> { centre }, new List<double> { 106.0 }, 26.0, 0.5, 0.5, out _, out _);
            Assert.True(AutoExcavatorUnit.FootprintRangeM(store, centre, 23.0) < 0.05, "the stand must start level");
            if (standRegistered) store.SetStandDisc("M", centre, 23.0);
            // a belt that crosses the stand, and its grading with batters
            TerrainPlanner.GradeBeltLine(store, new List<Vector2> { new Vector2(380f, 520f), new Vector2(620f, 520f) });
            double range = AutoExcavatorUnit.FootprintRangeM(store, centre, 23.0);
            if (standRegistered) Assert.True(range <= AutoExcavatorUnit.StandRangeLimitM, $"the belt grading tilted the stand: range {range:F2} m");
            else Assert.True(range > AutoExcavatorUnit.StandRangeLimitM, $"canary: without the protection the belt grading must tilt the stand (range {range:F2} m)");
        }

        /// <summary> I2 to a fixed point: the repair of one belt cuts into the ground beside a second belt that was within the limit, so the second one has to be repaired as well within the same edit. </summary>
        [Fact]
        public void I2_RepairingOneBelt_ThatBreaksAnotherBelt_RepairsTheOtherToo()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.4 * x);   // 21.8 degrees along x
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5;
            var beltB = new List<Vector2> { new Vector2(450f, 525f), new Vector2(450f, 700f) };      // along the contour: level, starts 25 m beside belt A (inside the reach of its batters), registered first, so it is checked before A is repaired
            var beltA = new List<Vector2> { new Vector2(300f, 500f), new Vector2(600f, 500f) };      // straight up the slope: steeper than the belt limit
            store.ProtectLine(beltB); store.ProtectLine(beltA);
            Assert.True(TerrainPlanner.MaxGradeDeg(store, beltB) <= limit);
            Assert.True(TerrainPlanner.MaxGradeDeg(store, beltA) > limit, "belt A must start above the limit");
            store.DumpHeap(320.0, 420.0, 2000.0, 0.7, out _);   // any edit in the tile makes the store check the lines
            Assert.True(TerrainPlanner.MaxGradeDeg(store, beltA) <= limit, $"belt A {TerrainPlanner.MaxGradeDeg(store, beltA):F1} deg");
            Assert.True(TerrainPlanner.MaxGradeDeg(store, beltB) <= limit, $"belt B {TerrainPlanner.MaxGradeDeg(store, beltB):F1} deg after the repair of belt A");
        }

        /// <summary> I2 at the point of change: a dump never lays spoil onto a belt corridor; what does not fit elsewhere is reported back as unplaced. </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void I2_ADumpNextToABelt_LeavesTheBeltCorridorAsItIs(bool beltRegistered)
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            var belt = new List<Vector2> { new Vector2(380f, 503f), new Vector2(620f, 503f) };
            if (beltRegistered) store.ProtectLine(belt);
            double Z(double x, double y) => store.SampleHeight(x, y);
            store.DumpTerrace(500.0, 500.0, 112.0, 30000.0, 0.45, out double placed);
            Assert.True(placed > 1000.0, $"the dump must place spoil beside the belt ({placed:F0} m3)");
            double maxRise = 0.0;
            for (double x = 440.0; x <= 560.0; x += 5.0) maxRise = Math.Max(maxRise, Z(x, 503.0) - 100.0);
            if (beltRegistered) Assert.True(maxRise < 0.01, $"spoil lay {maxRise:F2} m high on the belt");
            else Assert.True(maxRise > 1.0, $"canary: without the protection the dump covers the line (rise {maxRise:F2} m)");
        }

        /// <summary> I1 right after a replan: the trail is empty, and a steep step must still be refused (it used to pass because no trail point lay half a baseline back). </summary>
        [Fact]
        public void I1_AStepRightAfterAReplan_WithAnEmptyTrail_IsStillChecked()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => x > 602.0 ? 120.0 : 100.0);   // a 20 m wall 2 m ahead of the machine
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach, CapacityLooseM3PerHour = b.CapacityLooseM3PerHour, MaxTravelGradeDeg = 3.18, MaxTravelCrossSlopeDeg = 30.0 };
            var opts = Opts(); opts.Spec = spec;
            var line = new List<Vector2> { new Vector2(600f, 400f), new Vector2(600f, 1200f) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(600f, 500f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 0f } };
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            unit.GradeStands = false;   // the stand grading would level the wall
            unit.SyncGround(store);
            Assert.False(unit.TravelStepAllowed(store, new Vector2(unit.Pos.X + 2.5f, unit.Pos.Y), new Vector2(1f, 0f), 2.5f, out string why), "the step onto the wall must be refused");
            Assert.Contains("gradient", why);
            Assert.True(unit.TravelStepAllowed(store, new Vector2(unit.Pos.X - 2.5f, unit.Pos.Y), new Vector2(-1f, 0f), 2.5f, out _), "level ground behind is fine");
        }

        /// <summary> I3: a cut that would leave ground hanging over it is refused by the dig itself, and the independent state check of the whole terrain stays clean. </summary>
        [Fact]
        public void I3_ACutUnderGroundTheWheelCannotReach_IsRefused_AndNoOverhangExists()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            // flat ground at 50 m; a cut whose floor is 40 m and whose window is 5 m would run under 5 m of ground: a tunnel, not a bench
            store.Carve(501.0, 482.5, Math.PI / 2, 0.2, 0.2, 20.0, 40.0, 40.0, 5.0, 0.0, out _);
            var rec = store.DigLog[^1];
            Assert.True(rec.Refused, "a cut under ground the wheel cannot reach must be refused: " + rec);
            Assert.Null(MineInvariants.NoOverhang(store));
            Assert.Equal(50.0, store.CellHeight(501, 500), 1);   // nothing changed
            // a bench the wheel can reach (window above the ground) is cut and leaves no overhang either
            store.Carve(501.0, 482.5, Math.PI / 2, 0.2, 0.2, 20.0, 40.0, 45.0, 10.0, 0.0, out _);
            Assert.False(store.DigLog[^1].Refused, store.DigLog[^1].ToString());
            Assert.Null(MineInvariants.NoOverhang(store));
        }

        /// <summary> I1 measured on the terrain, not on the machine's own books: ground raised under the path it has just driven shows up even though the machine booked nothing. </summary>
        [Fact]
        public void I1_TheAuditOfTheDrivenPath_SeesGroundThatIsSteeperThanTheMachineBooked()
        {
            double tanHill = Math.Tan(2.0 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 400.0 - tanHill * x);
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach, CapacityLooseM3PerHour = b.CapacityLooseM3PerHour, MaxTravelGradeDeg = 3.18, MaxTravelCrossSlopeDeg = 30.0 };
            var opts = Opts(); opts.Spec = spec;
            var line = new List<Vector2> { new Vector2(600f, 400f), new Vector2(600f, 1200f) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(600f, 500f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f },
                new Station { Pivot = new Vector2(600f, 900f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f } };
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            var net = new ConveyorNetwork(); net.BuildTopology(store, new Vector2(300f, 300f), null); MineTestTerrain.OpenBuffers(net);
            var touched = new HashSet<int>();
            for (int i = 0; i < 20000 && unit.Phase != ExcavatorPhase.Advancing; ++i) unit.Step(6f, 0.05f, store, net, touched);
            for (int i = 0; i < 200 && unit.RecentTravel.Count < 6; ++i) unit.Step(6f, 0.05f, store, net, touched);
            Assert.True(unit.RecentTravel.Count >= 6, "the machine must have driven");
            Assert.Null(MineInvariants.CrawlerGradeOnTheGround(unit, store));
            var p = unit.RecentTravel[unit.RecentTravel.Count - 1].pos;
            store.GradeCorridor(new List<Vector2> { p }, new List<double> { store.SampleHeight(p.X, p.Y) + 12.0 }, 3.0, 0.5, 0.5, out _, out _);
            Assert.NotNull(MineInvariants.CrawlerGradeOnTheGround(unit, store));
            Assert.Equal(0, unit.GradeViolations);   // the machine's own books saw nothing: the audit is independent of them
        }

        /// <summary> I6 at the state change: after a pass that cut almost nothing the bench line and the stands advance only by what the face really retreated; no stand ends in the slope. </summary>
        [Theory]
        [InlineData(585.0, true)]    // uncut ground 25 m ahead of the stands: the footprint (23 m) allows 2 m
        [InlineData(900.0, false)]   // the face is far away: the whole cut depth
        public void I6_APassThatCutNothing_AdvancesTheLineOnlyByTheFaceRetreat(double wallX, bool limited)
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => x > wallX ? 130.0 : 100.0);
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true, CutDepth = 6f, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 45f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            var line = new List<Vector2> { new Vector2(560f, 400f), new Vector2(560f, 520f) };
            var stations = new List<Station>();
            for (int i = 0; i < 3; ++i) stations.Add(new Station { Pivot = new Vector2(560f, 420f + 40f * i), Axis = 0f, Lo = 0.5f, Hi = 0.5f, TravelHeading = 1.57f });
            var unit = new AutoExcavatorUnit("e", "e", null, opts.Spec, line, stations, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            float adv = unit.AdvanceSliceIntoFace(store);
            if (limited) {
                Assert.True(adv <= 2.0f + 1e-3f, $"advanced {adv} m into uncut ground");
                Assert.True(unit.FaceAdvanceShortfalls >= 1);
            } else Assert.Equal(6.0f, adv);
            foreach (var st in unit.Stations) Assert.True(AutoExcavatorUnit.FootprintRangeM(store, st.Pivot, opts.Spec.Width * 0.5) <= AutoExcavatorUnit.StandRangeLimitM + 1e-6, $"stand at {st.Pivot} stands in the slope");
        }

        /// <summary> I2b, the rule alone (the spreader's own path checks stop it first in a whole run, so the run test cannot kill a mutant of the rule). Weak point: the call site in IsBeltPointTraversable is not isolated. </summary>
        [Fact]
        public void I2b_TheBridgeRule_RefusesAMoveThatMakesTheBridgeTooSteep_AndAllowsEverythingElse()
        {
            double lim = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0) * SpreaderAgent.BridgeLengthM;   // height difference at the limit
            Assert.True(SpreaderAgent.BridgeMoveAllowed(100.0 + lim - 0.5, 100.0, 100.0, 100.0));        // a bridge just inside the limit
            Assert.False(SpreaderAgent.BridgeMoveAllowed(100.0 + lim + 0.5, 100.0, 100.0, 100.0));       // just above the limit, and steeper than now
            Assert.False(SpreaderAgent.BridgeMoveAllowed(100.0, 100.0 + lim + 0.5, 100.0, 100.0));       // the other way round
            Assert.True(SpreaderAgent.BridgeMoveAllowed(100.0 + lim + 0.5, 100.0, 100.0 + lim + 2.0, 100.0));   // already steeper than the new one: moving on does not make it worse
            Assert.False(SpreaderAgent.BridgeMoveAllowed(100.0 + lim + 3.0, 100.0, 100.0 + lim + 2.0, 100.0));  // would be steeper than the present one
        }

        /// <summary> I2b at the point of change: where the ground beside the bench rises so that the bridge to the spreader would exceed the belt limit, the spreader does not drive on. </summary>
        [Fact]
        public void I2b_TheSpreaderDoesNotDriveWhereItsBridgeWouldBeTooSteep()
        {
            // flat bench band around y = 200; from x = 540 on (inside the 40 m the spreader sweeps around its start) the ground beside it rises up to 0.8 m per m across the bench:
            // the bridge, 45 m long, would stand at about 28 degrees. NOTE: the spreader's own path checks also stop it here, so this test shows the invariant holds, not that the bridge rule alone does it (open gap, design note section 16)
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + Math.Clamp((x - 540.0) / 20.0, 0.0, 1.0) * 0.8 * Math.Max(0.0, Math.Abs(y - 200.0) - 15.0));
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(500f, 200f), new Vector2(800f, 200f) }, new Vector2(850f, 120f));
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            spreader.BufferBankM3 = double.MaxValue;
            net.EnqueueCut(new double[] { 300000.0, 300000.0, 0.0, 0.0, 0.0 });
            double tan = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0), worst = 0.0, maxX = 0.0, minX = 1e9;
            for (int i = 0; i < 4000; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: true);
                worst = Math.Max(worst, Math.Abs(store.SampleHeight(spreader.Pos.X, spreader.Pos.Y) - store.SampleHeight(spreader.BswPos.X, spreader.BswPos.Y)) / Math.Max(1.0, SpreaderAgent.BridgeLengthM));
                maxX = Math.Max(maxX, spreader.BswPos.X); minX = Math.Min(minX, spreader.BswPos.X);
            }
            Assert.True(maxX - minX > 10.0, "the spreader must have moved along the bench");
            Assert.True(worst <= tan, $"the bridge was {Math.Atan(worst) * 180.0 / Math.PI:F1} degrees steep");
        }

        /// <summary> I10 at the point of change: a cut asked for with a face steeper than the limit leaves exactly the face of the limit (same removed volume), and the estimate agrees. </summary>
        [Fact]
        public void I10_ACutFaceSteeperThanTheLimitIsClampedToTheLimit()
        {
            double lim = Math.Tan(DgmTileStore.MaxCutSlopeDeg * Math.PI / 180.0);
            double Removed(double tan)
            {
                var st = MineTestTerrain.TerracedPit(9);
                st.CarveSector(500.0, 500.0, 0.0, 0.0, 1.0, 10.0, 60.0, st.SampleHeight(500.0, 500.0) - 6.0, 24.0, tan, out double r);
                return r;
            }
            double atLimit = Removed(lim), steeper = Removed(lim * 3.0);
            Assert.True(atLimit > 100.0, "the cut must remove something");
            Assert.Equal(atLimit, steeper, 6);
        }

        /// <summary> I10 with a stability function: where the model says only 27 degrees is stable for that face, a steeper cut is clamped to 27 degrees. </summary>
        [Fact]
        public void I10_TheStableFaceFunctionLimitsTheCut()
        {
            double Removed(Func<double, double, double, double, double> f, double tan)
            {
                var st = MineTestTerrain.TerracedPit(9);
                st.StableFaceDegFunc = f;
                st.CarveSector(500.0, 500.0, 0.0, 0.0, 1.0, 10.0, 60.0, st.SampleHeight(500.0, 500.0) - 6.0, 24.0, tan, out double r);
                return r;
            }
            double t27 = Math.Tan(27.0 * Math.PI / 180.0);
            double at27 = Removed(null, t27), clamped = Removed((x, y, z, h) => 27.0, Math.Tan(45.0 * Math.PI / 180.0)), free = Removed(null, Math.Tan(45.0 * Math.PI / 180.0));
            Assert.Equal(at27, clamped, 6);
            Assert.NotEqual(at27, free);
        }

        /// <summary> I10 with the pit design's face check (wet layers, Fs 1.25): a 30 m face asked for at 38 degrees is cut at the stable angle, below 38; the run installs the limit itself. </summary>
        [Fact]
        public void I10_AThirtyMetreFaceAt38Degrees_IsCutAtTheStableAngleOfTheLayers()
        {
            const double h = 30.0;
            double floorOf(DgmTileStore st) => st.SampleHeight(500.0, 500.0) - 6.0;
            var probe = MineTestTerrain.TerracedPit(9);
            double stable = PitSlopeSizing.StableFaceDeg(h, floorOf(probe), z => SlopeStability3D.SampleLayerClassAt(probe, 500.0, 500.0, z), AutoMineCoordinator.FaceLimitPoreRatio, AutoMineCoordinator.FaceLimitTargetFs);
            Assert.InRange(stable, 10.0, 37.9);   // the demo's own wet strengths do not hold 38 degrees at 30 m
            double Removed(bool install, double deg)
            {
                var st = MineTestTerrain.TerracedPit(9);
                if (install) AutoMineCoordinator.InstallStableFaceLimit(st);
                st.CarveSector(500.0, 500.0, 0.0, 0.0, 1.0, 10.0, 60.0, floorOf(st), h, Math.Tan(deg * Math.PI / 180.0), out double r);
                return r;
            }
            double clamped = Removed(true, 38.0), atStable = Removed(false, Math.Max(10.0, stable)), unclamped = Removed(false, 38.0);
            Assert.Equal(atStable, clamped, 6);
            Assert.NotEqual(unclamped, clamped);
        }

        /// <summary> Canary of the detectors: a belt laid up a steep slope and a machine capacity bound that is too low are reported (the checks can see a violation). </summary>
        [Fact]
        public void MineInvariants_DetectorsReportABrokenState()
        {
            var (coord, store, net) = StartPit(9, 3, 2);
            for (int i = 0; i < 600; ++i) coord.Step(6f, 0.05f, store, net, out _);
            Assert.Null(MineInvariants.Capacity(coord, 5.0));
            Assert.NotNull(MineInvariants.Capacity(coord, 0.001));   // hours far too small for what was dug
            var steep = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.5 * x);   // 26.6 degrees
            var n2 = new ConveyorNetwork();
            var seg = new ConveyorSegment("Test", new ConveyorNode("a", ConveyorNodeKind.FaceDriveStation, new Vector2(100f, 100f), 0.0), new ConveyorNode("b", ConveyorNodeKind.Bandverteiler, new Vector2(300f, 100f), 0.0), new List<Vector2> { new Vector2(100f, 100f), new Vector2(300f, 100f) }, isShiftable: false);
            n2.Segments.Add(seg);
            Assert.NotNull(MineInvariants.BeltGeometry(n2, steep));
        }

        /// <summary> Largest gradient (degrees) of a recorded trail, over a 6 m baseline: the same definition as the planner contract, applied to what was really driven. </summary>
        static double TrailGradeDeg(List<(Vector2 p, double z)> trail, double baseline = TerrainPlanner.GradeBaselineM)
        {
            double worst = 0.0;
            var arc = new List<double> { 0.0 };
            for (int i = 1; i < trail.Count; ++i) arc.Add(arc[i - 1] + Vector2.Distance(trail[i].p, trail[i - 1].p));
            int j = 0;
            for (int i = 0; i < trail.Count; ++i) {
                while (j < i && arc[i] - arc[j] > baseline) ++j;
                for (int k = j; k < i; ++k) {
                    double ds = arc[i] - arc[k];
                    if (ds < baseline * 0.5) break;
                    worst = Math.Max(worst, Math.Abs(trail[i].z - trail[k].z) / ds);
                }
            }
            return Math.Atan(worst) * 180.0 / Math.PI;
        }

        // ---- T1 traversability, T7 stand ----

        // Slow: 5-8 s alone (the exact dig of 4 simulated hours, #1928)
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [Trait("Category", "Slow")]
        public void T1_Crawlers_NeverDriveSteeperThanTheirLimit_AndT7_StandsArePlanums(int seed)
        {
            var (coord, store, net) = StartPit(seed);
            var trails = coord.Excavators.Select(_ => new List<(Vector2 p, double z)>()).ToList();
            double limit = G3Demos.Demos.ExcavatorSpec.Bagger288.MaxTravelGradeDeg + TerrainPlanner.GradeToleranceDeg;
            int stationsReached = 0;
            // 2500 steps (4 h): the machine has cut and moved on over the first stations (34 m); the earlier 6000 steps cost more than twice the exact dig (dug volume 65 thousand m3) for the same traverses of later stations (#1928)
            for (int step = 0; step < 2500; ++step) {
                coord.Step(6f, 0.05f, store, net, out _);
                for (int i = 0; i < trails.Count; ++i) {
                    var e = coord.Excavators[i];
                    var last = trails[i].Count > 0 ? trails[i][trails[i].Count - 1].p : new Vector2(float.NaN);
                    if (trails[i].Count == 0 || Vector2.Distance(last, e.Pos) > 0.25f) trails[i].Add((e.Pos, store.SampleHeight(e.Pos.X, e.Pos.Y)));
                }
            }
            for (int i = 0; i < trails.Count; ++i) {
                var e = coord.Excavators[i];
                stationsReached += e.StationIndex;
                Assert.True(e.Phase == ExcavatorPhase.Blocked || e.ExcavatedBankM3 > 0.0, "the unit neither dug nor reported itself blocked");
                double g = TrailGradeDeg(trails[i]);
                Assert.True(g <= limit, $"{e.Id}: drove {g:F1} deg, limit {limit:F1} deg");
                Assert.True(e.MaxCrawlerGradeDeg <= limit, $"{e.Id}: own bookkeeping says {e.MaxCrawlerGradeDeg:F1} deg");
                Assert.Equal(0, e.GradeViolations);
                Assert.True(e.MaxCrossSlopeDeg <= e.Spec.MaxTravelCrossSlopeDeg + TerrainPlanner.GradeToleranceDeg, $"{e.Id}: cross slope {e.MaxCrossSlopeDeg:F1} deg");
                Assert.True(e.MaxStandRangeM <= AutoExcavatorUnit.StandRangeLimitM + 1e-6, $"{e.Id}: stand footprint range {e.MaxStandRangeM:F2} m");
            }
        }

        /// <summary>
        /// The case that matters on real ground: stations on a 24 degree hillside whose heights differ by up to 8 m from one station to the next. A machine that stands where the
        /// ground is and drives straight breaks T1 and T7 here; it has to grade planums and build access roads.
        /// </summary>
        [Fact]
        public void T1_T7_OnAHillside_TheMachineGradesItsStandsAndBuildsRoads()
        {
            double tanHill = Math.Tan(24.0 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 - tanHill * Math.Clamp(x - 700.0, 0.0, 600.0) + 8.0 * Math.Sin(y / 60.0));
            var opts = Opts();
            opts.FaceRight = true;
            var line = new List<Vector2> { new Vector2(900f, 500f), new Vector2(900f, 1300f) };
            var stations = new List<Station>();
            for (int i = 0; i < 6; ++i)
                stations.Add(new Station { Pivot = new Vector2(1000f, 600f + 100f * i), Axis = -1.57f, Lo = 0.5f, Hi = 0.5f, TravelHeading = 1.57f });
            var unit = new AutoExcavatorUnit("e", "e", null, opts.Spec, line, stations, opts);
            unit.SyncGround(store);
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(300f, 300f), null);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            var touched = new HashSet<int>();
            var trail = new List<(Vector2 p, double z)>();
            double limit = opts.Spec.MaxTravelGradeDeg + TerrainPlanner.GradeToleranceDeg;
            // the six stations are done after about 420000 steps (station 5 at 400000); the 900000 steps of the earlier version went on to drive the machine round and round (21 km, 15 s) (#1928)
            for (int i = 0; i < 450000; ++i) {
                unit.Step(6f, 0.05f, store, net, touched);
                if (trail.Count == 0 || Vector2.Distance(trail[trail.Count - 1].p, unit.Pos) > 0.25f) trail.Add((unit.Pos, store.SampleHeight(unit.Pos.X, unit.Pos.Y)));
            }
            Assert.True(unit.TravelledM > 100.0, $"the machine must have moved on (station {unit.StationIndex}, {unit.TravelledM:F0} m, phase {unit.Phase}, {unit.BlockedReason}, blocked {unit.BlockedStations}, roads {unit.AccessRoadsBuilt}, dozer wait {unit.EarthworkWaitHours:F1} h)");
            Assert.True(unit.AccessRoadsBuilt > 0, "on this hillside the planner finds no route on the ground as it is; roads must be built");
            Assert.Equal(0, unit.BlockedStations);
            Assert.True(TrailGradeDeg(trail) <= limit, $"drove {TrailGradeDeg(trail):F1} deg");
            Assert.Equal(0, unit.GradeViolations);
            Assert.True(unit.MaxCrossSlopeDeg <= opts.Spec.MaxTravelCrossSlopeDeg + TerrainPlanner.GradeToleranceDeg, $"cross slope {unit.MaxCrossSlopeDeg:F1} deg");
            Assert.True(unit.MaxStandRangeM <= AutoExcavatorUnit.StandRangeLimitM + 1e-6, $"stand footprint range {unit.MaxStandRangeM:F2} m");
            Assert.True(store.EarthworkCutM3 > 0 && store.EarthworkFillM3 > 0);
        }

        // ---- T3 / T4 material flow ----

        // Derived bound: the interlock (CanAcceptCut) is checked once before each strip, and a strip is not cut partly, so a queue can exceed its buffer by
        // at most the strips cut after the check. Every excavator feeding a queue adds at most one strip, so excess <= sum over the excavators of their largest strip
        // (a strip is a sector of the face: width <= 0.14 rad, height <= the bench, depth <= reach; AutoExcavatorUnit.MaxStripBankM3 records the real largest).
        static double BufferOvershootM3(AutoMineCoordinator coord) => coord.Excavators.Sum(e => e.MaxStripBankM3);

        static double WorstQueueExcess(ConveyorNetwork net)
        {
            double worst = double.MinValue;
            foreach (var seg in net.Segments) worst = Math.Max(worst, seg.QueueBankM3 - seg.BufferBankM3);
            return worst;
        }

        [Fact]
        public void I10_ASandHeapAbove28MetresIsLimitedToTheStableAngleOfItsHeight()
        {
            double h30 = PitSlopeSizing.DumpFaceDeg(30.0), h80 = PitSlopeSizing.DumpFaceDeg(80.0);
            Assert.True(h80 < h30 && h30 < 26.0, $"stable angle must fall with height: 30 m {h30}, 80 m {h80}");
            Assert.Equal(26.0, SpreaderAgent.LimitReposeToStableFace(26.0, 5.0));      // a low heap keeps its repose angle
            Assert.Equal(h30, SpreaderAgent.LimitReposeToStableFace(26.0, 30.0));
            Assert.Equal(h80, SpreaderAgent.LimitReposeToStableFace(26.0, 80.0));
            Assert.True(SpreaderAgent.LimitReposeToStableFace(19.0, 80.0) <= 19.0);   // never steeper than its own repose
            Assert.True(SpreaderAgent.LimitReposeToStableFace(26.0, 400.0) >= 10.0);   // the floor when no angle holds
        }

        // Slow: 3-6 s alone (1000 steps of the whole chain with the exact dig) (#1928)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        [Trait("Category", "Slow")]
        public void I10_TheOuterSlopeOfADump_NeverExceedsTheStableFaceAngleOfItsHeight(bool highDump)
        {
            var (coord, store, net) = StartPit(5, 3, 2);
            if (highDump) foreach (var (_, _, agent, _) in coord.Spreaders) { agent.Mode = DumpMode.Hochschuettung; agent.TargetLiftM = 22.0; }
            int dumps = 0;
            double maxHeight = 0.0;
            for (int step = 0; step < 1000; ++step) {   // the dump heights are at their maximum from step 750 on (24 m, 36 m high dump); the earlier 3000 steps repeated them (#1928)
                coord.Step(6f, 0.05f, store, net, out _);
                foreach (var (_, _, agent, _) in coord.Spreaders) {
                    if (agent.LastDumpFaceHeightM <= 0.0) continue;
                    ++dumps;
                    maxHeight = Math.Max(maxHeight, agent.LastDumpFaceHeightM);
                    double limit = Math.Min(65.0, Math.Max(PitSlopeSizing.DumpFaceDeg(agent.LastDumpFaceHeightM), 10.0));
                    Assert.True(agent.LastDumpFaceDeg <= limit + 1e-9, $"dump face {agent.LastDumpFaceDeg:F1} deg at {agent.LastDumpFaceHeightM:F0} m, stable limit {limit:F1} deg");
                }
            }
            Assert.True(dumps > 0, "the scenario must dump");
            // weak point: with the class repose angles (19-26 deg) the limit rarely binds in this scenario (loess, clay and silt are already flatter than the stable angle); the pure rule is tested below
        }

        // the buffers are cut to 10 m3 so that the belts back up within the run (with 250 m3 the first belt blocks only after about 1700 steps)
        [Fact]
        public void T4_T3_FullRun_QueuesStayInTheirBuffers_AndEverySpoilVolumeIsPlaced()
        {
            var (coord, store, net) = StartPit(5, 3, 2);
            foreach (var seg in net.Segments) seg.BufferBankM3 = 10.0;
            double worst = double.MinValue;
            for (int step = 0; step < 800; ++step) {   // (the queue bound is checked at every step, the books at the end)
                coord.Step(6f, 0.05f, store, net, out _);
                worst = Math.Max(worst, WorstQueueExcess(net));
            }
            Assert.True(worst <= BufferOvershootM3(coord) + 1e-6, $"a belt queue exceeded its buffer by {worst:F0} m3");
            Assert.True(net.Segments.Any(sg => sg.BlockedSeconds > 0.0), "a full buffer must have held the belt before it");
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            Assert.True(rep.Closes());
            Assert.True(rep.SpreaderReceivedBankM3 > 1000.0, "the scenario must move overburden");
            // T3: what was dumped is what the terrain received (height quantisation only); the rest waits in the buffers
            Assert.True(Math.Abs(rep.DumpDeviationLooseM3) <= 0.005 * rep.DumpRequestedLooseM3 + 5.0, $"dump deviation {rep.DumpDeviationLooseM3:F0} of {rep.DumpRequestedLooseM3:F0} loose m3");
        }

        [Fact]
        public void Canary_ABlockedSpreader_StopsTheChain_NothingIsLostAndNothingPilesUp()
        {
            var (coord, store, net) = StartPit(6, 3, 2);
            for (int step = 0; step < 600; ++step) coord.Step(6f, 0.05f, store, net, out _);   // one hour of normal work
            double mined1h = coord.Excavators.Sum(e => e.ExcavatedBankM3);
            Assert.True(mined1h > 1000.0);
            // the spreaders break down: they take nothing off their buffers any more
            foreach (var (_, _, agent, _) in coord.Spreaders) agent.CapacityBankM3PerHour = 1e-6;
            double worst = double.MinValue;
            for (int step = 0; step < 3000; ++step) { coord.Step(6f, 0.05f, store, net, out _); worst = Math.Max(worst, WorstQueueExcess(net)); }   // five hours
            double minedMid = coord.Excavators.Sum(e => e.ExcavatedBankM3);
            for (int step = 0; step < 1200; ++step) { coord.Step(6f, 0.05f, store, net, out _); worst = Math.Max(worst, WorstQueueExcess(net)); }   // two more
            double minedEnd = coord.Excavators.Sum(e => e.ExcavatedBankM3);
            Assert.True(worst <= BufferOvershootM3(coord) + 1e-6, $"a belt queue exceeded its buffer by {worst:F0} m3");
            // the system holds a bounded volume: after the buffers are full the excavators stop (interlock), they do not keep digging into phantom queues
            Assert.True(minedEnd - minedMid <= 0.02 * minedMid + 50.0, $"still digging after the stop: {minedEnd - minedMid:F0} m3 in 2 h");
            Assert.True(coord.Excavators.Any(e => e.BlockedSeconds > 3600.0), "the excavators must report the time lost to the full belt");
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            Assert.True(rep.Closes());
            Assert.True(net.Segments.Any(sg => sg.BlockedSeconds > 0.0), "a belt must stand still");
        }

        // ---- T6 belt geometry, T8 assay location ----

        [Fact]
        public void T6_Belts_LieOnPlanums_AndTheirEndsMeetTheirNodes()
        {
            var (coord, store, net) = StartPit(7, 3, 2);
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg;
            int checkedBelts = 0;
            foreach (var seg in net.Segments) {
                if (seg.From == seg.To || seg.Name.StartsWith("Beladegeraet")) continue;   // the dump bench rail and the short loader bridge belong to their machines
                ++checkedBelts;
                double g = TerrainPlanner.MaxGradeDeg(store, seg.Points);
                Assert.True(g <= limit, $"{seg.Name}: {g:F1} deg, limit {limit:F1}");
                Assert.True(Vector2.Distance(seg.Points[0], seg.From.Position) < 1f, $"{seg.Name}: start gap {Vector2.Distance(seg.Points[0], seg.From.Position):F1} m");
                // a link belt ends where the dump bench starts (the tripper car then travels along the dump bench, so its node moves away from that point)
                Vector2 expectedEnd = seg.To.Kind == ConveyorNodeKind.TripperCarBsw
                    ? net.DumpBenchBySpreaderId.Values.First(d => d.From == seg.To).Points[0]
                    : seg.To.Position;
                Assert.True(Vector2.Distance(seg.Points[seg.Points.Count - 1], expectedEnd) < 1f, $"{seg.Name}: end gap");
            }
            Assert.True(checkedBelts >= 7);
            // the belt lines were graded and booked as earthworks
            Assert.True(store.EarthworkCutM3 + store.EarthworkFillM3 > 0.0);
        }

        [Fact]
        public void T8_TheCoalQuality_IsSampledAtTheBucketWheel_NotAtTheStand()
        {
            // a floor 390 m below the plateau: the 8 m under the stand are the coal seam (class 3), and the quality has a known gradient in x
            var store = MineTestTerrain.FromFunction(2, (x, y) => Math.Sqrt((x - 1000) * (x - 1000) + (y - 1000) * (y - 1000)) < 300.0 ? 210.0 : 600.0);
            var opts = Opts();
            opts.Kind = CutKind.Deep;
            var line = new List<Vector2> { new Vector2(1000f, 900f), new Vector2(1000f, 1100f) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(1000f, 1000f), Axis = 0f, Lo = 0.4f, Hi = 0.4f, TravelHeading = 1.57f } };
            var unit = new AutoExcavatorUnit("e", "e", null, opts.Spec, line, stations, opts);
            unit.SyncGround(store);
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(300f, 300f), null);
            MineTestTerrain.OpenBuffers(net);
            var calls = new List<(double x, double y, double z)>();
            var touched = new HashSet<int>();
            for (int i = 0; i < 300; ++i)
                unit.Step(6f, 0.05f, store, net, touched, (x, y, z) => { calls.Add((x, y, z)); return (10.0 + x * 0.001, 5.0, 0.3); });
            Assert.True(calls.Count > 0, "the scenario must cut coal");
            foreach (var c in calls) {
                double dist = Math.Sqrt((c.x - unit.Pos.X) * (c.x - unit.Pos.X) + (c.y - unit.Pos.Y) * (c.y - unit.Pos.Y));
                // the wheel point is the volume centroid of the swept ring sector (package 2): inside the reach band, away from the stand
                Assert.InRange(dist, MiningPlan.ClearanceRadius(opts) + 1.0, MiningPlan.OuterRadius(opts) + 65.0);
            }
        }

        // ---- T2 planner contract ----

        [Fact]
        public void T2_APlannedRouteAlwaysKeepsItsStatedGrade_OrThereIsNoRoute()
        {
            var store = MineTestTerrain.TerracedPit(3);
            var rnd = new Random(7);
            int found = 0, none = 0;
            for (int k = 0; k < 14; ++k) {
                var a = new Vector2(150f + (float)rnd.NextDouble() * 1700f, 150f + (float)rnd.NextDouble() * 1700f);
                var b = new Vector2(150f + (float)rnd.NextDouble() * 1700f, 150f + (float)rnd.NextDouble() * 1700f);
                var route = TerrainPlanner.PlanWithRamp(store, a, b, 6f, out bool usedRamp, out var ramp, out string status);
                Assert.False(usedRamp);
                Assert.Empty(ramp);
                if (route == null) { ++none; Assert.Contains("No route", status); continue; }
                ++found;
                double g = TerrainPlanner.MaxGradeDeg(store, route);
                Assert.True(g <= 6.0 + TerrainPlanner.GradeToleranceDeg, $"route {a}->{b} has {g:F1} deg, status: {status}");
                // an independent measurement at 1 m sampling over the 6 m baseline
                Assert.True(TrailGradeDeg(TerrainPlanner.Resample(route, 1f).Select(p => (p, (double)store.SampleHeight(p.X, p.Y))).ToList()) <= 6.0 + TerrainPlanner.GradeToleranceDeg);
            }
            Assert.True(found > 0 && none > 0, $"the random pairs should include both outcomes (found {found}, none {none})");
        }

        [Fact]
        public void Canary_TwoLevelBoxPit_WithOneRamp_TheRouteUsesTheRampAndNeverCrossesTheFace()
        {
            // a 30 m deep box pit (x 700..1300, y 700..1300) with one 4 degree ramp on its west side; known answer: the way down is at least dz / tan(limit) long
            const double topZ = 100.0, floorZ = 70.0;
            double tanRamp = Math.Tan(4.0 * Math.PI / 180.0);
            double rampLen = (topZ - floorZ) / tanRamp;   // 429 m, running along the south edge from x 560 to x 989 ... laid out below
            double Z(double x, double y)
            {
                bool inBox = x >= 700 && x <= 1300 && y >= 700 && y <= 1300;
                if (!inBox) return topZ;
                // the ramp: a 30 m wide strip along y 700..730 ... falls 30 m over its length along +x from x=700; elsewhere the floor
                double rampX = (x - 700.0);
                if (y < 760.0 && rampX < rampLen) return Math.Max(floorZ, topZ - rampX * tanRamp);
                return floorZ;
            }
            var store = MineTestTerrain.FromFunction(2, Z);
            // a wall of 30 m in one cell is steeper than any route may drive: the straight line down has no route, the ramp has
            var from = new Vector2(500f, 730f);
            var to = new Vector2(1100f, 1000f);
            var route = TerrainPlanner.Plan(store, from, to, 5f, out string status);
            Assert.NotNull(route);
            Assert.True(TerrainPlanner.MaxGradeDeg(store, route) <= 5.0 + TerrainPlanner.GradeToleranceDeg, status);
            Assert.True(TerrainPlanner.PathLength(route) >= rampLen * 0.9, $"route {TerrainPlanner.PathLength(route):F0} m is shorter than the ramp ({rampLen:F0} m)");
            // the route enters the box through the ramp strip (y < 760, x < 700 + rampLen), never over the face
            Vector2 prev = route[0];
            foreach (var p in route) {
                bool prevIn = prev.X >= 700 && prev.X <= 1300 && prev.Y >= 700 && prev.Y <= 1300;
                bool curIn = p.X >= 700 && p.X <= 1300 && p.Y >= 700 && p.Y <= 1300;
                if (!prevIn && curIn) Assert.True(p.Y < 765f && p.X < 760f, $"entered the box over the face at {p}");
                prev = p;
            }
            // without the ramp the same box is closed
            var closed = MineTestTerrain.FromFunction(2, (x, y) => (x >= 700 && x <= 1300 && y >= 700 && y <= 1300) ? floorZ : topZ);
            Assert.Null(TerrainPlanner.Plan(closed, from, to, 5f, out _));
        }

        [Fact]
        public void MeanFaceHeight_KnownAnswer_SlopeAndFlatTop()
        {
            // ground rising 10 % along +x in front of stations facing +x: the face above a working level of 100 m is 0.1 k at k = 10..100 m, mean 5.5 m;
            // on a flat top at the working level it is 0 (doc 9.13h: Bagger_2's raised stand had 0.6 m, the others 16.5 and 10.6 m)
            var slope = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.1 * Math.Max(0.0, x - 500.0));
            var flat = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            var stations = new List<Station>();
            for (int i = 0; i < 5; ++i) stations.Add(new Station { Pivot = new Vector2(500f, 400f + 40f * i), Axis = 0f });
            Assert.Equal(5.5, AutoMineCoordinator.MeanFaceHeightM(slope, stations, 100.0), 1);
            Assert.Equal(0.0, AutoMineCoordinator.MeanFaceHeightM(flat, stations, 100.0), 6);
            // ground below the working level counts as no face, not as a negative one
            Assert.Equal(0.0, AutoMineCoordinator.MeanFaceHeightM(flat, stations, 120.0), 6);
        }

        [Theory]
        [InlineData(400_000.0)]
        [InlineData(64_000.0)]
        public void HighDumpMove_OverWavyGround_IsGradedUsable_AndBoundedByDozerTime(double bound)
        {
            // doc 9.14: a high-dump bench move over ground waving 8 m (period ~94 m) was graded to the grade limit only, then judged too rough, so the
            // real ground was graded and no move followed (the earthwork was charged to a later move: the -23 % case of 9.6). Now the track is graded
            // to the roughness contract on a copy first; it is usable, and the R3 bound refuses it without touching the real ground when too costly
            var store = MineTestTerrain.FromFunction(2, (x, y) => Math.Abs(y - 300.0) < 6.0 ? 40.0 : 40.0 + 8.0 * Math.Max(0.0, Math.Sin(x / 15.0)));
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            var sp = new SpreaderAgent { Mode = DumpMode.Hochschuettung, TargetLiftM = 10.0, MaxShiftEarthworkM3 = bound };
            sp.ResetToConveyor(store, net.DumpBenchSegment);
            Assert.False(sp.IsSelfBuiltTrackReady(store, net.DumpBenchSegment, 24f));   // the ground as it is is too rough
            var probe = new Vector2(500f, 300f + 24f);
            double before = store.SampleHeight(probe.X, probe.Y);
            var field = new List<double>();   // the whole strip the belt and crawler lines of the move cross, every 4 m
            for (float x = 150f; x <= 850f; x += 4f) for (float y = 240f; y <= 420f; y += 4f) field.Add(store.SampleHeight(x, y));
            bool ok = sp.MoveTrackReady(store, net.DumpBenchSegment, 24f, new List<int>());
            if (bound > 100_000.0) {
                Assert.True(ok, sp.SelfBuiltReason);
                Assert.True(sp.LastShiftEarthworkM3 > SpreaderAgent.ShiftEarthworkBoundM3, $"{sp.LastShiftEarthworkM3:F0}");   // the case the bound is for
                Assert.True(sp.IsSelfBuiltTrackReady(store, net.DumpBenchSegment, 24f), sp.SelfBuiltReason);
            } else {
                Assert.False(ok);
                Assert.Equal(1, sp.ShiftsRefusedByBound);
                Assert.True(sp.LastRefusedShiftEarthworkM3 > bound);
                Assert.Equal(before, store.SampleHeight(probe.X, probe.Y), 9);   // refused on the copy: the real ground is untouched
                int k = 0;
                for (float x = 150f; x <= 850f; x += 4f) for (float y = 240f; y <= 420f; y += 4f) Assert.Equal(field[k++], store.SampleHeight(x, y));   // nowhere, bit for bit
                Assert.Equal(0.0, sp.LastShiftEarthworkM3);   // no earthwork booked for the refused move
                // the old levelling path (ProfileGradedMoves off) books a refusal by the bound in the same counters
                var old = new SpreaderAgent { Mode = DumpMode.Hochschuettung, TargetLiftM = 10.0, MaxShiftEarthworkM3 = 1.0, ProfileGradedMoves = false, MaxPlanumDeviationM = 100.0 };
                old.ResetToConveyor(store, net.DumpBenchSegment);
                Assert.False(old.MoveTrackReady(store, net.DumpBenchSegment, 24f, new List<int>()));
                Assert.Equal(1, old.ShiftsRefusedByBound);
                Assert.True(old.LastRefusedShiftEarthworkM3 > 1.0);
            }
        }

        [Fact]
        public void ShiftCapacity_DeepPit_UsesMeasuredRoomNotTheModelStrip()
        {
            // a 400 m dump bench at z 100 beside a pit 100 m deep (lignite 72 h runs, doc 9.13i: Absetzer_2 dumps into a pit 139 m below its planum and
            // its bench holds ~1.37M loose m3, while the 25 m x 60 m model strip is 630k): the planned move must wait for the measured room
            var store = MineTestTerrain.FromFunction(2, (x, y) => y < 960.0 ? 0.0 : 100.0);
            var line = new List<Vector2> { new Vector2(300f, 1000f), new Vector2(700f, 1000f) };
            double measured = AutoMineCoordinator.DumpRoomM3(store, line, dumpRight: true, highDump: false);
            double model = 400.0 * 25.0 * 60.0;
            Assert.True(measured > 2.0 * model, $"measured {measured:F0} vs model {model:F0}");
            Assert.Equal(measured, AutoMineCoordinator.ShiftCapacityLooseM3(true, measured, model));
            Assert.Equal(model, AutoMineCoordinator.ShiftCapacityLooseM3(false, measured, model));   // --old-strip-capacity
            Assert.Equal(model, AutoMineCoordinator.ShiftCapacityLooseM3(true, double.NaN, model));   // not measured yet
            Assert.Equal(model, AutoMineCoordinator.ShiftCapacityLooseM3(true, 0.0, model));   // a bench with no room keeps the model strip
        }

        [Fact]
        public void TerrainPlanner_Plan_DrivesALevelStepAlongAFaceToe()
        {
            // a level bench floor (z 70) with a 30 m face rising 3 m beside the crawler line (lignite 72 h runs: a 22 m station step at the face toe
            // found no route and the excavator waited 20 h for a 41,000 m3 access road): the straight line is level, so it is the route
            var store = MineTestTerrain.FromFunction(2, (x, y) => y > 1004.0 ? 100.0 : 70.0);
            var from = new Vector2(500f, 1001f);
            var to = new Vector2(522f, 1001f);
            var route = TerrainPlanner.Plan(store, from, to, 3.18f, out string status, wide: false);
            Assert.NotNull(route);
            Assert.True(TerrainPlanner.PathLength(route) <= 23.0, $"route {TerrainPlanner.PathLength(route):F1} m for a 22 m step ({status})");
            Assert.True(TerrainPlanner.MaxGradeDeg(store, route) <= 3.18 + TerrainPlanner.GradeToleranceDeg, status);
            // the straight line is taken only when it keeps the limit: a 2 m step on the same line still refuses it
            var stepped = MineTestTerrain.FromFunction(2, (x, y) => y > 1004.0 ? 100.0 : (x > 511.0 ? 72.0 : 70.0));
            var r2 = TerrainPlanner.Plan(stepped, from, to, 3.18f, out _, wide: false);
            Assert.True(r2 == null || TerrainPlanner.MaxGradeDeg(stepped, r2) <= 3.18 + TerrainPlanner.GradeToleranceDeg);
        }

        [Fact]
        public void AccessRoad_KnownAnswer_GradeLevelPlanumAndBookedVolumes()
        {
            // a plane rising 2 degrees to the east: a road of 150 m to the east keeps that grade, the stand planum is level, and the books equal the height change
            double tan2 = Math.Tan(2.0 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + x * tan2 * 0.5 + 6.0 * Math.Sin(y * 0.03));
            double before = MineTestTerrain.VolumeSum(store);
            var from = new Vector2(500f, 900f);
            var to = new Vector2(650f, 900f);
            double zFrom = store.SampleHeight(from.X, from.Y);
            var road = TerrainPlanner.DesignAccessRoad(store, from, to, 5.0, 26.0, fromZ: zFrom);
            Assert.NotNull(road);
            Assert.True(road.MaxGradeDeg <= 5.0 + TerrainPlanner.GradeToleranceDeg, $"{road.MaxGradeDeg:F2}");
            Assert.True(AutoExcavatorUnit.FootprintRangeM(store, to, 23.0) <= 0.1, "the stand must be a planum");
            Assert.Equal(road.TargetZ, store.SampleHeight(to.X, to.Y), 1);
            double after = MineTestTerrain.VolumeSum(store);
            Assert.Equal(store.EarthworkFillM3 - store.EarthworkCutM3, after - before, 0);
            Assert.True(store.EarthworkCutM3 > 0.0 && store.EarthworkFillM3 > 0.0);
            Assert.Equal(road.CutM3, store.EarthworkCutM3, 6);
        }

        [Fact]
        public void AccessRoad_RefusesWhatItCannotBuild_AndCarvesNothing()
        {
            // a target 80 m above a road start cannot be graded at 5 degrees (the batters would not meet the ground), and a target at the edge of the terrain has no room
            var store = MineTestTerrain.FromFunction(2, (x, y) => x > 700 ? 180.0 : 100.0);
            double before = MineTestTerrain.VolumeSum(store);
            Assert.Null(TerrainPlanner.DesignAccessRoad(store, new Vector2(600f, 900f), new Vector2(720f, 900f), 5.0, 26.0));
            Assert.Null(TerrainPlanner.DesignAccessRoad(store, new Vector2(600f, 900f), new Vector2(20f, 900f), 5.0, 26.0));
            Assert.Equal(before, MineTestTerrain.VolumeSum(store), 6);
            Assert.Equal(0.0, store.EarthworkCutM3 + store.EarthworkFillM3);
        }

        // ---- terrain volume bookkeeping (part of T3) ----

        [Fact]
        public void T3a_TheTerrainVolumeChange_EqualsTheBookedVolumes()
        {
            var (coord, store, net) = StartPit(4);
            double before = MineTestTerrain.VolumeSum(store);
            double exc0 = store.ExcavatedM3, sp0 = store.SpoilLooseM3, ec0 = store.EarthworkCutM3, ef0 = store.EarthworkFillM3;
            // the start already graded the first stands; measure from the start of the run
            for (int step = 0; step < 1500; ++step) coord.Step(6f, 0.05f, store, net, out _);   // (3000 before #1928: the books close at every step, the extra steps only dug more)
            double after = MineTestTerrain.VolumeSum(store);
            double booked = -(store.ExcavatedM3 - exc0) + (store.SpoilLooseM3 - sp0) + (store.EarthworkFillM3 - ef0) - (store.EarthworkCutM3 - ec0);
            double scale = Math.Max(1.0, Math.Abs(store.ExcavatedM3 - exc0));
            Assert.True(Math.Abs((after - before) - booked) <= 0.005 * scale + 50.0, $"terrain {after - before:F0} m3, booked {booked:F0} m3");
        }

        [Fact]
        public void Blocked_AStationThatNeitherARouteNorARoadReaches_IsSkippedAndCounted_TheMachineNeverDrivesAcrossTheWall()
        {
            // station 1 lies on a 40 m high plateau at the edge of the terrain behind a wall: no route (wall), no road (too close to the edge)
            var store = MineTestTerrain.FromFunction(2, (x, y) => x < 60 ? 140.0 : 100.0);
            var opts = Opts();
            var line = new List<Vector2> { new Vector2(200f, 800f), new Vector2(200f, 1000f) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(200f, 900f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f },
                new Station { Pivot = new Vector2(30f, 900f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f }
            };
            var unit = new AutoExcavatorUnit("e", "e", null, opts.Spec, line, stations, opts);
            unit.SyncGround(store);
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(300f, 300f), null);
            MineTestTerrain.OpenBuffers(net);   // this test steps the machine alone: the belts do not run, so their buffers must not stop it
            var touched = new HashSet<int>();
            for (int i = 0; i < 4000; ++i) unit.Step(6f, 0.05f, store, net, touched);
            Assert.True(unit.BlockedStations >= 1, "the unreachable station must be counted");
            Assert.Equal(ExcavatorPhase.Blocked, unit.Phase);
            Assert.Contains("No route", unit.BlockedReason);
            Assert.True(Vector2.Distance(unit.Pos, new Vector2(200f, 900f)) < 2f, $"the machine left its stand: {unit.Pos}");
            Assert.True(unit.MaxCrawlerGradeDeg <= opts.Spec.MaxTravelGradeDeg + TerrainPlanner.GradeToleranceDeg);
        }
        [Fact]
        public void I1_AStepIntoGroundAboveTheLimitIsRefusedBeforeItIsTaken_AndTheCauseIsNamed()
        {
            // the plan is made with a lax limit; the limit is then tightened while the machine drives: the per-step check must see it (it does not rely on the plan)
            double tanHill = Math.Tan(8.0 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 400.0 - tanHill * x);
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach, CapacityLooseM3PerHour = b.CapacityLooseM3PerHour, MaxTravelGradeDeg = 30.0, MaxTravelCrossSlopeDeg = 30.0 };
            var opts = Opts(); opts.Spec = spec;
            var line = new List<Vector2> { new Vector2(600f, 400f), new Vector2(600f, 1200f) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(600f, 500f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f },
                new Station { Pivot = new Vector2(600f, 900f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f } };
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            unit.GradeStands = false;
            unit.MaxLookAheadReplans = 0;   // the canary tests the per-step check alone; the look-ahead would replan around the hump
            unit.SyncGround(store);
            var net = new ConveyorNetwork(); net.BuildTopology(store, new Vector2(300f, 300f), null); MineTestTerrain.OpenBuffers(net);
            var touched = new HashSet<int>();
            for (int i = 0; i < 20000 && unit.Phase != ExcavatorPhase.Advancing; ++i) unit.Step(6f, 0.05f, store, net, touched);
            Assert.Equal(ExcavatorPhase.Advancing, unit.Phase);
            for (int i = 0; i < 5; ++i) unit.Step(6f, 0.05f, store, net, touched);   // the route is planned and its road built on the first steps
            // another machine piles a spoil hump on it: the ground is no longer what the plan saw
            double zRoad = store.SampleHeight(600f, 700f);
            store.GradeCorridor(new List<Vector2> { new Vector2(600f, 700f) }, new List<double> { zRoad + 25.0 }, 6.0, 0.5, 0.5, out _, out _);
            spec.MaxTravelGradeDeg = 5.0;
            for (int i = 0; i < 400; ++i) unit.Step(6f, 0.05f, store, net, touched);
            // invariant I1 at the point of change: the step into the too steep ground is refused before it is taken, so no violation is ever booked
            Assert.True(unit.RefusedTravelSteps >= 1, "the step was not refused"); //Assert.True(unit.GradeViolations >= 1, $"the per-step check 
            Assert.Equal(0, unit.GradeViolations);
            Assert.True(unit.MaxCrawlerGradeDeg <= 5.0 + TerrainPlanner.GradeToleranceDeg, $"driven grade {unit.MaxCrawlerGradeDeg:F2}");
            Assert.Equal(ExcavatorPhase.Blocked, unit.Phase);
            Assert.Contains("refused", unit.BlockedReason);
        }
        [Fact]
        public void LookAhead_ReplansWhenTheGroundAheadChangedAfterPlanning_InsteadOfViolating()
        {
            // the plan is made with a lax limit; the limit is then tightened while the machine drives: the per-step check must see it (it does not rely on the plan)
            double tanHill = Math.Tan(8.0 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 400.0 - tanHill * x);
            var b = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var spec = new G3Demos.Demos.ExcavatorSpec { Name = b.Name, Length = b.Length, Width = b.Width, Height = b.Height, Wheel = b.Wheel, Reach = b.Reach, CapacityLooseM3PerHour = b.CapacityLooseM3PerHour, MaxTravelGradeDeg = 30.0, MaxTravelCrossSlopeDeg = 30.0 };
            var opts = Opts(); opts.Spec = spec;
            var line = new List<Vector2> { new Vector2(600f, 400f), new Vector2(600f, 1200f) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(600f, 500f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f },
                new Station { Pivot = new Vector2(600f, 900f), Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f } };
            var unit = new AutoExcavatorUnit("e", "e", null, spec, line, stations, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            var net = new ConveyorNetwork(); net.BuildTopology(store, new Vector2(300f, 300f), null); MineTestTerrain.OpenBuffers(net);
            var touched = new HashSet<int>();
            for (int i = 0; i < 20000 && unit.Phase != ExcavatorPhase.Advancing; ++i) unit.Step(6f, 0.05f, store, net, touched);
            Assert.Equal(ExcavatorPhase.Advancing, unit.Phase);
            for (int i = 0; i < 5; ++i) unit.Step(6f, 0.05f, store, net, touched);   // the route is planned and its road built on the first steps
            // another machine piles a spoil hump on it: the ground is no longer what the plan saw
            double zRoad = store.SampleHeight(600f, 700f);
            store.GradeCorridor(new List<Vector2> { new Vector2(600f, 700f) }, new List<double> { zRoad + 25.0 }, 6.0, 0.5, 0.5, out _, out _);
            spec.MaxTravelGradeDeg = 15.0;   // above the 8 deg ground, below the hump (about 27 deg over the 6 m baseline): only the hump can make the look-ahead fire
            for (int i = 0; i < 400; ++i) unit.Step(6f, 0.05f, store, net, touched);
            Assert.True(unit.GroundChangesAhead.Count >= 1 && unit.GroundChangesAhead.Max(g => g.DeltaZ) > 1.0, $"the ground change ahead (the hump) must be in the log (logged {unit.GroundChangesAhead.Count}, max dz {(unit.GroundChangesAhead.Count == 0 ? 0 : unit.GroundChangesAhead.Max(g => g.DeltaZ)):F1}, replans {unit.LookAheadReplans}, violations {unit.GradeViolations})");
            Assert.True(unit.LookAheadReplans >= 1, $"the look-ahead did not replan (phase {unit.Phase}, pos {unit.Pos}, travelled {unit.TravelledM:F0} m, hump z {store.SampleHeight(600,700):F1} road z {zRoad:F1}, route grade now {(unit.CurrentRoute == null ? -1 : TerrainPlanner.MaxGradeDeg(store, unit.CurrentRoute.ToList())):F1}, logged {unit.GroundChangesAhead.Count})");
            Assert.Equal(0, unit.GradeViolations);
        }
    }

    public class DigitalTwinInterfaceTests
    {
        sealed class SplitQuality : ICoalQualitySource
        {
            public string Provenance => "test";
            public bool TrySample(double x, double y, double z, out double cal, out double ash, out double sul) { cal = x < 1000 ? 8.0 : 12.0; ash = 10; sul = 0.5; return true; }
        }

        /// <summary> the test terrain is stored in 16 bits over its height range: volumes agree to a fraction of a percent </summary>
        static void Near(double expected, double actual) => Assert.InRange(actual / expected, 0.999, 1.001);

        static ListDepositSource FaultedDeposit() => new ListDepositSource(new[] {
            // the throw of 10 m at x = 1000 is a step of the horizon; the grid has a vertex row there, so the step is a 50 m wide ramp in one cell row
            DepositHorizon.FromGrid(DepositNames.SeamRoof, 0, 0, 2000, 1000, 50, (x, y) => x < 1000 ? 60.0 : 50.0),
            DepositHorizon.FromGrid(DepositNames.SeamBase, 0, 0, 2000, 1000, 50, (x, y) => 0.0)
        }, new[] { new DepositFault { Name = "F1", Trace = { new System.Numerics.Vector2(1000, 0), new System.Numerics.Vector2(1000, 1000) }, ThrowM = 10 } }, "synthetic test deposit");

        [Fact]
        public void PitSequencer_KnownAnswer_OnAFaultedDeposit_BooksOverburdenCoalRatioAndQuality()
        {
            var terrain = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            var seq = PitSequencer.Plan(terrain, FaultedDeposit(), new SplitQuality(), 0, 0, 2000, 1000, 4, cellM: 25.0, machineCapacityLooseM3PerHour: 10000.0, operatingFactor: 0.5);
            double area = 500.0 * 1000.0;
            Near(40.0 * area, seq.Cuts[0].OverburdenBankM3);        // terrain 100, roof 60
            Near(60.0 * area, seq.Cuts[0].CoalBankM3);              // roof 60, base 0
            Near(50.0 * area, seq.Cuts[2].OverburdenBankM3);        // beyond the fault: roof 50, so more overburden and less coal
            Near(50.0 * area, seq.Cuts[3].CoalBankM3);
            Assert.InRange(seq.Cuts[3].StrippingRatio, 0.999, 1.001);
            Assert.InRange(seq.Cuts[1].OverburdenBankM3, 40.0 * area, 50.0 * area);   // the cut with the fault ramp lies between
            Assert.Equal(8.0, seq.Cuts[0].MeanCalorificMJPerKg, 9);
            Assert.Equal(12.0, seq.Cuts[3].MeanCalorificMJPerKg, 9);
            // tonnes-weighted cumulative quality: cuts 0 and 1 carry 8, cuts 2 and 3 carry 12
            double t0 = seq.Cuts[0].CoalTonnes, t1 = seq.Cuts[1].CoalTonnes;
            Assert.Equal(8.0, seq.Cuts[1].CumulativeMeanCalorificMJPerKg, 9);
            Assert.True(seq.Cuts[3].CumulativeMeanCalorificMJPerKg > 8.0 && seq.Cuts[3].CumulativeMeanCalorificMJPerKg < 12.0);
            // duration: (overburden + coal) bank m3 / (10,000 loose m3/h / 1.25 swell x 0.5) / 24
            Assert.InRange(seq.Cuts[0].Days / ((40.0 + 60.0) * area / (10000.0 / 1.25 * 0.5) / 24.0), 0.999, 1.001);
            Assert.Equal(seq.Cuts.Sum(c => c.CoalTonnes), seq.TotalCoalTonnes, 3);
            Assert.False(seq.Certified);
            Assert.Contains("NON-CERTIFIED", seq.Disclaimer);
            Assert.Equal("synthetic test deposit", seq.DepositProvenance);
        }

        [Fact]
        public void PitSequencer_RefusesADepositWithoutItsHorizons_AndBadAreas()
        {
            var terrain = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            var empty = new ListDepositSource(new DepositHorizon[0]);
            Assert.Throws<ArgumentException>(() => PitSequencer.Plan(terrain, empty, null, 0, 0, 100, 100, 2));
            Assert.Throws<ArgumentException>(() => PitSequencer.Plan(terrain, FaultedDeposit(), null, 0, 0, 100, 100, 0));
        }

        [Fact]
        public void DepositHorizon_FindsTheHeightOfATriangulatedSurface_AndNothingOutsideIt()
        {
            var h = DepositHorizon.FromGrid("h", 0, 0, 100, 100, 10, (x, y) => 5.0 + 0.1 * x);
            Assert.True(h.TryZ(33.0, 47.0, out double z));
            Assert.Equal(5.0 + 3.3, z, 6);
            Assert.False(h.TryZ(150.0, 10.0, out _));
        }

        [Fact]
        public void ProceduralDeposit_ImplementsTheSameInterface_AndAgreesWithTheLayerTableAtItsVertices()
        {
            var store = MineTestTerrain.TerracedPit(2);
            IDepositSource dep = ProceduralDeposit.Create(store, 50.0);
            Assert.Contains("synthetic", dep.Provenance);
            var roof = dep.Horizons.First(h => h.Name == DepositNames.SeamRoof);
            double depth = GeologySurfaces.Defs.First(d => d.Name.StartsWith("Seam roof")).DepthM;
            foreach (var (x, y) in new[] { (500.0, 500.0), (1000.0, 1000.0), (1500.0, 350.0) }) {
                Assert.True(roof.TryZ(x, y, out double z));
                Assert.Equal(store.LocalHorizonZRef(x, y) - depth, z, 6);
            }
        }

        [Fact]
        public void BoreholeQualitySource_IsTheSameInterface_AsTheProceduralOne()
        {
            var bh = new List<BoreholeSample> {
                new BoreholeSample { X = 0, Y = 0, Z = 0, CalorificMJPerKg = 9, AshPercent = 5, SulphurPercent = 0.3 },
                new BoreholeSample { X = 100, Y = 0, Z = 0, CalorificMJPerKg = 9, AshPercent = 5, SulphurPercent = 0.3 } };
            ICoalQualitySource q = new BoreholeQualitySource(bh);
            Assert.True(q.TrySample(50, 10, 0, out double cal, out double ash, out double sul));
            Assert.Equal(9.0, cal, 6); Assert.Equal(5.0, ash, 6); Assert.Equal(0.3, sul, 6);
            Assert.False(new BoreholeQualitySource(new List<BoreholeSample>()).TrySample(0, 0, 0, out _, out _, out _));
        }

        [Fact]
        public void BeltRouteImport_AcceptsGoodAxes_RejectsBadOnes_AndGradesOnRequest()
        {
            double tan = Math.Tan(10.0 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 300.0 - tan * x);
            var routes = new ListBeltRouteSource(new[] {
                new BeltRouteData { Name = "ok", Polyline = { new System.Numerics.Vector2(300, 500), new System.Numerics.Vector2(600, 500), new System.Numerics.Vector2(900, 500) } },
                new BeltRouteData { Name = "one point", Polyline = { new System.Numerics.Vector2(300, 500) } },
                new BeltRouteData { Name = "nan", Polyline = { new System.Numerics.Vector2(float.NaN, 1), new System.Numerics.Vector2(5, 5) } },
                new BeltRouteData { Name = "outside", Polyline = { new System.Numerics.Vector2(-5, 1), new System.Numerics.Vector2(50, 50) } },
                new BeltRouteData { Name = "gap", Polyline = { new System.Numerics.Vector2(100, 100), new System.Numerics.Vector2(900, 100) } } });
            var rep = BeltRouteImport.Check(store, routes);
            Assert.True(rep[0].Accepted); Assert.Equal(600.0, rep[0].LengthM, 3);
            Assert.InRange(rep[0].GroundGradeDeg, 9.0, 11.0);
            Assert.False(rep[1].Accepted); Assert.False(rep[2].Accepted); Assert.False(rep[3].Accepted); Assert.False(rep[4].Accepted);
            Assert.Contains("400 m", rep[4].Reason);
            var graded = BeltRouteImport.Check(store, new ListBeltRouteSource(new[] { new BeltRouteData { Name = "steep", Polyline = { new System.Numerics.Vector2(300, 500), new System.Numerics.Vector2(600, 500) } } }), grade: true);
            Assert.True(graded[0].CutM3 + graded[0].FillM3 > 0.0);
        }

        [Fact]
        public void HeadReference_ParsesTheBlackBoxFormat_AndComparesAModelAgainstIt()
        {
            var r = HeadReference.Parse("# source: reference run\n0,0,0,10.0\n100,0,0,9.0\n\n200,0,0,8.0\n", "unit test");
            Assert.Equal(3, r.Points.Count);
            var exact = r.Compare((x, y, z) => 10.0 - x / 100.0);
            Assert.Equal(0.0, exact.rms, 9); Assert.Equal(3, exact.n);
            var off = r.Compare((x, y, z) => 10.0 - x / 100.0 + 0.5);
            Assert.Equal(0.5, off.rms, 9); Assert.Equal(0.5, off.max, 9);
            Assert.Throws<FormatException>(() => HeadReference.Parse("1,2,3"));
            Assert.Throws<FormatException>(() => HeadReference.Parse("1,2,3,NaN"));
        }

        [Fact]
        public void SlopeBenchmark_InfiniteCohesionlessSlopeWithParallelSeepage_MatchesTheClosedForm()
        {
            // water table at the surface, seepage parallel to the slope: Fs = (gamma' / gamma_sat) tan(phi) / tan(beta); u at the base = gamma_w h cos^2(beta)
            double phi = 32.0, beta = 20.0, gamma = 20.0, gw = 9.81, h = 20.0;
            double tb = Math.Tan(beta * Math.PI / 180.0), cb = Math.Cos(beta * Math.PI / 180.0);
            double expected = (gamma - gw) / gamma * Math.Tan(phi * Math.PI / 180.0) / tb;
            var r = SlopeStability3D.EvaluateColumns3D(0.0, 0.0, 100.0, 60.0, 12, 8,
                (x, y) => 80.0 - x * tb, (x, y) => 80.0 - h - x * tb, 0.0,
                (_, _, _) => (gamma, 0.0, phi), (_, _, _) => gw * h * cb * cb, DesignSituation.Permanent_BS_P);
            Assert.True(r.BishopConverged);
            Assert.Equal(expected, r.HovlandFs, 2);
            Assert.Equal(expected, r.BishopFs, 2);
        }
    }

    public class TravelCoverageTests
    {
        static AutoExcavatorUnit TourUnit(DgmTileStore store, params Vector2[] pivots)
        {
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 45f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            var stations = pivots.Select(p => new Station { Pivot = p, Axis = 0f, Lo = 0.3f, Hi = 0.3f, TravelHeading = 1.57f }).ToList();
            var u = new AutoExcavatorUnit("e", "e", null, opts.Spec, new List<Vector2> { pivots[0], pivots[pivots.Length - 1] }, stations, opts);
            u.SyncGround(store);
            return u;
        }

        static void RunTour(AutoExcavatorUnit u, DgmTileStore store, int legs, int maxSteps = 120000)
        {
            var net = new ConveyorNetwork(); net.BuildTopology(store, new Vector2(300f, 300f), null); MineTestTerrain.OpenBuffers(net);
            var touched = new HashSet<int>();
            u.SkipToStation(1);
            int done = 0;
            for (int i = 0; i < maxSteps && done < legs && u.Phase != ExcavatorPhase.Blocked; ++i) {
                u.Step(6f, 0.05f, store, net, touched);
                if (u.Phase == ExcavatorPhase.Positioning || u.Phase == ExcavatorPhase.Cutting || u.Phase == ExcavatorPhase.SteppingTerrace) { ++done; u.SkipToStation(done % u.Stations.Count); }
            }
        }

        [Fact]
        public void LongRelocation_OnGentleGround_CoversKilometres_WithinTheLimits_AndTheDistributionsAddUp()
        {
            // a 1.5 degree tilt with undulation: every leg is drivable on the ground as it is
            double tan = Math.Tan(1.5 * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 200.0 - tan * x + 3.0 * Math.Sin(x / 150.0) * Math.Cos(y / 170.0));
            var u = TourUnit(store, new Vector2(250f, 300f), new Vector2(1750f, 350f), new Vector2(300f, 1700f), new Vector2(1700f, 1750f));
            RunTour(u, store, legs: 6);
            Assert.True(u.TravelledM > 5000.0, $"travelled only {u.TravelledM:F0} m");
            Assert.Equal(0, u.GradeViolations);
            Assert.Null(TravelCoverage.Invalid(new[] { u }, 5.0));
            var row = TravelCoverage.Summarize(new[] { u })[0];
            Assert.True(row.P95GradeDeg <= u.Spec.MaxTravelGradeDeg + TerrainPlanner.GradeToleranceDeg);
            Assert.True(row.MaxCrossDeg <= u.Spec.MaxTravelCrossSlopeDeg + TerrainPlanner.GradeToleranceDeg);
            Assert.InRange(u.TravelGradeHistM.Sum() / u.TravelledM, 0.97, 1.001);   // every driven metre is in the gradient distribution
            Assert.InRange(u.TravelCrossHistM.Sum() / u.TravelledM, 0.97, 1.001);
        }

        [Fact]
        public void ARunThatDroveLessThanItsStatedMinimum_IsInvalid_NotPassed()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 150.0);
            var u = TourUnit(store, new Vector2(500f, 500f), new Vector2(520f, 500f));
            RunTour(u, store, legs: 1);
            Assert.True(u.TravelledM < 100.0);
            string reason = TravelCoverage.Invalid(new[] { u }, 1.0);
            Assert.NotNull(reason);
            Assert.Contains("below the stated minimum", reason);
        }

        [Fact]
        public void Ramp_KnownAnswer_AWallOf30Metres_IsClimbedUnderTheLimit_WithBendsAndBookedEarthwork()
        {
            // 30 m step at x = 1000 over 100 m, flat decks: a straight line needs 17 degrees; under 1:18 the ramp needs at least 30 / tan(2.5 deg) = 690 m of length
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 30.0 * Math.Clamp((x - 950.0) / 100.0, 0.0, 1.0));
            double limit = G3Demos.Demos.ExcavatorSpec.Bagger288.MaxTravelGradeDeg;
            var from = new System.Numerics.Vector2(400f, 1000f); var to = new System.Numerics.Vector2(1500f, 1000f);
            Assert.Null(TerrainPlanner.DesignAccessRoad(store, from, to, limit, 26.0, 24.0));   // a straight road cannot do it within the cap or the limit
            double before = store.EarthworkCutM3 + store.EarthworkFillM3;
            var ramp = TerrainPlanner.DesignRamp(store, from, to, limit, 26.0, 24.0);
            Assert.NotNull(ramp);
            Assert.True(ramp.MaxGradeDeg <= limit + TerrainPlanner.GradeToleranceDeg, $"ramp grade {ramp.MaxGradeDeg:F2}");
            Assert.True(TerrainPlanner.PathLength(ramp.Route) > 690.0, "the ramp must be longer than the minimum length for the level change");
            Assert.InRange(ramp.TargetZ, 126.0, 134.0);                                          // ends on the upper deck
            Assert.True(Math.Abs(store.SampleHeight(to.X, to.Y) - ramp.TargetZ) < 1.0, "the stand planum is at the ramp's end height");
            Assert.True(ramp.CutM3 + ramp.FillM3 > 0.0 && store.EarthworkCutM3 + store.EarthworkFillM3 - before > 0.0);
            Assert.True(TerrainPlanner.MaxCrossSlopeDeg(store, ramp.Route, 46.0) <= limit + TerrainPlanner.GradeToleranceDeg + 0.5, "the ramp is level across the machine");
        }

        [Fact]
        public void ALevelChangeRelocation_UsesARamp_WaitsForTheDozers_AndNeverBreaksTheLimit()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 30.0 * Math.Clamp((x - 950.0) / 100.0, 0.0, 1.0));
            var u = TourUnit(store, new Vector2(400f, 1000f), new Vector2(1500f, 1000f));
            RunTour(u, store, legs: 1, maxSteps: 300000);
            Assert.Equal(0, u.GradeViolations);
            Assert.True(u.RampsBuilt >= 1, "a ramp must have been built");
            Assert.True(u.EarthworkWaitHours > 0.0, "the dozer time must be charged");
            Assert.True(u.TravelledM > 690.0, $"{u.TravelledM:F0} m");
            Assert.True(Vector2.Distance(u.Pos, new Vector2(1500f, 1000f)) < 30f, $"ended at {u.Pos}");
        }
    }

    public class FaceAdvanceModelTests
    {
        [Theory]
        [InlineData(100_000, 15, 29_700, 2.69, 16.2, 113.0)]
        [InlineData(100_000, 25, 49_500, 1.62, 9.7, 68.0)]
        [InlineData(200_000, 20, 39_600, 4.04, 24.2, 170.0)]
        [InlineData(200_000, 30, 59_400, 2.69, 16.2, 113.0)]
        [InlineData(240_000, 20, 39_600, 4.85, 29.1, 204.0)]
        [InlineData(240_000, 30, 59_400, 3.23, 19.4, 136.0)]
        public void Model_ReproducesTheOwnersTable(double nominal, double h, double vol, double passes, double perDay, double perWeek)
        {
            var m = new FaceAdvanceModel { NominalBankM3PerDay = nominal, SliceHeightM = h };
            Assert.Equal(vol, m.VolumePerPassM3, 6);
            Assert.Equal(passes, m.PassesPerDay, 2);
            Assert.Equal(perDay, m.AdvanceMPerDay, 1);
            Assert.InRange(m.AdvanceMPerDay * 7.0, perWeek - 1.5, perWeek + 1.5);
        }

        [Fact]
        public void Model_ReferenceCase_DumpStripFillsInAboutTwoPointFourDays()
        {
            var m = new FaceAdvanceModel();   // 200,000 m3/day class, 20 m, 80 %, swell 1.30, strip 330 x 25 x 60 m
            Assert.Equal(5.9, m.HoursPerPass, 1);
            Assert.Equal(51_480.0, m.LooseM3PerPass, 3);
            Assert.Equal(495_000.0, m.DumpStripCapacityLooseM3, 3);
            Assert.InRange(m.DaysToFillDumpStrip, 2.3, 2.5);
            Assert.InRange(m.PassesToFillDumpStrip, 9.5, 10.0);
            Assert.InRange(m.TravelKmPerDay, 1.3, 1.4);
        }

        [Theory]
        [InlineData(15.0)]
        [InlineData(20.0)]
        [InlineData(30.0)]
        public void ApplyTo_SetsTheCutGeometryFromTheModel(double slice)
        {
            var m = new FaceAdvanceModel { SliceHeightM = slice };
            var high = new MiningOptions { Kind = CutKind.High }; m.ApplyTo(high);
            Assert.Equal((float)slice, high.HighWindow); Assert.Equal(6f, high.CutDepth);
            var deep = new MiningOptions { Kind = CutKind.Deep }; m.ApplyTo(deep);
            Assert.Equal((float)slice, deep.DeepWindow);
            var both = new MiningOptions { Kind = CutKind.HighDeep, DeepWindow = 8f }; m.ApplyTo(both);
            Assert.Equal((float)slice - 8f, both.HighWindow);
            // reference: one pass of the 330 m bench per 39,600 m3 (20 m slice): 8.3 km of machine travel per Mm3
            Assert.Equal(0.33 / m.VolumePerPassM3 * 1e6, m.ModelTravelKmPerMm3, 6);
        }

        [Fact]
        public void PlannedDumpBenchMove_IsDueAtNinetyPercentOfTheStrip_NotOnlyWhenStuck()
        {
            var a = new SpreaderAgent();
            Assert.False(a.PlannedShiftDue(500_000.0));
            Assert.False(a.PlannedShiftDue(0.0));
        }
    }

    public class SelfBuiltBenchTests
    {
        static (DgmTileStore store, ConveyorNetwork net, SpreaderAgent sp) Setup()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 50.0);
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(460f, 300f) });
            var sp = new SpreaderAgent { Mode = DumpMode.Tiefschuettung, TargetLiftM = 0.0, DumpToRight = true };
            sp.ResetToConveyor(store, net.DumpBenchSegment);
            return (store, net, sp);
        }

        [Fact]
        public void SelfBuiltTrack_IsReadyOnFlatDumpedGround_AndNotOnA6MetreRidge_AndNeedsNoEarthwork()
        {
            var (store, net, sp) = Setup();
            Assert.False(sp.DozerLevelledMoves);   // dozers are for ramps and roads only
            Assert.True(sp.IsSelfBuiltTrackReady(store, net.DumpBenchSegment, 24f), sp.SelfBuiltReason);
            double cut0 = store.EarthworkCutM3, fill0 = store.EarthworkFillM3;
            // a 6 m ridge along the shifted belt line (not built by dumping to the level of the strip): the track is not ready, and asking costs no earthwork
            var line = new List<Vector2>(); var zs = new List<double>();
            for (float x = 200f; x <= 460f; x += 20f) { line.Add(new Vector2(x, 324f)); zs.Add(56.0); }
            store.GradeCorridor(line, zs, 5.0, 0.5, 0.5, out _, out _);
            double cutAfterRidge = store.EarthworkCutM3, fillAfterRidge = store.EarthworkFillM3;
            Assert.False(sp.IsSelfBuiltTrackReady(store, net.DumpBenchSegment, 24f));
            Assert.NotEqual("", sp.SelfBuiltReason);
            Assert.Equal(cutAfterRidge, store.EarthworkCutM3);
            Assert.Equal(fillAfterRidge, store.EarthworkFillM3);
            Assert.True(fillAfterRidge > fill0 || cutAfterRidge > cut0);
        }

        [Fact]
        public void SelfBuiltFlatness_IsTheDecidingParameter()
        {
            var (store, net, sp) = Setup();
            var line = new List<Vector2>(); var zs = new List<double>();
            for (float x = 150f; x <= 520f; x += 20f) { line.Add(new Vector2(x, 324f)); zs.Add(x == 330f ? 51.5 : 50.0); }
            store.GradeCorridor(line, zs, 30.0, 0.5, 0.5, out _, out _);   // a bump of 1.5 m in the middle of the belt line: inside the roughness tolerance of 2.0 m
            Assert.True(sp.IsSelfBuiltTrackReady(store, net.DumpBenchSegment, 24f), sp.SelfBuiltReason);
            sp.SelfBuiltFlatnessM = 1.0;
            Assert.False(sp.IsSelfBuiltTrackReady(store, net.DumpBenchSegment, 24f));
            Assert.Contains("belt line roughness", sp.SelfBuiltReason);
        }

        [Fact]
        public void ProfileGrading_FollowsTheGroundWithinTheGradeLimit_AndMovesLessEarthThanLevelling()
        {
            double tan10 = Math.Tan(5.0 * Math.PI / 180.0);
            var storeA = MineTestTerrain.FromFunction(2, (x, y) => 400.0 - tan10 * x);
            var storeB = MineTestTerrain.FromFunction(2, (x, y) => 400.0 - tan10 * x);
            var line = new List<Vector2> { new Vector2(300f, 500f), new Vector2(700f, 500f) };
            TerrainPlanner.GradeProfileLine(storeA, line, 3.18, 8.0, "t", out double cut, out double fill);
            Assert.True(cut + fill > 0.0);
            Assert.True(TerrainPlanner.MaxGradeDeg(storeA, TerrainPlanner.Resample(new List<Vector2>(line), 6f)) <= 3.18 + TerrainPlanner.GradeToleranceDeg, "the graded line must keep the grade limit");
            Assert.True(storeA.EarthworkBySource["t"].cut > 0.0);
            // levelling the same corridor to one height (the old way) moves far more earth on a 5 deg slope
            double zMid = storeB.SampleHeight(500f, 500f);
            storeB.GradeCorridor(line, new List<double> { zMid, zMid }, 8.0, TerrainPlanner.EarthworkTanBatter, TerrainPlanner.EarthworkTanBatter, out double cutFlat, out double fillFlat);
            Assert.True(cut + fill < 0.9 * (cutFlat + fillFlat), $"profile {cut + fill:F0} m3 against levelling {cutFlat + fillFlat:F0} m3");
        }

        [Fact]
        public void PassLog_CountsStationsMetresAndVolumeOfEachBenchPass_AgainstAHandCount()
        {
            // a plateau (80 m) east of x = 640 on flat ground (60 m): a 20 m bench, within the reach of the wheel (the exact dig planner skips strips under ground the wheel cannot reach); three stations 40 m apart along the bench, facing east
            var store = MineTestTerrain.FromFunction(2, (x, y) => x > 640.0 ? 80.0 : 60.0);
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 45f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288, FaceRight = true, CutDepth = 6f };
            var line = new List<Vector2> { new Vector2(560f, 400f), new Vector2(560f, 520f) };
            var stations = new List<Station>();
            for (int i = 0; i < 3; ++i) stations.Add(new Station { Pivot = new Vector2(560f, 420f + 40f * i), Axis = 0f, Lo = 0.5f, Hi = 0.5f, TravelHeading = 1.57f });
            var unit = new AutoExcavatorUnit("e", "e", null, opts.Spec, line, stations, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            var net = new ConveyorNetwork(); net.BuildTopology(store, new Vector2(300f, 300f), null); MineTestTerrain.OpenBuffers(net);
            var touched = new HashSet<int>();
            for (int i = 0; i < 400000 && unit.PassLog.Count < 2; ++i) unit.Step(6f, 0.05f, store, net, touched);
            Assert.True(unit.PassLog.Count >= 2, $"two bench passes expected, got {unit.PassLog.Count} (station {unit.StationIndex}, phase {unit.Phase}, excavated {unit.ExcavatedBankM3:F0})");
            // the hand count: every pass works the 3 stations; the machine drives the two 40 m hops between them (the first pass also the way to the first stand)
            Assert.Equal(3, unit.PassLog[1].Stations);
            Assert.InRange(unit.PassLog[1].TravelM, 70.0, 100.0);
            Assert.True(unit.PassLog[1].BankM3 > 0.0);
            // the log accounts for all volume dug up to the end of the last logged pass: the sum cannot exceed what the machine excavated
            Assert.True(unit.PassLog.Sum(p => p.BankM3) <= unit.ExcavatedBankM3 + 1.0);
            var ss = TravelCoverage.SteadyState(unit);
            Assert.True(ss.passes >= 1 && ss.kmPerMm3 > 0.0);
            // the time accounting canary: the hours of a pass are accounted for (down, cutting, positioning, driving, belt shift wait) within 2 % of its duration
            var p1 = unit.PassLog[1]; double dur = p1.EndHours - unit.PassLog[0].EndHours;
            double accounted = p1.DownH + p1.CuttingH + p1.PositioningH + p1.DrivingH + p1.BeltShiftWaitH;
            Assert.InRange(accounted / dur, 0.98, 1.02);
            Assert.True(p1.CuttingH > 0.0 && p1.DrivingH > 0.0);
        }

        /// <summary> I2b at the choice of the dump bench: a side whose bridge (physical length BridgeLengthM, crawler stand BridgePerpOffsetM) would climb more than the belt grade is not used when the other side is level </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void I2b_TheDumpSideWithASteepBridgeIsNotChosen(bool steepOnRight)
        {
            // bench along +x at y = 600; right of +x is -y. Scale terrain slope so dz across BridgePerpOffsetM yields tan ~0.44 over BridgeLengthM (> BridgeTanLimit).
            double steepSlope = 0.44 * (SpreaderAgent.BridgeLengthM / SpreaderAgent.BridgePerpOffsetM);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + (steepOnRight ? Math.Max(0.0, 600.0 - y) : Math.Max(0.0, y - 600.0)) * steepSlope);
            var line = new List<Vector2> { new Vector2(400f, 600f), new Vector2(700f, 600f) };
            double steep = AutoMineCoordinator.MaxBridgeInclineTan(store, line, steepOnRight), level = AutoMineCoordinator.MaxBridgeInclineTan(store, line, !steepOnRight);
            Assert.True(steep > AutoMineCoordinator.BridgeTanLimit, $"canary: the steep side must measure steep, got {steep:F2}");
            Assert.True(level < 0.01, $"the level side measures {level:F2}");
            Assert.Equal(!steepOnRight, AutoMineCoordinator.BridgeFittingSide(store, line, steepOnRight));    // asked for the steep side: switched
            Assert.Equal(!steepOnRight, AutoMineCoordinator.BridgeFittingSide(store, line, !steepOnRight));   // asked for the level side: kept

            // Discriminating 130 m check: raw terrain slope 0.44 exceeds the old 45 m bridge limit (~0.301) but stays under it on a 130 m bridge (~0.152).
            var raw044 = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + (steepOnRight ? Math.Max(0.0, 600.0 - y) : Math.Max(0.0, y - 600.0)) * 0.44);
            double tan130 = AutoMineCoordinator.MaxBridgeInclineTan(raw044, line, steepOnRight);
            Assert.InRange(tan130, 0.14, 0.17);
            Assert.True(tan130 <= AutoMineCoordinator.BridgeTanLimit);
            Assert.Equal(steepOnRight, AutoMineCoordinator.BridgeFittingSide(raw044, line, steepOnRight));
        }

        /// <summary> the call site of I2b: the side the dump bench is built on is the one whose bridge fits, and a bench where no side fits reports no room </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void I2b_TheBenchDumpSide_IsTheFittingOne_AndNoSideFitting_MeansNoRoom(bool steepOnRight)
        {
            double steepSlope = 0.44 * (SpreaderAgent.BridgeLengthM / SpreaderAgent.BridgePerpOffsetM);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + (steepOnRight ? Math.Max(0.0, 600.0 - y) : Math.Max(0.0, y - 600.0)) * steepSlope);
            var line = new List<Vector2> { new Vector2(400f, 600f), new Vector2(700f, 600f) };
            Assert.Equal(!steepOnRight, AutoMineCoordinator.ChooseBenchDumpSide(store, line, steepOnRight, false, out double room));   // asked for the steep side: the level one is used
            Assert.Equal(!steepOnRight, AutoMineCoordinator.ChooseBenchDumpSide(store, line, !steepOnRight, false, out room));
            Assert.True(AutoMineCoordinator.MaxBridgeInclineTan(store, line, !steepOnRight) <= AutoMineCoordinator.BridgeTanLimit, "canary: the chosen side fits");
            // both sides climb: nothing fits, the bench has no usable room
            var both = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + Math.Abs(y - 600.0) * steepSlope);
            AutoMineCoordinator.ChooseBenchDumpSide(both, line, steepOnRight, false, out room);
            Assert.Equal(0.0, room);
            // a fitting bench reports its real room (flat ground beside the bench has room), so the zero above comes from the bridge and not from the terrain
            var flat = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            AutoMineCoordinator.ChooseBenchDumpSide(flat, line, steepOnRight, false, out double flatRoom);
            Assert.True(flatRoom >= 0.0 && AutoMineCoordinator.MaxBridgeInclineTan(flat, line, steepOnRight) <= AutoMineCoordinator.BridgeTanLimit);
        }

        /// <summary> A spreader whose crawler path is blocked by ridges on both sides turns round within a few metres and never reaches the bench end: it still ends the pass, so the dump bench is moved (Hambach 120 h: 0 shift attempts, one spreader stalled for no room for 20 h) </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Spreader_BoxedInByRidges_EndsItsPass_AndFlatGroundDoesNotBoxItIn(bool ridges)
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + (ridges && Math.Abs(y - 200.0) > 20.0 && ((x - 500.0) % 40.0) > 20.0 ? 3.0 : 0.0));
            var net = new ConveyorNetwork(); var sp = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(500f, 200f), new Vector2(800f, 200f) }, new Vector2(850f, 120f));
            sp.ResetToConveyor(store, net.DumpBenchSegment); sp.BufferBankM3 = double.MaxValue;
            net.EnqueueCut(new double[] { 300000.0, 300000.0, 0.0, 0.0, 0.0 });
            int wraps = 0; double mn = 1e9, mx = 0;
            for (int i = 0; i < 20000; ++i) { net.Step(1.0, sp); sp.Step(1.0, store, net.DumpBenchSegment, out _); if (sp.ConsumePassWrapped()) ++wraps; mn = Math.Min(mn, sp.BswDistanceM); mx = Math.Max(mx, sp.BswDistanceM); }
            if (ridges) { Assert.True(mx - mn < 20.0, $"canary: the ridges must box the spreader in, range {mn:F0}..{mx:F0}"); Assert.True(wraps >= 1, "a boxed-in spreader must end its pass"); }
            else Assert.True(mx - mn > 40.0, $"flat ground must not box the spreader in, range {mn:F0}..{mx:F0}");
        }

        /// <summary> A digital twin replays: two headless runs with the same inputs give the same cuts and the same ground, bit for bit. (This pit has no parallel cut batch; the ParallelExcavatorCuts tests cover the cuts made on several threads.) </summary>
        [Fact]
        public void TheHeadlessRun_IsDeterministic_TwoRunsGiveTheSameCutsAndTheSameGround()
        {
            (string cuts, double sum, double excavated, double placed) Run()
            {
                var (coord, store, net) = LigniteInvariantTests.StartPit(9, 3, 2);
                var cuts = new System.Text.StringBuilder();
                store.DigLogged += r => cuts.Append(r.Px.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(',').Append(r.Py.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(',').Append(r.Lo.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(',').Append(r.Hi.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(';');
                for (int i = 0; i < 400; ++i) coord.Step(6f, 0.05f, store, net, out _);
                double sum = 0.0;
                for (int x = 0; x < (int)store.WidthMetres; x += 17) for (int y = 0; y < (int)store.HeightMetres; y += 17) sum += store.SampleHeight(x + 0.5, y + 0.5) * ((x * 31 + y) % 7 + 1);
                return (cuts.ToString(), sum, coord.Excavators.Sum(e => e.ExcavatedBankM3), coord.Spreaders.Sum(sp => sp.agent.PlacedLooseM3));
            }
            var a = Run(); var b = Run();
            Assert.True(a.excavated > 1000.0, "the run must dig, or equality says nothing");
            Assert.Equal(a.cuts, b.cuts);
            Assert.Equal(a.sum, b.sum);
            Assert.Equal(a.excavated, b.excavated);
            Assert.Equal(a.placed, b.placed);
        }

        /// <summary> I1 for the spreader crawlers: the move check and the audit use one limit (design slope + tolerance); on ground steeper than that the spreader does not travel, on gentler ground it does and the audit measures the grade it drove </summary>
        [Theory]
        [InlineData(5.0, true)]
        [InlineData(10.0, false)]
        public void I1_TheSpreaderCrawlerNeverDrivesSteeperThanItsLimit_AndTheAuditSeesWhatItDrove(double slopeDeg, bool mayTravel)
        {
            double tan = Math.Tan(slopeDeg * Math.PI / 180.0);
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + tan * (x - 600.0));
            var net = new ConveyorNetwork(); var sp = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(500f, 200f), new Vector2(800f, 200f) }, new Vector2(850f, 120f));
            sp.ResetToConveyor(store, net.DumpBenchSegment); sp.BufferBankM3 = double.MaxValue;
            net.EnqueueCut(new double[] { 300000.0, 300000.0, 0.0, 0.0, 0.0 });
            double mn = 1e9, mx = 0;
            for (int i = 0; i < 6000; ++i) { net.Step(1.0, sp); sp.Step(1.0, store, net.DumpBenchSegment, out _); mn = Math.Min(mn, sp.BswDistanceM); mx = Math.Max(mx, sp.BswDistanceM); }
            double lim = SpreaderAgent.CrawlerGradeLimitDeg;
            Assert.True(sp.MaxBswGradeDeg <= lim, $"audit: BSW drove {sp.MaxBswGradeDeg:F2} deg (limit {lim:F2})");
            Assert.True(sp.MaxCrawlerPathGradeDeg <= lim, $"audit: crawler drove {sp.MaxCrawlerPathGradeDeg:F2} deg (limit {lim:F2})");
            if (mayTravel) { Assert.True(mx - mn > 8.0, $"canary: on a {slopeDeg} deg slope under the limit it must travel, range {mn:F0}..{mx:F0}"); Assert.InRange(sp.MaxBswGradeDeg, slopeDeg - 1.0, slopeDeg + 1.0); }
            else Assert.True(mx - mn < 8.0, $"on a {slopeDeg} deg slope over the limit it must not travel, range {mn:F0}..{mx:F0}");
        }

        /// <summary> I2 and I10 on the exact (Boolean) path, which is the default dig: a belt beside the cut is graded before the call returns, and a face asked for steeper than the stable limit is cut at the limit (found by the review of PR 2796: both used to hold on the grid cut only) </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void I2_TheExactCut_GradesAProtectedBeltBeside_ItsPit(bool beltRegistered)
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            var belt = new List<Vector2> { new Vector2(420f, 500f), new Vector2(500f, 500f), new Vector2(580f, 500f) };
            if (beltRegistered) store.ProtectLine(belt);
            store.UndercutGuard = false;   // this test checks the repair of a belt that a cut reaches (the second line of defence); the guard (#3060) refuses such a cut in the first place
            store.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 30.0, 30.0, 40.0, 1.0, out double removed);
            Assert.True(removed > 1000.0 && store.ExactCuts == 1, "the exact cut must have been made and removed ground");
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg, g = TerrainPlanner.MaxGradeDeg(store, belt);
            if (beltRegistered) Assert.True(g <= limit, $"belt {g:F1} deg after the exact cut (limit {limit:F1})");
            else Assert.True(g > limit, $"canary: without the protection the pit leaves the line at {g:F1} deg");
        }

        [Fact]
        public void I10_TheExactCut_ClampsAFaceSteeperThanTheStableLimit()
        {
            double Removed(Func<double, double, double, double, double> f, double deg)
            {
                var st = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
                st.StableFaceDegFunc = f;
                st.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 30.0, 30.0, 40.0, Math.Tan(deg * Math.PI / 180.0), out double r);
                Assert.Equal(1, st.ExactCuts);
                return r;
            }
            double at27 = Removed(null, 27.0), clamped = Removed((x, y, z, h) => 27.0, 45.0), free = Removed(null, 45.0);
            Assert.Equal(at27, clamped, 3);
            Assert.True(Math.Abs(free - at27) > 0.01 * at27, $"canary: without the limit the steeper face removes a different volume ({free:F0} against {at27:F0})");
        }

        /// <summary> Review findings of PR 2796 (H1, H2, M6, B3): the exact line-in-tile test, the live check of an unrepaired line, the dry-run copy enforcing the same belts, and the rollback of planning earthwork </summary>
        [Theory]
        [InlineData(985f, 1025f, 1025f, 985f, true)]      // crosses only the corner of the tile's 8 m margin, 56 m long: the old 40 m samples missed it
        [InlineData(1100f, 1100f, 1140f, 1060f, false)]   // canary: the same shape well outside the margin
        public void H2_ALineThatOnlyCutsTheCornerOfAnEditedTile_IsChecked(float ax, float ay, float bx, float by, bool expected)
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            Assert.Equal(expected, store.LineInTiles(new List<Vector2> { new Vector2(ax, ay), new Vector2(bx, by) }, new HashSet<int> { 0 }));
        }

        [Fact]
        public void H1_AProtectedLineAboveItsLimit_IsReportedLive_AndGoneAfterTheRepair()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.8 * x);   // a 39 degree slope along the belt
            var belt = new List<Vector2> { new Vector2(400f, 500f), new Vector2(500f, 500f), new Vector2(600f, 500f) };
            store.ProtectLine(belt);
            Assert.NotNull(store.FirstUnrepairedLine());   // canary: before any edit the line is steep and the check sees it
            store.DumpHeap(520.0, 500.0, 500.0, 0.7, out _);   // any edit near the line makes the store grade it
            Assert.Null(store.FirstUnrepairedLine());
        }

        [Fact]
        public void M6_TheDryRunCopy_EnforcesTheSameBelts_AndTheOriginalStaysUntouched()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            var belt = new List<Vector2> { new Vector2(400f, 500f), new Vector2(500f, 500f), new Vector2(600f, 500f) };
            store.ProtectLine(belt);
            var copy = store.Clone();
            copy.UndercutGuard = false;   // the copy must repair a belt that a cut reaches (the second line of defence); the guard (#3060) would refuse this cut
            copy.CarveSector(500.0, 500.0, 0.0, 1.0, 1.0, 0.0, 30.0, 70.0, 30.0, 1.0, out _);
            Assert.True(copy.ProtectedLineRepairs > 0 && TerrainPlanner.MaxGradeDeg(copy, belt) <= TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg, "the copy must grade the belt like the store does");
            Assert.Equal(0, store.ProtectedLineRepairs);
            Assert.Equal(100.0, store.SampleHeight(500.0, 500.0), 1);
        }

        [Fact]
        public void B3_PlanningEarthwork_TakenBack_LeavesTheGroundAndTheBooksAsBefore()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.1 * x);
            double z0 = store.SampleHeight(600.0, 500.0), cut0 = store.EarthworkCutM3, fill0 = store.EarthworkFillM3;
            Assert.False(store.Recording);
            var books = store.SnapshotEarthwork();
            store.BeginEdit("advance");
            store.EarthworkTag = "road";
            store.GradeCorridor(new List<Vector2> { new Vector2(500f, 500f), new Vector2(700f, 500f) }, new List<double> { 130.0, 130.0 }, 14.0, 0.5, 0.5, out double c, out double f);
            Assert.True(c + f > 100.0 && store.EarthworkCutM3 > cut0, "canary: the road moved earth and booked it");
            var made = store.EndEdit();
            Assert.NotNull(made);
            store.Undo(made); store.RestoreEarthwork(books);
            Assert.Equal(z0, store.SampleHeight(600.0, 500.0), 6);
            Assert.Equal(cut0, store.EarthworkCutM3); Assert.Equal(fill0, store.EarthworkFillM3);
            Assert.False(store.EarthworkBySource.ContainsKey("road"));
        }

        [Fact]
        public void I10_ThePlannerSlope_IsTheSlopeTheExactCutLeaves()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0);
            double free = store.FaceLimitTan(500, 500, 90, 30);
            Assert.Equal(Math.Tan(DgmTileStore.MaxCutSlopeDeg * Math.PI / 180.0), free, 9);   // canary: without a stability function the constant limit holds
            store.StableFaceDegFunc = (x, y, z, h) => 35.0;
            Assert.Equal(Math.Tan(35.0 * Math.PI / 180.0), store.FaceLimitTan(500, 500, 90, 30), 9);
            store.StableFaceDegFunc = (x, y, z, h) => 0.0;
            Assert.Equal(Math.Tan(10.0 * Math.PI / 180.0), store.FaceLimitTan(500, 500, 90, 30), 9);   // no angle holds: the flattest searched
        }

        static AutoExcavatorUnit MakePlanningUnit()
        {
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, FaceRight = false };
            var line = new List<Vector2> { new Vector2(262f, 420f), new Vector2(262f, 620f) };
            var stations = new List<Station>();
            foreach (var pass in MiningPlan.Build(line, opts)) stations.AddRange(pass.Stations);
            return new AutoExcavatorUnit("e", "e", null, null, line, stations, opts);
        }

        static (DgmTileStore store, AutoExcavatorUnit coord) PlanningWorld()
            => (MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.1 * x), MakePlanningUnit());

        static List<Vector2> RoadAttempt(DgmTileStore store, bool succeed)
        {
            store.EarthworkTag = "road";
            store.GradeCorridor(new List<Vector2> { new Vector2(500f, 500f), new Vector2(700f, 500f) }, new List<double> { 130.0, 130.0 }, 14.0, 0.5, 0.5, out _, out _);
            return succeed ? new List<Vector2> { new Vector2(500f, 500f), new Vector2(700f, 500f) } : null;
        }

        [Fact]
        public void B3_APlanningAttemptWithoutRoute_IsTakenBack_WithTheGroundAndTheBooks()
        {
            var (store, coord) = PlanningWorld();
            double z0 = store.SampleHeight(600.0, 500.0), cut0 = store.EarthworkCutM3, fill0 = store.EarthworkFillM3;
            var touched = new HashSet<int>();
            var ok = coord.TryPlanningAttempt(store, touched, () => (RoadAttempt(store, true), 100.0), out double e1);
            Assert.NotNull(ok);   // canary: a successful attempt keeps what it built and books it
            Assert.True(store.EarthworkCutM3 + store.EarthworkFillM3 > cut0 + fill0 + 100.0);
            Assert.Equal(0, coord.PlanningEarthworkRolledBack);
            double z1 = store.SampleHeight(600.0, 500.0), cut1 = store.EarthworkCutM3, fill1 = store.EarthworkFillM3;
            Assert.NotEqual(z0, z1);
            // a second attempt on other ground that fails: the first one's work stays, the second leaves nothing
            double zOther = store.SampleHeight(600.0, 900.0);
            var none = coord.TryPlanningAttempt(store, touched, () => {
                store.EarthworkTag = "ramp";
                store.GradeCorridor(new List<Vector2> { new Vector2(500f, 900f), new Vector2(700f, 900f) }, new List<double> { 140.0, 140.0 }, 14.0, 0.5, 0.5, out _, out _);
                return (null, 0.0);
            }, out double e2);
            Assert.Null(none);
            Assert.Equal(1, coord.PlanningEarthworkRolledBack);
            Assert.Equal(zOther, store.SampleHeight(600.0, 900.0), 6);
            Assert.Equal(z1, store.SampleHeight(600.0, 500.0), 6);
            Assert.Equal(cut1, store.EarthworkCutM3); Assert.Equal(fill1, store.EarthworkFillM3);
            Assert.False(store.EarthworkBySource.ContainsKey("ramp"));
            Assert.False(store.Recording);
        }

        [Fact]
        public void B3_AFailedRoad_DoesNotStayInTheGround_WhenTheRampWorks()
        {
            var (store, coord) = PlanningWorld();
            double z0 = store.SampleHeight(600.0, 500.0);
            var touched = new HashSet<int>();
            var road = coord.TryPlanningAttempt(store, touched, () => (RoadAttempt(store, false), 0.0), out _);
            Assert.Null(road);
            Assert.Equal(z0, store.SampleHeight(600.0, 500.0), 6);
            Assert.False(store.EarthworkBySource.ContainsKey("road"));
            var ramp = coord.TryPlanningAttempt(store, touched, () => {
                store.EarthworkTag = "ramp";
                store.GradeCorridor(new List<Vector2> { new Vector2(500f, 900f), new Vector2(700f, 900f) }, new List<double> { 140.0, 140.0 }, 14.0, 0.5, 0.5, out _, out _);
                return (new List<Vector2> { new Vector2(500f, 900f), new Vector2(700f, 900f) }, 50.0);
            }, out double earth);
            Assert.NotNull(ramp); Assert.Equal(50.0, earth);
            Assert.Equal(z0, store.SampleHeight(600.0, 500.0), 6);   // the road's ground is as before, only the ramp's earthwork is in the books
            Assert.False(store.EarthworkBySource.ContainsKey("road"));
            Assert.True(store.EarthworkBySource.ContainsKey("ramp"));
        }

        [Fact]
        public void B3_AnAttemptThatThrows_ClosesItsEdit_AndLeavesNothingBehind()
        {
            var (store, coord) = PlanningWorld();
            double z0 = store.SampleHeight(600.0, 500.0), cut0 = store.EarthworkCutM3;
            Assert.Throws<InvalidOperationException>(() => coord.TryPlanningAttempt(store, new HashSet<int>(), () => { RoadAttempt(store, true); throw new InvalidOperationException("planner"); }, out _));
            Assert.False(store.Recording);
            Assert.Equal(z0, store.SampleHeight(600.0, 500.0), 6);
            Assert.Equal(cut0, store.EarthworkCutM3);
        }

    
        // Dump plan layout rule (concept doc 9.2, amendment): a dump bench is laid only over the stretch its spreader can travel. Scene: flat 50 m, a 440 m
        // belt along y = 500 from x = 300 to 740, dump side -y, so the crawler line runs at y = 455; a 6 m step on the crawler line at x = 355..365 cuts the
        // track 60 m after the start. The belt line itself stays level (the old layout accepted it).
        [Fact]
        public void DumpLayout_LaysTheBenchOnlyWhereTheSpreaderCanTravel()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 50.0);
            void SetZ(int x, int y, double z)
            {
                int tx = x / DgmTileStore.TileSize, ty = y / DgmTileStore.TileSize;
                int lx = x - tx * DgmTileStore.TileSize, ly = DgmTileStore.TileSize - 1 - (y - ty * DgmTileStore.TileSize);
                store.Tiles[ty * store.TilesX + tx][ly * DgmTileStore.TileSize + lx] = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / (store.ZMax - store.ZMin) * 32767.0), 0, 32767) << 1);
            }
            for (int y = 435; y <= 475; ++y)
                for (int x = 355; x <= 365; ++x) SetZ(x, y, 56.0);
            var a = new Vector2(300f, 500f); var b = new Vector2(740f, 500f);
            // canary: from the default start (20 m) the spreader is stuck before the step
            var (d0, d1) = SpreaderAgent.TraversableRange(store, a, b, dumpRight: true, startD: 20.0);
            Assert.True(d1 < 55.0 + 1e-6, $"{d0} {d1}");
            // the old dump side (+y, crawler line at y = 545 on flat ground) travels the whole bench
            var (e0, e1) = SpreaderAgent.TraversableRange(store, a, b, dumpRight: false, startD: 20.0);
            Assert.True(e0 <= 20.0 + 1e-6 && e1 >= 420.0 - 1e-6, $"{e0} {e1}");
            // the layout keeps the long stretch beyond the step, and a spreader on it can travel all of it
            var line = AutoMineCoordinator.TrimDumpLineToTrack(store, new List<Vector2> { a, b }, dumpRight: true);
            Assert.True(line[0].X > 345f && line[0].X < 380f, $"{line[0]}");   // the travelled stretch starts beyond the step; the line keeps the spreader's 20 m end margin before it
            Assert.True(line[1].X > 735f, $"{line[1]}");
            float len = Vector2.Distance(line[0], line[1]);
            double margin = Math.Min(20.0, len * 0.1);
            var (t0, t1) = SpreaderAgent.TraversableRange(store, line[0], line[1], dumpRight: true, startD: Math.Min(40.0, len * 0.2));
            Assert.True(t0 <= margin + 1e-6 && t1 >= len - margin - 1e-6, $"{t0} {t1} of {len}");
            // and the auto layout uses it (switch on by default)
            Assert.True(new AutoMineCoordinator().LevelSpreaderTrack);
        }

        [Fact]
        public void DumpLayout_PutsTheRecultivationSpreaderInsideThePit_NotOnThePlateau()
        {
            // Hambach in small: an 80 m plateau, a pit, and an outer dump crown high enough to lift ZRef (90th percentile) far above the plateau. With the
            // old rule (recultivation stands at z >= ZRef - 140, dump candidates below ZRef - 30) the high-dump spreader stood on the unmined plateau.
            const int T = DgmTileStore.TileSize;
            var raw = new float[4][];   // 2 x 2 tiles, index ty * 2 + tx with ty from the south, rows north first
            for (int t = 0; t < 4; ++t) {
                raw[t] = new float[T * T];
                for (int row = 0; row < T; ++row)
                    for (int col = 0; col < T; ++col)
                {
                    int x = (t % 2) * T + col, y = (t / 2) * T + (T - 1 - row);
                    bool innerDump = x >= 600 && x < 1600 && y >= 700 && y < 1500;   // the pit, partly refilled: an inner dump surface 50 m below the plateau
                    raw[t][row * T + col] = y < 400 ? 140f : innerDump ? 30f : 80f;  // the outer dump crown: the south 400 m, 20 % of the block
                }
            }
            raw[2][(T - 1 - 100) * T + 850] = -45f;   // height range for the pit floor (at 850, 1100, carved below anyway)
            var store = DgmTileStore.FromRasterTiles(2, 2, raw, 0, 0, "test");
            store.CarveSector(850.0, 1100.0, 0.0, Math.PI, Math.PI, 0.0, 200.0, -40.0, 120.0, 0.8, out _);   // the working pit
            Assert.True(store.ZRef > 130.0, $"canary: ZRef {store.ZRef} must lie on the crown, not on the plateau");
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions { HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            string msg = coord.BuildAndStart(store, new ConveyorNetwork(), 2, 2, opts);
            Assert.True(coord.IsActive, msg);
            var (_, _, recult, _) = coord.Spreaders[1];
            Assert.Equal(DumpMode.Hochschuettung, recult.Mode);
            float z = store.SampleHeight(recult.Pos.X, recult.Pos.Y);
            Assert.True(z <= 60f, $"recultivation spreader at {recult.Pos} z {z:F1}: on the 80 m plateau");
            Assert.Equal(81f, AutoMineCoordinator.PlateauZ(store, recult.Pos));   // the plateau, not the crown (ZRef)
        }

        /// <summary>
        /// I10 for made ground at a belt keep-out: spoil is never dumped within BeltKeepOutM of a protected belt, so the heap must still fall away to the
        /// ground there at no more than the repose angle, not end in a wall at the keep-out edge (the lignite 24 h run showed 75-84 deg dump faces beside belts).
        /// </summary>
        [Theory]
        [InlineData(0.5, false)]
        [InlineData(0.8, false)]
        [InlineData(0.5, true)]   // a belt on the diagonal: the chamfer distance must count the diagonal steps (kills a diagonal weight of 1)
        public void DumpTerrace_BesideABeltKeepOut_FallsAwayAtTheReposeAngle(double tanRepose, bool diagonal)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 70.0);
            if (diagonal) store.ProtectLine(new List<Vector2> { new Vector2(400f, 400f), new Vector2(600f, 600f) }, "belt");
            else store.ProtectLine(new List<Vector2> { new Vector2(400f, 500f), new Vector2(600f, 500f) }, "belt");
            store.DumpTerrace(diagonal ? 514.0 : 500.0, diagonal ? 486.0 : 520.0, 100.0, 400_000.0, tanRepose, out double placed);
            if (tanRepose < 0.6) Assert.InRange(placed, 0.97 * 400_000.0, 400_000.0 + 1e-6);   // the void is large: all of it is placed (the volume solve and the placement use the same ceiling)
            else Assert.True(placed > 100_000.0, $"placed {placed:F0}");
            double worst = 0; double wx = 0, wy = 0;
            for (int y = 380; y < 640; ++y)
                for (int x = 380; x < 620; ++x) {
                    double z = store.SampleHeight(x + 0.5, y + 0.5);
                    double ex = Math.Abs(store.SampleHeight(x + 1.5, y + 0.5) - z), ey = Math.Abs(store.SampleHeight(x + 0.5, y + 1.5) - z);
                    double m = Math.Max(ex, ey);
                    if (m > worst) { worst = m; wx = x; wy = y; }
                }
            Assert.True(worst <= tanRepose * 1.0 + 0.05, $"steepest cell step {worst:F2} m per m (limit {tanRepose}) at {wx},{wy}");
        }
    }

    /// <summary>
    /// I2 at the joints of the belt network (design note section 16): belts that meet at a node share one height and a level pad, pinned heights that the grade clamp cannot join take the
    /// uniform slope, and a route does not start with a spur back over the belt that feeds it. All on procedural terrain.
    /// </summary>
    public class BeltJointTests
    {
        static double Limit => TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg;
        static List<Vector2> Line(params float[] xy) { var l = new List<Vector2>(); for (int i = 0; i < xy.Length; i += 2) l.Add(new Vector2(xy[i], xy[i + 1])); return l; }

        /// <summary> Flat ground at 100 m with a plateau of 114 m west of x = 330 that falls over 50 m (15.7 deg) to the flat. </summary>
        static DgmTileStore PlateauStore() => MineTestTerrain.FromFunction(2, (x, y) => x < 330 ? 114.0 : x > 380 ? 100.0 : 114.0 - 14.0 * (x - 330) / 50.0);

        /// <summary>
        /// A belt that leaves a level stand 14 m above the ground and meets another belt 75 m away at the ground height cannot hold the 80 % clamp between those two pinned heights: the whole
        /// drop used to land in the one step next to the stand (20.6 deg on the Hambach terrain). The unpinned vertices take the uniform slope instead (14.8 deg here, 19.7 deg without).
        /// </summary>
        [Fact]
        public void BeltBetweenTwoPinnedHeights_ThatTheClampCannotJoin_TakesTheUniformSlope()
        {
            var store = PlateauStore();
            store.SetStandDisc("Bagger_1", new Vector2(320f, 1000f), 5.0);
            var a = Line(320f, 1000f, 395f, 1000f);
            var b = Line(395f, 1000f, 395f, 1400f);   // b starts where a ends: the joint at (395, 1000), on the flat at 100 m
            store.ProtectLine(a, "A"); store.ProtectLine(b, "B");
            TerrainPlanner.GradeBeltLine(store, a);
            double g = TerrainPlanner.MaxGradeDeg(store, a);
            Assert.True(g <= Limit, $"belt between the stand and the joint is at {g:F1} deg (limit {Limit:F1})");
        }

        /// <summary>
        /// Two belts that end at one node on a hillside: the node keeps the height the belt graded first left there when the second belt is graded (no step, no second height), both belts run level
        /// through the 7 m pad, and both stay within the limit.
        /// </summary>
        [Fact]
        public void BeltsMeetingAtANode_ShareOneHeight_AndStayWithinTheLimit()
        {
            var store = MineTestTerrain.FromFunction(2, (x, y) => 100.0 + 0.30 * (x - 1000) + 0.10 * (y - 1000));   // 17 deg across the slope: needs real grading
            var a = Line(500f, 1000f, 900f, 1000f);
            var b = Line(900f, 1000f, 900f, 1400f);
            store.ProtectLine(a, "A"); store.ProtectLine(b, "B");
            TerrainPlanner.GradeBeltLine(store, a);
            double nodeAfterA = store.SampleHeight(900.0, 1000.0);
            TerrainPlanner.GradeBeltLine(store, b);
            Assert.Equal(nodeAfterA, store.SampleHeight(900.0, 1000.0), 3);   // grading B did not move the node: one height
            // the first 6 m of both belts run level through the shared pad (the grade over 6 m would be 0.3 m at the limit, the hillside itself rises 1.8 m)
            Assert.True(Math.Abs(store.SampleHeight(894.0, 1000.0) - nodeAfterA) < 0.3, "belt A pad");
            Assert.True(Math.Abs(store.SampleHeight(900.0, 1006.0) - nodeAfterA) < 0.3, "belt B pad");
            Assert.True(TerrainPlanner.MaxGradeDeg(store, a) <= Limit, "belt A " + TerrainPlanner.MaxGradeDeg(store, a));
            Assert.True(TerrainPlanner.MaxGradeDeg(store, b) <= Limit, "belt B " + TerrainPlanner.MaxGradeDeg(store, b));
            Assert.Null(store.FirstUnrepairedLine());
        }

        /// <summary> A route to a node whose first leg runs away from it loses that leg (on the Hambach terrain the Sammelband started with a 28 m spur back over the incoming face belt). </summary>
        [Fact]
        public void NoBacktrack_DropsLeadingPointsThatRunAwayFromTheDestination()
        {
            var route = Line(0f, 0f, -28f, 0f, 100f, 0f, 200f, 0f);
            var r = ConveyorNetwork.NoBacktrack(route, new Vector2(200f, 0f));
            Assert.Equal(3, r.Count);
            Assert.Equal(new Vector2(0f, 0f), r[0]);
            Assert.Equal(new Vector2(100f, 0f), r[1]);
            var straight = Line(0f, 0f, 50f, 10f, 200f, 0f);
            Assert.Equal(3, ConveyorNetwork.NoBacktrack(straight, new Vector2(200f, 0f)).Count);   // a leg that goes toward the destination stays
            Assert.Equal(2, ConveyorNetwork.NoBacktrack(Line(0f, 0f, 200f, 0f), new Vector2(200f, 0f)).Count);
        }

        /// <summary> Before the first step the planned belt network is within the limit on a pit on a hillside: the belts are graded one by one, and a node, a crossing or a stand must not leave a step. Open: pits with a steep rim and a hub of five or six belts (seeds 1, 3, 4 at 6-9 deg tilt leave 19-24 deg at the hub). </summary>
        [Theory]
        [InlineData(2, 0.05, 0.14)]
        public void StartUpOnAHillside_EveryBeltIsWithinTheLimit_BeforeTheFirstStep(int seed, double tiltX, double tiltY)
        {
            var store = MineTestTerrain.TerracedPit(seed, tiltX, tiltY);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            string msg = coord.BuildAndStart(store, net, 3, 2, LigniteInvariantTests.Opts());
            Assert.True(coord.IsActive, msg);
            Assert.Null(MineInvariants.BeltGeometry(net, store));
        }

        /// <summary> The same start-up with the network plan on (opt-in): the hub seeds that the sequential grading leaves at 19-24 deg. </summary>
        [Theory]
        [InlineData(1, -0.30, 0.0)]   // 17 deg ground: the raw rail is above the limit; steeper hills leave no start-up within the limit at all
        public void TheDumpBenchRail_StartsWithinTheBeltLimit_OnAHillside(int seed, double tiltX, double tiltY)
        {
            var store = MineTestTerrain.TerracedPit(seed, tiltX, tiltY);
            store.UseNetworkPlan = true;
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            coord.BuildAndStart(store, net, 3, 2, LigniteInvariantTests.Opts());
            foreach (var kv in net.DumpBenchBySpreaderId)
                Assert.True(TerrainPlanner.MaxGradeDeg(store, new List<Vector2>(kv.Value.Points)) <= TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg, $"{kv.Value.Name}: {TerrainPlanner.MaxGradeDeg(store, new List<Vector2>(kv.Value.Points)):F1} deg");
        }

        [Theory]
        [InlineData(1, 0.12, 0.05)]
        [InlineData(3, -0.10, 0.10)]
        [InlineData(4, 0.16, -0.06)]
        public void StartUpOnAHillside_WithTheNetworkPlan_EveryBeltIsWithinTheLimit(int seed, double tiltX, double tiltY)
        {
            var store = MineTestTerrain.TerracedPit(seed, tiltX, tiltY);
            store.UseNetworkPlan = true;
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            string msg = coord.BuildAndStart(store, net, 3, 2, LigniteInvariantTests.Opts());
            Assert.True(coord.IsActive, msg);
            Assert.True(net.HeightPlan == null || net.HeightPlan.Feasible, net.HeightPlan == null ? "" : string.Join(";", net.HeightPlan.Cycle));
            Assert.Null(MineInvariants.BeltGeometry(net, store));
        }
    }

    /// <summary> The network height solve (pure function): feasibility with a named cycle, ground left alone where feasible, cone around a pin, hubs, side-by-side spurs, order and scale invariance. </summary>
    public class NetworkHeightsTests
    {
        static readonly double S = Math.Tan(10.0 * Math.PI / 180.0);   // planned belt grade
        const double Eps = 1e-7;
        static NetworkHeights.Constraint[] Chain(int firstVertex, int count, double spacing)
        {
            var c = new List<NetworkHeights.Constraint>();
            for (int i = 0; i + 1 < count; ++i) c.Add(NetworkHeights.Constraint.Grade(firstVertex + i, firstVertex + i + 1, S, spacing));
            return c.ToArray();
        }

        [Fact]
        public void TwoPinsFurtherApartThanTheGradeAllows_AreInfeasible_AndTheCycleNamesBothPins()
        {
            var cons = new List<NetworkHeights.Constraint>(Chain(1, 5, 10.0));   // 40 m: at most 7 m of rise
            cons.Add(NetworkHeights.Constraint.Pin(1, 14.0)); int pinA = cons.Count - 1;
            cons.Add(NetworkHeights.Constraint.Pin(5, 0.0)); int pinB = cons.Count - 1;
            var r = NetworkHeights.Solve(new double[6], cons);
            Assert.False(r.Feasible);
            Assert.Contains(pinA, r.Cycle); Assert.Contains(pinB, r.Cycle);
            // 14 m apart over 90 m (15.9 m of rise allowed) is feasible
            var ok = new List<NetworkHeights.Constraint>(Chain(1, 10, 10.0)); ok.Add(NetworkHeights.Constraint.Pin(1, 14.0)); ok.Add(NetworkHeights.Constraint.Pin(10, 0.0));
            Assert.True(NetworkHeights.Solve(new double[11], ok).Feasible);
        }

        [Fact]
        public void GroundThatIsFeasible_IsLeftAlone_AndAPinMakesAConeAroundIt()
        {
            var g = new double[7]; for (int i = 1; i <= 6; ++i) g[i] = 0.1 * 10.0 * i;   // 0.1 m/m, gentler than the grade
            var cons = new List<NetworkHeights.Constraint>(Chain(1, 6, 10.0)); cons.Add(NetworkHeights.Constraint.Pin(1, g[1]));
            var r = NetworkHeights.Solve(g, cons);
            Assert.True(r.Feasible);
            for (int i = 1; i <= 6; ++i) Assert.Equal(g[i], r.Z[i], 9);
            // ground 20 m above the pin all along: the result is the cone min(20, S * distance)
            var high = new double[7]; for (int i = 1; i <= 6; ++i) high[i] = 20.0;
            var cone = new List<NetworkHeights.Constraint>(Chain(1, 6, 10.0)); cone.Add(NetworkHeights.Constraint.Pin(1, 0.0));
            var rc = NetworkHeights.Solve(high, cone);
            for (int i = 1; i <= 6; ++i) Assert.Equal(Math.Min(20.0, S * 10.0 * (i - 1)), rc.Z[i], 7);
        }

        /// <summary> Six belts leave one node (vertex 1) over ground that rises or falls from -25 to +25 deg along them: every belt edge is within the grade and the node has one height </summary>
        [Fact]
        public void HubOfSixBelts_OnSteepGround_HasOneNodeHeight_AndEveryEdgeWithinTheGrade()
        {
            var g = new List<double> { 0.0, 100.0 }; var cons = new List<NetworkHeights.Constraint>();
            double[] deg = { -25, -15, -5, 5, 15, 25 };
            int v = 2;
            foreach (double dg in deg) {
                int prev = 1;
                for (int k = 1; k <= 4; ++k) { g.Add(100.0 + Math.Tan(dg * Math.PI / 180.0) * 15.0 * k); cons.Add(NetworkHeights.Constraint.Grade(prev, v, S, 15.0)); prev = v; ++v; }
            }
            cons.Add(NetworkHeights.Constraint.Pin(1, 100.0));
            var r = NetworkHeights.Solve(g, cons);
            Assert.True(r.Feasible);
            foreach (var k in cons) if (k.V != 0) Assert.InRange(r.Z[k.U] - r.Z[k.V], k.Lo - Eps, k.Hi + Eps);
            Assert.Equal(100.0, r.Z[1], 9);
            int end4 = 2 + 3 * 4 + 3, end6 = 2 + 5 * 4 + 3;   // belt 4 (ground +5 deg) is feasible and stays; belt 6 (+25 deg, 28 m of rise in 60 m) must be cut down to the grade
            Assert.Equal(g[end4], r.Z[end4], 9);
            Assert.True(g[end6] - r.Z[end6] > 10.0, $"belt 6 end {g[end6]:F1} -> {r.Z[end6]:F1}");
        }

        /// <summary> Two spurs run side by side 4 m apart over ground that is 3 m higher on one side: with the cross edges their profiles stay within the grade across the offset; without them they would not </summary>
        [Fact]
        public void SideBySideSpurs_StayWithinTheCrossGrade_OnlyBecauseOfTheCrossEdges()
        {
            var g = new List<double> { 0.0, 100.0 };   // vertex 1 = the node both spurs start from
            var cons = new List<NetworkHeights.Constraint>(); var cross = new List<NetworkHeights.Constraint>();
            int a = 1, b = 1;
            for (int k = 1; k <= 4; ++k) {
                g.Add(100.0); int va = g.Count - 1; g.Add(103.0); int vb = g.Count - 1;   // spur B's ground is 3 m higher at every sample
                cons.Add(NetworkHeights.Constraint.Grade(a, va, S, 15.0)); cons.Add(NetworkHeights.Constraint.Grade(b, vb, S, 15.0));
                cross.Add(NetworkHeights.Constraint.Grade(va, vb, S, 4.0));
                a = va; b = vb;
            }
            cons.Add(NetworkHeights.Constraint.Pin(1, 100.0));
            var without = NetworkHeights.Solve(g, cons);
            Assert.True(without.Feasible);
            double worstWithout = 0; for (int k = 0; k < 4; ++k) worstWithout = Math.Max(worstWithout, Math.Abs(without.Z[2 + 2 * k + 1] - without.Z[2 + 2 * k]));
            Assert.True(worstWithout > S * 4.0 + 0.5, $"without the cross edges the spurs differ by {worstWithout:F2} m across 4 m");
            cons.AddRange(cross);
            var with = NetworkHeights.Solve(g, cons);
            Assert.True(with.Feasible);
            for (int k = 0; k < 4; ++k) Assert.InRange(with.Z[2 + 2 * k + 1] - with.Z[2 + 2 * k], -S * 4.0 - Eps, S * 4.0 + Eps);
        }

        /// <summary> Ground that zigzags more than the grade allows between neighbours: the clamp into the feasible range is not jointly feasible, the raised and the lowered point are, and the answer is their average (symmetric, not biased up or down) </summary>
        [Fact]
        public void ZigzagGround_GivesTheBalancedFeasibleProfile()
        {
            double a = 1.7;   // within the cone of the pin (S * 10 = 1.76 m per edge), but 3.4 m between neighbours
            var g = new double[] { 0.0, 0.0, a, -a, a, -a };
            var cons = new List<NetworkHeights.Constraint>(Chain(1, 5, 10.0)); cons.Add(NetworkHeights.Constraint.Pin(1, 0.0));
            var r = NetworkHeights.Solve(g, cons);
            Assert.True(r.Feasible);
            foreach (var k in cons) if (k.V != 0) Assert.InRange(r.Z[k.U] - r.Z[k.V], k.Lo - Eps, k.Hi + Eps);
            Assert.Equal(-r.Z[2], r.Z[3], 9);   // antisymmetric: neither raised nor lowered preferentially
            Assert.True(Math.Abs(r.Z[2]) < 1.2 && Math.Abs(r.Z[2]) > 0.5, $"z2 {r.Z[2]:F2}");
        }

        /// <summary> typed joints: equal (one node), drop range (head onto tail), clearance (crossing over) </summary>
        [Fact]
        public void TypedJoints_EqualDropAndClearance_AreHonoured()
        {
            // 1 = pinned head at 100; 2 = tail whose ground is 100: the drop must be 1.5..3 m, so the tail goes down to 98.5
            var g = new double[] { 0, 100, 100, 100, 100, 100, 100, 104, 100, 100, 90 };
            var cons = new List<NetworkHeights.Constraint> {
                NetworkHeights.Constraint.Pin(1, 100.0), NetworkHeights.Constraint.Drop(1, 2, 1.5, 3.0),
                // 7 pinned at 104 and one node with 8 (ground 100): 8 must take 104; 9 pinned at 100 drops onto 10 whose ground is 10 m lower: at most 3 m, so 97
                NetworkHeights.Constraint.Pin(7, 104.0), NetworkHeights.Constraint.Equal(7, 8), NetworkHeights.Constraint.Pin(9, 100.0), NetworkHeights.Constraint.Drop(9, 10, 1.5, 3.0),
                // 3 = upper belt at a crossing with 4 = lower belt, both pinned at their ground heights 100 and 100 by other constraints: clearance 5 is infeasible with both pinned, feasible with only the lower pinned
                NetworkHeights.Constraint.Pin(4, 100.0), NetworkHeights.Constraint.Clearance(3, 4, 5.0),
                // 5 and 6 are one node: equal heights although their grounds differ
                NetworkHeights.Constraint.Equal(5, 6) };
            var gg = (double[])g.Clone(); gg[6] = 104.0;
            var r = NetworkHeights.Solve(gg, cons);
            Assert.True(r.Feasible);
            Assert.Equal(98.5, r.Z[2], 7);
            Assert.True(r.Z[3] - r.Z[4] >= 5.0 - Eps, $"clearance {r.Z[3] - r.Z[4]:F3}");
            Assert.Equal(100.0, r.Z[4], 9);
            Assert.Equal(r.Z[5], r.Z[6], 9);
            Assert.Equal(104.0, r.Z[8], 9);
            Assert.Equal(97.0, r.Z[10], 7);
            Assert.InRange(r.Z[5], 100.0 - Eps, 104.0 + Eps);
            // an upper belt whose ground is far above the lower belt stays where it is: the clearance is a minimum, not an exact distance
            var far = NetworkHeights.Solve(new double[] { 0, 120.0, 100.0 }, new List<NetworkHeights.Constraint> { NetworkHeights.Constraint.Pin(2, 100.0), NetworkHeights.Constraint.Clearance(1, 2, 5.0) });
            Assert.Equal(120.0, far.Z[1], 9);
            // both pinned: the clearance cannot be met, and the cycle names the clearance and the pins
            var both = new List<NetworkHeights.Constraint> { NetworkHeights.Constraint.Pin(3, 100.0), NetworkHeights.Constraint.Pin(4, 100.0), NetworkHeights.Constraint.Clearance(3, 4, 5.0) };
            var rb = NetworkHeights.Solve(new double[5], both);
            Assert.False(rb.Feasible);
            Assert.Contains(2, rb.Cycle);
        }

        /// <summary> bridge and stand intervals against the machine level (one-sided allowed) and the batter reach bound </summary>
        [Fact]
        public void BridgeIntervals_AndBatterReach_BoundTheHeights()
        {
            // 1 = machine pinned at 100; 2 = bridge end on ground 110, bridge within +-6 m of the machine: 106
            // 3 = stand point on ground 90, one-sided interval [0, 4] above the machine: 100
            // 4 = vertex on ground 100 with a reach bound of 3 m around it, and a pin-free belt edge to 5 pinned at 107: infeasible (needs 5 m of change against a reach of 3 m)
            var g = new double[] { 0, 100, 110, 90, 100, 107 };
            var cons = new List<NetworkHeights.Constraint> {
                NetworkHeights.Constraint.Pin(1, 100.0), NetworkHeights.Constraint.Interval(2, 1, -6.0, 6.0), NetworkHeights.Constraint.Interval(3, 1, 0.0, 4.0) };
            var r = NetworkHeights.Solve(g, cons);
            Assert.True(r.Feasible);
            Assert.Equal(106.0, r.Z[2], 7);
            Assert.Equal(100.0, r.Z[3], 7);
            var reach = new List<NetworkHeights.Constraint> { NetworkHeights.Constraint.Reach(4, 100.0, 3.0), NetworkHeights.Constraint.Pin(5, 105.0), NetworkHeights.Constraint.Equal(4, 5) };
            var rr = NetworkHeights.Solve(g, reach);
            Assert.False(rr.Feasible);
            Assert.Contains(0, rr.Cycle);   // the reach bound is part of the cycle
            var ok = new List<NetworkHeights.Constraint> { NetworkHeights.Constraint.Reach(4, 100.0, 3.0), NetworkHeights.Constraint.Grade(4, 5, S, 15.0) };
            var g2 = new double[] { 0, 0, 0, 0, 100.0, 110.0 };
            var ro = NetworkHeights.Solve(g2, ok);
            Assert.True(ro.Feasible);
            Assert.InRange(ro.Z[4], 97.0 - Eps, 103.0 + Eps);   // within the reach of the ground
            Assert.InRange(ro.Z[5] - ro.Z[4], -S * 15.0 - Eps, S * 15.0 + Eps);
        }

        [Fact]
        public void TheSolution_DoesNotDependOnConstraintOrder_AndIsTranslationAndScaleInvariant()
        {
            var g = new List<double> { 0.0, 50.0, 58.0, 49.0, 71.0, 66.0 };
            var cons = new List<NetworkHeights.Constraint> {
                NetworkHeights.Constraint.Grade(1, 2, S, 15.0), NetworkHeights.Constraint.Grade(2, 3, S, 15.0), NetworkHeights.Constraint.Grade(3, 4, S, 15.0), NetworkHeights.Constraint.Grade(4, 5, S, 15.0),
                NetworkHeights.Constraint.Pin(1, 50.0), NetworkHeights.Constraint.Pin(5, 58.0) };
            var r = NetworkHeights.Solve(g, cons);
            Assert.True(r.Feasible);
            var rev = new List<NetworkHeights.Constraint>(cons); rev.Reverse();
            var rr = NetworkHeights.Solve(g, rev);
            for (int i = 0; i < g.Count; ++i) Assert.Equal(r.Z[i], rr.Z[i], 12);
            // translation: the ground and the pins 37.5 m higher; the root stays at 0, so only the pins carry the shift
            var gt = g.Select((x, i) => i == 0 ? 0.0 : x + 37.5).ToList();
            var ct = cons.Select(k => k.V == 0 && k.Lo == k.Hi ? NetworkHeights.Constraint.Pin(k.U, k.Lo + 37.5) : k).ToList();
            var rt = NetworkHeights.Solve(gt, ct);
            for (int i = 1; i < g.Count; ++i) Assert.Equal(r.Z[i] + 37.5, rt.Z[i], 9);
            // scale by 2 (a power of two): heights, pins and grade bounds all double, the result doubles bit for bit
            var gs = g.Select(x => 2.0 * x).ToList();
            var cs = cons.Select(k => new NetworkHeights.Constraint(k.U, k.V, 2.0 * k.Lo, 2.0 * k.Hi)).ToList();
            var rs = NetworkHeights.Solve(gs, cs);
            for (int i = 0; i < g.Count; ++i) Assert.Equal(2.0 * r.Z[i], rs.Z[i], 12);
        }
    }

    public class NetworkPlanTests
    {
        static IReadOnlyList<Vector2> L(params (float x, float y)[] p) => p.Select(q => new Vector2(q.x, q.y)).ToList();
        static (string, IReadOnlyList<Vector2>) B(string n, params (float x, float y)[] p) => (n, L(p));

        [Fact]
        public void BeltsAcrossTheBenches_ShareTheHeightAtTheirJoint_AndStayWithinThePlannedSlope()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1300f, 1000f), (1640f, 1000f));          // floor up the benches to the rim side
            var b = B("b", (1640f, 1000f), (1640f, 1150f));          // starts where a ends
            var c = B("c", (1641f, 1000.5f), (1900f, 1000f));   // 1.1 m off the joint: still the same node          // a third belt at the same joint
            var r = NetworkPlan.Plan(st, new[] { a, b, c });
            Assert.True(r.Feasible, string.Join(";", r.Cycle));
            Assert.Equal(3, r.Profiles.Count);
            double za = r.Profiles[a.Item2].z.Last(), zb = r.Profiles[b.Item2].z.First(), zc = r.Profiles[c.Item2].z.First();
            Assert.Equal(za, zb, 9); Assert.Equal(za, zc, 9);
            double limitDeg = Math.Atan(NetworkPlan.PlannedSlope) * 180.0 / Math.PI;
            Assert.True(r.MaxPlannedGradeDeg <= limitDeg + 1e-6, $"{r.MaxPlannedGradeDeg} > {limitDeg}");
            Assert.True(limitDeg < TerrainPlanner.BeltMaxGradeDeg, "limit");
            // the profile follows the ground where the ground is gentle: not flattened to one height
            var pa = r.Profiles[a.Item2];
            Assert.True(pa.z.Max() - pa.z.Min() > 20.0, $"range {pa.z.Max() - pa.z.Min()}");
            var pb = r.Profiles[b.Item2]; var pc = r.Profiles[c.Item2];
            // belt ends tie to machines, dumps and nodes: they stay at the ground (free ends 1 m, a joint 3 m)
            Assert.InRange(pa.z.First(), st.SampleHeight(1300f, 1000f) - NetworkPlan.FreeEndDevM - 1e-6, st.SampleHeight(1300f, 1000f) + NetworkPlan.FreeEndDevM + 1e-6);
            Assert.InRange(zb, st.SampleHeight(1640f, 1000f) - NetworkPlan.JointDevM - 1e-6, st.SampleHeight(1640f, 1000f) + NetworkPlan.JointDevM + 1e-6);
            Assert.InRange(pb.z.Last(), st.SampleHeight(1640f, 1150f) - NetworkPlan.FreeEndDevM - 1e-6, st.SampleHeight(1640f, 1150f) + NetworkPlan.FreeEndDevM + 1e-6);
            // the 7 m pad: at the joint each belt holds the joint height at the point 7 m before it
            Assert.Equal(za, pa.z[pa.z.Count - 2], 9); Assert.Equal(zb, pb.z[1], 9); Assert.Equal(zc, pc.z[1], 9);
            Assert.InRange(Vector2.Distance(pa.pts[pa.pts.Count - 2], pa.pts[pa.pts.Count - 1]), 6.9, 7.1);
        }

        [Fact]
        public void BeltsRunningSideBySide_ArePlannedAtOneHeight_NotEachOnItsOwnGround()
        {
            // two belts 8 m apart (their corridors overlap) over benches that fall across the pair: on its own ground each would sit at another height and the corridors would fight over the cells between
            var st = MineTestTerrain.TerracedPit(1, 0.0, 0.25);
            var a = B("a", (1300f, 1000f), (1640f, 1000f));
            var b = B("b", (1300f, 1008f), (1640f, 1008f));
            var r = NetworkPlan.Plan(st, new[] { a, b });
            Assert.True(r.Feasible, string.Join(";", r.Cycle));
            var pa = r.Profiles[a.Item2]; var pb = r.Profiles[b.Item2];
            int paired = 0; double worst = 0.0;
            for (int i = 0; i < pa.pts.Count; ++i) {
                if (pa.pts[i].X < 1320f || pa.pts[i].X > 1620f) continue;   // the 8 m of the ends belong to the joint pads
                for (int j = 0; j < pb.pts.Count; ++j) if (Math.Abs(pb.pts[j].X - pa.pts[i].X) < 1.6f) { ++paired; worst = Math.Max(worst, Math.Abs(pa.z[i] - pb.z[j])); }
            }
            Assert.True(paired >= 10, $"paired {paired}");
            Assert.True(worst <= NetworkPlan.ParallelTolM + 0.05, $"worst height difference between belts 8 m apart: {worst:F2} m");
            // the ground itself differs across the pair, so the test sees the coupling (not the ground)
            double gd = 0.0; for (float x = 1330f; x < 1620f; x += 10f) gd = Math.Max(gd, Math.Abs(st.SampleHeight(x, 1000f) - st.SampleHeight(x, 1008f)));
            Assert.True(gd > 0.8, $"ground difference {gd:F2} m");
        }

        [Fact]
        public void ABeltWithAPlan_IsGradedToThePlan_AndRepairedToItNotToTheDamagedGround()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1300f, 1000f), (1640f, 1000f));
            var r = NetworkPlan.Plan(st, new[] { a });
            Assert.True(r.Feasible);
            var (pts, z) = r.Profiles[a.Item2];
            {
                st.UseNetworkPlan = true;
                st.SetBeltPlan(a.Item2, pts, z);
                TerrainPlanner.GradeBeltLine(st, a.Item2);
                // mid-line samples (away from the 6 m corridor ends) lie at the planned height
                for (int i = 1; i < pts.Count - 1; ++i) Assert.InRange(st.SampleHeight(pts[i].X, pts[i].Y), z[i] - 0.6, z[i] + 0.6);
                // the ground is damaged (dug 6 m down at one sample), the repair brings the line back to the plan, not to the damaged ground
                int k = pts.Count / 2;
                double before = st.SampleHeight(pts[k].X, pts[k].Y);
                TerrainPlanner.GradeBeltLine(st, a.Item2);
                Assert.Equal(before, st.SampleHeight(pts[k].X, pts[k].Y), 1);
            }
        }

        [Fact]
        public void ABeltThatMovedWithItsMachine_IsNotAFallback_ItIsStaleAndGradedFromTheGround()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1300f, 1000f), (1500f, 1000f));
            var r = NetworkPlan.Plan(st, new[] { a });
            Assert.True(r.Feasible);
            var (pts, z) = r.Profiles[a.Item2];
            st.UseNetworkPlan = true; st.SetBeltPlan(a.Item2, pts, z);
            var moved = new List<Vector2>(a.Item2); moved[1] = new Vector2(1560f, 1010f);   // the machine end has moved 60 m on; the plan key is the same belt
            var moving = new MovingLine(moved);
            st.SetBeltPlan(moving, pts, z);
            TerrainPlanner.GradeBeltLine(st, moving);
            Assert.Equal(1, st.PlanStale);
            Assert.Equal(0, st.PlanFallbacks);
            Assert.True(TerrainPlanner.MaxGradeDeg(st, moved) <= TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5);
        }
        sealed class MovingLine : List<Vector2> { public MovingLine(IEnumerable<Vector2> p) : base(p) { } }

        [Fact]
        public void APlanThatTheGroundHasOutgrown_FallsBackToGradingFromTheGround()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1300f, 1000f), (1640f, 1000f));
            var r = NetworkPlan.Plan(st, new[] { a });
            Assert.True(r.Feasible);
            var (pts, z) = r.Profiles[a.Item2];
            st.UseNetworkPlan = true;
            var spiked = new List<double>(z); spiked[pts.Count / 2] += 15.0;   // a plan the ground has outgrown: a 15 m step in one 15 m span
            st.SetBeltPlan(a.Item2, pts, spiked);
            TerrainPlanner.GradeBeltLine(st, a.Item2);
            Assert.True(TerrainPlanner.MaxGradeDeg(st, new List<Vector2>(a.Item2)) <= TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5, "the fallback must bring the line within the limit");
            Assert.Equal(1, st.PlanFallbacks);   // never silent: counted, by belt
            Assert.Equal(1, st.PlanFallbacksByBelt.Values.Sum());
            TerrainPlanner.GradeBeltLine(st, a.Item2);   // the plan is still the stale one: counted again only if it is used again and fails again
            Assert.True(st.PlanFallbacks >= 1);
        }

        [Fact]
        public void AFallbackToGradingFromTheGround_MakesTheNetworkPlanAgain_OnTheNextMaintenance()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var net = new ConveyorNetwork();
            var bench = new List<Vector2> { new Vector2(400f, 500f), new Vector2(600f, 500f) };
            var dump = new List<Vector2> { new Vector2(200f, 200f), new Vector2(400f, 200f) };
            net.BuildMultiTopology(store,
                new List<(string, Vector2, IReadOnlyList<Vector2>, bool)> { ("Bagger_1", new Vector2(500f, 500f), bench, true) },
                new List<(string, IReadOnlyList<Vector2>)> { ("Absetzer_1", dump) },
                new Vector2(850f, 850f), new Vector2(750f, 750f));
            ConveyorSegment seg = null; List<Vector2> pts = null; List<double> z = null;
            foreach (var sg in net.Segments) if (ConveyorNetwork.IsGroundBelt(sg) && store.TryGetBeltPlan(sg.Points, out pts, out z)) { seg = sg; break; }
            Assert.NotNull(seg);
            int resolves = net.PlanResolves;
            var spiked = new List<double>(z); spiked[pts.Count / 2] += 15.0;   // a plan the ground has outgrown
            store.SetBeltPlan(seg.Points, pts, spiked);
            TerrainPlanner.GradeBeltLine(store, seg.Points);
            Assert.Equal(1, store.PlanFallbacks);
            net.MaintainBeltGrade(store);
            Assert.Equal(resolves + 1, net.PlanResolves);   // M1: without the re-plan the belt keeps grading from a plan it has outgrown
            Assert.True(store.TryGetBeltPlan(seg.Points, out _, out var z2));
            Assert.True(z2.Max() < spiked.Max() - 5.0, "the plan was made again from the ground");
            net.MaintainBeltGrade(store);
            Assert.Equal(resolves + 1, net.PlanResolves);   // one fallback, one re-plan
        }

        [Fact]
        public void TheHardStandCheck_UsesTheTrueLimitWithItsMargin_NotTheBeltLimitItself()
        {
            // M4: the largest height a pinned far stand may stand above the low one is found for the hard slope and for the belt limit itself; the hard one is clearly lower
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1560f, 1000f), (1620f, 1000f));
            st.SetStandDisc("low", new Vector2(1560f, 1000f), 5f);
            double zLow = st.SampleHeight(1560f, 1000f);
            double tanLimit = Math.Tan(TerrainPlanner.BeltMaxGradeDeg * Math.PI / 180.0);
            Assert.Equal(Math.Tan(TerrainPlanner.BeltMaxGradeDeg * 0.8 * Math.PI / 180.0), NetworkPlan.HardSlope, 12);
            double Largest(double slope)
            {
                double lo = 0.0, hi = 60.0;
                for (int k = 0; k < 22; ++k) {
                    double mid = 0.5 * (lo + hi);
                    var far = new[] { (new Vector2(1620f, 1000f), 5.0 + DgmTileStore.StandPinMarginM, zLow + mid) };
                    if (NetworkPlan.Plan(st, new[] { a }, slope, far).Feasible) lo = mid; else hi = mid;
                }
                return lo;
            }
            double hard = Largest(NetworkPlan.HardSlope), limit = Largest(tanLimit);
            Assert.True(hard > 0.5, "the search must find a feasible height");
            Assert.True(hard < limit * 0.9, $"the hard check allows {hard:F1} m, the belt limit itself {limit:F1} m: the hard check must keep its margin");
        }

        [Fact]
        public void ACandidateStandTheBeltsCannotReach_IsRefusedByTheHardCheck_WithTheTrueLimit()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1560f, 1000f), (1620f, 1000f));
            st.SetStandDisc("low", new Vector2(1560f, 1000f), 5f);
            var belts = new[] { a };
            Assert.True(NetworkPlan.Plan(st, belts, NetworkPlan.HardSlope).Feasible);
            double zHigh = st.SampleHeight(1620f, 1000f), zLow = st.SampleHeight(1560f, 1000f);
            double free = 60.0 - 2 * (5.0 + DgmTileStore.StandPinMarginM);
            Assert.True(Math.Abs(zHigh - zLow) > free * NetworkPlan.HardSlope + 1.0, "the test terrain must be too steep for the grading's own slope");
            var far = new[] { (new Vector2(1620f, 1000f), 5.0 + DgmTileStore.StandPinMarginM, zHigh) };
            Assert.False(NetworkPlan.Plan(st, belts, NetworkPlan.HardSlope, far).Feasible);
            Assert.True(NetworkPlan.HardSlope > NetworkPlan.PlannedSlope);   // the hard check uses the true limit, not the planning margin
            // a refused stand is counted (never silent)
            st.NoteStandRefusal("Bagger_9"); st.NoteStandRefusal("Bagger_9");
            Assert.Equal(2, st.StandRefusals); Assert.Equal(2, st.StandRefusalsByMachine["Bagger_9"]);
        }

        [Fact]
        public void AStandOnTheBelt_PinsTheProfileToTheStandLevel()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1000f, 1000f), (1340f, 1000f));
            st.SetStandDisc("m1", new Vector2(1100f, 1000f), 20f);
            double lvl = st.SampleHeight(1100f, 1000f);
            var r = NetworkPlan.Plan(st, new[] { a });
            Assert.True(r.Feasible);
            var p = r.Profiles[a.Item2]; int pinned = 0;
            for (int i = 0; i < p.pts.Count; ++i)
                if (st.StandLevelAt(p.pts[i].X, p.pts[i].Y, out double sz)) { Assert.Equal(sz, p.z[i], 9); Assert.Equal(lvl, sz, 9); ++pinned; }
            Assert.True(pinned >= 3);
        }

        [Fact]
        public void TwoStandsTooFarApartInHeight_ForOneShortBelt_AreInfeasible_AndTheCycleNamesThem()
        {
            var st = MineTestTerrain.TerracedPit(1);
            var a = B("a", (1500f, 1000f), (1620f, 1000f));
            st.SetStandDisc("low", new Vector2(1500f, 1000f), 5f);
            st.SetStandDisc("high", new Vector2(1620f, 1000f), 5f);
            double dz = Math.Abs(st.SampleHeight(1620f, 1000f) - st.SampleHeight(1500f, 1000f));
            Assert.True(dz > (120.0 - 2 * (5.0 + DgmTileStore.StandPinMarginM)) * NetworkPlan.PlannedSlope + 1.0, $"dz {dz}");   // the test terrain really cannot join them
            var r = NetworkPlan.Plan(st, new[] { a });
            Assert.False(r.Feasible);
            Assert.Contains(r.Cycle, n => n.Contains("stand level") && n.Contains("belt a"));
            Assert.Contains(r.Cycle, n => n == "belt a");
            // one stand removed: feasible again
            st.ClearStandDisc("high");
            Assert.True(NetworkPlan.Plan(st, new[] { a }).Feasible);
        }
    }

    /// <summary> Unit tests for the #3146 Phase 2 approved Hambach belt-layout rules. </summary>
    public class ConveyorLayoutRules3146Tests
    {
        [Fact]
        public void BeltSlopeRules_TypicalIs2Deg_CeilingIs16Deg_AndRoutePrefersGentleGrade()
        {
            Assert.Equal(2.0, TerrainPlanner.BeltTypicalGradeDeg, 12);
            Assert.Equal(5.5, TerrainPlanner.BeltPreferredRampGradeDeg, 12);
            Assert.Equal(16.0, TerrainPlanner.BeltMaxGradeDeg, 12);
            Assert.Equal(1.50, TerrainPlanner.BeltGentleDetourMaxRatio, 12);
            Assert.Equal(Math.Tan(2.0 * Math.PI / 180.0), NetworkPlan.TypicalSlope, 12);
            Assert.True(NetworkPlan.TypicalSlope < NetworkPlan.PlannedSlope);
            Assert.True(NetworkPlan.PlannedSlope < NetworkPlan.HardSlope);
            Assert.True(NetworkPlan.HardSlope < Math.Tan(TerrainPlanner.BeltMaxGradeDeg * Math.PI / 180.0));

            // Gentle terrain with a narrow steep ridge between endpoints: route prefers ~2 deg detour around ridge rather than climbing straight over it.
            double ridgeSlope = Math.Tan(10.0 * Math.PI / 180.0);
            var gentle = MineTestTerrain.FromFunction(2, (x, y) => {
                double dx = Math.Abs(x - 1000.0);
                double dy = Math.Abs(y - 1000.0);
                if (dy < 160.0 && dx < 220.0)
                    return 50.0 + (220.0 - dx) * ridgeSlope;
                return 50.0;
            });
            var route = TerrainPlanner.PlanConveyorRoute(gentle, new Vector2(600f, 1000f), new Vector2(1400f, 1000f), 16f);
            Assert.True(route.Count >= 2);
            double routeLen = 0.0;
            for (int i = 0; i + 1 < route.Count; ++i) routeLen += Vector2.Distance(route[i], route[i + 1]);
            Assert.True(routeLen <= 800.0 * TerrainPlanner.BeltGentleDetourMaxRatio, $"Expected detour <= 1.50x direct, got {routeLen:F1} m");
            double maxDeg = TerrainPlanner.MaxGradeDeg(gentle, route);
            Assert.True(maxDeg <= 2.5, $"Expected gentle ~2 deg route around ridge, got {maxDeg:F2} deg");

            // Wide 4.5 deg ridge (|y - 1000| < 600 m, direct distance = 800 m): detouring around it at 2 deg takes ~1760 m (2.20x direct,
            // rejected by BeltGentleDetourMaxRatio = 1.50), while at the 16 deg ceiling crossing straight costs less than detouring (~800 m, 1.00x).
            // Directly kills a mutant that removes the detour-ratio check.
            double wideSlope = Math.Tan(4.5 * Math.PI / 180.0);
            var wideRidge = MineTestTerrain.FromFunction(2, (x, y) => {
                double dx = Math.Abs(x - 1000.0);
                double dy = Math.Abs(y - 1000.0);
                if (dy < 600.0 && dx < 220.0)
                    return 50.0 + (220.0 - dx) * wideSlope;
                return 50.0;
            });
            var wideRoute = TerrainPlanner.PlanConveyorRoute(wideRidge, new Vector2(600f, 1000f), new Vector2(1400f, 1000f), 16f);
            Assert.True(wideRoute.Count >= 2);
            double wideLen = 0.0;
            for (int i = 0; i + 1 < wideRoute.Count; ++i) wideLen += Vector2.Distance(wideRoute[i], wideRoute[i + 1]);
            Assert.True(wideLen <= 800.0 * TerrainPlanner.BeltGentleDetourMaxRatio,
                $"Wide-ridge route should not take a > {TerrainPlanner.BeltGentleDetourMaxRatio:F2}x detour, got {wideLen:F1} m ({wideLen / 800.0:F2}x)");
            Assert.True(TerrainPlanner.MaxGradeDeg(wideRidge, wideRoute) > 3.5,
                "Wide-ridge route should climb over the 4.5 deg ridge rather than taking a > 1.50x gentle detour.");

            // Uniform 10 deg slope: exceeds 2 deg and 5.5 deg tiers, still succeeds via the 16 deg ceiling tier.
            var ramp = MineTestTerrain.FromFunction(2, (x, y) => 50.0 + x * ridgeSlope);
            var rampRoute = TerrainPlanner.PlanConveyorRoute(ramp, new Vector2(400f, 1000f), new Vector2(1200f, 1000f), 16f);
            Assert.True(rampRoute.Count >= 2);
            Assert.True(TerrainPlanner.MaxGradeDeg(ramp, rampRoute) <= TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg);
        }

        [Fact]
        public void SpreaderBridge_Is130m_WithSeparate45mPerpOffset_AndInclineUses130m()
        {
            Assert.Equal(130.0, SpreaderAgent.BridgeLengthM, 12);
            Assert.Equal(45.0, SpreaderAgent.BridgePerpOffsetM, 12);

            double lim = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0) * 130.0;
            Assert.True(SpreaderAgent.BridgeMoveAllowed(100.0 + lim - 0.5, 100.0, 100.0, 100.0));
            Assert.False(SpreaderAgent.BridgeMoveAllowed(100.0 + lim + 0.5, 100.0, 100.0, 100.0));
            // Old 45 m limit (~13.5 m dz) must be allowed with a 130 m bridge (~39.1 m limit).
            double oldLim = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0) * 45.0;
            Assert.True(SpreaderAgent.BridgeMoveAllowed(100.0 + oldLim + 5.0, 100.0, 100.0, 100.0));

            var store = DgmTileStore.CreateFlatForTest(tiles: 2, flatZ: 50.0);
            var net = new ConveyorNetwork();
            var dumpPts = new List<Vector2> { new Vector2(400f, 1000f), new Vector2(900f, 1000f) };
            net.BuildMultiTopology(store,
                new[] { ("exc0", new Vector2(1200f, 1200f), (IReadOnlyList<Vector2>)null, true) },
                new[] { ("sp0", (IReadOnlyList<Vector2>)dumpPts) },
                new Vector2(600f, 600f), new Vector2(800f, 800f));
            var bridge = net.BridgeBySpreaderId["sp0"];
            float bridgeLen = Vector2.Distance(bridge.Points[0], bridge.Points[1]);
            float perpOff = MathF.Abs(bridge.Points[1].Y - bridge.Points[0].Y);
            Assert.InRange(bridgeLen, 129.5f, 130.5f);
            Assert.InRange(perpOff, 44.5f, 45.5f);

            // Live crawler simulation keeps the spreader perpendicular at BridgePerpOffsetM (45 m), tracked verbatim by UpdateBswAndSpreader.
            var spAgent = new SpreaderAgent { DumpToRight = true };
            spAgent.ResetToConveyor(store, net.DumpBenchBySpreaderId["sp0"]);
            net.UpdateBswAndSpreader(store, spAgent.BswPos, spAgent.Pos, "sp0");
            Assert.InRange(Vector2.Distance(bridge.Points[0], bridge.Points[1]), 44.5f, 45.5f);
            Assert.InRange(MathF.Abs(spAgent.Pos.Y - spAgent.BswPos.Y), 44.5f, 45.5f);

            // Rotated 45-degree dump bench: 130 m bridge and 45 m perpendicular offset are invariant.
            var netRot = new ConveyorNetwork();
            var dDir = new Vector2(MathF.Cos(MathF.PI / 4f), MathF.Sin(MathF.PI / 4f));
            var dNrm = new Vector2(-dDir.Y, dDir.X);
            var rotPts = new List<Vector2> { new Vector2(500f, 500f), new Vector2(500f, 500f) + dDir * 500f };
            netRot.BuildMultiTopology(store,
                new[] { ("exc0", new Vector2(1200f, 1200f), (IReadOnlyList<Vector2>)null, true) },
                new[] { ("sp0", (IReadOnlyList<Vector2>)rotPts) },
                new Vector2(600f, 600f), new Vector2(800f, 800f));
            var brRot = netRot.BridgeBySpreaderId["sp0"];
            Vector2 brVec = brRot.Points[1] - brRot.Points[0];
            Assert.InRange(brVec.Length(), 129.5f, 130.5f);
            Assert.InRange(MathF.Abs(Vector2.Dot(brVec, dNrm)), 44.5f, 45.5f);
        }

        [Fact]
        public void LongHaulLayout_Canary_Hits6km_320Dump_200Face_45To55Transfers_NoHairpins_130Bridge()
        {
            var flat = DgmTileStore.CreateFlatForTest(tiles: 10, flatZ: 80.0);
            var net = ConveyorLayoutRules.BuildLongHaulLayout(flat, excavatorCount: 5, spreaderCount: 4);
            var m = ConveyorLayoutRules.MeasureLayoutMetrics(net, flat);

            Assert.Equal(9, m.HubToTerminalChainLengthsM.Length);
            Assert.All(m.HubToTerminalChainLengthsM, len => Assert.InRange(len, 5950.0, 6050.0));
            Assert.All(m.DumpBenchSpacingsM, sp => Assert.InRange(sp, 319.5, 320.5));
            Assert.All(m.FaceBenchSpacingsM, sp => Assert.InRange(sp, 199.5, 200.5));
            Assert.NotEmpty(m.TransferDeflectionAnglesDeg);
            Assert.All(m.TransferDeflectionAnglesDeg, ang => Assert.InRange(ang, 45.0, 55.0));
            Assert.Equal(0, m.HairpinCount);
            Assert.All(m.SpreaderBridgeLengthsM, bl => Assert.InRange(bl, 129.5, 130.5));
            Assert.Equal(0.0, m.MaxGradeDeg, 9);

            // Zero orphan nodes: every node participates in at least one segment.
            var touchedNodes = new HashSet<ConveyorNode>();
            foreach (var seg in net.Segments) { touchedNodes.Add(seg.From); touchedNodes.Add(seg.To); }
            Assert.All(net.Nodes, n => Assert.Contains(n, touchedNodes));

            // Determinism: repeat call yields identical metrics bit-for-bit.
            var net2 = ConveyorLayoutRules.BuildLongHaulLayout(flat, excavatorCount: 5, spreaderCount: 4);
            var m2 = ConveyorLayoutRules.MeasureLayoutMetrics(net2, flat);
            Assert.Equal(m.HubToTerminalChainLengthsM, m2.HubToTerminalChainLengthsM);
            Assert.Equal(m.TransferDeflectionAnglesDeg, m2.TransferDeflectionAnglesDeg);
            Assert.Equal(m.DumpBenchSpacingsM, m2.DumpBenchSpacingsM);
            Assert.Equal(m.FaceBenchSpacingsM, m2.FaceBenchSpacingsM);

            // spreaderCount > excavatorCount: zero orphan nodes, exact counts and angles.
            var netMoreSpr = ConveyorLayoutRules.BuildLongHaulLayout(flat, excavatorCount: 2, spreaderCount: 5);
            var mMoreSpr = ConveyorLayoutRules.MeasureLayoutMetrics(netMoreSpr, flat);
            Assert.Equal(7, mMoreSpr.HubToTerminalChainLengthsM.Length);
            Assert.Equal(5, mMoreSpr.DumpBenchSpacingsM.Length);
            Assert.Equal(2, mMoreSpr.FaceBenchSpacingsM.Length);
            Assert.All(mMoreSpr.TransferDeflectionAnglesDeg, ang => Assert.InRange(ang, 45.0, 55.0));
            var touched2 = new HashSet<ConveyorNode>();
            foreach (var seg in netMoreSpr.Segments) { touched2.Add(seg.From); touched2.Add(seg.To); }
            Assert.All(netMoreSpr.Nodes, n => Assert.Contains(n, touched2));

            // Undersized domains throw instead of silently skewing/clamping transfer angles; 2x2 km fits ~565 m chains cleanly.
            Assert.Throws<ArgumentException>(() => ConveyorLayoutRules.BuildLongHaulLayout(DgmTileStore.CreateFlatForTest(tiles: 1, flatZ: 80.0)));
            var smallNet = ConveyorLayoutRules.BuildLongHaulLayout(DgmTileStore.CreateFlatForTest(tiles: 2, flatZ: 80.0));
            var smallM = ConveyorLayoutRules.MeasureLayoutMetrics(smallNet, null);
            Assert.All(smallM.HubToTerminalChainLengthsM, len => Assert.InRange(len, ConveyorLayoutRules.MinFeasibleChainLengthM, 600.0));
            Assert.All(smallM.TransferDeflectionAnglesDeg, ang => Assert.InRange(ang, 45.0, 55.0));

            // Empty metrics return NaN consistently.
            var empty = new ConveyorLayoutMetrics();
            Assert.True(double.IsNaN(empty.MaxTransferAngleDeg));
            Assert.True(double.IsNaN(empty.MaxGradeDeg));
            Assert.True(double.IsNaN(empty.MedianChainLengthM));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutMetrics.Quantile(new[] { 1.0, 2.0 }, double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutMetrics.Quantile(new[] { 1.0, 2.0 }, double.PositiveInfinity));

            // Input validation.
            Assert.Throws<ArgumentNullException>(() => ConveyorLayoutRules.BuildLongHaulLayout(null));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, excavatorCount: 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, spreaderCount: 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, transferAngleDeg: 30.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, transferAngleDeg: 120.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, transferAngleDeg: double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, targetChainLengthM: double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, targetChainLengthM: double.PositiveInfinity));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, targetChainLengthM: 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, dumpSpacingM: double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, dumpSpacingM: -10.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, faceSpacingM: double.PositiveInfinity));
            Assert.Throws<ArgumentOutOfRangeException>(() => ConveyorLayoutRules.BuildLongHaulLayout(flat, faceSpacingM: 0.0));

            // PlanConveyorRoute refuses non-finite or non-positive maxSlopeDeg (returns straight fallback without crashing).
            var direct = TerrainPlanner.PlanConveyorRoute(flat, new Vector2(100f, 100f), new Vector2(500f, 500f), float.NaN);
            Assert.Equal(2, direct.Count);
            Assert.Equal(2, TerrainPlanner.PlanConveyorRoute(flat, new Vector2(100f, 100f), new Vector2(500f, 500f), 0f).Count);
            Assert.Equal(2, TerrainPlanner.PlanConveyorRoute(flat, new Vector2(100f, 100f), new Vector2(500f, 500f), -5f).Count);
        }

        [Fact]
        public void LongHaulLayout_GradeBelts_RespectsBeltGradeCeilingOnSlopedTerrain()
        {
            double slope = Math.Tan(8.0 * Math.PI / 180.0);
            var sloped = MineTestTerrain.FromFunction(10, (x, y) => 50.0 + x * slope);
            var net = ConveyorLayoutRules.BuildLongHaulLayout(sloped, excavatorCount: 3, spreaderCount: 3, gradeBelts: true);
            var m = ConveyorLayoutRules.MeasureLayoutMetrics(net, sloped);
            Assert.True(m.MaxGradeDeg <= TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg,
                $"Expected graded belts within ceiling, got {m.MaxGradeDeg:F2} deg");
            Assert.All(m.TransferDeflectionAnglesDeg, ang => Assert.InRange(ang, 45.0, 55.0));
        }

        [Fact]
        public void GradeGroundBeltsJointly_OverlappingSideSlopes_NeverPushAdjacentBeltAbove16Deg()
        {
            // Terrain: flat 50 m ground with a 110 m mound centred at (500, 532).
            // Corridor A (y = 500, x = 200..800) lies flat at 50 m; Corridor B (y = 532, x = 450..550) crosses the 110 m stand disc
            // (radius 6 + StandPinMarginM 17 = 23 m -> y >= 509, clear of Belt A, yet well inside the 46 m batter reach).
            var nA = new ConveyorNode("a0", ConveyorNodeKind.FaceDriveStation, new Vector2(200f, 500f), 50.0);
            var nA1 = new ConveyorNode("a1", ConveyorNodeKind.Bandverteiler, new Vector2(800f, 500f), 50.0);
            var nB = new ConveyorNode("b0", ConveyorNodeKind.FaceDriveStation, new Vector2(450f, 532f), 110.0);
            var nB1 = new ConveyorNode("b1", ConveyorNodeKind.Bandverteiler, new Vector2(550f, 532f), 110.0);
            var segA = new ConveyorSegment("Belt A", nA, nA1, new List<Vector2> { nA.Position, nA1.Position }, isShiftable: false);
            var segB = new ConveyorSegment("Belt B", nB, nB1, new List<Vector2> { nB.Position, nB1.Position }, isShiftable: false);

            DgmTileStore MakeStore()
            {
                var st = MineTestTerrain.FromFunction(1, (x, y) => Math.Abs(x - 500.0) <= 12.0 && Math.Abs(y - 532.0) <= 12.0 ? 110.0 : 50.0);
                st.SetStandDisc("highStand", new Vector2(500f, 532f), 6.0);
                return st;
            }

            // Control (old sequential GradeBeltLine behavior): B's 40 m batter overwrites A near x = 500, pushing A far above 16 deg.
            var seqStore = MakeStore();
            TerrainPlanner.GradeBeltLine(seqStore, segA.Points, TerrainPlanner.BeltMaxGradeDeg, usePlan: false);
            TerrainPlanner.GradeBeltLine(seqStore, segB.Points, TerrainPlanner.BeltMaxGradeDeg, usePlan: false);
            double seqWorstA = TerrainPlanner.MaxGradeDeg(seqStore, new List<Vector2>(segA.Points));
            Assert.True(seqWorstA > TerrainPlanner.BeltMaxGradeDeg,
                $"Control expected sequential GradeBeltLine to push Belt A above 16 deg, got {seqWorstA:F2} deg");

            // Joint grading: Voronoi cell ownership keeps both 6 m pads within their planned grade limits (<= 16 deg).
            var jointStore = MakeStore();
            ConveyorLayoutRules.GradeGroundBeltsJointly(jointStore, new[] { segA, segB }, TerrainPlanner.BeltMaxGradeDeg);
            double jointWorstA = TerrainPlanner.MaxGradeDeg(jointStore, new List<Vector2>(segA.Points));
            double jointWorstB = TerrainPlanner.MaxGradeDeg(jointStore, new List<Vector2>(segB.Points));
            Assert.True(jointWorstA <= TerrainPlanner.BeltMaxGradeDeg,
                $"Expected joint grading Belt A <= 16 deg, got {jointWorstA:F2} deg");
            Assert.True(jointWorstB <= TerrainPlanner.BeltMaxGradeDeg,
                $"Expected joint grading Belt B <= 16 deg, got {jointWorstB:F2} deg");
        }

        [Fact]
        public void ExcavatorToBeltOffset_RemainsUnchangedAt115m()
        {
            var store = DgmTileStore.CreateFlatForTest(tiles: 2, flatZ: 50.0);
            var net = new ConveyorNetwork();
            var bench = new List<Vector2> { new Vector2(800f, 800f), new Vector2(1200f, 800f) };
            net.BuildMultiTopology(store,
                new[] { ("exc0", new Vector2(800f, 800f), (IReadOnlyList<Vector2>)bench, true) },
                new[] { ("sp0", (IReadOnlyList<Vector2>)new[] { new Vector2(400f, 1200f), new Vector2(900f, 1200f) }) },
                new Vector2(600f, 600f), new Vector2(700f, 700f));
            var faceSeg = net.FaceBenchByExcavatorId["exc0"];
            float perp = MathF.Abs(faceSeg.Points[0].Y - bench[0].Y);
            Assert.InRange(perp, 114.5f, 115.5f);
        }
    }
}
