using System;
using System.Collections.Generic;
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

            // Class 0 (topsoil): 1000 m3, Class 1 (sand): 2000 m3, Class 3 (lignite): 500 m3
            net.EnqueueCut(new double[] { 1000.0, 2000.0, 0.0, 500.0, 0.0 });
            Assert.Equal(3500.0, net.TotalEnqueuedBankM3, 6);

            // Step enough simulation seconds for all segments (belt speed 7.5 m/s) to flush
            for (int i = 0; i < 600; ++i) {
                net.Step(1.0, spreader);
                spreader.Step(1.0, store, net.DumpBenchSegment, out _, flushAll: true);
            }

            Assert.Equal(500.0, net.CoalDeliveredBankM3, 6);
            Assert.Equal(3000.0, net.OverburdenDeliveredBankM3, 6);
            Assert.Equal(0.0, net.OverburdenInTransitBankM3, 6);
            Assert.Equal(0.0, net.CoalInTransitBankM3, 6);
            Assert.Equal(3000.0, spreader.DumpedBankM3, 6);
            Assert.Equal(3000.0 * SpreaderAgent.SwellFactor, spreader.DumpedLooseM3, 6);
        }

        [Theory]
        [InlineData(DumpMode.Tiefschuettung)]
        [InlineData(DumpMode.Hochschuettung)]
        [InlineData(DumpMode.Schwenkbetrieb)]
        public void SpreaderAgent_DepositsAtBoomTip_AndRaisesTerrain(DumpMode mode)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent { Mode = mode, TargetLiftM = mode == DumpMode.Hochschuettung ? 10.0 : -10.0 };

            var dumpLine = new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) };
            net.BuildTopology(store, new Vector2(700f, 750f), dumpLine);
            spreader.ResetToConveyor(store, net.DumpBenchSegment);

            spreader.ReceiveOverburden(1, 5000.0);
            spreader.Step(2.0, store, net.DumpBenchSegment, out var touched, flushAll: true);

            Assert.NotEmpty(touched);
            Assert.Equal(5000.0, spreader.DumpedBankM3, 6);
            Assert.Equal(5000.0 * SpreaderAgent.SwellFactor, store.SpoilLooseM3, 6);

            Vector2 tip = spreader.DischargeTip;
            float tipZ = store.SampleHeight(tip.X, tip.Y);
            Assert.True(float.IsFinite(tipZ));
            Assert.True(tipZ > 40.0f, $"Expected tip elevation > 40 m after dumping, got {tipZ}");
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

            for (int i = 0; i < 400; ++i)
                coord.Step(2.0f, 0.05f, store, net, out _);

            Assert.True(store.ExcavatedM3 > initialExcavated, "Expected auto-excavators to carve material.");
            Assert.True(net.TotalEnqueuedBankM3 > 0.0, "Expected auto-excavators to feed the conveyor network.");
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
    }
}
