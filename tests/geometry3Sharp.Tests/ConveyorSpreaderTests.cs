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
            if (mode != DumpMode.Hochschuettung)
                store.CarveSector(tip.X, tip.Y, 0.0, Math.PI, Math.PI, 0.0, 90.0, 10.0, 40.0, 2.0, out _);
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

            for (int i = 0; i < 400; ++i)
                coord.Step(2.0f, 0.05f, store, net, out _);

            Assert.True(store.ExcavatedM3 > initialExcavated, "Expected auto-excavators to carve material.");
            Assert.True(net.TotalEnqueuedBankM3 > 0.0, "Expected auto-excavators to feed the conveyor network.");
        }

        [Fact]
        public void AutoExcavator_NeverDiggsFasterThanCapacity()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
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
        public void Spreader_DumpsNoFasterThanItsCapacity()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreader = new SpreaderAgent();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            Vector2 tip0 = spreader.DischargeTip;   // a void at the discharge point: the capacity limit, not a full envelope, is what is measured
            store.CarveSector(tip0.X, tip0.Y, 0.0, Math.PI, Math.PI, 0.0, 400.0, 10.0, 40.0, 2.0, out _);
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
        public void TerrainPlanner_PlanWithRamp_ConnectsTwoBenchesAcrossSteepWall()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 100.0);
            // Carve a steep closed pit depression inside 350..650 so normal 6 deg driving fails between rim and pit floor
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 180.0, -20.0, 140.0, 1.5, out _);

            var rimPt = new Vector2(120f, 500f);
            var pitPt = new Vector2(500f, 500f);
            Assert.Null(TerrainPlanner.Plan(store, rimPt, pitPt, 6f, out _));

            var route = TerrainPlanner.PlanWithRamp(store, rimPt, pitPt, 6f, out bool usedRamp, out var rampSeg, out string status);
            Assert.NotNull(route);
            Assert.True(usedRamp, status);
            Assert.True(rampSeg.Count >= 4);
            double dz = Math.Abs(store.SampleHeight(pitPt.X, pitPt.Y) - store.SampleHeight(rimPt.X, rimPt.Y));
            double minLen = dz / Math.Tan(6.0 * Math.PI / 180.0);
            Assert.True(TerrainPlanner.PathLength(route) >= minLen * 0.95, $"Ramp path {TerrainPlanner.PathLength(route):F0} m too short for dZ={dz:F1} m at 6 deg.");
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
            Assert.InRange(Vector2.Distance(coord.Spreaders[0].dumpBench.Points[0], new Vector2(280f, 480f)), 0f, 5f);
        }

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
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };
            var bench = new List<Vector2> { new Vector2(500f, 480f), new Vector2(500f, 520f) };
            var st = new Station { Pivot = new Vector2(500f, 500f), Axis = 0f, Lo = 0.25f, Hi = 0.25f, TravelHeading = MathF.PI * 0.5f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);

            var touched = new HashSet<int>();
            for (int i = 0; i < 8; ++i)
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

            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 28f, DeepWindow = 0f, BatterDeg = 38f, SweepTotalDeg = 40f, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            var bench = new List<Vector2> { new Vector2(500f, 480f), new Vector2(500f, 520f) };
            var st = new Station { Pivot = new Vector2(500f, 500f), Axis = 0f, Lo = 0.25f, Hi = 0.25f, TravelHeading = MathF.PI * 0.5f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);

            var touched = new HashSet<int>();
            for (int i = 0; i < 8; ++i)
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
                store.CarveSector(tip.X, tip.Y, 0.0, Math.PI, Math.PI, 0.0, 90.0, 10.0, 40.0, 2.0, out _);
            }
            return (store, net, spreader);
        }

        /// <summary> The gap that motivated the balance: without room at the tip nothing reaches the terrain, yet the old counters booked the full request as dumped and as spoil. </summary>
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

        [Fact]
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

        [Fact]
        public void SecondStart_MeasuresTheRunAgainstItsOwnBaseline_NothingAccumulates()
        {
            var store = PitStore();
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            Assert.True(StartAuto(coord, store, net) != null && coord.IsActive);
            for (int i = 0; i < 300; ++i) coord.Step(2.0f, 0.05f, store, net, out _);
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

            for (int i = 0; i < 300; ++i) coord.Step(2.0f, 0.05f, store, net, out _);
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
            var unit = new AutoExcavatorUnit("exc0", "Bagger 288", "spreader0", fast, line, stations, opts);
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
}
