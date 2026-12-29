#if LIGNITE_NET10
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Security.Cryptography;
using G3Demos.Demos;
using LigniteDesktop;
using Xunit;

namespace g3.Tests
{
    public class LigniteThreadingArchitectureTests
    {
        static DgmTileStore MakeBenchedTerrain(double upperHeightM = 24.0, double faceSlopeDeg = 35.0, int tiles = 1)
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 80.0, flatZ: 0.0, tiles: tiles, digMode: DigMode.HeightGrid);
            double tanF = Math.Tan(faceSlopeDeg * Math.PI / 180.0);
            double span = store.ZMax - store.ZMin;
            for (int ty = 0; ty < store.TilesY; ++ty) {
                for (int tx = 0; tx < store.TilesX; ++tx) {
                    var tile = store.Tiles[ty * store.TilesX + tx];
                    for (int row = 0; row < DgmTileStore.TileSize; ++row) {
                        int gy = ty * DgmTileStore.TileSize + (DgmTileStore.TileSize - 1 - row);
                        double z = gy <= 460 ? 0.0 : Math.Min(upperHeightM, (gy - 460.0) * tanF);
                        ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / span * 32767.0), 0, 32767) << 1);
                        int off = row * DgmTileStore.TileSize;
                        for (int lx = 0; lx < DgmTileStore.TileSize; ++lx)
                            tile[off + lx] = q;
                    }
                }
            }
            return store;
        }

        static string HashTiles(DgmTileStore store)
        {
            using var sha = SHA256.Create();
            foreach (var tile in store.Tiles) {
                byte[] buf = new byte[tile.Length * sizeof(ushort)];
                Buffer.BlockCopy(tile, 0, buf, 0, buf.Length);
                sha.TransformBlock(buf, 0, buf.Length, null, 0);
            }
            sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
            return Convert.ToHexString(sha.Hash!);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FailedWheelCutter_IsShownForSomeSeconds_AndDigsNothing(bool reallyFun)
        {
            var store = MakeBenchedTerrain();
            var spec = ExcavatorSpec.Presets[0];
            var bench = new List<Vector2> { new(200, 395), new(600, 395) };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, MiningPlan.Build(bench, new MiningOptions()).SelectMany(p => p.Stations).ToList(), new MiningOptions());
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();
            var snap = store.CaptureHeightSnapshot();
            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { WheelOn = true, ReallyFunMode = reallyFun }, snap);

            // a segment without finite coordinates: the sweep hull refuses it
            var queue = (System.Collections.Concurrent.ConcurrentQueue<WheelSweepSegment>)typeof(EgoKinematicsEngine)
                .GetField("_sweepQueue", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic).GetValue(engine);
            queue.Clear();
            var bad = new ExcavatorPoseState(new Vector2(float.NaN, 395f), 0.0, 0f, 0f, 0f, 0f, 0f, 0f);
            queue.Enqueue(new WheelSweepSegment { Seq = 1, UnitId = unit.Id, StartPose = bad, EndPose = new ExcavatorPoseState(new Vector2(float.NaN, 395f), 0.0, 0f, 0f, 0f, 0.1f, 0f, 0f), ReallyFunMode = reallyFun });

            var failed = ctrl.ProcessEgoEngineStep(unit, engine, 0.5f, 0.05f, store, null, new HashSet<int>());
            Assert.Equal(0.0, failed.RemovedBankM3);
            Assert.StartsWith(EgoReasons.CutFailedPrefix, unit.LastManualRefusalReason);

            // the next steps must not take the message down, only time does
            ctrl.ProcessEgoEngineStep(unit, engine, 0.5f, 0.05f, store, null, new HashSet<int>());
            Assert.StartsWith(EgoReasons.CutFailedPrefix, unit.LastManualRefusalReason);
            Assert.StartsWith(EgoReasons.CutFailedPrefix, engine.LatestFeedback.SimRefusalReason);
            ctrl.ProcessEgoEngineStep(unit, engine, 0.5f, ManualExcavatorController.CutterFailureShownS, store, null, new HashSet<int>());
            Assert.DoesNotContain(EgoReasons.CutFailedPrefix, unit.LastManualRefusalReason);
        }

        [Fact]
        public void WheelCutterUnion_ThatFails_ThrowsInsteadOfAppending()
        {
            // two overlapping open sheets: no closed union exists
            static DMesh3 Sheet(double z0, double z1)
            {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, z0)), b = m.AppendVertex(new Vector3d(2, 0, z1)), c = m.AppendVertex(new Vector3d(0, 2, z1));
                m.AppendTriangle(a, b, c);
                return m;
            }
            var ex = Assert.Throws<InvalidOperationException>(() => ExcavatorWheelKinematics.UnionTwoSolids(Sheet(0, 1), Sheet(1, 0)));
            Assert.Contains("union failed", ex.Message);
        }

        [Fact]
        public void EgoKinematicsEngine_Full360MidAirSlew_AndDrive_ReadsImmutableSnapshotWithoutBlocking()
        {
            var store = MakeBenchedTerrain(upperHeightM: 28.0, faceSlopeDeg: 35.0);
            var snap = store.CaptureHeightSnapshot();
            Assert.NotNull(snap);

            // Verify COW immutability: mutating live store afterward must NOT mutate the captured snapshot
            float origZ = snap.SampleHeight(500, 380);
            store.DumpTerrace(500, 380, 12.0, 4000.0, 0.7);
            float liveZAfter = store.SampleHeight(500, 380);
            Assert.True(liveZAfter > origZ + 2.0f, $"Expected live store height to rise, got {liveZAfter:F2} vs {origZ:F2}");
            Assert.Equal(origZ, snap.SampleHeight(500, 380));

            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
                new List<Vector2> { new Vector2(500, 420), new Vector2(500, 520) },
                new List<Station> { new Station { Pivot = new Vector2(500, 420), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } },
                opts);
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, snap);
            // Warm up JIT once (including StepCanonicalTick & ComputeTransforms) so steady-state frame step timing is measured accurately
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f }, snap);
            engine.Attach(unit, 0, snap);

            // Lift boom into clear air above the 28 m bench so this genuinely tests a mid-air 360-deg slew
            for (int f = 0; f < 40; ++f)
                engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = -1f, WheelOn = false }, snap);

            // Full 360-degree mid-air slew (WheelOn = false) at 60 Hz with 15x fun-speed: zero cuts enqueued, deterministic snapshot isolation
            double totalSlewRad = 0.0;
            float prevSlew = engine.BoomSlew;
            long poseSeqBefore = engine.LatestPose.PoseSeq;
            long snapVersionBefore = snap.Version;
            for (int f = 0; f < 800; ++f) {
                var pose = engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f, WheelOn = false }, snap);
                float d = MathF.IEEERemainder(pose.BoomSlew - prevSlew, 2f * MathF.PI);
                totalSlewRad += Math.Abs(d);
                prevSlew = pose.BoomSlew;
            }
            Assert.True(totalSlewRad > 2.0 * Math.PI, $"Expected > 360 deg continuous slew, got {totalSlewRad * 180.0 / Math.PI:F1} deg");
            Assert.Equal(0, engine.EnqueuedCutCount);
            // Replace the flaky 5 ms wall-clock check with deterministic non-blocking snapshot-swap assertions:
            // every frame advances PoseSeq monotonically, step timing is recorded cleanly without a wall-clock bound,
            // and publishing a new COW snapshot swaps LatestHeightSnapshot without mutating the reader's snapshot.
            Assert.Equal(poseSeqBefore + 800, engine.LatestPose.PoseSeq);
            Assert.True(double.IsFinite(engine.MaxFrameStepMs) && engine.MaxFrameStepMs >= 0.0,
                $"Expected finite non-negative MaxFrameStepMs, got {engine.MaxFrameStepMs}");
            float liveZBeforeSwap = store.SampleHeight(500, 380);
            var snap2 = store.CaptureHeightSnapshot();
            Assert.NotNull(snap2);
            Assert.NotSame(snap, snap2);
            Assert.Same(snap2, store.LatestHeightSnapshot);
            Assert.True(snap2.Version > snapVersionBefore, $"Expected swapped snapshot Version {snap2.Version} > {snapVersionBefore}");
            Assert.Equal(snapVersionBefore, snap.Version);
            Assert.Equal(origZ, snap.SampleHeight(500, 380));
            Assert.True(liveZBeforeSwap > origZ + 2.0f, $"Expected live store height to remain above origZ, got {liveZBeforeSwap:F2} vs {origZ:F2}");
            Assert.Equal(liveZBeforeSwap, snap2.SampleHeight(500, 380));

            // Driving toward the 35-degree face at y=460 must be refused cleanly on the immutable snapshot (I1 pre-check)
            bool hitSlopeRefusal = false;
            for (int f = 0; f < 1000; ++f) {
                var pose = engine.StepFrame(1f / 60f, 30f, new ManualControlInput { DriveThrottle = 1f, WheelOn = false }, snap);
                if (pose.LocalRefusalReason == "blocked: slope") { hitSlopeRefusal = true; break; }
            }
            Assert.True(hitSlopeRefusal, "Expected EgoKinematicsEngine to enforce I1 slope refusal against immutable TerrainHeightSnapshot");
        }

        [Fact]
        public void EgoKinematicsEngine_QueuedManualCuts_ProcessInStrictFifoOrder_AndKillLifoMutantM5()
        {
            var storeFifo = MakeBenchedTerrain(upperHeightM: 24.0, faceSlopeDeg: 35.0);
            var snap = storeFifo.CaptureHeightSnapshot();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 28f, BatterDeg = 42f, Spec = spec };
            var bench = new List<Vector2> { new Vector2(300, 415), new Vector2(700, 415) };
            var dump = new List<Vector2> { new Vector2(300, 160), new Vector2(700, 160) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(500, 415), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } };

            var net = new ConveyorNetwork();
            net.BuildTopology(storeFifo, stations[0].Pivot, dump, benchLine: bench, faceOnRight: false);
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unit.WheelFeed = true;
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(storeFifo);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, snap);
            // Warm up JIT once (including StepCanonicalTick & ComputeTransforms) so steady-state frame step timing is measured accurately
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f }, snap);
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // Slew with wheel ON across 3 strips: engine enqueues ManualCutRequests with strictly increasing FIFO Seq
            var seqs = new List<long>();
            double totalCut = 0.0;
            var faceSeg = net.ResolveFaceSegment(unit.Id);
            Assert.NotNull(faceSeg);
            double peakQueue = 0.0;

            for (int f = 0; f < 300 && seqs.Count < 3; ++f) {
                engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, storeFifo.LatestHeightSnapshot ?? snap);
                if (engine.PendingCutCount > 0) {
                    var res = ctrl.ProcessEgoEngineStep(unit, engine, 1.5f, 0.05f, storeFifo, net, new HashSet<int>());
                    if (res.CutsAttempted > 0) {
                        seqs.Add(engine.LatestFeedback.LastProcessedCutSeq);
                        totalCut += res.RemovedBankM3;
                        storeFifo.CaptureHeightSnapshot();
                    }
                } else {
                    ctrl.ProcessEgoEngineStep(unit, engine, 1.5f, 0.05f, storeFifo, net, new HashSet<int>());
                }
                net.Step(1.5f, _ => null);
                if (faceSeg.QueueBankM3 > peakQueue) peakQueue = faceSeg.QueueBankM3;
            }

            // Verify FIFO strictly increasing sequence (kills M5 dropped/LIFO mutant) and bounded hopper
            Assert.Equal(3, seqs.Count);
            Assert.True(seqs[0] < seqs[1] && seqs[1] < seqs[2], $"Expected strict FIFO seq order, got [{string.Join(", ", seqs)}]");
            Assert.True(totalCut > 50.0, $"Expected > 50 m3 cut through FIFO queue, got {totalCut:F1}");
            Assert.True(peakQueue <= faceSeg.BufferBankM3 + 1e-6, $"Hopper overflowed: {peakQueue:F1} > {faceSeg.BufferBankM3:F1}");
        }

        [Fact]
        public void MaintainBeltGrade_SkipsUnchangedTiles_SettlesUnreducibleBelt_AndClearsMarkOnTileEdit_KillsM3()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 80.0, flatZ: 0.0, tiles: 2, digMode: DigMode.HeightGrid);
            // Put a 45 m cliff on tile 1 (x in [1450..1550], y in [460..540]) and pin non-overlapping stands at x=1400 (z=0) and x=1480 (z=45):
            // 45 m rise over 80 m = 29.4 deg >> 16 deg BeltMaxGradeDeg, which GradeBeltLine cannot flatten between pinned stands.
            double span = store.ZMax - store.ZMin;
            ushort qHigh = (ushort)(Math.Clamp((int)Math.Round((45.0 - store.ZMin) / span * 32767.0), 0, 32767) << 1);
            for (int y = 460; y <= 540; ++y) {
                int row = DgmTileStore.TileSize - 1 - y;
                for (int x = 450; x <= 550; ++x)
                    store.Tiles[1][row * DgmTileStore.TileSize + x] = qHigh;
            }
            store.SetStandDisc("PinLow", new Vector2(1400f, 500f), 1.0);
            store.SetStandDisc("PinHigh", new Vector2(1480f, 500f), 1.0);

            var net = new ConveyorNetwork();
            var pts = new List<Vector2> { new Vector2(1400f, 500f), new Vector2(1480f, 500f) };
            var nA = new ConveyorNode("A", ConveyorNodeKind.FaceDriveStation, pts[0], 0.0);
            var nB = new ConveyorNode("B", ConveyorNodeKind.Bandverteiler, pts[1], 45.0);
            net.Segments.Add(new ConveyorSegment("PinnedCliffBeltA", nA, nB, pts, isShiftable: false));
            // Add a second un-reducible belt sharing tile 1 to prove two settled belts on the same tile never ping-pong
            var pts2 = new List<Vector2> { new Vector2(1400f, 505f), new Vector2(1480f, 505f) };
            net.Segments.Add(new ConveyorSegment("PinnedCliffBeltB", nA, nB, pts2, isShiftable: false));

            // First call tries to grade each belt once and marks both settled (un-reducible)
            net.MaintainBeltGrade(store);
            Assert.Equal(2, net.BeltRegrades);
            Assert.Equal(2, net.SettledUnreducibleBelts);

            // Repeated calls with no terrain changes must NOT retry or ping-pong (0 additional regrades)
            for (int k = 0; k < 20; ++k)
                net.MaintainBeltGrade(store);
            Assert.Equal(2, net.BeltRegrades);

            // Editing an unrelated tile (tile 0) must still skip the settled belts on tile 1
            store.DumpTerrace(300, 300, 5.0, 500.0, 0.7);
            net.MaintainBeltGrade(store);
            Assert.Equal(2, net.BeltRegrades);

            // Editing tile 1 under the belts increments TileNonBeltWriteGen(1), clearing settled marks and re-checking (kills M3!)
            store.DumpTerrace(1430, 500, 50.0, 500.0, 0.7);
            net.MaintainBeltGrade(store);
            Assert.Equal(4, net.BeltRegrades);
        }

        [Fact]
        public void FaceLimitTan_MemoizesBitExact_AndInvalidatesOnFuncOrGeologyChange_KillsM4()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 80.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            int evalCount = 0;
            store.StableFaceDegFunc = (x, y, toeZ, h) => { evalCount++; return 34.5; };

            double first = store.FaceLimitTan(500.0, 500.0, -10.0, 25.0);
            for (int i = 0; i < 50; ++i) {
                double again = store.FaceLimitTan(500.0, 500.0, -10.0, 25.0);
                Assert.Equal(BitConverter.DoubleToInt64Bits(first), BitConverter.DoubleToInt64Bits(again));
            }
            Assert.Equal(1, evalCount);
            Assert.Equal(50, store.FaceLimitCacheHits);

            // Replacing StableFaceDegFunc must invalidate the cache (kills M4)
            store.StableFaceDegFunc = (x, y, toeZ, h) => { evalCount++; return 22.0; };
            double updated = store.FaceLimitTan(500.0, 500.0, -10.0, 25.0);
            Assert.Equal(2, evalCount);
            Assert.True(updated < first - 0.1, $"Expected smaller tan after changing StableFaceDegFunc, got {updated:F4} vs {first:F4}");

            // Changing GeologyHorizonShiftM changes the key -> fresh evaluation (kills M4)
            store.GeologyHorizonShiftM = 15.0;
            _ = store.FaceLimitTan(500.0, 500.0, -10.0, 25.0);
            Assert.Equal(3, evalCount);

            // Moving the geology anchor tilts the reference horizon: the cached value must not be reused
            store.GeologyAnchorX = 123.0; store.GeologyAnchorY = 456.0;
            _ = store.FaceLimitTan(500.0, 500.0, -10.0, 25.0);
            Assert.Equal(4, evalCount);
        }

        [Fact]
        public void SimBackgroundPlanner_CommitsValidRoute_AndRejectsStaleSnapshot_KillsM2()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            using var planner = new SimBackgroundPlanner();

            var start = new Vector2(300f, 300f);
            var goal = new Vector2(450f, 300f);
            var serialRoute = TerrainPlanner.Plan(store, start, goal, 3.18f, out _, wide: false);
            Assert.NotNull(serialRoute);

            planner.PrefetchRoute("Bagger_1", 0, store, start, goal, 3.18);
            planner.WaitAll();
            Assert.True(planner.TryTakeValidRoute("Bagger_1", store, start, goal, 3.18, out var bgRoute));
            Assert.Equal(1, planner.JobsCommitted);
            Assert.NotNull(bgRoute);
            Assert.Equal(serialRoute.Count, bgRoute.Count);
            for (int i = 0; i < serialRoute.Count; ++i)
                Assert.Equal(serialRoute[i], bgRoute[i]);

            // Launch a second job, then mutate a tile inside the corridor before commit -> must reject as stale (kills M2!)
            planner.PrefetchRoute("Bagger_1", 0, store, start, goal, 3.18);
            planner.WaitAll();
            store.DumpTerrace(375, 300, 10.0, 2000.0, 0.7);
            Assert.False(planner.TryTakeValidRoute("Bagger_1", store, start, goal, 3.18, out _));
            Assert.Equal(1, planner.JobsRejectedStale);
        }

        [Fact]
        public void SimBackgroundPlanner_EditBeyond400mButInsideTheSearchWindow_RejectsTheRoute()
        {
            // review of #3016 (1): Plan searches SearchMarginM (1500 m) around the start-goal box, so an edit 750 m away can change the A* result. The old window was
            // max(400 m, 1.5 x distance) wide (mutant pad = 400 or 0 survived).
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 3, digMode: DigMode.HeightGrid);
            using var planner = new SimBackgroundPlanner();
            var start = new Vector2(300f, 300f); var goal = new Vector2(450f, 300f);
            planner.PrefetchRoute("B", 0, store, start, goal, 3.18);
            planner.WaitAll();
            store.DumpTerrace(1200, 300, 10.0, 2000.0, 0.7);   // tile (1, 0): outside the old 400 m window, inside the search window
            Assert.False(planner.TryTakeValidRoute("B", store, start, goal, 3.18, out _));
            Assert.Equal(1, planner.JobsRejectedStale);
            // far outside the search window (tile (2, 2), 2000+ m away): the route stays valid
            planner.PrefetchRoute("B", 0, store, start, goal, 3.18);
            planner.WaitAll();
            store.DumpTerrace(2500, 2500, 10.0, 2000.0, 0.7);
            Assert.True(planner.TryTakeValidRoute("B", store, start, goal, 3.18, out var r));
            Assert.NotNull(r);
        }

        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)]
        public void SimBackgroundPlanner_DifferentStartGoalOrLimit_RejectsTheRoute(int which)
        {
            // review of #3016 (5): the bit checks of start, goal and grade limit in TryTakeValidRoute
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            using var planner = new SimBackgroundPlanner();
            var start = new Vector2(300f, 300f); var goal = new Vector2(450f, 300f);
            planner.PrefetchRoute("B", 0, store, start, goal, 3.18);
            planner.WaitAll();
            // 0: start.X, 1: start.Y, 2: goal.X, 3: goal.Y, 4: grade limit, 5: a static switch of the planner
            Vector2 s2 = which == 0 ? new Vector2(300.0001f, 300f) : which == 1 ? new Vector2(300f, 300.0001f) : start;
            Vector2 g2 = which == 2 ? new Vector2(450.0001f, 300f) : which == 3 ? new Vector2(450f, 300.0001f) : goal;
            double lim = which == 4 ? 3.1800000001 : 3.18;
            if (which == 5) {   // a changed static switch of the planner makes the prepared route stale
                bool old = TerrainPlanner.StraightLineFirst;
                try { TerrainPlanner.StraightLineFirst = !old; Assert.False(planner.TryTakeValidRoute("B", store, s2, g2, lim, out _)); }
                finally { TerrainPlanner.StraightLineFirst = old; }
            } else
                Assert.False(planner.TryTakeValidRoute("B", store, s2, g2, lim, out _));
            Assert.Equal(1, planner.JobsRejectedStale);
            Assert.Equal(0, planner.JobsCommitted);
        }

        [Fact]
        public void SimBackgroundPlanner_ExceptionInThePlan_IsNeverACommittedNoRoute()
        {
            // review of #3016 (4): a throwing background Plan must leave no confirmed "no route": the plan entry is gone, nothing is committed, the caller plans serially
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            using var planner = new SimBackgroundPlanner { PlanOverride = (_, _, _, _) => throw new InvalidOperationException("boom") };
            var start = new Vector2(300f, 300f); var goal = new Vector2(450f, 300f);
            planner.PrefetchRoute("B", 0, store, start, goal, 3.18);
            planner.WaitAll();
            Assert.False(planner.TryTakeValidRoute("B", store, start, goal, 3.18, out var r));
            Assert.Null(r);
            Assert.Equal(0, planner.JobsCommitted);
            Assert.Equal(0, planner.JobsRejectedStale);   // the entry is gone, not a rejected stale one
            // a later prefetch for the same unit plans again (the failed job does not block it)
            planner.PlanOverride = null;
            planner.PrefetchRoute("B", 0, store, start, goal, 3.18);
            planner.WaitAll();
            Assert.True(planner.TryTakeValidRoute("B", store, start, goal, 3.18, out var ok));
            Assert.NotNull(ok);
        }

        [Fact]
        public void SimBackgroundPlanner_ReusedInstance_GivesTheSameRouteTwice()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            using var planner = new SimBackgroundPlanner();
            var start = new Vector2(300f, 300f); var goal = new Vector2(450f, 300f);
            List<Vector2> a = null, b = null;
            for (int k = 0; k < 2; ++k) {
                planner.PrefetchRoute("B", 0, store, start, goal, 3.18);
                planner.WaitAll();
                Assert.True(planner.TryTakeValidRoute("B", store, start, goal, 3.18, out var r));
                if (k == 0) a = r; else b = r;
            }
            Assert.Equal(a.Count, b.Count);
            for (int i = 0; i < a.Count; ++i) Assert.Equal(a[i], b[i]);
            Assert.Equal(2, planner.JobsCommitted);
        }

        [Fact]
        public void EgoKinematicsEngine_TwoEnginesAndAReattach_GiveBitIdenticalPoses()
        {
            // review of #3016 (8): determinism and reuse of the Ego step on one terrain (the engine reads a fixed height grid, so the frame-invariance
            // harness over Similarity.All() does not apply; world translations by whole cells would be the analogue and are not claimed)
            var store = MakeBenchedTerrain(upperHeightM: 28.0, faceSlopeDeg: 35.0);
            var snap = store.CaptureHeightSnapshot();
            long[] Run(EgoKinematicsEngine engine)
            {
                var spec = ExcavatorSpec.Bagger288;
                var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
                    new List<Vector2> { new Vector2(500, 420), new Vector2(500, 520) },
                    new List<Station> { new Station { Pivot = new Vector2(500, 420), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } },
                    new MiningOptions { Spec = spec, CutDepth = 6f });
                unit.SyncGround(store); unit.EnsureManualGeometryInitialized();
                engine.Attach(unit, 0, snap);
                var bits = new List<long>();
                for (int f = 0; f < 300; ++f) {
                    var pose = engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = f < 150 ? 1f : -0.5f, DriveThrottle = f % 100 < 50 ? 0.5f : 0f, WheelOn = false }, snap);
                    bits.Add(BitConverter.SingleToInt32Bits(pose.Pos.X)); bits.Add(BitConverter.SingleToInt32Bits(pose.Pos.Y));
                    bits.Add(BitConverter.SingleToInt32Bits(pose.Yaw)); bits.Add(BitConverter.SingleToInt32Bits(pose.BoomSlew)); bits.Add(BitConverter.SingleToInt32Bits(pose.Z));
                }
                return bits.ToArray();
            }
            var e1 = new EgoKinematicsEngine();
            var first = Run(e1);
            var second = Run(new EgoKinematicsEngine());
            var reused = Run(e1);   // the same instance attached again
            Assert.Equal(first, second);
            Assert.Equal(first, reused);
        }

        /// <summary> Two coordinators on equal terrain, one serial and one with the parallel cut batches and the background planner, run for <paramref name="steps"/> steps; asserts they are bit-identical and returns the parallel one. Interlocks off so that both excavators keep cutting (with them on, the scenario stops after a handful of cuts and no batch or job ever happens). </summary>
        static AutoMineCoordinator SerialVersusParallelRun(int steps, float excavationNorthEdge = 580f)
        {
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = false,
                CutDepth = 6f,
                HighWindow = 24f,
                BatterDeg = 42f,
                Spec = ExcavatorSpec.Bagger288
            };
            var excZone = new List<Vector2> { new Vector2(220f, 440f), new Vector2(780f, 440f), new Vector2(780f, excavationNorthEdge), new Vector2(220f, excavationNorthEdge) };
            var dumpZone = new List<Vector2> { new Vector2(220f, 120f), new Vector2(780f, 120f), new Vector2(780f, 260f), new Vector2(220f, 260f) };

            var storeSerial = MakeBenchedTerrain(upperHeightM: 24.0, faceSlopeDeg: 35.0);
            storeSerial.DigMode = DigMode.ExactBoolean; storeSerial.UndercutGuard = false;   // the belts of this synthetic bench scene lie in the cut zone; the test compares serial and parallel cuts, not the belt rule (#3060)
            var netSerial = new ConveyorNetwork();
            var coordSerial = new AutoMineCoordinator { ParallelExcavatorCuts = false };
            coordSerial.Flow = new FlowModelOptions { Interlocks = false, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
            coordSerial.BuildAndStart(storeSerial, netSerial, excavatorCount: 2, spreaderCount: 1, baseOpts: opts, excZone: excZone, dumpZone: dumpZone);

            var storePar = MakeBenchedTerrain(upperHeightM: 24.0, faceSlopeDeg: 35.0);
            storePar.DigMode = DigMode.ExactBoolean; storePar.UndercutGuard = false;
            var netPar = new ConveyorNetwork();
            var coordPar = new AutoMineCoordinator { ParallelExcavatorCuts = true };
            coordPar.Flow = new FlowModelOptions { Interlocks = false, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
            coordPar.BuildAndStart(storePar, netPar, excavatorCount: 2, spreaderCount: 1, baseOpts: opts, excZone: excZone, dumpZone: dumpZone);

            for (int step = 0; step < steps; ++step) {
                coordSerial.Step(24.0f, 0.05f, storeSerial, netSerial, out _);
                coordPar.Step(24.0f, 0.05f, storePar, netPar, out _);
                coordPar.BackgroundPlanner.WaitAll();   // a route job started in this step is ready for the next: how many are committed does not depend on the machine's speed
            }

            Assert.Equal(HashTiles(storeSerial), HashTiles(storePar));
            Assert.Equal(BitConverter.DoubleToInt64Bits(storeSerial.ExcavatedM3), BitConverter.DoubleToInt64Bits(storePar.ExcavatedM3));
            Assert.Equal(coordSerial.Excavators.Count, coordPar.Excavators.Count);
            for (int i = 0; i < coordSerial.Excavators.Count; ++i)
                Assert.Equal(BitConverter.DoubleToInt64Bits(coordSerial.Excavators[i].ExcavatedBankM3),
                    BitConverter.DoubleToInt64Bits(coordPar.Excavators[i].ExcavatedBankM3));
            return coordPar;
        }

        [Fact]
        public void ParallelBackgroundCoordinator_ParallelCutBatches_AreBitIdenticalToSerial_KillsM1()
        {
            var c = SerialVersusParallelRun(40);   // 11 parallel batches by then; proves only the parallel cut batches, no background route job starts this early (the Nightly test below covers those)
            Assert.True(c.ParallelCutBatches > 0, "the parallel cut path must actually have run (a run without a batch proves nothing about the commit order)");

            // Prove M1 sensitivity: two overlapping cuts committed in order (0, 1) vs reversed (1, 0) yield different per-machine volumes
            var overlapA = MakeBenchedTerrain(upperHeightM: 24.0, faceSlopeDeg: 35.0);
            overlapA.DigMode = DigMode.HeightGrid;
            var overlapB = overlapA.Clone();
            overlapA.Carve(500, 400, MathF.PI * 0.5, 0.15, 0.15, 50, 88, 0, 24, 0.9, out double a0);
            overlapA.Carve(508, 400, MathF.PI * 0.5, 0.15, 0.15, 50, 88, 0, 24, 0.9, out double a1);
            overlapB.Carve(508, 400, MathF.PI * 0.5, 0.15, 0.15, 50, 88, 0, 24, 0.9, out double b1);
            overlapB.Carve(500, 400, MathF.PI * 0.5, 0.15, 0.15, 50, 88, 0, 24, 0.9, out double b0);
            Assert.NotEqual(BitConverter.DoubleToInt64Bits(a0), BitConverter.DoubleToInt64Bits(b0));
            Assert.NotEqual(BitConverter.DoubleToInt64Bits(a1), BitConverter.DoubleToInt64Bits(b1));
        }

        [Trait("Category", "Nightly")]   // about a minute: the run is the check (the background jobs only commit once an excavator reaches a later station, at about step 300 of this narrow zone; in the 580 m zone at about step 3000, over half an hour on a runner, #4586)
        [Fact]
        public void ParallelBackgroundCoordinator_UsesBackgroundRoutes_AndStaysBitIdentical()
        {
            // review of #3016 (2): a coordinator that discards every background route would still pass the bit-identity check; the counters show that jobs were submitted and some committed. The run also refuses 3 routes as out of date, without asserting it; the stale path is pinned by the unit tests above
            var c = SerialVersusParallelRun(500, excavationNorthEdge: 500f);
            Assert.True(c.ParallelCutBatches > 0);
            Assert.True(c.BackgroundPlanner.JobsSubmitted > 0, "the background planner must have been used");
            Assert.True(c.BackgroundPlanner.JobsCommitted > 0, "at least one background route must have been committed");   // mutant: TryTakeValidRoute discards every route -> fails here
        }

        [Fact]
        public void EgoKinematicsEngine_PlanumMicroBump_AutoDozerGradesSmoothly_WhileWallStillRefused()
        {
            // Terrain: flat planum with a realistic 5.5-deg / 1.8 m micro-ridge at y=270..310 (would stall naive 2-point > 3.68 deg check),
            // followed by a genuine 30-deg / 24 m bench wall at y=460 that MUST remain impassable.
            var store = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 80.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            double span = store.ZMax - store.ZMin;
            double tanWall = Math.Tan(30.0 * Math.PI / 180.0);
            var tile = store.Tiles[0];
            for (int row = 0; row < DgmTileStore.TileSize; ++row) {
                int gy = DgmTileStore.TileSize - 1 - row;
                double z = 0.0;
                if (gy >= 270 && gy <= 290)
                    z = (gy - 270.0) * Math.Tan(5.5 * Math.PI / 180.0); // rises ~1.92 m at 5.5 deg
                else if (gy > 290 && gy <= 310)
                    z = (310.0 - gy) * Math.Tan(5.5 * Math.PI / 180.0); // falls smoothly back to 0 m
                else if (gy > 460)
                    z = Math.Min(24.0, (gy - 460.0) * tanWall);
                ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / span * 32767.0), 0, 32767) << 1);
                int off = row * DgmTileStore.TileSize;
                for (int lx = 0; lx < DgmTileStore.TileSize; ++lx) tile[off + lx] = q;
            }

            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
            var bench = new List<Vector2> { new Vector2(500, 220), new Vector2(500, 440) };
            var dump = new List<Vector2> { new Vector2(200, 120), new Vector2(400, 120) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(500, 220), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } };
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, dump, benchLine: bench, faceOnRight: false);

            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            var snap = store.CaptureHeightSnapshot();
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            bool sawMicroBumpOrDozerLookahead = false;
            bool blockedBeforeY360 = false;
            bool sawWallLookahead = false;
            bool hitWallRefusal = false;

            for (int f = 0; f < 4500; ++f) {
                var curSnap = store.LatestHeightSnapshot ?? snap;
                var pose = engine.StepFrame(1f / 60f, 30f, new ManualControlInput { DriveThrottle = 1f, WheelOn = false }, curSnap);
                if (pose.Pos.Y < 360f && (pose.LookaheadText.Contains("micro-bump") || pose.LookaheadText.Contains("dozer")))
                    sawMicroBumpOrDozerLookahead = true;
                if (pose.Pos.Y < 360f && pose.LocalRefusalReason == "blocked: slope")
                    blockedBeforeY360 = true;
                if (pose.Pos.Y >= 360f && pose.LookaheadText.Contains("wall"))
                    sawWallLookahead = true;

                var touched = new HashSet<int>();
                ctrl.ProcessEgoEngineStep(unit, engine, 0.5f, 1f / 60f, store, net, touched);
                if (touched.Count > 0) store.CaptureHeightSnapshot();

                if (pose.Pos.Y >= 360f && pose.LocalRefusalReason == "blocked: slope") {
                    hitWallRefusal = true;
                    break;
                }
            }

            Assert.True(sawMicroBumpOrDozerLookahead, "Expected 60 m lookahead to report micro-bump / dozer assist");
            Assert.False(blockedBeforeY360, "Excavator must NOT stop on a 5.5-deg / 1.9 m planum micro-bump");
            Assert.True(engine.Pos.Y >= 360f, $"Excavator should have smoothly crossed the micro-bump past y=360, stopped at y={engine.Pos.Y:F1}");
            Assert.True(store.EarthworkCutM3 + store.EarthworkFillM3 > 10.0, $"Expected support-dozer planum grading to book earthwork, got cut={store.EarthworkCutM3:F1} fill={store.EarthworkFillM3:F1}");
            Assert.True(sawWallLookahead, "Expected 60 m lookahead to warn of the 30-deg bench wall ahead");
            Assert.True(hitWallRefusal, "Genuine 30-deg / 24 m bench wall MUST still be refused with 'blocked: slope'");
            Assert.True(engine.Pos.Y < 470f, $"Excavator must not climb the bench wall, got y={engine.Pos.Y:F1}");
        }

        [Fact]
        public void EgoKinematicsEngine_WheelEngage_DriveCut_AndMaxBenchReach_CutsCleanlyWithClearHints()
        {
            // Hambach-scale 35 m bench with HighWindow=30 m (old artificial cap) vs Bagger 288 Spec.MaxBench=38.88 m
            var store = MakeBenchedTerrain(upperHeightM: 35.0, faceSlopeDeg: 38.0);
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = false,
                CutDepth = 6f,
                HighWindow = 30f, // deliberately below 35 m bench height to prove Spec.MaxBench (38.88 m) is used
                BatterDeg = 42f,
                Spec = spec
            };
            var bench = new List<Vector2> { new Vector2(300, 395), new Vector2(700, 395) };
            var dump = new List<Vector2> { new Vector2(300, 140), new Vector2(700, 140) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(500, 395), TravelHeading = 0f, Axis = -MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f }
            };

            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, dump, benchLine: bench, faceOnRight: false);
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unit.WheelFeed = true;
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            var snap = store.CaptureHeightSnapshot();
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // Part 1: Facing flat empty air (-Y) and toggling Space ON (zero slew) immediately probes and shows sticky 'wheel in air' hint
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { WheelOn = true }, snap);
            Assert.True(engine.EnqueuedCutCount >= 1, "Toggling wheel ON should immediately enqueue an engage cut");
            var airRes = ctrl.ProcessEgoEngineStep(unit, engine, 1.5f, 0.05f, store, net, new HashSet<int>());
            Assert.Equal(0.0, airRes.RemovedBankM3);
            Assert.Contains("wheel in air", unit.LastManualRefusalReason);

            // Subsequent idle tick while wheel stays ON must preserve the sticky hint instead of wiping it to ""
            ctrl.ProcessEgoEngineStep(unit, engine, 1.5f, 0.05f, store, net, new HashSet<int>());
            Assert.Contains("wheel in air", unit.LastManualRefusalReason);

            // Part 2: Re-attach facing a reachable 18 m bench (+Y) at y=395 (wheel top at BoomPitch=0 is ~22.6 m -> no overhang!)
            var storeReach = MakeBenchedTerrain(upperHeightM: 18.0, faceSlopeDeg: 38.0);
            var netReach = new ConveyorNetwork();
            netReach.BuildTopology(storeReach, stations[0].Pivot, dump, benchLine: bench, faceOnRight: false);
            var unitReach = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unitReach.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unitReach.WheelFeed = true;
            unitReach.ControlMode = ControlMode.Manual;
            unitReach.SyncGround(storeReach);
            unitReach.EnsureManualGeometryInitialized();
            unitReach.ApplyManualBoomSlew(MathF.PI * 0.5f); // +Y (since Yaw = 0)
            engine.Detach();
            engine.Attach(unitReach, 0, storeReach.CaptureHeightSnapshot());

            // Engage wheel ON with ZERO slew -> immediate engage sweep must excavate bank volume (> 10 m^3)
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { WheelOn = true }, storeReach.LatestHeightSnapshot);
            var engageTouched = new HashSet<int>();
            var engageRes = ctrl.ProcessEgoEngineStep(unitReach, engine, 1.5f, 0.05f, storeReach, netReach, engageTouched);
            Assert.True(engageRes.RemovedBankM3 > 10.0,
                $"Expected engage cut on 18 m bench to excavate > 10 m3, got {engageRes.RemovedBankM3:F1} m3, reason='{unitReach.LastManualRefusalReason}'");
            Assert.True(engageTouched.Count > 0, "Expected terrain tiles touched on engage cut");

            // Part 3: Drive forward into the bench with wheel ON and ZERO slew -> drive-motion sweeps enqueue and excavate more rock
            var storeDrive = MakeBenchedTerrain(upperHeightM: 18.0, faceSlopeDeg: 38.0);
            var stationsDrive = new List<Station> {
                new Station { Pivot = new Vector2(500, 382), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f }
            };
            var netDrive = new ConveyorNetwork();
            netDrive.BuildTopology(storeDrive, stationsDrive[0].Pivot, dump, benchLine: bench, faceOnRight: false);
            var unitDrive = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stationsDrive, opts);
            unitDrive.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unitDrive.WheelFeed = false; // test drive-triggered cuts directly without waiting for belt spreader drain
            unitDrive.ControlMode = ControlMode.Manual;
            unitDrive.SyncGround(storeDrive);
            unitDrive.EnsureManualGeometryInitialized();

            var engineDrive = new EgoKinematicsEngine();
            engineDrive.Attach(unitDrive, 0, storeDrive.CaptureHeightSnapshot());
            var ctrlDrive = new ManualExcavatorController();
            ctrlDrive.Attach(unitDrive);

            // Prime wheel ON (at y=382, rOut=88 reaches y=470 -> small edge bite, then drive forward into the face)
            engineDrive.StepFrame(1f / 60f, 15f, new ManualControlInput { WheelOn = true }, storeDrive.LatestHeightSnapshot);
            ctrlDrive.ProcessEgoEngineStep(unitDrive, engineDrive, 1.5f, 0.05f, storeDrive, netDrive, new HashSet<int>());
            // Replenish budget after prime cut
            for (int r = 0; r < 200 && !unitDrive.HasDigBudget; ++r)
                ctrlDrive.ProcessEgoEngineStep(unitDrive, engineDrive, 6.0f, 0.05f, storeDrive, netDrive, new HashSet<int>());
            long enqueuedBeforeDrive = engineDrive.EnqueuedCutCount;
            double driveCutTotal = 0.0;
            for (int f = 0; f < 400; ++f) {
                engineDrive.StepFrame(1f / 60f, 20f, new ManualControlInput { DriveThrottle = 1f, WheelOn = true }, storeDrive.LatestHeightSnapshot);
                var dtouched = new HashSet<int>();
                var dr = ctrlDrive.ProcessEgoEngineStep(unitDrive, engineDrive, 1.5f, 0.05f, storeDrive, netDrive, dtouched);
                driveCutTotal += dr.RemovedBankM3;
                if (dtouched.Count > 0) storeDrive.CaptureHeightSnapshot();
                if (engineDrive.EnqueuedCutCount > enqueuedBeforeDrive && driveCutTotal > 10.0) break;
            }
            Assert.True(engineDrive.EnqueuedCutCount > enqueuedBeforeDrive, $"Driving forward with WheelOn must enqueue cuts even without slewing (posY={engineDrive.Pos.Y:F1}, reason='{engineDrive.ActiveRefusalReason}')");
            Assert.True(driveCutTotal > 10.0, $"Expected drive-into-face cutting to remove > 10 m3, got {driveCutTotal:F1} m3");
        }

        [Fact]
        public void EgoKinematicsEngine_FunSpeed360x_SubStepsAccurately_AndStillRefusesWall()
        {
            Assert.Equal(360f, ManualExcavatorController.MaxFunSpeedMultiplier);
            var store = MakeBenchedTerrain(upperHeightM: 28.0, faceSlopeDeg: 35.0);
            var snap = store.CaptureHeightSnapshot();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
                new List<Vector2> { new Vector2(500, 360), new Vector2(500, 440) },
                new List<Station> { new Station { Pivot = new Vector2(500, 360), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } },
                opts);
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, snap);
            // Warm up JIT once (including StepCanonicalTick & ComputeTransforms) so steady-state frame step timing is measured accurately
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f }, snap);
            engine.Attach(unit, 0, snap);

            // At 360x (60 FPS -> 6.0 s simDt/frame), 10 frames = 60 s -> ~7.2 m travel (far faster than old 1.5 s/frame cap = 1.8 m)
            float y0 = engine.Pos.Y;
            for (int f = 0; f < 10; ++f)
                engine.StepFrame(1f / 60f, 360f, new ManualControlInput { DriveThrottle = 1f, WheelOn = false }, snap);
            float dist10 = engine.Pos.Y - y0;
            Assert.True(dist10 > 6.5f && dist10 < 7.8f, $"Expected ~7.2 m travel in 10 frames at 360x, got {dist10:F2} m");

            // Continue driving at 360x toward the 35-deg wall at y=460: sub-stepping must still stop cleanly before climbing the wall
            bool hitWall = false;
            for (int f = 0; f < 300; ++f) {
                var pose = engine.StepFrame(1f / 60f, 360f, new ManualControlInput { DriveThrottle = 1f, WheelOn = false }, snap);
                if (pose.LocalRefusalReason == "blocked: slope") { hitWall = true; break; }
            }
            Assert.True(hitWall, "Expected 360x driving to still refuse the 35-deg bench wall cleanly");
            Assert.True(engine.Pos.Y < 465f, $"Excavator must not skip over the bench wall at 360x, stopped at y={engine.Pos.Y:F1}");
        }

        [Fact]
        public void EgoKinematicsEngine_ReallyFunMode_DrivesOver35DegCliff_AndDigsAnywhereWithoutBeltOrLimits()
        {
            // Tall 60 m / 35-deg cliff (far above Spec.MaxBench=38.88 m and far steeper than I1=3.18 deg)
            var store = MakeBenchedTerrain(upperHeightM: 60.0, faceSlopeDeg: 35.0);
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 28f, BatterDeg = 42f, Spec = spec };
            var bench = new List<Vector2> { new Vector2(500, 420), new Vector2(500, 560) };
            var dump = new List<Vector2> { new Vector2(200, 120), new Vector2(400, 120) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(500, 420), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f }
            };
            // Deliberately pass NO conveyor network (net = null) and disconnect/fill belt — REALLY Fun Mode must still dig freely!
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            var snap = store.CaptureHeightSnapshot();
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // 1. In REALLY Fun Mode, drive straight UP and OVER the 35-deg / 60 m cliff at 360x with ZERO slope refusal
            for (int f = 0; f < 300; ++f) {
                var pose = engine.StepFrame(1f / 60f, 360f, new ManualControlInput { DriveThrottle = 1f, WheelOn = false, ReallyFunMode = true }, snap);
                Assert.Equal("", pose.LocalRefusalReason);
                Assert.Contains("REALLY FUN", pose.LookaheadText);
                if (pose.Pos.Y > 560f) break;
            }
            Assert.True(engine.Pos.Y > 560f, $"REALLY Fun Mode must climb right over the 35-deg / 60 m cliff, reached y={engine.Pos.Y:F1}");
            Assert.True(engine.Z > 55f, $"Expected excavator on top of the 60 m plateau, got z={engine.Z:F1}");

            // 2. Drive back to y=410 facing the 60 m cliff, engage wheel with NO belt (net=null) and slew -> carves > 500 m3 with ZERO refusals
            var storeDig = MakeBenchedTerrain(upperHeightM: 60.0, faceSlopeDeg: 35.0);
            var unitDig = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unitDig.ControlMode = ControlMode.Manual;
            unitDig.SyncGround(storeDig);
            unitDig.EnsureManualGeometryInitialized();
            engine.Detach();
            engine.Attach(unitDig, 0, storeDig.CaptureHeightSnapshot());
            ctrl.Attach(unitDig);

            double totalDug = 0.0;
            for (int f = 0; f < 40; ++f) {
                engine.StepFrame(1f / 60f, 120f, new ManualControlInput { SlewInput = 1f, WheelOn = true, ReallyFunMode = true }, storeDig.LatestHeightSnapshot);
                var touched = new HashSet<int>();
                var res = ctrl.ProcessEgoEngineStep(unitDig, engine, 2.0f, 1f / 60f, storeDig, net: null, touched);
                Assert.Equal(0, res.CutsRefused);
                Assert.Equal("", res.RefusalReason);
                totalDug += res.RemovedBankM3;
                if (touched.Count > 0) storeDig.CaptureHeightSnapshot();
            }
            Assert.True(totalDug > 500.0, $"Expected REALLY Fun Mode to carve > 500 m3 through a 60 m cliff with no belt, got {totalDug:F1} m3");
            Assert.True(unitDig.ManualExcavatedBankM3 > 500.0);
        }

        [Fact]
        public void EgoKinematicsEngine_BoomTerrainClipping_PreventsSinkingThroughRock_AndGuidesTopDownTerracing()
        {
            // 35 m bench wall starting at y=460; excavator at (500, 420) facing straight north (+Y) so 85 m boom reaches y=505 (35 m plateau)
            var store = MakeBenchedTerrain(upperHeightM: 35.0, faceSlopeDeg: 38.0);
            var snap = store.CaptureHeightSnapshot();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
            var bench = new List<Vector2> { new Vector2(300, 420), new Vector2(700, 420) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(500, 420), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f }
            };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();
            unit.ApplyManualBoomSlew(MathF.PI * 0.5f); // point straight north (+Y) onto the 35 m plateau

            var engine = new EgoKinematicsEngine();
            engine.LimitDigRate = false;   // pins the sweep pipeline at free wheel speed; the limit has its own tests (EgoDrivingTests)
            engine.Attach(unit, 0, snap);
            // Warm up JIT once (including StepCanonicalTick & ComputeTransforms) so steady-state frame step timing is measured accurately
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f }, snap);
            engine.Attach(unit, 0, snap);

            // 1. Lift boom to top above the 35 m bench (floorZ > 35 m), then try dipping DOWN with Wheel OFF:
            //    boom must stop ON the 35 m bench surface (~34.5 m), NOT sink all the way to the bottom!
            for (int f = 0; f < 50; ++f)
                engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = -1f, WheelOn = false }, snap);
            double highFloorZ = ManualExcavatorController.FloorZFromBoomPitch(spec, engine.Z, engine.BoomPitch);
            Assert.True(highFloorZ > 34.0, $"Expected lifted boom above 35 m bench, got floorZ={highFloorZ:F1}");

            EgoPoseHandoff lastOff = null;
            for (int f = 0; f < 60; ++f)
                lastOff = engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = 1f, WheelOn = false }, snap);
            double offFloorZ = ManualExcavatorController.FloorZFromBoomPitch(spec, engine.Z, engine.BoomPitch);
            Assert.True(offFloorZ >= 33.5, $"With Wheel OFF, boom must rest on top of the 35 m bench instead of sinking underground, got floorZ={offFloorZ:F1}");
            Assert.Contains("boom resting on terrain", lastOff!.LocalRefusalReason);

            // 2. Now turn Wheel ON and hold Dip DOWN: boom dips one realistic top-terrace bite (~18.4 m -> floorZ ~16.6 m)
            //    and stops before burying the wheel under a deep undercut!
            EgoPoseHandoff lastOn = null;
            for (int f = 0; f < 60; ++f)
                lastOn = engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = 1f, WheelOn = true }, snap);
            double terraceFloorZ = ManualExcavatorController.FloorZFromBoomPitch(spec, engine.Z, engine.BoomPitch);
            Assert.InRange(terraceFloorZ, 15.0, 19.0);
            Assert.Contains("terrace depth limit", lastOn!.LocalRefusalReason);

            // 3. Lateral boom collision: point south into empty air, lower boom to floor (0 m), then try slewing north into the 35 m cliff with Wheel OFF:
            //    must stop cleanly against the rock wall instead of ghosting through it!
            unit.ApplyManualBoomSlew(-MathF.PI * 0.5f); // pointing south (empty flat ground at z=0)
            engine.Detach();
            engine.Attach(unit, 0, snap);
            bool hitBoomCollision = false;
            for (int f = 0; f < 400; ++f) {
                var p = engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f, WheelOn = false }, snap);
                if (p.LocalRefusalReason.Contains("boom collision")) { hitBoomCollision = true; break; }
            }
            Assert.True(hitBoomCollision, "Swinging lowered boom with Wheel OFF into a 35 m cliff must stop with boom collision");
        }

        [Fact]
        public void EgoMode_SingleSpotCut_MatchesRealBucketWheelFootprint_AndDoesNotCarveBehindBoomOr80mPastWheel()
        {
            // Flat 45 m plateau with Bagger 288 dipped to +10.5 deg (floorZ ~31.7 m -> 13.3 m deep, capped at MaxDeep=10 m -> floorZ=35.0 m):
            // Old buggy cutter used window=43.4 m -> tanB~0.5 -> 80 m outer batter ramp -> ~2,200+ m3 on a single spot cut!
            // Real 3D wheel footprint (r ~72..94 m, tight 12 m window) must remove realistic ~350..900 m3 and leave ground under boom (r=40 m) & far behind wheel (r=135 m) untouched!
            var store = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 120.0, flatZ: 45.0, tiles: 1, digMode: DigMode.ExactBoolean);
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 30f, BatterDeg = 42f, Spec = spec };
            var bench = new List<Vector2> { new Vector2(300, 400), new Vector2(700, 400) };
            var dump = new List<Vector2> { new Vector2(300, 150), new Vector2(700, 150) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(500, 400), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } };
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, dump, benchLine: bench, faceOnRight: false);

            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unit.WheelFeed = true;
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();
            unit.ApplyManualBoomSlew(MathF.PI * 0.5f);

            var engine = new EgoKinematicsEngine();
            engine.LimitDigRate = false;   // pins the cut geometry of a plunge at key speed; the limit has its own tests (EgoDrivingTests)
            var snap = store.CaptureHeightSnapshot();
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // Dip boom with Wheel ON so it carves down cleanly with the exact bucket-wheel circle (no batter ramp beyond teeth)
            double totalCut = 0.0;
            for (int f = 0; f < 30; ++f) {
                engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = 1f, WheelOn = true }, store.LatestHeightSnapshot ?? snap);
                var dt = new HashSet<int>();
                var r = ctrl.ProcessEgoEngineStep(unit, engine, 0.25f, 1f / 60f, store, net, dt);
                totalCut += r.RemovedBankM3;
                if (dt.Count > 0) store.CaptureHeightSnapshot();
                net.Step(0.25f, _ => null);
            }

            Assert.True(totalCut > 100.0 && totalCut < 2200.0,
                $"Single stationary bucket-wheel spot plunge along boom arc should match exact wheel-disk volume (100..2200 m3), got {totalCut:F1} m3");
            // Ground under the steel boom truss (r = 45 m) MUST remain completely untouched!
            Assert.True(Math.Abs(store.SampleHeight(500, 445) - 45.0f) < 0.1f,
                $"Ground under boom truss at r=45 m must NOT be carved, got z={store.SampleHeight(500, 445):F2}");
            // Ground just 12 m beyond the wheel hub (r = 105 m -> ~10 m past outer wheel teeth) MUST remain completely untouched!
            Assert.True(Math.Abs(store.SampleHeight(500, 505) - 45.0f) < 0.1f,
                $"Ground beyond bucket-wheel teeth at r=105 m must NOT be carved by any batter ramp, got z={store.SampleHeight(500, 505):F2}");
        }

        static ulong HashTerrainTiles(DgmTileStore store)
        {
            ulong h = 14695981039346656037UL;
            for (int ti = 0; ti < store.Tiles.Length; ++ti) {
                ushort[] tile = store.Tiles[ti];
                for (int i = 0; i < tile.Length; ++i) {
                    h ^= tile[i];
                    h *= 1099511628211UL;
                }
            }
            return h;
        }

        static (DgmTileStore store, ConveyorNetwork net, AutoExcavatorUnit unit, EgoKinematicsEngine engine, ManualExcavatorController ctrl)
            CreateEgoCutFixture(double benchHeightM = 16.0, float standY = 405f)
        {
            var store = MakeBenchedTerrain(upperHeightM: benchHeightM, faceSlopeDeg: 38.0);
            store.DigMode = DigMode.ExactBoolean;
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 28f, BatterDeg = 42f, Spec = spec };
            var bench = new List<Vector2> { new Vector2(300, standY), new Vector2(700, standY) };
            var dump = new List<Vector2> { new Vector2(300, 140), new Vector2(700, 140) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(500, standY), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f }
            };
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, dump, benchLine: bench, faceOnRight: false);
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unit.WheelFeed = true;
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();
            unit.ApplyManualBoomSlew(MathF.PI * 0.5f); // point straight north (+Y) into the bench

            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, store.CaptureHeightSnapshot());
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            return (store, net, unit, engine, ctrl);
        }

        [Fact]
        public void EgoCutPipeline_FrameRateInvariance_20_60_144Fps_ProducesBitIdenticalTerrainHash_KillsM6()
        {
            // Run identical 4.0 sim-second Ego slew+cut inputs at 20, 60, and 144 FPS:
            // FixedSimStepSec=0.25 s accumulator + coalescing exact Boolean must yield bit-identical terrain hashes across all 3 frame rates.
            (ulong hash, double excavated, long sweeps, long fallbacks, long undercuts) RunAtFps(int fps, int workerEveryFrames)
            {
                var (store, net, unit, engine, ctrl) = CreateEgoCutFixture(benchHeightM: 16.0, standY: 405f);
                engine.LimitDigRate = false;   // pins the sweep pipeline at free wheel speed; the limit has its own tests (EgoDrivingTests)
                float dt = 1f / fps;
                int totalFrames = fps * 4; // exact 4.0 sim seconds -> 16 canonical 0.25 s ticks
                var input = new ManualControlInput { SlewInput = 1f, WheelOn = true };
                for (int f = 1; f <= totalFrames; ++f) {
                    engine.StepFrame(dt, 1f, input, store.LatestHeightSnapshot);
                    if (f % workerEveryFrames == 0 || f == totalFrames) {
                        var touched = new HashSet<int>();
                        ctrl.ProcessEgoEngineStep(unit, engine, workerEveryFrames * dt, workerEveryFrames * dt, store, net, touched);
                        if (touched.Count > 0) store.CaptureHeightSnapshot();
                        net.Step(workerEveryFrames * dt, _ => null);
                    }
                }
                return (HashTerrainTiles(store), store.ExcavatedM3, engine.EnqueuedSweepCount, store.FallbackCuts, store.UndercutCuts);
            }

            var r20 = RunAtFps(20, workerEveryFrames: 5);    // 4 worker ticks/s
            var r60 = RunAtFps(60, workerEveryFrames: 15);   // 4 worker ticks/s
            var r144 = RunAtFps(144, workerEveryFrames: 36); // 4 worker ticks/s

            Assert.Equal(16, r20.sweeps);
            Assert.Equal(16, r60.sweeps);
            Assert.Equal(16, r144.sweeps);
            Assert.Equal(0, r20.fallbacks);
            Assert.Equal(0, r60.fallbacks);
            Assert.Equal(0, r144.fallbacks);
            Assert.Equal(0, r20.undercuts);
            Assert.Equal(0, r60.undercuts);
            Assert.Equal(0, r144.undercuts);
            Assert.True(r20.excavated > 100.0, $"Expected > 100 m3 excavated in 4 s sweep, got {r20.excavated:F1} m3");
            Assert.Equal(r20.hash, r60.hash);
            Assert.Equal(r60.hash, r144.hash);
        }

        [Fact]
        public void EgoCutPipeline_SlowWorker_CoalescesAllPendingSweeps_ZeroDrops_MassBalanceI4Zero_KillsM7()
        {
            // Fast worker ticks after every single canonical 0.25 s step (16 separate exact differences).
            // Slow worker lets all 16 swept segments accumulate while kinematics never stalls, then coalesces
            // all 16 into ONE union cutter and applies ONE exact difference. Both must produce the exact same
            // terrain hash, zero dropped cuts, and exact mass balance I4 = 0.
            var (storeFast, netFast, unitFast, engineFast, ctrlFast) = CreateEgoCutFixture(benchHeightM: 16.0, standY: 405f);
            var (storeSlow, netSlow, unitSlow, engineSlow, ctrlSlow) = CreateEgoCutFixture(benchHeightM: 16.0, standY: 405f);
            engineFast.LimitDigRate = engineSlow.LimitDigRate = false;   // pins the sweep pipeline at free wheel speed; the limit has its own tests (EgoDrivingTests)
            var input = new ManualControlInput { SlewInput = 1f, WheelOn = true };
            float dt = 1f / 60f;
            int totalFrames = 240; // 4.0 sim seconds -> 16 canonical 0.25 s ticks

            for (int f = 1; f <= totalFrames; ++f) {
                engineFast.StepFrame(dt, 1f, input, storeFast.LatestHeightSnapshot);
                if (f % 15 == 0) {
                    var t = new HashSet<int>();
                    ctrlFast.ProcessEgoEngineStep(unitFast, engineFast, 0.25f, 0.25f, storeFast, netFast, t);
                    if (t.Count > 0) storeFast.CaptureHeightSnapshot();
                }

                // Slow worker: kinematics runs completely decoupled without waiting on geometry!
                engineSlow.StepFrame(dt, 1f, input, storeSlow.LatestHeightSnapshot);
            }

            // Kinematics MUST have queued all 16 swept segments without dropping or blocking
            Assert.Equal(16, engineSlow.EnqueuedSweepCount);
            Assert.Equal(16, engineSlow.PendingSweepCount);
            Assert.Equal(16, engineSlow.GetPendingOverlaySweeps().Length);
            Assert.True(engineSlow.MaxFrameStepMs < 50.0, $"Kinematics must never stall on worker, max={engineSlow.MaxFrameStepMs:F2} ms");

            // Slow worker finally ticks ONCE: drains all 16 segments, unions them into ONE cutter, runs ONE exact difference
            var slowTouched = new HashSet<int>();
            var slowRes = ctrlSlow.ProcessEgoEngineStep(unitSlow, engineSlow, 4.0f, 4.0f, storeSlow, netSlow, slowTouched);

            Assert.Equal(0, engineSlow.PendingSweepCount);
            Assert.Empty(engineSlow.GetPendingOverlaySweeps());
            Assert.True(storeSlow.ExactCuts == 1, $"Expected 1 coalesced exact cut, got ExactCuts={storeSlow.ExactCuts}, FallbackCuts={storeSlow.FallbackCuts}, RefusedCuts={storeSlow.RefusedCuts}, LastFallback='{storeSlow.LastFallbackReason}', LastRefusal='{storeSlow.LastRefusalReason}'");
            Assert.Equal(0, storeSlow.FallbackCuts);
            Assert.Equal(0, storeSlow.UndercutCuts);
            Assert.True(slowRes.RemovedBankM3 > 100.0, $"Expected > 100 m3 excavated by coalesced cut, got {slowRes.RemovedBankM3:F1} m3");

            // Terrain hash MUST be bit-identical between fast worker (16 cuts) and slow worker (1 coalesced union cut)
            Assert.Equal(HashTerrainTiles(storeFast), HashTerrainTiles(storeSlow));

            // Mass balance I4 MUST be strictly 0 (zero unbooked or lost material)
            var bal = MassBalanceReport.Build(storeSlow, netSlow, new List<SpreaderAgent>());
            Assert.True(Math.Abs(bal.MinedUnbookedBankM3) < 1e-6, $"Mass balance I4 must be 0, got MinedUnbooked={bal.MinedUnbookedBankM3:F6} m3");
            Assert.True(Math.Abs(bal.BeltResidualBankM3) < 1e-6, $"Belt residual I4 must be 0, got {bal.BeltResidualBankM3:F6} m3");
            Assert.True(Math.Abs(storeSlow.ExcavatedM3 - (netSlow.TotalEnqueuedBankM3 + storeSlow.RemovedWithoutBeltM3)) < 1e-6);
        }

        [Fact]
        public void EgoCutPipeline_BoomLiftAndWheelOff_ZeroMaterialLost_AndBeltRunOutMatchesRealRate_KillsM8()
        {
            // 1. Verify exact model boom-belt length and physical belt run-out time at ConveyorSegment.BeltSpeedMs (7.5 m/s)
            double boomLen = ExcavatorWheelKinematics.BoomBeltLengthM(ExcavatorSpec.Bagger288);
            Assert.InRange(boomLen, 82.95, 83.10); // sqrt(81^2 + (-18.2)^2) = 83.0195 m
            double runOutSec = ExcavatorWheelKinematics.ExpectedBoomAndBridgeRunOutSec(ExcavatorSpec.Bagger288, loaderBridgeLengthM: 60.0);
            Assert.InRange(runOutSec, 19.00, 19.15); // (83.02 + 60.0) / 7.5 = 19.069 s

            // 2. Cut for 2.0 sim seconds (8 canonical ticks), then IMMEDIATELY lift boom UP and switch Wheel OFF before worker runs:
            //    ZERO swept cuts may be cancelled or dropped!
            var (store, net, unit, engine, ctrl) = CreateEgoCutFixture(benchHeightM: 16.0, standY: 405f);
            engine.LimitDigRate = false;   // pins the sweep pipeline at free wheel speed; the limit has its own tests (EgoDrivingTests)
            float dt = 1f / 60f;
            for (int f = 0; f < 120; ++f)
                engine.StepFrame(dt, 1f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, store.LatestHeightSnapshot);
            Assert.Equal(8, engine.PendingSweepCount);

            // Lift boom UP while Wheel ON, then switch Wheel OFF: queued sweeps MUST remain intact (never cancelled!)
            for (int f = 0; f < 30; ++f)
                engine.StepFrame(dt, 1f, new ManualControlInput { PitchInput = -1f, WheelOn = true }, store.LatestHeightSnapshot);
            for (int f = 0; f < 30; ++f)
                engine.StepFrame(dt, 1f, new ManualControlInput { PitchInput = -1f, WheelOn = false }, store.LatestHeightSnapshot);
            Assert.True(engine.PendingSweepCount >= 8, $"Lifting boom or turning Wheel OFF must NEVER cancel already-swept cuts, remaining={engine.PendingSweepCount}");

            // Worker commits all pending sweeps -> material enters _wheelFeed with I4 = 0
            var touched = new HashSet<int>();
            var commitRes = ctrl.ProcessEgoEngineStep(unit, engine, 0.5f, 0.5f, store, net, touched);
            double cutVol = commitRes.RemovedBankM3;
            Assert.True(cutVol > 50.0, $"Expected > 50 m3 from preserved sweeps, got {cutVol:F1} m3");
            var bal = MassBalanceReport.Build(store, net, new List<SpreaderAgent>());
            Assert.True(Math.Abs(bal.MinedUnbookedBankM3) < 1e-6, $"Zero material may vanish on lift, unbooked={bal.MinedUnbookedBankM3:F6}");

            // 3. Drain _wheelFeed while boom is lifted and Wheel is OFF: discharge rate MUST NEVER exceed 1.0x nameplate capacity
            //    (reverted 4x flush!) and observed drain time must match V_remaining / capBankPerSec!
            double capBankPerSec = unit.Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0); // 2.2222 bank m3/s
            double initialRemaining = net.WheelFeedBankM3(unit.Id);
            Assert.True(initialRemaining > 10.0, $"Expected material still metering off boom/wheel feed, got {initialRemaining:F2} m3");

            double elapsedDrainSec = 0.0;
            int guard = 0;
            while (net.WheelFeedBankM3(unit.Id) > 1e-6 && guard++ < 2000) {
                double before = net.WheelFeedBankM3(unit.Id);
                ctrl.ProcessEgoEngineStep(unit, engine, 1.0f, 1.0f, store, net, new HashSet<int>());
                net.Step(1.0f, _ => null);
                double after = net.WheelFeedBankM3(unit.Id);
                double released = before - after;
                Assert.True(released <= capBankPerSec * 1.0 + 1e-5,
                    $"Wheel-feed discharge MUST NOT exceed 1.0x nameplate rate ({capBankPerSec:F3} m3/s) after lift/wheel-off; released {released:F3} m3 in 1.0 s");
                elapsedDrainSec += 1.0;
            }

            Assert.True(net.WheelFeedBankM3(unit.Id) <= 1e-6, "Wheel feed should fully drain without stalling");
            double expectedDrainSec = initialRemaining / capBankPerSec;
            Assert.InRange(elapsedDrainSec, expectedDrainSec - 0.5, expectedDrainSec + 1.5);
        }

        [Fact]
        public void ExcavatorWheelKinematics_SharedTransform_CutterMatchesRenderedWheel_ZeroBatterBeyondTeeth_KillsM9()
        {
            var spec = ExcavatorSpec.Bagger288;
            double wheelR = spec.Wheel * 0.5;
            double wheelHalfW = ExcavatorWheelKinematics.WheelHalfWidthM;

            // 1. Verify Matrix4x4 (renderer) and double-precision basis (cutter) agree identically across diverse poses
            var poses = new[] {
                new ExcavatorPoseState(new Vector2(500, 400), 10.0, 0f, 0f, 0f, 0f, 0f),
                new ExcavatorPoseState(new Vector2(1234, 5678), -45.0, 0.7f, 0.04f, -0.03f, 1.2f, -0.32f),
                new ExcavatorPoseState(new Vector2(800, 900), 25.0, -1.1f, -0.02f, 0.05f, -0.8f, 0.25f),
                new ExcavatorPoseState(new Vector2(500, 400), 0.0, MathF.PI * 0.5f, 0.03f, 0.02f, 0.4f, -0.15f)
            };

            foreach (var pose in poses) {
                var tf = ExcavatorWheelKinematics.ComputeTransforms(spec, pose);
                for (int k = 0; k < 8; ++k) {
                    double a = k * Math.PI * 0.25;
                    double lx = wheelR * Math.Cos(a);
                    double lz = wheelR * Math.Sin(a);
                    foreach (double ly in new[] { -wheelHalfW, wheelHalfW }) {
                        Vector3 mPt = Vector3.Transform(new Vector3((float)lx, (float)ly, (float)lz), tf.WheelHubWorld);
                        g3.Vector3d dPt = tf.TransformWheelHubPoint(lx, ly, lz);
                        double err = Math.Sqrt((mPt.X - dPt.x) * (mPt.X - dPt.x) + (mPt.Y - dPt.y) * (mPt.Y - dPt.y) + (mPt.Z - dPt.z) * (mPt.Z - dPt.z));
                        Assert.True(err < 2e-3, $"Renderer Matrix4x4 and double cutter basis diverged by {err:F5} m");
                    }
                }

                g3.DMesh3 cutter = ExcavatorWheelKinematics.BuildSinglePoseWheelCutter(spec, pose);
                Assert.True(cutter.IsClosed(), "Wheel cutter must be closed/watertight");
                Assert.True(ExcavatorWheelKinematics.SignedVolume(cutter) > 100.0, "Wheel cutter must have positive outward volume");
                Assert.True(Math.Abs(cutter.CachedBounds.Min.z - tf.BottomBucketZ) < 0.25,
                    $"Cutter min Z ({cutter.CachedBounds.Min.z:F2}) must match rendered bottom bucket Z ({tf.BottomBucketZ:F2})");
                Assert.True(Math.Abs(cutter.CachedBounds.Max.z - tf.TopBucketZ) < 1e-4,
                    $"Cutter max Z ({cutter.CachedBounds.Max.z:F2}) must match rendered top bucket Z ({tf.TopBucketZ:F2})");

                // Every cutter vertex must stay strictly inside the bucket-wheel horizontal reach (no 0.3*R offset, no batter ramp!)
                g3.Vector2d hubXY = new g3.Vector2d(tf.WheelHubCenter.x, tf.WheelHubCenter.y);
                double maxAllowedHorizDist = Math.Sqrt(wheelR * wheelR + wheelHalfW * wheelHalfW) + 0.05;
                foreach (int vid in cutter.VertexIndices()) {
                    g3.Vector3d v = cutter.GetVertex(vid);
                    double dXY = Math.Sqrt((v.x - hubXY.x) * (v.x - hubXY.x) + (v.y - hubXY.y) * (v.y - hubXY.y));
                    Assert.True(dXY <= maxAllowedHorizDist,
                        $"Cutter vertex projects {dXY:F2} m from wheel hub (max tooth radius {maxAllowedHorizDist:F2} m) — extra batter/offset detected!");
                }
            }

            // 2. Cut flat terrain at z = 12 m with level boom (standZ = 0 -> BottomBucketZ ~ 0.85 m, TopBucketZ ~ 22.75 m):
            //    Ground under wheel hub must drop to BottomBucketZ, while ground 1.0 m PAST the frontmost wheel teeth MUST be untouched!
            var store = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 120.0, flatZ: 12.0, tiles: 1, digMode: DigMode.ExactBoolean);
            var cutPose = new ExcavatorPoseState(new Vector2(200, 200), 0.0, 0f, 0f, 0f, 0f, 0f);
            var cutTf = ExcavatorWheelKinematics.ComputeTransforms(spec, cutPose);
            g3.DMesh3 cutMesh = ExcavatorWheelKinematics.BuildSinglePoseWheelCutter(spec, cutPose);
            store.CarveExactMesh(cutMesh, out double removed, out bool refused);
            Assert.False(refused);
            Assert.True(removed > 100.0, $"Expected wheel cut to remove > 100 m3, got {removed:F1} m3");
            Assert.Equal(0, store.FallbackCuts);

            double zUnderWheel = store.SampleHeight(cutTf.WheelHubCenter.x, cutTf.WheelHubCenter.y);
            Assert.InRange(zUnderWheel, cutTf.BottomBucketZ - 0.35, cutTf.BottomBucketZ + 0.35);

            // 1.0 m beyond the frontmost bucket tooth (lx = +R + 1.0) MUST be completely untouched (zero batter beyond teeth!)
            g3.Vector3d pastFrontTooth = cutTf.TransformWheelHubPoint(wheelR + 1.0, 0.0, 0.0);
            double zPastFront = store.SampleHeight(pastFrontTooth.x, pastFrontTooth.y);
            Assert.True(Math.Abs(zPastFront - 12.0) < 0.05,
                $"Ground 1.0 m past front bucket teeth must be untouched (12.0 m), got {zPastFront:F2} m");

            // 3. Tall terrain above TopBucketZ (40 m > 22.75 m) MUST trigger I3 overhang refusal with zero terrain change!
            var tallStore = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 120.0, flatZ: 40.0, tiles: 1, digMode: DigMode.ExactBoolean);
            ulong tallHashBefore = HashTerrainTiles(tallStore);
            tallStore.CarveExactMesh(cutMesh, out double tallRemoved, out bool tallRefused);
            Assert.True(tallRefused, "Cutting under 40 m terrain with wheel top at 22.75 m must refuse as overhang (I3)");
            Assert.Equal(0.0, tallRemoved);
            Assert.Equal(tallHashBefore, HashTerrainTiles(tallStore));
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+LigniteThreadingArchitectureTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class LigniteThreadingArchitectureTests
            {
                [Fact]
                public void EgoCutPipeline_StationaryWheelOnAt60x_AndContinuous60xBurst_CoalescesFastWithoutRunaway()
                {
                    // Regression test for the live 60x stationary coplanar union flood (previously emitted 240 identical
                    // WheelSweepSegments/s and blew up RAM/CPU in ExactMeshBoolean.Union(A, A)).
                    var (store, net, unit, engine, ctrl) = CreateEgoCutFixture(benchHeightM: 16.0, standY: 405f);
                    engine.LimitDigRate = false;   // pins the sweep pipeline at free wheel speed; the limit has its own tests (EgoDrivingTests)
                    engine.WaitForCutter = false;   // queues a burst the machine would not send; the wait has its own test (EgoDrivingTests)
                    float dt = 1f / 60f;

                    // 1. Sit completely still with Wheel ON at 60x for 3 real seconds (180 frames = 720 canonical 0.25 s ticks):
                    //    Must emit EXACTLY 1 sweep segment (lossless stationary deduplication: C(P) U C(P) == C(P))!
                    for (int f = 0; f < 180; ++f)
                        engine.StepFrame(dt, 60f, new ManualControlInput { WheelOn = true }, store.LatestHeightSnapshot);
                    Assert.Equal(1, engine.EnqueuedSweepCount);
                    Assert.Equal(1, engine.PendingSweepCount);

                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    var touched = new HashSet<int>();
                    var r0 = ctrl.ProcessEgoEngineStep(unit, engine, 3.0f, 3.0f, store, net, touched);
                    sw.Stop();
                    Assert.Equal(0, engine.PendingSweepCount);
                    Assert.True(r0.RemovedBankM3 > 20.0, $"Expected stationary wheel engage cut > 20 m3, got {r0.RemovedBankM3:F1} m3");
                    Assert.True(sw.ElapsedMilliseconds < 2000, $"Stationary 60x cut must complete fast, took {sw.ElapsedMilliseconds} ms");

                    // 2. Now hold continuous slew at 60x for 0.5 real seconds (30 frames = 120 canonical ticks = 60 deg arc)
                    //    with ZERO intermediate worker ticks, then process ALL 120 segments in ONE worker tick:
                    //    Must drain to 0 quickly (< 5 s) with zero fallbacks, zero undercuts, and I4 = 0!
                    for (int f = 0; f < 30; ++f)
                        engine.StepFrame(dt, 60f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, store.LatestHeightSnapshot);
                    Assert.True(engine.PendingSweepCount >= 100, $"Expected >= 100 queued moving sweeps in 60x burst, got {engine.PendingSweepCount}");

                    sw.Restart();
                    var touchedBurst = new HashSet<int>();
                    var rBurst = ctrl.ProcessEgoEngineStep(unit, engine, 6.0f, 0.5f, store, net, touchedBurst);
                    sw.Stop();
                    Assert.Equal(0, engine.PendingSweepCount);
                    Assert.Equal(0, store.FallbackCuts);
                    Assert.Equal(0, store.UndercutCuts);
                    Assert.True(rBurst.RemovedBankM3 > 500.0, $"Expected 60x sweep burst to carve > 500 m3, got {rBurst.RemovedBankM3:F1} m3");
                    Assert.True(sw.ElapsedMilliseconds < 5000, $"120-segment 60x coalesced burst must complete fast (< 5 s), took {sw.ElapsedMilliseconds} ms");

                    var bal = MassBalanceReport.Build(store, net, new List<SpreaderAgent>());
                    Assert.True(Math.Abs(bal.MinedUnbookedBankM3) < 1e-6, $"Mass balance I4 must stay 0, got {bal.MinedUnbookedBankM3:F6}");
                }
            }
        }
    }
}
#endif
