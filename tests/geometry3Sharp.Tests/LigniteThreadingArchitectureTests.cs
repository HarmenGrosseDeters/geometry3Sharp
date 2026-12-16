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

            // Lift boom into clear air above the 28 m bench so this genuinely tests a mid-air 360-deg slew
            for (int f = 0; f < 40; ++f)
                engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = -1f, WheelOn = false }, snap);

            // Full 360-degree mid-air slew (WheelOn = false) at 60 Hz with 15x fun-speed: zero cuts enqueued, < 5 ms per frame
            double totalSlewRad = 0.0;
            float prevSlew = engine.BoomSlew;
            for (int f = 0; f < 800; ++f) {
                var pose = engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f, WheelOn = false }, snap);
                float d = MathF.IEEERemainder(pose.BoomSlew - prevSlew, 2f * MathF.PI);
                totalSlewRad += Math.Abs(d);
                prevSlew = pose.BoomSlew;
            }
            Assert.True(totalSlewRad > 2.0 * Math.PI, $"Expected > 360 deg continuous slew, got {totalSlewRad * 180.0 / Math.PI:F1} deg");
            Assert.Equal(0, engine.EnqueuedCutCount);
            Assert.True(engine.MaxFrameStepMs < 5.0, $"Expected 60 Hz Ego frame step < 5 ms, got {engine.MaxFrameStepMs:F2} ms");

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
        public void ParallelBackgroundCoordinator_FixedCommitOrder_IsBitIdenticalToSerial_KillsM1()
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
            var excZone = new List<Vector2> { new Vector2(220f, 440f), new Vector2(780f, 440f), new Vector2(780f, 580f), new Vector2(220f, 580f) };
            var dumpZone = new List<Vector2> { new Vector2(220f, 120f), new Vector2(780f, 120f), new Vector2(780f, 260f), new Vector2(220f, 260f) };

            var storeSerial = MakeBenchedTerrain(upperHeightM: 24.0, faceSlopeDeg: 35.0);
            storeSerial.DigMode = DigMode.ExactBoolean;
            var netSerial = new ConveyorNetwork();
            var coordSerial = new AutoMineCoordinator { ParallelExcavatorCuts = false };
            coordSerial.Flow = new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
            coordSerial.BuildAndStart(storeSerial, netSerial, excavatorCount: 2, spreaderCount: 1, baseOpts: opts, excZone: excZone, dumpZone: dumpZone);

            var storePar = MakeBenchedTerrain(upperHeightM: 24.0, faceSlopeDeg: 35.0);
            storePar.DigMode = DigMode.ExactBoolean;
            var netPar = new ConveyorNetwork();
            var coordPar = new AutoMineCoordinator { ParallelExcavatorCuts = true };
            coordPar.Flow = new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
            coordPar.BuildAndStart(storePar, netPar, excavatorCount: 2, spreaderCount: 1, baseOpts: opts, excZone: excZone, dumpZone: dumpZone);

            for (int step = 0; step < 120; ++step) {
                coordSerial.Step(3.0f, 0.05f, storeSerial, netSerial, out _);
                coordPar.Step(3.0f, 0.05f, storePar, netPar, out _);
            }
            coordPar.BackgroundPlanner.WaitAll();

            Assert.Equal(HashTiles(storeSerial), HashTiles(storePar));
            Assert.Equal(BitConverter.DoubleToInt64Bits(storeSerial.ExcavatedM3), BitConverter.DoubleToInt64Bits(storePar.ExcavatedM3));
            Assert.Equal(coordSerial.Excavators.Count, coordPar.Excavators.Count);
            for (int i = 0; i < coordSerial.Excavators.Count; ++i)
                Assert.Equal(BitConverter.DoubleToInt64Bits(coordSerial.Excavators[i].ExcavatedBankM3),
                    BitConverter.DoubleToInt64Bits(coordPar.Excavators[i].ExcavatedBankM3));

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

            // Part 2: Re-attach facing the 35 m bench (+Y) at y=395 (70 m boom reaches y=465, right into the face!)
            engine.Detach();
            unit.ApplyManualBoomSlew(MathF.PI * 0.5f); // +Y (since Yaw = 0)
            engine.Attach(unit, 0, store.CaptureHeightSnapshot());

            // Engage wheel ON with ZERO slew -> immediate engage cut must excavate bank volume (> 10 m^3) using full Spec.MaxBench=38.88 m
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { WheelOn = true }, store.LatestHeightSnapshot);
            var engageTouched = new HashSet<int>();
            var engageRes = ctrl.ProcessEgoEngineStep(unit, engine, 1.5f, 0.05f, store, net, engageTouched);
            Assert.True(engageRes.RemovedBankM3 > 10.0,
                $"Expected engage cut on 35 m bench to excavate > 10 m3 (using Spec.MaxBench=38.88 m), got {engageRes.RemovedBankM3:F1} m3, reason='{unit.LastManualRefusalReason}'");
            Assert.True(engageTouched.Count > 0, "Expected terrain tiles touched on engage cut");

            // Part 3: Drive forward into the bench with wheel ON and ZERO slew -> drive-motion cuts enqueue and excavate more rock
            // Use a fresh unit & conveyor network at y=380 (just clear of the face so driving forward engages fresh bank)
            // without waiting ~1000 sim-seconds for Part 2's 2,000+ m3 engage cut to finish digesting at 2.22 m3/s nameplate rate.
            var storeDrive = MakeBenchedTerrain(upperHeightM: 35.0, faceSlopeDeg: 38.0);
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
            var snap = store.CaptureHeightSnapshot();
            engine.Attach(unit, 0, snap);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // Dip boom with Wheel ON so it carves down to floorZ = Z - 10 m, stepping sim + conveyor each frame just like live worker
            double totalCut = 0.0;
            for (int f = 0; f < 60; ++f) {
                engine.StepFrame(1f / 60f, 60f, new ManualControlInput { PitchInput = 1f, WheelOn = true }, store.LatestHeightSnapshot ?? snap);
                var dt = new HashSet<int>();
                var r = ctrl.ProcessEgoEngineStep(unit, engine, 1.0f, 1f / 60f, store, net, dt);
                totalCut += r.RemovedBankM3;
                if (dt.Count > 0) store.CaptureHeightSnapshot();
                net.Step(1.0f, _ => null);
            }

            Assert.True(totalCut > 100.0 && totalCut < 650.0,
                $"Single stationary bucket-wheel spot plunge (10 m deep) should be realistic front-wheel volume (100..650 m3), got {totalCut:F1} m3");
            // Ground under the steel boom truss (r = 45 m) MUST remain completely untouched!
            Assert.True(Math.Abs(store.SampleHeight(500, 445) - 45.0f) < 0.1f,
                $"Ground under boom truss at r=45 m must NOT be carved, got z={store.SampleHeight(500, 445):F2}");
            // Ground far beyond the bucket wheel (r = 135 m) MUST remain completely untouched!
            Assert.True(Math.Abs(store.SampleHeight(500, 535) - 45.0f) < 0.1f,
                $"Ground 40 m past wheel at r=135 m must NOT be carved by an inflated batter ramp, got z={store.SampleHeight(500, 535):F2}");

            // While digesting the cut at 100% nameplate capacity, HUD reports smooth 'Cutting XX%' progress (not a scary 'blocked:' error)
            var cuttingPose = engine.StepFrame(1f / 60f, 60f, new ManualControlInput { WheelOn = true }, store.LatestHeightSnapshot ?? snap);
            Assert.StartsWith("Cutting ", cuttingPose.LocalRefusalReason);
        }

        [Fact]
        public void EgoKinematicsEngine_OneInFlightGate_PreventsStaleCutBacklog_AndLiftCancelsQueuedCuts()
        {
            var store = MakeBenchedTerrain(upperHeightM: 22.0, faceSlopeDeg: 35.0);
            var snap = store.CaptureHeightSnapshot();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 28f, BatterDeg = 42f, Spec = spec };
            var bench = new List<Vector2> { new Vector2(300, 415), new Vector2(700, 415) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(500, 415), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();

            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, snap);

            // Simulate 60 Hz slewing for 60 frames while the sim worker is busy (no feedback yet):
            // 1-in-flight gate MUST cap enqueued cuts at EXACTLY 1 (never queuing 8-16 stale cuts that fire seconds later at old angles!)
            for (int f = 0; f < 60; ++f)
                engine.StepFrame(1f / 60f, 60f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, snap);
            Assert.Equal(1, engine.EnqueuedCutCount);
            Assert.Equal(1, engine.PendingCutCount);

            // Lifting the boom UP immediately cancels the pending un-executed cut so it never fires in mid-air
            engine.StepFrame(1f / 60f, 60f, new ManualControlInput { PitchInput = -1f, WheelOn = true }, snap);
            Assert.Equal(0, engine.PendingCutCount);
        }
    }
}
#endif
