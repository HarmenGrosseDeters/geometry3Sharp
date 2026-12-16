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
            var bench = new List<Vector2> { new Vector2(300, 400), new Vector2(700, 400) };
            var dump = new List<Vector2> { new Vector2(300, 160), new Vector2(700, 160) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(500, 400), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } };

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
    }
}
#endif
