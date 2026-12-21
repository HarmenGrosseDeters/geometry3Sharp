using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Security.Cryptography;
using G3Demos.Demos;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ManualExcavatorTests
    {
        static DgmTileStore CreateProceduralStore(Func<double, double, double> heightFn, double zMin, double zMax, DigMode mode)
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: zMin, zMax: zMax, flatZ: 0.0, tiles: 1, digMode: mode);
            double span = zMax - zMin;
            int ts = DgmTileStore.TileSize;
            ushort[] tile = store.Tiles[0];
            for (int y = 0; y < ts; ++y) {
                int row = ts - 1 - y;
                for (int x = 0; x < ts; ++x) {
                    double z = heightFn(x + 0.5, y + 0.5);
                    ushort q = (ushort)(Math.Clamp((int)Math.Round((z - zMin) / span * 32767.0), 0, 32767) << 1);
                    tile[row * ts + x] = q;
                }
            }
            return store;
        }

        // Procedural flat bench (y <= 360 at z = 0 m) rising at faceSlopeDeg to an upper terrace,
        // so an excavator stationed at y ~ 321 m (StandOff = 79 m behind benchLine at y = 400 m) bites into the face on the very first strip.
        static DgmTileStore MakeBenchedPitTerrain(DigMode mode = DigMode.HeightGrid, double upperHeightM = 26.0, double faceSlopeDeg = 32.0)
        {
            double tanFace = Math.Tan(faceSlopeDeg * Math.PI / 180.0);
            return CreateProceduralStore((x, y) => {
                if (y <= 360.0) return 0.0;
                double dy = y - 360.0;
                return Math.Min(upperHeightM, dy * tanFace);
            }, zMin: -60.0, zMax: 80.0, mode: mode);
        }

        static DgmTileStore MakeFlatTerrainWithSteepRamp(double rampStartX = 480.0, double rampSlopeDeg = 22.0)
        {
            double tanRamp = Math.Tan(rampSlopeDeg * Math.PI / 180.0);
            return CreateProceduralStore((x, y) => {
                if (x <= rampStartX) return 0.0;
                return Math.Min(45.0, (x - rampStartX) * tanRamp);
            }, zMin: -20.0, zMax: 60.0, mode: DigMode.HeightGrid);
        }

        static DgmTileStore MakeCliffMesaTerrain()
        {
            // Flat mesa at z = +35 m around (500, 500) radius 70 m, surrounded by a 45 deg cliff down to z = 0 m
            return CreateProceduralStore((x, y) => {
                double dx = x - 500.0, dy = y - 500.0;
                double r = Math.Sqrt(dx * dx + dy * dy);
                if (r <= 70.0) return 35.0;
                return Math.Max(0.0, 35.0 - (r - 70.0) * 1.0);
            }, zMin: -20.0, zMax: 60.0, mode: DigMode.HeightGrid);
        }

        static string HashStoreTiles(DgmTileStore store)
        {
            using var sha = SHA256.Create();
            byte[] header = BitConverter.GetBytes(store.WidthMetres)
                .Concat(BitConverter.GetBytes(store.HeightMetres))
                .Concat(BitConverter.GetBytes(store.ZMin))
                .Concat(BitConverter.GetBytes(store.ZMax))
                .ToArray();
            sha.TransformBlock(header, 0, header.Length, null, 0);
            for (int t = 0; t < store.Tiles.Length; ++t) {
                byte[] bytes = new byte[store.Tiles[t].Length * sizeof(ushort)];
                Buffer.BlockCopy(store.Tiles[t], 0, bytes, 0, bytes.Length);
                sha.TransformBlock(bytes, 0, bytes.Length, null, 0);
            }
            sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
            return Convert.ToHexString(sha.Hash!);
        }

        static (AutoExcavatorUnit unit, ConveyorNetwork net) CreateStationUnit(DgmTileStore store, DigMode mode, float batterDeg = 42f, float highWindow = 30f)
        {
            store.DigMode = mode;
            var b288 = ExcavatorSpec.Bagger288;
            // the wheel's capacity is set so that the dig budget of a 1 s step (about 25 bank m3) is below the strip-width reference (one strip of the minimum width) and the first-strip reserve covers it: an auto unit then cuts one minimum strip at once (I5 sizes strips to the budget)
            var spec = new ExcavatorSpec { Name = b288.Name, Length = b288.Length, Width = b288.Width, Height = b288.Height, Wheel = b288.Wheel, Reach = b288.Reach, CapacityLooseM3PerHour = 25.0 * 3600.0 * SpreaderAgent.SwellFactor };
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = false, // Bench runs +X at y=400, face is in +Y (left of +X)
                Slices = 1,
                Pendel = true,
                SweepTotalDeg = 80f,
                CutDepth = 6f,
                HighWindow = highWindow,
                DeepWindow = 0f,
                BatterDeg = batterDeg,
                PlannedBlocks = false,
                Terraces = 1,
                TopDown = true,
                BothDirections = true,
                Spec = spec
            };
            var benchLine = new List<Vector2> { new Vector2(360f, 400f), new Vector2(640f, 400f) };
            var dumpLine = new List<Vector2> { new Vector2(300f, 160f), new Vector2(650f, 160f) };
            var stations = MiningPlan.Build(benchLine, opts).SelectMany(p => p.Stations).ToList();
            var net = new ConveyorNetwork();
            net.BuildMultiTopology(store,
                new[] { ("Bagger_1", benchLine[0], (IReadOnlyList<Vector2>)benchLine, opts.FaceRight) },
                new[] { ("Absetzer_1", (IReadOnlyList<Vector2>)dumpLine) },
                new Vector2(200f, 200f),
                new Vector2(250f, 260f));
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, benchLine, stations, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
            return (unit, net);
        }

        // ---- Step 1 Canary: bit-identical volume and chunk/terrain state vs AutoExcavatorUnit ----

        [Theory]
        [InlineData(DigMode.HeightGrid)]
        [InlineData(DigMode.ExactBoolean)]
        public void Canary_ManualSingleStrip_BitIdenticalToAutoUnit(DigMode digMode)
        {
            var storeAuto = MakeBenchedPitTerrain(digMode, upperHeightM: 22.0, faceSlopeDeg: 30.0);
            var storeManual = storeAuto.Clone();

            var (autoUnit, netAuto) = CreateStationUnit(storeAuto, digMode);
            var (manualUnit, netManual) = CreateStationUnit(storeManual, digMode);

            // Auto unit cuts 1 exact strip of width MinStripAngleRadF (0.025 rad) at simDt = 1.0 s (budget ~25 m3 < 120 m3 -> stripRad = 0.025, the reserve covers the strip)
            var touchedAuto = new HashSet<int>();
            autoUnit.Step(1.0f, 0.05f, storeAuto, netAuto, touchedAuto);
            Assert.True(autoUnit.ExcavatedBankM3 > 10.0, $"Expected non-trivial auto strip cut, got {autoUnit.ExcavatedBankM3}");

            // Manual controller takes over at the exact same station pose and slews across the exact same 0.025 rad strip
            manualUnit.ControlMode = ControlMode.Manual;
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(manualUnit);
            var touchedManual = new HashSet<int>();
            // 0.025 rad / 0.035 rad/s = 0.7142857 s -> in simDt = 1.0 s with SlewInput = +1.0, cuts 1 strip and then budget < 0 holds further strips
            var input = new ManualControlInput {
                SlewInput = 1.0f,
                WheelOn = true,
                FunSpeedMultiplier = 1.0f
            };
            var res = ctrl.Step(manualUnit, input, 1.0f, 0.05f, storeManual, netManual, touchedManual);

            Assert.Equal(1, res.CutsAttempted);
            Assert.Equal(0, res.CutsRefused);
            Assert.Equal(BitConverter.DoubleToInt64Bits(autoUnit.ExcavatedBankM3), BitConverter.DoubleToInt64Bits(manualUnit.ExcavatedBankM3));
            Assert.Equal(BitConverter.DoubleToInt64Bits(storeAuto.ExcavatedM3), BitConverter.DoubleToInt64Bits(storeManual.ExcavatedM3));
            Assert.Equal(HashStoreTiles(storeAuto), HashStoreTiles(storeManual));
            Assert.Equal(BitConverter.DoubleToInt64Bits(netAuto.TotalEnqueuedBankM3), BitConverter.DoubleToInt64Bits(netManual.TotalEnqueuedBankM3));

            if (digMode == DigMode.ExactBoolean) {
                Assert.NotNull(storeAuto.ExactWorld);
                Assert.NotNull(storeManual.ExactWorld);
                var chunksAuto = storeAuto.ExactWorld.SnapshotChunks().OrderBy(c => c.Cx).ThenBy(c => c.Cy).ToList();
                var chunksManual = storeManual.ExactWorld.SnapshotChunks().OrderBy(c => c.Cx).ThenBy(c => c.Cy).ToList();
                Assert.Equal(chunksAuto.Count, chunksManual.Count);
                Assert.True(chunksAuto.Count > 0);
                for (int i = 0; i < chunksAuto.Count; ++i) {
                    Assert.Equal(chunksAuto[i].Cx, chunksManual[i].Cx);
                    Assert.Equal(chunksAuto[i].Cy, chunksManual[i].Cy);
                    Assert.Equal(chunksAuto[i].Hash, chunksManual[i].Hash);
                }
            }
        }

        [Fact]
        public void FloorZFromBoomPitch_RoundTripsWithComputeBoomPitchForTerrace()
        {
            var spec = ExcavatorSpec.Bagger288;
            double standZ = -120.0;
            foreach (double floorZ in new[] { -125.0, -120.0, -110.0, -95.0, -82.0 }) {
                float pitch = AutoExcavatorUnit.ComputeBoomPitchForTerrace(spec, standZ, floorZ);
                double recovered = ManualExcavatorController.FloorZFromBoomPitch(spec, standZ, pitch);
                Assert.InRange(Math.Abs(recovered - floorZ), 0.0, 1e-3);
            }
        }

        [Fact]
        public void ManualExcavatorController_ReplayIsBitDeterministic()
        {
            var store1 = MakeBenchedPitTerrain(DigMode.HeightGrid, upperHeightM: 20.0);
            var store2 = store1.Clone();
            var (u1, n1) = CreateStationUnit(store1, DigMode.HeightGrid);
            var (u2, n2) = CreateStationUnit(store2, DigMode.HeightGrid);
            u1.ControlMode = ControlMode.Manual;
            u2.ControlMode = ControlMode.Manual;
            var c1 = new ManualExcavatorController();
            var c2 = new ManualExcavatorController();
            c1.Attach(u1);
            c2.Attach(u2);

            var rng = new Random(1337);
            var t1 = new HashSet<int>();
            var t2 = new HashSet<int>();
            for (int k = 0; k < 120; ++k) {
                var inp = new ManualControlInput {
                    DriveThrottle = (float)(rng.NextDouble() * 2.0 - 1.0),
                    Steer = (float)(rng.NextDouble() * 2.0 - 1.0),
                    SlewInput = (float)(rng.NextDouble() * 2.0 - 1.0),
                    PitchInput = (float)(rng.NextDouble() * 2.0 - 1.0),
                    WheelOn = rng.NextDouble() > 0.35,
                    PreciseMode = rng.NextDouble() > 0.7,
                    FunSpeedMultiplier = 1f
                };
                c1.Step(u1, inp, 1.5f, 0.05f, store1, n1, t1);
                c2.Step(u2, inp, 1.5f, 0.05f, store2, n2, t2);
            }

            Assert.Equal(u1.Pos, u2.Pos);
            Assert.Equal(u1.Yaw, u2.Yaw);
            Assert.Equal(u1.BoomSlew, u2.BoomSlew);
            Assert.Equal(u1.BoomPitch, u2.BoomPitch);
            Assert.Equal(BitConverter.DoubleToInt64Bits(u1.ExcavatedBankM3), BitConverter.DoubleToInt64Bits(u2.ExcavatedBankM3));
            Assert.Equal(HashStoreTiles(store1), HashStoreTiles(store2));
        }

        // ---- Step 1 Property test: rate limits & fun-speed sub-step bound (kills Mutant 3) ----

        [Fact]
        public void Property_RateLimitsAndFunSpeedSubStepBound_HoldOverRandomInputs()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            var (unit, net) = CreateStationUnit(store, DigMode.HeightGrid);
            unit.ControlMode = ControlMode.Manual;
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            var touched = new HashSet<int>();

            // Explicit slew-rate limit check (kills Mutant 3: ignoring slew rate limit)
            float slewBefore = unit.BoomSlew;
            ctrl.Step(unit, new ManualControlInput { SlewInput = 1.0f, WheelOn = false, FunSpeedMultiplier = 1.0f }, 1.0f, 0.05f, store, net, touched);
            float slewDelta = MathF.Abs(WrapAngle(unit.BoomSlew - slewBefore));
            Assert.InRange(slewDelta, 0.030f, ManualExcavatorController.SlewRateRadPerS * 1.0f + 1e-4f);

            // Random inputs including extreme/NaN axes, PreciseMode, and FunSpeedMultiplier up to 60x
            var rng = new Random(20261216);
            for (int i = 0; i < 400; ++i) {
                float funMult = i % 10 == 0 ? ManualExcavatorController.MaxFunSpeedMultiplier : (float)(1.0 + rng.NextDouble() * 15.0);
                float simDt = (float)(0.2 + rng.NextDouble() * 4.0);
                bool precise = rng.NextDouble() > 0.5;
                var inp = new ManualControlInput {
                    DriveThrottle = i == 7 ? float.NaN : (float)(rng.NextDouble() * 4.0 - 2.0),
                    Steer = i == 8 ? float.PositiveInfinity : (float)(rng.NextDouble() * 4.0 - 2.0),
                    SlewInput = (float)(rng.NextDouble() * 4.0 - 2.0),
                    PitchInput = (float)(rng.NextDouble() * 4.0 - 2.0),
                    WheelOn = rng.NextDouble() > 0.5,
                    PreciseMode = precise,
                    FunSpeedMultiplier = funMult
                };

                Vector2 pos0 = unit.Pos;
                float yaw0 = unit.Yaw;
                float pitch0 = unit.BoomPitch;
                float slew0 = unit.BoomSlew;

                var res = ctrl.Step(unit, inp, simDt, 0.05f, store, net, touched);

                Assert.True(float.IsFinite(unit.Pos.X) && float.IsFinite(unit.Pos.Y) && double.IsFinite(unit.Z));
                Assert.True(float.IsFinite(unit.Yaw) && float.IsFinite(unit.BoomSlew) && float.IsFinite(unit.BoomPitch));
                Assert.InRange(unit.BoomPitch, ManualExcavatorController.MinBoomPitchRad - 1e-5f, ManualExcavatorController.MaxBoomPitchRad + 1e-5f);

                float rateScale = precise ? 0.5f : 1.0f;
                float dt = res.AppliedSimDt;
                Assert.True(dt > 0f);
                Assert.True(Vector2.Distance(pos0, unit.Pos) <= ManualExcavatorController.DriveSpeedMs * rateScale * dt + 1e-3f);
                Assert.True(MathF.Abs(WrapAngle(unit.PitchOrYawDelta(unit.Yaw, yaw0))) <= ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale * dt + 1e-3f);
                Assert.True(MathF.Abs(unit.BoomPitch - pitch0) <= ManualExcavatorController.BoomPitchRateRadPerS * rateScale * dt + 1e-3f);

                // Even with maximum fun-speed multiplier, cumulative nameplate capacity invariant holds
                double hours = unit.SimClockSeconds / 3600.0;
                double maxBank = unit.Spec.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor * hours * 1.02 + 500.0;
                Assert.True(unit.ExcavatedBankM3 <= maxBank, $"Fun speed violated nameplate bound: {unit.ExcavatedBankM3:F1} > {maxBank:F1}");
                _ = slew0;
            }
        }

        // ---- Step 1 Grade refusal test (kills Mutant 1: removing grade check) ----

        [Fact]
        public void DriveOntoSteepSlope_RefusesMove_PoseUnchanged_SetsReason()
        {
            // Flat ground until x = 480, then 22 deg slope up to +45 m
            var store = MakeFlatTerrainWithSteepRamp(rampStartX: 480.0, rampSlopeDeg: 22.0);
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
            var line = new List<Vector2> { new Vector2(476f, 500f), new Vector2(560f, 500f) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(478f, 500f), TravelHeading = 0f, Axis = 0f, Lo = 0.5f, Hi = 0.5f }
            };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, line, stations, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            unit.ControlMode = ControlMode.Manual;

            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            var touched = new HashSet<int>();

            Vector2 posBefore = unit.Pos;
            float yawBefore = unit.Yaw;
            double zBefore = unit.Z;

            // Drive forward (+X) directly into the 22 deg ramp
            var res = ctrl.Step(unit, new ManualControlInput { DriveThrottle = 1.0f, FunSpeedMultiplier = 1.0f }, 5.0f, 0.05f, store, null, touched);

            Assert.Equal(posBefore, unit.Pos);
            Assert.Equal(yawBefore, unit.Yaw);
            Assert.Equal(zBefore, unit.Z);
            Assert.Equal("blocked: slope", res.RefusalReason);
            Assert.Equal("blocked: slope", unit.LastManualRefusalReason);
            Assert.True(unit.RefusedTravelSteps > 0);
            Assert.Null(MineInvariants.CrawlerGradeOnTheGround(unit, store));
        }

        // ---- Step 1/3 I10 Face Slope Limit check (kills Mutant 2: bypassing store.Carve with raw ExactDigWorld.TryCut) ----

        [Fact]
        public void ManualCut_EnforcesI10FaceSlopeLimit()
        {
            var storeLimited = MakeBenchedPitTerrain(DigMode.ExactBoolean, upperHeightM: 22.0, faceSlopeDeg: 35.0);
            var storeRef20 = storeLimited.Clone();
            var storeUnlimited = storeLimited.Clone();

            // Strict 20 deg face limit installed on storeLimited (vs 60 deg requested batter)
            storeLimited.StableFaceDegFunc = (_, _, _, _) => 20.0;
            storeRef20.StableFaceDegFunc = (_, _, _, _) => 20.0;
            storeUnlimited.StableFaceDegFunc = (_, _, _, _) => 60.0;

            var (uLim, netLim) = CreateStationUnit(storeLimited, DigMode.ExactBoolean, batterDeg: 60f);
            var (uRef20, netRef20) = CreateStationUnit(storeRef20, DigMode.ExactBoolean, batterDeg: 20f);
            var (uUnlim, netUnlim) = CreateStationUnit(storeUnlimited, DigMode.ExactBoolean, batterDeg: 60f);

            uLim.ControlMode = ControlMode.Manual;
            uRef20.ControlMode = ControlMode.Manual;
            uUnlim.ControlMode = ControlMode.Manual;
            var cLim = new ManualExcavatorController();
            var cRef20 = new ManualExcavatorController();
            var cUnlim = new ManualExcavatorController();
            cLim.Attach(uLim);
            cRef20.Attach(uRef20);
            cUnlim.Attach(uUnlim);

            var inp = new ManualControlInput { SlewInput = 1.0f, WheelOn = true, FunSpeedMultiplier = 1.0f };
            cLim.Step(uLim, inp, 1.0f, 0.05f, storeLimited, netLim, new HashSet<int>());
            cRef20.Step(uRef20, inp, 1.0f, 0.05f, storeRef20, netRef20, new HashSet<int>());
            cUnlim.Step(uUnlim, inp, 1.0f, 0.05f, storeUnlimited, netUnlim, new HashSet<int>());

            Assert.True(uLim.ExcavatedBankM3 > 10.0);
            Assert.True(uUnlim.ExcavatedBankM3 > 10.0);
            // Must go through DgmTileStore.Carve (logged in DigLog with I10-clamped TanBatter, never bypassing via raw ExactDigWorld.TryCut)
            Assert.True(storeLimited.DigLog.Count > 0, "Manual cut must go through DgmTileStore.Carve and log DigLog");
            double maxAllowedTan = Math.Tan(20.01 * Math.PI / 180.0);
            foreach (var rec in storeLimited.DigLog)
                Assert.True(rec.TanBatter <= maxAllowedTan, $"DigLog TanBatter {rec.TanBatter:F4} exceeded I10 limit {maxAllowedTan:F4}");
            // 60 deg requested batter under 20 deg I10 limit must produce bit-identical terrain & volume to 20 deg batter
            Assert.Equal(BitConverter.DoubleToInt64Bits(uRef20.ExcavatedBankM3), BitConverter.DoubleToInt64Bits(uLim.ExcavatedBankM3));
            Assert.Equal(HashStoreTiles(storeRef20), HashStoreTiles(storeLimited));
            Assert.NotEqual(Math.Round(uLim.ExcavatedBankM3, 1), Math.Round(uUnlim.ExcavatedBankM3, 1));
            Assert.Null(MineInvariants.NoOverhang(storeLimited));
        }

        // ---- Step 3 Negative Canary: overhang cut refused, store bit-identical, pullback retries counted (kills Mutant 4) ----

        [Fact]
        public void NegativeCanary_OverhangCutRefused_StoreBitIdentical_AndPullbackRetriesCounted()
        {
            // Tall 55 m wall rising steeply at y = 415 m (within rIn..rOut of stand at y = 400 m), far above highWindow = 18 m -> overhang!
            var store = MakeBenchedPitTerrain(DigMode.ExactBoolean, upperHeightM: 55.0, faceSlopeDeg: 70.0);
            var (unit, net) = CreateStationUnit(store, DigMode.ExactBoolean, batterDeg: 45f, highWindow: 18f);
            unit.ControlMode = ControlMode.Manual;
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // Place a tall wall right at rIn + 1 m so even minimum pullback radius would undercut it
            var wallStore = CreateProceduralStore((x, y) => y >= unit.Pos.Y + 22.0 ? 55.0 : 0.0, zMin: -20.0, zMax: 80.0, mode: DigMode.ExactBoolean);
            var (wallUnit, wallNet) = CreateStationUnit(wallStore, DigMode.ExactBoolean, batterDeg: 45f, highWindow: 18f);
            wallUnit.ControlMode = ControlMode.Manual;
            var wallCtrl = new ManualExcavatorController();
            wallCtrl.Attach(wallUnit);

            string hashBefore = HashStoreTiles(wallStore);
            double excBefore = wallStore.ExcavatedM3;

            var res = wallCtrl.Step(wallUnit, new ManualControlInput { SlewInput = 1.0f, WheelOn = true, FunSpeedMultiplier = 1.0f },
                1.0f, 0.05f, wallStore, wallNet, new HashSet<int>());

            Assert.True(res.CutsRefused > 0, "Expected overhang refusal");
            Assert.Equal("blocked: would leave an overhang", res.RefusalReason);
            Assert.Equal("blocked: would leave an overhang", wallUnit.LastManualRefusalReason);

            // Subsequent ticks holding the same blocked slew direction must hold steady without vibrating or re-counting unreachableStrips
            float lockedSlew = wallUnit.BoomSlew;
            var resHeld = wallCtrl.Step(wallUnit, new ManualControlInput { SlewInput = 1.0f, WheelOn = true, FunSpeedMultiplier = 1f }, 1.2f, 0.05f, wallStore, null, null);
            Assert.Equal(0, resHeld.CutsAttempted);
            Assert.Equal(lockedSlew, wallUnit.BoomSlew);
            Assert.Equal("blocked: would leave an overhang", resHeld.RefusalReason);
            Assert.Equal(excBefore, wallStore.ExcavatedM3);
            Assert.Equal(hashBefore, HashStoreTiles(wallStore));
            Assert.Null(MineInvariants.NoOverhang(wallStore));

            // Second sub-case: grazing overhang right inside rOut triggers CarveStripWithPullback retries and counts PullbackRetries
            double rOutTest = MiningPlan.OuterRadius(wallUnit.Options);
            double rInTest = MiningPlan.ClearanceRadius(wallUnit.Options);
            double cliffY = wallUnit.Pos.Y + rOutTest - 1.5;
            var grazeStore = CreateProceduralStore((x, y) => y >= cliffY ? 40.0 : 0.0, zMin: -20.0, zMax: 80.0, mode: DigMode.ExactBoolean);
            bool pb = false;
            long pbBefore = grazeStore.PullbackRetries;
            AutoExcavatorUnit.CarveStripWithPullback(grazeStore, wallUnit.Pos.X, wallUnit.Pos.Y, MathF.PI * 0.5f, 0.03f,
                rInTest, ref rOutTest, ref pb, 0.0, 15.0, Math.Tan(45.0 * Math.PI / 180.0), out _);
            Assert.True(grazeStore.PullbackRetries > pbBefore, "Expected CarveStripWithPullback to count pullback retries on overhanging face");
            Assert.Null(MineInvariants.NoOverhang(grazeStore));
            _ = store; _ = unit; _ = net;
        }

        // ---- Step 1/3 Belt booking, interlock, and availability tests (kills Mutant 5) ----

        [Fact]
        public void ManualCut_BooksOntoBelt_RespectsInterlockAndAvailability()
        {
            var store = MakeBenchedPitTerrain(DigMode.HeightGrid, upperHeightM: 22.0);
            var (unit, net) = CreateStationUnit(store, DigMode.HeightGrid);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unit.ControlMode = ControlMode.Manual;
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            var baseline = MassBalanceBaseline.Capture(store);

            var touched = new HashSet<int>();
            var res = ctrl.Step(unit, new ManualControlInput { SlewInput = 1.0f, WheelOn = true, FunSpeedMultiplier = 1.0f },
                1.0f, 0.05f, store, net, touched);

            Assert.True(res.RemovedBankM3 > 10.0);
            Assert.True(net.TotalEnqueuedBankM3 > 10.0, "Manual cut must be enqueued onto conveyor network (Mutant 5 check)");
            var report = MassBalanceReport.Build(store, net, Array.Empty<SpreaderAgent>(), baseline);
            Assert.True(report.Closes(), "Mass balance must close after manual cut");
            Assert.InRange(Math.Abs(report.MinedUnbookedBankM3), 0.0, 1.0);

            // Fill face belt buffer -> interlock must block further cutting
            var faceSeg = net.ResolveFaceSegment(unit.Id);
            Assert.NotNull(faceSeg);
            faceSeg.Offer(new BeltPacket { MaterialClass = 1, BankVolumeM3 = faceSeg.BufferBankM3 + 100.0 });
            Assert.False(net.CanAcceptCut(unit.Id));

            double excBeforeInterlock = unit.ExcavatedBankM3;
            var resBlocked = ctrl.Step(unit, new ManualControlInput { SlewInput = 1.0f, WheelOn = true, FunSpeedMultiplier = 1.0f },
                2.0f, 0.05f, store, net, touched);
            Assert.Equal(excBeforeInterlock, unit.ExcavatedBankM3);
            Assert.Equal("blocked: belt full", resBlocked.RefusalReason);

            // Breakdown / Timeline test: machine down refuses manual dig unless IgnoreBreakdowns = true
            faceSeg.Queue.Clear();
            var forcedDown = new MineTimeModel(new MineTimeModelOptions {
                ShiftHours = 1.0,
                ShiftChangeMinutes = 55.0,
                Seed = 7
            }).For(unit.Id);
            unit.Timeline = forcedDown;
            // Step into the shift-change stop window
            bool sawDown = false;
            for (int k = 0; k < 20; ++k) {
                var rDown = ctrl.Step(unit, new ManualControlInput { SlewInput = 1.0f, WheelOn = true, IgnoreBreakdowns = false },
                    30.0f, 0.05f, store, net, touched);
                if (rDown.RefusalReason == "blocked: machine down") { sawDown = true; break; }
            }
            Assert.True(sawDown, "Expected Timeline stop to pause manual controller when IgnoreBreakdowns=false");
        }

        // ---- Step 2: 10,000-step seeded fuzz + MineInvariants.Check + MassBalanceReport.Closes() ----

        [Fact]
        public void Fuzz_10000Steps_RandomManualInputs_ZeroInvariantViolations_AndMassBalanceCloses()
        {
            var store = MakeBenchedPitTerrain(DigMode.HeightGrid, upperHeightM: 24.0, faceSlopeDeg: 32.0);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = false,
                Slices = 1,
                Pendel = true,
                SweepTotalDeg = 80f,
                CutDepth = 6f,
                HighWindow = 28f,
                DeepWindow = 0f,
                BatterDeg = 42f,
                PlannedBlocks = false,
                Terraces = 1,
                TopDown = true,
                BothDirections = true,
                Spec = spec
            };

            var benchLine = new List<Vector2> { new Vector2(340f, 400f), new Vector2(660f, 400f) };
            var dumpLine = new List<Vector2> { new Vector2(300f, 180f), new Vector2(660f, 180f) };
            var stations = MiningPlan.Build(benchLine, opts).SelectMany(p => p.Stations).ToList();

            AutoMineCoordinator.InstallStableFaceLimit(store);
            net.BuildMultiTopology(store,
                new[] { ("Bagger_1", benchLine[0], (IReadOnlyList<Vector2>)benchLine, opts.FaceRight) },
                new[] { ("Absetzer_1", (IReadOnlyList<Vector2>)dumpLine) },
                new Vector2(200f, 200f),
                new Vector2(250f, 260f));

            var spBench = net.DumpBenchBySpreaderId["Absetzer_1"];
            var spreader = new SpreaderAgent { Mode = DumpMode.Hochschuettung, TargetLiftM = SpreaderAgent.HighDumpLiftM, DumpToRight = false };
            spreader.ResetToConveyor(store, spBench);
            net.UpdateBswAndSpreader(store, spreader.BswPos, spreader.Pos, "Absetzer_1");

            // Use BuildAndStart-equivalent setup via StartOptimized or direct coordinator state:
            // Start via BuildAndStart with an explicit excavation & dump zone so coordinator IsActive & RunBaseline are properly initialized
            var excZone = new List<Vector2> { new Vector2(300f, 360f), new Vector2(700f, 360f), new Vector2(700f, 520f), new Vector2(300f, 520f) };
            var dumpZone = new List<Vector2> { new Vector2(260f, 120f), new Vector2(700f, 120f), new Vector2(700f, 260f), new Vector2(260f, 260f) };
            coord.Flow = new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
            coord.BuildAndStart(store, net, excavatorCount: 1, spreaderCount: 1, baseOpts: opts, excZone: excZone, dumpZone: dumpZone);

            Assert.Single(coord.Excavators);
            Assert.True(coord.TakeOverExcavator(coord.Excavators[0].Id, store, net));
            Assert.Equal(ControlMode.Manual, coord.Excavators[0].ControlMode);

            var rng = new Random(20261216);
            double totalSimSec = 0.0;
            const float dt = 1.5f;
            for (int step = 0; step < 10_000; ++step) {
                // Keep operator commands changing in short realistic bursts so the machine actually drives, turns, slews, and cuts
                if (step % 15 == 0) {
                    coord.ManualInput = new ManualControlInput {
                        DriveThrottle = rng.NextDouble() < 0.6 ? (float)(rng.NextDouble() * 2.0 - 1.0) : 0f,
                        Steer = rng.NextDouble() < 0.5 ? (float)(rng.NextDouble() * 2.0 - 1.0) : 0f,
                        SlewInput = rng.NextDouble() < 0.8 ? (float)(rng.NextDouble() * 2.0 - 1.0) : 0f,
                        PitchInput = rng.NextDouble() < 0.35 ? (float)(rng.NextDouble() * 2.0 - 1.0) : 0f,
                        WheelOn = rng.NextDouble() < 0.70,
                        PreciseMode = rng.NextDouble() < 0.25,
                        FunSpeedMultiplier = 1f
                    };
                }
                coord.Step(dt, 0.05f, store, net, out _);
                totalSimSec += dt;
            }

            double hours = totalSimSec / 3600.0;
            var violations = MineInvariants.Check(coord, store, net, hours);
            Assert.True(violations.Count == 0, "Invariant violations after 10,000-step manual fuzz:\n" + string.Join("\n", violations));

            var balance = MassBalanceReport.Build(store, net, coord.Spreaders.Select(s => s.agent), coord.RunBaseline);
            Assert.True(balance.Closes(), $"Mass balance did not close: beltRes={balance.BeltResidualBankM3}, dumpRes={balance.DumpResidualLooseM3}");
            Assert.InRange(Math.Abs(balance.MinedUnbookedBankM3), 0.0, 2.0);
            Assert.True(coord.Excavators[0].ManualTravelM > 1.0, $"Expected manual travel > 1 m, got {coord.Excavators[0].ManualTravelM}");
            _ = stations; _ = spreader;
        }

        // ---- Step 2: Release without teleport (kills Mutant 6) + Cliff Blocked case ----

        [Fact]
        public void ReleaseExcavator_ResumesAutoWithoutTeleport_ZeroI1Violations()
        {
            var store = MakeBenchedPitTerrain(DigMode.HeightGrid, upperHeightM: 24.0, faceSlopeDeg: 32.0);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = false,
                CutDepth = 6f,
                HighWindow = 28f,
                BatterDeg = 42f,
                Spec = ExcavatorSpec.Bagger288
            };
            var excZone = new List<Vector2> { new Vector2(300f, 360f), new Vector2(700f, 360f), new Vector2(700f, 520f), new Vector2(300f, 520f) };
            var dumpZone = new List<Vector2> { new Vector2(260f, 120f), new Vector2(700f, 120f), new Vector2(700f, 260f), new Vector2(260f, 260f) };
            coord.Flow = new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
            coord.BuildAndStart(store, net, 1, 1, opts, excZone, dumpZone);

            var unit = coord.Excavators[0];
            Assert.True(coord.TakeOverExcavator(unit.Id, store, net));

            // Drive manually ~15 m along the flat bench away from the station pivot
            coord.ManualInput = new ManualControlInput { DriveThrottle = 1.0f, WheelOn = false, FunSpeedMultiplier = 1f };
            double simSec = 0.0;
            for (int k = 0; k < 40; ++k) {
                coord.Step(3.0f, 0.05f, store, net, out _);
                simSec += 3.0;
            }
            Assert.True(unit.ManualTravelM > 5.0, $"Expected manual drive away from station, got {unit.ManualTravelM:F2} m");

            Vector2 posBeforeRelease = unit.Pos;
            bool resumed = coord.ReleaseExcavator(store, net);

            Assert.True(resumed);
            Assert.Equal(ControlMode.Auto, unit.ControlMode);
            Assert.Null(coord.ManualExcavatorId);
            // NO TELEPORT (kills Mutant 6!)
            Assert.Equal(posBeforeRelease, unit.Pos);
            Assert.Equal(ExcavatorPhase.Advancing, unit.Phase);

            // Step Auto Mode forward: unit drives back smoothly to its station and checks 0 I1 violations
            for (int k = 0; k < 120; ++k) {
                coord.Step(3.0f, 0.05f, store, net, out _);
                simSec += 3.0;
            }
            Assert.True(Vector2.Distance(unit.Pos, posBeforeRelease) > 1.0f, "Released unit should drive back toward station in Auto mode");
            Assert.Null(MineInvariants.CrawlerGrade(coord));
            Assert.Null(MineInvariants.CrawlerGradeOnTheGround(coord, store));
        }

        [Fact]
        public void ReleaseExcavator_OnUnreachableCliff_EntersBlockedWithoutTeleport()
        {
            var store = MakeCliffMesaTerrain();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
            // Stations sit at the bottom of the 45 deg cliff (z = 0 m, y = 260 m), while machine sits on the +35 m mesa at (500, 500)
            var benchLine = new List<Vector2> { new Vector2(400f, 260f), new Vector2(600f, 260f) };
            var stations = new List<Station> {
                new Station { Pivot = new Vector2(450f, 260f), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f },
                new Station { Pivot = new Vector2(550f, 260f), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f }
            };
            // Start the unit on the isolated mesa top (radius 70 m, surrounded by 45 deg cliffs)
            var mesaStation = new List<Station> {
                new Station { Pivot = new Vector2(500f, 500f), TravelHeading = 0f, Axis = 0f, Lo = 0.5f, Hi = 0.5f }
            };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, benchLine, mesaStation, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            // Now replace Stations list with the cliff-bottom stations (simulating driving onto an isolated shelf or bench unreachable by <= 3.18 deg)
            unit.Stations.Clear();
            unit.Stations.AddRange(stations);

            var coord = new AutoMineCoordinator();
            coord.Excavators.Add(unit);
            Assert.True(coord.TakeOverExcavator(unit.Id, store, null));

            Vector2 posBefore = unit.Pos;
            bool resumed = coord.ReleaseExcavator(store, null);

            Assert.False(resumed);
            Assert.Equal(ControlMode.Auto, unit.ControlMode);
            Assert.Equal(ExcavatorPhase.Blocked, unit.Phase);
            Assert.Equal(posBefore, unit.Pos); // Zero teleport!
            Assert.Contains("No reachable station", unit.BlockedReason);
            Assert.Null(MineInvariants.CrawlerGrade(coord));
        }

        [Fact]
        public void ManualSlew_AcrossPlusMinusPiWrap_ProducesExactStripCountWithout2PiBurst()
        {
            // Flat store (0 m3 removed -> nameplate I5 budget never pauses slew) so we isolate the +-PI wrap kinematics
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 22f, BatterDeg = 42f, Spec = spec };
            var pivot = new Vector2(500f, 300f);
            var st = new Station { Pivot = pivot, TravelHeading = -MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, new List<Vector2> { pivot, pivot + new Vector2(0, -100) }, new List<Station> { st }, opts);
            unit.GradeStands = false;
            unit.SyncGround(store);
            unit.ControlMode = ControlMode.Manual;

            // 1. CCW (+1) across +PI -> -PI: 6 * 0.5 s * 0.035 rad/s = 0.105 rad -> floor(0.105 / 0.025) = 4 strips
            unit.ApplyManualBoomSlew(MathF.PI - 0.01f);
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            int ccwStrips = 0;
            for (int k = 0; k < 6; ++k) {
                var res = ctrl.Step(unit, new ManualControlInput { SlewInput = 1f, WheelOn = true, FunSpeedMultiplier = 1f }, 0.5f, 0.05f, store, null, null);
                Assert.InRange(res.CutsAttempted, 0, 1); // Old unwrapped-anchor bug fired 16 strips in one tick across +-PI
                ccwStrips += res.CutsAttempted;
            }
            Assert.Equal(4, ccwStrips);
            Assert.True(unit.BoomSlew < 0f && unit.BoomSlew > -MathF.PI, $"Expected wrapped slew in (-PI, 0), got {unit.BoomSlew}");

            // 2. CW (-1) back across -PI -> +PI: same exact 4 strips
            unit.ApplyManualBoomSlew(-MathF.PI + 0.01f);
            ctrl.Attach(unit);
            int cwStrips = 0;
            for (int k = 0; k < 6; ++k) {
                var res = ctrl.Step(unit, new ManualControlInput { SlewInput = -1f, WheelOn = true, FunSpeedMultiplier = 1f }, 0.5f, 0.05f, store, null, null);
                Assert.InRange(res.CutsAttempted, 0, 1);
                cwStrips += res.CutsAttempted;
            }
            Assert.Equal(4, cwStrips);
            Assert.True(unit.BoomSlew > 0f && unit.BoomSlew < MathF.PI, $"Expected wrapped slew in (0, PI), got {unit.BoomSlew}");
        }

        [Fact]
        public void ManualStep_ExtremeSimDt_IsBoundedByMaxSubStepsPerCall()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            var spec = ExcavatorSpec.Bagger288;
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
                new List<Vector2> { new Vector2(400, 500), new Vector2(600, 500) },
                new List<Station> { new Station { Pivot = new Vector2(500, 500), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.4f, Hi = 0.4f } },
                new MiningOptions { Spec = spec });
            unit.GradeStands = false;
            unit.SyncGround(store);
            unit.ControlMode = ControlMode.Manual;
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            var res = ctrl.Step(unit, new ManualControlInput { DriveThrottle = 1f, FunSpeedMultiplier = 60f }, 1e20f, 0.05f, store, null, null);
            Assert.True(res.AppliedSimDt <= ManualExcavatorController.MaxSubStepsPerCall * ManualExcavatorController.MaxSubStepSec + 1e-3f);
            Assert.True(float.IsFinite(unit.Pos.X) && float.IsFinite(unit.Pos.Y));
        }

        [Fact]
        public void ManualControl_BackingOffLocalBump_MovingSteer_AndDigestingCutStatus_WorkCleanly()
        {
            // 1. Machine starting on the edge of a 4.5 deg ramp at x=502 (50 m baseline [477..527] = 4.23 deg > 3.68 deg limit):
            //    driving further up (+X -> 4.28 deg) is refused, while backing off (-X -> 4.18 deg) onto flatter ground is allowed
            //    (prevents trapping on real DGM undulations while keeping I1 strictly enforced).
            var rampStore = MakeFlatTerrainWithSteepRamp(rampStartX: 480.0, rampSlopeDeg: 4.5);
            var spec = ExcavatorSpec.Bagger288;
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
                new List<Vector2> { new Vector2(400, 500), new Vector2(600, 500) },
                new List<Station> { new Station { Pivot = new Vector2(502, 500), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.4f, Hi = 0.4f } },
                new MiningOptions { Spec = spec });
            unit.GradeStands = false;
            unit.SyncGround(rampStore);
            unit.ControlMode = ControlMode.Manual;
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            // Driving further onto the 4.5 deg ramp (+X) must still be refused
            Vector2 pos0 = unit.Pos;
            var fwd = ctrl.Step(unit, new ManualControlInput { DriveThrottle = 1f, FunSpeedMultiplier = 1f }, 4.0f, 0.05f, rampStore, null, null);
            Assert.Equal("blocked: slope", fwd.RefusalReason);
            Assert.Equal(pos0, unit.Pos);

            // Backing off (-X) toward the flat ground at x <= 480 must succeed
            var back = ctrl.Step(unit, new ManualControlInput { DriveThrottle = -1f, FunSpeedMultiplier = 1f }, 4.0f, 0.05f, rampStore, null, null);
            Assert.True(unit.Pos.X < pos0.X - 0.1f, $"Expected machine to back off ramp onto flatter ground, pos0={pos0.X:F2} pos1={unit.Pos.X:F2} reason='{back.RefusalReason}'");

            // 2. Moving steer (W+A) turns responsively (> 0.008 rad/s) while staying <= InPlaceTurnRateRadPerS
            var flatStore = DgmTileStore.CreateFlatForTest(zMin: -20.0, zMax: 40.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
            var uSteer = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
                new List<Vector2> { new Vector2(400, 500), new Vector2(600, 500) },
                new List<Station> { new Station { Pivot = new Vector2(500, 500), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.4f, Hi = 0.4f } },
                new MiningOptions { Spec = spec });
            uSteer.GradeStands = false;
            uSteer.SyncGround(flatStore);
            uSteer.ControlMode = ControlMode.Manual;
            ctrl.Attach(uSteer);
            float yawBefore = uSteer.Yaw;
            ctrl.Step(uSteer, new ManualControlInput { DriveThrottle = 1f, Steer = 1f, FunSpeedMultiplier = 1f }, 2.0f, 0.05f, flatStore, null, null);
            float yawRate = MathF.Abs(WrapAngle(uSteer.Yaw - yawBefore)) / 2.0f;
            Assert.InRange(yawRate, 0.008f, ManualExcavatorController.InPlaceTurnRateRadPerS + 1e-4f);

            // 3. Nameplate dig-budget pause reports "digesting cut (capacity limit)" instead of silently halting slew
            var benchStore = MakeBenchedPitTerrain(DigMode.HeightGrid, upperHeightM: 24.0, faceSlopeDeg: 35.0);
            var (uCut, netCut) = CreateStationUnit(benchStore, DigMode.HeightGrid);
            uCut.ControlMode = ControlMode.Manual;
            ctrl.Attach(uCut);
            // Cut one strip into the tall bench to consume the nameplate budget
            var cut1 = ctrl.Step(uCut, new ManualControlInput { SlewInput = 1f, WheelOn = true, FunSpeedMultiplier = 1f }, 1.0f, 0.05f, benchStore, netCut, null);
            Assert.True(cut1.RemovedBankM3 > 10.0, $"Expected material removed on first strip, got {cut1.RemovedBankM3}");
            // Immediately slewing again before budget refills must report the capacity-limit reason
            var cut2 = ctrl.Step(uCut, new ManualControlInput { SlewInput = 1f, WheelOn = true, FunSpeedMultiplier = 1f }, 0.5f, 0.05f, benchStore, netCut, null);
            Assert.Equal("digesting cut (capacity limit)", cut2.RefusalReason);
            // Turning the wheel off clears the capacity-limit message
            var off = ctrl.Step(uCut, new ManualControlInput { SlewInput = 0f, WheelOn = false, FunSpeedMultiplier = 1f }, 0.5f, 0.05f, benchStore, netCut, null);
            Assert.Equal("", off.RefusalReason);

            // 4. Taking over an excavator at negative elevation (Z = -10.5 m) BEFORE Auto Mode initializes terraces
            //    must initialize StationReachTopZ / ActiveTerraceFloorZ from live Z instead of leaving a 1 m cut window!
            var negStore = CreateProceduralStore((x, y) => {
                if (y <= 360.0) return -10.5;
                return Math.Min(15.5, -10.5 + (y - 360.0) * Math.Tan(32.0 * Math.PI / 180.0));
            }, zMin: -60.0, zMax: 80.0, mode: DigMode.HeightGrid);
            var negOpts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = false, CutDepth = 6f, HighWindow = 32f, BatterDeg = 42f, Spec = spec };
            var negUnit = new AutoExcavatorUnit("Bagger_2", "Bagger 289", "Absetzer_1", spec,
                new List<Vector2> { new Vector2(300, 400), new Vector2(700, 400) },
                new List<Station> { new Station { Pivot = new Vector2(500, 321), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } },
                negOpts);
            negUnit.GradeStands = false;
            var negCoord = new AutoMineCoordinator();
            negCoord.Excavators.Add(negUnit);
            // Notice negUnit.StationReachTopZ is 0.0 and ActiveTerraceFloorZ is 0.0 before TakeOverExcavator!
            Assert.True(negCoord.TakeOverExcavator(negUnit.Id, negStore, null));
            Assert.True(negUnit.StationReachTopZ > negUnit.Z + 20.0, $"Expected StationReachTopZ > Z + 20, got {negUnit.StationReachTopZ:F2} at Z={negUnit.Z:F2}");
            var negRes = negCoord.ManualController.Step(negUnit, new ManualControlInput { SlewInput = 1f, WheelOn = true, FunSpeedMultiplier = 1f }, 1.2f, 0.05f, negStore, null, null);
            Assert.True(negRes.RemovedBankM3 > 10.0, $"Expected real cut volume at Z=-10.5 m without fake overhang refusal, got {negRes.RemovedBankM3:F2} m3 (refused={negRes.CutsRefused}, reason='{negRes.RefusalReason}')");
        }

        [Fact]
        public void ManualControl_WheelFeed_MetersCutOntoBeltWithoutOverfillingHopper()
        {
            var store = MakeBenchedPitTerrain(DigMode.HeightGrid, upperHeightM: 28.0, faceSlopeDeg: 35.0);
            var (unit, net) = CreateStationUnit(store, DigMode.HeightGrid);
            unit.ConfigureFlow(new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 });
            unit.WheelFeed = true;
            unit.ControlMode = ControlMode.Manual;

            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);

            var faceSeg = net.ResolveFaceSegment(unit.Id);
            Assert.NotNull(faceSeg);

            // Cut one strip into the tall bench (> 250 m3 hopper volume) with WheelFeed enabled
            var res = ctrl.Step(unit, new ManualControlInput { SlewInput = 1f, WheelOn = true, FunSpeedMultiplier = 1f },
                1.0f, 0.05f, store, net, null);
            Assert.True(res.RemovedBankM3 > faceSeg.BufferBankM3,
                $"Expected manual strip > hopper buffer ({faceSeg.BufferBankM3:F0} m3), got {res.RemovedBankM3:F1} m3");
            double feedAfterCut = net.WheelFeedBankM3(unit.Id);
            Assert.True(feedAfterCut > 100.0, $"Expected cut staged in wheel feed, got {feedAfterCut:F1} m3");
            Assert.True(faceSeg.QueueBankM3 <= faceSeg.BufferBankM3 + 1e-6,
                $"Hopper must not overfill on manual cut: queue={faceSeg.QueueBankM3:F1} > buffer={faceSeg.BufferBankM3:F1}");

            // Step forward with wheel OFF and belts running: ReleaseWheelFeed must drain the wheel feed to 0
            // without ever exceeding faceSeg.BufferBankM3, conserving every cubic metre.
            double peakQueue = faceSeg.QueueBankM3;
            for (int k = 0; k < 200; ++k) {
                ctrl.Step(unit, new ManualControlInput { WheelOn = false, FunSpeedMultiplier = 1f }, 2.0f, 0.05f, store, net, null);
                net.Step(2.0f, _ => null);
                if (faceSeg.QueueBankM3 > peakQueue) peakQueue = faceSeg.QueueBankM3;
            }

            Assert.InRange(net.WheelFeedBankM3(unit.Id), 0.0, 1e-6);
            Assert.True(peakQueue <= faceSeg.BufferBankM3 + 1e-6,
                $"Peak hopper queue {peakQueue:F1} m3 exceeded buffer {faceSeg.BufferBankM3:F1} m3");
            Assert.InRange(Math.Abs(net.TotalEnqueuedBankM3 - res.RemovedBankM3), 0.0, 1e-3);
        }

        static float WrapAngle(float a)
        {
            while (a > MathF.PI) a -= 2f * MathF.PI;
            while (a < -MathF.PI) a += 2f * MathF.PI;
            return a;
        }
    }

    static class ManualTestAngleHelpers
    {
        public static float PitchOrYawDelta(this AutoExcavatorUnit _, float a, float b) => a - b;
    }
}
