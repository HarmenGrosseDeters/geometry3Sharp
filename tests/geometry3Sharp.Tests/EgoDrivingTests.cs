using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Driving the excavator by hand (ego mode of the lignite demo), without a window. </summary>
    public class EgoDrivingTests
    {
        // flat floor at 0 m up to y = 420, then a 16 m face at 38 degrees
        static DgmTileStore Bench()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -60.0, zMax: 80.0, flatZ: 0.0, tiles: 1, digMode: DigMode.ExactBoolean);
            int ts = DgmTileStore.TileSize;
            double tanFace = Math.Tan(38.0 * Math.PI / 180.0);
            for (int y = 0; y < ts; ++y) {
                int row = ts - 1 - y;
                for (int x = 0; x < ts; ++x) {
                    double z = y + 0.5 <= 420.0 ? 0.0 : Math.Min(16.0, (y + 0.5 - 420.0) * tanFace);
                    store.Tiles[0][row * ts + x] = (ushort)((int)Math.Round((z + 60.0) / 140.0 * 32767.0) << 1);
                }
            }
            return store;
        }

        static (DgmTileStore store, ConveyorNetwork net, AutoExcavatorUnit unit, EgoKinematicsEngine engine, ManualExcavatorController ctrl) Machine(float boomSlew)
        {
            var store = Bench();
            var spec = ExcavatorSpec.Bagger288;
            var opts = new MiningOptions { Spec = spec, CutDepth = 6f, FaceRight = false };
            var bench = new List<Vector2> { new Vector2(300, 420), new Vector2(700, 420) };
            var stations = new List<Station> { new Station { Pivot = new Vector2(500, 345), TravelHeading = 0f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } };
            var net = new ConveyorNetwork();
            net.BuildTopology(store, stations[0].Pivot, new List<Vector2> { new Vector2(300, 140), new Vector2(700, 140) }, benchLine: bench, faceOnRight: false);
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec, bench, stations, opts);
            unit.ControlMode = ControlMode.Manual;
            unit.SyncGround(store);
            unit.EnsureManualGeometryInitialized();
            unit.ApplyManualBoomSlew(boomSlew);
            var engine = new EgoKinematicsEngine();
            engine.Attach(unit, 0, store.CaptureHeightSnapshot());
            var ctrl = new ManualExcavatorController();
            ctrl.Attach(unit);
            return (store, net, unit, engine, ctrl);
        }

        [Theory]
        [InlineData(1f, 0f, 0f, 0f)]   // drive
        [InlineData(0f, 1f, 0f, 0f)]   // steer
        [InlineData(0f, 0f, 1f, 0f)]   // slew
        [InlineData(0f, 0f, 0f, 1f)]   // boom down
        [InlineData(0f, 0f, 0f, -1f)]  // boom up
        public void AtRealTime_TheFirstFrameAfterAKeyPressMoves(float drive, float steer, float slew, float pitch)
        {
            var m = Machine(-MathF.PI * 0.5f);   // boom over the flat floor
            var snap = m.store.LatestHeightSnapshot;
            for (int f = 0; f < 7; ++f) m.engine.StepFrame(1f / 60f, 1f, default, snap);
            var before = m.engine.LatestPose;
            var after = m.engine.StepFrame(1f / 60f, 1f, new ManualControlInput { DriveThrottle = drive, Steer = steer, SlewInput = slew, PitchInput = pitch }, snap);
            Assert.True(after.Pos != before.Pos || after.Yaw != before.Yaw || after.BoomSlew != before.BoomSlew || after.BoomPitch != before.BoomPitch);
        }

        [Fact]
        public void InTheFace_TheWheelDigsNoFasterThanTheMachine_AndSaysSo()
        {
            var m = Machine(MathF.PI * 0.5f);   // boom into the face
            m.engine.LimitDigRate = true;
            const float scale = 30f;
            double capacityPerSec = ExcavatorSpec.Bagger288.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0);
            double removed = 0.0, simSeconds = 0.0;
            string reason = "";
            for (int f = 1; f <= 600; ++f) {
                var pose = m.engine.StepFrame(1f / 60f, scale, new ManualControlInput { SlewInput = f < 300 ? 1f : -1f, WheelOn = true }, m.store.LatestHeightSnapshot);
                if (pose.LocalRefusalReason.Contains("full capacity")) reason = pose.LocalRefusalReason;
                simSeconds += scale / 60.0;
                if (f % 30 == 0) {
                    var touched = new HashSet<int>();
                    removed += m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 6f, 0.5f, m.store, m.net, touched).RemovedBankM3;
                    if (touched.Count > 0) m.store.CaptureHeightSnapshot();
                    m.net.Step(6f, _ => null);
                }
            }
            Assert.Equal(300.0, simSeconds, 6);
            Assert.InRange(removed, 0.2 * capacityPerSec * simSeconds, 1.5 * capacityPerSec * simSeconds);
            Assert.Contains("full capacity", reason);
        }

        [Fact]
        public void InTheAir_TheWheelSlewsAtKeySpeed()
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            float start = m.engine.BoomSlew;
            for (int f = 0; f < 120; ++f) m.engine.StepFrame(1f / 60f, 6f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, snap);
            Assert.Equal(ManualExcavatorController.SlewRateRadPerS * 12f, m.engine.BoomSlew - start, 2);
            Assert.Equal(1.0, m.engine.DigRateFraction);
        }

        [Fact]
        public void ReleasingTheKey_SendsTheWholeSwingToTheCutter()
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            for (int f = 0; f < 50; ++f) m.engine.StepFrame(1f / 60f, 1f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, snap);
            m.engine.StepFrame(1f / 60f, 1f, new ManualControlInput { WheelOn = true }, snap);
            var segments = new List<WheelSweepSegment>();
            m.engine.DrainAllSweepSegments("Bagger_1", segments);
            Assert.Equal(m.engine.BoomSlew, segments[^1].EndPose.BoomSlew);
            for (int i = 1; i < segments.Count; ++i)
                Assert.Equal(segments[i - 1].EndPose.BoomSlew, segments[i].StartPose.BoomSlew);
        }

        [Fact]
        public void AfterAnOverhangRefusal_NoSweepReachesPastTheStop()
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            var swing = new ManualControlInput { SlewInput = 1f, WheelOn = true };
            float anchor = m.engine.BoomSlew;
            for (int f = 0; f < 70; ++f) m.engine.StepFrame(1f / 60f, 1f, swing, snap);
            m.engine.DrainAllSweepSegments("Bagger_1", new List<WheelSweepSegment>());
            m.engine.PublishFeedback(new ManualCutFeedback { LastCutRefusedOverhang = true, OverhangRefusalSeq = 1, OverhangRefusedSlewSign = 1, OverhangStopAnchorSlew = anchor });
            for (int f = 0; f < 60; ++f) m.engine.StepFrame(1f / 60f, 1f, swing, snap);
            var after = new List<WheelSweepSegment>();
            m.engine.DrainAllSweepSegments("Bagger_1", after);
            Assert.Equal(anchor, m.engine.BoomSlew);
            foreach (var seg in after) {
                Assert.Equal(anchor, seg.StartPose.BoomSlew);
                Assert.Equal(anchor, seg.EndPose.BoomSlew);
            }
        }

        [Fact]
        public void DrivingAndSwingingInTheFace_BothMove()
        {
            var m = Machine(MathF.PI * 0.5f);
            m.engine.LimitDigRate = true;
            var snap = m.store.LatestHeightSnapshot;
            var startPos = m.engine.Pos;
            float startSlew = m.engine.BoomSlew;
            for (int f = 0; f < 300; ++f) m.engine.StepFrame(1f / 60f, 30f, new ManualControlInput { DriveThrottle = -1f, SlewInput = 1f, WheelOn = true }, snap);
            var p = m.engine.Pos;
            for (int f = 0; f < 300; ++f) m.engine.StepFrame(1f / 60f, 30f, new ManualControlInput { DriveThrottle = 1f, SlewInput = 1f, WheelOn = true }, snap);
            Assert.True(Vector2.Distance(p, m.engine.Pos) > 0.05f, "drive stuck");
            Assert.True(MathF.Abs(m.engine.BoomSlew - startSlew) > 0.01f, "swing stuck");
            Assert.NotEqual(startPos, m.engine.Pos);
        }

        [Fact]
        public void EveryReason_HasASentenceInBothLanguages()
        {
            var reasons = typeof(EgoReasons).GetFields().Where(f => f.IsLiteral && f.FieldType == typeof(string)).Select(f => (string)f.GetRawConstantValue()).ToList();
            Assert.True(reasons.Count >= 17);
            foreach (string r in reasons) {
                string reason = r == EgoReasons.AtCapacityPrefix ? r + " — moving at 7 % of key speed" : r;
                foreach (bool de in new[] { false, true }) {
                    string text = EgoReasons.Text(reason, de);
                    Assert.True(text.EndsWith('.') && text != reason && text.Contains(' '), $"no sentence for '{reason}': '{text}'");
                }
            }
            Assert.Contains("7 %", EgoReasons.Text(EgoReasons.AtCapacityPrefix + " — moving at 7 % of key speed", false));
        }

        [Fact]
        public void AtTheEndStop_TheBoomSaysWhy()
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            EgoPoseHandoff pose = null;
            for (int f = 0; f < 120; ++f) pose = m.engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = -1f }, snap);
            Assert.Equal(EgoReasons.BoomAtTop, pose.LocalRefusalReason);
        }

        [Fact]
        public void SwingingALoweredBoomIntoTheSlope_MarksThePlaceAtTheSlope()
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            for (int f = 0; f < 200; ++f) m.engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = 1f }, snap);
            EgoPoseHandoff pose = null;
            for (int f = 0; f < 600 && pose?.LocalRefusalReason != EgoReasons.BoomCollision; ++f)
                pose = m.engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f }, snap);
            Assert.Equal(EgoReasons.BoomCollision, pose.LocalRefusalReason);
            Assert.NotNull(pose.RefusalSpot);
            Assert.True(pose.RefusalSpot.Value.Y > 400f, $"spot {pose.RefusalSpot}");
        }

        [Fact]
        public void AReasonStaysOnScreenAfterTheKeyIsReleased()
        {
            var hold = new EgoMessageHold();
            var spot = new Vector3(1f, 2f, 3f);
            Assert.Equal(EgoReasons.Slope, hold.Update(EgoReasons.Slope, spot, 10.0));
            Assert.Equal(EgoReasons.Slope, hold.Update("", null, 12.0));
            Assert.Equal(spot, hold.Spot);
            Assert.Equal("", hold.Update("", null, 13.5));
            Assert.Null(hold.Spot);
        }

        [Fact]
        public void AReasonWithoutAPlace_DropsTheMarkerOfAnEarlierOne()
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            EgoPoseHandoff pose = null;
            for (int f = 0; f < 120; ++f) pose = m.engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = -1f }, snap);
            // the wheel cannot be driven south off the map for ever: drive until the edge is reached, with the boom still held up
            for (int f = 0; f < 20000 && pose.LocalRefusalReason != EgoReasons.PitBoundary; ++f)
                pose = m.engine.StepFrame(1f / 60f, 360f, new ManualControlInput { DriveThrottle = -1f, Steer = 0f }, snap);
            pose = m.engine.StepFrame(1f / 60f, 360f, new ManualControlInput { DriveThrottle = -1f, PitchInput = -1f }, snap);
            Assert.Equal(EgoReasons.BoomAtTop, pose.LocalRefusalReason);
            Assert.Null(pose.RefusalSpot);
        }

        static double LoweredM2(DgmTileStore.TerrainHeightSnapshot before, DgmTileStore.TerrainHeightSnapshot after)
        {
            int n = 0;
            for (int y = 300; y < 500; ++y)
                for (int x = 380; x < 620; ++x)
                    if (before.SampleHeight(x + 0.5, y + 0.5) - after.SampleHeight(x + 0.5, y + 0.5) > 0.5f) n++;
            return n;
        }

        [Theory]
        [InlineData(10f, false)]
        [InlineData(60f, false)]
        [InlineData(356f, false)]
        [InlineData(356f, true)]
        public void SwingingThroughTheFace_TheGroundChangesAtOnce(float scale, bool fun)
        {
            var m = Machine(MathF.PI * 0.5f - 0.3f);
            var before = m.store.CaptureHeightSnapshot();
            double removed = 0.0;
            for (int f = 1; f <= 240; ++f) {   // 4 real seconds
                m.engine.StepFrame(1f / 60f, scale, new ManualControlInput { SlewInput = 1f, WheelOn = true, ReallyFunMode = fun }, m.store.LatestHeightSnapshot);
                if (f % 2 == 0) {
                    var touched = new HashSet<int>();
                    removed += m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, scale / 30f, 1f / 30f, m.store, m.net, touched).RemovedBankM3;
                    if (touched.Count > 0) m.store.CaptureHeightSnapshot();
                    m.net.Step(scale / 30f, _ => null);
                }
            }
            Assert.True(removed > 300.0, $"removed {removed:F0} m3");
            Assert.True(LoweredM2(before, m.store.LatestHeightSnapshot) > 50, "the ground did not change");
        }

        [Theory]
        [InlineData(60f)]
        [InlineData(356f)]
        public void WhenTheCutterIsSlow_TheMachineWaits_AndTheQueueStaysShort(float scale)
        {
            var m = Machine(-MathF.PI * 0.5f);
            var snap = m.store.LatestHeightSnapshot;
            m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 1f, 1f / 30f, m.store, m.net, new HashSet<int>());
            var input = new ManualControlInput { SlewInput = 1f, WheelOn = true, ReallyFunMode = true };
            for (int f = 0; f < 600; ++f) m.engine.StepFrame(1f / 60f, scale, input, snap);   // 10 s without a cut
            Assert.Equal(EgoReasons.WaitingForCut, m.engine.ActiveRefusalReason);
            var pending = m.engine.GetPendingOverlaySweeps();
            Assert.InRange(pending.Length, 1, 120);
            float held = m.engine.BoomSlew;
            m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 1f, 1f / 30f, m.store, m.net, new HashSet<int>());
            m.engine.StepFrame(1f / 60f, scale, input, snap);
            Assert.NotEqual(held, m.engine.BoomSlew);
        }

        [Fact]
        public void AFailedCut_BooksNothing_AndTheNextOneWorks()
        {
            var m = Machine(MathF.PI * 0.5f - 0.3f);
            var input = new ManualControlInput { SlewInput = 1f, WheelOn = true };
            ManualStepResult Run()
            {
                for (int f = 0; f < 30; ++f) m.engine.StepFrame(1f / 60f, 10f, input, m.store.LatestHeightSnapshot);
                var r = m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 6f, 0.5f, m.store, m.net, new HashSet<int>());
                m.store.CaptureHeightSnapshot();
                return r;
            }
            Assert.True(Run().RemovedBankM3 > 0.0);
            double booked = m.unit.ManualExcavatedBankM3;
            m.store.ExactWorld.TestHook = (_, _, _, _) => throw new InvalidOperationException("boom");
            var failed = Run();
            Assert.Equal(0.0, failed.RemovedBankM3);
            Assert.Equal(booked, m.unit.ManualExcavatedBankM3);
            Assert.StartsWith(EgoReasons.CutFailedPrefix, failed.RefusalReason);
            Assert.Empty(m.engine.GetPendingOverlaySweeps());
            var second = m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 1f, 0.5f, m.store, m.net, new HashSet<int>());
            Assert.StartsWith(EgoReasons.CutFailedPrefix, second.RefusalReason);
            m.store.ExactWorld.TestHook = null;
            double removed = 0.0;
            for (int i = 0; i < 4; ++i) removed += Run().RemovedBankM3;
            Assert.True(removed > 0.0);
        }

        [Fact]
        public void SwingingOverDugGround_MakesNoMoreCuts()
        {
            var m = Machine(MathF.PI * 0.5f - 0.3f);
            void Swing(float dir, int frames)
            {
                for (int f = 1; f <= frames; ++f) {
                    m.engine.StepFrame(1f / 60f, 30f, new ManualControlInput { SlewInput = dir, WheelOn = true, ReallyFunMode = true }, m.store.LatestHeightSnapshot);
                    if (f % 2 != 0) continue;
                    var touched = new HashSet<int>();
                    m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 1f, 1f / 30f, m.store, m.net, touched);
                    if (touched.Count > 0) m.store.CaptureHeightSnapshot();
                }
            }
            for (int i = 0; i < 2; ++i) { Swing(1f, 40); Swing(-1f, 40); }
            long cuts = m.store.ExactCuts;
            Assert.True(cuts > 0);
            for (int i = 0; i < 6; ++i) { Swing(1f, 40); Swing(-1f, 40); }
            Assert.InRange(m.store.ExactCuts - cuts, 0, 2);
        }


        [Fact]
        public void CreepingIntoTheFace_InSmallPieces_DigsAndIsNotCalledInTheAir()
        {
            var m = Machine(MathF.PI * 0.5f - 0.3f);
            double removed = 0.0;
            var reasons = new List<string>();
            for (int f = 1; f <= 1200; ++f) {   // 20 real seconds at 1x, a worker step per frame pair
                m.engine.StepFrame(1f / 60f, 1f, new ManualControlInput { SlewInput = 1f, WheelOn = true, PreciseMode = true }, m.store.LatestHeightSnapshot);
                if (f % 2 != 0) continue;
                var touched = new HashSet<int>();
                var r = m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 1f / 30f, 1f / 30f, m.store, m.net, touched);
                if (touched.Count > 0) m.store.CaptureHeightSnapshot();
                if (removed > 0.0) reasons.Add(r.RefusalReason);
                removed += r.RemovedBankM3;
            }
            Assert.True(removed > 20.0, $"removed {removed:F0} m3");
            Assert.DoesNotContain(EgoReasons.WheelInAir, reasons);
        }


        [Fact]
        public void SlewingInFreeAir_IsNotCutting()
        {
            var m = Machine(-MathF.PI * 0.5f);
            for (int f = 1; f <= 120; ++f) {
                m.engine.StepFrame(1f / 60f, 6f, new ManualControlInput { SlewInput = 1f, WheelOn = true }, m.store.LatestHeightSnapshot);
                if (f % 2 == 0) m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 0.2f, 1f / 30f, m.store, m.net, new HashSet<int>());
            }
            Assert.False(m.unit.IsCuttingNow);
        }


        [Fact]
        public void LiftingOutOfTheFace_IsNotCutting()
        {
            var m = Machine(MathF.PI * 0.5f - 0.3f);
            bool wasCutting = false;
            for (int f = 1; f <= 1200; ++f) {   // creep into the face for 10 s, then lift the boom
                var input = f <= 600 ? new ManualControlInput { SlewInput = 1f, WheelOn = true, PreciseMode = true }
                    : new ManualControlInput { PitchInput = -1f, WheelOn = true };
                m.engine.StepFrame(1f / 60f, 1f, input, m.store.LatestHeightSnapshot);
                if (f % 2 != 0) continue;
                var touched = new HashSet<int>();
                m.ctrl.ProcessEgoEngineStep(m.unit, m.engine, 1f / 30f, 1f / 30f, m.store, m.net, touched);
                if (touched.Count > 0) m.store.CaptureHeightSnapshot();
                if (f <= 600) wasCutting |= m.unit.IsCuttingNow;
            }
            Assert.True(wasCutting);
            Assert.False(m.unit.IsCuttingNow);
        }

    }
}
