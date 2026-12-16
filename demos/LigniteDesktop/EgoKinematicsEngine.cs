using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary>
    /// Immutable edit request enqueued by the 60 Hz <see cref="EgoKinematicsEngine"/> ONLY when the
    /// bucket wheel sweeps across a full strip and requests a real terrain cut on the simulation thread.
    /// Consumed in strict FIFO sequence order (<see cref="Seq"/>).
    /// </summary>
    public sealed class ManualCutRequest
    {
        public long Seq { get; init; }
        public string UnitId { get; init; } = "";
        public Vector2 Pos { get; init; }
        public float Yaw { get; init; }
        public float BoomPitch { get; init; }
        public double FloorZ { get; init; }
        public float PrevFrontSlew { get; init; }
        public float NextFrontSlew { get; init; }
        public float MidWorld { get; init; }
        public float HalfArc { get; init; }
        public int SlewSign { get; init; }
        public float SimDt { get; init; }
        public float RealDt { get; init; }
        public bool IgnoreBreakdowns { get; init; }
    }

    /// <summary>
    /// Immutable 60 Hz pose snapshot published lock-free from <see cref="EgoKinematicsEngine"/> to the
    /// simulation worker (for conveyor tail tracking, release sync, and MCP telemetry) and to the renderer.
    /// </summary>
    public sealed class EgoPoseHandoff
    {
        public long PoseSeq { get; init; }
        public string UnitId { get; init; } = "";
        public int UnitIndex { get; init; } = -1;
        public Vector2 Pos { get; init; }
        public float Z { get; init; }
        public float Yaw { get; init; }
        public float BoomSlew { get; init; }
        public float BoomPitch { get; init; }
        public float WheelSpin { get; init; }
        public float SpeedMs { get; init; }
        public double GroundSlopeDeg { get; init; }
        public double CrossSlopeDeg { get; init; }
        public float TravelStepM { get; init; }
        public bool WheelOn { get; init; }
        public bool IgnoreBreakdowns { get; init; }
        public string LocalRefusalReason { get; init; } = "";
    }

    /// <summary>
    /// Immutable status feedback published lock-free from the simulation worker back to the 60 Hz
    /// <see cref="EgoKinematicsEngine"/> after processing queued cut requests and wheel-feed metering.
    /// </summary>
    public sealed class ManualCutFeedback
    {
        public long LastProcessedCutSeq { get; init; }
        public bool HasDigBudget { get; init; } = true;
        public bool WheelFeedBusy { get; init; }
        public bool BeltFull { get; init; }
        public bool BeltDisconnected { get; init; }
        public bool IsDown { get; init; }
        public bool LastCutRefusedOverhang { get; init; }
        public int OverhangRefusedSlewSign { get; init; }
        public float OverhangStopAnchorSlew { get; init; }
        public long OverhangRefusalSeq { get; init; }
        public double BeltFillPct { get; init; }
        public double ManualBankM3 { get; init; }
        public double ManualTravelM { get; init; }
        public string SimRefusalReason { get; init; } = "";
    }

    /// <summary>
    /// Decoupled 60 Hz Ego kinematics and camera pose engine.
    /// Reads ONLY an immutable <see cref="DgmTileStore.TerrainHeightSnapshot"/> (zero locks, zero wait
    /// on auto excavators, exact Booleans, belt regrades, or route planning), enforces I1 slope and
    /// cross-slope pre-checks directly on the snapshot, and enqueues <see cref="ManualCutRequest"/>s
    /// in strict FIFO order ONLY when the bucket wheel actually requests a terrain strip cut.
    /// Plain C# with no WPF/DX11 dependency so it is fully unit-testable.
    /// </summary>
    public sealed class EgoKinematicsEngine
    {
        readonly ConcurrentQueue<ManualCutRequest> _cutQueue = new ConcurrentQueue<ManualCutRequest>();
        readonly List<(Vector2 pos, float z, float dist)> _recentTrail = new List<(Vector2, float, float)>();
        const int MaxPendingCutRequests = 8;

        public bool IsActive { get; private set; }
        public string UnitId { get; private set; } = "";
        public int UnitIndex { get; private set; } = -1;
        public ExcavatorSpec Spec { get; private set; }

        public Vector2 Pos { get; private set; }
        public float Z { get; private set; }
        public float Yaw { get; private set; }
        public float BoomSlew { get; private set; }
        public float BoomPitch { get; private set; }
        public float WheelSpin { get; private set; }
        public float SpeedMs { get; private set; }
        public double GroundSlopeDeg { get; private set; }
        public double CrossSlopeDeg { get; private set; }
        public string ActiveRefusalReason { get; private set; } = "";

        float _cutAnchorSlew;
        int _lastSlewSign;
        int _overhangBlockedSign;
        long _seenOverhangRefusalSeq;
        bool _wasWheelOn;
        long _nextCutSeq;
        long _poseSeq;
        float _trailAccumDist;

        EgoPoseHandoff _latestPose;
        ManualCutFeedback _latestFeedback = new ManualCutFeedback();

        public EgoPoseHandoff LatestPose => Volatile.Read(ref _latestPose);
        public ManualCutFeedback LatestFeedback => Volatile.Read(ref _latestFeedback);
        public int PendingCutCount => _cutQueue.Count;
        public long EnqueuedCutCount => Interlocked.Read(ref _nextCutSeq);
        public double LastFrameStepMs { get; private set; }
        public double MaxFrameStepMs { get; private set; }

        public void PublishFeedback(ManualCutFeedback feedback)
        {
            if (feedback != null)
                Volatile.Write(ref _latestFeedback, feedback);
        }

        public void Attach(AutoExcavatorUnit unit, int unitIndex, DgmTileStore.TerrainHeightSnapshot heightSnap)
        {
            if (unit == null) return;
            DrainCutQueue();
            UnitId = unit.Id;
            UnitIndex = unitIndex;
            Spec = unit.Spec ?? ExcavatorSpec.Bagger288;
            Pos = unit.Pos;
            Z = heightSnap != null ? heightSnap.SampleHeight(Pos.X, Pos.Y) : (float)unit.Z;
            Yaw = unit.Yaw;
            BoomSlew = unit.BoomSlew;
            BoomPitch = Math.Clamp(unit.BoomPitch, ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
            WheelSpin = unit.WheelSpin;
            SpeedMs = 0f;
            ActiveRefusalReason = "";
            _cutAnchorSlew = BoomSlew;
            _lastSlewSign = 0;
            _overhangBlockedSign = 0;
            _seenOverhangRefusalSeq = 0;
            _wasWheelOn = false;
            _trailAccumDist = 0f;
            _recentTrail.Clear();
            _recentTrail.Add((Pos, Z, 0f));
            MaxFrameStepMs = 0.0;
            LastFrameStepMs = 0.0;
            Volatile.Write(ref _latestFeedback, new ManualCutFeedback {
                HasDigBudget = unit.HasDigBudget,
                ManualBankM3 = unit.ManualExcavatedBankM3,
                ManualTravelM = unit.ManualTravelM
            });
            IsActive = true;
            PublishPose(wheelOn: false, ignoreBreakdowns: false, travelStepM: 0f);
        }

        public void Detach()
        {
            IsActive = false;
            UnitId = "";
            UnitIndex = -1;
            DrainCutQueue();
            Volatile.Write(ref _latestPose, null);
        }

        public bool TryDequeueCutRequest(out ManualCutRequest req) => _cutQueue.TryDequeue(out req);

        public void DrainCutQueue()
        {
            while (_cutQueue.TryDequeue(out _)) { }
        }

        /// <summary>
        /// Advances Ego kinematics and camera pose by one render frame (<paramref name="realDt"/> seconds)
        /// reading ONLY the immutable <paramref name="heightSnap"/>. Never blocks on the simulation worker.
        /// </summary>
        public EgoPoseHandoff StepFrame(
            float realDt,
            float funSpeedScale,
            ManualControlInput input,
            DgmTileStore.TerrainHeightSnapshot heightSnap)
        {
            if (!IsActive || heightSnap == null) return LatestPose;
            long t0 = Stopwatch.GetTimestamp();

            float safeRealDt = float.IsFinite(realDt) && realDt > 0f ? MathF.Min(0.05f, realDt) : 0.016667f;
            float scale = float.IsFinite(funSpeedScale) ? Math.Clamp(funSpeedScale, 1f, ManualExcavatorController.MaxFunSpeedMultiplier) : 1f;
            float simDt = MathF.Min(1.5f, safeRealDt * scale);

            var fb = Volatile.Read(ref _latestFeedback) ?? new ManualCutFeedback();

            // Apply overhang refusal anchor feedback from sim worker (once per refusal event)
            if (fb.LastCutRefusedOverhang && fb.OverhangRefusalSeq > _seenOverhangRefusalSeq) {
                _seenOverhangRefusalSeq = fb.OverhangRefusalSeq;
                _overhangBlockedSign = fb.OverhangRefusedSlewSign;
                _cutAnchorSlew = fb.OverhangStopAnchorSlew;
                BoomSlew = Wrap(fb.OverhangStopAnchorSlew);
            }

            float throttle = SanitizeAxis(input.DriveThrottle);
            float steer = SanitizeAxis(input.Steer);
            float slewIn = SanitizeAxis(input.SlewInput);
            float pitchIn = SanitizeAxis(input.PitchInput);
            float rateScale = input.PreciseMode ? 0.5f : 1.0f;

            Vector2 curHeading = new Vector2(MathF.Cos(Yaw), MathF.Sin(Yaw));
            double width = Spec?.Width ?? 46.0;
            double lim = Spec?.MaxTravelGradeDeg ?? 3.18;
            double tol = TerrainPlanner.GradeToleranceDeg;
            double maxAllowedGrade = lim + tol;
            double maxAllowedCross = (Spec?.MaxTravelCrossSlopeDeg ?? lim) + tol;

            Z = heightSnap.SampleHeight(Pos.X, Pos.Y);
            GroundSlopeDeg = heightSnap.BaselineGradeDegAt(Pos, curHeading);
            CrossSlopeDeg = heightSnap.CrossSlopeDegAt(Pos, new Vector2(-curHeading.Y, curHeading.X), width);
            SpeedMs = 0f;

            string localRefusal = "";
            float travelStepM = 0f;

            if (fb.IsDown && !input.IgnoreBreakdowns) {
                if (MathF.Abs(throttle) > 1e-3f || MathF.Abs(steer) > 1e-3f || input.WheelOn)
                    localRefusal = "blocked: machine down";
                ActiveRefusalReason = localRefusal;
                var downPose = PublishPose(input.WheelOn, input.IgnoreBreakdowns, 0f);
                RecordTiming(t0);
                return downPose;
            }

            // 1. Crawler travel & steering (strictly pre-checked against I1 on immutable TerrainHeightSnapshot)
            if (MathF.Abs(throttle) >= 0.05f) {
                float speed = throttle * ManualExcavatorController.DriveSpeedMs * rateScale;
                float stepLen = MathF.Abs(speed) * simDt;
                float movingTurnCap = MathF.Max(MathF.Abs(speed) / MathF.Max(10f, ManualExcavatorController.MinTurnRadiusM),
                    ManualExcavatorController.InPlaceTurnRateRadPerS * 0.5f * rateScale);
                float turnRate = steer * MathF.Min(movingTurnCap, ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale) * MathF.Sign(throttle);
                float dYaw = turnRate * simDt;
                float candYaw = Wrap(Yaw + dYaw);
                Vector2 heading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                Vector2 moveDir = speed >= 0f ? heading : -heading;
                Vector2 candPos = Pos + moveDir * stepLen;

                if (candPos.X < ManualExcavatorController.MapBoundaryMarginM || candPos.Y < ManualExcavatorController.MapBoundaryMarginM
                    || candPos.X > heightSnap.WidthMetres - ManualExcavatorController.MapBoundaryMarginM
                    || candPos.Y > heightSnap.HeightMetres - ManualExcavatorController.MapBoundaryMarginM) {
                    localRefusal = "blocked: pit boundary";
                } else if (!CanMoveOnSnapshot(heightSnap, candPos, heading, stepLen, width, maxAllowedGrade, maxAllowedCross, out double candGrade, out double candCross)) {
                    localRefusal = "blocked: slope";
                } else {
                    Pos = candPos;
                    Yaw = candYaw;
                    BoomSlew = Wrap(BoomSlew - dYaw);
                    Z = heightSnap.SampleHeight(Pos.X, Pos.Y);
                    _cutAnchorSlew = BoomSlew;
                    _overhangBlockedSign = 0;
                    SpeedMs = speed;
                    travelStepM = stepLen;
                    GroundSlopeDeg = candGrade;
                    CrossSlopeDeg = candCross;
                    RecordTrail(Pos, Z, stepLen);
                }
            } else if (MathF.Abs(steer) > 1e-4f) {
                float dYaw = steer * ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale * simDt;
                float candYaw = Wrap(Yaw + dYaw);
                Vector2 candHeading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                double newCross = heightSnap.CrossSlopeDegAt(Pos, new Vector2(-candHeading.Y, candHeading.X), width);
                if (newCross > maxAllowedCross && newCross > CrossSlopeDeg + 1e-6) {
                    localRefusal = "blocked: slope";
                } else {
                    Yaw = candYaw;
                    BoomSlew = Wrap(BoomSlew - dYaw);
                    _cutAnchorSlew = BoomSlew;
                    _overhangBlockedSign = 0;
                    CrossSlopeDeg = newCross;
                }
            }

            // 2. Boom hoist pitch
            if (MathF.Abs(pitchIn) > 1e-4f) {
                float dPitch = pitchIn * ManualExcavatorController.BoomPitchRateRadPerS * rateScale * simDt;
                BoomPitch = Math.Clamp(BoomPitch + dPitch, ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
                _overhangBlockedSign = 0;
            }

            // 3. Superstructure slew & wheel-cut request generation
            if (!input.WheelOn) {
                WheelSpin -= MathF.Min(safeRealDt * 1.2f, MathF.Max(safeRealDt * 0.25f, simDt * 0.08f));
                if (MathF.Abs(slewIn) > 1e-4f) {
                    float dSlew = slewIn * ManualExcavatorController.SlewRateRadPerS * rateScale * simDt;
                    BoomSlew = Wrap(BoomSlew + dSlew);
                }
                _cutAnchorSlew = BoomSlew;
                _lastSlewSign = 0;
                _overhangBlockedSign = 0;
                _wasWheelOn = false;
                ActiveRefusalReason = !string.IsNullOrEmpty(localRefusal) ? localRefusal
                    : (fb.BeltFull ? "blocked: belt full" : "");
                var airPose = PublishPose(wheelOn: false, input.IgnoreBreakdowns, travelStepM);
                RecordTiming(t0);
                return airPose;
            }

            if (!_wasWheelOn) {
                _cutAnchorSlew = BoomSlew;
                _lastSlewSign = 0;
                _wasWheelOn = true;
            }

            WheelSpin -= MathF.Min(safeRealDt * 7.5f, MathF.Max(safeRealDt * 1.1f, simDt * 0.35f));

            if (fb.BeltDisconnected) {
                ActiveRefusalReason = "blocked: belt disconnected";
                var pose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, travelStepM);
                RecordTiming(t0);
                return pose;
            }
            if (fb.BeltFull) {
                ActiveRefusalReason = "blocked: belt full";
                var pose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, travelStepM);
                RecordTiming(t0);
                return pose;
            }
            if (fb.WheelFeedBusy || !fb.HasDigBudget) {
                ActiveRefusalReason = "digesting cut (capacity limit)";
                var pose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, travelStepM);
                RecordTiming(t0);
                return pose;
            }

            if (MathF.Abs(slewIn) > 1e-4f) {
                int slewSign = slewIn > 0f ? 1 : -1;
                if (_lastSlewSign != 0 && _lastSlewSign != slewSign) {
                    _cutAnchorSlew = BoomSlew;
                    _overhangBlockedSign = 0;
                }
                _lastSlewSign = slewSign;

                if (_overhangBlockedSign == slewSign) {
                    localRefusal = "blocked: would leave an overhang";
                } else {
                    float maxSlewAdvance = MathF.Abs(slewIn) * ManualExcavatorController.SlewRateRadPerS * rateScale * simDt;
                    float curOffset = Wrap(BoomSlew - _cutAnchorSlew);
                    float delta = curOffset + slewSign * maxSlewAdvance;
                    float proposed = Wrap(_cutAnchorSlew + delta);

                    if (MathF.Abs(delta) + 1e-6f < ManualExcavatorController.MinStripAngleRadF || MathF.Sign(delta) != slewSign) {
                        BoomSlew = proposed;
                    } else if (_cutQueue.Count < MaxPendingCutRequests) {
                        // Enqueue a real cut request for the simulation worker; advance anchor & boom smoothly
                        float prevFront = _cutAnchorSlew;
                        float nextFrontUnwrapped = prevFront + slewSign * ManualExcavatorController.MinStripAngleRadF;
                        float nextFront = Wrap(nextFrontUnwrapped);
                        float a0 = MathF.Min(prevFront, nextFrontUnwrapped) - ManualExcavatorController.StripOverlapRad;
                        float a1 = MathF.Max(prevFront, nextFrontUnwrapped) + ManualExcavatorController.StripOverlapRad;
                        float midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                        float halfArc = MathF.Max(ManualExcavatorController.MinStripHalfArcRad, 0.5f * (a1 - a0));
                        double floorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
                        long seq = Interlocked.Increment(ref _nextCutSeq);
                        _cutQueue.Enqueue(new ManualCutRequest {
                            Seq = seq,
                            UnitId = UnitId,
                            Pos = Pos,
                            Yaw = Yaw,
                            BoomPitch = BoomPitch,
                            FloorZ = floorZ,
                            PrevFrontSlew = prevFront,
                            NextFrontSlew = nextFront,
                            MidWorld = midWorld,
                            HalfArc = halfArc,
                            SlewSign = slewSign,
                            SimDt = simDt,
                            RealDt = safeRealDt,
                            IgnoreBreakdowns = input.IgnoreBreakdowns
                        });
                        _cutAnchorSlew = nextFront;
                        BoomSlew = nextFront;
                    } else {
                        localRefusal = "digesting cut (capacity limit)";
                    }
                }
            }

            ActiveRefusalReason = !string.IsNullOrEmpty(localRefusal) ? localRefusal : (fb.SimRefusalReason ?? "");
            var finalPose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, travelStepM);
            RecordTiming(t0);
            return finalPose;
        }

        bool CanMoveOnSnapshot(
            DgmTileStore.TerrainHeightSnapshot snap,
            Vector2 candPos,
            Vector2 heading,
            float stepLen,
            double width,
            double maxAllowedGrade,
            double maxAllowedCross,
            out double candGrade,
            out double candCross)
        {
            double curLocalGrade = snap.BaselineGradeDegAt(Pos, heading);
            candGrade = snap.BaselineGradeDegAt(candPos, heading);
            if (candGrade > maxAllowedGrade && candGrade > curLocalGrade + 1e-6) {
                candCross = CrossSlopeDeg;
                return false;
            }

            Vector2 normal = new Vector2(-heading.Y, heading.X);
            double curCross = snap.CrossSlopeDegAt(Pos, normal, width);
            candCross = snap.CrossSlopeDegAt(candPos, normal, width);
            if (candCross > maxAllowedCross && candCross > curCross + 1e-6)
                return false;

            // Check 50 m recent-travel baseline window (mirrors MineInvariants.CrawlerGradeOnTheGround)
            float candZ = snap.SampleHeight(candPos.X, candPos.Y);
            float candDist = _trailAccumDist + stepLen;
            for (int i = _recentTrail.Count - 1; i >= 0; --i) {
                float d = candDist - _recentTrail[i].dist;
                if (d >= TerrainPlanner.GradeBaselineM) {
                    double chord = Vector2.Distance(candPos, _recentTrail[i].pos);
                    if (chord >= TerrainPlanner.GradeBaselineM * 0.5) {
                        double g = Math.Atan(Math.Abs(candZ - _recentTrail[i].z) / chord) * 180.0 / Math.PI;
                        if (g > maxAllowedGrade) return false;
                    }
                    break;
                }
            }
            return true;
        }

        void RecordTrail(Vector2 pos, float z, float stepLen)
        {
            _trailAccumDist += stepLen;
            _recentTrail.Add((pos, z, _trailAccumDist));
            while (_recentTrail.Count > 256 && _trailAccumDist - _recentTrail[0].dist > TerrainPlanner.GradeBaselineM * 3.0f)
                _recentTrail.RemoveAt(0);
        }

        EgoPoseHandoff PublishPose(bool wheelOn, bool ignoreBreakdowns, float travelStepM)
        {
            var pose = new EgoPoseHandoff {
                PoseSeq = Interlocked.Increment(ref _poseSeq),
                UnitId = UnitId,
                UnitIndex = UnitIndex,
                Pos = Pos,
                Z = Z,
                Yaw = Yaw,
                BoomSlew = BoomSlew,
                BoomPitch = BoomPitch,
                WheelSpin = WheelSpin,
                SpeedMs = SpeedMs,
                GroundSlopeDeg = GroundSlopeDeg,
                CrossSlopeDeg = CrossSlopeDeg,
                TravelStepM = travelStepM,
                WheelOn = wheelOn,
                IgnoreBreakdowns = ignoreBreakdowns,
                LocalRefusalReason = ActiveRefusalReason
            };
            Volatile.Write(ref _latestPose, pose);
            return pose;
        }

        void RecordTiming(long startTicks)
        {
            double ms = (Stopwatch.GetTimestamp() - startTicks) * 1000.0 / Stopwatch.Frequency;
            LastFrameStepMs = ms;
            if (ms > MaxFrameStepMs) MaxFrameStepMs = ms;
        }

        static float SanitizeAxis(float v) => float.IsFinite(v) ? Math.Clamp(v, -1f, 1f) : 0f;

        static float Wrap(float a)
        {
            if (!float.IsFinite(a)) return 0f;
            float r = MathF.IEEERemainder(a, 2f * MathF.PI);
            if (r > MathF.PI) r -= 2f * MathF.PI;
            else if (r < -MathF.PI) r += 2f * MathF.PI;
            return r;
        }
    }
}
