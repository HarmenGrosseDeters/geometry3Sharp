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
        public bool ReallyFunMode { get; init; }
    }

    /// <summary>
    /// Immutable support-dozer planum-grading request enqueued when Ego driving traverses a minor
    /// planum micro-slope (3.7..8.5 deg, &lt;= 3.5 m step) so dozers smooth the travel strip to &lt;= 2.8 deg
    /// and book earthwork honestly while keeping genuine bench walls (&gt; 8.5 deg) impassable.
    /// </summary>
    public sealed class ManualPlanumGradeRequest
    {
        public long Seq { get; init; }
        public string UnitId { get; init; } = "";
        public Vector2 FromPos { get; init; }
        public Vector2 ToPos { get; init; }
        public double FromZ { get; init; }
        public double ToZ { get; init; }
        public double HalfWidthM { get; init; }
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
        public bool ReallyFunMode { get; init; }
        public string LocalRefusalReason { get; init; } = "";
        public string LookaheadText { get; init; } = "";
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
        public double RemainingDigestBankM3 { get; init; }
        public double ActiveStripBankM3 { get; init; }
        public double CapBankPerSec { get; init; }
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
        /// <summary> Maximum planum micro-slope (degrees) that support dozers can smooth ahead of the crawlers; steeper slopes are genuine bench walls and strictly refused. </summary>
        public const double MaxDozerMicroSlopeDeg = 8.5;
        /// <summary> Maximum vertical elevation step (m) across the crawler footprint that support dozers can smooth on a planum. </summary>
        public const double MaxDozerStepM = 3.5;
        /// <summary> Target smooth grade (degrees) graded by the support dozers (strictly below Bagger 288's 3.18 deg I1 limit). </summary>
        public const double DozerTargetGradeDeg = 2.6;

        readonly ConcurrentQueue<ManualCutRequest> _cutQueue = new ConcurrentQueue<ManualCutRequest>();
        readonly ConcurrentQueue<ManualPlanumGradeRequest> _planumGradeQueue = new ConcurrentQueue<ManualPlanumGradeRequest>();
        readonly List<(Vector2 pos, float z, float dist)> _recentTrail = new List<(Vector2, float, float)>();
        const int MaxPendingCutRequests = 16;
        const int MaxPendingPlanumRequests = 4;

        public bool IsActive { get; private set; }
        public bool AutoPlanumAssist { get; set; } = true;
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
        public string LookaheadText { get; private set; } = "";

        float _cutAnchorSlew;
        float _activeStripStartSlew;
        float _activeStripEndSlew;
        int _activeStripSign;
        Vector2 _lastCutPos;
        float _lastCutPitch;
        Vector2 _lastDozerGradePos;
        int _lastSlewSign;
        int _overhangBlockedSign;
        long _seenOverhangRefusalSeq;
        bool _wasWheelOn;
        long _nextCutSeq;
        long _inFlightCutSeq;
        long _nextPlanumSeq;
        long _poseSeq;
        float _trailAccumDist;

        EgoPoseHandoff _latestPose;
        ManualCutFeedback _latestFeedback = new ManualCutFeedback();

        public EgoPoseHandoff LatestPose => Volatile.Read(ref _latestPose);
        public ManualCutFeedback LatestFeedback => Volatile.Read(ref _latestFeedback);
        public int PendingCutCount => _cutQueue.Count;
        public long EnqueuedCutCount => Interlocked.Read(ref _nextCutSeq);
        public int PendingPlanumGradeCount => _planumGradeQueue.Count;
        public long EnqueuedPlanumGradeCount => Interlocked.Read(ref _nextPlanumSeq);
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
            DrainPlanumGradeQueue();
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
            LookaheadText = "";
            _cutAnchorSlew = BoomSlew;
            _activeStripStartSlew = BoomSlew;
            _activeStripEndSlew = BoomSlew;
            _activeStripSign = 0;
            _lastCutPos = Pos;
            _lastCutPitch = BoomPitch;
            _lastDozerGradePos = new Vector2(float.NaN, float.NaN);
            _lastSlewSign = 0;
            _overhangBlockedSign = 0;
            _seenOverhangRefusalSeq = 0;
            long curSeq = Interlocked.Read(ref _nextCutSeq);
            _inFlightCutSeq = curSeq;
            _wasWheelOn = false;
            _trailAccumDist = 0f;
            _recentTrail.Clear();
            _recentTrail.Add((Pos, Z, 0f));
            MaxFrameStepMs = 0.0;
            LastFrameStepMs = 0.0;
            Volatile.Write(ref _latestFeedback, new ManualCutFeedback {
                LastProcessedCutSeq = curSeq,
                HasDigBudget = true,
                ManualBankM3 = unit.ManualExcavatedBankM3,
                ManualTravelM = unit.ManualTravelM
            });
            IsActive = true;
            PublishPose(wheelOn: false, ignoreBreakdowns: false, reallyFunMode: false, travelStepM: 0f);
        }

        public void Detach()
        {
            IsActive = false;
            UnitId = "";
            UnitIndex = -1;
            DrainCutQueue();
            DrainPlanumGradeQueue();
            Volatile.Write(ref _latestPose, null);
        }

        public bool TryDequeueCutRequest(out ManualCutRequest req) => _cutQueue.TryDequeue(out req);
        public bool TryDequeuePlanumGradeRequest(out ManualPlanumGradeRequest req) => _planumGradeQueue.TryDequeue(out req);

        public void DrainCutQueue()
        {
            while (_cutQueue.TryDequeue(out _)) { }
        }

        public void DrainPlanumGradeQueue()
        {
            while (_planumGradeQueue.TryDequeue(out _)) { }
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
            float simDt = MathF.Min(12.0f, safeRealDt * scale);

            var fb = Volatile.Read(ref _latestFeedback) ?? new ManualCutFeedback();

            bool reallyFun = input.ReallyFunMode;
            // Apply overhang refusal anchor feedback from sim worker (once per refusal event, skipped in REALLY Fun Mode)
            if (!reallyFun && fb.LastCutRefusedOverhang && fb.OverhangRefusalSeq > _seenOverhangRefusalSeq) {
                _seenOverhangRefusalSeq = fb.OverhangRefusalSeq;
                _overhangBlockedSign = fb.OverhangRefusedSlewSign;
                _cutAnchorSlew = fb.OverhangStopAnchorSlew;
                BoomSlew = Wrap(fb.OverhangStopAnchorSlew);
            }
            if (reallyFun) _overhangBlockedSign = 0;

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
            heightSnap.FootprintPlaneSlope(Pos, curHeading, width, out double curFootLong, out double curFootCross, out _, out _);
            GroundSlopeDeg = curFootLong;
            CrossSlopeDeg = curFootCross;
            SpeedMs = 0f;

            string localRefusal = "";
            float travelStepM = 0f;
            bool dozerGradingNow = false;

            if (!reallyFun && fb.IsDown && !input.IgnoreBreakdowns) {
                if (MathF.Abs(throttle) > 1e-3f || MathF.Abs(steer) > 1e-3f || input.WheelOn)
                    localRefusal = "blocked: machine down";
                ActiveRefusalReason = localRefusal;
                var downPose = PublishPose(input.WheelOn, input.IgnoreBreakdowns, reallyFun, 0f);
                RecordTiming(t0);
                return downPose;
            }

            // 1. Crawler travel & steering using 46 m x 46 m footprint least-squares plane + support-dozer micro-planum assist
            // Sub-step into <= 1.5 s chunks so high fun-speed (up to 360x -> 6..12 s/frame) stays accurate and never skips a wall.
            int driveSubs = Math.Clamp((int)MathF.Ceiling(simDt / 1.5f), 1, 8);
            float driveSubDt = simDt / driveSubs;
            if (MathF.Abs(throttle) >= 0.05f) {
                for (int s = 0; s < driveSubs; ++s) {
                    float speed = throttle * ManualExcavatorController.DriveSpeedMs * rateScale;
                    float stepLen = MathF.Abs(speed) * driveSubDt;
                    float movingTurnCap = MathF.Max(MathF.Abs(speed) / MathF.Max(10f, ManualExcavatorController.MinTurnRadiusM),
                        ManualExcavatorController.InPlaceTurnRateRadPerS * 0.5f * rateScale);
                    float turnRate = steer * MathF.Min(movingTurnCap, ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale) * MathF.Sign(throttle);
                    float dYaw = turnRate * driveSubDt;
                    float candYaw = Wrap(Yaw + dYaw);
                    Vector2 heading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                    Vector2 moveDir = speed >= 0f ? heading : -heading;
                    Vector2 candPos = Pos + moveDir * stepLen;

                    if (candPos.X < ManualExcavatorController.MapBoundaryMarginM || candPos.Y < ManualExcavatorController.MapBoundaryMarginM
                        || candPos.X > heightSnap.WidthMetres - ManualExcavatorController.MapBoundaryMarginM
                        || candPos.Y > heightSnap.HeightMetres - ManualExcavatorController.MapBoundaryMarginM) {
                        localRefusal = "blocked: pit boundary";
                        break;
                    }
                    double candGrade, candCross;
                    if (reallyFun) {
                        heightSnap.FootprintPlaneSlope(candPos, heading, width, out candGrade, out candCross, out _, out _);
                    } else {
                        int verdict = EvaluateDriveOnSnapshot(heightSnap, candPos, heading, moveDir, stepLen, width, maxAllowedGrade, maxAllowedCross,
                            out candGrade, out candCross, out double candZMean);
                        if (verdict == 0) {
                            localRefusal = "blocked: slope";
                            break;
                        }
                        // Prevent ramming a lowered non-spinning bucket wheel straight into a slope while Wheel OFF
                        if (!input.WheelOn) {
                            float candWorldAng = Wrap(candYaw + Wrap(BoomSlew - dYaw));
                            float curWorldAng = Wrap(Yaw + BoomSlew);
                            double curWheelPeak = SampleWheelTerrainPeak(heightSnap, Pos, curWorldAng, BoomPitch, Spec);
                            double candWheelPeak = SampleWheelTerrainPeak(heightSnap, candPos, candWorldAng, BoomPitch, Spec);
                            float candGroundZ = heightSnap.SampleHeight(candPos.X, candPos.Y);
                            double candFloorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, candGroundZ, BoomPitch);
                            if (candWheelPeak > candFloorZ + 2.0 && candWheelPeak > curWheelPeak + 0.25) {
                                localRefusal = "boom would hit terrain — lift boom ↑ or turn Wheel ON (Space)";
                                break;
                            }
                        }
                        if (verdict == 2) {
                            // Minor planum micro-slope (3.7..8.5 deg, <= 3.5 m): support dozer grades a smooth <= 2.6 deg strip ahead
                            dozerGradingNow = true;
                            speed *= 0.75f;
                            stepLen = MathF.Abs(speed) * driveSubDt;
                            candPos = Pos + moveDir * stepLen;
                            TryEnqueuePlanumGrade(Pos, moveDir, Z, candZMean, width);
                        }
                    }
                    Pos = candPos;
                    Yaw = candYaw;
                    BoomSlew = Wrap(BoomSlew - dYaw);
                    Z = heightSnap.SampleHeight(Pos.X, Pos.Y);
                    _cutAnchorSlew = BoomSlew;
                    _overhangBlockedSign = 0;
                    SpeedMs = speed;
                    travelStepM += stepLen;
                    GroundSlopeDeg = candGrade;
                    CrossSlopeDeg = candCross;
                    RecordTrail(Pos, Z, stepLen);
                }
            } else if (MathF.Abs(steer) > 1e-4f) {
                for (int s = 0; s < driveSubs; ++s) {
                    float dYaw = steer * ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale * driveSubDt;
                    float candYaw = Wrap(Yaw + dYaw);
                    Vector2 candHeading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                    heightSnap.FootprintPlaneSlope(Pos, candHeading, width, out _, out double newCross, out _, out _);
                    if (!reallyFun && newCross > maxAllowedCross && newCross > CrossSlopeDeg + 1e-6 && (!AutoPlanumAssist || newCross > MaxDozerMicroSlopeDeg)) {
                        localRefusal = "blocked: slope";
                        break;
                    }
                    Yaw = candYaw;
                    BoomSlew = Wrap(BoomSlew - dYaw);
                    _cutAnchorSlew = BoomSlew;
                    _overhangBlockedSign = 0;
                    CrossSlopeDeg = newCross;
                }
            }

            // Compute 60 m forward terrain lookahead along crawler heading for operator HUD guidance
            LookaheadText = reallyFun
                ? "REALLY FUN: no limits (drive & dig anywhere)"
                : ComputeLookaheadSummary(heightSnap, Pos, new Vector2(MathF.Cos(Yaw), MathF.Sin(Yaw)), width, maxAllowedGrade, dozerGradingNow);

            double maxTerraceBiteM = Math.Max(12.0, (Spec?.Wheel ?? 21.6) * 0.85);
            double curWheelWorldAngle = Wrap(Yaw + BoomSlew);
            double curWheelPeakZ = SampleWheelTerrainPeak(heightSnap, Pos, (float)curWheelWorldAngle, BoomPitch, Spec);

            // 2. Boom hoist pitch with physical terrain collision (clipping) in Realistic Mode:
            //    - Wheel OFF: boom stops on terrain surface (cannot sink through solid rock).
            //    - Wheel ON: boom dips at most one physical terrace bite (~0.85x wheel diameter) below the terrain surface,
            //      guiding natural top-down terrace slicing and preventing accidental deep undercuts.
            //    - Lifting UP (pitchIn < 0) is ALWAYS allowed so the operator can never be trapped.
            if (MathF.Abs(pitchIn) > 1e-4f) {
                float dPitch = pitchIn * ManualExcavatorController.BoomPitchRateRadPerS * rateScale * simDt;
                float candPitch = Math.Clamp(BoomPitch + dPitch, ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
                if (dPitch < 0f && _cutQueue.Count > 0) {
                    // Lifting the boom UP immediately cancels any un-executed queued cuts so stale cuts never fire after raising the wheel
                    DrainCutQueue();
                    _inFlightCutSeq = Interlocked.Read(ref _nextCutSeq);
                }
                if (!reallyFun && dPitch > 0f) {
                    double curFloorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
                    double candFloorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, candPitch);
                    double minAllowedFloorZ = input.WheelOn ? (curWheelPeakZ - maxTerraceBiteM) : (curWheelPeakZ - 0.5);
                    if (candFloorZ < minAllowedFloorZ) {
                        if (curFloorZ > minAllowedFloorZ + 0.05) {
                            float contactPitch = BoomPitchForFloorZ(Spec, Z, minAllowedFloorZ);
                            BoomPitch = Math.Clamp(MathF.Max(BoomPitch, contactPitch), ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
                        }
                        localRefusal = input.WheelOn
                            ? "terrace depth limit — slew ←/→ to clear upper layer first"
                            : "boom resting on terrain — turn Wheel ON (Space) to cut";
                    } else {
                        BoomPitch = candPitch;
                    }
                } else {
                    BoomPitch = candPitch;
                }
                _overhangBlockedSign = 0;
            }

            // 3. Superstructure slew & wheel-cut request generation (with lateral terrain clipping in Realistic Mode)
            if (!input.WheelOn) {
                if (_cutQueue.Count > 0) {
                    DrainCutQueue();
                    _inFlightCutSeq = Interlocked.Read(ref _nextCutSeq);
                }
                WheelSpin -= MathF.Min(safeRealDt * 1.2f, MathF.Max(safeRealDt * 0.25f, simDt * 0.08f));
                if (MathF.Abs(slewIn) > 1e-4f) {
                    int slewSign = slewIn > 0f ? 1 : -1;
                    float dSlew = slewIn * ManualExcavatorController.SlewRateRadPerS * rateScale * simDt;
                    float candSlew = Wrap(BoomSlew + dSlew);
                    if (!reallyFun) {
                        double curFloorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
                        float probeAng = Wrap(Yaw + candSlew + slewSign * 0.06f);
                        double nextWheelPeakZ = SampleWheelTerrainPeak(heightSnap, Pos, probeAng, BoomPitch, Spec);
                        if (nextWheelPeakZ > curFloorZ + 1.5 && nextWheelPeakZ >= curWheelPeakZ - 0.5) {
                            localRefusal = "boom collision — lift boom ↑ or turn Wheel ON (Space)";
                        } else {
                            BoomSlew = candSlew;
                        }
                    } else {
                        BoomSlew = candSlew;
                    }
                }
                _cutAnchorSlew = BoomSlew;
                _lastCutPos = Pos;
                _lastCutPitch = BoomPitch;
                _lastSlewSign = 0;
                _overhangBlockedSign = 0;
                _wasWheelOn = false;
                ActiveRefusalReason = !string.IsNullOrEmpty(localRefusal) ? localRefusal
                    : (!reallyFun && fb.BeltFull ? "blocked: belt full" : "");
                var airPose = PublishPose(wheelOn: false, input.IgnoreBreakdowns, reallyFun, travelStepM);
                RecordTiming(t0);
                return airPose;
            }

            bool justEngagedWheel = !_wasWheelOn;
            if (justEngagedWheel) {
                _cutAnchorSlew = BoomSlew;
                _lastCutPos = Pos;
                _lastCutPitch = BoomPitch;
                _lastSlewSign = 0;
                _wasWheelOn = true;
            }

            WheelSpin -= MathF.Min(safeRealDt * 7.5f, MathF.Max(safeRealDt * 1.1f, simDt * 0.35f));

            double activeFloorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
            bool wheelTouchingRockAhead = false;
            if (!reallyFun && MathF.Abs(slewIn) > 1e-4f) {
                int sDir = slewIn > 0f ? 1 : -1;
                double aheadPeak = SampleWheelTerrainPeak(heightSnap, Pos, Wrap(Yaw + BoomSlew + sDir * 0.07f), BoomPitch, Spec);
                wheelTouchingRockAhead = aheadPeak > activeFloorZ + 0.5;
            }

            if (!reallyFun) {
                if (fb.BeltDisconnected) {
                    ActiveRefusalReason = "blocked: belt disconnected";
                    var pose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, false, travelStepM);
                    RecordTiming(t0);
                    return pose;
                }
                if (fb.BeltFull) {
                    ActiveRefusalReason = "blocked: belt full";
                    var pose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, false, travelStepM);
                    RecordTiming(t0);
                    return pose;
                }
                // While actively chewing a cut at 100% nameplate capacity against rock, glide BoomSlew smoothly across
                // the active strip (matching Auto Mode) and show live cutting progress instead of freezing with an error.
                // Swinging away into empty air remains immediately free!
                if ((fb.WheelFeedBusy || !fb.HasDigBudget) && (MathF.Abs(slewIn) <= 1e-4f || wheelTouchingRockAhead)) {
                    double rem = Math.Max(0.0, fb.RemainingDigestBankM3);
                    double tot = Math.Max(1.0, fb.ActiveStripBankM3);
                    float frac = Math.Clamp(1f - (float)(rem / tot), 0f, 1f);
                    if (_activeStripSign != 0 && MathF.Abs(Wrap(_activeStripEndSlew - _activeStripStartSlew)) > 1e-4f) {
                        float stripSpan = Wrap(_activeStripEndSlew - _activeStripStartSlew);
                        float targetVis = Wrap(_activeStripStartSlew + stripSpan * frac);
                        float stepVis = Wrap(targetVis - BoomSlew);
                        if (MathF.Sign(stepVis) == _activeStripSign)
                            BoomSlew = targetVis;
                    }
                    int pct = Math.Clamp((int)Math.Round(frac * 100.0), 0, 99);
                    double cap = fb.CapBankPerSec > 1e-3 && !double.IsInfinity(fb.CapBankPerSec) ? fb.CapBankPerSec : 2.22;
                    double etaReal = rem / (cap * Math.Max(1.0, scale));
                    ActiveRefusalReason = FormattableString.Invariant($"Cutting {pct}% (~{etaReal:F1}s at {scale:F0}x)");
                    var pose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, false, travelStepM);
                    RecordTiming(t0);
                    return pose;
                }
            }

            // 1-in-flight gate in Realistic Mode: NEVER queue a pile of stale cuts ahead of the sim worker
            // (which previously fired seconds later at an old boom angle -> "stark versetzt" rendering).
            bool realisticCutInFlight = !reallyFun && fb.LastProcessedCutSeq < _inFlightCutSeq;

            bool enqueuedCutThisFrame = false;
            if (MathF.Abs(slewIn) > 1e-4f) {
                int slewSign = slewIn > 0f ? 1 : -1;
                if (_lastSlewSign != 0 && _lastSlewSign != slewSign) {
                    _cutAnchorSlew = BoomSlew;
                    _overhangBlockedSign = 0;
                }
                _lastSlewSign = slewSign;

                if (reallyFun) {
                    // REALLY Fun Mode: merge the entire frame's continuous swept arc into ONE seamless cut request
                    // with generous 0.016 rad overlap (~1.4 m at r=88 m) and keep queue depth <= 2 so terrain stays locked under the live wheel!
                    float maxSlewAdvance = MathF.Abs(slewIn) * ManualExcavatorController.SlewRateRadPerS * rateScale * simDt;
                    float prevFront = BoomSlew;
                    float nextFrontUnwrapped = prevFront + slewSign * maxSlewAdvance;
                    float nextFront = Wrap(nextFrontUnwrapped);
                    BoomSlew = nextFront;
                    _cutAnchorSlew = nextFront;
                    if (_cutQueue.Count < 2) {
                        const float freePlayOverlapRad = 0.016f;
                        float a0 = MathF.Min(prevFront, nextFrontUnwrapped) - freePlayOverlapRad;
                        float a1 = MathF.Max(prevFront, nextFrontUnwrapped) + freePlayOverlapRad;
                        float midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                        float halfArc = MathF.Max(ManualExcavatorController.MinStripAngleRadF * 0.75f, 0.5f * (a1 - a0));
                        EnqueueCutRequest(prevFront, nextFront, midWorld, halfArc, slewSign, simDt, safeRealDt, input.IgnoreBreakdowns, reallyFunMode: true);
                        enqueuedCutThisFrame = true;
                    }
                } else if (_overhangBlockedSign == slewSign) {
                    localRefusal = "blocked: face above reach / overhang (raise boom ↑ or reverse slew)";
                } else {
                    // Realistic lateral terrain clipping while Wheel ON:
                    // Refuse swinging into a wall taller than a safe terrace/reach height before burying the boom
                    float probeAng = Wrap(Yaw + BoomSlew + slewSign * 0.07f);
                    double nextWheelPeakZ = SampleWheelTerrainPeak(heightSnap, Pos, probeAng, BoomPitch, Spec);
                    double maxSafeWallAboveFloor = Math.Max(maxTerraceBiteM * 1.45, 26.0);
                    double maxReachAbsZ = Z + (Spec?.MaxBench ?? 38.88) + 0.5;
                    bool wallTooTallAhead = (nextWheelPeakZ > activeFloorZ + maxSafeWallAboveFloor || nextWheelPeakZ > maxReachAbsZ)
                        && nextWheelPeakZ >= curWheelPeakZ - 0.5;

                    if (wallTooTallAhead) {
                        localRefusal = "wall too tall at this height — lift boom ↑ to cut top-down";
                    } else {
                        bool bitingRock = nextWheelPeakZ > activeFloorZ + 0.5;
                        // Gentle tactile cutting resistance (0.65x slew speed) when actively biting solid rock vs free air
                        float contactScale = bitingRock ? 0.65f : 1.0f;
                        float maxSlewAdvance = MathF.Abs(slewIn) * ManualExcavatorController.SlewRateRadPerS * rateScale * contactScale * simDt;
                        float curOffset = Wrap(BoomSlew - _cutAnchorSlew);
                        float delta = curOffset + slewSign * maxSlewAdvance;
                        float proposed = Wrap(_cutAnchorSlew + delta);

                        if (fb.WheelFeedBusy || !fb.HasDigBudget) {
                            // Swinging through empty air while digesting a previous cut: move smoothly without enqueuing cuts
                            BoomSlew = proposed;
                            _cutAnchorSlew = BoomSlew;
                        } else if (realisticCutInFlight) {
                            // Wait cleanly for the single in-flight ExactBoolean cut to finish before advancing/queuing another
                            // (prevents out-of-sync boom/cut drift while in-flight, ~30-90 ms).
                            if (!bitingRock) {
                                BoomSlew = proposed;
                                _cutAnchorSlew = BoomSlew;
                            }
                        } else if (MathF.Abs(delta) + 1e-6f < ManualExcavatorController.MinStripAngleRadF || MathF.Sign(delta) != slewSign) {
                            BoomSlew = proposed;
                        } else {
                            // Enqueue AT MOST 1 strip at a time in Realistic Mode so BoomSlew and ExactBoolean stay tightly synchronized
                            float prevFront = _cutAnchorSlew;
                            float nextFrontUnwrapped = prevFront + slewSign * ManualExcavatorController.MinStripAngleRadF;
                            float nextFront = Wrap(nextFrontUnwrapped);
                            float a0 = MathF.Min(prevFront, nextFrontUnwrapped) - ManualExcavatorController.StripOverlapRad;
                            float a1 = MathF.Max(prevFront, nextFrontUnwrapped) + ManualExcavatorController.StripOverlapRad;
                            float midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                            float halfArc = MathF.Max(ManualExcavatorController.MinStripHalfArcRad, 0.5f * (a1 - a0));
                            EnqueueCutRequest(prevFront, nextFront, midWorld, halfArc, slewSign, simDt, safeRealDt, input.IgnoreBreakdowns, reallyFunMode: false);
                            _cutAnchorSlew = nextFront;
                            _activeStripStartSlew = prevFront;
                            _activeStripEndSlew = nextFront;
                            _activeStripSign = slewSign;
                            // When biting rock, let smooth digest interpolation carry BoomSlew across [prevFront..nextFront];
                            // in empty air, advance immediately.
                            if (!bitingRock)
                                BoomSlew = nextFront;
                            enqueuedCutThisFrame = true;
                        }
                    }
                }
            }

            // Also cut when engaging the wheel against a face, driving forward/backward into a face, or hoisting/dipping the boom into a face
            int queueCap = reallyFun ? 2 : 1;
            if (!enqueuedCutThisFrame && !realisticCutInFlight && _cutQueue.Count < queueCap) {
                float moveThresh = reallyFun ? 1.5f : 2.0f;
                float pitchThresh = reallyFun ? 0.03f : 0.045f;
                bool movedEnoughToCut = Vector2.Distance(Pos, _lastCutPos) >= moveThresh;
                bool pitchedEnoughToCut = MathF.Abs(BoomPitch - _lastCutPitch) >= pitchThresh;
                if (justEngagedWheel || movedEnoughToCut || pitchedEnoughToCut) {
                    float halfArc = MathF.Max(ManualExcavatorController.MinStripHalfArcRad, ManualExcavatorController.MinStripAngleRadF * (reallyFun ? 1.2f : 0.6f));
                    float midWorld = Wrap(Yaw + BoomSlew);
                    EnqueueCutRequest(BoomSlew, BoomSlew, midWorld, halfArc, _lastSlewSign != 0 ? _lastSlewSign : 1, simDt, safeRealDt, input.IgnoreBreakdowns, reallyFun);
                }
            }

            ActiveRefusalReason = reallyFun ? "" : (!string.IsNullOrEmpty(localRefusal) ? localRefusal : (fb.SimRefusalReason ?? ""));
            var finalPose = PublishPose(wheelOn: true, input.IgnoreBreakdowns, reallyFun, travelStepM);
            RecordTiming(t0);
            return finalPose;
        }

        void EnqueueCutRequest(float prevFront, float nextFront, float midWorld, float halfArc, int slewSign, float simDt, float realDt, bool ignoreBreakdowns, bool reallyFunMode)
        {
            double floorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
            long seq = Interlocked.Increment(ref _nextCutSeq);
            if (!reallyFunMode) _inFlightCutSeq = seq;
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
                RealDt = realDt,
                IgnoreBreakdowns = ignoreBreakdowns,
                ReallyFunMode = reallyFunMode
            });
            _lastCutPos = Pos;
            _lastCutPitch = BoomPitch;
        }

        void TryEnqueuePlanumGrade(Vector2 fromPos, Vector2 moveDir, float fromZ, double candZMean, double width)
        {
            if (_planumGradeQueue.Count >= MaxPendingPlanumRequests) return;
            if (float.IsFinite(_lastDozerGradePos.X) && Vector2.Distance(fromPos, _lastDozerGradePos) < 8.0f)
                return;
            const float corridorLenM = 28f;
            Vector2 toPos = fromPos + moveDir * corridorLenM;
            double maxDz = corridorLenM * Math.Tan(DozerTargetGradeDeg * Math.PI / 180.0);
            double clampedToZ = Math.Clamp(candZMean, fromZ - maxDz, fromZ + maxDz);
            _lastDozerGradePos = fromPos;
            _planumGradeQueue.Enqueue(new ManualPlanumGradeRequest {
                Seq = Interlocked.Increment(ref _nextPlanumSeq),
                UnitId = UnitId,
                FromPos = fromPos,
                ToPos = toPos,
                FromZ = fromZ,
                ToZ = clampedToZ,
                HalfWidthM = Math.Max(25.0, width * 0.5 + 3.0)
            });
        }

        /// <summary>
        /// Evaluates crawler drivability on the immutable snapshot using a 5x5 footprint least-squares plane.
        /// Returns: 1 = free drive (&lt;= I1 limit), 2 = dozer-gradeable planum micro-slope (3.7..8.5 deg, &lt;= 3.5 m step),
        /// 0 = impassable bench wall (&gt; 8.5 deg or &gt; 3.5 m step, strictly refused).
        /// </summary>
        int EvaluateDriveOnSnapshot(
            DgmTileStore.TerrainHeightSnapshot snap,
            Vector2 candPos,
            Vector2 heading,
            Vector2 moveDir,
            float stepLen,
            double width,
            double maxAllowedGrade,
            double maxAllowedCross,
            out double candGrade,
            out double candCross,
            out double candZMean)
        {
            snap.FootprintPlaneSlope(Pos, heading, width, out double curFootLong, out double curFootCross, out double curZMean, out _);
            snap.FootprintPlaneSlope(candPos, heading, width, out candGrade, out candCross, out candZMean, out double footprintSpanM);
            // Also sample 18 m ahead along moveDir so approaching a sudden 35 deg bench toe stops cleanly before climbing it
            float zAhead = snap.SampleHeight(candPos.X + moveDir.X * 18f, candPos.Y + moveDir.Y * 18f);
            double stepRiseM = Math.Abs(zAhead - curZMean);
            double aheadSlopeDeg = Math.Atan(stepRiseM / 18.0) * 180.0 / Math.PI;
            double effectiveLong = Math.Max(candGrade, aheadSlopeDeg);

            // Check 50 m recent-travel chord grade
            double trailGrade = 0.0;
            float candZ = snap.SampleHeight(candPos.X, candPos.Y);
            float candDist = _trailAccumDist + stepLen;
            for (int i = _recentTrail.Count - 1; i >= 0; --i) {
                float d = candDist - _recentTrail[i].dist;
                if (d >= TerrainPlanner.GradeBaselineM) {
                    double chord = Vector2.Distance(candPos, _recentTrail[i].pos);
                    if (chord >= TerrainPlanner.GradeBaselineM * 0.5)
                        trailGrade = Math.Atan(Math.Abs(candZ - _recentTrail[i].z) / chord) * 180.0 / Math.PI;
                    break;
                }
            }

            bool withinI1 = (candGrade <= maxAllowedGrade || candGrade <= curFootLong + 1e-6)
                && (candCross <= maxAllowedCross || candCross <= curFootCross + 1e-6)
                && trailGrade <= maxAllowedGrade
                && aheadSlopeDeg <= maxAllowedGrade * 1.35;
            if (withinI1)
                return 1;

            // Support-dozer auto-planum assist: smooth minor planum micro-undulations (<= 8.5 deg and <= 3.5 m step)
            // while strictly refusing genuine pit bench walls (> 8.5 deg or > 3.5 m step anywhere in the 32 m corridor ahead
            // so dozers NEVER cut a ramp into a pit bench wall).
            if (AutoPlanumAssist
                && effectiveLong <= MaxDozerMicroSlopeDeg
                && candCross <= MaxDozerMicroSlopeDeg
                && stepRiseM <= MaxDozerStepM
                && footprintSpanM <= MaxDozerStepM * 2.2) {
                bool wallInDozerCorridor = false;
                for (float d = 8f; d <= 32f; d += 8f) {
                    Vector2 aheadPt = candPos + moveDir * d;
                    float zCorridor = snap.SampleHeight(aheadPt.X, aheadPt.Y);
                    if (Math.Abs(zCorridor - curZMean) > MaxDozerStepM) {
                        wallInDozerCorridor = true;
                        break;
                    }
                    snap.FootprintPlaneSlope(aheadPt, heading, width, out double alg, out double acg, out _, out _);
                    if (Math.Max(alg, acg) > MaxDozerMicroSlopeDeg) {
                        wallInDozerCorridor = true;
                        break;
                    }
                }
                if (!wallInDozerCorridor)
                    return 2;
            }

            // Always allow backing strictly down onto flatter ground if currently parked on a steeper bump
            if (candGrade < curFootLong - 0.05 && candCross <= Math.Max(curFootCross, maxAllowedCross) + 0.05 && aheadSlopeDeg <= Math.Max(curFootLong, MaxDozerMicroSlopeDeg))
                return 1;

            return 0;
        }

        static string ComputeLookaheadSummary(
            DgmTileStore.TerrainHeightSnapshot snap,
            Vector2 pos,
            Vector2 heading,
            double width,
            double maxAllowedGrade,
            bool dozerActive)
        {
            double worstSlope = 0.0;
            int wallDistM = -1;
            double wallSlope = 0.0;
            for (int d = 15; d <= 60; d += 15) {
                Vector2 p = pos + heading * d;
                if (p.X < 40 || p.Y < 40 || p.X > snap.WidthMetres - 40 || p.Y > snap.HeightMetres - 40) break;
                snap.FootprintPlaneSlope(p, heading, width, out double lg, out double cg, out _, out _);
                double s = Math.Max(lg, cg);
                if (s > worstSlope) worstSlope = s;
                if (s > MaxDozerMicroSlopeDeg && wallDistM < 0) {
                    wallDistM = d;
                    wallSlope = s;
                }
            }
            if (wallDistM > 0)
                return FormattableString.Invariant($"Ahead: wall {wallSlope:F0}° in {wallDistM}m");
            if (dozerActive)
                return "Ahead: dozer grading planum";
            if (worstSlope > maxAllowedGrade)
                return FormattableString.Invariant($"Ahead: micro-bump {worstSlope:F1}° (dozer ready)");
            return FormattableString.Invariant($"Ahead: planum clear ({worstSlope:F1}°)");
        }

        void RecordTrail(Vector2 pos, float z, float stepLen)
        {
            _trailAccumDist += stepLen;
            _recentTrail.Add((pos, z, _trailAccumDist));
            while (_recentTrail.Count > 256 && _trailAccumDist - _recentTrail[0].dist > TerrainPlanner.GradeBaselineM * 3.0f)
                _recentTrail.RemoveAt(0);
        }

        EgoPoseHandoff PublishPose(bool wheelOn, bool ignoreBreakdowns, bool reallyFunMode, float travelStepM)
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
                ReallyFunMode = reallyFunMode,
                LocalRefusalReason = ActiveRefusalReason,
                LookaheadText = LookaheadText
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

        static double SampleWheelTerrainPeak(DgmTileStore.TerrainHeightSnapshot snap, Vector2 pos, float worldAngle, float boomPitchRad, ExcavatorSpec spec)
        {
            if (snap == null) return 0.0;
            double reach = spec?.Reach ?? 85.0;
            double wheelR = (spec?.Wheel ?? 21.6) * 0.5;
            double dx = Math.Max(10.0, reach - 4.0);
            double dz0 = wheelR + 1.0 - 30.0;
            // Exact 3D rendered wheel-hub horizontal radius matching Dx11Viewport
            double wheelCenterR = 4.0 + dx * Math.Cos(boomPitchRad) + dz0 * Math.Sin(boomPitchRad);
            float cx = MathF.Cos(worldAngle), sy = MathF.Sin(worldAngle);
            float px = -sy, py = cx;
            double peak = double.NegativeInfinity;
            ReadOnlySpan<double> radii = stackalloc double[] { wheelCenterR - wheelR * 0.65, wheelCenterR, wheelCenterR + wheelR * 0.70 };
            ReadOnlySpan<float> offsets = stackalloc float[] { -4.5f, 0f, 4.5f };
            for (int ir = 0; ir < radii.Length; ++ir) {
                float r = (float)radii[ir];
                float bx = pos.X + cx * r;
                float by = pos.Y + sy * r;
                for (int io = 0; io < offsets.Length; ++io) {
                    float w = offsets[io];
                    double z = snap.SampleHeight(bx + px * w, by + py * w);
                    if (z > peak) peak = z;
                }
            }
            return double.IsFinite(peak) ? peak : snap.SampleHeight(pos.X, pos.Y);
        }

        static float BoomPitchForFloorZ(ExcavatorSpec spec, double standZ, double targetFloorZ)
        {
            // FloorZFromBoomPitch is strictly monotonically decreasing with boomPitchRad on [MinBoomPitchRad, MaxBoomPitchRad].
            float lo = ManualExcavatorController.MinBoomPitchRad;
            float hi = ManualExcavatorController.MaxBoomPitchRad;
            if (targetFloorZ >= ManualExcavatorController.FloorZFromBoomPitch(spec, standZ, lo)) return lo;
            if (targetFloorZ <= ManualExcavatorController.FloorZFromBoomPitch(spec, standZ, hi)) return hi;
            for (int i = 0; i < 18; ++i) {
                float mid = 0.5f * (lo + hi);
                if (ManualExcavatorController.FloorZFromBoomPitch(spec, standZ, mid) > targetFloorZ)
                    lo = mid;
                else
                    hi = mid;
            }
            return 0.5f * (lo + hi);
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
