using System.Linq;
using System;
using System.Collections.Generic;
using System.Numerics;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary> Whether an excavator in the fleet is driven by the auto planner or by the manual ego controller. </summary>
    public enum ControlMode
    {
        Auto = 0,
        Manual = 1
    }

    /// <summary>
    /// Normalized operator command snapshot for <see cref="ManualExcavatorController"/>.
    /// Plain value type with no WPF dependencies so it can be produced on the UI thread,
    /// consumed on <see cref="SimulationWorker{TSnapshot, TOverlay}"/>, and replayed deterministically in unit tests.
    /// </summary>
    public struct ManualControlInput
    {
        /// <summary> Forward/reverse crawler drive command in [-1, 1]. </summary>
        public float DriveThrottle;
        /// <summary> Crawler steering command in [-1, 1] (+1 = turn left / CCW, -1 = turn right / CW). </summary>
        public float Steer;
        /// <summary> Superstructure slew command in [-1, 1] (+1 = CCW, -1 = CW). </summary>
        public float SlewInput;
        /// <summary> Boom hoist pitch command in [-1, 1] (-1 = lift boom up, +1 = dip boom down). </summary>
        public float PitchInput;
        /// <summary> True while the bucket wheel is engaged for cutting. </summary>
        public bool WheelOn;
        /// <summary> True while precise (half-rate) control is held. </summary>
        public bool PreciseMode;
        /// <summary>
        /// Time-scale multiplier for fun-speed driving (&gt;= 1). Scales simulated time only via fixed sub-steps
        /// (&lt;= <see cref="ManualExcavatorController.MaxSubStepSec"/>); physical rates per simulated second never change.
        /// </summary>
        public float FunSpeedMultiplier;
        /// <summary>
        /// Default false: <see cref="AutoExcavatorUnit.Timeline"/> and <see cref="AutoExcavatorUnit.Availability"/>
        /// stop manual driving and cutting just as in Auto Mode. Set true only when the user explicitly toggles off breakdowns.
        /// </summary>
        public bool IgnoreBreakdowns;
        /// <summary>
        /// Explicit opt-in sandbox mode (default false): removes all slope, wall, overhang, reach-height,
        /// breakdown, capacity, and conveyor-belt restrictions so the operator can drive and dig anywhere freely.
        /// </summary>
        public bool ReallyFunMode;
    }

    /// <summary>
    /// Per-step telemetry produced by <see cref="ManualExcavatorController"/> for the HUD and tests.
    /// </summary>
    public readonly struct ManualStepResult
    {
        public readonly float AppliedSimDt;
        public readonly float SpeedMs;
        public readonly double GroundSlopeDeg;
        public readonly double CrossSlopeDeg;
        public readonly double RemovedBankM3;
        public readonly int CutsAttempted;
        public readonly int CutsRefused;
        public readonly string RefusalReason;

        public ManualStepResult(
            float appliedSimDt,
            float speedMs,
            double groundSlopeDeg,
            double crossSlopeDeg,
            double removedBankM3,
            int cutsAttempted,
            int cutsRefused,
            string refusalReason)
        {
            AppliedSimDt = appliedSimDt;
            SpeedMs = speedMs;
            GroundSlopeDeg = groundSlopeDeg;
            CrossSlopeDeg = crossSlopeDeg;
            RemovedBankM3 = removedBankM3;
            CutsAttempted = cutsAttempted;
            CutsRefused = cutsRefused;
            RefusalReason = refusalReason ?? "";
        }
    }

    /// <summary>
    /// Pure simulation controller for direct operator ("ego") control of an <see cref="AutoExcavatorUnit"/>.
    /// Enforces every physical invariant of the mine model: crawler grade and cross-slope limits (I1),
    /// slew/pitch/drive rate caps, nameplate digging capacity (I5), belt interlocks and mass-balance booking (I4),
    /// face-slope limits (I10), and ExactBoolean overhang refusal with pullback retries (I3).
    /// No WPF or DirectX dependencies.
    /// </summary>
    public sealed class ManualExcavatorController
    {
        // Real machine kinematic rates (matching Dx11Viewport and AutoExcavatorUnit)
        public const float DriveSpeedMs = 0.12f;               // m/s (~7.2 m/min)
        public const float MinTurnRadiusM = 60f;               // m minimum crawler turn radius
        public const float InPlaceTurnRateRadPerS = 0.02f;     // rad/s in-place turn
        public const float SlewRateRadPerS = 0.035f;           // rad/s (~2 deg/s)
        public const float BoomPitchRateRadPerS = 0.045f;      // rad/s
        public const float MinBoomPitchRad = -0.46f;           // lifted up
        public const float MaxBoomPitchRad = 0.34f;            // dipped down
        public const float MaxSubStepSec = 6.0f;               // maximum simulated seconds per sub-step
        public const int MaxSubStepsPerCall = 1000;            // hard cap on sub-steps per Step() call
        public const float MaxFunSpeedMultiplier = 360.0f;     // time-scale cap (still sub-stepped <= MaxSubStepSec)
        public const float MinStripAngleRadF = 0.025f;         // matches AutoExcavatorUnit.MinStripAngleRadF
        public const float StripOverlapRad = 0.003f;           // matches AutoExcavatorUnit.StripOverlapRad
        public const float MinStripHalfArcRad = 0.006f;        // matches AutoExcavatorUnit.MinStripHalfArcRad
        public const float MapBoundaryMarginM = 40f;

        float _cutAnchorSlew;
        bool _cutAnchorInitialized;
        int _lastSlewSign;
        int _overhangBlockedSign;
        bool _wasWheelOn;
        float _lastSpeedMs;
        double _lastGroundSlopeDeg;
        double _lastCrossSlopeDeg;

        /// <summary> Last commanded crawler linear speed (m/s, signed). </summary>
        public float LastSpeedMs => _lastSpeedMs;
        /// <summary> Last measured longitudinal slope under the crawlers (degrees). </summary>
        public double LastGroundSlopeDeg => _lastGroundSlopeDeg;
        /// <summary> Last measured cross-slope across the crawler width (degrees). </summary>
        public double LastCrossSlopeDeg => _lastCrossSlopeDeg;

        /// <summary> Synchronizes internal cutting anchor state when taking over <paramref name="unit"/>. </summary>
        public void Attach(AutoExcavatorUnit unit)
        {
            _held.Clear();
            _holdingInGround = false;
            _rawSweeps.Clear();
            _emptySweeps.Clear();
            if (unit == null) return;
            _cutAnchorSlew = unit.BoomSlew;
            _cutAnchorInitialized = true;
            _lastSlewSign = 0;
            _overhangBlockedSign = 0;
            _wasWheelOn = false;
            _lastSpeedMs = 0f;
            _lastGroundSlopeDeg = unit.CurrentGradeDeg;
            _lastCrossSlopeDeg = 0.0;
        }

        /// <summary>
        /// Exact inverse of <see cref="AutoExcavatorUnit.ComputeBoomPitchForTerrace"/>:
        /// returns the cut floor elevation (m) corresponding to <paramref name="boomPitchRad"/> at <paramref name="standZ"/>.
        /// </summary>
        public static double FloorZFromBoomPitch(ExcavatorSpec spec, double standZ, float boomPitchRad)
        {
            double reach = spec?.Reach ?? 85.0;
            double wheel = spec?.Wheel ?? 21.6;
            double dx = Math.Max(10.0, reach - 4.0);
            double dz0 = wheel * 0.5 + 1.0 - 30.0;
            double R = Math.Sqrt(dx * dx + dz0 * dz0);
            double alpha0 = Math.Atan2(dz0, dx);
            double targetHubRelZ = 30.0 + R * Math.Sin(alpha0 - boomPitchRad);
            return standZ + targetHubRelZ - wheel * 0.5 - 0.5;
        }

        static float SanitizeAxis(float v) => float.IsFinite(v) ? Math.Clamp(v, -1f, 1f) : 0f;

        /// <summary>
        /// Advances <paramref name="unit"/> under manual control for <paramref name="simDt"/> simulated seconds
        /// (scaled by <see cref="ManualControlInput.FunSpeedMultiplier"/> when &gt; 1, always sub-stepped to at most
        /// <see cref="MaxSubStepSec"/> per sub-step so kinematic rates and volume budgets are never exceeded).
        /// </summary>
        public ManualStepResult Step(
            AutoExcavatorUnit unit,
            ManualControlInput input,
            float simDt,
            float realDt,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            if (unit == null || store == null || !float.IsFinite(simDt) || simDt <= 0f)
                return new ManualStepResult(0f, 0f, _lastGroundSlopeDeg, _lastCrossSlopeDeg, 0.0, 0, 0, unit?.LastManualRefusalReason ?? "");

            if (!_cutAnchorInitialized) Attach(unit);

            float funMult = float.IsFinite(input.FunSpeedMultiplier)
                ? Math.Clamp(input.FunSpeedMultiplier, 1f, MaxFunSpeedMultiplier)
                : 1f;
            float maxTotalSimDt = MaxSubStepsPerCall * MaxSubStepSec;
            float totalSimDt = MathF.Min(simDt * funMult, maxTotalSimDt);
            if (!float.IsFinite(totalSimDt) || totalSimDt <= 0f) totalSimDt = maxTotalSimDt;
            float safeRealDt = float.IsFinite(realDt) && realDt > 0f ? realDt : MathF.Min(0.05f, simDt);

            int subSteps = Math.Clamp((int)MathF.Ceiling(totalSimDt / MaxSubStepSec), 1, MaxSubStepsPerCall);
            float subSimDt = totalSimDt / subSteps;
            float subRealDt = safeRealDt / subSteps;

            double totalRemoved = 0.0;
            int totalAttempted = 0;
            int totalRefused = 0;

            for (int s = 0; s < subSteps; ++s) {
                StepSub(unit, input, subSimDt, subRealDt, store, net, touchedTiles, coalAssayFn,
                    ref totalRemoved, ref totalAttempted, ref totalRefused);
            }

            return new ManualStepResult(
                totalSimDt,
                _lastSpeedMs,
                _lastGroundSlopeDeg,
                _lastCrossSlopeDeg,
                totalRemoved,
                totalAttempted,
                totalRefused,
                unit.LastManualRefusalReason);
        }

        long _lastProcessedCutSeq;
        long _overhangRefusalSeq;
        string _stickyWheelHint = "";
        /// <summary> why a swept cutter could not be built; shown for <see cref="CutterFailureShownS"/> of real time ("" if none) </summary>
        string _cutterFailure = "";
        string _cutterFailureUnit = "";
        float _cutterFailureLeftS;
        internal const float CutterFailureShownS = 5f;

        /// <summary>
        /// Simulation-thread half of the decoupled 60 Hz Ego architecture:
        /// syncs the latest lock-free <see cref="EgoPoseHandoff"/> from <paramref name="egoEngine"/>,
        /// executes queued support-dozer planum micro-grading requests, advances the machine clock &amp; nameplate budget,
        /// meters already-cut material through <see cref="ConveyorNetwork.ReleaseWheelFeed"/>, drains queued
        /// <see cref="ManualCutRequest"/>s in strict FIFO sequence order, and publishes updated <see cref="ManualCutFeedback"/> back.
        /// </summary>
        public ManualStepResult ProcessEgoEngineStep(
            AutoExcavatorUnit unit,
            EgoKinematicsEngine egoEngine,
            float simDt,
            float realDt,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            if (unit == null || egoEngine == null || store == null || simDt <= 0f)
                return new ManualStepResult(0f, 0f, _lastGroundSlopeDeg, _lastCrossSlopeDeg, 0.0, 0, 0, unit?.LastManualRefusalReason ?? "");

            // Drain any queued support-dozer planum micro-grading strips first so ground stays strictly <= I1 limit
            int maxPlanum = 4;
            while (maxPlanum-- > 0 && egoEngine.TryDequeuePlanumGradeRequest(out var greq)) {
                if (greq.UnitId != unit.Id) continue;
                string prevTag = store.EarthworkTag;
                store.EarthworkTag = "ego-planum";
                try {
                    var pts = new List<Vector2> { greq.FromPos, greq.ToPos };
                    var zs = new List<double> { greq.FromZ, greq.ToZ };
                    var gt = store.GradeCorridor(pts, zs, greq.HalfWidthM, tanCut: 0.7, tanFill: 0.6, out _, out _, maxBatterM: 25.0);
                    foreach (int t in gt) touchedTiles?.Add(t);
                    _emptySweeps.Clear();   // grading also fills: ground may stand where nothing was
                } finally {
                    store.EarthworkTag = prevTag;
                }
            }

            var pose = egoEngine.LatestPose;
            if (pose != null && pose.UnitId == unit.Id)
                unit.SyncPoseFromEgoHandoff(store, pose);

            bool wheelOn = pose?.WheelOn == true;
            bool reallyFun = pose?.ReallyFunMode == true;
            if (!wheelOn) _stickyWheelHint = "";

            bool ignoreBreakdowns = reallyFun || (pose?.IgnoreBreakdowns ?? false);
            unit.AdvanceManualClock(simDt, store, ignoreBreakdowns, out double effSeconds, out bool isDown);
            if (reallyFun) isDown = false;

            double capBankPerSec = unit.Spec != null && unit.Spec.CapacityLooseM3PerHour > 0
                ? (unit.Timeline != null ? 1.0 : unit.PerformanceFactor) * unit.Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            unit.ReplenishManualDigBudget(capBankPerSec, effSeconds, simDt);

            bool bridgeConnected = reallyFun || net == null || !net.LoaderBridgeConnectedById.TryGetValue(unit.Id, out bool bc) || bc;
            bool metered = !reallyFun && unit.WheelFeed && unit.InterlocksEnabled && net != null;
            bool wheelFeedBlockedByHopper = false;
            if (!isDown && metered && bridgeConnected && net.WheelFeedBankM3(unit.Id) > 1e-9) {
                // Strictly real physical rate (<= 1.0x nameplate capacity, never sped up on boom lift or wheel-off):
                // material already cut drains onto the face belt at the excavator's real discharge rate.
                double want = double.IsInfinity(capBankPerSec)
                    ? double.PositiveInfinity
                    : capBankPerSec * Math.Max(0.0, effSeconds);
                double released = net.ReleaseWheelFeed(unit.Id, want);
                if (want > 0.0 && released < want && net.WheelFeedBankM3(unit.Id) > 1e-9) {
                    double held = double.IsInfinity(want) ? (released > 0.0 ? 0.0 : 1.0) : 1.0 - released / want;
                    if (held >= 0.5) {
                        wheelFeedBlockedByHopper = true;
                        unit.NoteManualBeltBlocked((float)(held * simDt), held * effSeconds, capBankPerSec);
                    }
                }
            }

            double totalRemoved = 0.0;
            int totalAttempted = 0;
            int totalRefused = 0;
            bool refusedOverhang = false;
            int overhangSign = 0;
            float overhangAnchor = unit.BoomSlew;
            string simRefusal = "";
            bool cutAny = false;
            // a failed cutter stays on screen: steps follow each other faster than anyone can read, and a later step must not take the error down
            _cutterFailureLeftS -= realDt;
            if (_cutterFailureLeftS <= 0f || _cutterFailureUnit != unit.Id)
                _cutterFailure = "";

            if (isDown) {
                simRefusal = EgoReasons.MachineDown;
            } else if (!bridgeConnected) {
                if (pose?.WheelOn == true) simRefusal = EgoReasons.BeltDisconnected;
            } else {
                // Coalescing cut pipeline: drain ALL pending WheelSweepSegments in strict FIFO sim-time order, join them
                // and cut them in batches. The engine holds the machine while cuts are behind, so the queue stays short.
                var drained = new List<WheelSweepSegment>();
                egoEngine.DrainAllSweepSegments(unit.Id, drained);
                if (drained.Count > 0) {
                    // the wheel sends four pieces per simulated second; cut by cut that grew into a queue of thousands, so join them first
                    _rawSweeps.AddRange(drained);   // a refused chord is cut again piece by piece, so the stop stays as fine as before
                    if (drained.Count > 16) drained = ExcavatorWheelKinematics.CompressSweeps(drained);
                    // Split only on ReallyFunMode transitions so Realistic and Free-Play runs stay strictly separated in sim-time order
                    int runStart = 0;
                    bool holding = false;
                    while (runStart < drained.Count) {
                        bool runFun = drained[runStart].ReallyFunMode;
                        int runEnd = runStart + 1;
                        while (runEnd < drained.Count && drained[runEnd].ReallyFunMode == runFun)
                            runEnd++;

                        int subStart = runStart;
                        while (subStart < runEnd) {
                            int subCount = Math.Min(48, runEnd - subStart);
                            var batch = subStart == 0 && subCount == drained.Count
                                ? drained
                                : drained.GetRange(subStart, subCount);

                            // cutting ground that is already dug removes nothing and still adds triangles, without end: keep such
                            // pieces until together they take off enough to be seen
                            // a sweep where the last cut already found nothing is not tried again
                            _held.AddRange(batch.FindAll(s => !_emptySweeps.Contains(SweepKey(s))));
                            var tried = _held.FindAll(s => s.ReallyFunMode == runFun);   // the other mode's pieces stay held
                            double bite = EstimateBiteM3(store, unit.Spec, tried);
                            if (bite < MinBiteM3) {
                                // contact is judged on the newest pieces only: an old graze stays held after the wheel has left
                                holding = EstimateBiteM3(store, unit.Spec, tried.GetRange(Math.Max(0, tried.Count - 4), Math.Min(4, tried.Count))) > 0.1;
                                if (_held.Count > MaxHeldSweeps) _held.RemoveRange(0, _held.Count - MaxHeldSweeps);
                                _lastProcessedCutSeq = Math.Max(_lastProcessedCutSeq, batch[batch.Count - 1].Seq);
                                subStart += subCount;
                                continue;
                            }
                            _held.RemoveAll(s => s.ReallyFunMode == runFun);
                            double removedBefore = totalRemoved;
                            int refusedBefore = totalRefused;
                            try {
                                ExecuteCoalescedSweepBatch(
                                    unit, store, net, touchedTiles, coalAssayFn,
                                    tried, runFun, capBankPerSec,
                                    ref totalRemoved, ref totalAttempted, ref totalRefused,
                                    ref refusedOverhang, ref overhangSign, ref overhangAnchor, ref cutAny);
                                if (totalRemoved - removedBefore < 1.0 && totalRefused == refusedBefore)
                                    foreach (var s in tried) _emptySweeps.Add(SweepKey(s));
                            } catch (Exception ex) {
                                // one failed cut is dropped (nothing booked); it must not stop the simulation
                                System.Diagnostics.Trace.WriteLine("LigniteDesktop ego cut failed: " + ex);
                                totalRefused++;
                                _cutError = EgoReasons.CutFailedPrefix + ": " + ex.Message;
                                _cutErrorHoldSec = EgoMessageHold.HoldSeconds;
                            }

                            long maxBatchSeq = batch[batch.Count - 1].Seq;
                            _lastProcessedCutSeq = Math.Max(_lastProcessedCutSeq, maxBatchSeq);
                            subStart += subCount;
                        }
                        runStart = runEnd;
                    }

                    if (refusedOverhang) {
                        simRefusal = EgoReasons.Overhang;
                        _stickyWheelHint = simRefusal;
                        _holdingInGround = false;
                    } else if (cutAny || holding) {
                        _holdingInGround = holding;
                        _stickyWheelHint = "";   // held pieces are in the ground, not in the air
                    } else if (wheelOn) {
                        _holdingInGround = false;
                        _stickyWheelHint = EgoReasons.WheelInAir;
                    }

                    // the raw pieces behind what is still held
                    if (_held.Count == 0) _rawSweeps.Clear();
                    else {
                        double oldest = _held.Min(s => s.SimTimeStart);
                        _rawSweeps.RemoveAll(s => s.SimTimeStart < oldest);
                        if (_rawSweeps.Count > 4096) _rawSweeps.RemoveRange(0, _rawSweeps.Count - 4096);
                    }

                    // Restore live pose if the operator kept slewing/moving while the coalesced cut executed
                    var latestPose = egoEngine.LatestPose;
                    if (!refusedOverhang && latestPose != null && latestPose.UnitId == unit.Id)
                        unit.SyncPoseFromEgoHandoff(store, latestPose);
                }
            }

            // one worker tick can run two sub-steps: the second must not wipe out what the first one reports
            if (_cutErrorHoldSec > 0.0) {
                _cutErrorHoldSec -= realDt;
                simRefusal = _cutError;
            }
            if (_cutterFailure.Length > 0)
                simRefusal = _cutterFailure;

            bool wheelFeedBusy = !reallyFun && metered && net.WheelFeedBankM3(unit.Id) > 1e-9;
            bool beltFull = !reallyFun && (wheelFeedBlockedByHopper || (unit.InterlocksEnabled && net != null && !net.CanAcceptCut(unit.Id)));
            if (string.IsNullOrEmpty(simRefusal) && beltFull && (wheelOn || wheelFeedBusy))
                simRefusal = EgoReasons.BeltFull;
            if (!reallyFun && string.IsNullOrEmpty(simRefusal) && wheelOn && !string.IsNullOrEmpty(_stickyWheelHint))
                simRefusal = _stickyWheelHint;

            unit.SetManualCuttingState(cutAny || (_holdingInGround && wheelOn && !isDown && bridgeConnected) || (wheelFeedBusy && !beltFull) || (reallyFun && wheelOn), blockedDownstream: !reallyFun && (beltFull || !bridgeConnected));
            bool silent = reallyFun && _cutterFailure.Length == 0 && _cutErrorHoldSec <= 0.0;   // free play shows no refusals, only errors
            unit.LastManualRefusalReason = silent ? "" : (!string.IsNullOrEmpty(simRefusal) ? simRefusal : (pose?.LocalRefusalReason ?? ""));

            double beltFillPct = 0.0;
            if (net != null) {
                var fs = net.ResolveFaceSegment(unit.Id);
                if (fs != null && fs.BufferBankM3 > 1e-6)
                    beltFillPct = Math.Clamp(100.0 * fs.QueueBankM3 / fs.BufferBankM3, 0.0, 100.0);
            }

            double remainingDigest = reallyFun ? 0.0
                : Math.Max(Math.Max(0.0, -unit.DigBudgetBankM3), metered ? net.WheelFeedBankM3(unit.Id) : 0.0);
            double activeStripVol = Math.Max(remainingDigest, unit.LastStripVolBankM3);

            egoEngine.PublishFeedback(new ManualCutFeedback {
                LastProcessedCutSeq = _lastProcessedCutSeq,
                HasDigBudget = reallyFun || unit.HasDigBudget,
                WheelFeedBusy = wheelFeedBusy,
                BeltFull = beltFull,
                BeltDisconnected = !reallyFun && !bridgeConnected,
                IsDown = isDown,
                LastCutRefusedOverhang = !reallyFun && refusedOverhang,
                OverhangRefusedSlewSign = overhangSign,
                OverhangStopAnchorSlew = overhangAnchor,
                OverhangRefusalSeq = _overhangRefusalSeq,
                BeltFillPct = beltFillPct,
                ManualBankM3 = unit.ManualExcavatedBankM3,
                ManualTravelM = unit.ManualTravelM,
                RemainingDigestBankM3 = remainingDigest,
                ActiveStripBankM3 = activeStripVol,
                CapBankPerSec = capBankPerSec,
                SimRefusalReason = silent ? "" : simRefusal
            });

            _lastSpeedMs = pose?.SpeedMs ?? 0f;
            _lastGroundSlopeDeg = pose?.GroundSlopeDeg ?? _lastGroundSlopeDeg;
            _lastCrossSlopeDeg = pose?.CrossSlopeDeg ?? _lastCrossSlopeDeg;

            return new ManualStepResult(
                simDt,
                _lastSpeedMs,
                _lastGroundSlopeDeg,
                _lastCrossSlopeDeg,
                totalRemoved,
                totalAttempted,
                totalRefused,
                unit.LastManualRefusalReason);
        }

        void StepSub(
            AutoExcavatorUnit unit,
            ManualControlInput input,
            float simDt,
            float realDt,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn,
            ref double totalRemoved,
            ref int totalAttempted,
            ref int totalRefused)
        {
            float throttle = SanitizeAxis(input.DriveThrottle);
            float steer = SanitizeAxis(input.Steer);
            float slewIn = SanitizeAxis(input.SlewInput);
            float pitchIn = SanitizeAxis(input.PitchInput);
            float rateScale = input.PreciseMode ? 0.5f : 1.0f;

            unit.AdvanceManualClock(simDt, store, input.IgnoreBreakdowns, out double effSeconds, out bool isDown);

            Vector2 curHeading = new Vector2(MathF.Cos(unit.Yaw), MathF.Sin(unit.Yaw));
            _lastGroundSlopeDeg = MeasureLocalBaselineGradeDeg(store, unit.Pos, curHeading);
            _lastCrossSlopeDeg = TerrainPlanner.CrossSlopeDegAt(store, unit.Pos, new Vector2(-curHeading.Y, curHeading.X), unit.Spec?.Width ?? 46.0);
            _lastSpeedMs = 0f;

            if (isDown) {
                unit.SetManualCuttingState(false, blockedDownstream: false);
                if (MathF.Abs(throttle) > 1e-3f || MathF.Abs(steer) > 1e-3f || input.WheelOn)
                    unit.LastManualRefusalReason = EgoReasons.MachineDown;
                return;
            }

            // 1. Crawler travel & steering (strictly pre-checked against invariant I1 before mutating pose)
            bool moved = false;
            if (MathF.Abs(throttle) >= 0.05f) {
                float speed = throttle * DriveSpeedMs * rateScale;
                float stepLen = MathF.Abs(speed) * simDt;
                float movingTurnCap = MathF.Max(MathF.Abs(speed) / MathF.Max(10f, MinTurnRadiusM), InPlaceTurnRateRadPerS * 0.5f * rateScale);
                float turnRate = steer * MathF.Min(movingTurnCap, InPlaceTurnRateRadPerS * rateScale) * MathF.Sign(throttle);
                float dYaw = turnRate * simDt;
                float candYaw = Wrap(unit.Yaw + dYaw);
                Vector2 heading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                Vector2 moveDir = speed >= 0f ? heading : -heading;
                Vector2 candPos = unit.Pos + moveDir * stepLen;

                if (candPos.X < MapBoundaryMarginM || candPos.Y < MapBoundaryMarginM
                    || candPos.X > store.WidthMetres - MapBoundaryMarginM || candPos.Y > store.HeightMetres - MapBoundaryMarginM) {
                    unit.LastManualRefusalReason = EgoReasons.PitBoundary;
                } else if (!CanMoveManualStep(unit, store, candPos, heading, stepLen, out _)) {
                    unit.NoteManualRefusedTravel();
                    unit.LastManualRefusalReason = EgoReasons.Slope;
                } else {
                    unit.ApplyManualTravel(store, candPos, candYaw, dYaw, stepLen, heading);
                    _cutAnchorSlew = unit.BoomSlew;
                    _overhangBlockedSign = 0;
                    _lastSpeedMs = speed;
                    _lastGroundSlopeDeg = Math.Max(unit.CurrentGradeDeg, MeasureLocalBaselineGradeDeg(store, unit.Pos, heading));
                    _lastCrossSlopeDeg = TerrainPlanner.CrossSlopeDegAt(store, unit.Pos, new Vector2(-heading.Y, heading.X), unit.Spec?.Width ?? 46.0);
                    moved = true;
                    if (unit.LastManualRefusalReason == EgoReasons.Slope || unit.LastManualRefusalReason == EgoReasons.PitBoundary)
                        unit.LastManualRefusalReason = "";
                }
            } else if (MathF.Abs(steer) > 1e-4f) {
                float dYaw = steer * InPlaceTurnRateRadPerS * rateScale * simDt;
                float candYaw = Wrap(unit.Yaw + dYaw);
                Vector2 candHeading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                double width = unit.Spec?.Width ?? 46.0;
                double lim = unit.Spec?.MaxTravelGradeDeg ?? 3.18;
                double crossLim = (unit.Spec?.MaxTravelCrossSlopeDeg ?? lim) + TerrainPlanner.GradeToleranceDeg;
                double curCross = _lastCrossSlopeDeg;
                double newCross = TerrainPlanner.CrossSlopeDegAt(store, unit.Pos, new Vector2(-candHeading.Y, candHeading.X), width);
                if (newCross > crossLim && newCross > curCross + 1e-6) {
                    unit.NoteManualRefusedTravel();
                    unit.LastManualRefusalReason = EgoReasons.Slope;
                } else {
                    unit.ApplyManualInPlaceTurn(candYaw, dYaw);
                    _cutAnchorSlew = unit.BoomSlew;
                    _overhangBlockedSign = 0;
                    _lastCrossSlopeDeg = newCross;
                    if (unit.LastManualRefusalReason == EgoReasons.Slope)
                        unit.LastManualRefusalReason = "";
                }
            }

            if (moved && net != null)
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id, disconnectSteepBridge: true);

            // 2. Boom hoist pitch
            if (MathF.Abs(pitchIn) > 1e-4f) {
                float dPitch = pitchIn * BoomPitchRateRadPerS * rateScale * simDt;
                float nextPitch = Math.Clamp(unit.BoomPitch + dPitch, MinBoomPitchRad, MaxBoomPitchRad);
                unit.ApplyManualBoomPitch(nextPitch, FloorZFromBoomPitch(unit.Spec, unit.Z, nextPitch));
                _overhangBlockedSign = 0;
                if (unit.LastManualRefusalReason == EgoReasons.WouldOverhang)
                    unit.LastManualRefusalReason = "";
            } else if (moved) {
                // Keep cut floor aligned with the boom pitch at the new ground elevation after driving
                unit.ApplyManualBoomPitch(unit.BoomPitch, FloorZFromBoomPitch(unit.Spec, unit.Z, unit.BoomPitch));
            }

            // 3. Nameplate dig budget accumulation (exact same formula as AutoExcavatorUnit.Step -> enforces invariant I5)
            double capBankPerSec = unit.Spec != null && unit.Spec.CapacityLooseM3PerHour > 0
                ? (unit.Timeline != null ? 1.0 : unit.PerformanceFactor) * unit.Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            unit.ReplenishManualDigBudget(capBankPerSec, effSeconds, simDt);

            // 3b. R2b wheel feed: meter already-cut material from the wheel onto the face belt at the nameplate dig rate,
            //     never overfilling the hopper buffer (continues metering even when slewing pauses or wheel is switched off).
            bool bridgeConnected = net == null || !net.LoaderBridgeConnectedById.TryGetValue(unit.Id, out bool bc) || bc;
            bool metered = unit.WheelFeed && unit.InterlocksEnabled && net != null;
            bool wheelFeedBlockedByHopper = false;
            if (metered && bridgeConnected && net.WheelFeedBankM3(unit.Id) > 1e-9) {
                double want = double.IsInfinity(capBankPerSec)
                    ? double.PositiveInfinity
                    : capBankPerSec * Math.Max(0.0, effSeconds);
                double released = net.ReleaseWheelFeed(unit.Id, want);
                if (want > 0.0 && released < want && net.WheelFeedBankM3(unit.Id) > 1e-9) {
                    double held = double.IsInfinity(want) ? (released > 0.0 ? 0.0 : 1.0) : 1.0 - released / want;
                    if (held >= 0.5) {
                        wheelFeedBlockedByHopper = true;
                        unit.NoteManualBeltBlocked((float)(held * simDt), held * effSeconds, capBankPerSec);
                    }
                }
            }

            // 4. Superstructure slew & bucket-wheel cutting
            if (!input.WheelOn) {
                unit.SetManualCuttingState(false, blockedDownstream: wheelFeedBlockedByHopper);
                unit.SpinManualWheel(realDt, simDt, cutting: false);
                if (MathF.Abs(slewIn) > 1e-4f) {
                    float dSlew = slewIn * SlewRateRadPerS * rateScale * simDt;
                    unit.ApplyManualBoomSlew(Wrap(unit.BoomSlew + dSlew));
                }
                if (unit.LastManualRefusalReason == EgoReasons.Digesting
                    || unit.LastManualRefusalReason == EgoReasons.WouldOverhang
                    || (unit.LastManualRefusalReason == EgoReasons.BeltFull && !wheelFeedBlockedByHopper))
                    unit.LastManualRefusalReason = "";
                _cutAnchorSlew = unit.BoomSlew;
                _lastSlewSign = 0;
                _overhangBlockedSign = 0;
                _wasWheelOn = false;
                return;
            }

            if (!_wasWheelOn) {
                _cutAnchorSlew = unit.BoomSlew;
                _lastSlewSign = 0;
                _wasWheelOn = true;
            }

            unit.SpinManualWheel(realDt, simDt, cutting: true);

            // Belt connection check (only when a conveyor network is present and has a loader bridge entry for this excavator)
            if (!bridgeConnected) {
                unit.SetManualCuttingState(false, blockedDownstream: true);
                unit.LastManualRefusalReason = EgoReasons.BeltDisconnected;
                return;
            }

            // R2b: wait for the current cut to finish metering off the wheel before starting the next strip
            if (metered && net.WheelFeedBankM3(unit.Id) > 1e-9) {
                bool hopperFull = wheelFeedBlockedByHopper || !net.CanAcceptCut(unit.Id);
                unit.SetManualCuttingState(!hopperFull, blockedDownstream: hopperFull);
                if (hopperFull && !wheelFeedBlockedByHopper)
                    unit.NoteManualBeltBlocked(simDt, effSeconds, capBankPerSec);
                unit.LastManualRefusalReason = hopperFull ? EgoReasons.BeltFull : EgoReasons.Digesting;
                return;
            }

            // Belt interlock check (invariant I4 / back-pressure)
            if (unit.InterlocksEnabled && net != null && !net.CanAcceptCut(unit.Id)) {
                unit.SetManualCuttingState(false, blockedDownstream: true);
                unit.NoteManualBeltBlocked(simDt, effSeconds, capBankPerSec);
                unit.LastManualRefusalReason = EgoReasons.BeltFull;
                return;
            }
            if (unit.LastManualRefusalReason == EgoReasons.BeltFull || unit.LastManualRefusalReason == EgoReasons.BeltDisconnected)
                unit.LastManualRefusalReason = "";

            if (MathF.Abs(slewIn) <= 1e-4f) {
                unit.SetManualCuttingState(false, blockedDownstream: false);
                return;
            }

            int slewSign = slewIn > 0f ? 1 : -1;
            if (_lastSlewSign != 0 && _lastSlewSign != slewSign) {
                _cutAnchorSlew = unit.BoomSlew;
                _overhangBlockedSign = 0;
            }
            _lastSlewSign = slewSign;

            // If this slew direction was already blocked by an overhang at _cutAnchorSlew, hold steady without
            // creeping forward and snapping back every tick (cleared when operator reverses slew, pitches boom, moves, or stops wheel).
            if (_overhangBlockedSign == slewSign) {
                unit.LastManualRefusalReason = EgoReasons.WouldOverhang;
                unit.SetManualCuttingState(false, blockedDownstream: false);
                return;
            }

            // If still digesting the previous cut's nameplate volume budget, hold slew until budget recovers and report why in HUD
            if (!unit.HasDigBudget) {
                unit.SetManualCuttingState(true, blockedDownstream: false);
                unit.LastManualRefusalReason = EgoReasons.Digesting;
                return;
            }
            if (unit.LastManualRefusalReason == EgoReasons.Digesting)
                unit.LastManualRefusalReason = "";

            float maxSlewAdvance = MathF.Abs(slewIn) * SlewRateRadPerS * rateScale * simDt;
            // Measure continuous signed angular advance from the wrapped cut anchor so crossing +-PI never jumps by 2*PI
            float curOffsetFromAnchor = Wrap(unit.BoomSlew - _cutAnchorSlew);
            float deltaFromAnchor = curOffsetFromAnchor + slewSign * maxSlewAdvance;
            float proposedSlew = Wrap(_cutAnchorSlew + deltaFromAnchor);

            if (MathF.Abs(deltaFromAnchor) + 1e-6f < MinStripAngleRadF || MathF.Sign(deltaFromAnchor) != slewSign) {
                unit.ApplyManualBoomSlew(proposedSlew);
                unit.SetManualCuttingState(false, blockedDownstream: false);
                return;
            }

            // Cut strip-by-strip of exact width MinStripAngleRadF along the commanded slew direction
            bool cutAny = false;
            int safetyIter = 16;
            float remainingDelta = deltaFromAnchor;
            while (safetyIter-- > 0 && MathF.Sign(remainingDelta) == slewSign && MathF.Abs(remainingDelta) + 1e-6f >= MinStripAngleRadF) {
                if (!unit.HasDigBudget) break;
                if (metered && net.WheelFeedBankM3(unit.Id) > 1e-9) break;
                if (unit.InterlocksEnabled && net != null && !net.CanAcceptCut(unit.Id)) {
                    unit.SetManualCuttingState(cutAny, blockedDownstream: true);
                    unit.NoteManualBeltBlocked(simDt, effSeconds, capBankPerSec);
                    unit.LastManualRefusalReason = EgoReasons.BeltFull;
                    return;
                }

                float prevFront = _cutAnchorSlew;
                float nextFrontUnwrapped = prevFront + slewSign * MinStripAngleRadF;
                float a0 = MathF.Min(prevFront, nextFrontUnwrapped) - StripOverlapRad;
                float a1 = MathF.Max(prevFront, nextFrontUnwrapped) + StripOverlapRad;
                float midWorld = Wrap(unit.Yaw + 0.5f * (a0 + a1));
                float halfArc = MathF.Max(MinStripHalfArcRad, 0.5f * (a1 - a0));

                totalAttempted++;
                bool stripRefused = ExecuteManualStrip(
                    unit, store, net, touchedTiles, coalAssayFn,
                    midWorld, halfArc, capBankPerSec,
                    out double removed, out _);

                if (stripRefused) {
                    totalRefused++;
                    _overhangBlockedSign = slewSign;
                    unit.LastManualRefusalReason = EgoReasons.WouldOverhang;
                    // Stop the boom at the refusal boundary instead of slewing through an overhang
                    unit.ApplyManualBoomSlew(Wrap(_cutAnchorSlew));
                    unit.SetManualCuttingState(cutAny, blockedDownstream: false);
                    return;
                }

                float nextFront = Wrap(nextFrontUnwrapped);
                _cutAnchorSlew = nextFront;
                remainingDelta -= slewSign * MinStripAngleRadF;
                unit.ApplyManualBoomSlew(nextFront);
                if (removed > 0.05) {
                    totalRemoved += removed;
                    cutAny = true;
                    if (unit.LastManualRefusalReason == EgoReasons.WouldOverhang
                        || unit.LastManualRefusalReason == EgoReasons.BeltFull
                        || unit.LastManualRefusalReason == EgoReasons.BeltDisconnected) {
                        unit.LastManualRefusalReason = "";
                    }
                }
            }

            // Apply any sub-strip visual remainder if not stopped by budget exhaustion
            if (unit.HasDigBudget) {
                if (MathF.Sign(remainingDelta) == slewSign && MathF.Abs(remainingDelta) < MinStripAngleRadF)
                    unit.ApplyManualBoomSlew(Wrap(_cutAnchorSlew + remainingDelta));
            }
            unit.SetManualCuttingState(cutAny, blockedDownstream: false);
        }

        /// <summary>
        /// Coalesces <paramref name="batch"/> of <see cref="WheelSweepSegment"/>s into ONE closed union cutter
        /// via <see cref="ExcavatorWheelKinematics.CoalesceSweepCutters"/> and applies ONE exact terrain difference.
        /// If a multi-segment Realistic batch triggers an I3 overhang refusal, recursively splits in sim-time order
        /// so every valid non-overhanging segment is committed and only overhanging segment(s) are refused.
        /// </summary>
        /// <summary> A cut is made once it takes off at least this much (estimated on the height grid). </summary>
        public const double MinBiteM3 = 5.0;
        const int MaxHeldSweeps = 48;
        bool _holdingInGround;
        readonly List<WheelSweepSegment> _held = new List<WheelSweepSegment>();

        readonly HashSet<(int, int, int, int, int, int, int, int, int, int)> _emptySweeps = new HashSet<(int, int, int, int, int, int, int, int, int, int)>();

        /// <summary> A sweep's two poses, to 1 m, 0.2 m of height, about half a degree of heading and a tenth of boom pitch. </summary>
        static (int, int, int, int, int, int, int, int, int, int) SweepKey(WheelSweepSegment s)
        {
            static int M(float v) => (int)MathF.Round(v);
            static int A(float v) => (int)MathF.Round(v * 100f);
            var a = s.StartPose;
            var b = s.EndPose;
            return (M(a.Pos.X), M(a.Pos.Y), M((float)a.Z * 5f), A(a.Yaw + a.BoomSlew), A(a.BoomPitch * 5f),
                M(b.Pos.X), M(b.Pos.Y), M((float)b.Z * 5f), A(b.Yaw + b.BoomSlew), A(b.BoomPitch * 5f));
        }

        /// <summary> Ground (m3) standing more than 0.2 m above the wheel along the sweeps, on 1 m cells of the height grid. </summary>
        static double EstimateBiteM3(DgmTileStore store, ExcavatorSpec spec, List<WheelSweepSegment> sweeps)
        {
            var cells = new Dictionary<(int, int), double>();
            foreach (var seg in sweeps) {
                var a = seg.StartPose;
                var b = seg.EndPose;
                float dYaw = MathF.IEEERemainder(b.Yaw - a.Yaw, 2f * MathF.PI), dSlew = MathF.IEEERemainder(b.BoomSlew - a.BoomSlew, 2f * MathF.PI);
                for (int k = 0; k <= 4; ++k) {
                    float t = k / 4f;
                    var tf = ExcavatorWheelKinematics.ComputeTransforms(spec, new ExcavatorPoseState(Vector2.Lerp(a.Pos, b.Pos, t), a.Z + (b.Z - a.Z) * t,
                        a.Yaw + dYaw * t, a.GroundPitch, a.GroundRoll, a.BoomSlew + dSlew * t, a.BoomPitch + (b.BoomPitch - a.BoomPitch) * t, a.WheelSpin));
                    double r = tf.WheelRadius, w = tf.WheelHalfWidth;
                    const int chords = ExcavatorWheelKinematics.DefaultSemicircleSegments;
                    for (int i = 0; i <= 3 * chords; ++i) {
                        // on the cutter's own polygon: its chords run up to 0.2 m above the circle, and that ground stays
                        int chord = Math.Min(chords - 1, i / 3);
                        double f = i / 3.0 - chord, t0 = Math.PI + Math.PI * chord / chords, t1 = Math.PI + Math.PI * (chord + 1) / chords;
                        double lx = r * ((1 - f) * Math.Cos(t0) + f * Math.Cos(t1)), lz = r * ((1 - f) * Math.Sin(t0) + f * Math.Sin(t1));
                        for (int j = -1; j <= 1; ++j) {
                            var p = tf.TransformWheelHubPoint(lx, 0.8 * w * j, lz);
                            double depth = store.SampleHeight(p.x, p.y) - p.z;
                            if (depth <= 0.2) continue;
                            var key = ((int)Math.Floor(p.x), (int)Math.Floor(p.y));
                            if (!cells.TryGetValue(key, out double d) || depth > d) cells[key] = depth;
                        }
                    }
                }
            }
            double volume = 0.0;
            foreach (double d in cells.Values) volume += d;
            return volume;
        }

        List<WheelSweepSegment> _rawSweeps = new List<WheelSweepSegment>();
        string _cutError = "";
        double _cutErrorHoldSec;

        void ExecuteCoalescedSweepBatch(
            AutoExcavatorUnit unit,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn,
            List<WheelSweepSegment> batch,
            bool isFunMode,
            double capBankPerSec,
            ref double totalRemoved,
            ref int totalAttempted,
            ref int totalRefused,
            ref bool refusedOverhang,
            ref int overhangSign,
            ref float overhangAnchor,
            ref bool cutAny)
        {
            if (batch == null || batch.Count == 0) return;
            double? topOverride = isFunMode ? (store.ZMax + 20.0) : (double?)null;
            g3.DMesh3 cutter;
            try {
                cutter = ExcavatorWheelKinematics.CoalesceSweepCutters(unit.Spec, batch, topOverride);
            } catch (InvalidOperationException ex) {
                // nothing is dug for this batch; the caller shows the reason
                totalAttempted++;
                totalRefused++;
                _cutterFailure = EgoReasons.CutFailedPrefix + ": " + ex.Message;
                _cutterFailureUnit = unit.Id;
                _cutterFailureLeftS = CutterFailureShownS;
                return;
            }
            if (cutter == null || cutter.TriangleCount < 4) return;

            double[] before = (double[])store.RemovedByClass.Clone();
            totalAttempted++;
            var cutTiles = store.CarveExactMesh(
                cutter,
                out double removed,
                out bool refused,
                allowOverhang: isFunMode,
                enforceProtectedLines: !isFunMode);

            if (refused) {
                if (!isFunMode && batch.Count > 1) {
                    int mid = batch.Count / 2;
                    ExecuteCoalescedSweepBatch(
                        unit, store, net, touchedTiles, coalAssayFn,
                        batch.GetRange(0, mid), false, capBankPerSec,
                        ref totalRemoved, ref totalAttempted, ref totalRefused,
                        ref refusedOverhang, ref overhangSign, ref overhangAnchor, ref cutAny);
                    ExecuteCoalescedSweepBatch(
                        unit, store, net, touchedTiles, coalAssayFn,
                        batch.GetRange(mid, batch.Count - mid), false, capBankPerSec,
                        ref totalRemoved, ref totalAttempted, ref totalRefused,
                        ref refusedOverhang, ref overhangSign, ref overhangAnchor, ref cutAny);
                    return;
                }
                if (!isFunMode) {
                    var pieces = _rawSweeps.FindAll(s => s.Seq <= batch[0].Seq && s.SimTimeStart >= batch[0].SimTimeStart);
                    if (pieces.Count > 1) {
                        ExecuteCoalescedSweepBatch(
                            unit, store, net, touchedTiles, coalAssayFn,
                            pieces, false, capBankPerSec,
                            ref totalRemoved, ref totalAttempted, ref totalRefused,
                            ref refusedOverhang, ref overhangSign, ref overhangAnchor, ref cutAny);
                        return;
                    }
                }
                totalRefused++;
                refusedOverhang = true;
                var bad = batch[0];
                overhangSign = bad.SlewSign;
                overhangAnchor = bad.StartPose.BoomSlew;
                _overhangRefusalSeq = Math.Max(_overhangRefusalSeq, bad.Seq);
                return;
            }

            foreach (int t in cutTiles) touchedTiles?.Add(t);

            if (removed > 1e-6) {
                unit.RecordManualCut(removed, isFunMode ? double.PositiveInfinity : capBankPerSec, hasMaterial: true);
                totalRemoved += removed;
                cutAny = true;

                double[] delta = new double[before.Length];
                double sumDelta = 0.0;
                for (int i = 0; i < delta.Length; ++i) {
                    delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    sumDelta += delta[i];
                }
                if (!isFunMode && net != null) {
                    var lastSeg = batch[batch.Count - 1];
                    var tf = ExcavatorWheelKinematics.ComputeTransforms(unit.Spec, lastSeg.EndPose);
                    (double cal, double ash, double sul)? assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? coalAssayFn(tf.WheelHubCenter.x, tf.WheelHubCenter.y, tf.WheelHubCenter.z)
                        : null;
                    bool metered = unit.WheelFeed && unit.InterlocksEnabled;
                    double enqBefore = net.TotalEnqueuedBankM3;
                    net.EnqueueCut(delta, unit.Id, unit.AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul, metered);
                    double unqueued = removed - (net.TotalEnqueuedBankM3 - enqBefore);
                    if (unqueued > 1e-9)
                        store.NoteRemovedWithoutBelt(unqueued);
                } else {
                    store.NoteRemovedWithoutBelt(removed);
                }
            } else {
                unit.RecordManualCut(0.0, isFunMode ? double.PositiveInfinity : capBankPerSec, hasMaterial: false);
            }
        }

        /// <summary>
        /// Runs one strip through the exact same safe-reach and <see cref="AutoExcavatorUnit.CarveStripWithPullback"/>
        /// path used by <see cref="AutoExcavatorUnit"/> (enforcing I3 overhangs, I10 face slope limit, and I4 mass booking).
        /// Returns true if the strip was refused due to an overhang.
        /// </summary>
        static bool ExecuteManualStrip(
            AutoExcavatorUnit unit,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn,
            float midWorld,
            float halfArc,
            double capBankPerSec,
            out double removed,
            out bool pulledBack)
        {
            removed = 0.0;
            pulledBack = false;
            unit.ComputeManualStripGeometry(store, out double floorZ, out double window, out double rIn, out double rTerraceOut, out double tanB);

            long refusedBefore = store.RefusedCuts;
            double[] before = (double[])store.RemovedByClass.Clone();

            double rCutOut = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                store, unit.Pos.X, unit.Pos.Y, midWorld, halfArc, halfArc,
                rIn, rTerraceOut, floorZ, window, tanB);

            // If Auto Mode's terrace HighWindow (e.g. 30 m) caused overhang pullback on a taller real bench (e.g. 35..38 m),
            // retry using the machine's full physical bench reach (Spec.MaxBench, e.g. 38.88 m for Bagger 288) while still
            // enforcing I10 FaceLimitTan for the full cut height. Standard benches within HighWindow stay bit-identical to Auto Mode.
            if (rCutOut < rTerraceOut - 1e-3 && unit.Spec != null) {
                double fullWindow = unit.Z + unit.Spec.MaxBench - floorZ;
                if (fullWindow > window + 0.5) {
                    double fullTanB = store.DigMode == DigMode.ExactBoolean
                        ? Math.Min(tanB, store.FaceLimitTan(unit.Pos.X, unit.Pos.Y, floorZ, fullWindow))
                        : tanB;
                    double rCutFull = AutoExcavatorUnit.ResolveSafeReachWithoutOverhang(
                        store, unit.Pos.X, unit.Pos.Y, midWorld, halfArc, halfArc,
                        rIn, rTerraceOut, floorZ, fullWindow, fullTanB);
                    if (rCutFull > rCutOut + 0.5) {
                        window = fullWindow;
                        tanB = fullTanB;
                        rCutOut = rCutFull;
                    }
                }
            }

            if (rCutOut < 0.0) {
                store.NoteUnreachableStrip();
                return true;
            }

            pulledBack = rCutOut < rTerraceOut - 1e-3;
            var cutTiles = AutoExcavatorUnit.CarveStripWithPullback(
                store, unit.Pos.X, unit.Pos.Y, midWorld, halfArc, rIn,
                ref rCutOut, ref pulledBack, floorZ, window, tanB, out removed);

            foreach (int t in cutTiles) touchedTiles?.Add(t);

            bool refused = store.RefusedCuts > refusedBefore;
            if (refused) {
                removed = 0.0;
                return true;
            }

            if (removed > 0.05) {
                unit.RecordManualCut(removed, capBankPerSec, hasMaterial: true);
                double[] delta = new double[before.Length];
                double sumDelta = 0.0;
                for (int i = 0; i < delta.Length; ++i) {
                    delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    sumDelta += delta[i];
                }
                if (net != null) {
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? AutoExcavatorUnit.WheelAssay(coalAssayFn, unit.Pos, midWorld, rIn, rCutOut, floorZ, window)
                        : null;
                    bool metered = unit.WheelFeed && unit.InterlocksEnabled;
                    net.EnqueueCut(delta, unit.Id, unit.AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul, metered);
                } else {
                    store.NoteRemovedWithoutBelt(removed);
                }
            } else {
                if (removed > 0.0 && net == null)
                    store.NoteRemovedWithoutBelt(removed);
                unit.RecordManualCut(0.0, capBankPerSec, hasMaterial: false);
            }
            return false;
        }

        /// <summary>
        /// Pre-move invariant I1 check: enforces the shared <see cref="AutoExcavatorUnit.TravelStepAllowed"/> gate,
        /// checks the independent <see cref="AutoExcavatorUnit.RecentTravel"/> history (matching <see cref="MineInvariants.CrawlerGradeOnTheGround"/>),
        /// and checks the local <see cref="TerrainPlanner.GradeBaselineM"/> longitudinal slope centered at <paramref name="candPos"/>
        /// so even a first short step into a steep slope is refused immediately.
        /// </summary>
        internal static bool CanMoveManualStep(
            AutoExcavatorUnit unit,
            DgmTileStore store,
            Vector2 candPos,
            Vector2 heading,
            float stepLen,
            out string why)
        {
            if (!unit.TravelStepAllowed(store, candPos, heading, stepLen, out why))
                return false;

            double lim = unit.Spec?.MaxTravelGradeDeg ?? 3.18;
            double tol = TerrainPlanner.GradeToleranceDeg;
            double maxAllowed = lim + tol;

            // Check local longitudinal grade over GradeBaselineM centered on candPos (catches steep faces on the very first step,
            // while still allowing the operator to back away from a local DGM bump onto strictly flatter ground)
            double curLocalGrade = MeasureLocalBaselineGradeDeg(store, unit.Pos, heading);
            double localGrade = MeasureLocalBaselineGradeDeg(store, candPos, heading);
            if (localGrade > maxAllowed && localGrade > curLocalGrade + 1e-6) {
                why = $"local baseline grade {localGrade:F2} deg (limit {lim:F2})";
                return false;
            }

            // Check independent RecentTravel baseline window (guarantees MineInvariants.CrawlerGradeOnTheGround stays 0)
            if (!unit.RecentTravelStepAllowed(store, candPos, stepLen, out why))
                return false;

            return true;
        }

        internal static double MeasureLocalBaselineGradeDeg(DgmTileStore store, Vector2 pos, Vector2 unitDir)
        {
            if (store == null) return 0.0;
            float half = (float)(TerrainPlanner.GradeBaselineM * 0.5);
            double zFwd = store.SampleHeight(pos.X + unitDir.X * half, pos.Y + unitDir.Y * half);
            double zBack = store.SampleHeight(pos.X - unitDir.X * half, pos.Y - unitDir.Y * half);
            return Math.Atan(Math.Abs(zFwd - zBack) / TerrainPlanner.GradeBaselineM) * 180.0 / Math.PI;
        }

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
