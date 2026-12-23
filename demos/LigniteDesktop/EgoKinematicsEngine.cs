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
    /// Immutable 60/144 Hz pose snapshot published lock-free from <see cref="EgoKinematicsEngine"/> to the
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
        public float GroundPitch { get; init; }
        public float GroundRoll { get; init; }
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
        public Vector3? RefusalSpot { get; init; }
        public string LookaheadText { get; init; } = "";
    }

    /// <summary>
    /// Immutable status feedback published lock-free from the simulation worker back to
    /// <see cref="EgoKinematicsEngine"/> after coalescing and committing swept cuts and metering wheel feed.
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
        public EgoObstacles Obstacles { get; init; } = EgoObstacles.None;
    }

    /// <summary> Every reason the ego mode can give for doing nothing, with the sentence the operator reads. </summary>
    public static class EgoReasons
    {
        public const string MachineDown = "blocked: machine down";
        public const string PitBoundary = "blocked: pit boundary";
        public const string Slope = "blocked: slope";
        public const string BoomWouldHit = "boom would hit terrain — lift boom ↑ or turn Wheel ON (Space)";
        public const string TerraceDepth = "terrace depth limit — slew ←/→ to clear upper layer first";
        public const string BoomResting = "boom resting on terrain — turn Wheel ON (Space) to cut";
        public const string BoomCollision = "boom collision — lift boom ↑ or turn Wheel ON (Space)";
        public const string BoomAtTop = "boom at its upper end stop";
        public const string BoomAtBottom = "boom at its lower end stop";
        public const string BeltFull = "blocked: belt full";
        public const string BeltDisconnected = "blocked: belt disconnected";
        public const string Overhang = "blocked: face above reach / overhang (raise boom ↑ or reverse slew)";
        public const string WouldOverhang = "blocked: would leave an overhang";
        public const string Digesting = "digesting cut (capacity limit)";
        public const string WheelInAir = "wheel in air — drive closer (W) or dip boom ↓";
        public const string AtCapacityPrefix = "wheel is digging at full capacity";
        public const string KeysNotReaching = "keys not reaching the 3D view";
        public const string BodyHitsGround = "boom or counterweight would hit the ground";
        public const string WheelTooHigh = "face higher than the wheel reaches";
        public const string BeltInTheWay = "conveyor belt in the way";
        public const string MachineInTheWay = "another machine in the way";

        static readonly Dictionary<string, (string En, string De)> Texts = new Dictionary<string, (string En, string De)>(StringComparer.Ordinal) {
            [MachineDown] = ("The excavator has broken down and waits for repair.", "Der Bagger ist ausgefallen und wartet auf die Reparatur."),
            [PitBoundary] = ("You are at the edge of the map.", "Du bist am Rand der Karte."),
            [Slope] = ("Too steep to drive there.", "Dort ist es zum Fahren zu steil."),
            [BoomWouldHit] = ("The bucket wheel would hit the ground. Lift the boom (↑) or start the wheel (Space).", "Das Schaufelrad würde in den Boden fahren. Ausleger heben (↑) oder Rad einschalten (Leertaste)."),
            [TerraceDepth] = ("This is as deep as one pass goes. Swing left or right (←/→) to take off the layer first.", "Tiefer geht es in einem Durchgang nicht. Erst nach links oder rechts schwenken (←/→) und die Lage abtragen."),
            [BoomResting] = ("The bucket wheel rests on the ground. Start the wheel (Space) to dig.", "Das Schaufelrad liegt auf dem Boden. Zum Graben das Rad einschalten (Leertaste)."),
            [BoomCollision] = ("The slope is in the way of the swing. Lift the boom (↑) or start the wheel (Space).", "Die Böschung ist beim Schwenken im Weg. Ausleger heben (↑) oder Rad einschalten (Leertaste)."),
            [BoomAtTop] = ("The boom cannot go any higher.", "Höher geht der Ausleger nicht."),
            [BoomAtBottom] = ("The boom cannot go any lower.", "Tiefer geht der Ausleger nicht."),
            [BeltFull] = ("The conveyor belt is full. Wait until it has carried the material away.", "Das Förderband ist voll. Warte, bis es das Material abtransportiert hat."),
            [BeltDisconnected] = ("The excavator is not connected to a conveyor belt here. Drive back towards the belt.", "Hier hat der Bagger keine Verbindung zum Förderband. Fahr zurück zum Band."),
            [Overhang] = ("The face is higher than the wheel reaches; cutting here would leave an overhang. Lift the boom (↑) or swing back.", "Die Wand ist höher als das Rad reicht; hier zu schneiden ließe einen Überhang. Ausleger heben (↑) oder zurückschwenken."),
            [WouldOverhang] = ("Cutting here would leave an overhang. Swing back or lift the boom (↑).", "Hier zu schneiden ließe einen Überhang. Zurückschwenken oder Ausleger heben (↑)."),
            [Digesting] = ("The machine is still carrying away the last cut.", "Die Maschine fördert noch den letzten Schnitt ab."),
            [WheelInAir] = ("The wheel is turning in the air. Drive closer (W) or lower the boom (↓).", "Das Rad dreht in der Luft. Näher heranfahren (W) oder Ausleger senken (↓)."),
            [BodyHitsGround] = ("The boom or the counterweight would hit the slope.", "Ausleger oder Gegengewicht würden in die Böschung schlagen."),
            [WheelTooHigh] = ("The face is higher than the wheel reaches. Lift the boom (↑) or take the top off first.", "Die Wand ist höher als das Rad reicht. Ausleger heben (↑) oder erst oben abtragen."),
            [BeltInTheWay] = ("A conveyor belt is in the way.", "Ein Förderband ist im Weg."),
            [MachineInTheWay] = ("Another machine is in the way.", "Eine andere Maschine ist im Weg."),
            [KeysNotReaching] = ("Keys are not reaching the machine. Click into the 3D view.", "Die Tasten kommen nicht an. Klick in die 3D-Ansicht."),
        };

        /// <summary> The sentence for <paramref name="reason"/>; "" for no reason. </summary>
        public static string Text(string reason, bool de)
        {
            if (string.IsNullOrEmpty(reason)) return "";
            if (Texts.TryGetValue(reason, out var t)) return de ? t.De : t.En;
            if (reason.StartsWith(AtCapacityPrefix, StringComparison.Ordinal)) {
                string share = reason.Substring(reason.IndexOf("at ", AtCapacityPrefix.Length, StringComparison.Ordinal) + 3).Split('%')[0].Trim();
                return de
                    ? $"Das Rad gräbt so schnell, wie die Maschine fördern kann: {share} % der Tastengeschwindigkeit. Für mehr Tempo den Zeitraffer erhöhen."
                    : $"The wheel digs as fast as the machine can carry material away: {share} % of key speed. Raise the time scale to go faster.";
            }
            return reason;
        }
    }

    /// <summary> Keeps a message readable: a reason stays on screen for <see cref="HoldSeconds"/> after it last applied. </summary>
    public sealed class EgoMessageHold
    {
        public const double HoldSeconds = 3.0;
        string _reason = "";
        double _until;
        /// <summary> The place belonging to the reason on screen. </summary>
        public Vector3? Spot { get; private set; }

        public string Update(string reason, Vector3? spot, double nowSeconds)
        {
            if (!string.IsNullOrEmpty(reason)) {
                _reason = reason;
                Spot = spot;
                _until = nowSeconds + HoldSeconds;
            } else if (nowSeconds > _until) {
                _reason = "";
                Spot = null;
            }
            return _reason;
        }
    }

    /// <summary>
    /// Decoupled high-rate Ego kinematics and camera pose engine.
    /// <list type="bullet">
    /// <item>Reads ONLY an immutable <see cref="DgmTileStore.TerrainHeightSnapshot"/> (zero locks, never waits on Booleans or auto units).</item>
    /// <item>Advances canonical machine state on exact <see cref="FixedSimStepSec"/> ticks so identical inputs produce bit-identical
    /// <see cref="WheelSweepSegment"/> streams at 20, 60, and 144 FPS, while publishing smoothly interpolated poses for rendering.</item>
    /// <item>Records every swept bucket-wheel segment with its sim timestamps into an unbounded FIFO queue; never drops cuts on boom lift
    /// or wheel-off, and never blocks kinematics on Boolean completion.</item>
    /// <item>Computes wheel collision and height checks strictly through <see cref="ExcavatorWheelKinematics.ComputeTransforms"/>.</item>
    /// </list>
    /// </summary>
    public sealed class EgoKinematicsEngine
    {
        /// <summary> Canonical fixed simulation step (seconds) for deterministic, frame-rate-invariant sweep emission. </summary>
        public const double FixedSimStepSec = 0.25;
        /// <summary> Shortest state tick (seconds), used near real time so a key press moves the machine in the next frame. </summary>
        public const double MinSimStepSec = 1.0 / 60.0;
        /// <summary> State tick for a time scale: one tick per 60 Hz frame at low scales, never longer than <see cref="FixedSimStepSec"/>. </summary>
        public static double SimStepFor(double timeScale) => Math.Clamp(timeScale / 60.0, MinSimStepSec, FixedSimStepSec);
        /// <summary> Maximum planum micro-slope (degrees) that support dozers can smooth ahead of the crawlers; steeper slopes are genuine bench walls and strictly refused. </summary>
        public const double MaxDozerMicroSlopeDeg = 8.5;
        /// <summary> Maximum vertical elevation step (m) across the crawler footprint that support dozers can smooth on a planum. </summary>
        public const double MaxDozerStepM = 3.5;
        /// <summary> Target smooth grade (degrees) graded by the support dozers (strictly below Bagger 288's 3.18 deg I1 limit). </summary>
        public const double DozerTargetGradeDeg = 2.6;

        readonly ConcurrentQueue<WheelSweepSegment> _sweepQueue = new ConcurrentQueue<WheelSweepSegment>();
        readonly ConcurrentQueue<ManualPlanumGradeRequest> _planumGradeQueue = new ConcurrentQueue<ManualPlanumGradeRequest>();
        readonly object _overlayLock = new object();
        readonly List<WheelSweepSegment> _pendingOverlaySweeps = new List<WheelSweepSegment>();
        readonly List<(Vector2 pos, float z, float dist)> _recentTrail = new List<(Vector2, float, float)>();
        const int MaxPendingPlanumRequests = 4;

        public bool IsActive { get; private set; }
        public bool AutoPlanumAssist { get; set; } = true;
        public string UnitId { get; private set; } = "";
        public int UnitIndex { get; private set; } = -1;
        public ExcavatorSpec Spec { get; private set; }

        public Vector2 Pos { get; private set; }
        public float Z { get; private set; }
        public float Yaw { get; private set; }
        public float GroundPitch { get; private set; }
        public float GroundRoll { get; private set; }
        public float BoomSlew { get; private set; }
        public float BoomPitch { get; private set; }
        public float WheelSpin { get; private set; }
        public float SpeedMs { get; private set; }
        public double GroundSlopeDeg { get; private set; }
        public double CrossSlopeDeg { get; private set; }
        public double SimClockSec => _simClockSec;
        public string ActiveRefusalReason { get; private set; } = "";
        public string LookaheadText { get; private set; } = "";
        /// <summary> The place in the world the current reason is about, if it is about a place. </summary>
        public Vector3? RefusalSpot { get; private set; }

        double _simClockSec;
        double _simAccumSec;
        bool _hasEmittedWheelSweep;
        ExcavatorPoseState _lastEmittedEndPose;
        Vector2 _lastDozerGradePos;
        int _lastSlewSign;
        int _overhangBlockedSign;
        long _seenOverhangRefusalSeq;
        long _nextSweepSeq;
        long _nextPlanumSeq;
        long _poseSeq;
        float _trailAccumDist;
        bool _segOpen;
        ExcavatorPoseState _segStartPose;
        double _segStartSim;
        double _digCreditM3;
        double _capBankPerSec;
        int _digMovesLeft;
        /// <summary> The wheel moves only as fast as the machine can carry away what it cuts (not in REALLY Fun mode). </summary>
        public bool LimitDigRate { get; set; } = true;
        /// <summary> Share of the commanded wheel motion carried out in the last tick (1 = free; less = the wheel digs at its capacity). </summary>
        public double DigRateFraction { get; private set; } = 1.0;

        EgoPoseHandoff _latestPose;
        ManualCutFeedback _latestFeedback = new ManualCutFeedback();

        public EgoPoseHandoff LatestPose => Volatile.Read(ref _latestPose);
        public ManualCutFeedback LatestFeedback => Volatile.Read(ref _latestFeedback);
        public int PendingSweepCount => _sweepQueue.Count;
        public long EnqueuedSweepCount => Interlocked.Read(ref _nextSweepSeq);
        public int PendingCutCount => PendingSweepCount;
        public long EnqueuedCutCount => EnqueuedSweepCount;
        public int PendingPlanumGradeCount => _planumGradeQueue.Count;
        public long EnqueuedPlanumGradeCount => Interlocked.Read(ref _nextPlanumSeq);
        public double LastFrameStepMs { get; private set; }
        public double MaxFrameStepMs { get; private set; }

        public void PublishFeedback(ManualCutFeedback feedback)
        {
            if (feedback == null) return;
            Volatile.Write(ref _latestFeedback, feedback);
            TrimCommittedOverlaySweeps(feedback.LastProcessedCutSeq);
        }

        public void Attach(AutoExcavatorUnit unit, int unitIndex, DgmTileStore.TerrainHeightSnapshot heightSnap)
        {
            if (unit == null) return;
            ClearAllQueues();
            UnitId = unit.Id;
            UnitIndex = unitIndex;
            Spec = unit.Spec ?? ExcavatorSpec.Bagger288;
            Pos = unit.Pos;
            Z = heightSnap != null ? heightSnap.SampleHeight(Pos.X, Pos.Y) : (float)unit.Z;
            Yaw = unit.Yaw;
            ComputeGroundTilt(heightSnap, Pos, Yaw, out float gp, out float gr);
            GroundPitch = gp;
            GroundRoll = gr;
            BoomSlew = unit.BoomSlew;
            BoomPitch = Math.Clamp(unit.BoomPitch, ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
            WheelSpin = unit.WheelSpin;
            SpeedMs = 0f;
            ActiveRefusalReason = "";
            LookaheadText = "";
            _simClockSec = 0.0;
            _simAccumSec = 0.0;
            _hasEmittedWheelSweep = false;
            _lastEmittedEndPose = default;
            _lastDozerGradePos = new Vector2(float.NaN, float.NaN);
            _lastSlewSign = 0;
            _overhangBlockedSign = 0;
            _seenOverhangRefusalSeq = 0;
            _trailAccumDist = 0f;
            _segOpen = false;
            _digCreditM3 = 0.0;
            _capBankPerSec = Spec.CapacityLooseM3PerHour > 0
                ? unit.PerformanceFactor * Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            DigRateFraction = 1.0;
            _recentTrail.Clear();
            _recentTrail.Add((Pos, Z, 0f));
            MaxFrameStepMs = 0.0;
            LastFrameStepMs = 0.0;
            long curSeq = Interlocked.Read(ref _nextSweepSeq);
            Volatile.Write(ref _latestFeedback, new ManualCutFeedback {
                LastProcessedCutSeq = curSeq,
                HasDigBudget = true,
                ManualBankM3 = unit.ManualExcavatedBankM3,
                ManualTravelM = unit.ManualTravelM
            });
            IsActive = true;
            PublishPose(CurrentPoseState(), wheelOn: false, ignoreBreakdowns: false, reallyFunMode: false, travelStepM: 0f);
        }

        public void Detach()
        {
            IsActive = false;
            UnitId = "";
            UnitIndex = -1;
            ClearAllQueues();
            Volatile.Write(ref _latestPose, null);
        }

        /// <summary>
        /// Drains all currently queued <see cref="WheelSweepSegment"/>s in strict FIFO sim-time order
        /// so the simulation worker can coalesce them into ONE exact union cutter per worker tick.
        /// </summary>
        public int DrainAllSweepSegments(string unitId, List<WheelSweepSegment> dest)
        {
            if (dest == null) return 0;
            int added = 0;
            while (_sweepQueue.TryDequeue(out var seg)) {
                if (string.IsNullOrEmpty(unitId) || seg.UnitId == unitId) {
                    dest.Add(seg);
                    added++;
                }
            }
            return added;
        }

        /// <summary>
        /// Returns a thread-safe snapshot of swept wheel segments emitted by kinematics that have not
        /// yet been committed by the simulation worker (rendered as a translucent cut-front overlay).
        /// </summary>
        public WheelSweepSegment[] GetPendingOverlaySweeps()
        {
            var fb = Volatile.Read(ref _latestFeedback);
            long committedSeq = fb?.LastProcessedCutSeq ?? 0;
            lock (_overlayLock) {
                TrimCommittedOverlaySweepsLocked(committedSeq);
                if (_pendingOverlaySweeps.Count == 0) return Array.Empty<WheelSweepSegment>();
                return _pendingOverlaySweeps.ToArray();
            }
        }

        public bool TryDequeuePlanumGradeRequest(out ManualPlanumGradeRequest req) => _planumGradeQueue.TryDequeue(out req);

        public void DrainPlanumGradeQueue()
        {
            while (_planumGradeQueue.TryDequeue(out _)) { }
        }

        void ClearAllQueues()
        {
            while (_sweepQueue.TryDequeue(out _)) { }
            DrainPlanumGradeQueue();
            lock (_overlayLock) _pendingOverlaySweeps.Clear();
        }

        void TrimCommittedOverlaySweeps(long committedSeq)
        {
            lock (_overlayLock) TrimCommittedOverlaySweepsLocked(committedSeq);
        }

        void TrimCommittedOverlaySweepsLocked(long committedSeq)
        {
            if (_pendingOverlaySweeps.Count == 0) return;
            int drop = 0;
            while (drop < _pendingOverlaySweeps.Count && _pendingOverlaySweeps[drop].Seq <= committedSeq)
                drop++;
            if (drop > 0)
                _pendingOverlaySweeps.RemoveRange(0, drop);
        }

        ExcavatorPoseState CurrentPoseState()
            => new ExcavatorPoseState(Pos, Z, Yaw, GroundPitch, GroundRoll, BoomSlew, BoomPitch, WheelSpin);

        /// <summary>
        /// Advances Ego kinematics and camera pose by one render frame (<paramref name="realDt"/> seconds)
        /// reading ONLY the immutable <paramref name="heightSnap"/>. Never blocks on the simulation worker.
        /// Canonical state advances strictly on <see cref="FixedSimStepSec"/> ticks for frame-rate invariance
        /// across 20, 60, and 144 FPS; visual display pose smoothly previews the fractional sub-tick remainder.
        /// </summary>
        public EgoPoseHandoff StepFrame(
            float realDt,
            float funSpeedScale,
            ManualControlInput input,
            DgmTileStore.TerrainHeightSnapshot heightSnap)
        {
            if (!IsActive || heightSnap == null) return LatestPose;
            long t0 = Stopwatch.GetTimestamp();

            double safeRealDt = float.IsFinite(realDt) && realDt > 0f ? Math.Min(0.10, (double)realDt) : (1.0 / 60.0);
            double scale = float.IsFinite(funSpeedScale)
                ? Math.Clamp((double)funSpeedScale, 1.0, ManualExcavatorController.MaxFunSpeedMultiplier)
                : 1.0;

            var fb = Volatile.Read(ref _latestFeedback) ?? new ManualCutFeedback();
            bool reallyFun = input.ReallyFunMode;

            // Apply overhang refusal anchor feedback from sim worker (once per refusal event, skipped in REALLY Fun Mode)
            if (!reallyFun && fb.LastCutRefusedOverhang && fb.OverhangRefusalSeq > _seenOverhangRefusalSeq) {
                _seenOverhangRefusalSeq = fb.OverhangRefusalSeq;
                _overhangBlockedSign = fb.OverhangRefusedSlewSign;
                BoomSlew = Wrap(fb.OverhangStopAnchorSlew);
                // the cutter continues from the stop: no piece over the refused range
                _segOpen = false;
                _lastEmittedEndPose = CurrentPoseState();
            }
            if (reallyFun) _overhangBlockedSign = 0;

            _simAccumSec = Math.Min(20.0, _simAccumSec + safeRealDt * scale);

            float travelStepM = 0f;
            int ticksRun = 0;
            double step = SimStepFor(scale);
            while (_simAccumSec >= step - 1e-6) {
                _simAccumSec = Math.Max(0.0, _simAccumSec - step);
                StepCanonicalTick(step, input, heightSnap, fb, ref travelStepM);
                ticksRun++;
            }

            if (ticksRun == 0) {
                // Keep ground slope / lookahead fresh even on high-Hz frames between canonical ticks
                Z = heightSnap.SampleHeight(Pos.X, Pos.Y);
                ComputeGroundTilt(heightSnap, Pos, Yaw, out float gp, out float gr);
                GroundPitch = gp;
                GroundRoll = gr;
                Vector2 curHeading = new Vector2(MathF.Cos(Yaw), MathF.Sin(Yaw));
                double width = Spec?.Width ?? 46.0;
                heightSnap.FootprintPlaneSlope(Pos, curHeading, width, out double lg, out double cg, out _, out _);
                GroundSlopeDeg = lg;
                CrossSlopeDeg = cg;
            }

            // Compute smooth non-mutating visual preview pose for sub-tick remainder so 60/144 Hz rendering
            // stays completely fluid at 1x speed without perturbing canonical FixedSimStepSec state.
            var visualPose = ComputeVisualPreviewPose(CurrentPoseState(), (float)_simAccumSec, input, heightSnap, fb);
            var poseHandoff = PublishPose(visualPose, input.WheelOn, input.IgnoreBreakdowns, reallyFun, travelStepM);
            RecordTiming(t0);
            return poseHandoff;
        }

        void StepCanonicalTick(
            double dtD,
            ManualControlInput input,
            DgmTileStore.TerrainHeightSnapshot heightSnap,
            ManualCutFeedback fb,
            ref float travelStepM)
        {
            float dt = (float)dtD;
            double tickStartSec = _simClockSec;
            double tickEndSec = tickStartSec + dtD;
            _simClockSec = tickEndSec;

            bool reallyFun = input.ReallyFunMode;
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
            ComputeGroundTilt(heightSnap, Pos, Yaw, out float gp0, out float gr0);
            GroundPitch = gp0;
            GroundRoll = gr0;
            heightSnap.FootprintPlaneSlope(Pos, curHeading, width, out double curFootLong, out double curFootCross, out _, out _);
            GroundSlopeDeg = curFootLong;
            CrossSlopeDeg = curFootCross;
            SpeedMs = 0f;

            ExcavatorPoseState startPose = CurrentPoseState();

            string localRefusal = "";
            bool dozerGradingNow = false;
            RefusalSpot = null;
            DigRateFraction = 1.0;
            // dig credit: what the wheel may remove now (unused credit does not pile up beyond one second of digging)
            double cap = fb.CapBankPerSec > 0 ? fb.CapBankPerSec : _capBankPerSec;
            bool metered = LimitDigRate && !reallyFun && input.WheelOn && double.IsFinite(cap) && cap > 0;
            // driving, boom and swing held together share the credit, so none of them starves the others
            _digMovesLeft = (MathF.Abs(throttle) >= 0.05f ? 1 : 0) + (pitchIn > 1e-4f ? 1 : 0) + (MathF.Abs(slewIn) > 1e-4f ? 1 : 0);
            if (metered)
                _digCreditM3 = Math.Min(cap * Math.Max(1.0, dtD), _digCreditM3 + cap * dtD);

            if (!reallyFun && fb.IsDown && !input.IgnoreBreakdowns) {
                if (MathF.Abs(throttle) > 1e-3f || MathF.Abs(steer) > 1e-3f || MathF.Abs(slewIn) > 1e-3f || MathF.Abs(pitchIn) > 1e-3f || input.WheelOn)
                    localRefusal = EgoReasons.MachineDown;
                ActiveRefusalReason = localRefusal;
                return;
            }

            // 1. Crawler travel & steering using 5x5 footprint least-squares plane + support-dozer micro-planum assist
            if (MathF.Abs(throttle) >= 0.05f) {
                float speed = throttle * ManualExcavatorController.DriveSpeedMs * rateScale;
                float stepLen = MathF.Abs(speed) * dt;
                float movingTurnCap = MathF.Max(MathF.Abs(speed) / MathF.Max(10f, ManualExcavatorController.MinTurnRadiusM),
                    ManualExcavatorController.InPlaceTurnRateRadPerS * 0.5f * rateScale);
                float turnRate = steer * MathF.Min(movingTurnCap, ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale) * MathF.Sign(throttle);
                float dYaw = turnRate * dt;
                float candYaw = Wrap(Yaw + dYaw);
                Vector2 heading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                Vector2 moveDir = speed >= 0f ? heading : -heading;
                Vector2 candPos = Pos + moveDir * stepLen;

                if (candPos.X < ManualExcavatorController.MapBoundaryMarginM || candPos.Y < ManualExcavatorController.MapBoundaryMarginM
                    || candPos.X > heightSnap.WidthMetres - ManualExcavatorController.MapBoundaryMarginM
                    || candPos.Y > heightSnap.HeightMetres - ManualExcavatorController.MapBoundaryMarginM) {
                    localRefusal = EgoReasons.PitBoundary;
                    RefusalSpot = new Vector3(candPos.X, candPos.Y, heightSnap.SampleHeight(candPos.X, candPos.Y));
                } else {
                    double candGrade, candCross;
                    bool moveAllowed = true;
                    if (reallyFun) {
                        heightSnap.FootprintPlaneSlope(candPos, heading, width, out candGrade, out candCross, out _, out _);
                    } else {
                        int verdict = EvaluateDriveOnSnapshot(heightSnap, candPos, heading, moveDir, stepLen, width, maxAllowedGrade, maxAllowedCross,
                            out candGrade, out candCross, out double candZMean);
                        if (verdict == 0) {
                            localRefusal = EgoReasons.Slope;
                            moveAllowed = false;
                            RefusalSpot = SpotAhead(heightSnap, candPos, moveDir);
                        } else {
                            // Prevent ramming a lowered non-spinning bucket wheel straight into a slope while Wheel OFF
                            if (!input.WheelOn) {
                                float candGroundZ = heightSnap.SampleHeight(candPos.X, candPos.Y);
                                ComputeGroundTilt(heightSnap, candPos, candYaw, out float cgp, out float cgr);
                                var candPose = new ExcavatorPoseState(candPos, candGroundZ, candYaw, cgp, cgr, Wrap(BoomSlew - dYaw), BoomPitch, WheelSpin);
                                double curWheelPeak = ExcavatorWheelKinematics.SampleWheelTerrainPeak(heightSnap, Spec, startPose);
                                double candWheelPeak = ExcavatorWheelKinematics.SampleWheelTerrainPeak(heightSnap, Spec, candPose);
                                double candFloorZ = ExcavatorWheelKinematics.ComputeTransforms(Spec, candPose).BottomBucketZ;
                                if (candWheelPeak > candFloorZ + 2.0 && candWheelPeak > curWheelPeak + 0.25) {
                                    localRefusal = EgoReasons.BoomWouldHit;
                                    moveAllowed = false;
                                    RefusalSpot = WheelSpot(candPose);
                                }
                            }
                            if (moveAllowed && verdict == 2) {
                                dozerGradingNow = true;
                                speed *= 0.75f;
                                stepLen = MathF.Abs(speed) * dt;
                                candPos = Pos + moveDir * stepLen;
                                TryEnqueuePlanumGrade(Pos, moveDir, Z, candZMean, width);
                            }
                        }
                    }

                    if (moveAllowed && !reallyFun) {
                        var cand = new ExcavatorPoseState(candPos, heightSnap.SampleHeight(candPos.X, candPos.Y), candYaw, GroundPitch, GroundRoll, Wrap(BoomSlew - dYaw), BoomPitch, WheelSpin);
                        moveAllowed = !Blocks(heightSnap, CurrentPoseState(), cand, input.WheelOn, fb.Obstacles, ref localRefusal);
                    }

                    if (moveAllowed && metered) {
                        var cand = new ExcavatorPoseState(candPos, heightSnap.SampleHeight(candPos.X, candPos.Y), candYaw, GroundPitch, GroundRoll, Wrap(BoomSlew - dYaw), BoomPitch, WheelSpin);
                        float share = TakeDigCredit(heightSnap, CurrentPoseState(), cand);
                        if (share < 1f) {
                            dYaw *= share;
                            candYaw = Wrap(Yaw + dYaw);
                            stepLen *= share;
                            speed *= share;
                            candPos = Pos + moveDir * stepLen;
                        }
                    }

                    if (moveAllowed) {
                        Pos = candPos;
                        Yaw = candYaw;
                        BoomSlew = Wrap(BoomSlew - dYaw);
                        Z = heightSnap.SampleHeight(Pos.X, Pos.Y);
                        ComputeGroundTilt(heightSnap, Pos, Yaw, out float gp1, out float gr1);
                        GroundPitch = gp1;
                        GroundRoll = gr1;
                        _overhangBlockedSign = 0;
                        SpeedMs = speed;
                        travelStepM += stepLen;
                        GroundSlopeDeg = candGrade;
                        CrossSlopeDeg = candCross;
                        RecordTrail(Pos, Z, stepLen);
                    }
                }
            } else if (MathF.Abs(steer) > 1e-4f) {
                float dYaw = steer * ManualExcavatorController.InPlaceTurnRateRadPerS * rateScale * dt;
                float candYaw = Wrap(Yaw + dYaw);
                Vector2 candHeading = new Vector2(MathF.Cos(candYaw), MathF.Sin(candYaw));
                heightSnap.FootprintPlaneSlope(Pos, candHeading, width, out _, out double newCross, out _, out _);
                if (!reallyFun && newCross > maxAllowedCross && newCross > CrossSlopeDeg + 1e-6 && (!AutoPlanumAssist || newCross > MaxDozerMicroSlopeDeg)) {
                    localRefusal = EgoReasons.Slope;
                } else if (reallyFun || !Blocks(heightSnap, CurrentPoseState(), new ExcavatorPoseState(Pos, Z, candYaw, GroundPitch, GroundRoll, Wrap(BoomSlew - dYaw), BoomPitch, WheelSpin), input.WheelOn, fb.Obstacles, ref localRefusal)) {
                    Yaw = candYaw;
                    BoomSlew = Wrap(BoomSlew - dYaw);
                    ComputeGroundTilt(heightSnap, Pos, Yaw, out float gp1, out float gr1);
                    GroundPitch = gp1;
                    GroundRoll = gr1;
                    _overhangBlockedSign = 0;
                    CrossSlopeDeg = newCross;
                }
            }

            LookaheadText = reallyFun
                ? "REALLY FUN: no limits (drive & dig anywhere)"
                : ComputeLookaheadSummary(heightSnap, Pos, new Vector2(MathF.Cos(Yaw), MathF.Sin(Yaw)), width, maxAllowedGrade, dozerGradingNow);

            double maxTerraceBiteM = Math.Max(12.0, (Spec?.Wheel ?? 21.6) * 0.85);
            var prePitchPose = CurrentPoseState();
            double curWheelPeakZ = ExcavatorWheelKinematics.SampleWheelTerrainPeak(heightSnap, Spec, prePitchPose);

            // 2. Boom hoist pitch using shared ExcavatorWheelKinematics (NEVER cancels or drops queued sweeps on lift!)
            if (MathF.Abs(pitchIn) > 1e-4f) {
                float dPitch = pitchIn * ManualExcavatorController.BoomPitchRateRadPerS * rateScale * dt;
                float candPitch = Math.Clamp(BoomPitch + dPitch, ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
                if (!reallyFun && dPitch > 0f) {
                    double curFloorZ = ExcavatorWheelKinematics.ComputeTransforms(Spec, prePitchPose).BottomBucketZ;
                    var candPose = new ExcavatorPoseState(Pos, Z, Yaw, GroundPitch, GroundRoll, BoomSlew, candPitch, WheelSpin);
                    double candFloorZ = ExcavatorWheelKinematics.ComputeTransforms(Spec, candPose).BottomBucketZ;
                    double minAllowedFloorZ = input.WheelOn ? (curWheelPeakZ - maxTerraceBiteM) : (curWheelPeakZ - 0.5);
                    if (candFloorZ < minAllowedFloorZ) {
                        if (curFloorZ > minAllowedFloorZ + 0.05) {
                            float contactPitch = BoomPitchForBottomZ(Spec, Z, GroundPitch, GroundRoll, minAllowedFloorZ);
                            BoomPitch = Math.Clamp(MathF.Max(BoomPitch, contactPitch), ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
                        }
                        localRefusal = input.WheelOn
                            ? EgoReasons.TerraceDepth
                            : EgoReasons.BoomResting;
                        RefusalSpot = WheelSpot(prePitchPose);
                    } else {
                        BoomPitch = candPitch;
                    }
                } else {
                    BoomPitch = candPitch;
                }
                if (!reallyFun && BoomPitch != prePitchPose.BoomPitch && Blocks(heightSnap, prePitchPose, CurrentPoseState(), input.WheelOn, fb.Obstacles, ref localRefusal))
                    BoomPitch = prePitchPose.BoomPitch;
                if (metered && BoomPitch > prePitchPose.BoomPitch) {
                    var cand = CurrentPoseState();
                    float share = TakeDigCredit(heightSnap, prePitchPose, cand);
                    if (share < 1f) BoomPitch = prePitchPose.BoomPitch + (BoomPitch - prePitchPose.BoomPitch) * share;
                }
                _overhangBlockedSign = 0;
                if (dPitch < 0f && prePitchPose.BoomPitch <= ManualExcavatorController.MinBoomPitchRad) { localRefusal = EgoReasons.BoomAtTop; RefusalSpot = null; }
                if (dPitch > 0f && prePitchPose.BoomPitch >= ManualExcavatorController.MaxBoomPitchRad) { localRefusal = EgoReasons.BoomAtBottom; RefusalSpot = null; }
            }

            // 3. Superstructure slew & wheel-sweep segment emission (NEVER drops queued sweeps on Wheel OFF!)
            if (!input.WheelOn) {
                if (_segOpen) CloseSegment(tickStartSec, startPose, input.IgnoreBreakdowns, reallyFun);
                _hasEmittedWheelSweep = false;
                WheelSpin -= MathF.Min(0.15f, dt * 0.25f);
                if (MathF.Abs(slewIn) > 1e-4f) {
                    int slewSign = slewIn > 0f ? 1 : -1;
                    float dSlew = slewIn * ManualExcavatorController.SlewRateRadPerS * rateScale * dt;
                    float candSlew = Wrap(BoomSlew + dSlew);
                    if (!reallyFun) {
                        var curPose = CurrentPoseState();
                        double curFloorZ = ExcavatorWheelKinematics.ComputeTransforms(Spec, curPose).BottomBucketZ;
                        var probePose = new ExcavatorPoseState(Pos, Z, Yaw, GroundPitch, GroundRoll, Wrap(candSlew + slewSign * 0.04f), BoomPitch, WheelSpin);
                        double nextWheelPeakZ = ExcavatorWheelKinematics.SampleWheelTerrainPeak(heightSnap, Spec, probePose);
                        if (nextWheelPeakZ > curFloorZ + 1.5 && nextWheelPeakZ >= curWheelPeakZ - 0.5) {
                            localRefusal = EgoReasons.BoomCollision;
                            RefusalSpot = WheelSpot(probePose);
                        } else if (!Blocks(heightSnap, curPose, new ExcavatorPoseState(Pos, Z, Yaw, GroundPitch, GroundRoll, candSlew, BoomPitch, WheelSpin), false, fb.Obstacles, ref localRefusal)) {
                            BoomSlew = candSlew;
                        }
                    } else {
                        BoomSlew = candSlew;
                    }
                }
                _lastSlewSign = 0;
                _overhangBlockedSign = 0;
                ActiveRefusalReason = !string.IsNullOrEmpty(localRefusal) ? localRefusal
                    : (!reallyFun && fb.BeltFull ? EgoReasons.BeltFull : "");
                return;
            }

            WheelSpin -= MathF.Min(0.95f, dt * 1.4f);

            if (!reallyFun) {
                if ((fb.BeltDisconnected || fb.BeltFull) && _segOpen) CloseSegment(tickStartSec, startPose, input.IgnoreBreakdowns, reallyFun);
                if (fb.BeltDisconnected) {
                    ActiveRefusalReason = EgoReasons.BeltDisconnected;
                    RefusalSpot = null;
                    return;
                }
                if (fb.BeltFull) {
                    ActiveRefusalReason = EgoReasons.BeltFull;
                    RefusalSpot = null;
                    return;
                }
            }

            int emitSlewSign = _lastSlewSign != 0 ? _lastSlewSign : 1;
            if (MathF.Abs(slewIn) > 1e-4f) {
                int slewSign = slewIn > 0f ? 1 : -1;
                if (_lastSlewSign != 0 && _lastSlewSign != slewSign)
                    _overhangBlockedSign = 0;
                _lastSlewSign = slewSign;
                emitSlewSign = slewSign;

                if (!reallyFun && _overhangBlockedSign == slewSign) {
                    localRefusal = EgoReasons.Overhang;
                    RefusalSpot = WheelSpot(CurrentPoseState());
                } else {
                    float dSlew = slewIn * ManualExcavatorController.SlewRateRadPerS * rateScale * dt;
                    if (!reallyFun && Blocks(heightSnap, CurrentPoseState(), new ExcavatorPoseState(Pos, Z, Yaw, GroundPitch, GroundRoll, Wrap(BoomSlew + dSlew), BoomPitch, WheelSpin), true, fb.Obstacles, ref localRefusal)) {
                        dSlew = 0f;
                    } else if (metered) {
                        var before = CurrentPoseState();
                        var cand = new ExcavatorPoseState(Pos, Z, Yaw, GroundPitch, GroundRoll, Wrap(BoomSlew + dSlew), BoomPitch, WheelSpin);
                        dSlew *= TakeDigCredit(heightSnap, before, cand);
                    }
                    BoomSlew = Wrap(BoomSlew + dSlew);
                }
            }

            // Record every canonical swept segment with its sim timestamps; NEVER waits for geometry.
            // Deduplicate zero-motion ticks while stationary (C(P) U C(P) == C(P)): emit once on wheel
            // engage and whenever Pos, Yaw, BoomSlew, BoomPitch, or GroundPitch/Roll actually changed.
            var endPose = CurrentPoseState();
            bool commanded = MathF.Abs(throttle) >= 0.05f || MathF.Abs(steer) > 1e-4f || MathF.Abs(slewIn) > 1e-4f || MathF.Abs(pitchIn) > 1e-4f;
            bool moved = PosesDiffer(startPose, endPose) || (_hasEmittedWheelSweep && !_segOpen && PosesDiffer(_lastEmittedEndPose, endPose));
            if (_segOpen && _lastSlewSign != 0 && _lastSlewSign != _segSlewSign)
                CloseSegment(tickStartSec, startPose, input.IgnoreBreakdowns, reallyFun);
            if (moved && !_segOpen) {
                _segOpen = true;
                _segStartPose = PosesDiffer(startPose, endPose) ? startPose : _lastEmittedEndPose;
                _segStartSim = tickStartSec;
                _segSlewSign = emitSlewSign;
            }
            // segments end on the fixed 0.25 s grid of sim time, so near real time (many short ticks) the cutter gets the same pieces
            bool gridCrossed = Math.Floor(tickEndSec / FixedSimStepSec + 1e-6) > Math.Floor(tickStartSec / FixedSimStepSec + 1e-6);
            if (!_hasEmittedWheelSweep && !_segOpen) {
                // engage cut: the standing wheel cuts what it touches
                EnqueueSweepSegment(tickStartSec, tickEndSec, startPose, endPose, emitSlewSign, input.IgnoreBreakdowns, reallyFun);
                _hasEmittedWheelSweep = true;
                _lastEmittedEndPose = endPose;
            } else if (_segOpen && (!commanded || gridCrossed)) {
                CloseSegment(tickEndSec, endPose, input.IgnoreBreakdowns, reallyFun);
            }

            if (string.IsNullOrEmpty(localRefusal) && DigRateFraction < 0.5)
                localRefusal = FormattableString.Invariant($"wheel is digging at full capacity — moving at {Math.Max(1.0, DigRateFraction * 100.0):F0} % of key speed");
            ActiveRefusalReason = reallyFun ? "" : (!string.IsNullOrEmpty(localRefusal) ? localRefusal : (fb.SimRefusalReason ?? ""));
            if (RefusalSpot == null && (ActiveRefusalReason == EgoReasons.Overhang || ActiveRefusalReason == EgoReasons.WheelInAir))
                RefusalSpot = WheelSpot(CurrentPoseState());
        }

        int _segSlewSign = 1;

        void CloseSegment(double simEnd, in ExcavatorPoseState endPose, bool ignoreBreakdowns, bool reallyFunMode)
        {
            _segOpen = false;
            EnqueueSweepSegment(_segStartSim, simEnd, _segStartPose, endPose, _segSlewSign, ignoreBreakdowns, reallyFunMode);
            _hasEmittedWheelSweep = true;
            _lastEmittedEndPose = endPose;
        }

        /// <summary> Spends dig credit for the motion from <paramref name="from"/> to <paramref name="to"/> and returns the share of it the credit pays for. </summary>
        float TakeDigCredit(DgmTileStore.TerrainHeightSnapshot snap, in ExcavatorPoseState from, in ExcavatorPoseState to)
        {
            double v = EstimateBiteM3(snap, Spec, from, to);
            double allowed = Math.Max(0.0, _digCreditM3) / Math.Max(1, _digMovesLeft--);
            if (v <= allowed) {
                _digCreditM3 -= v;
                return 1f;
            }
            float share = (float)(allowed / v);
            _digCreditM3 -= allowed;
            DigRateFraction = Math.Min(DigRateFraction, share);
            return share;
        }

        /// <summary>
        /// Volume (m3) the wheel newly cuts when it moves from one pose to another, estimated on the height grid. Heights are read at the
        /// leading rim, ahead of everything already swept, so cuts that are still being computed are not counted twice.
        /// </summary>
        internal static double EstimateBiteM3(DgmTileStore.TerrainHeightSnapshot snap, ExcavatorSpec spec, in ExcavatorPoseState from, in ExcavatorPoseState to)
        {
            var a = ExcavatorWheelKinematics.ComputeTransforms(spec, from);
            var b = ExcavatorWheelKinematics.ComputeTransforms(spec, to);
            const int n = 8;
            double r = b.WheelRadius, w = b.WheelHalfWidth, dr = 2.0 * r / n;
            double volume = 0.0;
            for (int i = 0; i < n; ++i) {
                double lx = -r + (i + 0.5) * dr;
                double lz = -Math.Sqrt(Math.Max(0.0, r * r - lx * lx));
                var pa = a.TransformWheelHubPoint(lx, 0.0, lz);
                var pb = b.TransformWheelHubPoint(lx, 0.0, lz);
                var side = b.TransformWheelHubPoint(lx, 1.0, lz) - pb;
                var along = b.TransformWheelHubPoint(lx + 1.0, 0.0, lz) - b.TransformWheelHubPoint(lx, 0.0, lz);
                double mx = pb.x - pa.x, my = pb.y - pa.y;
                double sideways = (mx * side.x + my * side.y) / Math.Max(1e-9, Math.Sqrt(side.x * side.x + side.y * side.y));
                double forward = (mx * along.x + my * along.y) / Math.Max(1e-9, Math.Sqrt(along.x * along.x + along.y * along.y));
                var lead = b.TransformWheelHubPoint(lx, Math.Sign(sideways) * w, lz);
                double depth = Math.Max(0.0, snap.SampleHeight(lead.x, lead.y) - pb.z);
                volume += Math.Abs(sideways) * dr * depth;
                // moving down: the footprint sinks into what is below it
                double under = Math.Max(0.0, snap.SampleHeight(pb.x, pb.y) - pb.z);
                volume += dr * 2.0 * w * Math.Min(Math.Max(0.0, pa.z - pb.z), under);
                // moving along the wheel plane: only the leading end of the wheel meets new ground
                if ((forward > 0 && i == n - 1) || (forward < 0 && i == 0))
                    volume += Math.Abs(forward) * 2.0 * w * depth;
            }
            return volume;
        }

        /// <summary>
        /// True if the move takes a part further into the ground, a belt or a machine; a move that leaves such a place is always
        /// allowed. A turning wheel may enter ground it can cut, but not where the ground stands higher than its top.
        /// </summary>
        bool Blocks(DgmTileStore.TerrainHeightSnapshot snap, in ExcavatorPoseState from, in ExcavatorPoseState to, bool wheelOn, EgoObstacles obstacles, ref string refusal)
        {
            const double slack = 0.02;
            var a = EgoContact.Measure(snap, Spec, from, obstacles, wheelToo: !wheelOn);
            var b = EgoContact.Measure(snap, Spec, to, obstacles, wheelToo: !wheelOn);
            string why = null;
            Vector3 at = default;
            if (b.Machine > a.Machine + slack) { why = EgoReasons.MachineInTheWay; at = b.MachineAt; }
            else if (b.Belt > a.Belt + slack) { why = EgoReasons.BeltInTheWay; at = b.BeltAt; }
            else if (b.Ground > Math.Max(a.Ground, 0.0) + slack) { why = EgoReasons.BodyHitsGround; at = b.GroundAt; }
            else if (b.Wheel > Math.Max(a.Wheel, 0.5) + slack) { why = EgoReasons.BoomWouldHit; at = b.WheelAt; }
            else if (wheelOn) {
                double over = ExcavatorWheelKinematics.SampleWheelTerrainPeak(snap, Spec, to) - ExcavatorWheelKinematics.ComputeTransforms(Spec, to).TopBucketZ;
                double overBefore = ExcavatorWheelKinematics.SampleWheelTerrainPeak(snap, Spec, from) - ExcavatorWheelKinematics.ComputeTransforms(Spec, from).TopBucketZ;
                if (over > Math.Max(overBefore, 0.0) + slack) { why = EgoReasons.WheelTooHigh; at = WheelSpot(to); }
            }
            if (why == null) return false;
            refusal = why;
            RefusalSpot = at;
            return true;
        }

        Vector3 WheelSpot(in ExcavatorPoseState pose)
        {
            var hub = ExcavatorWheelKinematics.ComputeTransforms(Spec, pose).WheelHubCenter;
            return new Vector3((float)hub.x, (float)hub.y, (float)hub.z);
        }

        /// <summary> The steepest ground within 60 m ahead of a refused move: what the operator should look at. </summary>
        static Vector3 SpotAhead(DgmTileStore.TerrainHeightSnapshot snap, Vector2 pos, Vector2 dir)
        {
            Vector2 best = pos;
            double steepest = -1.0;
            float z0 = snap.SampleHeight(pos.X, pos.Y);
            for (float d = 6f; d <= 60f; d += 6f) {
                Vector2 p = pos + dir * d;
                float z = snap.SampleHeight(p.X, p.Y);
                double rise = Math.Abs(z - z0);
                z0 = z;
                if (rise > steepest) { steepest = rise; best = p; }
            }
            return new Vector3(best.X, best.Y, snap.SampleHeight(best.X, best.Y));
        }

        static bool PosesDiffer(in ExcavatorPoseState a, in ExcavatorPoseState b)
        {
            if (Vector2.DistanceSquared(a.Pos, b.Pos) > 1e-6f) return true;
            if (Math.Abs(a.Z - b.Z) > 1e-4) return true;
            if (MathF.Abs(Wrap(a.Yaw - b.Yaw)) > 1e-5f) return true;
            if (MathF.Abs(Wrap(a.BoomSlew - b.BoomSlew)) > 1e-5f) return true;
            if (MathF.Abs(a.BoomPitch - b.BoomPitch) > 1e-5f) return true;
            if (MathF.Abs(a.GroundPitch - b.GroundPitch) > 1e-5f) return true;
            if (MathF.Abs(a.GroundRoll - b.GroundRoll) > 1e-5f) return true;
            return false;
        }

        void EnqueueSweepSegment(
            double simStart,
            double simEnd,
            in ExcavatorPoseState startPose,
            in ExcavatorPoseState endPose,
            int slewSign,
            bool ignoreBreakdowns,
            bool reallyFunMode)
        {
            long seq = Interlocked.Increment(ref _nextSweepSeq);
            var seg = new WheelSweepSegment {
                Seq = seq,
                UnitId = UnitId,
                SimTimeStart = simStart,
                SimTimeEnd = simEnd,
                StartPose = startPose,
                EndPose = endPose,
                SlewSign = slewSign,
                IgnoreBreakdowns = ignoreBreakdowns,
                ReallyFunMode = reallyFunMode
            };
            _sweepQueue.Enqueue(seg);
            lock (_overlayLock) {
                _pendingOverlaySweeps.Add(seg);
                if (_pendingOverlaySweeps.Count > 256)
                    _pendingOverlaySweeps.RemoveRange(0, _pendingOverlaySweeps.Count - 256);
            }
        }

        ExcavatorPoseState ComputeVisualPreviewPose(
            in ExcavatorPoseState basePose,
            float remSimDt,
            ManualControlInput input,
            DgmTileStore.TerrainHeightSnapshot heightSnap,
            ManualCutFeedback fb)
        {
            if (remSimDt <= 1e-5f) return basePose;
            bool reallyFun = input.ReallyFunMode;
            if (!reallyFun && fb.IsDown && !input.IgnoreBreakdowns) return basePose;
            if (!reallyFun && input.WheelOn && (fb.BeltFull || fb.BeltDisconnected)) return basePose;

            float rateScale = input.PreciseMode ? 0.5f : 1.0f;
            float slewIn = SanitizeAxis(input.SlewInput);
            float pitchIn = SanitizeAxis(input.PitchInput);
            float vSlew = basePose.BoomSlew;
            if (MathF.Abs(slewIn) > 1e-4f && (reallyFun || !input.WheelOn || _overhangBlockedSign != (slewIn > 0f ? 1 : -1)))
                vSlew = Wrap(vSlew + slewIn * ManualExcavatorController.SlewRateRadPerS * rateScale * remSimDt * (float)DigRateFraction);
            float vPitch = basePose.BoomPitch;
            if (MathF.Abs(pitchIn) > 1e-4f && (reallyFun || pitchIn < 0f))
                vPitch = Math.Clamp(vPitch + pitchIn * ManualExcavatorController.BoomPitchRateRadPerS * rateScale * remSimDt,
                    ManualExcavatorController.MinBoomPitchRad, ManualExcavatorController.MaxBoomPitchRad);
            float vSpin = basePose.WheelSpin - remSimDt * (input.WheelOn ? 1.4f : 0.25f);
            Vector2 vPos = basePose.Pos;
            double vZ = basePose.Z;
            if (MathF.Abs(SpeedMs) > 1e-4f) {
                Vector2 fwd = new Vector2(MathF.Cos(basePose.Yaw), MathF.Sin(basePose.Yaw));
                vPos = basePose.Pos + fwd * (SpeedMs * remSimDt);
                if (heightSnap != null)
                    vZ = heightSnap.SampleHeight(vPos.X, vPos.Y);
            }
            return new ExcavatorPoseState(vPos, vZ, basePose.Yaw, basePose.GroundPitch, basePose.GroundRoll, vSlew, vPitch, vSpin);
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
            float zAhead = snap.SampleHeight(candPos.X + moveDir.X * 18f, candPos.Y + moveDir.Y * 18f);
            double stepRiseM = Math.Abs(zAhead - curZMean);
            double aheadSlopeDeg = Math.Atan(stepRiseM / 18.0) * 180.0 / Math.PI;
            double effectiveLong = Math.Max(candGrade, aheadSlopeDeg);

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

        EgoPoseHandoff PublishPose(in ExcavatorPoseState poseState, bool wheelOn, bool ignoreBreakdowns, bool reallyFunMode, float travelStepM)
        {
            var pose = new EgoPoseHandoff {
                PoseSeq = Interlocked.Increment(ref _poseSeq),
                UnitId = UnitId,
                UnitIndex = UnitIndex,
                Pos = poseState.Pos,
                Z = (float)poseState.Z,
                Yaw = poseState.Yaw,
                GroundPitch = poseState.GroundPitch,
                GroundRoll = poseState.GroundRoll,
                BoomSlew = poseState.BoomSlew,
                BoomPitch = poseState.BoomPitch,
                WheelSpin = poseState.WheelSpin,
                SpeedMs = SpeedMs,
                GroundSlopeDeg = GroundSlopeDeg,
                CrossSlopeDeg = CrossSlopeDeg,
                TravelStepM = travelStepM,
                WheelOn = wheelOn,
                IgnoreBreakdowns = ignoreBreakdowns,
                ReallyFunMode = reallyFunMode,
                LocalRefusalReason = ActiveRefusalReason,
                RefusalSpot = RefusalSpot,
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

        internal static void ComputeGroundTilt(DgmTileStore.TerrainHeightSnapshot snap, Vector2 pos, float yaw, out float groundPitch, out float groundRoll)
        {
            if (snap == null) { groundPitch = 0f; groundRoll = 0f; return; }
            float c = MathF.Cos(yaw), s = MathF.Sin(yaw);
            float zf = snap.SampleHeight(pos.X + c * 24f, pos.Y + s * 24f);
            float zb = snap.SampleHeight(pos.X - c * 24f, pos.Y - s * 24f);
            float zl = snap.SampleHeight(pos.X - s * 20f, pos.Y + c * 20f);
            float zr = snap.SampleHeight(pos.X + s * 20f, pos.Y - c * 20f);
            groundPitch = MathF.Atan2(zf - zb, 48f);
            groundRoll = MathF.Atan2(zl - zr, 40f);
        }

        static float BoomPitchForBottomZ(ExcavatorSpec spec, double standZ, float groundPitch, float groundRoll, double targetBottomZ)
        {
            float lo = ManualExcavatorController.MinBoomPitchRad;
            float hi = ManualExcavatorController.MaxBoomPitchRad;
            if (targetBottomZ >= ExcavatorWheelKinematics.ComputeBottomBucketZ(spec, standZ, lo, groundPitch, groundRoll)) return lo;
            if (targetBottomZ <= ExcavatorWheelKinematics.ComputeBottomBucketZ(spec, standZ, hi, groundPitch, groundRoll)) return hi;
            for (int i = 0; i < 18; ++i) {
                float mid = 0.5f * (lo + hi);
                if (ExcavatorWheelKinematics.ComputeBottomBucketZ(spec, standZ, mid, groundPitch, groundRoll) > targetBottomZ)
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
