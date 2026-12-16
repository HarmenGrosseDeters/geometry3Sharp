using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public enum ExcavatorPhase
    {
        Positioning,
        Cutting,
        SteppingTerrace,
        Advancing,
        Bandruecken
    }

    public sealed class AutoExcavatorUnit
    {
        public string Id { get; }
        public string Label { get; }
        public string AssignedSpreaderId { get; }
        public ExcavatorSpec Spec { get; }
        public List<Vector2> BenchLine { get; }
        public List<Station> Stations { get; }
        public int StationIndex { get; private set; }
        public MiningOptions Options => _opts;

        public Vector2 Pos { get; private set; }
        public double Z { get; private set; }
        public float Yaw { get; private set; }
        public float BoomSlew { get; private set; }
        public float BoomPitch { get; private set; }
        public float WheelSpin { get; private set; }
        public double ExcavatedBankM3 { get; private set; }
        public int CompletedPasses { get; private set; }
        public int BeltShiftCount { get; private set; }
        public double PassCutBankM3 { get; private set; }
        public float BandrueckenDowntimeSeconds { get; set; } = 7200f;
        public ExcavatorPhase Phase { get; private set; } = ExcavatorPhase.Positioning;
        public bool IsCuttingNow => Phase == ExcavatorPhase.Cutting && _activeCuttingContact;
        public int TerraceIndex { get; private set; }
        public int TerraceCount { get; private set; } = 1;
        public double ActiveTerraceFloorZ { get; private set; }
        public double ActiveTerraceTopZ { get; private set; }
        /// <summary> highest level the wheel reaches from this station (stand + high window): every cut's top is here, so no cut runs under ground the
        /// wheel can reach; ground above it cannot be dug from this stand (the cutter refuses a cut that would leave it overhanging) </summary>
        public double StationReachTopZ { get; private set; }
        public double StationCrestZ { get; private set; }
        public IReadOnlyList<double> StationTerraceFloors => _terraceFloors;
        public bool IsCoalTargeted { get; set; }
        /// <summary> Availability schedule of this machine; null = nameplate round the clock (the default). Set by the coordinator from its <see cref="AutoMineCoordinator.TimeModel"/>. </summary>
        public MachineTimeline Timeline { get; set; }
        /// <summary> Simulated seconds of this machine so far (the clock the timeline is read with). </summary>
        public double SimClockSeconds => _simClock;
        /// <summary> Where the simulated time of this machine went: stops by reason, run-up, performance, effective. Empty without a timeline. </summary>
        public TimeAccount TimeUse { get; } = new TimeAccount();
        /// <summary> Why the machine is stopped right now, or None. </summary>
        public DowntimeReason CurrentDowntime => Timeline == null ? DowntimeReason.None : Timeline.ReasonAt(_simClock);
        double _simClock;
        double _stepEffectiveSeconds;

        /// <summary> up/down process of this machine, null while the flow model is not configured or availability is off </summary>
        public MachineAvailability Availability { get; private set; }
        /// <summary> share of the published peak capacity reached while up and not blocked; 1 = nameplate </summary>
        public double PerformanceFactor { get; private set; } = 1.0;
        /// <summary> true while the machine is not allowed to dig because the belts in front of it are full (interlock) </summary>
        public bool IsBlockedDownstream { get; private set; }
        /// <summary> true while the machine is stopped (failure or maintenance) </summary>
        public bool IsDown => Timeline != null ? CurrentDowntime != DowntimeReason.None : Availability != null && !Availability.IsUp;
        public double BlockedSeconds { get; private set; }
        public double DownSeconds => Timeline != null ? TimeUse.TotalStopSeconds : Availability?.DownSeconds ?? 0.0;
        bool _interlocks;
        bool _flowConfigured;
        public bool FlowConfigured => _flowConfigured;

        /// <summary> Applies the flow settings (interlock, availability, performance factor) to this machine; done once per machine by the coordinator </summary>
        public void ConfigureFlow(FlowModelOptions o)
        {
            o ??= FlowModelOptions.Nameplate;
            _flowConfigured = true;
            _interlocks = o.Interlocks;
            PerformanceFactor = Math.Clamp(o.ExcavatorPerformanceFactor, 0.05, 1.0);
            Availability = o.UseAvailability
                ? new MachineAvailability(o.ExcavatorMtbfHours, o.ExcavatorMttrHours, MachineAvailability.SeedFromId(Id) ^ (o.Seed * 0x2545F4914F6CDD1DUL))
                : null;
        }

        readonly List<double> _terraceFloors = new List<double>();
        float _slewDir = 1f;
        int _stationDir = 1;
        float _cutFrontSlew;
        float _stripStartSlew;
        double _lastStripVol;
        double _digBudgetBankM3;
        double _lastCapBankPerSec;
        int _slicesSinceBeltShift;
        bool _terracesInitialized;
        bool _hasEverPositioned;
        bool _activeCuttingContact;
        public float CooldownSeconds => _cooldown + (_digBudgetBankM3 < 0.0 && _lastCapBankPerSec > 0.0 && !double.IsInfinity(_lastCapBankPerSec)
            ? (float)(-_digBudgetBankM3 / _lastCapBankPerSec)
            : 0f);
        float _cooldown;       // remaining downtime (e.g. Bandruecken) before next crawler advance
        MiningOptions _opts;

        public AutoExcavatorUnit(string id, string label, string spreaderId, ExcavatorSpec spec, List<Vector2> benchLine, List<Station> stations, MiningOptions opts)
        {
            Id = id;
            Label = label;
            AssignedSpreaderId = spreaderId;
            Spec = spec;
            BenchLine = benchLine;
            Stations = stations;
            _opts = opts;
            if (stations.Count > 0) {
                Pos = stations[0].Pivot;
                Yaw = stations[0].TravelHeading;
                float axisRel0 = Wrap(stations[0].Axis - Yaw);
                BoomSlew = axisRel0 - stations[0].Lo;
                _cutFrontSlew = BoomSlew;
                _stripStartSlew = BoomSlew;
            } else if (benchLine.Count > 0) {
                Pos = benchLine[0];
            }
        }

        /// <summary>
        /// Exact inverse kinematics for the Dx11Viewport bucket-wheel boom:
        /// returns the Y-rotation angle (rad, negative = boom lifted UP, positive = dipped DOWN)
        /// that places the bucket wheel bottom cleanly on <paramref name="terraceFloorZ"/>.
        /// </summary>
        public static float ComputeBoomPitchForTerrace(ExcavatorSpec spec, double standZ, double terraceFloorZ)
        {
            double reach = spec?.Reach ?? 85.0;
            double wheel = spec?.Wheel ?? 21.6;
            double dx = Math.Max(10.0, reach - 4.0);
            double dz0 = wheel * 0.5 + 1.0 - 30.0;
            double R = Math.Sqrt(dx * dx + dz0 * dz0);
            double alpha0 = Math.Atan2(dz0, dx);
            double targetHubRelZ = (terraceFloorZ - standZ) + wheel * 0.5 + 0.5;
            double sinArg = Math.Clamp((targetHubRelZ - 30.0) / R, -0.58, 0.58);
            return (float)Math.Clamp(alpha0 - Math.Asin(sinArg), -0.46, 0.34);
        }

        public void SyncGround(DgmTileStore store)
        {
            if (store == null) return;
            Z = store.SampleHeight(Pos.X, Pos.Y);
            if (Stations.Count > 0) {
                Station st = Stations[Math.Clamp(StationIndex, 0, Stations.Count - 1)];
                SetupStationTerraces(store, st, snapPose: !_hasEverPositioned);
            }
        }

        void SetupStationTerraces(DgmTileStore store, Station st, bool snapPose)
        {
            double standZ = store.SampleHeight(Pos.X, Pos.Y);
            double high = _opts.Kind == CutKind.Deep ? 0.0 : _opts.HighWindow;
            double deep = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double floorZ = standZ - deep;
            double maxTopZ = standZ + high;

            // Sample actual terrain crest across this station's cut sector so terraces always start at the real top of the face
            double rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            double zCrest = floorZ;
            const int angSteps = 11, radSteps = 7;
            for (int ia = 0; ia < angSteps; ++ia) {
                double a = st.Axis - st.Lo + (st.Lo + st.Hi) * ((double)ia / (angSteps - 1));
                double ca = Math.Cos(a), sa = Math.Sin(a);
                for (int ir = 0; ir < radSteps; ++ir) {
                    double r = rIn + (rOut - rIn) * ((double)ir / (radSteps - 1));
                    double px = Pos.X + ca * r;
                    double py = Pos.Y + sa * r;
                    if (px < 1.0 || py < 1.0 || px >= store.WidthMetres - 1.0 || py >= store.HeightMetres - 1.0) continue;
                    double h = store.SampleHeight(px, py);
                    if (h > zCrest) zCrest = h;
                }
            }
            zCrest = Math.Clamp(zCrest, floorZ, maxTopZ);

            // Real BWE top-down terrace height (Scheibenhöhe ≈ 0.50 * wheel diameter, ~10.8 m for Bagger 288)
            double hSlice = Math.Clamp((Spec?.Wheel ?? 21.6) * 0.50, 7.0, 12.0);
            int nTerraces = _opts.Terraces > 1
                ? Math.Clamp(_opts.Terraces, 1, 6)
                : (zCrest - floorZ <= 1.0 ? 1 : Math.Clamp((int)Math.Ceiling((zCrest - floorZ) / hSlice), 1, 5));

            _terraceFloors.Clear();
            double stepH = (zCrest - floorZ) / nTerraces;
            for (int k = 0; k < nTerraces; ++k) {
                double tf = (k == nTerraces - 1) ? floorZ : zCrest - (k + 1) * stepH;
                _terraceFloors.Add(tf);
            }

            TerraceIndex = 0;
            TerraceCount = _terraceFloors.Count;
            StationCrestZ = zCrest;
            StationReachTopZ = maxTopZ;
            ActiveTerraceTopZ = zCrest;
            ActiveTerraceFloorZ = _terraceFloors[0];
            _terracesInitialized = true;

            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            _cutFrontSlew = _slewDir > 0 ? lo : hi;
            _stripStartSlew = _cutFrontSlew;
            _lastStripVol = 0.0;
            _activeCuttingContact = false;

            float targetPitch = ComputeBoomPitchForTerrace(Spec, standZ, ActiveTerraceFloorZ);
            if (snapPose) {
                BoomSlew = _cutFrontSlew;
                BoomPitch = targetPitch;
                _hasEverPositioned = true;
                Phase = ExcavatorPhase.Cutting;
            } else {
                Phase = ExcavatorPhase.Positioning;
            }
        }

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            if (Stations.Count == 0 || store == null) return;
            if (StationIndex >= Stations.Count) StationIndex = 0;
            Station st = Stations[StationIndex];

            // time model: the machine only digs while the timeline lets it (nameplate round the clock without one)
            double clock0 = _simClock;
            _simClock += Math.Max(0.0, simDt);
            if (Timeline != null) {
                var used = Timeline.Account(clock0, _simClock);
                TimeUse.Add(used);
                _stepEffectiveSeconds = used.EffectiveSeconds;
            } else {
                _stepEffectiveSeconds = Math.Max(0.0, simDt);
            }

            _activeCuttingContact = false;
            Z = store.SampleHeight(Pos.X, Pos.Y);

            // 0. Failure or maintenance stop: the machine stands still (no travel, no cutting); the belts keep running and empty out
            // single availability layer: a machine with a Timeline takes its stops from the Timeline only (no stacking with the flow model's MTBF/MTTR)
            if (Timeline == null && Availability != null && simDt > 0f && !Availability.Advance(simDt)) { IsBlockedDownstream = false; return; }

            // 1. Bandruecken downtime: wheel stopped, boom parked clear of the slope
            if (Phase == ExcavatorPhase.Bandruecken || _cooldown > 0f) {
                IsBlockedDownstream = false;
                Phase = ExcavatorPhase.Bandruecken;
                float parkPitch = ComputeBoomPitchForTerrace(Spec, Z, Z + 4.0);
                BoomPitch = MoveToward(BoomPitch, parkPitch, 0.045f * simDt);
                _cooldown -= simDt;
                if (_cooldown <= 0f) {
                    _cooldown = 0f;
                    Phase = ExcavatorPhase.Advancing;
                }
                return;
            }

            // 2. Crawler travel between stations: realistic speed (7.2 m/min), smooth turning radius, world-stabilized boom
            if (Phase == ExcavatorPhase.Advancing) {
                float travelPitch = ComputeBoomPitchForTerrace(Spec, Z, Z + 3.0);
                BoomPitch = MoveToward(BoomPitch, travelPitch, 0.045f * simDt);

                Vector2 diff = st.Pivot - Pos;
                float dist = diff.Length();
                if (dist > 1.0f) {
                    float desiredYaw = MathF.Atan2(diff.Y, diff.X);
                    float yawDelta = Wrap(desiredYaw - Yaw);
                    float maxTurn = MathF.Max(0.002f, 0.025f * simDt);
                    float appliedYaw = Math.Clamp(yawDelta, -maxTurn, maxTurn);
                    Yaw = Wrap(Yaw + appliedYaw);
                    // Compensate BoomSlew for crawler turn so the 83 m boom stays steady in world space
                    BoomSlew = Wrap(BoomSlew - appliedYaw);

                    float alignFactor = MathF.Max(0.25f, MathF.Cos(MathF.Min(MathF.Abs(yawDelta), MathF.PI * 0.5f)));
                    float step = MathF.Min(dist, 0.12f * alignFactor * simDt);
                    Pos += Vector2.Normalize(diff) * step;
                    Z = store.SampleHeight(Pos.X, Pos.Y);
                    return;
                }

                // Final station alignment: smooth yaw turn to st.TravelHeading without whipping the boom
                Pos = st.Pivot;
                float finalYawDiff = Wrap(st.TravelHeading - Yaw);
                float alignStep = MathF.Max(0.004f, 0.03f * simDt);
                if (MathF.Abs(finalYawDiff) > alignStep) {
                    float dYaw = Math.Clamp(finalYawDiff, -alignStep, alignStep);
                    Yaw = Wrap(Yaw + dYaw);
                    BoomSlew = Wrap(BoomSlew - dYaw);
                    Z = store.SampleHeight(Pos.X, Pos.Y);
                    return;
                }
                BoomSlew = Wrap(BoomSlew - finalYawDiff);
                Yaw = st.TravelHeading;
                _digBudgetBankM3 = 0.0;
                SetupStationTerraces(store, st, snapPose: false);
                Z = store.SampleHeight(Pos.X, Pos.Y);
                return;
            }

            // Initialize top-down terraces only once the machine is actually stationed (never overwrite Advancing/Bandruecken!)
            if (!_terracesInitialized)
                SetupStationTerraces(store, st, snapPose: !_hasEverPositioned);

            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            float targetPitch = ComputeBoomPitchForTerrace(Spec, Z, ActiveTerraceFloorZ);

            // 3. Boom hoist & empty slew positioning (top terrace start or terrace step-down, shortest slew path)
            if (Phase == ExcavatorPhase.Positioning || Phase == ExcavatorPhase.SteppingTerrace) {
                WheelSpin -= MathF.Min(realDt * 1.2f, MathF.Max(realDt * 0.25f, simDt * 0.08f));
                BoomPitch = MoveToward(BoomPitch, targetPitch, 0.045f * simDt);
                BoomSlew = _cutFrontSlew - Wrap(_cutFrontSlew - BoomSlew);
                BoomSlew = MoveToward(BoomSlew, _cutFrontSlew, 0.018f * simDt);
                if (MathF.Abs(BoomPitch - targetPitch) <= 0.015f && MathF.Abs(BoomSlew - _cutFrontSlew) <= 0.015f) {
                    BoomPitch = targetPitch;
                    BoomSlew = _cutFrontSlew;
                    _stripStartSlew = _cutFrontSlew;
                    _lastStripVol = 0.0;
                    _hasEverPositioned = true;
                    Phase = ExcavatorPhase.Cutting;
                }
                return;
            }

            // 4. Active top-down terrace cutting: overshot upward wheel spin (negative Y-rot) + exact volume-paced sweep front
            WheelSpin -= MathF.Min(realDt * 7.5f, MathF.Max(realDt * 1.1f, simDt * 0.35f));
            BoomPitch = MoveToward(BoomPitch, targetPitch, 0.045f * simDt);

            double capBankPerSec = Spec != null && Spec.CapacityLooseM3PerHour > 0
                ? (Timeline != null ? 1.0 : PerformanceFactor) * Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            _lastCapBankPerSec = capBankPerSec;

            if (!double.IsInfinity(capBankPerSec)) {
                double maxReserve = Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0);
                _digBudgetBankM3 = Math.Min(_digBudgetBankM3 + capBankPerSec * Math.Max(0.0, _stepEffectiveSeconds), maxReserve);
            } else {
                _digBudgetBankM3 = double.PositiveInfinity;
            }

            // the cut reaches from the active terrace floor up to the wheel's reach top (not just to the terrace top): the slices above were cut first (top-down),
            // so this adds only ground they left, and the cut's top never runs under ground the wheel can reach (no roof is planned; see ExactDigWorld.OverhangArea)
            double window = Math.Max(1.0, Math.Max(StationReachTopZ, ActiveTerraceTopZ) - ActiveTerraceFloorZ);
            double rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            double tanB = Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
            double deepWin = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double stationFloorZ = Z - deepWin;
            // Step each upper terrace outward along the batter plane so all top-down terraces join seamlessly into a single planar slope at BatterDeg (zero vertical cliff)
            double rTerraceOut = tanB > 0.05
                ? rOut + Math.Clamp((ActiveTerraceFloorZ - stationFloorZ) / tanB, 0.0, 65.0)
                : rOut;

            // Advance the cutting front strip-by-strip (~1.4 deg = ~2 m arc at 85 m reach; widens smoothly at high
            // time-lapse / high-capacity specs) cleanly down to ActiveTerraceFloorZ with full depth (no scaleFrac
            // thin-shaving quantization loss) and exact signed capacity accounting.
            float stripRad = double.IsInfinity(_digBudgetBankM3)
                ? 0.14f
                : Math.Clamp(0.025f * (float)Math.Sqrt(Math.Max(1.0, _digBudgetBankM3 / 120.0)), 0.025f, 0.14f);
            float airBudgetRad = MathF.Max(stripRad, 0.022f * simDt);
            int maxStrips = 32;

            IsBlockedDownstream = false;
            while (maxStrips-- > 0 && (_digBudgetBankM3 > 0.0 || double.IsInfinity(_digBudgetBankM3))) {
                // Interlock: the belt chain in front of the hopper is full, so digging stops until it has room again
                if (_interlocks && net != null && !net.CanAcceptCut(Id)) {
                    IsBlockedDownstream = true;
                    if (Timeline == null || _stepEffectiveSeconds > 0.0) BlockedSeconds += simDt; // a Timeline stop is booked as a stop, not also as blocked
                    if (!double.IsInfinity(capBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, capBankPerSec * 2.0); // no hoarding of dig capacity while waiting
                    break;
                }
                bool reachedEnd = (_slewDir > 0 && _cutFrontSlew >= hi - 1e-4f) || (_slewDir < 0 && _cutFrontSlew <= lo + 1e-4f);
                if (reachedEnd) break;

                float prevFront = _cutFrontSlew;
                float nextFront = Math.Clamp(prevFront + _slewDir * stripRad, lo, hi);
                float a0 = MathF.Min(prevFront, nextFront) - 0.003f;
                float a1 = MathF.Max(prevFront, nextFront) + 0.003f;
                float midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                float halfArc = MathF.Max(0.006f, 0.5f * (a1 - a0));

                double[] before = (double[])store.RemovedByClass.Clone();
                // ground above the wheel's reach inside this strip: the cut would leave it hanging over the cut (refused). Skip the strip like air; the face
                // above the reach needs a machine on a higher bench (counted, shown in the dig summary)
                double removed = 0.0;
                List<int> cutTiles;
                if (ExactDigWorld.CertainlyOverhangs(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc, rIn, rTerraceOut, ActiveTerraceFloorZ, window, tanB)) {
                    store.NoteUnreachableStrip();
                    cutTiles = new List<int>();
                } else
                    cutTiles = store.Carve(Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                        rIn, rTerraceOut, ActiveTerraceFloorZ, window, tanB, out removed,
                        maxVolumeM3: double.PositiveInfinity);

                foreach (int t in cutTiles) touchedTiles.Add(t);

                if (removed > 0.05) {
                    _activeCuttingContact = true;
                    _stripStartSlew = prevFront;
                    _cutFrontSlew = nextFront;
                    _lastStripVol = removed;
                    if (!double.IsInfinity(_digBudgetBankM3))
                        _digBudgetBankM3 -= removed;

                    ExcavatedBankM3 += removed;
                    PassCutBankM3 += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    // coal quality is sampled where the wheel cuts (centroid of the removed ring sector), not at the machine's stand
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? WheelAssay(coalAssayFn, Pos, midWorld, rIn, rTerraceOut, ActiveTerraceFloorZ, window)
                        : null;
                    net?.EnqueueCut(delta, Id, AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul);
                } else {
                    // Empty air in this strip: glide across at realistic empty-slew speed without hoarding cut budget
                    float stepRad = MathF.Abs(nextFront - prevFront);
                    _stripStartSlew = prevFront;
                    _cutFrontSlew = nextFront;
                    _lastStripVol = 0.0;
                    if (!double.IsInfinity(capBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, capBankPerSec * 2.0);
                    airBudgetRad -= stepRad;
                    if (airBudgetRad <= 0f) break;
                }
            }

            // Smooth monotonic visual BoomSlew tracking (zero backward jitter while chewing off a strip)
            FinishCuttingStepPostLoop(lo, hi, store, net);
        }

        internal sealed class ParallelStepPlan
        {
            public float SimDt;
            public float Lo, Hi;
            public double CapBankPerSec;
            public double Window, RIn, RTerraceOut, TanB;
            public float StripRad, AirBudgetRad;
            public ConveyorSegment FaceSegment;
            public double InitialFaceQueueM3;
            public double FaceBufferM3;
        }

        internal sealed class PreparedStripItem
        {
            public bool UnreachableSkipped;
            public ExactDigWorld.PreparedExactCut ExactCut;
            public float PrevFront, NextFront, MidWorld, HalfArc;
            public bool NeedsSerialContinuation;
        }

        internal sealed class PreparedExcavatorStep
        {
            public List<PreparedStripItem> Strips = new List<PreparedStripItem>();
            public bool StoppedByInterlock;
            public bool StoppedForSerialFallback;
            public int RemainingMaxStrips;
            public float RemainingAirBudgetRad;
        }

        /// <summary>
        /// O(1) allocation-free pre-check: true only when this excavator is currently in <see cref="ExcavatorPhase.Cutting"/>,
        /// not blocked downstream, not at sweep end, and will have positive dig budget on this step (i.e. will enter the cutting strip loop).
        /// </summary>
        internal bool WillAttemptCutThisStep(float simDt, ConveyorNetwork net)
        {
            if (Stations.Count == 0 || Phase != ExcavatorPhase.Cutting || !_terracesInitialized || _cooldown > 0f) return false;
            if (Timeline != null) {
                if (Timeline.ReasonAt(_simClock) != DowntimeReason.None) return false;
            } else if (Availability != null && !Availability.IsUp) {
                return false;
            }
            if (_interlocks && net != null && !net.CanAcceptCut(Id)) return false;

            int idx = StationIndex >= Stations.Count ? 0 : StationIndex;
            Station st = Stations[idx];
            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            bool reachedEnd = (_slewDir > 0 && _cutFrontSlew >= hi - 1e-4f) || (_slewDir < 0 && _cutFrontSlew <= lo + 1e-4f);
            if (reachedEnd) return false;

            double capBankPerSec = Spec != null && Spec.CapacityLooseM3PerHour > 0
                ? (Timeline != null ? 1.0 : PerformanceFactor) * Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            if (!double.IsInfinity(capBankPerSec)) {
                double maxReserve = Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0);
                double projected = Math.Min(_digBudgetBankM3 + capBankPerSec * Math.Max(0.0, simDt), maxReserve);
                if (projected <= 0.0) return false;
            }
            return true;
        }

        /// <summary>
        /// Pure read-only check + conservative chunk envelope computation for an excavator that passed <see cref="WillAttemptCutThisStep"/>.
        /// Never mutates excavator state, so an excavator that overlaps an earlier excavator can fall back cleanly to serial <see cref="Step"/>.
        /// </summary>
        internal bool TryComputeParallelCuttingEnvelope(DgmTileStore store, ConveyorNetwork net, out HashSet<long> envelope, out ConveyorSegment faceSeg)
        {
            envelope = null;
            faceSeg = null;
            if (store?.Tiles == null || store.ExactWorld == null || Stations.Count == 0) return false;
            if (Phase != ExcavatorPhase.Cutting || !_terracesInitialized || _cooldown > 0f) return false;
            int idx = StationIndex >= Stations.Count ? 0 : StationIndex;
            Station st = Stations[idx];
            double z = store.SampleHeight(Pos.X, Pos.Y);
            double window = Math.Max(1.0, Math.Max(StationReachTopZ, ActiveTerraceTopZ) - ActiveTerraceFloorZ);
            double rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            double tanB = Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
            double deepWin = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double stationFloorZ = z - deepWin;
            double rTerraceOut = tanB > 0.05
                ? rOut + Math.Clamp((ActiveTerraceFloorZ - stationFloorZ) / tanB, 0.0, 65.0)
                : rOut;

            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            float a0 = MathF.Min(lo, hi) - 0.01f;
            float a1 = MathF.Max(lo, hi) + 0.01f;
            double worldA0 = Wrap(Yaw + a0);
            double worldTotal = Math.Min(2.0 * Math.PI, Math.Max(0.02, a1 - a0));

            envelope = store.ExactWorld.ComputeSweepChunkEnvelope(Pos.X, Pos.Y, worldA0, worldTotal, rIn, rTerraceOut, ActiveTerraceFloorZ, window, tanB);
            faceSeg = net?.ResolveFaceSegment(Id);
            return true;
        }

        /// <summary>
        /// Runs the exact preamble of <see cref="Step"/> (clock, availability, wheel spin, boom pitch, dig budget) on the main thread
        /// for a disjoint cutting excavator before parallel strip preparation. Returns null if the excavator is down this step (no cutting work left).
        /// </summary>
        internal ParallelStepPlan BeginCuttingStepForParallel(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net)
        {
            if (Stations.Count == 0 || store == null) return null;
            if (StationIndex >= Stations.Count) StationIndex = 0;
            Station st = Stations[StationIndex];

            double clock0 = _simClock;
            _simClock += Math.Max(0.0, simDt);
            if (Timeline != null) {
                var used = Timeline.Account(clock0, _simClock);
                TimeUse.Add(used);
                _stepEffectiveSeconds = used.EffectiveSeconds;
            } else {
                _stepEffectiveSeconds = Math.Max(0.0, simDt);
            }

            _activeCuttingContact = false;
            Z = store.SampleHeight(Pos.X, Pos.Y);

            if (Timeline == null && Availability != null && simDt > 0f && !Availability.Advance(simDt)) {
                IsBlockedDownstream = false;
                return null;
            }

            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            float targetPitch = ComputeBoomPitchForTerrace(Spec, Z, ActiveTerraceFloorZ);

            WheelSpin -= MathF.Min(realDt * 7.5f, MathF.Max(realDt * 1.1f, simDt * 0.35f));
            BoomPitch = MoveToward(BoomPitch, targetPitch, 0.045f * simDt);

            double capBankPerSec = Spec != null && Spec.CapacityLooseM3PerHour > 0
                ? (Timeline != null ? 1.0 : PerformanceFactor) * Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            _lastCapBankPerSec = capBankPerSec;

            if (!double.IsInfinity(capBankPerSec)) {
                double maxReserve = Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0);
                _digBudgetBankM3 = Math.Min(_digBudgetBankM3 + capBankPerSec * Math.Max(0.0, _stepEffectiveSeconds), maxReserve);
            } else {
                _digBudgetBankM3 = double.PositiveInfinity;
            }

            double window = Math.Max(1.0, Math.Max(StationReachTopZ, ActiveTerraceTopZ) - ActiveTerraceFloorZ);
            double rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            double tanB = Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
            double deepWin = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double stationFloorZ = Z - deepWin;
            double rTerraceOut = tanB > 0.05
                ? rOut + Math.Clamp((ActiveTerraceFloorZ - stationFloorZ) / tanB, 0.0, 65.0)
                : rOut;

            float stripRad = double.IsInfinity(_digBudgetBankM3)
                ? 0.14f
                : Math.Clamp(0.025f * (float)Math.Sqrt(Math.Max(1.0, _digBudgetBankM3 / 120.0)), 0.025f, 0.14f);
            float airBudgetRad = MathF.Max(stripRad, 0.022f * simDt);
            IsBlockedDownstream = false;

            var faceSeg = net?.ResolveFaceSegment(Id);
            return new ParallelStepPlan {
                SimDt = simDt,
                Lo = lo,
                Hi = hi,
                CapBankPerSec = capBankPerSec,
                Window = window,
                RIn = rIn,
                RTerraceOut = rTerraceOut,
                TanB = tanB,
                StripRad = stripRad,
                AirBudgetRad = airBudgetRad,
                FaceSegment = faceSeg,
                InitialFaceQueueM3 = faceSeg?.QueueBankM3 ?? 0.0,
                FaceBufferM3 = faceSeg?.BufferBankM3 ?? double.PositiveInfinity
            };
        }

        /// <summary>
        /// Thread-safe parallel compute phase: executes this excavator's strip loop against a private <see cref="ExactDigWorld.ParallelCutContext"/>
        /// without mutating shared <see cref="DgmTileStore"/>, <see cref="ExactDigWorld"/>, or <see cref="ConveyorNetwork"/> state.
        /// </summary>
        internal PreparedExcavatorStep RunParallelStrips(ParallelStepPlan plan, DgmTileStore store, int maxInnerParallelism = -1)
        {
            var result = new PreparedExcavatorStep();
            var ctx = new ExactDigWorld.ParallelCutContext(store, store.ExactWorld);

            float cutFront = _cutFrontSlew;
            double digBudget = _digBudgetBankM3;
            float airBudget = plan.AirBudgetRad;
            double localQueueM3 = plan.InitialFaceQueueM3;
            int maxStrips = 32;
            var tmpClasses = new double[store.RemovedByClass.Length];

            while (maxStrips-- > 0 && (digBudget > 0.0 || double.IsInfinity(digBudget))) {
                if (_interlocks && plan.FaceSegment != null && localQueueM3 >= plan.FaceBufferM3) {
                    result.StoppedByInterlock = true;
                    break;
                }
                bool reachedEnd = (_slewDir > 0 && cutFront >= plan.Hi - 1e-4f) || (_slewDir < 0 && cutFront <= plan.Lo + 1e-4f);
                if (reachedEnd) break;

                float prevFront = cutFront;
                float nextFront = Math.Clamp(prevFront + _slewDir * plan.StripRad, plan.Lo, plan.Hi);
                float a0 = MathF.Min(prevFront, nextFront) - 0.003f;
                float a1 = MathF.Max(prevFront, nextFront) + 0.003f;
                float midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                float halfArc = MathF.Max(0.006f, 0.5f * (a1 - a0));

                if (ctx.CertainlyOverhangs(Pos.X, Pos.Y, midWorld, halfArc, halfArc, plan.RIn, plan.RTerraceOut, ActiveTerraceFloorZ, plan.Window, plan.TanB)) {
                    result.Strips.Add(new PreparedStripItem {
                        UnreachableSkipped = true,
                        PrevFront = prevFront,
                        NextFront = nextFront,
                        MidWorld = midWorld,
                        HalfArc = halfArc
                    });
                    float stepRad = MathF.Abs(nextFront - prevFront);
                    cutFront = nextFront;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        digBudget = Math.Min(digBudget, plan.CapBankPerSec * 2.0);
                    airBudget -= stepRad;
                    if (airBudget <= 0f) break;
                    continue;
                }

                var prep = store.ExactWorld.PrepareCut(ctx, Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                    plan.RIn, plan.RTerraceOut, ActiveTerraceFloorZ, plan.Window, plan.TanB, maxInnerParallelism);

                if (prep.NeedsGridFallback) {
                    // Hand off this strip and any remaining strips to serial commit so CarveSector runs directly on store.
                    result.Strips.Add(new PreparedStripItem {
                        ExactCut = prep,
                        PrevFront = prevFront,
                        NextFront = nextFront,
                        MidWorld = midWorld,
                        HalfArc = halfArc,
                        NeedsSerialContinuation = true
                    });
                    result.StoppedForSerialFallback = true;
                    result.RemainingMaxStrips = maxStrips;
                    result.RemainingAirBudgetRad = airBudget;
                    break;
                }

                result.Strips.Add(new PreparedStripItem {
                    ExactCut = prep,
                    PrevFront = prevFront,
                    NextFront = nextFront,
                    MidWorld = midWorld,
                    HalfArc = halfArc
                });

                double removed = prep.Succeeded ? prep.BookedM3 : 0.0;
                if (removed > 0.05) {
                    cutFront = nextFront;
                    if (!double.IsInfinity(digBudget))
                        digBudget -= removed;
                    // Only compute exact class-delta queue growth if this excavator still has budget for another strip in this step.
                    if (digBudget > 0.0 && _interlocks && plan.FaceSegment != null && prep.RemovedCol != null) {
                        Array.Clear(tmpClasses, 0, tmpClasses.Length);
                        for (int ci = 0; ci < prep.Work.Count; ++ci) {
                            if (!prep.Changed[ci] || prep.RemovedCol[ci] == null) continue;
                            foreach (var (rx, ry, zt, zb) in prep.RemovedCol[ci]) {
                                if (zt - zb < 1e-9) continue;
                                store.AccumulateClasses(rx, ry, zt, zb, tmpClasses);
                            }
                        }
                        for (int c = 0; c < tmpClasses.Length; ++c)
                            if (tmpClasses[c] > 0.01) localQueueM3 += tmpClasses[c];
                    }
                } else {
                    float stepRad = MathF.Abs(nextFront - prevFront);
                    cutFront = nextFront;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        digBudget = Math.Min(digBudget, plan.CapBankPerSec * 2.0);
                    airBudget -= stepRad;
                    if (airBudget <= 0f) break;
                }
            }

            return result;
        }

        /// <summary>
        /// Commits a <see cref="PreparedExcavatorStep"/> serially in fixed excavator order, producing bit-identical
        /// terrain tiles, class bookings, dig logs, conveyor enqueues, and excavator state to serial <see cref="Step"/>.
        /// </summary>
        internal void CommitParallelStrips(
            ParallelStepPlan plan,
            PreparedExcavatorStep prepared,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn)
        {
            float airBudgetRad = plan.AirBudgetRad;
            int remainingStrips = 32;

            foreach (var item in prepared.Strips) {
                remainingStrips--;
                if (item.UnreachableSkipped) {
                    store.NoteUnreachableStrip();
                    float stepRad = MathF.Abs(item.NextFront - item.PrevFront);
                    _stripStartSlew = item.PrevFront;
                    _cutFrontSlew = item.NextFront;
                    _lastStripVol = 0.0;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, plan.CapBankPerSec * 2.0);
                    airBudgetRad -= stepRad;
                    continue;
                }

                double[] before = (double[])store.RemovedByClass.Clone();
                store.CommitPreparedCarve(item.ExactCut, touchedTiles, out double removed);

                if (removed > 0.05) {
                    _activeCuttingContact = true;
                    _stripStartSlew = item.PrevFront;
                    _cutFrontSlew = item.NextFront;
                    _lastStripVol = removed;
                    if (!double.IsInfinity(_digBudgetBankM3))
                        _digBudgetBankM3 -= removed;

                    ExcavatedBankM3 += removed;
                    PassCutBankM3 += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? WheelAssay(coalAssayFn, Pos, item.MidWorld, plan.RIn, plan.RTerraceOut, ActiveTerraceFloorZ, plan.Window)
                        : null;
                    net?.EnqueueCut(delta, Id, AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul);
                } else {
                    float stepRad = MathF.Abs(item.NextFront - item.PrevFront);
                    _stripStartSlew = item.PrevFront;
                    _cutFrontSlew = item.NextFront;
                    _lastStripVol = 0.0;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, plan.CapBankPerSec * 2.0);
                    airBudgetRad -= stepRad;
                }

                if (item.NeedsSerialContinuation) {
                    if (removed <= 0.05 && airBudgetRad <= 0f) break;
                    FinishCuttingStripsSerial(plan, remainingStrips, airBudgetRad, store, net, touchedTiles, coalAssayFn);
                    FinishCuttingStepPostLoop(plan.Lo, plan.Hi, store, net);
                    return;
                }
            }

            if (prepared.StoppedByInterlock) {
                IsBlockedDownstream = true;
                if (Timeline == null || _stepEffectiveSeconds > 0.0) BlockedSeconds += plan.SimDt;
                if (!double.IsInfinity(plan.CapBankPerSec))
                    _digBudgetBankM3 = Math.Min(_digBudgetBankM3, plan.CapBankPerSec * 2.0);
            }

            FinishCuttingStepPostLoop(plan.Lo, plan.Hi, store, net);
        }

        void FinishCuttingStripsSerial(
            ParallelStepPlan plan,
            int maxStrips,
            float airBudgetRad,
            DgmTileStore store,
            ConveyorNetwork net,
            HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn)
        {
            while (maxStrips-- > 0 && (_digBudgetBankM3 > 0.0 || double.IsInfinity(_digBudgetBankM3))) {
                if (_interlocks && net != null && !net.CanAcceptCut(Id)) {
                    IsBlockedDownstream = true;
                    if (Timeline == null || _stepEffectiveSeconds > 0.0) BlockedSeconds += plan.SimDt;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, plan.CapBankPerSec * 2.0);
                    break;
                }
                bool reachedEnd = (_slewDir > 0 && _cutFrontSlew >= plan.Hi - 1e-4f) || (_slewDir < 0 && _cutFrontSlew <= plan.Lo + 1e-4f);
                if (reachedEnd) break;

                float prevFront = _cutFrontSlew;
                float nextFront = Math.Clamp(prevFront + _slewDir * plan.StripRad, plan.Lo, plan.Hi);
                float a0 = MathF.Min(prevFront, nextFront) - 0.003f;
                float a1 = MathF.Max(prevFront, nextFront) + 0.003f;
                float midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                float halfArc = MathF.Max(0.006f, 0.5f * (a1 - a0));

                double[] before = (double[])store.RemovedByClass.Clone();
                double removed = 0.0;
                List<int> cutTiles;
                if (ExactDigWorld.CertainlyOverhangs(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc, plan.RIn, plan.RTerraceOut, ActiveTerraceFloorZ, plan.Window, plan.TanB)) {
                    store.NoteUnreachableStrip();
                    cutTiles = new List<int>();
                } else {
                    cutTiles = store.Carve(Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                        plan.RIn, plan.RTerraceOut, ActiveTerraceFloorZ, plan.Window, plan.TanB, out removed,
                        maxVolumeM3: double.PositiveInfinity);
                }
                foreach (int t in cutTiles) touchedTiles.Add(t);

                if (removed > 0.05) {
                    _activeCuttingContact = true;
                    _stripStartSlew = prevFront;
                    _cutFrontSlew = nextFront;
                    _lastStripVol = removed;
                    if (!double.IsInfinity(_digBudgetBankM3))
                        _digBudgetBankM3 -= removed;

                    ExcavatedBankM3 += removed;
                    PassCutBankM3 += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? WheelAssay(coalAssayFn, Pos, midWorld, plan.RIn, plan.RTerraceOut, ActiveTerraceFloorZ, plan.Window)
                        : null;
                    net?.EnqueueCut(delta, Id, AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul);
                } else {
                    float stepRad = MathF.Abs(nextFront - prevFront);
                    _stripStartSlew = prevFront;
                    _cutFrontSlew = nextFront;
                    _lastStripVol = 0.0;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, plan.CapBankPerSec * 2.0);
                    airBudgetRad -= stepRad;
                    if (airBudgetRad <= 0f) break;
                }
            }
        }

        internal void FinishCuttingStepSerial(ParallelStepPlan plan, DgmTileStore store, ConveyorNetwork net, HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn)
        {
            FinishCuttingStripsSerial(plan, 32, plan.AirBudgetRad, store, net, touchedTiles, coalAssayFn);
            FinishCuttingStepPostLoop(plan.Lo, plan.Hi, store, net);
        }

        void FinishCuttingStepPostLoop(float lo, float hi, DgmTileStore store, ConveyorNetwork net)
        {
            // Smooth monotonic visual BoomSlew tracking (zero backward jitter while chewing off a strip)
            if (_digBudgetBankM3 < 0.0 && _lastStripVol > 0.05) {
                _activeCuttingContact = true;
                float frac = Math.Clamp(1f - (float)(-_digBudgetBankM3 / _lastStripVol), 0f, 1f);
                float targetVis = _stripStartSlew + (_cutFrontSlew - _stripStartSlew) * frac;
                BoomSlew = _slewDir > 0
                    ? Math.Clamp(MathF.Max(BoomSlew, targetVis), lo, hi)
                    : Math.Clamp(MathF.Min(BoomSlew, targetVis), lo, hi);
            } else {
                BoomSlew = Math.Clamp(_cutFrontSlew, lo, hi);
            }

            bool finishedSweep = ((_slewDir > 0 && _cutFrontSlew >= hi - 1e-4f) || (_slewDir < 0 && _cutFrontSlew <= lo + 1e-4f))
                              && _digBudgetBankM3 >= -0.05;
            if (finishedSweep) {
                BoomSlew = Math.Clamp(_cutFrontSlew, lo, hi);
                _slewDir = -_slewDir;

                if (TerraceIndex + 1 < TerraceCount) {
                    // Step DOWN to the next horizontal terrace (Scheibe) at the same station
                    TerraceIndex++;
                    ActiveTerraceTopZ = ActiveTerraceFloorZ;
                    ActiveTerraceFloorZ = _terraceFloors[TerraceIndex];
                    _cutFrontSlew = BoomSlew;
                    _stripStartSlew = BoomSlew;
                    _lastStripVol = 0.0;
                    Phase = ExcavatorPhase.SteppingTerrace;
                } else {
                    // All top-down terraces finished at this station -> advance to the next station along the bench
                    int nextIdx = StationIndex + _stationDir;
                    float extraDowntime = 0f;
                    if (nextIdx < 0 || nextIdx >= Stations.Count) {
                        _stationDir = -_stationDir;
                        if (PassCutBankM3 > 0.1 && BenchLine.Count >= 2 && Stations.Count >= 2) {
                            // Pendelbetrieb: step one exact CutDepth into the freshly cut face and reverse along the bench
                            AdvanceSliceIntoFace(store);
                            _slicesSinceBeltShift++;
                            PassCutBankM3 = 0.0;
                            int slicesPerShift = Math.Clamp((int)MathF.Ceiling(8f / MathF.Max(2f, _opts.CutDepth)), 2, 3);
                            if (_slicesSinceBeltShift >= slicesPerShift) {
                                PerformBandruecken(store, net, _slicesSinceBeltShift * _opts.CutDepth);
                                CompletedPasses++;
                                BeltShiftCount++;
                                _slicesSinceBeltShift = 0;
                                extraDowntime = BandrueckenDowntimeSeconds;
                            }
                            nextIdx = Math.Clamp(StationIndex, 0, Stations.Count - 1);
                        } else {
                            nextIdx = Math.Clamp(StationIndex + _stationDir, 0, Stations.Count - 1);
                        }
                    }
                    StationIndex = nextIdx;
                    _terracesInitialized = false;
                    _cooldown = extraDowntime;
                    Phase = _cooldown > 0f ? ExcavatorPhase.Bandruecken : ExcavatorPhase.Advancing;
                }
            }
            Z = store.SampleHeight(Pos.X, Pos.Y);
        }

        /// <summary>
        /// Samples <paramref name="assayFn"/> at the volume centroid of the ring sector the bucket wheel just cut: radius (2/3)(rOut^3 - rIn^3)/(rOut^2 - rIn^2)
        /// from the stand along <paramref name="worldAngle"/>, half way up the cut window.
        /// </summary>
        public static (double cal, double ash, double sul)? WheelAssay(Func<double, double, double, (double cal, double ash, double sul)?> assayFn,
            Vector2 stand, float worldAngle, double rIn, double rOut, double floorZ, double window)
        {
            var (x, y, z) = WheelPoint(stand, worldAngle, rIn, rOut, floorZ, window);
            return assayFn(x, y, z);
        }

        /// <summary> Volume centroid of a ring sector cut by the wheel: the point where the coal quality of the cut is sampled </summary>
        public static (double x, double y, double z) WheelPoint(Vector2 stand, double worldAngle, double rIn, double rOut, double floorZ, double window)
        {
            double r2 = rOut * rOut - rIn * rIn;
            double r = r2 > 1e-9 ? (2.0 / 3.0) * (rOut * rOut * rOut - rIn * rIn * rIn) / r2 : 0.5 * (rIn + rOut);
            return (stand.X + r * Math.Cos(worldAngle), stand.Y + r * Math.Sin(worldAngle), floorZ + 0.5 * window);
        }

        static float MoveToward(float current, float target, float maxDelta)
        {
            if (MathF.Abs(target - current) <= maxDelta) return target;
            return current + MathF.Sign(target - current) * maxDelta;
        }

        /// <summary> Shortest time (s) in which a machine of this spec can dig <paramref name="bankM3"/> of bank volume: the material swells by SpreaderAgent.SwellFactor and the loose volume per hour is bounded by the spec's capacity. </summary>
        public static float MinDigSeconds(double bankM3, ExcavatorSpec spec)
        {
            if (bankM3 <= 0 || spec == null || spec.CapacityLooseM3PerHour <= 0) return 0f;
            return (float)(bankM3 * SpreaderAgent.SwellFactor / spec.CapacityLooseM3PerHour * 3600.0);
        }

        void AdvanceSliceIntoFace(DgmTileStore store)
        {
            Vector2 d = BenchLine[BenchLine.Count - 1] - BenchLine[0];
            if (d.LengthSquared() < 1f) return;
            d = Vector2.Normalize(d);
            // FaceRight=true places the cut face to the right of BenchLine -> advance vector into the face is (d.Y, -d.X)
            Vector2 advanceDir = _opts.FaceRight ? new Vector2(d.Y, -d.X) : new Vector2(-d.Y, d.X);
            float sliceM = Math.Max(1.5f, _opts.CutDepth);
            Vector2 delta = advanceDir * sliceM;
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            Vector2 ClampPt(Vector2 p) => new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));

            for (int i = 0; i < BenchLine.Count; ++i)
                BenchLine[i] = ClampPt(BenchLine[i] + delta);
            for (int i = 0; i < Stations.Count; ++i) {
                var stCopy = Stations[i];
                stCopy.Pivot = ClampPt(stCopy.Pivot + delta);
                stCopy.TravelHeading = Wrap(stCopy.TravelHeading + MathF.PI);
                Stations[i] = stCopy;
            }
        }

        void PerformBandruecken(DgmTileStore store, ConveyorNetwork net, float totalShiftM)
        {
            if (totalShiftM <= 0.1f) return;
            // ShiftFaceConveyor uses left normal (-d.Y, d.X): pass -shift when advancing right, +shift when advancing left
            net?.ShiftFaceConveyor(store, Id, _opts.FaceRight ? -totalShiftM : totalShiftM);
        }

        static float Wrap(float a) { while (a > MathF.PI) a -= 2f * MathF.PI; while (a < -MathF.PI) a += 2f * MathF.PI; return a; }
    }

    public sealed class PrimaryPitMask
    {
        readonly float _x0, _y0, _cellSize, _w, _h;
        readonly int _nx, _ny;
        readonly bool[,] _inPit;
        readonly bool[,] _inPitOrRim;
        readonly int[,] _distFromPit;

        public bool HasPit { get; }
        public Vector2 PitFloor { get; }
        public float MinZ { get; }
        public float PitRadiusM { get; }

        internal PrimaryPitMask(
            float x0, float y0, float cellSize, float w, float h,
            int nx, int ny, bool hasPit, Vector2 pitFloor, float minZ, float pitRadiusM,
            bool[,] inPit, bool[,] inPitOrRim, int[,] distFromPit)
        {
            _x0 = x0; _y0 = y0; _cellSize = cellSize; _w = w; _h = h;
            _nx = nx; _ny = ny; HasPit = hasPit; PitFloor = pitFloor; MinZ = minZ; PitRadiusM = pitRadiusM;
            _inPit = inPit; _inPitOrRim = inPitOrRim; _distFromPit = distFromPit;
        }

        public bool ContainsPit(float x, float y)
        {
            if (!HasPit) return false;
            int ix = Math.Clamp((int)MathF.Floor((x - _x0) / _cellSize), 0, _nx - 1);
            int iy = Math.Clamp((int)MathF.Floor((y - _y0) / _cellSize), 0, _ny - 1);
            return _inPit[ix, iy];
        }

        public bool ContainsOrNearRim(float x, float y)
        {
            if (!HasPit) return true;
            int ix = Math.Clamp((int)MathF.Floor((x - _x0) / _cellSize), 0, _nx - 1);
            int iy = Math.Clamp((int)MathF.Floor((y - _y0) / _cellSize), 0, _ny - 1);
            return _inPitOrRim[ix, iy];
        }

        public Vector2 FindRimPivot(DgmTileStore store, Vector2 fallback, Vector2? lateralPivotDir = null)
        {
            if (!HasPit || store == null) return fallback;
            float maxRimM = MathF.Min(950f, MathF.Min(_w, _h) * 0.14f);
            int maxRimCells = Math.Max(3, (int)MathF.Ceiling(maxRimM / _cellSize));
            float probeSpan = Math.Clamp(_cellSize * 0.35f, 8f, 25f);
            float bestScore = float.MinValue;
            Vector2 best = fallback;
            bool foundFlatRim = false;
            Vector2 prefDir = lateralPivotDir.HasValue && lateralPivotDir.Value.LengthSquared() > 1e-4f
                ? Vector2.Normalize(lateralPivotDir.Value)
                : Vector2.Normalize(new Vector2(-1f, -1f));

            for (int iy = 0; iy < _ny; ++iy) {
                for (int ix = 0; ix < _nx; ++ix) {
                    int distCells = _distFromPit[ix, iy];
                    if (distCells < 1 || distCells > maxRimCells) continue;
                    float margin = MathF.Min(120f, MathF.Min(_w, _h) * 0.08f);
                    float x = Math.Clamp(_x0 + (ix + 0.5f) * _cellSize, margin, _w - margin);
                    float y = Math.Clamp(_y0 + (iy + 0.5f) * _cellSize, margin, _h - margin);
                    float z = store.SampleHeight(x, y);
                    if (z < store.ZRef - 38f) continue;

                    float zx1 = store.SampleHeight(Math.Min(_w - 1f, x + probeSpan), y);
                    float zx0 = store.SampleHeight(Math.Max(0f, x - probeSpan), y);
                    float zy1 = store.SampleHeight(x, Math.Min(_h - 1f, y + probeSpan));
                    float zy0 = store.SampleHeight(x, Math.Max(0f, y - probeSpan));
                    float gx = (zx1 - zx0) / (2f * probeSpan);
                    float gy = (zy1 - zy0) / (2f * probeSpan);
                    float slopeDeg = MathF.Atan(MathF.Sqrt(gx * gx + gy * gy)) * 180f / MathF.PI;
                    if (slopeDeg > 10f) continue;

                    Vector2 fromPit = new Vector2(x - PitFloor.X, y - PitFloor.Y);
                    Vector2 dirFromPit = fromPit.LengthSquared() > 1f ? Vector2.Normalize(fromPit) : prefDir;
                    float dirPref = Vector2.Dot(dirFromPit, prefDir) * 2.5f;
                    float distM = distCells * _cellSize;
                    float score = dirPref - slopeDeg * 0.2f - MathF.Abs(distM - 350f) * 0.003f;
                    if (score > bestScore) { bestScore = score; best = new Vector2(x, y); foundFlatRim = true; }
                }
            }
            if (foundFlatRim) return best;

            for (int iy = 0; iy < _ny; ++iy) {
                for (int ix = 0; ix < _nx; ++ix) {
                    if (_distFromPit[ix, iy] != 1) continue;
                    float margin = MathF.Min(120f, MathF.Min(_w, _h) * 0.08f);
                    float x = Math.Clamp(_x0 + (ix + 0.5f) * _cellSize, margin, _w - margin);
                    float y = Math.Clamp(_y0 + (iy + 0.5f) * _cellSize, margin, _h - margin);
                    float score = Vector2.Dot(new Vector2(x - PitFloor.X, y - PitFloor.Y), prefDir);
                    if (score > bestScore) { bestScore = score; best = new Vector2(x, y); }
                }
            }
            return best;
        }
    }

    public sealed class AutoMineCoordinator
    {
        /// <summary> most excavators one auto run plans: Hambach works with 7-8 bucket-wheel excavators (the demo used to stop at 4) </summary>
        public const int MaxExcavators = 8;
        /// <summary> most spreaders one auto run plans: Hambach has 6 </summary>
        public const int MaxSpreaders = 6;
        public bool IsActive { get; private set; }
        public bool HasMachines => Excavators.Count > 0 || Spreaders.Count > 0;
        public List<AutoExcavatorUnit> Excavators { get; } = new List<AutoExcavatorUnit>();
        /// <summary> Shifts, service, failures, weather and run-up of the excavators; null = all machines at nameplate round the clock (the default). Set before the run starts. </summary>
        public MineTimeModel TimeModel { get; set; }
        public List<(string id, string label, SpreaderAgent agent, ConveyorSegment dumpBench)> Spreaders { get; } = new List<(string, string, SpreaderAgent, ConveyorSegment)>();
        readonly Dictionary<string, SpreaderAgent> _spreaderById = new Dictionary<string, SpreaderAgent>();
        readonly Dictionary<string, int> _spreaderShiftCountById = new Dictionary<string, int>();
        readonly HashSet<SpreaderAgent> _spreaderFlowApplied = new HashSet<SpreaderAgent>();

        public int GetSpreaderShiftCount(string spreaderId) =>
            !string.IsNullOrEmpty(spreaderId) && _spreaderShiftCountById.TryGetValue(spreaderId, out int c) ? c : 0;

        public void Stop() => IsActive = false;

        /// <summary> True after <see cref="Stop"/> while the machines still exist: belts and spreaders stand still (nothing is delivered), they are not handed to the manual spreader. </summary>
        public bool FreezesBelts => HasMachines && !IsActive;

        /// <summary> Terrain counters at the start of the current run; the mass balance of a run is measured against it. </summary>
        public MassBalanceBaseline RunBaseline { get; private set; }

        /// <summary> Material-flow settings (interlocks, availability, performance factor); applied to each machine on its first step. Default: causal model with assumed values. </summary>
        public FlowModelOptions Flow { get; set; } = new FlowModelOptions();

        /// <summary>
        /// When true (default), per-step exact Boolean cuts across multiple excavators whose chunk envelopes are pairwise
        /// disjoint run in parallel and commit serially in fixed excavator order; overlapping chunk sets fall back to serial.
        /// Set false to force serial execution (e.g., for A/B bit-identity and speed-up comparisons).
        /// </summary>
        public bool ParallelExcavatorCuts { get; set; } = true;

        /// <summary> Steps in which 2+ excavators executed parallel strip preparation on disjoint chunk sets. </summary>
        public long ParallelCutBatches { get; private set; }
        /// <summary> Steps in which 2+ excavators actually executed at least one ExactBoolean cut concurrently in the same parallel batch. </summary>
        public long ParallelMultiCutBatches { get; private set; }
        /// <summary> Total excavator cut-steps prepared in parallel batches. </summary>
        public long ParallelPreparedExcavatorSteps { get; private set; }
        /// <summary> Excavator cut-steps that overlapped an earlier excavator's chunk set (or shared face belt) and fell back to serial. </summary>
        public long SerialOverlapFallbacks { get; private set; }

        void BeginRun(DgmTileStore store, ConveyorNetwork net)
        {
            net.ResetRunCounters();
            RunBaseline = MassBalanceBaseline.Capture(store);
            ParallelCutBatches = 0;
            ParallelMultiCutBatches = 0;
            ParallelPreparedExcavatorSteps = 0;
            SerialOverlapFallbacks = 0;
        }

        public void Clear()
        {
            IsActive = false;
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
            _spreaderFlowApplied.Clear();
        }

        /// <summary>
        /// Isolates the single deepest open-pit basin via 8-connected flood-fill from the deepest terrain point
        /// so auto-planned benches, dumps, distributor hubs, and critical slopes stay inside one connected mine.
        /// </summary>
        public static PrimaryPitMask BuildPrimaryPitMask(DgmTileStore store, float stepM = 80f, float depthThresholdM = 12f)
        {
            if (store == null || store.Tiles == null) {
                return new PrimaryPitMask(0, 0, 80f, 1000f, 1000f, 1, 1, false, Vector2.Zero, 0f, 500f,
                    new bool[1, 1], new bool[1, 1] { { true } }, new int[1, 1]);
            }
            float w = (float)store.WidthMetres, h = (float)store.HeightMetres;
            float minDim = MathF.Min(w, h);
            float cellSize = Math.Clamp(stepM, MathF.Max(10f, minDim / 260f), MathF.Max(10f, minDim / 25f));
            int nx = Math.Max(4, (int)MathF.Floor(w / cellSize));
            int ny = Math.Max(4, (int)MathF.Floor(h / cellSize));
            var elev = new float[nx, ny];
            float minZ = float.MaxValue;
            int minIx = nx / 2, minIy = ny / 2;
            for (int iy = 0; iy < ny; ++iy) {
                float y = Math.Clamp((iy + 0.5f) * cellSize, 0f, h - 1f);
                for (int ix = 0; ix < nx; ++ix) {
                    float x = Math.Clamp((ix + 0.5f) * cellSize, 0f, w - 1f);
                    float z = store.SampleHeight(x, y);
                    elev[ix, iy] = z;
                    if (z < minZ) { minZ = z; minIx = ix; minIy = iy; }
                }
            }
            var pitFloor = new Vector2((minIx + 0.5f) * cellSize, (minIy + 0.5f) * cellSize);
            double pitRelief = Math.Max(0.0, store.ZRef - minZ);
            double adaptiveDrop = Math.Clamp(pitRelief * 0.22, depthThresholdM, 85.0);
            double cutoff = store.ZRef - adaptiveDrop;
            var inPit = new bool[nx, ny];
            var inPitOrRim = new bool[nx, ny];
            var dist = new int[nx, ny];
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    dist[ix, iy] = -1;

            if (elev[minIx, minIy] >= cutoff) {
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                        inPitOrRim[ix, iy] = true;
                return new PrimaryPitMask(0f, 0f, cellSize, w, h, nx, ny, false, pitFloor, minZ, minDim * 0.25f,
                    inPit, inPitOrRim, dist);
            }

            // 8-connected BFS from deepest point across depressed cells (< ZRef - depthThresholdM)
            var q = new Queue<(int x, int y)>();
            inPit[minIx, minIy] = true;
            dist[minIx, minIy] = 0;
            q.Enqueue((minIx, minIy));
            int pitCount = 0;
            while (q.Count > 0) {
                var (cx, cy) = q.Dequeue();
                pitCount++;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        int nx2 = cx + dx, ny2 = cy + dy;
                        if (nx2 < 0 || nx2 >= nx || ny2 < 0 || ny2 >= ny || inPit[nx2, ny2]) continue;
                        if (elev[nx2, ny2] < cutoff) {
                            inPit[nx2, ny2] = true;
                            dist[nx2, ny2] = 0;
                            q.Enqueue((nx2, ny2));
                        }
                    }
                }
            }

            // Multi-source BFS outwards from primary pit basin to mark immediate rim collar
            var rq = new Queue<(int x, int y)>();
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    if (inPit[ix, iy]) rq.Enqueue((ix, iy));

            float rimHaloM = MathF.Min(750f, minDim * 0.10f);
            int rimHaloCells = Math.Max(2, (int)MathF.Ceiling(rimHaloM / cellSize));
            int maxSearchCells = Math.Max(rimHaloCells, (int)MathF.Ceiling(MathF.Min(950f, minDim * 0.14f) / cellSize));
            while (rq.Count > 0) {
                var (cx, cy) = rq.Dequeue();
                int dNext = dist[cx, cy] + 1;
                if (dNext > maxSearchCells) continue;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        int nx2 = cx + dx, ny2 = cy + dy;
                        if (nx2 < 0 || nx2 >= nx || ny2 < 0 || ny2 >= ny || dist[nx2, ny2] >= 0) continue;
                        dist[nx2, ny2] = dNext;
                        rq.Enqueue((nx2, ny2));
                    }
                }
            }
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    inPitOrRim[ix, iy] = inPit[ix, iy] || (dist[ix, iy] > 0 && dist[ix, iy] <= rimHaloCells);

            float pitRadiusM = MathF.Max(cellSize * 2f, MathF.Sqrt(pitCount * cellSize * cellSize / MathF.PI));
            return new PrimaryPitMask(0f, 0f, cellSize, w, h, nx, ny, true, pitFloor, minZ, pitRadiusM,
                inPit, inPitOrRim, dist);
        }

        public string StartOptimized(
            DgmTileStore store,
            ConveyorNetwork net,
            OptimizationResult opt,
            int spreaderCount,
            IReadOnlyList<Vector2> dumpZone = null)
        {
            if (opt == null || opt.SelectedBenches.Count == 0) return opt?.Summary ?? "No optimized benches.";
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();

            spreaderCount = Math.Clamp(spreaderCount, 1, MaxSpreaders);
            var pitMask = BuildPrimaryPitMask(store);
            Vector2 pitFloor = pitMask.PitFloor;
            const float step = 120f;
            float margin = 350f;
            var dumpCandidates = new List<(Vector2 pos, float z, float slopeDeg)>();

            for (float y = margin; y <= store.HeightMetres - margin; y += step) {
                for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                    if (!pitMask.ContainsOrNearRim(x, y)) continue;
                    float z = store.SampleHeight(x, y);
                    float slopeDeg = MathF.Atan(store.Gradient(x, y, 12.0)) * 180f / MathF.PI;
                    if (slopeDeg <= 7.5f && z < store.ZRef - 30f && z > pitMask.MinZ + 10f) dumpCandidates.Add((new Vector2(x, y), z, slopeDeg));
                }
            }
            Vector2 optBenchCenter = new Vector2(
                opt.SelectedBenches.Average(b => b.BenchLine[0].X),
                opt.SelectedBenches.Average(b => b.BenchLine[0].Y));
            Vector2 miningDir = Vector2.DistanceSquared(optBenchCenter, pitFloor) > 100f
                ? Vector2.Normalize(optBenchCenter - pitFloor)
                : Vector2.UnitX;
            Vector2 lateralPivotDir = new Vector2(-miningDir.Y, miningDir.X);
            Vector2 rimPivot = pitMask.FindRimPivot(store, new Vector2(550f, 550f), lateralPivotDir);

            bool hasDumpZone = dumpZone != null && dumpZone.Count >= 3;
            float minBenchDumpSep = MathF.Min(650f, MathF.Max(220f, pitMask.PitRadiusM * 1.15f));
            var chosenDumps = new List<(List<Vector2> line, bool recult, bool dumpRight)>();
            for (int j = 0; j < spreaderCount; ++j) {
                bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                Vector2 seed = pitFloor - miningDir * MathF.Min(320f, pitMask.PitRadiusM * 0.7f) + lateralPivotDir * (220f * (j - 0.5f));
                if (hasDumpZone) {
                    var (c, maj, min, _, halfMin) = PolygonFrame(dumpZone);
                    float t = spreaderCount == 1 ? 0f : -0.6f + 1.2f * j / (spreaderCount - 1);
                    seed = c + min * (t * MathF.Min(halfMin, 140f));
                    Vector2 p0 = ClipRayToPolygon(seed, -maj, dumpZone, 220f);
                    Vector2 p1 = ClipRayToPolygon(seed, maj, dumpZone, 220f);
                    Vector2 segDir = p1 - p0;
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 mid = 0.5f * (p0 + p1);
                    bool rIn = PointInPolygon(mid + rightSide * 75f, dumpZone);
                    bool lIn = PointInPolygon(mid - rightSide * 75f, dumpZone);
                    chosenDumps.Add((new List<Vector2> { p0, p1 }, recult, rIn != lIn ? rIn : true));
                } else {
                    float bestScore = float.MinValue;
                    foreach (var d in dumpCandidates) {
                        if (opt.SelectedBenches.Any(b => Vector2.Distance(b.BenchLine[0], d.pos) < minBenchDumpSep)) continue;
                        if (chosenDumps.Any(dl => Vector2.Distance(dl.line[0], d.pos) < MathF.Min(550f, minBenchDumpSep))) continue;
                        float distPit = Vector2.Distance(d.pos, pitFloor);
                        if (distPit < 150f) continue;
                        Vector2 fromPit = Vector2.Normalize(d.pos - pitFloor);
                        float oppBonus = Vector2.Dot(fromPit, -miningDir) * 35f; // prefer Innenkippe opposite Abbauseite
                        Vector2 toPit = -fromPit;
                        float drop = d.z - store.SampleHeight(d.pos.X + toPit.X * 130f, d.pos.Y + toPit.Y * 130f);
                        float score = oppBonus + (recult ? -d.slopeDeg * 4f - MathF.Abs(drop) * 1.5f : MathF.Min(drop, 40f) * 2.5f - d.slopeDeg * 3.5f);
                        if (score > bestScore) { bestScore = score; seed = d.pos; }
                    }
                    var line = BuildLevelDumpBenchLine(store, seed, 440f);
                    Vector2 segDir = line[1] - line[0];
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 mid = 0.5f * (line[0] + line[1]);
                    bool dumpRight = ChooseLevelDumpSide(store, mid, rightSide, recult);
                    chosenDumps.Add((line, recult, dumpRight));
                }
            }

            var excInputs = opt.SelectedBenches.Select((b, idx) => ($"Bagger_{idx + 1}", b.BenchLine[0], (IReadOnlyList<Vector2>)b.BenchLine, b.Options.FaceRight)).ToList();
            var spInputs = chosenDumps.Select((d, idx) => ($"Absetzer_{idx + 1}", (IReadOnlyList<Vector2>)d.line)).ToList();
            Vector2 outDir = Vector2.DistanceSquared(rimPivot, pitFloor) > 1f
                ? Vector2.Normalize(rimPivot - pitFloor)
                : new Vector2(-1f, -1f) / MathF.Sqrt(2f);
            Vector2 bunkerPos = new Vector2(
                Math.Clamp(rimPivot.X + outDir.X * 240f, 120f, (float)store.WidthMetres - 120f),
                Math.Clamp(rimPivot.Y + outDir.Y * 240f, 120f, (float)store.HeightMetres - 120f));
            net.BuildMultiTopology(store, excInputs, spInputs, bunkerPos, rimPivot);

            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                var seg = net.DumpBenchBySpreaderId[sid];
                bool recult = chosenDumps[j].recult;
                var agent = new SpreaderAgent {
                    Mode = recult ? DumpMode.Hochschuettung : DumpMode.Tiefschuettung,
                    TargetLiftM = recult ? 10.0 : 0.0,
                    DumpToRight = chosenDumps[j].dumpRight
                };
                agent.ResetToConveyor(store, seg);
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                Spreaders.Add((sid, $"Absetzer {756 + j}", agent, seg));
                _spreaderById[sid] = agent;
            }

            for (int i = 0; i < opt.SelectedBenches.Count; ++i) {
                var b = opt.SelectedBenches[i];
                string sid = $"Absetzer_{(i % spreaderCount) + 1}";
                var unit = new AutoExcavatorUnit($"Bagger_{i + 1}", $"Bagger {288 + i}", sid, b.Options.Spec, b.BenchLine, b.Stations, b.Options) {
                    IsCoalTargeted = b.CoalBankM3 > b.OverburdenBankM3 * 0.12
                };
                unit.SyncGround(store);
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
                Excavators.Add(unit);
            }

            BeginRun(store, net);
            IsActive = true;
            return opt.Summary;
        }

        public string BuildAndStart(
            DgmTileStore store,
            ConveyorNetwork net,
            int excavatorCount,
            int spreaderCount,
            MiningOptions baseOpts,
            IReadOnlyList<Vector2> excZone = null,
            IReadOnlyList<Vector2> dumpZone = null)
        {
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
            if (store == null || store.Tiles == null) return "Load terrain first.";

            excavatorCount = Math.Clamp(excavatorCount, 1, MaxExcavators);
            spreaderCount = Math.Clamp(spreaderCount, 1, MaxSpreaders);

            // 1. Isolate the primary connected open-pit basin so benches, dumps, and Bandverteiler stay inside one mine
            var pitMask = BuildPrimaryPitMask(store);
            const float step = 80f;
            float margin = 350f;
            var benchCandidates = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
            var dumpCandidates = new List<(Vector2 pos, float z, float slopeDeg)>();
            Vector2 pitFloor = pitMask.PitFloor;
            float minZ = pitMask.MinZ;

            for (float y = margin; y <= store.HeightMetres - margin; y += step) {
                for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                    if (!pitMask.ContainsOrNearRim(x, y)) continue;
                    float z = store.SampleHeight(x, y);
                    float zx1 = store.SampleHeight(x + 25f, y), zx0 = store.SampleHeight(x - 25f, y);
                    float zy1 = store.SampleHeight(x, y + 25f), zy0 = store.SampleHeight(x, y - 25f);
                    Vector2 grad = new Vector2((zx1 - zx0) / 50f, (zy1 - zy0) / 50f);
                    float slopeDeg = MathF.Atan(grad.Length()) * 180f / MathF.PI;
                    if (slopeDeg >= 20f && slopeDeg <= 68f && z < store.ZRef - 8f)
                        benchCandidates.Add((new Vector2(x, y), z, slopeDeg, grad));
                    else if (slopeDeg <= 7.5f && z < store.ZRef - 30f && z > minZ + 10f)
                        dumpCandidates.Add((new Vector2(x, y), z, slopeDeg));
                }
            }
            // Derive the pit's mining advance axis (Abbauseite vs opposite Innenkippe) and lateral rim pivot (Drehpunkt)
            Vector2 miningDir = ComputeMiningAdvanceAxis(benchCandidates, pitFloor);
            Vector2 lateralPivotDir = new Vector2(-miningDir.Y, miningDir.X);
            Vector2 rimPivot = pitMask.FindRimPivot(store, new Vector2(margin + 200f, margin + 200f), lateralPivotDir);

            // Order mining bench candidates by elevation diversity (upper overburden -> mid -> deep coal)
            bool hasExcZone = excZone != null && excZone.Count >= 3;
            bool hasDumpZone = dumpZone != null && dumpZone.Count >= 3;
            var filteredBenches = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
            if (hasExcZone) {
                SamplePolygonGrid(store, excZone, 25f, filteredBenches);
            } else {
                filteredBenches.AddRange(benchCandidates);
            }
            var filteredDumps = new List<(Vector2 pos, float z, float slopeDeg)>();
            if (hasDumpZone) {
                var tmp = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
                SamplePolygonGrid(store, dumpZone, 25f, tmp);
                foreach (var t in tmp) filteredDumps.Add((t.pos, t.z, t.slopeDeg));
            } else {
                filteredDumps.AddRange(dumpCandidates);
            }

            filteredBenches.Sort((a, b) => b.slopeDeg.CompareTo(a.slopeDeg));

            var chosenBenches = new List<(List<Vector2> line, float z, bool faceRight)>();
            float[] targetBands = {
                (float)(store.ZRef - 35.0),
                (float)(store.ZRef - 110.0),
                (float)(store.ZRef - 190.0),
                minZ + 30f
            };
            float minExcSep = MathF.Min(650f, MathF.Max(180f, pitMask.PitRadiusM * 0.9f));
            float minBenchDumpSep = MathF.Min(700f, MathF.Max(220f, pitMask.PitRadiusM * 1.15f));

            if (hasExcZone && filteredBenches.Count > 0) {
                // Partition the user's excavation polygon into excavatorCount strips along its major axis
                var (polyCenter, majorAxis, minorAxis, halfMaj, _) = PolygonFrame(excZone);
                float minSep = Math.Max(40f, (2f * halfMaj) / Math.Max(1, excavatorCount * 2));
                for (int i = 0; i < excavatorCount; ++i) {
                    float t = excavatorCount == 1 ? 0f : -0.7f + 1.4f * i / (excavatorCount - 1);
                    Vector2 stripCenter = polyCenter + majorAxis * (t * halfMaj);
                    Vector2 seed = filteredBenches.OrderBy(c => Vector2.DistanceSquared(c.pos, stripCenter)).First().pos;
                    Vector2 p0 = ClipRayToPolygon(seed, -majorAxis, excZone, 180f);
                    Vector2 p1 = ClipRayToPolygon(seed, majorAxis, excZone, 180f);
                    if (Vector2.Distance(p0, p1) < 30f) {
                        p0 = ClipRayToPolygon(seed, -minorAxis, excZone, 180f);
                        p1 = ClipRayToPolygon(seed, minorAxis, excZone, 180f);
                    }
                    var line = new List<Vector2> { p0, p1 };
                    Vector2 dir = p1 - p0;
                    Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
                    Vector2 mid = 0.5f * (p0 + p1);
                    bool faceRight = store.SampleHeight(mid.X + right.X * 50f, mid.Y + right.Y * 50f)
                                  >= store.SampleHeight(mid.X - right.X * 50f, mid.Y - right.Y * 50f);
                    chosenBenches.Add((line, store.SampleHeight(mid.X, mid.Y), faceRight));
                }
            } else {
                for (int i = 0; i < excavatorCount; ++i) {
                    float targetZ = targetBands[i % targetBands.Length];
                    Vector2 seed = filteredBenches.Count > 0
                        ? pitFloor + miningDir * MathF.Min(300f, pitMask.PitRadiusM * 0.7f) + lateralPivotDir * (200f * (i - 0.5f))
                        : new Vector2((float)store.WidthMetres * (0.28f + 0.14f * i), (float)store.HeightMetres * 0.5f);
                    seed = new Vector2(Math.Clamp(seed.X, 120f, (float)store.WidthMetres - 120f), Math.Clamp(seed.Y, 120f, (float)store.HeightMetres - 120f));
                    if (!pitMask.ContainsOrNearRim(seed.X, seed.Y)) seed = pitFloor;
                    float bestScore = float.MinValue;
                    foreach (var c in filteredBenches) {
                        if (chosenBenches.Any(b => Vector2.Distance(b.line[0], c.pos) < minExcSep)) continue;
                        Vector2 fromPit = Vector2.DistanceSquared(c.pos, pitFloor) > 1f ? Vector2.Normalize(c.pos - pitFloor) : miningDir;
                        float sideBonus = Vector2.Dot(fromPit, miningDir) * 28f; // group excavators on Abbauseite
                        float score = sideBonus + c.slopeDeg * 2f - MathF.Abs(c.z - targetZ) * 0.35f;
                        if (score > bestScore) { bestScore = score; seed = c.pos; }
                    }
                    var line = TraceContourLine(store, seed, 450f, 80f);
                    Vector2 dir = line[line.Count - 1] - line[0];
                    Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
                    Vector2 mid = line[line.Count / 2];
                    bool faceRight = store.SampleHeight(mid.X + right.X * 60f, mid.Y + right.Y * 60f)
                                  >= store.SampleHeight(mid.X - right.X * 60f, mid.Y - right.Y * 60f);
                    chosenBenches.Add((line, store.SampleHeight(mid.X, mid.Y), faceRight));
                }
            }

            // Pick contour-aligned dump benches on the opposite Innenkippe or strictly inside dumpZone
            var chosenDumps = new List<(List<Vector2> line, bool recultivate, bool dumpRight)>();
            if (hasDumpZone && filteredDumps.Count > 0) {
                var (polyCenter, majorAxis, minorAxis, halfMaj, halfMin) = PolygonFrame(dumpZone);
                for (int j = 0; j < spreaderCount; ++j) {
                    bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                    float t = spreaderCount == 1 ? 0f : -0.65f + 1.3f * j / (spreaderCount - 1);
                    Vector2 stripCenter = polyCenter + minorAxis * (t * MathF.Min(halfMin, 140f));
                    Vector2 seed = filteredDumps.OrderBy(d => Vector2.DistanceSquared(d.pos, stripCenter)).First().pos;
                    Vector2 p0 = ClipRayToPolygon(seed, -majorAxis, dumpZone, 220f);
                    Vector2 p1 = ClipRayToPolygon(seed, majorAxis, dumpZone, 220f);
                    var straightLine = new List<Vector2> { p0, p1 };
                    Vector2 segDir = p1 - p0;
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 midDump = 0.5f * (p0 + p1);
                    // Orient boom into the interior of dumpZone (or downhill if both are inside)
                    bool rIn = PointInPolygon(midDump + rightSide * 75f, dumpZone);
                    bool lIn = PointInPolygon(midDump - rightSide * 75f, dumpZone);
                    bool dumpRight = rIn != lIn ? rIn : (store.SampleHeight(midDump.X + rightSide.X * 90f, midDump.Y + rightSide.Y * 90f)
                                                       <= store.SampleHeight(midDump.X - rightSide.X * 90f, midDump.Y - rightSide.Y * 90f));
                    chosenDumps.Add((straightLine, recult, dumpRight));
                }
            } else {
                for (int j = 0; j < spreaderCount; ++j) {
                    bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                    Vector2 seed = pitFloor - miningDir * MathF.Min(320f, pitMask.PitRadiusM * 0.75f) + lateralPivotDir * (220f * (j - 0.5f));
                    seed = new Vector2(Math.Clamp(seed.X, 120f, (float)store.WidthMetres - 120f), Math.Clamp(seed.Y, 120f, (float)store.HeightMetres - 120f));
                    float bestScore = float.MinValue;
                    foreach (var d in filteredDumps) {
                        if (chosenBenches.Any(b => Vector2.Distance(b.line[0], d.pos) < minBenchDumpSep)) continue;
                        if (chosenDumps.Any(dl => Vector2.Distance(dl.line[0], d.pos) < MathF.Min(600f, minBenchDumpSep))) continue;
                        float distPit = Vector2.Distance(d.pos, pitFloor);
                        if (distPit < 150f) continue;
                        Vector2 fromPit = Vector2.Normalize(d.pos - pitFloor);
                        float oppBonus = Vector2.Dot(fromPit, -miningDir) * 38f; // place spreaders on opposite Innenkippe hemisphere
                        Vector2 toPit = -fromPit;
                        float zAhead = store.SampleHeight(d.pos.X + toPit.X * 130f, d.pos.Y + toPit.Y * 130f);
                        float dropTowardPit = d.z - zAhead;

                        float score;
                        if (recult) {
                            if (d.z < store.ZRef - 140f || MathF.Abs(dropTowardPit) > 12f) continue;
                            score = oppBonus - d.slopeDeg * 4f - MathF.Abs(dropTowardPit) * 1.5f - MathF.Abs(distPit - 900f) * 0.05f;
                        } else {
                            if (dropTowardPit < 8f) continue;
                            score = oppBonus + MathF.Min(dropTowardPit, 40f) * 2.5f - d.slopeDeg * 3.5f - MathF.Abs(distPit - 650f) * 0.06f;
                        }
                        if (score > bestScore) { bestScore = score; seed = d.pos; }
                    }

                    var straightLine = BuildLevelDumpBenchLine(store, seed, 440f);
                    Vector2 segDir = straightLine[1] - straightLine[0];
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 midDump = 0.5f * (straightLine[0] + straightLine[1]);
                    bool dumpRight = ChooseLevelDumpSide(store, midDump, rightSide, recult);
                    chosenDumps.Add((straightLine, recult, dumpRight));
                }
            }

            // 2. Build multi-branch conveyor network anchored at the primary pit's Bandverteiler + Kohlebunker on the outer rim
            var excInputs = new List<(string id, Vector2 pos, IReadOnlyList<Vector2> benchLine, bool faceOnRight)>();
            var spInputs = new List<(string id, IReadOnlyList<Vector2> dumpLine)>();
            for (int i = 0; i < excavatorCount; ++i)
                excInputs.Add(($"Bagger_{i + 1}", chosenBenches[i].line[0], chosenBenches[i].line, chosenBenches[i].faceRight));
            for (int j = 0; j < spreaderCount; ++j)
                spInputs.Add(($"Absetzer_{j + 1}", chosenDumps[j].line));

            Vector2 outDir = Vector2.DistanceSquared(rimPivot, pitFloor) > 1f
                ? Vector2.Normalize(rimPivot - pitFloor)
                : new Vector2(-1f, -1f) / MathF.Sqrt(2f);
            Vector2 bunkerPos = new Vector2(
                Math.Clamp(rimPivot.X + outDir.X * 240f, 120f, (float)store.WidthMetres - 120f),
                Math.Clamp(rimPivot.Y + outDir.Y * 240f, 120f, (float)store.HeightMetres - 120f));
            net.BuildMultiTopology(store, excInputs, spInputs, bunkerPos, rimPivot);

            // 3. Create spreaders oriented along their contour-matched Kippstrosse
            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                var seg = net.DumpBenchBySpreaderId[sid];
                bool recultivationSpreader = chosenDumps[j].recultivate;
                var agent = new SpreaderAgent {
                    Mode = recultivationSpreader ? DumpMode.Hochschuettung : DumpMode.Tiefschuettung,
                    TargetLiftM = recultivationSpreader ? 10.0 : 0.0,
                    DumpToRight = chosenDumps[j].dumpRight
                };
                agent.ResetToConveyor(store, seg);
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                Spreaders.Add((sid, $"Absetzer {756 + j}", agent, seg));
                _spreaderById[sid] = agent;
            }

            for (int i = 0; i < excavatorCount; ++i) {
                var (line, _, faceRight) = chosenBenches[i];
                var spec = baseOpts?.Spec ?? ExcavatorSpec.Presets[i % ExcavatorSpec.Presets.Length];
                var opts = new MiningOptions {
                    Method = MiningMethod.FullBlockParallel,
                    Kind = baseOpts.Kind,
                    FaceRight = faceRight,
                    Slices = 1,
                    Pendel = true,
                    SweepTotalDeg = 80f,
                    CutDepth = 6f,
                    HighWindow = (float)Math.Min(baseOpts.HighWindow, spec.MaxBench),
                    DeepWindow = baseOpts.DeepWindow,
                    BatterDeg = baseOpts.BatterDeg,
                    Terraces = 0,
                    TopDown = true,
                    BothDirections = true,
                    Spec = spec
                };
                var passes = MiningPlan.Build(line, opts);
                var stations = passes.SelectMany(p => p.Stations).ToList();
                string sid = $"Absetzer_{(i % spreaderCount) + 1}";
                var unit = new AutoExcavatorUnit($"Bagger_{i + 1}", $"Bagger {288 + i}", sid, spec, line, stations, opts);
                unit.SyncGround(store);
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
                Excavators.Add(unit);
            }

            BeginRun(store, net);
            IsActive = true;
            string modeStr = (hasExcZone || hasDumpZone) ? "Halbautomatik" : "Auto-Betrieb";
            return $"{modeStr} aktiv: {Excavators.Count} Bagger · {Spreaders.Count} Absetzer · Bandverteiler -> Kohle/Kippe.";
        }

        static void SamplePolygonGrid(DgmTileStore store, IReadOnlyList<Vector2> poly, float step, List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)> dst)
        {
            float minX = poly.Min(p => p.X), maxX = poly.Max(p => p.X);
            float minY = poly.Min(p => p.Y), maxY = poly.Max(p => p.Y);
            for (float y = minY; y <= maxY; y += step) {
                for (float x = minX; x <= maxX; x += step) {
                    var p = new Vector2(x, y);
                    if (!PointInPolygon(p, poly)) continue;
                    float z = store.SampleHeight(x, y);
                    float gx = (store.SampleHeight(x + 15f, y) - store.SampleHeight(x - 15f, y)) / 30f;
                    float gy = (store.SampleHeight(x, y + 15f) - store.SampleHeight(x, y - 15f)) / 30f;
                    var grad = new Vector2(gx, gy);
                    dst.Add((p, z, MathF.Atan(grad.Length()) * 180f / MathF.PI, grad));
                }
            }
            if (dst.Count == 0) {
                var c = new Vector2(poly.Average(p => p.X), poly.Average(p => p.Y));
                dst.Add((c, store.SampleHeight(c.X, c.Y), 10f, Vector2.UnitX));
            }
        }

        static (Vector2 center, Vector2 major, Vector2 minor, float halfMaj, float halfMin) PolygonFrame(IReadOnlyList<Vector2> poly)
        {
            var center = new Vector2(poly.Average(p => p.X), poly.Average(p => p.Y));
            Vector2 bestEdge = poly[1] - poly[0];
            float bestLen = bestEdge.LengthSquared();
            for (int i = 0; i < poly.Count; ++i) {
                Vector2 e = poly[(i + 1) % poly.Count] - poly[i];
                if (e.LengthSquared() > bestLen) { bestLen = e.LengthSquared(); bestEdge = e; }
            }
            Vector2 major = bestLen > 1e-4f ? Vector2.Normalize(bestEdge) : Vector2.UnitX;
            Vector2 minor = new Vector2(-major.Y, major.X);
            float minU = float.MaxValue, maxU = float.MinValue, minV = float.MaxValue, maxV = float.MinValue;
            foreach (var p in poly) {
                Vector2 d = p - center;
                float u = Vector2.Dot(d, major), v = Vector2.Dot(d, minor);
                minU = MathF.Min(minU, u); maxU = MathF.Max(maxU, u);
                minV = MathF.Min(minV, v); maxV = MathF.Max(maxV, v);
            }
            return (center, major, minor, MathF.Max(40f, 0.5f * (maxU - minU)), MathF.Max(40f, 0.5f * (maxV - minV)));
        }

        static Vector2 ClipRayToPolygon(Vector2 origin, Vector2 dir, IReadOnlyList<Vector2> poly, float maxLen)
        {
            Vector2 lastInside = origin;
            for (float d = 15f; d <= maxLen; d += 15f) {
                Vector2 p = origin + dir * d;
                if (!PointInPolygon(p, poly)) break;
                lastInside = p;
            }
            return lastInside;
        }

        public static bool PointInPolygon(Vector2 p, IReadOnlyList<Vector2> poly)
        {
            if (poly == null || poly.Count < 3) return false;
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                if (((poly[i].Y > p.Y) != (poly[j].Y > p.Y)) &&
                    (p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y + 1e-7f) + poly[i].X))
                    inside = !inside;
            }
            return inside;
        }

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, out List<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            touchedTiles = new List<int>();
            if (!IsActive || store == null) return;
            var touched = new HashSet<int>();

            bool tryParallel = ParallelExcavatorCuts
                && store.DigMode == DigMode.ExactBoolean
                && store.Tiles != null
                && Excavators.Count >= 2
                && (store.ExactWorld == null || store.ExactWorld.TestHook == null);

            if (!tryParallel) {
                foreach (var ex in Excavators) {
                    if (TimeModel != null && ex.Timeline == null) ex.Timeline = TimeModel.For(ex.Id);
                    if (!ex.FlowConfigured) ex.ConfigureFlow(Flow);
                    ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                    net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
                }
            } else {
                StepExcavatorsParallelWhenDisjoint(simDt, realDt, store, net, touched, coalAssayFn);
            }

            net.Step(simDt, sid => _spreaderById.TryGetValue(sid, out var sp) ? sp : null);

            foreach (var (sid, _, agent, bench) in Spreaders) {
                if (!_spreaderFlowApplied.Contains(agent)) {
                    _spreaderFlowApplied.Add(agent);
                    agent.Availability = Flow.UseAvailability
                        ? new MachineAvailability(Flow.SpreaderMtbfHours, Flow.SpreaderMttrHours, MachineAvailability.SeedFromId(sid) ^ (Flow.Seed * 0x2545F4914F6CDD1DUL) ^ 0xABCDEFUL)
                        : null;
                }
                agent.Step(simDt, store, bench, out var dt);
                foreach (int t in dt) touched.Add(t);
                if (agent.ConsumePassWrapped()) {
                    if (agent.Mode == DumpMode.Hochschuettung) {
                        // Hochschuettung: retreat only if the shifted track & crawler path stay strictly level (never climb a bench wall)
                        float retreatShift = agent.DumpToRight ? 24f : -24f;
                        if (agent.IsShiftTrackLevel(store, bench, retreatShift)) {
                            net.ShiftDumpConveyor(store, sid, retreatShift);
                            agent.RefreshBenchPlanum(store, bench);
                            agent.SyncPoseFromBsw(store, bench);
                            _spreaderShiftCountById[sid] = GetSpreaderShiftCount(sid) + 1;
                        }
                    } else {
                        // Tiefschuettung: advance the Kippstrossenband forward ONTO the newly filled flush terrace once ready & level
                        float forwardShift = agent.DumpToRight ? -24f : 24f;
                        if (agent.IsForwardStripReadyForShift(store, bench, forwardShift)
                            && agent.IsShiftTrackLevel(store, bench, forwardShift)) {
                            net.ShiftDumpConveyor(store, sid, forwardShift);
                            agent.RefreshBenchPlanum(store, bench);
                            agent.SyncPoseFromBsw(store, bench);
                            _spreaderShiftCountById[sid] = GetSpreaderShiftCount(sid) + 1;
                        }
                    }
                }
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
            }

            touchedTiles.AddRange(touched);
        }

        void StepExcavatorsParallelWhenDisjoint(
            float simDt, float realDt, DgmTileStore store, ConveyorNetwork net,
            HashSet<int> touched,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn)
        {
            int n = Excavators.Count;
            // 1. O(1) allocation-free pre-check: skip parallel machinery entirely unless >= 2 excavators will actually cut this step.
            int readyCount = 0;
            int readyMask = 0;
            for (int i = 0; i < n; ++i) {
                var ex = Excavators[i];
                if (TimeModel != null && ex.Timeline == null) ex.Timeline = TimeModel.For(ex.Id);
                if (!ex.FlowConfigured) ex.ConfigureFlow(Flow);
                if (ex.WillAttemptCutThisStep(simDt, net)) {
                    readyCount++;
                    if (i < 31) readyMask |= 1 << i;
                }
            }

            if (readyCount < 2) {
                for (int i = 0; i < n; ++i) {
                    var ex = Excavators[i];
                    ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                    net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
                }
                return;
            }

            store.EnsureExactWorld();
            _ = store.ZRef; // ensure lazy ZRef histogram is populated before any parallel AccumulateClasses reads

            // 2. Compute O(chunks) conservative chunk envelopes only for the >= 2 excavators ready to cut.
            var envelopes = new HashSet<long>[n];
            var faceSegs = new ConveyorSegment[n];
            var isCuttingCandidate = new bool[n];
            int cuttingCount = 0;

            for (int i = 0; i < n; ++i) {
                if (i < 31 && (readyMask & (1 << i)) == 0) continue;
                var ex = Excavators[i];
                if (i >= 31 && !ex.WillAttemptCutThisStep(simDt, net)) continue;
                if (ex.TryComputeParallelCuttingEnvelope(store, net, out var env, out var seg)) {
                    envelopes[i] = env;
                    faceSegs[i] = seg;
                    isCuttingCandidate[i] = true;
                    cuttingCount++;
                }
            }

            if (cuttingCount < 2) {
                for (int i = 0; i < n; ++i) {
                    var ex = Excavators[i];
                    ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                    net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
                }
                return;
            }

            // 2. Partition into a conflict-free parallel wave vs serial overlap fallbacks (strict fixed-index causal order).
            var occupiedChunks = new HashSet<long>();
            var usedFaceSegs = new HashSet<ConveyorSegment>();
            var parallelWave = new List<int>(cuttingCount);

            for (int i = 0; i < n; ++i) {
                if (!isCuttingCandidate[i]) continue;
                var env = envelopes[i];
                bool overlapsChunk = env.Overlaps(occupiedChunks);
                bool overlapsBelt = faceSegs[i] != null && usedFaceSegs.Contains(faceSegs[i]);
                bool stale = !overlapsChunk && store.ExactWorld.HasStaleChunkInEnvelope(env);

                if (overlapsChunk || overlapsBelt) {
                    SerialOverlapFallbacks++;
                } else if (!stale) {
                    parallelWave.Add(i);
                }

                // Always reserve this excavator's envelope so any later excavator overlapping it also waits for serial order.
                occupiedChunks.UnionWith(env);
                if (faceSegs[i] != null) usedFaceSegs.Add(faceSegs[i]);
            }

            if (parallelWave.Count < 2) {
                for (int i = 0; i < n; ++i) {
                    var ex = Excavators[i];
                    ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                    net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
                }
                return;
            }

            // 3. Run exact step preamble on the main thread for wave members, then execute disjoint strips in parallel.
            var startedInWave = new bool[n];
            var plans = new AutoExcavatorUnit.ParallelStepPlan[n];
            var activeIndices = new List<int>(parallelWave.Count);
            foreach (int idx in parallelWave) {
                startedInWave[idx] = true;
                var plan = Excavators[idx].BeginCuttingStepForParallel(simDt, realDt, store, net);
                if (plan != null) {
                    plans[idx] = plan;
                    activeIndices.Add(idx);
                }
            }

            var prepared = new AutoExcavatorUnit.PreparedExcavatorStep[n];
            if (activeIndices.Count >= 2) {
                ParallelCutBatches++;
                ParallelPreparedExcavatorSteps += activeIndices.Count;
                Parallel.For(0, activeIndices.Count, k => {
                    int idx = activeIndices[k];
                    prepared[idx] = Excavators[idx].RunParallelStrips(plans[idx], store);
                });
                int excWithExactCut = 0;
                foreach (int idx in activeIndices) {
                    var p = prepared[idx];
                    if (p == null) continue;
                    foreach (var s in p.Strips) {
                        if (!s.UnreachableSkipped && s.ExactCut != null) { excWithExactCut++; break; }
                    }
                }
                if (excWithExactCut >= 2) ParallelMultiCutBatches++;
            }

            // 4. Commit in fixed excavator order (0..N-1) so DigLog, tile heights, bookings, and conveyor enqueues match serial bit-for-bit.
            for (int i = 0; i < n; ++i) {
                var ex = Excavators[i];
                if (prepared[i] != null) {
                    ex.CommitParallelStrips(plans[i], prepared[i], store, net, touched, coalAssayFn);
                } else if (plans[i] != null) {
                    ex.FinishCuttingStepSerial(plans[i], store, net, touched, coalAssayFn);
                } else if (!startedInWave[i]) {
                    ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                }
                net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
            }
        }

        /// <summary>
        /// Computes the unit direction from <paramref name="pitFloor"/> toward the steepest virgin multi-bench side
        /// (Abbauseite) so excavators deploy on the mining front and spreaders deploy on the opposite Innenkippe.
        /// </summary>
        public static Vector2 ComputeMiningAdvanceAxis(
            IReadOnlyList<(Vector2 pos, float z, float slopeDeg, Vector2 grad)> benchCandidates,
            Vector2 pitFloor)
        {
            if (benchCandidates == null || benchCandidates.Count == 0) return Vector2.UnitX;
            var top = benchCandidates.OrderByDescending(c => c.slopeDeg).Take(32).ToList();
            Vector2 acc = Vector2.Zero;
            foreach (var c in top) {
                Vector2 d = c.pos - pitFloor;
                if (d.LengthSquared() < 100f) continue;
                acc += Vector2.Normalize(d) * MathF.Max(1f, c.slopeDeg - 15f);
            }
            return acc.LengthSquared() > 1e-3f ? Vector2.Normalize(acc) : Vector2.UnitX;
        }

        /// <summary>
        /// Places or relocates a contour-aligned excavator bench (or updates excavator 0 of an active/parked auto fleet)
        /// at <paramref name="point"/>, facing uphill into the adjacent slope.
        /// </summary>
        public (List<Vector2> benchLine, bool faceRight) RelocateExcavator(
            DgmTileStore store, ConveyorNetwork net, Vector2 point, MiningOptions baseOpts)
        {
            var contour = TraceContourLine(store, point, 420f, 80f);
            Vector2 dir = contour[contour.Count - 1] - contour[0];
            Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
            Vector2 mid = contour[contour.Count / 2];
            bool faceRight = store.SampleHeight(mid.X + right.X * 60f, mid.Y + right.Y * 60f)
                          >= store.SampleHeight(mid.X - right.X * 60f, mid.Y - right.Y * 60f);

            if (HasMachines && Excavators.Count > 0 && net != null) {
                var first = Excavators[0];
                var opts = new MiningOptions {
                    Method = MiningMethod.FullBlockParallel,
                    Kind = baseOpts?.Kind ?? first.Options.Kind,
                    FaceRight = faceRight,
                    Slices = 1,
                    Pendel = true,
                    SweepTotalDeg = baseOpts?.SweepTotalDeg ?? 80f,
                    CutDepth = baseOpts?.CutDepth ?? 6f,
                    HighWindow = (float)Math.Min(baseOpts?.HighWindow ?? 24f, first.Spec.MaxBench),
                    DeepWindow = baseOpts?.DeepWindow ?? 8f,
                    BatterDeg = baseOpts?.BatterDeg ?? 38f,
                    Terraces = 0,
                    TopDown = true,
                    BothDirections = true,
                    Spec = first.Spec
                };
                var stations = MiningPlan.Build(contour, opts).SelectMany(p => p.Stations).ToList();
                var replacement = new AutoExcavatorUnit(first.Id, first.Label, first.AssignedSpreaderId, first.Spec, contour, stations, opts);
                replacement.SyncGround(store);
                Excavators[0] = replacement;
                RebuildAutoTopology(store, net);
            }
            return (contour, faceRight);
        }

        /// <summary>
        /// Places or relocates a contour-aligned dump bench (Kippstrossenband + Absetzer) at <paramref name="point"/>,
        /// oriented downhill into the pit void for Tiefschuettung (or level for Hochschuettung).
        /// </summary>
        public (List<Vector2> dumpLine, bool dumpRight) RelocateSpreader(
            DgmTileStore store, ConveyorNetwork net, Vector2 point, DumpMode? mode = null)
        {
            var straightLine = BuildLevelDumpBenchLine(store, point, 440f);
            Vector2 segDir = straightLine[1] - straightLine[0];
            Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
            Vector2 mid = 0.5f * (straightLine[0] + straightLine[1]);
            bool dumpRight = ChooseLevelDumpSide(store, mid, rightSide, mode == DumpMode.Hochschuettung);

            if (HasMachines && Spreaders.Count > 0 && net != null) {
                var (sid, label, agent, _) = Spreaders[0];
                if (mode.HasValue) {
                    agent.Mode = mode.Value;
                    agent.TargetLiftM = mode.Value == DumpMode.Hochschuettung ? 10.0 : 0.0;
                }
                agent.DumpToRight = dumpRight;
                RebuildAutoTopology(store, net, overrideSpreader0Line: straightLine);
                if (net.DumpBenchBySpreaderId.TryGetValue(sid, out var newBench)) {
                    agent.ResetToConveyor(store, newBench);
                    net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                    Spreaders[0] = (sid, label, agent, newBench);
                }
            }
            return (straightLine, dumpRight);
        }

        void RebuildAutoTopology(DgmTileStore store, ConveyorNetwork net, List<Vector2> overrideSpreader0Line = null)
        {
            var excInputs = Excavators.Select(e => (e.Id, e.Pos, (IReadOnlyList<Vector2>)e.BenchLine, e.Options.FaceRight)).ToList();
            var spInputs = new List<(string id, IReadOnlyList<Vector2> dumpLine)>();
            for (int j = 0; j < Spreaders.Count; ++j) {
                var (sid, _, _, bench) = Spreaders[j];
                IReadOnlyList<Vector2> pts = (j == 0 && overrideSpreader0Line != null)
                    ? overrideSpreader0Line
                    : (bench?.Points ?? new List<Vector2>());
                spInputs.Add((sid, pts));
            }
            Vector2? bv = net.Bandverteiler?.Position;
            Vector2? cb = net.CoalBunker?.Position;
            net.BuildMultiTopology(store, excInputs, spInputs, cb, bv);
            for (int j = 0; j < Spreaders.Count; ++j) {
                var (sid, label, agent, _) = Spreaders[j];
                if (net.DumpBenchBySpreaderId.TryGetValue(sid, out var newBench)) {
                    agent.RefreshBenchPlanum(store, newBench);
                    agent.SyncPoseFromBsw(store, newBench);
                    net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                    Spreaders[j] = (sid, label, agent, newBench);
                }
            }
            foreach (var ex in Excavators) {
                ex.SyncGround(store);
                net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
            }
        }

        /// <summary>
        /// Builds a straight, strictly level Kippstrossenband (dump bench conveyor) through <paramref name="seed"/>
        /// by sweeping 18 straight orientations and marching outward only while elevation stays within
        /// +/- <paramref name="maxHeightDevM"/> and terrain slope stays &lt;= <paramref name="maxSlopeDeg"/>,
        /// so a crawler-mounted spreader never climbs or descends a bench slope.
        /// </summary>
        public static List<Vector2> BuildLevelDumpBenchLine(
            DgmTileStore store,
            Vector2 seed,
            float desiredLenM = 440f,
            float maxHeightDevM = 3.5f,
            float maxSlopeDeg = 7.0f)
        {
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            Vector2 s = new Vector2(Math.Clamp(seed.X, 80f, w - 80f), Math.Clamp(seed.Y, 80f, h - 80f));
            if (store == null) return new List<Vector2> { s - new Vector2(desiredLenM * 0.5f, 0f), s + new Vector2(desiredLenM * 0.5f, 0f) };

            float seedZ = store.SampleHeight(s.X, s.Y);
            float halfMax = MathF.Max(60f, desiredLenM * 0.5f);
            const float stepM = 15f;

            (Vector2 a, Vector2 b, float len) Search(float hTol, float sDeg)
            {
                double maxTan = Math.Tan(sDeg * Math.PI / 180.0);
                Vector2 bestA = s, bestB = s;
                float bestLen = -1f;
                for (int k = 0; k < 18; ++k) {
                    float ang = k * (MathF.PI / 18f);
                    var dir = new Vector2(MathF.Cos(ang), MathF.Sin(ang));
                    float Walk(float sign)
                    {
                        float dist = 0f;
                        for (float d = stepM; d <= halfMax; d += stepM) {
                            Vector2 p = s + dir * (sign * d);
                            if (p.X < 70f || p.Y < 70f || p.X > w - 70f || p.Y > h - 70f) break;
                            float z = store.SampleHeight(p.X, p.Y);
                            if (MathF.Abs(z - seedZ) > hTol) break;
                            if (store.Gradient(p.X, p.Y, 10.0) > maxTan) break;
                            dist = d;
                        }
                        return dist;
                    }
                    float dPos = Walk(1f), dNeg = Walk(-1f);
                    float len = dPos + dNeg;
                    if (len > bestLen) {
                        bestLen = len;
                        bestA = s - dir * dNeg;
                        bestB = s + dir * dPos;
                    }
                }
                return (bestA, bestB, bestLen);
            }

            var res = Search(maxHeightDevM, maxSlopeDeg);
            if (res.len < 90f) {
                var relaxed = Search(maxHeightDevM + 2.0f, maxSlopeDeg + 2.5f);
                if (relaxed.len > res.len) res = relaxed;
            }
            if (res.len < 40f) {
                // Tight local shelf: follow exact local contour tangent for a compact 80 m bench
                float zx1 = store.SampleHeight(s.X + 15f, s.Y), zx0 = store.SampleHeight(s.X - 15f, s.Y);
                float zy1 = store.SampleHeight(s.X, s.Y + 15f), zy0 = store.SampleHeight(s.X, s.Y - 15f);
                var g = new Vector2((zx1 - zx0) / 30f, (zy1 - zy0) / 30f);
                var dir = g.LengthSquared() > 1e-6f ? Vector2.Normalize(new Vector2(-g.Y, g.X)) : Vector2.UnitX;
                return new List<Vector2> { s - dir * 40f, s + dir * 40f };
            }
            return new List<Vector2> { res.a, res.b };
        }

        static bool ChooseLevelDumpSide(DgmTileStore store, Vector2 mid, Vector2 rightSide, bool recult)
        {
            float zMid = store.SampleHeight(mid.X, mid.Y);
            float zCrawlR = store.SampleHeight(mid.X + rightSide.X * (float)SpreaderAgent.BridgeLengthM, mid.Y + rightSide.Y * (float)SpreaderAgent.BridgeLengthM);
            float zCrawlL = store.SampleHeight(mid.X - rightSide.X * (float)SpreaderAgent.BridgeLengthM, mid.Y - rightSide.Y * (float)SpreaderAgent.BridgeLengthM);
            bool crawlROk = MathF.Abs(zCrawlR - zMid) <= 6.0f;
            bool crawlLOk = MathF.Abs(zCrawlL - zMid) <= 6.0f;
            if (crawlROk != crawlLOk) return crawlROk;
            float zR = store.SampleHeight(mid.X + rightSide.X * 110f, mid.Y + rightSide.Y * 110f);
            float zL = store.SampleHeight(mid.X - rightSide.X * 110f, mid.Y - rightSide.Y * 110f);
            return recult ? MathF.Abs(zR - zMid) <= MathF.Abs(zL - zMid) : zR <= zL;
        }

        public static List<Vector2> TraceContourLine(DgmTileStore store, Vector2 start, float totalLength, float stepLen)
        {
            var pts = new List<Vector2> { start };
            float targetZ = store.SampleHeight(start.X, start.Y);
            Vector2 cur = start;
            Vector2 prevDir = Vector2.UnitX;
            int steps = Math.Max(2, (int)(totalLength / stepLen));
            float w = (float)store.WidthMetres, h = (float)store.HeightMetres;

            for (int k = 0; k < steps; ++k) {
                float zx1 = store.SampleHeight(cur.X + 20f, cur.Y), zx0 = store.SampleHeight(cur.X - 20f, cur.Y);
                float zy1 = store.SampleHeight(cur.X, cur.Y + 20f), zy0 = store.SampleHeight(cur.X, cur.Y - 20f);
                Vector2 grad = new Vector2((zx1 - zx0) / 40f, (zy1 - zy0) / 40f);
                Vector2 tangent = grad.LengthSquared() > 1e-5f
                    ? Vector2.Normalize(new Vector2(-grad.Y, grad.X))
                    : prevDir;
                if (k > 0 && Vector2.Dot(tangent, prevDir) < 0) tangent = -tangent;
                prevDir = tangent;
                Vector2 next = cur + tangent * stepLen;
                // Gentle pull toward targetZ along gradient
                float errZ = store.SampleHeight(next.X, next.Y) - targetZ;
                if (grad.LengthSquared() > 1e-4f)
                    next -= Vector2.Normalize(grad) * Math.Clamp(errZ * 0.6f, -25f, 25f);
                next = new Vector2(Math.Clamp(next.X, 150f, w - 150f), Math.Clamp(next.Y, 150f, h - 150f));
                pts.Add(next);
                cur = next;
            }
            return pts;
        }
    }
}
