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
        Bandruecken,
        /// <summary> No station of the bench can be reached within the travel grade limit: the machine stands (see <see cref="AutoExcavatorUnit.BlockedReason"/>). </summary>
        Blocked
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
        /// <summary> Largest single strip (bank m3) this excavator has cut. The belt interlock is checked once before each strip, so a queue can exceed its buffer by at most the strips cut after the check. </summary>
        public double MaxStripBankM3 { get; private set; }
        public int CompletedPasses { get; private set; }
        public int BeltShiftCount { get; private set; }
        public double PassCutBankM3 { get; private set; }
        /// <summary> One bench pass (all stations from one end of the bench to the other, ended by the step into the face): bank m3 dug, crawler metres driven, stations worked, sim hours at its end. </summary>
        public readonly struct PassRecord
        {
            public readonly double BankM3, TravelM, EndHours; public readonly int Stations;
            /// <summary> Where the pass time went (hours): machine down (breakdown, shift handover), belt back-pressure (inside the cutting phase), cutting (working, incl. belt waits), positioning and terrace steps, driving, belt shift and dozer waits. </summary>
            public readonly double DownH, BeltBlockedH, CuttingH, PositioningH, DrivingH, BeltShiftWaitH;
            public PassRecord(double b, double t, int n, double h, double down, double blocked, double cutting, double positioning, double driving, double bandruecken)
            { BankM3 = b; TravelM = t; Stations = n; EndHours = h; DownH = down; BeltBlockedH = blocked; CuttingH = cutting; PositioningH = positioning; DrivingH = driving; BeltShiftWaitH = bandruecken; }
        }
        /// <summary> Seconds the machine was working in each phase (indexed by <see cref="ExcavatorPhase"/>) and down; the pass log reports the differences. </summary>
        public double[] PhaseSeconds { get; } = new double[6];
        /// <summary> Bank m3 dug since the pass started, by terrace index of the station (0 = top terrace); the pass log keeps the split of every pass in <see cref="PassTerraceLog"/>. </summary>
        double[] _passTerraceM3 = new double[8];
        public List<double[]> PassTerraceLog { get; } = new List<double[]>();
        double[] _phaseAtPassStart = new double[6]; double _downAtPassStart, _blockedAtPassStart;
        public List<PassRecord> PassLog { get; } = new List<PassRecord>();
        double _passTravelStartM; int _passStations;
        public float BandrueckenDowntimeSeconds { get; set; } = 7200f;
        public ExcavatorPhase Phase { get; private set; } = ExcavatorPhase.Positioning;
        /// <summary> Whether this unit is currently driven by the Auto planner or by the manual ego controller. </summary>
        public ControlMode ControlMode { get; internal set; } = ControlMode.Auto;
        /// <summary> Crawler metres driven while in <see cref="ControlMode.Manual"/> (tracked apart from Auto pass stats). </summary>
        public double ManualTravelM { get; internal set; }
        /// <summary> Bank m3 excavated while in <see cref="ControlMode.Manual"/> (tracked apart from Auto pass stats). </summary>
        public double ManualExcavatedBankM3 { get; internal set; }
        /// <summary> Most recent refusal reason reported by <see cref="ManualExcavatorController"/> (empty when not blocked). </summary>
        public string LastManualRefusalReason { get; internal set; } = "";
        public bool IsCuttingNow => (Phase == ExcavatorPhase.Cutting || ControlMode == ControlMode.Manual) && _activeCuttingContact;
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

        /// <summary> Largest gradient (degrees, over <see cref="TerrainPlanner.GradeBaselineM"/> of travel) the crawlers have driven in this run. Contract: never above <see cref="ExcavatorSpec.MaxTravelGradeDeg"/> plus <see cref="TerrainPlanner.GradeToleranceDeg"/>. </summary>
        /// <summary> false = the dozer work under the machine is skipped (tests of the cutting geometry on prepared ground only) </summary>
        public bool GradeStands { get; set; } = true;
        /// <summary> Haul ramps built for level changes, and the hours the machine waited for the dozers to build roads and ramps (volume / <see cref="TerrainPlanner.EarthworkRateM3PerHour"/>). </summary>
        public int RampsBuilt { get; private set; }
        public double EarthworkWaitHours { get; private set; }
        /// <summary> One entry per dozer wait before a station move (sim hours at the start, target station, what was built: road or ramp, its cut + fill m3, the wait in hours, the straight distance to the station): the long-run trace of where excavators stand idle for earthwork. </summary>
        public List<(double StartH, int Station, string Kind, double EarthM3, double Hours, double DistM)> EarthworkWaitLog { get; } = new();
        public double MaxCrawlerGradeDeg { get; private set; }
        /// <summary> Gradient over the baseline at the latest step, and the largest cross slope across the undercarriage width (degrees) measured at every travel step. </summary>
        public double CurrentGradeDeg { get; private set; }
        /// <summary> Metres driven per 0.5 degree class of longitudinal gradient (bin i = [0.5 i, 0.5 i + 0.5) degrees, the last bin is open) and of cross slope: the distribution over the whole path. </summary>
        public double[] TravelGradeHistM { get; } = new double[HistBins];
        public double[] TravelCrossHistM { get; } = new double[HistBins];
        public const int HistBins = 24;
        public double[] _lastStepDummy;
        public double MaxCrossSlopeDeg { get; private set; }
        /// <summary> Steps in which the continuous check found a crawler gradient or cross slope above the spec limit plus tolerance. The invariant is: this stays 0; a violation stops the machine (<see cref="ExcavatorPhase.Blocked"/>). </summary>
        public int GradeViolations { get; private set; }
        /// <summary> Replans because the ground ahead on the route had become too steep after planning (changed by other machines' earthworks). </summary>
        public int LookAheadReplans { get; private set; }
        /// <summary> How many look-ahead replans the machine may make (0 switches the look-ahead off, which the canary test does to prove the per-step check itself). </summary>
        public int MaxLookAheadReplans { get; set; } = 40;
        public string GradeViolation { get; private set; } = "";
        /// <summary> Height range (m) of the ground under the machine's footprint when the current station started to cut (contract: at most <see cref="StandRangeLimitM"/>). </summary>
        public double LastStandRangeM { get; private set; }
        public double MaxStandRangeM { get; private set; }
        public const double StandRangeLimitM = 1.5;
        /// <summary> where the first stand above the range limit was found (diagnostic) </summary>
        public string WorstStandNote { get; private set; }
        /// <summary> stands that had to be levelled again on arrival because the ground under them had changed since the move was planned </summary>
        public int StandRegrades { get; private set; }
        public double LastRegradeAfterM { get; private set; }
        /// <summary> Stations skipped because no route within the grade limit could be found or built. </summary>
        public int BlockedStations { get; private set; }
        /// <summary> stations refused because the belt network could not be planned to reach them within the belt grade (counted, never silent) </summary>
        public int StandRefusals { get; private set; }
        /// <summary> Strips skipped because every sampled point in the footprint was already at or below <see cref="MiningOptions.TargetSurfaceZ"/> (cut-to-design mode). </summary>
        public int SkippedAirStrips { get; private set; }
        /// <summary> Full bench sweeps completed with zero cut (used to retire un-clippable sloped cut-to-design blocks without live-locking). </summary>
        public int EmptySweepPasses { get; private set; }
        ExactDigWorld _designGridWorld;
        internal void InheritCarryStatsFrom(AutoExcavatorUnit prev)
        {
            if (prev == null) return;
            ExcavatedBankM3 += prev.ExcavatedBankM3;
            SkippedAirStrips += prev.SkippedAirStrips;
            CompletedPasses += prev.CompletedPasses;
            BlockedSeconds += prev.BlockedSeconds;
            WaitingForBudgetSeconds += prev.WaitingForBudgetSeconds;
            MaxStripBankM3 = Math.Max(MaxStripBankM3, prev.MaxStripBankM3);
            if (prev.PassLog.Count > 0) PassLog.AddRange(prev.PassLog);
        }
        public string BlockedReason { get; private set; } = "";
        /// <summary> Length (m) and number of access roads built, and the route of the current travel (null while standing). </summary>
        public int AccessRoadsBuilt { get; private set; }
        public IReadOnlyList<Vector2> CurrentRoute => _route;
        /// <summary> Crawler metres driven. </summary>
        public double TravelledM { get; private set; }
        readonly List<(double arc, double z)> _trail = new List<(double, double)>();
        double _arc;
        List<Vector2> _route;
        int _routeI;
        int _consecutiveBlocked;
        bool _routeIsTravel;
        float[] _routeZ; bool[] _routeZFlagged; double _simSeconds;
        /// <summary> Ground changes found ahead of the machine on its planned route (ground height at planning against now, more than <see cref="GroundChangeLogM"/>). The evidence behind the look-ahead replans. </summary>
        public List<GroundChangeEvent> GroundChangesAhead { get; } = new List<GroundChangeEvent>();
        public const double GroundChangeLogM = 0.25;
        public readonly struct GroundChangeEvent { public readonly double Hours; public readonly Vector2 At; public readonly int RouteIndex; public readonly double DeltaZ; public GroundChangeEvent(double h, Vector2 at, int i, double dz) { Hours = h; At = at; RouteIndex = i; DeltaZ = dz; } }
        List<int> _pendingTouched = new List<int>();
        /// <summary> up/down process of this machine, null while the flow model is not configured or availability is off </summary>
        public MachineAvailability Availability { get; private set; }
        /// <summary> share of the published peak capacity reached while up and not blocked; 1 = nameplate </summary>
        public double PerformanceFactor { get; private set; } = 1.0;
        /// <summary> true while the machine is not allowed to dig because the belts in front of it are full (interlock) </summary>
        public bool IsBlockedDownstream { get; private set; }
        /// <summary> true while the machine is stopped (failure or maintenance) </summary>
        public bool IsDown => Timeline != null ? CurrentDowntime != DowntimeReason.None : Availability != null && !Availability.IsUp;
        /// <summary> Human-readable operating status: reports Manual in ego mode, Down during breakdowns/maintenance, and Blocked on belt interlock. </summary>
        public string StatusLabel => ControlMode == ControlMode.Manual ? "Manual" : IsDown ? "Down" : IsBlockedDownstream ? "Blocked" : Phase.ToString();
        internal bool InterlocksEnabled => _interlocks;
        internal bool HasDigBudget => _digBudgetBankM3 > 0.0 || double.IsInfinity(_digBudgetBankM3);
        internal double DigBudgetBankM3 => _digBudgetBankM3;
        internal double LastStripVolBankM3 => _lastStripVol;
        public double BlockedSeconds { get; private set; }
        /// <summary> R2: dig rate follows the face belt's buffer fill instead of only stopping at full (see Step); off = full rate until the interlock stops it </summary>
        public bool ThrottleToBelt { get; set; } = true;
        /// <summary> R2b (concept doc 9.11): a cut goes onto the face belt at the dig rate (times the throttle) through the network's wheel feed, not as one packet; needs the interlocks </summary>
        public bool WheelFeed { get; set; } = true;
        /// <summary> the buffer fill (fraction) above which the dig rate follows what the face belt takes off </summary>
        public const double ThrottleBandFraction = 0.5;
        /// <summary> time constant (s) of the throttle: the belt's take-off rate is smoothed over it, and the queue is brought back to the band within it </summary>
        public const double ThrottleTimeConstantS = 60.0;
        /// <summary> R2: a throttle factor below this stops the wheel (booked as blocked) </summary>
        public const double ThrottleStopFraction = 0.02;
        bool _faceQueueSeen;
        double _lastFaceQueueBankM3, _enqueuedSinceStepBankM3, _faceDrainBankPerSec, _lastFaceBlockedSeconds;
        /// <summary> rate factor of the last step (1 = full rate) </summary>
        public double LastThrottle { get; private set; } = 1.0;
        /// <summary>R2: what the face belt takes off, as this machine estimates it (bank m3/h, smoothed over <see cref="ThrottleTimeConstantS"/>).</summary>
        public double FaceDrainEstimateBankM3PerHour => _faceDrainBankPerSec * 3600.0;
        /// <summary> dig time lost to throttling, as equivalent full-stop seconds (sum of (1 - factor) x step time) </summary>
        public double ThrottledSeconds { get; private set; }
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
        double _pendingStripNeedBankM3;
        /// <summary> budget (bank m3) the last strip that was cut needed: the budget may keep growing to it, so output capacity is not lost when a strip removed less than it was estimated to (the cap exists to stop hoarding while idle, not while strips do not fit) </summary>
        double _carryNeedBankM3;
        /// <summary> test hook: the dig budget and the strip needs, as if a strip had waited or been cut before </summary>
        internal void SeedBudgetStateForTest(double budgetBankM3, double pendingNeedBankM3, double carryNeedBankM3) { _digBudgetBankM3 = budgetBankM3; _pendingStripNeedBankM3 = pendingNeedBankM3; _carryNeedBankM3 = carryNeedBankM3; }
        /// <summary> measured volume per radian of the last strip cut on this terrace of this stand: the ground samples miss the batter wedge and thin faces, the neighbouring strip does not </summary>
        double _stripDensityBankPerRad; long _stripDensityKey = long.MinValue;
        long StripKey() => ((long)TerraceIndex << 40) ^ ((long)Math.Round(Pos.X) << 20) ^ (long)Math.Round(Pos.Y) ^ ((long)Math.Round(ActiveTerraceFloorZ * 10.0) << 50);
        /// <summary> the sampled volume estimate (without the safety factor) of the strip that was cut last, against <see cref="LastStripBankM3"/> (diagnostics) </summary>
        public double LastStripEstimateBankM3 { get; private set; }
        public double LastStripBankM3 => _lastStripVol;
        /// <summary> simulated seconds this machine waited for its dig budget to cover the narrowest strip of a deep sector (a deep sector cut: no debt, I5) </summary>
        public double WaitingForBudgetSeconds { get; private set; }
        double _lastCapBankPerSec;
        int _slicesSinceBeltShift;
        bool _terracesInitialized;
        /// <summary> the plan-time reach check of the active terrace has run (planned blocks), and its result </summary>
        bool _terraceChecked, _terraceReachable = true;
        /// <summary> terraces skipped whole at plan time because their column-cutter footprint holds ground above the reach top + tolerance (planned blocks) </summary>
        public long UnreachableTerraces { get; private set; }
        /// <summary> highest ground over the active terrace's column-cutter footprint at its plan-time check (planned blocks; NaN before the first check) </summary>
        public double LastTerraceFootprintMaxZ { get; private set; } = double.NaN;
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
            if (!_hasEverPositioned && Stations.Count > 0) GradeStand(store, Pos, store.SampleHeight(Pos.X, Pos.Y));
            Z = store.SampleHeight(Pos.X, Pos.Y);
            if (Stations.Count > 0) {
                Station st = Stations[Math.Clamp(StationIndex, 0, Stations.Count - 1)];
                SetupStationTerraces(store, st, snapPose: !_hasEverPositioned);
            }
        }

        /// <summary> Grades the level stand planum (a disc under the machine) at <paramref name="centre"/> and level <paramref name="z"/>; the dozer work is booked as earthworks of the store. </summary>
        void GradeStand(DgmTileStore store, Vector2 centre, double z)
        {
            if (!GradeStands) return;
            double r = Spec?.StandRadiusM ?? 26.0;
            store.EarthworkTag = "stand";
            var t = store.GradeCorridor(new List<Vector2> { centre }, new List<double> { z }, r, TerrainPlanner.EarthworkTanBatter, TerrainPlanner.EarthworkTanBatter, out _, out _);
            _pendingTouched.AddRange(t);
        }

        /// <summary> Height range (max - min, m) of the terrain under the machine footprint (a disc of half the machine width) around <paramref name="c"/>. </summary>
        public static double FootprintRangeM(DgmTileStore store, Vector2 c, double radiusM)
        {
            double lo = double.MaxValue, hi = double.MinValue;
            for (int ir = 0; ir <= 4; ++ir) {
                double r = radiusM * ir / 4.0;
                int n = ir == 0 ? 1 : 8 * ir;
                for (int k = 0; k < n; ++k) {
                    double a = 2.0 * Math.PI * k / n;
                    double z = store.SampleHeight(c.X + Math.Cos(a) * r, c.Y + Math.Sin(a) * r);
                    lo = Math.Min(lo, z); hi = Math.Max(hi, z);
                }
            }
            return hi - lo;
        }

        void NoteStand(DgmTileStore store)
        {
            LastStandRangeM = FootprintRangeM(store, Pos, (Spec?.Width ?? 46.0) * 0.5);
            MaxStandRangeM = Math.Max(MaxStandRangeM, LastStandRangeM);
            if (LastStandRangeM > StandRangeLimitM + 1e-6 && WorstStandNote == null) WorstStandNote = $"stand {StationIndex + 1}/{Stations.Count} at ({Pos.X:F0},{Pos.Y:F0}) range {LastStandRangeM:F2} m, phase {Phase}, access roads {AccessRoadsBuilt}, ramps {RampsBuilt}, pivot dist {(Stations.Count > 0 ? Vector2.Distance(Pos, Stations[Math.Clamp(StationIndex, 0, Stations.Count - 1)].Pivot) : 0):F1} m";
        }

        void SetupStationTerraces(DgmTileStore store, Station st, bool snapPose)
        {
            // I6 at arrival: the stand was graded when the move was planned, but other machines (spreaders, dozer work, another excavator's cut) may have changed the ground under the pivot since.
            // The dozers level it again before the machine cuts; the work is booked as stand earthwork.
            _consecutiveBlocked = 0;   // a stand reached: the blocked stations before it are history
            if (GradeStands) store.SetStandDisc(Id, Pos, (Spec?.Width ?? 46.0) * 0.5);   // from now on belt grading keeps its hands off the ground under the machine (I6)
            double rangeBefore = FootprintRangeM(store, Pos, (Spec?.Width ?? 46.0) * 0.5);
            if (GradeStands && rangeBefore > StandRangeLimitM) {
                GradeStand(store, Pos, store.SampleHeight(Pos.X, Pos.Y));
                ++StandRegrades;
                LastRegradeAfterM = FootprintRangeM(store, Pos, (Spec?.Width ?? 46.0) * 0.5);
            }
            NoteStand(store);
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
            _pendingStripNeedBankM3 = 0.0; _carryNeedBankM3 = 0.0; _stripDensityKey = long.MinValue;   // a new stand: no wait pending, no neighbour strip
            _terraceChecked = false;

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

        /// <summary> R2b: what the wheel may deliver onto the face belt in a step: dig rate (bank m3/s) x throttle x effective seconds; an unlimited rate delivers all. </summary>
        internal static double WheelFeedWantBankM3(double throttle, double capBankPerSec, double effectiveSeconds)
            => double.IsInfinity(capBankPerSec) ? double.PositiveInfinity : throttle * capBankPerSec * Math.Max(0.0, effectiveSeconds);

        /// <summary> Breakdown/shift schedule of this machine; null = nameplate behaviour (tests, benchmarks). </summary>

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            if (Stations.Count == 0 || store == null) return;
            _simSeconds += simDt;
            foreach (int t in _pendingTouched) touchedTiles.Add(t);
            _pendingTouched.Clear();
            if (Phase == ExcavatorPhase.Blocked) return;
            PhaseSeconds[(int)Phase] += simDt;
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

                if (_route == null && !PlanAdvance(store, st, touchedTiles)) return;
                Vector2 goal = st.Pivot;
                while (_route != null && _routeI < _route.Count - 1 && Vector2.Distance(Pos, _route[_routeI]) < 1.5f) ++_routeI;
                if (_route != null && _routeIsTravel && LookAheadReplans < MaxLookAheadReplans) {
                    // the ground ahead can have changed since the route was planned (other machines' roads, ramps, dump work): look 40 m ahead and replan instead of driving into a step
                    var ahead = new List<Vector2> { Pos };
                    float acc = 0f;
                    for (int k = _routeI; k < _route.Count && acc < 40f; ++k) {
                        acc += Vector2.Distance(ahead[ahead.Count - 1], _route[k]); ahead.Add(_route[k]);
                        if (_routeZ != null && k < _routeZ.Length && !_routeZFlagged[k]) {
                            double dzNow = store.SampleHeight(_route[k].X, _route[k].Y) - _routeZ[k];
                            if (Math.Abs(dzNow) > GroundChangeLogM) { _routeZFlagged[k] = true; GroundChangesAhead.Add(new GroundChangeEvent(_simSeconds / 3600.0, _route[k], k, dzNow)); }
                        }
                    }
                    double lim0 = Spec?.MaxTravelGradeDeg ?? 3.18;
                    if (ahead.Count > 2 && TerrainPlanner.MaxGradeDeg(store, ahead) > lim0 + TerrainPlanner.GradeToleranceDeg) {
                        ++LookAheadReplans; _route = null; _trail.Clear();
                        if (!PlanAdvance(store, st, touchedTiles)) return;
                    }
                }
                if (_route != null && _routeI < _route.Count) goal = _route[_routeI];
                Vector2 diff = goal - Pos;
                float dist = Vector2.Distance(st.Pivot, Pos);
                if (dist > 1.0f) {
                    float desiredYaw = MathF.Atan2(diff.Y, diff.X);
                    float yawDelta = Wrap(desiredYaw - Yaw);
                    float maxTurn = MathF.Max(0.002f, 0.025f * simDt);
                    float appliedYaw = Math.Clamp(yawDelta, -maxTurn, maxTurn);
                    Yaw = Wrap(Yaw + appliedYaw);
                    // Compensate BoomSlew for crawler turn so the 83 m boom stays steady in world space
                    BoomSlew = Wrap(BoomSlew - appliedYaw);

                    float alignFactor = MathF.Max(0.25f, MathF.Cos(MathF.Min(MathF.Abs(yawDelta), MathF.PI * 0.5f)));
                    float stepLen = MathF.Min(diff.Length(), 0.12f * alignFactor * simDt);
                    if (diff.LengthSquared() > 1e-8f) {
                        // invariant I1 at the point of change: a step that would break the grade or cross slope limit is not taken (the route is replanned, or the machine stops)
                        Vector2 cand = Pos + Vector2.Normalize(diff) * stepLen;
                        if (!TravelStepAllowed(store, cand, Vector2.Normalize(diff), stepLen, out string why)) {
                            ++RefusedTravelSteps;
                            if (LookAheadReplans < MaxLookAheadReplans) { ++LookAheadReplans; _route = null; _trail.Clear(); }
                            else { Phase = ExcavatorPhase.Blocked; BlockedReason = "Travel step refused (invariant I1): " + why; }
                            return;
                        }
                        Pos = cand;
                    }
                    Z = store.SampleHeight(Pos.X, Pos.Y);
                    NoteTravel(stepLen);
                    CheckTravelGrade(store, Vector2.Normalize(diff));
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
                _route = null;
                if (_routeIsTravel) _consecutiveBlocked = 0;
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

            // R2: the slew speed follows the belt load as on real excavators (the volume flow on the boom belt sets it): full rate while the face belt's
            // buffer is up to half full; above, the rate the belt takes off (so a belt that keeps up costs no output). The interlock stays as the backstop.
            double throttle = 1.0;
            if (ThrottleToBelt && _interlocks && net != null && !double.IsInfinity(capBankPerSec)) {
                var fs = net.ResolveFaceSegment(Id);
                if (fs != null && fs.BufferBankM3 > 0.0) {
                    // what the face belt can take off, smoothed over a minute: its rated flow while its head runs free (what it took then is only what this
                    // machine gave it, and learning that would throttle the machine down to its own rate); while the next stage holds its head, what it
                    // really took since the last step (the queue then, plus what this machine put in, minus the queue now)
                    double q = fs.QueueBankM3;
                    double rated = fs.CapacityBankM3PerHour / 3600.0;
                    bool headHeld = _faceQueueSeen && fs.BlockedSeconds > _lastFaceBlockedSeconds;
                    if (!_faceQueueSeen) _faceDrainBankPerSec = rated;
                    else if (simDt > 0f) {
                        double took = headHeld ? Math.Max(0.0, _lastFaceQueueBankM3 + _enqueuedSinceStepBankM3 - q) / simDt : rated;
                        _faceDrainBankPerSec += (took - _faceDrainBankPerSec) * Math.Min(1.0, simDt / ThrottleTimeConstantS);
                    }
                    _faceQueueSeen = true; _lastFaceQueueBankM3 = q; _enqueuedSinceStepBankM3 = 0.0; _lastFaceBlockedSeconds = fs.BlockedSeconds;
                    // below half full: full rate. Above: dig what the belt takes, scaled down linearly to zero at a full buffer, so the queue settles back
                    // toward half full while the wheel keeps turning; it stands only when the belt takes nothing or the buffer is full
                    double band = ThrottleBandFraction * fs.BufferBankM3;
                    if (q > band) {
                        double room = Math.Clamp((fs.BufferBankM3 - q) / (fs.BufferBankM3 - band), 0.0, 1.0);
                        throttle = Math.Clamp(_faceDrainBankPerSec * room / capBankPerSec, 0.0, 1.0);
                        if (throttle < ThrottleStopFraction) throttle = 0.0;   // the wheel does not creep: below a few per cent of its rate it stands
                    }
                }
            }
            LastThrottle = throttle;
            double budgetOnEntry = _digBudgetBankM3;   // what was saved up before this step: a belt-full stop keeps it, but adds nothing to it
            if (!double.IsInfinity(capBankPerSec)) {
                if (throttle > 0.0) ThrottledSeconds += (1.0 - throttle) * Math.Max(0.0, _stepEffectiveSeconds);   // a throttle of zero is a stop: booked as blocked below
                double maxReserve = Math.Max(Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0), Math.Max(_pendingStripNeedBankM3, _carryNeedBankM3));   // a strip that needs more than the usual reserve lets the budget grow to its volume
                _digBudgetBankM3 = Math.Max(_digBudgetBankM3, Math.Min(_digBudgetBankM3 + throttle * capBankPerSec * Math.Max(0.0, _stepEffectiveSeconds), maxReserve));   // growth is capped, a budget that was saved up for a big strip is never cut back (the capacity it stands for was not used)
            } else {
                _digBudgetBankM3 = double.PositiveInfinity;
            }

            // the cut reaches from the active terrace floor up to the wheel's reach top (not just to the terrace top): the slices above were cut first (top-down),
            // so this adds only ground they left, and the cut's top never runs under ground the wheel can reach (no roof is planned; see ExactDigWorld.OverhangArea)
            double window = Math.Max(1.0, Math.Max(StationReachTopZ, ActiveTerraceTopZ) - ActiveTerraceFloorZ);
            double rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            double tanB = Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
            if (store.DigMode == DigMode.ExactBoolean) tanB = Math.Min(tanB, store.FaceLimitTan(Pos.X, Pos.Y, ActiveTerraceFloorZ, window));   // exact dig: plan with the face the cut will really leave (invariant I10 clamps it inside the store); the grid dig plans with the configured batter as before
            double deepWin = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double stationFloorZ = Z - deepWin;
            // Step each upper terrace outward along the batter plane so all top-down terraces join seamlessly into a single planar slope at BatterDeg (zero vertical cliff)
            double rTerraceOut = tanB > 0.05
                ? rOut + Math.Clamp((ActiveTerraceFloorZ - stationFloorZ) / tanB, 0.0, MaxTerraceBatterOffsetM)
                : rOut;

            // Advance the cutting front strip-by-strip (~1.4 deg = ~2 m arc at 85 m reach; widens smoothly at high
            // time-lapse / high-capacity specs) cleanly down to ActiveTerraceFloorZ with full depth (no scaleFrac
            // thin-shaving quantization loss) and exact signed capacity accounting.
            float stripRad = double.IsInfinity(_digBudgetBankM3)
                ? MaxStripAngleRadF
                : Math.Clamp(MinStripAngleRadF * (float)Math.Sqrt(Math.Max(1.0, _digBudgetBankM3 / StripWidthReferenceBankM3)), MinStripAngleRadF, MaxStripAngleRadF);
            float airBudgetRad = MathF.Max(stripRad, AirSlewRateRadPerS * simDt);
            int maxStrips = MaxStripsPerStep;

            // planned blocks: the column cutter's top lies ColumnHeadroomM above the highest ground the reach check accepts, so a strip cannot leave a roof
            bool planned = _opts.PlannedBlocks;
            double reachTopZ = Math.Max(StationReachTopZ, ActiveTerraceTopZ);
            double columnWindow = CutBlockPlan.ColumnWindow(ActiveTerraceFloorZ, reachTopZ);
            if (planned && !_terraceChecked) {
                _terraceChecked = true;
                // the footprint of the whole sweep, widened by the strips' own overlap and minimum half arc, holds every strip's footprint
                double half = 0.5 * (hi - lo) + StripOverlapRad + MinStripHalfArcRad;
                var poly = CutBlockPlan.CutterFootprint(Pos.X, Pos.Y, Wrap(Yaw + 0.5f * (lo + hi)), half, half, rIn, rTerraceOut, ActiveTerraceFloorZ, columnWindow, tanB, store.ZMin);
                LastTerraceFootprintMaxZ = poly == null ? double.NegativeInfinity : CutBlockPlan.FootprintMaxZ(store, poly);
                _terraceReachable = LastTerraceFootprintMaxZ <= reachTopZ + CutBlockPlan.ReachToleranceM;
                if (!_terraceReachable) {
                    // not attempted: the face above the reach needs a stand on a higher bench. The sweep counts as done, so the machine steps to the next terrace or station
                    UnreachableTerraces++;
                    store.NoteUnreachableStrip();
                    _cutFrontSlew = _slewDir > 0 ? hi : lo;
                }
            }

            IsBlockedDownstream = false;
            double excavatedBeforeStrips = ExcavatedBankM3;
            // R2b: the wheel delivers what it has cut at its dig rate (times the throttle); while the face buffer is full it stands with the material on it
            bool metered = WheelFeed && _interlocks && net != null;
            if (metered && net.WheelFeedBankM3(Id) > 1e-9) {
                double want = WheelFeedWantBankM3(throttle, capBankPerSec, _stepEffectiveSeconds);
                double moved = net.ReleaseWheelFeed(Id, want);
                _enqueuedSinceStepBankM3 += moved;
                // the part of the step the hopper had no room for is a stop (the wheel stands with material on it)
                if (want > 0.0 && moved < want && net.WheelFeedBankM3(Id) > 1e-9) {
                    double held = double.IsInfinity(want) ? (moved > 0.0 ? 0.0 : 1.0) : 1.0 - moved / want;
                    IsBlockedDownstream = held >= 0.5;
                    if (Timeline == null || _stepEffectiveSeconds > 0.0) BlockedSeconds += held * simDt;
                }
            }
            while (maxStrips-- > 0 && (_digBudgetBankM3 > 0.0 || double.IsInfinity(_digBudgetBankM3))) {
                if (metered && net.WheelFeedBankM3(Id) > 1e-9) break;   // R2b: the next strip waits until the wheel has delivered the last one
                // Interlock: the belt chain in front of the hopper is full, so digging stops until it has room again
                if (_interlocks && net != null && !net.CanAcceptCut(Id)) {
                    IsBlockedDownstream = true;
                    if (Timeline == null || _stepEffectiveSeconds > 0.0) BlockedSeconds += simDt; // a Timeline stop is booked as a stop, not also as blocked
                    if (!double.IsInfinity(capBankPerSec))
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, Math.Max(capBankPerSec * 2.0, budgetOnEntry)); // no hoarding of dig capacity while the belt is full (a stopped wheel earns none), but what was saved up before is kept
                    break;
                }
                bool reachedEnd = (_slewDir > 0 && _cutFrontSlew >= hi - 1e-4f) || (_slewDir < 0 && _cutFrontSlew <= lo + 1e-4f);
                if (reachedEnd) break;

                float prevFront = _cutFrontSlew;
                float nextFront, a0, a1, midWorld, halfArc;
                float stripThis = stripRad;
                // I5 at the state change: the strip is sized to what the wheel can cut by now (budget plus a short reserve): a strip is a slice of the wheel's output, not a block of the whole reach.
                // A strip is narrowed until its estimated volume fits; if even the narrowest does not, the machine waits and the budget grows to the strip's volume (no debt, no ground removed ahead of the wheel)
                bool hasDensity = _stripDensityKey == StripKey();
                bool fits = FitStripToBudget(store, _digBudgetBankM3, capBankPerSec, prevFront, stripRad, lo, hi, rIn, rTerraceOut, columnWindow,
                    hasDensity ? _stripDensityBankPerRad : 0.0, out nextFront, out a0, out a1, out midWorld, out halfArc, out double estNeed, out double predicted);
                LastStripEstimateBankM3 = predicted;
                if (!fits) {
                    _pendingStripNeedBankM3 = estNeed - capBankPerSec * StripReserveS;   // the budget may grow to this before the strip is cut
                    WaitingForBudgetSeconds += simDt;
                    break;
                }
                _pendingStripNeedBankM3 = 0.0;
                _carryNeedBankM3 = double.IsInfinity(estNeed) ? 0.0 : Math.Max(0.0, estNeed - (double.IsInfinity(capBankPerSec) ? 0.0 : capBankPerSec * StripReserveS));

                double[] before = (double[])store.RemovedByClass.Clone();
                // If the outer edge of this strip reaches into ground higher than the wheel's reach, pull the outer
                // radius back before the wall instead of skipping the whole angular wedge (which would leave uncut
                // noses or thin radial fins). Skip only when even the inner clearance would overhang.
                // Applies to all dig modes so HeightGrid and ExactBoolean share the same safe-reach plan.
                double removed = 0.0;
                List<int> cutTiles;
                double rCutOut;
                bool pulledBack = false;
                double cutFloorZ = ActiveTerraceFloorZ;
                double cutWindow = window;
                double cutColumnWindow = columnWindow;
                if (_opts.TargetSurfaceZ != null) {
                    if (store.ExactWorld != null) _designGridWorld = null;
                    else _designGridWorld ??= new ExactDigWorld(store);
                    var stripPoly = CutBlockPlan.CutterFootprint(Pos.X, Pos.Y, midWorld, halfArc, halfArc, rIn, rTerraceOut,
                        ActiveTerraceFloorZ, planned ? columnWindow : window, tanB, store.ZMin);
                    bool hasCut = CutToDesignSchedule.ClipFloorToDesign(store, stripPoly, _opts.TargetSurfaceZ,
                        ActiveTerraceFloorZ, _opts.TargetFloorToleranceM, out cutFloorZ, out _, out _, _designGridWorld);
                    if (!hasCut) {
                        SkippedAirStrips++;
                        float stepRad = MathF.Abs(nextFront - prevFront);
                        _stripStartSlew = prevFront;
                        _cutFrontSlew = nextFront;
                        _lastStripVol = 0.0;
                        airBudgetRad -= stepRad;
                        if (airBudgetRad <= 0f) break;
                        continue;
                    }
                    cutWindow = Math.Max(0.5, window + ActiveTerraceFloorZ - cutFloorZ);
                    cutColumnWindow = CutBlockPlan.ColumnWindow(cutFloorZ, reachTopZ);
                }

                if (planned) {
                    // the terrace passed its reach check: the column cutter takes the whole strip, nothing is pulled back. A refusal here is the backstop firing
                    // (the plan-time check missed ground), counted in RefusedCuts like any other refusal
                    rCutOut = rTerraceOut;
                    using (SimPerfCensus.Measure("CarveStrip"))
                        cutTiles = store.Carve(Pos.X, Pos.Y, midWorld, halfArc, halfArc, rIn, rCutOut, cutFloorZ, cutColumnWindow, tanB, out removed,
                            maxVolumeM3: double.PositiveInfinity);
                } else {
                    using (SimPerfCensus.Measure("ResolveSafeReach"))
                        rCutOut = ResolveSafeReachWithoutOverhang(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                            rIn, rTerraceOut, cutFloorZ, cutWindow, tanB);
                    if (rCutOut < 0.0) {
                        store.NoteUnreachableStrip();
                        cutTiles = new List<int>();
                    } else {
                        pulledBack = rCutOut < rTerraceOut - 1e-3;
                        using (SimPerfCensus.Measure("CarveStrip"))
                            cutTiles = CarveStripWithPullback(store, Pos.X, Pos.Y, midWorld, halfArc, rIn, ref rCutOut, ref pulledBack,
                                cutFloorZ, cutWindow, tanB, out removed);
                    }
                }

                foreach (int t in cutTiles) touchedTiles.Add(t);

                if (removed > 1.0) { _stripDensityKey = StripKey(); _stripDensityBankPerRad = removed / (2.0 * halfArc); }   // a strip that cut material: the next one of this terrace is predicted from it
                if (removed > 0.05) {
                    if (store.ExactWorld == null) _designGridWorld = null;
                    _activeCuttingContact = true;
                    _stripStartSlew = prevFront;
                    _cutFrontSlew = nextFront;
                    _lastStripVol = removed;
                    if (!double.IsInfinity(_digBudgetBankM3))
                        _digBudgetBankM3 -= removed;

                    ExcavatedBankM3 += removed;
                    if (removed > MaxStripBankM3) MaxStripBankM3 = removed;
                    PassCutBankM3 += removed;
                    _passTerraceM3[Math.Min(7, TerraceIndex)] += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    // coal quality is sampled where the wheel cuts (centroid of the removed ring sector), not at the machine's stand
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? WheelAssay(coalAssayFn, Pos, midWorld, rIn, rCutOut, cutFloorZ, cutWindow)
                        : null;
                    net?.EnqueueCut(delta, Id, AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul, metered);
                    if (!metered) foreach (double v in delta) _enqueuedSinceStepBankM3 += v;
                } else {
                    // Empty air in this strip: glide across at realistic empty-slew speed without hoarding cut budget
                    float stepRad = MathF.Abs(nextFront - prevFront);
                    _stripStartSlew = prevFront;
                    _cutFrontSlew = nextFront;
                    _lastStripVol = 0.0;
                    if (!double.IsInfinity(capBankPerSec))   // no hoarding, but the budget a strip waited for is not thrown away by an empty strip (the next strip of that size fits at once)
                        _digBudgetBankM3 = Math.Min(_digBudgetBankM3, Math.Max(capBankPerSec * 2.0, estNeed - capBankPerSec * StripReserveS));
                    airBudgetRad -= stepRad;
                    if (airBudgetRad <= 0f) break;
                }
            }

            // R2: a throttle of zero means the belt takes nothing off: the wheel stands as if the interlock had stopped it, so it is booked as blocked (status, stall log)
            if (throttle == 0.0 && !IsBlockedDownstream && ExcavatedBankM3 == excavatedBeforeStrips) {
                IsBlockedDownstream = true;
                if (Timeline == null || _stepEffectiveSeconds > 0.0) BlockedSeconds += simDt;
            }

            // Smooth monotonic visual BoomSlew tracking (zero backward jitter while chewing off a strip)
            FinishCuttingStepPostLoop(lo, hi, store, net);
        }

        /// <summary> what <see cref="Step"/> will do in its strip loop this step, as far as it can be known before the step (read-only; see <see cref="TryPlanSpeculativeStep"/>) </summary>
        internal sealed class SpeculativeStepPlan
        {
            public float Lo, Hi;
            public double CapBankPerSec, DigBudgetBankM3;
            public double Window, ColumnWindow, RIn, RTerraceOut, TanB, TanBColumn;
            public bool Planned;
            public float StripRad, AirBudgetRad;
            public ConveyorSegment FaceSegment;
            public double InitialFaceQueueM3, FaceBufferM3;
            public HashSet<long> Envelope;
        }

        /// <summary>
        /// O(1) allocation-free pre-check: true only when this excavator is currently in <see cref="ExcavatorPhase.Cutting"/>,
        /// not blocked downstream, not at sweep end, and will have positive dig budget on this step (i.e. will enter the cutting strip loop).
        /// </summary>
        internal bool WillAttemptCutThisStep(float simDt, ConveyorNetwork net)
        {
            if (ControlMode == ControlMode.Manual) return false;
            if (Stations.Count == 0 || Phase != ExcavatorPhase.Cutting || !_terracesInitialized || _cooldown > 0f) return false;
            if (Timeline != null) {
                if (Timeline.ReasonAt(_simClock) != DowntimeReason.None) return false;
            } else if (Availability != null && !Availability.IsUp) {
                return false;
            }
            if (_interlocks && net != null && !net.CanAcceptCut(Id)) return false;
            if (WheelFeed && _interlocks && net != null && net.WheelFeedBankM3(Id) > 1e-9) return false;   // R2b: no strip while the wheel still delivers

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
                double maxReserve = Math.Max(Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0), Math.Max(_pendingStripNeedBankM3, _carryNeedBankM3));   // a strip that needs more than the usual reserve lets the budget grow to its volume
                double projected = Math.Min(_digBudgetBankM3 + capBankPerSec * Math.Max(0.0, simDt), maxReserve);
                if (projected <= 0.0) return false;
            }
            return true;
        }

        /// <summary>
        /// Read-only forecast of this step's strip loop for an excavator that passed <see cref="WillAttemptCutThisStep"/>: the values <see cref="Step"/> computes before
        /// its loop (budget, window, face slope, reach) and a conservative chunk envelope of every cut the loop can make. Never changes the excavator. Null when the
        /// loop cannot be forecast (a planned terrace whose reach check has not run yet: the check builds chunks of the live world, so it runs in the step itself).
        /// The forecast only decides which cuts are prepared ahead; <see cref="Step"/> itself makes the cuts and uses a prepared one only if it is still valid.
        /// </summary>
        internal SpeculativeStepPlan TryPlanSpeculativeStep(float simDt, DgmTileStore store, ConveyorNetwork net)
        {
            if (store?.Tiles == null || store.ExactWorld == null || Stations.Count == 0) return null;
            if (Phase != ExcavatorPhase.Cutting || !_terracesInitialized || _cooldown > 0f) return null;
            bool planned = _opts.PlannedBlocks;
            if (_opts.TargetSurfaceZ != null) return null;
            if (planned && (!_terraceChecked || !_terraceReachable)) return null;
            Station st = Stations[StationIndex >= Stations.Count ? 0 : StationIndex];

            double effSeconds = Timeline != null ? Timeline.EffectiveSeconds(_simClock, _simClock + Math.Max(0.0, simDt)) : Math.Max(0.0, simDt);
            double capBankPerSec = Spec != null && Spec.CapacityLooseM3PerHour > 0
                ? (Timeline != null ? 1.0 : PerformanceFactor) * Spec.CapacityLooseM3PerHour / (SpreaderAgent.SwellFactor * 3600.0)
                : double.PositiveInfinity;
            double budget = double.PositiveInfinity;
            if (!double.IsInfinity(capBankPerSec)) {
                double maxReserve = Math.Max(Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0), Math.Max(_pendingStripNeedBankM3, _carryNeedBankM3));   // a strip that needs more than the usual reserve lets the budget grow to its volume
                budget = Math.Min(_digBudgetBankM3 + capBankPerSec * Math.Max(0.0, effSeconds), maxReserve);
            }

            // as in Step
            double z = store.SampleHeight(Pos.X, Pos.Y);
            double window = Math.Max(1.0, Math.Max(StationReachTopZ, ActiveTerraceTopZ) - ActiveTerraceFloorZ);
            double rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            double tanB = Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
            if (store.DigMode == DigMode.ExactBoolean) tanB = Math.Min(tanB, store.FaceLimitTan(Pos.X, Pos.Y, ActiveTerraceFloorZ, window));
            double deepWin = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double stationFloorZ = z - deepWin;
            double rTerraceOut = tanB > 0.05
                ? rOut + Math.Clamp((ActiveTerraceFloorZ - stationFloorZ) / tanB, 0.0, MaxTerraceBatterOffsetM)
                : rOut;
            double columnWindow = CutBlockPlan.ColumnWindow(ActiveTerraceFloorZ, Math.Max(StationReachTopZ, ActiveTerraceTopZ));
            // the slope the store's cut uses: Carve clamps it again with its own window (the column window for planned blocks)
            double tanCut = planned ? Math.Min(tanB, store.FaceLimitTan(Pos.X, Pos.Y, ActiveTerraceFloorZ, columnWindow)) : tanB;

            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            float stripRad = double.IsInfinity(budget)
                ? MaxStripAngleRadF
                : Math.Clamp(MinStripAngleRadF * (float)Math.Sqrt(Math.Max(1.0, budget / StripWidthReferenceBankM3)), MinStripAngleRadF, MaxStripAngleRadF);

            float a0 = MathF.Min(lo, hi) - 0.01f;
            float a1 = MathF.Max(lo, hi) + 0.01f;
            double worldA0 = Wrap(Yaw + a0);
            double worldTotal = Math.Min(2.0 * Math.PI, Math.Max(0.02, a1 - a0));
            var faceSeg = net?.ResolveFaceSegment(Id);
            return new SpeculativeStepPlan {
                Lo = lo, Hi = hi,
                CapBankPerSec = capBankPerSec, DigBudgetBankM3 = budget,
                Window = window, ColumnWindow = columnWindow, RIn = rIn, RTerraceOut = rTerraceOut, TanB = tanB, TanBColumn = tanCut,
                Planned = planned,
                StripRad = stripRad, AirBudgetRad = MathF.Max(stripRad, AirSlewRateRadPerS * simDt),
                FaceSegment = faceSeg,
                InitialFaceQueueM3 = faceSeg?.QueueBankM3 ?? 0.0,
                FaceBufferM3 = faceSeg?.BufferBankM3 ?? double.PositiveInfinity,
                // every cut of the loop lies in the sweep [lo, hi] out to rTerraceOut, with the larger window and the flatter slope (the farther batter reach)
                Envelope = store.ExactWorld.ComputeSweepChunkEnvelope(Pos.X, Pos.Y, worldA0, worldTotal, rIn, rTerraceOut, ActiveTerraceFloorZ,
                    Math.Max(window, planned ? columnWindow : window), Math.Min(tanB, tanCut))
            };
        }

        /// <summary>
        /// Thread-safe, read-only: prepares the exact cuts the strip loop of <see cref="Step"/> is forecast to make this step (the same strip arithmetic, reach
        /// pullback and refusal retries), each against a private overlay holding the excavator's earlier forecast strips. Changes nothing shared; the results
        /// are offered to <see cref="ExactDigWorld.OfferSpeculativeCut"/>. A wrong forecast costs time only: <see cref="Step"/> uses a prepared cut only if its
        /// arguments are the same bit for bit and everything it read is unchanged.
        /// </summary>
        internal List<ExactDigWorld.PreparedExactCut> PrepareSpeculativeCuts(SpeculativeStepPlan plan, DgmTileStore store, int maxInnerParallelism = -1)
        {
            var result = new List<ExactDigWorld.PreparedExactCut>();
            var ctx = new ExactDigWorld.ParallelCutContext(store, store.ExactWorld);
            var world = store.ExactWorld;
            float cutFront = _cutFrontSlew;
            double digBudget = plan.DigBudgetBankM3;
            float airBudget = plan.AirBudgetRad;
            double localQueueM3 = plan.InitialFaceQueueM3;
            int maxStrips = MaxStripsPerStep;
            var tmpClasses = new double[store.RemovedByClass.Length];
            var cutClasses = new double[store.RemovedByClass.Length];
            double px = Pos.X, py = Pos.Y, floorZ = ActiveTerraceFloorZ;
            double density = _stripDensityBankPerRad; long densityKey = _stripDensityKey;

            while (maxStrips-- > 0 && (digBudget > 0.0 || double.IsInfinity(digBudget))) {
                if (_interlocks && plan.FaceSegment != null && localQueueM3 >= plan.FaceBufferM3) break;
                bool reachedEnd = (_slewDir > 0 && cutFront >= plan.Hi - 1e-4f) || (_slewDir < 0 && cutFront <= plan.Lo + 1e-4f);
                if (reachedEnd) break;

                float prevFront = cutFront;
                // the same strip sizing as Step (the forecast reads the ground and the strip density only); a strip that does not fit ends the forecast, the step waits for its budget
                if (!FitStripToBudget(store, digBudget, plan.CapBankPerSec, prevFront, plan.StripRad, plan.Lo, plan.Hi, plan.RIn, plan.RTerraceOut, plan.ColumnWindow,
                    densityKey == StripKey() ? density : 0.0, out float nextFront, out float a0, out float a1, out float midWorld, out float halfArc, out double fcNeed, out _)) break;

                ExactDigWorld.PreparedExactCut prep = null;
                if (plan.Planned) {
                    prep = world.PrepareCut(ctx, px, py, midWorld, halfArc, halfArc, plan.RIn, plan.RTerraceOut, floorZ, plan.ColumnWindow, plan.TanBColumn, maxInnerParallelism);
                    result.Add(prep);
                } else {
                    double rCutOut = ResolveSafeReachWithoutOverhang(ctx.CellHeight, store, px, py, midWorld, halfArc, halfArc, plan.RIn, plan.RTerraceOut, floorZ, plan.Window, plan.TanB);
                    if (rCutOut >= 0.0) {
                        // as CarveStripWithPullback: a refused cut is retried with the outer radius stepped back
                        prep = world.PrepareCut(ctx, px, py, midWorld, halfArc, halfArc, plan.RIn, rCutOut, floorZ, plan.Window, plan.TanB, maxInnerParallelism);
                        result.Add(prep);
                        double rBaseOut = rCutOut;
                        for (int pb = 0; prep.Refused && pb < RefusalPullbackStepsM.Length; ++pb) {
                            double nextR = Math.Max(plan.RIn + MinPulledBackWidthM, rBaseOut - RefusalPullbackStepsM[pb]);
                            if (nextR >= rCutOut - MinPullbackProgressM) break;
                            rCutOut = nextR;
                            prep = world.PrepareCut(ctx, px, py, midWorld, halfArc, halfArc, plan.RIn, rCutOut, floorZ, plan.Window, plan.TanB, maxInnerParallelism);
                            result.Add(prep);
                        }
                    }
                }
                // a grid fall-back changes the grid in a way the overlay does not hold: the forecast ends here (the step makes the remaining cuts itself)
                if (prep != null && prep.NeedsGridFallback) break;

                double removed = prep != null && prep.Succeeded ? prep.BookedM3 : 0.0;
                if (removed > 1.0) { densityKey = StripKey(); density = removed / (2.0 * halfArc); }
                if (removed > 0.05) {
                    cutFront = nextFront;
                    if (!double.IsInfinity(digBudget)) digBudget -= removed;
                    if (digBudget > 0.0 && _interlocks && plan.FaceSegment != null && prep.RemovedCol != null) {
                        Array.Clear(cutClasses, 0, cutClasses.Length);
                        for (int ci = 0; ci < prep.Work.Count; ++ci) {
                            if (!prep.Changed[ci] || prep.RemovedCol[ci] == null) continue;
                            foreach (var (rx, ry, zt, zb) in prep.RemovedCol[ci]) {
                                Array.Clear(tmpClasses, 0, tmpClasses.Length);
                                store.AccumulateClasses(rx, ry, zt, zb, tmpClasses);
                                for (int c = 0; c < tmpClasses.Length; ++c) cutClasses[c] += tmpClasses[c] * prep.ColumnAreaM2[ci];
                            }
                        }
                        for (int c = 0; c < cutClasses.Length; ++c)
                            if (cutClasses[c] > 0.01) localQueueM3 += cutClasses[c];
                    }
                } else {
                    float stepRad = MathF.Abs(nextFront - prevFront);
                    cutFront = nextFront;
                    if (!double.IsInfinity(plan.CapBankPerSec))
                        digBudget = Math.Min(digBudget, Math.Max(plan.CapBankPerSec * 2.0, fcNeed - plan.CapBankPerSec * StripReserveS));
                    airBudget -= stepRad;
                    if (airBudget <= 0f) break;
                }
            }
            return result;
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
                              && _digBudgetBankM3 >= -0.05
                              && (net == null || net.WheelFeedBankM3(Id) <= 1e-9);   // R2b: the sweep ends when the wheel has delivered its last strip
            if (finishedSweep) {
                BoomSlew = Math.Clamp(_cutFrontSlew, lo, hi);
                _slewDir = -_slewDir;

                if (TerraceIndex + 1 < TerraceCount) {
                    // Step DOWN to the next horizontal terrace (Scheibe) at the same station
                    TerraceIndex++;
                    ActiveTerraceTopZ = ActiveTerraceFloorZ;
                    ActiveTerraceFloorZ = _terraceFloors[TerraceIndex];
                    _terraceChecked = false;
                    _cutFrontSlew = BoomSlew;
                    _stripStartSlew = BoomSlew;
                    _lastStripVol = 0.0;
                    Phase = ExcavatorPhase.SteppingTerrace;
                } else {
                    // All top-down terraces finished at this station -> advance to the next station along the bench
                    ++_passStations;
                    int nextIdx = StationIndex + _stationDir;
                    float extraDowntime = 0f;
                    if (nextIdx < 0 || nextIdx >= Stations.Count) {
                        _stationDir = -_stationDir;
                        if (PassCutBankM3 > 0.1 && BenchLine.Count >= 2 && Stations.Count >= 2) {
                            // Pendelbetrieb: step one exact CutDepth into the freshly cut face and reverse along the bench
                            // a pass that could not move the line (the face was not cut back) is counted apart: it neither counts towards a belt shift nor hides as work done
                            if (AdvanceSliceIntoFace(store) > 0f) _slicesSinceBeltShift++; else ++EmptyAdvancePasses;
                            PassLog.Add(new PassRecord(PassCutBankM3, TravelledM - _passTravelStartM, _passStations, _simSeconds / 3600.0,
                                (DownSeconds - _downAtPassStart) / 3600.0, (BlockedSeconds - _blockedAtPassStart) / 3600.0,
                                (PhaseSeconds[(int)ExcavatorPhase.Cutting] - _phaseAtPassStart[(int)ExcavatorPhase.Cutting]) / 3600.0,
                                (PhaseSeconds[(int)ExcavatorPhase.Positioning] + PhaseSeconds[(int)ExcavatorPhase.SteppingTerrace] - _phaseAtPassStart[(int)ExcavatorPhase.Positioning] - _phaseAtPassStart[(int)ExcavatorPhase.SteppingTerrace]) / 3600.0,
                                (PhaseSeconds[(int)ExcavatorPhase.Advancing] - _phaseAtPassStart[(int)ExcavatorPhase.Advancing]) / 3600.0,
                                (PhaseSeconds[(int)ExcavatorPhase.Bandruecken] - _phaseAtPassStart[(int)ExcavatorPhase.Bandruecken]) / 3600.0));
                            Array.Copy(PhaseSeconds, _phaseAtPassStart, PhaseSeconds.Length); _downAtPassStart = DownSeconds; _blockedAtPassStart = BlockedSeconds;
                            _passTravelStartM = TravelledM; _passStations = 0;
                            PassTerraceLog.Add(_passTerraceM3); _passTerraceM3 = new double[8];
                            PassCutBankM3 = 0.0;
                            int slicesPerShift = Math.Clamp((int)MathF.Ceiling(8f / MathF.Max(2f, _opts.CutDepth)), 2, 3);
                            if (_slicesSinceBeltShift >= slicesPerShift) {
                                PerformBandruecken(store, net, (float)_advancedSinceBeltShiftM);   // by what the line really advanced, not the nominal depth
                                _advancedSinceBeltShiftM = 0.0;
                                CompletedPasses++;
                                BeltShiftCount++;
                                _slicesSinceBeltShift = 0;
                                extraDowntime = BandrueckenDowntimeSeconds;
                            }
                            nextIdx = Math.Clamp(StationIndex, 0, Stations.Count - 1);
                        } else {
                            if (PassCutBankM3 <= 0.1 || Stations.Count < 2) EmptySweepPasses++;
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

        /// <summary> Where the bucket wheel digs when the boom points along the world angle <paramref name="worldAngle"/>: the quality of the coal is sampled here, not at the stand. </summary>
        public Vector2 WheelPoint(float worldAngle)
        {
            double reach = Spec?.Reach ?? 85.0;
            return new Vector2(Pos.X + (float)(Math.Cos(worldAngle) * reach), Pos.Y + (float)(Math.Sin(worldAngle) * reach));
        }

        /// <summary> Travel steps refused before they were taken because they would have broken the grade or cross slope limit (invariant I1). </summary>
        public int RefusedTravelSteps { get; private set; }

        /// <summary> Invariant I1 before the step: the gradient over the baseline and the cross slope at the new position stay within the spec limit plus tolerance. Changes no state. </summary>
        internal bool TravelStepAllowed(DgmTileStore store, Vector2 newPos, Vector2 dir, float stepLen, out string why)
        {
            why = "";
            double lim = Spec?.MaxTravelGradeDeg ?? 3.18, crossLim = Spec?.MaxTravelCrossSlopeDeg ?? lim, tol = TerrainPlanner.GradeToleranceDeg;
            double zNew = store.SampleHeight(newPos.X, newPos.Y), arcNew = _arc + stepLen;
            double baseline = TerrainPlanner.GradeBaselineM;
            // the grade is measured against the trail 0.5 to 1 baseline back; right after a replan the trail is empty or short, so the machine's present position counts as its newest trail point
            // and, when no point lies in that window, the farthest point at least a quarter baseline back is used (a steep step right after a replan is no longer unchecked)
            double bestDs = -1.0, bestZ = 0.0; bool inWindow = false; string reason = "";
            void Consider(double arc, double z)
            {
                double ds = arcNew - arc;
                if (ds > baseline + 1e-9 || ds < baseline * 0.25) return;
                bool win = ds >= baseline * 0.5;
                if (win) {
                    inWindow = true;
                    double g = Math.Atan(Math.Abs(zNew - z) / ds) * 180.0 / Math.PI;
                    if (g > lim + tol && reason.Length == 0) reason = $"gradient {g:F2} deg over {ds:F1} m (limit {lim:F2})";
                } else if (ds > bestDs) { bestDs = ds; bestZ = z; }
            }
            for (int i = 0; i < _trail.Count; ++i) Consider(_trail[i].arc, _trail[i].z);
            Consider(_arc, Z);
            if (reason.Length > 0) { why = reason; return false; }
            if (!inWindow && bestDs > 0.0) {
                double g = Math.Atan(Math.Abs(zNew - bestZ) / bestDs) * 180.0 / Math.PI;
                if (g > lim + tol) { why = $"gradient {g:F2} deg over {bestDs:F1} m (limit {lim:F2})"; return false; }
            }
            double cross = TerrainPlanner.CrossSlopeDegAt(store, newPos, new Vector2(-dir.Y, dir.X), Spec?.Width ?? 46.0);
            if (cross > crossLim + tol) { why = $"cross slope {cross:F2} deg (limit {crossLim:F2})"; return false; }
            return true;
        }

        /// <summary>
        /// Checks <see cref="RecentTravel"/> against <paramref name="newPos"/> over [0.5 * baseline, baseline] so
        /// <see cref="MineInvariants.CrawlerGradeOnTheGround"/> cannot be violated by a manual move.
        /// </summary>
        internal bool RecentTravelStepAllowed(DgmTileStore store, Vector2 newPos, float stepLen, out string why)
        {
            why = "";
            if (store == null || _recentTravel.Count == 0) return true;
            double lim = Spec?.MaxTravelGradeDeg ?? 3.18;
            double tol = TerrainPlanner.GradeToleranceDeg;
            double baseline = TerrainPlanner.GradeBaselineM;
            double arcNew = _arc + stepLen;
            double zNew = store.SampleHeight(newPos.X, newPos.Y);
            for (int i = 0; i < _recentTravel.Count; ++i) {
                double ds = arcNew - _recentTravel[i].arc;
                if (ds < baseline * 0.5 || ds > baseline + 1e-9) continue;
                double zOld = store.SampleHeight(_recentTravel[i].pos.X, _recentTravel[i].pos.Y);
                double g = Math.Atan(Math.Abs(zNew - zOld) / ds) * 180.0 / Math.PI;
                if (g > lim + tol) {
                    why = $"recent-travel grade {g:F2} deg over {ds:F1} m (limit {lim:F2})";
                    return false;
                }
            }
            return true;
        }

        internal void AdvanceManualClock(float simDt, DgmTileStore store, bool ignoreBreakdowns, out double effSeconds, out bool isDown)
        {
            _simSeconds += simDt;
            double clock0 = _simClock;
            _simClock += Math.Max(0.0, simDt);
            if (Timeline != null) {
                var used = Timeline.Account(clock0, _simClock);
                TimeUse.Add(used);
                effSeconds = ignoreBreakdowns ? Math.Max(0.0, simDt) : used.EffectiveSeconds;
                isDown = !ignoreBreakdowns && used.EffectiveSeconds <= 0.0 && simDt > 0f;
            } else {
                effSeconds = Math.Max(0.0, simDt);
                bool availUp = Availability == null || simDt <= 0f || Availability.Advance(simDt);
                isDown = !ignoreBreakdowns && !availUp;
            }
            _stepEffectiveSeconds = effSeconds;
            Z = store.SampleHeight(Pos.X, Pos.Y);
            if (!_terracesInitialized) {
                double high = _opts.Kind == CutKind.Deep ? 0.0 : _opts.HighWindow;
                StationReachTopZ = Z + high;
                ActiveTerraceFloorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
                ActiveTerraceTopZ = StationReachTopZ;
            }
        }

        internal void NoteManualRefusedTravel() => ++RefusedTravelSteps;

        internal void ApplyManualTravel(DgmTileStore store, Vector2 candPos, float candYaw, float dYaw, float stepLen, Vector2 heading)
        {
            store.ClearStandDisc(Id);
            Yaw = candYaw;
            BoomSlew = Wrap(BoomSlew - dYaw);
            Pos = candPos;
            Z = store.SampleHeight(Pos.X, Pos.Y);
            double high = _opts.Kind == CutKind.Deep ? 0.0 : _opts.HighWindow;
            StationReachTopZ = Z + high;
            NoteTravel(stepLen);
            ManualTravelM += stepLen;
            double cross = TerrainPlanner.CrossSlopeDegAt(store, Pos, new Vector2(-heading.Y, heading.X), Spec?.Width ?? 46.0);
            if (cross > MaxCrossSlopeDeg) MaxCrossSlopeDeg = cross;
            TravelCrossHistM[Math.Min(HistBins - 1, (int)(cross / 0.5))] += stepLen;
        }

        internal void ApplyManualInPlaceTurn(float candYaw, float dYaw)
        {
            Yaw = candYaw;
            BoomSlew = Wrap(BoomSlew - dYaw);
        }

        internal void ApplyManualBoomPitch(float pitchRad, double floorZ)
        {
            BoomPitch = pitchRad;
            ActiveTerraceFloorZ = floorZ;
            double high = _opts.Kind == CutKind.Deep ? 0.0 : _opts.HighWindow;
            StationReachTopZ = Z + high;
            ActiveTerraceTopZ = Math.Max(StationReachTopZ, floorZ + 1.0);
        }

        internal void ApplyManualBoomSlew(float slewRad)
        {
            BoomSlew = slewRad;
            _cutFrontSlew = slewRad;
            _stripStartSlew = slewRad;
        }

        internal void SetManualCuttingState(bool activeContact, bool blockedDownstream)
        {
            _activeCuttingContact = activeContact;
            IsBlockedDownstream = blockedDownstream;
        }

        internal void SpinManualWheel(float realDt, float simDt, bool cutting)
        {
            if (cutting)
                WheelSpin -= MathF.Min(realDt * 7.5f, MathF.Max(realDt * 1.1f, simDt * 0.35f));
            else
                WheelSpin -= MathF.Min(realDt * 1.2f, MathF.Max(realDt * 0.25f, simDt * 0.08f));
        }

        internal void SyncPoseFromEgoHandoff(DgmTileStore store, EgoPoseHandoff pose)
        {
            if (pose == null || store == null) return;
            float dist = Vector2.Distance(Pos, pose.Pos);
            if (dist > 1e-4f) {
                store.ClearStandDisc(Id);
                Pos = pose.Pos;
                Z = store.SampleHeight(Pos.X, Pos.Y);
                double high = _opts.Kind == CutKind.Deep ? 0.0 : _opts.HighWindow;
                StationReachTopZ = Z + high;
                NoteTravel(dist);
                ManualTravelM += dist;
            }
            Yaw = pose.Yaw;
            ApplyManualBoomSlew(pose.BoomSlew);
            ApplyManualBoomPitch(pose.BoomPitch, ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, pose.BoomPitch));
            WheelSpin = pose.WheelSpin;
        }

        internal void ApplyManualPoseForQueuedCut(DgmTileStore store, Vector2 pos, float yaw, float boomPitch, double floorZ)
        {
            Pos = pos;
            Z = store.SampleHeight(Pos.X, Pos.Y);
            Yaw = yaw;
            ApplyManualBoomPitch(boomPitch, floorZ);
        }

        internal SimBackgroundPlanner BackgroundPlanner { get; set; }

        internal void ReplenishManualDigBudget(double capBankPerSec, double effSeconds, float simDt)
        {
            _lastCapBankPerSec = capBankPerSec;
            if (!double.IsInfinity(capBankPerSec)) {
                double maxReserve = Math.Max(capBankPerSec * Math.Max(1.0, simDt) * 1.25, capBankPerSec * 15.0);
                _digBudgetBankM3 = Math.Min(_digBudgetBankM3 + capBankPerSec * Math.Max(0.0, effSeconds), maxReserve);
            } else {
                _digBudgetBankM3 = double.PositiveInfinity;
            }
        }

        internal void NoteManualBeltBlocked(float simDt, double effSeconds, double capBankPerSec)
        {
            if (Timeline == null || effSeconds > 0.0) BlockedSeconds += simDt;
            if (!double.IsInfinity(capBankPerSec))
                _digBudgetBankM3 = Math.Min(_digBudgetBankM3, capBankPerSec * 2.0);
        }

        /// <summary>
        /// Ensures manual cut geometry (<see cref="ActiveTerraceFloorZ"/>, <see cref="StationReachTopZ"/>,
        /// <see cref="ActiveTerraceTopZ"/>) is synced from live <see cref="Z"/> and <see cref="BoomPitch"/> when
        /// taking over a unit before Auto Mode has initialized terraces (e.g. during Positioning or Bandruecken).
        /// </summary>
        internal void EnsureManualGeometryInitialized()
        {
            double high = _opts.Kind == CutKind.Deep ? 0.0 : Math.Max(_opts.HighWindow, 1.0);
            double liveReachTop = Z + high;
            if (StationReachTopZ <= Z + 0.5 || ActiveTerraceTopZ <= ActiveTerraceFloorZ + 0.5) {
                double floorZ = ManualExcavatorController.FloorZFromBoomPitch(Spec, Z, BoomPitch);
                ActiveTerraceFloorZ = floorZ;
                StationReachTopZ = liveReachTop;
                ActiveTerraceTopZ = Math.Max(liveReachTop, floorZ + 1.0);
            }
        }

        internal double ManualBatterTan => Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
        internal double ManualMaxDeepM => Math.Max(_opts.DeepWindow, 10.0);
        internal double ManualCutDepthM => _opts.CutDepth;

        internal void ComputeManualStripGeometry(DgmTileStore store, out double floorZ, out double window, out double rIn, out double rTerraceOut, out double tanB)
        {
            EnsureManualGeometryInitialized();
            double maxDeep = Math.Max(_opts.DeepWindow, 10.0);
            floorZ = Math.Max(ActiveTerraceFloorZ, Z - maxDeep);
            double liveReachTop = Z + (_opts.Kind == CutKind.Deep ? 0.0 : Math.Max(_opts.HighWindow, 1.0));
            window = Math.Max(1.0, Math.Max(Math.Max(StationReachTopZ, ActiveTerraceTopZ), liveReachTop) - floorZ);
            rIn = MiningPlan.ClearanceRadius(_opts);
            double rOut = MiningPlan.OuterRadius(_opts);
            tanB = Math.Tan(_opts.BatterDeg * Math.PI / 180.0);
            if (store.DigMode == DigMode.ExactBoolean)
                tanB = Math.Min(tanB, store.FaceLimitTan(Pos.X, Pos.Y, floorZ, window));
            double deepWin = _opts.Kind == CutKind.High ? 0.0 : _opts.DeepWindow;
            double stationFloorZ = Z - deepWin;
            rTerraceOut = tanB > 0.05
                ? rOut + Math.Clamp((floorZ - stationFloorZ) / tanB, 0.0, MaxTerraceBatterOffsetM)
                : rOut;
            // Below-stand deep cut: only the bucket wheel engages below the stand planum (not the boom truss back to rIn),
            // preventing physically impossible 58 m radial trenches and preserving nameplate capacity (I5) on step 1.
            if (floorZ < Z - 0.1)
                rIn = Math.Max(rIn, rTerraceOut - Math.Max(8.0, (Spec?.Wheel ?? 21.6) * 0.5));
        }

        internal void RecordManualCut(double removed, double capBankPerSec, bool hasMaterial)
        {
            if (hasMaterial && removed > 0.05) {
                _activeCuttingContact = true;
                _lastStripVol = removed;
                if (!double.IsInfinity(_digBudgetBankM3))
                    _digBudgetBankM3 -= removed;
                ExcavatedBankM3 += removed;
                ManualExcavatedBankM3 += removed;
                if (removed > MaxStripBankM3) MaxStripBankM3 = removed;
            } else {
                _lastStripVol = 0.0;
                if (!double.IsInfinity(capBankPerSec))
                    _digBudgetBankM3 = Math.Min(_digBudgetBankM3, capBankPerSec * 2.0);
            }
        }

        /// <summary>
        /// Releases this unit from <see cref="ControlMode.Manual"/> back to <see cref="ControlMode.Auto"/> without teleporting.
        /// Selects the nearest station reachable under the crawler grade limit (I1) and switches to <see cref="ExcavatorPhase.Advancing"/>;
        /// if no station can be reached (e.g., isolated by a cliff), enters <see cref="ExcavatorPhase.Blocked"/> with pose unchanged.
        /// </summary>
        internal bool ResumeAutoFromCurrentPose(DgmTileStore store, HashSet<int> touchedTiles)
        {
            ControlMode = ControlMode.Auto;
            LastManualRefusalReason = "";
            IsBlockedDownstream = false;
            _activeCuttingContact = false;
            _route = null;
            _terracesInitialized = false;
            _consecutiveBlocked = 0;

            if (store == null || Stations.Count == 0) {
                Phase = ExcavatorPhase.Blocked;
                BlockedReason = "No stations available after manual release.";
                return false;
            }

            double limit = Spec?.MaxTravelGradeDeg ?? 3.18;
            double crossLimit = Spec?.MaxTravelCrossSlopeDeg ?? limit;
            double tol = TerrainPlanner.GradeToleranceDeg;
            double width = Spec?.Width ?? 46.0;

            var order = Enumerable.Range(0, Stations.Count)
                .OrderBy(i => Vector2.DistanceSquared(Pos, Stations[i].Pivot))
                .ToList();

            // First pass: find nearest station reachable on existing ground within I1 grade and cross-slope limits (zero earthwork).
            foreach (int idx in order) {
                var st = Stations[idx];
                float dist = Vector2.Distance(Pos, st.Pivot);
                if (dist <= 1.0f) {
                    StationIndex = idx;
                    Phase = ExcavatorPhase.Advancing;
                    BlockedReason = "";
                    return true;
                }
                var r = TerrainPlanner.Plan(store, Pos, st.Pivot, (float)limit, out _, wide: false);
                if (r != null
                    && TerrainPlanner.MaxGradeDeg(store, r) <= limit + tol
                    && TerrainPlanner.MaxCrossSlopeDeg(store, r, width) <= crossLimit + tol) {
                    StationIndex = idx;
                    Phase = ExcavatorPhase.Advancing;
                    BlockedReason = "";
                    return true;
                }
            }

            // Second pass: try PlanAdvance (access road / ramp with automatic rollback on failure) on up to 3 nearest stations.
            var touched = touchedTiles ?? new HashSet<int>();
            int tried = 0;
            foreach (int idx in order) {
                if (tried++ >= 3) break;
                StationIndex = idx;
                if (PlanAdvance(store, Stations[idx], touched)) {
                    Phase = ExcavatorPhase.Advancing;
                    BlockedReason = "";
                    return true;
                }
                if (Phase == ExcavatorPhase.Bandruecken && _route != null) {
                    // PlanAdvance designed a valid road/ramp and scheduled dozer cooldown.
                    BlockedReason = "";
                    return true;
                }
            }

            // Cliff / unreachable case: never teleport — enter Blocked with pose strictly unchanged.
            _route = null;
            Phase = ExcavatorPhase.Blocked;
            BlockedReason = $"No reachable station within {limit:F1} deg grade limit after manual release.";
            return false;
        }

        void NoteTravel(float stepLen)
        {
            if (stepLen <= 0f) return;
            _arc += stepLen;
            TravelledM += stepLen;
            _recentTravel.Add((_arc, Pos));
            while (_recentTravel.Count > 2 && _arc - _recentTravel[0].arc > 2.0 * TerrainPlanner.GradeBaselineM + 2.0) _recentTravel.RemoveAt(0);
            _trail.Add((_arc, Z));
            while (_trail.Count > 2 && _arc - _trail[0].arc > TerrainPlanner.GradeBaselineM * 1.5) _trail.RemoveAt(0);
            double cur = 0.0;
            for (int i = 0; i < _trail.Count; ++i) {
                double ds = _arc - _trail[i].arc;
                if (ds < TerrainPlanner.GradeBaselineM * 0.5 || ds > TerrainPlanner.GradeBaselineM + 1e-9) continue;
                double g = Math.Atan(Math.Abs(Z - _trail[i].z) / ds) * 180.0 / Math.PI;
                cur = Math.Max(cur, g);
                if (g > MaxCrawlerGradeDeg) MaxCrawlerGradeDeg = g;
            }
            CurrentGradeDeg = cur;
            _lastStepLen = stepLen;
            TravelGradeHistM[Math.Min(HistBins - 1, (int)(cur / 0.5))] += stepLen;
        }
        float _lastStepLen;
        readonly List<(double arc, Vector2 pos)> _recentTravel = new List<(double arc, Vector2 pos)>();
        /// <summary> where the machine has just driven (the last two baselines of its path), for the independent grade audit of <see cref="MineInvariants.CrawlerGrade"/> </summary>
        public IReadOnlyList<(double arc, Vector2 pos)> RecentTravel => _recentTravel;

        /// <summary>
        /// Sends the machine to station <paramref name="index"/> now (a relocation: it drives there like between two stations, with route planning, road building and the per-step grade check),
        /// leaving whatever it was doing. Used for moves between distant benches and by the travel coverage scenarios.
        /// </summary>
        public void SkipToStation(int index)
        {
            if (index < 0 || index >= Stations.Count) throw new ArgumentOutOfRangeException(nameof(index));
            StationIndex = index;
            _route = null;
            _terracesInitialized = false;
            _cooldown = 0f;
            if (Phase != ExcavatorPhase.Blocked) Phase = ExcavatorPhase.Advancing;
        }

        /// <summary> Runs at every travel step on the ground as it is now (not as it was when the route was planned): longitudinal gradient and cross slope against the spec limits. </summary>
        void CheckTravelGrade(DgmTileStore store, Vector2 dir)
        {
            double lim = Spec?.MaxTravelGradeDeg ?? 3.18, crossLim = Spec?.MaxTravelCrossSlopeDeg ?? lim, tol = TerrainPlanner.GradeToleranceDeg;
            double cross = TerrainPlanner.CrossSlopeDegAt(store, Pos, new Vector2(-dir.Y, dir.X), Spec?.Width ?? 46.0);
            if (cross > MaxCrossSlopeDeg) MaxCrossSlopeDeg = cross;
            TravelCrossHistM[Math.Min(HistBins - 1, (int)(cross / 0.5))] += _lastStepLen;
            if (CurrentGradeDeg > lim + tol || cross > crossLim + tol) {
                ++GradeViolations;
                GradeViolation = $"gradient {CurrentGradeDeg:F2} deg (limit {lim:F2}), cross slope {cross:F2} deg (limit {crossLim:F2}) at ({Pos.X:F0}, {Pos.Y:F0})";
                Phase = ExcavatorPhase.Blocked;
                BlockedReason = "Grade invariant violated: " + GradeViolation;
            }
        }

        /// <summary>
        /// Plans the crawler travel to the next station and prepares its stand. First the planner looks for a route on the ground as it is; if there is none, a straight access road
        /// with a constant grade below the machine's limit is graded and the stand planum with it. A route is only used if its measured grade keeps the limit; if neither way
        /// works the station is skipped (and counted), and when no station is reachable the machine is <see cref="ExcavatorPhase.Blocked"/>. Returns false when the state changed.
        /// </summary>
        /// <summary> times the earthwork of a planning (stand planum, road, ramp) was taken back because no route within the limits came out of it </summary>
        public int PlanningEarthworkRolledBack { get; private set; }

        /// <summary> the built road or ramp meets the grade limit (as designed and as measured on the built ground) and the cross slope limit at the machine's width </summary>
        bool RouteWithinLimits(DgmTileStore store, List<Vector2> route, double designedMaxGradeDeg, double limit)
            => designedMaxGradeDeg <= limit + TerrainPlanner.GradeToleranceDeg
               && TerrainPlanner.MaxGradeDeg(store, route) <= limit + TerrainPlanner.GradeToleranceDeg
               && TerrainPlanner.MaxCrossSlopeDeg(store, route, Spec?.Width ?? 46.0) <= (Spec?.MaxTravelCrossSlopeDeg ?? limit) + TerrainPlanner.GradeToleranceDeg;

        /// <summary>
        /// Runs one planning attempt that may grade ground (stand planum, road, ramp) as its own edit. When it yields no route the ground and the earthwork books are restored (books first, so the belt repairs the undo has to do
        /// stay booked) and <see cref="PlanningEarthworkRolledBack"/> counts it; the edit is closed even when the attempt throws. Inside an edit of the caller no isolation is possible and the attempt runs as it is.
        /// </summary>
        internal List<Vector2> TryPlanningAttempt(DgmTileStore store, HashSet<int> touchedTiles, Func<(List<Vector2> route, double earthM3)> attempt, out double earthM3)
        {
            earthM3 = 0.0;
            bool recording = store != null && !store.Recording;
            if (!recording) { var r0 = attempt(); earthM3 = r0.route != null ? r0.earthM3 : 0.0; return r0.route; }
            var books = store.SnapshotEarthwork();
            int pendingBefore = _pendingTouched.Count;
            store.BeginEdit("advance");
            (List<Vector2> route, double earthM3) r;
            TerrainEdit made;
            try { r = attempt(); }
            catch {   // an attempt that throws leaves nothing behind either: the edit is closed and taken back with its books, then the exception goes on
                var half = store.EndEdit();
                store.RestoreEarthwork(books);
                if (half != null) foreach (int t in store.Undo(half)) touchedTiles.Add(t);
                if (_pendingTouched.Count > pendingBefore) _pendingTouched.RemoveRange(pendingBefore, _pendingTouched.Count - pendingBefore);
                throw;
            }
            made = store.EndEdit();
            if (r.route == null && made != null) {
                store.RestoreEarthwork(books);
                foreach (int t in store.Undo(made)) touchedTiles.Add(t);
                if (_pendingTouched.Count > pendingBefore) _pendingTouched.RemoveRange(pendingBefore, _pendingTouched.Count - pendingBefore);
                ++PlanningEarthworkRolledBack;
            }
            earthM3 = r.route != null ? r.earthM3 : 0.0;
            return r.route;
        }

        bool PlanAdvance(DgmTileStore store, Station st, HashSet<int> touchedTiles)
        {
            using var _censusPlanAdv = SimPerfCensus.Measure("PlanAdvance");
            double limit = Spec?.MaxTravelGradeDeg ?? 3.18;
            double standR = Spec?.StandRadiusM ?? 26.0;
            // the belt network must be able to reach this stand within the belt grade (hard feasibility with the true limit): else the station is refused, counted per machine, and the planner takes another
            if (store.StandReachable != null && !store.StandReachable(st.Pivot, standR)) {
                ++StandRefusals; store.NoteStandRefusal(Id);
                return SkipStation($"Belt network cannot reach station {StationIndex + 1}/{Stations.Count} within the belt grade");
            }
            double dist = Vector2.Distance(Pos, st.Pivot);
            List<Vector2> route = null;
            double earthM3 = 0.0;
            // invariant (no applied-then-flagged earthwork): each attempt (stand planum + route, access road, ramp) is recorded on its own and taken back, with its books, when it yields no route within the limits;
            // a failed road therefore never stays in the ground beside a ramp that works
            double roadHalfW = Math.Max(14.0, (Spec?.Width ?? 46.0) * 0.5 + 1.0);
            string builtKind = "stand", directFail = "";
            if (dist <= 1.0) {
                route = TryPlanningAttempt(store, touchedTiles, () => {
                    using (SimPerfCensus.Measure("GradeStand"))
                        GradeStand(store, st.Pivot, store.SampleHeight(st.Pivot.X, st.Pivot.Y));
                    return (new List<Vector2> { Pos, st.Pivot }, 0.0);
                }, out earthM3);
            } else {
                route = TryPlanningAttempt(store, touchedTiles, () => {
                    List<Vector2> r;
                    if (BackgroundPlanner == null || !BackgroundPlanner.TryTakeValidRoute(Id, store, Pos, st.Pivot, limit, out r)) {
                        using (SimPerfCensus.Measure("TerrainPlanner.Plan"))
                            r = TerrainPlanner.Plan(store, Pos, st.Pivot, (float)limit, out _, wide: false);
                    }
                    if (r == null) {
                        // diagnosis: ground along the straight line from the stand to the next pivot (max step grade over 10 m, heights at both ends)
                        double zp = store.SampleHeight(st.Pivot.X, st.Pivot.Y), gmax = 0.0, zmin = double.MaxValue, zmax = double.MinValue;
                        int nn = Math.Max(2, (int)(dist / 2.0));
                        for (int q = 0; q <= nn; ++q) {
                            var a = Vector2.Lerp(Pos, st.Pivot, (float)q / nn); double za = store.SampleHeight(a.X, a.Y);
                            zmin = Math.Min(zmin, za); zmax = Math.Max(zmax, za);
                            if (q > 0) { var b = Vector2.Lerp(Pos, st.Pivot, (float)(q - 1) / nn); gmax = Math.Max(gmax, Math.Atan(Math.Abs(za - store.SampleHeight(b.X, b.Y)) / Math.Max(1e-6, dist / nn)) * 180.0 / Math.PI); }
                        }
                        directFail = FormattableString.Invariant($"no path within the grade limit; pivot ground {zp - Z:+0.0;-0.0} m, line ground {zmin - Z:+0.0;-0.0}..{zmax - Z:+0.0;-0.0} m from the stand, steepest 2 m step {gmax:F1} deg");
                        return (null, 0.0);
                    }
                    using (SimPerfCensus.Measure("GradeStand"))
                        GradeStand(store, st.Pivot, store.SampleHeight(st.Pivot.X, st.Pivot.Y));
                    double g = TerrainPlanner.MaxGradeDeg(store, r), xs = TerrainPlanner.MaxCrossSlopeDeg(store, r, Spec?.Width ?? 46.0);
                    if (g > limit + TerrainPlanner.GradeToleranceDeg) { directFail = FormattableString.Invariant($"grade {g:F1} deg after the stand planum (limit {limit:F1})"); return (null, 0.0); }
                    if (xs > (Spec?.MaxTravelCrossSlopeDeg ?? limit) + TerrainPlanner.GradeToleranceDeg) { directFail = FormattableString.Invariant($"cross slope {xs:F1} deg (limit {(Spec?.MaxTravelCrossSlopeDeg ?? limit):F1})"); return (null, 0.0); }
                    return (r, 0.0);
                }, out earthM3);
                if (route == null) {
                    route = TryPlanningAttempt(store, touchedTiles, () => {
                        var _cm = SimPerfCensus.Measure("DesignAccessRoad");
                        var road = TerrainPlanner.DesignAccessRoad(store, Pos, st.Pivot, limit, standR, roadHalfWidthM: roadHalfW, fromZ: Z);
                        _cm.Dispose();
                        if (road == null) return (null, 0.0);
                        _pendingTouched.AddRange(road.TouchedTiles);
                        if (!RouteWithinLimits(store, road.Route, road.MaxGradeDeg, limit)) return (null, 0.0);
                        ++AccessRoadsBuilt; builtKind = "road";
                        return (road.Route, road.CutM3 + road.FillM3);
                    }, out earthM3);
                }
                if (route == null && dist > 200.0) {
                    // a level change: a graded haul ramp that follows the existing slopes and bends where it must (switchbacks)
                    route = TryPlanningAttempt(store, touchedTiles, () => {
                        var _cm = SimPerfCensus.Measure("DesignRamp");
                        var ramp = TerrainPlanner.DesignRamp(store, Pos, st.Pivot, limit, standR, roadHalfW, fromZ: Z);
                        _cm.Dispose();
                        if (ramp == null) return (null, 0.0);
                        _pendingTouched.AddRange(ramp.TouchedTiles);
                        if (!RouteWithinLimits(store, ramp.Route, ramp.MaxGradeDeg, limit)) return (null, 0.0);
                        ++RampsBuilt; builtKind = "ramp";
                        return (ramp.Route, ramp.CutM3 + ramp.FillM3);
                    }, out earthM3);
                }
            }
            foreach (int t in _pendingTouched) touchedTiles.Add(t);
            _pendingTouched.Clear();
            if (route != null) {
                _route = route;
                _routeZ = new float[route.Count]; for (int zi = 0; zi < route.Count; ++zi) _routeZ[zi] = (float)store.SampleHeight(route[zi].X, route[zi].Y);
                _routeZFlagged = new bool[route.Count];
                _routeI = 0;
                _routeIsTravel = TerrainPlanner.PathLength(route) > 3f;
                if (_routeIsTravel) store.ClearStandDisc(Id);   // the machine leaves its stand: belts are no longer pinned to the level it stood at
                _trail.Clear();   // the ground under old trail points may have been regraded since (dozer work): measure the new route from its own steps
                if (earthM3 > 0.0) {
                    // the dozers build the road or ramp first: the machine waits for the volume at the fleet's rate
                    double hours = earthM3 / Math.Max(1.0, TerrainPlanner.EarthworkRateM3PerHour);
                    EarthworkWaitHours += hours;
                    EarthworkWaitLog.Add((_simSeconds / 3600.0, StationIndex, builtKind + (directFail.Length > 0 ? " (direct move refused: " + directFail + ")" : ""), earthM3, hours, dist));
                    _cooldown = (float)(hours * 3600.0);
                    Phase = ExcavatorPhase.Bandruecken;
                    return false;
                }
                return true;
            }
            return SkipStation($"No route within {limit:F0}° to station {StationIndex + 1}/{Stations.Count}");
        }

        /// <summary> no route (or no belt connection) to this station: skip it, never drive across the terrain; the next station in the walking direction, no slice advance, nothing was cut here </summary>
        bool SkipStation(string reason)
        {
            ++BlockedStations;
            ++_consecutiveBlocked;
            BlockedReason = reason;
            if (_consecutiveBlocked >= Math.Max(1, Stations.Count - 1)) {
                Phase = ExcavatorPhase.Blocked;
                return false;
            }
            // the next station in the walking direction (reversing at the ends); no slice advance, nothing was cut here
            int nxt = StationIndex + _stationDir;
            if (nxt < 0 || nxt >= Stations.Count) { _stationDir = -_stationDir; nxt = Math.Clamp(StationIndex + _stationDir, 0, Stations.Count - 1); }
            StationIndex = nxt;
            _route = null;
            return false;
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

        /// <summary>
        /// Radial expansion (m) applied when probing <see cref="ExactDigWorld.CertainlyOverhangs"/> so
        /// sub-metre facets between 1 m DEM cells just outside the nominal sector arc are caught before cutting.
        /// </summary>
        public const double OverhangRadialBufferM = 2.5;

        /// <summary>
        /// Fixed angular expansion (rad, ~1.15 deg, ~1.7 m arc at 85 m reach) applied when probing <see cref="ExactDigWorld.CertainlyOverhangs"/>.
        /// Keeping this buffer constant restores strict monotonicity of the overhang predicate in the outer radius.
        /// </summary>
        public const double OverhangAngularBufferRad = 0.020;

        /// <summary>
        /// Additional radial pullback safety back-off (m) applied when a strip hits ground above reach,
        /// keeping the cut wall clear of the 1 m grid boundary at the foot of a taller bench.
        /// </summary>
        public const double OverhangSafetyBackoffM = 2.0;

        /// <summary>
        /// Minimum radial cut width (m) beyond <c>rIn</c> required for a pulled-back cut (<c>rMin = rIn + MinPulledBackWidthM</c>).
        /// </summary>
        public const double MinPulledBackWidthM = 2.0;

        /// <summary> Bisection iterations used to locate the largest safe outer cut radius (10 steps = ~0.07 m resolution over 70 m). </summary>
        public const int SafeReachBisectionIterations = 10;

        /// <summary> Maximum angular width (rad) of a single cutting strip in <see cref="Step"/> (~8 deg). </summary>
        const float MaxStripAngleRadF = 0.14f;

        /// <summary> Strip angular width (rad) at a dig budget of <see cref="StripWidthReferenceBankM3"/> bank m3; grows with the square root of the budget up to <see cref="MaxStripAngleRadF"/>. </summary>
        const float MinStripAngleRadF = 0.025f;

        /// <summary> Dig budget (bank m3) at which the strip width equals <see cref="MinStripAngleRadF"/>. </summary>
        const double StripWidthReferenceBankM3 = 120.0;

        /// <summary> Slew allowance (rad per simulated second) for sweeping air between cuts: a step may advance the front by at least this times its duration. </summary>
        const float AirSlewRateRadPerS = 0.022f;

        /// <summary> Maximum number of strips cut in one <see cref="Step"/> call. </summary>
        const int MaxStripsPerStep = 32;

        /// <summary> Largest outward shift (m) of an upper terrace's outer radius along the batter plane. </summary>
        const double MaxTerraceBatterOffsetM = 65.0;

        /// <summary> Narrowest strip advance (rad) when a strip is sized to the dig budget (about 0.3 m of arc at 85 m); the strip's cutter sector keeps its own minimum half arc. </summary>
        const float MinFitStripAngleRad = 0.004f;
        /// <summary> Reserve (s of nameplate output) a strip may exceed the dig budget by; the nameplate check (I5) allows 180 s. </summary>
        const double StripReserveS = 60.0;
        /// <summary> Safety factor of the strip volume estimate (a sampled estimate: it misses the batter wedge and the ground between samples). </summary>
        const double StripSafety = 1.3;
        /// <summary> Fraction of the geometric upper bound (sector area x cutter window) a strip without a neighbour is assumed to remove at least. </summary>
        const double FirstStripBoundFraction = 0.15;

        /// <summary>
        /// Sizes the next strip to the dig budget (I5 at the state change): the strip advance is halved until its estimated volume (safety factor times the larger of the sampled volume,
        /// the neighbouring strip's volume per radian and, for the first strip of a terrace, a fraction of the geometric bound) fits the budget plus a short reserve.
        /// False when even the narrowest does not fit (the machine then waits). Reads the ground only: the forecast of the parallel path calls it too.
        /// </summary>
        bool FitStripToBudget(DgmTileStore store, double budget, double capBankPerSec, float prevFront, float stripRad, float lo, float hi, double rIn, double rTerraceOut, double columnWindow,
            double densityBankPerRad, out float nextFront, out float a0, out float a1, out float midWorld, out float halfArc, out double estNeed, out double predicted)
        {
            estNeed = 0.0; predicted = 0.0;
            float stripThis = stripRad;
            for (int fit = 0; ; ++fit) {
                nextFront = Math.Clamp(prevFront + _slewDir * stripThis, lo, hi);
                a0 = MathF.Min(prevFront, nextFront) - StripOverlapRad;
                a1 = MathF.Max(prevFront, nextFront) + StripOverlapRad;
                midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                halfArc = MathF.Max(MinStripHalfArcRad, 0.5f * (a1 - a0));
                if (double.IsInfinity(budget)) return true;
                double allowed = Math.Max(0.0, budget) + capBankPerSec * StripReserveS;
                double sampled = EstimateStripBankM3(store, midWorld, halfArc, rIn, rTerraceOut, ActiveTerraceFloorZ, columnWindow);
                // the neighbouring strip of the same terrace is the best predictor of this one (same face, same depth): its measured volume per radian of strip width
                double neighbour = densityBankPerRad * 2.0 * halfArc;
                // the first strip of a terrace has no neighbour: the samples can all miss a wall (est 0 while the carve removes a full-width block). A fraction of the geometric upper bound (sector area x cutter window) is the floor,
                // so such a strip is narrowed or waits for the budget instead of being cut whole (I5). A strip that cuts material sets the neighbour density; the floor then stops applying.
                double floor = neighbour > 0.0 ? 0.0 : FirstStripBoundFraction * halfArc * (rTerraceOut * rTerraceOut - rIn * rIn) * columnWindow;
                predicted = Math.Max(Math.Max(sampled, neighbour), floor);
                estNeed = StripSafety * predicted;
                if (estNeed <= allowed * (1.0 + 1e-9) + 1e-9) return true;   // the budget a waiting strip grows to is estNeed - reserve: (a - b) + b can be one ulp below a, which would wait forever
                if (stripThis <= MinFitStripAngleRad + 1e-6f || fit >= 10) return false;
                stripThis = MathF.Max(MinFitStripAngleRad, stripThis * 0.5f);
            }
        }

        /// <summary> Bank volume (m3) the strip will remove, estimated from ground heights sampled over its sector: mean height above the terrace floor (clamped to the cutter window) times the sector area. </summary>
        double EstimateStripBankM3(DgmTileStore store, float midWorld, float halfArc, double rIn, double rOut, double floorZ, double window)
        {
            const int NA = 3, NR = 96;
            double sum = 0.0; int n = 0;
            for (int ia = 0; ia < NA; ++ia) {
                float ang = midWorld + halfArc * (NA == 1 ? 0f : (2f * ia / (NA - 1) - 1f));
                double ca = Math.Cos(ang), sa = Math.Sin(ang);
                for (int ir = 0; ir < NR; ++ir) {
                    double r = rIn + (rOut - rIn) * (ir + 0.5) / NR;
                    double h = store.SampleHeight(Pos.X + ca * r, Pos.Y + sa * r) - floorZ;
                    sum += Math.Clamp(h, 0.0, window); ++n;
                }
            }
            double area = halfArc * (rOut * rOut - rIn * rIn);   // 2 halfArc x 0.5 (rOut^2 - rIn^2)
            return n == 0 ? 0.0 : area * (sum / n);
        }

        /// <summary> Angular overlap (rad) added to each side of a strip so neighbouring strips leave no uncut seam. </summary>
        const float StripOverlapRad = 0.003f;

        /// <summary> Minimum half angular width (rad) of a strip's cutter sector. </summary>
        const float MinStripHalfArcRad = 0.006f;

        /// <summary> A radial pullback retry must reduce the outer radius by at least this much (m) from the current one, otherwise the retry loop stops. </summary>
        const double MinPullbackProgressM = 0.5;

        /// <summary>
        /// Non-cumulative radial pullback step offsets (m) tried on ExactBoolean overhang refusal.
        /// Capped at 2.0 m so even a sub-metre ExactBoolean refusal never introduces a large radial fin between neighbouring strips.
        /// </summary>
        public static readonly double[] RefusalPullbackStepsM = { 1.0, 2.0 };

        /// <summary>
        /// Finds the largest safe outer cut radius in <c>[rIn + MinPulledBackWidthM, rDesiredOut]</c> whose swept volume does not
        /// extend under ground higher than <c>floorZ + window</c>. Uses fixed radial (<see cref="OverhangRadialBufferM"/>) and
        /// angular (<see cref="OverhangAngularBufferRad"/>) probe buffers so the predicate is strictly monotone in <c>rOut</c>.
        /// Returns <c>-1</c> if even the minimum radius would overhang (caller skips the strip).
        /// </summary>
        public static double ResolveSafeReachWithoutOverhang(
            DgmTileStore store, double px, double py, double axis, double lo, double hi,
            double rIn, double rDesiredOut, double floorZ, double window, double tanBatter)
            => store?.Tiles == null ? rDesiredOut
             : ResolveSafeReachWithoutOverhang(store.CellHeight, store, px, py, axis, lo, hi, rIn, rDesiredOut, floorZ, window, tanBatter);

        /// <summary> <see cref="ResolveSafeReachWithoutOverhang(DgmTileStore, double, double, double, double, double, double, double, double, double, double)"/> over the cell heights <paramref name="cellHeight"/> (a speculative overlay) </summary>
        internal static double ResolveSafeReachWithoutOverhang(Func<int, int, double> cellHeight,
            DgmTileStore store, double px, double py, double axis, double lo, double hi,
            double rIn, double rDesiredOut, double floorZ, double window, double tanBatter)
        {
            if (!ExactDigWorld.CertainlyOverhangsCore(store, cellHeight, px, py, axis, lo + OverhangAngularBufferRad, hi + OverhangAngularBufferRad,
                    rIn, rDesiredOut + OverhangRadialBufferM, floorZ, window, tanBatter))
                return rDesiredOut;
            double rMin = rIn + MinPulledBackWidthM;
            if (rDesiredOut <= rMin) return -1.0;
            if (ExactDigWorld.CertainlyOverhangsCore(store, cellHeight, px, py, axis, lo + OverhangAngularBufferRad, hi + OverhangAngularBufferRad,
                    rIn, rMin + OverhangRadialBufferM, floorZ, window, tanBatter))
                return -1.0;

            double good = rMin;
            double bad = rDesiredOut;
            for (int iter = 0; iter < SafeReachBisectionIterations; ++iter) {
                double mid = 0.5 * (good + bad);
                if (ExactDigWorld.CertainlyOverhangsCore(store, cellHeight, px, py, axis, lo + OverhangAngularBufferRad, hi + OverhangAngularBufferRad,
                        rIn, mid + OverhangRadialBufferM, floorZ, window, tanBatter))
                    bad = mid;
                else
                    good = mid;
            }
            return Math.Max(rMin, good - OverhangSafetyBackoffM);
        }

        /// <summary>
        /// Cuts one strip out to <paramref name="rCutOut"/>. On an ExactBoolean overhang refusal it retries with the outer radius stepped back by
        /// <see cref="RefusalPullbackStepsM"/> (non-cumulative, from the first radius, never below <c>rIn + </c><see cref="MinPulledBackWidthM"/>), so sub-metre facets between 1 m grid
        /// samples that graze the cut's top cost a pulled-back strip instead of a refusal. Retries are counted in <see cref="DgmTileStore.PullbackRetries"/>;
        /// <see cref="DgmTileStore.RefusedCuts"/> and the dig log get one entry only if every retry is refused as well. <paramref name="rCutOut"/> returns the radius cut.
        /// </summary>
        internal static List<int> CarveStripWithPullback(DgmTileStore store, double px, double py, double axis, double halfArc, double rIn,
            ref double rCutOut, ref bool pulledBack, double floorZ, double window, double tanB, out double removed)
        {
            var cutTiles = store.Carve(px, py, axis, halfArc, halfArc, rIn, rCutOut, floorZ, window, tanB, out removed,
                maxVolumeM3: double.PositiveInfinity, deferRefusalCount: true);
            double rBaseOut = rCutOut;
            for (int pb = 0; store.DigMode == DigMode.ExactBoolean && store.HasPendingRefusal && pb < RefusalPullbackStepsM.Length; ++pb) {
                double nextR = Math.Max(rIn + MinPulledBackWidthM, rBaseOut - RefusalPullbackStepsM[pb]);
                if (nextR >= rCutOut - MinPullbackProgressM) break;
                store.NotePullbackRetry();
                rCutOut = nextR;
                pulledBack = true;
                cutTiles = store.Carve(px, py, axis, halfArc, halfArc, rIn, rCutOut, floorZ, window, tanB, out removed,
                    maxVolumeM3: double.PositiveInfinity, deferRefusalCount: true);
            }
            if (store.HasPendingRefusal) store.CommitPendingRefusal();
            else if (pulledBack) store.NotePulledBackStrip();
            return cutTiles;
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

        /// <summary> metres the bench line and the stands moved into the face since the belt was last shifted (the belt follows what the face really did, not the nominal cut depth) </summary>
        double _advancedSinceBeltShiftM;
        /// <summary> passes after which the line could not advance by the full cut depth because the ground ahead was not cut back (the stand would have stood in the slope) </summary>
        public int FaceAdvanceShortfalls { get; private set; }
        /// <summary> passes after which the bench line could not advance at all </summary>
        public int EmptyAdvancePasses { get; private set; }
        public double LastFaceAdvanceM { get; private set; }

        /// <summary>
        /// Moves the bench line and the stand pivots into the face by what the face really retreated, at most the cut depth: every stand's new footprint must lie level with its present stand
        /// (height range within <see cref="StandRangeLimitM"/>, centre not above the present stand). A pass that cut little leaves the line where it is, so no stand ends in the slope (invariant I6 at the state change). Returns the metres advanced.
        /// </summary>
        internal float AdvanceSliceIntoFace(DgmTileStore store)
        {
            LastFaceAdvanceM = 0.0;
            Vector2 d = BenchLine[BenchLine.Count - 1] - BenchLine[0];
            if (d.LengthSquared() < 1f) return 0f;
            d = Vector2.Normalize(d);
            // FaceRight=true places the cut face to the right of BenchLine -> advance vector into the face is (d.Y, -d.X)
            Vector2 advanceDir = _opts.FaceRight ? new Vector2(d.Y, -d.X) : new Vector2(-d.Y, d.X);
            float sliceM = Math.Max(1.5f, _opts.CutDepth);
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            Vector2 ClampPt(Vector2 p) => new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));

            float adv = sliceM;
            if (store != null) {
                double footprintR = (Spec?.Width ?? 46.0) * 0.5;
                bool Fits(float a)
                {
                    for (int i = 0; i < Stations.Count; ++i) {
                        Vector2 p0 = Stations[i].Pivot, p1 = ClampPt(p0 + advanceDir * a);
                        if (FootprintRangeM(store, p1, footprintR) > StandRangeLimitM) return false;
                        if (store.SampleHeight(p1.X, p1.Y) > store.SampleHeight(p0.X, p0.Y) + 0.5) return false;
                    }
                    return true;
                }
                while (adv > 0.25f && !Fits(adv)) adv -= 0.5f;
                if (adv <= 0.25f) adv = 0f;
            }
            if (adv < sliceM - 1e-3f) ++FaceAdvanceShortfalls;
            Vector2 delta = advanceDir * adv;
            if (adv > 0f)
                for (int i = 0; i < BenchLine.Count; ++i)
                    BenchLine[i] = ClampPt(BenchLine[i] + delta);
            for (int i = 0; i < Stations.Count; ++i) {
                var stCopy = Stations[i];
                if (adv > 0f) stCopy.Pivot = ClampPt(stCopy.Pivot + delta);
                stCopy.TravelHeading = Wrap(stCopy.TravelHeading + MathF.PI);   // the machine reverses along the bench either way
                Stations[i] = stCopy;
            }
            if (adv <= 0f) return 0f;
            _advancedSinceBeltShiftM += adv;
            LastFaceAdvanceM = adv;
            return adv;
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
            double ex0 = double.IsNaN(store.PlanningExtentMinX) ? 0.0 : store.PlanningExtentMinX, ex1 = double.IsNaN(store.PlanningExtentMaxX) ? _w : store.PlanningExtentMaxX;
            double ey0 = double.IsNaN(store.PlanningExtentMinY) ? 0.0 : store.PlanningExtentMinY, ey1 = double.IsNaN(store.PlanningExtentMaxY) ? _h : store.PlanningExtentMaxY;
            Vector2 prefDir = lateralPivotDir.HasValue && lateralPivotDir.Value.LengthSquared() > 1e-4f
                ? Vector2.Normalize(lateralPivotDir.Value)
                : Vector2.Normalize(new Vector2(-1f, -1f));

            double exW = Math.Max(0.0, ex1 - ex0), exH = Math.Max(0.0, ey1 - ey0);
            float margin = (float)Math.Min(120.0, Math.Min(exW, exH) * 0.08);
            double minClampX = ex0 + margin, maxClampX = Math.Max(minClampX, ex1 - margin);
            double minClampY = ey0 + margin, maxClampY = Math.Max(minClampY, ey1 - margin);

            for (int iy = 0; iy < _ny; ++iy) {
                for (int ix = 0; ix < _nx; ++ix) {
                    int distCells = _distFromPit[ix, iy];
                    if (distCells < 1 || distCells > maxRimCells) continue;
                    float cx = _x0 + (ix + 0.5f) * _cellSize, cy = _y0 + (iy + 0.5f) * _cellSize;
                    if (cx < ex0 || cx > ex1 || cy < ey0 || cy > ey1) continue;   // padding around the data is not terrain
                    float x = (float)Math.Clamp(cx, minClampX, maxClampX);
                    float y = (float)Math.Clamp(cy, minClampY, maxClampY);
                    float z = store.SampleHeight(x, y);
                    if (z < store.ZRef - 38f) continue;

                    float zx1 = store.SampleHeight(Math.Min((float)ex1 - 1f, x + probeSpan), y);
                    float zx0 = store.SampleHeight(Math.Max((float)ex0, x - probeSpan), y);
                    float zy1 = store.SampleHeight(x, Math.Min((float)ey1 - 1f, y + probeSpan));
                    float zy0 = store.SampleHeight(x, Math.Max((float)ey0, y - probeSpan));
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
                    float cx = _x0 + (ix + 0.5f) * _cellSize, cy = _y0 + (iy + 0.5f) * _cellSize;
                    if (cx < ex0 || cx > ex1 || cy < ey0 || cy > ey1) continue;   // padding around the data is not terrain
                    float x = (float)Math.Clamp(cx, minClampX, maxClampX);
                    float y = (float)Math.Clamp(cy, minClampY, maxClampY);
                    float score = Vector2.Dot(new Vector2(x - PitFloor.X, y - PitFloor.Y), prefDir);
                    if (score > bestScore) { bestScore = score; best = new Vector2(x, y); }
                }
            }
            return best;
        }
    }

    public sealed class AutoMineCoordinator
    {

        /// <summary> R2: excavators throttle their dig rate to the face belt's buffer fill (AutoExcavatorUnit.ThrottleToBelt) </summary>
        public bool ThrottleExcavatorsToBelt { get; set; } = true;
        /// <summary> fleet B+C (concept doc 9.12): spreaders and the belts that feed them take the cited spreader class rating (<see cref="CitedRatings"/>); false keeps the legacy 10,000 loose m3/h (owner choice B+C, 2026-12-16) </summary>
        public bool CitedSpreaderClass { get; set; } = true;
        /// <summary> R2b: excavators deliver each cut at their dig rate (<see cref="AutoExcavatorUnit.WheelFeed"/>) </summary>
        public bool ExcavatorWheelFeed { get; set; } = true;
        /// <summary> R4: spreaders advance only when the arc they swept had no room (<see cref="SpreaderAgent.AdvanceOnlyWhenArcFull"/>) </summary>
        public bool SpreaderSlewingBlocks { get; set; } = true;
        /// <summary> A stand that H1 raised to the top of a face taller than the reach, with almost no ground above its working level (mean face height in front of
        /// its stations below <see cref="FlatTopFaceFraction"/> of the high window), digs high and deep (<see cref="DeepCutM"/> below its level); default on (doc 9.13h, owner choice B). </summary>
        public bool DeepCutFromFlatTop { get; set; } = true;
        /// <summary> Mean face height in front of the stations, as a fraction of the high window, below which a raised stand counts as standing on a flat top (named parameter, ASSUMED). </summary>
        public double FlatTopFaceFraction { get; set; } = 0.25;
        /// <summary> Deep-cut depth (m) below the working level of a flat-top stand (named parameter, ASSUMED: one slice, about half the wheel diameter of the Bagger 288 class; public
        /// sources say the working block spans above and below the bench level but give no figure). </summary>
        public double DeepCutM { get; set; } = 10.8;
        /// <summary> Excavators whose stand was judged a flat top and given the deep cut. </summary>
        public List<string> DeepTopStands { get; } = new List<string>();

        /// <summary> Mean height (m) of the ground above the working level <paramref name="standZ"/> along each station's swing axis, 10 to 100 m in front, over all stations: what a stand can win by high cut. </summary>
        public static double MeanFaceHeightM(DgmTileStore store, IReadOnlyList<Station> stations, double standZ)
        {
            if (store == null || stations == null || stations.Count == 0) return 0.0;
            double sum = 0.0; int n = 0;
            foreach (var st in stations) {
                for (int k = 10; k <= 100; k += 10) {
                    var q = st.Pivot + k * new Vector2(MathF.Cos(st.Axis), MathF.Sin(st.Axis));
                    if (q.X < 1f || q.Y < 1f || q.X > store.WidthMetres - 1.0 || q.Y > store.HeightMetres - 1.0) continue;
                    sum += Math.Max(0.0, store.SampleHeight(q.X, q.Y) - standZ); ++n;
                }
            }
            return n > 0 ? sum / n : 0.0;
        }

        /// <summary> most excavators one auto run plans: Hambach works with 7-8 bucket-wheel excavators (the demo used to stop at 4) </summary>
        public const int MaxExcavators = 8;
        /// <summary>
        /// Excavators of a default run (app, MCP tools, recorder). The planner gives them target heights from the top down and only the fourth
        /// goes to the pit floor, where the assumed seam is: with fewer a run moves overburden only.
        /// </summary>
        public const int DefaultExcavators = 4;
        /// <summary> height (m) the planner looks for when it places excavator <paramref name="i"/>: upper overburden, middle, lower overburden, pit floor, then the same again </summary>
        internal static float TargetBenchZ(int i, double zRef, float pitFloorZ) => (i % 4) switch {
            0 => (float)(zRef - 35.0),
            1 => (float)(zRef - 110.0),
            2 => (float)(zRef - 190.0),
            _ => pitFloorZ + 30f
        };
        /// <summary> most spreaders one auto run plans: Hambach has 6 </summary>
        public const int MaxSpreaders = 6;
        public bool IsActive { get; private set; }
        public bool HasMachines => Excavators.Count > 0 || Spreaders.Count > 0;
        public List<AutoExcavatorUnit> Excavators { get; } = new List<AutoExcavatorUnit>();
        /// <summary> Id of the single excavator currently under manual ego control, or null when all units run in Auto Mode. </summary>
        public string ManualExcavatorId { get; private set; }
        /// <summary> Current manual control input applied to <see cref="ManualExcavatorId"/> during <see cref="Step"/>. </summary>
        public ManualControlInput ManualInput { get; set; }
        /// <summary> Controller instance driving the currently taken-over excavator. </summary>
        public ManualExcavatorController ManualController { get; } = new ManualExcavatorController();
        /// <summary> Optional decoupled 60 Hz Ego kinematics engine; when active, only real wheel cuts are drained on the sim thread. </summary>
        public EgoKinematicsEngine EgoEngine { get; set; }
        /// <summary> Background route-planning worker pool with deterministic fixed-order tile-version commit. </summary>
        public SimBackgroundPlanner BackgroundPlanner { get; } = new SimBackgroundPlanner();
        /// <summary> What the hand-driven excavator <paramref name="driven"/> can run into: every belt and every other machine. </summary>
        internal EgoObstacles ObstaclesAround(AutoExcavatorUnit driven, ConveyorNetwork net)
        {
            var belts = new List<g3.Segment2d>();
            if (net != null)
                foreach (var seg in net.Segments)
                    for (int i = 1; i < seg.Points.Count; ++i)
                        belts.Add(new g3.Segment2d(new g3.Vector2d(seg.Points[i - 1].X, seg.Points[i - 1].Y), new g3.Vector2d(seg.Points[i].X, seg.Points[i].Y)));
            var machines = new List<(Vector2, float)>();
            foreach (var ex in Excavators)
                if (ex != driven) machines.Add((ex.Pos, 30f));
            foreach (var sp in Spreaders)
                machines.Add((sp.agent.Pos, 30f));
            return new EgoObstacles(belts, machines);
        }

        /// <summary> Telemetry returned by the most recent manual step. </summary>
        public ManualStepResult LastManualStep { get; private set; }

        /// <summary>
        /// Switches <paramref name="unitId"/> into <see cref="ControlMode.Manual"/> (at most one unit at a time).
        /// The unit stays in <see cref="Excavators"/> so belts, spreaders, mass balance and invariants continue to see it.
        /// </summary>
        public bool TakeOverExcavator(string unitId, DgmTileStore store = null, ConveyorNetwork net = null)
        {
            if (string.IsNullOrEmpty(unitId)) return false;
            var target = Excavators.FirstOrDefault(e => e.Id == unitId);
            if (target == null) return false;
            if (ManualExcavatorId == unitId && target.ControlMode == ControlMode.Manual) return true;
            if (!string.IsNullOrEmpty(ManualExcavatorId))
                ReleaseExcavator(store, net);
            target.ControlMode = ControlMode.Manual;
            target.LastManualRefusalReason = "";
            if (store != null) target.SyncGround(store);
            target.EnsureManualGeometryInitialized();
            ManualController.Attach(target);
            ManualExcavatorId = target.Id;
            return true;
        }

        /// <summary>
        /// Returns the manually controlled excavator to <see cref="ControlMode.Auto"/> without teleporting.
        /// Routes to the nearest reachable station under the I1 grade limit, or enters <see cref="ExcavatorPhase.Blocked"/> if none is reachable.
        /// </summary>
        public bool ReleaseExcavator(DgmTileStore store, ConveyorNetwork net, HashSet<int> touchedTiles = null)
        {
            if (string.IsNullOrEmpty(ManualExcavatorId)) return false;
            var unit = Excavators.FirstOrDefault(e => e.Id == ManualExcavatorId);
            ManualExcavatorId = null;
            ManualInput = default;
            if (unit == null) return false;
            if (EgoEngine != null && EgoEngine.IsActive && EgoEngine.UnitId == unit.Id) {
                var finalPose = EgoEngine.LatestPose;
                if (finalPose != null && store != null)
                    unit.SyncPoseFromEgoHandoff(store, finalPose);
                EgoEngine.Detach();
            }
            bool resumed = unit.ResumeAutoFromCurrentPose(store, touchedTiles);
            if (store != null && net != null)
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id, disconnectSteepBridge: false);
            return resumed;
        }
        /// <summary> per excavator of the last BuildAndStart with planned blocks: how many 10 m steps its bench seed moved uphill to a face that fits the reach (H1), -1 if none fitted </summary>
        public List<int> BenchRaiseSteps { get; } = new List<int>();
        ExactDigWorld _benchGridWorld;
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
            ManualExcavatorId = null;
            ManualInput = default;
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
            _lastForcedMoveS.Clear(); _forcedMoveCount.Clear();   // forced-move canary timers restart with the new spreaders
            _spreaderFlowApplied.Clear();
        }

        /// <summary> first lattice coordinate (>= margin, below margin + step) of a scan lattice that starts at the planning origin <paramref name="origin"/> (NaN: at the margin) </summary>
        internal static float LatticeStart(double origin, float margin, float step)
        {
            if (double.IsNaN(origin)) return margin;
            if (!double.IsFinite(origin) || !(step > 0f)) throw new ArgumentOutOfRangeException(nameof(step), "Origin must be finite (or NaN) and step must be positive.");
            double s = origin + margin + step * Math.Ceiling(-origin / step);
            float f = (float)s;
            if (f < margin || f >= margin + step) f = margin;
            return f;
        }

        /// <summary> first and last coordinate of one axis of the candidate scan: the lattice from <see cref="LatticeStart"/> inside the data extent (the canvas, or the window the store sets) minus the margin </summary>
        internal static void ScanRange(double origin, double winMin, double winMax, float margin, float step, double size, out float first, out float last)
        {
            double lo = (double.IsNaN(winMin) ? 0.0 : winMin) + margin, hi = (double.IsNaN(winMax) ? size : winMax) - margin;
            double s = LatticeStart(origin, margin, step);
            if (s < lo) s += step * Math.Ceiling((lo - s) / step);
            first = (float)s; last = (float)hi;
        }

        /// <summary> lattice (m) the bench seed is snapped to in canvas-free mode, see <see cref="SnapToWorldLattice"/> </summary>
        public const float SeedSnapM = 0.25f;

        /// <summary>
        /// Canvas-free mode (a planning origin is set): rounds a point to a lattice of <paramref name="step"/> metres in world coordinates (canvas minus origin). The contour trace
        /// that follows amplifies a 1 mm change of its seed up to 1800x on a flat bench, and float32 canvas coordinates of two frames differ by about 1 mm; snapping gives both the same seed
        /// (except when the jitter crosses a lattice boundary). No origin (NaN): the axis is returned unchanged.
        /// </summary>
        internal static Vector2 SnapToWorldLattice(Vector2 p, double originX, double originY, float step)
        {
            double x = double.IsNaN(originX) ? p.X : Math.Round((p.X - originX) / step) * step + originX;
            double y = double.IsNaN(originY) ? p.Y : Math.Round((p.Y - originY) / step) * step + originY;
            return new Vector2((float)x, (float)y);
        }

        /// <summary> offset in [0, cell) of the first cell edge of a mask grid that has a cell edge at the planning origin (NaN: 0) </summary>
        internal static float CellPhase(double origin, float cell)
        {
            if (double.IsNaN(origin)) return 0f;
            if (!double.IsFinite(origin) || !(cell > 0f)) throw new ArgumentOutOfRangeException(nameof(cell), "Origin must be finite (or NaN) and cell must be positive.");
            float p = (float)(((origin % cell) + cell) % cell);
            if (p < 0f || p >= cell) p = 0f;
            return p;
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
            float px = CellPhase(store.PlanningOriginX, cellSize), py = CellPhase(store.PlanningOriginY, cellSize);
            int nx = Math.Max(4, (int)MathF.Floor((w - px) / cellSize));
            int ny = Math.Max(4, (int)MathF.Floor((h - py) / cellSize));
            var elev = new float[nx, ny];
            float minZ = float.MaxValue;
            int minIx = nx / 2, minIy = ny / 2;
            for (int iy = 0; iy < ny; ++iy) {
                float y = Math.Clamp(py + (iy + 0.5f) * cellSize, 0f, h - 1f);
                for (int ix = 0; ix < nx; ++ix) {
                    float x = Math.Clamp(px + (ix + 0.5f) * cellSize, 0f, w - 1f);
                    float z = store.SampleHeight(x, y);
                    elev[ix, iy] = z;
                    if (z < minZ) { minZ = z; minIx = ix; minIy = iy; }
                }
            }
            var pitFloor = new Vector2(px + (minIx + 0.5f) * cellSize, py + (minIy + 0.5f) * cellSize);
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
                return new PrimaryPitMask(px, py, cellSize, w, h, nx, ny, false, pitFloor, minZ, minDim * 0.25f,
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
            return new PrimaryPitMask(px, py, cellSize, w, h, nx, ny, true, pitFloor, minZ, pitRadiusM,
                inPit, inPitOrRim, dist);
        }

        /// <summary> Pore pressure ratio and target factor of safety of the stable-face limit for cuts (the pit design's bench check values: wet, Fs 1.25). ASSUMED, not certified. </summary>
        public static double FaceLimitPoreRatio = 0.25, FaceLimitTargetFs = 1.25;

        /// <summary>
        /// Invariant I10: a cut face is never steeper than the planar face check of the pit design allows for its height and the demo's own layer strengths
        /// (<see cref="PitSlopeSizing.StableFaceDeg"/>). Installed on the store once per run unless a function was set already.
        /// </summary>
        public static void InstallStableFaceLimit(DgmTileStore store)
        {
            if (store == null || store.StableFaceDegFunc != null) return;
            store.StableFaceDegFunc = (x, y, toeZ, h) => PitSlopeSizing.StableFaceDeg(h, toeZ, z => SlopeStability3D.SampleLayerClassAt(store, x, y, z), FaceLimitPoreRatio, FaceLimitTargetFs);
        }

        public string StartOptimized(
            DgmTileStore store,
            ConveyorNetwork net,
            OptimizationResult opt,
            int spreaderCount,
            IReadOnlyList<Vector2> dumpZone = null)
        {
            if (opt == null || opt.SelectedBenches.Count == 0) return opt?.Summary ?? "No optimized benches.";
            InstallStableFaceLimit(store);
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
            _lastForcedMoveS.Clear(); _forcedMoveCount.Clear();   // forced-move canary timers restart with the new spreaders
            ActiveDesignSurface = null;
            DesignSchedule = null;
            CompletedDesignBlocks = 0;
            _activeDesignBlocks.Clear();
            _designBaseOpts = null;

            spreaderCount = Math.Clamp(spreaderCount, 1, MaxSpreaders);
            var pitMask = BuildPrimaryPitMask(store);
            Vector2 pitFloor = pitMask.PitFloor;
            const float step = 120f;
            float margin = 350f;
            var dumpCandidates = new List<(Vector2 pos, float z, float slopeDeg)>();

            ScanRange(store.PlanningOriginX, store.PlanningExtentMinX, store.PlanningExtentMaxX, margin, step, store.WidthMetres, out float x0, out float x1);
            ScanRange(store.PlanningOriginY, store.PlanningExtentMinY, store.PlanningExtentMaxY, margin, step, store.HeightMetres, out float y0, out float y1);
            for (float y = y0; y <= y1; y += step) {
                for (float x = x0; x <= x1; x += step) {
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
                        if (recult && !IsRecultStand(store, d.pos)) continue;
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
                    bool dumpRight = ChooseBenchDumpSide(store, line, ChooseLevelDumpSide(store, mid, rightSide, recult), recult, out _);   // I2b at the choice
                    if (LevelSpreaderTrack) line = TrimDumpLineToTrack(store, line, dumpRight);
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
            net.SpreaderLineCapacityBankM3PerHour = CitedSpreaderClass ? CitedRatings.SpreaderLineBankM3PerHour : 10000.0 / 1.25;
            net.BuildMultiTopology(store, excInputs, spInputs, bunkerPos, rimPivot);

            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                var seg = net.DumpBenchBySpreaderId[sid];
                bool recult = chosenDumps[j].recult;
                var agent = new SpreaderAgent {
                    Mode = recult ? DumpMode.Hochschuettung : DumpMode.Tiefschuettung,
                    TargetLiftM = recult ? SpreaderAgent.HighDumpLiftM : 0.0,
                    DumpToRight = chosenDumps[j].dumpRight
                };
                if (CitedSpreaderClass) agent.CapacityBankM3PerHour = CitedRatings.SpreaderLooseM3PerHour / SpreaderAgent.SwellFactor;
                agent.AdvanceOnlyWhenArcFull = SpreaderSlewingBlocks; if (BoundShiftEarthwork) agent.MaxShiftEarthworkM3 = SpreaderAgent.ShiftEarthworkBoundM3; agent.GradeToChord = ShiftGradeToChord;
                agent.ResetToConveyor(store, seg);
                using (SimPerfCensus.Measure("UpdateBswAndSpreader"))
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
                unit.ThrottleToBelt = ThrottleExcavatorsToBelt; unit.WheelFeed = ExcavatorWheelFeed;
                Excavators.Add(unit);
            }

            BeginRun(store, net);
            IsActive = true;
            return opt.Summary;
        }

        // ---------------------------------------------------------------- cut-to-design mode (opt-in)

        /// <summary> Active rule-based target surface when started via <see cref="StartDesignSurface"/>, or null in legacy modes. </summary>
        public DesignSurface ActiveDesignSurface { get; private set; }
        /// <summary> Precedence-ordered cut-to-design block schedule for <see cref="ActiveDesignSurface"/>. </summary>
        public CutToDesignSchedule DesignSchedule { get; private set; }
        /// <summary> Number of design blocks completed in the current run. </summary>
        public int CompletedDesignBlocks { get; private set; }
        /// <summary> Number of empty/air design blocks skipped before dispatch. </summary>
        public int SkippedDesignAirBlocks => DesignSchedule?.SkippedEmptyCount ?? 0;

        readonly Dictionary<string, (CutToDesignBlock block, int startPassCount, int startEmptyPasses)> _activeDesignBlocks = new Dictionary<string, (CutToDesignBlock, int, int)>();
        MiningOptions _designBaseOpts;

        /// <summary>
        /// Starts Auto Mode against a rule-based <see cref="DesignSurface"/> (cut-to-design).
        /// Machines receive only blocks with remaining positive cut (<c>current &gt; target</c>), clip every cutter
        /// floor to <c>max(sliceFloor, max targetZ in footprint)</c>, skip air strips, and advance through
        /// <see cref="CutToDesignSchedule"/> in precedence order as blocks finish.
        /// Never reads any future comparison epoch (e.g. E2 / 2025).
        /// </summary>
        public string StartDesignSurface(
            DgmTileStore store,
            ConveyorNetwork net,
            DesignSurface design,
            int excavatorCount,
            int spreaderCount,
            MiningOptions baseOpts = null,
            double cellM = 20.0,
            double bandM = 80.0,
            double sectorLengthM = 240.0,
            double minBlockCutM3 = 100.0,
            IReadOnlyList<Vector2> dumpZone = null)
        {
            if (store == null || store.Tiles == null) return "Load terrain first.";
            if (design == null || !design.Valid) return "Design surface is invalid: " + (design == null ? "null" : string.Join("; ", design.Issues));
            if (design.Floor == null || design.Benches.Count == 0)
                return "Design surface must define a pit floor and at least one bench for cut-to-design scheduling.";

            var sched = CutToDesignSchedule.Build(design, store, cellM, bandM, sectorLengthM, minBlockCutM3);

            var template = baseOpts ?? new MiningOptions();
            var baseOptsResolved = new MiningOptions {
                Method = template.Method,
                Kind = template.Kind,
                FaceRight = true,
                Slices = Math.Max(1, template.Slices),
                Pendel = template.Pendel,
                SweepTotalDeg = template.SweepTotalDeg,
                CutDepth = template.CutDepth,
                HighWindow = template.HighWindow,
                DeepWindow = template.DeepWindow,
                BatterDeg = template.BatterDeg,
                PlannedBlocks = true,
                TargetSurfaceZ = design.TargetZ,
                TargetFloorToleranceM = template.TargetFloorToleranceM,
                Terraces = template.Terraces,
                TopDown = true,
                BothDirections = template.BothDirections,
                Spec = template.Spec ?? ExcavatorSpec.Bagger288
            };

            Func<double, double, double> sample = (x, y) => store.SampleHeight(x, y);
            excavatorCount = Math.Clamp(excavatorCount, 1, MaxExcavators);
            var opt = new OptimizationResult();
            var initialBlocks = new List<CutToDesignBlock>();
            for (int i = 0; i < excavatorCount; ++i) {
                CutToDesignBlock blk = null;
                List<Station> stations = null;
                MiningOptions bOpts = null;
                while (true) {
                    var cand = sched.NextReadyBlock();
                    if (cand == null) break;
                    if (!sched.HasRemainingCut(cand, sample, baseOptsResolved.TargetFloorToleranceM)) continue;
                    var candOpts = CloneDesignOpts(baseOptsResolved, cand.FaceRight);
                    var candStations = MiningPlan.Build(cand.BenchLine, candOpts).SelectMany(p => p.Stations).ToList();
                    if (candStations.Count == 0) {
                        cand.State = CutToDesignBlockState.SkippedEmpty;
                        cand.Note = "no buildable stations";
                        continue;
                    }
                    blk = cand;
                    bOpts = candOpts;
                    stations = candStations;
                    break;
                }
                if (blk == null) break;
                blk.State = CutToDesignBlockState.Active;
                initialBlocks.Add(blk);
                opt.SelectedBenches.Add(new BenchCandidatePlan {
                    BenchLine = blk.BenchLine,
                    Stations = stations,
                    Options = bOpts,
                    OverburdenBankM3 = blk.RemainingCutM3,
                    Score = blk.RemainingCutM3
                });
            }

            if (opt.SelectedBenches.Count == 0) {
                ActiveDesignSurface = design;
                DesignSchedule = sched;
                CompletedDesignBlocks = 0;
                _activeDesignBlocks.Clear();
                _designBaseOpts = baseOptsResolved;
                Excavators.Clear();
                Spreaders.Clear();
                _spreaderById.Clear();
                _spreaderShiftCountById.Clear();
                _lastForcedMoveS.Clear(); _forcedMoveCount.Clear();   // forced-move canary timers restart with the new spreaders
                DumpRoomAtStartM3.Clear();
                BenchRaiseSteps.Clear();
                _benchGridWorld = null;
                IsActive = false;
                return "Design surface already reached (no non-empty cut blocks).";
            }

            opt.Summary = $"Cut-to-design started: {initialBlocks.Count} active block(s), {sched.PendingCount} pending, {sched.SkippedEmptyCount} skipped air block(s), initial cut {sched.InitialCutM3:F0} m3.";
            string msg = StartOptimized(store, net, opt, spreaderCount, dumpZone);
            ActiveDesignSurface = design;
            DesignSchedule = sched;
            _designBaseOpts = baseOptsResolved;
            for (int i = 0; i < Math.Min(Excavators.Count, initialBlocks.Count); ++i) {
                var ex = Excavators[i];
                _activeDesignBlocks[ex.Id] = (initialBlocks[i], ex.PassLog.Count, ex.EmptySweepPasses);
            }
            return msg;
        }

        static MiningOptions CloneDesignOpts(MiningOptions src, bool faceRight) => new MiningOptions {
            Method = src.Method,
            Kind = src.Kind,
            FaceRight = faceRight,
            Slices = src.Slices,
            Pendel = src.Pendel,
            SweepTotalDeg = src.SweepTotalDeg,
            CutDepth = src.CutDepth,
            HighWindow = src.HighWindow,
            DeepWindow = src.DeepWindow,
            BatterDeg = src.BatterDeg,
            PlannedBlocks = src.PlannedBlocks,
            TargetSurfaceZ = src.TargetSurfaceZ,
            TargetFloorToleranceM = src.TargetFloorToleranceM,
            Terraces = src.Terraces,
            TopDown = src.TopDown,
            BothDirections = src.BothDirections,
            Spec = src.Spec
        };

        /// <summary>
        /// Checks active cut-to-design blocks and advances excavators whose block is finished (pass completed,
        /// empty sweep completed on a sloped/un-clippable face, or no ground remains above the target slab)
        /// to the next ready block in <see cref="DesignSchedule"/>.
        /// </summary>
        public int AdvanceDesignBlocks(DgmTileStore store, ConveyorNetwork net)
        {
            if (DesignSchedule == null || ActiveDesignSurface == null || _designBaseOpts == null || store == null) return 0;
            Func<double, double, double> sample = (x, y) => store.SampleHeight(x, y);
            int advanced = 0;
            bool rebuilt = false;
            for (int i = 0; i < Excavators.Count; ++i) {
                var ex = Excavators[i];
                if (!_activeDesignBlocks.TryGetValue(ex.Id, out var entry)) continue;
                bool passDone = ex.PassLog.Count > entry.startPassCount;
                bool emptyPassDone = ex.EmptySweepPasses > entry.startEmptyPasses;
                bool hasRemaining = DesignSchedule.EvaluateRemainingCut(entry.block, sample, _designBaseOpts.TargetFloorToleranceM);
                if (!passDone && !emptyPassDone && hasRemaining) continue;

                entry.block.State = CutToDesignBlockState.Done;
                if (!hasRemaining) {
                    entry.block.RemainingCutM3 = 0.0;
                } else if (emptyPassDone) {
                    entry.block.Note = "retired after zero-cut pass (flat-floor clip left material on sloped target)";
                }
                CompletedDesignBlocks++;

                CutToDesignBlock next = null;
                List<Station> stations = null;
                MiningOptions bOpts = null;
                while (true) {
                    var cand = DesignSchedule.NextReadyBlock(entry.block.Bench);
                    if (cand == null) break;
                    if (!DesignSchedule.HasRemainingCut(cand, sample, _designBaseOpts.TargetFloorToleranceM)) continue;
                    var candOpts = CloneDesignOpts(_designBaseOpts, cand.FaceRight);
                    var candStations = MiningPlan.Build(cand.BenchLine, candOpts).SelectMany(p => p.Stations).ToList();
                    if (candStations.Count == 0) {
                        cand.State = CutToDesignBlockState.SkippedEmpty;
                        cand.Note = "no buildable stations";
                        continue;
                    }
                    next = cand;
                    bOpts = candOpts;
                    stations = candStations;
                    break;
                }
                if (next == null) {
                    _activeDesignBlocks.Remove(ex.Id);
                    continue;
                }

                next.State = CutToDesignBlockState.Active;
                var replacement = new AutoExcavatorUnit(ex.Id, ex.Label, ex.AssignedSpreaderId, ex.Spec, next.BenchLine, stations, bOpts) {
                    ThrottleToBelt = ThrottleExcavatorsToBelt,
                    WheelFeed = ExcavatorWheelFeed,
                    IsCoalTargeted = ex.IsCoalTargeted
                };
                replacement.InheritCarryStatsFrom(ex);
                replacement.SyncGround(store);
                Excavators[i] = replacement;
                _activeDesignBlocks[ex.Id] = (next, replacement.PassLog.Count, replacement.EmptySweepPasses);
                rebuilt = true;
                advanced++;
            }
            if (rebuilt && net != null) RebuildAutoTopology(store, net);
            return advanced;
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
            InstallStableFaceLimit(store);
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
            _lastForcedMoveS.Clear(); _forcedMoveCount.Clear();   // forced-move canary timers restart with the new spreaders
            DumpRoomAtStartM3.Clear();
            BenchRaiseSteps.Clear();
            _benchGridWorld = null;
            ActiveDesignSurface = null;
            DesignSchedule = null;
            CompletedDesignBlocks = 0;
            _activeDesignBlocks.Clear();
            _designBaseOpts = null;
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

            ScanRange(store.PlanningOriginX, store.PlanningExtentMinX, store.PlanningExtentMaxX, margin, step, store.WidthMetres, out float x0, out float x1);
            ScanRange(store.PlanningOriginY, store.PlanningExtentMinY, store.PlanningExtentMaxY, margin, step, store.HeightMetres, out float y0, out float y1);
            for (float y = y0; y <= y1; y += step) {
                for (float x = x0; x <= x1; x += step) {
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
                    float targetZ = TargetBenchZ(i, store.ZRef, minZ);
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
                    if (baseOpts != null && baseOpts.PlannedBlocks) {
                        // H1 (concept section 8.3): the steepest point is the middle of a face; move up to where the face a stand would cut fits the reach,
                        // so the top slice of a tall face is worked from the higher bench instead of being skipped
                        var spec = baseOpts.Spec ?? ExcavatorSpec.Presets[i % ExcavatorSpec.Presets.Length];
                        var o = new MiningOptions { Spec = spec, CutDepth = 6f };
                        _benchGridWorld ??= store.ExactWorld == null ? new ExactDigWorld(store) : null;
                        var (raised, steps) = CutBlockPlan.RaiseToReachableBench(store, seed, Math.Min(baseOpts.HighWindow, spec.MaxBench),
                            80.0 * Math.PI / 180.0, MiningPlan.ClearanceRadius(o), MiningPlan.OuterRadius(o), Math.Tan(baseOpts.BatterDeg * Math.PI / 180.0), gridWorld: _benchGridWorld,
                            standOffM: MiningPlan.StandOff(o));   // the stations stand StandOff in front of the line traced through the seed: judge that stand, not the line
                        BenchRaiseSteps.Add(steps);
                        seed = SnapToWorldLattice(raised, store.PlanningOriginX, store.PlanningOriginY, SeedSnapM);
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
                    if (LevelSpreaderTrack) straightLine = TrimDumpLineToTrack(store, straightLine, dumpRight);
                    chosenDumps.Add((straightLine, recult, dumpRight));
                }
            } else {
                for (int j = 0; j < spreaderCount; ++j) {
                    bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                    Vector2 seed = pitFloor - miningDir * MathF.Min(320f, pitMask.PitRadiusM * 0.75f) + lateralPivotDir * (220f * (j - 0.5f));
                    seed = new Vector2(Math.Clamp(seed.X, 120f, (float)store.WidthMetres - 120f), Math.Clamp(seed.Y, 120f, (float)store.HeightMetres - 120f));
                    var scored = new List<(float score, Vector2 pos)>();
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
                            if (MathF.Abs(dropTowardPit) > 12f || !IsRecultStand(store, d.pos)) continue;
                            score = oppBonus - d.slopeDeg * 4f - MathF.Abs(dropTowardPit) * 1.5f - MathF.Abs(distPit - 900f) * 0.05f;
                        } else {
                            if (dropTowardPit < 8f) continue;
                            score = oppBonus + MathF.Min(dropTowardPit, 40f) * 2.5f - d.slopeDeg * 3.5f - MathF.Abs(distPit - 650f) * 0.06f;
                        }
                        scored.Add((score, d.pos));
                    }

                    // the dump room each of the best-scored candidates really has (fill below the dump height within the boom's reach along the whole bench):
                    // a bench with no room below it fills in minutes, and then the belt interlock stops every excavator feeding it (Hambach 10 km block:
                    // a low-dump bench on the pit floor took 1,670 m3 in all). The best-scored candidate with enough room wins; if none has enough, the roomiest.
                    var choice = ChooseDumpBench(scored, seed, cand => {
                        var line = BuildLevelDumpBenchLine(store, cand, 440f);
                        Vector2 segDir = line[1] - line[0];
                        Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                        bool right = ChooseLevelDumpSide(store, 0.5f * (line[0] + line[1]), rightSide, recult);
                        right = ChooseBenchDumpSide(store, line, right, recult, out double room);   // I2b at the choice
                        if (LevelSpreaderTrack) { line = TrimDumpLineToTrack(store, line, right); room = DumpRoomM3(store, line, right, recult); }   // the room is measured over the stretch the spreader can travel
                        return (line, right, room);
                    });
                    List<Vector2> straightLine = choice.line;
                    bool dumpRight = choice.dumpRight;
                    double bestRoom = choice.roomM3;
                    DumpRoomAtStartM3.Add(bestRoom);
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
            net.SpreaderLineCapacityBankM3PerHour = CitedSpreaderClass ? CitedRatings.SpreaderLineBankM3PerHour : 10000.0 / 1.25;
            net.BuildMultiTopology(store, excInputs, spInputs, bunkerPos, rimPivot);

            // 3. Create spreaders oriented along their contour-matched Kippstrosse
            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                var seg = net.DumpBenchBySpreaderId[sid];
                bool recultivationSpreader = chosenDumps[j].recultivate;
                var agent = new SpreaderAgent {
                    Mode = recultivationSpreader ? DumpMode.Hochschuettung : DumpMode.Tiefschuettung,
                    TargetLiftM = recultivationSpreader ? SpreaderAgent.HighDumpLiftM : 0.0,
                    DumpToRight = chosenDumps[j].dumpRight
                };
                if (CitedSpreaderClass) agent.CapacityBankM3PerHour = CitedRatings.SpreaderLooseM3PerHour / SpreaderAgent.SwellFactor;
                agent.AdvanceOnlyWhenArcFull = SpreaderSlewingBlocks; if (BoundShiftEarthwork) agent.MaxShiftEarthworkM3 = SpreaderAgent.ShiftEarthworkBoundM3; agent.GradeToChord = ShiftGradeToChord;
                agent.ResetToConveyor(store, seg);
                using (SimPerfCensus.Measure("UpdateBswAndSpreader"))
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
                    PlannedBlocks = baseOpts.PlannedBlocks,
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
                if (DeepCutFromFlatTop && opts.PlannedBlocks && opts.Kind == CutKind.High && i < BenchRaiseSteps.Count && BenchRaiseSteps[i] > 0
                    && MeanFaceHeightM(store, stations, unit.Z) < FlatTopFaceFraction * opts.HighWindow) {
                    // H1 raised this stand to the top of a face taller than the reach, where almost nothing stands above its working level (doc 9.13h,
                    // owner choice B 2026-12-17): the stand digs high and deep, the deep slice lowers the top of the face below the machine's level.
                    // Judged at the machine's working level after it has its ground (the stands along the bench are graded to it); opts is the unit's own.
                    opts.Kind = CutKind.HighDeep;
                    opts.DeepWindow = (float)Math.Min(DeepCutM, opts.HighWindow);
                    DeepTopStands.Add($"Bagger_{i + 1}");
                }
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
                unit.ThrottleToBelt = ThrottleExcavatorsToBelt; unit.WheelFeed = ExcavatorWheelFeed;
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

        int _stepCounter;
        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, out List<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            touchedTiles = new List<int>();
            if (!IsActive || store == null) return;
            using var _censusStep = SimPerfCensus.Measure("CoordStep");
            var touched = new HashSet<int>();
            foreach (int t in net.TakeTouchedTiles()) touched.Add(t);

            bool tryParallel = ParallelExcavatorCuts
                && store.DigMode == DigMode.ExactBoolean
                && store.Tiles != null
                && Excavators.Count >= 2
                && (store.ExactWorld == null || store.ExactWorld.TestHook == null);

            if (!tryParallel) {
                for (int i = 0; i < Excavators.Count; ++i) {
                    var ex = Excavators[i];
                    if (TimeModel != null && ex.Timeline == null) ex.Timeline = TimeModel.For(ex.Id);
                    if (!ex.FlowConfigured) ex.ConfigureFlow(Flow);
                    ex.BackgroundPlanner = ParallelExcavatorCuts ? BackgroundPlanner : null;
                    if (ex.ControlMode == ControlMode.Manual) {
                        using (SimPerfCensus.Measure("ManualStep")) {
                            if (EgoEngine != null && EgoEngine.IsActive && EgoEngine.UnitId == ex.Id) {
                                ManualController.Obstacles = ObstaclesAround(ex, net);
                                LastManualStep = ManualController.ProcessEgoEngineStep(ex, EgoEngine, simDt, realDt, store, net, touched, coalAssayFn);
                            } else {
                                var coordInput = ManualInput;
                                coordInput.FunSpeedMultiplier = 1f;
                                LastManualStep = ManualController.Step(ex, coordInput, simDt, realDt, store, net, touched, coalAssayFn);
                            }
                        }
                        using (SimPerfCensus.Measure("UpdateExcavatorTail"))
                            net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id, disconnectSteepBridge: true);
                    } else {
                        using (SimPerfCensus.Measure("ExcavatorStep"))
                            ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                        using (SimPerfCensus.Measure("UpdateExcavatorTail"))
                            net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
                    }
                }
            } else {
                StepExcavatorsParallelWhenDisjoint(simDt, realDt, store, net, touched, coalAssayFn);
            }

            using (SimPerfCensus.Measure("ConveyorStep"))
                net.Step(simDt, sid => _spreaderById.TryGetValue(sid, out var sp) ? sp : null);

            _simSeconds += simDt;
            foreach (var (sid, _, agent, bench) in Spreaders) {
                if (!_spreaderFlowApplied.Contains(agent)) {
                    _spreaderFlowApplied.Add(agent);
                    agent.Availability = Flow.UseAvailability
                        ? new MachineAvailability(Flow.SpreaderMtbfHours, Flow.SpreaderMttrHours, MachineAvailability.SeedFromId(sid) ^ (Flow.Seed * 0x2545F4914F6CDD1DUL) ^ 0xABCDEFUL)
                        : null;
                }
                List<int> dt;
                using (SimPerfCensus.Measure("SpreaderStep"))
                    agent.Step(simDt, store, bench, out dt);
                foreach (int t in dt) touched.Add(t);
                if (MeasuredStripCapacity && double.IsNaN(agent.MeasuredStripLooseM3)) agent.MeasuredStripLooseM3 = DumpRoomM3(store, bench.Points, agent.DumpToRight, agent.Mode == DumpMode.Hochschuettung);
                bool planned = agent.PlannedShiftDue(ShiftCapacityLooseM3(MeasuredStripCapacity, agent.MeasuredStripLooseM3, StripCapacityLooseM3(bench.LengthM)));
                // canary hook: every ForceShiftEveryHours a spreader tries to move its bench (the move is priced and bounded as any other), so
                // later moves run onto rougher ground; the clock restarts at each move
                if (ForceShiftEveryHours > 0.0 && !double.IsInfinity(ForceShiftEveryHours)) {   // NaN (default), zero, negative or infinite: off
                    if (!_lastForcedMoveS.TryGetValue(sid, out double t0) || GetSpreaderShiftCount(sid) != _forcedMoveCount.GetValueOrDefault(sid)) { _lastForcedMoveS[sid] = _simSeconds; _forcedMoveCount[sid] = GetSpreaderShiftCount(sid); t0 = _simSeconds; }
                    if (_simSeconds - t0 >= ForceShiftEveryHours * 3600.0) planned = true;
                }
                bool stuck = agent.IsStuckForShift || planned;
                if (stuck) agent.ResetStuckStreak();   // retry the move once an hour at most
                if (agent.ConsumePassWrapped() || stuck) {
                    using (SimPerfCensus.Measure("SpreaderShift"))
                    if (agent.Mode == DumpMode.Hochschuettung) {
                        // Hochschuettung: retreat only if the shifted track & crawler path stay strictly level (never climb a bench wall)
                        // the retreat looks for ground that needs no regrading first (24, 48, 72 m back); only when there is none, dozers regrade the first step
                        float sgn = agent.DumpToRight ? 1f : -1f, retreatShift = 24f * sgn;
                        bool retreatOk = false;
                        foreach (float dist in new[] { 24f, 48f, 72f }) {
                            float cand = dist * sgn;
                            if (agent.IsShiftTrackLevel(store, bench, cand) || agent.IsSelfBuiltTrackReady(store, bench, cand)) { retreatShift = cand; retreatOk = true; break; }
                        }
                        if (!retreatOk) retreatOk = agent.MoveTrackReady(store, bench, retreatShift, _dumpPlanumTouched);
                        if (retreatOk) {
                            net.ShiftDumpConveyor(store, sid, retreatShift);
                            agent.RefreshBenchPlanum(store, bench);
                            agent.SyncPoseFromBsw(store, bench);
                            _spreaderShiftCountById[sid] = GetSpreaderShiftCount(sid) + 1;
                            agent.NoteDumpBenchMoved(); agent.HoldForDozers(); agent.MeasuredStripLooseM3 = double.NaN;   // re-measured for the new strip at the next step
                        }
                    } else {
                        // Tiefschuettung: advance the Kippstrossenband forward ONTO the newly filled flush terrace once ready & level
                        float forwardShift = agent.DumpToRight ? -24f : 24f;
                        float useShift = forwardShift;
                        bool ok = agent.IsForwardStripReadyForShift(store, bench, forwardShift)
                            && agent.MoveTrackReady(store, bench, forwardShift, _dumpPlanumTouched);
                        if (!ok && stuck) {   // full and the strip ahead cannot be used: move back onto ground that can be levelled
                            useShift = -forwardShift;
                            ok = agent.MoveTrackReady(store, bench, useShift, _dumpPlanumTouched);
                        }
                        if (ok) {
                            net.ShiftDumpConveyor(store, sid, useShift);
                            agent.RefreshBenchPlanum(store, bench);
                            agent.SyncPoseFromBsw(store, bench);
                            _spreaderShiftCountById[sid] = GetSpreaderShiftCount(sid) + 1;
                            agent.NoteDumpBenchMoved(); agent.HoldForDozers(); agent.MeasuredStripLooseM3 = double.NaN;   // re-measured for the new strip at the next step
                        }
                    }
                }
                using (SimPerfCensus.Measure("UpdateBswAndSpreader"))
                    net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
            }

            foreach (int t in _dumpPlanumTouched) touched.Add(t);
            _dumpPlanumTouched.Clear();
            // invariant I2: ground changed under a belt (digging, dumping) is graded back before the step ends, booked as earthwork
            if ((++_stepCounter & 63) == 0) {
                using (SimPerfCensus.Measure("MaintainBeltGrade"))
                    net.MaintainBeltGrade(store);   // backstop only: the edits themselves repair belts (DgmTileStore.ProtectLine)
            }
            if (DesignSchedule != null) {
                bool needCheck = (_stepCounter & 63) == 0;
                if (!needCheck) {
                    foreach (var ex in Excavators) {
                        if (_activeDesignBlocks.TryGetValue(ex.Id, out var e) && (ex.PassLog.Count > e.startPassCount || ex.EmptySweepPasses > e.startEmptyPasses)) { needCheck = true; break; }
                    }
                }
                if (needCheck) AdvanceDesignBlocks(store, net);
            }
            foreach (int t in net.TakeTouchedTiles()) touched.Add(t);
            touchedTiles.AddRange(touched);

            // Publish an immutable COW height snapshot whenever terrain changed (or on first step) so the
            // decoupled 60 Hz Ego kinematics path reads fresh heights lock-free.
            if (EgoEngine != null && (touched.Count > 0 || store.LatestHeightSnapshot == null))
                store.CaptureHeightSnapshot();

            // Speculatively prefetch next-station routes on background threads in fixed excavator order 0..N-1
            // (only after ZRef is computed so COW Clone() never perturbs single-thread first-use semantics).
            if (ParallelExcavatorCuts && store.ZRefComputed && store.Tiles != null) {
                for (int i = 0; i < Excavators.Count; ++i) {
                    var ex = Excavators[i];
                    if (ex.ControlMode == ControlMode.Manual) continue;
                    if (ex.Phase == ExcavatorPhase.Cutting && ex.TerraceIndex >= ex.TerraceCount - 1
                        && ex.StationIndex + 1 < ex.Stations.Count) {
                        var nextSt = ex.Stations[ex.StationIndex + 1];
                        if (Vector2.Distance(ex.Pos, nextSt.Pivot) > 1.0f) {
                            BackgroundPlanner.PrefetchRoute(ex.Id, i, store, ex.Pos, nextSt.Pivot,
                                ex.Spec?.MaxTravelGradeDeg ?? 3.18);
                        }
                    }
                }
            }
        }

        readonly List<int> _dumpPlanumTouched = new List<int>();

        /// <summary> Dump strip model: the move of the dump bench is planned from the filled volume (the owner's model: 25 m high, 60 m wide, bench long), not left to the moment the spreader is stuck. </summary>
        public FaceAdvanceModel DumpStrip { get; set; } = new FaceAdvanceModel();
        /// <summary> The planned dump-bench move is due at a share of the strip room MEASURED along the bench (DumpRoomM3), not of the 25 m x 60 m model strip, which a deep dump into a pit exceeds several times (concept doc 9.13i). Off: the model strip (before 9.13i). </summary>
        public bool MeasuredStripCapacity { get; set; } = true;
        /// <summary> R3 (concept doc 9.14): a dump bench move is refused when its dozer earthwork is above one shift of the crew (<see cref="SpreaderAgent.ShiftEarthworkBoundM3"/>); off = the old 400,000 m3 cap. </summary>
        public bool BoundShiftEarthwork { get; set; } = true;
        /// <summary> Doc 9.14: a moved track is graded to its roughness contract, on a copy first (SpreaderAgent.GradeToChord). False: the old grading (before 9.14). </summary>
        public bool ShiftGradeToChord { get; set; } = true;
        /// <summary> Test/canary hook: a spreader tries to move its bench once this many simulated hours passed since its last move (NaN = never). </summary>
        public double ForceShiftEveryHours { get; set; } = double.NaN;
        readonly Dictionary<string, double> _lastForcedMoveS = new Dictionary<string, double>();
        readonly Dictionary<string, int> _forcedMoveCount = new Dictionary<string, int>();
        double _simSeconds;
        /// <summary> The strip capacity the planned move is judged against: the measured room when on and measured (positive), else the model strip. </summary>
        internal static double ShiftCapacityLooseM3(bool measuredOn, double measuredLooseM3, double modelLooseM3)
            => measuredOn && !double.IsNaN(measuredLooseM3) && measuredLooseM3 > 0.0 ? measuredLooseM3 : modelLooseM3;
        double StripCapacityLooseM3(double benchLengthM) => benchLengthM * DumpStrip.DumpHeightM * DumpStrip.DumpWidthM;

        /// <summary>
        /// The excavator step with the expensive part of the exact cuts done ahead in parallel. Each excavator's <see cref="AutoExcavatorUnit.Step"/> runs serially
        /// in fixed order, exactly as without this option (every rule of the strip loop, the store's invariants, belt repairs and books stay in one place); before
        /// it, the cuts the loops are forecast to make are prepared in parallel for excavators whose chunk envelopes are disjoint, and offered to the exact world.
        /// A cut uses a prepared result only if its arguments match bit for bit and the cells and chunks the preparation read are unchanged
        /// (<see cref="ExactDigWorld.SpeculationHolds"/>), so the run is bit-identical to the serial one by construction; a wrong forecast only costs time.
        /// </summary>
        void StepExcavatorsParallelWhenDisjoint(
            float simDt, float realDt, DgmTileStore store, ConveyorNetwork net,
            HashSet<int> touched,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn)
        {
            int n = Excavators.Count;
            for (int i = 0; i < n; ++i) {
                var ex = Excavators[i];
                if (TimeModel != null && ex.Timeline == null) ex.Timeline = TimeModel.For(ex.Id);
                if (!ex.FlowConfigured) ex.ConfigureFlow(Flow);
                ex.BackgroundPlanner = BackgroundPlanner;
            }
            // nothing is created or computed ahead of the serial step (the exact world is made by the first exact cut, the reference level at its first use:
            // made earlier, they would differ from the serial run)
            if (store.ExactWorld != null && store.ZRefComputed) {
                using (SimPerfCensus.Measure("PrepareCutsAhead"))
                    PrepareCutsAhead(simDt, store, net);
            }
            try {
                for (int i = 0; i < n; ++i) {
                    var ex = Excavators[i];
                    if (ex.ControlMode == ControlMode.Manual) {
                        using (SimPerfCensus.Measure("ManualStep")) {
                            if (EgoEngine != null && EgoEngine.IsActive && EgoEngine.UnitId == ex.Id) {
                                ManualController.Obstacles = ObstaclesAround(ex, net);
                                LastManualStep = ManualController.ProcessEgoEngineStep(ex, EgoEngine, simDt, realDt, store, net, touched, coalAssayFn);
                            } else {
                                var coordInput = ManualInput;
                                coordInput.FunSpeedMultiplier = 1f;
                                LastManualStep = ManualController.Step(ex, coordInput, simDt, realDt, store, net, touched, coalAssayFn);
                            }
                        }
                        using (SimPerfCensus.Measure("UpdateExcavatorTail"))
                            net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id, disconnectSteepBridge: true);
                    } else {
                        using (SimPerfCensus.Measure("ExcavatorStep"))
                            ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                        using (SimPerfCensus.Measure("UpdateExcavatorTail"))
                            net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
                    }
                }
            } finally {
                store.ExactWorld?.ClearSpeculativeCuts();
            }
        }

        void PrepareCutsAhead(float simDt, DgmTileStore store, ConveyorNetwork net)
        {
            int n = Excavators.Count;
            // 1. O(1) pre-check: nothing to prepare unless >= 2 excavators will cut this step
            int readyCount = 0;
            var ready = new bool[n];
            for (int i = 0; i < n; ++i)
                if (Excavators[i].WillAttemptCutThisStep(simDt, net)) { ready[i] = true; readyCount++; }
            if (readyCount < 2) return;

            // 2. forecasts with conservative chunk envelopes
            var plans = new AutoExcavatorUnit.SpeculativeStepPlan[n];
            int cuttingCount = 0;
            for (int i = 0; i < n; ++i) {
                if (!ready[i]) continue;
                plans[i] = Excavators[i].TryPlanSpeculativeStep(simDt, store, net);
                if (plans[i] != null) cuttingCount++;
            }
            if (cuttingCount < 2) return;

            // 3. a conflict-free wave in fixed excavator order: an excavator whose envelope meets an earlier one's (or shares its face belt) is not prepared ahead
            // (the parallel preparations read chunk meshes and must not share any), nor one with a stale chunk in its envelope (the serial cut resyncs it first)
            var occupiedChunks = new HashSet<long>();
            var usedFaceSegs = new HashSet<ConveyorSegment>();
            var wave = new List<int>(cuttingCount);
            for (int i = 0; i < n; ++i) {
                if (plans[i] == null) continue;
                var env = plans[i].Envelope;
                bool overlapsChunk = env.Overlaps(occupiedChunks);
                bool overlapsBelt = plans[i].FaceSegment != null && usedFaceSegs.Contains(plans[i].FaceSegment);
                if (overlapsChunk || overlapsBelt) SerialOverlapFallbacks++;
                else if (!store.ExactWorld.HasStaleChunkInEnvelope(env)) wave.Add(i);
                occupiedChunks.UnionWith(env);
                if (plans[i].FaceSegment != null) usedFaceSegs.Add(plans[i].FaceSegment);
            }
            if (wave.Count < 2) return;

            // 4. prepare in parallel (read-only on the store and the world), offer in fixed order
            ParallelCutBatches++;
            ParallelPreparedExcavatorSteps += wave.Count;
            var prepared = new List<ExactDigWorld.PreparedExactCut>[wave.Count];
            Parallel.For(0, wave.Count, k => { prepared[k] = Excavators[wave[k]].PrepareSpeculativeCuts(plans[wave[k]], store); });
            int withCut = 0;
            for (int k = 0; k < wave.Count; ++k) {
                bool any = false;
                foreach (var p in prepared[k]) {
                    if (p.Succeeded && p.Work != null && p.Work.Count > 0) any = true;
                    store.ExactWorld.OfferSpeculativeCut(p);
                }
                if (any) withCut++;
            }
            if (withCut >= 2) ParallelMultiCutBatches++;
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
                    PlannedBlocks = baseOpts?.PlannedBlocks ?? first.Options.PlannedBlocks,
                    Terraces = 0,
                    TopDown = true,
                    BothDirections = true,
                    Spec = first.Spec
                };
                var stations = MiningPlan.Build(contour, opts).SelectMany(p => p.Stations).ToList();
                var replacement = new AutoExcavatorUnit(first.Id, first.Label, first.AssignedSpreaderId, first.Spec, contour, stations, opts);
                replacement.ThrottleToBelt = ThrottleExcavatorsToBelt; replacement.WheelFeed = ExcavatorWheelFeed;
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
            if (LevelSpreaderTrack) straightLine = TrimDumpLineToTrack(store, straightLine, dumpRight);

            if (HasMachines && Spreaders.Count > 0 && net != null) {
                var (sid, label, agent, _) = Spreaders[0];
                if (mode.HasValue) {
                    agent.Mode = mode.Value;
                    agent.TargetLiftM = mode.Value == DumpMode.Hochschuettung ? SpreaderAgent.HighDumpLiftM : 0.0;
                }
                agent.DumpToRight = dumpRight;
                RebuildAutoTopology(store, net, overrideSpreader0Line: straightLine);
                if (net.DumpBenchBySpreaderId.TryGetValue(sid, out var newBench)) {
                    agent.ResetToConveyor(store, newBench);
                    using (SimPerfCensus.Measure("UpdateBswAndSpreader"))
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
                    using (SimPerfCensus.Measure("UpdateBswAndSpreader"))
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

        /// <summary>
        /// Dump plan layout rule (docs/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md section 9.2, amendment): a dump bench is laid only over the stretch its
        /// spreader can travel by its own step test (<see cref="SpreaderAgent.TraversableRange"/>), so a spreader can never be laid where it cannot move
        /// along its belt. Off: the old layout (the belt line level, the crawler line 45 m beside it on whatever ground is there).
        /// </summary>
        public bool LevelSpreaderTrack { get; set; } = true;

        /// <summary>
        /// The longest stretch of the straight dump line <paramref name="line"/> that a spreader can travel along by its own step test, over start points every
        /// 30 m; the returned line runs over that stretch only (the spreader starts inside it). The line itself if it is shorter than 2 m.
        /// </summary>
        public static List<Vector2> TrimDumpLineToTrack(DgmTileStore store, List<Vector2> line, bool dumpRight)
        {
            if (store == null || line == null || line.Count < 2) return line;
            Vector2 a = line[0], b = line[line.Count - 1];
            float len = Vector2.Distance(a, b);
            if (len < 2f) return line;
            Vector2 dir = (b - a) / len;
            double bestD0 = 0, bestD1 = 0;
            for (double st = Math.Min(20.0, len * 0.1); st <= len - Math.Min(20.0, len * 0.1) + 1e-6; st += 30.0) {
                var (d0, d1) = SpreaderAgent.TraversableRange(store, a, b, dumpRight, st);
                if (d1 - d0 > bestD1 - bestD0) { bestD0 = d0; bestD1 = d1; }
            }
            // the spreader keeps an end margin of min(20 m, a tenth of the bench) inside its belt: widen the line by that margin so the travelled stretch is the whole range
            double m = Math.Min(20.0, Math.Max(0.0, bestD1 - bestD0) * 0.125);
            double s0 = Math.Max(0.0, bestD0 - m), s1 = Math.Min(len, bestD1 + m);
            if (s1 - s0 < 2.0) return line;
            return new List<Vector2> { a + dir * (float)s0, a + dir * (float)s1 };
        }

        /// <summary> loose m3 of fill room a dump bench must offer to be chosen before a better-scored one without it (about two weeks of one spreader's share) </summary>
        public const double MinDumpRoomM3 = 1.5e6;
        /// <summary> how many of the best-scored dump candidates get their room measured </summary>
        public const int DumpCandidatesMeasured = 16;
        /// <summary> measured fill room (loose m3) of each spreader's dump bench when Auto Mode started (<see cref="DumpRoomM3"/>) </summary>
        public List<double> DumpRoomAtStartM3 { get; } = new List<double>();

        /// <summary> a recultivation (high-dump) spreader stands on dumped or mined ground at least this far below the plateau (<see cref="PlateauZ"/>) </summary>
        public const float RecultMinBelowPlateauM = 25f;
        /// <summary> ... and at most this far below it (deeper ground belongs to the low-dump spreaders) </summary>
        public const float RecultMaxBelowPlateauM = 150f;
        /// <summary> half size of the square window <see cref="PlateauZ"/> looks at </summary>
        public const float PlateauWindowM = 3000f;

        /// <summary>
        /// Height of the unmined plateau around <paramref name="p"/>: the most common height (2 m bins, 50 m sample grid) in a window of
        /// +-<see cref="PlateauWindowM"/> clipped to the block. Unmined plateau is the one level that covers much ground; the pit's heights spread over
        /// hundreds of metres and an outer dump is small. Local, because the Hambach plateau falls ~40 m across the block; not
        /// <see cref="DgmTileStore.ZRef"/> (90th percentile), which lies on the outer dump's crown there (211 m vs a ~80-115 m plateau); and not the highest
        /// ground nearby, which next to an outer dump makes plateau look like pit.
        /// </summary>
        public static float PlateauZ(DgmTileStore store, Vector2 p)
        {
            if (store == null || store.Tiles == null) return 0f;
            float w = (float)store.WidthMetres, h = (float)store.HeightMetres;
            float x0 = MathF.Max(0f, p.X - PlateauWindowM), x1 = MathF.Min(w - 1f, p.X + PlateauWindowM);
            float y0 = MathF.Max(0f, p.Y - PlateauWindowM), y1 = MathF.Min(h - 1f, p.Y + PlateauWindowM);
            var counts = new Dictionary<int, int>();
            for (float y = y0; y <= y1; y += 50f)
                for (float x = x0; x <= x1; x += 50f) {
                    int bin = (int)MathF.Floor(store.SampleHeight(x, y) / 2f);
                    counts[bin] = counts.TryGetValue(bin, out int c) ? c + 1 : 1;
                }
            int best = 0, bestN = -1;
            foreach (var kv in counts) if (kv.Value > bestN || (kv.Value == bestN && kv.Key > best)) { best = kv.Key; bestN = kv.Value; }
            return best * 2f + 1f;
        }

        /// <summary> whether <paramref name="p"/> is a stand for the recultivation spreader: inside the pit (on mined or dumped ground), not on unmined plateau </summary>
        internal static bool IsRecultStand(DgmTileStore store, Vector2 p)
        {
            float d = PlateauZ(store, p) - store.SampleHeight(p.X, p.Y);
            return d >= RecultMinBelowPlateauM && d <= RecultMaxBelowPlateauM;
        }

        /// <summary>
        /// Picks a dump bench from scored candidates: the <see cref="DumpCandidatesMeasured"/> best-scored candidates are measured in score order (ties keep
        /// list order) and the first whose room reaches <see cref="MinDumpRoomM3"/> wins; when none does, the roomiest (the first of equal ones). No candidate:
        /// <paramref name="seed"/> is measured and taken. <paramref name="measure"/> builds the bench at a candidate and returns its line, dump side and room.
        /// </summary>
        public static (List<Vector2> line, bool dumpRight, double roomM3) ChooseDumpBench(IReadOnlyList<(float score, Vector2 pos)> scored, Vector2 seed,
            Func<Vector2, (List<Vector2> line, bool dumpRight, double roomM3)> measure)
        {
            var tries = (scored ?? Array.Empty<(float score, Vector2 pos)>()).OrderByDescending(c => c.score).Select(c => c.pos).Take(DumpCandidatesMeasured).ToList();
            if (tries.Count == 0) tries.Add(seed);
            (List<Vector2> line, bool dumpRight, double roomM3) best = default;
            double bestRoom = double.NegativeInfinity;
            foreach (var cand in tries) {
                var m = measure(cand);
                if (m.roomM3 >= MinDumpRoomM3) return m;
                if (m.roomM3 > bestRoom) { best = m; bestRoom = m.roomM3; }
            }
            return best;
        }

        /// <summary>
        /// Fill room (loose m3) the spreader of a dump bench along <paramref name="line"/> can reach: the volume between the ground and the dump height (bench
        /// planum, plus <see cref="SpreaderAgent"/>'s high-dump lift for <paramref name="highDump"/>) in the cells within 25 m of the discharge tip, over every
        /// stand along the bench (every 20 m) and every slew angle of the boom (+-50 deg, 100 m, 45 m bridge to the dump side). A 5 m grid, each cell counted
        /// once. An estimate of the room, not of the repose-capped terrace shape DgmTileStore.DumpTerrace builds.
        /// </summary>
        public static double DumpRoomM3(DgmTileStore store, IReadOnlyList<Vector2> line, bool dumpRight, bool highDump)
        {
            if (store == null || line == null || line.Count < 2) return 0;
            Vector2 a = line[0], b = line[line.Count - 1];
            float len = Vector2.Distance(a, b);
            if (len < 1f) return 0;
            Vector2 dir = (b - a) / len, right = new Vector2(dir.Y, -dir.X), n = dumpRight ? right : -right;
            var zs = new double[9];
            for (int i = 0; i < 9; ++i) { Vector2 p = Vector2.Lerp(a, b, i / 8f); zs[i] = store.SampleHeight(Math.Clamp(p.X, 10.0, store.WidthMetres - 10.0), Math.Clamp(p.Y, 10.0, store.HeightMetres - 10.0)); }
            Array.Sort(zs);
            double target = zs[4] + (highDump ? SpreaderAgent.HighDumpLiftM : 0.0);
            const float cell = 5f, rTip = 25f;
            var seen = new HashSet<long>();
            double room = 0;
            float yaw = MathF.Atan2(n.Y, n.X);
            for (float d = MathF.Min(20f, len * 0.1f); d <= len - MathF.Min(20f, len * 0.1f) + 1e-3f; d += 20f) {
                Vector2 stand = a + dir * d + n * (float)SpreaderAgent.BridgePerpOffsetM;
                for (int k = -5; k <= 5; ++k) {
                    float ang = yaw + k * (10f * MathF.PI / 180f);
                    Vector2 tip = stand + new Vector2(MathF.Cos(ang), MathF.Sin(ang)) * (float)SpreaderAgent.BoomLengthM;
                    int cx0 = (int)MathF.Floor((tip.X - rTip) / cell), cx1 = (int)MathF.Floor((tip.X + rTip) / cell);
                    int cy0 = (int)MathF.Floor((tip.Y - rTip) / cell), cy1 = (int)MathF.Floor((tip.Y + rTip) / cell);
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cx = cx0; cx <= cx1; ++cx) {
                            float x = (cx + 0.5f) * cell, y = (cy + 0.5f) * cell;
                            if ((x - tip.X) * (x - tip.X) + (y - tip.Y) * (y - tip.Y) > rTip * rTip) continue;
                            if (x < 1f || y < 1f || x > store.WidthMetres - 1.0 || y > store.HeightMetres - 1.0) continue;
                            if (!seen.Add(((long)cy << 32) | (uint)cx)) continue;
                            double z = store.SampleHeight(x, y);
                            if (z < target) room += (target - z) * cell * cell;
                        }
                }
            }
            return room;
        }

        /// <summary>
        /// The dump side of a bench (invariant I2b at the choice): the preferred side unless its bridge from the BSW rail to the crawler stand would climb more than the belt grade somewhere along the bench and the other side's does not.
        /// <paramref name="roomM3"/> is the dump room of the chosen side; it is 0 when no side fits, so a bench that fits is preferred over one that does not.
        /// </summary>
        internal static bool ChooseBenchDumpSide(DgmTileStore store, IReadOnlyList<Vector2> line, bool preferredRight, bool recult, out double roomM3)
        {
            bool right = BridgeFittingSide(store, line, preferredRight);
            roomM3 = DumpRoomM3(store, line, right, recult);
            if (MaxBridgeInclineTan(store, line, right) > BridgeTanLimit) roomM3 = 0;
            return right;
        }

        /// <summary> the incline limit of a machine bridge (invariant I2b): belt grade plus tolerance </summary>
        internal static readonly double BridgeTanLimit = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0);

        /// <summary> the dump side to use: the preferred one, unless its bridge is too steep somewhere along the bench and the other side's is not </summary>
        internal static bool BridgeFittingSide(DgmTileStore store, IReadOnlyList<Vector2> line, bool preferredRight)
            => MaxBridgeInclineTan(store, line, preferredRight) > BridgeTanLimit && MaxBridgeInclineTan(store, line, !preferredRight) <= BridgeTanLimit ? !preferredRight : preferredRight;

        /// <summary> steepest bridge incline (tan) between the rail of a dump bench and the crawler stand <see cref="SpreaderAgent.BridgePerpOffsetM"/> to its dump side (divided by physical <see cref="SpreaderAgent.BridgeLengthM"/>), at stands every 20 m along the bench </summary>
        internal static double MaxBridgeInclineTan(DgmTileStore store, IReadOnlyList<Vector2> line, bool dumpRight)
        {
            if (store == null || line == null || line.Count < 2) return 0;
            Vector2 a = line[0], b = line[line.Count - 1];
            float len = Vector2.Distance(a, b);
            if (len < 1f) return 0;
            Vector2 dir = (b - a) / len, right = new Vector2(dir.Y, -dir.X), n = dumpRight ? right : -right;
            double worst = 0;
            for (float d = 0f; d <= len + 1e-3f; d += 20f) {
                Vector2 rail = a + dir * MathF.Min(d, len), stand = rail + n * (float)SpreaderAgent.BridgePerpOffsetM;
                double dz = Math.Abs(store.SampleHeight(rail.X, rail.Y) - store.SampleHeight(stand.X, stand.Y));
                worst = Math.Max(worst, dz / SpreaderAgent.BridgeLengthM);
            }
            return worst;
        }

        static bool ChooseLevelDumpSide(DgmTileStore store, Vector2 mid, Vector2 rightSide, bool recult)
        {
            float zMid = store.SampleHeight(mid.X, mid.Y);
            float zCrawlR = store.SampleHeight(mid.X + rightSide.X * (float)SpreaderAgent.BridgePerpOffsetM, mid.Y + rightSide.Y * (float)SpreaderAgent.BridgePerpOffsetM);
            float zCrawlL = store.SampleHeight(mid.X - rightSide.X * (float)SpreaderAgent.BridgePerpOffsetM, mid.Y - rightSide.Y * (float)SpreaderAgent.BridgePerpOffsetM);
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

namespace LigniteDesktop
{
    /// <summary> Travel of one machine over a run: what the continuous grade check saw, as a validity record </summary>
    public sealed class TravelCoverageRow
    {
        public string Id = "";
        public double KmTravelled, MaxGradeDeg, MaxCrossDeg, P95GradeDeg, P95CrossDeg;
        public int GradeViolations, BlockedStations, AccessRoads;
        public bool Blocked;
    }

    public static class TravelCoverage
    {
        /// <summary> Standard horizon (hours) of the travel validity check: longer than the first pass over untouched ground (about 280 h for the slowest machine on the Hambach block). Decided 2026-12-15; the 1 km rule is unchanged. </summary>
        public const double StandardHorizonHours = 480.0;

        static double Percentile(double[] hist, double p)
        {
            double tot = hist.Sum(); if (tot <= 0) return 0.0;
            double acc = 0.0;
            for (int i = 0; i < hist.Length; ++i) { acc += hist[i]; if (acc >= p * tot) return (i + 1) * 0.5; }
            return hist.Length * 0.5;
        }

        public static List<TravelCoverageRow> Summarize(IEnumerable<AutoExcavatorUnit> units)
            => units.Select(u => new TravelCoverageRow {
                Id = u.Id, KmTravelled = u.TravelledM / 1000.0, MaxGradeDeg = u.MaxCrawlerGradeDeg, MaxCrossDeg = u.MaxCrossSlopeDeg,
                P95GradeDeg = Percentile(u.TravelGradeHistM, 0.95), P95CrossDeg = Percentile(u.TravelCrossHistM, 0.95),
                GradeViolations = u.GradeViolations, BlockedStations = u.BlockedStations, AccessRoads = u.AccessRoadsBuilt, Blocked = u.Phase == ExcavatorPhase.Blocked
            }).ToList();

        /// <summary>
        /// A run only counts as a check of the travel limits when every machine drove at least <paramref name="minKmPerMachine"/>: otherwise the check saw too little ground.
        /// Returns the reason when the run is invalid, null when valid. A violation or a blocked machine is a failed run, not an invalid one.
        /// </summary>
        /// <summary> Travel per Mm3 of bank volume of the passes after the first one of a machine (the first pass digs the whole sector of untouched ground). Returns passes counted; km/Mm3 is 0 when there is none. </summary>
        public static (int passes, double kmPerMm3) SteadyState(AutoExcavatorUnit u)
        {
            double km = 0.0, m3 = 0.0; int n = 0;
            for (int i = 1; i < u.PassLog.Count; ++i) { km += u.PassLog[i].TravelM / 1000.0; m3 += u.PassLog[i].BankM3; ++n; }
            return (n, m3 > 0.0 ? km / (m3 / 1e6) : 0.0);
        }

        public static string Invalid(IEnumerable<AutoExcavatorUnit> units, double minKmPerMachine)
        {
            foreach (var r in Summarize(units))
                if (r.KmTravelled < minKmPerMachine) return $"{r.Id} drove {r.KmTravelled:F2} km, below the stated minimum of {minKmPerMachine:F2} km: the run says nothing about the travel limits";
            return null;
        }
    }
}
