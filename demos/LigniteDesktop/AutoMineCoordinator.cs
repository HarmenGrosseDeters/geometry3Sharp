using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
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

        /// <summary> Largest gradient (degrees, over <see cref="TerrainPlanner.GradeBaselineM"/> of travel) the crawlers have driven in this run. Contract: never above <see cref="ExcavatorSpec.MaxTravelGradeDeg"/> plus <see cref="TerrainPlanner.GradeToleranceDeg"/>. </summary>
        /// <summary> false = the dozer work under the machine is skipped (tests of the cutting geometry on prepared ground only) </summary>
        public bool GradeStands { get; set; } = true;
        /// <summary> Haul ramps built for level changes, and the hours the machine waited for the dozers to build roads and ramps (volume / <see cref="TerrainPlanner.EarthworkRateM3PerHour"/>). </summary>
        public int RampsBuilt { get; private set; }
        public double EarthworkWaitHours { get; private set; }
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

            // Advance the cutting front strip-by-strip cleanly down to ActiveTerraceFloorZ with full depth (no scaleFrac
            // thin-shaving quantization loss) and exact signed capacity accounting. In ExactBoolean mode keep each cut
            // smoothly sized (~300-1100 m3, adapted via AnalyticSweep) so single cuts never surge past conveyor
            // interlock buffers and freeze the excavator downstream.
            bool exactMode = store.DigMode == DigMode.ExactBoolean;
            float minStripRad = exactMode ? 0.045f : 0.025f;
            float maxStripRad = exactMode ? 0.22f : 0.14f;
            float stripRad = double.IsInfinity(_digBudgetBankM3)
                ? maxStripRad
                : Math.Clamp(minStripRad * (float)Math.Sqrt(Math.Max(1.0, _digBudgetBankM3 / (exactMode ? 60.0 : 120.0))), minStripRad, maxStripRad);
            float airBudgetRad = MathF.Max(stripRad, (exactMode ? 0.08f : 0.022f) * simDt);
            // In ExactBoolean mode run at most 1 Boolean per excavator per worker tick so pose/tile
            // snapshots publish at ~8-15 Hz while the DX11 render thread interpolates smoothly at 60 FPS.
            int maxStrips = exactMode ? 1 : 32;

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
                // If the outer edge of this strip reaches into ground higher than the wheel's reach, pull the outer
                // radius back before the wall instead of skipping the whole angular wedge (which would leave thin
                // radial fins between adjacent cuts). Skip only when even the inner clearance would overhang.
                double removed = 0.0;
                List<int> cutTiles;
                double rCutOut = ResolveSafeReachWithoutOverhang(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                    rIn, rTerraceOut, ActiveTerraceFloorZ, window, tanB);
                double estVol = (exactMode && rCutOut >= 0.0)
                    ? ExactDigWorld.AnalyticSweep(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                        rIn, rCutOut, ActiveTerraceFloorZ, window, tanB)
                    : 0.0;
                // Adaptively trim oversized wedges (> 1100 m3) so a single Boolean never dumps a 6,000 m3 surge into the belt buffer
                if (exactMode && rCutOut >= 0.0 && estVol > 1100.0 && MathF.Abs(nextFront - prevFront) > 0.035f) {
                    float shrink = Math.Clamp((float)(850.0 / estVol), 0.22f, 0.85f);
                    float trimmedSpan = MathF.Max(0.035f, MathF.Abs(nextFront - prevFront) * shrink);
                    nextFront = Math.Clamp(prevFront + _slewDir * trimmedSpan, lo, hi);
                    a0 = MathF.Min(prevFront, nextFront) - 0.003f;
                    a1 = MathF.Max(prevFront, nextFront) + 0.003f;
                    midWorld = Wrap(Yaw + 0.5f * (a0 + a1));
                    halfArc = MathF.Max(0.006f, 0.5f * (a1 - a0));
                    rCutOut = ResolveSafeReachWithoutOverhang(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                        rIn, rTerraceOut, ActiveTerraceFloorZ, window, tanB);
                    estVol = rCutOut >= 0.0
                        ? ExactDigWorld.AnalyticSweep(store, Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                            rIn, rCutOut, ActiveTerraceFloorZ, window, tanB)
                        : 0.0;
                }
                if (rCutOut < 0.0) {
                    store.NoteUnreachableStrip();
                    cutTiles = new List<int>();
                } else if (exactMode && estVol < 2.0) {
                    // Empty air or sub-2 m3 crumb: skip the 3D ExactMeshBoolean call (~30-70 ms saved per strip)
                    cutTiles = new List<int>();
                } else {
                    long refusedBefore = store.RefusedCuts;
                    cutTiles = store.Carve(Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                        rIn, rCutOut, ActiveTerraceFloorZ, window, tanB, out removed,
                        maxVolumeM3: double.PositiveInfinity);
                    if (exactMode && store.RefusedCuts > refusedBefore && rCutOut > rIn + 6.0) {
                        // Sub-metre terrain between 1 m grid samples grazed cutTop: pull back 5 m and retry once
                        // so the reachable bench in front of the tall wall is cut cleanly instead of leaving an uncut slice.
                        rCutOut = Math.Max(rIn + 2.0, rCutOut - 5.0);
                        cutTiles = store.Carve(Pos.X, Pos.Y, midWorld, halfArc, halfArc,
                            rIn, rCutOut, ActiveTerraceFloorZ, window, tanB, out removed,
                            maxVolumeM3: double.PositiveInfinity);
                    }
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
                    if (removed > MaxStripBankM3) MaxStripBankM3 = removed;
                    PassCutBankM3 += removed;
                    _passTerraceM3[Math.Min(7, TerraceIndex)] += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    // coal quality is sampled where the wheel cuts (centroid of the removed ring sector), not at the machine's stand
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? WheelAssay(coalAssayFn, Pos, midWorld, rIn, rCutOut, ActiveTerraceFloorZ, window)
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
                    ++_passStations;
                    int nextIdx = StationIndex + _stationDir;
                    float extraDowntime = 0f;
                    if (nextIdx < 0 || nextIdx >= Stations.Count) {
                        _stationDir = -_stationDir;
                        if (PassCutBankM3 > 0.1 && BenchLine.Count >= 2 && Stations.Count >= 2) {
                            // Pendelbetrieb: step one exact CutDepth into the freshly cut face and reverse along the bench
                            AdvanceSliceIntoFace(store);
                            _slicesSinceBeltShift++;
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
        bool PlanAdvance(DgmTileStore store, Station st, HashSet<int> touchedTiles)
        {
            double limit = Spec?.MaxTravelGradeDeg ?? 3.18;
            double standR = Spec?.StandRadiusM ?? 26.0;
            double dist = Vector2.Distance(Pos, st.Pivot);
            List<Vector2> route = null;
            double earthM3 = 0.0;
            if (dist <= 1.0) {
                route = new List<Vector2> { Pos, st.Pivot };
                GradeStand(store, st.Pivot, store.SampleHeight(st.Pivot.X, st.Pivot.Y));
            } else {
                route = TerrainPlanner.Plan(store, Pos, st.Pivot, (float)limit, out _, wide: false);
                if (route != null) {
                    GradeStand(store, st.Pivot, store.SampleHeight(st.Pivot.X, st.Pivot.Y));
                    if (TerrainPlanner.MaxGradeDeg(store, route) > limit + TerrainPlanner.GradeToleranceDeg) route = null;
                    else if (TerrainPlanner.MaxCrossSlopeDeg(store, route, Spec?.Width ?? 46.0) > (Spec?.MaxTravelCrossSlopeDeg ?? limit) + TerrainPlanner.GradeToleranceDeg) route = null;
                }
                if (route == null) {
                    var road = TerrainPlanner.DesignAccessRoad(store, Pos, st.Pivot, limit, standR, roadHalfWidthM: Math.Max(14.0, (Spec?.Width ?? 46.0) * 0.5 + 1.0), fromZ: Z);
                    if (road != null) {
                        _pendingTouched.AddRange(road.TouchedTiles);
                        if (road.MaxGradeDeg <= limit + TerrainPlanner.GradeToleranceDeg) { route = road.Route; ++AccessRoadsBuilt; earthM3 += road.CutM3 + road.FillM3; }
                    }
                }
                if (route == null && dist > 200.0) {
                    // a level change: a graded haul ramp that follows the existing slopes and bends where it must (switchbacks)
                    var ramp = TerrainPlanner.DesignRamp(store, Pos, st.Pivot, limit, standR, Math.Max(14.0, (Spec?.Width ?? 46.0) * 0.5 + 1.0), fromZ: Z);
                    if (ramp != null) {
                        _pendingTouched.AddRange(ramp.TouchedTiles);
                        if (ramp.MaxGradeDeg <= limit + TerrainPlanner.GradeToleranceDeg) { route = ramp.Route; ++RampsBuilt; earthM3 += ramp.CutM3 + ramp.FillM3; }
                    }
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
                _trail.Clear();   // the ground under old trail points may have been regraded since (dozer work): measure the new route from its own steps
                if (earthM3 > 0.0) {
                    // the dozers build the road or ramp first: the machine waits for the volume at the fleet's rate
                    double hours = earthM3 / Math.Max(1.0, TerrainPlanner.EarthworkRateM3PerHour);
                    EarthworkWaitHours += hours;
                    _cooldown = (float)(hours * 3600.0);
                    Phase = ExcavatorPhase.Bandruecken;
                    return false;
                }
                return true;
            }
            // no route within the limit: skip this station, never drive across the terrain
            ++BlockedStations;
            ++_consecutiveBlocked;
            BlockedReason = $"No route within {limit:F0}° to station {StationIndex + 1}/{Stations.Count}";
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
        /// Resolves the largest outer cut radius in [rIn + 2 m, rDesiredOut] that does not trigger
        /// <see cref="ExactDigWorld.CertainlyOverhangs"/>. When an excavator sits in front of a tall bench
        /// whose crest rises above the wheel's reach, pulling back the outer radius cuts the reachable
        /// shelf cleanly instead of skipping the whole angular wedge and leaving thin radial fins.
        /// Returns -1 when even the minimum reachable radius would overhang.
        /// </summary>
        public static double ResolveSafeReachWithoutOverhang(
            DgmTileStore store, double px, double py, double axis, double lo, double hi,
            double rIn, double rDesiredOut, double floorZ, double window, double tanBatter)
        {
            if (store == null)
                return rDesiredOut;
            if (!ExactDigWorld.CertainlyOverhangs(store, px, py, axis, lo, hi, rIn, rDesiredOut, floorZ, window, tanBatter))
                return rDesiredOut;

            double rMin = rIn + 2.0;
            if (rDesiredOut <= rMin)
                return -1.0;
            if (ExactDigWorld.CertainlyOverhangs(store, px, py, axis, lo, hi, rIn, rMin, floorZ, window, tanBatter))
                return -1.0;

            double good = rMin;
            double bad = rDesiredOut;
            for (int iter = 0; iter < 8; ++iter) {
                double mid = 0.5 * (good + bad);
                if (ExactDigWorld.CertainlyOverhangs(store, px, py, axis, lo, hi, rIn, mid, floorZ, window, tanBatter))
                    bad = mid;
                else
                    good = mid;
            }
            // Back off from the 1 m grid boundary so sub-metre interpolation between samples
            // at the foot of a tall wall does not trigger an exact-Boolean overhang refusal.
            return Math.Max(rMin, good - 3.0);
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

        void BeginRun(DgmTileStore store, ConveyorNetwork net)
        {
            net.ResetRunCounters();
            RunBaseline = MassBalanceBaseline.Capture(store);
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
            InstallStableFaceLimit(store);
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
            DumpRoomAtStartM3.Clear();
            if (store == null || store.Tiles == null) return "Load terrain first.";

            excavatorCount = Math.Clamp(excavatorCount, 1, MaxExcavators);
            spreaderCount = Math.Clamp(spreaderCount, 1, MaxSpreaders);

            // 1. Isolate the primary connected open-pit basin so benches, dumps, and Bandverteiler stay inside one mine
            var pitMask = BuildPrimaryPitMask(store);
            const float step = 80f;
            float margin = MathF.Min(350f, MathF.Min((float)store.WidthMetres, (float)store.HeightMetres) * 0.14f);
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
                var probeOpts = baseOpts ?? new MiningOptions();
                for (int i = 0; i < excavatorCount; ++i) {
                    float targetZ = targetBands[i % targetBands.Length];
                    // Pre-rank Abbauseite slope candidates near targetZ, then evaluate straight level working benches
                    // (flat Sohle under crawlers, reachable single-bench cut wall topping out <= MaxBench, level Strossenband behind).
                    var rankedSeeds = new List<(Vector2 pos, float preScore)>();
                    foreach (var c in filteredBenches) {
                        if (chosenBenches.Any(b => Vector2.Distance(b.line[0], c.pos) < minExcSep)) continue;
                        Vector2 fromPit = Vector2.DistanceSquared(c.pos, pitFloor) > 1f ? Vector2.Normalize(c.pos - pitFloor) : miningDir;
                        float sideBonus = Vector2.Dot(fromPit, miningDir) * 35f;
                        // Prefer realistic single-bench faces (22-45 deg) over extreme vertical/corner ravines
                        float slopeFit = 25f - MathF.Abs(c.slopeDeg - 34f);
                        float preScore = sideBonus + slopeFit - MathF.Abs(c.z - targetZ) * 0.40f;
                        rankedSeeds.Add((c.pos, preScore));
                    }
                    rankedSeeds.Sort((a, b) => b.preScore.CompareTo(a.preScore));

                    List<Vector2> bestLine = null;
                    bool bestFaceRight = true;
                    float bestBenchScore = float.MinValue;
                    int evalLimit = Math.Min(64, rankedSeeds.Count);
                    var tried = new List<Vector2>();
                    for (int k = 0; k < rankedSeeds.Count && tried.Count < evalLimit; ++k) {
                        Vector2 cand = rankedSeeds[k].pos;
                        if (tried.Any(t => Vector2.DistanceSquared(t, cand) < 120f * 120f)) continue;
                        tried.Add(cand);
                        var line = BuildStraightExcavatorBenchLine(store, cand, probeOpts, out bool fr, out float qScore);
                        Vector2 mid = 0.5f * (line[0] + line[line.Count - 1]);
                        if (chosenBenches.Any(b => Vector2.Distance(0.5f * (b.line[0] + b.line[b.line.Count - 1]), mid) < minExcSep))
                            continue;
                        float totalScore = qScore + rankedSeeds[k].preScore * 2.0f;
                        if (totalScore > bestBenchScore) {
                            bestBenchScore = totalScore;
                            bestLine = line;
                            bestFaceRight = fr;
                        }
                    }

                    if (bestLine == null) {
                        Vector2 fallbackSeed = pitFloor + miningDir * MathF.Min(300f, pitMask.PitRadiusM * 0.7f) + lateralPivotDir * (200f * (i - 0.5f));
                        fallbackSeed = new Vector2(Math.Clamp(fallbackSeed.X, 140f, (float)store.WidthMetres - 140f), Math.Clamp(fallbackSeed.Y, 140f, (float)store.HeightMetres - 140f));
                        if (!pitMask.ContainsOrNearRim(fallbackSeed.X, fallbackSeed.Y)) fallbackSeed = pitFloor;
                        bestLine = BuildStraightExcavatorBenchLine(store, fallbackSeed, probeOpts, out bestFaceRight, out _);
                    }
                    Vector2 bestMid = 0.5f * (bestLine[0] + bestLine[bestLine.Count - 1]);
                    chosenBenches.Add((bestLine, store.SampleHeight(bestMid.X, bestMid.Y), bestFaceRight));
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
                            if (d.z < store.ZRef - 140f || MathF.Abs(dropTowardPit) > 12f) continue;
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
                    List<Vector2> straightLine = null;
                    bool dumpRight = false;
                    double bestRoom = -1;
                    bool bestEnough = false;
                    var tries = scored.OrderByDescending(c => c.score).Select(c => c.pos).Take(DumpCandidatesMeasured).ToList();
                    if (tries.Count == 0) tries.Add(seed);
                    foreach (var cand in tries) {
                        var line = BuildLevelDumpBenchLine(store, cand, 440f);
                        Vector2 segDir = line[1] - line[0];
                        Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                        Vector2 midDump = 0.5f * (line[0] + line[1]);
                        bool right = ChooseLevelDumpSide(store, midDump, rightSide, recult);
                        double room = DumpRoomM3(store, line, right, recult);
                        bool enough = room >= MinDumpRoomM3;
                        // candidates come in score order: keep the first with enough room; until one is found keep the roomiest
                        if (bestEnough) break;
                        if (enough || room > bestRoom) { straightLine = line; dumpRight = right; bestRoom = room; bestEnough = enough; }
                    }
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
                // Size HighWindow up to spec.MaxBench (~38.9 m for Bagger 288) when the chosen real bench crest
                // rises between baseOpts.HighWindow and spec.MaxBench so the full bench cuts cleanly without overhang pullback.
                float targetHighWin = (float)Math.Min(Math.Max(baseOpts.HighWindow, spec.MaxBench - 1.0), spec.MaxBench);
                var opts = new MiningOptions {
                    Method = MiningMethod.FullBlockParallel,
                    Kind = baseOpts.Kind,
                    FaceRight = faceRight,
                    Slices = 1,
                    Pendel = true,
                    SweepTotalDeg = 80f,
                    CutDepth = 6f,
                    HighWindow = targetHighWin,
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

        int _stepCounter;
        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, out List<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            touchedTiles = new List<int>();
            if (!IsActive || store == null) return;
            var touched = new HashSet<int>();
            foreach (int t in net.TakeTouchedTiles()) touched.Add(t);

            foreach (var ex in Excavators) {
                if (TimeModel != null && ex.Timeline == null) ex.Timeline = TimeModel.For(ex.Id);
                if (!ex.FlowConfigured) ex.ConfigureFlow(Flow);
                ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
            }

            // Step conveyor network and spreaders in bounded <= 20 s substeps so large time-lapse ticks drain
            // belt queues smoothly without stalling excavator interlocks or jumping spreader dumps.
            int flowSubs = Math.Clamp((int)MathF.Ceiling(simDt / 20f), 1, 16);
            float flowDt = simDt / flowSubs;
            for (int fs = 0; fs < flowSubs; ++fs) {
                net.Step(flowDt, sid => _spreaderById.TryGetValue(sid, out var sp) ? sp : null);

            foreach (var (sid, _, agent, bench) in Spreaders) {
                if (!_spreaderFlowApplied.Contains(agent)) {
                    _spreaderFlowApplied.Add(agent);
                    agent.Availability = Flow.UseAvailability
                        ? new MachineAvailability(Flow.SpreaderMtbfHours, Flow.SpreaderMttrHours, MachineAvailability.SeedFromId(sid) ^ (Flow.Seed * 0x2545F4914F6CDD1DUL) ^ 0xABCDEFUL)
                        : null;
                }
                agent.Step(flowDt, store, bench, out var dt);
                foreach (int t in dt) touched.Add(t);
                bool planned = agent.PlannedShiftDue(StripCapacityLooseM3(bench.LengthM));
                bool stuck = agent.IsStuckForShift || planned;
                if (stuck) agent.ResetStuckStreak();   // retry the move once an hour at most
                if (agent.ConsumePassWrapped() || stuck) {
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
                            agent.NoteDumpBenchMoved(); agent.HoldForDozers();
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
                            agent.NoteDumpBenchMoved(); agent.HoldForDozers();
                        }
                    }
                    }
                    net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                }
            }

            foreach (int t in _dumpPlanumTouched) touched.Add(t);
            _dumpPlanumTouched.Clear();
            // invariant I2: ground changed under a belt (digging, dumping) is graded back before the step ends, booked as earthwork
            if ((++_stepCounter & 63) == 0) net.MaintainBeltGrade(store);   // backstop only: the edits themselves repair belts (DgmTileStore.ProtectLine)
            foreach (int t in net.TakeTouchedTiles()) touched.Add(t);
            touchedTiles.AddRange(touched);
        }

        readonly List<int> _dumpPlanumTouched = new List<int>();

        /// <summary> Dump strip model: the move of the dump bench is planned from the filled volume (the owner's model: 25 m high, 60 m wide, bench long), not left to the moment the spreader is stuck. </summary>
        public FaceAdvanceModel DumpStrip { get; set; } = new FaceAdvanceModel();
        double StripCapacityLooseM3(double benchLengthM) => benchLengthM * DumpStrip.DumpHeightM * DumpStrip.DumpWidthM;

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
        /// Builds a straight, level excavator bench plan (2-point face line + <paramref name="faceRight"/>) near
        /// <paramref name="seed"/>: steps downhill from a sloped seed onto the flat working bench (Sohle), then
        /// sweeps 18 straight compass headings to find the longest level crawler corridor facing uphill into a
        /// reachable single-bench cut wall (topping out &lt;= MaxBench across the batter crest) with a level
        /// Strossenband corridor behind the machine.
        /// </summary>
        public static List<Vector2> BuildStraightExcavatorBenchLine(
            DgmTileStore store,
            Vector2 seed,
            MiningOptions opts,
            out bool faceRight,
            out float qualityScore,
            float desiredLenM = 420f)
        {
            faceRight = true;
            qualityScore = 0f;
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            var o = opts ?? new MiningOptions();
            float standOff = MiningPlan.StandOff(o);
            float rOut = MiningPlan.OuterRadius(o);
            float maxBench = (float)(o.Spec?.MaxBench ?? 38.88);
            float highWin = MathF.Min(MathF.Max(o.HighWindow, maxBench - 1f), maxBench);
            float tanB = MathF.Tan(Math.Clamp(o.BatterDeg, 25f, 75f) * MathF.PI / 180f);
            float crestDist = rOut + (tanB > 0.1f ? highWin / tanB : 0f);
            float pad = MathF.Min(150f, MathF.Min(w, h) * 0.12f);
            Vector2 s = new Vector2(Math.Clamp(seed.X, pad, w - pad), Math.Clamp(seed.Y, pad, h - pad));
            if (store == null)
                return new List<Vector2> { s - new Vector2(desiredLenM * 0.5f, 0f), s + new Vector2(desiredLenM * 0.5f, 0f) };

            float SlopeDegAt(Vector2 p) => MathF.Atan(store.Gradient(p.X, p.Y, 12.0)) * 180f / MathF.PI;
            bool InBounds(Vector2 p, float m) => p.X >= m && p.Y >= m && p.X <= w - m && p.Y <= h - m;

            // Step 1: If seed lies on a steep slope face, walk downhill onto the flat working bench (Sohle) at its toe.
            Vector2 standSeed = s;
            float zx1 = store.SampleHeight(s.X + 25f, s.Y), zx0 = store.SampleHeight(s.X - 25f, s.Y);
            float zy1 = store.SampleHeight(s.X, s.Y + 25f), zy0 = store.SampleHeight(s.X, s.Y - 25f);
            Vector2 grad = new Vector2((zx1 - zx0) / 50f, (zy1 - zy0) / 50f);
            if (grad.LengthSquared() > 1e-5f) {
                Vector2 downDir = -Vector2.Normalize(grad);
                float bestStandScore = float.MinValue;
                for (float d = 0f; d <= 150f; d += 10f) {
                    Vector2 p = s + downDir * d;
                    if (!InBounds(p, pad)) break;
                    float slp = SlopeDegAt(p);
                    float zP = store.SampleHeight(p.X, p.Y);
                    Vector2 fPt = p - downDir * standOff;
                    Vector2 cPt = p - downDir * crestDist;
                    Vector2 bPt = p + downDir * 24f;
                    if (!InBounds(fPt, 40f) || !InBounds(bPt, 40f)) continue;
                    float rise = store.SampleHeight(fPt.X, fPt.Y) - zP;
                    float crestRise = InBounds(cPt, 20f) ? store.SampleHeight(cPt.X, cPt.Y) - zP : rise;
                    float beltDiff = MathF.Abs(store.SampleHeight(bPt.X, bPt.Y) - zP);
                    bool crestReachable = crestRise <= maxBench - 1.0f;
                    // Never prefer empty flat plateau (rise < 4 m) over a flat working bench facing a real wall
                    float wallScore = rise < 4f
                        ? -150f
                        : (crestReachable ? 110f : (rise <= maxBench + 10f ? 65f : 35f));
                    float sc = (slp <= 8.5f ? 55f : 0f) - slp * 3.0f
                             + wallScore
                             - MathF.Min(beltDiff, 20f) * 2.0f;
                    if (sc > bestStandScore) {
                        bestStandScore = sc;
                        standSeed = p;
                    }
                }
            }

            float standZ = store.SampleHeight(standSeed.X, standSeed.Y);
            float standSeedSlope = SlopeDegAt(standSeed);
            float halfMax = MathF.Max(80f, desiredLenM * 0.5f);
            const float stepM = 20f;

            (Vector2 pA, Vector2 pB, Vector2 faceDir, bool fr, float len, float score) Search(
                float maxStandDev, float maxStandSlope, float maxBeltDev, float maxBeltSlope,
                float minRise, float maxFaceRise, float maxCrestRise)
            {
                Vector2 bestA = standSeed, bestB = standSeed, bestFace = Vector2.UnitY;
                bool bestFr = true;
                float bestLen = -1f, bestScore = float.MinValue;

                for (int k = 0; k < 18; ++k) {
                    float ang = k * (MathF.PI / 18f);
                    var dir = new Vector2(MathF.Cos(ang), MathF.Sin(ang));
                    var right = new Vector2(dir.Y, -dir.X);

                    for (int sideIdx = 0; sideIdx < 2; ++sideIdx) {
                        bool frCandidate = sideIdx == 0;
                        Vector2 fDir = frCandidate ? right : -right;
                        Vector2 f0 = standSeed + fDir * standOff;
                        Vector2 c0 = standSeed + fDir * crestDist;
                        if (!InBounds(f0, 40f)) continue;
                        float rise0 = store.SampleHeight(f0.X, f0.Y) - standZ;
                        float crest0 = InBounds(c0, 20f) ? store.SampleHeight(c0.X, c0.Y) - standZ : rise0;
                        if (rise0 < minRise || rise0 > maxFaceRise || crest0 > maxCrestRise) continue;

                        float Walk(float sign, out float riseSum, out int count)
                        {
                            float dist = 0f;
                            riseSum = 0f;
                            count = 0;
                            for (float d = stepM; d <= halfMax; d += stepM) {
                                Vector2 p = standSeed + dir * (sign * d);
                                Vector2 fPt = p + fDir * standOff;
                                Vector2 cPt = p + fDir * crestDist;
                                Vector2 mPt = p + fDir * (standOff * 0.60f);
                                Vector2 bPt = p - fDir * 22f;
                                if (!InBounds(p, 80f) || !InBounds(fPt, 40f) || !InBounds(bPt, 40f)) break;
                                float zP = store.SampleHeight(p.X, p.Y);
                                if (MathF.Abs(zP - standZ) > maxStandDev) break;
                                if (SlopeDegAt(p) > maxStandSlope) break;
                                float zB = store.SampleHeight(bPt.X, bPt.Y);
                                if (MathF.Abs(zB - zP) > maxBeltDev || SlopeDegAt(bPt) > maxBeltSlope) break;
                                float zM = store.SampleHeight(mPt.X, mPt.Y);
                                if (zM < zP - 3.5f) break; // do not reach across a pit drop-off
                                float rH = store.SampleHeight(fPt.X, fPt.Y) - zP;
                                float cH = InBounds(cPt, 20f) ? store.SampleHeight(cPt.X, cPt.Y) - zP : rH;
                                if (rH < minRise || rH > maxFaceRise || cH > maxCrestRise) break;
                                dist = d;
                                riseSum += rH;
                                ++count;
                            }
                            return dist;
                        }

                        float dPos = Walk(1f, out float rSumP, out int cntP);
                        float dNeg = Walk(-1f, out float rSumN, out int cntN);
                        float len = dPos + dNeg;
                        if (len < stepM) continue;
                        float avgRise = (rise0 + rSumP + rSumN) / (1 + cntP + cntN);
                        float riseMult = (avgRise >= 12f && avgRise <= maxBench - 2f) ? 1.50f : 0.90f;
                        float sc = len * riseMult - standSeedSlope * 6f;
                        if (sc > bestScore) {
                            bestScore = sc;
                            bestLen = len;
                            bestA = standSeed - dir * dNeg;
                            bestB = standSeed + dir * dPos;
                            bestFace = fDir;
                            bestFr = frCandidate;
                        }
                    }
                }
                return (bestA, bestB, bestFace, bestFr, bestLen, bestScore);
            }

            // Strict single-bench search: flat Sohle (<= 9 deg), reachable bench crest (<= MaxBench) across full batter
            var res = Search(4.0f, 9.0f, 7.0f, 13f, 6.0f, maxBench - 1f, maxBench + 1.0f);
            if (res.len < 80f) {
                // Relaxed search for steeper or multi-bench walls / compact synthetic test pits
                var relaxed = Search(7.5f, 15f, 12f, 22f, 3.0f, 260f, 260f);
                if (relaxed.len > res.len) {
                    res = relaxed;
                    res.score *= 0.35f; // strongly prefer fully reachable single benches whenever available
                }
            }

            if (res.len >= 40f) {
                faceRight = res.fr;
                qualityScore = res.score;
                return new List<Vector2> { res.pA + res.faceDir * standOff, res.pB + res.faceDir * standOff };
            }

            // Final fallback: short straight tangent along local contour, strictly facing uphill
            Vector2 tanDir = grad.LengthSquared() > 1e-6f ? Vector2.Normalize(new Vector2(-grad.Y, grad.X)) : Vector2.UnitX;
            Vector2 rightVec = new Vector2(tanDir.Y, -tanDir.X);
            float zR = store.SampleHeight(Math.Clamp(standSeed.X + rightVec.X * standOff, 10f, w - 10f), Math.Clamp(standSeed.Y + rightVec.Y * standOff, 10f, h - 10f));
            float zL = store.SampleHeight(Math.Clamp(standSeed.X - rightVec.X * standOff, 10f, w - 10f), Math.Clamp(standSeed.Y - rightVec.Y * standOff, 10f, h - 10f));
            faceRight = zR >= zL;
            Vector2 fFallback = faceRight ? rightVec : -rightVec;
            Vector2 p0 = standSeed - tanDir * 70f + fFallback * standOff;
            Vector2 p1 = standSeed + tanDir * 70f + fFallback * standOff;
            qualityScore = -50f;
            return new List<Vector2> {
                new Vector2(Math.Clamp(p0.X, 40f, w - 40f), Math.Clamp(p0.Y, 40f, h - 40f)),
                new Vector2(Math.Clamp(p1.X, 40f, w - 40f), Math.Clamp(p1.Y, 40f, h - 40f))
            };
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

        /// <summary> loose m3 of fill room a dump bench must offer to be chosen before a better-scored one without it (about two weeks of one spreader's share) </summary>
        public const double MinDumpRoomM3 = 1.5e6;
        /// <summary> how many of the best-scored dump candidates get their room measured </summary>
        public const int DumpCandidatesMeasured = 16;
        /// <summary> measured fill room (loose m3) of each spreader's dump bench when Auto Mode started (<see cref="DumpRoomM3"/>) </summary>
        public List<double> DumpRoomAtStartM3 { get; } = new List<double>();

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
            double target = zs[4] + (highDump ? 10.0 : 0.0);
            const float cell = 5f, rTip = 25f;
            var seen = new HashSet<long>();
            double room = 0;
            float yaw = MathF.Atan2(n.Y, n.X);
            for (float d = MathF.Min(20f, len * 0.1f); d <= len - MathF.Min(20f, len * 0.1f) + 1e-3f; d += 20f) {
                Vector2 stand = a + dir * d + n * (float)SpreaderAgent.BridgeLengthM;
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
