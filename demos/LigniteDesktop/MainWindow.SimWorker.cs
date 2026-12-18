using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Threading;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        sealed class HeroExcavatorPose
        {
            public readonly float X;
            public readonly float Y;
            public readonly float Yaw;
            public HeroExcavatorPose(float x, float y, float yaw) { X = x; Y = y; Yaw = yaw; }
        }

        readonly struct WellOverlayInfo
        {
            public readonly double X, Y, ScreenTopM, ScreenBottomM;
            public WellOverlayInfo(double x, double y, double top, double bot) { X = x; Y = y; ScreenTopM = top; ScreenBottomM = bot; }
        }

        readonly struct GaugePinInfo
        {
            public readonly double X, Y, ObservedHeadZ, ResidualM;
            public GaugePinInfo(double x, double y, double obsZ, double resM) { X = x; Y = y; ObservedHeadZ = obsZ; ResidualM = resM; }
        }

        /// <summary>
        /// Immutable snapshot of UI-owned overlay inputs published by the UI thread via a volatile reference
        /// so <see cref="BuildSimOverlayOnWorker"/> and <see cref="BuildConveyorStatusTextCore"/> never read
        /// mutable UI lists/fields concurrently without synchronization.
        /// </summary>
        sealed class OverlayUiState
        {
            public static readonly OverlayUiState Empty = new OverlayUiState {
                Marks = Array.Empty<Vector2>(),
                DumpMarks = Array.Empty<Vector2>(),
                ExcZone = Array.Empty<Vector2>(),
                DumpZone = Array.Empty<Vector2>(),
                PlanPassStations = Array.Empty<Station[]>(),
                Wells = Array.Empty<WellOverlayInfo>(),
                NrwGauges = Array.Empty<GaugePinInfo>(),
                SelectedWellIndex = -1
            };

            public Vector2[] Marks;
            public Vector2[] DumpMarks;
            public Vector2[] ExcZone;
            public Vector2[] DumpZone;
            public Vector2[] DriveRoute;
            public Vector2[] RampSegment;
            public Station[][] PlanPassStations;
            public CertifiedSlopeReport CertSlope;
            public WellOverlayInfo[] Wells;
            public GaugePinInfo[] NrwGauges;
            public int SelectedWellIndex;
            public float[][] WaterContour;
        }

        sealed class EgoHudSnapshot
        {
            public bool IsActive;
            public string UnitId = "";
            public string UnitLabel = "";
            public int UnitIndex = -1;
            public float SpeedMs;
            public double GroundSlopeDeg;
            public double CrossSlopeDeg;
            public double GradeLimitDeg;
            public float BoomPitchDeg;
            public bool WheelOn;
            public double BeltFillPct;
            public string RefusalReason = "";
            public double ManualBankM3;
            public double ManualTravelM;
            public float FunSpeedTimeScale = 1f;
            public bool ReallyFunMode;
            public string LookaheadText = "";
        }

        sealed class SimRenderSnapshot
        {
            public long Version;
            public bool HasTerrain;
            public double OriginEasting;
            public double OriginNorthing;
            public bool IsAutoActive;
            public bool ShowHeroExcavator;
            public List<ExcavatorPose> Excavators;
            public List<SpreaderPose> Spreaders;
            public List<HopperPose> Hoppers;
            public List<BridgePose> Bridges;

            public string AutoStatusText;
            public string MaterialText;
            public string DigSummary;
            public string HudBunkerText;
            public string ConveyorStatusText;
            public double ExcavatedM3;
            public double CoalDeliveredBankM3;
            public double SpoilLooseM3;
            public double BeltThroughputM3PerH;
            public double LastStepMs;
            public double WorkerSimSeconds;
            public float RequestedTimeScale;
            public float EffectiveTimeScale;
            public string WorkerError;
            public long WorkerErrorCount;
            /// <summary> the exact-cut counter and chunk count of the store when the worker built this snapshot (the render thread's atlas sync compares these instead of reading the live store) </summary>
            public long ExactCuts = -1;
            public int ExactChunkCount = -1;
            public EgoHudSnapshot EgoHud;
        }

        sealed class SimOverlaySnapshot
        {
            public long OverlayVersion;
            public List<OverlayRod> OverlayRods;
            public List<OverlayBox> OverlayBoxes;
            public List<OverlaySector> OverlaySectors;
            public List<OverlayBox> OverlayVolBoxes;
            public bool HasConveyorGeometry;
            public List<(List<Vector2> pts, bool isShiftable, bool isCoal)> ConveyorFlights;
            public Vector3? BandverteilerPos;
            public bool HasConveyorFlow;
        }

        sealed class NoOpScope : IDisposable
        {
            public static readonly NoOpScope Instance = new NoOpScope();
            public void Dispose() { }
        }

        SimulationWorker<SimRenderSnapshot, SimOverlaySnapshot> _simWorker;
        long _appliedSimVersion = -1;
        long _appliedOverlayVersion = -1;
        double _uiTelemetryTimer;
        volatile bool _conveyorEnabled = true;
        HeroExcavatorPose _heroPose = new HeroExcavatorPose(0f, 0f, 0f);
        OverlayUiState _overlayUiState = OverlayUiState.Empty;
        volatile float _requestedTimeScale = 40f;
        MiningOptions _cachedManualOptions = new MiningOptions();
        readonly object _egoInputLock = new object();
        ManualControlInput _pendingManualInput;
        readonly EgoKinematicsEngine _egoEngine = new EgoKinematicsEngine();
        volatile bool _egoWheelOn;
        volatile bool _egoIgnoreBreakdowns;
        volatile bool _egoReallyFunMode;
        volatile float _egoFunSpeedScale = 60f;

        // Off-thread cut-atlas sync state (serialized latest-hash-wins pump so older Task.Run builds never overwrite newer cuts)
        readonly Dictionary<(int, int), ulong> _workerAtlasHashes = new Dictionary<(int, int), ulong>();
        readonly object _atlasPumpLock = new object();
        readonly Dictionary<(int, int), (int Cx, int Cy, ulong Hash, g3.DMesh3 Surface)> _atlasPendingWork = new Dictionary<(int, int), (int, int, ulong, g3.DMesh3)>();
        readonly Dictionary<(int, int), ulong> _atlasLatestHash = new Dictionary<(int, int), ulong>();
        bool _atlasPumpRunning;
        long _workerLastAtlasExactCuts = -1;
        long _workerLastAtlasGridCuts = -1;
        int _workerLastAtlasChunkCount = -1;

        void DispatchChangedCutAtlasChunksOnWorker(DgmTileStore store)
        {
            var ew = store?.ExactWorld;
            if (ew == null) return;
            long cuts = store.ExactCuts;
            long gridCuts = store.GridCuts;
            int chunks = ew.ChunkCount;
            if (cuts == _workerLastAtlasExactCuts && gridCuts == _workerLastAtlasGridCuts && chunks == _workerLastAtlasChunkCount) return;
            _workerLastAtlasExactCuts = cuts;
            _workerLastAtlasGridCuts = gridCuts;
            _workerLastAtlasChunkCount = chunks;

            var snapshot = ew.SnapshotChunks();
            var liveKeys = new HashSet<(int, int)>(snapshot.Count);
            var toBuild = new List<(int Cx, int Cy, ulong Hash, g3.DMesh3 Surface)>();
            foreach (var c in snapshot) {
                var key = (c.Cx, c.Cy);
                liveKeys.Add(key);
                if (_workerAtlasHashes.TryGetValue(key, out ulong prev) && prev == c.Hash) continue;
                _workerAtlasHashes[key] = c.Hash;
                var surf = ExactCutAtlasBuilder.ExtractExposedCutSurface(c.Mesh, c.X0, c.X1, c.Y0, c.Y1, store.ZMin, store);
                toBuild.Add((c.Cx, c.Cy, c.Hash, surf));
            }
            if (_workerAtlasHashes.Count > liveKeys.Count) {
                var stale = new List<(int, int)>();
                foreach (var k in _workerAtlasHashes.Keys) if (!liveKeys.Contains(k)) stale.Add(k);
                foreach (var k in stale) _workerAtlasHashes.Remove(k);
            }
            Viewport?.PublishCutAtlasLiveKeys(liveKeys);

            lock (_atlasPumpLock) {
                // Drop any queued work for invalidated chunks
                if (_atlasPendingWork.Count > 0) {
                    var drop = new List<(int, int)>();
                    foreach (var k in _atlasPendingWork.Keys) if (!liveKeys.Contains(k)) drop.Add(k);
                    foreach (var k in drop) { _atlasPendingWork.Remove(k); _atlasLatestHash.Remove(k); }
                }
                foreach (var b in toBuild) {
                    var key = (b.Cx, b.Cy);
                    _atlasLatestHash[key] = b.Hash;
                    _atlasPendingWork[key] = b;
                }
                if (_atlasPumpRunning || _atlasPendingWork.Count == 0) return;
                _atlasPumpRunning = true;
            }

            // Single serialized background pump: never lets an older slow UVAtlasGenerator overwrite a newer cut mesh.
            var vp = Viewport;
            System.Threading.Tasks.Task.Run(() => {
                while (true) {
                    (int Cx, int Cy, ulong Hash, g3.DMesh3 Surface) item;
                    lock (_atlasPumpLock) {
                        if (_atlasPendingWork.Count == 0) { _atlasPumpRunning = false; return; }
                        var e = _atlasPendingWork.GetEnumerator();
                        e.MoveNext();
                        var k = e.Current.Key;
                        item = e.Current.Value;
                        _atlasPendingWork.Remove(k);
                    }
                    bool hasSurf = item.Surface != null && item.Surface.TriangleCount > 0;
                    var atlas = hasSurf ? ExactCutAtlasBuilder.BuildAtlas(item.Surface) : default;

                    bool stillLatest;
                    lock (_atlasPumpLock) {
                        stillLatest = _atlasLatestHash.TryGetValue((item.Cx, item.Cy), out ulong cur) && cur == item.Hash;
                    }
                    if (!stillLatest) continue;
                    if (hasSurf && atlas.Ok && atlas.Indices.Length > 0)
                        vp?.EnqueueBuiltCutAtlasChunk(item.Cx, item.Cy, item.Hash, atlas.Positions, atlas.Normals, atlas.UVs, atlas.Indices, atlas.ChartCount);
                    else
                        vp?.EnqueueBuiltCutAtlasChunk(item.Cx, item.Cy, item.Hash, null, null, null, null, 0);
                }
            });
        }

        // Rolling worker tick + Ego Mode step trace (read via MCP get_perf_trace and Copy Trace button)
        readonly object _traceLock = new object();
        readonly double[] _workerStepRingMs = new double[120];
        int _workerRingPos, _workerRingCount;
        readonly Stopwatch _traceClock = Stopwatch.StartNew();
        double _lastWorkerTickWallSec;
        double _workerHzEma;
        readonly Queue<string> _egoTraceRing = new Queue<string>(100);

        void RecordWorkerTickTrace(double stepMs, string egoEvent = null)
        {
            double now = _traceClock.Elapsed.TotalSeconds;
            lock (_traceLock) {
                if (_lastWorkerTickWallSec > 0.0) {
                    double dt = now - _lastWorkerTickWallSec;
                    if (dt > 1e-4 && dt < 5.0) {
                        double instHz = 1.0 / dt;
                        _workerHzEma = _workerHzEma <= 0.0 ? instHz : _workerHzEma * 0.85 + instHz * 0.15;
                    }
                }
                _lastWorkerTickWallSec = now;
                _workerStepRingMs[_workerRingPos] = stepMs;
                _workerRingPos = (_workerRingPos + 1) % _workerStepRingMs.Length;
                if (_workerRingCount < _workerStepRingMs.Length) _workerRingCount++;
                if (!string.IsNullOrEmpty(egoEvent)) {
                    if (_egoTraceRing.Count >= 100) _egoTraceRing.Dequeue();
                    _egoTraceRing.Enqueue(FormattableString.Invariant($"t={now:F2}s {egoEvent}"));
                }
            }
        }

        (double p50, double p95, double max, double hz, string[] egoEvents) SnapshotWorkerPerfTrace()
        {
            lock (_traceLock) {
                int n = _workerRingCount;
                double p50 = 0, p95 = 0, max = 0;
                if (n > 0) {
                    var tmp = new double[n];
                    Array.Copy(_workerStepRingMs, tmp, n);
                    Array.Sort(tmp);
                    p50 = tmp[n / 2];
                    p95 = tmp[Math.Min(n - 1, (int)(n * 0.95))];
                    max = tmp[n - 1];
                }
                return (p50, p95, max, _workerHzEma, _egoTraceRing.ToArray());
            }
        }

        void PublishManualInputToWorker(ManualControlInput input)
        {
            lock (_egoInputLock) _pendingManualInput = input;
        }

        ManualControlInput ReadPendingManualInput()
        {
            lock (_egoInputLock) return _pendingManualInput;
        }

        /// <summary>
        /// Captures an immutable snapshot of all UI-owned overlay collections/fields on the UI thread and publishes
        /// it via a volatile write so the simulation worker never races against UI clicks, drags, or plan loads.
        /// </summary>
        void PublishOverlayUiState()
        {
            var wells = _water?.Wells;
            var wellSnap = wells != null && wells.Count > 0
                ? wells.Select(w => new WellOverlayInfo(w.X, w.Y, w.ScreenTopM, w.ScreenBottomM)).ToArray()
                : Array.Empty<WellOverlayInfo>();
            var contour = _waterContour;
            var contourSnap = contour != null && contour.Count > 0 ? contour.ToArray() : null;
            var planSnap = _plan != null && _plan.Count > 0
                ? _plan.Select(p => p.Stations.ToArray()).ToArray()
                : Array.Empty<Station[]>();
            var gaugeSnap = BuildGaugePinSnapshot();

            var snap = new OverlayUiState {
                Marks = _marks.ToArray(),
                DumpMarks = _dumpMarks.ToArray(),
                ExcZone = _excZone.ToArray(),
                DumpZone = _dumpZone.ToArray(),
                DriveRoute = _driveRoute?.ToArray(),
                RampSegment = _rampSegment?.ToArray(),
                PlanPassStations = planSnap,
                CertSlope = _lastCertSlope,
                Wells = wellSnap,
                NrwGauges = gaugeSnap,
                SelectedWellIndex = _selectedWellIndex,
                WaterContour = contourSnap
            };
            Volatile.Write(ref _overlayUiState, snap);
        }

        IDisposable AcquireSimExclusive() => _simWorker != null ? _simWorker.AcquireExclusive() : NoOpScope.Instance;

        /// <summary>
        /// Clones the live <see cref="_store"/> (including its <see cref="ExactDigWorld"/> and copy-on-write flags)
        /// while the simulation worker is paused at its step boundary so async tools never observe torn tiles or meshes.
        /// </summary>
        DgmTileStore CloneLiveStore()
        {
            using (AcquireSimExclusive())
                return _store?.Clone();
        }

        void InitSimulationWorker()
        {
            _auto.EgoEngine = _egoEngine;
            _simWorker = new SimulationWorker<SimRenderSnapshot, SimOverlaySnapshot>(
                isActive: IsBackgroundSimActive,
                getStore: () => _store,
                stepSimulation: StepSimulationOnWorker,
                buildSnapshot: BuildSimSnapshotOnWorker,
                buildOverlay: BuildSimOverlayOnWorker,
                onWorkerError: OnSimulationWorkerError);
        }

        void OnSimulationWorkerError(Exception ex)
        {
            // Stop auto mode immediately on the first worker exception so partially applied state cannot cascade.
            _auto.Stop();
        }

        bool IsBackgroundSimActive()
        {
            if (_store == null) return false;
            if (_auto.IsActive) return true;
            if (_auto.FreezesBelts) return false;
            return _conveyorEnabled && _conveyor.Segments.Count > 0;
        }

        float StepSimulationOnWorker(float simDt, float realDt, HashSet<int> touchedTiles)
        {
            const float maxSubStepSec = 6f;
            const int maxSubStepsPerTick = 32;
            var store = _store;
            if (store == null || simDt <= 0f) return 0f;

            if (_auto.IsActive) {
                if (!string.IsNullOrEmpty(_auto.ManualExcavatorId)) {
                    var manualIn = ReadPendingManualInput();
                    _auto.ManualInput = manualIn;
                    // Allow up to 2 x 6.0 s sub-steps per worker tick so 360x fun-speed runs at true 360x while
                    // keeping every individual sub-step <= maxSubStepSec (6 s) for conveyor and volume accuracy.
                    int egoSubs = Math.Clamp((int)MathF.Ceiling(simDt / maxSubStepSec), 1, 2);
                    float egoSubDt = MathF.Min(maxSubStepSec, simDt / egoSubs);
                    float egoSubRealDt = realDt / egoSubs;
                    var manualUnit = _auto.Excavators.FirstOrDefault(e => e.Id == _auto.ManualExcavatorId);
                    Vector2 p0 = manualUnit?.Pos ?? Vector2.Zero;
                    float y0 = manualUnit?.Yaw ?? 0f, s0 = manualUnit?.BoomSlew ?? 0f, bp0 = manualUnit?.BoomPitch ?? 0f;
                    var stepSw = Stopwatch.StartNew();
                    float appliedEgo = 0f;
                    int totTiles = 0;
                    for (int s = 0; s < egoSubs; ++s) {
                        _auto.Step(egoSubDt, egoSubRealDt, store, _conveyor, out var stepTiles, ResolveCoalAssayAt);
                        foreach (int t in stepTiles) touchedTiles.Add(t);
                        totTiles += stepTiles.Count;
                        appliedEgo += egoSubDt;
                    }
                    double stepMs = stepSw.Elapsed.TotalMilliseconds;
                    var res = _auto.LastManualStep;
                    bool hasInput = MathF.Abs(manualIn.DriveThrottle) > 1e-3f || MathF.Abs(manualIn.Steer) > 1e-3f
                        || MathF.Abs(manualIn.SlewInput) > 1e-3f || MathF.Abs(manualIn.PitchInput) > 1e-3f
                        || manualIn.WheelOn;
                    if (hasInput || res.CutsAttempted > 0 || !string.IsNullOrEmpty(res.RefusalReason) || stepMs >= 20.0) {
                        double dp = manualUnit != null ? Vector2.Distance(p0, manualUnit.Pos) : 0.0;
                        float dy = manualUnit != null ? Wrap(manualUnit.Yaw - y0) * 180f / MathF.PI : 0f;
                        float ds = manualUnit != null ? Wrap(manualUnit.BoomSlew - s0) * 180f / MathF.PI : 0f;
                        float dbp = manualUnit != null ? (manualUnit.BoomPitch - bp0) * 180f / MathF.PI : 0f;
                        string ev = FormattableString.Invariant(
                            $"step={stepMs:F1}ms simDt={appliedEgo:F2}s in=({manualIn.DriveThrottle:F0},{manualIn.Steer:F0},{manualIn.SlewInput:F0},{manualIn.PitchInput:F0},W={(manualIn.WheelOn ? 1 : 0)}) dp={dp:F2}m dy={dy:F2}d ds={ds:F2}d dbp={dbp:F2}d cut={res.CutsAttempted}/{res.CutsRefused} vol={res.RemovedBankM3:F0}m3 slope={res.GroundSlopeDeg:F1}/{res.CrossSlopeDeg:F1}d tiles={totTiles} reason='{res.RefusalReason}'");
                        RecordWorkerTickTrace(stepMs, ev);
                    } else {
                        RecordWorkerTickTrace(stepMs);
                    }
                    return appliedEgo;
                }
                // Enforce the <= 6 s sub-step cap for volume accuracy across BOTH ExactBoolean and HeightGrid modes
                // (never allowing 47 s sub-steps at x3000 on a lagging tick) and report actual applied simDt.
                var autoSw = Stopwatch.StartNew();
                int targetSubSteps = Math.Clamp((int)MathF.Ceiling(simDt / maxSubStepSec), 1, maxSubStepsPerTick);
                float subDt = MathF.Min(maxSubStepSec, simDt / targetSubSteps);
                float subRealDt = realDt / targetSubSteps;
                if (store.DigMode == DigMode.ExactBoolean) {
                    int maxSubSteps = Math.Min(targetSubSteps, 4);
                    float applied = 0f;
                    var budgetSw = Stopwatch.StartNew();
                    for (int s = 0; s < maxSubSteps; ++s) {
                        _auto.Step(subDt, subRealDt, store, _conveyor, out var stepTiles, ResolveCoalAssayAt);
                        foreach (int t in stepTiles) touchedTiles.Add(t);
                        applied += subDt;
                        if (budgetSw.ElapsedMilliseconds >= 250) break;
                    }
                    RecordWorkerTickTrace(autoSw.Elapsed.TotalMilliseconds);
                    return applied;
                } else {
                    float applied = 0f;
                    for (int s = 0; s < targetSubSteps; ++s) {
                        _auto.Step(subDt, subRealDt, store, _conveyor, out var stepTiles, ResolveCoalAssayAt);
                        foreach (int t in stepTiles) touchedTiles.Add(t);
                        applied += subDt;
                    }
                    RecordWorkerTickTrace(autoSw.Elapsed.TotalMilliseconds);
                    return applied;
                }
            }

            if (_auto.FreezesBelts || !_conveyorEnabled || _conveyor.Segments.Count == 0) return 0f;

            int mSub = Math.Clamp((int)MathF.Ceiling(simDt / maxSubStepSec), 1, maxSubStepsPerTick);
            float mSubDt = MathF.Min(maxSubStepSec, simDt / mSub);
            var hero = Volatile.Read(ref _heroPose);
            _conveyor.UpdateExcavatorTail(store, new Vector2(hero.X, hero.Y), hero.Yaw);
            float mApplied = 0f;
            for (int s = 0; s < mSub; ++s) {
                _conveyor.Step(mSubDt, _spreader);
                _spreader.Step(mSubDt, store, _conveyor.DumpBenchSegment, out var stepTiles);
                foreach (int t in stepTiles) touchedTiles.Add(t);
                mApplied += mSubDt;
            }
            _conveyor.UpdateBswAndSpreader(store, _spreader.BswPos, _spreader.Pos);
            return mApplied;
        }

        SimRenderSnapshot BuildSimSnapshotOnWorker(long version, double lastStepMs, float effectiveTimeScale)
        {
            var store = _store;
            bool de = UiStrings.Current == UiLanguage.De;
            string err = _simWorker?.LastError;
            long errCount = _simWorker?.ErrorCount ?? 0;

            if (store == null) {
                return new SimRenderSnapshot {
                    Version = version,
                    HasTerrain = false,
                    MaterialText = "",
                    DigSummary = "-",
                    HudBunkerText = de
                        ? $"Weiche: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg)"
                        : $"Gate: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg)",
                    ConveyorStatusText = BuildConveyorStatusTextCore(de),
                    LastStepMs = lastStepMs,
                    RequestedTimeScale = _requestedTimeScale,
                    EffectiveTimeScale = effectiveTimeScale,
                    WorkerError = err,
                    WorkerErrorCount = errCount
                };
            }

            BuildMachinePosesData(store, _conveyorEnabled,
                out bool showHero, out var autoExcs, out var spreaders, out var hoppers, out var bridges);
            DispatchChangedCutAtlasChunksOnWorker(store);

            string autoStatus = _auto.IsActive
                ? string.Join(" · ", _auto.Excavators.Select(e => {
                    string stateTag = e.ControlMode == ControlMode.Manual ? (de ? " [EGO]" : " [EGO]")
                        : e.IsDown ? (de ? " [Störung]" : " [Down]")
                        : e.IsBlockedDownstream ? (de ? " [Band voll]" : " [Belt full]")
                        : e.Phase == ExcavatorPhase.Bandruecken ? (de ? " [Bandrücken]" : " [Shift]")
                        : e.Phase == ExcavatorPhase.Advancing ? (de ? " [Fahrt]" : " [Move]")
                        : "";
                    return $"{e.Label}->{e.AssignedSpreaderId} (S{e.TerraceIndex + 1}/{e.TerraceCount}, {e.ExcavatedBankM3:N0} m³, {e.BeltShiftCount}x shift){stateTag}";
                }))
                : null;

            EgoHudSnapshot egoHud = null;
            if (!string.IsNullOrEmpty(_auto.ManualExcavatorId)) {
                int idx = _auto.Excavators.FindIndex(e => e.Id == _auto.ManualExcavatorId);
                if (idx >= 0) {
                    var u = _auto.Excavators[idx];
                    var faceSeg = _conveyor.ResolveFaceSegment(u.Id);
                    double beltFill = (faceSeg != null && faceSeg.BufferBankM3 > 1e-6)
                        ? Math.Clamp(100.0 * faceSeg.QueueBankM3 / faceSeg.BufferBankM3, 0.0, 150.0)
                        : 0.0;
                    var lastStep = _auto.LastManualStep;
                    var liveEgo = _egoEngine.IsActive && _egoEngine.UnitId == u.Id ? _egoEngine.LatestPose : null;
                    egoHud = new EgoHudSnapshot {
                        IsActive = true,
                        UnitId = u.Id,
                        UnitLabel = u.Label,
                        UnitIndex = idx,
                        SpeedMs = liveEgo?.SpeedMs ?? lastStep.SpeedMs,
                        GroundSlopeDeg = liveEgo != null ? liveEgo.GroundSlopeDeg : Math.Max(lastStep.GroundSlopeDeg, u.CurrentGradeDeg),
                        CrossSlopeDeg = liveEgo?.CrossSlopeDeg ?? lastStep.CrossSlopeDeg,
                        GradeLimitDeg = u.Spec?.MaxTravelGradeDeg ?? 3.18,
                        BoomPitchDeg = (liveEgo?.BoomPitch ?? u.BoomPitch) * 180f / MathF.PI,
                        WheelOn = _egoWheelOn,
                        BeltFillPct = beltFill,
                        RefusalReason = !string.IsNullOrEmpty(liveEgo?.LocalRefusalReason) ? liveEgo.LocalRefusalReason : (u.LastManualRefusalReason ?? ""),
                        ManualBankM3 = u.ManualExcavatedBankM3,
                        ManualTravelM = u.ManualTravelM,
                        FunSpeedTimeScale = _egoFunSpeedScale,
                        ReallyFunMode = _egoReallyFunMode,
                        LookaheadText = liveEgo?.LookaheadText ?? ""
                    };
                }
            }

            return new SimRenderSnapshot {
                Version = version,
                HasTerrain = true,
                ExactCuts = store.ExactCuts,
                ExactChunkCount = store.ExactWorld?.ChunkCount ?? 0,
                OriginEasting = store.OriginEasting,
                OriginNorthing = store.OriginNorthing,
                IsAutoActive = _auto.IsActive,
                ShowHeroExcavator = showHero,
                Excavators = autoExcs,
                Spreaders = spreaders,
                Hoppers = hoppers,
                Bridges = bridges,
                AutoStatusText = autoStatus,
                MaterialText = BuildMaterialTextCore(store, _conveyorEnabled),
                DigSummary = store.DigSummary(),
                HudBunkerText = de
                    ? $"Weiche: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg)"
                    : $"Gate: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg)",
                ConveyorStatusText = BuildConveyorStatusTextCore(de),
                ExcavatedM3 = store.ExcavatedM3,
                CoalDeliveredBankM3 = _conveyor.CoalDeliveredBankM3,
                SpoilLooseM3 = store.SpoilLooseM3,
                BeltThroughputM3PerH = _conveyor.CurrentThroughputM3PerHour,
                LastStepMs = lastStepMs,
                WorkerSimSeconds = _simWorker?.TotalAppliedSimSeconds ?? 0.0,
                RequestedTimeScale = _requestedTimeScale,
                EffectiveTimeScale = effectiveTimeScale,
                WorkerError = err,
                WorkerErrorCount = errCount,
                EgoHud = egoHud
            };
        }

        SimOverlaySnapshot BuildSimOverlayOnWorker(long overlayVersion)
        {
            var store = _store;
            if (store == null) return null;

            BuildOverlayGeometryData(store, _conveyorEnabled, Volatile.Read(ref _cachedManualOptions),
                out var rods, out var boxes, out var sectors, out var volBoxes,
                out bool hasConvGeom, out var convFlights, out var bvPos, out bool hasFlow);

            return new SimOverlaySnapshot {
                OverlayVersion = overlayVersion,
                OverlayRods = rods,
                OverlayBoxes = boxes,
                OverlaySectors = sectors,
                OverlayVolBoxes = volBoxes,
                HasConveyorGeometry = hasConvGeom,
                ConveyorFlights = convFlights,
                BandverteilerPos = bvPos,
                HasConveyorFlow = hasFlow
            };
        }

        string BuildConveyorStatusTextCore(bool de)
        {
            string modeName = _spreader.Mode switch {
                DumpMode.Tiefschuettung => de ? "Tiefschüttung" : "Low dump",
                DumpMode.Hochschuettung => de ? "Hochschüttung" : "High dump",
                _ => de ? "Schwenkbetrieb" : "Fan slew"
            };
            var ui = Volatile.Read(ref _overlayUiState) ?? OverlayUiState.Empty;
            int dumpCount = ui.DumpMarks?.Length ?? 0;
            string custom = dumpCount >= 2
                ? (de ? $"{dumpCount} Kipp-Punkte" : $"{dumpCount} dump pts")
                : (de ? "Standard-Innenkippe" : "Default inside dump");
            return de
                ? $"Absetzer: {modeName} ({custom}) · Weiche: {_conveyor.LastFlopGateState} · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t"
                : $"Spreader: {modeName} ({custom}) · Gate: {_conveyor.LastFlopGateState} · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t";
        }

        /// <summary>
        /// Publishes a fresh snapshot immediately while holding <see cref="AcquireSimExclusive"/> and refreshes UI
        /// telemetry strictly from that snapshot (never enumerating live conveyor/store collections outside the barrier).
        /// </summary>
        void PublishImmediateSnapshot(bool includeOverlay = false)
        {
            PublishOverlayUiState();
            using (AcquireSimExclusive()) {
                long nextVer = (_simWorker?.SnapshotVersion ?? 0) + 1;
                var snap = BuildSimSnapshotOnWorker(nextVer, _simWorker?.LastStepMs ?? 0.0, _simWorker?.LastEffectiveTimeScale ?? _requestedTimeScale);
                SimOverlaySnapshot ov = null;
                if (includeOverlay && _store != null) {
                    long nextOvVer = (_simWorker?.OverlayVersion ?? 0) + 1;
                    ov = BuildSimOverlayOnWorker(nextOvVer);
                }
                if (_simWorker != null) {
                    _simWorker.PublishImmediateSnapshot(snap, ov);
                    _appliedSimVersion = snap.Version;
                    if (ov != null) _appliedOverlayVersion = ov.OverlayVersion;
                }
                if (snap.HasTerrain && snap.Excavators != null)
                    Viewport.SetMachinePoses(snap.ShowHeroExcavator, snap.Excavators, snap.Spreaders, snap.Hoppers, snap.Bridges);
                if (ov != null)
                    ApplyOverlaySnapshotToViewport(ov);
                ApplySnapshotTelemetryToUi(snap);
            }
        }

        void ApplyOverlaySnapshotToViewport(SimOverlaySnapshot ov)
        {
            if (ov == null) return;
            if (ov.HasConveyorGeometry)
                Viewport.SetConveyorGeometry(ov.ConveyorFlights, ov.BandverteilerPos, ov.HasConveyorFlow);
            else
                Viewport.SetConveyorGeometry(null, null, false);
            Viewport.SetOverlay(ov.OverlayRods, ov.OverlayBoxes);
            Viewport.SetTransparentVolumes(ov.OverlaySectors, ov.OverlayVolBoxes);
        }

        void BuildMachinePosesData(
            DgmTileStore store,
            bool conveyorEnabled,
            out bool showHero,
            out List<ExcavatorPose> autoExcs,
            out List<SpreaderPose> spreaders,
            out List<HopperPose> hoppers,
            out List<BridgePose> bridges)
        {
            bool hasAutoFleet = _auto.IsActive || _auto.HasMachines;
            bool showConveyor = conveyorEnabled || hasAutoFleet;
            showHero = !hasAutoFleet;

            autoExcs = new List<ExcavatorPose>(_auto.Excavators.Count);
            if (hasAutoFleet) {
                foreach (var ex in _auto.Excavators)
                    autoExcs.Add(new ExcavatorPose(ex.Pos, ex.Z, ex.Yaw, ex.BoomSlew, ex.BoomPitch, ex.WheelSpin, ex.IsCuttingNow));
            }

            spreaders = new List<SpreaderPose>();
            bridges = new List<BridgePose>();
            if (showConveyor) {
                if (hasAutoFleet) {
                    foreach (var (_, _, agent, _) in _auto.Spreaders) {
                        spreaders.Add(new SpreaderPose(agent.Pos, agent.Z, agent.Yaw, agent.BoomSlew, agent.BoomPitch, agent.BswPos, agent.BswZ, agent.BswHeading));
                        bridges.Add(new BridgePose(
                            new Vector3(agent.BswPos.X, agent.BswPos.Y, (float)agent.BswZ + 9.5f),
                            new Vector3(agent.Pos.X, agent.Pos.Y, (float)agent.Z + 11.5f)));
                    }
                } else if (_conveyor.Segments.Count > 0) {
                    spreaders.Add(new SpreaderPose(_spreader.Pos, _spreader.Z, _spreader.Yaw, _spreader.BoomSlew, _spreader.BoomPitch, _spreader.BswPos, _spreader.BswZ, _spreader.BswHeading));
                    bridges.Add(new BridgePose(
                        new Vector3(_spreader.BswPos.X, _spreader.BswPos.Y, (float)_spreader.BswZ + 9.5f),
                        new Vector3(_spreader.Pos.X, _spreader.Pos.Y, (float)_spreader.Z + 11.5f)));
                }
            }

            hoppers = new List<HopperPose>();
            if (showConveyor) {
                foreach (var kvp in _conveyor.HopperByExcavatorId) {
                    float hdg = 0f;
                    if (_conveyor.FaceBenchByExcavatorId.TryGetValue(kvp.Key, out var bench)) {
                        double d = _conveyor.HopperDistanceByExcavatorId.TryGetValue(kvp.Key, out double hd) ? hd : 0.0;
                        hdg = bench.TangentAt(d);
                    }
                    hoppers.Add(new HopperPose(kvp.Value.Position, kvp.Value.ElevationM, hdg));
                }
                foreach (var kvp in _conveyor.LoaderBridgeByExcavatorId) {
                    if (!_conveyor.LoaderBridgeConnectedById.TryGetValue(kvp.Key, out bool conn) || !conn) continue;
                    var seg = kvp.Value;
                    if (seg.Points.Count < 2) continue;
                    Vector2 p0 = seg.Points[0], p1 = seg.Points[1];
                    bridges.Add(new BridgePose(
                        new Vector3(p0.X, p0.Y, store.SampleHeight(p0.X, p0.Y) + 12.0f),
                        new Vector3(p1.X, p1.Y, store.SampleHeight(p1.X, p1.Y) + 8.5f)));
                }
            }
        }

        void ApplySnapshotTelemetryToUi(SimRenderSnapshot snap)
        {
            bool de = UiStrings.Current == UiLanguage.De;
            bool hasTerrain = snap != null && snap.HasTerrain;
            string cur = _lastCursor.HasValue && hasTerrain
                ? $"E {snap.OriginEasting + _lastCursor.Value.X:F0}  N {snap.OriginNorthing + _lastCursor.Value.Y:F0}  Z {_lastCursor.Value.Z:F1} m"
                : "-";
            double t = (snap != null && snap.IsAutoActive && snap.WorkerSimSeconds > 0.0)
                ? snap.WorkerSimSeconds
                : Viewport.SimSeconds;
            string sim = $"{(int)(t / 3600):D2}:{(int)(t % 3600 / 60):D2}:{(int)(t % 60):D2}";
            string pos = hasTerrain
                ? $"x {Viewport.ExcX:F0}  y {Viewport.ExcY:F0}  z {Viewport.ExcZ:F1}  {(de ? "Kurs" : "Hdg")} {Viewport.ExcYaw * 180 / Math.PI:F0}°"
                : "-";
            string tilt = de
                ? $"Neigung {Viewport.ExcPitch * 180 / Math.PI:F1}°  Quer {Viewport.ExcRoll * 180 / Math.PI:F1}°"
                : $"Pitch {Viewport.ExcPitch * 180 / Math.PI:F1}°  Roll {Viewport.ExcRoll * 180 / Math.PI:F1}°";

            double stepMs = snap?.LastStepMs ?? 0.0;
            string scaleNote = (snap != null && snap.IsAutoActive && snap.RequestedTimeScale > 1.5f && snap.EffectiveTimeScale > 0.5f && snap.EffectiveTimeScale < snap.RequestedTimeScale * 0.90f)
                ? (de ? $" · eff. x{snap.EffectiveTimeScale:F0}/x{snap.RequestedTimeScale:F0}" : $" · eff. x{snap.EffectiveTimeScale:F0}/x{snap.RequestedTimeScale:F0}")
                : "";
            string errLine = (snap != null && snap.WorkerErrorCount > 0)
                ? (de ? $"\nSim-Fehler ({snap.WorkerErrorCount}): {snap.WorkerError}" : $"\nWorker error ({snap.WorkerErrorCount}): {snap.WorkerError}")
                : "";

            string atlasLine = Viewport.AtlasChunkCount > 0
                ? (de ? $"\nUV-Atlas: {Viewport.AtlasChunkCount} Chunks, {Viewport.AtlasChartCount} Charts ({Viewport.AtlasTriangleCount:N0} Dreiecke)"
                      : $"\nUV Atlas: {Viewport.AtlasChunkCount} chunks, {Viewport.AtlasChartCount} charts ({Viewport.AtlasTriangleCount:N0} tris)")
                : "";

            static void SetTextIfChanged(System.Windows.Controls.TextBlock tb, string val)
            {
                if (tb != null && tb.Text != val) tb.Text = val;
            }

            SetTextIfChanged(MaterialText, snap?.MaterialText ?? "");
            SetTextIfChanged(TelemetryText, de
                ? $"FPS: {_lastFps} (Sim-Thread: {stepMs:F0} ms{scaleNote})\nCursor: {cur}\nBagger: {pos}\n{tilt}\nSimulationszeit: {sim}\nAbgetragen: {(snap?.ExcavatedM3 ?? 0):N0} m³\nAbbau: {snap?.DigSummary ?? "-"}{atlasLine}{errLine}"
                : $"FPS: {_lastFps} (Sim thread: {stepMs:F0} ms{scaleNote})\nCursor: {cur}\nExcavator: {pos}\n{tilt}\nSim time: {sim}\nExcavated: {(snap?.ExcavatedM3 ?? 0):N0} m³\nDigging: {snap?.DigSummary ?? "-"}{atlasLine}{errLine}");
            SetTextIfChanged(KpiExcavated, $"{(snap?.ExcavatedM3 ?? 0):N0} m³");
            SetTextIfChanged(KpiCoal, $"{(snap?.CoalDeliveredBankM3 ?? 0):N0} m³");
            SetTextIfChanged(KpiSpoil, $"{(snap?.SpoilLooseM3 ?? 0):N0} m³");
            SetTextIfChanged(KpiBelt, $"{(snap?.BeltThroughputM3PerH ?? 0):N0} m³/h");
            if (snap?.HudBunkerText != null) SetTextIfChanged(HudBunkerText, snap.HudBunkerText);
            if (snap?.ConveyorStatusText != null) SetTextIfChanged(ConveyorStatusText, snap.ConveyorStatusText);
            if (snap != null && snap.IsAutoActive && !string.IsNullOrEmpty(snap.AutoStatusText))
                SetTextIfChanged(AutoStatusText, snap.AutoStatusText);
            ApplyEgoHudToUi(snap?.EgoHud, de);
        }
    }
}
