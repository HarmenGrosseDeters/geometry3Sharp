using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace LigniteDesktop
{
    /// <summary>
    /// Precomputed GPU-ready height and delta slices for a single modified DGM tile,
    /// produced on the background simulation thread and uploaded on the DirectX 11 render thread.
    /// </summary>
    public sealed class PreparedTileSlice
    {
        public int TileIndex;
        public long Epoch;
        public ushort[] Heights;
        public short[] Delta;
        public bool HasDelta;
    }

    /// <summary>
    /// Sub-step arithmetic shared by the auto and manual-belt simulation paths: at most
    /// <see cref="MaxSubStepSec"/> simulated seconds per sub-step and <see cref="MaxSubStepsPerTick"/> sub-steps per
    /// tick, so one tick applies at most 192 s (time beyond that is dropped and reported through the applied time).
    /// </summary>
    public static class SimSubStepping
    {
        public const float MaxSubStepSec = 6f;
        public const int MaxSubStepsPerTick = 32;

        /// <summary>Number of sub-steps for <paramref name="simDt"/>: clamp(ceil(simDt / 6), 1, 32).</summary>
        public static int SubStepCount(float simDt)
            => Math.Clamp((int)MathF.Ceiling(simDt / MaxSubStepSec), 1, MaxSubStepsPerTick);

        /// <summary>Length of each sub-step: min(6, simDt / subSteps).</summary>
        public static float SubStepDt(float simDt, int subSteps)
            => MathF.Min(MaxSubStepSec, simDt / subSteps);

        public static int Plan(float simDt, out float subDt)
        {
            int n = SubStepCount(simDt);
            subDt = SubStepDt(simDt, n);
            return n;
        }
    }

    /// <summary>
    /// Runs the open-pit simulation (excavators, exact Boolean cuts, conveyors, spreaders,
    /// delta-tile preparation, and render-snapshot construction) on a dedicated background thread.
    /// The render thread only reads <see cref="LatestSnapshot"/> and <see cref="LatestOverlay"/>
    /// via volatile reads and uploads precomputed <see cref="PreparedTileSlice"/> buffers,
    /// keeping the UI and DX11 presentation free of simulation or Boolean stalls.
    /// </summary>
    public sealed class SimulationWorker<TSnapshot, TOverlay> : IDisposable
        where TSnapshot : class
        where TOverlay : class
    {
        readonly Func<bool> _isActive;
        readonly Func<DgmTileStore> _getStore;
        readonly Func<float, float, HashSet<int>, float> _stepSimulation;
        readonly Func<long, double, float, TSnapshot> _buildSnapshot;
        readonly Func<long, TOverlay> _buildOverlay;
        readonly Action<Exception> _onWorkerError;

        readonly Thread _thread;
        readonly ManualResetEventSlim _wakeEvent = new ManualResetEventSlim(false);
        readonly ManualResetEventSlim _pausedEvent = new ManualResetEventSlim(true);
        readonly object _exclusiveLock = new object();
        readonly object _publishLock = new object();

        readonly object _dirtyLock = new object();
        readonly Dictionary<int, PreparedTileSlice> _dirtyTiles = new Dictionary<int, PreparedTileSlice>();
        readonly Queue<int> _dirtyOrder = new Queue<int>();
        readonly Stack<ushort[]> _heightPool = new Stack<ushort[]>();
        readonly Stack<short[]> _deltaPool = new Stack<short[]>();
        long _tileSliceEpoch;

        volatile bool _disposed;
        int _pauseRequests;
        int _exclusiveOwnerThreadId = -1;
        int _exclusiveDepth;
        bool _overlayRefreshRequested;

        // Test seam: invoked on the worker thread after it marked itself busy and before it re-checks the pause requests.
        internal Action BeforePauseRecheckHook;
        internal int PauseRequestsForTest => Volatile.Read(ref _pauseRequests);

        float _pendingRealDt;
        float _timeScale = 40f;
        readonly object _timingLock = new object();

        TSnapshot _latestSnapshot;
        TOverlay _latestOverlay;
        long _snapshotVersion;
        long _overlayVersion;
        double _overlayAccumSec;
        long _completedTicks;
        double _lastStepMs;
        float _lastEffectiveTimeScale;
        double _totalAppliedSimSeconds;
        string _lastError;
        long _errorCount;

        public TSnapshot LatestSnapshot => Volatile.Read(ref _latestSnapshot);
        public TOverlay LatestOverlay => Volatile.Read(ref _latestOverlay);
        public long SnapshotVersion => Interlocked.Read(ref _snapshotVersion);
        public long OverlayVersion => Interlocked.Read(ref _overlayVersion);
        public long CompletedTicks => Interlocked.Read(ref _completedTicks);
        public double LastStepMs => Volatile.Read(ref _lastStepMs);
        public float LastEffectiveTimeScale => Volatile.Read(ref _lastEffectiveTimeScale);
        public double TotalAppliedSimSeconds => Volatile.Read(ref _totalAppliedSimSeconds);
        public string LastError => Volatile.Read(ref _lastError);
        public long ErrorCount => Interlocked.Read(ref _errorCount);
        public int WorkerThreadId => _thread.ManagedThreadId;
        public int PendingTileCount { get { lock (_dirtyLock) return _dirtyTiles.Count; } }

        public SimulationWorker(
            Func<bool> isActive,
            Func<DgmTileStore> getStore,
            Func<float, float, HashSet<int>, float> stepSimulation,
            Func<long, double, float, TSnapshot> buildSnapshot,
            Func<long, TOverlay> buildOverlay = null,
            Action<Exception> onWorkerError = null,
            bool startThread = true)
        {
            _isActive = isActive ?? throw new ArgumentNullException(nameof(isActive));
            _getStore = getStore ?? throw new ArgumentNullException(nameof(getStore));
            _stepSimulation = stepSimulation ?? throw new ArgumentNullException(nameof(stepSimulation));
            _buildSnapshot = buildSnapshot ?? throw new ArgumentNullException(nameof(buildSnapshot));
            _buildOverlay = buildOverlay;
            _onWorkerError = onWorkerError;

            _thread = new Thread(RunLoop) {
                IsBackground = true,
                Name = "LigniteSimWorker",
                Priority = ThreadPriority.BelowNormal
            };
            if (startThread)
                _thread.Start();
        }

        /// <summary>
        /// Called on the render thread each frame (non-blocking, microseconds):
        /// feeds frame wall-clock delta and current time-lapse scale to the worker.
        /// </summary>
        public void NotifyRenderFrame(float realDt, float timeScale)
        {
            if (_disposed) return;
            bool active = _isActive();
            lock (_timingLock) {
                // Real time of an inactive period is not simulated later: the first tick after start must not
                // apply up to 0.5 s x scale of stale time.
                _pendingRealDt = active ? Math.Min(0.50f, _pendingRealDt + Math.Max(0f, realDt)) : 0f;
                _timeScale = Math.Max(1f, timeScale);
            }
            if (Volatile.Read(ref _pauseRequests) == 0 && active)
                _wakeEvent.Set();
        }

        /// <summary>
        /// Requests an asynchronous overlay rebuild on the worker thread without blocking the UI thread
        /// (used for UI-only edits such as dragging wells or adjusting sliders after publishing immutable overlay inputs).
        /// </summary>
        public void RequestOverlayRefresh()
        {
            if (_disposed) return;
            lock (_timingLock) _overlayRefreshRequested = true;
            if (Volatile.Read(ref _pauseRequests) == 0)
                _wakeEvent.Set();
        }

        /// <summary>
        /// Pops one prepared GPU tile slice on the render thread in FIFO order (non-blocking, prevents starvation).
        /// Any slice from an older epoch (before a direct GPU upload / terrain reload) is discarded.
        /// Call <see cref="RecycleTileSlice"/> after uploading to DirectX 11 to reuse buffers.
        /// </summary>
        public bool TryDequeueTileSlice(out PreparedTileSlice slice)
        {
            lock (_dirtyLock) {
                while (_dirtyOrder.Count > 0) {
                    int key = _dirtyOrder.Dequeue();
                    if (!_dirtyTiles.TryGetValue(key, out var val)) continue;
                    _dirtyTiles.Remove(key);
                    if (val != null && val.Epoch == _tileSliceEpoch) {
                        slice = val;
                        return true;
                    }
                    RecycleTileSliceLocked(val);
                }
            }
            slice = null;
            return false;
        }

        public void RecycleTileSlice(PreparedTileSlice slice)
        {
            if (slice == null) return;
            lock (_dirtyLock) RecycleTileSliceLocked(slice);
        }

        void RecycleTileSliceLocked(PreparedTileSlice slice)
        {
            if (slice == null) return;
            if (slice.Heights != null && _heightPool.Count < 16) _heightPool.Push(slice.Heights);
            if (slice.Delta != null && _deltaPool.Count < 16) _deltaPool.Push(slice.Delta);
            slice.Heights = null;
            slice.Delta = null;
        }

        ushort[] RentHeightBuffer(int length)
        {
            lock (_dirtyLock) {
                while (_heightPool.Count > 0) {
                    var buf = _heightPool.Pop();
                    if (buf.Length == length) return buf;
                }
            }
            return new ushort[length];
        }

        short[] RentDeltaBuffer(int length)
        {
            lock (_dirtyLock) {
                while (_deltaPool.Count > 0) {
                    var buf = _deltaPool.Pop();
                    if (buf.Length == length) return buf;
                }
            }
            return new short[length];
        }

        /// <summary>
        /// Discards all queued worker tile slices and bumps the tile-slice epoch so no pre-mutation
        /// worker slice can undo a newer direct GPU upload (e.g., manual cut, terrain bake, undo, reload).
        /// </summary>
        public void DiscardPendingTileSlices()
        {
            lock (_dirtyLock) {
                _tileSliceEpoch++;
                foreach (var kv in _dirtyTiles)
                    RecycleTileSliceLocked(kv.Value);
                _dirtyTiles.Clear();
                _dirtyOrder.Clear();
            }
        }

        void EnsureExclusiveHeld(string methodName)
        {
            if (_thread.IsAlive && Volatile.Read(ref _exclusiveOwnerThreadId) != Environment.CurrentManagedThreadId)
                throw new InvalidOperationException($"{methodName} must be called while holding AcquireExclusive().");
        }

        /// <summary>
        /// Clears queued dirty tiles, overlay, snapshot, and accumulated sim seconds (must be called inside
        /// <see cref="AcquireExclusive"/> when the worker thread is running, e.g., when loading new terrain).
        /// </summary>
        public void ClearPendingUploads()
        {
            EnsureExclusiveHeld(nameof(ClearPendingUploads));
            DiscardPendingTileSlices();
            lock (_publishLock) {
                Interlocked.Exchange(ref _latestSnapshot, null);
                Interlocked.Exchange(ref _latestOverlay, null);
            }
            lock (_timingLock) {
                _pendingRealDt = 0f;
                _overlayRefreshRequested = false;
            }
            Volatile.Write(ref _totalAppliedSimSeconds, 0.0);
        }

        /// <summary>
        /// Publishes a freshly built snapshot from an exclusive UI/MCP mutation so UI telemetry stays
        /// snapshot-only and never regresses to a pre-mutation worker snapshot.
        /// Must be called while holding <see cref="AcquireExclusive"/> when the worker thread is running.
        /// </summary>
        public void PublishImmediateSnapshot(TSnapshot snapshot, TOverlay overlay = null)
        {
            EnsureExclusiveHeld(nameof(PublishImmediateSnapshot));
            lock (_publishLock) {
                if (snapshot != null) {
                    Interlocked.Increment(ref _snapshotVersion);
                    Interlocked.Exchange(ref _latestSnapshot, snapshot);
                }
                if (overlay != null) {
                    Interlocked.Increment(ref _overlayVersion);
                    Interlocked.Exchange(ref _latestOverlay, overlay);
                }
            }
        }

        public void ClearError()
        {
            Volatile.Write(ref _lastError, null);
            Interlocked.Exchange(ref _errorCount, 0);
        }

        /// <summary>
        /// Pauses the background worker at its step boundary and grants exclusive access to the simulation state
        /// (re-entrant on the same thread). Throws <see cref="InvalidOperationException"/> if called from the
        /// worker thread itself (which would deadlock). Dispose the returned token to resume background stepping.
        /// </summary>
        public IDisposable AcquireExclusive()
        {
            int tid = Environment.CurrentManagedThreadId;
            if (tid == _thread.ManagedThreadId)
                throw new InvalidOperationException("AcquireExclusive cannot be called from the simulation worker thread (would deadlock).");
            if (_exclusiveOwnerThreadId == tid) {
                _exclusiveDepth++;
                return new ExclusiveScope(this);
            }

            Monitor.Enter(_exclusiveLock);
            try {
                Interlocked.Increment(ref _pauseRequests);
                _wakeEvent.Set();
                if (!_disposed)
                    _pausedEvent.Wait();
                Volatile.Write(ref _exclusiveOwnerThreadId, tid);
                _exclusiveDepth = 1;
                return new ExclusiveScope(this);
            } catch {
                Interlocked.Decrement(ref _pauseRequests);
                Monitor.Exit(_exclusiveLock);
                throw;
            }
        }

        void ReleaseExclusive()
        {
            if (--_exclusiveDepth > 0) return;
            Volatile.Write(ref _exclusiveOwnerThreadId, -1);
            int remaining = Interlocked.Decrement(ref _pauseRequests);
            Monitor.Exit(_exclusiveLock);
            if (remaining == 0 && !_disposed)
                _wakeEvent.Set();
        }

        sealed class ExclusiveScope : IDisposable
        {
            SimulationWorker<TSnapshot, TOverlay> _owner;
            public ExclusiveScope(SimulationWorker<TSnapshot, TOverlay> owner) { _owner = owner; }
            public void Dispose()
            {
                var o = Interlocked.Exchange(ref _owner, null);
                o?.ReleaseExclusive();
            }
        }

        /// <summary>
        /// Executes a single deterministic worker tick synchronously (for unit tests without wall-clock timing).
        /// </summary>
        internal void StepOnceForTest(float realDt, float timeScale, bool forceOverlay = false)
        {
            var touched = new HashSet<int>();
            var sw = new Stopwatch();
            ExecuteSingleTick(realDt, timeScale, touched, sw, forceOverlay);
        }

        void PrepareTouchedTiles(HashSet<int> touched, long sliceEpoch)
        {
            const int tileCells = DgmTileStore.TileSize * DgmTileStore.TileSize;
            var store = _getStore();
            if (store == null || store.Tiles == null || touched.Count == 0) return;

            foreach (int idx in touched) {
                if (idx < 0 || idx >= store.Tiles.Length || store.Tiles[idx] == null) continue;
                ushort[] hBuf = RentHeightBuffer(tileCells);
                Buffer.BlockCopy(store.Tiles[idx], 0, hBuf, 0, tileCells * sizeof(ushort));

                short[] dBuf = null;
                bool hasDelta = false;
                if (store.Original != null) {
                    dBuf = RentDeltaBuffer(tileCells);
                    hasDelta = store.ComputeDeltaTile(idx, dBuf);
                }

                var prepared = new PreparedTileSlice {
                    TileIndex = idx,
                    Epoch = sliceEpoch,
                    Heights = hBuf,
                    Delta = dBuf,
                    HasDelta = hasDelta
                };
                lock (_dirtyLock) {
                    if (sliceEpoch != _tileSliceEpoch) {
                        RecycleTileSliceLocked(prepared);
                    } else {
                        if (_dirtyTiles.TryGetValue(idx, out var old)) {
                            RecycleTileSliceLocked(old);
                            _dirtyTiles[idx] = prepared;
                        } else {
                            _dirtyTiles[idx] = prepared;
                            _dirtyOrder.Enqueue(idx);
                        }
                    }
                }
            }
        }

        void ExecuteSingleTick(float realDt, float timeScale, HashSet<int> touched, Stopwatch sw, bool forceOverlay)
        {
            long sliceEpoch;
            lock (_dirtyLock) sliceEpoch = _tileSliceEpoch;

            try {
                sw.Restart();
                touched.Clear();
                float appliedSimDt = 0f;
                float effectiveScale = timeScale;
                bool stepFailed = false;
                try {
                    if (realDt > 1e-5f && _isActive()) {
                        float requestedSimDt = realDt * timeScale;
                        appliedSimDt = _stepSimulation(requestedSimDt, realDt, touched);
                        if (appliedSimDt > 0f)
                            Volatile.Write(ref _totalAppliedSimSeconds, Volatile.Read(ref _totalAppliedSimSeconds) + appliedSimDt);
                        effectiveScale = appliedSimDt / realDt;
                        Volatile.Write(ref _lastEffectiveTimeScale, effectiveScale);
                    }
                } catch {
                    stepFailed = true;
                    throw;
                } finally {
                    // Always prepare any tiles mutated before an exception so GPU terrain never drifts from CPU tiles.
                    // A failure here must not replace the original step exception.
                    if (stepFailed) {
                        try {
                            PrepareTouchedTiles(touched, sliceEpoch);
                        } catch (Exception prepEx) {
                            Trace.WriteLine("LigniteDesktop SimulationWorker tile preparation failed after step error: " + prepEx);
                        }
                    } else {
                        PrepareTouchedTiles(touched, sliceEpoch);
                    }
                }

                double stepMs = sw.Elapsed.TotalMilliseconds;
                Volatile.Write(ref _lastStepMs, stepMs);

                _overlayAccumSec += realDt;
                bool includeOverlay = forceOverlay || (_buildOverlay != null && (_overlayAccumSec >= 0.14 || (touched.Count > 0 && _overlayAccumSec >= 0.08)));
                TOverlay overlay = null;
                if (includeOverlay && _buildOverlay != null) {
                    _overlayAccumSec = 0.0;
                    long ovVer = Interlocked.Increment(ref _overlayVersion);
                    overlay = _buildOverlay(ovVer);
                }

                long ver = Interlocked.Increment(ref _snapshotVersion);
                var snap = _buildSnapshot(ver, stepMs, effectiveScale);
                lock (_publishLock) {
                    if (snap != null)
                        Interlocked.Exchange(ref _latestSnapshot, snap);
                    if (overlay != null)
                        Interlocked.Exchange(ref _latestOverlay, overlay);
                }

                Interlocked.Increment(ref _completedTicks);
            } catch (Exception ex) {
                Volatile.Write(ref _lastError, ex.Message);
                Interlocked.Increment(ref _errorCount);
                Trace.WriteLine("LigniteDesktop SimulationWorker error: " + ex);
                try {
                    _onWorkerError?.Invoke(ex);
                } catch (Exception cbEx) {
                    Trace.WriteLine("LigniteDesktop SimulationWorker error callback failed: " + cbEx);
                }
                try {
                    long ver = Interlocked.Increment(ref _snapshotVersion);
                    var errSnap = _buildSnapshot(ver, Volatile.Read(ref _lastStepMs), 0f);
                    if (errSnap != null) {
                        lock (_publishLock)
                            Interlocked.Exchange(ref _latestSnapshot, errSnap);
                    }
                } catch {
                    // Best-effort error snapshot publication; LastError/ErrorCount are already recorded.
                }
            }
        }

        void RunLoop()
        {
            var touched = new HashSet<int>();
            var sw = new Stopwatch();

            while (!_disposed) {
                if (Volatile.Read(ref _pauseRequests) > 0) {
                    _pausedEvent.Set();
                    _wakeEvent.Wait(15);
                    _wakeEvent.Reset();
                    continue;
                }

                bool overlayReq;
                float peekRealDt;
                lock (_timingLock) {
                    overlayReq = _overlayRefreshRequested;
                    peekRealDt = _pendingRealDt;
                }
                bool hasWork = overlayReq || (peekRealDt > 1e-5f && _isActive());
                if (!hasWork) {
                    _pausedEvent.Set();
                    _wakeEvent.Wait(20);
                    _wakeEvent.Reset();
                    continue;
                }

                // Mark worker busy and issue a full memory fence before re-checking _pauseRequests (Dekker ordering
                // with AcquireExclusive's Interlocked.Increment(_pauseRequests) + _pausedEvent.Wait) BEFORE consuming
                // _pendingRealDt so no real time is lost on pause.
                _pausedEvent.Reset();
                Thread.MemoryBarrier();
                BeforePauseRecheckHook?.Invoke();
                if (Volatile.Read(ref _pauseRequests) > 0 || _disposed) {
                    _pausedEvent.Set();
                    continue;
                }

                float realDt;
                float timeScale;
                bool forceOverlay;
                lock (_timingLock) {
                    realDt = _pendingRealDt;
                    _pendingRealDt = 0f;
                    timeScale = _timeScale;
                    forceOverlay = _overlayRefreshRequested;
                    _overlayRefreshRequested = false;
                }

                try {
                    ExecuteSingleTick(realDt, timeScale, touched, sw, forceOverlay);
                } finally {
                    _pausedEvent.Set();
                }
            }
            _pausedEvent.Set();
        }

        public void Dispose()
        {
            if (_disposed) return;
            _disposed = true;
            _wakeEvent.Set();
            if (_thread.IsAlive && Environment.CurrentManagedThreadId != _thread.ManagedThreadId)
                _thread.Join(2000);
            DiscardPendingTileSlices();
            _wakeEvent.Dispose();
            _pausedEvent.Dispose();
        }
    }
}
