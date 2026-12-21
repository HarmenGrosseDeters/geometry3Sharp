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
            lock (_timingLock) {
                _pendingRealDt = Math.Min(0.50f, _pendingRealDt + Math.Max(0f, realDt));
                _timeScale = Math.Max(1f, timeScale);
            }
            if (Volatile.Read(ref _pauseRequests) == 0 && _isActive())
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
                try {
                    if (realDt > 1e-5f && _isActive()) {
                        float requestedSimDt = realDt * timeScale;
                        appliedSimDt = _stepSimulation(requestedSimDt, realDt, touched);
                        if (appliedSimDt > 0f)
                            Volatile.Write(ref _totalAppliedSimSeconds, Volatile.Read(ref _totalAppliedSimSeconds) + appliedSimDt);
                        effectiveScale = appliedSimDt / realDt;
                        Volatile.Write(ref _lastEffectiveTimeScale, effectiveScale);
                    }
                } finally {
                    // Always prepare any tiles mutated before an exception so GPU terrain never drifts from CPU tiles.
                    PrepareTouchedTiles(touched, sliceEpoch);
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

    /// <summary> Summary percentiles of recent render frame intervals and CPU render-callback durations (milliseconds). </summary>
    public readonly struct FrameTimeSnapshot
    {
        public readonly int SampleCount;
        public readonly double P50Ms;
        public readonly double P95Ms;
        public readonly double MaxMs;
        public readonly double CpuP50Ms;
        public readonly double CpuP95Ms;
        public FrameTimeSnapshot(int sampleCount, double p50Ms, double p95Ms, double maxMs, double cpuP50Ms, double cpuP95Ms)
        {
            SampleCount = sampleCount; P50Ms = p50Ms; P95Ms = p95Ms; MaxMs = maxMs; CpuP50Ms = cpuP50Ms; CpuP95Ms = cpuP95Ms;
        }
    }

    /// <summary>
    /// Rolling ring-buffer tracker for render frame-to-frame intervals and CPU render-callback durations.
    /// Zero allocations on <see cref="Record"/>; computes nearest-rank p50/p95/max on demand.
    /// </summary>
    public sealed class FrameTimeTracker
    {
        readonly object _sync = new object();
        readonly double[] _frameMs;
        readonly double[] _cpuMs;
        readonly double[] _scratch;
        int _head, _count;

        public FrameTimeTracker(int capacity = 240)
        {
            if (capacity < 1) throw new ArgumentOutOfRangeException(nameof(capacity));
            _frameMs = new double[capacity];
            _cpuMs = new double[capacity];
            _scratch = new double[capacity];
        }

        public void Record(double frameMs, double cpuMs)
        {
            if (!double.IsFinite(frameMs) || frameMs < 0.0) return;
            if (!double.IsFinite(cpuMs) || cpuMs < 0.0) cpuMs = 0.0;
            lock (_sync) {
                _frameMs[_head] = frameMs;
                _cpuMs[_head] = cpuMs;
                _head = (_head + 1) % _frameMs.Length;
                if (_count < _frameMs.Length) _count++;
            }
        }

        public void Reset()
        {
            lock (_sync) {
                _head = 0;
                _count = 0;
            }
        }

        static double Percentile(double[] sorted, int n, double p)
        {
            if (n <= 0) return 0.0;
            int idx = (int)Math.Ceiling(p * n) - 1;
            return sorted[Math.Clamp(idx, 0, n - 1)];
        }

        public FrameTimeSnapshot Snapshot()
        {
            lock (_sync) {
                int n = _count;
                if (n == 0) return default;

                Array.Copy(_frameMs, 0, _scratch, 0, n);
                Array.Sort(_scratch, 0, n);
                double p50 = Percentile(_scratch, n, 0.50);
                double p95 = Percentile(_scratch, n, 0.95);
                double max = _scratch[n - 1];

                Array.Copy(_cpuMs, 0, _scratch, 0, n);
                Array.Sort(_scratch, 0, n);
                double cpuP50 = Percentile(_scratch, n, 0.50);
                double cpuP95 = Percentile(_scratch, n, 0.95);
                return new FrameTimeSnapshot(n, p50, p95, max, cpuP50, cpuP95);
            }
        }
    }
}
