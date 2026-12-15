using System;
using System.Collections.Concurrent;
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
        public ushort[] Heights;
        public short[] Delta;
        public bool HasDelta;
    }

    /// <summary>
    /// Runs the open-pit simulation (excavators, exact Boolean cuts, conveyors, spreaders,
    /// delta-tile preparation, and render-snapshot construction) on a dedicated background thread.
    /// The render thread only reads <see cref="LatestSnapshot"/> via volatile reads and uploads
    /// precomputed <see cref="PreparedTileSlice"/> buffers, keeping the UI and DX11 presentation
    /// completely free of simulation or Boolean stalls.
    /// </summary>
    public sealed class SimulationWorker<TSnapshot> : IDisposable where TSnapshot : class
    {
        readonly Func<bool> _isActive;
        readonly Func<DgmTileStore> _getStore;
        readonly Action<float, float, HashSet<int>> _stepSimulation;
        readonly Func<bool, long, long, double, TSnapshot> _buildSnapshot;

        readonly Thread _thread;
        readonly ManualResetEventSlim _wakeEvent = new ManualResetEventSlim(false);
        readonly ManualResetEventSlim _pausedEvent = new ManualResetEventSlim(true);
        readonly object _exclusiveLock = new object();

        readonly ConcurrentDictionary<int, PreparedTileSlice> _dirtyTiles = new ConcurrentDictionary<int, PreparedTileSlice>();
        readonly ConcurrentBag<ushort[]> _heightPool = new ConcurrentBag<ushort[]>();
        readonly ConcurrentBag<short[]> _deltaPool = new ConcurrentBag<short[]>();

        volatile bool _disposed;
        int _pauseRequests;
        int _exclusiveOwnerThreadId = -1;
        int _exclusiveDepth;

        float _pendingRealDt;
        float _timeScale = 40f;
        readonly object _timingLock = new object();

        TSnapshot _latestSnapshot;
        long _snapshotVersion;
        long _overlayVersion;
        double _overlayAccumSec;
        long _completedTicks;
        double _lastStepMs;

        public TSnapshot LatestSnapshot => Volatile.Read(ref _latestSnapshot);
        public long SnapshotVersion => Interlocked.Read(ref _snapshotVersion);
        public long CompletedTicks => Interlocked.Read(ref _completedTicks);
        public double LastStepMs => Volatile.Read(ref _lastStepMs);
        public int WorkerThreadId => _thread.ManagedThreadId;
        public int PendingTileCount => _dirtyTiles.Count;

        public SimulationWorker(
            Func<bool> isActive,
            Func<DgmTileStore> getStore,
            Action<float, float, HashSet<int>> stepSimulation,
            Func<bool, long, long, double, TSnapshot> buildSnapshot)
        {
            _isActive = isActive ?? throw new ArgumentNullException(nameof(isActive));
            _getStore = getStore ?? throw new ArgumentNullException(nameof(getStore));
            _stepSimulation = stepSimulation ?? throw new ArgumentNullException(nameof(stepSimulation));
            _buildSnapshot = buildSnapshot ?? throw new ArgumentNullException(nameof(buildSnapshot));

            _thread = new Thread(RunLoop) {
                IsBackground = true,
                Name = "LigniteSimWorker",
                Priority = ThreadPriority.BelowNormal
            };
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
        /// Pops one prepared GPU tile slice on the render thread (non-blocking).
        /// Call <see cref="RecycleTileSlice"/> after uploading to DirectX 11 to avoid allocations.
        /// </summary>
        public bool TryDequeueTileSlice(out PreparedTileSlice slice)
        {
            foreach (int key in _dirtyTiles.Keys) {
                if (_dirtyTiles.TryRemove(key, out slice))
                    return true;
            }
            slice = null;
            return false;
        }

        public void RecycleTileSlice(PreparedTileSlice slice)
        {
            if (slice == null) return;
            if (slice.Heights != null && _heightPool.Count < 12) _heightPool.Add(slice.Heights);
            if (slice.Delta != null && _deltaPool.Count < 12) _deltaPool.Add(slice.Delta);
        }

        /// <summary>
        /// Clears queued dirty tiles and resets the latest snapshot (call inside <see cref="AcquireExclusive"/> when loading new terrain).
        /// </summary>
        public void ClearPendingUploads()
        {
            while (TryDequeueTileSlice(out var s)) RecycleTileSlice(s);
            Interlocked.Exchange(ref _latestSnapshot, null);
            lock (_timingLock) _pendingRealDt = 0f;
        }

        /// <summary>
        /// Pauses the background worker at its step boundary and grants exclusive access to the simulation state
        /// (re-entrant on the same thread). Dispose the returned token to resume background stepping.
        /// </summary>
        public IDisposable AcquireExclusive()
        {
            int tid = Environment.CurrentManagedThreadId;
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
                _exclusiveOwnerThreadId = tid;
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
            _exclusiveOwnerThreadId = -1;
            int remaining = Interlocked.Decrement(ref _pauseRequests);
            Monitor.Exit(_exclusiveLock);
            if (remaining == 0 && !_disposed)
                _wakeEvent.Set();
        }

        sealed class ExclusiveScope : IDisposable
        {
            SimulationWorker<TSnapshot> _owner;
            public ExclusiveScope(SimulationWorker<TSnapshot> owner) { _owner = owner; }
            public void Dispose()
            {
                var o = Interlocked.Exchange(ref _owner, null);
                o?.ReleaseExclusive();
            }
        }

        void RunLoop()
        {
            var touched = new HashSet<int>();
            var sw = new Stopwatch();
            const int tileCells = DgmTileStore.TileSize * DgmTileStore.TileSize;

            while (!_disposed) {
                if (Volatile.Read(ref _pauseRequests) > 0) {
                    _pausedEvent.Set();
                    _wakeEvent.Wait(15);
                    _wakeEvent.Reset();
                    continue;
                }

                float realDt;
                float timeScale;
                lock (_timingLock) {
                    realDt = _pendingRealDt;
                    _pendingRealDt = 0f;
                    timeScale = _timeScale;
                }

                if (realDt <= 1e-5f || !_isActive()) {
                    _pausedEvent.Set();
                    _wakeEvent.Wait(20);
                    _wakeEvent.Reset();
                    continue;
                }

                // Mark worker busy and re-check pause request to avoid race with AcquireExclusive
                _pausedEvent.Reset();
                if (Volatile.Read(ref _pauseRequests) > 0 || _disposed) {
                    _pausedEvent.Set();
                    continue;
                }

                try {
                    sw.Restart();
                    touched.Clear();
                    float simDt = realDt * timeScale;
                    _stepSimulation(simDt, realDt, touched);

                    var store = _getStore();
                    if (store != null && store.Tiles != null && touched.Count > 0) {
                        foreach (int idx in touched) {
                            if (idx < 0 || idx >= store.Tiles.Length || store.Tiles[idx] == null) continue;
                            if (!_heightPool.TryTake(out var hBuf) || hBuf.Length != tileCells)
                                hBuf = new ushort[tileCells];
                            Buffer.BlockCopy(store.Tiles[idx], 0, hBuf, 0, tileCells * sizeof(ushort));

                            short[] dBuf = null;
                            bool hasDelta = false;
                            if (store.Original != null) {
                                if (!_deltaPool.TryTake(out dBuf) || dBuf.Length != tileCells)
                                    dBuf = new short[tileCells];
                                hasDelta = store.ComputeDeltaTile(idx, dBuf);
                            }

                            var prepared = new PreparedTileSlice {
                                TileIndex = idx,
                                Heights = hBuf,
                                Delta = dBuf,
                                HasDelta = hasDelta
                            };
                            _dirtyTiles.AddOrUpdate(idx, prepared, (_, old) => {
                                RecycleTileSlice(old);
                                return prepared;
                            });
                        }
                    }

                    double stepMs = sw.Elapsed.TotalMilliseconds;
                    Volatile.Write(ref _lastStepMs, stepMs);

                    _overlayAccumSec += realDt;
                    bool includeOverlay = _overlayAccumSec >= 0.14 || (touched.Count > 0 && _overlayAccumSec >= 0.08);
                    if (includeOverlay) {
                        _overlayAccumSec = 0.0;
                        Interlocked.Increment(ref _overlayVersion);
                    }

                    long ver = Interlocked.Increment(ref _snapshotVersion);
                    long ovVer = Volatile.Read(ref _overlayVersion);
                    var snap = _buildSnapshot(includeOverlay, ver, ovVer, stepMs);
                    if (snap != null)
                        Interlocked.Exchange(ref _latestSnapshot, snap);

                    Interlocked.Increment(ref _completedTicks);
                } catch (Exception ex) {
                    Trace.WriteLine("LigniteDesktop SimulationWorker error: " + ex);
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
            _wakeEvent.Dispose();
            _pausedEvent.Dispose();
        }
    }
}
