using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;

namespace LigniteDesktop
{
    /// <summary>
    /// Runs slow, read-only route planning (<see cref="TerrainPlanner.Plan"/>) asynchronously on background
    /// worker threads against copy-on-write <see cref="DgmTileStore"/> snapshots, and validates tile-write
    /// generations before committing in fixed excavator index order (<c>0..N-1</c>).
    /// If any tile in the search corridor changed before commit, the speculative result is discarded and the
    /// caller falls back to serial planning in fixed order, guaranteeing bit-identical results to single-thread mode.
    /// </summary>
    public sealed class SimBackgroundPlanner : IDisposable
    {
        public sealed class PreparedRoutePlan
        {
            public string ExcavatorId { get; init; } = "";
            public int ExcavatorIndex { get; init; }
            public long PosXBits { get; init; }
            public long PosYBits { get; init; }
            public long GoalXBits { get; init; }
            public long GoalYBits { get; init; }
            public long LimitBits { get; init; }
            /// <summary> the planner's static switches the route depends on (a change of either makes the prepared route stale) </summary>
            public long StaticsKey { get; init; }
            public Dictionary<int, long> CorridorTileGens { get; init; }
            // Completed, Succeeded and Route are written, and read by TryTakeValidRoute, only inside the planner's lock
            public bool Completed { get; internal set; }
            public bool Succeeded { get; internal set; }
            public List<Vector2> Route { get; internal set; }
        }

        /// <summary> test hook: replaces the background <see cref="TerrainPlanner.Plan"/> call (default null = the real planner) </summary>
        internal Func<DgmTileStore, Vector2, Vector2, float, List<Vector2>> PlanOverride;

        readonly object _lock = new object();
        readonly Dictionary<string, PreparedRoutePlan> _plansByUnit = new Dictionary<string, PreparedRoutePlan>(StringComparer.Ordinal);
        readonly List<Task> _activeTasks = new List<Task>();
        volatile bool _disposed;

        public long JobsSubmitted => Interlocked.Read(ref _jobsSubmitted);
        public long JobsCommitted => Interlocked.Read(ref _jobsCommitted);
        public long JobsRejectedStale => Interlocked.Read(ref _jobsRejectedStale);
        long _jobsSubmitted, _jobsCommitted, _jobsRejectedStale;

        /// <summary>
        /// Captures the tile write generations for all tiles inside the A* search corridor around
        /// <paramref name="start"/> and <paramref name="goal"/> (matches <see cref="TerrainPlanner.Plan"/>'s
        /// conservative search margin so any terrain edit that could affect the A* path invalidates the snapshot).
        /// </summary>
        internal static Dictionary<int, long> CaptureCorridorTileGens(DgmTileStore store, Vector2 start, Vector2 goal)
        {
            var gens = new Dictionary<int, long>();
            if (store == null || store.Tiles == null || store.TilesX <= 0 || store.TilesY <= 0) return gens;
            // TerrainPlanner.Plan reads heights in the box around start..goal widened by SearchMarginM (A* grid, Gradient and fine-move samples reach a
            // few cells beyond it): watch exactly that window plus a safety strip, and no less (a smaller window misses edits the search can see)
            float pad = TerrainPlanner.SearchMarginM + 64f;
            float ts = DgmTileStore.TileSize;
            int tx0 = Math.Clamp((int)MathF.Floor((MathF.Min(start.X, goal.X) - pad) / ts), 0, store.TilesX - 1);
            int tx1 = Math.Clamp((int)MathF.Floor((MathF.Max(start.X, goal.X) + pad) / ts), 0, store.TilesX - 1);
            int ty0 = Math.Clamp((int)MathF.Floor((MathF.Min(start.Y, goal.Y) - pad) / ts), 0, store.TilesY - 1);
            int ty1 = Math.Clamp((int)MathF.Floor((MathF.Max(start.Y, goal.Y) + pad) / ts), 0, store.TilesY - 1);
            for (int ty = ty0; ty <= ty1; ++ty)
                for (int tx = tx0; tx <= tx1; ++tx) {
                    int ti = ty * store.TilesX + tx;
                    gens[ti] = store.TileWriteGen(ti);
                }
            return gens;
        }

        /// <summary> the static switches of <see cref="TerrainPlanner.Plan"/> that change a route (heights come from the tiles only; belts and protected lines are not read by Plan) </summary>
        internal static long StaticsKeyNow() => TerrainPlanner.StraightLineFirst ? 1L : 0L;

        internal static bool CorridorUnchanged(DgmTileStore liveStore, Dictionary<int, long> capturedGens)
        {
            if (liveStore == null || capturedGens == null || capturedGens.Count == 0) return false;
            foreach (var kv in capturedGens)
                if (liveStore.TileWriteGen(kv.Key) != kv.Value)
                    return false;
            return true;
        }

        /// <summary>
        /// Launches a background read-only <see cref="TerrainPlanner.Plan"/> task for <paramref name="excavatorId"/>
        /// against a COW height snapshot of <paramref name="store"/> if no matching task is already in flight or ready.
        /// </summary>
        public void PrefetchRoute(string excavatorId, int excavatorIndex, DgmTileStore store, Vector2 start, Vector2 goal, double maxGradeDeg)
        {
            if (_disposed || string.IsNullOrEmpty(excavatorId) || store == null || store.Tiles == null) return;
            long pxb = BitConverter.DoubleToInt64Bits(start.X);
            long pyb = BitConverter.DoubleToInt64Bits(start.Y);
            long gxb = BitConverter.DoubleToInt64Bits(goal.X);
            long gyb = BitConverter.DoubleToInt64Bits(goal.Y);
            long lb = BitConverter.DoubleToInt64Bits(maxGradeDeg);

            lock (_lock) {
                if (_plansByUnit.TryGetValue(excavatorId, out var existing)
                    && existing.PosXBits == pxb && existing.PosYBits == pyb
                    && existing.GoalXBits == gxb && existing.GoalYBits == gyb
                    && existing.LimitBits == lb
                    && existing.StaticsKey == StaticsKeyNow()
                    && CorridorUnchanged(store, existing.CorridorTileGens)) {
                    return;
                }
            }

            var corridor = CaptureCorridorTileGens(store, start, goal);
            var snapshotStore = store.Clone();   // O(tiles) COW clone: safe to read on a background thread
            var job = new PreparedRoutePlan {
                ExcavatorId = excavatorId,
                ExcavatorIndex = excavatorIndex,
                PosXBits = pxb,
                PosYBits = pyb,
                GoalXBits = gxb,
                GoalYBits = gyb,
                LimitBits = lb,
                StaticsKey = StaticsKeyNow(),
                CorridorTileGens = corridor
            };

            lock (_lock) {
                _plansByUnit[excavatorId] = job;
                _activeTasks.RemoveAll(t => t.IsCompleted);
            }
            Interlocked.Increment(ref _jobsSubmitted);

            Task task = Task.Run(() => {
                List<Vector2> route = null; bool threw = false;
                try {
                    route = PlanOverride != null ? PlanOverride(snapshotStore, start, goal, (float)maxGradeDeg)
                        : TerrainPlanner.Plan(snapshotStore, start, goal, (float)maxGradeDeg, out _, wide: false);
                } catch {
                    threw = true;   // never turned into "no route": the job is dropped and the caller plans serially
                }
                lock (_lock) {
                    if (threw) {
                        if (_plansByUnit.TryGetValue(excavatorId, out var cur) && ReferenceEquals(cur, job)) _plansByUnit.Remove(excavatorId);
                    } else {
                        job.Route = route;
                        job.Succeeded = route != null;
                        job.Completed = true;
                    }
                }
                Interlocked.Increment(ref _completedCounter);
            });

            lock (_lock) {
                if (!_disposed) _activeTasks.Add(task);
            }
        }

        long _completedCounter;

        /// <summary>
        /// Attempts to consume a completed, still-valid background route plan for <paramref name="excavatorId"/>.
        /// Validates bit-exact inputs and unchanged tile write generations across the search corridor.
        /// Returns true if a valid completed result (found or confirmed null) was committed; false if no
        /// ready/valid background plan exists (caller falls back to serial <see cref="TerrainPlanner.Plan"/>).
        /// </summary>
        public bool TryTakeValidRoute(
            string excavatorId,
            DgmTileStore liveStore,
            Vector2 start,
            Vector2 goal,
            double maxGradeDeg,
            out List<Vector2> route)
        {
            route = null;
            if (string.IsNullOrEmpty(excavatorId) || liveStore == null) return false;

            PreparedRoutePlan job;
            lock (_lock) {
                if (!_plansByUnit.TryGetValue(excavatorId, out job) || !job.Completed)
                    return false;
                _plansByUnit.Remove(excavatorId);
            }

            long pxb = BitConverter.DoubleToInt64Bits(start.X);
            long pyb = BitConverter.DoubleToInt64Bits(start.Y);
            long gxb = BitConverter.DoubleToInt64Bits(goal.X);
            long gyb = BitConverter.DoubleToInt64Bits(goal.Y);
            long lb = BitConverter.DoubleToInt64Bits(maxGradeDeg);

            if (job.PosXBits != pxb || job.PosYBits != pyb
                || job.GoalXBits != gxb || job.GoalYBits != gyb
                || job.LimitBits != lb
                || job.StaticsKey != StaticsKeyNow()
                || !CorridorUnchanged(liveStore, job.CorridorTileGens)) {
                Interlocked.Increment(ref _jobsRejectedStale);
                return false;
            }

            Interlocked.Increment(ref _jobsCommitted);
            route = job.Route != null ? new List<Vector2>(job.Route) : null;
            return true;
        }

        /// <summary> Waits for all in-flight background planning tasks (used on teardown or deterministic flush). </summary>
        public void WaitAll()
        {
            Task[] snapshot;
            lock (_lock) snapshot = _activeTasks.ToArray();
            if (snapshot.Length > 0)
                Task.WaitAll(snapshot);
        }

        public void Clear()
        {
            WaitAll();
            lock (_lock) {
                _plansByUnit.Clear();
                _activeTasks.Clear();
            }
        }

        public void Dispose()
        {
            _disposed = true;
            try { WaitAll(); } catch { }
            lock (_lock) {
                _plansByUnit.Clear();
                _activeTasks.Clear();
            }
        }
    }
}
