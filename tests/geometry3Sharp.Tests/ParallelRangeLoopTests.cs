using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for lock-free index-range parallel loops in gParallel, Remesher/RemesherPro/RegionRemesher,
    /// MeshWindingNumberGrid, and non-blocking WindingRuns build in DMeshAABBTree3 (#4351).
    /// Covers bit-identical outputs across 1, 2, and 4 threads (including meshes with many deleted triangles),
    /// subclass overrides, exception types, cancellation, reuse, and determinism.
    /// </summary>
    [Collection("GParallelCallerFirst")]
    public class ParallelRangeLoopTests
    {
        static void WithParallelMode(int maxThreads, long budgetTicks, Action action)
        {
            int oldThreads = gParallel.MaxThreadsOnThisThread;
            long oldBudget = gParallel.SmallLoopBudgetTicksOnThisThread;
            gParallel.MaxThreadsOnThisThread = maxThreads;
            gParallel.SmallLoopBudgetTicksOnThisThread = budgetTicks;
            try {
                action();
            } finally {
                gParallel.MaxThreadsOnThisThread = oldThreads;
                gParallel.SmallLoopBudgetTicksOnThisThread = oldBudget;
            }
        }

        static ulong HashMesh(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            Action<long> add = (v) => { h = (h ^ (ulong)v) * 1099511628211UL; };
            add(m.VertexCount);
            add(m.TriangleCount);
            add(m.MaxVertexID);
            add(m.MaxTriangleID);
            for (int vid = 0; vid < m.MaxVertexID; ++vid) {
                if (!m.IsVertex(vid))
                    continue;
                Vector3d p = m.GetVertex(vid);
                add(vid);
                add(BitConverter.DoubleToInt64Bits(p.x));
                add(BitConverter.DoubleToInt64Bits(p.y));
                add(BitConverter.DoubleToInt64Bits(p.z));
            }
            for (int tid = 0; tid < m.MaxTriangleID; ++tid) {
                if (!m.IsTriangle(tid))
                    continue;
                Index3i t = m.GetTriangle(tid);
                add(tid); add(t.a); add(t.b); add(t.c);
            }
            return h;
        }

        // (BitConverter.SingleToInt32Bits is not in .NET Framework)
        static int FloatBits(float f) => BitConverter.ToInt32(BitConverter.GetBytes(f), 0);

        static ulong HashGrid(DenseGrid3f grid)
        {
            ulong h = 1469598103934665603UL;
            Action<long> add = (v) => { h = (h ^ (ulong)v) * 1099511628211UL; };
            add(grid.ni); add(grid.nj); add(grid.nk);
            float[] buf = grid.Buffer;
            for (int i = 0; i < buf.Length; ++i)
                add(FloatBits(buf[i]));
            return h;
        }

        static DMesh3 MakeBumpySphere(int edgeVerts)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p * (1.0 + 0.06 * Math.Sin(5 * p.x) * Math.Cos(4 * p.y) * Math.Sin(6 * p.z)));
            }
            return m;
        }

        /// <summary>
        /// Builds a mesh with many deleted triangles and vertices (non-compact IDs, roughly 40% removed)
        /// so IsVertex/IsTriangle filtering in index-range loops is heavily exercised.
        /// </summary>
        static DMesh3 MakeSparseDeletedMesh(int edgeVerts)
        {
            DMesh3 m = MakeBumpySphere(edgeVerts);
            // Remove every 5th vertex (and its incident triangles) to create sparse holes in both vertex and triangle IDs.
            var vertsToRemove = new List<int>();
            int idx = 0;
            foreach (int vid in m.VertexIndices()) {
                if ((idx % 5) == 0)
                    vertsToRemove.Add(vid);
                ++idx;
            }
            foreach (int vid in vertsToRemove) {
                if (m.IsVertex(vid))
                    m.RemoveVertex(vid, bRemoveAllTriangles: true, bPreserveManifold: false);
            }
            Assert.True(m.TriangleCount < m.MaxTriangleID);
            Assert.True(m.VertexCount < m.MaxVertexID);
            Assert.True(m.TriangleCount > 100);
            return m;
        }

        [Fact]
        public void GParallel_LockFreeRangesAndLists_EveryIndexOnce_1_2_4_Threads()
        {
            foreach (int threads in new[] { 1, 2, 4 }) {
                foreach (long budget in new long[] { -1, 1, 0, long.MaxValue }) {
                    WithParallelMode(threads, budget, () => {
                        foreach (int n in new[] { 0, 1, 2, 17, 500, 4097 }) {
                            int[] hits = new int[n];
                            gParallel.ForIndex(n, (i) => Interlocked.Increment(ref hits[i]));
                            Assert.All(hits, h => Assert.Equal(1, h));

                            Array.Clear(hits, 0, hits.Length);
                            gParallel.ForIndexSmall(n, (i) => Interlocked.Increment(ref hits[i]));
                            Assert.All(hits, h => Assert.Equal(1, h));

                            Array.Clear(hits, 0, hits.Length);
                            gParallel.ForEach(Interval1i.Range(n), (i) => Interlocked.Increment(ref hits[i]));
                            Assert.All(hits, h => Assert.Equal(1, h));

                            Array.Clear(hits, 0, hits.Length);
                            gParallel.ForEachSmall(Interval1i.Range(n), (i) => Interlocked.Increment(ref hits[i]));
                            Assert.All(hits, h => Assert.Equal(1, h));

                            int[] arr = Enumerable.Range(0, n).ToArray();
                            Array.Clear(hits, 0, hits.Length);
                            gParallel.ForEachSmall(arr, (i) => Interlocked.Increment(ref hits[i]));
                            Assert.All(hits, h => Assert.Equal(1, h));

                            Array.Clear(hits, 0, hits.Length);
                            gParallel.BlockStartEndSmall(0, n - 1, (a, b) => {
                                for (int i = a; i <= b; ++i)
                                    Interlocked.Increment(ref hits[i]);
                            }, 32);
                            Assert.All(hits, h => Assert.Equal(1, h));
                        }

                        // Non-zero and upper-bound int.MaxValue ranges must not overflow.
                        var seenHigh = new ConcurrentBag<int>();
                        gParallel.ForEach(new Interval1i(int.MaxValue - 5, int.MaxValue), (i) => seenHigh.Add(i));
                        Assert.Equal(new[] { int.MaxValue - 5, int.MaxValue - 4, int.MaxValue - 3, int.MaxValue - 2, int.MaxValue - 1, int.MaxValue },
                            seenHigh.OrderBy(x => x).ToArray());

                        seenHigh = new ConcurrentBag<int>();
                        gParallel.ForEachSmall(new Interval1i(int.MaxValue - 5, int.MaxValue), (i) => seenHigh.Add(i));
                        Assert.Equal(new[] { int.MaxValue - 5, int.MaxValue - 4, int.MaxValue - 3, int.MaxValue - 2, int.MaxValue - 1, int.MaxValue },
                            seenHigh.OrderBy(x => x).ToArray());

                        // Empty interval does nothing.
                        int ranEmpty = 0;
                        gParallel.ForEach(Interval1i.Empty, (i) => Interlocked.Increment(ref ranEmpty));
                        gParallel.ForEachSmall(Interval1i.Empty, (i) => Interlocked.Increment(ref ranEmpty));
                        Assert.Equal(0, ranEmpty);
                    });
                }
            }
        }

        [Fact]
        public void GParallel_MaxThreadsOnThisThread_LimitsParticipants()
        {
            int me = Environment.CurrentManagedThreadId;
            WithParallelMode(1, -1, () => {
                var threads = new ConcurrentDictionary<int, bool>();
                gParallel.ForIndex(5000, (i) => threads[Environment.CurrentManagedThreadId] = true);
                gParallel.ForEach(Interval1i.Range(5000), (i) => threads[Environment.CurrentManagedThreadId] = true);
                Assert.Single(threads);
                Assert.True(threads.ContainsKey(me));
            });

            foreach (int cap in new[] { 2, 4 }) {
                WithParallelMode(cap, -1, () => {
                    int active = 0, peak = 0;
                    gParallel.ForIndex(4000, (i) => {
                        int cur = Interlocked.Increment(ref active);
                        int prev;
                        while (cur > (prev = Volatile.Read(ref peak)))
                            Interlocked.CompareExchange(ref peak, cur, prev);
                        Thread.SpinWait(50);
                        Interlocked.Decrement(ref active);
                    });
                    Assert.InRange(peak, 1, cap);
                });
            }
        }

        [Fact]
        public void GParallel_LockFreeRangesAndLists_KeepAggregateExceptionContract()
        {
            foreach (int threads in new[] { 1, 2, 4 }) {
                foreach (long budget in new long[] { -1, 1, long.MaxValue }) {
                    WithParallelMode(threads, budget, () => {
                        foreach (int bad in new[] { 0, 5, 400 }) {
                            var ex1 = Assert.Throws<AggregateException>(() =>
                                gParallel.ForIndexSmall(500, (i) => { if (i == bad) throw new InvalidOperationException("bad"); }));
                            Assert.All(ex1.Flatten().InnerExceptions, e => Assert.IsType<InvalidOperationException>(e));

                            var ex2 = Assert.Throws<AggregateException>(() =>
                                gParallel.ForEachSmall(Interval1i.Range(500), (i) => { if (i == bad) throw new InvalidOperationException("bad"); }));
                            Assert.All(ex2.Flatten().InnerExceptions, e => Assert.IsType<InvalidOperationException>(e));

                            var ex3 = Assert.Throws<AggregateException>(() =>
                                gParallel.ForEachSmall(Enumerable.Range(0, 500).ToArray(), (i) => { if (i == bad) throw new InvalidOperationException("bad"); }));
                            Assert.All(ex3.Flatten().InnerExceptions, e => Assert.IsType<InvalidOperationException>(e));

                            var ex4 = Assert.Throws<AggregateException>(() =>
                                gParallel.ForEach(Interval1i.Range(500), (i) => { if (i == bad) throw new InvalidOperationException("bad"); }));
                            Assert.All(ex4.Flatten().InnerExceptions, e => Assert.IsType<InvalidOperationException>(e));
                        }
                    });
                }
            }
        }

        [Fact]
        public void Remesher_BitIdenticalAcross_1_2_4_Threads_DenseAndSparseDeletedMeshes()
        {
            foreach (bool sparse in new[] { false, true }) {
                DMesh3 input = sparse ? MakeSparseDeletedMesh(16) : MakeBumpySphere(16);
                DMesh3 targetMesh = new DMesh3(input);
                var target = new MeshProjectionTarget(targetMesh, new DMeshAABBTree3(targetMesh, true));

                Func<ulong> run = () => {
                    DMesh3 work = new DMesh3(input);
                    var r = new Remesher(work);
                    r.SetTargetEdgeLength(0.18);
                    r.SmoothSpeedT = 0.4;
                    r.EnableParallelSmooth = true;
                    r.EnableParallelProjection = true;
                    r.PreventNormalFlips = true;
                    r.MinTriangleQuality = 0.05;
                    r.SetProjectionTarget(target);
                    r.ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement;
                    r.VertexControlF = (vid) => {
                        if (!work.IsVertex(vid))
                            throw new InvalidOperationException("Deleted vertex passed to VertexControlF: " + vid);
                        return Remesher.VertexControl.AllowAll;
                    };
                    for (int k = 0; k < 4; ++k)
                        r.BasicRemeshPass();
                    Assert.True(work.TriangleCount > 0);
                    foreach (int vid in work.VertexIndices())
                        Assert.True(work.GetVertex(vid).IsFinite);
                    return HashMesh(work);
                };

                ulong serialHash;
                gParallel.SerialOnThisThread = true;
                try { serialHash = run(); } finally { gParallel.SerialOnThisThread = false; }

                foreach (int threads in new[] { 1, 2, 4 }) {
                    foreach (long budget in new long[] { -1, 1, 0 }) {
                        WithParallelMode(threads, budget, () => {
                            Assert.Equal(serialHash, run());
                        });
                    }
                }
            }
        }

        [Fact]
        public void RemesherPro_BitIdenticalAcross_1_2_4_Threads_IncludingFaceProjectionAndDeletedTriangles()
        {
            foreach (bool sparse in new[] { false, true }) {
                DMesh3 input = sparse ? MakeSparseDeletedMesh(14) : MakeBumpySphere(14);
                DMesh3 targetMesh = new DMesh3(input);
                MeshNormals.QuickCompute(targetMesh);
                var target = new MeshProjectionTarget(targetMesh, new DMeshAABBTree3(targetMesh, true));

                foreach (bool faceAligned in new[] { false, true }) {
                    Func<ulong> run = () => {
                        DMesh3 work = new DMesh3(input);
                        var r = new RemesherPro(work);
                        r.SetTargetEdgeLength(0.2);
                        r.SmoothSpeedT = 0.35;
                        r.EnableParallelSmooth = true;
                        r.EnableParallelProjection = true;
                        r.PreventNormalFlips = true;
                        r.SetProjectionTarget(target);
                        r.VertexControlF = (vid) => {
                            if (!work.IsVertex(vid))
                                throw new InvalidOperationException("Deleted vertex passed to RemesherPro VertexControlF: " + vid);
                            return Remesher.VertexControl.AllowAll;
                        };
                        if (faceAligned) {
                            r.UseFaceAlignedProjection = true;
                            r.ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement;
                            r.FastestRemesh(3, bDoFastSplits: false);
                        } else {
                            r.FastestRemesh(4, bDoFastSplits: false);
                        }
                        Assert.True(work.TriangleCount > 0);
                        foreach (int vid in work.VertexIndices())
                            Assert.True(work.GetVertex(vid).IsFinite);
                        return HashMesh(work);
                    };

                    ulong serialHash;
                    gParallel.SerialOnThisThread = true;
                    try { serialHash = run(); } finally { gParallel.SerialOnThisThread = false; }

                    foreach (int threads in new[] { 1, 2, 4 }) {
                        WithParallelMode(threads, -1, () => {
                            Assert.Equal(serialHash, run());
                        });
                    }
                }
            }
        }

        sealed class SubsetRemesher : Remesher
        {
            public readonly List<int> AllowedVertices;
            public int SmoothCalls;
            public int ProjectCalls;

            public SubsetRemesher(DMesh3 m, List<int> allowed) : base(m)
            {
                AllowedVertices = allowed;
            }

            protected override IEnumerable<int> smooth_vertices()
            {
                Interlocked.Increment(ref SmoothCalls);
                return AllowedVertices;
            }

            protected override IEnumerable<int> project_vertices()
            {
                Interlocked.Increment(ref ProjectCalls);
                return AllowedVertices;
            }
        }

        [Fact]
        public void Remesher_SubclassOverrideOfSmoothAndProjectVertices_IsRespectedInParallel()
        {
            DMesh3 input = MakeBumpySphere(10);
            DMesh3 targetMesh = new Sphere3Generator_NormalizedCube() { Radius = 1.5, EdgeVertices = 10 }.Generate().MakeDMesh();
            var target = new MeshProjectionTarget(targetMesh, new DMeshAABBTree3(targetMesh, true));

            var allowed = input.VertexIndices().Take(20).ToList();
            var allowedSet = new HashSet<int>(allowed);

            WithParallelMode(4, -1, () => {
                DMesh3 work = new DMesh3(input);
                var r = new SubsetRemesher(work, allowed);
                r.EnableSplits = false;
                r.EnableCollapses = false;
                r.EnableFlips = false;
                r.EnableSmoothing = true;
                r.SmoothSpeedT = 0.5;
                r.EnableParallelSmooth = true;
                r.EnableParallelProjection = true;
                r.SetProjectionTarget(target);
                r.ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement;
                r.BasicRemeshPass();

                Assert.True(r.SmoothCalls > 0);
                Assert.True(r.ProjectCalls > 0);
                foreach (int vid in work.VertexIndices()) {
                    if (!allowedSet.Contains(vid))
                        Assert.Equal(input.GetVertex(vid), work.GetVertex(vid));
                }
            });
        }

        [Fact]
        public void Remesher_CancelAndException_BehaveAsBeforeAcrossThreadCounts()
        {
            DMesh3 input = MakeSparseDeletedMesh(12);
            foreach (int threads in new[] { 1, 2, 4 }) {
                WithParallelMode(threads, -1, () => {
                    // Cancellation stops immediately without modifying mesh.
                    DMesh3 work = new DMesh3(input);
                    var r = new Remesher(work);
                    r.SetTargetEdgeLength(0.15);
                    r.Progress = new ProgressCancel(() => true);
                    r.BasicRemeshPass();
                    Assert.Equal(HashMesh(input), HashMesh(work));

                    // Exception inside VertexControlF during parallel smoothing propagates as AggregateException.
                    DMesh3 work2 = new DMesh3(input);
                    var r2 = new Remesher(work2);
                    r2.EnableSplits = false;
                    r2.EnableCollapses = false;
                    r2.EnableFlips = false;
                    r2.EnableParallelSmooth = true;
                    r2.SmoothSpeedT = 0.5;
                    int targetVid = work2.VertexIndices().First();
                    r2.VertexControlF = (vid) => {
                        if (vid == targetVid)
                            throw new InvalidOperationException("vertex control failure");
                        return Remesher.VertexControl.AllowAll;
                    };
                    var ex = Assert.Throws<AggregateException>(() => r2.BasicRemeshPass());
                    Assert.All(ex.Flatten().InnerExceptions, e => Assert.IsType<InvalidOperationException>(e));
                });
            }
        }

        [Fact]
        public void MeshWindingNumberGrid_BitIdenticalAcross_1_2_4_Threads_AndReuse_DenseAndSparse()
        {
            foreach (bool sparse in new[] { false, true }) {
                DMesh3 mesh = sparse ? MakeSparseDeletedMesh(12) : MakeBumpySphere(12);
                var spatial = new DMeshAABBTree3(mesh, true);

                foreach (bool useFast in new[] { false, true }) {
                    foreach (var mode in new[] { MeshWindingNumberGrid.ComputeModes.NarrowBand, MeshWindingNumberGrid.ComputeModes.FullGrid }) {
                        Func<ulong> run = () => {
                            var grid = new MeshWindingNumberGrid(mesh, spatial, 0.25) {
                                ComputeMode = mode,
                                UseFastWindingNumber = useFast
                            };
                            grid.Compute();
                            ulong h1 = HashGrid(grid.Grid);
                            // Reuse same instance
                            grid.Compute();
                            ulong h2 = HashGrid(grid.Grid);
                            Assert.Equal(h1, h2);
                            return h1;
                        };

                        ulong serialHash;
                        gParallel.SerialOnThisThread = true;
                        try { serialHash = run(); } finally { gParallel.SerialOnThisThread = false; }

                        foreach (int threads in new[] { 1, 2, 4 }) {
                            WithParallelMode(threads, -1, () => {
                                Assert.Equal(serialHash, run());
                            });
                        }
                    }
                }
            }
        }

        [Fact]
        public void GParallel_LongRangeWithSlowPrefix_ChunksStayCappedAt64()
        {
            if (Environment.ProcessorCount < 2)
                return;

            // Long enough that an uncapped first guided chunk is n / (2 * P) >= 1024, which would hold items
            // [64, 256) behind item 0 on the same thread and time out the wait below.
            int n = Math.Max(20000, 2048 * Environment.ProcessorCount);

            // 1. ForEach(Interval1i)
            using (var after64 = new ManualResetEventSlim(false)) {
                bool reached = false;
                gParallel.ForEach(Interval1i.Range(n), (i) => {
                    if (i == 0)
                        reached = after64.Wait(TimeSpan.FromSeconds(3));
                    else if (i >= 64 && i < 256)
                        after64.Set();
                });
                Assert.True(reached, "ForEach(Interval1i) held items [64, 256) behind item 0 in an oversized chunk");
            }

            // 2. ForIndex(n)
            using (var after64 = new ManualResetEventSlim(false)) {
                bool reached = false;
                gParallel.ForIndex(n, (i) => {
                    if (i == 0)
                        reached = after64.Wait(TimeSpan.FromSeconds(3));
                    else if (i >= 64 && i < 256)
                        after64.Set();
                });
                Assert.True(reached, "ForIndex held items [64, 256) behind item 0 in an oversized chunk");
            }

            // 3. ForEachSmall(Interval1i) handover path (budget=1 tick -> hands over after item 0)
            WithParallelMode(0, 1, () => {
                gParallel.SmallLoopHandovers = 0;
                using (var after65 = new ManualResetEventSlim(false)) {
                    bool reached = false;
                    gParallel.ForEachSmall(Interval1i.Range(n), (i) => {
                        if (i == 0) {
                            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                            while (System.Diagnostics.Stopwatch.GetTimestamp() - t0 < 2)
                                Thread.SpinWait(10);
                        } else if (i == 1) {
                            reached = after65.Wait(TimeSpan.FromSeconds(3));
                        } else if (i >= 65 && i < 256) {
                            after65.Set();
                        }
                    });
                    Assert.True(gParallel.SmallLoopHandovers > 0);
                    Assert.True(reached, "ForEachSmall(Interval1i) handover held items [65, 256) behind item 1 in an oversized chunk");
                }
            });

            // 4. ForIndexSmall(n) handover path (budget=1 tick -> hands over after item 0)
            WithParallelMode(0, 1, () => {
                gParallel.SmallLoopHandovers = 0;
                using (var after65 = new ManualResetEventSlim(false)) {
                    bool reached = false;
                    gParallel.ForIndexSmall(n, (i) => {
                        if (i == 0) {
                            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                            while (System.Diagnostics.Stopwatch.GetTimestamp() - t0 < 2)
                                Thread.SpinWait(10);
                        } else if (i == 1) {
                            reached = after65.Wait(TimeSpan.FromSeconds(3));
                        } else if (i >= 65 && i < 256) {
                            after65.Set();
                        }
                    });
                    Assert.True(gParallel.SmallLoopHandovers > 0);
                    Assert.True(reached, "ForIndexSmall handover held items [65, 256) behind item 1 in an oversized chunk");
                }
            });
        }

        [Fact]
        public void GParallel_CostlyItemsSideBySide_FirstPrefixSharedAcrossThreads()
        {
            if (Environment.ProcessorCount < 2)
                return;

            // Costly items sit side by side in the first ~12% prefix [0, prefix).
            // Choose n so an uncapped guided chunk n / (2 * P) strictly exceeds prefix on any core count P >= 2,
            // which would give one thread the entire costly prefix and starve helpers.
            int P = Environment.ProcessorCount;
            int n = Math.Max(5000, 1280 * P);
            int prefix = Math.Min(600, n / (2 * P) - 1);
            Assert.True(prefix >= 256);

            int[] listItems = Enumerable.Range(0, n).ToArray();

            void CheckPrefixShared(string label, int firstParallelIdx, Action<Action<int>> runLoop)
            {
                using (var otherThreadInPrefix = new ManualResetEventSlim(false)) {
                    int firstThreadId = -1;
                    int otherThreadHits = 0;
                    bool shared = false;
                    runLoop((i) => {
                        if (i >= prefix)
                            return;
                        if (i == firstParallelIdx) {
                            Volatile.Write(ref firstThreadId, Environment.CurrentManagedThreadId);
                            shared = otherThreadInPrefix.Wait(TimeSpan.FromSeconds(3));
                        } else if (i >= firstParallelIdx + 64) {
                            // Costly adjacent prefix item: if another thread picks it up, the prefix is not monopolized.
                            int owner = Volatile.Read(ref firstThreadId);
                            if (owner == -1 || Environment.CurrentManagedThreadId != owner) {
                                Interlocked.Increment(ref otherThreadHits);
                                otherThreadInPrefix.Set();
                            }
                        }
                    });
                    Assert.True(shared && otherThreadHits > 0,
                        $"{label}: costly side-by-side prefix [0, {prefix}) was not shared across threads (hits={otherThreadHits})");
                }
            }

            // 1. ForEach(Interval1i)
            CheckPrefixShared("ForEach(Interval1i)", 0, (body) => gParallel.ForEach(Interval1i.Range(n), body));

            // 2. ForIndex(n)
            CheckPrefixShared("ForIndex", 0, (body) => gParallel.ForIndex(n, body));

            // 3. ForEach(IList<int>)
            CheckPrefixShared("ForEach(IList<int>)", 0, (body) => gParallel.ForEach(listItems, body));

            // 4. ForEachSmall(Interval1i) handover after item 0
            WithParallelMode(0, 1, () => {
                gParallel.SmallLoopHandovers = 0;
                CheckPrefixShared("ForEachSmall(Interval1i)", 1, (body) => gParallel.ForEachSmall(Interval1i.Range(n), (i) => {
                    if (i == 0) {
                        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                        while (System.Diagnostics.Stopwatch.GetTimestamp() - t0 < 2)
                            Thread.SpinWait(10);
                    } else {
                        body(i);
                    }
                }));
                Assert.True(gParallel.SmallLoopHandovers > 0);
            });

            // 5. ForEachSmall(IList<int>) handover after item 0
            WithParallelMode(0, 1, () => {
                gParallel.SmallLoopHandovers = 0;
                CheckPrefixShared("ForEachSmall(IList<int>)", 1, (body) => gParallel.ForEachSmall(listItems, (i) => {
                    if (i == 0) {
                        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                        while (System.Diagnostics.Stopwatch.GetTimestamp() - t0 < 2)
                            Thread.SpinWait(10);
                    } else {
                        body(i);
                    }
                }));
                Assert.True(gParallel.SmallLoopHandovers > 0);
            });

            // 6. ForIndexSmall(n) handover after item 0
            WithParallelMode(0, 1, () => {
                gParallel.SmallLoopHandovers = 0;
                CheckPrefixShared("ForIndexSmall", 1, (body) => gParallel.ForIndexSmall(n, (i) => {
                    if (i == 0) {
                        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                        while (System.Diagnostics.Stopwatch.GetTimestamp() - t0 < 2)
                            Thread.SpinWait(10);
                    } else {
                        body(i);
                    }
                }));
                Assert.True(gParallel.SmallLoopHandovers > 0);
            });
        }

        [Fact]
        public void MeshWindingNumberGrid_CancelAndException_BehaveAsBefore()
        {
            DMesh3 mesh = MakeBumpySphere(10);
            var spatial = new DMeshAABBTree3(mesh, true);

            // Reference uncancelled FullGrid fast-winding result so we can verify cancelled runs leave cells uncomputed.
            var refFullFast = new MeshWindingNumberGrid(mesh, spatial, 0.2) {
                ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid,
                UseFastWindingNumber = true
            };
            refFullFast.Compute();
            float[] refBuf = refFullFast.Grid.Buffer;
            int refNonZero = 0;
            for (int i = 0; i < refBuf.Length; ++i)
                if (refBuf[i] != 0.0f)
                    refNonZero++;
            Assert.True(refNonZero > 500);

            foreach (int threads in new[] { 1, 2, 4 }) {
                WithParallelMode(threads, -1, () => {
                    foreach (bool useFast in new[] { false, true }) {
                        foreach (var mode in new[] { MeshWindingNumberGrid.ComputeModes.NarrowBand, MeshWindingNumberGrid.ComputeModes.FullGrid }) {
                            int calls = 0;
                            var grid = new MeshWindingNumberGrid(mesh, spatial, 0.2) {
                                ComputeMode = mode,
                                UseFastWindingNumber = useFast,
                                CancelF = () => Interlocked.Increment(ref calls) > 2
                            };
                            grid.Compute();
                            Assert.True(calls > 0);
                            if (mode == MeshWindingNumberGrid.ComputeModes.FullGrid && useFast) {
                                float[] got = grid.Grid.Buffer;
                                int uncomputed = 0;
                                for (int i = 0; i < refBuf.Length; ++i)
                                    if (refBuf[i] != 0.0f && got[i] == 0.0f)
                                        uncomputed++;
                                Assert.True(uncomputed > refNonZero / 2,
                                    $"Cancelled FullGrid (threads={threads}) computed too many cells: uncomputed={uncomputed}, refNonZero={refNonZero}");
                            }
                        }
                    }

                    // Exception from CancelF inside parallel FullGrid fast-winding loop propagates as AggregateException.
                    int exCalls = 0;
                    var exGrid = new MeshWindingNumberGrid(mesh, spatial, 0.25) {
                        ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid,
                        UseFastWindingNumber = true,
                        CancelF = () => {
                            if (Interlocked.Increment(ref exCalls) >= 1)
                                throw new InvalidOperationException("cancel boom");
                            return false;
                        }
                    };
                    var ex = Assert.Throws<AggregateException>(() => exGrid.Compute());
                    Assert.All(ex.Flatten().InnerExceptions, e => Assert.IsType<InvalidOperationException>(e));
                });
            }
        }

        [Fact]
        public void DMeshAABBTree_WindingDecisions_ConcurrentBuild_BitIdenticalAcross_1_2_4_Threads()
        {
            DMesh3 mesh = MakeSparseDeletedMesh(18);
            var rng = new Random(20261227);
            int nPts = 600;
            var pts = new Vector3d[nPts];
            for (int i = 0; i < nPts; ++i)
                pts[i] = new Vector3d(rng.NextDouble() * 3.0 - 1.5, rng.NextDouble() * 3.0 - 1.5, rng.NextDouble() * 3.0 - 1.5);

            var refTree = new DMeshAABBTree3(mesh, true);
            refTree.FastWindingNumber(Vector3d.Zero);
            var refFloats = new float[nPts];
            var refSide = new bool[nPts];
            for (int i = 0; i < nPts; ++i) {
                double w = refTree.FastWindingNumber(pts[i]);
                refFloats[i] = (float)w;
                refSide[i] = w > 0.5;
            }

            foreach (int threads in new[] { 1, 2, 4 }) {
                WithParallelMode(threads, -1, () => {
                    // Fresh tree each time so concurrent threads race on WindingRuns construction.
                    var tree = new DMeshAABBTree3(mesh, true);
                    tree.FastWindingNumber(Vector3d.Zero);
                    var gotFloats = new float[nPts];
                    var gotSide = new bool[nPts];
                    gParallel.ForIndex(nPts, (i) => {
                        gotFloats[i] = tree.FastWindingFloat(pts[i]);
                        gotSide[i] = tree.FastWindingFor(pts[i], 0.5) > 0.5;
                    });
                    for (int i = 0; i < nPts; ++i) {
                        Assert.Equal(FloatBits(refFloats[i]), FloatBits(gotFloats[i]));
                        Assert.Equal(refSide[i], gotSide[i]);
                    }
                });
            }
        }
    }
}
