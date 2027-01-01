using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Differential, order-preservation, allocation, invariance and concurrency tests for
    /// <see cref="TriangleHashGrid"/> against a reference <c>Dictionary&lt;long, List&lt;int&gt;&gt;</c>
    /// implementation (#4171).
    /// </summary>
    public class TriangleHashGridFlatTests
    {
        // Clean copy of the pre-flat Dictionary<long, List<int>> TriangleHashGrid as an exact-order oracle.
        sealed class ReferenceTriangleHashGrid
        {
            public int MaxCellsPerTriangle = 16;
            public const int LevelFactor = 4;

            readonly Vector3d origin;
            readonly double cellSize;
            readonly List<Dictionary<long, List<int>>> levels = new List<Dictionary<long, List<int>>>();

            struct Entry
            {
                public bool Present;
                public int Level;
                public long[] Keys;
                public AxisAlignedBox3d Box;
                public int Stamp;
                public int Version;
            }

            Entry[] entries = new Entry[0];
            int count_present;
            int stamp;
            readonly HashSet<int> unplaced = new HashSet<int>();

            const int MaxLevels = 20;
            const long Bias = 1 << 20;

            public ReferenceTriangleHashGrid(Vector3d origin, double cellSize)
            {
                this.origin = origin;
                this.cellSize = cellSize;
            }

            public int LevelCount => levels.Count;
            public int Count => count_present;

            double level_size(int level) => level == 0 ? cellSize : cellSize * Math.Pow(LevelFactor, level);

            bool cell_range(ref AxisAlignedBox3d box, int level, out Vector3i lo, out Vector3i hi)
            {
                double s = level_size(level);
                double ax = Math.Floor((box.Min.x - origin.x) / s), bx = Math.Floor((box.Max.x - origin.x) / s);
                if (!(ax >= -Bias + 1 && bx < Bias - 1 && ax <= bx)) { lo = hi = Vector3i.Zero; return false; }
                double ay = Math.Floor((box.Min.y - origin.y) / s), by = Math.Floor((box.Max.y - origin.y) / s);
                if (!(ay >= -Bias + 1 && by < Bias - 1 && ay <= by)) { lo = hi = Vector3i.Zero; return false; }
                double az = Math.Floor((box.Min.z - origin.z) / s), bz = Math.Floor((box.Max.z - origin.z) / s);
                if (!(az >= -Bias + 1 && bz < Bias - 1 && az <= bz)) { lo = hi = Vector3i.Zero; return false; }
                lo = new Vector3i((int)ax, (int)ay, (int)az);
                hi = new Vector3i((int)bx, (int)by, (int)bz);
                return true;
            }

            static long count(Vector3i lo, Vector3i hi) => (long)(hi.x - lo.x + 1) * (hi.y - lo.y + 1) * (hi.z - lo.z + 1);
            static long key(int i, int j, int k) => (i + Bias) | ((j + Bias) << 21) | ((k + Bias) << 42);
            static Vector3i unkey(long kk)
            {
                const long mask = (1 << 21) - 1;
                return new Vector3i((int)((kk & mask) - Bias), (int)(((kk >> 21) & mask) - Bias), (int)(((kk >> 42) & mask) - Bias));
            }

            public void Insert(int tid, AxisAlignedBox3d box)
            {
                if (tid < 0) throw new ArgumentOutOfRangeException(nameof(tid));
                Remove(tid);
                if (tid >= entries.Length)
                    Array.Resize(ref entries, Math.Max(tid + 1, 2 * entries.Length));
                Entry e = new Entry { Present = true, Level = -1, Box = box, Stamp = entries[tid].Stamp, Version = entries[tid].Version + 1 };
                for (int level = 0; level < MaxLevels; ++level) {
                    if (!cell_range(ref box, level, out Vector3i lo, out Vector3i hi)) continue;
                    if (count(lo, hi) > MaxCellsPerTriangle) continue;
                    while (levels.Count <= level)
                        levels.Add(new Dictionary<long, List<int>>(EdgeKeyComparer.Instance));
                    var cells = levels[level];
                    long[] keys = new long[count(lo, hi)];
                    int idx = 0;
                    for (int k = lo.z; k <= hi.z; ++k)
                        for (int j = lo.y; j <= hi.y; ++j)
                            for (int i = lo.x; i <= hi.x; ++i) {
                                long kk = key(i, j, k);
                                if (!cells.TryGetValue(kk, out List<int> list)) {
                                    list = new List<int>();
                                    cells[kk] = list;
                                }
                                list.Add(tid);
                                keys[idx++] = kk;
                            }
                    e.Level = level;
                    e.Keys = keys;
                    break;
                }
                if (e.Level < 0) unplaced.Add(tid);
                entries[tid] = e;
                count_present++;
            }

            public void Update(int tid, AxisAlignedBox3d box)
            {
                if (tid >= 0 && tid < entries.Length) {
                    ref Entry e = ref entries[tid];
                    if (e.Present && e.Level == 0 && e.Keys != null
                        && cell_range(ref box, 0, out Vector3i lo, out Vector3i hi)
                        && count(lo, hi) == e.Keys.Length) {
                        long[] keys = e.Keys;
                        int idx = 0;
                        bool same = true;
                        for (int k = lo.z; k <= hi.z && same; ++k)
                            for (int j = lo.y; j <= hi.y && same; ++j)
                                for (int i = lo.x; i <= hi.x; ++i) {
                                    if (keys[idx++] != key(i, j, k)) { same = false; break; }
                                }
                        if (same) {
                            e.Box = box;
                            ++e.Version;
                            return;
                        }
                    }
                }
                Insert(tid, box);
            }

            public void Remove(int tid)
            {
                if (tid < 0 || tid >= entries.Length || !entries[tid].Present) return;
                Entry e = entries[tid];
                entries[tid] = new Entry { Stamp = e.Stamp, Version = e.Version };
                count_present--;
                if (e.Level < 0) {
                    unplaced.Remove(tid);
                    return;
                }
                var cells = levels[e.Level];
                foreach (long kk in e.Keys) {
                    if (cells.TryGetValue(kk, out List<int> list)) {
                        int i = list.IndexOf(tid);
                        if (i >= 0) {
                            list[i] = list[list.Count - 1];
                            list.RemoveAt(list.Count - 1);
                        }
                        if (list.Count == 0) cells.Remove(kk);
                    }
                }
            }

            public int VersionOf(int tid) => (tid < 0 || tid >= entries.Length) ? 0 : entries[tid].Version;

            public bool TryGetBox(int tid, out AxisAlignedBox3d box)
            {
                if (tid < 0 || tid >= entries.Length || !entries[tid].Present) {
                    box = AxisAlignedBox3d.Empty;
                    return false;
                }
                box = entries[tid].Box;
                return true;
            }

            public void Query(AxisAlignedBox3d box, Action<int> f)
            {
                if (++stamp == int.MaxValue) {
                    for (int i = 0; i < entries.Length; ++i) entries[i].Stamp = 0;
                    stamp = 1;
                }
                for (int level = 0; level < levels.Count; ++level) {
                    var cells = levels[level];
                    if (cells.Count == 0) continue;
                    bool inRange = cell_range(ref box, level, out Vector3i lo, out Vector3i hi);
                    if (!inRange || count(lo, hi) > cells.Count) {
                        foreach (var kv in cells) {
                            Vector3i c = unkey(kv.Key);
                            if (!inRange || (c.x >= lo.x && c.x <= hi.x && c.y >= lo.y && c.y <= hi.y && c.z >= lo.z && c.z <= hi.z))
                                visit(kv.Value, ref box, f);
                        }
                        continue;
                    }
                    for (int k = lo.z; k <= hi.z; ++k)
                        for (int j = lo.y; j <= hi.y; ++j)
                            for (int i = lo.x; i <= hi.x; ++i)
                                if (cells.TryGetValue(key(i, j, k), out List<int> list))
                                    visit(list, ref box, f);
                }
                foreach (int tid in unplaced)
                    if (!is_finite(ref entries[tid].Box) || overlap(ref entries[tid].Box, ref box))
                        f(tid);
            }

            void visit(List<int> list, ref AxisAlignedBox3d box, Action<int> f)
            {
                for (int q = 0; q < list.Count; ++q) {
                    int tid = list[q];
                    if (entries[tid].Stamp == stamp) continue;
                    entries[tid].Stamp = stamp;
                    if (overlap(ref entries[tid].Box, ref box))
                        f(tid);
                }
            }

            public bool QueryMatches(int tid, ref AxisAlignedBox3d box)
            {
                if (tid < 0 || tid >= entries.Length || !entries[tid].Present) return false;
                if (entries[tid].Level < 0 && !is_finite(ref entries[tid].Box)) return true;
                return overlap(ref entries[tid].Box, ref box);
            }

            static bool is_finite(ref AxisAlignedBox3d b)
            {
                double s = b.Min.x + b.Min.y + b.Min.z + b.Max.x + b.Max.y + b.Max.z;
                return !(double.IsNaN(s) || double.IsInfinity(s));
            }

            static bool overlap(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b)
            {
                return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                    && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
            }
        }

        static void AssertQuerySequenceEqual(
            ReferenceTriangleHashGrid expected, TriangleHashGrid actual,
            AxisAlignedBox3d q, TriangleHashGrid.QueryBuffer buf, List<int> expOut, List<int> actOut)
        {
            expOut.Clear();
            actOut.Clear();
            expected.Query(q, tid => expOut.Add(tid));
            actual.Query(q, tid => actOut.Add(tid));
            Assert.Equal(expOut, actOut);

            actual.QueryReadOnly(q, buf);
            Assert.Equal(expOut, buf.Results);
        }

        [Fact]
        public void DifferentialRandomSequence_ExactOrder_MultiScale_And_EmptyRefill()
        {
            var rnd = new Random(4171);
            var origin = new Vector3d(-10, -10, -10);
            var expected = new ReferenceTriangleHashGrid(origin, 0.25);
            var actual = new TriangleHashGrid(origin, 0.25);
            var buf = new TriangleHashGrid.QueryBuffer();
            var expOut = new List<int>();
            var actOut = new List<int>();

            const int MaxId = 1200;
            for (int step = 0; step < 25000; ++step) {
                int op = rnd.Next(100);
                int tid = rnd.Next(MaxId);
                if (op < 35) {
                    // Insert: mix of very small, medium, very large (many levels), flat, and occasional non-finite
                    AxisAlignedBox3d box = MakeRandomBox(rnd, origin, step);
                    expected.Insert(tid, box);
                    actual.Insert(tid, box);
                } else if (op < 65) {
                    // Update: half small jitter (hits in-place path), half larger jump (changes cells or level)
                    AxisAlignedBox3d box;
                    if (actual.TryGetBox(tid, out AxisAlignedBox3d cur) && rnd.Next(2) == 0 && cur.Min.IsFinite && cur.Max.IsFinite) {
                        Vector3d d = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5) * 0.02;
                        box = new AxisAlignedBox3d(cur.Min + d, cur.Max + d);
                    } else {
                        box = MakeRandomBox(rnd, origin, step);
                    }
                    expected.Update(tid, box);
                    actual.Update(tid, box);
                } else if (op < 88) {
                    expected.Remove(tid);
                    actual.Remove(tid);
                } else {
                    // Query: mix of tiny, medium, huge (forces fallback scan), and non-finite queries
                    AxisAlignedBox3d q = MakeRandomQueryBox(rnd, origin, step);
                    AssertQuerySequenceEqual(expected, actual, q, buf, expOut, actOut);
                    var qq = q;
                    for (int k = 0; k < 5; ++k) {
                        int probe = rnd.Next(MaxId + 4) - 2;
                        Assert.Equal(expected.QueryMatches(probe, ref qq), actual.QueryMatches(probe, ref qq));
                    }
                }

                if ((step & 255) == 0) {
                    Assert.Equal(expected.Count, actual.Count);
                    Assert.Equal(expected.LevelCount, actual.LevelCount);
                    for (int check = 0; check < 20; ++check) {
                        int id = rnd.Next(MaxId + 4) - 2;
                        Assert.Equal(expected.VersionOf(id), actual.VersionOf(id));
                        Assert.Equal(expected.TryGetBox(id, out AxisAlignedBox3d eb), actual.TryGetBox(id, out AxisAlignedBox3d ab));
                        if (expected.TryGetBox(id, out _)) {
                            Assert.Equal(BitConverter.DoubleToInt64Bits(eb.Min.x), BitConverter.DoubleToInt64Bits(ab.Min.x));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(eb.Max.z), BitConverter.DoubleToInt64Bits(ab.Max.z));
                        }
                    }
                }
            }

            Assert.True(actual.LevelCount >= 3);
            Assert.Equal(expected.Count, actual.Count);

            // Empty every triangle and refill to verify chunk pool + cell order free-list recycling
            for (int tid = 0; tid < MaxId; ++tid) {
                expected.Remove(tid);
                actual.Remove(tid);
            }
            Assert.Equal(0, actual.Count);
            AssertQuerySequenceEqual(expected, actual, new AxisAlignedBox3d(new Vector3d(-1e9, -1e9, -1e9), new Vector3d(1e9, 1e9, 1e9)), buf, expOut, actOut);
            Assert.Empty(actOut);

            for (int tid = 0; tid < 400; ++tid) {
                AxisAlignedBox3d box = MakeRandomBox(rnd, origin, tid);
                expected.Insert(tid, box);
                actual.Insert(tid, box);
                Assert.Equal(expected.VersionOf(tid), actual.VersionOf(tid));
            }
            for (int q = 0; q < 50; ++q) {
                AssertQuerySequenceEqual(expected, actual, MakeRandomQueryBox(rnd, origin, q), buf, expOut, actOut);
            }
        }

        [Fact]
        public void CellChunkTransitions_1_2_3_14_15_28_29_EmptyAndRefill_ExactOrder()
        {
            // Stress single-cell transitions across inline (1, 2) and multi-chunk boundaries (3, 14, 15, 28, 29, 45)
            // plus repeated full emptying and refilling of multiple cells in exact LIFO fallback order.
            var expected = new ReferenceTriangleHashGrid(Vector3d.Zero, 1.0);
            var actual = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var buf = new TriangleHashGrid.QueryBuffer();
            var expOut = new List<int>();
            var actOut = new List<int>();
            var rnd = new Random(99);

            for (int round = 0; round < 5; ++round) {
                var live = new List<int>();
                // Populate 40 distinct cells with 1..50 items each
                int nextId = 0;
                for (int cell = 0; cell < 40; ++cell) {
                    int n = (cell % 5 == 0) ? 45 : (cell % 5 == 1) ? 15 : (cell % 5 == 2) ? 3 : (cell % 5 == 3) ? 2 : 1;
                    double cx = cell * 2.0 + 0.25;
                    for (int k = 0; k < n; ++k) {
                        int tid = nextId++;
                        var b = new AxisAlignedBox3d(new Vector3d(cx, 0.25, 0.25), new Vector3d(cx + 0.1, 0.35, 0.35));
                        expected.Insert(tid, b);
                        actual.Insert(tid, b);
                        live.Add(tid);
                    }
                }

                // Trigger both range query and fallback query (box spans 1000 cells > 40 occupied)
                var hugeQ = new AxisAlignedBox3d(new Vector3d(-5, -5, -5), new Vector3d(100, 100, 100));
                AssertQuerySequenceEqual(expected, actual, hugeQ, buf, expOut, actOut);

                // Randomly remove 75 % (emptying many cells and shrinking multi-chunk cells through 29->28, 15->14, 3->2->1->0)
                for (int i = live.Count - 1; i >= 0; --i) {
                    int j = rnd.Next(i + 1);
                    int tmp = live[i]; live[i] = live[j]; live[j] = tmp;
                }
                int removeCount = live.Count * 3 / 4;
                for (int i = 0; i < removeCount; ++i) {
                    int tid = live[i];
                    expected.Remove(tid);
                    actual.Remove(tid);
                    if ((i & 31) == 0)
                        AssertQuerySequenceEqual(expected, actual, hugeQ, buf, expOut, actOut);
                }

                // Re-insert into both newly emptied cells and brand-new cells (exercises LIFO slot reuse + chunk free list)
                for (int i = 0; i < removeCount; ++i) {
                    int tid = live[i];
                    int cell = rnd.Next(55);
                    double cx = cell * 2.0 + 0.25;
                    var b = new AxisAlignedBox3d(new Vector3d(cx, 0.25, 0.25), new Vector3d(cx + 0.1, 0.35, 0.35));
                    expected.Insert(tid, b);
                    actual.Insert(tid, b);
                }
                AssertQuerySequenceEqual(expected, actual, hugeQ, buf, expOut, actOut);

                // Empty completely before next round
                foreach (int tid in live) {
                    expected.Remove(tid);
                    actual.Remove(tid);
                }
                Assert.Equal(0, actual.Count);
            }
        }

        [Fact]
        public void LargeCoordinatesAround1e6_And_NonFiniteBoxes_ExactOrder()
        {
            var origin = new Vector3d(1e6, -1e6, 5e5);
            var expected = new ReferenceTriangleHashGrid(origin, 0.5);
            var actual = new TriangleHashGrid(origin, 0.5);
            var buf = new TriangleHashGrid.QueryBuffer();
            var expOut = new List<int>();
            var actOut = new List<int>();
            var rnd = new Random(1000000);

            for (int i = 0; i < 600; ++i) {
                AxisAlignedBox3d box;
                if (i % 50 == 0) {
                    box = new AxisAlignedBox3d(new Vector3d(double.NaN, 1e6, 5e5), new Vector3d(1e6 + 1, 1e6 + 1, 5e5 + 1));
                } else if (i % 50 == 1) {
                    box = new AxisAlignedBox3d(new Vector3d(double.NegativeInfinity, 0, 0), new Vector3d(1e6, 1e6, 1e6));
                } else if (i % 50 == 2) {
                    // Far beyond level-0 key range -> lands on coarser level
                    box = new AxisAlignedBox3d(origin + new Vector3d(2e6, 0, 0), origin + new Vector3d(2e6 + 1, 1, 1));
                } else if (i % 50 == 3) {
                    // Huge triangle overlapping many fine cells -> coarser level
                    box = new AxisAlignedBox3d(origin + new Vector3d(-50, -50, -50), origin + new Vector3d(50, 50, 50));
                } else {
                    Vector3d p = origin + new Vector3d(rnd.NextDouble() * 40 - 20, rnd.NextDouble() * 40 - 20, rnd.NextDouble() * 40 - 20);
                    double sz = Math.Pow(10, -4 + 4 * rnd.NextDouble());
                    box = new AxisAlignedBox3d(p, p + new Vector3d(sz, sz * 0.7, i % 7 == 0 ? 0.0 : sz * 0.5));
                }
                expected.Insert(i, box);
                actual.Insert(i, box);
            }

            // Mix updates and removes
            for (int i = 0; i < 200; ++i) {
                int tid = rnd.Next(600);
                if (i % 3 == 0) {
                    expected.Remove(tid);
                    actual.Remove(tid);
                } else {
                    Vector3d p = origin + new Vector3d(rnd.NextDouble() * 40 - 20, rnd.NextDouble() * 40 - 20, rnd.NextDouble() * 40 - 20);
                    var box = new AxisAlignedBox3d(p, p + new Vector3d(0.2, 0.2, 0.2));
                    expected.Update(tid, box);
                    actual.Update(tid, box);
                }
            }

            Assert.Equal(expected.Count, actual.Count);
            Assert.Equal(expected.LevelCount, actual.LevelCount);
            for (int k = 0; k < 60; ++k) {
                Vector3d p = origin + new Vector3d(rnd.NextDouble() * 40 - 20, rnd.NextDouble() * 40 - 20, rnd.NextDouble() * 40 - 20);
                double sz = k % 5 == 0 ? 100.0 : 1.5;
                var q = new AxisAlignedBox3d(p, p + new Vector3d(sz, sz, sz));
                AssertQuerySequenceEqual(expected, actual, q, buf, expOut, actOut);
            }
            // Non-finite query box must also match (returns unplaced non-finite boxes)
            AssertQuerySequenceEqual(expected, actual, new AxisAlignedBox3d(new Vector3d(double.NaN, 0, 0), new Vector3d(1, 1, 1)), buf, expOut, actOut);
        }

        [Fact]
        public void VersionPreservedAcrossRemove_And_UpdateZeroAlloc()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var b0 = new AxisAlignedBox3d(new Vector3d(0.1, 0.1, 0.1), new Vector3d(0.4, 0.4, 0.4));
            var b1 = new AxisAlignedBox3d(new Vector3d(0.2, 0.2, 0.2), new Vector3d(0.5, 0.5, 0.5));
            var b2 = new AxisAlignedBox3d(new Vector3d(1.2, 0.2, 0.2), new Vector3d(1.5, 0.5, 0.5));

            Assert.Equal(0, grid.VersionOf(7));
            Assert.Equal(0, grid.VersionOf(-1));
            grid.Insert(7, b0);
            Assert.Equal(1, grid.VersionOf(7));
            grid.Update(7, b1);
            Assert.Equal(2, grid.VersionOf(7));
            grid.Remove(7);
            Assert.Equal(2, grid.VersionOf(7));
            Assert.False(grid.TryGetBox(7, out _));
            grid.Insert(7, b2);
            Assert.Equal(3, grid.VersionOf(7));
            grid.Update(7, b0);
            Assert.Equal(4, grid.VersionOf(7));

            // Pre-populate cells so bucket/chunk arrays do not grow during the steady-state measurement
            for (int i = 0; i < 64; ++i) {
                var box = new AxisAlignedBox3d(new Vector3d(i * 0.1, 0.1, 0.1), new Vector3d(i * 0.1 + 0.05, 0.2, 0.2));
                grid.Insert(i, box);
            }
            // Warm up Update (both in-place and cross-cell)
            for (int k = 0; k < 10; ++k) {
                grid.Update(7, (k & 1) == 0 ? b0 : b1);
                grid.Update(8, (k & 1) == 0 ? b0 : b2);
            }

            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int k = 0; k < 1000; ++k) {
                // In-place update (same level-0 cell)
                grid.Update(7, (k & 1) == 0 ? b0 : b1);
                // Cross-cell update (between two already-occupied cells -> zero bucket/chunk growth, zero long[] keys!)
                grid.Update(8, (k & 1) == 0 ? b0 : b2);
            }
            long after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0, after - before);
        }

        [Fact]
        public void QueryReadOnly_ParallelEqualsSerial_ExactOrder()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 0.25);
            var rnd = new Random(77);
            for (int i = 0; i < 1500; ++i)
                grid.Insert(i, MakeRandomBox(rnd, Vector3d.Zero, i));

            var queries = new AxisAlignedBox3d[200];
            for (int i = 0; i < queries.Length; ++i)
                queries[i] = MakeRandomQueryBox(rnd, Vector3d.Zero, i);

            int[][] serial = new int[queries.Length][];
            var sBuf = new TriangleHashGrid.QueryBuffer();
            for (int i = 0; i < queries.Length; ++i) {
                grid.QueryReadOnly(queries[i], sBuf);
                serial[i] = sBuf.Results.ToArray();
            }

            int[][] parallel = new int[queries.Length][];
            Parallel.For(0, queries.Length,
                () => new TriangleHashGrid.QueryBuffer(),
                (i, _, localBuf) => {
                    grid.QueryReadOnly(queries[i], localBuf);
                    parallel[i] = localBuf.Results.ToArray();
                    return localBuf;
                },
                _ => { });

            for (int i = 0; i < queries.Length; ++i)
                Assert.Equal(serial[i], parallel[i]);
        }

        [Fact]
        public void Huge_FarFromOrigin_Degenerate_And_UnplacedBoxes_ExactOrder()
        {
            var expected = new ReferenceTriangleHashGrid(Vector3d.Zero, 1.0);
            var actual = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var buf = new TriangleHashGrid.QueryBuffer();
            var expOut = new List<int>();
            var actOut = new List<int>();

            // Negative tid must keep throwing ArgumentOutOfRangeException
            Assert.Throws<ArgumentOutOfRangeException>(() => actual.Insert(-1, new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)));

            // Cover every boundary box class:
            // - degenerate point (Min == Max), 1D segment, 2D flat on X/Y/Z
            // - inverted / empty box (Min > Max -> cell_range false -> finite unplaced)
            // - huge finite box landing on high coarse levels (levels 5..18)
            // - huge finite box exceeding MaxCellsPerTriangle even on level 19 -> finite unplaced
            // - far-from-origin finite box (1e6, 1e9 -> coarse levels; 1e22 -> beyond Bias on level 19 -> finite unplaced)
            // - non-finite boxes (NaN, +Inf, -Inf) -> unplaced
            var specialBoxes = new AxisAlignedBox3d[] {
                new AxisAlignedBox3d(0.25, 0.25, 0.25, 0.25, 0.25, 0.25),                         // 0: point
                new AxisAlignedBox3d(0.1, 0.2, 0.3, 2.5, 0.2, 0.3),                               // 1: 1D line along X
                new AxisAlignedBox3d(0.1, 0.2, 0.3, 0.1, 3.0, 4.0),                               // 2: 2D flat on YZ
                new AxisAlignedBox3d(0.1, 0.2, 0.3, 3.0, 0.2, 4.0),                               // 3: 2D flat on XZ
                new AxisAlignedBox3d(0.1, 0.2, 0.3, 3.0, 4.0, 0.3),                               // 4: 2D flat on XY
                AxisAlignedBox3d.Empty,                                                            // 5: inverted/empty (finite unplaced)
                new AxisAlignedBox3d(-5000, -5000, -5000, 5000, 5000, 5000),                      // 6: huge coarse-level box
                new AxisAlignedBox3d(-1e12, -1e12, -1e12, 1e12, 1e12, 1e12),                      // 7: very huge coarse-level box
                new AxisAlignedBox3d(-1e20, -1e20, -1e20, 1e20, 1e20, 1e20),                      // 8: finite unplaced (too large even at level 19)
                new AxisAlignedBox3d(1e6, -1e6, 5e5, 1e6 + 0.5, -1e6 + 0.5, 5e5 + 0.5),          // 9: far from origin (1e6)
                new AxisAlignedBox3d(5e7, 5e7, 5e7, 5e7 + 1.0, 5e7 + 1.0, 5e7 + 1.0),            // 10: past level-0 Bias -> coarse level
                new AxisAlignedBox3d(1e22, 0, 0, 1e22 + 1e10, 10, 10),                            // 11: finite unplaced (past level-19 Bias)
                new AxisAlignedBox3d(double.NaN, 0, 0, 1, 1, 1),                                  // 12: NaN unplaced
                new AxisAlignedBox3d(double.NegativeInfinity, -1, -1, 1, 1, 1),                   // 13: -Inf unplaced
                new AxisAlignedBox3d(0, 0, 0, 1, double.PositiveInfinity, 1),                     // 14: +Inf unplaced
            };

            for (int i = 0; i < specialBoxes.Length; ++i) {
                expected.Insert(i, specialBoxes[i]);
                actual.Insert(i, specialBoxes[i]);
            }

            var queries = new AxisAlignedBox3d[] {
                new AxisAlignedBox3d(0.25, 0.25, 0.25, 0.25, 0.25, 0.25),                         // touches point box
                new AxisAlignedBox3d(0, 0, 0, 5, 5, 5),                                           // overlaps small/degenerate/huge
                new AxisAlignedBox3d(1e6 - 1, -1e6 - 1, 5e5 - 1, 1e6 + 2, -1e6 + 2, 5e5 + 2),    // around 1e6
                new AxisAlignedBox3d(5e7 - 1, 5e7 - 1, 5e7 - 1, 5e7 + 2, 5e7 + 2, 5e7 + 2),      // around 5e7
                new AxisAlignedBox3d(1e22 - 1e10, -1, -1, 1e22 + 2e10, 20, 20),                  // hits finite-unplaced far box
                new AxisAlignedBox3d(-1e15, -1e15, -1e15, 1e15, 1e15, 1e15),                      // wide fallback scan
                AxisAlignedBox3d.Empty,                                                            // empty query box
                new AxisAlignedBox3d(double.NaN, 0, 0, 1, 1, 1),                                  // non-finite query box
            };

            foreach (var q in queries) {
                AssertQuerySequenceEqual(expected, actual, q, buf, expOut, actOut);
                var qq = q;
                for (int i = 0; i < specialBoxes.Length; ++i)
                    Assert.Equal(expected.QueryMatches(i, ref qq), actual.QueryMatches(i, ref qq));
            }

            // Transition unplaced -> placed -> unplaced via Update and Remove
            var normalBox = new AxisAlignedBox3d(0.1, 0.1, 0.1, 0.4, 0.4, 0.4);
            foreach (int id in new[] { 5, 8, 11, 12, 13, 14 }) {
                expected.Update(id, normalBox);
                actual.Update(id, normalBox);
                Assert.Equal(expected.VersionOf(id), actual.VersionOf(id));
            }
            foreach (var q in queries)
                AssertQuerySequenceEqual(expected, actual, q, buf, expOut, actOut);

            foreach (int id in new[] { 0, 1, 6, 9 }) {
                expected.Update(id, specialBoxes[12]); // placed -> NaN unplaced
                actual.Update(id, specialBoxes[12]);
            }
            foreach (var q in queries)
                AssertQuerySequenceEqual(expected, actual, q, buf, expOut, actOut);

            for (int i = 0; i < specialBoxes.Length; ++i) {
                expected.Remove(i);
                actual.Remove(i);
                Assert.Equal(expected.Count, actual.Count);
                Assert.Equal(expected.VersionOf(i), actual.VersionOf(i));
            }
            Assert.Equal(0, actual.Count);
            foreach (var q in queries)
                AssertQuerySequenceEqual(expected, actual, q, buf, expOut, actOut);
        }

        [Fact]
        public void Query_SimilarityInvariance_AllFrames()
        {
            var rnd = new Random(123);
            var baseTris = new Triangle3d[300];
            for (int i = 0; i < baseTris.Length; ++i) {
                Vector3d p = new Vector3d(rnd.NextDouble() * 4 - 2, rnd.NextDouble() * 4 - 2, rnd.NextDouble() * 4 - 2);
                double s = 0.05 + 0.5 * rnd.NextDouble();
                baseTris[i] = new Triangle3d(p, p + new Vector3d(s, 0.2 * s, 0), p + new Vector3d(0.1 * s, s * 0.8, s * 0.6));
            }
            var baseQueryCorners = new Vector3d[] {
                new Vector3d(-0.5, -0.5, -0.5),
                new Vector3d(0.7, 0.7, 0.7),
            };
            var baseOrigin = new Vector3d(-4, -4, -4);
            const double baseCell = 0.25;

            static AxisAlignedBox3d TriBox(Triangle3d t)
            {
                var b = new AxisAlignedBox3d(t.V0);
                b.Contain(t.V1);
                b.Contain(t.V2);
                return b;
            }

            var baseGrid = new TriangleHashGrid(baseOrigin, baseCell);
            for (int i = 0; i < baseTris.Length; ++i)
                baseGrid.Insert(i, TriBox(baseTris[i]));
            var baseRes = new List<int>();
            baseGrid.Query(new AxisAlignedBox3d(baseQueryCorners[0], baseQueryCorners[1]), tid => baseRes.Add(tid));
            Assert.NotEmpty(baseRes);

            foreach (Similarity sim in Similarity.All()) {
                var boxes = new AxisAlignedBox3d[baseTris.Length];
                for (int i = 0; i < baseTris.Length; ++i) {
                    var tt = new Triangle3d(sim.Apply(baseTris[i].V0), sim.Apply(baseTris[i].V1), sim.Apply(baseTris[i].V2));
                    boxes[i] = TriBox(tt);
                }
                var qBox = new AxisAlignedBox3d(sim.Apply(baseQueryCorners[0]));
                qBox.Contain(sim.Apply(baseQueryCorners[1]));

                var g = new TriangleHashGrid(sim.Apply(baseOrigin), sim.ApplyLength(baseCell));
                for (int i = 0; i < boxes.Length; ++i)
                    g.Insert(i, boxes[i]);
                var res = new List<int>();
                g.Query(qBox, tid => res.Add(tid));

                // Every frame must exactly match the brute-force closed-box intersection set
                var brute = new HashSet<int>();
                for (int i = 0; i < boxes.Length; ++i)
                    if (boxes[i].Intersects(qBox))
                        brute.Add(i);
                Assert.Equal(brute.Count, res.Count);
                Assert.True(brute.SetEquals(res), $"Frame {sim.Name} mismatch");

                // Pure 2^k scales must preserve the exact result sequence bit for bit
                if (sim.IsExact)
                    Assert.Equal(baseRes, res);
            }
        }

        static AxisAlignedBox3d UnitCellBox(int i)
        {
            var c = new Vector3d(i + 0.25, 0.25, 0.25);
            return new AxisAlignedBox3d(c, c + new Vector3d(0.5, 0.5, 0.5));
        }

        [Fact]
        public void Query_OverExactlyAsManyCellsAsAreOccupied_GoesThroughItsOwnCells()
        {
            // 3 occupied cells, filled in the order 2, 0, 1; the query overlaps exactly 3 cells: their order counts, not the order of filling
            var g = new TriangleHashGrid(Vector3d.Zero, 1);
            g.Insert(2, UnitCellBox(2)); g.Insert(0, UnitCellBox(0)); g.Insert(1, UnitCellBox(1));
            var got = new List<int>(); var buf = new TriangleHashGrid.QueryBuffer();
            var q = new AxisAlignedBox3d(new Vector3d(0.1, 0.1, 0.1), new Vector3d(2.9, 0.9, 0.9));
            g.Query(q, got.Add); g.QueryReadOnly(q, buf);
            Assert.Equal(new[] { 0, 1, 2 }, got); Assert.Equal(got, buf.Results);
        }

        [Fact]
        public void Query_WhenTheStampRunsOut_StillReturnsEveryTriangle()
        {
            var g = new TriangleHashGrid(Vector3d.Zero, 1);
            g.Insert(0, UnitCellBox(0));
            int n = 0; g.Query(UnitCellBox(0), t => n++);      // (triangle 0 was seen by query 1)
            typeof(TriangleHashGrid).GetField("stamp", BindingFlags.Instance | BindingFlags.NonPublic).SetValue(g, int.MaxValue - 1);
            g.Query(UnitCellBox(0), t => n++);                 // (the stamp starts again at 1)
            g.Query(UnitCellBox(0), t => n++);
            Assert.Equal(3, n);
        }

        [Fact]
        public void CellThatGoesBetweenOneAndManyTriangles_ReusesItsChunks()
        {
            var g = new TriangleHashGrid(Vector3d.Zero, 1);
            void Churn(int rounds) { for (int k = 0; k < rounds; ++k) { for (int t = 0; t < 20; ++t) g.Insert(t, UnitCellBox(0)); for (int t = 0; t < 20; ++t) g.Remove(t); } }
            Churn(10);
            long a = GC.GetAllocatedBytesForCurrentThread(); Churn(2000); a = GC.GetAllocatedBytesForCurrentThread() - a;
            Assert.Equal(0, a);
        }

        static AxisAlignedBox3d MakeRandomBox(Random rnd, Vector3d origin, int step)
        {
            int kind = rnd.Next(100);
            if (kind == 0)
                return new AxisAlignedBox3d(new Vector3d(double.NaN, 0, 0), new Vector3d(1, 1, 1));
            if (kind == 1)
                return new AxisAlignedBox3d(new Vector3d(0, double.PositiveInfinity, 0), new Vector3d(1, 1, 1));
            if (kind == 2)
                return AxisAlignedBox3d.Empty; // finite unplaced (inverted)
            if (kind == 3)
                return new AxisAlignedBox3d(-1e20, -1e20, -1e20, 1e20, 1e20, 1e20); // finite unplaced (huge)
            if (kind == 4) {
                // Far from origin (coarser level)
                Vector3d p = origin + new Vector3d(1e6 + rnd.NextDouble() * 50, -1e6 + rnd.NextDouble() * 50, 5e5);
                return new AxisAlignedBox3d(p, p + new Vector3d(0.5, 0.5, 0.5));
            }
            if (kind < 9) {
                // Very large box (coarser levels)
                Vector3d p = origin + new Vector3d(rnd.NextDouble() * 20, rnd.NextDouble() * 20, rnd.NextDouble() * 20);
                double s = 2.0 + 30.0 * rnd.NextDouble();
                return new AxisAlignedBox3d(p, p + new Vector3d(s, s * 0.6, s * 0.9));
            }
            if (kind < 12) {
                // Degenerate point box (zero volume)
                Vector3d p = origin + new Vector3d(rnd.NextDouble() * 4, rnd.NextDouble() * 4, rnd.NextDouble() * 4);
                return new AxisAlignedBox3d(p.x, p.y, p.z, p.x, p.y, p.z);
            }
            if (kind < 16) {
                // Flat axis-aligned box
                Vector3d p = origin + new Vector3d(rnd.NextDouble() * 10, rnd.NextDouble() * 10, 0.5);
                return new AxisAlignedBox3d(p, p + new Vector3d(0.3 * rnd.NextDouble(), 0.3 * rnd.NextDouble(), 0.0));
            }
            // Regular small/medium box (dense enough to create multi-chunk cells)
            Vector3d q = origin + new Vector3d(rnd.NextDouble() * 4, rnd.NextDouble() * 4, rnd.NextDouble() * 4);
            double sz = Math.Pow(10, -3 + 2.5 * rnd.NextDouble());
            return new AxisAlignedBox3d(q, q + new Vector3d(sz, sz, sz));
        }

        static AxisAlignedBox3d MakeRandomQueryBox(Random rnd, Vector3d origin, int step)
        {
            int kind = rnd.Next(20);
            if (kind == 0) {
                // Wide query that triggers fallback scan
                return new AxisAlignedBox3d(origin + new Vector3d(-20, -20, -20), origin + new Vector3d(40, 40, 40));
            }
            if (kind == 1) {
                // Query around far-from-origin cluster
                return new AxisAlignedBox3d(origin + new Vector3d(1e6 - 5, -1e6 - 5, 5e5 - 5), origin + new Vector3d(1e6 + 55, -1e6 + 55, 5e5 + 5));
            }
            Vector3d p = origin + new Vector3d(rnd.NextDouble() * 5, rnd.NextDouble() * 5, rnd.NextDouble() * 5);
            double sz = Math.Pow(10, -2 + 2.5 * rnd.NextDouble());
            return new AxisAlignedBox3d(p, p + new Vector3d(sz, sz, sz));
        }
    }
}
