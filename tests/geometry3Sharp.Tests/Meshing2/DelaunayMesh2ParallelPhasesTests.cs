using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Determinism, bit-identity (serial vs parallel across thread counts and OrderAdversary schedules),
    /// threshold boundary, earliest-error ordering, block-border equal-run, largeQueue multi-level MSD split,
    /// depth-8 recursion, corrupted-topology/hull/Delaunay rejection, reuse, concurrency, mid-run cancellation,
    /// and Similarity.All2D() + extreme 2^k tests for Option A parallel non-Build phases of
    /// <see cref="DelaunayMesh2"/> and <see cref="DelaunayKernel2"/> (#2220).
    /// </summary>
    public class DelaunayMesh2ParallelPhasesTests
    {
        static Vector2d[] MakePoints(string kind, int n)
        {
            var p = new Vector2d[n];
            ulong s = 0x2545F4914F6CDD1DUL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            switch (kind) {
                case "uniform":
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(Next(), Next());
                    break;
                case "utm":
                    for (int i = 0; i < n; ++i)
                        p[i] = new Vector2d(500000 + Math.Floor(Next() * 100000) / 100, 5700000 + Math.Floor(Next() * 100000) / 100);
                    break;
                case "grid": {
                    int side = (int)Math.Ceiling(Math.Sqrt(n));
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(i % side, i / side);
                    break;
                }
                case "clustered":
                    for (int i = 0; i < n; ++i) {
                        if (i % 100 < 50) p[i] = new Vector2d(Next(), Next());
                        else { double cx = (i / 100 % 17) / 17.0, cy = (i / 100 % 13) / 13.0; p[i] = new Vector2d(cx + Next() * 1e-6, cy + Next() * 1e-6); }
                    }
                    break;
                case "duplicates":
                    for (int i = 0; i < n; ++i) {
                        double x = (i % 37) == 0 ? -0.0 : (i % 37);
                        double y = (i % 29) == 0 ? -0.0 : ((i * 7) % 29);
                        p[i] = new Vector2d(x, y);
                    }
                    break;
                case "collinear":
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(i % 200, 2.0 * (i % 200));
                    break;
                default:
                    throw new ArgumentException(kind);
            }
            return p;
        }

        static void AssertBitIdentical(Triangulation2Result expected, Triangulation2Result actual, string context)
        {
            Assert.True(expected.Status == actual.Status, $"{context}: status {expected.Status} != {actual.Status}");
            Assert.True(expected.FailureKind == actual.FailureKind, $"{context}: failure kind {expected.FailureKind} != {actual.FailureKind}");
            Assert.Equal(expected.FailureDetail, actual.FailureDetail);
            if (expected.Mesh == null) {
                Assert.Null(actual.Mesh);
                return;
            }
            Assert.NotNull(actual.Mesh);
            var em = expected.Mesh;
            var am = actual.Mesh;
            Assert.Equal(em.Vertices.Count, am.Vertices.Count);
            for (int i = 0; i < em.Vertices.Count; ++i) {
                Assert.True(
                    BitConverter.DoubleToInt64Bits(em.Vertices[i].x) == BitConverter.DoubleToInt64Bits(am.Vertices[i].x) &&
                    BitConverter.DoubleToInt64Bits(em.Vertices[i].y) == BitConverter.DoubleToInt64Bits(am.Vertices[i].y),
                    $"{context}: vertex[{i}] bit mismatch");
            }
            Assert.Equal(em.InputToVertex.Count, am.InputToVertex.Count);
            for (int i = 0; i < em.InputToVertex.Count; ++i)
                Assert.True(em.InputToVertex[i] == am.InputToVertex[i], $"{context}: InputToVertex[{i}] mismatch");
            Assert.Equal(em.TriangleCount, am.TriangleCount);
            for (int i = 0; i < em.TriangleCount; ++i) {
                Assert.True(em.Triangles[i] == am.Triangles[i], $"{context}: Triangles[{i}] mismatch ({em.Triangles[i]} vs {am.Triangles[i]})");
                Assert.True(em.Neighbours[i] == am.Neighbours[i], $"{context}: Neighbours[{i}] mismatch ({em.Neighbours[i]} vs {am.Neighbours[i]})");
            }
        }

        sealed class ReadOnlyListWrapper<T> : IReadOnlyList<T>
        {
            readonly T[] items;
            public ReadOnlyListWrapper(T[] items) { this.items = items; }
            public T this[int index] => items[index];
            public int Count => items.Length;
            public IEnumerator<T> GetEnumerator() => ((IEnumerable<T>)items).GetEnumerator();
            IEnumerator IEnumerable.GetEnumerator() => items.GetEnumerator();
        }

        sealed class CancellingReadOnlyList : IReadOnlyList<Vector2d>
        {
            readonly Vector2d[] items;
            readonly CancellationTokenSource cts;
            readonly int cancelAt;
            public CancellingReadOnlyList(Vector2d[] items, CancellationTokenSource cts, int cancelAt)
            {
                this.items = items; this.cts = cts; this.cancelAt = cancelAt;
            }
            public Vector2d this[int index]
            {
                get {
                    if (index == cancelAt) cts.Cancel();
                    return items[index];
                }
            }
            public int Count => items.Length;
            public IEnumerator<Vector2d> GetEnumerator() => ((IEnumerable<Vector2d>)items).GetEnumerator();
            IEnumerator IEnumerable.GetEnumerator() => items.GetEnumerator();
        }

        [Fact]
        public void DefaultParallelMinPoints_IsPinned_AndSwitchesCleanlyAtBoundary()
        {
            Assert.Equal(16384, DelaunayMesh2.DefaultParallelMinPoints);

            var belowPts = MakePoints("uniform", DelaunayMesh2.DefaultParallelMinPoints - 1);
            var atPts = MakePoints("uniform", DelaunayMesh2.DefaultParallelMinPoints);

            var mBelow = new DelaunayMesh2 { MaxThreads = 2 };
            var rBelow = mBelow.Compute(belowPts);
            Assert.False(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread);
            Assert.Equal(Triangulation2Status.Success, rBelow.Status);
            Assert.True(rBelow.Mesh.IsValid(out string whyBelow), whyBelow);

            var mAtPar = new DelaunayMesh2 { MaxThreads = 2 };
            var rAtPar = mAtPar.Compute(atPts);
            Assert.True(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread);
            Assert.Equal(Triangulation2Status.Success, rAtPar.Status);
            Assert.True(rAtPar.Mesh.IsValid(out string whyAt), whyAt);

            // ArgumentNullException resets the ThreadStatic diagnostic flag before throwing
            Assert.Throws<ArgumentNullException>(() => mAtPar.Compute(null));
            Assert.False(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread);

            var mAtSer = new DelaunayMesh2 { MaxThreads = 1 };
            var rAtSer = mAtSer.Compute(atPts);
            Assert.False(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread);
            AssertBitIdentical(rAtSer, rAtPar, "boundary-16384");
        }

        [Theory]
        [InlineData("uniform", 20000)]
        [InlineData("utm", 20000)]
        [InlineData("grid", 20000)]
        [InlineData("clustered", 20000)]
        [InlineData("duplicates", 20000)]
        [InlineData("collinear", 20000)]
        public void ParallelEqualsSerial_BitForBit_AcrossThreadCountsAndContainerTypes(string kind, int n)
        {
            var pts = MakePoints(kind, n);
            var serial = new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts);
            Assert.Equal(kind == "collinear" ? Triangulation2Status.Empty : Triangulation2Status.Success, serial.Status);
            Assert.True(serial.Mesh.IsValid(out string why), why);

            foreach (int threads in new[] { 0, 2, 4, 8 }) {
                var m = new DelaunayMesh2 { MaxThreads = threads };
                var par = m.Compute(pts);
                if (threads > 1 || Environment.ProcessorCount > 1)
                    Assert.True(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread, $"expected parallel for threads={threads}");
                AssertBitIdentical(serial, par, $"{kind}-t{threads}");
            }

            // Also verify List<Vector2d> (parallel copy) and custom IReadOnlyList<Vector2d> (serial copy, parallel rest)
            var listPar = new DelaunayMesh2 { MaxThreads = 2 }.Compute(new List<Vector2d>(pts));
            AssertBitIdentical(serial, listPar, $"{kind}-List");
            var wrapPar = new DelaunayMesh2 { MaxThreads = 2 }.Compute(new ReadOnlyListWrapper<Vector2d>(pts));
            AssertBitIdentical(serial, wrapPar, $"{kind}-CustomIReadOnlyList");
        }

        [Theory]
        [InlineData("uniform")]
        [InlineData("utm")]
        [InlineData("grid")]
        [InlineData("clustered")]
        [InlineData("duplicates")]
        public void OrderAdversary_AllSchedulesAndSmallBlocks_BitIdenticalToSerial(string kind)
        {
            // 512 points with ForceBlocksForTests in {64, 2}: 8-element blocks straddle dozens of borders and blocks=2 pins Pass 1.5
            var pts = MakePoints(kind, 512);
            var serial = new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts);
            Assert.Equal(Triangulation2Status.Success, serial.Status);
            Assert.True(serial.Mesh.IsValid(out string why), why);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int blocks in new[] { 64, 2 }) {
                    foreach (int seed in new[] { 0, -1, 1, 2, 3, 42 }) {
                        gParallel.SerialOrderOnThisThread = seed;
                        var m = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = blocks };
                        var adv = m.Compute(pts);
                        Assert.True(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread);
                        AssertBitIdentical(serial, adv, $"{kind}-blocks={blocks}-orderSeed={seed}");
                    }
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        [Fact]
        public void ParallelGridRanks_EqualKeyRunsStraddlingBlockBorders_MatchSerial()
        {
            // Specifically stress LowerBound across small blocks (size 4) with long equal-key runs, -0.0, all-equal axis,
            // and 1-ulp differences straddling block borders (REVIEW_CHECKLIST class 9).
            int n = 512;
            var cases = new List<(string name, Vector2d[] pts)> {
                ("three-x-two-y", Enumerable.Range(0, n).Select(i => new Vector2d(
                    i % 3 == 0 ? -0.0 : (i % 3 == 1 ? 0.0 : 1.0),
                    i % 2 == 0 ? 5.0 : 10.0)).ToArray()),
                ("all-same-x", Enumerable.Range(0, n).Select(i => new Vector2d(42.0, i * 0.25)).ToArray()),
                ("all-same-y", Enumerable.Range(0, n).Select(i => new Vector2d(i * 0.25, -0.0)).ToArray()),
                ("skewed-zero-plus-ints", Enumerable.Range(0, n).Select(i => new Vector2d(
                    i == 0 ? 0.0 : (double)(1 + (i % 250)),
                    i == 1 ? 0.0 : (double)(1 + ((i * 13) % 250)))).ToArray()),
                ("lsb-1bit-diffs", Enumerable.Range(0, n).Select(i => new Vector2d(
                    BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + (i % 16)),
                    BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(-1.0) + (i % 17)))).ToArray()),
            };

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (var (name, pts) in cases) {
                    int[] expected = DelaunayKernel2.InsertionOrder(pts);

                    gParallel.SerialOnThisThread = false;
                    using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 128)) {
                        int[] got = DelaunayKernel2.InsertionOrderParallel(pts, runner);
                        Assert.True(expected.SequenceEqual(got), $"{name}: WorkerTeam InsertionOrder mismatch");
                    }

                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = -1;
                    using (var runner = new DelaunayKernel2.ParallelRunner(0, forceBlocks: 128)) {
                        int[] gotRev = DelaunayKernel2.InsertionOrderParallel(pts, runner);
                        Assert.True(expected.SequenceEqual(gotRev), $"{name}: reversed OrderAdversary InsertionOrder mismatch");
                    }

                    gParallel.SerialOnThisThread = false;
                    var serMesh = new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts);
                    var parMesh = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 128 }.Compute(pts);
                    AssertBitIdentical(serMesh, parMesh, name);
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        [Fact]
        public void ParallelInsertionOrder_LargeQueueMultiLevelSplits_MatchSerial()
        {
            // Exercise largeQueue (>= 32,768 bucket threshold) in both GridRanksMsdParallel and InsertionOrderFromRanksParallel:
            // 1) skewed 0.0 + ints 1..999 (39,999 items in one top byte 0xC0 -> multi-level srcIsA toggling),
            // 2) 1 outlier at 0.0 + 39,999 identical 1.0 (triggers sDiff == 0 with !srcIsA copy-back inside largeQueue),
            // 3) 1 outlier at 0.0 + 39,999 points within 64 ULPs of 1.0 (triggers sShift == 0 copy-back inside largeQueue),
            // 4) 70,000 uniform points (final BRIO round ~35,000 >= 32,768 -> enters InsertionOrderFromRanksParallel largeQueue).
            int n40 = 40000;
            long oneBits = BitConverter.DoubleToInt64Bits(1.0);
            var cases = new List<(string name, Vector2d[] pts)> {
                ("skewed-grid-40k", Enumerable.Range(0, n40).Select(i =>
                    new Vector2d(i == 0 ? 0.0 : (double)(1 + (i % 999)), i == 1 ? 0.0 : (double)(1 + (i / 200)))).ToArray()),
                ("outlier-plus-equal-40k", Enumerable.Range(0, n40).Select(i =>
                    new Vector2d(i == 0 ? 0.0 : 1.0, i == 0 ? 0.0 : 2.0)).ToArray()),
                ("outlier-plus-ulps-40k", Enumerable.Range(0, n40).Select(i =>
                    new Vector2d(
                        i == 0 ? 0.0 : BitConverter.Int64BitsToDouble(oneBits + (i & 63)),
                        i == 0 ? 0.0 : BitConverter.Int64BitsToDouble(oneBits + ((i >> 6) & 63)))).ToArray()),
                ("brio-large-round-70k", MakePoints("uniform", 70000)),
            };

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (var (name, pts) in cases) {
                    int[] expected = DelaunayKernel2.InsertionOrder(pts);

                    gParallel.SerialOnThisThread = false;
                    using (var runner = new DelaunayKernel2.ParallelRunner(4)) {
                        int[] got = DelaunayKernel2.InsertionOrderParallel(pts, runner);
                        Assert.True(expected.SequenceEqual(got), $"{name}: WorkerTeam largeQueue mismatch");
                    }

                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = -1;
                    using (var runner = new DelaunayKernel2.ParallelRunner(0)) {
                        int[] gotRev = DelaunayKernel2.InsertionOrderParallel(pts, runner);
                        Assert.True(expected.SequenceEqual(gotRev), $"{name}: reversed OrderAdversary largeQueue mismatch");
                    }
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        [Fact]
        public void MsdInsertionOrder_MatchesSmallReference_AndSurvivesWorstCase8LevelRecursion()
        {
            // Directly exercise worst-case depth-8 recursion in MsdSortUlong: levels 1-7 consume bits 63..8
            // (top bits 63, 55, 47, 39, 31, 23, 15), leaving the deepest bucket (> 48 cutoff) with topBit <= 7
            // (0..63 gives topBit = 5), which reaches depth 8 and requires MsdCountBufLength == 9 * 256.
            Assert.Equal(9 * 256, DelaunayKernel2.MsdCountBufLength);
            var keys = new List<ulong>();
            ulong prefix = 0UL;
            for (int lvl = 0; lvl < 7; ++lvl) {
                int topBit = 63 - 8 * lvl;
                keys.Add(prefix | (1UL << topBit));
            }
            for (int v = 63; v >= 0; --v) keys.Add(prefix | (uint)v);
            var a = keys.ToArray();
            var b = new ulong[a.Length];
            var expectedSorted = (ulong[])a.Clone();
            Array.Sort(expectedSorted);
            var countBuf = new int[DelaunayKernel2.MsdCountBufLength];
            var offsetBuf = new int[256];
            DelaunayKernel2.MsdSortUlong(a, b, 0, a.Length, 63, true, 1, countBuf, offsetBuf);
            Assert.Equal(expectedSorted, a);
            bool depth8Used = false;
            for (int i = 8 * 256; i < DelaunayKernel2.MsdCountBufLength; ++i) if (countBuf[i] > 0) { depth8Used = true; break; }
            Assert.True(depth8Used, "expected MsdSortUlong to reach recursion depth 8");

            // Compare Commit 1 MSD InsertionOrderRadix and Commit 2 InsertionOrderParallel directly against
            // InsertionOrderSmall on small edge sizes and non-uniform distributions (GX O3).
            foreach (int sz in new[] { 0, 1, 2, 17, 127, 128, 129, 1000 }) {
                var sp = MakePoints("uniform", sz);
                var sx = sp.Select(p => p.x).ToArray();
                var sy = sp.Select(p => p.y).ToArray();
                int[] refOrd = sz <= 1 ? DelaunayKernel2.InsertionOrder(sx, sy) : DelaunayKernel2.InsertionOrderSmall(sx, sy);
                int[] radOrd = DelaunayKernel2.InsertionOrderRadix(sx, sy);
                Assert.Equal(refOrd, radOrd);
                Assert.Equal(refOrd, DelaunayKernel2.InsertionOrder(sp));
                using (var runner = new DelaunayKernel2.ParallelRunner(2, forceBlocks: 8)) {
                    int[] parOrd = DelaunayKernel2.InsertionOrderParallel(sp, runner);
                    Assert.Equal(refOrd, parOrd);
                }
            }

            long oneBits = BitConverter.DoubleToInt64Bits(1.0);
            long negThreeBits = BitConverter.DoubleToInt64Bits(-3.0);
            foreach (int sz in new[] { 128, 129, 1000 }) {
                var nonUniform = new List<(string name, Vector2d[] pts)> {
                    ("dup-negzero", MakePoints("duplicates", sz)),
                    ("grid-100wide", Enumerable.Range(0, sz).Select(i => new Vector2d(i % 100, i / 100)).ToArray()),
                    ("all-equal", Enumerable.Repeat(new Vector2d(-0.0, 7.5), sz).ToArray()),
                    ("mixed-exp-subnormal-ulps", Enumerable.Range(0, sz).Select(i => {
                        switch (i % 5) {
                            case 0: return new Vector2d(BitConverter.Int64BitsToDouble(oneBits + (i % 300)), BitConverter.Int64BitsToDouble(negThreeBits + (i % 300)));
                            case 1: return new Vector2d(Math.Pow(2.0, 230) * ((i % 7) - 3), Math.Pow(2.0, -230) * ((i % 11) - 5));
                            case 2: return new Vector2d(Math.Pow(2.0, -1060) * (i % 64), -Math.Pow(2.0, -1060) * ((i * 3) % 64));
                            case 3: return new Vector2d(-0.0, 0.0);
                            default: return new Vector2d(-Math.Pow(2.0, 230) * (i % 13), Math.Pow(2.0, 230) * ((i * 5) % 13));
                        }
                    }).ToArray()),
                };
                foreach (var (name, pts) in nonUniform) {
                    var sx = pts.Select(p => p.x).ToArray();
                    var sy = pts.Select(p => p.y).ToArray();
                    int[] smallOrd = DelaunayKernel2.InsertionOrderSmall(sx, sy);
                    Assert.True(smallOrd.SequenceEqual(DelaunayKernel2.InsertionOrderRadix(sx, sy)), $"{name}({sz}): Radix(x,y) mismatch");
                    Assert.True(smallOrd.SequenceEqual(DelaunayKernel2.InsertionOrder(pts)), $"{name}({sz}): Order(pts) mismatch");
                    using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                        Assert.True(smallOrd.SequenceEqual(DelaunayKernel2.InsertionOrderParallel(pts, runner)), $"{name}({sz}): Parallel mismatch");
                    }
                }
            }
        }

        [Fact]
        public void ParallelCopyAndValidate_ReportsEarliestInvalidCoordinateDeterministically()
        {
            var pts = MakePoints("uniform", 512);
            // Corrupt three different blocks: earliest is index 73
            pts[73] = new Vector2d(double.NaN, 0.0);
            pts[241] = new Vector2d(0.0, double.PositiveInfinity);
            pts[480] = new Vector2d(2e70, 0.0);

            var serEx = Assert.Throws<ArgumentException>(() => new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts));
            Assert.Contains("points[73]", serEx.Message);

            foreach (int threads in new[] { 2, 4, 8 }) {
                var parEx = Assert.Throws<ArgumentException>(() =>
                    new DelaunayMesh2 { MaxThreads = threads, ParallelMinPoints = 1, ForceBlocksForTests = 32 }.Compute(pts));
                Assert.Equal(serEx.Message, parEx.Message);

                var listEx = Assert.Throws<ArgumentException>(() =>
                    new DelaunayMesh2 { MaxThreads = threads, ParallelMinPoints = 1, ForceBlocksForTests = 32 }.Compute(new List<Vector2d>(pts)));
                Assert.Equal(serEx.Message, listEx.Message);
            }

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { -1, 1, 2, 3 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var advEx = Assert.Throws<ArgumentException>(() =>
                        new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 32 }.Compute(pts));
                    Assert.Equal(serEx.Message, advEx.Message);
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }

            // Same-block earliest invalid coordinate (kills mutant MG where a block records its last bad point instead of first):
            // 70,000 uniform points with NaN x at 40013 and +Inf y at 40020 (both inside the same block).
            var ptsSameBlock = MakePoints("uniform", 70000);
            ptsSameBlock[40013] = new Vector2d(double.NaN, ptsSameBlock[40013].y);
            ptsSameBlock[40020] = new Vector2d(ptsSameBlock[40020].x, double.PositiveInfinity);
            var sbSerEx = Assert.Throws<ArgumentException>(() => new DelaunayMesh2 { MaxThreads = 1 }.Compute(ptsSameBlock));
            Assert.Contains("points[40013]", sbSerEx.Message);
            foreach (int forceBlocks in new[] { 0, 1, 8 }) {
                var sbArrEx = Assert.Throws<ArgumentException>(() =>
                    new DelaunayMesh2 { MaxThreads = 4, ForceBlocksForTests = forceBlocks }.Compute(ptsSameBlock));
                Assert.Equal(sbSerEx.Message, sbArrEx.Message);
                var sbListEx = Assert.Throws<ArgumentException>(() =>
                    new DelaunayMesh2 { MaxThreads = 4, ForceBlocksForTests = forceBlocks }.Compute(new List<Vector2d>(ptsSameBlock)));
                Assert.Equal(sbSerEx.Message, sbListEx.Message);
            }
        }

        [Fact]
        public void ParallelVerifyScan_ReportsExactEarliestFailure_AndHandlesAllCorruptionKinds()
        {
            var pts = MakePoints("uniform", 400);

            DelaunayKernel2 BuildFresh()
            {
                int[] order = DelaunayKernel2.InsertionOrder(pts);
                var xs = order.Select(i => pts[i].x).ToArray();
                var ys = order.Select(i => pts[i].y).ToArray();
                var k = new DelaunayKernel2(xs, ys, order);
                Assert.True(k.Build(CancellationToken.None));
                return k;
            }

            // Find two real triangles in distinct blocks (early slot vs late slot)
            var probe = BuildFresh();
            int earlyReal = Enumerable.Range(0, probe.TriangleSlots / 4).First(t => !probe.IsGhost(t));
            int lateReal = Enumerable.Range(3 * probe.TriangleSlots / 4, probe.TriangleSlots - 3 * probe.TriangleSlots / 4).First(t => !probe.IsGhost(t));

            void CorruptBothOrientations(DelaunayKernel2 k)
            {
                int tmp = k.V[3 * earlyReal]; k.V[3 * earlyReal] = k.V[3 * earlyReal + 1]; k.V[3 * earlyReal + 1] = tmp;
                tmp = k.V[3 * lateReal]; k.V[3 * lateReal] = k.V[3 * lateReal + 1]; k.V[3 * lateReal + 1] = tmp;
            }

            var kSer = BuildFresh();
            CorruptBothOrientations(kSer);
            Assert.Equal(-1, kSer.CanonicalizeTies(out string serFail));
            Assert.Contains("triangle " + earlyReal, serFail);
            int serVert = kSer.FailureVertex;

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                // 1) Orientation failure: earliest slot wins across real threads & reversed OrderAdversary
                using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                    var kPar = BuildFresh();
                    CorruptBothOrientations(kPar);
                    Assert.Equal(-1, kPar.CanonicalizeTies(runner, out string parFail));
                    Assert.Equal(serFail, parFail);
                    Assert.Equal(serVert, kPar.FailureVertex);
                }

                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                using (var runner = new DelaunayKernel2.ParallelRunner(0, forceBlocks: 16)) {
                    var kAdv = BuildFresh();
                    CorruptBothOrientations(kAdv);
                    Assert.Equal(-1, kAdv.CanonicalizeTies(runner, out string advFail));
                    Assert.Equal(serFail, advFail);
                    Assert.Equal(serVert, kAdv.FailureVertex);
                }

                // 2) Twin corruption including negative / out-of-range H[e] = -1 (clean failure, no exception)
                gParallel.SerialOnThisThread = false;
                foreach (int badTwin in new[] { 3 * lateReal, -1, 3 * probe.TriangleSlots + 7 }) {
                    var kTwinSer = BuildFresh();
                    kTwinSer.H[3 * lateReal] = badTwin;
                    Assert.Equal(-1, kTwinSer.CanonicalizeTies(out string twinSerFail));
                    Assert.Contains("no matching twin", twinSerFail);

                    using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                        var kTwinPar = BuildFresh();
                        kTwinPar.H[3 * lateReal] = badTwin;
                        Assert.Equal(-1, kTwinPar.CanonicalizeTies(runner, out string twinParFail));
                        Assert.Equal(twinSerFail, twinParFail);
                        Assert.Equal(kTwinSer.FailureVertex, kTwinPar.FailureVertex);
                    }
                }

                // 3) Flipped interior edge (valid orientation + valid twins, NOT locally Delaunay -> s > 0)
                void FlipFirstConvexEdge(DelaunayKernel2 k)
                {
                    int Next(int e) => e % 3 == 2 ? e - 2 : e + 1;
                    for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                        int f = k.H[e];
                        if (k.IsGhost(e / 3) || k.IsGhost(f / 3)) continue;
                        int a = k.V[e], b = k.V[Next(e)], c = k.V[Next(Next(e))], d = k.V[Next(Next(f))];
                        Vector2d P(int v) => k.Pts[v];
                        if (ExactPredicates.Orient2d(P(c), P(d), P(a)) >= 0 || ExactPredicates.Orient2d(P(c), P(d), P(b)) <= 0) continue;
                        int t = e / 3, t2 = f / 3;
                        int hbc = k.H[Next(e)], hca = k.H[Next(Next(e))], had = k.H[Next(f)], hdb = k.H[Next(Next(f))];
                        void Link(int u, int w) { k.H[u] = w; k.H[w] = u; }
                        k.V[3 * t] = c; k.V[3 * t + 1] = a; k.V[3 * t + 2] = d;
                        k.V[3 * t2] = d; k.V[3 * t2 + 1] = b; k.V[3 * t2 + 2] = c;
                        Link(3 * t, hca); Link(3 * t + 1, had); Link(3 * t + 2, 3 * t2 + 2); Link(3 * t2, hdb); Link(3 * t2 + 1, hbc);
                        return;
                    }
                    throw new InvalidOperationException("no convex interior edge");
                }

                var kDelSer = BuildFresh();
                FlipFirstConvexEdge(kDelSer);
                Assert.Equal(-1, kDelSer.CanonicalizeTies(out string delSerFail));
                Assert.Contains("not locally Delaunay", delSerFail);

                using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                    var kDelPar = BuildFresh();
                    FlipFirstConvexEdge(kDelPar);
                    Assert.Equal(-1, kDelPar.CanonicalizeTies(runner, out string delParFail));
                    Assert.Equal(delSerFail, delParFail);
                    Assert.Equal(kDelSer.FailureVertex, kDelPar.FailureVertex);
                }

                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                using (var runner = new DelaunayKernel2.ParallelRunner(0, forceBlocks: 16)) {
                    var kDelAdv = BuildFresh();
                    FlipFirstConvexEdge(kDelAdv);
                    Assert.Equal(-1, kDelAdv.CanonicalizeTies(runner, out string delAdvFail));
                    Assert.Equal(delSerFail, delAdvFail);
                    Assert.Equal(kDelSer.FailureVertex, kDelAdv.FailureVertex);
                }

                // 3b) Multiple non-locally-Delaunay edges inside a single block (kills mutant MX where VerifyScan
                //     continues after recording "not locally Delaunay" instead of returning immediately).
                gParallel.SerialOnThisThread = false;
                var rng3 = new Random(3);
                var pts400 = Enumerable.Range(0, 400).Select(_ => new Vector2d(rng3.NextDouble(), rng3.NextDouble())).ToArray();
                DelaunayKernel2 BuildMoved400()
                {
                    int[] ord = DelaunayKernel2.InsertionOrder(pts400);
                    var xs = ord.Select(i => pts400[i].x).ToArray();
                    var ys = ord.Select(i => pts400[i].y).ToArray();
                    var k = new DelaunayKernel2(xs, ys, ord);
                    Assert.True(k.Build(CancellationToken.None));
                    k.Pts[200] = new Vector2d(k.Pts[200].x + 0.01, k.Pts[200].y + 0.01);
                    return k;
                }
                var kMxSer = BuildMoved400();
                Assert.Equal(-1, kMxSer.CanonicalizeTies(out string mxSerFail));
                Assert.Contains("not locally Delaunay", mxSerFail);
                using (var runner = new DelaunayKernel2.ParallelRunner(0, forceBlocks: 1)) {
                    var kMxPar = BuildMoved400();
                    Assert.Equal(-1, kMxPar.CanonicalizeTies(runner, out string mxParFail));
                    Assert.Equal(mxSerFail, mxParFail);
                    Assert.Equal(kMxSer.FailureVertex, kMxPar.FailureVertex);
                }

                // 4) Non-empty mesh with corrupted ghost-to-ghost hull link (all real triangles pass VerifyScan,
                //    then HullIsConvex rejects using the merged firstGhostAll / totalGhosts across 16 blocks).
                gParallel.SerialOnThisThread = false;
                void CorruptGhostHullLink(DelaunayKernel2 k)
                {
                    int g = Enumerable.Range(0, k.TriangleSlots).First(t => k.IsGhost(t));
                    int b0 = 3 * g;
                    int infIdx = k.V[b0] == k.Infinite ? 0 : k.V[b0 + 1] == k.Infinite ? 1 : 2;
                    int bToInf = b0 + (infIdx + 2) % 3;
                    k.H[bToInf] = bToInf; // self-loop breaks hull cycle without affecting any real triangle's twin
                }

                var kHullSer = BuildFresh();
                CorruptGhostHullLink(kHullSer);
                Assert.Equal(-1, kHullSer.CanonicalizeTies(out string hullSerFail));
                Assert.Contains("hull", hullSerFail);

                using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                    var kHullPar = BuildFresh();
                    CorruptGhostHullLink(kHullPar);
                    Assert.Equal(-1, kHullPar.CanonicalizeTies(runner, out string hullParFail));
                    Assert.Equal(hullSerFail, hullParFail);
                    Assert.Equal(kHullSer.FailureVertex, kHullPar.FailureVertex);
                }

                // 5) 0-slot kernel returns identical "no hull" failure
                var emptyK = new DelaunayKernel2(new double[0], new double[0], new int[0]);
                Assert.Equal(-1, emptyK.CanonicalizeTies(out string emptySerFail));
                using (var runner = new DelaunayKernel2.ParallelRunner(2, forceBlocks: 4)) {
                    Assert.Equal(-1, emptyK.CanonicalizeTies(runner, out string emptyParFail));
                    Assert.Equal(emptySerFail, emptyParFail);
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        [Fact]
        public void VerifyScan_FusedFirstGhostSeed_MatchesSerialAndKillsLastGhostMutants()
        {
            // Pin the first-ghost seed fused into both serial (MS) and parallel (MH) VerifyScan:
            // moving two convex-hull vertices inward along their chord normal by 1.001x their distance to their neighbours' chord
            // creates two non-convex hull vertices while keeping interior triangles valid; the reported vertex depends on
            // starting HullIsConvex at the first ghost slot (not the last ghost slot).
            var rng = new Random(3);
            var pts = Enumerable.Range(0, 2000).Select(_ => new Vector2d(rng.NextDouble(), rng.NextDouble())).ToArray();
            int[] ord = DelaunayKernel2.InsertionOrder(pts);
            var xs = ord.Select(i => pts[i].x).ToArray();
            var ys = ord.Select(i => pts[i].y).ToArray();

            var k = new DelaunayKernel2((double[])xs.Clone(), (double[])ys.Clone(), ord);
            Assert.True(k.Build(CancellationToken.None));

            // Collect hull vertices along the hull cycle from firstGhost, recording lastGhost's position in that cycle.
            int firstGhost = Enumerable.Range(0, k.TriangleSlots).First(t => k.IsGhost(t));
            int lastGhost = Enumerable.Range(0, k.TriangleSlots).Last(t => k.IsGhost(t));
            var hullVerts = new List<int>();
            int hiLast = -1;
            int cur = firstGhost;
            do {
                if (cur == lastGhost) hiLast = hullVerts.Count;
                int b0 = 3 * cur;
                int infIdx = k.V[b0] == k.Infinite ? 0 : k.V[b0 + 1] == k.Infinite ? 1 : 2;
                hullVerts.Add(k.V[b0 + (infIdx + 2) % 3]);
                cur = k.H[b0 + (infIdx + 2) % 3] / 3;
            } while (cur != firstGhost);
            Assert.True(hiLast > 0, "Expected lastGhost to differ from firstGhost along the hull cycle.");

            // Keep hull vertices whose inward 1.001x-chord dent leaves all interior triangles CCW and locally Delaunay
            // (so VerifyScan reaches HullIsConvex and returns -1 without modifying V/H).
            int m = hullVerts.Count;
            var dentable = new List<(int hi, int v, double nx, double ny)>();
            for (int hi = 0; hi < m; ++hi) {
                int va = hullVerts[(hi + m - 1) % m];
                int vb = hullVerts[hi];
                int vc = hullVerts[(hi + 1) % m];
                double ax = xs[va], ay = ys[va], bx = xs[vb], by = ys[vb], cx = xs[vc], cy = ys[vc];
                double dx = cx - ax, dy = cy - ay;
                double len2 = dx * dx + dy * dy;
                double t = ((bx - ax) * dx + (by - ay) * dy) / len2;
                double fx = ax + t * dx, fy = ay + t * dy;
                double nx = bx + 1.001 * (fx - bx), ny = by + 1.001 * (fy - by);
                k.Pts[vb] = new Vector2d(nx, ny);
                try {
                    if (k.CanonicalizeTies(out string f) == -1 && f == "hull is not convex at vertex " + vb)
                        dentable.Add((hi, vb, nx, ny));
                } finally {
                    k.Pts[vb] = new Vector2d(bx, by);
                }
            }
            Assert.True(dentable.Count >= 3, "Expected at least 3 dentable hull vertices, found " + dentable.Count);

            // Reuse one ParallelRunner per forceBlocks value (1 pins MH-within-block; 2, 3, 16 pin MH-across-blocks).
            var blockCounts = new[] { 1, 2, 3, 16 };
            var runners = blockCounts.Select(fb => new DelaunayKernel2.ParallelRunner(4, forceBlocks: fb)).ToArray();
            try {
                // Test every non-adjacent pair among the dentable hull vertices: starting HullIsConvex from firstGhost
                // must report the earlier vertex along the hull cycle from firstGhost, matching serial and killing MS
                // (serial last-ghost) and MH (parallel last-ghost within a block and across blocks).
                int testedPairs = 0, straddledLastGhost = 0;
                for (int a = 0; a < dentable.Count; ++a) {
                    for (int b = a + 1; b < dentable.Count; ++b) {
                        int diff = (dentable[b].hi - dentable[a].hi + m) % m;
                        if (diff == 1 || diff == m - 1) continue;
                        int va = dentable[a].v, vb = dentable[b].v;
                        k.Pts[va] = new Vector2d(dentable[a].nx, dentable[a].ny);
                        k.Pts[vb] = new Vector2d(dentable[b].nx, dentable[b].ny);
                        try {
                            Assert.Equal(-1, k.CanonicalizeTies(out string serFail));
                            if (!serFail.StartsWith("hull is not convex at vertex ", StringComparison.Ordinal)) continue;
                            string expected = "hull is not convex at vertex " + va;
                            Assert.Equal(expected, serFail);
                            Assert.Equal(va, k.FailureVertex);
                            for (int r = 0; r < runners.Length; ++r) {
                                Assert.Equal(-1, k.CanonicalizeTies(runners[r], out string parFail));
                                Assert.Equal(expected, parFail);
                                Assert.Equal(va, k.FailureVertex);
                            }
                            if (dentable[a].hi < hiLast && hiLast <= dentable[b].hi) ++straddledLastGhost;
                            ++testedPairs;
                        } finally {
                            k.Pts[va] = new Vector2d(xs[va], ys[va]);
                            k.Pts[vb] = new Vector2d(xs[vb], ys[vb]);
                        }
                    }
                }
                Assert.True(testedPairs >= 3, "Expected at least 3 valid hull-dent pairs, got " + testedPairs);
                Assert.True(straddledLastGhost > 0, "Expected at least one tested pair to straddle lastGhost's hull index.");
            } finally {
                foreach (var runner in runners) runner.Dispose();
            }
        }

        [Fact]
        public void ParallelTieCapBoundary_At4096And4097_MatchesSerialSlotForSlot()
        {
            // 65x65 grid = 4096 ties (at DefaultSmallTieCap); +2 pts = 4097 ties (just past cap -> dense path)
            var g65 = MakePoints("grid", 65 * 65);
            var g65Plus = new List<Vector2d>(g65) { new Vector2d(65, 0), new Vector2d(65, 1) }.ToArray();

            foreach (var (name, pts, expectSmall) in new[] { ("at-4096", g65, true), ("past-4097", g65Plus, false) }) {
                int[] order = DelaunayKernel2.InsertionOrder(pts);
                var xs = order.Select(i => pts[i].x).ToArray();
                var ys = order.Select(i => pts[i].y).ToArray();
                var kSer = new DelaunayKernel2(xs, ys, order);
                Assert.True(kSer.Build(CancellationToken.None));
                int tSer = kSer.CanonicalizeTies(out string fSer);
                Assert.Null(fSer);
                Assert.Equal(expectSmall, kSer.LastCanonicalizeUsedSmallTiePath);

                // Exercise both multi-block (forceBlocks: 32) and single-block (forceBlocks: 1, >= 2 full slabs in TieSlabList).
                foreach (int forceBlocks in new[] { 32, 1 }) {
                    var kPar = new DelaunayKernel2(xs, ys, order);
                    Assert.True(kPar.Build(CancellationToken.None));
                    using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: forceBlocks)) {
                        int tPar = kPar.CanonicalizeTies(runner, out string fPar);
                        Assert.Null(fPar);
                        Assert.Equal(tSer, tPar);
                        Assert.Equal(expectSmall, kPar.LastCanonicalizeUsedSmallTiePath);
                    }
                    Assert.Equal(kSer.TriangleSlots, kPar.TriangleSlots);
                    for (int i = 0; i < 3 * kSer.TriangleSlots; ++i) {
                        Assert.True(kSer.V[i] == kPar.V[i], $"{name} (blocks={forceBlocks}): V[{i}] mismatch");
                        Assert.True(kSer.H[i] == kPar.H[i], $"{name} (blocks={forceBlocks}): H[{i}] mismatch");
                    }
                }
            }
        }

        [Fact]
        public void Reuse_ConcurrentInstances_AndMidRunCancellation_WorkCleanlyOnParallelPath()
        {
            var a = MakePoints("uniform", 20000);
            var b = MakePoints("grid", 20000);
            var c = MakePoints("collinear", 20000);

            var reused = new DelaunayMesh2 { MaxThreads = 2 };
            var rA1 = reused.Compute(a);
            Assert.True(DelaunayMesh2.LastComputeUsedParallelPhasesOnThisThread);
            var rB = reused.Compute(b);
            var rC = reused.Compute(c);
            Assert.Throws<ArgumentException>(() => reused.Compute(new[] { new Vector2d(double.NaN, 0) }));
            var rA2 = reused.Compute(a);

            var freshA = new DelaunayMesh2 { MaxThreads = 1 }.Compute(a);
            var freshB = new DelaunayMesh2 { MaxThreads = 1 }.Compute(b);
            var freshC = new DelaunayMesh2 { MaxThreads = 1 }.Compute(c);
            AssertBitIdentical(freshA, rA1, "reuse-a1");
            AssertBitIdentical(freshA, rA2, "reuse-a2");
            AssertBitIdentical(freshB, rB, "reuse-b");
            AssertBitIdentical(freshC, rC, "reuse-c");

            // Mid-run cancellation during Copy+Val on a 500-point collinear input (< 1024 so Build alone would never check):
            // directly exercises the ThrowIfCancellationRequested() check between Copy+Val and InsertionOrderParallel.
            var smallCollinear = MakePoints("collinear", 500);
            using (var cts = new CancellationTokenSource()) {
                var cancellingList = new CancellingReadOnlyList(smallCollinear, cts, cancelAt: 100);
                var cancelMesher = new DelaunayMesh2 { MaxThreads = 2, ParallelMinPoints = 1 };
                Assert.Throws<OperationCanceledException>(() => cancelMesher.Compute(cancellingList, cts.Token));
                // Instance remains fully usable after mid-run cancellation
                var afterMidCancel = cancelMesher.Compute(a);
                AssertBitIdentical(freshA, afterMidCancel, "after-mid-cancel");
            }

            // Pre-cancelled token on 500-point input (< 1024) also throws before Build
            Assert.Throws<OperationCanceledException>(() =>
                new DelaunayMesh2 { MaxThreads = 2, ParallelMinPoints = 1 }.Compute(smallCollinear, new CancellationToken(true)));

            // Concurrent Compute() on one shared DelaunayMesh2 instance using default gParallel path
            var shared = new DelaunayMesh2();
            var outputs = new Triangulation2Result[4];
            Parallel.For(0, outputs.Length, i => outputs[i] = shared.Compute(a));
            for (int i = 0; i < outputs.Length; ++i)
                AssertBitIdentical(freshA, outputs[i], $"concurrent-{i}");
        }

        [Fact]
        public void SimilarityAll2D_AndExtreme2kExponents_ParallelMatchesSerialBitIdentically()
        {
            // General-position integer points (20 bits) run on the parallel path across Similarity.All2D()
            var basePts = MakePoints("uniform", 1024).Select(p =>
                new Vector2d(Math.Floor(p.x * (1 << 20)), Math.Floor(p.y * (1 << 20)))).ToArray();
            var basePar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 16 }.Compute(basePts);
            Assert.Equal(Triangulation2Status.Success, basePar.Status);
            Assert.True(basePar.Mesh.IsValid(out string whyBase), whyBase);

            foreach (var sim in Similarity.All2D()) {
                var e = sim.Rotation * Vector3d.AxisX;
                double norm = Math.Sqrt(e.x * e.x + e.y * e.y), cos = e.x / norm, sin = e.y / norm;
                var transformed = new Vector2d[basePts.Length];
                for (int i = 0; i < basePts.Length; ++i) {
                    transformed[i] = new Vector2d(
                        sim.Scale * (cos * basePts[i].x - sin * basePts[i].y) + sim.Translation.x,
                        sim.Scale * (sin * basePts[i].x + cos * basePts[i].y) + sim.Translation.y);
                }

                var ser = new DelaunayMesh2 { MaxThreads = 1 }.Compute(transformed);
                var par = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 16 }.Compute(transformed);
                Assert.Equal(Triangulation2Status.Success, par.Status);
                Assert.True(par.Mesh.IsValid(out string why), sim.Name + ": " + why);
                AssertBitIdentical(ser, par, "sim-" + sim.Name);

                if (sim.IsExact) {
                    Assert.Equal(basePar.Mesh.Triangles, par.Mesh.Triangles);
                    Assert.Equal(basePar.Mesh.Neighbours, par.Mesh.Neighbours);
                    Assert.Equal(basePar.Mesh.InputToVertex, par.Mesh.InputToVertex);
                }
            }

            // Extreme 2^k exponents (subnormal 2^-1054 and huge 2^200) on the parallel path (REVIEW_CHECKLIST class 9)
            foreach (int exp in new[] { -1054, 200 }) {
                double scale = Math.Pow(2.0, exp);
                var scaled = basePts.Select(v => new Vector2d(v.x * scale, v.y * scale)).ToArray();
                var ser = new DelaunayMesh2 { MaxThreads = 1 }.Compute(scaled);
                var par = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 16 }.Compute(scaled);
                Assert.Equal(Triangulation2Status.Success, par.Status);
                Assert.True(par.Mesh.IsValid(out string why), $"2^{exp}: {why}");
                AssertBitIdentical(ser, par, $"exp-2^{exp}");
                Assert.Equal(basePar.Mesh.Triangles, par.Mesh.Triangles);
                Assert.Equal(basePar.Mesh.Neighbours, par.Mesh.Neighbours);
            }
        }
    }
}
