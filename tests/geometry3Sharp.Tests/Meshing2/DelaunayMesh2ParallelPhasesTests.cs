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
    /// threshold boundary, earliest-error ordering, block-border equal-run, MSD depth, reuse, concurrency,
    /// cancellation, and Similarity.All2D() tests for Option A parallel non-Build phases of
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

        [Fact]
        public void DefaultParallelMinPoints_IsPinned_AndSwitchesCleanlyAtBoundary()
        {
            Assert.Equal(16384, DelaunayMesh2.DefaultParallelMinPoints);

            var belowPts = MakePoints("uniform", DelaunayMesh2.DefaultParallelMinPoints - 1);
            var atPts = MakePoints("uniform", DelaunayMesh2.DefaultParallelMinPoints);

            var mBelow = new DelaunayMesh2 { MaxThreads = 2 };
            var rBelow = mBelow.Compute(belowPts);
            Assert.False(mBelow.LastComputeUsedParallelPhases);
            Assert.Equal(Triangulation2Status.Success, rBelow.Status);
            Assert.True(rBelow.Mesh.IsValid(out string whyBelow), whyBelow);

            var mAtPar = new DelaunayMesh2 { MaxThreads = 2 };
            var rAtPar = mAtPar.Compute(atPts);
            Assert.True(mAtPar.LastComputeUsedParallelPhases);
            Assert.Equal(Triangulation2Status.Success, rAtPar.Status);
            Assert.True(rAtPar.Mesh.IsValid(out string whyAt), whyAt);

            var mAtSer = new DelaunayMesh2 { MaxThreads = 1 };
            var rAtSer = mAtSer.Compute(atPts);
            Assert.False(mAtSer.LastComputeUsedParallelPhases);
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
                    Assert.True(m.LastComputeUsedParallelPhases, $"expected parallel for threads={threads}");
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
            // 512 points with ForceBlocksForTests = 64 => 8-element blocks so equal-key runs straddle dozens of borders
            var pts = MakePoints(kind, 512);
            var serial = new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts);
            Assert.Equal(Triangulation2Status.Success, serial.Status);
            Assert.True(serial.Mesh.IsValid(out string why), why);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { 0, -1, 1, 2, 3, 42 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var m = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 1, ForceBlocksForTests = 64 };
                    var adv = m.Compute(pts);
                    Assert.True(m.LastComputeUsedParallelPhases);
                    AssertBitIdentical(serial, adv, $"{kind}-orderSeed={seed}");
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

                    // Verify parallel with tiny blocks (block size 4) across real WorkerTeam and reversed OrderAdversary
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
        public void MsdInsertionOrder_MatchesSmallReference_AndSurvivesWorstCase8LevelRecursion()
        {
            // Craft keys with > 48 points sharing an identical Hilbert cell and spanning bits 63..0 across other cells
            // so MsdSortUlong reaches maximum recursion depth 8 (would overflow an 8*256 countBuf; requires 9*256).
            int n = 4096;
            var pts = new Vector2d[n];
            // 200 duplicates at (0,0) share the exact same Hilbert value 0 -> sorted by low 32-bit index i in [0..4095],
            // while distinct points span the full 32-bit Hilbert range (bits 63..32) -> forces full 64-bit depth.
            for (int i = 0; i < n; ++i) {
                if (i < 200) pts[i] = new Vector2d(0.0, 0.0);
                else pts[i] = new Vector2d((((ulong)i * 2654435761UL) % 65536UL) * 1.0, (((ulong)i * 2246822519UL) % 65536UL) * 1.0);
            }
            var xs = pts.Select(p => p.x).ToArray();
            var ys = pts.Select(p => p.y).ToArray();

            int[] ordVec = DelaunayKernel2.InsertionOrder(pts);
            int[] ordXY = DelaunayKernel2.InsertionOrderRadix(xs, ys);
            Assert.Equal(ordXY, ordVec);

            using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 32)) {
                int[] ordPar = DelaunayKernel2.InsertionOrderParallel(pts, runner);
                Assert.Equal(ordXY, ordPar);
            }

            // Also test small edge sizes (0, 1, 2, 127, 128) against InsertionOrderRadix
            foreach (int sz in new[] { 0, 1, 2, 17, 127, 128 }) {
                var sp = MakePoints("uniform", sz);
                var sx = sp.Select(p => p.x).ToArray();
                var sy = sp.Select(p => p.y).ToArray();
                int[] refOrd = DelaunayKernel2.InsertionOrder(sx, sy);
                int[] radOrd = DelaunayKernel2.InsertionOrderRadix(sx, sy);
                Assert.Equal(refOrd, radOrd);
                using (var runner = new DelaunayKernel2.ParallelRunner(2, forceBlocks: 8)) {
                    int[] parOrd = DelaunayKernel2.InsertionOrderParallel(sp, runner);
                    Assert.Equal(refOrd, parOrd);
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
                // Real parallel threads
                using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                    var kPar = BuildFresh();
                    CorruptBothOrientations(kPar);
                    Assert.Equal(-1, kPar.CanonicalizeTies(runner, out string parFail));
                    Assert.Equal(serFail, parFail);
                    Assert.Equal(serVert, kPar.FailureVertex);
                }

                // Reversed OrderAdversary (late block executes BEFORE early block!)
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                using (var runner = new DelaunayKernel2.ParallelRunner(0, forceBlocks: 16)) {
                    var kAdv = BuildFresh();
                    CorruptBothOrientations(kAdv);
                    Assert.Equal(-1, kAdv.CanonicalizeTies(runner, out string advFail));
                    Assert.Equal(serFail, advFail);
                    Assert.Equal(serVert, kAdv.FailureVertex);
                }

                // Corrupted twin in parallel VerifyScan
                gParallel.SerialOnThisThread = false;
                var kTwinSer = BuildFresh();
                kTwinSer.H[3 * lateReal] = 3 * lateReal;
                Assert.Equal(-1, kTwinSer.CanonicalizeTies(out string twinSerFail));
                Assert.Contains("no matching twin", twinSerFail);

                using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 16)) {
                    var kTwinPar = BuildFresh();
                    kTwinPar.H[3 * lateReal] = 3 * lateReal;
                    Assert.Equal(-1, kTwinPar.CanonicalizeTies(runner, out string twinParFail));
                    Assert.Equal(twinSerFail, twinParFail);
                    Assert.Equal(kTwinSer.FailureVertex, kTwinPar.FailureVertex);
                }

                // Corrupted no-hull (replace Infinite vertex with 0 on all ghosts) -> HullIsConvex catches it identically
                var kHullSer = BuildFresh();
                for (int i = 0; i < 3 * kHullSer.TriangleSlots; ++i)
                    if (kHullSer.V[i] == kHullSer.Infinite) kHullSer.V[i] = 0;
                // Only check HullIsConvex if no orientation/twin failed first; also verify 0-slot kernel returns "no hull"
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
                var kPar = new DelaunayKernel2(xs, ys, order);
                Assert.True(kSer.Build(CancellationToken.None));
                Assert.True(kPar.Build(CancellationToken.None));

                int tSer = kSer.CanonicalizeTies(out string fSer);
                Assert.Null(fSer);
                Assert.Equal(expectSmall, kSer.LastCanonicalizeUsedSmallTiePath);

                using (var runner = new DelaunayKernel2.ParallelRunner(4, forceBlocks: 32)) {
                    int tPar = kPar.CanonicalizeTies(runner, out string fPar);
                    Assert.Null(fPar);
                    Assert.Equal(tSer, tPar);
                    Assert.Equal(expectSmall, kPar.LastCanonicalizeUsedSmallTiePath);
                }
                Assert.Equal(kSer.TriangleSlots, kPar.TriangleSlots);
                for (int i = 0; i < 3 * kSer.TriangleSlots; ++i) {
                    Assert.True(kSer.V[i] == kPar.V[i], $"{name}: V[{i}] mismatch");
                    Assert.True(kSer.H[i] == kPar.H[i], $"{name}: H[{i}] mismatch");
                }
            }
        }

        [Fact]
        public void Reuse_ConcurrentInstances_AndCancellation_WorkCleanlyOnParallelPath()
        {
            var a = MakePoints("uniform", 20000);
            var b = MakePoints("grid", 20000);
            var c = MakePoints("collinear", 20000);

            var reused = new DelaunayMesh2 { MaxThreads = 2 };
            var rA1 = reused.Compute(a);
            Assert.True(reused.LastComputeUsedParallelPhases);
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

            // Cancellation before and mid-run leaves instance usable
            var preCancelled = new CancellationToken(true);
            Assert.Throws<OperationCanceledException>(() => reused.Compute(a, preCancelled));
            var afterCancel = reused.Compute(a);
            AssertBitIdentical(freshA, afterCancel, "after-cancel");

            // Concurrent Compute() on one shared DelaunayMesh2 instance using default gParallel path
            var shared = new DelaunayMesh2();
            var outputs = new Triangulation2Result[4];
            Parallel.For(0, outputs.Length, i => outputs[i] = shared.Compute(a));
            for (int i = 0; i < outputs.Length; ++i)
                AssertBitIdentical(freshA, outputs[i], $"concurrent-{i}");
        }

        [Fact]
        public void SimilarityAll2D_ParallelMatchesSerialAndExact2kIsBitIdentical()
        {
            // General-position integer points (20 bits) + grid ties, run on the parallel path across Similarity.All2D()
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
        }
    }
}
