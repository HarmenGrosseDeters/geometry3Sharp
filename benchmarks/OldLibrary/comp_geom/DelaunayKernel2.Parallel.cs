// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.ExceptionServices;

namespace g3
{
    internal sealed partial class DelaunayKernel2
    {
        /// <summary>
        /// Deterministic block-parallel execution helper for one <see cref="DelaunayMesh2.Compute"/> call.
        /// Uses <see cref="gParallel.ForRange(int, Action{int})"/> by default (zero OS thread spawn, safe under
        /// concurrent Compute calls, and honors <see cref="gParallel.SerialOnThisThread"/> /
        /// <see cref="gParallel.SerialOrderOnThisThread"/>), or a single reused <see cref="WorkerTeam"/> when an
        /// internal <c>MaxThreads &gt; 1</c> cap is requested and <see cref="gParallel.SerialOnThisThread"/> is false.
        /// </summary>
        internal sealed class ParallelRunner : IDisposable
        {
            readonly WorkerTeam team;
            readonly int workerCount;
            readonly int forceBlocks;

            internal ParallelRunner(int maxThreads, int forceBlocks = 0)
            {
                this.forceBlocks = forceBlocks;
                if (!gParallel.SerialOnThisThread && maxThreads > 1) {
                    team = new WorkerTeam(maxThreads);
                    workerCount = team.Threads;
                } else {
                    workerCount = Math.Max(1, Environment.ProcessorCount);
                }
            }

            /// <summary>
            /// Contiguous block count for <paramref name="itemCount"/> items. Always in [1, itemCount] when itemCount &gt; 0,
            /// so every block [lo, hi) is non-empty.
            /// </summary>
            internal int Blocks(int itemCount, int minItemsPerBlock)
            {
                if (itemCount <= 1) return Math.Max(0, itemCount);
                if (forceBlocks > 0) return Math.Min(forceBlocks, itemCount);
                int maxByItems = Math.Max(1, itemCount / Math.Max(1, minItemsPerBlock));
                int target = Math.Min(64, Math.Max(4, workerCount * 4));
                return Math.Min(target, maxByItems);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static void BlockRange(int b, int blocks, int n, out int lo, out int hi)
            {
                lo = (int)((long)b * n / blocks);
                hi = (int)((long)(b + 1) * n / blocks);
            }

            internal void For(int count, Action<int> body)
            {
                if (count <= 0) return;
                if (count == 1) { body(0); return; }
                if (team != null) team.For(count, body);
                else {
                    try { gParallel.ForRange(count, body); }
                    catch (AggregateException e) { RethrowUnwrapped(e); }
                }
            }

            internal void For<TLocal>(int count, Func<TLocal> localInit, Action<int, TLocal> body)
            {
                if (count <= 0) return;
                if (count == 1) { body(0, localInit()); return; }
                if (team != null) {
                    var locals = new TLocal[team.Threads];
                    for (int w = 0; w < locals.Length; ++w) locals[w] = localInit();
                    team.For(count, (i, w) => body(i, locals[w]));
                } else {
                    try { gParallel.ForRange(count, localInit, body); }
                    catch (AggregateException e) { RethrowUnwrapped(e); }
                }
            }

            static void RethrowUnwrapped(AggregateException e)
            {
                var flat = e.Flatten().InnerExceptions;
                if (flat.Count == 1)
                    ExceptionDispatchInfo.Capture(flat[0]).Throw();
                bool allCancel = true;
                InvalidOperationException firstInvalidOp = null;
                bool allInvalidOpOrCancel = true;
                for (int i = 0; i < flat.Count; ++i) {
                    var ex = flat[i];
                    if (ex is OperationCanceledException) continue;
                    allCancel = false;
                    if (ex is InvalidOperationException ioe) {
                        if (firstInvalidOp == null) firstInvalidOp = ioe;
                    } else {
                        allInvalidOpOrCancel = false;
                    }
                }
                if (allCancel && flat.Count > 0)
                    ExceptionDispatchInfo.Capture(flat[0]).Throw();
                if (allInvalidOpOrCancel && firstInvalidOp != null)
                    ExceptionDispatchInfo.Capture(firstInvalidOp).Throw();
                ExceptionDispatchInfo.Capture(e).Throw();
            }

            public void Dispose() { team?.Dispose(); }
        }

        sealed class MsdScratch
        {
            public readonly int[] Count = new int[MsdCountBufLength];
            public readonly int[] Offset = new int[256];
        }

        struct MsdSlice
        {
            public int Lo, Hi, MaxTopBit;
            public bool SrcIsA;
            public MsdSlice(int lo, int hi, int maxTopBit, bool srcIsA)
            {
                Lo = lo; Hi = hi; MaxTopBit = maxTopBit; SrcIsA = srcIsA;
            }
        }

        /// <summary>
        /// Parallel bit-aligned MSD implementation of <see cref="InsertionOrder(Vector2d[])"/>. Produces the exact
        /// same element-for-element order as the serial path regardless of thread count, block count, or schedule.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] InsertionOrderParallel(Vector2d[] points, ParallelRunner runner)
        {
            int n = points.Length;
            if (n < RadixThreshold) return InsertionOrder(points);
            var keysA = new ulong[n];
            var keysB = new ulong[n];
            var idxA = new int[n];
            var idxB = new int[n];
            var gx = new ushort[n];
            var gy = new ushort[n];
            GridRanksMsdParallel(points, true, gx, keysA, keysB, idxA, idxB, runner);
            GridRanksMsdParallel(points, false, gy, keysA, keysB, idxA, idxB, runner);
            return InsertionOrderFromRanksParallel(n, gx, gy, keysA, keysB, idxA, idxB, runner);
        }

        [MethodImpl(JitHints.Optimize)]
        static void GridRanksMsdParallel(Vector2d[] pts, bool useX, ushort[] grid, ulong[] kA, ulong[] kB, int[] iA, int[] iB, ParallelRunner runner)
        {
            int n = pts.Length;
            int blocks = runner.Blocks(n, 4096);
            ulong k0 = DoubleToSortableKey(useX ? pts[0].x : pts[0].y);
            var blockDiff = new ulong[blocks];

            // Pass 0a: parallel double -> sortable ulong key conversion + XOR diff per disjoint block.
            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                ulong d = 0;
                if (useX) {
                    for (int i = lo; i < hi; ++i) { ulong k = DoubleToSortableKey(pts[i].x); d |= (k ^ k0); kA[i] = k; }
                } else {
                    for (int i = lo; i < hi; ++i) { ulong k = DoubleToSortableKey(pts[i].y); d |= (k ^ k0); kA[i] = k; }
                }
                blockDiff[b] = d;
            });

            ulong diff = 0;
            for (int b = 0; b < blocks; ++b) diff |= blockDiff[b];
            if (diff == 0) { Array.Clear(grid, 0, n); return; }

            // Pass 0b: parallel 256-bucket histogram + serial prefix sum + parallel scatter (kA -> kB, implicit index -> iB).
            int topBit = TopBit64(diff);
            int shift = topBit >= 7 ? topBit - 7 : 0;
            var hist = new int[blocks * 256];
            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                int hBase = b << 8;
                for (int i = lo; i < hi; ++i) ++hist[hBase + (int)((kA[i] >> shift) & 0xFF)];
            });

            var bucketCount = new int[256];
            int total = 0;
            for (int k = 0; k < 256; ++k) {
                int c = 0;
                for (int b = 0; b < blocks; ++b) {
                    int idx = (b << 8) + k;
                    int cnt = hist[idx];
                    hist[idx] = total;
                    total += cnt;
                    c += cnt;
                }
                bucketCount[k] = c;
            }

            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                int hBase = b << 8;
                for (int i = lo; i < hi; ++i) {
                    ulong kv = kA[i];
                    int pos = hist[hBase + (int)((kv >> shift) & 0xFF)]++;
                    kB[pos] = kv;
                    iB[pos] = i;
                }
            });

            int splitThreshold = Math.Max(32768, n / Math.Max(4, blocks));
            var largeQueue = new Queue<MsdSlice>();
            var smallBuckets = new List<MsdSlice>(256);

            int cur = 0;
            for (int k = 0; k < 256; ++k) {
                int c = bucketCount[k];
                if (c == 1) {
                    kA[cur] = kB[cur]; iA[cur] = iB[cur];
                } else if (c > 1) {
                    if (shift == 0) {
                        Array.Copy(kB, cur, kA, cur, c);
                        Array.Copy(iB, cur, iA, cur, c);
                    } else if (c >= splitThreshold) {
                        largeQueue.Enqueue(new MsdSlice(cur, cur + c, shift - 1, false));
                    } else {
                        smallBuckets.Add(new MsdSlice(cur, cur + c, shift - 1, false));
                    }
                }
                cur += c;
            }

            // Recursively parallel-split skewed large buckets (e.g. grid 0..999 where 99.9% share top byte 0xC0).
            // Terminates in at most 8 bit levels (each split lowers MaxTopBit by >= 8).
            while (largeQueue.Count > 0) {
                var sl = largeQueue.Dequeue();
                int slLo = sl.Lo, slHi = sl.Hi, slLen = slHi - slLo;
                bool srcIsA = sl.SrcIsA;
                ulong[] sK = srcIsA ? kA : kB;
                int[] sI = srcIsA ? iA : iB;
                ulong[] dK = srcIsA ? kB : kA;
                int[] dI = srcIsA ? iB : iA;
                int sb = runner.Blocks(slLen, 4096);
                ulong sk0 = sK[slLo];
                if (blockDiff.Length < sb) blockDiff = new ulong[sb];
                runner.For(sb, b => {
                    ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                    lo += slLo; hi += slLo;
                    ulong d = 0;
                    for (int i = lo; i < hi; ++i) d |= (sK[i] ^ sk0);
                    blockDiff[b] = d;
                });
                ulong sDiff = 0;
                for (int b = 0; b < sb; ++b) sDiff |= blockDiff[b];
                if (sDiff == 0) {
                    if (!srcIsA) {
                        runner.For(sb, b => {
                            ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                            Array.Copy(kB, slLo + lo, kA, slLo + lo, hi - lo);
                            Array.Copy(iB, slLo + lo, iA, slLo + lo, hi - lo);
                        });
                    }
                    continue;
                }
                int sTop = TopBit64(sDiff);
                if (sTop > sl.MaxTopBit) sTop = sl.MaxTopBit;
                int sShift = sTop >= 7 ? sTop - 7 : 0;
                if (hist.Length < sb * 256) hist = new int[sb * 256];
                Array.Clear(hist, 0, sb * 256);
                runner.For(sb, b => {
                    ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                    lo += slLo; hi += slLo;
                    int hBase = b << 8;
                    for (int i = lo; i < hi; ++i) ++hist[hBase + (int)((sK[i] >> sShift) & 0xFF)];
                });
                int sTotal = slLo;
                for (int k = 0; k < 256; ++k) {
                    int c = 0;
                    for (int b = 0; b < sb; ++b) {
                        int idx = (b << 8) + k;
                        int cnt = hist[idx];
                        hist[idx] = sTotal;
                        sTotal += cnt;
                        c += cnt;
                    }
                    bucketCount[k] = c;
                }
                runner.For(sb, b => {
                    ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                    lo += slLo; hi += slLo;
                    int hBase = b << 8;
                    for (int i = lo; i < hi; ++i) {
                        ulong kv = sK[i];
                        int pos = hist[hBase + (int)((kv >> sShift) & 0xFF)]++;
                        dK[pos] = kv;
                        dI[pos] = sI[i];
                    }
                });
                bool nextSrcIsA = !srcIsA;
                int sCur = slLo;
                for (int k = 0; k < 256; ++k) {
                    int c = bucketCount[k];
                    if (c == 1) {
                        if (!nextSrcIsA) { kA[sCur] = dK[sCur]; iA[sCur] = dI[sCur]; }
                    } else if (c > 1) {
                        if (sShift == 0) {
                            if (!nextSrcIsA) { Array.Copy(dK, sCur, kA, sCur, c); Array.Copy(dI, sCur, iA, sCur, c); }
                        } else if (c >= splitThreshold) {
                            largeQueue.Enqueue(new MsdSlice(sCur, sCur + c, sShift - 1, nextSrcIsA));
                        } else {
                            smallBuckets.Add(new MsdSlice(sCur, sCur + c, sShift - 1, nextSrcIsA));
                        }
                    }
                    sCur += c;
                }
            }

            // Sort independent disjoint buckets in parallel (largest first for load balance; order does not affect output).
            if (smallBuckets.Count > 0) {
                smallBuckets.Sort((a, b) => {
                    int cmp = (b.Hi - b.Lo).CompareTo(a.Hi - a.Lo);
                    return cmp != 0 ? cmp : a.Lo.CompareTo(b.Lo);
                });
                runner.For(smallBuckets.Count, () => new MsdScratch(), (idx, sc) => {
                    var sl = smallBuckets[idx];
                    MsdSortKeysIdx(kA, iA, kB, iB, sl.Lo, sl.Hi, sl.MaxTopBit, sl.SrcIsA, 1, sc.Count, sc.Offset);
                });
            }

            // Parallel rank scatter: every iA[i] is unique, and LowerBound gives the exact smallest index of any
            // equal-key run straddling a block boundary, so grid[j] is bit-identical to serial regardless of tie order.
            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                ulong prev = kA[lo];
                int first = lo == 0 ? 0 : LowerBound(kA, lo, prev);
                grid[iA[lo]] = (ushort)((long)first * 65536 / n);
                for (int i = lo + 1; i < hi; ++i) {
                    ulong kv = kA[i];
                    if (kv != prev) { first = i; prev = kv; }
                    grid[iA[i]] = (ushort)((long)first * 65536 / n);
                }
            });
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int LowerBound(ulong[] a, int hi, ulong target)
        {
            // Fast path when block start is not continuing an equal-key run from the previous block.
            if (a[hi - 1] != target) return hi;
            int lo = 0, r = hi;
            while (lo < r) {
                int mid = lo + ((r - lo) >> 1);
                if (a[mid] < target) lo = mid + 1;
                else r = mid;
            }
            return lo;
        }

        [MethodImpl(JitHints.Optimize)]
        static int[] InsertionOrderFromRanksParallel(int n, ushort[] gx, ushort[] gy, ulong[] keysA, ulong[] keysB, int[] idxA, int[] idxB, ParallelRunner runner)
        {
            int levels = 0;
            while ((1 << levels) < n && levels < 30) ++levels;

            int blocks = runner.Blocks(n, 4096);
            var rHist = new int[blocks * 32];
            var lut = HilbertLut;

            // Step 1: parallel Hilbert + BRIO round + packed unique key (hilbert << 32) | (uint)i.
            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                int hBase = b << 5;
                for (int i = lo; i < hi; ++i) {
                    int vx = gx[i], vy = gy[i];
                    int e0 = lut[((vx >> 12) << 4) | (vy >> 12)];
                    int e1 = lut[(e0 & 0x300) | (((vx >> 8) & 15) << 4) | ((vy >> 8) & 15)];
                    int e2 = lut[(e1 & 0x300) | (((vx >> 4) & 15) << 4) | ((vy >> 4) & 15)];
                    int e3 = lut[(e2 & 0x300) | ((vx & 15) << 4) | (vy & 15)];
                    ulong hilbert = ((ulong)(e0 & 0xFF) << 24) | ((ulong)(e1 & 0xFF) << 16) | ((ulong)(e2 & 0xFF) << 8) | (uint)(e3 & 0xFF);
                    int round = levels - TrailingZeroCap(Mix((ulong)i), levels);
                    idxB[i] = round;
                    keysB[i] = (hilbert << 32) | (uint)i;
                    ++rHist[hBase + round];
                }
            });

            // Step 2: serial prefix sum over (levels + 1) * blocks and parallel scatter into keysA.
            var roundCount = new int[32];
            int rSum = 0;
            for (int r = 0; r <= levels; ++r) {
                int c = 0;
                for (int b = 0; b < blocks; ++b) {
                    int idx = (b << 5) + r;
                    int cnt = rHist[idx];
                    rHist[idx] = rSum;
                    rSum += cnt;
                    c += cnt;
                }
                roundCount[r] = c;
            }

            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                int hBase = b << 5;
                for (int i = lo; i < hi; ++i)
                    keysA[rHist[hBase + idxB[i]]++] = keysB[i];
            });

            // Step 3: parallel MSD sort of BRIO rounds (split large rounds into 256 Hilbert sub-buckets).
            int splitThreshold = Math.Max(32768, n / Math.Max(8, blocks));
            var largeQueue = new Queue<MsdSlice>();
            var smallBuckets = new List<MsdSlice>(256);
            int curPos = 0;
            for (int r = 0; r <= levels; ++r) {
                int c = roundCount[r];
                if (c >= splitThreshold) largeQueue.Enqueue(new MsdSlice(curPos, curPos + c, 63, true));
                else if (c > 1) smallBuckets.Add(new MsdSlice(curPos, curPos + c, 63, true));
                curPos += c;
            }

            ulong[] blockDiff = null;
            int[] hist = null;
            int[] bucketCount = null;
            while (largeQueue.Count > 0) {
                var sl = largeQueue.Dequeue();
                int slLo = sl.Lo, slHi = sl.Hi, slLen = slHi - slLo;
                bool srcIsA = sl.SrcIsA;
                ulong[] s = srcIsA ? keysA : keysB;
                ulong[] d = srcIsA ? keysB : keysA;
                int sb = runner.Blocks(slLen, 4096);
                if (blockDiff == null || blockDiff.Length < sb) blockDiff = new ulong[sb];
                ulong sk0 = s[slLo];
                runner.For(sb, b => {
                    ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                    lo += slLo; hi += slLo;
                    ulong diff = 0;
                    for (int i = lo; i < hi; ++i) diff |= (s[i] ^ sk0);
                    blockDiff[b] = diff;
                });
                ulong sDiff = 0;
                for (int b = 0; b < sb; ++b) sDiff |= blockDiff[b];
                int sTop = TopBit64(sDiff);
                if (sTop > sl.MaxTopBit) sTop = sl.MaxTopBit;
                int sShift = sTop >= 7 ? sTop - 7 : 0;
                if (hist == null || hist.Length < sb * 256) hist = new int[sb * 256];
                if (bucketCount == null) bucketCount = new int[256];
                Array.Clear(hist, 0, sb * 256);
                runner.For(sb, b => {
                    ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                    lo += slLo; hi += slLo;
                    int hBase = b << 8;
                    for (int i = lo; i < hi; ++i) ++hist[hBase + (int)((s[i] >> sShift) & 0xFF)];
                });
                int sTotal = slLo;
                for (int k = 0; k < 256; ++k) {
                    int c = 0;
                    for (int b = 0; b < sb; ++b) {
                        int idx = (b << 8) + k;
                        int cnt = hist[idx];
                        hist[idx] = sTotal;
                        sTotal += cnt;
                        c += cnt;
                    }
                    bucketCount[k] = c;
                }
                runner.For(sb, b => {
                    ParallelRunner.BlockRange(b, sb, slLen, out int lo, out int hi);
                    lo += slLo; hi += slLo;
                    int hBase = b << 8;
                    for (int i = lo; i < hi; ++i) {
                        ulong v = s[i];
                        d[hist[hBase + (int)((v >> sShift) & 0xFF)]++] = v;
                    }
                });
                bool nextSrcIsA = !srcIsA;
                int sCur = slLo;
                for (int k = 0; k < 256; ++k) {
                    int c = bucketCount[k];
                    if (c == 1) {
                        if (!nextSrcIsA) keysA[sCur] = d[sCur];
                    } else if (c > 1) {
                        if (sShift == 0) {
                            if (!nextSrcIsA) Array.Copy(d, sCur, keysA, sCur, c);
                        } else if (c >= splitThreshold) {
                            largeQueue.Enqueue(new MsdSlice(sCur, sCur + c, sShift - 1, nextSrcIsA));
                        } else {
                            smallBuckets.Add(new MsdSlice(sCur, sCur + c, sShift - 1, nextSrcIsA));
                        }
                    }
                    sCur += c;
                }
            }

            if (smallBuckets.Count > 0) {
                smallBuckets.Sort((a, b) => {
                    int cmp = (b.Hi - b.Lo).CompareTo(a.Hi - a.Lo);
                    return cmp != 0 ? cmp : a.Lo.CompareTo(b.Lo);
                });
                runner.For(smallBuckets.Count, () => new MsdScratch(), (idx, sc) => {
                    var sl = smallBuckets[idx];
                    MsdSortUlong(keysA, keysB, sl.Lo, sl.Hi, sl.MaxTopBit, sl.SrcIsA, 1, sc.Count, sc.Offset);
                });
            }

            // Step 4: parallel unpack low 32-bit original index into idxA.
            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                for (int i = lo; i < hi; ++i) idxA[i] = (int)keysA[i];
            });
            return idxA;
        }

        sealed class TieSlabList
        {
            const int SlabInts = 4096; // 16 KiB SOH chunks: eliminates List<int> 2x doubling and LOH waste on dense grids
            readonly List<int[]> slabs = new List<int[]>(4);
            int[] cur = new int[32];
            int curPos;
            public int Pairs;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void AddPair(int a, int b)
            {
                if (curPos == cur.Length) {
                    slabs.Add(cur);
                    cur = new int[SlabInts];
                    curPos = 0;
                }
                cur[curPos] = a;
                cur[curPos + 1] = b;
                curPos += 2;
                ++Pairs;
            }

            public void CopyTo(int[] dst, ref int offset)
            {
                for (int s = 0; s < slabs.Count; ++s) {
                    var arr = slabs[s];
                    Array.Copy(arr, 0, dst, offset, arr.Length);
                    offset += arr.Length;
                }
                if (curPos > 0) {
                    Array.Copy(cur, 0, dst, offset, curPos);
                    offset += curPos;
                }
            }

            public void UnionAll(int[] parent)
            {
                for (int s = 0; s < slabs.Count; ++s) {
                    var arr = slabs[s];
                    for (int j = 0; j < arr.Length; j += 2) Union(parent, arr[j], arr[j + 1]);
                }
                for (int j = 0; j < curPos; j += 2) Union(parent, cur[j], cur[j + 1]);
            }
        }

        /// <summary>
        /// Parallel <see cref="CanonicalizeTies(out string)"/>: runs the read-only orientation, twin, and local-Delaunay
        /// verification scan over disjoint triangle-slot blocks, then merges first-failure, ghost-hull seed/count, and
        /// cocircular tie pairs in strict ascending block order so failures, tie resolution, and slot layout are
        /// bit-identical to the serial path.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int CanonicalizeTies(ParallelRunner runner, out string failure)
        {
            failure = null;
            FailureVertex = -1;
            LastCanonicalizeUsedSmallTiePath = false;
            int slots = TriangleSlots;
            if (slots == 0) return HullIsConvex(-1, 0, out failure) ? 0 : -1;

            int edgeLimit = 3 * slots;
            int blocks = runner.Blocks(slots, 4096);
            var Pts = this.Pts; var V = this.V; var H = this.H;
            int inf = Infinite;
            var blockFailMsg = new string[blocks];
            var blockFailVertex = new int[blocks];
            var blockFirstGhost = new int[blocks];
            var blockGhostCount = new int[blocks];
            var blockTies = new TieSlabList[blocks];

            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, slots, out int lo, out int hi);
                int firstGhost = -1, ghostCount = 0;
                TieSlabList localTies = null;
                for (int t = lo, i = 3 * lo; t < hi; ++t, i += 3) {
                    int va = V[i], vb = V[i + 1], vc = V[i + 2];
                    if (va == inf || vb == inf || vc == inf) {
                        if (firstGhost < 0) firstGhost = t;
                        ++ghostCount;
                        continue;
                    }
                    var a = Pts[va];
                    var bPt = Pts[vb];
                    var c = Pts[vc];
                    if (ExactPredicates.Orient2d(a, bPt, c) <= 0) {
                        blockFailMsg[b] = "triangle " + t + " is not counter-clockwise";
                        blockFailVertex[b] = va;
                        return;
                    }
                    for (int k = 0; k < 3; ++k) {
                        int e = i + k, f = H[e];
                        int ve = k == 0 ? va : k == 1 ? vb : vc;
                        int vn = k == 0 ? vb : k == 1 ? vc : va;
                        if ((uint)f >= (uint)edgeLimit) {
                            blockFailMsg[b] = "half-edge " + e + " has no matching twin";
                            blockFailVertex[b] = ve;
                            return;
                        }
                        int t2 = (int)((uint)f / 3u);
                        int fBase = 3 * t2;
                        int fRem = f - fBase;
                        int fNext = fRem == 2 ? fBase : f + 1;
                        if (H[f] != e || V[f] != vn || V[fNext] != ve) {
                            blockFailMsg[b] = "half-edge " + e + " has no matching twin";
                            blockFailVertex[b] = ve;
                            return;
                        }
                        if (f < e) continue;
                        int vd = V[fRem == 0 ? fBase + 2 : f - 1];
                        if (vd == inf) continue;
                        int s = ExactPredicates.InCircle(a, bPt, c, Pts[vd]);
                        if (s > 0) {
                            blockFailMsg[b] = "edge " + ve + "-" + vn + " is not locally Delaunay";
                            blockFailVertex[b] = ve;
                            return;
                        }
                        if (s == 0) {
                            if (localTies == null) localTies = new TieSlabList();
                            localTies.AddPair(t, t2);
                        }
                    }
                }
                blockFirstGhost[b] = firstGhost;
                blockGhostCount[b] = ghostCount;
                blockTies[b] = localTies;
            });

            // Deterministic first-failure selection in ascending block/slot order (matches serial exact first failure).
            int firstGhostAll = -1, totalGhosts = 0, ties = 0;
            for (int b = 0; b < blocks; ++b) {
                if (blockFailMsg[b] != null) {
                    failure = blockFailMsg[b];
                    FailureVertex = blockFailVertex[b];
                    return -1;
                }
                if (firstGhostAll < 0 && blockFirstGhost[b] >= 0) firstGhostAll = blockFirstGhost[b];
                totalGhosts += blockGhostCount[b];
                if (blockTies[b] != null) ties += blockTies[b].Pairs;
            }

            if (!HullIsConvex(firstGhostAll, totalGhosts, out failure)) return -1;
            if (ties == 0) return 0;

            int smallCap = Math.Min(SmallTieCap, int.MaxValue / 2);
            if (ties <= smallCap) {
                var tieEdges = new int[2 * ties];
                int dst = 0;
                for (int b = 0; b < blocks; ++b) {
                    var lt = blockTies[b];
                    if (lt == null) continue;
                    lt.CopyTo(tieEdges, ref dst);
                    blockTies[b] = null;
                }
                LastCanonicalizeUsedSmallTiePath = true;
                CanonicalizeSmallTies(tieEdges, ties);
                return ties;
            }

            var parent = new int[slots];
            runner.For(blocks, b => {
                ParallelRunner.BlockRange(b, blocks, slots, out int lo, out int hi);
                for (int j = lo; j < hi; ++j) parent[j] = j;
            });
            for (int b = 0; b < blocks; ++b) {
                var lt = blockTies[b];
                if (lt == null) continue;
                lt.UnionAll(parent);
                blockTies[b] = null;
            }
            CanonicalizeDenseTies(parent);
            return ties;
        }
    }
}
