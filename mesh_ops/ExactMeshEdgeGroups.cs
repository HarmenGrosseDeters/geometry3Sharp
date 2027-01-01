using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The parallel building blocks of the boolean's classification and assembly (docs/perf/BOOLEAN_THREAD_SCALING.md,
    /// levers 2 and 4): the undirected edges of a triangle list grouped by a stable radix sort, and a union-find whose
    /// partition and roots do not depend on the order or the schedule of the unions.
    ///
    /// Every function gives the same result for every schedule, every block size and the serial path (SerialOnThisThread),
    /// bit for bit: the sort is stable, so its output is unique; the union-find always links the larger root under the
    /// smaller one, so the root of a class is its smallest member whatever the order of the unions. Blocks are fixed ranges
    /// of the index space, each written by one task only.
    /// </summary>
    internal static class ExactMeshEdgeGroups
    {
        /// <summary> below this many entries the sort and the loops over edge groups run serially (a parallel loop costs more than they save); a test hook </summary>
        internal static int ParallelFrom = 1 << 16;

        /// <summary> entries per block of a loop over a sorted range or an index range; a test hook (small blocks put many group borders in a small mesh) </summary>
        internal static int BlockSize = 1 << 13;

        /// <summary>
        /// body(b) for every block b in [0, blocks): one call directly for a single block, else in parallel (the blocks are
        /// disjoint ranges, each body writes its own slots)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void ForBlocks(int blocks, Action<int> body)
        {
            if (blocks == 1)
                body(0);
            else if (blocks > 1)
                gParallel.ForRangeCapped(blocks, body, 0);
        }

        /// <summary> the number of blocks of count entries when the work runs in parallel, 1 when it runs serially (fewer than ParallelFrom entries) </summary>
        internal static int Blocks(int count)
        {
            return (count < ParallelFrom) ? 1 : (count + BlockSize - 1) / BlockSize;
        }

        /// <summary> the entries per block when count entries are split into blocks (the last block can have fewer): block b is [b * Per, min(count, (b + 1) * Per)) </summary>
        internal static int Per(int count, int blocks)
        {
            return Math.Max(1, (count + blocks - 1) / blocks);
        }

        /// <summary>
        /// the undirected edges of n triangles, sorted: edgeKeys[k] is the edge (ExactMeshArrangement.EdgeKey), edgeTri[k] the
        /// triangle; equal edges are adjacent, in the order of their triangles. tri must be callable from several threads.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void GroupEdges(int n, Func<int, Index3i> tri, out long[] edgeKeys, out int[] edgeTri)
        {
            long[] keys = new long[3 * n];
            int[] items = new int[3 * n];
            int blocks = Blocks(3 * n);
            int per = Per(n, blocks);
            var blockMax = new long[blocks];
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int end = Math.Min(n, (b + 1) * per);
                long max = 0;
                for (int i = b * per; i < end; ++i) {
                    Index3i t = tri(i);
                    long k0 = ExactMeshArrangement.EdgeKey(t.a, t.b), k1 = ExactMeshArrangement.EdgeKey(t.b, t.c), k2 = ExactMeshArrangement.EdgeKey(t.c, t.a);
                    keys[3 * i] = k0;
                    keys[3 * i + 1] = k1;
                    keys[3 * i + 2] = k2;
                    items[3 * i] = items[3 * i + 1] = items[3 * i + 2] = i;
                    max = Math.Max(max, Math.Max(k0, Math.Max(k1, k2)));
                }
                blockMax[b] = max;
            });
            long maxKey = 0;
            foreach (long m in blockMax)
                maxKey = Math.Max(maxKey, m);
            if (blocks == 1)
                SortByKeySerial(keys, items);
            else
                SortByKeyParallel(keys, items, blocks, maxKey, monotoneItems: true);
            edgeKeys = keys;
            edgeTri = items;
        }

        /// <summary>
        /// sorts keys (non-negative) and items by the keys, stably (equal keys keep the order of their items): a radix
        /// sort by 11-bit digits, skipping the digits that are the same in all keys; in parallel from ParallelFrom entries
        /// on (the result is unique, so it does not depend on the blocks). When items is non-decreasing, the parallel path
        /// sorts in place and restores ascending item order within equal-key runs.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void SortByKey(long[] keysIn, int[] itemsIn)
        {
            int blocks = Blocks(keysIn.Length);
            if (blocks == 1) {
                SortByKeySerial(keysIn, itemsIn);
                return;
            }
            long max = 0;
            foreach (long k in keysIn)
                max = Math.Max(max, k);
            bool monotone = IsNonDecreasing(itemsIn, blocks);
            SortByKeyParallel(keysIn, itemsIn, blocks, max, monotone);
        }

        [MethodImpl(JitHints.Optimize)]
        static bool IsNonDecreasing(int[] items, int blocks)
        {
            int n = items.Length;
            if (n < 2)
                return true;
            int per = Per(n, blocks);
            int bad = 0;
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                if (Volatile.Read(ref bad) != 0)
                    return;
                int lo = b * per;
                int hi = Math.Min(n, (b + 1) * per);
                if (hi <= lo)
                    return;
                int prev = lo > 0 ? items[lo - 1] : items[lo];
                for (int i = lo; i < hi; ++i) {
                    int v = items[i];
                    if (v < prev) {
                        Volatile.Write(ref bad, 1);
                        return;
                    }
                    prev = v;
                }
            });
            return bad == 0;
        }

        /// <summary>
        /// the stable radix sort of one thread over the keys in the range [lo, hi): by digits of 8 bits for a small range, else of 11
        /// (a table of 256 or 2048 counters per pass costs as much as a few hundred entries), only the digits in which some keys
        /// differ; scratch (same range) is overwritten; the result is in keys, items; count has 2049 entries
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        static void SortRange(long[] keys, int[] items, long[] scratchKeys, int[] scratchItems, int lo, int hi, int[] count)
        {
            if (hi - lo < 2)
                return;
            int bits = (hi - lo < 4096) ? 8 : 11, digits = 1 << bits, mask = digits - 1;
            long differ = 0, first = keys[lo];
            for (int i = lo + 1; i < hi; ++i)
                differ |= keys[i] ^ first;
            long[] k = keys, k2 = scratchKeys;
            int[] it = items, it2 = scratchItems;
            for (int shift = 0; shift < 64; shift += bits) {
                // (a digit that all keys share: nothing to sort)
                if (((differ >> shift) & mask) == 0)
                    continue;
                Array.Clear(count, 0, digits + 1);
                for (int i = lo; i < hi; ++i)
                    count[(int)((k[i] >> shift) & mask) + 1]++;
                for (int d = 0; d < digits; ++d)
                    count[d + 1] += count[d];
                for (int i = lo; i < hi; ++i) {
                    int at = lo + count[(int)((k[i] >> shift) & mask)]++;
                    k2[at] = k[i];
                    it2[at] = it[i];
                }
                long[] tk = k; k = k2; k2 = tk;
                int[] ti = it; it = it2; it2 = ti;
            }
            if (k != keys) {
                Array.Copy(k, lo, keys, lo, hi - lo);
                Array.Copy(it, lo, items, lo, hi - lo);
            }
        }

        // Same stable radix sort over [lo, hi), but using 0-based scratch buffers of length >= (hi - lo).
        [MethodImpl(JitHints.Optimize)]
        static void SortRangeLocal(long[] keys, int[] items, long[] scratchKeys, int[] scratchItems, int lo, int hi, int[] count)
        {
            int len = hi - lo;
            if (len < 2)
                return;
            int bits = (len < 4096) ? 8 : 11, digits = 1 << bits, mask = digits - 1;
            long differ = 0, first = keys[lo];
            for (int i = lo + 1; i < hi; ++i)
                differ |= keys[i] ^ first;
            long[] k = keys, k2 = scratchKeys;
            int[] it = items, it2 = scratchItems;
            int kOff = lo, k2Off = 0;
            for (int shift = 0; shift < 64; shift += bits) {
                if (((differ >> shift) & mask) == 0)
                    continue;
                Array.Clear(count, 0, digits + 1);
                for (int i = 0; i < len; ++i)
                    count[(int)((k[kOff + i] >> shift) & mask) + 1]++;
                for (int d = 0; d < digits; ++d)
                    count[d + 1] += count[d];
                for (int i = 0; i < len; ++i) {
                    int at = k2Off + count[(int)((k[kOff + i] >> shift) & mask)]++;
                    k2[at] = k[kOff + i];
                    it2[at] = it[kOff + i];
                }
                long[] tk = k; k = k2; k2 = tk;
                int[] ti = it; it = it2; it2 = ti;
                int to = kOff; kOff = k2Off; k2Off = to;
            }
            if (k != keys) {
                Array.Copy(k, 0, keys, lo, len);
                Array.Copy(it, 0, items, lo, len);
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static void SortEqualKeyItems(long[] keys, int[] items, int lo, int hi)
        {
            int i = lo;
            while (i < hi) {
                long key = keys[i];
                int j = i + 1;
                while (j < hi && keys[j] == key)
                    ++j;
                int len = j - i;
                if (len == 2) {
                    if (items[i] > items[i + 1]) {
                        int tmp = items[i];
                        items[i] = items[i + 1];
                        items[i + 1] = tmp;
                    }
                } else if (len > 2 && len <= 16) {
                    for (int a = i + 1; a < j; ++a) {
                        int v = items[a];
                        int b = a - 1;
                        while (b >= i && items[b] > v) {
                            items[b + 1] = items[b];
                            --b;
                        }
                        items[b + 1] = v;
                    }
                } else if (len > 16) {
                    Array.Sort(items, i, len);
                }
                i = j;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static void SortByKeySerial(long[] keys, int[] items)
        {
            SortRange(keys, items, new long[keys.Length], new int[keys.Length], 0, keys.Length, new int[(1 << 11) + 1]);
        }

        const int Buckets = 256;
        const int MaxBucketScratch = 1_000_000;

        sealed class BucketScratch
        {
            public readonly int[] Count = new int[(1 << 11) + 1];
            public long[] Keys;
            public int[] Items;
        }

        [MethodImpl(JitHints.Optimize)]
        static void SortByKeyParallel(long[] keys, int[] items, int blocks, long maxKey, bool monotoneItems)
        {
            if (monotoneItems)
                SortByKeyParallelInPlace(keys, items, blocks, maxKey);
            else
                SortByKeyParallelStable(keys, items, blocks, maxKey);
        }

        // In-place parallel 256-bucket MSD partition (block classification in disjoint stripes, in-place block cycle permutation,
        // gap scatter for remainders/excess/tail), followed by per-bucket sort and equal-key ascending item sort.
        // For non-decreasing input items this produces the exact same unique order as a stable sort without allocating full
        // duplicate (keys, items) buffers.
        [MethodImpl(JitHints.Optimize)]
        static void SortByKeyParallelInPlace(long[] keys, int[] items, int blocks, long maxKey)
        {
            int n = keys.Length;
            if (n < 2)
                return;
            if (maxKey == 0)
                return;

            bool useHigh = (maxKey >> 32) > 0;
            ulong scale = useHigh
                ? (((ulong)Buckets << 32) / ((ulong)(maxKey >> 32) + 1))
                : (((ulong)Buckets << 32) / ((ulong)maxKey + 1));

            int B = (n >= (1 << 20)) ? 512 : 64;
            int numBlocks = n / B;
            if (numBlocks < 8) {
                SortByKeySerial(keys, items);
                return;
            }

            int tailStart = numBlocks * B;
            int tailLen = n - tailStart;
            long[] tailK = tailLen > 0 ? new long[tailLen] : Array.Empty<long>();
            int[] tailI = tailLen > 0 ? new int[tailLen] : Array.Empty<int>();
            if (tailLen > 0) {
                Array.Copy(keys, tailStart, tailK, 0, tailLen);
                Array.Copy(items, tailStart, tailI, 0, tailLen);
            }

            int stripes = Math.Min(blocks, Math.Min(16, Math.Max(1, Math.Min(Environment.ProcessorCount, numBlocks / 2))));
            var blockBucket = new short[numBlocks];
            var remK = new long[stripes][];
            var remI = new int[stripes][];
            var remCount = new int[stripes][];

            // Phase 1: parallel local block classification inside disjoint block stripes.
            gParallel.ForRange(stripes, () => (
                bufK: new long[Buckets * B],
                bufI: new int[Buckets * B],
                bufLen: new int[Buckets],
                curK: new long[B],
                curI: new int[B]
            ), (int s, (long[] bufK, int[] bufI, int[] bufLen, long[] curK, int[] curI) st) => {
                int sLo = (int)((long)s * numBlocks / stripes);
                int sHi = (int)((long)(s + 1) * numBlocks / stripes);
                long[] bufK = st.bufK;
                int[] bufI = st.bufI;
                int[] bufLen = st.bufLen;
                long[] curK = st.curK;
                int[] curI = st.curI;
                Array.Clear(bufLen, 0, Buckets);
                int writeBlock = sLo;
                for (int readBlock = sLo; readBlock < sHi; ++readBlock) {
                    int rOff = readBlock * B;
                    Array.Copy(keys, rOff, curK, 0, B);
                    Array.Copy(items, rOff, curI, 0, B);
                    for (int e = 0; e < B; ++e) {
                        long key = curK[e];
                        int d = useHigh
                            ? (int)(((ulong)(key >> 32) * scale) >> 32)
                            : (int)(((ulong)key * scale) >> 32);
                        int pos = d * B + bufLen[d];
                        bufK[pos] = key;
                        bufI[pos] = curI[e];
                        int len = ++bufLen[d];
                        if (len == B) {
                            int wOff = writeBlock * B;
                            Array.Copy(bufK, d * B, keys, wOff, B);
                            Array.Copy(bufI, d * B, items, wOff, B);
                            blockBucket[writeBlock++] = (short)d;
                            bufLen[d] = 0;
                        }
                    }
                }
                for (int b = writeBlock; b < sHi; ++b)
                    blockBucket[b] = -1;

                int totalRem = 0;
                for (int d = 0; d < Buckets; ++d)
                    totalRem += bufLen[d];
                var rk = totalRem > 0 ? new long[totalRem] : Array.Empty<long>();
                var ri = totalRem > 0 ? new int[totalRem] : Array.Empty<int>();
                var rc = new int[Buckets];
                Array.Copy(bufLen, rc, Buckets);
                int dst = 0;
                for (int d = 0; d < Buckets; ++d) {
                    int len = bufLen[d];
                    if (len > 0) {
                        Array.Copy(bufK, d * B, rk, dst, len);
                        Array.Copy(bufI, d * B, ri, dst, len);
                        dst += len;
                    }
                }
                remK[s] = rk;
                remI[s] = ri;
                remCount[s] = rc;
            });

            // Phase 2: bucket totals, in-place block cycle permutation, and gap scatter.
            var fullBlocks = new int[Buckets];
            for (int m = 0; m < numBlocks; ++m) {
                int d = blockBucket[m];
                if (d >= 0)
                    fullBlocks[d]++;
            }
            var tailCount = new int[Buckets];
            for (int i = 0; i < tailLen; ++i) {
                long key = tailK[i];
                int d = useHigh
                    ? (int)(((ulong)(key >> 32) * scale) >> 32)
                    : (int)(((ulong)key * scale) >> 32);
                tailCount[d]++;
            }

            var start = new int[Buckets + 1];
            int running = 0;
            for (int d = 0; d < Buckets; ++d) {
                start[d] = running;
                int totalD = fullBlocks[d] * B + tailCount[d];
                for (int s = 0; s < stripes; ++s)
                    totalD += remCount[s][d];
                running += totalD;
            }
            start[Buckets] = running;

            var firstAligned = new int[Buckets];
            var avail = new int[Buckets];
            var excessCount = new int[Buckets];
            for (int d = 0; d < Buckets; ++d) {
                firstAligned[d] = (start[d] + B - 1) / B;
                int endAligned = start[d + 1] / B;
                avail[d] = Math.Max(0, endAligned - firstAligned[d]);
                if (fullBlocks[d] > avail[d])
                    excessCount[d] = fullBlocks[d] - avail[d];
            }

            var excessK = new List<long[]>();
            var excessI = new List<int[]>();
            var excessD = new List<int>();
            for (int m = 0; m < numBlocks; ++m) {
                int d = blockBucket[m];
                if (d >= 0 && excessCount[d] > 0) {
                    var ek = new long[B];
                    var ei = new int[B];
                    Array.Copy(keys, m * B, ek, 0, B);
                    Array.Copy(items, m * B, ei, 0, B);
                    excessK.Add(ek);
                    excessI.Add(ei);
                    excessD.Add(d);
                    blockBucket[m] = -1;
                    fullBlocks[d]--;
                    excessCount[d]--;
                }
            }

            var bLo = new int[Buckets];
            var bHi = new int[Buckets];
            var cur = new int[Buckets];
            for (int d = 0; d < Buckets; ++d) {
                bLo[d] = firstAligned[d];
                bHi[d] = firstAligned[d] + fullBlocks[d];
                cur[d] = bLo[d];
            }

            // True cycle-chasing permutation: each displaced block is copied twice (out once, into its final slot once).
            var tmpK = new long[B];
            var tmpI = new int[B];
            var swapK = new long[B];
            var swapI = new int[B];
            for (int m = 0; m < numBlocks; ++m) {
                int d = blockBucket[m];
                if (d < 0 || (m >= bLo[d] && m < bHi[d]))
                    continue;
                int mOff = m * B;
                Array.Copy(keys, mOff, tmpK, 0, B);
                Array.Copy(items, mOff, tmpI, 0, B);
                blockBucket[m] = -1;
                while (d >= 0) {
                    int dst = cur[d];
                    while (dst < bHi[d] && blockBucket[dst] == d)
                        dst++;
                    cur[d] = dst + 1;
                    int dstOff = dst * B;
                    int nextD = blockBucket[dst];
                    if (nextD >= 0) {
                        Array.Copy(keys, dstOff, swapK, 0, B);
                        Array.Copy(items, dstOff, swapI, 0, B);
                    }
                    Array.Copy(tmpK, 0, keys, dstOff, B);
                    Array.Copy(tmpI, 0, items, dstOff, B);
                    blockBucket[dst] = (short)d;
                    if (nextD < 0)
                        break;
                    var tk = tmpK; tmpK = swapK; swapK = tk;
                    var ti = tmpI; tmpI = swapI; swapI = ti;
                    d = nextD;
                }
            }

            var gap1Pos = new int[Buckets];
            var gap1End = new int[Buckets];
            var gap2Pos = new int[Buckets];
            var gap2End = new int[Buckets];
            for (int d = 0; d < Buckets; ++d) {
                if (fullBlocks[d] == 0) {
                    gap1Pos[d] = gap1End[d] = start[d];
                    gap2Pos[d] = start[d];
                    gap2End[d] = start[d + 1];
                } else {
                    gap1Pos[d] = start[d];
                    gap1End[d] = bLo[d] * B;
                    gap2Pos[d] = bHi[d] * B;
                    gap2End[d] = start[d + 1];
                }
            }

            // Scatter remainders, excess blocks, and tail into each bucket's two gaps.
            for (int s = 0; s < stripes; ++s) {
                long[] rk = remK[s];
                int[] ri = remI[s];
                int[] rc = remCount[s];
                int src = 0;
                for (int d = 0; d < Buckets; ++d) {
                    int len = rc[d];
                    if (len == 0)
                        continue;
                    int take1 = Math.Min(len, gap1End[d] - gap1Pos[d]);
                    if (take1 > 0) {
                        Array.Copy(rk, src, keys, gap1Pos[d], take1);
                        Array.Copy(ri, src, items, gap1Pos[d], take1);
                        gap1Pos[d] += take1;
                        src += take1;
                        len -= take1;
                    }
                    if (len > 0) {
                        Array.Copy(rk, src, keys, gap2Pos[d], len);
                        Array.Copy(ri, src, items, gap2Pos[d], len);
                        gap2Pos[d] += len;
                        src += len;
                    }
                }
            }
            for (int e = 0; e < excessK.Count; ++e) {
                int d = excessD[e];
                long[] ek = excessK[e];
                int[] ei = excessI[e];
                int src = 0, len = B;
                int take1 = Math.Min(len, gap1End[d] - gap1Pos[d]);
                if (take1 > 0) {
                    Array.Copy(ek, src, keys, gap1Pos[d], take1);
                    Array.Copy(ei, src, items, gap1Pos[d], take1);
                    gap1Pos[d] += take1;
                    src += take1;
                    len -= take1;
                }
                if (len > 0) {
                    Array.Copy(ek, src, keys, gap2Pos[d], len);
                    Array.Copy(ei, src, items, gap2Pos[d], len);
                    gap2Pos[d] += len;
                }
            }
            for (int i = 0; i < tailLen; ++i) {
                long key = tailK[i];
                int d = useHigh
                    ? (int)(((ulong)(key >> 32) * scale) >> 32)
                    : (int)(((ulong)key * scale) >> 32);
                int at = gap1Pos[d] < gap1End[d] ? gap1Pos[d]++ : gap2Pos[d]++;
                keys[at] = key;
                items[at] = tailI[i];
            }

            // Release temporary partition buffers before sorting buckets.
            remK = null;
            remI = null;
            remCount = null;
            blockBucket = null;
            excessK = null;
            excessI = null;
            excessD = null;
            tailK = null;
            tailI = null;

            // Phase 3: parallel per-bucket sort + ascending items within equal-key runs.
            gParallel.ForRange(Buckets, () => new BucketScratch(), [MethodImpl(JitHints.Optimize)] (int d, BucketScratch local) => {
                int lo = start[d], hi = start[d + 1];
                int len = hi - lo;
                if (len < 2)
                    return;
                if (len <= MaxBucketScratch) {
                    if (local.Keys == null || local.Keys.Length < len) {
                        local.Keys = new long[len];
                        local.Items = new int[len];
                    }
                    SortRangeLocal(keys, items, local.Keys, local.Items, lo, hi, local.Count);
                } else {
                    Array.Sort(keys, items, lo, len);
                }
                SortEqualKeyItems(keys, items, lo, hi);
            });
        }

        // The out-of-place stable parallel sort (used when input items are not guaranteed non-decreasing): the keys are cut
        // into Buckets ranges of their high part (key >> 32, scaled to its maximum), moved there by a stable partition, and
        // each bucket is then sorted on its own by the serial radix sort.
        [MethodImpl(JitHints.Optimize)]
        static void SortByKeyParallelStable(long[] keys, int[] items, int blocks, long maxKey)
        {
            int n = keys.Length;
            int per = Per(n, blocks);
            // bucket of a key: floor(high * scale / 2^32), at most Buckets - 1 for high <= maxHigh
            ulong scale = ((ulong)Buckets << 32) / ((ulong)(maxKey >> 32) + 1);
            long[] k2 = new long[n];
            int[] i2 = new int[n];
            var count = new int[blocks * Buckets];
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => HistogramBuckets(keys, count, b * Buckets, b * per, Math.Min(n, (b + 1) * per), scale));
            var start = new int[Buckets + 1];
            int running = 0;
            for (int d = 0; d < Buckets; ++d) {
                start[d] = running;
                for (int b = 0; b < blocks; ++b) {
                    int c = count[b * Buckets + d];
                    count[b * Buckets + d] = running;
                    running += c;
                }
            }
            start[Buckets] = running;
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => ScatterBuckets(keys, items, k2, i2, count, b * Buckets, b * per, Math.Min(n, (b + 1) * per), scale));
            // (each bucket sorted on its own: from the partition (k2, i2) with the old arrays as scratch, the result back in them)
            gParallel.ForRange(Buckets, () => new int[(1 << 11) + 1], [MethodImpl(JitHints.Optimize)] (int d, int[] local) => {
                int lo = start[d], hi = start[d + 1];
                if (hi - lo < 2) {
                    Array.Copy(k2, lo, keys, lo, hi - lo);
                    Array.Copy(i2, lo, items, lo, hi - lo);
                    return;
                }
                SortRange(k2, i2, keys, items, lo, hi, local);
                Array.Copy(k2, lo, keys, lo, hi - lo);
                Array.Copy(i2, lo, items, lo, hi - lo);
            });
        }

        [MethodImpl(JitHints.Optimize)]
        static void HistogramBuckets(long[] keys, int[] count, int o, int lo, int hi, ulong scale)
        {
            Array.Clear(count, o, Buckets);
            for (int i = lo; i < hi; ++i)
                count[o + (int)(((ulong)(keys[i] >> 32) * scale) >> 32)]++;
        }

        [MethodImpl(JitHints.Optimize)]
        static void ScatterBuckets(long[] keysFrom, int[] itemsFrom, long[] keysTo, int[] itemsTo, int[] offsets, int o, int lo, int hi, ulong scale)
        {
            for (int i = lo; i < hi; ++i) {
                long key = keysFrom[i];
                int at = offsets[o + (int)(((ulong)(key >> 32) * scale) >> 32)]++;
                keysTo[at] = key;
                itemsTo[at] = itemsFrom[i];
            }
        }

        // ---- union-find over int slots: the root of a class is its smallest member -----------------------------------------

        /// <summary> parent[i] = i </summary>
        internal static int[] NewForest(int count)
        {
            int[] parent = new int[count];
            for (int k = 0; k < parent.Length; ++k)
                parent[k] = k;
            return parent;
        }

        /// <summary> the root of x, halving the path (the writes only point a slot at one of its ancestors, so concurrent finds and unions stay correct) </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int Find(int[] parent, int x)
        {
            while (true) {
                int p = Volatile.Read(ref parent[x]);
                if (p == x)
                    return x;
                int gp = Volatile.Read(ref parent[p]);
                if (gp != p)
                    parent[x] = gp;
                x = gp;
            }
        }

        /// <summary>
        /// joins the classes of x and y, linking the larger root under the smaller one: whatever the order of the unions, a
        /// class ends with its smallest member as root. atomic: safe against concurrent unions (compare-and-swap on the root
        /// being linked); not atomic: for one thread
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void Union(int[] parent, int x, int y, bool atomic)
        {
            while (true) {
                x = Find(parent, x);
                y = Find(parent, y);
                if (x == y)
                    return;
                if (x < y) {
                    int t = x; x = y; y = t;
                }
                // (x > y: x goes under y)
                if (atomic == false) {
                    parent[x] = y;
                    return;
                }
                if (Interlocked.CompareExchange(ref parent[x], y, x) == x)
                    return;
            }
        }

        /// <summary>
        /// Numbers the classes of the forest in the order of their roots: vids[s] is the number of the class of slot s, rootSlot[v]
        /// the root (the smallest slot) of class v; returns the number of classes. Slots are numbered by their first appearance in
        /// slot order, as a serial scan would number them, because the root is the smallest slot of its class.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int NumberClasses(int[] parent, out int[] vids, out int[] rootSlot)
        {
            int slots = parent.Length;
            int blocks = Blocks(slots), per = Per(slots, blocks);
            int[] start = new int[blocks + 1];
            // (the roots of each block, then their numbers by a prefix sum over the blocks)
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int c = 0, end = Math.Min(slots, (b + 1) * per);
                for (int s = b * per; s < end; ++s)
                    if (parent[s] == s)
                        c++;
                start[b + 1] = c;
            });
            for (int b = 0; b < blocks; ++b)
                start[b + 1] += start[b];
            int classes = start[blocks];
            int[] numbers = new int[slots], roots = new int[classes];
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int next = start[b], end = Math.Min(slots, (b + 1) * per);
                for (int s = b * per; s < end; ++s)
                    if (parent[s] == s) {
                        numbers[s] = next;
                        roots[next++] = s;
                    }
            });
            // (the roots keep their numbers, the others read the number of their root)
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int end = Math.Min(slots, (b + 1) * per);
                for (int s = b * per; s < end; ++s)
                    if (parent[s] != s)
                        numbers[s] = numbers[Find(parent, s)];
            });
            vids = numbers;
            rootSlot = roots;
            return classes;
        }

        /// <summary>
        /// The points of the triangles in the order of their ids: used is the list of the point ids that a triangle has, usedIndex
        /// (size pointCount) the position of a point in it, -1 for a point that no triangle has. (Marks written by several tasks
        /// are all the same value.)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static List<int> UsedPoints(List<Index3i> tris, int pointCount, out int[] usedIndex)
        {
            int n = tris.Count;
            usedIndex = new int[pointCount];
            int blocks = Blocks(3 * n), per = Per(n, blocks);
            int[] mark = usedIndex;
            ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int end = Math.Min(n, (b + 1) * per);
                for (int t = b * per; t < end; ++t) {
                    Index3i f = tris[t];
                    mark[f.a] = 1;
                    mark[f.b] = 1;
                    mark[f.c] = 1;
                }
            });
            var used = new List<int>();
            for (int p = 0; p < pointCount; ++p) {
                if (usedIndex[p] != 0) {
                    usedIndex[p] = used.Count;
                    used.Add(p);
                } else {
                    usedIndex[p] = -1;
                }
            }
            return used;
        }
    }
}
