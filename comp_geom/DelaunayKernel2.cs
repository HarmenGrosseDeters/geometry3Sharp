// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
#if NETCOREAPP3_0_OR_GREATER
using System.Numerics;
#endif
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The incremental Delaunay kernel of the 2D mesher: Bowyer-Watson insertion (Bowyer 1981, Watson 1981) into a
    /// triangulation closed by ghost triangles with one vertex at infinity (Cheng, Dey, Shewchuk, "Delaunay Mesh
    /// Generation", 2012, chapter 3), points ordered by biased randomized insertion rounds (Amenta, Choi, Rote 2003)
    /// along a Hilbert curve, located by a visibility walk (Devillers, Pion, Teillaud 2002) from the last insertion.
    /// All decisions use the exact predicates; no coordinate is invented (no supertriangle).
    /// </summary>
    /// <remarks>
    /// Storage: triangle t has vertices V[3t..3t+2], counter-clockwise for a real triangle. Half-edge 3t+k runs from
    /// V[3t+k] to V[3t+(k+1)%3]; H[e] is its twin. Ghost triangles carry the vertex <see cref="Infinite"/>; a ghost
    /// (a, b, inf) lies on the outer side of the hull edge from a to b (the interior is to its right). The number of
    /// triangles, ghosts included, is 2 (vertices) - 2 at all times, so a cavity of k triangles is replaced by k + 2; only
    /// a vertex deletion (DelaunayKernel2.Deletion.cs) frees slots, two, by moving the last slots into them.
    /// </remarks>
    internal sealed partial class DelaunayKernel2
    {
        /// <summary> coordinates per vertex; vertices are numbered in insertion order </summary>
        internal Vector2d[] Pts;
        /// <summary> per vertex: its input index </summary>
        internal readonly int[] Input;
        internal readonly int N;
        /// <summary> the vertex at infinity: N </summary>
        internal readonly int Infinite;
        internal int[] V, H;
        internal int TriangleSlots;
        /// <summary> per vertex: the vertex it became (itself, or the first inserted one with equal coordinates); -1 if not inserted </summary>
        internal readonly int[] Vertex;
        /// <summary> per vertex: the smallest input index with its coordinates (the identity reported to the caller) </summary>
        internal readonly int[] Representative;

        int[] mark, startAt, stack, cavity;
        int stamp, hint = -1;

        /// <summary> the triangle the next point location starts from (a live triangle near the point, eg the one that holds it): the
        /// walk is then short. A ghost is replaced by the real triangle across its hull edge (LocatePoint would start a ghost hint far
        /// away, at the first real slot). For a point strictly inside a triangle the walk ends there whatever the start; on an edge or a
        /// vertex, or outside the hull, the triangle (or ghost) reached depends on the start, and the insertion's slot layout with it </summary>
        internal void LocateHint(int t)
        {
            if (t < 0 || t >= TriangleSlots) return;
            if (IsGhost(t)) {
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    if (V[e] != Infinite && V[Next(e)] != Infinite) { t = H[e] / 3; break; }
                }
                if (IsGhost(t)) return;
            }
            hint = t;
        }
        /// <summary> on a failure: a vertex where it was found (the point being inserted, or a vertex of the defect) </summary>
        internal int FailureVertex = -1;
        uint walkState = 2463534242;
        /// <summary> for tests: inspect or seed the walk PRNG state to verify invariance of canonicalized operations </summary>
        internal uint WalkStateForTests { get => walkState; set => walkState = value; }
        /// <summary> triangles visited by the location walks (of the input points and of InsertPoint): a measure of locality </summary>
        internal long WalkSteps;

        /// <param name="x">coordinates in insertion order</param>
        /// <param name="y">coordinates in insertion order</param>
        /// <param name="input">the input index of each point</param>
        internal DelaunayKernel2(double[] x, double[] y, int[] input)
            : this(PackPoints(x, y), input, InitVertex(x.Length), InitRepresentative(input))
        {
        }

        internal DelaunayKernel2(Vector2d[] pts, int[] input)
            : this(pts, input, InitVertex(pts.Length), InitRepresentative(input))
        {
        }

        static Vector2d[] PackPoints(double[] x, double[] y)
        {
            int n = x.Length;
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) pts[i] = new Vector2d(x[i], y[i]);
            return pts;
        }

        static int[] InitVertex(int n) { var v = new int[n]; for (int i = 0; i < n; ++i) v[i] = -1; return v; }
        static int[] InitRepresentative(int[] input) { var r = new int[input.Length]; Array.Copy(input, r, input.Length); return r; }

        internal DelaunayKernel2(Vector2d[] pts, int[] input, int[] vertex, int[] representative)
        {
            Pts = pts; Input = input; N = pts.Length; Infinite = N;
            Vertex = vertex;
            Representative = representative;
            int capacity = Math.Max(4, 2 * N);
            V = new int[3 * capacity];
            H = new int[3 * capacity];
            mark = new int[capacity];
            startAt = new int[N + 1];
            stack = new int[64];
            cavity = new int[64];
        }

        internal DelaunayKernel2(Vector2d[] pts, int[] input, int[] vertex, int[] representative,
            int[] v, int[] h, int triangleSlots)
        {
            Pts = pts; Input = input; N = pts.Length; Infinite = N;
            Vertex = vertex;
            Representative = representative;
            V = v;
            H = h;
            TriangleSlots = triangleSlots;
        }

        internal void EnsureMark()
        {
            int needed = Math.Max(4, V.Length / 3);
            if (mark == null || mark.Length < needed) {
                mark = new int[needed];
                stamp = 0;
            }
        }

        void EnsureStartAt()
        {
            if (startAt == null || startAt.Length <= N)
                startAt = new int[N + 1];
        }

        void EnsureStartAt(int minCount)
        {
            if (startAt == null || startAt.Length < minCount)
                startAt = new int[minCount];
        }

        internal bool IsGhost(int t) => V[3 * t] == Infinite || V[3 * t + 1] == Infinite || V[3 * t + 2] == Infinite;

        int Orient(int a, int b, int c) => ExactPredicates.Orient2d(Pts[a], Pts[b], Pts[c]);

        // ---------------------------------------------------------------- insertion order

        const int RadixThreshold = 128;

        /// <summary>
        /// The insertion order: rounds of geometrically growing size chosen by a hash of the index (BRIO), each round sorted
        /// along a Hilbert curve on a 2^16 grid over the coordinate ranks. The order only affects speed, never the result
        /// (ties are canonicalized afterwards), so floating-point rounding in the keys decides nothing.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] InsertionOrder(double[] x, double[] y)
        {
            int n = x.Length;
            if (n == 0) return new int[0];
            if (n == 1) return new int[] { 0 };
            if (n >= RadixThreshold) return InsertionOrderRadix(x, y);
            return InsertionOrderSmall(x, y);
        }

        /// <summary>
        /// Overload for callers that already hold a <see cref="Vector2d"/> array (avoids allocating temporary x/y arrays).
        /// Produces the exact same element-for-element order as <see cref="InsertionOrder(double[], double[])"/>.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] InsertionOrder(Vector2d[] points)
        {
            int n = points.Length;
            if (n == 0) return new int[0];
            if (n == 1) return new int[] { 0 };
            if (n >= RadixThreshold) return InsertionOrderRadix(points);
            var x = new double[n];
            var y = new double[n];
            for (int i = 0; i < n; ++i) { x[i] = points[i].x; y[i] = points[i].y; }
            return InsertionOrderSmall(x, y);
        }

        [MethodImpl(JitHints.Optimize)]
        internal static int[] InsertionOrderSmall(double[] x, double[] y)
        {
            int n = x.Length;
            var order = new int[n];
            // The curve runs over the ranks of the coordinates, not the coordinates: every column and row of the grid then holds
            // about as many points, whatever the distribution (clusters, outliers, many scales), and no floating-point division
            // can overflow. Equal coordinates get equal ranks, so the keys do not depend on how a sort breaks ties.
            var gx = GridRanksSmall(x);
            var gy = GridRanksSmall(y);
            int levels = 0;
            while ((1 << levels) < n && levels < 30) ++levels;
            var keys = new long[n];
            for (int i = 0; i < n; ++i) {
                long hilbert = HilbertIndex(gx[i], gy[i]);
                // round: the number of trailing zeros of a hash, so round r holds about n / 2^(r+1) points; larger rounds go last
                int r = TrailingZeroCap(Mix((ulong)i), levels);
                keys[i] = ((long)(levels - r) << 32) | hilbert;
                order[i] = i;
            }
            Array.Sort(keys, order);
            SortTies(keys, order);
            return order;
        }

        /// <summary>
        /// Linear-time radix implementation of <see cref="InsertionOrder(double[], double[])"/>, element-for-element
        /// identical to <see cref="InsertionOrderSmall"/> (internal so tests verify small edge cases directly through the
        /// radix path). Uses bit-aligned MSD radix sorting for coordinate ranks and BRIO-bucketed packed-ulong sorting for
        /// Hilbert keys, reusing a single pair of ping-pong buffers across all three sorts.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] InsertionOrderRadix(double[] x, double[] y)
        {
            int n = x.Length;
            if (n == 0) return new int[0];
            if (n == 1) return new int[] { 0 };
            var keysA = new ulong[n];
            var keysB = new ulong[n];
            var idxA = new int[n];
            var idxB = new int[n];
            var countBuf = new int[MsdCountBufLength];
            var offsetBuf = new int[256];
            var gx = new ushort[n];
            var gy = new ushort[n];
            GridRanksMsd(x, gx, keysA, keysB, idxA, idxB, countBuf, offsetBuf);
            GridRanksMsd(y, gy, keysA, keysB, idxA, idxB, countBuf, offsetBuf);
            return InsertionOrderFromRanks(n, gx, gy, keysA, keysB, idxA, idxB, countBuf, offsetBuf);
        }

        /// <summary>
        /// Count-buffer length for 64-bit MSD radix sorting (level 0 holds BRIO round counts; recursion levels 1..8 use
        /// 256 slots each since every level lowers maxTopBit by at least 8).
        /// </summary>
        internal const int MsdCountBufLength = 9 * 256;

        /// <summary>
        /// The grid ranks of a point set (the first two radix sorts of <see cref="InsertionOrderRadix(double[], double[])"/>) together with
        /// the points in lexicographic (x, y) order, which the second sort leaves behind for free: the x sort starts from the y order and is
        /// stable. A caller that only needs the order (the near-point prefilter of the constrained mesher) reads <see cref="Lex"/>, and when
        /// the coordinates stay as they are, <see cref="InsertionOrder"/> finishes the insertion order without sorting again
        /// (element for element the order of <see cref="InsertionOrder(double[], double[])"/>; the ranks do not depend on the order of ties).
        /// After <see cref="InsertionOrder"/> the <see cref="Lex"/> array is reused as scratch.
        /// </summary>
        internal sealed class RankedPoints
        {
            internal readonly int[] Lex;
            readonly int n;
            readonly ushort[] gx, gy;
            ulong[] keysA, keysB;
            int[] idxA, idxB, hist;

            internal RankedPoints(double[] x, double[] y)
            {
                n = x.Length;
                keysA = new ulong[n]; keysB = new ulong[n];
                idxA = new int[n]; idxB = new int[n];
                hist = new int[MsdCountBufLength];
                gx = new ushort[n]; gy = new ushort[n];
                int[] byY = GridRanksRadix(y, gy, keysA, keysB, idxA, idxB, hist);
                Lex = GridRanksRadixFrom(x, byY, gx, keysA, keysB, idxA, idxB, hist);
            }

            /// <summary> the insertion order of the points these ranks were computed from (they must be unchanged) </summary>
            internal int[] InsertionOrder() => InsertionOrderFromRanks(n, gx, gy, keysA, keysB, idxA, idxB, hist, new int[256]);
        }

        /// <summary> true when <see cref="RankedPoints"/> applies: the radix path (<see cref="InsertionOrder(double[], double[])"/> takes it too) </summary>
        internal static bool UsesRadixOrder(int n) => n >= RadixThreshold;

        [MethodImpl(JitHints.Optimize)]
        static int[] GridRanksRadixFrom(double[] v, int[] initial, ushort[] grid, ulong[] keysA, ulong[] keysB, int[] idxA, int[] idxB, int[] hist)
        {
            int n = v.Length;
            Array.Clear(hist, 0, 8 * 256);
            for (int i = 0; i < n; ++i) {
                int j = initial[i];   // (initial may be idxA itself: index i is read before it is written)
                ulong k = DoubleToSortableKey(v[j]);
                keysA[i] = k;
                idxA[i] = j;
                ++hist[(int)(k & 0xFF)];
                ++hist[256 + (int)((k >> 8) & 0xFF)];
                ++hist[512 + (int)((k >> 16) & 0xFF)];
                ++hist[768 + (int)((k >> 24) & 0xFF)];
                ++hist[1024 + (int)((k >> 32) & 0xFF)];
                ++hist[1280 + (int)((k >> 40) & 0xFF)];
                ++hist[1536 + (int)((k >> 48) & 0xFF)];
                ++hist[1792 + (int)(k >> 56)];
            }
            return RadixSortAndRank(n, grid, keysA, keysB, idxA, idxB, hist);
        }

        [MethodImpl(JitHints.Optimize)]
        static int[] InsertionOrderRadix(Vector2d[] points)
        {
            int n = points.Length;
            var keysA = new ulong[n];
            var keysB = new ulong[n];
            var idxA = new int[n];
            var idxB = new int[n];
            var countBuf = new int[MsdCountBufLength];
            var offsetBuf = new int[256];
            var gx = new ushort[n];
            var gy = new ushort[n];
            GridRanksMsd(points, true, gx, keysA, keysB, idxA, idxB, countBuf, offsetBuf);
            GridRanksMsd(points, false, gy, keysA, keysB, idxA, idxB, countBuf, offsetBuf);
            return InsertionOrderFromRanks(n, gx, gy, keysA, keysB, idxA, idxB, countBuf, offsetBuf);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int TopBit64(ulong x)
        {
            int bit = 0;
            if ((x >> 32) != 0) { x >>= 32; bit += 32; }
            if ((x >> 16) != 0) { x >>= 16; bit += 16; }
            if ((x >> 8) != 0) { x >>= 8; bit += 8; }
            if ((x >> 4) != 0) { x >>= 4; bit += 4; }
            if ((x >> 2) != 0) { x >>= 2; bit += 2; }
            if ((x >> 1) != 0) { bit += 1; }
            return bit;
        }

        [MethodImpl(JitHints.Optimize)]
        static void MsdSortKeysIdx(ulong[] kA, int[] iA, ulong[] kB, int[] iB, int lo, int hi, int maxTopBit, bool srcIsA, int depth, int[] countBuf, int[] offsetBuf)
        {
            int len = hi - lo;
            ulong[] sK = srcIsA ? kA : kB;
            int[] sI = srcIsA ? iA : iB;
            if (len <= 48) {
                if (!srcIsA) {
                    for (int i = lo; i < hi; ++i) { kA[i] = sK[i]; iA[i] = sI[i]; }
                }
                for (int i = lo + 1; i < hi; ++i) {
                    ulong kv = kA[i]; int iv = iA[i];
                    int j = i - 1;
                    while (j >= lo && kA[j] > kv) { kA[j + 1] = kA[j]; iA[j + 1] = iA[j]; --j; }
                    kA[j + 1] = kv; iA[j + 1] = iv;
                }
                return;
            }
            ulong k0 = sK[lo], diff = 0;
            for (int i = lo + 1; i < hi; ++i) diff |= (sK[i] ^ k0);
            if (diff == 0) {
                if (!srcIsA) { Array.Copy(sK, lo, kA, lo, len); Array.Copy(sI, lo, iA, lo, len); }
                return;
            }
            int topBit = TopBit64(diff);
            if (topBit > maxTopBit) topBit = maxTopBit;
            int shift = topBit >= 7 ? topBit - 7 : 0;

            int cBase = depth << 8;
            Array.Clear(countBuf, cBase, 256);
            for (int i = lo; i < hi; ++i) ++countBuf[cBase + (int)((sK[i] >> shift) & 0xFF)];
            int sum = lo;
            for (int k = 0; k < 256; ++k) { offsetBuf[k] = sum; sum += countBuf[cBase + k]; }
            ulong[] dK = srcIsA ? kB : kA;
            int[] dI = srcIsA ? iB : iA;
            for (int i = lo; i < hi; ++i) {
                ulong kv = sK[i];
                int pos = offsetBuf[(int)((kv >> shift) & 0xFF)]++;
                dK[pos] = kv;
                dI[pos] = sI[i];
            }
            int cur = lo;
            bool nextSrcIsA = !srcIsA;
            for (int k = 0; k < 256; ++k) {
                int c = countBuf[cBase + k];
                if (c == 1) {
                    if (!nextSrcIsA) { kA[cur] = dK[cur]; iA[cur] = dI[cur]; }
                } else if (c > 1) {
                    if (shift == 0) {
                        if (!nextSrcIsA) { Array.Copy(dK, cur, kA, cur, c); Array.Copy(dI, cur, iA, cur, c); }
                    } else {
                        MsdSortKeysIdx(kA, iA, kB, iB, cur, cur + c, shift - 1, nextSrcIsA, depth + 1, countBuf, offsetBuf);
                    }
                }
                cur += c;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        internal static void MsdSortUlong(ulong[] a, ulong[] b, int lo, int hi, int maxTopBit, bool srcIsA, int depth, int[] countBuf, int[] offsetBuf)
        {
            int len = hi - lo;
            ulong[] s = srcIsA ? a : b;
            if (len <= 48) {
                if (!srcIsA) {
                    for (int i = lo; i < hi; ++i) a[i] = s[i];
                }
                for (int i = lo + 1; i < hi; ++i) {
                    ulong v = a[i];
                    int j = i - 1;
                    while (j >= lo && a[j] > v) { a[j + 1] = a[j]; --j; }
                    a[j + 1] = v;
                }
                return;
            }
            ulong k0 = s[lo], diff = 0;
            for (int i = lo + 1; i < hi; ++i) diff |= (s[i] ^ k0);
            if (diff == 0) {
                if (!srcIsA) Array.Copy(s, lo, a, lo, len);
                return;
            }
            int topBit = TopBit64(diff);
            if (topBit > maxTopBit) topBit = maxTopBit;
            int shift = topBit >= 7 ? topBit - 7 : 0;

            int cBase = depth << 8;
            Array.Clear(countBuf, cBase, 256);
            for (int i = lo; i < hi; ++i) ++countBuf[cBase + (int)((s[i] >> shift) & 0xFF)];
            int sum = lo;
            for (int k = 0; k < 256; ++k) { offsetBuf[k] = sum; sum += countBuf[cBase + k]; }
            ulong[] d = srcIsA ? b : a;
            for (int i = lo; i < hi; ++i) {
                ulong v = s[i];
                d[offsetBuf[(int)((v >> shift) & 0xFF)]++] = v;
            }
            int cur = lo;
            bool nextSrcIsA = !srcIsA;
            for (int k = 0; k < 256; ++k) {
                int c = countBuf[cBase + k];
                if (c == 1) {
                    if (!nextSrcIsA) a[cur] = d[cur];
                } else if (c > 1) {
                    if (shift == 0) {
                        if (!nextSrcIsA) Array.Copy(d, cur, a, cur, c);
                    } else {
                        MsdSortUlong(a, b, cur, cur + c, shift - 1, nextSrcIsA, depth + 1, countBuf, offsetBuf);
                    }
                }
                cur += c;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static void GridRanksMsd(Vector2d[] pts, bool useX, ushort[] grid, ulong[] kA, ulong[] kB, int[] iA, int[] iB, int[] countBuf, int[] offsetBuf)
        {
            int n = pts.Length;
            ulong k0 = DoubleToSortableKey(useX ? pts[0].x : pts[0].y), diff = 0;
            kA[0] = k0;
            if (useX) {
                for (int i = 1; i < n; ++i) { ulong k = DoubleToSortableKey(pts[i].x); diff |= (k ^ k0); kA[i] = k; }
            } else {
                for (int i = 1; i < n; ++i) { ulong k = DoubleToSortableKey(pts[i].y); diff |= (k ^ k0); kA[i] = k; }
            }
            GridRanksMsdFinish(n, diff, grid, kA, kB, iA, iB, countBuf, offsetBuf);
        }

        [MethodImpl(JitHints.Optimize)]
        static void GridRanksMsd(double[] v, ushort[] grid, ulong[] kA, ulong[] kB, int[] iA, int[] iB, int[] countBuf, int[] offsetBuf)
        {
            int n = v.Length;
            ulong k0 = DoubleToSortableKey(v[0]), diff = 0;
            kA[0] = k0;
            for (int i = 1; i < n; ++i) { ulong k = DoubleToSortableKey(v[i]); diff |= (k ^ k0); kA[i] = k; }
            GridRanksMsdFinish(n, diff, grid, kA, kB, iA, iB, countBuf, offsetBuf);
        }

        [MethodImpl(JitHints.Optimize)]
        static void GridRanksMsdFinish(int n, ulong diff, ushort[] grid, ulong[] kA, ulong[] kB, int[] iA, int[] iB, int[] countBuf, int[] offsetBuf)
        {
            if (diff == 0) { Array.Clear(grid, 0, n); return; }
            int topBit = TopBit64(diff);
            int shift = topBit >= 7 ? topBit - 7 : 0;
            Array.Clear(countBuf, 0, 256);
            for (int i = 0; i < n; ++i) ++countBuf[(int)((kA[i] >> shift) & 0xFF)];
            int sum = 0;
            for (int k = 0; k < 256; ++k) { offsetBuf[k] = sum; sum += countBuf[k]; }
            for (int i = 0; i < n; ++i) {
                ulong kv = kA[i];
                int pos = offsetBuf[(int)((kv >> shift) & 0xFF)]++;
                kB[pos] = kv;
                iB[pos] = i;
            }
            int cur = 0;
            for (int k = 0; k < 256; ++k) {
                int c = countBuf[k];
                if (c == 1) {
                    kA[cur] = kB[cur]; iA[cur] = iB[cur];
                } else if (c > 1) {
                    if (shift == 0) {
                        Array.Copy(kB, cur, kA, cur, c);
                        Array.Copy(iB, cur, iA, cur, c);
                    } else {
                        MsdSortKeysIdx(kA, iA, kB, iB, cur, cur + c, shift - 1, false, 1, countBuf, offsetBuf);
                    }
                }
                cur += c;
            }
            int first = 0;
            ulong prev = kA[0];
            grid[iA[0]] = 0;
            for (int i = 1; i < n; ++i) {
                ulong kv = kA[i];
                if (kv != prev) { first = i; prev = kv; }
                grid[iA[i]] = (ushort)((long)first * 65536 / n);
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static int[] InsertionOrderFromRanks(int n, ushort[] gx, ushort[] gy, ulong[] keysA, ulong[] keysB, int[] idxA, int[] idxB, int[] countBuf, int[] offsetBuf)
        {
            int levels = 0;
            while ((1 << levels) < n && levels < 30) ++levels;

            // Bucket by BRIO round first (~20 rounds), packing (hilbert << 32) | (uint)i into a single ulong so sorting
            // breaks equal-Hilbert ties in ascending original index order (matching SortTies) with one 8-byte array.
            Array.Clear(countBuf, 0, 32);
            var lut = HilbertLut;
            for (int i = 0; i < n; ++i) {
                int vx = gx[i], vy = gy[i];
                int e0 = lut[((vx >> 12) << 4) | (vy >> 12)];
                int e1 = lut[(e0 & 0x300) | (((vx >> 8) & 15) << 4) | ((vy >> 8) & 15)];
                int e2 = lut[(e1 & 0x300) | (((vx >> 4) & 15) << 4) | ((vy >> 4) & 15)];
                int e3 = lut[(e2 & 0x300) | ((vx & 15) << 4) | (vy & 15)];
                ulong hilbert = ((ulong)(e0 & 0xFF) << 24) | ((ulong)(e1 & 0xFF) << 16) | ((ulong)(e2 & 0xFF) << 8) | (uint)(e3 & 0xFF);
                int round = levels - TrailingZeroCap(Mix((ulong)i), levels);
                idxB[i] = round;
                keysB[i] = (hilbert << 32) | (uint)i;
                ++countBuf[round];
            }
            int rSum = 0;
            for (int r = 0; r <= levels; ++r) { offsetBuf[r] = rSum; rSum += countBuf[r]; }
            for (int i = 0; i < n; ++i) keysA[offsetBuf[idxB[i]]++] = keysB[i];
            int curPos = 0;
            for (int r = 0; r <= levels; ++r) {
                int c = countBuf[r];
                if (c > 1) MsdSortUlong(keysA, keysB, curPos, curPos + c, 63, true, 1, countBuf, offsetBuf);
                curPos += c;
            }
            for (int i = 0; i < n; ++i) idxA[i] = (int)keysA[i];
            return idxA;
        }

        /// <summary>
        /// Order-preserving IEEE-754 double to unsigned 64-bit radix key. Maps -0.0 to +0.0 so they share the exact
        /// same key and rank (matching Array.Sort on double), and maps NaN to 0 (before -Infinity).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong DoubleToSortableKey(double d)
        {
            if (d == 0.0) return 0x8000_0000_0000_0000UL;
            if (double.IsNaN(d)) return 0UL;
            ulong bits = (ulong)BitConverter.DoubleToInt64Bits(d);
            ulong mask = (ulong)((long)bits >> 63) | 0x8000_0000_0000_0000UL;
            return bits ^ mask;
        }

        [MethodImpl(JitHints.Optimize)]
        static int[] GridRanksRadix(double[] v, ushort[] grid, ulong[] keysA, ulong[] keysB, int[] idxA, int[] idxB, int[] hist)
        {
            int n = v.Length;
            Array.Clear(hist, 0, 8 * 256);
            for (int i = 0; i < n; ++i) {
                ulong k = DoubleToSortableKey(v[i]);
                keysA[i] = k;
                idxA[i] = i;
                ++hist[(int)(k & 0xFF)];
                ++hist[256 + (int)((k >> 8) & 0xFF)];
                ++hist[512 + (int)((k >> 16) & 0xFF)];
                ++hist[768 + (int)((k >> 24) & 0xFF)];
                ++hist[1024 + (int)((k >> 32) & 0xFF)];
                ++hist[1280 + (int)((k >> 40) & 0xFF)];
                ++hist[1536 + (int)((k >> 48) & 0xFF)];
                ++hist[1792 + (int)(k >> 56)];
            }
            return RadixSortAndRank(n, grid, keysA, keysB, idxA, idxB, hist);
        }

        [MethodImpl(JitHints.Optimize)]
        static int[] RadixSortAndRank(int n, ushort[] grid, ulong[] keysA, ulong[] keysB, int[] idxA, int[] idxB, int[] hist)
        {
            var srcK = keysA; var dstK = keysB;
            var srcI = idxA; var dstI = idxB;
            RadixSortPasses(n, 8, ref srcK, ref dstK, ref srcI, ref dstI, hist);
            int first = 0;
            ulong prev = srcK[0];
            grid[srcI[0]] = 0;
            for (int i = 1; i < n; ++i) {
                ulong cur = srcK[i];
                if (cur != prev) { first = i; prev = cur; }
                grid[srcI[i]] = (ushort)((long)first * 65536 / n);
            }
            return srcI;
        }

        [MethodImpl(JitHints.Optimize)]
        static void RadixSortPasses(int n, int bytes, ref ulong[] srcK, ref ulong[] dstK, ref int[] srcI, ref int[] dstI, int[] hist)
        {
            for (int pass = 0; pass < bytes; ++pass) {
                int shift = pass << 3;
                int hBase = pass << 8;
                // O(1) check: if all keys share the same byte in this position, that byte must equal srcK[0]'s byte.
                if (hist[hBase + (int)((srcK[0] >> shift) & 0xFF)] == n) continue;
                int sum = 0;
                for (int b = 0; b < 256; ++b) {
                    int c = hist[hBase + b];
                    hist[hBase + b] = sum;
                    sum += c;
                }
                for (int i = 0; i < n; ++i) {
                    ulong k = srcK[i];
                    int pos = hist[hBase + (int)((k >> shift) & 0xFF)]++;
                    dstK[pos] = k;
                    dstI[pos] = srcI[i];
                }
                var tk = srcK; srcK = dstK; dstK = tk;
                var ti = srcI; srcI = dstI; dstI = ti;
            }
        }

        /// <summary> per value: its rank among the values (equal values share the smallest), scaled to [0, 65535] </summary>
        static int[] GridRanksSmall(double[] v)
        {
            int n = v.Length;
            var sorted = (double[])v.Clone();
            var index = new int[n];
            for (int i = 0; i < n; ++i) index[i] = i;
            Array.Sort(sorted, index);
            var grid = new int[n];
            int first = 0;
            for (int i = 0; i < n; ++i) {
                if (i > 0 && sorted[i] != sorted[i - 1]) first = i;
                grid[index[i]] = (int)((long)first * 65536 / n);
            }
            return grid;
        }

        /// <summary> orders each run of equal keys by index: Array.Sort is not stable, and runtimes may break ties differently </summary>
        static void SortTies(long[] keys, int[] items)
        {
            int n = keys.Length;
            for (int i = 0; i < n; ) {
                int j = i + 1;
                while (j < n && keys[j] == keys[i]) ++j;
                if (j - i > 1) Array.Sort(items, i, j - i);
                i = j;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int TrailingZeroCap(ulong h, int levels)
        {
#if NETCOREAPP3_0_OR_GREATER
            int tz = BitOperations.TrailingZeroCount(h);
            return tz < levels ? tz : levels;
#else
            int r = 0;
            while (r < levels && (h & 1) == 0) { h >>= 1; ++r; }
            return r;
#endif
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Mix(ulong z)
        {
            // splitmix64 finalizer
            z += 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        // 4-bit-per-axis Hilbert lookup table: index = (state << 8) | (x4 << 4) | y4,
        // value = (nextState << 8) | outByte (2 KB total, fits in L1 cache).
        static readonly ushort[] HilbertLut = BuildHilbertLut();

        static ushort[] BuildHilbertLut()
        {
            var lut = new ushort[1024];
            for (int st = 0; st < 4; ++st) {
                for (int x4 = 0; x4 < 16; ++x4) {
                    for (int y4 = 0; y4 < 16; ++y4) {
                        int s = st, d = 0;
                        for (int b = 3; b >= 0; --b) {
                            int bx = (x4 >> b) & 1, by = (y4 >> b) & 1;
                            if ((s & 1) != 0) { int t = bx; bx = by; by = t; }
                            if ((s & 2) != 0) { bx ^= 1; by ^= 1; }
                            d = (d << 2) | ((3 * bx) ^ by);
                            if (by == 0) s ^= bx == 1 ? 3 : 1;
                        }
                        lut[(st << 8) | (x4 << 4) | y4] = (ushort)((s << 8) | d);
                    }
                }
            }
            return lut;
        }

        /// <summary> position of (x, y) on the Hilbert curve of the 2^16 x 2^16 grid </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long HilbertIndex(int x, int y)
        {
            var lut = HilbertLut;
            int e0 = lut[((x >> 12) << 4) | (y >> 12)];
            int e1 = lut[(e0 & 0x300) | (((x >> 8) & 15) << 4) | ((y >> 8) & 15)];
            int e2 = lut[(e1 & 0x300) | (((x >> 4) & 15) << 4) | ((y >> 4) & 15)];
            int e3 = lut[(e2 & 0x300) | ((x & 15) << 4) | (y & 15)];
            return ((long)(e0 & 0xFF) << 24) | ((long)(e1 & 0xFF) << 16) | ((long)(e2 & 0xFF) << 8) | (uint)(e3 & 0xFF);
        }

        // ---------------------------------------------------------------- construction

        /// <summary>
        /// Inserts all points in their order. Returns false if they span no area (fewer than three distinct points, or
        /// all collinear): no triangle exists then.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal bool Build(CancellationToken cancellationToken)
        {
            int n = N;
            if (n < 3) return false;
            // the first triangle: the first point, the first one distinct from it, the first one off their line
            int a = 0, b = -1, c = -1, ib = -1, ic = -1;
            for (int p = 1; p < n; ++p) {
                if (Pts[p].x != Pts[a].x || Pts[p].y != Pts[a].y) { b = p; ib = p; break; }
            }
            if (b < 0) return false;
            for (int p = ib + 1; p < n; ++p) {
                if (Orient(a, b, p) != 0) { c = p; ic = p; break; }
            }
            if (c < 0) return false;
            if (Orient(a, b, c) < 0) { int t = b; b = c; c = t; }
            CreateFirst(a, b, c);
            for (int i = 1; i < n; ++i) {
                if ((i & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
                if (i == ib || i == ic) continue;
                Insert(i);
            }
            return true;
        }

        void CreateFirst(int a, int b, int c)
        {
            // triangle 0 = (a, b, c); ghosts 1, 2, 3 on edges a-b, b-c, c-a
            int inf = Infinite;
            SetTriangle(0, a, b, c);
            SetTriangle(1, b, a, inf);
            SetTriangle(2, c, b, inf);
            SetTriangle(3, a, c, inf);
            Link(0, 3);     // a->b with b->a
            Link(1, 6);     // b->c with c->b
            Link(2, 9);     // c->a with a->c
            Link(4, 11);    // ghost1 a->inf with ghost3 inf->a
            Link(5, 7);     // ghost1 inf->b with ghost2 b->inf
            Link(8, 10);    // ghost2 inf->c with ghost3 c->inf
            TriangleSlots = 4;
            Vertex[a] = a; Vertex[b] = b; Vertex[c] = c;
            hint = 0;
        }

        void SetTriangle(int t, int a, int b, int c) { V[3 * t] = a; V[3 * t + 1] = b; V[3 * t + 2] = c; }
        void Link(int e, int f) { H[e] = f; H[f] = e; }

        static int Next(int e) => e % 3 == 2 ? e - 2 : e + 1;

        /// <summary>
        /// Inserts point p. An exact duplicate of a vertex is mapped to it (and the vertex's representative becomes the
        /// smaller input index).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void Insert(int p)
        {
            FailureVertex = p;
            int t = Locate(p, out int duplicate);
            if (duplicate >= 0) {
                Vertex[p] = duplicate;
                if (Input[p] < Representative[duplicate]) Representative[duplicate] = Input[p];
                return;
            }
            Vertex[p] = p;
            Cavity(t, p);
        }

        /// <summary>
        /// A triangle in conflict with p: the real triangle that contains it (closed), or the ghost of a hull edge that sees
        /// it strictly. Sets duplicate to the vertex with p's coordinates if there is one.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        int Locate(int p, out int duplicate)
        {
            duplicate = -1;
            var pts = Pts; var V = this.V; var H = this.H;
            int inf = Infinite;
            var pp = pts[p];
            double px = pp.x, py = pp.y;
            int t = hint, entry = -1;
            int b0 = 3 * t;
            int v0 = V[b0], v1 = V[b0 + 1], v2 = V[b0 + 2];
            uint ws = walkState;
            long steps = 0;
            long limit = 16L * TriangleSlots + 64;
            for (long step = 0; step < limit; ++step) {
                ws ^= ws << 13; ws ^= ws >> 17; ws ^= ws << 5;
                int start = (int)(ws % 3u);
                var p0 = pts[v0]; var p1 = pts[v1]; var p2 = pts[v2];
                int moved = -1;
                if (start == 0) {
                    if (b0 != entry && ExactPredicates.Orient2d(p0, p1, pp) < 0) moved = b0;
                    else if (b0 + 1 != entry && ExactPredicates.Orient2d(p1, p2, pp) < 0) moved = b0 + 1;
                    else if (b0 + 2 != entry && ExactPredicates.Orient2d(p2, p0, pp) < 0) moved = b0 + 2;
                } else if (start == 1) {
                    if (b0 + 1 != entry && ExactPredicates.Orient2d(p1, p2, pp) < 0) moved = b0 + 1;
                    else if (b0 + 2 != entry && ExactPredicates.Orient2d(p2, p0, pp) < 0) moved = b0 + 2;
                    else if (b0 != entry && ExactPredicates.Orient2d(p0, p1, pp) < 0) moved = b0;
                } else {
                    if (b0 + 2 != entry && ExactPredicates.Orient2d(p2, p0, pp) < 0) moved = b0 + 2;
                    else if (b0 != entry && ExactPredicates.Orient2d(p0, p1, pp) < 0) moved = b0;
                    else if (b0 + 1 != entry && ExactPredicates.Orient2d(p1, p2, pp) < 0) moved = b0 + 1;
                }
                if (moved < 0) {
                    walkState = ws;
                    WalkSteps += steps;
                    if (p0.x == px && p0.y == py) { duplicate = v0; return t; }
                    if (p1.x == px && p1.y == py) { duplicate = v1; return t; }
                    if (p2.x == px && p2.y == py) { duplicate = v2; return t; }
                    return t;
                }
                ++steps;
                entry = H[moved];
                t = (int)((uint)entry / 3u);
                b0 = 3 * t;
                v0 = V[b0]; v1 = V[b0 + 1]; v2 = V[b0 + 2];
                if ((v0 == inf) | (v1 == inf) | (v2 == inf)) { walkState = ws; WalkSteps += steps; return t; }   // stepped over a hull edge that sees p strictly
            }
            walkState = ws;
            WalkSteps += steps;
            // not reached in a Delaunay triangulation; a linear search is still correct
            return LocateByScan(p, out duplicate);
        }

        int LocateByScan(int p, out int duplicate)
        {
            duplicate = -1;
            var pp = Pts[p];
            for (int t = 0; t < TriangleSlots; ++t) {
                if (IsGhost(t)) continue;
                bool inside = true;
                for (int k = 0; k < 3 && inside; ++k)
                    if (Orient(V[3 * t + k], V[3 * t + (k + 1) % 3], p) < 0) inside = false;
                if (!inside) continue;
                for (int k = 0; k < 3; ++k) {
                    int u = V[3 * t + k];
                    if (Pts[u].x == pp.x && Pts[u].y == pp.y) { duplicate = u; break; }
                }
                return t;
            }
            for (int t = 0; t < TriangleSlots; ++t)
                if (IsGhost(t) && Conflict(t, p)) return t;
            throw new InvalidOperationException("DelaunayKernel2: no triangle in conflict with a point");
        }

        /// <summary>
        /// p lies strictly inside the circumcircle of real triangle t; for a ghost (a, b, inf): p lies strictly on the outer
        /// side of a-b, or in the open segment a-b (the limit of the circles through a, b).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        bool Conflict(int t, int p)
        {
            int i = 3 * t;
            int a = V[i], b = V[i + 1], c = V[i + 2];
            var pp = Pts[p];
            if (c == Infinite) return GhostConflict(a, b, pp);
            if (a == Infinite) return GhostConflict(b, c, pp);
            if (b == Infinite) return GhostConflict(c, a, pp);
            return ExactPredicates.InCircle(Pts[a], Pts[b], Pts[c], pp) > 0;
        }

        bool GhostConflict(int a, int b, Vector2d p)
        {
            var pa = Pts[a]; var pb = Pts[b];
            int o = ExactPredicates.Orient2d(pa, pb, p);
            if (o != 0) return o > 0;
            return pa.x != pb.x ? Between(pa.x, pb.x, p.x) : Between(pa.y, pb.y, p.y);
        }

        static bool Between(double a, double b, double v) => a < b ? a < v && v < b : b < v && v < a;

        /// <summary> Removes the triangles in conflict with p (a star-shaped region around it) and connects p to its boundary. </summary>
        [MethodImpl(JitHints.Optimize)]
        void Cavity(int t0, int p)
        {
            EnsureMark();
            EnsureStartAt();
            if (stack == null) stack = new int[64];
            if (cavity == null) cavity = new int[64];
            if (stamp >= int.MaxValue - 2) { Array.Clear(mark, 0, mark.Length); stamp = 0; }
            int st = stamp + 1;
            int rej = st + 1;
            stamp = rej;
            var pts = Pts; var V = this.V; var H = this.H;
            var markArr = this.mark;
            var stk = stack; var cav = cavity;
            var tU = tmpU; var tV = tmpV; var tOut = tmpOut;
            int inf = Infinite;
            var pp = pts[p];
            int sp = 0, nc = 0, nb = 0;
            markArr[t0] = st;
            stk[sp++] = t0;
            while (sp > 0) {
                int t = stk[--sp];
                if (nc + 2 >= cav.Length) { Array.Resize(ref cavity, 2 * cav.Length); cav = cavity; }
                if (sp + 3 > stk.Length) { Array.Resize(ref stack, 2 * stk.Length); stk = stack; }
                if (nb + 3 > tU.Length) { EnsureTemp(2 * tU.Length); tU = tmpU; tV = tmpV; tOut = tmpOut; }
                cav[nc++] = t;
                int b0 = 3 * t;
                int tv0 = V[b0], tv1 = V[b0 + 1], tv2 = V[b0 + 2];
                for (int k = 0; k < 3; ++k) {
                    int outside = H[b0 + k];
                    int t2 = (int)((uint)outside / 3u);
                    int m2 = markArr[t2];
                    if (m2 == st) continue;
                    if (m2 != rej) {
                        int i2 = 3 * t2;
                        int a = V[i2], b = V[i2 + 1], c = V[i2 + 2];
                        bool inConf;
                        if ((a == inf) | (b == inf) | (c == inf)) {
                            inConf = c == inf ? GhostConflict(a, b, pp)
                                : a == inf ? GhostConflict(b, c, pp)
                                : GhostConflict(c, a, pp);
                        } else {
                            inConf = ExactPredicates.InCircle(pts[a], pts[b], pts[c], pp) > 0;
                        }
                        if (inConf) {
                            markArr[t2] = st;
                            stk[sp++] = t2;
                            continue;
                        }
                        markArr[t2] = rej;
                    }
                    // snapshot boundary vertices and outside half-edge while V and H are still read-only
                    if (k == 0) { tU[nb] = tv0; tV[nb] = tv1; }
                    else if (k == 1) { tU[nb] = tv1; tV[nb] = tv2; }
                    else { tU[nb] = tv2; tV[nb] = tv0; }
                    tOut[nb] = outside;
                    ++nb;
                }
            }
            if (nb != nc + 2) throw new InvalidOperationException("DelaunayKernel2: the cavity is not a disk");
            // new triangles: the cavity's slots, then two new ones
            int slots = TriangleSlots;
            if (3 * (slots + 2) > V.Length) { Grow(); V = this.V; H = this.H; }
            cav[nc] = slots;
            cav[nc + 1] = slots + 1;
            var sAt = startAt;
            int real = -1;
            for (int i = 0; i < nb; ++i) {
                int u = tU[i], v = tV[i], o = tOut[i];
                int s = cav[i];
                sAt[u] = s;
                if (u != inf && v != inf) real = s;
                int sb = 3 * s;
                V[sb] = u; V[sb + 1] = v; V[sb + 2] = p;
                H[sb] = o; H[o] = sb;
            }
            for (int i = 0; i < nb; ++i) {
                int s = cav[i];
                int e1 = 3 * s + 1, e2 = 3 * sAt[tV[i]] + 2;
                H[e1] = e2; H[e2] = e1;
            }
            TriangleSlots = slots + 2;
            if (real >= 0) hint = real;
        }

        int[] tmpU = new int[64], tmpV = new int[64], tmpOut = new int[64];

        void Grow()
        {
            int capacity = 2 * (V.Length / 3);
            Array.Resize(ref V, 3 * capacity);
            Array.Resize(ref H, 3 * capacity);
            if (mark != null) Array.Resize(ref mark, capacity);
        }

        // keeps tmp arrays large enough for the cavity boundary
        void EnsureTemp(int size)
        {
            if (tmpU.Length >= size) return;
            Array.Resize(ref tmpU, size); Array.Resize(ref tmpV, size); Array.Resize(ref tmpOut, size);
        }

        // ---------------------------------------------------------------- ties

        internal const int DefaultSmallTieCap = 4096;
        internal int SmallTieCap = DefaultSmallTieCap;
        internal bool LastCanonicalizeUsedSmallTiePath;
        internal bool HasMarkAboveStampForTests() { if (mark == null) return false; for (int t = 0; t < TriangleSlots; ++t) if (mark[t] < 0 || mark[t] > stamp) return true; return false; }
        internal int StampForTests { get => stamp; set => stamp = value; }

        /// <summary>
        /// Makes the result independent of the insertion order (decision D18): every Delaunay cell with more than three
        /// vertices (cocircular points, the triangles joined by edges whose four points are cocircular) is re-triangulated as
        /// a fan from its vertex with the smallest representative index. Also verifies the local Delaunay property of every
        /// interior edge and the orientation of every triangle. Returns the number of edges with four cocircular points
        /// before the fan, or -1 if the verification failed.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int CanonicalizeTies(out string failure)
        {
            failure = null;
            FailureVertex = -1;
            LastCanonicalizeUsedSmallTiePath = false;
            int slots = TriangleSlots;
            int edgeLimit = 3 * slots;
            var Pts = this.Pts; var V = this.V; var H = this.H;
            int inf = Infinite;
            int smallCap = Math.Min(SmallTieCap, int.MaxValue / 2);
            int[] parent = null;
            int[] tieEdges = null;
            int ties = 0;
            int firstGhost = -1, totalGhosts = 0;
            for (int t = 0, i = 0; t < slots; ++t, i += 3) {
                int va = V[i], vb = V[i + 1], vc = V[i + 2];
                if (va == inf || vb == inf || vc == inf) {
                    if (firstGhost < 0) firstGhost = t;
                    ++totalGhosts;
                    continue;
                }
                var a = Pts[va];
                var b = Pts[vb];
                var c = Pts[vc];
                if (ExactPredicates.Orient2d(a, b, c) <= 0) { failure = "triangle " + t + " is not counter-clockwise"; FailureVertex = va; return -1; }
                for (int k = 0; k < 3; ++k) {
                    int e = i + k, f = H[e];
                    int ve = k == 0 ? va : k == 1 ? vb : vc;
                    int vn = k == 0 ? vb : k == 1 ? vc : va;
                    if ((uint)f >= (uint)edgeLimit) { failure = "half-edge " + e + " has no matching twin"; FailureVertex = ve; return -1; }
                    int t2 = (int)((uint)f / 3u);
                    int fBase = 3 * t2;
                    int fRem = f - fBase;
                    int fNext = fRem == 2 ? fBase : f + 1;
                    if (H[f] != e || V[f] != vn || V[fNext] != ve) { failure = "half-edge " + e + " has no matching twin"; FailureVertex = ve; return -1; }
                    if (f < e) continue;
                    // V[f] == vn != inf and V[fNext] == ve != inf are verified above, so only the opposite vertex vd can be Infinite.
                    int vd = V[fRem == 0 ? fBase + 2 : f - 1];
                    if (vd == inf) continue;
                    int s = ExactPredicates.InCircle(a, b, c, Pts[vd]);
                    if (s > 0) { failure = "edge " + ve + "-" + vn + " is not locally Delaunay"; FailureVertex = ve; return -1; }
                    if (s == 0) {
                        if (parent == null) {
                            if (ties < smallCap) {
                                if (tieEdges == null) tieEdges = new int[32];
                                else if (2 * ties == tieEdges.Length) Array.Resize(ref tieEdges, Math.Min(2 * smallCap, 2 * tieEdges.Length));
                                tieEdges[2 * ties] = t;
                                tieEdges[2 * ties + 1] = t2;
                            } else {
                                parent = new int[slots];
                                for (int j = 0; j < slots; ++j) parent[j] = j;
                                for (int j = 0; j < ties; ++j) Union(parent, tieEdges[2 * j], tieEdges[2 * j + 1]);
                                tieEdges = null;
                                Union(parent, t, t2);
                            }
                        } else {
                            Union(parent, t, t2);
                        }
                        ++ties;
                    }
                }
            }
            if (!HullIsConvex(firstGhost, totalGhosts, out failure)) return -1;
            if (ties == 0) return 0;
            if (parent == null) {
                LastCanonicalizeUsedSmallTiePath = true;
                CanonicalizeSmallTies(tieEdges, ties);
                return ties;
            }
            CanonicalizeDenseTies(parent);
            return ties;
        }

        void CanonicalizeDenseTies(int[] parent)
        {
            int slots = TriangleSlots;
            var V = this.V;
            int inf = Infinite;
            // flatten union-find roots once so member grouping and Fan read parent[t] directly in O(1);
            // offset by +2 so in-place counting sort leaves each root's slice at [count[root], count[root + 1]) without a fill clone
            var count = new int[slots + 2];
            int realCount = 0;
            for (int t = 0, i = 0; t < slots; ++t, i += 3) {
                if (V[i] == inf || V[i + 1] == inf || V[i + 2] == inf) { parent[t] = -1; continue; }
                int r = Find(parent, t);
                parent[t] = r;
                count[r + 2]++;
                ++realCount;
            }
            for (int t = 0; t <= slots; ++t) count[t + 1] += count[t];
            var members = new int[realCount];
            for (int t = 0; t < slots; ++t) {
                int r = parent[t];
                if (r >= 0) members[count[r + 1]++] = t;
            }
            for (int root = 0; root < slots; ++root) {
                int from = count[root], to = count[root + 1];
                if (to - from < 2) continue;
                Fan(parent, root, members, from, to, false);
            }
        }

        void CanonicalizeSmallTies(int[] tieEdges, int ties)
        {
            EnsureMark();
            if (stamp >= int.MaxValue - 1) { Array.Clear(mark, 0, mark.Length); stamp = 0; }
            int st = ++stamp;
            var markArr = mark;
            var localTri = new int[Math.Min(TriangleSlots, 2 * ties)];
            int m = 0;
            for (int k = 0; k < ties; ++k) {
                int a = tieEdges[2 * k], b = tieEdges[2 * k + 1];
                if (markArr[a] != st) { markArr[a] = st; localTri[m++] = a; }
                if (markArr[b] != st) { markArr[b] = st; localTri[m++] = b; }
            }
            // ascending slot order so each cell's members[] and root order match the dense path slot-for-slot
            Array.Sort(localTri, 0, m);
            // store bitwise-negated local index (~i < 0) in mark[] so non-participating slots stay >= 0 without a second array
            for (int i = 0; i < m; ++i) markArr[localTri[i]] = ~i;
            try {
                var parent = new int[m];
                for (int i = 0; i < m; ++i) parent[i] = i;
                for (int k = 0; k < ties; ++k)
                    Union(parent, ~markArr[tieEdges[2 * k]], ~markArr[tieEdges[2 * k + 1]]);
                var count = new int[m + 2];
                for (int i = 0; i < m; ++i) {
                    int r = Find(parent, i);
                    parent[i] = r;
                    count[r + 2]++;
                }
                for (int i = 0; i <= m; ++i) count[i + 1] += count[i];
                var members = new int[m];
                for (int i = 0; i < m; ++i)
                    members[count[parent[i] + 1]++] = localTri[i];
                for (int root = 0; root < m; ++root) {
                    int from = count[root], to = count[root + 1];
                    if (to - from < 2) continue;
                    Fan(parent, root, members, from, to, true);
                }
            } finally {
                // clear negative local indices from mark so future Cavity stamps cannot collide with them
                for (int i = 0; i < m; ++i) markArr[localTri[i]] = 0;
            }
        }

        Vector2d P(int v) => Pts[v];

        static int Find(int[] parent, int x)
        {
            while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; }
            return x;
        }

        static void Union(int[] parent, int a, int b)
        {
            a = Find(parent, a); b = Find(parent, b);
            if (a == b) return;
            if (a < b) parent[b] = a; else parent[a] = b;
        }

        void Fan(int[] parent, int root, int[] members, int from, int to, bool small)
        {
            EnsureStartAt();
            var V = this.V; var H = this.H; var rep = Representative;
            var markArr = mark;
            var sAt = startAt; var tV = tmpV; var tOut = tmpOut;
            int start = -1, startRep = int.MaxValue, nb = 0;
            for (int m = from; m < to; ++m) {
                int b0 = 3 * members[m];
                for (int k = 0; k < 3; ++k) {
                    int e = b0 + k, f = H[e];
                    int t2 = f / 3;
                    if (small ? (markArr[t2] < 0 && parent[~markArr[t2]] == root) : (parent[t2] == root)) continue;
                    int u = V[e];
                    if (nb == tV.Length) { EnsureTemp(2 * nb); tV = tmpV; tOut = tmpOut; }
                    sAt[u] = nb;
                    tV[nb] = V[k == 2 ? b0 : e + 1];
                    tOut[nb] = f;
                    int ru = rep[u];
                    if (start < 0 || ru < startRep) { start = u; startRep = ru; }
                    ++nb;
                }
            }
            int cells = to - from;
            if (nb != cells + 2) throw new InvalidOperationException("DelaunayKernel2: a cocircular cell is not a disk");
            // polygon w[0] = start, w[1], ... counter-clockwise; triangles (start, w[i], w[i+1]) for i = 1 .. nb-2
            int prevSlot = -1;
            int startIdx = sAt[start];
            int w1 = tV[startIdx];
            int firstOutside = tOut[startIdx];
            int cur = w1;
            for (int i = 0; i < cells; ++i) {
                int s = members[from + i];
                int curIdx = sAt[cur];
                int nxt = tV[curIdx];
                int sb = 3 * s;
                V[sb] = start; V[sb + 1] = cur; V[sb + 2] = nxt;
                int o1 = tOut[curIdx];
                H[sb + 1] = o1; H[o1] = sb + 1;
                if (i == 0) { H[sb] = firstOutside; H[firstOutside] = sb; }
                else { int pe = 3 * prevSlot + 2; H[sb] = pe; H[pe] = sb; }
                if (i == cells - 1) { int o2 = tOut[sAt[nxt]]; H[sb + 2] = o2; H[o2] = sb + 2; }
                prevSlot = s;
                cur = nxt;
            }
        }

        /// <summary>
        /// The ghosts form one cycle around the vertex at infinity, the hull turns left or goes straight at every vertex,
        /// and it winds once (exactly one lexicographically smallest local minimum).
        /// </summary>
        bool HullIsConvex(int g, int total, out string failure)
        {
            failure = null;
            if (g < 0) { failure = "no hull"; return false; }
            // walk the hull: from ghost (a, b, inf), the next ghost is across the edge b -> inf... rotate around inf
            int count = 0, minima = 0;
            int cur = g;
            do {
                HullEdge(cur, out int a, out int b, out int eInfToA);
                // next ghost: the one sharing edge b - inf
                int next = NextGhost(cur);
                HullEdge(next, out int b2, out int c, out _);
                if (b2 != b) { failure = "hull ghosts are not linked"; FailureVertex = b; return false; }
                if (Orient(a, b, c) > 0) { failure = "hull is not convex at vertex " + b; FailureVertex = b; return false; }
                if (Less(b, a) && Less(b, c)) ++minima;
                cur = next;
                if (++count > total) { failure = "hull cycle too long"; return false; }
            } while (cur != g);
            if (count != total) { failure = "hull ghosts form several cycles"; return false; }
            if (minima != 1) { failure = "hull winds " + minima + " times"; return false; }
            return true;
        }

        bool Less(int u, int v) => Pts[u].x < Pts[v].x || (Pts[u].x == Pts[v].x && Pts[u].y < Pts[v].y);

        /// <summary> the hull edge (a, b) of a ghost, in the ghost's order (interior to the right of a -> b) </summary>
        void HullEdge(int g, out int a, out int b, out int infEdge)
        {
            int i = 3 * g;
            int k = V[i] == Infinite ? 0 : V[i + 1] == Infinite ? 1 : 2;
            a = V[i + (k + 1) % 3]; b = V[i + (k + 2) % 3];
            infEdge = i + k;   // inf -> a
        }

        /// <summary> the ghost after g along the hull: across g's half-edge b -> inf </summary>
        int NextGhost(int g)
        {
            int i = 3 * g;
            int k = V[i] == Infinite ? 0 : V[i + 1] == Infinite ? 1 : 2;
            int bToInf = i + (k + 2) % 3;
            return H[bToInf] / 3;
        }

        // ---------------------------------------------------------------- Option C pre-sliced leaf build

        /// <summary>
        /// Per-worker reusable scratch buffers for Option C leaf ordering and in-place Bowyer-Watson builds.
        /// Eliminates K-way per-leaf allocations of radix buffers, mark[], and startAt[].
        /// </summary>
        internal sealed class LeafScratch
        {
            public ulong[] KeysA, KeysB;
            public int[] IdxA, IdxB;
            public ushort[] Gx, Gy;
            public readonly int[] CountBuf = new int[MsdCountBufLength];
            public readonly int[] OffsetBuf = new int[256];
            public int[] Mark;
            public int[] StartAt;
            public int[] Stack = new int[64];
            public int[] Cavity = new int[64];
            public int[] TmpU = new int[64];
            public int[] TmpV = new int[64];
            public int[] TmpOut = new int[64];
            public int Stamp;

            public LeafScratch(int initialMaxLeafPoints)
            {
                if (initialMaxLeafPoints > 0) EnsureCapacity(initialMaxLeafPoints);
            }

            public void EnsureOrderCapacity(int m)
            {
                if (KeysA == null || KeysA.Length < m) {
                    KeysA = new ulong[m];
                    KeysB = new ulong[m];
                    IdxA = new int[m];
                    IdxB = new int[m];
                    Gx = new ushort[m];
                    Gy = new ushort[m];
                }
            }

            public void EnsureCapacity(int m)
            {
                int needMark = Math.Max(4, 2 * m);
                if (Mark == null) {
                    Mark = new int[needMark];
                    Stamp = 0;
                } else if (Mark.Length < needMark) {
                    Array.Resize(ref Mark, needMark);
                }
                if (StartAt == null || StartAt.Length < m + 1)
                    StartAt = new int[m + 1];
            }
        }

        // Note: on the radix path (m >= RadixThreshold) this returns sc.IdxA directly;
        // callers must copy or finish reading it before the next call on the same LeafScratch.
        [MethodImpl(JitHints.Optimize)]
        internal static int[] InsertionOrderSlice(DelaunayMesh2.CutItem[] items, int lo, int m, LeafScratch sc)
        {
            if (m == 0) return new int[0];
            if (m == 1) return new int[] { 0 };
            if (m < RadixThreshold) {
                var x = new double[m];
                var y = new double[m];
                for (int i = 0; i < m; ++i) {
                    x[i] = items[lo + i].X;
                    y[i] = items[lo + i].Y;
                }
                return InsertionOrderSmall(x, y);
            }
            sc.EnsureOrderCapacity(m);
            GridRanksMsdSlice(items, lo, m, true, sc.Gx, sc.KeysA, sc.KeysB, sc.IdxA, sc.IdxB, sc.CountBuf, sc.OffsetBuf);
            GridRanksMsdSlice(items, lo, m, false, sc.Gy, sc.KeysA, sc.KeysB, sc.IdxA, sc.IdxB, sc.CountBuf, sc.OffsetBuf);
            return InsertionOrderFromRanks(m, sc.Gx, sc.Gy, sc.KeysA, sc.KeysB, sc.IdxA, sc.IdxB, sc.CountBuf, sc.OffsetBuf);
        }

        [MethodImpl(JitHints.Optimize)]
        static void GridRanksMsdSlice(DelaunayMesh2.CutItem[] items, int lo, int m, bool useX,
            ushort[] grid, ulong[] kA, ulong[] kB, int[] iA, int[] iB, int[] countBuf, int[] offsetBuf)
        {
            ulong k0 = DoubleToSortableKey(useX ? items[lo].X : items[lo].Y), diff = 0;
            kA[0] = k0;
            if (useX) {
                for (int i = 1; i < m; ++i) {
                    ulong k = DoubleToSortableKey(items[lo + i].X);
                    diff |= (k ^ k0);
                    kA[i] = k;
                }
            } else {
                for (int i = 1; i < m; ++i) {
                    ulong k = DoubleToSortableKey(items[lo + i].Y);
                    diff |= (k ^ k0);
                    kA[i] = k;
                }
            }
            GridRanksMsdFinish(m, diff, grid, kA, kB, iA, iB, countBuf, offsetBuf);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool GhostConflictPts(Vector2d[] pts, int a, int b, Vector2d p)
        {
            var pa = pts[a]; var pb = pts[b];
            int o = ExactPredicates.Orient2d(pa, pb, p);
            if (o != 0) return o > 0;
            return pa.x != pb.x ? Between(pa.x, pb.x, p.x) : Between(pa.y, pb.y, p.y);
        }

        static int LocateSliceByScan(Vector2d[] pts, int[] V, int slotBase, int used, int inf, int p, out int duplicate)
        {
            duplicate = -1;
            var pp = pts[p];
            int slotEnd = slotBase + used;
            for (int t = slotBase, b0 = 3 * slotBase; t < slotEnd; ++t, b0 += 3) {
                int v0 = V[b0], v1 = V[b0 + 1], v2 = V[b0 + 2];
                if (v0 == inf || v1 == inf || v2 == inf) continue;
                var p0 = pts[v0]; var p1 = pts[v1]; var p2 = pts[v2];
                if (ExactPredicates.Orient2d(p0, p1, pp) < 0) continue;
                if (ExactPredicates.Orient2d(p1, p2, pp) < 0) continue;
                if (ExactPredicates.Orient2d(p2, p0, pp) < 0) continue;
                if (p0.x == pp.x && p0.y == pp.y) duplicate = v0;
                else if (p1.x == pp.x && p1.y == pp.y) duplicate = v1;
                else if (p2.x == pp.x && p2.y == pp.y) duplicate = v2;
                return t;
            }
            for (int t = slotBase, b0 = 3 * slotBase; t < slotEnd; ++t, b0 += 3) {
                int v0 = V[b0], v1 = V[b0 + 1], v2 = V[b0 + 2];
                bool inConf = v2 == inf ? GhostConflictPts(pts, v0, v1, pp)
                    : v0 == inf ? GhostConflictPts(pts, v1, v2, pp)
                    : v1 == inf && GhostConflictPts(pts, v2, v0, pp);
                if (inConf) return t;
            }
            throw new InvalidOperationException("DelaunayKernel2: no triangle in conflict with a point");
        }

        /// <summary>
        /// Builds a single Option C leaf of <paramref name="m"/> points stored at <c>flatPts[ptLo..ptLo+m)</c>
        /// directly into the pre-sliced triangle range <c>[slotBase, slotBase + 2*m)</c> of <paramref name="flatV"/>
        /// and <paramref name="flatH"/> using spatial vertex indices <c>ptLo..ptLo+m-1</c> and <paramref name="globalInf"/>.
        /// Produces the exact same slot layout and half-edge twins as building an isolated <see cref="DelaunayKernel2"/>
        /// and copying into <paramref name="slotBase"/>.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static bool BuildSliceInPlace(
            Vector2d[] flatPts, int[] flatInput, int[] flatVertex, int[] flatRep,
            int ptLo, int m,
            int[] flatV, int[] flatH, int slotBase, int globalInf,
            LeafScratch sc, CancellationToken cancellationToken,
            out int usedSlots, out int anyGhost)
        {
            if (m < 3) { usedSlots = 0; anyGhost = -1; return false; }

            int a0 = ptLo, b0v = -1, c0v = -1, ib = -1, ic = -1;
            var pa0 = flatPts[a0];
            for (int p = 1; p < m; ++p) {
                int vp = ptLo + p;
                var pp = flatPts[vp];
                if (pp.x != pa0.x || pp.y != pa0.y) { b0v = vp; ib = p; break; }
            }
            if (b0v < 0) { usedSlots = 0; anyGhost = -1; return false; }
            var pb0 = flatPts[b0v];
            for (int p = ib + 1; p < m; ++p) {
                int vp = ptLo + p;
                if (ExactPredicates.Orient2d(pa0, pb0, flatPts[vp]) != 0) { c0v = vp; ic = p; break; }
            }
            if (c0v < 0) { usedSlots = 0; anyGhost = -1; return false; }
            if (ExactPredicates.Orient2d(pa0, pb0, flatPts[c0v]) < 0) { int tmp = b0v; b0v = c0v; c0v = tmp; }

            int he0 = 3 * slotBase;
            flatV[he0] = a0; flatV[he0 + 1] = b0v; flatV[he0 + 2] = c0v;
            flatV[he0 + 3] = b0v; flatV[he0 + 4] = a0; flatV[he0 + 5] = globalInf;
            flatV[he0 + 6] = c0v; flatV[he0 + 7] = b0v; flatV[he0 + 8] = globalInf;
            flatV[he0 + 9] = a0; flatV[he0 + 10] = c0v; flatV[he0 + 11] = globalInf;
            flatH[he0] = he0 + 3; flatH[he0 + 3] = he0;
            flatH[he0 + 1] = he0 + 6; flatH[he0 + 6] = he0 + 1;
            flatH[he0 + 2] = he0 + 9; flatH[he0 + 9] = he0 + 2;
            flatH[he0 + 4] = he0 + 11; flatH[he0 + 11] = he0 + 4;
            flatH[he0 + 5] = he0 + 7; flatH[he0 + 7] = he0 + 5;
            flatH[he0 + 8] = he0 + 10; flatH[he0 + 10] = he0 + 8;

            int used = 4;
            flatVertex[a0] = a0; flatVertex[b0v] = b0v; flatVertex[c0v] = c0v;
            int hint = slotBase;
            uint ws = 2463534242;

            sc.EnsureCapacity(m);
            var markArr = sc.Mark;
            var sAt = sc.StartAt;
            var stk = sc.Stack;
            var cav = sc.Cavity;
            var tU = sc.TmpU;
            var tV = sc.TmpV;
            var tOut = sc.TmpOut;
            int stamp = sc.Stamp;

            try {
            for (int i = 1; i < m; ++i) {
                if ((i & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
                if (i == ib || i == ic) continue;
                int p = ptLo + i;
                var pp = flatPts[p];
                double px = pp.x, py = pp.y;

                // Locate (identical visibility walk to DelaunayKernel2.Locate)
                int duplicate = -1;
                int t0 = hint, entry = -1;
                int b0 = 3 * t0;
                int v0 = flatV[b0], v1 = flatV[b0 + 1], v2 = flatV[b0 + 2];
                long limit = 16L * used + 64;
                bool located = false;
                for (long step = 0; step < limit; ++step) {
                    ws ^= ws << 13; ws ^= ws >> 17; ws ^= ws << 5;
                    int start = (int)(ws % 3u);
                    var p0 = flatPts[v0]; var p1 = flatPts[v1]; var p2 = flatPts[v2];
                    int moved = -1;
                    if (start == 0) {
                        if (b0 != entry && ExactPredicates.Orient2d(p0, p1, pp) < 0) moved = b0;
                        else if (b0 + 1 != entry && ExactPredicates.Orient2d(p1, p2, pp) < 0) moved = b0 + 1;
                        else if (b0 + 2 != entry && ExactPredicates.Orient2d(p2, p0, pp) < 0) moved = b0 + 2;
                    } else if (start == 1) {
                        if (b0 + 1 != entry && ExactPredicates.Orient2d(p1, p2, pp) < 0) moved = b0 + 1;
                        else if (b0 + 2 != entry && ExactPredicates.Orient2d(p2, p0, pp) < 0) moved = b0 + 2;
                        else if (b0 != entry && ExactPredicates.Orient2d(p0, p1, pp) < 0) moved = b0;
                    } else {
                        if (b0 + 2 != entry && ExactPredicates.Orient2d(p2, p0, pp) < 0) moved = b0 + 2;
                        else if (b0 != entry && ExactPredicates.Orient2d(p0, p1, pp) < 0) moved = b0;
                        else if (b0 + 1 != entry && ExactPredicates.Orient2d(p1, p2, pp) < 0) moved = b0 + 1;
                    }
                    if (moved < 0) {
                        if (p0.x == px && p0.y == py) duplicate = v0;
                        else if (p1.x == px && p1.y == py) duplicate = v1;
                        else if (p2.x == px && p2.y == py) duplicate = v2;
                        located = true;
                        break;
                    }
                    entry = flatH[moved];
                    t0 = (int)((uint)entry / 3u);
                    b0 = 3 * t0;
                    v0 = flatV[b0]; v1 = flatV[b0 + 1]; v2 = flatV[b0 + 2];
                    if ((v0 == globalInf) | (v1 == globalInf) | (v2 == globalInf)) { located = true; break; }
                }
                if (!located) t0 = LocateSliceByScan(flatPts, flatV, slotBase, used, globalInf, p, out duplicate);

                if (duplicate >= 0) {
                    flatVertex[p] = duplicate;
                    if (flatInput[p] < flatRep[duplicate]) flatRep[duplicate] = flatInput[p];
                    continue;
                }
                flatVertex[p] = p;

                // Cavity (identical DFS and boundary relink to DelaunayKernel2.Cavity)
                if (stamp >= int.MaxValue - 2) { Array.Clear(markArr, 0, markArr.Length); stamp = 0; }
                int st = stamp + 1;
                int rej = st + 1;
                stamp = rej;
                int sp = 0, nc = 0, nb = 0;
                markArr[t0 - slotBase] = st;
                stk[sp++] = t0;
                while (sp > 0) {
                    int t = stk[--sp];
                    if (nc + 2 >= cav.Length) { Array.Resize(ref cav, 2 * cav.Length); sc.Cavity = cav; }
                    if (sp + 3 > stk.Length) { Array.Resize(ref stk, 2 * stk.Length); sc.Stack = stk; }
                    if (nb + 3 > tU.Length) {
                        int sz = 2 * tU.Length;
                        Array.Resize(ref tU, sz); Array.Resize(ref tV, sz); Array.Resize(ref tOut, sz);
                        sc.TmpU = tU; sc.TmpV = tV; sc.TmpOut = tOut;
                    }
                    cav[nc++] = t;
                    int tb0 = 3 * t;
                    int tv0 = flatV[tb0], tv1 = flatV[tb0 + 1], tv2 = flatV[tb0 + 2];
                    for (int k = 0; k < 3; ++k) {
                        int outside = flatH[tb0 + k];
                        int t2 = (int)((uint)outside / 3u);
                        int m2Idx = t2 - slotBase;
                        int m2 = markArr[m2Idx];
                        if (m2 == st) continue;
                        if (m2 != rej) {
                            int i2 = 3 * t2;
                            int a = flatV[i2], b = flatV[i2 + 1], c = flatV[i2 + 2];
                            bool inConf;
                            if ((a == globalInf) | (b == globalInf) | (c == globalInf)) {
                                inConf = c == globalInf ? GhostConflictPts(flatPts, a, b, pp)
                                    : a == globalInf ? GhostConflictPts(flatPts, b, c, pp)
                                    : GhostConflictPts(flatPts, c, a, pp);
                            } else {
                                inConf = ExactPredicates.InCircle(flatPts[a], flatPts[b], flatPts[c], pp) > 0;
                            }
                            if (inConf) {
                                markArr[m2Idx] = st;
                                stk[sp++] = t2;
                                continue;
                            }
                            markArr[m2Idx] = rej;
                        }
                        if (k == 0) { tU[nb] = tv0; tV[nb] = tv1; }
                        else if (k == 1) { tU[nb] = tv1; tV[nb] = tv2; }
                        else { tU[nb] = tv2; tV[nb] = tv0; }
                        tOut[nb] = outside;
                        ++nb;
                    }
                }
                if (nb != nc + 2) throw new InvalidOperationException("DelaunayKernel2: the cavity is not a disk");
                int newSlot = slotBase + used;
                cav[nc] = newSlot;
                cav[nc + 1] = newSlot + 1;
                int real = -1;
                for (int j = 0; j < nb; ++j) {
                    int u = tU[j], v = tV[j], o = tOut[j];
                    int s = cav[j];
                    sAt[u == globalInf ? m : (u - ptLo)] = s;
                    if (u != globalInf && v != globalInf) real = s;
                    int sb = 3 * s;
                    flatV[sb] = u; flatV[sb + 1] = v; flatV[sb + 2] = p;
                    flatH[sb] = o; flatH[o] = sb;
                }
                for (int j = 0; j < nb; ++j) {
                    int s = cav[j];
                    int v = tV[j];
                    int e1 = 3 * s + 1;
                    int e2 = 3 * sAt[v == globalInf ? m : (v - ptLo)] + 2;
                    flatH[e1] = e2; flatH[e2] = e1;
                }
                used += 2;
                if (real >= 0) hint = real;
            }
            } finally {
                sc.Stamp = stamp;
            }

            int foundGhost = -1;
            int endSlot = slotBase + used;
            for (int s = slotBase, sb = 3 * slotBase; s < endSlot; ++s, sb += 3) {
                if (flatV[sb] == globalInf || flatV[sb + 1] == globalInf || flatV[sb + 2] == globalInf) {
                    foundGhost = s;
                    break;
                }
            }
            usedSlots = used;
            anyGhost = foundGhost;
            return true;
        }
    }
}
