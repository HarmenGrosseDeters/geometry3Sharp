// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // P3: sorting points along the common order and merging equal ones
    internal partial class ExactMeshArrangement
    {
        /// <summary>
        /// The ids sorted by ComparePoints (distinct points: the one order that it defines). First by the double key of
        /// ComparePoints' filter, with a sort of doubles, then an insertion sort by ComparePoints itself: where the keys
        /// decide, that is one comparison per point; where they do not (points closer than their errors along the
        /// direction of the key), the insertion sort moves the point to its place. If it has to move points more than
        /// SortPointsMoveBudget times their number (keys that say nothing: approximations beyond the double range), the
        /// list is sorted by ComparePoints alone. Either way the result is the list sorted by ComparePoints.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void SortPoints(List<int> ids)
        {
            int n = ids.Count;
            var key = new double[n];
            var id = new int[n];
            for (int i = 0; i < n; ++i) {
                double e;
                id[i] = ids[i];
                key[i] = order_key(approx[id[i]], approxErr[id[i]], out e);
            }
            Array.Sort(key, id);
            long moves = 0, most = (long)SortPointsMoveBudget * n;
            for (int i = 1; i < n && moves <= most; ++i) {
                int x = id[i], j = i;
                while (j > 0 && ComparePoints(id[j - 1], x) > 0) {
                    id[j] = id[j - 1];
                    j--;
                    moves++;
                }
                id[j] = x;
            }
            if (moves > most) {
                ids.Sort(ComparePoints);
                return;
            }
            for (int i = 0; i < n; ++i)
                ids[i] = id[i];
        }

        /// <summary> SortPoints: the moves of its insertion sort per point before it sorts by ComparePoints alone (for tests: below 0, always) </summary>
        internal int SortPointsMoveBudget = 8;

        // clusters larger than this with a point whose approximation is beyond the double range (its interval overlaps
        // all others, so its cluster can hold any number of distinct points) are sorted: ComparePoints separates most of
        // their points by the filter, without the exact points. (Large clusters of finite intervals are coincident
        // points, as in grids of coplanar boxes: hashed.) For tests: below 0 sorts all clusters of more than two points.
        internal int MaxHashedCluster = 64;

        // merge_cluster by sorting with ComparePoints: equal points are adjacent
        int merge_sorted(List<int> ids, int[] order, int k0, int k1, int[] next)
        {
            var members = new List<int>(k1 - k0);
            for (int k = k0; k < k1; ++k)
                members.Add(ids[order[k]]);
            members.Sort(ComparePoints);
            int merged = 0;
            for (int r0 = 0, r1; r0 < members.Count; r0 = r1) {
                r1 = r0 + 1;
                while (r1 < members.Count && ComparePoints(members[r0], members[r1]) == 0) r1++;
                if (r1 - r0 == 1)
                    continue;
                int best = members[r0];
                for (int r = r0 + 1; r < r1; ++r)
                    if (keys[members[r]].CompareTo(keys[best]) < 0)
                        best = members[r];
                for (int r = r0; r < r1; ++r)
                    next[members[r]] = best;
                merged += r1 - r0 - 1;
            }
            return merged;
        }

        // Certified 3D coordinate-box disjointness (#2409 lever 4): given |p_c - a_c| <= ea and |q_c - b_c| <= eb
        // on every axis c in {x, y, z}, equality p == q requires |a_c - b_c| <= ea + eb on all three axes.
        // Accounting for IEEE-754 round-to-nearest-even (u = 2^-53):
        // - For normal ea + eb >= 2^-1022: fl(ea + eb) >= (1 - u) (ea + eb) and
        //   fl(1.01 * fl(ea + eb)) >= (1 - u)^2 * 1.01 * (ea + eb) > (1 + u) (ea + eb), whereas
        //   |fl(a_c - b_c)| <= (1 + u) |a_c - b_c|. Thus |fl(a_c - b_c)| > bound implies |a_c - b_c| > ea + eb
        //   (even if a_c - b_c overflows to +/-Infinity, finite bound <= double.MaxValue guarantees
        //   ea + eb <= double.MaxValue / 1.01 < double.MaxValue < |a_c - b_c|).
        // - For subnormal ea + eb < 2^-1022: fl(ea + eb) = ea + eb is exact, fl(1.01 * sum) >= sum by monotonicity,
        //   and any pair with |a_c - b_c| <= ea + eb < 2^-1022 is either both subnormal, on the [2^-1022, 2^-1021)
        //   2^-1074 grid, or within a factor of 2 (Sterbenz), so fl(a_c - b_c) = a_c - b_c is exact.
        // - Non-finite a, b, ea, eb, negative ea/eb, or overflowing bound conservatively return false.
        [MethodImpl(JitHints.Optimize)]
        internal static bool boxes_disjoint(Vector3d a, double ea, Vector3d b, double eb)
        {
            double sum = ea + eb;
            double bound = 1.01 * sum;
            if (!(bound <= double.MaxValue) || !(ea >= 0) || !(eb >= 0) || finite(a) == false || finite(b) == false)
                return false;
            return Math.Abs(a.x - b.x) > bound || Math.Abs(a.y - b.y) > bound || Math.Abs(a.z - b.z) > bound;
        }

        // the points ids[order[k0..k1-1]] (a cluster of overlapping order key intervals with lower ends lo, in their
        // order): equal points get the id with the smallest key (next); returns the number of points merged. The points
        // are grouped by their exact (canonical) points, so that each is computed once instead of in every comparison
        // of a sort; two points are checked by their certified 3D boxes before exact comparison
        [MethodImpl(JitHints.Optimize)]
        int merge_cluster(List<int> ids, int[] order, double[] lo, int k0, int k1, int[] next, out bool pairBoxRejected)
        {
            pairBoxRejected = false;
            if (k1 - k0 == 2) {
                int a = ids[order[k0]], b = ids[order[k0 + 1]];
                if (DisableFilters == false && MergePairBoxGuard
                    && boxes_disjoint(approx[a], approxErr[a], approx[b], approxErr[b])) {
                    pairBoxRejected = true;
                    return 0;
                }
                if (ComparePoints(a, b) != 0)
                    return 0;
                int best = (keys[a].CompareTo(keys[b]) <= 0) ? a : b;
                next[a] = next[b] = best;
                return 1;
            }
            if (MaxHashedCluster < 0 || (k1 - k0 > MaxHashedCluster && double.IsNegativeInfinity(lo[order[k0]])))
                return merge_sorted(ids, order, k0, k1, next);
            // (groups by number, in the order of their first point; per group its size and the point with the smallest
            // key, the first of equal ones: no list per group)
            var groups = new Dictionary<int, int>(new ExactIdComparer(this));
            int count = k1 - k0;
            var groupOf = new int[count];
            var size = new int[count];
            var bestOf = new int[count];
            for (int k = k0; k < k1; ++k) {
                int id = ids[order[k]];
                int g;
                if (groups.TryGetValue(id, out g) == false) {
                    g = groups.Count;
                    groups[id] = g;
                    bestOf[g] = id;
                } else if (keys[id].CompareTo(keys[bestOf[g]]) < 0)
                    bestOf[g] = id;
                size[g]++;
                groupOf[k - k0] = g;
            }
            int merged = 0;
            for (int k = k0; k < k1; ++k) {
                int g = groupOf[k - k0];
                if (size[g] > 1)
                    next[ids[order[k]]] = bestOf[g];
            }
            for (int g = 0; g < groups.Count; ++g)
                merged += size[g] - 1;
            return merged;
        }

        // for tests (DETERMINISM_PROOF.md, O-SORTS): merge_points re-permutes every run of equal lower ends lo after its sort
        // (-1: reverses the runs, other values: a seeded permutation of each); 0 leaves the order of the sort as it is, and
        // changes no result (the order among equal lo is unspecified)
        internal int TieOrderSeed;
        // runs of two or more equal lo that the hook permuted in all merge_points calls of Compute (0 when it is off)
        internal int TiedRuns;

        internal static int permute_ties(double[] lo, int[] order, int seed)
        {
            int runs = 0;
            ulong state = (ulong)(uint)seed * 0x9E3779B97F4A7C15UL + 1;
            for (int a = 0, b; a < lo.Length; a = b) {
                b = a + 1;
                while (b < lo.Length && lo[b] == lo[a]) b++;
                if (b - a > 1)
                    runs++;
                if (seed < 0) {
                    for (int i = a, j = b - 1; i < j; ++i, --j) {
                        int t = order[i]; order[i] = order[j]; order[j] = t;
                    }
                    continue;
                }
                for (int i = b - 1; i > a; --i) {
                    state = state * 6364136223846793005UL + 1442695040888963407UL;
                    int j = a + (int)((state >> 33) % (ulong)(i - a + 1));
                    int t = order[i]; order[i] = order[j]; order[j] = t;
                }
            }
            return runs;
        }

        // Per-point local enclosure for merge_points() key intervals (#2409 lever 4): returns true if id had a wide
        // error (approxErr > wideFactor * exact_approx_error(a, false)) and was tightened into local (a, ea) via
        // exact_ref + try_tighten_approx without mutating approx[id] / approxErr[id].
        [MethodImpl(JitHints.Optimize)]
        internal bool merge_enclosure(int id, double wideFactor, out Vector3d a, out double ea)
        {
            a = approx[id];
            ea = approxErr[id];
            if (wideFactor > 0 && !(ea <= wideFactor * exact_approx_error(a, false))) {
                int r = exact_ref(id);
                Vector3d ta;
                bool wIsOne;
                if (r > 0) {
                    ta = approx_of(ref fixedPoints[r - 1], out wIsOne);
                } else {
                    ExactPoint3 ep = exactPoints[id].P;
                    ta = ep.ApproxVector3d();
                    wIsOne = ep.W.IsOne;
                }
                return try_tighten_approx(ref a, ref ea, ta, wIsOne);
            }
            return false;
        }

        /// <summary> for tests: refresh stale approx / approxErr from already-materialized exact points at the end of merge_points </summary>
        internal bool RefreshExactApprox = true;

        /// <summary>
        /// #2409 lever 4: before clustering in merge_points(), tighten local key-interval enclosures of points whose
        /// approxErr exceeds MergeWideErrorFactor * exact_approx_error(approx, false) via exact_ref + try_tighten_approx,
        /// preventing a tiny set of degenerate wide-error points from bridging unrelated points into mega-clusters (off: for A/B tests).
        /// </summary>
        internal bool PreTightenWideMerge = true;

        /// <summary>
        /// #2409 lever 4: threshold ratio for wide-point pre-tightening in merge_points(); default 2^20 = 1048576 (~1.05e6),
        /// an exact power of two (zero rounding / bit-exact under 2^k scaling) sitting in the empty bimodal valley between
        /// normal implicit bounds (&lt;= 1e3) and degenerate dt = 1 / near-parallel bridges (&gt; 1e9), avoiding unnecessary
        /// pre-tightening of ~7.3k non-bridging points on 55928 vs 1e4 while shattering the same mega-clusters.
        /// Values &lt;= 0 disable pre-tightening.
        /// </summary>
        internal double MergeWideErrorFactor = 1048576.0;

        /// <summary> #2409 lever 4: check certified 3D coordinate-box disjointness on size-2 clusters before ComparePoints (off: for A/B tests) </summary>
        internal bool MergePairBoxGuard = true;

        /// <summary> for tests (#2409 lever 4): wide points pre-tightened before clustering across merge_points() calls in Compute() </summary>
        internal long MergeWidePreTightened;

        /// <summary> for tests (#2409 lever 4): maximum 1D cluster size formed across merge_points() calls in Compute() </summary>
        internal int MergeMaxClusterSize;

        /// <summary> for tests (#2409 lever 4): size-2 clusters rejected by boxes_disjoint before ComparePoints across merge_points() calls </summary>
        internal long MergePairBoxRejected;

        /// <summary> for tests: record per-merge_points refresh counts in <see cref="RefreshCounts"/> </summary>
        internal bool RecordRefreshCounts = false;

        /// <summary> for tests: number of points tightened by each call to <see cref="refresh_approx_from_exact"/> when <see cref="RecordRefreshCounts"/> is true </summary>
        internal List<int> RefreshCounts;

        // Direct double approximation of a fixed-width exact point f (|X|, |Y|, |Z|, W <= 2^255 - 1, W >= 1):
        // each component is converted by FixedArith.ToDouble (#2333, IEEE 754-2019 roundTiesToEven via
        // ExactPoint3.RoundTop64, bit-identical to ExactPoint3.ToDoubleNearest), then divided by RN(W).
        // For W == 1, RN(W) = 1.0 and x / 1.0 == x bit-for-bit; for W > 1, every nonzero quotient lies in
        // [2^-256, 2^256] (normal and finite), so this agrees bit-for-bit with ExactPoint3.ApproxVector3d().
        [MethodImpl(JitHints.Optimize)]
        internal static unsafe Vector3d fixed_approx(ref FixedPoint3 f)
        {
            ulong* v = stackalloc ulong[4];
            double x = FixedArith.ToDouble(f.Get(0, v));
            double y = FixedArith.ToDouble(f.Get(1, v));
            double z = FixedArith.ToDouble(f.Get(2, v));
            double w = FixedArith.ToDouble(f.Get(3, v));
            return new Vector3d(x / w, y / w, z / w);
        }

        // Approximates a materialized FixedPoint3 and reports whether its exact homogeneous weight W is 1 (f.WIsOne,
        // NOT f.IsDouble: a W == 1 integer point with |c| > 2^53 is not IsDouble, yet its conversion has only a single
        // rounding and still obeys the W == 1 error factor 1 * U).
        [MethodImpl(JitHints.Optimize)]
        internal static Vector3d approx_of(ref FixedPoint3 f, out bool wIsOne)
        {
            wIsOne = f.WIsOne;
            return fixed_approx(ref f);
        }

        // Per-coordinate error bound for an approximation a produced from an exact point (W == 1 or W > 1) by
        // fixed_approx or ExactPoint3.ApproxVector3d (U = 2^-52, u = 2^-53, Tiny = 1e-300):
        // - W == 1 (RN(c) / 1.0 = RN(c)): |a_k - v_k| <= u |a_k| = 0.5 U |a_k| <= 1 * U * max_abs(a) + Tiny.
        // - W >  1 (normal range, fc = c(1+d1), fw = W(1+d2), a_k = (fc/fw)(1+d3), |d_i| <= u):
        //   |a_k - c/W| = |a_k| |1 - (1+d2)/((1+d1)(1+d3))| <= |a_k| ((1+u)/(1-u)^2 - 1) < 3.01 u |a_k| < 4 * U * max_abs(a).
        // - Subnormal / underflow (ExactPoint3.ApproxVector3d falls back to ToVector3d / ToDoubleRounded, #1410, single
        //   roundTiesToEven on the 2^-1074 grid): error <= 2^-1075 < 1e-300 = Tiny.
        // - Huge coordinates: if any coordinate overflows to +/-Infinity (or NaN), max_abs(a) is +Infinity (or NaN), so
        //   this returns +Infinity (or NaN), which never satisfies e < oldErr; for finite max_abs(a) <= double.MaxValue,
        //   (1 or 4) * U * max_abs(a) is an exact power-of-two scale (<= ~1.6e293) and + Tiny cannot overflow.
        [MethodImpl(JitHints.Optimize)]
        internal static double exact_approx_error(Vector3d a, bool wIsOne)
        {
            return (wIsOne ? 1 : 4) * U * max_abs(a) + Tiny;
        }

        // Monotonic radius replacement: updates (curApprox, curErr) only when the new bound e is strictly smaller than
        // curErr. The center approx may move, while the error radius strictly shrinks and every downstream reader uses
        // (approx, approxErr) only as an enclosure of the exact point, which remains sound. Because e is +Infinity or
        // NaN whenever any coordinate of a is non-finite, strict `<` also prevents replacing a finite approximation
        // with a non-finite one.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool try_tighten_approx(ref Vector3d curApprox, ref double curErr, Vector3d a, bool wIsOne)
        {
            double e = exact_approx_error(a, wIsOne);
            if (e < curErr) {
                curApprox = a;
                curErr = e;
                return true;
            }
            return false;
        }

        // (#1047) Refresh stale approx / approxErr for canonical points whose exact representation is already
        // materialized (exactRef[id] != 0) at the serial barrier at the end of merge_points(), after merge_cluster's
        // parallel barrier and before any later phase reads approx / approxErr. Each task writes only its own slot
        // (distinct ids[k]); no exact point is newly materialized, no reduction across threads; serial equals parallel
        // bit for bit.
        [MethodImpl(JitHints.Optimize)]
        void refresh_approx_from_exact(List<int> ids, int[] next)
        {
            int m = ids.Count;
            byte[] tightened = RecordRefreshCounts ? new byte[m] : null;
            gParallel.ForRange(m, (k) => {
                int id = ids[k];
                if (next[id] != id)
                    return;
                int r = exactRef[id];
                Vector3d a;
                bool wIsOne;
                if (r > 0) {
                    a = approx_of(ref fixedPoints[r - 1], out wIsOne);
                } else if (r < 0) {
                    ExactPoint3 ep = exactPoints[id].P;
                    a = ep.ApproxVector3d();
                    wIsOne = ep.W.IsOne;
                } else {
                    return;
                }
                if (try_tighten_approx(ref approx.Ref(id), ref approxErr.Ref(id), a, wIsOne) && tightened != null)
                    tightened[k] = 1;
            });
            if (tightened != null) {
                int count = 0;
                for (int k = 0; k < m; ++k)
                    count += tightened[k];
                if (RefreshCounts == null)
                    RefreshCounts = new List<int>(2);
                RefreshCounts.Add(count);
            }
        }
    }
}
