// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        // L1: per patch (in the order of firsts) and open mesh (in the order of openMeshes): the thresholded winding number
        // of the patch's first piece where it was evaluated (Antipodal meshes); per open mesh and piece whether that value
        // holds for the piece (Decided); Patch: the patch of each piece (an index into firsts, -1 for none)
        sealed class PatchOpen
        {
            public int[] Patch;
            public int[] First;
            public int[][] Value;
            public bool[][] Decided;
            public bool[] Evaluated;     // per open mesh: on the Antipodal path, so evaluated at the first piece
        }

        const int NotEvaluated = int.MinValue;

        // ---- the rounding of the Biot-Savart bounds (#1350) ----
        // Every bound below is a computed upper bound of a real number: each sum and product is followed by a factor
        // 1 + (n + c) u, with n the roundings of the chain that can make the computed value too small and c the roundings
        // of the factor itself (the product with it, 1 + k u): the derivations are at the factors. u = 2^-53, the unit
        // roundoff; E = 2^-52 bounds the relative error of ExactPoint3.ToDoubleNearest (a rounding to nearest: at most 2^-53).
        const double U = 1.0 / 9007199254740992.0;
        const double E = 2 * U;

        /// <summary>
        /// 1 + k u as a double for an even k below 2^52 (exact: k u = (k / 2) 2^-52 is a multiple of the ulp of 1; an odd k
        /// would round, possibly down). A factor f multiplies a computed value x: fl(x f) &gt;= x f (1 - u), so a factor that
        /// is to bound a chain of n roundings (1 - u)^-n &lt;= 1 + (n + 1) u (+ O(u^2), below the unit of the last place of
        /// k) carries the extra u of its own product: k = n + 1 rounded up to even
        /// </summary>
        internal static double Factor(int k)
        {
            return 1 + k * U;
        }

        /// <summary> the most terms the sum lemma of SumTermsFactor covers </summary>
        internal const int MaxSumTerms = 1 << 26;

        /// <summary>
        /// The factor of a Biot-Savart sum of at most m terms (#1350). Each term is far_term(l, c, d) = min(l / (4 pi d^2),
        /// c / (2 pi d)) for a distance d that is at most the true one (the slack, below) and a length that is at least the
        /// true one (Lengths), so the true term is at most the computed one times 1 / (1 - u)^3 (the first quotient: q =
        /// ((4 pi) d) d rounds twice, fl(pi) &lt; pi only helps, l / q once; the second: (2 pi) d once, the quotient
        /// once; the minimum of the two is below both) =: 1 + 3u + O(u^2). A left-to-right sum of m non-negative computed
        /// values has at most m - 1 roundings, so S &lt;= S_c / (1 - u)^(m-1); for x = (m - 1) u / (1 - u) &lt;= 1 this is
        /// at most exp(x) &lt;= 1 + x + x^2, with x &lt;= (m - 1) u (1 + 2u) and x^2 &lt;= 2^-27 (m - 1) u (x &lt;= 2^-27, so first order in u), so &lt;= 1 + (m - 1) u (1 + 2u + 2^-27) &lt;= 1 + (m - 0.5) u for
        /// m &lt;= 2^26 (the lemma needs it: (m - 1) u / (1 - u) stays below 2^-27). With the terms: S_true &lt;= S_c (1 +
        /// (m + 2.5001) u); the product S_c f rounds down by at most u more: f = 1 + (m + 3.5002) u, rounded up to the even
        /// k = m + 4 + (m mod 2) (n = m + 3 roundings of the chain, c = 1 + 1 for the product and the odd-k case; the
        /// 0.0002 u stands for the second-order terms, at most 3 m u^2 = 2^-27 u). The sums over the segments of one
        /// boundary (the far part of a cluster and the near terms, or all terms, or the single Total term whose sum of
        /// lengths has m - 1 roundings) have at most m = the segment count terms, so one factor covers all of them. For
        /// m &gt; 2^26 the lemma does not hold: +infinity (every bound that uses it is then +infinity, the existing "not
        /// crossed" value: the patch is evaluated piece by piece)
        /// </summary>
        internal static double SumTermsFactor(long m)
        {
            if (m > MaxSumTerms)
                return double.PositiveInfinity;
            long k = m + 4 + (m & 1);
            return Factor((int)k);
        }

        // the sum bound g (raw: a sum of far terms) times the boundary's factor; +infinity (also for g = 0, where infinity * 0
        // would be NaN) where the factor is
        internal static double sum_bound(double g, BoundaryBound b)
        {
            // (a factor below 1, or NaN: not set by boundary_bound, never a bound; above double.MaxValue: infinite)
            return b.SumFactor >= 1 && b.SumFactor <= double.MaxValue ? g * b.SumFactor : double.PositiveInfinity;
        }

        // L1/L2: the boundary of an Antipodal mesh for the Biot-Savart gradient bound (grid coordinates): segment boxes
        // and lengths, their union box, the total length and the coordinates' size; SumFactor: the factor of the sums
        // over its segments (SumTermsFactor). For ns > BoundaryBvhLeafSegments, also a binary BVH over Order[0 .. ns - 1]
        // (NodeBoxes, NodeLen, NodeDiag, NodeLeft, NodeRight, NodeLo, NodeCount) so gradient_bound refines nodes that are
        // not well-separated from the query box (e.g. pieces inside a hollow planar boundary ring, #2409).
        internal sealed class BoundaryBound
        {
            public double[] Boxes, Lengths, All;
            public double Total, Size, SumFactor;
            public int[] Order, NodeLeft, NodeRight, NodeLo, NodeCount;
            public double[] NodeBoxes, NodeLen, NodeDiag;
        }

        internal const int BoundaryBvhLeafSegments = 4;
        // (exact power of two 2^-1: zero mantissa rounding, exact 2^e scale-equivariance; accepted nodes have diag <= 2 d_k)
        internal const double BoundaryBvhAlpha = 0.5;
        // (after depth 24 spatial splits fall back to exact halving: total depth <= 24 + ceil(log2(2^31 / 4)) = 53 < 64)
        const int BoundaryBvhMaxSpatialDepth = 24;
        [ThreadStatic] static int[] gradBvhStack;

        /// <summary>
        /// L1 (docs/design/EXACT_BOOLEAN_TAIL_55928.md, section 2). For a patch (pieces of one mesh joined across edges
        /// that are not on intersection curves, without coplanar stacks) and an open mesh M on the Antipodal path:
        /// - off M, the gradient of M's generalized winding number w is the Biot-Savart field of M's boundary: at a point
        ///   at distance at least d from the box of a boundary segment s, the field of s is at most
        ///   min(|s| / (4 pi d^2), 1 / (2 pi d)); summed over the segments, G(p) bounds |grad w| on the box of piece p;
        /// - a path from the first piece's centroid runs through the pieces of the patch (a centroid, the midpoint of the
        ///   shared edge, the next centroid; just in front of the pieces, where no sheet of M crosses: the edges between
        ///   them are not on intersection curves), each part inside one piece; along it w changes by at most
        ///   acc(q) = the sum over the path's pieces p of G(p) diam(p), each piece counted on entering and on leaving
        ///   (shortest such sums by Dijkstra over the patch, from the first piece);
        /// - where the first piece's value w0 (bound e0, neither snapped nor undecided) is farther than
        ///   margin = |w0 - half| - e0 - 2e-6 > acc(q) from the nearest half-integer, the true w at q is farther than 2e-6
        ///   from every half-integer, and q's own evaluation (bound at most 1e-6) gives the same threshold as w0.
        /// A piece whose box comes within 1e-3 of the coordinates' size of a segment is not crossed (its evaluation there
        /// can be undecided); it is evaluated per piece. Deterministic: per patch independent and serial (the heap orders ties
        /// by piece index); the first piece's values are those open_winding computes for it.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        PatchOpen open_winding_per_patch(List<int> firsts, List<int>[] stack, List<int> openMeshes, int[] parent, bool[] representative, List<long> joins)
        {
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int n = output.Count, np = firsts.Count, no = openMeshes.Count;
            var po = new PatchOpen() { Patch = new int[n], First = firsts.ToArray(), Value = new int[np][], Decided = new bool[no][], Evaluated = new bool[no] };
            var bb = new BoundaryBound[no];
            for (int j = 0; j < no; ++j) {
                po.Evaluated[j] = antipodalSegments.ContainsKey(openMeshes[j]);
                if (po.Evaluated[j]) {
                    po.Decided[j] = new bool[n];
                    bb[j] = boundary_bound(antipodalSegments[openMeshes[j]]);
                }
            }
            var index = new Dictionary<int, int>(np);
            for (int k = 0; k < np; ++k)
                index[find_const(parent, firsts[k])] = k;
            for (int i = 0; i < n; ++i) {
                int k;
                po.Patch[i] = (representative[i] && stack[i] == null && index.TryGetValue(find_const(parent, i), out k)) ? k : -1;
            }
            // the adjacency of the pieces (both directions, in the order of joins)
            var start = new int[n + 1];
            if (joins != null)
                foreach (long e in joins) {
                    start[(int)(e >> 32) + 1]++;
                    start[(int)(uint)e + 1]++;
                }
            for (int i = 0; i < n; ++i)
                start[i + 1] += start[i];
            var adj = new int[start[n]];
            var fill = new int[n];
            if (joins != null)
                foreach (long e in joins) {
                    int x = (int)(e >> 32), y = (int)(uint)e;
                    adj[start[x] + fill[x]++] = y;
                    adj[start[y] + fill[y]++] = x;
                }
            long decided = 0, saved = 0;
            gParallel.ForRange(np, () => new PatchSearch(), (k, ws) => {
                if (Cancellation.IsCancellationRequested)
                    return;
                int i = po.First[k];
                po.Value[k] = new int[no];
                Center center = null;
                for (int j = 0; j < no; ++j) {
                    po.Value[k][j] = NotEvaluated;
                    if (po.Evaluated[j] == false || po.Patch[i] != k)
                        continue;
                    if (center == null) {
                        center = new Center(centroid_point(output[i], false));
                        center.Input = arr.ToInputVector(center.P);
                    }
                    double bound;
                    double w = antipodal_front_winding(i, openMeshes[j], stack[i], antipodalSegments[openMeshes[j]], center, out bound);
                    po.Value[k][j] = threshold_generalized(w);
                    if (bound < 0)
                        continue;
                    double margin = Math.Abs(w - (Math.Floor(w) + 0.5)) - bound - 2e-6;
                    int got = search(ws, k, i, margin, po.Patch, start, adj, bb[j], po.Decided[j]);
                    if (got > 0) {
                        System.Threading.Interlocked.Increment(ref decided);
                        System.Threading.Interlocked.Add(ref saved, got);
                    }
                }
            });
            perPatchDecided = decided;
            perPatchSaved = saved;
            return po;
        }

        // the work space of one worker's searches: the heap and the sums of the pieces reached
        sealed class PatchSearch
        {
            public readonly List<long> Heap = new List<long>();
            public readonly List<double> HeapKey = new List<double>();
            public readonly Dictionary<int, double> Acc = new Dictionary<int, double>();
            public readonly Dictionary<int, double> Cost = new Dictionary<int, double>();
        }

        // L1: Dijkstra from the first piece i over the pieces of patch k by acc (each piece's G diam on entering and on
        // leaving), every piece reached with acc below margin decided (the first piece excluded: its value is its own);
        // returns how many
        [MethodImpl(JitHints.Optimize)]
        int search(PatchSearch ws, int k, int first, double margin, int[] patch, int[] start, int[] adj, BoundaryBound b, bool[] decided)
        {
            if (!(margin > 0))
                return 0;
            ws.Acc.Clear(); ws.Cost.Clear(); ws.Heap.Clear(); ws.HeapKey.Clear();
            double c0 = piece_cost(first, b, ws.Cost);
            if (double.IsInfinity(c0))
                return 0;
            ws.Acc[first] = 0;
            heap_push(ws, 0, first);
            int count = 0;
            while (ws.Heap.Count > 0) {
                double a; int p;
                heap_pop(ws, out a, out p);
                if (ws.Acc[p] < a)
                    continue;
                if (p != first && decided[p] == false) {
                    decided[p] = true;
                    count++;
                }
                double cp = piece_cost(p, b, ws.Cost);
                for (int e = start[p]; e < start[p + 1]; ++e) {
                    int q = adj[e];
                    if (patch[q] != k)
                        continue;
                    double cq = piece_cost(q, b, ws.Cost);
                    // (the sum of three non-negative values rounds twice, so the true sum is at most the computed one times
                    // (1 + 2.0001u) = 1 + 2.2e-16; the factor 1 + 1e-12 is 4500 times that and is kept, not derived: it also
                    // keeps the decisions as they were, #1350)
                    double aq = (a + cp + cq) * (1 + 1e-12);
                    if (!(aq < margin))
                        continue;
                    double old;
                    if (ws.Acc.TryGetValue(q, out old) && old <= aq)
                        continue;
                    ws.Acc[q] = aq;
                    heap_push(ws, aq, q);
                }
            }
            return count;
        }

        // G(p) diam(p) of piece p (grid coordinates; the corners' approximations widened by their error bounds), cached;
        // +infinity where p's box comes within 1e-3 of the coordinates' size of a segment
        [MethodImpl(JitHints.Optimize)]
        double piece_cost(int p, BoundaryBound b, Dictionary<int, double> cache)
        {
            double cost;
            if (cache.TryGetValue(p, out cost))
                return cost;
            var ot = arr.Output[p];
            var box = new double[6];
            double diam = 0;
            Vector3d pa = arr.Approx(ot.A), pb = arr.Approx(ot.B), pc = arr.Approx(ot.C);
            double err = arr.ApproxError(ot.A) + arr.ApproxError(ot.B) + arr.ApproxError(ot.C);
            for (int q = 0; q < 3; ++q) {
                box[q] = MathUtil.MinExact(pa[q], MathUtil.MinExact(pb[q], pc[q])) - err;
                box[q + 3] = MathUtil.MaxExact(pa[q], MathUtil.MaxExact(pb[q], pc[q])) + err;
            }
            diam = piece_diameter(pa, pb, pc, err);
            cost = gradient_bound(box, 0, b) * diam;
            cache[p] = cost;
            return cost;
        }

        /// <summary>
        /// An upper bound of the diameter of a piece (piece_cost): its corners lie within e_i per coordinate of the
        /// approximations pa, pb, pc (ApproxError), err = e_A + e_B + e_C. An edge of the true piece is at most its computed
        /// length (1 + 4u) (Distance, as boundary_bound: n = 4) plus sqrt(3) (e_i + e_j) (the Euclidean norm of two
        /// per-coordinate errors) &lt;= sqrt(3) err, since err &gt;= e_i + e_j (the two roundings of the sum leave err_c &gt;= (1 -
        /// u)^2 err). So 2 err_c &gt;= sqrt(3) (e_i + e_j) 2 / sqrt(3) (1 - u)^2: the margin 2 / sqrt(3) = 1.1547 absorbs the
        /// roundings of err and of the sum below. fl(M + 2 err_c) &gt;= (M + 2 err_c) (1 - u); the cost then takes a product
        /// with G and one more rounding: (1 - u)^3 f &gt;= 1 + 4u needs f &gt;= 1 + 7.0001u, so k = 8 (n = 4, c = 4). The corners
        /// of arr.Approx are not integers, and a subnormal product or difference is rounded by an absolute 0.5 eps: both are
        /// absorbed by the 2e-6 of the margin (a piece is decided only more than 2e-6 from every half-integer). Before: (1 +
        /// 1e-12)
        /// </summary>
        internal static double piece_diameter(Vector3d pa, Vector3d pb, Vector3d pc, double err)
        {
            return (MathUtil.MaxExact(pa.Distance(pb), MathUtil.MaxExact(pb.Distance(pc), pc.Distance(pa))) + 2 * err) * Factor(8);
        }

        internal static BoundaryBound boundary_bound(Vector3d[] g)
        {
            int ns = g.Length / 2;
            var b = new BoundaryBound() { Boxes = new double[6 * ns], Lengths = new double[ns],
                All = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity } };
            for (int t = 0; t < ns; ++t) {
                Vector3d x = g[2 * t], y = g[2 * t + 1];
                for (int q = 0; q < 3; ++q) {
                    b.Boxes[6 * t + q] = MathUtil.MinExact(x[q], y[q]);
                    b.Boxes[6 * t + q + 3] = MathUtil.MaxExact(x[q], y[q]);
                    b.All[q] = MathUtil.MinExact(b.All[q], b.Boxes[6 * t + q]);
                    b.All[q + 3] = MathUtil.MaxExact(b.All[q + 3], b.Boxes[6 * t + q + 3]);
                }
                // The length of the true segment, between the exact grid points X, Y of which x, y are the doubles
                // (antipodal_grid: ExactPoint3.ToDoubleNearest, each coordinate off by at most 2^-53 relative, #1350, #2261):
                //   |X - Y| <= |x - y| + |X - x| + |Y - y|,  |X - x| <= E (1 + 3u) |x|_1  (|X_i| <= |x_i| / (1 - E)).
                // |x - y| from Distance: the grid values are integers, so a difference is 0 or at least 1 and its square does
                // not underflow; an overflow gives +infinity (a bound of any length, the term is then limited by the count).
                // The three differences, their squares and the two additions leave the computed square sum at least
                // (1 - u)^5 of the true one, so |x - y| <= D (1 - u)^-3.5 <= D (1 + 4u) (n = 4: the square root halves
                // the 5). R = |x|_1 + |y|_1 rounds 5 times (the deepest term 3): R_true <= R_c (1 + 4u); E R_c is exact
                // (a power of two). The endpoint term E (1 + 3u) R_true <= E R_c (1 + 7.0001u) and D (1 + 4u) are both at most
                // (D + E R_c) (1 + 7.0001u); the sum T = fl(D + E R_c) is at least (D + E R_c) (1 - u), so
                // |X - Y| <= T (1 + 8.0002u), and the product T f rounds down by at most u more: f >= 1 + 9.0003u, the
                // even k = 10 (n = 8, c = 2). Before: D (1 + 1e-15), without the endpoint term
                double dist = x.Distance(y);
                double r = (Math.Abs(x.x) + Math.Abs(x.y) + Math.Abs(x.z)) + (Math.Abs(y.x) + Math.Abs(y.y) + Math.Abs(y.z));
                b.Lengths[t] = (dist + E * r) * Factor(10);
                b.Total += b.Lengths[t];
                b.Size = MathUtil.MaxExact(b.Size, MathUtil.MaxExact(Math.Abs(x.x) + Math.Abs(x.y) + Math.Abs(x.z), Math.Abs(y.x) + Math.Abs(y.y) + Math.Abs(y.z)));
            }
            b.SumFactor = SumTermsFactor(ns);
            if (ns > BoundaryBvhLeafSegments)
                build_bb_bvh(b);
            return b;
        }

        // #2409: binary BVH over b's ns > BoundaryBvhLeafSegments boundary segments for gradient_bound.
        // Deterministic (in-place 2-pointer midpoint partition along the longest centroid-box axis, ties X < Y < Z,
        // falling back to exact halving when a side is empty or depth >= BoundaryBvhMaxSpatialDepth) and exact bit-for-bit
        // scale-equivariant under every power-of-2 similarity (only 0.5 * a +/- 0.5 * b, MinExact/MaxExact, and scaled_norm).
        static void build_bb_bvh(BoundaryBound b)
        {
            int ns = b.Lengths.Length;
            var order = new int[ns];
            var midX = new double[ns];
            var midY = new double[ns];
            var midZ = new double[ns];
            for (int t = 0; t < ns; ++t) {
                order[t] = t;
                midX[t] = 0.5 * b.Boxes[6 * t] + 0.5 * b.Boxes[6 * t + 3];
                midY[t] = 0.5 * b.Boxes[6 * t + 1] + 0.5 * b.Boxes[6 * t + 4];
                midZ[t] = 0.5 * b.Boxes[6 * t + 2] + 0.5 * b.Boxes[6 * t + 5];
            }
            int initCap = Math.Max(8, (ns / 2) + 8);
            var nLeft = new List<int>(initCap);
            var nRight = new List<int>(initCap);
            var nLo = new List<int>(initCap);
            var nCount = new List<int>(initCap);
            var nBoxes = new List<double>(6 * initCap);
            var nLen = new List<double>(initCap);
            var nDiag = new List<double>(initCap);
            build_bb_node(b, order, midX, midY, midZ, 0, ns, 0, nLeft, nRight, nLo, nCount, nBoxes, nLen, nDiag);
            b.Order = order;
            b.NodeLeft = nLeft.ToArray();
            b.NodeRight = nRight.ToArray();
            b.NodeLo = nLo.ToArray();
            b.NodeCount = nCount.ToArray();
            b.NodeBoxes = nBoxes.ToArray();
            b.NodeLen = nLen.ToArray();
            b.NodeDiag = nDiag.ToArray();
        }

        static int build_bb_node(BoundaryBound b, int[] order, double[] midX, double[] midY, double[] midZ,
            int lo, int hi, int depth, List<int> nLeft, List<int> nRight, List<int> nLo, List<int> nCount,
            List<double> nBoxes, List<double> nLen, List<double> nDiag)
        {
            int k = nLeft.Count;
            nLeft.Add(-1);
            nRight.Add(-1);
            nLo.Add(lo);
            nCount.Add(hi - lo);
            int bo = nBoxes.Count;
            for (int q = 0; q < 6; ++q)
                nBoxes.Add(0);
            nLen.Add(0);
            nDiag.Add(0);

            if (hi - lo <= BoundaryBvhLeafSegments) {
                double bx0 = double.PositiveInfinity, by0 = double.PositiveInfinity, bz0 = double.PositiveInfinity;
                double bx1 = double.NegativeInfinity, by1 = double.NegativeInfinity, bz1 = double.NegativeInfinity;
                double len = 0;
                for (int i = lo; i < hi; ++i) {
                    int t = order[i];
                    int o = 6 * t;
                    bx0 = MathUtil.MinExact(bx0, b.Boxes[o]);
                    by0 = MathUtil.MinExact(by0, b.Boxes[o + 1]);
                    bz0 = MathUtil.MinExact(bz0, b.Boxes[o + 2]);
                    bx1 = MathUtil.MaxExact(bx1, b.Boxes[o + 3]);
                    by1 = MathUtil.MaxExact(by1, b.Boxes[o + 4]);
                    bz1 = MathUtil.MaxExact(bz1, b.Boxes[o + 5]);
                    len += b.Lengths[t];
                }
                nBoxes[bo] = bx0; nBoxes[bo + 1] = by0; nBoxes[bo + 2] = bz0;
                nBoxes[bo + 3] = bx1; nBoxes[bo + 4] = by1; nBoxes[bo + 5] = bz1;
                nLen[k] = len;
                nDiag[k] = scaled_norm(bx1 - bx0, by1 - by0, bz1 - bz0);
                return k;
            }

            int mid;
            if (depth < BoundaryBvhMaxSpatialDepth) {
                double cx0 = double.PositiveInfinity, cy0 = double.PositiveInfinity, cz0 = double.PositiveInfinity;
                double cx1 = double.NegativeInfinity, cy1 = double.NegativeInfinity, cz1 = double.NegativeInfinity;
                for (int i = lo; i < hi; ++i) {
                    int t = order[i];
                    cx0 = MathUtil.MinExact(cx0, midX[t]); cx1 = MathUtil.MaxExact(cx1, midX[t]);
                    cy0 = MathUtil.MinExact(cy0, midY[t]); cy1 = MathUtil.MaxExact(cy1, midY[t]);
                    cz0 = MathUtil.MinExact(cz0, midZ[t]); cz1 = MathUtil.MaxExact(cz1, midZ[t]);
                }
                double sx = 0.5 * cx1 - 0.5 * cx0;
                double sy = 0.5 * cy1 - 0.5 * cy0;
                double sz = 0.5 * cz1 - 0.5 * cz0;
                int ax = 0;
                double best = sx;
                if (sy > best) { ax = 1; best = sy; }
                if (sz > best) { ax = 2; best = sz; }
                if (best > 0 && best <= double.MaxValue) {
                    double[] coords = ax == 0 ? midX : (ax == 1 ? midY : midZ);
                    double pivot = ax == 0 ? (0.5 * cx0 + 0.5 * cx1) : (ax == 1 ? (0.5 * cy0 + 0.5 * cy1) : (0.5 * cz0 + 0.5 * cz1));
                    int i = lo, j = hi - 1;
                    while (i <= j) {
                        while (i <= j && coords[order[i]] < pivot) ++i;
                        while (i <= j && !(coords[order[j]] < pivot)) --j;
                        if (i < j) {
                            int tmp = order[i]; order[i] = order[j]; order[j] = tmp;
                            ++i; --j;
                        }
                    }
                    mid = (i > lo && i < hi) ? i : (lo + (hi - lo) / 2);
                } else {
                    mid = lo + (hi - lo) / 2;
                }
            } else {
                mid = lo + (hi - lo) / 2;
            }

            int left = build_bb_node(b, order, midX, midY, midZ, lo, mid, depth + 1, nLeft, nRight, nLo, nCount, nBoxes, nLen, nDiag);
            int right = build_bb_node(b, order, midX, midY, midZ, mid, hi, depth + 1, nLeft, nRight, nLo, nCount, nBoxes, nLen, nDiag);
            nLeft[k] = left;
            nRight[k] = right;
            int loB = 6 * left, roB = 6 * right;
            double x0 = MathUtil.MinExact(nBoxes[loB], nBoxes[roB]);
            double y0 = MathUtil.MinExact(nBoxes[loB + 1], nBoxes[roB + 1]);
            double z0 = MathUtil.MinExact(nBoxes[loB + 2], nBoxes[roB + 2]);
            double x1 = MathUtil.MaxExact(nBoxes[loB + 3], nBoxes[roB + 3]);
            double y1 = MathUtil.MaxExact(nBoxes[loB + 4], nBoxes[roB + 4]);
            double z1 = MathUtil.MaxExact(nBoxes[loB + 5], nBoxes[roB + 5]);
            nBoxes[bo] = x0; nBoxes[bo + 1] = y0; nBoxes[bo + 2] = z0;
            nBoxes[bo + 3] = x1; nBoxes[bo + 4] = y1; nBoxes[bo + 5] = z1;
            nLen[k] = nLen[left] + nLen[right];
            nDiag[k] = scaled_norm(x1 - x0, y1 - y0, z1 - z0);
            return k;
        }

        // a binary min-heap of (key, piece), ties by piece
        static bool heap_less(PatchSearch ws, int x, int y)
        {
            return ws.HeapKey[x] < ws.HeapKey[y] || (ws.HeapKey[x] == ws.HeapKey[y] && ws.Heap[x] < ws.Heap[y]);
        }

        static void heap_push(PatchSearch ws, double key, int p)
        {
            ws.Heap.Add(p); ws.HeapKey.Add(key);
            int c = ws.Heap.Count - 1;
            while (c > 0) {
                int up = (c - 1) / 2;
                if (heap_less(ws, c, up) == false)
                    break;
                heap_swap(ws, c, up);
                c = up;
            }
        }

        static void heap_pop(PatchSearch ws, out double key, out int p)
        {
            key = ws.HeapKey[0]; p = (int)ws.Heap[0];
            int last = ws.Heap.Count - 1;
            heap_swap(ws, 0, last);
            ws.Heap.RemoveAt(last); ws.HeapKey.RemoveAt(last);
            int c = 0;
            while (true) {
                int l = 2 * c + 1, r = l + 1, m = c;
                if (l < ws.Heap.Count && heap_less(ws, l, m)) m = l;
                if (r < ws.Heap.Count && heap_less(ws, r, m)) m = r;
                if (m == c)
                    break;
                heap_swap(ws, c, m);
                c = m;
            }
        }

        static void heap_swap(PatchSearch ws, int x, int y)
        {
            long t = ws.Heap[x]; ws.Heap[x] = ws.Heap[y]; ws.Heap[y] = t;
            double u = ws.HeapKey[x]; ws.HeapKey[x] = ws.HeapKey[y]; ws.HeapKey[y] = u;
        }

        // the distance of two boxes (min x, y, z, max x, y, z at offsets a and b), 0 where they overlap
        internal static double box_distance(double[] x, int a, double[] y, int b)
        {
            double sum = 0;
            for (int q = 0; q < 3; ++q) {
                double gap = MathUtil.MaxExact(0, MathUtil.MaxExact(x[a + q] - y[b + q + 3], y[b + q] - x[a + q + 3]));
                sum += gap * gap;
            }
            // (#719: an overflowed sum of squares would give an infinite distance and far_term a zero bound: then the norm
            // of the gaps without squaring them; an underflowed one gives a smaller distance, which only weakens the bound)
            return sum <= 1e300 ? Math.Sqrt(sum) : box_distance_scaled(x, a, y, b);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static double box_distance_scaled(double[] x, int a, double[] y, int b)
        {
            double g0 = MathUtil.MaxExact(0, MathUtil.MaxExact(x[a] - y[b + 3], y[b] - x[a + 3]));
            double g1 = MathUtil.MaxExact(0, MathUtil.MaxExact(x[a + 1] - y[b + 4], y[b + 1] - x[a + 4]));
            double g2 = MathUtil.MaxExact(0, MathUtil.MaxExact(x[a + 2] - y[b + 5], y[b + 2] - x[a + 5]));
            return scaled_norm(g0, g1, g2);
        }

        /// <summary>
        /// #719: the norm of (x, y, z) without the overflow or underflow of its squares: the vector scaled exactly by
        /// 2^-e, e the exponent of its largest component, the norm of that (rounded as the plain one) scaled back. 0 for
        /// the zero vector, +infinity for an infinite component, NaN for a NaN one. Only the out-of-range paths of the
        /// Antipodal sum and of box_distance call it (not inlined: the callers keep their vectors in registers)
        /// </summary>
        [MethodImpl(MethodImplOptions.NoInlining)]
        internal static double scaled_norm(double x, double y, double z)
        {
            double m = MathUtil.MaxExact(Math.Abs(x), MathUtil.MaxExact(Math.Abs(y), Math.Abs(z)));
            if (m == 0 || double.IsNaN(m) || double.IsInfinity(m))
                return m;           // (Math.Max propagates NaN on every target)
            int e = (int)((BitConverter.DoubleToInt64Bits(m) >> 52) & 0x7FF) - 1023;
            if (e == -1023)
                e = -1022;          // (subnormal: 2^1022 brings it to at least 2^-52)
            double u = ExactPoint3.ScaleB(x, -e), v = ExactPoint3.ScaleB(y, -e), w = ExactPoint3.ScaleB(z, -e);
            return ExactPoint3.ScaleB(Math.Sqrt(u * u + v * v + w * w), e);
        }

        /// <summary>
        /// the Biot-Savart terms of L1 and L2's gradient bounds: min(length / (4 pi d^2), count / (2 pi d)) for a set of
        /// segments of that total length and count at distance at least d. Where 4 pi d^2 is a finite double the old
        /// expression (bit-identical, except a subnormal result, which gets 2 eps added, #1350); where it overflowed (#719: the term became 0, an unsound bound of a gradient that is
        /// not zero) the quotients one at a time, at least the smallest positive double where that underflows (the true
        /// term is below it but not 0), and +infinity where it is not a number (an infinite length or a NaN distance)
        /// </summary>
        internal static double far_term(double length, double count, double d)
        {
            double q = 4 * Math.PI * d * d;
            if (q <= double.MaxValue) {
                double r = MathUtil.MinExact(length / q, count / (2 * Math.PI * d));
                // (#1350: a subnormal quotient is rounded to a multiple of 2^-1074, an absolute error of half of it per
                // division, not the relative u of the SumTermsFactor: the division leaves at most 0.5 eps, the two roundings
                // of q (relative u each, below 2^-1022: 2u 2^-1022 = 1 eps) at most 1 eps, and fl(pi) < pi takes back
                // 0.35u 2^-1022 = 0.18 eps: at most 0.5 + 1 - 0.18 = about 1.33 eps below 2^-1022 (a result of 1.026 eps above the
                // plain quotient is reached, so 1 eps would not do); 2 eps covers it, where the true term is positive, which
                // a quotient that underflowed to 0 would lose: length > 0 and count > 0)
                return r < 2.2250738585072014E-308 && length > 0 && count > 0 ? r + 2 * double.Epsilon : r;
            }
            return far_term_overflow(length, count, d);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static double far_term_overflow(double length, double count, double d)
        {
            double r = MathUtil.MinExact(length / d / d / (4 * Math.PI), count / d / (2 * Math.PI));
            if (double.IsNaN(r))
                return double.PositiveInfinity;
            // (rounded up, so that it bounds the true term: the three roundings of each quotient, relative 2^-53 each in the
            // normal range, absolute half a subnormal ulp each below it; and positive where the true term is, which an
            // underflow to 0 would lose; review of #759)
            // (the factor: the first quotient is three divisions, the second two, the minimum is below both, so the true term
            // is at most r (1 - u)^-3 <= r (1 + 3.0001u); fl(r f) >= r f (1 - u) needs f >= 1 + 4.0002u: k = 6 (n = 3, c = 3;
            // and 4 eps for the subnormal part, as above). Before: (1 + 1e-15))
            return length > 0 || count > 0 ? r * Factor(6) + 4 * double.Epsilon : r;
        }

        void prepare_antipodal_meshes()
        {
            if (antipodalPrepared)
                return;
            antipodalPrepared = true;
            int nm = arr.Meshes.Count;
            OpenBoundarySegments = new int[nm];
            for (int m = 0; m < nm; ++m) {
                OpenBoundarySegments[m] = -1;
                if (ExactWinding[m] || (sheetRole != null && sheetRole[m]))
                    continue;
                if (arr.Meshes[m].TriangleCount >= AntipodalMaxTriangles) {
                    OpenBoundarySegments[m] = -2;
                    continue;
                }
                Vector3d[] segments = BoundarySegments(arr.Meshes[m]);
                OpenBoundarySegments[m] = segments.Length / 2;
                if (segments.Length / 2 < AntipodalMaxBoundarySegments) {
                    antipodalSegments[m] = antipodal_grid(segments);
                    antipodalExact[m] = antipodal_exact(segments);
                    antipodalFar[m] = far_points(m, 64);
                    antipodalFar[m].Segments = antipodalFar[m].Shift > 0 ? antipodal_grid(segments, antipodalFar[m].Shift) : antipodalSegments[m];
                    if (AntipodalHierarchical && segments.Length / 2 >= AntipodalTreeMinSegments)
                        antipodalFar[m].Tree = AntipodalTree.Build(antipodalFar[m].Segments);
                    // (#1587: the fast-winding tree of the rim's branch, built on first use; the dictionary is filled here,
                    // serially, and only read by the parallel evaluation)
                    antipodalWindingTrees[m] = new TreeSlot();
                }
            }
        }

        bool should_cull_open_regions(List<DMesh3> inputs, bool[] sheet)
        {
            if (r1FallbackNoCull || CullOpenRegions == false || WindingPredicate is not null || sheet != null)
                return false;
            if (CoverMesh != null)
                return false;       // (the lines that covers leave out are no touches: TouchesMesh would miss them)
            if (inputs.Count < 2 || inputs.Count > 64)
                return false;
            if (Operation != Operations.Union && Operation != Operations.Difference && Operation != Operations.Intersection)
                return false;
            if (UnresolvedByFastWinding == false)
                return false;
            if (RecordCertificate || RetainClassification)
                return false;
            int openCount = 0;
            bool hasAntipodalCandidate = false;
            for (int m = 0; m < inputs.Count; ++m) {
                if (ExactWinding[m])
                    continue;
                openCount++;
                if (inputs[m].TriangleCount < AntipodalMaxTriangles)
                    hasAntipodalCandidate = true;
            }
            if (openCount < 2 || hasAntipodalCandidate == false)
                return false;
            if (Operation == Operations.Difference) {
                // Difference(A \ B): an open mesh X != 0 can only be discarded by Y == 0 (if Y == 0 is open and Antipodal);
                // X == 0 can be discarded by any open Antipodal Y > 0.
                if (ExactWinding[0] == false && inputs[0].TriangleCount < AntipodalMaxTriangles)
                    return true;
                if (ExactWinding[0])
                    return false;
                for (int m = 1; m < inputs.Count; ++m)
                    if (ExactWinding[m] == false && inputs[m].TriangleCount < AntipodalMaxTriangles)
                        return true;
                return false;
            }
            return true;
        }

        /// <summary>
        /// #2409 R1: early classification and culling of connected regions of input triangles of an open mesh X
        /// with no intersection/touch with another Antipodal open mesh Y and finite Biot-Savart gradient bound G_Y,
        /// before merge.crossings and triangulation.
        /// Soundness lemma:
        /// - Every triangle ti in the region has TouchesMesh(ti, Y) == false and is not on an active cross-mesh
        ///   coplanar plane, so closed_tri(ti) is disjoint from Y's surface; every arrangement piece q of ti
        ///   lies inside closed_tri(ti), and its box in triCost contains all exact corners of ti, hence ti itself.
        /// - A certified Antipodal seed evaluation at the exact centroid of ti0 gives w0 (bound e0 &lt;= 1e-6, neither
        ///   snapped nor undecided), with margin = |w0 - half| - e0 - 2e-6 &gt; 0 and threshold_generalized(w0)
        ///   discarding X under Operation (Union: w_Y &gt; 0.5; Intersection: w_Y &lt; 0.5; Difference: X==0 &amp; w_Y&gt;0.5,
        ///   or X&gt;0 &amp; w_0&lt;0.5).
        /// - Dijkstra accumulates conservative hop bounds next = (a + cp + cq) * (1 + 1e-15) >= a + cp + cq over
        ///   edges of X (where triCost = gradient_bound(box(t), bbY) * piece_diameter(t)). Where c0 &lt; margin on ti0
        ///   or acc(t) &lt; margin on reached t, every point x in t satisfies |w_Y(x) - w0| &lt;= acc &lt; margin, so
        ///   |w_Y(x) - half| &gt; 2e-6; direct Antipodal evaluation (1e-6) agrees on every sub-piece (rim-branch
        ///   exception as in L1/L2 where direct evaluation falls back to WideBound or FastWinding).
        /// - Un-cull fixpoint preserves coplanar stacks identically (Rule A) and non-manifold edges of valence &gt;= 3
        ///   in join_pieces / safeSurfaceEdges (Rule B) identically to master.
        /// </summary>
        bool r1_pair_discards_positive(int x, int y, out bool discardIfPos)
        {
            discardIfPos = false;
            if (y == x || ExactWinding[y] || arr.Meshes[y].TriangleCount >= AntipodalMaxTriangles)
                return false;
            if (Operation == Operations.Union) {
                discardIfPos = true;
                return true;
            }
            if (Operation == Operations.Intersection) {
                discardIfPos = false;
                return true;
            }
            if (Operation == Operations.Difference) {
                if (x == 0 && y > 0) {
                    discardIfPos = true;
                    return true;
                }
                if (x > 0 && y == 0) {
                    discardIfPos = false;
                    return true;
                }
            }
            return false;
        }

        internal void PostIntersectionCullOpen()
        {
            int nm = arr.Meshes.Count;
            bool hasActive = arr.HasActiveCoplanarPlanes;
            bool anyEligibleCut = false;
            for (int x = 0; x < nm && anyEligibleCut == false; ++x) {
                if (ExactWinding[x])
                    continue;
                List<int> mtris = arr.MeshTriangles[x];
                int nx = mtris.Count;
                if (nx == 0)
                    continue;
                bool hasCandidateY = false;
                for (int y = 0; y < nm; ++y) {
                    bool dummyPos;
                    if (r1_pair_discards_positive(x, y, out dummyPos)) {
                        hasCandidateY = true;
                        break;
                    }
                }
                if (hasCandidateY == false)
                    continue;
                for (int k = 0; k < nx; ++k) {
                    int ti = mtris[k];
                    var t = arr.Triangles[ti];
                    if ((t.Segments.Count == 0 && t.Points.Count == 0)
                        || t.Degenerate || arr.Culled[ti]
                        || (hasActive && arr.IsOnActiveCoplanarPlane(ti)))
                        continue;
                    for (int y = 0; y < nm; ++y) {
                        bool dummyPos;
                        if (r1_pair_discards_positive(x, y, out dummyPos) && arr.TouchesMesh(ti, y) == false) {
                            anyEligibleCut = true;
                            break;
                        }
                    }
                    if (anyEligibleCut)
                        break;
                }
            }
            if (anyEligibleCut == false)
                return;

            prepare_antipodal_meshes();
            if (antipodalSegments.Count == 0)
                return;
            int nTris = arr.Triangles.Count;
            var bbCache = new BoundaryBound[nm];
            var culledByPositive = new int[nTris];
            for (int ti = 0; ti < nTris; ++ti)
                culledByPositive[ti] = -1;

            var nmGroups = new List<int[]>();
            var triToNmEdges = new Dictionary<int, List<int>>();
            var triCostBuf = new double[6];
            var heapNode = new List<int>();
            var heapKey = new List<double>();
            var dijkVisited = new List<int>();
            var stack = new List<int>();
            var comp = new List<int>();
            var cutTris = new List<int>();

            var candidatesY = new List<int>();
            var candidatesPos = new List<bool>();

            for (int x = 0; x < nm; ++x) {
                if (ExactWinding[x])
                    continue;
                List<int> mtris = arr.MeshTriangles[x];
                int nx = mtris.Count;
                if (nx == 0)
                    continue;
                candidatesY.Clear();
                candidatesPos.Clear();
                for (int y = 0; y < nm; ++y) {
                    bool discardIfPos;
                    if (antipodalSegments.ContainsKey(y) && r1_pair_discards_positive(x, y, out discardIfPos)) {
                        candidatesY.Add(y);
                        candidatesPos.Add(discardIfPos);
                    }
                }
                if (candidatesY.Count == 0)
                    continue;

                bool anyCulledInMesh = false;
                for (int cy = 0; cy < candidatesY.Count; ++cy) {
                    int y = candidatesY[cy];
                    bool discardIfPos = candidatesPos[cy];
                    cutTris.Clear();
                    for (int k = 0; k < nx; ++k) {
                        int ti = mtris[k];
                        var t = arr.Triangles[ti];
                        if ((t.Segments.Count == 0 && t.Points.Count == 0)
                            || t.Degenerate || arr.Culled[ti] || arr.PostCulled[ti]
                            || arr.TouchesMesh(ti, y) || (hasActive && arr.IsOnActiveCoplanarPlane(ti)))
                            continue;
                        cutTris.Add(ti);
                    }
                    int nCut = cutTris.Count;
                    if (nCut == 0)
                        continue;

                    int[] adjStart, adj;
                    build_cut_edge_adjacency(cutTris, out adjStart, out adj);
                    var triCost = new double[nCut];
                    var acc = new double[nCut];
                    var inQueueOrComp = new bool[nCut];

                    BoundaryBound bbY = bbCache[y] ?? (bbCache[y] = boundary_bound(antipodalSegments[y]));
                    Vector3d[] segsY = antipodalSegments[y];

                    for (int k = 0; k < nCut; ++k) {
                        acc[k] = double.PositiveInfinity;
                        inQueueOrComp[k] = false;
                        int ti = cutTris[k];
                        Index3i c = arr.Triangles[ti].Corners;
                        Vector3d pa = arr.Approx(c.a), pb = arr.Approx(c.b), pc = arr.Approx(c.c);
                        double err = arr.ApproxError(c.a) + arr.ApproxError(c.b) + arr.ApproxError(c.c);
                        for (int q = 0; q < 3; ++q) {
                            triCostBuf[q] = MathUtil.MinExact(pa[q], MathUtil.MinExact(pb[q], pc[q])) - err;
                            triCostBuf[q + 3] = MathUtil.MaxExact(pa[q], MathUtil.MaxExact(pb[q], pc[q])) + err;
                        }
                        double diam = piece_diameter(pa, pb, pc, err);
                        double cost = gradient_bound(triCostBuf, 0, bbY) * diam;
                        triCost[k] = cost < double.PositiveInfinity ? cost : double.PositiveInfinity;
                    }

                    for (int root = 0; root < nCut; ++root) {
                        if (inQueueOrComp[root] || double.IsInfinity(triCost[root]))
                            continue;
                        comp.Clear();
                        stack.Clear();
                        inQueueOrComp[root] = true;
                        stack.Add(root);
                        while (stack.Count > 0) {
                            int cur = stack[stack.Count - 1];
                            stack.RemoveAt(stack.Count - 1);
                            comp.Add(cur);
                            for (int e = adjStart[cur]; e < adjStart[cur + 1]; ++e) {
                                int nb = adj[e];
                                if (inQueueOrComp[nb] == false && double.IsInfinity(triCost[nb]) == false) {
                                    inQueueOrComp[nb] = true;
                                    stack.Add(nb);
                                }
                            }
                        }
                        if (comp.Count > 1)
                            ExactMeshArrangement.MergeSortInts(comp, new int[comp.Count], 0, comp.Count);
                        cull_finite_g_component(cutTris, comp, adjStart, adj, triCost, y, discardIfPos,
                            segsY, culledByPositive, acc, dijkVisited, heapNode, heapKey);
                    }
                    anyCulledInMesh = true;
                }

                if (anyCulledInMesh)
                    collect_culled_nonmanifold_groups(mtris, nmGroups, triToNmEdges);
            }

            // Un-cull fixpoint: Rule A (coplanar stack integrity) + Rule B (non-manifold valence >= 3 seam edge integrity).
            uncull_fixpoint(nTris, nmGroups, triToNmEdges);

            int culledCount = 0;
            for (int ti = 0; ti < nTris; ++ti) {
                if (arr.PostCulled[ti]) {
                    culledCount++;
                    int by = culledByPositive[ti];
                    if (by >= 0) {
                        if (r1CulledBy == null)
                            r1CulledBy = new bool[nm];
                        r1CulledBy[by] = true;
                    }
                }
            }
            arr.PostCulledCount = culledCount;
            OpenRegionCulled = culledCount;
        }

        void collect_culled_nonmanifold_groups(List<int> mtris, List<int[]> nmGroups,
            Dictionary<int, List<int>> triToNmEdges)
        {
            int nx = mtris.Count;
            Dictionary<long, int> edgeToGroup = null;
            List<List<int>> edgeGroups = null;
            for (int k = 0; k < nx; ++k) {
                int ti = mtris[k];
                if (arr.PostCulled[ti] == false)
                    continue;
                if (edgeToGroup == null) {
                    edgeToGroup = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                    edgeGroups = new List<List<int>>();
                }
                Index3i c = arr.Triangles[ti].Corners;
                int c0 = arr.Canonical(c.a), c1 = arr.Canonical(c.b), c2 = arr.Canonical(c.c);
                register_culled_edge(c0, c1, edgeToGroup, edgeGroups);
                register_culled_edge(c1, c2, edgeToGroup, edgeGroups);
                register_culled_edge(c2, c0, edgeToGroup, edgeGroups);
            }
            if (edgeGroups == null || edgeGroups.Count == 0)
                return;
            for (int k = 0; k < nx; ++k) {
                int ti = mtris[k];
                var t = arr.Triangles[ti];
                if (t.Degenerate || arr.Culled[ti])
                    continue;
                Index3i c = t.Corners;
                int c0 = arr.Canonical(c.a), c1 = arr.Canonical(c.b), c2 = arr.Canonical(c.c);
                add_tri_to_edge_group(c0, c1, ti, edgeToGroup, edgeGroups);
                add_tri_to_edge_group(c1, c2, ti, edgeToGroup, edgeGroups);
                add_tri_to_edge_group(c2, c0, ti, edgeToGroup, edgeGroups);
            }
            for (int gid = 0; gid < edgeGroups.Count; ++gid) {
                List<int> list = edgeGroups[gid];
                if (list.Count < 3)
                    continue;
                var grp = new int[list.Count];
                int eid = nmGroups.Count;
                for (int i = 0; i < list.Count; ++i) {
                    int gti = list[i];
                    grp[i] = gti;
                    List<int> eids;
                    if (triToNmEdges.TryGetValue(gti, out eids) == false)
                        triToNmEdges[gti] = eids = new List<int>(2);
                    eids.Add(eid);
                }
                nmGroups.Add(grp);
            }
        }

        static void register_culled_edge(int u, int v, Dictionary<long, int> edgeToGroup, List<List<int>> edgeGroups)
        {
            if (u == v)
                return;
            long ek = ExactMeshArrangement.EdgeKey(u, v);
            int gid;
            if (edgeToGroup.TryGetValue(ek, out gid) == false) {
                edgeToGroup[ek] = edgeGroups.Count;
                edgeGroups.Add(new List<int>(3));
            }
        }

        static void add_tri_to_edge_group(int u, int v, int ti, Dictionary<long, int> edgeToGroup, List<List<int>> edgeGroups)
        {
            if (u == v)
                return;
            int gid;
            if (edgeToGroup.TryGetValue(ExactMeshArrangement.EdgeKey(u, v), out gid))
                edgeGroups[gid].Add(ti);
        }

        void build_cut_edge_adjacency(List<int> cutTris, out int[] start, out int[] adj)
        {
            int nx = cutTris.Count;
            var edgeKeys = new long[3 * nx];
            var edgeLocal = new int[3 * nx];
            int ne = 0;
            for (int k = 0; k < nx; ++k) {
                int ti = cutTris[k];
                Index3i c = arr.Triangles[ti].Corners;
                int c0 = arr.Canonical(c.a), c1 = arr.Canonical(c.b), c2 = arr.Canonical(c.c);
                if (c0 != c1) { edgeKeys[ne] = ExactMeshArrangement.EdgeKey(c0, c1); edgeLocal[ne++] = k; }
                if (c1 != c2) { edgeKeys[ne] = ExactMeshArrangement.EdgeKey(c1, c2); edgeLocal[ne++] = k; }
                if (c2 != c0) { edgeKeys[ne] = ExactMeshArrangement.EdgeKey(c2, c0); edgeLocal[ne++] = k; }
            }
            if (ne > 1)
                r1_sort_edges(edgeKeys, edgeLocal, ne);

            var deg = new int[nx];
            for (int g0 = 0, g1; g0 < ne; g0 = g1) {
                g1 = g0 + 1;
                while (g1 < ne && edgeKeys[g1] == edgeKeys[g0])
                    g1++;
                int d = g1 - g0;
                if (d < 2)
                    continue;
                if (d == 2) {
                    deg[edgeLocal[g0]]++;
                    deg[edgeLocal[g0 + 1]]++;
                } else if (d <= 8) {
                    for (int g = g0; g < g1; ++g)
                        deg[edgeLocal[g]] += d - 1;
                } else {
                    deg[edgeLocal[g0]] += d - 1;
                    for (int g = g0 + 1; g < g1; ++g)
                        deg[edgeLocal[g]]++;
                }
            }

            start = new int[nx + 1];
            for (int k = 0; k < nx; ++k)
                start[k + 1] = start[k] + deg[k];
            adj = new int[start[nx]];
            var fill = new int[nx];
            for (int g0 = 0, g1; g0 < ne; g0 = g1) {
                g1 = g0 + 1;
                while (g1 < ne && edgeKeys[g1] == edgeKeys[g0])
                    g1++;
                int d = g1 - g0;
                if (d < 2)
                    continue;
                if (d == 2) {
                    int u = edgeLocal[g0], v = edgeLocal[g0 + 1];
                    adj[start[u] + fill[u]++] = v;
                    adj[start[v] + fill[v]++] = u;
                } else if (d <= 8) {
                    for (int a = g0; a < g1; ++a) {
                        int u = edgeLocal[a];
                        for (int b = a + 1; b < g1; ++b) {
                            int v = edgeLocal[b];
                            adj[start[u] + fill[u]++] = v;
                            adj[start[v] + fill[v]++] = u;
                        }
                    }
                } else {
                    int u = edgeLocal[g0];
                    for (int g = g0 + 1; g < g1; ++g) {
                        int v = edgeLocal[g];
                        adj[start[u] + fill[u]++] = v;
                        adj[start[v] + fill[v]++] = u;
                    }
                }
            }
        }

        static void r1_sort_edges(long[] keys, int[] vals, int count)
        {
            // Iterative bottom-up merge sort (analyzer-clean, deterministic O(n log n)).
            var tmpK = new long[count];
            var tmpV = new int[count];
            for (int width = 1; width < count; width <<= 1) {
                for (int lo = 0; lo < count; lo += 2 * width) {
                    int mid = Math.Min(lo + width, count);
                    int hi = Math.Min(lo + 2 * width, count);
                    int i = lo, j = mid, k = lo;
                    while (i < mid && j < hi) {
                        if (keys[i] <= keys[j]) {
                            tmpK[k] = keys[i]; tmpV[k++] = vals[i++];
                        } else {
                            tmpK[k] = keys[j]; tmpV[k++] = vals[j++];
                        }
                    }
                    while (i < mid) { tmpK[k] = keys[i]; tmpV[k++] = vals[i++]; }
                    while (j < hi) { tmpK[k] = keys[j]; tmpV[k++] = vals[j++]; }
                    for (int p = lo; p < hi; ++p) { keys[p] = tmpK[p]; vals[p] = tmpV[p]; }
                }
            }
        }

        void cull_finite_g_component(List<int> mtris, List<int> comp, int[] adjStart, int[] adj,
            double[] triCost, int meshY, bool discardIfPos, Vector3d[] segsY, int[] culledByPositive,
            double[] acc, List<int> dijkVisited, List<int> heapNode, List<double> heapKey)
        {
            const int MaxSeedsPerRegion = 64;
            const int MaxKeptSeedsPerRegion = 4;
            int nComp = comp.Count;
            var done = new bool[nComp];
            var compIndex = new Dictionary<int, int>(nComp);
            for (int idx = 0; idx < nComp; ++idx)
                compIndex[comp[idx]] = idx;

            int seeds = 0, keptSeeds = 0, cursor = 0;
            while (seeds < MaxSeedsPerRegion) {
                while (cursor < nComp && done[cursor])
                    cursor++;
                if (cursor >= nComp)
                    break;
                done[cursor] = true;
                seeds++;
                int rootLocal = comp[cursor];
                int rootTi = mtris[rootLocal];

                double bound;
                double w0 = antipodal_input_winding(rootTi, meshY, segsY, out bound);
                if (bound < 0) {
                    if (++keptSeeds >= MaxKeptSeedsPerRegion)
                        break;
                    continue;
                }
                double margin = Math.Abs(w0 - (Math.Floor(w0) + 0.5)) - bound - 2e-6;
                bool discards = (threshold_generalized(w0) > 0) == discardIfPos;
                if (!(margin > 0)) {
                    if (discards == false && ++keptSeeds >= MaxKeptSeedsPerRegion)
                        break;
                    continue;
                }

                double c0 = triCost[rootLocal];
                if (discards && c0 < margin) {
                    arr.PostCulled[rootTi] = true;
                    if (discardIfPos)
                        culledByPositive[rootTi] = meshY;
                }

                dijkVisited.Clear();
                heapNode.Clear();
                heapKey.Clear();
                acc[rootLocal] = 0;
                dijkVisited.Add(rootLocal);
                r1_heap_push(heapNode, heapKey, 0, rootLocal);

                while (heapNode.Count > 0) {
                    double a; int pLocal;
                    r1_heap_pop(heapNode, heapKey, out a, out pLocal);
                    if (acc[pLocal] < a)
                        continue;
                    int ci;
                    if (compIndex.TryGetValue(pLocal, out ci))
                        done[ci] = true;
                    if (discards && pLocal != rootLocal) {
                        int pTi = mtris[pLocal];
                        arr.PostCulled[pTi] = true;
                        if (discardIfPos)
                            culledByPositive[pTi] = meshY;
                    }
                    double cp = triCost[pLocal];
                    for (int e = adjStart[pLocal]; e < adjStart[pLocal + 1]; ++e) {
                        int qLocal = adj[e];
                        double cq = triCost[qLocal];
                        if (double.IsInfinity(cq))
                            continue;
                        // Conservative Dijkstra step bound: (a + cp + cq) has at most 2 additions (<= (1 + 2.0001u) exact sum),
                        // and multiplying by (1 + 1e-15) >= (1 + 1e-15)(1 - u) / (1 + 2.0001u) > 1 strictly bounds exact accumulation.
                        double next = (a + cp + cq) * (1.0 + 1e-15);
                        if (!(next < margin))
                            continue;
                        if (acc[qLocal] <= next)
                            continue;
                        if (double.IsInfinity(acc[qLocal]))
                            dijkVisited.Add(qLocal);
                        acc[qLocal] = next;
                        r1_heap_push(heapNode, heapKey, next, qLocal);
                    }
                }
                for (int k = 0; k < dijkVisited.Count; ++k)
                    acc[dijkVisited[k]] = double.PositiveInfinity;

                if (discards == false && ++keptSeeds >= MaxKeptSeedsPerRegion)
                    break;
            }
        }

        static void r1_heap_push(List<int> nodes, List<double> keys, double key, int node)
        {
            nodes.Add(node);
            keys.Add(key);
            int c = nodes.Count - 1;
            while (c > 0) {
                int up = (c - 1) >> 1;
                if (!(keys[c] < keys[up] || (keys[c] == keys[up] && nodes[c] < nodes[up])))
                    break;
                int tn = nodes[c]; nodes[c] = nodes[up]; nodes[up] = tn;
                double tk = keys[c]; keys[c] = keys[up]; keys[up] = tk;
                c = up;
            }
        }

        static void r1_heap_pop(List<int> nodes, List<double> keys, out double key, out int node)
        {
            key = keys[0];
            node = nodes[0];
            int last = nodes.Count - 1;
            nodes[0] = nodes[last];
            keys[0] = keys[last];
            nodes.RemoveAt(last);
            keys.RemoveAt(last);
            int count = nodes.Count;
            int c = 0;
            while (true) {
                int l = (c << 1) + 1, r = l + 1, m = c;
                if (l < count && (keys[l] < keys[m] || (keys[l] == keys[m] && nodes[l] < nodes[m]))) m = l;
                if (r < count && (keys[r] < keys[m] || (keys[r] == keys[m] && nodes[r] < nodes[m]))) m = r;
                if (m == c)
                    break;
                int tn = nodes[c]; nodes[c] = nodes[m]; nodes[m] = tn;
                double tk = keys[c]; keys[c] = keys[m]; keys[m] = tk;
                c = m;
            }
        }

        void uncull_fixpoint(int nTris, List<int[]> nmGroups, Dictionary<int, List<int>> triToNmEdges)
        {
            var queue = new Queue<int>();
            // Rule A: coplanar stack integrity — if any unculled non-degenerate triangle shares a Coplanar link with
            // a PostCulled triangle ti, un-cull ti so every unculled piece keeps the exact same coplanar stack.
            for (int ti = 0; ti < nTris; ++ti) {
                if (arr.PostCulled[ti] == false)
                    continue;
                List<int> cop = arr.Triangles[ti].Coplanar;
                for (int k = 0; k < cop.Count; ++k) {
                    int u = cop[k];
                    if (arr.Culled[u] == false && arr.Triangles[u].Degenerate == false && arr.PostCulled[u] == false) {
                        arr.PostCulled[ti] = false;
                        queue.Enqueue(ti);
                        break;
                    }
                }
            }
            // Rule B: non-manifold edge integrity (valence >= 3) — do not let culling drop an edge from >= 3 pieces
            // down to 2 pieces, which would wrongly trigger join_pieces / safeSurfaceEdges across the non-manifold seam.
            for (int eid = 0; eid < nmGroups.Count; ++eid) {
                int[] grp = nmGroups[eid];
                int unculled = 0, culled = 0;
                for (int k = 0; k < grp.Length; ++k) {
                    if (arr.PostCulled[grp[k]]) culled++;
                    else unculled++;
                }
                if (unculled >= 2 && culled > 0) {
                    for (int k = 0; k < grp.Length; ++k) {
                        int ti = grp[k];
                        if (arr.PostCulled[ti]) {
                            arr.PostCulled[ti] = false;
                            queue.Enqueue(ti);
                        }
                    }
                }
            }
            while (queue.Count > 0) {
                int v = queue.Dequeue();
                List<int> cop = arr.Triangles[v].Coplanar;
                for (int k = 0; k < cop.Count; ++k) {
                    int u = cop[k];
                    if (arr.PostCulled[u]) {
                        arr.PostCulled[u] = false;
                        queue.Enqueue(u);
                    }
                }
                List<int> eids;
                if (triToNmEdges.TryGetValue(v, out eids)) {
                    for (int j = 0; j < eids.Count; ++j) {
                        int[] grp = nmGroups[eids[j]];
                        int unculled = 0, culled = 0;
                        for (int k = 0; k < grp.Length; ++k) {
                            if (arr.PostCulled[grp[k]]) culled++;
                            else unculled++;
                        }
                        if (unculled >= 2 && culled > 0) {
                            for (int k = 0; k < grp.Length; ++k) {
                                int ti = grp[k];
                                if (arr.PostCulled[ti]) {
                                    arr.PostCulled[ti] = false;
                                    queue.Enqueue(ti);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
