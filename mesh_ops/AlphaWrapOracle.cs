// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using g3;

namespace gs
{
    /// <summary>
    /// Distance queries against the input of MeshAlphaWrap: a bounding volume hierarchy over triangles,
    /// segments (degenerate triangles) and points, with
    ///   - the closest point to a point,
    ///   - whether a tetrahedron touches the input (separating axes with a margin),
    ///   - the first point of a segment at distance r (entry into the offset volume).
    /// Degenerate triangles are stored as the segment between their two farthest vertices (or as a point), so
    /// no query divides by a zero area.
    /// </summary>
    internal class AlphaWrapOracle
    {
        const int LeafSize = 4;

        // primitive k: kind[k] = 0 point (pa), 1 segment (pa, pb), 2 triangle (pa, pb, pc)
        Vector3d[] pa, pb, pc, pn;
        byte[] kind;
        AxisAlignedBox3d[] primBox;

        // nodes: leaf if Count > 0 (primitives order[Start .. Start + Count)), else children Start and Start + 1.
        // N, DMin, DMax: a slab around the node's primitives: unit normal (mean triangle normal), min / max of N . x;
        // thin where the input is locally flat, an extra separating axis for the queries. (One array of structs: a
        // query reads all fields of a node it visits, from one or two cache lines)
        struct Node
        {
            public Vector3d Min, Max, N;
            public double DMin, DMax;
            public int Start, Count;
        }
        Node[] nd;
        int[] parent;
        double[] nodeTilt, nodeInvSin;
        int[] order;
        int nodes = 0;
        double treeMaxAbs = 0;
        double treeDiag = 0;
        double treeMaxTilt = 0, treeMaxInvSin = 0;

        /// <summary> (tests) the tetrahedron query skips nodes that a face plane of the tetrahedron separates from it </summary>
        internal bool FacePruning = true;

        /// <summary> (tests) force the #1730 ExactInterval / full-range fallback path on every query </summary>
        internal bool ForceExactPathForTests = false;

        /// <summary> (tests) disable the #2496 fast-entry band-bloat guard so fast-vs-guarded bit-identity can be tested </summary>
        internal bool DisableFastEntryBandGuardForTests = false;

        /// <summary> (tests) count fast-path queries, ancestor exact checks, and full #1730 fallbacks </summary>
        internal bool CountStatsForTests = false;
        internal long FastEntryCalls, FastEntryAncestorChecks, FastEntryFallbacks, FastTetCalls, FastTetFallbacks;

        public readonly AxisAlignedBox3d Bounds;
        public int PrimitiveCount { get { return kind.Length; } }
        public int Triangles, Segments, Points;

        /// <summary> triangles as consecutive vertex triples, plus single points </summary>
        public AlphaWrapOracle(IList<Vector3d> triangleVertices, IList<Vector3d> points)
        {
            int nt = triangleVertices.Count / 3, np = points.Count;
            var la = new List<Vector3d>(); var lb = new List<Vector3d>(); var lc = new List<Vector3d>();
            var lk = new List<byte>();
            for (int t = 0; t < nt; ++t)
                add_triangle(triangleVertices[3 * t], triangleVertices[3 * t + 1], triangleVertices[3 * t + 2], la, lb, lc, lk);
            for (int i = 0; i < np; ++i) {
                la.Add(points[i]); lb.Add(points[i]); lc.Add(points[i]); lk.Add(0);
            }
            pa = la.ToArray(); pb = lb.ToArray(); pc = lc.ToArray(); kind = lk.ToArray();
            int n = kind.Length;
            pn = new Vector3d[n];
            primBox = new AxisAlignedBox3d[n];
            Bounds = AxisAlignedBox3d.Empty;
            double[] primTilt = new double[n];
            double[] primInvSin = new double[n];
            for (int k = 0; k < n; ++k) {
                AxisAlignedBox3d b = new AxisAlignedBox3d(pa[k]);
                b.Contain(pb[k]); b.Contain(pc[k]);
                primBox[k] = b;
                Bounds.Contain(b);
                if (kind[k] == 2) {
                    Vector3d e1 = pb[k] - pa[k], e2 = pc[k] - pa[k], e3 = pc[k] - pb[k];
                    pn[k] = Unit(SafeCross(e1, e2));
                    double tilt = Math.Max(Math.Abs(e1.Dot(pn[k])), Math.Abs(e2.Dot(pn[k])));
                    double em = Math.Max(e1.MaxAbs, Math.Max(e2.MaxAbs, e3.MaxAbs));
                    if (em > 0 && !double.IsInfinity(em)) {
                        if (em < SafeScaleLo || em > SafeScaleHi) {
                            pow2_normalize(em, out double s1, out double s2);
                            e1 = (e1 * s1) * s2; e2 = (e2 * s1) * s2; e3 = (e3 * s1) * s2;
                        }
                        double lmax = Math.Max(e1.LengthSquared, Math.Max(e2.LengthSquared, e3.LengthSquared));
                        double area2 = e1.Cross(e2).Length;
                        double invSin = area2 > 0 ? lmax / area2 : 0;
                        primTilt[k] = tilt;
                        primInvSin[k] = invSin;
                        if (tilt > treeMaxTilt) treeMaxTilt = tilt;
                        if (invSin > treeMaxInvSin) treeMaxInvSin = invSin;
                    }
                }
                if (kind[k] == 0) Points++; else if (kind[k] == 1) Segments++; else Triangles++;
            }
            if (n > 0) {
                build(primTilt, primInvSin);
                treeMaxAbs = Math.Max(nd[0].Min.MaxAbs, nd[0].Max.MaxAbs);
                treeDiag = Bounds.DiagonalLength;
            }
        }

        const double SafeScaleLo = 6.2230152778611417e-61;  // 2^-200
        const double SafeScaleHi = 1.6069380442589903e60;   // 2^200

        // Normal-range envelope and band margins for the fast BVH filter (no ExactInterval.Down/Up per node).
        // Contract: bit-identical to the #1730 ExactInterval path on every query.
        //   - For coordinates and r <= qMax in [FastScaleLo, FastScaleHi], r == 0 or r >= FastScaleLo, and every
        //     nonzero |d_k| in [FastScaleLo, FastScaleHi]: reciprocals 1/d_k stay in [2^-200, 2^200], clip products
        //     stay below 4 * 2^400, (512 * eps * qMax) * (qMax / r) stays in [2^-243, 2^557], and m2 = margin^2 stays
        //     in [2^-400, 2^400] (or 0 when margin == 0). No intermediate overflows or underflows to subnormals.
        //   - Outer slacks: BoxSlackFactor = 32 * eps (worst-case exact-outward 12.04 eps + fast-adverse 4.52 eps
        //     = 16.56 eps on t in [0, 1]) and SlabSlackFactor = 256 * eps (> 138.5 eps) ensure fast pruning strictly
        //     encloses #1730's pruning. Adding discBand = min(32 sqrt(eps) qMax, 512 eps qMax^2 / r) + 32 eps qMax
        //     covers sphere_entry / cylinder_entry discriminant cancellation overshoot (<= 1024 eps qMax^2 in squared
        //     distance). For kind == 2 triangles, slab_entry projects onto (pa, pn) and tests in_triangle, which can
        //     overshoot the 3D triangle by at most tilt = max(|(pb-pa).pn|, |(pc-pa).pn|) plus in_triangle rounding
        //     amplified by 1/sin(theta_min/2) <= 2 * lmax / |e1 x e2| = 2 * invSin (up to ~55 eps * invSin * qMax).
        //     Adding 2 * tilt + 256 * eps * invSin * qMax (globally when treeMaxInvSin <= 1e7, or per-node when an
        //     extreme sliver has invSin > 1e7) guarantees every primitive hit t <= 1 lies inside every ancestor's fast
        //     box and slab at t: hence bestFast <= bestExact unconditionally (misses are exact with zero fallback).
        //   - Inner band test: on a FirstEntry hit (best <= 1), win_path_certain walks the winning leaf's ancestors up
        //     to the root checking box_entry_inner (RInner = r - BoxInnerSlackFactor * qMax, 16 * eps > 4.52 eps worst
        //     case) and the unpadded slab [DMin - r, DMax + r] at tmax = best; passing proves #1730 reaches the same
        //     leaf (or finds an earlier hit), so bestExact <= bestFast, hence bestFast == bestExact bit for bit. When
        //     Stage 1 rejects (e.g., perpendicular hits on flat axis-aligned faces where z(best) == mx + r), Stage 2
        //     (win_path_exact_reachable) runs #1730's exact box_entry and slab check on those ~depth ancestors only,
        //     falling back to full #1730 entry_rec only when #1730 genuinely prunes an ancestor of winNode.
        //   - On TetrahedronTouches, box_box_apart_fast and face_separates_fast (when FastGap2Ok) are bit-identical to
        //     #1730; only a hit whose root-to-leaf path crossed the slab band [DMax + margin, DMax + slabMargin] (or
        //     symmetric min side) falls back to untouched #1730 tet_rec.
        const double FastScaleLo = SafeScaleLo;
        const double FastScaleHi = SafeScaleHi;
        const double BoxSlackFactor = 32 * MathUtil.Epsilon;
        const double CornerSlackFactor = 64 * MathUtil.Epsilon;
        const double BoxInnerSlackFactor = 16 * MathUtil.Epsilon;
        const double SlabSlackFactor = 256 * MathUtil.Epsilon;
        const double DiscBandSqHalfFactor = 512 * MathUtil.Epsilon;
        static readonly double DiscBandSqrtFactor = Math.Sqrt(1024.0 * MathUtil.Epsilon);
        const double DiscLinearSlackFactor = 32 * MathUtil.Epsilon;
        const double SlabInvSinFactor = 256 * MathUtil.Epsilon;
        const double SliverInvSinThreshold = 1e7;

        // (#2496) Fast-entry band-bloat guard: fall back to the bit-identical #1730 exact path whenever the fast
        // BVH filter's extra padding `band = rFast - r = BoxSlackFactor * qMax + discBand + globalProjBand` would
        // bloat BVH nodes and collapse pruning (e.g. small meshes at UTM coordinates, where discBand = O(sqrt(eps) * qMax)
        // is ~2.72 regardless of mesh size). Both thresholds are dimensionless exact powers of two (no absolute
        // constants, exact under 2^k scaling):
        //   - band > FastBandMaxRatioR * r (0.5 * r): padding exceeds half the offset radius itself (when r >> band,
        //     r already dominates rFast = r + band so the extra padding does not meaningfully alter pruning);
        //   - band > FastBandMaxRatioDiag * treeDiag (2^-10 * Bounds.DiagonalLength, ~0.1% of the input diagonal):
        //     padding is significant relative to the tree's spatial extent (when band << treeDiag, e.g. r == 0 near
        //     the origin where band ~ 5e-7 * treeDiag, BVH boxes dwarf band and pruning stays intact).
        // Single-leaf trees (nd[0].Count > 0, <= LeafSize primitives) have no hierarchy to collapse and stay on the
        // fast path. Origin-centered wraps sit 4-8 orders of magnitude below both limits; UTM small-scale wraps sit
        // orders of magnitude above both and recover #1730's O(log N) pruning.
        const double FastBandMaxRatioR = 0.5;
        const double FastBandMaxRatioDiag = 1.0 / 1024.0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double compute_disc_band(double qMax, double r)
        {
            double band = DiscBandSqrtFactor * qMax;
            if (r > 0) {
                double lin = (DiscBandSqHalfFactor * qMax) * (qMax / r);
                if (lin < band) band = lin;
            }
            return band + DiscLinearSlackFactor * qMax;
        }

        static bool fast_dir(double d)
        {
            if (d == 0) return true;
            double ad = Math.Abs(d);
            return ad >= FastScaleLo && ad <= FastScaleHi;
        }

        bool can_use_fast_entry(Vector3d a, Vector3d b, Vector3d d, double r, out double qMax, out double discBand, out double globalProjBand)
        {
            qMax = Math.Max(treeMaxAbs, Math.Max(Math.Max(a.MaxAbs, b.MaxAbs), r));
            discBand = 0;
            globalProjBand = 0;
            if (ForceExactPathForTests
                || !(r == 0 || r >= FastScaleLo)
                || !(qMax >= FastScaleLo && qMax <= FastScaleHi)
                || !fast_dir(d.x) || !fast_dir(d.y) || !fast_dir(d.z))
                return false;
            discBand = compute_disc_band(qMax, r);
            globalProjBand = nodeTilt == null ? (2.0 * treeMaxTilt + (SlabInvSinFactor * treeMaxInvSin) * qMax) : 0.0;
            if (!DisableFastEntryBandGuardForTests && nd[0].Count == 0) {
                double band = BoxSlackFactor * qMax + discBand + globalProjBand;
                if (band > FastBandMaxRatioR * r && band > FastBandMaxRatioDiag * treeDiag)
                    return false;
            }
            return true;
        }

        bool can_use_fast_tet(double tetMaxAbs, double margin, out double qMax)
        {
            qMax = Math.Max(treeMaxAbs, Math.Max(tetMaxAbs, margin));
            return !ForceExactPathForTests
                && (margin == 0 || margin >= FastScaleLo)
                && qMax >= FastScaleLo && qMax <= FastScaleHi;
        }

        internal bool UsesFastFirstEntry(Vector3d a, Vector3d b, double r)
        {
            if (kind.Length == 0) return false;
            return can_use_fast_entry(a, b, b - a, r, out _, out _, out _);
        }

        internal bool UsesFastTetrahedron(Vector3d a, Vector3d b, Vector3d c, Vector3d d, double margin)
        {
            if (kind.Length == 0) return false;
            double tetMax = Math.Max(Math.Max(a.MaxAbs, b.MaxAbs), Math.Max(c.MaxAbs, d.MaxAbs));
            return can_use_fast_tet(tetMax, margin, out _);
        }

        internal static bool ClipFastForTests(double mn, double mx, double r, double qMax, double o, double dir, ref double t0, ref double t1)
        {
            double rFast = r + BoxSlackFactor * qMax;
            return clip_fast(mn - rFast, mx + rFast, o, dir, 1.0 / dir, ref t0, ref t1);
        }

        internal static bool ClipInnerForTests(double mn, double mx, double r, double qMax, double o, double dir, ref double t0, ref double t1)
        {
            double rInner = r - BoxInnerSlackFactor * qMax;
            double mnIn = mn - rInner, mxIn = mx + rInner;
            if (mnIn > mxIn) return false;
            return clip_fast(mnIn, mxIn, o, dir, 1.0 / dir, ref t0, ref t1);
        }

        internal static double DiscBandForTests(double qMax, double r)
        {
            return compute_disc_band(qMax, r);
        }

        internal static bool ClipExactForTests(double mn, double mx, double r, double o, double dir, ref double t0, ref double t1)
        {
            double inv = 1.0 / dir;
            return clip(ExactInterval.Down(mn - r), ExactInterval.Up(mx + r), o, dir, ExactInterval.Down(inv), ExactInterval.Up(inv), ref t0, ref t1);
        }

        internal static void SlabBoundsForTests(double dMin, double dMax, double r, double nodeMax, double queryMax, double qMax,
            out double fastLo, out double fastHi, out double exactLo, out double exactHi)
        {
            double slabMargin = r + SlabSlackFactor * qMax;
            fastLo = dMin - slabMargin;
            fastHi = dMax + slabMargin;
            double exactSlack = 64 * MathUtil.Epsilon * (nodeMax + queryMax);
            exactLo = ExactInterval.Down(dMin - r - exactSlack);
            exactHi = ExactInterval.Up(dMax + r + exactSlack);
        }

        // exact power-of-two factor(s) bringing finite m > 0 into [1, 2): (v * s1) * s2 is bit-exact for every finite double
        static void pow2_normalize(double m, out double s1, out double s2)
        {
            long bits = BitConverter.DoubleToInt64Bits(m);
            int exp = (int)((bits >> 52) & 0x7FF) - 1023;
            if (exp == -1023) {
                s1 = 18014398509481984.0;   // 2^54: lifts any subnormal into normal range
                long nbits = BitConverter.DoubleToInt64Bits(m * s1);
                int nexp = (int)((nbits >> 52) & 0x7FF) - 1023;
                s2 = BitConverter.Int64BitsToDouble((long)(1023 - nexp) << 52);
            } else if (exp > 1022) {
                s1 = 0.5;
                s2 = BitConverter.Int64BitsToDouble((long)(1023 - (exp - 1)) << 52);
            } else {
                s1 = 1.0;
                s2 = BitConverter.Int64BitsToDouble((long)(1023 - exp) << 52);
            }
        }

        // direction of u x v without intermediate underflow or overflow (preserves the sign of dot products)
        static Vector3d SafeCross(Vector3d u, Vector3d v)
        {
            double mu = u.MaxAbs, mv = v.MaxAbs;
            if (!(mu > 0) || !(mv > 0) || double.IsInfinity(mu) || double.IsInfinity(mv)) return Vector3d.Zero;
            if (mu < SafeScaleLo || mu > SafeScaleHi) {
                pow2_normalize(mu, out double s1, out double s2);
                u = (u * s1) * s2;
            }
            if (mv < SafeScaleLo || mv > SafeScaleHi) {
                pow2_normalize(mv, out double s1, out double s2);
                v = (v * s1) * s2;
            }
            return u.Cross(v);
        }

        /// <summary>
        /// v / |v| for any nonzero finite v (scaled by its largest component first, so no underflow or overflow of the
        /// squared length); not Vector3d.Normalized, which returns zero below an absolute length of 2.2e-16: a small
        /// but valid triangle then had no normal, and every segment near it counted as entering the offset volume
        /// </summary>
        internal static Vector3d Unit(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0) || double.IsInfinity(m))
                return Vector3d.Zero;
            v /= m;
            return v / v.Length;
        }

        static void add_triangle(Vector3d a, Vector3d b, Vector3d c, List<Vector3d> la, List<Vector3d> lb, List<Vector3d> lc, List<byte> lk)
        {
            Vector3d ab = b - a, bc = c - b, ac = c - a;
            double m = Math.Max(ab.MaxAbs, Math.Max(bc.MaxAbs, ac.MaxAbs));
            if (!(m > 0) || double.IsInfinity(m)) {
                la.Add(a); lb.Add(a); lc.Add(a); lk.Add(0);
                return;
            }
            if (m < SafeScaleLo || m > SafeScaleHi) {
                pow2_normalize(m, out double s1, out double s2);
                ab = (ab * s1) * s2;
                bc = (bc * s1) * s2;
                ac = (ac * s1) * s2;
            }
            double lab = ab.LengthSquared, lbc = bc.LengthSquared, lca = ac.LengthSquared;
            double lmax = Math.Max(lab, Math.Max(lbc, lca));
            double n2 = ab.Cross(ac).LengthSquared;
            if (n2 <= 1e-28 * lmax * lmax) {
                // (height below 1e-14 of the longest edge: a segment, the geometry changes by less than that)
                Vector3d p = a, q = b;
                if (lbc == lmax) { p = b; q = c; } else if (lca == lmax) { p = c; q = a; }
                la.Add(p); lb.Add(q); lc.Add(q); lk.Add(1);
            } else {
                la.Add(a); lb.Add(b); lc.Add(c); lk.Add(2);
            }
        }


        void build(double[] primTilt, double[] primInvSin)
        {
            int n = kind.Length;
            order = new int[n];
            for (int k = 0; k < n; ++k) order[k] = k;
            int maxNodes = 2 * (n / LeafSize + 1) + 1;
            nd = new Node[2 * maxNodes];
            parent = new int[2 * maxNodes];
            parent[0] = -1;
            bool perNodeSliver = treeMaxInvSin > SliverInvSinThreshold;
            if (perNodeSliver) {
                nodeTilt = new double[2 * maxNodes];
                nodeInvSin = new double[2 * maxNodes];
            }
            Vector3d[] centers = new Vector3d[n];
            for (int k = 0; k < n; ++k) centers[k] = primBox[k].Center;
            nodes = 1;
            var stack = new Stack<(int node, int start, int count)>();
            stack.Push((0, 0, n));
            var keys = new double[n];
            while (stack.Count > 0) {
                var (node, start, count) = stack.Pop();
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty, cbox = AxisAlignedBox3d.Empty;
                double maxTilt = 0, maxInvSin = 0;
                for (int k = start; k < start + count; ++k) {
                    int idx = order[k];
                    box.Contain(primBox[idx]);
                    cbox.Contain(centers[idx]);
                    if (perNodeSliver) {
                        if (primTilt[idx] > maxTilt) maxTilt = primTilt[idx];
                        if (primInvSin[idx] > maxInvSin) maxInvSin = primInvSin[idx];
                    }
                }
                nd[node].Min = box.Min; nd[node].Max = box.Max;
                if (perNodeSliver) {
                    nodeTilt[node] = maxTilt;
                    nodeInvSin[node] = maxInvSin;
                }
                set_slab(node, start, count, box);
                if (count <= LeafSize) {
                    nd[node].Start = start; nd[node].Count = count;
                    continue;
                }
                Vector3d ext = cbox.Diagonal;
                int axis = (ext.x >= ext.y && ext.x >= ext.z) ? 0 : (ext.y >= ext.z ? 1 : 2);
                for (int k = start; k < start + count; ++k) keys[k] = centers[order[k]][axis];
                Array.Sort(keys, order, start, count);
                int half = count / 2;
                int child = nodes;
                nodes += 2;
                nd[node].Start = child; nd[node].Count = 0;
                parent[child] = node;
                parent[child + 1] = node;
                stack.Push((child, start, half));
                stack.Push((child + 1, start + half, count - half));
            }
        }


        void set_slab(int node, int start, int count, AxisAlignedBox3d box)
        {
            double maxEdge = 0;
            for (int k = start; k < start + count; ++k) {
                int i = order[k];
                if (kind[i] != 2) continue;
                double e = Math.Max((pb[i] - pa[i]).MaxAbs, (pc[i] - pa[i]).MaxAbs);
                if (e > maxEdge) maxEdge = e;
            }
            bool scale = maxEdge > 0 && (maxEdge < SafeScaleLo || maxEdge > SafeScaleHi);
            double s1 = 1.0, s2 = 1.0;
            if (scale) pow2_normalize(maxEdge, out s1, out s2);
            Vector3d n = Vector3d.Zero, first = Vector3d.Zero;
            for (int k = start; k < start + count; ++k) {
                int i = order[k];
                if (kind[i] != 2) continue;
                Vector3d e1 = pb[i] - pa[i], e2 = pc[i] - pa[i];
                if (scale) { e1 = (e1 * s1) * s2; e2 = (e2 * s1) * s2; }
                Vector3d w = e1.Cross(e2);     // area weighted
                if (first == Vector3d.Zero) first = w;
                n += (w.Dot(first) < 0) ? -w : w;                  // (soups: orientations are arbitrary)
            }
            Vector3d un = Unit(n);
            if (un != Vector3d.Zero) {
                n = un;
            } else {
                Vector3d e = box.Diagonal;
                n = (e.x <= e.y && e.x <= e.z) ? Vector3d.AxisX : (e.y <= e.z ? Vector3d.AxisY : Vector3d.AxisZ);
            }
            double dmin = double.MaxValue, dmax = -double.MaxValue;
            for (int k = start; k < start + count; ++k) {
                int i = order[k];
                double a = n.Dot(pa[i]), b = n.Dot(pb[i]), c = n.Dot(pc[i]);
                dmin = Math.Min(dmin, Math.Min(a, Math.Min(b, c)));
                dmax = Math.Max(dmax, Math.Max(a, Math.Max(b, c)));
            }
            nd[node].N = n; nd[node].DMin = dmin; nd[node].DMax = dmax;
        }


        // ---- closest point ----

        /// <summary> squared distance from p to the input and the closest point </summary>
        public double DistanceSquared(Vector3d p, out Vector3d closest)
        {
            double best = double.MaxValue;
            closest = Vector3d.Zero;
            if (kind.Length == 0)
                return best;
            closest_rec(0, p, ref best, ref closest);
            return best;
        }

        public double Distance(Vector3d p)
        {
            Vector3d q;
            return Math.Sqrt(DistanceSquared(p, out q));
        }

        /// <summary> DistanceSquared(p) &lt; r * r, without searching the closest point: the first primitive closer than r ends the query </summary>
        internal bool IsCloserThan(Vector3d p, double r)
        {
            return kind.Length > 0 && closer_rec(0, p, r * r);
        }

        bool closer_rec(int node, Vector3d p, double r2)
        {
            if (nd[node].Count > 0) {
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k)
                    if (closest_on_primitive(order[k], p).DistanceSquared(p) < r2) return true;
                return false;
            }
            int c0 = nd[node].Start, c1 = c0 + 1;
            double d0 = box_dist_sqr(c0, p), d1 = box_dist_sqr(c1, p);
            if (d1 < d0) { int t = c0; c0 = c1; c1 = t; double td = d0; d0 = d1; d1 = td; }
            return (d0 < r2 && closer_rec(c0, p, r2)) || (d1 < r2 && closer_rec(c1, p, r2));
        }

        void closest_rec(int node, Vector3d p, ref double best, ref Vector3d closest)
        {
            if (nd[node].Count > 0) {
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k) {
                    int i = order[k];
                    Vector3d q = closest_on_primitive(i, p);
                    double d = q.DistanceSquared(p);
                    if (d < best) { best = d; closest = q; }
                }
                return;
            }
            int c0 = nd[node].Start, c1 = c0 + 1;
            double d0 = box_dist_sqr(c0, p), d1 = box_dist_sqr(c1, p);
            if (d1 < d0) { int t = c0; c0 = c1; c1 = t; double td = d0; d0 = d1; d1 = td; }
            if (d0 < best) closest_rec(c0, p, ref best, ref closest);
            if (d1 < best) closest_rec(c1, p, ref best, ref closest);
        }

        double box_dist_sqr(int node, Vector3d p)
        {
            Vector3d mn = nd[node].Min, mx = nd[node].Max;
            double dx = Math.Max(0, Math.Max(mn.x - p.x, p.x - mx.x));
            double dy = Math.Max(0, Math.Max(mn.y - p.y, p.y - mx.y));
            double dz = Math.Max(0, Math.Max(mn.z - p.z, p.z - mx.z));
            return dx * dx + dy * dy + dz * dz;
        }

        Vector3d closest_on_primitive(int i, Vector3d p)
        {
            switch (kind[i]) {
                case 0: return pa[i];
                case 1: return ClosestOnSegment(p, pa[i], pb[i]);
                default: return ClosestOnTriangle(p, pa[i], pb[i], pc[i]);
            }
        }

        internal static Vector3d ClosestOnSegment(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double m = ab.MaxAbs;
            if (!(m > 0)) return a;
            if (m < SafeScaleLo || m > SafeScaleHi) {
                pow2_normalize(m, out double s1, out double s2);
                Vector3d abS = (ab * s1) * s2;
                double l2s = abS.LengthSquared;
                double ts = (((p - a).Dot(abS) / l2s) * s1) * s2;
                if (ts <= 0) return a;
                if (ts >= 1) return b;
                return double.IsNaN(ts) ? a : a + ts * ab;
            }
            double l2 = ab.LengthSquared;
            if (l2 == 0) return a;
            double t = (p - a).Dot(ab) / l2;
            if (t <= 0) return a;
            if (t >= 1) return b;
            return a + t * ab;
        }

        /// <summary> closest point on a (non-degenerate) triangle, by Voronoi regions (Ericson, Real-Time Collision Detection, 5.1.5) </summary>
        internal static Vector3d ClosestOnTriangle(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, ac = c - a, ap = p - a;
            double eMax = Math.Max(ab.MaxAbs, ac.MaxAbs);
            if (!(eMax > 0)) return a;
            double allMax = Math.Max(eMax, ap.MaxAbs);
            if (eMax < SafeScaleLo || allMax > SafeScaleHi || allMax > 1e8 * eMax)
                return closest_on_triangle_scaled(p, a, b, c, ab, ac, ap, eMax);
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0 && d2 <= 0) return a;
            Vector3d bp = p - b;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0 && d4 <= d3) return b;
            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0) {
                double den = d1 - d3;
                return den > 0 ? a + (d1 / den) * ab : closest_on_triangle_scaled(p, a, b, c, ab, ac, ap, eMax);
            }
            Vector3d cp = p - c;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0 && d5 <= d6) return c;
            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) {
                double den = d2 - d6;
                return den > 0 ? a + (d2 / den) * ac : closest_on_triangle_scaled(p, a, b, c, ab, ac, ap, eMax);
            }
            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
                double den = (d4 - d3) + (d5 - d6);
                return den > 0 ? b + ((d4 - d3) / den) * (c - b) : closest_on_triangle_scaled(p, a, b, c, ab, ac, ap, eMax);
            }
            double s = va + vb + vc;
            if (!(s >= MinNormal))
                return closest_on_triangle_scaled(p, a, b, c, ab, ac, ap, eMax);
            double denom = 1.0 / s;
            return a + ab * (vb * denom) + ac * (vc * denom);
        }

        static Vector3d closest_on_triangle_scaled(Vector3d p, Vector3d a, Vector3d b, Vector3d c,
            Vector3d ab, Vector3d ac, Vector3d ap, double eMax)
        {
            if (double.IsInfinity(eMax))
                return a;
            pow2_normalize(eMax, out double s1, out double s2);
            Vector3d abS = (ab * s1) * s2, acS = (ac * s1) * s2;
            double u = abS.Dot(ap), v = acS.Dot(ap);
            double d1 = (u * s1) * s2, d2 = (v * s1) * s2;
            // any interior point has |d1|, |d2| <= max(e00, |e01|, e11) <= 12; beyond 100 edge lengths the closest point lies on the boundary
            if (!MathUtil.IsFinite(d1) || !MathUtil.IsFinite(d2) || Math.Abs(d1) > 100 || Math.Abs(d2) > 100)
                return pick_closest(p, ClosestOnSegment(p, a, b), ClosestOnSegment(p, b, c), ClosestOnSegment(p, c, a));
            double e00 = abS.LengthSquared, e01 = abS.Dot(acS), e11 = acS.LengthSquared;
            if (d1 <= 0 && d2 <= 0) return a;
            double d3 = d1 - e00, d4 = d2 - e01;
            if (d3 >= 0 && d4 <= d3) return b;
            double vc = e00 * d2 - e01 * d1;
            if (vc <= 0 && d1 >= 0 && d3 <= 0) {
                double den = d1 - d3;
                return den > 0 ? a + (d1 / den) * ab : a;
            }
            double d5 = d1 - e01, d6 = d2 - e11;
            if (d6 >= 0 && d5 <= d6) return c;
            double vb = e11 * d1 - e01 * d2;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) {
                double den = d2 - d6;
                return den > 0 ? a + (d2 / den) * ac : a;
            }
            double det = e00 * e11 - e01 * e01;
            double va = det - vb - vc;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
                double den = (d4 - d3) + (d5 - d6);
                return den > 0 ? b + ((d4 - d3) / den) * (c - b) : b;
            }
            if (!(det > 0) || vb < 0 || vc < 0 || vb + vc > det)
                return pick_closest(p, ClosestOnSegment(p, a, b), ClosestOnSegment(p, b, c), ClosestOnSegment(p, c, a));
            return a + ab * (vb / det) + ac * (vc / det);
        }

        static Vector3d pick_closest(Vector3d p, Vector3d q0, Vector3d q1, Vector3d q2)
        {
            return closer_of(p, closer_of(p, q0, q1), q2);
        }

        // returns b if |p - b| < |p - a|, breaking floating-point distance ties (when |b - a| < ulp(|p - a|))
        // via |p - a|^2 - |p - b|^2 = 2 * (b - a) . (0.5 * (p - a) + 0.5 * (p - b)) > 0
        static Vector3d closer_of(Vector3d p, Vector3d a, Vector3d b)
        {
            double da = safe_dist_key(p - a), db = safe_dist_key(p - b);
            if (db < da) return b;
            if (da < db) return a;
            Vector3d diff = b - a;
            double md = diff.MaxAbs;
            if (!(md > 0) || double.IsInfinity(md)) return a;
            Vector3d sum = 0.5 * (p - a) + 0.5 * (p - b);
            double ms = sum.MaxAbs;
            if (!(ms > 0) || double.IsInfinity(ms)) return a;
            if (md < SafeScaleLo || md > SafeScaleHi) {
                pow2_normalize(md, out double s1, out double s2);
                diff = (diff * s1) * s2;
            }
            if (ms < SafeScaleLo || ms > SafeScaleHi) {
                pow2_normalize(ms, out double s1, out double s2);
                sum = (sum * s1) * s2;
            }
            return diff.Dot(sum) > 0 ? b : a;
        }

        static double safe_dist_key(Vector3d d)
        {
            double m = d.MaxAbs;
            if (!(m > 0)) return 0;
            if (m >= SafeScaleLo && m <= SafeScaleHi) return d.Length;
            Vector3d s = d / m;
            return m * s.Length;
        }

        // x on the plane of the triangle: inside or on its edges
        static bool in_triangle(Vector3d x, Vector3d a, Vector3d b, Vector3d c, Vector3d n)
        {
            return SafeCross(b - a, x - a).Dot(n) >= 0 && SafeCross(c - b, x - b).Dot(n) >= 0 && SafeCross(a - c, x - c).Dot(n) >= 0;
        }


        // ---- tetrahedron query ----

        /// <summary>
        /// false only if the (solid) tetrahedron a, b, c, d is farther than margin from the input: a separating
        /// axis with a gap above margin exists for each nearby primitive (tetrahedron face normals, primitive
        /// normal, edge-edge cross products). Conservative: can return true for distances slightly above margin.
        /// </summary>
        public bool TetrahedronTouches(Vector3d a, Vector3d b, Vector3d c, Vector3d d, double margin)
        {
            return TetrahedronTouches(a, b, c, d, margin, out int _);
        }

        /// <summary> (tests) TetrahedronTouches; primitiveTests: the primitives it tested with separating axes </summary>
        internal bool TetrahedronTouches(Vector3d a, Vector3d b, Vector3d c, Vector3d d, double margin, out int primitiveTests)
        {
            primitiveTests = 0;
            if (kind.Length == 0)
                return false;
            AxisAlignedBox3d box = new AxisAlignedBox3d(a);
            box.Contain(b); box.Contain(c); box.Contain(d);
            Tet t = new Tet(a, b, c, d, margin);
            bool touches;
            if (can_use_fast_tet(t.MaxAbs, margin, out double qMax)) {
                if (CountStatsForTests) System.Threading.Interlocked.Increment(ref FastTetCalls);
                double m2 = margin * margin;
                double slabMargin = margin + SlabSlackFactor * qMax;
                bool hitSlabBand = false;
                touches = tet_rec_fast(0, ref t, ref box, margin, m2, slabMargin, t.FastGap2Ok, false, ref hitSlabBand);
                if (touches && hitSlabBand) {
                    if (CountStatsForTests) System.Threading.Interlocked.Increment(ref FastTetFallbacks);
                    t.Hint = -1;
                    t.Tests = 0;
                    touches = tet_rec(0, ref t, box, margin);
                }
            } else {
                touches = tet_rec(0, ref t, box, margin);
            }
            primitiveTests = t.Tests;
            return touches;
        }

        struct Tet
        {
            public Vector3d V0, V1, V2, V3;
            public Vector3d N0, N1, N2, N3;      // face normals (normalized only when |N|^2 would underflow or overflow)
            // per face normal N(f): the projections of the vertices, min and max, computed as separated() computes them;
            // |N(f)|^2 and margin^2 |N(f)|^2 as separated() computes them, NaN for a zero normal
            public Vector4d TMin, TMax, L2, Gap2;
            public double MaxAbs;
            public bool FastGap2Ok;
            // the face that separated the last node, -1 for none yet; the primitives tested (tests)
            public int Hint, Tests;
            public Tet(Vector3d a, Vector3d b, Vector3d c, Vector3d d, double margin)
            {
                V0 = a; V1 = b; V2 = c; V3 = d;
                N0 = SafeCross(c - b, d - b); N1 = SafeCross(d - a, c - a); N2 = SafeCross(b - a, d - a); N3 = SafeCross(c - a, b - a);
                TMin = TMax = L2 = Gap2 = Vector4d.Zero;
                MaxAbs = Math.Max(Math.Max(a.MaxAbs, b.MaxAbs), Math.Max(c.MaxAbs, d.MaxAbs));
                FastGap2Ok = false;
                Hint = -1; Tests = 0;
                double m2 = margin * margin;
                bool m2Ok = m2 >= MinNormal && !double.IsInfinity(m2);
                bool allGap2Ok = m2Ok;
                for (int f = 0; f < 4; ++f) {
                    Vector3d axis = N(f);
                    double l2 = axis.LengthSquared;
                    if (l2 < 4 * MinNormal || double.IsInfinity(l2)) {
                        axis = Unit(axis);
                        set_N(f, axis);
                        l2 = axis.LengthSquared;
                    }
                    double t0 = axis.Dot(V0), t1 = axis.Dot(V1), t2 = axis.Dot(V2), t3 = axis.Dot(V3);
                    TMin[f] = Math.Min(Math.Min(t0, t1), Math.Min(t2, t3));
                    TMax[f] = Math.Max(Math.Max(t0, t1), Math.Max(t2, t3));
                    L2[f] = l2;
                    double g2 = (l2 >= 4 * MinNormal && !double.IsInfinity(l2) && m2Ok) ? m2 * l2 : double.NaN;
                    Gap2[f] = g2;
                    if (!(g2 >= MinNormal && !double.IsInfinity(g2)))
                        allGap2Ok = false;
                }
                FastGap2Ok = allGap2Ok;
            }
            public Vector3d V(int i) { return i == 0 ? V0 : (i == 1 ? V1 : (i == 2 ? V2 : V3)); }
            public Vector3d N(int i) { return i == 0 ? N0 : (i == 1 ? N1 : (i == 2 ? N2 : N3)); }
            void set_N(int i, Vector3d n) { if (i == 0) N0 = n; else if (i == 1) N1 = n; else if (i == 2) N2 = n; else N3 = n; }
        }

        const double MinNormal = 2.2250738585072014e-308; // 2^-1022
        static readonly int[,] TetEdges = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };

        // Slab test slack, 64 eps (M_node + M_query) with M the largest coordinate magnitude (the same in entry_rec). Derivation:
        // the slab normal N has |N| <= 1 + 2 u (u = eps / 2) and every dot is Vector3d.Dot, (x + y) + z, so the computed
        // value differs from N . x by at most gamma_3 sum |N_k x_k| <= 1.5 eps * |N| |x| <= 1.5 eps sqrt(3) M ~ 2.6 eps M
        // (|x| <= sqrt(3) M for a point; for a direction b - a in entry_rec |d| <= 2 sqrt(3) M). The node's DMin / DMax carry one such
        // error, a tetrahedron vertex another (tet side: 2 * 2.6 eps M plus margin * 2 u <= eps M, so about 6.2 eps M); the segment
        // adds N . d scaled by tmax <= 1 (5.2 eps M), the product (u * 2 M) and the sum s0 + tmax N . d (eps M): about 15 eps M.
        // 64 eps M is four times that, and ExactInterval.Up / Down add one ulp of the bound itself. M is taken as the larger of the node's
        // and the query's magnitude, so the slack is also valid when the query is far from the node. Below M ~ 2^-1016 the slack and the
        // products underflow to subnormals (an absolute error of about 2^-1074 that the slack no longer covers); inside MeshAlphaWrap's
        // supported range (largest coordinate in [2^-128, 2^128], no subnormal) query tetrahedra and offset r stay well above 2^-1016,
        // so there is no guard.
        bool tet_rec(int node, ref Tet t, AxisAlignedBox3d box, double margin)
        {
            if (box_box_apart(nd[node].Min, nd[node].Max, box, margin))
                return false;
            Vector3d sn = nd[node].N;
            double t0 = sn.Dot(t.V0), t1 = sn.Dot(t.V1), t2 = sn.Dot(t.V2), t3 = sn.Dot(t.V3);
            double slabSlack = 64 * MathUtil.Epsilon * (Math.Max(nd[node].Min.MaxAbs, nd[node].Max.MaxAbs) + t.MaxAbs);
            if (Math.Min(Math.Min(t0, t1), Math.Min(t2, t3)) > ExactInterval.Up(nd[node].DMax + margin + slabSlack)
                || Math.Max(Math.Max(t0, t1), Math.Max(t2, t3)) < ExactInterval.Down(nd[node].DMin - margin - slabSlack))
                return false;
            if (FacePruning && t.Hint >= 0 && face_separates(node, ref t, t.Hint, margin))
                return false;
            if (nd[node].Count > 0) {
                if (FacePruning) {
                    for (int f = 0; f < 4; ++f)
                        if (f != t.Hint && face_separates(node, ref t, f, margin)) { t.Hint = f; return false; }
                }
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k) {
                    int i = order[k];
                    AxisAlignedBox3d pb = primBox[i];
                    if (pb.Min.x - box.Max.x > margin || box.Min.x - pb.Max.x > margin || pb.Min.y - box.Max.y > margin
                        || box.Min.y - pb.Max.y > margin || pb.Min.z - box.Max.z > margin || box.Min.z - pb.Max.z > margin)
                        continue;
                    t.Tests++;
                    if (tet_primitive_touch(ref t, i, margin)) return true;
                }
                return false;
            }
            return tet_rec(nd[node].Start, ref t, box, margin) || tet_rec(nd[node].Start + 1, ref t, box, margin);
        }

        /// <summary>
        /// Does face plane f of the tetrahedron separate it from every primitive in the node, as tet_primitive_touch would
        /// find with separated() on the axis N(f)? Then the node holds no touching primitive and is skipped: the query's
        /// answer is the same as without this test (Alpha Wrap 3.0 lever 1). The tetrahedron's projections tmin, tmax and
        /// margin^2 |N|^2 are the values separated() computes. For a primitive vertex p in the node box, the computed box
        /// projection bmin = sum_k min(N_k mn_k, N_k mx_k) is at most the computed fl(N . p), without a rounding margin:
        /// mn_k &lt;= p_k &lt;= mx_k, rounding is monotone, so fl(N_k p_k) lies between fl(N_k mn_k) and fl(N_k mx_k), and
        /// both sums add the three terms in the same order (Vector3d.Dot: (x + y) + z; .NET does not contract them into
        /// fused multiply-adds). Likewise bmax >= fl(N . p), so each primitive's computed gap is at least the node's, and
        /// separated() finds a gap above margin |N| for it. NaN gives no separation.
        /// </summary>
        bool face_separates(int node, ref Tet t, int f, double margin)
        {
            Vector3d axis = t.N(f), mn = nd[node].Min, mx = nd[node].Max;
            double u0 = axis.x * mn.x, v0 = axis.x * mx.x, u1 = axis.y * mn.y, v1 = axis.y * mx.y, u2 = axis.z * mn.z, v2 = axis.z * mx.z;
            double bmin = Math.Min(u0, v0) + Math.Min(u1, v1) + Math.Min(u2, v2);
            double bmax = Math.Max(u0, v0) + Math.Max(u1, v1) + Math.Max(u2, v2);
            double gap = Math.Max(bmin - t.TMax[f], t.TMin[f] - bmax);
            return gap_exceeds(gap, margin, t.L2[f], t.Gap2[f]);
        }

        // gap > margin * sqrt(l2). The path depends on margin and l2 only (through gap2 = margin^2 * l2, NaN unless it is a normal
        // finite number), never on gap, so the answer is monotone in gap: fl(gap * gap) is monotone in gap, and so are
        // gap > margin * len and gap / len > margin. On the squared path, gap * gap that underflows (below 2^-1022 it is at
        // most MinNormal <= gap2: false) or overflows (infinity > gap2: true) decides the same as the exact square would.
        // (A choice by gap * gap itself switched paths within a few ulps of margin * len, and the two comparisons round differently there.)
        static bool gap_exceeds(double gap, double margin, double l2, double gap2)
        {
            if (!(gap > 0) || !(l2 > 0) || double.IsInfinity(l2) || !(margin >= 0))
                return false;
            if (margin == 0)
                return true;
            if (gap2 >= MinNormal && !double.IsInfinity(gap2))
                return gap * gap > gap2;
            double len = Math.Sqrt(l2);
            double lim = margin * len;
            if (lim >= MinNormal && !double.IsInfinity(lim))
                return gap > lim;
            return gap / len > margin;
        }

        static bool box_box_apart(Vector3d mn, Vector3d mx, AxisAlignedBox3d b, double margin)
        {
            double dx = Math.Max(0, Math.Max(mn.x - b.Max.x, b.Min.x - mx.x));
            double dy = Math.Max(0, Math.Max(mn.y - b.Max.y, b.Min.y - mx.y));
            double dz = Math.Max(0, Math.Max(mn.z - b.Max.z, b.Min.z - mx.z));
            if (dx > margin || dy > margin || dz > margin)
                return true;
            double m2 = margin * margin;
            if (m2 >= MinNormal && !double.IsInfinity(m2))
                return dx * dx + dy * dy + dz * dz > m2;
            double dmax = Math.Max(dx, Math.Max(dy, dz));
            if (!(dmax > 0))
                return false;
            double sx = dx / dmax, sy = dy / dmax, sz = dz / dmax;
            return dmax * Math.Sqrt(sx * sx + sy * sy + sz * sz) > margin;
        }

        // Normal-range fast filter for tet_rec: m2 = margin^2 is normal finite (or margin == 0), slabMargin = margin + 256 eps qMax
        // strictly encloses #1730's ExactInterval.Up/Down slab bound, and when fastFace holds every Gap2[f] is normal finite so
        // face_separates_fast matches face_separates bit for bit. slabBand tracks whether an ancestor on the current root-to-leaf
        // path fell in the slab band (between margin and slabMargin); only a hit with slabBand set falls back to #1730.
        bool tet_rec_fast(int node, ref Tet t, ref AxisAlignedBox3d box, double margin, double m2, double slabMargin, bool fastFace,
            bool slabBand, ref bool hitSlabBand)
        {
            if (box_box_apart_fast(nd[node].Min, nd[node].Max, ref box, margin, m2))
                return false;
            Vector3d sn = nd[node].N;
            double t0 = sn.Dot(t.V0), t1 = sn.Dot(t.V1), t2 = sn.Dot(t.V2), t3 = sn.Dot(t.V3);
            double minT = Math.Min(Math.Min(t0, t1), Math.Min(t2, t3));
            double maxT = Math.Max(Math.Max(t0, t1), Math.Max(t2, t3));
            if (minT > nd[node].DMax + slabMargin || maxT < nd[node].DMin - slabMargin)
                return false;
            if (!slabBand && (minT > nd[node].DMax + margin || maxT < nd[node].DMin - margin))
                slabBand = true;
            if (FacePruning && t.Hint >= 0
                && (fastFace ? face_separates_fast(node, ref t, t.Hint) : face_separates(node, ref t, t.Hint, margin)))
                return false;
            if (nd[node].Count > 0) {
                if (FacePruning) {
                    for (int f = 0; f < 4; ++f)
                        if (f != t.Hint && (fastFace ? face_separates_fast(node, ref t, f) : face_separates(node, ref t, f, margin))) { t.Hint = f; return false; }
                }
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k) {
                    int i = order[k];
                    AxisAlignedBox3d pb = primBox[i];
                    if (pb.Min.x - box.Max.x > margin || box.Min.x - pb.Max.x > margin || pb.Min.y - box.Max.y > margin
                        || box.Min.y - pb.Max.y > margin || pb.Min.z - box.Max.z > margin || box.Min.z - pb.Max.z > margin)
                        continue;
                    t.Tests++;
                    if (tet_primitive_touch(ref t, i, margin)) { hitSlabBand = slabBand; return true; }
                }
                return false;
            }
            return tet_rec_fast(nd[node].Start, ref t, ref box, margin, m2, slabMargin, fastFace, slabBand, ref hitSlabBand)
                || tet_rec_fast(nd[node].Start + 1, ref t, ref box, margin, m2, slabMargin, fastFace, slabBand, ref hitSlabBand);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool face_separates_fast(int node, ref Tet t, int f)
        {
            Vector3d axis = t.N(f), mn = nd[node].Min, mx = nd[node].Max;
            double u0 = axis.x * mn.x, v0 = axis.x * mx.x, u1 = axis.y * mn.y, v1 = axis.y * mx.y, u2 = axis.z * mn.z, v2 = axis.z * mx.z;
            double bmin = Math.Min(u0, v0) + Math.Min(u1, v1) + Math.Min(u2, v2);
            double bmax = Math.Max(u0, v0) + Math.Max(u1, v1) + Math.Max(u2, v2);
            double gap = Math.Max(bmin - t.TMax[f], t.TMin[f] - bmax);
            return gap > 0 && gap * gap > t.Gap2[f];
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool box_box_apart_fast(Vector3d mn, Vector3d mx, ref AxisAlignedBox3d b, double margin, double m2)
        {
            double dx = Math.Max(0, Math.Max(mn.x - b.Max.x, b.Min.x - mx.x));
            double dy = Math.Max(0, Math.Max(mn.y - b.Max.y, b.Min.y - mx.y));
            double dz = Math.Max(0, Math.Max(mn.z - b.Max.z, b.Min.z - mx.z));
            if (dx > margin || dy > margin || dz > margin)
                return true;
            return dx * dx + dy * dy + dz * dz > m2;
        }

        // separating axis test with a gap: the projections onto axis are more than margin * |axis| apart
        static bool separated(ref Tet t, Vector3d axis, Vector3d p0, Vector3d p1, Vector3d p2, double margin)
        {
            double l2 = axis.LengthSquared;
            if (!(l2 >= 4 * MinNormal) || double.IsInfinity(l2)) {
                axis = Unit(axis);
                l2 = axis.LengthSquared;
                if (!(l2 >= 0.5)) return false;
            }
            double t0 = axis.Dot(t.V0), t1 = axis.Dot(t.V1), t2 = axis.Dot(t.V2), t3 = axis.Dot(t.V3);
            double tmin = Math.Min(Math.Min(t0, t1), Math.Min(t2, t3)), tmax = Math.Max(Math.Max(t0, t1), Math.Max(t2, t3));
            double q0 = axis.Dot(p0), q1 = axis.Dot(p1), q2 = axis.Dot(p2);
            double pmin = Math.Min(q0, Math.Min(q1, q2)), pmax = Math.Max(q0, Math.Max(q1, q2));
            double gap = Math.Max(pmin - tmax, tmin - pmax);
            double m2 = margin * margin;
            double gap2 = (m2 >= MinNormal && !double.IsInfinity(m2)) ? m2 * l2 : double.NaN;
            return gap_exceeds(gap, margin, l2, gap2);
        }

        bool tet_primitive_touch(ref Tet t, int i, double margin)
        {
            Vector3d a = pa[i], b = pb[i], c = pc[i];
            // the triangle's normal first: near the result the cells lie at about the offset above the input
            if (kind[i] == 2 && separated(ref t, pn[i], a, b, c, margin))
                return false;
            for (int f = 0; f < 4; ++f)
                if (separated(ref t, t.N(f), a, b, c, margin)) return false;
            if (kind[i] == 0)
                return true;
            int ne = kind[i] == 2 ? 3 : 1;
            for (int e = 0; e < 6; ++e) {
                Vector3d te = t.V(TetEdges[e, 1]) - t.V(TetEdges[e, 0]);
                for (int k = 0; k < ne; ++k) {
                    Vector3d pe = k == 0 ? b - a : (k == 1 ? c - b : a - c);
                    Vector3d axis = te.Cross(pe);
                    double a2 = axis.LengthSquared, te2 = te.LengthSquared, pe2 = pe.LengthSquared;
                    double rhs = 1e-24 * te2 * pe2;
                    if (a2 < 4 * MinNormal || double.IsInfinity(a2) || rhs < 4 * MinNormal || double.IsInfinity(rhs)) {
                        Vector3d tu = Unit(te), pu = Unit(pe);
                        if (tu == Vector3d.Zero || pu == Vector3d.Zero) continue;
                        axis = tu.Cross(pu);
                        if (axis.LengthSquared <= 1e-24) continue;
                    } else if (a2 <= rhs) {
                        continue;       // parallel edges: covered by the other axes
                    }
                    if (separated(ref t, axis, a, b, c, margin)) return false;
                }
            }
            return true;
        }


        // ---- segment entry into the offset volume ----

        /// <summary>
        /// smallest t in [0, 1] with distance(a + t (b - a), input) less or equal r, -1 if none. 0 if a itself is
        /// that close. The normal-range fast path acts as an exact filter over the #1730 ExactInterval path: queries in
        /// the near-tangent band fall back to #1730, so the return value is bit-identical to #1730 everywhere.
        /// </summary>
        public double FirstEntry(Vector3d a, Vector3d b, double r)
        {
            return FirstEntry(a, b, r, false);
        }

        /// <summary>
        /// As FirstEntry(a, b, r), bit for bit. rounded: a node's box is tested against the segment by the Euclidean distance, not by the box
        /// grown by r along the axes, which also holds everything next to its corners and edges. Worth its cost where r is large
        /// against the primitives (a segment that passes a finely meshed surface at a distance a little above r).
        /// </summary>
        internal double FirstEntry(Vector3d a, Vector3d b, double r, bool rounded)
        {
            if (kind.Length == 0)
                return -1;
            Vector3d d = b - a;
            double best = 2;
            if (can_use_fast_entry(a, b, d, r, out double qMax, out double discBand, out double globalProjBand)) {
                if (CountStatsForTests) System.Threading.Interlocked.Increment(ref FastEntryCalls);
                double rFast = r + BoxSlackFactor * qMax + discBand + globalProjBand;
                double rInner = r - BoxInnerSlackFactor * qMax;
                double slabMargin = r + SlabSlackFactor * qMax + discBand + globalProjBand;
                SegFast sg = new SegFast(a, d, r, rFast, rInner, slabMargin, qMax);
                sg.Rounded = rounded;
                if (box_entry_fast(0, ref sg, 1) < 0)
                    return -1;
                entry_rec_fast(0, ref sg, ref best);
                if (best > 1)
                    return -1;
                if (win_path_certain(sg.WinNode, ref sg, best))
                    return best;
                if (CountStatsForTests) System.Threading.Interlocked.Increment(ref FastEntryAncestorChecks);
                Seg exactSg = new Seg(a, d);
                if (win_path_exact_reachable(sg.WinNode, ref exactSg, r, best))
                    return best;
                if (CountStatsForTests) System.Threading.Interlocked.Increment(ref FastEntryFallbacks);
                best = 2;
                if (box_entry(0, ref exactSg, r, 1) < 0)
                    return -1;
                entry_rec(0, ref exactSg, r, ref best);
            } else {
                Seg sg = new Seg(a, d);
                if (box_entry(0, ref sg, r, 1) < 0)
                    return -1;
                entry_rec(0, ref sg, r, ref best);
            }
            return best <= 1 ? best : -1;
        }

        /// <summary>
        /// Does the segment a, b come within r of the input? FirstEntry(a, b, r) &gt;= 0, but the first primitive found ends the query.
        /// (True for a segment that touches at its end up to the rounding of the box tests, where FirstEntry can still say no; false is exact)
        /// </summary>
        internal bool ComesWithin(Vector3d a, Vector3d b, double r)
        {
            if (kind.Length == 0)
                return false;
            Vector3d d = b - a;
            if (!can_use_fast_entry(a, b, d, r, out double qMax, out double discBand, out double globalProjBand))
                return FirstEntry(a, b, r) >= 0;
            if (CountStatsForTests) System.Threading.Interlocked.Increment(ref FastEntryCalls);
            SegFast sg = new SegFast(a, d, r, r + BoxSlackFactor * qMax + discBand + globalProjBand, r - BoxInnerSlackFactor * qMax,
                r + SlabSlackFactor * qMax + discBand + globalProjBand, qMax);
            sg.Rounded = sg.Any = true;
            if (box_entry_fast(0, ref sg, 1) < 0)
                return false;
            double best = 2;
            entry_rec_fast(0, ref sg, ref best);
            return best <= 1;
        }

        /// <summary>
        /// (tests) the entry of a + t (b - a), t in [0, tmax], into the offset volume of primitive i alone: once: as FirstEntry
        /// tests it (each vertex ball once), otherwise by the three edge capsules and the slab (as before lever 1)
        /// </summary>
        internal double PrimitiveEntry(int i, Vector3d a, Vector3d b, double r, double tmax, bool once)
        {
            return once ? primitive_entry_once(i, a, b - a, r, tmax) : primitive_entry(i, a, b - a, r, tmax);
        }

        /// <summary>
        /// (tests) FirstEntry without the hierarchy: the smallest entry over all primitives, each by the three edge capsules
        /// and the slab (vertex balls tested twice, as before lever 1)
        /// </summary>
        internal double FirstEntryBruteForce(Vector3d a, Vector3d b, double r)
        {
            double best = -1;
            for (int i = 0; i < kind.Length; ++i) {
                double t = primitive_entry(i, a, b - a, r, 1);
                if (t >= 0 && (best < 0 || t < best)) best = t;
            }
            return best;
        }

        // Normal-range segment with pre-widened outer margins and shrunk inner margin (computed once per query, zero ExactInterval calls per node)
        struct SegFast
        {
            public Vector3d A, D;
            public double Ix, Iy, Iz, R, RFast, RInner, SlabMargin, QMax;
            public int WinNode;
            public bool Rounded, Any;       // (Any: stop at the first hit)
            public SegFast(Vector3d a, Vector3d d, double r, double rFast, double rInner, double slabMargin, double qMax)
            {
                A = a; D = d;
                Ix = 1.0 / d.x; Iy = 1.0 / d.y; Iz = 1.0 / d.z;
                R = r;
                RFast = rFast;
                RInner = rInner;
                SlabMargin = slabMargin;
                QMax = qMax;
                WinNode = -1;
                Rounded = Any = false;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double node_slab_proj_extra(int node, double qMax)
        {
            return nodeTilt != null ? (2.0 * nodeTilt[node] + (SlabInvSinFactor * nodeInvSin[node]) * qMax) : 0.0;
        }

        void entry_rec_fast(int node, ref SegFast sg, ref double best)
        {
            double tmax = Math.Min(best, 1);
            Vector3d sn = nd[node].N;
            double s0 = sn.Dot(sg.A), s1 = s0 + tmax * sn.Dot(sg.D);
            double sm = sg.SlabMargin + node_slab_proj_extra(node, sg.QMax);
            if (Math.Min(s0, s1) > nd[node].DMax + sm
                || Math.Max(s0, s1) < nd[node].DMin - sm)
                return;
            if (nd[node].Count > 0) {
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k) {
                    double t = primitive_entry_once(order[k], sg.A, sg.D, sg.R, Math.Min(best, 1));
                    if (t >= 0 && t < best) { best = t; sg.WinNode = node; }
                }
                return;
            }
            int c0 = nd[node].Start, c1 = c0 + 1;
            double t0, t1;
            if (sg.Rounded) { t0 = box_entry_rounded(c0, ref sg, tmax); t1 = box_entry_rounded(c1, ref sg, tmax); }
            else { t0 = box_entry_fast(c0, ref sg, tmax); t1 = box_entry_fast(c1, ref sg, tmax); }
            if (t1 >= 0 && (t0 < 0 || t1 < t0)) { int tc = c0; c0 = c1; c1 = tc; double tt = t0; t0 = t1; t1 = tt; }
            if (t0 >= 0 && t0 <= best) entry_rec_fast(c0, ref sg, ref best);
            if (sg.Any && best <= 1) return;
            if (t1 >= 0 && t1 <= best) entry_rec_fast(c1, ref sg, ref best);
        }

        // Certify that #1730's exact traversal reaches winNode with tmax >= best: every ancestor u from winNode up to the
        // root must pass box_entry_inner (shrunk by BoxInnerSlackFactor * qMax) and the unpadded slab [DMin - R, DMax + R]
        // at tmax = best. Passing proves bestExact <= best; combined with best <= bestExact, fast == #1730 bit for bit.
        bool win_path_certain(int winNode, ref SegFast sg, double best)
        {
            for (int u = winNode; u >= 0; u = parent[u]) {
                if (box_entry_inner(u, ref sg, best) < 0)
                    return false;
                Vector3d sn = nd[u].N;
                double s0 = sn.Dot(sg.A), s1 = s0 + best * sn.Dot(sg.D);
                if (Math.Min(s0, s1) > nd[u].DMax + sg.R || Math.Max(s0, s1) < nd[u].DMin - sg.R)
                    return false;
            }
            return true;
        }

        // Stage-2 O(depth) exact certificate when win_path_certain rejects (e.g., perpendicular hits on flat axis-aligned
        // faces where z(best) == mx + r lies on the r-box boundary): evaluates #1730's own box_entry and slab test on
        // the ~depth ancestors of winNode only. Passing proves #1730 reaches winNode with tmax >= best (bestExact <= best),
        // avoiding a full BVH re-traversal unless #1730 genuinely prunes an ancestor of winNode.
        bool win_path_exact_reachable(int winNode, ref Seg exactSg, double r, double best)
        {
            for (int u = winNode; u >= 0; u = parent[u]) {
                double tBox = box_entry(u, ref exactSg, r, best);
                if (tBox < 0 || tBox > best)
                    return false;
                Vector3d sn = nd[u].N;
                double s0 = sn.Dot(exactSg.A), s1 = s0 + best * sn.Dot(exactSg.D);
                double slabSlack = 64 * MathUtil.Epsilon * (Math.Max(nd[u].Min.MaxAbs, nd[u].Max.MaxAbs) + exactSg.MaxAbs);
                if (Math.Min(s0, s1) > ExactInterval.Up(nd[u].DMax + r + slabSlack)
                    || Math.Max(s0, s1) < ExactInterval.Down(nd[u].DMin - r - slabSlack))
                    return false;
            }
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double box_entry_fast(int node, ref SegFast sg, double tmax)
        {
            double t0 = 0, t1 = tmax;
            Vector3d mn = nd[node].Min, mx = nd[node].Max;
            double r = sg.RFast + node_slab_proj_extra(node, sg.QMax);
            if (!clip_fast(mn.x - r, mx.x + r, sg.A.x, sg.D.x, sg.Ix, ref t0, ref t1)) return -1;
            if (!clip_fast(mn.y - r, mx.y + r, sg.A.y, sg.D.y, sg.Iy, ref t0, ref t1)) return -1;
            if (!clip_fast(mn.z - r, mx.z + r, sg.A.z, sg.D.z, sg.Iz, ref t0, ref t1)) return -1;
            return t0;
        }

        // box_entry_fast, and a node farther than its r from the part of the segment inside the grown box is left out: the gap between the
        // node's box and the bounding box of that part is a lower bound of their distance. A hit on a primitive of the node lies in that
        // part and within r of the box (see RFast), so no hit is lost. CornerSlackFactor covers the rounding of the part's two ends (a few eps * QMax)
        double box_entry_rounded(int node, ref SegFast sg, double tmax)
        {
            double t0 = 0, t1 = tmax;
            Vector3d mn = nd[node].Min, mx = nd[node].Max;
            double r = sg.RFast + node_slab_proj_extra(node, sg.QMax);
            if (!clip_fast(mn.x - r, mx.x + r, sg.A.x, sg.D.x, sg.Ix, ref t0, ref t1)) return -1;
            if (!clip_fast(mn.y - r, mx.y + r, sg.A.y, sg.D.y, sg.Iy, ref t0, ref t1)) return -1;
            if (!clip_fast(mn.z - r, mx.z + r, sg.A.z, sg.D.z, sg.Iz, ref t0, ref t1)) return -1;
            double gx = gap(mn.x, mx.x, sg.A.x + t0 * sg.D.x, sg.A.x + t1 * sg.D.x);
            double gy = gap(mn.y, mx.y, sg.A.y + t0 * sg.D.y, sg.A.y + t1 * sg.D.y);
            double gz = gap(mn.z, mx.z, sg.A.z + t0 * sg.D.z, sg.A.z + t1 * sg.D.z);
            double rc = r + CornerSlackFactor * sg.QMax;
            return gx * gx + gy * gy + gz * gz > rc * rc ? -1 : t0;
        }

        // the distance between [mn, mx] and the interval of u and v, 0 if they meet
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double gap(double mn, double mx, double u, double v)
        {
            double lo = u < v ? u : v, hi = u < v ? v : u;
            return mn > hi ? mn - hi : lo > mx ? lo - mx : 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double box_entry_inner(int node, ref SegFast sg, double tmax)
        {
            double t0 = 0, t1 = tmax;
            Vector3d mn = nd[node].Min, mx = nd[node].Max;
            double r = sg.RInner;
            double mnx = mn.x - r, mxx = mx.x + r;
            if (mnx > mxx || !clip_fast(mnx, mxx, sg.A.x, sg.D.x, sg.Ix, ref t0, ref t1)) return -1;
            double mny = mn.y - r, mxy = mx.y + r;
            if (mny > mxy || !clip_fast(mny, mxy, sg.A.y, sg.D.y, sg.Iy, ref t0, ref t1)) return -1;
            double mnz = mn.z - r, mxz = mx.z + r;
            if (mnz > mxz || !clip_fast(mnz, mxz, sg.A.z, sg.D.z, sg.Iz, ref t0, ref t1)) return -1;
            return t0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool clip_fast(double mn, double mx, double o, double dir, double inv, ref double t0, ref double t1)
        {
            if (dir == 0)
                return !(o < mn || o > mx);
            double ta, tb;
            if (dir > 0) {
                ta = (mn - o) * inv;
                tb = (mx - o) * inv;
            } else {
                ta = (mx - o) * inv;
                tb = (mn - o) * inv;
            }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            return !(t0 > t1);
        }

        // the segment a + t d with outward-bracketed reciprocals of the direction and coordinate magnitude
        struct Seg
        {
            public Vector3d A, D;
            public double IxLo, IxHi, IyLo, IyHi, IzLo, IzHi, MaxAbs;
            public Seg(Vector3d a, Vector3d d)
            {
                A = a; D = d;
                double ix = 1.0 / d.x, iy = 1.0 / d.y, iz = 1.0 / d.z;
                IxLo = ExactInterval.Down(ix); IxHi = ExactInterval.Up(ix);
                IyLo = ExactInterval.Down(iy); IyHi = ExactInterval.Up(iy);
                IzLo = ExactInterval.Down(iz); IzHi = ExactInterval.Up(iz);
                MaxAbs = Math.Max(a.MaxAbs, (a + d).MaxAbs);
            }
        }

        // the caller found that the segment enters the node box (expanded by r) at a parameter t <= best: before lever 1,
        // each node computed that entry again with min(best, 1), which also gives t >= 0 then (the entry does not depend
        // on the end parameter, and t <= min(best, 1) passes each axis' clip)
        void entry_rec(int node, ref Seg sg, double r, ref double best)
        {
            double tmax = Math.Min(best, 1);
            Vector3d sn = nd[node].N;
            double s0 = sn.Dot(sg.A), s1 = s0 + tmax * sn.Dot(sg.D);
            double slabSlack = 64 * MathUtil.Epsilon * (Math.Max(nd[node].Min.MaxAbs, nd[node].Max.MaxAbs) + sg.MaxAbs);   // (derivation at tet_rec)
            if (Math.Min(s0, s1) > ExactInterval.Up(nd[node].DMax + r + slabSlack)
                || Math.Max(s0, s1) < ExactInterval.Down(nd[node].DMin - r - slabSlack))
                return;
            if (nd[node].Count > 0) {
                int end = nd[node].Start + nd[node].Count;
                for (int k = nd[node].Start; k < end; ++k) {
                    double t = primitive_entry_once(order[k], sg.A, sg.D, r, Math.Min(best, 1));
                    if (t >= 0 && t < best) best = t;
                }
                return;
            }
            int c0 = nd[node].Start, c1 = c0 + 1;
            double t0 = box_entry(c0, ref sg, r, tmax), t1 = box_entry(c1, ref sg, r, tmax);
            if (t1 >= 0 && (t0 < 0 || t1 < t0)) { int tc = c0; c0 = c1; c1 = tc; double tt = t0; t0 = t1; t1 = tt; }
            if (t0 >= 0 && t0 <= best) entry_rec(c0, ref sg, r, ref best);
            if (t1 >= 0 && t1 <= best) entry_rec(c1, ref sg, r, ref best);
        }

        // entry parameter of a + t d, t in [0, tmax], into the node box expanded by r; -1 if it misses
        double box_entry(int node, ref Seg sg, double r, double tmax)
        {
            double t0 = 0, t1 = tmax;
            Vector3d mn = nd[node].Min, mx = nd[node].Max;
            if (!clip(ExactInterval.Down(mn.x - r), ExactInterval.Up(mx.x + r), sg.A.x, sg.D.x, sg.IxLo, sg.IxHi, ref t0, ref t1)) return -1;
            if (!clip(ExactInterval.Down(mn.y - r), ExactInterval.Up(mx.y + r), sg.A.y, sg.D.y, sg.IyLo, sg.IyHi, ref t0, ref t1)) return -1;
            if (!clip(ExactInterval.Down(mn.z - r), ExactInterval.Up(mx.z + r), sg.A.z, sg.D.z, sg.IzLo, sg.IzHi, ref t0, ref t1)) return -1;
            return t0;
        }

        // Each rounding step is bracketed outward (box Down/Up in box_entry, lo/hi, the reciprocal bracket, the product): every layer alone
        // covers the error of its own step, so the layers are defence in depth; removing one is not observable, removing all is.
        static bool clip(double mn, double mx, double o, double dir, double invLo, double invHi, ref double t0, ref double t1)
        {
            if (dir == 0)
                return !(o < mn || o > mx);
            double lo = ExactInterval.Down(mn - o), hi = ExactInterval.Up(mx - o);
            double ta, tb;
            if (!MathUtil.IsFinite(invLo) || !MathUtil.IsFinite(invHi)) {
                if (dir > 0) {
                    ta = ExactInterval.Down(lo / dir);
                    tb = ExactInterval.Up(hi / dir);
                } else {
                    ta = ExactInterval.Down(hi / dir);
                    tb = ExactInterval.Up(lo / dir);
                }
            } else if (dir > 0) {
                ta = ExactInterval.Down(lo * (lo >= 0 ? invLo : invHi));
                tb = ExactInterval.Up(hi * (hi >= 0 ? invHi : invLo));
            } else {
                ta = ExactInterval.Down(hi * (hi >= 0 ? invLo : invHi));
                tb = ExactInterval.Up(lo * (lo >= 0 ? invHi : invLo));
            }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            return !(t0 > t1);
        }

        /// <summary>
        /// primitive_entry with each vertex ball of a triangle tested once (each capsule tested both of its balls). The
        /// result is the same: each part (ball, cylinder side, slab) has an entry that does not depend on tmax and is
        /// accepted if it is at most the current tmax, which then drops to it, so both give the smallest accepted entry
        /// of the same parts (a repeated ball gives the same value again)
        /// </summary>
        double primitive_entry_once(int i, Vector3d a, Vector3d d, double r, double tmax)
        {
            if (kind[i] != 2)
                return primitive_entry(i, a, d, r, tmax);
            Vector3d p = pa[i], q = pb[i], w = pc[i];
            double t = -1, u;
            if ((u = sphere_entry(a, d, p, r, tmax)) >= 0) { if (u == 0) return 0; t = tmax = u; }
            if ((u = sphere_entry(a, d, q, r, tmax)) >= 0) { if (u == 0) return 0; t = tmax = u; }
            if ((u = sphere_entry(a, d, w, r, tmax)) >= 0) { if (u == 0) return 0; t = tmax = u; }
            if ((u = cylinder_entry(a, d, p, q, r, tmax)) >= 0) { if (u == 0) return 0; t = tmax = u; }
            if ((u = cylinder_entry(a, d, q, w, r, tmax)) >= 0) { if (u == 0) return 0; t = tmax = u; }
            if ((u = cylinder_entry(a, d, w, p, r, tmax)) >= 0) { if (u == 0) return 0; t = tmax = u; }
            if ((u = slab_entry(a, d, p, q, w, pn[i], r, tmax)) >= 0) t = u;
            return t;
        }

        double primitive_entry(int i, Vector3d a, Vector3d d, double r, double tmax)
        {
            switch (kind[i]) {
                case 0: return sphere_entry(a, d, pa[i], r, tmax);
                case 1: return capsule_entry(a, d, pa[i], pb[i], r, tmax);
                default: {
                    double t = capsule_entry(a, d, pa[i], pb[i], r, tmax);
                    if (t == 0) return 0;
                    if (t >= 0) tmax = t;
                    double u = capsule_entry(a, d, pb[i], pc[i], r, tmax);
                    if (u >= 0) { t = u; tmax = u; }
                    u = capsule_entry(a, d, pc[i], pa[i], r, tmax);
                    if (u >= 0) { t = u; tmax = u; }
                    u = slab_entry(a, d, pa[i], pb[i], pc[i], pn[i], r, tmax);
                    if (u >= 0) t = u;
                    return t;
                }
            }
        }

        // entry of a + t d into the ball (c, r), t in [0, tmax]; -1 if none
        static double sphere_entry(Vector3d a, Vector3d d, Vector3d c, double r, double tmax)
        {
            Vector3d m = a - c;
            double C = m.LengthSquared - r * r;
            if (C <= 0) return 0;
            double A = d.LengthSquared, B = m.Dot(d);
            if (A == 0 || B >= 0) return -1;
            double disc = B * B - A * C;
            if (disc < 0) return -1;
            double t = (-B - Math.Sqrt(disc)) / A;
            return (t >= 0 && t <= tmax) ? t : -1;
        }

        // entry into the capsule around p-q: the two balls or the lateral surface of the cylinder
        static double capsule_entry(Vector3d a, Vector3d d, Vector3d p, Vector3d q, double r, double tmax)
        {
            double best = -1;
            double t = sphere_entry(a, d, p, r, tmax);
            if (t == 0) return 0;
            if (t >= 0) { best = t; tmax = t; }
            t = sphere_entry(a, d, q, r, tmax);
            if (t == 0) return 0;
            if (t >= 0) { best = t; tmax = t; }
            t = cylinder_entry(a, d, p, q, r, tmax);
            return t >= 0 ? t : best;
        }

        // entry through the lateral surface of the cylinder around p-q between p and q, t in [0, tmax]; 0 if a is inside
        // that part of the cylinder, -1 if none (also if a starts inside the infinite cylinder beyond p or q: it enters
        // through a ball then)
        static double cylinder_entry(Vector3d a, Vector3d d, Vector3d p, Vector3d q, double r, double tmax)
        {
            Vector3d e = q - p;
            double l2 = e.LengthSquared;
            if (l2 == 0) return -1;
            Vector3d m = a - p;
            double me = m.Dot(e), de = d.Dot(e);
            Vector3d mp = m - (me / l2) * e, dp = d - (de / l2) * e;
            double C = mp.LengthSquared - r * r;
            if (C <= 0) {
                double s0 = me / l2;
                return (s0 >= 0 && s0 <= 1) ? 0 : -1;
            }
            double A = dp.LengthSquared, B = mp.Dot(dp);
            if (A == 0 || B >= 0) return -1;
            double disc = B * B - A * C;
            if (disc < 0) return -1;
            double t = (-B - Math.Sqrt(disc)) / A;
            if (t < 0 || t > tmax) return -1;
            double s = (me + t * de) / l2;
            return (s >= 0 && s <= 1) ? t : -1;
        }

        // entry through the two faces of the triangle's prism (offset planes, inside the triangle)
        static double slab_entry(Vector3d a, Vector3d d, Vector3d p0, Vector3d p1, Vector3d p2, Vector3d n, double r, double tmax)
        {
            double h0 = (a - p0).Dot(n), dn = d.Dot(n);
            if (Math.Abs(h0) <= r) {
                Vector3d x = a - h0 * n;
                if (in_triangle(x, p0, p1, p2, n)) return 0;
                return -1;      // enters through a side wall, which is inside the edge capsules
            }
            double t;
            if (h0 > r) {
                if (dn >= 0) return -1;
                t = (r - h0) / dn;
            } else {
                if (dn <= 0) return -1;
                t = (-r - h0) / dn;
            }
            if (t < 0 || t > tmax) return -1;
            Vector3d y = a + t * d;
            Vector3d yp = y - (y - p0).Dot(n) * n;
            return in_triangle(yp, p0, p1, p2, n) ? t : -1;
        }
    }
}
