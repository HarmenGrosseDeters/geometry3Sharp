// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary>
    /// The candidate pairs of the triangles of a vertex star (the triangles that share a hub vertex v) that can meet beyond v,
    /// for MeshRepairMetrics's self-intersection join. A star of degree d has d (d - 1) / 2 pairs, and all of them have
    /// overlapping bounding boxes (every box contains v), so a box join enumerates them all; this finds the O(d) pairs that can
    /// matter, in O(d log d) plus their number, and the caller decides each of them with the exact pair test it uses everywhere
    /// else. The answer is therefore the join's answer, provided that this has **no false negatives**: that is the contract,
    /// argued here and tested against a brute-force reference (MeshRepairMetricsStarTests).
    ///
    /// The idea: two triangles (v, a1, b1) and (v, a2, b2) that meet beyond v have a ray from v in common, so the directions of
    /// the two wedges overlap. The direction of a wedge is the azimuth range of its two link vertices around an axis, seen along
    /// the axis. The azimuth intervals of the wedges are sorted and swept; the pairs of overlapping intervals are the candidates.
    ///
    /// Why the intervals contain the true azimuth ranges (no false negative):
    ///  - The projection. e1 and e2 are two fixed double vectors (computed from the axis in doubles, used as the exact real
    ///    vectors they are: they need not be orthonormal, only independent). P(q) = (q.e1, q.e2) is a linear map. The wedge
    ///    {s a + t b: s, t >= 0} maps to the planar cone spanned by P(a) and P(b), which is the sector between them (less than
    ///    pi) if P(a) and P(b) are not antiparallel and not zero. A direction u in both wedges gives P(u) in both sectors, so
    ///    the angle of P(u) is in both azimuth ranges. If P(a) or P(b) is zero or the two are (nearly) antiparallel, the wedge
    ///    may contain the kernel direction of P (the axis), where the azimuth is undefined: such a triangle is WIDE and is
    ///    paired with every other triangle of the star.
    ///  - The error of an azimuth. For a link vertex p, q = fl(p - v) has a relative error of at most u = 2^-53 in each component
    ///    (a correctly rounded difference). x = fl(q.e1) has at most 4 roundings (the one of q, three products and two sums
    ///    counted together at their worst: gamma_4 = 4 u / (1 - 4 u)) so |x - x_true| &lt;= gamma_4 Sx with Sx = sum |q_k e1_k|,
    ///    and the same for y with Sy. Let E = 1.001 gamma_4 (Sx + Sy) (the factor covers the rounding of E itself): E is at
    ///    least the 2-norm of the error of the computed vector (x, y). With r = E / hypot(x, y) &lt;= 1/4 the angle between the
    ///    computed and the true direction is at most arcsin(r) (the tangent from the origin to the disk of radius E; the bound used is the safe 1.5 r for r &lt;= 1/4). atan2 (CoreMath.Atan2, correctly rounded: no platform libm) adds at most AtanError (4e-15 rad,
    ///    about 4 ulp at pi; the libm of the platforms are below 2 ulp). So the true azimuth of p is within
    ///    delta_p = 1.5 E / hypot(x, y) + AtanError of the computed one. A link vertex with r &gt; 1/4 (the direction is not
    ///    determined: p is almost on the axis), with hypot = 0, with a non-finite or a very large or tiny component (below the
    ///    range where the bound holds), or with delta_p above MaxBound makes the triangle WIDE.
    ///  - The interval. With the azimuths phi_a, phi_b and the bounds, the wedge's true azimuth range is the arc between the true
    ///    azimuths of its two link vertices, the arc of length less than pi. The computed arc runs from the start (the smaller
    ///    side of the wrapped difference) over its length; it is widened by delta = max(delta_a, delta_b) at both ends, so it
    ///    contains the true arc. Where the computed length is within 2 delta + 1e-12 of pi, the shorter arc is not determined:
    ///    WIDE. The circle is cut at +-pi: an interval that crosses the cut is entered twice, shifted by 2 pi.
    ///  - Overlap. Two intervals that overlap in the cyclic sense overlap as entered, in at least one of the shifted copies; the
    ///    sweep reports every pair of triangles with overlapping entries, once (the keys are sorted and made unique).
    /// So a pair that meets beyond v is either WIDE (paired with all) or has overlapping intervals (found): no false negative.
    /// What the intervals cannot exclude, the exact test confirms: no false positive in the result either.
    ///
    /// The cost: for a clean star about 2 d candidates (each triangle with its two neighbours, whose intervals touch at the shared
    /// link vertex). A star whose triangles overlap in azimuth without meeting (two layers of a surface around v) has many
    /// candidates; where there are more than MaxCandidatesPerTriangle per triangle, or more than MaxWide wide triangles, the
    /// result says "all pairs" and the caller tests every pair, as before this change.
    /// </summary>
    internal static class MeshStarIntersections
    {
        const double U = 1.1102230246251565e-16;        // 2^-53
        const double Gamma4 = 4 * U / (1 - 4 * U);
        internal const double AtanError = 4e-15;
        internal const double MaxBound = 0.1;
        // the components of q (nonzero) in this range keep the products and the sums of the bound free of overflow and underflow
        const double MinComponent = 1e-100, MaxComponent = 1e100;
        internal const int MaxWide = 64;
        internal const int MaxCandidatesPerTriangle = 64;

        /// <summary>
        /// the candidate pairs of a star with hub position hub and link vertices a[i], b[i] of triangle i (0 &lt;= i &lt; count), as
        /// keys (i &lt;&lt; 32 | j) with i &lt; j, sorted and unique; or null if the caller has to test all pairs (see the class
        /// comment). axis: the axis of the azimuths (any direction is valid, only the efficiency depends on it); null: the
        /// area weighted normal of the star
        /// </summary>
        internal static long[] Candidates(Vector3d hub, Vector3d[] a, Vector3d[] b, int count, Vector3d? axis = null)
        {
            if (count < 2)
                return new long[0];
            Vector3d[] qa = new Vector3d[count], qb = new Vector3d[count];
            Vector3d n = Vector3d.Zero;
            for (int i = 0; i < count; ++i) {
                qa[i] = a[i] - hub; qb[i] = b[i] - hub;
                n += qa[i].Cross(qb[i]);
            }
            if (axis.HasValue)
                n = axis.Value;
            Vector3d e1, e2;
            Basis(n, out e1, out e2);

            var lo = new List<double>(count + 8);
            var hi = new List<double>(count + 8);
            var owner = new List<int>(count + 8);
            var wide = new List<int>();
            double twoPi = 2 * Math.PI;
            for (int i = 0; i < count; ++i) {
                double l, h;
                if (!WedgeInterval(qa[i], qb[i], e1, e2, out l, out h)) {
                    wide.Add(i);
                    continue;
                }
                add(lo, hi, owner, l, h, i);
                if (l < -Math.PI)
                    add(lo, hi, owner, l + twoPi, h + twoPi, i);
                if (h > Math.PI)
                    add(lo, hi, owner, l - twoPi, h - twoPi, i);
            }
            if (wide.Count > MaxWide)
                return null;

            int m = lo.Count;
            var order = new int[m];
            for (int k = 0; k < m; ++k)
                order[k] = k;
            var loArr = lo.ToArray();
            Array.Sort(order, new LoComparer(loArr));
            long budget = (long)MaxCandidatesPerTriangle * count + (long)wide.Count * count;
            var keys = new List<long>(2 * count + 16);
            for (int p = 0; p < m; ++p) {
                int x = order[p];
                double hx = hi[x];
                for (int q = p + 1; q < m; ++q) {
                    int y = order[q];
                    if (loArr[y] > hx)
                        break;
                    int i = owner[x], j = owner[y];
                    if (i == j)
                        continue;
                    keys.Add(i < j ? ((long)i << 32) | (uint)j : ((long)j << 32) | (uint)i);
                    if (keys.Count > budget)
                        return null;
                }
            }
            foreach (int w in wide)
                for (int j = 0; j < count; ++j)
                    if (j != w) {
                        keys.Add(w < j ? ((long)w << 32) | (uint)j : ((long)j << 32) | (uint)w);
                        if (keys.Count > budget)
                            return null;
                    }
            keys.Sort();
            int u = 0;
            for (int k = 0; k < keys.Count; ++k)
                if (k == 0 || keys[k] != keys[k - 1])
                    keys[u++] = keys[k];
            keys.RemoveRange(u, keys.Count - u);
            return keys.ToArray();
        }

        /// <summary>
        /// the basis (e1, e2) of the azimuths around the axis n (any nonzero direction; not finite or zero: z), as Candidates
        /// uses it: e1, e2 independent of n, not necessarily exactly orthogonal (the class comment)
        /// </summary>
        internal static void Basis(Vector3d n, out Vector3d e1, out Vector3d e2)
        {
            double nl = n.Length;
            if (!(nl > 0) || double.IsInfinity(nl))
                n = new Vector3d(0, 0, 1);
            else
                n = n / nl;
            Vector3d helper = Math.Abs(n.x) <= Math.Abs(n.y) && Math.Abs(n.x) <= Math.Abs(n.z) ? Vector3d.AxisX : Math.Abs(n.y) <= Math.Abs(n.z) ? Vector3d.AxisY : Vector3d.AxisZ;
            e1 = n.Cross(helper);
            e1 = e1 / e1.Length;
            e2 = n.Cross(e1);
        }

        /// <summary>
        /// the azimuth interval [lo, hi] of the wedge with link vertices hub + qa and hub + qb (qa, qb: the computed differences
        /// to the hub) in the basis (e1, e2), widened by its error bound (the class comment): lo in [-pi - MaxBound, pi], hi below
        /// lo + 2 pi, except that a wedge whose two ends have the same azimuth at the cut, read as -pi for one and as pi for the other, gets the whole
        /// circle (more candidates, none missed); false if the wedge is WIDE (an azimuth not determined, or the arc nearly pi)
        /// </summary>
        internal static bool WedgeInterval(Vector3d qa, Vector3d qb, Vector3d e1, Vector3d e2, out double lo, out double hi)
        {
            lo = hi = 0;
            double twoPi = 2 * Math.PI;
            double phiA, phiB, dA, dB;
            if (!azimuth(qa, e1, e2, out phiA, out dA) || !azimuth(qb, e1, e2, out phiB, out dB))
                return false;
            double d = Math.Max(dA, dB);
            double diff = phiB - phiA;
            if (diff > Math.PI) diff -= twoPi;
            else if (diff <= -Math.PI) diff += twoPi;
            double len = Math.Abs(diff);
            if (NearlyAntiparallel(len, d))
                return false;
            // the arc runs from start counterclockwise to end (the computed azimuth of its other end, shifted by 2 pi where the arc
            // crosses the cut: one rounding, not the chain start + len)
            double start = diff >= 0 ? phiA : phiB;
            double end = diff >= 0 ? phiB : phiA;
            if (end < start) end += twoPi;
            lo = start - d; hi = end + d;
            return true;
        }

        /// <summary>
        /// two intervals of WedgeInterval overlap on the circle: as Candidates enters them (an interval that crosses the cut at
        /// +-pi also shifted by 2 pi, closed comparisons), compared here with the second one shifted by -2 pi, 0 and 2 pi
        /// </summary>
        internal static bool IntervalsOverlap(double lo1, double hi1, double lo2, double hi2)
        {
            double twoPi = 2 * Math.PI;
            for (int k = -1; k <= 1; ++k) {
                double l = k == 0 ? lo2 : lo2 + k * twoPi, h = k == 0 ? hi2 : hi2 + k * twoPi;
                if (l <= hi1 && lo1 <= h)
                    return true;
            }
            return false;
        }

        /// <summary>
        /// the two link vertices of a wedge are antiparallel or nearly in the projection (the computed arc between their azimuths, of
        /// length len, is within 2 delta + 1e-12 of pi, so the rounding of the two azimuths could have chosen the longer arc as the
        /// shorter one): the wedge may contain the axis, where the azimuth is undefined, and is WIDE. The same expression as the
        /// inline test was; a function of its own so that its edge is tested with hand-picked values
        /// </summary>
        internal static bool NearlyAntiparallel(double len, double delta)
        {
            return len > Math.PI - 2 * delta - 1e-12;
        }

        static void add(List<double> lo, List<double> hi, List<int> owner, double l, double h, int i)
        {
            lo.Add(l); hi.Add(h); owner.Add(i);
        }

        readonly struct LoComparer : IComparer<int>
        {
            readonly double[] lo;
            public LoComparer(double[] lo) { this.lo = lo; }
            public int Compare(int x, int y) { int c = lo[x].CompareTo(lo[y]); return c != 0 ? c : x.CompareTo(y); }
        }

        /// <summary>
        /// the azimuth of q around the axis of (e1, e2) and its error bound (see the class comment); false if the direction is
        /// not determined (the triangle is wide)
        /// </summary>
        internal static bool azimuth(Vector3d q, Vector3d e1, Vector3d e2, out double phi, out double bound)
        {
            phi = 0; bound = 0;
            double ax = Math.Abs(q.x), ay = Math.Abs(q.y), az = Math.Abs(q.z);
            double mx = Math.Max(ax, Math.Max(ay, az));
            if (!(mx >= MinComponent) || !(mx <= MaxComponent))
                return false;
            if ((ax != 0 && ax < MinComponent) || (ay != 0 && ay < MinComponent) || (az != 0 && az < MinComponent))
                return false;
            double x = q.x * e1.x + q.y * e1.y + q.z * e1.z;
            double y = q.x * e2.x + q.y * e2.y + q.z * e2.z;
            double sx = ax * Math.Abs(e1.x) + ay * Math.Abs(e1.y) + az * Math.Abs(e1.z);
            double sy = ax * Math.Abs(e2.x) + ay * Math.Abs(e2.y) + az * Math.Abs(e2.z);
            double e = 1.001 * Gamma4 * (sx + sy);
            double norm = Math.Sqrt(x * x + y * y);
            if (!(norm > 0) || !(e <= norm / 4))
                return false;
            bound = 1.5 * e / norm + AtanError;
            if (!(bound <= MaxBound))
                return false;
            phi = CoreMath.Atan2(y, x);   // the vendored correctly rounded atan2, not the platform libm: the candidate set is the same on every platform
            return true;
        }

        /// <summary> tests: the error bound of the azimuth of the link vertex p of the star at hub, for the basis of the axis </summary>
        internal static double BoundOf(Vector3d hub, Vector3d p, Vector3d axis)
        {
            Vector3d n = axis / axis.Length;
            Vector3d helper = Math.Abs(n.x) <= Math.Abs(n.y) && Math.Abs(n.x) <= Math.Abs(n.z) ? Vector3d.AxisX : Math.Abs(n.y) <= Math.Abs(n.z) ? Vector3d.AxisY : Vector3d.AxisZ;
            Vector3d e1 = n.Cross(helper);
            e1 = e1 / e1.Length;
            Vector3d e2 = n.Cross(e1);
            double phi, bound;
            return azimuth(p - hub, e1, e2, out phi, out bound) ? bound : double.NaN;
        }
    }
}
