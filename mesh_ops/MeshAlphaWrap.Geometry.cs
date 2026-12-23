// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        const double MinNormal = 2.2250738585072014e-308; // 2^-1022
        const double FastFacetMin = 7.888609052210118e-31; // 2^-100: s^5 >= 2^-500 >> MinNormal
        const double FastFacetMax = 1.2676506002282294e30; // 2^100:  s^5 <= 2^500 << MaxValue
        const double FastW2Min = 1.1830521861667747e-271;  // 2^-900: FastFacetMin * FastW2Min = 2^-1000 >> MinNormal

        internal static int Pow2Exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }

        static Vector3d ScaleVec(Vector3d v, int n)
        {
            return new Vector3d(ExactPoint3.ScaleB(v.x, n), ExactPoint3.ScaleB(v.y, n), ExactPoint3.ScaleB(v.z, n));
        }

        static double SafeLength(Vector3d d)
        {
            double d2 = d.LengthSquared;
            if (d2 >= 4 * MinNormal && !double.IsInfinity(d2))
                return Math.Sqrt(d2);
            double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
            if (double.IsNaN(m))
                return double.NaN;
            if (m == 0)
                return 0;
            if (double.IsInfinity(m))
                return double.PositiveInfinity;
            int e = Pow2Exp(m);
            Vector3d ds = ScaleVec(d, -e);
            return ExactPoint3.ScaleB(Math.Sqrt(ds.LengthSquared), e);
        }

        static double SafeHypot(double a, double b)
        {
            double a2 = a * a, b2 = b * b, sum = a2 + b2;
            if (!double.IsInfinity(sum) && (a == 0 || a2 >= 4 * MinNormal) && (b == 0 || b2 >= 4 * MinNormal))
                return Math.Sqrt(sum);
            double m = Math.Max(Math.Abs(a), Math.Abs(b));
            if (double.IsNaN(m))
                return double.NaN;
            if (m == 0)
                return 0;
            if (double.IsInfinity(m))
                return double.PositiveInfinity;
            int e = Pow2Exp(m);
            double sa = ExactPoint3.ScaleB(a, -e), sb = ExactPoint3.ScaleB(b, -e);
            return ExactPoint3.ScaleB(Math.Sqrt(sa * sa + sb * sb), e);
        }

        // Circumcenter offset x = fc - a and outward unit normal nrm of facet (a, b, d).
        // Ordinary scales execute the exact unscaled formula bit-for-bit; extreme scales, mixed exponents, and slivers rescale by exact powers of two.
        static bool FacetCircumcenter(Vector3d a, Vector3d b, Vector3d d, out Vector3d x, out Vector3d nrm)
        {
            Vector3d u = b - a, v = d - a;
            double s = Math.Max(u.MaxAbs, v.MaxAbs);
            if (s >= FastFacetMin && s <= FastFacetMax) {
                Vector3d w = u.Cross(v);
                double w2 = w.LengthSquared;
                if (w2 >= FastW2Min && !double.IsInfinity(w2)) {
                    Vector3d xf = (u.LengthSquared * v.Cross(w) + v.LengthSquared * w.Cross(u)) / (2 * w2);
                    if (xf.IsFinite) {
                        x = xf;
                        nrm = w / Math.Sqrt(w2);
                        return true;
                    }
                }
            }
            if (!a.IsFinite || !b.IsFinite || !d.IsFinite) {
                x = new Vector3d(double.NaN); nrm = new Vector3d(double.NaN);
                return false;
            }
            int preShift = 0;
            if (!u.IsFinite || !v.IsFinite) {
                u = 0.5 * b - 0.5 * a;
                v = 0.5 * d - 0.5 * a;
                preShift = 1;
            }
            double su = u.MaxAbs, sv = v.MaxAbs;
            if (!(su > 0) || !(sv > 0)) {
                x = new Vector3d(double.NaN); nrm = new Vector3d(double.NaN);
                return false;
            }
            int eu = Pow2Exp(su), ev = Pow2Exp(sv);
            Vector3d us = ScaleVec(u, -eu), vs = ScaleVec(v, -ev);
            Vector3d ws = us.Cross(vs);
            double wm = ws.MaxAbs;
            if (!(wm > 0)) {
                x = new Vector3d(double.NaN); nrm = new Vector3d(double.NaN);
                return false;
            }
            int wExp = Pow2Exp(wm);
            Vector3d wn = ScaleVec(ws, -wExp);
            double wn2 = wn.LengthSquared;
            double denom = 2 * wn2;
            Vector3d n1 = us.LengthSquared * vs.Cross(wn);
            Vector3d n2 = vs.LengthSquared * wn.Cross(us);
            int shift1 = eu + preShift - wExp, shift2 = ev + preShift - wExp;
            if (Math.Abs(eu - ev) > 60 && Math.Max(shift1, shift2) <= 1000) {
                x = ScaleVec(n1 / denom, shift1) + ScaleVec(n2 / denom, shift2);
            } else if (eu >= ev) {
                x = ScaleVec((n1 + ScaleVec(n2, ev - eu)) / denom, shift1);
            } else {
                x = ScaleVec((ScaleVec(n1, eu - ev) + n2) / denom, shift2);
            }
            nrm = wn / Math.Sqrt(wn2);
            return true;
        }

        static double SafePlaneSignedOffset(Vector3d p, Vector3d a, Vector3d x, Vector3d fc, Vector3d nrm)
        {
            if (fc.IsFinite) {
                Vector3d diff = p - fc;
                if (diff.IsFinite) {
                    double t = diff.Dot(nrm);
                    if (!double.IsInfinity(t))
                        return t;
                }
            }
            if (!p.IsFinite || !a.IsFinite || !x.IsFinite)
                return double.NaN;
            return 4.0 * ((0.25 * p - 0.25 * a) - 0.25 * x).Dot(nrm);
        }

        /// <summary>
        /// (tests) the smallest radius of the balls through a, b, d whose centers lie on the segment [from, to] of the
        /// triangle's normal line through its circumcenter (Phi(f) of facet_empty_ball)
        /// </summary>
        internal static double EmptyBallRadius(Vector3d a, Vector3d b, Vector3d d, Vector3d from, Vector3d to)
        {
            if (!FacetCircumcenter(a, b, d, out Vector3d x, out Vector3d nrm))
                return double.NaN;
            double R = SafeLength(x);
            if (double.IsInfinity(R) || double.IsNaN(R))
                return R;
            Vector3d fc = a + x;
            double t0 = SafePlaneSignedOffset(from, a, x, fc, nrm);
            double t1 = SafePlaneSignedOffset(to, a, x, fc, nrm);
            // (a flat facet: no finite normal; NaN compares false and gives the circumradius, as before)
            if (!(Math.Min(t0, t1) > 0) && !(Math.Max(t0, t1) < 0))
                return R;
            double t = Math.Min(Math.Abs(t0), Math.Abs(t1));
            return SafeHypot(R, t);
        }

        /// <summary>
        /// The paper's Phi(f) (Definition 2, Fig. 23): the radius of the smallest empty ball through the vertices of facet i
        /// of cell c. The balls through the vertices have their centers on the facet's normal line through its
        /// circumcenter; the empty ones are those with the center on the dual Voronoi edge. So Phi(f) is the facet's
        /// circumradius if the edge passes through the facet's plane, otherwise the radius at the edge's end nearer to
        /// it. An alpha ball can pass through the facet if Phi(f) is larger than alpha. At least the circumradius.
        /// </summary>
        double facet_empty_ball(int c, int i)
        {
            return facet_empty_ball(c, i, out _, out _);
        }

        double facet_empty_ball(int c, int i, out Vector3d from, out Vector3d to)
        {
            Index3i f = dt.FacetVertices(c, i);
            Vector3d a = dt.GetVertex(f.a), b = dt.GetVertex(f.b), d = dt.GetVertex(f.c);
            bool ok = FacetCircumcenter(a, b, d, out Vector3d x, out Vector3d nrm);
            Vector3d fc = a + x;
            dual_edge_endpoints(c, i, fc, nrm, out from, out to);
            if (!ok)
                return double.NaN;
            double R = SafeLength(x);
            if (double.IsInfinity(R) || double.IsNaN(R))
                return R;
            double t0 = SafePlaneSignedOffset(from, a, x, fc, nrm);
            double t1 = SafePlaneSignedOffset(to, a, x, fc, nrm);
            if (!(Math.Min(t0, t1) > 0) && !(Math.Max(t0, t1) < 0))
                return R;
            double t = Math.Min(Math.Abs(t0), Math.Abs(t1));
            return SafeHypot(R, t);
        }

        /// <summary>
        /// Circumradius of facet i of cell c
        /// </summary>
        double facet_radius(int c, int i)
        {
            Index3i f = dt.FacetVertices(c, i);
            Vector3d a = dt.GetVertex(f.a), b = dt.GetVertex(f.b), d = dt.GetVertex(f.c);
            if (!FacetCircumcenter(a, b, d, out Vector3d x, out _))
                return double.NaN;
            return SafeLength(x);
        }

        /// <summary>
        /// The Voronoi edge dual to facet i of the inside cell c, from the circumcenter of the outside cell to
        /// that of c (centers of the empty balls through the facet; a ray for a facet on the box)
        /// </summary>
        void dual_edge(int c, int i, out Vector3d from, out Vector3d to)
        {
            Index3i f = dt.FacetVertices(c, i);
            Vector3d a = dt.GetVertex(f.a), b = dt.GetVertex(f.b), d = dt.GetVertex(f.c);
            FacetCircumcenter(a, b, d, out Vector3d x, out Vector3d nrm); // nrm outwards of c
            dual_edge_endpoints(c, i, a + x, nrm, out from, out to);
        }

        void dual_edge_endpoints(int c, int i, Vector3d fc, Vector3d nrm, out Vector3d from, out Vector3d to)
        {
            to = clamp_center(circumcenter(c), fc, nrm, -1);
            int n = dt.Neighbour(c, i);
            if (n < 0)
                from = fc + (Math.Max((to - fc).Dot(nrm), 0) + 4 * dt.Box.DiagonalLength) * nrm;
            else
                from = clamp_center(circumcenter(n), fc, nrm, 1);
        }

        // circumcenters of flat cells can be far away or not finite: keep them on the facet's normal line,
        // within a few box diagonals (beyond that, they are outside the box either way)
        Vector3d clamp_center(Vector3d cc, Vector3d fc, Vector3d nrm, int side)
        {
            double lim = 4 * dt.Box.DiagonalLength;
            if (!cc.IsFinite)
                return fc + side * lim * nrm;
            double t = (cc - fc).Dot(nrm);
            // (a difference that overflows can make t NaN: then the centre is not trusted either)
            if (double.IsNaN(t))
                return fc + side * lim * nrm;
            if (Math.Abs(t) > lim)
                return fc + Math.Sign(t) * lim * nrm;
            return cc;
        }

        // Rule 1: first crossing of the Voronoi edge from -> to with the offset surface
        bool rule_intersection(Vector3d from, Vector3d to, out Vector3d p)
        {
            p = Vector3d.Zero;
            double t = oracle.FirstEntry(from, to, offset);
            if (t < 0)
                return false;
            if (t > 0) {
                p = from + t * (to - from);
                return true;
            }
            // from is already within the offset: the edge crosses the surface if it leaves (bisection)
            double dto = oracle.Distance(to) - offset;
            if (!(dto > 0))
                return false;
            double lo = 0, hi = 1;
            for (int k = 0; k < 60; ++k) {
                double mid = 0.5 * (lo + hi);
                if (oracle.Distance(from + mid * (to - from)) > offset) hi = mid; else lo = mid;
            }
            p = from + hi * (to - from);
            return true;
        }

        double vertex_distance(int v, RoundGate g = null)
        {
            double d = vertexDistance[v];
            if (double.IsNaN(d)) {
                d = oracle.Distance(dt.GetVertex(v));
                if (g != null) g.Distances.Add((v, d));
                else vertexDistance[v] = d;
            }
            return d;
        }

        // does cell c intersect the input (come closer than the contact tolerance)?
        bool cell_touches_input(int c, RoundGate g = null)
        {
            int st = dt.CellStamp(c);
            int entry = inParallelRound ? Volatile.Read(ref touchStamp[c]) : touchStamp[c];
            if ((entry >> 1) == st) return (entry & 1) != 0;
            bool x = touches_input(c, g);
            if (st > 0 && st <= (int.MaxValue >> 1)) {
                int packed = (st << 1) | (x ? 1 : 0);
                if (inParallelRound) Volatile.Write(ref touchStamp[c], packed);
                else touchStamp[c] = packed;
            }
            return x;
        }

        bool touches_input(int c, RoundGate g = null)
        {
            Index4i t = dt.GetCell(c);
            double da = vertex_distance(t.a, g); if (da < contact) return true;
            double db = vertex_distance(t.b, g); if (db < contact) return true;
            double dd = vertex_distance(t.c, g); if (dd < contact) return true;
            double de = vertex_distance(t.d, g); if (de < contact) return true;
            Vector3d a = dt.GetVertex(t.a), b = dt.GetVertex(t.b), d = dt.GetVertex(t.c), e = dt.GetVertex(t.d);
            // the cell is within (longest edge at v) of each vertex v: far enough from the input if a vertex is
            // farther from it than that (distance is 1-Lipschitz). (A closest point query at the centroid rejects
            // almost nothing either: near the result the cells are larger than their distance to the input.)
            double ab = a.Distance(b), ad = a.Distance(d), ae = a.Distance(e), bd = b.Distance(d), be = b.Distance(e), deLen = d.Distance(e);
            if (da - Math.Max(ab, Math.Max(ad, ae)) > contact || db - Math.Max(ab, Math.Max(bd, be)) > contact
                || dd - Math.Max(ad, Math.Max(bd, deLen)) > contact || de - Math.Max(ae, Math.Max(be, deLen)) > contact)
                return false;
            return oracle.TetrahedronTouches(a, b, d, e, contact);
        }

        // Rule 2: projection of the circumcenter of c onto the offset surface. The projected center is the cell's own,
        // not the end of the dual edge (clamped for flat cells: dual_edge): with the true center, the point lies deep
        // inside the empty circumsphere (c touches the input, so the center is closer than the radius R to it, and
        // |center - p| = |distance - offset| <= R - min(offset, R - offset) + contact), so it removes the cell and is at
        // least min(offset, alpha - offset) - contact from every vertex (R > alpha: the gate facet is larger). The projection of the
        // clamped center of a flat cell with a box corner (circumradius above 4 box diagonals, at small alpha) missed
        // the circumsphere: the cell stayed, and the points of neighbouring flat cells landed next to each other,
        // down to 1e-6 alpha apart, which made needles on the result. If the point does not lie strictly inside the
        // circumsphere after all (center not finite, rounding), the clamped end of the dual edge is projected as before
        // (counted, see Counts["projection_fallbacks"]). The guard proves that the cell is removed, not the depth: with
        // a rounded circumcenter the separation holds up to that rounding.
        bool rule_projection(int c, int i, Vector3d to, out Vector3d p, RoundGate g = null)
        {
            Vector3d cc = circumcenter(c);
            if (ForceProjectionFallback == false && MathUtil.IsFinite(cc.x) && MathUtil.IsFinite(cc.y) && MathUtil.IsFinite(cc.z)
                && project_to_offset(c, i, cc, out p) && dt.InCircumsphere(c, p) > 0)
                return true;
            if (g != null) g.Fallback = true;
            else projectionFallbacks++;
            return project_to_offset(c, i, to, out p);
        }

        // the point of the offset surface closest to cc (the closest input point moved by offset towards cc)
        bool project_to_offset(int c, int i, Vector3d cc, out Vector3d p)
        {
            Vector3d q;
            double d2 = oracle.DistanceSquared(cc, out q);
            // (a distance that overflows (a circumcenter beyond 1e154) gives no direction: p would be q, on the input)
            if (!MathUtil.IsFinite(d2)) {
                p = Vector3d.Zero;
                return false;
            }
            double dist = Math.Sqrt(d2);
            Vector3d dir;
            if (dist > 1e-12 * diag) {
                dir = (cc - q) / dist;
            } else {
                // circumcenter on the input: go towards the outside cell
                Index3i f = dt.FacetVertices(c, i);
                dir = AlphaWrapOracle.Unit((dt.GetVertex(f.b) - dt.GetVertex(f.a)).Cross(dt.GetVertex(f.c) - dt.GetVertex(f.a)));
            }
            p = q + offset * dir;
            return double.IsNaN(p.x + p.y + p.z) == false;
        }
    }
}
