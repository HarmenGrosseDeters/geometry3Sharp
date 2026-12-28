// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // P1: orientation and in-circle predicates on point ids
    internal partial class ExactMeshArrangement
    {
        /// <summary>
        /// point id lies on plane (a canonical plane key) by its construction (sufficient, not necessary): Planes with that
        /// plane among its three, EdgePlane with that plane or with both ends of its edge on it, an input point that is a
        /// corner of the triangle whose plane it is. Exact: a constructed point lies exactly on the planes it was
        /// constructed from, a corner on its triangle's plane, and an edge with both ends on a plane lies in it
        /// </summary>
        internal bool OnPlaneByConstruction(int id, int plane)
        {
            PointKey key = keys[Canonical(id)];
            switch (key.Kind) {
                case PointKind.Planes:
                    return key.A == plane || key.B == plane || key.C == plane;
                case PointKind.EdgePlane:
                    return key.B == plane || (OnPlaneByConstruction((int)(key.A >> 32), plane) && OnPlaneByConstruction((int)(key.A & 0xFFFFFFFF), plane));
                case PointKind.Input: {
                    if ((plane & 3) != 0)
                        return false;
                    Index3i c = Triangles[plane >> 2].Corners;
                    int x = Canonical(id);
                    return Canonical(c.a) == x || Canonical(c.b) == x || Canonical(c.c) == x;
                }
                default:
                    return false;
            }
        }

        /// <summary> orientation of three points in the projection of triangle t, +1 if counter-clockwise like t </summary>
        [MethodImpl(JitHints.Optimize)]
        public int Orient(InputTriangle t, int p, int q, int r)
        {
            return Orient(t, p, q, r, null);
        }

        /// <summary>
        /// The floating-point filter of Orient for the edges of one triangle (a, b, c) against many points x (ExactPlanarSimplify's ear
        /// test): the approximations of a, b, c and their errors are read once. EdgeSign(edge, x) is the sign of Orient(t, p, q, x) for the
        /// edge (p, q) = (a, b), (b, c) or (c, a) if the filter of Orient decides it, else 0 (also 0 for repeated points and with
        /// DisableFilters, so a 0 says nothing). It is Orient's filter stage for stage: the same error e (the largest approximation error
        /// of p, q, x), the same orient2d_approx on the same values and its bound err; the sign is returned only if |fdet| > err
        /// (strictly): the determinant of the exact points differs from fdet by at most err, so the exact sign is the sign of fdet.
        /// A nonzero result therefore equals Orient's, never another sign.
        /// </summary>
        internal struct TriangleFilter
        {
            internal Vector3d A, B, C;
            internal double EA, EB, EC;
            internal int I, J, Sign0;
            internal bool Active;
        }

        internal TriangleFilter BeginTriangleFilter(InputTriangle t, int a, int b, int c)
        {
            var f = new TriangleFilter();
            if (DisableFilters || a == b || b == c || c == a)
                return f;       // (inactive: every EdgeSign is 0; x equal to a, b or c is never asked)
            f.Active = true;
            f.I = (t.Axis + 1) % 3; f.J = (t.Axis + 2) % 3; f.Sign0 = t.Sign;
            f.A = approx[a]; f.B = approx[b]; f.C = approx[c];
            f.EA = approxErr[a]; f.EB = approxErr[b]; f.EC = approxErr[c];
            return f;
        }

        // which edge: 0 = (a, b), 1 = (b, c), 2 = (c, a)
        [MethodImpl(JitHints.Optimize)]
        internal int EdgeSign(ref TriangleFilter f, int edge, int x)
        {
            if (f.Active == false)
                return 0;
            Vector3d px = approx[x];
            double ex = approxErr[x];
            Vector3d p, q; double ep, eq;
            if (edge == 0) { p = f.A; q = f.B; ep = f.EA; eq = f.EB; }
            else if (edge == 1) { p = f.B; q = f.C; ep = f.EB; eq = f.EC; }
            else { p = f.C; q = f.A; ep = f.EC; eq = f.EA; }
            double e = MathUtil.MaxExact(ep, MathUtil.MaxExact(eq, ex));
            double err;
            double fdet = orient2d_approx(p, q, px, f.I, f.J, e, out err);
            if (fdet > err) return f.Sign0;
            if (-fdet > err) return -f.Sign0;
            return 0;
        }

        /// <summary> Orient, with the local points of t as a second filter (null: none) </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int Orient(InputTriangle t, int p, int q, int r, LocalPoints local)
        {
            if (p == q || q == r || r == p)
                return 0;
            PredicateStats.Call(PredicateStats.Kind.ArrOrient);
            int i = (t.Axis + 1) % 3, j = (t.Axis + 2) % 3;
            if (DisableFilters == false) {
                double e = MathUtil.MaxExact(approxErr[p], MathUtil.MaxExact(approxErr[q], approxErr[r]));
                double err;
                double fdet = orient2d_approx(approx[p], approx[q], approx[r], i, j, e, out err);
                if (fdet > err) return t.Sign;
                if (-fdet > err) return -t.Sign;
            }
            PredicateStats.ExactStage(PredicateStats.Kind.ArrOrient);
            if (collinear_on_input_edge(p, q, r)) {
                if (local != null)
                    local.Zeros++;
                return 0;
            }
            int ra = exact_ref(p), rb = exact_ref(q), rc = exact_ref(r);
            Vector3d da, db, dc;
            if (exact_double(p, ra, out da) && exact_double(q, rb, out db) && exact_double(r, rc, out dc)) {
                // integer points with double coordinates: the same determinant (W = 1), by the adaptive predicate
                return ExactPredicates.Orient2d(new Vector2d(da[i], da[j]), new Vector2d(db[i], db[j]), new Vector2d(dc[i], dc[j])) * t.Sign;
            }
            if (ra > 0 && rb > 0 && rc > 0)
                return FixedArith.Orient(ref fixedPoints[ra - 1], ref fixedPoints[rb - 1], ref fixedPoints[rc - 1], i, j) * t.Sign;
            // (in the triangulation, before the BigInteger stage: points collinear by their constructions, the points on a
            // segment or on an edge of the triangle, give 0 without arithmetic; then the local filter, which the stages
            // above beat: they cost less than the conversion)
            if (local != null && local.CollinearByConstruction(p, q, r)) {
                local.Zeros++;
                return 0;
            }
            Vector3d lp, lq, lr;
            if (local != null && DisableFilters == false && local.Get(p, out lp) && local.Get(q, out lq) && local.Get(r, out lr)) {
                double err;
                double fdet = orient2d_approx(lp, lq, lr, 0, 1, MathUtil.MaxExact(lp.z, MathUtil.MaxExact(lq.z, lr.z)), out err);
                if (fdet > err) { local.Decided++; return t.Sign; }
                if (-fdet > err) { local.Decided++; return -t.Sign; }
            }
            return ExactLimbSigns.Orient2(Exact(p), Exact(q), Exact(r), i, j) * t.Sign;
        }

        /// <summary>
        /// Lock-free indirect centroid (A + B + C) / 3 of a triangle piece, evaluated without inserting a point into
        /// the arrangement. Holds the floating-point approximation and a rigorous per-coordinate error bound derived
        /// from approx[A..C] and approxErr[A..C], and computes the unreduced exact rational ExactPoint3 (W &gt; 0) lazily
        /// only when a floating-point filter is inconclusive.
        /// </summary>
        internal struct CentroidQuery
        {
            public readonly int A, B, C;
            public readonly Vector3d Approx;
            public readonly double ApproxErr;
            ExactPoint3 exact;
            bool hasExact;

            [MethodImpl(JitHints.Optimize)]
            public CentroidQuery(ExactMeshArrangement arr, int a, int b, int c)
            {
                A = a; B = b; C = c;
                Vector3d fa = arr.approx[a], fb = arr.approx[b], fc = arr.approx[c];
                double ea = arr.approxErr[a], eb = arr.approxErr[b], ec = arr.approxErr[c];
                Vector3d cent = (fa + fb + fc) / 3.0;
                double mx = Math.Abs(fa.x) + Math.Abs(fb.x) + Math.Abs(fc.x);
                double my = Math.Abs(fa.y) + Math.Abs(fb.y) + Math.Abs(fc.y);
                double mz = Math.Abs(fa.z) + Math.Abs(fb.z) + Math.Abs(fc.z);
                double m = MathUtil.MaxExact(mx, MathUtil.MaxExact(my, mz));
                // Per-coordinate error of fl((fl(fa + fb) + fc) / 3) vs exact (A + B + C) / 3:
                // input approximation error <= (ea + eb + ec) / 3;
                // rounding error of the two additions (IEEE-754 addition has exact subnormal underflow) and division by 3
                // is at most u * (1 + u + u^2 / 3) * m + 2^-1075 (u = 2^-53); with U = 2u = 2^-52, 1.1 * U * m = 2.2 * u * m;
                // 1.01 absorbs rounding of the bound expression itself and Tiny (1e-300) absorbs subnormal underflow.
                // Note: err <= double.MaxValue implies m <= double.MaxValue and hence |cent.{x,y,z}| <= double.MaxValue / 3.
                double err = 1.01 * ((ea + eb + ec) / 3.0 + 1.1 * U * m) + Tiny;
                if (!(err <= double.MaxValue))
                    err = double.PositiveInfinity;
                Approx = cent;
                ApproxErr = err;
                exact = default(ExactPoint3);
                hasExact = false;
            }

            /// <summary>
            /// Unreduced exact rational centroid (W &gt; 0, no GCD): multiplying homogeneous coordinates by any positive
            /// scalar preserves all 2D orientation and linear-direction comparison signs.
            /// </summary>
            [MethodImpl(JitHints.Optimize)]
            public ExactPoint3 Exact(ExactMeshArrangement arr)
            {
                if (hasExact == false) {
                    ExactPoint3 pa = arr.Exact(A), pb = arr.Exact(B), pc = arr.Exact(C);
                    BigInteger wbc = pb.W * pc.W, wac = pa.W * pc.W, wab = pa.W * pb.W;
                    exact = ExactPoint3.CreateUnreduced(
                        pa.X * wbc + pb.X * wac + pc.X * wab,
                        pa.Y * wbc + pb.Y * wac + pc.Y * wab,
                        pa.Z * wbc + pb.Z * wac + pc.Z * wab,
                        3 * pa.W * wbc);
                    hasExact = true;
                }
                return exact;
            }
        }

        /// <summary>
        /// Exact 2D orientation of (p, q, c) in the projection of triangle t, where c is an indirect triangle centroid
        /// evaluated without inserting a point into the arrangement. Matches Orient(t, p, q, AddPoint(centroid)) in sign.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int OrientCentroid(InputTriangle t, int p, int q, ref CentroidQuery c)
        {
            if (p == q)
                return 0;
            PredicateStats.Call(PredicateStats.Kind.ArrOrient);
            int i = (t.Axis + 1) % 3, j = (t.Axis + 2) % 3;
            if (DisableFilters == false) {
                double e = MathUtil.MaxExact(MathUtil.MaxExact(approxErr[p], approxErr[q]), c.ApproxErr);
                double err;
                double fdet = orient2d_approx(approx[p], approx[q], c.Approx, i, j, e, out err);
                if (fdet > err) return t.Sign;
                if (-fdet > err) return -t.Sign;
            }
            PredicateStats.ExactStage(PredicateStats.Kind.ArrOrient);
            int rp = exact_ref(p), rq = exact_ref(q), ra = exact_ref(c.A), rb = exact_ref(c.B), rc = exact_ref(c.C);
            if (rp > 0 && rq > 0 && ra > 0 && rb > 0 && rc > 0)
                return FixedArith.OrientCentroid(ref fixedPoints[rp - 1], ref fixedPoints[rq - 1],
                    ref fixedPoints[ra - 1], ref fixedPoints[rb - 1], ref fixedPoints[rc - 1], i, j) * t.Sign;
            return ExactLimbSigns.Orient2(Exact(p), Exact(q), c.Exact(this), i, j) * t.Sign;
        }

        /// <summary> InCircle decided from the approximations only (also with DisableFilters): 0 if they do not decide it </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int InCircleFiltered(InputTriangle t, int p, int q, int r, int s)
        {
            int i = (t.Axis + 1) % 3, j = (t.Axis + 2) % 3;
            double e = MathUtil.MaxExact(MathUtil.MaxExact(approxErr[p], approxErr[q]), MathUtil.MaxExact(approxErr[r], approxErr[s]));
            double bound;
            double fdet = incircle_approx(approx[p], approx[q], approx[r], approx[s], i, j, e, out bound);
            if (fdet > bound) return t.Sign;
            if (-fdet > bound) return -t.Sign;
            return 0;
        }

        /// <summary> +1 if s is inside the circle through p, q, r (counter-clockwise in the projection of t) </summary>
        [MethodImpl(JitHints.Optimize)]
        public int InCircle(InputTriangle t, int p, int q, int r, int s)
        {
            return InCircle(t, p, q, r, s, null);
        }

        /// <summary> InCircle, with the local points of t as a second filter (null: none) </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int InCircle(InputTriangle t, int p, int q, int r, int s, LocalPoints local)
        {
            PredicateStats.Call(PredicateStats.Kind.ArrInCircle);
            if (DisableFilters == false) {
                int f = InCircleFiltered(t, p, q, r, s);
                if (f != 0)
                    return f;
            }
            PredicateStats.ExactStage(PredicateStats.Kind.ArrInCircle);
            int i = (t.Axis + 1) % 3, j = (t.Axis + 2) % 3;
            int ra = exact_ref(p), rb = exact_ref(q), rc = exact_ref(r), rd = exact_ref(s);
            Vector3d da, db, dc, dd;
            if (exact_double(p, ra, out da) && exact_double(q, rb, out db) && exact_double(r, rc, out dc) && exact_double(s, rd, out dd)) {
                // integer points with double coordinates: the same determinant (W = 1, see below), by the adaptive
                // predicate
                return ExactPredicates.InCircle(new Vector2d(da[i], da[j]), new Vector2d(db[i], db[j]),
                    new Vector2d(dc[i], dc[j]), new Vector2d(dd[i], dd[j])) * t.Sign;
            }
            // The 4x4 determinant with rows (x w, y w, x^2 + y^2, w^2) = w^2 (x/w, y/w, |.|^2, 1) has the sign of the
            // one with rows (x/w, y/w, |.|^2, 1) (w^2 > 0), which equals the 3x3 determinant with rows (dx, dy,
            // dx^2 + dy^2) of the differences to d (column operations, then subtracting row d). Each row is multiplied
            // by (w w_d)^2 > 0 to make it integer: (A s, B s, A^2 + B^2) with A = x w_d - x_d w, B likewise, s = w w_d.
            if (ra > 0 && rb > 0 && rc > 0 && rd > 0)
                return FixedArith.InCircle(ref fixedPoints[ra - 1], ref fixedPoints[rb - 1], ref fixedPoints[rc - 1], ref fixedPoints[rd - 1], i, j) * t.Sign;
            // (the local filter only before the BigInteger stage, as in Orient)
            Vector3d lp, lq, lr, ls;
            if (local != null && DisableFilters == false && local.Get(p, out lp) && local.Get(q, out lq) && local.Get(r, out lr) && local.Get(s, out ls)) {
                double bound;
                double fdet = incircle_approx(lp, lq, lr, ls, 0, 1, MathUtil.MaxExact(MathUtil.MaxExact(lp.z, lq.z), MathUtil.MaxExact(lr.z, ls.z)), out bound);
                if (fdet > bound) { local.Decided++; return t.Sign; }
                if (-fdet > bound) { local.Decided++; return -t.Sign; }
            }
            // for counter-clockwise a, b, c this determinant is positive iff d is inside; the projection
            // may mirror the triangle, which flips the orientation of a, b, c and the sign
            return ExactLimbSigns.InCircle(Exact(p), Exact(q), Exact(r), Exact(s), i, j) * t.Sign;
        }

        [MethodImpl(JitHints.Optimize)]
        public static BigInteger Det4(BigInteger[,] m)
        {
            BigInteger det = BigInteger.Zero;
            for (int c = 0; c < 4; ++c) {
                int c0 = (c == 0) ? 1 : 0, c1 = (c <= 1) ? 2 : 1, c2 = (c <= 2) ? 3 : 2;
                BigInteger minor = ExactPoint3.Det3(
                    m[1, c0], m[1, c1], m[1, c2],
                    m[2, c0], m[2, c1], m[2, c2],
                    m[3, c0], m[3, c1], m[3, c2]);
                det += ((c % 2 == 0) ? m[0, c] : -m[0, c]) * minor;
            }
            return det;
        }

        // closed triangle contains point (which lies in its plane)
        [MethodImpl(JitHints.Optimize)]
        bool inside(InputTriangle t, int r)
        {
            return Orient(t, t.Corners[0], t.Corners[1], r) >= 0
                && Orient(t, t.Corners[1], t.Corners[2], r) >= 0
                && Orient(t, t.Corners[2], t.Corners[0], r) >= 0;
        }

        /// <summary> a direction (integer), with its coordinates rounded to double for the filter of compare_along </summary>
        internal struct Direction
        {
            public readonly BigInteger X, Y, Z;
            public readonly double FX, FY, FZ;
            public Direction(BigInteger x, BigInteger y, BigInteger z)
            {
                X = x; Y = y; Z = z;
                FX = ExactPoint3.ToDoubleNearest(x); FY = ExactPoint3.ToDoubleNearest(y); FZ = ExactPoint3.ToDoubleNearest(z);
            }
        }

        // position of point along a direction: compare (d . p1) / w1 with (d . p2) / w2
        internal int compare_along(BigInteger dx, BigInteger dy, BigInteger dz, int p1, int p2)
        {
            return compare_along(new Direction(dx, dy, dz), p1, p2);
        }

        [MethodImpl(JitHints.Optimize)]
        internal int compare_along(in Direction d, int p1, int p2)
        {
            if (p1 == p2)
                return 0;
            PredicateStats.Call(PredicateStats.Kind.ArrAlong);
            if (DisableFilters == false) {
                double bound;
                double diff = along_approx(d.FX, d.FY, d.FZ, approx[p1], approx[p2], MathUtil.MaxExact(approxErr[p1], approxErr[p2]), out bound);
                if (diff > bound) return 1;
                if (-diff > bound) return -1;
            }
            PredicateStats.ExactStage(PredicateStats.Kind.ArrAlong);
            int r1 = exact_ref(p1), r2 = exact_ref(p2);
            if (r1 > 0 && r2 > 0) {
                int c;
                if (compare_along_fixed(d, ref fixedPoints[r1 - 1], ref fixedPoints[r2 - 1], out c))
                    return c;
            }
            ExactPoint3 a = Exact(p1), b = Exact(p2);
            BigInteger ka = (d.X * a.X + d.Y * a.Y + d.Z * a.Z) * b.W;
            BigInteger kb = (d.X * b.X + d.Y * b.Y + d.Z * b.Z) * a.W;
            return ka.CompareTo(kb);
        }

        [MethodImpl(JitHints.Optimize)]
        internal int CompareCentroidAlong(in Direction d, ref CentroidQuery c, int q)
        {
            PredicateStats.Call(PredicateStats.Kind.ArrAlong);
            if (DisableFilters == false) {
                double bound;
                double diff = along_approx(d.FX, d.FY, d.FZ, c.Approx, approx[q], MathUtil.MaxExact(c.ApproxErr, approxErr[q]), out bound);
                if (diff > bound) return 1;
                if (-diff > bound) return -1;
            }
            PredicateStats.ExactStage(PredicateStats.Kind.ArrAlong);
            int rq = exact_ref(q), ra = exact_ref(c.A), rb = exact_ref(c.B), rc = exact_ref(c.C);
            if (rq > 0 && ra > 0 && rb > 0 && rc > 0) {
                int cmp;
                if (compare_centroid_along_fixed(d, ref fixedPoints[ra - 1], ref fixedPoints[rb - 1], ref fixedPoints[rc - 1], ref fixedPoints[rq - 1], out cmp))
                    return cmp;
            }
            ExactPoint3 a = c.Exact(this), b = Exact(q);
            BigInteger ka = (d.X * a.X + d.Y * a.Y + d.Z * a.Z) * b.W;
            BigInteger kb = (d.X * b.X + d.Y * b.Y + d.Z * b.Z) * a.W;
            return ka.CompareTo(kb);
        }

        [MethodImpl(JitHints.Optimize)]
        static unsafe bool compare_centroid_along_fixed(in Direction d, ref FixedPoint3 ca, ref FixedPoint3 cb, ref FixedPoint3 cc, ref FixedPoint3 q, out int c)
        {
            c = 0;
            ulong* l = stackalloc ulong[24];
            int nx, ny, nz;
            bool sx, sy, sz;
            if (FixedPoint3.LoadN(d.X, l, 8, out nx, out sx) == false || FixedPoint3.LoadN(d.Y, l + 8, 8, out ny, out sy) == false
                || FixedPoint3.LoadN(d.Z, l + 16, 8, out nz, out sz) == false)
                return false;
            c = FixedArith.CompareCentroidAlong(ref ca, ref cb, ref cc, ref q,
                new FixedInt(l, nx, sx), new FixedInt(l + 8, ny, sy), new FixedInt(l + 16, nz, sz));
            return true;
        }

        // compare_along on fixed-width points, false if a component of the direction has more than 8 limbs
        [MethodImpl(JitHints.Optimize)]
        static unsafe bool compare_along_fixed(in Direction d, ref FixedPoint3 a, ref FixedPoint3 b, out int c)
        {
            c = 0;
            ulong* l = stackalloc ulong[24];
            int nx, ny, nz;
            bool sx, sy, sz;
            if (FixedPoint3.LoadN(d.X, l, 8, out nx, out sx) == false || FixedPoint3.LoadN(d.Y, l + 8, 8, out ny, out sy) == false
                || FixedPoint3.LoadN(d.Z, l + 16, 8, out nz, out sz) == false)
                return false;
            c = FixedArith.CompareAlong(ref a, ref b, new FixedInt(l, nx, sx), new FixedInt(l + 8, ny, sy), new FixedInt(l + 16, nz, sz));
            return true;
        }

        // direction of the line where the plane line meets the triangle plane
        [MethodImpl(JitHints.Optimize)]
        static Direction line_direction(InputTriangle t, Plane line)
        {
            return new Direction(t.NY * line.C - t.NZ * line.B, t.NZ * line.A - t.NX * line.C, t.NX * line.B - t.NY * line.A);
        }
    }
}
