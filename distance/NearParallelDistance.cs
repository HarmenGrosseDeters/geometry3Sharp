using System;

namespace g3
{
    /// <summary>
    /// Distance between two lines, rays or segments (given as an origin, a unit direction and a parameter
    /// interval), also if their directions are nearly, but not exactly, parallel (or their expanded quadratic form cancels).
    /// The 2D distance classes (<see cref="DistSegment2Segment2"/>, <see cref="DistLine2Line2"/>, <see cref="DistLine2Segment2"/>)
    /// use <see cref="TryFind2D"/> at all angles (R38, #3916).
    /// The 3D classes (<see cref="DistLine3Ray3"/>, <see cref="DistLine3Segment3"/>, <see cref="DistRay3Ray3"/>,
    /// <see cref="DistRay3Segment3"/>) switch to <see cref="TryFind3D"/> (after GTE) below
    /// <see cref="SmallDetThreshold"/> or when <c>c &gt; CancelFactor * sqrDist</c> (R65), or the squared parameters are (#3916).
    /// Idea: the squared distance is a convex quadratic in the two parameters; if its unconstrained minimum lies
    /// in the parameter box it is the answer, otherwise the minimum is on the box boundary, where one parameter is at an
    /// endpoint and the other is the clamped projection (point to line, ray or segment).
    /// </summary>
    internal static class NearParallelDistance
    {
        /// <summary>
        /// Below this squared sine of the angle between the directions (an angle of 1e-8) the objects count as parallel
        /// (the caller keeps its parallel branch): directions of lines meant to be parallel carry rounding of 1e-16 up to
        /// about 1e-10 (normalised differences of large coordinates), so a crossing of such a pair is noise, and
        /// the old branch is off by at most the length times the angle: below 1e-8 of the size for segments. Lines and rays
        /// have no end, so a pair that would meet far away is not found to meet: its distance is the one near the origins.
        /// </summary>
        internal const double MinSinSquared = 1e-16;

        /// <summary>
        /// Small-angle threshold on <c>|1 - (d0·d1)^2|</c> (an angle of 1e-2 rad ≈ 0.57°) below which the 3D linear
        /// distance classes use the compensated cross-product solver (<see cref="TryFind3D"/>, after GTE) instead of
        /// WildMagic5's <c>1 - a01^2</c> determinant and expanded <c>+ c</c> quadratic form (R65).
        /// </summary>
        internal const double SmallDetThreshold = 1e-4;

        /// <summary>
        /// Cancellation factor (exact power of two, 2^16 = 65536, for exact 2^k scale invariance): when
        /// <c>c &gt; CancelFactor * sqrDist</c>, the expanded <c>+ c</c> quadratic form lost at least 16 bits to
        /// cancellation, so the 3D classes fall back to <see cref="TryFind3D"/> and <c>|p0 - p1|^2</c> (R65).
        /// </summary>
        internal const double CancelFactor = 65536.0;

        /// <summary> A direction whose squared length is this close to 1 counts as a unit vector (the rounding of a normalized vector, 2^-50) </summary>
        internal const double UnitTolerance = 1.0 / (1L << 50);

        /// <summary>
        /// The direction with length 1 and the length it had: the formulas below assume unit directions, but those of
        /// Line3d, Ray3d and Segment3d may be off by 5e-9 (<see cref="Vector3d.IsNormalized"/>) or, from the float types, by 1e-7,
        /// and then the distance is wrong by the root of that, times the distance along the line (#3916). A direction of length 0
        /// (a segment that is a point) or that is not finite is returned as it is, with length 1.
        /// </summary>
        internal static Vector3d UnitDirection(Vector3d d, out double length)
        {
            double sqr = d.LengthSquared;
            length = 1;
            if (Math.Abs(sqr - 1) <= UnitTolerance || !(sqr > 0) || double.IsInfinity(sqr))
                return d;
            length = Math.Sqrt(sqr);
            return d / length;
        }

        /// <summary> The same in the plane; a parameter on the given object is the one along the unit direction divided by <paramref name="length"/> </summary>
        internal static Vector2d UnitDirection(Vector2d d, out double length)
        {
            double sqr = d.x * d.x + d.y * d.y;
            length = 1;
            if (Math.Abs(sqr - 1) <= UnitTolerance || !(sqr > 0) || double.IsInfinity(sqr))
                return d;
            length = Math.Sqrt(sqr);
            return new Vector2d(d.x / length, d.y / length);
        }

        /// <summary>
        /// Distance of two objects in the plane with unit directions, at any angle. Returns false (outputs undefined) when the
        /// directions are parallel to within <see cref="MinSinSquared"/>; the caller then uses its parallel formula.
        /// An object is c + t d with t in [lo, hi] (infinite bounds allowed). The distance of a crossing is exactly 0.
        /// </summary>
        internal static bool TryFind2D(Vector2d c0, Vector2d d0, double lo0, double hi0,
                                       Vector2d c1, Vector2d d1, double lo1, double hi1,
                                       out double s0, out double s1, out double sqrDist)
        {
            s0 = s1 = sqrDist = 0;
            // the cross product of nearly parallel unit vectors cancels: a compensated difference of products keeps its
            // relative accuracy (1 - (d0.d1)^2 loses half of the digits at an angle of 1e-4)
            double sin = DiffProd(d0.x, d1.y, d0.y, d1.x);
            if (!(sin * sin >= MinSinSquared))
                return false;

            // the same for w x d: its components are about |w|, the results may be small
            Vector2d w = c1 - c0;
            double t0 = DiffProd(w.x, d1.y, w.y, d1.x) / sin;
            double t1 = DiffProd(w.x, d0.y, w.y, d0.x) / sin;
            if (t0 >= lo0 && t0 <= hi0 && t1 >= lo1 && t1 <= hi1) {
                s0 = t0; s1 = t1;
                return true;
            }

            // the squared distance is convex: on the way to its minimum outside of the range one passes the limit that the
            // closest point lies on, so only the limits that t0 and t1 exceed need a look
            sqrDist = double.PositiveInfinity;
            if (t0 < lo0) Candidate2D(c0, d0, lo0, c1, d1, lo1, hi1, false, ref s0, ref s1, ref sqrDist);
            else if (t0 > hi0) Candidate2D(c0, d0, hi0, c1, d1, lo1, hi1, false, ref s0, ref s1, ref sqrDist);
            if (t1 < lo1) Candidate2D(c1, d1, lo1, c0, d0, lo0, hi0, true, ref s0, ref s1, ref sqrDist);
            else if (t1 > hi1) Candidate2D(c1, d1, hi1, c0, d0, lo0, hi0, true, ref s0, ref s1, ref sqrDist);
            // no finite candidate (NaN or overflowing input): leave the case to the caller's parallel branch
            return sqrDist < double.PositiveInfinity;
        }

        /// <summary>
        /// 3D distance (after GTE) between two linear objects <c>c0 + s0 * d0</c> (<c>s0 in [lo0, hi0]</c>) and
        /// <c>c1 + s1 * d1</c> (<c>s1 in [lo1, hi1]</c>): computes <c>det = |d0 x d1|^2</c> with compensated cross
        /// products, applies constrained boundary clamping when the unconstrained minimum falls outside the parameter
        /// box (minimizing the convex quadratic over each finite boundary edge without dividing by <c>det</c>), and
        /// evaluates squared distance directly as <c>|p0 - p1|^2</c>. Returns false when
        /// <c>|d0 x d1|^2 &lt; MinSinSquared</c> (parallel within rounding) or on non-finite / overflowing inputs,
        /// leaving the caller's parallel or legacy branch in charge.
        /// </summary>
        internal static bool TryFind3D(Vector3d c0, Vector3d d0, double lo0, double hi0,
                                       Vector3d c1, Vector3d d1, double lo1, double hi1,
                                       out double s0, out double s1, out double sqrDist)
        {
            s0 = s1 = sqrDist = 0;

            Vector3d n = Cross(d0, d1);
            double n2 = n.LengthSquared;
            if (!(n2 >= MinSinSquared))
                return false;

            Vector3d w = c1 - c0;
            double t0 = Cross(w, d1).Dot(n) / n2;
            double t1 = Cross(w, d0).Dot(n) / n2;
            if (!MathUtil.IsFinite(t0) || !MathUtil.IsFinite(t1))
                return false;
            if (t0 >= lo0 && t0 <= hi0 && t1 >= lo1 && t1 <= hi1) {
                Vector3d p0 = c0 + t0 * d0;
                Vector3d p1 = c1 + t1 * d1;
                double d2 = (p0 - p1).LengthSquared;
                if (d2 < double.PositiveInfinity) {
                    s0 = t0; s1 = t1;
                    sqrDist = d2;
                    return true;
                }
                return false;
            }

            sqrDist = double.PositiveInfinity;
            if (!double.IsInfinity(lo0)) Candidate3D(c0, d0, lo0, c1, d1, lo1, hi1, false, ref s0, ref s1, ref sqrDist);
            if (!double.IsInfinity(hi0)) Candidate3D(c0, d0, hi0, c1, d1, lo1, hi1, false, ref s0, ref s1, ref sqrDist);
            if (!double.IsInfinity(lo1)) Candidate3D(c1, d1, lo1, c0, d0, lo0, hi0, true, ref s0, ref s1, ref sqrDist);
            if (!double.IsInfinity(hi1)) Candidate3D(c1, d1, hi1, c0, d0, lo0, hi0, true, ref s0, ref s1, ref sqrDist);
            return sqrDist < double.PositiveInfinity;
        }

        /// <summary>
        /// When the expanded quadratic form cancels (one of <c>c, s0^2, s1^2 &gt; CancelFactor * sqrDist</c>, the size of its terms),
        /// recomputes squared distance directly as <c>|p0 - p1|^2</c> while keeping the parameters.
        /// Returns false (leaving the caller's result unchanged) when there is no cancellation or on overflow / NaN.
        /// </summary>
        internal static bool TryRecomputeCancelled3D(double c, double sqrDist,
                                                     Vector3d c0, Vector3d d0, double s0,
                                                     Vector3d c1, Vector3d d1, double s1,
                                                     out double directSqrDist)
        {
            if (Math.Max(c, Math.Max(s0 * s0, s1 * s1)) > CancelFactor * sqrDist) {
                Vector3d p0 = c0 + s0 * d0;
                Vector3d p1 = c1 + s1 * d1;
                double d2 = (p0 - p1).LengthSquared;
                if (d2 < double.PositiveInfinity) {
                    directSqrDist = d2;
                    return true;
                }
            }
            directSqrDist = sqrDist;
            return false;
        }

        static Vector3d Cross(Vector3d a, Vector3d b)
        {
            return new Vector3d(DiffProd(a.y, b.z, a.z, b.y), DiffProd(a.z, b.x, a.x, b.z), DiffProd(a.x, b.y, a.y, b.x));
        }

        // a * b - c * d to about one rounding of the result (Dekker's product, no FMA: netstandard2.0)
        internal static double DiffProd(double a, double b, double c, double d)
        {
            double p = a * b, pe = ProdError(a, b, p);
            double q = c * d, qe = ProdError(c, d, q);
            return (p - q) + (pe - qe);
        }

        const double Splitter = 134217729.0; // 2^27 + 1

        static double ProdError(double a, double b, double product)
        {
            double t = Splitter * a, ahi = t - (t - a), alo = a - ahi;
            double u = Splitter * b, bhi = u - (u - b), blo = b - bhi;
            return alo * blo - (product - ahi * bhi - alo * bhi - ahi * blo);
        }

        // the endpoint (e) of object a against object b: the parameter on b is the clamped projection of the endpoint.
        static void Candidate2D(Vector2d ca, Vector2d da, double e, Vector2d cb, Vector2d db, double lob, double hib,
                                bool aIsSecond, ref double s0, ref double s1, ref double best)
        {
            Vector2d w = (ca - cb) + e * da;
            double t = db.Dot(w);
            if (t < lob) t = lob; else if (t > hib) t = hib;
            double d2 = (w - t * db).LengthSquared;
            if (d2 < best) {
                best = d2;
                if (aIsSecond) { s1 = e; s0 = t; } else { s0 = e; s1 = t; }
            }
        }

        // 3D boundary candidate: projects (ca - cb) + e * da onto db, clamps t to [lob, hib], and evaluates |pa - pb|^2.
        static void Candidate3D(Vector3d ca, Vector3d da, double e, Vector3d cb, Vector3d db, double lob, double hib,
                                bool aIsSecond, ref double s0, ref double s1, ref double best)
        {
            double t = db.Dot((ca - cb) + e * da);
            if (t < lob) t = lob; else if (t > hib) t = hib;
            Vector3d pa = ca + e * da;
            Vector3d pb = cb + t * db;
            double d2 = (pa - pb).LengthSquared;
            if (d2 < best) {
                best = d2;
                if (aIsSecond) { s1 = e; s0 = t; } else { s0 = e; s1 = t; }
            }
        }
    }
}
