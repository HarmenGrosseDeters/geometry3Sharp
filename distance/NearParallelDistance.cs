using System;

namespace g3
{
    /// <summary>
    /// Distance between two lines, rays or segments (given as an origin, a unit direction and a parameter
    /// interval) whose directions are nearly, but not exactly, parallel. The WildMagic distance classes
    /// (<see cref="DistSegment2Segment2"/>, <see cref="DistLine2Line2"/>, <see cref="DistRay3Segment3"/>,
    /// <see cref="DistLine3Ray3"/>, <see cref="DistRay3Ray3"/>) switch to a parallel formula once
    /// <c>1 - (d0.d1)^2</c> is below <see cref="MathUtil.ZeroTolerance"/> (an angle of about 1e-4): objects that cross
    /// at such an angle then get the distance from one end. This routine measures the crossing from the cross
    /// product of the directions (no cancellation), and the clamped case from the endpoints, with the distance
    /// computed from the two closest points, not from the expanded quadratic form (which cancels when the
    /// objects are far from their origins).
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
        /// the old branch is off by at most the length times the angle, below 1e-8 of the size.
        /// </summary>
        internal const double MinSinSquared = 1e-16;

        /// <summary>
        /// Distance of two objects with nearly parallel unit directions. Returns false (outputs undefined) when the
        /// directions are parallel to within <see cref="MinSinSquared"/>; the caller then uses its parallel formula.
        /// An object is c + t d with t in [lo, hi] (infinite bounds allowed). <paramref name="crossingIsZero"/>: the
        /// objects are in a plane (2D), so an unconstrained minimum inside the parameter box is a crossing of distance 0.
        /// </summary>
        internal static bool TryFind(Vector3d c0, Vector3d d0, double lo0, double hi0,
                                     Vector3d c1, Vector3d d1, double lo1, double hi1,
                                     bool crossingIsZero,
                                     out double s0, out double s1, out double sqrDist)
        {
            s0 = s1 = sqrDist = 0;
            // the cross product of nearly parallel unit vectors cancels (its components are about 1e-5 to 1e-12 and the
            // products 1): compensated differences of products keep its relative accuracy
            Vector3d n = Cross(d0, d1);
            double n2 = n.LengthSquared;
            if (!(n2 >= MinSinSquared))
                return false;

            Vector3d w = c1 - c0;
            // the same for w x d: its components are about |w|, the crossing parameters (w x d).n / n2 are small
            double t0 = Cross(w, d1).Dot(n) / n2;
            double t1 = Cross(w, d0).Dot(n) / n2;
            if (t0 >= lo0 && t0 <= hi0 && t1 >= lo1 && t1 <= hi1) {
                s0 = t0; s1 = t1;
                // the distance of the two lines is the offset along the common normal, w.n / |n|
                double wn = w.Dot(n);
                sqrDist = crossingIsZero ? 0.0 : wn * wn / n2;
                return true;
            }

            sqrDist = double.PositiveInfinity;
            if (!double.IsInfinity(lo0)) Candidate(c0, d0, lo0, c1, d1, lo1, hi1, false, ref s0, ref s1, ref sqrDist);
            if (!double.IsInfinity(hi0)) Candidate(c0, d0, hi0, c1, d1, lo1, hi1, false, ref s0, ref s1, ref sqrDist);
            if (!double.IsInfinity(lo1)) Candidate(c1, d1, lo1, c0, d0, lo0, hi0, true, ref s0, ref s1, ref sqrDist);
            if (!double.IsInfinity(hi1)) Candidate(c1, d1, hi1, c0, d0, lo0, hi0, true, ref s0, ref s1, ref sqrDist);
            // no finite candidate (NaN or overflowing input): leave the case to the caller's old branch
            return sqrDist < double.PositiveInfinity;
        }

        static Vector3d Cross(Vector3d a, Vector3d b)
        {
            return new Vector3d(DiffProd(a.y, b.z, a.z, b.y), DiffProd(a.z, b.x, a.x, b.z), DiffProd(a.x, b.y, a.y, b.x));
        }

        // a * b - c * d to about one rounding of the result (Dekker's product, no FMA: netstandard2.0)
        static double DiffProd(double a, double b, double c, double d)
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
        static void Candidate(Vector3d ca, Vector3d da, double e, Vector3d cb, Vector3d db, double lob, double hib,
                              bool aIsSecond, ref double s0, ref double s1, ref double best)
        {
            Vector3d p = ca + e * da;
            double t = db.Dot(p - cb);
            if (t < lob) t = lob; else if (t > hib) t = hib;
            double d2 = (p - (cb + t * db)).LengthSquared;
            if (d2 < best) {
                best = d2;
                if (aIsSecond) { s1 = e; s0 = t; } else { s0 = e; s1 = t; }
            }
        }
    }
}
