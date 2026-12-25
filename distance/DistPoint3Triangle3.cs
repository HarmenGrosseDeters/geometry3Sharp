using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Text;

namespace g3
{
    // ported from WildMagic 5 
    // https://www.geometrictools.com/Downloads/Downloads.html

    public class DistPoint3Triangle3
    {
        Vector3d point;
        public Vector3d Point
        {
            get { return point; }
            set { point = value; DistanceSquared = -1.0; }
        }

        Triangle3d triangle;
        public Triangle3d Triangle
        {
            get { return triangle; }
            set { triangle = value; DistanceSquared = -1.0; }
        }

        public double DistanceSquared = -1.0;

        public Vector3d TriangleClosest;
        public Vector3d TriangleBaryCoords;


        public DistPoint3Triangle3(Vector3d PointIn, Triangle3d TriangleIn )
        {
            point = PointIn; triangle = TriangleIn;
        }

        public DistPoint3Triangle3 Compute()
        {
            GetSquared();
            return this;
        }

        public double Get()
        {
            return Math.Sqrt(GetSquared());
        }


        public double GetSquared()
        {
            if (DistanceSquared >= 0)
                return DistanceSquared;

            DistanceSquared = DistanceSqr(ref point, ref triangle, out TriangleClosest, out TriangleBaryCoords);
            return DistanceSquared;
        }


        // For a triangle whose angle at V0 is too small, or too near to 180 degrees, for DistanceSqrRegular (or that has no area).
        // A needle has a wide angle at another corner: the same algorithm from there. A flat triangle with its obtuse corner in the middle
        // has none: the longest edge u and the height h on it are orthogonal, so nothing cancels there as in the determinant of the normal
        // equations. Every candidate is a point of the triangle, and for a triangle without area u is all of it.
        static double thin_distance_sqr(ref Vector3d point, ref Triangle3d tri, out Vector3d closestPoint, out Vector3d baryCoords)
        {
            double l0 = (tri.V1 - tri.V0).LengthSquared, l1 = (tri.V2 - tri.V1).LengthSquared, l2 = (tri.V0 - tri.V2).LengthSquared;
            // base0 -> base1 is the longest edge
            int base0 = (l0 >= l1 && l0 >= l2) ? 0 : (l1 >= l2) ? 1 : 2;
            int base1 = (base0 == 2) ? 0 : base0 + 1, apex = (base1 == 2) ? 0 : base1 + 1;
            Vector3d o = tri[base0], p1 = tri[base1], p2 = tri[apex];
            baryCoords = Vector3d.Zero;

            // (from the wide corner, unless its shorter edge is lost in the rounding of the longest one: then the triangle is that edge,
            // and the edges below give the distance without the rounding of two coordinates)
            if (apex != 0 && Math.Min(l0, Math.Min(l1, l2)) > 1e-32 * Math.Max(l0, Math.Max(l1, l2))) {
                double regular = DistanceSqrRegular(ref p2, ref o, ref p1, ref point, out double s, out double t, out closestPoint);
                if (regular != NotRegular) {
                    baryCoords[apex] = 1 - s - t; baryCoords[base0] = s; baryCoords[base1] = t;
                    return regular;
                }
            }

            double uu = (base0 == 0) ? l0 : (base0 == 1) ? l1 : l2;
            Vector3d u = p1 - o, w = p2 - o, r = o - point;
            double f = w.Dot(ref u) / uu;
            Vector3d h = w - f * u;
            h -= (h.Dot(ref u) / uu) * u;       // (orthogonal to the last bits, however small it is)
            double y = -r.Dot(ref h) / h.LengthSquared;
            double best = double.MaxValue;
            if (y > 0) {                        // (false for NaN: no area)
                double x = -r.Dot(ref u) / uu - y * f;
                if (x > 0 && x + y < 1) {       // inside
                    double d = (r + x * u + y * w).LengthSquared;
                    if (d < best) {
                        closestPoint = o + x * u + y * w;
                        baryCoords[base0] = 1 - x - y; baryCoords[base1] = x; baryCoords[apex] = y;
                        return d;
                    }
                }
                closestPoint = tri.V0;
                int from = 0, to = 0;
                double at = 0;
                nearest_on_edge(ref point, ref o, ref p2, base0, apex, ref best, ref closestPoint, ref from, ref to, ref at);
                nearest_on_edge(ref point, ref p2, ref p1, apex, base1, ref best, ref closestPoint, ref from, ref to, ref at);
                baryCoords[from] = 1 - at;
                if (from != to) baryCoords[to] = at;
            } else {
                // (both angles at the longest edge are acute, so nothing else is nearer from this side of it)
                closestPoint = tri.V0;
                int from = 0, to = 0;
                double at = 0;
                nearest_on_edge(ref point, ref o, ref p1, base0, base1, ref best, ref closestPoint, ref from, ref to, ref at);
                baryCoords[from] = 1 - at;
                if (from != to) baryCoords[to] = at;
            }
            return best;
        }

        // the point a + at (b - a) of the edge from corner ia to corner ib that is nearest to the point, if it is nearer than best
        static void nearest_on_edge(ref Vector3d point, ref Vector3d a, ref Vector3d b, int ia, int ib,
                                    ref double best, ref Vector3d closestPoint, ref int from, ref int to, ref double at)
        {
            Vector3d ab = b - a, ap = a - point;
            double l2 = ab.LengthSquared;
            double t = (l2 > 0) ? MathUtil.Clamp(-ap.Dot(ref ab) / l2, 0, 1) : 0;
            double d = (t == 1) ? b.DistanceSquared(point) : (ap + t * ab).LengthSquared;
            if (d < best) {
                best = d; closestPoint = (t == 1) ? b : a + t * ab;
                from = ia; to = ib; at = t;
            }
        }

        // Range: squared edge lengths (and squared distances) must be representable, so edges and distances below about 1e150 (the
        // result may be +Infinity or double.MaxValue beyond, and noise of the algorithm is scaled up with the triangle).
        // The products a00, a11 and det of DistanceSqrRegular must be normal doubles with a finite reciprocal: for edges shorter than
        // about 1e-68 or longer than about 1e75 (or a very short edge beside a long one) they under- or overflow, and the division by a
        // subnormal det gave NaN. Outside this range the triangle is scaled by a power of two (exact) first.
        internal const double SafeProductMin = 1e-135, SafeProductMax = 1e150;

        /// <summary> the products of the algorithm are in the range where it is accurate (see SafeProductMin) </summary>
        internal static bool ProductsAreSafe(double a00, double a11)
        {
            return a00 >= SafeProductMin && a00 <= SafeProductMax && a11 >= SafeProductMin && a11 <= SafeProductMax;
        }

        public static double DistanceSqr(ref Vector3d point, ref Triangle3d triangle, out Vector3d closestPoint, out Vector3d baryCoords )
        {
            double regular = DistanceSqrRegular(ref triangle.V0, ref triangle.V1, ref triangle.V2, ref point, out double s, out double t, out closestPoint);
            if (regular != NotRegular) {
                baryCoords = new Vector3d(1 - s - t, s, t);
                return regular;
            }
            return DistanceSqrNotRegular(ref point, ref triangle, out closestPoint, out baryCoords);
        }

        /// <summary> DistanceSqr of a triangle for which DistanceSqrRegular has no result </summary>
        internal static double DistanceSqrNotRegular(ref Vector3d point, ref Triangle3d triangle, out Vector3d closestPoint, out Vector3d baryCoords)
        {
            Vector3d e0 = triangle.V1 - triangle.V0, e1 = triangle.V2 - triangle.V0;
            if (!ProductsAreSafe(e0.LengthSquared, e1.LengthSquared)) {
                double m0 = Math.Max(Math.Abs(e0.x), Math.Max(Math.Abs(e0.y), Math.Abs(e0.z)));
                double m1 = Math.Max(Math.Abs(e1.x), Math.Max(Math.Abs(e1.y), Math.Abs(e1.z)));
                double big = Math.Max(m0, m1), small = Math.Min(m0, m1);
                // the range limits of the scaling (edges beyond 2^+-1000, or none): the nearest of the three edges, unscaled; squared
                // edge lengths and distances do not exist as doubles there, the result may be double.MaxValue
                if (!(big > 9.332636185032189e-302) || !(big < 1.0715086071862673e+301))
                    return thin_distance_sqr(ref point, ref triangle, out closestPoint, out baryCoords);
                // relative to V0 (the vertices themselves may be huge beside the edges), scaled so that the longest edge is about 1
                int e = ExponentOf(big);
                double down = PowerOfTwo(-e), up = PowerOfTwo(e);
                var scaled = new Triangle3d(Vector3d.Zero, e0 * down, e1 * down);
                Vector3d p = (point - triangle.V0) * down;
                double d2; Vector3d cp;
                if (!(small > 1e-60 * big)) {
                    // an edge 1e60 times shorter than the other (or none): a segment to the precision of a double
                    d2 = thin_distance_sqr(ref p, ref scaled, out cp, out baryCoords);
                } else {
                    d2 = DistanceSqr(ref p, ref scaled, out cp, out baryCoords);
                    // a point so far (more than about 1e154 edge lengths) that a square overflows: the three edges are as good as the
                    // triangle there (the triangle is a point to the precision of a double)
                    if (!(d2 < double.MaxValue))
                        d2 = thin_distance_sqr(ref p, ref scaled, out cp, out baryCoords);
                }
                // (the scaled square of a point that far overflows in the nearest-edge answer too: unscaled, the square of the distance is a double)
                if (!(d2 < double.MaxValue))
                    return thin_distance_sqr(ref point, ref triangle, out closestPoint, out baryCoords);
                closestPoint = triangle.V0 + cp * up;
                return d2 * up * up;
            }
            return thin_distance_sqr(ref point, ref triangle, out closestPoint, out baryCoords);
        }

        // the exponent e of a normal positive double m = 1.f * 2^e
        static int ExponentOf(double m) { return (int)((BitConverter.DoubleToInt64Bits(m) >> 52) & 0x7FF) - 1023; }
        // 2^e for e in [-1022, 1023], exactly
        static double PowerOfTwo(int e) { return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52); }

        // DistanceSqrRegular does not apply (no squared distance: they are not negative)
        internal const double NotRegular = -1;
        // sin^2 of the smallest angle at V0 for which it does (an angle of 1.8 degrees): the normal equations lose the square of 1/sin
        const double RegularMinSinSqr = 1e-3;

        /// <summary>
        /// Squared distance and the closest point V0 + s (V1 - V0) + t (V2 - V0), for a triangle that is neither thin at V0 nor outside of the
        /// range above; NotRegular otherwise (then DistanceSqr has the result). The squared distance is that of the
        /// difference to the closest point: upstream's quadratic form in s and t has terms of the size of the triangle and the distance that
        /// cancel, so a distance below about 1e-8 of the size read as 0.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static double DistanceSqrRegular(ref Vector3d V0, ref Vector3d V1, ref Vector3d V2, ref Vector3d point, out double s, out double t, out Vector3d closest)
        {
            Vector3d diff = V0 - point;
            Vector3d edge0 = V1 - V0;
            Vector3d edge1 = V2 - V0;
            double a00 = edge0.LengthSquared;
            double a01 = edge0.Dot(ref edge1);
            double a11 = edge1.LengthSquared;
            double det = Math.Abs(a00 * a11 - a01 * a01);
            if (!(det > RegularMinSinSqr * a00 * a11) || !ProductsAreSafe(a00, a11)) {
                s = t = 0;
                closest = V0;
                return NotRegular;
            }
            double b0 = diff.Dot(ref edge0);
            double b1 = diff.Dot(ref edge1);
            s = a01 * b1 - a11 * b0;
            t = a01 * b0 - a00 * b1;

            if (s + t <= det) {
                if (s < 0) {
                    if (t < 0 && b0 < 0) {          // region 4, nearest to edge0
                        t = 0;
                        s = (-b0 >= a00) ? 1 : -b0 / a00;
                    } else {                        // regions 3 and 4
                        s = 0;
                        t = (b1 >= 0) ? 0 : (-b1 >= a11) ? 1 : -b1 / a11;
                    }
                } else if (t < 0) {                 // region 5
                    t = 0;
                    s = (b0 >= 0) ? 0 : (-b0 >= a00) ? 1 : -b0 / a00;
                } else {                            // region 0, inside
                    double invDet = 1 / det;
                    s *= invDet;
                    t *= invDet;
                }
            } else {
                // along the edge V1 V2
                double numer = a11 + b1 - (a01 + b0), denom = a00 - 2 * a01 + a11;
                if (s < 0) {                        // region 2
                    if (numer > 0) {
                        s = (numer >= denom) ? 1 : numer / denom;
                        t = 1 - s;
                    } else {
                        s = 0;
                        t = (a11 + b1 <= 0) ? 1 : (b1 >= 0) ? 0 : -b1 / a11;
                    }
                } else if (t < 0) {                 // region 6
                    numer = (a00 + b0) - (a01 + b1);
                    if (numer > 0) {
                        t = (numer >= denom) ? 1 : numer / denom;
                        s = 1 - t;
                    } else {
                        t = 0;
                        s = (a00 + b0 <= 0) ? 1 : (b0 >= 0) ? 0 : -b0 / a00;
                    }
                } else {                            // region 1
                    numer = a11 + b1 - a01 - b0;    // (rounded as upstream does, here and in the sum of closest: the same points as before)
                    s = (numer <= 0) ? 0 : (numer >= denom) ? 1 : numer / denom;
                    t = 1 - s;
                }
            }

            // (the corners themselves, so that all triangles of a corner have the same distance to it)
            if (s == 1 && t == 0) { closest = V1; return V1.DistanceSquared(point); }
            if (t == 1 && s == 0) { closest = V2; return V2.DistanceSquared(point); }
            Vector3d along0 = s * edge0, along1 = t * edge1;
            closest = V0 + along0 + along1;
            return (diff + (along0 + along1)).LengthSquared;
        }
    }
}
