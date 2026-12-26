// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;

namespace gs
{
    public partial class MeshOffset
    {
        /// <summary> (tests) false: the band certificate bounds a piece of the surface from its centre alone, as before #3894 (slower, and never tighter by itself) </summary>
        [ThreadStatic] internal static bool CentreBoundsOnlyForTests;

        /// <summary>
        /// The error of a flat piece S of the surface (a sub-triangle) as a whole. triangle_deviation's own bound is the error at the centre plus the radius of S: it holds
        /// only for a radius below the tolerance, also where S is exactly right, so the work grew with 1 / tolerance^2 (#3894). Here:
        ///  - above: the distance to ONE triangle of the input (the one nearest to the centre) is a convex function, so over S it is largest at a corner of S,
        ///    and the distance to the input is at most that;
        ///  - below: for any direction v, the gap between S and a triangle T along v is a lower bound of their distance (v times S minus v times T, over the corners). It is
        ///    taken along the line from T's nearest point to the centre, then along the directions of Gilbert's steps towards the nearest points of the two (Gilbert, Johnson,
        ///    Keerthi 1988). The smallest one over all triangles that can be that near is a lower bound for the input.
        /// Both are exact where S is parallel to the nearest triangle and lies over it. S has no point on the input where the lower bound is positive, so all of S is on the centre's side.
        /// </summary>
        sealed class PieceBound
        {
            const int MaxSteps = 12;
            readonly DMeshAABBTree3.TreeTraversal traversal;
            readonly Func<double> reach;
            readonly NearbyTriangles.Visitor visitor;
            DMesh3 mesh;
            Vector3d p0, p1, p2, c;
            double mx, my, mz;          // the largest coordinates of S
            double r, low, reachSq, stop, nearSq;
            Triangle3d near;

            public PieceBound()
            {
                reach = () => reachSq;
                visitor = visit;
                traversal = new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (box, depth) => box_lower_sq(box, c) <= reachSq,
                    NextTriangleF = (t) => {
                        var tri = new Triangle3d();
                        mesh.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                        visit(ref tri);
                    }
                };
            }

            // a triangle farther from the centre than low + r is farther than low from all of S
            void set_low(double x)
            {
                low = x;
                double far = x + r;
                reachSq = (x > stop) ? ExactInterval.Up(far * far) * (1 + 1e-14) : -1;       // (-1: too near already, ask nothing more)
            }

            // the reach that is still asked, squared (negative: none)
            double visit(ref Triangle3d tri)
            {
                if (reachSq < 0 || tri_aabb_lower_sq(tri.V0, tri.V1, tri.V2, c) > reachSq) return reachSq;
                Vector3d q, bary;
                double sq = DistPoint3Triangle3.DistanceSqr(ref c, ref tri, out q, out bary);
                if (sq < nearSq) { nearSq = sq; near = tri; }
                double g = gap(ref tri, c - q);
                if (g < low) set_low(g);
                return reachSq;
            }

            // a lower bound of the distance of S and tri: the largest gap along the directions tried, starting with v. It stops at low (more changes nothing)
            double gap(ref Triangle3d tri, Vector3d v)
            {
                double best = 0;
                double x = Math.Max(mx, max_abs(tri.V0.x, tri.V1.x, tri.V2.x)), y = Math.Max(my, max_abs(tri.V0.y, tri.V1.y, tri.V2.y)), z = Math.Max(mz, max_abs(tri.V0.z, tri.V1.z, tri.V2.z));
                Vector3d last = v, before = v;
                for (int step = 0; step < MaxSteps; ++step) {
                    double lengthSq = v.LengthSquared;
                    if (!(lengthSq > NormalSqLo && lengthSq < NormalSqHi)) break;
                    double length = Math.Sqrt(lengthSq);
                    if (!(length > best)) break;            // (v is the difference of a point of S and one of tri, up to rounding)
                    double a0 = v.Dot(p0), a1 = v.Dot(p1), a2 = v.Dot(p2), b0 = v.Dot(tri.V0), b1 = v.Dot(tri.V1), b2 = v.Dot(tri.V2);
                    double lo = Math.Min(a0, Math.Min(a1, a2)), hi = Math.Max(b0, Math.Max(b1, b2));
                    // the two products are off by less than 3.5 units of 2^-53 of the sum of the sizes of their terms each, the difference by one more
                    double g = (lo - hi) - 2e-15 * (Math.Abs(v.x) * x + Math.Abs(v.y) * y + Math.Abs(v.z) * z);
                    if (g > NormalSqLo && g < NormalSqHi) best = Math.Max(best, g / length * (1.0 - 1e-15));
                    if (best >= low || length - best < 1e-4 * length) break;
                    Vector3d s = (lo == a0 ? p0 : lo == a1 ? p1 : p2) - (hi == b0 ? tri.V0 : hi == b1 ? tri.V1 : tri.V2);
                    Vector3d next = nearest_of_segment(v, s);
                    if (step > 0) nearest_of_triangle(v, s, last, ref next);
                    if (step > 1) { nearest_of_triangle(v, s, before, ref next); nearest_of_triangle(s, last, before, ref next); }
                    before = last; last = s; v = next;
                }
                return best;
            }

            static double max_abs(double a, double b, double c) { return Math.Max(Math.Abs(a), Math.Max(Math.Abs(b), Math.Abs(c))); }

            // the point nearest to the origin (any answer gives a valid direction)
            static Vector3d nearest_of_segment(Vector3d p, Vector3d q)
            {
                Vector3d e = q - p;
                double l = e.LengthSquared;
                return (l > 0) ? p + MathUtil.Clamp(-p.Dot(e) / l, 0, 1) * e : p;
            }

            static void nearest_of_triangle(Vector3d a, Vector3d b, Vector3d c, ref Vector3d best)
            {
                Vector3d x = nearest_of_segment(a, c), y = nearest_of_segment(b, c);
                if (x.LengthSquared < best.LengthSquared) best = x;
                if (y.LengthSquared < best.LengthSquared) best = y;
                Vector3d n = (b - a).Cross(c - a);
                double l = n.LengthSquared;
                if (!(l > 0)) return;
                x = (a.Dot(n) / l) * n;
                if (x.LengthSquared < best.LengthSquared && (b - a).Cross(x - a).Dot(n) >= 0 && (c - b).Cross(x - b).Dot(n) >= 0 && (a - c).Cross(x - c).Dot(n) >= 0) best = x;
            }

            /// <summary>
            /// a bound of |sd - d| over S with the corners p0, p1, p2, each off its exact place by at most off; every point of S is within r of c. centreHi: an upper bound of
            /// the distance of c from the input, sign: the proven side of c (1 outside, -1 inside). Infinity: none below tol found
            /// </summary>
            public double Deviation(DMesh3 mesh, DMeshAABBTree3 tree, NearbyTriangles nearby, Vector3d p0, Vector3d p1, Vector3d p2, double off, Vector3d c, double r,
                double centreHi, int sign, double d, double tol)
            {
                double target = sign * d;           // what the distance should be
                if (!(target > 0) || !(centreHi < double.PositiveInfinity) || !(r < double.PositiveInfinity)) return double.PositiveInfinity;
                this.mesh = mesh; this.p0 = p0; this.p1 = p1; this.p2 = p2; this.c = c; this.r = r;
                mx = max_abs(p0.x, p1.x, p2.x); my = max_abs(p0.y, p1.y, p2.y); mz = max_abs(p0.z, p1.z, p2.z);
                stop = Math.Max(0, target - tol);
                nearSq = double.PositiveInfinity;
                set_low(centreHi);
                if (nearby == null || !nearby.TryVisit(c, reachSq, visitor)) {
                    if (tree.HasDirectionBounds) tree.DoTraversalNear(traversal, c, reach);
                    else tree.DoTraversal(traversal);
                }
                if (reachSq < 0 || !(nearSq < double.PositiveInfinity)) return double.PositiveInfinity;
                double high = Math.Max(upper(p0), Math.Max(upper(p1), upper(p2)));
                ExactInterval O = ExactInterval.Of(off), T = ExactInterval.Of(target), L = ExactInterval.Of(low) - O;
                if (!(L.Lo > 0)) return double.PositiveInfinity;
                double dev = Math.Max((ExactInterval.Of(high) + O - T).Hi, (T - L).Hi);
                return double.IsNaN(dev) ? double.PositiveInfinity : dev;
            }

            // an upper bound of the distance from p to the triangle nearest to the centre
            double upper(Vector3d p)
            {
                Vector3d q, bary;
                DistPoint3Triangle3.DistanceSqr(ref p, ref near, out q, out bary);
                return CertifiedTriangleBounds.PointTriangleUpper(p, near.V0, near.V1, near.V2, bary.y, bary.z);
            }
        }
    }
}
