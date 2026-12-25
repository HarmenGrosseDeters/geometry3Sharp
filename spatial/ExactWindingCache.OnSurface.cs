// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact winding cache: queries on the surface or its boundary
namespace g3
{
    internal partial class ExactWindingCache
    {
        [MethodImpl(MethodImplOptions.NoInlining)]
        static void add_pending_on_boundary(int triIndex)
        {
            if (pendingOnBoundary == null)
                pendingOnBoundary = new List<int>();
            pendingOnBoundary.Add(triIndex);
        }

        /// <summary>
        /// Where p lies relative to the closed triangle (a, b, c), by exact predicates: 0 = not on it (or the triangle has no
        /// area), 1 = on an edge or at a vertex, 2 = strictly inside. For 2, half is w_T(p_eps): p_eps lies infinitesimally on
        /// one side of the plane, so T subtends an exact hemisphere (+0.5 on the -N side, -0.5 on the +N side).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int tri_on_surface_class(double px, double py, double pz, Vector3d a, Vector3d b, Vector3d c, out double half)
        {
            half = 0.0;
            if (px < a.x && px < b.x && px < c.x) return 0;
            if (px > a.x && px > b.x && px > c.x) return 0;
            if (py < a.y && py < b.y && py < c.y) return 0;
            if (py > a.y && py > b.y && py > c.y) return 0;
            if (pz < a.z && pz < b.z && pz < c.z) return 0;
            if (pz > a.z && pz > b.z && pz > c.z) return 0;
            return tri_on_surface_class_in_box(px, py, pz, a, b, c, out half);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static int tri_on_surface_class_in_box(double px, double py, double pz, Vector3d a, Vector3d b, Vector3d c, out double half)
        {
            half = 0.0;
            Vector3d p = new Vector3d(px, py, pz);
            if (ExactPredicates.Orient3d(a, b, c, p) != 0)
                return 0;

            int ny = ExactPredicates.Orient2d(new Vector2d(a.z, a.x), new Vector2d(b.z, b.x), new Vector2d(c.z, c.x));
            int nz = ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y));
            int nx = ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z));

            int cls;
            if (nx != 0)
                cls = classify_point_in_tri_2d(py, pz, a.y, a.z, b.y, b.z, c.y, c.z, nx);
            else if (ny != 0)
                cls = classify_point_in_tri_2d(pz, px, a.z, a.x, b.z, b.x, c.z, c.x, ny);
            else if (nz != 0)
                cls = classify_point_in_tri_2d(px, py, a.x, a.y, b.x, b.y, c.x, c.y, nz);
            else
                return 0; // degenerate collinear triangle

            if (cls == 2) {
                int side = ny != 0 ? ny : (nz != 0 ? nz : nx);
                half = side < 0 ? 0.5 : -0.5;
            }
            return cls;
        }

        // w_T(p_eps) for p on an edge or at a vertex of T: the crossing of T and its three edge angles (each within the bound
        // of boundary_edge_angle_x; the limits at a vertex and on the open edge are defined exactly and evaluated within that bound).
        static double tri_on_boundary_value(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            int s = line_crossing_x(p.y, p.z, a, b, c);
            int chiT = (s != 0 && is_ahead_x(p.x, p.y, p.z, a, b, c, s)) ? s : 0;
            double bsum = boundary_edge_angle_x(p, a, b)
                        + boundary_edge_angle_x(p, b, c)
                        + boundary_edge_angle_x(p, c, a);
            return (double)chiT + bsum / MathUtil.TwoPI;
        }

        /// <summary>
        /// (tests) the elementary steps resolve_pending_on_boundary has taken on this cache: comparisons of the sorts, one per triangle for the
        /// rotation, the plane key, the sector and the cover count, one per triangle that takes the rounded sum. A count, not a time: the growth
        /// with the number of triangles through p (O(n log n) now) does not depend on the load of the machine.
        /// </summary>
        internal long OnBoundarySteps;
        void steps(long n) { System.Threading.Interlocked.Add(ref OnBoundarySteps, n); }

        /// <summary>
        /// The sum of w_T(p_eps) over the collected triangles (p on an edge or at a vertex of each), and clears the list.
        /// The triangles are grouped by plane. Around p each triangle covers a sector of its plane (a half plane for p on an
        /// edge, the corner's wedge at a vertex). Where the sectors of a group cover every direction the same number m of times,
        /// counted with the orientation of the triangles (an edge or a vertex inside a flat face: m = 1), the group's sum is
        /// exactly m times the hemisphere value +-0.5 of the plane: seen from p_eps the group is, up to parts that vanish in
        /// the limit, m copies of the whole plane. This is decided exactly (the exact direction of the normal for the planes, Orient2d
        /// in the projection along the plane's axis for the rays), so the value on a flat face is the same exact n + 0.5 on its
        /// inner edges and vertices as inside its triangles. Every other group (a crease, a corner, an open edge) takes the
        /// rounded sum of tri_on_boundary_value.
        /// Every triangle is taken with its corners rotated to start at its smallest vertex (by x, then y, then z), the triangles
        /// in the order of their rotated corners, and the groups by the exact direction of their normal (all of them contain p,
        /// so parallel normals mean one plane): the value does not depend on the order of the triangles or of their corners,
        /// bit for bit, and the work is O(n log n) for n triangles through p (a cone apex: n planes of one triangle each).
        /// </summary>
        [MethodImpl(MethodImplOptions.NoInlining)]
        double resolve_pending_on_boundary(double px, double py, double pz, List<int> pending)
        {
            Vector3d p = new Vector3d(px, py, pz);
            int n = pending.Count;
            var rot = new FlatTri[n];
            var order = new int[n];
            for (int j = 0; j < n; ++j) {
                rot[j] = rotated_to_smallest(tris[pending[j]]);
                order[j] = j;
            }
            Array.Sort(order, (u, v) => { steps(1); return compare_rotated(rot[u], rot[v]); });
            steps(n);

            // groups by plane, in the order of their first triangle
            var groupOf = new Dictionary<string, int>(StringComparer.Ordinal);
            var groups = new List<List<int>>();
            foreach (int j in order) {
                string key = plane_key(rot[j]);
                if (!groupOf.TryGetValue(key, out int g)) {
                    g = groups.Count;
                    groupOf[key] = g;
                    groups.Add(new List<int>());
                }
                groups[g].Add(j);
            }

            double rounded = 0.0, exactPart = 0.0;
            foreach (List<int> g in groups) {
                double exact;
                if (g.Count >= 2 && flat_group_value_of(p, rot, g, out exact)) {
                    exactPart += exact;   // a multiple of 0.5 of small size: exact
                } else {
                    foreach (int j in g) {
                        steps(1);
                        rounded += tri_on_boundary_value(p, rot[j].A, rot[j].B, rot[j].C);
                    }
                }
            }
            pending.Clear();
            return rounded + exactPart;
        }

        // the triangle with its corners rotated (orientation kept) to start at its smallest corner by x, then y, then z
        static FlatTri rotated_to_smallest(FlatTri t)
        {
            int k = 0;
            if (compare_point(t.B, t.A) < 0) k = 1;
            if (compare_point(t.C, k == 0 ? t.A : t.B) < 0) k = 2;
            if (k == 0) return t;
            FlatTri r = t;
            if (k == 1) { r.A = t.B; r.B = t.C; r.C = t.A; } else { r.A = t.C; r.B = t.A; r.C = t.B; }
            return r;
        }

        static int compare_point(Vector3d u, Vector3d v)
        {
            int c = u.x.CompareTo(v.x); if (c != 0) return c;
            c = u.y.CompareTo(v.y); if (c != 0) return c;
            return u.z.CompareTo(v.z);
        }

        static int compare_rotated(FlatTri u, FlatTri v)
        {
            int c = compare_point(u.A, v.A); if (c != 0) return c;
            c = compare_point(u.B, v.B); if (c != 0) return c;
            return compare_point(u.C, v.C);
        }

        // The exact direction of the normal of the triangle, as a key: the cross product of the exact edge vectors (integers on
        // a common grid), divided by the gcd of its components, with the first nonzero component positive. Two triangles that
        // contain p lie in one plane iff their keys are equal.
        static string plane_key(FlatTri t)
        {
            ExactDyadic[] d = {
                ExactDyadic.Of(t.B.x) - ExactDyadic.Of(t.A.x), ExactDyadic.Of(t.B.y) - ExactDyadic.Of(t.A.y), ExactDyadic.Of(t.B.z) - ExactDyadic.Of(t.A.z),
                ExactDyadic.Of(t.C.x) - ExactDyadic.Of(t.A.x), ExactDyadic.Of(t.C.y) - ExactDyadic.Of(t.A.y), ExactDyadic.Of(t.C.z) - ExactDyadic.Of(t.A.z) };
            int e0 = int.MaxValue;
            for (int i = 0; i < d.Length; ++i)
                if (!d[i].M.IsZero && d[i].E < e0) e0 = d[i].E;
            BigInteger[] g = new BigInteger[6];
            for (int i = 0; i < 6; ++i)
                g[i] = d[i].M.IsZero ? BigInteger.Zero : d[i].M << (d[i].E - e0);
            BigInteger nx = g[1] * g[5] - g[2] * g[4], ny = g[2] * g[3] - g[0] * g[5], nz = g[0] * g[4] - g[1] * g[3];
            BigInteger q = BigInteger.GreatestCommonDivisor(BigInteger.GreatestCommonDivisor(nx, ny), nz);
            if (q.IsZero)
                return "0";   // no area: not reached (such a triangle is never collected)
            nx /= q; ny /= q; nz /= q;
            int sign = nx.Sign != 0 ? nx.Sign : (ny.Sign != 0 ? ny.Sign : nz.Sign);
            if (sign < 0) { nx = -nx; ny = -ny; nz = -nz; }
            return nx.ToString() + "," + ny.ToString() + "," + nz.ToString();
        }

        // flat_group_value on the members of one group (indices into rot), in their order
        bool flat_group_value_of(Vector3d p, FlatTri[] rot, List<int> group, out double value)
        {
            var saved = new FlatTri[group.Count];
            var ids = new List<int>(group.Count);
            for (int k = 0; k < group.Count; ++k)
                ids.Add(k);
            for (int k = 0; k < group.Count; ++k)
                saved[k] = rot[group[k]];
            return flat_group_value(p, saved, ids, 0, group.Count, out value);
        }

        // The sector of the triangle (a, b, c) at p (p at a vertex or on an edge, not elsewhere), in the triangle's own
        // counter-clockwise order: from the ray through `from` to the ray through `to`. A half plane for p on an edge.
        static bool sector_at(Vector3d p, Vector3d a, Vector3d b, Vector3d c, int axis, out Vector2d from, out Vector2d to, out bool halfPlane)
        {
            Vector2d P = project(p, axis), A = project(a, axis), B = project(b, axis), C = project(c, axis);
            halfPlane = false;
            if (p.x == a.x && p.y == a.y && p.z == a.z) { from = B; to = C; return true; }
            if (p.x == b.x && p.y == b.y && p.z == b.z) { from = C; to = A; return true; }
            if (p.x == c.x && p.y == c.y && p.z == c.z) { from = A; to = B; return true; }
            halfPlane = true;
            if (ExactPredicates.Orient2d(A, B, P) == 0) { from = B; to = A; return true; }
            if (ExactPredicates.Orient2d(B, C, P) == 0) { from = C; to = B; return true; }
            if (ExactPredicates.Orient2d(C, A, P) == 0) { from = A; to = C; return true; }
            from = to = P;
            return false;
        }

        // the projection along the coordinate axis (0 = x, 1 = y, 2 = z), with the orientation of Orient2d as in nx, ny, nz
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector2d project(Vector3d v, int axis)
        {
            return axis == 0 ? new Vector2d(v.y, v.z) : (axis == 1 ? new Vector2d(v.z, v.x) : new Vector2d(v.x, v.y));
        }

        // The rays from P through U and through V are the same ray (U, V different from P).
        static bool same_ray(Vector2d P, Vector2d U, Vector2d V)
        {
            if (ExactPredicates.Orient2d(P, U, V) != 0)
                return false;
            // collinear: the same side of P iff the differences have the same sign in a coordinate where one is not 0
            int ux = U.x.CompareTo(P.x), uy = U.y.CompareTo(P.y);
            if (ux != 0)
                return Math.Sign(V.x.CompareTo(P.x)) == Math.Sign(ux);
            return Math.Sign(V.y.CompareTo(P.y)) == Math.Sign(uy);
        }

        // The exact order of the rays from P through U and through V by angle (counter-clockwise from the +u axis of the
        // projection, in [0, 2 pi)): negative if U comes first, 0 for the same ray. The half plane of a ray is decided by
        // comparisons (angle in [0, pi): above P, or level with it on the +u side); inside one half plane the order is the sign
        // of Orient2d, and collinear rays of one half plane are the same ray.
        static int compare_rays(Vector2d P, Vector2d U, Vector2d V)
        {
            int hu = (U.y > P.y || (U.y == P.y && U.x > P.x)) ? 0 : 1;
            int hv = (V.y > P.y || (V.y == P.y && V.x > P.x)) ? 0 : 1;
            if (hu != hv)
                return hu - hv;
            int o = ExactPredicates.Orient2d(P, U, V);
            return o > 0 ? -1 : (o < 0 ? 1 : 0);
        }

        // Is the ray through R inside the sector that runs counter-clockwise (in the projection) from the ray through lo to the
        // ray through hi, lo included and hi excluded? The sector is a half plane or smaller.
        static bool ray_in_sector(Vector2d P, Vector2d lo, Vector2d hi, bool halfPlane, Vector2d R)
        {
            if (same_ray(P, lo, R))
                return true;
            if (ExactPredicates.Orient2d(P, lo, R) <= 0)
                return false;
            return halfPlane || ExactPredicates.Orient2d(P, R, hi) > 0;
        }

        // The exact sum of w_T(p_eps) over the coplanar triangles pending[g0 .. g1), if their sectors at p cover every direction
        // the same number of times (see resolve_pending_on_boundary); false otherwise.
        bool flat_group_value(Vector3d p, FlatTri[] tri, List<int> pending, int g0, int g1, out double value)
        {
            value = 0.0;
            FlatTri r = tri[pending[g0]];
            int rny = ExactPredicates.Orient2d(new Vector2d(r.A.z, r.A.x), new Vector2d(r.B.z, r.B.x), new Vector2d(r.C.z, r.C.x));
            int rnz = ExactPredicates.Orient2d(new Vector2d(r.A.x, r.A.y), new Vector2d(r.B.x, r.B.y), new Vector2d(r.C.x, r.C.y));
            int rnx = ExactPredicates.Orient2d(new Vector2d(r.A.y, r.A.z), new Vector2d(r.B.y, r.B.z), new Vector2d(r.C.y, r.C.z));
            // the axis of the perturbation's side (y, then z, then x): its normal component is not 0 for every triangle of the plane
            int axis = rny != 0 ? 1 : (rnz != 0 ? 2 : 0);
            int rs = rny != 0 ? rny : (rnz != 0 ? rnz : rnx);
            Vector2d P = project(p, axis);

            int m = g1 - g0;
            steps(3 * m);      // the sectors, the comparison of the sorted rays and the cover count
            Vector2d[] from = new Vector2d[m], to = new Vector2d[m];
            bool[] half = new bool[m];
            int[] orient = new int[m];   // +1: oriented like the first triangle, -1: the other way
            for (int k = 0; k < m; ++k) {
                FlatTri t = tri[pending[g0 + k]];
                if (!sector_at(p, t.A, t.B, t.C, axis, out from[k], out to[k], out half[k]))
                    return false;
                int ts = ExactPredicates.Orient2d(project(t.A, axis), project(t.B, axis), project(t.C, axis));
                if (ts == 0)
                    return false;
                orient[k] = ts == rs ? 1 : -1;
            }

            // Going around p, the number of covering sectors (each counted with its orientation) changes by +1 at the ray where a
            // triangle's own sector starts and by -1 where it ends, whatever the orientation. It is constant iff the start rays
            // and the end rays are the same rays with the same multiplicities.
            // Both lists are sorted by the exact angle of the ray (compare_rays) and compared entry by entry.
            Vector2d[] starts = (Vector2d[])from.Clone(), ends = (Vector2d[])to.Clone();
            Comparison<Vector2d> byAngle = (u, v) => { steps(1); return compare_rays(P, u, v); };
            Array.Sort(starts, byAngle);
            Array.Sort(ends, byAngle);
            for (int k = 0; k < m; ++k) {
                if (compare_rays(P, starts[k], ends[k]) != 0)
                    return false;
            }

            // the constant: the signed number of sectors that contain the start ray of the first triangle (counter-clockwise in
            // the projection, the lower ray included: a triangle's own order is counter-clockwise there iff its projected
            // orientation is positive)
            int cover = 0;
            Vector2d R = from[0];
            for (int k = 0; k < m; ++k) {
                bool ccw = (orient[k] > 0) == (rs > 0);
                Vector2d lo = ccw ? from[k] : to[k], hi = ccw ? to[k] : from[k];
                if (ray_in_sector(P, lo, hi, half[k], R))
                    cover += orient[k];
            }
            // w of the whole plane oriented like the first triangle at p_eps: +0.5 on the -N side, -0.5 on the +N side
            value = cover * (rs < 0 ? 0.5 : -0.5);
            return true;
        }

        // p inside the bounding box of the triangle and exactly in its plane (every point of the closed triangle is)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool in_plane_within_box(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            if (p.x < a.x && p.x < b.x && p.x < c.x) return false;
            if (p.x > a.x && p.x > b.x && p.x > c.x) return false;
            if (p.y < a.y && p.y < b.y && p.y < c.y) return false;
            if (p.y > a.y && p.y > b.y && p.y > c.y) return false;
            if (p.z < a.z && p.z < b.z && p.z < c.z) return false;
            if (p.z > a.z && p.z > b.z && p.z > c.z) return false;
            return ExactPredicates.Orient3d(a, b, c, p) == 0;
        }

        // Overflow-safe wrapper around MathUtil.TriSolidAngle: halves all four points by exact 0.5 when a
        // coordinate difference would overflow double.MaxValue (e.g. +1e308 - (-1e308)).
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double safe_tri_solid_angle(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            if (!is_finite(a - p) || !is_finite(b - p) || !is_finite(c - p)) {
                a *= 0.5; b *= 0.5; c *= 0.5; p *= 0.5;
            }
            return MathUtil.TriSolidAngle(a, b, c, ref p);
        }

        // Returns 0 = outside, 1 = on boundary (edge or vertex), 2 = strictly interior.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int classify_point_in_tri_2d(double pu, double pv, double au, double av, double bu, double bv, double cu, double cv, int areaSign)
        {
            Vector2d P = new Vector2d(pu, pv), A = new Vector2d(au, av), B = new Vector2d(bu, bv), C = new Vector2d(cu, cv);
            int s0 = ExactPredicates.Orient2d(A, B, P) * areaSign;
            if (s0 < 0) return 0;
            int s1 = ExactPredicates.Orient2d(B, C, P) * areaSign;
            if (s1 < 0) return 0;
            int s2 = ExactPredicates.Orient2d(C, A, P) * areaSign;
            if (s2 < 0) return 0;
            return (s0 > 0 && s1 > 0 && s2 > 0) ? 2 : 1;
        }

        // ---- Exact +x symbolic-perturbation predicates ----
        // Perturbation: p_eps = (p.x + eps3, p.y + eps1, p.z + eps2) with 0 < eps3 << eps2 << eps1.

        /// <summary>
        /// Exact perturbed sign of Orient2d((py + eps1, pz + eps2), (a.y, a.z), (b.y, b.z)).
        /// Strictly antisymmetric: EdgeSignX(py, pz, a, b) == -EdgeSignX(py, pz, b, a).
        /// Returns 0 iff a.y == b.y and a.z == b.z.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int EdgeSignX(double py, double pz, Vector3d a, Vector3d b)
        {
            int s = ExactPredicates.Orient2d(new Vector2d(py, pz), new Vector2d(a.y, a.z), new Vector2d(b.y, b.z));
            if (s != 0)
                return s;
            // Expansion of (a.y - (py + eps1))(b.z - (pz + eps2)) - (a.z - (pz + eps2))(b.y - (py + eps1)):
            //   coeff of eps1 = a.z - b.z
            //   coeff of eps2 = b.y - a.y
            if (a.z != b.z) return a.z > b.z ? 1 : -1;
            if (b.y != a.y) return b.y > a.y ? 1 : -1;
            return 0;
        }

        /// <summary>
        /// Exact signed crossing of the perturbed +x line through (py + eps1, pz + eps2) with triangle (a, b, c):
        /// +1 if it crosses with N.x &gt; 0, -1 if with N.x &lt; 0, 0 if it misses (or N.x == 0).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int line_crossing_x(double py, double pz, Vector3d a, Vector3d b, Vector3d c)
        {
            // Conservative exact reject: if py < minY then py + eps1 < minY; if py > maxY then py + eps1 > maxY.
            if (py < a.y && py < b.y && py < c.y) return 0;
            if (py > a.y && py > b.y && py > c.y) return 0;
            if (pz < a.z && pz < b.z && pz < c.z) return 0;
            if (pz > a.z && pz > b.z && pz > c.z) return 0;

            int s0 = EdgeSignX(py, pz, a, b);
            if (s0 == 0) return 0;
            if (EdgeSignX(py, pz, b, c) != s0) return 0;
            if (EdgeSignX(py, pz, c, a) != s0) return 0;
            return s0;
        }

        /// <summary>
        /// Exact test whether the crossing of the perturbed +x ray from p_eps = (px + eps3, py + eps1, pz + eps2)
        /// with triangle (a, b, c) (already known to have line crossing sign s = sign(N.x) != 0) lies ahead (t &gt; 0).
        /// Ahead iff Orient3d(a, b, c, p_eps) == -s.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool is_ahead_x(double px, double py, double pz, Vector3d a, Vector3d b, Vector3d c, int s)
        {
            // Fast exact half-space rejects before Orient3d:
            if (px < a.x && px < b.x && px < c.x) return true;
            if (px > a.x && px > b.x && px > c.x) return false;

            int so = ExactPredicates.Orient3d(a, b, c, new Vector3d(px, py, pz));
            if (so != 0)
                return so == -s;

            // p lies exactly in the plane of (a, b, c):
            // g(p_eps) = eps1 * N.y + eps2 * N.z + eps3 * N.x.
            int ny = ExactPredicates.Orient2d(new Vector2d(a.z, a.x), new Vector2d(b.z, b.x), new Vector2d(c.z, c.x));
            if (ny != 0) return ny == -s;
            int nz = ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y));
            if (nz != 0) return nz == -s;
            // N.y == 0 and N.z == 0, so sign(g(p_eps)) = sign(eps3 * N.x) = s != -s (behind p_eps).
            return false;
        }
    }
}
