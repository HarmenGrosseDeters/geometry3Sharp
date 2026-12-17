// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        /// <summary>
        /// The boundary of a mesh as an oriented 1-chain: its vertices welded by exact position (-0 as 0), each edge
        /// counted +1 for every triangle that runs it from the smaller to the larger welded id and -1 the other way, and
        /// every edge with a nonzero count returned that many times, oriented by its sign (pairs a, b of input
        /// points, in the order the edges first appear). Opposite half-edges cancel; a same-orientation duplicate
        /// triangle doubles its edges, a non-manifold fan leaves its odd ones. Linear in the triangles (hash maps),
        /// deterministic. Empty for a mesh that is closed in the winding number sense.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static Vector3d[] BoundarySegments(DMesh3 mesh)
        {
            var ids = new Dictionary<Vector3d, int>();
            var pos = new List<Vector3d>();
            var net = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var order = new List<long>();
            var welded = new int[3];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                for (int c = 0; c < 3; ++c) {
                    Vector3d v = mesh.GetVertex(t[c]);
                    if (v.x == 0) v.x = 0;      // -0.0
                    if (v.y == 0) v.y = 0;
                    if (v.z == 0) v.z = 0;
                    int k;
                    if (ids.TryGetValue(v, out k) == false) {
                        k = pos.Count;
                        ids[v] = k;
                        pos.Add(v);
                    }
                    welded[c] = k;
                }
                for (int e = 0; e < 3; ++e) {
                    int u = welded[e], w = welded[(e + 1) % 3];
                    if (u == w)
                        continue;
                    long key = ((long)Math.Min(u, w) << 32) | (uint)Math.Max(u, w);
                    int count;
                    if (net.TryGetValue(key, out count) == false) {
                        count = 0;
                        order.Add(key);
                    }
                    net[key] = count + ((u < w) ? 1 : -1);
                }
            }
            var segments = new List<Vector3d>();
            foreach (long key in order) {
                int count = net[key];
                int lo = (int)(key >> 32), hi = (int)(key & 0xFFFFFFFF);
                for (int r = 0; r < Math.Abs(count); ++r) {
                    segments.Add(pos[count > 0 ? lo : hi]);
                    segments.Add(pos[count > 0 ? hi : lo]);
                }
            }
            return segments.ToArray();
        }

        readonly Dictionary<int, BigInteger[][]> bounds = new Dictionary<int, BigInteger[][]>();

        // box of the input coordinates of a mesh (Empty for a mesh without vertices)
        [MethodImpl(JitHints.Optimize)]
        AxisAlignedBox3d input_bounds(int mesh)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int vid in arr.Meshes[mesh].VertexIndices())
                box.Contain(arr.Meshes[mesh].GetVertex(vid));
            return box;
        }

        [MethodImpl(JitHints.Optimize)]
        void mesh_bounds(int mesh, out BigInteger[] min, out BigInteger[] max)
        {
            BigInteger[][] b;
            if (bounds.TryGetValue(mesh, out b) == false) {
                b = new[] { new BigInteger[3], new BigInteger[3] };
                bool first = true;
                // (from the extreme doubles: the grid map is monotone)
                Vector3d lo = Vector3d.Zero, hi = Vector3d.Zero;
                foreach (int vid in arr.Meshes[mesh].VertexIndices()) {
                    Vector3d v = arr.Meshes[mesh].GetVertex(vid);
                    for (int k = 0; k < 3; ++k) {
                        if (first || v[k] < lo[k]) lo[k] = v[k];
                        if (first || v[k] > hi[k]) hi[k] = v[k];
                    }
                    first = false;
                }
                for (int k = 0; k < 3 && first == false; ++k) {
                    b[0][k] = arr.GridValue(lo[k], k);
                    b[1][k] = arr.GridValue(hi[k], k);
                }
                bounds[mesh] = b;
            }
            min = b[0]; max = b[1];
        }

        // grid_double of the exact point of id, without computing it as BigIntegers where it is an integer point with
        // double coordinates (the same doubles: grid_double converts W = 1 points exactly then)
        [MethodImpl(JitHints.Optimize)]
        Vector3d corner_double(int id)
        {
            Vector3d d;
            return arr.TryExactDouble(id, out d) ? d : grid_double(arr.Exact(id));
        }

        // the grid coordinates of the point as doubles (each with relative error at most 2^-52, or NaN, see grid_coord)
        [MethodImpl(JitHints.Optimize)]
        static Vector3d grid_double(ExactPoint3 p)
        {
            if (p.W.IsOne)
                return new Vector3d(ExactPoint3.ToDoubleNearest(p.X), ExactPoint3.ToDoubleNearest(p.Y), ExactPoint3.ToDoubleNearest(p.Z));
            return new Vector3d(grid_coord(p.X, p.W), grid_coord(p.Y, p.W), grid_coord(p.Z, p.W));
        }

        /// <summary>
        /// Nonzero coordinates smaller than this are not used by the filters: near the subnormal range the
        /// rounding to double has no relative error bound (it can even flush to 0), and squares in the bounds
        /// underflow. Above it every nonzero difference of two coordinates is at least 2^-352 and its square normal.
        /// </summary>
        internal const double TinyCoordinate = 4.909093465297727e-91;     // 2^-300

        // num / den (den > 0) as double, NaN if it is nonzero but below TinyCoordinate (the filters then decline)
        [MethodImpl(JitHints.Optimize)]
        internal static double grid_coord(BigInteger num, BigInteger den)
        {
            double r = ExactPoint3.ToDouble(num, den, 0);
            return (num.IsZero == false && !(Math.Abs(r) >= TinyCoordinate)) ? double.NaN : r;
        }

        static bool tiny(double v) { return v != 0 && !(Math.Abs(v) >= TinyCoordinate); }

        /// <summary>
        /// the floating-point filter of orient3d(a, b, c, d): the doubles da..dd approximate the points (relative
        /// error at most 2^-52 per coordinate); 2 if the error bound does not decide (or DisableFilters), then
        /// orient3d_exact decides
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        int orient3d_filter(ref Vector3d da, ref Vector3d db, ref Vector3d dc, ref Vector3d dd)
        {
            PredicateStats.Call(PredicateStats.Kind.WindingOrient3d);
            return DisableFilters ? 2 : orient3d_filtered(ref da, ref db, ref dc, ref dd);
        }

        // the exact stage of orient3d_filter (when it gave 2)
        [MethodImpl(JitHints.Optimize)]
        static int orient3d_exact(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 d)
        {
            PredicateStats.ExactStage(PredicateStats.Kind.WindingOrient3d);
            return orient3d(a, b, c, d);
        }

        /// <summary>
        /// sign of the homogeneous 4x4 determinant of orient3d for points given approximately by doubles (relative
        /// error at most 2^-52 per coordinate, positive weights), or 2 if the error bound does not decide (also for
        /// coordinates below TinyCoordinate, NaN or infinite ones).
        /// det4 [a 1; b 1; c 1; d 1] = -det3 [b-a; c-a; d-a]; the rows u, v, w of the 3x3 determinant are
        /// computed with absolute errors eu, ev, ew (inputs and subtraction), which change the determinant by at
        /// most (|u|+eu)(|v|+ev)(|w|+ew) - |u||v||w| (expanding it multilinearly, Hadamard's inequality for
        /// each term); the evaluation adds at most 1e-15 times the permanent (Shewchuk's orient3d bound).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int orient3d_filtered(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d d)
        {
            if (tiny(a.x) || tiny(a.y) || tiny(a.z) || tiny(b.x) || tiny(b.y) || tiny(b.z)
                || tiny(c.x) || tiny(c.y) || tiny(c.z) || tiny(d.x) || tiny(d.y) || tiny(d.z))
                return 2;
            double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
            double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
            double wx = d.x - a.x, wy = d.y - a.y, wz = d.z - a.z;
            double uyvz = uy * vz, uzvy = uz * vy, uzvx = uz * vx, uxvz = ux * vz, uxvy = ux * vy, uyvx = uy * vx;
            double det = wx * (uyvz - uzvy) + wy * (uzvx - uxvz) + wz * (uxvy - uyvx);
            double permanent = Math.Abs(wx) * (Math.Abs(uyvz) + Math.Abs(uzvy)) + Math.Abs(wy) * (Math.Abs(uzvx) + Math.Abs(uxvz))
                + Math.Abs(wz) * (Math.Abs(uxvy) + Math.Abs(uyvx));
            // per coordinate: 2^-52 of each input (relative) and 2^-53 of the difference, taken as 3 * 2^-52 of
            // the sum of the inputs' magnitudes
            const double rel = 3 * 2.220446049250313e-16;
            double ax = Math.Abs(a.x), ay = Math.Abs(a.y), az = Math.Abs(a.z);
            double eu = rel * norm(Math.Abs(b.x) + ax, Math.Abs(b.y) + ay, Math.Abs(b.z) + az);
            double ev = rel * norm(Math.Abs(c.x) + ax, Math.Abs(c.y) + ay, Math.Abs(c.z) + az);
            double ew = rel * norm(Math.Abs(d.x) + ax, Math.Abs(d.y) + ay, Math.Abs(d.z) + az);
            double nu = norm(ux, uy, uz), nv = norm(vx, vy, vz), nw = norm(wx, wy, wz);
            // (nu+eu)(nv+ev)(nw+ew) - nu nv nw, expanded (positive terms, no cancellation)
            double perturb = eu * nv * nw + nu * ev * nw + nu * nv * ew + eu * ev * nw + eu * nv * ew + nu * ev * ew + eu * ev * ew;
            double bound = 1.01 * (perturb + 1e-15 * permanent);
            if (!(bound < double.MaxValue) || !(Math.Abs(det) < double.MaxValue) || permanent < 1e-280)
                return 2;
            if (det > bound) return -1;
            if (det < -bound) return 1;
            return 2;
        }

        /// <summary>
        /// orient3d_filtered for points given by doubles with absolute error bounds per coordinate (ea..ed): the rows
        /// u = b - a, v = c - a, w = d - a carry the errors sqrt(3) (ea + eb) etc. as vectors, plus the subtraction's rounding
        /// (2^-53 of the magnitudes, per coordinate), and the determinant changes by at most
        /// (|u| + eu)(|v| + ev)(|w| + ew) - |u||v||w| (multilinear expansion and Hadamard's inequality, as orient3d_filtered),
        /// plus 1e-15 times the permanent for the evaluation; 2 if that does not decide (or for NaN, infinite or tiny values)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int orient3d_filtered_err(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d d, double ea, double eb, double ec, double ed)
        {
            if (tiny(a.x) || tiny(a.y) || tiny(a.z) || tiny(b.x) || tiny(b.y) || tiny(b.z)
                || tiny(c.x) || tiny(c.y) || tiny(c.z) || tiny(d.x) || tiny(d.y) || tiny(d.z))
                return 2;
            if (!(ea >= 0 && eb >= 0 && ec >= 0 && ed >= 0))
                return 2;
            const double half = 1.1102230246251565e-16, root3 = 1.7320508075688774;
            double ax = Math.Abs(a.x), ay = Math.Abs(a.y), az = Math.Abs(a.z);
            double eu = root3 * (ea + eb) * (1 + 1e-15) + half * norm(Math.Abs(b.x) + ax, Math.Abs(b.y) + ay, Math.Abs(b.z) + az);
            double ev = root3 * (ea + ec) * (1 + 1e-15) + half * norm(Math.Abs(c.x) + ax, Math.Abs(c.y) + ay, Math.Abs(c.z) + az);
            double ew = root3 * (ea + ed) * (1 + 1e-15) + half * norm(Math.Abs(d.x) + ax, Math.Abs(d.y) + ay, Math.Abs(d.z) + az);
            return orient3d_rows_filtered(b.x - a.x, b.y - a.y, b.z - a.z, c.x - a.x, c.y - a.y, c.z - a.z, d.x - a.x, d.y - a.y, d.z - a.z, eu, ev, ew);
        }

        /// <summary>
        /// orient3d_filtered_err(p, q, a, b) with the rows u = q - p, v = a - p, w = b - a instead of b - p: the same
        /// determinant (det(u, v, w) = det(u, v, w + v) = det(q - p, a - p, b - p), adding a row to another), so the same
        /// sign and convention. The bound scales with |u| |v| |w|: for a short segment a-b far from the near points p, q
        /// it is |b - a| / |b - p| of the other form's, which fails there (L2's pierce test of a boundary segment against
        /// the edge p-q). Row errors as there: w has sqrt(3) (ea + eb) plus the subtraction's 2^-53 of |b| + |a|
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int orient3d_filtered_err_near(ref Vector3d p, ref Vector3d q, ref Vector3d a, ref Vector3d b, double ep, double eq, double ea, double eb)
        {
            if (tiny(p.x) || tiny(p.y) || tiny(p.z) || tiny(q.x) || tiny(q.y) || tiny(q.z)
                || tiny(a.x) || tiny(a.y) || tiny(a.z) || tiny(b.x) || tiny(b.y) || tiny(b.z))
                return 2;
            if (!(ep >= 0 && eq >= 0 && ea >= 0 && eb >= 0))
                return 2;
            const double half = 1.1102230246251565e-16, root3 = 1.7320508075688774;
            double px = Math.Abs(p.x), py = Math.Abs(p.y), pz = Math.Abs(p.z), ax = Math.Abs(a.x), ay = Math.Abs(a.y), az = Math.Abs(a.z);
            double eu = root3 * (ep + eq) * (1 + 1e-15) + half * norm(Math.Abs(q.x) + px, Math.Abs(q.y) + py, Math.Abs(q.z) + pz);
            double ev = root3 * (ep + ea) * (1 + 1e-15) + half * norm(ax + px, ay + py, az + pz);
            double ew = root3 * (ea + eb) * (1 + 1e-15) + half * norm(Math.Abs(b.x) + ax, Math.Abs(b.y) + ay, Math.Abs(b.z) + az);
            return orient3d_rows_filtered(q.x - p.x, q.y - p.y, q.z - p.z, a.x - p.x, a.y - p.y, a.z - p.z, b.x - a.x, b.y - a.y, b.z - a.z, eu, ev, ew);
        }

        /// <summary>
        /// the sign of det(u, v, w) (rows, as differences already rounded) whose exact rows lie within Euclidean distances
        /// eu, ev, ew of these: -1 if the determinant is certified positive, 1 if negative (orient3d's convention), 2 if
        /// not decided. The determinant changes by at most (|u| + eu)(|v| + ev)(|w| + ew) - |u||v||w| (multilinear
        /// expansion and Hadamard's inequality), the evaluation adds at most 1e-15 times the permanent
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        static int orient3d_rows_filtered(double ux, double uy, double uz, double vx, double vy, double vz, double wx, double wy, double wz,
            double eu, double ev, double ew)
        {
            double uyvz = uy * vz, uzvy = uz * vy, uzvx = uz * vx, uxvz = ux * vz, uxvy = ux * vy, uyvx = uy * vx;
            double det = wx * (uyvz - uzvy) + wy * (uzvx - uxvz) + wz * (uxvy - uyvx);
            double permanent = Math.Abs(wx) * (Math.Abs(uyvz) + Math.Abs(uzvy)) + Math.Abs(wy) * (Math.Abs(uzvx) + Math.Abs(uxvz))
                + Math.Abs(wz) * (Math.Abs(uxvy) + Math.Abs(uyvx));
            double nu = norm(ux, uy, uz), nv = norm(vx, vy, vz), nw = norm(wx, wy, wz);
            double perturb = eu * nv * nw + nu * ev * nw + nu * nv * ew + eu * ev * nw + eu * nv * ew + nu * ev * ew + eu * ev * ew;
            double bound = 1.01 * (perturb + 1e-15 * permanent);
            if (!(bound < double.MaxValue) || !(Math.Abs(det) < double.MaxValue) || permanent < 1e-280)
                return 2;
            if (det > bound) return -1;
            if (det < -bound) return 1;
            return 2;
        }

        // Euclidean norm, rounded up (relative 1e-15)
        static double norm(double x, double y, double z)
        {
            return Math.Sqrt(x * x + y * y + z * z) * (1 + 1e-15);
        }

        // sign of the 4x4 determinant of homogeneous points (consistent orientation, used for crossing tests); on stack
        // limbs (ExactLimbSigns: the same determinant as ExactMeshArrangement.Det4 of the rows, without its temporaries)
        [MethodImpl(JitHints.Optimize)]
        static int orient3d(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 d)
        {
            return ExactLimbSigns.Det4(a, b, c, d);
        }


        /// <summary>
        /// The kept pieces as a mesh. Where more than two pieces meet at an edge (solids touching along the edge),
        /// each piece is paired with its neighbour around the edge on its solid side, and the edge vertices are
        /// duplicated per pair, so that the result is closed and manifold. Likewise vertices where solids touch.
        /// </summary>
        PreparedInput[] currentPrepared;
    }
}
