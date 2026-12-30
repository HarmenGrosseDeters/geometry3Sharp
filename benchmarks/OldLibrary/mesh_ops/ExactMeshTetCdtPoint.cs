using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    /// <summary>
    /// A point of <see cref="ExactMeshTetCdt"/>: exact and rational (<see cref="ExactPoint3"/>, canonical), with its approximation in doubles for the
    /// filters. Input points are integers (the input scaled by a power of two); split points lie exactly on their segment.
    /// </summary>
    internal readonly struct TetCdtPoint
    {
        public readonly ExactPoint3 P;
        public readonly Vector3d F;

        public TetCdtPoint(ExactPoint3 p) { P = p; F = p.ApproxVector3d(); }

        /// <summary> the point (1 - t) a + t b, t = num / den, exact </summary>
        public static TetCdtPoint Lerp(in TetCdtPoint a, in TetCdtPoint b, BigInteger num, BigInteger den)
        {
            BigInteger ka = (den - num) * b.P.W, kb = num * a.P.W;
            return new TetCdtPoint(ExactPoint3.Create(a.P.X * ka + b.P.X * kb, a.P.Y * ka + b.P.Y * kb, a.P.Z * ka + b.P.Z * kb, a.P.W * b.P.W * den));
        }

        // ---- filters ----
        // F is off by at most 4 * 2^-52 of the coordinate (ExactPoint3.ApproxVector3d), so a difference of two coordinates is off by at most
        // e = 9 * 2^-52 * (M + D), M the largest coordinate and D the largest difference. The determinants below are polynomials of degree k in
        // such differences with at most N terms: the error is at most N * k * D^(k-1) * e plus the rounding of the evaluation, N * 2k * 2^-53 * D^k.
        // Orient: N = 6, k = 3: below 1e-12 (M + D) D^2. InSphere: N = 72, k = 5: below 1e-11 (M + D) D^4 (first-order terms; the bounds used are 100 times larger,
        // which covers the higher orders).
        // InSphere, the second bound, for points at very different distances (needles, the far corners of a triangulation): every monomial takes one difference from each of the
        // four rows and two from one of them once more, so with d_i the largest difference of row i and m_i the largest coordinate in it, a monomial is at most d_1 d_2 d_3 d_4 max(d),
        // and the relative error of a factor is at most r_i = 9 * 2^-52 (m_i + d_i) / d_i: 72 monomials of degree 5 give an error below 1e-12 d_1 d_2 d_3 d_4 max(d) max_i((m_i + d_i) / d_i)
        // in the first order, the rounding of the evaluation included. NearBound is 20 times that. Higher orders: the determinant is at most 72 d_1 d_2 d_3 d_4 max(d), so the filter
        // decides only where (m_i + d_i) / d_i < 3.6e12, that is r_i < 0.008, and they add less than 2 % then.
        // A bound outside [1e-280, 1e290] is not used (underflow, overflow): exact then.
        const double OrientBound = 1e-10, SphereBound = 1e-9, NearBound = 2e-11, MinBound = 1e-280, MaxBound = 1e290;

        static double Max3(double m, double x, double y, double z) { return Math.Max(m, Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z)))); }
        static double Mag(in TetCdtPoint a, double m) { return Max3(m, a.F.x, a.F.y, a.F.z); }

        /// <summary> side of d of the plane a, b, c: the sign of ((b - a) x (c - a)) . (d - a), exact </summary>
        public static int Orient(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint d)
        {
            double ux = b.F.x - a.F.x, uy = b.F.y - a.F.y, uz = b.F.z - a.F.z, vx = c.F.x - a.F.x, vy = c.F.y - a.F.y, vz = c.F.z - a.F.z;
            double wx = d.F.x - a.F.x, wy = d.F.y - a.F.y, wz = d.F.z - a.F.z;
            double det = ux * (vy * wz - vz * wy) - uy * (vx * wz - vz * wx) + uz * (vx * wy - vy * wx);
            double dm = Max3(Max3(Max3(0, ux, uy, uz), vx, vy, vz), wx, wy, wz), mm = Mag(a, Mag(b, Mag(c, Mag(d, 0))));
            double bound = OrientBound * (mm + dm) * dm * dm;
            if (bound > MinBound && bound < MaxBound && Math.Abs(det) > bound) return det > 0 ? 1 : -1;
            return OrientExact(a, b, c, d);
        }
        internal static int OrientExact(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint d) { return Volume6(a, b, c, d).num.Sign; }

        /// <summary> six times the signed volume of a, b, c, d as a fraction with a positive denominator </summary>
        public static (BigInteger num, BigInteger den) Volume6(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint d)
        {
            Diff(a, b, out BigInteger ux, out BigInteger uy, out BigInteger uz, out BigInteger du);
            Diff(a, c, out BigInteger vx, out BigInteger vy, out BigInteger vz, out BigInteger dv);
            Diff(a, d, out BigInteger wx, out BigInteger wy, out BigInteger wz, out BigInteger dw);
            return (ExactPoint3.Det3(ux, uy, uz, vx, vy, vz, wx, wy, wz), du * dv * dw);
        }

        /// <summary> b - a = (x, y, z) / den, den positive </summary>
        public static void Diff(in TetCdtPoint a, in TetCdtPoint b, out BigInteger x, out BigInteger y, out BigInteger z, out BigInteger den)
        {
            x = b.P.X * a.P.W - a.P.X * b.P.W; y = b.P.Y * a.P.W - a.P.Y * b.P.W; z = b.P.Z * a.P.W - a.P.Z * b.P.W; den = a.P.W * b.P.W;
        }

        /// <summary> +1 if e lies inside the sphere through the positively oriented a, b, c, d, -1 outside, 0 on it; exact </summary>
        public static int InSphere(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint d, in TetCdtPoint e)
        {
            int s = SphereFilter(a, b, c, d, e);
            if (s != 0) return s;
            // once more with the differences to one of the two nearest points: short ones then stay short. Two points in each other's place: the other sign
            double near = Dist2(a, b), n = Dist2(a, c); int o = 0; if (n < near) near = n;
            n = Dist2(a, d); if (n < near) near = n;
            n = Math.Min(Dist2(b, c), Dist2(b, d)); if (n < near) { near = n; o = 1; }
            n = Dist2(c, d); if (n < near) { near = n; o = 2; }
            s = o == 0 ? SphereFilter(e, b, c, d, a) : o == 1 ? SphereFilter(a, e, c, d, b) : SphereFilter(a, b, e, d, c);
            return s != 0 ? -s : InSphereExact(a, b, c, d, e);
        }
        static double Dist2(in TetCdtPoint a, in TetCdtPoint b) { return (a.F - b.F).LengthSquared; }
        /// <summary> InSphere from the doubles where they are certain, else 0 </summary>
        static int SphereFilter(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint d, in TetCdtPoint e)
        {
            double ax = a.F.x - e.F.x, ay = a.F.y - e.F.y, az = a.F.z - e.F.z, bx = b.F.x - e.F.x, by = b.F.y - e.F.y, bz = b.F.z - e.F.z;
            double cx = c.F.x - e.F.x, cy = c.F.y - e.F.y, cz = c.F.z - e.F.z, dx = d.F.x - e.F.x, dy = d.F.y - e.F.y, dz = d.F.z - e.F.z;
            double al = ax * ax + ay * ay + az * az, bl = bx * bx + by * by + bz * bz, cl = cx * cx + cy * cy + cz * cz, dl = dx * dx + dy * dy + dz * dz;
            double ab = ax * by - bx * ay, bc = bx * cy - cx * by, cd = cx * dy - dx * cy, da = dx * ay - ax * dy, ac = ax * cy - cx * ay, bd = bx * dy - dx * by;
            double abc = az * bc - bz * ac + cz * ab, bcd = bz * cd - cz * bd + dz * bc, cda = cz * da + dz * ac + az * cd, dab = dz * ab + az * bd + bz * da;
            double det = (dl * abc - cl * dab) + (bl * cda - al * bcd);      // negative inside
            double dm = Max3(Max3(Max3(Max3(0, ax, ay, az), bx, by, bz), cx, cy, cz), dx, dy, dz), mm = Mag(a, Mag(b, Mag(c, Mag(d, Mag(e, 0)))));
            double bound = SphereBound * (mm + dm) * dm * dm * dm * dm;
            if (bound > MinBound && bound < MaxBound && Math.Abs(det) > bound) return det < 0 ? 1 : -1;
            double da1 = Max3(0, ax, ay, az), db1 = Max3(0, bx, by, bz), dc1 = Max3(0, cx, cy, cz), dd1 = Max3(0, dx, dy, dz), me = Mag(e, 0);
            double worst = Math.Max(Math.Max(Mag(a, me) / da1, Mag(b, me) / db1), Math.Max(Mag(c, me) / dc1, Mag(d, me) / dd1)) + 1;       // (NaN or infinite if two points are equal in doubles: exact then)
            bound = NearBound * (da1 * db1 * dc1 * dd1) * dm * worst;
            if (bound > MinBound && bound < MaxBound && Math.Abs(det) > bound) return det < 0 ? 1 : -1;
            return 0;
        }
        internal static int InSphereExact(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint d, in TetCdtPoint e)
        {
            // every row (p - e, |p - e|^2) times the square of its denominator: positive factors, the sign stays
            Lifted(e, a, out BigInteger ax, out BigInteger ay, out BigInteger az, out BigInteger al); Lifted(e, b, out BigInteger bx, out BigInteger by, out BigInteger bz, out BigInteger bl);
            Lifted(e, c, out BigInteger cx, out BigInteger cy, out BigInteger cz, out BigInteger cl); Lifted(e, d, out BigInteger dx, out BigInteger dy, out BigInteger dz, out BigInteger dl);
            BigInteger det = dl * ExactPoint3.Det3(ax, ay, az, bx, by, bz, cx, cy, cz) - cl * ExactPoint3.Det3(ax, ay, az, bx, by, bz, dx, dy, dz)
                + bl * ExactPoint3.Det3(ax, ay, az, cx, cy, cz, dx, dy, dz) - al * ExactPoint3.Det3(bx, by, bz, cx, cy, cz, dx, dy, dz);
            return -det.Sign;
        }
        static void Lifted(in TetCdtPoint e, in TetCdtPoint p, out BigInteger x, out BigInteger y, out BigInteger z, out BigInteger l)
        {
            Diff(e, p, out x, out y, out z, out BigInteger w);
            l = x * x + y * y + z * z; x *= w; y *= w; z *= w;
        }

        /// <summary> is p in the closed ball with the diameter u, v: (u - p) . (v - p) &lt;= 0, exact </summary>
        public static bool InDiametralBall(in TetCdtPoint u, in TetCdtPoint v, in TetCdtPoint p)
        {
            double ax = u.F.x - p.F.x, ay = u.F.y - p.F.y, az = u.F.z - p.F.z, bx = v.F.x - p.F.x, by = v.F.y - p.F.y, bz = v.F.z - p.F.z;
            double dm = Max3(Max3(0, ax, ay, az), bx, by, bz), mm = Mag(u, Mag(v, Mag(p, 0))), bound = OrientBound * (mm + dm) * dm;   // N = 3, k = 2
            double dot = ax * bx + ay * by + az * bz;
            if (bound > MinBound && bound < MaxBound && Math.Abs(dot) > bound) return dot < 0;
            Diff(p, u, out BigInteger x1, out BigInteger y1, out BigInteger z1, out _); Diff(p, v, out BigInteger x2, out BigInteger y2, out BigInteger z2, out _);
            return (x1 * x2 + y1 * y2 + z1 * z2).Sign <= 0;
        }

        // ---- in the plane of a triangle ----

        /// <summary>
        /// a point off the plane of a, b, c, on the side of the normal, for the side tests inside the plane. About as far from the plane as the triangle is wide, so that the
        /// filters of Orient and InSphere work with it. The sphere through a, b, c and it meets the plane in the circle through a, b, c.
        /// </summary>
        public static TetCdtPoint OffPlane(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c)
        {
            Normal(a, b, c, out BigInteger nx, out BigInteger ny, out BigInteger nz, out BigInteger den);
            long top = Math.Max(ExactPoint3.BitLength(nx), Math.Max(ExactPoint3.BitLength(ny), ExactPoint3.BitLength(nz)));
            int k = (int)Math.Max(0, top - (top - ExactPoint3.BitLength(den)) / 2);
            return new TetCdtPoint(ExactPoint3.Create((a.P.X << k) + nx * a.P.W, (a.P.Y << k) + ny * a.P.W, (a.P.Z << k) + nz * a.P.W, a.P.W << k));
        }
        /// <summary> (b - a) x (c - a) = (x, y, z) / den, den positive </summary>
        static void Normal(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, out BigInteger x, out BigInteger y, out BigInteger z, out BigInteger den)
        {
            Diff(a, b, out BigInteger ux, out BigInteger uy, out BigInteger uz, out BigInteger du); Diff(a, c, out BigInteger vx, out BigInteger vy, out BigInteger vz, out BigInteger dv);
            x = uy * vz - uz * vy; y = uz * vx - ux * vz; z = ux * vy - uy * vx; den = du * dv;
        }
        public static bool Collinear(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c)
        {
            Normal(a, b, c, out BigInteger x, out BigInteger y, out BigInteger z, out _);
            return x.IsZero && y.IsZero && z.IsZero;
        }

        /// <summary> q in the plane of the triangle a, b, c (e off the plane): 2 strictly inside, 1 on its border, 0 outside </summary>
        public static int LocateInPlane(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c, in TetCdtPoint e, in TetCdtPoint q)
        {
            int s1 = Orient(a, b, e, q) * Orient(a, b, e, c); if (s1 < 0) return 0;
            int s2 = Orient(b, c, e, q) * Orient(b, c, e, a); if (s2 < 0) return 0;
            int s3 = Orient(c, a, e, q) * Orient(c, a, e, b); if (s3 < 0) return 0;
            return s1 > 0 && s2 > 0 && s3 > 0 ? 2 : 1;
        }

        /// <summary> the point where the line u, v meets the plane a, b, c; u and v strictly on different sides </summary>
        public static TetCdtPoint Meet(in TetCdtPoint u, in TetCdtPoint v, in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c)
        {
            var (nu, du) = Volume6(a, b, c, u); var (nv, dv) = Volume6(a, b, c, v);
            return Lerp(u, v, nu * dv, nu * dv - nv * du);
        }

        /// <summary> the area of x, y, z over the area of a, b, c (all in one plane) as a fraction with a positive denominator </summary>
        public static (BigInteger num, BigInteger den) AreaShare(in TetCdtPoint x, in TetCdtPoint y, in TetCdtPoint z, in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c)
        {
            Normal(a, b, c, out BigInteger nx, out BigInteger ny, out BigInteger nz, out BigInteger dn); Normal(x, y, z, out BigInteger mx, out BigInteger my, out BigInteger mz, out BigInteger dm);
            return (BigInteger.Abs(nx * mx + ny * my + nz * mz) * dn, (nx * nx + ny * ny + nz * nz) * dm);
        }

        // ---- sums of fractions ----

        /// <summary> the exact sum, added in pairs and reduced (a running sum without reduction grows with every term) </summary>
        public static (BigInteger num, BigInteger den) Sum(List<(BigInteger num, BigInteger den)> t)
        {
            if (t.Count == 0) return (BigInteger.Zero, BigInteger.One);
            for (int n = t.Count; n > 1; n = (n + 1) / 2) {
                for (int i = 0; i < n / 2; ++i) {
                    var (an, ad) = t[2 * i]; var (bn, bd) = t[2 * i + 1];
                    BigInteger num = an * bd + bn * ad, den = ad * bd, g = BigInteger.GreatestCommonDivisor(num, den);
                    t[i] = g.IsOne || g.IsZero ? (num, den) : (num / g, den / g);
                }
                if ((n & 1) != 0) t[n / 2] = t[n - 1];
            }
            return t[0];
        }
        public static bool Same((BigInteger num, BigInteger den) x, (BigInteger num, BigInteger den) y) { return x.num * y.den == y.num * x.den; }
    }
}
