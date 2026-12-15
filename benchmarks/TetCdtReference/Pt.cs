using System;
using System.Numerics;

namespace TetCdtReference
{
    /// <summary>Exact rational point in homogeneous integer coordinates (X/W, Y/W, Z/W), W &gt; 0. Reference code of the P4(c) study
    /// (docs/design/TET_CDT_DESIGN.md section 9, step 1): own predicates on BigInteger, independent of the library's predicates.</summary>
    public readonly struct Pt : IEquatable<Pt>
    {
        public readonly BigInteger X, Y, Z, W;
        public Pt(BigInteger x, BigInteger y, BigInteger z, BigInteger w)
        {
            if (w.Sign == 0) throw new ArgumentException("w = 0");
            if (w.Sign < 0) { x = -x; y = -y; z = -z; w = -w; }
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.GreatestCommonDivisor(x, y), BigInteger.GreatestCommonDivisor(z, w));
            if (g > 1) { x /= g; y /= g; z /= g; w /= g; }
            X = x; Y = y; Z = z; W = w;
        }
        public static Pt Int(long x, long y, long z) { return new Pt(x, y, z, 1); }
        public bool Equals(Pt o) { return X == o.X && Y == o.Y && Z == o.Z && W == o.W; }   // canonical form: reduced
        public override bool Equals(object o) { return o is Pt p && Equals(p); }
        public override int GetHashCode() { return HashCode.Combine(X, Y, Z, W); }
        public override string ToString() { return "(" + X + "/" + W + ", " + Y + "/" + W + ", " + Z + "/" + W + ")"; }
        public double[] ToDouble() { return new[] { (double)X / (double)W, (double)Y / (double)W, (double)Z / (double)W }; }

        /// <summary>The point (1-t) a + t b for t = num/den, exact.</summary>
        public static Pt Lerp(Pt a, Pt b, BigInteger num, BigInteger den)
        {
            // (a/aw)(den-num)/den + (b/bw) num/den, common denominator aw*bw*den
            BigInteger d = a.W * b.W * den;
            BigInteger ka = (den - num) * b.W, kb = num * a.W;
            return new Pt(a.X * ka + b.X * kb, a.Y * ka + b.Y * kb, a.Z * ka + b.Z * kb, d);
        }
        public static Pt Midpoint(Pt a, Pt b) { return Lerp(a, b, 1, 2); }

        // ---- predicates -------------------------------------------------------------------------------------------------------------------

        static int sOrient = 0;   // sign relating the homogeneous 4x4 determinant to the affine one, fixed by the unit tetrahedron below

        /// <summary>+1 if d lies on the positive side of the plane a, b, c, where the positive side is that of (b-a) x (c-a); 0 if coplanar.</summary>
        public static int Orient(Pt a, Pt b, Pt c, Pt d)
        {
            if (sOrient == 0)
            {
                // calibrate against the affine definition on the unit tetrahedron: d = (0,0,1) is on the positive side of (0,0,0), (1,0,0), (0,1,0)
                int s = Math.Sign((double)Det(new BigInteger[,] { { 0, 0, 0, 1 }, { 1, 0, 0, 1 }, { 0, 1, 0, 1 }, { 0, 0, 1, 1 } }).Sign);
                sOrient = s == 0 ? throw new InvalidOperationException("degenerate calibration") : s;
            }
            return Det(new BigInteger[,] {
                { a.X, a.Y, a.Z, a.W }, { b.X, b.Y, b.Z, b.W }, { c.X, c.Y, c.Z, c.W }, { d.X, d.Y, d.Z, d.W } }).Sign * sOrient;
        }

        static int sInSphere = 0;

        /// <summary>+1 if e lies strictly inside the sphere through a, b, c, d (Orient(a,b,c,d) &gt; 0), -1 outside, 0 on it. Flips with the orientation of a, b, c, d.</summary>
        public static int InSphere(Pt a, Pt b, Pt c, Pt d, Pt e)
        {
            if (sInSphere == 0)
            {
                // the unit tetrahedron (0,0,0), (1,0,0), (0,1,0), (0,0,1) is positive; its circumcentre (0.5, 0.5, 0.5) is inside
                var o = Pt.Int(0, 0, 0);
                int raw = Sph(o, Pt.Int(1, 0, 0), Pt.Int(0, 1, 0), Pt.Int(0, 0, 1), new Pt(1, 1, 1, 2));
                sInSphere = raw == 0 ? throw new InvalidOperationException("degenerate calibration") : raw;
            }
            return Sph(a, b, c, d, e) * sInSphere;
        }
        static BigInteger[] Row(Pt p)
        {
            return new[] { p.X * p.W, p.Y * p.W, p.Z * p.W, p.X * p.X + p.Y * p.Y + p.Z * p.Z, p.W * p.W };
        }
        static int Sph(Pt a, Pt b, Pt c, Pt d, Pt e)
        {
            var rows = new[] { Row(a), Row(b), Row(c), Row(d), Row(e) };
            var m = new BigInteger[5, 5];
            for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) m[i, j] = rows[i][j];
            return Det(m).Sign;
        }

        /// <summary>Determinant by Bareiss fraction-free elimination.</summary>
        public static BigInteger Det(BigInteger[,] m)
        {
            int n = m.GetLength(0);
            var a = (BigInteger[,])m.Clone();
            BigInteger prev = 1; int sign = 1;
            for (int k = 0; k < n - 1; k++)
            {
                if (a[k, k].IsZero)
                {
                    int sw = -1;
                    for (int i = k + 1; i < n; i++) if (!a[i, k].IsZero) { sw = i; break; }
                    if (sw < 0) return BigInteger.Zero;
                    for (int j = 0; j < n; j++) { var t = a[k, j]; a[k, j] = a[sw, j]; a[sw, j] = t; }
                    sign = -sign;
                }
                for (int i = k + 1; i < n; i++)
                    for (int j = k + 1; j < n; j++)
                        a[i, j] = (a[i, j] * a[k, k] - a[i, k] * a[k, j]) / prev;
                prev = a[k, k];
            }
            return sign * a[n - 1, n - 1];
        }

        /// <summary>True if p lies on the closed segment [a, b] strictly between the endpoints (exact): collinear and 0 &lt; (p-a).(b-a) &lt; |b-a|^2.</summary>
        public static bool StrictlyInsideSegment(Pt a, Pt b, Pt p)
        {
            if (p.Equals(a) || p.Equals(b)) return false;
            // cross product of (p-a) and (b-a) zero, in common denominators
            BigInteger ax = a.X * b.W * p.W, bx = b.X * a.W * p.W, px = p.X * a.W * b.W;
            BigInteger ay = a.Y * b.W * p.W, by = b.Y * a.W * p.W, py = p.Y * a.W * b.W;
            BigInteger az = a.Z * b.W * p.W, bz = b.Z * a.W * p.W, pz = p.Z * a.W * b.W;
            BigInteger ux = px - ax, uy = py - ay, uz = pz - az, vx = bx - ax, vy = by - ay, vz = bz - az;
            if (!(uy * vz - uz * vy).IsZero || !(uz * vx - ux * vz).IsZero || !(ux * vy - uy * vx).IsZero) return false;
            BigInteger dot = ux * vx + uy * vy + uz * vz, len = vx * vx + vy * vy + vz * vz;
            return dot.Sign > 0 && dot < len;
        }
        /// <summary>Position of p along a to b as a rational comparable key: (p-a).(b-a) / |b-a|^2 as numerator over denominator (p on the line).</summary>
        public static (BigInteger num, BigInteger den) Param(Pt a, Pt b, Pt p)
        {
            BigInteger ax = a.X * b.W * p.W, bx = b.X * a.W * p.W, px = p.X * a.W * b.W;
            BigInteger ay = a.Y * b.W * p.W, by = b.Y * a.W * p.W, py = p.Y * a.W * b.W;
            BigInteger az = a.Z * b.W * p.W, bz = b.Z * a.W * p.W, pz = p.Z * a.W * b.W;
            BigInteger ux = px - ax, uy = py - ay, uz = pz - az, vx = bx - ax, vy = by - ay, vz = bz - az;
            return (ux * vx + uy * vy + uz * vz, vx * vx + vy * vy + vz * vz);
        }
    }
}
