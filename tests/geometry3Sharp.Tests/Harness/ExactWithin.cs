using System;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> Whether a point is within a distance of a triangle, in exact integer arithmetic (also a flat triangle) </summary>
    internal static class ExactWithin
    {
        // every finite double is a whole multiple of 2^-1074
        static BigInteger Whole(double d)
        {
            long bits = BitConverter.DoubleToInt64Bits(d);
            int exponent = (int)((bits >> 52) & 0x7ff);
            long mantissa = bits & 0xfffffffffffffL;
            if (exponent != 0)
                mantissa |= 1L << 52;
            BigInteger r = (BigInteger)mantissa << Math.Max(0, exponent - 1);
            return d < 0 ? -r : r;
        }

        static BigInteger[] Whole(Vector3d v) => new[] { Whole(v.x), Whole(v.y), Whole(v.z) };
        static BigInteger[] Minus(BigInteger[] a, BigInteger[] b) => new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        static BigInteger Dot(BigInteger[] a, BigInteger[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        static BigInteger[] Cross(BigInteger[] a, BigInteger[] b)
            => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };

        public static bool Triangle(Vector3d point, Vector3d[] triangle, double distance)
        {
            BigInteger[] p = Whole(point);
            var v = new[] { Whole(triangle[0]), Whole(triangle[1]), Whole(triangle[2]) };
            BigInteger r2 = Whole(distance) * Whole(distance);
            for (int i = 0; i < 3; ++i) {
                BigInteger[] e = Minus(v[(i + 1) % 3], v[i]), w = Minus(p, v[i]), past = Minus(p, v[(i + 1) % 3]);
                BigInteger length = Dot(e, e), along = Dot(w, e);
                if (length == 0 || along <= 0) {
                    if (Dot(w, w) <= r2)
                        return true;
                } else if (along >= length) {
                    if (Dot(past, past) <= r2)
                        return true;
                } else if (Dot(w, w) * length - along * along <= r2 * length)
                    return true;
            }
            BigInteger[] n = Cross(Minus(v[1], v[0]), Minus(v[2], v[0]));
            BigInteger nn = Dot(n, n);
            if (nn == 0)
                return false;
            for (int i = 0; i < 3; ++i)
                if (Dot(Cross(Minus(v[(i + 1) % 3], v[i]), Minus(p, v[i])), n) < 0)
                    return false;
            BigInteger height = Dot(Minus(p, v[0]), n);
            return height * height <= r2 * nn;
        }
    }
}
