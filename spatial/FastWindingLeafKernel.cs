// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
#if NET8_0_OR_GREATER
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
#endif

namespace g3
{
    /// <summary>
    /// The exact terms of DMeshAABBTree3.FastWindingNumber (the triangles of a leaf, summed one by one) for up to four
    /// triangles at once: the square roots, dot products and the triple product of MathUtil.TriSolidAngle in the four
    /// lanes of a Vector256, then the correctly rounded CoreMath.Atan2 per triangle (#1577: the platform Math.Atan2 can differ in the last bit between runtimes).
    ///
    /// Every term is, bit for bit, what MathUtil.TriSolidAngle(a, b, c, ref p) / MathUtil.FourPI returns: the same
    /// operations in the same order (separate multiplies and adds, no fused multiply-add and no reassociation; square root
    /// and the basic operations are correctly rounded in every lane), and the terms are added to the sum in the order
    /// of the triangles. A group in which a triangle is outside the range where TriSolidAngle rescales its coordinates
    /// (largest component of a-p, b-p, c-p, below 2^-100 or above 2^100, zero, not finite) is not computed here
    /// (TrySum returns false, the sum untouched): the caller takes the scalar path for it. So the value of a query
    /// does not depend on the machine, the target framework or whether this kernel is used (DMeshAABBTree3.FastWindingForceScalar
    /// is the switch of the tests).
    /// </summary>
    internal static class FastWindingLeafKernel
    {
        /// <summary> the kernel is used on this machine (net8.0 or later with 256-bit vectors) </summary>
        internal static bool Available
        {
            get
            {
#if NET8_0_OR_GREATER
                return Vector256.IsHardwareAccelerated;
#else
                return false;
#endif
            }
        }

        /// <summary> doubles per group of four triangles: ax ay az bx by bz cx cy cz, four lanes each </summary>
        internal const int GroupSize = 36;

        /// <summary>
        /// Stores the n (1 to 4) triangles of verts[from .. from + 3n - 1] (corners a b c per triangle) as one group at
        /// lanes[o ..]; the lanes after n repeat the first triangle (their terms are not used)
        /// </summary>
        internal static void StoreGroup(double[] lanes, int o, Vector3d[] verts, int from, int n)
        {
            for (int t = 0; t < 4; ++t) {
                int s = from + 3 * (t < n ? t : 0);
                for (int k = 0; k < 3; ++k) {
                    Vector3d v = verts[s + k];
                    lanes[o + 12 * k + t] = v.x;
                    lanes[o + 12 * k + 4 + t] = v.y;
                    lanes[o + 12 * k + 8 + t] = v.z;
                }
            }
        }

#if NET8_0_OR_GREATER
        /// <summary>
        /// Adds the terms of the first n (1 to 4) triangles of the group at lanes[o ..] at p to sum, one after the other
        /// (sum += term / 4 pi); false, sum unchanged, if a triangle of the group needs the rescaled scalar path
        /// </summary>
        internal static bool TrySum(double[] lanes, int o, ref Vector3d p, int n, ref double sum)
        {
            Vector256<double> px = Vector256.Create(p.x), py = Vector256.Create(p.y), pz = Vector256.Create(p.z);
            Vector256<double> ax = Vector256.LoadUnsafe(ref lanes[o]) - px, ay = Vector256.LoadUnsafe(ref lanes[o + 4]) - py, az = Vector256.LoadUnsafe(ref lanes[o + 8]) - pz;
            Vector256<double> bx = Vector256.LoadUnsafe(ref lanes[o + 12]) - px, by = Vector256.LoadUnsafe(ref lanes[o + 16]) - py, bz = Vector256.LoadUnsafe(ref lanes[o + 20]) - pz;
            Vector256<double> cx = Vector256.LoadUnsafe(ref lanes[o + 24]) - px, cy = Vector256.LoadUnsafe(ref lanes[o + 28]) - py, cz = Vector256.LoadUnsafe(ref lanes[o + 32]) - pz;
            // (the range of TriSolidAngle: inside [lo, hi] it does not rescale; a NaN fails both comparisons, so the scalar path decides)
            Vector256<double> m = Vector256.Max(Vector256.Max(Vector256.Max(Vector256.Abs(ax), Vector256.Abs(ay)), Vector256.Max(Vector256.Abs(az), Vector256.Abs(bx))),
                Vector256.Max(Vector256.Max(Vector256.Abs(by), Vector256.Abs(bz)), Vector256.Max(Vector256.Max(Vector256.Abs(cx), Vector256.Abs(cy)), Vector256.Abs(cz))));
            if (Vector256.GreaterThanOrEqualAll(m, Vector256.Create(7.8886090522101181e-31)) == false || Vector256.LessThanOrEqualAll(m, Vector256.Create(1.2676506002282294e30)) == false)
                return false;
            Vector256<double> la = Vector256.Sqrt(ax * ax + ay * ay + az * az);
            Vector256<double> lb = Vector256.Sqrt(bx * bx + by * by + bz * bz);
            Vector256<double> lc = Vector256.Sqrt(cx * cx + cy * cy + cz * cz);
            Vector256<double> dab = ax * bx + ay * by + az * bz, dbc = bx * cx + by * cy + bz * cz, dca = cx * ax + cy * ay + cz * az;
            Vector256<double> bottom = (la * lb * lc) + dab * lc + dbc * la + dca * lb;
            Vector256<double> top = ax * (by * cz - cy * bz) - ay * (bx * cz - cx * bz) + az * (bx * cy - cx * by);
            // (2 atan2 / 4 pi per lane: the product and the quotient are correctly rounded in a vector as in a scalar)
            Vector256<double> at = Vector256.Create(g3.CoreMathPort.CoreMath.Atan2(top.GetElement(0), bottom.GetElement(0)),
                n > 1 ? g3.CoreMathPort.CoreMath.Atan2(top.GetElement(1), bottom.GetElement(1)) : 0,
                n > 2 ? g3.CoreMathPort.CoreMath.Atan2(top.GetElement(2), bottom.GetElement(2)) : 0,
                n > 3 ? g3.CoreMathPort.CoreMath.Atan2(top.GetElement(3), bottom.GetElement(3)) : 0);
            Vector256<double> term = Vector256.Create(2.0) * at / Vector256.Create(MathUtil.FourPI);
            sum += term.GetElement(0);
            if (n > 1) sum += term.GetElement(1);
            if (n > 2) sum += term.GetElement(2);
            if (n > 3) sum += term.GetElement(3);
            return true;
        }

        /// <summary>
        /// the product of the complex numbers (bottom, top) of many triangles, in four lanes: its angle, with the full turns, is the sum of their angles, half the solid angles
        /// (docs/internal/design/FAST_WINDING_DECISIONS.md)
        /// </summary>
        internal struct Product
        {
            public Vector256<double> Re, Im, Count, Bad;
            public static Product One()
            {
                return new Product { Re = Vector256.Create(1.0), Im = Vector256<double>.Zero, Count = Vector256<double>.Zero, Bad = Vector256<double>.Zero };
            }
            /// <summary> a term that this sum can't take as MathUtil.TriSolidAngle does: the point lies on the triangle, or the numbers are too small </summary>
            public bool IsBad { get { return Vector256.EqualsAll(Bad.AsInt64(), Vector256<long>.Zero) == false; } }
            /// <summary> the sum of the terms, in turns of the solid angle (4 pi) </summary>
            public double Turns()
            {
                double angle = 0;
                for (int k = 0; k < 4; ++k)
                    angle += CoreMathPort.CoreMath.Atan2(Im.GetElement(k), Re.GetElement(k)) + 2 * Math.PI * Count.GetElement(k);
                return angle / (2 * Math.PI);
            }
        }

        /// <summary> multiplies z by the numbers of the triangles start .. end - 1; corners: as DMeshAABBTree3.WindingRuns has them </summary>
        internal static void Multiply(double[][] corners, int start, int end, ref Vector3d p, ref Product z)
        {
            Vector256<double> px = Vector256.Create(p.x), py = Vector256.Create(p.y), pz = Vector256.Create(p.z);
            Vector256<double> zero = Vector256<double>.Zero, one = Vector256.Create(1.0), tiny = Vector256.Create(1e-87), small = Vector256.Create(1e-250);
            ref double Ax = ref MemoryMarshal.GetArrayDataReference(corners[0]), Ay = ref MemoryMarshal.GetArrayDataReference(corners[1]), Az = ref MemoryMarshal.GetArrayDataReference(corners[2]);
            ref double Bx = ref MemoryMarshal.GetArrayDataReference(corners[3]), By = ref MemoryMarshal.GetArrayDataReference(corners[4]), Bz = ref MemoryMarshal.GetArrayDataReference(corners[5]);
            ref double Cx = ref MemoryMarshal.GetArrayDataReference(corners[6]), Cy = ref MemoryMarshal.GetArrayDataReference(corners[7]), Cz = ref MemoryMarshal.GetArrayDataReference(corners[8]);
            Vector256<double> zre = z.Re, zim = z.Im, count = z.Count, bad = z.Bad;
            for (int s = start; s < end; s += 4) {
                nuint o = (nuint)s;
                Vector256<double> ax = Vector256.LoadUnsafe(ref Ax, o) - px, ay = Vector256.LoadUnsafe(ref Ay, o) - py, az = Vector256.LoadUnsafe(ref Az, o) - pz;
                Vector256<double> bx = Vector256.LoadUnsafe(ref Bx, o) - px, by = Vector256.LoadUnsafe(ref By, o) - py, bz = Vector256.LoadUnsafe(ref Bz, o) - pz;
                Vector256<double> cx = Vector256.LoadUnsafe(ref Cx, o) - px, cy = Vector256.LoadUnsafe(ref Cy, o) - py, cz = Vector256.LoadUnsafe(ref Cz, o) - pz;
                // (the operations of MathUtil.TriSolidAngle in its order: re and im are its bottom and top bit for bit)
                Vector256<double> la = Vector256.Sqrt(ax * ax + ay * ay + az * az), lb = Vector256.Sqrt(bx * bx + by * by + bz * bz), lc = Vector256.Sqrt(cx * cx + cy * cy + cz * cz);
                Vector256<double> all = la * lb * lc;
                Vector256<double> re = all + (ax * bx + ay * by + az * bz) * lc + (bx * cx + by * cy + bz * cz) * la + (cx * ax + cy * ay + cz * az) * lb;
                Vector256<double> im = ax * (by * cz - cy * bz) - ay * (bx * cz - cx * bz) + az * (bx * cy - cx * by);
                if (end - s < 4) {
                    Vector256<double> used = Vector256.LessThan(Vector256.Create(0.0, 1.0, 2.0, 3.0), Vector256.Create((double)(end - s)));
                    all = Vector256.ConditionalSelect(used, all, one);
                    re = Vector256.ConditionalSelect(used, re, one);
                    im = Vector256.ConditionalSelect(used, im, zero);
                }
                // (- 0 + 0 is 0: the angle of a negative number is pi here, never - pi)
                Vector256<double> r = zre * re - zim * im, i = zre * im + zim * re + zero;
                Vector256<double> flat = Vector256.Equals(im, zero);
                bad |= Vector256.LessThan(all, tiny) | (flat & Vector256.LessThanOrEqual(re, zero)) | Vector256.AndNot(Vector256.Equals(i, zero), flat & Vector256.Equals(zim, zero));
                Vector256<double> up = Vector256.GreaterThanOrEqual(zim, zero) & Vector256.GreaterThanOrEqual(im, zero) & Vector256.LessThan(i, zero);
                Vector256<double> down = Vector256.LessThan(zim, zero) & Vector256.LessThan(im, zero) & Vector256.GreaterThanOrEqual(i, zero);
                count = count + (up & one) - (down & one);
                Vector256<double> size = Vector256.Abs(r) + Vector256.Abs(i), f = one / size;
                // (given up: a product so small that f could overflow, and an imaginary part that isn't 0 but could become it, with the wrong sign, when it is scaled)
                bad |= Vector256.LessThan(size, small) | Vector256.AndNot(Vector256.LessThan(Vector256.Abs(i), small * size), Vector256.Equals(i, zero));
                zre = r * f;
                zim = i * f;
            }
            z.Re = zre;
            z.Im = zim;
            z.Count = count;
            z.Bad = bad;
        }
#endif
    }
}
