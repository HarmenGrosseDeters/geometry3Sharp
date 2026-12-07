using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The limb -> double conversion FixedArith.ToDouble and the plane approximations of ExactMeshArrangement are correctly
    /// rounded (nearest, ties to even; the policy of docs/plans/platform-dotnet-11-migration.md, issue #2261), checked against
    /// the independent correctly rounded quotient ExactPoint3.ToDoubleRounded(v, 1, 0) (#1410). Before #2261 both truncated
    /// toward zero to 53 bits (as (double)BigInteger does on .NET 10 and .NET Framework), which differs from .NET 11.
    /// Only existing members: these tests fail on the old code.
    /// </summary>
    public unsafe class ExactPlanesFixedWidthTestsRounding
    {
        static double Oracle(BigInteger v)
        {
            return v.IsZero ? 0.0 : ExactPoint3.ToDoubleRounded(v, BigInteger.One, 0);
        }

        static BigInteger Pow2(int k) { return BigInteger.One << k; }

        static BigInteger RandomBits(Random r, int bits)
        {
            // a magnitude of exactly bits bits (bits >= 1)
            var b = new byte[bits / 8 + 1];
            r.NextBytes(b);
            BigInteger v = new BigInteger(b) & (Pow2(bits) - 1);
            return v | Pow2(bits - 1);
        }

        /// <summary> the inputs the coordinator asked for (#2261): bit lengths 0 to 1025, ties with and without a sticky
        /// bit, the carry to the next binade and into overflow, the overflow midpoint, negatives, a seeded sweep </summary>
        internal static List<BigInteger> Inputs()
        {
            var list = new List<BigInteger>();
            var r = new Random(2261);
            foreach (int b in new[] { 1, 2, 52, 53, 54, 55, 63, 64, 65, 66, 127, 128, 129, 1023, 1024, 1025 }) {
                list.Add(Pow2(b - 1));
                list.Add(Pow2(b) - 1);
                for (int k = 0; k < 20; ++k)
                    list.Add(RandomBits(r, b));
            }
            list.Add(BigInteger.Zero);
            // ties: the 53 kept bits m (even and odd), the dropped bits exactly half a unit, with and without a sticky bit
            foreach (int s in new[] { 1, 2, 11, 12, 13, 63, 64, 65, 75, 100, 139, 500, 970 }) {
                foreach (BigInteger m in new[] { Pow2(52), Pow2(52) + 1, Pow2(52) + 2, Pow2(53) - 2, Pow2(53) - 1 }) {
                    BigInteger tie = (m << s) + Pow2(s - 1);
                    list.Add(tie);
                    list.Add(tie - 1);
                    list.Add(tie + 1);
                    if (s >= 3) list.Add(tie + Pow2(s - 3));
                }
            }
            // the carry of m + 1 = 2^53 into the next binade
            foreach (int s in new[] { 1, 11, 64, 500 })
                list.Add(Pow2(53 + s) - 1);
            // the overflow midpoint between double.MaxValue = (2^53 - 1) 2^971 and 2^1024: a tie with an odd m, so it
            // carries into overflow
            BigInteger mid = Pow2(1024) - Pow2(970);
            list.Add(mid - 1); list.Add(mid); list.Add(mid + 1);
            list.Add(Pow2(1024) - 1);
            // the probe's values (docs/research/DOTNET11_COMPATIBILITY_2026-12.md)
            list.Add(Pow2(54) + Pow2(29) + 3);
            list.Add(new BigInteger(11290058456295659L));
            // a seeded sweep of 1 to 17 limbs
            for (int k = 0; k < 4000; ++k)
                list.Add(RandomBits(r, 1 + r.Next(17 * 64 - 30)));
            int n = list.Count;
            for (int i = 0; i < n; ++i)
                list.Add(-list[i]);
            return list;
        }

        // the magnitude of v by hand (LoadN takes at most 8 limbs)
        internal static double FixedToDouble(BigInteger v)
        {
            ulong* buf = stackalloc ulong[20];
            BigInteger m = BigInteger.Abs(v);
            int n = 0;
            while (m.IsZero == false) { buf[n++] = (ulong)(m & ulong.MaxValue); m >>= 64; }
            return FixedArith.ToDouble(new FixedInt(buf, n, v.Sign < 0));
        }

        [Fact]
        public void ToDouble_IsCorrectlyRounded()
        {
            foreach (BigInteger v in Inputs())
                Assert.True(BitConverter.DoubleToInt64Bits(Oracle(v)) == BitConverter.DoubleToInt64Bits(FixedToDouble(v)), "v = " + v);
        }

        [Theory]
        // the probe's normal: 2^54 + 2^29 + 3 is above the midpoint of its unit 4 (truncation gave 2^54 + 2^29)
        [InlineData("18014399046352899", "18014399046352900")]
        // ties to even: 2^53 + 1 -> 2^53, 2^53 + 3 -> 2^53 + 4
        [InlineData("9007199254740993", "9007199254740992")]
        [InlineData("9007199254740995", "9007199254740996")]
        // the tie bit within the top 64 bits, a sticky bit only below them: 2^64 + 2^11 + 1 -> 2^64 + 2^12
        [InlineData("18446744073709553665", "18446744073709555712")]
        // the carry into the next binade: 2^54 - 1 -> 2^54
        [InlineData("18014398509481983", "18014398509481984")]
        // a sticky bit only in the lowest of three limbs: 2^128 + 2^75 + 1 -> 2^128 + 2^76
        [InlineData("340282366920938501242306470388929921025", "340282366920938539021238333346091630592")]
        public void ToDouble_KnownValues(string value, string expected)
        {
            BigInteger v = BigInteger.Parse(value), e = BigInteger.Parse(expected);
            Assert.Equal(e, new BigInteger(FixedToDouble(v)));
            Assert.Equal(-e, new BigInteger(FixedToDouble(-v)));
        }

        [Fact]
        public void ToDouble_OverflowsFromTheMidpoint()
        {
            BigInteger mid = Pow2(1024) - Pow2(970);
            Assert.Equal(double.MaxValue, FixedToDouble(mid - 1));
            Assert.Equal(double.PositiveInfinity, FixedToDouble(mid));
            Assert.Equal(double.NegativeInfinity, FixedToDouble(-mid));
            Assert.Equal(double.PositiveInfinity, FixedToDouble(Pow2(1024) - 1));
            Assert.Equal(double.PositiveInfinity, FixedToDouble(Pow2(1024)));
        }

        // the exact planes of an input triangle (compute_planes's BigInteger code)
        static BigInteger[] ExactPlanes(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)
        {
            BigInteger ux = b.X - a.X, uy = b.Y - a.Y, uz = b.Z - a.Z, vx = c.X - a.X, vy = c.Y - a.Y, vz = c.Z - a.Z;
            BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            var r = new BigInteger[16];
            r[0] = nx; r[1] = ny; r[2] = nz; r[3] = nx * a.X + ny * a.Y + nz * a.Z;
            var corners = new[] { a, b, c };
            for (int k = 0; k < 3; ++k) {
                ExactPoint3 p = corners[k], q = corners[(k + 1) % 3];
                BigInteger dx = q.X - p.X, dy = q.Y - p.Y, dz = q.Z - p.Z;
                BigInteger ex = dy * nz - dz * ny, ey = dz * nx - dx * nz, ez = dx * ny - dy * nx;
                r[4 * k + 4] = ex; r[4 * k + 5] = ey; r[4 * k + 6] = ez; r[4 * k + 7] = ex * p.X + ey * p.Y + ez * p.Z;
            }
            return r;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void PlaneApprox_OfTheProbeTriangle_IsCorrectlyRounded(bool fixedWidth)
        {
            // (0,0,0), (2^27+1,0,0), (0,2^27+3,0): N_z = 2^54 + 2^29 + 3 (times the grid's power of two); the BigInteger and
            // the fixed-width path both gave 2^54 + 2^29 on .NET 10, the BigInteger path 2^54 + 2^29 + 4 on .NET 11
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(134217729, 0, 0));
            m.AppendVertex(new Vector3d(0, 134217731, 0));
            m.AppendTriangle(0, 1, 2);
            var arr = new ExactMeshArrangement(new List<DMesh3> { m }) { FixedWidthPoints = fixedWidth };
            arr.Compute();
            var t = arr.Triangles[0];
            Assert.False(t.Degenerate);
            BigInteger[] exact = ExactPlanes(arr.Exact(t.Corners[0]), arr.Exact(t.Corners[1]), arr.Exact(t.Corners[2]));
            Assert.Equal(t.P.C, exact[2]);
            // N_z = (2^54 + 2^29 + 3) 2^j
            BigInteger nz = exact[2];
            int j = 0;
            while (nz.IsEven) { nz >>= 1; j++; }
            Assert.Equal(Pow2(54) + Pow2(29) + 3, nz);
            Assert.Equal(ExactPoint3.ScaleB(18014399046352900.0, j), t.PlaneApprox[2]);
            for (int i = 0; i < 16; ++i)
                Assert.Equal(BitConverter.DoubleToInt64Bits(Oracle(exact[i])), BitConverter.DoubleToInt64Bits(t.PlaneApprox[i]));
        }
    }
}
