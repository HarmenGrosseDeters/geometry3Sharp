using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Issue #2261: the kernel's BigInteger -> double conversions are correctly rounded (nearest, ties to even) on
    /// every runtime, as .NET 11 converts; .NET 10 and .NET Framework 4.8 truncate. These tests use only API that
    /// existed before the change (FixedArith.ToDouble, FixedArith.TrianglePlanes, ExactMeshArrangement's PlaneApprox,
    /// ExactPoint3.ApproxVector3d) and fail on the truncating code. The reference is the correctly rounded
    /// ExactPoint3.ToDoubleRounded(v, 1, 0) (#1410).
    /// </summary>
    public unsafe class BigIntegerToDoubleRoundingTests
    {
        static long Bits(double d) => BitConverter.DoubleToInt64Bits(d);
        static double Oracle(BigInteger v) => ExactPoint3.ToDoubleRounded(v, BigInteger.One, 0);
        static BigInteger Pow2(int k) => BigInteger.One << k;

        // the magnitude of v into limbs (no size limit, unlike LoadN)
        static FixedInt Limbs(BigInteger v, ulong* buf, int capacity)
        {
            BigInteger m = BigInteger.Abs(v);
            int n = 0;
            while (m.IsZero == false) {
                Assert.True(n < capacity);
                buf[n++] = (ulong)(m & ulong.MaxValue);
                m >>= 64;
            }
            return new FixedInt(buf, n, v.Sign < 0);
        }

        [Fact]
        public void FixedArithToDouble_RoundsToNearest_TiesToEven()
        {
            ulong* buf = stackalloc ulong[20];
            var cases = new List<BigInteger> {
                // the probe's N_z: 2^54 + 2^29 + 3 is 3/4 of an ulp (4) above 2^54 + 2^29: nearest is + 4, truncation gives + 0
                Pow2(54) + Pow2(29) + 3,
                Pow2(53) + 1, Pow2(53) + 3, Pow2(54) - 1, Pow2(64) - 1,
                // a tie in the top 64 bits with the only other bit two limbs below (lz > 0, lz = 0), or in the next limb
                // below the top 64 bits (2^128 + 2^75 + 2^64: n = 129, lz = 63, t = bits 65 .. 128, so bit 64, the lowest of limb 1, is the sticky bit)
                Pow2(150) + Pow2(97) + 1, Pow2(191) + Pow2(138) + 1, Pow2(191) + Pow2(138), Pow2(128) + Pow2(75) + Pow2(64),
                Pow2(1024) - Pow2(970), Pow2(1024) - Pow2(970) - 1,
            };
            foreach (BigInteger c in cases.ToArray())
                cases.Add(-c);
            foreach (BigInteger v in cases)
                Assert.Equal(Bits(Oracle(v)), Bits(FixedArith.ToDouble(Limbs(v, buf, 20))));
            // (2^54 + 2^29 + 4 is a double: the cast of it is exact on every runtime)
            Assert.Equal(Bits((double)(Pow2(54) + Pow2(29) + 4)), Bits(FixedArith.ToDouble(Limbs(Pow2(54) + Pow2(29) + 3, buf, 20))));
        }

        [Fact]
        public void FixedArithToDouble_RandomLimbs_EqualTheOracle()
        {
            // 1 to 17 limbs; a third of the values are put on a tie of the top 64 bits (with and without bits below)
            var r = new Random(2261);
            ulong* buf = stackalloc ulong[20];
            var bytes = new byte[17 * 8 + 1];
            int ties = 0;
            for (int k = 0; k < 20000; ++k) {
                int limbs = 1 + r.Next(17);
                r.NextBytes(bytes);
                bytes[limbs * 8] = 0;
                var part = new byte[limbs * 8 + 1];
                Array.Copy(bytes, part, part.Length);
                BigInteger v = new BigInteger(part) >> r.Next(0, 64);
                if (v.IsZero) continue;
                long n = ExactPoint3.BitLength(v);
                if (k % 3 == 0 && n > 54) {
                    // round bit 1, the 10 bits under it 0; the bits below the top 64 random or cleared
                    int unit = (int)(n - 53);
                    v = ((v >> unit) << unit) + Pow2(unit - 1);
                    if (n > 64 && r.Next(2) == 0)
                        v += RandomBelow(r, (int)(n - 64));      // the sticky bits: only below the top 64
                    ties++;
                }
                if (r.Next(2) == 0) v = -v;
                Assert.Equal(Bits(Oracle(v)), Bits(FixedArith.ToDouble(Limbs(v, buf, 20))));
            }
            Assert.True(ties > 5000);
        }

        [Fact]
        public void TrianglePlanes_ProbeTriangle_NzRoundedToNearest()
        {
            // the .NET 11 probe's triangle (0, 0, 0), (2^27 + 1, 0, 0), (0, 2^27 + 3, 0): N = (0, 0, 2^54 + 2^29 + 3)
            ExactPoint3 a = ExactPoint3.FromInteger(0, 0, 0), b = ExactPoint3.FromInteger(Pow2(27) + 1, 0, 0),
                c = ExactPoint3.FromInteger(0, Pow2(27) + 3, 0);
            FixedPoint3 fa, fb, fc;
            Assert.True(FixedPoint3.TryCreate(a, out fa));
            Assert.True(FixedPoint3.TryCreate(b, out fb));
            Assert.True(FixedPoint3.TryCreate(c, out fc));
            var approx = new double[16];
            BigInteger nx, ny, nz, d;
            int axis, sign;
            FixedArith.TrianglePlanes(ref fa, ref fb, ref fc, approx, out nx, out ny, out nz, out d, out axis, out sign);
            Assert.Equal(Pow2(54) + Pow2(29) + 3, nz);
            Assert.Equal(Bits((double)(Pow2(54) + Pow2(29) + 4)), Bits(approx[2]));
            for (int i = 0; i < 16; ++i)
                Assert.True(Bits(approx[i]) == Bits(Oracle(TrianglePlaneValue(a, b, c, i))), "approx " + i);
        }

        // the 16 values of TrianglePlanes: N, D, then E_k, F_k of the three edges
        static BigInteger TrianglePlaneValue(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, int i)
        {
            BigInteger ux = b.X - a.X, uy = b.Y - a.Y, uz = b.Z - a.Z, vx = c.X - a.X, vy = c.Y - a.Y, vz = c.Z - a.Z;
            BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            var vals = new List<BigInteger> { nx, ny, nz, nx * a.X + ny * a.Y + nz * a.Z };
            var cs = new[] { a, b, c };
            for (int k = 0; k < 3; ++k) {
                ExactPoint3 p = cs[k], q = cs[(k + 1) % 3];
                BigInteger dx = q.X - p.X, dy = q.Y - p.Y, dz = q.Z - p.Z;
                BigInteger ex = dy * nz - dz * ny, ey = dz * nx - dx * nz, ez = dx * ny - dy * nx;
                vals.Add(ex); vals.Add(ey); vals.Add(ez); vals.Add(ex * p.X + ey * p.Y + ez * p.Z);
            }
            return vals[i];
        }

        [Fact]
        public void ArrangementPlaneApprox_ProbeTriangle_EqualsTheOracle()
        {
            // the same triangle through ExactMeshArrangement (its plane cache: the fixed-width path, and the BigInteger
            // path for corners beyond it, both correctly rounded now)
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(134217729, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 134217731, 0));
            mesh.AppendTriangle(v0, v1, v2);
            var arr = new ExactMeshArrangement(new List<DMesh3> { mesh });
            arr.Compute();
            ExactMeshArrangement.InputTriangle t = arr.Triangles[0];
            BigInteger nz = t.NZ;
            // (the grid may scale the coordinates by 2^s: N_z = (2^54 + 2^29 + 3) 2^2s)
            BigInteger rem, q = BigInteger.DivRem(BigInteger.Abs(nz), Pow2(54) + Pow2(29) + 3, out rem);
            Assert.True(rem.IsZero && q.Sign > 0 && (q & (q - 1)).IsZero);
            Assert.Equal(Bits((double)((Pow2(54) + Pow2(29) + 4) * q)), Bits(Math.Abs(t.PlaneApprox[2])));
            double[] pa = t.PlaneApprox;
            ExactMeshArrangement.Plane p = t.P;
            Assert.Equal(Bits(Oracle(p.A)), Bits(pa[0]));
            Assert.Equal(Bits(Oracle(p.B)), Bits(pa[1]));
            Assert.Equal(Bits(Oracle(p.C)), Bits(pa[2]));
            Assert.Equal(Bits(Oracle(p.D)), Bits(pa[3]));
            for (int k = 0; k < 3; ++k) {
                ExactMeshArrangement.Plane e = t.EdgePlanes[k];
                Assert.Equal(Bits(Oracle(e.A)), Bits(pa[4 * k + 4]));
                Assert.Equal(Bits(Oracle(e.B)), Bits(pa[4 * k + 5]));
                Assert.Equal(Bits(Oracle(e.C)), Bits(pa[4 * k + 6]));
                Assert.Equal(Bits(Oracle(e.D)), Bits(pa[4 * k + 7]));
            }
        }

        [Fact]
        public void ApproxVector3d_ConvertsXAndWToNearest()
        {
            // the probe's point 11290058456295659 / 3: X has 54 bits and is odd, so truncation and nearest differ
            ExactPoint3 p = ExactPoint3.Create(BigInteger.Parse("11290058456295659"), 1, 1, 3);
            Vector3d a = p.ApproxVector3d();
            Assert.Equal(Bits(Oracle(p.X) / Oracle(p.W)), Bits(a.x));
            Assert.Equal(0x432abd7fb7da9b48L, Bits(a.x));
            // random points: each coordinate is RN(X) / RN(W), within the documented 4 * 2^-52 of the exact quotient
            var r = new Random(7);
            for (int k = 0; k < 2000; ++k) {
                BigInteger w = BigInteger.Abs(RandomBig(r, 1 + r.Next(300))) + 1;
                BigInteger x = RandomBig(r, 1 + r.Next(300)), y = RandomBig(r, 1 + r.Next(300)), z = RandomBig(r, 1 + r.Next(300));
                ExactPoint3 q = ExactPoint3.Create(x, y, z, w);
                Vector3d v = q.ApproxVector3d(), e = q.ToVector3d();
                double rw = Oracle(q.W);
                if (Math.Abs(Oracle(q.X) / rw) > 1e-290)
                    Assert.Equal(Bits(Oracle(q.X) / rw), Bits(v.x));
                for (int i = 0; i < 3; ++i)
                    Assert.True(Math.Abs(v[i] - e[i]) <= 4 * Math.Pow(2, -52) * Math.Abs(e[i]) + 4.9e-324, "coordinate " + i);
            }
        }

        static BigInteger RandomBelow(Random r, int bits)
        {
            var b = new byte[bits / 8 + 2];
            r.NextBytes(b);
            b[b.Length - 1] = 0;
            return new BigInteger(b) % Pow2(bits);
        }

        static BigInteger RandomBig(Random r, int bits)
        {
            var b = new byte[bits / 8 + 2];
            r.NextBytes(b);
            b[b.Length - 1] = 0;
            BigInteger v = new BigInteger(b) >> (8 * b.Length - 8 - bits);
            return r.Next(2) == 0 ? v : -v;
        }
    }
}
