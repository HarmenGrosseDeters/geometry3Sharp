using System;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactPoint3.ApproxVector3d converts X, Y, Z and W rounded to nearest, ties to even (issue #2261: the same bits on
    /// every runtime, the semantics of (double)BigInteger on .NET 11), then divides: each coordinate is RN(RN(X) / RN(W)),
    /// within 3.01 * 2^-53 of X / W relative (the documented bound is 4 * 2^-52). Before #2261 X and W were truncated
    /// toward zero on .NET 10 and .NET Framework and rounded on .NET 11, so the bits depended on the runtime.
    /// Only existing members: these tests fail on the old code.
    /// </summary>
    public class ExactPoint3ConversionTestsApprox
    {
        static double Oracle(BigInteger v)
        {
            return v.IsZero ? 0.0 : ExactPoint3.ToDoubleRounded(v, BigInteger.One, 0);
        }

        static bool Safe(double v) { return double.IsInfinity(v) == false && double.IsNaN(v) == false && Math.Abs(v) > 1e-290; }

        static (BigInteger n, BigInteger d) FromDouble(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0; int e = (int)((bits >> 52) & 0x7FF); long m = bits & 0xFFFFFFFFFFFFFL;
            if (e == 0) e = 1; else m |= 1L << 52;
            e -= 1075;
            BigInteger n = m; if (neg) n = -n;
            return e >= 0 ? (n << e, BigInteger.One) : (n, BigInteger.One << -e);
        }

        [Fact]
        public void ProbePoint_TakesTheRoundedConversion()
        {
            // docs/research/DOTNET11_COMPATIBILITY_2026-12.md: .NET 10 gave 0x432abd7fb7da9b47, .NET 11 0x432abd7fb7da9b48
            var p = ExactPoint3.Create(new BigInteger(11290058456295659L), BigInteger.One, BigInteger.One, new BigInteger(3));
            Assert.Equal(0x432abd7fb7da9b48L, BitConverter.DoubleToInt64Bits(p.ApproxVector3d().x));
            Assert.Equal(0x432abd7fb7da9b47L, BitConverter.DoubleToInt64Bits(p.ToVector3d().x));
        }

        static BigInteger RandomValue(Random r, int bits)
        {
            var b = new byte[bits / 8 + 2];
            r.NextBytes(b);
            b[b.Length - 1] = 0;
            BigInteger v = (new BigInteger(b) >> (8 * b.Length - 8 - bits)) | BigInteger.One;
            return (r.Next(2) == 0) ? -v : v;
        }

        [Fact]
        public void Approx_IsTheQuotientOfTheRoundedValues_WithinItsBound()
        {
            var r = new Random(2261);
            int fast = 0;
            for (int k = 0; k < 20000; ++k) {
                int wb = 1 + r.Next(k % 4 == 0 ? 900 : 120);
                BigInteger w = BigInteger.Abs(RandomValue(r, wb));
                BigInteger[] c = { RandomValue(r, 1 + r.Next(wb + 100)), RandomValue(r, 54 + r.Next(80)), (k % 5 == 0) ? BigInteger.Zero : RandomValue(r, 1 + r.Next(200)) };
                var p = ExactPoint3.Create(c[0], c[1], c[2], w);
                Vector3d a = p.ApproxVector3d();
                double rw = Oracle(p.W);
                double[] e = { Oracle(p.X) / rw, Oracle(p.Y) / rw, Oracle(p.Z) / rw };
                if (Safe(rw) == false || Array.Exists(e, x => x != 0 && Safe(x) == false))
                    continue;           // (the correctly rounded ToVector3d path)
                fast++;
                BigInteger[] exact = { p.X, p.Y, p.Z };
                for (int i = 0; i < 3; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(e[i]), BitConverter.DoubleToInt64Bits(a[i]));
                    // |a - X / W| <= 3.01 * 2^-53 |X / W|  <=>  |a_n W - X a_d| 2^53 100 <= 301 |X| a_d
                    var (an, ad) = FromDouble(a[i]);
                    BigInteger lhs = BigInteger.Abs(an * p.W - exact[i] * ad) * 100 << 53;
                    Assert.True(lhs <= 301 * BigInteger.Abs(exact[i]) * ad, "coordinate " + i + " of " + p.X + ", " + p.Y + ", " + p.Z + " / " + p.W);
                }
            }
            Assert.True(fast > 15000);
        }
    }
}
