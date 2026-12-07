using System;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactPoint3.ToDoubleNearest (issue #2261): BigInteger -> double rounded to nearest, ties to even, infinite from the
    /// midpoint between double.MaxValue and 2^1024 on, the same bits on every runtime; against the independent correctly
    /// rounded quotient ToDoubleRounded(v, 1, 0) (#1410), against FixedArith.ToDouble of the same value, and against the
    /// runtime conversion (equal on .NET 11, the truncation on .NET 10 and .NET Framework).
    /// </summary>
    public class ExactPoint3ToDoubleRoundingTestsNearest
    {
        static long Bits(double x) { return BitConverter.DoubleToInt64Bits(x); }

        static double Oracle(BigInteger v)
        {
            return v.IsZero ? 0.0 : ExactPoint3.ToDoubleRounded(v, BigInteger.One, 0);
        }

        [Fact]
        public void EqualsTheOracle_AndTheFixedWidthPath()
        {
            int n = 0;
            foreach (BigInteger v in ExactPlanesFixedWidthTestsRounding.Inputs()) {
                double d = ExactPoint3.ToDoubleNearest(v);
                Assert.True(Bits(Oracle(v)) == Bits(d), "v = " + v);
                Assert.True(Bits(ExactPlanesFixedWidthTestsRounding.FixedToDouble(v)) == Bits(d), "fixed width, v = " + v);
                n++;
            }
            Assert.True(n > 8000);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(52)]
        [InlineData(53)]
        [InlineData(54)]
        [InlineData(63)]
        [InlineData(64)]
        [InlineData(65)]
        [InlineData(1023)]
        [InlineData(1024)]
        [InlineData(1025)]
        public void BitLengths_EqualTheOracle(int bits)
        {
            var r = new Random(bits);
            for (int k = 0; k < 200; ++k) {
                BigInteger v = BigInteger.Zero;
                if (bits > 0) {
                    var b = new byte[bits / 8 + 1];
                    r.NextBytes(b);
                    v = (new BigInteger(b) & ((BigInteger.One << bits) - 1)) | (BigInteger.One << (bits - 1));
                }
                if (k % 2 == 1) v = -v;
                Assert.Equal(Bits(Oracle(v)), Bits(ExactPoint3.ToDoubleNearest(v)));
            }
        }

        [Fact]
        public void TiesToEven_Sticky_Carry_Overflow()
        {
            BigInteger two53 = BigInteger.One << 53;
            Assert.Equal(9007199254740992.0, ExactPoint3.ToDoubleNearest(two53 + 1));          // tie, even below
            Assert.Equal(9007199254740996.0, ExactPoint3.ToDoubleNearest(two53 + 3));          // tie, even above
            Assert.Equal(-9007199254740996.0, ExactPoint3.ToDoubleNearest(-(two53 + 3)));
            // the tie bit in the top 64 bits, the sticky bit below them
            BigInteger two64 = BigInteger.One << 64;
            Assert.Equal(18446744073709551616.0, ExactPoint3.ToDoubleNearest(two64 + 2048));
            Assert.Equal(18446744073709555712.0, ExactPoint3.ToDoubleNearest(two64 + 2048 + 1));
            Assert.Equal(18014398509481984.0, ExactPoint3.ToDoubleNearest((BigInteger.One << 54) - 1));   // carry
            BigInteger mid = (BigInteger.One << 1024) - (BigInteger.One << 970);
            Assert.Equal(double.MaxValue, ExactPoint3.ToDoubleNearest(mid - 1));
            Assert.Equal(double.PositiveInfinity, ExactPoint3.ToDoubleNearest(mid));
            Assert.Equal(double.NegativeInfinity, ExactPoint3.ToDoubleNearest(-mid));
            Assert.Equal(double.PositiveInfinity, ExactPoint3.ToDoubleNearest((BigInteger.One << 1024) - 1));
            Assert.Equal(double.NegativeInfinity, ExactPoint3.ToDoubleNearest(-(BigInteger.One << 1025)));
            Assert.Equal(0L, Bits(ExactPoint3.ToDoubleNearest(BigInteger.Zero)));
        }

        // the truncation toward zero of v to a double (.NET 10 and .NET Framework), from the rounded value
        static double Truncated(BigInteger v)
        {
            double rn = Oracle(v);
            BigInteger a = BigInteger.Abs(v);
            if (double.IsInfinity(rn))
                return a >= (BigInteger.One << 1024) ? rn : (v.Sign < 0 ? -double.MaxValue : double.MaxValue);
            if (new BigInteger(Math.Abs(rn)) > a)
                return BitConverter.Int64BitsToDouble(Bits(rn) - 1);       // one ulp toward zero (same sign)
            return rn;
        }

        [Fact]
        public void RuntimeConversion_IsThisOnNet11_TheTruncationBefore()
        {
            // on .NET 11 and later the runtime conversion is correctly rounded (Microsoft's compatibility note): the same
            // bits; .NET 10 and .NET Framework 4.8 truncate. The .NET 11 leg of CI (PR 2 of the plan) runs the first branch
            bool net11 = Environment.Version.Major >= 11 && System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription.StartsWith(".NET Framework") == false;
            foreach (BigInteger v in ExactPlanesFixedWidthTestsRounding.Inputs()) {
                double expected = net11 ? ExactPoint3.ToDoubleNearest(v) : Truncated(v);
                Assert.True(Bits(expected) == Bits((double)v), "v = " + v);
            }
        }

        [Fact]
        public void Invariance_PowerOfTwoScales()
        {
            // round to nearest commutes with 2^k (no overflow): v 2^k gives the bits of v times 2^k; so does ApproxVector3d
            var r = new Random(7);
            foreach (BigInteger v in ExactPlanesFixedWidthTestsRounding.Inputs()) {
                int k = r.Next(0, 200);
                double d = ExactPoint3.ToDoubleNearest(v), s = ExactPoint3.ToDoubleNearest(v << k);
                double expected = ExactPoint3.ScaleB(d, k);
                if (double.IsInfinity(expected) == false && double.IsInfinity(d) == false)
                    Assert.Equal(Bits(expected), Bits(s));
            }
            var p = ExactPoint3.Create(new BigInteger(11290058456295659L), (BigInteger.One << 60) + 12345, -(BigInteger.One << 70) - 7, new BigInteger(3));
            foreach (int k in new[] { 1, 10, 52, 53, 200 }) {
                var q = ExactPoint3.Create(p.X << k, p.Y << k, p.Z << k, p.W);
                Vector3d a = p.ApproxVector3d(), b = q.ApproxVector3d();
                for (int i = 0; i < 3; ++i)
                    Assert.Equal(Bits(ExactPoint3.ScaleB(a[i], k)), Bits(b[i]));
            }
        }
    }
}
