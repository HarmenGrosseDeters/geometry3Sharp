// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2266 option B: the far points of the Boolean's rays come from the library's own SplitMix64 (FarRng), not from the
    /// BCL Random, so they are a function of the seed alone on every runtime. Golden values pin the sequence.
    /// </summary>
    public class ExactMeshBooleanTestsFarRng
    {
        // SplitMix64 reference outputs for state 0 (Vigna's reference implementation): the first call's state is 0 + gamma
        [Fact]
        public void Sequence_IsSplitMix64()
        {
            var r = new ExactMeshBoolean.FarRng(0);
            // Next(n) = output % n; the reference outputs of seed 0 are E220A8397B1DCDAF, 6E789E6AA1B965F4, 06C45D188009454F
            Assert.Equal((int)(0xE220A8397B1DCDAFUL % 1000003UL), r.Next(1000003));
            Assert.Equal((int)(0x6E789E6AA1B965F4UL % 1000003UL), r.Next(1000003));
            Assert.Equal((int)(0x06C45D188009454FUL % 1000003UL), r.Next(1000003));
        }

        [Fact]
        public void Next_StaysInRange_AndNegativeSeedsWork()
        {
            foreach (int seed in new[] { 0, 1, -1, int.MinValue, int.MaxValue, unchecked(1000003 * 7919) }) {
                var r = new ExactMeshBoolean.FarRng(seed);
                for (int i = 0; i < 2000; ++i) {
                    int a = r.Next(3), b = r.Next(-1000, 1001), c = r.Next(2);
                    Assert.InRange(a, 0, 2);
                    Assert.InRange(b, -1000, 1000);
                    Assert.InRange(c, 0, 1);
                }
            }
        }

        [Fact]
        public void SameSeed_SameSequence_DifferentSeed_Differs()
        {
            var a = new ExactMeshBoolean.FarRng(12345);
            var b = new ExactMeshBoolean.FarRng(12345);
            var c = new ExactMeshBoolean.FarRng(12346);
            bool differs = false;
            for (int i = 0; i < 64; ++i) {
                int x = a.Next(1 << 30);
                Assert.Equal(x, b.Next(1 << 30));
                differs |= x != c.Next(1 << 30);
            }
            Assert.True(differs);
        }

        // golden far points of seed 42 on the box 0 .. 10 (ext 10): pins the whole mapping (axis, direction range, scaling)
        // (values from an independent Python SplitMix64: 5 + 40 * direction)
        [Fact]
        public void FarPoint_Golden_PinsTheCoordinates()
        {
            var min = new[] { BigInteger.Zero, BigInteger.Zero, BigInteger.Zero };
            var max = new[] { new BigInteger(10), new BigInteger(10), new BigInteger(10) };
            long[][] expected = {
                new long[] { 35525, -39995, -17195 }, new long[] { -39995, -1755, 11045 },
                new long[] { -5275, -33435, -39995 }, new long[] { 7005, -5195, -39995 },
                new long[] { -39995, 6565, -26635 }, new long[] { 40005, 27725, 32765 },
                new long[] { 30005, 40005, 8285 }, new long[] { 23805, -39995, 965 } };
            var rng = new ExactMeshBoolean.FarRng(42);
            foreach (long[] e in expected) {
                ExactPoint3 p = ExactMeshBoolean.far_point(min, max, 10, rng);
                Assert.Equal(e[0], (long)ExactPoint3.ToDoubleNearest(p.X));
                Assert.Equal(e[1], (long)ExactPoint3.ToDoubleNearest(p.Y));
                Assert.Equal(e[2], (long)ExactPoint3.ToDoubleNearest(p.Z));
            }
        }

        // negative seeds are sign-extended (an unsigned cast would change them); Next(lo, hi) reaches hi - 1 (outputs of an independent implementation)
        [Fact]
        public void NegativeSeeds_AndRangeForm_Golden()
        {
            var a = new ExactMeshBoolean.FarRng(-1);
            Assert.Equal(new[] { 55612, 227269, 60467, 828432 }, new[] { a.Next(1000003), a.Next(1000003), a.Next(1000003), a.Next(1000003) });
            Assert.Equal(new[] { 968, 195, 726, 550 }, new[] { a.Next(-1000, 1001), a.Next(-1000, 1001), a.Next(-1000, 1001), a.Next(-1000, 1001) });
            var b = new ExactMeshBoolean.FarRng(int.MinValue);
            Assert.Equal(new[] { 631752, 179440, 300379, 291118 }, new[] { b.Next(1000003), b.Next(1000003), b.Next(1000003), b.Next(1000003) });
            Assert.Equal(new[] { -627, 986, 197, -913 }, new[] { b.Next(-1000, 1001), b.Next(-1000, 1001), b.Next(-1000, 1001), b.Next(-1000, 1001) });
            // the upper end of the range: with 1001 values, 5000 draws reach both -1000 and 1000
            var c = new ExactMeshBoolean.FarRng(7);
            int lo = 0, hi = 0;
            for (int i = 0; i < 20000; ++i) { int v = c.Next(-1000, 1001); if (v == -1000) lo++; if (v == 1000) hi++; }
            Assert.True(lo > 0 && hi > 0);
        }
    }
}
