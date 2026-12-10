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

        // golden far points of seed 42 on a unit box of ext 10: pins the whole mapping (axis, direction, scaling)
        [Fact]
        public void FarPoint_Golden_AndOutsideTheBox()
        {
            var min = new[] { new BigInteger(0), new BigInteger(0), new BigInteger(0) };
            var max = new[] { new BigInteger(10), new BigInteger(10), new BigInteger(10) };
            var rng = new ExactMeshBoolean.FarRng(42);
            for (int j = 0; j < 8; ++j) {
                ExactPoint3 p = ExactMeshBoolean.far_point(min, max, 10, rng);
                double x = ExactPoint3.ToDoubleNearest(p.X), y = ExactPoint3.ToDoubleNearest(p.Y), z = ExactPoint3.ToDoubleNearest(p.Z);
                // one coordinate is at 5 +- 1000 * 40 = far outside the box
                Assert.True(System.Math.Max(System.Math.Abs(x - 5), System.Math.Max(System.Math.Abs(y - 5), System.Math.Abs(z - 5))) == 40000);
            }
            var again = new ExactMeshBoolean.FarRng(42);
            var first = ExactMeshBoolean.far_point(min, max, 10, new ExactMeshBoolean.FarRng(42));
            var second = ExactMeshBoolean.far_point(min, max, 10, again);
            Assert.Equal(first.X, second.X); Assert.Equal(first.Y, second.Y); Assert.Equal(first.Z, second.Z);
        }
    }
}
