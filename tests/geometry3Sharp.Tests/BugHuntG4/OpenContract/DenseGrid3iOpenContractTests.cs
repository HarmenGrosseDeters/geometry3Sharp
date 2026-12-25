using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class DenseGrid3iOpenContractTests
    {
        [Fact]
        public void S03_Resize_TwoNegativeDimensions_ShouldReject()
        {
            // (-2) * (-3) * 4 == 24 >= 0, so new int[ni * nj * nk] succeeds silently
            // and leaves negative ni/nj with size == 24 and empty Indices().
            Assert.ThrowsAny<Exception>(() => { new DenseGrid3i(-2, -3, 4, 7); });
        }

        [Fact]
        public void S04_Resize_NegativeAndZeroDimension_ShouldReject()
        {
            var g = new DenseGrid3i(2, 2, 2, 1);

            // (-5) * 0 * 3 == 0, so new int[ni * nj * nk] succeeds silently
            // and overwrites the grid with negative ni == -5.
            Assert.ThrowsAny<Exception>(() => g.resize(-5, 0, 3));
        }

        [Fact]
        public void S06_Indexer3D_OutOfBoundsPositiveAxis_ShouldNotAliasValidCell()
        {
            var g = new DenseGrid3i(3, 4, 5, 0);
            g[0, 1, 0] = 11;
            g[0, 0, 1] = 22;

            bool threwI = false;
            try {
                // i == ni (3) is out of bounds for x in [0, 2]; linear index 3 aliases (0, 1, 0).
                g[3, 0, 0] = 99;
            } catch (Exception) {
                threwI = true;
            }
            Assert.Equal(11, g[0, 1, 0]);
            Assert.True(threwI);

            bool threwJ = false;
            try {
                // j == nj (4) is out of bounds for y in [0, 3]; linear index 12 aliases (0, 0, 1).
                g[new Vector3i(0, 4, 0)] = 88;
            } catch (Exception) {
                threwJ = true;
            }
            Assert.Equal(22, g[0, 0, 1]);
            Assert.True(threwJ);
        }

        [Fact]
        public void S07_Indexer3D_NegativeAxisIndex_ShouldNotAliasValidCell()
        {
            var g = new DenseGrid3i(3, 4, 5, 0);
            g[2, 0, 0] = 17;
            g[0, 3, 0] = 29;
            g[0, 0, 0] = 31;

            bool threw = false;
            try {
                // i == -1 is negative; linear index -1 + 3*(1 + 4*0) == 2 aliases (2, 0, 0).
                g[-1, 1, 0] = 77;
            } catch (Exception) {
                threw = true;
            }
            Assert.Equal(17, g[2, 0, 0]);
            Assert.True(threw);

            bool threwVec = false;
            try {
                // j == -1 is negative; linear index 0 + 3*(-1 + 4*1) == 9 aliases (0, 3, 0).
                g[new Vector3i(0, -1, 1)] = 66;
            } catch (Exception) {
                threwVec = true;
            }
            Assert.Equal(29, g[0, 3, 0]);
            Assert.True(threwVec);

            bool threwNegK = false;
            try {
                // k == -1 is negative; linear index 0 + 3*(4 + 4*(-1)) == 0 aliases (0, 0, 0).
                g[0, 4, -1] = 55;
            } catch (Exception) {
                threwNegK = true;
            }
            Assert.Equal(31, g[0, 0, 0]);
            Assert.True(threwNegK);
        }

        [Fact]
        public void S08_Indexer3D_OverflowingZIndex_ShouldNotWrapIntoValidCell()
        {
            var g = new DenseGrid3i(4, 4, 4, 0);
            g[0, 0, 0] = 42;

            bool threw = false;
            try {
                // 0 + 4 * (0 + 4 * (1 << 28)) == 2^32 == 0 in unchecked 32-bit int arithmetic.
                g[0, 0, 1 << 28] = 999;
            } catch (Exception) {
                threw = true;
            }
            Assert.Equal(42, g[0, 0, 0]);
            Assert.True(threw);
        }

        [Fact]
        public void S09_IncrementDecrementAtomic_OutOfBoundsAxis_ShouldNotMutateValidCell()
        {
            var g = new DenseGrid3i(3, 4, 5, 10);

            bool threw = false;
            try {
                g.increment(3, 0, 0);            // aliases (0, 1, 0)
                g.atomic_increment(3, 0, 0);     // aliases (0, 1, 0)
                g.atomic_incdec(3, 0, 0, false); // aliases (0, 1, 0)
                g.decrement(-1, 1, 0);           // aliases (2, 0, 0)
                g.atomic_decrement(-1, 1, 0);    // aliases (2, 0, 0)
                g.atomic_incdec(-1, 1, 0, true); // aliases (2, 0, 0)
            } catch (Exception) {
                threw = true;
            }
            Assert.Equal(10, g[0, 1, 0]);
            Assert.Equal(10, g[2, 0, 0]);
            Assert.True(threw);
        }

        [Fact]
        public void S10_GetSlice_InvalidDimension_ShouldReject()
        {
            var g = new DenseGrid3i(3, 4, 5, 0);

            // Only dimensions 0, 1, 2 exist in a 3D grid; invalid dimension should not silently return Z-slice.
            Assert.ThrowsAny<Exception>(() => { g.get_slice(0, 3); });
            Assert.ThrowsAny<Exception>(() => { g.get_slice(0, -1); });
        }

        [Fact]
        public void S11_InsetIndices_NegativeBorderWidth_ShouldNotYieldOutOfBoundsIndices()
        {
            var g = new DenseGrid3i(3, 4, 5, 0);

            bool threw = false;
            List<Vector3i> indices = null;
            try {
                indices = new List<Vector3i>(g.InsetIndices(-1));
            } catch (Exception) {
                threw = true;
            }
            if (!threw) {
                foreach (Vector3i idx in indices) {
                    Assert.InRange(idx.x, 0, g.ni - 1);
                    Assert.InRange(idx.y, 0, g.nj - 1);
                    Assert.InRange(idx.z, 0, g.nk - 1);
                }
                Assert.True(threw);
            }
        }
    }
}
