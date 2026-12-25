using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class DenseGrid3fOpenContractTests
    {
        [Fact]
        public void S02_ConstructorAndResize_TwoNegativeOrNegativeZeroDimensions_ThrowsInsteadOfNegativeDimensions()
        {
            // (-2) * (-3) * 4 = +24, so new float[24] succeeds silently with negative ni, nj.
            Assert.ThrowsAny<Exception>(() => { new DenseGrid3f(-2, -3, 4, 1.0f); });

            DenseGrid3f g = new DenseGrid3f();
            Assert.ThrowsAny<Exception>(() => { g.resize(-2, -3, 4); });

            // (-2) * 0 * 4 = 0, so new float[0] succeeds silently with negative ni.
            DenseGrid3f gZero = new DenseGrid3f();
            Assert.ThrowsAny<Exception>(() => { gZero.resize(-2, 0, 4); });
        }

        [Fact]
        public void S03_Swap_MismatchedDimensions_DoesNotCorruptGridState()
        {
            DenseGrid3f g1 = new DenseGrid3f(2, 3, 4, 1.0f);
            DenseGrid3f g2 = new DenseGrid3f(3, 4, 5, 2.0f);

            bool threw = false;
            try {
                g1.swap(g2);
            } catch (Exception) {
                threw = true;
            }

            if (threw) {
                Assert.Equal(2, g1.ni);
                Assert.Equal(3, g1.nj);
                Assert.Equal(4, g1.nk);
                Assert.Equal(24, g1.Buffer.Length);
                Assert.Equal(3, g2.ni);
                Assert.Equal(4, g2.nj);
                Assert.Equal(5, g2.nk);
                Assert.Equal(60, g2.Buffer.Length);
            } else {
                Assert.Equal(3, g1.ni);
                Assert.Equal(4, g1.nj);
                Assert.Equal(5, g1.nk);
                Assert.Equal(g1.size, g1.Buffer.Length);
                Assert.Equal(2.0f, g1[2, 3, 4]);

                Assert.Equal(2, g2.ni);
                Assert.Equal(3, g2.nj);
                Assert.Equal(4, g2.nk);
                Assert.Equal(g2.size, g2.Buffer.Length);
                Assert.Equal(1.0f, g2[1, 2, 3]);
            }
        }

        [Fact]
        public void S04_SetMinAndSetMax_OutOfBoundsPerAxisIndices_DoNotCorruptUnrelatedCells()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 10.0f);

            // (3, 0, 0) has x == ni; unchecked index 3 + 3*(0 + 4*0) = 3 aliases (0, 1, 0).
            Assert.ThrowsAny<Exception>(() => {
                Vector3i oobPos = new Vector3i(3, 0, 0);
                g.set_min(ref oobPos, -99.0f);
            });
            Assert.Equal(10.0f, g[0, 1, 0]);

            // (-1, 1, 0) has x < 0; unchecked index -1 + 3*(1 + 4*0) = 2 aliases (2, 0, 0).
            Assert.ThrowsAny<Exception>(() => {
                Vector3i oobNeg = new Vector3i(-1, 1, 0);
                g.set_max(ref oobNeg, 99.0f);
            });
            Assert.Equal(10.0f, g[2, 0, 0]);
        }

        [Fact]
        public void S05_SetMinAndSetMax_NaN_PropagatesConsistently()
        {
            DenseGrid3f gMin = new DenseGrid3f(2, 2, 2, 5.0f);
            Vector3i idx = new Vector3i(1, 0, 1);
            gMin.set_min(ref idx, float.NaN);
            Assert.True(float.IsNaN(gMin[idx]), "Expected set_min with NaN to propagate NaN like Math.Min and DenseGrid2f.set_min.");

            DenseGrid3f gMax = new DenseGrid3f(2, 2, 2, 5.0f);
            gMax.set_max(ref idx, float.NaN);
            Assert.True(float.IsNaN(gMax[idx]), "Expected set_max with NaN to propagate NaN like Math.Max and DenseGrid2f.set_max.");
        }

        [Fact]
        public void S06_Indexers3D_OutOfBoundsPerAxisIndices_DoNotAliasAdjacentCells()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 1.0f);

            // Positive X overflow aliases (0, 1, 0).
            Assert.ThrowsAny<Exception>(() => { g[3, 0, 0] = 99.0f; });
            Assert.Equal(1.0f, g[0, 1, 0]);

            // Negative X aliases (2, 0, 0).
            Assert.ThrowsAny<Exception>(() => { g[-1, 1, 0] = 88.0f; });
            Assert.Equal(1.0f, g[2, 0, 0]);

            // Positive Y overflow aliases (0, 0, 1).
            Assert.ThrowsAny<Exception>(() => { g[0, 4, 0] = 77.0f; });
            Assert.Equal(1.0f, g[0, 0, 1]);

            // Negative Y aliases (0, 3, 0).
            Assert.ThrowsAny<Exception>(() => { g[0, -1, 1] = 66.0f; });
            Assert.Equal(1.0f, g[0, 3, 0]);

            // Vector3i indexer aliases the same way.
            Assert.ThrowsAny<Exception>(() => { g[new Vector3i(3, 0, 0)] = 55.0f; });
            Assert.Equal(1.0f, g[0, 1, 0]);

            Assert.ThrowsAny<Exception>(() => {
                float val = g[new Vector3i(-1, 1, 0)];
                GC.KeepAlive(val);
            });
        }

        [Fact]
        public void S07_Indexers3D_OverflowingAxisIndex_DoesNotWrapIntoValidSlot()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 1.0f);

            // nj = 4, k = 1 << 30 -> nj * k wraps in int32 to 0, aliasing (0, 0, 0).
            int wrappingK = 1 << 30;
            Assert.ThrowsAny<Exception>(() => { g[0, 0, wrappingK] = 999.0f; });
            Assert.Equal(1.0f, g[0, 0, 0]);

            Assert.ThrowsAny<Exception>(() => { g[new Vector3i(0, 0, wrappingK)] = 888.0f; });
            Assert.Equal(1.0f, g[0, 0, 0]);
        }

        [Fact]
        public void S08_GetXPair_BoundaryOrNegativeI0_DoesNotReadAcrossRowBoundary()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 0.0f);
            for (int k = 0; k < 5; ++k)
                for (int j = 0; j < 4; ++j)
                    for (int i = 0; i < 3; ++i)
                        g[i, j, k] = i + 10 * j + 100 * k;

            // i0 == ni - 1: i0 + 1 == ni is out of bounds in X; reads (0, 1, 0) instead of throwing.
            Assert.ThrowsAny<Exception>(() => {
                float a, b;
                g.get_x_pair(2, 0, 0, out a, out b);
            });
            Assert.ThrowsAny<Exception>(() => {
                double a, b;
                g.get_x_pair(2, 0, 0, out a, out b);
            });

            // i0 == -1 with j == 1: reads (2, 0, 0) and (0, 1, 0) instead of throwing.
            Assert.ThrowsAny<Exception>(() => {
                double a, b;
                g.get_x_pair(-1, 1, 0, out a, out b);
            });
        }

        [Fact]
        public void S09_GetSlice_InvalidDimension_ThrowsInsteadOfReturningZSlice()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 2.0f);

            Assert.ThrowsAny<Exception>(() => { g.get_slice(0, 3); });
            Assert.ThrowsAny<Exception>(() => { g.get_slice(0, -1); });
        }

        [Fact]
        public void S10_SetSlice_InvalidDimension_ThrowsWithoutMutatingZSlice()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 1.0f);
            DenseGrid2f slice = new DenseGrid2f(3, 4, 99.0f);

            Assert.ThrowsAny<Exception>(() => { g.set_slice(slice, 0, 3); });
            Assert.Equal(1.0f, g[0, 0, 0]);
            Assert.Equal(1.0f, g[2, 3, 0]);

            Assert.ThrowsAny<Exception>(() => { g.set_slice(slice, 0, -1); });
            Assert.Equal(1.0f, g[0, 0, 0]);
            Assert.Equal(1.0f, g[2, 3, 0]);
        }

        [Fact]
        public void S11_SetSlice_OutOfBoundsSliceIndex_ThrowsWithoutPartialCorruption()
        {
            // Case A: dimension 0, slice_i == ni (3) overwrites 19 cells in slice i=0 before throwing at the last cell.
            DenseGrid3f g0 = new DenseGrid3f(3, 4, 5, 1.0f);
            DenseGrid2f sliceX = new DenseGrid2f(4, 5, 99.0f);
            Assert.ThrowsAny<Exception>(() => { g0.set_slice(sliceX, 3, 0); });
            for (int idx = 0; idx < g0.Buffer.Length; ++idx)
                Assert.Equal(1.0f, g0.Buffer[idx]);

            // Case B: dimension 1, slice_i == nj (4) overwrites 12 cells in slice j=0 before throwing.
            DenseGrid3f g1 = new DenseGrid3f(3, 4, 5, 1.0f);
            DenseGrid2f sliceY = new DenseGrid2f(3, 5, 99.0f);
            Assert.ThrowsAny<Exception>(() => { g1.set_slice(sliceY, 4, 1); });
            for (int idx = 0; idx < g1.Buffer.Length; ++idx)
                Assert.Equal(1.0f, g1.Buffer[idx]);

            // Case C: dimension 2, overflowing slice_i wraps ni * nj * slice_i to 0 and silently overwrites k=0.
            DenseGrid3f g2 = new DenseGrid3f(2, 2, 3, 1.0f);
            DenseGrid2f sliceZ = new DenseGrid2f(2, 2, 99.0f);
            Assert.ThrowsAny<Exception>(() => { g2.set_slice(sliceZ, 1 << 30, 2); });
            for (int idx = 0; idx < g2.Buffer.Length; ++idx)
                Assert.Equal(1.0f, g2.Buffer[idx]);
        }

        [Fact]
        public void S12_SetSlice_MismatchedSliceDimensions_ThrowsWithoutSilentTruncationOrCorruption()
        {
            // Dimension 2 of a 3x4x5 grid expects a 3x4 DenseGrid2f slice.
            DenseGrid3f gLarger = new DenseGrid3f(3, 4, 5, 1.0f);
            DenseGrid2f larger = new DenseGrid2f(4, 5, 77.0f);
            Assert.ThrowsAny<Exception>(() => { gLarger.set_slice(larger, 0, 2); });
            Assert.Equal(1.0f, gLarger[0, 0, 0]);

            // Same element count (12) but wrong shape (2x6 instead of 3x4): silently scrambles rows.
            DenseGrid3f gWrongShape = new DenseGrid3f(3, 4, 5, 1.0f);
            DenseGrid2f wrongShape = new DenseGrid2f(2, 6, 88.0f);
            Assert.ThrowsAny<Exception>(() => { gWrongShape.set_slice(wrongShape, 0, 2); });
            Assert.Equal(1.0f, gWrongShape[0, 0, 0]);

            // Smaller slice (2x2): partially mutates the grid before throwing.
            DenseGrid3f gSmaller = new DenseGrid3f(3, 4, 5, 1.0f);
            DenseGrid2f smaller = new DenseGrid2f(2, 2, 66.0f);
            Assert.ThrowsAny<Exception>(() => { gSmaller.set_slice(smaller, 0, 2); });
            for (int idx = 0; idx < gSmaller.Buffer.Length; ++idx)
                Assert.Equal(1.0f, gSmaller.Buffer[idx]);
        }

        [Fact]
        public void S13_InsetIndices_NegativeBorderWidth_ThrowsInsteadOfYieldingOutOfBoundsIndices()
        {
            DenseGrid3f g = new DenseGrid3f(3, 4, 5, 0.0f);
            bool threw = false;
            List<Vector3i> yielded = new List<Vector3i>();
            try {
                foreach (Vector3i idx in g.InsetIndices(-1))
                    yielded.Add(idx);
            } catch (Exception) {
                threw = true;
            }

            if (!threw) {
                AxisAlignedBox3i validBounds = g.BoundsInclusive;
                foreach (Vector3i idx in yielded)
                    Assert.True(validBounds.Contains(idx), "InsetIndices(-1) yielded out-of-bounds index " + idx.ToString());
            }
        }
    }
}
