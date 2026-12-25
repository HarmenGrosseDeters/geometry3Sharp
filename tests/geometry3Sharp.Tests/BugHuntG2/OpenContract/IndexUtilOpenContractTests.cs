using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class IndexUtilOpenContractTests
    {
        [Fact]
        public void OrientTriEdge_DegenerateTriangleSelfLoopEdge_IsIdempotentAndDoesNotReportSwap()
        {
            // In degenerate triangle (1, 0, 1), (1, 1) is already an ordered edge (c -> a)
            // and a == b, so no swap is needed. Calling orient_tri_edge should return false
            // (matching its cyclic shifts (1, 1, 0) and (0, 1, 1)).
            Index3i tri = new Index3i(1, 0, 1);
            int a = 1;
            int b = 1;

            bool swapped = IndexUtil.orient_tri_edge(ref a, ref b, ref tri);

            Assert.False(swapped);
            Assert.Equal(1, a);
            Assert.Equal(1, b);
        }

        [Fact]
        public void ToGrid3Index_LargeSliceStrideWithSmallValidLinearIndex_RoundTripsToGrid3Linear()
        {
            // All arguments are <= 100,000 (<< 1e9) and ToGrid3Linear does not overflow int.
            // ToGrid3Index computes idx / (nx * ny) instead of (idx / nx) / ny, overflowing nx * ny.
            int nx = 65537;
            int ny = 65536;
            Vector3i expected = new Vector3i(34463, 1, 0);

            int linear = IndexUtil.ToGrid3Linear(expected, nx, ny);
            Assert.Equal(100000, linear);

            Vector3i actual = IndexUtil.ToGrid3Index(linear, nx, ny);

            Assert.Equal(expected, actual);
        }

        [Fact]
        public void Apply_AliasedIndicesAndMapArray_ComputesSelfCompositionWithoutCorruption()
        {
            // Applying permutation p = { 1, 2, 0 } to itself should yield p[p[i]] = { 2, 0, 1 }.
            // In-place overwrites corrupt indices[2] when indices and map alias the same array.
            int[] perm = new int[] { 1, 2, 0 };

            IndexUtil.Apply(perm, perm);

            Assert.Equal(new int[] { 2, 0, 1 }, perm);
        }
    }
}
