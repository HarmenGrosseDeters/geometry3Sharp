using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class IndexUtilConfirmedTests
    {
        [Fact]
        public void CycleIndicesMinFirst_DuplicateMinimumInSlotsBC_PlacesMinimumFirst()
        {
            // Cyclic shifts of (2, 1, 1) are (2, 1, 1), (1, 1, 2), and (1, 2, 1).
            // The minimum index is 1, so cycling to put the minimum first must place 1 in tri.a
            // while preserving cyclic order.
            Index3i tri = new Index3i(2, 1, 1);

            IndexUtil.cycle_indices_minfirst(ref tri);

            Assert.Equal(1, tri.a);
            Assert.True(
                tri == new Index3i(1, 1, 2) || tri == new Index3i(1, 2, 1),
                "Expected a cyclic shift of (2, 1, 1) with minimum first, got " + tri);
        }
    }
}
