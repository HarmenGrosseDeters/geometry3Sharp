using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class RefCountVectorConfirmedTests
    {
        [Fact]
        public void RawArrayCtor_DefaultBuildFreeListFalse_CountsValidElements()
        {
            // core/RefCountVector.cs: RefCountVector(short[] raw_ref_counts, bool build_free_list = false)
            // Leaves used_count = 0 when build_free_list is false even when every entry is valid (> 0).
            short[] raw = new short[] { 1, 2, 1 };
            var v = new RefCountVector(raw);

            Assert.Equal(3, v.max_index);
            Assert.True(v.isValid(0));
            Assert.True(v.isValid(1));
            Assert.True(v.isValid(2));
            Assert.Equal(3, v.count);
            Assert.False(v.empty);
        }

        [Fact]
        public void IsDense_AfterAllocateAtReusesLastFreeSlot_ReturnsTrue()
        {
            // core/RefCountVector.cs: allocate_at replaces the entry in free_indices with invalid (-1)
            // instead of removing it, while is_dense checks free_indices.Length == 0.
            var v = new RefCountVector();
            int a = v.allocate();
            int b = v.allocate();
            Assert.Equal(0, a);
            Assert.Equal(1, b);

            v.decrement(0);
            Assert.False(v.is_dense);

            Assert.True(v.allocate_at(0));
            Assert.Equal(2, v.count);
            Assert.Equal(2, v.max_index);
            Assert.True(v.isValid(0));
            Assert.True(v.isValid(1));
            Assert.True(v.is_dense);
        }

        [Fact]
        public void Trim_OnSparseVector_PreservesValidCountIsDenseAndFreeList()
        {
            // core/RefCountVector.cs: trim(maxIndex) unconditionally clears free_indices and sets
            // used_count = maxIndex, corrupting count, is_dense, and free-slot reuse if [0, maxIndex) has holes.
            var v = new RefCountVector();
            v.allocate(); // 0
            v.allocate(); // 1
            v.allocate(); // 2
            v.allocate(); // 3
            v.decrement(1); // valid indices: {0, 2, 3}

            v.trim(3); // valid indices remaining in [0, 3): {0, 2}

            Assert.Equal(3, v.max_index);
            Assert.True(v.isValid(0));
            Assert.False(v.isValid(1));
            Assert.True(v.isValid(2));
            Assert.Equal(2, v.count);
            Assert.False(v.is_dense);
            Assert.Equal(1, v.allocate());
        }
    }
}
