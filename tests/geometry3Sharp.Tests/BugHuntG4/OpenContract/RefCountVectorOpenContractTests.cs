using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class RefCountVectorOpenContractTests
    {
        [Fact]
        public void RawArrayCtor_BuildFreeListFalse_WithHoles_ReportsNonDense()
        {
            // core/RefCountVector.cs: RefCountVector(short[], false) with an invalid slot reports is_dense == true.
            short[] raw = new short[] { RefCountVector.invalid, 1 };
            var v = new RefCountVector(raw, build_free_list: false);

            Assert.False(v.isValid(0));
            Assert.True(v.isValid(1));
            Assert.False(v.is_dense);
        }

        [Fact]
        public void Trim_GrowingBeyondMaxIndex_CountMatchesEnumeratedValidElements()
        {
            // core/RefCountVector.cs: trim(5) on an empty vector sets used_count = 5 while new slots are 0 (invalid).
            var v = new RefCountVector();
            v.trim(5);

            int enumerated = 0;
            foreach (int _ in v)
                enumerated++;

            Assert.Equal(enumerated, v.count);
            Assert.Equal(enumerated == 0, v.empty);
        }

        [Fact]
        public void Trim_NegativeMaxIndex_ThrowsArgumentOutOfRangeException()
        {
            // core/RefCountVector.cs: trim(-1) does not validate maxIndex >= 0; sets max_index = -1 and count = -1.
            var v = new RefCountVector();
            v.allocate();

            Assert.Throws<ArgumentOutOfRangeException>(() => v.trim(-1));
        }

        [Fact]
        public void Trim_ZeroThenGrow_DoesNotResurrectOldRefCounts()
        {
            // core/RefCountVector.cs: trim(0) calls DVector.resize(0), which leaves old entries in Blocks[0];
            // a subsequent trim(1) resurrects the prior refcount (5).
            var v = new RefCountVector();
            int id = v.allocate();
            v.increment(id, 4);
            v.trim(0);

            v.trim(1);
            Assert.Equal(0, v.refCount(0));
            Assert.False(v.isValid(0));
        }

        [Fact]
        public void Decrement_UnderflowPastZero_DoesNotCorruptCountOrLeakSlot()
        {
            // core/RefCountVector.cs: decrement only guards underflow via Debug-only Util.gDevAssert.
            // In Release, decrement(id, 2) on rc==1 sets ref_counts[id] = -1, skips freeing, and leaves count == 1.
            var v = new RefCountVector();
            int id = v.allocate();

            bool threw = false;
            try
            {
                v.decrement(id, 2);
            }
            catch (Exception)
            {
                threw = true;
            }

            if (!threw)
            {
                Assert.False(v.isValid(id));
                Assert.Equal(0, v.count);
                Assert.True(v.empty);
                Assert.Equal(0, v.refCount(id));
                Assert.Equal(id, v.allocate());
            }
        }

        [Fact]
        public void Decrement_AlreadyFreeIndex_DoesNotMakeRefCountNegative()
        {
            // core/RefCountVector.cs: decrement only guards isValid(index) via Debug-only Util.gDevAssert.
            // In Release, double-decrement drives ref_counts[id] from -1 to -2 so refCount(id) returns -2.
            var v = new RefCountVector();
            int id = v.allocate();
            v.decrement(id);

            bool threw = false;
            try
            {
                v.decrement(id);
            }
            catch (Exception)
            {
                threw = true;
            }

            if (!threw)
            {
                Assert.False(v.isValid(id));
                Assert.Equal(0, v.refCount(id));
                Assert.Equal(0, v.count);
            }
        }

        [Fact]
        public void Decrement_NegativeDeltaOnFreeIndex_DoesNotDuplicateFreeSlotOrCorruptCount()
        {
            // core/RefCountVector.cs: decrement(id, -1) on a freed slot (-1) produces 0, triggers the
            // free branch a second time, duplicates id in free_indices, and drives count to -1.
            var v = new RefCountVector();
            int id = v.allocate();
            v.decrement(id);

            bool threw = false;
            try
            {
                v.decrement(id, -1);
            }
            catch (Exception)
            {
                threw = true;
            }

            if (!threw)
            {
                Assert.Equal(0, v.count);
                int first = v.allocate();
                int second = v.allocate();
                Assert.NotEqual(first, second);
            }
        }

        [Fact]
        public void Increment_OnFreedIndex_DoesNotResurrectWithoutUpdatingCount()
        {
            // core/RefCountVector.cs: increment only guards isValid(index) via Debug-only Util.gDevAssert.
            // In Release, increment(id, 2) on a freed slot (-1) resurrects it to 1 while count stays 0.
            var v = new RefCountVector();
            int id = v.allocate();
            v.decrement(id);

            bool threw = false;
            try
            {
                v.increment(id, 2);
            }
            catch (Exception)
            {
                threw = true;
            }

            if (!threw)
            {
                int enumerated = 0;
                foreach (int _ in v)
                    enumerated++;
                Assert.Equal(enumerated, v.count);
            }
        }

        [Fact]
        public void Increment_NegativeDeltaOnValidIndex_DoesNotInvalidateWithoutUpdatingCount()
        {
            // core/RefCountVector.cs: increment only guards positive result via Debug-only Util.gDevAssert.
            // In Release, increment(id, -1) on rc==1 sets ref_counts[id] = 0 without decrementing count.
            var v = new RefCountVector();
            int id = v.allocate();

            bool threw = false;
            try
            {
                v.increment(id, -1);
            }
            catch (Exception)
            {
                threw = true;
            }

            if (!threw)
            {
                int enumerated = 0;
                foreach (int _ in v)
                    enumerated++;
                Assert.Equal(enumerated, v.count);
            }
        }

        [Fact]
        public void RefCount_NegativeRawValueOtherThanInvalid_ReturnsZero()
        {
            // core/RefCountVector.cs: rebuild_free_list treats <= 0 as free without normalizing to invalid (-1),
            // and refCount checks (n == invalid) instead of (n <= 0), returning -5 for a free slot.
            var v = new RefCountVector(new short[] { -5, 2 }, build_free_list: true);

            Assert.False(v.isValid(0));
            Assert.True(v.isValid(1));
            Assert.Equal(1, v.count);
            Assert.Equal(0, v.refCount(0));
        }

        [Fact]
        public void RefCount_TrimmedOutOfRangeIndexInFirstBlock_ThrowsOrReturnsZero()
        {
            // core/RefCountVector.cs: refCount(index) does not check index < max_index; after trim(0),
            // reading index 0 returns stale data (4) retained in DVector's first block.
            var v = new RefCountVector();
            int id = v.allocate();
            v.increment(id, 3);
            v.trim(0);

            Assert.True(v.empty);
            Assert.Equal(0, v.max_index);

            bool threw = false;
            int rc = -999;
            try
            {
                rc = v.refCount(0);
            }
            catch (ArgumentOutOfRangeException)
            {
                threw = true;
            }

            Assert.True(threw || rc == 0, "Expected ArgumentOutOfRangeException or 0 for trimmed index, got " + rc);
        }

        [Fact]
        public void GetEnumerator_TrimDuringIteration_NeverYieldsInvalidOutOfBoundsIndex()
        {
            // core/RefCountVector.cs: GetEnumerator caches nLast = max_index at start; if trim(1) runs
            // during iteration, stale entries in Blocks[0] cause indices 1..4 (>= max_index) to be yielded.
            var v = new RefCountVector();
            for (int i = 0; i < 5; ++i)
                v.allocate();

            var yielded = new List<int>();
            foreach (int id in v)
            {
                Assert.True(v.isValid(id), "Enumerator yielded invalid index " + id + " when max_index=" + v.max_index);
                yielded.Add(id);
                if (id == 0)
                    v.trim(1);
            }

            Assert.Equal(new int[] { 0 }, yielded.ToArray());
        }

        [Fact]
        public void CopyCtor_NullArgument_ThrowsArgumentNullException()
        {
            // core/RefCountVector.cs: RefCountVector(RefCountVector copy) throws NullReferenceException on null.
            Assert.Throws<ArgumentNullException>(() => new RefCountVector((RefCountVector)null));
        }

        [Fact]
        public void RawArrayCtor_NullArgument_ThrowsArgumentNullException()
        {
            // core/RefCountVector.cs: RefCountVector(short[] raw_ref_counts, bool) throws NullReferenceException on null.
            Assert.Throws<ArgumentNullException>(() => new RefCountVector((short[])null, build_free_list: true));
        }
    }
}
