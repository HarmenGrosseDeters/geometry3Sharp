using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class SmallListSetOpenContractTests
    {
        // S2: Passing null to SmallListSet(SmallListSet copy) throws NullReferenceException instead of ArgumentNullException.
        [Fact]
        public void CopyConstructor_Null_ThrowsArgumentNullException()
        {
            Assert.Throws<ArgumentNullException>(() => new SmallListSet(null));
        }

        // S3: Resize(new_size) with 0 <= new_size < Size silently does nothing (Size stays 10) despite XML doc "resize the list-of-lists".
        [Fact]
        public void Resize_Shrink_UpdatesSize()
        {
            var set = new SmallListSet();
            set.Resize(10);
            set.Insert(8, 42);

            set.Resize(5);

            Assert.Equal(5, set.Size);
        }

        // S4: Resize(new_size) with negative new_size silently does nothing instead of throwing ArgumentOutOfRangeException.
        [Fact]
        public void Resize_Negative_ThrowsArgumentOutOfRangeException()
        {
            var set = new SmallListSet();
            set.Resize(4);

            Assert.Throws<ArgumentOutOfRangeException>(() => set.Resize(-1));
        }

        // S8: Move(i, i) self-move on a non-empty list throws "list at 0 is not empty!" instead of acting as a no-op.
        [Fact]
        public void Move_SelfMove_PreservesList()
        {
            var set = new SmallListSet();
            set.Resize(2);
            set.Insert(0, 123);

            set.Move(0, 0);

            Assert.Equal(1, set.Count(0));
            Assert.Equal(123, set.First(0));
        }

        // S9: Out-of-bounds Insert(list_index >= Size) within DVector's 2048-element block reads list_heads[5] == 0
        // (not Null = -1) and silently appends into list 0 instead of throwing.
        [Fact]
        public void Insert_OutOfBoundsWithinDVectorBlock_ThrowsInsteadOfCorruptingList0()
        {
            var set = new SmallListSet();
            set.Resize(5);
            set.Insert(0, 100);

            Exception ex = Record.Exception(() => set.Insert(5, 999));

            Assert.Equal(1, set.Count(0));
            Assert.False(set.Contains(0, 999));
            Assert.True(ex is ArgumentOutOfRangeException || ex is IndexOutOfRangeException);
        }

        // S10: Out-of-bounds Remove(list_index >= Size) within DVector's 2048-element block reads list_heads[5] == 0
        // and silently deletes elements from list 0 instead of throwing.
        [Fact]
        public void Remove_OutOfBoundsWithinDVectorBlock_ThrowsInsteadOfRemovingFromList0()
        {
            var set = new SmallListSet();
            set.Resize(5);
            set.Insert(0, 100);

            Exception ex = Record.Exception(() => set.Remove(5, 100));

            Assert.True(set.Contains(0, 100));
            Assert.True(ex is ArgumentOutOfRangeException || ex is IndexOutOfRangeException);
        }

        // S11: Out-of-bounds Clear(list_index >= Size) within DVector's 2048-element block reads list_heads[5] == 0,
        // silently wipes list 0 and frees block 0 while leaving list_heads[0] == 0 (use-after-free / aliasing on next Insert).
        [Fact]
        public void Clear_OutOfBoundsWithinDVectorBlock_ThrowsInsteadOfFreeingList0Block()
        {
            var set = new SmallListSet();
            set.Resize(5);
            set.Insert(0, 100);

            Exception ex = Record.Exception(() => set.Clear(5));

            Assert.Equal(1, set.Count(0));
            Assert.True(set.Contains(0, 100));
            Assert.True(ex is ArgumentOutOfRangeException || ex is IndexOutOfRangeException);
        }

        // S12: Out-of-bounds Move(from_index >= Size, to_index) within DVector's 2048-element block reads list_heads[5] == 0
        // and silently aliases list 0's block into list 1 instead of throwing.
        [Fact]
        public void Move_OutOfBoundsFromIndex_ThrowsInsteadOfAliasingList0()
        {
            var set = new SmallListSet();
            set.Resize(5);
            set.Insert(0, 100);

            Exception ex = Record.Exception(() => set.Move(5, 1));

            Assert.Equal(0, set.Count(1));
            Assert.True(ex is ArgumentOutOfRangeException || ex is IndexOutOfRangeException);
        }

        // S13: Out-of-bounds Count/Contains/Find/ValueItr/Replace with list_index >= Size within DVector's 2048-element
        // block read list_heads[5] == 0; queries return list 0's data and Replace silently mutates list 0.
        [Fact]
        public void QueriesAndReplace_OutOfBoundsWithinDVectorBlock_ThrowInsteadOfTouchingList0()
        {
            var set = new SmallListSet();
            set.Resize(5);
            set.Insert(0, 100);

            Exception countEx = Record.Exception(() => set.Count(5));
            Exception replaceEx = Record.Exception(() => set.Replace(5, v => v == 100, 777));

            Assert.True(set.Contains(0, 100));
            Assert.True(countEx is ArgumentOutOfRangeException || countEx is IndexOutOfRangeException);
            Assert.True(replaceEx is ArgumentOutOfRangeException || replaceEx is IndexOutOfRangeException);
        }

        // S15: Removing from a list while iterating it with ValueItr silently skips elements and yields duplicates
        // ([10, 30, 30] instead of [10, 20, 30], leaving 20 behind) rather than failing fast or visiting all items.
        [Fact]
        public void ValueItr_RemoveWhileIterating_ThrowsOrVisitsAllElements()
        {
            var set = new SmallListSet();
            set.Resize(1);
            set.Insert(0, 10);
            set.Insert(0, 20);
            set.Insert(0, 30);

            var visited = new List<int>();
            bool threw = false;
            try {
                foreach (int v in set.ValueItr(0)) {
                    visited.Add(v);
                    set.Remove(0, v);
                }
            } catch (InvalidOperationException) {
                threw = true;
            }

            if (!threw) {
                visited.Sort();
                Assert.Equal(new List<int> { 10, 20, 30 }, visited);
                Assert.Equal(0, set.Count(0));
            }
        }

        // S16: Find and Replace with a null predicate silently return invalidValue/false on an empty list
        // and throw NullReferenceException on a non-empty list instead of throwing ArgumentNullException.
        [Fact]
        public void FindAndReplace_NullPredicate_ThrowsArgumentNullException()
        {
            var set = new SmallListSet();
            set.Resize(2);
            set.Insert(1, 5);

            Assert.Throws<ArgumentNullException>(() => set.Find(0, null));
            Assert.Throws<ArgumentNullException>(() => set.Replace(0, null, 9));
            Assert.Throws<ArgumentNullException>(() => set.Find(1, null));
            Assert.Throws<ArgumentNullException>(() => set.Replace(1, null, 9));
        }

        // S19: internal BuildFrom with a decreasing begin array (c < 0) skips block allocation (checks c > 0)
        // but FillLists only skips c == 0, silently aliasing list 0 and list 1 onto block 0 instead of throwing.
        [Fact]
        public void BuildFrom_DecreasingBeginArray_ThrowsArgumentException()
        {
            var set = new SmallListSet();
            int[] begin = new int[] { 1, 0, 2 };
            int[] values = new int[] { 10, 20 };

            Exception ex = Record.Exception(() => set.BuildFrom(2, begin, values));

            Assert.True(ex is ArgumentException);
        }
    }
}
