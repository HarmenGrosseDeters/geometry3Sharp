using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class SmallListSetConfirmedTests
    {
        // S1: Copy constructor in core/SmallListSet.cs omits allocated_count, so copy.MemoryUsage reports
        // "Blocks Count 0" (even with "Free 1") instead of matching the copied set's allocated block count.
        [Fact]
        public void CopyConstructor_PreservesAllocatedCountInMemoryUsage()
        {
            var orig = new SmallListSet();
            orig.Resize(5);
            orig.Insert(0, 10);
            orig.Insert(1, 20);
            orig.Insert(2, 30);
            orig.Clear(1);

            var copy = new SmallListSet(orig);

            Assert.Equal(orig.MemoryUsage, copy.MemoryUsage);
        }

        // S5: After removing the last element from a list via Remove, Count(1) == 0 (list is empty),
        // yet AllocateAt(1) throws "SmallListSet: list at 1 is not empty!" due to the retained 0-count block.
        [Fact]
        public void AllocateAt_ListEmptiedByRemove_Succeeds()
        {
            var set = new SmallListSet();
            set.Resize(3);
            set.Insert(1, 77);
            Assert.True(set.Remove(1, 77));
            Assert.Equal(0, set.Count(1));

            set.AllocateAt(1);

            Assert.Equal(0, set.Count(1));
        }

        // S6: After removing all elements from destination list 1 via Remove, Count(1) == 0 (list is empty),
        // yet Move(0, 1) throws "SmallListSet.MoveTo: list at 1 is not empty!".
        [Fact]
        public void Move_ToListEmptiedByRemove_Succeeds()
        {
            var set = new SmallListSet();
            set.Resize(3);
            set.Insert(0, 10);
            set.Insert(0, 20);
            set.Insert(1, 99);
            Assert.True(set.Remove(1, 99));
            Assert.Equal(0, set.Count(1));

            set.Move(0, 1);

            Assert.Equal(0, set.Count(0));
            Assert.Equal(2, set.Count(1));
            Assert.True(set.Contains(1, 10));
            Assert.True(set.Contains(1, 20));
        }

        // S7: Moving from an empty list that was cleared or never inserted into throws "list at 0 is empty!",
        // but moving from a list emptied by Remove (Count(0) == 0) silently succeeds and transfers its
        // hidden 0-count block to the destination (poisoning list 1 for later AllocateAt/Move).
        [Fact]
        public void Move_FromListEmptiedByRemove_ThrowsLikeClearedEmptyList()
        {
            var set = new SmallListSet();
            set.Resize(3);
            set.Insert(0, 10);
            Assert.True(set.Remove(0, 10));
            Assert.Equal(0, set.Count(0));

            Assert.Throws<Exception>(() => set.Move(0, 1));
        }
    }
}
