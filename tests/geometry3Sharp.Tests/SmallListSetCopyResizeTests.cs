using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SmallListSetCopyResizeTests
    {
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

        [Fact]
        public void Resize_SmallerSize_OnlyGrowsAndPreservesExistingLists()
        {
            var set = new SmallListSet();
            set.Resize(10);
            Assert.Equal(10, set.Size);
            set.Insert(7, 42);

            set.Resize(5);

            Assert.Equal(10, set.Size);
            Assert.Equal(1, set.Count(7));
            Assert.True(set.Contains(7, 42));
        }
    }
}
