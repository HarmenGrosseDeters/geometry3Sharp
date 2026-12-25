using System.Linq;
using g3;
using Xunit;

namespace BugHuntCloudR7
{
    // Red tests of bug hunt wave R7 (issue #3930): core/SparseList.cs. Not for master before a fix.
    public class SparseListTests
    {
        // The name NonZeroValues; class comment: "provides a linear-indexing interface, but internally may use an alternate data
        // structure to store the [index,value] pairs, if the list is very sparse". Every element is zero (null) at the end, so there is
        // no non-zero value, whichever storage the size selects.
        [Theory]
        [InlineData(100)]
        [InlineData(5000)]
        public void NonZeroValues_LeavesOutAnElementThatWasSetBackToZero(int size)
        {
            var numbers = new SparseList<int>(size, 1, 0);
            numbers[7] = 3; numbers[7] = 0;
            var objects = new SparseObjectList<string>(size, 1);
            objects[7] = "a"; objects[7] = null;
            Assert.Equal("0 0", numbers.NonZeroValues().Count() + " " + objects.NonZeroValues().Count());
        }
    }
}
