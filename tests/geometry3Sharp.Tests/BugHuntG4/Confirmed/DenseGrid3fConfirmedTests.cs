using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class DenseGrid3fConfirmedTests
    {
        [Fact]
        public void S01_ConstructorAndResize_DimensionProductOverflow_ThrowsInsteadOfAllocatingWrongBuffer()
        {
            // 46341 * 46341 * 2 = 4,294,976,562 -> wraps in unchecked int32 to +9266.
            Assert.ThrowsAny<Exception>(() => { new DenseGrid3f(46341, 46341, 2, 1.0f); });

            // 65536 * 65536 * 1 = 2^32 -> wraps in unchecked int32 to 0.
            DenseGrid3f g = new DenseGrid3f();
            Assert.ThrowsAny<Exception>(() => { g.resize(65536, 65536, 1); });
        }
    }
}
