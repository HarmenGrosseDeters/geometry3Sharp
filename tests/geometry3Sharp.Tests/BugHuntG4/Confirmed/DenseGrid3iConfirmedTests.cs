using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class DenseGrid3iConfirmedTests
    {
        [Fact]
        public void S05_ConstructorAndResize_Int32ProductOverflow_ShouldNotSilentlyTruncate()
        {
            // spatial/DenseGrid3.cs:234 computes Buffer = new int[ni * nj * nk] in unchecked int32.
            // 2048 * 2048 * 1024 == 2^32 wraps to 0, silently creating a 2048x2048x1024 grid
            // with Buffer.Length == 0 and size == 0 instead of throwing.
            Assert.ThrowsAny<Exception>(() => { new DenseGrid3i(2048, 2048, 1024, 7); });
        }
    }
}
