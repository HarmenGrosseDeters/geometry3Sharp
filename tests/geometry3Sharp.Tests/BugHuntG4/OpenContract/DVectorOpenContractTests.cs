using System;
using System.Globalization;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class DVectorOpenContractTests
    {
        // S11: core/DVector.cs — resize with negative count in [-2048, -1] returns normally and corrupts Length negative (empty == false)
        [Fact]
        public void Resize_NegativeCount_ThrowsArgumentOutOfRangeException()
        {
            var v = new DVector<int>();
            Assert.Throws<ArgumentOutOfRangeException>(() => v.resize(-1));
        }

        // S14: core/DVector.cs — front silently returns stale element Blocks[0][0] on an empty vector instead of throwing
        [Fact]
        public void Front_OnEmptyVector_Throws()
        {
            var v = new DVector<int>();
            v.Add(42);
            v.pop_back();
            Assert.True(v.empty);

            Assert.ThrowsAny<Exception>(() => { int x = v.front; });
        }

        // S15: core/DVector.cs — indexer does not check i < Length, silently allowing read/write into unused capacity of allocated blocks
        [Fact]
        public void Indexer_BeyondLengthWithinFirstBlock_Throws()
        {
            var v = new DVector<int>();
            Assert.Equal(0, v.Length);

            Assert.ThrowsAny<Exception>(() => { int x = v[0]; });
        }

        // S19: core/DVector.cs — GetBufferCast<T2> uses culture-dependent Convert.ChangeType, parsing "1.5" as 15 under de-DE
        [Fact]
        public void GetBufferCast_StringToDouble_IsCultureIndependent()
        {
            CultureInfo prev = Thread.CurrentThread.CurrentCulture;
            try {
                Thread.CurrentThread.CurrentCulture = new CultureInfo("de-DE");
                var v = new DVector<string>(new[] { "1.5", "2.25" });
                double[] result = v.GetBufferCast<double>();
                Assert.Equal(1.5, result[0]);
                Assert.Equal(2.25, result[1]);
            } finally {
                Thread.CurrentThread.CurrentCulture = prev;
            }
        }
    }
}
