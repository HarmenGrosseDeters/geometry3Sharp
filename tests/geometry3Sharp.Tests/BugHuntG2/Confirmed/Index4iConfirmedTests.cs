using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Index4iConfirmedTests
    {
        [Fact]
        public void Length_LargeRealisticComponent_DoesNotOverflowIntermediateLengthSquared()
        {
            var idx = new Index4i(50000, 0, 0, 0);

            int length = idx.Length;

            Assert.Equal(50000, length);
        }

        [Fact]
        public void ListSort_UsesCompareToViaIComparableInterface()
        {
            var list = new List<Index4i>
            {
                new Index4i(2, 0, 0, 0),
                new Index4i(1, 0, 0, 0)
            };

            list.Sort();

            Assert.Equal(new Index4i(1, 0, 0, 0), list[0]);
            Assert.Equal(new Index4i(2, 0, 0, 0), list[1]);
        }

        [Fact]
        public void ImplementsIEquatable_MatchesIndexTwinsAndDefinesEqualsMethod()
        {
            Assert.True(typeof(IEquatable<Index4i>).IsAssignableFrom(typeof(Index4i)));
        }
    }
}
