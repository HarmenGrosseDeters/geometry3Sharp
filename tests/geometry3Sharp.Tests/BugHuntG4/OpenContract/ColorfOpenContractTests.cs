using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class ColorfOpenContractTests
    {
        // color/Colorf.cs:154-157 — Equals(Colorf) uses == instead of float.Equals, so a NaN Colorf added to HashSet<Colorf> is not found and duplicates are silently inserted
        [Fact]
        public void S05_Equals_WithNaNChannel_ShouldBeReflexiveAndWorkInHashSet()
        {
            Colorf cNan = new Colorf(float.NaN, 0.5f, 0.5f, 1.0f);
            Colorf cNanCopy = new Colorf(float.NaN, 0.5f, 0.5f, 1.0f);

            Assert.True(cNan.Equals(cNanCopy));
            Assert.True(cNan.Equals((object)cNanCopy));

            HashSet<Colorf> set = new HashSet<Colorf>();
            Assert.True(set.Add(cNan));
            Assert.Contains(cNanCopy, set);
            Assert.False(set.Add(cNanCopy));
            Assert.Single(set);
        }

        // color/Colorf.cs:50 — indexer setter falls through to 'else a = value', silently corrupting the alpha channel on out-of-range indices
        [Fact]
        public void S06_IndexerSet_OutOfRange_ShouldThrowAndNotCorruptAlpha()
        {
            Colorf cHigh = new Colorf(0.1f, 0.2f, 0.3f, 0.75f);
            Exception exHigh = Record.Exception(() => { cHigh[4] = 0.0f; });
            Assert.Equal(0.75f, cHigh.a);
            Assert.NotNull(exHigh);

            Colorf cNeg = new Colorf(0.1f, 0.2f, 0.3f, 0.75f);
            Exception exNeg = Record.Exception(() => { cNeg[-1] = 0.0f; });
            Assert.Equal(0.75f, cNeg.a);
            Assert.NotNull(exNeg);
        }

        // color/Colorf.cs:49 — indexer getter falls through to 'else return a', silently returning alpha instead of rejecting out-of-range indices
        [Fact]
        public void S07_IndexerGet_OutOfRange_ShouldThrowInsteadOfReturningAlpha()
        {
            Colorf c = new Colorf(0.1f, 0.2f, 0.3f, 0.75f);
            Exception exHigh = Record.Exception(() => { _ = c[4]; });
            Assert.NotNull(exHigh);

            Exception exNeg = Record.Exception(() => { _ = c[-1]; });
            Assert.NotNull(exNeg);
        }
    }
}
