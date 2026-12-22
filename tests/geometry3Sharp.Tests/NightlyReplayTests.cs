using Xunit;

namespace geometry3Sharp.Tests
{
    public class NightlyReplayTests
    {
        [Fact]
        public void NoList_RunsEverySeed()
        {
            Assert.True(NightlyReplay.Wants(NightlyReplay.Parse(null), 7));
            Assert.True(NightlyReplay.Wants(NightlyReplay.Parse(""), 7));
        }

        [Fact]
        public void AList_RunsOnlyItsSeeds()
        {
            var seeds = NightlyReplay.Parse("1041554, 1041606");
            Assert.True(NightlyReplay.Wants(seeds, 1041554));
            Assert.True(NightlyReplay.Wants(seeds, 1041606));
            Assert.False(NightlyReplay.Wants(seeds, 1041555));
        }
    }
}
