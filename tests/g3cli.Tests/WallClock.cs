using Xunit;

namespace g3cli.Tests
{
    /// <summary> tests that assert on wall time run one at a time, after the parallel tests (as in geometry3Sharp.Tests) </summary>
    [CollectionDefinition(Name, DisableParallelization = true)]
    public class WallClockCollection
    {
        public const string Name = "WallClock";
    }
}
