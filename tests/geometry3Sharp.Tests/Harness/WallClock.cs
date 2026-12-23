using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests that assert on wall time. A test that runs beside others gets an unknown share of the machine (13 s for a run of under 1 s on a
    /// loaded net48 runner), so these run one at a time, after the parallel tests. Their limits say what the code may take on an idle machine.
    /// A test method with such an assertion goes into a nested class of this collection; WallClockGuardTests checks that.
    /// </summary>
    [CollectionDefinition(Name, DisableParallelization = true)]
    public class WallClockCollection
    {
        public const string Name = "WallClock";
    }
}
