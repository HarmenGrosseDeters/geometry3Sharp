using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> QuadRemesher.MaxStalledRounds (#3342); in a file of its own, so that QuadRemesherRefinementCapTests compiles against a library without it (tools/new_tests_on_base.py). </summary>
    public class QuadRemesherRefinementStallTests
    {
        [Fact]
        public void MaxStalledRounds_KeepsItsMargin()
        {
            Assert.True(QuadRemesher.MaxStalledRounds >= 16);   // (at least twice the 7 rounds measured on needle meshes whose refinement finishes)
        }
    }
}
