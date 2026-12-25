using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M3_17_RemoveRepeatedId
    {
        // RemoveTrianglesMeshChange, "Remove triangles from mesh": the ids are a set (InitializeFromApply skips an id that is
        // already gone). With triangle 0 listed twice, Apply removes 2 of the 8 triangles.
        [Fact]
        public void Apply_WithAnIdListedTwice_RemovesItOnce()
        {
            DMesh3 m = BugHuntMeshes.Grid(2);
            var change = new RemoveTrianglesMeshChange();
            change.InitializeFromExisting(m, new[] { 0, 0, 5 });
            Exception e = Record.Exception(() => change.Apply(m));
            Assert.True(e == null, "Apply threw: " + e?.Message);
            Assert.Equal(6, m.TriangleCount);
        }
    }
}
