using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M3_05_RevertRepeatedVertex
    {
        // ModifyVerticesMeshChange: "AppendNewVertex() can be used to accumulate modified vertices and their initial positions".
        // The vertex starts at x = 0 and is edited twice within one change: the undo gives x = 0.
        [Fact]
        public void Revert_AfterTwoEditsOfOneVertex_RestoresTheFirstPosition()
        {
            var m = new DMesh3();
            int v = m.AppendVertex(Vector3d.Zero);
            var change = new ModifyVerticesMeshChange(m);
            foreach (double x in new[] { 1.0, 2.0 }) {
                change.NewPositions[change.AppendNewVertex(m, v)] = new Vector3d(x, 0, 0);
                m.SetVertex(v, new Vector3d(x, 0, 0));
            }
            change.Revert(m);
            Assert.Equal(Vector3d.Zero, m.GetVertex(v));
        }
    }
}
