using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_03_AddRevertKeepsOldVertices
    {
        // AddTrianglesMeshChange: "store necessary data to be able to reverse the change". Four vertices exist before the
        // two triangles are added, and added_v is empty: after the undo the four vertices are still there.
        [Fact]
        public void Revert_KeepsVerticesThatExistedBefore()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(1, 1, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            int[] added = { m.AppendTriangle(0, 1, 2), m.AppendTriangle(0, 2, 3) };

            var change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(m, new int[0], added);
            change.Revert(m);
            Assert.Equal(0, m.TriangleCount);
            Assert.Equal(4, m.VertexCount);
        }
    }
}
