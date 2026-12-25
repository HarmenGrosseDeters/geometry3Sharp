using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_04_AddRevertRemovesLooseVertex
    {
        // AddTrianglesMeshChange takes the added vertices as an own list and promises to "reverse the change": the mesh had
        // 3 vertices before, so it has 3 after the undo, also when one added vertex is used by no triangle.
        [Fact]
        public void Revert_RemovesEveryAddedVertex()
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(Vector3d.AxisX), m.AppendVertex(Vector3d.AxisY));
            int apex = m.AppendVertex(new Vector3d(1, 1, 0)), loose = m.AppendVertex(new Vector3d(5, 5, 5));
            int t = m.AppendTriangle(2, 1, apex);

            var change = new AddTrianglesMeshChange();
            change.InitializeFromExisting(m, new[] { apex, loose }, new[] { t });
            change.Revert(m);
            Assert.Equal(1, m.TriangleCount);
            Assert.Equal(3, m.VertexCount);
        }
    }
}
