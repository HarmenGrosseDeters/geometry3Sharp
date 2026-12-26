using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_01_RevertColors
    {
        // ModifyVerticesMeshChange stores "modified vertices and their initial positions" (class comment) with OldColors
        // next to NewColors: an undo gives back every old value, colours included.
        [Fact]
        public void Revert_RestoresTheVertexColours()
        {
            var m = new DMesh3(MeshComponents.VertexColors);
            Vector3f red = new Vector3f(1, 0, 0), green = new Vector3f(0, 1, 0);
            int v = m.AppendVertex(new NewVertexInfo(Vector3d.Zero, Vector3f.AxisY, red));
            Assert.Equal(red, m.GetVertexColor(v));

            var change = new ModifyVerticesMeshChange(m);
            change.NewColors[change.AppendNewVertex(m, v)] = green;
            change.Apply(m);
            Assert.Equal(green, m.GetVertexColor(v));
            change.Revert(m);
            Assert.Equal(red, m.GetVertexColor(v));
        }
    }
}
