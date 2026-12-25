using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DGraph3OpenContractTests
    {
        [Fact]
        public void AppendVertexWithColorAndSetVertexColor_WithoutEnableVertexColors_RetainAssignedColors()
        {
            var g = new DGraph3();
            var red = new Vector3f(1.0f, 0.0f, 0.0f);
            var green = new Vector3f(0.0f, 1.0f, 0.0f);

            int v0 = g.AppendVertex(new Vector3d(0, 0, 0), red);
            int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
            g.SetVertexColor(v1, green);

            var failures = new List<string>();
            if (g.GetVertexColor(v0) != red)
                failures.Add("AppendVertex(v, c): GetVertexColor(v0)=" + g.GetVertexColor(v0) + " (expected " + red + ")");
            if (g.GetVertexColor(v1) != green)
                failures.Add("SetVertexColor(v, c): GetVertexColor(v1)=" + g.GetVertexColor(v1) + " (expected " + green + ")");

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }
    }
}
