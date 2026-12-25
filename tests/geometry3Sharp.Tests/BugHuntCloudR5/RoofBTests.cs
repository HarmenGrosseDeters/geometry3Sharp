using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.RoofB
{
    public class RoofBTests
    {
        // Rectangle 10 x 4, slope 0.5: the wavefront vanishes at half the short side, t = 2, so the ridge is at z = 0.5 * 2 = 1.
        // A bevel width of 3 is never reached. MaxHeight is documented as the height of the generated solid: 1, not 0.5 * 3.
        [Fact]
        public void BevelWiderThanInradius_MaxHeight_IsTheHeightOfTheSolid()
        {
            var rect = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 4), new Vector2d(0, 4)
            }));
            PolygonRoofResult r = PolygonRoofGenerator.GenerateBevel(rect, 3.0, 0.5);
            Assert.True(r.Ok, r.FailureReason);
            Assert.False(r.HasFlatTop);

            double top = 0.0;
            foreach (int vid in r.Mesh.VertexIndices())
                top = Math.Max(top, r.Mesh.GetVertex(vid).z);
            Assert.True(Math.Abs(top - 1.0) < 1e-12, "mesh top " + top);    // the mesh itself is right

            Assert.True(Math.Abs(r.MaxHeight - 1.0) < 1e-12, "MaxHeight " + r.MaxHeight + ", expected 1");
        }
    }
}
