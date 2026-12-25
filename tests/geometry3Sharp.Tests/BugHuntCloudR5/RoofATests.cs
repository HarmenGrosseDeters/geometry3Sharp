using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.RoofA
{
    public class RoofATests
    {
        // Rectangle 10 x 4, not at the origin: the inradius is 2, so the walls meet in a ridge at inward distance 2.
        // A bevel of width 3 never gets a flat top; with slope 0.5 the highest point is the ridge at 0.5 * 2 = 1.
        [Fact]
        public void MaxHeight_BevelWiderThanInradius_IsTheRidgeHeight()
        {
            var poly = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(100, 50), new Vector2d(110, 50), new Vector2d(110, 54), new Vector2d(100, 54)
            }));

            PolygonRoofResult r = PolygonRoofGenerator.GenerateBevel(poly, 3.0, 0.5);
            Assert.True(r.Ok, r.FailureReason);
            Assert.False(r.HasFlatTop);

            double top = 0.0;
            foreach (int vid in r.Mesh.VertexIndices())
                top = Math.Max(top, r.Mesh.GetVertex(vid).z);
            Assert.Equal(1.0, top, 12);             // the solid itself is right

            Assert.Equal(1.0, r.MaxHeight, 12);     // reported 1.5 = Slope * BevelWidth
        }
    }
}
