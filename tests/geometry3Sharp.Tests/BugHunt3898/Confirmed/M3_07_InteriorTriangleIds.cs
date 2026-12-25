using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_07_InteriorTriangleIds
    {
        // "InteriorTriangles: the triangles inside the polygon" (class comment; the other results are ids "in output mesh"):
        // with RemovePolygonInterior = false their area in the output mesh is the polygon's area, 1.5 x 1.25.
        [Fact]
        public void InteriorTriangles_AreTheTrianglesInsideThePolygon()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            var square = new Polygon2d(new[] { new Vector2d(5.25, 6.5), new Vector2d(6.75, 6.5), new Vector2d(6.75, 7.75), new Vector2d(5.25, 7.75) });
            int seed = new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(6.1, 7.05, 0));
            var insert = new MeshInsertProjectedPolygon(m, square, new Frame3f(Vector3d.Zero), seed) { RemovePolygonInterior = false };
            Assert.True(insert.Insert());
            double area = insert.InteriorTriangles.Where(m.IsTriangle).Sum(t => m.GetTriArea(t));
            Assert.Equal(1.5 * 1.25, area, 9);
            Assert.All(insert.InteriorTriangles, t => Assert.True(square.Contains(m.GetTriCentroid(t).xy)));
        }
    }
}
