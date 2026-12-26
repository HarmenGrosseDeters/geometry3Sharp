using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_16_SpikeWrongHole
    {
        // A U-shaped polygon with a thin spike across its opening, inside a flat 20 x 20 grid. Insert() reports success, so the hole
        // has the polygon's area: U = 3 * 12 * 2 + 9 * 3 = 99, spike = 8.1 * 0.1 / 2 = 0.405, together 99.405.
        [Fact]
        public void Insert_ReportsSuccess_HoleHasThePolygonsArea()
        {
            DMesh3 m = BugHuntMeshes.Grid(20);
            var u = new Polygon2d(new[] { new Vector2d(2.5, 2.5), new Vector2d(17.5, 2.5), new Vector2d(17.5, 14.5), new Vector2d(14.5, 14.5),
                new Vector2d(14.5, 5.5), new Vector2d(5.5, 5.5), new Vector2d(5.5, 10.3), new Vector2d(13.6, 10.35), new Vector2d(5.5, 10.4),
                new Vector2d(5.5, 14.5), new Vector2d(2.5, 14.5) });
            int seed = new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(2.7, 4.1, 0));
            var insert = new MeshInsertProjectedPolygon(m, u, new Frame3f(Vector3d.Zero), seed);
            Assert.True(insert.Insert());
            Assert.Equal(99.405, 400 - BugHuntMeshes.Area(m), 6);
        }
    }
}
