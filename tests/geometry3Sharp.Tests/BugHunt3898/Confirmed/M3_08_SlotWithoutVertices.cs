using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_08_SlotWithoutVertices
    {
        // "Inserts a polygon into a mesh using a planar projection"; the documented condition is a seed triangle that intersects
        // the curve. A slot of 6 x 0.3 lies well inside a flat 12 x 12 grid, the seed is at its middle:
        // the hole has the area 1.8.
        [Fact]
        public void Insert_NarrowSlotBetweenTheVertices()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            var slot = new Polygon2d(new[] { new Vector2d(3.2, 5.3), new Vector2d(9.2, 5.3), new Vector2d(9.2, 5.6), new Vector2d(3.2, 5.6) });
            int seed = new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(6.2, 5.45, 0));
            var insert = new MeshInsertProjectedPolygon(m, slot, new Frame3f(Vector3d.Zero), seed);
            Exception e = Record.Exception(() => insert.Insert());
            Assert.True(e == null, "Insert threw: " + e?.Message);
            Assert.Equal(144 - 1.8, BugHuntMeshes.Area(m), 9);
        }
    }
}
