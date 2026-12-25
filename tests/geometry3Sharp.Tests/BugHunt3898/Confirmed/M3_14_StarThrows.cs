using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_14_StarThrows
    {
        // A simple star with ten corners lies inside a flat 12 x 12 grid, away from its border: it can be inserted, and the hole
        // has the star's area (shoelace formula, Polygon2d.Area).
        [Fact]
        public void Insert_SimpleStarInAFlatGrid()
        {
            double[] c = { 6.98727682, 6.64596667, 7.09604470, 6.84435382, 6.87067332, 6.93479018, 6.69318880, 6.92255967, 6.55123495, 6.76791608,
                           6.58029120, 6.58134107, 6.68070551, 6.47826677, 6.79314503, 6.46070825, 6.98976352, 6.27344005, 7.16517110, 6.43337523 };
            var star = new Polygon2d(Enumerable.Range(0, 10).Select(i => new Vector2d(c[2 * i], c[2 * i + 1])).ToArray());
            DMesh3 m = BugHuntMeshes.Grid(12);
            int seed = new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(6.8, 6.7, 0));
            var insert = new MeshInsertProjectedPolygon(m, star, new Frame3f(Vector3d.Zero), seed);
            Exception e = Record.Exception(() => insert.Insert());
            Assert.True(e == null, "Insert threw: " + e?.Message);
            Assert.Equal(144 - star.Area, BugHuntMeshes.Area(m), 6);
        }
    }
}
