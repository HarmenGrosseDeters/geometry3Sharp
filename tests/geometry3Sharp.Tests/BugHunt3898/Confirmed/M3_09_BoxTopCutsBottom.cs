using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_09_BoxTopCutsBottom
    {
        // A rectangle is projected onto the top face (z = 1) of a 12-triangle cube, the seed triangle is on that face ("find
        // region of mesh to insert into"). Every polygon vertex of the output mesh lies on the top face.
        [Fact]
        public void Insert_IntoTheTopOfACube_StaysOnTheTop()
        {
            DMesh3 m = BugHuntMeshes.Box(2);
            Assert.Equal(12, m.TriangleCount);
            var rect = new Polygon2d(new[] { new Vector2d(-0.2, -0.25), new Vector2d(0.3, -0.25), new Vector2d(0.3, 0.15), new Vector2d(-0.2, 0.15) });
            int seed = m.TriangleIndices().First(t => m.GetTriNormal(t).z > 0.9);
            var insert = new MeshInsertProjectedPolygon(m, rect, new Frame3f(new Vector3d(0, 0, 1)), seed);
            Assert.True(insert.Insert());
            Assert.Equal(new[] { 1.0, 1.0, 1.0, 1.0 }, insert.InsertedPolygonVerts.Select(v => m.GetVertex(v).z));
        }
    }
}
