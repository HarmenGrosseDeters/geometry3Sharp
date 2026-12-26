using System; using System.Collections.Generic; using System.Linq; using g3; using gs; using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M3_10_NaNVerticesOnBoxSides
    {
        // A small rectangle goes into the middle of the top of a cube with 3 x 3 squares per face. The insertion only touches
        // the triangles under the polygon: every vertex of the result has finite coordinates.
        [Fact]
        public void Insert_LeavesAllVerticesFinite()
        {
            DMesh3 m = BugHuntMeshes.Box(4);
            var rect = new Polygon2d(new[] { new Vector2d(-0.2, -0.25), new Vector2d(0.3, -0.25), new Vector2d(0.3, 0.15), new Vector2d(-0.2, 0.15) });
            int seed = new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(0.05, 0.02, 1));
            var insert = new MeshInsertProjectedPolygon(m, rect, new Frame3f(new Vector3d(0, 0, 1)), seed);
            Assert.True(insert.Insert());
            Assert.Equal(0, m.VertexIndices().Count(v => !m.GetVertex(v).IsFinite));
        }
    }
}
