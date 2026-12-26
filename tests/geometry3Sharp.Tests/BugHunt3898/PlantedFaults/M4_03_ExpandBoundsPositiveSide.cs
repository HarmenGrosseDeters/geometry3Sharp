using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_03_ExpandBoundsPositiveSide
    {
        // CachingMeshSDF.ExpandBounds: "Bounds of grid will be expanded this much in positive and negative directions."
        // The box is [-1,1]^3, so with ExpandBounds = (3,3,3) the samples must reach at least from -4 to +4 (less than one cell of rounding).
        [Fact]
        public void Grid_IsExpandedOnBothSides()
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var sdf = new CachingMeshSDF(mesh, 0.25, new DMeshAABBTree3(mesh, true)) { ExpandBounds = new Vector3d(3, 3, 3) };
            sdf.Initialize();

            Vector3i n = sdf.Dimensions;
            Vector3d first = sdf.GridOriginD;
            Vector3d last = first + (double)sdf.CellSize * new Vector3d(n.x - 1, n.y - 1, n.z - 1);
            Assert.True(first.x <= -4 && first.y <= -4 && first.z <= -4, $"first sample {first}");
            Assert.True(last.x > 4 - 0.25 && last.y > 4 - 0.25 && last.z > 4 - 0.25, $"last sample {last}, expected about (4,4,4) or more");
        }
    }
}
