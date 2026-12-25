using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_05_StaleIntersectionsGrid
    {
        // IntersectionsGrid is the "grid of per-cell crossing or parity counts" of the grid that Initialize() set up. A result of the last
        // Initialize() has its dimensions; if that run computed no counts there is no such grid (null), as on a new instance.
        [Fact]
        public void SecondRunWithoutSigns_DoesNotReturnTheFirstCounts()
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var sdf = new CachingMeshSDF(mesh, 0.5, new DMeshAABBTree3(mesh, true)) { WantIntersectionsGrid = true };
            sdf.Initialize();
            sdf.ComputeSigns = false;
            sdf.CellSize = 0.25f;
            sdf.Initialize();

            Assert.Null(sdf.IntersectionsGrid);
        }
    }
}
