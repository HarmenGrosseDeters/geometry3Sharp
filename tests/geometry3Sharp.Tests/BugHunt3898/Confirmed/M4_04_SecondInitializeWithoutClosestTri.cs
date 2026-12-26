using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_04_SecondInitializeWithoutClosestTri
    {
        // Reuse: Initialize() may be called again after the public options changed; the result must be that of a new instance.
        // Independent value: a sample above the box [-1,1]^3 is compared with the distance formula of a box.
        [Fact]
        public void SecondRunWithFinerGrid_GivesTheDistance()
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var sdf = new CachingMeshSDF(mesh, 0.5, new DMeshAABBTree3(mesh, true)) { WantClosestTriGrid = true };
            sdf.Initialize();
            sdf.WantClosestTriGrid = false;
            sdf.CellSize = 0.125f;
            sdf.MaxOffsetDistance = 4;
            sdf.Initialize();

            var idx = new Vector3i(sdf.Dimensions.x / 2, sdf.Dimensions.y / 2, sdf.Dimensions.z * 5 / 8);
            Vector3d p = sdf.GridOriginD + 0.125 * new Vector3d(idx.x, idx.y, idx.z);
            double dx = Math.Max(Math.Abs(p.x) - 1, 0), dy = Math.Max(Math.Abs(p.y) - 1, 0), dz = Math.Max(Math.Abs(p.z) - 1, 0);
            float value = 0;
            Exception thrown = Record.Exception(() => value = sdf.GetValue(idx));
            Assert.Null(thrown);
            Assert.Equal(Math.Sqrt(dx * dx + dy * dy + dz * dz), value, 5);
        }
    }
}
