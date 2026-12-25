using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.PointVoxel
{
    [Trait("BugHunt", "OpenContract")]
    public class PointVoxelTests
    {
        static Vector3d AreaVector(DMesh3 m, int tid)
        {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
            return 0.5 * (b - a).Cross(c - a);
        }

        // "if set, we assign colors to each block": the function is called once per face, not once per block, so a
        // function that draws a new colour on every call paints the six faces of one block differently.
        [Fact]
        public void VoxelSurface_ColorSource_GivesOneColorPerBlock()
        {
            var grid = new Bitmap3(new Vector3i(3, 3, 3));
            grid.Set(new Vector3i(1, 1, 1), true);
            int calls = 0;
            var gen = new VoxelSurfaceGenerator() {
                Voxels = grid,
                ColorSourceF = idx => new Colorf((calls++) * 0.125f, 0f, 0f)
            };
            gen.Generate();

            DMesh3 m = gen.Meshes[0];
            Assert.Equal(24, m.VertexCount);
            float first = m.GetVertexColor(0).x;
            foreach (int vid in m.VertexIndices())
                Assert.Equal(first, m.GetVertexColor(vid).x);
        }
    }
}
