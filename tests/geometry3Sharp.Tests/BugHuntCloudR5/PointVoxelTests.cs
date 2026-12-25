using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.PointVoxel
{
    public class PointVoxelTests
    {
        static Vector3d AreaVector(DMesh3 m, int tid)
        {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
            return 0.5 * (b - a).Cross(c - a);
        }

        // The points are double and so are the generated vertices, but the splat is built in a float frame.
        // At 5e6 a float step is 0.5: the three corners of a splat of radius 0.1 become one point.
        [Fact]
        public void PointSplats_FarFromOrigin_KeepTheirPlaceAndSize()
        {
            Vector3d p = new Vector3d(5000000.3, 4000000.6, 100.25);
            const double radius = 0.1;
            DMesh3 m = PointSplatsGenerator.Generate(new int[] { 0 }, i => p, i => Vector3d.AxisZ, radius);

            Assert.Equal(3, m.VertexCount);
            Assert.Equal(1, m.TriangleCount);
            // equilateral triangle with circumradius r: area = 3 sqrt(3) / 4 r^2
            double area = 3 * Math.Sqrt(3) / 4 * radius * radius;
            Assert.Equal(area, AreaVector(m, 0).z, 6);
            for (int vid = 0; vid < 3; ++vid) {
                double d = (m.GetVertex(vid) - p).Length;
                Assert.True(Math.Abs(d - radius) < 1e-6, "corner " + vid + " is " + d + " from its point, expected " + radius);
            }
        }

        // The normal is the unnormalized cross product of a triangle with legs of 1e-4, length 1e-8. The stored normal
        // is right (1,0,0), but the float frame takes the vector for zero, and the triangle lies in the XY plane.
        [Fact]
        public void PointSplats_ShortNormal_TriangleIsPerpendicularToIt()
        {
            Vector3d n = new Vector3d(0, 1e-4, 0).Cross(new Vector3d(0, 0, 1e-4));
            DMesh3 m = PointSplatsGenerator.Generate(new int[] { 0 }, i => Vector3d.Zero, i => n, 1.0);

            Vector3f stored = m.GetVertexNormal(0);
            Assert.True(Math.Abs(stored.x - 1) < 1e-6, "stored normal " + stored);
            double area = 3 * Math.Sqrt(3) / 4;
            Vector3d v = AreaVector(m, 0);
            Assert.True((v - new Vector3d(area, 0, 0)).Length < 1e-5, "area vector " + v + ", expected (" + area + ",0,0)");
        }

        // "if set, we assign colors to each block": the function is called once per face, not once per block, so a
        // function that draws a new colour on every call paints the six faces of one block differently.
        [Fact]
        [Trait("Kind", "OpenContract")]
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
