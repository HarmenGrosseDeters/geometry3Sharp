using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.Confirmed.mcA
{
    public class MarchingCubesHuntTests
    {
        sealed class Func3 : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Func3(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Dist(Vector3d p, double x, double y, double z)
        {
            double dx = p.x - x, dy = p.y - y, dz = p.z - z;
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        // Promise (class doc): "the result is closed if the surface does not leave Bounds"; find_iso: "so that the vertices around a
        // corner stay distinct and the mesh manifold". A plate of 10 x 10 x 4 cells with a bore of radius 3 cells, all coordinates exact.
        static DMesh3 PlateWithBore(double origin, bool parallel)
        {
            double h = 1.0 / 4096;
            var mc = new MarchingCubes {
                Implicit = new Func3(p => {
                    double x = p.x - origin, y = p.y - origin, z = p.z - origin;
                    double plate = Math.Max(Math.Max(Math.Abs(x) - 5 * h, Math.Abs(y) - 5 * h), Math.Abs(z) - 2 * h);
                    double bore = Math.Max(Math.Sqrt((x - h) * (x - h) + (y - h) * (y - h)) - 3 * h, Math.Abs(z) - 3 * h);
                    return Math.Max(plate, -bore);
                }),
                Bounds = new AxisAlignedBox3d(new Vector3d(origin - 9 * h, origin - 9 * h, origin - 9 * h),
                                              new Vector3d(origin + 9 * h, origin + 9 * h, origin + 9 * h)),
                CubeSize = h, IsoValue = 0, ParallelCompute = parallel
            };
            mc.Generate();
            return mc.Mesh;
        }

        [Fact]
        public void MarchingCubes_Generate_FarFromOriginDropsTrianglesAndLeavesHoles()
        {
            Assert.True(PlateWithBore(0, false).IsClosed(), "the same plate at the origin is closed");
            DMesh3 mesh = PlateWithBore(4194304, false);
            int open = 0;
            foreach (int eid in mesh.BoundaryEdgeIndices())
                open++;
            Assert.True(mesh.TriangleCount > 0 && open == 0,
                "expected a closed mesh (0 boundary edges), actual " + open + " boundary edges, " + mesh.TriangleCount + " triangles");
        }
    }
}
