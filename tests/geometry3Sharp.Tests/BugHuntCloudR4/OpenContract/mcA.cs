using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.OpenContract.mcA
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

        // Promise (class doc): "mesh surface will be at this isovalue"; only LinearEdges documents a limit of 65535 cells per axis,
        // the default mode returns a mesh with the second ball missing (the edge keys keep 16 bits per index).
        [Fact]
        public void MarchingCubesPro_Generate_MoreThan65535CellsLosesASecondComponent()
        {
            var mc = new MarchingCubesPro {
                Implicit = new Func3(p => Math.Min(Dist(p, 10, 0, 0), Dist(p, 65546, 0, 0)) - 1.3),
                Bounds = new AxisAlignedBox3d(new Vector3d(0, -2.5, -2.5), new Vector3d(65550, 2.5, 2.5)),
                CubeSize = 1, IsoValue = 0, ParallelCompute = false
            };
            bool refused = false;
            try { mc.Generate(); } catch (ArgumentException) { refused = true; }    // a refusal, as LinearEdges has, would be right too
            if (refused)
                return;
            double maxX = double.MinValue;
            foreach (Vector3d v in mc.Mesh.Vertices())
                maxX = Math.Max(maxX, v.x);
            Assert.True(maxX > 65546, "expected a second ball around x = 65546, actual largest x " + maxX + ", triangles " + mc.Mesh.TriangleCount);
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

    }
}
