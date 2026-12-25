using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.mcA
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

        // Promise (XML of GenerateContinuation): "Follow isosurface components from seed cells", of the Implicit that is set now.
        // The second call has the same cell counts, so the grid of samples of the first call is used again.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MarchingCubesPro_GenerateContinuation_SecondCallUsesSamplesOfTheOldField(bool parallel)
        {
            var mc = new MarchingCubesPro {
                Bounds = new AxisAlignedBox3d(new Vector3d(-1.6, -1.6, -1.6), new Vector3d(1.6, 1.6, 1.6)),
                CubeSize = 0.25, IsoValue = 0, ParallelCompute = parallel
            };
            mc.Implicit = new Func3(p => Dist(p, 0, 0, 0) - 1.0);
            mc.GenerateContinuation(new[] { new Vector3d(1.0, 0, 0) });
            Assert.True(mc.Mesh.TriangleCount > 0);

            mc.Implicit = new Func3(p => Dist(p, 0, 0, 0) - 1.1);
            mc.GenerateContinuation(new[] { new Vector3d(1.1, 0, 0) });
            Assert.True(mc.Mesh.TriangleCount > 0, "expected a sphere of radius 1.1, actual: an empty mesh");
            double min = double.MaxValue, max = 0;
            foreach (Vector3d v in mc.Mesh.Vertices()) {
                min = Math.Min(min, v.Length);
                max = Math.Max(max, v.Length);
            }
            // linear interpolation along an edge of a distance field: at most h^2 / (8 r) = 0.0071 inside the sphere
            Assert.True(min > 1.09 && max < 1.101, "expected vertices at radius 1.09 to 1.10, actual " + min + " to " + max);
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

        // Promise (IsoValue): "mesh surface will be at this isovalue". The field is linear, so interpolation along an edge is exact and
        // every vertex lies at x = IsoValue. The samples are rounded to float (steps of 0.5 at 5e6).
        [Fact]
        public void MarchingCubesPro_Generate_LargeIsoValueSurfaceMoreThanACellOff()
        {
            const double iso = 5000003.4;
            var mc = new MarchingCubesPro {
                Implicit = new Func3(p => p.x), IsoValue = iso, CubeSize = 0.1, ParallelCompute = false,
                Bounds = new AxisAlignedBox3d(new Vector3d(5000003, 0, 0), new Vector3d(5000004, 0.3, 0.3))
            };
            mc.Generate();
            Assert.True(mc.Mesh.TriangleCount > 0);
            double worst = 0, at = iso;
            foreach (Vector3d v in mc.Mesh.Vertices())
                if (Math.Abs(v.x - iso) > worst) { worst = Math.Abs(v.x - iso); at = v.x; }
            Assert.True(worst < 0.001, "expected every vertex at x = " + iso + ", actual " + at + " (off by " + worst + ", cells are 0.1)");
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
