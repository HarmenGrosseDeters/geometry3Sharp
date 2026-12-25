using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.mcB
{
    public class MarchingCubesReaderBTests
    {
        static ImplicitHalfSpace3d BelowX(double c)
        {
            return new ImplicitHalfSpace3d { Origin = new Vector3d(c, 0, 0), Normal = Vector3d.AxisX };
        }

        // largest distance of a vertex from the plane x = c, and the x of that vertex
        static double WorstX(DMesh3 mesh, double c, out double x)
        {
            double worst = 0;
            x = c;
            foreach (Vector3d v in mesh.Vertices()) {
                double d = Math.Abs(v.x - c);
                if (d > worst) { worst = d; x = v.x; }
            }
            return worst;
        }

        static void AssertPlane(DMesh3 mesh, double c, double tol, string what)
        {
            Assert.True(mesh.TriangleCount > 0, what + ": expected the plane x = " + c + ", actual: an empty mesh");
            double x;
            double worst = WorstX(mesh, c, out x);
            Assert.True(worst <= tol, what + ": expected all vertices at x = " + c + ", actual: a vertex at x = " + x.ToString("R"));
        }

        // S1. Promise: "Implicit: this is the function we will evaluate"; "Follow isosurface components from seed cells".
        // Hand calculation: the field x - 0.45 is linear, so its surface is the plane x = 0.45. The second call keeps the corner
        // values of the first one (corner_values_grid is not reset) and returns the old plane x = 0.3.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MarchingCubesPro_GenerateContinuation_SecondCallKeepsTheOldField(bool parallel)
        {
            var mc = new MarchingCubesPro {
                Implicit = BelowX(0.3), Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)), CubeSize = 0.25,
                ParallelCompute = parallel
            };
            mc.GenerateContinuation(new[] { new Vector3d(0.3, 0.6, 0.6) });
            AssertPlane(mc.Mesh, 0.3, 1e-6, "first call");

            mc.Implicit = BelowX(0.45);
            mc.GenerateContinuation(new[] { new Vector3d(0.45, 0.6, 0.6) });
            AssertPlane(mc.Mesh, 0.45, 1e-6, "second call with another field");
        }

        // S1, other trigger. Promise: "Bounds: bounding-box we will mesh inside of. We use the min-corner and the
        // width/height/depth". Only the box moves (same cell counts); the surface x = 0.3 is still inside it.
        // The stale corner values belong to the old positions: the seed cell has no crossing and the mesh is empty.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MarchingCubesPro_GenerateContinuation_SecondCallIgnoresMovedBounds(bool parallel)
        {
            var mc = new MarchingCubesPro {
                Implicit = BelowX(0.3), Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)), CubeSize = 0.25,
                ParallelCompute = parallel
            };
            var seeds = new[] { new Vector3d(0.3, 0.6, 0.6) };
            mc.GenerateContinuation(seeds);
            AssertPlane(mc.Mesh, 0.3, 1e-6, "first call");

            mc.Bounds = new AxisAlignedBox3d(new Vector3d(0.125, 0.125, 0.125), new Vector3d(1.125, 1.125, 1.125));
            mc.GenerateContinuation(seeds);
            AssertPlane(mc.Mesh, 0.3, 1e-6, "second call with moved bounds");
        }

        // S4 (the case x = -1 is the control). Promise: "Follow isosurface components from seed cells", guide: "Surface-following iso-surface from seed points
        // only". (1,0,0) and (-1,0,0) both lie on the unit sphere, so both must give the closed sphere. The first one falls into
        // the cell outside the sphere, whose corners are all >= 0, and gives an empty mesh.
        [Theory]
        [InlineData(-1.0)]
        [InlineData(1.0)]
        public void MarchingCubesPro_GenerateContinuation_SurfaceSeedOnAGridPlaneGivesAnEmptyMesh(double x)
        {
            var mc = new MarchingCubesPro {
                Implicit = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1 },
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 2.0), CubeSize = 0.25, ParallelCompute = false
            };
            mc.GenerateContinuation(new[] { new Vector3d(x, 0, 0) });
            Assert.True(mc.Mesh.TriangleCount > 0, "seed (" + x + ",0,0) on the sphere: expected the closed sphere, actual: 0 triangles");
            Assert.True(mc.Mesh.IsClosed(), "seed (" + x + ",0,0): expected a closed mesh, actual: open");
        }

        // S2. Promise: "IsoValue: mesh surface will be at this isovalue. Normally 0 unless you want offset surface or field is
        // not a distance-field". The field f = x is linear, so linear interpolation gives x = 5000000.1 up to double rounding
        // (1e-9). The corner values are rounded to float first (steps of 0.5 here) and the plane comes out at 5000000.2625,
        // 2.6 cells away.
        [Fact]
        public void MarchingCubesPro_Generate_LargeIsoValueIsRoundedToFloat()
        {
            const double iso = 5000000.1;
            var mc = new MarchingCubesPro {
                Implicit = BelowX(0), IsoValue = iso, CubeSize = 0.0625, ParallelCompute = false,
                Bounds = new AxisAlignedBox3d(new Vector3d(5000000, 0, 0), new Vector3d(5000001, 1, 1))
            };
            mc.Generate();
            AssertPlane(mc.Mesh, iso, 1e-3, "field x at level 5000000.1");
        }

        sealed class TwoBalls : ImplicitFunction3d
        {
            public double Value(ref Vector3d p)
            {
                return Math.Min((p - new Vector3d(1, 1, 1)).Length, (p - new Vector3d(65537, 1, 1)).Length) - 0.6;
            }
        }

        // S3. Promise: "Run MC algorithm and generate Output mesh"; the enum text names the limit of 65535 cells for
        // LinearEdges only. Each ball holds one grid corner, so by hand each gives an octahedron (6 vertices, 8 triangles).
        // The 16-bit corner hash maps the second ball onto the first one, which is lost without a word.
        [Fact]
        public void MarchingCubesPro_Generate_MoreThan65535CellsLosesAComponent()
        {
            var mc = new MarchingCubesPro {
                Implicit = new TwoBalls(), CubeSize = 1, ParallelCompute = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(65540, 2, 2))
            };
            mc.Generate();
            double maxX = 0;
            foreach (Vector3d v in mc.Mesh.Vertices())
                maxX = Math.Max(maxX, v.x);
            Assert.True(mc.Mesh.VertexCount == 12 && mc.Mesh.TriangleCount == 16 && Math.Abs(maxX - 65537.6) < 1e-3,
                "expected 12 vertices, 16 triangles, max x 65537.6; actual " + mc.Mesh.VertexCount + " vertices, "
                + mc.Mesh.TriangleCount + " triangles, max x " + maxX.ToString("R"));
        }
    }
}
