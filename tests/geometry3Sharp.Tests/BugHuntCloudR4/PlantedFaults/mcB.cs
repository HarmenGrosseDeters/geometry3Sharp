using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.PlantedFaults.mcB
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

        sealed class TwoBalls : ImplicitFunction3d
        {
            public double Value(ref Vector3d p)
            {
                return Math.Min((p - new Vector3d(1, 1, 1)).Length, (p - new Vector3d(65537, 1, 1)).Length) - 0.6;
            }
        }

    }
}
