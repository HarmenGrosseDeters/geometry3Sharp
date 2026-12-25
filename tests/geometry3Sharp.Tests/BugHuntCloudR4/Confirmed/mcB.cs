using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.Confirmed.mcB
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

    }
}
