using System;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.OpenContract.mcB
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

        sealed class TwoBalls : ImplicitFunction3d
        {
            public double Value(ref Vector3d p)
            {
                return Math.Min((p - new Vector3d(1, 1, 1)).Length, (p - new Vector3d(65537, 1, 1)).Length) - 0.6;
            }
        }

    }
}
