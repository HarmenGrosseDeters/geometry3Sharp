using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests;
using Xunit;

namespace BugHuntCloudR4.OpenContract.wcA
{
    // (DualContouring.GenerateFinished is a mutable static: tests that set it run in this non-parallel collection)
    [Collection("DualContouringDiagnostics")]
    public class WindingContouringHuntTests
    {
        static int V(DMesh3 m, double x, double y, double z) { return m.AppendVertex(new Vector3d(x, y, z)); }

        // the tetrahedron a, b, c, d without its face (a, b, c): one hole with 3 corners, filled by exactly one triangle
        static void AppendOpenTet(DMesh3 m, int a, int b, int c, int d)
        {
            m.AppendTriangle(a, d, b);
            m.AppendTriangle(b, d, c);
            m.AppendTriangle(c, d, a);
        }

        static DMesh3 Cube(Vector3d min, double size)
        {
            double h = 0.5 * size;
            return new TrivialBox3Generator() { Box = new Box3d(min + h * Vector3d.One, h * Vector3d.One) }.Generate().MakeDMesh();
        }

        // a box |x|, |y| <= 1 from z = -3 up to a saddle-shaped open top: heights 1 at (1,1), (-1,-1) and -1 at (-1,1), (1,-1); mapped by f.
        // Returns the ids of the 4 top corners
        static int[] AppendSaddleBody(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            double[] x = { 1, -1, -1, 1 }, y = { 1, 1, -1, -1 }, h = { 1, -1, 1, -1 };
            int[] b = new int[4], t = new int[4];
            for (int i = 0; i < 4; ++i) {
                b[i] = m.AppendVertex(f(new Vector3d(x[i], y[i], -3)));
                t[i] = m.AppendVertex(f(new Vector3d(x[i], y[i], h[i])));
            }
            m.AppendTriangle(b[0], b[2], b[1]);
            m.AppendTriangle(b[0], b[3], b[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(b[i], b[j], t[j]);
                m.AppendTriangle(b[i], t[j], t[i]);
            }
            return t;
        }

        // S3. Promises (OrientedCopy): "Compacted copy with inside-out parts flipped, so that the winding number is +1 inside"; (Solidify)
        // "with inside-out parts flipped so inverted inputs still give their solid".
        // A correct closed cube beside an inside-out 3 x 3 x 3 box that lacks one triangle: the cube's centre is inside the cube, so the result must
        // contain it. By hand the capped volume is 1 - 27 < 0: everything is reversed, also the cube.
        [Fact]
        public void WindingContouring_OrientedCopy_TurnsCorrectClosedSolidInsideOut()
        {
            DMesh3 m = Cube(Vector3d.Zero, 1);
            DMesh3 open = Cube(new Vector3d(5, 0, 0), 3);
            open.RemoveTriangle(3, true, false);
            open.ReverseOrientation(false);
            MeshEditor.Append(m, open);
            Vector3d centre = new Vector3d(0.5, 0.5, 0.5);
            double w = new DMeshAABBTree3(WindingContouring.OrientedCopy(m), true).WindingNumber(centre);
            var s = new MeshWindingNumberSolidify(m) { Adaptive = true, CellSize = 0.25 };
            Assert.True(s.Compute());
            double r = new DMeshAABBTree3(s.Result, true).WindingNumber(centre);
            Assert.True(w > 0.5 && r > 0.5, "winding number at the centre of the closed cube: expected about 1 in the oriented copy and in the solid, actual "
                + w + " and " + r);
        }

    }
}
