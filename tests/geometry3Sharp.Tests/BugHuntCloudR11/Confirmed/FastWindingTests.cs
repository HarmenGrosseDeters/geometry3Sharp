using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    public class WindA_05_ZeroAreaCluster
    {
        // Promise: "r: max distance from p to triangles", "Evaluate first-order FWN approximation at point q".
        // Input: one collapsed triangle (0,0,0) (1,0,0) (2,0,0), q = (0,0,5). Its solid angle, so its winding number, is 0.
        // The code: p = 0/0 = NaN, r = NaN, and the value is NaN.
        [Fact]
        public void CollapsedTriangleGivesZero()
        {
            DMesh3 mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int t = mesh.AppendTriangle(a, b, c);

            Vector3d p = Vector3d.Zero, order1 = Vector3d.Zero; Matrix3d order2 = Matrix3d.Zero; double r = 0;
            FastTriWinding.ComputeCoeffs(mesh, new List<int>() { t }, ref p, ref r, ref order1, ref order2);
            Vector3d q = new Vector3d(0, 0, 5);
            double w1 = FastTriWinding.EvaluateOrder1Approx(ref p, ref order1, ref q);
            double w2 = FastTriWinding.EvaluateOrder2Approx(ref p, ref order1, ref order2, ref q);
            Assert.True(w1 == 0 && w2 == 0, "expected 0 and 0, actual " + w1 + " and " + w2 + ", radius " + r);
        }

        // Input: one point (1,0,0), normal +z, area 0, q = (0,0,5). FastPointWinding.ExactEval gives 0/(4 pi) * ... = 0.
        // The code: p = (0 * x) / 0 = NaN, and the value is NaN.
        [Fact]
        public void PointWithoutAreaGivesZero()
        {
            DMesh3 points = new DMesh3(true);
            int v = points.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), new Vector3f(0, 0, 1)));

            Vector3d p = Vector3d.Zero, order1 = Vector3d.Zero; Matrix3d order2 = Matrix3d.Zero; double r = 0;
            FastPointWinding.ComputeCoeffs(points, new List<int>() { v }, new double[] { 0.0 }, ref p, ref r, ref order1, ref order2);
            Vector3d q = new Vector3d(0, 0, 5);
            double w1 = FastPointWinding.EvaluateOrder1Approx(ref p, ref order1, ref q);
            double w2 = FastPointWinding.EvaluateOrder2Approx(ref p, ref order1, ref order2, ref q);
            Assert.True(w1 == 0 && w2 == 0, "expected 0 and 0, actual " + w1 + " and " + w2 + ", radius " + r);
        }
    }
}
