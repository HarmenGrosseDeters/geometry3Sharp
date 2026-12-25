using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    public class WindA_01_TrapezoidLastSample
    {
        // Promise: name "TrapezoidRule" with numSamples samples; the trapezoid rule is exact for constant and linear functions.
        // Input: f(x) = 1 on [0,1], 3 samples (0, 0.5, 1), h = 0.5.
        // Exact: 0.5 * (0.5*1 + 1 + 0.5*1) = 1. The code (loop to i < numSamples - 2) leaves out the sample at 0.5: 0.5.
        [Fact]
        public void ConstantFunctionThreeSamples()
        {
            double r = Integrate1d.TrapezoidRule(3, 0.0, 1.0, (x, d) => 1.0, null);
            Assert.True(Math.Abs(r - 1.0) < 1e-12, "expected 1, actual " + r.ToString("R"));
        }

        // Input: f(x) = x on [0,2], 101 samples. Exact: 2. The code leaves out x = 1.98 (times h = 0.02): 1.9604.
        [Fact]
        public void LinearFunctionManySamples()
        {
            double r = Integrate1d.TrapezoidRule(101, 0.0, 2.0, (x, d) => x, null);
            Assert.True(Math.Abs(r - 2.0) < 1e-12, "expected 2, actual " + r.ToString("R"));
        }
    }


    public class WindA_02_TransformedEmptyBox
    {
        // Promise: "AABB of transformed AABB (corners)"; AxisAlignedBox3d.Empty is the "Inverted empty-box sentinel".
        // Input: the bounds of a mesh without vertices, moved by (1,0,0). A moved empty set is empty (Max < Min).
        // The code takes the 8 corners of the inverted box, at +-MaxValue: [-MaxValue, MaxValue]^3, which contains every point.
        [Fact]
        public void MovedBoundsOfEmptyMeshAreEmpty()
        {
            AxisAlignedBox3d empty = new DMesh3().GetBounds();
            Func<Vector3d, Vector3d> move = (v) => v + new Vector3d(1, 0, 0);
            AxisAlignedBox3d r = BoundsUtil.Bounds(ref empty, move);
            Assert.False(r.Contains(new Vector3d(5, 0, 0)),
                "expected an empty box, actual one that contains (5,0,0): min.x " + r.Min.x.ToString("R") + " max.x " + r.Max.x.ToString("R"));
        }
    }


    public class WindA_03_RombergHighOrder
    {
        // Promise: name "RombergIntegral", "order", "Richardson extrapolation": order 20 halves the step 4 more times than order 16.
        // Input: sqrt(x) on [0,1], order 20 (2^19 + 1 evaluations). Exact: 2/3.
        // The error falls by 2^1.5 per order: with p2 = 4^k not overflowing it is -1.8e-10 at order 20, and -1.16e-8 at order 16 (python).
        // The code: int p2 = 4^16 wraps to 0, so column 16 copies the order-16 result: error 1.16e-8.
        [Fact]
        public void OrderAbove16ImprovesTheResult()
        {
            double r = Integrate1d.RombergIntegral(20, 0.0, 1.0, (x, d) => Math.Sqrt(x), null);
            double error = Math.Abs(r - 2.0 / 3.0);
            Assert.True(error < 1e-9, "expected 2/3 within 1e-9 (1.8e-10 by hand), actual " + r.ToString("R") + ", error " + error.ToString("R"));
        }
    }


    public class WindA_04_GaussianQuadratureDigits
    {
        // Promise: name "GaussianQuadrature", "Roots of the Legendre polynomial" of degree 5: exact for polynomials up to degree 9.
        // Input: f(x) = 1 on [0,2]. Exact: 2 (the weights must add up to 2).
        // The code: weights rounded to 10 digits, 2*(0.2369268850 + 0.4786286705) + 0.5688888889 = 1.9999999999 (error 1e-10, about 2e5 ulp).
        [Fact]
        public void ConstantFunction()
        {
            double r = Integrate1d.GaussianQuadrature(0.0, 2.0, (x, d) => 1.0, null);
            Assert.True(Math.Abs(r - 2.0) < 1e-13, "expected 2, actual " + r.ToString("R"));
        }
    }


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


    public class WindA_06_SmallTrianglesDropped
    {
        // Promise: "order1: first-order vector coeff" (the sum of area * normal); "triCache: optional precomputed triangle
        // centroid/normal/area", so leaving it out must not change the result.
        // Input: a square of side 1e-6 in the plane z = 0, 100 x 100 cells of 1e-8, two triangles each, normals +z.
        // Exact: sum of area * normal = (0, 0, 1e-6 * 1e-6) = (0, 0, 1e-12).
        // The code: each cross product is 1e-16 < 2.2e-16 (the absolute epsilon of Vector3d.Normalize), so every area is 0: (0,0,0).
        [Fact]
        public void FineGridOfSizeOneMicro()
        {
            const int n = 100;
            const double side = 1e-6;
            DMesh3 mesh = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    mesh.AppendVertex(new Vector3d(side * i / n, side * j / n, 0));
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    int v = j * (n + 1) + i;
                    mesh.AppendTriangle(v, v + 1, v + n + 2);
                    mesh.AppendTriangle(v, v + n + 2, v + n + 1);
                }
            }

            Vector3d p = Vector3d.Zero, order1 = Vector3d.Zero; Matrix3d order2 = Matrix3d.Zero; double r = 0;
            FastTriWinding.ComputeCoeffs(mesh, mesh.TriangleIndices(), ref p, ref r, ref order1, ref order2);
            Assert.True(Math.Abs(order1.z - 1e-12) < 1e-20, "expected order1.z = 1e-12, actual " + order1.z.ToString("R"));
        }
    }
}
