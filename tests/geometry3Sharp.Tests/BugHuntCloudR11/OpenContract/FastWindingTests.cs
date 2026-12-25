using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.OpenContract
{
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
