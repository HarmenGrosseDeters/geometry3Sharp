using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.OpenContract.dcA
{
    public class DualContouringHuntTests
    {
        class Fn : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d p) { return F(p); }
        }

        static double MaxNorm(Vector3d v) { return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))); }

        static AxisAlignedBox3d Cube(double half)
        {
            return new AxisAlignedBox3d(new Vector3d(-half, -half, -half), new Vector3d(half, half, half));
        }

        // sign-changing edges of the grid from Bounds.Min with ceil(size / cell) + 1 nodes per axis, counted here
        static int SignChangingEdges(Func<Vector3d, bool> inside, AxisAlignedBox3d b, double cell)
        {
            int n = (int)Math.Ceiling((b.Max.x - b.Min.x) / cell) + 1;
            var v = new bool[n, n, n];
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k)
                v[i, j, k] = inside(b.Min + cell * new Vector3d(i, j, k));
            int count = 0;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k) {
                if (i + 1 < n && v[i, j, k] != v[i + 1, j, k]) count++;
                if (j + 1 < n && v[i, j, k] != v[i, j + 1, k]) count++;
                if (k + 1 < n && v[i, j, k] != v[i, j, k + 1]) count++;
            }
            return count;
        }

        // S7. Promise (CoveredTriangles): "Triangles of the last Generate() that lie, by construction, inside the envelope of their grid edge": never
        // more than the mesh has. All options at their defaults.
        [Fact]
        public void DualContouring_CoveredTriangles_CountsTrianglesThatAreNotInTheMesh()
        {
            var dc = new DualContouring() {
                Implicit = new Fn() { F = p => MaxNorm(p) - 0.97 }, InsideIsLess = true, CellSize = 0.1, Bounds = Cube(1.55)
            };
            dc.Generate();
            Assert.True(dc.CoveredTriangles <= dc.Mesh.TriangleCount, "expected at most " + dc.Mesh.TriangleCount + " (the triangles of the mesh), actual "
                + dc.CoveredTriangles);
        }

    }
}
