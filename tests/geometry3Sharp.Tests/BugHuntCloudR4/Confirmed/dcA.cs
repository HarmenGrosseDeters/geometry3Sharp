using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.Confirmed.dcA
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

        // S2. Promise (ClampedFaceVertices): "face vertices not placed at the in-face QEF point of their segment (it was outside the region that keeps
        // the fans of the face apart, or the Hermite data was missing): the sharpness there is not kept".
        // A block with two overlapping box voids (half width 0.6 cells) around the nodes (1,1,0) and (1,0,1). On the face x = 1, 0 <= y, z <= 1 the
        // material ends in the corners (y, z) = (0.4, 0.4) and (0.6, 0.6): the tangent lines y = 0.4, z = 0.4 and y = 0.6, z = 0.6 meet there, inside
        // the allowed triangles.
        [Fact]
        public void DualContouring_Generate_FaceVertexOfAnUnrefinedGridIsNotOnTheCrease()
        {
            Func<Vector3d, double> f = p => {
                double voids = Math.Min(MaxNorm(p - new Vector3d(1, 1, 0)), MaxNorm(p - new Vector3d(1, 0, 1))) - 0.6;
                return Math.Min(voids, 3.3 - MaxNorm(p - new Vector3d(1, 0.5, 0.5)));      // > 0 in the material
            };
            var dc = new DualContouring() {
                Implicit = new Fn() { F = f }, CellSize = 1, Bounds = new AxisAlignedBox3d(new Vector3d(-4, -4, -4), new Vector3d(6, 5, 5)),
                Simplify = false, ResolveSelfIntersections = false
            };
            dc.Generate();
            Assert.Equal(2, dc.FaceVertices);
            double d0 = double.MaxValue, d1 = double.MaxValue;
            foreach (int v in dc.Mesh.VertexIndices()) {
                Vector3d p = dc.Mesh.GetVertex(v);
                d0 = Math.Min(d0, p.Distance(new Vector3d(1, 0.4, 0.4)));
                d1 = Math.Min(d1, p.Distance(new Vector3d(1, 0.6, 0.6)));
            }
            Assert.True(d0 < 1e-6 && d1 < 1e-6 && dc.ClampedFaceVertices == 0, "expected vertices on the creases at (1, 0.4, 0.4) and (1, 0.6, 0.6) and "
                + "0 clamped face vertices, actual distances " + d0 + ", " + d1 + ", clamped " + dc.ClampedFaceVertices);
        }

    }
}
