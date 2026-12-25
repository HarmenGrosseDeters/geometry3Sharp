using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.PlantedFaults.dcB
{
    public class DualContouringFindingsTests
    {
        sealed class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Volume(DMesh3 m, Vector3d c)
        {
            double v = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i i = m.GetTriangle(t);
                v += (m.GetVertex(i.a) - c).Dot((m.GetVertex(i.b) - c).Cross(m.GetVertex(i.c) - c)) / 6;
            }
            return v;
        }
        static double Ball(double r) { return 4.0 / 3.0 * Math.PI * r * r * r; }

        static DualContouring UniformSphere(double cell)
        {
            return new DualContouring() {
                Implicit = new Fn(p => p.Length - 1), InsideIsLess = true, CellSize = cell, Simplify = false,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.5)
            };
        }

        // S1. Promise (DualContouring.Qef.cs, solve_qef): "minimize the QEF over the cell instead. It is convex, so the minimum is the best
        // feasible one of ... the solutions with 1, 2 or 3 coordinates fixed at the cell bounds".
        // Planes 0.6y+0.8z=0.7, 0.6x+0.8y=1.18, z=0.5 meet at (1.3, 0.5, 0.5), outside the unit cell; the points are on edges of the cell. By hand, with x = 0.99
        // (margin 0.01): y + 0.48 z = 0.8888, 0.48 y + 1.64 z = 1.06, so y = 0.948832 / 1.4096 = 0.673121, z = 0.633376 / 1.4096 = 0.449330.
        [Fact]
        public void DualContouring_SolveQef_MinimumOnACellFaceIsMissed()
        {
            Vector3d[] pts = { new Vector3d(0, 1, 0.125), new Vector3d(1, 0.725, 0), new Vector3d(0, 0, 0.5) };
            Vector3d[] nrm = { new Vector3d(0, 0.6, 0.8), new Vector3d(0.6, 0.8, 0), new Vector3d(0, 0, 1) };
            Func<Vector3d, double> err = p => {
                double e = 0;
                for (int i = 0; i < 3; ++i) { double d = nrm[i].Dot(p - pts[i]); e += d * d; }
                return e;
            };
            Vector3d mass, plane; bool feature;
            Vector3d x = new DualContouring().solve_qef(new SymmetricEigenSolver(3, 64), Vector3d.Zero, 1.0, new List<int> { 0, 1, 2 }, pts, nrm, out mass, out plane, out feature);
            // brute force over the cell shrunk by the margin
            double best = double.MaxValue; Vector3d at = Vector3d.Zero;
            for (int i = 0; i <= 49; ++i) for (int j = 0; j <= 49; ++j) for (int k = 0; k <= 49; ++k) {
                var p = new Vector3d(0.01 + 0.02 * i, 0.01 + 0.02 * j, 0.01 + 0.02 * k);
                double e = err(p);
                if (e < best) { best = e; at = p; }
            }
            var expected = new Vector3d(0.99, 0.948832 / 1.4096, 0.633376 / 1.4096);
            Assert.True(err(x) <= best && x.Distance(expected) < 1e-6,
                "expected vertex " + expected + " (error " + err(expected) + ", best of a brute force grid " + best + " at " + at + "), actual " + x + " (error " + err(x) + ")");
        }

    }
}
