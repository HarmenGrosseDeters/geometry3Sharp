using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ArapMeshDeformer_B_ConfirmedTests
    {
        static Vector3d V(double x, double y, double z) { return new Vector3d(x, y, z); }

        // the unit square (0,0) (1,0) (1,1) (0,1), two triangles, with its corners mapped by f
        static int[] AddSquare(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            var v = new int[4];
            v[0] = m.AppendVertex(f(V(0, 0, 0)));
            v[1] = m.AppendVertex(f(V(1, 0, 0)));
            v[2] = m.AppendVertex(f(V(1, 1, 0)));
            v[3] = m.AppendVertex(f(V(0, 1, 0)));
            m.AppendTriangle(v[0], v[1], v[2]);
            m.AppendTriangle(v[0], v[2], v[3]);
            return v;
        }

        // a fixed wall [-1,1] x [-1,1] at z = 0 and a plate [-0.5,0.5] x [-0.25,0.25] at z = 1; all vertices are handles
        static DMesh3 WallAndPlate(out int[] wall, out int[] plate)
        {
            var m = new DMesh3();
            wall = AddSquare(m, p => V(2 * p.x - 1, 2 * p.y - 1, 0));
            plate = AddSquare(m, p => V(p.x - 0.5, 0.5 * p.y - 0.25, 1));
            return m;
        }

        static Dictionary<int, Vector3d> MovePlate(DMesh3 m, int[] wall, int[] plate, double dz)
        {
            var h = new Dictionary<int, Vector3d>();
            foreach (int v in wall) h[v] = m.GetVertex(v);
            foreach (int v in plate) h[v] = m.GetVertex(v) + V(0, 0, dz);
            return h;
        }

        // Promise: QuasiNewtonLocalSteps is the "Number of candidate steps of Settings.QuasiNewtonHistory that were evaluated (one local
        // step each, halvings included); 0 when it is off".
        // A strip (4 x 2 cells, ends are handles, the right end twisted) goes through a wall in step 2 of 2. The returned mesh is that of
        // step 1, which is the same solve as a path of one step to the half-way handles (all coordinates are dyadic, so the handles are equal).
        // Iterations, Residual and Energy of that solve are passed on; the three quasi-Newton counters are 0.
        [Fact]
        public void ComputePath_StoppedAtContact_LosesTheQuasiNewtonCounters()
        {
            var mesh = new DMesh3();
            int[] wall = AddSquare(mesh, p => V(2 * p.x - 1, 2 * p.y - 1, 0));
            var g = new int[5, 3];
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 5; ++i) g[i, j] = mesh.AppendVertex(V(-0.5 + 0.25 * i, -0.25 + 0.25 * j, 1));
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 4; ++i) {
                    mesh.AppendTriangle(g[i, j], g[i + 1, j], g[i + 1, j + 1]);
                    mesh.AppendTriangle(g[i, j], g[i + 1, j + 1], g[i, j + 1]);
                }
            var target = new Dictionary<int, Vector3d>();
            foreach (int v in wall) target[v] = mesh.GetVertex(v);
            for (int j = 0; j < 3; ++j) {
                target[g[0, j]] = mesh.GetVertex(g[0, j]) + V(0, 0, -1.5);
                target[g[4, j]] = mesh.GetVertex(g[4, j]) + V(0, 0, -1.5 + 0.25 * (j - 1));
            }
            var half = new Dictionary<int, Vector3d>();
            foreach (var h in target) {
                Vector3d r = mesh.GetVertex(h.Key);
                half[h.Key] = r + 0.5 * (h.Value - r);
            }

            var d = new ArapMeshDeformer(mesh);
            d.Options.QuasiNewtonHistory = 5;
            var reference = d.ComputePath(half, 1);
            Assert.True(reference.Status == ArapMeshDeformer.Status.Success || reference.Status == ArapMeshDeformer.Status.MaxIterations,
                "premise: status of the first half " + reference.Status);
            Assert.True(reference.HandleFraction == 1.0 && reference.QuasiNewtonLocalSteps > 0,
                "premise: the solve of the first half takes quasi-Newton steps, " + reference.QuasiNewtonLocalSteps);

            var stopped = d.ComputePath(target, 2);
            Assert.True(stopped.Status == ArapMeshDeformer.Status.StoppedAtContact, "premise: status " + stopped.Status);
            Assert.True(stopped.HandleFraction == 0.5, "premise: handle fraction " + stopped.HandleFraction.ToString("R"));
            Assert.True(stopped.Iterations == reference.Iterations,
                "premise: the result is that of step 1, iterations " + stopped.Iterations + " and " + reference.Iterations);
            Assert.True(stopped.QuasiNewtonLocalSteps == reference.QuasiNewtonLocalSteps,
                "the returned solve evaluated " + reference.QuasiNewtonLocalSteps + " quasi-Newton steps, QuasiNewtonLocalSteps is " + stopped.QuasiNewtonLocalSteps);
        }

        // Promise: Energy is the "Energy of the returned mesh divided by twice the weighted sum of squared rest edge lengths (dimensionless
        // ...); 0 for a rigid motion", with components weighted equally.
        // Two unit squares. Square A: all four corners are handles and x is stretched by 2. Square B: stays, one corner is free.
        // Weights: 0.5 for the four sides (cot 45 / 2), 0 for the diagonal. Twice the rest sum: 2 * 0.5 * 4 = 4 per square, 8 together.
        // Energy of A: the best rotation is I at every corner (covariance diag(1, 0.5)); each of the two x sides is 1 too long:
        // 2 * 0.5 * (1 + 1) = 2. Energy of B: 0. So Energy = 2 / 8 = 0.25; the code leaves A out and returns 0.
        [Fact]
        public void Energy_IgnoresAStretchedComponentWhoseVerticesAreAllHandles()
        {
            var mesh = new DMesh3();
            int[] a = AddSquare(mesh, p => p);
            int[] b = AddSquare(mesh, p => p + V(10, 0, 0));
            var h = new Dictionary<int, Vector3d>();
            foreach (int v in a) { Vector3d p = mesh.GetVertex(v); h[v] = V(2 * p.x, p.y, p.z); }
            for (int k = 0; k < 3; ++k) h[b[k]] = mesh.GetVertex(b[k]);

            var r = new ArapMeshDeformer(mesh).Compute(h);
            Assert.True(r.Status == ArapMeshDeformer.Status.Success, "premise: status " + r.Status);
            Assert.True(r.Mesh.GetVertex(a[1]).Distance(V(2, 0, 0)) < 1e-12, "premise: A is stretched");
            Assert.True(r.Mesh.GetVertex(b[3]).Distance(V(10, 1, 0)) < 1e-9, "premise: B stays");
            Assert.True(Math.Abs(r.Energy - 0.25) < 1e-6, "energy of the returned mesh is 2 / 8 = 0.25, Energy is " + r.Energy.ToString("R"));
        }

        // Promise: Energy is "dimensionless, equal for all similarities" and "a mesh of components of different size weights them equally".
        // Two congruent unit squares, B turned by 45 degrees against A. A is deformed (one corner pulled from (1,0) to (1.5,0)), B stays.
        // The scale of a component is its largest coordinate difference to its first vertex: 1 for a square along the axes, sqrt(2) for
        // one at 45 degrees. So A : B are weighted 1 : 1/2, and after turning the whole input by 45 degrees 1/2 : 1. With E the energy of A
        // (rest sum 4 each): E / (4 + 2) before, (E / 2) / (2 + 4) after: half, for the same shape. (Equal weights: E / 8 in both.)
        [Fact]
        public void Energy_OfTwoComponents_ChangesWhenTheInputIsRotated()
        {
            Func<double, Func<Vector3d, Vector3d>> turn = degrees => {
                double c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
                return p => V(c * p.x - s * p.y, s * p.x + c * p.y, p.z);
            };
            Func<Vector3d, Vector3d> turn45 = turn(45);
            var energy = new double[2];
            var pose = new Vector3d[2][];
            for (int k = 0; k < 2; ++k) {
                Func<Vector3d, Vector3d> whole = turn(45 * k);
                var mesh = new DMesh3();
                int[] a = AddSquare(mesh, whole);
                int[] b = AddSquare(mesh, p => whole(turn45(p) + V(10, 0, 0)));
                var h = new Dictionary<int, Vector3d>();
                h[a[0]] = mesh.GetVertex(a[0]);
                h[a[1]] = whole(V(1.5, 0, 0));
                h[a[2]] = mesh.GetVertex(a[2]);
                for (int j = 0; j < 3; ++j) h[b[j]] = mesh.GetVertex(b[j]);

                var d = new ArapMeshDeformer(mesh);
                d.Options.EnergyTolerance = 0;
                d.Options.MaxIterations = 2000;
                var r = d.Compute(h);
                Assert.True(r.Status == ArapMeshDeformer.Status.Success, "premise: status " + r.Status + " at " + 45 * k + " degrees");
                energy[k] = r.Energy;
                pose[k] = new Vector3d[8];
                for (int j = 0; j < 4; ++j) { pose[k][j] = r.Mesh.GetVertex(a[j]); pose[k][4 + j] = r.Mesh.GetVertex(b[j]); }
            }
            for (int j = 0; j < 8; ++j)
                Assert.True(turn45(pose[0][j]).Distance(pose[1][j]) < 1e-6, "premise: both results are the same shape, vertex " + j);
            Assert.True(energy[0] > 1e-3, "premise: the deformation is not rigid, energy " + energy[0].ToString("R"));
            Assert.True(Math.Abs(energy[1] - energy[0]) <= 1e-3 * energy[0],
                "the same deformation turned by 45 degrees: Energy is " + energy[0].ToString("R") + " and " + energy[1].ToString("R"));
        }
    }
}
