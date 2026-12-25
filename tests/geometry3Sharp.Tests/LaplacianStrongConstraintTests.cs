using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The Laplacian solvers with large constraint weights (#3898, package 8). The residual |R| is measured against |B|, which such weights
    /// dominate, so the solve reported success while the free vertices were off by up to 0.4 of the mesh.
    /// </summary>
    public class LaplacianStrongConstraintTests
    {
        const int EdgeVertices = 20;

        static DMesh3 Grid(int n, Similarity sim = null)
        {
            DMesh3 mesh = new GriddedRectGenerator() { Width = 1, Height = 1, EdgeVertices = n }.Generate().MakeDMesh();
            if (sim != null)
                foreach (int vid in mesh.VertexIndices())
                    mesh.SetVertex(vid, sim.Apply(mesh.GetVertex(vid)));
            return mesh;
        }

        // the border holds its place, the middle is pulled out
        static Vector3d[] Solve(string solver, double weight, int n = EdgeVertices, Similarity sim = null)
        {
            Vector3d pull = new Vector3d(0.1, 0.2, 0.3);
            if (sim != null) pull = sim.Scale * sim.ApplyDirection(pull);
            bool ok;
            Vector3d[] result;
            if (solver.StartsWith("curve")) {
                var curve = new DCurve3() { Closed = false };
                for (int i = 0; i < 2 * n; ++i) {
                    var v = new Vector3d(i / (2.0 * n), 0.1 * Math.Sin(0.4 * i), 0);
                    curve.AppendVertex(sim == null ? v : sim.Apply(v));
                }
                var d = new LaplacianCurveDeformer(curve);
                foreach (int i in new[] { 0, n, 2 * n - 1 })
                    d.SetConstraint(i, curve[i] + (i == n ? pull : Vector3d.Zero), weight);
                result = new Vector3d[2 * n];
                ok = solver.EndsWith("CG") ? d.SolveMultipleCG(result) : d.SolveMultipleRHS(result);
                Assert.Equal(!ok, d.ConvergeFailed);
            } else {
                DMesh3 mesh = Grid(n, sim);
                int middle = n * (n / 2) + n / 2;
                result = new Vector3d[mesh.MaxVertexID];
                Action<Action<int, Vector3d>> constrain = set => {
                    foreach (int vid in mesh.VertexIndices())
                        if (mesh.IsBoundaryVertex(vid) || vid == middle)
                            set(vid, mesh.GetVertex(vid) + (vid == middle ? pull : Vector3d.Zero));
                };
                if (solver.StartsWith("smoother")) {
                    var s = new LaplacianMeshSmoother(mesh);
                    constrain((vid, p) => s.SetConstraint(vid, p, weight));
                    ok = solver.EndsWith("CG") ? s.SolveMultipleCG(result) : s.SolveMultipleRHS(result);
                } else {
                    var d = new LaplacianMeshDeformer(mesh);
                    constrain((vid, p) => d.SetConstraint(vid, p, weight));
                    ok = solver.EndsWith("CG") ? d.SolveMultipleCG(result) : d.SolveMultipleRHS(result);
                }
            }
            Assert.True(ok, solver + " did not converge, weight " + weight);
            return result;
        }

        static double MaxDistance(Vector3d[] a, Vector3d[] b)
        {
            double d = 0;
            for (int i = 0; i < a.Length; ++i)
                d = Math.Max(d, a[i].Distance(b[i]));
            return d;
        }

        [Theory]
        [InlineData("smoother CG")]
        [InlineData("smoother RHS")]
        [InlineData("deformer CG")]
        [InlineData("deformer RHS")]
        [InlineData("curve CG")]
        [InlineData("curve RHS")]
        public void FreeVertices_DoNotDependOnHowStrongTheConstraintsAre(string solver)
        {
            // from a weight of 100 on the constraints are met to about 1e-4, so all results are the same
            Vector3d[] reference = Solve(solver, 100);
            foreach (double weight in new[] { 1e3, 1e4, 1e6, 1e9 })
                Assert.True(MaxDistance(reference, Solve(solver, weight)) < 2e-3, solver + ", weight " + weight + ": " + MaxDistance(reference, Solve(solver, weight)));
        }

        [Theory]
        [InlineData("smoother CG")]
        [InlineData("smoother RHS")]
        [InlineData("deformer CG")]
        [InlineData("deformer RHS")]
        public void MeshThatNeedsMoreThan1024Steps_Converges(string solver)
        {
            // 3,600 vertices and weights of 1: upstream gave up after 1024 steps
            Vector3d[] result = Solve(solver, 1, 60), strong = Solve(solver, 10, 60);
            Assert.True(MaxDistance(result, strong) < 0.05);
        }

        [Theory]
        [InlineData("deformer CG", 60, 0.1)]
        [InlineData("deformer RHS", 60, 0.1)]
        public void DeformerThatNeedsMoreThan1024Steps_Converges(string solver, int n, double weight)
        {
            foreach (Vector3d v in Solve(solver, weight, n)) Assert.True(v.IsFinite);
        }

        // the positions are solved relative to the centre of the surface; a vertex that no triangle uses must not move that centre, nor count in the tolerance
        [Theory]
        [InlineData("smoother CG", false)]
        [InlineData("smoother CG", true)]
        [InlineData("smoother RHS", false)]
        [InlineData("smoother RHS", true)]
        [InlineData("deformer CG", false)]
        [InlineData("deformer CG", true)]
        [InlineData("deformer RHS", false)]
        [InlineData("deformer RHS", true)]
        public void FarUnusedVertex_ChangesNothing(string solver, bool constrained)
        {
            Vector3d[] Run(bool far)
            {
                DMesh3 mesh = Grid(12);
                int used = mesh.MaxVertexID;
                if (far) mesh.AppendVertex(new Vector3d(1e9, 1e9, 1e9));
                var result = new Vector3d[mesh.MaxVertexID];
                var s = new LaplacianMeshSmoother(mesh); var d = new LaplacianMeshDeformer(mesh);
                foreach (int vid in mesh.VertexIndices())
                    if (vid == used ? constrained : (mesh.IsBoundaryVertex(vid) || vid == 78)) {
                        Vector3d p = mesh.GetVertex(vid) + (vid == 78 ? 0.3 * Vector3d.AxisZ : Vector3d.Zero);
                        s.SetConstraint(vid, p, 10); d.SetConstraint(vid, p, 10);
                    }
                Assert.True(solver == "smoother CG" ? s.SolveMultipleCG(result) : solver == "smoother RHS" ? s.SolveMultipleRHS(result) : solver == "deformer CG" ? d.SolveMultipleCG(result) : d.SolveMultipleRHS(result));
                if (far) Assert.Equal(mesh.GetVertex(used), result[used]);
                Array.Resize(ref result, used);
                return result;
            }
            double off = MaxDistance(Run(false), Run(true));
            Assert.True(off < 1e-4, off.ToString());
        }

        [Theory]
        [InlineData("smoother CG")]
        [InlineData("smoother RHS")]
        [InlineData("deformer CG")]
        [InlineData("deformer RHS")]
        [InlineData("curve CG")]
        [InlineData("curve RHS")]
        public void Similarity_GivesTheSameShape(string solver)
        {
            foreach (double weight in new[] { 10.0, 1e4 }) {
                Vector3d[] reference = Solve(solver, weight);
                foreach (Similarity sim in Similarity.All()) {
                    Vector3d[] moved = Solve(solver, weight, EdgeVertices, sim);
                    double off = 0;
                    for (int i = 0; i < moved.Length; ++i) {
                        if (sim.IsExact)
                            Assert.Equal(sim.Apply(reference[i]), moved[i]);
                        off = Math.Max(off, sim.Inverse(moved[i]).Distance(reference[i]));
                    }
                    Assert.True(off < 1e-4 + 1000 * sim.Resolution(1), solver + ", " + sim.Name + ", weight " + weight + ": " + off);
                }
            }
        }

        [Fact]
        public void SameInstance_SolvedTwice_GivesTheSame()
        {
            DMesh3 mesh = Grid(8);
            var s = new LaplacianMeshSmoother(mesh);
            foreach (int vid in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(vid)) s.SetConstraint(vid, mesh.GetVertex(vid), 1e4);
            Vector3d[] first = new Vector3d[mesh.MaxVertexID], second = new Vector3d[mesh.MaxVertexID];
            Assert.True(s.SolveMultipleCG(first) && s.SolveMultipleCG(second));
            Assert.Equal(first, second);
        }
    }

    /// <summary> When SparseSymmetricCG and SparseSymmetricCGMultipleRHS say that they converged </summary>
    public class SparseSymmetricCGConvergenceTests
    {
        // tridiagonal, 1D Laplacian + 1e-3, times scale; the first row has the weight on the diagonal on top
        const int N = 12;
        static Action<double[], double[]> Matrix(double scale, double weight)
        {
            return (x, b) => {
                for (int i = 0; i < N; ++i)
                    b[i] = scale * (2.001 * x[i] - (i > 0 ? x[i - 1] : 0) - (i + 1 < N ? x[i + 1] : 0));
                b[0] += scale * weight * x[0];
            };
        }
        static Action<double[], double[]> Jacobi(double scale, double weight)
        {
            return (r, z) => { for (int i = 0; i < N; ++i) z[i] = r[i] / (scale * (2.001 + (i == 0 ? weight : 0))); };
        }
        static double[] Solution() { var x = new double[N]; for (int i = 0; i < N; ++i) x[i] = 1 + Math.Sin(i); return x; }

        static bool Run(bool multiple, bool preconditioned, double scale, double weight, int maxIterations, out double[] x, out int iterations)
        {
            var A = Matrix(scale, weight); var M = Jacobi(scale, weight);
            var b = new double[N];
            A(Solution(), b);
            if (multiple) {
                Action<Action<double[], double[]>, double[][], double[][]> each = (f, u, v) => { for (int j = 0; j < u.Length; ++j) f(u[j], v[j]); };
                var cg = new SparseSymmetricCGMultipleRHS() { B = new[] { new double[N], b }, MaxIterations = maxIterations,
                    MultiplyF = (u, v) => each(A, u, v), PreconditionMultiplyF = (u, v) => each(M, u, v) };
                bool ok = preconditioned ? cg.SolvePreconditioned() : cg.Solve();
                x = cg.X[1]; iterations = cg.Iterations;
                Assert.Equal(new double[N], cg.X[0]);       // (the right-hand side 0 beside it)
                return ok;
            } else {
                var cg = new SparseSymmetricCG() { B = b, MultiplyF = A, PreconditionMultiplyF = M, MaxIterations = maxIterations };
                bool ok = preconditioned ? cg.SolvePreconditioned() : cg.Solve();
                x = cg.X; iterations = cg.Iterations;
                return ok;
            }
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void LastAllowedStep_Counts(bool multiple, bool preconditioned)
        {
            Assert.True(Run(multiple, preconditioned, 1, 0, 1000, out double[] x, out int needed));
            Assert.InRange(needed, 2, 40);
            // exactly as many steps as it needs: converged; one less: not
            Assert.True(Run(multiple, preconditioned, 1, 0, needed, out double[] same, out int steps));
            Assert.Equal(needed, steps);
            Assert.Equal(x, same);
            Assert.False(Run(multiple, preconditioned, 1, 0, needed - 1, out _, out _));
        }

        // a preconditioner that is too small by a constant factor takes the same steps, but its corrections look small from the start: the residual decides
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Preconditioned_WithASmallPreconditioner_DoesNotStopAtTheInitialGuess(bool multiple)
        {
            var A = Matrix(1, 0); var J = Jacobi(1, 0);
            Action<double[], double[]> M = (r, z) => { J(r, z); for (int i = 0; i < N; ++i) z[i] *= 1e-12; };
            var b = new double[N];
            A(Solution(), b);
            var x = new double[N];
            for (int i = 0; i < N; ++i) x[i] = 1;
            if (multiple)
                Assert.True(new SparseSymmetricCGMultipleRHS() { B = new[] { b }, X = new[] { x }, MultiplyF = (u, v) => A(u[0], v[0]), PreconditionMultiplyF = (u, v) => M(u[0], v[0]) }.SolvePreconditioned());
            else
                Assert.True(new SparseSymmetricCG() { B = b, X = x, MultiplyF = A, PreconditionMultiplyF = M }.SolvePreconditioned());
            for (int i = 0; i < N; ++i) Assert.InRange(x[i] - Solution()[i], -1e-5, 1e-5);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Preconditioned_IsRight_WhateverTheScaleOfTheMatrixAndOneRow(bool multiple)
        {
            foreach (double scale in new[] { 1.0, 1e-12, 1e12 })
                foreach (double weight in new[] { 0, 1e6, 1e12, 1e18 }) {
                    Assert.True(Run(multiple, true, scale, weight, 1000, out double[] x, out _));
                    double[] expected = Solution();
                    for (int i = 0; i < N; ++i)
                        Assert.True(Math.Abs(x[i] - expected[i]) < 1e-5, "scale " + scale + ", weight " + weight + ", " + i + ": " + x[i] + ", not " + expected[i]);
                }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PowerOfTwoScale_TakesTheSameSteps(bool multiple)
        {
            Assert.True(Run(multiple, true, 1, 0, 1000, out double[] x, out int steps));
            foreach (double scale in new[] { 1.0 / 1024, 1024 }) {
                Assert.True(Run(multiple, true, scale, 0, 1000, out double[] scaled, out int scaledSteps));
                Assert.Equal(steps, scaledSteps);
                Assert.Equal(x, scaled);
            }
        }
    }
}
