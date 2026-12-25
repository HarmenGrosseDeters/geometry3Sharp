using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The Laplacian solvers on inputs for which 1024 steps of conjugate gradients are not enough (#3898, package 8): they are solved directly.
    /// Upstream refused them, after 3 s for a grid of 200 x 200.
    /// </summary>
    public class LaplacianDirectSolveTests
    {
        const int N = 110;      // (12,100 vertices, so Solve() takes the solver with three right-hand sides)

        // the vertices of a flat grid in the given order; new id of each old one in newID
        static DMesh3 Grid(int n, int[] order, out int[] newID, Similarity sim = null)
        {
            var mesh = new DMesh3();
            newID = new int[n * n];
            for (int k = 0; k < n * n; ++k) {
                int old = (order == null) ? k : order[k];
                var v = new Vector3d((old % n) / (double)n, (old / n) / (double)n, 0);
                newID[old] = mesh.AppendVertex(sim == null ? v : sim.Apply(v));
            }
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    int q = j * n + i;
                    mesh.AppendTriangle(newID[q], newID[q + 1], newID[q + n + 1]);
                    mesh.AppendTriangle(newID[q], newID[q + n + 1], newID[q + n]);
                }
            return mesh;
        }

        // the border holds its place, the middle is pulled out; the result in the order of the grid
        static Vector3d[] Solve(string solver, int n, int[] order = null, Similarity sim = null, Action<DMesh3> change = null, bool expected = true)
        {
            DMesh3 mesh = Grid(n, order, out int[] id, sim);
            Vector3d pull = new Vector3d(0.1, 0.2, 0.3);
            if (sim != null) pull = sim.Scale * sim.ApplyDirection(pull);
            var held = new Dictionary<int, Vector3d>();
            for (int k = 0; k < n * n; ++k)
                if (mesh.IsBoundaryVertex(id[k]) || k == n * (n / 2) + n / 2)
                    held[id[k]] = mesh.GetVertex(id[k]) + (mesh.IsBoundaryVertex(id[k]) ? Vector3d.Zero : pull);
            change?.Invoke(mesh);
            var result = new Vector3d[mesh.MaxVertexID];
            bool ok;
            if (solver.StartsWith("smoother")) {
                var s = new LaplacianMeshSmoother(mesh);
                foreach (var h in held) s.SetConstraint(h.Key, h.Value, 10);
                ok = solver.EndsWith("CG") ? s.SolveMultipleCG(result) : s.SolveMultipleRHS(result);
            } else {
                var d = new LaplacianMeshDeformer(mesh);
                foreach (var h in held) d.SetConstraint(h.Key, h.Value, 10);
                ok = solver.EndsWith("CG") ? d.SolveMultipleCG(result) : d.SolveMultipleRHS(result);
            }
            Assert.Equal(expected, ok);
            if (ok == false)
                Assert.All(result, v => Assert.Equal(Vector3d.Zero, v));       // (nothing written)
            for (int k = n * n; k < mesh.MaxVertexID && ok; ++k)
                Assert.Equal(mesh.GetVertex(k), result[k]);
            return id.Select(i => result[i]).ToArray();
        }

        static double MaxDistance(IList<Vector3d> a, IList<Vector3d> b) { return a.Zip(b, (p, q) => p.Distance(q)).Max(); }

        [Theory]
        [InlineData("smoother CG")]
        [InlineData("smoother RHS")]
        [InlineData("deformer CG")]
        [InlineData("deformer RHS")]
        public void LargeGrid_IsSolved_WhateverTheOrderOfItsVertices(string solver)
        {
            Vector3d[] result = Solve(solver, N);
            // another order eliminates the unknowns in another order: the same positions
            var random = new Random(7);
            Vector3d[] other = Solve(solver, N, Enumerable.Range(0, N * N).OrderBy(_ => random.Next()).ToArray());
            Assert.True(MaxDistance(result, other) < 1e-8, MaxDistance(result, other).ToString());
            Assert.True(result[N * (N / 2) + N / 2].Distance(new Vector3d(0.6, 0.7, 0.3)) < 1e-3);
            Assert.True(result[5].Distance(new Vector3d(5.0 / N, 0, 0)) < 1e-3);
            Assert.All(result, v => Assert.InRange(v.z, -0.05, 0.31));
            // the solve is repeatable
            Assert.Equal(result, Solve(solver, N));
        }

        [Fact]
        public void LargeGrid_Similarity()
        {
            const int n = 60;
            Vector3d[] reference = Solve("smoother RHS", n);
            foreach (Similarity sim in Similarity.All()) {
                Vector3d[] moved = Solve("smoother RHS", n, null, sim);
                if (sim.IsExact)
                    Assert.Equal(reference.Select(v => sim.Apply(v)), moved);
                double off = MaxDistance(moved.Select(v => sim.Inverse(v)).ToArray(), reference);
                Assert.True(off < 1e-6 + 1000 * sim.Resolution(1), sim.Name + ": " + off);
            }
        }

        [Theory]
        [InlineData("smoother CG")]
        [InlineData("smoother RHS")]
        [InlineData("deformer CG")]
        [InlineData("deformer RHS")]
        public void UnusedVertex_KeepsItsPlace_AndAPartThatNothingHolds_IsRefused(string solver)
        {
            int n = solver.StartsWith("smoother") ? 60 : 90;       // (the deformer starts near its solution)
            Vector3d[] result = Solve(solver, n);
            Assert.Equal(result, Solve(solver, n, null, null, mesh => mesh.AppendVertex(new Vector3d(1e6, -3, 7))));
            // a second grid without a constraint could be anywhere
            Solve(solver, n, null, null, mesh => MeshEditor.Append(mesh, Grid(9, null, out _)), false);
        }

        static DCurve3 Curve(int n)
        {
            var curve = new DCurve3() { Closed = false };
            for (int i = 0; i < n; ++i)
                curve.AppendVertex(new Vector3d(i / (double)n, 0.1 * Math.Sin(40.0 * i / n), 0));
            return curve;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LongCurve_IsSolved_AndKeepsTheShapeOfAShortOne(bool multiple)
        {
            Vector3d move(int n, double at)
            {
                DCurve3 curve = Curve(n);
                var d = new LaplacianCurveDeformer(curve);
                foreach (int i in new[] { 0, n / 2, n - 1 })
                    d.SetConstraint(i, curve[i] + (i == n / 2 ? new Vector3d(0.1, 0.2, 0.3) : Vector3d.Zero), 100);
                var result = new Vector3d[n];
                Assert.True(multiple ? d.SolveMultipleRHS(result) : d.SolveMultipleCG(result));
                Assert.False(d.ConvergeFailed);
                return result[(int)(at * n)] - curve[(int)(at * n)];
            }
            foreach (int n in new[] { 1600, 6400 }) {
                Assert.True(move(n, 0.5).Distance(new Vector3d(0.1, 0.2, 0.3)) < 1e-6);
                foreach (double at in new[] { 0.1, 0.25, 0.7 })
                    Assert.True(move(n, at).Distance(move(400, at)) < 1e-3, n + " points, at " + at + ": " + move(n, at) + ", not " + move(400, at));
            }
        }

        [Fact]
        public void CurveTooLongForDouble_IsRefused()
        {
            // the condition number is about 1e19: the solution would be off by several percent
            DCurve3 curve = Curve(60000);
            var d = new LaplacianCurveDeformer(curve);
            foreach (int i in new[] { 0, 30000, 59999 })
                d.SetConstraint(i, curve[i] + (i == 30000 ? new Vector3d(0.1, 0.2, 0.3) : Vector3d.Zero), 1);
            Vector3d before = curve[15000];
            Assert.False(d.SolveAndUpdateCurve());
            Assert.True(d.ConvergeFailed);
            Assert.Equal(before, curve[15000]);
        }

        // 2 -1 / -1 2 ... on three unknowns
        static PackedSparseMatrix Small()
        {
            var m = new SymmetricSparseMatrix();
            for (int i = 0; i < 3; ++i) m.Set(i, i, i == 1 ? 2 : 1);
            m.Set(0, 1, -1); m.Set(1, 2, -1);
            return new PackedSparseMatrix(m);
        }

        [Fact]
        public void SmallSystem_IsSolved_OrRefusedWithoutAChange()
        {
            bool solve(double[] weights, double[] b, out double[] x)
            {
                x = new double[] { 7, 8, 9 };
                return LaplacianDirectSolve.Solve(Small(), weights, new[] { b }, new[] { x });
            }
            Assert.True(solve(new double[] { 1, 0, 0 }, new double[] { 1, 0, 0 }, out double[] x));
            Assert.All(x, v => Assert.Equal(1, v, 14));
            var kept = new double[] { 7, 8, 9 };
            Assert.False(solve(new double[] { 0, 0, 0 }, new double[] { 1, 0, -1 }, out x)); Assert.Equal(kept, x);
            Assert.False(solve(new double[] { -5, 0, 0 }, new double[] { 1, 0, 0 }, out x)); Assert.Equal(kept, x);
            Assert.False(solve(new double[] { 1, 0, 0 }, new double[] { double.NaN, 0, 0 }, out x)); Assert.Equal(kept, x);
            Assert.False(solve(new double[] { double.PositiveInfinity, 0, 0 }, new double[] { 1, 0, 0 }, out x)); Assert.Equal(kept, x);
        }

        [Fact]
        public void UnknownWithoutARow_KeepsItsValue()
        {
            var m = new SymmetricSparseMatrix(3);
            m.Set(0, 0, 1); m.Set(0, 1, -1); m.Set(1, 1, 1);
            var x = new double[] { 7, 8, 9 };
            Assert.True(LaplacianDirectSolve.Solve(new PackedSparseMatrix(m), new double[] { 1, 0, 0 }, new[] { new double[] { 2, 0, 0 } }, new[] { x }));
            Assert.Equal(new double[] { 2, 2, 9 }, x);
        }

        [Fact]
        public void PartWithoutAWeight_IsRefused_AlsoWhereRoundingHidesThatItIsSingular()
        {
            var random = new Random(3);
            for (int k = 0; k < 200; ++k) {
                // a chain with edges of any weight: its last pivot is 0, or what rounding leaves of it
                int n = 3 + k % 9;
                var m = new SymmetricSparseMatrix();
                var diagonal = new double[n];
                for (int i = 0; i + 1 < n; ++i) {
                    double w = Math.Pow(10, 6 * random.NextDouble() - 3);
                    m.Set(i, i + 1, -w); diagonal[i] += w; diagonal[i + 1] += w;
                }
                for (int i = 0; i < n; ++i) m.Set(i, i, diagonal[i]);
                double[] x = Enumerable.Range(0, n).Select(i => (double)i).ToArray(), before = (double[])x.Clone();
                Assert.False(LaplacianDirectSolve.Solve(new PackedSparseMatrix(m), new double[n], new[] { new double[n] }, new[] { x }));
                Assert.Equal(before, x);
            }
        }

        [Fact]
        public void TooCloseToSingular_IsRefused_AndChangesNoneOfTheResults()
        {
            // a chain held at one end by 1e-15 to 1e-3: the true result is 1 everywhere, and the refinement step or the residual tells where rounding spoils it
            var random = new Random(4);
            int refused = 0, solved = 0;
            for (int k = 0; k < 300; ++k) {
                int n = 4 + k % 9;
                var m = new SymmetricSparseMatrix();
                double[] diagonal = new double[n], weights = new double[n], b = new double[n];
                for (int i = 0; i + 1 < n; ++i) {
                    double w = 0.1 + random.NextDouble();
                    m.Set(i, i + 1, -w); diagonal[i] += w; diagonal[i + 1] += w;
                }
                for (int i = 0; i < n; ++i) m.Set(i, i, diagonal[i]);
                b[0] = weights[0] = Math.Pow(10, -3 - 12 * random.NextDouble());
                double[] x0 = Enumerable.Range(0, n).Select(i => (double)i).ToArray(), x1 = (double[])x0.Clone(), before = (double[])x0.Clone();
                // (the first right-hand side, 0, is solved in any case)
                if (LaplacianDirectSolve.Solve(new PackedSparseMatrix(m), weights, new[] { new double[n], b }, new[] { x0, x1 })) {
                    ++solved;
                    Assert.All(x0, v => Assert.Equal(0, v));
                } else {
                    ++refused;
                    Assert.Equal(before, x0);
                    Assert.Equal(before, x1);
                }
            }
            Assert.True(refused > 30 && solved > 30, $"{refused} refused, {solved} solved");
        }
    }
}
