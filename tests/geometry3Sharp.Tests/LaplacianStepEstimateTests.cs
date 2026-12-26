using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The Laplacian solves let the direct solve take over as soon as CG is seen to need many steps, not after 1024 of them, and keep the factor
    /// for further solves with the same weights (#4104).
    /// </summary>
    public class LaplacianStepEstimateTests
    {
        // ---- the estimate

        // the step at which the estimate stops a solve whose error (relative to the tolerance) is error(step), or -1
        static int StoppedAt(int maxLeft, Func<int, double> error)
        {
            var estimate = new CGStepEstimate(maxLeft);
            double[] one = { 1 };
            for (int step = 0; step < 1024; ++step) {
                double e = error(step) * MathUtil.ZeroTolerance;
                if (error(step) <= 1) return -1;
                if (estimate.TooManyLeft(step, e * e, 1, new[] { 0.0 }, one)) return step;
            }
            return -1;
        }

        [Fact]
        public void Estimate_StopsOnlyWhereManyStepsAreLeft()
        {
            double start = Math.Log(1e8);
            // the error falls evenly and needs n steps
            Func<double, Func<int, double>> even = n => step => Math.Exp(start * (1 - step / n));
            Assert.Equal(-1, StoppedAt(400, even(100)));
            Assert.Equal(-1, StoppedAt(400, even(410)));         // (at step 16 there are 394 left)
            Assert.Equal(32, StoppedAt(400, even(440)));
            Assert.Equal(32, StoppedAt(400, even(5000)));
            Assert.Equal(32, StoppedAt(100, even(150)));
            // it falls first and then stalls
            int at = StoppedAt(400, step => Math.Exp(start * (step < 60 ? 1 - step / 100.0 : 0.4 - (step - 60) / 1e5)));
            Assert.InRange(at, 80, 144);
            // it does not fall, rises, or is not a number (a right-hand side of 0)
            Assert.Equal(32, StoppedAt(400, step => 1e8));
            Assert.Equal(32, StoppedAt(400, step => 1e8 * Math.Exp(step * 0.01)));
            var none = new CGStepEstimate(400);
            Assert.Equal(32, Enumerable.Range(0, 100).First(step => none.TooManyLeft(step, 1, 0, new[] { 0.0 }, new[] { 1.0 })));
        }

        [Fact]
        public void Estimate_OneBadCheckIsNotEnough()
        {
            // even, 200 steps, but the error is high once, at one check
            double start = Math.Log(1e8);
            foreach (int[] bad in new[] { new[] { 16 }, new[] { 48 }, new[] { 32, 96 } })
                Assert.Equal(-1, StoppedAt(400, step => Math.Exp(start * (1 - step / 200.0) + (bad.Contains(step) ? 20 : 0))));
        }

        [Fact]
        public void Estimate_TakesTheLargerOfTheTwoErrors()
        {
            // the residual falls quickly, the change that the preconditioner asks for does not
            var estimate = new CGStepEstimate(400);
            double[] x = { 1 };
            Assert.Equal(32, Enumerable.Range(0, 100).First(step => estimate.TooManyLeft(step, Math.Exp(-4 * step), 1, new[] { 1e-3 }, x)));
        }


        // ---- the solves

        // n x n cells and, if free, a second sheet of 4 x 4 cells far away
        static DMesh3 Sheets(int n, bool second = false)
        {
            var m = new DMesh3();
            foreach (int size in second ? new[] { n, 4 } : new[] { n }) {
                int first = m.MaxVertexID;
                for (int j = 0; j <= size; ++j)
                    for (int i = 0; i <= size; ++i)
                        m.AppendVertex(new Vector3d(i + (first > 0 ? 2 * n : 0), j, 0.4 * Math.Sin(1.7 * i + 0.9 * j)));
                for (int j = 0; j < size; ++j)
                    for (int i = 0; i < size; ++i) {
                        int a = first + j * (size + 1) + i, b = a + 1, c = a + size + 1, d = c + 1;
                        m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                    }
            }
            return m;
        }

        static T WithoutEstimate<T>(Func<T> f)
        {
            LaplacianConstraintSystem.MaxStepsLeftForTests = 0;
            try { return f(); } finally { LaplacianConstraintSystem.MaxStepsLeftForTests = null; }
        }

        static LaplacianConstraintSystem System(DMesh3 m, bool keepShape)
        {
            var system = new LaplacianConstraintSystem();
            system.Initialize(m, true, keepShape);
            return system;
        }

        static Vector3d[] Solve(LaplacianConstraintSystem system, bool rhs, int count)
        {
            Vector3d[] result = new Vector3d[count];
            Assert.True(rhs ? system.SolveMultipleRHS(null, result) : system.SolveMultipleCG(null, result, new[] { true, true, true }));
            return result;
        }

        // four corners held, the first one moved
        static void SetHandles(LaplacianConstraintSystem system, DMesh3 m, int n, Vector3d move, double weight = 10)
        {
            int[] corners = { 0, n, n * (n + 1), (n + 1) * (n + 1) - 1 };
            foreach (int v in corners)
                system.SetConstraint(v, m.GetVertex(v) + (v == 0 ? move : Vector3d.Zero), weight, false);
        }

        [Fact]
        public void FewVerticesHeld_DirectSolveTakesOver_SameResultAsCG()
        {
            const int n = 32;
            DMesh3 m = Sheets(n);
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, true), cg = System(m, true);
                SetHandles(system, m, n, new Vector3d(1, 2, 8)); SetHandles(cg, m, n, new Vector3d(1, 2, 8));
                Vector3d[] result = Solve(system, rhs, m.MaxVertexID), expected = WithoutEstimate(() => Solve(cg, rhs, m.MaxVertexID));
                Assert.True(system.Factorizations == 1 && cg.Factorizations == 0 && result[0].z > 7);
                for (int v = 0; v < result.Length; ++v)
                    Assert.True(result[v].Distance(expected[v]) < 2e-4, $"{rhs}: vertex {v} at {result[v]}, by CG {expected[v]}");
            }
        }

        [Fact]
        public void AllVerticesHeld_CGStays_SameBits()
        {
            DMesh3 m = Sheets(32);
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, false);
                foreach (int v in m.VertexIndices()) system.SetConstraint(v, m.GetVertex(v), 1, false);
                Vector3d[] result = Solve(system, rhs, m.MaxVertexID);
                Assert.Equal(0, system.Factorizations);
                Assert.Equal(WithoutEstimate(() => Solve(system, rhs, m.MaxVertexID)), result);
            }
        }

        [Fact]
        public void SmallMesh_KeepsTheResultOfCG()
        {
            // (the size of most hole fills; the estimate would stop this solve)
            const int n = 24;
            DMesh3 m = Sheets(n);
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, true);
                SetHandles(system, m, n, new Vector3d(1, 2, 8));
                Vector3d[] result = Solve(system, rhs, m.MaxVertexID);
                Assert.Equal(0, system.Factorizations);
                Assert.Equal(WithoutEstimate(() => Solve(system, rhs, m.MaxVertexID)), result);
                LaplacianConstraintSystem.MaxStepsLeftForTests = 400;
                try { Solve(system, rhs, m.MaxVertexID); } finally { LaplacianConstraintSystem.MaxStepsLeftForTests = null; }
                Assert.Equal(1, system.Factorizations);
            }
        }

        // every vertex held with this weight, near its place: the smaller the weight the more steps
        static LaplacianConstraintSystem AllHeld(int n, double weight, bool keepShape = false, double moveZ = 1)
        {
            DMesh3 m = Sheets(n);
            LaplacianConstraintSystem system = System(m, keepShape);
            foreach (int v in m.VertexIndices())
                system.SetConstraint(v, m.GetVertex(v) + new Vector3d(Math.Sin(v), Math.Cos(3 * v), v % 7 == 0 ? moveZ : 0), weight, false);
            return system;
        }

        [Theory]
        [InlineData(31, 0.055, 0)]      // (1024 vertices: about 300 steps left at the first estimates)
        [InlineData(31, 0.04, 1)]       // (about 600)
        [InlineData(30, 0.04, 0)]       // (961 vertices)
        public void TheRule_StartsAt1000Vertices_And400StepsLeft(int n, double weight, int factorizations)
        {
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = AllHeld(n, weight);
                Solve(system, rhs, (n + 1) * (n + 1));
                Assert.Equal(factorizations, system.Factorizations);
            }
        }

        [Fact]
        public void ACoordinateThatIsDoneEarly_KeepsItsResultOfCG_AndDoesNotStopTheOthers()
        {
            const int n = 31, count = (n + 1) * (n + 1);
            // z needs a few steps only; the others get there too
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = AllHeld(n, 0.055, true, 1e-6);
                Vector3d[] result = Solve(system, rhs, count);
                Assert.Equal(0, system.Factorizations);
                Assert.Equal(WithoutEstimate(() => Solve(system, rhs, count)), result);
            }
            // the others go to the direct solve
            LaplacianConstraintSystem mixed = AllHeld(n, 0.04, true, 1e-6);
            Vector3d[] direct = Solve(mixed, false, count), cg = WithoutEstimate(() => Solve(mixed, false, count));
            Assert.Equal(1, mixed.Factorizations);
            Assert.Equal(cg.Select(v => v.z), direct.Select(v => v.z));
            Assert.NotEqual(cg.Select(v => v.x), direct.Select(v => v.x));
        }

        [Fact]
        public void FlatMesh_WithNothingToSolveInZ_KeepsTheResultOfCG()
        {
            // (z is 0 everywhere: it is done at once, and its error is 0 / 0)
            const int n = 31, count = (n + 1) * (n + 1);
            DMesh3 m = Sheets(n);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, new Vector3d(m.GetVertex(v).x, m.GetVertex(v).y, 0));
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, true);
                foreach (int v in m.VertexIndices())
                    system.SetConstraint(v, m.GetVertex(v) + new Vector3d(Math.Sin(v), Math.Cos(3 * v), 0), 0.055, false);
                Vector3d[] result = Solve(system, rhs, count);
                Assert.Equal(0, system.Factorizations);
                Assert.Equal(WithoutEstimate(() => Solve(system, rhs, count)), result);
            }
        }

        [Fact]
        public void DirectSolveRefusesOneCoordinate_TheOthersKeepIts()
        {
            // a strip held so weakly that the matrix is nearly singular: too close to it for z (moved as a whole), not for y, for which CG runs out of steps
            const int nx = 4, ny = 600;
            var m = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int q = j * (nx + 1) + i;
                    m.AppendTriangle(q, q + 1, q + nx + 2); m.AppendTriangle(q, q + nx + 2, q + nx + 1);
                }
            LaplacianMeshSmoother smoother() {
                var s = new LaplacianMeshSmoother(m) { UseSoftConstraintNormalEquations = false };
                int sign = 1;
                for (int v = 0; v < m.MaxVertexID; v += 51, sign = -sign)
                    s.SetConstraint(v, new Vector3d(0, 1000 * sign, 5), 1e-7, false);
                return s;
            }
            Vector3d[] result = new Vector3d[m.MaxVertexID], today = new Vector3d[m.MaxVertexID];
            LaplacianMeshSmoother one = smoother();
            Assert.True(WithoutEstimate(() => one.SolveMultipleCG(today)));
            Assert.True(smoother().SolveMultipleCG(result));
            for (int v = 0; v < result.Length; ++v)
                Assert.True(result[v].Distance(today[v]) < 1e-3, $"vertex {v} at {result[v]}, before {today[v]}");
        }

        [Fact]
        public void AFactorAboveTheLimit_IsNotKept_SameBits()
        {
            const int n = 32;
            DMesh3 m = Sheets(n);
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, true);
                SetHandles(system, m, n, new Vector3d(1, 2, 8));
                Vector3d[] kept = Solve(system, rhs, m.MaxVertexID);
                Assert.Equal(kept, Solve(system, rhs, m.MaxVertexID));
                Assert.Equal(1, system.Factorizations);
                system.MaxKeptFactorValues = 1000;
                Assert.Equal(kept, Solve(system, rhs, m.MaxVertexID));      // (gives the kept one up)
                Assert.Equal(1, system.Factorizations);
                Assert.Equal(kept, Solve(system, rhs, m.MaxVertexID));
                Assert.Equal(kept, Solve(system, rhs, m.MaxVertexID));
                Assert.Equal(3, system.Factorizations);
            }
        }

        [Fact]
        public void PartWithoutAConstraint_DirectSolveRefuses_CGGoesToItsEnd()
        {
            const int n = 32;
            DMesh3 m = Sheets(n, true);
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, true);
                int side = n + 1;
                foreach (int v in m.VertexIndices())
                    if (v < side * side && (v % side == 0 || v % side == n)) system.SetConstraint(v, m.GetVertex(v) + new Vector3d(0, 0, v % side == 0 ? 3 : 0), 10, false);
                Vector3d[] result = Solve(system, rhs, m.MaxVertexID);
                Assert.True(system.Factorizations == 0 && result[0].z > 2);
                Assert.Equal(WithoutEstimate(() => Solve(system, rhs, m.MaxVertexID)), result);
                // (the estimate alone would have stopped it)
                system = System(m, true);
                foreach (int v in m.VertexIndices())
                    if (v >= side * side || v % side == 0 || v % side == n) system.SetConstraint(v, m.GetVertex(v) + new Vector3d(0, 0, v % side == 0 && v < side * side ? 3 : 0), 10, false);
                Solve(system, rhs, m.MaxVertexID);
                Assert.Equal(1, system.Factorizations);
            }
        }

        [Fact]
        public void KeptFactor_SameBitsAsANewInstance()
        {
            const int n = 32;
            DMesh3 m = Sheets(n);
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem system = System(m, true);
                // a dragged handle, then other weights, then other constraints, then the first again
                var steps = new List<Action<LaplacianConstraintSystem>> {
                    s => SetHandles(s, m, n, new Vector3d(0, 0, 1)), s => SetHandles(s, m, n, new Vector3d(0, 1, 5)), s => SetHandles(s, m, n, new Vector3d(0, 1, 5), 2),
                    s => { s.ClearConstraints(); SetHandles(s, m, n, new Vector3d(0, 1, 5), 2); s.SetConstraint(300, new Vector3d(12, 0, 9), 2, false); },
                    s => { s.ClearConstraints(); SetHandles(s, m, n, new Vector3d(0, 0, 1)); } };
                foreach (var step in steps) {
                    LaplacianConstraintSystem fresh = System(m, true);
                    step(system); step(fresh);
                    Assert.Equal(Solve(fresh, rhs, m.MaxVertexID), Solve(system, rhs, m.MaxVertexID));
                }
                Assert.Equal(4, system.Factorizations);      // (the second move has the weights of the first)
                // the mesh changed, with as many vertices and the same weights
                DMesh3 other = new DMesh3(m);
                int flipped = other.EdgeIndices().Count(e => e % 7 == 0 && other.FlipEdge(e, out _) == MeshResult.Ok);
                Assert.True(flipped > 50 && other.VertexCount == m.VertexCount);
                LaplacianConstraintSystem changed = System(other, true);
                SetHandles(changed, other, n, new Vector3d(0, 0, 1));
                system.Initialize(other, true, true);
                Assert.Equal(Solve(changed, rhs, m.MaxVertexID), Solve(system, rhs, m.MaxVertexID));
            }
        }

        [Fact]
        public void SeveralThreads_ShareTheFactor()
        {
            const int n = 32;
            DMesh3 m = Sheets(n);
            LaplacianConstraintSystem one = System(m, true);
            SetHandles(one, m, n, new Vector3d(0, 1, 5));
            Vector3d[] alone = Solve(one, false, m.MaxVertexID);
            for (int trial = 0; trial < 5; ++trial) {
                LaplacianConstraintSystem system = System(m, true);
                SetHandles(system, m, n, new Vector3d(0, 1, 5));
                Vector3d[][] results = new Vector3d[4][];
                var threads = Enumerable.Range(0, results.Length).Select(t => new System.Threading.Thread(() => {
                    var result = new Vector3d[m.MaxVertexID];
                    if (system.SolveMultipleCG(null, result, new[] { true, true, true })) results[t] = result;
                })).ToArray();
                foreach (var t in threads) t.Start();
                foreach (var t in threads) t.Join();
                foreach (Vector3d[] result in results)
                    Assert.Equal(alone, result);
                Assert.Equal(1, system.Factorizations);
            }
        }

        [Fact]
        public void Deformer_PowerOfTwoScalesBitForBit_AllSimilaritiesTheSameShape_ParallelEqualsSerial()
        {
            const int n = 32;
            Vector3d[] deformed(Similarity s, bool rhs)
            {
                DMesh3 m = Invariance.Transformed(Sheets(n), s);
                var deformer = new LaplacianMeshDeformer(m);
                foreach (int v in new[] { 0, n, n * (n + 1), (n + 1) * (n + 1) - 1 })
                    deformer.SetConstraint(v, s.Apply(Sheets(n).GetVertex(v) + (v == 0 ? new Vector3d(1, 2, 8) : Vector3d.Zero)), 10);
                Vector3d[] result = new Vector3d[m.MaxVertexID];
                Assert.True(rhs ? deformer.SolveMultipleRHS(result) : deformer.SolveMultipleCG(result));
                return result;
            }
            foreach (bool rhs in new[] { false, true }) {
                Vector3d[] plain = deformed(Similarity.Identity, rhs);
                foreach (Similarity s in Similarity.All()) {
                    Vector3d[] result = deformed(s, rhs);
                    for (int v = 0; v < plain.Length; ++v) {
                        if (s.IsExact) Assert.Equal(s.Apply(plain[v]), result[v]);
                        else Assert.True(s.Apply(plain[v]).Distance(result[v]) <= s.Scale * (1e-6 + 1000 * s.Resolution(n)), $"{s.Name}: vertex {v} by {s.Apply(plain[v]).Distance(result[v]) / s.Scale}");
                    }
                }
                bool before = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try { Assert.Equal(plain, deformed(Similarity.Identity, rhs)); } finally { gParallel.SerialOnThisThread = before; }
            }
        }

        [Fact]
        public void Curve_ThreePointsHeld_DirectSolveTakesOver()
        {
            const int n = 120;      // (small enough for CG to get there in 1024 steps)
            var curve = new DCurve3(Enumerable.Range(0, n).Select(i => new Vector3d(i, Math.Sin(i), Math.Cos(0.7 * i))).ToList(), false);
            foreach (bool rhs in new[] { false, true }) {
                var system = new LaplacianConstraintSystem();
                system.Initialize(curve, true);
                foreach (int v in new[] { 0, n / 2, n - 1 })
                    system.SetConstraint(v, curve[v] + new Vector3d(0, v == n / 2 ? 20 : 0, 0), 10, false);
                Vector3d[] result = Solve(system, rhs, n);
                Assert.True(system.Factorizations == 1 && result[n / 2].y > 19);
                Vector3d[] expected = WithoutEstimate(() => Solve(system, rhs, n));
                Assert.Equal(1, system.Factorizations);
                Assert.All(Enumerable.Range(0, n), v => Assert.True(result[v].Distance(expected[v]) < 2e-3, $"{rhs}: point {v} at {result[v]}, by CG {expected[v]}"));
                var deformer = new LaplacianCurveDeformer(curve);
                foreach (int v in new[] { 0, n / 2, n - 1 })
                    deformer.SetConstraint(v, curve[v] + new Vector3d(0, v == n / 2 ? 20 : 0, 0), 10);
                Vector3d[] again = new Vector3d[n];
                Assert.True((rhs ? deformer.SolveMultipleRHS(again) : deformer.SolveMultipleCG(again)) && deformer.ConvergeFailed == false);
                Assert.Equal(result, again);
            }
        }

        static LaplacianConstraintSystem Curve(int n, bool holdMiddle, Vector3d move, double weight, out DCurve3 curve)
        {
            curve = new DCurve3(Enumerable.Range(0, n).Select(i => new Vector3d(i, Math.Sin(i), Math.Cos(0.7 * i))).ToList(), false);
            var system = new LaplacianConstraintSystem();
            system.Initialize(curve, true);
            foreach (int v in holdMiddle ? new[] { 0, n / 2, n - 1 } : new[] { 0, n - 1 })
                system.SetConstraint(v, curve[v] + (v == (holdMiddle ? n / 2 : n - 1) ? move : Vector3d.Zero), weight, false);
            return system;
        }

        [Fact]
        public void DisabledCoordinate_StaysAndTheOthersAreSolvedDirectly()
        {
            const int n = 120;
            Vector3d[] all = Solve(Curve(n, true, new Vector3d(5, 20, 0), 10, out DCurve3 curve), false, n);
            for (int off = 0; off < 3; ++off) {
                LaplacianConstraintSystem system = Curve(n, true, new Vector3d(5, 20, 0), 10, out _);
                Vector3d[] part = new Vector3d[n];
                Assert.True(system.SolveMultipleCG(null, part, Enumerable.Range(0, 3).Select(k => k != off).ToArray()));
                Assert.Equal(1, system.Factorizations);
                for (int v = 0; v < n; ++v)
                    for (int k = 0; k < 3; ++k) {
                        if (k == off) Assert.Equal(curve[v][k], part[v][k], 1e-12);
                        else Assert.Equal(all[v][k], part[v][k]);
                    }
            }
        }

        [Fact]
        public void Curve_TheRuleStartsAt100Points()
        {
            foreach (bool rhs in new[] { false, true }) {
                LaplacianConstraintSystem below = Curve(99, false, new Vector3d(5, 20, 0), 1, out _), at = Curve(100, false, new Vector3d(5, 20, 0), 1, out _);
                Solve(below, rhs, 99); Solve(at, rhs, 100);
                Assert.Equal(0, below.Factorizations);
                Assert.Equal(1, at.Factorizations);
                LaplacianConstraintSystem.MaxStepsLeftForTests = 400;       // (the estimate alone would stop the shorter one too)
                try { Solve(below, rhs, 99); } finally { LaplacianConstraintSystem.MaxStepsLeftForTests = null; }
                Assert.Equal(1, below.Factorizations);
            }
        }

        [Fact]
        public void KeptFactor_IsLimitedTo128MB()
        {
            // (the guide and UPSTREAM_CHANGES name the memory that goes with it)
            Assert.Equal(128L << 20, new LaplacianConstraintSystem().MaxKeptFactorValues * sizeof(double));
        }
    }
}
