using System;
using Xunit;
using g3;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class SparseSymmetricCGConfirmedTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        private static bool AllFinite(double[] v)
        {
            if (v == null)
                return false;
            for (int i = 0; i < v.Length; ++i) {
                if (!IsFinite(v[i]))
                    return false;
            }
            return true;
        }

        private static double Norm2(double[] v)
        {
            double maxAbs = 0.0;
            for (int i = 0; i < v.Length; ++i) {
                double a = Math.Abs(v[i]);
                if (double.IsNaN(a))
                    return double.NaN;
                if (a > maxAbs)
                    maxAbs = a;
            }
            if (maxAbs == 0.0)
                return 0.0;
            if (double.IsInfinity(maxAbs))
                return double.PositiveInfinity;
            double sum = 0.0;
            for (int i = 0; i < v.Length; ++i) {
                double s = v[i] / maxAbs;
                sum += s * s;
            }
            return maxAbs * Math.Sqrt(sum);
        }

        private static double RelativeResidual(Action<double[], double[]> mul, double[] x, double[] b)
        {
            double[] ax = new double[b.Length];
            mul(x, ax);
            double[] r = new double[b.Length];
            for (int i = 0; i < b.Length; ++i)
                r[i] = b[i] - ax[i];
            double nb = Norm2(b);
            double nr = Norm2(r);
            if (nb == 0.0)
                return nr;
            return nr / nb;
        }

        private static Action<double[][], double[][]> MakeMultiMultiply(Action<double[], double[]> singleMul)
        {
            return (xs, ys) => {
                for (int k = 0; k < xs.Length; ++k)
                    singleMul(xs[k], ys[k]);
            };
        }

        private static Action<double[], double[]> MakeTridiagMultiply(int n, double diag, double off)
        {
            return (x, y) => {
                for (int i = 0; i < n; ++i) {
                    double s = diag * x[i];
                    if (i > 0)
                        s += off * x[i - 1];
                    if (i + 1 < n)
                        s += off * x[i + 1];
                    y[i] = s;
                }
            };
        }

        // solvers/SparseSymmetricCG.cs:184-187 compares sqrt(r^T M^-1 r) against ZeroTolerance * ||b||
        // (dimensionally inconsistent). On A = 1e18*I with exact Jacobi M^-1 = 1e-18*I, it breaks
        // immediately on iteration 0 and silently returns true with X = [0, 0] (100% error).
        [Fact]
        public void S01_SolvePreconditioned_LargeScaleIdentityWithExactJacobi_ShouldNotFalseConverge()
        {
            double scale = 1e18;
            Action<double[], double[]> mul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = scale * x[i];
            };
            Action<double[], double[]> pre = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = (1.0 / scale) * x[i];
            };

            double[] b = new double[] { 1.0 * scale, 2.0 * scale };
            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                PreconditionMultiplyF = pre,
                B = b,
                X = null,
                UseXAsInitialGuess = false
            };

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            Assert.True(AllFinite(cg.X));
            double relRes = RelativeResidual(mul, cg.X, b);
            Assert.True(relRes <= 1e-7, "Expected relative residual <= 1e-7, got " + relRes);
            Assert.True(Math.Abs(cg.X[0] - 1.0) <= 1e-6);
            Assert.True(Math.Abs(cg.X[1] - 2.0) <= 1e-6);
        }

        // solvers/SparseSymmetricCG.cs:488-490 has the same dimensionally inconsistent convergence test
        // in SparseSymmetricCGMultipleRHS.SolvePreconditioned().
        [Fact]
        public void S03_MultipleRHS_SolvePreconditioned_LargeScaleIdentityWithExactJacobi_ShouldNotFalseConverge()
        {
            double scale = 1e18;
            Action<double[], double[]> singleMul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = scale * x[i];
            };
            Action<double[], double[]> singlePre = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = (1.0 / scale) * x[i];
            };

            double[][] b = new double[][] {
                new double[] { 1.0 * scale, 2.0 * scale },
                new double[] { 3.0 * scale, 4.0 * scale }
            };
            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = MakeMultiMultiply(singleMul),
                PreconditionMultiplyF = MakeMultiMultiply(singlePre),
                B = b,
                X = null,
                UseXAsInitialGuess = false
            };

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            for (int j = 0; j < b.Length; ++j) {
                Assert.True(AllFinite(cg.X[j]));
                double relRes = RelativeResidual(singleMul, cg.X[j], b[j]);
                Assert.True(relRes <= 1e-7, "RHS " + j + " expected relative residual <= 1e-7, got " + relRes);
            }
        }

        // solvers/SparseSymmetricCG.cs:175,186,218: while (iter++ < MaxIterations) increments iter before
        // break, so even when X is already exact with MaxIterations = 1, iter == 1 and iter < MaxIterations is false.
        [Fact]
        public void S05_SolvePreconditioned_AlreadyExact_MaxIterations1_ShouldReturnTrue()
        {
            Action<double[], double[]> mul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 2.0 * x[i];
            };
            Action<double[], double[]> pre = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 0.5 * x[i];
            };

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                PreconditionMultiplyF = pre,
                B = new double[] { 2.0, 4.0 },
                X = new double[] { 1.0, 2.0 },
                UseXAsInitialGuess = true,
                MaxIterations = 1
            };

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            Assert.True(Math.Abs(cg.X[0] - 1.0) <= 1e-12);
            Assert.True(Math.Abs(cg.X[1] - 2.0) <= 1e-12);
        }

        // solvers/SparseSymmetricCG.cs:175,186,218: converges in 1 step (< MaxIterations = 2), breaks on
        // convergence with iter == 2, then returns iter < MaxIterations (false).
        [Fact]
        public void S06_SolvePreconditioned_ConvergesIn1Step_MaxIterations2_ShouldReturnTrue()
        {
            Action<double[], double[]> mul = (x, y) => { y[0] = 2.0 * x[0]; };
            Action<double[], double[]> pre = (x, y) => { y[0] = 0.5 * x[0]; };

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                PreconditionMultiplyF = pre,
                B = new double[] { 4.0 },
                X = new double[] { 0.0 },
                UseXAsInitialGuess = false,
                MaxIterations = 2
            };

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            Assert.True(Math.Abs(cg.X[0] - 2.0) <= 1e-12);
        }

        // solvers/SparseSymmetricCG.cs:175,217: post-increment in while (iter++ < MaxIterations) also
        // increments on the failing check, reporting Iterations == MaxIterations + 1 on non-convergence.
        [Fact]
        public void S07_SolvePreconditioned_NonConverging_IterationsShouldNotExceedMaxIterations()
        {
            int n = 10;
            Action<double[], double[]> mul = MakeTridiagMultiply(n, 2.0, -1.0);
            Action<double[], double[]> pre = (x, y) => {
                for (int i = 0; i < n; ++i)
                    y[i] = 0.5 * x[i];
            };

            double[] b = new double[n];
            b[0] = 1.0;

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                PreconditionMultiplyF = pre,
                B = b,
                X = null,
                MaxIterations = 3
            };

            bool ok = cg.SolvePreconditioned();
            Assert.False(ok);
            Assert.True(cg.Iterations <= cg.MaxIterations, "Expected Iterations <= 3, got " + cg.Iterations);
        }

        // solvers/SparseSymmetricCG.cs:477,496,548: same while (iter++ < MaxIterations) off-by-one
        // in SparseSymmetricCGMultipleRHS.SolvePreconditioned().
        [Fact]
        public void S08_MultipleRHS_SolvePreconditioned_ConvergesIn1Step_MaxIterations2_ShouldReturnTrue()
        {
            Action<double[], double[]> singleMul = (x, y) => { y[0] = 2.0 * x[0]; };
            Action<double[], double[]> singlePre = (x, y) => { y[0] = 0.5 * x[0]; };

            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = MakeMultiMultiply(singleMul),
                PreconditionMultiplyF = MakeMultiMultiply(singlePre),
                B = new double[][] { new double[] { 4.0 }, new double[] { 6.0 } },
                X = null,
                UseXAsInitialGuess = false,
                MaxIterations = 2
            };

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            Assert.True(Math.Abs(cg.X[0][0] - 2.0) <= 1e-12);
            Assert.True(Math.Abs(cg.X[1][0] - 3.0) <= 1e-12);
        }

        // solvers/SparseSymmetricCG.cs:477,547: post-increment sets Iterations == MaxIterations + 1 on non-convergence.
        [Fact]
        public void S09_MultipleRHS_SolvePreconditioned_NonConverging_IterationsShouldNotExceedMaxIterations()
        {
            int n = 10;
            Action<double[], double[]> singleMul = MakeTridiagMultiply(n, 2.0, -1.0);
            Action<double[], double[]> singlePre = (x, y) => {
                for (int i = 0; i < n; ++i)
                    y[i] = 0.5 * x[i];
            };

            double[] b0 = new double[n];
            double[] b1 = new double[n];
            b0[0] = 1.0;
            b1[n - 1] = 1.0;

            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = MakeMultiMultiply(singleMul),
                PreconditionMultiplyF = MakeMultiMultiply(singlePre),
                B = new double[][] { b0, b1 },
                X = null,
                MaxIterations = 3
            };

            bool ok = cg.SolvePreconditioned();
            Assert.False(ok);
            Assert.True(cg.Iterations <= cg.MaxIterations, "Expected Iterations <= 3, got " + cg.Iterations);
        }

        // solvers/SparseSymmetricCG.cs:67-109: convergence is never checked after the MaxIterations-th
        // iteration, so a 2x2 SPD system that reaches exact residual 0 on iteration 2 returns false.
        [Fact]
        public void S10_Solve_ConvergesOnFinalMaxIteration_ShouldReturnTrue()
        {
            Action<double[], double[]> mul = (x, y) => {
                y[0] = 1.0 * x[0];
                y[1] = 2.0 * x[1];
            };

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                B = new double[] { 1.0, 2.0 },
                X = null,
                UseXAsInitialGuess = false,
                MaxIterations = 2
            };

            bool ok = cg.Solve();
            Assert.True(ok);
            Assert.True(Math.Abs(cg.X[0] - 1.0) <= 1e-12);
            Assert.True(Math.Abs(cg.X[1] - 1.0) <= 1e-12);
        }

        // solvers/SparseSymmetricCG.cs:327-400: same missing final-iteration convergence check in MultipleRHS.Solve().
        [Fact]
        public void S11_MultipleRHS_Solve_ConvergesOnFinalMaxIteration_ShouldReturnTrue()
        {
            Action<double[], double[]> singleMul = (x, y) => {
                y[0] = 1.0 * x[0];
                y[1] = 2.0 * x[1];
            };

            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = MakeMultiMultiply(singleMul),
                B = new double[][] {
                    new double[] { 1.0, 2.0 },
                    new double[] { 3.0, 4.0 }
                },
                X = null,
                UseXAsInitialGuess = false,
                MaxIterations = 2
            };

            bool ok = cg.Solve();
            Assert.True(ok);
            Assert.True(Math.Abs(cg.X[0][0] - 1.0) <= 1e-12);
            Assert.True(Math.Abs(cg.X[0][1] - 1.0) <= 1e-12);
            Assert.True(Math.Abs(cg.X[1][0] - 3.0) <= 1e-12);
            Assert.True(Math.Abs(cg.X[1][1] - 2.0) <= 1e-12);
        }

        // solvers/SparseSymmetricCG.cs:52-65: Dot(B, B) and rho0 underflow to 0 for normal finite B ~ 1e-170,
        // making 0 <= 0 pass immediately and silently returning true with X = [0, 0] (relative residual 1.0).
        [Fact]
        public void S12_Solve_TinyFiniteRHS_ShouldNotFalseConvergeToZero()
        {
            Action<double[], double[]> mul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 2.0 * x[i];
            };
            double[] b = new double[] { 1e-170, 2e-170 };

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                B = b,
                X = null
            };

            bool ok = cg.Solve();
            if (ok) {
                double relRes = RelativeResidual(mul, cg.X, b);
                Assert.True(relRes <= 1e-7, "Expected relative residual <= 1e-7, got " + relRes);
            }
        }

        // solvers/SparseSymmetricCG.cs:155-187: same underflow-to-zero false convergence in SolvePreconditioned().
        [Fact]
        public void S13_SolvePreconditioned_TinyFiniteRHS_ShouldNotFalseConvergeToZero()
        {
            Action<double[], double[]> mul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 2.0 * x[i];
            };
            Action<double[], double[]> pre = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 0.5 * x[i];
            };
            double[] b = new double[] { 1e-170, 2e-170 };

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                PreconditionMultiplyF = pre,
                B = b,
                X = null
            };

            bool ok = cg.SolvePreconditioned();
            if (ok) {
                double relRes = RelativeResidual(mul, cg.X, b);
                Assert.True(relRes <= 1e-7, "Expected relative residual <= 1e-7, got " + relRes);
            }
        }

        // solvers/SparseSymmetricCG.cs:301-325: same underflow-to-zero false convergence in MultipleRHS.Solve().
        [Fact]
        public void S14_MultipleRHS_Solve_TinyFiniteRHS_ShouldNotFalseConvergeToZero()
        {
            Action<double[], double[]> singleMul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 2.0 * x[i];
            };
            double[][] b = new double[][] {
                new double[] { 1e-170, 2e-170 },
                new double[] { 4e-170, 6e-170 }
            };

            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = MakeMultiMultiply(singleMul),
                B = b,
                X = null
            };

            bool ok = cg.Solve();
            if (ok) {
                for (int j = 0; j < b.Length; ++j) {
                    double relRes = RelativeResidual(singleMul, cg.X[j], b[j]);
                    Assert.True(relRes <= 1e-7, "RHS " + j + " expected relative residual <= 1e-7, got " + relRes);
                }
            }
        }

        // solvers/SparseSymmetricCG.cs:442-496: same underflow-to-zero false convergence in MultipleRHS.SolvePreconditioned().
        [Fact]
        public void S25_MultipleRHS_SolvePreconditioned_TinyFiniteRHS_ShouldNotFalseConvergeToZero()
        {
            Action<double[], double[]> singleMul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 2.0 * x[i];
            };
            Action<double[], double[]> singlePre = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = 0.5 * x[i];
            };
            double[][] b = new double[][] {
                new double[] { 1e-170, 2e-170 },
                new double[] { 4e-170, 6e-170 }
            };

            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = MakeMultiMultiply(singleMul),
                PreconditionMultiplyF = MakeMultiMultiply(singlePre),
                B = b,
                X = null
            };

            bool ok = cg.SolvePreconditioned();
            if (ok) {
                for (int j = 0; j < b.Length; ++j) {
                    double relRes = RelativeResidual(singleMul, cg.X[j], b[j]);
                    Assert.True(relRes <= 1e-7, "RHS " + j + " expected relative residual <= 1e-7, got " + relRes);
                }
            }
        }
    }
}
