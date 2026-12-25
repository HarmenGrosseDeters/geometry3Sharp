using System;
using Xunit;
using g3;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class SparseSymmetricCGOpenContractTests
    {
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

        // solvers/SparseSymmetricCG.cs:41-46,72: reusing a solver on a larger B with UseXAsInitialGuess = false
        // leaves X at the old smaller length; MultiplyAdd silently ignores indices >= X.Length while R converges,
        // and Solve() silently returns true with truncated X.
        [Fact]
        public void S19_Solve_ReuseWithLargerB_UseXAsInitialGuessFalse_ShouldNotReturnTrueWithTruncatedX()
        {
            var cg = new SparseSymmetricCG() {
                MultiplyF = (x, y) => {
                    for (int i = 0; i < x.Length; ++i)
                        y[i] = 2.0 * x[i];
                },
                B = new double[] { 2.0, 4.0 },
                X = null,
                UseXAsInitialGuess = false
            };
            Assert.True(cg.Solve());
            Assert.Equal(2, cg.X.Length);

            cg.B = new double[] { 2.0, 4.0, 6.0 };
            cg.UseXAsInitialGuess = false;

            bool ok = cg.Solve();
            Assert.True(ok);
            Assert.Equal(3, cg.X.Length);
            Assert.True(Math.Abs(cg.X[0] - 1.0) <= 1e-8);
            Assert.True(Math.Abs(cg.X[1] - 2.0) <= 1e-8);
            Assert.True(Math.Abs(cg.X[2] - 3.0) <= 1e-8);
        }

        // solvers/SparseSymmetricCG.cs:144-149,194: same silent truncation in SolvePreconditioned() using DiagonalMatrix.Multiply.
        [Fact]
        public void S20_SolvePreconditioned_ReuseWithLargerB_UseXAsInitialGuessFalse_ShouldNotReturnTrueWithTruncatedX()
        {
            DiagonalMatrix a2 = new DiagonalMatrix(2);
            DiagonalMatrix p2 = new DiagonalMatrix(2);
            for (int i = 0; i < 2; ++i) {
                a2.Set(i, i, 2.0);
                p2.Set(i, i, 0.5);
            }

            var cg = new SparseSymmetricCG() {
                MultiplyF = a2.Multiply,
                PreconditionMultiplyF = p2.Multiply,
                B = new double[] { 2.0, 4.0 },
                X = null,
                UseXAsInitialGuess = false
            };
            Assert.True(cg.SolvePreconditioned());
            Assert.Equal(2, cg.X.Length);

            DiagonalMatrix a3 = new DiagonalMatrix(3);
            DiagonalMatrix p3 = new DiagonalMatrix(3);
            for (int i = 0; i < 3; ++i) {
                a3.Set(i, i, 2.0);
                p3.Set(i, i, 0.5);
            }
            cg.MultiplyF = a3.Multiply;
            cg.PreconditionMultiplyF = p3.Multiply;
            cg.B = new double[] { 2.0, 4.0, 6.0 };
            cg.UseXAsInitialGuess = false;

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            Assert.Equal(3, cg.X.Length);
            Assert.True(Math.Abs(cg.X[2] - 3.0) <= 1e-8);
        }

        // solvers/SparseSymmetricCG.cs:279,291,301: jagged B with B[1].Length > B[0].Length silently truncates
        // B[1] to B[0].Length in Array.Copy (while computing norm[1] over all of B[1]) and returns true.
        [Fact]
        public void S21_MultipleRHS_Solve_MismatchedRHSRowLengths_ShouldNotSilentlyTruncateAndReturnTrue()
        {
            double[][] b = new double[][] {
                new double[] { 2.0, 4.0 },
                new double[] { 2.0, 4.0, 6.0 }
            };
            var cg = new SparseSymmetricCGMultipleRHS() {
                MultiplyF = (xs, ys) => {
                    for (int j = 0; j < xs.Length; ++j)
                        for (int i = 0; i < xs[j].Length; ++i)
                            ys[j][i] = 2.0 * xs[j][i];
                },
                B = b,
                X = null
            };

            Assert.ThrowsAny<Exception>(() => cg.Solve());
        }

        // solvers/SparseSymmetricCG.cs:67-78: MaxIterations = 0 still executes 1 CG iteration before entering
        // the loop, mutating caller's X from [0, 0] to [2, 3] and reporting Iterations = 1.
        [Fact]
        public void S22_Solve_MaxIterationsZero_ShouldNotMutateXOrExecuteIteration()
        {
            double[] x = new double[] { 0.0, 0.0 };
            var cg = new SparseSymmetricCG() {
                MultiplyF = (vx, vy) => {
                    for (int i = 0; i < vx.Length; ++i)
                        vy[i] = 2.0 * vx[i];
                },
                B = new double[] { 4.0, 6.0 },
                X = x,
                UseXAsInitialGuess = true,
                MaxIterations = 0
            };

            bool ok = cg.Solve();
            Assert.False(ok);
            Assert.Equal(0, cg.Iterations);
            Assert.Equal(0.0, cg.X[0]);
            Assert.Equal(0.0, cg.X[1]);
        }

        // solvers/SparseSymmetricCG.cs:174-217: when X is already exact (0 CG steps performed),
        // SolvePreconditioned() reports Iterations = 1 instead of 0 (inconsistent with Solve()).
        [Fact]
        public void S23_SolvePreconditioned_AlreadyExact_IterationsShouldBeZero()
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
                UseXAsInitialGuess = true
            };

            bool ok = cg.SolvePreconditioned();
            Assert.True(ok);
            Assert.Equal(0, cg.Iterations);
        }

        // solvers/SparseSymmetricCG.cs:48,72-87: with a huge bad initial guess X = [1e17, 1e17] on A = I, B = [1, 1],
        // B is lost in R_0 = B - A*X_0; step 1 cancels X_1 = [0, 0] and recursive R_1 = [0, 0], silently
        // returning true with true relative residual 1.0 (100% error).
        [Fact]
        public void S24_Solve_HugeBadInitialGuess_ShouldNotFalseConvergeWithFullError()
        {
            Action<double[], double[]> mul = (x, y) => {
                for (int i = 0; i < x.Length; ++i)
                    y[i] = x[i];
            };
            double[] b = new double[] { 1.0, 1.0 };

            var cg = new SparseSymmetricCG() {
                MultiplyF = mul,
                B = b,
                X = new double[] { 1e17, 1e17 },
                UseXAsInitialGuess = true
            };

            bool ok = cg.Solve();
            if (ok) {
                double relRes = RelativeResidual(mul, cg.X, b);
                Assert.True(relRes <= 1e-6, "Returned true with true relative residual " + relRes);
            }
        }
    }
}
