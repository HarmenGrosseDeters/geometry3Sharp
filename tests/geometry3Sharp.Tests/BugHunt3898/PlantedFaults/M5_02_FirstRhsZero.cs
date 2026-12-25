using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_02_FirstRhsZero
    {
        // A x = 0 has the solution 0, and a zero right-hand side does not make the other systems unsolvable.
        // A = tridiagonal (-1, 2, -1), n = 200, B[1] = A * (1, ..., 1), so X[1] = (1, ..., 1); alone, B[1] is solved.
        [Fact]
        public void ZeroFirstRightHandSide_OthersAreStillSolved()
        {
            const int n = 200;
            Action<double[][], double[][]> multiply = (x, b) => {
                for (int j = 0; j < x.Length; ++j)
                    for (int i = 0; i < n; ++i)
                        b[j][i] = 2 * x[j][i] - (i > 0 ? x[j][i - 1] : 0) - (i < n - 1 ? x[j][i + 1] : 0);
            };
            double[] ones = Enumerable.Repeat(1.0, n).ToArray();
            var alone = new SparseSymmetricCGMultipleRHS() { B = new[] { new double[n] }, MultiplyF = multiply };
            multiply(new[] { ones }, alone.B);
            Assert.True(alone.Solve());
            var B = new[] { new double[n], new double[n] };
            multiply(new[] { new double[n], ones }, B);
            var cg = new SparseSymmetricCGMultipleRHS() { B = B, MultiplyF = multiply };
            Assert.True(cg.Solve(), "not converged after " + cg.Iterations + " iterations");
            for (int i = 0; i < n; ++i)
                Assert.Equal(1.0, cg.X[1][i], 6);
        }
    }
}
