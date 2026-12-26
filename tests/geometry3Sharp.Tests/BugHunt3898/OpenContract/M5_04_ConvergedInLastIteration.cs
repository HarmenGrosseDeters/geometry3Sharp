using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M5_04_ConvergedInLastIteration
    {
        // In exact arithmetic CG solves an n x n system in n iterations (Golub, Van Loan), and a starting guess that is the
        // solution needs none. With MaxIterations = 1 a solve that ends with the exact solution is converged, so true.
        [Fact]
        public void ExactSolutionWithinMaxIterations_ReturnsTrue()
        {
            Func<double[], SparseSymmetricCG> make = guess => new SparseSymmetricCG() {
                B = new double[] { 8 }, X = guess, MaxIterations = 1,
                MultiplyF = (x, b) => { b[0] = 2 * x[0]; },
                PreconditionMultiplyF = (r, z) => { z[0] = r[0] / 2; }
            };
            var exactGuess = make(new double[] { 4 });
            bool okGuess = exactGuess.SolvePreconditioned();
            Assert.Equal(4.0, exactGuess.X[0]);
            var oneStep = make(null);
            bool okStep = oneStep.Solve();
            Assert.Equal(4.0, oneStep.X[0]);
            Assert.True(okGuess && okStep, "exact guess: " + okGuess + ", one step: " + okStep);
        }
    }
}
