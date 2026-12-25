using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_03_PreconditionedStopTest
    {
        // true means converged: |B - A X| is small against |B| (docs/qa/success-contract-audit.md:122; Solve() tests just that).
        // A = s * [[4,1],[1,3]], B = (1,2), Jacobi preconditioner as in LaplacianMeshSmoother: X = (1,7) / (11 s) for every s.
        [Theory]
        [InlineData(1.0)]
        [InlineData(1e10)]
        [InlineData(1e18)]
        public void StiffMatrix_TrueOnlyWithSmallResidual(double s)
        {
            var cg = new SparseSymmetricCG() {
                B = new double[] { 1, 2 },
                MultiplyF = (x, b) => { b[0] = s * (4 * x[0] + x[1]); b[1] = s * (x[0] + 3 * x[1]); },
                PreconditionMultiplyF = (r, z) => { z[0] = r[0] / (4 * s); z[1] = r[1] / (3 * s); }
            };
            Assert.True(cg.SolvePreconditioned());
            Assert.Equal(1.0 / 11, cg.X[0] * s, 5);
            Assert.Equal(7.0 / 11, cg.X[1] * s, 5);
        }
    }
}
