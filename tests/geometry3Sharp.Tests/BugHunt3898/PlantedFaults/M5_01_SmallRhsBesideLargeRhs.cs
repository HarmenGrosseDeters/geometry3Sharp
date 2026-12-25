using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_01_SmallRhsBesideLargeRhs
    {
        // SparseSymmetricCGMultipleRHS.Solve() returning true means converged (docs/qa/success-contract-audit.md:122),
        // for each right-hand side. A = [[4,1],[1,3]], B[1] = (1,2) has the solution (1/11, 7/11) by hand; the size of B[0]
        // does not change that.
        [Fact]
        public void SmallRightHandSide_IsSolvedToItsOwnTolerance()
        {
            var cg = new SparseSymmetricCGMultipleRHS() {
                B = new[] { new double[] { 1e10, 2e10 }, new double[] { 1, 2 } },
                MultiplyF = (x, b) => {
                    for (int j = 0; j < x.Length; ++j) { b[j][0] = 4 * x[j][0] + x[j][1]; b[j][1] = x[j][0] + 3 * x[j][1]; }
                }
            };
            Assert.True(cg.Solve());
            Assert.Equal(1.0 / 11, cg.X[1][0], 6);
            Assert.Equal(7.0 / 11, cg.X[1][1], 6);
        }
    }
}
