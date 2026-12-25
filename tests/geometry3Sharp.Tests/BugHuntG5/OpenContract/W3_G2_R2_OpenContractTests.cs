using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G2_R2_OpenContractTests
    {
        [Fact]
        public void FailedNumericFactorizeOnFreshSolver_ReportsZeroFactorNonZeros()
        {
            var solver = new SparseHermitianCholesky(3);
            solver.Add(0, 0, -1.0, 0.0);
            solver.Add(1, 1, 2.0, 0.0);
            solver.Add(2, 2, 2.0, 0.0);

            Assert.False(solver.Factorize());
            Assert.False(solver.IsValid);
            Assert.NotNull(solver.Error);
            Assert.Equal(0, solver.FactorNonZeros);
        }
}
}
