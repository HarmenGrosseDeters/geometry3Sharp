using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G2_R1_OpenContractTests
    {
        [Fact]
        public void Factorize_NonPositiveDefinite_ReportsZeroFactorNonZeros()
        {
            var ch = new SparseHermitianCholesky(3);
            ch.Add(0, 0, 2.0, 0.0);
            ch.Add(1, 1, -1.0, 0.0);
            ch.Add(2, 2, 2.0, 0.0);
            ch.Add(1, 0, 0.5, 0.5);
            ch.Add(2, 1, 0.5, -0.5);

            Assert.False(ch.Factorize());
            Assert.False(ch.IsValid);
            Assert.NotNull(ch.Error);
            Assert.Equal(0, ch.FactorNonZeros);
        }
}
}
