using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G5_R2_ConfirmedTests
    {
        private static DenseMatrix MakeMatrix(int n, params double[] values)
        {
            DenseMatrix m = new DenseMatrix(n, n);
            m.Set(values);
            return m;
        }

        private static bool RunCompute(CholeskyDecomposition chol, bool parallel)
        {
            return parallel ? chol.ComputeParallel() : chol.Compute();
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Compute_PositiveInfinityOnDiagonal_ReturnsFalse(bool parallel)
        {
            DenseMatrix a1 = MakeMatrix(1, double.PositiveInfinity);
            Assert.False(RunCompute(new CholeskyDecomposition(a1), parallel));

            DenseMatrix a2 = MakeMatrix(
                2,
                double.PositiveInfinity, 1.0,
                1.0, 4.0);
            Assert.False(RunCompute(new CholeskyDecomposition(a2), parallel));

            DenseMatrix a3 = MakeMatrix(
                3,
                4.0, 0.0, 0.0,
                0.0, double.PositiveInfinity, 1.0,
                0.0, 1.0, 4.0);
            Assert.False(RunCompute(new CholeskyDecomposition(a3), parallel));
        }
}
}
