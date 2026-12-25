using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G5_R1_ConfirmedTests
    {
        private static DenseMatrix MakeMatrix(int rows, int cols, params double[] values)
        {
            DenseMatrix m = new DenseMatrix(rows, cols);
            m.Set(values);
            return m;
        }

        [Fact]
        public void Cholesky_Compute_RejectsPositiveInfinityDiagonal()
        {
            DenseMatrix m1 = MakeMatrix(1, 1, double.PositiveInfinity);
            Assert.False(new CholeskyDecomposition(m1).Compute());

            DenseMatrix m2 = MakeMatrix(2, 2,
                4.0, 0.0,
                0.0, double.PositiveInfinity);
            Assert.False(new CholeskyDecomposition(m2).Compute());

            DenseMatrix m3 = MakeMatrix(2, 2,
                double.PositiveInfinity, 1.0,
                1.0, 4.0);
            Assert.False(new CholeskyDecomposition(m3).Compute());
        }

        [Fact]
        public void Cholesky_ComputeParallel_RejectsPositiveInfinityDiagonal()
        {
            DenseMatrix m1 = MakeMatrix(1, 1, double.PositiveInfinity);
            Assert.False(new CholeskyDecomposition(m1).ComputeParallel());

            DenseMatrix m2 = MakeMatrix(2, 2,
                4.0, 0.0,
                0.0, double.PositiveInfinity);
            Assert.False(new CholeskyDecomposition(m2).ComputeParallel());

            DenseMatrix m3 = MakeMatrix(2, 2,
                double.PositiveInfinity, 1.0,
                1.0, 4.0);
            Assert.False(new CholeskyDecomposition(m3).ComputeParallel());
        }
}
}
