using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G2_R2_ConfirmedTests
    {
        [Fact]
        public void AddAfterFactorize_InvalidatesIsValidAndPreventsStaleSolve()
        {
            var solver = new SparseHermitianCholesky(2);
            solver.Add(0, 0, 2.0, 0.0);
            solver.Add(1, 1, 2.0, 0.0);
            Assert.True(solver.Factorize());
            Assert.True(solver.IsValid);

            solver.Add(0, 0, 6.0, 0.0);

            Assert.False(solver.IsValid);
            var b = new double[] { 8.0, 0.0, 2.0, 0.0 };
            var x = new double[4];
            Assert.Throws<InvalidOperationException>(() => solver.Solve(b, x));
        }

        [Fact]
        public void AddOffDiagonalAfterFactorize_InvalidatesIsValidAndPreventsStaleSolve()
        {
            var solver = new SparseHermitianCholesky(2);
            solver.Add(0, 0, 4.0, 0.0);
            solver.Add(1, 1, 5.0, 0.0);
            Assert.True(solver.Factorize());
            Assert.True(solver.IsValid);

            solver.Add(1, 0, 1.0, 2.0);

            Assert.False(solver.IsValid);
            var b = new double[] { 4.0, -1.0, 9.0, -2.0 };
            var x = new double[4];
            Assert.Throws<InvalidOperationException>(() => solver.Solve(b, x));
        }

        [Fact]
        public void AddInvalidEntryAfterFactorize_InvalidatesIsValid()
        {
            var solverA = new SparseHermitianCholesky(2);
            solverA.Add(0, 0, 4.0, 0.0);
            solverA.Add(1, 1, 4.0, 0.0);
            Assert.True(solverA.Factorize());

            solverA.Add(0, 0, double.NaN, 0.0);

            Assert.False(solverA.IsValid);
            Assert.Throws<InvalidOperationException>(() => solverA.Solve(new double[4], new double[4]));

            var solverB = new SparseHermitianCholesky(2);
            solverB.Add(0, 0, 4.0, 0.0);
            solverB.Add(1, 1, 4.0, 0.0);
            Assert.True(solverB.Factorize());

            solverB.Add(0, 0, 0.0, 1.0);

            Assert.False(solverB.IsValid);
            Assert.Throws<InvalidOperationException>(() => solverB.Solve(new double[4], new double[4]));
        }

        [Fact]
        public void Clear_ResetsFactorNonZeros()
        {
            var solver = new SparseHermitianCholesky(3);
            solver.Add(0, 0, 4.0, 0.0);
            solver.Add(1, 0, 2.0, 2.0);
            solver.Add(1, 1, 11.0, 0.0);
            solver.Add(2, 0, 4.0, -2.0);
            solver.Add(2, 1, -2.0, 3.0);
            solver.Add(2, 2, 14.0, 0.0);
            Assert.True(solver.Factorize());
            Assert.True(solver.FactorNonZeros > 0);

            solver.Clear();

            Assert.False(solver.IsValid);
            Assert.Equal(0, solver.FactorNonZeros);
        }

        [Fact]
        public void FailedFactorizeAfterSuccess_ClearsStaleFactorNonZeros()
        {
            var solver = new SparseHermitianCholesky(3);
            solver.Add(0, 0, 4.0, 0.0);
            solver.Add(1, 0, 2.0, 2.0);
            solver.Add(1, 1, 11.0, 0.0);
            solver.Add(2, 0, 4.0, -2.0);
            solver.Add(2, 1, -2.0, 3.0);
            solver.Add(2, 2, 14.0, 0.0);
            Assert.True(solver.Factorize());
            Assert.Equal(6, solver.FactorNonZeros);

            solver.Clear();
            solver.Add(0, 0, 2.0, 1.0);
            solver.Add(1, 1, 2.0, 0.0);
            solver.Add(2, 2, 2.0, 0.0);
            Assert.False(solver.Factorize());
            Assert.False(solver.IsValid);
            Assert.NotNull(solver.Error);
            Assert.Equal(0, solver.FactorNonZeros);

            solver.Clear();
            solver.Add(0, 0, 2.0, 0.0);
            solver.Add(5, 0, 1.0, 0.0);
            Assert.False(solver.Factorize());
            Assert.False(solver.IsValid);
            Assert.NotNull(solver.Error);
            Assert.Equal(0, solver.FactorNonZeros);
        }
}
}
