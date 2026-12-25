using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G2_R1_ConfirmedTests
    {
        [Fact]
        public void Add_AfterFactorize_ValidUpdate_InvalidatesIsValidAndRejectsStaleSolve()
        {
            var ch = new SparseHermitianCholesky(2);
            ch.Add(0, 0, 4.0, 0.0);
            ch.Add(1, 1, 5.0, 0.0);
            ch.Add(1, 0, 1.0, -1.0);
            Assert.True(ch.Factorize());
            Assert.True(ch.IsValid);

            ch.Add(0, 0, 6.0, 0.0);
            ch.Add(1, 0, 0.5, 0.5);

            Assert.False(ch.IsValid);
            var b = new double[] { 1.0, 2.0, -3.0, 4.0 };
            var x = new double[4];
            Assert.Throws<InvalidOperationException>(() => ch.Solve(b, x));
        }

        [Fact]
        public void Add_AfterFactorize_InvalidEntry_InvalidatesIsValidAndRejectsStaleSolve()
        {
            var chNan = new SparseHermitianCholesky(2);
            chNan.Add(0, 0, 3.0, 0.0);
            chNan.Add(1, 1, 3.0, 0.0);
            Assert.True(chNan.Factorize());
            Assert.True(chNan.IsValid);

            chNan.Add(0, 0, double.NaN, 0.0);

            Assert.False(chNan.IsValid);
            Assert.Throws<InvalidOperationException>(() => chNan.Solve(new double[4], new double[4]));

            var chNonHerm = new SparseHermitianCholesky(2);
            chNonHerm.Add(0, 0, 3.0, 0.0);
            chNonHerm.Add(1, 1, 3.0, 0.0);
            Assert.True(chNonHerm.Factorize());
            Assert.True(chNonHerm.IsValid);

            chNonHerm.Add(0, 0, 0.0, 1.0);

            Assert.False(chNonHerm.IsValid);
            Assert.Throws<InvalidOperationException>(() => chNonHerm.Solve(new double[4], new double[4]));
        }

        [Fact]
        public void Clear_AfterFactorize_ResetsFactorNonZerosToZero()
        {
            var ch = new SparseHermitianCholesky(3);
            ch.Add(0, 0, 5.0, 0.0);
            ch.Add(1, 1, 5.0, 0.0);
            ch.Add(2, 2, 5.0, 0.0);
            ch.Add(1, 0, 1.0, 0.5);
            ch.Add(2, 1, -0.5, 1.0);
            Assert.True(ch.Factorize());
            Assert.True(ch.FactorNonZeros > 0);

            ch.Clear();

            Assert.False(ch.IsValid);
            Assert.Equal(0, ch.FactorNonZeros);
        }

        [Fact]
        public void Factorize_FailedAfterPriorSuccess_DoesNotRetainStaleFactorNonZeros()
        {
            var ch = new SparseHermitianCholesky(3);
            ch.Add(0, 0, 4.0, 0.0);
            ch.Add(1, 1, 4.0, 0.0);
            ch.Add(2, 2, 4.0, 0.0);
            ch.Add(1, 0, 1.0, 0.25);
            ch.Add(2, 0, 0.25, -1.0);
            Assert.True(ch.Factorize());
            Assert.True(ch.FactorNonZeros > 0);

            ch.Clear();
            ch.Add(0, 0, 4.0, 1.0);
            ch.Add(1, 1, 4.0, 0.0);
            ch.Add(2, 2, 4.0, 0.0);
            Assert.False(ch.Factorize());
            Assert.False(ch.IsValid);
            Assert.NotNull(ch.Error);
            Assert.Equal(0, ch.FactorNonZeros);

            ch.Clear();
            ch.Add(0, 0, double.NaN, 0.0);
            Assert.False(ch.Factorize());
            Assert.False(ch.IsValid);
            Assert.NotNull(ch.Error);
            Assert.Equal(0, ch.FactorNonZeros);
        }
}
}
