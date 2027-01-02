using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3930: SparseList and SparseObjectList give the same non-zero values in both storages (the size selects the
    /// array or the dictionary), and SparseCholesky.MaxFactorValues holds for the call it is set for.
    /// </summary>
    public class SparseStorageTests
    {
        [Theory]
        [InlineData(100)]
        [InlineData(5000)]
        public void NonZeroValues_LeavesOutElementsThatWereSetBackToZero(int size)
        {
            var numbers = new SparseList<int>(size, 1, 0);
            numbers[7] = 3; numbers[9] = 4; numbers[7] = 0;
            Assert.Equal(new[] { 9 }, numbers.NonZeroValues().Select(v => v.Key));
            var objects = new SparseObjectList<string>(size, 1);
            objects[7] = "a"; objects[9] = "b"; objects[7] = null;
            Assert.Equal(new[] { 9 }, objects.NonZeroValues().Select(v => v.Key));
            var strings = new SparseList<string>(size, 1, "");
            strings[7] = null; strings[9] = "b"; strings[11] = "";
            Assert.Equal(new[] { 7, 9 }, strings.NonZeroValues().Select(v => v.Key).OrderBy(k => k));
        }

        // the full 2 x 2 matrix is one block of 4 values: too many for the limit 3, not for the limit 4
        [Fact]
        public void MaxFactorValues_ChangedBetweenTwoCalls_HoldsForTheSecondCall()
        {
            var chol = new SparseCholesky(2) { MaxFactorValues = 3 };
            chol.Add(0, 0, 4); chol.Add(1, 1, 4); chol.Add(1, 0, 1);
            Assert.False(chol.Factorize());
            Assert.True(chol.FactorTooLarge);
            chol.MaxFactorValues = 4;
            Assert.True(chol.Factorize(), chol.Error);
            Assert.False(chol.FactorTooLarge);
            var x = new double[2];
            chol.Solve(new double[] { 5, 5 }, x);
            Assert.Equal(1.0, x[0], 12);
            Assert.Equal(1.0, x[1], 12);
            chol.MaxFactorValues = 3;
            Assert.False(chol.Factorize());
            Assert.True(chol.FactorTooLarge);
            Assert.False(chol.FactorAllocated);
            chol.MaxFactorValues = long.MaxValue;
            Assert.True(chol.Factorize(), chol.Error);
        }

        [Fact]
        public void Add_AfterFactorize_InvalidatesTheFactor()
        {
            var chol = new SparseCholesky(2);
            chol.Add(0, 0, 4); chol.Add(1, 1, 4);
            Assert.True(chol.Factorize());
            chol.Add(0, 0, 4);      // diag(8, 4)
            Assert.False(chol.IsValid);
            var x = new double[2];
            Assert.Throws<InvalidOperationException>(() => chol.Solve(new[] { 8.0, 8.0 }, x));
            Assert.True(chol.Factorize(), chol.Error);
            chol.Solve(new[] { 8.0, 8.0 }, x);
            Assert.Equal(1.0, x[0], 12);
            Assert.Equal(2.0, x[1], 12);
        }
    }
}
