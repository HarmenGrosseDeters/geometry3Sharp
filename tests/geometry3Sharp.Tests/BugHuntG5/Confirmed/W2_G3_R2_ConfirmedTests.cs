using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G3_R2_ConfirmedTests
    {
        static DenseMatrix MakeDense(int rows, int cols, params double[] values)
        {
            DenseMatrix m = new DenseMatrix(rows, cols);
            m.Set(values);
            return m;
        }

        static double[,] DenseMultiplyRef(double[,] a, double[,] b)
        {
            int m = a.GetLength(0);
            int kLen = a.GetLength(1);
            int n = b.GetLength(1);
            double[,] c = new double[m, n];
            for (int i = 0; i < m; ++i) {
                for (int j = 0; j < n; ++j) {
                    double sum = 0.0;
                    for (int k = 0; k < kLen; ++k)
                        sum += a[i, k] * b[k, j];
                    c[i, j] = sum;
                }
            }
            return c;
        }

        static double[,] To2D(DenseMatrix m)
        {
            double[,] a = new double[m.Rows, m.Columns];
            for (int r = 0; r < m.Rows; ++r)
                for (int c = 0; c < m.Columns; ++c)
                    a[r, c] = m[r, c];
            return a;
        }

        static void AssertCloseRelative(double expected, double actual, double relTol = 1e-12)
        {
            double tol = Math.Max(relTol * Math.Abs(expected), 1e-30);
            Assert.True(Math.Abs(expected - actual) <= tol,
                string.Format("expected {0:G17}, got {1:G17}", expected, actual));
        }

        [Fact]
        public void Square_SmallRealisticEntries_PreservesExactProduct()
        {
            DenseMatrix symDense = MakeDense(3, 3,
                1e-4, 2e-5, 0.0,
                2e-5, 1e-4, 1e-5,
                0.0,  1e-5, 1e-5);
            double[,] symExpected = DenseMultiplyRef(To2D(symDense), To2D(symDense));

            PackedSparseMatrix symPacked = PackedSparseMatrix.FromDense(symDense, true);
            symPacked.Sort();
            PackedSparseMatrix symSq = symPacked.Square();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    AssertCloseRelative(symExpected[r, c], symSq[r, c]);

            SymmetricSparseMatrix symSparse = new SymmetricSparseMatrix(symDense);
            PackedSparseMatrix symSparseSq = symSparse.SquarePackedParallel();
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    AssertCloseRelative(symExpected[r, c], symSparseSq[r, c]);

            DenseMatrix nonSymDense = MakeDense(2, 2,
                1e-4, 1e-4,
                0.0,  1e-4);
            double[,] nonSymExpected = DenseMultiplyRef(To2D(nonSymDense), To2D(nonSymDense));

            PackedSparseMatrix nonSymPacked = PackedSparseMatrix.FromDense(nonSymDense, false);
            nonSymPacked.Sort();
            PackedSparseMatrix nonSymSq = nonSymPacked.Square();
            for (int r = 0; r < 2; ++r)
                for (int c = 0; c < 2; ++c)
                    AssertCloseRelative(nonSymExpected[r, c], nonSymSq[r, c]);
        }

        [Fact]
        public void Square_NaNAndInfCancellation_PropagatesNaN()
        {
            DenseMatrix symNaN = MakeDense(2, 2,
                double.NaN, 0.0,
                0.0, 2.0);
            PackedSparseMatrix symPacked = PackedSparseMatrix.FromDense(symNaN, true);
            symPacked.Sort();
            PackedSparseMatrix symSq = symPacked.Square();
            Assert.True(double.IsNaN(symSq[0, 0]));
            AssertCloseRelative(4.0, symSq[1, 1]);

            SymmetricSparseMatrix s = new SymmetricSparseMatrix(2);
            s.Set(0, 0, double.NaN);
            s.Set(1, 1, 2.0);
            PackedSparseMatrix sSq = s.SquarePackedParallel();
            Assert.True(double.IsNaN(sSq[0, 0]));
            AssertCloseRelative(4.0, sSq[1, 1]);

            DenseMatrix nonSymNaN = MakeDense(2, 2,
                double.NaN, 1.0,
                0.0, 2.0);
            PackedSparseMatrix nonSymPacked = PackedSparseMatrix.FromDense(nonSymNaN, false);
            nonSymPacked.Sort();
            PackedSparseMatrix nonSymSq = nonSymPacked.Square();
            Assert.True(double.IsNaN(nonSymSq[0, 0]));
            Assert.True(double.IsNaN(nonSymSq[0, 1]));
            AssertCloseRelative(4.0, nonSymSq[1, 1]);

            DenseMatrix infCancel = MakeDense(2, 2,
                double.PositiveInfinity, double.NegativeInfinity,
                1.0, 1.0);
            PackedSparseMatrix infPacked = PackedSparseMatrix.FromDense(infCancel, false);
            infPacked.Sort();
            PackedSparseMatrix infSq = infPacked.Square();
            Assert.True(double.IsNaN(infSq[0, 0]));
        }

        [Fact]
        public void DotRowColumn_RectangularMatrices_MatchesDenseProduct()
        {
            DenseMatrix aDense = MakeDense(2, 3,
                1.0, 0.0, 2.0,
                0.0, 3.0, 4.0);
            DenseMatrix bDense = MakeDense(3, 4,
                5.0, 0.0, 1.0, 2.0,
                0.0, 6.0, 0.0, 1.0,
                7.0, 8.0, 0.0, 3.0);
            double[,] expected = DenseMultiplyRef(To2D(aDense), To2D(bDense));

            PackedSparseMatrix a = PackedSparseMatrix.FromDense(aDense, false);
            PackedSparseMatrix bT = PackedSparseMatrix.FromDense(bDense.Transpose(), false);
            a.Sort();
            bT.Sort();

            for (int r = 0; r < 2; ++r) {
                for (int c = 0; c < 4; ++c)
                    AssertCloseRelative(expected[r, c], a.DotRowColumn(r, c, bT));
            }

            DenseMatrix incompatibleT = MakeDense(2, 5,
                1.0, 2.0, 3.0, 4.0, 5.0,
                6.0, 7.0, 8.0, 9.0, 10.0);
            PackedSparseMatrix badT = PackedSparseMatrix.FromDense(incompatibleT, false);
            badT.Sort();
            Assert.Throws<Exception>(() => a.DotRowColumn(0, 0, badT));
        }

        [Fact]
        public void DotRowAllColumns_RectangularMatrices_MatchesDenseProduct()
        {
            DenseMatrix aDense = MakeDense(2, 3,
                1.0, 0.0, 2.0,
                0.0, 3.0, 4.0);
            DenseMatrix bDense = MakeDense(3, 4,
                5.0, 0.0, 1.0, 2.0,
                0.0, 6.0, 0.0, 1.0,
                7.0, 8.0, 0.0, 3.0);
            double[,] expected = DenseMultiplyRef(To2D(aDense), To2D(bDense));

            PackedSparseMatrix a = PackedSparseMatrix.FromDense(aDense, false);
            PackedSparseMatrix bT = PackedSparseMatrix.FromDense(bDense.Transpose(), false);
            a.Sort();
            bT.Sort();

            double[] sums = new double[4];
            int[] colIndices = new int[4];
            for (int r = 0; r < 2; ++r) {
                a.DotRowAllColumns(r, sums, colIndices, bT);
                for (int c = 0; c < 4; ++c)
                    AssertCloseRelative(expected[r, c], sums[c]);
            }

            DenseMatrix tallDense = MakeDense(4, 3,
                1.0, 0.0, 2.0,
                0.0, 3.0, 0.0,
                4.0, 5.0, 0.0,
                0.0, 0.0, 6.0);
            DenseMatrix narrowDense = MakeDense(3, 2,
                2.0, 1.0,
                0.0, 3.0,
                4.0, 0.0);
            double[,] expectedTall = DenseMultiplyRef(To2D(tallDense), To2D(narrowDense));

            PackedSparseMatrix tall = PackedSparseMatrix.FromDense(tallDense, false);
            PackedSparseMatrix narrowT = PackedSparseMatrix.FromDense(narrowDense.Transpose(), false);
            tall.Sort();
            narrowT.Sort();

            double[] sums2 = new double[2];
            int[] colIndices2 = new int[2];
            for (int r = 0; r < 4; ++r) {
                tall.DotRowAllColumns(r, sums2, colIndices2, narrowT);
                for (int c = 0; c < 2; ++c)
                    AssertCloseRelative(expectedTall[r, c], sums2[c]);
            }

            DenseMatrix incompatibleT = MakeDense(2, 5,
                1.0, 2.0, 3.0, 4.0, 5.0,
                6.0, 7.0, 8.0, 9.0, 10.0);
            PackedSparseMatrix badT = PackedSparseMatrix.FromDense(incompatibleT, false);
            badT.Sort();
            Assert.Throws<Exception>(() => a.DotRowAllColumns(0, new double[2], new int[2], badT));
        }

        [Fact]
        public void DotRowAllColumns_UnsortedMatrix_ThrowsException()
        {
            DVector<matrix_entry> entriesA = new DVector<matrix_entry>();
            entriesA.Add(new matrix_entry() { r = 0, c = 2, value = 5.0 });
            entriesA.Add(new matrix_entry() { r = 0, c = 0, value = 2.0 });
            entriesA.Add(new matrix_entry() { r = 1, c = 1, value = 1.0 });
            entriesA.Add(new matrix_entry() { r = 2, c = 2, value = 1.0 });
            PackedSparseMatrix a = new PackedSparseMatrix(entriesA, 3, 3, false);

            DenseMatrix bDense = MakeDense(3, 3,
                3.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                4.0, 0.0, 1.0);
            PackedSparseMatrix bT = PackedSparseMatrix.FromDense(bDense.Transpose(), false);
            bT.Sort();

            Assert.Throws<Exception>(() => a.DotRowAllColumns(0, new double[3], new int[3], bT));
        }

        [Fact]
        public void Square_AfterOffDiagonalIndexerMutation_MatchesDenseProduct()
        {
            DenseMatrix initial = MakeDense(2, 2,
                1.0, 2.0,
                2.0, 3.0);
            PackedSparseMatrix m = PackedSparseMatrix.FromDense(initial, true);
            m.Sort();

            m[0, 1] = 10.0;

            double[,] mutated = new double[,] {
                { 1.0, 10.0 },
                { 2.0,  3.0 }
            };
            double[,] expected = DenseMultiplyRef(mutated, mutated);

            PackedSparseMatrix sq = m.Square();
            for (int r = 0; r < 2; ++r)
                for (int c = 0; c < 2; ++c)
                    AssertCloseRelative(expected[r, c], sq[r, c]);
        }

        [Fact]
        public void MaxNorm_WithNaNEntry_ReturnsNaN()
        {
            PackedSparseMatrix singleNaN = PackedSparseMatrix.FromDense(MakeDense(1, 1, double.NaN), false);
            Assert.True(double.IsNaN(singleNaN.MaxNorm));

            PackedSparseMatrix mixedNaN = PackedSparseMatrix.FromDense(
                MakeDense(2, 2, double.NaN, 0.0, 0.0, 3.0), true);
            Assert.True(double.IsNaN(mixedNaN.MaxNorm));
        }
    }
}
