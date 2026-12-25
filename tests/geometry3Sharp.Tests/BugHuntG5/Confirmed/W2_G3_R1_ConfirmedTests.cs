using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G3_R1_ConfirmedTests
    {
        private static PackedSparseMatrix BuildPacked(double[,] dense, bool sort)
        {
            int rows = dense.GetLength(0);
            int cols = dense.GetLength(1);
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            for (int r = 0; r < rows; ++r) {
                for (int c = 0; c < cols; ++c) {
                    if (dense[r, c] != 0.0)
                        entries.Add(new matrix_entry { r = r, c = c, value = dense[r, c] });
                }
            }
            PackedSparseMatrix m = new PackedSparseMatrix(entries, rows, cols, false);
            if (sort)
                m.Sort(false);
            return m;
        }

        private static double[,] DenseTranspose(double[,] a)
        {
            int rows = a.GetLength(0);
            int cols = a.GetLength(1);
            double[,] t = new double[cols, rows];
            for (int r = 0; r < rows; ++r)
                for (int c = 0; c < cols; ++c)
                    t[c, r] = a[r, c];
            return t;
        }

        private static double[,] DenseMultiply(double[,] a, double[,] b)
        {
            int m = a.GetLength(0);
            int k = a.GetLength(1);
            int n = b.GetLength(1);
            double[,] res = new double[m, n];
            for (int r = 0; r < m; ++r) {
                for (int c = 0; c < n; ++c) {
                    double sum = 0.0;
                    for (int i = 0; i < k; ++i)
                        sum += a[r, i] * b[i, c];
                    res[r, c] = sum;
                }
            }
            return res;
        }

        private static DenseMatrix ToDenseMatrix(double[,] a)
        {
            int rows = a.GetLength(0);
            int cols = a.GetLength(1);
            DenseMatrix dm = new DenseMatrix(rows, cols);
            for (int r = 0; r < rows; ++r)
                for (int c = 0; c < cols; ++c)
                    dm[r, c] = a[r, c];
            return dm;
        }

        [Fact]
        public void Square_SymmetricSmallScale_PreservesNonZeroEntries()
        {
            double[,] a = new double[,] {
                { 5e-5,  2e-5,  0.0  },
                { 2e-5,  5e-5, -1e-5 },
                { 0.0,  -1e-5,  5e-5 }
            };
            double[,] expected = DenseMultiply(a, a);
            PackedSparseMatrix pm = PackedSparseMatrix.FromDense(ToDenseMatrix(a), true);
            pm.Sort(false);

            PackedSparseMatrix sq = pm.Square();
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c)
                    Assert.True(Math.Abs(sq[r, c] - expected[r, c]) <= 1e-18);
            }
        }

        [Fact]
        public void Square_NonSymmetricSmallScale_PreservesNonZeroEntries()
        {
            double[,] a = new double[,] {
                { 5e-5,  3e-5, 0.0  },
                { 1e-5,  4e-5, 2e-5 },
                { 0.0,  -2e-5, 6e-5 }
            };
            double[,] expected = DenseMultiply(a, a);
            PackedSparseMatrix pm = PackedSparseMatrix.FromDense(ToDenseMatrix(a), false);
            pm.Sort(false);

            PackedSparseMatrix sq = pm.Square();
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c)
                    Assert.True(Math.Abs(sq[r, c] - expected[r, c]) <= 1e-18);
            }
        }

        [Fact]
        public void Square_SymmetricWithNaN_PreservesNaN()
        {
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry { r = 0, c = 0, value = double.NaN });
            entries.Add(new matrix_entry { r = 0, c = 1, value = 1.0 });
            entries.Add(new matrix_entry { r = 1, c = 1, value = 2.0 });
            PackedSparseMatrix pm = new PackedSparseMatrix(entries, 2, 2, true);
            pm.Sort(false);

            PackedSparseMatrix sq = pm.Square();
            Assert.True(double.IsNaN(sq[0, 0]));
            Assert.True(double.IsNaN(sq[0, 1]));
            Assert.True(double.IsNaN(sq[1, 0]));
            Assert.Equal(5.0, sq[1, 1], 12);
        }

        [Fact]
        public void Square_NonSymmetricWithNaN_PreservesNaN()
        {
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry { r = 0, c = 0, value = double.NaN });
            entries.Add(new matrix_entry { r = 0, c = 1, value = 1.0 });
            entries.Add(new matrix_entry { r = 1, c = 1, value = 2.0 });
            PackedSparseMatrix pm = new PackedSparseMatrix(entries, 2, 2, false);
            pm.Sort(false);

            PackedSparseMatrix sq = pm.Square();
            Assert.True(double.IsNaN(sq[0, 0]));
            Assert.True(double.IsNaN(sq[0, 1]));
            Assert.Equal(0.0, sq[1, 0], 12);
            Assert.Equal(4.0, sq[1, 1], 12);
        }

        [Fact]
        public void MaxNorm_WithNaNEntry_ReturnsNaN()
        {
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry { r = 0, c = 0, value = double.NaN });
            entries.Add(new matrix_entry { r = 0, c = 1, value = 2.0 });
            entries.Add(new matrix_entry { r = 1, c = 1, value = 1.0 });
            PackedSparseMatrix pm = new PackedSparseMatrix(entries, 2, 2, false);

            Assert.True(double.IsNaN(pm.MaxNorm));
        }

        [Fact]
        public void DotRowColumn_RectangularMatrices_MatchesDenseReference()
        {
            double[,] a = new double[,] {
                { 1.0, 2.0, 3.0 },
                { 4.0, 0.0, -2.0 }
            };
            double[,] b = new double[,] {
                { 5.0,  0.0, 1.0, -1.0 },
                { 0.0,  6.0, 2.0,  3.0 },
                { -3.0, 1.0, 0.0,  4.0 }
            };
            double[,] expected = DenseMultiply(a, b);
            PackedSparseMatrix pa = BuildPacked(a, true);
            PackedSparseMatrix pbt = BuildPacked(DenseTranspose(b), true);

            for (int r = 0; r < 2; ++r) {
                for (int c = 0; c < 4; ++c)
                    Assert.Equal(expected[r, c], pa.DotRowColumn(r, c, pbt), 12);
            }
        }

        [Fact]
        public void DotRowColumn_MismatchedInnerDimensions_Throws()
        {
            double[,] a = new double[,] {
                { 1.0, 2.0 },
                { 3.0, 4.0 },
                { 5.0, 6.0 }
            };
            double[,] bt = new double[,] {
                { 1.0, 2.0, 3.0, 4.0 },
                { 0.0, 1.0, 0.0, 1.0 },
                { 2.0, 0.0, 1.0, 0.0 }
            };
            PackedSparseMatrix pa = BuildPacked(a, true);
            PackedSparseMatrix pbt = BuildPacked(bt, true);

            Assert.ThrowsAny<Exception>(() => pa.DotRowColumn(0, 0, pbt));
        }

        [Fact]
        public void DotRowAllColumns_RectangularWiderB_MatchesDenseReference()
        {
            double[,] a = new double[,] {
                { 1.0, 2.0, 3.0 },
                { 4.0, 0.0, -2.0 }
            };
            double[,] b = new double[,] {
                { 5.0,  0.0, 1.0, -1.0 },
                { 0.0,  6.0, 2.0,  3.0 },
                { -3.0, 1.0, 0.0,  4.0 }
            };
            double[,] expected = DenseMultiply(a, b);
            PackedSparseMatrix pa = BuildPacked(a, true);
            PackedSparseMatrix pbt = BuildPacked(DenseTranspose(b), true);

            double[] sums = new double[] { 99.0, 99.0, 99.0, 99.0 };
            int[] colIndices = new int[4];
            for (int r = 0; r < 2; ++r) {
                pa.DotRowAllColumns(r, sums, colIndices, pbt);
                for (int c = 0; c < 4; ++c)
                    Assert.Equal(expected[r, c], sums[c], 12);
            }
        }

        [Fact]
        public void DotRowAllColumns_RectangularTallerA_MatchesDenseReference()
        {
            double[,] a = new double[,] {
                { 1.0, 0.0, 2.0 },
                { 0.0, 3.0, -1.0 },
                { 4.0, 5.0, 0.0 },
                { -2.0, 1.0, 3.0 }
            };
            double[,] b = new double[,] {
                { 2.0, -1.0 },
                { 1.0,  4.0 },
                { 3.0,  2.0 }
            };
            double[,] expected = DenseMultiply(a, b);
            PackedSparseMatrix pa = BuildPacked(a, true);
            PackedSparseMatrix pbt = BuildPacked(DenseTranspose(b), true);

            double[] sums = new double[2];
            int[] colIndices = new int[2];
            for (int r = 0; r < 4; ++r) {
                pa.DotRowAllColumns(r, sums, colIndices, pbt);
                for (int c = 0; c < 2; ++c)
                    Assert.Equal(expected[r, c], sums[c], 12);
            }
        }

        [Fact]
        public void IndexerSet_OffDiagonalOnSymmetricMatrix_SquareMatchesDenseReference()
        {
            double[,] init = new double[,] {
                { 1.0, 1.0 },
                { 1.0, 1.0 }
            };
            PackedSparseMatrix m = PackedSparseMatrix.FromDense(ToDenseMatrix(init), true);
            m.Sort(false);
            m[0, 1] = 2.0;

            Assert.False(m.IsSymmetric);

            double[,] mutated = new double[,] {
                { 1.0, 2.0 },
                { 1.0, 1.0 }
            };
            double[,] expected = DenseMultiply(mutated, mutated);
            PackedSparseMatrix sq = m.Square();
            for (int r = 0; r < 2; ++r) {
                for (int c = 0; c < 2; ++c)
                    Assert.Equal(expected[r, c], sq[r, c], 12);
            }
        }

        [Fact]
        public void DotRowAllColumns_UnsortedMatrix_ThrowsException()
        {
            DVector<matrix_entry> aEntries = new DVector<matrix_entry>();
            aEntries.Add(new matrix_entry { r = 0, c = 2, value = 5.0 });
            aEntries.Add(new matrix_entry { r = 0, c = 0, value = 3.0 });
            PackedSparseMatrix pa = new PackedSparseMatrix(aEntries, 3, 3, false);

            DVector<matrix_entry> btEntries = new DVector<matrix_entry>();
            btEntries.Add(new matrix_entry { r = 0, c = 0, value = 7.0 });
            btEntries.Add(new matrix_entry { r = 0, c = 2, value = 11.0 });
            PackedSparseMatrix pbt = new PackedSparseMatrix(btEntries, 3, 3, false);
            pbt.Sort(false);

            double[] sums = new double[3];
            int[] colIndices = new int[3];
            Assert.Throws<Exception>(() => pa.DotRowAllColumns(0, sums, colIndices, pbt));
        }
    }
}
