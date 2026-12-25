using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G3_R1_OpenContractTests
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
        public void Constructor_DuplicateEntries_ConsistentAcrossIndexerAndOperations()
        {
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry { r = 0, c = 0, value = 1.0 });
            entries.Add(new matrix_entry { r = 0, c = 1, value = 2.0 });
            entries.Add(new matrix_entry { r = 0, c = 1, value = 3.0 });
            entries.Add(new matrix_entry { r = 1, c = 1, value = 4.0 });
            PackedSparseMatrix m = new PackedSparseMatrix(entries, 2, 2, false);
            m.Sort(false);

            double[,] expected = new double[,] {
                { 1.0, 5.0 },
                { 0.0, 4.0 }
            };
            PackedSparseMatrix mt = BuildPacked(DenseTranspose(expected), true);

            Assert.Equal(5.0, m[0, 1], 12);
            Assert.Equal(5.0, m.DotColumnVector(1, new double[] { 1.0, 0.0 }), 12);
            Assert.Equal(26.0, m.DotRowSelf(0), 12);
            Assert.Equal(Math.Sqrt(42.0), m.FrobeniusNorm, 12);
            Assert.Equal(5.0, m.MaxNorm, 12);
            Assert.Equal(25.0, m.DotRowColumn(0, 1, mt), 12);
        }
    }
}
