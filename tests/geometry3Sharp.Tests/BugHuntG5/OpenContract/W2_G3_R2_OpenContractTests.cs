using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G3_R2_OpenContractTests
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
        public void ConstructorEntries_DuplicateCoordinates_ConsistentAcrossOperations()
        {
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry() { r = 0, c = 1, value = 2.0 });
            entries.Add(new matrix_entry() { r = 0, c = 1, value = 3.0 });
            entries.Add(new matrix_entry() { r = 1, c = 0, value = 4.0 });

            PackedSparseMatrix m = new PackedSparseMatrix(entries, 2, 2, false);
            m.Sort();

            double[] x = new double[] { 0.0, 1.0 };
            double[] rSerial = new double[2];
            double[] rParallel = new double[2];
            m.Multiply(x, rSerial);
            m.Multiply_Parallel(x, rParallel);

            AssertCloseRelative(5.0, rSerial[0]);
            AssertCloseRelative(5.0, rParallel[0]);
            AssertCloseRelative(rSerial[0], m[0, 1]);
            AssertCloseRelative(rSerial[0], m.DotColumnVector(1, new double[] { 1.0, 0.0 }));
            AssertCloseRelative(25.0, m.DotRowSelf(0));
            AssertCloseRelative(5.0, m.MaxNorm);
            AssertCloseRelative(Math.Sqrt(41.0), m.FrobeniusNorm);
        }

        [Fact]
        public void ConstructorEntries_FullSymmetricEntriesWithDefaultFlag_ConsistentAcrossOperations()
        {
            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry() { r = 0, c = 0, value = 1.0 });
            entries.Add(new matrix_entry() { r = 0, c = 1, value = 2.0 });
            entries.Add(new matrix_entry() { r = 1, c = 0, value = 2.0 });
            entries.Add(new matrix_entry() { r = 1, c = 1, value = 3.0 });

            PackedSparseMatrix m = new PackedSparseMatrix(entries, 2, 2);
            m.Sort();

            double[] x = new double[] { 0.0, 1.0 };
            double[] r = new double[2];
            m.Multiply(x, r);

            AssertCloseRelative(m[0, 1], r[0]);
            AssertCloseRelative(m[0, 0] * m[0, 0] + m[0, 1] * m[0, 1], m.DotRowSelf(0));
        }
    }
}
