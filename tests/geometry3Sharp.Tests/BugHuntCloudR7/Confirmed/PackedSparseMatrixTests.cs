using g3;
using Xunit;

namespace BugHuntCloudR7
{
    // Red tests of bug hunt wave R7 (issue #3930): solvers/PackedSparseMatrix.cs. Not for master before a fix.
    public class PackedSparseMatrixTests
    {
        static PackedSparseMatrix Matrix(int rows, int cols, bool symmetric, params double[] v)
        {
            var m = new DenseMatrix(rows, cols);
            m.Set(v);
            PackedSparseMatrix p = PackedSparseMatrix.FromDense(m, symmetric);
            p.Sort();
            return p;
        }

        // "Compute dot product of this.row[r] and M.col[c], where the column is stored as MTranspose.row[c]".
        // By hand: [3 4] times the 2 x 2 identity is [3 4]; the product is defined (1 x 2 times 2 x 2).
        [Fact]
        public void DotRowColumn_OneByTwoTimesTwoByTwo()
        {
            PackedSparseMatrix a = Matrix(1, 2, false, 3, 4), mt = Matrix(2, 2, false, 1, 0, 0, 1);
            Assert.Equal(3.0, a.DotRowColumn(0, 0, mt));
            Assert.Equal(4.0, a.DotRowColumn(0, 1, mt));
        }

        // "Compute dot product of this.row[r] with all columns of M, where columns are stored in MTranspose rows."
        // By hand as above: [3 4]. An exception passes too: the test is about a wrong answer without one.
        [Fact]
        public void DotRowAllColumns_OneByTwoTimesTwoByTwo_FillsAllColumns()
        {
            PackedSparseMatrix a = Matrix(1, 2, false, 3, 4), mt = Matrix(2, 2, false, 1, 0, 0, 1);
            double[] sums = { 99, 99 };
            try { a.DotRowAllColumns(0, sums, new int[2], mt); } catch (System.Exception) { return; }
            Assert.Equal(new[] { 3.0, 4.0 }, sums);
        }

        // The same promise. By hand: row 0 of [[2 1][0 5]] times the identity is [2 1]; the entries of the row are given as column 1,
        // then column 0. An exception ("matrices must be sorted!", as DotRowColumn and DotRows throw) passes too.
        [Fact]
        public void DotRowAllColumns_UnsortedRow_IsRightOrRefused()
        {
            var entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry() { r = 0, c = 1, value = 1 });
            entries.Add(new matrix_entry() { r = 0, c = 0, value = 2 });
            entries.Add(new matrix_entry() { r = 1, c = 1, value = 5 });
            var a = new PackedSparseMatrix(entries, 2, 2, false);
            PackedSparseMatrix mt = Matrix(2, 2, false, 1, 0, 0, 1);
            double[] sums = new double[2];
            try { a.DotRowAllColumns(0, sums, new int[2], mt); } catch (System.Exception) { return; }
            Assert.Equal(new[] { 2.0, 1.0 }, sums);
        }

        // Square: "code below computes this*this^T, which is only this*this for symmetric matrices", so the result is this*this.
        // The expected value is the product of the entries that the indexer returns, so a setter that also writes [1,0] passes too.
        [Fact]
        public void Square_AfterOneEntryOfASymmetricMatrixWasSet()
        {
            PackedSparseMatrix m = Matrix(2, 2, true, 1, 2, 2, 1);
            m[0, 1] = 5;
            PackedSparseMatrix sq = m.Square();
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 2; ++j)
                    Assert.Equal(m[i, 0] * m[0, j] + m[i, 1] * m[1, j], sq[i, j]);
        }

        // M * e0 is column 0 of M, whatever a repeated entry is taken to mean: so Multiply, the indexer and the products with a
        // column must agree on M[0,0].
        [Fact]
        public void RepeatedEntry_IndexerMultiplyAndColumnProductAgree()
        {
            var entries = new DVector<matrix_entry>();
            entries.Add(new matrix_entry() { r = 0, c = 0, value = 1 });
            entries.Add(new matrix_entry() { r = 0, c = 0, value = 2 });
            var m = new PackedSparseMatrix(entries, 1, 1, false);
            var column = new double[1];
            m.Multiply(new double[] { 1 }, column);
            Assert.Equal(column[0], m[0, 0]);
            Assert.Equal(column[0], m.DotColumnVector(0, new double[] { 1 }));
        }
    }
}
