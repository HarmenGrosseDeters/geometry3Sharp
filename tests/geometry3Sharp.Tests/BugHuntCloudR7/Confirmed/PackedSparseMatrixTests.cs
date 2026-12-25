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

        // "Compute dot product of this.row[r] with all columns of M, where columns are stored in MTranspose rows."
        // By hand: [3 4] times the 2 x 2 identity is [3 4]. An exception passes too: the test is about a wrong answer without one.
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
    }
}
