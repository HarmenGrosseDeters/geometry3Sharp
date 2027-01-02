using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace g3
{
    public struct matrix_entry
    {
        public int r;
        public int c;
        public double value;
    }



    /// <summary>
    /// This is a sparse matrix where each row is an array of (column,value) pairs
    /// This is more efficient for Matrix*Vector multiply.
    /// </summary>
    public class PackedSparseMatrix
    {
        public struct nonzero
        {
            public int j;
            public double d;
        }
        public nonzero[][] Rows;

        public int Columns = 0;
        public bool Sorted = false;
        public int NumNonZeros = 0;

        public enum StorageModes
        {
            Full
        }
        public StorageModes StorageMode = StorageModes.Full;

        // [TODO] this should be enum w/ 3 states (yes, no, unknown)
        public bool IsSymmetric = false;


        public PackedSparseMatrix(PackedSparseMatrix copy)
        {
            int N = copy.Rows.Length;
            Rows = new nonzero[N][];
            for ( int r = 0; r < N; ++r ) {
                Rows[r] = new nonzero[copy.Rows[r].Length];
                Array.Copy(copy.Rows[r], Rows[r], Rows[r].Length);
            }
            Columns = copy.Columns;
            Sorted = copy.Sorted;
            NumNonZeros = copy.NumNonZeros;
            StorageMode = copy.StorageMode;
            IsSymmetric = copy.IsSymmetric;
        }


        public PackedSparseMatrix(SymmetricSparseMatrix m, bool bTranspose = false)
        {
            int numRows = (bTranspose) ? m.Columns : m.Rows;
            Columns = (bTranspose) ? m.Columns : m.Rows;

            Rows = new nonzero[numRows][];

            int[] counts = new int[numRows];
            foreach ( Index2i ij in m.NonZeroIndices() ) {
                counts[ij.a]++;
                if ( ij.a != ij.b )
                    counts[ij.b]++;
            }

            NumNonZeros = 0;
            for (int k = 0; k < numRows; ++k) {
                Rows[k] = new nonzero[counts[k]];
                NumNonZeros += counts[k];
            }


            int[] accum = new int[numRows];
            foreach ( KeyValuePair<Index2i,double> ijv in m.NonZeros() ) {
                int i = ijv.Key.a, j = ijv.Key.b;
                if ( bTranspose ) {
                    int tmp = i; i = j; j = tmp;
                }

                int k = accum[i]++;
                Rows[i][k].j = j; Rows[i][k].d = ijv.Value;

                if ( i != j ) {
                    k = accum[j]++;
                    Rows[j][k].j = i; Rows[j][k].d = ijv.Value;
                }
            }

            //for (int k = 0; k < numRows; ++k)
            //    Debug.Assert(accum[k] == counts[k]);

            Sorted = false;
            IsSymmetric = true;
            StorageMode = StorageModes.Full;
        }




        public PackedSparseMatrix(DVector<matrix_entry> entries, int numRows, int numCols, bool bSymmetric = true)
        {
            Columns = numCols;
            Rows = new nonzero[numRows][];

            int N = entries.size;
            int[] counts = new int[numRows];
            for ( int i = 0; i < N; ++i ) { 
                counts[entries[i].r]++;
                if (bSymmetric && entries[i].r != entries[i].c)
                    counts[entries[i].c]++;
            }

            NumNonZeros = 0;
            for (int k = 0; k < numRows; ++k) {
                Rows[k] = new nonzero[counts[k]];
                NumNonZeros += counts[k];
            }

            int[] accum = new int[numRows];
            for ( int i = 0; i < N; ++i ) {
                matrix_entry e = entries[i];
                int k = accum[e.r]++;
                Rows[e.r][k].j = e.c;
                Rows[e.r][k].d = e.value;

                if (bSymmetric && e.c != e.r ) {
                    k = accum[e.c]++;
                    Rows[e.c][k].j = e.r;
                    Rows[e.c][k].d = e.value;
                }
            }

            //for (int k = 0; k < numRows; ++k)
            //    Debug.Assert(accum[k] == counts[k]);

            Sorted = false;
            IsSymmetric = bSymmetric;
            StorageMode = StorageModes.Full;
        }



        public static PackedSparseMatrix FromDense(DenseMatrix m, bool bSymmetric)
        {
            DVector<matrix_entry> nonzeros = new DVector<matrix_entry>();
            for ( int r = 0; r < m.Rows; ++r) {
                int nStop = (bSymmetric) ? r + 1 : m.Columns;
                for ( int c = 0; c < nStop; ++c ) {
                    if ( m[r,c] != 0 ) 
                        nonzeros.Add(new matrix_entry() { r = r, c = c, value = m[r, c] });
                }
            }
            return new PackedSparseMatrix(nonzeros, m.Rows, m.Columns, bSymmetric);
        }





        public double this[int r, int c] {
            get {
                nonzero[] row = Rows[r];
                int n = row.Length;
                for (int k = 0; k < n; ++k) {
                    if (row[k].j == c)
                        return row[k].d;
                }
                return 0;
            }
            set {
                nonzero[] row = Rows[r];
                int n = row.Length;
                for (int k = 0; k < n; ++k) {
                    if (row[k].j == c) {
                        row[k].d = value;
                        // Square() uses this*this^T for a symmetric matrix
                        if (IsSymmetric && r != c && this[c, r] != value)
                            IsSymmetric = false;
                        return;
                    }
                }
                throw new Exception("PackedSparseMatrix[r,c]: value at index " + r.ToString() + "," + c.ToString() + " does not exist!");
            }
        }


        /// <summary>
        /// sort each row
        /// </summary>
        public void Sort(bool bParallel = true) {
            if (bParallel) {
                gParallel.BlockStartEnd(0, Rows.Length - 1, (a, b) => {
                    for (int i = a; i <= b; i++) {
                        Array.Sort(Rows[i], (x, y) => { return x.j.CompareTo(y.j); });
                    }
                });
            } else {
                for (int i = 0; i < Rows.Length; ++i)
                    Array.Sort(Rows[i], (x, y) => { return x.j.CompareTo(y.j); });
            }
            Sorted = true;
        }



        /// <summary>
        /// For row r, find interval that nonzeros lie in
        /// </summary>
        public Interval1i NonZerosRange(int r)
        {
            nonzero[] Row = Rows[r];
            if (Row.Length == 0)
                return Interval1i.Empty;
            if (Sorted == false) {
                Interval1i range = Interval1i.Empty;
                for (int i = 0; i < Row.Length; ++i)
                    range.Contain(Row[i].j);
                return range;
            } else {
                return new Interval1i(Row[0].j, Row[Row.Length - 1].j);
            }
        }


        public IEnumerable<Vector2i> NonZeroIndicesByRow(bool bWantSorted = true)
        {
            if (bWantSorted && Sorted == false)
                throw new Exception("PackedSparseMatrix.NonZeroIndicesByRow: sorting requested but not available");
            int N = Rows.Length;
            for ( int r = 0; r < N; ++r ) {
                nonzero[] Row = Rows[r];
                for (int i = 0; i < Row.Length; ++i)
                    yield return new Vector2i(r, Row[i].j);
            }
        }



        public IEnumerable<Vector2i> NonZeroIndicesForRow(int r, bool bWantSorted = true)
        {
            if (bWantSorted && Sorted == false)
                throw new Exception("PackedSparseMatrix.NonZeroIndicesByRow: sorting requested but not available");
            nonzero[] Row = Rows[r];
            for (int i = 0; i < Row.Length; ++i)
                yield return new Vector2i(r, Row[i].j);
        }



        public void Multiply(double[] X, double[] Result)
        {
            Array.Clear(Result, 0, Result.Length);

            for ( int i = 0; i < Rows.Length; ++i ) {
                int n = Rows[i].Length;
                for ( int k = 0; k < n; ++k ) {
                    int j = Rows[i][k].j;
                    Result[i] += Rows[i][k].d * X[j];
                }
            }
        }


        public void Multiply_Parallel(double[] X, double[] Result)
        {
            gParallel.BlockStartEnd(0, Rows.Length - 1, (i_start, i_end) => {
                for (int i = i_start; i <= i_end; ++i) {
                    Result[i] = 0;
                    nonzero[] row = Rows[i];
                    int n = row.Length;
                    for (int k = 0; k < n; ++k) {
                        Result[i] += row[k].d * X[row[k].j];
                    }
                }
            });
        }


        /// <summary>
        /// Hardcoded variant for 3 RHS vectors, much faster
        /// </summary>
        public void Multiply_Parallel_3(double[][] X, double[][] Result)
        {
            int j = X.Length;
            gParallel.BlockStartEnd(0, Rows.Length - 1, (i_start, i_end) => {
                for (int i = i_start; i <= i_end; ++i) {
                    Result[0][i] = Result[1][i] = Result[2][i] = 0;
                    nonzero[] row = Rows[i];
                    int n = row.Length;
                    for (int k = 0; k < n; ++k) {
                        int rowkj = row[k].j;
                        double d = row[k].d;
                        Result[0][i] += d * X[0][rowkj];
                        Result[1][i] += d * X[1][rowkj];
                        Result[2][i] += d * X[2][rowkj];
                    }
                }
            });
        }


        /// <summary>
        /// Compute dot product of this.row[r] and M.col[c], where the
        /// column is stored as MTranspose.row[c]
        /// </summary>
        public double DotRowColumn(int r, int c, PackedSparseMatrix MTranspose)
        {
            if (Sorted == false || MTranspose.Sorted == false)
                throw new Exception("PackedSparseMatrix.DotRowColumn: matrices must be sorted!");
            if (Columns != MTranspose.Columns)
                throw new Exception("PackedSparseMatrix.DotRowColumn: the inner sizes of the matrices differ!");

            Debug.Assert(Sorted && MTranspose.Sorted);

            int ri = 0;
            int ci = 0;
            nonzero[] Row = Rows[r];
            nonzero[] Col = MTranspose.Rows[c];
            int NR = Row.Length;
            int NC = Col.Length;
            if (NR == 0 || NC == 0)
                return 0;
            int last_col_j = Col[NC-1].j;
            int last_row_j = Row[NR-1].j;

            double sum = 0;
            while (ri < NR && ci < NC) {
                // early out if we passed last nonzero in other array
                if (Row[ri].j > last_col_j || Col[ci].j > last_row_j)
                    break;
                if (Row[ri].j == Col[ci].j) {
                    sum += Row[ri].d * Col[ci].d;
                    ri++;
                    ci++;
                } else if (Row[ri].j < Col[ci].j) {
                    ri++;
                } else {
                    ci++;
                }
            }

            return sum;
        }


        // DotRowColumn, with a bound of its rounding error: 2 n u times the sum of the sizes of its n terms (the bound of a sum of products is
        // n u / (1 - n u) times that, u = 2^-53). 0 for a single term, whose product is never taken for 0, and for a sum of 0.
        internal double DotRowColumn(int r, int c, PackedSparseMatrix MTranspose, out double error)
        {
            double sum = DotRowColumn(r, c, MTranspose);
            error = 0;
            if (sum == 0)               // (nearly every pair of a sparse matrix: the second walk is for the others)
                return sum;
            nonzero[] Row = Rows[r], Col = MTranspose.Rows[c];
            double abs = 0;
            int n = 0;
            for (int ri = 0, ci = 0; ri < Row.Length && ci < Col.Length; ) {
                if (Row[ri].j == Col[ci].j) {
                    abs += Math.Abs(Row[ri++].d * Col[ci++].d);
                    n++;
                } else if (Row[ri].j < Col[ci].j) {
                    ri++;
                } else {
                    ci++;
                }
            }
            if (n > 1)
                error = n * MathUtil.Epsilon * abs;
            return sum;
        }


        // sum of the sizes of the entries, per row
        internal double[] AbsRowSums()
        {
            double[] sums = new double[Rows.Length];
            for (int r = 0; r < Rows.Length; ++r) {
                foreach (nonzero nz in Rows[r])
                    sums[r] += Math.Abs(nz.d);
            }
            return sums;
        }

        // Entries of Square() up to this size are not stored: 1e-8, or less where the rows that the entry comes from are small, so
        // that a matrix with small entries is not lost
        static double drop_size(double rowSum, double columnSum)
        {
            double scale = rowSum * columnSum;
            return (scale < 1) ? MathUtil.ZeroTolerance * scale : MathUtil.ZeroTolerance;
        }


        /// <summary>
        /// Dot product of this.row[r] with itself
        /// </summary>
        public double DotRowSelf(int r)
        {
            nonzero[] Row = Rows[r];
            double sum = 0;
            for (int ri = 0; ri < Row.Length; ri++)
                sum += Row[ri].d * Row[ri].d;
            return sum;
        }



        /// <summary>
        /// Compute dot product of this.row[r] with all columns of M,
        /// where columns are stored in MTranspose rows.
        /// In theory more efficient than doing DotRowColumn(r,c) for each c, 
        /// however so far the difference is negligible...perhaps because
        /// there are quite a few more branches in the inner loop.
        /// sums and col_indices need an entry for every row of MTranspose. The entries of the rows must be in the order of their
        /// columns, else an Exception is thrown. A matrix not marked Sorted is checked on every call; Sort() avoids that.
        /// </summary>
        public void DotRowAllColumns(int r, double[] sums, int[] col_indices, PackedSparseMatrix MTranspose)
        {
            if (Columns != MTranspose.Columns)
                throw new Exception("PackedSparseMatrix.DotRowAllColumns: the inner sizes of the matrices differ!");

            int N = MTranspose.Rows.Length;
            int a = 0;
            nonzero[] Row = Rows[r];
            int NA = Row.Length;

            // (rows that are in order without Sort() are right, so they are not refused)
            bool in_order = Sorted || is_in_order(Row);
            if (MTranspose.Sorted == false) {
                for (int ci = 0; in_order && ci < N; ++ci)
                    in_order = is_in_order(MTranspose.Rows[ci]);
            }
            if (in_order == false)
                throw new Exception("PackedSparseMatrix.DotRowAllColumns: matrices must be sorted!");

            Array.Clear(sums, 0,  N);
            Array.Clear(col_indices, 0, N);

            while ( a < NA ) {
                int aj = Row[a].j;
                for ( int ci = 0; ci < N; ++ci ) {
                    nonzero[] Col = MTranspose.Rows[ci];

                    int b = col_indices[ci];
                    if (b >= Col.Length)
                        continue;

                    while (b < Col.Length && Col[b].j < aj ) 
                        b++;

                    if (b < Col.Length && aj == Col[b].j) {
                        sums[ci] += Row[a].d * Col[b].d;
                        b++;
                    }
                    col_indices[ci] = b;
                }
                a++;
            }

        }


        static bool is_in_order(nonzero[] row)
        {
            for (int k = 1; k < row.Length; ++k) {
                if (row[k].j < row[k - 1].j)
                    return false;
            }
            return true;
        }




        /// <summary>
        /// Compute dot product of this.row[r1] and this.row[r2], up to N elements
        /// </summary>
        public double DotRows(int r1, int r2, int MaxCol = int.MaxValue)
        {
            if (Sorted == false)
                throw new Exception("PackedSparseMatrix.DotRows: matrices must be sorted!");
            Debug.Assert(Sorted);

            MaxCol = Math.Min(MaxCol, Columns);

            int r1i = 0;
            int r2i = 0;
            nonzero[] Row1 = Rows[r1];
            nonzero[] Row2 = Rows[r2];
            int N1 = Row1.Length;
            int N2 = Row2.Length;
            //int last_col_1 = Col[MaxCol - 1].j;
            //int last_col_2 = Row[NR - 1].j;

            double sum = 0;
            while (r1i < N1 && r2i < N2) {
                if (Row1[r1i].j > MaxCol || Row2[r2i].j > MaxCol)
                    break;
                // early out if we passed last nonzero in other array
                //if (Row[ri].j > last_col_j || Col[ci].j > last_row_j)
                //    break;
                if (Row1[r1i].j == Row2[r2i].j) {
                    sum += Row1[r1i].d * Row2[r2i].d;
                    r1i++;
                    r2i++;
                } else if (Row1[r1i].j < Row2[r2i].j) {
                    r1i++;
                } else {
                    r2i++;
                }
            }

            return sum;
        }






        /// <summary>
        /// Compute dot product of this.row[r] and vec, up to N elements
        /// </summary>
        public double DotRowVector(int r, double[] vec, int MaxCol = int.MaxValue)
        {
            if (Sorted == false && MaxCol < int.MaxValue)
                throw new Exception("PackedSparseMatrix.DotRows: matrices must be sorted if MaxCol is specified!");

            MaxCol = Math.Min(MaxCol, Columns);

            nonzero[] Row = Rows[r];

            double sum = 0;
            for ( int ri = 0; ri < Row.Length; ++ri ) { 
                if (Row[ri].j > MaxCol)
                    break;
                sum += Row[ri].d * vec[Row[ri].j];
            }

            return sum;
        }




        /// <summary>
        /// Compute dot product of this.row[r1] and this.row[r2], up to N elements
        /// </summary>
        public double DotColumnVector(int c, double[] vec, int start_row = 0, int end_row = int.MaxValue)
        {
            int Nr = Rows.Length;
            end_row = Math.Min(end_row, Nr - 1);

            double sum = 0;
            if (Sorted) {
                for (int ri = start_row; ri <= end_row; ri++) {
                    nonzero[] row = Rows[ri];
                    for (int k = 0; k < row.Length; ++k) {
                        if (row[k].j == c) {
                            sum += row[k].d * vec[ri];
                            break;
                        } else if (row[k].j > c) {
                            break;
                        }
                    }
                }
            } else {
                for (int ri = start_row; ri <= end_row; ri++) {
                    nonzero[] row = Rows[ri];
                    for (int k = 0; k < row.Length; ++k) {
                        if (row[k].j == c) {
                            sum += row[k].d * vec[ri];
                            break;
                        }
                    }
                }
            }

            return sum;
        }






        /// <summary>
        /// Returns this*this. Entries that are (nearly) 0 are not stored: up to 1e-8, times the product of the absolute sums of the row and
        /// the column that the entry comes from if that product is below 1.
        /// </summary>
        public PackedSparseMatrix Square()
        {
            if (Rows.Length != Columns)
                throw new Exception("PackedSparseMatrix.Square: matrix is not square!");
            int N = Columns;

            // code below computes this*this^T, which is only this*this for symmetric matrices
            if (IsSymmetric == false)
                return square_nonsymmetric();

            // Each row computes its own entries, in the order of their columns, into its own slot; the rows are then
            // appended in order. So the entries, and with them the order of the nonzeros in the rows of the result (the
            // order in which Multiply adds the terms of a product), do not depend on the schedule of the loop or on the
            // enumeration order of a hash set. (They were appended to one list under a lock, in the order the blocks
            // finished: issue 1314.)
            matrix_entry[][] row_entries = new matrix_entry[N][];
            double[] sums = AbsRowSums();

            gParallel.BlockStartEnd(0, N - 1, (r_start, r_end) => {
                HashSet<int> nbrs = new HashSet<int>();
                List<int> columns = new List<int>();
                List<matrix_entry> found = new List<matrix_entry>();
                for (int r1i = r_start; r1i <= r_end; r1i++) {

                    // determine which entries of squared matrix might be nonzeros
                    nbrs.Clear();
                    nbrs.Add(r1i);
                    PackedSparseMatrix.nonzero[] row = Rows[r1i];
                    for (int k = 0; k < row.Length; ++k) {
                        if (row[k].j > r1i)
                            nbrs.Add(row[k].j);
                        PackedSparseMatrix.nonzero[] row2 = Rows[row[k].j];
                        for (int j = 0; j < row2.Length; ++j) {
                            if (row2[j].j > r1i)     // only compute lower-triangular entries
                                nbrs.Add(row2[j].j);
                        }
                    }
                    columns.Clear();
                    columns.AddRange(nbrs);
                    columns.Sort();

                    // compute them!
                    found.Clear();
                    foreach (int c2i in columns) {
                        double v = DotRowColumn(r1i, c2i, this);
                        if ((Math.Abs(v) <= drop_size(sums[r1i], sums[c2i])) == false)      // (NaN is kept)
                            found.Add(new matrix_entry() { r = r1i, c = c2i, value = v });
                    }
                    row_entries[r1i] = found.ToArray();
                }
            });

            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            for (int r1i = 0; r1i < N; r1i++) {
                foreach (matrix_entry e in row_entries[r1i])
                    entries.Add(e);
            }

            PackedSparseMatrix R = new PackedSparseMatrix(entries, N, N, true);
            return R;
        }


        // this*this for non-symmetric matrices, columns of second factor are rows of transpose
        PackedSparseMatrix square_nonsymmetric()
        {
            int N = Columns;

            DVector<matrix_entry> transpose_entries = new DVector<matrix_entry>();
            for (int r = 0; r < N; ++r) {
                foreach (nonzero nz in Rows[r])
                    transpose_entries.Add(new matrix_entry() { r = nz.j, c = r, value = nz.d });
            }
            PackedSparseMatrix MT = new PackedSparseMatrix(transpose_entries, N, N, false);
            MT.Sort();
            double[] rowSums = AbsRowSums(), columnSums = MT.AbsRowSums();

            DVector<matrix_entry> entries = new DVector<matrix_entry>();
            HashSet<int> nbrs = new HashSet<int>();
            for (int r1i = 0; r1i < N; r1i++) {
                // entry (r1i,c) can only be nonzero if c is a nonzero of a row k that is a nonzero of row r1i
                nbrs.Clear();
                foreach (nonzero nz in Rows[r1i]) {
                    foreach (nonzero nz2 in Rows[nz.j])
                        nbrs.Add(nz2.j);
                }
                foreach (int c2i in nbrs) {
                    double v = DotRowColumn(r1i, c2i, MT);
                    if ((Math.Abs(v) <= drop_size(rowSums[r1i], columnSums[c2i])) == false)
                        entries.Add(new matrix_entry() { r = r1i, c = c2i, value = v });
                }
            }

            return new PackedSparseMatrix(entries, N, N, false);
        }





        public double FrobeniusNorm {
            get {
                double sum = 0;
                for (int i = 0; i < Rows.Length; ++i) {
                    nonzero[] row = Rows[i];
                    for (int j = 0; j < row.Length; ++j)
                        sum += row[j].d * row[j].d;
                }
                return Math.Sqrt(sum);
            }
        }


        public double MaxNorm {
            get {
                double max = 0;
                for (int i = 0; i < Rows.Length; ++i) {
                    nonzero[] row = Rows[i];
                    for (int j = 0; j < row.Length; ++j) {
                        if (Math.Abs(row[j].d) > max)
                            max = Math.Abs(row[j].d);
                    }
                }
                return max;
            }
        }


        public double Trace {
            get {
                double sum = 0;
                for (int i = 0; i < Rows.Length; ++i) {
                    nonzero[] row = Rows[i];
                    for (int j = 0; j < row.Length; ++j) {
                        if (row[j].j == i)
                            sum += row[j].d;
                    }
                }
                return sum;
            }
        }




        public string MatrixInfo(bool bExtended = false) {
            string s = string.Format("Rows {0}  Cols {1}   NonZeros {2}  Sorted {3}", Rows.Length, Columns, NumNonZeros, Sorted);
            if ( bExtended ) {
                double sum = 0; 
                foreach ( var row in Rows ) {
                    foreach (var val in row)
                        sum += val.d;
                }
                s = s + string.Format("  Sum {0}  Frobenius {1}  Max {2}  Trace {3}", sum, FrobeniusNorm, MaxNorm, Trace);
            }
            return s;
        }


    }
}
