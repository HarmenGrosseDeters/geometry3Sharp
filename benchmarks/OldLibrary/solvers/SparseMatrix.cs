using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Diagnostics;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Basic sparse-symmetric-matrix class. Stores upper-triangular portion.
    /// Uses Dictionary as sparsifying data structure, which is probably
    /// not a good option. But it is easy.
    /// </summary>
    public class SymmetricSparseMatrix : IMatrix
    {
        Dictionary<Index2i, double> d = new Dictionary<Index2i, double>();
        int N;


        public SymmetricSparseMatrix(int setN = 0) {
            N = setN;
        }

        public SymmetricSparseMatrix(DenseMatrix m)
        {
            if (m.Rows != m.Columns)
                throw new Exception("SymmetricSparseMatrix(DenseMatrix): Matrix is not square!");
            if (m.IsSymmetric() == false)
                throw new Exception("SymmetricSparseMatrix(DenseMatrix): Matrix is not symmetric!");
            N = m.Rows;
            for ( int i = 0; i < N; ++i ) {
                for (int j = i; j < N; ++j)
                    Set(i, j, m[i, j]);
            }
        }


        public SymmetricSparseMatrix(SymmetricSparseMatrix m)
        {
            N = m.N;
            d = new Dictionary<Index2i, double>(m.d);
        }


        public void Set(int r, int c, double value)
        {
            Index2i v = new Index2i(Math.Min(r, c), Math.Max(r, c));
            d[v] = value;
            if (r >= N) N = r+1;
            if (c >= N) N = c+1;
        }


        public int Rows { get { return N; } }
        public int Columns { get { return N; } }
        public Index2i Size { get { return new Index2i(N, N); } }


        public double this[int r, int c]
        {
            get {
                Index2i v = new Index2i(Math.Min(r, c), Math.Max(r, c));
                double value;
                if (d.TryGetValue(v, out value))
                    return value;
                return 0;
            }
            set {
                Set(r, c, value);
            }
        }


        public void Multiply(double[] X, double[] Result)
        {
            Array.Clear(Result, 0, Result.Length);

            foreach ( KeyValuePair<Index2i,double> v in d ) {
                int i = v.Key.a;
                int j = v.Key.b;
                Result[i] += v.Value * X[j];
                if (i != j)
                    Result[j] += v.Value * X[i];
            }
        }



        /// <summary>
        /// Returns this*this, a matrix of the same size (see <see cref="Multiply(SymmetricSparseMatrix, ref SymmetricSparseMatrix, bool)"/>
        /// for the entries it holds).
        /// </summary>
        public SymmetricSparseMatrix Square(bool bParallel = true)
        {
            PackedSparseMatrix M = new PackedSparseMatrix(this);
            M.Sort();
            SymmetricSparseMatrix R = new SymmetricSparseMatrix(N);
            R.set_rows(product_rows(M, M, null, bParallel));
            return R;
        }


        // The entries (r, c >= r) of the product, per row, in the order of their columns. An entry that is 0 within the rounding error of its
        // sum (the terms cancel) is left out; every other entry is kept, however small: a fixed threshold would lose matrices with small
        // entries. (NaN is kept, too.)
        // Each row computes its entries into its own slot and the rows are inserted in order, so the entries of the result have the same order
        // whatever the schedule (Multiply adds the terms of a product in that order: issue 1314, same kind).
        // check(r, c, v), if given, sees every entry with c > r.
        static List<KeyValuePair<Index2i, double>>[] product_rows(PackedSparseMatrix M, PackedSparseMatrix M2, Action<int, int, double> check, bool bParallel)
        {
            int N = M.Rows.Length;
            List<KeyValuePair<Index2i, double>>[] found = new List<KeyValuePair<Index2i, double>>[N];
            Action<int> compute_row = (r1i) => {
                List<KeyValuePair<Index2i, double>> row = new List<KeyValuePair<Index2i, double>>();
                for (int c2i = r1i; c2i < N; c2i++) {
                    double v = M.DotRowColumn(r1i, c2i, M2, out double error);
                    if (check != null && c2i != r1i)
                        check(r1i, c2i, v);
                    if ((v == 0 || (Math.Abs(v) < error && error <= double.MaxValue)) == false)     // (a bound that overflows says nothing)
                        row.Add(new KeyValuePair<Index2i, double>(new Index2i(r1i, c2i), v));
                }
                found[r1i] = row;
            };
            if (bParallel) {
                gParallel.ForEach(Interval1i.Range(N), compute_row);
            } else {
                for (int r1i = 0; r1i < N; r1i++)
                    compute_row(r1i);
            }
            return found;
        }


        // replace all entries (the size becomes the number of rows)
        void set_rows(List<KeyValuePair<Index2i, double>>[] rows)
        {
            d.Clear();
            N = rows.Length;
            foreach (var row in rows) {
                foreach (var e in row)
                    d[e.Key] = e.Value;
            }
        }



        /// <summary>
        /// Returns this*this, as a packed sparse matrix. Computes in parallel.
        /// </summary>
        public PackedSparseMatrix SquarePackedParallel()
        {
            PackedSparseMatrix M = new PackedSparseMatrix(this);
            M.Sort();
            return M.Square();
        }





        public SymmetricSparseMatrix Multiply(SymmetricSparseMatrix M2)
        {
            SymmetricSparseMatrix R = new SymmetricSparseMatrix();
            Multiply(M2, ref R);
            return R;
        }
        /// <summary>
        /// R = this * M2. Every earlier entry of R is replaced, and R gets the size of the factors; R may be one of them.
        /// The product of two symmetric matrices is only symmetric if they commute, otherwise it cannot be stored in a SymmetricSparseMatrix
        /// and an Exception is thrown (R is unchanged then).
        /// An entry whose terms cancel to 0 within the rounding error of their sum is not stored; there is no fixed threshold.
        /// </summary>
        public void Multiply(SymmetricSparseMatrix M2, ref SymmetricSparseMatrix R, bool bParallel = true)
        {
            // packed versions of the factors, for sparse row/column dot products
            if (M2.Rows != N)
                throw new Exception("SymmetricSparseMatrix.Multiply: matrices have incompatible dimensions");
            PackedSparseMatrix A = new PackedSparseMatrix(this);
            A.Sort();
            PackedSparseMatrix B = new PackedSparseMatrix(M2, true);
            B.Sort();

            // (r,c) and (c,r) entries of the product must agree, as only one of them is stored. The tolerance is relative to the rows of the
            // factors where these are small (up to 1 it was absolute, and small matrices passed that do not commute)
            double[] sumA = A.AbsRowSums(), sumB = B.AbsRowSums();
            double subnormal = N * double.Epsilon;       // the rounding of up to N products in the subnormal range, on both sides
            bool is_symmetric = true;
            Action<int, int, double> check = (r, c, v) => {
                double vT = A.DotRowColumn(c, r, B);
                double scale = Math.Max(1, Math.Max(Math.Abs(v), Math.Abs(vT)));
                double rows = Math.Max(sumA[r] * sumB[c], sumA[c] * sumB[r]);
                if (rows < scale)
                    scale = rows;
                if ((Math.Abs(v - vT) <= MathUtil.ZeroTolerance * scale + subnormal) == false)
                    is_symmetric = false;
            };

            var rowsR = product_rows(A, B, check, bParallel);
            if (is_symmetric == false)
                throw new Exception("SymmetricSparseMatrix.Multiply: product of non-commuting matrices is not symmetric");
            if (R == null)
                R = new SymmetricSparseMatrix();
            R.set_rows(rowsR);
        }


        /// <summary> the stored entries (r, c >= r): also a 0 that was set </summary>
        public IEnumerable<KeyValuePair<Index2i,double>> NonZeros()
        {
            return d;
        }
        public IEnumerable<Index2i> NonZeroIndices()
        {
            return d.Keys;
        }


        /// <summary> true if the matrices have the same size and no entry differs by more than eps (an entry that is not stored is 0; a NaN is not noticed) </summary>
        public bool EpsilonEqual(SymmetricSparseMatrix B, double eps = MathUtil.Epsilon)
        {
            if (B.N != N)
                return false;
            foreach ( var val in d ) {
                if (Math.Abs(B[val.Key.a, val.Key.b] - val.Value) > eps)
                    return false;
            }
            foreach ( var val in B.d) {
                if (Math.Abs(this[val.Key.a, val.Key.b] - val.Value) > eps)
                    return false;
            }
            return true;
        }



        struct mval
        {
            public int k;
            public double v;
        }
        void get_row_nonzeros(int r, List<mval> buf)
        {
            // TODO: optimize this - exploit symmetry, etc
            int N = Rows;
            for ( int i = 0; i < N; ++i ) {
                double d = this[r, i];
                if (d != 0) {
                    buf.Add(new mval() { k = i, v = d });
                }
            }
        }


    }






    public class DiagonalMatrix
    {
        public double[] D;

        public DiagonalMatrix(int N)
        {
            D = new double[N];
        }

        public void Clear()
        {
            Array.Clear(D, 0, D.Length);
        }

        public void Set(int r, int c, double value)
        {
            if (r == c)
                D[r] = value;
            else
                throw new Exception("DiagonalMatrix.Set: tried to set off-diagonal entry!");
        }


        public int Rows { get { return D.Length; } }
        public int Columns { get { return D.Length; } }
        public Index2i Size { get { return new Index2i(D.Length, D.Length); } }


        public double this[int r, int c]
        {
            get {
                return (r == c) ? D[r] : 0;
            }
            set {
                Set(r, c, value);
            }
        }


        public void Multiply(double[] X, double[] Result)
        {
            //Array.Clear(Result, 0, Result.Length);
            for (int i = 0; i < X.Length; ++i)
                //Result[i] += d[i] * X[i];
                Result[i] = D[i] * X[i];
        }
    }

}
