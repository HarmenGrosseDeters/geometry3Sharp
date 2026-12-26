using System;

namespace g3
{
    /// <summary>
    /// Direct solve of the systems (A + W) x = b of <see cref="LaplacianMeshSmoother"/>, <see cref="LaplacianMeshDeformer"/> and
    /// <see cref="LaplacianCurveDeformer"/> (A = L^T L or L, W = the diagonal of the constraint weights), for the ones on which
    /// conjugate gradients do not converge or need many steps. The condition number of L^T L grows with the fourth power of the number of vertices across the
    /// mesh, so CG needs about as many steps as there are vertices; the sparse Cholesky factor of a surface has O(n log n) entries.
    /// An instance holds the factor of one matrix with its weights, for any number of right-hand sides.
    /// </summary>
    internal class LaplacianDirectSolve
    {
        // (1 GB; about a million vertices)
        const long MaxFactorValues = 1L << 27;

        // the step of refinement is about the error of the first solution; a larger one means that the matrix is too close to a singular one
        // for double (eg a curve of 100,000 points held at three of them), and its rounded entries alone move the result by as much
        const double MaxRelativeError = 1e-4;

        readonly PackedSparseMatrix A;
        readonly double[] weights, diagonal;
        readonly SparseCholesky chol;

        LaplacianDirectSolve(PackedSparseMatrix A, double[] weights, double[] diagonal, SparseCholesky chol)
        {
            this.A = A;
            this.weights = weights;
            this.diagonal = diagonal;
            this.chol = chol;
        }

        /// <summary> number of values of the factor </summary>
        public long FactorValues { get { return chol.FactorValueCount; } }


        /// <summary> null if a connected part has no weight, the matrix is not positive definite, or its factor is too large </summary>
        public static LaplacianDirectSolve Factorize(PackedSparseMatrix A, double[] weights)
        {
            int n = weights.Length;
            if (every_part_has_a_weight(A, weights) == false)
                return null;
            weights = (double[])weights.Clone();
            var chol = new SparseCholesky(n) { MaxFactorValues = MaxFactorValues };
            double[] diagonal = new double[n];
            for (int i = 0; i < n; ++i) {
                double d = weights[i];
                foreach (PackedSparseMatrix.nonzero e in A.Rows[i]) {
                    if (e.j == i)
                        d += e.d;
                    else if (e.j < i)
                        chol.Add(i, e.j, e.d);
                }
                diagonal[i] = d;
                chol.Add(i, i, (d == 0) ? 1 : d);
            }
            return chol.Factorize() ? new LaplacianDirectSolve(A, weights, diagonal, chol) : null;
        }


        /// <summary> the factor belongs to these weights </summary>
        public bool HasWeights(double[] w)
        {
            for (int i = 0; i < weights.Length; ++i)
                if (weights[i] != w[i])
                    return false;
            return true;
        }


        /// <summary> <see cref="Factorize"/> and <see cref="Solve(double[][], double[][])"/> </summary>
        public static bool Solve(PackedSparseMatrix A, double[] weights, double[][] B, double[][] X)
        {
            if (all_finite(B, X) == false)
                return false;
            LaplacianDirectSolve direct = Factorize(A, weights);
            return direct != null && direct.Solve(B, X);
        }


        static bool all_finite(double[][] B, double[][] X)
        {
            for (int k = 0; k < B.Length; ++k)
                if (MathUtil.IsFinite(BufferUtil.Dot(B[k], B[k])) == false || MathUtil.IsFinite(BufferUtil.Dot(X[k], X[k])) == false)
                    return false;
            return true;
        }


        /// <summary>
        /// Solve for each right-hand side B[k] into X[k], as <see cref="Solve(double[], double[])"/>. If one is refused no X[k] is changed.
        /// </summary>
        public bool Solve(double[][] B, double[][] X)
        {
            if (all_finite(B, X) == false)
                return false;
            double[][] solution = new double[B.Length][];
            for (int k = 0; k < B.Length; ++k) {
                solution[k] = solve(B[k], X[k]);
                if (solution[k] == null)
                    return false;
            }
            for (int k = 0; k < B.Length; ++k)
                Array.Copy(solution[k], X[k], weights.Length);
            return true;
        }

        /// <summary>
        /// Solve for one right-hand side. A vertex without edges and without a weight keeps its value in x. False (x is then not changed)
        /// if the input is not finite, the matrix is too close to a singular one for this right-hand side, or the result does not pass the
        /// stop test of SparseSymmetricCG.SolvePreconditioned() with its true residual.
        /// </summary>
        public bool Solve(double[] b, double[] x)
        {
            return Solve(new[] { b }, new[] { x });
        }


        // null: refused
        double[] solve(double[] b, double[] start)
        {
            int n = weights.Length;
            double[] x = new double[n], r = new double[n], dx = new double[n];
            for (int i = 0; i < n; ++i)
                r[i] = (diagonal[i] == 0) ? start[i] : b[i];
            chol.Solve(r, x);
            // (one step of refinement)
            residual(A, weights, b, x, r);
            chol.Solve(r, dx);
            double size = 0, change = 0;
            for (int i = 0; i < n; ++i) {
                size = Math.Max(size, Math.Abs(x[i]));
                change = Math.Max(change, Math.Abs(dx[i]));
                x[i] += dx[i];
            }
            if (!(change <= MaxRelativeError * size))
                return null;
            residual(A, weights, b, x, r);
            double zz = 0;
            for (int i = 0; i < n; ++i) {
                double z = (diagonal[i] == 0) ? 0 : r[i] / diagonal[i];
                zz += z * z;
            }
            double tol2 = MathUtil.ZeroTolerance * MathUtil.ZeroTolerance;
            if (!(BufferUtil.Dot(r, r) <= tol2 * BufferUtil.Dot(b, b) && zz <= tol2 * BufferUtil.Dot(x, x)))
                return null;
            return x;
        }


        // r = b - (A + W) x
        static void residual(PackedSparseMatrix A, double[] weights, double[] b, double[] x, double[] r)
        {
            gParallel.BlockStartEnd(0, b.Length - 1, (first, last) => {
                for (int i = first; i <= last; ++i) {
                    double sum = b[i] - weights[i] * x[i];
                    foreach (PackedSparseMatrix.nonzero e in A.Rows[i])
                        sum -= e.d * x[e.j];
                    r[i] = sum;
                }
            });
        }


        // (a connected part without a weight can move freely: its matrix is singular, which the factorization does not reliably see)
        static bool every_part_has_a_weight(PackedSparseMatrix A, double[] weights)
        {
            int n = weights.Length;
            bool[] reached = new bool[n];
            int[] stack = new int[n];
            int count = 0;
            for (int i = 0; i < n; ++i) {
                if (weights[i] != 0) {
                    reached[i] = true;
                    stack[count++] = i;
                }
            }
            while (count > 0) {
                int i = stack[--count];
                foreach (PackedSparseMatrix.nonzero e in A.Rows[i]) {
                    if (reached[e.j] == false) {
                        reached[e.j] = true;
                        stack[count++] = e.j;
                    }
                }
            }
            for (int i = 0; i < n; ++i) {
                if (reached[i])
                    continue;
                foreach (PackedSparseMatrix.nonzero e in A.Rows[i])
                    if (e.d != 0)
                        return false;
            }
            return true;
        }
    }
}
