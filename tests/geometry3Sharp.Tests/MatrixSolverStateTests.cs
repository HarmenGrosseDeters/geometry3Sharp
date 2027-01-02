using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Dense, sparse and packed matrices, the eigen solver after a failed solve, integer vectors (#3898, package 13) </summary>
    public class MatrixSolverStateTests
    {
        static DenseMatrix Dense(int rows, int columns, Func<int, int, double> value)
        {
            var m = new DenseMatrix(rows, columns);
            for (int r = 0; r < rows; ++r)
                for (int c = 0; c < columns; ++c)
                    m[r, c] = value(r, c);
            return m;
        }

        static SymmetricSparseMatrix Sparse(int n, Func<int, int, double> value)
        {
            var m = new SymmetricSparseMatrix(n);
            for (int r = 0; r < n; ++r) {
                for (int c = r; c < n; ++c) {
                    double v = value(r, c);
                    if (v != 0) m.Set(r, c, v);
                }
            }
            return m;
        }

        // small integers, so that every product is exact; some rows are empty, the last one often
        static SymmetricSparseMatrix RandomSparse(Random rand, int n)
        {
            var empty = Enumerable.Range(0, n).Select(i => rand.Next(4) == 0 || (i == n - 1 && rand.Next(2) == 0)).ToArray();
            return Sparse(n, (r, c) => (empty[r] || empty[c] || rand.Next(3) == 0) ? 0 : rand.Next(-4, 5));
        }

        static void SameEntries(SymmetricSparseMatrix expected, SymmetricSparseMatrix actual)
        {
            Assert.Equal((expected.Rows, expected.Columns), (actual.Rows, actual.Columns));
            Assert.Equal(expected.NonZeros().ToArray(), actual.NonZeros().ToArray());       // (in the same order)
        }

        static List<(Index2i Key, double Value)> Entries(PackedSparseMatrix m)
        {
            var found = new List<(Index2i, double)>();
            for (int r = 0; r < m.Rows.Length; ++r)
                foreach (var e in m.Rows[r]) found.Add((new Index2i(r, e.j), e.d));
            return found;
        }

        static double Entry(PackedSparseMatrix m, int r, int c) => m.Rows[r].Where(e => e.j == c).Sum(e => e.d);

        // ---- dense ----

        [Fact]
        public void TransposeInPlace_IsTheTranspose()
        {
            for (int rows = 1; rows <= 6; ++rows) {
                for (int columns = 1; columns <= 6; ++columns) {
                    DenseMatrix m = Dense(rows, columns, (r, c) => 10 * r + c), t = m.Transpose();
                    m.TransposeInPlace();
                    Assert.Equal((columns, rows), (m.Rows, m.Columns));
                    Assert.Equal(t.Buffer, m.Buffer);
                    for (int r = 0; r < rows; ++r)
                        for (int c = 0; c < columns; ++c)
                            Assert.Equal(10 * r + c, m[c, r]);
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void DenseMultiply_IntoOneOfTheFactors(bool parallel)
        {
            var rand = new Random(1);
            for (int n = 1; n <= 12; ++n) {
                DenseMatrix a = Dense(n, n, (r, c) => rand.Next(-9, 10)), b = Dense(n, n, (r, c) => rand.Next(-9, 10));
                double[] ab = a.Multiply(b, parallel).Buffer, aa = a.Multiply(a, parallel).Buffer;
                DenseMatrix left = new DenseMatrix(a), right = new DenseMatrix(b), both = new DenseMatrix(a);
                DenseMatrix leftRef = left, rightRef = right, bothRef = both;
                left.Multiply(b, ref leftRef, parallel);
                a.Multiply(right, ref rightRef, parallel);
                both.Multiply(both, ref bothRef, parallel);
                Assert.Same(left, leftRef);
                Assert.Same(right, rightRef);
                Assert.Same(both, bothRef);
                Assert.Equal(ab, left.Buffer);
                Assert.Equal(ab, right.Buffer);
                Assert.Equal(aa, both.Buffer);
            }
        }

        // ---- sparse ----

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SquareAndMultiply_EqualTheDenseProduct(bool parallel)
        {
            var rand = new Random(2);
            var used = new SymmetricSparseMatrix();
            for (int k = 0; k < 200; ++k) {
                int n = 1 + k % 9;
                SymmetricSparseMatrix a = RandomSparse(rand, n), square = a.Square(parallel);
                DenseMatrix d = Dense(n, n, (r, c) => a[r, c]).Multiply(Dense(n, n, (r, c) => a[r, c]));
                Assert.Equal((n, n), (square.Rows, square.Columns));
                for (int r = 0; r < n; ++r)
                    for (int c = 0; c < n; ++c)
                        Assert.Equal(d[r, c], square[r, c]);
                Assert.DoesNotContain(square.NonZeros(), e => e.Value == 0 || e.Key.a > e.Key.b);

                a.Multiply(a, ref used, parallel);          // (holds the entries of an earlier product, of another size)
                SameEntries(square, used);
                SymmetricSparseMatrix none = null, itself = new SymmetricSparseMatrix(a), itselfRef = itself;
                a.Multiply(a, ref none, parallel);
                SameEntries(square, none);
                itself.Multiply(a, ref itselfRef, parallel);
                Assert.Same(itself, itselfRef);
                SameEntries(square, itself);
                SameEntries(square, a.Multiply(a));
                // (a^3 = a a^2 = a^2 a)
                SameEntries(a.Multiply(square), square.Multiply(a));

                PackedSparseMatrix packed = a.SquarePackedParallel();
                Assert.Equal(n, packed.Columns);
                foreach (var e in square.NonZeros())
                    Assert.Equal(e.Value, Entry(packed, e.Key.a, e.Key.b));
                Assert.Equal(square.NonZeros().Sum(e => e.Key.a == e.Key.b ? 1 : 2), Entries(packed).Count);
            }
        }

        [Theory]
        [InlineData(-400)]
        [InlineData(-30)]
        [InlineData(-10)]
        [InlineData(20)]
        [InlineData(400)]
        public void Products_FollowTheSizeOfTheEntries(int exponent)
        {
            double s = Math.Pow(2, exponent);
            var rand = new Random(3);
            for (int k = 0; k < 40; ++k) {
                int n = 2 + k % 6;
                double[,] v = new double[n, n];
                for (int i = 0; i < n * n; ++i) v[i / n, i % n] = rand.Next(3) == 0 ? 0 : 0.7 + rand.NextDouble();
                SymmetricSparseMatrix a = Sparse(n, (r, c) => v[r, c]), b = Sparse(n, (r, c) => s * v[r, c]);
                foreach (bool parallel in new[] { false, true }) {
                    foreach (var (one, scaled) in new[] { (a.Square(parallel), b.Square(parallel)), (a.Multiply(a), b.Multiply(b)) })
                        Assert.Equal(one.NonZeros().Select(e => (e.Key, s * s * e.Value)), scaled.NonZeros().Select(e => (e.Key, e.Value)));
                }
                Assert.Equal(Entries(a.SquarePackedParallel()).Select(e => (e.Key, s * s * e.Value)), Entries(b.SquarePackedParallel()).Select(e => (e.Key, e.Value)));
                PackedSparseMatrix p = NotSymmetric(n, (r, c) => v[r, c]).Square(), q = NotSymmetric(n, (r, c) => s * v[r, c]).Square();
                Assert.Equal(Entries(p).Select(e => (e.Key, s * s * e.Value)), Entries(q).Select(e => (e.Key, e.Value)));
            }
        }

        static PackedSparseMatrix NotSymmetric(int n, Func<int, int, double> value)
        {
            var entries = new DVector<matrix_entry>();
            for (int r = 0; r < n; ++r)
                for (int c = 0; c < n; ++c)
                    if (value(r, c) != 0) entries.Add(new matrix_entry() { r = r, c = c, value = value(r, c) });
            var m = new PackedSparseMatrix(entries, n, n, false);
            m.Sort();
            return m;
        }

        [Fact]
        public void Products_LeaveOutOnlyWhatIsZeroWithinRounding()
        {
            // the terms of the entry (0, 1) are p, q, -p, -q: their sum is 0, but the rounded one often is not
            var rand = new Random(6);
            int rounded = 0;
            for (int i = 0; i < 100; ++i) {
                double a = 1 + rand.NextDouble(), b = 1 + rand.NextDouble(), c = 1 + rand.NextDouble(), d = 1 + rand.NextDouble();
                double[] row0 = { 0, 0, a, b, a, b }, row1 = { 0, 0, c, d, -c, -d };
                var m = Sparse(6, (r, k) => r == 0 ? row0[k] : r == 1 ? row1[k] : 0);
                if (a * c + b * d - a * c - b * d != 0) ++rounded;
                foreach (var square in new[] { m.Square(), m.Multiply(m) }) {
                    Assert.DoesNotContain(new Index2i(0, 1), square.NonZeroIndices());
                    Assert.Equal(2 * (a * a + b * b), square[0, 0], 13);
                    Assert.Equal(a * b + c * d, square[2, 3], 13);
                }
            }
            Assert.True(rounded > 20);
            // a small entry beside large ones is an entry
            var small = Sparse(2, (r, c) => r == c ? 1 : 1e-12);
            Assert.InRange(small.Square()[0, 1], 1.999e-12, 2.001e-12);
            Assert.InRange(small.Multiply(small)[0, 1], 1.999e-12, 2.001e-12);
            // (the packed square of the Laplacians still leaves out up to 1e-8 where the rows are of size 1 and more)
            Assert.Equal(2, Entries(small.SquarePackedParallel()).Count);
            Assert.Equal(4, Entries(Sparse(2, (r, c) => r == c ? 1 : 1e-7).SquarePackedParallel()).Count);
            // terms that cancel only partly: 1 - (1 - 1e-12)
            var partly = Sparse(2, (r, c) => r != c ? 1 : r == 0 ? 1 : -1 + 1e-12);
            Assert.InRange(partly.Square()[0, 1], 0.99e-12, 1.01e-12);
            Assert.InRange(partly.Multiply(partly)[0, 1], 0.99e-12, 1.01e-12);
        }

        [Fact]
        public void PackedSquare_LimitOfTheEntriesThatAreLeftOut()
        {
            // rows larger than 1: the limit stays 1e-8
            Assert.Equal(4, Entries(Sparse(2, (r, c) => r == c ? 1000 : 1e-10).SquarePackedParallel()).Count);
            Assert.Equal(4, Entries(NotSymmetric(2, (r, c) => r == c ? 1000 : 1e-10).Square()).Count);
            Assert.Equal(2, Entries(NotSymmetric(2, (r, c) => r == c ? 1000 : 1e-12).Square()).Count);
            // the entry (0, 1) comes from row 0 and column 1: here that column is small
            Assert.Equal(1e-9, Entry(Sparse(2, (r, c) => r != c ? 1e-9 : r == 0 ? 1 : 1e-6).SquarePackedParallel(), 0, 1), 14);
            Assert.Equal(1e-9, Entry(NotSymmetric(2, (r, c) => r == c ? 1 - r : r == 0 ? 1e-9 : 1).Square(), 0, 1), 14);
        }

        [Fact]
        public void Products_KeepNaN()
        {
            var m = Sparse(3, (r, c) => (r == 0 && c == 1) ? double.NaN : r == c ? 1 : 0);
            Assert.True(double.IsNaN(m.Square()[0, 1]) && double.IsNaN(m.Square()[0, 0]));
            Assert.True(double.IsNaN(Entry(m.SquarePackedParallel(), 0, 1)));
            Assert.True(double.IsNaN(Entry(NotSymmetric(3, (r, c) => m[r, c]).Square(), 0, 1)));
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-6)]
        [InlineData(1e-100)]
        [InlineData(1e6)]
        public void Multiply_OfMatricesThatDoNotCommute_Throws(double s)
        {
            SymmetricSparseMatrix a = Sparse(2, (r, c) => r != c ? s : 0), b = Sparse(2, (r, c) => r == c ? s * (1 + r) : 0);
            foreach (bool parallel in new[] { false, true }) {
                var result = Sparse(3, (r, c) => r == c ? 5 : 0);
                var before = new SymmetricSparseMatrix(result);
                Assert.Throws<Exception>(() => a.Multiply(b, ref result, parallel));
                SameEntries(before, result);
            }
            Assert.Throws<Exception>(() => a.Multiply(new SymmetricSparseMatrix(3)));
        }

        // B = 2A + s commutes with A, also where the products are subnormal and round differently on the two sides
        [Fact]
        public void Multiply_OfCommutingMatrices_WithSubnormalProducts()
        {
            var rand = new Random(8);
            foreach (double s in new[] { 1e-150, 1e-157, 1e-159, 1e-160, 1e-162 }) {
                for (int k = 0; k < 200; ++k) {
                    double x = s * (1 + rand.NextDouble()), y = s * (1 + rand.NextDouble()), z = s * (1 + rand.NextDouble()), w = s * rand.NextDouble();
                    var a = Sparse(2, (r, c) => r != c ? z : r == 0 ? x : y);
                    var b = Sparse(2, (r, c) => r != c ? 2 * z : (r == 0 ? 2 * x : 2 * y) + w);
                    Assert.Equal(z * (2 * x + w + 2 * y), a.Multiply(b)[0, 1], 1e-12 * s * s + 1e-323);
                }
            }
        }

        // an entry of the product whose terms cancel on one side of the diagonal and do not exist on the other: the tolerance is that of the larger rows
        [Fact]
        public void Multiply_ToleranceUsesTheRowsOfBothSides()
        {
            var rand = new Random(9);
            for (int k = 0; k < 200; ++k) {
                double a = 1 + rand.NextDouble(), b = 1 + rand.NextDouble(), c = 1 + rand.NextDouble();
                var A = Sparse(4, (r, i) => (r, i) == (1, 2) || (r, i) == (2, 1) ? a : (r, i) == (1, 3) || (r, i) == (3, 1) ? b : 0);
                var B = Sparse(4, (r, i) => (r, i) == (0, 2) || (r, i) == (2, 0) ? c : (r, i) == (0, 3) || (r, i) == (3, 0) ? -a * c / b : 0);
                Assert.DoesNotContain(new Index2i(0, 1), A.Multiply(B).NonZeroIndices());
                Assert.DoesNotContain(new Index2i(0, 1), B.Multiply(A).NonZeroIndices());
            }
        }

        // the sum of the sizes of the terms overflows, the entry does not: it is no rounding error
        [Fact]
        public void Products_KeepALargeEntryWhoseTermsNearlyOverflow()
        {
            double[] row0 = { 0, 0, 1.2e154, 1.0e154 }, row1 = { 0, 0, 1.2e154, -0.8e154 };
            var m = Sparse(4, (r, c) => r == 0 ? row0[c] : r == 1 ? row1[c] : 0);
            Assert.InRange(m.Square()[0, 1], 6.39e307, 6.41e307);
            Assert.InRange(m.Square(false)[0, 1], 6.39e307, 6.41e307);
        }

        // a matrix and its inverse commute, up to the rounding of the inverse
        [Fact]
        public void Multiply_WithTheRoundedInverse()
        {
            var rand = new Random(4);
            foreach (double s in new[] { 1e-9, 1e-4, 1, 1e5 }) {
                for (int k = 0; k < 50; ++k) {
                    double x = 1 + rand.NextDouble(), y = 3 + rand.NextDouble(), z = rand.NextDouble(), det = x * y - z * z;
                    var a = Sparse(2, (r, c) => s * (r != c ? z : r == 0 ? x : y));
                    var inverse = Sparse(2, (r, c) => (r != c ? -z : r == 0 ? y : x) / (s * det));
                    var one = a.Multiply(inverse);
                    Assert.Equal(1.0, one[0, 0], 12);
                    Assert.Equal(1.0, one[1, 1], 12);
                    Assert.Equal(0.0, one[0, 1], 12);
                }
            }
        }

        [Fact]
        public void EpsilonEqual_ComparesTheSizeToo()
        {
            var a = Sparse(3, (r, c) => r == c && r < 2 ? 1 : 0);
            Assert.True(a.EpsilonEqual(new SymmetricSparseMatrix(a)));
            Assert.False(a.EpsilonEqual(Sparse(2, (r, c) => r == c ? 1 : 0)));
            Assert.False(a.EpsilonEqual(Sparse(3, (r, c) => r == c ? 1 : 0)));
        }

        [Fact]
        public void DiagonalMatrix_IsZeroOffTheDiagonal()
        {
            var d = new DiagonalMatrix(3);
            for (int i = 0; i < 3; ++i) d.Set(i, i, 5 + i);
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    Assert.Equal(r == c ? 5 + r : 0, d[r, c]);
        }

        // ---- SymmetricEigenSolver ----

        static readonly double[] A4 = { 4, 1, 2, 3, 1, 3, 1, 2, 2, 1, 5, 1, 3, 2, 1, 2 };

        // these tests assert on wall time: they run while no other test runs (WallClockCollection)
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MatrixSolverStateTests
            {
                static double[] Eigenvectors(SymmetricEigenSolver solver)
                {
                    double[] result = null;
                    var thread = new Thread(() => result = solver.GetEigenvectors()) { IsBackground = true };
                    thread.Start();
                    Assert.True(thread.Join(5000), "GetEigenvectors does not end");
                    return result;
                }

                [Theory]
                [InlineData(SymmetricEigenSolver.SortType.Decreasing)]
                [InlineData(SymmetricEigenSolver.SortType.NoSorting)]
                [InlineData(SymmetricEigenSolver.SortType.Increasing)]
                public void EigenSolver_WithoutConvergence_GivesTheValuesReachedSoFar(SymmetricEigenSolver.SortType sort)
                {
                    foreach (int iterations in new[] { 1, 2, 3 }) {
                        var solver = new SymmetricEigenSolver(4, iterations);
                        Assert.Equal(SymmetricEigenSolver.NO_CONVERGENCE, solver.Solve(A4, sort));
                        double[] values = solver.GetEigenvalues(), vectors = Eigenvectors(solver);
                        Assert.Equal(14.0, values.Sum(), 12);           // (every step keeps the trace)
                        for (int c = 0; c < 4; ++c) {
                            Assert.Equal(values[c], solver.GetEigenvalue(c));
                            double[] v = solver.GetEigenvector(c);
                            for (int r = 0; r < 4; ++r)
                                Assert.Equal(v[r], vectors[4 * r + c], 12);
                        }
                        // the matrix of the vectors is a rotation or a reflection, as IsRotation says
                        var fresh = new SymmetricEigenSolver(4, iterations);
                        fresh.Solve(A4, sort);
                        Assert.Equal(fresh.IsRotation(), solver.IsRotation());
                        // the solver can be used again
                        var reused = new SymmetricEigenSolver(4, 1);
                        reused.Solve(A4, sort);
                        Assert.NotEqual(SymmetricEigenSolver.NO_CONVERGENCE, reused.Solve(new double[] { 3, 0, 0, 0, 0, 1, 0, 0, 0, 0, 4, 0, 0, 0, 0, 2 }, sort));
                        var expected = sort == SymmetricEigenSolver.SortType.Increasing ? new double[] { 1, 2, 3, 4 } : sort == SymmetricEigenSolver.SortType.Decreasing ? new double[] { 4, 3, 2, 1 } : new double[] { 3, 1, 4, 2 };
                        Assert.Equal(expected, reused.GetEigenvalues());
                    }
                }

                [Fact]
                public void EigenSolver_OfANaNMatrix_Ends()
                {
                    var solver = new SymmetricEigenSolver(3, 64);
                    Assert.Equal(SymmetricEigenSolver.NO_CONVERGENCE, solver.Solve(new double[] { double.NaN, 0, 0, 0, 1, 0, 0, 0, 1 }, SymmetricEigenSolver.SortType.Decreasing));
                    Assert.Equal(9, Eigenvectors(solver).Length);
                }
            }
        }

        [Theory]
        [InlineData(1 << 30)]
        [InlineData(int.MaxValue)]
        public void EigenSolver_WithAnyNumberOfIterations(int iterations)
        {
            for (int n = 2; n <= 6; ++n) {
                var solver = new SymmetricEigenSolver(n, iterations);
                double[] m = new double[n * n];
                for (int i = 0; i < n; ++i) m[i * n + i] = n - i;
                Assert.NotEqual(SymmetricEigenSolver.NO_CONVERGENCE, solver.Solve(m, SymmetricEigenSolver.SortType.Increasing));
                Assert.Equal(1.0, solver.GetEigenvalue(0));
            }
        }

        // ---- integer vectors ----

        [Fact]
        public void IndexLength_OfLargeComponents()
        {
            foreach (int x in new[] { 0, 1, 7, 26754, 46340, 46341, 65536, 70000, 1000000, 1073741824, int.MaxValue, -46341, -int.MaxValue }) {
                int size = Math.Abs(x);
                for (int i = 0; i < 4; ++i) {
                    if (i < 2) Assert.Equal(size, new Index2i(i == 0 ? x : 0, i == 1 ? x : 0).Length);
                    if (i < 3) Assert.Equal(size, new Index3i(i == 0 ? x : 0, i == 1 ? x : 0, i == 2 ? x : 0).Length);
                    Assert.Equal(size, new Index4i(i == 0 ? x : 0, i == 1 ? x : 0, i == 2 ? x : 0, i == 3 ? x : 0).Length);
                }
            }
            Assert.Equal(50000, new Index2i(30000, -40000).Length);
            Assert.Equal(70000, new Index3i(20000, -30000, 60000).Length);
            Assert.Equal(100000, new Index4i(50000, 50000, -50000, 50000).Length);
            Assert.Equal(int.MaxValue, new Index3i(int.MaxValue, int.MaxValue, int.MinValue).Length);
        }

        // ---- ComputeOrthogonalComplement ----

        [Fact]
        public void OrthogonalComplement_OfAVectorOfAnyLength()
        {
            var rand = new Random(5);
            for (int k = 0; k < 300; ++k) {
                var v = new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, rand.NextDouble() - 0.5);
                if (k % 5 == 0) v[k % 3] = 0;
                if (k % 7 == 0) v = k % 2 == 0 ? Vector3d.AxisZ : -Vector3d.AxisX;
                Vector3d a1 = Vector3d.Zero, a2 = Vector3d.Zero;
                double length = Vector3d.ComputeOrthogonalComplement(1, v, ref a1, ref a2);
                Assert.True(length > 0);
                Assert.True(Math.Abs(a1.Length - 1) < 1e-14 && Math.Abs(a2.Length - 1) < 1e-14);
                Assert.True(Math.Abs(a1.Dot(a2)) < 1e-14 && Math.Abs(a1.Dot(v)) < 1e-14 && Math.Abs(a2.Dot(v)) < 1e-14);
                Assert.True(a1.Cross(a2).Dot(v) * (v.Cross(a1).Dot(a2) > 0 ? 1 : -1) > 0);
                foreach (int e in new[] { -1060, -1000, -500, -60, -30, -9, 9, 30, 500, 1000 }) {
                    Vector3d b1 = Vector3d.Zero, b2 = Vector3d.Zero, w = v * (e < -1000 ? Math.Pow(2, -1000) : Math.Pow(2, e));
                    if (e < -1000) w *= Math.Pow(2, e + 1000);
                    Assert.True(Vector3d.ComputeOrthogonalComplement(1, w, ref b1, ref b2) > 0, "2^" + e);
                    if (e >= -1000) {
                        Assert.Equal((a1, a2), (b1, b2));       // (bit for bit)
                    } else {
                        Assert.True((a1 - b1).Length < 1e-3 && (a2 - b2).Length < 1e-3);      // (subnormal: few digits are left)
                        Assert.True(Math.Abs(b1.Length - 1) < 1e-14 && Math.Abs(b2.Length - 1) < 1e-14 && Math.Abs(b1.Dot(b2)) < 1e-14);
                    }
                }
            }
            foreach (double size in new[] { 1e-323, 1e-290, 8.9e307, 8.99e307, 1e308, double.MaxValue }) {
                foreach (var v in new[] { new Vector3d(0, 0, size), new Vector3d(-size, 0.5 * size, size), new Vector3d(size, size, -size), new Vector3d(0, size, 1) }) {
                    Vector3d b1 = Vector3d.Zero, b2 = Vector3d.Zero, n = 0.25 * v / size;
                    Assert.True(Vector3d.ComputeOrthogonalComplement(1, v, ref b1, ref b2) > 0, v.ToString());
                    Assert.True(Math.Abs(b1.Length - 1) < 1e-14 && Math.Abs(b2.Length - 1) < 1e-14 && Math.Abs(b1.Dot(b2)) < 1e-14);
                    if (size > 1e-300) Assert.True(Math.Abs(b1.Dot(n)) < 1e-14 && Math.Abs(b2.Dot(n)) < 1e-14);
                }
            }
            Vector3d z1 = Vector3d.Zero, z2 = Vector3d.Zero;
            Assert.Equal(0.0, Vector3d.ComputeOrthogonalComplement(1, Vector3d.Zero, ref z1, ref z2));
        }

        [Fact]
        public void PlanarHoleFiller_WithAShortNormal()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = 6 }.Generate().MakeDMesh();
            var cut = new MeshPlaneCut(m, new Vector3d(0, 0, 0.1), 1e-9 * new Vector3d(0.1, 0.2, 1));
            Assert.True(cut.Cut());
            Assert.False(m.IsClosed());
            Assert.True(new PlanarHoleFiller(cut) { FillTargetEdgeLen = 0.3 }.Fill());
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.InRange(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x, 1.5, 2.6);
        }

        [Fact]
        public void Packed_SettingAnEntryUnlikeItsMirror_SquareIsStillTheSquare()
        {
            var d = new DenseMatrix(2, 2);
            d[0, 0] = 1; d[0, 1] = 2; d[1, 0] = 2; d[1, 1] = 3;
            PackedSparseMatrix a = PackedSparseMatrix.FromDense(d, bSymmetric: true);
            a.Sort();
            a[0, 0] = 1; a[0, 1] = 2;       // the diagonal, and a value equal to its mirror
            Assert.True(a.IsSymmetric);
            a[0, 1] = 5;
            Assert.False(a.IsSymmetric);
            PackedSparseMatrix a2 = a.Square();
            Assert.Equal(11.0, a2[0, 0]);
            Assert.Equal(20.0, a2[0, 1]);
            Assert.Equal(8.0, a2[1, 0]);
            Assert.Equal(19.0, a2[1, 1]);
        }
    }
}
