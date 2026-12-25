using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Bug hunt wave R4b (#3930): Matrix3f/3d.Inverse refused matrices that can be inverted, Multiply(ref v, ref v) was wrong
    public class Matrix3InverseTests
    {
        static Matrix3f ToFloat(Matrix3d m)
        {
            return new Matrix3f((float)m[0, 0], (float)m[0, 1], (float)m[0, 2], (float)m[1, 0], (float)m[1, 1], (float)m[1, 2],
                (float)m[2, 0], (float)m[2, 1], (float)m[2, 2]);
        }

        // 2D shifts: determinant exactly 1, all products exact. From 1,000 on (float) and 2.4e7 on (double) they were refused
        [Theory]
        [InlineData(2000, 3000)]
        [InlineData(-500000, 5700000)]
        [InlineData(1e9, 1e9)]
        [InlineData(1e18, 1)]
        public void Inverse_OfAShift_IsTheShiftBack(double dx, double dy)
        {
            var m = new Matrix3d(1, 0, dx, 0, 1, dy, 0, 0, 1);
            var back = new Matrix3d(1, 0, -dx, 0, 1, -dy, 0, 0, 1);
            Assert.True(m.Inverse().EpsilonEqual(back, 0));
            Assert.True(m.Transpose().Inverse().EpsilonEqual(back.Transpose(), 0));
            Assert.True(ToFloat(m).Inverse().EpsilonEqual(ToFloat(back), 0));
            Assert.True(ToFloat(m).Transpose().Inverse().EpsilonEqual(ToFloat(back).Transpose(), 0));
        }

        // determinant exact, known inverse; each large entry sits in the same column
        [Fact]
        public void Inverse_WithALargeColumn()
        {
            var m = new Matrix3d(1e7, 0.25, 0, 1e7, 0, 0.25, 1e7, 0, 0);
            Assert.True(m.Inverse().EpsilonEqual(new Matrix3d(0, 0, 1e-7, 4, 0, -4, 0, 4, -4), 1e-12));
            var mf = new Matrix3f(2000f, 1f, 0f, 2000f, 0f, 1f, 2000f, 0f, 0f);
            Assert.True(mf.Inverse().EpsilonEqual(new Matrix3f(0f, 0f, 0.0005f, 1f, 0f, -1f, 0f, 1f, -1f), 1e-6f));
        }

        // singular matrices whose entries and determinant are rounded stay refused, whatever the scale of a row or a column
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Inverse_OfASingularMatrix_Throws(bool rows)
        {
            var random = new Random(3930);
            double next() { return 2 * random.NextDouble() - 1; }
            double scale() { return Math.Pow(10, 4 * next()); }
            for (int k = 0; k < 2000; ++k) {
                Vector3d a = new Vector3d(next(), next(), next()), b = new Vector3d(next(), next(), next());
                Vector3d c = (k % 2 == 0) ? a + b : 2 * a - 0.5 * b;
                var m = new Matrix3d(scale() * a, scale() * b, scale() * c, rows);
                Assert.True(Throws(() => m.Inverse()), "double, case " + k);
                Assert.True(Throws(() => ToFloat(m).Inverse()), "float, case " + k);
            }
        }

        // nearly singular, but accepted before (determinant above 8 epsilon times the product of the row lengths): must stay accepted
        [Fact]
        public void Inverse_RefusesNothingNew()
        {
            const double d = 2.85e-8;
            var m = new Matrix3d(1 + 2 * d, 1, 1, 1, 1 + 2 * d, 1, 1, 1, 1 + 2 * d);
            Assert.True(m.Determinant > 8 * MathUtil.Epsilon * m.Row0.Length * m.Row1.Length * m.Row2.Length);
            Assert.False(Throws(() => m.Inverse()));
        }

        // rows and columns of (1, 0, 0), (0, 1, 1), (0, 1, 1 + k eps) in all orders: determinant k eps out of two terms of size 1, so
        // the limit is between 12 and 16 eps, whichever terms of the formula hold them
        [Fact]
        public void Inverse_LimitIsRelativeToTheTerms()
        {
            int[][] orders = { new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 1, 0, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 2, 1, 0 } };
            foreach (int[] row in orders) {
                foreach (int[] column in orders) {
                    foreach (int k in new[] { 10, 18 }) {
                        double entry(int r, int c, double eps) { return (r == 0 || c == 0) ? (r == c ? 1 : 0) : (r == 2 && c == 2) ? 1 + k * eps : 1; }
                        var m = new Matrix3d((r, c) => entry(row[r], column[c], MathUtil.Epsilon));
                        var mf = new Matrix3f((r, c) => (float)entry(row[r], column[c], MathUtil.Epsilonf));
                        Assert.Equal(k == 10, Throws(() => m.Inverse()));
                        Assert.Equal(k == 10, Throws(() => mf.Inverse()));
                    }
                }
            }
        }

        // flattening along n is singular, but its small entries carry the rounding of 1 - n.x * n.x
        [Theory]
        [InlineData(1, 1, 5)]
        [InlineData(1, 1, 8)]
        [InlineData(1, 1, 10)]
        public void Inverse_OfAFlatteningMatrix_Throws(double x, double y, double z)
        {
            Vector3d n = new Vector3d(x, y, z).Normalized;
            Assert.True(Throws(() => new Matrix3d((r, c) => (r == c ? 1 : 0) - n[r] * n[c]).Inverse()));
        }

        // only one entry, k eps, decides the determinant; it counts as the rest of a sum of size 1 up to 8 eps, wherever it stands
        [Fact]
        public void Inverse_OneSmallEntryInAnyPlace()
        {
            int[][] orders = { new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 1, 0, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 2, 1, 0 } };
            double[,] entries = { { 0, 1, 0 }, { 1, 0, 1 }, { 0, -1, 0 } };
            foreach (int[] row in orders) {
                foreach (int[] column in orders) {
                    foreach (int k in new[] { 6, 10 }) {
                        double entry(int r, int c, double eps) { return (r == 0 && c == 0) ? k * eps : entries[r, c]; }
                        var m = new Matrix3d((r, c) => entry(row[r], column[c], MathUtil.Epsilon));
                        var mf = new Matrix3f((r, c) => (float)entry(row[r], column[c], MathUtil.Epsilonf));
                        Assert.Equal(k == 6, Throws(() => m.Inverse()));
                        Assert.Equal(k == 6, Throws(() => mf.Inverse()));
                    }
                }
            }
        }

        // the same over random directions: such a matrix is refused about as often as by the row lengths alone (98 %)
        [Fact]
        public void Inverse_OfFlatteningMatrices_IsRefusedWhereTheRowLengthsRefuseIt()
        {
            var random = new Random(40001);
            double next() { return 2 * random.NextDouble() - 1; }
            for (int k = 0; k < 20000; ++k) {
                Vector3d n = new Vector3d(next(), next(), next()).Normalized;
                var m = new Matrix3d((r, c) => (r == c ? 1 : 0) - n[r] * n[c]);
                if (Math.Abs(m.Determinant) <= 7.5 * MathUtil.Epsilon * m.Row0.Length * m.Row1.Length * m.Row2.Length)
                    Assert.True(Throws(() => m.Inverse()), "double, case " + k);
                Vector3f nf = (Vector3f)n;
                var mf = new Matrix3f((r, c) => (r == c ? 1f : 0f) - nf[r] * nf[c]);
                if (Math.Abs(mf.Determinant) <= 7.5f * MathUtil.Epsilonf * mf.Row0.Length * mf.Row1.Length * mf.Row2.Length)
                    Assert.True(Throws(() => mf.Inverse()), "float, case " + k);
            }
        }

        // large shifts of turned matrices stay invertible: their rows are long, but not their short columns
        [Fact]
        public void Inverse_OfRotationsWithLargeShifts()
        {
            var random = new Random(40002);
            for (int k = 0; k < 2000; ++k) {
                double angle = 7 * random.NextDouble(), shift = Math.Pow(10, 15 * random.NextDouble());
                double c = Math.Cos(angle), s = Math.Sin(angle);
                var m = new Matrix3d(c, -s, shift, s, c, -0.3 * shift, 0, 0, 1);
                Matrix3d inverse = m.Inverse();
                Assert.True(Math.Abs(inverse.Row0.x - c) + Math.Abs(inverse.Row0.y - s) + Math.Abs(inverse.Row2.z - 1) < 1e-14, "case " + k);
            }
        }

        static bool Throws(Action action)
        {
            try {
                action();
                return false;
            } catch (Exception) {
                return true;
            }
        }

        // the inverse of D A E is E^-1 A^-1 D^-1, bit for bit where the diagonal matrices D and E hold powers of two; so the
        // answer does not depend on the scale of a row or a column
        [Fact]
        public void Inverse_ScalesWithRowsAndColumns()
        {
            var random = new Random(39301);
            double next() { return 2 * random.NextDouble() - 1; }
            double power() { return Math.Pow(2, random.Next(-8, 9)); }
            int checkedCount = 0;
            for (int k = 0; k < 5000; ++k) {
                var a = new Matrix3d(next(), next(), next(), next(), next(), next(), next(), next(), next());
                if (Math.Abs(a.Determinant) < 0.01)
                    continue;
                ++checkedCount;
                Matrix3d inverse = a.Inverse();
                Assert.True((inverse * a).EpsilonEqual(Matrix3d.Identity, 1e-12), "case " + k);
                Vector3d d = new Vector3d(power(), power(), power()), e = new Vector3d(power(), power(), power());
                Matrix3d scaled = new Matrix3d(d.x, d.y, d.z) * a * new Matrix3d(e.x, e.y, e.z);
                Matrix3d expected = new Matrix3d(1 / e.x, 1 / e.y, 1 / e.z) * inverse * new Matrix3d(1 / d.x, 1 / d.y, 1 / d.z);
                Assert.True(scaled.Inverse().EpsilonEqual(expected, 0), "double, case " + k);

                Matrix3f inverseF = ToFloat(a).Inverse();
                Assert.True((inverseF * ToFloat(a)).EpsilonEqual(Matrix3f.Identity, 1e-3f), "float, case " + k);
                Matrix3d expectedF = new Matrix3d(1 / e.x, 1 / e.y, 1 / e.z) * ToDouble(inverseF) * new Matrix3d(1 / d.x, 1 / d.y, 1 / d.z);
                Assert.True(ToFloat(scaled).Inverse().EpsilonEqual(ToFloat(expectedF), 0), "scaled float, case " + k);
            }
            Assert.True(checkedCount > 4000);
        }

        static Matrix3d ToDouble(Matrix3f m)
        {
            return new Matrix3d(m[0, 0], m[0, 1], m[0, 2], m[1, 0], m[1, 1], m[1, 2], m[2, 0], m[2, 1], m[2, 2]);
        }

        [Fact]
        public void Multiply_IntoTheSameVector()
        {
            var m = new Matrix3d(1, 2, 3, 4, 5, 6, 7, 8, 10);
            var v = new Vector3d(1, -2, 4);
            m.Multiply(ref v, ref v);
            Assert.Equal(new Vector3d(9, 18, 31), v);
            Assert.Equal(new Vector3d(9, 18, 31), m * new Vector3d(1, -2, 4));

            var vf = new Vector3f(1, -2, 4);
            ToFloat(m).Multiply(ref vf, ref vf);
            Assert.Equal(new Vector3f(9, 18, 31), vf);
            Vector3f from = new Vector3f(1, -2, 4), to = Vector3f.Zero;
            ToFloat(m).Multiply(ref from, ref to);
            Assert.Equal(new Vector3f(9, 18, 31), to);
        }
    }
}
