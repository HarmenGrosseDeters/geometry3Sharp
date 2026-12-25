using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Ellipse2d.FromCoefficients on circles, small, large, long thin and distant ellipses, and on scaled equations (#3930, wave R10).
    /// The expected values are the half axes and centers the coefficients were made from.
    /// </summary>
    public class EllipseFromCoefficientsTests
    {
        static Ellipse2d From(double[] coeff)
        {
            var e = new Ellipse2d(new Vector2d(7, 8), 90, 5, 6);
            Assert.True(e.FromCoefficients(coeff), "refused: " + string.Join(", ", coeff));
            Assert.Equal(1.0, e.Axis0.Length, 14);
            Assert.Equal(1.0, e.Axis1.Length, 14);
            Assert.Equal(1.0, e.Axis0.x * e.Axis1.y - e.Axis0.y * e.Axis1.x, 14);       // right-handed
            Assert.True(e.Extent.x >= e.Extent.y);
            return e;
        }

        static void AssertRelative(double expected, double actual, double tol, string what)
        {
            Assert.True(Math.Abs(actual - expected) <= tol * Math.Abs(expected), $"{what}: {actual:R} instead of {expected:R}");
        }

        static double[] Scaled(double[] coeff, double f)
        {
            var c = new double[6];
            for (int i = 0; i < 6; ++i) c[i] = f * coeff[i];
            return c;
        }

        [Fact]
        public void OfACircle_HasUnitAxes()
        {
            const double R = 4.3145478509211;
            Ellipse2d e = From(new Ellipse2d(Vector2d.Zero, 0, R, R).ToCoefficients());
            AssertRelative(R, e.SampleT(0).Length, 1e-14, "sample at 0");
        }

        /// <summary> Circles at any rotation: rounding leaves the matrix a hair off a multiple of the identity. </summary>
        [Fact]
        public void OfRotatedCircles_HasUnitAxes()
        {
            var rnd = new Random(31);
            for (int k = 0; k < 2000; ++k) {
                double radius = 1 + 9 * rnd.NextDouble(), angle = 360 * rnd.NextDouble();
                var center = new Vector2d(10 * rnd.NextDouble() - 5, 10 * rnd.NextDouble() - 5);
                Ellipse2d e = From(new Ellipse2d(center, angle, radius, radius).ToCoefficients());
                Assert.Equal(Vector2d.AxisX, e.Axis0);
                for (int i = 0; i < 8; ++i)
                    AssertRelative(radius, e.SampleT(i / 8.0).Distance(center), 1e-12, "radius at sample " + i);
            }
        }

        [Fact]
        public void LargeAndNearlyRound_HasTheLongAxis()
        {
            Ellipse2d e = From(new Ellipse2d(Vector2d.Zero, 0, 1e7, 9.95e6).ToCoefficients());
            AssertRelative(1e7, Math.Abs(e.SampleT(0).x), 1e-12, "long half axis along x");
            e = From(new Ellipse2d(Vector2d.Zero, 90, 1e7, 9.95e6).ToCoefficients());
            AssertRelative(1e7, Math.Abs(e.SampleT(0).y), 1e-12, "long half axis along y");
        }

        /// <summary> Half axes 1 and 1 - d, for d down to the rounding: the points of the result are on the ellipse of the coefficients. </summary>
        [Fact]
        public void NearlyRound_TurnedByEveryAngle_IsTheSameEllipse()
        {
            for (double d = 1e-2; d > 1e-17; d /= 10)
                for (int deg = 0; deg < 180; deg += 7) {
                    var e0 = new Ellipse2d(new Vector2d(0.5, -0.25), deg, 1, 1 - d);
                    Ellipse2d e = From(e0.ToCoefficients());
                    for (int i = 0; i < 16; ++i)
                        Assert.True(Math.Abs(e0.Evaluate(e.SampleT(i / 16.0))) < 1e-14, $"d {d}, angle {deg}, sample {i}: {e0.Evaluate(e.SampleT(i / 16.0)):R}");
                }
        }

        /// <summary> x^2 + y^2 = 1e-10 is the circle of radius 1e-5. </summary>
        [Fact]
        public void SmallCircle()
        {
            Ellipse2d e = From(new double[] { -1e-10, 0, 0, 1, 0, 1 });
            AssertRelative(1e-5, e.Extent.x, 1e-14, "radius");
            AssertRelative(1e-5, e.Extent.y, 1e-14, "radius");
        }

        /// <summary>
        /// A circle of radius 1/8 at map coordinates: all coefficients are exact, and the radius is just above what their rounding can hide.
        /// </summary>
        [Fact]
        public void SmallCircle_AtMapCoordinates()
        {
            Ellipse2d e = From(new double[] { 33027013163639.797, -1264234.5, -11424087, 1, 0, 1 });
            Assert.Equal(new Vector2d(632117.25, 5712043.5), e.Center);
            Assert.Equal(0.125, e.Extent.x);
            Assert.Equal(0.125, e.Extent.y);
        }

        /// <summary> Circles of radius 0.25 to 0.5 at map coordinates: the rounding of the coefficients (about 0.004 in r^2) and not more. </summary>
        [Fact]
        public void SmallCircles_AtMapCoordinates_KeepTheirRadius()
        {
            var rnd = new Random(3);
            double sum = 0;
            for (int k = 0; k < 500; ++k) {
                var center = new Vector2d(632000 + 1000 * rnd.NextDouble(), 5712000 + 1000 * rnd.NextDouble());
                double radius = 0.25 + 0.25 * rnd.NextDouble();
                Ellipse2d e = From(new double[] { center.LengthSquared - radius * radius, -2 * center.x, -2 * center.y, 1, 0, 1 });
                AssertRelative(radius, e.Extent.x, 0.05, "radius");
                sum += Math.Abs(e.Extent.x - radius) / radius;
            }
            Assert.True(sum / 500 < 0.007, $"mean error {sum / 500}");
        }

        /// <summary> A turned ellipse just above the longest that the coefficients can tell from two parallel lines. All coefficients are exact. </summary>
        [Fact]
        public void LongestEllipse_AlongTheDiagonal()
        {
            Ellipse2d e = From(new double[] { -1, 0, 0, 1, 2 * (1 - Math.Pow(2, -50)), 1 });
            AssertRelative(Math.Pow(2, 25), e.Extent.x, 1e-12, "long half axis");
        }

        /// <summary> Half axes of about 3e156: the result stays in the range of double. </summary>
        [Fact]
        public void HugeCircle()
        {
            AssertRelative(Math.Sqrt(10) * 1e156, From(new double[] { -1e308, 0, 0, 1e-5, 0, 1e-5 }).Extent.x, 1e-13, "radius");
        }

        /// <summary> x^2 + 1e16 y^2 = 1e14 has the half axes 1e7 and 0.1. All coefficients are exact. </summary>
        [Fact]
        public void LongThinEllipse()
        {
            Ellipse2d e = From(new double[] { -1e14, 0, 0, 1, 0, 1e16 });
            AssertRelative(1e7, e.Extent.x, 1e-14, "long half axis");
            AssertRelative(0.1, e.Extent.y, 1e-14, "short half axis");
            Assert.Equal(1.0, Math.Abs(e.Axis0.x), 14);
        }

        /// <summary>
        /// x^2 + 2 a x y + y^2 = 1 with a = 1 - 2^-44 lies along the diagonal, with the half axes 2^22 and about sqrt(1/2). All coefficients are exact.
        /// </summary>
        [Fact]
        public void LongThinEllipse_AlongTheDiagonal()
        {
            double b = Math.Pow(2, -44);
            Ellipse2d e = From(new double[] { -1, 0, 0, 1, 2 * (1 - b), 1 });
            AssertRelative(Math.Pow(2, 22), e.Extent.x, 1e-12, "long half axis");
            AssertRelative(Math.Sqrt(1 / (2 - b)), e.Extent.y, 1e-14, "short half axis");
            Assert.Equal(Math.Sqrt(0.5), Math.Abs(e.Axis0.x), 14);
            Assert.Equal(e.Axis0.x, -e.Axis0.y, 14);
        }

        /// <summary>
        /// A thin ellipse away from the origin: the rounding error of the center (here about 1e6 times that of the coefficients) stays out of the half axes.
        /// </summary>
        [Fact]
        public void ThinEllipse_AwayFromTheOrigin_KeepsItsAxes()
        {
            var rnd = new Random(7);
            double a01 = 1 - Math.Pow(2, -21);
            for (int k = 0; k < 100; ++k) {
                double x = rnd.NextDouble(), y = rnd.NextDouble();
                double[] coeff = { x * x + 2 * a01 * x * y + y * y - 1, -2 * (x + a01 * y), -2 * (a01 * x + y), 1, 2 * a01, 1 };
                Ellipse2d e = From(coeff);
                AssertRelative(Math.Sqrt(1 / (1 - a01)), e.Extent.x, 1e-13, "long half axis");
                AssertRelative(Math.Sqrt(1 / (1 + a01)), e.Extent.y, 1e-13, "short half axis");
            }
        }

        /// <summary> An equation times a number is the same ellipse; times a power of two or -1 it gives the same bits. </summary>
        [Fact]
        public void EquationTimesANumber_IsTheSameEllipse()
        {
            double[] coeff = new Ellipse2d(new Vector2d(1, -2), 30, 3, 1.5).ToCoefficients();
            Ellipse2d e0 = From(coeff);
            AssertRelative(3, e0.Extent.x, 1e-13, "long half axis");
            foreach (double f in new double[] { -1, 1024, 1.0 / 1024, Math.Pow(2, -60), -Math.Pow(2, 60), Math.Pow(2, 600), Math.Pow(2, 1000), Math.Pow(2, -600), Math.Pow(2, -900) }) {
                Ellipse2d e = From(Scaled(coeff, f));
                Assert.Equal(e0.Center, e.Center);
                Assert.Equal(e0.Axis0, e.Axis0);
                Assert.Equal(e0.Extent, e.Extent);
            }
            foreach (double f in new double[] { 1e-10, -1e-10, 1e10, 3 }) {
                Ellipse2d e = From(Scaled(coeff, f));
                Assert.True(e.Center.Distance(e0.Center) < 1e-13);
                AssertRelative(3, e.Extent.x, 1e-13, "long half axis, factor " + f);
                AssertRelative(1.5, e.Extent.y, 1e-13, "short half axis, factor " + f);
            }
        }

        /// <summary> Only the symmetric part of A counts in X^T*A*X, also for the center. </summary>
        [Fact]
        public void MatrixThatIsNotSymmetric_IsItsSymmetricPart()
        {
            var B = new Vector2d(-3, 5);
            var sym = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            var e = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            Assert.True(sym.FromCoefficients(new Matrix2d(2, 0.5, 0.5, 1), B, -4));
            Assert.True(e.FromCoefficients(new Matrix2d(2, 1, 0, 1), B, -4));
            Assert.Equal(sym.Center, e.Center);
            Assert.Equal(sym.Axis0, e.Axis0);
            Assert.Equal(sym.Extent, e.Extent);
        }

        public static IEnumerable<object[]> NotAnEllipse()
        {
            yield return new object[] { "hyperbola", new double[] { -1, 0, 0, 1, 0, -1 } };
            yield return new object[] { "no points", new double[] { 1, 0, 0, 1, 0, 1 } };
            yield return new object[] { "parabola", new double[] { 0, 0, -1, 1, 0, 0 } };
            yield return new object[] { "turned parabola (x + 0.1 y)^2 = y", new double[] { 0, 0, -1, 1, 0.2, 0.1 * 0.1 } };
            yield return new object[] { "point at the origin", new double[] { 0, 0, 0, 1, 0, 1 } };
            yield return new object[] { "point (1,2)", new double[] { 5, -2, -4, 1, 0, 1 } };
            yield return new object[] { "point (0.1, 0.7)", new double[] { 0.1 * 0.1 + 0.7 * 0.7, -0.2, -1.4, 1, 0, 1 } };
            yield return new object[] { "point far away", new double[] { 632117.3 * 632117.3 + 5712043.7 * 5712043.7, -2 * 632117.3, -2 * 5712043.7, 1, 0, 1 } };
            yield return new object[] { "line", new double[] { 1, 1, 1, 0, 0, 0 } };
            yield return new object[] { "nothing", new double[6] };
            yield return new object[] { "NaN", new double[] { double.NaN, 0, 0, 1, 0, 1 } };
            yield return new object[] { "NaN in the matrix", new double[] { -1, 0, 0, 1, double.NaN, 1 } };
        }

        [Theory]
        [MemberData(nameof(NotAnEllipse))]
        public void NotAnEllipse_IsRefused_AndLeavesTheEllipse(string name, double[] coeff)
        {
            foreach (double f in new double[] { 1, -1, 1e12, 1e-12 }) {
                var e = new Ellipse2d(new Vector2d(7, 8), 0, 5, 6);
                Assert.False(e.FromCoefficients(Scaled(coeff, f)), name + " times " + f);
                Assert.Equal(new Vector2d(7, 8), e.Center);
                Assert.Equal(new Vector2d(5, 6), e.Extent);
                Assert.Equal(Vector2d.AxisX, e.Axis0);
            }
        }

        /// <summary>
        /// The parabolas (x + k y)^2 = y and the pairs of parallel lines (x + k y)^2 = 1: for some k the rounded coefficients make the determinant
        /// a little positive.
        /// </summary>
        [Fact]
        public void TurnedParabolasAndParallelLines_AreRefused()
        {
            var e = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            for (int i = 1; i < 200; ++i) {
                double k = i / 37.0, k2 = k * k;
                Assert.False(e.FromCoefficients(new double[] { 0, 0, -1, 1, 2 * k, k2 }), "k " + k);
                Assert.False(e.FromCoefficients(new double[] { 0, 0, -1, 0.1, 0.2 * k, 0.1 * k2 }), "0.1 times k " + k);
                Assert.False(e.FromCoefficients(new double[] { -0.1, 0, 0, 0.1, 0.2 * k, 0.1 * k2 }), "lines, k " + k);
            }
        }

        /// <summary>
        /// Single points p (X-c)^2 + ... = 0 with a thin matrix along the diagonal, center in [0,1): the entries of the matrix are exact, and rounding the
        /// others leaves an ellipse in a few of them at most.
        /// </summary>
        [Fact]
        public void PointsWithAThinMatrix_AreRefused()
        {
            var rnd = new Random(12);
            var e = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            double a01 = -(1 - Math.Pow(2, -21));
            int accepted = 0;
            for (int k = 0; k < 2000; ++k) {
                double x = rnd.NextDouble(), y = x + 1e-3 * rnd.NextDouble();
                double[] coeff = { x * x + 2 * a01 * x * y + y * y, -2 * (x + a01 * y), -2 * (a01 * x + y), 1, 2 * a01, 1 };
                if (e.FromCoefficients(coeff)) accepted++;
            }
            Assert.True(accepted <= 2, accepted + " accepted");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            var c0 = new Vector2d(10000, -20000);
            Vector2d center = s.Apply2d(c0);
            foreach (var axes in new Vector2d[] { new Vector2d(3e5, 1.5e5), new Vector2d(2e5, 2e5), new Vector2d(4e5, 20000) }) {
                Ellipse2d e0 = From(new Ellipse2d(c0, 30, axes.x, axes.y).ToCoefficients());
                Ellipse2d e = From(new Ellipse2d(center, 30 + s.Angle2d * MathUtil.Rad2Deg, s.Scale * axes.x, s.Scale * axes.y).ToCoefficients());
                if (s.IsExact) {
                    Assert.Equal(e0.Center, e.Center / s.Scale);
                    Assert.Equal(e0.Extent, e.Extent / s.Scale);
                    Assert.Equal(e0.Axis0, e.Axis0);
                }
                // the terms of the equation are as large as (distance from the origin / short half axis)^2, and so is their rounding
                double shortAxis = s.Scale * axes.y, longAxis = s.Scale * axes.x;
                double size = center.LengthSquared + longAxis * longAxis;
                double tol = 100 * MathUtil.Epsilon * size / (shortAxis * shortAxis);
                Assert.True(tol < 0.02, "the case tests nothing");
                AssertRelative(longAxis, e.Extent.x, tol, "long half axis");
                AssertRelative(shortAxis, e.Extent.y, tol, "short half axis");
                Assert.True(e.Center.Distance(center) <= tol * longAxis, $"center {e.Center}");
            }
        }
    }
}
