using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R52 (QuadraticFit2.FitCircle2 on collinear points).
    /// </summary>
    public class QuadraticFit2CollinearTests
    {
        [Fact]
        public void CollinearPoints_ReturnsFiniteCircleAndPositiveError()
        {
            Vector2d[] horiz = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) };
            double errH = QuadraticFit2.FitCircle2(horiz, out Circle2d ch);
            Assert.True(ch.Center.IsFinite);
            Assert.True(MathUtil.IsFinite(ch.Radius));
            Assert.Equal(double.MaxValue, errH);
            Assert.Equal(Vector2d.Zero, ch.Center);
            Assert.Equal(0.0, ch.Radius);

            Vector2d[] vert = { new Vector2d(0, 0), new Vector2d(0, 1), new Vector2d(0, 2), new Vector2d(0, 3) };
            double errV = QuadraticFit2.FitCircle2(vert, out Circle2d cv);
            Assert.True(cv.Center.IsFinite);
            Assert.True(MathUtil.IsFinite(cv.Radius));
            Assert.True(errV > 0);

            // Coincident points yield a valid finite circle passing through the point (or fallback).
            Vector2d[] same = { new Vector2d(1, 2), new Vector2d(1, 2), new Vector2d(1, 2) };
            double errS = QuadraticFit2.FitCircle2(same, out Circle2d cs);
            Assert.True(cs.Center.IsFinite);
            Assert.True(MathUtil.IsFinite(cs.Radius));
            Assert.True(MathUtil.IsFinite(errS) && errS >= 0);
            if (errS < 1e-12) {
                Assert.True(Math.Abs(cs.Center.Distance(same[0]) - cs.Radius) < 1e-12);
            }

            // Near-collinear tiny perturbation: center is finite (~1e200) while center.LengthSquared overflows
            // so r == +Inf -> kills removing || !MathUtil.IsFinite(r).
            Vector2d[] nearCol = { new Vector2d(0, 0), new Vector2d(1, 1e-200), new Vector2d(2, 0), new Vector2d(3, 0) };
            double errNear = QuadraticFit2.FitCircle2(nearCol, out Circle2d cNear);
            Assert.True(cNear.Center.IsFinite);
            Assert.True(MathUtil.IsFinite(cNear.Radius));
            Assert.Equal(double.MaxValue, errNear);
            Assert.Equal(Vector2d.Zero, cNear.Center);
            Assert.Equal(0.0, cNear.Radius);
        }

        [Fact]
        public void OrdinaryCircle_UnchangedAndAccurate()
        {
            Vector2d center = new Vector2d(1.5, -2.25);
            double radius = 3.0;
            Vector2d[] pts = new Vector2d[8];
            for (int i = 0; i < 8; ++i) {
                double a = i * MathUtil.TwoPI / 8.0;
                pts[i] = center + radius * new Vector2d(Math.Cos(a), Math.Sin(a));
            }
            double err = QuadraticFit2.FitCircle2(pts, out Circle2d c);
            Assert.True(c.Center.IsFinite);
            Assert.True(MathUtil.IsFinite(c.Radius));
            Assert.True(err < 1e-12);
            Assert.True(c.Center.Distance(center) < 1e-12);
            Assert.Equal(radius, c.Radius, 12);
        }

        [Fact]
        public void CollinearPoints_PowerOfTwoScales_AlwaysFiniteAndPositiveError()
        {
            Vector2d[] baseLine = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) };
            foreach (int exp in new[] { -10, 0, 10 }) {
                double s = Math.Pow(2, exp);
                Vector2d[] scaled = baseLine.Select(p => s * p).ToArray();
                double err = QuadraticFit2.FitCircle2(scaled, out Circle2d c);
                Assert.True(c.Center.IsFinite);
                Assert.True(MathUtil.IsFinite(c.Radius));
                Assert.Equal(double.MaxValue, err);
                Assert.Equal(Vector2d.Zero, c.Center);
                Assert.Equal(0.0, c.Radius);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_CollinearPoints_AlwaysReturnFiniteCircle(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d[] baseLine = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) };
            Vector2d[] moved = baseLine.Select(s.Apply2d).ToArray();
            double err = QuadraticFit2.FitCircle2(moved, out Circle2d c);

            Assert.True(c.Center.IsFinite, $"{name}: non-finite center {c.Center}");
            Assert.True(MathUtil.IsFinite(c.Radius), $"{name}: non-finite radius {c.Radius}");
            Assert.True(MathUtil.IsFinite(err) && err >= 0, $"{name}: non-finite error {err}");
            if (s.IsExact) {
                Assert.Equal(double.MaxValue, err);
                Assert.Equal(Vector2d.Zero, c.Center);
                Assert.Equal(0.0, c.Radius);
            }
        }
    }
}
