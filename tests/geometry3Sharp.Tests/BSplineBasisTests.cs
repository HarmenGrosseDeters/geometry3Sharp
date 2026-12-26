using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> BSplineBasis (#3930, wave R10): interior knots at the ends, the wrap of periodic splines, knots changed one by one. </summary>
    public class BSplineBasisTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);

        // the definition (Cox-de Boor, with 0/0 = 0), for t in the interval k: the derivative of the given order of the basis function i of degree p
        static double Reference(double[] u, int k, int i, int p, double t, int order)
        {
            if (p == 0) return (i == k && order == 0) ? 1 : 0;
            double l = u[i + p] - u[i], r = u[i + p + 1] - u[i + 1];
            if (order > 0)
                return (l > 0 ? p / l * Reference(u, k, i, p - 1, t, order - 1) : 0) - (r > 0 ? p / r * Reference(u, k, i + 1, p - 1, t, order - 1) : 0);
            return (l > 0 ? (t - u[i]) / l * Reference(u, k, i, p - 1, t, 0) : 0) + (r > 0 ? (u[i + p + 1] - t) / r * Reference(u, k, i + 1, p - 1, t, 0) : 0);
        }

        // the interval of t in [0,1], one with a length: the last that starts at or before t, for t = 1 the last that starts before 1
        static int Interval(double[] u, int degree, int points, double t)
        {
            int k = Enumerable.Range(degree, points - degree).Last(i => u[i] < u[i + 1] && (u[i] <= t && u[i] < 1));
            return k;
        }

        static void AssertBasis(BSplineBasis b, double t, string what)
        {
            int n = b.GetNumCtrlPoints(), d = b.GetDegree(), lo = -1, hi = -1;
            double[] u = Enumerable.Range(0, b.KnotCount).Select(b.GetKnot).ToArray();
            int k = Interval(u, d, n, t);
            b.Compute(t, 3, ref lo, ref hi);
            Assert.True(lo == k - d && hi == k, $"{what} t {t}: {lo} {hi}, interval {k}");
            Assert.Equal(1.0, Enumerable.Range(lo, d + 1).Sum(b.GetD0), 12);
            double min = Enumerable.Range(d, n - d).Select(i => u[i + 1] - u[i]).Where(l => l > 0).Min();
            for (int i = lo; i <= hi; ++i) {
                double[] got = { b.GetD0(i), b.GetD1(i), b.GetD2(i), b.GetD3(i) };
                for (int order = 0; order < 4; ++order) {
                    double expected = Reference(u, k, i, d, t, order), tol = 1e-12 * Math.Pow(d / min, order);
                    Assert.True(Math.Abs(got[order] - expected) <= tol, $"{what} t {t} i {i} order {order}: {got[order]} {expected}");
                }
            }
        }

        /// <summary>
        /// "the knots array must have n-d-1 nondecreasing elements in the interval [0,1]": with knots at 0 and 1, inside repeated ones too, the
        /// functions and three derivatives are those of the definition, also at both ends.
        /// </summary>
        [Fact]
        public void InteriorKnotsAtTheEnds_MatchTheDefinition()
        {
            var rnd = new Random(4);
            for (int k = 0; k < 4000; ++k) {
                int d = 1 + rnd.Next(4), n = d + 1 + rnd.Next(6);
                double[] interior = Enumerable.Range(0, n - d - 1).Select(i => Math.Min(1, Math.Max(0, (rnd.Next(7) - 1) / 4.0))).OrderBy(x => x).ToArray();
                var b = new BSplineBasis(n, d, interior, true);
                string what = $"degree {d}, knots {string.Join(" ", interior)}";
                foreach (double t in new[] { -1, 0, 0.25, 0.5, rnd.NextDouble(), 1, 2 })
                    AssertBasis(b, Math.Min(1, Math.Max(0, t)), what);
                // all knots given directly
                AssertBasis(new BSplineBasis(n, d, Enumerable.Range(0, b.KnotCount).Select(b.GetKnot).ToArray(), false), k % 2, what);
            }
        }

        /// <summary> Degree 1 with the knots 0 0 0 1 1 starts at the second control point, with 0 0 1 1 1 it ends there; every sample is finite. </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void NURBSCurve2_InteriorKnotAtAnEnd(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d[] ctrl = new[] { V(0, 0), V(1, 2), V(3, 0) }.Select(s.Apply2d).ToArray();
            double tol = 100 * s.Scale * s.Resolution(3);
            var start = new NURBSCurve2(3, ctrl, new double[] { 1, 1, 1 }, 1, false, new[] { 0.0 });
            var end = new NURBSCurve2(3, ctrl, new double[] { 1, 1, 1 }, 1, false, new[] { 1.0 });
            Assert.True(start.GetPosition(0).Distance(ctrl[1]) <= tol && start.GetPosition(1).Distance(ctrl[2]) <= tol);
            Assert.True(end.GetPosition(0).Distance(ctrl[0]) <= tol && end.GetPosition(1).Distance(ctrl[1]) <= tol);
            Assert.True(start.GetFirstDerivative(0).Distance(ctrl[2] - ctrl[1]) <= tol);
            Assert.True(end.GetFirstDerivative(1).Distance(ctrl[1] - ctrl[0]) <= tol);
            Assert.True(end.GetPosition(0.5).Distance(0.5 * (ctrl[0] + ctrl[1])) <= tol);
        }

        /// <summary> "Periodic splines wrap to [0,1)": just below 0, where t - floor(t) rounds to 1, the closed square has its speed of 4. </summary>
        [Fact]
        public void Periodic_JustBelowZero_WrapsToZero()
        {
            var c = new NURBSCurve2(4, new[] { V(0, 0), V(1, 0), V(1, 1), V(0, 1) }, new double[] { 1, 1, 1, 1 }, 1, true, false);
            foreach (double t in new[] { 0.3 - 3 * 0.1, -1e-300, -1e-17, 0, 1, 2, -1, 0.1, 1.1, -0.9 }) {
                Assert.Equal(4.0, c.GetFirstDerivative(t).Length, 9);
                Assert.True(c.GetPosition(t).Distance(c.GetPosition(t - Math.Floor(t) == 1 ? 0 : t - Math.Floor(t))) < 1e-12);
            }
        }

        /// <summary> 4 control points of degree 2 have one interior knot: the index 1 is the end knot, which has to stay 1. </summary>
        [Fact]
        public void InteriorKnot_IndexBehindTheLastOne_IsRefused()
        {
            var b = new BSplineBasis(4, 2, new[] { 0.5 }, true);
            Assert.Equal(1, b.InteriorKnotCount);
            foreach (int j in new[] { -1, 1, 2 }) {
                Assert.ThrowsAny<Exception>(() => b.SetInteriorKnot(j, 0.5));
                Assert.ThrowsAny<Exception>(() => b.GetInteriorKnot(j));
            }
            Assert.Equal(new double[] { 0, 0, 0, 0.5, 1, 1, 1 }, Enumerable.Range(0, 7).Select(b.GetKnot));
            b.SetInteriorKnot(0, 0.25);
            Assert.Equal(0.25, b.GetInteriorKnot(0));
            AssertBasis(b, 0.4, "moved");
        }

        /// <summary> A knot of a uniform basis can be moved: the basis is that of the new knots, and no longer uniform. The same value changes nothing. </summary>
        [Fact]
        public void SetKnot_OfAUniformBasis_CountsInCompute()
        {
            var b = new BSplineBasis(5, 1, true);           // knots 0 0 .25 .5 .75 1 1
            b.SetKnot(3, 0.5);
            Assert.True(b.IsUniform());
            BSplineBasis copy = b.Clone();
            b.SetKnot(3, 0.3);
            Assert.False(b.IsUniform());
            Assert.True(copy.IsUniform() && copy.GetKnot(3) == 0.5);
            foreach (double t in new[] { 0, 0.1, 0.27, 0.3, 0.4, 0.6, 0.8, 1 }) {
                AssertBasis(b, t, "moved");
                AssertBasis(b.Clone(), t, "copy of moved");
                AssertBasis(copy, t, "uniform");
            }
        }
    }
}
