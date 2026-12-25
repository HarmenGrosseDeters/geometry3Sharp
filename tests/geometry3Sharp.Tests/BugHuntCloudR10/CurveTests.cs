using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR10
{
    public class CurveTests
    {
        static Vector2d V(double x, double y) { return new Vector2d(x, y); }

        // BaseCurve2: "If you are interested in only a subinterval of the actual domain of the curve, you may set that subinterval with
        // SetTimeInterval". AutoSample: "An open curve gets its two ends." The line from (0,0) to (4,0) has on [0, 0.5] the ends (0,0) and (2,0).
        [Fact]
        public void AutoSample_NurbsOnASubinterval()
        {
            var c = new NURBSCurve2(2, new[] { V(0, 0), V(4, 0) }, new double[] { 1, 1 }, 1, false, true);
            c.SetTimeInterval(0, 0.5);
            List<Vector2d> v = CurveSampler2.AutoSample(c, 0.5, 0.1).AsVector2d().ToList();
            Assert.True(v[0].Distance(V(0, 0)) < 1e-9, "start " + v[0]);
            Assert.True(v[v.Count - 1].Distance(V(2, 0)) < 1e-9, "end " + v[v.Count - 1]);
        }

        // A sample of a curve is a point of the curve: on the segment (0,0)-(4,0) y = 0 and 0 <= x <= 4.
        [Fact]
        public void SampleT_OneSample_IsAPointOfTheCurve()
        {
            Vector2d p = CurveSampler2.SampleT(new Segment2d(V(0, 0), V(4, 0)), 1)[0];
            Assert.True(Math.Abs(p.y) < 1e-9 && p.x >= -1e-9 && p.x <= 4 + 1e-9, p.ToString());
        }

        // AutoSample: "A closed curve does not repeat its first point, and gets at least three points at any spacing." A circle is closed.
        [Fact]
        public void AutoSample_CircleOfRadiusZero_HasThreePoints()
        {
            Assert.True(CurveSampler2.AutoSample(new Circle2d(V(3, 4), 0), 0.5, 0.5).Count >= 3);
        }

        // The tangent of a curve by arc length has the length 1. Right angle (0,0,0), (1,0,0), (1,1,0), middle of the second side.
        [Fact]
        public void SampledArcLengthParam_Tangent_HasUnitLength()
        {
            var p = new SampledArcLengthParam(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) });
            Assert.Equal(1.0, p.Sample(1.5).tangent.Length, 9);
        }

        // Zigzag (0,0), (1,0), (0,1), (1,-1), middle of the second side: the curve runs along (-1,1)/sqrt(2).
        [Fact]
        public void SampledArcLengthParam2d_Tangent_IsNotZero()
        {
            var p = new SampledArcLengthParam2d(new[] { V(0, 0), V(1, 0), V(0, 1), V(1, -1) });
            Assert.Equal(1.0, p.Sample(1 + 0.5 * Math.Sqrt(2)).tangent.Length, 9);
        }

        // One point is accepted by the constructor, and ArcLength is 0. The position at arc length 0 is that point.
        [Fact]
        public void SampledArcLengthParam_OnePoint()
        {
            var a = new Vector3d(3, 4, 5);
            var p = new SampledArcLengthParam(new[] { a });
            Assert.Equal(0.0, p.ArcLength);
            Assert.Equal(a, p.Sample(0).position);
        }

        // nCountHint is a hint: (0,0,0) to (3,4,0) has the length 5, whatever count the caller expected.
        [Fact]
        public void SampledArcLengthParam_LargeCountHint()
        {
            Assert.Equal(5.0, new SampledArcLengthParam(new[] { new Vector3d(0, 0, 0), new Vector3d(3, 4, 0) }, 4).ArcLength, 12);
        }

        // BSplineBasis: "the knots array must have n-d-1 nondecreasing elements in the interval [0,1]". Knots 0 0 0 1 1, degree 1: on [0,1)
        // B0 = 0, B1 = 1-t, B2 = t. The curve starts at control point 1, the basis functions sum to 1.
        [Fact]
        public void NURBSCurve2_InteriorKnotAtZero_StartOfTheCurve()
        {
            var c = new NURBSCurve2(3, new[] { V(0, 0), V(1, 0), V(2, 0) }, new double[] { 1, 1, 1 }, 1, false, new[] { 0.0 });
            Assert.True(c.GetPosition(0).Distance(V(1, 0)) < 1e-12, c.GetPosition(0).ToString());
        }

        // The other end: knots 0 0 1 1 1, B0 = 1-t, B1 = t, B2 = 0. The curve ends at control point 1.
        [Fact]
        public void NURBSCurve2_InteriorKnotAtOne_EndOfTheCurve()
        {
            var c = new NURBSCurve2(3, new[] { V(0, 0), V(1, 0), V(2, 0) }, new double[] { 1, 1, 1 }, 1, false, new[] { 1.0 });
            Assert.True(c.GetPosition(1).Distance(V(1, 0)) < 1e-12, c.GetPosition(1).ToString());
        }

        // GetKey: "Periodic splines wrap to [0,1)". t = 0.3 - 3*0.1 = -2^-54 is rounding noise at 0. The closed unit square runs through 4 sides in
        // t = 0..1, so its speed is 4 on both sides of t = 0.
        [Fact]
        public void NURBSCurve2_Periodic_JustBelowZero()
        {
            var c = new NURBSCurve2(4, new[] { V(0, 0), V(1, 0), V(1, 1), V(0, 1) }, new double[] { 1, 1, 1, 1 }, 1, true, false);
            Assert.Equal(4.0, c.GetFirstDerivative(0.3 - 3 * 0.1).Length, 9);
        }

        // BSplineBasis: "you specify j with 0 <= j <= n-d-1", "it is required that knot[i] = 1, n+1 <= i <= n+d+1", with n+1 control points.
        // 4 control points, degree 2: knots 0 0 0 .5 1 1 1, one interior knot (j = 0). A call with j = 1 leaves knot[4] = 1, ignored or refused.
        [Fact]
        public void BSplineBasis_SetInteriorKnot_BehindTheLastOne()
        {
            var b = new BSplineBasis(4, 2, new[] { 0.5 }, true);
            Assert.Equal(1, b.InteriorKnotCount);
            try {
                b.SetInteriorKnot(1, 0.5);
            } catch (Exception) { }
            Assert.Equal(1.0, b.GetKnot(4));
        }

        // SetKnot: "direct access to all knots". Knots 0 0 .25 1 1, degree 1, t = 0.4: B0 = 0, B1 = 0.6/0.75 = 0.8, B2 = 0.15/0.75 = 0.2.
        // A refusal is right too.
        [Fact]
        public void BSplineBasis_SetKnot_OfAUniformBasis()
        {
            var b = new BSplineBasis(3, 1, true);
            try {
                b.SetKnot(2, 0.25);
            } catch (Exception) {
                return;
            }
            int lo = 0, hi = 0;
            b.Compute(0.4, 0, ref lo, ref hi);
            Assert.Equal(1, lo);
            Assert.Equal(0.8, b.GetD0(1), 12);
            Assert.Equal(0.2, b.GetD0(2), 12);
        }

        // FromCoefficients: "construct C, U[i], and e[i] from the quadratic equation", with U[0] and U[1] "both unit-length vectors". The
        // coefficients are those that ToCoefficients() gives for a circle of radius 4.3145478509211.
        [Fact]
        public void Ellipse2d_FromCoefficients_OfACircle_HasUnitAxes()
        {
            const double R = 4.3145478509211;
            double[] coeff = new Ellipse2d(Vector2d.Zero, 0, R, R).ToCoefficients();
            var e = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            Assert.True(e.FromCoefficients(coeff));
            Assert.Equal(1.0, e.Axis0.Length, 9);
            Assert.Equal(R, e.SampleT(0).Length, 9);
        }

        // FromCoefficients: "The return value is 'true' if and only if the input coefficients represent an ellipse." x^2 + y^2 = 1e-10 is the
        // circle of radius 1e-5.
        [Fact]
        public void Ellipse2d_FromCoefficients_SmallCircle()
        {
            var e = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            Assert.True(e.FromCoefficients(new double[] { -1e-10, 0, 0, 1, 0, 1 }));
            Assert.Equal(1.0, e.Extent.x / 1e-5, 9);
        }

        // x^2 + 1e16 y^2 = 1e14 has the half axes 1e7 and 0.1. All coefficients are exact.
        [Fact]
        public void Ellipse2d_FromCoefficients_LongThinEllipse()
        {
            var e = new Ellipse2d(Vector2d.Zero, 0, 1, 1);
            Assert.True(e.FromCoefficients(new double[] { -1e14, 0, 0, 1, 0, 1e16 }));
            Assert.Equal(1.0, e.Extent.x / 1e7, 9);
        }

        // ArcRadius: "arclength in either direction along curve, from handle, over which deformation falls off". Closed unit square, handle at
        // vertex 0: vertices 1 and 3 are both at arc length 1, weight (1-(1/1.5)^2)^3 = 125/729.
        [Fact]
        public void ArcLengthSoftTranslation_ClosedCurve_BothDirections()
        {
            var c = new DCurve3(new List<Vector3d>() { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) }, true);
            var d = new ArcLengthSoftTranslation() { Curve = c, Handle = Vector3d.Zero, ArcRadius = 1.5 };
            d.BeginDeformation();
            d.UpdateDeformation(new Vector3d(0, 0, 1));
            Assert.Equal(125.0 / 729.0, c[1].z, 12);
            Assert.Equal(125.0 / 729.0, c[3].z, 12);
        }

        // Smoothing moves a vertex towards the middle of its neighbours. On a straight curve with even steps it is already there.
        [Fact]
        public void InPlaceIterativeCurveSmooth_StraightCurve_Stays()
        {
            var c = new DCurve3(Enumerable.Range(0, 11).Select(i => new Vector3d(1e7 + i, 0, 0)).ToList(), false);
            new InPlaceIterativeCurveSmooth(c, 0.35f).UpdateDeformation(1);
            for (int i = 0; i < 11; ++i)
                Assert.True(Math.Abs(c[i].x - 1e7 - i) < 1e-6, "vertex " + i + " moved by " + (c[i].x - 1e7 - i));
        }

        // SculptCurveMove.Apply: "returns max edge length of moved vertices, after deformation". The whole curve moves by (0,5,0), all edges keep
        // the length 1.
        [Fact]
        public void SculptCurveMove_EdgeLengths_AfterTheDeformation()
        {
            var c = new DCurve3(Enumerable.Range(0, 3).Select(i => new Vector3d(i, 0, 0)).ToList(), false);
            var m = new SculptCurveMove() { Curve = c, Radius = 10, WeightFunc = (d, r) => 1.0 };
            m.BeginDeformation(new Frame3f(new Vector3d(1, 0, 0)));
            var info = m.UpdateDeformation(new Frame3f(new Vector3d(1, 5, 0)));
            Assert.Equal(1.0, info.maxEdgeLenSqr, 9);
        }

        // The same promise for a closed triangle. Only vertex 0 moves, to (0,-3,0): its edges to (1,0,0) and (0,1,0) have the squared lengths
        // 10 and 16.
        [Fact]
        public void SculptCurveMove_ClosedCurve_EdgeLengths()
        {
            var c = new DCurve3(new List<Vector3d>() { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0) }, true);
            var m = new SculptCurveMove() { Curve = c, Radius = 0.5 };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            Assert.Equal(16.0, m.UpdateDeformation(new Frame3f(new Vector3d(0, -3, 0))).maxEdgeLenSqr, 9);
        }

        // The brush is 100 away from the curve: nothing changes, and a squared length is not negative.
        [Fact]
        public void SculptCurveMove_NoVertexInTheBrush()
        {
            var c = new DCurve3(Enumerable.Range(0, 3).Select(i => new Vector3d(i, 0, 0)).ToList(), false);
            var m = new SculptCurveMove() { Curve = c, Radius = 0.5 };
            m.BeginDeformation(new Frame3f(new Vector3d(0, 100, 0)));
            var info = m.UpdateDeformation(new Frame3f(new Vector3d(0, 101, 0)));
            Assert.True(info.bNoChange);
            Assert.True(info.maxEdgeLenSqr >= 0, info.maxEdgeLenSqr.ToString());
        }

        // Apply: "if we did not move brush far enough, don't do anything". 1000 steps of 0.00005 move the brush by 0.05.
        [Fact]
        public void SculptCurveMove_ManySmallSteps()
        {
            var c = new DCurve3(Enumerable.Range(0, 3).Select(i => new Vector3d(i, 0, 0)).ToList(), false);
            var m = new SculptCurveMove() { Curve = c, Radius = 0.5 };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            for (int k = 1; k <= 1000; ++k)
                m.UpdateDeformation(new Frame3f(new Vector3d(0, k * 0.00005, 0)));
            Assert.InRange(c[0].y, 0.04, 0.06);
        }

        static DCurve3 LineX(int n, bool closed)
        {
            return new DCurve3(Enumerable.Range(0, n).Select(i => new Vector3d(i, 0, 0)).ToList(), closed);
        }

        // "Solve in each dimension can be disabled using .SolveX/Y/Z". Solve() takes SolveMultipleRHS from 10000 vertices on, SolveMultipleCG below.
        // Both ends are moved to y = 1 and x + 7: with SolveX = false x stays.
        [Fact]
        public void LaplacianCurveDeformer_SolveX_IsRespectedByBothSolvers()
        {
            for (int k = 0; k < 2; ++k) {
                var d = new LaplacianCurveDeformer(LineX(3, false)) { SolveX = false };
                d.SetConstraint(0, new Vector3d(7, 1, 0), 1);
                d.SetConstraint(2, new Vector3d(9, 1, 0), 1);
                var r = new Vector3d[3];
                Assert.True(k == 0 ? d.SolveMultipleCG(r) : d.SolveMultipleRHS(r));
                for (int i = 0; i < 3; ++i) {
                    Assert.Equal(1.0, r[i].y, 6);
                    Assert.True(Math.Abs(r[i].x - i) < 1e-6, "solver " + k + ": x of vertex " + i + " is " + r[i].x);
                }
            }
        }

        // A Laplacian maps constants to 0, so one moved vertex moves the whole curve by the same vector, here (0,0,1). Closed curve of two vertices.
        [Fact]
        public void LaplacianCurveDeformer_ClosedCurveOfTwoVertices_Translates()
        {
            DCurve3 c = LineX(2, true);
            var d = new LaplacianCurveDeformer(c);
            d.SetConstraint(0, new Vector3d(0, 0, 1), 1);
            Assert.True(d.SolveAndUpdateCurve());
            Assert.Equal(1.0, c[0].z, 6);
            Assert.Equal(1.0, c[1].z, 6);
        }

        // One vertex has no neighbour and goes to its constraint.
        [Fact]
        public void LaplacianCurveDeformer_OneVertex_GoesToItsConstraint()
        {
            var c = new DCurve3(new List<Vector3d>() { new Vector3d(1, 2, 3) }, false);
            var d = new LaplacianCurveDeformer(c);
            d.SetConstraint(0, new Vector3d(4, 5, 6), 1);
            Assert.True(d.SolveAndUpdateCurve());
            Assert.True(c[0].Distance(new Vector3d(4, 5, 6)) < 1e-6);
        }

        // UseSoftConstraintNormalEquations = false solves (L + W) x = L p + W t. p = (0,1), t = (0,3), weights 3: x = (0.4, 2.6).
        [Fact]
        public void LaplacianCurveDeformer_NormalEquationsSwitchedOffAfterASolve()
        {
            var d = new LaplacianCurveDeformer(LineX(2, false));
            var r = new Vector3d[2];
            Assert.True(d.Solve(r));
            d.UseSoftConstraintNormalEquations = false;
            d.SetConstraint(0, new Vector3d(0, 0, 0), 3);
            d.SetConstraint(1, new Vector3d(3, 0, 0), 3);
            Assert.True(d.Solve(r));
            Assert.Equal(0.4, r[0].x, 6);
            Assert.Equal(2.6, r[1].x, 6);
        }
    }
}
