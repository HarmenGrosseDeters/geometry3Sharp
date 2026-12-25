using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class Circle2dBugHuntTests
    {
        [Fact]
        public void SampleArcLength_ZeroRadiusCircle_ReturnsCenterNotNaN()
        {
            // Degenerate zero-radius circles are produced by ContMinCircle2 (single/coincident points)
            // and QuadraticFit2.FitCircle2, and CurveSampler2.SampleArcLen calls SampleArcLength(0) and SampleArcLength(1)
            // when ArcLength < MathUtil.ZeroTolerance.
            Vector2d center = new Vector2d(3.0, 4.0);
            Circle2d circle = new Circle2d(center, 0.0);

            Assert.Equal(0.0, circle.ArcLength);
            Assert.Equal(center, circle.SampleT(0.0));

            Vector2d p0 = circle.SampleArcLength(0.0);
            Vector2d p1 = circle.SampleArcLength(1.0);

            Assert.False(double.IsNaN(p0.x) || double.IsInfinity(p0.x) || double.IsNaN(p0.y) || double.IsInfinity(p0.y),
                string.Format("SampleArcLength(0) returned non-finite ({0}, {1}) instead of Center ({2}, {3})", p0.x, p0.y, center.x, center.y));
            Assert.Equal(center.x, p0.x, 12);
            Assert.Equal(center.y, p0.y, 12);

            Assert.False(double.IsNaN(p1.x) || double.IsInfinity(p1.x) || double.IsNaN(p1.y) || double.IsInfinity(p1.y),
                string.Format("SampleArcLength(1) returned non-finite ({0}, {1}) instead of Center ({2}, {3})", p1.x, p1.y, center.x, center.y));
            Assert.Equal(center.x, p1.x, 12);
            Assert.Equal(center.y, p1.y, 12);
        }

        [Fact]
        public void Transform_UniformNegativeScale_PreservesNonNegativeRadiusAndCircleInvariants()
        {
            // Uniform negative scale (-2, -2) is a circle-preserving, orientation-preserving similarity
            // (180-degree rotation + uniform scale by 2; ScaleIsUniform is true, det = +4 > 0).
            // Every point on the circle centered at (3, 4) with radius 5 maps to distance 10 from (-6, -8).
            Circle2d circle = new Circle2d(new Vector2d(3.0, 4.0), 5.0);
            TransformSequence2 xform = new TransformSequence2().Scale(new Vector2d(-2.0, -2.0));

            circle.Transform(xform);

            Assert.Equal(-6.0, circle.Center.x, 12);
            Assert.Equal(-8.0, circle.Center.y, 12);
            Assert.False(circle.IsReversed);

            Assert.Equal(10.0, circle.Radius, 12);
            Assert.Equal(20.0 * Math.PI, circle.ArcLength, 10);
            Assert.Equal(20.0 * Math.PI, circle.Circumference, 10);
            Assert.Equal(20.0, circle.Diameter, 12);
            Assert.Equal(0.1, circle.Curvature, 12);
            Assert.Equal(0.1, circle.SignedCurvature, 12);

            AxisAlignedBox2d bounds = circle.Bounds;
            Assert.Equal(20.0, bounds.Width, 12);
            Assert.Equal(20.0, bounds.Height, 12);

            Vector2d onCircle = new Vector2d(4.0, -8.0); // distance 10 from (-6, -8)
            Assert.Equal(0.0, circle.Distance(onCircle), 12);
            Assert.Equal(-10.0, circle.SignedDistance(circle.Center), 12);

            // TangentT must agree with the direction of increasing SampleT(t), and SampleArcLength must agree with SampleT.
            double eps = 1e-6;
            Vector2d fdTangent = (circle.SampleT(0.25 + eps) - circle.SampleT(0.25 - eps)).Normalized;
            Vector2d reportedTangent = circle.TangentT(0.25);
            Assert.True(fdTangent.Dot(reportedTangent) > 0.999,
                string.Format("TangentT(0.25) = ({0}, {1}) opposes SampleT derivative ({2}, {3})",
                    reportedTangent.x, reportedTangent.y, fdTangent.x, fdTangent.y));

            Vector2d byT = circle.SampleT(0.25);
            Vector2d byArc = circle.SampleArcLength(0.25 * circle.ArcLength);
            Assert.Equal(byT.x, byArc.x, 10);
            Assert.Equal(byT.y, byArc.y, 10);
        }

        [Fact]
        public void Transform_SmallMirrorScaleAndLargeTranslation_FlipsOrientation()
        {
            // Circle of radius 1e8 at the origin mapped by a mirroring similarity (scale (1e-8, -1e-8),
            // then translated to (1e9, 1e9)) becomes a well-resolved radius-1 clockwise circle at (1e9, 1e9).
            // All coordinates are <= 1e9 and all scales/sizes are in [1e-8, 1e8].
            Circle2d circle = new Circle2d(Vector2d.Zero, 1e8);
            TransformSequence2 xform = new TransformSequence2()
                .Scale(new Vector2d(1e-8, -1e-8))
                .Translation(1e9, 1e9);

            Vector2d mappedQuarter = xform.TransformP(circle.SampleT(0.25)); // (0, 1e8) -> (1e9, 1e9 - 1)

            circle.Transform(xform);

            Assert.Equal(1e9, circle.Center.x, 6);
            Assert.Equal(1e9, circle.Center.y, 6);
            Assert.Equal(1.0, circle.Radius, 12);
            Assert.True(circle.IsReversed,
                "Mirroring transform (det = -1e-16 < 0) should flip IsReversed from false to true.");

            Vector2d quarterAfter = circle.SampleT(0.25);
            Assert.Equal(mappedQuarter.x, quarterAfter.x, 6);
            Assert.Equal(mappedQuarter.y, quarterAfter.y, 6);
        }
    }
}
