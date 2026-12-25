using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Known results of 2D transforms that differ in x and y, and of TransformSequence2.Append (#3930, R11). Only members that were there
    /// before the fix, so that these tests also run on the old library; all curve types and transforms are in CurveTransform2Tests.
    /// </summary>
    public class StretchedCurve2Tests
    {
        sealed class Move : ITransform2
        {
            public Vector2d move;
            public Vector2d TransformP(Vector2d p) => p + move;
            public Vector2d TransformN(Vector2d n) => n;
            public double TransformScalar(double s) => s;
        }

        static Vector2d V(double x, double y) => new Vector2d(x, y);

        [Fact]
        public void KnownResults()
        {
            // the ends (0,0) and (0,2) stay under a stretch in x
            var segment = new Segment2d(V(0, 0), V(0, 2));
            segment.Transform(new TransformSequence2().Scale(V(3, 1)));
            Assert.Equal(V(0, 0), segment.P0);
            Assert.Equal(V(0, 2), segment.P1);

            // half axes stay on their axes, which one is longer does not matter
            var ellipse = new Ellipse2d(V(1, 1), 0, 2, 3);
            ellipse.Transform(new TransformSequence2().Scale(V(6, 0.5)));
            Assert.Equal(V(6, 0.5), ellipse.Center);
            Assert.True(ellipse.Extent.EpsilonEqual(V(12, 1.5), 1e-14) && ellipse.Axis0.EpsilonEqual(V(1, 0), 1e-15) && ellipse.Axis1.EpsilonEqual(V(0, 1), 1e-15));
            Assert.Equal(Math.PI * 18, ellipse.Area, 12);

            // flat: the image of the ellipse is a segment run through there and back
            foreach (Vector2d scale in new[] { V(1, 0), V(0, 1), V(0, 0) }) {
                foreach (double angle in new[] { 0.0, 30, 90 }) {
                    var flat = new Ellipse2d(V(1, 1), angle, 2, 1);
                    var old = flat.Clone();
                    var flatten = new TransformSequence2().Scale(scale);
                    flat.Transform(flatten);
                    for (int i = 0; i < 10; ++i)
                        Assert.True(flat.SampleT(0.1 * i).Distance(flatten.TransformP(old.SampleT(0.1 * i))) < 1e-14);
                }
            }
            var press = new TransformSequence2().Scale(V(1, 0));
            var point = new Segment2d(V(0, 0), V(0, 2));
            point.Transform(press);
            Assert.True(point.P0 == point.P1 && point.Direction.IsNormalized);
        }

        [Fact]
        public void FromCoefficients_AfterAStretch_StartsAtAxis0()
        {
            var ellipse = new Ellipse2d(V(1, 1), 30, 2, 1);
            double[] coefficients = ellipse.ToCoefficients();
            ellipse.Transform(new TransformSequence2().Scale(V(1, 3)));
            Assert.True(ellipse.SampleT(0).Distance(ellipse.Center + ellipse.Extent.x * ellipse.Axis0) > 0.1);
            Assert.True(ellipse.FromCoefficients(coefficients));
            Assert.Equal(ellipse.Center + ellipse.Extent.x * ellipse.Axis0, ellipse.SampleT(0));
        }

        [Fact]
        public void Append_CopiesTheSequence()
        {
            var inner = new TransformSequence2().Translation(1, 0);
            var outer = new TransformSequence2().Append(inner);
            inner.Translation(10, 0);
            outer.Translation(0, 5);
            Assert.Equal(V(1, 5), outer.TransformP(Vector2d.Zero));

            // appended to itself: twice the same, not an endless loop
            var twice = new TransformSequence2().Scale(V(2, 2)).Translation(1, 0);
            twice.Append(twice);
            Assert.Equal(V(3, 0), twice.TransformP(Vector2d.Zero));
            Assert.Equal(4, twice.TransformScalar(1));

            // a transform of the user can't be copied
            var user = new Move() { move = V(1, 0) };
            var follows = new TransformSequence2().Append(user);
            user.move = V(2, 0);
            Assert.Equal(V(2, 0), follows.TransformP(Vector2d.Zero));
        }
    }
}
