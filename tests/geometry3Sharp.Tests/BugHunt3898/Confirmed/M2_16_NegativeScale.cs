using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_16_NegativeScale
    {
        // A curve transformed by T passes through T(p) for each of its points p at the same t, and a mirror image or a half turn is as long as the
        // original. Scale(-1,-1) is uniform and Scale(-1,1) is the mirror image that Arc2d.Transform and Circle2d.Transform handle.
        [Theory]
        [InlineData(-1, -1)]
        [InlineData(-1, 1)]
        public void Transform_ByANegativeScale_MapsThePointsAndKeepsTheLength(double sx, double sy)
        {
            var xform = new TransformSequence2().Scale(new Vector2d(sx, sy));
            var seq = new ParametricCurveSequence2(new IParametricCurve2d[] {
                new Segment2d(new Vector2d(0, 0), new Vector2d(3, 0)), new Segment2d(new Vector2d(3, 0), new Vector2d(3, 1)) });
            Vector2d start = xform.TransformP(seq.SampleT(0)), end = xform.TransformP(seq.SampleT(2));
            seq.Transform(xform);
            Assert.Equal(4.0, seq.ArcLength, 12);
            Assert.True(seq.SampleT(0).Distance(start) < 1e-12, $"start {seq.SampleT(0)}, expected {start}");
            Assert.True(seq.SampleT(2).Distance(end) < 1e-12, $"end {seq.SampleT(2)}, expected {end}");
        }

        [Theory]
        [InlineData(-1, -1)]
        [InlineData(-1, 1)]
        public void Transform_ByANegativeScale_KeepsThePerimeterOfACircle(double sx, double sy)
        {
            var solid = new PlanarSolid2d();
            solid.SetOuter(new Circle2d(new Vector2d(5, 0), 1), false);
            solid.Outer.Transform(new TransformSequence2().Scale(new Vector2d(sx, sy)));
            Assert.Equal(2 * Math.PI, solid.Perimeter, 12);
        }
    }
}
