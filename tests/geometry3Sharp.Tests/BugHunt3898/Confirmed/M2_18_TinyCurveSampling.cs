using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_18_TinyCurveSampling
    {
        // Samples of a curve lie on the curve, and the last sample of an open curve is its end. Here the curve is a
        // sequence that ends in a segment of 5e-9.
        [Fact]
        public void AutoSample_ShortLastSegment_EndsAtTheEndOfTheCurve()
        {
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(1, 0), c = new Vector2d(1, 5e-9);
            var seq = new ParametricCurveSequence2(new IParametricCurve2d[] { new Segment2d(a, b), new Segment2d(b, c) });
            VectorArray2d v = CurveSampler2.AutoSample(seq, 0.5, 0.5);
            Assert.True(v[v.Count - 1].Distance(c) < 1e-9, $"last sample {v[v.Count - 1]}");
        }

        [Fact]
        public void SampleArcLen_ShortSequence_DoesNotThrow()
        {
            var seq = new ParametricCurveSequence2(new IParametricCurve2d[] { new Segment2d(Vector2d.Zero, new Vector2d(5e-9, 0)) });
            VectorArray2d v = CurveSampler2.SampleArcLen(seq, 1e-9);
            Assert.True(v[v.Count - 1].Distance(new Vector2d(5e-9, 0)) < 1e-12);
        }
    }
}
