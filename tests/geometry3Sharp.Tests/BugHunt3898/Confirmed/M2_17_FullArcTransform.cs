using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_17_FullArcTransform
    {
        // A translation keeps the length of a curve. An arc from 0 to 360 degrees has length 2 pi r.
        [Fact]
        public void Transform_FullArcTranslated_KeepsItsLength()
        {
            var seq = new ParametricCurveSequence2(new IParametricCurve2d[] { new Arc2d(Vector2d.Zero, 1, 0, 360) }, true);
            Assert.Equal(2 * Math.PI, seq.ArcLength, 9);
            seq.Transform(new TransformSequence2().Translation(10, 10));
            Assert.Equal(2 * Math.PI, seq.ArcLength, 9);
        }
    }
}
