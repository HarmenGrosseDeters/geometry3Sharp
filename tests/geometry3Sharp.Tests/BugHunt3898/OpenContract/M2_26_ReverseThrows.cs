using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M2_26_ReverseThrows
    {
        // NURBSCurve2.Reverse is not supported and throws. A sequence that cannot be reversed for that reason must still be
        // the connected curve that it was (a failed operation leaves the object as it was).
        [Fact]
        public void Reverse_WithANurbsPart_LeavesTheCurveAsItWas()
        {
            var nurbs = new NURBSCurve2(3, new[] { new Vector2d(1, 0), new Vector2d(2, 1), new Vector2d(3, 0) }, new[] { 1.0, 1.0, 1.0 }, 2, false, true);
            var seq = new ParametricCurveSequence2(new IParametricCurve2d[] { new Segment2d(Vector2d.Zero, new Vector2d(1, 0)), nurbs });
            Vector2d start = seq.SampleT(0);
            Assert.Throws<NotSupportedException>(() => seq.Reverse());
            Assert.True(seq.SampleT(0).Distance(start) < 1e-12, $"the curve now starts at {seq.SampleT(0)}");
        }
    }
}
