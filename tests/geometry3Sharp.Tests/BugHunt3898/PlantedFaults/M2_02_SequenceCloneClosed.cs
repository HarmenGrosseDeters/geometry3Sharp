using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_02_SequenceCloneClosed
    {
        // IParametricCurve2d.Clone returns a copy of the curve; a copy of a closed curve is closed (every other curve class keeps it).
        [Fact]
        public void Clone_KeepsIsClosed()
        {
            IParametricCurve2d seq = CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 2, 1));
            Assert.True(seq.IsClosed);
            Assert.True(seq.Clone().IsClosed);
        }
    }
}
