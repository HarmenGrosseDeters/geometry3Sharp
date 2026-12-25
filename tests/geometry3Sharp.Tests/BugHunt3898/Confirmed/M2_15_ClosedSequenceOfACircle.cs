using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_15_ClosedSequenceOfACircle
    {
        // A closed sequence whose only part is a circle is that circle. Its samples at the same spacing are a regular polygon,
        // so all sides, the closing one too, have the same length.
        [Fact]
        public void Convert_ClosedSequenceOfOneCircle_HasEqualSides()
        {
            var solid = new PlanarSolid2d();
            solid.SetOuter(new ParametricCurveSequence2(new IParametricCurve2d[] { new Circle2d(Vector2d.Zero, 1) }, true), false);
            Polygon2d p = solid.Convert(0.5, 0.1, 0).Outer;
            double[] sides = p.SegmentItr().Select(s => s.Length).ToArray();
            Assert.True(sides.Max() < 1.01 * sides.Min(), $"sides from {sides.Min()} to {sides.Max()}");
        }
    }
}
