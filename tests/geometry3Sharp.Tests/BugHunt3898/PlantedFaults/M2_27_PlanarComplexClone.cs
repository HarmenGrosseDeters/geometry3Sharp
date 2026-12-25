using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_27_PlanarComplexClone
    {
        // PlanarComplex.Clone copies the complex; the loops of the copy are closed curves like those of the original.
        [Fact]
        public void Clone_LoopsStayClosedCurves()
        {
            var c = new PlanarComplex();
            c.Add(CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 2, 2)));
            Assert.All(c.LoopsItr(), l => Assert.True(l.source.IsClosed));
            Assert.All(c.Clone().LoopsItr(), l => Assert.True(l.source.IsClosed));
        }

        // Adding the clone of a closed outline gives a loop, not an open curve.
        [Fact]
        public void Add_OfAClonedOutline_IsALoop()
        {
            IParametricCurve2d outline = CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 2, 2));
            var c = new PlanarComplex();
            c.Add(outline.Clone());
            Assert.Single(c.LoopsItr());
        }
    }
}
