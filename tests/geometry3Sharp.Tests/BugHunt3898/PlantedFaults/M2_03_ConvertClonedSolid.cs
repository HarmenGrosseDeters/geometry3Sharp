using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_03_ConvertClonedSolid
    {
        // A square drawn as four segments has four corners; a clone of its outline is the same square, so Convert gives a
        // polygon with the same number of vertices and no point twice in a row (a Polygon2d closes itself).
        [Fact]
        public void Convert_OfAClonedOutline_DoesNotRepeatTheFirstPoint()
        {
            IParametricCurve2d outline = CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 2, 2));
            var solid = new PlanarSolid2d();
            solid.SetOuter(outline.Clone(), false);
            Polygon2d p = solid.Convert(100, 1, 0).Outer;
            Assert.True(p[0].Distance(p[p.VertexCount - 1]) > 0.5, "first and last vertex are the same point");
        }

        // The same through the library's own caller: PlanarComplex.FindSolidRegions clones the source curves.
        [Fact]
        public void PlanarComplexSolids_HaveClosedOutlines()
        {
            var c = new PlanarComplex();
            c.Add(CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 2, 2)));
            var info = c.FindSolidRegions(0.0, true);
            Assert.Single(info.Solids);
            Assert.True(info.Solids[0].Outer.IsClosed);
        }
    }
}
