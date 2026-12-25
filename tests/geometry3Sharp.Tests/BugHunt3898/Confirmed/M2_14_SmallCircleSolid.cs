using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_14_SmallCircleSolid
    {
        // Convert: "Resample parametric solid into polygonal solid". A disc of radius 1 or a round hole in a plate is a solid of positive area at
        // any spacing, and a closed polygon needs at least three points. Circumference 2 pi, spacing 5 (coarser than half of it).
        static PlanarSolid2d PlateWithHole(bool plateCW)
        {
            var solid = new PlanarSolid2d();
            IParametricCurve2d outer = CurveUtils2.Convert(Polygon2d.MakeRectangle(Vector2d.Zero, 40, 40));
            if (plateCW) outer.Reverse();
            solid.SetOuter(outer, plateCW);
            solid.AddHole(new Circle2d(Vector2d.Zero, 1) { IsReversed = !plateCW });
            return solid;
        }

        [Fact]
        public void Convert_SmallDisc_HasArea()
        {
            var solid = new PlanarSolid2d();
            solid.SetOuter(new Circle2d(Vector2d.Zero, 1), false);
            GeneralPolygon2d poly = solid.Convert(5, 0.1, 0);
            Assert.True(poly.Outer.VertexCount >= 3 && poly.Area > 1, $"{poly.Outer.VertexCount} vertices, area {poly.Area}");
        }

        [Fact]
        public void Convert_SmallHoleInAClockwisePlate_IsKept()
        {
            GeneralPolygon2d poly = PlateWithHole(true).Convert(5, 0.1, 0);
            Assert.True(poly.HoleArea > 1, $"hole area {poly.HoleArea}");
        }

        [Fact]
        public void Convert_SmallHoleInACounterClockwisePlate_DoesNotThrow()
        {
            GeneralPolygon2d poly = PlateWithHole(false).Convert(5, 0.1, 0);
            Assert.True(poly.HoleArea > 1, $"hole area {poly.HoleArea}");
        }
    }
}
