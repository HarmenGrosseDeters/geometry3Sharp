using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class GeneralPolygon2dOpenContractTests
    {
        private static Polygon2d MakeSquareCCW(double x0, double y0, double x1, double y1)
        {
            return new Polygon2d(new[] {
                new Vector2d(x0, y0),
                new Vector2d(x1, y0),
                new Vector2d(x1, y1),
                new Vector2d(x0, y1)
            });
        }

        [Fact]
        public void Duplicate_DefaultConstructedNullOuter_ReturnsCopyWithoutThrowing()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d();
            GeneralPolygon2d copy = gp.Duplicate();

            Assert.NotNull(copy);
            Assert.Null(copy.Outer);
            Assert.Empty(copy.Holes);
        }

        [Fact]
        public void AddHole_NullHoleWithChecksDisabled_Throws()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));

            Exception ex = Record.Exception(() => gp.AddHole(null, bCheckContainment: false, bCheckOrientation: false));
            Assert.True(ex != null,
                $"Expected AddHole(null, false, false) to throw, but it silently added null (Holes.Count={gp.Holes.Count}).");
        }

        [Fact]
        public void Area_HoleAddedWithCheckOrientationFalseSameWinding_SubtractsHoleArea()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10)); // area 100
            Polygon2d ccwHole = MakeSquareCCW(3, 3, 7, 7); // area 16, same winding as outer
            gp.AddHole(ccwHole, bCheckContainment: true, bCheckOrientation: false);

            Assert.False(gp.Contains(new Vector2d(5, 5)));
            Assert.Equal(16.0, gp.HoleArea, 10);
            Assert.True(Math.Abs(gp.Area - 84.0) < 1e-10,
                $"Expected Area = 84.0 (Outer.Area 100 - HoleArea 16) for same-winding hole added with bCheckOrientation=false, but got {gp.Area}.");
        }
    }
}
