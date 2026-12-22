using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Wrong results of 2D polygon operations, through the upstream API only, so that CI can also run these on the base
    /// library. The cases that need new members are in PolygonLoopFixesTests.
    /// </summary>
    public class PolygonWrongResultsTests
    {
        static List<Vector2d> Points(params double[] c) => new Polygon2d(c).Vertices.ToList();

        // trimming the whole length would leave a single place
        [Fact]
        public void PolyLine2d_Trim_WholeLength_Refused()
        {
            var line = new PolyLine2d(Points(0, 0, 0.5, 0, 1, 0).ToArray());
            Assert.False(line.Trim(0.5));
            Assert.Equal(Points(0, 0, 0.5, 0, 1, 0), line.Vertices);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void GeneralPolygon2d_Area_AfterMirrorAndReverse(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var outer = new Polygon2d(Points(0, 0, 4, 0, 4, 4, 0, 4).Select(s.Apply2d).ToArray());
            var hole = new Polygon2d(Points(1, 1, 1, 2, 2, 2, 2, 1).Select(s.Apply2d).ToArray());
            var solid = new GeneralPolygon2d(outer);
            solid.AddHole(hole);
            double area = 15 * s.Scale * s.Scale, tol = 1e-6 * area;
            Assert.Equal(area, solid.Area, tol);

            solid.Transform(p => new Vector2d(-p.x, p.y));
            Assert.Equal(area, solid.Area, tol);
            // the orientation check of AddHole sees the mirrored outer polygon
            var second = new Polygon2d(Points(2.5, 2.5, 2.5, 3, 3, 3, 3, 2.5).Select(s.Apply2d).Select(p => new Vector2d(-p.x, p.y)).ToArray());
            solid.AddHole(second);
            Assert.Equal(area - 0.25 * s.Scale * s.Scale, solid.Area, tol);

            solid.Outer.Reverse();
            foreach (var h in solid.Holes)
                h.Reverse();
            Assert.Equal(area - 0.25 * s.Scale * s.Scale, solid.Area, tol);
        }

        [Fact]
        public void PolyLine2d_Trim_Refusal_LeavesTheLine()
        {
            var line = new PolyLine2d(Points(0, 0, 2, 0).ToArray());
            Assert.False(line.Trim(1));
            Assert.Equal(Points(0, 0, 2, 0), line.Vertices);
            var view = line.Vertices;
            int stamp = line.Timestamp;
            Assert.True(line.Trim(0.5));
            Assert.NotEqual(stamp, line.Timestamp);
            Assert.Equal(Points(0.5, 0, 1.5, 0), view);
            Assert.Equal(Points(0.5, 0, 1.5, 0), line.Vertices);
        }

        // a repeated vertex on a straight edge: the two offset lines are parallel
        [Fact]
        public void PolyOffset_RepeatedVertexOnStraightEdge()
        {
            var poly = new Polygon2d(Points(0, 0, 1, 0, 1, 0, 2, 0, 2, 2, 0, 2).ToArray());
            poly.PolyOffset(0.5);
            Assert.Equal(9, poly.Area, 1e-5);
            Assert.All(poly.Vertices, v => Assert.True(Math.Abs(Math.Abs(v.x - 1) - 1.5) < 1e-9 || Math.Abs(Math.Abs(v.y - 1) - 1.5) < 1e-9));
        }
    }
}
