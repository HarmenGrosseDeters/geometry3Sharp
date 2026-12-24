using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A vertex on an edge of the helper mesh could test outside both triangles beside that edge, and the triangulator threw
    /// (#3797: a square with a square hole, turned).
    /// </summary>
    public class TurnedHolePolygonTests
    {
        static Vector2d[] Box(double x0, double y0, double x1, double y1) =>
            new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) };

        // the other way round than the outer ring, starting at the same corner
        static Vector2d[] HoleBox(double x0, double y0, double x1, double y1) =>
            new[] { new Vector2d(x0, y0), new Vector2d(x0, y1), new Vector2d(x1, y1), new Vector2d(x1, y0) };

        static void Check(Vector2d[] outer, Vector2d[] hole, double area, double scale, string what)
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(outer));
            polygon.AddHole(new Polygon2d(hole), false, false);
            DMesh3 mesh = new TriangulatedPolygonGenerator { Polygon = polygon }.Generate().MakeDMesh();
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly), what);
            double got = mesh.TriangleIndices().Sum(t => mesh.GetTriArea(t)) / (scale * scale);
            Assert.True(Math.Abs(got - area) < 1e-6 * area, $"{what}: area {got}, not {area}");
            // the rim is the two rings and nothing else
            var loops = new MeshBoundaryLoops(mesh);
            Assert.True(loops.Loops.Count == 2, what);
            double rim = mesh.BoundaryEdgeIndices().Sum(e => {
                Index2i v = mesh.GetEdgeV(e);
                return mesh.GetVertex(v.a).Distance(mesh.GetVertex(v.b));
            }) / scale;
            double perimeter = (new Polygon2d(outer).Perimeter + new Polygon2d(hole).Perimeter) / scale;
            Assert.True(Math.Abs(rim - perimeter) < 1e-6 * perimeter, $"{what}: rim {rim}, not {perimeter}");
        }

        static Func<Vector2d, Vector2d> Turn(double degrees)
        {
            double a = degrees * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a);
            return v => new Vector2d(c * v.x - s * v.y, s * v.x + c * v.y);
        }

        [Fact]
        public void SquareWithHoleOnTheDiagonal_EveryDegree()
        {
            for (int degrees = 0; degrees < 360; ++degrees)
                Check(Box(0, 0, 4, 4).Select(Turn(degrees)).ToArray(), HoleBox(1, 1, 2, 2).Select(Turn(degrees)).ToArray(),
                    15, 1, $"{degrees} degrees");
        }

        [Fact]
        public void RectanglesWithAlignedHoles_RandomTurns()
        {
            var random = new Random(1);
            for (int k = 0; k < 600; ++k) {
                // the hole a unit inside a corner, so that its vertices line up with the rectangle's diagonals
                int w = 4 * random.Next(1, 4), h = random.Next(2) == 0 ? w : 4 * random.Next(1, 4);
                int d = random.Next(1, 3);
                var turn = Turn(360 * random.NextDouble());
                Check(Box(0, 0, w, h).Select(turn).ToArray(), HoleBox(1, 1, 1 + d, 1 + d).Select(turn).ToArray(),
                    w * h - d * d, 1, $"case {k}");
            }
        }

        [Fact]
        public void PointOnAnEdgeOrACorner_IsInTheClosedTriangle()
        {
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(4, 0), c = new Vector2d(0, 4);
            foreach (var p in new[] { a, b, c, new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2), new Vector2d(1, 1) }) {
                Assert.True(MeshInsertUVPolyCurve.InClosedTriangle(a, b, c, p), p.ToString());
                Assert.True(MeshInsertUVPolyCurve.InClosedTriangle(a, c, b, p), p.ToString());
            }
            // one rounding step beyond the edge
            Assert.False(MeshInsertUVPolyCurve.InClosedTriangle(a, b, c, new Vector2d(2, 2.0000000000000004)));
            Assert.False(MeshInsertUVPolyCurve.InClosedTriangle(a, b, c, new Vector2d(2, -double.Epsilon)));
            Assert.False(MeshInsertUVPolyCurve.InClosedTriangle(a, b, new Vector2d(2, 0), new Vector2d(1, 0)));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void TurnedSquare_AllSimilarities2D(string name)
        {
            Similarity s = Similarity.ByName(name);
            Func<Vector2d, Vector2d> place = v => s.Apply2d(Turn(31)(v));
            Check(Box(0, 0, 4, 4).Select(place).ToArray(), HoleBox(1, 1, 2, 2).Select(place).ToArray(), 15, s.Scale, name);
        }
    }
}
