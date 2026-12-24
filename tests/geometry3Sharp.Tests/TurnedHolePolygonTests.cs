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

        static void Check(Vector2d[] outer, Vector2d[] hole, double area, double scale, string what)
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(outer));
            polygon.AddHole(new Polygon2d(hole.Reverse().ToArray()), false, false);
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
                Check(Box(0, 0, 4, 4).Select(Turn(degrees)).ToArray(), Box(1, 1, 2, 2).Select(Turn(degrees)).ToArray(),
                    15, 1, $"{degrees} degrees");
        }

        [Fact]
        public void RectanglesWithAlignedHoles_RandomTurns()
        {
            var random = new Random(1);
            for (int k = 0; k < 300; ++k) {
                int w = 4 * random.Next(1, 4), h = 4 * random.Next(1, 4);
                int x = 1 + random.Next(0, w - 3), y = 1 + random.Next(0, h - 3), dx = random.Next(1, 3), dy = random.Next(1, 3);
                var turn = Turn(360 * random.NextDouble());
                Check(Box(0, 0, w, h).Select(turn).ToArray(), Box(x, y, x + dx, y + dy).Select(turn).ToArray(),
                    w * h - dx * dy, 1, $"case {k}");
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void TurnedSquare_AllSimilarities2D(string name)
        {
            Similarity s = Similarity.ByName(name);
            Func<Vector2d, Vector2d> place = v => s.Apply2d(Turn(31)(v));
            Check(Box(0, 0, 4, 4).Select(place).ToArray(), Box(1, 1, 2, 2).Select(place).ToArray(), 15, s.Scale, name);
        }
    }
}
