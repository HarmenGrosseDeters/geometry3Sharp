using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshInsertPolygon and MeshInsertUVPolyCurve with inputs that used to throw: points on edges of the mesh that
    // the rounded location test put outside every triangle, repeated points, and holes without area
    public class MeshInsertDegenerateInputTests
    {
        static Vector2d[] Ring(params double[] xy) =>
            Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();

        // the polygon moved to the middle of a rectangle a tenth of its diagonal larger on each side
        static (bool ok, double area) Insert(Vector2d[] outer, params Vector2d[][] holes)
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(outer));
            foreach (var hole in holes)
                polygon.AddHole(new Polygon2d(hole), false, false);
            AxisAlignedBox2d bounds = polygon.Bounds, rectangle = bounds;
            rectangle.Expand(0.1 * bounds.DiagonalLength);
            DMesh3 mesh = new TrivialRectGenerator { Width = (float)rectangle.Width, Height = (float)rectangle.Height,
                IndicesMap = new Index2i(1, 2) }.Generate().MakeDMesh();
            polygon.Translate(-bounds.Center);
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };
            bool ok = insert.Insert();
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            return (ok, ok ? insert.InteriorTriangles.Sum(t => mesh.GetTriArea(t)) : 0);
        }

        // corners of these turned rectangles lie on the diagonal of the meshed rectangle
        [Theory]
        [InlineData(9, 6, 3, 1, 5, 4, 1.52689718418753)]
        [InlineData(10, 10, 6, 3, 8, 4, 2.0361338622334637)]
        [InlineData(9, 9, 4, 2, 7, 4, 4.818576284110133)]
        [InlineData(4, 4, 1, 1, 2, 2, 4.149123658935163)]
        [InlineData(5, 10, 1, 8, 3, 9, 1.8727266734206307)]
        public void TurnedRectangleWithAHole_IsCut(double w, double h, double x0, double y0, double x1, double y1, double angle)
        {
            Vector2d[] Turned(params double[] xy) => Ring(xy).Select(p => new Vector2d(
                Math.Cos(angle) * p.x - Math.Sin(angle) * p.y, Math.Sin(angle) * p.x + Math.Cos(angle) * p.y)).ToArray();

            var result = Insert(Turned(0, 0, w, 0, w, h, 0, h), Turned(x0, y0, x0, y1, x1, y1, x1, y0));

            Assert.True(result.ok);
            Assert.Equal(w * h - (x1 - x0) * (y1 - y0), result.area, 9);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1e-13)]
        [InlineData(1e-9)]
        public void RingThatRepeatsItsFirstPointAtTheEnd_IsCut(double off)
        {
            var result = Insert(Ring(0, 0, 1, 0, 1, 1, 0, 1, off, 0));
            Assert.True(result.ok);
            Assert.Equal(1, result.area, 6);

            result = Insert(Ring(0, 0, 4, 0, 4, 4, 0, 4), Ring(1, 1, 1, 2, 2, 2, 2, 1, 1 + off, 1));
            Assert.True(result.ok);
            Assert.Equal(15, result.area, 6);
        }

        [Fact]
        public void HoleOfThreePointsInALine_LeavesTheWholePolygon()
        {
            var result = Insert(Ring(0, 0, 4, 0, 4, 4, 0, 4), Ring(0.7, 1.3, 1, 1.6, 1.6, 2.2));
            Assert.True(result.ok);
            Assert.Equal(16, result.area, 9);
        }

        [Theory]
        [InlineData(0.3, 0.2)]
        [InlineData(1, 0)]
        [InlineData(-1.2, 0.9)]
        public void PathOfTwoEqualPoints_CutsNoEdge(double x, double y)
        {
            DMesh3 mesh = new GriddedRectGenerator { Width = 4, Height = 4, EdgeVertices = 5, IndicesMap = new Index2i(1, 2) }
                .Generate().MakeDMesh();
            var insert = new MeshInsertUVPolyCurve(mesh, new PolyLine2d(new[] { new Vector2d(x, y), new Vector2d(x, y) }));

            Assert.True(insert.Apply());

            Assert.Empty(insert.OnCutEdges);
            Assert.Empty(insert.Spans);
            Assert.Equal(new Vector2d(x, y), mesh.GetVertex(insert.CurveVertices[0]).xy);
            Assert.Equal(insert.CurveVertices[0], insert.CurveVertices[1]);
        }
    }
}
