using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshInsertPolygon never reports success for a wrong result: it gave the area of the whole mesh where a later ring
    /// split an edge of the outer ring.
    /// </summary>
    public class MeshInsertPolygonResultTests
    {
        static Vector2d[] Ring(params double[] xy) =>
            Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();

        static readonly Vector2d[] Square = Ring(-5, -5, 5, -5, 5, 5, -5, 5);

        static DMesh3 Rectangle(double side, int verticesPerSide, double opening = 0)
        {
            var grid = new GriddedRectGenerator { Width = (float)side, Height = (float)side, EdgeVertices = verticesPerSide,
                Clockwise = true, IndicesMap = new Index2i(1, 2) };
            DMesh3 mesh = grid.Generate().MakeDMesh();
            foreach (int t in mesh.TriangleIndices().Where(t => mesh.GetTriCentroid(t).xy.Length < opening).ToList())
                mesh.RemoveTriangle(t);
            return mesh;
        }

        static (bool ok, double area, MeshInsertPolygon insert) Insert(DMesh3 mesh, Vector2d[] outer, params Vector2d[][] holes)
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(outer));
            foreach (var hole in holes)
                polygon.AddHole(new Polygon2d(hole), false, false);
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };
            bool ok = insert.Insert();
            return (ok, ok ? insert.InteriorTriangles.Sum(t => mesh.GetTriArea(t)) : 0, insert);
        }

        [Theory]
        [InlineData(94, new double[] { -5, -2, -3, -2, -3, 1, -5, 1 })]    // shares a piece of the left side
        [InlineData(94, new double[] { -2, -5, 1, -5, 1, -3, -2, -3 })]    // shares a piece of the bottom
        [InlineData(97, new double[] { -5, -2, -3, -1, -5, 1 })]           // a triangle on a side
        [InlineData(96, new double[] { -5, -5, -3, -5, -3, -3, -5, -3 })]  // in a corner
        [InlineData(94, new double[] { -5, -1, -2, -3, -2, 1 })]           // touches a side at a point
        public void HoleThatTouchesTheOuterRing_GivesTheAreaBetweenThem(double area, double[] hole)
        {
            var result = Insert(Rectangle(14, 2), Square, Ring(hole));
            Assert.True(result.ok);
            Assert.Equal(area, result.area, 9);
            // the outer loop follows the pieces its edges were split into
            EdgeLoop outer = result.insert.OuterInsert.Loops[0];
            for (int i = 0; i < outer.VertexCount; ++i)
                Assert.Equal(outer.Edges[i], result.insert.Mesh.FindEdge(outer.Vertices[i], outer.Vertices[(i + 1) % outer.VertexCount]));
        }

        // a hole in the middle of a turned square: rounded segment ends must not turn the inside-outside test around
        [Fact]
        public void TurnedSquareHoleOnTheCentre_IsRight()
        {
            foreach (double d in new[] { 1.13002653, 3.58229757, 0.7, 4.3 }) {
                var result = Insert(Rectangle(14, 2), Square, Ring(-d, 0, 0, -d, d, 0, 0, d));
                Assert.True(result.ok);
                Assert.Equal(100 - 2 * d * d, result.area, 9);
            }
        }

        // holes that run over each other: a result that is not the outer ring without the holes is not reported as success
        [Fact]
        public void WrongResult_ReturnsFalse()
        {
            Assert.False(Insert(Rectangle(20, 2), Square, Ring(-3, -3, 1, -3, 1, 1, -3, 1), Ring(0, 0, 3, 0, 3, 3, 0, 3)).ok);
            Assert.False(Insert(Rectangle(20, 2), Square, Ring(-3, -3, 0, -3, 0, 0, -3, 0), Ring(0, -2, 3, -2, 3, 2, 0, 2)).ok);
        }

        // coordinates as given, moved to the middle of a rectangle around the outer ring, a tenth of its diagonal larger
        static (bool ok, double area) InsertCentred(double[][] rings)
        {
            var outer = new Polygon2d(Ring(rings[0]));
            AxisAlignedBox2d bounds = outer.GetBounds();
            var moved = rings.Select(r => Ring(r).Select(v => v - bounds.Center).ToArray()).ToArray();
            var mesh = Rectangle(bounds.Width + 0.2 * bounds.DiagonalLength, 2);
            var result = Insert(mesh, moved[0], moved.Skip(1).ToArray());
            return (result.ok, result.area);
        }

        static readonly double[] TenBox = { 0, 0, 10, 0, 10, 10, 0, 10 };

        // no ring crosses a triangle here: only the side each triangle is on shows the fault
        [Fact]
        public void RingWoundTwice_ReturnsFalse()
        {
            Assert.False(InsertCentred(new[] { new double[] { 0, 0, 10, 0, 10, 10, 0, 10, 0, 0, 10, 0, 10, 10, 0, 10 } }).ok);
        }

        // holes that share a piece of an edge: an edge of one hole runs through a triangle, every centre is on the right side
        [Fact]
        public void RingThatTheMeshIsNotCutAlong_ReturnsFalse()
        {
            Assert.False(InsertCentred(new[] { TenBox,
                new[] { 1.6023277771204372, 1.0811439392069093, 2.78656883295, 1.0811439392069093, 2.78656883295, 3.0890852918797567, 1.6023277771204372, 3.0890852918797567 },
                new[] { 2.78656883295, 2.085114615543333, 3.970809888779563, 2.085114615543333, 3.970809888779563, 4.093055968216181, 2.78656883295, 4.093055968216181 } }).ok);
        }

        // right results with slivers along a ring, whose centres round to the other side
        [Fact]
        public void SliversAlongARing_AreNotJudged()
        {
            var turned = InsertCentred(new[] {
                new[] { 0, 0, 97.06403133474588, 24.053561504431514, 73.01046983031436, 121.11759283917738, -24.053561504431514, 97.06403133474588 },
                new[] { -8.999871826214683, 36.317442670078506, 18.43585324225637, 24.86349572016345, 11.960315164353235, 50.99442152036691 } });
            Assert.True(turned.ok);
            var straight = InsertCentred(new[] { TenBox, new[] { 0, 4.097907254052306, 3.1503659613199373, 2.9895669124040603, 3.1503659613199373, 4.6100977242971295 } });
            Assert.True(straight.ok);
        }

        // a mesh with an opening: nothing is judged where it has no triangles
        [Fact]
        public void MeshWithAnOpeningInsideThePolygon_IsAccepted()
        {
            DMesh3 mesh = Rectangle(20, 21, 1.5);
            double removed = 400 - mesh.TriangleIndices().Sum(t => mesh.GetTriArea(t));
            var result = Insert(mesh, Ring(-6, -6, 6, -6, 6, 6, -6, 6));
            Assert.True(result.ok);
            Assert.Equal(144 - removed, result.area, 9);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void SharedSide_AllSimilarities2D(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Rectangle(14, 2);
            foreach (int v in mesh.VertexIndices().ToList()) {
                Vector2d p = s.Apply2d(mesh.GetVertex(v).xy);
                mesh.SetVertex(v, new Vector3d(p.x, p.y, 0));
            }
            var result = Insert(mesh, Square.Select(s.Apply2d).ToArray(), Ring(-5, -2, -3, -2, -3, 1, -5, 1).Select(s.Apply2d).ToArray());
            Assert.True(result.ok, name);
            Assert.True(Math.Abs(result.area / (s.Scale * s.Scale) - 94) <= 1e-7 + 100 * s.Resolution(8), $"{name}: {result.area}");
        }
    }
}
