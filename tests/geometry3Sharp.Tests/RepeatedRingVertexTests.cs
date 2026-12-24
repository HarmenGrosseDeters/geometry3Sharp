using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A ring that repeats a vertex in a row, or repeats its first vertex at the end (the closed-ring convention), gives the
    /// mesh of the ring without the repeat (#3780: find_cut_paths threw).
    /// </summary>
    public class RepeatedRingVertexTests
    {
        static readonly Vector2d[] Square = Ring(0, 0, 4, 0, 4, 4, 0, 4);
        // edges that continue each other in a line, so mesh vertices can lie on a segment's line beyond its ends
        static readonly Vector2d[] Comb = Ring(0, 0, 2, 0, 4, 0, 6, 0, 6, 3, 5, 3, 5, 1, 4, 1, 4, 3, 2, 3, 2, 1, 1, 1, 1, 3, 0, 3);
        // off the diagonals of the meshed rectangle: a hole vertex on one can fail in a turned frame, with or without repeats
        static readonly Vector2d[] Hole = Ring(0.7, 1.3, 0.7, 2.2, 1.6, 2.2, 1.6, 1.3);

        static Vector2d[] Ring(params double[] xy) =>
            Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();

        static Vector2d[] Repeat(Vector2d[] ring, int at, int times = 1, double off = 0)
        {
            var result = ring.ToList();
            // at == Length repeats the first vertex at the end
            for (int k = 1; k <= times; ++k)
                result.Insert(at, ring[at % ring.Length] + new Vector2d(k * off, -k * off));
            return result.ToArray();
        }

        static DMesh3 Mesh(Vector2d[] outer, params Vector2d[][] holes)
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(outer));
            foreach (var hole in holes)
                polygon.AddHole(new Polygon2d(hole), false, false);
            return new TriangulatedPolygonGenerator { Polygon = polygon }.Generate().MakeDMesh();
        }

        static void AssertSame(DMesh3 expected, DMesh3 actual, string what)
        {
            Assert.True(expected.VertexCount == actual.VertexCount && expected.TriangleCount == actual.TriangleCount, what);
            foreach (int v in expected.VertexIndices())
                Assert.True(expected.GetVertex(v) == actual.GetVertex(v), what);
            foreach (int t in expected.TriangleIndices())
                Assert.True(expected.GetTriangle(t) == actual.GetTriangle(t), what);
        }

        static double Area(DMesh3 mesh) => mesh.TriangleIndices().Sum(t => mesh.GetTriArea(t));

        [Fact]
        public void ExactRepeats_SameMeshAsWithout()
        {
            DMesh3 square = Mesh(Square), comb = Mesh(Comb), holed = Mesh(Square, Hole);
            Assert.Equal(16, Area(square), 9);
            Assert.Equal(14, Area(comb), 9);
            Assert.Equal(15.19, Area(holed), 9);
            for (int at = 0; at <= Square.Length; ++at) {
                AssertSame(square, Mesh(Repeat(Square, at)), $"square {at}");
                AssertSame(square, Mesh(Repeat(Square, at, 3)), $"square {at} x3");
                AssertSame(holed, Mesh(Repeat(Square, at), Hole), $"holed, outer {at}");
                AssertSame(holed, Mesh(Square, Repeat(Hole, at)), $"holed, hole {at}");
                AssertSame(holed, Mesh(Square, Repeat(Hole, at, 2)), $"holed, hole {at} x2");
            }
            for (int at = 0; at <= Comb.Length; ++at)
                AssertSame(comb, Mesh(Repeat(Comb, at)), $"comb {at}");
        }

        [Fact]
        public void NearRepeats_SameArea()
        {
            foreach (double off in new[] { 1e-12, 1e-9, 1e-7 })
                for (int at = 0; at <= Comb.Length; ++at) {
                    DMesh3 mesh = Mesh(Repeat(Comb, at, 1, off));
                    Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
                    Assert.True(Math.Abs(Area(mesh) - 14) < 1e-5, $"comb {at}, {off}: {Area(mesh)}");
                }
        }

        // the second of two nearly equal points takes the first one's mesh vertex, which then lies beyond the segment's end
        [Fact]
        public void NearRepeatThatSnapsPastTheSegmentsEnd_RightArea()
        {
            Vector2d[] ring = Ring(6, 8, -6, 7, 0.999995, -7, 1, -7);
            double area = Math.Abs(new Polygon2d(ring).SignedArea);
            Assert.True(Math.Abs(Area(Mesh(ring)) - area) < 1e-4, $"{Area(Mesh(ring))} vs {area}");
        }

        // the repeated first vertex must not count as one the mesh had before, or it lies "on" other segments
        [Fact]
        public void ClosingRepeatOnAnotherSegmentsLine_RightArea()
        {
            Vector2d[] ring = Ring(6, 0, 1, 7, -2, 2, -6, -4, 0, -2, 3, -4);
            double area = Math.Abs(new Polygon2d(ring).SignedArea);
            Assert.Equal(area, Area(Mesh(ring)), 7);
            Assert.Equal(area, Area(Mesh(Repeat(ring, ring.Length))), 7);
        }

        [Fact]
        public void HoleWithACoordinateThatIsNotFinite_IsNotLeftOut()
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                Assert.ThrowsAny<Exception>(() => Mesh(Square, Ring(1, 1, 1, bad, 2, 2)));
                Assert.ThrowsAny<Exception>(() => Mesh(Square, Ring(bad, bad, bad, bad)));
            }
        }

        // far thinner than the ring, but above the merge distance: it is cut, not left out
        [Fact]
        public void ThinHole_IsCut()
        {
            Vector2d[] outer = Ring(0, 0, 10, 0, 10, 10, 0, 10);
            Vector2d[] thin = Ring(3, 4, 3, 4.00004, 7, 4.00004, 7, 4);
            Assert.Equal(100 - 4 * 4e-5, Area(Mesh(outer, thin)), 7);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void ClosedRings_AllSimilarities2D(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d[] outer = Repeat(Square, Square.Length).Select(s.Apply2d).ToArray();
            Vector2d[] hole = Repeat(Hole, Hole.Length).Select(s.Apply2d).ToArray();
            DMesh3 mesh = Mesh(outer, hole);
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Math.Abs(Area(mesh) / (s.Scale * s.Scale) - 15.19) <= 1e-9 + 100 * s.Resolution(6), name);
            if (s.IsExact) {
                DMesh3 reference = Mesh(Repeat(Square, Square.Length), Repeat(Hole, Hole.Length));
                Assert.Equal(reference.TriangleCount, mesh.TriangleCount);
                foreach (int v in reference.VertexIndices())
                    Assert.Equal(reference.GetVertex(v) * s.Scale, mesh.GetVertex(v));
            }
        }

        // The rules for repeats let these finish with a wrong area (before them they stopped with an error): the first
        // gets 3.4 times the outline's area, the near-repeat in the second loses almost all of it.
        [Fact]
        public void RepeatThatGivesAWrongArea_IsRefused()
        {
            Vector2d[] exact = Ring(-0.47500000000000003, 0.325, -0.47500000000000003, 0.325, -0.41250000000000003, -0.6125,
                0.6000000000000001, -0.25, -0.47500000000000003, 0.325);
            Vector2d[] first = Ring(-0.025, 0.08750000000000001, -0.025, 0.21250000000000002, -0.1875, 0.225,
                -0.15000000000000002, 0.1375);
            Vector2d[] second = Ring(-0.1056192082138297, -0.1638539004095936, -0.1060608538658709, -0.17603879641764308,
                -0.09620867849178322, -0.18033562671507958, -0.0943110668072682, -0.1696657005534344);
            Vector2d[] near = Ring(-5.979667998432394, 2.1149337207565995, -4.009574373503805, -3.316975935051798,
                -2.6357504220808705, -6.584768722477987, 6.526110233105505, -4.131795444396926, 5.523522147049842, 1.855584001382284,
                2.4264225371613515, 5.760465534104731, 2.425423112048941, 5.760431630643495, -0.3690891796246678, 6.105865595181971,
                -5.979858237461382, 2.113951982954613);
            Assert.Contains("do not cover the area", Assert.Throws<Exception>(() => Mesh(exact, Ring(0.2, 0), first, second)).Message);
            Assert.Contains("do not cover the area", Assert.Throws<Exception>(() => Mesh(near, Ring(2, 0))).Message);
        }

        // a hole in a hole, a hole listed twice and a hole outside are not subtracted twice by the check of the area
        [Fact]
        public void RepeatWithHolesThatAreNotSideBySide_IsNotRefused()
        {
            Vector2d[] outer = Repeat(Ring(0, 0, 10, 0, 10, 10, 0, 10), 2);
            Vector2d[] hole = Ring(2, 2, 2, 5, 5, 5, 5, 2), around = Ring(1, 1, 1, 9, 9, 9, 9, 1), outside = Ring(20, 2, 20, 4, 22, 4, 22, 2);
            Assert.Equal(36, Area(Mesh(outer, around, Ring(3, 3, 3, 5, 5, 5, 5, 3))), 9);
            Assert.Equal(91, Area(Mesh(outer, hole, hole)), 9);
            Assert.Equal(91, Area(Mesh(Ring(0, 0, 10, 0, 10, 10, 0, 10), Repeat(hole, 2), outside)), 9);
        }

        // MeshInsertPolygon on the caller's own mesh, which need not cover the polygon, is not checked
        [Fact]
        public void InsertIntoAMeshWithAnOpening_IsNotRefused()
        {
            var grid = new GriddedRectGenerator { Width = 20, Height = 20, EdgeVertices = 21, Clockwise = true, IndicesMap = new Index2i(1, 2) };
            DMesh3 mesh = grid.Generate().MakeDMesh();
            foreach (int t in mesh.TriangleIndices().Where(t => mesh.GetTriCentroid(t).xy.Length < 1.5).ToList())
                mesh.RemoveTriangle(t);
            var polygon = new GeneralPolygon2d(new Polygon2d(Repeat(Ring(-6, -6, 6, -6, 6, 6, -6, 6), 2)));
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };
            Assert.True(insert.Insert());
        }

        static readonly Vector2d[][] Degenerate = {
            Ring(), Ring(1, 1), Ring(1, 1, 1, 1, 1, 1), Ring(1, 1, 2, 2), Ring(1, 1, 2, 2, 1, 1), Ring(1, 1, 1, 1, 2, 2, 2, 2)
        };

        [Fact]
        public void OuterRingOfFewerThanThreeDifferentVertices_IsRefused()
        {
            // (an empty outer ring has no bounds to mesh)
            foreach (var ring in Degenerate.Skip(1))
                Assert.Contains("outer ring has fewer than three different vertices", Assert.Throws<Exception>(() => Mesh(ring)).Message);
        }

        [Fact]
        public void HoleOfFewerThanThreeDifferentVertices_IsLeftOut()
        {
            DMesh3 square = Mesh(Square), holed = Mesh(Square, Hole);
            foreach (var ring in Degenerate) {
                AssertSame(square, Mesh(Square, ring), $"hole of {ring.Length}");
                AssertSame(holed, Mesh(Square, ring, Hole), $"hole of {ring.Length}, then a real one");
            }
        }
    }
}
