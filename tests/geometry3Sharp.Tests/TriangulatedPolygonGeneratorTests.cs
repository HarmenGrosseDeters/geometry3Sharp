using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TriangulatedPolygonGenerator on the exact triangulation (#3816, #3780): repeated vertices, holes that are not side
    /// by side, outlines it must refuse, and what it returns besides the triangles.
    /// </summary>
    public class TriangulatedPolygonGeneratorTests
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

        // the same triangles by their corners; the order of vertices and triangles may differ
        static void AssertSame(DMesh3 expected, DMesh3 actual, string what)
        {
            static List<string> Corners(DMesh3 mesh) => mesh.TriangleIndices().Select(t => {
                Index3i v = mesh.GetTriangle(t);
                string[] c = { mesh.GetVertex(v.a).ToString(), mesh.GetVertex(v.b).ToString(), mesh.GetVertex(v.c).ToString() };
                int first = Array.IndexOf(c, c.OrderBy(x => x, StringComparer.Ordinal).First());
                return c[first] + c[(first + 1) % 3] + c[(first + 2) % 3];
            }).OrderBy(x => x, StringComparer.Ordinal).ToList();
            Assert.True(expected.VertexCount == actual.VertexCount, what);
            Assert.True(Corners(expected).SequenceEqual(Corners(actual)), what);
        }

        static bool EvenOdd(Vector2d[] ring, Vector2d p)
        {
            int crossings = 0;
            for (int i = 0; i < ring.Length; ++i) {
                Vector2d a = ring[i], b = ring[(i + 1) % ring.Length];
                if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
                    ++crossings;
            }
            return crossings % 2 == 1;
        }

        static double Area(DMesh3 mesh) => mesh.TriangleIndices().Sum(t => mesh.GetTriArea(t));

        [Theory]
        [InlineData(1)]
        [InlineData(5)]
        public void ComputeResult_AndGenerate_HaveTheFixedNormal(int subdivisions)
        {
            foreach (Vector3f normal in new[] { Vector3f.AxisZ, -Vector3f.AxisZ }) {
                var generator = new TriangulatedPolygonGenerator {
                    Polygon = new GeneralPolygon2d(new Polygon2d(Square)), Subdivisions = subdivisions, FixedNormal = normal };
                foreach (DMesh3 mesh in new[] { generator.ComputeResult(out _), generator.Generate().MakeDMesh() })
                    Assert.All(mesh.VertexIndices(), v => Assert.Equal(normal, mesh.GetVertexNormal(v)));
            }
        }

        [Fact]
        public void Clockwise_TurnsTheTrianglesOfGenerate()
        {
            var generator = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(new Polygon2d(Square)), Subdivisions = 4 };
            DMesh3 counterClockwise = generator.Generate().MakeDMesh();
            generator.Clockwise = true;
            DMesh3 clockwise = generator.Generate().MakeDMesh();
            Assert.Equal(counterClockwise.TriangleCount, clockwise.TriangleCount);
            foreach (int tid in clockwise.TriangleIndices()) {
                Index3i t = counterClockwise.GetTriangle(tid);
                Assert.Equal(new Index3i(t.a, t.c, t.b), clockwise.GetTriangle(tid));
                Assert.True(counterClockwise.GetTriNormal(tid).z > 0 && clockwise.GetTriNormal(tid).z < 0);
            }
        }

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
        public void NearRepeatsAroundTheTolerance_AreNotRefused()
        {
            foreach (double off in new[] { 2e-12, 6e-12, 2e-11, 5e-11 })
                for (int at = 0; at <= Comb.Length; ++at)
                    Assert.True(Math.Abs(Area(Mesh(Repeat(Comb, at, 2, off))) - 14) < 1e-8, $"comb {at}, {off}");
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

        // the mesher works on coordinates moved to the origin; the mesh keeps the caller's, not those moved there and back
        [Fact]
        public void VerticesKeepTheInputsCoordinates()
        {
            Vector2d[] ring = Ring(0.1, 0.3, 1000.7, 0.9, 1000.2, 700.1, 300.3, 0.7, 0.6, 900.9);
            DMesh3 mesh = Mesh(ring);
            Assert.Equal(ring.OrderBy(v => v.x).ThenBy(v => v.y), mesh.Vertices().Select(v => v.xy).OrderBy(v => v.x).ThenBy(v => v.y));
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

        // Outlines on which the cut into a rectangle returned a wrong area or threw (#3816).
        [Fact]
        public void HolesThatTouchCrossOrNest_GiveTheAreaInsideTheOuterRingAndNoHole()
        {
            Vector2d[] outer = Ring(0, 0, 10, 0, 10, 10, 0, 10);
            Assert.Equal(94, Area(Mesh(outer, Ring(0, 4, 3, 2, 3, 6))), 9);                              // touches a side at a point
            Assert.Equal(91, Area(Mesh(outer, Ring(0, 2, 3, 2, 3, 5, 0, 5))), 9);                        // shares a piece of a side
            Assert.Equal(94, Area(Mesh(outer, Ring(-2, 2, 3, 2, 3, 4, -2, 4))), 9);                      // crosses a side
            Assert.Equal(92, Area(Mesh(outer, Ring(2, 2, 4, 2, 4, 4, 2, 4), Ring(4, 4, 6, 4, 6, 6, 4, 6))), 9);
            Assert.Equal(92, Area(Mesh(outer, Ring(2, 2, 4, 2, 4, 4, 2, 4), Ring(4, 2, 6, 2, 6, 4, 4, 4))), 9);
            Assert.Equal(36, Area(Mesh(outer, Ring(1, 1, 1, 9, 9, 9, 9, 1), Ring(3, 3, 3, 5, 5, 5, 5, 3))), 9);
            Assert.Equal(91, Area(Mesh(outer, Ring(2, 2, 2, 5, 5, 5, 5, 2), Ring(2, 2, 2, 5, 5, 5, 5, 2))), 9);
            Assert.Equal(100, Area(Mesh(outer, Ring(20, 2, 20, 4, 22, 4, 22, 2))), 9);                   // outside
            Assert.Equal(0, Mesh(outer, outer).TriangleCount);
        }

        [Fact]
        public void HoleAroundTheOuterRing_LeavesNothing()
        {
            foreach (var around in new[] { Ring(-1, -1, 5, -1, 5, 5, -1, 5), Ring(0, -1, 5, -1, 5, 5, 0, 5) }) {
                Assert.Equal(0, Mesh(Square, around).TriangleCount);
                Assert.Equal(0, Mesh(Square, around, Ring(1, 1, 2, 1, 2, 2, 1, 2)).TriangleCount);
            }
            // a surrounding hole that crosses itself is read by the even-odd rule, too
            Vector2d[] outline = Ring(2, 1, 3, 4, 0, 8, 5, 5), star = Ring(2, 2, 0, 8, 7, 5, 1, 1, 5, 7);
            DMesh3 cut = Mesh(outline, star);
            Assert.InRange(Area(cut), 0.1, Area(Mesh(outline)) - 0.1);
            foreach (int tid in cut.TriangleIndices())
                Assert.False(EvenOdd(star, cut.GetTriCentroid(tid).xy));
            // and nothing else is missing
            var left = cut.TriangleIndices().Select(tid => { Vector3d a = Vector3d.Zero, b = a, c = a; cut.GetTriVertices(tid, ref a, ref b, ref c); return new[] { a.xy, b.xy, c.xy }; }).ToList();
            for (double x = 0.013; x < 5; x += 0.097) {
                for (double y = 1.017; y < 8; y += 0.089) {
                    var p = new Vector2d(x, y);
                    if (EvenOdd(outline, p) && EvenOdd(star, p) == false)
                        Assert.Contains(left, t => EvenOdd(t, p));
                }
            }
            // one that crosses the outer ring, though its bounds surround it
            Assert.Equal(8, Area(Mesh(Square, Ring(-1, -1, 5, 5, -1, 5))), 9);
        }

        [Fact]
        public void RingThatRunsTwice_CountsOnce()
        {
            Vector2d[] hole = Ring(1, 1, 2, 1, 2, 2, 1, 2);
            Assert.Equal(16, Area(Mesh(Square.Concat(Square).ToArray())), 9);
            Assert.Equal(15, Area(Mesh(Square, hole.Concat(hole).ToArray())), 9);
            Assert.Equal(15, Area(Mesh(Square, Repeat(hole, 4).Concat(hole).Concat(hole).ToArray())), 9);
        }

        // twice round, but not point for point: the second time with a point in a side, or the other way round
        [Fact]
        public void RingThatCancelsItself_IsRefused()
        {
            Vector2d[] hole = Ring(1, 1, 2, 1, 2, 2, 1, 2);
            Vector2d[] again = Ring(1, 1, 1.5, 1, 2, 1, 2, 2, 1, 2);
            Vector2d[] back = Ring(1, 1, 1, 2, 2, 2, 2, 1);
            foreach (var twice in new[] { hole.Concat(again).ToArray(), hole.Concat(back).ToArray() }) {
                Assert.Contains("runs over itself", Assert.Throws<Exception>(() => Mesh(Square, twice)).Message);
                Assert.Contains("runs over itself", Assert.Throws<Exception>(() => Mesh(twice)).Message);
            }
            // a hole that goes out and back along a line has no area and is left out, as before
            Assert.Equal(16, Area(Mesh(Square, Ring(1, 1, 2, 2, 3, 3, 2, 2))), 9);
        }

        // the second turn differs from the first by rounding, far below what the mesher keeps apart
        [Fact]
        public void RingThatRunsTwiceUpToRounding_CountsOnce()
        {
            Vector2d[] ring = Ring(0, 0, 4, 0.1, 4.2, 4, 0.1, 4.3);
            Vector2d[] hole = ring.Select(p => new Vector2d(1 + 0.3 * p.x, 1 + 0.3 * p.y)).ToArray();
            foreach (double d in new[] { 1e-15, 1e-12, 1e-11, 5e-11 }) {
                Vector2d[] Moved(Vector2d[] a) => a.Concat(a.Select(p => p + new Vector2d(d, -d))).ToArray();
                Assert.Equal(Area(Mesh(ring)), Area(Mesh(Moved(ring))), 8);
                Assert.Equal(Area(Mesh(ring, hole)), Area(Mesh(ring, Moved(hole))), 8);
                // backwards, the two turns cancel
                Vector2d[] back = hole.Concat(Enumerable.Reverse(hole).Select(p => p + new Vector2d(d, -d))).ToArray();
                Assert.Contains("runs over itself", Assert.Throws<Exception>(() => Mesh(ring, back)).Message);
            }
        }

        // the second turn moved by more than rounding: what the even-odd rule leaves between the turns is no shape
        [Theory]
        [InlineData(1e-9)]
        [InlineData(1e-8)]
        [InlineData(1e-6)]
        public void RingThatRunsTwiceMovedALittle_IsRefused(double d)
        {
            Vector2d[] outer = Ring(0, 0, 4, 0.1, 4.2, 4, 0.1, 4.3);
            Vector2d[] Twice(Vector2d[] ring, double by) => ring.Concat(ring.Select(p => p + new Vector2d(by, -by / 2))).ToArray();
            foreach (var move in new[] { d, -d }) {
                Vector2d[] hole = outer.Select(p => new Vector2d(1.4, 1.4) + 0.3 * p).ToArray();
                Assert.Contains("almost no area", Assert.Throws<Exception>(() => Mesh(Twice(outer, move))).Message);
                Assert.Contains("almost no area", Assert.Throws<Exception>(() => Mesh(outer, Twice(hole, move))).Message);
            }
        }

        // one of the two turns with a small crossed loop: the ring then turns once in all, like a simple one
        [Fact]
        public void RingThatRunsTwiceWithACrossedLoop_IsRefused()
        {
            Vector2d[] second = Ring(1e-7, 1e-7, 4 - 1e-7, 1e-7, 4 - 1e-7, 2, 4 + 2e-7, 2 + 2e-7, 4 + 2e-7, 2 - 2e-7, 4 - 1e-7, 2 + 4e-7, 4 - 1e-7, 4 - 1e-7, 1e-7, 4 - 1e-7);
            Vector2d[] ring = Square.Concat(second).ToArray();
            Assert.Contains("almost no area", Assert.Throws<Exception>(() => Mesh(ring)).Message);
        }

        // turns that leave a band of a real share of the size are a shape by the even-odd rule
        [Fact]
        public void RingThatRunsTwiceWithAWideBandBetween_IsMeshed()
        {
            Vector2d[] ring = Square.Concat(Square.Select(p => new Vector2d(2, 2) + 0.999 * (p - new Vector2d(2, 2)))).ToArray();
            double area = Area(Mesh(ring));
            Assert.InRange(area, 0.02, 0.05);
        }

        // a real hole may leave almost nothing
        [Fact]
        public void HoleThatLeavesAlmostNothing_IsMeshed()
        {
            Vector2d[] hole = Ring(1e-7, 1e-7, 4 - 1e-7, 1e-7, 4 - 1e-7, 4 - 1e-7, 1e-7, 4 - 1e-7);
            Assert.InRange(Area(Mesh(Square, hole)), 1e-6, 2e-6);
        }

        // the outer ring's box reaches beyond the hole that surrounds all of its area
        [Fact]
        public void HoleAroundTheOuterRingWithASpike_LeavesNothing()
        {
            Vector2d[] outline = Ring(0, 0, 4, 0, 6, 0, 4, 0, 4, 4, 0, 4);
            Assert.Equal(0, Mesh(outline, Ring(-1, -1, 5, -1, 5, 5, -1, 5)).TriangleCount);
        }

        [Fact]
        public void OuterRingInALine_IsRefused()
        {
            Assert.Contains("encloses no area", Assert.Throws<Exception>(() => Mesh(Ring(0, 0, 1, 1, 3, 3, 2, 2))).Message);
        }

        [Fact]
        public void HugeCoordinates_AreNotCalledNotFinite()
        {
            var thrown = Record.Exception(() => Mesh(Ring(0, 0, 1e200, 0, 1e200, 1e200, 0, 1e200)));
            Assert.DoesNotContain("not finite", thrown?.Message ?? "");
        }

        // an outline with a needle of the given width: thinner than the tolerance, its tip would be lost
        static Vector2d[] Needle(double width) => Ring(0, 0, 4, 0, 4, 2, 5, 2.3, 4, 2 + width, 4, 4, 0, 4);

        [Fact]
        public void NeedleThinnerThanTheTolerance_IsRefused()
        {
            foreach (double width in new[] { 1e-12, 1e-13 })
                Assert.Contains("thinner than the tolerance", Assert.Throws<Exception>(() => Mesh(Needle(width))).Message);
            foreach (double width in new[] { 1e-10, 1e-6 })
                Assert.Contains(Mesh(Needle(width)).Vertices(), v => v.xy == new Vector2d(5, 2.3));
            // exactly of no width: nothing but a line is lost
            Assert.Equal(16, Area(Mesh(Needle(0))), 9);
        }

        // a corner of the ring lies within the tolerance of a far edge of the same ring, not on it: the slit between them
        // closes and the part behind it would be cut off
        [Fact]
        public void RingThatComesWithinTheToleranceOfItself_IsRefused()
        {
            Vector2d[] ring = Ring(0, 0, 10, 0, 10, 4, 4, 4, 5, 1e-13, 3, 4, 0, 4);
            Assert.Contains("thinner than the tolerance", Assert.Throws<Exception>(() => Mesh(ring)).Message);
        }

        [Fact]
        public void Subdivisions_GridPointsInsideBecomeVertices()
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(Square));
            polygon.AddHole(new Polygon2d(Hole), false, false);
            var generator = new TriangulatedPolygonGenerator { Polygon = polygon, Subdivisions = 12 };
            DMesh3 mesh = generator.ComputeResult(out MeshInsertPolygon insertion);
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal(15.19, Area(mesh), 9);
            Assert.True(mesh.VertexCount > 40);
            Assert.True(mesh.HasTriangleGroups && mesh.HasVertexUVs && mesh.HasVertexNormals);
            Assert.Equal(mesh.TriangleCount, insertion.InteriorTriangles.Count);
        }

        // the loops of the insertion are the rings, on the returned mesh
        [Fact]
        public void ComputeResult_GivesTheRingsAsEdgeLoops()
        {
            var polygon = new GeneralPolygon2d(new Polygon2d(Square));
            polygon.AddHole(new Polygon2d(Ring(1, 1, 1, 1, 1, 1)), false, false);
            polygon.AddHole(new Polygon2d(Hole), false, false);
            DMesh3 mesh = new TriangulatedPolygonGenerator { Polygon = polygon }.ComputeResult(out MeshInsertPolygon insertion);
            Assert.Same(mesh, insertion.Mesh);
            EdgeLoop outer = insertion.OuterInsert.Loops[0], hole = insertion.HoleInserts[1].Loops[0];
            Assert.Empty(insertion.HoleInserts[0].Loops);
            Assert.Equal(Square, outer.Vertices.Select(v => mesh.GetVertex(v).xy));
            Assert.Equal(Hole, hole.Vertices.Select(v => mesh.GetVertex(v).xy));
            Assert.True(outer.IsBoundaryLoop() && hole.IsBoundaryLoop());
            Assert.Equal(outer.EdgeCount + hole.EdgeCount, insertion.InsertedPolygonEdges.Count);
            foreach (int t in mesh.TriangleIndices()) {
                Index3i v = mesh.GetTriangle(t);
                Assert.True((mesh.GetVertex(v.b).xy - mesh.GetVertex(v.a).xy).Cross(mesh.GetVertex(v.c).xy - mesh.GetVertex(v.a).xy) > 0);
            }
            foreach (int v in mesh.VertexIndices()) {
                // UVs of the rectangle around the polygon, a tenth of the diagonal larger on each side
                double padding = 0.1 * Math.Sqrt(32), side = 4 + 2 * padding;
                Assert.Equal((mesh.GetVertex(v).x + padding) / side, mesh.GetVertexUV(v).x, 5);
                Assert.Equal((mesh.GetVertex(v).y + padding) / side, mesh.GetVertexUV(v).y, 5);
            }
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
