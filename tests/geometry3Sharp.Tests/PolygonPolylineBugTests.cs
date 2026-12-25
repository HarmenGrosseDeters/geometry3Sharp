using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> faults of Polygon2d, GeneralPolygon2d and PolyLine2d with everyday numbers (issue 3947, package 1) </summary>
    public class PolygonPolylineBugTests
    {
        static Polygon2d Poly(params double[] xy)
        {
            var v = new List<Vector2d>();
            for (int i = 0; i < xy.Length; i += 2)
                v.Add(new Vector2d(xy[i], xy[i + 1]));
            return new Polygon2d(v);
        }
        static PolyLine2d Line(params double[] xy) => new PolyLine2d(Poly(xy).Vertices);
        static Polygon2d Square(double x0, double y0, double size) => Poly(x0, y0, x0 + size, y0, x0 + size, y0 + size, x0, y0 + size);

        // the similarity in the plane: its scale and shift, and a turn where it turns
        static Func<Vector2d, Vector2d> InPlane(Similarity f)
        {
            double angle = f.Rotation.Row0.x == 1 ? 0 : 0.7, c = Math.Cos(angle), s = Math.Sin(angle);
            return v => new Vector2d(f.Scale * (c * v.x - s * v.y + f.Translation.x), f.Scale * (s * v.x + c * v.y + f.Translation.y));
        }

        // row 1
        [Fact]
        public void DistanceSquared_PositionIsThatOfTheNearestPoint()
        {
            Polygon2d square = Square(0, 0, 1);
            var general = new GeneralPolygon2d(Square(0, 0, 4));
            general.AddHole(Poly(1, 1, 1, 2, 2, 2, 2, 1));
            var curve = new DCurve3(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) }, false);
            var random = new Random(3);
            for (int i = 0; i < 1000; ++i) {
                var p = new Vector2d(random.NextDouble() * 12 - 4, random.NextDouble() * 12 - 4);
                double d = square.DistanceSquared(p, out int seg, out double t);
                Assert.Equal(d, square.PointAt(seg, t).DistanceSquared(p), 9);
                d = general.DistanceSquared(p, out int hole, out seg, out t);
                Assert.Equal(d, general.PointAt(seg, t, hole).DistanceSquared(p), 9);
                var p3 = new Vector3d(p.x, p.y, 1);
                d = curve.DistanceSquared(p3, out seg, out t);
                Assert.Equal(d, new Segment3d(curve[seg], curve[seg + 1]).PointAt(t).DistanceSquared(p3), 9);
            }
            square.DistanceSquared(new Vector2d(5, 5), out int s, out double at);
            Assert.True(square.PointAt(s, at).EpsilonEqual(new Vector2d(1, 1), 1e-12));
        }

        [Fact]
        public void GetNormal_OnARepeatedPoint_IsTheNormalOfTheNextEdge()
        {
            Polygon2d p = Poly(0, 0, 0, 0, 0, 0, 10, 0, 10, 10, 0, 10);
            Assert.True(p.GetNormal(0, 0.0).EpsilonEqual(new Vector2d(0, -1), 1e-12));
            Assert.True(p.GetNormal(1, 0.0).EpsilonEqual(new Vector2d(0, -1), 1e-12));
            Assert.Equal(Vector2d.Zero, Poly(1, 1, 1, 1, 1, 1).GetNormal(0, 0.0));
        }

        // row 2
        [Theory]
        [InlineData(1.0)]
        [InlineData(1.0 / 1024 / 1024)]
        [InlineData(1024.0)]
        public void Chamfer_RepeatedOrClosingPoint_KeepsTheCorner(double s)
        {
            foreach (Polygon2d p in new[] { Poly(0, 0, 0, 0, 10, 0, 10, 10, 0, 10), Poly(0, 0, 10, 0, 10, 10, 0, 10, 0, 0), Poly(0, 0, 10, 0, 10, 0, 10, 10, 0, 10) }) {
                p.Scale(new Vector2d(s, s), Vector2d.Zero);
                p.Chamfer(s, 30, 30);
                Assert.Equal(4, p.VertexCount);
                Assert.Equal(100 * s * s, p.Area, 12);
            }
        }

        [Fact]
        public void Chamfer_SmallCircleAndSmallSquare_StayWhatTheyAre()
        {
            Polygon2d circle = Polygon2d.MakeCircle(1e-4, 1000);
            circle.Chamfer(1e-6);
            Assert.Equal(1000, circle.VertexCount);
            Polygon2d square = Square(0, 0, 5e-7);
            square.Chamfer(1e-7);
            Assert.Equal(4, square.VertexCount);
            Polygon2d point = Poly(1, 1, 1, 1, 1, 1);
            point.Chamfer(1);
            Assert.Equal(3, point.VertexCount);
        }

        // row 3
        [Fact]
        public void Area_AfterTheOuterIsReversed_StillSubtractsTheHoles()
        {
            var g = new GeneralPolygon2d(Square(0, 0, 10));
            g.AddHole(Poly(3, 3, 3, 7, 7, 7, 7, 3));
            Assert.Equal(84, g.Area, 12);
            g.Outer.Reverse();
            Assert.Equal(84, g.Area, 12);
        }

        // row 4
        [Fact]
        public void Trim_AtAVertex_LeavesNoEdgeOfNoLength()
        {
            PolyLine2d a = Line(0, 0, 5, 0, 10, 0);
            Assert.True(a.TrimStart(5));
            Assert.Equal(2, a.VertexCount);
            Assert.True(a.TrimStart(0));
            Assert.Equal(new Vector2d(5, 0), a.Start);
            Assert.False(a.TrimStart(5));
            PolyLine2d b = Line(0, 0, 5, 0, 10, 0);
            Assert.True(b.TrimEnd(5));
            Assert.Equal(2, b.VertexCount);
            Assert.False(b.TrimEnd(5));
            foreach (PolyLine2d c in new[] { Line(0, 0, 0, 0, 10, 0), Line(0, 0, 10, 0, 10, 0) }) {
                Assert.True(c.TrimStart(0));
                Assert.True(c.TrimEnd(0));
                Assert.True(c.Trim(0));
                Assert.Equal((new Vector2d(0, 0), new Vector2d(10, 0)), (c.Start, c.End));
            }
            PolyLine2d d = Line(0, 0, 5, 0, 10, 0, 15, 0);
            Assert.True(d.Trim(5));
            Assert.Equal((2, new Vector2d(5, 0), new Vector2d(10, 0)), (d.VertexCount, d.Start, d.End));
        }

        // row 5
        [Fact]
        public void DistanceSquared_OfAPolylineOfOnePoint()
        {
            Assert.Equal(25, Line(3, 4).DistanceSquared(new Vector2d(6, 8)));
        }

        // row 6: every pair of integer triangles that share a corner, or have a corner on an edge, meets
        [Fact]
        public void Intersects_SeesSharedCornersAndCornersOnEdges()
        {
            var random = new Random(5);
            Vector2d P() => new Vector2d(random.Next(-20, 21), random.Next(-20, 21));
            for (int i = 0; i < 3000; ++i) {
                Vector2d a = P(), b = P(), c = P(), e = P(), f = P();
                var first = new Polygon2d(new[] { a, b, c });
                Vector2d shared = i % 2 == 0 ? a : a + 0.25 * (b - a);
                var second = new Polygon2d(new[] { shared, e, f });
                Assert.True(first.Intersects(second), $"{a} {b} {c} / {shared} {e} {f}");
                Assert.True(second.Intersects(first));
            }
            Assert.False(Square(0, 0, 1).Intersects(Square(1 + 1e-12, 0, 1)));
            Assert.False(Square(0, 0, 10).Intersects(Square(2, 2, 1)));
            Assert.False(Poly(0, 0, 1, 0, 0, 1).Intersects(Poly(2, 0, 3, 0, 2, -1)));      // on one line, apart
        }

        // rows 1, 2, 3, 5 and 6 moved, turned and scaled
        [Fact]
        public void SharedCornerAreaDistanceAndChamfer_InEveryFrame()
        {
            foreach (Similarity f in Similarity.All()) {
                Func<Vector2d, Vector2d> M = InPlane(f);
                Polygon2d Moved(Polygon2d q) => new Polygon2d(q.Vertices.Select(M));
                Assert.True(Moved(Poly(0, 0, 7, 2, 2, 7)).Intersects(Moved(Poly(0, 0, -11, -3, -3, -11))), f.Name);
                double s = M(new Vector2d(1, 0)).Distance(M(Vector2d.Zero)), rel = 1e-6 * s * s;
                var g = new GeneralPolygon2d(Moved(Square(0, 0, 10)));
                g.AddHole(Moved(Poly(3, 3, 3, 7, 7, 7, 7, 3)));
                g.Outer.Reverse();
                Assert.Equal(84 * s * s, g.Area, 100 * rel);
                Polygon2d chamfered = Moved(Poly(0, 0, 0, 0, 10, 0, 10, 10, 0, 10));
                chamfered.Chamfer(s);
                Assert.Equal(4, chamfered.VertexCount);
                Assert.Equal(25 * s * s, new PolyLine2d(new[] { M(new Vector2d(3, 4)) }).DistanceSquared(M(new Vector2d(6, 8))), 25 * rel);
                Polygon2d square = Moved(Square(0, 0, 1));
                Vector2d far = M(new Vector2d(5, 5));
                double d = square.DistanceSquared(far, out int seg, out double t);
                Assert.Equal(d, square.PointAt(seg, t).DistanceSquared(far), rel * 100);
            }
        }

        // row 7
        [Fact]
        public void Simplify_WithoutStraightLines_KeepsTheirPoints()
        {
            foreach (Similarity f in Similarity.All()) {
                Func<Vector2d, Vector2d> M = InPlane(f);
                PolyLine2d line = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) });
                line.Simplify(0, 0.01, false);
                Assert.Equal(4, line.VertexCount);
                line.Simplify(0, 0.01);
                Assert.Equal(2, line.VertexCount);
            }
            Polygon2d p = Poly(0, 0, 10, 0, 10, 10, 5, 10, 0, 10);
            p.Simplify(0.0001, 0.01, false);
            Assert.Equal(5, p.VertexCount);
            p.Simplify(0.0001, 0.01);
            Assert.Equal(4, p.VertexCount);
            // a small step back is no point of a straight stretch
            PolyLine2d back = Line(0, 0, 5.005, 0, 5, 0);
            back.Simplify(0, 0.01, false);
            Assert.Equal(2, back.VertexCount);
            // a point near a line but not on it is still removed
            Polygon2d bent = Poly(0, 0, 10, 0, 10, 10, 5, 10.001, 0, 10);
            bent.Simplify(0.0001, 0.01, false);
            Assert.Equal(4, bent.VertexCount);
        }

        // row 8
        [Fact]
        public void PolyOffset_InMapCoordinates_ByAnAlmostStraightCorner()
        {
            var o = new Vector2d(5e5, 5.6e6);
            var normal = new Vector2d(1, -2).Normalized;
            Vector2d u = new Vector2d(2, 1), w = new Vector2d(-1, 2), mid = o + u + 1.68e-8 * normal;
            var p = new Polygon2d(new[] { o, mid, o + 2 * u, o + 2 * u + 2 * w, o + 2 * w });
            p.PolyOffset(1);
            Assert.True(p[1].Distance(mid + normal) < 1e-8, $"{p[1].Distance(mid + normal)}");
        }

        /// <summary> points 0.1 apart on a straight line in map coordinates lie on it up to the rounding of the coordinates only </summary>
        [Fact]
        public void Simplify_WithoutStraightLines_KeepsTheirPoints_InMapCoordinates()
        {
            for (int k = 0; k < 50; ++k) {
                var u = new Vector2d(Math.Cos(0.03 + 0.12 * k), Math.Sin(0.03 + 0.12 * k));
                var line = new PolyLine2d();
                for (int i = 0; i <= 20; ++i)
                    line.AppendVertex(new Vector2d(5e5, 5.7e6) + 0.1 * i * u);
                line.Simplify(0.0001, 0.01, false);
                Assert.Equal(21, line.VertexCount);
            }
        }
    }
}
