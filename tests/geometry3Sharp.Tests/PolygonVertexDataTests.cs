using System.Collections.Generic;
using System.Linq;
using g3;
using geometry3Sharp.Tests;
using Xunit;

namespace g3.Tests
{
    /// <summary> Polygon2d and PolyLine2d keep their points when they edit or read their own list (#3954). </summary>
    public class PolygonVertexDataTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);

        [Fact]
        public void SimplifyAndChamfer_ViewOfTheVertices_Follows()
        {
            var poly = new Polygon2d(new[] { V(0, 0), V(5, 0), V(10, 0), V(10, 10), V(0, 10) });
            var view = poly.Vertices;
            poly.Simplify(0.0001, 0.01);
            Assert.Equal(poly.VertexCount, view.Count);
            Assert.True(view.Count < 5);
            poly.Chamfer(1.0, 100, 100);
            Assert.Equal(poly.VertexCount, view.Count);
            Assert.True(view.Count > 4);
            Assert.Equal(poly[0], view[0]);

            var line = new PolyLine2d(new[] { V(0, 0), V(1, 0), V(2, 0), V(3, 0) });
            var lineView = line.Vertices;
            line.Simplify(0, 0.01);
            Assert.Equal(new[] { V(0, 0), V(3, 0) }, lineView.ToArray());
        }

        [Fact]
        public void SetVertices_ItsOwnList_KeepsThePoints()
        {
            var list = new List<Vector2d> { V(0, 0), V(1, 0), V(0, 1) };
            var poly = new Polygon2d();
            poly.SetVertices(list, true);
            int stamp = poly.Timestamp;
            poly.SetVertices(list, false);
            Assert.Equal(3, poly.VertexCount);
            Assert.Equal(3, list.Count);
            Assert.True(poly.Timestamp > stamp);
        }

        [Fact]
        public void AppendVertices_OfItself_AppendsOnce()
        {
            var line = new PolyLine2d(new[] { V(0, 0), V(1, 0) });
            line.AppendVertices(line);
            Assert.Equal(new[] { V(0, 0), V(1, 0), V(0, 0), V(1, 0) }, line.Vertices.ToArray());

            var reversed = new PolyLine2d(new[] { V(0, 0), V(1, 0) });
            reversed.AppendVertices(reversed.Vertices.Reverse());
            Assert.Equal(new[] { V(0, 0), V(1, 0), V(1, 0), V(0, 0) }, reversed.Vertices.ToArray());

            var viewed = new PolyLine2d(new[] { V(0, 0), V(1, 0) });
            viewed.AppendVertices(viewed.Vertices);
            Assert.Equal(4, viewed.VertexCount);
        }

        // a square with a point in the middle of each side, closed by repeating the first point
        static Vector2d[] ClosedRing(double closingOffset) => new[] {
            V(0, 0), V(5, -1), V(10, 0), V(11, 5), V(10, 10), V(5, 11), V(0, 10), V(-1, 5), V(0, closingOffset) };

        [Theory]
        [InlineData(0.0, 0.0)]
        [InlineData(0.0, 0.01)]
        [InlineData(0.005, 0.0)]
        public void Simplify_ClosedRing_DropsTheRepeatedFirstPoint(double closingOffset, double lineTolerance)
        {
            var poly = new Polygon2d(ClosedRing(closingOffset));
            poly.Simplify(0.01, lineTolerance);
            Assert.Equal(ClosedRing(closingOffset).Take(8).ToArray(), poly.Vertices.ToArray());
        }

        [Fact]
        public void Simplify_LastPointAwayFromTheFirst_Stays()
        {
            var poly = new Polygon2d(ClosedRing(0.02));
            poly.Simplify(0.01, 0.0);
            Assert.Equal(9, poly.VertexCount);
        }

        [Fact]
        public void Simplify_SeveralPointsAtTheStart_KeepsThreeAtLeast()
        {
            var triangle = new Polygon2d(new[] { V(0, 0), V(10, 0), V(5, 8), V(0.004, 0.02), V(0.003, 0.004), V(0, 0) });
            triangle.Simplify(0.01, 0.0);
            Assert.Equal(new[] { V(0, 0), V(10, 0), V(5, 8), V(0.004, 0.02) }, triangle.Vertices.ToArray());

            var small = new Polygon2d(new[] { V(0, 0), V(10, 0), V(5, 8), V(0, 0) });
            small.Simplify(100, 0.0);
            Assert.Equal(3, small.VertexCount);
        }

        [Fact]
        public void Simplify_RepeatedFirstPointRule_NeverGoesBelowThree()
        {
            var needle = new Polygon2d(new[] { V(0, 0), V(10, 0), V(0, 0.001) });
            needle.Simplify(0.01, 0.0);
            Assert.Equal(new[] { V(0, 0), V(10, 0), V(0, 0.001) }, needle.Vertices.ToArray());

            var triangle = new Polygon2d(new[] { V(0, 0), V(10, 0), V(5, 8), V(0, 0) });
            triangle.Simplify(0.01, 0.0);
            Assert.Equal(new[] { V(0, 0), V(10, 0), V(5, 8) }, triangle.Vertices.ToArray());
        }

        [Fact]
        public void Simplify_TwoLastPointsNearTheFirst_BothRemoved()
        {
            var poly = new Polygon2d(new[] { V(0, 0), V(10, 0), V(5, 8), V(2, 2), V(0, 0.008), V(0, -0.008) });
            poly.Simplify(0.01, 0.0);
            Assert.Equal(new[] { V(0, 0), V(10, 0), V(5, 8), V(2, 2) }, poly.Vertices.ToArray());
        }

        [Fact]
        public void AppendVertices_LazySequenceOverItself_AppendsOnce()
        {
            var poly = new Polygon2d(new[] { V(0, 0), V(1, 0), V(1, 1) });
            poly.AppendVertices(poly.Vertices.Select(v => v + V(2, 0)));
            Assert.Equal(new[] { V(0, 0), V(1, 0), V(1, 1), V(2, 0), V(3, 0), V(3, 1) }, poly.Vertices.ToArray());
        }

        public static IEnumerable<object[]> Frames() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void Simplify_ClosedRing_SameInEveryFrame(string name)
        {
            Similarity frame = Similarity.All2D().First(s => s.Name == name);
            var expected = new Polygon2d(ClosedRing(0.005));
            expected.Simplify(0.01, 0.002);
            var poly = new Polygon2d(ClosedRing(0.005).Select(frame.Apply2d));
            poly.Simplify(frame.ApplyLength(0.01), frame.ApplyLength(0.002));
            Assert.Equal(8, expected.VertexCount);
            Assert.Equal(expected.VertexCount, poly.VertexCount);
            double tolerance = frame.IsExact ? 0 : 8 * frame.Resolution(11);
            for (int i = 0; i < expected.VertexCount; ++i)
                Assert.True(expected[i].Distance(frame.Inverse2d(poly[i])) <= tolerance, name + " vertex " + i);
        }
    }
}
