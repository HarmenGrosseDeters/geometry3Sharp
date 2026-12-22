using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regressions of 2D polygon operations and boundary loop operations: PolySimplification2 cutting off spikes and
    /// corners of small loops, minimal box / hull with epsilon 0, the area of a mirrored GeneralPolygon2d, PolyOffset
    /// with a repeated vertex, PolyLine2d.Trim changing the input on refusal and
    /// MeshExtrudeLoop on a reversed loop.
    /// </summary>
    public class PolygonLoopFixesTests
    {
        static List<Vector2d> Points(params double[] c) => new Polygon2d(c).Vertices.ToList();

        static double MaxDistance(IEnumerable<Vector2d> points, IList<Vector2d> line, bool loop)
        {
            int n = line.Count;
            return points.Max(p => Math.Sqrt(Enumerable.Range(0, loop ? n : n - 1)
                .Min(i => new Segment2d(line[i], line[(i + 1) % n]).DistanceSquared(p))));
        }

        static List<Vector2d> Simplify(IEnumerable<Vector2d> input, bool loop, Similarity s)
        {
            var moved = input.Select(s.Apply2d).ToArray();
            PolySimplification2 simp = loop ? new PolySimplification2(new Polygon2d(moved)) : new PolySimplification2(new PolyLine2d(moved));
            simp.StraightLineDeviationThreshold = s.ApplyLength(0.01);
            simp.SimplifyDeviationThreshold = s.ApplyLength(0.2);
            simp.PreserveStraightSegLen = s.ApplyLength(2);
            simp.Simplify();
            return simp.Result.Select(s.Inverse2d).ToList();
        }

        // spikes along a line, a spike at the start vertex, and two small loops of real mesh slices where the fixed
        // three points of the tiny case missed a corner by 0.5 to 1.2
        static readonly (double[] pts, bool loop)[] SimplifyCases = {
            (new double[] { 0, 0, 100, 0, 10, 0, 10, 10 }, true),
            (new double[] { 0, 0, 100, 0, 10, 0, 10, 10 }, false),
            (new double[] { 0, 0, 1, 0, 0.5, 0 }, false),
            (new double[] { 10, 0, 0, 0, 20, 0, 20, 10 }, false),     // spike behind the start of the segment
            (new double[] { 100, 0, 10, 0, 10, 10, 0, 10, 0, 0, 10, 0 }, true),
            (new double[] { 0, 0, 0.1, -0.05, 0.2, -0.06, 1.2, 0, 0.1, 0.05 }, true),
            (new double[] { 0, 0, 0.6, -0.1, 1.2, 0, 0.6, 0.6, 0.1, 0.05 }, true),
        };

        public static IEnumerable<object[]> SimplifyFrames() =>
            from i in Enumerable.Range(0, SimplifyCases.Length) from s in Similarity.All2D() select new object[] { i, s.Name };

        [Theory]
        [MemberData(nameof(SimplifyFrames))]
        public void PolySimplification2_KeepsSpikesAndCorners(int index, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            (double[] pts, bool loop) = SimplifyCases[index];
            List<Vector2d> input = Points(pts);
            List<Vector2d> result = Simplify(input, loop, s);
            Assert.True(MaxDistance(input, result, loop) <= 0.42, $"deviation {MaxDistance(input, result, loop)}");
            if (s.IsExact)
                Assert.Equal(Simplify(input, loop, Similarity.Identity), result);
        }

        static bool CrossesItself(IList<Vector2d> q)
        {
            int n = q.Count;
            for (int i = 0; i < n; ++i)
                for (int j = i + 2; j < n; ++j) {
                    Vector2d a = q[i], b = q[(i + 1) % n], c = q[j], d = q[(j + 1) % n];
                    if ((i != 0 || j != n - 1) && (b - a).DotPerp(c - a) * (b - a).DotPerp(d - a) < 0
                        && (d - c).DotPerp(a - c) * (d - c).DotPerp(b - c) < 0)
                        return true;
                }
            return false;
        }

        [Fact]
        public void PolySimplification2_CountCrossings_OnlyProperCrossings()
        {
            Assert.Equal(1, PolySimplification2.CountCrossings(Points(0, 0, 1, 1, 1, 0, 0, 1), true));
            // only the closing edge crosses: none in the open line
            Assert.Equal(1, PolySimplification2.CountCrossings(Points(0, 0, 1, 0, 0, 1, 1, 1), true));
            Assert.Equal(0, PolySimplification2.CountCrossings(Points(0, 0, 1, 0, 0, 1, 1, 1), false));
            // a concave loop in all orientations: the line of one edge separates another edge's ends, no crossing
            var concave = Points(0, 0, 10, 0, 10, 5, 5, 5, 5, 10, 0, 10);
            var spike = Points(0, 0, 10, 0, 10, 5, 15, 0, 5, 0, 5, -5, 0, -5);      // two edges overlap on one line
            for (int k = 0; k < 64; ++k) {
                var turn = new Matrix2d(k * Math.PI / 32);
                var mirror = (k % 2 == 0) ? 1.0 : -1.0;
                Assert.Equal(0, PolySimplification2.CountCrossings(concave.Select(p => turn * new Vector2d(mirror * p.x, p.y)).ToList(), true));
                // edges that overlap on one line, rounded off it
                Assert.Equal(0, PolySimplification2.CountCrossings(spike.Select(p => turn * p + new Vector2d(632117.25, 5712043.5)).ToList(), true));
                Assert.Equal(0, PolySimplification2.CountCrossings(spike.Select(p => turn * p).ToList(), true));
            }
        }

        // with the given threshold the result of this loop (which does not cross itself) crosses itself at 4 vertices;
        // a smaller threshold gives a simple one, within the given one
        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void PolySimplification2_KeptSpikes_MakeNoNewCrossing(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            List<Vector2d> input = Points(1.5, 0.6, 1.4, 0.4, 1.4, 0.7, 0.1, 0.8, 1.7, 0.7);
            Assert.False(CrossesItself(input));
            List<Vector2d> result = Simplify(input, true, s);
            Assert.False(CrossesItself(result));
            Assert.True(MaxDistance(input, result, true) <= 0.42);
            if (s.IsExact)
                Assert.Equal(Simplify(input, true, Similarity.Identity), result);
        }

        // no threshold helps here: the result is the one with the spike cut off, as before
        [Fact]
        public void PolySimplification2_KeptSpikes_FallBackWhenEveryThresholdCrosses()
        {
            List<Vector2d> input = Points(0.02, 0.03, 0.22, 0.09, 0.22, 0.25, 0.25, 0.27, 0.02, 0.12, 0.22, 0.1, 0.29, 0.05);
            Assert.False(CrossesItself(input));
            Assert.Equal(Points(0.02, 0.03, 0.22, 0.25, 0.22, 0.1), Simplify(input, true, Similarity.Identity));
        }

        // the input crosses itself, and so does the result with the spike cut off: the spike stays
        [Fact]
        public void PolySimplification2_CrossingInput_KeepsSpike()
        {
            List<Vector2d> input = Points(0, 0, 10, 10, 10, 0, 0, 10, 0, 5, -20, 5, -1, 5);
            List<Vector2d> result = Simplify(input, true, Similarity.Identity);
            Assert.True(MaxDistance(input, result, true) <= 0.42);

            input = Points(0.7, 0.2, 0.5, 0.2, 0.7, 0.9, 0.2, 0.6, 1.2, 0.5, 2, 1, 2, 0);
            Assert.Equal(Points(0.7, 0.2, 0.7, 0.9, 0.2, 0.6, 1.2, 0.5, 2, 1, 2, 0), Simplify(input, true, Similarity.Identity));
        }

        // a vertex less than twice the threshold past the end of a segment is measured to its line, as before
        [Fact]
        public void PolySimplification2_SmallOvershoot_AsBefore()
        {
            Assert.Equal(Points(0, 0, 1, 0), Simplify(Points(0, 0, 1.3, 0.05, 1, 0), false, Similarity.Identity));
            Assert.Equal(Points(0, 0, 1.5, 0.05, 1, 0), Simplify(Points(0, 0, 1.5, 0.05, 1, 0), false, Similarity.Identity));
        }

        // the vertices a small loop adds come back in the order of the loop
        [Fact]
        public void PolySimplification2_SmallLoops_KeepTheOrder()
        {
            var random = new Random(5);
            for (int k = 0; k < 2000; ++k) {
                // all points within one threshold of the first one, so most loops collapse and the fixed points are refined
                List<Vector2d> input = Enumerable.Range(0, 5 + random.Next(8))
                    .Select(i => { double a = 2 * Math.PI * random.NextDouble(); return new Vector2d(0.24 * Math.Cos(a), 0.24 * Math.Sin(a)); }).ToList();
                input[0] = Vector2d.Zero;
                var simp = new PolySimplification2(new Polygon2d(input)) { SimplifyDeviationThreshold = 0.25, StraightLineDeviationThreshold = 0 };
                simp.Simplify();
                List<int> order = simp.Result.Select(p => input.IndexOf(p)).ToList();
                int first = order.IndexOf(order.Min());        // a loop may start at any of its vertices
                order = order.Skip(first).Concat(order.Take(first)).ToList();
                Assert.Equal(order.OrderBy(i => i), order);
                Assert.True(MaxDistance(input, simp.Result, true) <= 2 * 0.25);
            }
        }

        // many long parallel edges are cheap when sorted along the other axis
        [Fact]
        public void PolySimplification2_CountCrossings_SortsAcrossTheLongEdges()
        {
            var comb = Enumerable.Range(0, 12000).Select(i => new Vector2d(((i + 1) / 2) % 2 == 0 ? 0 : 1000, i / 2)).ToList();
            Assert.Equal(0, PolySimplification2.CountCrossings(comb, false));
        }

        // long edges that all overlap in x and in y: counting gives up instead of comparing all pairs
        [Fact]
        public void PolySimplification2_CountCrossings_GivesUpOnTooManyPairs()
        {
            var zigzag = Enumerable.Range(0, 6000).Select(i => (i % 2 == 0) ? new Vector2d(i * 1e-6, 0) : new Vector2d(1 + i * 1e-6, 1)).ToList();
            Assert.Equal(-1, PolySimplification2.CountCrossings(zigzag, false));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void MinimalBoundingBox_EpsilonZero_ContainsThePoints(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var points = Points(0, 0, 4, 0, 5, 3, 1, 2).Select(s.Apply2d).ToArray();
            var poly = new Polygon2d(points);
            Box2d box = poly.MinimalBoundingBox(0);
            Box2d usual = poly.MinimalBoundingBox(1e-12 * s.Scale);
            Assert.True(box.Area > 0);
            Assert.Equal(usual.Area, box.Area, 1e-9 * usual.Area);
            Assert.All(points, p => {
                Assert.True(Math.Abs((p - box.Center).Dot(box.AxisX)) <= box.Extent.x * (1 + 1e-6));
                Assert.True(Math.Abs((p - box.Center).Dot(box.AxisY)) <= box.Extent.y * (1 + 1e-6));
            });
        }

        [Fact]
        public void ConvexHull2_EpsilonZero_PointAndLine()
        {
            var point = new ConvexHull2(Points(1, 1, 1, 1, 1, 1), 0, QueryNumberType.QT_DOUBLE);
            var line = new ConvexHull2(Points(0, 0, 1, 1, 3, 3, 2, 2), 0, QueryNumberType.QT_DOUBLE);
            var triangle = new ConvexHull2(Points(0, 0, 1, 0, 0, 1), 0, QueryNumberType.QT_DOUBLE);
            Assert.Equal(0, point.Dimension);
            Assert.Equal(1, line.Dimension);
            Assert.Equal(2, triangle.Dimension);
            Assert.Equal(3, triangle.NumSimplices);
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

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void PolyOffset_RepeatedVertex_SameAsWithoutIt(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // repeated in the middle, three times in a row, and across the start
            var poly = new Polygon2d(Points(0, 0, 0, 0, 2, 0, 2, 0, 2, 0, 2, 2, 0, 2, 0, 0).Select(s.Apply2d).ToArray());
            poly.PolyOffset(s.ApplyLength(0.5));
            Assert.Equal(9 * s.Scale * s.Scale, poly.Area, 1e-5 * s.Scale * s.Scale);
            // every copy of a vertex moves to the offset corner, not onto one of its two edges
            var corners = Points(-0.5, -0.5, 2.5, -0.5, 2.5, 2.5, -0.5, 2.5).Select(s.Apply2d).ToArray();
            Assert.All(poly.Vertices, v => Assert.Contains(corners, c => c.Distance(v) < 1e-5 * s.Scale));
        }

        [Fact]
        public void PolyLine2d_Trim_Refusal_LeavesTheLine()
        {
            var line = new PolyLine2d(Points(0, 0, 2, 0).ToArray());
            Assert.False(line.Trim(1));
            Assert.Equal(Points(0, 0, 2, 0), line.Vertices);
            var view = line.Vertices;
            Assert.True(line.Trim(0.5));
            Assert.Equal(Points(0.5, 0, 1.5, 0), view);
            Assert.Equal(Points(0.5, 0, 1.5, 0), line.Vertices);
        }

        // trimming the end succeeds and the start then refuses, by rounding, at one ulp below half the length
        [Fact]
        public void PolyLine2d_Trim_RoundingRefusal_LeavesTheLine()
        {
            double[] pts = { 0.1, 0.3, 0.4, 0.8, 0.5, 0.1, 0.5, 0.2 };
            var line = new PolyLine2d(Points(pts).ToArray());
            Assert.False(line.Trim(0.6951009853355388));
            Assert.Equal(Points(pts), line.Vertices);
        }

        static DMesh3 Tube(int around, int rows, Similarity s)
        {
            var m = new DMesh3();
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * i / around;
                    m.AppendVertex(s.Apply(new Vector3d(Math.Cos(a), y * 0.3 + 1, Math.Sin(a))));
                }
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < around; ++i) {
                    int a = y * around + i, b = y * around + (i + 1) % around;
                    m.AppendTriangle(a, a + around, b + around);
                    m.AppendTriangle(a, b + around, b);
                }
            return m;
        }

        static EdgeLoop BottomLoop(DMesh3 m) => new MeshBoundaryLoops(m).Loops.OrderBy(l => l.Vertices.Min()).First();

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void MeshExtrudeLoop_ReversedLoop_RefusedAndUnchanged(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Tube(8, 2, s);
            var reversed = EdgeLoop.FromVertices(m, Enumerable.Reverse(BottomLoop(m).Vertices).ToArray());
            DMesh3 before = new DMesh3(m);
            Assert.False(new MeshExtrudeLoop(m, reversed).Extrude());
            Assert.Equal("", Invariance.Difference(before, m));
            Assert.True(new MeshExtrudeLoop(m, BottomLoop(m)).Extrude());
            ResultChecks.AssertValid(m, s.Name);
        }

        [Fact]
        public void MeshExtrudeLoop_ReversedTriangleHole_Refused()
        {
            DMesh3 m = Tube(8, 4, Similarity.Identity);
            m.RemoveTriangle(m.TriangleIndices().First(t => Math.Abs(m.GetTriCentroid(t).y - 1.5) < 0.15), false);
            var hole = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Length == 3);
            var reversed = EdgeLoop.FromVertices(m, Enumerable.Reverse(hole.Vertices).ToArray());
            Assert.False(new MeshExtrudeLoop(m, reversed).Extrude());
        }
    }
}
