using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Arrangement2d where an end lies on an edge only up to rounding, edges overlap, or ends are merged with vertices (#3930, wave T10).
    /// </summary>
    public class Arrangement2dRoundingTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);

        static Arrangement2d Build(IEnumerable<(Vector2d A, Vector2d B)> segments, double? snapTolerance = null, double scale = 1)
        {
            var arrangement = new Arrangement2d(new AxisAlignedBox2d(-10 * scale, -10 * scale, 20 * scale, 20 * scale));
            if (snapTolerance.HasValue)
                arrangement.VertexSnapTol = snapTolerance.Value;
            foreach (var (a, b) in segments)
                arrangement.Insert(a, b);
            return arrangement;
        }

        static double Distance(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d d = b - a;
            double t = Math.Max(0, Math.Min(1, (p - a).Dot(d) / d.LengthSquared));
            return (p - (a + t * d)).Length;
        }

        // what a planar arrangement must not have; 'near' is far above the rounding of the coordinates used here
        static void AssertArrangement(Arrangement2d arrangement, List<(Vector2d A, Vector2d B)> segments, double near)
        {
            DGraph2 graph = arrangement.Graph;
            var edges = graph.EdgeIndices().Select(e => graph.GetEdgeV(e)).Select(e => (e.a, e.b, A: graph.GetVertex(e.a), B: graph.GetVertex(e.b))).ToList();
            foreach (var e in edges)
                Assert.True(e.A.Distance(e.B) > near, $"edge of no length at {e.A}");
            foreach (int v in graph.VertexIndices()) {
                Vector2d p = graph.GetVertex(v);
                foreach (var e in edges)
                    Assert.True(e.a == v || e.b == v || Distance(p, e.A, e.B) > near, $"vertex {p} on the unsplit edge {e.A} - {e.B}");
            }
            for (int i = 0; i < edges.Count; ++i) {
                for (int j = i + 1; j < edges.Count; ++j) {
                    Vector2d a = edges[i].A, b = edges[i].B, c = edges[j].A, d = edges[j].B;
                    bool cross = ExactPredicates.Orient2d(a, b, c) * ExactPredicates.Orient2d(a, b, d) < 0 &&
                        ExactPredicates.Orient2d(c, d, a) * ExactPredicates.Orient2d(c, d, b) < 0;
                    double gap = Math.Min(Math.Min(Distance(c, a, b), Distance(d, a, b)), Math.Min(Distance(a, c, d), Distance(b, c, d)));
                    Assert.False(cross && gap > near, $"edges {a} - {b} and {c} - {d} cross");
                }
            }
            foreach (var (a, b) in segments) {
                for (int k = 0; k <= 16; ++k) {
                    Vector2d p = a + (k / 16.0) * (b - a);
                    Assert.True(edges.Any(e => Distance(p, e.A, e.B) < 1000 * near + 2 * arrangement.VertexSnapTol), $"input point {p} lost");
                }
            }
        }

        [Fact]
        public void EndOnTheMiddleOfAnIntegerSegment_SplitsIt()
        {
            var segments = new List<(Vector2d, Vector2d)> { (V(0, 0), V(2, 4)), (V(1, 2), V(3, 1)) };
            Arrangement2d arrangement = Build(segments);
            AssertArrangement(arrangement, segments, 1e-9);
            Assert.Equal(4, arrangement.Graph.VertexCount);
            Assert.Equal(3, arrangement.Graph.EdgeCount);
        }

        [Fact]
        public void EndRoundedBesideASegmentAtASmallAngle_SplitsIt()
        {
            var segments = new List<(Vector2d, Vector2d)> {
                (V(2.54526634, 4.88757009), V(0.30774725, 7.88349333)), (V(1.95402840, 5.67920735), V(3.20574602, 4.00279039)) };
            // (the second segment starts on the first one, at an angle of 4e-4)
            Vector2d a = segments[0].Item1, b = segments[0].Item2;
            segments[1] = (a + 0.2643 * (b - a), segments[1].Item2);
            AssertArrangement(Build(segments), segments, 1e-9);
        }

        [Fact]
        public void OverlappingEdgesWhoseCentresNearlyCoincide_AreMerged()
        {
            var segments = new List<(Vector2d, Vector2d)> {
                (V(1.7000000000000002, 2), V(1.7000000000000002, 1)), (V(1.8, 1.4), V(0.9, 1.4)),
                (V(1.2000000000000002, 1.4000000000000001), V(1.4000000000000001, 1.4000000000000001)) };
            AssertArrangement(Build(segments), segments, 1e-9);
        }

        [Fact]
        public void EndsMergedWithVertices_CrossingsAreThoseOfTheEdge()
        {
            var segments = new List<(Vector2d, Vector2d)> { (V(0, 0), V(0, -1)), (V(1, 1e-6), V(1, -10)), (V(0, 5e-6), V(10, 5e-6)) };
            AssertArrangement(Build(segments), segments, 1e-9);
        }

        [Fact]
        public void VertexSnapTolOfZero_MergesEqualPoints()
        {
            var segments = new List<(Vector2d, Vector2d)> { (V(0, 0), V(2, 0)), (V(2, 0), V(2, 2)), (V(2, 2), V(0, 2)), (V(0, 2), V(0, 0)) };
            Arrangement2d arrangement = Build(segments, snapTolerance: 0);
            AssertArrangement(arrangement, segments, 1e-9);
            Assert.Equal(4, arrangement.Graph.VertexCount);
            Assert.Equal(4, arrangement.Graph.EdgeCount);
        }

        public static IEnumerable<object[]> Moves() => new[] {
            new object[] { "grid", 1.0, 0.0, 0.0 }, new object[] { "decimal", 0.1, 0.0, 0.0 }, new object[] { "rotated", 1.0, 0.3, 0.0 },
            new object[] { "utm", 1.0, 0.3, 512345.6 }, new object[] { "small", 0.01, 0.3, 0.0 } };

        [Theory]
        [MemberData(nameof(Moves))]
        public void RandomGridSegments_VertexSnapTolOfZero(string name, double scale, double angle, double offset)
        {
            RandomGridSegments(name, scale, angle, offset, snapTolerance: 0);
        }

        // integer grids have many shared points, ends on segments and overlaps; turned or moved, those hold only up to rounding
        [Theory]
        [MemberData(nameof(Moves))]
        public void RandomGridSegments_NoUnsplitEdges(string name, double scale, double angle, double offset)
        {
            RandomGridSegments(name, scale, angle, offset, snapTolerance: null);
        }

        static void RandomGridSegments(string name, double scale, double angle, double offset, double? snapTolerance)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle);
            var origin = V(offset, offset);
            for (int seed = 0; seed < 100; ++seed) {
                var random = new Random(seed);
                Vector2d Next()
                {
                    double x = random.Next(7), y = random.Next(7);
                    return origin + scale * V(c * x - s * y, s * x + c * y);
                }
                var segments = new List<(Vector2d, Vector2d)>();
                while (segments.Count < 8) {
                    Vector2d a = Next(), b = Next();
                    if (a.Distance(b) > 0)
                        segments.Add((a, b));
                }
                var arrangement = new Arrangement2d(new AxisAlignedBox2d(offset - 10, offset - 10, offset + 20, offset + 20));
                if (snapTolerance.HasValue)
                    arrangement.VertexSnapTol = snapTolerance.Value;
                foreach (var (a, b) in segments)
                    arrangement.Insert(a, b);
                try { AssertArrangement(arrangement, segments, offset == 0 ? 1e-9 * scale : 1e-7); }
                catch (Exception e) { throw new Xunit.Sdk.XunitException($"{name}, seed {seed}: {e.Message}"); }
            }
        }

        // segments that are clearly apart stay two edges (review of the change)
        static void AssertApart(Vector2d a, Vector2d b, Vector2d c, Vector2d d, double? snapTolerance = null)
        {
            Arrangement2d arrangement = Build(new[] { (a, b), (c, d) }, snapTolerance);
            Assert.Equal(4, arrangement.Graph.VertexCount);
            Assert.Equal(2, arrangement.Graph.EdgeCount);
            foreach (int v in arrangement.Graph.VertexIndices()) {
                Vector2d p = arrangement.Graph.GetVertex(v);
                Assert.True(p == a || p == b || p == c || p == d, $"{p} is no input point");
            }
        }

        [Fact]
        public void VeryShortEdge_DoesNotReachAlongItsLine()
        {
            const double d = 1.5e-13;
            var segments = new[] { (V(1, 0), V(5, 0)), (V(2, d), V(6, d)), (V(3, -1), V(3, 1)) };
            int edges = Build(segments).Graph.EdgeCount;
            Arrangement2d arrangement = Build(segments.Concat(new[] { (V(-10, d / 2), V(-9, d / 2)) }));
            Assert.Equal(edges + 1, arrangement.Graph.EdgeCount);
        }

        [Theory]
        [InlineData(1e6, 1e6, 2e-5)]
        [InlineData(632000.0, 5712000.0, 1e-4)]
        public void NearlyCollinearEnds_AGapAboveTheSnapToleranceStays(double x, double y, double gap)
        {
            Vector2d o = V(x, y);
            AssertApart(o + V(-50, -2.5e-7), o + V(50, 2.5e-7), o + V(50 + gap, 0), o + V(150, 0));
            AssertApart(o + V(-1, -1e-4 * (1 + gap / 2)), o + V(-gap / 2, -1e-4 * gap / 2), o + V(gap / 2, 0), o + V(1, 0));
        }

        [Fact]
        public void VeryLongSegment_DoesNotReachAcrossAGap()
        {
            AssertApart(V(0.5, 0.01), V(0.5, 1), V(0, 0), V(1e12, 0));
            AssertApart(V(0, 1), V(0, 2), V(-1e18, -7), V(1e18, -7));
        }

        [Theory]
        [InlineData(1e160)]
        [InlineData(1e300)]
        [InlineData(1e-300)]
        public void CoordinatesAtTheEndsOfTheRange(double s)
        {
            AssertApart(V(0, 0), V(s, s), V(3 * s, 0), V(4 * s, s), snapTolerance: s < 1 ? 0 : (double?)null);
        }

        [Fact]
        public void PowerOfTwoScales_SameGraphBitForBit()
        {
            var random = new Random(7);
            var segments = new List<(Vector2d, Vector2d)>();
            while (segments.Count < 40) {
                Vector2d a = V(random.Next(30) * 0.1, random.Next(30) * 0.1), b = V(random.Next(30) * 0.1, random.Next(30) * 0.1);
                if (a != b)
                    segments.Add((a, b));
            }
            static string Text(DGraph2 graph, double scale) => string.Join(";", graph.VertexIndices().Select(v => { Vector2d p = graph.GetVertex(v) / scale; return p.x.ToString("R") + " " + p.y.ToString("R"); })) +
                "|" + string.Join(";", graph.EdgeIndices().Select(e => graph.GetEdgeV(e).ToString()));
            string reference = Text(Build(segments, 1e-5).Graph, 1);
            Assert.Equal(reference, Text(Build(segments, 1e-5).Graph, 1));
            foreach (double scale in new[] { 1.0 / 1024, 1024.0 }) {
                var scaled = segments.Select(p => (scale * p.Item1, scale * p.Item2)).ToList();
                Assert.Equal(reference, Text(Build(scaled, 1e-5 * scale, scale).Graph, scale));
            }
        }
    }
}
