using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DGraph2Util.ChainOpenPaths, VertexLaplacian and FindRayIntersection, and DGraph2Resampler with fixed edges and on long flat curves
    /// (#3930, wave R10).
    /// </summary>
    public class DGraph2ChainRayResampleTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);

        static PolyLine2d Path(params double[] xy)
        {
            var p = new PolyLine2d();
            for (int i = 0; i < xy.Length; i += 2) p.AppendVertex(V(xy[i], xy[i + 1]));
            return p;
        }

        static DGraph2Util.Curves Chain(params PolyLine2d[] paths)
        {
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d>(paths) };
            DGraph2Util.ChainOpenPaths(c);
            return c;
        }

        static DGraph2 Graph(double[] xy, params int[] edges)
        {
            var g = new DGraph2();
            for (int i = 0; i < xy.Length; i += 2) g.AppendVertex(V(xy[i], xy[i + 1]));
            for (int i = 0; i < edges.Length; i += 2) g.AppendEdge(edges[i], edges[i + 1]);
            return g;
        }

        static string Text(DGraph2Util.Curves c) => string.Join(" | ", c.Loops.Select(l => "loop " + string.Join(" ", l.Vertices.Select(v => "(" + v + ")")))
            .Concat(c.Paths.Select(l => "path " + string.Join(" ", l.Vertices.Select(v => "(" + v + ")")))));

        // ---- ChainOpenPaths -----------------------------------------------------------------------------------------------

        /// <summary> A triangle in 3 paths and a square in 2: each end meets exactly one other. </summary>
        [Fact]
        public void Chain_TwoRings_LeaveNoPath()
        {
            DGraph2Util.Curves c = Chain(Path(0, 0, 1, 0), Path(1, 0, 0, 1), Path(0, 1, 0, 0), Path(10, 0, 11, 0, 11, 1), Path(11, 1, 10, 1, 10, 0));
            Assert.Equal(new[] { 3, 4 }, c.Loops.Select(l => l.VertexCount).OrderBy(n => n));
            Assert.Empty(c.Paths);
        }

        /// <summary> Three routes join (0,0) and (4,0): both are junctions, so there is no loop, and each route becomes one path. </summary>
        [Fact]
        public void Chain_RoutesBetweenTwoJunctions_AreOnePathEach()
        {
            DGraph2Util.Curves c = Chain(Path(0, 0, 1, 0), Path(1, 0, 2, 0), Path(2, 0, 3, 0), Path(3, 0, 4, 0), Path(0, 0, 2, 1, 4, 0), Path(4, 0, 2, -1, 0, 0));
            Assert.Empty(c.Loops);
            Assert.Equal(new[] { 3, 3, 5 }, c.Paths.Select(p => p.VertexCount).OrderBy(n => n));
        }

        /// <summary> Two paths from (1,0) to a junction at (0,0): they meet alone at (1,0), so they are joined there and not at the junction. </summary>
        [Fact]
        public void Chain_TwoPathsWithBothEndsInCommon_AreJoinedAtTheFreeEnd()
        {
            DGraph2Util.Curves c = Chain(Path(1, 0, 0.5, 1, 0, 0), Path(1, 0, 0.5, -1, 0, 0), Path(0, 0, -1, 1, -2, 0), Path(0, 0, -1, -1, -2, 0));
            Assert.Empty(c.Loops);
            Assert.Equal(2, c.Paths.Count);
            Assert.All(c.Paths, p => Assert.True(p.VertexCount == 5 && p.Start == Vector2d.Zero && p.End == Vector2d.Zero, Text(c)));
        }

        /// <summary> Two closed squares and a bar between them: three ends meet at both ends of the bar, and nothing is lost. </summary>
        [Fact]
        public void Chain_ClosedPathsAndABar_StayApart()
        {
            DGraph2Util.Curves c = Chain(Path(0, 0, 1, 0, 1, 1, 0, 1, 0, 0), Path(0, 0, -5, 0), Path(-5, 0, -6, 0, -6, -1, -5, -1, -5, 0));
            Assert.Empty(c.Loops);
            Assert.Equal(new[] { 4.0, 4.0, 5.0 }, c.Paths.Select(p => p.ArcLength).OrderBy(l => l));
        }

        /// <summary> Three ends in a row, each closer than epsilon to the next one only: the middle one has two partners, so nothing is joined. </summary>
        [Fact]
        public void Chain_AmbiguousWithinEpsilon_IsNotJoined()
        {
            var paths = new[] { Path(0, 0, 0, 5, 10, 5, 10, 0), Path(0.09, 0, 5, 2, 10, 0), Path(0.18, 0, 5, -5, 10, 0) };
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d>(paths) };
            DGraph2Util.ChainOpenPaths(c, 0.1);
            Assert.Empty(c.Loops);
            Assert.Equal(3, c.Paths.Count);
        }

        /// <summary> The ends that meet at 0 are exactly epsilon apart from the other ends of the same paths: the loop goes around once. </summary>
        [Fact]
        public void Chain_GapOfEpsilon_LoopDoesNotTurnBack()
        {
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d>() { Path(0, 0, 5, 5, 0.25, 0), Path(0, 0, -3, 1, -3, -1, 0.25, 0) } };
            DGraph2Util.ChainOpenPaths(c, 0.25);
            Assert.Empty(c.Paths);
            Assert.Equal(new[] { V(0, 0), V(5, 5), V(0.25, 0), V(-3, -1), V(-3, 1) }, Assert.Single(c.Loops).Vertices);
        }

        /// <summary> Ends 1.5 epsilon apart do not meet, at the start of a path or at its end. </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Chain_EndsFartherThanEpsilon_DoNotMeet(bool turned)
        {
            // at (0,0) the two ends meet; at (5,0) they are 0.15 apart, and a closed path keeps the two from being dangling
            PolyLine2d p = Path(0, 0, 2, 3, 5, 0), q = Path(0, 0, 2, -3, 5.15, 0);
            if (turned) { p.Reverse(); q.Reverse(); }
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d>() { p, q, Path(5, 0, 6, 1, 6, 0.5, 5, 0), Path(5.15, 0, 6, -1, 6, -0.5, 5.15, 0) } };
            DGraph2Util.ChainOpenPaths(c, 0.1);
            Assert.Empty(c.Loops);
            Assert.Equal(new[] { 4, 4, 5 }, c.Paths.Select(l => l.VertexCount).OrderBy(n => n));
        }

        /// <summary> A path that is closed within epsilon stays a path, also with a closing piece shorter than epsilon. </summary>
        [Fact]
        public void Chain_ClosedWithinEpsilon_StaysAPath()
        {
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d>() { Path(0, 0, 10, 0, 10, 10, 0, 0.05), Path(0, 0.05, 0, 0) } };
            DGraph2Util.ChainOpenPaths(c, 0.1);
            Assert.Empty(c.Loops);
            Assert.Equal(2, c.Paths.Count);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Chain_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rnd = new Random(6);
            for (int k = 0; k < 50; ++k) {
                Vector2d[] pts = Enumerable.Range(0, 12).Select(i => V(10 * rnd.NextDouble(), 10 * rnd.NextDouble())).ToArray();
                Vector2d[] moved = pts.Select(s.Apply2d).ToArray();
                int[][] ids = Enumerable.Range(0, 12).Select(i => new[] { rnd.Next(6), 6 + rnd.Next(6), rnd.Next(6) }).ToArray();
                string chained(Vector2d[] p, double scale)
                {
                    var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = ids.Select(t => new PolyLine2d(t.Select(i => p[i]))).ToList() };
                    DGraph2Util.ChainOpenPaths(c, 1e-4 * scale);
                    string name_of(IEnumerable<Vector2d> v) => string.Join(" ", v.Select(x => Array.IndexOf(p, x)));
                    return string.Join(" | ", c.Loops.Select(l => "loop " + name_of(l.Vertices)).Concat(c.Paths.Select(l => name_of(l.Vertices))));
                }
                Assert.Equal(chained(pts, 1), chained(moved, s.Scale));
            }
        }

        /// <summary>
        /// Random paths between points of a small grid, against the plain definition: dangling paths are peeled off, then each point where exactly two
        /// path ends meet joins them, so the number of loops and paths follows from the ends alone. No length is lost.
        /// </summary>
        [Fact]
        public void Chain_RandomPaths_MatchTheDefinition()
        {
            var rnd = new Random(5);
            int loops = 0, joined = 0;
            for (int k = 0; k < 4000; ++k) {
                int n = 1 + rnd.Next(10), size = 2 + rnd.Next(3);
                var paths = new List<PolyLine2d>();
                for (int i = 0; i < n; ++i) {
                    Vector2d a = V(rnd.Next(size), rnd.Next(size)), b = V(rnd.Next(size), rnd.Next(size));
                    var p = new PolyLine2d();
                    p.AppendVertex(a);
                    p.AppendVertex(V(100 + i, k % 7));      // an inner vertex of its own, so that the paths differ
                    if (a == b) p.AppendVertex(V(100 + i, 50));
                    p.AppendVertex(b);
                    paths.Add(p);
                }

                // peel
                var rest = new List<PolyLine2d>(paths);
                int dangling = 0;
                for (bool again = true; again;) {
                    var hang = rest.Where(p => !rest.Any(q => q != p && (q.Start == p.Start || q.End == p.Start)) || !rest.Any(q => q != p && (q.Start == p.End || q.End == p.End))).ToList();
                    again = hang.Count > 0;
                    dangling += hang.Count;
                    rest.RemoveAll(hang.Contains);
                }
                // join: components of the paths over the points with exactly two ends of two different paths
                int[] comp = Enumerable.Range(0, rest.Count).ToArray();
                int joins = 0;
                var isLoop = new HashSet<int>();
                foreach (Vector2d v in rest.SelectMany(p => new[] { p.Start, p.End }).Distinct()) {
                    var ends = new List<int>();
                    for (int i = 0; i < rest.Count; ++i) {
                        if (rest[i].Start == v) ends.Add(i);
                        if (rest[i].End == v) ends.Add(i);
                    }
                    if (ends.Count != 2) continue;
                    int c0 = comp[ends[0]], c1 = comp[ends[1]];
                    if (c0 == c1) { isLoop.Add(c0); continue; }
                    if (isLoop.Contains(c1)) isLoop.Add(c0);
                    for (int i = 0; i < comp.Length; ++i) if (comp[i] == c1) comp[i] = c0;
                    joins++;
                }
                // (a component that closes on itself has a point where it met itself; one path alone is no loop and would have been peeled)
                int expectedLoops = isLoop.Count(l => comp.Contains(l));
                DGraph2Util.Curves c = Chain(paths.ToArray());
                string text = k + ": " + string.Join(" ", paths.Select(p => "(" + p.Start + ")-(" + p.End + ")")) + " gives " + Text(c);
                Assert.True(expectedLoops == c.Loops.Count, text);
                Assert.True(dangling + comp.Distinct().Count() - expectedLoops == c.Paths.Count, text);
                double before = paths.Sum(p => p.ArcLength), after = c.Loops.Sum(l => l.Perimeter) + c.Paths.Sum(p => p.ArcLength);
                Assert.True(Math.Abs(before - after) < 1e-9 * before, text);
                loops += expectedLoops; joined += joins;
            }
            Assert.True(loops > 200 && joined > 500, loops + " " + joined);
        }

        // ---- VertexLaplacian -----------------------------------------------------------------------------------------------

        /// <summary> "If vid has two or more neighbours, returns uniform laplacian": the centroid (2,2) of three neighbours minus (0,1). </summary>
        [Fact]
        public void VertexLaplacian_ByNumberOfNeighbours()
        {
            DGraph2 g = Graph(new double[] { 0, 1, 4, 0, 0, 3, 2, 3 }, 0, 1, 0, 2, 0, 3);
            Vector2d lap = DGraph2Util.VertexLaplacian(g, 0, out bool valid);
            Assert.True(valid);
            Assert.Equal(V(2, 1), lap);
            Assert.Equal(V(4, 0), DGraph2Util.VertexLaplacian(g, 1, out valid));
            Assert.False(valid);
            g = Graph(new double[] { 0, 1, 4, 0, 0, 3 }, 0, 1, 0, 2);
            Assert.Equal(V(2, 0.5), DGraph2Util.VertexLaplacian(g, 0, out valid));
            Assert.True(valid);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void VertexLaplacian_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            var xy = new double[] { 0.3, 0.1, 4, 0.7, 0.2, 3, -2, 3.1, -1, -4 };
            DGraph2 g = Graph(xy, 0, 1, 0, 2, 0, 3, 0, 4);
            Vector2d lap = DGraph2Util.VertexLaplacian(g, 0, out bool valid), expected = s.Apply2d(V(0.3, 0.1) + lap);
            Assert.True(valid);
            Assert.True(lap.Distance(V(0.0, 0.6)) < 1e-14, lap.ToString());
            DGraph2 moved = Moved(g, s);
            Vector2d got = DGraph2Util.VertexLaplacian(moved, 0, out valid);
            Assert.True(valid);
            if (s.IsExact) Assert.Equal(s.Scale * lap, got);
            else Assert.True((moved.GetVertex(0) + got).Distance(expected) < 100 * s.Scale * s.Resolution(4), got.ToString());
        }

        static DGraph2 Moved(DGraph2 g, Similarity s)
        {
            var moved = new DGraph2();
            foreach (int vid in g.VertexIndices()) moved.AppendVertex(s.Apply2d(g.GetVertex(vid)));
            foreach (int e in g.EdgeIndices()) { Index2i ev = g.GetEdgeV(e); moved.AppendEdge(ev.a, ev.b); }
            return moved;
        }

        // ---- FindRayIntersection -------------------------------------------------------------------------------------------

        [Theory]
        [InlineData(1, 2)]
        [InlineData(2, 1)]
        public void Ray_EdgeAlongTheRay_IsHitAtItsNearEnd(double x0, double x1)
        {
            DGraph2 g = Graph(new double[] { x0, 0, x1, 0, 2, 1 }, 0, 1, (x1 == 2) ? 1 : 0, 2);
            Assert.True(DGraph2Util.FindRayIntersection(Vector2d.Zero, Vector2d.AxisX, out int eid, out double t, g));
            Assert.Equal(1.0, t);
            Assert.Equal(0, eid);
        }

        /// <summary> A ray that starts inside a closed triangle leaves it, here at the corner (6,0) and at other corners after rounding. </summary>
        [Fact]
        public void Ray_ThroughACorner_Hits()
        {
            DGraph2 g = Graph(new double[] { 1, 2, 6, 0, 1, -2 }, 0, 1, 1, 2, 2, 0);
            Assert.True(DGraph2Util.FindRayIntersection(V(3, 0), Vector2d.AxisX, out int eid, out double t, g));
            Assert.Equal(3.0, t);

            var rnd = new Random(2);
            for (int k = 0; k < 5000; ++k) {
                Vector2d far = V(3 + rnd.NextDouble(), rnd.NextDouble()), o = V(0.1, 0.05);
                g = Graph(new double[] { -3, 2, far.x, far.y, -2, -3 }, 0, 1, 1, 2, 2, 0);
                Assert.True(DGraph2Util.FindRayIntersection(o, (far - o).Normalized, out eid, out t, g), "case " + k);
                Assert.Equal(1.0, t / far.Distance(o), 9);
            }
        }

        [Fact]
        public void Ray_StartOnAnEdge_BehindIt_OrBadInput_IsNoHit()
        {
            DGraph2 g = Graph(new double[] { 1, 0, 3, 0 }, 0, 1);
            foreach (double x in new double[] { 1, 2, 3, 4 }) {
                Assert.False(DGraph2Util.FindRayIntersection(V(x, 0), Vector2d.AxisX, out int eid, out double t, g), "start " + x);
                Assert.Equal(DGraph2.InvalidID, eid);
            }
            g = Graph(new double[] { 1, -1, 1, 1 }, 0, 1);
            Assert.False(DGraph2Util.FindRayIntersection(V(1, 0), Vector2d.AxisX, out _, out _, g));
            Assert.False(DGraph2Util.FindRayIntersection(V(2, 0), Vector2d.AxisX, out _, out _, g));
            Assert.True(DGraph2Util.FindRayIntersection(V(2, 0), -Vector2d.AxisX, out _, out _, g));
            Assert.False(DGraph2Util.FindRayIntersection(V(0, 0), 2 * Vector2d.AxisX, out _, out _, g));
            Assert.False(DGraph2Util.FindRayIntersection(V(double.NaN, 0), Vector2d.AxisX, out _, out _, g));
            g = Graph(new double[] { 1, double.NaN, 1, 1, 2, -1, 2, 1 }, 0, 1, 2, 3);
            Assert.True(DGraph2Util.FindRayIntersection(V(0, 0), Vector2d.AxisX, out _, out double t2, g));
            Assert.Equal(2.0, t2);
        }

        /// <summary> A start exactly on a slanted edge, in any direction, does not hit that edge, so it does not hide the next one. </summary>
        [Fact]
        public void Ray_StartOnASlantedEdge_HitsTheNextOne()
        {
            Vector2d d0 = V(0.15045559554054566, 0.9886167678987342);
            DGraph2 g = Graph(new double[] { 13, 14, -51, -58, -100, 0, 100, 0 }, 0, 1, 2, 3);
            Assert.True(DGraph2Util.FindRayIntersection(V(-43, -49), d0, out int eid, out double t, g));
            Assert.Equal(1, eid);
            Assert.Equal(49 / d0.y, t, 10);

            var rnd = new Random(9);
            for (int k = 0; k < 20000; ++k) {
                Vector2d o = V(rnd.Next(-50, 50), rnd.Next(-50, 50)), e = V(rnd.Next(-9, 10), rnd.Next(-9, 10));
                int m = rnd.Next(5), n = 1 + rnd.Next(5);
                Vector2d a = o - m * e, b = o + n * e;
                if (e == Vector2d.Zero) continue;
                double angle = 2 * Math.PI * rnd.NextDouble();
                g = Graph(new double[] { a.x, a.y, b.x, b.y }, 0, 1);
                Assert.False(DGraph2Util.FindRayIntersection(o, V(Math.Cos(angle), Math.Sin(angle)), out _, out t, g), "case " + k + " t " + t);
            }
        }

        /// <summary> An edge one rounding step after the start is hit, one before it is not: also where the distance rounds to 0. </summary>
        [Fact]
        public void Ray_EdgeNextToTheStart_IsHitOnItsSideOnly()
        {
            var rnd = new Random(10);
            for (int k = 0; k < 20000; ++k) {
                Vector2d a = V(10 * rnd.NextDouble(), 10 * rnd.NextDouble()), b = V(10 * rnd.NextDouble(), 10 * rnd.NextDouble());
                Vector2d o = Vector2d.Lerp(a, b, 0.25 + 0.5 * rnd.NextDouble());        // off the line by its rounding error
                double side = ExactPredicates.Orient2d(a, b, o), angle = 2 * Math.PI * rnd.NextDouble();
                Vector2d d = V(Math.Cos(angle), Math.Sin(angle));
                double turn = (b - a).DotPerp(d);
                if (Math.Abs(turn) < 1e-3) continue;
                bool hit = DGraph2Util.FindRayIntersection(o, d, out _, out double t, Graph(new double[] { a.x, a.y, b.x, b.y }, 0, 1));
                Assert.True(hit == (side * turn < 0), "case " + k);
                if (hit) Assert.InRange(t, 0, 1e-10);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Ray_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rnd = new Random(4);
            double[] xy = Enumerable.Range(0, 40).Select(i => 10 * rnd.NextDouble()).ToArray();
            int[] edges = Enumerable.Range(0, 40).Select(i => i / 2 + (i % 2) * (1 + i % 3)).Select(i => i % 20).ToArray();
            DGraph2 g = Graph(xy, edges), moved = Moved(g, s);
            int hits = 0;
            for (int k = 0; k < 50; ++k) {
                Vector2d o = V(10 * rnd.NextDouble(), 10 * rnd.NextDouble());
                double angle = 2 * Math.PI * rnd.NextDouble();
                Vector2d d = V(Math.Cos(angle), Math.Sin(angle));
                Vector2d dm = s.IsRotated ? V(Math.Cos(angle + s.Angle2d), Math.Sin(angle + s.Angle2d)).Normalized : d;
                bool hit = DGraph2Util.FindRayIntersection(o, d, out int e0, out double t0, g);
                Assert.Equal(hit, DGraph2Util.FindRayIntersection(s.Apply2d(o), dm, out int e1, out double t1, moved));
                if (!hit) continue;
                hits++;
                Assert.Equal(e0, e1);
                if (s.IsExact) Assert.Equal(t0, t1 / s.Scale);
                else Assert.True(Math.Abs(t0 - t1 / s.Scale) < 1e4 * s.Resolution(10), $"{t0} {t1 / s.Scale}");
            }
            Assert.True(hits > 20);
        }

        // ---- DGraph2Resampler ----------------------------------------------------------------------------------------------

        static readonly double[] ShortEdgeInTheMiddle = { 0, 0, 1, 0, 1.1, 0, 3, 0 };

        /// <summary> "if this returns true, edge cannot be modified": both ends of the fixed edge stay, and the short edge is collapsed onto it. </summary>
        [Theory]
        [InlineData(0, 1, true)]
        [InlineData(2, 3, true)]
        [InlineData(0, 1, false)]
        [InlineData(2, 3, false)]
        public void Collapse_NextToAFixedEdge_MovesTheOtherVertex(int a, int b, bool minLength)
        {
            DGraph2 g = Graph(ShortEdgeInTheMiddle, 0, 1, 1, 2, 2, 3);
            int e = g.FindEdge(a, b);
            Segment2d before = g.GetEdgeSegment(e);
            var r = new DGraph2Resampler(g) { FixedEdgeFilterF = (eid) => eid == e };
            if (minLength) r.CollapseToMinEdgeLength(0.5); else r.CollapseDegenerateEdges(0.5);
            Assert.True(g.IsEdge(e));
            Assert.Equal(before.P0, g.GetEdgeSegment(e).P0);
            Assert.Equal(before.P1, g.GetEdgeSegment(e).P1);
            Assert.Equal(2, g.EdgeCount);
            Assert.True(g.CheckValidity());
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Collapse_BetweenTwoFixedEdges_ChangesNothing(bool minLength)
        {
            DGraph2 g = Graph(ShortEdgeInTheMiddle, 0, 1, 1, 2, 2, 3);
            var r = new DGraph2Resampler(g) { FixedEdgeFilterF = (eid) => eid != 1 };
            if (minLength) r.CollapseToMinEdgeLength(0.5); else r.CollapseDegenerateEdges(0.5);
            Assert.Equal(3, g.EdgeCount);
            for (int i = 0; i < 4; ++i)
                Assert.Equal(V(ShortEdgeInTheMiddle[2 * i], 0), g.GetVertex(i));
        }

        /// <summary> Without a fixed edge the short edge still goes to its middle. </summary>
        [Fact]
        public void Collapse_WithoutFixedEdges_GoesToTheMiddle()
        {
            DGraph2 g = Graph(ShortEdgeInTheMiddle, 0, 1, 1, 2, 2, 3);
            new DGraph2Resampler(g).CollapseToMinEdgeLength(0.5);
            Assert.Equal(new[] { 0.0, 1.05, 3.0 }, g.Vertices().Select(v => v.x).OrderBy(x => x));
        }

        /// <summary> The three operations one after the other on a noisy curve with a junction and a fixed edge: the same edges and moved vertices. </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Collapse_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            for (int k = 0; k < 20; ++k) {
                var rnd = new Random(k);
                double[] xy = Enumerable.Range(0, 40).SelectMany(i => new[] { i + 0.9 * rnd.NextDouble(), 0.4 * rnd.NextDouble() }).ToArray();
                int[] edges = Enumerable.Range(0, 39).SelectMany(i => new[] { i, i + 1 }).Concat(new[] { 5, 30 }).ToArray();
                DGraph2 g = Graph(xy, edges), moved = Moved(g, s);
                foreach ((DGraph2 graph, double scale) in new[] { (g, 1.0), (moved, s.Scale) }) {
                    var r = new DGraph2Resampler(graph) { FixedEdgeFilterF = e => e == 17 };
                    r.CollapseDegenerateEdges(0.3 * scale);
                    r.CollapseToMinEdgeLength(1.1 * scale);
                    r.CollapseFlatVertices(12);
                }
                Assert.True(g.VertexCount < 35 && g.IsEdge(17));
                Assert.Equal(g.VertexIndices(), moved.VertexIndices());
                Assert.True(g.EdgeIndices().Select(g.GetEdgeV).SequenceEqual(moved.EdgeIndices().Select(moved.GetEdgeV)));
                foreach (int v in g.VertexIndices())
                    Assert.True(s.Apply2d(g.GetVertex(v)).Distance(moved.GetVertex(v)) <= (s.IsExact ? 0 : 100 * s.Scale * s.Resolution(40)));
            }
        }

        // the loop CollapseFlatVertices had, without its limit of 200 passes: every pass visits all vertices
        static void CollapseFlatByFullPasses(DGraph2 g, double deg, Func<int, bool> isFixed)
        {
            int N = g.MaxVertexID, step = MathUtil.ModuloIterationStep(N);
            for (bool done = false; !done;) {
                done = true;
                int vid = 0;
                do {
                    if (g.IsVertex(vid) && g.GetVtxEdgeCount(vid) == 2 && Math.Abs(g.OpeningAngle(vid)) >= 180 - deg) {
                        int[] e = g.GetVtxEdges(vid).ToArray();
                        if (!isFixed(e[0]) && !isFixed(e[1])) {
                            Index2i ev = g.GetEdgeV(e[0]);
                            Assert.Equal(MeshResult.Ok, g.CollapseEdge(ev.a == vid ? ev.b : ev.a, vid, out _));
                            done = false;
                        }
                    }
                    vid = (vid + step) % N;
                } while (vid != 0);
            }
        }

        static void AssertSameGraph(DGraph2 a, DGraph2 b, string what)
        {
            Assert.Equal(a.VertexIndices().Select(v => (v, a.GetVertex(v))), b.VertexIndices().Select(v => (v, b.GetVertex(v))));
            Assert.True(a.EdgeIndices().Select(a.GetEdgeV).SequenceEqual(b.EdgeIndices().Select(b.GetEdgeV)), what);
            Assert.True(b.CheckValidity(), what);
        }

        /// <summary> The same graph as with full passes over all vertices, on random curves with junctions, rings and fixed edges. </summary>
        [Fact]
        public void CollapseFlatVertices_IsTheSameAsFullPasses()
        {
            var rnd = new Random(8);
            int removed = 0;
            for (int k = 0; k < 2000; ++k) {
                int n = 3 + rnd.Next((k % 10 == 0) ? 600 : 40);
                double noise = Math.Pow(10, -3 * rnd.NextDouble());
                var g = new DGraph2();
                bool round = (k % 6 == 0);              // a ring where the first vertex can become flat too
                double radius = n;
                for (int i = 0; i < n; ++i) {
                    Vector2d v = round ? radius * V(Math.Cos(i * MathUtil.TwoPI / n), Math.Sin(i * MathUtil.TwoPI / n)) : V(i, 0);
                    g.AppendVertex(v + noise * V(rnd.NextDouble(), rnd.NextDouble()));
                }
                for (int i = 0; i + 1 < n; ++i) g.AppendEdge(i, i + 1);
                if (k % 3 == 0) g.AppendEdge(0, n - 1);
                if (k % 4 == 0 && n > 6) g.AppendEdge(1, n / 2);
                int fix = (k % 2 == 0) ? rnd.Next(n) : -1;
                double deg = 1 + 20 * rnd.NextDouble();
                var expected = new DGraph2(g);
                CollapseFlatByFullPasses(expected, deg, e => e == fix);
                removed += n - expected.VertexCount;
                new DGraph2Resampler(g) { FixedEdgeFilterF = e => e == fix }.CollapseFlatVertices(deg);
                AssertSameGraph(expected, g, "case " + k);
            }
            Assert.True(removed > 10000, removed.ToString());
        }

        /// <summary> The first vertex becomes flat when the second one is removed, after its turn in the first pass. </summary>
        [Fact]
        public void CollapseFlatVertices_FirstVertexBecomesFlat_IsRemoved()
        {
            var g = new DGraph2();
            foreach (Vector2d v in new[] { V(0, 0.1), V(1, 0), V(10, 0), V(5, 8), V(-10, 0) })
                g.AppendVertex(v);
            for (int k = 0; k < 5; ++k)
                g.AppendEdge(k, (k + 1) % 5);
            Assert.True(g.OpeningAngle(0) < 174 && g.OpeningAngle(1) > 174);
            new DGraph2Resampler(g).CollapseFlatVertices(6);
            Assert.Equal(new[] { 2, 3, 4 }, g.VertexIndices());
        }

        /// <summary>
        /// A segment of 100 and then a zigzag of height 0.07 in 1740 steps of 1: the long segment takes the vertices one after the other, so 200 passes
        /// left hundreds of flat vertices.
        /// </summary>
        [Fact]
        public void CollapseFlatVertices_LongSegmentAndZigzag_LeavesNoFlatVertex()
        {
            const int N = 1741;
            var g = new DGraph2();
            g.AppendVertex(V(0, 0));
            for (int k = 0; k < N - 1; ++k)
                g.AppendVertex(V(100 + k, (k % 2 == 1) ? 0.07 : 0.0));
            for (int k = 0; k + 1 < N; ++k)
                g.AppendEdge(k, k + 1);
            var expected = new DGraph2(g);
            CollapseFlatByFullPasses(expected, 5, e => false);
            new DGraph2Resampler(g).CollapseFlatVertices();
            AssertSameGraph(expected, g, "zigzag");
            Assert.DoesNotContain(g.VertexIndices(), vid => g.GetVtxEdgeCount(vid) == 2 && g.OpeningAngle(vid) >= 175);
        }
    }
}
