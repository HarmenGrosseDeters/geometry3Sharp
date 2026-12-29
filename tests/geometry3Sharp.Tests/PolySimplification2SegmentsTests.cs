using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// PolySimplification2 (#3930, wave R10): segments longer than PreserveStraightSegLen stay at the start, at the end and in thin loops, a loop
    /// keeps an area, and Result belongs to the caller.
    /// </summary>
    public class PolySimplification2SegmentsTests
    {
        static Vector2d V(double x, double y) => new Vector2d(x, y);

        static List<Vector2d> Simplify(Vector2d[] pts, bool loop, double scale = 1)
        {
            var s = loop ? new PolySimplification2(new Polygon2d(pts)) : new PolySimplification2(new PolyLine2d(pts));
            s.SimplifyDeviationThreshold *= scale;
            s.StraightLineDeviationThreshold *= scale;
            s.PreserveStraightSegLen *= scale;
            s.Simplify();
            return s.Result;
        }

        static bool HasEdge(List<Vector2d> r, Vector2d a, Vector2d b, bool loop)
        {
            for (int i = 0; i < (loop ? r.Count : r.Count - 1); ++i) {
                if (r[i] == a && r[(i + 1) % r.Count] == b)
                    return true;
            }
            return false;
        }

        static string Text(IEnumerable<Vector2d> r) => string.Join(" ", r.Select(v => "(" + v + ")"));

        // (6,0) is 0.085 from the line (3,1)-(6.3,-0.2), below the deviation of 0.2, but the segments before it are sqrt(10) long.
        static readonly Vector2d[] TwoLongAtTheStart = { V(0, 0), V(3, 1), V(6, 0), V(6.3, -0.2) };
        // the last corner makes (0,0) lie 0.026 off the line to (10,0): more than 0.01, less than 0.2
        static readonly Vector2d[] LongFirstSegment = { V(0, 0), V(10, 0), V(10, 8), V(-1.5, 8), V(-1.5, 0.03) };
        // thinner than the deviation of 0.2, with a side of 3
        static readonly Vector2d[] ThinWithLongSide = { V(0, 0), V(3, 0), V(2.75, 0.1), V(2, 0.15), V(1, 0.14), V(0.25, 0.1) };
        // out and back along two long segments: the start is the tip of a spike
        static readonly Vector2d[] OutAndBack = { V(6.83, 0.05), V(5.6, 3.2), V(6.95, 9.36), V(5.6, 3.2) };

        [Fact]
        public void TwoLongSegmentsAtTheStartOfALine_BothStay()
        {
            List<Vector2d> r = Simplify(TwoLongAtTheStart, false);
            Assert.Equal(TwoLongAtTheStart, r);
        }

        [Fact]
        public void LongFirstSegmentOfALoop_Stays()
        {
            List<Vector2d> r = Simplify(LongFirstSegment, true);
            Assert.True(HasEdge(r, V(0, 0), V(10, 0), true), Text(r));
        }

        /// <summary> Without the constraint the last segment is still merged with the first one, so the loop starts at another point. </summary>
        [Fact]
        public void ShortFirstSegmentOfALoop_IsStillMerged()
        {
            List<Vector2d> r = Simplify(new[] { V(0, 0), V(1, 0), V(1, 1), V(-1, 1), V(-1, 0) }, true);
            Assert.Equal(new[] { V(-1, 0), V(1, 0), V(1, 1), V(-1, 1) }, r);
        }

        [Fact]
        public void LongSegmentOfAThinLoop_Stays()
        {
            Assert.Equal(new[] { V(0, 0), V(3, 0), V(2, 0.15) }, Simplify(ThinWithLongSide, true));      // and the point farthest from it
            List<Vector2d> r = Simplify(new[] { V(0.33, 0.35), V(2.94, 0), V(2.99, 0.03), V(1.3, 0.36) }, true);
            Assert.True(HasEdge(r, V(0.33, 0.35), V(2.94, 0), true), Text(r));
        }

        /// <summary>
        /// A side of 100 and 999 points back within 0.17 of it: three points hold the side and the rest within the deviation, from whichever point the loop
        /// starts.
        /// </summary>
        [Fact]
        public void ThinLoopWithManyPoints_IsStillShort()
        {
            var rnd = new Random(1);
            var pts = new List<Vector2d>() { V(0, 0), V(100, 0) };
            for (int i = 1; i < 1000; ++i)
                pts.Add(V(100 - 0.1 * i, 0.02 + 0.15 * rnd.NextDouble()));
            foreach (int start in new[] { 0, 1, 2, 500, 1000 }) {
                List<Vector2d> r = Simplify(pts.Skip(start).Concat(pts.Take(start)).ToArray(), true);
                Assert.True(HasEdge(r, V(0, 0), V(100, 0), true), "start " + start);
                Assert.True(r.Count <= 4, "start " + start + ": " + r.Count);
            }
        }

        /// <summary> A strip 0.005 high and 6 long that does not cross itself: the end at (0,0), 2.4 from the other points, stays. </summary>
        [Fact]
        public void FlatStrip_KeepsItsEnds()
        {
            List<Vector2d> r = Simplify(new[] { V(2.42, 0.0007), V(0, 0), V(4.22, -0.0003), V(5.26, -0.0041), V(5.61, -0.0038), V(6, 0) }, true);
            Assert.Contains(V(0, 0), r);
            Assert.Contains(r, v => v.x > 5.5);
        }

        /// <summary>
        /// Flat loops that do not cross themselves, with a spike along their length: adding only its tip gives a crossing with another edge, one that
        /// misses no point, so that edge has to follow the input too.
        /// </summary>
        [Theory]
        [InlineData(3.99, 0.0507, 5.26, 0.0811, 1.72, -0.0073, 0.7, -0.0499, 2.13, 0.0454)]
        [InlineData(5.52, 0.0026, 5.8, 0.0375, 5.65, -0.047, 4.73, -0.0653, 3.09, -0.0319, 2.43, -0.0454, 1.84, -0.0488)]
        [InlineData(3.2, 0.0025, 5.92, 0.0026, 5.95, -0.0012, 1.42, -0.0009, 1.24, -0.004, 0.41, -0.0036, 1.26, 0.0021, 1.76, 0.0013, 2.54, 0.0001, 3.02, 0.0029)]
        public void FlatLoopWithASpike_StaysCloseAndDoesNotCross(params double[] xy)
        {
            Vector2d[] pts = Enumerable.Range(0, xy.Length / 2).Select(i => V(xy[2 * i], xy[2 * i + 1])).ToArray();
            Assert.Equal(0, PolySimplification2.CountCrossings(pts.ToList(), true));
            var r = new Polygon2d(Simplify(pts, true));
            Assert.All(pts, v => Assert.True(r.DistanceSquared(v) <= 0.42 * 0.42, "(" + v + ") is off " + Text(r.Vertices)));
            Assert.Equal(0, PolySimplification2.CountCrossings(r.Vertices.ToList(), true));
        }

        /// <summary> No more points than needed: the end at 5.65 is 3 from the other points, the two others are within the deviation. </summary>
        [Fact]
        public void FlatLoop_BecomesATriangle()
        {
            Vector2d[] pts = { V(2.33, 0), V(1.71, -0.0014), V(0.62, 0.0004), V(1.78, 0.0009), V(5.65, -0.0024) };
            Assert.Equal(new[] { pts[0], pts[2], pts[4] }, Simplify(pts, true));
        }

        /// <summary>
        /// Thin loops that cross themselves: the points at one and two thirds of the list miss an end, and adding it back would add a crossing. The three
        /// points farthest apart do not.
        /// </summary>
        [Fact]
        public void ThinLoopThatCrossesItself_KeepsItsEnds()
        {
            Vector2d[] onALine = { V(1.69, 0.003), V(2.61, 0), V(0.05, 0.003), V(0.94, 0.0005) };
            Assert.Equal(onALine.Take(3), Simplify(onALine, true));
            Vector2d[] thin = { V(2.69, 0.27), V(1, 0), V(0.18, 0.07), V(1.87, 0.13) };
            Assert.Equal(thin.Take(3), Simplify(thin, true));
        }

        /// <summary> A thin loop without a long segment is still cut down to three points. </summary>
        [Fact]
        public void ThinLoopWithoutALongSegment_BecomesATriangle()
        {
            List<Vector2d> r = Simplify(ThinWithLongSide.Select(v => 0.5 * v).ToArray(), true);
            Assert.Equal(3, r.Count);
        }

        [Fact]
        public void LoopOutAndBack_KeepsItsLongSegments()
        {
            var s = new PolySimplification2(new Polygon2d(OutAndBack)) { SimplifyDeviationThreshold = 1 };
            s.Simplify();
            List<Vector2d> r = s.Result;
            for (int i = 0; i < 4; ++i)
                Assert.True(HasEdge(r, OutAndBack[i], OutAndBack[(i + 1) % 4], true), i + ": " + Text(r));
        }

        /// <summary> The triangle has the area 2.5 * 0.15 / 2. It lost the corner in the middle, and with it the area. </summary>
        [Fact]
        public void FlatTriangle_StaysATriangle()
        {
            var solid = new GeneralPolygon2d(new Polygon2d(new[] { V(0, 0), V(1.25, -0.15), V(2.5, 0) }));
            PolySimplification2.Simplify(solid, 0.2);
            Assert.Equal(3, solid.Outer.VertexCount);
            Assert.Equal(0.1875, Math.Abs(solid.Outer.SignedArea), 12);
        }

        /// <summary> A small loop with repeated points: those at one and two thirds of the list are the start again. </summary>
        [Fact]
        public void SmallLoopWithRepeatedPoints_KeepsThreeDifferentPoints()
        {
            var pts = new[] { V(0, 0), V(0.1, 0), V(0, 0), V(0.1, 0.1), V(0, 0), V(0, 0.1) };
            List<Vector2d> r = Simplify(pts, true);
            Assert.True(r.Distinct().Count() >= 3, Text(r));

            // the ends of the long segments are two points that come again and again
            r = Simplify(new[] { V(6.33, 2.26), V(9.59, 7.22), V(2.71, 0.87), V(9.59, 7.22), V(2.71, 0.87), V(9.59, 7.22) }, true);
            Assert.Contains(V(6.33, 2.26), r);

            // the start comes twice, but is left only once
            Assert.Equal(new[] { V(2.82, 5.66), V(6.46, 1.3), V(2.2, 5.74) }, SimplifyBy1(V(2.82, 5.66), V(6.46, 1.3), V(2.82, 5.66), V(2.2, 5.74)));
            // three points are left, two of them the same
            r = SimplifyBy1(V(8.61, 1.89), V(7.49, 2.57), V(7.49, 2.57), V(9.44, 1.19), V(7.49, 2.57), V(9.44, 1.19));
            Assert.Contains(V(8.61, 1.89), r);
        }

        static List<Vector2d> SimplifyBy1(params Vector2d[] loop)
        {
            var s = new PolySimplification2(new Polygon2d(loop)) { SimplifyDeviationThreshold = 1 };
            s.Simplify();
            return s.Result;
        }

        // the points of the result come in the order of the input: once around, from any start
        static bool FollowsTheInput(List<Vector2d> r, Vector2d[] pts)
        {
            for (int start = 0; start < pts.Length; ++start) {
                int found = 0;
                for (int i = 0; i < pts.Length && found < r.Count; ++i) {
                    if (pts[(start + i) % pts.Length] == r[found]) found++;
                }
                if (found == r.Count) return true;
            }
            return false;
        }

        /// <summary> Loops that visit points twice: the result is in the order of the input, and the far corner (0.43,0.1) stays. </summary>
        [Fact]
        public void LoopWithRepeatedPoints_KeepsTheirOrder()
        {
            Vector2d[] pts = { V(1.71, 0.1), V(1.29, 0.3), V(1.71, 0.1), V(1.29, 0.3), V(1.29, 0.1), V(1.29, 0.1), V(1.29, 0.1), V(0.43, 0.1) };
            List<Vector2d> r = Simplify(pts, true);
            Assert.Contains(V(0.43, 0.1), r);
            Assert.True(FollowsTheInput(r, pts), Text(r));

            var rnd = new Random(12);
            for (int k = 0; k < 20000; ++k) {
                pts = Enumerable.Range(0, 3 + rnd.Next(10)).Select(i => V(0.43 * rnd.Next(8), 0.1 * rnd.Next(4))).ToArray();
                r = Simplify(pts, true);
                Assert.True(FollowsTheInput(r, pts), Text(pts) + ": " + Text(r));
            }
        }

        /// <summary> Small spikes out and back at a loop 3 long: every point stays within twice the two deviations of the result. </summary>
        [Fact]
        public void LoopWithSpikesAndRepeatedPoints_StaysClose()
        {
            var pts = new[] { V(0, 0), V(0, 0), V(0, 0.2), V(0, 0), V(0, 0), V(1, 0), V(3, 0.2), V(2, 0.1), V(1, 0.2), V(3, 0.2), V(1, 0.2) };
            var r = new Polygon2d(Simplify(pts, true));
            Assert.All(pts, v => Assert.True(r.DistanceSquared(v) <= 0.42 * 0.42, "(" + v + ") is off " + Text(r.Vertices)));
        }

        /// <summary> The start is the tip of a spike of length 0.3, shorter than the deviation allows: it is cut off as before. </summary>
        [Fact]
        public void ShortSpikeAtTheStart_IsStillCutOff()
        {
            List<Vector2d> r = Simplify(new[] { V(0, 0), V(0.3, 0), V(0.3, 1), V(1.3, 1), V(0.3, 0) }, true);
            Assert.Equal(new[] { V(0.3, 0), V(0.3, 1), V(1.3, 1) }, r);
        }

        /// <summary> A loop of only two different points stays one: no point is invented. </summary>
        [Fact]
        public void LoopOfTwoPoints_KeepsThem()
        {
            Assert.Equal(new[] { V(4, 1), V(3, 9) }, Simplify(new[] { V(4, 1), V(4, 1), V(3, 9) }, true));
            var pts = new[] { V(4, 1), V(4.1, 1), V(4, 1), V(4.1, 1), V(4, 1), V(4.1, 1) };
            Assert.True(Simplify(pts, true).All(v => pts.Contains(v)));
        }

        /// <summary> Result was the object's own list of input points where nothing could be removed. </summary>
        [Fact]
        public void Result_BelongsToTheCaller()
        {
            var pts = new[] { V(0, 0), V(1, 0), V(0.5, 0.005) };
            var s = new PolySimplification2(new Polygon2d(pts));
            s.Simplify();
            Assert.Equal(pts, s.Result);
            for (int i = 0; i < s.Result.Count; ++i)
                s.Result[i] += V(100, 0);
            s.Simplify();
            Assert.Equal(pts, s.Result);
        }

        /// <summary>
        /// Random polylines and loops: a segment longer than 2 between two corners (the neighbours are off its line by more than 0.1) is in the result,
        /// a loop keeps three different points, all points are input points, and a second call gives the same.
        /// </summary>
        [Fact]
        public void RandomCurves_KeepLongSegmentsAndThreePoints()
        {
            var rnd = new Random(11);
            int longSegments = 0;
            for (int k = 0; k < 20000; ++k) {
                int n = 4 + rnd.Next(12);
                bool loop = k % 2 == 0;
                double height = (k % 3 == 0) ? 0.6 : 6;
                Vector2d[] p = Enumerable.Range(0, n).Select(i => V(6 * rnd.NextDouble(), height * rnd.NextDouble())).ToArray();
                var s = loop ? new PolySimplification2(new Polygon2d(p)) : new PolySimplification2(new PolyLine2d(p));
                s.Simplify();
                List<Vector2d> r = s.Result;
                Assert.True(!loop || r.Distinct().Count() >= 3, Text(p));
                Assert.True(r.All(v => p.Contains(v)), Text(p));
                s.Simplify();
                Assert.Equal(r, s.Result);

                for (int i = 0; i < (loop ? n : n - 1); ++i) {
                    Vector2d a = p[i], b = p[(i + 1) % n], u = (b - a).Normalized;
                    if (a.Distance(b) <= 2.0001) continue;
                    bool corner(int at, int step) {
                        if (!loop && (at == 0 || at == n - 1)) return true;
                        Vector2d d = p[(at + step + n) % n] - p[at];
                        return Math.Abs(u.DotPerp(d)) > 0.1;
                    }
                    if (!corner(i, -1) || !corner((i + 1) % n, 1)) continue;
                    longSegments++;
                    Assert.True(HasEdge(r, a, b, loop), $"segment {i} of {(loop ? "loop" : "line")} {Text(p)}: {Text(r)}");
                }
            }
            Assert.True(longSegments > 10000);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (Vector2d[] pts in new[] { TwoLongAtTheStart, LongFirstSegment, ThinWithLongSide, OutAndBack }) {
                bool loop = pts != TwoLongAtTheStart;
                Vector2d[] moved = pts.Select(s.Apply2d).ToArray();
                List<Vector2d> r = Simplify(moved, loop, s.Scale);
                Assert.Equal(Simplify(pts, loop).Select(v => Array.IndexOf(pts, v)), r.Select(v => Array.IndexOf(moved, v)));
            }
        }

        [Fact]
        public void DouglasPeucker_OfTwoEquallyFarVertices_SplitsAtTheFirst()
        {
            // both corners of the step are 1 away from the chord. Split at the first one, the second is still 1 off, so both stay; with a tolerance that the
            // second one then keeps (it is less than 1 from the new chord), only the first stays
            var step = new[] { V(0, 0), V(4, 1), V(6, 1), V(10, 0) };
            var line = new PolyLine2d(step);
            line.Simplify(0.0001, 0.7);
            Assert.Equal(new[] { step[0], step[1], step[3] }, line.Vertices);

            // the same step in a polygon, whose start vertex is its first corner
            var polygon = new Polygon2d(step.Concat(new[] { V(10, -10), V(0, -10) }));
            polygon.Simplify(0.0001, 0.7);
            Assert.Contains(step[1], polygon.Vertices);
        }
    }
}
