using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ConvexHull2 with QT_DOUBLE on collinear and repeated points: its rounded determinant contradicted itself, so the
    /// ring repeated vertices and left points outside (and ContMinBox2 returned a wrong box). Judged with ExactPredicates.
    /// </summary>
    public class ConvexHull2RingTests
    {
        // grid points (x, y) of a set that gave the ring 8,4,6,1,10,3,0,4,1,9
        static readonly int[] Repeating = { 0,3, 3,1, 3,1, 1,3, 0,1, 1,1, 2,1, 2,2, 0,2, 2,2, 3,3 };

        static Vector2d[] Points(int[] grid, double cell, double offset) =>
            Enumerable.Range(0, grid.Length / 2)
                .Select(i => new Vector2d(offset + cell * grid[2 * i], offset + cell * grid[2 * i + 1])).ToArray();

        static void AssertRing(Vector2d[] points, string context)
        {
            var hull = new ConvexHull2(points, 1e-9, QueryNumberType.QT_DOUBLE);
            if (hull.Dimension != 2) {
                // one point, or a line (up to the rounding of the coordinates and epsilon)
                Vector2d far = points.OrderByDescending(p => p.DistanceSquared(points[0])).First();
                double rounding = 1e-6 * (1 + Math.Abs(points[0].x) + Math.Abs(points[0].y)) * MathUtil.Epsilon * 1e7;
                Assert.True(points.All(p => Math.Abs((p - points[0]).DotPerp((far - points[0]).Normalized)) <= rounding), "not a line, " + context);
                return;
            }
            var ring = hull.HullIndices.Take(hull.NumSimplices).Select(i => points[i]).ToArray();
            Assert.True(ring.Distinct().Count() == ring.Length, "repeated vertex, " + context);
            for (int i = 0; i < ring.Length; ++i) {
                Vector2d a = ring[i], b = ring[(i + 1) % ring.Length];
                Assert.True(ExactPredicates.Orient2d(a, b, ring[(i + 2) % ring.Length]) >= 0, "not convex, " + context);
                Assert.True(points.All(p => ExactPredicates.Orient2d(a, b, p) >= 0), "point outside, " + context);
            }
        }

        [Theory]
        [InlineData(1, 0)]
        [InlineData(1, 1e9)]
        [InlineData(0.1, 0)]
        [InlineData(0.1, -632000.3)]
        public void GridPoints_RingIsSimpleConvexAndContainsThem(double cell, double offset)
        {
            AssertRing(Points(Repeating, cell, offset), "the fixed set");
            var rng = new Random(2);
            foreach (int range in new[] { 4, 20 })
                for (int it = 0; it < 5000; ++it) {
                    int[] grid = Enumerable.Range(0, 2 * (3 + rng.Next(10))).Select(_ => rng.Next(range)).ToArray();
                    AssertRing(Points(grid, cell, offset), "range " + range + " set " + it);
                }
        }

        [Fact]
        public void RepeatingSet_MinimalBoxIsTheSmallest()
        {
            // the smallest box over the directions of all pairs of points (it contains those of the hull edges)
            Vector2d[] points = Points(Repeating, 1, 0);
            double best = double.MaxValue;
            foreach (Vector2d a in points)
                foreach (Vector2d b in points.Where(q => q != a)) {
                    Vector2d d = (b - a).Normalized, e = d.Perp;
                    best = Math.Min(best, (points.Max(q => q.Dot(d)) - points.Min(q => q.Dot(d))) * (points.Max(q => q.Dot(e)) - points.Min(q => q.Dot(e))));
                }
            Box2d box = new ContMinBox2(points, 1e-9, QueryNumberType.QT_DOUBLE, false).MinBox;
            Assert.Equal(best, box.Area, 9);
        }

        [Fact]
        public void PowersOfTwo_SameRing()
        {
            Vector2d[] points = Points(Repeating, 0.1, 0.3);
            int[] Ring(Vector2d[] p) {
                var h = new ConvexHull2(p, 1e-300, QueryNumberType.QT_DOUBLE);       // (an epsilon of 1e-9 would make 2^-200 one point)
                return h.HullIndices.Take(h.NumSimplices).ToArray();
            }
            int[] expected = Ring(points);
            foreach (int k in new[] { -200, -10, 10, 200 })
                Assert.Equal(expected, Ring(points.Select(p => Math.Pow(2, k) * p).ToArray()));
        }

        [Fact]
        public void ThirdExtremePointOnTheLine_ButAnotherOneOff_StaysTwoDimensional()
        {
            var points = new[] { new Vector2d(81, 243), new Vector2d(80, 240), new Vector2d(4, 12), new Vector2d(80, 239.99999999999997) };
            var hull = new ConvexHull2(points, 1e-300, QueryNumberType.QT_DOUBLE);
            Assert.Equal(2, hull.Dimension);
            Assert.Equal(3, hull.NumSimplices);
            Assert.Contains(3, hull.HullIndices);
        }

        [Fact]
        public void RoundedAndExactOrientationDisagree_RingIsCounterClockwise()
        {
            var points = new[] { new Vector2d(1.1, 3.3000000000000003), new Vector2d(0.1, 0.30000000000000004), new Vector2d(1, 3) };
            var hull = new ConvexHull2(points, 1e-300, QueryNumberType.QT_DOUBLE);
            Assert.Equal(2, hull.Dimension);
            var ring = hull.HullIndices.Take(3).Select(i => points[i]).ToArray();
            Assert.Equal(1, ExactPredicates.Orient2d(ring[0], ring[1], ring[2]));
        }

        // points on y = 3x, some a unit in the last place off: the start triangle's third corner and orientation
        [Theory]
        [InlineData(new double[] { 2.2, 6.600000000000001, 2.4000000000000004, 7.2, 9.5, 28.499999999999996, 52, 156, 44, 132 })]
        [InlineData(new double[] { 85, 255, 8.8, 26.400000000000002, 3, 8.999999999999998, 4.800000000000001, 14.400000000000002,
            0.7000000000000001, 2.0999999999999996 })]
        public void NearlyOnALine_TinyEpsilon_RingIsSimpleConvexAndContainsThem(double[] xy)
        {
            var points = Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();
            var hull = new ConvexHull2(points, 1e-300, QueryNumberType.QT_DOUBLE);
            Assert.Equal(2, hull.Dimension);
            var ring = hull.HullIndices.Take(hull.NumSimplices).Select(i => points[i]).ToArray();
            Assert.Equal(ring.Length, ring.Distinct().Count());
            for (int i = 0; i < ring.Length; ++i) {
                Vector2d a = ring[i], b = ring[(i + 1) % ring.Length];
                Assert.True(ExactPredicates.Orient2d(a, b, ring[(i + 2) % ring.Length]) >= 0);
                Assert.All(points, p => Assert.True(ExactPredicates.Orient2d(a, b, p) >= 0));
            }
        }

        [Fact]
        public void ExactlyCollinear_WithAnEpsilonBelowTheRounding_IsOneDimensional()
        {
            Vector2d[] points = Enumerable.Range(0, 9).Select(i => new Vector2d(i, 3 * i)).ToArray();
            Assert.Equal(1, new ConvexHull2(points, 1e-300, QueryNumberType.QT_DOUBLE).Dimension);
        }
    }
}
