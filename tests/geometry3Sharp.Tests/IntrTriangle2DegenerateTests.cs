using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R48 (IntrTriangle2Triangle2.Test on collinear, point, and non-finite triangles).
    /// </summary>
    public class IntrTriangle2DegenerateTests
    {
        static Triangle2d Tri(double x0, double y0, double x1, double y1, double x2, double y2) =>
            new Triangle2d(new Vector2d(x0, y0), new Vector2d(x1, y1), new Vector2d(x2, y2));

        static Triangle2d Map(Triangle2d t, Similarity s) =>
            new Triangle2d(s.Apply2d(t.V0), s.Apply2d(t.V1), s.Apply2d(t.V2));

        [Fact]
        public void DisjointCollinearAndPointTriangles_ReturnFalse()
        {
            // Audit reproducer: disjoint collinear triangles on y = 0.
            Triangle2d c0 = Tri(0, 0, 1, 0, 2, 0);
            Triangle2d c1 = Tri(5, 0, 6, 0, 7, 0);
            Assert.False(new IntrTriangle2Triangle2(c0, c1).Test());
            Assert.False(new IntrTriangle2Triangle2(c1, c0).Test());

            // Two-distinct-vertex collinear triangles (e.g. V1 == V2) separated on the same line.
            Triangle2d twoV0 = Tri(0, 0, 2, 0, 2, 0);
            Triangle2d twoV1 = Tri(3, 0, 3, 0, 5, 0);
            Assert.False(new IntrTriangle2Triangle2(twoV0, twoV1).Test());
            Assert.False(new IntrTriangle2Triangle2(twoV1, twoV0).Test());

            // Reversed order where V2 is the min/max endpoint (kills assuming V0 is always min).
            Triangle2d midFirst0 = Tri(1, 0, 2, 0, 0, 0);
            Triangle2d midFirst1 = Tri(-4, 0, -2, 0, -3, 0);
            Assert.False(new IntrTriangle2Triangle2(midFirst0, midFirst1).Test());
            Assert.False(new IntrTriangle2Triangle2(midFirst1, midFirst0).Test());

            // Disjoint point vs point.
            Triangle2d p0 = Tri(1, 2, 1, 2, 1, 2);
            Triangle2d p1 = Tri(3, 4, 3, 4, 3, 4);
            Assert.False(new IntrTriangle2Triangle2(p0, p1).Test());

            // Disjoint point on the line of a collinear segment (both sides, both argument orders:
            // kills dropping SeparatedAlongSpan(triangle0, triangle1) or SeparatedAlongSpan(triangle1, triangle0)).
            Triangle2d pRight = Tri(5, 0, 5, 0, 5, 0);
            Triangle2d pLeft = Tri(-5, 0, -5, 0, -5, 0);
            Assert.False(new IntrTriangle2Triangle2(c0, pRight).Test());
            Assert.False(new IntrTriangle2Triangle2(pRight, c0).Test());
            Assert.False(new IntrTriangle2Triangle2(c0, pLeft).Test());
            Assert.False(new IntrTriangle2Triangle2(pLeft, c0).Test());

            // Point off the line of a collinear segment, and point outside a non-degenerate triangle.
            Triangle2d pOff = Tri(1, 1, 1, 1, 1, 1);
            Assert.False(new IntrTriangle2Triangle2(c0, pOff).Test());
            Assert.False(new IntrTriangle2Triangle2(pOff, c0).Test());
            Triangle2d tri = Tri(0, 0, 2, 0, 0, 2);
            Assert.False(new IntrTriangle2Triangle2(tri, pRight).Test());
            Assert.False(new IntrTriangle2Triangle2(pRight, tri).Test());
        }

        [Fact]
        public void OverlappingAndTouchingDegenerateTriangles_ReturnTrue()
        {
            Triangle2d c0 = Tri(0, 0, 1, 0, 2, 0);
            Triangle2d cOverlap = Tri(1, 0, 2, 0, 3, 0);
            Triangle2d cTouch = Tri(2, 0, 3, 0, 4, 0);
            Assert.True(new IntrTriangle2Triangle2(c0, cOverlap).Test());
            Assert.True(new IntrTriangle2Triangle2(cOverlap, c0).Test());
            Assert.True(new IntrTriangle2Triangle2(c0, cTouch).Test());
            Assert.True(new IntrTriangle2Triangle2(cTouch, c0).Test());

            // Point on segment for all two-distinct-vertex configurations (kills mutating IsPoint to a single equality).
            Triangle2d p = Tri(1, 0, 1, 0, 1, 0);
            Assert.True(new IntrTriangle2Triangle2(p, p).Test());
            Assert.True(new IntrTriangle2Triangle2(c0, p).Test());
            Assert.True(new IntrTriangle2Triangle2(p, c0).Test());
            Triangle2d v0eqv1 = Tri(0, 0, 0, 0, 2, 0);
            Triangle2d v0eqv2 = Tri(0, 0, 2, 0, 0, 0);
            Assert.True(new IntrTriangle2Triangle2(v0eqv1, p).Test());
            Assert.True(new IntrTriangle2Triangle2(p, v0eqv1).Test());
            Assert.True(new IntrTriangle2Triangle2(v0eqv2, p).Test());
            Assert.True(new IntrTriangle2Triangle2(p, v0eqv2).Test());

            // Extreme scales (1e200 and 1e-200): kills unscaled u.Dot overflowing to -Inf or underflowing to 0.
            Triangle2d big0 = Tri(0, 0, 1e200, 0, 2e200, 0);
            Triangle2d bigOver = Tri(1.5e200, 0, 2e200, 0, 3e200, 0);
            Triangle2d bigDisj = Tri(5e200, 0, 6e200, 0, 7e200, 0);
            Assert.True(new IntrTriangle2Triangle2(big0, bigOver).Test());
            Assert.True(new IntrTriangle2Triangle2(bigOver, big0).Test());
            Assert.False(new IntrTriangle2Triangle2(big0, bigDisj).Test());
            Assert.False(new IntrTriangle2Triangle2(bigDisj, big0).Test());

            Triangle2d tiny0 = Tri(0, 0, 1e-200, 0, 2e-200, 0);
            Triangle2d tinyOver = Tri(1.5e-200, 0, 2e-200, 0, 3e-200, 0);
            Triangle2d tinyDisj = Tri(5e-200, 0, 6e-200, 0, 7e-200, 0);
            Assert.True(new IntrTriangle2Triangle2(tiny0, tinyOver).Test());
            Assert.True(new IntrTriangle2Triangle2(tinyOver, tiny0).Test());
            Assert.False(new IntrTriangle2Triangle2(tiny0, tinyDisj).Test());
            Assert.False(new IntrTriangle2Triangle2(tinyDisj, tiny0).Test());

            // Point inside non-degenerate triangle.
            Triangle2d tri = Tri(0, 0, 3, 0, 0, 3);
            Triangle2d pIn = Tri(0.5, 0.5, 0.5, 0.5, 0.5, 0.5);
            Assert.True(new IntrTriangle2Triangle2(tri, pIn).Test());
            Assert.True(new IntrTriangle2Triangle2(pIn, tri).Test());
            // Collinear segment crossing non-degenerate triangle.
            Assert.True(new IntrTriangle2Triangle2(tri, c0).Test());
            Assert.True(new IntrTriangle2Triangle2(c0, tri).Test());
        }

        [Fact]
        public void NonFiniteVertices_ReturnFalse()
        {
            Triangle2d ok = Tri(0, 0, 1, 0, 0, 1);
            Triangle2d[] bad = {
                Tri(double.NaN, 5, 6, 5, 5, 6),
                Tri(0, 0, double.NaN, 0, 0, 1),
                Tri(0, 0, 1, 0, 0, double.PositiveInfinity),
                Tri(double.NegativeInfinity, 0, 1, 0, 0, 1),
            };
            foreach (Triangle2d b in bad) {
                Assert.False(new IntrTriangle2Triangle2(ok, b).Test());
                Assert.False(new IntrTriangle2Triangle2(b, ok).Test());
                Assert.False(new IntrTriangle2Triangle2(b, b).Test());
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_PreservesDisjointAndOverlappingDecisions(string name)
        {
            Similarity s = Similarity.ByName(name);
            Triangle2d c0 = Tri(0, 0, 1, 0, 2, 0);
            Triangle2d cDisjoint = Tri(5, 0, 6, 0, 7, 0);
            Triangle2d cOverlap = Tri(1, 0, 2, 0, 3, 0);
            Triangle2d tri0 = Tri(0, 0, 2, 0, 0, 2);
            Triangle2d triOver = Tri(0.5, 0.5, 2.5, 0.5, 0.5, 2.5);
            Triangle2d triDisjoint = Tri(5, 5, 7, 5, 5, 7);

            Assert.False(new IntrTriangle2Triangle2(Map(c0, s), Map(cDisjoint, s)).Test());
            Assert.False(new IntrTriangle2Triangle2(Map(tri0, s), Map(triDisjoint, s)).Test());
            Assert.True(new IntrTriangle2Triangle2(Map(tri0, s), Map(triOver, s)).Test());

            // Exact similarities keep exact collinearity on overlapping segments too.
            if (s.IsExact) {
                Assert.True(new IntrTriangle2Triangle2(Map(c0, s), Map(cOverlap, s)).Test());
                Triangle2d p0 = Tri(1, 2, 1, 2, 1, 2);
                Triangle2d p1 = Tri(4, 2, 4, 2, 4, 2);
                Assert.True(new IntrTriangle2Triangle2(Map(p0, s), Map(p0, s)).Test());
                Assert.False(new IntrTriangle2Triangle2(Map(p0, s), Map(p1, s)).Test());
            }
        }
    }
}
