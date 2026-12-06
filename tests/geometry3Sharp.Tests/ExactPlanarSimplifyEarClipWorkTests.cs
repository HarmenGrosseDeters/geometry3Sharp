using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // ExactPlanarSimplify.ear_clip (#2257): the work of the emptiness test of an ear. Before, an ear was tested against all the points of
    // the polygon (m^2 / 2 tests for a polygon of m points); the link polygons of a hub grow with the flat region, so the removal of the
    // vertices of a fan cap cost O(n^3). The tests count the points the closed-triangle test is run for (EarTests).
    public class ExactPlanarSimplifyEarClipWorkTests
    {
        static long EarTestsOf(int m)
        {
            var f = new ExactPlanarSimplifyEarClipTests.Fan(new Vector2d(0, 0), ExactPlanarSimplifyEarClipTests.CircleRing(m, 0));
            var add = new List<Index3i>();
            Assert.True(f.Simplify.ear_clip(f.Group, f.Ring.ToList(), add));
            Assert.Equal(m - 2, add.Count);
            return f.Simplify.EarTests;
        }

        [Fact]
        public void EarClip_OnALargeConvexRing_TestsFewPoints()
        {
            int m = 300;
            long tests = EarTestsOf(m);
            // (the plain loop: about m^2 / 2 = 45 000)
            Assert.True(tests < (long)m * m / 20, $"{tests} points tested for a ring of {m}");
        }

        [Fact]
        public void EarClip_WorkGrowsLessThanQuadratically_WithTheRing()
        {
            long a = EarTestsOf(150), b = EarTestsOf(300), c = EarTestsOf(600);
            // (the plain loop: 4x per doubling)
            Assert.True(b < 3 * Math.Max(a, 1) && c < 3 * Math.Max(b, 1), $"{a} {b} {c}");
        }
    }
}
