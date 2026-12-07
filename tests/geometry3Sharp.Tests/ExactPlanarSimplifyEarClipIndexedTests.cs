using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // ExactPlanarSimplify.ear_clip_indexed (#2257, B2 lever 2): large polygons are clipped on a linked list, with a LooseQuadtree2d of the
    // points' boxes. The ears, their order and so every result must be those of the plain exact loop and of master; only the work changes.
    public class ExactPlanarSimplifyEarClipIndexedTests
    {
        static ExactPlanarSimplifyEarClipTests.Fan FanOf(List<Vector2d> ring, bool disableFilters = false)
        {
            Vector2d hub = Vector2d.Zero;
            foreach (Vector2d p in ring) hub += p;
            return new ExactPlanarSimplifyEarClipTests.Fan(hub / ring.Count, ring, disableFilters);
        }

        public static IEnumerable<object[]> Rings()
        {
            foreach (int rot in new[] { 0, 1, 37 }) {
                foreach (int m in new[] { 64, 97, 300 }) {
                    yield return new object[] { "circle", m, 0, rot };
                    yield return new object[] { "dented", m, 7, rot };
                }
                yield return new object[] { "rectangle", 40, 30, rot };
                yield return new object[] { "chain", 120, 0, rot };
            }
        }

        static List<Vector2d> Ring(string kind, int a, int b, int rot)
        {
            List<Vector2d> ring = kind == "circle" ? ExactPlanarSimplifyEarClipTests.CircleRing(a, 0) : kind == "dented" ? ExactPlanarSimplifyEarClipTests.CircleRing(a, b)
                : kind == "rectangle" ? ExactPlanarSimplifyEarClipTests.RectangleRing(a, b) : ExactPlanarSimplifyEarClipTests.ChainRing(a);
            return ExactPlanarSimplifyEarClipTests.Rotated(ring, rot);
        }

        // the same ears as the plain exact loop (threshold lowered so that every polygon takes the indexed path; by default it starts at 256
        // points), with the prefilter on and off (off: the plain loop of ear_clip)
        [Theory, MemberData(nameof(Rings))]
        public void Indexed_ChoosesTheSameEars_AsThePlainExactLoop(string kind, int a, int b, int rot)
        {
            var f = FanOf(Ring(kind, a, b, rot));
            f.Simplify.EarIndexFrom = 4;
            long before = f.Simplify.EarIndexedPolygons;
            ExactPlanarSimplifyEarClipTests.AssertSameEarsOf(f.Simplify, f.Group, f.Ring.ToList(), $"{kind} {a} {b} {rot}");
            Assert.True(f.Simplify.EarIndexedPolygons > before);
        }

        // a polygon that visits one point twice (a slit: the dented ring with its first point repeated half way round), so that a later
        // point of the list coincides with an earlier one: the walk must test every point, the last one included (the review's mutant of
        // #2298, which skipped it, chose the ear [1, 58, 59] instead of [58, 59, 60])
        [Theory, InlineData(60, 7), InlineData(61, 13), InlineData(97, 0)]
        public void Indexed_PolygonWithARepeatedPoint_ChoosesTheSameEars(int m, int dent)
        {
            var f = FanOf(ExactPlanarSimplifyEarClipTests.CircleRing(m, dent));
            f.Simplify.EarIndexFrom = 4;
            var poly = f.Ring.ToList();
            poly.Insert(poly.Count / 2, poly[0]);
            ExactPlanarSimplifyEarClipTests.AssertSameEarsOf(f.Simplify, f.Group, poly, $"ring {m} dent {dent} with a repeated point");
            Assert.True(f.Simplify.EarIndexedPolygons > 0);
        }

        // random star polygons with near-collinear points and points whose approximation is off the exact value (jitter), at two scales
        [Theory]
        [InlineData(1, 1.0, false), InlineData(2, 1.0, true), InlineData(3, 70368744177664.0, true), InlineData(4, 1.0, true), InlineData(5, 70368744177664.0, false)]
        public void Indexed_RandomStarPolygons_ChooseTheSameEars(int seed, double scale, bool jitter)
        {
            var f = FanOf(ExactPlanarSimplifyEarClipTests.RandomRing(seed, scale, jitter));
            f.Simplify.EarIndexFrom = 4;
            ExactPlanarSimplifyEarClipTests.AssertSameEarsOf(f.Simplify, f.Group, f.Ring.ToList(), $"seed {seed}");
        }

        // points with an error bound above 0 (the edge-plane points of slanted fins) through the indexed path: the filters' error bounds decide
        // what they may skip there too
        [Theory, MemberData(nameof(ExactPlanarSimplifyEarClipTests.FinSeeds), MemberType = typeof(ExactPlanarSimplifyEarClipTests))]
        public void Indexed_PointsWithAnErrorBound_ChooseTheSameEars(int seed) => ExactPlanarSimplifyEarClipTests.PointsWithAnErrorBound(seed, 4);

        static long VisitsOf(int m)
        {
            var f = FanOf(ExactPlanarSimplifyEarClipTests.CircleRing(m, 0));
            var add = new List<Index3i>();
            Assert.True(f.Simplify.ear_clip(f.Group, f.Ring.ToList(), add));
            Assert.Equal(m - 2, add.Count);
            Assert.Equal(1, f.Simplify.EarIndexedPolygons);
            return f.Simplify.EarPointVisits;
        }

        [Fact]
        public void TreeVisits_AreAFractionOfTheScan()
        {
            // (every point of a convex ring is an ear, so the first one tried is clipped each time, and a scan of the polygon per ear visits
            // sum (m - k) = about m^2 / 2 points. The ears are the fan from its last point: long thin triangles whose boxes hold a share of the
            // ring that grows with it, so the tree's visits still grow about 3.5x per doubling: a constant factor, measured about 7x fewer
            // at 600 and 1200 points, not an order)
            foreach (int m in new[] { 600, 1200 }) {
                long tree = VisitsOf(m), scan = (long)m * m / 2;
                Assert.True(tree * 4 < scan, $"{m}: {tree} visits with the tree, about {scan} for a scan");
            }
        }
    }
}
