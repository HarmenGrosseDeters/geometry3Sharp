using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // ExactPlanarSimplify.ear_clip_indexed (#2257, B2 lever 2): large polygons are clipped on a linked list, with a LooseQuadtree2d of the
    // points' boxes from EarTreeFrom points on. The ears, their order and so every result must be those of the plain exact loop and of
    // master; only the work changes.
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

        // the same ears as the plain exact loop, on the list alone and with the tree (thresholds lowered so that every polygon takes the
        // indexed path, and both of its branches; by default it starts at 256 points, with the tree), with the prefilter on and off (off: the
        // plain loop of ear_clip)
        [Theory, MemberData(nameof(Rings))]
        public void Indexed_ChoosesTheSameEars_AsThePlainExactLoop(string kind, int a, int b, int rot)
        {
            var f = FanOf(Ring(kind, a, b, rot));
            foreach (int treeFrom in new[] { int.MaxValue, 4 }) {
                f.Simplify.EarIndexFrom = 4;
                f.Simplify.EarTreeFrom = treeFrom;
                long before = f.Simplify.EarIndexedPolygons;
                ExactPlanarSimplifyEarClipTests.AssertSameEarsOf(f.Simplify, f.Group, f.Ring.ToList(), $"{kind} {a} {b} {rot} tree from {treeFrom}");
                Assert.True(f.Simplify.EarIndexedPolygons > before);
            }
        }

        // random star polygons with near-collinear points and points whose approximation is off the exact value (jitter), at two scales
        [Theory]
        [InlineData(1, 1.0, false), InlineData(2, 1.0, true), InlineData(3, 70368744177664.0, true), InlineData(4, 1.0, true), InlineData(5, 70368744177664.0, false)]
        public void Indexed_RandomStarPolygons_ChooseTheSameEars(int seed, double scale, bool jitter)
        {
            var f = FanOf(ExactPlanarSimplifyEarClipTests.RandomRing(seed, scale, jitter));
            f.Simplify.EarIndexFrom = 4;
            foreach (int treeFrom in new[] { int.MaxValue, 4 }) {
                f.Simplify.EarTreeFrom = treeFrom;
                ExactPlanarSimplifyEarClipTests.AssertSameEarsOf(f.Simplify, f.Group, f.Ring.ToList(), $"seed {seed} tree from {treeFrom}");
            }
        }

        static long VisitsOf(int m, int treeFrom)
        {
            var f = FanOf(ExactPlanarSimplifyEarClipTests.CircleRing(m, 0));
            f.Simplify.EarTreeFrom = treeFrom;
            var add = new List<Index3i>();
            Assert.True(f.Simplify.ear_clip(f.Group, f.Ring.ToList(), add));
            Assert.Equal(m - 2, add.Count);
            Assert.Equal(1, f.Simplify.EarIndexedPolygons);
            return f.Simplify.EarPointVisits;
        }

        [Fact]
        public void TreeVisits_AreAFractionOfTheScan()
        {
            // (the ears of a convex ring are the fan from its last point: long thin triangles whose boxes hold a share of the ring that grows
            // with it, so the tree's visits still grow about 3.5x per doubling, but the scan along the list visits about m^2 / 2 points:
            // the tree is a constant factor, measured 6.8x at 600 points and about 7x at 1200, not an order)
            foreach (int m in new[] { 600, 1200 }) {
                long tree = VisitsOf(m, 256), scan = VisitsOf(m, int.MaxValue);
                Assert.True(scan > (long)m * m / 4, $"{scan} visits along the list for {m}");
                Assert.True(tree * 5 < scan, $"{m}: {tree} visits with the tree, {scan} along the list");
            }
        }
    }
}
