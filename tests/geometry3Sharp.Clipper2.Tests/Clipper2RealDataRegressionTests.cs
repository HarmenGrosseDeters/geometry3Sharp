using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using g3.Clipper2;
using geometry3Sharp.Tests;
using Xunit;
using V = g3.Clipper2.Vendored;

namespace geometry3Sharp.Clipper2.Tests
{
    /// <summary>
    /// Procedural regression, invariance, determinism, and reuse tests covering exact 192-bit area and
    /// line-intersection arithmetic, iterated integer-lattice planar repair, and mixed positive/sliver spatial
    /// tree unions discovered in the Thingi10K 2D real-data benchmark.
    /// </summary>
    public class Clipper2RealDataRegressionTests
    {
        static BigInteger BigTwiceArea(V.Path64 p)
        {
            BigInteger sum = 0;
            for (int i = 0; i < p.Count; ++i) {
                V.Point64 a = p[i];
                V.Point64 b = p[(i + 1) % p.Count];
                sum += (BigInteger)a.X * b.Y - (BigInteger)a.Y * b.X;
            }
            return sum;
        }

        static Polygon2d Ring(params double[] xy)
        {
            var v = new List<Vector2d>(xy.Length / 2);
            for (int i = 0; i + 1 < xy.Length; i += 2)
                v.Add(new Vector2d(xy[i], xy[i + 1]));
            return new Polygon2d(v);
        }

        static V.Path64 VPath(params long[] xy)
        {
            var p = new V.Path64(xy.Length / 2);
            for (int i = 0; i + 1 < xy.Length; i += 2)
                p.Add(new V.Point64(xy[i], xy[i + 1]));
            return p;
        }

        [Fact]
        public void ExactTwiceArea_MatchesBigInteger_OnLarge40BitSlivers()
        {
            long baseCoord = 1L << 40;
            long dx = (1L << 38) + 7L;
            long dy = (1L << 38) + 13L;
            var posSliver = VPath(
                baseCoord, baseCoord,
                baseCoord + dx, baseCoord + dy,
                baseCoord + 2 * dx - 1, baseCoord + 2 * dy + 2);
            var negSliver = VPath(
                baseCoord, baseCoord,
                baseCoord + 2 * dx - 1, baseCoord + 2 * dy + 2,
                baseCoord + dx, baseCoord + dy);
            var quad = VPath(
                baseCoord, baseCoord,
                baseCoord + dx, baseCoord + dy,
                baseCoord + 2 * dx, baseCoord + 2 * dy,
                baseCoord + dx + 1, baseCoord + dy + 2);

            foreach (V.Path64 p in new[] { posSliver, negSliver, quad }) {
                BigInteger expected = BigTwiceArea(p);
                V.Int192 actual = V.InternalClipper.ExactTwiceArea(p);
                Assert.Equal(expected.Sign, actual.Sign);
                Assert.Equal(expected == BigInteger.Zero, actual.IsZero);
                Assert.Equal(expected, actual.ToBigInteger());
            }

            // Through the public adapter: union of an outer square and two overlapping ~2^40-coordinate slivers
            double o = Math.Pow(2, 40);
            var sq = Ring(o, o, o + 100, o, o + 100, o + 100, o, o + 100);
            var s1 = Ring(o + 10, o + 10, o + 90, o + 90, o + 50, o + 50 + 1e-9);
            Clipper2Result r = Clipper2Polygons.BooleanPaths(ClipType.Union, new[] { sq }, new[] { s1 });
            Oracle.CheckWellFormed(r);
            Assert.Single(r.Polygons);
            Assert.Equal(10000.0, r.Area, 6);
        }

        [Fact]
        public void ExactGetLineIntersectPt_AndTopX_MatchBigInteger_At52BitScale()
        {
            // Case 1 & Case 2 edges from Offsets_DifferOnlyWithinTheRounding seed 14 case 15 (coords ~2^53)
            var cases = new[] {
                (new V.Point64(-2508645729933721L, -3569796090755695L), new V.Point64(3916973774474202L, -559595962564596L),
                 new V.Point64(3803626714180897L, -1609845679617564L), new V.Point64(-8610324352268634L, 11186073111953480L)),
                (new V.Point64(9049040826951536L, 8320026737528648L), new V.Point64(-7049230465273683L, -2643451125279906L),
                 new V.Point64(-8610324352268634L, 11186073111953480L), new V.Point64(-288494287624058L, -3110404178589755L))
            };

            static long RoundBigToEven(long origin, BigInteger prod, BigInteger denPos)
            {
                if (denPos.Sign < 0) { prod = -prod; denPos = -denPos; }
                BigInteger q = BigInteger.DivRem(prod, denPos, out BigInteger rem);
                int cmp = (BigInteger.Abs(rem) << 1).CompareTo(denPos);
                BigInteger baseVal = (BigInteger)origin + q;
                if (cmp > 0 || (cmp == 0 && !baseVal.IsEven))
                    baseVal += rem.Sign;
                return (long)baseVal;
            }

            foreach (var (a, b, c, d) in cases) {
                bool rev1 = b.Y > a.Y || (b.Y == a.Y && b.X < a.X);
                bool rev2 = d.Y > c.Y || (d.Y == c.Y && d.X < c.X);
                V.Point64 l1a = rev1 ? b : a, l1b = rev1 ? a : b;
                V.Point64 l2a = rev2 ? d : c, l2b = rev2 ? c : d;
                BigInteger dy1 = (BigInteger)l1b.Y - l1a.Y, dx1 = (BigInteger)l1b.X - l1a.X;
                BigInteger dy2 = (BigInteger)l2b.Y - l2a.Y, dx2 = (BigInteger)l2b.X - l2a.X;
                BigInteger det = dy1 * dx2 - dy2 * dx1;
                BigInteger numT = ((BigInteger)l1a.X - l2a.X) * dy2 - ((BigInteger)l1a.Y - l2a.Y) * dx2;
                if (det.Sign < 0) { det = -det; numT = -numT; }
                var expected = new V.Point64(RoundBigToEven(l1a.X, numT * dx1, det), RoundBigToEven(l1a.Y, numT * dy1, det));

                foreach (var (p1, p2) in new[] { (a, b), (b, a) })
                    foreach (var (q1, q2) in new[] { (c, d), (d, c) }) {
                        Assert.True(V.InternalClipper.GetLineIntersectPt(p1, p2, q1, q2, out V.Point64 ip));
                        Assert.Equal(expected, ip);
                    }

                // Exact TopX / RoundAddMulDivToEven check at curY across 2^52 span
                long curY = (l1a.Y + l1b.Y) / 2 + 1;
                long exactTopX = RoundBigToEven(l1a.X, ((BigInteger)l1b.X - l1a.X) * ((BigInteger)curY - l1a.Y), (BigInteger)l1b.Y - l1a.Y);
                long topX = V.InternalClipper.RoundAddMulDivToEven(l1a.X, l1b.X, l1a.X, curY, l1a.Y, l1b.Y, l1a.Y);
                Assert.Equal(exactTopX, topX);
            }

            // Tie-to-even check: (0,0)-(13,2) at y=1 -> x=6.5 -> rounds to 6 (even)
            Assert.True(V.InternalClipper.GetLineIntersectPt(
                new V.Point64(0, 0), new V.Point64(13, 2), new V.Point64(-10, 1), new V.Point64(20, 1), out V.Point64 tie));
            Assert.Equal(new V.Point64(6, 1), tie);
        }

        [Fact]
        public void PlanarRepair_ResolvesMicroCrossing_BowtiePinch_TJunction_AndPhantomEdge()
        {
            // 1. Overlapping / properly crossing rectangles -> simple clean union, exact area preserved
            var crossing = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(5, 5, 15, 5, 15, 15, 5, 15)
            };
            Assert.True(V.ClipperPlanarRepair.HasDefect(crossing));
            var crossingOut = new V.Paths64(crossing);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(crossingOut, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(crossingOut));
            Assert.Equal((BigInteger)350, crossingOut.Aggregate(BigInteger.Zero, (s, p) => s + BigTwiceArea(p)));

            // 2. Shared-vertex bowtie pinch (opposite orientation lobes intersecting at vertex)
            var bowtie = new V.Paths64 { VPath(0, 0, 10, 10, 10, 0, 0, 10) };
            Assert.True(V.ClipperPlanarRepair.HasDefect(bowtie));
            var bowtieTree = new V.PolyTree64();
            bowtieTree.AddChild(bowtie[0]);
            Assert.True(V.ClipperPlanarRepair.RepairTree(bowtieTree, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(bowtieTree));
            Assert.Equal(1, bowtieTree.Count);
            Assert.True(BigTwiceArea(bowtieTree[0].Polygon) > 0);

            // 3. Vertex-on-segment-interior T-junction split & cleanup
            var tJunction = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(4, 10, 8, 10, 8, 14, 4, 14)
            };
            Assert.True(V.ClipperPlanarRepair.HasDefect(tJunction));
            var tOut = new V.Paths64(tJunction);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(tOut, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(tOut));
            Assert.Equal((BigInteger)232, tOut.Aggregate(BigInteger.Zero, (s, p) => s + BigTwiceArea(p)));

            // 4. Phantom opposite collinear edges inside outer polygon
            var phantom = new V.Paths64 {
                VPath(0, 0, 20, 0, 20, 20, 0, 20, 0, 10, 5, 10, 0, 10)
            };
            Assert.True(V.ClipperPlanarRepair.HasDefect(phantom));
            var pOut = new V.Paths64(phantom);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(pOut, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(pOut));
            Assert.Single(pOut);
            Assert.Equal((BigInteger)800, BigTwiceArea(pOut[0]));

            // 5. Outer touching CW hole at a single vertex (useExactPairAtVert == true keeps 1 outer + 1 hole)
            var touchingHoleTree = new V.PolyTree64();
            // Introduce an extra T-junction on outer edge so HasDefect triggers repair
            touchingHoleTree.AddChild(VPath(0, 0, 10, 0, 20, 0, 20, 20, 0, 20));
            touchingHoleTree[0].AddChild(VPath(10, 0, 6, 8, 14, 8));
            Assert.True(V.ClipperPlanarRepair.RepairTree(touchingHoleTree, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(touchingHoleTree));
            Assert.Equal(1, touchingHoleTree.Count);
            Assert.Equal(1, touchingHoleTree[0].Count);
            BigInteger netHoleArea = BigTwiceArea(touchingHoleTree[0].Polygon) + BigTwiceArea(touchingHoleTree[0][0].Polygon);
            Assert.Equal((BigInteger)(800 - 64), netHoleArea);

            // 6. 3+-region pinch (S1 -> V2 -> S2 -> V0 at (5,5) and (5,8)): inCount(S,V) != outCount(S,V),
            // must preserve 100% of both solids' area without dropping either polygon.
            var pinch3 = new V.Paths64 {
                VPath(0, 0, 5, 5, 2, 6, 5, 8, 0, 10),
                VPath(5, 5, 10, 0, 10, 10, 5, 8, 8, 6)
            };
            BigInteger expectedPinchArea = BigTwiceArea(pinch3[0]) + BigTwiceArea(pinch3[1]);
            Assert.True(expectedPinchArea > 0);
            var pinchOut = new V.Paths64(pinch3);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(pinchOut, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(pinchOut));
            Assert.Equal(expectedPinchArea, pinchOut.Aggregate(BigInteger.Zero, (s, p) => s + BigTwiceArea(p)));

            // 7. Pure vertex-pinch crossing at (5,5) with zero proper segment crossings and positive net area (kills M4)
            var purePinchCross = new V.Paths64 {
                VPath(0, 0, 5, 5, 10, 10, 15, 10, 15, 0, 10, 0, 5, 5, 0, 10, -10, 10, -10, 0)
            };
            Assert.True(BigTwiceArea(purePinchCross[0]) > 0);
            Assert.True(V.ClipperPlanarRepair.HasDefect(purePinchCross));
            var purePinchOut = new V.Paths64(purePinchCross);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(purePinchOut, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(purePinchOut));

            // 8. Open-unit-pixel boundary exactness: vertex (1,2) lies on closed-pixel corner of edge (4,4)->(0,0)
            // (2*|cross| == dx+dy == 8); RepairPaths must not snap (4,4)->(0,0) onto (1,2) (kills M5)
            var pixelBoundary = new V.Paths64 {
                VPath(0, 0, 4, 0, 4, 4),
                VPath(0, 2, 1, 2, 0, 3)
            };
            var pbOut = new V.Paths64(pixelBoundary);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(pbOut, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(pbOut));
            Assert.Equal(2, pbOut.Count);
            Assert.Equal((BigInteger)17, pbOut.Aggregate(BigInteger.Zero, (s, p) => s + BigTwiceArea(p)));
        }

        [Fact]
        public void SpatialTreeUnion_PurePositive_AndMixedWithNegativeSlivers_MatchesExactAreaAndSingleShot()
        {
            // Build 50x50 grid of 2500 positive CCW triangles covering [0, 50] x [0, 50] with overlap margins
            var pure = new List<Polygon2d>(2500);
            for (int ix = 0; ix < 50; ++ix)
                for (int iy = 0; iy < 50; ++iy) {
                    double x0 = ix, y0 = iy, x1 = ix + 1.0, y1 = iy + 1.0;
                    pure.Add(Ring(x0, y0, x1 + 0.1, y0, x0, y1 + 0.1));
                    if (pure.Count < 2500)
                        pure.Add(Ring(x1, y1, x0 - 0.1, y1, x1, y0 - 0.1));
                }
            while (pure.Count < 2500)
                pure.Add(Ring(10, 10, 12, 10, 10, 12));

            Clipper2Result pureRes = Clipper2Polygons.BooleanPaths(
                ClipType.Union, pure, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.NonZero });
            Oracle.CheckWellFormed(pureRes);

            Clipper2Result singleShotPure = Clipper2Polygons.BooleanPaths(
                ClipType.Union, pure, Array.Empty<Polygon2d>(),
                new Clipper2Options { FillRule = FillRule.NonZero, PreserveCollinear = true });
            Assert.Equal(singleShotPure.Area, pureRes.Area, 6);

            // 2^k bit identity on pure path
            double powScale = 1024.0;
            var pureScaled = pure.Select(p => new Polygon2d(p.Vertices.Select(v => v * powScale))).ToList();
            Clipper2Result pureScaledRes = Clipper2Polygons.BooleanPaths(
                ClipType.Union, pureScaled, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.NonZero });
            Assert.Equal(pureRes.Polygons.Count, pureScaledRes.Polygons.Count);
            Assert.Equal(pureRes.Polygons[0].Outer.Vertices.Select(v => v * powScale), pureScaledRes.Polygons[0].Outer.Vertices);

            // Add 4 clockwise negative holes + 4 negative slivers + 4 concave quads (mixed >=2048 path)
            var mixed = new List<Polygon2d>(pure);
            // Make sure full [0,50]x[0,50] is solid by covering the missing top-right corners cleanly with 40 quads/tris
            for (int ix = 0; ix < 50; ++ix)
                for (int iy = 0; iy < 50; ++iy)
                    mixed.Add(Ring(ix, iy, ix + 1.0, iy, ix, iy + 1.0));
            // 4 separated CW hole triangles deep inside [0,50]x[0,50] where both halves overlap once -> +2 - 1 = +1 (for NonZero);
            // wait: cover holes with single quad of weight 1? Better: make a solid outer square [0,50]^2 + 2500 tiny interior
            // positive triangles entirely inside [0,50]^2 away from the 4 CW holes, wait let's test NonZero cancellation cleanly!
            mixed.Clear();
            // Fill 50x50 cells strictly once using disjoint squares? First fill half of each cell cleanly as positive tris
            for (int ix = 0; ix < 50; ++ix)
                for (int iy = 0; iy < 50; ++iy) {
                    mixed.Add(Ring(ix, iy, ix + 1, iy, ix + 1, iy + 1));
                    mixed.Add(Ring(ix, iy, ix + 1, iy + 1, ix, iy + 1));
                }
            // Add 4 CW negative triangles (winding -1 cancels single +1 tile -> carves 4 real holes of area 0.125 each!)
            mixed.Add(Ring(10.2, 10.2, 10.2, 10.7, 10.7, 10.2));
            mixed.Add(Ring(20.2, 20.2, 20.2, 20.7, 20.7, 20.2));
            // Add 4 negative isolated slivers in negative x/y outside [0,50]^2 (NonZero keeps negative regions; Positive ignores them)
            mixed.Add(Ring(-5, -5, -5, -4, -4, -4));
            mixed.Add(Ring(-8, -8, -8, -7, -7, -7));
            // Double-covered cell [30,31]^2 (winding +2) + CW negative triangle (-1) => net +1 solid (kills M7: touchesOther = true)
            mixed.Add(Ring(30, 30, 31, 30, 31, 31));
            mixed.Add(Ring(30, 30, 31, 31, 30, 31));
            mixed.Add(Ring(30.2, 30.2, 30.2, 30.7, 30.7, 30.2));

            foreach (FillRule rule in new[] { FillRule.NonZero, FillRule.Positive }) {
                var optsTree = new Clipper2Options { FillRule = rule, PreserveCollinear = false };
                var optsSingle = new Clipper2Options { FillRule = rule, PreserveCollinear = true };
                Clipper2Result mixedRes = Clipper2Polygons.BooleanPaths(ClipType.Union, mixed, Array.Empty<Polygon2d>(), optsTree);
                Clipper2Result mixedSingle = Clipper2Polygons.BooleanPaths(ClipType.Union, mixed, Array.Empty<Polygon2d>(), optsSingle);
                Oracle.CheckWellFormed(mixedRes);
                Assert.Equal(mixedSingle.Area, mixedRes.Area, 6);
                Assert.True(mixedRes.Polygons.Sum(g => g.Holes.Count) == 2);
                Assert.Equal(rule == FillRule.NonZero ? 3 : 1, mixedRes.Polygons.Count);

                // 2^k bit identity on mixed path
                var mixedScaled = mixed.Select(p => new Polygon2d(p.Vertices.Select(v => v * powScale))).ToList();
                Clipper2Result mixedScaledRes = Clipper2Polygons.BooleanPaths(
                    ClipType.Union, mixedScaled, Array.Empty<Polygon2d>(), optsTree);
                Assert.Equal(mixedRes.Polygons.Count, mixedScaledRes.Polygons.Count);
                for (int i = 0; i < mixedRes.Polygons.Count; ++i) {
                    Assert.Equal(mixedRes.Polygons[i].Outer.Vertices.Select(v => v * powScale), mixedScaledRes.Polygons[i].Outer.Vertices);
                    Assert.Equal(mixedRes.Polygons[i].Holes.Count, mixedScaledRes.Polygons[i].Holes.Count);
                    for (int h = 0; h < mixedRes.Polygons[i].Holes.Count; ++h)
                        Assert.Equal(mixedRes.Polygons[i].Holes[h].Vertices.Select(v => v * powScale), mixedScaledRes.Polygons[i].Holes[h].Vertices);
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Clipper2_SimilarityInvariance_CoversScaleRotationAndUtm(string similarityName)
        {
            Similarity s = Similarity.ByName(similarityName);
            Polygon2d Map(Polygon2d p) => new Polygon2d(p.Vertices.Select(s.Apply2d));

            // Self-intersecting subject + square clip + touching hole triangle
            Polygon2d subj = Ring(0, 0, 10, 0, 10, 10, 0, 10);
            Polygon2d hole = Ring(5, 0, 3, 4, 7, 4);
            Polygon2d clip = Ring(6, 2, 14, 2, 14, 8, 6, 8);
            double expectedArea = 100.0 - 8.0 + 48.0 - 30.0; // union minus hole: compute exact via reference at identity
            Clipper2Result baseline = Clipper2Polygons.BooleanPaths(ClipType.Union, new[] { subj, hole }, new[] { clip });
            expectedArea = baseline.Area;

            Clipper2Result res = Clipper2Polygons.BooleanPaths(
                ClipType.Union, new[] { Map(subj), Map(hole) }, new[] { Map(clip) });
            Oracle.CheckWellFormed(res);
            Assert.Equal(expectedArea * s.Scale * s.Scale, res.Area, Math.Max(1e-6, expectedArea * s.Scale * s.Scale * 1e-6));

            if (s.IsExact) {
                Assert.Equal(baseline.Polygons.Count, res.Polygons.Count);
                for (int i = 0; i < baseline.Polygons.Count; ++i) {
                    Assert.Equal(baseline.Polygons[i].Outer.Vertices.Select(v => s.Apply2d(v)), res.Polygons[i].Outer.Vertices);
                    Assert.Equal(baseline.Polygons[i].Holes.Count, res.Polygons[i].Holes.Count);
                    for (int h = 0; h < baseline.Polygons[i].Holes.Count; ++h)
                        Assert.Equal(baseline.Polygons[i].Holes[h].Vertices.Select(v => s.Apply2d(v)), res.Polygons[i].Holes[h].Vertices);
                }
            }
        }

        [Fact]
        public void Clipper2_Determinism_And_Clipper64Reuse_AreBitIdentical()
        {
            Polygon2d a = Ring(0, 0, 8, 0, 8, 8, 0, 8, 4, 0);
            Polygon2d b = Ring(2, -1, 6, 5, 1, 5);
            Clipper2Result r1 = Clipper2Polygons.BooleanPaths(ClipType.Union, new[] { a }, new[] { b });
            Clipper2Result r2 = Clipper2Polygons.BooleanPaths(ClipType.Union, new[] { a }, new[] { b });
            Oracle.CheckWellFormed(r1);
            Assert.Equal(r1.Polygons.Count, r2.Polygons.Count);
            for (int i = 0; i < r1.Polygons.Count; ++i) {
                Assert.Equal(r1.Polygons[i].Outer.Vertices, r2.Polygons[i].Outer.Vertices);
                Assert.Equal(r1.Polygons[i].Holes.Count, r2.Polygons[i].Holes.Count);
                for (int h = 0; h < r1.Polygons[i].Holes.Count; ++h)
                    Assert.Equal(r1.Polygons[i].Holes[h].Vertices, r2.Polygons[i].Holes[h].Vertices);
            }

            // Clipper64 reuse on repaired bowtie output (repeat Execute without Clear)
            var c = new V.Clipper64();
            c.AddSubject(VPath(0, 0, 10, 10, 10, 0, 0, 10));
            var out1 = new V.PolyTree64();
            var out2 = new V.PolyTree64();
            Assert.True(c.Execute(V.ClipType.Union, V.FillRule.NonZero, out1));
            Assert.True(c.Execute(V.ClipType.Union, V.FillRule.NonZero, out2));
            AssertPolyTreeBitIdentical(out1, out2);

            // Clipper64 reuse across distinct inputs A -> Clear() -> B (Paths64 and PolyTree64) matches fresh instances bit-for-bit
            V.Path64 subA = VPath(0, 0, 20, 20, 20, 0, 0, 10);
            V.Path64 clipA = VPath(5, -2, 15, -2, 15, 18, 5, 18);
            V.Path64 subBOuter = VPath(-4, -4, 24, -4, 24, 24, -4, 24);
            V.Path64 subBHole = VPath(2, 2, 2, 10, 10, 10, 10, 2);
            V.Path64 clipB = VPath(8, 8, 30, 8, 30, 30, 8, 30);

            var reusable = new V.Clipper64();
            reusable.AddSubject(subA);
            reusable.AddClip(clipA);
            var reuseTreeA = new V.PolyTree64();
            Assert.True(reusable.Execute(V.ClipType.Union, V.FillRule.NonZero, reuseTreeA));

            var freshA = new V.Clipper64();
            freshA.AddSubject(subA);
            freshA.AddClip(clipA);
            var freshTreeA = new V.PolyTree64();
            Assert.True(freshA.Execute(V.ClipType.Union, V.FillRule.NonZero, freshTreeA));
            AssertPolyTreeBitIdentical(freshTreeA, reuseTreeA);

            reusable.Clear();
            reusable.AddSubject(subBOuter);
            reusable.AddSubject(subBHole);
            reusable.AddClip(clipB);
            var reusePathsB = new V.Paths64();
            Assert.True(reusable.Execute(V.ClipType.Difference, V.FillRule.NonZero, reusePathsB));

            var freshBPathsClipper = new V.Clipper64();
            freshBPathsClipper.AddSubject(subBOuter);
            freshBPathsClipper.AddSubject(subBHole);
            freshBPathsClipper.AddClip(clipB);
            var freshPathsB = new V.Paths64();
            Assert.True(freshBPathsClipper.Execute(V.ClipType.Difference, V.FillRule.NonZero, freshPathsB));
            Assert.Equal(freshPathsB.Count, reusePathsB.Count);
            for (int i = 0; i < freshPathsB.Count; ++i)
                Assert.Equal(freshPathsB[i], reusePathsB[i]);

            reusable.Clear();
            reusable.AddSubject(subBOuter);
            reusable.AddSubject(subBHole);
            reusable.AddClip(clipB);
            var reuseTreeB = new V.PolyTree64();
            Assert.True(reusable.Execute(V.ClipType.Difference, V.FillRule.NonZero, reuseTreeB));

            var freshBTreeClipper = new V.Clipper64();
            freshBTreeClipper.AddSubject(subBOuter);
            freshBTreeClipper.AddSubject(subBHole);
            freshBTreeClipper.AddClip(clipB);
            var freshTreeB = new V.PolyTree64();
            Assert.True(freshBTreeClipper.Execute(V.ClipType.Difference, V.FillRule.NonZero, freshTreeB));
            AssertPolyTreeBitIdentical(freshTreeB, reuseTreeB);
        }

        static void AssertPolyTreeBitIdentical(V.PolyPath64 expected, V.PolyPath64 actual)
        {
            Assert.Equal(expected.IsHole, actual.IsHole);
            Assert.Equal(expected.Polygon, actual.Polygon);
            Assert.Equal(expected.Count, actual.Count);
            for (int i = 0; i < expected.Count; ++i)
                AssertPolyTreeBitIdentical(expected[i], actual[i]);
        }

        private static long BigRoundEven(System.Numerics.BigInteger num, System.Numerics.BigInteger den)
        {
            int sign = num.Sign * den.Sign;
            System.Numerics.BigInteger absNum = System.Numerics.BigInteger.Abs(num);
            System.Numerics.BigInteger absDen = System.Numerics.BigInteger.Abs(den);
            System.Numerics.BigInteger quot = System.Numerics.BigInteger.DivRem(absNum, absDen, out System.Numerics.BigInteger rem);
            int cmp = (rem << 1).CompareTo(absDen);
            if (cmp > 0 || (cmp == 0 && !quot.IsEven))
                quot += 1;
            return (long)(sign < 0 ? -quot : quot);
        }

        private static long BigRoundAddMulDivToEven(long origin, long a1, long a2, long b1, long b2, long d1, long d2)
        {
            System.Numerics.BigInteger da = (System.Numerics.BigInteger)a1 - a2;
            System.Numerics.BigInteger db = (System.Numerics.BigInteger)b1 - b2;
            System.Numerics.BigInteger dd = (System.Numerics.BigInteger)d1 - d2;
            if (dd.IsZero)
                return origin;
            return (long)((System.Numerics.BigInteger)origin + BigRoundEven(da * db, dd));
        }

        private static bool BigSegsIntersect(V.Point64 a, V.Point64 b, V.Point64 c, V.Point64 d, bool inclusive)
        {
            System.Numerics.BigInteger dx1 = (System.Numerics.BigInteger)b.X - a.X;
            System.Numerics.BigInteger dy1 = (System.Numerics.BigInteger)b.Y - a.Y;
            System.Numerics.BigInteger dx2 = (System.Numerics.BigInteger)d.X - c.X;
            System.Numerics.BigInteger dy2 = (System.Numerics.BigInteger)d.Y - c.Y;
            System.Numerics.BigInteger cp = dy1 * dx2 - dy2 * dx1;
            if (cp.IsZero)
                return false;

            System.Numerics.BigInteger t = ((System.Numerics.BigInteger)a.X - c.X) * dy2 - ((System.Numerics.BigInteger)a.Y - c.Y) * dx2;
            int tSign = t.Sign;
            int cpSign = cp.Sign;
            if (inclusive)
            {
                if (tSign == 0) return true;
                if (tSign > 0) { if (cpSign < 0 || t > cp) return false; }
                else if (cpSign > 0 || t < cp) return false;

                System.Numerics.BigInteger u = ((System.Numerics.BigInteger)a.X - c.X) * dy1 - ((System.Numerics.BigInteger)a.Y - c.Y) * dx1;
                int uSign = u.Sign;
                if (uSign == 0) return true;
                if (uSign > 0) return cpSign > 0 && u <= cp;
                return cpSign < 0 && u >= cp;
            }
            else
            {
                if (tSign == 0) return false;
                if (tSign > 0) { if (cpSign < 0 || t >= cp) return false; }
                else if (cpSign > 0 || t <= cp) return false;

                System.Numerics.BigInteger u = ((System.Numerics.BigInteger)a.X - c.X) * dy1 - ((System.Numerics.BigInteger)a.Y - c.Y) * dx1;
                int uSign = u.Sign;
                if (uSign == 0) return false;
                if (uSign > 0) return cpSign > 0 && u < cp;
                return cpSign < 0 && u > cp;
            }
        }

        private static bool BigTryGetInteriorIntersectPt(V.Point64 p1, V.Point64 p2, V.Point64 p3, V.Point64 p4, out V.Point64 ip)
        {
            System.Numerics.BigInteger dx1 = (System.Numerics.BigInteger)p2.X - p1.X;
            System.Numerics.BigInteger dy1 = (System.Numerics.BigInteger)p2.Y - p1.Y;
            System.Numerics.BigInteger dx2 = (System.Numerics.BigInteger)p4.X - p3.X;
            System.Numerics.BigInteger dy2 = (System.Numerics.BigInteger)p4.Y - p3.Y;
            System.Numerics.BigInteger det = dx1 * dy2 - dy1 * dx2;
            if (det.IsZero)
            {
                ip = default(V.Point64);
                return false;
            }
            System.Numerics.BigInteger num = ((System.Numerics.BigInteger)p3.X - p1.X) * dy2 - ((System.Numerics.BigInteger)p3.Y - p1.Y) * dx2;
            long ox = BigRoundEven(num * dx1, det);
            long oy = BigRoundEven(num * dy1, det);
            ip = new V.Point64((long)((System.Numerics.BigInteger)p1.X + ox), (long)((System.Numerics.BigInteger)p1.Y + oy));
            return true;
        }

        [Fact]
        public void ExactFilters_MatchBigInteger_OnRandomAndAdversarialNearTies()
        {
            // 1. Explicit carryOut == true 128-bit cases for RoundAddMulDivToEven
            Assert.Equal(
                BigRoundAddMulDivToEven(0, (1L << 60) - 1, 0, (1L << 60) - 3, 0, (1L << 61) - 1, 0),
                V.InternalClipper.RoundAddMulDivToEven(0, (1L << 60) - 1, 0, (1L << 60) - 3, 0, (1L << 61) - 1, 0));

            // uDen > 2^63 via signed difference, rem >= 2^63 where (rem << 1) overflows ulong and wraps < uDen if carryOut is dropped
            Assert.Equal(
                BigRoundAddMulDivToEven(17, 2305843009213693957L, 0, 2305843009213693952L, 0, 6917529027641081863L, -6917529027641081856L),
                V.InternalClipper.RoundAddMulDivToEven(17, 2305843009213693957L, 0, 2305843009213693952L, 0, 6917529027641081863L, -6917529027641081856L));

            // 2. Adversarial near-tie RoundAddMulDivToEven (M9: exact frac < 0.5 while IEEE double rounds > k + 0.5)
            // Exact (1099511627899 * 1054355) / 1158696234316292 = 1000 + 0.5 - 1/uDen -> 1000 (double rounds to 1001)
            Assert.Equal(
                BigRoundAddMulDivToEven(42, 1099511627899L, 0, 1054355L, 0, 1158696234316292L, 0),
                V.InternalClipper.RoundAddMulDivToEven(42, 1099511627899L, 0, 1054355L, 0, 1158696234316292L, 0));
            Assert.Equal(
                BigRoundAddMulDivToEven(-42, 35184372088955L, 0, -131093L, 0, 401080425239771984L, 0),
                V.InternalClipper.RoundAddMulDivToEven(-42, 35184372088955L, 0, -131093L, 0, 401080425239771984L, 0));

            // Exact .5 half-integer tie-to-even checks (kills M2: even baseVal must not round away from zero)
            Assert.Equal(0L, V.InternalClipper.RoundAddMulDivToEven(0, 1, 0, 1, 0, 2, 0));
            Assert.Equal(2L, V.InternalClipper.RoundAddMulDivToEven(0, 3, 0, 1, 0, 2, 0));
            Assert.Equal(2L, V.InternalClipper.RoundAddMulDivToEven(2, 1, 0, 1, 0, 2, 0));
            Assert.Equal(2L, V.InternalClipper.RoundAddMulDivToEven(1, 1, 0, 1, 0, 2, 0));
            Assert.Equal(1L << 53, V.InternalClipper.RoundAddMulDivToEven(0, (1L << 54) + 1, 0, 1, 0, 2, 0));

            // 3. Adversarial near-parallel and near-half intersection cases for GetLineIntersectPt (M8)
            var m8A1 = new V.Point64(0, 0);
            var m8A2 = new V.Point64(1125899906842625L, 1125899906842627L);
            var m8A3 = new V.Point64(-3, 15);
            var m8A4 = new V.Point64(1125899906842623L, 1125899906842612L);
            Assert.True(BigTryGetInteriorIntersectPt(m8A1, m8A2, m8A3, m8A4, out V.Point64 bigIpA));
            Assert.True(V.InternalClipper.GetLineIntersectPt(m8A1, m8A2, m8A3, m8A4, out V.Point64 gotIpA));
            Assert.Equal(bigIpA, gotIpA);
            Assert.Equal(BigSegsIntersect(m8A1, m8A2, m8A3, m8A4, false), V.InternalClipper.SegsIntersect(m8A1, m8A2, m8A3, m8A4, false));

            var m8B1 = new V.Point64(0, 0);
            var m8B2 = new V.Point64(1099511627777L, 1099511627775L);
            var m8B3 = new V.Point64(1099511627728L, 1);
            var m8B4 = new V.Point64(-47, 1099511627778L);
            Assert.True(BigTryGetInteriorIntersectPt(m8B1, m8B2, m8B3, m8B4, out V.Point64 bigIpB));
            Assert.True(V.InternalClipper.GetLineIntersectPt(m8B1, m8B2, m8B3, m8B4, out V.Point64 gotIpB));
            Assert.Equal(bigIpB, gotIpB);

            // 4. Deterministic seed=2026 sweep across scales 2^20, 2^40, 2^50, 2^51 + collinear / endpoint touches
            var rng = new Random(2026);
            int[] scales = new[] { 20, 40, 50, 51 };
            for (int si = 0; si < scales.Length; ++si)
            {
                long bound = 1L << scales[si];
                for (int trial = 0; trial < 250; ++trial)
                {
                    long NextCoord()
                    {
                        byte[] buf = new byte[8];
                        rng.NextBytes(buf);
                        ulong raw = BitConverter.ToUInt64(buf, 0) & (ulong)(bound * 2 - 1);
                        return (long)raw - bound;
                    }

                    long origin = NextCoord();
                    long a1 = NextCoord(), a2 = NextCoord();
                    long b1 = NextCoord(), b2 = NextCoord();
                    long d1 = NextCoord(), d2 = NextCoord();
                    if (d1 == d2) d1 += 1;
                    // Keep |round((a1-a2)*(b1-b2)/(d1-d2))| within long bounds
                    if (Math.Abs((double)(a1 - a2) * (double)(b1 - b2) / (double)(d1 - d2)) < 4e18)
                    {
                        Assert.Equal(
                            BigRoundAddMulDivToEven(origin, a1, a2, b1, b2, d1, d2),
                            V.InternalClipper.RoundAddMulDivToEven(origin, a1, a2, b1, b2, d1, d2));
                    }

                    var p1 = new V.Point64(NextCoord(), NextCoord());
                    var p2 = new V.Point64(NextCoord(), NextCoord());
                    var p3 = new V.Point64(NextCoord(), NextCoord());
                    var p4 = new V.Point64(NextCoord(), NextCoord());
                    if ((p1.X == p2.X && p1.Y == p2.Y) || (p3.X == p4.X && p3.Y == p4.Y))
                        continue;

                    Assert.Equal(BigSegsIntersect(p1, p2, p3, p4, false), V.InternalClipper.SegsIntersect(p1, p2, p3, p4, false));
                    Assert.Equal(BigSegsIntersect(p1, p2, p3, p4, true), V.InternalClipper.SegsIntersect(p1, p2, p3, p4, true));

                    if (p2.Y != p1.Y && Math.Abs((double)(p2.X - p1.X) * (double)(p3.Y - p1.Y) / (double)(p2.Y - p1.Y)) < 4e18)
                    {
                        double dx = (double)(p2.X - p1.X) / (double)(p2.Y - p1.Y);
                        Assert.Equal(
                            BigRoundAddMulDivToEven(p1.X, p2.X, p1.X, p3.Y, p1.Y, p2.Y, p1.Y),
                            V.InternalClipper.TopX(p1.X, p1.Y, p2.X, p2.Y, dx, p3.Y));
                    }

                    if (BigSegsIntersect(p1, p2, p3, p4, false))
                    {
                        Assert.True(BigTryGetInteriorIntersectPt(p1, p2, p3, p4, out V.Point64 expIp));
                        Assert.True(V.InternalClipper.GetLineIntersectPt(p1, p2, p3, p4, out V.Point64 actIp));
                        Assert.Equal(expIp, actIp);
                    }
                }
            }

            // 5. Adversarial near-tie TopX filter killer (M10: exact 1042056296758615 vs naive double 1042056296758614)
            long txDx = 1125899906842641L;
            long txDy = 1407374883553313L;
            long txCy = 1302570370948279L;
            double txSlope = (double)txDx / (double)txDy;
            Assert.Equal(1042056296758615L, V.InternalClipper.TopX(0, 0, txDx, txDy, txSlope, txCy));
            Assert.Equal(123L + 1042056296758615L, V.InternalClipper.TopX(123L, -50L, 123L + txDx, -50L + txDy, txSlope, -50L + txCy));
            Assert.Equal(123L - 1042056296758615L, V.InternalClipper.TopX(123L, -50L, 123L - txDx, -50L + txDy, (double)(-txDx) / (double)txDy, -50L + txCy));

            // 6. Explicit edge-touching and collinear cases for SegsIntersect(inclusive = false / true)
            var t1a = new V.Point64(0, 0);
            var t1b = new V.Point64(1L << 50, 1L << 50);
            var t2a = new V.Point64(1L << 49, 1L << 49); // lies strictly on (t1a, t1b)
            var t2b = new V.Point64(1L << 49, -(1L << 49));
            Assert.False(V.InternalClipper.SegsIntersect(t1a, t1b, t2a, t2b, false));
            Assert.True(V.InternalClipper.SegsIntersect(t1a, t1b, t2a, t2b, true));

            var c1a = new V.Point64(0, 0);
            var c1b = new V.Point64(1L << 50, (1L << 50) + 2);
            var c2a = new V.Point64(1L << 49, (1L << 49) + 1); // midpoint
            var c2b = new V.Point64(3L << 49, (3L << 49) + 3);
            Assert.False(V.InternalClipper.SegsIntersect(c1a, c1b, c2a, c2b, false));
            Assert.False(V.InternalClipper.SegsIntersect(c1a, c1b, c2a, c2b, true));
            Assert.Equal(BigSegsIntersect(c1a, c1b, c2a, c2b, true), V.InternalClipper.SegsIntersect(c1a, c1b, c2a, c2b, true));
        }

        [Fact]
        public void DoHorizontal_ExtrapolatedTopXOverflow_SaturatesInsteadOfFailing()
        {
            Assert.Equal(long.MaxValue, V.InternalClipper.RoundAddMulDivToEven(0, 1L << 40, 0, 1L << 40, 0, 1, 0));
            Assert.Equal(long.MinValue, V.InternalClipper.RoundAddMulDivToEven(0, -(1L << 40), 0, 1L << 40, 0, 1, 0));
            Assert.Equal(long.MaxValue, V.InternalClipper.RoundAddMulDivToEven(long.MaxValue - 10, 100, 0, 1, 0, 1, 0));
            Assert.Equal(long.MinValue, V.InternalClipper.RoundAddMulDivToEven(long.MinValue + 10, -100, 0, 1, 0, 1, 0));

            var c = new V.Clipper64();
            c.AddSubject(VPath(0, 0, 1L << 40, 1, 1L << 40, 10, -100, 10, -100, 0));
            c.AddSubject(VPath(-50, 0, 0, 0, 0, 1L << 40, -50, 1L << 40));
            var tree = new V.PolyTree64();
            Assert.True(c.Execute(V.ClipType.Union, V.FillRule.NonZero, tree));
            Assert.True(tree.Count > 0);
            Assert.False(V.ClipperPlanarRepair.HasDefect(tree));
        }

        static V.Path64 MakeDisjointPositiveTri(int idx)
        {
            long x = idx * 10L;
            return VPath(x, 0, x + 8, 0, x + 4, 6);
        }

        static V.Path64 MakeDisjointNegativeSliver(int idx)
        {
            long x = -1000L - idx * 10L;
            return VPath(x, -1000, x + 4, -994, x + 8, -1000);
        }

        [Fact]
        public void SpatialTreeUnion_Boundaries_AndNegativeSliverCap_TriggerExactCutoffs()
        {
            var clipEmpty = new V.Paths64();
            var optsNonZero = new Clipper2Options { FillRule = FillRule.NonZero, PreserveCollinear = false };
            var optsPositive = new Clipper2Options { FillRule = FillRule.Positive, PreserveCollinear = false };

            // 2047 positive convex triangles -> below threshold (2048)
            var s2047 = new V.Paths64(2047);
            for (int i = 0; i < 2047; ++i)
                s2047.Add(MakeDisjointPositiveTri(i));
            var r2047 = new Clipper2Result { Status = Clipper2Status.Success, Frame = new ClipperFrame(Vector2d.Zero, 1.0) };
            Assert.False(Clipper2Polygons.TryExecuteSpatialTreeUnion(ClipType.Union, optsNonZero, s2047, clipEmpty, null, r2047));

            // 2048 positive convex triangles -> triggers spatial tree union
            var s2048 = new V.Paths64(s2047);
            s2048.Add(MakeDisjointPositiveTri(2047));
            var r2048 = new Clipper2Result { Status = Clipper2Status.Success, Frame = new ClipperFrame(Vector2d.Zero, 1.0) };
            Assert.True(Clipper2Polygons.TryExecuteSpatialTreeUnion(ClipType.Union, optsNonZero, s2048, clipEmpty, null, r2048));
            Oracle.CheckWellFormed(r2048);
            Assert.Equal(2048, r2048.Polygons.Count);
            Assert.Equal(2048 * 24.0, r2048.Area, 1e-6);

            // 2048 positive + 256 negative slivers -> hits SpatialTreeMaxOtherPaths (256) and succeeds
            var s256Neg = new V.Paths64(s2048);
            for (int i = 0; i < 256; ++i)
                s256Neg.Add(MakeDisjointNegativeSliver(i));

            var r256Pos = new Clipper2Result { Status = Clipper2Status.Success, Frame = new ClipperFrame(Vector2d.Zero, 1.0) };
            Assert.True(Clipper2Polygons.TryExecuteSpatialTreeUnion(ClipType.Union, optsPositive, s256Neg, clipEmpty, null, r256Pos));
            Oracle.CheckWellFormed(r256Pos);
            Assert.Equal(2048, r256Pos.Polygons.Count);
            Assert.Equal(2048 * 24.0, r256Pos.Area, 1e-6);

            var r256Nz = new Clipper2Result { Status = Clipper2Status.Success, Frame = new ClipperFrame(Vector2d.Zero, 1.0) };
            Assert.True(Clipper2Polygons.TryExecuteSpatialTreeUnion(ClipType.Union, optsNonZero, s256Neg, clipEmpty, null, r256Nz));
            Oracle.CheckWellFormed(r256Nz);
            Assert.Equal(2048 + 256, r256Nz.Polygons.Count);
            Assert.Equal((2048 + 256) * 24.0, r256Nz.Area, 1e-6);

            // 2048 positive + 257 negative slivers -> exceeds cap (256) and returns false
            var s257Neg = new V.Paths64(s256Neg);
            s257Neg.Add(MakeDisjointNegativeSliver(256));
            var r257 = new Clipper2Result { Status = Clipper2Status.Success, Frame = new ClipperFrame(Vector2d.Zero, 1.0) };
            Assert.False(Clipper2Polygons.TryExecuteSpatialTreeUnion(ClipType.Union, optsPositive, s257Neg, clipEmpty, null, r257));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void SpatialTreeUnion_SimilarityInvariance_CoversScaleRotationAndUtm(string similarityName)
        {
            Similarity s = Similarity.ByName(similarityName);

            var tris = new List<Polygon2d>(2048);
            for (int iy = 0; iy < 32; ++iy) {
                for (int ix = 0; ix < 32; ++ix) {
                    double x0 = ix * 0.8;
                    double y0 = iy * 0.8;
                    double x1 = x0 + 1.0;
                    double y1 = y0 + 1.0;
                    tris.Add(Ring(x0, y0, x1, y0, x1, y1));
                    tris.Add(Ring(x0, y0, x1, y1, x0, y1));
                }
            }

            Clipper2Result baseline = Clipper2Polygons.BooleanPaths(ClipType.Union, tris, Array.Empty<Polygon2d>());
            var mapped = new List<Polygon2d>(tris.Count);
            for (int i = 0; i < tris.Count; ++i)
                mapped.Add(new Polygon2d(tris[i].Vertices.Select(s.Apply2d)));

            Clipper2Result res = Clipper2Polygons.BooleanPaths(ClipType.Union, mapped, Array.Empty<Polygon2d>());
            Oracle.CheckWellFormed(res);
            Assert.Single(res.Polygons);
            Assert.Empty(res.Polygons[0].Holes);
            double expectedArea = baseline.Area * s.Scale * s.Scale;
            Assert.Equal(expectedArea, res.Area, Math.Max(1e-6, expectedArea * 1e-6));

            if (s.IsExact) {
                Assert.Equal(baseline.Polygons[0].Outer.Vertices.Select(s.Apply2d), res.Polygons[0].Outer.Vertices);
            }
        }

        static bool BigPerpDistSqGtOne(V.Point64 pt, V.Point64 line1, V.Point64 line2)
        {
            if (line1.X == line2.X && line1.Y == line2.Y) return false;
            BigInteger dx = (BigInteger)line2.X - line1.X;
            BigInteger dy = (BigInteger)line2.Y - line1.Y;
            BigInteger px = (BigInteger)pt.X - line1.X;
            BigInteger py = (BigInteger)pt.Y - line1.Y;
            BigInteger cross = px * dy - py * dx;
            return cross * cross > dx * dx + dy * dy;
        }

        [Fact]
        public void PerpendicDistFromLineSqrdGreaterThanOne_MatchesBigInteger_AcrossAllWordBranches()
        {
            void Check(V.Point64 pt, V.Point64 line1, V.Point64 line2)
            {
                bool expected = BigPerpDistSqGtOne(pt, line1, line2);
                bool actual = V.InternalClipper.PerpendicDistFromLineSqrdGreaterThanOne(pt, line1, line2);
                Assert.Equal(expected, actual);
            }

            // Degenerate line
            Check(new V.Point64(5, 7), new V.Point64(3, 4), new V.Point64(3, 4));

            // W1 == 0 (both <= and >)
            Check(new V.Point64(5, 1), new V.Point64(0, 0), new V.Point64(10, 0));
            Check(new V.Point64(5, 2), new V.Point64(0, 0), new V.Point64(10, 0));
            Check(new V.Point64(1L << 49, 1), new V.Point64(0, 0), new V.Point64(1L << 50, 0));
            Check(new V.Point64(1L << 49, 2), new V.Point64(0, 0), new V.Point64(1L << 50, 0));

            // W1 == 1: line = (MinValue, MinValue) -> (MaxValue, MaxValue - 1) so lenSq.W2 == 1 and lenSq.W1 = 2^64 - 6
            var l1 = new V.Point64(long.MinValue, long.MinValue);
            var l2 = new V.Point64(long.MaxValue, long.MaxValue - 1);

            // W1 == 1, <= case (absCross ~ 1.25 * 2^64, W0 < 2^63)
            var ptW1Le = new V.Point64((1L << 62) + 2, 1L << 62);
            V.Int192 acLe = V.Int192.CrossDiff(l1, ptW1Le, l1, l2).Abs();
            Assert.True(acLe.W2 == 0 && acLe.W1 == 1 && (acLe.W0 >> 63) == 0);
            Assert.False(BigPerpDistSqGtOne(ptW1Le, l1, l2));
            Check(ptW1Le, l1, l2);

            // W1 == 1, > case with (W0 >> 63) == 0 and carry == 1 into w2 (kills M12)
            var ptW1Carry = new V.Point64(1476627963145224194L, 1476627963145224192L);
            V.Int192 acCarry = V.Int192.CrossDiff(l1, ptW1Carry, l1, l2).Abs();
            Assert.True(acCarry.W2 == 0 && acCarry.W1 == 1 && (acCarry.W0 >> 63) == 0);
            Assert.True(BigPerpDistSqGtOne(ptW1Carry, l1, l2));
            Check(ptW1Carry, l1, l2);

            // W1 == 1, > case with (W0 >> 63) == 1
            var ptW1Hi = new V.Point64(-(1L << 62) + 2, -(1L << 62));
            V.Int192 acHi = V.Int192.CrossDiff(l1, ptW1Hi, l1, l2).Abs();
            Assert.True(acHi.W2 == 0 && acHi.W1 == 1 && (acHi.W0 >> 63) == 1);
            Check(ptW1Hi, l1, l2);

            // W1 >= 2 (W2 == 0)
            var lDiag = new V.Point64(long.MaxValue, long.MaxValue);
            var ptW1Ge2 = new V.Point64(long.MinValue + 3, long.MinValue);
            V.Int192 acGe2 = V.Int192.CrossDiff(l1, ptW1Ge2, l1, lDiag).Abs();
            Assert.True(acGe2.W2 == 0 && acGe2.W1 >= 2);
            Check(ptW1Ge2, l1, lDiag);

            // Max-magnitude triangle in Point64 range: |cross| = (2^64 - 1)^2 => W2 == 0, W1 == ulong.MaxValue - 1 (>= 2)
            var ptMax = new V.Point64(long.MinValue, long.MaxValue);
            V.Int192 acMax = V.Int192.CrossDiff(l1, ptMax, l1, lDiag).Abs();
            Assert.True(acMax.W2 == 0 && acMax.W1 >= 2);
            Check(ptMax, l1, lDiag);

            // Boundary sweep around sqrt(2) * 2^64 threshold
            for (int d = -20; d <= 20; ++d)
                Check(new V.Point64(1372630000000000000L + d * (1L << 52) + 2, 1372630000000000000L + d * (1L << 52)), l1, l2);
        }

        [Fact]
        public void PlanarRepair_NonConvergenceAtZeroMaxRounds_FailsClosed_AndHighValencePinchUsesArrayPath()
        {
            // Asymmetric self-intersecting bowtie (non-zero area if unsplit) must fail closed when maxRounds == 0 (kills M13)
            V.Path64 bowtie = VPath(0, 0, 20, 20, 20, 0, 0, 10);
            var crossingPaths = new V.Paths64 { bowtie };
            Assert.False(V.ClipperPlanarRepair.RepairPaths(crossingPaths, false, maxRounds: 0));
            Assert.Empty(crossingPaths);

            var crossingTree = new V.PolyTree64();
            crossingTree.AddChild(bowtie);
            Assert.False(V.ClipperPlanarRepair.RepairTree(crossingTree, false, maxRounds: 0));
            Assert.Equal(0, crossingTree.Count);

            // Clean square must also fail closed when snap-rounding loop is given 0 rounds (directly enforces !converged gate, kills M13)
            var zeroRoundPaths = new V.Paths64 { VPath(0, 0, 10, 0, 10, 10, 0, 10) };
            Assert.False(V.ClipperPlanarRepair.RepairPaths(zeroRoundPaths, false, maxRounds: 0));
            Assert.Empty(zeroRoundPaths);

            // 40-wedge radial star meeting at (0, 0) -> 80 outgoing half-edges exercising vo.Count > 64 array path
            const int wedges = 40;
            var perim = new V.Point64[wedges * 2];
            for (int i = 0; i < 20; ++i) {
                perim[i] = new V.Point64(-100 + 10 * i, -100);
                perim[20 + i] = new V.Point64(100, -100 + 10 * i);
                perim[40 + i] = new V.Point64(100 - 10 * i, 100);
                perim[60 + i] = new V.Point64(-100, 100 - 10 * i);
            }
            var star = new V.Paths64(wedges);
            BigInteger expectedStarTwiceArea = 0;
            for (int k = 0; k < wedges; ++k) {
                var tri = new V.Path64 { new V.Point64(0, 0), perim[2 * k], perim[2 * k + 1] };
                expectedStarTwiceArea += BigTwiceArea(tri);
                star.Add(tri);
            }
            Assert.True(V.ClipperPlanarRepair.RepairPaths(star, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(star));
            Assert.Equal(wedges, star.Count);
            BigInteger actualStarTwiceArea = 0;
            for (int i = 0; i < star.Count; ++i)
                actualStarTwiceArea += BigTwiceArea(star[i]);
            Assert.Equal(expectedStarTwiceArea, actualStarTwiceArea);

            // 4,000-collinear-vertex square simplifies cleanly to 4 vertices in < 1 s
            const int perSide = 1000;
            var colSq = new V.Path64(perSide * 4);
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(i, 0));
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(perSide, i));
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(perSide - i, perSide));
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(0, perSide - i));

            var sqPaths = new V.Paths64 { colSq };
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Assert.True(V.ClipperPlanarRepair.RepairPaths(sqPaths, false));
            sw.Stop();
            Assert.True(sw.Elapsed.TotalSeconds < 1.0, $"Expected < 1 s, took {sw.Elapsed.TotalSeconds:F3} s");
            Assert.Single(sqPaths);
            Assert.Equal(4, sqPaths[0].Count);
            Assert.False(V.ClipperPlanarRepair.HasDefect(sqPaths));
            Assert.Equal((BigInteger)2000000, BigTwiceArea(sqPaths[0]));
        }
    }
}
