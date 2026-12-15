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

            // 1b. Orthogonal +-cross where neither ring contains the other's min vertex (uniquely kills M14 EdgesHaveDefect proper crossing)
            var plusCross = new V.Paths64 {
                VPath(0, 4, 10, 4, 10, 6, 0, 6),
                VPath(4, 0, 6, 0, 6, 10, 4, 10)
            };
            Assert.True(V.ClipperPlanarRepair.HasDefect(plusCross));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(plusCross, preserveCollinear: false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(plusCross));
            Assert.Equal((BigInteger)72, plusCross.Aggregate(BigInteger.Zero, (s, p) => s + BigTwiceArea(p)));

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

            // >64-edge touching outer+hole vertex bijection witness (68 half-edges at (0,0); kills M17 usedArr fallback):
            // Wedges 30 and 31 occupy foundPos 64 and 66, colliding modulo 64 with outer/hole if usedMask is reused.
            var starWithHole = new V.Paths64(34);
            starWithHole.Add(VPath(0, 0, 100, 10, 100, 100, -100, 100, -100, 10));
            starWithHole.Add(VPath(0, 0, -20, 60, 20, 60));
            for (int k = 0; k < 32; ++k)
                starWithHole.Add(VPath(0, 0, -160 + 10 * k, -100, -154 + 10 * k, -100));
            BigInteger expectedStarWithHoleTwice = 0;
            for (int i = 0; i < starWithHole.Count; ++i) expectedStarWithHoleTwice += BigTwiceArea(starWithHole[i]);
            Assert.True(V.ClipperPlanarRepair.RepairPaths(starWithHole, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(starWithHole));
            Assert.Equal(34, starWithHole.Count);
            BigInteger actualStarWithHoleTwice = 0;
            for (int i = 0; i < starWithHole.Count; ++i) actualStarWithHoleTwice += BigTwiceArea(starWithHole[i]);
            Assert.Equal(expectedStarWithHoleTwice, actualStarWithHoleTwice);

            // 4,000-collinear-vertex square simplifies cleanly to 4 vertices via linear stack pass
            const int perSide = 1000;
            var colSq = new V.Path64(perSide * 4);
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(i, 0));
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(perSide, i));
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(perSide - i, perSide));
            for (int i = 0; i < perSide; ++i) colSq.Add(new V.Point64(0, perSide - i));

            var sqPaths = new V.Paths64 { colSq };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(sqPaths, false));
            Assert.Single(sqPaths);
            Assert.Equal(4, sqPaths[0].Count);
            Assert.False(V.ClipperPlanarRepair.HasDefect(sqPaths));
            Assert.Equal((BigInteger)2000000, BigTwiceArea(sqPaths[0]));
        }

        private static bool BigSegmentMeetsHalfOpenPixel(V.Point64 a, V.Point64 b, V.Point64 h)
        {
            BigInteger dx = (BigInteger)b.X - a.X;
            BigInteger dy = (BigInteger)b.Y - a.Y;
            BigInteger twoC = (((BigInteger)b.X - a.X) * ((BigInteger)h.Y - a.Y)
                             - ((BigInteger)b.Y - a.Y) * ((BigInteger)h.X - a.X)) << 1;
            BigInteger manhattan = BigInteger.Abs(dx) + BigInteger.Abs(dy);
            int cmp = BigInteger.Abs(twoC).CompareTo(manhattan);
            if (cmp < 0) return true;
            if (cmp > 0) return false;
            return twoC == (dx - dy);
        }

        private static bool BigTryGetClampedIntersectPt(V.Point64 seg1a, V.Point64 seg1b, V.Point64 seg2a, V.Point64 seg2b, out V.Point64 ip)
        {
            bool rev1 = seg1b.Y > seg1a.Y || (seg1b.Y == seg1a.Y && seg1b.X < seg1a.X);
            bool rev2 = seg2b.Y > seg2a.Y || (seg2b.Y == seg2a.Y && seg2b.X < seg2a.X);
            V.Point64 ln1a = rev1 ? seg1b : seg1a, ln1b = rev1 ? seg1a : seg1b;
            V.Point64 ln2a = rev2 ? seg2b : seg2a, ln2b = rev2 ? seg2a : seg2b;
            BigInteger dx1 = (BigInteger)ln1b.X - ln1a.X, dy1 = (BigInteger)ln1b.Y - ln1a.Y;
            BigInteger dx2 = (BigInteger)ln2b.X - ln2a.X, dy2 = (BigInteger)ln2b.Y - ln2a.Y;
            BigInteger det = dy1 * dx2 - dy2 * dx1;
            if (det.IsZero) { ip = default(V.Point64); return false; }
            BigInteger numT = ((BigInteger)ln1a.X - ln2a.X) * dy2 - ((BigInteger)ln1a.Y - ln2a.Y) * dx2;
            if (det.Sign < 0) { det = -det; numT = -numT; }
            if (numT <= BigInteger.Zero) ip = ln1a;
            else if (numT >= det) ip = ln1b;
            else ip = new V.Point64(
                (long)((BigInteger)ln1a.X + BigRoundEvenUnclamped(numT * dx1, det)),
                (long)((BigInteger)ln1a.Y + BigRoundEvenUnclamped(numT * dy1, det)));
            return true;
        }

        [Fact]
        public void PlanarRepair_OutsideFaceSweep_SubQuadraticScaling_AndNestedComponents()
        {
            int[] sizes = new[] { 2000, 4000, 8000, 16000 };
            long[] ops = new long[sizes.Length];

            for (int si = 0; si < sizes.Length; ++si)
            {
                int c = sizes[si];
                var paths = new V.Paths64(c + 1);
                // Bowtie left of the island row triggers Phase 3 DCEL extraction across all c+1 components
                paths.Add(VPath(-20, 0, -10, 10, -10, 0, -20, 10));
                for (int i = 0; i < c; ++i)
                {
                    long x0 = i * 10L;
                    paths.Add(VPath(x0, 0, x0 + 4, 0, x0 + 4, 4, x0, 4));
                }
                BigInteger expectedSquaresTwice = (BigInteger)c * 32;

                bool ok = V.ClipperPlanarRepair.RepairPaths(paths, false);

                Assert.True(ok);
                Assert.False(V.ClipperPlanarRepair.HasDefect(paths));
                Assert.True(paths.Count >= c + 1);
                BigInteger totalTwice = BigInteger.Zero;
                for (int i = 0; i < paths.Count; ++i) totalTwice += BigTwiceArea(paths[i]);
                Assert.True(totalTwice > expectedSquaresTwice);

                ops[si] = V.ClipperPlanarRepair.LastOutsideFaceSweepOps;
                Assert.True(ops[si] > 0);
            }

            // Sub-quadratic sweep work pin: O((E + C) log E) => doubling N increases sweep ops by <= 2.6x
            for (int i = 1; i < sizes.Length; ++i)
            {
                Assert.True(ops[i] <= (long)(ops[i - 1] * 2.6),
                    $"Expected sub-quadratic outside-face sweep ops: size {sizes[i - 1]}={ops[i - 1]} -> {sizes[i]}={ops[i]}");
            }

            // Concentric alternating outer(CCW) / hole(CW) layers + inner bowtie (kills M20/M21 nesting winding)
            var nested = new V.Paths64(101);
            BigInteger expectedNestedTwice = 0;
            for (int k = 0; k < 100; ++k)
            {
                long r = 1000L - k * 8L;
                V.Path64 ring = (k & 1) == 0
                    ? VPath(-r, -r, r, -r, r, r, -r, r)
                    : VPath(-r, -r, -r, r, r, r, r, -r);
                expectedNestedTwice += BigTwiceArea(ring);
                nested.Add(ring);
            }
            // Disjoint asymmetric bowtie strictly inside innermost hole (radius 208): positive net area when resolved
            nested.Add(VPath(0, 0, 6, 6, 6, 0, 0, 4));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(nested, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(nested));
            BigInteger actualNestedTwice = 0;
            for (int i = 0; i < nested.Count; ++i) actualNestedTwice += BigTwiceArea(nested[i]);
            Assert.True(actualNestedTwice > expectedNestedTwice);
        }

        [Fact]
        public void HasDefect_ManyHolesInLargeOuter_SubQuadraticScaling()
        {
            // Simultaneous doubling of (outerVerts n, holeCount m): (5k, 1k), (10k, 2k), (20k, 4k)
            int[] outerSizes = new[] { 5000, 10000, 20000 };
            int[] holeCounts = new[] { 1000, 2000, 4000 };
            long[] sweepOps = new long[holeCounts.Length];

            for (int hi = 0; hi < holeCounts.Length; ++hi)
            {
                int outerVerts = outerSizes[hi];
                const double R = 10000000.0;
                var outer = new V.Path64(outerVerts);
                for (int i = 0; i < outerVerts; ++i)
                {
                    double ang = (2.0 * Math.PI * i) / outerVerts;
                    outer.Add(new V.Point64((long)Math.Round(R * Math.Cos(ang)), (long)Math.Round(R * Math.Sin(ang))));
                }

                int m = holeCounts[hi];
                var tree = new V.PolyTree64();
                var outerNode = tree.AddChild(outer);
                int cols = 100;
                for (int k = 0; k < m; ++k)
                {
                    int gx = k % cols;
                    int gy = k / cols;
                    long hx = -4000000L + gx * 80000L;
                    long hy = -4000000L + gy * 80000L;
                    // CW hole
                    outerNode.AddChild(VPath(hx, hy, hx, hy + 1000L, hx + 1000L, hy + 1000L, hx + 1000L, hy));
                }

                bool defect = V.ClipperPlanarRepair.HasDefect(tree);

                Assert.False(defect);
                sweepOps[hi] = V.ClipperPlanarRepair.LastHasDefectSweepOps;
                Assert.True(sweepOps[hi] > 0);
            }

            // O((n + m) log(n + m)) grows ~2.3x per doubling of (n, m), vs 4.0x for O(n * m)
            for (int i = 1; i < holeCounts.Length; ++i)
            {
                Assert.True(sweepOps[i] <= (long)(sweepOps[i - 1] * 2.5),
                    $"Expected sub-quadratic HasDefect sweep ops: ({outerSizes[i - 1]}, {holeCounts[i - 1]})={sweepOps[i - 1]} -> ({outerSizes[i]}, {holeCounts[i]})={sweepOps[i]}");
            }

            // RepairTree / AssignParentRings with 1000 holes + 1 bowtie
            var repairTree = new V.PolyTree64();
            var rOuter = repairTree.AddChild(VPath(-5000000L, -5000000L, 5000000L, -5000000L, 5000000L, 5000000L, -5000000L, 5000000L));
            for (int k = 0; k < 1000; ++k)
            {
                long hx = -4000000L + (k % 50) * 100000L;
                long hy = -4000000L + (k / 50) * 100000L;
                rOuter.AddChild(VPath(hx, hy, hx, hy + 1000L, hx + 1000L, hy + 1000L, hx + 1000L, hy));
            }
            repairTree.AddChild(VPath(6000000L, 0L, 6000020L, 20L, 6000020L, 0L, 6000000L, 20L));
            Assert.True(V.ClipperPlanarRepair.RepairTree(repairTree, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(repairTree));
            Assert.Equal(2, repairTree.Count);
            Assert.Equal(1000, repairTree[0].Count);
        }

        [Fact]
        public void ExactFilters_KillZeroErrorBounds_GetLineIntersectPt_And_SegsIntersect()
        {
            // Witnesses with |coord| < 2^51 where double error bounds == 0 produce wrong results (kills M06 and M28)
            var intersectWitnesses = new[] {
                // errDet = 0: parallel segments (det == 0) misclassified as non-parallel and extrapolated to endpoint
                (new V.Point64(0L, 1125899906853492L), new V.Point64(1125899906920941L, 0L),
                 new V.Point64(-42L, 1125899906853491L), new V.Point64(1125899906920934L, 7L)),
                // errNum = 0: rx*dy2 - ry*dx2 cancellation flips sign / clamps to wrong endpoint
                (new V.Point64(562949953285271L, 562949953535582L), new V.Point64(562949953285271L, 562949953535581L),
                 new V.Point64(0L, 1125899906896159L), new V.Point64(1125899906745546L, 0L)),
                // errT = 0: near-parallel interior intersection t loses digits
                (new V.Point64(0L, 1125899906842249L), new V.Point64(1125899906841976L, 0L),
                 new V.Point64(-117L, 1125899906842362L), new V.Point64(1125899906842019L, -33L)),
                // errX / errY = 0: final offset ox/oy rounds differently if errT/errX/errY dropped
                (new V.Point64(0L, 1125899906842407L), new V.Point64(1125899906841828L, 0L),
                 new V.Point64(-77L, 1125899906842465L), new V.Point64(1125899906841929L, -95L)),
                // errX = 0 alone (errY intact, small dy1 and large dx1): catches solo errX = 0 mutation (M06d)
                (new V.Point64(0L, 0L), new V.Point64(1125899906937714L, -1144L),
                 new V.Point64(-283443333292357L, 288L), new V.Point64(846393286761213L, -860L)),
                // errY = 0 alone (errX intact, small dx1 and large dy1): catches solo errY = 0 mutation (M06e)
                (new V.Point64(0L, 0L), new V.Point64(-1768L, 1125899907700498L),
                 new V.Point64(443L, -282111798171295L), new V.Point64(-1327L, 845061752021543L))
            };

            foreach (var (a, b, c, d) in intersectWitnesses)
            {
                bool expOk = BigTryGetClampedIntersectPt(a, b, c, d, out V.Point64 expPt);
                bool actOk = V.InternalClipper.GetLineIntersectPt(a, b, c, d, out V.Point64 actPt);
                Assert.Equal(expOk, actOk);
                if (expOk) Assert.Equal(expPt, actPt);
            }

            var segsWitnesses = new[] {
                // errCp = 0: parallel disjoint pair falsely flagged intersecting
                (new V.Point64(0L, 0L), new V.Point64(1125899906852064L, 1125899906852527L),
                 new V.Point64(-3L, -5L), new V.Point64(1125899906852062L, 1125899906852525L)),
                // errT = 0: near-collinear touch miss/hit flipped
                (new V.Point64(562949953429476L, 562949953426099L), new V.Point64(562949953429476L, 562949953426100L),
                 new V.Point64(0L, 0L), new V.Point64(1125899906908219L, 1125899906901467L)),
                // errU = 0: u parameter cancellation flips result
                (new V.Point64(0L, 0L), new V.Point64(1125899906852242L, 1125899906889918L),
                 new V.Point64(562949953513565L, 562949953532402L), new V.Point64(562949953513565L, 562949953532403L))
            };

            foreach (var (a, b, c, d) in segsWitnesses)
            {
                Assert.Equal(BigSegsIntersect(a, b, c, d, false), V.InternalClipper.SegsIntersect(a, b, c, d, false));
                Assert.Equal(BigSegsIntersect(a, b, c, d, true), V.InternalClipper.SegsIntersect(a, b, c, d, true));
                // Also verify swapped segment / endpoint order matches BigInteger
                Assert.Equal(BigSegsIntersect(c, d, b, a, false), V.InternalClipper.SegsIntersect(c, d, b, a, false));
                Assert.Equal(BigSegsIntersect(c, d, b, a, true), V.InternalClipper.SegsIntersect(c, d, b, a, true));
            }

            // Horizontal TopX matches master sign (dx = topX > botX ? -Inf : +Inf) and RoundAddMulDivToEven saturates without throwing
            Assert.Equal(long.MinValue, V.InternalClipper.TopX(0, 10, 50, 10, double.NegativeInfinity, 20));
            Assert.Equal(long.MaxValue, V.InternalClipper.TopX(0, 10, 50, 10, double.NegativeInfinity, 5));
            Assert.Equal(long.MaxValue, V.InternalClipper.TopX(50, 10, 0, 10, double.PositiveInfinity, 20));
            Assert.Equal(long.MinValue, V.InternalClipper.TopX(50, 10, 0, 10, double.PositiveInfinity, 5));
            Assert.Equal(long.MaxValue, V.InternalClipper.RoundAddMulDivToEven(0, 10, 0, 5, 0, 7, 7));
            Assert.Equal(long.MinValue, V.InternalClipper.RoundAddMulDivToEven(0, 0, 10, 5, 0, 7, 7));
            Assert.Equal(long.MinValue, V.InternalClipper.RoundAddMulDivToEven(0, 10, 0, 0, 5, 7, 7));
            Assert.Equal(long.MaxValue, V.InternalClipper.RoundAddMulDivToEven(0, 0, 10, 0, 5, 7, 7));
        }

        [Fact]
        public void SegsIntersect_AllEndpointTJunctionBoundaries_MatchBigInteger()
        {
            void CheckAll(V.Point64 a, V.Point64 b, V.Point64 c, V.Point64 d)
            {
                foreach (var (p1, p2) in new[] { (a, b), (b, a) })
                    foreach (var (q1, q2) in new[] { (c, d), (d, c) })
                        foreach (bool inc in new[] { false, true })
                        {
                            Assert.Equal(
                                BigSegsIntersect(p1, p2, q1, q2, inc),
                                V.InternalClipper.SegsIntersect(p1, p2, q1, q2, inc));
                        }
            }

            // Explicit T-junction witness (kills M11: u <= cp instead of u < cp)
            Assert.False(V.InternalClipper.SegsIntersect(new V.Point64(0, 0), new V.Point64(10, 0), new V.Point64(5, 5), new V.Point64(5, 0), false));
            Assert.True(V.InternalClipper.SegsIntersect(new V.Point64(0, 0), new V.Point64(10, 0), new V.Point64(5, 5), new V.Point64(5, 0), true));

            // Test all t/u == 0/cp combinations across flipped orientations and both small & 2^50 scales
            CheckAll(new V.Point64(0, 0), new V.Point64(10, 0), new V.Point64(5, 5), new V.Point64(5, 0));
            CheckAll(new V.Point64(5, 5), new V.Point64(5, 0), new V.Point64(0, 0), new V.Point64(10, 0));
            CheckAll(new V.Point64(0, 0), new V.Point64(10, 0), new V.Point64(0, 5), new V.Point64(0, -5));
            CheckAll(new V.Point64(0, 0), new V.Point64(10, 0), new V.Point64(0, 0), new V.Point64(5, 5));

            long s = 1L << 50;
            CheckAll(new V.Point64(0, 0), new V.Point64(s, 0), new V.Point64(s / 2, s / 2), new V.Point64(s / 2, 0));
            CheckAll(new V.Point64(s / 2, s / 2), new V.Point64(s / 2, 0), new V.Point64(0, 0), new V.Point64(s, 0));
        }

        private static BigInteger BigRoundEvenUnclamped(BigInteger num, BigInteger den)
        {
            int sign = num.Sign * den.Sign;
            BigInteger absNum = BigInteger.Abs(num);
            BigInteger absDen = BigInteger.Abs(den);
            BigInteger quot = BigInteger.DivRem(absNum, absDen, out BigInteger rem);
            int cmp = (rem << 1).CompareTo(absDen);
            if (cmp > 0 || (cmp == 0 && !quot.IsEven))
                quot += 1;
            return sign < 0 ? -quot : quot;
        }

        [Fact]
        public void ExactHelpers_FullInt64Range_MatchBigInteger()
        {
            // 1. Int192 arithmetic & ShiftLeft1 MSB carry (kills M10 ShiftLeft1)
            var shiftInputs = new[] {
                new V.Int192(0UL, 1UL << 63, 0L),
                new V.Int192(ulong.MaxValue, ulong.MaxValue, 0L),
                new V.Int192(123456789UL, (1UL << 63) + 7UL, -1L),
                new V.Int192(0UL, 0UL, 1L),
                new V.Int192(0UL, 1UL << 63, 42L)
            };
            foreach (var v in shiftInputs)
                Assert.Equal(v.ToBigInteger() << 1, v.ShiftLeft1().ToBigInteger());

            // Explicit multi-word carry (c0=1, s1=ulong.MaxValue => w1<s1) & borrow propagation (kills M01/M02)
            Assert.Equal(new V.Int192(0UL, 0UL, 1L), new V.Int192(ulong.MaxValue, ulong.MaxValue, 0L) + new V.Int192(1UL, 0UL, 0L));
            Assert.Equal(new V.Int192(ulong.MaxValue, ulong.MaxValue, 0L), new V.Int192(0UL, 0UL, 1L) - new V.Int192(1UL, 0UL, 0L));

            long[] extremes = new[] {
                long.MinValue, long.MinValue + 1, -(1L << 61), -1L, 0L, 1L, (1L << 61), long.MaxValue - 1, long.MaxValue
            };
            for (int i = 0; i < extremes.Length; ++i)
            {
                for (int j = 0; j < extremes.Length; ++j)
                {
                    long a = extremes[i], b = extremes[j];
                    Assert.Equal((BigInteger)a * b, V.Int192.MulSigned(a, b).ToBigInteger());
                    V.Int192 md = V.Int192.MulDiffSigned(a, extremes[(i + 3) % extremes.Length], b, extremes[(j + 5) % extremes.Length]);
                    BigInteger expMd = ((BigInteger)a - extremes[(i + 3) % extremes.Length]) * ((BigInteger)b - extremes[(j + 5) % extremes.Length]);
                    Assert.Equal(expMd, md.ToBigInteger());
                }
            }

            // 2. RoundAddMulDiv192ToEven second subtract (rem >= denPos) when denPos.W1 != 0 and numPos = denPos - 1 (kills M07)
            var den192 = new V.Int192(0UL, 2UL, 0L);
            var num192 = new V.Int192(ulong.MaxValue, 1UL, 0L); // denPos - 1 (both W1 != 0)
            foreach (long origin in new[] { -100L, 0L, 100L })
            {
                foreach (long endV in new[] { 0L, 1L, 3L, -3L, long.MaxValue / 2, -(long.MaxValue / 2) })
                {
                    long act = V.InternalClipper.RoundAddMulDiv192ToEven(origin, num192, endV, 0L, den192);
                    long exp = (long)((BigInteger)origin + BigRoundEvenUnclamped(num192.ToBigInteger() * endV, den192.ToBigInteger()));
                    Assert.Equal(exp, act);
                }
            }

            // 3. SegmentMeetsHalfOpenPixel high-word carry when dx + dy >= 2^64 + exact half-open corner parity
            var bigA = new V.Point64(-(1L << 62), -(1L << 62));
            var bigB = new V.Point64(1L << 62, (1L << 62) + 100);
            var bigVInside = new V.Point64(-(1L << 62), -(1L << 62) + 1);
            var bigVOutside = new V.Point64(-(1L << 62), -(1L << 62) + 2);
            Assert.True(BigSegmentMeetsHalfOpenPixel(bigA, bigB, bigVInside));
            Assert.True(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(bigA, bigB, bigVInside));
            Assert.False(BigSegmentMeetsHalfOpenPixel(bigA, bigB, bigVOutside));
            Assert.False(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(bigA, bigB, bigVOutside));

            // Half-open corner boundary: (0,1)-(1,0) hits bottom-left corner of (1,1) but misses open top-right of (0,0)
            Assert.True(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(new V.Point64(0, 1), new V.Point64(1, 0), new V.Point64(1, 1)));
            Assert.True(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(new V.Point64(1, 0), new V.Point64(0, 1), new V.Point64(1, 1)));
            Assert.False(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(new V.Point64(0, 1), new V.Point64(1, 0), new V.Point64(0, 0)));
            Assert.False(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(new V.Point64(0, 0), new V.Point64(1, 1), new V.Point64(0, 1)));
            Assert.False(V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(new V.Point64(0, 0), new V.Point64(1, 1), new V.Point64(1, 0)));

            // 4. Full int64-range randomized differential checks for GetLineIntersectPt, SegsIntersect, RoundAddMulDivToEven
            var rng = new Random(19264);
            long NextInt64()
            {
                byte[] b = new byte[8];
                rng.NextBytes(b);
                return BitConverter.ToInt64(b, 0);
            }

            for (int trial = 0; trial < 200; ++trial)
            {
                var p1 = new V.Point64(NextInt64(), NextInt64());
                var p2 = new V.Point64(NextInt64(), NextInt64());
                var p3 = new V.Point64(NextInt64(), NextInt64());
                var p4 = new V.Point64(NextInt64(), NextInt64());
                Assert.Equal(BigSegsIntersect(p1, p2, p3, p4, false), V.InternalClipper.SegsIntersect(p1, p2, p3, p4, false));
                Assert.Equal(BigSegsIntersect(p1, p2, p3, p4, true), V.InternalClipper.SegsIntersect(p1, p2, p3, p4, true));
                Assert.Equal(BigSegmentMeetsHalfOpenPixel(p1, p2, p3), V.ClipperPlanarRepair.SegmentMeetsHalfOpenPixel(p1, p2, p3));

                bool expOk = BigTryGetClampedIntersectPt(p1, p2, p3, p4, out V.Point64 expIp);
                bool actOk = V.InternalClipper.GetLineIntersectPt(p1, p2, p3, p4, out V.Point64 actIp);
                Assert.Equal(expOk, actOk);
                if (expOk) Assert.Equal(expIp, actIp);

                long origin = NextInt64() >> 2;
                long a1 = NextInt64() >> 1, a2 = NextInt64() >> 1;
                long b1 = NextInt64() >> 1, b2 = NextInt64() >> 1;
                long d1 = NextInt64() >> 1, d2 = NextInt64() >> 1;
                if (d1 == d2) d1 ^= 1L;
                BigInteger exactRes = (BigInteger)origin + BigRoundEvenUnclamped(((BigInteger)a1 - a2) * ((BigInteger)b1 - b2), (BigInteger)d1 - d2);
                long expectedSat = exactRes > long.MaxValue ? long.MaxValue : (exactRes < long.MinValue ? long.MinValue : (long)exactRes);
                Assert.Equal(expectedSat, V.InternalClipper.RoundAddMulDivToEven(origin, a1, a2, b1, b2, d1, d2));
            }
        }

        [Fact]
        public void DoSplitOp_AreaThresholds_AndShiftLeft1_AreExact()
        {
            bool prevDisable = V.ClipperPlanarRepair.DisableForTesting;
            V.ClipperPlanarRepair.DisableForTesting = true;
            try
            {
                var clipper = new V.Clipper64();

                // 1. absTwiceArea1 == 3 (< 4) dropped completely; absTwiceArea1 == 4 kept (kills M12 absTwiceArea1 < 4L)
                V.Path64 a3 = VPath(0, 0, -1, 23, -12, -3, -24, 17);
                Assert.Equal((BigInteger)3, BigTwiceArea(a3));
                Assert.Empty(clipper.RunFixSelfIntersectsForTesting(a3));

                V.Path64 a4 = VPath(0, 0, 17, 6, 11, 6, 20, 8);
                Assert.Equal((BigInteger)4, BigTwiceArea(a4));
                Assert.Equal(2, clipper.RunFixSelfIntersectsForTesting(a4).Count);

                // 2. absTwiceArea2 == 1 dropped (1 ring left); absTwiceArea2 == 2 same-sign kept (2 rings, kills M12 absTwiceArea2 > 1L)
                V.Path64 t2_1 = VPath(0, 0, 11, -6, -7, 3, 16, -13);
                Assert.Single(clipper.RunFixSelfIntersectsForTesting(t2_1));

                V.Path64 t2_2 = VPath(0, 0, -17, 9, 16, -8, -19, 11);
                Assert.Equal(2, clipper.RunFixSelfIntersectsForTesting(t2_2).Count);

                // 3. twiceArea1 = +228, exterior opposite-sign twiceArea2 = -172:
                // 2*|-172| = 344 > 228 -> kept (2 rings); without .ShiftLeft1() 172 <= 228 -> dropped (1 ring) (kills M13)
                V.Path64 shiftKeep = VPath(0, 0, 24, -4, -24, -13, 12, -20);
                Assert.Equal((BigInteger)228, BigTwiceArea(shiftKeep));
                Assert.Equal(2, clipper.RunFixSelfIntersectsForTesting(shiftKeep).Count);

                V.Path64 shiftDrop = VPath(0, 0, 8, -13, -6, 6, 4, -11);
                Assert.Equal((BigInteger)12, BigTwiceArea(shiftDrop));
                Assert.Single(clipper.RunFixSelfIntersectsForTesting(shiftDrop));
            }
            finally
            {
                V.ClipperPlanarRepair.DisableForTesting = prevDisable;
            }
        }

        [Fact]
        public void PlanarRepair_UniqueClauseWitnesses_PinchOverlapHierarchyHalfPlaneHotPixel()
        {
            // M18: Spike (with 180-deg tip) + non-foldback high-degree coincident-edge tangent witness (CompareRayAngle == 0):
            // Horizontal edge (0,0)-(1000,0) shared by two opposite CCW triangles plus 7 right-up petals at (1000,0)
            // has no consecutive 180-deg foldbacks, passes HasEdgePairDefect and HasHierarchyOrOverlapDefect,
            // and balances cornerStack under sort tie order when CompareRayAngle == 0 is skipped.
            var m18Spike = new V.Paths64 { VPath(0, 0, 10, 0, 0, 0, 5, 5, 0, 10) };
            Assert.True(V.ClipperPlanarRepair.HasDefect(m18Spike));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(m18Spike, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(m18Spike));
            Assert.Equal((BigInteger)50, BigTwiceArea(m18Spike[0]));

            var m18Tangent = new V.Paths64 {
                VPath(0, 0, 500, -500, 1000, 0),
                VPath(0, 0, 1000, 0, 500, 500)
            };
            for (int k = 1; k <= 7; ++k)
                m18Tangent.Add(VPath(1000, 0, 2000, 100 + k * 10, 2000, 105 + k * 10));
            BigInteger m18TangentTwice = 0;
            for (int i = 0; i < m18Tangent.Count; ++i) m18TangentTwice += BigTwiceArea(m18Tangent[i]);
            Assert.True(V.ClipperPlanarRepair.HasDefect(m18Tangent));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(m18Tangent, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(m18Tangent));
            Assert.Equal(8, m18Tangent.Count);
            BigInteger m18ActualTwice = 0;
            for (int i = 0; i < m18Tangent.Count; ++i) m18ActualTwice += BigTwiceArea(m18Tangent[i]);
            Assert.Equal(m18TangentTwice, m18ActualTwice);

            // M25: Single-ring (m == 1) 3-lobe alternating pinwheel around (0,0) with maxW - minW == 1 and zero edge-pair defects:
            // local winding oscillates 0,+1,0,+1,0,+1,0 so only cornerStack interleaving catches it
            var m25Pinwheel = new V.Paths64 { VPath(0, 0, 10, 0, 5, 9, 0, 0, -5, -9, 5, -9, 0, 0, -5, 9, -10, 0) };
            Assert.True(V.ClipperPlanarRepair.HasDefect(m25Pinwheel));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(m25Pinwheel, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(m25Pinwheel));

            // M19: Two nested CCW rings (CCW-in-CCW overlap without edge crossings) must be flagged as defect
            var m19NestedCcw = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(2, 2, 8, 2, 8, 8, 2, 8)
            };
            Assert.True(V.ClipperPlanarRepair.HasDefect(m19NestedCcw));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(m19NestedCcw, false));
            Assert.Single(m19NestedCcw);
            Assert.Equal((BigInteger)200, BigTwiceArea(m19NestedCcw[0]));

            // M26: PolyTree64 with two outers where CW hole is attached under the wrong outer
            var m26BadTree = new V.PolyTree64();
            var outer0 = m26BadTree.AddChild(VPath(0, 0, 10, 0, 10, 10, 0, 10));
            m26BadTree.AddChild(VPath(20, 0, 30, 0, 30, 10, 20, 10));
            outer0.AddChild(VPath(22, 2, 22, 8, 28, 8, 28, 2)); // geometrically inside outer 1, attached to outer 0!
            Assert.True(V.ClipperPlanarRepair.HasDefect(m26BadTree));

            var goodTree = new V.PolyTree64();
            goodTree.AddChild(VPath(0, 0, 10, 0, 10, 10, 0, 10));
            var outer1 = goodTree.AddChild(VPath(20, 0, 30, 0, 30, 10, 20, 10));
            outer1.AddChild(VPath(22, 2, 22, 8, 28, 8, 28, 2));
            Assert.False(V.ClipperPlanarRepair.HasDefect(goodTree));

            // M24: GetHalfPlane 180-degree check: two valid squares touching at diagonal corner (10,10) with 0 and 180 deg rays
            var m24Touch = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(10, 10, 20, 10, 20, 20, 10, 20)
            };
            Assert.False(V.ClipperPlanarRepair.HasDefect(m24Touch));
            var m24Repair = new V.Paths64(m24Touch) { VPath(100, 0, 110, 10, 110, 0, 100, 10) };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(m24Repair, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(m24Repair));
            BigInteger m24Area = 0;
            for (int i = 0; i < m24Repair.Count; ++i) m24Area += BigTwiceArea(m24Repair[i]);
            Assert.Equal((BigInteger)450, m24Area);

            // M27: Phase 2b open-unit-pixel hot-pixel split pass + pinned round count:
            // Disjoint triangle B has vertex (3,1) strictly inside hypotenuse (10,3)->(0,0) of A (2*|cross|=2 < 13)
            var m27Paths = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 3),
                VPath(3, 1, 4, 3, 2, 3)
            };
            Assert.False(V.ClipperPlanarRepair.HasDefect(m27Paths));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(m27Paths, false));
            Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
            Assert.Equal(2, m27Paths.Count);
            BigInteger m27Twice = BigTwiceArea(m27Paths[0]) + BigTwiceArea(m27Paths[1]);
            Assert.Equal((BigInteger)35, m27Twice);
            bool splitPointPresent = m27Paths[0].Any(p => p.X == 3 && p.Y == 1) && m27Paths[1].Any(p => p.X == 3 && p.Y == 1);
            Assert.True(splitPointPresent);

            // Foldback spike with all vertex counts == 1 still detected by HasDefect
            var foldback = new V.Paths64 { VPath(0, 0, 20, 0, 10, 0, 0, 10) };
            Assert.True(V.ClipperPlanarRepair.HasDefect(foldback));

            // Default Execute has DisableForTesting == false, increments RepairTriggerCount on raw defects, and DisableForTesting == true skips it
            Assert.False(V.ClipperPlanarRepair.DisableForTesting);
            var cOn = new V.Clipper64();
            cOn.AddSubject(VPath(6, 6, -3, 3, -3, 6, 6, -6));
            cOn.AddClip(VPath(-6, 0, 3, 6, 0, -3, -3, 3, 6, 6, 6, -6, 6, 6, 0, -3));
            var outOn = new V.Paths64();
            int trigBefore = V.ClipperPlanarRepair.RepairTriggerCount;
            Assert.True(cOn.Execute(V.ClipType.Xor, V.FillRule.NonZero, outOn));
            Assert.Equal(trigBefore + 1, V.ClipperPlanarRepair.RepairTriggerCount);
            Assert.False(V.ClipperPlanarRepair.HasDefect(outOn));

            var cOff = new V.Clipper64();
            cOff.AddSubject(VPath(6, 6, -3, 3, -3, 6, 6, -6));
            cOff.AddClip(VPath(-6, 0, 3, 6, 0, -3, -3, 3, 6, 6, 6, -6, 6, 6, 0, -3));
            var outOff = new V.Paths64();
            bool prevOff = V.ClipperPlanarRepair.DisableForTesting;
            V.ClipperPlanarRepair.DisableForTesting = true;
            try
            {
                int trigOffBefore = V.ClipperPlanarRepair.RepairTriggerCount;
                Assert.True(cOff.Execute(V.ClipType.Xor, V.FillRule.NonZero, outOff));
                Assert.Equal(trigOffBefore, V.ClipperPlanarRepair.RepairTriggerCount);
                Assert.True(V.ClipperPlanarRepair.HasDefect(outOff));
            }
            finally
            {
                V.ClipperPlanarRepair.DisableForTesting = prevOff;
            }

            // PolyTree64 Execute overload respects DisableForTesting and increments RepairTriggerCount when enabled
            var cOnTree = new V.Clipper64();
            cOnTree.AddSubject(VPath(6, 6, -3, 3, -3, 6, 6, -6));
            cOnTree.AddClip(VPath(-6, 0, 3, 6, 0, -3, -3, 3, 6, 6, 6, -6, 6, 6, 0, -3));
            var treeOn = new V.PolyTree64();
            int trigTreeBefore = V.ClipperPlanarRepair.RepairTriggerCount;
            Assert.True(cOnTree.Execute(V.ClipType.Xor, V.FillRule.NonZero, treeOn));
            Assert.Equal(trigTreeBefore + 1, V.ClipperPlanarRepair.RepairTriggerCount);
            Assert.False(V.ClipperPlanarRepair.HasDefect(treeOn));

            var cOffTree = new V.Clipper64();
            cOffTree.AddSubject(VPath(6, 6, -3, 3, -3, 6, 6, -6));
            cOffTree.AddClip(VPath(-6, 0, 3, 6, 0, -3, -3, 3, 6, 6, 6, -6, 6, 6, 0, -3));
            var treeOff = new V.PolyTree64();
            prevOff = V.ClipperPlanarRepair.DisableForTesting;
            V.ClipperPlanarRepair.DisableForTesting = true;
            try
            {
                int trigTreeOffBefore = V.ClipperPlanarRepair.RepairTriggerCount;
                Assert.True(cOffTree.Execute(V.ClipType.Xor, V.FillRule.NonZero, treeOff));
                Assert.Equal(trigTreeOffBefore, V.ClipperPlanarRepair.RepairTriggerCount);
                Assert.True(V.ClipperPlanarRepair.HasDefect(treeOff));
            }
            finally
            {
                V.ClipperPlanarRepair.DisableForTesting = prevOff;
            }

            // RepairEventLog records exact pre/post/abs/signed grid^2 deltas for both RepairPaths and RepairTree (including W1 > 2^64 path)
            var log = new System.Collections.Generic.List<double>();
            var prevLog = V.ClipperPlanarRepair.RepairEventLog;
            V.ClipperPlanarRepair.RepairEventLog = log;
            try
            {
                var logPaths = new V.Paths64 {
                    VPath(0, 0, 10, 0, 10, 10, 0, 10),
                    VPath(2, 2, 8, 2, 8, 8, 2, 8)
                };
                Assert.True(V.ClipperPlanarRepair.RepairPaths(logPaths, false));
                Assert.Equal(4, log.Count);
                Assert.Equal(136.0, log[0]);
                Assert.Equal(100.0, log[1]);
                Assert.Equal(36.0, log[2]);
                Assert.Equal(-36.0, log[3]);

                long s40 = 1L << 40;
                var logTree = new V.PolyTree64();
                logTree.AddChild(VPath(0, 0, 10 * s40, 0, 10 * s40, 10 * s40, 0, 10 * s40));
                logTree.AddChild(VPath(2 * s40, 2 * s40, 8 * s40, 2 * s40, 8 * s40, 8 * s40, 2 * s40, 8 * s40));
                Assert.True(V.ClipperPlanarRepair.RepairTree(logTree, false));
                Assert.Equal(8, log.Count);
                double s80 = Math.Pow(2.0, 80);
                Assert.Equal(136.0 * s80, log[4]);
                Assert.Equal(100.0 * s80, log[5]);
                Assert.Equal(36.0 * s80, log[6]);
                Assert.Equal(-36.0 * s80, log[7]);
            }
            finally
            {
                V.ClipperPlanarRepair.RepairEventLog = prevLog;
            }

            // LastRepairRounds resets to 0 on early empty/cancelling exits after an earlier multi-round repair
            Assert.True(V.ClipperPlanarRepair.LastRepairRounds == 0 || V.ClipperPlanarRepair.LastRepairRounds >= 0);
            var warmRounds = new V.Paths64 { VPath(0, 0, 10, 0, 10, 3), VPath(3, 1, 4, 3, 2, 3) };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(warmRounds, false));
            Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);

            var cancelling = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(0, 0, 0, 10, 10, 10, 10, 0)
            };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(cancelling, false));
            Assert.Empty(cancelling);
            Assert.Equal(0, V.ClipperPlanarRepair.LastRepairRounds);

            var emptyTree = new V.PolyTree64();
            Assert.True(V.ClipperPlanarRepair.RepairPaths(cancelling, false));
            Assert.Equal(0, V.ClipperPlanarRepair.LastRepairRounds);
            Assert.True(V.ClipperPlanarRepair.RepairTree(emptyTree, false));
            Assert.Equal(0, V.ClipperPlanarRepair.LastRepairRounds);
        }

        [Fact]
        public void HasEdgePairDefect_ParallelDiagonalStrips_SubQuadraticScaling()
        {
            int[] stripCounts = new[] { 1000, 2000, 4000, 8000 };
            long[] edgeOps = new long[stripCounts.Length];
            const long L = 1000000L;

            V.Paths64 BuildDiagonalStrips(int m)
            {
                var strips = new V.Paths64(m);
                for (int k = 0; k < m; ++k)
                {
                    long shift = k * 4L;
                    strips.Add(VPath(
                        shift, 0L,
                        shift + 2L, 0L,
                        L + shift + 2L, L,
                        L + shift, L));
                }
                return strips;
            }

            for (int si = 0; si < stripCounts.Length; ++si)
            {
                V.Paths64 strips = BuildDiagonalStrips(stripCounts[si]);
                Assert.False(V.ClipperPlanarRepair.HasDefect(strips));
                edgeOps[si] = V.ClipperPlanarRepair.LastHasDefectEdgeSweepOps;
                Assert.True(edgeOps[si] > 0);
            }

            // O(E log E) sweep work pin: doubling m grows ops by <= 2.5x (vs ~4.0x in O(E^2))
            for (int i = 1; i < stripCounts.Length; ++i)
            {
                Assert.True(edgeOps[i] <= (long)(edgeOps[i - 1] * 2.5),
                    $"Expected sub-quadratic Shamos-Hoey edge sweep ops: m={stripCounts[i - 1]} ({edgeOps[i - 1]}) -> m={stripCounts[i]} ({edgeOps[i]})");
            }

            // Adding a crossing bar across the strip bundle must trigger HasDefect
            V.Paths64 stripsWithCross = BuildDiagonalStrips(1000);
            stripsWithCross.Add(VPath(L / 2 - 10L, L / 2, L / 2 + 10000L, L / 2, L / 2 + 10000L, L / 2 + 2L, L / 2 - 10L, L / 2 + 2L));
            Assert.True(V.ClipperPlanarRepair.HasDefect(stripsWithCross));

            // Full Clipper64.Execute Union on 1000 parallel strips stays clean and passes repair validation
            var c = new V.Clipper64();
            c.AddSubject(BuildDiagonalStrips(1000));
            var outPaths = new V.Paths64();
            Assert.True(c.Execute(V.ClipType.Union, V.FillRule.NonZero, outPaths));
            Assert.Equal(1000, outPaths.Count);
            Assert.False(V.ClipperPlanarRepair.HasDefect(outPaths));
        }

        private static bool BigHasDefectPaths(V.Paths64 paths)
        {
            if (paths.Count == 0) return false;
            var areas = new BigInteger[paths.Count];
            var edges = new List<(V.Point64 A, V.Point64 B, int Ring, int CornerA, int CornerB)>();
            var vertCount = new Dictionary<(long X, long Y), int>();
            int cStart = 0;
            for (int r = 0; r < paths.Count; ++r)
            {
                V.Path64 p = paths[r];
                if (p.Count < 3) return true;
                BigInteger ta = BigTwiceArea(p);
                if (ta.IsZero) return true;
                areas[r] = ta;
                for (int i = 0; i < p.Count; ++i)
                {
                    V.Point64 a = p[i];
                    V.Point64 b = p[i + 1 < p.Count ? i + 1 : 0];
                    if (a.X == b.X && a.Y == b.Y) return true;
                    V.Point64 prev = p[i == 0 ? p.Count - 1 : i - 1];
                    BigInteger dx1 = (BigInteger)a.X - prev.X, dy1 = (BigInteger)a.Y - prev.Y;
                    BigInteger dx2 = (BigInteger)b.X - a.X, dy2 = (BigInteger)b.Y - a.Y;
                    if (dx1 * dy2 - dy1 * dx2 == BigInteger.Zero && dx1 * dx2 + dy1 * dy2 < BigInteger.Zero)
                        return true;
                    var ka = (a.X, a.Y);
                    vertCount[ka] = vertCount.TryGetValue(ka, out int c) ? c + 1 : 1;
                    edges.Add((a, b, r, cStart + i, cStart + (i + 1 < p.Count ? i + 1 : 0)));
                }
                cStart += p.Count;
            }

            // Shared-vertex pinch / coincident ray check
            var multiRays = new Dictionary<(long X, long Y), List<(V.Point64 O, V.Point64 T, int Half, int Corner)>>();
            foreach (var e in edges)
            {
                if (vertCount[(e.A.X, e.A.Y)] >= 2)
                {
                    if (!multiRays.TryGetValue((e.A.X, e.A.Y), out var list))
                        multiRays[(e.A.X, e.A.Y)] = list = new List<(V.Point64, V.Point64, int, int)>();
                    int h = (e.B.Y > e.A.Y || (e.B.Y == e.A.Y && e.B.X > e.A.X)) ? 0 : 1;
                    list.Add((e.A, e.B, h, e.CornerA));
                }
                if (vertCount[(e.B.X, e.B.Y)] >= 2)
                {
                    if (!multiRays.TryGetValue((e.B.X, e.B.Y), out var list))
                        multiRays[(e.B.X, e.B.Y)] = list = new List<(V.Point64, V.Point64, int, int)>();
                    int h = (e.A.Y > e.B.Y || (e.A.Y == e.B.Y && e.A.X > e.B.X)) ? 0 : 1;
                    list.Add((e.B, e.A, h, e.CornerB));
                }
            }
            int CmpRay((V.Point64 O, V.Point64 T, int Half, int Corner) r1, (V.Point64 O, V.Point64 T, int Half, int Corner) r2)
            {
                if (r1.Half != r2.Half) return r1.Half.CompareTo(r2.Half);
                BigInteger cr = ((BigInteger)r2.T.X - r1.O.X) * ((BigInteger)r1.T.Y - r1.O.Y)
                              - ((BigInteger)r2.T.Y - r1.O.Y) * ((BigInteger)r1.T.X - r1.O.X);
                return cr.Sign;
            }
            foreach (var kv in multiRays)
            {
                var rays = kv.Value;
                rays.Sort(CmpRay);
                for (int i = 0; i < rays.Count; ++i)
                    if (CmpRay(rays[i], rays[(i + 1) % rays.Count]) == 0) return true;
                var stk = new Stack<int>();
                var on = new HashSet<int>();
                foreach (var ry in rays)
                {
                    if (on.Add(ry.Corner)) stk.Push(ry.Corner);
                    else if (stk.Pop() != ry.Corner) return true;
                }
            }

            // Brute-force O(E^2) exact BigInteger pairwise edge check
            static bool InBox(V.Point64 q, V.Point64 a, V.Point64 b) =>
                q.X >= Math.Min(a.X, b.X) && q.X <= Math.Max(a.X, b.X) &&
                q.Y >= Math.Min(a.Y, b.Y) && q.Y <= Math.Max(a.Y, b.Y);
            static int BigCrossSign(V.Point64 a, V.Point64 b, V.Point64 c) =>
                (((BigInteger)b.X - a.X) * ((BigInteger)c.Y - a.Y) - ((BigInteger)b.Y - a.Y) * ((BigInteger)c.X - a.X)).Sign;

            for (int i = 0; i < edges.Count; ++i)
            {
                var e1 = edges[i];
                for (int j = i + 1; j < edges.Count; ++j)
                {
                    var e2 = edges[j];
                    if ((e1.A.X == e2.A.X && e1.A.Y == e2.A.Y) || (e1.A.X == e2.B.X && e1.A.Y == e2.B.Y) ||
                        (e1.B.X == e2.A.X && e1.B.Y == e2.A.Y) || (e1.B.X == e2.B.X && e1.B.Y == e2.B.Y))
                        continue;
                    int s1 = BigCrossSign(e1.A, e1.B, e2.A);
                    int s2 = BigCrossSign(e1.A, e1.B, e2.B);
                    int s3 = BigCrossSign(e2.A, e2.B, e1.A);
                    int s4 = BigCrossSign(e2.A, e2.B, e1.B);
                    if (s1 * s2 < 0 && s3 * s4 < 0) return true;
                    if ((s1 == 0 && InBox(e2.A, e1.A, e1.B)) || (s2 == 0 && InBox(e2.B, e1.A, e1.B)) ||
                        (s3 == 0 && InBox(e1.A, e2.A, e2.B)) || (s4 == 0 && InBox(e1.B, e2.A, e2.B)))
                        return true;
                }
            }

            // Brute-force exact rational outer-winding check at y = minY + 0.5 along leftmost lowest edge
            if (paths.Count == 1) return areas[0].Sign < 0;
            for (int r = 0; r < paths.Count; ++r)
            {
                long minY = paths[r].Min(pt => pt.Y);
                (V.Point64 Lo, V.Point64 Hi) best = default;
                bool hasBest = false;
                V.Path64 pr = paths[r];
                for (int i = 0; i < pr.Count; ++i)
                {
                    V.Point64 a = pr[i], b = pr[(i + 1) % pr.Count];
                    if (a.Y == b.Y) continue;
                    V.Point64 lo = a.Y < b.Y ? a : b;
                    V.Point64 hi = a.Y < b.Y ? b : a;
                    if (lo.Y != minY) continue;
                    if (!hasBest) { best = (lo, hi); hasBest = true; continue; }
                    if (lo.X < best.Lo.X) { best = (lo, hi); continue; }
                    if (lo.X == best.Lo.X)
                    {
                        BigInteger c = ((BigInteger)hi.X - lo.X) * ((BigInteger)best.Hi.Y - best.Lo.Y)
                                     - ((BigInteger)best.Hi.X - best.Lo.X) * ((BigInteger)hi.Y - lo.Y);
                        if (c < 0) best = (lo, hi);
                    }
                }
                if (!hasBest) return true;
                // Sample point on best edge at Y2 = 2 * minY + 1 => x = (numX_r / den_r)
                BigInteger dyR = (BigInteger)best.Hi.Y - best.Lo.Y;
                BigInteger numR = (BigInteger)best.Lo.X * 2 * dyR + ((BigInteger)best.Hi.X - best.Lo.X);
                BigInteger denR = 2 * dyR;
                int wOut = 0;
                foreach (var e in edges)
                {
                    if (e.Ring == r || e.A.Y == e.B.Y) continue;
                    bool down = e.A.Y > e.B.Y;
                    V.Point64 lo = down ? e.B : e.A;
                    V.Point64 hi = down ? e.A : e.B;
                    if (!(lo.Y <= minY && minY < hi.Y)) continue;
                    BigInteger dyE = (BigInteger)hi.Y - lo.Y;
                    BigInteger numE = (BigInteger)lo.X * 2 * dyE + ((BigInteger)hi.X - lo.X) * (2 * (minY - lo.Y) + 1);
                    BigInteger denE = 2 * dyE;
                    if (numE * denR < numR * denE)
                        wOut += down ? 1 : -1;
                }
                int expectedWOut = areas[r].Sign > 0 ? 0 : 1;
                if (wOut != expectedWOut) return true;
            }
            return false;
        }

        [Fact]
        public void HasDefect_ShamosHoey_TouchingTJunctionsHorizontalsDelayedCrossing_AndSingleCwRing()
        {
            // N20 / PR_SingleEntryCw: Single CW ring passed via Paths64 must be reported defective
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(0, 0, 0, 10, 10, 10, 10, 0) }));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(0, 0, 10, 0, 10, 10, 0, 10) }));

            // PR_DepthParity: Multi-child PolyTree64 with empty sibling and single CW ring at depth 0
            var depthParityTree = new V.PolyTree64();
            depthParityTree.AddChild((V.Path64)null);
            depthParityTree.AddChild(VPath(0, 0, 0, 10, 10, 10, 10, 0));
            Assert.True(V.ClipperPlanarRepair.HasDefect(depthParityTree));

            // Zero-length consecutive duplicate-vertex edge witnesses
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(0, 0, 10, 0, 10, 0, 10, 10, 0, 10) }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 0, 10, 10, 0, 10),
                VPath(20, 0, 30, 0, 30, 10, 20, 10)
            }));

            // N07b (X touching-box T-junction): diagonal/triangle tip touches vertical square edge where bounding boxes only touch on X
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(10, 5, 20, 0, 20, 10)
            }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(10, 0, 20, 0, 20, 10, 10, 10),
                VPath(10, 5, 0, 10, 0, 0)
            }));

            // N07b Y-axis + S03 (Shamos-Hoey Step 2b: horizontal edge touched at interior by lower endpoint starting at nextY)
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(5, 10, 10, 20, 0, 20)
            }));

            // N07b Y-axis + S02 (Shamos-Hoey Step 2a: horizontal edge touched at interior by upper endpoint ending at nextY)
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 10, 10, 10, 10, 20, 0, 20),
                VPath(5, 10, 0, 0, 10, 0)
            }));

            // S04 (Shamos-Hoey Step 2c: horizontal segment meets active non-horizontal edge strictly spanning nextY)
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(10, 0, 12, 0, 12, 20, 10, 20),
                VPath(0, 5, 20, 5, 20, 7, 0, 7)
            }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(10, 5, 20, 5, 20, 15)
            }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(10, 0, 20, 0, 20, 10, 10, 10),
                VPath(0, 5, 10, 5, 0, 15)
            }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(5, -5, 15, -5, 5, 5)
            }));

            // Collinear overlapping horizontal edges at Y == 0 still detected reliably
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(5, -10, 15, -10, 15, 0, 5, 0)
            }));

            // S01 (Shamos-Hoey Step 1: crossing between A's right edge and C's left edge revealed only when intervening box B is deleted at Y=2)
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(-10, 0, 0, 0, 10, 10),
                VPath(4, 0, 6, 0, 6, 2, 4, 2),
                VPath(10, 0, 20, 0, 0, 10)
            }));

            // Valid touching/collinear non-defects must stay defect-free
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(10, 10, 20, 10, 20, 20, 10, 20)
            }));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 5, 0, 10, 0, 10, 10, 0, 10)
            }));

            // S05: 180-degree foldbacks at degree-2 (vertCounts == 1) vertices (horizontal, diagonal, vertical, 4-vertex)
            var foldback4 = new V.Paths64 { VPath(4, -3, -4, 3, 0, 0, 2, 3) };
            Assert.True(V.ClipperPlanarRepair.HasDefect(foldback4));
            Assert.True(V.ClipperPlanarRepair.RepairPaths(foldback4, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(foldback4));

            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(0, 0, 20, 0, 10, 0, 30, 0, 0, 10) }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(0, 0, 10, 10, 5, 5, 15, 15, 0, 10) }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(-4, 3, 2, -1, 4, 1, 4, -1, 4, 4) }));

            // O1: Step 3 pred-only self-crossing (single CCW polygon with edge crossing left vertical neighbor)
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 8, 12, 12, 11, 2, 8, 6)
            }));

            // O2: Step 3 succ-only self-crossing (mirrored CCW polygon with edge crossing right vertical neighbor)
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(20, 0, 12, 6, 9, 2, 8, 12, 10, 8, 10, 0)
            }));

            // O3: Shared-Lo slope tie-break ordering ensures crossing inside wedge is not skipped
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(10, 0, 30, 20, 10, 20),
                VPath(11, 4, 12, 9, 9, 8)
            }));

            // O4: Fused insideRp nesting polarity (valid CCW+CW hole, defective CCW+CCW, sibling CCW+CCW)
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 20, 0, 20, 20, 0, 20),
                VPath(2, 2, 2, 8, 8, 8, 8, 2)
            }));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 20, 0, 20, 20, 0, 20),
                VPath(2, 2, 8, 2, 8, 8, 2, 8)
            }));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(20, 0, 30, 0, 30, 10, 20, 10)
            }));
            var o4Tree = new V.PolyTree64();
            var o4Outer = o4Tree.AddChild(VPath(0, 0, 20, 0, 20, 20, 0, 20));
            o4Outer.AddChild(VPath(2, 2, 2, 8, 8, 8, 8, 2));
            o4Tree.AddChild(VPath(30, 0, 36, 0, 36, 6, 30, 6));
            Assert.False(V.ClipperPlanarRepair.HasDefect(o4Tree));
            Assert.True(V.ClipperPlanarRepair.RepairTree(o4Tree, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(o4Tree));

            // 1,000-trial randomized differential oracle on [-6, 6]^2 integer grid (3-8 vertex rings) against O(E^2) BigInteger brute force
            var rng = new Random(277101);
            for (int trial = 0; trial < 1000; ++trial)
            {
                int count = rng.Next(1, 5);
                var paths = new V.Paths64(count);
                for (int r = 0; r < count; ++r)
                {
                    int nVerts = rng.Next(3, 9);
                    var p = new V.Path64(nVerts);
                    for (int vi = 0; vi < nVerts; ++vi)
                        p.Add(new V.Point64(rng.Next(-6, 7), rng.Next(-6, 7)));
                    // Occasionally keep CW or make CCW
                    if (rng.Next(4) != 0 && BigTwiceArea(p) < 0)
                        p.Reverse();
                    paths.Add(p);
                }
                Assert.Equal(BigHasDefectPaths(paths), V.ClipperPlanarRepair.HasDefect(paths));
            }
        }

        [Fact]
        public void HasDefect_ConvexPreFilter_AndFastCrossSign_KillAllMutants()
        {
            // Clean convex hexagon stays valid in both Paths64 and PolyTree64
            var cleanHex = new V.Paths64 { VPath(0, 0, 10, 0, 15, 5, 10, 10, 0, 10, -5, 5) };
            Assert.False(V.ClipperPlanarRepair.HasDefect(cleanHex));
            var cleanTree = new V.PolyTree64();
            cleanTree.AddChild(cleanHex[0]);
            Assert.False(V.ClipperPlanarRepair.HasDefect(cleanTree));

            // PF1a: Positive-area self-crossing 5-gon with upTransitions == 1 and zero foldbacks (caught only by cs < 0)
            var pf1a = new V.Paths64 { VPath(0, 10, 0, 0, 10, 0, 12, 5, -2, 8) };
            Assert.True(BigTwiceArea(pf1a[0]) > 0);
            Assert.True(V.ClipperPlanarRepair.HasDefect(pf1a));

            // PF1b: Positive-area ring with upTransitions == 1 and 180-deg collinear foldback (caught only by dot <= 0)
            var pf1b = new V.Paths64 { VPath(0, 0, 10, 0, 20, 5, 10, 5, 15, 5, 0, 10) };
            Assert.True(BigTwiceArea(pf1b[0]) > 0);
            Assert.True(V.ClipperPlanarRepair.HasDefect(pf1b));

            // PF1c: Double-wound {5/2} integer pentagram (all consecutive cs > 0, TwiceArea > 0, upTransitions == 2)
            var pf1c = new V.Paths64 { VPath(100, 0, -81, 59, 31, -95, 31, 95, -81, -59) };
            Assert.True(BigTwiceArea(pf1c[0]) > 0);
            Assert.True(V.ClipperPlanarRepair.HasDefect(pf1c));
            // Rotated so the second up-transition occurs at the closing wrap-around edge (kills final upTransitions == 1 check)
            var pf1cWrap = new V.Paths64 { VPath(31, -95, 31, 95, -81, -59, 100, 0, -81, 59) };
            Assert.True(BigTwiceArea(pf1cWrap[0]) > 0);
            Assert.True(V.ClipperPlanarRepair.HasDefect(pf1cWrap));

            // PF1d: PolyTree64 with single top-level outer and nested defective child (kills bypassing c0.Count == 0 check)
            var pf1dTree = new V.PolyTree64();
            var pf1dOuter = pf1dTree.AddChild(VPath(0, 0, 20, 0, 20, 20, 0, 20));
            pf1dOuter.AddChild(VPath(2, 2, 8, 2, 8, 8, 2, 8));
            Assert.True(V.ClipperPlanarRepair.HasDefect(pf1dTree));

            // FC01: FastCrossSign SafeCrossCoord & fallback precision boundaries
            // 1) Above 2^53: exact Cross = +2^54+6 while IEEE-754 double rounding flips determinant negative (-2*2^54+8)
            long c54 = 1L << 54;
            var fc01Triangle = VPath(0, 0, c54 + 2, c54 - 2, c54 + 3, c54);
            Assert.Equal(new BigInteger(c54 + 6), BigTwiceArea(fc01Triangle));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { fc01Triangle }));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 {
                fc01Triangle,
                VPath(-20, 0, -10, 0, -15, 10)
            }));

            // 1b) SafeCrossCoord subtraction-overflow guard: dx = c62 - (-c62) overflows Int64 if SafeCrossCoord widens to 2^62,
            // flipping IsEdgeLeftOfPoint polarity in the sweep and hiding an enclosed overlapping CCW polygon
            long c62 = 1L << 62;
            var fc01Overflow = new V.Paths64 {
                VPath(-c62, 0, c62, 10, -c62, 20),
                VPath(-c62 + 10, 6, -c62 + 20, 6, -c62 + 20, 8, -c62 + 10, 8)
            };
            Assert.True(BigHasDefectPaths(fc01Overflow));
            Assert.True(V.ClipperPlanarRepair.HasDefect(fc01Overflow));

            var fc01CleanWithOverflow = new V.Paths64 {
                VPath(-c62, 0, c62, -10, c62, 10),
                VPath(-c62 + 2, 6, -c62 + 12, 6, -c62 + 12, 8, -c62 + 2, 8)
            };
            Assert.False(BigHasDefectPaths(fc01CleanWithOverflow));
            Assert.False(V.ClipperPlanarRepair.HasDefect(fc01CleanWithOverflow));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { VPath(-c62, 0, c62, -1, c62, 1) }));

            // 2) Inside 2^51: det == 0.0 in IEEE-754 double while exact Cross = +1 (must fall back to Int192)
            long m27 = 1L << 27;
            var nearCollinearCcw = VPath(0, 0, m27 + 2, m27 + 3, m27 + 1, m27 + 2);
            Assert.Equal(BigInteger.One, BigTwiceArea(nearCollinearCcw));
            Assert.False(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { nearCollinearCcw }));
            var nearCollinearCw = VPath(0, 0, m27 + 1, m27 + 2, m27 + 2, m27 + 3);
            Assert.Equal(-BigInteger.One, BigTwiceArea(nearCollinearCw));
            Assert.True(V.ClipperPlanarRepair.HasDefect(new V.Paths64 { nearCollinearCw }));

            // Cold-thread EnsureRingCap growth across 16 -> 32 -> 64 during CollectTreeRings
            bool coldValidOk = false;
            bool coldDefectOk = false;
            Exception coldEx = null;
            var coldThread = new System.Threading.Thread(() =>
            {
                try
                {
                    var tree40 = new V.PolyTree64();
                    for (int i = 0; i < 40; ++i)
                    {
                        long x = i * 20L;
                        tree40.AddChild(VPath(x, 0, x + 10, 0, x + 10, 10, x, 10));
                    }
                    coldValidOk = !V.ClipperPlanarRepair.HasDefect(tree40);

                    var tree40Def = new V.PolyTree64();
                    for (int i = 0; i < 39; ++i)
                    {
                        long x = i * 20L;
                        tree40Def.AddChild(VPath(x, 0, x + 10, 0, x + 10, 10, x, 10));
                    }
                    tree40Def.AddChild(VPath(5, 5, 15, 5, 15, 15, 5, 15));
                    coldDefectOk = V.ClipperPlanarRepair.HasDefect(tree40Def);
                }
                catch (Exception ex)
                {
                    coldEx = ex;
                }
            })
            {
                IsBackground = true
            };
            coldThread.Start();
            coldThread.Join();
            Assert.Null(coldEx);
            Assert.True(coldValidOk);
            Assert.True(coldDefectOk);
        }

        private static bool BigHasDefectTree(V.PolyTree64 tree)
        {
            var flat = new V.Paths64();
            var depths = new List<int>();
            var parentRing = new List<int>();

            void Walk(V.PolyPath64 node, int depth, int pIdx)
            {
                for (int i = 0; i < node.Count; ++i)
                {
                    V.PolyPath64 c = node.Child(i);
                    int curIdx = pIdx;
                    if (c.Polygon != null)
                    {
                        curIdx = flat.Count;
                        flat.Add(c.Polygon);
                        depths.Add(depth);
                        parentRing.Add(pIdx);
                    }
                    if (c.Count > 0)
                        Walk(c, c.Polygon != null ? depth + 1 : depth, curIdx);
                }
            }

            Walk(tree, 0, -1);
            if (flat.Count == 0) return false;
            if (BigHasDefectPaths(flat)) return true;

            // Check orientation parity against depth and exact rational container match against parentRing
            var areas = new BigInteger[flat.Count];
            var edges = new List<(V.Point64 A, V.Point64 B, int Ring)>();
            for (int r = 0; r < flat.Count; ++r)
            {
                areas[r] = BigTwiceArea(flat[r]);
                int expectedSign = (depths[r] & 1) == 0 ? 1 : -1;
                if (areas[r].Sign != expectedSign) return true;
                V.Path64 pr = flat[r];
                for (int i = 0; i < pr.Count; ++i)
                    edges.Add((pr[i], pr[(i + 1) % pr.Count], r));
            }
            if (flat.Count == 1) return parentRing[0] != -1;

            for (int r = 0; r < flat.Count; ++r)
            {
                long minY = flat[r].Min(pt => pt.Y);
                (V.Point64 Lo, V.Point64 Hi) best = default;
                bool hasBest = false;
                V.Path64 pr = flat[r];
                for (int i = 0; i < pr.Count; ++i)
                {
                    V.Point64 a = pr[i], b = pr[(i + 1) % pr.Count];
                    if (a.Y == b.Y) continue;
                    V.Point64 lo = a.Y < b.Y ? a : b;
                    V.Point64 hi = a.Y < b.Y ? b : a;
                    if (lo.Y != minY) continue;
                    if (!hasBest) { best = (lo, hi); hasBest = true; continue; }
                    if (lo.X < best.Lo.X) { best = (lo, hi); continue; }
                    if (lo.X == best.Lo.X)
                    {
                        BigInteger cr = ((BigInteger)hi.X - lo.X) * ((BigInteger)best.Hi.Y - best.Lo.Y)
                                      - ((BigInteger)best.Hi.X - best.Lo.X) * ((BigInteger)hi.Y - lo.Y);
                        if (cr < 0) best = (lo, hi);
                    }
                }
                if (!hasBest) return true;

                BigInteger dyR = (BigInteger)best.Hi.Y - best.Lo.Y;
                BigInteger numR = (BigInteger)best.Lo.X * 2 * dyR + ((BigInteger)best.Hi.X - best.Lo.X);
                BigInteger denR = 2 * dyR;
                int container = -1;
                (BigInteger Num, BigInteger Den) closestLeft = default;
                bool hasClosest = false;

                foreach (var e in edges)
                {
                    if (e.Ring == r || e.A.Y == e.B.Y) continue;
                    bool down = e.A.Y > e.B.Y;
                    V.Point64 lo = down ? e.B : e.A;
                    V.Point64 hi = down ? e.A : e.B;
                    if (!(lo.Y <= minY && minY < hi.Y)) continue;
                    BigInteger dyE = (BigInteger)hi.Y - lo.Y;
                    BigInteger numE = (BigInteger)lo.X * 2 * dyE + ((BigInteger)hi.X - lo.X) * (2 * (minY - lo.Y) + 1);
                    BigInteger denE = 2 * dyE;
                    if (numE * denR < numR * denE)
                    {
                        if (!hasClosest || numE * closestLeft.Den > closestLeft.Num * denE)
                        {
                            closestLeft = (numE, denE);
                            hasClosest = true;
                            bool rpCCW = areas[e.Ring].Sign > 0;
                            bool insideRp = down == rpCCW;
                            if (insideRp) container = e.Ring;
                            else
                            {
                                // Defer to transitive parent if closest edge is the right boundary of a sibling:
                                // compute direct winding of each other ring relative to this ray point instead
                                container = -2;
                            }
                        }
                    }
                }
                if (container == -2)
                {
                    // Exact containment check: deepest enclosing ancestor among all rings containing sample point
                    int bestDepth = -1;
                    container = -1;
                    for (int cand = 0; cand < flat.Count; ++cand)
                    {
                        if (cand == r) continue;
                        int w = 0;
                        foreach (var e in edges)
                        {
                            if (e.Ring != cand || e.A.Y == e.B.Y) continue;
                            bool down = e.A.Y > e.B.Y;
                            V.Point64 lo = down ? e.B : e.A;
                            V.Point64 hi = down ? e.A : e.B;
                            if (!(lo.Y <= minY && minY < hi.Y)) continue;
                            BigInteger dyE = (BigInteger)hi.Y - lo.Y;
                            BigInteger numE = (BigInteger)lo.X * 2 * dyE + ((BigInteger)hi.X - lo.X) * (2 * (minY - lo.Y) + 1);
                            BigInteger denE = 2 * dyE;
                            if (numE * denR < numR * denE) w += down ? 1 : -1;
                        }
                        if (w != 0 && depths[cand] > bestDepth)
                        {
                            bestDepth = depths[cand];
                            container = cand;
                        }
                    }
                }
                if (container != parentRing[r]) return true;
            }
            return false;
        }

        [Fact]
        public void HasDefect_MonotoneChainSweep_MatchesBruteForceAndKillsAllMutants()
        {
            // MC1: Sole-advance fast path crossing pred (left neighbor) with heapCount == 4 and no other event at Y = 5
            var mc1 = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 20, 0, 20),
                VPath(20, 0, 30, 0, 30, 20, 15, 20, 5, 10, 15, 5)
            };
            Assert.True(BigHasDefectPaths(mc1));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc1));

            // MC2: Sole-advance fast path crossing succ (right neighbor) with heapCount == 4 and no other event at Y = 5
            var mc2 = new V.Paths64 {
                VPath(20, 0, 30, 0, 30, 20, 20, 20),
                VPath(0, 0, 10, 0, 15, 5, 25, 10, 15, 20, 0, 20)
            };
            Assert.True(BigHasDefectPaths(mc2));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc2));

            // MC3: Upward chain must break at shared vertex (10, 5) so Phase 2c checks horizontal h against Ring C
            var mc3Valid = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 5, 10, 15, 0, 15),
                VPath(10, 5, 20, 5, 20, 20, 11, 20)
            };
            Assert.False(BigHasDefectPaths(mc3Valid));
            Assert.False(V.ClipperPlanarRepair.HasDefect(mc3Valid));
            var mc3Defect = new V.Paths64 {
                mc3Valid[0],
                mc3Valid[1],
                VPath(14, 2, 17, 2, 17, 10, 14, 10)
            };
            Assert.True(BigHasDefectPaths(mc3Defect));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc3Defect));

            // MC3b: Downward chain must break at shared vertex (10, 5) so Phase 2c checks horizontal h against Hole C
            var mc3bValid = new V.Paths64 {
                VPath(-100, -100, 100, -100, 100, 100, -100, 100),
                VPath(0, 0, 0, 15, 10, 15, 10, 5, 10, 0),
                VPath(10, 5, 11, 20, 20, 20, 20, 5)
            };
            Assert.False(BigHasDefectPaths(mc3bValid));
            Assert.False(V.ClipperPlanarRepair.HasDefect(mc3bValid));
            var mc3bDefect = new V.Paths64 {
                mc3bValid[0],
                mc3bValid[1],
                mc3bValid[2],
                VPath(14, 2, 14, 10, 17, 10, 17, 2)
            };
            Assert.True(BigHasDefectPaths(mc3bDefect));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc3bDefect));

            // MC4: AvlDeleteWithNeighbors must relink pred.Next <-> succ.Prev so later advancing chains test newly adjacent neighbors
            var mc4FwdClean = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 20, 25, 30, 25, 40, 0, 40),
                VPath(14, 0, 18, 0, 18, 10, 14, 10)
            };
            Assert.False(BigHasDefectPaths(mc4FwdClean));
            Assert.False(V.ClipperPlanarRepair.HasDefect(mc4FwdClean));
            var mc4FwdCross = new V.Paths64 {
                mc4FwdClean[0],
                mc4FwdClean[1],
                VPath(20, 0, 21, 0, 21, 35, 20, 35)
            };
            Assert.True(BigHasDefectPaths(mc4FwdCross));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc4FwdCross));

            var mc4RevClean = new V.Paths64 {
                VPath(20, 0, 30, 0, 30, 40, 5, 40, 5, 30, 20, 20),
                VPath(12, 0, 16, 0, 16, 10, 12, 10)
            };
            Assert.False(BigHasDefectPaths(mc4RevClean));
            Assert.False(V.ClipperPlanarRepair.HasDefect(mc4RevClean));
            var mc4RevCross = new V.Paths64 {
                mc4RevClean[0],
                mc4RevClean[1],
                VPath(9, 0, 10, 0, 10, 35, 9, 35)
            };
            Assert.True(BigHasDefectPaths(mc4RevCross));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc4RevCross));

            // Non-inverting interior T-junction at (20,25) / (10,25) after middle box deletes at Y=10 (kills MC4a/MC4b even without !found fallback)
            var mc4aTJunction = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 20, 20, 25, 10, 30, 10, 40, 0, 40),
                VPath(14, 0, 18, 0, 18, 10, 14, 10),
                VPath(20, 0, 30, 0, 30, 50, 20, 50)
            };
            Assert.True(BigHasDefectPaths(mc4aTJunction));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc4aTJunction));

            var mc4bTJunction = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 50, 0, 50),
                VPath(12, 0, 16, 0, 16, 10, 12, 10),
                VPath(20, 0, 30, 0, 30, 40, 20, 40, 20, 30, 10, 25, 20, 20)
            };
            Assert.True(BigHasDefectPaths(mc4bTJunction));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc4bTJunction));

            // MC5: Two chains advancing simultaneously (advBuf, skips fast path) touching right/left wall at interior vertex without AVL inversion
            var mc5Fwd = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 5, 20, 8, 10, 12, 0, 12),
                VPath(20, 0, 30, 0, 30, 5, 32, 8, 30, 12, 20, 12)
            };
            Assert.True(BigHasDefectPaths(mc5Fwd));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc5Fwd));
            var mc5Rev = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 12, 0, 12, -2, 8, -2, 5),
                VPath(20, 0, 30, 0, 30, 12, 20, 12, 10, 8, 20, 5)
            };
            Assert.True(BigHasDefectPaths(mc5Rev));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc5Rev));

            // MC6: Heap children guard heapHiY[1] > topY && heapHiY[2] > topY with heapCount >= 3 (simultaneous Y = 5 advance and end)
            var mc6Valid = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 5, 10, 20, 0, 20),
                VPath(14, 0, 16, 0, 16, 10, 14, 10),
                VPath(28, 0, 30, 0, 30, 5, 28, 5)
            };
            Assert.False(BigHasDefectPaths(mc6Valid));
            Assert.False(V.ClipperPlanarRepair.HasDefect(mc6Valid));
            var mc6Defect = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 5, 25, 20, 25, 25, 0, 25),
                VPath(14, 0, 16, 0, 16, 10, 14, 10),
                VPath(18, 0, 20, 0, 20, 5, 18, 5)
            };
            Assert.True(BigHasDefectPaths(mc6Defect));
            Assert.True(V.ClipperPlanarRepair.HasDefect(mc6Defect));

            // Exhaustive 5,500-trial differential suite (multi-vertex monotone chains, holes, shared vertices, PolyTree64)
            var rng = new Random(20261214);
            V.Path64 MakeWavyStrip(long x0, long x1, long y0, long stepY, int k, Random r, bool perturbRight)
            {
                var pts = new V.Path64();
                pts.Add(new V.Point64(x0, y0));
                pts.Add(new V.Point64(x1, y0));
                for (int i = 1; i < k; ++i)
                {
                    long y = y0 + i * stepY;
                    long dx = r.Next(-2, 3);
                    long px = x1 + dx + (perturbRight && i == k / 2 ? r.Next(-3, 4) : 0);
                    pts.Add(new V.Point64(px, y));
                }
                long yTop = y0 + k * stepY;
                pts.Add(new V.Point64(x1, yTop));
                pts.Add(new V.Point64(x0, yTop));
                for (int i = k - 1; i >= 1; --i)
                {
                    long y = y0 + i * stepY;
                    pts.Add(new V.Point64(x0 + r.Next(-2, 3), y));
                }
                return pts;
            }

            // 3,500 Paths64 trials with multi-edge monotone chains + shared/collinear/defective perturbations
            for (int t = 0; t < 3500; ++t)
            {
                var paths = new V.Paths64();
                int kind = t % 4;
                if (kind == 0)
                {
                    // Single non-convex wavy ring with 10..24 vertices, occasionally CW or locally perturbed
                    V.Path64 p = MakeWavyStrip(0, 12, 0, 3, rng.Next(4, 11), rng, perturbRight: (rng.Next(2) == 0));
                    if (rng.Next(4) == 0)
                    {
                        int idx = rng.Next(p.Count);
                        p[idx] = new V.Point64(p[idx].X + rng.Next(-6, 7), p[idx].Y + rng.Next(-6, 7));
                    }
                    if (rng.Next(5) == 0) p.Reverse();
                    paths.Add(p);
                }
                else if (kind == 1)
                {
                    // 2-4 side-by-side wavy chains that either clear or touch/cross
                    int nRings = rng.Next(2, 5);
                    for (int ri = 0; ri < nRings; ++ri)
                    {
                        long baseX = ri * 10L;
                        V.Path64 p = MakeWavyStrip(baseX, baseX + 6, rng.Next(0, 4), rng.Next(2, 5), rng.Next(3, 8), rng, perturbRight: (rng.Next(3) == 0));
                        if (rng.Next(4) == 0 && ri > 0)
                            p = VPath(baseX - 5, rng.Next(0, 8), baseX + 4, rng.Next(0, 8), baseX + 4, rng.Next(9, 18), baseX - 5, rng.Next(9, 18));
                        if (rng.Next(6) == 0) p.Reverse();
                        paths.Add(p);
                    }
                }
                else if (kind == 2)
                {
                    // Outer wavy ring + 1-2 CW holes + optional island/shared vertex
                    paths.Add(MakeWavyStrip(-10, 40, -10, 5, rng.Next(4, 9), rng, perturbRight: false));
                    int nHoles = rng.Next(1, 3);
                    for (int h = 0; h < nHoles; ++h)
                    {
                        long hx = 2 + h * 15L;
                        V.Path64 hole = MakeWavyStrip(hx, hx + 9, 2 + rng.Next(0, 4), 4, rng.Next(3, 7), rng, perturbRight: (rng.Next(3) == 0));
                        if (rng.Next(6) != 0) hole.Reverse(); // usually CW, sometimes defective CCW
                        paths.Add(hole);
                    }
                }
                else
                {
                    // Small integer lattice polygon soup to stress shared vertices and horizontal merges
                    int count = rng.Next(1, 4);
                    for (int r = 0; r < count; ++r)
                    {
                        int nv = rng.Next(3, 8);
                        var p = new V.Path64(nv);
                        for (int vi = 0; vi < nv; ++vi)
                            p.Add(new V.Point64(rng.Next(-5, 6), rng.Next(-5, 6)));
                        if (rng.Next(4) != 0 && BigTwiceArea(p) < 0)
                            p.Reverse();
                        paths.Add(p);
                    }
                }
                Assert.Equal(BigHasDefectPaths(paths), V.ClipperPlanarRepair.HasDefect(paths));
            }

            // 2,000 PolyTree64 trials (valid nested trees, wrong depth/orientation, crossed/misparented children)
            for (int t = 0; t < 2000; ++t)
            {
                var tree = new V.PolyTree64();
                V.Path64 outerPath = MakeWavyStrip(0, 50, 0, 5, rng.Next(4, 9), rng, perturbRight: false);
                if (rng.Next(10) == 0) outerPath.Reverse();
                V.PolyPath64 outer = (V.PolyPath64)tree.AddChild(outerPath);

                V.Path64 holePath = MakeWavyStrip(8, 42, 6, 4, rng.Next(3, 7), rng, perturbRight: (rng.Next(5) == 0));
                if (rng.Next(10) != 0) holePath.Reverse(); // CW hole
                V.PolyPath64 holeParent = rng.Next(8) == 0 ? tree : outer; // occasionally wrong parent
                V.PolyPath64 hole = (V.PolyPath64)holeParent.AddChild(holePath);

                if (rng.Next(2) == 0)
                {
                    V.Path64 island = MakeWavyStrip(16, 32, 10, 3, rng.Next(2, 5), rng, perturbRight: false);
                    if (rng.Next(6) == 0) island.Reverse();
                    hole.AddChild(island);
                }
                if (rng.Next(3) == 0)
                {
                    long sx = rng.Next(2) == 0 ? 55 : 45; // clean sibling or overlapping box
                    tree.AddChild(VPath(sx, 0, sx + 12, 0, sx + 12, 12, sx, 12));
                }

                Assert.Equal(BigHasDefectTree(tree), V.ClipperPlanarRepair.HasDefect(tree));
            }
        }

        [Fact]
        public void RepairPaths_Phase2aAnd2b_DiagonalStripsWithLocalDefect_SubQuadraticWorkCount()
        {
            int[] stripCounts = new[] { 1000, 2000, 4000, 8000 };
            long[] phase2aOps = new long[stripCounts.Length];
            long[] phase2bOps = new long[stripCounts.Length];
            long[] xor2aOps = new long[stripCounts.Length];
            long[] xor2bOps = new long[stripCounts.Length];
            const long L = 10_000_000L;

            V.Paths64 BuildDiagonalStrips1e7(int m)
            {
                var strips = new V.Paths64(m);
                for (int k = 0; k < m; ++k)
                {
                    long shift = k * 4L;
                    strips.Add(VPath(
                        shift, 0L,
                        shift + 2L, 0L,
                        L + shift + 2L, L,
                        L + shift, L));
                }
                return strips;
            }

            for (int si = 0; si < stripCounts.Length; ++si)
            {
                int m = stripCounts[si];
                // Case A: RepairPaths directly on m parallel diagonal strips + 1 local bowtie (1 CCW triangle kept + m strips)
                var paths = BuildDiagonalStrips1e7(m);
                paths.Add(VPath(-100, 0, -90, 10, -90, 0, -100, 10));
                int edgeCount = paths.Sum(p => p.Count);

                Assert.True(V.ClipperPlanarRepair.RepairPaths(paths, false));
                Assert.False(V.ClipperPlanarRepair.HasDefect(paths));
                Assert.Equal(m + 1, paths.Count);

                long ops2a = V.ClipperPlanarRepair.LastRepairPhase2aOps;
                long ops2b = V.ClipperPlanarRepair.LastRepairPhase2bOps;
                Assert.True(ops2a > 0 && ops2b > 0);
                Assert.True(ops2a / (double)edgeCount <= 80.0, $"Phase2a work per edge exceeded bound at m={m}: {ops2a}/{edgeCount}");
                Assert.True(ops2b / (double)edgeCount <= 80.0, $"Phase2b work per edge exceeded bound at m={m}: {ops2b}/{edgeCount}");
                phase2aOps[si] = ops2a;
                phase2bOps[si] = ops2b;

                // Case B: Clipper64 Xor on m parallel diagonal strips + raw-output Xor defect witness
                var c = new V.Clipper64();
                c.AddSubject(BuildDiagonalStrips1e7(m));
                c.AddSubject(VPath(-994, 6, -1003, 3, -1003, 6, -994, -6));
                c.AddClip(VPath(-1006, 0, -997, 6, -1000, -3, -1003, 3, -994, 6, -994, -6, -994, 6, -1000, -3));
                var outXor = new V.Paths64();
                int trigBefore = V.ClipperPlanarRepair.RepairTriggerCount;
                Assert.True(c.Execute(V.ClipType.Xor, V.FillRule.NonZero, outXor));
                Assert.Equal(trigBefore + 1, V.ClipperPlanarRepair.RepairTriggerCount);
                Assert.False(V.ClipperPlanarRepair.HasDefect(outXor));
                Assert.True(outXor.Count > m);

                long x2a = V.ClipperPlanarRepair.LastRepairPhase2aOps;
                long x2b = V.ClipperPlanarRepair.LastRepairPhase2bOps;
                int outEdges = outXor.Sum(p => p.Count);
                Assert.True(x2a > 0 && x2b > 0);
                Assert.True(x2a / (double)outEdges <= 80.0, $"Xor Phase2a work per edge exceeded bound at m={m}: {x2a}/{outEdges}");
                Assert.True(x2b / (double)outEdges <= 80.0, $"Xor Phase2b work per edge exceeded bound at m={m}: {x2b}/{outEdges}");
                xor2aOps[si] = x2a;
                xor2bOps[si] = x2b;
            }

            // O((E + H) log E) growth pin: doubling m grows work by <= 2.6x
            for (int i = 1; i < stripCounts.Length; ++i)
            {
                Assert.True(phase2aOps[i] <= (long)(phase2aOps[i - 1] * 2.6),
                    $"Phase2a growth exceeded 2.6x from m={stripCounts[i - 1]} ({phase2aOps[i - 1]}) to m={stripCounts[i]} ({phase2aOps[i]})");
                Assert.True(phase2bOps[i] <= (long)(phase2bOps[i - 1] * 2.6),
                    $"Phase2b growth exceeded 2.6x from m={stripCounts[i - 1]} ({phase2bOps[i - 1]}) to m={stripCounts[i]} ({phase2bOps[i]})");
                Assert.True(xor2aOps[i] <= (long)(xor2aOps[i - 1] * 2.6),
                    $"Xor Phase2a growth exceeded 2.6x from m={stripCounts[i - 1]} ({xor2aOps[i - 1]}) to m={stripCounts[i]} ({xor2aOps[i]})");
                Assert.True(xor2bOps[i] <= (long)(xor2bOps[i - 1] * 2.6),
                    $"Xor Phase2b growth exceeded 2.6x from m={stripCounts[i - 1]} ({xor2bOps[i - 1]}) to m={stripCounts[i]} ({xor2bOps[i]})");
            }
        }

        [Fact]
        public void RepairPaths_Phase2aAnd2bSweep_MatchesBruteForceReference_OnRandomAndAdversarialArrangements()
        {
            static BigInteger SumSignedTwiceArea(V.Paths64 paths)
            {
                BigInteger sum = BigInteger.Zero;
                foreach (var p in paths) sum += BigTwiceArea(p);
                return sum;
            }

            static V.Paths64 ClonePaths(V.Paths64 src)
            {
                var dst = new V.Paths64(src.Count);
                foreach (var p in src) dst.Add(new V.Path64(p));
                return dst;
            }

            // Exact O(E^2) single-pass Hobby (1999) snap-rounding reference extractor
            static HashSet<(long, long, long, long)> ExtractCanonicalArrangementSegments(V.Paths64 paths)
            {
                static BigInteger CrossBig(V.Point64 a1, V.Point64 a2, V.Point64 b1, V.Point64 b2) =>
                    ((BigInteger)a2.X - a1.X) * ((BigInteger)b2.Y - b1.Y) - ((BigInteger)a2.Y - a1.Y) * ((BigInteger)b2.X - b1.X);
                static bool InClosedBox(V.Point64 q, V.Point64 a, V.Point64 b) =>
                    q.X >= Math.Min(a.X, b.X) && q.X <= Math.Max(a.X, b.X) &&
                    q.Y >= Math.Min(a.Y, b.Y) && q.Y <= Math.Max(a.Y, b.Y);
                static long FloorDivBig(BigInteger num, BigInteger den)
                {
                    // den > 0
                    BigInteger q = BigInteger.DivRem(num, den, out BigInteger r);
                    if (r.Sign < 0) q -= 1;
                    return (long)q;
                }

                var segMap = new Dictionary<((long, long), (long, long)), int>();
                foreach (var p in paths)
                {
                    if (p.Count < 3) continue;
                    for (int i = 0; i < p.Count; ++i)
                    {
                        var a = p[i];
                        var b = p[(i + 1) % p.Count];
                        if (a.X == b.X && a.Y == b.Y) continue;
                        var ka = (a.X, a.Y);
                        var kb = (b.X, b.Y);
                        bool fwd = ka.Item1 < kb.Item1 || (ka.Item1 == kb.Item1 && ka.Item2 < kb.Item2);
                        var key = fwd ? (ka, kb) : (kb, ka);
                        int w = fwd ? 1 : -1;
                        segMap[key] = segMap.TryGetValue(key, out int prev) ? prev + w : w;
                    }
                }

                var segs = new List<(V.Point64 A, V.Point64 B, int W)>();
                foreach (var kv in segMap)
                {
                    if (kv.Value == 0) continue;
                    var lo = new V.Point64(kv.Key.Item1.Item1, kv.Key.Item1.Item2);
                    var hi = new V.Point64(kv.Key.Item2.Item1, kv.Key.Item2.Item2);
                    segs.Add(kv.Value > 0 ? (lo, hi, kv.Value) : (hi, lo, -kv.Value));
                }

                var hotPts = new HashSet<(long, long)>();
                foreach (var s in segs)
                {
                    hotPts.Add((s.A.X, s.A.Y));
                    hotPts.Add((s.B.X, s.B.Y));
                }

                // Brute-force Phase 2a: every proper crossing pair adds its Hobby pixel floor(coord + 1/2)
                for (int i = 0; i < segs.Count; ++i)
                {
                    var e1 = segs[i];
                    for (int j = i + 1; j < segs.Count; ++j)
                    {
                        var e2 = segs[j];
                        if (Math.Max(e1.A.X, e1.B.X) < Math.Min(e2.A.X, e2.B.X) ||
                            Math.Min(e1.A.X, e1.B.X) > Math.Max(e2.A.X, e2.B.X) ||
                            Math.Max(e1.A.Y, e1.B.Y) < Math.Min(e2.A.Y, e2.B.Y) ||
                            Math.Min(e1.A.Y, e1.B.Y) > Math.Max(e2.A.Y, e2.B.Y))
                            continue;
                        int s1 = CrossBig(e1.A, e1.B, e1.A, e2.A).Sign;
                        int s2 = CrossBig(e1.A, e1.B, e1.A, e2.B).Sign;
                        int s3 = CrossBig(e2.A, e2.B, e2.A, e1.A).Sign;
                        int s4 = CrossBig(e2.A, e2.B, e2.A, e1.B).Sign;
                        if (s1 * s2 < 0 && s3 * s4 < 0)
                        {
                            BigInteger den = CrossBig(e1.A, e1.B, e2.A, e2.B);
                            BigInteger num = CrossBig(e1.A, e2.A, e2.A, e2.B);
                            if (den.Sign < 0) { den = -den; num = -num; }
                            BigInteger numX2 = (2 * (BigInteger)e1.A.X + 1) * den + 2 * num * ((BigInteger)e1.B.X - e1.A.X);
                            BigInteger numY2 = (2 * (BigInteger)e1.A.Y + 1) * den + 2 * num * ((BigInteger)e1.B.Y - e1.A.Y);
                            long px = FloorDivBig(numX2, 2 * den);
                            long py = FloorDivBig(numY2, 2 * den);
                            hotPts.Add((px, py));
                        }
                    }
                }

                // Brute-force Phase 2b: route every original segment through every hot pixel whose half-open pixel it meets
                var nextMap = new Dictionary<((long, long), (long, long)), int>();
                for (int i = 0; i < segs.Count; ++i)
                {
                    var s = segs[i];
                    var pts = new List<V.Point64>();
                    foreach (var hp in hotPts)
                    {
                        var v = new V.Point64(hp.Item1, hp.Item2);
                        if (!InClosedBox(v, s.A, s.B) || v == s.A || v == s.B) continue;
                        if (BigSegmentMeetsHalfOpenPixel(s.A, s.B, v))
                            pts.Add(v);
                    }
                    bool xPos = s.B.X >= s.A.X;
                    bool yPos = s.B.Y >= s.A.Y;
                    pts.Sort((p1, p2) =>
                    {
                        ulong dx1 = xPos ? unchecked((ulong)p1.X - (ulong)s.A.X) : unchecked((ulong)s.A.X - (ulong)p1.X);
                        ulong dx2 = xPos ? unchecked((ulong)p2.X - (ulong)s.A.X) : unchecked((ulong)s.A.X - (ulong)p2.X);
                        int c = dx1.CompareTo(dx2);
                        if (c != 0) return c;
                        ulong dy1 = yPos ? unchecked((ulong)p1.Y - (ulong)s.A.Y) : unchecked((ulong)s.A.Y - (ulong)p1.Y);
                        ulong dy2 = yPos ? unchecked((ulong)p2.Y - (ulong)s.A.Y) : unchecked((ulong)s.A.Y - (ulong)p2.Y);
                        return dy1.CompareTo(dy2);
                    });

                    V.Point64 cur = s.A;
                    for (int k = 0; k < pts.Count; ++k)
                    {
                        var pt = pts[k];
                        if (pt == cur || pt == s.B) continue;
                        var k1 = (cur.X, cur.Y);
                        var k2 = (pt.X, pt.Y);
                        bool fwd = k1.Item1 < k2.Item1 || (k1.Item1 == k2.Item1 && k1.Item2 < k2.Item2);
                        var key = fwd ? (k1, k2) : (k2, k1);
                        int w = fwd ? s.W : -s.W;
                        nextMap[key] = nextMap.TryGetValue(key, out int prev) ? prev + w : w;
                        cur = pt;
                    }
                    if (cur != s.B)
                    {
                        var k1 = (cur.X, cur.Y);
                        var k2 = (s.B.X, s.B.Y);
                        bool fwd = k1.Item1 < k2.Item1 || (k1.Item1 == k2.Item1 && k1.Item2 < k2.Item2);
                        var key = fwd ? (k1, k2) : (k2, k1);
                        int w = fwd ? s.W : -s.W;
                        nextMap[key] = nextMap.TryGetValue(key, out int prev) ? prev + w : w;
                    }
                }

                var result = new HashSet<(long, long, long, long)>();
                foreach (var kv in nextMap)
                {
                    if (kv.Value == 0) continue;
                    var lo = kv.Key.Item1;
                    var hi = kv.Key.Item2;
                    result.Add(kv.Value > 0 ? (lo.Item1, lo.Item2, hi.Item1, hi.Item2) : (hi.Item1, hi.Item2, lo.Item1, lo.Item2));
                }
                return result;
            }

            // Exact winding number at half-integer sample point (qx + 0.5, qy + 0.5) = (2*qx+1, 2*qy+1)/2
            static int ExactWindingHalfInt(V.Paths64 paths, long qx, long qy)
            {
                BigInteger px2 = 2 * (BigInteger)qx + 1;
                BigInteger py2 = 2 * (BigInteger)qy + 1;
                int winding = 0;
                foreach (var ring in paths)
                {
                    if (ring.Count < 3) continue;
                    for (int i = 0; i < ring.Count; ++i)
                    {
                        var a = ring[i];
                        var b = ring[(i + 1) % ring.Count];
                        if (a.Y == b.Y) continue;
                        BigInteger ay2 = 2 * (BigInteger)a.Y;
                        BigInteger by2 = 2 * (BigInteger)b.Y;
                        if (ay2 <= py2 && by2 > py2)
                        {
                            BigInteger cr = ((BigInteger)b.X - a.X) * (py2 - ay2) - ((BigInteger)b.Y - a.Y) * (px2 - 2 * (BigInteger)a.X);
                            if (cr.Sign > 0) winding++;
                        }
                        else if (by2 <= py2 && ay2 > py2)
                        {
                            BigInteger cr = ((BigInteger)b.X - a.X) * (py2 - ay2) - ((BigInteger)b.Y - a.Y) * (px2 - 2 * (BigInteger)a.X);
                            if (cr.Sign < 0) winding--;
                        }
                    }
                }
                return winding;
            }

            // True iff (qx + 0.5, qy + 0.5) has L_inf distance > 1 from every edge in paths (guaranteed outside 0.5-unit Hobby corridor)
            static bool IsFarFromAllEdges(V.Paths64 paths, long qx, long qy)
            {
                BigInteger px2 = 2 * (BigInteger)qx + 1;
                BigInteger py2 = 2 * (BigInteger)qy + 1;
                // Test against expanded closed box [min-1, max+1] and corridor |Cross(a,b,a,p)| > |dx| + |dy| (L_inf distance > 1)
                foreach (var ring in paths)
                {
                    if (ring.Count < 3) continue;
                    for (int i = 0; i < ring.Count; ++i)
                    {
                        var a = ring[i];
                        var b = ring[(i + 1) % ring.Count];
                        if (a.X == b.X && a.Y == b.Y) continue;
                        BigInteger minX2 = 2 * (BigInteger)Math.Min(a.X, b.X) - 2;
                        BigInteger maxX2 = 2 * (BigInteger)Math.Max(a.X, b.X) + 2;
                        BigInteger minY2 = 2 * (BigInteger)Math.Min(a.Y, b.Y) - 2;
                        BigInteger maxY2 = 2 * (BigInteger)Math.Max(a.Y, b.Y) + 2;
                        if (px2 < minX2 || px2 > maxX2 || py2 < minY2 || py2 > maxY2) continue;
                        BigInteger dx = (BigInteger)b.X - a.X;
                        BigInteger dy = (BigInteger)b.Y - a.Y;
                        BigInteger cross2 = BigInteger.Abs(dx * (py2 - 2 * (BigInteger)a.Y) - dy * (px2 - 2 * (BigInteger)a.X));
                        if (cross2 <= 2 * (BigInteger.Abs(dx) + BigInteger.Abs(dy)))
                            return false;
                    }
                }
                return true;
            }

            static (int Inside, int Outside) VerifyRegionWindingOracle(V.Paths64 orig, V.Paths64 repaired, Random sampleRng, int numSamples)
            {
                long minX = long.MaxValue, maxX = long.MinValue, minY = long.MaxValue, maxY = long.MinValue;
                foreach (var p in orig)
                    foreach (var pt in p)
                    {
                        if (pt.X < minX) minX = pt.X;
                        if (pt.X > maxX) maxX = pt.X;
                        if (pt.Y < minY) minY = pt.Y;
                        if (pt.Y > maxY) maxY = pt.Y;
                    }
                if (minX > maxX) return (0, 0);
                BigInteger spanX = (BigInteger)maxX - minX + 4;
                BigInteger spanY = (BigInteger)maxY - minY + 4;
                if (spanX > int.MaxValue || spanY > int.MaxValue) return (0, 0);
                int sx = (int)spanX;
                int sy = (int)spanY;
                int insideCount = 0, outsideCount = 0;
                for (int s = 0; s < numSamples; ++s)
                {
                    long qx = minX - 2 + sampleRng.Next(sx);
                    long qy = minY - 2 + sampleRng.Next(sy);
                    if (!IsFarFromAllEdges(orig, qx, qy)) continue;
                    bool expInside = ExactWindingHalfInt(orig, qx, qy) > 0;
                    bool actInside = ExactWindingHalfInt(repaired, qx, qy) > 0;
                    Assert.Equal(expInside, actInside);
                    if (expInside) insideCount++;
                    else outsideCount++;
                }
                return (insideCount, outsideCount);
            }

            var regionRng = new Random(277109);
            int totalRegionInside = 0, totalRegionOutside = 0;

            void VerifyRepairMatchesBruteForce(V.Paths64 orig, bool expectNonEmpty = false)
            {
                V.Paths64 actual = ClonePaths(orig);
                bool ok = V.ClipperPlanarRepair.RepairPaths(actual, true);
                Assert.True(ok);
                Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
                Assert.False(V.ClipperPlanarRepair.HasDefect(actual));
                if (expectNonEmpty)
                    Assert.NotEmpty(actual);
                foreach (var ring in actual)
                {
                    Assert.True(ring.Count >= 3);
                    Assert.NotEqual(BigInteger.Zero, BigTwiceArea(ring));
                }

                HashSet<(long, long, long, long)> refSegs = ExtractCanonicalArrangementSegments(orig);
                var refEdgeUndir = new HashSet<(long, long, long, long)>();
                foreach (var rs in refSegs)
                {
                    bool fwd = rs.Item1 < rs.Item3 || (rs.Item1 == rs.Item3 && rs.Item2 < rs.Item4);
                    refEdgeUndir.Add(fwd ? (rs.Item1, rs.Item2, rs.Item3, rs.Item4) : (rs.Item3, rs.Item4, rs.Item1, rs.Item2));
                }
                foreach (var ring in actual)
                {
                    for (int vi = 0; vi < ring.Count; ++vi)
                    {
                        var a = ring[vi];
                        var b = ring[(vi + 1) % ring.Count];
                        bool fwd = a.X < b.X || (a.X == b.X && a.Y < b.Y);
                        var ek = fwd ? (a.X, a.Y, b.X, b.Y) : (b.X, b.Y, a.X, a.Y);
                        Assert.True(refEdgeUndir.Contains(ek),
                            $"Repaired edge ({a.X},{a.Y})->({b.X},{b.Y}) missing from brute-force arrangement");
                    }
                }
                Assert.True(actual.Count == 0 || SumSignedTwiceArea(actual) > BigInteger.Zero);
                var (ins, outs) = VerifyRegionWindingOracle(orig, actual, regionRng, 64);
                totalRegionInside += ins;
                totalRegionOutside += outs;
            }

            // Adversarial 1: Single diagonal crossing 25 parallel segments
            var diagCross25 = new V.Paths64();
            for (int k = 0; k < 25; ++k)
                diagCross25.Add(VPath(k * 10, 0, k * 10 + 4, 0, k * 10 + 4, 100, k * 10, 100));
            diagCross25.Add(VPath(-20, 10, 300, 90, 300, 96, -20, 16));
            VerifyRepairMatchesBruteForce(diagCross25, expectNonEmpty: true);

            // Adversarial 2: Delayed crossing behind an intervening segment in RepairPaths
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(-10, 0, 0, 0, 10, 10),
                VPath(4, 0, 6, 0, 6, 2, 4, 2),
                VPath(10, 0, 20, 0, 0, 10)
            }, expectNonEmpty: true);

            // Adversarial 3: 3+ segments crossing at a single point (both rational and integer Y)
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 10, 0, 10),
                VPath(0, 10, 10, 0, 5, -5),
                VPath(0, 2, 10, 8, 5, 12)
            }, expectNonEmpty: true);
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(0, 0, 11, 0, 11, 11, 0, 11),
                VPath(1, 0, 10, 11, 0, 11),
                VPath(10, 0, 1, 11, 0, 0)
            }, expectNonEmpty: true);

            // Adversarial 4: Shared-vertex collinear rays + horizontal crossing spanning diagonals
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(0, 0, 20, 0, 20, 10, 0, 10),
                VPath(0, 0, 10, 0, 10, 6, 0, 6),
                VPath(-5, 5, 25, 5, 10, 15)
            }, expectNonEmpty: true);

            // Adversarial 5: Steep (dy > dx) and shallow (dx > dy) half-open pixel routing + 45-deg bottom-left corner
            var steepHp = new V.Paths64 {
                VPath(0, 0, 0, 10, 3, 10),
                VPath(1, 3, 3, 2, 3, 4)
            };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(steepHp, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(steepHp));
            Assert.NotEmpty(steepHp);
            Assert.Contains(new V.Point64(1, 3), steepHp.SelectMany(r => r));

            var shallowHp = new V.Paths64 {
                VPath(0, 0, 10, 0, 10, 3),
                VPath(3, 1, 4, 3, 2, 3)
            };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(shallowHp, false));
            Assert.False(V.ClipperPlanarRepair.HasDefect(shallowHp));
            Assert.NotEmpty(shallowHp);
            Assert.Contains(new V.Point64(3, 1), shallowHp.SelectMany(r => r));

            // 45-degree NW diagonal (1,0)->(0,1) hitting bottom-left corner of hot pixel (1,1) on Hi.Y
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(1, 0, 4, 0, 4, 4, 0, 4, 0, 1),
                VPath(1, 1, 3, 1, 3, 3, 1, 3)
            }, expectNonEmpty: true);

            // Interior-row 45-degree NW diagonal (2,0)->(0,2) with dy >= 2 hitting bottom-left corner of (2,1) at y0 = 1 (x_edge(1) == 1 == qL.X)
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(2, 0, 4, 0, 4, 4, 0, 4, 0, 2),
                VPath(2, 1, 3, 1, 3, 3, 2, 3)
            }, expectNonEmpty: true);

            // Extreme-Int64 horizontal crossing at exact half-integer tie (remX * 2 == den) for both xNeg == false and xNeg == true
            long c62 = 1L << 62;
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(-c62, 0, -c62 + 10L, 0, c62 + 1L, 2),
                VPath(-10L, 1, 10L, 1, 10L, 4, -10L, 4)
            }, expectNonEmpty: true);
            VerifyRepairMatchesBruteForce(new V.Paths64 {
                VPath(c62 + 1L, 0, c62 + 11L, 0, -c62, 2),
                VPath(-10L, 1, 10L, 1, 10L, 4, -10L, 4)
            }, expectNonEmpty: true);

            // Adversarial 6: Non-horizontal BigInteger crossing sweep (W1 != 0 / W2 != 0):
            // 5 non-horizontal CCW triangles crossing at both rational (3/4, 1/4) (3-way bundle), (2, 1/2), (12/7, 4/7), (9/5, 3/5)
            // on FloorY == 0 (ComputeCoordDivMod xNeg == true & false with rB > 0, Int192FromUnsignedBigInt, CompareScalarFrac BigInteger,
            // EdgePassesThroughExactPoint BigInteger) plus exact integer (-1, 2) with xNeg == true & rB == 0, and a 2^60 slanted pair.
            long h = (1L << 40) + 3L;
            var bigFrac = new V.Paths64 {
                VPath(-3 * h, -h, -3 * h + 1000L, -h, 3 * h, h),
                VPath(h + 1L, -h, h + 1001L, -h, -h + 1L, h),
                VPath(2 * h + 3L, -h, 2 * h + 1003L, -h, -2 * h + 3L, h),
                VPath(4 * h + 4L, -h, 4 * h + 1004L, -h, -4 * h + 4L, h),
                VPath(-7 * h - 1L, -h, -7 * h + 999L, -h, 7 * h - 1L, h)
            };
            VerifyRepairMatchesBruteForce(bigFrac, expectNonEmpty: true);

            long c60 = 1L << 60;
            var big60 = new V.Paths64 {
                VPath(-c60, -c60, -c60 + 1000L, -c60, c60, c60),
                VPath(c60 + 1L, -c60, c60 + 1001L, -c60, -c60 + 1L, c60)
            };
            VerifyRepairMatchesBruteForce(big60, expectNonEmpty: true);

            // 320 randomized arrangements across tight [-6, 6] grid and medium [-200, 200] coordinates
            // checked against BOTH brute-force Hobby arrangement edges AND exact region winding oracle away from edges
            var rngSmall = new Random(277102);
            var rngMed = new Random(277103);
            for (int trial = 0; trial < 320; ++trial)
            {
                bool med = trial >= 200;
                Random r = med ? rngMed : rngSmall;
                int lo = med ? -200 : -6;
                int hi = med ? 201 : 7;
                int count = r.Next(1, 5);
                var paths = new V.Paths64(count);
                for (int ri = 0; ri < count; ++ri)
                {
                    int nVerts = r.Next(3, 8);
                    var p = new V.Path64(nVerts);
                    for (int vi = 0; vi < nVerts; ++vi)
                        p.Add(new V.Point64(r.Next(lo, hi), r.Next(lo, hi)));
                    if (r.Next(5) != 0 && BigTwiceArea(p) < 0)
                        p.Reverse();
                    paths.Add(p);
                }

                V.Paths64 preservePaths = ClonePaths(paths);
                Assert.True(V.ClipperPlanarRepair.RepairPaths(preservePaths, true));
                Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
                Assert.False(V.ClipperPlanarRepair.HasDefect(preservePaths));

                // Every repaired edge must match an exact sub-segment predicted by brute-force Hobby snap rounding
                HashSet<(long, long, long, long)> refSegs = ExtractCanonicalArrangementSegments(paths);
                var refEdgeUndir = new HashSet<(long, long, long, long)>();
                foreach (var rs in refSegs)
                {
                    bool fwd = rs.Item1 < rs.Item3 || (rs.Item1 == rs.Item3 && rs.Item2 < rs.Item4);
                    refEdgeUndir.Add(fwd ? (rs.Item1, rs.Item2, rs.Item3, rs.Item4) : (rs.Item3, rs.Item4, rs.Item1, rs.Item2));
                }
                foreach (var ring in preservePaths)
                {
                    for (int vi = 0; vi < ring.Count; ++vi)
                    {
                        var a = ring[vi];
                        var b = ring[(vi + 1) % ring.Count];
                        bool fwd = a.X < b.X || (a.X == b.X && a.Y < b.Y);
                        var ek = fwd ? (a.X, a.Y, b.X, b.Y) : (b.X, b.Y, a.X, a.Y);
                        Assert.True(refEdgeUndir.Contains(ek),
                            $"Trial {trial}: edge ({a.X},{a.Y})->({b.X},{b.Y}) missing from brute-force Hobby arrangement");
                    }
                }

                // Region winding oracle: repaired interior matches input W > 0 at sample points away from edges
                var (ins, outs) = VerifyRegionWindingOracle(paths, preservePaths, regionRng, 32);
                totalRegionInside += ins;
                totalRegionOutside += outs;
            }
            Assert.True(totalRegionInside >= 500, $"Expected >= 500 verified inside region samples, got {totalRegionInside}");
            Assert.True(totalRegionOutside >= 500, $"Expected >= 500 verified outside region samples, got {totalRegionOutside}");
        }

        [Fact]
        public void RepairPaths_SinglePassHobby_PublicWitness_DriftBound_AndMultiBoxFuzz()
        {
            // 1. Public API witness from exact delta review (previously failed closed after 20 rounds):
            //    BooleanPaths(Xor, NonZero) on explicit integer frame and scaled frames 1e-3, 1024
            var subj = new[] {
                Ring(47, 4, 7, 0, 66, 2, 24, 3, 0, 6, 62, 5),
                Ring(96, 6, 22, 2, 60, 5, 10, 3, 46, 0, 60, 3)
            };
            var clip = new[] {
                Ring(47, 5, 70, 0, 98, 6, 24, 2, 48, 5, 47, 5)
            };
            foreach (double scale in new[] { 1.0, 1e-3, 1024.0 })
            {
                var scaledSubj = subj.Select(p => new Polygon2d(p.Vertices.Select(v => v / scale))).ToArray();
                var scaledClip = clip.Select(p => new Polygon2d(p.Vertices.Select(v => v / scale))).ToArray();
                Clipper2Result res = Clipper2Polygons.BooleanPaths(
                    ClipType.Xor, scaledSubj, scaledClip,
                    new Clipper2Options { FillRule = FillRule.NonZero, Frame = new ClipperFrame(Vector2d.Zero, scale) });
                Assert.Equal(Clipper2Status.Success, res.Status);
                Oracle.CheckWellFormed(res);
                Assert.True(res.Polygons.Count > 0);
            }

            // 2. Drift witness (previously took 14 rounds and drifted ~4.6 units, area 830 -> 975):
            //    Single-pass Hobby snap rounding takes 1 round and keeps every vertex within L_inf <= 0.5 of input edges.
            V.Path64 driftRing = VPath(19, 53, 7, 1, 39, 10, 34, 54, 10, 15);
            var driftRepaired = new V.Paths64 { new V.Path64(driftRing) };
            Assert.True(V.ClipperPlanarRepair.RepairPaths(driftRepaired, false));
            Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
            Assert.False(V.ClipperPlanarRepair.HasDefect(driftRepaired));
            Assert.NotEmpty(driftRepaired);
            foreach (var ring in driftRepaired)
            {
                foreach (var pt in ring)
                {
                    bool withinHalf = false;
                    for (int i = 0; i < driftRing.Count; ++i)
                    {
                        var a = driftRing[i];
                        var b = driftRing[(i + 1) % driftRing.Count];
                        if (pt == a || pt == b ||
                            (pt.X >= Math.Min(a.X, b.X) && pt.X <= Math.Max(a.X, b.X) &&
                             pt.Y >= Math.Min(a.Y, b.Y) && pt.Y <= Math.Max(a.Y, b.Y) &&
                             BigSegmentMeetsHalfOpenPixel(a, b, pt)))
                        {
                            withinHalf = true;
                            break;
                        }
                    }
                    Assert.True(withinHalf, $"Vertex ({pt.X},{pt.Y}) drifted outside 0.5-grid-unit Hobby envelope");
                }
            }

            // 3. Multi-box Clipper64.Execute fuzz covering all 5 review boxes (0 fail-closed, 0 HasDefect)
            var boxes = new (long MaxX, long MaxY, int Trials)[] {
                (60L, 60L, 250),
                (100L, 6L, 250),
                (1000L, 30L, 250),
                (1L << 20, 60L, 250),
                (1L << 40, 6L, 250)
            };
            var ops = new[] { V.ClipType.Union, V.ClipType.Intersection, V.ClipType.Difference, V.ClipType.Xor };
            var rules = new[] { V.FillRule.NonZero, V.FillRule.EvenOdd };
            var rng = new Random(7722744);
            long NextRange(long maxExclusive)
            {
                byte[] buf = new byte[8];
                rng.NextBytes(buf);
                ulong u = BitConverter.ToUInt64(buf, 0);
                return (long)(u % (ulong)maxExclusive);
            }

            int totalRepairs = 0;
            for (int bi = 0; bi < boxes.Length; ++bi)
            {
                var (mx, my, trials) = boxes[bi];
                for (int t = 0; t < trials; ++t)
                {
                    var c = new V.Clipper64();
                    int nSubj = rng.Next(1, 3);
                    int nClip = rng.Next(1, 3);
                    for (int s = 0; s < nSubj; ++s)
                    {
                        int nv = rng.Next(4, 8);
                        var p = new V.Path64(nv);
                        for (int k = 0; k < nv; ++k) p.Add(new V.Point64(NextRange(mx + 1), NextRange(my + 1)));
                        c.AddSubject(p);
                    }
                    for (int cl = 0; cl < nClip; ++cl)
                    {
                        int nv = rng.Next(4, 8);
                        var p = new V.Path64(nv);
                        for (int k = 0; k < nv; ++k) p.Add(new V.Point64(NextRange(mx + 1), NextRange(my + 1)));
                        c.AddClip(p);
                    }
                    var sol = new V.Paths64();
                    int beforeTrig = V.ClipperPlanarRepair.RepairTriggerCount;
                    bool ok = c.Execute(ops[t % ops.Length], rules[(t / ops.Length) % rules.Length], sol);
                    Assert.True(ok, $"Box ({mx}x{my}) trial {t} failed closed");
                    Assert.False(V.ClipperPlanarRepair.HasDefect(sol), $"Box ({mx}x{my}) trial {t} left defect");
                    if (V.ClipperPlanarRepair.RepairTriggerCount > beforeTrig)
                    {
                        totalRepairs++;
                        Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
                    }
                }
            }
            Assert.True(totalRepairs > 0, "Fuzz must actually exercise planar repair");
        }

        [Fact]
        public void RepairPaths_CompareScalarFrac_64BitFastPath_KillsO1()
        {
            // Near-horizontal edge E1 spanning Y in [0, 4] with dx = 4 * 2^40 crosses two vertical walls at
            // y = 1.25 and y = 1.75 (same FloorY == 1, den = 16 * 2^40 in [2^32, 2^64) => 64-bit MulUInt64 path
            // with hi1 != hi2). Flipping hi1 < hi2 in CompareScalarFrac (mutant O1) causes TryPushCrossingP2a to
            // reject the second crossing (1.75 <= 1.25 under inverted compare), leaving a residual crossing defect.
            long L = 1L << 40;
            long x2 = L + (L >> 2);         // 1.25 * L -> crosses E1 at y = 1.25 (FloorY = 1, Rem/Den = 1/4)
            long x3 = L + 3L * (L >> 2);    // 1.75 * L -> crosses E1 at y = 1.75 (FloorY = 1, Rem/Den = 3/4)
            var paths = new V.Paths64 {
                VPath(0, 0, 4 * L, 4, 0, 4),
                VPath(x2, 0, x2 + 100, 0, x2 + 100, 4, x2, 4),
                VPath(x3, 0, x3 + 100, 0, x3 + 100, 4, x3, 4)
            };

            Assert.True(V.ClipperPlanarRepair.RepairPaths(paths, false));
            Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
            Assert.False(V.ClipperPlanarRepair.HasDefect(paths));
            Assert.Contains(new V.Point64(x2, 1), paths.SelectMany(r => r));
            Assert.Contains(new V.Point64(x3, 2), paths.SelectMany(r => r));
        }

        [Fact]
        public void RepairPaths_CrossingRichPairs_SubQuadraticKTermScaling()
        {
            // Exercises K = Theta(m) proper crossings in Phase 2a + Phase 2b (each of m strips crosses a paired strip,
            // creating 4*m crossings while strips remain spatially separated across X).
            int[] sizes = new[] { 250, 500, 1000, 2000 };
            long[] p2aOps = new long[sizes.Length];
            long[] p2bOps = new long[sizes.Length];

            for (int si = 0; si < sizes.Length; ++si)
            {
                int m = sizes[si];
                var paths = new V.Paths64(m * 2);
                for (int k = 0; k < m; ++k)
                {
                    long bx = k * 40L;
                    // Two thin crossing boxes per cluster (4 proper crossings per cluster => K = 4*m)
                    paths.Add(VPath(bx, 0, bx + 20, 10, bx + 18, 14, bx - 2, 4));
                    paths.Add(VPath(bx + 18, 0, bx + 20, 4, bx, 14, bx - 2, 10));
                }

                Assert.True(V.ClipperPlanarRepair.RepairPaths(paths, false));
                Assert.Equal(1, V.ClipperPlanarRepair.LastRepairRounds);
                Assert.False(V.ClipperPlanarRepair.HasDefect(paths));
                Assert.Equal(m, paths.Count);

                p2aOps[si] = V.ClipperPlanarRepair.LastRepairPhase2aOps;
                p2bOps[si] = V.ClipperPlanarRepair.LastRepairPhase2bOps;
                Assert.True(p2aOps[si] > 0 && p2bOps[si] > 0);
            }

            // O((E + K) log E) growth with K = Theta(E): doubling m grows ops by <= 2.6x
            for (int i = 1; i < sizes.Length; ++i)
            {
                Assert.True(p2aOps[i] <= (long)(p2aOps[i - 1] * 2.6),
                    $"Crossing-rich Phase2a ops grew >2.6x: m={sizes[i - 1]} ({p2aOps[i - 1]}) -> m={sizes[i]} ({p2aOps[i]})");
                Assert.True(p2bOps[i] <= (long)(p2bOps[i - 1] * 2.6),
                    $"Crossing-rich Phase2b ops grew >2.6x: m={sizes[i - 1]} ({p2bOps[i - 1]}) -> m={sizes[i]} ({p2bOps[i]})");
            }
        }
    }
}
