// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using Xunit;
using static g3.StraightSkeleton2dKernel;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Comprehensive tests for <see cref="StraightSkeleton2d"/>, <see cref="StraightSkeleton2dKernel"/>,
    /// and <see cref="PolygonRoofGenerator"/>: analytical canaries, random polygon families (reflex corners,
    /// holes, parallel edges, regular polygons, nearly simultaneous events), <see cref="Similarity.All2D"/>
    /// invariance, reuse, determinism, work-budget enforcement, and invalid-input refusals.
    /// </summary>
    public class StraightSkeleton2dTests
    {
        // =========================================================================
        // Procedural Polygon Builders (dyadic coordinates where exact values pinned)
        // =========================================================================

        static GeneralPolygon2d MakePoly(params (double x, double y)[] pts)
        {
            var v = new Vector2d[pts.Length];
            for (int i = 0; i < pts.Length; ++i) v[i] = new Vector2d(pts[i].x, pts[i].y);
            return new GeneralPolygon2d(new Polygon2d(v));
        }

        static Polygon2d MakeRing(params (double x, double y)[] pts)
        {
            var v = new Vector2d[pts.Length];
            for (int i = 0; i < pts.Length; ++i) v[i] = new Vector2d(pts[i].x, pts[i].y);
            return new Polygon2d(v);
        }

        static GeneralPolygon2d MakeRegularPolygon(int n, double radius, double phaseRad = 0.0)
        {
            var v = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double a = phaseRad + (2.0 * Math.PI * i) / n;
                v[i] = new Vector2d(radius * Math.Cos(a), radius * Math.Sin(a));
            }
            return new GeneralPolygon2d(new Polygon2d(v));
        }

        static GeneralPolygon2d MakeDyadicOctagon(double s)
        {
            // Exact dyadic octagon (no trig): 8 vertices symmetric around origin
            double a = s;
            double b = s * 0.5;
            return MakePoly(
                (b, -a), (a, -b), (a, b), (b, a),
                (-b, a), (-a, b), (-a, -b), (-b, -a));
        }

        static GeneralPolygon2d MakeLShape()
        {
            return MakePoly((0, 0), (10, 0), (10, 4), (4, 4), (4, 10), (0, 10));
        }

        static GeneralPolygon2d MakeTShape()
        {
            // Equal arm width 4 -> simultaneous triple ridge junction!
            return MakePoly(
                (0, 6), (4, 6), (4, 0), (8, 0), (8, 6), (12, 6),
                (12, 10), (0, 10));
        }

        static GeneralPolygon2d MakeHShapeSimultaneousVertexEvent()
        {
            // Symmetric H-shape / hourglass where two opposite reflex corners collide simultaneously
            return MakePoly(
                (0, 0), (12, 0), (12, 10), (8, 10), (8, 7), (4, 7), (4, 10), (0, 10));
        }

        static GeneralPolygon2d MakeHourglassSimultaneousReflexCollision()
        {
            // Two opposing V-notches meeting head-on at the exact center (0, 0) at t = 2 / sqrt(2)
            return MakePoly(
                (-6, -4), (-2, -4), (0, -2), (2, -4), (6, -4),
                (6, 4), (2, 4), (0, 2), (-2, 4), (-6, 4));
        }

        static GeneralPolygon2d MakeSquareWithShiftedHole()
        {
            var gp = MakePoly((-10, -10), (10, -10), (10, 10), (-10, 10));
            // Shifted right: hits right outer edge at t = 2 before other sides
            gp.AddHole(MakeRing((-4, -4), (-4, 4), (6, 4), (6, -4)));
            return gp;
        }

        static GeneralPolygon2d MakeSquareWithTwoHoles()
        {
            var gp = MakePoly((0, 0), (20, 0), (20, 12), (0, 12));
            gp.AddHole(MakeRing((3, 3), (3, 9), (7, 9), (7, 3)));
            gp.AddHole(MakeRing((12, 4), (12, 8), (17, 8), (17, 4)));
            return gp;
        }

        static GeneralPolygon2d MakeSquareWithConcaveLHole()
        {
            var gp = MakePoly((0, 0), (20, 0), (20, 20), (0, 20));
            // CW L-shaped hole inside the square
            gp.AddHole(MakeRing((4, 4), (4, 16), (9, 16), (9, 9), (16, 9), (16, 4)));
            return gp;
        }

        static GeneralPolygon2d MakeRandomStarPolygon(int seed, int vertexCount)
        {
            var rng = new Random(seed);
            var pts = new Vector2d[vertexCount];
            for (int i = 0; i < vertexCount; ++i) {
                double baseAngle = (2.0 * Math.PI * i) / vertexCount;
                double jitter = (rng.NextDouble() - 0.5) * (0.45 * 2.0 * Math.PI / vertexCount);
                double a = baseAngle + jitter;
                // Alternate outer/inner bands to guarantee many reflex vertices
                double r = (i % 2 == 0)
                    ? (6.0 + 4.0 * rng.NextDouble())
                    : (2.0 + 3.5 * rng.NextDouble());
                // Quantize to exact 1/256 dyadic coordinates so tests are cross-platform deterministic
                double x = Math.Round(r * Math.Cos(a) * 256.0) / 256.0;
                double y = Math.Round(r * Math.Sin(a) * 256.0) / 256.0;
                pts[i] = new Vector2d(x, y);
            }
            return new GeneralPolygon2d(new Polygon2d(pts));
        }

        static GeneralPolygon2d MakeRandomOrthogonalPolygon(int seed, int stepPairs)
        {
            // Staircase / comb-like Manhattan polygon with many parallel edges and reflex corners
            var rng = new Random(seed);
            var pts = new List<Vector2d>();
            double x = 0.0;
            pts.Add(new Vector2d(0.0, 0.0));
            // Bottom serrated profile
            double curY = 0.0;
            for (int i = 0; i < stepPairs; ++i) {
                double w = 2 + rng.Next(1, 5);
                x += w;
                pts.Add(new Vector2d(x, curY));
                double nextY = rng.Next(0, 4);
                if (nextY != curY) {
                    pts.Add(new Vector2d(x, nextY));
                    curY = nextY;
                }
            }
            double maxX = x + 3.0;
            pts.Add(new Vector2d(maxX, curY));
            double topY = 10.0 + rng.Next(0, 4);
            pts.Add(new Vector2d(maxX, topY));
            // Top serrated profile returning to x = 0
            double curTopY = topY;
            double curX = maxX;
            for (int i = 0; i < stepPairs; ++i) {
                double stepW = Math.Max(1.0, Math.Floor(curX / (stepPairs - i + 1)));
                curX -= stepW;
                if (curX <= 1.0) break;
                pts.Add(new Vector2d(curX, curTopY));
                double nextY = 7.0 + rng.Next(0, 5);
                if (nextY != curTopY) {
                    pts.Add(new Vector2d(curX, nextY));
                    curTopY = nextY;
                }
            }
            pts.Add(new Vector2d(0.0, curTopY));
            return new GeneralPolygon2d(new Polygon2d(pts.ToArray()));
        }

        static GeneralPolygon2d TransformPolygon2d(GeneralPolygon2d poly, Similarity s)
        {
            Polygon2d MapRing(Polygon2d r)
            {
                var pts = new Vector2d[r.VertexCount];
                for (int i = 0; i < pts.Length; ++i) pts[i] = s.Apply2d(r[i]);
                return new Polygon2d(pts);
            }
            var gp = new GeneralPolygon2d(MapRing(poly.Outer));
            foreach (Polygon2d h in poly.Holes)
                gp.AddHole(MapRing(h), bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        static void AssertFullAndBevelClean(GeneralPolygon2d poly, double bevelFraction = 0.35, double slope = 1.0, bool checkPow2 = true)
        {
            PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(poly, slope);
            Assert.True(full.Ok, $"FullRoof refused ({full.Status}): {full.FailureReason}");
            Assert.False(full.HasFlatTop);
            StraightSkeletonJudge.Verdict vFull = StraightSkeletonJudge.JudgeRoof(poly, full, PolygonRoofMode.FullRoof, 0.0, slope);
            Assert.True(vFull.Passed, $"FullRoof judge failed: {vFull.Summary()}");

            double bevelW = full.Skeleton.MaxSkeletonTime * bevelFraction;
            if (bevelW > 0.0) {
                PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(poly, bevelW, slope);
                Assert.True(bevel.Ok, $"Bevel refused ({bevel.Status}): {bevel.FailureReason}");
                Assert.True(bevel.HasFlatTop);
                StraightSkeletonJudge.Verdict vBevel = StraightSkeletonJudge.JudgeRoof(poly, bevel, PolygonRoofMode.Bevel, bevelW, slope);
                Assert.True(vBevel.Passed, $"Bevel judge failed: {vBevel.Summary()}");
            }

            if (checkPow2) {
                StraightSkeletonJudge.Verdict vPow2 = StraightSkeletonJudge.JudgeScalePow2BitIdentical(poly, PolygonRoofMode.FullRoof, 0.0, slope);
                Assert.True(vPow2.Passed, $"2^k scale judge failed: {vPow2.Summary()}");
            }
        }

        // =========================================================================
        // 1. Exact Radical Kernel Unit Tests
        // =========================================================================

        [Fact]
        public void Kernel_RadicalSumSign_ExactZeroCancellationAndBesicovitch()
        {
            // sqrt(2) + sqrt(8) - sqrt(18) == 0 exactly!
            var zeroTerms = new[] {
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(2)),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(8)),
                new RadicalTerm(ExactDyadic.Of(-1.0), new BigInteger(18))
            };
            Assert.Equal(ExactSignResult.Zero, RadicalSumSign(zeroTerms, 3, 4096));

            // 3 + sqrt(9) - 6 == 0 exactly (perfect squares folded to q=1)
            var ratZero = new[] {
                new RadicalTerm(ExactDyadic.Of(3.0), BigInteger.One),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(9)),
                new RadicalTerm(ExactDyadic.Of(-6.0), BigInteger.One)
            };
            Assert.Equal(ExactSignResult.Zero, RadicalSumSign(ratZero, 3, 4096));

            // 2-class exact squared comparison: 3*sqrt(2) vs 2*sqrt(5) => 18 < 20 => negative
            var twoClass = new[] {
                new RadicalTerm(ExactDyadic.Of(3.0), new BigInteger(2)),
                new RadicalTerm(ExactDyadic.Of(-2.0), new BigInteger(5))
            };
            Assert.Equal(ExactSignResult.Negative, RadicalSumSign(twoClass, 2, 4096));

            // 6-class Besicovitch guaranteed non-zero sum: sqrt(2) + sqrt(3) + sqrt(5) - sqrt(7) - sqrt(11) + sqrt(13)
            // Approx: 1.4142 + 1.7321 + 2.2361 - 2.6458 - 3.3166 + 3.6056 = +3.0256 > 0
            var sixClass = new[] {
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(2)),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(3)),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(5)),
                new RadicalTerm(ExactDyadic.Of(-1.0), new BigInteger(7)),
                new RadicalTerm(ExactDyadic.Of(-1.0), new BigInteger(11)),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(13))
            };
            Assert.Equal(ExactSignResult.Positive, RadicalSumSign(sixClass, 6, 4096));

            // Nearly-zero 3-class sum: sqrt(2) + sqrt(3) - 3.146264369941972342329...
            // Construct exact dyadic close to sqrt(2) + sqrt(3) within ~1e-30 to test adaptive ISqrt precision escalation!
            BigInteger p120 = BigInteger.One << 120;
            BigInteger approx = IntegerSqrt(new BigInteger(2) << 240) + IntegerSqrt(new BigInteger(3) << 240);
            // approx / 2^120 is strictly less than sqrt(2) + sqrt(3) by < 2 * 2^-120
            var tightPos = new[] {
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(2)),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(3)),
                new RadicalTerm(new ExactDyadic(-approx, -120), BigInteger.One)
            };
            // With maxRadicalBits=64, precision is insufficient -> MUST refuse as Undecidable (no epsilon guess!)
            Assert.Equal(ExactSignResult.Undecidable, RadicalSumSign(tightPos, 3, 64));
            // With maxRadicalBits=256, adaptive ISqrt resolves it to exact Positive!
            Assert.Equal(ExactSignResult.Positive, RadicalSumSign(tightPos, 3, 256));
            _ = p120;
        }

        // =========================================================================
        // 2. Analytical Canaries & Simultaneous / Degenerate Events
        // =========================================================================

        [Fact]
        public void Analytical_RightTriangle_ExactIncenterAndHeight()
        {
            // 3-4-5 right triangle: inradius = (3 + 4 - 5) / 2 = 1.0, incenter = (1, 1)
            GeneralPolygon2d tri = MakePoly((0, 0), (4, 0), (0, 3));
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(tri);
            Assert.True(roof.Ok, roof.FailureReason);
            Assert.Equal(1.0, roof.MaxHeight);
            Assert.Equal(4, roof.Skeleton.Nodes.Count);
            Assert.Equal(3, roof.Skeleton.Arcs.Count);
            Assert.Equal(new Vector2d(1.0, 1.0), roof.Skeleton.Nodes[3].Position);

            // Volume of pyramid = (1/3) * baseArea * height = (1/3) * 6 * 1 = 2.0
            Assert.True(Math.Abs(Invariance.Volume(roof.Mesh) - 2.0) < 1e-12);
            AssertFullAndBevelClean(tri, bevelFraction: 0.5);
        }

        [Fact]
        public void Analytical_UnitSquare_Simultaneous4WayApex()
        {
            GeneralPolygon2d sq = MakePoly((0, 0), (2, 0), (2, 2), (0, 2));
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(sq);
            Assert.True(roof.Ok, roof.FailureReason);
            Assert.Equal(1.0, roof.MaxHeight);
            Assert.Equal(5, roof.Skeleton.Nodes.Count);
            Assert.Equal(new Vector2d(1.0, 1.0), roof.Skeleton.Nodes[4].Position);
            Assert.True(Math.Abs(Invariance.Volume(roof.Mesh) - (4.0 / 3.0)) < 1e-12);

            // Bevel larger than max height produces full roof with HasFlatTop == false
            PolygonRoofResult overBevel = PolygonRoofGenerator.GenerateBevel(sq, 5.0);
            Assert.True(overBevel.Ok, overBevel.FailureReason);
            Assert.False(overBevel.HasFlatTop);
            Assert.Equal(1.0, overBevel.MaxHeight);

            AssertFullAndBevelClean(sq, bevelFraction: 0.4, slope: 2.0);
        }

        [Fact]
        public void Analytical_Rectangle_AntiparallelHorizontalRidge()
        {
            GeneralPolygon2d rect = MakePoly((0, 0), (10, 0), (10, 4), (0, 4));
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(rect);
            Assert.True(roof.Ok, roof.FailureReason);
            Assert.Equal(2.0, roof.MaxHeight);
            Assert.Equal(6, roof.Skeleton.Nodes.Count); // 4 input + 2 ridge endpoints (2,2) and (8,2)
            Assert.Equal(5, roof.Skeleton.Arcs.Count);  // 4 hips + 1 horizontal ridge
            Assert.Single(roof.Skeleton.Arcs, a => a.IsRidge);
            AssertFullAndBevelClean(rect, bevelFraction: 0.5);
        }

        [Fact]
        public void Analytical_SubdividedCollinearRectangleWall_ExactFacePerInputEdge()
        {
            // Bottom edge subdivided into 3 collinear edges -> 6 input edges total, 6 faces, exact ridge split!
            GeneralPolygon2d rect = MakePoly((0, 0), (3, 0), (7, 0), (10, 0), (10, 4), (0, 4));
            AssertFullAndBevelClean(rect, bevelFraction: 0.5);
        }

        [Fact]
        public void Analytical_LShape_TShape_HShape_HourglassSimultaneousEvents()
        {
            AssertFullAndBevelClean(MakeLShape(), bevelFraction: 0.4);
            AssertFullAndBevelClean(MakeTShape(), bevelFraction: 0.4);
            AssertFullAndBevelClean(MakeHShapeSimultaneousVertexEvent(), bevelFraction: 0.4);
            AssertFullAndBevelClean(MakeHourglassSimultaneousReflexCollision(), bevelFraction: 0.4);
        }

        [Fact]
        public void Analytical_BevelAtExactEventTime_IsClean()
        {
            // L-shape has an exact event at t = 2.0 (arm width 4 -> half width 2); bevel at t = 1.0 and t = 2.0
            GeneralPolygon2d lShape = MakeLShape();
            PolygonRoofResult b1 = PolygonRoofGenerator.GenerateBevel(lShape, 1.0);
            Assert.True(b1.Ok, b1.FailureReason);
            Assert.True(StraightSkeletonJudge.JudgeRoof(lShape, b1, PolygonRoofMode.Bevel, 1.0).Passed);

            // Hourglass splits at exact t = 2 / sqrt(2); test rectangle with a notch hitting opposite edge at exact t = 1.5
            GeneralPolygon2d doubleNotch = MakePoly(
                (0, 0), (12, 0), (12, 6), (0, 6), (0, 4), (3, 3), (0, 2));
            AssertFullAndBevelClean(doubleNotch, bevelFraction: 0.5);

            // Square [-10,10]^2 with shifted hole [0,6]x[-3,3]: exact right-wall split event at t = 2.0
            // while remaining room on the left reaches t = 5.0 -> exercises FreezeAtMaxTime at an exact intermediate event time!
            GeneralPolygon2d shiftedHole = MakeSquareWithShiftedHole();
            PolygonRoofResult bExact = PolygonRoofGenerator.GenerateBevel(shiftedHole, 2.0);
            Assert.True(bExact.Ok, bExact.FailureReason);
            Assert.True(bExact.HasFlatTop);
            StraightSkeletonJudge.Verdict vExact = StraightSkeletonJudge.JudgeRoof(shiftedHole, bExact, PolygonRoofMode.Bevel, 2.0);
            Assert.True(vExact.Passed, vExact.Summary());
        }

        [Fact]
        public void Analytical_Holes_Concentric_Shifted_Multiple_And_ConcaveHole()
        {
            // Concentric square with hole (4-way simultaneous antiparallel collapse)
            var concentric = MakePoly((-10, -10), (10, -10), (10, 10), (-10, 10));
            concentric.AddHole(MakeRing((-4, -4), (-4, 4), (4, 4), (4, -4)));
            PolygonRoofResult rConc = PolygonRoofGenerator.GenerateFullRoof(concentric);
            Assert.True(rConc.Ok, rConc.FailureReason);
            Assert.Equal(3.0, rConc.MaxHeight);
            AssertFullAndBevelClean(concentric, bevelFraction: 0.5);

            // Shifted hole (2 simultaneous splits on right wall -> antiparallel ridge -> merges into C-shape)
            AssertFullAndBevelClean(MakeSquareWithShiftedHole(), bevelFraction: 0.3);

            // Two holes inside one outer ring
            AssertFullAndBevelClean(MakeSquareWithTwoHoles(), bevelFraction: 0.3);

            // Concave L-shaped hole inside square
            AssertFullAndBevelClean(MakeSquareWithConcaveLHole(), bevelFraction: 0.3);
        }

        [Fact]
        public void Analytical_ReversedCallerOrientation_PreservesExactEdgeIndices()
        {
            // Pass CW outer ring and CCW hole -> solver normalizes internally and maps back to caller's (RingIndex, EdgeIndex)
            var cwOuter = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(0, 10), new Vector2d(10, 10), new Vector2d(10, 0)
            });
            var ccwHole = new Polygon2d(new[] {
                new Vector2d(3, 3), new Vector2d(7, 3), new Vector2d(7, 7), new Vector2d(3, 7)
            });
            var gp = new GeneralPolygon2d(cwOuter);
            gp.AddHole(ccwHole, bCheckContainment: true, bCheckOrientation: true);
            AssertFullAndBevelClean(gp, bevelFraction: 0.4);
        }

        // =========================================================================
        // 3. Random Polygons: Reflex, Holes, Parallel, Regular, Nearly Simultaneous
        // =========================================================================

        [Theory]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        [InlineData(6)]
        [InlineData(7)]
        [InlineData(8)]
        [InlineData(12)]
        [InlineData(16)]
        [InlineData(32)]
        public void RegularPolygons_AllClean(int sides)
        {
            GeneralPolygon2d poly = MakeRegularPolygon(sides, 10.0, phaseRad: 0.13);
            AssertFullAndBevelClean(poly, bevelFraction: 0.4);
        }

        [Fact]
        public void DyadicOctagon_Exact8WaySimultaneousApex()
        {
            GeneralPolygon2d oct = MakeDyadicOctagon(8.0);
            AssertFullAndBevelClean(oct, bevelFraction: 0.4);
        }

        [Fact]
        public void RandomPolygons_ReflexCorners_25Seeds_AllRightOrCleanRefusal()
        {
            int right = 0, refused = 0;
            for (int seed = 1001; seed < 1026; ++seed) {
                int n = 10 + (seed % 15) * 2; // 10..38 vertices, ~half reflex
                GeneralPolygon2d poly = MakeRandomStarPolygon(seed, n);
                PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(poly);
                if (!full.Ok) {
                    Assert.NotEqual("", full.FailureReason);
                    refused++;
                    continue;
                }
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(poly, full, PolygonRoofMode.FullRoof);
                Assert.True(v.Passed, $"Seed {seed} WRONG skeleton reported as Success: {v.Summary()}");

                double bw = full.Skeleton.MaxSkeletonTime * 0.35;
                PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(poly, bw);
                if (bevel.Ok) {
                    StraightSkeletonJudge.Verdict vb = StraightSkeletonJudge.JudgeRoof(poly, bevel, PolygonRoofMode.Bevel, bw);
                    Assert.True(vb.Passed, $"Seed {seed} bevel WRONG: {vb.Summary()}");
                }
                right++;
            }
            Assert.Equal(25, right);
            Assert.Equal(0, refused);
        }

        [Fact]
        public void RandomPolygons_ParallelEdges_Orthogonal_20Seeds()
        {
            int right = 0;
            for (int seed = 2001; seed < 2021; ++seed) {
                GeneralPolygon2d poly = MakeRandomOrthogonalPolygon(seed, 3 + (seed % 5));
                AssertFullAndBevelClean(poly, bevelFraction: 0.35, checkPow2: seed < 2005);
                right++;
            }
            Assert.Equal(20, right);
        }

        [Fact]
        public void RandomPolygons_WithHoles_15Seeds()
        {
            for (int seed = 3001; seed < 3016; ++seed) {
                var rng = new Random(seed);
                // Outer ring: large convex/mildly concave polygon in [-20, 20]^2
                var outerPts = new Vector2d[12];
                for (int i = 0; i < 12; ++i) {
                    double a = (2.0 * Math.PI * i) / 12.0;
                    double r = 16.0 + (i % 2 == 0 ? 4.0 : 1.0) * rng.NextDouble();
                    outerPts[i] = new Vector2d(Math.Round(r * Math.Cos(a) * 16.0) / 16.0, Math.Round(r * Math.Sin(a) * 16.0) / 16.0);
                }
                var gp = new GeneralPolygon2d(new Polygon2d(outerPts));

                // Place 1 to 3 non-overlapping CW holes in disjoint quadrants
                int holeCount = 1 + (seed % 3);
                (double cx, double cy)[] centers = { (-5.5, -5.0), (5.5, -4.5), (0.0, 5.5) };
                for (int h = 0; h < holeCount; ++h) {
                    double cx = centers[h].cx + (rng.NextDouble() - 0.5);
                    double cy = centers[h].cy + (rng.NextDouble() - 0.5);
                    int hn = 4 + rng.Next(0, 4);
                    var hPts = new Vector2d[hn];
                    for (int j = 0; j < hn; ++j) {
                        // CW order for hole
                        double a = -(2.0 * Math.PI * j) / hn;
                        double hr = (j % 2 == 0 ? 2.4 : 1.4) + 0.4 * rng.NextDouble();
                        hPts[j] = new Vector2d(
                            Math.Round((cx + hr * Math.Cos(a)) * 16.0) / 16.0,
                            Math.Round((cy + hr * Math.Sin(a)) * 16.0) / 16.0);
                    }
                    gp.AddHole(new Polygon2d(hPts), bCheckContainment: true, bCheckOrientation: true);
                }

                AssertFullAndBevelClean(gp, bevelFraction: 0.3, checkPow2: seed < 3004);
            }
        }

        [Fact]
        public void NearlySimultaneousEvents_Sub1e13Perturbations_ExactOrderingZeroWrong()
        {
            double[] epsilons = {
                ExactPoint3.ScaleB(1.0, -30),
                ExactPoint3.ScaleB(1.0, -42),
                ExactPoint3.ScaleB(1.0, -48)
            };

            foreach (double eps in epsilons) {
                // 1. Nearly square rectangle (width = 4 + eps, height = 4): exact ridge length = eps
                GeneralPolygon2d nearSq = MakePoly((0, 0), (4.0 + eps, 0), (4.0 + eps, 4.0), (0, 4.0));
                CheckExactSkeletonAndRoof(nearSq, $"nearSq eps={eps:E2}");

                // 2. Nearly symmetric hourglass (two reflex tips separated in collision time by O(eps))
                GeneralPolygon2d nearHourglass = MakePoly(
                    (-6, -4), (-2, -4), (0, -2 + eps), (2, -4), (6, -4),
                    (6, 4), (2, 4), (0, 2), (-2, 4), (-6, 4));
                CheckExactSkeletonAndRoof(nearHourglass, $"nearHourglass eps={eps:E2}");

                // 3. Nearly parallel corridor walls tilted by eps
                GeneralPolygon2d nearParallel = MakePoly((0, 0), (10, eps), (10, 4), (0, 4));
                CheckExactSkeletonAndRoof(nearParallel, $"nearParallel eps={eps:E2}");

                // 4. Nearly symmetric dyadic octagon with one vertex nudged by eps
                GeneralPolygon2d nearOct = MakePoly(
                    (4, -8), (8 + eps, -4), (8, 4), (4, 8),
                    (-4, 8), (-8, 4), (-8, -4), (-4, -8));
                CheckExactSkeletonAndRoof(nearOct, $"nearOct eps={eps:E2}");
            }
        }

        static void CheckExactSkeletonAndRoof(GeneralPolygon2d poly, string label)
        {
            // Skeleton itself must NEVER report a wrong result as Success
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(poly);
            if (skel.Ok) {
                StraightSkeletonJudge.Verdict sv = StraightSkeletonJudge.JudgeSkeleton(poly, skel);
                Assert.True(sv.Passed, $"{label} WRONG skeleton: {sv.Summary()}");
            } else {
                Assert.NotEqual("", skel.FailureReason);
            }

            // Roof generator must either produce a completely clean judged solid or refuse cleanly (never silent bad mesh!)
            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(poly);
            if (roof.Ok) {
                StraightSkeletonJudge.Verdict rv = StraightSkeletonJudge.JudgeRoof(poly, roof, PolygonRoofMode.FullRoof);
                Assert.True(rv.Passed, $"{label} WRONG roof: {rv.Summary()}");
            } else {
                Assert.NotEqual("", roof.FailureReason);
            }
        }

        // =========================================================================
        // 4. Similarity.All2D() Invariance, Reuse, Determinism, Global Budget
        // =========================================================================

        [Fact]
        public void Invariance_SimilarityAll2D_Pow2BitIdentical_AllJudgedClean()
        {
            GeneralPolygon2d basePoly = MakeSquareWithShiftedHole();
            double baseBevel = 0.75;

            PolygonRoofResult baseFull = PolygonRoofGenerator.GenerateFullRoof(basePoly);
            Assert.True(baseFull.Ok, baseFull.FailureReason);
            double baseVol = Invariance.Volume(baseFull.Mesh);

            foreach (Similarity s in Similarity.All2D()) {
                GeneralPolygon2d tp = TransformPolygon2d(basePoly, s);
                PolygonRoofResult rFull = PolygonRoofGenerator.GenerateFullRoof(tp);
                Assert.True(rFull.Ok, $"{s.Name} FullRoof failed ({rFull.Status}): {rFull.FailureReason}");

                StraightSkeletonJudge.Verdict vf = StraightSkeletonJudge.JudgeRoof(tp, rFull, PolygonRoofMode.FullRoof);
                Assert.True(vf.Passed, $"{s.Name} FullRoof judge failed: {vf.Summary()}");

                double sb = s.ApplyLength(baseBevel);
                PolygonRoofResult rBevel = PolygonRoofGenerator.GenerateBevel(tp, sb);
                Assert.True(rBevel.Ok, $"{s.Name} Bevel failed ({rBevel.Status}): {rBevel.FailureReason}");
                StraightSkeletonJudge.Verdict vb = StraightSkeletonJudge.JudgeRoof(tp, rBevel, PolygonRoofMode.Bevel, sb);
                Assert.True(vb.Passed, $"{s.Name} Bevel judge failed: {vb.Summary()}");

                // Volume scales as Scale^3
                double expectedVol = baseVol * s.Scale * s.Scale * s.Scale;
                double relVolErr = Math.Abs(Invariance.Volume(rFull.Mesh) - expectedVol) / Math.Max(expectedVol, 1e-30);
                Assert.True(relVolErr < 1e-8, $"{s.Name} volume mismatch: relErr={relVolErr}");

                // For exact 2^k scales, assert BIT-IDENTICAL result!
                if (s.IsExact && s != Similarity.Identity) {
                    int k = (int)Math.Round(Math.Log(s.Scale, 2.0));
                    var pv = new StraightSkeletonJudge.Verdict();
                    StraightSkeletonJudge.CompareRoofBitIdentical(pv, baseFull, rFull, k);
                    Assert.True(pv.Passed, $"{s.Name} not bit-identical: {pv.Summary()}");
                }
            }
        }

        [Fact]
        public void Reuse_And_Determinism_BitIdentical()
        {
            GeneralPolygon2d polyA = MakeSquareWithShiftedHole();
            GeneralPolygon2d polyB = MakeLShape();

            // Reuse StraightSkeleton2d instance: compute A, then B; compare B with fresh instance
            var skelOp = new StraightSkeleton2d(polyA);
            StraightSkeleton2dResult resA = skelOp.Compute();
            Assert.True(resA.Ok);
            skelOp.Polygon = polyB;
            StraightSkeleton2dResult resBReused = skelOp.Compute();
            StraightSkeleton2dResult resBFresh = StraightSkeleton2d.Compute(polyB);
            Assert.True(resBReused.Ok && resBFresh.Ok);
            Assert.Equal(resBFresh.Nodes.Count, resBReused.Nodes.Count);
            Assert.Equal(resBFresh.WorkSteps, resBReused.WorkSteps);
            for (int i = 0; i < resBFresh.Nodes.Count; ++i) {
                Assert.Equal(resBFresh.Nodes[i].Position, resBReused.Nodes[i].Position);
                Assert.Equal(resBFresh.Nodes[i].Time, resBReused.Nodes[i].Time);
            }

            // Reuse PolygonRoofGenerator instance: compute full on A, then bevel on B; compare with fresh
            var roofOp = new PolygonRoofGenerator(polyA) { Mode = PolygonRoofMode.FullRoof };
            Assert.True(roofOp.Compute().Ok);
            roofOp.Polygon = polyB;
            roofOp.Mode = PolygonRoofMode.Bevel;
            roofOp.BevelWidth = 1.0;
            PolygonRoofResult reusedRoof = roofOp.Compute();
            PolygonRoofResult freshRoof = PolygonRoofGenerator.GenerateBevel(polyB, 1.0);
            Assert.True(reusedRoof.Ok && freshRoof.Ok);
            Assert.Equal("", Invariance.Difference(freshRoof.Mesh, reusedRoof.Mesh));

            // Determinism: repeated runs bit-identical
            PolygonRoofResult run1 = PolygonRoofGenerator.GenerateFullRoof(polyA);
            PolygonRoofResult run2 = PolygonRoofGenerator.GenerateFullRoof(polyA);
            Assert.Equal("", Invariance.Difference(run1.Mesh, run2.Mesh));
        }

        [Fact]
        public void GlobalWorkBudget_PinnedCharge_ExactCapAndRefusal()
        {
            GeneralPolygon2d lShape = MakeLShape();
            StraightSkeleton2dResult baseRes = StraightSkeleton2d.Compute(lShape);
            Assert.True(baseRes.Ok);
            // Pin exact literal WorkSteps charge on dyadic LShape (REVIEW_CHECKLIST class 16: event pops + split probes)
            const long expectedPinnedCharge = 9;
            Assert.Equal(expectedPinnedCharge, baseRes.WorkSteps);

            // Cyclic vertex renumbering invariance of WorkSteps on LShape
            int lCount = lShape.Outer.VertexCount;
            for (int rot = 1; rot < lCount; ++rot) {
                var rotated = new Vector2d[lCount];
                for (int i = 0; i < lCount; ++i)
                    rotated[i] = lShape.Outer[(i + rot) % lCount];
                var rotPoly = new GeneralPolygon2d(new Polygon2d(rotated));
                StraightSkeleton2dResult rotRes = StraightSkeleton2d.Compute(rotPoly);
                Assert.True(rotRes.Ok, $"rot={rot}: {rotRes.FailureReason}");
                Assert.Equal(expectedPinnedCharge, rotRes.WorkSteps);
            }

            // Similarity.All2D() exact-transform invariance of WorkSteps on LShape (including 2^-10 and 2^10);
            // non-exact transforms (e.g. irrational rotation at 1e-3 + UTM) either succeed cleanly or refuse cleanly with RoundingFailed.
            foreach (Similarity s in Similarity.All2D()) {
                GeneralPolygon2d tp = TransformPolygon2d(lShape, s);
                StraightSkeleton2dResult tr = StraightSkeleton2d.Compute(tp);
                if (s.IsExact) {
                    Assert.True(tr.Ok, $"{s.Name}: {tr.FailureReason}");
                    Assert.Equal(expectedPinnedCharge, tr.WorkSteps);
                } else if (tr.Ok) {
                    StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(tp, tr);
                    Assert.True(v.Passed, $"{s.Name}: {v.Summary()}");
                } else {
                    Assert.Equal(StraightSkeleton2dStatus.RoundingFailed, tr.Status);
                }
            }

            // On a polygon with a hole (MakeSquareWithShiftedHole), exact transforms preserve pinned WorkSteps (34)
            GeneralPolygon2d holePoly = MakeSquareWithShiftedHole();
            StraightSkeleton2dResult holeBase = StraightSkeleton2d.Compute(holePoly);
            Assert.True(holeBase.Ok, holeBase.FailureReason);
            Assert.Equal(34L, holeBase.WorkSteps);
            foreach (Similarity s in Similarity.All2D()) {
                GeneralPolygon2d tp = TransformPolygon2d(holePoly, s);
                StraightSkeleton2dResult tr = StraightSkeleton2d.Compute(tp);
                Assert.True(tr.Ok, $"{s.Name}: {tr.FailureReason}");
                if (s.IsExact)
                    Assert.Equal(34L, tr.WorkSteps);
            }

            // On a non-degenerate asymmetric reflex 5-gon with zero event ties, EVERY Similarity.All2D() transform
            // (including irrational rotations, non-dyadic scale 1e-3, and UTM) and every cyclic renumbering keeps identical WorkSteps
            GeneralPolygon2d genericPoly = MakePoly((0, 0), (11, 1), (10, 8), (6, 5), (1, 9));
            StraightSkeleton2dResult genericBase = StraightSkeleton2d.Compute(genericPoly);
            Assert.True(genericBase.Ok, genericBase.FailureReason);
            for (int rot = 1; rot < genericPoly.Outer.VertexCount; ++rot) {
                var rPts = new Vector2d[genericPoly.Outer.VertexCount];
                for (int i = 0; i < rPts.Length; ++i)
                    rPts[i] = genericPoly.Outer[(i + rot) % rPts.Length];
                StraightSkeleton2dResult rr = StraightSkeleton2d.Compute(new GeneralPolygon2d(new Polygon2d(rPts)));
                Assert.True(rr.Ok, $"generic rot={rot}: {rr.FailureReason}");
                Assert.Equal(genericBase.WorkSteps, rr.WorkSteps);
            }
            foreach (Similarity s in Similarity.All2D()) {
                GeneralPolygon2d tp = TransformPolygon2d(genericPoly, s);
                StraightSkeleton2dResult tr = StraightSkeleton2d.Compute(tp);
                Assert.True(tr.Ok, $"generic {s.Name}: {tr.FailureReason}");
                Assert.Equal(genericBase.WorkSteps, tr.WorkSteps);
            }

            // Exact cap == pinnedCharge must succeed
            StraightSkeleton2dResult atCap = StraightSkeleton2d.Compute(lShape, new StraightSkeleton2dOptions { MaxWorkSteps = (int)expectedPinnedCharge });
            Assert.True(atCap.Ok, atCap.FailureReason);
            Assert.Equal(expectedPinnedCharge, atCap.WorkSteps);

            // Cap == pinnedCharge - 1 must refuse cleanly with BudgetExceeded (never silent success!)
            StraightSkeleton2dResult belowCap = StraightSkeleton2d.Compute(lShape, new StraightSkeleton2dOptions { MaxWorkSteps = (int)(expectedPinnedCharge - 1) });
            Assert.Equal(StraightSkeleton2dStatus.BudgetExceeded, belowCap.Status);
            Assert.False(belowCap.Ok);
            Assert.NotEqual("", belowCap.FailureReason);

            // Cap == 1 must refuse immediately during initialization split-cache scanning (Class 14: failed probes charged!)
            StraightSkeleton2dResult initCap = StraightSkeleton2d.Compute(lShape, new StraightSkeleton2dOptions { MaxWorkSteps = 1 });
            Assert.Equal(StraightSkeleton2dStatus.BudgetExceeded, initCap.Status);
            Assert.True(initCap.WorkSteps <= 2, $"Expected immediate init stop at cap=1, got {initCap.WorkSteps}");
        }

        [Fact]
        public void InvalidInputs_AreRefusedCleanlyWithReasons()
        {
            // Null polygon
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(null).Status);
            Assert.Equal(PolygonRoofStatus.InvalidInput, PolygonRoofGenerator.GenerateFullRoof(null).Status);

            // Fewer than 3 vertices
            var deg2 = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0) }));
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(deg2).Status);

            // NaN coordinate
            var nanPoly = MakePoly((0, 0), (1, double.NaN), (0, 1));
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(nanPoly).Status);

            // Zero-length consecutive edge
            var dupVert = MakePoly((0, 0), (4, 0), (4, 0), (4, 4), (0, 4));
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(dupVert).Status);

            // 180-degree foldback spike
            var spike = MakePoly((0, 0), (4, 0), (2, 0), (4, 4), (0, 4));
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(spike).Status);

            // Self-intersecting bowtie
            var bowtie = MakePoly((0, 0), (4, 4), (4, 0), (0, 4));
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(bowtie).Status);

            // Hole outside outer ring
            var holeOut = MakePoly((0, 0), (4, 0), (4, 4), (0, 4));
            holeOut.AddHole(MakeRing((10, 10), (10, 12), (12, 12), (12, 10)), bCheckContainment: false, bCheckOrientation: false);
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(holeOut).Status);

            // Hole touching/crossing outer ring
            var holeCross = MakePoly((0, 0), (10, 0), (10, 10), (0, 10));
            holeCross.AddHole(MakeRing((5, 5), (5, 12), (8, 12), (8, 5)), bCheckContainment: false, bCheckOrientation: false);
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(holeCross).Status);

            // Nested hole inside hole
            var nestedHoles = MakePoly((0, 0), (20, 0), (20, 20), (0, 20));
            nestedHoles.AddHole(MakeRing((2, 2), (2, 18), (18, 18), (18, 2)), bCheckContainment: false, bCheckOrientation: false);
            nestedHoles.AddHole(MakeRing((6, 6), (6, 14), (14, 14), (14, 6)), bCheckContainment: false, bCheckOrientation: false);
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(nestedHoles).Status);

            // Invalid roof generator options (non-positive bevel / slope)
            GeneralPolygon2d sq = MakePoly((0, 0), (4, 0), (4, 4), (0, 4));
            Assert.Equal(PolygonRoofStatus.InvalidInput, PolygonRoofGenerator.GenerateBevel(sq, 0.0).Status);
            Assert.Equal(PolygonRoofStatus.InvalidInput, PolygonRoofGenerator.GenerateBevel(sq, -1.0).Status);
            Assert.Equal(PolygonRoofStatus.InvalidInput, PolygonRoofGenerator.GenerateFullRoof(sq, 0.0).Status);
            Assert.Equal(PolygonRoofStatus.InvalidInput, PolygonRoofGenerator.GenerateFullRoof(sq, double.NaN).Status);
        }

        [Fact]
        public void Bevel_MultiIslandAndHoledFlatTop_JudgedClean()
        {
            // Hourglass pinched at neck width 4 -> bevel at t = 2.2 splits flat top into TWO disjoint CCW islands!
            GeneralPolygon2d dumbbell = MakePoly(
                (-10, -4), (-2, -4), (-2, -1), (2, -1), (2, -4), (10, -4),
                (10, 4), (2, 4), (2, 1), (-2, 1), (-2, 4), (-10, 4));
            PolygonRoofResult twoIslands = PolygonRoofGenerator.GenerateBevel(dumbbell, 1.5, slope: 1.5);
            Assert.True(twoIslands.Ok, twoIslands.FailureReason);
            Assert.True(twoIslands.HasFlatTop);
            Assert.Equal(2, twoIslands.Skeleton.TruncationLoops.Count);
            StraightSkeletonJudge.Verdict v1 = StraightSkeletonJudge.JudgeRoof(dumbbell, twoIslands, PolygonRoofMode.Bevel, 1.5, 1.5);
            Assert.True(v1.Passed, v1.Summary());
            StraightSkeletonJudge.Verdict v1p = StraightSkeletonJudge.JudgeScalePow2BitIdentical(dumbbell, PolygonRoofMode.Bevel, 1.5, 1.5);
            Assert.True(v1p.Passed, v1p.Summary());

            // Square with 2 holes beveled before merger -> flat top has 1 outer loop + 2 hole loops = 3 truncation loops!
            GeneralPolygon2d twoHoles = MakeSquareWithTwoHoles();
            PolygonRoofResult holedTop = PolygonRoofGenerator.GenerateBevel(twoHoles, 0.75, slope: 0.5);
            Assert.True(holedTop.Ok, holedTop.FailureReason);
            Assert.True(holedTop.HasFlatTop);
            Assert.Equal(3, holedTop.Skeleton.TruncationLoops.Count);
            StraightSkeletonJudge.Verdict v2 = StraightSkeletonJudge.JudgeRoof(twoHoles, holedTop, PolygonRoofMode.Bevel, 0.75, 0.5);
            Assert.True(v2.Passed, v2.Summary());
            StraightSkeletonJudge.Verdict v2p = StraightSkeletonJudge.JudgeScalePow2BitIdentical(twoHoles, PolygonRoofMode.Bevel, 0.75, 0.5);
            Assert.True(v2p.Passed, v2p.Summary());
        }

        [Fact]
        public void NearDegenerateRidge_BeyondUlpEnvelope_PreservedExactlyAndJudgedClean()
        {
            // Width = 4 + 2^-42, height = 4: exact horizontal ridge has length 2^-42 (~2.27e-13).
            // Both StraightSkeleton2d and PolygonRoofGenerator preserve the exact 2 ridge nodes without distorting > 4 ULP,
            // and the resulting closed, self-intersection-free roof solid passes all J1-J5 judge invariants.
            double eps = ExactPoint3.ScaleB(1.0, -42);
            GeneralPolygon2d nearSq = MakePoly((0, 0), (4.0 + eps, 0), (4.0 + eps, 4.0), (0, 4.0));

            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(nearSq);
            Assert.True(skel.Ok, skel.FailureReason);
            Assert.Equal(6, skel.Nodes.Count); // 4 input + 2 distinct ridge endpoints
            Assert.Single(skel.Arcs, a => a.IsRidge);
            StraightSkeletonJudge.Verdict sv = StraightSkeletonJudge.JudgeSkeleton(nearSq, skel);
            Assert.True(sv.Passed, sv.Summary());

            PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(nearSq);
            Assert.True(roof.Ok, roof.FailureReason);
            Assert.Equal(6, roof.Mesh.VertexCount); // exact ridge endpoints preserved (NOT silently collapsed!)
            StraightSkeletonJudge.Verdict rv = StraightSkeletonJudge.JudgeRoof(nearSq, roof, PolygonRoofMode.FullRoof);
            Assert.True(rv.Passed, rv.Summary());
            StraightSkeletonJudge.Verdict rvp = StraightSkeletonJudge.JudgeScalePow2BitIdentical(nearSq, PolygonRoofMode.FullRoof);
            Assert.True(rvp.Passed, rvp.Summary());
        }

        [Fact]
        public void WorkBudget_ShippedDefaults_And_GrowingSizeSeries()
        {
            var defaults = new StraightSkeleton2dOptions();
            Assert.Equal(0, defaults.MaxWorkSteps);
            Assert.Equal(4096, defaults.MaxRadicalBits);
            Assert.True(double.IsPositiveInfinity(defaults.MaxTime));

            // Invalid budget options refused cleanly
            GeneralPolygon2d sq = MakePoly((0, 0), (4, 0), (4, 4), (0, 4));
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(sq, new StraightSkeleton2dOptions { MaxWorkSteps = -1 }).Status);
            Assert.Equal(StraightSkeleton2dStatus.InvalidInput, StraightSkeleton2d.Compute(sq, new StraightSkeleton2dOptions { MaxRadicalBits = 32 }).Status);

            // Growing orthogonal comb series: k = 4, 8, 16 teeth (n = 4*k + 2 vertices, ~2*k reflex corners)
            int[] teethCounts = { 4, 8, 16 };
            var work = new long[teethCounts.Length];
            for (int idx = 0; idx < teethCounts.Length; ++idx) {
                int k = teethCounts[idx];
                var pts = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(4 * k, 0), new Vector2d(4 * k, 8) };
                for (int t = k - 1; t >= 0; --t) {
                    pts.Add(new Vector2d(4 * t + 3, 8));
                    pts.Add(new Vector2d(4 * t + 3, 3));
                    pts.Add(new Vector2d(4 * t + 1, 3));
                    pts.Add(new Vector2d(4 * t + 1, 8));
                }
                pts.Add(new Vector2d(0, 8));
                var comb = new GeneralPolygon2d(new Polygon2d(pts.ToArray()));
                StraightSkeleton2dResult res = StraightSkeleton2d.Compute(comb);
                Assert.True(res.Ok, $"comb k={k} failed: {res.FailureReason}");
                work[idx] = res.WorkSteps;

                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeSkeleton(comb, res);
                Assert.True(v.Passed, $"comb k={k} judge failed: {v.Summary()}");
            }

            // With split-cache edge probes charged (O(r*n) per refill), doubling comb size grows work by ~4x (<= 5x, no super-quadratic blowup)
            Assert.True(work[0] > 0 && work[1] > work[0] && work[2] > work[1]);
            Assert.True(work[1] <= 5 * work[0], $"Expected <= 5x O(r*n) growth: k=4->{work[0]}, k=8->{work[1]}");
            Assert.True(work[2] <= 5 * work[1], $"Expected <= 5x O(r*n) growth: k=8->{work[1]}, k=16->{work[2]}");
        }

        [Fact]
        public void RadicalSumSign_PrecisionCap_RefusesWhenExceedingMaxRadicalBits()
        {
            // Construct a strictly non-zero 4-class incommensurable Besicovitch sum that cancels to > 90 bits:
            //   sqrt(2) + sqrt(3) + sqrt(5) - (M / 2^96) where M = floor((sqrt(2)+sqrt(3)+sqrt(5)) * 2^96).
            // The true residual is in (0, 2^-96), so maxRadicalBits=64 MUST return Undecidable (never guess 0!),
            // while maxRadicalBits=256 MUST return Positive!
            System.Numerics.BigInteger s2 = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(2) << 192);
            System.Numerics.BigInteger s3 = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(3) << 192);
            System.Numerics.BigInteger s5 = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(5) << 192);
            System.Numerics.BigInteger m = s2 + s3 + s5; // strictly < (sqrt(2)+sqrt(3)+sqrt(5)) * 2^96 by (0, 3)

            var terms = new StraightSkeleton2dKernel.RadicalTerm[] {
                new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, 0), 2),
                new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, 0), 3),
                new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, 0), 5),
                new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(-m, -96), 1)
            };

            Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Undecidable,
                StraightSkeleton2dKernel.RadicalSumSign(terms, terms.Length, maxRadicalBits: 64));
            Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Positive,
                StraightSkeleton2dKernel.RadicalSumSign(terms, terms.Length, maxRadicalBits: 256));
        }

        [Fact]
        public void ExtremePow2Scales_200AndNeg200_BitIdenticalNoOverflowOrUnderflow()
        {
            GeneralPolygon2d basePoly = MakeSquareWithShiftedHole();
            PolygonRoofResult baseFull = PolygonRoofGenerator.GenerateFullRoof(basePoly);
            Assert.True(baseFull.Ok, baseFull.FailureReason);

            foreach (int k in new[] { -200, 200 }) {
                GeneralPolygon2d scaled = StraightSkeletonJudge.ScalePolygonPow2(basePoly, k);
                PolygonRoofResult res = PolygonRoofGenerator.GenerateFullRoof(scaled);
                Assert.True(res.Ok, $"k={k} failed ({res.Status}): {res.FailureReason}");

                var pv = new StraightSkeletonJudge.Verdict();
                StraightSkeletonJudge.CompareRoofBitIdentical(pv, baseFull, res, k);
                Assert.True(pv.Passed, $"k={k} not bit-identical: {pv.Summary()}");

                double bw = ExactPoint3.ScaleB(0.75, k);
                PolygonRoofResult resBevel = PolygonRoofGenerator.GenerateBevel(scaled, bw);
                Assert.True(resBevel.Ok, $"k={k} bevel failed ({resBevel.Status}): {resBevel.FailureReason}");
            }
        }

        [Fact]
        public void Kernel_TryRoundRadicalRatioToDouble_WorldExponentSingleRounding()
        {
            // Case 1 (Finding #1): exp0 = +600, tiny exp0-space value 2^-1076 has normal world value 2^-476 (must NOT underflow to 0.0!)
            var num1 = new[] { new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, -1076), 1) };
            var den1 = new[] { new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, 0), 1) };
            Assert.True(StraightSkeleton2dKernel.TryRoundRadicalRatioToDouble(
                num1, 1, den1, 1, addInExp0Space: 0.0, exp1: 0, exp0: 600, maxRadicalBits: 256, out double r1));
            Assert.Equal(ExactPoint3.ScaleB(1.0, -476), r1);

            // Case 2 (Finding #1): exp0 = +600, Stage-0 radical difference straddling 0 at ~2^-1076 in exp0-space
            // True value (sqrt(2) - floor(2^128*sqrt(2))*2^-128) * 2^-950 * 2^600 > 0 in normal binary64 range!
            System.Numerics.BigInteger w2 = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(2) << 256);
            var num2 = new[] {
                new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, -950), 2),
                new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(-w2, -1078), 1)
            };
            Assert.True(StraightSkeleton2dKernel.TryRoundRadicalRatioToDouble(
                num2, 2, den1, 1, addInExp0Space: 0.0, exp1: 0, exp0: 600, maxRadicalBits: 512, out double r2));
            Assert.True(r2 > 0.0 && MathUtil.IsFinite(r2), $"Expected strictly positive normal world value, got {r2}");

            // Case 3 (Finding #1): exp0 = -850, subnormal midpoint double-rounding check:
            // exact = (1 + 2^-44 + 2^-45 - 2^-54) * 2^-180 * 2^-850 = (2^54 + 2^10 + 2^9 - 1) * 2^-1084
            // Lies strictly below midpoint between subnormal (2^44 + 1)*2^-1074 and (2^44 + 2)*2^-1074 -> single-rounding MUST give (2^44 + 1)*2^-1074!
            System.Numerics.BigInteger mant = (System.Numerics.BigInteger.One << 54) + (1L << 10) + (1L << 9) - 1;
            var num3 = new[] { new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(mant, -234), 1) };
            Assert.True(StraightSkeleton2dKernel.TryRoundRadicalRatioToDouble(
                num3, 1, den1, 1, addInExp0Space: 0.0, exp1: 0, exp0: -850, maxRadicalBits: 256, out double r3));
            double expectedSubnormal = BitConverter.Int64BitsToDouble((1L << 44) + 1L);
            Assert.Equal(BitConverter.DoubleToInt64Bits(expectedSubnormal), BitConverter.DoubleToInt64Bits(r3));
        }

        [Fact]
        public void Kernel_EvalRawTermsP128_SoundRounding_KillsM2()
        {
            // Find a non-square radicand q where 2^128 * sqrt(q) has fractional part > 0.5 and one with < 0.5
            int qHigh = -1, qLow = -1;
            for (int q = 2; q <= 50; ++q) {
                System.Numerics.BigInteger s = StraightSkeleton2dKernel.IntegerSqrt(q);
                if (s * s == q) continue;
                System.Numerics.BigInteger w = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(q) << 256);
                System.Numerics.BigInteger wHalf = (w << 1) + 1;
                bool fracAboveHalf = wHalf * wHalf < (new System.Numerics.BigInteger(q) << 258);
                if (fracAboveHalf && qHigh < 0) qHigh = q;
                if (!fracAboveHalf && qLow < 0) qLow = q;
                if (qHigh > 0 && qLow > 0) break;
            }
            Assert.True(qHigh > 0 && qLow > 0);

            // Positive coefficient: sqrt(qHigh) - (w + 1/2)*2^-128 > 0.
            // Dropping +1 on hi in EvalRawTermsP128 makes hi < 0 and falsely returns Negative!
            {
                System.Numerics.BigInteger w = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(qHigh) << 256);
                System.Numerics.BigInteger wHalf = (w << 1) + 1;
                var terms = new[] {
                    new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, 0), qHigh),
                    new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(-wHalf, -129), 1)
                };
                Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Positive,
                    StraightSkeleton2dKernel.RadicalSumSign(terms, 2, maxRadicalBits: 512));
            }

            // Negative coefficient: -sqrt(qHigh) + (w + 1/2)*2^-128 < 0 (tests lo += a * (w + 1) when a < 0).
            {
                System.Numerics.BigInteger w = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(qHigh) << 256);
                System.Numerics.BigInteger wHalf = (w << 1) + 1;
                var terms = new[] {
                    new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(-1, 0), qHigh),
                    new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(wHalf, -129), 1)
                };
                Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Negative,
                    StraightSkeleton2dKernel.RadicalSumSign(terms, 2, maxRadicalBits: 512));
            }

            // Also verify frac < 0.5: sqrt(qLow) - (w + 1/2)*2^-128 < 0
            {
                System.Numerics.BigInteger w = StraightSkeleton2dKernel.IntegerSqrt(new System.Numerics.BigInteger(qLow) << 256);
                System.Numerics.BigInteger wHalf = (w << 1) + 1;
                var terms = new[] {
                    new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(1, 0), qLow),
                    new StraightSkeleton2dKernel.RadicalTerm(new ExactDyadic(-wHalf, -129), 1)
                };
                Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Negative,
                    StraightSkeleton2dKernel.RadicalSumSign(terms, 2, maxRadicalBits: 512));
            }
        }

        [Fact]
        public void Kernel_CertifiedBigIntRatioInterval_OutwardContainment_KillsM4()
        {
            // Check exact outward containment: iv.Lo <= lo / (den * 2^shift) <= iv.Hi on non-dyadic, subnormal, and overflow ratios
            (long lo, long hi, long den, int shift)[] cases = {
                (1, 1, 3, 0),
                (-1, -1, 3, 0),
                (2, 2, 3, 0),
                (-2, -2, 3, 0),
                (1, 1, 3, 1050),
                (-1, -1, 3, 1050)
            };
            foreach (var c in cases) {
                ExactInterval iv = StraightSkeleton2dKernel.CertifiedBigIntRatioInterval(c.lo, c.hi, c.den, c.shift);
                Assert.True(MathUtil.IsFinite(iv.Lo) && MathUtil.IsFinite(iv.Hi));
                ExactDyadic dLo = ExactDyadic.Of(iv.Lo) * new ExactDyadic(c.den, c.shift);
                ExactDyadic dHi = ExactDyadic.Of(iv.Hi) * new ExactDyadic(c.den, c.shift);
                Assert.True((dLo - new ExactDyadic(c.lo, 0)).Sign <= 0, $"Lo not <= exact for {c}");
                Assert.True((dHi - new ExactDyadic(c.hi, 0)).Sign >= 0, $"Hi not >= exact for {c}");
            }

            // Overflow containment
            ExactInterval ovPos = StraightSkeleton2dKernel.CertifiedBigIntRatioInterval(
                System.Numerics.BigInteger.One << 1100, System.Numerics.BigInteger.One << 1100, 1, 0);
            Assert.Equal(double.MaxValue, ovPos.Lo);
            Assert.True(double.IsPositiveInfinity(ovPos.Hi));
            ExactInterval ovNeg = StraightSkeleton2dKernel.CertifiedBigIntRatioInterval(
                -(System.Numerics.BigInteger.One << 1100), -(System.Numerics.BigInteger.One << 1100), 1, 0);
            Assert.True(double.IsNegativeInfinity(ovNeg.Lo));
            Assert.Equal(-double.MaxValue, ovNeg.Hi);
        }

        [Fact]
        public void Kernel_CompareAntiparallelEndpointsAtEventTime_ExactFallback_KillsM6()
        {
            // Construct antiparallel corridor walls eIn (y = 0, dir (-1, 0), interior y > 0 ->Wait: interior left of dir (-1,0) is y < 0;
            // let eIn run right along y = 0: (0,0)->(10,0), interior y > 0; eOut run left along y = 2: (10,2)->(0,2), interior y < 2!
            // They collide at exact t* = 1.0!
            // Construct tEvent with irrational L_i meeting at exact t* = 1.0:
            //   pi = (0,0)->(3,4) (L = 5, rational), pj = (0,0)->(1,2) (L = sqrt(5)), pk = shifted line at distance 1 from (x0, y0)
            // Even simpler: use 3 edges of a non-axis triangle whose inradius is r = t* = 1 (or any irrational t*),
            // and place pLeft (left of eIn) and pRight (right of eOut) symmetrically with shift delta in { -2^-52, 0, +2^-52 }
            // so Stage-1 double interval diffIv straddles 0 and forces the 7-term exact RadicalSumSign path!
            var eIn = new StraightSkeleton2dKernel.RoofPlane(0, new Vector2d(0, 0), new Vector2d(10, 0), isVertical: false);
            var eOut = new StraightSkeleton2dKernel.RoofPlane(1, new Vector2d(10, 2), new Vector2d(0, 2), isVertical: false);

            // Non-axis planes for tEvent: triangle with vertices (0, 0), (4, 0), (1, 3) -> irrational inradius t* in (0, 1)
            var tPi = new StraightSkeleton2dKernel.RoofPlane(2, new Vector2d(0, 0), new Vector2d(4, 0), isVertical: false);
            var tPj = new StraightSkeleton2dKernel.RoofPlane(3, new Vector2d(4, 0), new Vector2d(1, 3), isVertical: false);
            var tPk = new StraightSkeleton2dKernel.RoofPlane(4, new Vector2d(1, 3), new Vector2d(0, 0), isVertical: false);
            Assert.NotEqual(StraightSkeleton2dKernel.ExactSignResult.Zero,
                StraightSkeleton2dKernel.TryCreateEventTriple(tPi, tPj, tPk, 512, out var tEvent));

            // Non-axis slanted cap planes pLeft and pRight with mirror-symmetric slopes (1, 2) and (-1, 2) around x = 5:
            // At ANY time t, u(t) = (pLeft cap eIn) and w(t) = (eOut cap pRight) have the EXACT SAME x-coordinate when
            // symmetric across y = 1 (shift delta = 0), and differ by +-delta when shifted by delta = +-2^-52!
            // Wait: eIn moves +y at speed 1 (y = t), eOut moves -y at speed 1 (y = 2 - t).
            // pLeft runs (5, 0) -> (4, -2): normal left is (+2, -1) / sqrt(5), A = 2, B = -1, C = -10, L = sqrt(5).
            // At y = t: 2 x_u - t - 10 = sqrt(5) * t  =>  x_u = 5 + (1 + sqrt(5))/2 * t.
            // pRight runs (5 + delta, 2) -> (6 + delta, 4): normal left is (-2, +1) / sqrt(5)? Wait:
            // edge (6+d, 4) -> (5+d, 2): dx = -1, dy = -2, A = +2, B = -1, L = sqrt(5), C = (6+d)*2 - 4*(5+d) = -8 - 2*d.
            // At y = 2 - t: 2 x_w - (2 - t) + (-8 - 2*d) = sqrt(5) * t  =>  2 x_w = 10 + 2*d + (sqrt(5) - 1) * t
            // Better: edge (4+d, 4) -> (5+d, 2): dx = +1, dy = -2, A = +2, B = +1, L = sqrt(5),
            // C = (4+d)*2 - 4*(5+d) = -12 - 2*d.
            // At y = 2 - t: 2 x_w + (2 - t) - 12 - 2*d = sqrt(5) * t  =>  2 x_w = 10 + 2*d + (1 + sqrt(5)) * t
            //   => x_w(t) = 5 + d + (1 + sqrt(5))/2 * t == x_u(t) + d IDENTICALLY FOR ALL t!
            // With d_out = (-1, 0): (u - w) . d_out = (x_u - x_w) * (-1) = +d!
            // So sign((u - w) . d_out) == sign(d)!
            // Because eIn has L_in = 10 (non-unit!), eOut has L_out = 10, pLeft & pRight have L = sqrt(5),
            // and tEvent has L = {4, 3*sqrt(2), sqrt(10)}, ALL 7 terms in CompareAntiparallelEndpointsAtEventTime are non-zero,
            // and at d in { -2^-50, 0, +2^-50 } Stage-1 ExactInterval straddles 0, forcing the 7-term exact fallback!
            var pLeft = new StraightSkeleton2dKernel.RoofPlane(5, new Vector2d(5, 0), new Vector2d(4, -2), isVertical: false);
            double eps = ExactPoint3.ScaleB(1.0, -50);

            var pRightZero = new StraightSkeleton2dKernel.RoofPlane(6, new Vector2d(4, 4), new Vector2d(5, 2), isVertical: false);
            var pRightPos = new StraightSkeleton2dKernel.RoofPlane(7, new Vector2d(4 + eps, 4), new Vector2d(5 + eps, 2), isVertical: false);
            var pRightNeg = new StraightSkeleton2dKernel.RoofPlane(8, new Vector2d(4 - eps, 4), new Vector2d(5 - eps, 2), isVertical: false);

            Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Zero,
                StraightSkeleton2dKernel.CompareAntiparallelEndpointsAtEventTime(pLeft, eIn, eOut, pRightZero, tEvent, 512));
            Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Positive,
                StraightSkeleton2dKernel.CompareAntiparallelEndpointsAtEventTime(pLeft, eIn, eOut, pRightPos, tEvent, 512));
            Assert.Equal(StraightSkeleton2dKernel.ExactSignResult.Negative,
                StraightSkeleton2dKernel.CompareAntiparallelEndpointsAtEventTime(pLeft, eIn, eOut, pRightNeg, tEvent, 512));
        }

        [Fact]
        public void DoubleUlp_SubnormalTransitionRange_IsExact()
        {
            (double x, double expected)[] cases = {
                (0.0, double.Epsilon),
                (double.Epsilon, double.Epsilon),
                (ExactPoint3.ScaleB(1.0, -1022), double.Epsilon),
                (ExactPoint3.ScaleB(1.0, -1021), ExactPoint3.ScaleB(1.0, -1073)),
                (ExactPoint3.ScaleB(1.0, -971), ExactPoint3.ScaleB(1.0, -1023)),
                (ExactPoint3.ScaleB(1.0, -970), ExactPoint3.ScaleB(1.0, -1022)),
                (1.0, ExactPoint3.ScaleB(1.0, -52)),
                (ExactPoint3.ScaleB(1.0, 100), ExactPoint3.ScaleB(1.0, 48))
            };
            foreach (var c in cases) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(c.expected), BitConverter.DoubleToInt64Bits(PolygonRoofGenerator.DoubleUlp(c.x)));
                Assert.Equal(BitConverter.DoubleToInt64Bits(c.expected), BitConverter.DoubleToInt64Bits(StraightSkeletonJudge.DoubleUlp(c.x)));
            }
        }

        [Fact]
        public void Step5ExactCleanlinessGate_RejectsMeshWithBothDegenerateTriangleAndSelfIntersection_KillsM12()
        {
            // Build a closed 2-manifold mesh with BOTH a sub-threshold non-zero-area degenerate triangle
            // AND a genuine 3D self-intersection (two overlapping boxes, one with a 1e-8-wide strip on a face).
            DMesh3 boxA = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            // Insert a tiny 1e-8 strip across top face of boxA by subdividing one triangle near an edge so area ~ 1e-16 < 1e-12*diag^2
            // Better: construct a clean closed wedge of length 1, width 1, height 1e-13 (strictly non-zero area ~ 5e-14 < 1e-12*diag^2)
            // and append a second box overlapping it in 3D!
            var mesh = new DMesh3();
            double h = 1e-13;
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = mesh.AppendVertex(new Vector3d(0, 0, h));
            int v5 = mesh.AppendVertex(new Vector3d(1, 0, h));
            int v6 = mesh.AppendVertex(new Vector3d(1, 1, h));
            int v7 = mesh.AppendVertex(new Vector3d(0, 1, h));
            // Closed thin box [0,1]x[0,1]x[0,1e-13]: side triangles have area 5e-14 < 1e-12 * 2 -> triggers DegenerateTriangles!
            mesh.AppendTriangle(v0, v2, v1); mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v4, v5, v6); mesh.AppendTriangle(v4, v6, v7);
            mesh.AppendTriangle(v0, v1, v5); mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v1, v2, v6); mesh.AppendTriangle(v1, v6, v5);
            mesh.AppendTriangle(v2, v3, v7); mesh.AppendTriangle(v2, v7, v6);
            mesh.AppendTriangle(v3, v0, v4); mesh.AppendTriangle(v3, v4, v7);

            // Append intersecting unit box straddling the thin slab
            DMesh3 boxB = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.0), new Vector3d(0.25, 0.25, 0.25)), NoSharedVertices = false }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, boxB);

            // NotCleanReason stops at "degenerate triangles" first, so Step 5 MUST independently reject SelfIntersections!
            Assert.Equal("degenerate triangles", gs.MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.False(PolygonRoofGenerator.PassesStep5ExactCleanlinessGate(mesh, out string step5Err));
            Assert.Contains("self-intersection", step5Err, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void SameEdgeCollinearReunion_AtIrrationalCoordinates_SucceedsCleanly()
        {
            // Non-axis-aligned rectangle with a reflex triangular notch protruding inward from the top wall,
            // rotated by a rational-slope shear/rotation with irrational edge lengths (sqrt(10), sqrt(5)).
            // When the notch collapses mid-propagation, the two halves of the bottom wall reunite along the same input edge.
            GeneralPolygon2d baseNotched = MakePoly(
                (0, 0), (12, 0), (12, 6), (8, 6), (6, 4.5), (4, 6), (0, 6));
            // Rotate by exact angle atan2(1, 3) -> cos = 3/sqrt(10), sin = 1/sqrt(10) rounded to double
            double c = 3.0 / Math.Sqrt(10.0), s = 1.0 / Math.Sqrt(10.0);
            var rotPts = new Vector2d[baseNotched.Outer.VertexCount];
            for (int i = 0; i < rotPts.Length; ++i) {
                Vector2d p = baseNotched.Outer[i];
                rotPts[i] = new Vector2d(c * p.x - s * p.y, s * p.x + c * p.y);
            }
            var poly = new GeneralPolygon2d(new Polygon2d(rotPts));
            AssertFullAndBevelClean(poly, bevelFraction: 0.4);
        }

        [Fact]
        public void DistinctCollinearMerge_ExactNonDyadicRationalProjection_SucceedsCleanly()
        {
            // Two distinct collinear bottom edges (-20,0)->(0,0) and (15,0)->(40,0) separated by an outward
            // trapezoidal pocket with (5,12,13) and (9,12,15) Pythagorean slopes. The pocket vanishes at
            // exact non-dyadic rational point (60/7, 90/7), requiring TryCreateExactRationalVerticalPlane (7x - 60 = 0).
            GeneralPolygon2d poly = MakePoly(
                (-20, 0), (0, 0), (5, -12), (6, -12), (15, 0), (40, 0), (40, 40), (-20, 40));
            AssertFullAndBevelClean(poly, bevelFraction: 0.5);
        }
        // =========================================================================
        // #3441 Dual-Plane BVH, Sub-Quadratic Scaling, Bit-Identity & Bounds Tests
        // =========================================================================

        static GeneralPolygon2d MakeCombPolygon(int teeth, double cosR, double sinR)
        {
            var pts = new List<Vector2d>(4 * teeth + 4);
            double w = 4 * teeth + 2;
            Vector2d Rot(double x, double y) => new Vector2d(cosR * x - sinR * y, sinR * x + cosR * y);
            pts.Add(Rot(0, 0));
            pts.Add(Rot(w, 0));
            pts.Add(Rot(w, 10));
            for (int t = teeth; t >= 1; --t) {
                double xR = 4 * t, xL = 4 * t - 2;
                pts.Add(Rot(xR, 10));
                pts.Add(Rot(xR, 3.0 + (t % 3) * 0.5));
                pts.Add(Rot(xL, 2.5 + (t % 2) * 0.5));
                pts.Add(Rot(xL, 10));
            }
            pts.Add(Rot(0, 10));
            return new GeneralPolygon2d(new Polygon2d(pts.ToArray()));
        }

        static string ComputeSkeletonBitHash(StraightSkeleton2dResult r)
        {
            using (var ms = new System.IO.MemoryStream())
            using (var bw = new System.IO.BinaryWriter(ms)) {
                bw.Write(r.Nodes.Count);
                for (int i = 0; i < r.Nodes.Count; ++i) {
                    var n = r.Nodes[i];
                    bw.Write(n.Id);
                    bw.Write(BitConverter.DoubleToInt64Bits(n.Position.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(n.Position.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(n.Time));
                    bw.Write(n.IsInputVertex);
                    bw.Write(n.SourceRingIndex);
                    bw.Write(n.SourceVertexIndex);
                }
                bw.Write(r.Arcs.Count);
                for (int i = 0; i < r.Arcs.Count; ++i) {
                    var a = r.Arcs[i];
                    bw.Write(a.Id); bw.Write(a.StartNode); bw.Write(a.EndNode);
                    bw.Write(a.LeftFace); bw.Write(a.RightFace);
                    bw.Write(a.IsRidge); bw.Write(a.IsTruncationEdge);
                }
                bw.Write(r.Faces.Count);
                for (int i = 0; i < r.Faces.Count; ++i) {
                    var f = r.Faces[i];
                    bw.Write(f.InputEdgeId); bw.Write(f.RingIndex); bw.Write(f.EdgeIndex);
                    bw.Write(f.BoundaryNodes.Length);
                    for (int j = 0; j < f.BoundaryNodes.Length; ++j) bw.Write(f.BoundaryNodes[j]);
                }
                bw.Write(r.TruncationLoops.Count);
                for (int i = 0; i < r.TruncationLoops.Count; ++i) {
                    int[] l = r.TruncationLoops[i];
                    bw.Write(l.Length);
                    for (int j = 0; j < l.Length; ++j) bw.Write(l[j]);
                }
                bw.Flush();
                using (var sha = System.Security.Cryptography.SHA256.Create()) {
                    byte[] digest = sha.ComputeHash(ms.ToArray());
                    return BitConverter.ToString(digest, 0, 8).Replace("-", "");
                }
            }
        }

        static string ComputeMeshBitHash(DMesh3 m)
        {
            using (var ms = new System.IO.MemoryStream())
            using (var bw = new System.IO.BinaryWriter(ms)) {
                bw.Write(m.VertexCount);
                foreach (int vid in m.VertexIndices()) {
                    bw.Write(vid);
                    Vector3d v = m.GetVertex(vid);
                    bw.Write(BitConverter.DoubleToInt64Bits(v.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.z));
                }
                bw.Write(m.TriangleCount);
                foreach (int tid in m.TriangleIndices()) {
                    bw.Write(tid);
                    Index3i t = m.GetTriangle(tid);
                    bw.Write(t.a); bw.Write(t.b); bw.Write(t.c);
                    bw.Write(m.GetTriangleGroup(tid));
                }
                bw.Flush();
                using (var sha = System.Security.Cryptography.SHA256.Create()) {
                    byte[] digest = sha.ComputeHash(ms.ToArray());
                    return BitConverter.ToString(digest, 0, 8).Replace("-", "");
                }
            }
        }

        [Fact]
        public void SplitPlaneBvh_BitIdenticalToPinnedPreIndexReference()
        {
            // All three polygons exceed SplitBvhLeafSize (8 edges) so the dual-plane BVH is active.
            // Reference SHA-256 bit hashes were recorded from the pre-#3441 exhaustive linear scan (commit 5f2a9cc).
            GeneralPolygon2d tiltedComb = MakeCombPolygon(12, 0.6, 0.8);
            var plate = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(30, 0), new Vector2d(30, 8), new Vector2d(26, 9),
                new Vector2d(30, 12), new Vector2d(30, 22), new Vector2d(18, 22), new Vector2d(15, 19),
                new Vector2d(12, 22), new Vector2d(0, 22), new Vector2d(0, 13), new Vector2d(3, 11),
                new Vector2d(0, 9)
            }));
            plate.AddHole(new Polygon2d(new[] { new Vector2d(4, 4), new Vector2d(4, 8), new Vector2d(9, 7), new Vector2d(10, 4) }), false, false);
            plate.AddHole(new Polygon2d(new[] { new Vector2d(13, 5), new Vector2d(14, 14), new Vector2d(18, 13), new Vector2d(17, 6) }), false, false);
            plate.AddHole(new Polygon2d(new[] { new Vector2d(21, 13), new Vector2d(22, 18), new Vector2d(26, 17), new Vector2d(25, 12) }), false, false);

            // 24-vertex asymmetric star with an off-center slanted hole (28 edges > SplitBvhLeafSize, non-parallel)
            var starPts = new Vector2d[24];
            for (int i = 0; i < 24; ++i) {
                double ang = (2.0 * Math.PI * i) / 24.0 + 0.05 * Math.Sin(i * 1.9);
                double r = (i % 2 == 0) ? (14.0 + 0.8 * Math.Cos(i * 2.1)) : (8.5 + 0.7 * Math.Sin(i * 2.7));
                starPts[i] = new Vector2d(Math.Round(r * Math.Cos(ang) * 64.0) / 64.0, Math.Round(r * Math.Sin(ang) * 64.0) / 64.0);
            }
            var starWithHole = new GeneralPolygon2d(new Polygon2d(starPts));
            starWithHole.AddHole(new Polygon2d(new[] {
                new Vector2d(-2.5, -1.5), new Vector2d(-3.0, 2.5), new Vector2d(2.0, 3.0), new Vector2d(3.0, -2.0)
            }), false, false);

            (string name, GeneralPolygon2d poly, double bevelW, string skelSha, string roofSha, string bevelSha)[] cases = {
                ("TiltedComb12", tiltedComb, 0.75, "57A24415A3406AD1", "39BF2E6CF71F3EFC", "7488EDCF4387F090"),
                ("MultiHolePlate", plate, 0.75, "848500ECDC30EDE7", "C9B7D286FE0796C3", "A4CEBA71A0FADB93"),
                ("AsymmetricStarWithHole", starWithHole, 1.25, "FB681E633A1BA132", "3BF39080BB1A3861", "FF9B7B04B10E790F")
            };

            foreach (var c in cases) {
                PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(c.poly);
                Assert.True(full.Ok, $"{c.name} full failed: {full.FailureReason}");
                PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(c.poly, c.bevelW);
                Assert.True(bevel.Ok, $"{c.name} bevel failed: {bevel.FailureReason}");

                Assert.Equal(c.skelSha, ComputeSkeletonBitHash(full.Skeleton));
                Assert.Equal(c.roofSha, ComputeMeshBitHash(full.Mesh));
                Assert.Equal(c.bevelSha, ComputeMeshBitHash(bevel.Mesh));

                StraightSkeletonJudge.Verdict vf = StraightSkeletonJudge.JudgeRoof(c.poly, full, PolygonRoofMode.FullRoof);
                Assert.True(vf.Passed, $"{c.name} full judge: {vf.Summary()}");
                StraightSkeletonJudge.Verdict vb = StraightSkeletonJudge.JudgeRoof(c.poly, bevel, PolygonRoofMode.Bevel, c.bevelW);
                Assert.True(vb.Passed, $"{c.name} bevel judge: {vb.Summary()}");
            }
        }

        [Fact]
        public void SplitPlaneBvh_SubQuadraticWorkGrowth_TiltedClusteredOutlierAndThinStrip()
        {
            // 1. 3-size sub-quadratic WorkSteps growth on both axis-aligned and 36.87-degree tilted combs (k = 32, 64, 128).
            //    Quadratic O(n^2) scan grows by ~4.0x per doubling (144k steps at k=128); BVH grows by ~2.3x (< 2.8x).
            long[] axisSteps = new long[3];
            long[] tiltSteps = new long[3];
            int[] sizes = { 32, 64, 128 };
            for (int i = 0; i < sizes.Length; ++i) {
                StraightSkeleton2dResult rA = StraightSkeleton2d.Compute(MakeCombPolygon(sizes[i], 1.0, 0.0));
                Assert.True(rA.Ok, $"Axis comb k={sizes[i]} failed: {rA.FailureReason}");
                axisSteps[i] = rA.WorkSteps;

                GeneralPolygon2d tilted = MakeCombPolygon(sizes[i], 0.6, 0.8);
                StraightSkeleton2dResult rT = StraightSkeleton2d.Compute(tilted);
                Assert.True(rT.Ok, $"Tilted comb k={sizes[i]} failed: {rT.FailureReason}");
                tiltSteps[i] = rT.WorkSteps;
            }
            double axisRatio = (double)axisSteps[2] / axisSteps[1];
            double tiltRatio = (double)tiltSteps[2] / tiltSteps[1];
            Assert.True(axisRatio < 2.8, $"Expected sub-quadratic axis comb WorkSteps ratio (<2.8), got {axisRatio:F2} ({axisSteps[0]} -> {axisSteps[1]} -> {axisSteps[2]})");
            Assert.True(tiltRatio < 2.8, $"Expected sub-quadratic tilted comb WorkSteps ratio (<2.8), got {tiltRatio:F2} ({tiltSteps[0]} -> {tiltSteps[1]} -> {tiltSteps[2]})");

            // 2. Multi-node BVH 2^k scaling bit-identity (full roof + bevel) on tilted comb
            GeneralPolygon2d comb12 = MakeCombPolygon(12, 0.6, 0.8);
            StraightSkeletonJudge.Verdict vpF = StraightSkeletonJudge.JudgeScalePow2BitIdentical(comb12, PolygonRoofMode.FullRoof);
            Assert.True(vpF.Passed, vpF.Summary());
            StraightSkeletonJudge.Verdict vpB = StraightSkeletonJudge.JudgeScalePow2BitIdentical(comb12, PolygonRoofMode.Bevel, 0.75);
            Assert.True(vpB.Passed, vpB.Summary());

            // 3. Clustered features in [0, 1] x [0, 1] plus a far outlier arm at x = 500
            var clusterPts = new List<Vector2d> {
                new Vector2d(0, 0), new Vector2d(500, 0), new Vector2d(500, 1.0), new Vector2d(1.0, 1.0)
            };
            for (int t = 12; t >= 1; --t) {
                double xR = t / 14.0, xL = (t - 0.5) / 14.0;
                clusterPts.Add(new Vector2d(xR, 1.0));
                clusterPts.Add(new Vector2d(xR, 0.35 + (t % 3) * 0.05));
                clusterPts.Add(new Vector2d(xL, 0.30 + (t % 2) * 0.05));
                clusterPts.Add(new Vector2d(xL, 1.0));
            }
            clusterPts.Add(new Vector2d(0, 1.0));
            AssertFullAndBevelClean(new GeneralPolygon2d(new Polygon2d(clusterPts.ToArray())), bevelFraction: 0.35);

            // 4. High-aspect-ratio thin strip (length 100, height 0.02) with 12 reflex notches along the top wall
            var stripPts = new List<Vector2d> {
                new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 0.02)
            };
            for (int t = 12; t >= 1; --t) {
                double xR = 7.5 * t + 1.0, xM = 7.5 * t, xL = 7.5 * t - 1.0;
                stripPts.Add(new Vector2d(xR, 0.02));
                stripPts.Add(new Vector2d(xM, 0.012 + (t % 2) * 0.002));
                stripPts.Add(new Vector2d(xL, 0.02));
            }
            stripPts.Add(new Vector2d(0, 0.02));
            AssertFullAndBevelClean(new GeneralPolygon2d(new Polygon2d(stripPts.ToArray())), bevelFraction: 0.35);
        }

        [Fact]
        public void GlobalWorkBudget_MultiNodeBvh_PinnedChargeAndRenumberingInvariance()
        {
            // Generic non-parallel 20-gon (exceeds SplitBvhLeafSize = 8, so BVH node pops + leaf probes are charged).
            var pts = new Vector2d[20];
            for (int i = 0; i < 20; ++i) {
                double ang = (2.0 * Math.PI * i) / 20.0 + 0.07 * Math.Sin(i * 1.7);
                double r = (i % 2 == 0) ? (12.0 + 0.9 * Math.Cos(i * 2.3)) : (7.2 + 0.6 * Math.Sin(i * 3.1));
                pts[i] = new Vector2d(Math.Round(r * Math.Cos(ang) * 64.0) / 64.0, Math.Round(r * Math.Sin(ang) * 64.0) / 64.0);
            }
            var poly = new GeneralPolygon2d(new Polygon2d(pts));

            StraightSkeleton2dResult r1 = StraightSkeleton2d.Compute(poly);
            StraightSkeleton2dResult r2 = StraightSkeleton2d.Compute(poly);
            Assert.True(r1.Ok, r1.FailureReason);
            Assert.Equal(r1.WorkSteps, r2.WorkSteps);
            Assert.Equal(ComputeSkeletonBitHash(r1), ComputeSkeletonBitHash(r2));
            Assert.True(r1.WorkSteps > 20, $"Expected multi-node BVH work charge > 20, got {r1.WorkSteps}");

            // Exact cap succeeds bit-identically; cap - 1 refuses with BudgetExceeded
            StraightSkeleton2dResult atCap = StraightSkeleton2d.Compute(poly, new StraightSkeleton2dOptions { MaxWorkSteps = (int)r1.WorkSteps });
            Assert.True(atCap.Ok, atCap.FailureReason);
            Assert.Equal(r1.WorkSteps, atCap.WorkSteps);
            Assert.Equal(ComputeSkeletonBitHash(r1), ComputeSkeletonBitHash(atCap));

            StraightSkeleton2dResult belowCap = StraightSkeleton2d.Compute(poly, new StraightSkeleton2dOptions { MaxWorkSteps = (int)r1.WorkSteps - 1 });
            Assert.Equal(StraightSkeleton2dStatus.BudgetExceeded, belowCap.Status);
            Assert.Equal(r1.WorkSteps, belowCap.WorkSteps);

            // Cyclic vertex renumbering invariance
            foreach (int shift in new[] { 5, 13 }) {
                var rot = new Vector2d[pts.Length];
                for (int i = 0; i < pts.Length; ++i) rot[i] = pts[(i + shift) % pts.Length];
                var pShift = new GeneralPolygon2d(new Polygon2d(rot));
                PolygonRoofResult rf = PolygonRoofGenerator.GenerateFullRoof(pShift);
                Assert.True(rf.Ok, $"shift={shift} failed: {rf.FailureReason}");
                Assert.Equal(r1.Nodes.Count, rf.Skeleton.Nodes.Count);
                Assert.Equal(r1.Arcs.Count, rf.Skeleton.Arcs.Count);
                Assert.Equal(r1.Faces.Count, rf.Skeleton.Faces.Count);
                Assert.True(Math.Abs(r1.MaxSkeletonTime - rf.Skeleton.MaxSkeletonTime) <= 4.0 * PolygonRoofGenerator.DoubleUlp(r1.MaxSkeletonTime));
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(pShift, rf, PolygonRoofMode.FullRoof);
                Assert.True(v.Passed, $"shift={shift} judge: {v.Summary()}");
            }

            // Exact reflection invariance: (-x, y) and (y, x) (reversed to maintain CCW)
            var flipX = new Vector2d[pts.Length];
            var swapXY = new Vector2d[pts.Length];
            for (int i = 0; i < pts.Length; ++i) {
                Vector2d p = pts[pts.Length - 1 - i];
                flipX[i] = new Vector2d(-p.x, p.y);
                swapXY[i] = new Vector2d(p.y, p.x);
            }
            foreach (var pIso in new[] { new GeneralPolygon2d(new Polygon2d(flipX)), new GeneralPolygon2d(new Polygon2d(swapXY)) }) {
                PolygonRoofResult rf = PolygonRoofGenerator.GenerateFullRoof(pIso);
                Assert.True(rf.Ok, rf.FailureReason);
                Assert.Equal(r1.Nodes.Count, rf.Skeleton.Nodes.Count);
                Assert.Equal(r1.Arcs.Count, rf.Skeleton.Arcs.Count);
                Assert.True(Math.Abs(r1.MaxSkeletonTime - rf.Skeleton.MaxSkeletonTime) <= 4.0 * PolygonRoofGenerator.DoubleUlp(r1.MaxSkeletonTime));
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(pIso, rf, PolygonRoofMode.FullRoof);
                Assert.True(v.Passed, v.Summary());
            }
        }

        [Fact]
        public void SplitPlaneBvh_RepeatedSplitOfSameInputEdge_AliveCountResurrectsCleanly_KillsM10()
        {
            // > 8 edges so BVH is active (SplitBvhLeafSize = 8).
            // 1. Place 7 tiny convex chamfer edges right at the origin (0,0) after e0 = (-60,0)->(0,0):
            //    all 8 edges share normal ~(0,+1) and c ~ 0 so they pack into the same BVH leaf, and all 7
            //    chamfer edges die by t < 0.02 (dropping leaf AliveCount 8 -> 1).
            // 2. Tooth 1 at x = -48, tip y = 1.0 splits e0 at t ~ 0.41 (KillSegment drops ActiveSegments 1->0,
            //    CreateSegment restores 0->1).
            // 3. A chimney cavity at x in [-32, -18] has two tilted horizontal spikes meeting tip-to-tip strictly
            //    AFTER t = 0.41, birthing a brand-new downward-pointing reflex corner whose very first RefillSplitCache
            //    runs AFTER e0 was split and resurrected. If CreateSegment skipped +1 on BVH AliveCount (mutant M10),
            //    e0's leaf stays at AliveCount == 0 and the newly born reflex corner misses e0 regardless of Idea A!
            var pts = new List<Vector2d> {
                new Vector2d(-60, 0), new Vector2d(0, 0)
            };
            double cx = 0.0, cy = 0.0;
            for (int i = 1; i <= 7; ++i) {
                double ang = (2 * i) * (Math.PI / 180.0);
                cx += 0.0005 * Math.Cos(ang);
                cy += 0.0005 * Math.Sin(ang);
                pts.Add(new Vector2d(Math.Round(cx * 65536.0) / 65536.0, Math.Round(cy * 65536.0) / 65536.0));
            }
            pts.Add(new Vector2d(2.0, 20.0));
            pts.Add(new Vector2d(-18.0, 20.0));
            pts.Add(new Vector2d(-18.0, 22.0));
            pts.Add(new Vector2d(-22.0, 11.0));
            pts.Add(new Vector2d(-18.0, 26.0));
            pts.Add(new Vector2d(-18.0, 32.0));
            pts.Add(new Vector2d(-32.0, 32.0));
            pts.Add(new Vector2d(-32.0, 26.0));
            pts.Add(new Vector2d(-28.0, 11.0));
            pts.Add(new Vector2d(-32.0, 22.0));
            pts.Add(new Vector2d(-32.0, 20.0));
            pts.Add(new Vector2d(-45.0, 20.0));
            pts.Add(new Vector2d(-45.0, 4.0));
            pts.Add(new Vector2d(-48.0, 1.0));
            pts.Add(new Vector2d(-51.0, 4.0));
            pts.Add(new Vector2d(-51.0, 20.0));
            pts.Add(new Vector2d(-60.0, 20.0));

            AssertFullAndBevelClean(new GeneralPolygon2d(new Polygon2d(pts.ToArray())), bevelFraction: 0.4);
        }

        [Fact]
        public void SplitPlaneBvh_WideNormalConeWithCacheTightening_SoundTNodeLoBound_KillsM7()
        {
            // 52-vertex dome with a single deep inward spike from the top pointing straight down toward the far
            // curved bottom arc (no opposing spike in between). Every bottom-arc edge lies strictly ahead of the
            // spike tip (iDMin.Lo > 0), while the BVH internal node covering the bottom hemisphere spans a wide
            // normal cone with grazing side edges (iR.Lo <= 0, iR.Hi > 1). Dividing iDMin.Lo by iR.Lo instead of
            // iR.Hi (mutant M7) computes tNodeLo > TRayExitHi, falsely pruning the entire bottom arc!
            var pts = new List<Vector2d>(60);
            int nArc = 50;
            for (int i = 0; i < nArc; ++i) {
                double ang = (2.0 * Math.PI * i) / nArc;
                double r = 20.0;
                if (i == 12) {
                    // Single deep inward spike from top pointing straight down at the bottom semicircle
                    pts.Add(new Vector2d(2.0, 19.5));
                    pts.Add(new Vector2d(0.1, 6.0));
                    pts.Add(new Vector2d(-2.0, 19.5));
                    continue;
                }
                pts.Add(new Vector2d(Math.Round(r * Math.Cos(ang) * 256.0) / 256.0,
                                     Math.Round(r * Math.Sin(ang) * 256.0) / 256.0));
            }
            var poly = new GeneralPolygon2d(new Polygon2d(pts.ToArray()));
            AssertFullAndBevelClean(poly, bevelFraction: 0.35);
        }

        [Fact]
        public void Kernel_TightenedTimeOfAPastEvent_KeepsItsSign()
        {
            // The three roof planes meet at a negative time, once with M < 0 (reflex) and once with M > 0 (convex).
            foreach (double dy in new[] { -3.0, 3.0 }) {
                var pi = new RoofPlane(0, new Vector2d(0, 0), new Vector2d(10, 0), isVertical: false);
                var pj = new RoofPlane(1, new Vector2d(10, 0), new Vector2d(18, dy), isVertical: false);
                var pk = new RoofPlane(2, new Vector2d(25, -14), new Vector2d(5, -16), isVertical: false);
                ExactSignResult m = TryCreateEventTriple(pi, pj, pk, 512, out EventTriple ev);
                Assert.Equal(dy < 0 ? ExactSignResult.Negative : ExactSignResult.Positive, m);
                Assert.Equal(ExactSignResult.Negative, CompareEventTimeToDouble(ev, 0.0, 512));
                ExactInterval tight = TryTightenEventTimeIntervalP128(
                    pi, pj, pk, ev.SignM, new ExactInterval(double.NegativeInfinity, double.PositiveInfinity),
                    hasP128M: false, BigInteger.Zero, BigInteger.Zero, 0);
                Assert.True(tight.Hi < 0.0, $"[{tight.Lo:R}, {tight.Hi:R}]");
                Assert.NotEqual(ExactSignResult.Negative, CompareEventTimeToDouble(ev, tight.Lo, 512));
                Assert.NotEqual(ExactSignResult.Positive, CompareEventTimeToDouble(ev, tight.Hi, 512));
            }
        }

        [Fact]
        public void Kernel_TryTightenEventTimeIntervalP128_TRayExitHi_And_PrimitiveRadicand_KillsM9()
        {
            // 1. Near-180-degree reflex corner (turning slightly right: (0,0)->(10,0)->(20,-1e-6)) where
            //    M < 0 and Stage-1 double interval iT loses precision, plus a convex (M > 0) triple:
            //    TryTightenEventTimeIntervalP128 must strictly enclose the exact event time within <= 4 ULPs.
            var pi = new RoofPlane(0, new Vector2d(0, 0), new Vector2d(10, 0), isVertical: false);
            var pj = new RoofPlane(1, new Vector2d(10, 0), new Vector2d(20, -1e-6), isVertical: false);
            var pk = new RoofPlane(2, new Vector2d(25, 10), new Vector2d(15, 12), isVertical: false);

            ExactSignResult mSign = TryCreateEventTriple(pi, pj, pk, 512, out EventTriple ev);
            Assert.Equal(ExactSignResult.Negative, mSign);

            ExactInterval tight = TryTightenEventTimeIntervalP128(
                pi, pj, pk, ev.SignM, new ExactInterval(double.NegativeInfinity, double.PositiveInfinity),
                hasP128M: false, BigInteger.Zero, BigInteger.Zero, 0);
            Assert.True(MathUtil.IsFinite(tight.Lo) && MathUtil.IsFinite(tight.Hi) && tight.Lo <= tight.Hi);
            Assert.NotEqual(ExactSignResult.Negative, CompareEventTimeToDouble(ev, tight.Lo, 512));
            Assert.NotEqual(ExactSignResult.Positive, CompareEventTimeToDouble(ev, tight.Hi, 512));
            Assert.True(tight.Hi - tight.Lo <= 4.0 * PolygonRoofGenerator.DoubleUlp(Math.Max(Math.Abs(tight.Lo), Math.Abs(tight.Hi))),
                $"Tightened interval too wide: [{tight.Lo:R}, {tight.Hi:R}]");

            // Also check signM > 0 branch (convex edge event)
            var pjPos = new RoofPlane(3, new Vector2d(10, 0), new Vector2d(20, 1e-6), isVertical: false);
            ExactSignResult mSignPos = TryCreateEventTriple(pi, pjPos, pk, 512, out EventTriple evPos);
            Assert.Equal(ExactSignResult.Positive, mSignPos);
            ExactInterval tightPos = TryTightenEventTimeIntervalP128(
                pi, pjPos, pk, evPos.SignM, new ExactInterval(double.NegativeInfinity, double.PositiveInfinity),
                hasP128M: false, BigInteger.Zero, BigInteger.Zero, 0);
            Assert.True(MathUtil.IsFinite(tightPos.Lo) && MathUtil.IsFinite(tightPos.Hi) && tightPos.Lo <= tightPos.Hi);
            Assert.NotEqual(ExactSignResult.Negative, CompareEventTimeToDouble(evPos, tightPos.Lo, 512));
            Assert.NotEqual(ExactSignResult.Positive, CompareEventTimeToDouble(evPos, tightPos.Hi, 512));

            // 2. SplitVertexPrecomp.TRayExitHi strictly bounds ray exit from bbox [-5, 30] x [-5, 20]
            var pre = new SplitVertexPrecomp(pi, pj, -5.0, 30.0, -5.0, 20.0, 512);
            Assert.True(pre.HasFiniteRay);
            Assert.True(MathUtil.IsFinite(pre.TRayExitHi) && pre.TRayExitHi > 0.0);
            // Reflex corner (0,0)->(10,0)->(20,-1e-6) moves in +y; verify ray at TRayExitHi reaches/exits y=20
            ExactInterval yAtExit = pre.Y0 + ExactInterval.Of(pre.TRayExitHi) * pre.Vy;
            Assert.True(yAtExit.Hi >= 20.0, $"Expected TRayExitHi to reach y=20, got yAtExit=[{yAtExit.Lo}, {yAtExit.Hi}]");

            // 3. Primitive-GCD radicand normalization on RoofPlane:
            //    parallel edges of lengths sqrt(5) and 7*sqrt(5) share ExactRadicand == 5;
            //    Pythagorean (3,4,5) and (6,8,10) edges both fold into ExactRadicand == 1.
            var pSqrt5A = new RoofPlane(10, new Vector2d(0, 0), new Vector2d(1, 2), isVertical: false);
            var pSqrt5B = new RoofPlane(11, new Vector2d(3, 1), new Vector2d(10, 15), isVertical: false);
            Assert.Equal(new BigInteger(5), pSqrt5A.ExactRadicand);
            Assert.Equal(new BigInteger(5), pSqrt5B.ExactRadicand);

            var pPyth34 = new RoofPlane(12, new Vector2d(0, 0), new Vector2d(3, 4), isVertical: false);
            var pPyth68 = new RoofPlane(13, new Vector2d(1, 1), new Vector2d(7, 9), isVertical: false);
            Assert.Equal(BigInteger.One, pPyth34.ExactRadicand);
            Assert.Equal(BigInteger.One, pPyth68.ExactRadicand);
        }

        [Fact]
        public void Kernel_DeferredEventXY_And_TryCreateSplitEventTriple_MatchExact()
        {
            var pi = new RoofPlane(0, new Vector2d(0, 0), new Vector2d(10, 0), isVertical: false);
            var pj = new RoofPlane(1, new Vector2d(10, 0), new Vector2d(18, -3), isVertical: false);
            var pk = new RoofPlane(2, new Vector2d(25, 14), new Vector2d(5, 16), isVertical: false);
            var probe = new RoofPlane(3, new Vector2d(12, 2), new Vector2d(14, 18), isVertical: false);

            Assert.Equal(ExactSignResult.Negative, TryCreateEventTriple(pi, pj, pk, 512, out EventTriple eager, computeXY: true));
            Assert.True(eager.HasXY);

            Assert.Equal(ExactSignResult.Negative, TryCreateEventTriple(pi, pj, pk, 512, out EventTriple lazy, computeXY: false));
            Assert.False(lazy.HasXY);
            Assert.Equal(eager.TimeInterval.Lo, lazy.TimeInterval.Lo);
            Assert.Equal(eager.TimeInterval.Hi, lazy.TimeInterval.Hi);

            ComputeEventXY(lazy, out ExactInterval lx, out ExactInterval ly);
            Assert.Equal(eager.XInterval.Lo, lx.Lo);
            Assert.Equal(eager.XInterval.Hi, lx.Hi);
            Assert.Equal(eager.YInterval.Lo, ly.Lo);
            Assert.Equal(eager.YInterval.Hi, ly.Hi);

            Assert.Equal(EvaluatePlaneAtEvent(probe, eager, 512), EvaluatePlaneAtEvent(probe, lazy, 512));
            Assert.Equal(ExactSignResult.Positive, SameEventPointAtEqualTime(eager, lazy, 512));
            Assert.Equal(ExactSignResult.Zero, CompareEventPointsAlongEdge(eager, lazy, pk, 512));

            // Fused TryCreateSplitEventTriple agrees with TryCreateEventTriple and rejects out-of-window splits
            var pre = new SplitVertexPrecomp(pi, pj, -10.0, 40.0, -10.0, 30.0, 512);
            Assert.Equal(ExactSignResult.Negative, TryCreateSplitEventTriple(pre, pk, 0.0, 100.0, 512, out EventTriple splitEv));
            Assert.False(splitEv.HasXY);
            Assert.Equal(ExactSignResult.Zero, CompareEventTimes(eager, splitEv, 512));
            Assert.Equal(ExactSignResult.Positive, SameEventPointAtEqualTime(eager, splitEv, 512));

            // Out-of-window rejection when tMaxHi < exact time or tMinLo > exact time
            Assert.NotEqual(ExactSignResult.Negative, TryCreateSplitEventTriple(pre, pk, 0.0, eager.TimeInterval.Lo * 0.5, 512, out _));
            Assert.NotEqual(ExactSignResult.Negative, TryCreateSplitEventTriple(pre, pk, eager.TimeInterval.Hi * 2.0, 100.0, 512, out _));

            // Boundary soundness (kills M16): TryCreateSplitEventTriple must NEVER reject an event when
            // [tMinLo, tMaxHi] equals its own certified TimeInterval (including wide near-cancellation intervals).
            var rng = new Random(17);
            int checkedTriples = 0;
            for (int iter = 0; iter < 5000; ++iter) {
                var e = new RoofPlane[3];
                for (int k = 0; k < 3; ++k) {
                    Vector2d a, b;
                    do {
                        a = new Vector2d(rng.Next(13) - 6, rng.Next(13) - 6);
                        b = new Vector2d(rng.Next(13) - 6, rng.Next(13) - 6);
                    } while (a.x == b.x && a.y == b.y);
                    e[k] = new RoofPlane(k, a, b, isVertical: false);
                }
                if (TryCreateEventTriple(e[0], e[1], e[2], 512, out EventTriple et, computeXY: false) != ExactSignResult.Negative ||
                    !(et.TimeInterval.Lo >= 0.0) || !MathUtil.IsFinite(et.TimeInterval.Hi))
                    continue;
                checkedTriples++;
                var preR = new SplitVertexPrecomp(e[0], e[1]);
                Assert.Equal(ExactSignResult.Negative, TryCreateSplitEventTriple(preR, e[2], et.TimeInterval.Lo, et.TimeInterval.Hi, 512, out _));
            }
            Assert.True(checkedTriples > 500);
        }

        [Fact]
        public void Kernel_ComputeCornerRay_EnclosesConvexCollinearReflexAndNearParallelCorners()
        {
            // 1. 90-degree convex corner (0,10)->(0,0)->(10,0): exact origin (0,0), velocity (+1, +1)
            var pLeft = new RoofPlane(0, new Vector2d(0, 10), new Vector2d(0, 0), isVertical: false);
            var pBot = new RoofPlane(1, new Vector2d(0, 0), new Vector2d(10, 0), isVertical: false);
            CornerRay rConv = ComputeCornerRay(pLeft, pBot, 512);
            Assert.True(rConv.HasFiniteRay);
            Assert.Equal(0.0, rConv.X0.Lo); Assert.Equal(0.0, rConv.X0.Hi);
            Assert.Equal(0.0, rConv.Y0.Lo); Assert.Equal(0.0, rConv.Y0.Hi);
            Assert.True(rConv.Vx.Lo <= 1.0 && 1.0 <= rConv.Vx.Hi);
            Assert.True(rConv.Vy.Lo <= 1.0 && 1.0 <= rConv.Vy.Hi);

            // 2. 270-degree reflex corner (0,0)->(10,0)->(10,-10): exact origin (10,0), velocity (+1, +1)
            var pDown = new RoofPlane(2, new Vector2d(10, 0), new Vector2d(10, -10), isVertical: false);
            CornerRay rRefl = ComputeCornerRay(pBot, pDown, 512);
            Assert.True(rRefl.HasFiniteRay);
            Assert.Equal(10.0, rRefl.X0.Lo); Assert.Equal(10.0, rRefl.X0.Hi);
            Assert.Equal(0.0, rRefl.Y0.Lo); Assert.Equal(0.0, rRefl.Y0.Hi);
            Assert.True(rRefl.Vx.Lo <= 1.0 && 1.0 <= rRefl.Vx.Hi);
            Assert.True(rRefl.Vy.Lo <= 1.0 && 1.0 <= rRefl.Vy.Hi);

            // 3. Initial 180-degree collinear corner (vertical bisector at (10,0) perpendicular to (10,0)->(20,0)):
            //    exact origin (10,0), velocity (0, +1)
            var pBot2 = new RoofPlane(3, new Vector2d(10, 0), new Vector2d(20, 0), isVertical: false);
            var pVertInit = new RoofPlane(4, new Vector2d(10, 0), new Vector2d(20, 0), isVertical: true);
            CornerRay rColInit = ComputeCornerRay(pVertInit, pBot2, 512);
            Assert.True(rColInit.HasFiniteRay);
            Assert.Equal(10.0, rColInit.X0.Lo); Assert.Equal(10.0, rColInit.X0.Hi);
            Assert.Equal(0.0, rColInit.Y0.Lo); Assert.Equal(0.0, rColInit.Y0.Hi);
            Assert.True(rColInit.Vx.Lo <= 0.0 && 0.0 <= rColInit.Vx.Hi);
            Assert.True(rColInit.Vy.Lo <= 1.0 && 1.0 <= rColInit.Vy.Hi);

            // 4. Mid-propagation exact dyadic vertical plane x = 5 (A=1, B=0, C=-5, U=V=(0,0)) paired with
            //    origin-anchored pBot (0,0)->(10,0) where p1.U == p2.U == (0,0) (kills M13):
            //    must NOT falsely snap X0 to pBot.U = (0, 0); must enclose (5, 0) + t*(0, 1)!
            var pVertMid = new RoofPlane(5, ExactDyadic.Of(1.0), ExactDyadic.Zero, ExactDyadic.Of(-5.0));
            CornerRay rColMid = ComputeCornerRay(pVertMid, pBot, 512);
            Assert.True(rColMid.HasFiniteRay);
            Assert.True(rColMid.X0.Lo <= 5.0 && 5.0 <= rColMid.X0.Hi);
            Assert.True(rColMid.Y0.Lo <= 0.0 && 0.0 <= rColMid.Y0.Hi);
            Assert.True(rColMid.Vx.Lo <= 0.0 && 0.0 <= rColMid.Vx.Hi);
            Assert.True(rColMid.Vy.Lo <= 1.0 && 1.0 <= rColMid.Vy.Hi);

            // 5. Near-180-degree corner (1e-7 tilt) exercising wideD 128-bit tightening path
            var pNear = new RoofPlane(6, new Vector2d(10, 0), new Vector2d(20, -1e-7), isVertical: false);
            CornerRay rNear = ComputeCornerRay(pBot, pNear, 512);
            Assert.True(rNear.HasFiniteRay);
            Assert.Equal(10.0, rNear.X0.Lo); Assert.Equal(10.0, rNear.X0.Hi);
            Assert.True(rNear.Vy.Lo <= 1.0 && 1.0 <= rNear.Vy.Hi);

            // 6. Antiparallel pair returns HasFiniteRay == false (conservative: caller never rejects)
            var pAnti = new RoofPlane(7, new Vector2d(10, 4), new Vector2d(0, 4), isVertical: false);
            CornerRay rAnti = ComputeCornerRay(pBot, pAnti, 512);
            Assert.False(rAnti.HasFiniteRay);
        }

        [Fact]
        public void Kernel_CornerRayOfANearlyStraightCorner_IsTightAndRunsAlongBothPlanes()
        {
            // Nearly straight corners whose Det2 loses about half its digits in doubles, so the 128-bit path runs.
            var rng = new Random(5);
            for (int k = 0; k < 40; ++k) {
                double Rnd() { return rng.NextDouble() * 2 - 1; }
                var a = new Vector2d(Rnd(), Rnd());
                var b = new Vector2d(Rnd(), Rnd());
                var c = new Vector2d(2 * b.x - a.x + 1e-8 * Rnd(), 2 * b.y - a.y + 1e-8 * Rnd());
                var p = new RoofPlane(0, a, b, isVertical: false);
                var q = new RoofPlane(1, b, c, isVertical: false);
                Assert.True(Det2Interval(p, q).Hi - Det2Interval(p, q).Lo > 1e-10 * Math.Abs(Det2Interval(p, q).Lo));
                CornerRay ray = ComputeCornerRay(p, q, 512);
                Assert.True(ray.HasFiniteRay);
                double wide = Math.Max(ray.Vx.Hi - ray.Vx.Lo, ray.Vy.Hi - ray.Vy.Lo);
                Assert.True(wide >= 0.0 && wide < 1e-14, $"{k}: width {wide:R}");
                // A x + B y = L t - C on both planes, so A Vx + B Vy = L.
                foreach (RoofPlane r in new[] { p, q }) {
                    ExactInterval gap = r.iA * ray.Vx + r.iB * ray.Vy - r.iL;
                    Assert.True(gap.Lo <= 0.0 && gap.Hi >= 0.0, $"{k}: [{gap.Lo:R}, {gap.Hi:R}]");
                }
            }
        }

        [Fact]
        public void IdeaA_ConvexEdgeCornerChange_WakesRejectedSplit_KillsM11()
        {
            // Idea A corner-change wake-up trap (kills both M11 and M15):
            // Edge 0 = (0, 0) -> (20, 0) starts strictly between TWO CONVEX corners:
            //   - v0 = (0, 0): 90-degree convex corner moving at (+1, +1)
            //   - v1 = (20, 0): acute 18.4-degree convex corner into e_short = (20, 0) -> (17, 1) shrinking at v_x = -6.16.
            // Top reflex spike at (14.5, 7.5) hits edge 0's supporting line at t ~ 1.4, where v1's initial ray is at
            // x ~ 11.4 < 14.5, so A.2 certifies at t = 0 that (spike, edge 0) misses edge 0 and defers it.
            // At t = 0.675, a pure edge event collapses e_short, rewiring edge 0's right endpoint to (17, 1)->(28, 14)
            // (v_x = -0.46), so edge 0 still spans x = 14.5 at t ~ 1.4 and MUST wake the deferred split!
            // Disabling WakeDeferredSplitsForChangedEdges (mutant M11) causes the spike to miss edge 0 and fail with
            // TopologyInvariantFailed.
            GeneralPolygon2d poly = MakePoly(
                (0, 0),
                (20, 0),
                (17.0, 1.0),
                (28.0, 14.0),
                (28.0, 22.0),
                (18.5, 22.0),
                (14.5, 7.5),
                (10.5, 22.0),
                (0, 22.0));

            PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(poly);
            Assert.True(full.Ok, $"FullRoof failed: {full.FailureReason}");

            // Verify the top spike (edges 5 & 6) genuinely split edge 0
            bool edge0TouchesSpike = false;
            foreach (StraightSkeleton2dArc a in full.Skeleton.Arcs) {
                if ((a.LeftFace == 0 && (a.RightFace == 5 || a.RightFace == 6)) ||
                    (a.RightFace == 0 && (a.LeftFace == 5 || a.LeftFace == 6))) {
                    edge0TouchesSpike = true;
                    break;
                }
            }
            Assert.True(edge0TouchesSpike, "Expected woken top reflex spike to split edge 0 after e_short edge event.");

            AssertFullAndBevelClean(poly, bevelFraction: 0.35);

            // Subcase 2 (kills M15): e_next goes strictly vertical UP (17,1)->(17,22), so NO edge besides edge 0
            // approaches the downward spike -> at t = 0, edge 0 is deferred and v.SplitExhausted becomes true!
            // WakeDeferredSplitsForChangedEdges MUST directly push the woken split when v.SplitExhausted == true.
            GeneralPolygon2d exhaustedWakePoly = MakePoly(
                (0, 0),
                (20, 0),
                (17.0, 1.0),
                (17.0, 22.0),
                (16.5, 22.0),
                (13.5, 7.5),
                (10.5, 22.0),
                (0, 22.0));
            AssertFullAndBevelClean(exhaustedWakePoly, bevelFraction: 0.35);

            // Subcase 3: WakeDeferredSplitsForChangedEdges after a same-edge collinear reunion (sameEdgeMergeQueue):
            // an early central notch splits edge 0 into two fragments separated by a gap, then collapses and reunites
            // edge 0 into a single segment before a higher symmetric spike splits the reunited middle.
            GeneralPolygon2d reunitePoly = MakePoly(
                (0, 0), (20, 0), (20, 18), (12.5, 18), (10, 9.0), (7.5, 18), (0, 18));
            reunitePoly.AddHole(new Polygon2d(new[] {
                new Vector2d(9.5, 1.0), new Vector2d(10.0, 2.2), new Vector2d(10.5, 1.0)
            }), false, false);
            AssertFullAndBevelClean(reunitePoly, bevelFraction: 0.35);
        }

        // =========================================================================
        // #3451: Irrational Mid-Propagation Collinear Merges & #3594 Example B
        // =========================================================================

        static GeneralPolygon2d RotateOuterStart(GeneralPolygon2d poly, int shift)
        {
            int n = poly.Outer.VertexCount;
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i)
                pts[i] = poly.Outer[(i + shift) % n];
            var gp = new GeneralPolygon2d(new Polygon2d(pts));
            foreach (Polygon2d h in poly.Holes) {
                var hpts = new Vector2d[h.VertexCount];
                for (int i = 0; i < h.VertexCount; ++i) hpts[i] = h[i];
                gp.AddHole(new Polygon2d(hpts), bCheckContainment: false, bCheckOrientation: false);
            }
            return gp;
        }

        static GeneralPolygon2d MirrorPolygonX(GeneralPolygon2d poly)
        {
            Polygon2d MirrorRing(Polygon2d r)
            {
                int n = r.VertexCount;
                var pts = new Vector2d[n];
                // Negate x and reverse order so CCW stays CCW and CW holes stay CW
                for (int i = 0; i < n; ++i) {
                    Vector2d p = r[n - 1 - i];
                    pts[i] = new Vector2d(p.x == 0.0 ? 0.0 : -p.x, p.y);
                }
                return new Polygon2d(pts);
            }
            var gp = new GeneralPolygon2d(MirrorRing(poly.Outer));
            foreach (Polygon2d h in poly.Holes)
                gp.AddHole(MirrorRing(h), bCheckContainment: false, bCheckOrientation: false);
            return gp;
        }

        static string CanonicalEdgeKey(Vector2d u, Vector2d v)
        {
            double ux = u.x == 0.0 ? 0.0 : u.x, uy = u.y == 0.0 ? 0.0 : u.y;
            double vx = v.x == 0.0 ? 0.0 : v.x, vy = v.y == 0.0 ? 0.0 : v.y;
            return $"{BitConverter.DoubleToInt64Bits(ux):X16},{BitConverter.DoubleToInt64Bits(uy):X16}->{BitConverter.DoubleToInt64Bits(vx):X16},{BitConverter.DoubleToInt64Bits(vy):X16}";
        }

        static List<(double x, double y, double t)> CanonicalFaceBoundary(
            StraightSkeleton2dResult skel, StraightSkeleton2dFace face, bool unmirrorX)
        {
            int[] bn = face.BoundaryNodes;
            var pts = new List<(double x, double y, double t)>(bn.Length);
            for (int i = 0; i < bn.Length; ++i) {
                int idx = unmirrorX ? (bn.Length - 1 - i) : i;
                StraightSkeleton2dNode nd = skel.Nodes[bn[idx]];
                double x = unmirrorX ? (nd.Position.x == 0.0 ? 0.0 : -nd.Position.x) : (nd.Position.x == 0.0 ? 0.0 : nd.Position.x);
                double y = nd.Position.y == 0.0 ? 0.0 : nd.Position.y;
                double t = nd.Time == 0.0 ? 0.0 : nd.Time;
                pts.Add((x, y, t));
            }
            // Rotate so the lexicographically smallest (x, y, t) comes first
            int best = 0;
            for (int i = 1; i < pts.Count; ++i) {
                var a = pts[i];
                var b = pts[best];
                if (a.x < b.x || (a.x == b.x && (a.y < b.y || (a.y == b.y && a.t < b.t))))
                    best = i;
            }
            var rot = new List<(double x, double y, double t)>(pts.Count);
            for (int i = 0; i < pts.Count; ++i)
                rot.Add(pts[(best + i) % pts.Count]);
            return rot;
        }

        static Dictionary<string, List<(double x, double y, double t)>> BuildCanonicalFaceMap(
            GeneralPolygon2d poly, StraightSkeleton2dResult skel, bool unmirrorX)
        {
            var map = new Dictionary<string, List<(double x, double y, double t)>>(skel.Faces.Count);
            for (int f = 0; f < skel.Faces.Count; ++f) {
                StraightSkeleton2dFace face = skel.Faces[f];
                Polygon2d ring = face.RingIndex < 0 ? poly.Outer : poly.Holes[face.RingIndex];
                Vector2d u = ring[face.EdgeIndex];
                Vector2d v = ring[(face.EdgeIndex + 1) % ring.VertexCount];
                string key;
                if (unmirrorX) {
                    Vector2d mu = new Vector2d(v.x == 0.0 ? 0.0 : -v.x, v.y);
                    Vector2d mv = new Vector2d(u.x == 0.0 ? 0.0 : -u.x, u.y);
                    key = CanonicalEdgeKey(mu, mv);
                } else {
                    key = CanonicalEdgeKey(u, v);
                }
                map[key] = CanonicalFaceBoundary(skel, face, unmirrorX);
            }
            return map;
        }

        static void AssertFaceMapsEqual(
            Dictionary<string, List<(double x, double y, double t)>> expected,
            Dictionary<string, List<(double x, double y, double t)>> actual,
            string context)
        {
            Assert.Equal(expected.Count, actual.Count);
            foreach (var kv in expected) {
                Assert.True(actual.TryGetValue(kv.Key, out var actPts), $"{context}: missing face for edge {kv.Key}");
                Assert.Equal(kv.Value.Count, actPts.Count);
                for (int i = 0; i < kv.Value.Count; ++i) {
                    var e = kv.Value[i];
                    var a = actPts[i];
                    Assert.True(
                        BitConverter.DoubleToInt64Bits(e.x) == BitConverter.DoubleToInt64Bits(a.x) &&
                        BitConverter.DoubleToInt64Bits(e.y) == BitConverter.DoubleToInt64Bits(a.y) &&
                        BitConverter.DoubleToInt64Bits(e.t) == BitConverter.DoubleToInt64Bits(a.t),
                        $"{context}: face {kv.Key} vertex {i} mismatch: expected ({e.x:R},{e.y:R},{e.t:R}), actual ({a.x:R},{a.y:R},{a.t:R})");
                }
            }
        }

        static void AssertEveryStartCornerAndMirrorMatch(GeneralPolygon2d poly, double bevelFraction = 0.35, bool checkAllStarts = true)
        {
            PolygonRoofResult baseFull = PolygonRoofGenerator.GenerateFullRoof(poly);
            Assert.True(baseFull.Ok, $"Base FullRoof refused ({baseFull.Status}): {baseFull.FailureReason}");
            StraightSkeletonJudge.Verdict vBase = StraightSkeletonJudge.JudgeRoof(poly, baseFull, PolygonRoofMode.FullRoof, 0.0, 1.0);
            Assert.True(vBase.Passed, $"Base FullRoof judge failed: {vBase.Summary()}");
            var baseMap = BuildCanonicalFaceMap(poly, baseFull.Skeleton, unmirrorX: false);

            double bevelW = baseFull.Skeleton.MaxSkeletonTime * bevelFraction;
            PolygonRoofResult baseBevel = null;
            Dictionary<string, List<(double x, double y, double t)>> baseBevelMap = null;
            if (bevelW > 0.0) {
                baseBevel = PolygonRoofGenerator.GenerateBevel(poly, bevelW);
                Assert.True(baseBevel.Ok, $"Base Bevel refused ({baseBevel.Status}): {baseBevel.FailureReason}");
                StraightSkeletonJudge.Verdict vBv = StraightSkeletonJudge.JudgeRoof(poly, baseBevel, PolygonRoofMode.Bevel, bevelW, 1.0);
                Assert.True(vBv.Passed, $"Base Bevel judge failed: {vBv.Summary()}");
                baseBevelMap = BuildCanonicalFaceMap(poly, baseBevel.Skeleton, unmirrorX: false);
            }

            // Every outer start corner
            int n = poly.Outer.VertexCount;
            int step = checkAllStarts ? 1 : Math.Max(1, n / 4);
            for (int shift = step; shift < n; shift += step) {
                GeneralPolygon2d rot = RotateOuterStart(poly, shift);
                PolygonRoofResult rf = PolygonRoofGenerator.GenerateFullRoof(rot);
                Assert.True(rf.Ok, $"Start corner {shift} FullRoof refused ({rf.Status}): {rf.FailureReason}");
                StraightSkeletonJudge.Verdict vr = StraightSkeletonJudge.JudgeRoof(rot, rf, PolygonRoofMode.FullRoof, 0.0, 1.0);
                Assert.True(vr.Passed, $"Start corner {shift} FullRoof judge failed: {vr.Summary()}");
                AssertFaceMapsEqual(baseMap, BuildCanonicalFaceMap(rot, rf.Skeleton, unmirrorX: false), $"FullRoof shift={shift}");

                if (baseBevel != null) {
                    PolygonRoofResult rb = PolygonRoofGenerator.GenerateBevel(rot, bevelW);
                    Assert.True(rb.Ok, $"Start corner {shift} Bevel refused ({rb.Status}): {rb.FailureReason}");
                    StraightSkeletonJudge.Verdict vrb = StraightSkeletonJudge.JudgeRoof(rot, rb, PolygonRoofMode.Bevel, bevelW, 1.0);
                    Assert.True(vrb.Passed, $"Start corner {shift} Bevel judge failed: {vrb.Summary()}");
                    AssertFaceMapsEqual(baseBevelMap, BuildCanonicalFaceMap(rot, rb.Skeleton, unmirrorX: false), $"Bevel shift={shift}");
                }
            }

            // Mirrored copy
            GeneralPolygon2d mir = MirrorPolygonX(poly);
            PolygonRoofResult mf = PolygonRoofGenerator.GenerateFullRoof(mir);
            Assert.True(mf.Ok, $"Mirrored FullRoof refused ({mf.Status}): {mf.FailureReason}");
            StraightSkeletonJudge.Verdict vmf = StraightSkeletonJudge.JudgeRoof(mir, mf, PolygonRoofMode.FullRoof, 0.0, 1.0);
            Assert.True(vmf.Passed, $"Mirrored FullRoof judge failed: {vmf.Summary()}");
            AssertFaceMapsEqual(baseMap, BuildCanonicalFaceMap(mir, mf.Skeleton, unmirrorX: true), "FullRoof mirrorX");

            if (baseBevel != null) {
                PolygonRoofResult mb = PolygonRoofGenerator.GenerateBevel(mir, bevelW);
                Assert.True(mb.Ok, $"Mirrored Bevel refused ({mb.Status}): {mb.FailureReason}");
                StraightSkeletonJudge.Verdict vmb = StraightSkeletonJudge.JudgeRoof(mir, mb, PolygonRoofMode.Bevel, bevelW, 1.0);
                Assert.True(vmb.Passed, $"Mirrored Bevel judge failed: {vmb.Summary()}");
                AssertFaceMapsEqual(baseBevelMap, BuildCanonicalFaceMap(mir, mb.Skeleton, unmirrorX: true), "Bevel mirrorX");
            }
        }

        static void AssertPow2BitIdenticalRoof(GeneralPolygon2d poly, PolygonRoofMode mode, double bevelWidth, int k)
        {
            PolygonRoofResult r0 = mode == PolygonRoofMode.FullRoof
                ? PolygonRoofGenerator.GenerateFullRoof(poly)
                : PolygonRoofGenerator.GenerateBevel(poly, bevelWidth);
            Assert.True(r0.Ok, $"Base roof failed: {r0.FailureReason}");

            GeneralPolygon2d scaled = StraightSkeletonJudge.ScalePolygonPow2(poly, k);
            double scaledW = ExactPoint3.ScaleB(bevelWidth, k);
            PolygonRoofResult rk = mode == PolygonRoofMode.FullRoof
                ? PolygonRoofGenerator.GenerateFullRoof(scaled)
                : PolygonRoofGenerator.GenerateBevel(scaled, scaledW);
            Assert.True(rk.Ok, $"Scaled 2^{k} roof failed ({rk.Status}): {rk.FailureReason}");

            StraightSkeletonJudge.Verdict vk = StraightSkeletonJudge.JudgeRoof(scaled, rk, mode, scaledW, 1.0);
            Assert.True(vk.Passed, $"Scaled 2^{k} judge failed: {vk.Summary()}");

            Assert.Equal(r0.Skeleton.Nodes.Count, rk.Skeleton.Nodes.Count);
            Assert.Equal(r0.Skeleton.Arcs.Count, rk.Skeleton.Arcs.Count);
            Assert.Equal(r0.Skeleton.Faces.Count, rk.Skeleton.Faces.Count);
            for (int i = 0; i < r0.Skeleton.Nodes.Count; ++i) {
                StraightSkeleton2dNode a = r0.Skeleton.Nodes[i];
                StraightSkeleton2dNode b = rk.Skeleton.Nodes[i];
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(a.Position.x, k)), BitConverter.DoubleToInt64Bits(b.Position.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(a.Position.y, k)), BitConverter.DoubleToInt64Bits(b.Position.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(a.Time, k)), BitConverter.DoubleToInt64Bits(b.Time));
            }
            for (int i = 0; i < r0.Skeleton.Arcs.Count; ++i) {
                StraightSkeleton2dArc a = r0.Skeleton.Arcs[i];
                StraightSkeleton2dArc b = rk.Skeleton.Arcs[i];
                Assert.Equal(a.StartNode, b.StartNode);
                Assert.Equal(a.EndNode, b.EndNode);
                Assert.Equal(a.LeftFace, b.LeftFace);
                Assert.Equal(a.RightFace, b.RightFace);
                Assert.Equal(a.IsRidge, b.IsRidge);
                Assert.Equal(a.IsTruncationEdge, b.IsTruncationEdge);
            }
            Assert.Equal(r0.Mesh.VertexCount, rk.Mesh.VertexCount);
            Assert.Equal(r0.Mesh.TriangleCount, rk.Mesh.TriangleCount);
            foreach (int vid in r0.Mesh.VertexIndices()) {
                Vector3d a = r0.Mesh.GetVertex(vid);
                Vector3d b = rk.Mesh.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(a.x, k)), BitConverter.DoubleToInt64Bits(b.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(a.y, k)), BitConverter.DoubleToInt64Bits(b.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(a.z, k)), BitConverter.DoubleToInt64Bits(b.z));
            }
            foreach (int tid in r0.Mesh.TriangleIndices()) {
                Assert.Equal(r0.Mesh.GetTriangle(tid), rk.Mesh.GetTriangle(tid));
                Assert.Equal(r0.Mesh.GetTriangleGroup(tid), rk.Mesh.GetTriangleGroup(tid));
            }
        }

        [Fact]
        public void IrrationalCollinearMerge_OuterPocket_FullBevelStartCornersMirrorAndExtremePow2()
        {
            // Asymmetric outward triangular pocket on bottom wall y = 0:
            //   left pocket wall (8,0)->(9,-2) has length sqrt(5), right pocket wall (9,-2)->(12,0) has length sqrt(13).
            // Pocket closes at t_merge = 8 / (sqrt(5) + sqrt(13) - 4) ~ 4.344 at irrational x* ~ 10.685 in Q(sqrt(5), sqrt(13))
            // where e0=[0,8] and e3=[12,20] merge, strictly below the ridge at t = 7.
            GeneralPolygon2d poly = MakePoly(
                (0, 0), (8, 0), (9, -2), (12, 0), (20, 0),
                (20, 14), (0, 14));

            AssertFullAndBevelClean(poly, bevelFraction: 0.80);
            AssertEveryStartCornerAndMirrorMatch(poly, bevelFraction: 0.80, checkAllStarts: true);

            // Bevel at t = 5.5 > t_merge ~ 4.344 cuts across the vertical chord into the flat-top truncation loop (kills M19)
            PolygonRoofResult bevelMid = PolygonRoofGenerator.GenerateBevel(poly, 5.5);
            Assert.True(bevelMid.Ok, $"Mid Bevel refused ({bevelMid.Status}): {bevelMid.FailureReason}");
            Assert.True(StraightSkeletonJudge.JudgeRoof(poly, bevelMid, PolygonRoofMode.Bevel, 5.5, 1.0).Passed);

            // Extreme 2^k bit-identity including k = -600 and k = +600 (both FullRoof and Bevel with irrational cut)
            foreach (int k in new[] { -600, -10, 10, 600 }) {
                AssertPow2BitIdenticalRoof(poly, PolygonRoofMode.FullRoof, 0.0, k);
                AssertPow2BitIdenticalRoof(poly, PolygonRoofMode.Bevel, 5.5, k);
            }

            // Reuse check: repeated runs yield bit-identical results
            StraightSkeleton2dResult s1 = StraightSkeleton2d.Compute(poly);
            StraightSkeleton2dResult s2 = StraightSkeleton2d.Compute(poly);
            Assert.True(s1.Ok && s2.Ok);
            Assert.Equal(s1.Nodes.Count, s2.Nodes.Count);
            Assert.Equal(s1.Arcs.Count, s2.Arcs.Count);
            for (int i = 0; i < s1.Nodes.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(s1.Nodes[i].Position.x), BitConverter.DoubleToInt64Bits(s2.Nodes[i].Position.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(s1.Nodes[i].Position.y), BitConverter.DoubleToInt64Bits(s2.Nodes[i].Position.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(s1.Nodes[i].Time), BitConverter.DoubleToInt64Bits(s2.Nodes[i].Time));
            }
        }

        [Fact]
        public void IrrationalCollinearMerge_TiltedWall_OuterWithHole_AndHoleWithHole()
        {
            // 1. Non-axis-aligned (tilted 3-4-5 slope) wall with asymmetric irrational outward pocket:
            //    Apply exact dyadic integer rotation (4x - 3y, 3x + 4y) to the outward pocket shape so the collinear
            //    supporting line is 3x - 4y = 0 (non-axis-aligned) and the pocket closes at irrational sigma*.
            (double x, double y) Tilt(double u, double v) => (4.0 * u - 3.0 * v, 3.0 * u + 4.0 * v);
            GeneralPolygon2d tilted = MakePoly(
                Tilt(0, 0), Tilt(8, 0), Tilt(9, -2), Tilt(12, 0), Tilt(20, 0),
                Tilt(20, 14), Tilt(0, 14));
            AssertFullAndBevelClean(tilted, bevelFraction: 0.80);
            AssertEveryStartCornerAndMirrorMatch(tilted, bevelFraction: 0.80, checkAllStarts: true);

            // 2. Outer-with-hole irrational collinear merge:
            //    An outer ledge on y = 10 (interior above y = 10) merges with the top edge of a CW hole
            //    also lying on y = 10 across an asymmetric irrational gap (sqrt(17) vs 2*sqrt(5), t_merge ~ 1.67).
            GeneralPolygon2d outerWithHole = MakePoly(
                (0, 10), (8, 10), (9, 6), (8, 0), (26, 0), (26, 24), (0, 24));
            outerWithHole.AddHole(MakeRing((12, 10), (20, 10), (20, 6), (14, 6)), bCheckContainment: false, bCheckOrientation: false);
            AssertFullAndBevelClean(outerWithHole, bevelFraction: 0.50);
            AssertEveryStartCornerAndMirrorMatch(outerWithHole, bevelFraction: 0.50, checkAllStarts: true);

            // 3. Hole-with-hole irrational collinear merge (as in Thingi10K 267663):
            //    Two CW holes whose top edges both lie on y = 6 (outward normal +y) separated by an
            //    asymmetric irrational pocket (sqrt(10) vs 1.5*sqrt(5), t_merge ~ 1.50).
            GeneralPolygon2d holeWithHole = MakePoly((0, 0), (30, 0), (30, 24), (0, 24));
            holeWithHole.AddHole(MakeRing((3, 6), (11, 6), (10, 3), (3, 3)), bCheckContainment: false, bCheckOrientation: false);
            holeWithHole.AddHole(MakeRing((14, 6), (25, 6), (25, 3), (12.5, 3)), bCheckContainment: false, bCheckOrientation: false);
            AssertFullAndBevelClean(holeWithHole, bevelFraction: 0.50);
            AssertEveryStartCornerAndMirrorMatch(holeWithHole, bevelFraction: 0.50, checkAllStarts: true);
        }

        [Fact]
        public void IrrationalCollinearMerge_ThreeChainedEdges_SharedHorizontalAndSlopedArcs_KillsM20()
        {
            // 1. Three collinear edges on y = 0 separated by TWO asymmetric outward irrational pockets;
            //    both vertical cuts hit the SAME horizontal top ridge (in FullRoof) and SAME truncation edge (in Bevel).
            //    Reversing multi-hit sort order along the shared arc (M20) breaks face ordering (J2/J6).
            GeneralPolygon2d threeHoriz = MakePoly(
                (0, 0), (6, 0), (7, -2), (10, 0), (16, 0), (17.5, -2), (21, 0), (28, 0),
                (28, 16), (0, 16));
            AssertFullAndBevelClean(threeHoriz, bevelFraction: 0.75);
            AssertEveryStartCornerAndMirrorMatch(threeHoriz, bevelFraction: 0.75, checkAllStarts: true);

            // 2. Same 3 chained collinear bottom edges with a SLOPED top roof wall (28, 15) -> (0, 21),
            //    so both vertical cuts hit the SAME non-horizontal bisector arc at distinct times (exercises
            //    CompareCutHitTimes sorting on non-horizontal arcs and kills M20 on the sloped branch).
            GeneralPolygon2d threeSloped = MakePoly(
                (0, 0), (6, 0), (7, -2), (10, 0), (16, 0), (17.5, -2), (21, 0), (28, 0),
                (28, 15), (0, 21));
            AssertFullAndBevelClean(threeSloped, bevelFraction: 0.75);
            AssertEveryStartCornerAndMirrorMatch(threeSloped, bevelFraction: 0.75, checkAllStarts: true);
        }

        [Fact]
        public void IrrationalCollinearMerge_OppositeCoincidentRidgeHits_AndMirroredSpikesTipToTipAboveMergedEdge()
        {
            // 1. Symmetric top and bottom walls each with an identical outward irrational pocket at the same x* ~ 10.685:
            //    both opposite vertical cuts hit the central horizontal ridge y = 7 at the EXACT same irrational point
            //    (exercises cmpPrev == Zero hit deduplication with zero orphan nodes; equivalent, see step 2b).
            GeneralPolygon2d oppCoincident = MakePoly(
                (0, 0), (8, 0), (9, -2), (12, 0), (20, 0),
                (20, 14), (12, 14), (9, 16), (8, 14), (0, 14));
            AssertFullAndBevelClean(oppCoincident, bevelFraction: 0.80);
            AssertEveryStartCornerAndMirrorMatch(oppCoincident, bevelFraction: 0.80, checkAllStarts: true);

            // 2. Two mirrored spikes meeting tip-to-tip directly above a merged irrational collinear edge:
            //    Bottom wall has outward irrational pocket (-1,0)->(-0.75,-1)->(0.5,0) closing at t_merge ~ 1.325.
            //    Above y = 0, two symmetric side spikes from x = +-14 meet tip-to-tip at t_tip ~ 3.64 > t_merge.
            GeneralPolygon2d mirroredSpikes = MakePoly(
                (-14, 0), (-1, 0), (-0.75, -1), (0.5, 0), (14, 0),
                (14, 6), (8, 9), (14, 13), (14, 22),
                (-14, 22), (-14, 13), (-8, 9), (-14, 6));
            AssertFullAndBevelClean(mirroredSpikes, bevelFraction: 0.65);
            AssertEveryStartCornerAndMirrorMatch(mirroredSpikes, bevelFraction: 0.65, checkAllStarts: true);

            // 3. Variant with deeper pocket and closer side spikes meeting above the merged wall
            GeneralPolygon2d mirroredSpikesClose = MakePoly(
                (-12, 0), (-2, 0), (-1.5, -1), (0.5, 0), (12, 0),
                (12, 5), (6, 8), (12, 11), (12, 18),
                (-12, 18), (-12, 11), (-6, 8), (-12, 5));
            AssertFullAndBevelClean(mirroredSpikesClose, bevelFraction: 0.65);
            AssertEveryStartCornerAndMirrorMatch(mirroredSpikesClose, bevelFraction: 0.65, checkAllStarts: true);
        }

        [Fact]
        public void Issue3594_ExampleB_SymmetricTrapezoid_AndMultiClassExactRationalRounding_KillsM17()
        {
            // Issue #3594 Example B: exact y lies halfway between two binary64 doubles while numerator and denominator
            // carry >= 2 square classes with a common rational ratio (handled by TryCancelExactRationalRatio).
            GeneralPolygon2d exampleB = MakePoly(
                (-1.0, 0.006),
                (-1.0, 0.024),
                (-1.625, 0.02),
                (-1.625, 0.01));

            AssertFullAndBevelClean(exampleB, bevelFraction: 0.35);
            AssertEveryStartCornerAndMirrorMatch(exampleB, bevelFraction: 0.35, checkAllStarts: true);
            foreach (int k in new[] { -600, -10, 10, 600 })
                AssertPow2BitIdenticalRoof(exampleB, PolygonRoofMode.FullRoof, 0.0, k);

            // Direct kernel check (kills M17): exact binary64 midpoint (2^53 + 1) / 2^54 multiplied by a 2-class
            // irrational sum (sqrt(2) + sqrt(3)) in numerator and denominator. Adaptive interval refinement cannot
            // bracket an exact binary64 midpoint at any finite precision; only multi-class cancellation decides it.
            BigInteger midNum = (BigInteger.One << 53) + BigInteger.One;
            ExactDyadic midDy = new ExactDyadic(midNum, -54);
            var numTerms = new[] {
                new RadicalTerm(midDy, new BigInteger(2)),
                new RadicalTerm(midDy, new BigInteger(3))
            };
            var denTerms = new[] {
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(2)),
                new RadicalTerm(ExactDyadic.Of(1.0), new BigInteger(3))
            };
            bool ok = TryRoundRadicalRatioToDouble(numTerms, 2, denTerms, 2, 0.0, 0, 0, 256, out double rounded);
            Assert.True(ok, "Multi-class exact rational binary64 midpoint must round cleanly via TryCancelExactRationalRatio.");
            // (2^53 + 1) / 2^54 = 0.5 + 2^-54 ties to even -> 0.5
            Assert.Equal(0.5, rounded);
        }

        [Fact]
        public void IdeaA_CollinearMergeWakeup_ExactTimeTie_KillsM21()
        {
            // Exercises BOTH:
            //   (1) exact-time wake-up tie branch in WakeDeferredSplitsForChangedEdges (kills M21):
            //       cmpCur == ExactSignResult.Zero && edgeId <= v.SplitCursorEdgeId
            //   (2) Idea A.1 birth-slab endpoint lookup for a merged collinear edge carrying an initial input vertex
            //       from the absorbed edge e3 != e0 (kills M24 / unseen:139765 regression).
            // Construction:
            // - Edge 0 = (0,0)->(8,0) and Edge 3 = (9.5,0)->(22,0) lie on the exact same plane y = t (0 < 3).
            // - Asymmetric outward irrational pocket (8,0)->(8.25,-1)->(9.5,0) closes at t_merge ~ 1.325, unifying
            //   Edge 3 into Edge 0 (with initial endpoint (22, 0) still having HasBirthEvent == false).
            // - Downward reflex spike v at (15, 14) sits strictly over Edge 3 (outside Edge 0's initial [0, 8]):
            //   at t = 0, Idea A certifies (v, Edge 0) misses Edge 0 and parks it in DeferredSplits[0], while
            //   (v, Edge 3) hits at exact time t_hit ~ 2.733 > t_merge and sets v.SplitCursor = (t_hit, Edge 3).
            // - When Edge 0 absorbs Edge 3 at t_merge, Edge 3 dies and WakeDeferredSplitsForChangedEdges wakes (v, Edge 0)
            //   with cmpCur == Zero and 0 <= 3. Without the tie branch (M21), (v, Edge 0) is skipped by the cursor;
            //   without the A.1 endpoint lookup (M24), (v, Edge 0) is falsely re-parked against s(V_0) = 64.
            GeneralPolygon2d poly = MakePoly(
                (0, 0),
                (8, 0),
                (8.25, -1),
                (9.5, 0),
                (22, 0),
                (22, 22),
                (17, 22),
                (15, 14),
                (13, 22),
                (0, 22));

            PolygonRoofResult full = PolygonRoofGenerator.GenerateFullRoof(poly);
            Assert.True(full.Ok, $"FullRoof failed ({full.Status}): {full.FailureReason}");
            StraightSkeletonJudge.Verdict vFull = StraightSkeletonJudge.JudgeRoof(poly, full, PolygonRoofMode.FullRoof, 0.0, 1.0);
            Assert.True(vFull.Passed, $"FullRoof judge failed: {vFull.Summary()}");

            // Confirm the downward spike (edges 6 & 7) actually split the merged bottom wall (edge 3 after Phase 3b relabeling)
            bool spikeHitBottom = false;
            foreach (StraightSkeleton2dArc a in full.Skeleton.Arcs) {
                if (((a.LeftFace == 0 || a.LeftFace == 3) && (a.RightFace == 6 || a.RightFace == 7)) ||
                    ((a.RightFace == 0 || a.RightFace == 3) && (a.LeftFace == 6 || a.LeftFace == 7))) {
                    spikeHitBottom = true;
                    break;
                }
            }
            Assert.True(spikeHitBottom, "Expected woken reflex spike to split the merged bottom wall.");

            AssertFullAndBevelClean(poly, bevelFraction: 0.45);
            AssertEveryStartCornerAndMirrorMatch(poly, bevelFraction: 0.45, checkAllStarts: true);
        }

        [Fact]
        public void Kernel_DeferredCollinearCutPredicates_KillsM18()
        {
            // Direct exact kernel checks for #3451 deferred collinear cut predicates:
            // Bottom edge e0 on y = 0, outward irrational pocket walls e1 = (8,0)->(9,-2) (sqrt(5)) and
            // e2 = (9,-2)->(12,0) (sqrt(13)) meeting e0 at irrational cutEvent (x* ~ 10.685, y* = t* ~ 4.344).
            var pts = new[] {
                new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(9, -2),
                new Vector2d(12, 0), new Vector2d(20, 0), new Vector2d(20, 14), new Vector2d(0, 14)
            };
            Assert.True(TryBuildFrame(pts, out NormalizedFrame frame, out _));
            Vector2d N(double x, double y) => frame.ToNormalized(new Vector2d(x, y));

            var pBot = new RoofPlane(0, N(0, 0), N(8, 0), isVertical: false);
            var pL = new RoofPlane(1, N(8, 0), N(9, -2), isVertical: false);
            var pR = new RoofPlane(2, N(9, -2), N(12, 0), isVertical: false);
            var pTop = new RoofPlane(3, N(20, 14), N(0, 14), isVertical: false);
            var pLowTop = new RoofPlane(4, N(20, 6), N(0, 6), isVertical: false);      // ridge at y = 3 < t* ~ 4.344
            var pSlope = new RoofPlane(5, N(20, 12), N(0, 18), isVertical: false);    // sloped roof above t*

            Assert.NotEqual(ExactSignResult.Zero, TryCreateEventTriple(pBot, pL, pR, 512, out EventTriple cutEv, computeXY: true));

            // 1. Future-time guard (kills M18): a plane intersecting pBot at sigma* with t_hit <= t(cutEv) MUST be rejected
            Assert.False(TryCreateCutHitOnArc(cutEv, pBot, pLowTop, isTruncation: false, 0.0, 512, out _, out bool undecLow));
            Assert.False(undecLow);
            Assert.False(TryCreateCutHitOnArc(cutEv, pBot, pL, isTruncation: false, 0.0, 512, out _, out bool undecEq));
            Assert.False(undecEq);

            // Truncation at t <= t(cutEv) rejected; truncation at t = 5.5 > t(cutEv) accepted
            double tLowNorm = frame.ScaleTimeToNormalized(3.0);
            double tMidNorm = frame.ScaleTimeToNormalized(5.5);
            Assert.False(TryCreateCutHitOnArc(cutEv, pBot, null, isTruncation: true, tLowNorm, 512, out _, out _));
            Assert.True(TryCreateCutHitOnArc(cutEv, pBot, null, isTruncation: true, tMidNorm, 512, out CutHitExact hitTrunc, out _));

            // 2. Valid hits above t(cutEv): pTop (ridge at y = 7) and pSlope (sloped arc strictly above y = 7 at x* ~ 10.685)
            Assert.True(TryCreateCutHitOnArc(cutEv, pBot, pTop, isTruncation: false, 0.0, 512, out CutHitExact hitTop, out _));
            Assert.True(TryCreateCutHitOnArc(cutEv, pBot, pSlope, isTruncation: false, 0.0, 512, out CutHitExact hitSlope, out _));

            // Ordering: hitTrunc (t=5.5) < hitTop (t=7.0) < hitSlope (t~7.35)
            Assert.Equal(ExactSignResult.Negative, CompareCutHitTimes(hitTrunc, hitTop, 512));
            Assert.Equal(ExactSignResult.Positive, CompareCutHitTimes(hitTop, hitTrunc, 512));
            Assert.Equal(ExactSignResult.Negative, CompareCutHitTimes(hitTop, hitSlope, 512));
            Assert.Equal(ExactSignResult.Positive, CompareCutHitTimes(hitSlope, hitTop, 512));
            Assert.Equal(ExactSignResult.Zero, CompareCutHitTimes(hitTop, hitTop, 512));

            // 3. Single-rounding world coordinates satisfy exact plane equations to <= 2 ulp
            Assert.True(TryRoundEventPosition(cutEv, frame, 512, out Vector2d cutPos, out double cutTime));
            Assert.True(TryRoundCutHitPosition(hitTop, frame, 0.0, 512, out Vector2d topPos, out double topTime));
            Assert.Equal(7.0, topTime);
            Assert.Equal(7.0, topPos.y);
            Assert.True(Math.Abs(topPos.x - cutPos.x) <= 2.0 * StraightSkeletonJudge.DoubleUlp(16.0));

            Assert.True(TryRoundCutHitPosition(hitTrunc, frame, 5.5, 512, out Vector2d truncPos, out double truncTime));
            Assert.Equal(5.5, truncTime);
            Assert.Equal(5.5, truncPos.y);
            Assert.True(Math.Abs(truncPos.x - cutPos.x) <= 2.0 * StraightSkeletonJudge.DoubleUlp(16.0));

            // 4. CompareExactNodeAlongEdge for Input nodes left/right of x* ~ 10.685
            Assert.Equal(ExactSignResult.Negative, CompareExactNodeAlongEdge(ExactNodeRef.FromInput(N(8, 0)), cutEv, pBot, 512));
            Assert.Equal(ExactSignResult.Positive, CompareExactNodeAlongEdge(ExactNodeRef.FromInput(N(12, 0)), cutEv, pBot, 512));
            Assert.Equal(ExactSignResult.Zero, CompareExactNodeAlongEdge(ExactNodeRef.FromEvent(cutEv), cutEv, pBot, 512));
        }

        [Fact]
        public void IrrationalCollinearMerge_CutEndsInExistingNode()
        {
            // The two pockets lie opposite each other, so the cut meets the end node of an existing arc
            // instead of the inside of an arc.
            GeneralPolygon2d poly = MakePoly(
                (0, 0), (6, 6), (10, 4), (8, 8), (14, 14),
                (-5, 33), (-11, 27), (-15, 29), (-13, 25), (-19, 19));
            AssertFullAndBevelClean(poly, bevelFraction: 0.5);
            AssertEveryStartCornerAndMirrorMatch(poly, bevelFraction: 0.5, checkAllStarts: true);
        }

        /// <summary>Lines through nearly coinciding points (coordinates times 2^-46): the interval filters cannot decide.</summary>
        static RoofPlane[] NearTiePlanes(out NormalizedFrame frame, out Vector2d[] normalized, params long[] c)
        {
            var pts = new Vector2d[c.Length / 2];
            for (int i = 0; i < pts.Length; ++i)
                pts[i] = new Vector2d(ExactPoint3.ScaleB(c[2 * i], -46), ExactPoint3.ScaleB(c[2 * i + 1], -46));
            Assert.True(TryBuildFrame(pts, out frame, out _));
            normalized = new Vector2d[pts.Length];
            for (int i = 0; i < pts.Length; ++i) normalized[i] = frame.ToNormalized(pts[i]);
            var planes = new RoofPlane[pts.Length / 2];
            for (int i = 0; i < planes.Length; ++i)
                planes[i] = new RoofPlane(i, normalized[2 * i], normalized[2 * i + 1], isVertical: false);
            return planes;
        }

        static EventTriple NearTieEvent(RoofPlane[] p, int i, int j, int k)
        {
            ExactSignResult s = TryCreateEventTriple(p[i], p[j], p[k], 4096, out EventTriple ev, computeXY: true);
            Assert.True(s == ExactSignResult.Positive || s == ExactSignResult.Negative);
            return ev;
        }

        static CutHitExact NearTieHit(RoofPlane[] p, in EventTriple ev, int edge, int other)
        {
            Assert.True(TryCreateCutHitOnArc(ev, p[edge], p[other], isTruncation: false, 0.0, 4096, out CutHitExact hit, out _));
            return hit;
        }

        [Fact]
        public void Kernel_CollinearCutPredicates_ExactStageDecidesNearTies()
        {
            // Expected signs come from a separate 1400-bit integer reference.
            const ExactSignResult Neg = ExactSignResult.Negative, Pos = ExactSignResult.Positive;

            // the hit is not later than the merge
            RoofPlane[] p = NearTiePlanes(out NormalizedFrame f, out Vector2d[] n,
                17592186043675, -105553116267077, 35184372089244, -52776558133831,
                -52776558134050, -105553116265509, -363, 52776558133356,
                70368744178206, -105553116266133, 87960930221219, -139,
                17592186043869, 52776558132521, 35184372089520, 450,
                -78, -52776558133365, -87960930221233, -105553116265673);
            Assert.False(TryCreateCutHitOnArc(NearTieEvent(p, 0, 2, 3), p[0], p[1], false, 0.0, 4096, out _, out bool undecidable));
            Assert.False(undecidable);
            // two hits of different merges
            Assert.Equal(Neg, CompareCutHitTimes(
                NearTieHit(p, NearTieEvent(p, 0, 1, 4), 4, 2), NearTieHit(p, NearTieEvent(p, 1, 3, 4), 1, 0), 4096));

            // hit against event
            p = NearTiePlanes(out f, out n,
                35184372088367, 17592186044975, -17592186044512, -17592186043967,
                -105553116266983, -52776558132900, -70368744178341, -52776558132512,
                -17592186043845, -96, 52776558132903, 239,
                52776558133090, 17592186043527, -105553116265645, -898,
                105553116267422, 657, -308, 52776558133379);
            Assert.Equal(Neg, CompareCutHitToNodeTime(
                NearTieHit(p, NearTieEvent(p, 1, 2, 4), 1, 0), ExactNodeRef.FromEvent(NearTieEvent(p, 0, 1, 2)), 4096));
            Assert.Equal(Neg, CompareCutHitToNodeTime(
                NearTieHit(p, NearTieEvent(p, 1, 2, 4), 1, 3), ExactNodeRef.FromEvent(NearTieEvent(p, 1, 2, 3)), 4096));
            Assert.Equal(Pos, CompareCutHitToNodeTime(
                NearTieHit(p, NearTieEvent(p, 0, 2, 4), 2, 1), ExactNodeRef.FromEvent(NearTieEvent(p, 0, 1, 2)), 4096));

            // two hits of one merge
            p = NearTiePlanes(out f, out n,
                105553116265837, 70368744178316, 70368744178517, -69,
                -52776558134031, 70368744177840, 52776558133600, -17592186045359,
                -70368744177021, 87960930221371, -140737488355406, 52776558134051,
                -545, 52776558132541, -17592186043903, 17592186043936,
                87960930221126, 52776558132716, 17592186042741, 17592186045396);
            EventTriple merge = NearTieEvent(p, 0, 1, 3);
            Assert.Equal(Neg, CompareCutHitTimes(NearTieHit(p, merge, 3, 4), NearTieHit(p, merge, 3, 2), 4096));

            // input vertex along the wall
            p = NearTiePlanes(out f, out n,
                35184372089539, 35184372088079, 87960930221622, 35184372089319,
                105553116266951, -17592186045320, 105553116267429, -17592186043515,
                -105553116267359, 52776558132355, 35184372089294, 52776558133333,
                -17592186044512, -27, 87960930221506, 35184372087900,
                17592186044765, -70368744177317, 70368744177345, -70368744177816);
            Assert.Equal(Neg, CompareExactNodeAlongEdge(ExactNodeRef.FromInput(n[4]), NearTieEvent(p, 0, 2, 4), p[0], 4096));

            // truncation vertex along the wall, against an event and against another truncation vertex
            p = NearTiePlanes(out f, out n,
                -938, -17592186044584, 87960930221878, 70368744177907,
                52776558133398, -35184372089520, -35184372089093, 52776558133296,
                17592186045200, 52776558133905, -87960930222850, -52776558132901,
                -87960930222999, 70368744177795, -183, 158329674400286,
                -17592186043904, -17592186043622, 35184372089189, -35184372089008);
            double t = f.ScaleTimeToNormalized(0.02485949780096996);
            Assert.Equal(Pos, CompareExactNodeAlongEdge(
                ExactNodeRef.FromTruncation(p[2], p[3], t), NearTieEvent(p, 1, 2, 3), p[1], 4096));
            Assert.Equal(Pos, CompareExactNodesAlongEdge(
                ExactNodeRef.FromTruncation(p[2], p[3], t), ExactNodeRef.FromTruncation(p[2], p[4], t), p[1], 4096));

            // the merge point lies on its own three planes: a hit there is never later than the merge
            for (int i = 0; i < 5; ++i)
                for (int j = i + 1; j < 5; ++j)
                    for (int k = j + 1; k < 5; ++k) {
                        if (TryCreateEventTriple(p[i], p[j], p[k], 4096, out EventTriple ev, computeXY: true) == ExactSignResult.Zero) continue;
                        foreach ((int a, int b) in new[] { (i, j), (j, i), (i, k), (k, i), (j, k), (k, j) }) {
                            Assert.False(TryCreateCutHitOnArc(ev, p[a], p[b], false, 0.0, 4096, out _, out undecidable));
                            Assert.False(undecidable);
                        }
                    }
        }

        [Fact]
        public void Kernel_RationalCancellation_NeedsTheSameRatioInEveryRadicalClass()
        {
            var half = new ExactDyadic((BigInteger.One << 53) + BigInteger.One, -54);   // midpoint of 0.5 and its successor
            ExactDyadic above = half + new ExactDyadic(BigInteger.One, -300);
            ExactDyadic one = ExactDyadic.Of(1.0);
            RadicalTerm[] den = { new RadicalTerm(one, new BigInteger(2)), new RadicalTerm(one, new BigInteger(3)) };

            // a different ratio in the second class: just above the midpoint, so it rounds up
            RadicalTerm[] num = { new RadicalTerm(half, new BigInteger(2)), new RadicalTerm(above, new BigInteger(3)) };
            Assert.True(TryRoundRadicalRatioToDouble(num, 2, den, 2, 0.0, 0, 0, 4096, out double r));
            Assert.Equal(0.5 + ExactPoint3.ScaleB(1.0, -53), r);

            // sqrt(2 P^2) / sqrt(2) = P for a large prime P that the square extraction does not find: P * u is a midpoint again
            BigInteger prime = 1000003, u = (BigInteger.One << 34) + 1, mid = prime * u;
            var c = new ExactDyadic(u, -54);
            num = new[] { new RadicalTerm(c, 2 * prime * prime), new RadicalTerm(c, 3 * prime * prime) };
            Assert.True(TryRoundRadicalRatioToDouble(num, 2, den, 2, 0.0, 0, 0, 4096, out r));
            BigInteger even = mid >> 1;
            if (!even.IsEven) even += 1;
            Assert.Equal(ExactPoint3.ScaleB((double)even, -53), r);
        }

        // =========================================================================
        // #3594: several exact nodes closer together than doubles resolve
        // =========================================================================

        static readonly Dictionary<string, (double Slope, double[] Xy)> RoundingCases = new Dictionary<string, (double, double[])> {
            // a rectangle with a point halfway along one side, typed in decimals
            ["midside"] = (1.0, new double[] { 0, 0.1, 1, 0.1, 1, 0.2, 1, 0.3, 0, 0.3 }),
            ["notch"] = (1.0, new double[] { 1, 0, 2, 2, 3, 0, 3, 5, 2, 3.5, 1.002, 4.997 }),
            // very flat: needs joined nodes and, for the roof mesh, slivers that are true geometry
            ["flat"] = (1.0, new double[] { -8, 6.000000000000001E-05, -12, 9E-05, -22, 4E-05, -14, -2E-05, -17, -6.000000000000001E-05,
                -8, -0.00019, -2, 0.00014000000000000001 }),
            // a chapel nave with a round end computed with sine and cosine
            ["apse"] = (1.35, new double[] { -4.96, -2.96, 3.021064399613983, -2.96, 4.482822094432806, -2.568323206143317,
                5.568323206143316, -1.4828220944328065, 5.965644188865613, -3.8077870446943896E-17, 5.568323206143317, 1.482822094432806,
                4.482822094432806, 2.568323206143317, 3.021064399613983, 2.96, -4.96, 2.96 }),
            // a star whose skeleton is valid as rounded, but whose roof mesh is not
            ["star"] = (1.0, new double[] { 1, 0, 0.5644645364795682, 0.2718317939855164, 0.6234898018587336, 0.7818314824680298, 0.1394112275322875, 0.6108004967273837, -0.22252093395631434, 0.9749279121818236, -0.39062157921759066, 0.48982396737402867, -0.900968867902419, 0.43388373911755823, -0.6265083695885298, 7.672514694556201E-17, -0.9009688679024191, -0.433883739117558, -0.3906215792175908, -0.48982396737402856, -0.2225209339563146, -0.9749279121818236, 0.1394112275322868, -0.6108004967273839, 0.6234898018587334, -0.7818314824680299, 0.5644645364795683, -0.271831793985516 }),
            // a tilted grid shape far from the origin whose joined arcs fall by an ulp until the next join
            ["farGrid"] = (0.7, new double[] { 100001.28000778415, -300000.70104085095, 100000.63003802602, -300000.6979417615, 100000.92284104139, -300000.1176515884, 100000.42294326372, -300000.53307005536, 100000.27424005326, -299999.90033184254, 100000.15832198196, -300000.5398889483, 99999.6376924305, -300000.1507679376, 99999.95999341941, -300000.7152078045, 99999.31104588024, -300000.7517780415, 99999.92075771469, -300000.97699298273, 99999.44714195361, -300001.42214284703, 100000.05897369006, -300001.20275228866, 99999.98229978536, -300001.8481912115, 100000.30996855457, -300001.28685043403, 100000.66611307839, -300001.8305703702, 100000.55629902161, -300001.1899369619, 100001.17861799314, -300001.3775253105, 100000.68270432799, -300000.9573587631 }),
            // every start corner of the mirrored outline needs the same node of a joined group
            ["mirrored"] = (0.7, new double[] { 100000.78571548383, -300003.08267736254, 100001.75592952559, -300003.3249266415, 100001.51368024661, -300004.29514068324, 100001.27143096764, -300005.265354725, 100002.2416450094, -300005.507604004, 100003.21185905117, -300005.749853283, 100004.18207309293, -300005.9921025619, 100004.42432237191, -300005.02188852016, 100004.66657165089, -300004.0516744784, 100004.90882092985, -300003.08146043663, 100003.93860688808, -300002.8392111577, 100002.96839284632, -300002.5969618787, 100003.2106421253, -300001.62674783694, 100003.45289140427, -300000.6565337952, 100002.48267736251, -300000.4142845162, 100002.72492664147, -299999.4440704744, 100003.69514068324, -299999.6863197534, 100003.93738996222, -299998.71610571165, 100004.17963924119, -299997.7458916699, 100003.20942519943, -299997.5036423909, 100002.23921115766, -299997.26139311196, 100001.99696187869, -299998.2316071537, 100001.02674783692, -299997.9893578747, 100000.78449855794, -299998.9595719165, 100000.54224927898, -299999.92978595826, 99999.57203523722, -299999.68753667927, 99999.32978595824, -300000.65775072103, 99999.08753667926, -300001.6279647628, 100000.05775072103, -300001.8702140418, 99999.81550144206, -300002.84042808355 }),
            // the highest node of a joined group would leave an arc running downwards
            ["fallingArcs"] = (0.7, new double[] { 0, 0, -1, -0.0001, 1, -0.00030000000000000003, 4, 0, 2, 0.0002, 3, 0.00030000000000000003, 0, 0.0006000000000000001, -2, 0.0004, -1, 0.00030000000000000003, -2, 0.0002 }),
            // a chain of short arcs must not move a node off a face plane
            ["longGroup"] = (0.7, new double[] { 1, 0, 0.3914717228510375, 0.08935086614901865, 0.9009688679024191, 0.4338837391175581, 0.3139359470547802, 0.25035556358978245, 0.6234898018587336, 0.7818314824680298, 0.17422130677260067, 0.3617742712520982, 0.22252093395631445, 0.9749279121818236, 2.458718159342289E-17, 0.40153914762266874, -0.22252093395631434, 0.9749279121818236, -0.17422130677260064, 0.3617742712520982, -0.6234898018587335, 0.7818314824680299, -0.31393594705478, 0.2503555635897826, -0.900968867902419, 0.43388373911755823, -0.39147172285103754, 0.08935086614901852, -1, 1.2246467991473532E-16, -0.39147172285103754, -0.08935086614901842, -0.9009688679024191, -0.433883739117558, -0.31393594705478006, -0.2503555635897826, -0.6234898018587337, -0.7818314824680297, -0.17422130677260073, -0.36177427125209816, -0.2225209339563146, -0.9749279121818236, -7.376154478026867E-17, -0.40153914762266874, 0.22252093395631334, -0.9749279121818238, 0.1742213067726006, -0.36177427125209827, 0.6234898018587334, -0.7818314824680299, 0.3139359470547801, -0.25035556358978256, 0.9009688679024194, -0.4338837391175575, 0.39147172285103743, -0.08935086614901874 }),
            // the roof mesh needs some edges contracted and keeps the slivers that cannot be
            ["sliverStar"] = (1.0, new double[] { 0.9081662057844506, 0.41860977374050273, 0.356417404498815, 0.3855276215746241, 0.3461686728717669, 0.9381722922375184, -0.020584031896117017, 0.5246343592041586, -0.41860977374050284, 0.9081662057844506, -0.38552762157462417, 0.3564174044988149, -0.9381722922375185, 0.3461686728717667, -0.5246343592041586, -0.0205840318961171, -0.9081662057844506, -0.4186097737405028, -0.3564174044988149, -0.3855276215746241, -0.34616867287176717, -0.9381722922375183, 0.020584031896116604, -0.5246343592041587, 0.4186097737405023, -0.9081662057844508, 0.3855276215746241, -0.356417404498815, 0.9381722922375183, -0.3461686728717672, 0.5246343592041587, 0.02058403189611657 }),
            // a turned grid shape at map coordinates (#4453)
            ["turnedMap"] = (1.0, new double[] { 500000, 5600000, 499999.22587256506, 5600000.63302979, 499999.85890235467, 5600001.407157225, 499999.0847749197, 5600002.040187014, 499997.18568555097, 5599999.717804709, 499997.9598129859, 5599999.08477492, 499998.5928427755, 5599999.858902355, 499999.3669702104, 5599999.225872565 }),
            // steps turned by an angle (#4453)
            ["turnedSteps"] = (1.0, new double[] { 1.2725892353374508, -0.6168603067982588, 0.9447247710678548, 0.3278644642695961, 1.8894495421357096, 0.6557289285391922, 1.5615850778661136, 1.6004536996070469, 0.6168603067982588, 1.2725892353374508, -0.03886862174093353, 3.1620387774731604, -1.9283181638766431, 2.5063098489339684, -0.6168603067982588, -1.2725892353374508 }),
            // an L of squares turned by an angle: a face touches itself and rounds to the other side (#4453)
            ["turnedL"] = (1.0, new double[] { 0, 0, 1.5432721751167786, 1.2721285286913138, 0.27114364642546485, 2.815400703808092, -0.5004924411329245, 2.1793364394624355, 0.13557182321273242, 1.407700351904046, -0.6360642643456569, 0.7716360875583893 }),
            // a node moved to any side that uncrosses the face would leave its plane (#4453)
            ["turnedHeight"] = (1.0, new double[] { 0, 0, 0.3107984324463247, 0.9504758462943218, -1.590153260142319, 1.5720727111869712, -2.522548557481293, -1.279354827695994, -1.5720727111869712, -1.590153260142319, -2.5044680085259454, -4.441580799025284, -1.5539921622316235, -4.752379231471609, -0.3107984324463247, -0.9504758462943218, 1.590153260142319, -1.5720727111869712, 2.2117501250349685, 0.3288789814016724, 1.2612742787406466, 0.639677413847997, 0.9504758462943218, -0.3107984324463247 }),
            // the nodes can be moved only after the close ones are joined (#4453)
            ["turnedMapJoin"] = (1.0, new double[] { 500001.4067297253, 5599999.854702099, 500001.7947366318, 5600000.170060055, 500001.86738558207, 5600000.873424918, 500001.55202762585, 5600001.261431824, 500000.7760138129, 5600000.630715912, 499999.5145819881, 5600002.182743538, 499997.96255436225, 5600000.921311714, 499998.2779123185, 5600000.533304807, 499998.2052633682, 5599999.829939945, 499997.81725646177, 5599999.514581989, 499999.07868828654, 5599997.962554363, 499999.85470209946, 5599998.593270275, 500001.74684983667, 5599996.265228836, 500003.2988774625, 5599997.52666066 }),
            // one ulp is not enough to move the node to the right side (#4453)
            ["turnedTwoUlps"] = (1.0, new double[] { 500000, 5600000, 500000.50275553355, 5599998.064221894, 500001.47064458625, 5599998.315599661, 500000.9678890527, 5600000.251377767, 500001.93577810546, 5600000.502755534, 500001.18164480507, 5600003.406422691, 500000.21375575237, 5600003.1550449245, 500000.7165112859, 5600001.21926682, 499997.81284412777, 5600000.465133519, 499998.06422189454, 5599999.497244466 }),
            // turned grid outlines: one solved also when cut off below the ridge, one whose highest node is moved
            ["turnedCut"] = (1.0, new double[] { 0.2651895001209281, 0.1502583409518828, 0.5303790002418562, 0.3005166819037656, 0.07960397738620785, 1.09608518226655, -0.4507750228556484, 0.7955685003627845, -0.6010333638075313, 1.0607580004837125, -0.8662228639284594, 0.9104996595318298, -0.7159645229765766, 0.6453101594109018, -0.9811540230975047, 0.49505181845901886, -1.1314123640493874, 0.7602413185799469, -1.3966018641703155, 0.6099829776280641, -0.9458268413146672, -0.1855855227347203, -0.6806373411937391, -0.035327181782837475, -0.22986231833809065, -0.8308956821456219, 0.035327181782837475, -0.6806373411937391, 0.1855855227347203, -0.9458268413146672, 0.4507750228556484, -0.7955685003627845, 0.3005166819037656, -0.5303790002418562, 0.5657061820246937, -0.38012065928997346 }),
            ["turnedTop"] = (1.35, new double[] { 0, 0, -3.402314743495946, 1.4540475873196568, -1.9482671561762892, 4.856362330815603, -5.350581899672236, 6.31040991813526, -8.752896643168182, 7.764457505454916, -10.206944230487839, 4.362142761958971, -11.660991817807497, 0.9598280184630245, -13.115039405127153, -2.442486725032922, -9.712724661631206, -3.8965343123525784, -11.166772248950863, -7.298849055848526, -7.764457505454916, -8.752896643168182, -6.31040991813526, -5.350581899672236, -4.856362330815603, -1.9482671561762892, -1.4540475873196568, -3.402314743495946, -2.9080951746393136, -6.804629486991892, -4.362142761958971, -10.206944230487839, -5.816190349278627, -13.609258973983785, -2.413875605782681, -15.063306561303442, -0.9598280184630245, -11.660991817807497, 0.4942195688566326, -8.25867707431155, 3.8965343123525784, -9.712724661631206, 5.350581899672236, -6.31040991813526, 1.9482671561762892, -4.856362330815603, 3.402314743495946, -1.4540475873196568 }),
            // a triangular face turns over: only its area shows the fault
            ["turnedTriangle"] = (1.0, new double[] { 390000.0, 5820000.0, 389985.5000004432, 5820000.003585081, 389990.5000002904, 5820000.002348846, 389991.9996293741, 5819998.501978021 }),
            // which face is cured first decides the points: the faces are taken in an order by geometry
            ["turnedOrder"] = (1.0, new double[] { 1000.5, -2000.25, 1002.2409948030746, -1996.9851972347985, 998.9761920378733, -1995.2442024317238, 1000.7171868409479, -1991.9793996665223, 997.4523840757464, -1990.2384048634478, 995.7113892726718, -1993.5032076286493, 992.4465865074703, -1991.7622128255746, 990.7055917043957, -1995.027015590776, 993.9703944695971, -1996.7680103938508, 992.2293996665225, -2000.032813159052, 995.4942024317239, -2001.7738079621267, 997.2351972347985, -1998.5090051969253 }),
            // nodes several ulps apart
            ["wideStar"] = (1.0, new double[] { 1, 0, 0.3511331933602857, 0.16909683374314985, 0.6234898018587336, 0.7818314824680298, 0.08672273694817212, 0.37995713647406126, -0.22252093395631434, 0.9749279121818236, -0.2429917092073599, 0.3047019657268986, -0.900968867902419, 0.43388373911755823, -0.38972844220219577, 4.772796892796033E-17, -0.9009688679024191, -0.433883739117558, -0.24299170920736, -0.30470196572689856, -0.2225209339563146, -0.9749279121818236, 0.08672273694817169, -0.3799571364740613, 0.6234898018587334, -0.7818314824680299, 0.3511331933602858, -0.1690968337431496 }),
        };

        static GeneralPolygon2d RoundingCase(string name, int start, bool mirror)
        {
            double[] xy = RoundingCases[name].Xy;
            int n = xy.Length / 2;
            var p = new Vector2d[n];
            for (int k = 0; k < n; ++k) {
                int i = mirror ? (start - k + 2 * n) % n : (start + k) % n;
                p[k] = new Vector2d(mirror ? -xy[2 * i] : xy[2 * i], xy[2 * i + 1]);
            }
            return new GeneralPolygon2d(new Polygon2d(p));
        }

        [Theory]
        [InlineData("midside")]
        [InlineData("notch")]
        [InlineData("flat")]
        [InlineData("apse")]
        [InlineData("star")]
        [InlineData("farGrid")]
        [InlineData("mirrored")]
        [InlineData("fallingArcs")]
        [InlineData("longGroup")]
        [InlineData("sliverStar")]
        [InlineData("wideStar")]
        [InlineData("turnedL")]
        [InlineData("turnedSteps")]
        [InlineData("turnedMap")]
        [InlineData("turnedHeight")]
        [InlineData("turnedMapJoin")]
        [InlineData("turnedTwoUlps")]
        [InlineData("turnedCut")]
        [InlineData("turnedTop")]
        [InlineData("turnedTriangle")]
        [InlineData("turnedOrder")]
        public void Issue3594_NodesCloserThanDoubles_EveryStartCornerAndMirrored(string name)
        {
            double slope = RoundingCases[name].Slope;
            int n = RoundingCases[name].Xy.Length / 2;
            foreach (bool mirror in new[] { false, true }) {
                (double, double, double)[] firstNodes = null;
                for (int start = 0; start < n; ++start) {
                    GeneralPolygon2d poly = RoundingCase(name, start, mirror);
                    PolygonRoofResult r = PolygonRoofGenerator.GenerateFullRoof(poly, slope);
                    Assert.True(r.Ok, $"start {start} mirror {mirror}: {r.FailureReason}");
                    StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(poly, r, PolygonRoofMode.FullRoof, 0.0, slope);
                    Assert.True(v.Passed, $"start {start} mirror {mirror}: {v.Summary()}");
                    if (name.StartsWith("turned")) {
                        AssertNodesKeepTheirHeights(poly, r.Skeleton);
                        Assert.Equal(r.Skeleton.Nodes.Max(v => v.Time), r.Skeleton.MaxSkeletonTime);
                        // the moved nodes do not depend on the ids: the same points, bit for bit, from every start corner
                        var nodes = r.Skeleton.Nodes.Select(v => (v.Position.x, v.Position.y, v.Time)).OrderBy(v => v).ToArray();
                        Assert.Equal(firstNodes ?? (firstNodes = nodes), nodes);
                    }
                }
            }
            StraightSkeletonJudge.Verdict pow2 = StraightSkeletonJudge.JudgeScalePow2BitIdentical(
                RoundingCase(name, 0, false), PolygonRoofMode.FullRoof, 0.0, slope, new[] { -40, 40 });
            Assert.True(pow2.Passed, pow2.Summary());
        }

        // cut off below the ridge: the faces are closed along the cut (arcs without a left face)
        [Fact]
        public void Issue4453_TurnedOutline_CutOffBelowTheRidge()
        {
            const double Width = 0.42520476282631625;
            GeneralPolygon2d poly = RoundingCase("turnedCut", 0, false);
            PolygonRoofResult r = PolygonRoofGenerator.GenerateBevel(poly, Width);
            Assert.True(r.Ok, r.FailureReason);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(poly, r, PolygonRoofMode.Bevel, Width);
            Assert.True(v.Passed, v.Summary());
            AssertNodesKeepTheirHeights(poly, r.Skeleton);
        }

        [Theory]
        [InlineData("midside")]
        [InlineData("apse")]
        [InlineData("turnedL")]
        [InlineData("turnedSteps")]
        public void Issue3594_Invariance_SimilarityAll2D(string name)
        {
            GeneralPolygon2d basePoly = RoundingCase(name, 0, false);
            PolygonRoofResult baseRoof = PolygonRoofGenerator.GenerateFullRoof(basePoly);
            Assert.True(baseRoof.Ok, baseRoof.FailureReason);
            foreach (Similarity s in Similarity.All2D()) {
                GeneralPolygon2d tp = TransformPolygon2d(basePoly, s);
                PolygonRoofResult r = PolygonRoofGenerator.GenerateFullRoof(tp);
                Assert.True(r.Ok, $"{s.Name}: {r.FailureReason}");
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(tp, r, PolygonRoofMode.FullRoof);
                Assert.True(v.Passed, $"{s.Name}: {v.Summary()}");
                if (s.IsExact && s != Similarity.Identity) {
                    var pv = new StraightSkeletonJudge.Verdict();
                    StraightSkeletonJudge.CompareRoofBitIdentical(pv, baseRoof, r, (int)Math.Round(Math.Log(s.Scale, 2.0)));
                    Assert.True(pv.Passed, $"{s.Name}: {pv.Summary()}");
                }
            }
        }

        // nodes moved off a wrong side stay within 4 ulp(coordinate) + 2 ulp(height) of their faces' planes
        static void AssertNodesKeepTheirHeights(GeneralPolygon2d poly, StraightSkeleton2dResult skeleton)
        {
            foreach (StraightSkeleton2dFace face in skeleton.Faces) {
                Polygon2d ring = face.RingIndex < 0 ? poly.Outer : poly.Holes[face.RingIndex];
                Vector2d a = ring[face.EdgeIndex], b = ring[(face.EdgeIndex + 1) % ring.VertexCount];
                foreach (int i in face.BoundaryNodes) {
                    StraightSkeleton2dNode node = skeleton.Nodes[i];
                    if (!node.IsInputVertex)
                        Assert.True(PolygonRoofGenerator.CheckExactHeightWithinTightBound(node.Position.x, node.Position.y, node.Time, 1.0, a, b),
                            $"node {i} of face {face.InputEdgeId}");
                }
            }
        }

        static GeneralPolygon2d Rings(int start, params double[][] rings)
        {
            Polygon2d Ring(double[] xy)
            {
                int n = xy.Length / 2;
                return new Polygon2d(Enumerable.Range(0, n).Select(k => new Vector2d(xy[2 * ((start + k) % n)], xy[2 * ((start + k) % n) + 1])).ToArray());
            }
            var poly = new GeneralPolygon2d(Ring(rings[0]));
            for (int i = 1; i < rings.Length; ++i) poly.AddHole(Ring(rings[i]), false, false);
            return poly;
        }

        // a round bay on a straight wall: valid as rounded, and refused if its close nodes were joined all the same
        [Fact]
        public void Issue3594_NodesOfAValidResult_AreNotJoined()
        {
            var bay = new double[] { -13.31, -5.35, 0, -5.35, 0, -2.82, 2.4421916386721167, -1.41, 2.442191638672117, 1.4099999999999995,
                1.726751986797768E-16, 2.82, 0, 5.35, -13.31, 5.35 };
            for (int start = 0; start < 8; ++start) {
                GeneralPolygon2d poly = Rings(start, bay);
                PolygonRoofResult r = PolygonRoofGenerator.GenerateFullRoof(poly, 1.35);
                Assert.True(r.Ok, $"start {start}: {r.FailureReason}");
                StraightSkeleton2dResult joined = StraightSkeleton2d.Compute(poly, new StraightSkeleton2dOptions { JoinRoundedNodes = true });
                Assert.True(joined.Ok, joined.FailureReason);
                Assert.True(joined.Nodes.Count < r.Skeleton.Nodes.Count, "the case has no close nodes");
            }
        }

        // the last pass, which keeps slivers, runs only where the earlier ones fail: this roof keeps all its vertices
        [Fact]
        public void Issue3594_AValidRoof_IsNotContracted()
        {
            GeneralPolygon2d poly = Rings(0, new double[] { -12.295162925119303, -6.550200674431003, -4.890201160633193, -10.164635798554645,
                1.942472359431698, -5.55896835851905, 1.3701841150104754, 2.6611342056401903, -6.03477764947563, 6.275569329763833,
                -12.867451169540535, 1.669901889728226 });
            PolygonRoofResult r = PolygonRoofGenerator.GenerateFullRoof(poly);
            Assert.True(r.Ok, r.FailureReason);
            Assert.Equal(10, r.Mesh.VertexCount);
        }

        // a flat top whose outline has two corners a few ulps apart: the joined node must appear once in the loop
        [Fact]
        public void Issue3594_Bevel_JoinedNodesOfTheFlatTop()
        {
            var plan = new double[] { 0, 0, 8.371227550392554, -1.222353999277083, 8.608185063254778, 0.40043715706379013, 10.09244526722509,
                0.18370772456785356, 10.439212359218589, 2.5585240509203513, 8.954952155248277, 2.7752534834162876, 9.3306165049079,
                5.34797117029816, 0.9593889545153463, 6.570325169575243 };
            const double width = 1.9448071109699114, slope = 0.01;
            for (int start = 0; start < 8; ++start) {
                GeneralPolygon2d poly = Rings(start, plan);
                PolygonRoofResult r = PolygonRoofGenerator.GenerateBevel(poly, width, slope);
                Assert.True(r.Ok, $"start {start}: {r.FailureReason}");
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(poly, r, PolygonRoofMode.Bevel, width, slope);
                Assert.True(v.Passed, $"start {start}: {v.Summary()}");
            }
        }

        // a triangular house with a triangular courtyard: a join may not leave an arc that falls towards the joined node, and the
        // reported maximum is the height of a node that is still there
        [Fact]
        public void Issue3594_Courtyard_ArcsRiseAndMaximumIsANode()
        {
            var outer = new double[] { 2.044131972046183, 1.054288613643619, -1.9351067083591424, 1.2431259096581668, -0.10902526368704087, -2.2974145233017853 };
            var court = new double[] { -0.08532411940724938, -1.7979765834535713, -1.5144313369767202, 0.9728811466890002, 1.5997554563839693, 0.8250954367645713 };
            for (int start = 0; start < 3; ++start) {
                GeneralPolygon2d poly = Rings(start, outer, court);
                PolygonRoofResult r = PolygonRoofGenerator.GenerateFullRoof(poly);
                Assert.True(r.Ok, $"start {start}: {r.FailureReason}");
                StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(poly, r, PolygonRoofMode.FullRoof);
                Assert.True(v.Passed, $"start {start}: {v.Summary()}");
                Assert.Equal(r.Skeleton.Nodes.Max(n => n.Time), r.Skeleton.MaxSkeletonTime);
            }
        }

        [Fact]
        public void Issue3594_ApseOverhangs_AllSucceed()
        {
            // the round end of the nave at 101 wall offsets, 1 mm apart
            var refused = new List<int>();
            for (int mm = 0; mm <= 100; ++mm) {
                double r = 2.96 + mm * 0.001;
                var p = new List<Vector2d> { new Vector2d(-4.96, -r) };
                for (int k = 0; k <= 6; ++k) {
                    double a = Math.PI * (k - 3) / 6.0;
                    p.Add(new Vector2d(3.0 + r * Math.Cos(a), r * Math.Sin(a)));
                }
                p.Add(new Vector2d(-4.96, r));
                var poly = new GeneralPolygon2d(new Polygon2d(p.ToArray()));
                PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(poly);
                if (!roof.Ok || !StraightSkeletonJudge.JudgeRoof(poly, roof, PolygonRoofMode.FullRoof).Passed)
                    refused.Add(mm);
            }
            Assert.Empty(refused);
        }
    }
}
