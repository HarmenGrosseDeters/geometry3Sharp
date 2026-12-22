// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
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
            Assert.True(baseRes.WorkSteps > 0);

            // Pin exact WorkSteps charge on LShape and verify exact 2^k invariance of charge (REVIEW_CHECKLIST class 16)
            long pinnedCharge = baseRes.WorkSteps;
            Assert.Equal(pinnedCharge, StraightSkeleton2d.Compute(StraightSkeletonJudge.ScalePolygonPow2(lShape, -10)).WorkSteps);
            Assert.Equal(pinnedCharge, StraightSkeleton2d.Compute(StraightSkeletonJudge.ScalePolygonPow2(lShape, 10)).WorkSteps);

            // Exact cap == pinnedCharge must succeed
            StraightSkeleton2dResult atCap = StraightSkeleton2d.Compute(lShape, new StraightSkeleton2dOptions { MaxWorkSteps = (int)pinnedCharge });
            Assert.True(atCap.Ok, atCap.FailureReason);
            Assert.Equal(pinnedCharge, atCap.WorkSteps);

            // Cap == pinnedCharge - 1 must refuse cleanly with BudgetExceeded (never silent success!)
            StraightSkeleton2dResult belowCap = StraightSkeleton2d.Compute(lShape, new StraightSkeleton2dOptions { MaxWorkSteps = (int)(pinnedCharge - 1) });
            Assert.Equal(StraightSkeleton2dStatus.BudgetExceeded, belowCap.Status);
            Assert.False(belowCap.Ok);
            Assert.NotEqual("", belowCap.FailureReason);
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

            // WorkSteps grows nearly linearly with comb size (2x size -> <= 3x work, well below quadratic 4x)
            Assert.True(work[0] > 0 && work[1] > work[0] && work[2] > work[1]);
            Assert.True(work[1] <= 3 * work[0], $"Expected near-linear growth: k=4->{work[0]}, k=8->{work[1]}");
            Assert.True(work[2] <= 3 * work[1], $"Expected near-linear growth: k=8->{work[1]}, k=16->{work[2]}");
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
    }
}
