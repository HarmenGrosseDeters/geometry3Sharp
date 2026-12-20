using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #2880: SnapRounding2 constructor DecomposeLong + SnapGrid.Pixel fast path,
    /// TestCrossingPair shared-endpoint guard, and flat 2D segment BVH in AddCrossings.
    /// </summary>
    public sealed class SnapRounding2AddCrossingsTests
    {
        static ConstrainedMesh2Input BuildStackedRings(int gridSide, int vertsPerRing)
        {
            var inp = new ConstrainedMesh2Input();
            for (int ry = 0; ry < gridSide; ++ry) {
                for (int rx = 0; rx < gridSide; ++rx) {
                    double cx = rx * 10.0 + 5.0;
                    double cy = ry * 10.0 + 5.0;
                    var ring = new int[vertsPerRing];
                    for (int k = 0; k < vertsPerRing; ++k) {
                        double ang = 2.0 * Math.PI * k / vertsPerRing + 0.013 * (rx + 3 * ry);
                        double rad = 3.5 + 0.4 * Math.Cos(5.0 * ang);
                        ring[k] = inp.Points.Count;
                        inp.Points.Add(new Vector2d(cx + rad * Math.Cos(ang), cy + rad * Math.Sin(ang)));
                    }
                    inp.Rings.Add(new Mesh2Ring(ring, false, marker: rx + ry * gridSide + 1));
                }
            }
            return inp;
        }

        // Pure dyadic (trig-free, binary-exact on every platform/runtime) stacked diamonds + crossings for Class 15 golden pins.
        static ConstrainedMesh2Input BuildDyadicDiamondsAndLattice()
        {
            var inp = new ConstrainedMesh2Input();
            for (int ry = 0; ry < 4; ++ry) {
                for (int rx = 0; rx < 4; ++rx) {
                    double cx = rx * 8.0 + 4.0;
                    double cy = ry * 8.0 + 4.0;
                    double skew = (rx - ry) * 0.125;
                    int p0 = inp.Points.Count;
                    inp.Points.Add(new Vector2d(cx - 2.5, cy + skew));
                    inp.Points.Add(new Vector2d(cx + skew, cy - 2.5));
                    inp.Points.Add(new Vector2d(cx + 2.5, cy - skew));
                    inp.Points.Add(new Vector2d(cx - skew, cy + 2.5));
                    inp.Rings.Add(new Mesh2Ring(new[] { p0, p0 + 1, p0 + 2, p0 + 3 }, false, marker: rx + 4 * ry + 1));
                }
            }
            // 16 slanted dyadic chords creating proper crossings across the diamonds (total m = 80 > 64 BVH threshold)
            for (int k = 0; k < 16; ++k) {
                double y0 = 0.75 + k * 1.875;
                double y1 = 1.25 + (15 - k) * 1.875;
                int a = inp.Points.Count; inp.Points.Add(new Vector2d(0.5, y0));
                int b = inp.Points.Count; inp.Points.Add(new Vector2d(31.5, y1));
                inp.Segments.Add(new Mesh2Segment(a, b, marker: 100 + k));
            }
            return inp;
        }

        static ConstrainedMesh2Input BuildCrossingGrid(int cellsPerSide, int seed)
        {
            var inp = new ConstrainedMesh2Input();
            var rng = new Random(seed);
            int AddPt(double x, double y)
            {
                int id = inp.Points.Count;
                inp.Points.Add(new Vector2d(x, y));
                return id;
            }
            for (int gy = 0; gy < cellsPerSide; ++gy) {
                for (int gx = 0; gx < cellsPerSide; ++gx) {
                    double ox = gx * 20.0, oy = gy * 20.0;
                    int prev = AddPt(ox + 1.0, oy + 1.0 + rng.NextDouble());
                    for (int k = 1; k <= 5; ++k) {
                        int cur = AddPt(ox + 1.0 + k * 3.4, oy + 1.0 + (k % 2) * 14.0 + rng.NextDouble());
                        inp.Segments.Add(new Mesh2Segment(prev, cur, marker: 1));
                        prev = cur;
                    }
                    prev = AddPt(ox + 1.0 + rng.NextDouble(), oy + 1.0);
                    for (int k = 1; k <= 5; ++k) {
                        int cur = AddPt(ox + 1.0 + (k % 2) * 14.0 + rng.NextDouble(), oy + 1.0 + k * 3.4);
                        inp.Segments.Add(new Mesh2Segment(prev, cur, marker: 2));
                        prev = cur;
                    }
                }
            }
            return inp;
        }

        static ConstrainedMesh2Input BuildStarAndCollinearSharedEndpoints(int rays)
        {
            var inp = new ConstrainedMesh2Input();
            int center = 0;
            inp.Points.Add(new Vector2d(0.0, 0.0));
            for (int k = 0; k < rays; ++k) {
                double ang = 2.0 * Math.PI * k / rays + 0.007;
                double r = 5.0 + (k % 3);
                int tip = inp.Points.Count;
                inp.Points.Add(new Vector2d(r * Math.Cos(ang), r * Math.Sin(ang)));
                inp.Segments.Add(new Mesh2Segment(center, tip, marker: 1));
                if ((k & 3) == 0) {
                    int mid = inp.Points.Count;
                    inp.Points.Add(new Vector2d(0.5 * r * Math.Cos(ang), 0.5 * r * Math.Sin(ang)));
                    inp.Segments.Add(new Mesh2Segment(center, mid, marker: 2));
                }
            }
            for (int k = 0; k < 20; ++k) {
                int a = inp.Points.Count;
                inp.Points.Add(new Vector2d(-6.0, -4.5 + 0.45 * k));
                int b = inp.Points.Count;
                inp.Points.Add(new Vector2d(6.0, -4.2 + 0.45 * k));
                inp.Segments.Add(new Mesh2Segment(a, b, marker: 3));
            }
            return inp;
        }

        static ulong HashResult(SnapRounding2 sr)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)sr.Rounds);
            Mix((ulong)sr.Crossings);
            Mix((ulong)sr.Spread);
            Mix((ulong)sr.Widened);
            Mix((ulong)sr.ForcedSpread);
            Mix((ulong)sr.CollapsedSegments);
            Mix((ulong)sr.CollapsedRings);
            Mix((ulong)BitConverter.DoubleToInt64Bits(sr.MaxDisplacement));
            var r = sr.Result;
            Mix((ulong)r.Points.Count);
            foreach (var p in r.Points) {
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
            }
            Mix((ulong)r.Segments.Count);
            foreach (var s in r.Segments) {
                Mix((ulong)s.A); Mix((ulong)s.B); Mix((ulong)s.Marker); Mix(s.Locked ? 1UL : 0UL);
            }
            Mix((ulong)r.Rings.Count);
            foreach (var ring in r.Rings) {
                Mix((ulong)ring.Vertices.Length);
                Mix(ring.Hole ? 1UL : 0UL);
                Mix((ulong)ring.Marker);
                Mix(ring.Locked ? 1UL : 0UL);
                foreach (int v in ring.Vertices) Mix((ulong)v);
            }
            return h;
        }

        static void AssertBitIdentical(SnapRounding2 expected, SnapRounding2 actual)
        {
            Assert.Equal(expected.Rounds, actual.Rounds);
            Assert.Equal(expected.Crossings, actual.Crossings);
            Assert.Equal(expected.Spread, actual.Spread);
            Assert.Equal(expected.Widened, actual.Widened);
            Assert.Equal(expected.ForcedSpread, actual.ForcedSpread);
            Assert.Equal(expected.CollapsedSegments, actual.CollapsedSegments);
            Assert.Equal(expected.CollapsedRings, actual.CollapsedRings);
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.MaxDisplacement), BitConverter.DoubleToInt64Bits(actual.MaxDisplacement));
            Assert.Equal(HashResult(expected), HashResult(actual));
        }

        static Mesh2Input ToOracleInput(ConstrainedMesh2Input src, double tol)
        {
            var pts = new double[2 * src.Points.Count];
            for (int i = 0; i < src.Points.Count; ++i) { pts[2 * i] = src.Points[i].x; pts[2 * i + 1] = src.Points[i].y; }
            var mi = Generators.Literal(pts);
            mi.SnapTolerance = tol;
            foreach (var s in src.Segments) mi.Segments.Add(new SegmentInput(s.A, s.B, s.Marker, s.Locked));
            foreach (var r in src.Rings) mi.Rings.Add(new RingInput((int[])r.Vertices.Clone(), r.Hole, r.Marker, r.Locked));
            return mi;
        }

        [Fact]
        public void DecomposeLong_MatchesExactPoint3Decompose_AcrossNormalsSubnormalsZeroExtremesAndNonFinite()
        {
            double minNormal = BitConverter.Int64BitsToDouble(1L << 52);
            double[] finite = {
                0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 0.1, -0.1, Math.PI, -Math.E,
                double.Epsilon, -double.Epsilon,
                minNormal * 0.5, -minNormal * 0.5,
                minNormal, -minNormal,
                BitConverter.Int64BitsToDouble((1L << 52) - 1), // largest positive subnormal
                double.MaxValue, -double.MaxValue,
                1e-310, -1e-310, 1e307, -1e307
            };
            foreach (double v in finite) {
                ExactPoint3.Decompose(v, out var bm, out int be);
                SnapRounding2.DecomposeLong(v, out long lm, out int le);
                Assert.Equal(bm, new System.Numerics.BigInteger(lm));
                Assert.Equal(be, le);
            }
            foreach (double nf in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                var exRef = Assert.Throws<ArgumentException>(() => ExactPoint3.Decompose(nf, out _, out _));
                var exFast = Assert.Throws<ArgumentException>(() => SnapRounding2.DecomposeLong(nf, out _, out _));
                Assert.Equal(exRef.Message, exFast.Message);
            }
        }

        [Fact]
        public void GoldenOriginMasterHashes_DyadicInputs_MatchBitForBit()
        {
            // Pure dyadic input (binary-exact coordinates, zero trig) pinned directly against origin/master (0fb1f54).
            var inp = BuildDyadicDiamondsAndLattice();
            var srCoarse = SnapRounding2.Apply(inp, 0.25);
            var srCoarseOff = SnapRounding2.ApplyWithCrossingOptions(inp, 0.25, disableFastAddCrossings: true);
            AssertBitIdentical(srCoarseOff, srCoarse);
            Assert.Equal(2, srCoarse.Rounds);
            Assert.Equal(198, srCoarse.Crossings);
            Assert.Equal(173, srCoarse.Result.Points.Count);
            Assert.Equal(120, srCoarse.Result.Segments.Count);
            Assert.Equal(16, srCoarse.Result.Rings.Count);
            Assert.Equal(0x350FA949DEC8FF05UL, HashResult(srCoarse));

            var srFine = SnapRounding2.Apply(inp, 0.015625);
            var srFineOff = SnapRounding2.ApplyWithCrossingOptions(inp, 0.015625, disableFastAddCrossings: true);
            AssertBitIdentical(srFineOff, srFine);
            Assert.Equal(1, srFine.Rounds);
            Assert.Equal(198, srFine.Crossings);
            Assert.Equal(175, srFine.Result.Points.Count);
            Assert.Equal(110, srFine.Result.Segments.Count);
            Assert.Equal(16, srFine.Result.Rings.Count);
            Assert.Equal(0x4E32EFC4C568F3A2UL, HashResult(srFine));
        }

        [Fact]
        public void FastPath_MatchesFallbackBitForBit_AcrossRingsCrossingsStarsAndUtm()
        {
            var cases = new (string name, ConstrainedMesh2Input inp, double w)[] {
                ("StackedRings_4x4", BuildStackedRings(4, 12), 0.125),
                ("CrossingGrid_4x4", BuildCrossingGrid(4, 28801), 0.125),
                ("StarAndCollinear_68", BuildStarAndCollinearSharedEndpoints(68), 0.0625),
            };
            foreach (var (name, inp, w) in cases) {
                var fast = SnapRounding2.Apply(inp, w);
                var slow = SnapRounding2.ApplyWithCrossingOptions(inp, w, disableFastAddCrossings: true);
                AssertBitIdentical(slow, fast);
                Assert.True(fast.WorkCtorPixelFastHits > 0, name + ": expected ctor pixel fast hits");
                Assert.True(fast.WorkCrossingSharedEndpointSkipped > 0, name + ": expected shared-endpoint skips");

                var mi = ToOracleInput(inp, w);
                var cdt = new ConstrainedDelaunayMesh2Candidate().Run(mi);
                Assert.Equal(Mesh2Status.Success, cdt.Status);
                var report = Oracle.Check(mi, cdt, new OracleExpect { Milestone = Milestone.M2 });
                Assert.True(report.Ok, name + ": " + report);
            }

            // UTM-shifted rings (~500 km, 5.7M m) exercising large coordinates well within 2^40 pixels
            var utm = BuildStackedRings(4, 10);
            for (int i = 0; i < utm.Points.Count; ++i)
                utm.Points[i] = new Vector2d(utm.Points[i].x + 380_000.0, utm.Points[i].y + 5_710_000.0);
            var utmFast = SnapRounding2.Apply(utm, 0.0625);
            var utmSlow = SnapRounding2.ApplyWithCrossingOptions(utm, 0.0625, disableFastAddCrossings: true);
            AssertBitIdentical(utmSlow, utmFast);
            Assert.Equal(2L * utm.Points.Count, utmFast.WorkCtorPixelFastHits);
        }

        [Fact]
        public void SharedEndpointGuard_CoversAllFourEndpointClauses_WithExactSkipCounts()
        {
            // Explicitly construct overlapping-box segment pairs exercising all 4 clauses of
            // (a == c || a == d || b == c || b == d) with i < j and canonical routed order (a < b, c < d):
            //  - a == c: seg0=(0,1) & seg1=(0,2)
            //  - b == d: seg2=(1,3) & seg3=(2,3)
            //  - b == c: seg4=(4,5) & seg5=(5,6)
            //  - a == d: seg6=(8,9) & seg7=(7,8) (reverse insertion order so i < j has a == d)
            // Pad to m = 72 (> 64) with disjoint non-touching segments so BVH path runs too.
            var inp = new ConstrainedMesh2Input();
            for (int i = 0; i < 10; ++i)
                inp.Points.Add(new Vector2d(i * 1.5, (i & 1) * 1.25));
            // 4 explicit pairs sharing endpoints in all 4 combinations; keep groups spatially disjoint so only intended pairs overlap
            inp.Points[0] = new Vector2d(0, 0); inp.Points[1] = new Vector2d(1, 0.5); inp.Points[2] = new Vector2d(1, -0.5);
            inp.Points[3] = new Vector2d(10, 0); // shared b==d with points 10,11 below
            inp.Points.Add(new Vector2d(9, 0.5));  // 10
            inp.Points.Add(new Vector2d(9, -0.5)); // 11
            inp.Points.Add(new Vector2d(20, 0));   // 12
            inp.Points.Add(new Vector2d(21, 0.5)); // 13
            inp.Points.Add(new Vector2d(22, 0));   // 14
            inp.Points.Add(new Vector2d(30, 0));   // 15
            inp.Points.Add(new Vector2d(31, 0.5)); // 16
            inp.Points.Add(new Vector2d(32, 0));   // 17

            // Pair 1 (a == c): (0, 1) and (0, 2)
            inp.Segments.Add(new Mesh2Segment(0, 1));
            inp.Segments.Add(new Mesh2Segment(0, 2));
            // Pair 2 (b == d): (3, 10) -> routed (3, 10) Wait: make vertex ids satisfy b == d: (10, 18) and (11, 18)
            int v18 = inp.Points.Count; inp.Points.Add(new Vector2d(10, 0));
            inp.Segments.Add(new Mesh2Segment(10, v18)); // (10, 18)
            inp.Segments.Add(new Mesh2Segment(11, v18)); // (11, 18) -> b == d == 18
            // Pair 3 (b == c): (12, 13) and (13, 14) -> b == c == 13
            inp.Segments.Add(new Mesh2Segment(12, 13));
            inp.Segments.Add(new Mesh2Segment(13, 14));
            // Pair 4 (a == d): insert (16, 17) BEFORE (15, 16) -> i < j has a=16 == d=16
            inp.Segments.Add(new Mesh2Segment(16, 17));
            inp.Segments.Add(new Mesh2Segment(15, 16));

            // Add 64 spatially separated non-touching segments (total m = 72 > 64)
            for (int k = 0; k < 64; ++k) {
                double x = 100.0 + k * 5.0;
                int pa = inp.Points.Count; inp.Points.Add(new Vector2d(x, 0.0));
                int pb = inp.Points.Count; inp.Points.Add(new Vector2d(x + 1.0, 1.0));
                inp.Segments.Add(new Mesh2Segment(pa, pb));
            }

            var fast = SnapRounding2.Apply(inp, 0.125);
            var slow = SnapRounding2.ApplyWithCrossingOptions(inp, 0.125, disableFastAddCrossings: true);
            AssertBitIdentical(slow, fast);
            // Exactly 4 shared-endpoint pairs (one per clause: a==c, b==d, b==c, a==d)
            Assert.Equal(4L, fast.WorkCrossingSharedEndpointSkipped);
        }

        [Fact]
        public void DecomposeLongAndPixelOfInput_HandleTiesSubnormalsNegativeZeroExtremeExponentsAnd2Pow40Boundary()
        {
            double w = 0.25;
            var tieInput = new ConstrainedMesh2Input();
            double[] xs = {
                0.0, -0.0,
                0.5 * w, -0.5 * w,
                1.5 * w, -1.5 * w,
                BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(0.5 * w) - 1),
                BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(0.5 * w) + 1),
                BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(-0.5 * w) - 1),
                BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(-0.5 * w) + 1),
                double.Epsilon, -double.Epsilon, 1e-310, -1e-310
            };
            for (int i = 0; i < xs.Length; ++i)
                tieInput.Points.Add(new Vector2d(xs[i], xs[xs.Length - 1 - i]));
            for (int i = 0; i + 1 < xs.Length; ++i)
                tieInput.Segments.Add(new Mesh2Segment(i, i + 1));

            var tieFast = SnapRounding2.Apply(tieInput, w);
            var tieSlow = SnapRounding2.ApplyWithCrossingOptions(tieInput, w, disableFastAddCrossings: true);
            AssertBitIdentical(tieSlow, tieFast);

            // Subnormal scale where w itself is subnormal
            var subInput = new ConstrainedMesh2Input();
            double wSub = double.Epsilon * 16.0;
            subInput.Points.Add(new Vector2d(-double.Epsilon * 5.0, double.Epsilon * 3.0));
            subInput.Points.Add(new Vector2d(double.Epsilon * 12.0, -double.Epsilon * 7.0));
            subInput.Points.Add(new Vector2d(double.Epsilon * 8.0, double.Epsilon * 8.0));
            subInput.Segments.Add(new Mesh2Segment(0, 1));
            subInput.Segments.Add(new Mesh2Segment(1, 2));
            AssertBitIdentical(
                SnapRounding2.ApplyWithCrossingOptions(subInput, wSub, disableFastAddCrossings: true),
                SnapRounding2.Apply(subInput, wSub));

            // Non-power-of-two w = 0.1 around exact half-pixel ties
            double wDec = 0.1;
            var decInput = new ConstrainedMesh2Input();
            for (int k = -20; k <= 20; ++k) {
                double baseX = (k + 0.5) * wDec;
                decInput.Points.Add(new Vector2d(baseX, -baseX));
                decInput.Points.Add(new Vector2d(BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(baseX) - 1), baseX));
                decInput.Points.Add(new Vector2d(BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(baseX) + 1), -baseX));
            }
            for (int i = 0; i + 1 < decInput.Points.Count; ++i)
                decInput.Segments.Add(new Mesh2Segment(i, i + 1));
            AssertBitIdentical(
                SnapRounding2.ApplyWithCrossingOptions(decInput, wDec, disableFastAddCrossings: true),
                SnapRounding2.Apply(decInput, wDec));

            // Exact 2^40 boundary and extreme |v / w| > long.MaxValue (kills SafePixelRatio removal and Mutant K raising SafePixelRatio >= 2^40 - 1)
            long limit = 1L << 40;
            foreach (long k in new[] { limit - 1, -(limit - 1), limit - 2, -(limit - 2) }) {
                var okIn = new ConstrainedMesh2Input();
                okIn.Points.Add(new Vector2d(k, 0.0));
                okIn.Points.Add(new Vector2d(k > 0 ? k - 1 : k + 1, 1.0));
                okIn.Segments.Add(new Mesh2Segment(0, 1));
                var okSlow = SnapRounding2.ApplyWithCrossingOptions(okIn, 1.0, disableFastAddCrossings: true);
                var okFast = SnapRounding2.Apply(okIn, 1.0);
                AssertBitIdentical(okSlow, okFast);
                // SafePixelRatio = 2^40 - 2 (strict <):
                //  - |k| == limit - 1: both x coordinates (limit - 1, limit - 2) fall back -> only y = 0, 1 hit fast (2L)
                //  - |k| == limit - 2: limit - 2 falls back while limit - 3 hits fast -> 3L fast hits
                long expectedFastHits = Math.Abs(k) == limit - 1 ? 2L : 3L;
                Assert.Equal(expectedFastHits, okFast.WorkCtorPixelFastHits);
            }
            foreach (double badCoord in new[] { (double)limit, -(double)limit, (double)(limit - 1) + 0.5, -(double)limit + 0.4, 1e30, -1e30 }) {
                var badIn = new ConstrainedMesh2Input();
                badIn.Points.Add(new Vector2d(badCoord, 0.0));
                badIn.Points.Add(new Vector2d(0.0, 1.0));
                badIn.Segments.Add(new Mesh2Segment(0, 1));
                Assert.Throws<ArgumentException>(() => SnapRounding2.ApplyWithCrossingOptions(badIn, 1.0, disableFastAddCrossings: true));
                Assert.Throws<ArgumentException>(() => SnapRounding2.Apply(badIn, 1.0));
            }

            // Mixed normal w = 2^-1022 and subnormal x = 2^-1023 (exact half-pixel tie crossing at (0.5w, w) -> pixel (1, 1)).
            double wMinNormal = BitConverter.Int64BitsToDouble(1L << 52);
            double xSubHalf = wMinNormal * 0.5;
            var mixedSub = new ConstrainedMesh2Input();
            mixedSub.Points.Add(new Vector2d(xSubHalf, 0.0));
            mixedSub.Points.Add(new Vector2d(xSubHalf, 2.0 * wMinNormal));
            mixedSub.Points.Add(new Vector2d(0.0, wMinNormal));
            mixedSub.Points.Add(new Vector2d(2.0 * wMinNormal, wMinNormal));
            mixedSub.Segments.Add(new Mesh2Segment(0, 1));
            mixedSub.Segments.Add(new Mesh2Segment(2, 3));
            var mixedFast = SnapRounding2.Apply(mixedSub, wMinNormal);
            var mixedSlow = SnapRounding2.ApplyWithCrossingOptions(mixedSub, wMinNormal, disableFastAddCrossings: true);
            AssertBitIdentical(mixedSlow, mixedFast);
            Assert.Equal(1, mixedFast.Crossings);
            Assert.Contains(mixedFast.Result.Points, p =>
                BitConverter.DoubleToInt64Bits(p.x) == BitConverter.DoubleToInt64Bits(wMinNormal) &&
                BitConverter.DoubleToInt64Bits(p.y) == BitConverter.DoubleToInt64Bits(wMinNormal));

            // Non-finite point coordinates must throw ArgumentException("...not finite") even at w = 1e300.
            foreach (double nonFinite in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                var nf = new ConstrainedMesh2Input();
                nf.Points.Add(new Vector2d(nonFinite, 0.0));
                nf.Points.Add(new Vector2d(1.0, 1.0));
                nf.Segments.Add(new Mesh2Segment(0, 1));
                var ex1 = Assert.Throws<ArgumentException>(() => SnapRounding2.Apply(nf, 1.0));
                Assert.Contains("not finite", ex1.Message);
                var ex2 = Assert.Throws<ArgumentException>(() => SnapRounding2.Apply(nf, 1e300));
                Assert.Contains("not finite", ex2.Message);
            }
        }

        [Fact]
        public void BvhFallbackBranches_GeometricProgressionIdenticalCentroidsAndExtremeCoordinates_MatchFallback()
        {
            // 1. Geometric progression x_i = 4^-i with constant Y centroid (m = 160 > 128): every spatial midpoint peel
            //    strips 1 segment on X, forcing depth >= 48 MergeSortBoxes fallback (without it, stack[128] overflows).
            var geom = new ConstrainedMesh2Input();
            for (int i = 0; i < 160; ++i) {
                double x = Math.Pow(2.0, -2.0 * i);
                int a = geom.Points.Count; geom.Points.Add(new Vector2d(x, 0.0));
                int b = geom.Points.Count; geom.Points.Add(new Vector2d(x, 1.0));
                geom.Segments.Add(new Mesh2Segment(a, b));
            }
            int ha = geom.Points.Count; geom.Points.Add(new Vector2d(-0.1, 0.5));
            int hb = geom.Points.Count; geom.Points.Add(new Vector2d(2.0, 0.5));
            geom.Segments.Add(new Mesh2Segment(ha, hb));
            AssertBitIdentical(
                SnapRounding2.ApplyWithCrossingOptions(geom, 1.0 / 1024.0, disableFastAddCrossings: true),
                SnapRounding2.Apply(geom, 1.0 / 1024.0));

            // 2. Identical centroids: 96 diameters all centered at (0, 0), exercising mid == lo || mid == hi fallback on both axes
            var sameCent = new ConstrainedMesh2Input();
            for (int i = 0; i < 96; ++i) {
                double ang = Math.PI * i / 96.0 + 0.003;
                double dx = 4.0 * Math.Cos(ang), dy = 4.0 * Math.Sin(ang);
                int a = sameCent.Points.Count; sameCent.Points.Add(new Vector2d(-dx, -dy));
                int b = sameCent.Points.Count; sameCent.Points.Add(new Vector2d(dx, dy));
                sameCent.Segments.Add(new Mesh2Segment(a, b));
            }
            var scFast = SnapRounding2.Apply(sameCent, 0.0625);
            var scSlow = SnapRounding2.ApplyWithCrossingOptions(sameCent, 0.0625, disableFastAddCrossings: true);
            AssertBitIdentical(scSlow, scFast);
            Assert.True(scFast.Crossings > 0);

            // 3. Extreme finite coordinates with non-zero centroids near BOTH +1e308 and -1e308 (so unscaled cMax - cMin
            //    and b.MinX + b.MaxX genuinely overflow double to +/-Inf).
            var extreme = new ConstrainedMesh2Input();
            double big = 1.0e308;
            double step = 1.0e306;
            for (int side = -1; side <= 1; side += 2) {
                double cx = side * big;
                double cy = side * big;
                for (int k = 0; k < 20; ++k) {
                    int a = extreme.Points.Count; extreme.Points.Add(new Vector2d(cx - 2.0 * step, cy + (k - 10) * 0.1 * step));
                    int b = extreme.Points.Count; extreme.Points.Add(new Vector2d(cx + 2.0 * step, cy + (10 - k) * 0.1 * step));
                    extreme.Segments.Add(new Mesh2Segment(a, b));
                    int c = extreme.Points.Count; extreme.Points.Add(new Vector2d(cx + (k - 10) * 0.1 * step, cy - 2.0 * step));
                    int d = extreme.Points.Count; extreme.Points.Add(new Vector2d(cx + (10 - k) * 0.1 * step, cy + 2.0 * step));
                    extreme.Segments.Add(new Mesh2Segment(c, d));
                }
            }
            var exFast = SnapRounding2.Apply(extreme, step);
            var exSlow = SnapRounding2.ApplyWithCrossingOptions(extreme, step, disableFastAddCrossings: true);
            AssertBitIdentical(exSlow, exFast);
            Assert.True(exFast.Crossings > 0);
        }

        [Fact]
        public void BvhCrossingBoxTests_ScaleSubQuadratically_AcrossGridClusterOutlierAndThinStrip()
        {
            // 1. Uniform k x k ring grid (m = 360 -> 1440, 4x input)
            var small = BuildStackedRings(6, 10);
            var large = BuildStackedRings(12, 10);
            var bvhSmall = SnapRounding2.Apply(small, 0.125);
            var bvhLarge = SnapRounding2.Apply(large, 0.125);
            var sweepLarge = SnapRounding2.ApplyWithCrossingOptions(large, 0.125, disableFastAddCrossings: true);
            AssertBitIdentical(sweepLarge, bvhLarge);
            Assert.Equal(1440L, bvhLarge.WorkCrossingSharedEndpointSkipped);
            double growth = (double)bvhLarge.WorkCrossingBoxTests / Math.Max(1L, bvhSmall.WorkCrossingBoxTests);
            Assert.True(growth < 6.5, $"Expected sub-quadratic 4x-input BVH box-test growth (< 6.5x), got {growth:F2}x ({bvhSmall.WorkCrossingBoxTests} -> {bvhLarge.WorkCrossingBoxTests})");
            double visitGrowth = (double)bvhLarge.WorkCrossingBvhNodeVisits / Math.Max(1L, bvhSmall.WorkCrossingBvhNodeVisits);
            Assert.True(bvhSmall.WorkCrossingBvhNodeVisits > 0 && visitGrowth < 6.5,
                $"Expected sub-quadratic 4x-input BVH node-visit growth (< 6.5x), got {visitGrowth:F2}x ({bvhSmall.WorkCrossingBvhNodeVisits} -> {bvhLarge.WorkCrossingBvhNodeVisits})");
            Assert.True(sweepLarge.WorkCrossingBoxTests > 4 * bvhLarge.WorkCrossingBoxTests,
                $"Expected 2D BVH to cut box tests by > 4x vs 1D sweep, got BVH={bvhLarge.WorkCrossingBoxTests} vs sweep={sweepLarge.WorkCrossingBoxTests}");

            // 2. Cluster + far outlier (spatial midpoint isolates outlier cleanly without blowing up cluster box tests)
            var clusterOutlier = BuildStackedRings(6, 10); // 360 clustered segments in [0, 60]^2
            int oa = clusterOutlier.Points.Count; clusterOutlier.Points.Add(new Vector2d(1e6, 1e6));
            int ob = clusterOutlier.Points.Count; clusterOutlier.Points.Add(new Vector2d(1e6 + 2.0, 1e6 + 2.0));
            clusterOutlier.Segments.Add(new Mesh2Segment(oa, ob));
            var coFast = SnapRounding2.Apply(clusterOutlier, 0.125);
            var coSlow = SnapRounding2.ApplyWithCrossingOptions(clusterOutlier, 0.125, disableFastAddCrossings: true);
            AssertBitIdentical(coSlow, coFast);
            Assert.True(coFast.WorkCrossingBoxTests < 15 * 361L,
                $"Expected O(m) box tests on cluster+outlier, got {coFast.WorkCrossingBoxTests}");
            Assert.True(coFast.WorkCrossingBvhNodeVisits > 0 && coFast.WorkCrossingBvhNodeVisits < 40 * 361L,
                $"Expected O(m log m) BVH node visits on cluster+outlier, got {coFast.WorkCrossingBvhNodeVisits}");

            // 3. Thin strip: 400 short disjoint segments along [0, 1000] x [0, 1]
            var strip = new ConstrainedMesh2Input();
            for (int k = 0; k < 400; ++k) {
                double x = k * 2.5;
                int pa = strip.Points.Count; strip.Points.Add(new Vector2d(x, 0.0));
                int pb = strip.Points.Count; strip.Points.Add(new Vector2d(x + 1.0, 1.0));
                strip.Segments.Add(new Mesh2Segment(pa, pb));
            }
            var stFast = SnapRounding2.Apply(strip, 0.125);
            var stSlow = SnapRounding2.ApplyWithCrossingOptions(strip, 0.125, disableFastAddCrossings: true);
            AssertBitIdentical(stSlow, stFast);
            Assert.True(stFast.WorkCrossingBoxTests < 10 * 400L,
                $"Expected O(m) box tests on thin strip, got {stFast.WorkCrossingBoxTests}");
            Assert.True(stFast.WorkCrossingBvhNodeVisits > 0 && stFast.WorkCrossingBvhNodeVisits < 30 * 400L,
                $"Expected O(m log m) BVH node visits on thin strip, got {stFast.WorkCrossingBvhNodeVisits}");
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void FastPath_SimilarityAll2D_MatchesFallbackAndPassesOracle(string name)
        {
            var s = Similarity.All2D().First(x => x.Name == name);
            var raw = BuildCrossingGrid(3, 28807); // 90 segments (> 64 BVH threshold)
            var transformed = new ConstrainedMesh2Input();
            foreach (var p in raw.Points) {
                var tp = s.Apply(new Vector3d(p.x, p.y, 0.0));
                transformed.Points.Add(new Vector2d(tp.x, tp.y));
            }
            foreach (var seg in raw.Segments) transformed.Segments.Add(seg);

            double tol = s.Scale * 0.25;
            var fast = SnapRounding2.Apply(transformed, tol);
            var slow = SnapRounding2.ApplyWithCrossingOptions(transformed, tol, disableFastAddCrossings: true);
            AssertBitIdentical(slow, fast);

            var mi = ToOracleInput(transformed, tol);
            var output = new ConstrainedDelaunayMesh2Candidate().Run(mi);
            Assert.Equal(Mesh2Status.Success, output.Status);
            var report = Oracle.Check(mi, output, new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(report.Ok, name + ": " + report);
        }

        [Fact]
        public void FastPath_PowerOfTwoScale_IsBitIdenticalToBaseline()
        {
            var baseInput = BuildCrossingGrid(3, 28809);
            double baseW = 0.25;
            var baseSr = SnapRounding2.Apply(baseInput, baseW);
            foreach (int k in new[] { -20, -7, 7, 20 }) {
                double scale = Math.Pow(2.0, k);
                var scaled = new ConstrainedMesh2Input();
                foreach (var p in baseInput.Points) scaled.Points.Add(new Vector2d(p.x * scale, p.y * scale));
                foreach (var seg in baseInput.Segments) scaled.Segments.Add(seg);
                var sr = SnapRounding2.Apply(scaled, baseW * scale);
                Assert.Equal(baseSr.Rounds, sr.Rounds);
                Assert.Equal(baseSr.Crossings, sr.Crossings);
                Assert.Equal(baseSr.Result.Points.Count, sr.Result.Points.Count);
                Assert.Equal(baseSr.Result.Segments.Count, sr.Result.Segments.Count);
                for (int i = 0; i < baseSr.Result.Points.Count; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseSr.Result.Points[i].x * scale), BitConverter.DoubleToInt64Bits(sr.Result.Points[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseSr.Result.Points[i].y * scale), BitConverter.DoubleToInt64Bits(sr.Result.Points[i].y));
                }
            }
        }

        [Fact]
        public void FastPath_ReuseAndConcurrentCalls_AreBitIdentical()
        {
            var inpA = BuildCrossingGrid(3, 28811);
            var inpB = BuildStackedRings(4, 10);
            var mesher = new ConstrainedDelaunayMesh2 { SnapTolerance = 0.25 };
            var a1 = mesher.Compute(inpA);
            var b1 = mesher.Compute(inpB);
            var a2 = mesher.Compute(inpA);
            Assert.Equal(Triangulation2Status.Success, a1.Status);
            Assert.Equal(Triangulation2Status.Success, b1.Status);
            Assert.Equal(Triangulation2Status.Success, a2.Status);
            Assert.Equal(a1.Mesh.Triangles.Count, a2.Mesh.Triangles.Count);
            for (int i = 0; i < a1.Mesh.Vertices.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a1.Mesh.Vertices[i].x), BitConverter.DoubleToInt64Bits(a2.Mesh.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a1.Mesh.Vertices[i].y), BitConverter.DoubleToInt64Bits(a2.Mesh.Vertices[i].y));
            }

            var refSr = SnapRounding2.Apply(inpA, 0.25);
            ulong refHash = HashResult(refSr);
            var hashes = new ulong[8];
            Parallel.For(0, hashes.Length, i => {
                var sr = SnapRounding2.Apply(inpA, 0.25);
                hashes[i] = HashResult(sr);
            });
            for (int i = 0; i < hashes.Length; ++i) Assert.Equal(refHash, hashes[i]);
        }

        [Fact]
        public void FastPath_SupportsCancellationInsideBvhQueryLoop_AndSubsequentRunSucceeds()
        {
            var large = BuildStackedRings(8, 10); // 640 segments (> 64 BVH threshold)
            SnapRounding2 aborted = null;
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                Assert.Throws<OperationCanceledException>(() =>
                    SnapRounding2.ApplyForTests(large, 0.125, cts.Token, out aborted));
            }
            Assert.NotNull(aborted);
            // Kills removal of the BVH query loop's cancellation check: AddCrossings must abort at q == 0 before testing any boxes.
            Assert.Equal(0L, aborted.WorkCrossingBoxTests);

            // Subsequent run on the same input with a fresh token succeeds cleanly.
            var ok = SnapRounding2.Apply(large, 0.125);
            Assert.Equal(64, ok.Result.Rings.Count);
            Assert.True(ok.WorkCrossingBoxTests > 0);
        }
    }
}
