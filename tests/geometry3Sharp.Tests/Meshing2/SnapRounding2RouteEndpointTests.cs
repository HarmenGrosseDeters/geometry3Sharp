using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #2743: SnapRounding2 Round-1 endpoint-only fast paths (ka == kb, qCount == 2, hitCount == 2,
    /// endpoint Meets skips) and O(H log H) midpoint-partition PixelTree with depth >= 32 MergeSortPixels fallback.
    /// </summary>
    public sealed class SnapRounding2RouteEndpointTests
    {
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
            for (int k = 0; k < 16; ++k) {
                double y0 = 0.75 + k * 1.875;
                double y1 = 1.25 + (15 - k) * 1.875;
                int a = inp.Points.Count; inp.Points.Add(new Vector2d(0.5, y0));
                int b = inp.Points.Count; inp.Points.Add(new Vector2d(31.5, y1));
                inp.Segments.Add(new Mesh2Segment(a, b, marker: 100 + k));
            }
            return inp;
        }

        [Fact]
        public void RouteEndpointFastPath_GoldenOriginMasterDyadicHashes_MatchBitForBit()
        {
            // Golden FNV-1a hashes pinned directly against origin/master (ae860b86 / 0fb1f54).
            var inp = BuildDyadicDiamondsAndLattice();
            var srCoarse = SnapRounding2.Apply(inp, 0.25);
            var srCoarseOff = SnapRounding2.ApplyWithRouteEndpointOption(inp, 0.25, disableRouteEndpointFastPath: true);
            AssertBitIdentical(srCoarseOff, srCoarse);
            Assert.Equal(0x350FA949DEC8FF05UL, HashResult(srCoarse));
            Assert.Equal(25L, srCoarse.WorkRouteEndpointFastHits);
            Assert.Equal(0L, srCoarseOff.WorkRouteEndpointFastHits);
            Assert.Equal(0L, srCoarse.WorkPixelTreeFallbacks);

            var srFine = SnapRounding2.Apply(inp, 0.015625);
            var srFineOff = SnapRounding2.ApplyWithRouteEndpointOption(inp, 0.015625, disableRouteEndpointFastPath: true);
            AssertBitIdentical(srFineOff, srFine);
            Assert.Equal(0x4E32EFC4C568F3A2UL, HashResult(srFine));
            Assert.Equal(28L, srFine.WorkRouteEndpointFastHits);
            Assert.Equal(0L, srFine.WorkPixelTreeFallbacks);
        }

        [Fact]
        public void SamePixelEndpointFastPath_SingleAndMultiRoundAndBoundary_MatchesFallback()
        {
            // Segments wholly inside one pixel (ka == kb), including segments starting on the closed lower/left
            // pixel boundary x = -0.5, y = -0.5, paired with a nearby multi-round SRR gadget so Rounds >= 2 runs
            // the incremental ka == kb skip too.
            var inp = new ConstrainedMesh2Input();
            void AddSeg(double x0, double y0, double x1, double y1, int marker)
            {
                int a = inp.Points.Count; inp.Points.Add(new Vector2d(x0, y0));
                int b = inp.Points.Count; inp.Points.Add(new Vector2d(x1, y1));
                inp.Segments.Add(new Mesh2Segment(a, b, marker));
            }

            // Inside pixel (0, 0) = [-0.5, 0.5) x [-0.5, 0.5), touching closed lower/left boundary and bottom-left corner
            AddSeg(-0.5, -0.5, 0.25, 0.25, 1);
            AddSeg(-0.5, 0.1, -0.5, 0.4, 2);
            AddSeg(-0.2, -0.5, 0.4, -0.5, 3);
            // Adjacent hot pixels (-1, 0), (0, -1), (-1, -1) so queryHits would have multiple nearby pixels
            AddSeg(-1.2, 0.0, -1.1, 0.1, 4);
            AddSeg(0.0, -1.2, 0.1, -1.1, 5);
            AddSeg(-1.2, -1.2, -1.1, -1.1, 6);
            // Isolated 2-pixel segment (ka != kb, queryHits.Count == 2) so non-incremental Rounds >= 2 also hits qCount == 2
            AddSeg(-10.0, 0.0, -9.0, 0.0, 7);

            // Multi-round SRR cluster nearby (triggers Rounds >= 2 with hot pixel insertions near origin)
            for (int k = 0; k < 12; ++k) {
                double off = 0.08 * k;
                AddSeg(2.0, 0.05 + off, 12.0, 2.5 - 0.12 * k, 10 + k);
                AddSeg(2.2 + 0.3 * k, -0.4, 11.8 - 0.2 * k, 3.1, 30 + k);
            }

            var fast = SnapRounding2.Apply(inp, 1.0);
            var slow = SnapRounding2.ApplyWithRouteEndpointOption(inp, 1.0, disableRouteEndpointFastPath: true);
            AssertBitIdentical(slow, fast);
            Assert.True(fast.Rounds >= 2, $"Expected multi-round SRR to test incremental ka==kb path, got Rounds={fast.Rounds}");
            Assert.Equal(7L, fast.WorkRouteEndpointFastHits);
            Assert.Equal(0L, fast.WorkPixelTreeFallbacks);
            // Kills Mutant J/E (setting chainChanged[segIdx] = true on ka == kb in an incremental round) and verifies R2+ work parity.
            Assert.Equal(slow.WorkReroutedSegmentsR2Plus, fast.WorkReroutedSegmentsR2Plus);
            Assert.Equal(slow.WorkChangedChainsR2Plus, fast.WorkChangedChainsR2Plus);
            Assert.Equal(slow.WorkCriticalFullTreeQueries, fast.WorkCriticalFullTreeQueries);
            Assert.Equal(slow.WorkCriticalDeltaTreeQueries, fast.WorkCriticalDeltaTreeQueries);

            // Also verify non-incremental multi-round parity (DisableIncrementalForTests=true), including WorkReroutedSegmentsR2Plus
            // inside both the ka == kb (markers 1..6) and qCount == 2 (marker 7) branches.
            var noIncFast = SnapRounding2.ApplyWithRouteAndIncrementalOptions(inp, 1.0, disableRouteEndpointFastPath: false, disableIncrementalForTests: true);
            var noIncSlow = SnapRounding2.ApplyWithRouteAndIncrementalOptions(inp, 1.0, disableRouteEndpointFastPath: true, disableIncrementalForTests: true);
            AssertBitIdentical(noIncSlow, noIncFast);
            Assert.Equal(noIncSlow.WorkReroutedSegmentsR2Plus, noIncFast.WorkReroutedSegmentsR2Plus);
            Assert.Equal(7L * noIncFast.Rounds, noIncFast.WorkRouteEndpointFastHits);

            var mi = ToOracleInput(inp, 1.0);
            var cdt = new ConstrainedDelaunayMesh2Candidate().Run(mi);
            Assert.Equal(Mesh2Status.Success, cdt.Status);
            var report = Oracle.Check(mi, cdt, new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(report.Ok, report.ToString());
        }

        [Fact]
        public void SharedBoundaryTwoPixelFastPath_AllDirectionsAndBigIntHitCount2_MatchFallback()
        {
            // Exercises ka != kb when pa lies on the exact shared boundary between P(ka) and P(kb) so entry(ka) == entry(kb) == 0
            // and exit(ka) == 0 < 1 == exit(kb) in all 4 cardinal + diagonal directions, for both qCount == 2 (normal scale)
            // and qCount >= 3 -> hitCount == 2 in the BigInteger branch (non-dyadic large scale where useLong == false).
            foreach (double scale in new[] { 1.0, 1e12 }) {
                var inp = new ConstrainedMesh2Input();
                double w = scale;
                void AddSeg(double x0, double y0, double x1, double y1, int m)
                {
                    int a = inp.Points.Count; inp.Points.Add(new Vector2d(x0 * w, y0 * w));
                    int b = inp.Points.Count; inp.Points.Add(new Vector2d(x1 * w, y1 * w));
                    inp.Segments.Add(new Mesh2Segment(a, b, m));
                }

                // 1. ka = (1, 0), kb = (0, 0), pa = (0.5, 0) on shared boundary (entry(ka)=entry(kb)=0, exit(ka)=0 < exit(kb)=1)
                AddSeg(0.5, 0.0, 0.0, 0.0, 1);
                // 2. ka = (0, 0), kb = (1, 0) reversed direction
                AddSeg(0.0, 4.0, 0.5, 4.0, 2);
                // 3. ka = (0, 9), kb = (0, 8), pa = (0, 8.5) on shared bottom boundary of ka
                AddSeg(0.0, 8.5, 0.0, 8.0, 3);
                // 4. ka = (0, 12), kb = (0, 13) upward
                AddSeg(0.0, 12.0, 0.0, 12.5, 4);
                // 5. Diagonal corner: pa = (10.5, 10.5) -> ka = (11, 11), pb = (10.0, 10.0) -> kb = (10, 10)
                //    entry(ka)=entry(kb)=0, exit(ka)=0 < exit(kb)=1
                AddSeg(10.5, 10.5, 10.0, 10.0, 5);
                // 6. Diagonal reverse: pa = (20.0, 20.0) -> (20, 20), pb = (20.5, 20.5) -> (21, 21)
                AddSeg(20.0, 20.0, 20.5, 20.5, 6);

                // 7. qCount >= 3 shrinking to hitCount == 2: segment (30.1, 30.1) -> (31.2, 30.1) with a nearby non-meeting
                //    hot pixel at (30, 31) inside the 1.5-pixel QueryHotTree corridor.
                AddSeg(30.1, 30.1, 31.2, 30.1, 7);
                inp.Points.Add(new Vector2d(30.0 * w, 31.0 * w)); // extra hot pixel in corridor that segment 7 misses

                // 8. Also test a 3-pixel collinear segment (kills mutating qCount == 2 -> qCount >= 2 and hitCount == 2 -> hitCount >= 2)
                AddSeg(40.0, 0.0, 42.0, 0.0, 8);
                inp.Points.Add(new Vector2d(41.0 * w, 0.0)); // hot pixel strictly in the middle of segment 8

                var fast = SnapRounding2.Apply(inp, w);
                var slow = SnapRounding2.ApplyWithRouteEndpointOption(inp, w, disableRouteEndpointFastPath: true);
                AssertBitIdentical(slow, fast);
                // Segments 1..6 hit queryHits.Count == 2 and segment 7 hits BigInteger hitCount == 2; segment 8 has 3 met pixels.
                Assert.Equal(7L, fast.WorkRouteEndpointFastHits);
                Assert.Equal(0L, fast.WorkPixelTreeFallbacks);
                // Segment 8 must be split at middle hot pixel (41, 0) into 2 output segments
                Assert.Equal(2, fast.Result.Segments.Count(s => s.Marker == 8));
            }
        }

        [Fact]
        public void EndpointMeetsSkip_ThreePlusMetPixels_MatchesFallbackInUseLongAndBigInt()
        {
            // Segments meeting >= 3 hot pixels whose endpoints sit on exact half-pixel boundaries (MeetsFilter == 0),
            // exercising the endpoint skip in both useLong (w = 0.25) and BigInteger (w = 1e-7 * 1e18 / decimalPlaces) branches.
            foreach (double scale in new[] { 1.0, 1e14 }) {
                var inp = new ConstrainedMesh2Input();
                double w = 0.25 * scale;
                // Horizontal and slanted chains with endpoints on exact half-pixel lines (-0.5w, +0.5w) and intermediate crossings
                for (int k = 0; k < 6; ++k) {
                    int a = inp.Points.Count; inp.Points.Add(new Vector2d(-0.5 * w, (k * 2 - 0.5) * w));
                    int b = inp.Points.Count; inp.Points.Add(new Vector2d(10.5 * w, (k * 2 + 2.5) * w));
                    inp.Segments.Add(new Mesh2Segment(a, b, 10 + k));
                }
                for (int k = 0; k < 6; ++k) {
                    int a = inp.Points.Count; inp.Points.Add(new Vector2d((k * 2 - 0.5) * w, -0.5 * w));
                    int b = inp.Points.Count; inp.Points.Add(new Vector2d((k * 2 + 1.5) * w, 12.5 * w));
                    inp.Segments.Add(new Mesh2Segment(a, b, 20 + k));
                }
                var fast = SnapRounding2.Apply(inp, w);
                var slow = SnapRounding2.ApplyWithRouteEndpointOption(inp, w, disableRouteEndpointFastPath: true);
                AssertBitIdentical(slow, fast);
                Assert.True(fast.Crossings > 0);
                Assert.Equal(0L, fast.WorkPixelTreeFallbacks);
            }
        }

        [Fact]
        public void BuildPixelNode_ExponentialClusterTriggersDepth32Fallback_AndMatchesFallbackAndOracle()
        {
            // Distinct hot pixels with exponentially spaced X coordinates x_i = 2^i (i = 0..36), a 24-pixel dense cluster
            // near the origin, and a connected negative outlier (-(2^36), -(2^35)) exercising unsigned span arithmetic.
            // Every midpoint split on X peels off one outlier pixel until depth == 32 triggers the MergeSortPixels
            // balanced fallback (keeping max depth <= 59 < queryStack.Length == 128).
            var inp = new ConstrainedMesh2Input();
            for (int i = 0; i < 24; ++i) {
                inp.Points.Add(new Vector2d(i * 1.0, (i % 5) * 1.0));
            }
            for (int e = 5; e <= 36; ++e) {
                inp.Points.Add(new Vector2d((double)(1L << e), 0.0));
            }
            int negIdx = inp.Points.Count;
            inp.Points.Add(new Vector2d(-(double)(1L << 36), -(double)(1L << 35)));
            for (int i = 0; i + 1 < 24; ++i)
                inp.Segments.Add(new Mesh2Segment(i, i + 1, 1));
            inp.Segments.Add(new Mesh2Segment(0, 24, 2));
            inp.Segments.Add(new Mesh2Segment(24, negIdx - 1, 3));
            inp.Segments.Add(new Mesh2Segment(0, negIdx, 4));

            var fast = SnapRounding2.Apply(inp, 1.0);
            var slow = SnapRounding2.ApplyWithRouteEndpointOption(inp, 1.0, disableRouteEndpointFastPath: true);
            AssertBitIdentical(slow, fast);
            // Independent Class 15 pin directly against origin/master (ae860b86) + exact split counts.
            Assert.Equal(0x48CDEB68C18D740FUL, HashResult(fast));
            Assert.Equal(57, fast.Result.Points.Count);
            Assert.Equal(5, fast.Result.Segments.Count(s => s.Marker == 2));
            Assert.Equal(31, fast.Result.Segments.Count(s => s.Marker == 3));
            Assert.Equal(1, fast.Result.Segments.Count(s => s.Marker == 4));
            Assert.Equal(1L, fast.WorkPixelTreeFallbacks);
            Assert.Equal(1L, fast.WorkRouteEndpointFastHits);

            // Companion 31-step exponential input (e = 5..35): peaks at depth 31 (< 32), so WorkPixelTreeFallbacks == 0L
            // (kills mutating `depth >= 32` to `depth >= 31`, complementing the 32-step pin that kills `depth >= 33`).
            var inp31 = new ConstrainedMesh2Input();
            for (int i = 0; i < 24; ++i) inp31.Points.Add(new Vector2d(i * 1.0, (i % 5) * 1.0));
            for (int e = 5; e <= 35; ++e) inp31.Points.Add(new Vector2d((double)(1L << e), 0.0));
            for (int i = 0; i + 1 < 24; ++i) inp31.Segments.Add(new Mesh2Segment(i, i + 1, 1));
            inp31.Segments.Add(new Mesh2Segment(24, inp31.Points.Count - 1, 3));
            var sr31 = SnapRounding2.Apply(inp31, 1.0);
            Assert.Equal(0L, sr31.WorkPixelTreeFallbacks);
            Assert.Equal(30, sr31.Result.Segments.Count(s => s.Marker == 3));

            // Purely vertical (spanX == 0, 41 distinct pixels) and purely horizontal (spanY == 0, 41 distinct pixels)
            // line sets: kills flipping `axis = spanX >= spanY ? 0 : 1` to the shorter axis.
            foreach (bool vertical in new[] { true, false }) {
                var line = new ConstrainedMesh2Input();
                for (int i = 0; i <= 40; ++i)
                    line.Points.Add(vertical ? new Vector2d(0.0, i * 1.0) : new Vector2d(i * 1.0, 0.0));
                line.Segments.Add(new Mesh2Segment(0, 40, 77));
                var lr = SnapRounding2.Apply(line, 1.0);
                var lrOff = SnapRounding2.ApplyWithRouteEndpointOption(line, 1.0, disableRouteEndpointFastPath: true);
                AssertBitIdentical(lrOff, lr);
                Assert.Equal(41, lr.Result.Points.Count);
                Assert.Equal(40, lr.Result.Segments.Count(s => s.Marker == 77));
                Assert.Equal(0L, lr.WorkPixelTreeFallbacks);
            }

            // Also test a dense multi-round SRR mesh exercising Restore() with BuildPixelNode.
            var dense = new ConstrainedMesh2Input();
            for (int k = 0; k < 24; ++k) {
                double off = 0.08 * k;
                int a = dense.Points.Count; dense.Points.Add(new Vector2d(0.0, 0.05 + off));
                int b = dense.Points.Count; dense.Points.Add(new Vector2d(12.0, 3.2 - 0.11 * k));
                dense.Segments.Add(new Mesh2Segment(a, b, 100 + k));
                int c = dense.Points.Count; dense.Points.Add(new Vector2d(0.2 + 0.35 * k, -0.4));
                int d = dense.Points.Count; dense.Points.Add(new Vector2d(11.8 - 0.25 * k, 3.6));
                dense.Segments.Add(new Mesh2Segment(c, d, 200 + k));
            }
            var dFast = SnapRounding2.Apply(dense, 1.0);
            var dSlow = SnapRounding2.ApplyWithRouteEndpointOption(dense, 1.0, disableRouteEndpointFastPath: true);
            AssertBitIdentical(dSlow, dFast);
            Assert.True(dFast.Rounds >= 2 && (dFast.Spread + dFast.Widened) > 0,
                $"Expected multi-round SRR with Restore activity, got Rounds={dFast.Rounds}, Spread={dFast.Spread}, Widened={dFast.Widened}");
            Assert.Equal(0L, dFast.WorkPixelTreeFallbacks);
            var mi = ToOracleInput(dense, 1.0);
            var cdt = new ConstrainedDelaunayMesh2Candidate().Run(mi);
            Assert.Equal(Mesh2Status.Success, cdt.Status);
            var report = Oracle.Check(mi, cdt, new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(report.Ok, report.ToString());
        }

        static ConstrainedMesh2Input BuildRingGrid(int side, int vertsPerRing)
        {
            var inp = new ConstrainedMesh2Input();
            for (int ry = 0; ry < side; ++ry) {
                for (int rx = 0; rx < side; ++rx) {
                    double cx = rx * 10.0 + 5.0, cy = ry * 10.0 + 5.0;
                    var ring = new int[vertsPerRing];
                    for (int k = 0; k < vertsPerRing; ++k) {
                        double ang = 2.0 * Math.PI * k / vertsPerRing + 0.013 * (rx + 3 * ry);
                        double rad = 3.5 + 0.4 * Math.Cos(5.0 * ang);
                        ring[k] = inp.Points.Count;
                        inp.Points.Add(new Vector2d(cx + rad * Math.Cos(ang), cy + rad * Math.Sin(ang)));
                    }
                    inp.Rings.Add(new Mesh2Ring(ring, false, marker: rx + ry * side + 1));
                }
            }
            return inp;
        }

        [Fact]
        public void PixelTree_QueryNodeVisits_ScaleSubQuadratically_AcrossGridThinStripsAndOutlier()
        {
            // 1. Uniform k x k ring grid (360 -> 1,440 segments, 4x input): O(m log H) node-visit growth (< 6.5x).
            var small = BuildRingGrid(6, 10);
            var large = BuildRingGrid(12, 10);
            var srSmall = SnapRounding2.Apply(small, 0.125);
            var srLarge = SnapRounding2.Apply(large, 0.125);
            Assert.Equal(0L, srSmall.WorkPixelTreeFallbacks);
            Assert.Equal(0L, srLarge.WorkPixelTreeFallbacks);
            double growth = (double)srLarge.WorkPixelTreeNodeVisits / Math.Max(1L, srSmall.WorkPixelTreeNodeVisits);
            Assert.True(srSmall.WorkPixelTreeNodeVisits > 0 && growth < 6.5,
                $"Expected sub-quadratic 4x-input PixelTree node-visit growth (< 6.5x), got {growth:F2}x ({srSmall.WorkPixelTreeNodeVisits} -> {srLarge.WorkPixelTreeNodeVisits})");

            // 2. Tall vertical thin strip with narrow non-zero X span (x in [0, 32], y in [0, 2000], 400 disjoint segments)
            //    and symmetric horizontal thin strip: kills `axis = spanX > 0 ? 0 : 1` (splitting narrow X before long Y
            //    forces every segment spanning x in [0, 32] to traverse every X-column subtree).
            foreach (bool verticalStrip in new[] { true, false }) {
                var strip = new ConstrainedMesh2Input();
                for (int k = 0; k < 400; ++k) {
                    double u0 = (k % 16) * 0.5;
                    double u1 = 24.0 + (k % 16) * 0.5;
                    double v = k * 5.0;
                    int a = strip.Points.Count;
                    int b = a + 1;
                    if (verticalStrip) {
                        strip.Points.Add(new Vector2d(u0, v));
                        strip.Points.Add(new Vector2d(u1, v));
                    } else {
                        strip.Points.Add(new Vector2d(v, u0));
                        strip.Points.Add(new Vector2d(v, u1));
                    }
                    strip.Segments.Add(new Mesh2Segment(a, b, 1));
                }
                var srStrip = SnapRounding2.Apply(strip, 1.0);
                var srStripOff = SnapRounding2.ApplyWithRouteEndpointOption(strip, 1.0, disableRouteEndpointFastPath: true);
                AssertBitIdentical(srStripOff, srStrip);
                Assert.Equal(0L, srStrip.WorkPixelTreeFallbacks);
                Assert.True(srStrip.WorkPixelTreeNodeVisits > 0 && srStrip.WorkPixelTreeNodeVisits < 35 * 400L,
                    $"verticalStrip={verticalStrip}: expected O(m log H) PixelTree visits (< 14000), got {srStrip.WorkPixelTreeNodeVisits}");
            }

            // 3. Cluster + far outlier: midpoint split isolates the far outlier cleanly without degrading cluster queries.
            var clusterOutlier = BuildRingGrid(6, 10); // 360 segments in [0, 60]^2
            int oa = clusterOutlier.Points.Count; clusterOutlier.Points.Add(new Vector2d(1e6, 1e6));
            int ob = clusterOutlier.Points.Count; clusterOutlier.Points.Add(new Vector2d(1e6 + 2.0, 1e6 + 2.0));
            clusterOutlier.Segments.Add(new Mesh2Segment(oa, ob, 999));
            var co = SnapRounding2.Apply(clusterOutlier, 0.125);
            var coOff = SnapRounding2.ApplyWithRouteEndpointOption(clusterOutlier, 0.125, disableRouteEndpointFastPath: true);
            AssertBitIdentical(coOff, co);
            Assert.Equal(0L, co.WorkPixelTreeFallbacks);
            Assert.True(co.WorkPixelTreeNodeVisits > 0 && co.WorkPixelTreeNodeVisits < 40 * 361L,
                $"Expected O(m log H) PixelTree visits on cluster+outlier, got {co.WorkPixelTreeNodeVisits}");
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void RouteEndpointAndPixelTree_SimilarityAll2D_MatchesFallbackAndPassesOracle(string name)
        {
            var s = Similarity.All2D().First(x => x.Name == name);
            var raw = BuildDyadicDiamondsAndLattice();
            var transformed = new ConstrainedMesh2Input();
            foreach (var p in raw.Points) {
                var tp = s.Apply(new Vector3d(p.x, p.y, 0.0));
                transformed.Points.Add(new Vector2d(tp.x, tp.y));
            }
            foreach (var seg in raw.Segments) transformed.Segments.Add(seg);
            foreach (var ring in raw.Rings) transformed.Rings.Add(new Mesh2Ring((int[])ring.Vertices.Clone(), ring.Hole, ring.Marker, ring.Locked));

            double tol = s.Scale * 0.25;
            var fast = SnapRounding2.Apply(transformed, tol);
            var slow = SnapRounding2.ApplyWithRouteEndpointOption(transformed, tol, disableRouteEndpointFastPath: true);
            AssertBitIdentical(slow, fast);
            Assert.True(fast.WorkRouteEndpointFastHits > 0);

            var mi = ToOracleInput(transformed, tol);
            var output = new ConstrainedDelaunayMesh2Candidate().Run(mi);
            Assert.Equal(Mesh2Status.Success, output.Status);
            var report = Oracle.Check(mi, output, new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(report.Ok, name + ": " + report);
        }

        [Fact]
        public void RouteEndpointAndPixelTree_PowerOfTwoScale_ReuseAndConcurrentCalls_AreBitIdentical()
        {
            var baseInput = BuildDyadicDiamondsAndLattice();
            double baseW = 0.25;
            var baseSr = SnapRounding2.Apply(baseInput, baseW);
            foreach (int k in new[] { -20, -7, 7, 20 }) {
                double scale = Math.Pow(2.0, k);
                var scaled = new ConstrainedMesh2Input();
                foreach (var p in baseInput.Points) scaled.Points.Add(new Vector2d(p.x * scale, p.y * scale));
                foreach (var seg in baseInput.Segments) scaled.Segments.Add(seg);
                foreach (var ring in baseInput.Rings) scaled.Rings.Add(new Mesh2Ring((int[])ring.Vertices.Clone(), ring.Hole, ring.Marker, ring.Locked));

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

            // Reuse A -> B -> A via ConstrainedDelaunayMesh2
            var other = new ConstrainedMesh2Input();
            other.Points.Add(new Vector2d(0, 0)); other.Points.Add(new Vector2d(5, 0));
            other.Points.Add(new Vector2d(5, 5)); other.Points.Add(new Vector2d(0, 5));
            other.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false));
            var mesher = new ConstrainedDelaunayMesh2 { SnapTolerance = baseW };
            var a1 = mesher.Compute(baseInput);
            var b1 = mesher.Compute(other);
            var a2 = mesher.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, a1.Status);
            Assert.Equal(Triangulation2Status.Success, b1.Status);
            Assert.Equal(Triangulation2Status.Success, a2.Status);
            Assert.Equal(a1.Mesh.Triangles.Count, a2.Mesh.Triangles.Count);
            for (int i = 0; i < a1.Mesh.Vertices.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a1.Mesh.Vertices[i].x), BitConverter.DoubleToInt64Bits(a2.Mesh.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a1.Mesh.Vertices[i].y), BitConverter.DoubleToInt64Bits(a2.Mesh.Vertices[i].y));
            }

            // Concurrent determinism
            ulong refHash = HashResult(baseSr);
            var hashes = new ulong[8];
            Parallel.For(0, hashes.Length, i => {
                hashes[i] = HashResult(SnapRounding2.Apply(baseInput, baseW));
            });
            for (int i = 0; i < hashes.Length; ++i) Assert.Equal(refHash, hashes[i]);
        }

        [Fact]
        public void BuildPixelNode_DuplicatePixels_FallsBackToMedianWithoutOutOfRange()
        {
            // Defense-in-depth pin for Review Finding 1: if duplicate pixels ever reach BuildPixelNode,
            // span == 0 produces mid == hi and must fall back to lo + (len >> 1) without reading pts[hi].
            var dupes = new (long x, long y)[40];
            for (int i = 0; i < dupes.Length; ++i) dupes[i] = (7L, -3L);
            int nodes = SnapRounding2.BuildPixelTreeNodeCountForTests(dupes);
            Assert.Equal(7, nodes);
        }
    }
}
