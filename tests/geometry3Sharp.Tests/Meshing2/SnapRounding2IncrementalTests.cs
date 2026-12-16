// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit tests for incremental SRR rounds (r >= 2) and 1-step adjacency skip in SnapRounding2 (#2852):
    /// origin/master golden bit-identity pins (both 64-bit long and BigInteger paths, Rings, CollapsedSegments,
    /// Spread/ForcedSpread, UTM far-from-origin), round-tree compaction default and boundary pins, n->4n work-count
    /// scaling pin, 1-step corner-contact exactness, unchanged-chain delta-critical hit witness, decimal-grid alignment,
    /// 2^k scale bit-identity, instance reuse, and multi-threaded determinism.
    /// </summary>
    public class SnapRounding2IncrementalTests
    {
        sealed class Rng
        {
            ulong s;
            public Rng(ulong seed) { s = 0x9E3779B97F4A7C15UL ^ seed; }
            public double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
        }

        static ConstrainedMesh2Input MakeLocalizedClusterPlusBackground(
            int bgCount, int clusterPairs, ulong seed,
            bool addTinyExponent = false, bool dyadicCoords = false,
            bool addRingAndCollapsed = false, double ox = 0.0, double oy = 0.0)
        {
            var input = new ConstrainedMesh2Input();
            var rng = new Rng(seed);
            double Q(double v) => dyadicCoords ? Math.Round(v * 256.0) / 256.0 : v;
            if (addTinyExponent) {
                // Force global emin <= -60 so W > 2^40 and RouteAll takes the general BigInteger + EntryInterval path.
                int a = input.Points.Count;
                double tiny = Math.Pow(2.0, -60);
                input.Points.Add(new Vector2d(tiny, 0.0));
                input.Points.Add(new Vector2d(0.5, tiny));
                input.Segments.Add(new Mesh2Segment(a, a + 1, 9));
            }
            for (int k = 0; k < bgCount; ++k) {
                double x0 = 20.0 + (k % 20) * 4.0 + rng.Next() * 0.4;
                double y0 = (k / 20) * 5.0 + rng.Next() * 0.4;
                int a = input.Points.Count;
                input.Points.Add(new Vector2d(Q(x0 + ox), Q(y0 + oy)));
                input.Points.Add(new Vector2d(Q(x0 + 2.2 + rng.Next() * 0.4 + ox), Q(y0 + 1.8 + rng.Next() * 0.4 + oy)));
                input.Segments.Add(new Mesh2Segment(a, a + 1, 1));
            }
            for (int k = 0; k < clusterPairs; ++k) {
                double t = (k + 0.5) / clusterPairs;
                int a = input.Points.Count;
                input.Points.Add(new Vector2d(Q(0.05 + 0.25 * rng.Next() + ox), Q(t * 9.6 + 0.2 + oy)));
                input.Points.Add(new Vector2d(Q(9.95 - 0.25 * rng.Next() + ox), Q((1.0 - t) * 9.6 + 0.2 + oy)));
                input.Segments.Add(new Mesh2Segment(a, a + 1, 2));

                int c = input.Points.Count;
                input.Points.Add(new Vector2d(Q(t * 9.6 + 0.2 + ox), Q(0.05 + 0.25 * rng.Next() + oy)));
                input.Points.Add(new Vector2d(Q((1.0 - t) * 9.6 + 0.2 + ox), Q(9.95 - 0.25 * rng.Next() + oy)));
                input.Segments.Add(new Mesh2Segment(c, c + 1, 3));
            }
            if (addRingAndCollapsed) {
                int r0 = input.Points.Count;
                input.Points.Add(new Vector2d(ox - 2.0, oy - 2.0));
                input.Points.Add(new Vector2d(ox + 105.0, oy - 2.0));
                input.Points.Add(new Vector2d(ox + 105.0, oy + 20.0));
                input.Points.Add(new Vector2d(ox - 2.0, oy + 20.0));
                input.Rings.Add(new Mesh2Ring(new[] { r0, r0 + 1, r0 + 2, r0 + 3 }, false));
                int c0 = input.Points.Count;
                input.Points.Add(new Vector2d(ox + 15.01, oy + 15.01));
                input.Points.Add(new Vector2d(ox + 15.02, oy + 15.02));
                input.Segments.Add(new Mesh2Segment(c0, c0 + 1, 7));
            }
            return input;
        }

        static ulong HashSnapResult(SnapRounding2 sr)
        {
            var res = sr.Result;
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)res.Points.Count);
            foreach (var p in res.Points) {
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
            }
            Mix((ulong)res.Segments.Count);
            foreach (var s in res.Segments) {
                Mix((ulong)(uint)s.A); Mix((ulong)(uint)s.B); Mix((ulong)(uint)s.Marker); Mix(s.Locked ? 1UL : 0UL);
                var orig = sr.Origins(res.Points[s.A], res.Points[s.B]);
                Mix((ulong)orig.Count);
                foreach (var o in orig) {
                    Mix((ulong)BitConverter.DoubleToInt64Bits(o.a.x)); Mix((ulong)BitConverter.DoubleToInt64Bits(o.a.y));
                    Mix((ulong)BitConverter.DoubleToInt64Bits(o.b.x)); Mix((ulong)BitConverter.DoubleToInt64Bits(o.b.y));
                }
            }
            Mix((ulong)res.Rings.Count);
            foreach (var r in res.Rings) {
                Mix((ulong)r.Vertices.Length); Mix(r.Hole ? 1UL : 0UL);
                foreach (var v in r.Vertices) Mix((ulong)(uint)v);
            }
            return h;
        }

        static Mesh2Input ToOracleInput(ConstrainedMesh2Input src, double snapTol)
        {
            var pts = new double[2 * src.Points.Count];
            for (int i = 0; i < src.Points.Count; ++i) { pts[2 * i] = src.Points[i].x; pts[2 * i + 1] = src.Points[i].y; }
            var mi = Generators.Literal(pts);
            mi.SnapTolerance = snapTol;
            foreach (var s in src.Segments) mi.Segments.Add(new SegmentInput(s.A, s.B, s.Marker, s.Locked));
            return mi;
        }

        static void AssertSnapBitIdentical(SnapRounding2 expected, SnapRounding2 actual, string label)
        {
            Assert.Equal(expected.Rounds, actual.Rounds);
            Assert.Equal(expected.Crossings, actual.Crossings);
            Assert.Equal(expected.Spread, actual.Spread);
            Assert.Equal(expected.Widened, actual.Widened);
            Assert.Equal(expected.ForcedSpread, actual.ForcedSpread);
            Assert.Equal(expected.CollapsedSegments, actual.CollapsedSegments);
            Assert.Equal(expected.CollapsedRings, actual.CollapsedRings);
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.MaxDisplacement), BitConverter.DoubleToInt64Bits(actual.MaxDisplacement));

            var a = expected.Result;
            var b = actual.Result;
            Assert.True(a.Points.Count == b.Points.Count, $"{label}: Points.Count {a.Points.Count} vs {b.Points.Count}");
            for (int i = 0; i < a.Points.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Points[i].x), BitConverter.DoubleToInt64Bits(b.Points[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Points[i].y), BitConverter.DoubleToInt64Bits(b.Points[i].y));
            }
            Assert.True(a.Segments.Count == b.Segments.Count, $"{label}: Segments.Count {a.Segments.Count} vs {b.Segments.Count}");
            for (int i = 0; i < a.Segments.Count; ++i) {
                Assert.Equal(a.Segments[i].A, b.Segments[i].A);
                Assert.Equal(a.Segments[i].B, b.Segments[i].B);
                Assert.Equal(a.Segments[i].Marker, b.Segments[i].Marker);
                Assert.Equal(a.Segments[i].Locked, b.Segments[i].Locked);
                var p = a.Points[a.Segments[i].A];
                var q = a.Points[a.Segments[i].B];
                var oa = expected.Origins(p, q);
                var ob = actual.Origins(p, q);
                Assert.Equal(oa.Count, ob.Count);
                for (int k = 0; k < oa.Count; ++k) Assert.Equal(oa[k], ob[k]);
            }
            Assert.Equal(a.Rings.Count, b.Rings.Count);
            for (int i = 0; i < a.Rings.Count; ++i) {
                Assert.Equal(a.Rings[i].Hole, b.Rings[i].Hole);
                Assert.Equal(a.Rings[i].Vertices, b.Rings[i].Vertices);
            }
        }

        [Fact]
        public void OriginMasterGolden_BitIdenticalAcrossLongBigIntRingsCollapsedAndUtm()
        {
            // Golden reference values recorded directly on origin/master (0434aa0aacdd41a2b7c226fa6eec7fb25c9a1319)
            // so identity is pinned independently of DisableIncrementalForTests.
            var dyadic = MakeLocalizedClusterPlusBackground(40, 18, 285201, dyadicCoords: true);
            var srDyadic = SnapRounding2.Apply(dyadic, 0.0625);
            Assert.Equal(3, srDyadic.Rounds);
            Assert.Equal(630, srDyadic.Crossings);
            Assert.Equal(2, srDyadic.Spread);
            Assert.Equal(0, srDyadic.Widened);
            Assert.Equal(13, srDyadic.ForcedSpread);
            Assert.Equal(0, srDyadic.CollapsedSegments);
            Assert.Equal(0, srDyadic.CollapsedRings);
            Assert.Equal(0x3FA0000000000000L, BitConverter.DoubleToInt64Bits(srDyadic.MaxDisplacement));
            Assert.Equal(229, srDyadic.Result.Points.Count);
            Assert.Equal(525, srDyadic.Result.Segments.Count);
            Assert.Empty(srDyadic.Result.Rings);
            Assert.Equal(0x4DF5D289F738289CUL, HashSnapResult(srDyadic));
            Assert.True(srDyadic.WorkReroutedLongR2Plus > 0, "Expected dyadic golden case to exercise 64-bit useLong incremental path");
            Assert.Equal(0, srDyadic.WorkReroutedBigIntR2Plus);

            var ringsCollapsed = MakeLocalizedClusterPlusBackground(40, 18, 285201, dyadicCoords: false, addRingAndCollapsed: true);
            var srRings = SnapRounding2.Apply(ringsCollapsed, 0.0625);
            Assert.Equal(3, srRings.Rounds);
            Assert.Equal(630, srRings.Crossings);
            Assert.Equal(2, srRings.Spread);
            Assert.Equal(0, srRings.Widened);
            Assert.Equal(13, srRings.ForcedSpread);
            Assert.Equal(1, srRings.CollapsedSegments);
            Assert.Equal(0, srRings.CollapsedRings);
            Assert.Equal(0x3F9FEC37BCC08870L, BitConverter.DoubleToInt64Bits(srRings.MaxDisplacement));
            Assert.Equal(235, srRings.Result.Points.Count);
            Assert.Equal(526, srRings.Result.Segments.Count);
            Assert.Single(srRings.Result.Rings);
            Assert.Equal(0x4CC0F7D2B8541B52UL, HashSnapResult(srRings));
            Assert.True(srRings.WorkReroutedBigIntR2Plus > 0, "Expected non-dyadic golden case to exercise BigInteger incremental path");
            Assert.Equal(0, srRings.WorkReroutedLongR2Plus);

            var utm = MakeLocalizedClusterPlusBackground(20, 16, 285209, dyadicCoords: false, ox: 632000.0, oy: 5712000.0);
            var srUtm = SnapRounding2.Apply(utm, 0.0625);
            Assert.Equal(2, srUtm.Rounds);
            Assert.Equal(496, srUtm.Crossings);
            Assert.Equal(1, srUtm.Spread);
            Assert.Equal(0, srUtm.Widened);
            Assert.Equal(3, srUtm.ForcedSpread);
            Assert.Equal(0, srUtm.CollapsedSegments);
            Assert.Equal(0, srUtm.CollapsedRings);
            Assert.Equal(0x3F9FE1269A000000L, BitConverter.DoubleToInt64Bits(srUtm.MaxDisplacement));
            Assert.Equal(153, srUtm.Result.Points.Count);
            Assert.Equal(353, srUtm.Result.Segments.Count);
            Assert.Empty(srUtm.Result.Rings);
            Assert.Equal(0x57B65D427EA8357AUL, HashSnapResult(srUtm));
        }

        [Theory]
        [InlineData(false, true, 0.0625, -1)]
        [InlineData(false, false, 0.0625, -1)]
        [InlineData(true, false, 0.0625, -1)]
        [InlineData(false, false, 0.01, 2)]
        public void IncrementalRounds_BitIdenticalToFullRounds_BothLongAndBigIntegerPaths(bool tinyExp, bool dyadic, double tol, int decPlaces)
        {
            var input = MakeLocalizedClusterPlusBackground(bgCount: 40, clusterPairs: 18, seed: 285201, addTinyExponent: tinyExp, dyadicCoords: dyadic);
            var full = SnapRounding2.ApplyWithOptions(input, tol, disableIncrementalForTests: true, decimalPlaces: decPlaces);
            var inc = SnapRounding2.ApplyWithOptions(input, tol, disableIncrementalForTests: false, decimalPlaces: decPlaces);

            Assert.True(inc.Rounds >= 2, $"Expected multi-round SRR, got Rounds={inc.Rounds}");
            AssertSnapBitIdentical(full, inc, $"tinyExp={tinyExp}, dyadic={dyadic}, tol={tol}, dec={decPlaces}");
            if (dyadic && !tinyExp && decPlaces < 0)
                Assert.True(inc.WorkReroutedLongR2Plus > 0, "Expected dyadic case to hit 64-bit useLong incremental path");
            else
                Assert.True(inc.WorkReroutedBigIntR2Plus > 0, "Expected non-dyadic/tinyExp/decimal case to hit BigInteger incremental path");

            if (decPlaces < 0) {
                var mi = ToOracleInput(input, tol);
                var output = new ConstrainedDelaunayMesh2Candidate().Run(mi);
                Assert.Equal(Mesh2Status.Success, output.Status);
                Assert.True(output.Triangles.Length > 0);
                var report = Oracle.Check(mi, output, new OracleExpect { Milestone = Milestone.M2 });
                Assert.True(report.Ok, report.ToString());
            } else {
                var cdt = new ConstrainedDelaunayMesh2 { OutputDecimalPlaces = decPlaces }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, cdt.Status);
                Assert.True(cdt.Mesh.Triangles.Count > 0);
                double scale = Math.Pow(10.0, decPlaces);
                foreach (var v in cdt.Mesh.Vertices) {
                    Assert.False(double.IsNaN(v.x) || double.IsInfinity(v.x));
                    Assert.False(double.IsNaN(v.y) || double.IsInfinity(v.y));
                    Assert.True(Math.Abs(v.x * scale - Math.Round(v.x * scale)) < 1e-9, $"x={v.x} not aligned to 10^-{decPlaces}");
                    Assert.True(Math.Abs(v.y * scale - Math.Round(v.y * scale)) < 1e-9, $"y={v.y} not aligned to 10^-{decPlaces}");
                }
                Assert.Equal(inc.Result.Points.Count, cdt.Mesh.Vertices.Count);
            }
        }

        [Fact]
        public void RoundTreeCompaction_DefaultCapBoundaryAndExactness()
        {
            Assert.Equal(16, SnapRounding2.DefaultMaxRoundTrees);
            var input = MakeLocalizedClusterPlusBackground(bgCount: 60, clusterPairs: 26, seed: 285202);
            Assert.Throws<ArgumentOutOfRangeException>(() => SnapRounding2.ApplyWithOptions(input, 0.125, disableIncrementalForTests: false, maxRoundTrees: 0));

            var full = SnapRounding2.ApplyWithOptions(input, 0.125, disableIncrementalForTests: true);
            int r = full.Rounds;
            Assert.True(r >= 4, $"Expected >= 4 rounds to exercise compaction, got {r}");

            // At cap == r: roundTrees reaches count r in round r and never compacts (kills >= vs > mutations).
            var atCap = SnapRounding2.ApplyWithOptions(input, 0.125, disableIncrementalForTests: false, maxRoundTrees: r);
            Assert.Equal(0, atCap.WorkRoundTreeCompactions);
            AssertSnapBitIdentical(full, atCap, $"RoundTreeCompaction(max={r})");

            // Just past cap == r - 1: round r hits roundTrees.Count == r - 1 >= MaxRoundTrees and compacts once.
            var onePastCap = SnapRounding2.ApplyWithOptions(input, 0.125, disableIncrementalForTests: false, maxRoundTrees: r - 1);
            Assert.Equal(1, onePastCap.WorkRoundTreeCompactions);
            AssertSnapBitIdentical(full, onePastCap, $"RoundTreeCompaction(max={r - 1})");

            // Compaction at maxRoundTrees == 2 (exact count (r - 1) / 2) and cap == 1 (exact count r - 1).
            var compact2 = SnapRounding2.ApplyWithOptions(input, 0.125, disableIncrementalForTests: false, maxRoundTrees: 2);
            Assert.Equal((r - 1) / 2, compact2.WorkRoundTreeCompactions);
            AssertSnapBitIdentical(full, compact2, "RoundTreeCompaction(max=2)");

            var compact1 = SnapRounding2.ApplyWithOptions(input, 0.125, disableIncrementalForTests: false, maxRoundTrees: 1);
            Assert.Equal(r - 1, compact1.WorkRoundTreeCompactions);
            AssertSnapBitIdentical(full, compact1, "RoundTreeCompaction(max=1)");
        }

        [Fact]
        public void WorkCountPin_BackgroundScaling4xLeavesIncrementalR2WorkConstant()
        {
            // Scale disjoint background segments 4x (bgCount = 50 -> 200) with the exact same crossing cluster
            // (seed + cluster geometry are identical because cluster RNG runs after background, so generate cluster first).
            ConstrainedMesh2Input MakeScaled(int bgCount)
            {
                var input = new ConstrainedMesh2Input();
                var rng = new Rng(285202);
                for (int k = 0; k < 26; ++k) {
                    double t = (k + 0.5) / 26.0;
                    int a = input.Points.Count;
                    input.Points.Add(new Vector2d(0.05 + 0.25 * rng.Next(), t * 9.6 + 0.2));
                    input.Points.Add(new Vector2d(9.95 - 0.25 * rng.Next(), (1.0 - t) * 9.6 + 0.2));
                    input.Segments.Add(new Mesh2Segment(a, a + 1, 2));

                    int c = input.Points.Count;
                    input.Points.Add(new Vector2d(t * 9.6 + 0.2, 0.05 + 0.25 * rng.Next()));
                    input.Points.Add(new Vector2d((1.0 - t) * 9.6 + 0.2, 9.95 - 0.25 * rng.Next()));
                    input.Segments.Add(new Mesh2Segment(c, c + 1, 3));
                }
                for (int k = 0; k < bgCount; ++k) {
                    double x0 = 20.0 + (k % 20) * 4.0 + rng.Next() * 0.4;
                    double y0 = (k / 20) * 5.0 + rng.Next() * 0.4;
                    int a = input.Points.Count;
                    input.Points.Add(new Vector2d(x0, y0));
                    input.Points.Add(new Vector2d(x0 + 2.2 + rng.Next() * 0.4, y0 + 1.8 + rng.Next() * 0.4));
                    input.Segments.Add(new Mesh2Segment(a, a + 1, 1));
                }
                return input;
            }

            var in50 = MakeScaled(50);
            var in200 = MakeScaled(200);
            var full50 = SnapRounding2.ApplyWithOptions(in50, 0.125, disableIncrementalForTests: true);
            var inc50 = SnapRounding2.ApplyWithOptions(in50, 0.125, disableIncrementalForTests: false);
            var full200 = SnapRounding2.ApplyWithOptions(in200, 0.125, disableIncrementalForTests: true);
            var inc200 = SnapRounding2.ApplyWithOptions(in200, 0.125, disableIncrementalForTests: false);

            Assert.True(inc50.Rounds >= 3, $"Expected >= 3 rounds, got {inc50.Rounds}");
            Assert.Equal(inc50.Rounds, inc200.Rounds);
            AssertSnapBitIdentical(full50, inc50, "WorkCountPin(50)");
            AssertSnapBitIdentical(full200, inc200, "WorkCountPin(200)");

            // Scaling untouched background segments 4x leaves incremental R2+ rerouting and R2+ full-tree queries constant,
            // while full-round rerouting grows linearly with total segment count.
            Assert.True(inc50.WorkReroutedSegmentsR2Plus > 0);
            Assert.Equal(inc50.WorkReroutedSegmentsR2Plus, inc200.WorkReroutedSegmentsR2Plus);
            Assert.True(full200.WorkReroutedSegmentsR2Plus > 2 * full50.WorkReroutedSegmentsR2Plus,
                $"Expected full R2+ work to scale with background: full200={full200.WorkReroutedSegmentsR2Plus} vs full50={full50.WorkReroutedSegmentsR2Plus}");
            Assert.True(inc200.WorkReroutedSegmentsR2Plus < full200.WorkReroutedSegmentsR2Plus / 3,
                $"Expected incremental rounds to skip untouched segments: reroutedR2+={inc200.WorkReroutedSegmentsR2Plus} vs fullR2+={full200.WorkReroutedSegmentsR2Plus}");
            Assert.True(inc200.WorkCriticalDeltaTreeQueries > 0, "Expected unchanged chains in rounds 2+ to query latestDeltaTree");
            Assert.True(inc200.WorkCriticalOneStepSkipped > 0, "Expected 1-step pixel-adjacent edges to be skipped in Critical()");
            // Full-tree queries in R2+ are unchanged between bg=50 and bg=200 (only round 1 sees the extra background non-1-step edges),
            // and inc200 performs far fewer full-tree queries than full200 (kills missing chainChanged[segIdx] = false reset).
            Assert.True(inc200.WorkCriticalFullTreeQueries < full200.WorkCriticalFullTreeQueries / 2,
                $"Expected < 50% full-tree Critical() queries: inc={inc200.WorkCriticalFullTreeQueries} vs full={full200.WorkCriticalFullTreeQueries}");
        }

        [Fact]
        public void OneStepAdjacency_NeverCrossesThirdPixelInterior()
        {
            // Exhaustive check over all 9 neighbor steps (dx, dy) in {-1, 0, 1}^2 and all pixels in [-2, 2]^2:
            // MeetsPixelCentreInterior(p, q, h) must be identically false for every h != p, h != q.
            var p = (0L, 0L);
            for (long dx = -1; dx <= 1; ++dx)
                for (long dy = -1; dy <= 1; ++dy) {
                    var q = (dx, dy);
                    for (long hx = -2; hx <= 2; ++hx)
                        for (long hy = -2; hy <= 2; ++hy) {
                            var h = (hx, hy);
                            if (h.Equals(p) || h.Equals(q)) continue;
                            Assert.False(SnapRounding2.MeetsPixelCentreInterior(p, q, h),
                                $"1-step edge {p}->{q} unexpectedly crossed interior of {h}");
                        }
                }
        }

        [Fact]
        public void UnchangedChainCrossingNewDeltaPixel_IsDetectedInIncrementalCritical()
        {
            // Sweep deterministic dense multi-round random crossing soups where unchanged chains frequently
            // pass over newly-added Restore pixels from neighboring chains: verify both bit-identity against
            // full rounds and that unchanged chains genuinely hit critical pixels in latestDeltaTree.
            int maxRounds = 0;
            long totalDeltaHits = 0;
            for (ulong seed = 1; seed <= 25; ++seed) {
                var input = new ConstrainedMesh2Input();
                var rng = new Rng(285200 + seed);
                for (int i = 0; i < 36; ++i) {
                    int a = input.Points.Count;
                    input.Points.Add(new Vector2d(rng.Next() * 6.0, rng.Next() * 6.0));
                    input.Points.Add(new Vector2d(rng.Next() * 6.0, rng.Next() * 6.0));
                    input.Segments.Add(new Mesh2Segment(a, a + 1, (i % 4) + 1));
                }
                double tol = (seed % 2 == 0) ? 0.125 : 0.0625;
                var full = SnapRounding2.ApplyWithOptions(input, tol, disableIncrementalForTests: true);
                var inc = SnapRounding2.ApplyWithOptions(input, tol, disableIncrementalForTests: false);
                AssertSnapBitIdentical(full, inc, $"DenseSoup seed={seed}");
                if (inc.Rounds > maxRounds) maxRounds = inc.Rounds;
                totalDeltaHits += inc.WorkCriticalDeltaTreeHits;
            }
            Assert.True(maxRounds >= 3, $"Expected multi-round soups, got maxRounds={maxRounds}");
            Assert.True(totalDeltaHits > 0, "Expected unchanged chains to detect critical pixels via latestDeltaTree");
        }

        [Fact]
        public void PowerOfTwoScaleBitIdentity_Reuse_AndParallelDeterminism()
        {
            var baseInput = MakeLocalizedClusterPlusBackground(bgCount: 40, clusterPairs: 18, seed: 285201);
            double baseTol = 0.0625;
            var baseSnap = SnapRounding2.Apply(baseInput, baseTol);
            Assert.True(baseSnap.Rounds >= 3, $"Expected multi-round SRR under 2^k scale test, got Rounds={baseSnap.Rounds}");

            var mesher = new ConstrainedDelaunayMesh2 { SnapTolerance = baseTol };
            var baseRes = mesher.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, baseRes.Status);
            Assert.True(baseRes.Mesh.Triangles.Count > 0);

            // Instance reuse: run Compute(other) then Compute(baseInput) on the same ConstrainedDelaunayMesh2 instance.
            var otherInput = MakeLocalizedClusterPlusBackground(bgCount: 20, clusterPairs: 12, seed: 285299, dyadicCoords: true);
            var otherRes = mesher.Compute(otherInput);
            Assert.Equal(Triangulation2Status.Success, otherRes.Status);
            var reusedRes = mesher.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, reusedRes.Status);
            Assert.Equal(baseRes.Mesh.Vertices.Count, reusedRes.Mesh.Vertices.Count);
            Assert.Equal(baseRes.Mesh.Triangles.Count, reusedRes.Mesh.Triangles.Count);
            for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].x), BitConverter.DoubleToInt64Bits(reusedRes.Mesh.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].y), BitConverter.DoubleToInt64Bits(reusedRes.Mesh.Vertices[i].y));
            }
            for (int i = 0; i < baseRes.Mesh.Triangles.Count; ++i)
                Assert.Equal(baseRes.Mesh.Triangles[i], reusedRes.Mesh.Triangles[i]);

            // 2^k scale bit-identity across 2^-10 and 2^10 (both SnapRounding2 rounds and CDT output).
            foreach (double s in new[] { Math.Pow(2.0, -10), Math.Pow(2.0, 10) }) {
                var scaled = new ConstrainedMesh2Input();
                foreach (var p in baseInput.Points) scaled.Points.Add(new Vector2d(p.x * s, p.y * s));
                foreach (var seg in baseInput.Segments) scaled.Segments.Add(seg);
                var scaledSnap = SnapRounding2.Apply(scaled, baseTol * s);
                Assert.Equal(baseSnap.Rounds, scaledSnap.Rounds);
                var res = new ConstrainedDelaunayMesh2 { SnapTolerance = baseTol * s }.Compute(scaled);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.Equal(baseRes.Mesh.Vertices.Count, res.Mesh.Vertices.Count);
                Assert.Equal(baseRes.Mesh.Triangles.Count, res.Mesh.Triangles.Count);
                for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].x * s),
                                 BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].y * s),
                                 BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[i].y));
                }
                for (int i = 0; i < baseRes.Mesh.Triangles.Count; ++i)
                    Assert.Equal(baseRes.Mesh.Triangles[i], res.Mesh.Triangles[i]);
            }

            // Concurrent determinism across 4 threads.
            var exceptions = new Exception[4];
            Parallel.For(0, 4, t => {
                try {
                    var r = new ConstrainedDelaunayMesh2 { SnapTolerance = baseTol }.Compute(baseInput);
                    Assert.Equal(baseRes.Mesh.Vertices.Count, r.Mesh.Vertices.Count);
                    Assert.Equal(baseRes.Mesh.Triangles.Count, r.Mesh.Triangles.Count);
                    for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].x), BitConverter.DoubleToInt64Bits(r.Mesh.Vertices[i].x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Mesh.Vertices[i].y), BitConverter.DoubleToInt64Bits(r.Mesh.Vertices[i].y));
                    }
                } catch (Exception ex) {
                    exceptions[t] = ex;
                }
            });
            for (int t = 0; t < 4; ++t) Assert.Null(exceptions[t]);
        }

        public static IEnumerable<object[]> Similarity2DCases()
        {
            foreach (var s in Similarity.All2D()) yield return new object[] { s.Name };
        }

        [Theory]
        [MemberData(nameof(Similarity2DCases))]
        public void MultiRound_SimilarityAll2D_MatchesFullRoundsAndPassesOracle(string name)
        {
            var sim = Similarity.ByName(name);
            var baseInput = MakeLocalizedClusterPlusBackground(bgCount: 20, clusterPairs: 16, seed: 285201);
            double baseTol = 0.0625;

            var moved = new ConstrainedMesh2Input();
            foreach (var p in baseInput.Points) {
                var q = sim.Apply(new Vector3d(p.x, p.y, 0.0));
                moved.Points.Add(new Vector2d(q.x, q.y));
            }
            foreach (var seg in baseInput.Segments) moved.Segments.Add(seg);
            double tol = baseTol * sim.Scale;

            var full = SnapRounding2.ApplyWithOptions(moved, tol, disableIncrementalForTests: true);
            var inc = SnapRounding2.ApplyWithOptions(moved, tol, disableIncrementalForTests: false);
            Assert.True(inc.Rounds >= 2, $"{name}: expected multi-round SRR, got Rounds={inc.Rounds}");
            AssertSnapBitIdentical(full, inc, $"Similarity({name})");

            var mi = ToOracleInput(moved, tol);
            var output = new ConstrainedDelaunayMesh2Candidate().Run(mi);
            Assert.Equal(Mesh2Status.Success, output.Status);
            Assert.True(output.Triangles.Length > 0);
            var report = Oracle.Check(mi, output, new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(report.Ok, $"{name}: {report}");

            if (sim.IsExact) {
                var baseRes = new ConstrainedDelaunayMesh2 { SnapTolerance = baseTol }.Compute(baseInput);
                var movedRes = new ConstrainedDelaunayMesh2 { SnapTolerance = tol }.Compute(moved);
                Assert.Equal(Triangulation2Status.Success, baseRes.Status);
                Assert.Equal(Triangulation2Status.Success, movedRes.Status);
                Assert.Equal(baseRes.Mesh.Vertices.Count, movedRes.Mesh.Vertices.Count);
                Assert.Equal(baseRes.Mesh.Triangles.Count, movedRes.Mesh.Triangles.Count);
                for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                    var q = sim.Apply(new Vector3d(baseRes.Mesh.Vertices[i].x, baseRes.Mesh.Vertices[i].y, 0.0));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(q.x), BitConverter.DoubleToInt64Bits(movedRes.Mesh.Vertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(q.y), BitConverter.DoubleToInt64Bits(movedRes.Mesh.Vertices[i].y));
                }
                for (int i = 0; i < baseRes.Mesh.Triangles.Count; ++i)
                    Assert.Equal(baseRes.Mesh.Triangles[i], movedRes.Mesh.Triangles[i]);
            }
        }
    }
}
