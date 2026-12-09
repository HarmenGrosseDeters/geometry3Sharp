// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Simplified SlopeMap cache across realizationMode reruns inside TerrainSlopeDesign.attempts_modes (#2344).
    /// Separate file because it references internal cache controls (EnableModeMapCache, ModeMapCacheHits, MapCacheKey)
    /// that do not exist on the base library.
    /// </summary>
    public class TerrainSlopeModeMapCacheTests : IClassFixture<TerrainSlopeModeMapCacheTests.ReferenceFixture>
    {
        public sealed class ReferenceFixture
        {
            public readonly TerrainSlopeDesign Identity238;
            public ReferenceFixture()
            {
                Identity238 = TerrainSlopeRampRotationRegressionTests.Make(238, Similarity.Identity);
                Assert.True(Identity238.Compute(), Identity238.Status + " " + Identity238.Message);
            }
        }

        readonly ReferenceFixture fixture;
        public TerrainSlopeModeMapCacheTests(ReferenceFixture fixture) { this.fixture = fixture; }

        internal static ulong FullMeshHash(DMesh3 m)
        {
            if (m == null) return 0;
            ulong h = 14695981039346656037UL;
            Action<ulong> mix = (x) => { unchecked { h ^= x; h *= 1099511628211UL; } };
            mix((ulong)m.VertexCount);
            mix((ulong)m.TriangleCount);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                mix((ulong)v);
                mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                mix((ulong)t);
                mix((ulong)tv.a);
                mix((ulong)tv.b);
                mix((ulong)tv.c);
                mix((ulong)m.GetTriangleGroup(t));
            }
            return h;
        }

        internal static void AssertDesignsBitIdentical(TerrainSlopeDesign expected, TerrainSlopeDesign actual)
        {
            Assert.Equal(expected.Status, actual.Status);
            Assert.Equal(expected.Attempts, actual.Attempts);
            Assert.Equal(expected.Realizations, actual.Realizations);
            Assert.Equal(expected.Message, actual.Message);
            Assert.Equal(expected.AttemptFailures, actual.AttemptFailures);
            Assert.Equal(expected.ProblemTriangles, actual.ProblemTriangles);
            Assert.Equal(expected.InsertSplits, actual.InsertSplits);
            Assert.Equal(expected.RayCount, actual.RayCount);
            Assert.Equal(expected.MaxSlopeRatio, actual.MaxSlopeRatio);
            Assert.Equal(expected.FacetAngle, actual.FacetAngle);
            Assert.Equal(expected.UsedSlopeMargin, actual.UsedSlopeMargin);
            Assert.Equal(expected.UsedToeLowering, actual.UsedToeLowering);
            Assert.Equal(expected.UsedMinFeatureSize, actual.UsedMinFeatureSize);
            Assert.Equal(expected.UsedRoadMargin, actual.UsedRoadMargin);
            Assert.Equal(expected.UsedMergeRadius, actual.UsedMergeRadius);
            Assert.Equal(expected.UsedBandMergeRadius, actual.UsedBandMergeRadius);
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.UsedKernelOrigin.x), BitConverter.DoubleToInt64Bits(actual.UsedKernelOrigin.x));
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.UsedKernelOrigin.y), BitConverter.DoubleToInt64Bits(actual.UsedKernelOrigin.y));
            Assert.Equal(expected.MergedPositions, actual.MergedPositions);
            Assert.Equal(expected.NeedleFlips, actual.NeedleFlips);
            Assert.Equal(expected.BandMerges, actual.BandMerges);
            Assert.Equal(expected.UndercutCauses.Count, actual.UndercutCauses.Count);
            for (int i = 0; i < expected.UndercutCauses.Count; ++i) {
                Assert.Equal(expected.UndercutCauses[i].Piece, actual.UndercutCauses[i].Piece);
                Assert.Equal(expected.UndercutCauses[i].Cause, actual.UndercutCauses[i].Cause);
                Assert.Equal(expected.UndercutCauses[i].At, actual.UndercutCauses[i].At);
            }
            Assert.Equal(expected.Pieces.Count, actual.Pieces.Count);
            for (int i = 0; i < expected.Pieces.Count; ++i) {
                SlopePiece ep = expected.Pieces[i], ap = actual.Pieces[i];
                Assert.Equal(ep.Toe, ap.Toe);
                Assert.Equal(ep.Segment, ap.Segment);
                Assert.Equal(ep.Kind, ap.Kind);
                Assert.Equal(ep.Ramp, ap.Ramp);
                Assert.Equal(ep.Bend, ap.Bend);
                Assert.Equal(ep.P0, ap.P0);
                Assert.Equal(ep.P1, ap.P1);
            }
            Assert.Equal(expected.rampNominal.Count, actual.rampNominal.Count);
            for (int i = 0; i < expected.rampNominal.Count; ++i) {
                var en = expected.rampNominal[i];
                var an = actual.rampNominal[i];
                Assert.Equal(en.Ramp, an.Ramp);
                Assert.Equal(en.Seg, an.Seg);
                Assert.Equal(en.Bend, an.Bend);
                Assert.Equal(en.Poly.Length, an.Poly.Length);
                for (int j = 0; j < en.Poly.Length; ++j) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(en.Poly[j].x), BitConverter.DoubleToInt64Bits(an.Poly[j].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(en.Poly[j].y), BitConverter.DoubleToInt64Bits(an.Poly[j].y));
                }
            }
            Assert.Equal(expected.SlopeSurface == null, actual.SlopeSurface == null);
            if (expected.SlopeSurface != null) {
                Assert.Equal("", Invariance.Difference(expected.SlopeSurface, actual.SlopeSurface));
                Assert.Equal(FullMeshHash(expected.SlopeSurface), FullMeshHash(actual.SlopeSurface));
            }
            Assert.Equal(expected.LastRealized == null, actual.LastRealized == null);
            if (expected.LastRealized != null) {
                Assert.Equal("", Invariance.Difference(expected.LastRealized, actual.LastRealized));
                Assert.Equal(FullMeshHash(expected.LastRealized), FullMeshHash(actual.LastRealized));
            }
        }

        static Similarity ZUp(Similarity s) =>
            s.IsRotated ? new Similarity(s.Name + " (about z)", s.Scale, PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, 31), s.Translation) : s;

        // AroundCorner at 238 (zip rerun after crackAfterStrict):
        // the cached path produces bit-identical results (mesh hash, Status, Attempts, Message, AttemptFailures, Pieces, InsertSplits, rampNominal)
        // to the uncached oracle. Reuses fixture.Identity238 for the cached side so the test stays well below 5 s.
        [Fact]
        public void ModeRerun_CachedMatchesUncached_BitForBit()
        {
            var uncached = TerrainSlopeRampRotationRegressionTests.Make(238);
            uncached.EnableModeMapCache = false;
            Assert.True(uncached.Compute(), uncached.Status + " " + uncached.Message);

            var cached = fixture.Identity238;
            Assert.Equal(0, uncached.ModeMapCacheHits);
            Assert.True(cached.ModeMapCacheHits > 0, "expected cache hit on AroundCorner(238)");
            Assert.True(cached.rampNominal.Count > 0, "expected non-empty rampNominal on AroundCorner(238)");
            AssertDesignsBitIdentical(uncached, cached);
            TerrainSlopeRampTests.AssertRamps(cached);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(cached.SlopeSurface));
        }

        // Integration of #2422 (exact XY origin shift) and #2417 (SlopeMap mode cache) at UTM coordinates (Success path):
        // builds in the shifted frame (UsedKernelOrigin != 0) and produces bit-identical output with cache on and off.
        [Fact]
        public void AtUtm_ShiftedKernel_CachedMatchesUncached_BitForBit()
        {
            Similarity utm = Similarity.ByName("utm");
            var uncached = TerrainSlopeRampRotationRegressionTests.Make(238, utm);
            uncached.EnableModeMapCache = false;
            Assert.True(uncached.Compute(), uncached.Status + " " + uncached.Message);

            var cached = TerrainSlopeRampRotationRegressionTests.Make(238, utm);
            cached.EnableModeMapCache = true;
            Assert.True(cached.Compute(), cached.Status + " " + cached.Message);

            Assert.True(cached.UsedKernelOrigin.x != 0 && cached.UsedKernelOrigin.y != 0,
                $"expected shifted kernel origin at UTM, got {cached.UsedKernelOrigin}");
            Assert.Equal(0, uncached.ModeMapCacheHits);
            Assert.True(cached.rampNominal.Count > 0, "expected non-empty rampNominal at UTM");
            AssertDesignsBitIdentical(uncached, cached);
            TerrainSlopeDesignTests.AssertSurface(cached);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(cached.SlopeSurface));
        }

        // Slow: runs both cached and uncached cm-scale UTM AroundCorner(238) (~5 s alone, up to 8 s loaded).
        // Integration of #2422 + #2417 with active cache hits in the shifted UTM frame: mode 0 builds 3 shifted maps
        // (UsedKernelOrigin != 0), mode 1 hits all 3 cached shifted maps (ModeMapCacheHits == 3), and cached == uncached bit-for-bit
        // including LastRealized mesh vertices, Status, Attempts, Message, InsertSplits, UsedKernelOrigin, and rampNominal.
        [Fact, Trait("Category", "Slow")]
        public void ModeRerun_AtUtm_CacheHitInShiftedFrame_MatchesUncached_BitForBit()
        {
            Similarity utmSmall = new Similarity("utm scale 0.005", 0.005, Matrix3d.Identity, new Vector3d(327000.25, 5642000.5, 80));
            var uncached = TerrainSlopeRampRotationRegressionTests.Make(238, utmSmall);
            uncached.EnableModeMapCache = false;
            bool okOff = uncached.Compute();

            var cached = TerrainSlopeRampRotationRegressionTests.Make(238, utmSmall);
            cached.EnableModeMapCache = true;
            bool okOn = cached.Compute();

            Assert.Equal(okOff, okOn);
            Assert.True(cached.UsedKernelOrigin.x != 0 && cached.UsedKernelOrigin.y != 0,
                $"expected shifted kernel origin at UTM, got {cached.UsedKernelOrigin}");
            Assert.Equal(0, uncached.ModeMapCacheHits);
            Assert.True(cached.ModeMapCacheHits > 0, $"expected cache hit in shifted UTM frame, got {cached.ModeMapCacheHits}");
            Assert.True(cached.rampNominal.Count > 0, "expected non-empty rampNominal in shifted UTM frame");
            AssertDesignsBitIdentical(uncached, cached);
        }

        // Slow: runs both cached and uncached oracle on zip rerun angles 236, 244 and 278 (2-5 s alone, up to 8 s loaded).
        // 236 builds 3 different margins in mode 0 before hitting delta=1e-6 in mode 2 and succeeding, killing M4 (InsertSplits) and M6 (rampNominal).
        [Theory, Trait("Category", "Slow")]
        [InlineData(236)]
        [InlineData(244)]
        [InlineData(278)]
        public void ModeRerun_MultiMarginZip_CachedMatchesUncached_BitForBit(int degrees)
        {
            var uncached = TerrainSlopeRampRotationRegressionTests.Make(degrees);
            uncached.EnableModeMapCache = false;
            bool okOff = uncached.Compute();

            var cached = TerrainSlopeRampRotationRegressionTests.Make(degrees);
            cached.EnableModeMapCache = true;
            bool okOn = cached.Compute();

            Assert.Equal(okOff, okOn);
            Assert.True(okOn, cached.Status + " " + cached.Message);
            Assert.Equal(0, uncached.ModeMapCacheHits);
            Assert.True(cached.ModeMapCacheHits > 0, $"expected cache hit on AroundCorner({degrees})");
            if (degrees == 236) {
                Assert.True(cached.Attempts >= 4, $"expected multi-margin builds before mode-2 hit on 236, got Attempts={cached.Attempts}");
                Assert.Equal(1e-6, cached.UsedSlopeMargin);
            }
            Assert.True(cached.rampNominal.Count > 0, $"expected non-empty rampNominal on AroundCorner({degrees})");
            AssertDesignsBitIdentical(uncached, cached);
            TerrainSlopeDesignTests.AssertSurface(cached);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(cached.SlopeSurface));
        }

        // Bypass under the test hooks (AfterInsert, AfterSimplify, ReinsertAfterSimplify)
        [Theory]
        [InlineData("AfterInsert")]
        [InlineData("AfterSimplify")]
        [InlineData("ReinsertAfterSimplify")]
        public void ModeRerun_BypassedUnderHooks(string mode)
        {
            var d = TerrainSlopeRampRotationRegressionTests.Make(238);
            int hookCalls = 0;
            if (mode == "AfterInsert") d.AfterInsert = _ => hookCalls++;
            else if (mode == "AfterSimplify") d.AfterSimplify = _ => hookCalls++;
            else if (mode == "ReinsertAfterSimplify") d.ReinsertAfterSimplify = true;

            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(0, d.ModeMapCacheHits);
            if (mode == "AfterInsert" || mode == "AfterSimplify")
                Assert.True(hookCalls > 0);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(d.SlopeSurface));
        }

        // Slow: RebuildForEachLowering rebuilds the SlopeMap for every lowering step (2-5 s depending on runner load)
        [Fact, Trait("Category", "Slow")]
        public void ModeRerun_BypassedUnderRebuildForEachLowering()
        {
            var d = TerrainSlopeRampRotationRegressionTests.Make(238);
            d.RebuildForEachLowering = true;
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(0, d.ModeMapCacheHits);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(d.SlopeSurface));
        }

        static string SnapshotRealizeOutputs(SlopeMap map)
        {
            string labels = string.Join(";", map.OutLabels.Select(l => string.Join(",", l)));
            string barriers = string.Join(",", map.OnBarrier.Select(b => b ? "1" : "0"));
            string barAt = string.Join(";", map.BarriersAt.OrderBy(kv => kv.Key.x).ThenBy(kv => kv.Key.y)
                .Select(kv => FormattableString.Invariant($"{kv.Key.x:R},{kv.Key.y:R}:") + string.Join(",", kv.Value)));
            return $"{map.MergedCount}|{map.DroppedTriangles}|{labels}|{barriers}|{barAt}";
        }

        // SlopeMap.Realize does not mutate the simplified map: realizing twice in a row (and again after strict and zip realizations)
        // yields bit-identical meshes, identical Realize output metadata (OutLabels, OnBarrier, BarriersAt), and leaves the partition unchanged.
        [Fact]
        public void Realize_TwiceOnSameMap_IsBitIdenticalAndLeavesMapUnchanged()
        {
            SlopeMap captured = null;
            var d = TerrainSlopeDesignTests.Design(5, 0.02,
                SlopeToe.Constant(TerrainSlopeDesignTests.Ngon(12, 10, 0, 0.25), true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)));
            d.AfterSimplify = m => captured = m;
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.NotNull(captured);

            string beforePartition = captured.PartitionText();
            DMesh3 plain1 = captured.Realize(-1, false, d.UsedMergeRadius, d.UsedToeLowering, strict: false, zip: false);
            string meta1 = SnapshotRealizeOutputs(captured);
            DMesh3 plain2 = captured.Realize(-1, false, d.UsedMergeRadius, d.UsedToeLowering, strict: false, zip: false);
            string meta2 = SnapshotRealizeOutputs(captured);
            DMesh3 strictRun = captured.Realize(-1, false, d.UsedMergeRadius, d.UsedToeLowering, strict: true, zip: false);
            DMesh3 zipRun = captured.Realize(-1, false, d.UsedMergeRadius, d.UsedToeLowering, strict: true, zip: true);
            DMesh3 plainAfterStrictZip = captured.Realize(-1, false, d.UsedMergeRadius, d.UsedToeLowering, strict: false, zip: false);
            string meta3 = SnapshotRealizeOutputs(captured);

            Assert.True(plain1.TriangleCount > 0);
            Assert.Equal("", Invariance.Difference(plain1, plain2));
            Assert.Equal(FullMeshHash(plain1), FullMeshHash(plain2));
            Assert.Equal(meta1, meta2);
            Assert.Equal("", Invariance.Difference(plain1, plainAfterStrictZip));
            Assert.Equal(FullMeshHash(plain1), FullMeshHash(plainAfterStrictZip));
            Assert.Equal(meta1, meta3);
            Assert.True(strictRun.TriangleCount > 0);
            Assert.True(zipRun.TriangleCount > 0);
            Assert.Equal(beforePartition, captured.PartitionText());
        }

        // Reuse: two Compute() calls on one instance with a rerun give bit-identical results.
        [Fact]
        public void Reuse_TwoComputesOnOneInstance_AreBitIdentical()
        {
            var d = TerrainSlopeRampRotationRegressionTests.Make(238);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.True(d.ModeMapCacheHits > 0);
            DMesh3 firstMesh = new DMesh3(d.SlopeSurface);
            ulong firstHash = FullMeshHash(firstMesh);
            int firstAttempts = d.Attempts, firstHits = d.ModeMapCacheHits;
            long firstSplits = d.InsertSplits;
            string firstMsg = d.Message;
            var firstFailures = d.AttemptFailures.ToList();

            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(firstAttempts, d.Attempts);
            Assert.Equal(firstHits, d.ModeMapCacheHits);
            Assert.Equal(firstSplits, d.InsertSplits);
            Assert.Equal(firstMsg, d.Message);
            Assert.Equal(firstFailures, d.AttemptFailures);
            Assert.Equal("", Invariance.Difference(firstMesh, d.SlopeSurface));
            Assert.Equal(firstHash, FullMeshHash(d.SlopeSurface));
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(d.SlopeSurface));
        }

        // Cache cleanup in finally: changing HeightLimit on a reused instance never reuses maps from the prior Compute().
        [Fact]
        public void Reuse_ChangedHeightLimit_DoesNotLeakCache()
        {
            var d = TerrainSlopeRampRotationRegressionTests.Make(238);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.True(d.ModeMapCacheHits > 0);
            ulong firstHash = FullMeshHash(d.SlopeSurface);

            d.HeightLimit = 12;
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            var fresh = TerrainSlopeRampRotationRegressionTests.Make(238);
            fresh.HeightLimit = 12;
            fresh.EnableModeMapCache = false;
            Assert.True(fresh.Compute(), fresh.Status + " " + fresh.Message);
            AssertDesignsBitIdentical(fresh, d);
            Assert.NotEqual(firstHash, FullMeshHash(d.SlopeSurface));
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(d.SlopeSurface));
        }

        // Mid-run cancellation after the first build populates modeMapCache: finally must clear the cache so a subsequent
        // Compute() with modified inputs succeeds cleanly and matches a fresh uncached instance bit for bit.
        [Fact]
        public void Reuse_CancelledMidRunAfterCachePopulated_LeavesInstanceUsable()
        {
            var d = TerrainSlopeRampRotationRegressionTests.Make(238);
            d.CancelF = () => d.Attempts >= 1;
            Assert.False(d.Compute());
            Assert.Equal(TerrainSlopeDesign.Statuses.Cancelled, d.Status);
            Assert.True(d.Attempts >= 1, "expected cancellation after first build populated modeMapCache");

            d.CancelF = null;
            d.HeightLimit = 12;
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            var fresh = TerrainSlopeRampRotationRegressionTests.Make(238);
            fresh.HeightLimit = 12;
            fresh.EnableModeMapCache = false;
            Assert.True(fresh.Compute(), fresh.Status + " " + fresh.Message);
            AssertDesignsBitIdentical(fresh, d);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(d.SlopeSurface));
        }

        // Invariance over Similarity.All() (rotated about z, as slope is defined against z):
        // the 2^k exact frames map back to identity bit for bit, and every frame matches the uncached oracle bit for bit.
        // Slow: runs both cached and uncached ramp designs in each frame (1-3 s alone, up to 6 s on a loaded CI runner).
        [Theory, Trait("Category", "Slow")]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SimilarityAll_CachedMatchesUncached_AndPow2IsBitwise(string name)
        {
            Similarity s = ZUp(Similarity.ByName(name));
            TerrainSlopeDesign cached;
            if (s == Similarity.Identity) {
                cached = fixture.Identity238;
            } else {
                cached = TerrainSlopeRampRotationRegressionTests.Make(238, s);
                if (s.Translation != Vector3d.Zero && s.Scale < 1) cached.LocalFrame = true;
                Assert.True(cached.Compute(), $"{s.Name}: {cached.Status} {cached.Message}");
            }

            var uncached = TerrainSlopeRampRotationRegressionTests.Make(238, s);
            uncached.EnableModeMapCache = false;
            if (s.Translation != Vector3d.Zero && s.Scale < 1) uncached.LocalFrame = true;
            Assert.True(uncached.Compute(), $"{s.Name} uncached: {uncached.Status} {uncached.Message}");

            AssertDesignsBitIdentical(uncached, cached);
            TerrainSlopeDesignTests.AssertSurface(cached);
            var defects = MeshRobustRepair.FindDefects(cached.SlopeSurface);
            Assert.True((defects & MeshRobustRepair.Defects.NotClosed) != 0
                        && (defects & ~(MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles)) == 0,
                        $"{s.Name}: {defects}");
            if (s.IsExact) {
                var r = fixture.Identity238;
                Assert.Equal(r.ModeMapCacheHits, cached.ModeMapCacheHits);
                Assert.True(cached.ModeMapCacheHits > 0);
                Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(cached.SlopeSurface, s)));
            }
        }

        // Cache key contract: kills mutants that ignore Delta or FlipScale in MapCacheKey.Equals / GetHashCode.
        [Fact]
        public void MapCacheKey_DistinguishesDeltaAndFlipScale()
        {
            var a = new TerrainSlopeDesign.MapCacheKey(1e-6, 1.0);
            var aCopy = new TerrainSlopeDesign.MapCacheKey(1e-6, 1.0);
            var diffDelta = new TerrainSlopeDesign.MapCacheKey(8e-6, 1.0);
            var diffFlip = new TerrainSlopeDesign.MapCacheKey(1e-6, 1024.0);
            var diffBoth = new TerrainSlopeDesign.MapCacheKey(8e-6, 1024.0);

            Assert.True(a.Equals(aCopy));
            Assert.True(a.Equals((object)aCopy));
            Assert.Equal(a.GetHashCode(), aCopy.GetHashCode());

            Assert.False(a.Equals(diffDelta));
            Assert.False(a.Equals((object)diffDelta));
            Assert.False(a.Equals(diffFlip));
            Assert.False(a.Equals((object)diffFlip));
            Assert.False(a.Equals(diffBoth));

            var dict = new Dictionary<TerrainSlopeDesign.MapCacheKey, int> {
                [a] = 1,
                [diffDelta] = 2,
                [diffFlip] = 3,
                [diffBoth] = 4,
            };
            Assert.Equal(4, dict.Count);
            Assert.Equal(1, dict[aCopy]);
            Assert.Equal(2, dict[diffDelta]);
            Assert.Equal(3, dict[diffFlip]);
            Assert.Equal(4, dict[diffBoth]);
        }
    }

    /// <summary>
    /// Slow-only strict sawTurnedOver rerun oracle for AroundCorner(291) (#2344).
    /// Separate class so Fixture291 never runs in quick (Category!=Slow) suites and the 291 test stays ~3 s alone.
    /// </summary>
    public class TerrainSlopeModeMapCacheStrictTests : IClassFixture<TerrainSlopeModeMapCacheStrictTests.Fixture291>
    {
        public sealed class Fixture291
        {
            public readonly TerrainSlopeDesign Uncached291;
            public Fixture291()
            {
                Uncached291 = TerrainSlopeRampRotationRegressionTests.Make(291);
                Uncached291.EnableModeMapCache = false;
                Assert.True(Uncached291.Compute(), Uncached291.Status + " " + Uncached291.Message);
            }
        }

        readonly Fixture291 fixture;
        public TerrainSlopeModeMapCacheStrictTests(Fixture291 fixture) { this.fixture = fixture; }

        // Slow: runs cached AroundCorner(291) strict sawTurnedOver rerun against precomputed uncached oracle (~3 s alone).
        [Fact, Trait("Category", "Slow")]
        public void ModeRerun_StrictSawTurnedOver291_CachedMatchesUncached_BitForBit()
        {
            var cached = TerrainSlopeRampRotationRegressionTests.Make(291);
            cached.EnableModeMapCache = true;
            Assert.True(cached.Compute(), cached.Status + " " + cached.Message);
            Assert.Equal(0, fixture.Uncached291.ModeMapCacheHits);
            Assert.True(cached.ModeMapCacheHits > 0, "expected cache hit on AroundCorner(291)");
            TerrainSlopeModeMapCacheTests.AssertDesignsBitIdentical(fixture.Uncached291, cached);
            TerrainSlopeDesignTests.AssertSurface(cached);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(cached.SlopeSurface));
        }
    }
}
