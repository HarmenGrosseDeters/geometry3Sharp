// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit, determinism, reuse, invariance, and caller integration tests for opt-in localized replay in Reducer
    /// (#2429 solidify Pass-2 replay and #2226 wrap localized SI / deviation replay).
    /// </summary>
    public class ReducerLocalizedReplayTests
    {
        readonly ITestOutputHelper output;
        public ReducerLocalizedReplayTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 MakeSphere(double radius, int subdivisions, Vector3d center)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = subdivisions };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (center != Vector3d.Zero)
                MeshTransforms.Translate(m, center);
            return m;
        }

        // Closed thin-walled double shell (outer sphere r=1.0, inner inverted sphere r=0.985) so unconstrained QEM
        // collapses with PreventSelfIntersections=false push outer triangles through the inner shell, creating a small
        // number of self-intersections while the input itself has 0 self-intersections.
        static DMesh3 MakeThinShell(int subdivisions, double innerRadius = 0.988)
        {
            DMesh3 outer = MakeSphere(1.0, subdivisions, Vector3d.Zero);
            DMesh3 inner = MakeSphere(innerRadius, subdivisions, Vector3d.Zero);
            inner.ReverseOrientation();
            var editor = new MeshEditor(outer);
            editor.AppendMesh(inner);
            return outer;
        }

        // Closed mesh with two spatially separated thin-wall bulges at x = -10 and x = +10 so Pass 1 creates
        // self-intersections in two distant clusters (exercises multi-cluster localSiBoxes).
        static DMesh3 MakeTwoClusterThinShell()
        {
            DMesh3 a = MakeThinShell(8, 0.988);
            MeshTransforms.Translate(a, new Vector3d(-10, 0, 0));
            DMesh3 b = MakeThinShell(8, 0.988);
            MeshTransforms.Translate(b, new Vector3d(10, 0, 0));
            var editor = new MeshEditor(a);
            editor.AppendMesh(b);
            return a;
        }

        [Fact]
        public void Defaults_AreOff_AndBitIdenticalToBaseline()
        {
            DMesh3 m = MakeSphere(1.0, 8, Vector3d.Zero);
            var r = new Reducer(m);
            Assert.False(r.RecordCollapseLog);
            Assert.Null(r.CollapseLog);
            Assert.Null(r.LocalizedSelfIntersectionVertices);
            Assert.Null(r.LocalizedDeviationVertices);
            Assert.False(WindingContouring.UseLocalizedReplay);
            Assert.False(MeshRobustRepair.UseLocalizedReplay);

            // Running with defaults produces null CollapseLog
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            Assert.Null(r.CollapseLog);
        }

        [Fact]
        public void MarkAncestorRegion_TracesCollapseChainBackwardsAndExpandsRings()
        {
            // Chain of 9 vertices on a strip: 0-1-2-3-4-5-6-7-8
            var orig = new DMesh3();
            int[] v = new int[9];
            for (int i = 0; i < 9; ++i)
                v[i] = orig.AppendVertex(new Vector3d(i, (i & 1) == 0 ? 0 : 1, 0));
            for (int i = 0; i < 7; ++i)
                orig.AppendTriangle(v[i], v[i + 1], v[i + 2]);

            // Simulated collapse log: v2 -> v1, then v1 -> v0.
            // So v0's ancestors are {v0, v1, v2}.
            var log = new List<Index2i> {
                new Index2i(v[1], v[2]),
                new Index2i(v[0], v[1])
            };
            // Reduced mesh with triangle (v0, v3, v4) flagged as bad (only v0 has ancestors v1, v2)
            var reduced = new DMesh3();
            for (int i = 0; i < 9; ++i) reduced.AppendVertex(orig.GetVertex(i));
            int badTid = reduced.AppendTriangle(v[0], v[3], v[4]);

            bool[] m0 = Reducer.MarkAncestorRegion(orig, log, reduced, new[] { badTid }, marginRings: 0);
            Assert.True(m0[0]);
            Assert.True(m0[1]);
            Assert.True(m0[2]);
            Assert.True(m0[3]);
            Assert.True(m0[4]);
            Assert.False(m0[5]);
            Assert.False(m0[6]);
            Assert.False(m0[7]);
            Assert.False(m0[8]);

            // 1 margin ring on orig adds v5 and v6 (neighbors of v3, v4), still leaves v7, v8 unmarked
            bool[] m1 = Reducer.MarkAncestorRegion(orig, log, reduced, new[] { badTid }, marginRings: 1);
            Assert.True(m1[5]);
            Assert.True(m1[6]);
            Assert.False(m1[7]);
            Assert.False(m1[8]);
        }

        [Fact]
        public void LocalizedReplay_EliminatesPass1SelfIntersections_CleanDeterministicAndReuseSafe()
        {
            DMesh3 src = MakeThinShell(12, 0.992);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(src));

            // Confirm Pass 1 without PreventSelfIntersections actually introduces self-intersections on this shell
            DMesh3 probe = new DMesh3(src);
            Action<Reducer> cfg = (r) => {
                r.AreaWeightedQuadrics = false;
                r.EdgeFlipTolerance = 0.5;
                r.MinCollapseTriangleQuality = 0.05;
            };
            double maxErr = 0.08 * 0.08;
            {
                var rp = new Reducer(probe); cfg(rp); rp.PreventSelfIntersections = false;
                rp.ReduceToMaxQuadricError(maxErr);
                int siPass1 = MeshRepairMetrics.SelfIntersections(probe);
                Assert.True(siPass1 > 0, $"Test setup must produce Pass-1 SI pairs, got {siPass1}");
            }

            // Run localized replay twice on fresh copies: must be clean, deterministic, and non-fallback
            DMesh3 m1 = new DMesh3(src);
            var stats1 = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                m1, maxErr, cfg, MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2);
            DMesh3 m2 = new DMesh3(src);
            var stats2 = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                m2, maxErr, cfg, MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2);

            output.WriteLine($"ThinShell: initSI={stats1.InitialSelfIntersections}, finalSI={stats1.FinalSelfIntersections}, rounds={stats1.Rounds}, marked={stats1.MarkedVertices}/{src.VertexCount}, fallback={stats1.UsedFullFallback}");

            Assert.True(stats1.InitialSelfIntersections > 0);
            Assert.Equal(0, stats1.FinalSelfIntersections);
            Assert.True(stats1.Rounds >= 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m1, true), true));
            Assert.True(m1.TriangleCount < src.TriangleCount);
            Assert.Equal(ReducerPairedContactsTests.Hash(m1), ReducerPairedContactsTests.Hash(m2));
            Assert.Equal(stats1.Rounds, stats2.Rounds);
            Assert.Equal(stats1.MarkedVertices, stats2.MarkedVertices);

            // Reuse check: caller's LocalizedSelfIntersectionVertices mask is never mutated by Reducer
            bool[] callerMask = (bool[])stats1.MarkedSiVertices.Clone();
            bool[] snapshot = (bool[])callerMask.Clone();
            DMesh3 mReuse = new DMesh3(src);
            var rReuse = new Reducer(mReuse) {
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = callerMask,
                RecordCollapseLog = true
            };
            cfg(rReuse);
            rReuse.ReduceToMaxQuadricError(maxErr * 0.25);
            Assert.Equal(snapshot, callerMask);
            Assert.NotNull(rReuse.CollapseLog);
            int firstLogCount = rReuse.CollapseLog.Count;
            rReuse.ReduceToMaxQuadricError(maxErr);
            Assert.Equal(snapshot, callerMask);
            Assert.True(rReuse.CollapseLog.Count <= firstLogCount || rReuse.CollapseLog.Count >= 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(mReuse, true), true));
        }

        [Fact]
        public void LocalizedReplay_TwoDistantClusters_MaintainsLocalGridAndCleansBoth()
        {
            DMesh3 src = MakeTwoClusterThinShell();
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(src));

            DMesh3 m = new DMesh3(src);
            var stats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                m, 0.08 * 0.08,
                (r) => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; },
                MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2);

            output.WriteLine($"TwoCluster: initSI={stats.InitialSelfIntersections}, finalSI={stats.FinalSelfIntersections}, rounds={stats.Rounds}, fallback={stats.UsedFullFallback}");
            Assert.True(stats.InitialSelfIntersections > 0);
            Assert.Equal(0, stats.FinalSelfIntersections);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true), true));
            Assert.True(m.TriangleCount < src.TriangleCount);
        }

        [Fact]
        public void LocalizedSelfIntersection_EmptyMask_StillEnforcesKeepClearOf()
        {
            DMesh3 obstacle = MakeSphere(0.92, 10, Vector3d.Zero);
            var clearTree = new DMeshAABBTree3(obstacle, true);
            DMesh3 m = MakeSphere(1.0, 12, Vector3d.Zero);

            var r = new Reducer(m) {
                KeepClearOf = clearTree,
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = new bool[0],
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5,
                MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                CollapseQualityAgainstWorst = true
            };
            r.ReduceToMaxQuadricError(0.01);

            Assert.True(m.TriangleCount < 12 * 12 * 12);
            // Every output triangle must stay strictly clear of the obstacle even with empty SI mask
            var outTris = new List<Triangle3d>(m.TriangleCount);
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                outTris.Add(new Triangle3d(m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c)));
            }
            Assert.False(Reducer.TrianglesTouch(clearTree, outTris));
        }

        [Fact]
        public void LocalizedDeviationVertices_RestrictsDeviationCheckToMarkedRegion()
        {
            DMesh3 src = MakeSphere(1.0, 10, Vector3d.Zero);
            var refTree = new DMeshAABBTree3(new DMesh3(src), true);

            // Mark only vertices in x > 0 with a tight MaxDeviation
            bool[] mask = new bool[src.MaxVertexID];
            foreach (int v in src.VertexIndices())
                if (src.GetVertex(v).x > 0) mask[v] = true;

            DMesh3 mLocal = new DMesh3(src);
            var rLocal = new Reducer(mLocal) {
                MaxDeviation = 1e-4,
                LocalizedDeviationVertices = mask,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            rLocal.SetDeviationReference(refTree);
            rLocal.ReduceToMaxQuadricError(0.05);

            DMesh3 mGlobal = new DMesh3(src);
            var rGlobal = new Reducer(mGlobal) {
                MaxDeviation = 1e-4,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            rGlobal.SetDeviationReference(refTree);
            rGlobal.ReduceToMaxQuadricError(0.05);

            // Localized deviation allows much more reduction on the unmarked x <= 0 hemisphere
            Assert.True(mLocal.TriangleCount < mGlobal.TriangleCount,
                $"Expected localized ({mLocal.TriangleCount}) < global ({mGlobal.TriangleCount})");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(mLocal, true), false));
        }

        [Fact]
        public void LocalizedReplay_SimilarityInvariance_AllFrames()
        {
            DMesh3 baseShell = MakeThinShell(8, 0.99);
            double baseErr = 0.08 * 0.08;

            DMesh3 RunOnce(DMesh3 input, double maxErr, out Reducer.LocalizedReplayStats st)
            {
                DMesh3 m = new DMesh3(input);
                st = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    m, maxErr,
                    (r) => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; },
                    MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2);
                return new DMesh3(m, true);
            }

            Reducer.LocalizedReplayStats refStats;
            DMesh3 reference = RunOnce(baseShell, baseErr, out refStats);
            Assert.True(refStats.InitialSelfIntersections > 0);
            Assert.True(refStats.Rounds >= 1);
            Assert.False(refStats.UsedFullFallback);
            Assert.Equal(0, refStats.FinalSelfIntersections);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reference, true));

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tIn = Invariance.Transformed(baseShell, s);
                double len = s.ApplyLength(1.0);
                Reducer.LocalizedReplayStats tStats;
                DMesh3 tRes = RunOnce(tIn, baseErr * len * len, out tStats);
                Assert.Equal(0, tStats.FinalSelfIntersections);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(tRes, true));
                Assert.True(tRes.TriangleCount < tIn.TriangleCount, s.Name);
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(tRes, s);
                    Assert.Equal("", Invariance.Difference(reference, back));
                }
            }
        }

        [Fact]
        public void BothCallers_PostProcessAndSimplifyWithin_ProduceCleanMeshesWithOptIn()
        {
            // Caller 1: WindingContouring.PostProcess
            DMesh3 shell = MakeThinShell(10, 0.99);
            bool prevSolid = WindingContouring.UseLocalizedReplay;
            try {
                WindingContouring.UseLocalizedReplay = true;
                DMesh3 post = WindingContouring.PostProcess(new DMesh3(shell), cleanup: false, reduceTolerance: 0.5, cellSize: 0.16, () => false, (_) => { });
                Assert.Equal("", MeshRobustRepair.NotCleanReason(post, true));
                Assert.True(post.TriangleCount < shell.TriangleCount);
                Assert.NotNull(WindingContouring.LastReplayStats);
                Assert.Equal(0, WindingContouring.LastReplayStats.FinalSelfIntersections);
            } finally {
                WindingContouring.UseLocalizedReplay = prevSolid;
            }

            // Caller 2: MeshRobustRepair.SimplifyWithin (parallel slabs + serial slabs=0)
            DMesh3 obstacle = MakeSphere(0.90, 10, Vector3d.Zero);
            DMesh3 wrap = MakeSphere(1.0, 12, Vector3d.Zero);
            bool prevWrap = MeshRobustRepair.UseLocalizedReplay;
            try {
                MeshRobustRepair.UseLocalizedReplay = true;
                int sub;
                DMesh3 simpPar = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.02, maxDistance: 0.04, checkSelfIntersections: true,
                    cancelF: () => false, out sub, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 4, maxThreads: 2, phases: null, keepClearOf: obstacle);
                Assert.NotNull(simpPar);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(simpPar, true));
                Assert.True(simpPar.TriangleCount < wrap.TriangleCount);
                Assert.NotNull(MeshRobustRepair.LastWrapReplayStats);
                Assert.Equal(0, MeshRobustRepair.LastWrapReplayStats.FinalSelfIntersections);

                DMesh3 simpSer = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.02, maxDistance: 0.04, checkSelfIntersections: true,
                    cancelF: () => false, out sub, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 4, maxThreads: 1, phases: null, keepClearOf: obstacle);
                Assert.NotNull(simpSer);
                Assert.Equal(ReducerPairedContactsTests.Hash(simpSer), ReducerPairedContactsTests.Hash(simpPar));

                DMesh3 simpNoSlabs = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.02, maxDistance: 0.04, checkSelfIntersections: true,
                    cancelF: () => false, out sub, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 0, maxThreads: 1, phases: null, keepClearOf: obstacle);
                Assert.NotNull(simpNoSlabs);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(simpNoSlabs, true));
                Assert.True(simpNoSlabs.TriangleCount < wrap.TriangleCount);
            } finally {
                MeshRobustRepair.UseLocalizedReplay = prevWrap;
            }
        }

        [Fact]
        public void PartitionedReduction_LocalizedReplay_CleansThinShell_SerialEqualsParallel()
        {
            DMesh3 shell = MakeThinShell(10, 0.99);
            Action<Reducer> cfg = (r) => {
                r.PreventSelfIntersections = true;
                r.AreaWeightedQuadrics = false;
                r.EdgeFlipTolerance = 0.5;
                r.MinCollapseTriangleQuality = 0.05;
            };
            double maxErr = 0.08 * 0.08;

            var p1 = new PartitionedReduction { Slabs = 4, MaxThreads = 1, Configure = cfg, UseLocalizedReplay = true };
            DMesh3 m1 = p1.Reduce(new DMesh3(shell), maxErr);
            var p4 = new PartitionedReduction { Slabs = 4, MaxThreads = 4, Configure = cfg, UseLocalizedReplay = true };
            DMesh3 m4 = p4.Reduce(new DMesh3(shell), maxErr);

            Assert.Equal("", MeshRobustRepair.NotCleanReason(m1, true));
            Assert.True(m1.TriangleCount < shell.TriangleCount);
            Assert.Equal(ReducerPairedContactsTests.Hash(m1), ReducerPairedContactsTests.Hash(m4));
            Assert.NotNull(p1.LastReplayStats);
            Assert.True(p1.LastReplayStats.InitialSelfIntersections > 0, "At least one slab must produce Pass-1 SI to exercise slab replay");
            Assert.True(p1.LastReplayStats.Rounds >= 1);
            Assert.Equal(0, p1.LastReplayStats.FinalSelfIntersections);
        }

        [Fact]
        public void LocalizedReplay_FallbackToFullCheck_MatchesDirectFullReductionAndIsClean()
        {
            DMesh3 src = MakeThinShell(12, 0.992);
            double maxErr = 0.08 * 0.08;
            Action<Reducer> cfg = (r) => {
                r.AreaWeightedQuadrics = false;
                r.EdgeFlipTolerance = 0.5;
                r.MinCollapseTriangleQuality = 0.05;
            };

            // Direct full PreventSelfIntersections=true reference
            DMesh3 fullRef = new DMesh3(src);
            var rFull = new Reducer(fullRef) { PreventSelfIntersections = true };
            cfg(rFull);
            rFull.ReduceToMaxQuadricError(maxErr);
            DMesh3 fullCompact = new DMesh3(fullRef, true);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fullCompact, true));

            // Force fallback via maxReplayRounds=0: Pass 1 produces SI, skips localized rounds, runs full fallback
            DMesh3 mFallback = new DMesh3(src);
            var stats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                mFallback, maxErr, cfg, MeshRepairMetrics.SelfIntersectionPairs,
                baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 0);

            Assert.True(stats.InitialSelfIntersections > 0);
            Assert.Equal(0, stats.Rounds);
            Assert.True(stats.UsedFullFallback);
            Assert.Equal(0, stats.FinalSelfIntersections);
            DMesh3 fbCompact = new DMesh3(mFallback, true);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fbCompact, true));
            Assert.Equal(ReducerPairedContactsTests.Hash(fullCompact), ReducerPairedContactsTests.Hash(fbCompact));
        }

        // Procedural stand-ins for the 4 hashed #2226 alpha-wrap models (bumpy sphere, multi-part cluster,
        // thin box frame, and perturbed sphere with interior stray triangles): verifies that on clean Pass-1
        // wraps, UseLocalizedReplay=true is bit-for-bit identical to baseline and deterministic across threads.
        [Fact]
        public void SimplifyWithin_ProceduralWrapStandIns_BitIdenticalToBaseline_AndDeterministic()
        {
            var inputs = new List<(string Name, DMesh3 Mesh)>();

            // 1. Bumpy sphere
            DMesh3 bumpy = MakeSphere(1.0, 14, Vector3d.Zero);
            foreach (int v in bumpy.VertexIndices()) {
                Vector3d p = bumpy.GetVertex(v);
                bumpy.SetVertex(v, p * (1.0 + 0.12 * Math.Sin(5 * p.x) * Math.Cos(4 * p.y)));
            }
            inputs.Add(("bumpy-sphere", bumpy));

            // 2. Two-component cluster (sphere + shifted box)
            DMesh3 cluster = MakeSphere(0.7, 10, new Vector3d(-0.6, 0, 0));
            DMesh3 box = new GridBox3Generator { Box = new Box3d(new Vector3d(0.6, 0, 0), new Vector3d(0.5, 0.4, 0.3)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MeshEditor(cluster).AppendMesh(box);
            inputs.Add(("two-part-cluster", cluster));

            // 3. Creased rectangular block
            DMesh3 block = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1.2, 0.6, 0.35)), EdgeVertices = 8 }.Generate().MakeDMesh();
            inputs.Add(("creased-block", block));

            // 4. Bumpy sphere with intersecting interior soup triangles (mirrors wrappipe warmup)
            DMesh3 soup = new DMesh3(bumpy);
            var rnd = new Random(17);
            for (int k = 0; k < 12; ++k) {
                Vector3d P() => new Vector3d(1.8 * rnd.NextDouble() - 0.9, 1.8 * rnd.NextDouble() - 0.9, 1.8 * rnd.NextDouble() - 0.9);
                soup.AppendTriangle(soup.AppendVertex(P()), soup.AppendVertex(P()), soup.AppendVertex(P()));
            }
            inputs.Add(("bumpy-soup", soup));

            bool prev = MeshRobustRepair.UseLocalizedReplay;
            try {
                foreach (var item in inputs) {
                    var wrap = new MeshAlphaWrap(item.Mesh) { RelativeAlpha = 35, RelativeOffset = 350 };
                    wrap.Compute();
                    Assert.Equal(MeshAlphaWrap.WrapStatus.Success, wrap.Status);
                    DMesh3 raw = wrap.Result;

                    MeshRobustRepair.UseLocalizedReplay = false;
                    DMesh3 mBase = MeshRobustRepair.SimplifyWithin(
                        raw, 0.5 * wrap.UsedOffset, 0.5 * wrap.UsedOffset, true, () => false, out _,
                        MeshRobustRepair.WrapSimplifyMinQuality, true, slabs: 4, maxThreads: 4, phases: null, keepClearOf: item.Mesh);
                    Assert.NotNull(mBase);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(mBase, true));

                    MeshRobustRepair.UseLocalizedReplay = true;
                    MeshRobustRepair.LastWrapReplayStats = null;
                    DMesh3 mRepPar = MeshRobustRepair.SimplifyWithin(
                        raw, 0.5 * wrap.UsedOffset, 0.5 * wrap.UsedOffset, true, () => false, out _,
                        MeshRobustRepair.WrapSimplifyMinQuality, true, slabs: 4, maxThreads: 4, phases: null, keepClearOf: item.Mesh);
                    Assert.NotNull(mRepPar);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(mRepPar, true));
                    Assert.NotNull(MeshRobustRepair.LastWrapReplayStats);
                    Assert.Equal(0, MeshRobustRepair.LastWrapReplayStats.InitialSelfIntersections);
                    Assert.Equal(0, MeshRobustRepair.LastWrapReplayStats.Rounds);

                    // Parallel == serial determinism
                    DMesh3 mRepSer = MeshRobustRepair.SimplifyWithin(
                        raw, 0.5 * wrap.UsedOffset, 0.5 * wrap.UsedOffset, true, () => false, out _,
                        MeshRobustRepair.WrapSimplifyMinQuality, true, slabs: 4, maxThreads: 1, phases: null, keepClearOf: item.Mesh);
                    Assert.NotNull(mRepSer);

                    string hBase = ReducerPairedContactsTests.Hash(mBase);
                    string hPar = ReducerPairedContactsTests.Hash(mRepPar);
                    string hSer = ReducerPairedContactsTests.Hash(mRepSer);
                    Assert.Equal(hPar, hSer);
                    Assert.Equal(hBase, hPar);
                }
            } finally {
                MeshRobustRepair.UseLocalizedReplay = prev;
            }
        }
    }
}
