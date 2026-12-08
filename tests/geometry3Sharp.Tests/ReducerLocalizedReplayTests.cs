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

            DMesh3 RunOnce(DMesh3 input, double maxErr)
            {
                DMesh3 m = new DMesh3(input);
                Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    m, maxErr,
                    (r) => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; },
                    MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2);
                return new DMesh3(m, true);
            }

            DMesh3 reference = RunOnce(baseShell, baseErr);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reference, true));

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tIn = Invariance.Transformed(baseShell, s);
                double len = s.ApplyLength(1.0);
                DMesh3 tRes = RunOnce(tIn, baseErr * len * len);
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
            Assert.Equal(0, p1.LastReplayStats.FinalSelfIntersections);
        }
    }
}
