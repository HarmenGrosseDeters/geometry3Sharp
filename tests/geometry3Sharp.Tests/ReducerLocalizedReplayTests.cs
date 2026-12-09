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
        public void Defaults_AreOnForCallers_OffForLowLevelReducerAndPartitioned()
        {
            DMesh3 m = MakeSphere(1.0, 8, Vector3d.Zero);
            var r = new Reducer(m);
            Assert.False(r.RecordCollapseLog);
            Assert.Null(r.CollapseLog);
            Assert.Null(r.LocalizedSelfIntersectionVertices);
            Assert.Null(r.LocalizedDeviationVertices);
            Assert.False(new PartitionedReduction().UseLocalizedReplay);

            // Caller defaults are true on the current thread AND on a freshly spawned worker thread
            // (guards against broken [ThreadStatic] field initializers that only run on thread 1).
            Assert.True(WindingContouring.UseLocalizedReplay);
            Assert.True(MeshRobustRepair.UseLocalizedReplay);
            bool[] workerDefaults = System.Threading.Tasks.Task.Run(() => new[] {
                WindingContouring.UseLocalizedReplay,
                MeshRobustRepair.UseLocalizedReplay
            }).GetAwaiter().GetResult();
            Assert.True(workerDefaults[0]);
            Assert.True(workerDefaults[1]);

            // Low-level Reducer with defaults still produces null CollapseLog and a clean deterministic mesh
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            Assert.Null(r.CollapseLog);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true), true));
        }

        [Fact]
        public void UseLocalizedReplay_False_TakesLegacyPath_StandInFor1211691Class()
        {
            // Procedural stand-in for Thingi10K 1211691's class (solidify Pass-2 trigger where localized replay
            // and legacy full-Pass-2 produce distinct, clean meshes): a thin-gap shell whose Pass-1 unchecked
            // reduction leaves self-intersections, paired with a distant subdivided flat box (unmarked during
            // replay, checked during legacy full Pass 2).
            DMesh3 standIn = MakeThinShell(10, 0.99);
            DMesh3 flatBox = new GridBox3Generator {
                Box = new Box3d(new Vector3d(4.0, 0.0, 0.0), new Vector3d(1.0, 1.0, 1.0)),
                EdgeVertices = 20
            }.Generate().MakeDMesh();
            MeshEditor.Append(standIn, flatBox);

            const double reduceTol = 0.5;
            const double cellSize = 0.16;
            double tol = reduceTol * cellSize;

            // Pinned from origin/master (6c57b33b9, default UseLocalizedReplay = false):
            const string MasterStandInHash = "605C99AB0C4DF9E2D4FD7634";
            const int MasterStandInTris = 718;
            const string MasterWrapSlabsHash = "24D5B258E98A0EE9F74149D8";
            const string MasterWrapSerialHash = "2281691E8F568429F9434E78";

            // 1. Default (true): takes localized replay path and differs from legacy master hash (1211691 class)
            Assert.True(WindingContouring.UseLocalizedReplay);
            DMesh3 replayRes = WindingContouring.PostProcess(
                new DMesh3(standIn), cleanup: false, reduceTolerance: reduceTol, cellSize: cellSize,
                () => false, (_) => { });
            Assert.Equal("", MeshRobustRepair.NotCleanReason(replayRes, true));
            Assert.True(replayRes.TriangleCount < standIn.TriangleCount);
            Assert.NotNull(WindingContouring.LastReplayStats);
            Assert.True(WindingContouring.LastReplayStats.InitialSelfIntersections > 0);
            Assert.True(WindingContouring.LastReplayStats.Rounds >= 1);
            Assert.False(WindingContouring.LastReplayStats.UsedFullFallback);
            Assert.Equal(0, WindingContouring.LastReplayStats.FinalSelfIntersections);
            Assert.NotEqual(MasterStandInHash, ReducerPairedContactsTests.Hash(replayRes));

            // 2. Switch off (false): reproduces master's legacy full-Pass-2 output bit-for-bit
            //    (and does not affect the default on other threads)
            bool prevSolid = WindingContouring.UseLocalizedReplay;
            bool prevWrap = MeshRobustRepair.UseLocalizedReplay;
            try {
                WindingContouring.UseLocalizedReplay = false;
                MeshRobustRepair.UseLocalizedReplay = false;

                // Thread-static isolation: a worker thread still sees the true default
                bool[] workerStillTrue = System.Threading.Tasks.Task.Run(() => new[] {
                    WindingContouring.UseLocalizedReplay,
                    MeshRobustRepair.UseLocalizedReplay
                }).GetAwaiter().GetResult();
                Assert.True(workerStillTrue[0]);
                Assert.True(workerStillTrue[1]);

                DMesh3 legacyRes = WindingContouring.PostProcess(
                    new DMesh3(standIn), cleanup: false, reduceTolerance: reduceTol, cellSize: cellSize,
                    () => false, (_) => { });
                Assert.Null(WindingContouring.LastReplayStats);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(legacyRes, true));
                Assert.Equal(MasterStandInTris, legacyRes.TriangleCount);
                Assert.Equal(MasterStandInHash, ReducerPairedContactsTests.Hash(legacyRes));

                // Also matches explicit full-mesh Pass-2 Reducer directly
                DMesh3 expectedLegacy = new DMesh3(standIn);
                var fullReducer = new Reducer(expectedLegacy) {
                    AreaWeightedQuadrics = false,
                    EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad),
                    MinCollapseTriangleQuality = 0.05,
                    PreventSelfIntersections = true
                };
                fullReducer.ReduceToMaxQuadricError(tol * tol);
                expectedLegacy = new DMesh3(expectedLegacy, true);
                Assert.Equal(MasterStandInHash, ReducerPairedContactsTests.Hash(expectedLegacy));

                // 3. MeshRobustRepair.SimplifyWithin with UseLocalizedReplay = false clears LastWrapReplayStats
                //    and reproduces master's legacy per-collapse si_grid hashes (both slabs > 0 and slabs == 0)
                DMesh3 obstacle = MakeSphere(0.90, 10, Vector3d.Zero);
                DMesh3 wrap = MakeSphere(1.0, 12, Vector3d.Zero);
                int sub;
                DMesh3 wrapLegacySlabs = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.02, maxDistance: 0.04, checkSelfIntersections: true,
                    cancelF: () => false, out sub, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 4, maxThreads: 2, phases: null, keepClearOf: obstacle);
                Assert.Null(MeshRobustRepair.LastWrapReplayStats);
                Assert.NotNull(wrapLegacySlabs);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(wrapLegacySlabs, true));
                Assert.Equal(MasterWrapSlabsHash, ReducerPairedContactsTests.Hash(wrapLegacySlabs));

                DMesh3 wrapLegacySerial = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.02, maxDistance: 0.04, checkSelfIntersections: true,
                    cancelF: () => false, out sub, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 0, maxThreads: 1, phases: null, keepClearOf: obstacle);
                Assert.Null(MeshRobustRepair.LastWrapReplayStats);
                Assert.NotNull(wrapLegacySerial);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(wrapLegacySerial, true));
                Assert.Equal(MasterWrapSerialHash, ReducerPairedContactsTests.Hash(wrapLegacySerial));

                // Compare with UseLocalizedReplay = true on the same wrap (bit-identical to master)
                MeshRobustRepair.UseLocalizedReplay = true;
                DMesh3 wrapReplaySlabs = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.02, maxDistance: 0.04, checkSelfIntersections: true,
                    cancelF: () => false, out sub, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 4, maxThreads: 2, phases: null, keepClearOf: obstacle);
                Assert.NotNull(MeshRobustRepair.LastWrapReplayStats);
                Assert.Equal(MasterWrapSlabsHash, ReducerPairedContactsTests.Hash(wrapReplaySlabs));
            } finally {
                WindingContouring.UseLocalizedReplay = prevSolid;
                MeshRobustRepair.UseLocalizedReplay = prevWrap;
            }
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
            Assert.False(stats1.UsedFullFallback);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m1, true), true));
            Assert.True(m1.TriangleCount < src.TriangleCount);
            Assert.Equal(ReducerPairedContactsTests.Hash(m1), ReducerPairedContactsTests.Hash(m2));
            Assert.Equal(stats1.Rounds, stats2.Rounds);
            Assert.Equal(stats1.MarkedVertices, stats2.MarkedVertices);

            // Reuse check: caller's LocalizedSelfIntersectionVertices mask is never mutated, and reusing one Reducer
            // across sequential calls matches fresh Reducers (including toggling RecordCollapseLog and mask off/on).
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
            DMesh3 midReuse = new DMesh3(mReuse);

            // Toggle off RecordCollapseLog & localized mask on the same instance, then verify fresh Reducer matches
            rReuse.RecordCollapseLog = false;
            rReuse.LocalizedSelfIntersectionVertices = null;
            rReuse.ReduceToMaxQuadricError(maxErr);
            Assert.Null(rReuse.CollapseLog);
            Assert.Equal(snapshot, callerMask);

            DMesh3 mFresh = new DMesh3(midReuse);
            var rFresh = new Reducer(mFresh) { PreventSelfIntersections = true };
            cfg(rFresh);
            rFresh.ReduceToMaxQuadricError(maxErr);
            Assert.Equal(ReducerPairedContactsTests.Hash(new DMesh3(mFresh, true)), ReducerPairedContactsTests.Hash(new DMesh3(mReuse, true)));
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
            Assert.True(stats.Rounds >= 1);
            Assert.False(stats.UsedFullFallback);
            Assert.Equal(0, stats.FinalSelfIntersections);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true), true));
            Assert.True(m.TriangleCount < src.TriangleCount);
        }

        [Fact]
        public void LocalizedSelfIntersection_EmptyMask_StillEnforcesKeepClearOf()
        {
            DMesh3 obstacle = MakeSphere(0.988, 10, Vector3d.Zero);
            var clearTree = new DMeshAABBTree3(obstacle, true);
            DMesh3 src = MakeSphere(1.0, 12, Vector3d.Zero);
            int initialCount = src.TriangleCount;

            List<Triangle3d> CollectTris(DMesh3 mesh)
            {
                var tris = new List<Triangle3d>(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    tris.Add(new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)));
                }
                return tris;
            }

            // Control without KeepClearOf: must actually penetrate the obstacle so removing collapse_meets_obstacle_only fails
            DMesh3 mControl = new DMesh3(src);
            var rControl = new Reducer(mControl) {
                PreventSelfIntersections = false,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5,
                MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                CollapseQualityAgainstWorst = true
            };
            rControl.ReduceToMaxQuadricError(0.05);
            Assert.True(Reducer.TrianglesTouch(clearTree, CollectTris(mControl)), "Control without KeepClearOf must touch obstacle");

            // Empty SI mask with KeepClearOf: skips si_grid but enforces KeepClearOf on every collapse
            DMesh3 m = new DMesh3(src);
            var r = new Reducer(m) {
                KeepClearOf = clearTree,
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = new bool[0],
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5,
                MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                CollapseQualityAgainstWorst = true
            };
            r.ReduceToMaxQuadricError(0.05);

            Assert.True(m.TriangleCount < initialCount);
            Assert.False(Reducer.TrianglesTouch(clearTree, CollectTris(m)));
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
            bool[] maskSnap = (bool[])mask.Clone();

            double MaxVertexDistInRegion(DMesh3 mesh, bool positiveX)
            {
                double maxD = 0;
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(v);
                    if (positiveX ? p.x <= 0.25 : p.x >= -0.25) continue;
                    int t = refTree.FindNearestTriangle(p);
                    if (t >= 0) maxD = Math.Max(maxD, Math.Sqrt(MeshQueries.TriDistanceSqr(refTree.Mesh, t, p)));
                }
                return maxD;
            }

            // Unconstrained control violates MaxDeviation=1e-4 on x > 0.25
            DMesh3 mFree = new DMesh3(src);
            var rFree = new Reducer(mFree) { AreaWeightedQuadrics = false, EdgeFlipTolerance = 0.5 };
            rFree.ReduceToMaxQuadricError(0.05);
            Assert.True(MaxVertexDistInRegion(mFree, true) > 1e-3, "Control must exceed 1e-4 on marked region");

            DMesh3 mLocal = new DMesh3(src);
            var rLocal = new Reducer(mLocal) {
                MaxDeviation = 1e-4,
                LocalizedDeviationVertices = mask,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            rLocal.SetDeviationReference(refTree);
            rLocal.ReduceToMaxQuadricError(0.05);
            Assert.Equal(maskSnap, mask); // caller mask never mutated

            DMesh3 mGlobal = new DMesh3(src);
            var rGlobal = new Reducer(mGlobal) {
                MaxDeviation = 1e-4,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            rGlobal.SetDeviationReference(refTree);
            rGlobal.ReduceToMaxQuadricError(0.05);

            // Marked hemisphere stays within MaxDeviation, while unmarked hemisphere reduces freely
            Assert.True(MaxVertexDistInRegion(mLocal, true) <= 1.1e-4, $"Marked region exceeded MaxDeviation: {MaxVertexDistInRegion(mLocal, true)}");
            Assert.True(MaxVertexDistInRegion(mLocal, false) > 1e-3, "Unmarked region should reduce beyond 1e-4");
            Assert.True(mLocal.TriangleCount < mGlobal.TriangleCount,
                $"Expected localized ({mLocal.TriangleCount}) < global ({mGlobal.TriangleCount})");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(mLocal, true), false));

            // SampleDeviation also respects LocalizedDeviationVertices
            DMesh3 mSampleLocal = new DMesh3(src);
            var rSampleLocal = new Reducer(mSampleLocal) {
                SampleDeviation = 1e-4,
                SampleReference = refTree,
                LocalizedDeviationVertices = mask,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            rSampleLocal.ReduceToMaxQuadricError(0.05);
            Assert.Equal(maskSnap, mask);
            Assert.True(MaxVertexDistInRegion(mSampleLocal, true) <= 1.5e-4);
            Assert.True(MaxVertexDistInRegion(mSampleLocal, false) > 1e-3);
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
                Assert.True(WindingContouring.LastReplayStats.InitialSelfIntersections > 0);
                Assert.False(WindingContouring.LastReplayStats.UsedFullFallback);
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
            Assert.True(p1.SlabReplayRounds >= 1, $"Expected per-slab replay rounds >= 1, got {p1.SlabReplayRounds}");
            Assert.True(p1.LastReplayStats.Rounds > 1, $"Expected total replay rounds > 1 across 4 slabs, got {p1.LastReplayStats.Rounds}");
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

        [Fact]
        public void LocalizedReplay_EdgeCases_EmptyNonCompactPreExistingSiCancelAndUnionQueryOff()
        {
            // 1. Empty mesh: no crash, zero stats
            DMesh3 empty = new DMesh3();
            var stEmpty = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                empty, 0.01, null, MeshRepairMetrics.SelfIntersectionPairs);
            Assert.Equal(0, stEmpty.Rounds);
            Assert.Equal(0, stEmpty.FinalSelfIntersections);

            // 2. Non-compact mesh with vertex/triangle ID gaps
            DMesh3 gapped = MakeThinShell(8, 0.99);
            int extraV = gapped.AppendVertex(new Vector3d(50, 50, 50));
            gapped.RemoveVertex(extraV, false);
            var stGap = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                gapped, 0.08 * 0.08,
                (r) => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; },
                MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2);
            Assert.Equal(0, stGap.FinalSelfIntersections);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(gapped, true), true));

            // 3. Pre-existing self-intersections with baselineSelfIntersections = -1: stops without needless fallback if SI does not worsen
            DMesh3 preSi = MakeSphere(1.0, 8, Vector3d.Zero);
            DMesh3 overlapping = MakeSphere(1.0, 8, new Vector3d(0.5, 0, 0));
            new MeshEditor(preSi).AppendMesh(overlapping);
            int baseSi = MeshRepairMetrics.SelfIntersections(preSi);
            Assert.True(baseSi > 0);
            var stPre = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                preSi, 1e-6,
                (r) => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; },
                MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: -1, marginRings: 2, maxReplayRounds: 2);
            Assert.True(stPre.FinalSelfIntersections <= baseSi);

            // 4. Mid-run cancellation: returns promptly with FinalSelfIntersections == -1 and no crash
            DMesh3 cancelMesh = MakeThinShell(10, 0.99);
            int checks = 0;
            bool CancelAfterFew() => ++checks > 20;
            var stCancel = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                cancelMesh, 0.08 * 0.08,
                (r) => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; },
                MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2,
                cancelF: CancelAfterFew);
            Assert.Equal(-1, stCancel.FinalSelfIntersections);

            // 5. SelfIntersectionUnionQuery = false with LocalizedSelfIntersectionVertices + AreaWeightedQuadrics = true at scale 2^10
            DMesh3 baseShell = MakeThinShell(8, 0.99);
            DMesh3 scaled = new DMesh3(baseShell);
            double s = 1024.0;
            MeshTransforms.Scale(scaled, s);
            double errAw = 0.08 * 0.08 * 0.01; // area-weighted quadric error scales as s^4
            DMesh3 mUnionOn = new DMesh3(scaled);
            var stOn = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                mUnionOn, errAw * s * s * s * s,
                (r) => { r.AreaWeightedQuadrics = true; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; r.SelfIntersectionUnionQuery = true; },
                MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2);
            DMesh3 mUnionOff = new DMesh3(scaled);
            var stOff = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                mUnionOff, errAw * s * s * s * s,
                (r) => { r.AreaWeightedQuadrics = true; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; r.SelfIntersectionUnionQuery = false; },
                MeshRepairMetrics.SelfIntersectionPairs, baselineSelfIntersections: 0, marginRings: 3, maxReplayRounds: 2);
            Assert.Equal(0, stOn.FinalSelfIntersections);
            Assert.Equal(0, stOff.FinalSelfIntersections);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(mUnionOn, true), true));
            Assert.Equal(ReducerPairedContactsTests.Hash(new DMesh3(mUnionOn, true)), ReducerPairedContactsTests.Hash(new DMesh3(mUnionOff, true)));

            // 6. Localized SI grid expansion cap: mark a single vertex on a dense grid box and reduce aggressively so
            // propagated marks walk outside the initial padded cluster box, exercising ensure_local_si_covers + cap.
            DMesh3 drift = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 16 }.Generate().MakeDMesh();
            bool[] oneVert = new bool[drift.MaxVertexID];
            oneVert[0] = true;
            var rDrift = new Reducer(drift) {
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = oneVert,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5,
                MinCollapseTriangleQuality = 0.05
            };
            rDrift.ReduceToTriangleCount(24);
            Assert.True(rDrift.LocalSiGridExpansions > 0, "Propagated collapses must trigger ensure_local_si_covers");
            Assert.True(rDrift.LocalSiGridExpansions <= 9, $"Expansion cap must bound scans, got {rDrift.LocalSiGridExpansions}");
            Assert.Equal("", rDrift.CheckLocalTriangleGridInvariant());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(drift, true), true));
        }

        // N1 (kills M13): thin obstacle hovering strictly inside the swept region of a dome collapse (touching neither
        // the old dome nor the flat base). Empty-mask localized replay with KeepClearOfSwept=true must match baseline
        // bit-for-bit, while KeepClearOfSwept=false jumps over the obstacle and produces a different mesh.
        [Fact]
        public void LocalizedSelfIntersection_EmptyMask_SweptObstacle_MatchesBaselineAndDiffersFromSweptFalse()
        {
            // Flat 4x4 sheet in z = 0 with a single raised center apex at (0, 0, 0.12).
            // Collapsing an edge from the apex onto a z = 0 neighbor flattens the apex onto z = 0 in ONE collapse,
            // jumping straight over a tiny floating triangle at z = 0.06 without any new z = 0 triangle touching it.
            DMesh3 src = new DMesh3();
            int N = 4;
            int[,] vid = new int[N + 1, N + 1];
            for (int iy = 0; iy <= N; ++iy) {
                for (int ix = 0; ix <= N; ++ix) {
                    double x = -1.0 + 2.0 * ix / N;
                    double y = -1.0 + 2.0 * iy / N;
                    double z = (ix == N / 2 && iy == N / 2) ? 0.12 : 0.0;
                    vid[ix, iy] = src.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int iy = 0; iy < N; ++iy) {
                for (int ix = 0; ix < N; ++ix) {
                    src.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    src.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            }

            // Tiny horizontal obstacle triangle hovering at z = 0.06 strictly inside the apex pyramid (clear of both
            // the old pyramid faces and the flattened z = 0 plane)
            DMesh3 obstacle = new DMesh3();
            int o0 = obstacle.AppendVertex(new Vector3d(-0.02, -0.02, 0.06));
            int o1 = obstacle.AppendVertex(new Vector3d( 0.02, -0.02, 0.06));
            int o2 = obstacle.AppendVertex(new Vector3d( 0.00,  0.02, 0.06));
            obstacle.AppendTriangle(o0, o1, o2);
            var clearTree = new DMeshAABBTree3(obstacle, true);

            DMesh3 RunCase(bool emptyMask, bool swept)
            {
                DMesh3 m = new DMesh3(src);
                var r = new Reducer(m) {
                    KeepClearOf = clearTree,
                    KeepClearOfSwept = swept,
                    PreventSelfIntersections = true,
                    LocalizedSelfIntersectionVertices = emptyMask ? new bool[0] : null,
                    AreaWeightedQuadrics = false,
                    EdgeFlipTolerance = 0.5,
                    MinCollapseTriangleQuality = 0.05
                };
                r.ReduceToMaxQuadricError(0.25);
                return new DMesh3(m, true);
            }

            DMesh3 baseSwept = RunCase(emptyMask: false, swept: true);
            DMesh3 replaySwept = RunCase(emptyMask: true, swept: true);
            DMesh3 replayUnswept = RunCase(emptyMask: true, swept: false);

            Assert.Equal(ReducerPairedContactsTests.Hash(baseSwept), ReducerPairedContactsTests.Hash(replaySwept));
            Assert.NotEqual(ReducerPairedContactsTests.Hash(replaySwept), ReducerPairedContactsTests.Hash(replayUnswept));
            Assert.True(replayUnswept.TriangleCount < replaySwept.TriangleCount,
                $"Expected unswept ({replayUnswept.TriangleCount}) to jump obstacle and collapse further than swept ({replaySwept.TriangleCount})");

            // #2450 coupling: toggle identity (KeepClearOfSingleWalk true vs false) through collapse_meets_obstacle_only,
            // both on this swept-obstacle apex case and on a near-contact sphere wrap with Swept = true and false.
            foreach (bool swept in new[] { true, false }) {
                DMesh3 mOn = new DMesh3(src), mOff = new DMesh3(src);
                var rOn = new Reducer(mOn) {
                    KeepClearOf = clearTree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = true,
                    PreventSelfIntersections = true, LocalizedSelfIntersectionVertices = new bool[0],
                    AreaWeightedQuadrics = false, EdgeFlipTolerance = 0.5, MinCollapseTriangleQuality = 0.05
                };
                var rOff = new Reducer(mOff) {
                    KeepClearOf = clearTree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = false,
                    PreventSelfIntersections = true, LocalizedSelfIntersectionVertices = new bool[0],
                    AreaWeightedQuadrics = false, EdgeFlipTolerance = 0.5, MinCollapseTriangleQuality = 0.05
                };
                rOn.ReduceToMaxQuadricError(0.25);
                rOff.ReduceToMaxQuadricError(0.25);
                Assert.Equal(ReducerPairedContactsTests.Hash(new DMesh3(mOff, true)), ReducerPairedContactsTests.Hash(new DMesh3(mOn, true)));
            }

            DMesh3 sphObs = MakeSphere(0.95, 10, Vector3d.Zero);
            var sphTree = new DMeshAABBTree3(sphObs, true);
            DMesh3 sphSrc = MakeSphere(1.0, 12, Vector3d.Zero);
            foreach (bool swept in new[] { true, false }) {
                DMesh3 mOn = new DMesh3(sphSrc), mOff = new DMesh3(sphSrc);
                var rOn = new Reducer(mOn) {
                    KeepClearOf = sphTree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = true,
                    PreventSelfIntersections = true, LocalizedSelfIntersectionVertices = new bool[0],
                    AreaWeightedQuadrics = false, EdgeFlipTolerance = 0.5,
                    MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality, CollapseQualityAgainstWorst = true
                };
                var rOff = new Reducer(mOff) {
                    KeepClearOf = sphTree, KeepClearOfSwept = swept, KeepClearOfSingleWalk = false,
                    PreventSelfIntersections = true, LocalizedSelfIntersectionVertices = new bool[0],
                    AreaWeightedQuadrics = false, EdgeFlipTolerance = 0.5,
                    MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality, CollapseQualityAgainstWorst = true
                };
                rOn.ReduceToMaxQuadricError(0.05);
                rOff.ReduceToMaxQuadricError(0.05);
                Assert.Equal(ReducerPairedContactsTests.Hash(new DMesh3(mOff, true)), ReducerPairedContactsTests.Hash(new DMesh3(mOn, true)));
            }
        }

        // N2 (kills M10): after a partial-mask reduction with many unmarked collapses adjacent to the marked region,
        // every live triangle touching localSiBoxes must be in triangleGrid with its exact current box and no dead entries.
        [Fact]
        public void LocalizedSelfIntersection_PartialMask_MaintainsExactLocalTriangleGridInvariant()
        {
            DMesh3 m = MakeSphere(1.0, 12, Vector3d.Zero);
            int initialTris = m.TriangleCount;
            bool[] partial = new bool[m.MaxVertexID];
            int marked = 0;
            foreach (int v in m.VertexIndices()) {
                if (m.GetVertex(v).x > 0.75) { partial[v] = true; marked++; }
            }
            Assert.True(marked > 0 && marked < m.VertexCount / 4);

            var r = new Reducer(m) {
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = partial,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5,
                MinCollapseTriangleQuality = 0.05
            };
            r.ReduceToMaxQuadricError(0.05 * 0.05);

            Assert.True(m.TriangleCount < initialTris / 2, "Reduction must perform many unmarked collapses");
            Assert.Equal("", r.CheckLocalTriangleGridInvariant());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true), true));
        }

        // O1 (kills M12): empty SI mask with KeepClearOf must still enforce SelfIntersectionValenceLimit on flat lattices (#1975).
        [Fact]
        public void LocalizedSelfIntersection_EmptyMask_KeepClearOf_EnforcesValenceLimitOnFlatLattice()
        {
            DMesh3 m = new DMesh3();
            int N = 12;
            int[,] vid = new int[N + 1, N + 1];
            var cons = new MeshConstraints();
            for (int iy = 0; iy <= N; ++iy) {
                for (int ix = 0; ix <= N; ++ix) {
                    int v = m.AppendVertex(new Vector3d(ix, iy, 0));
                    vid[ix, iy] = v;
                    if (ix == 0 || ix == N || iy == 0 || iy == N)
                        cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                }
            }
            for (int iy = 0; iy < N; ++iy) {
                for (int ix = 0; ix < N; ++ix) {
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            }
            foreach (int eid in m.BoundaryEdgeIndices())
                cons.SetOrUpdateEdgeConstraint(eid, EdgeConstraint.FullyConstrained);

            DMesh3 farObs = MakeSphere(0.5, 4, new Vector3d(0, 0, -50));
            var clearTree = new DMeshAABBTree3(farObs, true);

            int limit = 12;
            // Control without PreventSelfIntersections: pinned rim forces high-valence star (> limit), so M12 fails
            DMesh3 mCtrl = new DMesh3(m);
            var rCtrl = new Reducer(mCtrl) {
                PreventSelfIntersections = false,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            rCtrl.SetExternalConstraints(cons);
            rCtrl.ReduceToMaxQuadricError(1e-2);
            int ctrlMaxValence = 0;
            foreach (int v in mCtrl.VertexIndices())
                ctrlMaxValence = Math.Max(ctrlMaxValence, mCtrl.GetVtxTriangleCount(v));
            Assert.True(ctrlMaxValence > limit, $"Control must exceed valence limit {limit}, got {ctrlMaxValence}");

            var r = new Reducer(m) {
                KeepClearOf = clearTree,
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = new bool[0],
                SelfIntersectionValenceLimit = limit,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            r.SetExternalConstraints(cons);
            r.ReduceToMaxQuadricError(1e-2);

            int maxValence = 0;
            foreach (int v in m.VertexIndices())
                maxValence = Math.Max(maxValence, m.GetVtxTriangleCount(v));
            Assert.True(maxValence <= limit, $"Valence limit {limit} violated under KeepClearOf + empty SI mask: got {maxValence}");
            Assert.True(m.TriangleCount < 2 * N * N / 2);
        }

        // O2 (kills M9): PairCoincidentVertices with partial LocalizedSelfIntersectionVertices propagates marks
        // across twin vertices on coincident contact sheets and keeps the result self-intersection free.
        [Fact]
        public void LocalizedSelfIntersection_PairCoincidentVertices_PropagatesMarksAndStaysClean()
        {
            // Two flat coincident open sheets with matching vertex coordinates in z = 0 (reversed orientation)
            DMesh3 MakeSheet(bool reverse)
            {
                DMesh3 s = new DMesh3();
                int N = 6;
                int[,] v = new int[N + 1, N + 1];
                for (int j = 0; j <= N; ++j)
                    for (int i = 0; i <= N; ++i)
                        v[i, j] = s.AppendVertex(new Vector3d(i, j, 0.05 * Math.Sin(i) * Math.Cos(j)));
                for (int j = 0; j < N; ++j) {
                    for (int i = 0; i < N; ++i) {
                        if (reverse) {
                            s.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i + 1, j]);
                            s.AppendTriangle(v[i, j], v[i, j + 1], v[i + 1, j + 1]);
                        } else {
                            s.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                            s.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                        }
                    }
                }
                return s;
            }
            DMesh3 a = MakeSheet(false);
            int sheetAVertLimit = a.MaxVertexID;
            new MeshEditor(a).AppendMesh(MakeSheet(true));

            // Mark only vertices on sheet A (x >= 2), leaving sheet B unmarked
            bool[] mask = new bool[a.MaxVertexID];
            for (int v = 0; v < sheetAVertLimit; ++v)
                if (a.IsVertex(v) && a.GetVertex(v).x >= 2.0) mask[v] = true;

            var r = new Reducer(a) {
                PairCoincidentVertices = true,
                PreventSelfIntersections = true,
                LocalizedSelfIntersectionVertices = mask,
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = 0.5
            };
            r.ReduceToMaxQuadricError(0.05);
            Assert.True(r.PairedCollapses > 0, "Test must exercise paired twin collapses");
            Assert.Equal("", r.CheckLocalTriangleGridInvariant());
            Assert.True(a.TriangleCount < 2 * 6 * 6 * 2);
        }

        [Fact]
        public void SimplifyWithin_DeviationRetryPaths_BothSerialLocalizedAndPartitionedRetrySlabs()
        {
            DMesh3 wrap = MakeSphere(1.0, 12, Vector3d.Zero);
            bool prev = MeshRobustRepair.UseLocalizedReplay;
            try {
                MeshRobustRepair.UseLocalizedReplay = true;
                // Force deviation retry: quadricDistance >> maxDistance so Pass 1 fails certified_within and triggers retry
                var phasesSerial = new Dictionary<string, long>();
                DMesh3 resSerial = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.15, maxDistance: 0.004, checkSelfIntersections: true,
                    cancelF: () => false, out _, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 0, maxThreads: 1, phases: phasesSerial, keepClearOf: null);
                Assert.NotNull(resSerial);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(resSerial, true));
                Assert.True(phasesSerial.ContainsKey("retry") || phasesSerial.ContainsKey("retry2"),
                    "Serial localized SimplifyWithin must exercise deviation retry");

                var phasesSlabs = new Dictionary<string, long>();
                DMesh3 resSlabs = MeshRobustRepair.SimplifyWithin(
                    wrap, quadricDistance: 0.15, maxDistance: 0.004, checkSelfIntersections: true,
                    cancelF: () => false, out _, minQuality: MeshRobustRepair.WrapSimplifyMinQuality,
                    qualityAgainstWorst: true, slabs: 4, maxThreads: 2, phases: phasesSlabs, keepClearOf: null);
                Assert.NotNull(resSlabs);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(resSlabs, true));
                Assert.True(phasesSlabs.ContainsKey("retry") || phasesSlabs.ContainsKey("retry2"),
                    "Partitioned localized SimplifyWithin must exercise RetrySlabs deviation retry");
            } finally {
                MeshRobustRepair.UseLocalizedReplay = prev;
            }
        }
    }
}
