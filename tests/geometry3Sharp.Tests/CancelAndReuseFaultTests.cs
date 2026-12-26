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
    /// Regression tests for cancellation and instance-reuse defects from #3930 Wave B:
    /// GuardedRemesh / Remesher.CheckedPasses rollback on cancel, MeshGeodesicDistance cache key
    /// on Mesh reference (Laplacian, unit-scale mesh cache, and TracePath), MeshOffset
    /// RefineUncertified cancel status and reason, RemesherPro queue/state teardown on cancel,
    /// MeshAutoRepair pre-cancel and crack-stage cancel, SmoothedHoleFill / MinimalHoleFill reuse
    /// reset, and MeshAlphaWrap reuse reset.
    /// </summary>
    public class CancelAndReuseFaultTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeBoxWithHole(double size = 2.0, int divs = 4, int removeTriangles = 4)
        {
            DMesh3 m = MakeBox(0, 0, 0, size, size, size, divs);
            Vector3d target = new Vector3d(0.5 * size, 0.5 * size, size);
            List<int> topTris = m.TriangleIndices()
                .Where(tid => {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                    return c.z > size - 1e-6;
                })
                .OrderBy(tid => {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                    return c.DistanceSquared(target);
                })
                .Take(removeTriangles)
                .ToList();
            Assert.Equal(removeTriangles, topTris.Count);
            foreach (int tid in topTris)
                m.RemoveTriangle(tid, false, false);
            return m;
        }

        static DMesh3 MakeThinTube(int slices, double height, double outerR, double wall, int rings)
        {
            double innerR = outerR - wall;
            var m = new DMesh3();
            int[,] outV = new int[rings + 1, slices];
            int[,] inV = new int[rings + 1, slices];
            for (int r = 0; r <= rings; ++r) {
                double z = height * r / rings;
                for (int s = 0; s < slices; ++s) {
                    double a = 2.0 * Math.PI * s / slices;
                    double c = Math.Cos(a), sn = Math.Sin(a);
                    outV[r, s] = m.AppendVertex(new Vector3d(outerR * c, outerR * sn, z));
                    inV[r, s] = m.AppendVertex(new Vector3d(innerR * c, innerR * sn, z));
                }
            }
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    int s1 = (s + 1) % slices;
                    m.AppendTriangle(outV[r, s], outV[r, s1], outV[r + 1, s1]);
                    m.AppendTriangle(outV[r, s], outV[r + 1, s1], outV[r + 1, s]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s1], inV[r, s1]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s], inV[r + 1, s1]);
                }
            }
            for (int s = 0; s < slices; ++s) {
                int s1 = (s + 1) % slices;
                m.AppendTriangle(outV[0, s], inV[0, s1], outV[0, s1]);
                m.AppendTriangle(outV[0, s], inV[0, s], inV[0, s1]);
                m.AppendTriangle(outV[rings, s], outV[rings, s1], inV[rings, s1]);
                m.AppendTriangle(outV[rings, s], inV[rings, s1], inV[rings, s]);
            }
            return m;
        }

        sealed class TrackingCheckedRemesher : Remesher
        {
            public int Rollbacks;
            public TrackingCheckedRemesher(DMesh3 m) : base(m) { }
            protected override void OnPassRolledBack() { Rollbacks++; }
        }

        sealed class TrackingRemesherPro : RemesherPro
        {
            public int PassOpenCount, OpsOpenCount, SmoothEndCount;
            public Action OnOpsEnd, OnSmoothEnd;
            public TrackingRemesherPro(DMesh3 m) : base(m) { }
            protected override void begin_pass() { PassOpenCount++; base.begin_pass(); }
            protected override void end_pass() { PassOpenCount--; base.end_pass(); }
            protected override void begin_ops() { OpsOpenCount++; base.begin_ops(); }
            protected override void end_ops() { OpsOpenCount--; base.end_ops(); OnOpsEnd?.Invoke(); }
            protected override void end_smooth() { SmoothEndCount++; base.end_smooth(); OnSmoothEnd?.Invoke(); }
        }

        [Fact]
        public void GuardedRemesh_CancelDuringCheckedPassAttempt0_RollsBackWithoutSelfIntersections()
        {
            DMesh3 tube = MakeThinTube(16, 4.0, 1.0, 0.05, 6);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(tube));

            Func<DMesh3, Remesher> makeBase = m => {
                var r = new Remesher(m) {
                    EnableFlips = true,
                    EnableCollapses = true,
                    EnableSplits = true,
                    EnableSmoothing = true,
                    SmoothSpeedT = 0.5,
                    MinTriangleQuality = 0.2
                };
                r.SetTargetEdgeLength(0.8);
                return r;
            };
            Action<Remesher> passes = r => { for (int i = 0; i < 15; ++i) r.BasicRemeshPass(); };

            var mesh = new DMesh3(tube);
            int makeCalls = 0;
            bool cancelFired = false;
            int rerunPolls = 0;

            GuardedRemeshStatus status = GuardedRemesh.Run(mesh,
                x => {
                    int call = ++makeCalls;
                    var r = makeBase(x);
                    if (call >= 2) {
                        r.Progress = new ProgressCancel(() => {
                            if (cancelFired) return true;
                            if ((++rerunPolls & 63) == 0 && MeshRepairMetrics.HasSelfIntersections(x)) {
                                cancelFired = true;
                                return true;
                            }
                            return false;
                        });
                    }
                    return r;
                },
                passes,
                maxRerunTriangles: 0,
                maxRerunWork: 0,
                out _);

            Assert.True(cancelFired, "Expected rerun to cancel once unguarded attempt 0 produced a self-intersection");
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, status);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(mesh),
                "GuardedRemesh returned GuardedRerun with self-intersections left from cancelled attempt 0");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            // Direct CheckedPasses rollback check: ModifiedEdgesLastPass == 0 and OnPassRolledBack invoked.
            var directMesh = new DMesh3(tube);
            var beforeDirect = new DMesh3(directMesh);
            bool directCancelled = false;
            int directPolls = 0;
            var tr = new TrackingCheckedRemesher(directMesh) {
                CheckedPasses = true,
                PreventSelfIntersections = true,
                EnableFlips = true,
                EnableCollapses = true,
                EnableSplits = true,
                EnableSmoothing = true,
                SmoothSpeedT = 0.5,
                MinTriangleQuality = 0.2,
                Progress = new ProgressCancel(() => {
                    if (directCancelled) return true;
                    if (++directPolls >= 20) { directCancelled = true; return true; }
                    return false;
                })
            };
            tr.SetTargetEdgeLength(0.8);
            tr.BasicRemeshPass();
            Assert.True(directCancelled);
            Assert.Equal(0, tr.ModifiedEdgesLastPass);
            Assert.True(tr.Rollbacks >= 1);
            Assert.Equal("", Invariance.Difference(beforeDirect, directMesh));
        }

        [Fact]
        public void MeshGeodesicDistance_ReuseDifferentMeshSameTimestamp_Recomputes()
        {
            DMesh3 smallBox = MakeBox(0, 0, 0, 1, 1, 1, 2);
            DMesh3 largeBox = MakeBox(0, 0, 0, 10, 10, 10, 2);
            Assert.Equal(smallBox.ShapeTimestamp, largeBox.ShapeTimestamp);

            // Assigning a different mesh with equal ShapeTimestamp must rebuild cache.
            var gd = new MeshGeodesicDistance(smallBox);
            Assert.True(gd.Compute(new[] { 0 }));
            double smallMax = gd.Distance.Max();

            // Swapping Mesh before recomputing must invalidate TracePath too.
            gd.Mesh = largeBox;
            Assert.Throws<InvalidOperationException>(() => gd.TracePath(largeBox.VertexCount - 1));

            Assert.True(gd.Compute(new[] { 0 }));
            var gdFresh = new MeshGeodesicDistance(largeBox);
            Assert.True(gdFresh.Compute(new[] { 0 }));
            Assert.Equal(gdFresh.Distance.Max(), gd.Distance.Max(), 12);
            Assert.True(gd.Distance.Max() > 5.0 * smallMax);

            // Unit-scale MU cache (same non-zero scaleExp = 9 and equal ShapeTimestamp on both boxes)
            // must invalidate when swapping Mesh, for both vertex and point TracePath calls.
            DMesh3 scaledBoxA = MakeBox(0, 0, 0, 1024, 1024, 1024, 2);
            DMesh3 scaledBoxB = MakeBox(500, 0, 0, 1524, 1024, 1024, 2);
            Assert.Equal(scaledBoxA.ShapeTimestamp, scaledBoxB.ShapeTimestamp);
            var gdScaled = new MeshGeodesicDistance(scaledBoxA);
            Assert.True(gdScaled.Compute(new[] { 0 }));
            int farVid = scaledBoxA.VertexCount - 1;
            var pathA = gdScaled.TracePath(farVid);
            Assert.True(pathA.Count >= 2);
            var ptPathA = gdScaled.TracePath(scaledBoxA.GetVertex(farVid));
            Assert.True(ptPathA.Count >= 2);

            gdScaled.Mesh = scaledBoxB;
            Assert.True(gdScaled.Compute(new[] { 0 }));
            var pathB = gdScaled.TracePath(farVid);
            Assert.True(pathB.Count >= 2);
            Assert.True(pathB[0].Distance(scaledBoxB.GetVertex(farVid)) < 1e-6);
            Assert.True(pathB[pathB.Count - 1].Distance(scaledBoxB.GetVertex(0)) < 1e-6);
            var ptPathB = gdScaled.TracePath(scaledBoxB.GetVertex(farVid));
            Assert.True(ptPathB.Count >= 2);
            Assert.True(ptPathB[0].Distance(scaledBoxB.GetVertex(farVid)) < 1e-6);

            // Similarity.All invariance on reused MeshGeodesicDistance: bit-exact match with fresh instance
            // on every transform, and bit-exact scaling on 2^k scales.
            double refMax = gdFresh.Distance.Max();
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(largeBox, s);
                gd.Mesh = transformed;
                Assert.True(gd.Compute(new[] { 0 }));
                var freshT = new MeshGeodesicDistance(transformed);
                Assert.True(freshT.Compute(new[] { 0 }));
                Assert.Equal(freshT.Distance.Max(), gd.Distance.Max());
                if (s.IsExact)
                    Assert.Equal(refMax, gd.Distance.Max() / s.Scale);
            }
        }

        static DMesh3 MakeTiltedBox()
        {
            DMesh3 tilted = MakeBox(-1, -1, -1, 1, 1, 1, 2);
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 0.7, 0.3).Normalized, 33.0);
            foreach (int vid in tilted.VertexIndices())
                tilted.SetVertex(vid, rot * tilted.GetVertex(vid));
            return tilted;
        }

        [Fact]
        public void MeshOffset_CancelDuringLocalRefine_ReturnsCancelledWithoutFalseTopologyReason()
        {
            DMesh3 tilted = MakeTiltedBox();
            double d = 0.25;

            int localBaselinePolls = 0;
            var localBase = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { localBaselinePolls++; return false; }
            };
            Assert.True(localBase.Compute());
            Assert.True(localBase.RefineRounds >= 1 && localBase.LocalRounds >= 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(localBase.Result, checkSelfIntersections: true));

            // Determinism check: parallel run matches serial run on uncancelled RefineUncertified.
            var localPar = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = true,
                BandTolerance = 0.02 * d,
            };
            Assert.True(localPar.Compute());
            Assert.Equal("", Invariance.Difference(localBase.Result, localPar.Result));

            // Cancel inside refine_local with CheckMissingSurface = false and default CheckMissingSurface = true.
            foreach (bool checkMissing in new[] { false, true }) {
                int cut = localBaselinePolls - 10;
                int p = 0;
                bool fired = false;
                var off = new MeshOffset(tilted, d) {
                    RefineMissingSurface = false,
                    CheckMissingSurface = checkMissing,
                    RefineUncertified = true,
                    UseParallel = false,
                    BandTolerance = 0.02 * d,
                    CancelF = () => { if (p++ >= cut) { fired = true; return true; } return false; }
                };
                Assert.False(off.Compute());
                Assert.True(fired);
                Assert.Equal(MeshOffset.Status.Cancelled, off.ResultStatus);
                Assert.Equal("", off.RefineRejectReason);
            }

            // Reuse after cancel must succeed cleanly.
            int pReuse = 0;
            var offReuse = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => pReuse++ >= localBaselinePolls - 10
            };
            Assert.False(offReuse.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, offReuse.ResultStatus);
            offReuse.CancelF = () => false;
            Assert.True(offReuse.Compute());
            Assert.Equal(MeshOffset.Status.Success, offReuse.ResultStatus);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(offReuse.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void MeshOffset_CancelAtRefineEntryAndWholeGrid_ReturnsCancelledWithoutFalseReason()
        {
            DMesh3 tilted = MakeTiltedBox();
            double d = 0.25;

            // Cancel flipping true right at the entry guard of the RefineUncertified block (CheckMissingSurface = false).
            int bandPolls = 0;
            var bandOnly = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = false,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { bandPolls++; return false; }
            };
            Assert.True(bandOnly.Compute());
            int pEntry = 0;
            var offEntry = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => ++pEntry > bandPolls
            };
            Assert.False(offEntry.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, offEntry.ResultStatus);
            Assert.Equal("", offEntry.RefineRejectReason);

            // Whole-grid refinement path (ExtraCertifyDepth = 1 -> dc.Generate() + band_deviation).
            int wholePolls = 0;
            var wholeBase = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                ExtraCertifyDepth = 1,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { wholePolls++; return false; }
            };
            Assert.True(wholeBase.Compute());
            Assert.True(wholeBase.RefineRounds >= 1);

            foreach (int cut in new[] { bandPolls + 3, wholePolls - 5 }) {
                int pw = 0;
                bool fw = false;
                var offW = new MeshOffset(tilted, d) {
                    RefineMissingSurface = false,
                    CheckMissingSurface = false,
                    RefineUncertified = true,
                    ExtraCertifyDepth = 1,
                    UseParallel = false,
                    BandTolerance = 0.02 * d,
                    CancelF = () => { if (pw++ >= cut) { fw = true; return true; } return false; }
                };
                Assert.False(offW.Compute());
                Assert.True(fw);
                Assert.Equal(MeshOffset.Status.Cancelled, offW.ResultStatus);
                Assert.Equal("", offW.RefineRejectReason);
            }
        }

        [Fact]
        public void RemesherPro_CancelMidPass_SecondRunMatchesFreshInstance()
        {
            // 1. RemeshIteration cancel mid-edge-loop: queue reset + balanced begin/end pass & ops.
            DMesh3 meshA = MakeBox(0, 0, 0, 2, 2, 2, 8);
            int polls = 0;
            var rpA = new TrackingRemesherPro(meshA);
            rpA.SetTargetEdgeLength(0.15);
            rpA.Progress = new ProgressCancel(() => ++polls >= 5);
            rpA.RemeshIteration();
            Assert.Equal(0, rpA.PassOpenCount);
            Assert.Equal(0, rpA.OpsOpenCount);

            DMesh3 meshB = new DMesh3(meshA);
            Assert.Equal("", Invariance.Difference(meshA, meshB));

            rpA.Progress = null;
            rpA.RemeshIteration();
            Assert.Equal(0, rpA.PassOpenCount);
            Assert.Equal(0, rpA.OpsOpenCount);

            var rpB = new RemesherPro(meshB);
            rpB.SetTargetEdgeLength(0.15);
            rpB.RemeshIteration();

            Assert.Equal("", Invariance.Difference(meshA, meshB));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(meshA, checkSelfIntersections: false));

            // 2. Post-ops cancel and post-smooth cancel (including beforeSmoothing cleanup).
            DMesh3 target = MakeBox(0, 0, 0, 2, 2, 2, 4);
            var projTarget = new MeshProjectionTarget(target, new DMeshAABBTree3(target, true));
            foreach (bool cancelAfterSmooth in new[] { false, true }) {
                DMesh3 m1 = MakeBox(0, 0, 0, 2, 2, 2, 4);
                bool trig = false;
                var rp1 = new TrackingRemesherPro(m1) {
                    ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement,
                    PreventSelfIntersections = true,
                    Progress = new ProgressCancel(() => trig),
                };
                rp1.SetProjectionTarget(projTarget);
                rp1.SetTargetEdgeLength(0.25);
                if (cancelAfterSmooth)
                    rp1.OnSmoothEnd = () => { trig = true; };
                else
                    rp1.OnOpsEnd = () => { trig = true; };
                rp1.RemeshIteration();
                Assert.True(trig);
                Assert.Equal(0, rp1.PassOpenCount);
                Assert.Equal(0, rp1.OpsOpenCount);

                DMesh3 m2 = new DMesh3(m1);
                rp1.OnOpsEnd = null;
                rp1.OnSmoothEnd = null;
                rp1.Progress = null;
                rp1.RemeshIteration();

                var rp2 = new RemesherPro(m2) {
                    ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement,
                    PreventSelfIntersections = true,
                };
                rp2.SetProjectionTarget(projTarget);
                rp2.SetTargetEdgeLength(0.25);
                rp2.RemeshIteration();
                Assert.Equal("", Invariance.Difference(m1, m2));
            }

            // 3. FastSplitIteration cancel mid-pass.
            DMesh3 splitA = MakeBox(0, 0, 0, 2, 2, 2, 4);
            int splitPolls = 0;
            var spA = new TrackingRemesherPro(splitA);
            spA.SetTargetEdgeLength(0.15);
            spA.Progress = new ProgressCancel(() => ++splitPolls >= 5);
            spA.FastSplitIteration();
            Assert.Equal(0, spA.PassOpenCount);
            Assert.Equal(0, spA.OpsOpenCount);

            DMesh3 splitB = new DMesh3(splitA);
            spA.Progress = null;
            spA.FastSplitIteration();

            var spB = new RemesherPro(splitB);
            spB.SetTargetEdgeLength(0.15);
            spB.FastSplitIteration();
            Assert.Equal("", Invariance.Difference(splitA, splitB));

            // 4. FastestRemesh cancelled right after FastSplitIteration completes -> queue must reset.
            DMesh3 fastA = MakeBox(0, 0, 0, 2, 2, 2, 4);
            bool fastTrig = false;
            var fpA = new TrackingRemesherPro(fastA) {
                Progress = new ProgressCancel(() => fastTrig),
                OnOpsEnd = () => { fastTrig = true; }
            };
            fpA.SetTargetEdgeLength(10.0); // 0 splits so FastSplitIteration finishes cleanly, then Cancelled() fires at FastestRemesh loop exit
            fpA.FastestRemesh(nMaxIterations: 3, bDoFastSplits: true);
            Assert.True(fastTrig);

            DMesh3 fastB = new DMesh3(fastA);
            fpA.OnOpsEnd = null;
            fpA.Progress = null;
            fpA.SetTargetEdgeLength(0.25);
            fpA.RemeshIteration();

            var fpB = new RemesherPro(fastB);
            fpB.SetTargetEdgeLength(0.25);
            fpB.RemeshIteration();
            Assert.Equal("", Invariance.Difference(fastA, fastB));
        }

        [Fact]
        public void MeshAutoRepair_PreCancelledLeavesInputUnchanged_AndCrackCancelStopsBeforeAllDone()
        {
            // Pre-cancelled Apply() must not mutate caller's mesh (not even DropMistakes).
            DMesh3 m = MakeBox(0, 0, 0, 2, 2, 2, 3);
            int firstTri = m.TriangleIndices().First();
            Index3i t0 = m.GetTriangle(firstTri);
            int dv0 = m.AppendVertex(m.GetVertex(t0.a));
            int dv1 = m.AppendVertex(m.GetVertex(t0.b));
            int dv2 = m.AppendVertex(m.GetVertex(t0.c));
            m.AppendTriangle(dv0, dv1, dv2);

            var before = new DMesh3(m);
            var ar = new MeshAutoRepair(m) { Progress = new ProgressCancel(() => true) };
            Assert.False(ar.Apply());
            Assert.Equal("", Invariance.Difference(before, m));

            // Cancelled right after cracks_unique must stop immediately (never jump to all_done / collapse_short_edges).
            DMesh3 closedMesh = MakeBox(0, 0, 0, 2, 2, 2, 2);
            var stages = new List<string>();
            bool cancelAfterCracks = false;
            var arCrack = new MeshAutoRepair(closedMesh) {
                Progress = new ProgressCancel(() => cancelAfterCracks),
                OnStage = (name, _) => {
                    stages.Add(name);
                    if (name == "cracks_unique")
                        cancelAfterCracks = true;
                }
            };
            Assert.False(arCrack.Apply());
            Assert.Equal(new[] { "orient_1", "cracks_unique" }, stages);
        }

        [Fact]
        public void HoleFillers_ReuseAfterSuccess_ResetsFillOutputsOnEarlyFailure()
        {
            // SmoothedHoleFill on a 4-triangle (6-vertex) hole so remeshing produces FillVertices > 0 and MostTriangles > 0.
            DMesh3 m1 = MakeBoxWithHole(2.0, 4, removeTriangles: 4);
            var shf = new SmoothedHoleFill(m1) { KeepSurroundings = false, ConstrainToHoleInterior = false, TargetEdgeLength = 0.25 };
            Assert.True(shf.Apply());
            Assert.NotEmpty(shf.FillTriangles);
            Assert.NotEmpty(shf.FillVertices);
            Assert.True(shf.AttemptCount >= 1);
            Assert.True(shf.MostTriangles > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m1, checkSelfIntersections: true));

            // Second Apply() on now-closed mesh must clear FillTriangles, FillVertices, and per-run counters.
            Assert.False(shf.Apply());
            Assert.NotNull(shf.FillTriangles);
            Assert.Empty(shf.FillTriangles);
            Assert.NotNull(shf.FillVertices);
            Assert.Empty(shf.FillVertices);
            Assert.Equal(0, shf.AttemptCount);
            Assert.Equal(0, shf.MostTriangles);
            Assert.Equal(0.0, shf.VolumeChange);
            Assert.False(shf.RestoreIncomplete);
            Assert.False(shf.VolumeGuardRetried);
            Assert.False(shf.ConstrainedFallbackUsed);

            var shfFresh = new SmoothedHoleFill(m1);
            Assert.False(shfFresh.Apply());
            Assert.Equal(shfFresh.FillTriangles.Length, shf.FillTriangles.Length);
            Assert.Equal(shfFresh.FillVertices.Length, shf.FillVertices.Length);

            // MinimalHoleFill: second Apply() on already-filled loop must clear FillTriangles/FillVertices.
            DMesh3 m2 = MakeBoxWithHole(2.0, 4, removeTriangles: 4);
            EdgeLoop loop2 = new MeshBoundaryLoops(m2)[0];
            var mhf = new MinimalHoleFill(m2, loop2);
            Assert.True(mhf.Apply());
            Assert.NotEmpty(mhf.FillTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m2, checkSelfIntersections: true));

            Assert.False(mhf.Apply());
            Assert.NotNull(mhf.FillTriangles);
            Assert.Empty(mhf.FillTriangles);
            Assert.NotNull(mhf.FillVertices);
            Assert.Empty(mhf.FillVertices);

            var mhfFresh = new MinimalHoleFill(m2, loop2);
            Assert.False(mhfFresh.Apply());
            Assert.Equal(mhfFresh.FillTriangles.Length, mhf.FillTriangles.Length);
            Assert.Equal(mhfFresh.FillVertices.Length, mhf.FillVertices.Length);
        }

        [Fact]
        public void MeshAlphaWrap_ReuseOnEmptyInput_ResetsUsedAlphaAndOffset()
        {
            DMesh3 box = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var aw = new MeshAlphaWrap(box) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.True(aw.Compute());
            Assert.True(aw.UsedAlpha > 0 && aw.UsedOffset > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(aw.Result, checkSelfIntersections: true));

            aw.Mesh = new DMesh3();
            Assert.False(aw.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.EmptyInput, aw.Status);
            Assert.Equal(0.0, aw.UsedAlpha);
            Assert.Equal(0.0, aw.UsedOffset);

            var awFresh = new MeshAlphaWrap(new DMesh3()) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.False(awFresh.Compute());
            Assert.Equal(awFresh.UsedAlpha, aw.UsedAlpha);
            Assert.Equal(awFresh.UsedOffset, aw.UsedOffset);
        }
    }
}
