// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 (lever 3): skip the closed-mesh patch_winding loop (and closedTree build) in ExactMeshBoolean.classify
    /// when no input mesh uses exact closed winding (ExactWinding[m] is false for every m). patchWinding[root] is
    /// already initialized to noWinding, and patch_winding would filter out every candidate and return an empty array.
    /// Procedural inputs only.
    /// </summary>
    public class ExactMeshBooleanTestsSkipPatchWinding
    {
        static DMesh3 ClosedBox(Vector3d min, Vector3d max, int edgeVertices = 2)
        {
            return new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices = 2, bool openTop = true)
        {
            DMesh3 m = ClosedBox(min, max, edgeVertices);
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        static ExactMeshBoolean NewBinary(DMesh3 a, DMesh3 b, Ops op)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true
            };
        }

        static void AssertValidOpenResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            Assert.True(r.RoundingClean, $"{what}: rounding not clean (isect={r.Rounding?.RemainingIntersections}, degen={r.Rounding?.RemainingDegenerate}, falseContacts={r.Rounding?.RemainingFalseContacts})");
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, false);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        static void AssertValidClosedResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            string reason = MeshRobustRepair.NotCleanReason(r.Result, true);
            Assert.Equal("", reason);
        }

        // Open-only binary inputs (all 3 operations): patch_winding must not run (PatchWindingEvaluated == 0, fails on base),
        // and output matches direct per-piece open winding bit-for-bit. Also covers ForceGeneralizedWinding = true on closed inputs.
        [Fact]
        public void OpenOnly_SkipsPatchWinding_AndMatchesReference()
        {
            DMesh3 a = OpenBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 3, openTop: true);
            DMesh3 b = OpenBox(new Vector3d(0.75, 0.5, 0.25), new Vector3d(2.75, 2.5, 2.25), 3, openTop: false);

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                ExactMeshBoolean r = NewBinary(a, b, op);
                Assert.True(r.Compute(), $"{op}: {r.Error}");
                AssertValidOpenResult(r, $"open-only {op}");
                Assert.True(r.Patches > 0, $"{op}: expected non-empty patch list");
                Assert.Equal(0L, r.PatchWindingEvaluated);
                Assert.False(r.UsedCellGraph);

                // Bit-identical to non-traced open winding path
                ExactMeshBoolean plain = NewBinary(a, b, op);
                plain.PerPatchOpenWinding = false;
                plain.TracedOpenWinding = false;
                Assert.True(plain.Compute(), plain.Error);
                Assert.Equal(0L, plain.PatchWindingEvaluated);
                Assert.Equal("", Invariance.Difference(plain.Result, r.Result));
            }

            // Closed inputs with ForceGeneralizedWinding = true have ExactWinding = [false, false]:
            // patch_winding must be skipped, and the closed result must match ExactWinding = [true, true].
            DMesh3 ca = ClosedBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
            DMesh3 cb = ClosedBox(new Vector3d(1, 0.5, 0.25), new Vector3d(3, 2.5, 2.25), 2);
            ExactMeshBoolean exactClosed = NewBinary(ca, cb, Ops.Union);
            Assert.True(exactClosed.Compute(), exactClosed.Error);
            AssertValidClosedResult(exactClosed, "closed union");
            Assert.True(exactClosed.PatchWindingEvaluated > 0);

            ExactMeshBoolean forcedOpen = NewBinary(ca, cb, Ops.Union);
            forcedOpen.ForceGeneralizedWinding = true;
            Assert.True(forcedOpen.Compute(), forcedOpen.Error);
            AssertValidClosedResult(forcedOpen, "forced generalized union");
            Assert.Equal(0L, forcedOpen.PatchWindingEvaluated);
            Assert.Equal("", Invariance.Difference(exactClosed.Result, forcedOpen.Result));

            // Closed inputs via cell-graph branch: hasClosedMesh is true, UsedCellGraph runs, counter records anchor rays.
            ExactMeshBoolean cg = NewBinary(ca, cb, Ops.Union);
            cg.CellGraphMinPatches = 1;
            Assert.True(cg.Compute(), cg.Error);
            AssertValidClosedResult(cg, "closed union cell-graph");
            Assert.True(cg.UsedCellGraph);
            Assert.True(cg.CellGraphAnchorRays > 0);
            Assert.Equal(cg.CellGraphAnchorRays, cg.PatchWindingEvaluated);
            Assert.Equal("", Invariance.Difference(exactClosed.Result, cg.Result));

            // Fast-winding-only open path (AntipodalMaxBoundarySegments = 0) + RecordCertificate = true: still skips patch_winding.
            ExactMeshBoolean fwnOnly = NewBinary(a, b, Ops.Union);
            fwnOnly.AntipodalMaxBoundarySegments = 0;
            fwnOnly.RecordCertificate = true;
            Assert.True(fwnOnly.Compute(), fwnOnly.Error);
            AssertValidOpenResult(fwnOnly, "open-only FWN + certificate");
            Assert.Equal(0L, fwnOnly.PatchWindingEvaluated);
            Assert.NotNull(fwnOnly.CertificateFront);
        }

        // Mixed closed + open inputs in both operand orders, plus an n-ary (open, open, closed) case:
        // patch_winding MUST still run (PatchWindingEvaluated == Patches > 0) and produce the exact cut/intersection.
        // Kills mutants that invert hasClosedMesh, check only ExactWinding[0], or check openMeshes.Count == 0.
        [Fact]
        public void MixedClosedAndOpen_RunsPatchWinding_AllOrdersAndNary()
        {
            DMesh3 closedA = ClosedBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
            DMesh3 openB = OpenBox(new Vector3d(0.75, 0.5, 0.25), new Vector3d(2.75, 2.5, 2.25), 2, openTop: true);

            // Order 1: Closed A + Open B (ExactWinding = [true, false])
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                ExactMeshBoolean r = NewBinary(closedA, openB, op);
                Assert.True(r.Compute(), $"closed+open {op}: {r.Error}");
                AssertValidOpenResult(r, $"closed+open {op}");
                Assert.True(r.Patches > 0);
                Assert.Equal(r.Patches, r.PatchWindingEvaluated);

                // Compare against ForceGeneralizedWinding = true (where closedA is classified by Antipodal open path instead)
                ExactMeshBoolean gwn = NewBinary(closedA, openB, op);
                gwn.ForceGeneralizedWinding = true;
                Assert.True(gwn.Compute(), gwn.Error);
                Assert.Equal(0L, gwn.PatchWindingEvaluated);
                Assert.Equal("", Invariance.Difference(gwn.Result, r.Result));
            }

            // Order 2: Open A + Closed B (ExactWinding = [false, true]) — specifically kills checking only ExactWinding[0]
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                ExactMeshBoolean r = NewBinary(openB, closedA, op);
                Assert.True(r.Compute(), $"open+closed {op}: {r.Error}");
                AssertValidOpenResult(r, $"open+closed {op}");
                Assert.True(r.Patches > 0);
                Assert.Equal(r.Patches, r.PatchWindingEvaluated);

                ExactMeshBoolean gwn = NewBinary(openB, closedA, op);
                gwn.ForceGeneralizedWinding = true;
                Assert.True(gwn.Compute(), gwn.Error);
                Assert.Equal(0L, gwn.PatchWindingEvaluated);
                Assert.Equal("", Invariance.Difference(gwn.Result, r.Result));
            }

            // Order 3: N-ary (Open, Open, Closed) — ExactWinding = [false, false, true]
            DMesh3 open1 = OpenBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2, openTop: true);
            DMesh3 open2 = OpenBox(new Vector3d(0.5, 0.5, 0), new Vector3d(2.5, 2.5, 2), 2, openTop: false);
            DMesh3 closed3 = ClosedBox(new Vector3d(0.75, 0.75, 0.25), new Vector3d(1.75, 1.75, 1.75), 2);
            var nary = new ExactMeshBoolean(new List<DMesh3> { new DMesh3(open1), new DMesh3(open2), new DMesh3(closed3) }, Ops.Intersection) {
                AllowOpenMeshes = true
            };
            Assert.True(nary.Compute(), nary.Error);
            AssertValidOpenResult(nary, "n-ary open+open+closed intersection");
            Assert.True(nary.Patches > 0);
            Assert.Equal(nary.Patches, nary.PatchWindingEvaluated);

            var naryGwn = new ExactMeshBoolean(new List<DMesh3> { new DMesh3(open1), new DMesh3(open2), new DMesh3(closed3) }, Ops.Intersection) {
                AllowOpenMeshes = true,
                ForceGeneralizedWinding = true
            };
            Assert.True(naryGwn.Compute(), naryGwn.Error);
            Assert.Equal(0L, naryGwn.PatchWindingEvaluated);
            Assert.Equal("", Invariance.Difference(naryGwn.Result, nary.Result));
        }

        // Serial = parallel, repeated Compute() reuse across closed/open switches, and Similarity.All() (2^k bit-identical).
        [Fact]
        public void OpenOnly_Determinism_Reuse_AndSimilarityInvariance()
        {
            DMesh3 openA = OpenBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2, openTop: true);
            DMesh3 openB = OpenBox(new Vector3d(0.75, 0.5, 0.25), new Vector3d(2.75, 2.5, 2.25), 2, openTop: false);
            DMesh3 closedB = ClosedBox(new Vector3d(0.75, 0.5, 0.25), new Vector3d(2.75, 2.5, 2.25), 2);

            // Serial = parallel bit-for-bit
            ExactMeshBoolean par = NewBinary(openA, openB, Ops.Union);
            Assert.True(par.Compute(), par.Error);
            AssertValidOpenResult(par, "parallel");
            Assert.Equal(0L, par.PatchWindingEvaluated);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                ExactMeshBoolean ser = NewBinary(openA, openB, Ops.Union);
                Assert.True(ser.Compute(), ser.Error);
                Assert.Equal(0L, ser.PatchWindingEvaluated);
                Assert.Equal("", Invariance.Difference(par.Result, ser.Result));
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Reuse same instance: mixed -> open-only -> open-only (repeated) -> mixed -> cell-graph closed -> open-only
            ExactMeshBoolean reuse = NewBinary(openA, closedB, Ops.Intersection);
            Assert.True(reuse.Compute(), reuse.Error);
            AssertValidOpenResult(reuse, "reuse initial mixed");
            Assert.True(reuse.PatchWindingEvaluated > 0);
            DMesh3 firstMixed = new DMesh3(reuse.Result);

            reuse.MeshB = new DMesh3(openB);
            reuse.Operation = Ops.Union;
            Assert.True(reuse.Compute(), reuse.Error);
            AssertValidOpenResult(reuse, "reuse open-only #1");
            Assert.Equal(0L, reuse.PatchWindingEvaluated);
            Assert.Equal("", Invariance.Difference(par.Result, reuse.Result));

            // Second open-only Compute() on same instance
            Assert.True(reuse.Compute(), reuse.Error);
            Assert.Equal(0L, reuse.PatchWindingEvaluated);
            Assert.Equal("", Invariance.Difference(par.Result, reuse.Result));

            // Switch back to mixed on same instance
            reuse.MeshB = new DMesh3(closedB);
            reuse.Operation = Ops.Intersection;
            Assert.True(reuse.Compute(), reuse.Error);
            AssertValidOpenResult(reuse, "reuse switched back to mixed");
            Assert.True(reuse.PatchWindingEvaluated > 0);
            Assert.Equal("", Invariance.Difference(firstMixed, reuse.Result));

            // Switch to closed CellGraph, then back to open-only: UsedCellGraph and PatchWindingEvaluated both reset
            DMesh3 closedA = ClosedBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
            reuse.MeshA = new DMesh3(closedA);
            reuse.MeshB = new DMesh3(closedB);
            reuse.Operation = Ops.Union;
            reuse.CellGraphMinPatches = 1;
            Assert.True(reuse.Compute(), reuse.Error);
            AssertValidClosedResult(reuse, "reuse closed cell-graph");
            Assert.True(reuse.UsedCellGraph);
            Assert.Equal(reuse.CellGraphAnchorRays, reuse.PatchWindingEvaluated);

            reuse.MeshA = new DMesh3(openA);
            reuse.MeshB = new DMesh3(openB);
            Assert.True(reuse.Compute(), reuse.Error);
            AssertValidOpenResult(reuse, "reuse cell-graph to open-only");
            Assert.False(reuse.UsedCellGraph);
            Assert.Equal(0L, reuse.PatchWindingEvaluated);
            Assert.Equal("", Invariance.Difference(par.Result, reuse.Result));

            // Similarity.All(): 2^k scales bit-identical, all transforms valid
            int exactFrames = 0;
            foreach (Similarity sim in Similarity.All()) {
                ExactMeshBoolean t = NewBinary(Invariance.Transformed(openA, sim), Invariance.Transformed(openB, sim), Ops.Union);
                Assert.True(t.Compute(), $"{sim.Name}: {t.Error}");
                AssertValidOpenResult(t, sim.Name);
                Assert.Equal(0L, t.PatchWindingEvaluated);
                if (sim.IsExact) {
                    exactFrames++;
                    Assert.Equal("", Invariance.Difference(par.Result, Invariance.MappedBack(t.Result, sim)));
                }
            }
            Assert.True(exactFrames >= 3);
        }

        // Pre-cancelled and in-flight cancellation during per-patch patch_winding: PatchWindingEvaluated must stay 0
        // when cancelled (kills removing `if (Cancellation.IsCancellationRequested == false)` before
        // `PatchWindingEvaluated = firsts.Count`), and reusing the instance with CancellationToken.None recovers cleanly.
        [Fact]
        public void Cancellation_PreAndInFlight_LeavesPatchWindingEvaluatedZero_AndReuseRecovers()
        {
            DMesh3 sa = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 sb = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sb, new Vector3d(0.7, 0.2, 0.1));

            // 1. Pre-cancelled token
            using (var preCts = new CancellationTokenSource()) {
                preCts.Cancel();
                var pre = new ExactMeshBoolean(new DMesh3(sa), new DMesh3(sb), Ops.Union) {
                    CellGraphMinMeshes = int.MaxValue,
                    Cancellation = preCts.Token
                };
                Assert.False(pre.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, pre.Status);
                Assert.Null(pre.Result);
                Assert.Equal(0L, pre.PatchWindingEvaluated);

                // Reuse after pre-cancellation succeeds
                pre.Cancellation = CancellationToken.None;
                Assert.True(pre.Compute(), pre.Error);
                AssertValidClosedResult(pre, "reuse after pre-cancel");
                Assert.True(pre.Patches > 0);
                Assert.Equal(pre.Patches, pre.PatchWindingEvaluated);
            }

            // 2. In-flight cancellation right after Patches is published (entering the per-patch patch_winding loop).
            // Run serially with CellGraph disabled on a 6x6 grid of closed boxes + slab (>150 patches) so per-patch
            // ray casting takes tens of milliseconds after Patches > 0 is published, ensuring cancellation lands
            // inside the loop (before classification completes) and leaves PatchWindingEvaluated == 0.
            DMesh3 gridA = new DMesh3();
            for (int ix = 0; ix < 6; ++ix)
                for (int iy = 0; iy < 6; ++iy)
                    MeshEditor.Append(gridA, ClosedBox(
                        new Vector3d(ix * 2.0, iy * 2.0, 0),
                        new Vector3d(ix * 2.0 + 1.2, iy * 2.0 + 1.2, 1.2), 2));
            DMesh3 slabB = ClosedBox(new Vector3d(-0.5, -0.5, 0.4), new Vector3d(12.0, 12.0, 0.8), 2);

            bool hitInFlightInWinding = false;
            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                for (int attempt = 0; attempt < 8 && hitInFlightInWinding == false; ++attempt) {
                    using (var cts = new CancellationTokenSource()) {
                        var op = new ExactMeshBoolean(new DMesh3(gridA), new DMesh3(slabB), Ops.Union) {
                            CellGraphMinMeshes = int.MaxValue,
                            Cancellation = cts.Token
                        };
                        bool done = false;
                        var watcher = new Thread(() => {
                            var spin = new SpinWait();
                            while (Volatile.Read(ref done) == false) {
                                if (op.Patches > 0) {
                                    cts.Cancel();
                                    return;
                                }
                                spin.SpinOnce();
                            }
                        });
                        watcher.Start();
                        bool ok;
                        try {
                            ok = op.Compute();
                        } finally {
                            Volatile.Write(ref done, true);
                            watcher.Join();
                        }
                        if (op.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                            Assert.False(ok);
                            Assert.Null(op.Result);
                            if (op.PhaseMilliseconds.ContainsKey("classification.decisions_us") == false) {
                                Assert.Equal(0L, op.PatchWindingEvaluated);
                                if (op.Patches > 0)
                                    hitInFlightInWinding = true;
                            }

                            // Reuse the cancelled instance cleanly
                            op.Cancellation = CancellationToken.None;
                            Assert.True(op.Compute(), op.Error);
                            AssertValidClosedResult(op, "reuse after in-flight cancel");
                            Assert.True(op.Patches > 0);
                            Assert.Equal(op.Patches, op.PatchWindingEvaluated);
                        } else {
                            Assert.True(ok, op.Error);
                            AssertValidClosedResult(op, "completed before cancel");
                            Assert.Equal(op.Patches, op.PatchWindingEvaluated);
                        }
                    }
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.True(hitInFlightInWinding, "expected in-flight cancellation inside classification.winding in at least one attempt");
        }
    }
}
