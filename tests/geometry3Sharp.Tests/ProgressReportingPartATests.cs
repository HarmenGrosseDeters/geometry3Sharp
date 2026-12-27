using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ProgressReportingPartATests
    {
        /// <summary>
        /// Deliberately unsynchronized receiver that detects concurrent invocations,
        /// verifying that parallel operations serialize all Report() calls safely.
        /// </summary>
        sealed class NonThreadSafeRecordingProgress : IProgress<OperationProgress>
        {
            public readonly List<OperationProgress> Reports = new List<OperationProgress>();
            int activeCalls;
            public int MaxConcurrentCalls;
            readonly Action<OperationProgress, int> onReport;

            public NonThreadSafeRecordingProgress(Action<OperationProgress, int> onReport = null)
            {
                this.onReport = onReport;
            }

            public void Report(OperationProgress value)
            {
                int now = Interlocked.Increment(ref activeCalls);
                int prevMax;
                do {
                    prevMax = Volatile.Read(ref MaxConcurrentCalls);
                    if (now <= prevMax) break;
                } while (Interlocked.CompareExchange(ref MaxConcurrentCalls, now, prevMax) != prevMax);

                try {
                    Reports.Add(value);
                    onReport?.Invoke(value, Reports.Count);
                } finally {
                    Interlocked.Decrement(ref activeCalls);
                }
            }
        }

        static DMesh3 MakeSphere(int edgeVertices = 8, double radius = 1.0)
        {
            return new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        }

        static DMesh3 MakeBox(double x = 1.0, double y = 1.0, double z = 1.0, int edgeVertices = 3)
        {
            return new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(x * 0.5, y * 0.5, z * 0.5)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeLShape()
        {
            // Clean closed non-convex L-shaped solid built via exact boolean union of two overlapping boxes.
            DMesh3 a = MakeBox(2.0, 0.8, 0.8, 2);
            DMesh3 b = MakeBox(0.8, 2.0, 0.8, 2);
            MeshTransforms.Translate(b, new Vector3d(-0.6, 0.6, 0.0));
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(op.Compute(), "L-shape setup boolean failed: " + op.Error);
            return op.Result;
        }

        static void AssertStageProgressInvariants(
            NonThreadSafeRecordingProgress recorder,
            int maxReportsPerStage = 101,
            bool requireAtLeastOne = true)
        {
            Assert.True(recorder.MaxConcurrentCalls <= 1,
                $"Progress.Report was invoked concurrently ({recorder.MaxConcurrentCalls} simultaneous calls)");
            if (requireAtLeastOne)
                Assert.NotEmpty(recorder.Reports);

            var countPerStage = new Dictionary<string, int>(StringComparer.Ordinal);
            var lastFracPerStage = new Dictionary<string, double>(StringComparer.Ordinal);
            var lastIndetCompleted = new Dictionary<string, int>(StringComparer.Ordinal);
            var stageMode = new Dictionary<string, bool>(StringComparer.Ordinal); // true = indeterminate

            foreach (OperationProgress p in recorder.Reports) {
                Assert.False(string.IsNullOrEmpty(p.Stage), "Every progress snapshot must name its stage");
                string st = p.Stage;

                countPerStage.TryGetValue(st, out int cnt);
                countPerStage[st] = cnt + 1;

                if (stageMode.TryGetValue(st, out bool wasIndet)) {
                    Assert.Equal(wasIndet, p.IsIndeterminate);
                } else {
                    stageMode[st] = p.IsIndeterminate;
                }

                if (p.IsIndeterminate) {
                    Assert.True(double.IsNaN(p.Fraction));
                    if (lastIndetCompleted.TryGetValue(st, out int prevDone))
                        Assert.True(p.CompletedUnits >= prevDone, $"Stage '{st}' CompletedUnits fell from {prevDone} to {p.CompletedUnits}");
                    lastIndetCompleted[st] = p.CompletedUnits;
                } else {
                    Assert.InRange(p.Fraction, 0.0, 1.0);
                    if (lastFracPerStage.TryGetValue(st, out double prevFrac))
                        Assert.True(p.Fraction >= prevFrac, $"Stage '{st}' Fraction fell from {prevFrac} to {p.Fraction}");
                    lastFracPerStage[st] = p.Fraction;
                }
            }

            foreach (var kv in countPerStage) {
                Assert.True(kv.Value <= maxReportsPerStage,
                    $"Stage '{kv.Key}' emitted {kv.Value} reports, exceeding cap {maxReportsPerStage}");
            }
        }

        static void AssertBitIdentical(DMesh3 expected, DMesh3 actual, string label)
        {
            string diff = Invariance.Difference(expected, actual);
            Assert.True(diff == "", label + " differed: " + diff);
        }

        static void AssertBitIdentical(DPolyMesh expected, DPolyMesh actual, string label)
        {
            Assert.NotNull(expected);
            Assert.NotNull(actual);
            Assert.Equal(expected.VertexCount, actual.VertexCount);
            Assert.Equal(expected.FaceCount, actual.FaceCount);
            for (int v = 0; v < expected.VertexCount; ++v) {
                Vector3d a = expected.GetVertex(v);
                Vector3d b = actual.GetVertex(v);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
            }
            for (int f = 0; f < expected.FaceCount; ++f) {
                Assert.Equal(expected.GetFace(f), actual.GetFace(f));
            }
        }

        // ---- Zero-allocation tests when no progress receiver is set ----

        [Fact]
        public void NoReceiver_ZeroAllocation_StageReporterAndProgressCancel()
        {
            // Warm up JIT
            Assert.Null(StageProgressReporter.Create(null));
            var pc = new ProgressCancel(() => false);
            pc.Report(0.5, "warm");
            pc.ReportUnits(1, 2, "warm");
            pc.Report(OperationProgress.Indeterminate("warm"));

            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 2000; ++i) {
                StageProgressReporter r = StageProgressReporter.Create(null);
                if (r != null) throw new InvalidOperationException();
                pc.Report(0.5, "stage");
                pc.ReportUnits(i, 2000, "stage");
                pc.Report(OperationProgress.Indeterminate("stage"));
            }
            long after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0, after - before);
        }

        [Fact]
        public void NoReceiver_RemesherAndReducer_AllocateZeroProgressOverhead()
        {
            DMesh3 src = MakeSphere(8);
            // Warm up both paths so static/JIT one-time allocations do not skew the comparison.
            for (int w = 0; w < 2; ++w) {
                DMesh3 m = new DMesh3(src);
                var r = new Remesher(m) { EnableParallelSmooth = false, EnableParallelProjection = false, MinTriangleQuality = 0 };
                r.SetTargetEdgeLength(0.25);
                r.BasicRemeshPass();

                DMesh3 m2 = new DMesh3(src);
                var r2 = new Remesher(m2) { EnableParallelSmooth = false, EnableParallelProjection = false, MinTriangleQuality = 0, Progress = new ProgressCancel(NeverCancelSource.Instance, null) };
                r2.SetTargetEdgeLength(0.25);
                r2.BasicRemeshPass();
            }

            DMesh3 mNull = new DMesh3(src);
            var remNull = new Remesher(mNull) { EnableParallelSmooth = false, EnableParallelProjection = false, MinTriangleQuality = 0 };
            remNull.SetTargetEdgeLength(0.25);
            long b0 = GC.GetAllocatedBytesForCurrentThread();
            remNull.BasicRemeshPass();
            long allocNull = GC.GetAllocatedBytesForCurrentThread() - b0;

            DMesh3 mPcNoProg = new DMesh3(src);
            var pcNoProg = new ProgressCancel(NeverCancelSource.Instance, null);
            var remPc = new Remesher(mPcNoProg) { EnableParallelSmooth = false, EnableParallelProjection = false, MinTriangleQuality = 0, Progress = pcNoProg };
            remPc.SetTargetEdgeLength(0.25);
            long b1 = GC.GetAllocatedBytesForCurrentThread();
            remPc.BasicRemeshPass();
            long allocPcNoProg = GC.GetAllocatedBytesForCurrentThread() - b1;

            Assert.Equal(allocNull, allocPcNoProg);
            AssertBitIdentical(mNull, mPcNoProg, "Remesher ProgressCancel(null)");

            // Reducer: Progress == null vs ProgressCancel with Progress == null
            for (int w = 0; w < 2; ++w) {
                DMesh3 m = new DMesh3(src);
                new Reducer(m).ReduceToTriangleCount(120);
                DMesh3 m2 = new DMesh3(src);
                new Reducer(m2) { Progress = new ProgressCancel(NeverCancelSource.Instance, null) }.ReduceToTriangleCount(120);
            }
            DMesh3 rNullMesh = new DMesh3(src);
            var redNull = new Reducer(rNullMesh);
            long rb0 = GC.GetAllocatedBytesForCurrentThread();
            redNull.ReduceToTriangleCount(120);
            long rAllocNull = GC.GetAllocatedBytesForCurrentThread() - rb0;

            DMesh3 rPcMesh = new DMesh3(src);
            var redPc = new Reducer(rPcMesh) { Progress = new ProgressCancel(NeverCancelSource.Instance, null) };
            long rb1 = GC.GetAllocatedBytesForCurrentThread();
            redPc.ReduceToTriangleCount(120);
            long rAllocPc = GC.GetAllocatedBytesForCurrentThread() - rb1;

            Assert.Equal(rAllocNull, rAllocPc);
            AssertBitIdentical(rNullMesh, rPcMesh, "Reducer ProgressCancel(null)");
        }

        // ---- Parallel stress on StageProgressReporter ----

        [Fact]
        public void StageProgressReporter_ParallelStress_IsMonotonicThrottledAndThreadSafe()
        {
            var rec = new NonThreadSafeRecordingProgress();
            StageProgressReporter rep = StageProgressReporter.Create(rec);
            Assert.NotNull(rep);

            const int total = 20000;
            rep.BeginStage("stress", total);
            int counter = 0;
            gParallel.ForRange(total, _ => {
                rep.ReportParallelStep("stress", ref counter, total);
            });
            rep.CompleteStage("stress", total);

            AssertStageProgressInvariants(rec, maxReportsPerStage: 101);
            Assert.Equal(0.0, rec.Reports[0].Fraction);
            Assert.Equal(1.0, rec.Reports[rec.Reports.Count - 1].Fraction);
        }

        // ---- 1. Remesher & RemesherPro ----

        [Fact]
        public void Remesher_ReportsStagesBitIdenticalParallelSafeAndThrottled()
        {
            DMesh3 src = MakeSphere(16); // ~3,072 triangles
            var projTarget = MeshProjectionTarget.Auto(new DMesh3(src));

            DMesh3 mWithout = new DMesh3(src);
            var rWithout = new Remesher(mWithout) {
                EnableParallelSmooth = true,
                EnableParallelProjection = true,
                SmoothSpeedT = 0.2,
                MinTriangleQuality = 0
            };
            rWithout.SetProjectionTarget(projTarget);
            rWithout.SetTargetEdgeLength(0.15);
            rWithout.BasicRemeshPass();

            var rec = new NonThreadSafeRecordingProgress();
            DMesh3 mWith = new DMesh3(src);
            var rWith = new Remesher(mWith) {
                EnableParallelSmooth = true,
                EnableParallelProjection = true,
                SmoothSpeedT = 0.2,
                MinTriangleQuality = 0,
                Progress = ProgressCancel.FromProgress(rec)
            };
            rWith.SetProjectionTarget(projTarget);
            rWith.SetTargetEdgeLength(0.15);
            rWith.BasicRemeshPass();

            AssertBitIdentical(mWithout, mWith, "Remesher with vs without progress");
            AssertStageProgressInvariants(rec);
            Assert.Contains(rec.Reports, p => p.Stage == "edges:split");
            Assert.Contains(rec.Reports, p => p.Stage == "edges:collapse");
            Assert.Contains(rec.Reports, p => p.Stage == "edges:flip");
            Assert.Contains(rec.Reports, p => p.Stage == "smooth");
            Assert.Contains(rec.Reports, p => p.Stage == "project");
        }

        [Fact]
        public void Remesher_CombinedSweep_And_RemesherPro_AreMonotonicAndBitIdentical()
        {
            DMesh3 src = MakeSphere(10);

            DMesh3 mA = new DMesh3(src), mB = new DMesh3(src);
            var rA = new Remesher(mA) { SeparateSweeps = false, MinTriangleQuality = 0 };
            rA.SetTargetEdgeLength(0.2);
            rA.BasicRemeshPass();

            var rec = new NonThreadSafeRecordingProgress();
            var rB = new Remesher(mB) { SeparateSweeps = false, MinTriangleQuality = 0, Progress = ProgressCancel.FromProgress(rec) };
            rB.SetTargetEdgeLength(0.2);
            rB.BasicRemeshPass();

            AssertBitIdentical(mA, mB, "Remesher combined sweep");
            AssertStageProgressInvariants(rec);
            Assert.Contains(rec.Reports, p => p.Stage == "edges");

            // RemesherPro
            DMesh3 pA = new DMesh3(src), pB = new DMesh3(src);
            var proA = new RemesherPro(pA) { MinTriangleQuality = 0 };
            proA.SetTargetEdgeLength(0.2);
            proA.RemeshIteration();

            var recPro = new NonThreadSafeRecordingProgress();
            var proB = new RemesherPro(pB) { MinTriangleQuality = 0, Progress = ProgressCancel.FromProgress(recPro) };
            proB.SetTargetEdgeLength(0.2);
            proB.RemeshIteration();

            AssertBitIdentical(pA, pB, "RemesherPro");
            AssertStageProgressInvariants(recPro);
        }

        [Fact]
        public void Remesher_CancelFromInsideReport_EndsCleanly()
        {
            DMesh3 src = MakeSphere(12);
            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress((p, n) => {
                    if (n >= 2) cts.Cancel();
                });
                var rem = new Remesher(src) {
                    MinTriangleQuality = 0,
                    Progress = ProgressCancel.FromToken(cts.Token, rec)
                };
                rem.SetTargetEdgeLength(0.18);
                rem.BasicRemeshPass();

                Assert.True(cts.IsCancellationRequested);
                Assert.True(src.CheckValidity(true, FailMode.ReturnOnly));
                Assert.True(src.TriangleCount > 0);
                AssertStageProgressInvariants(rec);
                // Should stop before projection stage
                Assert.DoesNotContain(rec.Reports, p => p.Stage == "project");
            }
        }

        // ---- 2. Reducer ----

        [Fact]
        public void Reducer_DeterminateAndIndeterminate_BitIdenticalParallelSafeAndThrottled()
        {
            DMesh3 src = MakeSphere(16); // ~3,072 triangles
            var projTarget = MeshProjectionTarget.Auto(new DMesh3(src));

            // Determinate: ReduceToTriangleCount + AfterRefinement projection
            DMesh3 mWithout = new DMesh3(src);
            var redWithout = new Reducer(mWithout) { ProjectionMode = Reducer.TargetProjectionMode.AfterRefinement };
            redWithout.SetProjectionTarget(projTarget);
            redWithout.ReduceToTriangleCount(400);

            var rec = new NonThreadSafeRecordingProgress();
            DMesh3 mWith = new DMesh3(src);
            var redWith = new Reducer(mWith) {
                ProjectionMode = Reducer.TargetProjectionMode.AfterRefinement,
                Progress = ProgressCancel.FromProgress(rec)
            };
            redWith.SetProjectionTarget(projTarget);
            redWith.ReduceToTriangleCount(400);

            AssertBitIdentical(mWithout, mWith, "Reducer TriangleCount with vs without progress");
            AssertStageProgressInvariants(rec);
            Assert.Contains(rec.Reports, p => p.Stage == "quadrics");
            Assert.Contains(rec.Reports, p => p.Stage == "queue");
            Assert.Contains(rec.Reports, p => p.Stage == "collapse" && !p.IsIndeterminate);
            Assert.Contains(rec.Reports, p => p.Stage == "project");

            // Indeterminate: ReduceToMaxQuadricError (total collapses unknown)
            DMesh3 mErrA = new DMesh3(src), mErrB = new DMesh3(src);
            new Reducer(mErrA).ReduceToMaxQuadricError(1e-4);
            var recErr = new NonThreadSafeRecordingProgress();
            new Reducer(mErrB) { Progress = ProgressCancel.FromProgress(recErr) }.ReduceToMaxQuadricError(1e-4);

            AssertBitIdentical(mErrA, mErrB, "Reducer MaxQuadricError with vs without progress");
            AssertStageProgressInvariants(recErr);
            Assert.Contains(recErr.Reports, p => p.Stage == "collapse" && p.IsIndeterminate);
        }

        [Fact]
        public void Reducer_CancelFromInsideReport_EndsCleanly()
        {
            DMesh3 src = MakeSphere(12);
            int initialTris = src.TriangleCount;
            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress((p, _) => {
                    if (p.Stage == "collapse" && p.CompletedUnits > 0)
                        cts.Cancel();
                });
                var red = new Reducer(src) {
                    Progress = ProgressCancel.FromToken(cts.Token, rec)
                };
                red.ReduceToTriangleCount(20);

                Assert.True(cts.IsCancellationRequested);
                Assert.True(src.CheckValidity(true, FailMode.ReturnOnly));
                Assert.True(src.TriangleCount > 20 && src.TriangleCount < initialTris);
                AssertStageProgressInvariants(rec);
            }
        }

        // ---- 3. QuadRemesher ----

        [Fact]
        public void QuadRemesher_ReportsStagesBitIdenticalParallelSafeAndThrottled()
        {
            DMesh3 sphere = MakeSphere(10);

            var qWithout = new QuadRemesher(sphere) { TargetEdgeLength = 0.3, Parallel = true };
            Assert.Equal(QuadRemeshStatus.Success, qWithout.Compute());

            var rec = new NonThreadSafeRecordingProgress();
            var qWith = new QuadRemesher(sphere) { TargetEdgeLength = 0.3, Parallel = true, Progress = rec };
            Assert.Equal(QuadRemeshStatus.Success, qWith.Compute());

            AssertBitIdentical(qWithout.Result, qWith.Result, "QuadRemesher with vs without progress");
            AssertStageProgressInvariants(rec);
            Assert.Contains(rec.Reports, p => p.Stage == "cross_field");
            Assert.Contains(rec.Reports, p => p.Stage == "position_field");
            Assert.Contains(rec.Reports, p => p.Stage == "extract");
            Assert.Contains(rec.Reports, p => p.Stage == "check_result");
        }

        [Fact]
        public void QuadRemesher_CancelFromInsideReport_EndsCleanlyAndIsReusable()
        {
            DMesh3 sphere = MakeSphere(10);
            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress((p, _) => {
                    if (p.Stage == "position_field")
                        cts.Cancel();
                });
                var qr = new QuadRemesher(sphere) {
                    TargetEdgeLength = 0.3,
                    Parallel = true,
                    Progress = rec,
                    Cancellation = cts.Token
                };
                Assert.Equal(QuadRemeshStatus.Cancelled, qr.Compute());
                Assert.Null(qr.Result);
                AssertStageProgressInvariants(rec);

                // Reuse after cancellation with uncancelled token succeeds
                qr.Cancellation = CancellationToken.None;
                qr.Progress = null;
                Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
                Assert.NotNull(qr.Result);
                Assert.True(qr.Result.FaceCount > 0);
            }
        }

        // ---- 4. MeshConvexDecomposition ----

        [Fact]
        public void MeshConvexDecomposition_ReportsStagesBitIdenticalParallelSafeAndThrottled()
        {
            DMesh3 shape = MakeLShape();

            var dWithout = new MeshConvexDecomposition(shape) { ConcavityThreshold = 0.02, MaxThreads = 0 };
            Assert.True(dWithout.Compute(), dWithout.Error);

            var rec = new NonThreadSafeRecordingProgress();
            var dWith = new MeshConvexDecomposition(shape) { ConcavityThreshold = 0.02, MaxThreads = 0, Progress = rec };
            Assert.True(dWith.Compute(), dWith.Error);

            Assert.Equal(dWithout.Status, dWith.Status);
            Assert.Equal(dWithout.Pieces.Count, dWith.Pieces.Count);
            for (int i = 0; i < dWithout.Pieces.Count; ++i) {
                AssertBitIdentical(dWithout.Pieces[i].Hull, dWith.Pieces[i].Hull, $"ACD hull {i}");
                AssertBitIdentical(dWithout.Pieces[i].Part, dWith.Pieces[i].Part, $"ACD part {i}");
            }

            AssertStageProgressInvariants(rec);
            Assert.Contains(rec.Reports, p => p.Stage == "validate");
            Assert.Contains(rec.Reports, p => p.Stage == "split" && p.IsIndeterminate);
            Assert.Contains(rec.Reports, p => p.Stage == "finalize" && !p.IsIndeterminate);
        }

        [Fact]
        public void MeshConvexDecomposition_CancelFromInsideReport_EndsCleanly()
        {
            DMesh3 shape = MakeLShape();
            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress((p, _) => {
                    if (p.Stage == "split")
                        cts.Cancel();
                });
                var acd = new MeshConvexDecomposition(shape) {
                    ConcavityThreshold = 0.02,
                    MaxThreads = 0,
                    Cancellation = cts.Token,
                    Progress = rec
                };
                Assert.False(acd.Compute());
                Assert.Equal(ConvexDecompositionStatus.Cancelled, acd.Status);
                AssertStageProgressInvariants(rec);
            }
        }

        // ---- 5. ExactMeshSweptVolume ----

        [Fact]
        public void ExactMeshSweptVolume_SingleAndBatched_ReportsStagesBitIdenticalAndThrottled()
        {
            DMesh3 tool = MakeBox(0.5, 0.5, 0.5, 2);
            var waypoints = new List<Vector3d>();
            for (int i = 0; i <= 6; ++i)
                waypoints.Add(new Vector3d(i * 0.4, (i % 2) * 0.25, 0.0));

            // Non-batched path
            var sWithout = new ExactMeshSweptVolume(tool, waypoints) { BatchSegments = 16 };
            Assert.True(sWithout.Compute(), sWithout.Error);

            var recSingle = new NonThreadSafeRecordingProgress();
            var sWith = new ExactMeshSweptVolume(tool, waypoints) { BatchSegments = 16, Progress = recSingle };
            Assert.True(sWith.Compute(), sWith.Error);

            AssertBitIdentical(sWithout.Result, sWith.Result, "SweptVolume single-batch");
            AssertStageProgressInvariants(recSingle);
            Assert.Contains(recSingle.Reports, p => p.Stage == "validate");
            Assert.Contains(recSingle.Reports, p => p.Stage == "build_cycle");
            Assert.Contains(recSingle.Reports, p => p.Stage == "boolean_union");
            Assert.Contains(recSingle.Reports, p => p.Stage == "finalize");

            // Batched merge-tree path
            var bWithout = new ExactMeshSweptVolume(tool, waypoints) { BatchSegments = 2 };
            Assert.True(bWithout.Compute(), bWithout.Error);

            var recBatched = new NonThreadSafeRecordingProgress();
            var bWith = new ExactMeshSweptVolume(tool, waypoints) { BatchSegments = 2, Progress = recBatched };
            Assert.True(bWith.Compute(), bWith.Error);

            AssertBitIdentical(bWithout.Result, bWith.Result, "SweptVolume batched");
            AssertStageProgressInvariants(recBatched);
            Assert.Contains(recBatched.Reports, p => p.Stage == "sweep_chunks");
            Assert.Contains(recBatched.Reports, p => p.Stage == "merge_chunks");
            Assert.Contains(recBatched.Reports, p => p.Stage == "finalize");
        }

        [Fact]
        public void ExactMeshSweptVolume_CancelFromInsideReport_EndsCleanly()
        {
            DMesh3 tool = MakeBox(0.5, 0.5, 0.5, 2);
            var waypoints = new List<Vector3d>();
            for (int i = 0; i <= 6; ++i)
                waypoints.Add(new Vector3d(i * 0.4, (i % 2) * 0.25, 0.0));

            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress((p, _) => {
                    if (p.Stage == "sweep_chunks" && p.CompletedUnits >= 1)
                        cts.Cancel();
                });
                var op = new ExactMeshSweptVolume(tool, waypoints) {
                    BatchSegments = 2,
                    Cancellation = cts.Token,
                    Progress = rec
                };
                Assert.False(op.Compute());
                Assert.Equal(SweepStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
                AssertStageProgressInvariants(rec);
                // Cancelling inside sweep_chunks report at chunk 1 must stop before chunk 2 and merge_chunks.
                Assert.DoesNotContain(rec.Reports, p => p.Stage == "sweep_chunks" && p.CompletedUnits > 1);
                Assert.DoesNotContain(rec.Reports, p => p.Stage == "merge_chunks");
            }
        }

        // ---- 6. ExactMeshMinkowskiSum ----

        [Fact]
        public void ExactMeshMinkowskiSum_ConvexAndPatchSweepParallel_BitIdenticalAndThrottled()
        {
            // Path 1: Convex + Convex
            DMesh3 boxA = MakeBox(1.0, 1.0, 1.0, 2);
            DMesh3 boxB = MakeBox(0.4, 0.4, 0.4, 2);

            var ccWithout = new ExactMeshMinkowskiSum(boxA, boxB);
            Assert.True(ccWithout.Compute(), ccWithout.Error);

            var recCC = new NonThreadSafeRecordingProgress();
            var ccWith = new ExactMeshMinkowskiSum(boxA, boxB) { Progress = recCC };
            Assert.True(ccWith.Compute(), ccWith.Error);

            AssertBitIdentical(ccWithout.Result, ccWith.Result, "Minkowski ConvexConvex");
            AssertStageProgressInvariants(recCC);
            Assert.Contains(recCC.Reports, p => p.Stage == "validate");
            Assert.Contains(recCC.Reports, p => p.Stage == "convexity");
            Assert.Contains(recCC.Reports, p => p.Stage == "convex_hull");
            Assert.Contains(recCC.Reports, p => p.Stage == "finalize");

            // Path 2: Non-convex L-shape + Convex box via HierarchicalTree (parallel patch_hulls & union!)
            DMesh3 lshape = MakeLShape();
            var psWithout = new ExactMeshMinkowskiSum(lshape, boxB) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2
            };
            Assert.True(psWithout.Compute(), psWithout.Error);

            var recPS = new NonThreadSafeRecordingProgress();
            var psWith = new ExactMeshMinkowskiSum(lshape, boxB) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                TreeGroupSize = 2,
                Progress = recPS
            };
            Assert.True(psWith.Compute(), psWith.Error);

            AssertBitIdentical(psWithout.Result, psWith.Result, "Minkowski BoundaryPatchSweep");
            AssertStageProgressInvariants(recPS);
            Assert.Contains(recPS.Reports, p => p.Stage == "partition" && p.IsIndeterminate);
            Assert.Contains(recPS.Reports, p => p.Stage == "patch_hulls" && !p.IsIndeterminate && p.Fraction == 0.0);
            Assert.Contains(recPS.Reports, p => p.Stage == "patch_hulls" && !p.IsIndeterminate && p.Fraction == 1.0);
            Assert.Contains(recPS.Reports, p => p.Stage == "union" && !p.IsIndeterminate);
            Assert.Contains(recPS.Reports, p => p.Stage == "finalize");
        }

        [Fact]
        public void ExactMeshMinkowskiSum_CancelFromInsideReport_EndsCleanly()
        {
            DMesh3 lshape = MakeLShape();
            DMesh3 tool = MakeBox(0.3, 0.3, 0.3, 2);

            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress((p, _) => {
                    if (p.Stage == "patch_hulls")
                        cts.Cancel();
                });
                var op = new ExactMeshMinkowskiSum(lshape, tool) {
                    UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree,
                    TreeGroupSize = 2,
                    Cancellation = cts.Token,
                    Progress = rec
                };
                Assert.False(op.Compute());
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
                AssertStageProgressInvariants(rec);
            }
        }

        // ---- 7. Review regressions (Reducer single-copy parity, fast_split total, indeterminate cap, QuadRemesher Adopt) ----

        [Fact]
        public void Reducer_OpenMeshAndPreventSelfIntersections_BitIdenticalWithAndWithoutReceiver()
        {
            // Open mesh with boundary + sharp feature edges exercises boundary/feature quadrics,
            // PreventSelfIntersections + AfterRefinement projection, and cancel rollback in FullProjectionPass.
            DMesh3 src = MakeSphere(10);
            var capTris = new List<int>();
            foreach (int tid in src.TriangleIndices()) {
                if (src.GetTriCentroid(tid).z > 0.7)
                    capTris.Add(tid);
            }
            foreach (int tid in capTris)
                src.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
            Assert.False(src.IsClosed());

            var projTarget = MeshProjectionTarget.Auto(new DMesh3(src));

            DMesh3 mWithout = new DMesh3(src);
            var rWithout = new Reducer(mWithout) {
                PreserveBoundaryShape = true,
                BoundaryQuadricWeight = 100.0,
                FeatureAngle = 25.0,
                PreventSelfIntersections = true,
                ProjectionMode = Reducer.TargetProjectionMode.AfterRefinement
            };
            rWithout.SetProjectionTarget(projTarget);
            rWithout.ReduceToTriangleCount(src.TriangleCount / 2);

            var rec = new NonThreadSafeRecordingProgress();
            DMesh3 mWith = new DMesh3(src);
            var rWith = new Reducer(mWith) {
                PreserveBoundaryShape = true,
                BoundaryQuadricWeight = 100.0,
                FeatureAngle = 25.0,
                PreventSelfIntersections = true,
                ProjectionMode = Reducer.TargetProjectionMode.AfterRefinement,
                Progress = ProgressCancel.FromProgress(rec)
            };
            rWith.SetProjectionTarget(projTarget);
            rWith.ReduceToTriangleCount(src.TriangleCount / 2);

            AssertBitIdentical(mWithout, mWith, "Reducer open mesh + PreventSelfIntersections");
            AssertStageProgressInvariants(rec);
            Assert.Contains(rec.Reports, p => p.Stage == "quadrics" && p.Fraction == 1.0);
            Assert.Contains(rec.Reports, p => p.Stage == "queue" && p.Fraction == 1.0);
            Assert.Contains(rec.Reports, p => p.Stage == "project" && p.Fraction == 1.0);

            // Cancelling inside project with PreventSelfIntersections must restore the exact pre-projection mesh.
            DMesh3 mNoProj = new DMesh3(src);
            var rNoProj = new Reducer(mNoProj) {
                PreserveBoundaryShape = true,
                BoundaryQuadricWeight = 100.0,
                FeatureAngle = 25.0,
                PreventSelfIntersections = true,
                ProjectionMode = Reducer.TargetProjectionMode.NoProjection
            };
            rNoProj.SetProjectionTarget(projTarget);
            rNoProj.ReduceToTriangleCount(src.TriangleCount / 2);

            using (var cts = new CancellationTokenSource()) {
                var recCancel = new NonThreadSafeRecordingProgress((p, _) => {
                    if (p.Stage == "project" && p.CompletedUnits > 0)
                        cts.Cancel();
                });
                DMesh3 mCancel = new DMesh3(src);
                var rCancel = new Reducer(mCancel) {
                    PreserveBoundaryShape = true,
                    BoundaryQuadricWeight = 100.0,
                    FeatureAngle = 25.0,
                    PreventSelfIntersections = true,
                    ProjectionMode = Reducer.TargetProjectionMode.AfterRefinement,
                    Progress = ProgressCancel.FromToken(cts.Token, recCancel)
                };
                rCancel.SetProjectionTarget(projTarget);
                rCancel.ReduceToTriangleCount(src.TriangleCount / 2);
                Assert.True(cts.IsCancellationRequested);
                Assert.True(mCancel.CheckValidity(true, FailMode.ReturnOnly));
                AssertBitIdentical(mNoProj, mCancel, "Reducer cancel in project restores pre-projection mesh");
                AssertStageProgressInvariants(recCancel);
            }
        }

        [Fact]
        public void RemesherPro_FastSplitIteration_FirstFullPassReportsPositiveTotalAndMatchesNoReceiver()
        {
            DMesh3 src = MakeSphere(8);
            int initialMaxEdgeID = src.MaxEdgeID;

            DMesh3 mWithout = new DMesh3(src);
            var rWithout = new RemesherPro(mWithout);
            rWithout.SetTargetEdgeLength(0.08);
            int splitsWithout1 = rWithout.FastSplitIteration();
            int splitsWithout2 = rWithout.FastSplitIteration();

            var rec1 = new NonThreadSafeRecordingProgress();
            DMesh3 mWith = new DMesh3(src);
            var rWith = new RemesherPro(mWith) {
                Progress = ProgressCancel.FromProgress(rec1)
            };
            rWith.SetTargetEdgeLength(0.08);
            int splitsWith1 = rWith.FastSplitIteration();

            Assert.True(splitsWith1 > 0);
            Assert.Equal(splitsWithout1, splitsWith1);
            AssertStageProgressInvariants(rec1);
            var firstFastSplit = rec1.Reports.Find(p => p.Stage == "fast_split");
            Assert.Equal("fast_split", firstFastSplit.Stage);
            Assert.False(firstFastSplit.IsIndeterminate);
            Assert.Equal(initialMaxEdgeID, firstFastSplit.TotalUnits);
            Assert.Contains(rec1.Reports, p => p.Stage == "fast_split" && p.Fraction == 1.0);

            // Second queued pass uses edges_buffer.Count as its determinate total.
            var rec2 = new NonThreadSafeRecordingProgress();
            rWith.Progress = ProgressCancel.FromProgress(rec2);
            int splitsWith2 = rWith.FastSplitIteration();
            Assert.Equal(splitsWithout2, splitsWith2);
            AssertBitIdentical(mWithout, mWith, "RemesherPro FastSplitIteration x2");
            AssertStageProgressInvariants(rec2);
            var secondFastSplit = rec2.Reports.Find(p => p.Stage == "fast_split");
            Assert.Equal("fast_split", secondFastSplit.Stage);
            Assert.False(secondFastSplit.IsIndeterminate);
            Assert.True(secondFastSplit.TotalUnits > 0);
            Assert.Contains(rec2.Reports, p => p.Stage == "fast_split" && p.Fraction == 1.0);

            // End-to-end FastestRemesh parity with fast splits enabled.
            DMesh3 fWithout = new DMesh3(src);
            var rfWithout = new RemesherPro(fWithout);
            rfWithout.SetTargetEdgeLength(0.18);
            rfWithout.FastestRemesh(2, bDoFastSplits: true);

            var recFast = new NonThreadSafeRecordingProgress();
            DMesh3 fWith = new DMesh3(src);
            var rfWith = new RemesherPro(fWith) {
                Progress = ProgressCancel.FromProgress(recFast)
            };
            rfWith.SetTargetEdgeLength(0.18);
            rfWith.FastestRemesh(2, bDoFastSplits: true);

            AssertBitIdentical(fWithout, fWith, "RemesherPro FastestRemesh with fast splits");
            Assert.Contains(recFast.Reports, p => p.Stage == "fast_split" && !p.IsIndeterminate && p.TotalUnits == initialMaxEdgeID);
        }

        [Fact]
        public void StageProgressReporter_IndeterminateStage_CapsReportsAtMaxBuckets()
        {
            var rec = new NonThreadSafeRecordingProgress();
            StageProgressReporter rep = StageProgressReporter.Create(rec);
            rep.BeginStage("indet", 0);
            // Geometric stride reaches 100 reports at ~8.4M calls; 12M exceeds 100 if the cap is removed.
            for (int i = 1; i <= 12000000; ++i)
                rep.ReportIndeterminate("indet", i);
            AssertStageProgressInvariants(rec, maxReportsPerStage: 100);
            Assert.Equal(100, rec.Reports.Count);
        }

        [Fact]
        public void QuadRemesher_RetryAdopt_PreservesCallerProgressAndCancellation()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("tee");
            new Reducer(m).ReduceToTriangleCount(200);
            double edge = 0.15 * m.GetBounds().DiagonalLength;

            using (var cts = new CancellationTokenSource()) {
                var rec = new NonThreadSafeRecordingProgress();
                var qr = new QuadRemesher(m) {
                    ResultCheck = QuadResultCheckMode.Off,
                    TargetEdgeLength = edge,
                    RemeshRetry = true,
                    Parallel = true,
                    Progress = rec,
                    Cancellation = cts.Token
                };
                Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
                Assert.True(qr.RemeshedRun, "Expected fixture to trigger RemeshRetry and Adopt()");
                Assert.Same(rec, qr.Progress);
                Assert.Equal(cts.Token, qr.Cancellation);
                AssertStageProgressInvariants(rec);
            }
        }
    }
}
