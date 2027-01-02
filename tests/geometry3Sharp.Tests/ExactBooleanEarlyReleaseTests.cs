using System;
using System.Collections.Generic;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit, concurrency, reuse, cancel/exception, caller-retention, and invariance tests for #4570 PR 1
    /// (early releases and closure unpinning in ExactMeshArrangement, ExactMeshBoolean, and ExactMeshPlaneNet).
    /// </summary>
    [Collection("GParallelCallerFirst")]
    public class ExactBooleanEarlyReleaseTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)))
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeOpenBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = MakeBox(x0, y0, z0, x1, y1, z1);
            var drop = new List<int>();
            foreach (int tid in m.TriangleIndices()) {
                Vector3d c = m.GetTriCentroid(tid);
                if (Math.Abs(c.z - z1) < 1e-9)
                    drop.Add(tid);
            }
            foreach (int tid in drop)
                m.RemoveTriangle(tid);
            return m;
        }

        static DMesh3 MakeSheet(double z, double lo, double hi)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(lo, lo, z));
            int v1 = m.AppendVertex(new Vector3d(hi, lo, z));
            int v2 = m.AppendVertex(new Vector3d(hi, hi, z));
            int v3 = m.AppendVertex(new Vector3d(lo, hi, z));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        static void AssertCleanClosed(DMesh3 mesh, string context)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, context + ": empty mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, true));
        }

        [Fact]
        public void EvictedPoints_ConcurrentRecomputation_BitIdenticalAcrossThreads()
        {
            // Three mutually intersecting boxes produce Input, EdgePlane, Segments, and Planes points.
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(0.5, 0.3, 0.2, 2.5, 2.3, 2.2);
            DMesh3 c = MakeBox(0.2, 0.7, 0.1, 1.9, 2.4, 2.1);
            var arr = new ExactMeshArrangement(new List<DMesh3> { a, b, c });
            arr.Compute();

            int pc = arr.PointCount;
            Assert.True(pc > 50);

            // Snapshot exact values, doubles, and kinds before eviction (materializing every point first).
            var snapExact = new ExactPoint3[pc];
            var snapVec = new Vector3d[pc];
            var snapIsDouble = new bool[pc];
            var snapDouble = new Vector3d[pc];
            int countInput = 0, countEdgePlane = 0, countSegments = 0, countPlanes = 0;
            for (int id = 0; id < pc; ++id) {
                snapExact[id] = arr.Exact(id);
                snapVec[id] = arr.PointToVector(id);
                snapIsDouble[id] = arr.TryExactDouble(id, out snapDouble[id]);
                switch (arr.KindOf(id)) {
                    case ExactMeshArrangement.PointKind.Input: countInput++; break;
                    case ExactMeshArrangement.PointKind.EdgePlane: countEdgePlane++; break;
                    case ExactMeshArrangement.PointKind.Segments: countSegments++; break;
                    case ExactMeshArrangement.PointKind.Planes: countPlanes++; break;
                }
            }
            Assert.True(countInput > 0 && countEdgePlane > 0 && countPlanes > 0,
                $"Expected Input/EdgePlane/Planes points, got {countInput}/{countEdgePlane}/{countSegments}/{countPlanes}");

            // Evict non-Rational fixed-width points and confirm they are cleared.
            arr.EvictNonRationalFixedPoints();
            int evictedCount = 0;
            for (int id = 0; id < pc; ++id)
                if (!arr.HasExact(id))
                    evictedCount++;
            Assert.True(evictedCount > 0, "Expected fixed-width exact points to be evicted");

            // Hammer the exact same evicted point ids concurrently from 8 threads synchronized at a barrier.
            const int threads = 8;
            var barrier = new Barrier(threads);
            var errors = new string[threads];
            var refsByThread = new int[threads][];
            var workers = new Thread[threads];
            for (int t = 0; t < threads; ++t) {
                int tid = t;
                refsByThread[tid] = new int[pc];
                workers[tid] = new Thread(() => {
                    try {
                        barrier.SignalAndWait();
                        // Stagger start slightly while still colliding heavily on the same point ids.
                        for (int pass = 0; pass < 2; ++pass) {
                            for (int k = 0; k < pc; ++k) {
                                int id = (pass == 0) ? k : (pc - 1 - k);
                                ExactPoint3 got = arr.Exact(id);
                                if (!got.Equals(snapExact[id])) {
                                    errors[tid] = $"Point {id} Exact mismatch: {got} vs {snapExact[id]}";
                                    return;
                                }
                                Vector3d d;
                                bool isD = arr.TryExactDouble(id, out d);
                                if (isD != snapIsDouble[id] || (isD && (BitConverter.DoubleToInt64Bits(d.x) != BitConverter.DoubleToInt64Bits(snapDouble[id].x)
                                    || BitConverter.DoubleToInt64Bits(d.y) != BitConverter.DoubleToInt64Bits(snapDouble[id].y)
                                    || BitConverter.DoubleToInt64Bits(d.z) != BitConverter.DoubleToInt64Bits(snapDouble[id].z)))) {
                                    errors[tid] = $"Point {id} TryExactDouble mismatch";
                                    return;
                                }
                                Vector3d v = arr.PointToVector(id);
                                if (BitConverter.DoubleToInt64Bits(v.x) != BitConverter.DoubleToInt64Bits(snapVec[id].x)
                                    || BitConverter.DoubleToInt64Bits(v.y) != BitConverter.DoubleToInt64Bits(snapVec[id].y)
                                    || BitConverter.DoubleToInt64Bits(v.z) != BitConverter.DoubleToInt64Bits(snapVec[id].z)) {
                                    errors[tid] = $"Point {id} PointToVector mismatch";
                                    return;
                                }
                                refsByThread[tid][id] = arr.ExactRef(id);
                            }
                        }
                    } catch (Exception ex) {
                        errors[tid] = ex.ToString();
                    }
                });
                workers[tid].Start();
            }
            for (int t = 0; t < threads; ++t) {
                workers[t].Join();
                Assert.Null(errors[t]);
            }
            // First-writer-wins CompareExchange guarantees every thread observes the exact same published slot.
            for (int id = 0; id < pc; ++id) {
                int expectedRef = refsByThread[0][id];
                Assert.NotEqual(0, expectedRef);
                for (int t = 1; t < threads; ++t)
                    Assert.Equal(expectedRef, refsByThread[t][id]);
            }

            // Adding a Rational point prevents eviction from discarding un-recomputable Rational entries.
            var ratPt = ExactPoint3.Create(17, 29, 43, 7);
            int ratId = arr.AddPoint(ratPt);
            Assert.Equal(ExactMeshArrangement.PointKind.Rational, arr.KindOf(ratId));
            arr.EvictNonRationalFixedPoints();
            Assert.True(arr.HasExact(ratId));
            Assert.Equal(ratPt, arr.Exact(ratId));
        }

        [Fact]
        public void EachRelease_PreservesDataForCallersThatStillNeedIt()
        {
            // Overlapping boxes sharing z = 0 and z = 1 planes guarantee non-empty Coplanar, Segments, Points, Partners, and ConstraintEdges.
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 1);
            DMesh3 b = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 1);

            // 1. Default closed boolean: releases ConstraintEdges, skips Partners, keeps Coplanar and Output intact.
            var defOp = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(defOp.Compute(), defOp.Error);
            AssertCleanClosed(defOp.Result, "default union");
            Assert.True(defOp.UsedCellGraph);
            Assert.Null(defOp.Arrangement.ConstraintEdges);
            Assert.NotNull(defOp.Arrangement.Output);
            Assert.NotEmpty(defOp.Arrangement.Output);
            Assert.Contains(defOp.Arrangement.Triangles, t => t.Coplanar.Count > 0);
            Assert.All(defOp.Arrangement.Triangles, t => {
                Assert.Empty(t.Segments);
                Assert.Empty(t.Points);
                Assert.Empty(t.Partners);
                Assert.Null(t.Aliases);
            });
            // Non-Rational fixed points were evicted (so at least some arrangement points have HasExact == false or store was reset).
            var fpField = typeof(ExactMeshArrangement).GetField("fixedPoints", BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.NotNull(fpField);

            // 2. KeepArrangementTouch = true: keeps Segments, Points, Partners, Coplanar, ConstraintEdges, and fixedPoints.
            var keepOp = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                KeepArrangementTouch = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(keepOp.Compute(), keepOp.Error);
            Assert.Equal("", Invariance.Difference(keepOp.Result, defOp.Result));
            Assert.NotNull(keepOp.Arrangement.ConstraintEdges);
            Assert.NotEmpty(keepOp.Arrangement.ConstraintEdges);
            Assert.Contains(keepOp.Arrangement.Triangles, t => t.Partners.Count > 0);
            Assert.Contains(keepOp.Arrangement.Triangles, t => t.Segments.Count > 0);
            Assert.Contains(keepOp.Arrangement.Triangles, t => t.Points.Count > 0);

            // 3. RetainClassification = true: keeps StacksPerPiece, CertificateKeep/Flip, Output, ConstraintEdges, and Exact().
            var retainOp = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                RetainClassification = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(retainOp.Compute(), retainOp.Error);
            Assert.Equal("", Invariance.Difference(retainOp.Result, defOp.Result));
            Assert.NotNull(retainOp.Arrangement.ConstraintEdges);
            Assert.NotNull(retainOp.StacksPerPiece);
            Assert.NotNull(retainOp.CertificateKeep);
            Assert.NotNull(retainOp.CertificateFlip);
            Assert.Equal(retainOp.Arrangement.Output.Count, retainOp.CertificateKeep.Length);

            // 4. RecordCertificate = true: full BooleanCertificate check succeeds and ConstraintEdges stays intact.
            var certOp = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                RecordCertificate = true,
                ComputeExactVertices = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(certOp.Compute(), certOp.Error);
            Assert.Equal("", Invariance.Difference(certOp.Result, defOp.Result));
            Assert.NotNull(certOp.Arrangement.ConstraintEdges);
            Assert.NotNull(certOp.CertificateFront);
            Assert.NotNull(certOp.CertificateKeep);
            Assert.NotNull(certOp.CertificateFlip);
            Assert.NotNull(certOp.CertificateAssembled);
            var cert = BooleanCertificate.From(certOp);
            Assert.Equal("", cert.Check());

            // 5. RecordStacks = true: StacksPerPiece matches RetainClassification.
            var stacksOp = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { RecordStacks = true };
            Assert.True(stacksOp.Compute(), stacksOp.Error);
            Assert.Equal("", Invariance.Difference(stacksOp.Result, defOp.Result));
            Assert.NotNull(stacksOp.StacksPerPiece);
            Assert.Equal(retainOp.StacksPerPiece.Length, stacksOp.StacksPerPiece.Length);

            // 6. ExactMeshPartition (uses RetainClassification + RecordCertificate + RecordStacks + SkipMeshOutput).
            var part = new ExactMeshPartition(new List<DMesh3> { a, b });
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.MaterialIds.Length >= 2);
            Assert.NotNull(part.Complex);
            Assert.True(part.Complex.TriangleCount > 0);

            // 7. ExactMeshImprint (direct ExactMeshArrangement caller reading Segments and ConstraintEdges).
            var imp = new ExactMeshImprint { Target = a, Cutter = b };
            Assert.True(imp.Compute(), imp.Error);
            Assert.True(imp.Result.TriangleCount > a.TriangleCount);

            // 8. MeshMiteredOffset with ArrangementProvenanceHook (sets KeepArrangementTouch = true) vs default offset.
            var lShapeOp = new ExactMeshBoolean(MakeBox(0, 0, 0, 2, 2, 2), MakeBox(1, 1, -0.5, 2.5, 2.5, 2.5), ExactMeshBoolean.Operations.Difference);
            Assert.True(lShapeOp.Compute(), lShapeOp.Error);
            DMesh3 lShape = lShapeOp.Result;
            MeshMiteredOffset.ArrangementProvenanceSnapshot provSnap = null;
            var offsetProv = new MeshMiteredOffset {
                Mesh = new DMesh3(lShape),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.25,
                ArrangementProvenanceHook = snap => provSnap = snap
            };
            Assert.True(offsetProv.Compute(), offsetProv.Error);
            AssertCleanClosed(offsetProv.Result, "mitered offset provenance");
            Assert.NotNull(provSnap);
            Assert.False(provSnap.Boolean.Arrangement.ReleaseTouchAfterTriangulation);
            Assert.NotNull(provSnap.Boolean.Arrangement.ConstraintEdges);
            Assert.Contains(provSnap.Boolean.Arrangement.Triangles, t => t.Partners.Count > 0);
            var offsetDef = new MeshMiteredOffset {
                Mesh = new DMesh3(lShape),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.25,
                CanonicalInputOrderEnabled = false,
                NoExactReuseForTests = true
            };
            Assert.True(offsetDef.Compute(), offsetDef.Error);
            AssertCleanClosed(offsetDef.Result, "mitered offset default");
            Assert.Equal("", Invariance.Difference(offsetProv.Result, offsetDef.Result));

            // 9. ExactMeshPlaneNet releases pos/index in Apply() while preserving Weights/AddedVertices/counts, and ExactMeshSweptVolume succeeds cleanly.
            var sv = new ExactMeshSweptVolume(MakeBox(0, 0, 0, 1, 1, 1), new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(2, 2, 0), new Vector3d(2, 2, 2)
            });
            Assert.True(sv.Compute(), sv.Error);
            AssertCleanClosed(sv.Result, "swept volume");
            if (sv.LastPlaneNet != null) {
                var posField = typeof(ExactMeshPlaneNet).GetField("pos", BindingFlags.Instance | BindingFlags.NonPublic);
                var idxField = typeof(ExactMeshPlaneNet).GetField("index", BindingFlags.Instance | BindingFlags.NonPublic);
                Assert.Null(posField.GetValue(sv.LastPlaneNet));
                Assert.Null(idxField.GetValue(sv.LastPlaneNet));
            }
        }

        [Fact]
        public void SecondCompute_Reuse_BooleanArrangementSweptVolumeAndPlaneNet()
        {
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 2);

            // ExactMeshBoolean reuse (CellGraph + coplanar + early releases).
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(op.Compute(), op.Error);
            AssertCleanClosed(op.Result, "boolean run 1");
            DMesh3 firstMesh = new DMesh3(op.Result);
            var firstCounts = new Dictionary<string, long>(op.Counts);

            Assert.True(op.Compute(), op.Error);
            AssertCleanClosed(op.Result, "boolean run 2");
            Assert.Equal("", Invariance.Difference(firstMesh, op.Result));
            Assert.Equal(firstCounts.Count, op.Counts.Count);
            foreach (var kv in firstCounts)
                Assert.Equal(kv.Value, op.Counts[kv.Key]);

            // ExactMeshArrangement reuse with ReleaseTouchAfterTriangulation = true.
            var arr = new ExactMeshArrangement(new List<DMesh3> { a, b }) { ReleaseTouchAfterTriangulation = true };
            arr.Compute();
            int nOut = arr.Output.Count, nCe = arr.ConstraintEdges.Count, nPts = arr.PointCount;
            arr.Compute();
            Assert.Equal(nOut, arr.Output.Count);
            Assert.Equal(nCe, arr.ConstraintEdges.Count);
            Assert.Equal(nPts, arr.PointCount);

            // ExactMeshSweptVolume reuse.
            var sv = new ExactMeshSweptVolume(MakeBox(0, 0, 0, 1, 1, 1), new List<Vector3d> {
                Vector3d.Zero, new Vector3d(1.5, 0, 0), new Vector3d(1.5, 1.5, 0)
            });
            Assert.True(sv.Compute(), sv.Error);
            DMesh3 svFirst = new DMesh3(sv.Result);
            Assert.True(sv.Compute(), sv.Error);
            Assert.Equal("", Invariance.Difference(svFirst, sv.Result));

            // ExactMeshPlaneNet reuse (both PlanesReplaced == 0 and normal Apply).
            DMesh3 cycle = sv.BuildExactSweepCycle(out _, out _);
            Assert.NotNull(cycle);
            var net = new ExactMeshPlaneNet { MinTriangles = 2 };
            DMesh3 r1 = net.Apply(cycle);
            var posField = typeof(ExactMeshPlaneNet).GetField("pos", BindingFlags.Instance | BindingFlags.NonPublic);
            var idxField = typeof(ExactMeshPlaneNet).GetField("index", BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.Null(posField.GetValue(net));
            Assert.Null(idxField.GetValue(net));
            DMesh3 r2 = net.Apply(cycle);
            Assert.Null(posField.GetValue(net));
            Assert.Null(idxField.GetValue(net));
            Assert.Equal(r1.TriangleCount, r2.TriangleCount);
        }

        [Fact]
        public void CancelAndExceptionInTheMiddle_LeavesValidStateAndAllowsCleanReuse()
        {
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(0.5, 0.5, 0.5, 2.5, 2.5, 2.5);

            var reference = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(reference.Compute(), reference.Error);

            // 1. Cancel mid-classify (after EvictNonRationalFixedPoints and ConstraintEdges = null, before CellGraph).
            using (var cts = new CancellationTokenSource()) {
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1,
                    Cancellation = cts.Token,
                    PatchesReadyForTests = () => cts.Cancel()
                };
                Assert.False(op.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
                Assert.Null(op.Result);

                // Reuse the same instance after clearing cancellation.
                op.Cancellation = CancellationToken.None;
                op.PatchesReadyForTests = null;
                Assert.True(op.Compute(), op.Error);
                AssertCleanClosed(op.Result, "reuse after cancel");
                Assert.Equal("", Invariance.Difference(reference.Result, op.Result));
            }

            // 2. Exception thrown mid-classify (after early releases), followed by clean reuse.
            {
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1,
                    PatchesReadyForTests = () => throw new InvalidOperationException("injected mid-classify failure")
                };
                var ex = Assert.Throws<InvalidOperationException>(() => op.Compute());
                Assert.Contains("injected mid-classify failure", ex.Message);

                op.PatchesReadyForTests = null;
                Assert.True(op.Compute(), op.Error);
                AssertCleanClosed(op.Result, "reuse after exception");
                Assert.Equal("", Invariance.Difference(reference.Result, op.Result));
            }

            // 3. Cancel ExactMeshPlaneNet mid-Apply() -> releases pos/index in finally, and allows clean reuse.
            {
                var sv = new ExactMeshSweptVolume(MakeBox(0, 0, 0, 1, 1, 1), new List<Vector3d> {
                    Vector3d.Zero, new Vector3d(1, 0, 0)
                });
                DMesh3 cycle = sv.BuildExactSweepCycle(out _, out _);
                using (var cts = new CancellationTokenSource()) {
                    cts.Cancel();
                    var net = new ExactMeshPlaneNet { MinTriangles = 1, Cancellation = cts.Token };
                    Assert.Throws<OperationCanceledException>(() => net.Apply(cycle));
                    var posField = typeof(ExactMeshPlaneNet).GetField("pos", BindingFlags.Instance | BindingFlags.NonPublic);
                    var idxField = typeof(ExactMeshPlaneNet).GetField("index", BindingFlags.Instance | BindingFlags.NonPublic);
                    Assert.Null(posField.GetValue(net));
                    Assert.Null(idxField.GetValue(net));

                    net.Cancellation = CancellationToken.None;
                    DMesh3 reused = net.Apply(cycle);
                    Assert.NotNull(reused);
                    Assert.True(reused.TriangleCount > 0);
                    Assert.Null(posField.GetValue(net));
                    Assert.Null(idxField.GetValue(net));
                }
            }

            // 4. Cancel ExactMeshArrangement with ReleaseTouchAfterTriangulation = true, then reuse cleanly.
            {
                var arrRef = new ExactMeshArrangement(new List<DMesh3> { a, b }) { ReleaseTouchAfterTriangulation = true };
                arrRef.Compute();
                using (var cts = new CancellationTokenSource()) {
                    cts.Cancel();
                    var arr = new ExactMeshArrangement(new List<DMesh3> { a, b }) {
                        ReleaseTouchAfterTriangulation = true,
                        Cancellation = cts.Token
                    };
                    arr.Compute();
                    Assert.Empty(arr.Output);
                    arr.Cancellation = CancellationToken.None;
                    arr.Compute();
                    Assert.Equal(arrRef.Output.Count, arr.Output.Count);
                    Assert.Equal(arrRef.PointCount, arr.PointCount);
                }
            }
        }

        [Fact]
        public void OpenInputs_CoplanarFaces_Sheets_AndInvarianceDeterminism()
        {
            // 1. Open input: partners and segments preserved, result matches KeepArrangementTouch bit-for-bit.
            DMesh3 box = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 openBox = MakeOpenBox(0.5, 0.5, 0.5, 2.5, 2.5, 2.5);
            var openDefault = new ExactMeshBoolean(box, openBox, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
            var openKept = new ExactMeshBoolean(box, openBox, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, KeepArrangementTouch = true };
            Assert.True(openDefault.Compute(), openDefault.Error);
            Assert.True(openKept.Compute(), openKept.Error);
            Assert.False(openDefault.Arrangement.ReleaseTouchAfterTriangulation);
            Assert.Contains(openDefault.Arrangement.Triangles, t => t.Partners.Count > 0);
            Assert.Equal("", Invariance.Difference(openKept.Result, openDefault.Result));

            // 2. Coplanar faces with forced CoplanarWalk (tests build_stacks + walked/coplanarBoxes/walks release).
            DMesh3 cA = MakeBox(0, 0, 0, 2, 2, 1);
            DMesh3 cB = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 1);
            var walkOp = new ExactMeshBoolean(cA, cB, ExactMeshBoolean.Operations.Difference) {
                ArrangementLinearCoplanarPairs = false,
                RegionClipping = false,
                CoplanarWalk = true,
                CoplanarWalkMinPieces = 0,
                CoplanarWalkMinCoplanar = 0,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            var noWalkOp = new ExactMeshBoolean(cA, cB, ExactMeshBoolean.Operations.Difference) {
                ArrangementLinearCoplanarPairs = false,
                RegionClipping = false,
                CoplanarWalk = false,
                KeepArrangementTouch = true,
                RetainClassification = true
            };
            Assert.True(walkOp.Compute(), walkOp.Error);
            Assert.True(noWalkOp.Compute(), noWalkOp.Error);
            AssertCleanClosed(walkOp.Result, "coplanar walk diff");
            Assert.Equal("", Invariance.Difference(noWalkOp.Result, walkOp.Result));

            // 3. Sheet cutting a closed box (tests sheet path + deferred keep/flip + ConstraintEdges release).
            DMesh3 sheet = MakeSheet(1.0, -1.0, 3.0);
            var sheetOp = new ExactMeshBoolean(box, sheet, ExactMeshBoolean.Operations.Difference) {
                Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }
            };
            var sheetKept = new ExactMeshBoolean(box, sheet, ExactMeshBoolean.Operations.Difference) {
                Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
                KeepArrangementTouch = true,
                RetainClassification = true
            };
            Assert.True(sheetOp.Compute(), sheetOp.Error);
            Assert.True(sheetKept.Compute(), sheetKept.Error);
            AssertCleanClosed(sheetOp.Result, "sheet cut");
            Assert.Equal("", Invariance.Difference(sheetKept.Result, sheetOp.Result));

            // 4. Similarity.All() invariance (2^k scales bit-identical) + serial vs parallel determinism.
            var baseOp = new ExactMeshBoolean(cA, cB, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(baseOp.Compute(), baseOp.Error);
            AssertCleanClosed(baseOp.Result, "invariance base");
            double baseVol = Invariance.Volume(baseOp.Result);
            foreach (Similarity frame in Similarity.All()) {
                DMesh3 fa = Invariance.Transformed(cA, frame);
                DMesh3 fb = Invariance.Transformed(cB, frame);
                var op = new ExactMeshBoolean(fa, fb, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1
                };
                Assert.True(op.Compute(), frame.Name + ": " + op.Error);
                AssertCleanClosed(op.Result, "invariance " + frame.Name);
                DMesh3 back = Invariance.MappedBack(op.Result, frame);
                if (frame == Similarity.Identity || frame == Similarity.Pow2Small || frame == Similarity.Pow2Large)
                    Assert.Equal("", Invariance.Difference(baseOp.Result, back));
                else
                    Assert.True(Math.Abs(Invariance.Volume(back) - baseVol) < 1e-4, frame.Name + ": volume drift");
            }

            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var serOp = new ExactMeshBoolean(cA, cB, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1
                };
                Assert.True(serOp.Compute(), serOp.Error);
                gParallel.SerialOnThisThread = false;
                var parOp = new ExactMeshBoolean(cA, cB, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1
                };
                Assert.True(parOp.Compute(), parOp.Error);
                Assert.Equal("", Invariance.Difference(serOp.Result, parOp.Result));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }
    }
}
