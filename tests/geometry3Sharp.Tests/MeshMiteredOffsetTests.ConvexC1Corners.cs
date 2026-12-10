// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API functional, invariance, determinism, reuse, cancellation, and regression tests for C1
    /// strictly-convex Voronoi-cone corners in <see cref="MeshMiteredOffset"/>.
    /// Uses public APIs and existing base harness types only so <c>tools/new_tests_on_base.py</c> can
    /// compile and run every test directly against <c>origin/master</c>.
    /// </summary>
    public class MeshMiteredOffsetTests_ConvexC1Corners
    {
        readonly ITestOutputHelper output;

        public MeshMiteredOffsetTests_ConvexC1Corners(ITestOutputHelper output)
        {
            this.output = output;
        }

        static DMesh3 MakeBox(double sx, double sy, double sz) =>
            new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx * 0.5, sy * 0.5, sz * 0.5))
            }.Generate().MakeDMesh();

        static DMesh3 MakeHollowBox(double outer = 2.0, double inner = 1.0)
        {
            DMesh3 m = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(outer, outer, outer))
            }.Generate().MakeDMesh();
            DMesh3 cav = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(inner, inner, inner))
            }.Generate().MakeDMesh();
            cav.ReverseOrientation();
            var vmap = new Dictionary<int, int>();
            foreach (int vid in cav.VertexIndices())
                vmap[vid] = m.AppendVertex(cav.GetVertex(vid));
            foreach (int tid in cav.TriangleIndices()) {
                Index3i t = cav.GetTriangle(tid);
                m.AppendTriangle(vmap[t.a], vmap[t.b], vmap[t.c]);
            }
            return m;
        }

        static DMesh3 MakeCubeSphere(int edgeVerts) =>
            new Sphere3Generator_NormalizedCube {
                Radius = 1.0,
                EdgeVertices = edgeVerts
            }.Generate().MakeDMesh();

        static DMesh3 MakeLSheet()
        {
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int a3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int b2 = m.AppendVertex(new Vector3d(0, 1, 1));
            int b3 = m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(a0, a2, a3);
            m.AppendTriangle(a0, a3, b2);
            m.AppendTriangle(a0, b2, b3);
            return m;
        }

        static DMesh3 MakeSaddleSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var v = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double x = -1.0 + 2.0 * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = -1.0 + 2.0 * j / ny;
                    double z = 0.25 * (x * x - y * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            }
            return m;
        }

        static DMesh3 MakeConvexHipRoof()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(-2.0, -1.0, 0.0));
            int b = m.AppendVertex(new Vector3d(2.0, -1.0, 0.0));
            int c = m.AppendVertex(new Vector3d(2.0, 1.0, 0.0));
            int d = m.AppendVertex(new Vector3d(-2.0, 1.0, 0.0));
            int e = m.AppendVertex(new Vector3d(-1.0, 0.0, 1.0));
            int f = m.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            // Base z=0 (-Z)
            m.AppendTriangle(a, d, c);
            m.AppendTriangle(a, c, b);
            // Slopes and hips
            m.AppendTriangle(a, b, f);
            m.AppendTriangle(a, f, e);
            m.AppendTriangle(c, d, e);
            m.AppendTriangle(c, e, f);
            m.AppendTriangle(d, a, e);
            m.AppendTriangle(b, c, f);
            return m;
        }

        static void AssertCleanClosedFinite(DMesh3 mesh, string context)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, $"{context}: empty result");
            Assert.True(Invariance.AllFinite(mesh), $"{context}: non-finite coordinates");
            string reason = MeshRobustRepair.NotCleanReason(mesh, true);
            Assert.True(string.IsNullOrEmpty(reason), $"{context}: NotCleanReason='{reason}'");
            Assert.True(mesh.IsClosed(), $"{context}: mesh is not closed");
            double vol = Invariance.Volume(mesh);
            Assert.True(vol > 0.0, $"{context}: non-positive volume {vol}");
        }

        static string ComputeMeshSha256(DMesh3 mesh)
        {
            using (var sha = SHA256.Create()) {
                void FeedInt(int val)
                {
                    byte[] buf = BitConverter.GetBytes(val);
                    sha.TransformBlock(buf, 0, buf.Length, null, 0);
                }
                void FeedDouble(double val)
                {
                    byte[] buf = BitConverter.GetBytes(val + 0.0);
                    sha.TransformBlock(buf, 0, buf.Length, null, 0);
                }

                FeedInt(mesh.VertexCount);
                FeedInt(mesh.TriangleCount);
                FeedInt(mesh.MaxVertexID);
                FeedInt(mesh.MaxTriangleID);
                for (int v = 0; v < mesh.MaxVertexID; ++v) {
                    if (!mesh.IsVertex(v)) continue;
                    FeedInt(v);
                    Vector3d p = mesh.GetVertex(v);
                    FeedDouble(p.x);
                    FeedDouble(p.y);
                    FeedDouble(p.z);
                }
                for (int t = 0; t < mesh.MaxTriangleID; ++t) {
                    if (!mesh.IsTriangle(t)) continue;
                    FeedInt(t);
                    Index3i tri = mesh.GetTriangle(t);
                    FeedInt(tri.a);
                    FeedInt(tri.b);
                    FeedInt(tri.c);
                }
                sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
                byte[] hash = sha.Hash;
                return string.Format(CultureInfo.InvariantCulture,
                    "{0:X2}{1:X2}{2:X2}{3:X2}{4:X2}{5:X2}{6:X2}{7:X2}",
                    hash[0], hash[1], hash[2], hash[3], hash[4], hash[5], hash[6], hash[7]);
            }
        }

        [Fact]
        public void BoxOutward_EliminatesCornerOverlapSlabs_SingleBooleanPatch()
        {
            DMesh3 box = MakeBox(1.2, 0.9, 1.5);
            double d = 0.1;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 4.0
            };
            MiteredOffsetProvenance.ProvenanceReport prov = MiteredOffsetProvenance.ComputeWithProvenance(op, out bool ok);
            Assert.True(ok && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedFinite(op.Result, "BoxOutward");

            Assert.Equal(0L, prov.CornerOverlapSlabTris);
            Assert.True(op.BooleanPatches <= 4, $"expected <= 4 boolean patches on Box_Out, got {op.BooleanPatches}");

            double expectedVol = 1.4 * 1.1 * 1.7;
            double actualVol = Invariance.Volume(op.Result);
            Assert.True(Math.Abs(actualVol - expectedVol) <= 1e-12,
                $"BoxOutward volume mismatch: {actualVol:G17} vs {expectedVol:G17}");

            var cont = MiteredOffsetOracle.CheckSampledContainment(box, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, isConvexInput: true);
            Assert.True(cont.Passed, cont.FailureSummary);

            var cref = MiteredOffsetOracle.CheckConvexReference(box, op.Result, MeshMiteredOffset.OffsetModes.Outward, d);
            Assert.True(cref.Passed, cref.FailureSummary);
        }

        [Fact]
        public void Cylinder32Outward_RawBooleanDropsBelow1100Triangles()
        {
            DMesh3 cyl32 = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 32, 2);
            double d = 0.08;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl32),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 4.0,
                SimplifyFlatRegions = false
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedFinite(op.Result, "Cyl32_Out_Raw");
            Assert.True(op.Result.TriangleCount < 1100,
                $"expected raw Cylinder32 Outward triangles < 1100 (master 2236, C1 896), got {op.Result.TriangleCount}");

            var cont = MiteredOffsetOracle.CheckSampledContainment(cyl32, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, isConvexInput: true);
            Assert.True(cont.Passed, cont.FailureSummary);
        }

        // Tagged Slow because provenance capture + containment oracle on CubeSphere8_Out takes ~4-5 s (~7.3 s on base).
        [Fact]
        [Trait("Category", "Slow")]
        public void CubeSphere8Outward_ReducesCornerSlabsAndArrangementPieces()
        {
            DMesh3 cs8 = MakeCubeSphere(8);
            double d = 0.10;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(cs8),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 4.0
            };
            MiteredOffsetProvenance.ProvenanceReport prov = MiteredOffsetProvenance.ComputeWithProvenance(op, out bool ok);
            Assert.True(ok && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedFinite(op.Result, "CubeSphere8_Out");

            Assert.True(prov.CornerOverlapSlabTris < 4500,
                $"expected CornerOverlapSlabTris < 4500 (master 6452, C1 3512), got {prov.CornerOverlapSlabTris}");
            Assert.True(prov.TotalPieces < 70000,
                $"expected TotalPieces < 70000 (master 94012, C1 59392), got {prov.TotalPieces}");
            Assert.True(op.BooleanPatches < 1500,
                $"expected BooleanPatches < 1500 (master 2161, C1 1153), got {op.BooleanPatches}");

            var cont = MiteredOffsetOracle.CheckSampledContainment(cs8, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, isConvexInput: true);
            Assert.True(cont.Passed, cont.FailureSummary);
        }

        [Fact]
        public void NonC1Paths_MatchPinnedMasterHashes()
        {
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            DMesh3 cyl16 = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            DMesh3 wedge = QuadBooleanScenarioShapes.Shape("wedge");
            DMesh3 star = MeshMiteredOffsetSmallDistanceTests.Star(5, 0.6, 3, 6);
            double starDiag = star.CachedBounds.DiagonalLength;
            DMesh3 lSheet = MakeLSheet();
            DMesh3 cs8 = MakeCubeSphere(8);
            DMesh3 saddle = MakeSaddleSheet(4, 4);
            DMesh3 hybridBox = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.95, 0.0, 0.0), new Vector3d(0.25, 0.25, 0.25))
            }.Generate().MakeDMesh();
            DMesh3 hybridSphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var hybridUnion = new ExactMeshBoolean(hybridSphere, hybridBox, ExactMeshBoolean.Operations.Union);
            Assert.True(hybridUnion.Compute() && hybridUnion.Status == ExactMeshBoolean.BooleanStatus.Success, hybridUnion.Error);

            var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml, string expectedSha)[] {
                ("Box_In", box, MeshMiteredOffset.OffsetModes.Inward, 0.1, 4.0, "AA7EEB5C426B77CA"),
                ("Cyl16_In", cyl16, MeshMiteredOffset.OffsetModes.Inward, 0.06, 1.5, "20621E592B382302"),
                ("Wedge_In", wedge, MeshMiteredOffset.OffsetModes.Inward, 0.04, 1.5, "56F87800BE292FBD"),
                ("Star_In", star, MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0, "378CAF04B26356CB"),
                ("Star_In_1e3", star, MeshMiteredOffset.OffsetModes.Inward, 1e-3 * starDiag, 4.0, "48C755FE52357673"),
                ("LSheet_DS", lSheet, MeshMiteredOffset.OffsetModes.DoubleSided, 0.04, 4.0, "C9162A494CE880A1"),
                ("CubeSphere8_DS", cs8, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, 4.0, "0FA9CB8E895347A1"),
                ("Saddle4x4_DS", saddle, MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0, "61D116F8001DCD4E"),
                ("HybridBoxSphere_DS", hybridUnion.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, 4.0, "8B34724959699054"),
            };

            var mismatches = new List<string>();
            foreach (var c in cases) {
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(c.mesh),
                    Mode = c.mode,
                    Distance = c.d,
                    MiterLimit = c.ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{c.name}: {op.Error}");
                AssertCleanClosedFinite(op.Result, c.name);
                string actual = ComputeMeshSha256(op.Result);
                output.WriteLine($"{c.name}: sha256={actual}");
                if (actual != c.expectedSha)
                    mismatches.Add($"{c.name}: expected {c.expectedSha}, got {actual}");
            }
            Assert.True(mismatches.Count == 0, string.Join("; ", mismatches));
        }

        [Fact]
        public void SimilarityAll_ExactFramesBitIdentical_AllFramesCleanAndPassOracle()
        {
            var inputs = new (string name, DMesh3 mesh, double d, double ml)[] {
                ("Box_BevelClamped", MakeBox(1.2, 0.9, 1.5), 0.1, 1.5),
                ("CubeSphere4", MakeCubeSphere(4), 0.1, 4.0),
            };

            foreach (var item in inputs) {
                double diag = Math.Max(1e-12, item.mesh.CachedBounds.DiagonalLength);
                var baseOp = new MeshMiteredOffset {
                    Mesh = new DMesh3(item.mesh),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = item.d,
                    MiterLimit = item.ml
                };
                Assert.True(baseOp.Compute() && baseOp.Status == MeshMiteredOffset.OffsetStatus.Success, $"{item.name} base: {baseOp.Error}");
                AssertCleanClosedFinite(baseOp.Result, $"{item.name} base");
                double baseVol = Invariance.Volume(baseOp.Result);

                foreach (Similarity frame in Similarity.All()) {
                    DMesh3 xformMesh = Invariance.Transformed(item.mesh, frame);
                    double scaledD = frame.ApplyLength(item.d);
                    var op = new MeshMiteredOffset {
                        Mesh = xformMesh,
                        Mode = MeshMiteredOffset.OffsetModes.Outward,
                        Distance = scaledD,
                        MiterLimit = item.ml
                    };
                    Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                        $"{item.name} ({frame.Name}): {op.Status} {op.Error}");
                    AssertCleanClosedFinite(op.Result, $"{item.name} ({frame.Name})");

                    DMesh3 back = Invariance.MappedBack(op.Result, frame);
                    var cont = MiteredOffsetOracle.CheckSampledContainment(
                        item.mesh, back, MeshMiteredOffset.OffsetModes.Outward, item.d, item.ml, isConvexInput: true, volumeSamples: 600);
                    Assert.True(cont.Passed, $"{item.name} ({frame.Name}): oracle failed: {cont.FailureSummary}");

                    double backVol = Invariance.Volume(back);
                    double relVolDiff = Math.Abs(backVol - baseVol) / Math.Max(1e-12, baseVol);
                    Assert.True(relVolDiff < 1e-4, $"{item.name} ({frame.Name}): relVolDiff={relVolDiff:E3}");

                    double vertDist = Invariance.VertexDistance(baseOp.Result, back);
                    double distTol = Math.Max(1e-5, 64.0 * frame.DistanceResolution(diag));
                    Assert.True(vertDist <= distTol,
                        $"{item.name} ({frame.Name}): VertexDistance={vertDist:E3} > {distTol:E3}");

                    if (frame.IsExact)
                        Assert.Equal("", Invariance.Difference(baseOp.Result, back));
                }
            }
        }

        [Fact]
        public void InputPermutation_IsCleanAndConsistent()
        {
            var inputs = new (string name, DMesh3 mesh, double d, double ml)[] {
                ("Box_Bevel", MakeBox(1.2, 0.9, 1.5), 0.1, 1.5),
                ("Cyl16_Out", QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2), 0.08, 1.5),
            };

            foreach (var item in inputs) {
                var baseOp = new MeshMiteredOffset {
                    Mesh = new DMesh3(item.mesh),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = item.d,
                    MiterLimit = item.ml
                };
                Assert.True(baseOp.Compute() && baseOp.Status == MeshMiteredOffset.OffsetStatus.Success, baseOp.Error);
                double baseVol = Invariance.Volume(baseOp.Result);

                foreach (int seed in new[] { 11, 29, 73 }) {
                    DMesh3 perm = Invariance.Permuted(item.mesh, seed);
                    var op = new MeshMiteredOffset {
                        Mesh = perm,
                        Mode = MeshMiteredOffset.OffsetModes.Outward,
                        Distance = item.d,
                        MiterLimit = item.ml
                    };
                    Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                        $"{item.name} seed={seed}: {op.Error}");
                    AssertCleanClosedFinite(op.Result, $"{item.name} seed={seed}");

                    Assert.True(Math.Abs(Invariance.Volume(op.Result) - baseVol) < 1e-10,
                        $"{item.name} seed={seed}: volume drift");
                    Assert.True(Invariance.VertexDistance(baseOp.Result, op.Result) < 1e-10,
                        $"{item.name} seed={seed}: vertex drift");

                    var cont = MiteredOffsetOracle.CheckSampledContainment(
                        item.mesh, op.Result, MeshMiteredOffset.OffsetModes.Outward, item.d, item.ml, isConvexInput: true, volumeSamples: 600);
                    Assert.True(cont.Passed, $"{item.name} seed={seed}: {cont.FailureSummary}");
                }
            }
        }

        [Fact]
        public void Determinism_SerialMatchesParallel_BitIdentical()
        {
            var inputs = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)[] {
                ("Cyl16_Out", QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2),
                    MeshMiteredOffset.OffsetModes.Outward, 0.08, 1.5),
                ("HollowBox_In", MakeHollowBox(2.0, 1.0),
                    MeshMiteredOffset.OffsetModes.Inward, 0.25, 4.0),
            };

            foreach (var item in inputs) {
                var parOp = new MeshMiteredOffset {
                    Mesh = new DMesh3(item.mesh),
                    Mode = item.mode,
                    Distance = item.d,
                    MiterLimit = item.ml
                };
                Assert.True(parOp.Compute() && parOp.Status == MeshMiteredOffset.OffsetStatus.Success, $"{item.name} par: {parOp.Error}");
                AssertCleanClosedFinite(parOp.Result, $"{item.name} par");

                DMesh3 serialResult;
                bool prevSerial = gParallel.SerialOnThisThread;
                try {
                    gParallel.SerialOnThisThread = true;
                    var serOp = new MeshMiteredOffset {
                        Mesh = new DMesh3(item.mesh),
                        Mode = item.mode,
                        Distance = item.d,
                        MiterLimit = item.ml
                    };
                    Assert.True(serOp.Compute() && serOp.Status == MeshMiteredOffset.OffsetStatus.Success, $"{item.name} ser: {serOp.Error}");
                    serialResult = serOp.Result;
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }

                Assert.Equal("", Invariance.Difference(parOp.Result, serialResult));
            }
        }

        [Fact]
        public void ReuseAndCancellation_CleanResetAndRecovery()
        {
            DMesh3 box = MakeBox(1.2, 0.9, 1.5);
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            DMesh3 firstOut = new DMesh3(op.Result);

            // Switch to non-C1 Inward
            op.Mode = MeshMiteredOffset.OffsetModes.Inward;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedFinite(op.Result, "Reuse Inward");

            // Pre-cancelled run on Outward C1 path
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                op.Mode = MeshMiteredOffset.OffsetModes.Outward;
                op.Cancellation = cts.Token;
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
            }

            // Mid-run cancellation check on C1 path
            using (var midCts = new CancellationTokenSource()) {
                var midOp = new MeshMiteredOffset {
                    Mesh = MakeCubeSphere(8),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.1,
                    MiterLimit = 4.0,
                    Cancellation = midCts.Token
                };
                midCts.CancelAfter(5);
                bool finished = midOp.Compute();
                if (!finished) {
                    Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, midOp.Status);
                    Assert.Null(midOp.Result);
                } else {
                    Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, midOp.Status);
                    AssertCleanClosedFinite(midOp.Result, "Mid-cancel race completion");
                }
            }

            // Recover with CancellationToken.None -> bit-identical to first run
            op.Cancellation = CancellationToken.None;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedFinite(op.Result, "Reuse post-cancel recovery");
            Assert.Equal("", Invariance.Difference(firstOut, op.Result));
        }

        [Fact]
        public void FlatEdgeCoplanarPatches_HipRoofAndHollowBox_CleanAndPassOracle()
        {
            // 1. Subdivided/flat-diagonal convex hip roof (acute bevel-clamped + un-beveled)
            DMesh3 hip = MakeConvexHipRoof();
            foreach (double ml in new[] { 1.5, 10.0 }) {
                double d = 0.1;
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(hip),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = d,
                    MiterLimit = ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"HipRoof ml={ml}: {op.Error}");
                AssertCleanClosedFinite(op.Result, $"HipRoof ml={ml}");
                var cont = MiteredOffsetOracle.CheckSampledContainment(hip, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: true);
                Assert.True(cont.Passed, $"HipRoof ml={ml}: {cont.FailureSummary}");
                if (ml >= 10.0) {
                    var cref = MiteredOffsetOracle.CheckConvexReference(hip, op.Result, MeshMiteredOffset.OffsetModes.Outward, d);
                    Assert.True(cref.Passed, $"HipRoof ml={ml} convexRef: {cref.FailureSummary}");
                }
            }

            // 2. Subdivided box Outward (internal coplanar flat edges at corners and along subdivided edges)
            DMesh3 subBox = QuadBooleanScenarioShapes.Box(Vector3d.Zero, new Vector3d(1.2, 0.9, 1.5), 3);
            var subOp = new MeshMiteredOffset {
                Mesh = new DMesh3(subBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5
            };
            Assert.True(subOp.Compute() && subOp.Status == MeshMiteredOffset.OffsetStatus.Success, subOp.Error);
            AssertCleanClosedFinite(subOp.Result, "SubdividedBox3_Out ml=1.5");
            var subCont = MiteredOffsetOracle.CheckSampledContainment(subBox, subOp.Result, MeshMiteredOffset.OffsetModes.Outward, 0.1, 1.5, isConvexInput: true);
            Assert.True(subCont.Passed, subCont.FailureSummary);

            // 3. Hollow box Inward (inner convex cavity corners, non-convex shell overall)
            DMesh3 hollow = MakeHollowBox(2.0, 1.0);
            var hOp = new MeshMiteredOffset {
                Mesh = new DMesh3(hollow),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.25,
                MiterLimit = 4.0
            };
            Assert.True(hOp.Compute() && hOp.Status == MeshMiteredOffset.OffsetStatus.Success, hOp.Error);
            AssertCleanClosedFinite(hOp.Result, "HollowBox_In");
            var hCont = MiteredOffsetOracle.CheckSampledContainment(hollow, hOp.Result, MeshMiteredOffset.OffsetModes.Inward, 0.25, 4.0, isConvexInput: false);
            Assert.True(hCont.Passed, hCont.FailureSummary);
        }
    }
}
