// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression, correctness, invariance, determinism, reuse, and mutant-killing tests
    /// for #2363 (nightly seed 1017208): unifying plane distinctness across canonicalize_coplanar_normals,
    /// Stage 2a/2b, endpoint clipping, Stage 3 corners, and BisectorCaps via a single shared predicate.
    /// Uses public APIs only so tools/new_tests_on_base.py compiles and runs this file against origin/master.
    /// </summary>
    public class MeshMiteredOffsetTests_PlaneDistinctness
    {
        static DMesh3 MakeJitteredWallBox(double[] stripWidths, double[] stripSlopes)
        {
            var m = new DMesh3();
            int n = stripWidths.Length;
            var ys = new double[n + 1];
            var xs = new double[n + 1];
            for (int i = 0; i < n; ++i) {
                ys[i + 1] = ys[i] + stripWidths[i];
                xs[i + 1] = xs[i] + stripWidths[i] * stripSlopes[i];
            }

            var bFront = new int[n + 1];
            var tFront = new int[n + 1];
            for (int i = 0; i <= n; ++i) {
                bFront[i] = m.AppendVertex(new Vector3d(xs[i], ys[i], 0.0));
                tFront[i] = m.AppendVertex(new Vector3d(xs[i], ys[i], 1.0));
            }
            int b10 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int b11 = m.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int t10 = m.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            int t11 = m.AppendVertex(new Vector3d(1.0, 1.0, 1.0));

            for (int i = 0; i < n; ++i) {
                m.AppendTriangle(bFront[i], tFront[i], tFront[i + 1]);
                m.AppendTriangle(bFront[i], tFront[i + 1], bFront[i + 1]);
            }
            m.AppendTriangle(b10, b11, t11);
            m.AppendTriangle(b10, t11, t10);
            m.AppendTriangle(bFront[0], b10, t10);
            m.AppendTriangle(bFront[0], t10, tFront[0]);
            m.AppendTriangle(b11, bFront[n], tFront[n]);
            m.AppendTriangle(b11, tFront[n], t11);

            for (int i = 0; i < n; ++i)
                m.AppendTriangle(b10, bFront[i], bFront[i + 1]);
            m.AppendTriangle(b10, bFront[n], b11);

            for (int i = 0; i < n; ++i)
                m.AppendTriangle(t10, tFront[i + 1], tFront[i]);
            m.AppendTriangle(t10, t11, tFront[n]);
            return m;
        }

        static DMesh3 MakeP1FourStrip() =>
            MakeJitteredWallBox(new[] { 0.25, 0.25, 0.25, 0.25 }, new[] { 0.0, 5e-6, 1.0e-5, 1.5e-5 });

        static DMesh3 MakeP2ThreeStripAntiChain() =>
            MakeJitteredWallBox(new[] { 0.02, 0.49, 0.49 }, new[] { 0.0, 1.3e-5, 2.5e-5 });

        static DMesh3 MakeP3LowTilt() =>
            MakeJitteredWallBox(new[] { 0.02, 0.49, 0.49 }, new[] { 0.0, 1.3e-5, 1.5e-5 });

        static DMesh3 MakeDisconnectedCoplanarSlitTent()
        {
            var m = new DMesh3();
            int v = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a = m.AppendVertex(new Vector3d(1.0, -1.0, 0.0));
            int b = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int p = m.AppendVertex(new Vector3d(0.0, 1.0, 1.0));
            int c = m.AppendVertex(new Vector3d(-1.0, 0.0, 0.0));
            int d = m.AppendVertex(new Vector3d(-1.0, -1.0, 0.0));
            // T0 and T3 share only vertex v with identical (0,0,+1) normal, separated by the tent T1/T2.
            m.AppendTriangle(v, a, b);
            m.AppendTriangle(v, b, p);
            m.AppendTriangle(v, p, c);
            m.AppendTriangle(v, c, d);
            return m;
        }

        static DMesh3 MakePinchedRidgeBox()
        {
            // Closed watertight solid [0,2]^2 x [0,1] whose top has two disconnected flat z=1 wings (West and East)
            // meeting at vertex v=(1,1,1) between two pinched V-valleys dipping to mS=(1,0,0.5) and mN=(1,2,0.5).
            var m = new DMesh3();
            int b00 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b20 = m.AppendVertex(new Vector3d(2.0, 0.0, 0.0));
            int b22 = m.AppendVertex(new Vector3d(2.0, 2.0, 0.0));
            int b02 = m.AppendVertex(new Vector3d(0.0, 2.0, 0.0));
            int t00 = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int t20 = m.AppendVertex(new Vector3d(2.0, 0.0, 1.0));
            int t22 = m.AppendVertex(new Vector3d(2.0, 2.0, 1.0));
            int t02 = m.AppendVertex(new Vector3d(0.0, 2.0, 1.0));
            int mS = m.AppendVertex(new Vector3d(1.0, 0.0, 0.5));
            int mN = m.AppendVertex(new Vector3d(1.0, 2.0, 0.5));
            int v = m.AppendVertex(new Vector3d(1.0, 1.0, 1.0));

            // Top face fan around v: West and East wings both lie on z=1 (disconnected patchIds, identical +Z normal).
            m.AppendTriangle(t02, t00, v);
            m.AppendTriangle(t00, mS, v);
            m.AppendTriangle(mS, t20, v);
            m.AppendTriangle(t20, t22, v);
            m.AppendTriangle(t22, mN, v);
            m.AppendTriangle(mN, t02, v);

            // Side walls & bottom (watertight outward orientation).
            m.AppendTriangle(b02, b00, t00);
            m.AppendTriangle(b02, t00, t02);
            m.AppendTriangle(b20, b22, t22);
            m.AppendTriangle(b20, t22, t20);
            m.AppendTriangle(b00, mS, t00);
            m.AppendTriangle(b00, b20, mS);
            m.AppendTriangle(b20, t20, mS);
            m.AppendTriangle(b22, mN, t22);
            m.AppendTriangle(b22, b02, mN);
            m.AppendTriangle(b02, t02, mN);
            m.AppendTriangle(b00, b02, b22);
            m.AppendTriangle(b00, b22, b20);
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

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Seed1017208_MinimalChain_DirectScale1e3Utm_SucceedsCleanly(bool rotated)
        {
            PipelineChain chain = PipelineChain.Parse("profile 6 94 | Offset 399024 | MiteredOffset 830196");
            DMesh3 baseMesh = PipelineFuzzer.BuildInput(chain);
            var offsetStep = new OffsetStep { RefineMissingSurface = false };
            FuzzStepResult offRes = offsetStep.Run(new DMesh3(baseMesh), new Random(399024));
            Assert.NotNull(offRes?.Mesh);
            Assert.Equal(628, offRes.Mesh.TriangleCount);      // (the mesh of the seed; repaired it has 1,860 triangles, over the limits of the next step)

            var rng = new Random(830196);
            rng.Next(2);
            double frac = 0.01 + 0.05 * rng.NextDouble();
            double ml = 2.0 + 3.0 * rng.NextDouble();

            Similarity frame = rotated
                ? Similarity.RotatedUtmMillimetre
                : new Similarity("scale 1e-3, utm", 1e-3, Matrix3d.Identity, Similarity.Utm.Translation);

            DMesh3 moved = Invariance.Transformed(offRes.Mesh, frame);
            double ext = Math.Max(1e-12, Math.Max(moved.CachedBounds.Width, Math.Max(moved.CachedBounds.Height, moved.CachedBounds.Depth)));
            double d = ext * frac;
            var op = new MeshMiteredOffset {
                Mesh = moved,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml,
                MaxPieces = 150000
            };
            Assert.True(op.Compute(), $"{frame.Name}: Compute failed ({op.Status}: {op.Error})");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.True(op.RoundingClean, $"{frame.Name}: expected RoundingClean");
            AssertCleanClosedFinite(op.Result, frame.Name);

            var oracle = MiteredOffsetOracle.CheckSampledContainment(
                moved, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 150);
            Assert.True(oracle.Passed, $"{frame.Name}: oracle failed: {oracle.FailureSummary}");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void Seed1017208_MinimalChain_PipelineFuzzerInvariance_Passes()
        {
            PipelineChain chain = PipelineChain.Parse("profile 6 94 | Offset 399024 | MiteredOffset 830196");
            var mitered = new CountResultsStep();
            var failure = PipelineFuzzer.Run(chain, new PipelineOptions {
                ForcedFrame = Similarity.RotatedUtmMillimetre.Name,
                ForcedStep = "MiteredOffset",
                Steps = PipelineFuzzer.AllSteps.Select(s => s.Name == "Offset" ? new OffsetStep { RefineMissingSurface = false } : s.Name == "MiteredOffset" ? mitered : s).ToList()
            });
            Assert.Null(failure);
            Assert.True(mitered.Results >= 2, "the step skipped its input");      // (at the origin and in the frame)
        }

        // the MiteredOffset step (it skips a mesh above its size limit), with the number of its results
        sealed class CountResultsStep : PipelineStep
        {
            readonly PipelineStep inner = PipelineFuzzer.FindStep("MiteredOffset");
            public int Results;
            public override string Name => inner.Name;
            public override FuzzStepResult Run(DMesh3 m, Random rng)
            {
                FuzzStepResult r = inner.Run(m, rng);
                if (r.Mesh != null) ++Results;
                return r;
            }
        }

        [Fact]
        public void ProceduralJitteredWall_SplitPatchWithinCoplanarThreshold_SealsCornerAndPassesOracle()
        {
            var cases = new (string name, DMesh3 mesh)[] {
                ("P1_4strip_5e-6", MakeP1FourStrip()),
                ("P2_3strip_antichain_1.25e-5", MakeP2ThreeStripAntiChain()),
                ("P3_3strip_2.5e-6", MakeP3LowTilt()),
            };

            foreach (var (name, mesh) in cases) {
                var opDef = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(opDef.Compute(), $"{name} Outward def failed: {opDef.Status} {opDef.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opDef.Status);
                Assert.True(opDef.RoundingClean, $"{name} Outward def not clean");
                AssertCleanClosedFinite(opDef.Result, $"{name} Outward def");
                var orOut = MiteredOffsetOracle.CheckSampledContainment(
                    mesh, opDef.Result, MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0, isConvexInput: false, volumeSamples: 400);
                Assert.True(orOut.Passed, $"{name} Outward def oracle: {orOut.FailureSummary}");

                var opRaw = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.05,
                    MiterLimit = 4.0,
                    SafeRounding = false,
                    SimplifyFlatRegions = false
                };
                Assert.True(opRaw.Compute(), $"{name} Outward raw failed: {opRaw.Status} {opRaw.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opRaw.Status);
                Assert.NotNull(opRaw.Result);
                Assert.True(opRaw.Result.TriangleCount > 0, $"{name} Outward raw: empty result");
                Assert.True(Invariance.AllFinite(opRaw.Result), $"{name} Outward raw: non-finite");
                Assert.True(opRaw.Result.IsClosed(), $"{name} Outward raw: not closed");
                Assert.True(Invariance.Volume(opRaw.Result) > 0.0, $"{name} Outward raw: non-positive volume");
                var orRaw = MiteredOffsetOracle.CheckSampledContainment(
                    mesh, opRaw.Result, MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0, isConvexInput: false, volumeSamples: 400);
                Assert.True(orRaw.Passed, $"{name} Outward raw oracle: {orRaw.FailureSummary}");

                var opIn = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(opIn.Compute(), $"{name} Inward failed: {opIn.Status} {opIn.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opIn.Status);
                Assert.True(opIn.RoundingClean, $"{name} Inward not clean");
                AssertCleanClosedFinite(opIn.Result, $"{name} Inward");
                var orIn = MiteredOffsetOracle.CheckSampledContainment(
                    mesh, opIn.Result, MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0, isConvexInput: false, volumeSamples: 400);
                Assert.True(orIn.Passed, $"{name} Inward oracle: {orIn.FailureSummary}");

                var opDs = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = 0.03,
                    MiterLimit = 4.0
                };
                Assert.True(opDs.Compute(), $"{name} DoubleSided failed: {opDs.Status} {opDs.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opDs.Status);
                Assert.True(opDs.RoundingClean, $"{name} DoubleSided not clean");
                AssertCleanClosedFinite(opDs.Result, $"{name} DoubleSided");
                var orDs = MiteredOffsetOracle.CheckSampledContainment(
                    mesh, opDs.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.03, 4.0, isConvexInput: false, volumeSamples: 400);
                Assert.True(orDs.Passed, $"{name} DoubleSided oracle: {orDs.FailureSummary}");
            }
        }

        [Fact]
        public void ProceduralJitteredWall_SimilarityAll_InvarianceAndOracle()
        {
            DMesh3 p2 = MakeP2ThreeStripAntiChain();
            const double d = 0.05;
            const double ml = 4.0;
            double diag = Math.Max(1e-12, p2.CachedBounds.DiagonalLength);

            var baseOp = new MeshMiteredOffset {
                Mesh = new DMesh3(p2),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(baseOp.Compute() && baseOp.Status == MeshMiteredOffset.OffsetStatus.Success, baseOp.Error);
            AssertCleanClosedFinite(baseOp.Result, "P2 base");
            double baseVol = Invariance.Volume(baseOp.Result);

            foreach (Similarity frame in Similarity.All()) {
                DMesh3 xform = Invariance.Transformed(p2, frame);
                double scaledD = frame.ApplyLength(d);
                var op = new MeshMiteredOffset {
                    Mesh = xform,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = scaledD,
                    MiterLimit = ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                    $"P2 ({frame.Name}): {op.Status} {op.Error}");
                Assert.True(op.RoundingClean, $"P2 ({frame.Name}): RoundingClean expected");
                AssertCleanClosedFinite(op.Result, $"P2 ({frame.Name})");

                DMesh3 back = Invariance.MappedBack(op.Result, frame);
                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    p2, back, MeshMiteredOffset.OffsetModes.Outward, d, ml, isConvexInput: false, volumeSamples: 400);
                Assert.True(cont.Passed, $"P2 ({frame.Name}): oracle failed: {cont.FailureSummary}");

                double backVol = Invariance.Volume(back);
                double relVolDiff = Math.Abs(backVol - baseVol) / Math.Max(1e-12, baseVol);
                Assert.True(relVolDiff < 1e-4, $"P2 ({frame.Name}): relVolDiff={relVolDiff:E3}");

                double vertDist = Invariance.VertexDistance(baseOp.Result, back);
                double distTol = Math.Max(1e-5, 64.0 * frame.DistanceResolution(diag));
                Assert.True(vertDist <= distTol,
                    $"P2 ({frame.Name}): VertexDistance={vertDist:E3} > {distTol:E3}");

                if (frame.IsExact)
                    Assert.Equal("", Invariance.Difference(baseOp.Result, back));
            }
        }

        [Fact]
        public void ProceduralJitteredWall_DeterminismPermutationAndReuse()
        {
            DMesh3[] suite = { MakeP1FourStrip(), MakeP2ThreeStripAntiChain(), MakeP3LowTilt() };
            var freshHashes = new string[suite.Length];

            // Repeat determinism + fresh instance hashes
            for (int i = 0; i < suite.Length; ++i) {
                var opA = new MeshMiteredOffset {
                    Mesh = new DMesh3(suite[i]),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(opA.Compute() && opA.Status == MeshMiteredOffset.OffsetStatus.Success, opA.Error);
                string hA = ComputeMeshSha256(opA.Result);
                freshHashes[i] = hA;

                var opB = new MeshMiteredOffset {
                    Mesh = new DMesh3(suite[i]),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(opB.Compute() && opB.Status == MeshMiteredOffset.OffsetStatus.Success, opB.Error);
                Assert.Equal(hA, ComputeMeshSha256(opB.Result));
            }

            // Instance reuse across P1 -> P2 -> P3 matches fresh instances bit-for-bit
            var reused = new MeshMiteredOffset {
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 4.0
            };
            for (int i = 0; i < suite.Length; ++i) {
                reused.Mesh = new DMesh3(suite[i]);
                Assert.True(reused.Compute() && reused.Status == MeshMiteredOffset.OffsetStatus.Success, reused.Error);
                AssertCleanClosedFinite(reused.Result, $"reuse[{i}]");
                Assert.Equal(freshHashes[i], ComputeMeshSha256(reused.Result));
            }

            // Serial vs parallel determinism + input permutation invariance on P2
            DMesh3 p2 = suite[1];
            var parOp = new MeshMiteredOffset {
                Mesh = new DMesh3(p2),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 4.0
            };
            Assert.True(parOp.Compute() && parOp.Status == MeshMiteredOffset.OffsetStatus.Success, parOp.Error);

            bool prevSerial = gParallel.SerialOnThisThread;
            DMesh3 serResult;
            try {
                gParallel.SerialOnThisThread = true;
                var serOp = new MeshMiteredOffset {
                    Mesh = new DMesh3(p2),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(serOp.Compute() && serOp.Status == MeshMiteredOffset.OffsetStatus.Success, serOp.Error);
                serResult = serOp.Result;
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.Equal("", Invariance.Difference(parOp.Result, serResult));

            double baseVol = Invariance.Volume(parOp.Result);
            foreach (int seed in new[] { 11, 47 }) {
                DMesh3 perm = Invariance.Permuted(p2, seed);
                var permOp = new MeshMiteredOffset {
                    Mesh = perm,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(permOp.Compute() && permOp.Status == MeshMiteredOffset.OffsetStatus.Success, permOp.Error);
                AssertCleanClosedFinite(permOp.Result, $"P2 perm seed={seed}");
                Assert.True(Math.Abs(Invariance.Volume(permOp.Result) - baseVol) < 1e-4, $"P2 seed={seed} vol drift");
                Assert.True(Invariance.VertexDistance(parOp.Result, permOp.Result) < 1e-4, $"P2 seed={seed} vertex drift");
                var permOracle = MiteredOffsetOracle.CheckSampledContainment(
                    p2, permOp.Result, MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0, isConvexInput: false, volumeSamples: 400);
                Assert.True(permOracle.Passed, $"P2 seed={seed} oracle: {permOracle.FailureSummary}");
            }
        }

        [Fact]
        public void DisconnectedCoplanarFaces_SlitTentAndPinchedRidge_CleanAndPassOracle()
        {
            // M2 geometric check: disconnected T0 and T3 with identical (0,0,1) normal separated across a tent
            // share vertex v in one umbrella; is_same_offset_plane deduplicates them so no spurious corner forms.
            DMesh3 slitTent = MakeDisconnectedCoplanarSlitTent();
            var slitOp = new MeshMiteredOffset {
                Mesh = new DMesh3(slitTent),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.04,
                MiterLimit = 4.0
            };
            MiteredOffsetProvenance.ProvenanceReport prov = MiteredOffsetProvenance.ComputeWithProvenance(slitOp, out bool slitOk);
            Assert.True(slitOk && slitOp.Status == MeshMiteredOffset.OffsetStatus.Success, slitOp.Error);
            AssertCleanClosedFinite(slitOp.Result, "DisconnectedCoplanarSlitTent");
            Assert.Equal(0, prov.CornerPolyCount);
            var slitOracle = MiteredOffsetOracle.CheckSampledContainment(
                slitTent, slitOp.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.04, 4.0, isConvexInput: false, volumeSamples: 400);
            Assert.True(slitOracle.Passed, $"SlitTent oracle: {slitOracle.FailureSummary}");

            // Closed watertight equivalent: West and East top wings on z=1 are disconnected coplanar patches meeting at v=(1,1,1).
            DMesh3 ridgeBox = MakePinchedRidgeBox();
            var ridgeOp = new MeshMiteredOffset {
                Mesh = new DMesh3(ridgeBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 4.0
            };
            Assert.True(ridgeOp.Compute() && ridgeOp.Status == MeshMiteredOffset.OffsetStatus.Success, ridgeOp.Error);
            Assert.True(ridgeOp.RoundingClean, "PinchedRidgeBox expected RoundingClean");
            AssertCleanClosedFinite(ridgeOp.Result, "PinchedRidgeBox");
            var ridgeOracle = MiteredOffsetOracle.CheckSampledContainment(
                ridgeBox, ridgeOp.Result, MeshMiteredOffset.OffsetModes.Outward, 0.05, 4.0, isConvexInput: false, volumeSamples: 400);
            Assert.True(ridgeOracle.Passed, $"PinchedRidgeBox oracle: {ridgeOracle.FailureSummary}");
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeededSolid24_Scale1e3Utm_Outward_FixesMasterZeroDAndPassesOracle(bool rotated)
        {
            DMesh3 solid = MiteredOffsetProvenance.BuildSeededSolid(24, out double dBase);
            Similarity frame = rotated
                ? Similarity.RotatedUtmMillimetre
                : new Similarity("scale 1e-3, utm", 1e-3, Matrix3d.Identity, Similarity.Utm.Translation);

            DMesh3 moved = Invariance.Transformed(solid, frame);
            double d = frame.ApplyLength(dBase);
            var op = new MeshMiteredOffset {
                Mesh = moved,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 4.0
            };
            Assert.True(op.Compute(), $"SeededSolid(24) {frame.Name}: {op.Status} {op.Error}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.True(op.RoundingClean, $"SeededSolid(24) {frame.Name}: expected RoundingClean");
            AssertCleanClosedFinite(op.Result, $"SeededSolid(24) {frame.Name}");

            var oracle = MiteredOffsetOracle.CheckSampledContainment(
                moved, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, isConvexInput: false, volumeSamples: 150);
            Assert.True(oracle.Passed, $"SeededSolid(24) {frame.Name} oracle: {oracle.FailureSummary}");
        }
    }
}
