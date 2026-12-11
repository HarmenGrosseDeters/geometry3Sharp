// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression, correctness, invariance, determinism, reuse, and mutant-killing tests
    /// for #2363 residual (SeededSolid(24) Inward 0.5*d in rotated, scale 1e-3, UTM frame):
    /// evaluating same-hemisphere manifold edge dihedral orientation from canonical patch normals
    /// rather than raw mesh vertices so Stage 1 normal canonicalization and Stage 2a extrusion agree.
    /// Uses public APIs only so tools/new_tests_on_base.py compiles and runs this file against origin/master.
    /// </summary>
    public class MeshMiteredOffsetTests_CanonicalEdgeOrient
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

        // 4-strip boxes whose seam strips (1, 2) bend opposite to the canonical patch normals:
        // Negative slopes: raw seam flips relative to canonical +n across adjacent patches (used to check Outward/DoubleSided cleanliness and oracle).
        static DMesh3 MakeFourStripFlipOutwardBox() =>
            MakeJitteredWallBox(
                new[] { 0.48, 0.02, 0.02, 0.48 },
                new[] { -1.9e-5, 0.0, -2.1e-5, -0.2e-5 });

        // Positive slopes: raw seam flips relative to canonical -n across adjacent patches (used to check Inward cleanliness and oracle).
        static DMesh3 MakeFourStripFlipInwardBox() =>
            MakeJitteredWallBox(
                new[] { 0.48, 0.02, 0.02, 0.48 },
                new[] { 1.9e-5, 0.0, 2.1e-5, 0.2e-5 });

        // 6-strip boxes where |canon_A - canon_B| ~ 3.18e-5 rad satisfies canDot < CoplanarDotThreshold while reversing
        // the raw seam sign (used for invariance, permutation, and determinism checks; SeededSolid24 fails on base and kills M1):
        static DMesh3 MakeSixStripFlipOutwardBox() =>
            MakeJitteredWallBox(
                new[] { 0.05, 0.50, 0.05, 0.01, 0.01, 0.38 },
                new[] { -1.9e-5, -3.8e-5, -1.9e-5, 0.0, -2.1e-5, -0.2e-5 });

        static DMesh3 MakeSixStripFlipInwardBox() =>
            MakeJitteredWallBox(
                new[] { 0.05, 0.50, 0.05, 0.01, 0.01, 0.38 },
                new[] { 1.9e-5, 3.8e-5, 1.9e-5, 0.0, 2.1e-5, 0.2e-5 });

        static DMesh3 MakeOpenRazorFold180(bool rotated)
        {
            // Two coplanar opposite-facing triangles sharing edge (0,1), forming an exact 180-degree razor fold.
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = m.AppendVertex(new Vector3d(0.25, 1.0, 0.0));
            int v3 = m.AppendVertex(new Vector3d(0.75, 1.0, 0.0));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v1, v0, v3);
            if (!rotated)
                return m;

            var rot = Matrix3d.AxisAngleD(new Vector3d(1.0, 1.0, 1.0).Normalized, 23.0);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, rot * m.GetVertex(vid));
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
        public void SeededSolid24_RotatedScale1e3Utm_Inward_SucceedsCleanlyAndPassesOracle()
        {
            DMesh3 solid = MiteredOffsetProvenance.BuildSeededSolid(24, out double dBase);
            double dIdent = 0.5 * dBase;

            var baseOp = new MeshMiteredOffset {
                Mesh = new DMesh3(solid),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = dIdent
            };
            Assert.True(baseOp.Compute() && baseOp.Status == MeshMiteredOffset.OffsetStatus.Success, baseOp.Error);
            double baseVol = Invariance.Volume(baseOp.Result);

            Similarity frame = Similarity.RotatedUtmMillimetre;
            DMesh3 moved = Invariance.Transformed(solid, frame);
            double dMoved = frame.ApplyLength(dIdent);

            var op = new MeshMiteredOffset {
                Mesh = moved,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = dMoved
            };
            Assert.True(op.Compute(), $"{frame.Name} Inward 0.5*d failed ({op.Status}: {op.Error})");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.True(op.RoundingClean, $"{frame.Name} Inward 0.5*d expected RoundingClean");
            AssertCleanClosedFinite(op.Result, $"SeededSolid24 {frame.Name} Inward 0.5*d");

            DMesh3 back = Invariance.MappedBack(op.Result, frame);
            double backVol = Invariance.Volume(back);
            double relVolDiff = Math.Abs(backVol - baseVol) / Math.Max(1e-12, baseVol);
            Assert.True(relVolDiff < 1e-4, $"SeededSolid24 Inward vol drift {relVolDiff:E3}");

            var oracle = MiteredOffsetOracle.CheckSampledContainment(
                solid, back, MeshMiteredOffset.OffsetModes.Inward, dIdent, op.MiterLimit, isConvexInput: false, volumeSamples: 100);
            Assert.True(oracle.Passed, $"SeededSolid24 {frame.Name} Inward oracle failed: {oracle.FailureSummary}");
        }

        [Fact]
        public void ProceduralDihedralSignFlip_InwardOutwardDoubleSided_SealsGapAndPassesOracle()
        {
            var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double dist)[] {
                ("4strip_out", MakeFourStripFlipOutwardBox(), MeshMiteredOffset.OffsetModes.Outward, 0.05),
                ("4strip_in", MakeFourStripFlipInwardBox(), MeshMiteredOffset.OffsetModes.Inward, 0.05),
                ("4strip_ds", MakeFourStripFlipOutwardBox(), MeshMiteredOffset.OffsetModes.DoubleSided, 0.03),
                ("6strip_out", MakeSixStripFlipOutwardBox(), MeshMiteredOffset.OffsetModes.Outward, 0.05),
                ("6strip_in", MakeSixStripFlipInwardBox(), MeshMiteredOffset.OffsetModes.Inward, 0.05),
                ("6strip_ds", MakeSixStripFlipInwardBox(), MeshMiteredOffset.OffsetModes.DoubleSided, 0.03),
            };

            foreach (var (name, mesh, mode, dist) in cases) {
                var opDef = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = dist,
                    MiterLimit = 4.0
                };
                Assert.True(opDef.Compute(), $"{name} def failed: {opDef.Status} {opDef.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opDef.Status);
                Assert.True(opDef.RoundingClean, $"{name} def not clean");
                AssertCleanClosedFinite(opDef.Result, $"{name} def");
                var orDef = MiteredOffsetOracle.CheckSampledContainment(
                    mesh, opDef.Result, mode, dist, 4.0, isConvexInput: false, volumeSamples: 250);
                Assert.True(orDef.Passed, $"{name} def oracle: {orDef.FailureSummary}");

                var opRaw = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = dist,
                    MiterLimit = 4.0,
                    SafeRounding = false,
                    SimplifyFlatRegions = false
                };
                Assert.True(opRaw.Compute(), $"{name} raw failed: {opRaw.Status} {opRaw.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opRaw.Status);
                Assert.NotNull(opRaw.Result);
                Assert.True(opRaw.Result.TriangleCount > 0, $"{name} raw: empty result");
                Assert.True(Invariance.AllFinite(opRaw.Result), $"{name} raw: non-finite");
                Assert.True(opRaw.Result.IsClosed(), $"{name} raw: not closed");
                Assert.True(Invariance.Volume(opRaw.Result) > 0.0, $"{name} raw: non-positive volume");
                var orRaw = MiteredOffsetOracle.CheckSampledContainment(
                    mesh, opRaw.Result, mode, dist, 4.0, isConvexInput: false, volumeSamples: 250);
                Assert.True(orRaw.Passed, $"{name} raw oracle: {orRaw.FailureSummary}");
            }
        }

        [Fact]
        public void ProceduralDihedralSignFlip_SimilarityAll_InvarianceAndOracle()
        {
            DMesh3 box = MakeSixStripFlipInwardBox();
            const double d = 0.05;
            const double ml = 4.0;
            double diag = Math.Max(1e-12, box.CachedBounds.DiagonalLength);

            var baseOp = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = d,
                MiterLimit = ml
            };
            Assert.True(baseOp.Compute() && baseOp.Status == MeshMiteredOffset.OffsetStatus.Success, baseOp.Error);
            AssertCleanClosedFinite(baseOp.Result, "6strip base");
            double baseVol = Invariance.Volume(baseOp.Result);

            foreach (Similarity frame in Similarity.All()) {
                DMesh3 xform = Invariance.Transformed(box, frame);
                double scaledD = frame.ApplyLength(d);
                var op = new MeshMiteredOffset {
                    Mesh = xform,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = scaledD,
                    MiterLimit = ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                    $"6strip ({frame.Name}): {op.Status} {op.Error}");
                Assert.True(op.RoundingClean, $"6strip ({frame.Name}): RoundingClean expected");
                AssertCleanClosedFinite(op.Result, $"6strip ({frame.Name})");

                DMesh3 back = Invariance.MappedBack(op.Result, frame);
                var cont = MiteredOffsetOracle.CheckSampledContainment(
                    box, back, MeshMiteredOffset.OffsetModes.Inward, d, ml, isConvexInput: false, volumeSamples: 250);
                Assert.True(cont.Passed, $"6strip ({frame.Name}): oracle failed: {cont.FailureSummary}");

                double backVol = Invariance.Volume(back);
                double relVolDiff = Math.Abs(backVol - baseVol) / Math.Max(1e-12, baseVol);
                Assert.True(relVolDiff < 1e-4, $"6strip ({frame.Name}): relVolDiff={relVolDiff:E3}");

                double vertDist = Invariance.VertexDistance(baseOp.Result, back);
                double distTol = Math.Max(1e-5, 64.0 * frame.DistanceResolution(diag));
                Assert.True(vertDist <= distTol,
                    $"6strip ({frame.Name}): VertexDistance={vertDist:E3} > {distTol:E3}");

                if (frame.IsExact && !frame.IsRotated && frame.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(baseOp.Result, back));
            }
        }

        [Fact]
        public void ProceduralDihedralSignFlip_DeterminismPermutationAndReuse()
        {
            DMesh3[] suite = {
                MakeFourStripFlipOutwardBox(),
                MakeSixStripFlipInwardBox()
            };
            var modes = new[] {
                MeshMiteredOffset.OffsetModes.Outward,
                MeshMiteredOffset.OffsetModes.Inward
            };
            var freshHashes = new string[suite.Length];

            for (int i = 0; i < suite.Length; ++i) {
                var opA = new MeshMiteredOffset {
                    Mesh = new DMesh3(suite[i]),
                    Mode = modes[i],
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(opA.Compute() && opA.Status == MeshMiteredOffset.OffsetStatus.Success, opA.Error);
                string hA = ComputeMeshSha256(opA.Result);
                freshHashes[i] = hA;

                var opB = new MeshMiteredOffset {
                    Mesh = new DMesh3(suite[i]),
                    Mode = modes[i],
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(opB.Compute() && opB.Status == MeshMiteredOffset.OffsetStatus.Success, opB.Error);
                Assert.Equal(hA, ComputeMeshSha256(opB.Result));
            }

            var reused = new MeshMiteredOffset {
                Distance = 0.05,
                MiterLimit = 4.0
            };
            for (int i = 0; i < suite.Length; ++i) {
                reused.Mesh = new DMesh3(suite[i]);
                reused.Mode = modes[i];
                Assert.True(reused.Compute() && reused.Status == MeshMiteredOffset.OffsetStatus.Success, reused.Error);
                AssertCleanClosedFinite(reused.Result, $"reuse[{i}]");
                Assert.Equal(freshHashes[i], ComputeMeshSha256(reused.Result));
            }

            DMesh3 target = suite[1];
            var parOp = new MeshMiteredOffset {
                Mesh = new DMesh3(target),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.05,
                MiterLimit = 4.0
            };
            Assert.True(parOp.Compute() && parOp.Status == MeshMiteredOffset.OffsetStatus.Success, parOp.Error);

            bool prevSerial = gParallel.SerialOnThisThread;
            DMesh3 serResult;
            try {
                gParallel.SerialOnThisThread = true;
                var serOp = new MeshMiteredOffset {
                    Mesh = new DMesh3(target),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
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
            foreach (int seed in new[] { 13, 29 }) {
                DMesh3 perm = Invariance.Permuted(target, seed);
                var permOp = new MeshMiteredOffset {
                    Mesh = perm,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(permOp.Compute() && permOp.Status == MeshMiteredOffset.OffsetStatus.Success, permOp.Error);
                AssertCleanClosedFinite(permOp.Result, $"6strip perm seed={seed}");
                Assert.True(Math.Abs(Invariance.Volume(permOp.Result) - baseVol) / baseVol < 1e-4, $"seed={seed} vol drift");
                Assert.True(Invariance.VertexDistance(parOp.Result, permOp.Result) < 1e-4, $"seed={seed} vertex drift");
                var permOracle = MiteredOffsetOracle.CheckSampledContainment(
                    target, permOp.Result, MeshMiteredOffset.OffsetModes.Inward, 0.05, 4.0, isConvexInput: false, volumeSamples: 250);
                Assert.True(permOracle.Passed, $"seed={seed} oracle: {permOracle.FailureSummary}");
            }
        }

        [Fact]
        public void RotatedRazorFold_Exact180Deg_DoubleSided_SucceedsCleanlyAndPassesOracle()
        {
            foreach (bool rotated in new[] { false, true }) {
                DMesh3 m = MakeOpenRazorFold180(rotated);
                var op = new MeshMiteredOffset {
                    Mesh = m,
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = 0.05,
                    MiterLimit = 4.0
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"rot={rotated}: {op.Error}");
                Assert.True(op.RoundingClean, $"rot={rotated}: expected RoundingClean");
                AssertCleanClosedFinite(op.Result, $"RazorFold rot={rotated}");
                var oracle = MiteredOffsetOracle.CheckSampledContainment(
                    m, op.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0, isConvexInput: false, volumeSamples: 250);
                Assert.True(oracle.Passed, $"RazorFold rot={rotated} oracle: {oracle.FailureSummary}");
            }
        }
    }
}
