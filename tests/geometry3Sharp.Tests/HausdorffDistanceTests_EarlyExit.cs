// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #2226 B1: MeshHausdorffDistance.StopAboveLowerBound early exit and shared reference AABB tree
    /// across MeshRobustRepair.SimplifyWithin certification and retries.
    /// Class name matches stryker-mesh-hausdorff's test-case-filter (HausdorffDistanceTests).
    /// </summary>
    public class HausdorffDistanceTests_EarlyExit
    {
        static DMesh3 Sphere(double radius, int edgeVerts, Vector3d shift)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
            if (shift != Vector3d.Zero)
                MeshTransforms.Translate(m, shift);
            return m;
        }

        // Builds a pair (coarseA, denseB) where every vertex of coarseA lies on denseB (vertex distance == 0),
        // a wavy grid creates non-zero-error triangles, and a localized pit inside the central coarse quad is
        // placed off-center at (pitX, pitY) so batch-1's diagonal midpoint (0.5, 0.5) hits the pit flank
        // (> cutoff) while the true pit bottom (full.LowerBound) stays strictly deeper than early.LowerBound,
        // ensuring stuck = Math.Max(stuck, batchTop) is required for a sound UpperBound.
        static void BuildMidpointSpikePair(out DMesh3 coarseA, out DMesh3 denseB, double pitDepth = 0.25, double pitX = 0.44, double pitY = 0.44)
        {
            const int N = 24;
            denseB = new DMesh3();
            int[,] vb = new int[N + 1, N + 1];
            for (int j = 0; j <= N; ++j)
                for (int i = 0; i <= N; ++i) {
                    double x = (double)i / N;
                    double y = (double)j / N;
                    double z = 0.02 * Math.Sin(2 * Math.PI * x) * Math.Sin(2 * Math.PI * y);
                    double dx = x - pitX, dy = y - pitY;
                    double r2 = dx * dx + dy * dy;
                    if (r2 < 0.015)
                        z -= pitDepth * Math.Cos(0.5 * Math.PI * Math.Sqrt(r2 / 0.015));
                    vb[i, j] = denseB.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j < N; ++j)
                for (int i = 0; i < N; ++i) {
                    denseB.AppendTriangle(vb[i, j], vb[i + 1, j], vb[i + 1, j + 1]);
                    denseB.AppendTriangle(vb[i, j], vb[i + 1, j + 1], vb[i, j + 1]);
                }

            // Coarse 3x3 grid over [0,1]^2 with vertices at 0, 8/24, 16/24, 24/24 so every vertex coincides with denseB
            // (vertex dist == 0) while the pit center (0.5, 0.5) lies strictly inside the central coarse quad.
            coarseA = new DMesh3();
            int[] idx = { 0, 8, 16, 24 };
            int[,] v3 = new int[4, 4];
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i)
                    v3[i, j] = coarseA.AppendVertex(denseB.GetVertex(vb[idx[i], idx[j]]));
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    coarseA.AppendTriangle(v3[i, j], v3[i + 1, j], v3[i + 1, j + 1]);
                    coarseA.AppendTriangle(v3[i, j], v3[i + 1, j + 1], v3[i, j + 1]);
                }
        }

        [Fact]
        public void StopAboveLowerBound_VertexExceedsBound_StopsAtZeroSubdivisionsWithValidBounds()
        {
            DMesh3 a = Sphere(1.0, 10, new Vector3d(0.2, 0, 0));
            DMesh3 b = Sphere(1.0, 10, Vector3d.Zero);

            var full = new MeshHausdorffDistance(a, b) { Symmetric = false, Tolerance = 1e-4 };
            Assert.True(full.Compute());
            Assert.True(full.Converged);
            Assert.True(full.LowerBound > 0.15);

            var early = new MeshHausdorffDistance(a, b) { Symmetric = false, Tolerance = 1e-4, StopAboveLowerBound = 0.05 };
            Assert.True(early.Compute());
            Assert.False(early.Converged);
            Assert.Equal(0, early.Subdivisions);
            Assert.True(early.LowerBound > 0.05);
            Assert.True(early.LowerBound <= full.UpperBound);
            Assert.Equal(double.MaxValue, early.UpperBound);
        }

        [Fact]
        public void StopAboveLowerBound_MidpointExceedsBound_StopsEarlyWithFewerSubdivisionsAndValidUpper()
        {
            BuildMidpointSpikePair(out DMesh3 coarseA, out DMesh3 denseB, pitDepth: 0.25);

            // Confirm vertices of coarseA all lie on denseB (dist == 0), so early exit cannot fire at vertex pass
            var treeB = new DMeshAABBTree3(denseB, true);
            foreach (int vid in coarseA.VertexIndices()) {
                treeB.FindNearestTriangle(coarseA.GetVertex(vid), out double d2);
                Assert.True(d2 < 1e-24);
            }

            var full = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, SpatialB = treeB, Tolerance = 1e-5 };
            Assert.True(full.Compute());
            Assert.True(full.Converged);
            Assert.True(full.LowerBound > 0.10, $"expected midpoint distance > 0.10, got {full.LowerBound}");
            Assert.True(full.Subdivisions > 20, $"expected many subdivisions without early exit, got {full.Subdivisions}");

            double cutoff = 0.05;
            var early = new MeshHausdorffDistance(coarseA, denseB) {
                Symmetric = false,
                SpatialB = treeB,
                Tolerance = 1e-5,
                StopAboveLowerBound = cutoff
            };
            Assert.True(early.Compute());
            Assert.False(early.Converged);
            Assert.True(early.Subdivisions > 0, "must enter refinement because all input vertices are on B");
            Assert.True(early.Subdivisions < full.Subdivisions,
                $"expected early exit to stop in fewer subdivisions ({early.Subdivisions} vs {full.Subdivisions})");
            Assert.True(early.LowerBound > cutoff);
            Assert.True(early.LowerBound < full.LowerBound * 0.9,
                $"test setup: batch-1 lower {early.LowerBound} should stay strictly below true peak {full.LowerBound} so batchTop is needed for UpperBound");
            Assert.True(early.LowerBound <= full.UpperBound);
            Assert.True(early.UpperBound >= full.LowerBound,
                $"early UpperBound {early.UpperBound} must still bound true distance >= {full.LowerBound}");
            Assert.True(early.UpperBound < double.MaxValue, "batch early-exit keeps a finite valid upper bound");
        }

        [Fact]
        public void StopAboveLowerBound_WhenNotExceeded_MatchesFullRunBitForBit()
        {
            BuildMidpointSpikePair(out DMesh3 coarseA, out DMesh3 denseB, pitDepth: 0.25);
            var treeB = new DMeshAABBTree3(denseB, true);

            var full = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, SpatialB = treeB, Tolerance = 1e-3 };
            Assert.True(full.Compute());
            Assert.True(full.Converged);

            // Above UpperBound: identical bit-for-bit
            var high = new MeshHausdorffDistance(coarseA, denseB) {
                Symmetric = false,
                SpatialB = treeB,
                Tolerance = 1e-3,
                StopAboveLowerBound = full.UpperBound + 0.1
            };
            Assert.True(high.Compute());
            Assert.True(high.Converged);
            Assert.Equal(full.Subdivisions, high.Subdivisions);
            Assert.Equal(BitConverter.DoubleToInt64Bits(full.LowerBound), BitConverter.DoubleToInt64Bits(high.LowerBound));
            Assert.Equal(BitConverter.DoubleToInt64Bits(full.UpperBound), BitConverter.DoubleToInt64Bits(high.UpperBound));
            Assert.Equal(full.WorstPoint, high.WorstPoint);

            // Exact boundary == full.LowerBound: LowerBound is never strictly greater, so must still converge
            var atBound = new MeshHausdorffDistance(coarseA, denseB) {
                Symmetric = false,
                SpatialB = treeB,
                Tolerance = 1e-3,
                StopAboveLowerBound = full.LowerBound
            };
            Assert.True(atBound.Compute());
            Assert.True(atBound.Converged);
            Assert.Equal(BitConverter.DoubleToInt64Bits(full.LowerBound), BitConverter.DoubleToInt64Bits(atBound.LowerBound));
            Assert.Equal(BitConverter.DoubleToInt64Bits(full.UpperBound), BitConverter.DoubleToInt64Bits(atBound.UpperBound));
        }

        [Fact]
        public void StopAboveLowerBound_Symmetric_FirstAndSecondDirectionEarlyExit()
        {
            BuildMidpointSpikePair(out DMesh3 coarseA, out DMesh3 denseB, pitDepth: 0.25);

            // Direction A -> B has distance ~0.25 (pit), direction B -> A also sees the pit.
            // 1. Symmetric where A -> B triggers early exit: skips B -> A, sets UpperBound = MaxValue.
            var oneSidedAb = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, Tolerance = 1e-4, StopAboveLowerBound = 0.05 };
            Assert.True(oneSidedAb.Compute());
            var sym1 = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = true, Tolerance = 1e-4, StopAboveLowerBound = 0.05 };
            Assert.True(sym1.Compute());
            Assert.False(sym1.Converged);
            Assert.False(sym1.WorstPointOnB);
            Assert.Equal(oneSidedAb.Subdivisions, sym1.Subdivisions);
            Assert.True(sym1.LowerBound > 0.05);
            Assert.Equal(double.MaxValue, sym1.UpperBound);

            // 2. Asymmetric pair: A is a subset of B (h(A, B) == 0), while B extends 0.5 past A (h(B, A) == 0.5).
            //    Direction A -> B finishes below cutoff, then direction B -> A triggers early exit!
            DMesh3 smallBox = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.2, 0.2, 0.2)) }.Generate().MakeDMesh();
            DMesh3 twoBoxes = new DMesh3(smallBox);
            MeshEditor.Append(twoBoxes, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(1.0, 0, 0), new Vector3d(0.2, 0.2, 0.2)) }.Generate().MakeDMesh());

            var sym2 = new MeshHausdorffDistance(smallBox, twoBoxes) { Symmetric = true, Tolerance = 1e-4, StopAboveLowerBound = 0.2 };
            Assert.True(sym2.Compute());
            Assert.False(sym2.Converged);
            Assert.True(sym2.WorstPointOnB);
            Assert.True(sym2.LowerBound > 0.2);
            Assert.Equal(double.MaxValue, sym2.UpperBound);
        }

        [Fact]
        public void StopAboveLowerBound_SimilarityAll_ExtremeScales_Determinism_AndReuse()
        {
            BuildMidpointSpikePair(out DMesh3 coarseA, out DMesh3 denseB, pitDepth: 0.25);
            const double cutoff = 0.05;

            var refHd = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, Tolerance = 1e-4, StopAboveLowerBound = cutoff };
            Assert.True(refHd.Compute());
            Assert.False(refHd.Converged);
            Assert.True(refHd.LowerBound > cutoff);

            // Serial == parallel bit-for-bit
            MeshHausdorffDistance serHd;
            try {
                gParallel.SerialOnThisThread = true;
                serHd = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, Tolerance = 1e-4, StopAboveLowerBound = cutoff };
                Assert.True(serHd.Compute());
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.Equal(refHd.Subdivisions, serHd.Subdivisions);
            Assert.Equal(BitConverter.DoubleToInt64Bits(refHd.LowerBound), BitConverter.DoubleToInt64Bits(serHd.LowerBound));
            Assert.Equal(BitConverter.DoubleToInt64Bits(refHd.UpperBound), BitConverter.DoubleToInt64Bits(serHd.UpperBound));

            // Reuse: toggle StopAboveLowerBound off and back on using the same instance
            refHd.StopAboveLowerBound = 0;
            Assert.True(refHd.Compute());
            Assert.True(refHd.Converged);
            double fullLo = refHd.LowerBound, fullUp = refHd.UpperBound;
            refHd.StopAboveLowerBound = cutoff;
            Assert.True(refHd.Compute());
            Assert.False(refHd.Converged);
            Assert.Equal(serHd.Subdivisions, refHd.Subdivisions);
            Assert.Equal(BitConverter.DoubleToInt64Bits(serHd.LowerBound), BitConverter.DoubleToInt64Bits(refHd.LowerBound));
            Assert.Equal(BitConverter.DoubleToInt64Bits(serHd.UpperBound), BitConverter.DoubleToInt64Bits(refHd.UpperBound));

            // Similarity.All()
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 aT = Invariance.Transformed(coarseA, sim);
                DMesh3 bT = Invariance.Transformed(denseB, sim);
                var hd = new MeshHausdorffDistance(aT, bT) {
                    Symmetric = false,
                    Tolerance = 1e-4 * sim.Scale,
                    StopAboveLowerBound = cutoff * sim.Scale
                };
                Assert.True(hd.Compute(), sim.Name);
                Assert.False(hd.Converged, sim.Name);
                Assert.True(hd.LowerBound > cutoff * sim.Scale, sim.Name);
                Assert.True(hd.UpperBound >= fullLo * sim.Scale * 0.99, sim.Name);
                if (sim.IsExact) {
                    Assert.Equal(serHd.Subdivisions, hd.Subdivisions);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(serHd.LowerBound * sim.Scale), BitConverter.DoubleToInt64Bits(hd.LowerBound));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(serHd.UpperBound * sim.Scale), BitConverter.DoubleToInt64Bits(hd.UpperBound));
                }
            }

            // Extreme scales (e != 0, exercises scaled compute path + scale_lower_back)
            foreach (double scale in new[] { Math.Pow(2, 80), Math.Pow(2, -80) }) {
                DMesh3 aS = new DMesh3(coarseA), bS = new DMesh3(denseB);
                MeshTransforms.Scale(aS, scale);
                MeshTransforms.Scale(bS, scale);
                var hd = new MeshHausdorffDistance(aS, bS) {
                    Symmetric = false,
                    Tolerance = 1e-4 * scale,
                    StopAboveLowerBound = cutoff * scale
                };
                Assert.True(hd.Compute(), $"scale {scale}");
                Assert.False(hd.Converged, $"scale {scale}");
                Assert.True(hd.LowerBound > cutoff * scale, $"scale {scale}");
                Assert.True(hd.LowerBound <= fullUp * scale * (1 + 1e-12), $"scale {scale}");
                Assert.True(hd.UpperBound >= fullLo * scale * (1 - 1e-12), $"scale {scale}");
            }
        }

        [Fact]
        public void SimplifyWithin_SharedRawTree_PassAndRetry_CleanCertifiedAndDeterministic()
        {
            // Pure algebraic wavy closed sphere wrapped by MeshAlphaWrap (no Sin/Cos, so bit-identical across net10.0, net48, Windows and Linux),
            // then simplified via SimplifyWithin.
            DMesh3 sphere = Sphere(1.0, 12, Vector3d.Zero);
            foreach (int vid in sphere.VertexIndices().ToArray()) {
                Vector3d p = sphere.GetVertex(vid);
                double bump = 0.18 * (p.x * p.x - p.y * p.y) * (p.z + 0.35) + 0.08 * p.x * p.y * p.z;
                sphere.SetVertex(vid, p * (1.0 + bump));
            }
            var wrap = new MeshAlphaWrap(sphere) { RelativeAlpha = 40, RelativeOffset = 400 };
            Assert.True(wrap.Compute());
            DMesh3 raw = wrap.Result;
            double maxDist = 0.5 * wrap.UsedOffset;

            int sub1, sub2;
            DMesh3 s1 = MeshRobustRepair.SimplifyWithin(raw, maxDist, maxDist, true, () => false, out sub1);
            Assert.NotNull(s1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s1, true));
            Assert.True(s1.IsClosed());
            Assert.True(s1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(s1));

            // Certified within maxDist
            var verify = new MeshHausdorffDistance(s1, raw) { Symmetric = false, Tolerance = 0.01 * maxDist, PatchBound = true };
            Assert.True(verify.Compute());
            Assert.True(verify.UpperBound <= maxDist, $"UpperBound {verify.UpperBound} > {maxDist}");

            // Determinism: repeated run and serial run are bit-for-bit identical
            DMesh3 s2 = MeshRobustRepair.SimplifyWithin(raw, maxDist, maxDist, true, () => false, out sub2);
            Assert.NotNull(s2);
            Assert.Equal(sub1, sub2);
            AssertMeshesBitIdentical(s1, s2);
            int subSer;
            DMesh3 sSer;
            try {
                gParallel.SerialOnThisThread = true;
                sSer = MeshRobustRepair.SimplifyWithin(raw, maxDist, maxDist, true, () => false, out subSer);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.NotNull(sSer);
            Assert.Equal(sub1, subSer);
            AssertMeshesBitIdentical(s1, sSer);

            // Tighter maxDistance than quadricDistance forces pass 1 to fail certification (triggering early exit
            // + retrySampled sharing rawTree) and still produces a clean, certified, deterministic result.
            int subRetry, subRetry1Thread;
            double tightMax = 0.25 * maxDist;
            var phasesRetry = new System.Collections.Generic.Dictionary<string, long>();
            DMesh3 sRetry = MeshRobustRepair.SimplifyWithin(raw, maxDist, tightMax, true, () => false, out subRetry,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phasesRetry);
            Assert.NotNull(sRetry);
            Assert.True(phasesRetry.ContainsKey("retry"), "expected retrySampled to execute");
            AssertCleanAndCertified(sRetry, raw, tightMax);
            DMesh3 sRetry1Thread = MeshRobustRepair.SimplifyWithin(raw, maxDist, tightMax, true, () => false, out subRetry1Thread,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 1);
            Assert.NotNull(sRetry1Thread);
            AssertMeshesBitIdentical(sRetry, sRetry1Thread);

            // Force retry2 (retrySampled: false) to verify r.SetDeviationReference(rawTree) + PartitionedReduction sharing.
            int subRetry2;
            var phasesRetry2 = new System.Collections.Generic.Dictionary<string, long>();
            DMesh3 sRetry2 = MeshRobustRepair.SimplifyWithin(raw, maxDist, tightMax, true, () => false, out subRetry2,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phasesRetry2, retrySampled: false);
            Assert.NotNull(sRetry2);
            Assert.True(phasesRetry2.ContainsKey("retry2"), "expected retry2 (MaxDeviation) to execute");
            AssertCleanAndCertified(sRetry2, raw, tightMax);

            // ReduceToTarget sharing wrapTree across SetDeviationReference and certified_within.
            DMesh3 reduced = MeshRobustRepair.ReduceToTarget(s1, raw, Math.Max(4, s1.TriangleCount / 2), maxDist, true, () => false, sphere);
            Assert.NotNull(reduced);
            AssertCleanAndCertified(reduced, raw, maxDist);

            // Pin bit-exact SHA-256 hashes captured on master (57741eb64) across pass 1, retry, retry2, ReduceToTarget.
            Assert.Equal("7ED6D2A5CBC373240D77D7B09749C3770B0F698072C0CA0B6F4EC80BC254B4EF", HashMesh(s1));
            Assert.Equal("E5CD5380F08738D7436FA3040C0914DBA942BD3460EAA4BB979B612CE8E752F5", HashMesh(sRetry));
            Assert.Equal("E5CD5380F08738D7436FA3040C0914DBA942BD3460EAA4BB979B612CE8E752F5", HashMesh(sRetry2));
            Assert.Equal("DF593E469C021BBEBB019573175B5920538802F7D14EF2273D9A10670115303D", HashMesh(reduced));
        }

        // Pins bit-identity against master (57741eb64) on a second pure-algebraic geometry (sphere + box wrap) across pass 1 / retry / retry2,
        // and on a non-compact input mesh with leading deleted vertex & triangle ID gaps (Mesh.IsCompact == false).
        [Fact]
        public void SimplifyWithin_MatchesMasterGoldenHashes_SecondInputAndNonCompactMesh()
        {
            // 1. Second input: pure-algebraic sphere + intersecting box wrap (distinct pass 1 / retry / retry2 results)
            DMesh3 sp = Sphere(0.65, 8, Vector3d.Zero);
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.25, 0.125), new Vector3d(0.375, 0.375, 0.375)) }.Generate().MakeDMesh();
            MeshEditor.Append(box, sp);
            var wrap = new MeshAlphaWrap(sp) { RelativeAlpha = 35, RelativeOffset = 350 };
            Assert.True(wrap.Compute());
            DMesh3 raw = wrap.Result;
            double maxDist = 0.5 * wrap.UsedOffset;
            double tightMax = 0.25 * maxDist;

            DMesh3 pass1 = MeshRobustRepair.SimplifyWithin(raw, maxDist, maxDist, true, () => false, out _);
            Assert.NotNull(pass1);
            AssertCleanAndCertified(pass1, raw, maxDist);
            Assert.Equal("A291C850AEA743329517F0CCB3F9BBCCAB74617923CB80EC181B2D7458AE8428", HashMesh(pass1));

            var phasesRetry = new System.Collections.Generic.Dictionary<string, long>();
            DMesh3 retry = MeshRobustRepair.SimplifyWithin(raw, maxDist, tightMax, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phasesRetry);
            Assert.NotNull(retry);
            Assert.True(phasesRetry.ContainsKey("retry"));
            AssertCleanAndCertified(retry, raw, tightMax);
            Assert.Equal("3F33FC01145E1B9AFA2AC2A4C9F5DD1151580A41F5185FCEB9055DDAA69446BF", HashMesh(retry));

            var phasesRetry2 = new System.Collections.Generic.Dictionary<string, long>();
            DMesh3 retry2 = MeshRobustRepair.SimplifyWithin(raw, maxDist, tightMax, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phasesRetry2, retrySampled: false);
            Assert.NotNull(retry2);
            Assert.True(phasesRetry2.ContainsKey("retry2"));
            AssertCleanAndCertified(retry2, raw, tightMax);
            Assert.Equal("C72B1CE662A8A7B7F24B4464D22410B135A19A09746D7A8198FA26701CBA21C9", HashMesh(retry2));

            // 2. Non-compact input mesh with leading deleted vertex & triangle IDs (IsCompact == false):
            //    must match master's exact hashes across pass 1, retry (SampleReference), and retry2 (MaxDeviation).
            DMesh3 sphere = Sphere(1.0, 12, Vector3d.Zero);
            foreach (int vid in sphere.VertexIndices().ToArray()) {
                Vector3d p = sphere.GetVertex(vid);
                double bump = 0.18 * (p.x * p.x - p.y * p.y) * (p.z + 0.35) + 0.08 * p.x * p.y * p.z;
                sphere.SetVertex(vid, p * (1.0 + bump));
            }
            var wrap2 = new MeshAlphaWrap(sphere) { RelativeAlpha = 40, RelativeOffset = 400 };
            Assert.True(wrap2.Compute());
            DMesh3 compactRaw = wrap2.Result;
            double max2 = 0.5 * wrap2.UsedOffset;
            double tight2 = 0.25 * max2;

            DMesh3 nonCompact = Sphere(5.0, 6, Vector3d.Zero);
            int[] dummyTris = nonCompact.TriangleIndices().ToArray();
            MeshEditor.Append(nonCompact, compactRaw);
            new MeshEditor(nonCompact).RemoveTriangles(dummyTris, true);
            Assert.False(nonCompact.IsCompact);
            Assert.True(nonCompact.MaxTriangleID > nonCompact.TriangleCount);

            DMesh3 ncPass1 = MeshRobustRepair.SimplifyWithin(nonCompact, max2, max2, true, () => false, out _);
            DMesh3 ncRetry = MeshRobustRepair.SimplifyWithin(nonCompact, max2, tight2, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0);
            DMesh3 ncRetry2 = MeshRobustRepair.SimplifyWithin(nonCompact, max2, tight2, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, retrySampled: false);
            Assert.NotNull(ncPass1);
            Assert.NotNull(ncRetry);
            Assert.NotNull(ncRetry2);
            Assert.Equal("7ED6D2A5CBC373240D77D7B09749C3770B0F698072C0CA0B6F4EC80BC254B4EF", HashMesh(ncPass1));
            Assert.Equal("E5CD5380F08738D7436FA3040C0914DBA942BD3460EAA4BB979B612CE8E752F5", HashMesh(ncRetry));
            Assert.Equal("E5CD5380F08738D7436FA3040C0914DBA942BD3460EAA4BB979B612CE8E752F5", HashMesh(ncRetry2));
        }

        static string HashMesh(DMesh3 mesh)
        {
            var c = new DMesh3(mesh, true);
            using (var sha = System.Security.Cryptography.SHA256.Create()) {
                var bytes = new System.Collections.Generic.List<byte>(c.VertexCount * 24 + c.TriangleCount * 12);
                foreach (int vid in c.VertexIndices()) {
                    Vector3d v = c.GetVertex(vid);
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.x)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.y)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.z)));
                }
                foreach (int tid in c.TriangleIndices()) {
                    Index3i t = c.GetTriangle(tid);
                    bytes.AddRange(BitConverter.GetBytes(t.a));
                    bytes.AddRange(BitConverter.GetBytes(t.b));
                    bytes.AddRange(BitConverter.GetBytes(t.c));
                }
                return BitConverter.ToString(sha.ComputeHash(bytes.ToArray())).Replace("-", "");
            }
        }

        [Fact]
        public void StopAboveLowerBound_EdgeCases_Overflow_SpecialValues_Subnormal_PatchCertified_AndCancelReuse()
        {
            // 1. Distance beyond double.MaxValue: must still refuse (return false, NaN bounds), not clamp +Inf to MaxValue.
            DMesh3 farA = Sphere(1e306, 4, new Vector3d(-1.7e308, 0, 0));
            DMesh3 farB = Sphere(1e306, 4, new Vector3d(1.7e308, 0, 0));
            var over = new MeshHausdorffDistance(farA, farB) { Symmetric = false, StopAboveLowerBound = 1.0 };
            Assert.False(over.Compute());
            Assert.True(double.IsNaN(over.LowerBound));
            Assert.True(double.IsNaN(over.UpperBound));

            // 2. Non-positive / NaN / +/-Infinity StopAboveLowerBound match StopAboveLowerBound = 0 bit-for-bit.
            BuildMidpointSpikePair(out DMesh3 coarseA, out DMesh3 denseB, pitDepth: 0.25);
            var treeB = new DMeshAABBTree3(denseB, true);
            var baseline = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, SpatialB = treeB, Tolerance = 1e-3 };
            Assert.True(baseline.Compute());
            foreach (double v in new[] { -1.0, double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                var hd = new MeshHausdorffDistance(coarseA, denseB) { Symmetric = false, SpatialB = treeB, Tolerance = 1e-3, StopAboveLowerBound = v };
                Assert.True(hd.Compute(), $"StopAboveLowerBound={v}");
                Assert.True(hd.Converged, $"StopAboveLowerBound={v}");
                Assert.Equal(baseline.Subdivisions, hd.Subdivisions);
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseline.LowerBound), BitConverter.DoubleToInt64Bits(hd.LowerBound));
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseline.UpperBound), BitConverter.DoubleToInt64Bits(hd.UpperBound));
            }

            // 3. PatchBound = true and CertifiedUpper = true with StopAboveLowerBound > 0.
            var hdCert = new MeshHausdorffDistance(coarseA, denseB) {
                Symmetric = false, SpatialB = treeB, Tolerance = 1e-5, PatchBound = true, CertifiedUpper = true, StopAboveLowerBound = 0.05
            };
            Assert.True(hdCert.Compute());
            Assert.False(hdCert.Converged);
            Assert.True(hdCert.LowerBound > 0.05);
            Assert.True(hdCert.UpperBound >= baseline.LowerBound);

            // 4. Subnormal scale (2^-1060) and shifted extreme scale (e != 0 with shift != 0).
            double subScale = Math.Pow(2, -1060);
            DMesh3 subA = Sphere(1.0, 4, new Vector3d(0.25, 0, 0)), subB = Sphere(1.0, 4, Vector3d.Zero);
            MeshTransforms.Scale(subA, subScale);
            MeshTransforms.Scale(subB, subScale);
            var hdSub = new MeshHausdorffDistance(subA, subB) { Symmetric = false, StopAboveLowerBound = 0.05 * subScale };
            Assert.True(hdSub.Compute());
            Assert.False(hdSub.Converged);
            Assert.Equal(0, hdSub.Subdivisions);
            Assert.True(hdSub.LowerBound > 0.05 * subScale);

            double bigScale = Math.Pow(2, 70);
            Vector3d bigShift = new Vector3d(Math.Pow(2, 100), 0, 0);
            DMesh3 shA = new DMesh3(coarseA), shB = new DMesh3(denseB);
            MeshTransforms.Scale(shA, bigScale); MeshTransforms.Translate(shA, bigShift);
            MeshTransforms.Scale(shB, bigScale); MeshTransforms.Translate(shB, bigShift);
            var hdSh = new MeshHausdorffDistance(shA, shB) { Symmetric = false, Tolerance = 1e-4 * bigScale, StopAboveLowerBound = 0.05 * bigScale };
            Assert.True(hdSh.Compute());
            Assert.False(hdSh.Converged);
            Assert.True(hdSh.LowerBound > 0.05 * bigScale);

            // 5. Mid-run CancelF with StopAboveLowerBound > 0, followed by reuse without cancel.
            int checks = 0;
            var hdCancel = new MeshHausdorffDistance(coarseA, denseB) {
                Symmetric = false, SpatialB = treeB, Tolerance = 1e-5, StopAboveLowerBound = 0.05,
                CancelF = () => ++checks >= 1
            };
            Assert.False(hdCancel.Compute());
            hdCancel.CancelF = () => false;
            Assert.True(hdCancel.Compute());
            Assert.False(hdCancel.Converged);
            Assert.True(hdCancel.LowerBound > 0.05);
        }

        static void AssertCleanAndCertified(DMesh3 result, DMesh3 reference, double maxDist)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
            Assert.True(result.IsClosed());
            Assert.True(result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(result));
            var verify = new MeshHausdorffDistance(result, reference) { Symmetric = false, Tolerance = 0.01 * maxDist, PatchBound = true };
            Assert.True(verify.Compute());
            Assert.True(verify.UpperBound <= maxDist, $"UpperBound {verify.UpperBound} > {maxDist}");
        }

        static void AssertMeshesBitIdentical(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int vid in a.VertexIndices())
                Assert.Equal(a.GetVertex(vid), b.GetVertex(vid));
            foreach (int tid in a.TriangleIndices())
                Assert.Equal(a.GetTriangle(tid), b.GetTriangle(tid));
        }
    }
}
