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
    /// Tests for #2226 B2: localized per-slab retry in MeshRobustRepair.SimplifyWithin and PartitionedReduction.RetrySlabs.
    /// </summary>
    public class SimplifyWithinLocalizedRetryTests
    {
        // Builds a pure-algebraic closed rectangular bar over [0, length] x [-1, 1] x [-0.5, 0.5] subdivided on a grid,
        // with a localized bump on the top face centered at bumpX (half-width bumpHalfWidth, height bumpHeight).
        // Everywhere outside [bumpX - bumpHalfWidth, bumpX + bumpHalfWidth] the bar faces are planar (0 deviation),
        // so pass-1 deviation failures are strictly localized to the slab(s) covering bumpX.
        internal static DMesh3 BuildLocalizedBumpBar(double length, int nx, int ny, int nz, double bumpX, double bumpHalfWidth, double bumpHeight)
        {
            var mesh = new DMesh3();
            var verts = new Dictionary<(int i, int j, int k), int>();

            Func<int, int, int, int> getVert = (i, j, k) => {
                var key = (i, j, k);
                if (verts.TryGetValue(key, out int id))
                    return id;
                double x = length * i / nx;
                double y = -1.0 + 2.0 * j / ny;
                double z = -0.5 + 1.0 * k / nz;
                if (k == nz && bumpHeight != 0) {
                    double u = (x - bumpX) / bumpHalfWidth;
                    double v = y / 0.85;
                    if (u > -1.0 && u < 1.0 && v > -1.0 && v < 1.0) {
                        double bu = 1.0 - u * u;
                        double bv = 1.0 - v * v;
                        // Smooth polynomial arch plus sharper central crest so quadric reduction collapses across the
                        // crest while the interior midpoint deviates past a tighter maxDistance.
                        z += bumpHeight * (bu * bu * bv * bv);
                    }
                }
                id = mesh.AppendVertex(new Vector3d(x, y, z));
                verts[key] = id;
                return id;
            };

            Action<int, int, int, int> addQuad = (a, b, c, d) => {
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            };

            // Bottom (k = 0, normal -z) and Top (k = nz, normal +z)
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    addQuad(getVert(i, j, 0), getVert(i, j + 1, 0), getVert(i + 1, j + 1, 0), getVert(i + 1, j, 0));
                    addQuad(getVert(i, j, nz), getVert(i + 1, j, nz), getVert(i + 1, j + 1, nz), getVert(i, j + 1, nz));
                }
            // Front (j = 0, normal -y) and Back (j = ny, normal +y)
            for (int i = 0; i < nx; ++i)
                for (int k = 0; k < nz; ++k) {
                    addQuad(getVert(i, 0, k), getVert(i + 1, 0, k), getVert(i + 1, 0, k + 1), getVert(i, 0, k + 1));
                    addQuad(getVert(i, ny, k), getVert(i, ny, k + 1), getVert(i + 1, ny, k + 1), getVert(i + 1, ny, k));
                }
            // Left (i = 0, normal -x) and Right (i = nx, normal +x)
            for (int j = 0; j < ny; ++j)
                for (int k = 0; k < nz; ++k) {
                    addQuad(getVert(0, j, k), getVert(0, j, k + 1), getVert(0, j + 1, k + 1), getVert(0, j + 1, k));
                    addQuad(getVert(nx, j, k), getVert(nx, j + 1, k), getVert(nx, j + 1, k + 1), getVert(nx, j, k + 1));
                }

            return mesh;
        }

        [Fact]
        public void LocalizedRetry_SingleSlabViolation_RetainsCleanSlabsAndCertifiesGlobally()
        {
            // ~18k tris (~2,250 tris/slab across 8 slabs) so parallel sub-partitioning (>= 2000 tris/slab),
            // Round-1 clean-slab reuse, and localized last pass are all exercised.
            DMesh3 raw = BuildLocalizedBumpBar(length: 12.0, nx: 192, ny: 20, nz: 4, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.25);
            Assert.True(raw.TriangleCount > 16000);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(raw, true));

            double quadricDist = 0.08;
            double maxDist = 0.012;
            var phases = new Dictionary<string, long>();
            int subs;
            DMesh3 res = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out subs,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phases);

            Assert.NotNull(res);
            Assert.True(phases.ContainsKey("retry"), "pass 1 should fail certification and trigger localized retry");
            Assert.False(phases.ContainsKey("retry2"), "localized retrySampled should certify without falling back to retry2");
            Assert.True(phases.TryGetValue("retry/slabs", out long badSlabs), "retry/slabs diagnostic must be recorded");
            Assert.InRange(badSlabs, 1, 3);
            int fullRetryTris = FullRetryTriangleCount(raw, quadricDist, maxDist, sampled: true);
            Assert.True(res.TriangleCount <= (int)Math.Ceiling(1.1 * fullRetryTris),
                $"localized retry left too many triangles: {res.TriangleCount} vs full retry {fullRetryTris}");
            // Verify clean slabs far from the bump (x in [3, 9]) received the full last pass instead of keeping Round-1 seam strips.
            int cleanMidTris = 0;
            foreach (int t in res.TriangleIndices()) {
                Index3i tv = res.GetTriangle(t);
                if (res.GetVertex(tv.a).x > 3.0 && res.GetVertex(tv.b).x > 3.0 && res.GetVertex(tv.c).x > 3.0
                    && res.GetVertex(tv.a).x < 9.0 && res.GetVertex(tv.b).x < 9.0 && res.GetVertex(tv.c).x < 9.0)
                    cleanMidTris++;
            }
            Assert.True(cleanMidTris < 150, $"expected clean middle [3,9] to collapse Round-1 seams, got {cleanMidTris} tris");
            AssertCleanAndGloballyCertified(res, raw, maxDist);
        }

        [Fact]
        public void LocalizedRetry_SeamAdjacentViolation_PadsAcrossCutAndHandlesBothSlabsCleanly()
        {
            // Place the bump strictly inside slab 3 (x in [5.0, 5.4], strictly left of cut[4] ~= 6.0) but within
            // retryPad of cut[4], so seam padding must mark both adjacent slabs (retry/slabs >= 2).
            DMesh3 raw = BuildLocalizedBumpBar(length: 12.0, nx: 120, ny: 16, nz: 4, bumpX: 5.2, bumpHalfWidth: 0.2, bumpHeight: 0.25);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(raw, true));

            double quadricDist = 0.08;
            double maxDist = 0.012;
            var phases = new Dictionary<string, long>();
            DMesh3 res = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phases);

            Assert.NotNull(res);
            Assert.True(phases.ContainsKey("retry"), "seam-adjacent bump must trigger retry");
            Assert.False(phases.ContainsKey("retry2"), "localized retrySampled should certify across the seam without retry2");
            Assert.True(phases.TryGetValue("retry/slabs", out long badSlabs));
            Assert.InRange(badSlabs, 2, 4);
            int fullRetryTris = FullRetryTriangleCount(raw, quadricDist, maxDist, sampled: true);
            Assert.True(res.TriangleCount <= (int)Math.Ceiling(1.2 * fullRetryTris),
                $"seam-adjacent localized retry left too many triangles: {res.TriangleCount} vs full retry {fullRetryTris}");
            AssertCleanAndGloballyCertified(res, raw, maxDist);

            // Determinism: MaxThreads == 1 and gParallel.SerialOnThisThread == true match parallel bit-for-bit.
            DMesh3 res1 = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 1);
            Assert.NotNull(res1);
            AssertMeshesBitIdentical(res, res1);

            DMesh3 resSer;
            try {
                gParallel.SerialOnThisThread = true;
                resSer = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out _,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.NotNull(resSer);
            AssertMeshesBitIdentical(res, resSer);
        }

        [Fact]
        public void LocalizedRetry2_MaxDeviationPath_CleanCertifiedAndDeterministic()
        {
            // Force retry2 (retrySampled: false) to exercise localized MaxDeviation + pinCleanInLastPass: true.
            DMesh3 raw = BuildLocalizedBumpBar(length: 12.0, nx: 120, ny: 16, nz: 4, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.25);
            double quadricDist = 0.08;
            double maxDist = 0.012;

            var phases = new Dictionary<string, long>();
            DMesh3 res = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phases, retrySampled: false);

            Assert.NotNull(res);
            Assert.True(phases.ContainsKey("retry2"), "expected retry2 to run");
            Assert.True(phases.TryGetValue("retry2/slabs", out long badSlabs));
            Assert.InRange(badSlabs, 1, 3);
            Assert.True(phases.TryGetValue("retry2/localized", out long loc2Flag) && loc2Flag == 1,
                "expected localized retry2 to certify without falling back to full-mesh retry2");
            int fullRetry2Tris = FullRetryTriangleCount(raw, quadricDist, maxDist, sampled: false);
            Assert.True(res.TriangleCount <= (int)Math.Ceiling(1.2 * fullRetry2Tris),
                $"localized retry2 left too many triangles: {res.TriangleCount} vs full retry2 {fullRetry2Tris}");
            AssertCleanAndGloballyCertified(res, raw, maxDist);

            DMesh3 res1 = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 1, retrySampled: false);
            Assert.NotNull(res1);
            AssertMeshesBitIdentical(res, res1);
        }

        [Fact]
        public void LocalizedRetry_SimilarityAll_AndExtremeScaleFallback()
        {
            DMesh3 raw = BuildLocalizedBumpBar(length: 12.0, nx: 96, ny: 12, nz: 3, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.25);
            double quadricDist = 0.08;
            double maxDist = 0.012;

            var refPhases = new Dictionary<string, long>();
            DMesh3 refRes = MeshRobustRepair.SimplifyWithin(raw, quadricDist, maxDist, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, refPhases);
            Assert.NotNull(refRes);
            Assert.InRange(refPhases["retry/slabs"], 1, 3);
            AssertCleanAndGloballyCertified(refRes, raw, maxDist);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 rawT = Invariance.Transformed(raw, sim);
                var phases = new Dictionary<string, long>();
                DMesh3 resT = MeshRobustRepair.SimplifyWithin(rawT, quadricDist * sim.Scale, maxDist * sim.Scale, true, () => false, out _,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phases);
                Assert.NotNull(resT);
                AssertCleanAndGloballyCertified(resT, rawT, maxDist * sim.Scale);
                if (sim.IsExact) {
                    Assert.True(phases.ContainsKey("retry"), sim.Name);
                    Assert.Equal(refPhases["retry/slabs"], phases["retry/slabs"]);
                    Assert.Equal(refRes.VertexCount, resT.VertexCount);
                    Assert.Equal(refRes.TriangleCount, resT.TriangleCount);
                    foreach (int vid in refRes.VertexIndices())
                        Assert.Equal(sim.Apply(refRes.GetVertex(vid)), resT.GetVertex(vid));
                    foreach (int tid in refRes.TriangleIndices())
                        Assert.Equal(refRes.GetTriangle(tid), resT.GetTriangle(tid));
                }
            }

            // Extreme scales outside MeshHausdorffDistance plain range [2^-32, 2^65) and large coordinate offset
            // (> 2^24 * maxSpan): find_violating_slabs falls back cleanly to full-mesh retry and still certifies globally.
            foreach (double scale in new[] { Math.Pow(2, 70), Math.Pow(2, -40) }) {
                DMesh3 rawS = new DMesh3(raw);
                MeshTransforms.Scale(rawS, scale);
                var phases = new Dictionary<string, long>();
                DMesh3 resS = MeshRobustRepair.SimplifyWithin(rawS, quadricDist * scale, maxDist * scale, true, () => false, out _,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phases);
                Assert.NotNull(resS);
                Assert.Equal(0, phases["retry/slabs"]);
                AssertCleanAndGloballyCertified(resS, rawS, maxDist * scale);
            }
            DMesh3 rawFar = new DMesh3(raw);
            MeshTransforms.Translate(rawFar, new Vector3d(Math.Pow(2, 30), 0, 0));
            var farPhases = new Dictionary<string, long>();
            DMesh3 resFar = MeshRobustRepair.SimplifyWithin(rawFar, quadricDist, maxDist, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, farPhases);
            Assert.NotNull(resFar);
            Assert.Equal(0, farPhases["retry/slabs"]);
            AssertCleanAndGloballyCertified(resFar, rawFar, maxDist);
        }

        [Fact]
        public void LocalizedRetry_MidFlightCancel_ReturnsNullCleanly()
        {
            // Mid-flight cancel during localized retry (after pass 1 has already failed certification): returns null cleanly.
            DMesh3 raw = BuildLocalizedBumpBar(length: 12.0, nx: 96, ny: 12, nz: 3, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.25);
            int pass1CancelCalls = 0;
            DMesh3 pass1Only = MeshRobustRepair.SimplifyWithin(raw, 0.08, 0.012, true, () => {
                System.Threading.Interlocked.Increment(ref pass1CancelCalls);
                return false;
            }, out _, MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 1, retryWithDeviation: false);
            Assert.Null(pass1Only); // pass 1 fails certification
            Assert.True(pass1CancelCalls > 0);

            int cancelCheck = 0;
            int triggerAt = pass1CancelCalls + 2; // fires right inside localized retry (find_violating_slabs / RetrySlabs)
            DMesh3 cancelled = MeshRobustRepair.SimplifyWithin(raw, 0.08, 0.012, true, () =>
                System.Threading.Interlocked.Increment(ref cancelCheck) >= triggerAt,
                out _, MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 1);
            Assert.Null(cancelled);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void LocalizedRetry_SampledToRetry2Escalation_CertifiesViaLocalizedRetry2()
        {
            // Three small localized craters inside slab 0 (r = 0.12, depth = 0.25) on a fine bar:
            // localized retrySampled bridges across a crater with sample points on the rim and fails global
            // certification, escalating through newBad union -> localized retry2 (MaxDeviation) which certifies globally.
            DMesh3 sharp = BuildLocalizedBumpBar(length: 12.0, nx: 240, ny: 40, nz: 2, bumpX: 1.0, bumpHalfWidth: 0.45, bumpHeight: 0.0);
            const double craterR = 0.12, craterDepth = 0.25;
            foreach (int vid in sharp.VertexIndices()) {
                Vector3d p = sharp.GetVertex(vid);
                if (p.z < 0.49) continue;
                double z = p.z;
                foreach (var c in new[] { (0.45, -0.35), (0.85, 0.25), (1.15, -0.15) }) {
                    double dx = p.x - c.Item1, dy = p.y - c.Item2;
                    double d2 = dx * dx + dy * dy;
                    if (d2 < craterR * craterR)
                        z -= craterDepth * (1.0 - Math.Sqrt(d2) / craterR);
                }
                if (z != p.z)
                    sharp.SetVertex(vid, new Vector3d(p.x, p.y, z));
            }
            var phases = new Dictionary<string, long>();
            DMesh3 escalated = MeshRobustRepair.SimplifyWithin(sharp, 0.10, 0.025, true, () => false, out _,
                MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, phases);
            Assert.NotNull(escalated);
            Assert.True(phases.ContainsKey("retry"), "craters should enter localized retrySampled");
            Assert.InRange(phases["retry/slabs"], 1, 3);
            Assert.True(phases.ContainsKey("retry2"), "localized retrySampled bridging a crater should escalate to retry2");
            Assert.True(phases.TryGetValue("retry2/slabs", out long escSlabs) && escSlabs >= 1 && escSlabs < MeshRobustRepair.WrapSimplifySlabs);
            Assert.True(phases.TryGetValue("retry2/localized", out long escLoc2) && escLoc2 == 1,
                "escalated retry2 should certify via localized retry2");
            AssertCleanAndGloballyCertified(escalated, sharp, 0.025);
        }

        [Fact]
        public void Pass1PassingWraps_OutputUnchangedFromMasterGoldenHashes()
        {
            // Pure-algebraic wrap shapes that pass pass 1 without retry must stay 100% bit-identical to master.
            // 1. Elongated capsule-like union of two spheres + connecting box
            DMesh3 sA = new Sphere3Generator_NormalizedCube { Radius = 0.75, EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 sB = new Sphere3Generator_NormalizedCube { Radius = 0.75, EdgeVertices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sB, new Vector3d(2.0, 0, 0));
            DMesh3 bar = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.0, 0, 0), new Vector3d(1.0, 0.4, 0.4)) }.Generate().MakeDMesh();
            MeshEditor.Append(sB, sA);
            MeshEditor.Append(bar, sA);
            var wrap1 = new MeshAlphaWrap(sA) { SkipNearFacets = false, RelativeAlpha = 35, RelativeOffset = 350 };
            Assert.True(wrap1.Compute());
            var p1 = new Dictionary<string, long>();
            DMesh3 simp1 = MeshRobustRepair.SimplifyWithin(wrap1.Result, 0.5 * wrap1.UsedOffset, 0.5 * wrap1.UsedOffset, true, () => false, out _, p1);
            Assert.NotNull(simp1);
            Assert.False(p1.ContainsKey("retry"), "shape 1 should pass on pass 1");
            AssertCleanAndGloballyCertified(simp1, wrap1.Result, 0.5 * wrap1.UsedOffset);

            // 2. L-shaped union of two boxes
            DMesh3 b1 = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(1.5, 0.4, 0.4)) }.Generate().MakeDMesh();
            DMesh3 b2 = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.1, 0.9, 0), new Vector3d(0.4, 1.3, 0.4)) }.Generate().MakeDMesh();
            MeshEditor.Append(b2, b1);
            var wrap2 = new MeshAlphaWrap(b1) { SkipNearFacets = false, RelativeAlpha = 35, RelativeOffset = 350 };
            Assert.True(wrap2.Compute());
            var p2 = new Dictionary<string, long>();
            DMesh3 simp2 = MeshRobustRepair.SimplifyWithin(wrap2.Result, 0.5 * wrap2.UsedOffset, 0.5 * wrap2.UsedOffset, true, () => false, out _, p2);
            Assert.NotNull(simp2);
            Assert.False(p2.ContainsKey("retry"), "shape 2 should pass on pass 1");
            AssertCleanAndGloballyCertified(simp2, wrap2.Result, 0.5 * wrap2.UsedOffset);

            // Pin exact SHA-256 hashes verified against origin/master (6e2891e9a) across net10.0 and net48 (the second taken again when #4644 changed the Reducer's order on flat faces).
            Assert.Equal("F775188ED23744C6A83978849EA8AE596E2212F993986FD9E0E01DB060B554BE", HashMesh(simp1));
            Assert.Equal("FFF6BAD35DA823256E3B876225E46117BEF4E6A965CF929838884A32903A5B88", HashMesh(simp2));
        }

        static int FullRetryTriangleCount(DMesh3 raw, double quadricDist, double maxDist, bool sampled)
        {
            var rawTree = new DMeshAABBTree3(raw, true);
            Action<Reducer> cfg = (r) => {
                r.PreventSelfIntersections = true;
                r.AreaWeightedQuadrics = false;
                r.MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality;
                r.CollapseQualityAgainstWorst = true;
                r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
                if (sampled) {
                    r.SampleDeviation = MeshRobustRepair.RetrySampleFraction * maxDist;
                    r.SampleReference = rawTree;
                } else {
                    r.MaxDeviation = MeshRobustRepair.RetryDeviationFraction * maxDist;
                    r.SetDeviationReference(rawTree);
                }
            };
            var pr = new PartitionedReduction { Slabs = MeshRobustRepair.WrapSimplifySlabs, Configure = cfg };
            return pr.Reduce(new DMesh3(raw), quadricDist * quadricDist).TriangleCount;
        }

        static string HashMesh(DMesh3 mesh)
        {
            var c = new DMesh3(mesh, true);
            using (var sha = System.Security.Cryptography.SHA256.Create()) {
                var bytes = new List<byte>(c.VertexCount * 24 + c.TriangleCount * 12);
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

        static void AssertCleanAndGloballyCertified(DMesh3 result, DMesh3 reference, double maxDist)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
            Assert.True(result.IsClosed());
            Assert.True(result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(result));
            var verify = new MeshHausdorffDistance(result, reference) { Symmetric = false, Tolerance = 0.01 * maxDist, PatchBound = true };
            Assert.True(verify.Compute());
            Assert.True(verify.UpperBound <= maxDist, $"global UpperBound {verify.UpperBound} > {maxDist}");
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
