// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#pragma warning disable G3EXP004
using System;
using System.Collections.Generic;
using System.IO;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, guard, tie-break, cancellation, reuse, multi-body, zero/NaN volume,
    /// determinism, and Similarity.All() invariance tests for the QuadRemesher clean-result
    /// volume-preserving wall-keeping copy fallback (#2535, step 2 option 1).
    /// Every test runs under 5 s alone and uses procedurally generated meshes only.
    /// </summary>
    public class QuadRemesherThinVolumeFallbackTests
    {
        static DMesh3 MakeBox(double sx, double sy, double sz)
            => new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx / 2, sy / 2, sz / 2))
            }.Generate().MakeDMesh();

        static DPolyMesh MakeBoxPoly(double sx, double sy, double sz, int nx = 4, int ny = 4, int nz = 1, Vector3d? offset = null)
        {
            Vector3d off = offset ?? Vector3d.Zero;
            var p = new DPolyMesh();
            var ids = new Dictionary<(int, int, int), int>();
            int V(int i, int j, int k)
            {
                if (!ids.TryGetValue((i, j, k), out int id)) {
                    double x = ((double)i / nx - 0.5) * sx + off.x;
                    double y = ((double)j / ny - 0.5) * sy + off.y;
                    double z = ((double)k / nz - 0.5) * sz + off.z;
                    id = p.AppendVertex(new Vector3d(x, y, z));
                    ids[(i, j, k)] = id;
                }
                return id;
            }
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    p.AppendFace(new[] { V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0) }, 0);
                    p.AppendFace(new[] { V(i, j, nz), V(i + 1, j, nz), V(i + 1, j + 1, nz), V(i, j + 1, nz) }, 0);
                }
            for (int i = 0; i < nx; ++i)
                for (int k = 0; k < nz; ++k) {
                    p.AppendFace(new[] { V(i, 0, k), V(i + 1, 0, k), V(i + 1, 0, k + 1), V(i, 0, k + 1) }, 0);
                    p.AppendFace(new[] { V(i, ny, k), V(i, ny, k + 1), V(i + 1, ny, k + 1), V(i + 1, ny, k) }, 0);
                }
            for (int j = 0; j < ny; ++j)
                for (int k = 0; k < nz; ++k) {
                    p.AppendFace(new[] { V(0, j, k), V(0, j, k + 1), V(0, j + 1, k + 1), V(0, j + 1, k) }, 0);
                    p.AppendFace(new[] { V(nx, j, k), V(nx, j + 1, k), V(nx, j + 1, k + 1), V(nx, j, k + 1) }, 0);
                }
            return p;
        }

        static DMesh3 MakeExtrudedPolygon(Vector2d[] p, int[] caps, double h)
        {
            var m = new DMesh3();
            int n = p.Length;
            foreach (double z in new[] { 0.0, h })
                foreach (Vector2d v in p) m.AppendVertex(new Vector3d(v.x, v.y, z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            for (int k = 0; k < caps.Length; k += 3) {
                m.AppendTriangle(caps[k + 2], caps[k + 1], caps[k]);
                m.AppendTriangle(n + caps[k], n + caps[k + 1], n + caps[k + 2]);
            }
            Assert.True(m.IsClosed());
            Assert.True(Invariance.Volume(m) > 0);
            return m;
        }

        static DMesh3 MakeLWall(double w, double h, double legY = 0.7)
            => MakeExtrudedPolygon(
                new[] {
                    new Vector2d(0, 0), new Vector2d(1.0, 0), new Vector2d(1.0, w),
                    new Vector2d(w, w), new Vector2d(w, legY), new Vector2d(0, legY)
                },
                new[] { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5 },
                h);

        static DMesh3 MakeUWall(double w, double h)
            => MakeExtrudedPolygon(
                new[] {
                    new Vector2d(0, 0), new Vector2d(1.0, 0), new Vector2d(1.0, 0.5),
                    new Vector2d(1.0 - w, 0.5), new Vector2d(1.0 - w, w), new Vector2d(w, w),
                    new Vector2d(w, 0.5), new Vector2d(0, 0.5)
                },
                // Three non-overlapping rectangles: left wall (0,5,6,7), base (0,1,4,5), right wall (1,2,3,4)
                new[] { 0, 1, 4, 0, 4, 5, 1, 2, 3, 1, 3, 4, 5, 6, 7, 5, 7, 0 },
                h);

        static DMesh3 MakeTwoBodiesOneThin()
        {
            DMesh3 thick = MakeBox(0.28, 0.28, 0.28);
            DMesh3 thin = MakeBox(1.0, 0.48, 0.032);
            MeshTransforms.Translate(thin, new Vector3d(1.0, 0, 0));
            MeshEditor.Append(thick, thin);
            Assert.True(thick.IsClosed());
            return thick;
        }

        static string Hash(DPolyMesh m)
        {
            if (m == null) return "<null>";
            using var sha = SHA256.Create();
            using var ms = new MemoryStream();
            using var bw = new BinaryWriter(ms);
            bw.Write(m.VertexCount);
            for (int v = 0; v < m.VertexCount; ++v) {
                Vector3d p = m.GetVertex(v);
                bw.Write(BitConverter.DoubleToInt64Bits(p.x));
                bw.Write(BitConverter.DoubleToInt64Bits(p.y));
                bw.Write(BitConverter.DoubleToInt64Bits(p.z));
            }
            bw.Write(m.FaceCount);
            for (int f = 0; f < m.FaceCount; ++f) {
                int[] fv = m.GetFace(f);
                bw.Write(fv.Length);
                for (int k = 0; k < fv.Length; ++k) bw.Write(fv[k]);
            }
            bw.Flush();
            return BitConverter.ToString(sha.ComputeHash(ms.GetBuffer(), 0, (int)ms.Length)).Replace("-", "");
        }

        static void AssertBitIdentical(QuadRemesher a, QuadRemesher b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Error, b.Error);
            Assert.Equal(a.NotCleanReason, b.NotCleanReason);
            Assert.Equal(a.FoldedFaces, b.FoldedFaces);
            Assert.Equal(a.SelfIntersections, b.SelfIntersections);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.VolumeRatio), BitConverter.DoubleToInt64Bits(b.VolumeRatio));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.ResultDistance), BitConverter.DoubleToInt64Bits(b.ResultDistance));
            Assert.Equal(a.FinerScale, b.FinerScale);
            Assert.Equal(a.RemeshedRun, b.RemeshedRun);
            Assert.Equal(Hash(a.Result), Hash(b.Result));
        }

        static void AssertCleanClosedInBounds(QuadRemesher qr, DMesh3 input, double edge, int expectedEuler, int expectedComponents)
        {
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.NotNull(qr.Result);
            Assert.True(qr.Result.FaceCount > 0);
            Assert.Null(qr.NotCleanReason);
            Assert.Equal(0, qr.FoldedFaces);
            Assert.Equal(0, qr.SelfIntersections);
            Assert.InRange(qr.VolumeRatio, QuadRemesher.MinFallbackVolumeRatio, QuadRemesher.MaxVolumeFallbackRatio);
            Assert.True(qr.ResultDistance <= qr.MaxResultDistance, $"ResultDistance={qr.ResultDistance}");

            double area = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).y;
            double targetFaces = area / (edge * edge);
            double density = qr.Result.FaceCount / targetFaces;
            Assert.InRange(density, QuadRemesher.MinVolumeFallbackDensity, QuadRemesher.MaxVolumeFallbackDensity);

            for (int v = 0; v < qr.Result.VertexCount; ++v)
                Assert.True(qr.Result.GetVertex(v).IsFinite);

            PolyMeshMetrics pm = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(pm.IsManifold);
            Assert.Equal(0, pm.BoundaryVertices);
            Assert.Equal(expectedEuler, pm.EulerCharacteristic);

            var skipped = new List<int>();
            DMesh3 tris = qr.Result.ToDMesh3(out int[] _, skipped);
            Assert.Empty(skipped);
            Assert.True(tris.IsClosed());
            Assert.Equal(expectedEuler, QuadRemesher.UsedEulerCharacteristic(tris));
            Assert.Equal(expectedComponents, QuadRemesher.ConnectedComponentCount(qr.Result));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(tris));

            double expectedRatio = QuadRemesher.RatioOfVolumes(tris, input);
            Assert.True(Math.Abs(qr.VolumeRatio - expectedRatio) < 1e-12, $"VolumeRatio={qr.VolumeRatio}, expected={expectedRatio}");
        }

        // ---- 1. Three thin plates from step 1 ----

        [Theory]
        [InlineData(0.1617, 0.0683, 0.1149)]   // plate1: 0.374 -> 0.755
        [InlineData(0.3119, 0.0169, 0.1398)]   // plate2: 0.382 -> 0.940
        [InlineData(0.5000, 0.0200, 0.1200)]   // plate3: 0.653 -> 0.945
        public void ThreeThinPlates_CleanLowVolume_RescuedByVolumeFallback(double sy, double sz, double edge)
        {
            DMesh3 plate = MakeBox(1.0, sy, sz);

            var without = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, without.Compute());
            Assert.Null(without.NotCleanReason);
            Assert.True(without.VolumeRatio < QuadRemesher.MinFallbackVolumeRatio, $"expected old clean path < 0.75, got {without.VolumeRatio}");

            var qr = new QuadRemesher(new DMesh3(plate)) { TargetEdgeLength = edge };
            qr.Compute();

            AssertCleanClosedInBounds(qr, plate, edge, expectedEuler: 2, expectedComponents: 1);
            Assert.True(qr.RemeshedRun);
            Assert.Equal(1.0, qr.FinerScale);
            double oldErr = Math.Abs(1.0 - without.VolumeRatio);
            double newErr = Math.Abs(1.0 - qr.VolumeRatio);
            Assert.True(oldErr - newErr >= QuadRemesher.MinVolumeFallbackImprovement,
                $"expected volume error drop >= 0.02: old={without.VolumeRatio:F4}, new={qr.VolumeRatio:F4}");
        }

        // ---- 2. L-shaped thin wall ----

        [Fact]
        public void LShapedThinWall_CleanLowVolume_RescuedByVolumeFallback()
        {
            DMesh3 wall = MakeLWall(w: 0.05, h: 0.30);
            double edge = 0.15;

            var without = new QuadRemesher(new DMesh3(wall)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, without.Compute());
            Assert.Null(without.NotCleanReason);
            Assert.True(without.VolumeRatio < 0.60, $"expected old clean L-wall to lose >40% volume, got {without.VolumeRatio}");

            var qr = new QuadRemesher(new DMesh3(wall)) { TargetEdgeLength = edge };
            qr.Compute();

            AssertCleanClosedInBounds(qr, wall, edge, expectedEuler: 2, expectedComponents: 1);
            Assert.True(qr.VolumeRatio >= 0.85, $"expected L-wall volume >= 0.85, got {qr.VolumeRatio}");
            Assert.True(qr.ResultDistance < without.ResultDistance, $"expected lower distance: {qr.ResultDistance} vs {without.ResultDistance}");
        }

        // ---- 3. Two bodies of which only one is thin ----

        [Fact]
        public void TwoBodies_OnlyOneThin_RescuedWithComponentTopologiesPreserved()
        {
            DMesh3 mesh = MakeTwoBodiesOneThin();
            double edge = 0.15;

            var without = new QuadRemesher(new DMesh3(mesh)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, without.Compute());
            Assert.Null(without.NotCleanReason);
            Assert.True(without.VolumeRatio < 0.75, $"expected old 2-body mesh < 0.75, got {without.VolumeRatio}");

            var qr = new QuadRemesher(new DMesh3(mesh)) { TargetEdgeLength = edge };
            qr.Compute();

            AssertCleanClosedInBounds(qr, mesh, edge, expectedEuler: 4, expectedComponents: 2);
            Assert.True(qr.VolumeRatio >= 0.90, $"expected rescued 2-body volume >= 0.90, got {qr.VolumeRatio}");

            // Check that the thin body itself (x > 0.3) kept its volume and the thick body (x < 0.3) stayed intact
            DMesh3 tris = qr.Result.ToDMesh3(out int[] _);
            var mcc = new MeshConnectedComponents(tris);
            mcc.FindConnectedT();
            Assert.Equal(2, mcc.Count);
            double thinVol = 0, thickVol = 0;
            for (int c = 0; c < mcc.Count; ++c) {
                var sub = new DMesh3();
                var map = new Dictionary<int, int>();
                foreach (int t in mcc[c].Indices) {
                    Index3i tv = tris.GetTriangle(t);
                    int M(int v) { if (!map.TryGetValue(v, out int nv)) map[v] = nv = sub.AppendVertex(tris.GetVertex(v)); return nv; }
                    sub.AppendTriangle(M(tv.a), M(tv.b), M(tv.c));
                }
                double vol = Invariance.Volume(sub);
                if (sub.GetBounds().Center.x > 0.3) thinVol = vol;
                else thickVol = vol;
            }
            double expectedThick = 0.28 * 0.28 * 0.28;
            double expectedThin = 1.0 * 0.48 * 0.032;
            Assert.InRange(thickVol / expectedThick, 0.90, 1.10);
            Assert.InRange(thinVol / expectedThin, 0.85, 1.10);
        }

        // ---- 4. Thick body and gating conditions stay bit-for-bit identical ----

        [Fact]
        public void ThickBody_AndDisabledConditions_StayBitForBitIdentical()
        {
            // Thick body (VolumeRatio >= 0.90): fallback must never run
            DMesh3 thick = MakeBox(1.0, 0.8, 0.6);
            double edge = 0.15;
            int probeCalls = 0;
            var qrThick = new QuadRemesher(new DMesh3(thick)) {
                TargetEdgeLength = edge,
                CleanFallbackCandidateProbe = (c, _) => { ++probeCalls; return c; }
            };
            Assert.Equal(QuadRemeshStatus.Success, qrThick.Compute());
            Assert.Null(qrThick.NotCleanReason);
            Assert.True(qrThick.VolumeRatio >= QuadRemesher.MinCleanVolumeRatio, $"VolumeRatio={qrThick.VolumeRatio}");
            Assert.Equal(0, probeCalls);

            var thickNoFb = new QuadRemesher(new DMesh3(thick)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, thickNoFb.Compute());
            AssertBitIdentical(thickNoFb, qrThick);

            // Existing gating conditions on plate2 (which triggers by default):
            // RetryNotClean = false, RemeshedCopyKeepsWalls = false, ResultCheck = Off, PureQuads = true, Field != null
            DMesh3 plate = MakeBox(1.0, 0.3119, 0.0169);
            double pEdge = 0.1398;

            void AssertSkipped(Action<QuadRemesher> configure, bool expectChecked)
            {
                int calls = 0;
                var q = new QuadRemesher(new DMesh3(plate)) {
                    TargetEdgeLength = pEdge,
                    CleanFallbackCandidateProbe = (c, _) => { ++calls; return c; }
                };
                configure(q);
                q.Compute();
                Assert.Equal(0, calls);

                var qNo = new QuadRemesher(new DMesh3(plate)) {
                    TargetEdgeLength = pEdge,
                    EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
                };
                configure(qNo);
                qNo.Compute();
                AssertBitIdentical(qNo, q);
                if (!expectChecked) Assert.True(double.IsNaN(q.VolumeRatio));
            }

            AssertSkipped(q => q.RetryNotClean = false, expectChecked: true);
            AssertSkipped(q => q.RemeshedCopyKeepsWalls = false, expectChecked: true);
            AssertSkipped(q => q.ResultCheck = QuadResultCheckMode.Off, expectChecked: false);
            AssertSkipped(q => q.PureQuads = true, expectChecked: true);

            var cf = new CrossField(plate);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            AssertSkipped(q => q.Field = cf, expectChecked: true);
        }

        // ---- 5. Case where no variant is accepted (natural + every rejection gate) ----

        [Fact]
        public void NoVariantAccepted_FirstResultStaysBitForBitUnchanged()
        {
            // Natural procedural case: clean Success with VolumeRatio ~= 0.880 (< 0.90), no variant passes all gates
            DMesh3 bar = MakeBox(1.0, 0.18, 0.18);
            double edge = 0.14;

            var without = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, without.Compute());
            Assert.Null(without.NotCleanReason);
            Assert.True(without.VolumeRatio < QuadRemesher.MinCleanVolumeRatio, $"VolumeRatio={without.VolumeRatio}");

            int probed = 0;
            var with = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                CleanFallbackCandidateProbe = (c, _) => { ++probed; return c; }
            };
            Assert.Equal(QuadRemeshStatus.Success, with.Compute());
            Assert.True(probed > 0, "expected volume fallback to evaluate variants");
            AssertBitIdentical(without, with);
        }

        [Fact]
        public void RejectionGates_VolumeUpperBound_MinImprovement_AndDensityBounds_Enforced()
        {
            // Bar 1.0 x 0.18 x 0.18 @ 0.14 has base VolumeRatio ~= 0.880 (baseVolErr ~= 0.120).
            // Target faces = (2*(0.18 + 0.18 + 0.0324)) / 0.14^2 ~= 40.04 -> [0.5, 2.0] is [21, 80] faces.
            DMesh3 bar = MakeBox(1.0, 0.18, 0.18);
            double edge = 0.14;

            var baseline = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, baseline.Compute());
            Assert.InRange(baseline.VolumeRatio, 0.85, 0.895);

            // (a) Candidate with VolumeRatio > 1.10 must be rejected even when it improves |1 - VolumeRatio| by >> 0.02.
            // Use plate2 (base VolumeRatio ~= 0.382, baseVolErr ~= 0.618): a 1.13x volume box has candVolErr = 0.13,
            // gain ~= 0.488 >= 0.02, Hausdorff ~= 0.008 edges, and 40 faces (target ~= 34), so ONLY MaxVolumeFallbackRatio rejects it.
            DMesh3 plate = MakeBox(1.0, 0.3119, 0.0169);
            double plateEdge = 0.1398;
            var plateBase = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = plateEdge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, plateBase.Compute());
            Assert.True(plateBase.VolumeRatio < 0.50, $"expected low base volume, got {plateBase.VolumeRatio}");

            DPolyMesh tooBig = MakeBoxPoly(1.0, 0.3119, 0.0169 * 1.13, nx: 6, ny: 2, nz: 1); // 40 faces, VolumeRatio = 1.13
            var qrBig = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = plateEdge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => tooBig
            };
            Assert.Equal(QuadRemeshStatus.Success, qrBig.Compute());
            AssertBitIdentical(plateBase, qrBig);

            // (a2) Candidate with VolumeRatio < 0.75 (0.70x on plate2 -> gain ~= 0.318 >= 0.02) must also be rejected
            DPolyMesh tooSmall = MakeBoxPoly(1.0, 0.3119, 0.0169 * 0.70, nx: 6, ny: 2, nz: 1); // 40 faces, VolumeRatio = 0.70
            var qrSmall = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = plateEdge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => tooSmall
            };
            Assert.Equal(QuadRemeshStatus.Success, qrSmall.Compute());
            AssertBitIdentical(plateBase, qrSmall);

            // (b) Candidate with improvement < 0.02 (vol ratio ~= 0.890 -> gain ~= 0.010 < 0.02) must be rejected
            DPolyMesh tinyGain = MakeBoxPoly(1.0, 0.1698, 0.1698, nx: 6, ny: 2, nz: 2); // (0.1698/0.18)^2 ~= 0.890
            var qrTiny = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => tinyGain
            };
            Assert.Equal(QuadRemeshStatus.Success, qrTiny.Compute());
            AssertBitIdentical(baseline, qrTiny);

            // (c) Candidate with face count > 2.0 * target (nx=12, ny=3, nz=3 -> 2*(36+36+9) = 162 faces > 80) must be rejected
            DPolyMesh tooDense = MakeBoxPoly(1.0, 0.18, 0.18, nx: 12, ny: 3, nz: 3);
            var qrDense = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => tooDense
            };
            Assert.Equal(QuadRemeshStatus.Success, qrDense.Compute());
            AssertBitIdentical(baseline, qrDense);

            // (d) Candidate with face count < 0.5 * target (nx=2, ny=1, nz=1 -> 10 faces < 21) must be rejected
            DPolyMesh tooCoarse = MakeBoxPoly(1.0, 0.18, 0.18, nx: 2, ny: 1, nz: 1);
            var qrCoarse = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => tooCoarse
            };
            Assert.Equal(QuadRemeshStatus.Success, qrCoarse.Compute());
            AssertBitIdentical(baseline, qrCoarse);

            // (e) Control: exact box with valid face count (56 faces in [21, 80], vol ratio = 1.0) IS accepted
            DPolyMesh validBox = MakeBoxPoly(1.0, 0.18, 0.18, nx: 6, ny: 2, nz: 2);
            var qrValid = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => validBox
            };
            Assert.Equal(QuadRemeshStatus.Success, qrValid.Compute());
            Assert.Equal(Hash(validBox), Hash(qrValid.Result));
        }

        // ---- 5b. The gates "clean" and "no crossings": a candidate with the right volume that breaks exactly one of them ----

        static DPolyMesh Joined(params DPolyMesh[] parts)
        {
            var r = new DPolyMesh();
            foreach (DPolyMesh q in parts) {
                int b = r.VertexCount;
                for (int v = 0; v < q.VertexCount; ++v) r.AppendVertex(q.GetVertex(v));
                for (int f = 0; f < q.FaceCount; ++f) r.AppendFace(Array.ConvertAll(q.GetFace(f), v => v + b), 0);
            }
            return r;
        }

        static (QuadRemesher Base, QuadRemesher With) WithCandidate(DMesh3 m, double edge, DPolyMesh candidate)
        {
            var without = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None };
            Assert.Equal(QuadRemeshStatus.Success, without.Compute());
            Assert.True(without.NotCleanReason == null && without.VolumeRatio < 0.89, without.NotCleanReason + " " + without.VolumeRatio);
            int seen = 0;
            var with = new QuadRemesher(new DMesh3(m)) {
                TargetEdgeLength = edge, EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => { ++seen; return candidate; }
            };
            Assert.Equal(QuadRemeshStatus.Success, with.Compute());
            Assert.True(seen > 0, "no candidate was asked for");
            return (without, with);
        }

        [Fact]
        public void RejectionGates_TooFarAway_IsRefused()
        {
            // the exact bar, moved by 1.2 edges: volume, faces and topology are right
            var (without, with) = WithCandidate(MakeBox(1.0, 0.18, 0.18), 0.14, MakeBoxPoly(1.0, 0.18, 0.18, 6, 2, 2, new Vector3d(0, 1.2 * 0.14, 0)));
            AssertBitIdentical(without, with);
        }

        [Fact]
        public void RejectionGates_CrossingParts_AreRefused()
        {
            // two plates with a narrow gap; the candidate has both, moved into each other: the volume is right, nothing is folded or far away
            DMesh3 m = MakeBox(1.0, 0.5, 0.03);
            DMesh3 other = MakeBox(1.0, 0.5, 0.03);
            MeshTransforms.Translate(other, new Vector3d(0, 0, 0.05));
            MeshEditor.Append(m, other);
            DPolyMesh apart = Joined(MakeBoxPoly(1.0, 0.5, 0.03, 7, 4, 1), MakeBoxPoly(1.0, 0.5, 0.03, 7, 4, 1, new Vector3d(0, 0, 0.05)));
            DPolyMesh crossed = Joined(MakeBoxPoly(1.0, 0.5, 0.03, 7, 4, 1), MakeBoxPoly(1.0, 0.5, 0.03, 7, 4, 1, new Vector3d(0.02, 0.02, 0.02)));
            var (without, with) = WithCandidate(m, 0.14, crossed);
            AssertBitIdentical(without, with);
            Assert.Same(apart, WithCandidate(m, 0.14, apart).With.Result);     // (only the crossing was wrong)
        }

        // ---- 5c. Rescued unclean results and SizeFunction target face count (PR #4842 review) ----

        [Fact]
        public void ExtrudedU_RescuedResultBelow90_IsCheckedByVolumeFallback()
        {
            DMesh3 u = MakeUWall(w: 0.04, h: 0.3);
            double edge = 0.14;
            var qr = new QuadRemesher(new DMesh3(u)) { TargetEdgeLength = edge };
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.Null(qr.NotCleanReason);
            Assert.Equal(0, qr.FoldedFaces);
            Assert.Equal(0, qr.SelfIntersections);
            Assert.True(qr.VolumeRatio >= 0.90, $"expected extruded U VolumeRatio >= 0.90, got {qr.VolumeRatio}");
            Assert.True(qr.ResultDistance <= qr.MaxResultDistance, $"ResultDistance={qr.ResultDistance}");
            Assert.Equal(2, PolyMeshMetrics.Compute(qr.Result).EulerCharacteristic);
            Assert.True(PolyMeshMetrics.Compute(qr.Result).IsManifold);
        }

        [Fact]
        public void ExtrudedL_WithSizeFunction_CountsTargetFacesFromSizeFunction()
        {
            DMesh3 l = MakeLWall(w: 0.04, h: 0.3, legY: 0.6);
            double edge = 0.14;
            var qr = new QuadRemesher(new DMesh3(l)) {
                TargetEdgeLength = edge,
                SizeFunction = _ => 0.6 * edge
            };
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.Null(qr.NotCleanReason);
            Assert.Equal(0, qr.FoldedFaces);
            Assert.Equal(0, qr.SelfIntersections);
            Assert.True(qr.VolumeRatio >= 0.90, $"expected extruded L with SizeFunction VolumeRatio >= 0.90, got {qr.VolumeRatio}");
            Assert.True(qr.ResultDistance <= qr.MaxResultDistance, $"ResultDistance={qr.ResultDistance}");
            Assert.Equal(2, PolyMeshMetrics.Compute(qr.Result).EulerCharacteristic);
            Assert.True(PolyMeshMetrics.Compute(qr.Result).IsManifold);
        }

        // ---- 6. Tie-breaking: equal volume prefers smaller distance, then fixed variant order ----

        [Fact]
        public void TieBreak_EqualVolumePrefersSmallerDistance_ThenFixedOrder()
        {
            DMesh3 bar = MakeBox(1.0, 0.18, 0.18);
            double edge = 0.14;

            // Pure Y shift keeps x-coordinates and edge vectors identical, so RatioOfVolumes is bit-for-bit equal
            // while ResultDistance is larger on shifted than on centered.
            DPolyMesh shifted = MakeBoxPoly(1.0, 0.18, 0.18, nx: 6, ny: 2, nz: 2, offset: new Vector3d(0, 0.03, 0));
            DPolyMesh centered = MakeBoxPoly(1.0, 0.18, 0.18, nx: 6, ny: 2, nz: 2, offset: Vector3d.Zero);
            Assert.Equal(
                BitConverter.DoubleToInt64Bits(QuadRemesher.RatioOfVolumes(shifted.ToDMesh3(out int[] _), bar)),
                BitConverter.DoubleToInt64Bits(QuadRemesher.RatioOfVolumes(centered.ToDMesh3(out int[] _), bar)));

            // Part A: shifted comes 1st, centered 2nd -> centered must win by smaller ResultDistance
            int seenA = 0;
            var qrDist = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain | QuadRemesher.CleanFallbackSteps.GuardedExtract | QuadRemesher.CleanFallbackSteps.CurvatureRun,
                CleanFallbackCandidateProbe = (_, _) => ++seenA == 1 ? shifted : centered
            };
            Assert.Equal(QuadRemeshStatus.Success, qrDist.Compute());
            Assert.True(seenA >= 2, $"expected at least 2 variants evaluated, got {seenA}");
            Assert.True(ReferenceEquals(centered, qrDist.Result));

            // Part B: two distinct instances with identical geometry (equal VolumeRatio AND equal ResultDistance)
            // -> 1st variant in fixed order must win (not overwritten by 2nd)
            DPolyMesh twinA = MakeBoxPoly(1.0, 0.18, 0.18, nx: 6, ny: 2, nz: 2, offset: Vector3d.Zero);
            DPolyMesh twinB = MakeBoxPoly(1.0, 0.18, 0.18, nx: 6, ny: 2, nz: 2, offset: Vector3d.Zero);
            Assert.False(ReferenceEquals(twinA, twinB));

            int seenB = 0;
            var qrOrder = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain | QuadRemesher.CleanFallbackSteps.GuardedExtract | QuadRemesher.CleanFallbackSteps.CurvatureRun,
                CleanFallbackCandidateProbe = (_, _) => ++seenB == 1 ? twinA : twinB
            };
            Assert.Equal(QuadRemeshStatus.Success, qrOrder.Compute());
            Assert.True(seenB >= 2, $"expected at least 2 variants evaluated, got {seenB}");
            Assert.True(ReferenceEquals(twinA, qrOrder.Result));
        }

        // ---- 7. Zero or NaN volume ----

        [Fact]
        public void ZeroAndNaNVolume_HandledSafely()
        {
            // (a) Zero net input volume (two identical boxes, one reversed -> RatioOfVolumes == NaN): fallback must not run
            DMesh3 cube = MakeBox(0.5, 0.5, 0.5);
            DMesh3 zeroNet = new DMesh3(cube);
            DMesh3 inverted = new DMesh3(cube);
            inverted.ReverseOrientation();
            MeshTransforms.Translate(inverted, new Vector3d(1.0, 0, 0));
            MeshEditor.Append(zeroNet, inverted);

            int probeCalls = 0;
            var qrZeroNet = new QuadRemesher(new DMesh3(zeroNet)) {
                TargetEdgeLength = 0.15,
                CleanFallbackCandidateProbe = (c, _) => { ++probeCalls; return c; }
            };
            Assert.Equal(QuadRemeshStatus.Success, qrZeroNet.Compute());
            Assert.True(double.IsNaN(qrZeroNet.VolumeRatio));
            Assert.Equal(0, probeCalls);

            // (b) Zero-volume candidate (flattened closed box -> VolumeRatio ~= 0) must be rejected cleanly
            DMesh3 bar = MakeBox(1.0, 0.18, 0.18);
            var baseline = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = 0.14,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.Success, baseline.Compute());

            DPolyMesh flat = MakeBoxPoly(1.0, 0.18, 1e-12, nx: 6, ny: 2, nz: 2);
            var qrFlat = new QuadRemesher(new DMesh3(bar)) {
                TargetEdgeLength = 0.14,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CreasePlain,
                CleanFallbackCandidateProbe = (_, _) => flat
            };
            Assert.Equal(QuadRemeshStatus.Success, qrFlat.Compute());
            AssertBitIdentical(baseline, qrFlat);
        }

        // ---- 8. Cancellation during extra runs ----

        [Fact]
        public void CancelDuringExtraRuns_StopsPromptlyAndReturnsCancelled()
        {
            DMesh3 plate = MakeBox(1.0, 0.3119, 0.0169);
            double edge = 0.1398;

            // (a) Cancel via Progress when retry_volume_copy stage starts (before RemeshedCopy / variants run)
            using (var cts = new CancellationTokenSource()) {
                int candCalls = 0;
                var qr = new QuadRemesher(new DMesh3(plate)) {
                    TargetEdgeLength = edge,
                    Cancellation = cts.Token,
                    Progress = new ProgressSync(p => { if (p.Stage == "retry_volume_copy") cts.Cancel(); }),
                    CleanFallbackCandidateProbe = (c, _) => { ++candCalls; return c; }
                };
                Assert.Equal(QuadRemeshStatus.Cancelled, qr.Compute());
                Assert.Null(qr.Result);
                Assert.True(double.IsNaN(qr.VolumeRatio));
                Assert.Equal(0, candCalls);
            }

            // (b) Cancel mid-way through extra variants (on 1st evaluated variant) -> stops without running all variants
            using (var cts = new CancellationTokenSource()) {
                int evalCount = 0;
                var qr = new QuadRemesher(new DMesh3(plate)) {
                    TargetEdgeLength = edge,
                    Cancellation = cts.Token,
                    CleanFallbackResultProbe = (_, _) => {
                        if (++evalCount == 1) cts.Cancel();
                    }
                };
                Assert.Equal(QuadRemeshStatus.Cancelled, qr.Compute());
                Assert.Null(qr.Result);
                Assert.True(double.IsNaN(qr.VolumeRatio));
                Assert.Equal(1, evalCount);
            }
        }

        sealed class ProgressSync : IProgress<OperationProgress>
        {
            readonly Action<OperationProgress> onReport;
            public ProgressSync(Action<OperationProgress> onReport) { this.onReport = onReport; }
            public void Report(OperationProgress value) => onReport(value);
        }

        // ---- 9. Reuse of one instance ----

        [Fact]
        public void ReuseOneInstance_ThinThenThickThenThin_MatchesFreshInstances()
        {
            DMesh3 plate = MakeBox(1.0, 0.3119, 0.0169);
            DMesh3 thick = MakeBox(1.0, 0.8, 0.6);

            var freshPlate = new QuadRemesher(new DMesh3(plate)) { TargetEdgeLength = 0.1398 };
            Assert.Equal(QuadRemeshStatus.Success, freshPlate.Compute());
            Assert.True(freshPlate.VolumeRatio >= 0.90);

            var freshThick = new QuadRemesher(new DMesh3(thick)) { TargetEdgeLength = 0.15 };
            Assert.Equal(QuadRemeshStatus.Success, freshThick.Compute());
            Assert.True(freshThick.VolumeRatio >= 0.90);

            // Reuse one instance across thin -> thick -> thin -> Off -> thin
            var qr = new QuadRemesher(new DMesh3(plate)) { TargetEdgeLength = 0.1398 };
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            AssertBitIdentical(freshPlate, qr);
            Assert.Equal(0.0, qr.CurvatureAlignment);
            Assert.False(qr.AlignCreases);
            Assert.Equal(30.0, qr.CreaseAngleDegrees);

            qr.Mesh = new DMesh3(thick);
            qr.TargetEdgeLength = 0.15;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            AssertBitIdentical(freshThick, qr);

            qr.Mesh = new DMesh3(plate);
            qr.TargetEdgeLength = 0.1398;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            AssertBitIdentical(freshPlate, qr);

            qr.ResultCheck = QuadResultCheckMode.Off;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.True(double.IsNaN(qr.VolumeRatio));

            qr.ResultCheck = QuadResultCheckMode.RefuseFolded;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            AssertBitIdentical(freshPlate, qr);

            // Also verify CurvatureAlignment stays restored to 0.0 when a CurvatureRun (CurvatureAlignment = 1.0) candidate wins
            DPolyMesh plateBox = MakeBoxPoly(1.0, 0.3119, 0.0169, nx: 6, ny: 2, nz: 1);
            qr.EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.CurvatureRun;
            qr.CleanFallbackCandidateProbe = (_, _) => plateBox;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.True(ReferenceEquals(plateBox, qr.Result));
            Assert.Equal(0.0, qr.CurvatureAlignment);
            qr.CleanFallbackCandidateProbe = null;
            qr.EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.All;
            qr.Mesh = new DMesh3(thick);
            qr.TargetEdgeLength = 0.15;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            AssertBitIdentical(freshThick, qr);
        }

        // ---- 10. Determinism (1 vs multi-thread) and Similarity.All() / 2^k scale invariance ----

        [Fact]
        public void ThinPlate_SerialEqualsParallel_AndSimilarityAllPowerOfTwoExact()
        {
            DMesh3 plate = MakeBox(1.0, 0.3119, 0.0169);
            double edge = 0.1398;

            var serial = new QuadRemesher(new DMesh3(plate)) { TargetEdgeLength = edge, Parallel = false };
            var parallel = new QuadRemesher(new DMesh3(plate)) { TargetEdgeLength = edge, Parallel = true };
            Assert.Equal(QuadRemeshStatus.Success, serial.Compute());
            Assert.Equal(QuadRemeshStatus.Success, parallel.Compute());
            AssertCleanClosedInBounds(serial, plate, edge, expectedEuler: 2, expectedComponents: 1);
            AssertBitIdentical(serial, parallel);

            long expectedVolBits = BitConverter.DoubleToInt64Bits(serial.VolumeRatio);
            long expectedDistBits = BitConverter.DoubleToInt64Bits(serial.ResultDistance);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(plate, s);
                double movedEdge = s.ApplyLength(edge);
                var qrS = new QuadRemesher(moved) { TargetEdgeLength = movedEdge };
                qrS.Compute();
                AssertCleanClosedInBounds(qrS, moved, movedEdge, expectedEuler: 2, expectedComponents: 1);
                Assert.True(qrS.VolumeRatio >= 0.90, $"{s.Name}: VolumeRatio={qrS.VolumeRatio}");
                if (s.IsExact) {
                    Assert.Equal(expectedVolBits, BitConverter.DoubleToInt64Bits(qrS.VolumeRatio));
                    Assert.Equal(expectedDistBits, BitConverter.DoubleToInt64Bits(qrS.ResultDistance));
                    Assert.Equal(serial.Result.VertexCount, qrS.Result.VertexCount);
                    Assert.Equal(serial.Result.FaceCount, qrS.Result.FaceCount);
                    for (int v = 0; v < serial.Result.VertexCount; ++v) {
                        Vector3d expected = serial.Result.GetVertex(v);
                        Vector3d got = qrS.Result.GetVertex(v);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(s.Scale * expected.x), BitConverter.DoubleToInt64Bits(got.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(s.Scale * expected.y), BitConverter.DoubleToInt64Bits(got.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(s.Scale * expected.z), BitConverter.DoubleToInt64Bits(got.z));
                    }
                }
            }
        }
    }
}
