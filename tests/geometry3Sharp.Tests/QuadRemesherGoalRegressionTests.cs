// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#pragma warning disable G3EXP004
using System;
using System.Collections.Generic;
using System.IO;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, invariance, reuse, determinism, and self-intersection tests for the
    /// QuadRemesher default-path improvements (feat/quad-goal, #2535, PR #4811).
    /// All test meshes are generated procedurally.
    /// </summary>
    public class QuadRemesherGoalRegressionTests
    {
        static DMesh3 MakeBox(double sx, double sy, double sz)
            => new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx / 2, sy / 2, sz / 2))
            }.Generate().MakeDMesh();

        static DMesh3 Extrude2D(Vector2d[] p, int[] caps, double h)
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

        static DMesh3 MakeU(double w, double h)
        {
            var p = new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0.5),
                new Vector2d(1 - w, 0.5), new Vector2d(1 - w, w), new Vector2d(w, w),
                new Vector2d(w, 0.5), new Vector2d(0, 0.5)
            };
            int[] caps = { 0, 1, 4, 1, 2, 4, 2, 3, 4, 0, 4, 5, 0, 5, 7, 5, 6, 7 };
            return Extrude2D(p, caps, h);
        }

        static DMesh3 MakeSlot(double w, double h)
        {
            double sx = 1.0, sy = 0.6;
            var p = new[] {
                new Vector2d(0, 0), new Vector2d(sx, 0), new Vector2d(sx, sy), new Vector2d(0, sy),
                new Vector2d(0, sy - w), new Vector2d(sx - w, sy - w), new Vector2d(sx - w, w), new Vector2d(0, w)
            };
            int[] caps = { 0, 1, 6, 1, 2, 6, 2, 5, 6, 2, 3, 5, 3, 4, 5, 0, 6, 7 };
            return Extrude2D(p, caps, h);
        }

        static DMesh3 MakeHollowCollar(double rInner, double rOuter, double height, int segs)
        {
            var m = new DMesh3();
            int ring = segs;
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                m.AppendVertex(new Vector3d(rOuter * Math.Cos(a), rOuter * Math.Sin(a), 0));
            }
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                m.AppendVertex(new Vector3d(rOuter * Math.Cos(a), rOuter * Math.Sin(a), height));
            }
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                m.AppendVertex(new Vector3d(rInner * Math.Cos(a), rInner * Math.Sin(a), 0));
            }
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                m.AppendVertex(new Vector3d(rInner * Math.Cos(a), rInner * Math.Sin(a), height));
            }
            for (int i = 0; i < segs; ++i) {
                int j = (i + 1) % segs;
                int ob0 = i, ob1 = j;
                int ot0 = ring + i, ot1 = ring + j;
                int ib0 = 2 * ring + i, ib1 = 2 * ring + j;
                int it0 = 3 * ring + i, it1 = 3 * ring + j;
                m.AppendTriangle(ob0, ob1, ot1);
                m.AppendTriangle(ob0, ot1, ot0);
                m.AppendTriangle(ib1, ib0, it0);
                m.AppendTriangle(ib1, it0, it1);
                m.AppendTriangle(ot0, ot1, it1);
                m.AppendTriangle(ot0, it1, it0);
                m.AppendTriangle(ob1, ob0, ib0);
                m.AppendTriangle(ob1, ib0, ib1);
            }
            Assert.True(m.IsClosed());
            Assert.True(Invariance.Volume(m) > 0);
            return m;
        }

        static DMesh3 MakeRing(double rOuter, double wall, double height, int segs)
            => MakeHollowCollar(rOuter - wall, rOuter, height, segs);

        static DPolyMesh MakeTorusPoly(double majorR, double minorR, int major, int minor)
        {
            var p = new DPolyMesh();
            var id = new int[major, minor];
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    double u = 2.0 * Math.PI * i / major, v = 2.0 * Math.PI * j / minor;
                    id[i, j] = p.AppendVertex(new Vector3d(
                        (majorR + minorR * Math.Cos(v)) * Math.Cos(u),
                        (majorR + minorR * Math.Cos(v)) * Math.Sin(u),
                        minorR * Math.Sin(v)));
                }
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    int i2 = (i + 1) % major, j2 = (j + 1) % minor;
                    p.AppendFace(new[] { id[i, j], id[i2, j], id[i2, j2], id[i, j2] }, 0);
                }
            return p;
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

        static void AssertCleanClosed(QuadRemesher qr, DMesh3 input, int expectedEuler)
        {
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.NotNull(qr.Result);
            Assert.True(qr.Result.FaceCount > 0);
            Assert.Null(qr.NotCleanReason);
            Assert.Equal(0, qr.FoldedFaces);
            Assert.Equal(0, qr.SelfIntersections);
            Assert.True(qr.VolumeRatio >= 0.75, $"VolumeRatio={qr.VolumeRatio}");
            Assert.True(qr.ResultDistance <= 1.0, $"ResultDistance={qr.ResultDistance}");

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
            Assert.Equal(QuadRemesher.ConnectedComponentCount(input), QuadRemesher.ConnectedComponentCount(qr.Result));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(tris));
        }

        static void AssertFallbackIsSolo(DMesh3 mesh, double edge, int expectedEuler, QuadRemesher.CleanFallbackSteps step, Action<QuadRemesher> extraChecks = null)
        {
            var qr = new QuadRemesher(new DMesh3(mesh)) { TargetEdgeLength = edge };
            qr.Compute();
            AssertCleanClosed(qr, mesh, expectedEuler);
            Assert.True(qr.RemeshedRun);
            Assert.Equal(0.0, qr.CurvatureAlignment);
            Assert.False(qr.AlignCreases);
            Assert.False(qr.PreserveCreases);
            Assert.Equal(30.0, qr.CreaseAngleDegrees);
            Assert.Equal(edge, qr.TargetEdgeLength);
            extraChecks?.Invoke(qr);

            var without = new QuadRemesher(new DMesh3(mesh)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.All & ~step
            };
            without.Compute();
            Assert.False(without.Status == QuadRemeshStatus.Success && without.NotCleanReason == null && without.SelfIntersections == 0,
                $"expected switching off {step} alone to fail, but got {without.Status} nc={without.NotCleanReason} si={without.SelfIntersections}");
        }

        // ---- End-to-end fallback tests (each fails when that fallback alone is switched off, all assert 0 crossings) ----

        [Fact]
        public void ThinSharpPlate_DefaultPath_ClosesCleanly()
        {
            // Longest edge of 1.2 x 1.2 x 0.02 box is sqrt(2)*1.2 ~= 1.697 in [1, 2), so unscaled path runs.
            // Without the new fallbacks this returns NoFaces; with defaults it closes cleanly with 0 crossings.
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            double edge = 0.2;

            var qr = new QuadRemesher(plate) { TargetEdgeLength = edge };
            qr.Compute();
            AssertCleanClosed(qr, plate, 2);
            Assert.True(qr.RemeshedRun);
            Assert.Equal(0.0, qr.CurvatureAlignment);
            Assert.False(qr.AlignCreases);
            Assert.Equal(30.0, qr.CreaseAngleDegrees);

            var withoutAll = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            Assert.Equal(QuadRemeshStatus.NoFaces, withoutAll.Compute());
        }

        [Fact]
        public void CurvatureRunFallback_ClosesCleanly_AndRestoresCurvatureAlignment()
        {
            DMesh3 slot = MakeSlot(0.0251, 0.3441);
            AssertFallbackIsSolo(slot, 0.1475, 2, QuadRemesher.CleanFallbackSteps.CurvatureRun,
                qr => Assert.Equal(0.0, qr.CurvatureAlignment));
        }

        [Fact]
        public void GuardedExtractionFallback_ClosesCleanly()
        {
            DMesh3 u = MakeU(0.0155, 0.325);
            AssertFallbackIsSolo(u, 0.128, 2, QuadRemesher.CleanFallbackSteps.GuardedExtract);
        }

        [Fact]
        public void Coarsen0PlainFallback_ClosesCleanly()
        {
            DMesh3 ring = MakeRing(rOuter: 0.5, wall: 0.021, height: 0.307, segs: 40);
            AssertFallbackIsSolo(ring, 0.0906, 0, QuadRemesher.CleanFallbackSteps.Coarsen0Plain);
        }

        [Fact]
        public void Coarsen05ParallelTransportFallback_ClosesCleanly()
        {
            DMesh3 u = MakeU(0.0777, 0.1349);
            AssertFallbackIsSolo(u, 0.138, 2, QuadRemesher.CleanFallbackSteps.Coarsen05Pt);
        }

        [Fact]
        public void Coarsen0ParallelTransportFallback_ClosesCleanly()
        {
            DMesh3 ring = MakeRing(rOuter: 0.5, wall: 0.0305, height: 0.4264, segs: 32);
            AssertFallbackIsSolo(ring, 0.1292, 0, QuadRemesher.CleanFallbackSteps.Coarsen0Pt);
        }

        [Fact]
        public void Coarsen07ParallelTransportFallback_ClosesCleanly()
        {
            DMesh3 slot = MakeSlot(0.0337, 0.3758);
            AssertFallbackIsSolo(slot, 0.1134, 2, QuadRemesher.CleanFallbackSteps.Coarsen07Pt);
        }

        // ---- PureQuads skips guarded/coarsening variants & wrong-Euler candidate is rejected ----

        [Fact]
        public void PureQuads_SkipsCoarseningAndGuardedVariants()
        {
            DMesh3 u = MakeU(0.0194, 0.305);
            var seen = new List<string>();
            var qr = new QuadRemesher(u) {
                TargetEdgeLength = 0.135,
                PureQuads = true,
                CleanFallbackResultProbe = (tag, _) => seen.Add(tag)
            };
            qr.Compute();

            Assert.NotEmpty(seen);
            Assert.NotEqual(PureQuadStatus.Success, qr.PureQuadStatus);
            Assert.All(seen, tag => Assert.EndsWith("_plain", tag));
        }

        [Fact]
        public void FallbackCandidate_WrongEulerCharacteristic_IsNotTaken()
        {
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            DPolyMesh wrongGenus = MakeTorusPoly(0.4, 0.1, 16, 8);
            Assert.NotNull(QuadRemesher.TopologyRefusal(wrongGenus, plate));
            int probed = 0, measured = 0;

            var qr = new QuadRemesher(plate) {
                TargetEdgeLength = 0.2,
                CleanFallbackCandidateProbe = (cand, _) => {
                    ++probed;
                    return wrongGenus;
                },
                CleanFallbackResultProbe = (_, _) => ++measured
            };
            QuadRemeshStatus status = qr.Compute();

            Assert.True(probed > 0, "expected fallback candidate probe to run");
            Assert.Equal(0, measured);
            Assert.Equal(QuadRemeshStatus.NoFaces, status);
            Assert.False(ReferenceEquals(qr.Result, wrongGenus));
        }

        // ---- Point 3: refuse crossing fallback candidates ----

        [Fact]
        public void Fallback_AllVariantsCross_ReturnsSameResultBitForBitAsWithoutFallbacks()
        {
            DMesh3 plate = MakeBox(20.0, 20.0, 0.05);
            double edge = 2.0;

            var without = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = edge,
                EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
            };
            without.Compute();

            var crossed = new List<string>();
            var with = new QuadRemesher(new DMesh3(plate)) {
                TargetEdgeLength = edge,
                CleanFallbackResultProbe = (tag, si) => {
                    if (si > 0) crossed.Add(tag + ":" + si);
                }
            };
            with.Compute();

            Assert.NotEmpty(crossed);
            Assert.Equal(without.Status, with.Status);
            Assert.Equal(without.Error, with.Error);
            Assert.Equal(without.NotCleanReason, with.NotCleanReason);
            Assert.Equal(without.FoldedFaces, with.FoldedFaces);
            Assert.Equal(without.SelfIntersections, with.SelfIntersections);
            Assert.Equal(BitConverter.DoubleToInt64Bits(without.VolumeRatio), BitConverter.DoubleToInt64Bits(with.VolumeRatio));
            Assert.Equal(BitConverter.DoubleToInt64Bits(without.ResultDistance), BitConverter.DoubleToInt64Bits(with.ResultDistance));
            Assert.Equal(BitConverter.DoubleToInt64Bits(without.SuggestedEdgeLength), BitConverter.DoubleToInt64Bits(with.SuggestedEdgeLength));
            Assert.Equal(without.FinerScale, with.FinerScale);
            Assert.Equal(without.RemeshedRun, with.RemeshedRun);
            Assert.Equal(Hash(without.Result), Hash(with.Result));
        }

        [Fact]
        public void Fallback_EarlierVariantCrosses_LaterZeroCrossingVariantWins()
        {
            DMesh3 u = MakeU(0.0194, 0.305);
            var events = new List<(string Tag, int Si)>();
            var qr = new QuadRemesher(u) {
                TargetEdgeLength = 0.135,
                CleanFallbackResultProbe = (tag, si) => events.Add((tag, si))
            };
            qr.Compute();

            AssertCleanClosed(qr, u, 2);
            int firstCross = events.FindIndex(e => e.Si > 0);
            int winIdx = events.FindIndex(e => e.Si == 0);
            Assert.True(firstCross >= 0, "expected an earlier fallback variant to cross");
            Assert.True(winIdx > firstCross, $"expected a later variant to win after crossing (firstCross={firstCross}, winIdx={winIdx})");
        }

        // ---- Point 2: SelfIntersections reported on old-path Success, -1 when unchecked, reset on reuse ----

        [Fact]
        public void SelfIntersections_ReportedOnOldPathSuccess_UncheckedIsMinusOne_AndResetOnReuse()
        {
            var candidates = new (Func<DMesh3> Make, double Edge)[] {
                (() => MakeSlot(0.0894, 0.2108), 0.0991),
                (() => MakeSlot(0.0688, 0.1351), 0.1302),
                (() => MakeU(0.0667, 0.3002), 0.1309),
                (() => MakeRing(rOuter: 0.5, wall: 0.0609, height: 0.3636, segs: 40), 0.0958),
                (() => MakeRing(rOuter: 0.5, wall: 0.0901, height: 0.1529, segs: 40), 0.1261),
            };

            QuadRemesher qr = null;
            foreach (var c in candidates) {
                var attempt = new QuadRemesher(c.Make()) { TargetEdgeLength = c.Edge, RetryNotClean = false };
                if (attempt.Compute() == QuadRemeshStatus.Success && attempt.NotCleanReason == null && attempt.SelfIntersections > 0) {
                    qr = attempt;
                    break;
                }
            }
            Assert.NotNull(qr);
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.Null(qr.NotCleanReason);
            Assert.True(qr.SelfIntersections > 0, $"expected old-path Success to report crossings, got {qr.SelfIntersections}");
            Assert.Equal(MeshRepairMetrics.SelfIntersections(qr.Result.ToDMesh3(out int[] _)), qr.SelfIntersections);

            // Unchecked mode resets SelfIntersections to -1
            qr.ResultCheck = QuadResultCheckMode.Off;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.Equal(-1, qr.SelfIntersections);

            // Re-enabling check restores the exact crossing count
            qr.ResultCheck = QuadResultCheckMode.RefuseFolded;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.True(qr.SelfIntersections > 0);

            // Switching to a clean mesh resets SelfIntersections to 0
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            qr.Mesh = sphere;
            qr.TargetEdgeLength = 0.15;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.Equal(0, qr.SelfIntersections);
        }

        // ---- VolumeRatio and MinFallbackVolumeRatio (0.75) ----

        [Fact]
        public void Fallback_EarlierVariantLosesTooMuchVolume_LaterVariantWins()
        {
            var candidates = new (Func<DMesh3> Make, double Edge)[] {
                (() => MakeU(0.0428, 0.3111), 0.133),
                (() => MakeSlot(0.0596, 0.2941), 0.119),
                (() => MakeU(0.0486, 0.3393), 0.107),
                (() => MakeBox(1.0, 0.3509, 0.0238), 0.0898),
            };

            int laterWins = 0;
            foreach (var c in candidates) {
                DMesh3 m = c.Make();
                var zeroCrossTags = new List<string>();
                var qr = new QuadRemesher(new DMesh3(m)) {
                    TargetEdgeLength = c.Edge,
                    CleanFallbackResultProbe = (tag, si) => {
                        if (si == 0) zeroCrossTags.Add(tag);
                    }
                };
                qr.Compute();
                if (qr.Status == QuadRemeshStatus.Success) {
                    Assert.True(qr.VolumeRatio >= QuadRemesher.MinFallbackVolumeRatio,
                        $"expected VolumeRatio >= 0.75 on Success, got {qr.VolumeRatio}");
                    if (qr.NotCleanReason == null && qr.SelfIntersections == 0 && zeroCrossTags.Count >= 2) {
                        AssertCleanClosed(qr, m, 2);
                        ++laterWins;
                    }
                }
            }
            Assert.True(laterWins > 0, "expected at least one shape where an earlier 0-crossing candidate was refused for volume and a later variant won");
        }

        [Fact]
        public void Fallback_AllVariantsRefusedForVolume_ReturnsSameResultBitForBitAsWithoutFallbacks()
        {
            var candidates = new (Func<DMesh3> Make, double Edge)[] {
                (() => MakeBox(1.0, 0.076, 0.0533), 0.1338),
                (() => MakeSlot(0.059, 0.0715), 0.096),
                (() => MakeBox(1.0, 0.1226, 0.0623), 0.1469),
            };

            int allRefusedCount = 0;
            foreach (var c in candidates) {
                DMesh3 m = c.Make();
                var without = new QuadRemesher(new DMesh3(m)) {
                    TargetEdgeLength = c.Edge,
                    EnabledCleanFallbacks = QuadRemesher.CleanFallbackSteps.None
                };
                without.Compute();

                var zeroCrossTags = new List<string>();
                var with = new QuadRemesher(new DMesh3(m)) {
                    TargetEdgeLength = c.Edge,
                    CleanFallbackResultProbe = (tag, si) => {
                        if (si == 0) zeroCrossTags.Add(tag);
                    }
                };
                with.Compute();

                if (zeroCrossTags.Count > 0 && with.Status == without.Status) {
                    Assert.Equal(without.Status, with.Status);
                    Assert.Equal(without.Error, with.Error);
                    Assert.Equal(without.NotCleanReason, with.NotCleanReason);
                    Assert.Equal(without.FoldedFaces, with.FoldedFaces);
                    Assert.Equal(without.SelfIntersections, with.SelfIntersections);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(without.VolumeRatio), BitConverter.DoubleToInt64Bits(with.VolumeRatio));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(without.ResultDistance), BitConverter.DoubleToInt64Bits(with.ResultDistance));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(without.SuggestedEdgeLength), BitConverter.DoubleToInt64Bits(with.SuggestedEdgeLength));
                    Assert.Equal(without.FinerScale, with.FinerScale);
                    Assert.Equal(without.RemeshedRun, with.RemeshedRun);
                    Assert.Equal(Hash(without.Result), Hash(with.Result));
                    ++allRefusedCount;
                }
            }
            Assert.True(allRefusedCount > 0, "expected at least one shape where all 0-crossing candidates were refused for volume and output matched no-fallback bit for bit");
        }

        [Fact]
        public void VolumeRatio_OlderPathOnlyMeasured_UncheckedIsNaN_AndResetOnReuse()
        {
            var candidates = new (Func<DMesh3> Make, double Edge)[] {
                (() => MakeBox(1.0, 0.1617, 0.0683), 0.1149),
                (() => MakeBox(1.0, 0.3119, 0.0169), 0.1398),
            };

            QuadRemesher qr = null;
            DMesh3 matchedMesh = null;
            foreach (var c in candidates) {
                DMesh3 m = c.Make();
                // Switch off the wall-keeping copy fallback to exercise the older path's clean low-volume measurement.
                var attempt = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = c.Edge, RemeshedCopyKeepsWalls = false };
                if (attempt.Compute() == QuadRemeshStatus.Success && attempt.NotCleanReason == null && attempt.VolumeRatio < QuadRemesher.MinFallbackVolumeRatio) {
                    qr = attempt;
                    matchedMesh = m;
                    break;
                }
            }
            Assert.NotNull(qr);
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.Null(qr.NotCleanReason);
            Assert.True(qr.VolumeRatio < QuadRemesher.MinFallbackVolumeRatio, $"VolumeRatio={qr.VolumeRatio}");

            DMesh3 tris = qr.Result.ToDMesh3(out int[] _);
            Vector3d o = matchedMesh.GetBounds().Center;
            double vIn = MeshMeasurements.VolumeArea(matchedMesh, matchedMesh.TriangleIndices(), v => matchedMesh.GetVertex(v) - o).x;
            double vOut = MeshMeasurements.VolumeArea(tris, tris.TriangleIndices(), v => tris.GetVertex(v) - o).x;
            Assert.True(Math.Abs(qr.VolumeRatio - vOut / vIn) < 1e-9, $"VolumeRatio={qr.VolumeRatio}, expected={vOut / vIn}");

            // ResultCheck = Off on the same instance resets VolumeRatio to NaN
            qr.ResultCheck = QuadResultCheckMode.Off;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.True(double.IsNaN(qr.VolumeRatio));

            // A second mesh gets its own VolumeRatio
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            qr.ResultCheck = QuadResultCheckMode.RefuseFolded;
            qr.Mesh = sphere;
            qr.TargetEdgeLength = 0.15;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.True(qr.VolumeRatio > 0.9 && qr.VolumeRatio < 1.1, $"sphere VolumeRatio={qr.VolumeRatio}");
        }

        [Fact]
        public void VolumeRatio_Inputs_Invariance_And_Determinism()
        {
            DMesh3 u = MakeU(0.1, 0.3);
            double edge = 0.08;

            var serial = new QuadRemesher(new DMesh3(u)) { TargetEdgeLength = edge, Parallel = false };
            var parallel = new QuadRemesher(new DMesh3(u)) { TargetEdgeLength = edge, Parallel = true };
            Assert.Equal(QuadRemeshStatus.Success, serial.Compute());
            Assert.Equal(QuadRemeshStatus.Success, parallel.Compute());
            Assert.InRange(serial.VolumeRatio, 0.9, 1.0);
            Assert.Equal(BitConverter.DoubleToInt64Bits(serial.VolumeRatio), BitConverter.DoubleToInt64Bits(parallel.VolumeRatio));

            // Turned inside out as a whole: positive, above 0.9
            DMesh3 flipped = new DMesh3(u);
            flipped.ReverseOrientation();
            var qrFlip = new QuadRemesher(flipped) { TargetEdgeLength = edge };
            Assert.Equal(QuadRemeshStatus.Success, qrFlip.Compute());
            Assert.True(qrFlip.VolumeRatio > 0.9, $"flipped VolumeRatio={qrFlip.VolumeRatio}");

            // Open input (one triangle removed): NaN
            DMesh3 open = new DMesh3(u);
            open.RemoveTriangle(0);
            var qrOpen = new QuadRemesher(open) { TargetEdgeLength = edge };
            qrOpen.Compute();
            Assert.True(double.IsNaN(qrOpen.VolumeRatio), $"open VolumeRatio={qrOpen.VolumeRatio}");

            // Equal copy beside it that is inside out (zero net volume): NaN
            DMesh3 zeroVol = new DMesh3(u);
            DMesh3 invertedCopy = new DMesh3(u);
            invertedCopy.ReverseOrientation();
            MeshTransforms.Translate(invertedCopy, new Vector3d(2.0, 0, 0));
            MeshEditor.Append(zeroVol, invertedCopy);
            var qrZero = new QuadRemesher(zeroVol) { TargetEdgeLength = edge };
            Assert.Equal(QuadRemeshStatus.Success, qrZero.Compute());
            Assert.True(double.IsNaN(qrZero.VolumeRatio), $"zero-volume VolumeRatio={qrZero.VolumeRatio}");

            // Over Similarity.All(), exact 2^k scales give the exact same VolumeRatio bit for bit
            long expectedBits = BitConverter.DoubleToInt64Bits(serial.VolumeRatio);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(u, s);
                var qrS = new QuadRemesher(moved) { TargetEdgeLength = s.ApplyLength(edge) };
                Assert.Equal(QuadRemeshStatus.Success, qrS.Compute());
                Assert.True(qrS.VolumeRatio > 0.9, $"{s.Name}: VolumeRatio={qrS.VolumeRatio}");
                if (s.IsExact)
                    Assert.Equal(expectedBits, BitConverter.DoubleToInt64Bits(qrS.VolumeRatio));
            }
        }

        // ---- Algorithm unit tests (normal guard, coarsen normal dot, parallel transport, safe midpoint) ----

        [Fact]
        public void CleanupGraph_NormalGuard_BlocksOppositeNormalCollapseOnly()
        {
            var gUn = new QuadRemesher.PolyGraph();
            int a0 = gUn.Add(new Vector3d(0, 0, 0), new Vector3d(0, 0, 1), 1);
            int b0 = gUn.Add(new Vector3d(0.3, 0, 0), new Vector3d(0, 0, 1), 1);
            int e0 = gUn.Add(new Vector3d(0.15, 1.0, 0), new Vector3d(0, 0, 1), 1);
            gUn.Link(a0, b0); gUn.Link(b0, e0); gUn.Link(e0, a0);

            int c0 = gUn.Add(new Vector3d(2, 0, 0), new Vector3d(0, 0, 1), 1);
            int d0 = gUn.Add(new Vector3d(2, 0, 0.3), new Vector3d(0, 0, -1), 1);
            int f0 = gUn.Add(new Vector3d(2, 1.0, 0.15), new Vector3d(0, 1, 0), 1);
            gUn.Link(c0, d0); gUn.Link(d0, f0); gUn.Link(f0, c0);

            var gGuard = QuadRemesher.CopyGraph(gUn);

            QuadRemesher.CleanupGraph(gUn, s: 1.0, collapseLength: 0.6, out int colUn, out int _);
            Assert.Equal(2, colUn);

            QuadRemesher.CleanupGraph(gGuard, s: 1.0, collapseLength: 0.6, out int colGuard, out int _, preserveCreases: false, normalGuardDot: 0.0);
            Assert.Equal(1, colGuard);
            Assert.True(gGuard.Has(c0, d0), "opposite-normal short edge must not collapse under normalGuardDot = 0.0");
            Assert.False(gGuard.Has(a0, b0), "same-normal short edge should still collapse");
        }

        [Fact]
        public void Extract_WithNormalGuard_ProducesFiniteClosedResultOnThinBox()
        {
            DMesh3 box = MakeBox(1.0, 1.0, 0.08);
            DMesh3 copy = QuadRemesher.RemeshedCopy(box, maxEdge: 0.06, featureAngle: 45.0, keepWalls: true, parallel: false);
            Assert.NotNull(copy);

            var cf = new CrossField(copy) { AlignCreases = true, CreaseAngleDegrees = 45.0 };
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var pf = new PositionField(copy, cf) { TargetEdgeLength = 0.12, Parallel = false };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());

            var qr = new QuadRemesher(copy) { TargetEdgeLength = 0.12 };
            var mExtract = typeof(QuadRemesher).GetMethod(
                "Extract",
                System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic,
                null,
                new[] { typeof(PositionField), typeof(double) },
                null);
            Assert.NotNull(mExtract);
            DPolyMesh poly = (DPolyMesh)mExtract.Invoke(qr, new object[] { pf, 0.0 });
            Assert.NotNull(poly);
            Assert.True(poly.FaceCount > 0);
            for (int v = 0; v < poly.VertexCount; ++v)
                Assert.True(poly.GetVertex(v).IsFinite);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(0.7)]
        public void PositionField_CoarsenNormalDot_PreventsMergingAcrossCreases(double minDot)
        {
            DMesh3 box = MakeBox(1.0, 1.0, 0.08);
            DMesh3 copy = QuadRemesher.RemeshedCopy(box, maxEdge: 0.08, featureAngle: 45.0, keepWalls: true, parallel: false);
            Assert.NotNull(copy);

            var cf = new CrossField(copy) { AlignCreases = true, CreaseAngleDegrees = 45.0 };
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());

            var pf = new PositionField(copy, cf) {
                TargetEdgeLength = 0.16,
                Parallel = false,
                CoarsenNormalDot = minDot
            };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.Levels >= 1);
            for (int i = 0; i < pf.Origins.Length; ++i)
                Assert.True(pf.Origins[i].IsFinite);

            if (pf.LevelList.Count >= 2) {
                PositionField.Level l0 = pf.LevelList[0];
                var coarseMembers = new Dictionary<int, List<int>>();
                for (int i = 0; i < l0.N; ++i) {
                    int c = l0.ToCoarse[i];
                    if (!coarseMembers.TryGetValue(c, out var list)) coarseMembers[c] = list = new List<int>();
                    list.Add(i);
                }
                foreach (var kv in coarseMembers) {
                    if (kv.Value.Count < 2) continue;
                    int a = kv.Value[0], b = kv.Value[1];
                    Assert.True(l0.Nrm[a].Dot(l0.Nrm[b]) >= minDot - 1e-12,
                        $"merged pair ({a},{b}) had normal dot {l0.Nrm[a].Dot(l0.Nrm[b])} < {minDot}");
                }
            }
        }

        [Fact]
        public void CompatOrientFor_ParallelTransport_RemovesSharpCreaseTwist()
        {
            var n0 = new Vector3d(0, 0, 1);
            var n1 = new Vector3d(1, 0, 0);
            var q0 = new Vector3d(1, 0, 0);
            var q1 = new Vector3d(0, 1, 0);

            PositionField.CompatOrient(q0, n0, q1, n1, out _, out Vector3d bPlain);
            PositionField.CompatOrientFor(q0, n0, q1, n1, parallelTransport: true, out _, out Vector3d bPt);

            Assert.True(bPlain.Distance(new Vector3d(0, 1, 0)) < 1e-12);
            Assert.True(bPt.Distance(new Vector3d(0, 0, -1)) < 1e-12, $"expected (0,0,-1), got {bPt}");
        }

        [Fact]
        public void SafeMiddlePoint_AvoidsTangentPlaneBlowupOnNearlyAntiparallelWalls()
        {
            double ang = 5.0 * Math.PI / 180.0;
            var n0 = new Vector3d(0, Math.Sin(ang), Math.Cos(ang)).Normalized;
            var n1 = new Vector3d(0, Math.Sin(ang), -Math.Cos(ang)).Normalized;
            var p0 = new Vector3d(0, 0, 0.01);
            var p1 = new Vector3d(0, 0, -0.01);
            Vector3d mid = 0.5 * (p0 + p1);

            Vector3d unstable = PositionField.MiddlePoint(p0, n0, p1, n1, 0.05);
            Assert.True(unstable.Distance(mid) > 0.025,
                $"expected MiddlePoint to overshoot on nearly antiparallel walls, got dist={unstable.Distance(mid)}");

            var m = new DMesh3();
            int v0 = m.AppendVertex(p0);
            int v1 = m.AppendVertex(p1);
            int v2 = m.AppendVertex(new Vector3d(0.05, 0, 0));
            m.AppendTriangle(v0, v1, v2);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var pf = new PositionField(m, cf) {
                TargetEdgeLength = 0.05,
                Parallel = false,
                SafeMiddlePoint = true
            };
            Assert.Equal(PositionFieldStatus.Success, pf.Compute());
            Assert.True(pf.HasPosition(v0) && pf.HasPosition(v1));
            Assert.True(pf.Origin(v0).IsFinite && pf.Origin(v1).IsFinite);
        }

        // ---- Determinism, Reuse, and Similarity.All() Invariance on the Fallback Path ----

        [Fact]
        public void ThinSharpPlate_Determinism_Reuse_And_Invariance()
        {
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            double edge = 0.2;

            // 1. Thread invariance (Parallel = false vs true)
            var serial = new QuadRemesher(plate) { TargetEdgeLength = edge, Parallel = false };
            var parallel = new QuadRemesher(plate) { TargetEdgeLength = edge, Parallel = true };
            Assert.Equal(QuadRemeshStatus.Success, serial.Compute());
            Assert.Equal(QuadRemeshStatus.Success, parallel.Compute());
            AssertCleanClosed(serial, plate, 2);
            AssertCleanClosed(parallel, plate, 2);
            string hSerial = Hash(serial.Result);
            string hParallel = Hash(parallel.Result);
            Assert.Equal(hSerial, hParallel);

            // 2. Reuse (calling Compute() twice on the same instance)
            Assert.Equal(QuadRemeshStatus.Success, parallel.Compute());
            Assert.Equal(hParallel, Hash(parallel.Result));
            Assert.Equal(0, parallel.SelfIntersections);
            Assert.Equal(edge, parallel.TargetEdgeLength);
            Assert.Equal(0.0, parallel.CurvatureAlignment);
            Assert.False(parallel.AlignCreases);

            // 3. Similarity.All() invariance
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(plate, s);
                double movedEdge = s.ApplyLength(edge);
                var qrS = new QuadRemesher(moved) { TargetEdgeLength = movedEdge };
                qrS.Compute();
                AssertCleanClosed(qrS, moved, 2);
                if (s.IsExact) {
                    Assert.Equal(serial.Result.VertexCount, qrS.Result.VertexCount);
                    Assert.Equal(serial.Result.FaceCount, qrS.Result.FaceCount);
                    for (int v = 0; v < serial.Result.VertexCount; ++v) {
                        Vector3d expected = serial.Result.GetVertex(v);
                        Vector3d got = qrS.Result.GetVertex(v);
                        Assert.Equal(s.Scale * expected.x, got.x);
                        Assert.Equal(s.Scale * expected.y, got.y);
                        Assert.Equal(s.Scale * expected.z, got.z);
                    }
                }
            }
        }
    }
}
