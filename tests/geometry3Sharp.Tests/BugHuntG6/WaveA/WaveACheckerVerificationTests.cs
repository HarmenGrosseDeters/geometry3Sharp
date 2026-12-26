using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveAIndependentChecker;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveASolidFactory;

namespace geometry3Sharp.Tests.BugHuntG6.WaveA
{
    /// <summary>
    /// Step 2 checker verification for Wave A:
    /// 1) 20 known-answer cases across all 5 solid families, both MeshRobustRepair and MeshAutoRepair
    ///    (default settings), plus Thingi10K surface-change judge self-consistency -> MUST achieve 0 false alarms.
    /// 2) 5 baseline probes matching 5 planted faults in 5 separate library files (including 2 small faults:
    ///    +0.1% volume and 1 missing triangle).
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveA_Verify")]
    public class WaveACheckerVerificationTests
    {
        readonly ITestOutputHelper _out;
        public WaveACheckerVerificationTests(ITestOutputHelper output) { _out = output; }

        [Fact]
        public void WaveA_KnownAnswer20_ZeroFalseAlarms()
        {
            var cases = new List<(string Label, Func<string> Check)>();

            // 1..5: MeshRobustRepair (default settings) on undamaged solids (all 5 families)
            for (int fam = 0; fam < 5; ++fam)
            {
                int f = fam;
                cases.Add(($"Robust_Clean_Fam{f}", () =>
                {
                    var (solid, clean, _) = MakeSolid(f, 7000 + f * 31);
                    var r = new MeshRobustRepair(new DMesh3(clean));
                    if (!r.Apply()) return $"Robust refused clean solid: {r.ResultReason}";
                    var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.99, maxSurfP95Frac: 0.002, maxSurfPeakFrac: 0.01, maxLostSurfaceShare: 0.005);
                    return chk.Passed ? "" : chk.FailureReason;
                }));
            }

            // 6..10: MeshRobustRepair (default settings) on mildly damaged solids (missing tri, split verts, doubled tris, turned tris, overlapping shells)
            cases.Add(("Robust_MissingTri_Housing", () =>
            {
                var (solid, clean, _) = MakeSolid(1, 7101);
                var damaged = ApplyMissingTriangles(clean, new Random(11), 1);
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Robust_SplitVerts_Bracket", () =>
            {
                var (solid, clean, _) = MakeSolid(0, 7102);
                var damaged = ApplySplitVertices(clean, new Random(12), 0.0);
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Robust_DoubledTris_Box", () =>
            {
                var b = new Box(-2, -1, 0, 4, 3, 5);
                var clean = BuildCleanBox(b, 2);
                var solid = new BoxCsgSolid("KnownDupBoxRobust", "Bracket", new[] { b }, Array.Empty<Box>(), 1, 0,
                    new List<V3> { b.Center }, new List<V3> { new V3(-4, 0, 0) }, clean);
                var damaged = ApplyDoubledTriangles(clean, new Random(13), 0.25, reverseHalf: true);
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : $"[{r.ResultPath}] {chk.FailureReason}";
            }));

            cases.Add(("Robust_TurnedTris_Box", () =>
            {
                var b = new Box(1, -2, 0.5, 6, 3, 4.5);
                var clean = BuildCleanBox(b, 2);
                var solid = new BoxCsgSolid("KnownTurnedBoxRobust", "Housing", new[] { b }, Array.Empty<Box>(), 1, 0,
                    new List<V3> { b.Center }, new List<V3> { new V3(0, 0, 0) }, clean);
                var damaged = ApplyTurnedTriangles(clean, new Random(14), 0.15);
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : $"[{r.ResultPath}] {chk.FailureReason}";
            }));

            cases.Add(("Robust_OverlappingBoxes", () =>
            {
                var b1 = new Box(0, 0, 0, 4, 3, 3);
                var b2 = new Box(2, 1, 0.5, 6, 4, 3.5);
                var cleanUnion = BuildBoxCsgMesh(new[] { b1, b2 }, Array.Empty<Box>(), 2);
                var solid = new BoxCsgSolid("KnownOverlap", "Overlapping", new[] { b1, b2 }, Array.Empty<Box>(), 1, 0,
                    new List<V3> { b1.Center, b2.Center }, new List<V3> { new V3(5, 0.2, 0.2) }, cleanUnion);
                var damaged = new DMesh3();
                MeshEditor.Append(damaged, BuildCleanBox(b1, 2));
                MeshEditor.Append(damaged, BuildCleanBox(b2, 2));
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.001, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            // 11..12: MeshRobustRepair on hollow body & multi-part touching bodies
            cases.Add(("Robust_Hollow_MissingTri", () =>
            {
                var outer = new Box(0, 0, 0, 6, 6, 6);
                var cav = new Box(1.5, 1.5, 1.5, 4.5, 4.5, 4.5);
                var clean = BuildBoxCsgMesh(new[] { outer }, new[] { cav }, 2);
                var solid = new BoxCsgSolid("KnownHollow", "Hollow", new[] { outer }, new[] { cav }, 1, 1,
                    new List<V3> { new V3(0.75, 3, 3), new V3(5.25, 3, 3) }, new List<V3> { new V3(3, 3, 3) }, clean);
                var damaged = ApplyMissingTriangles(clean, new Random(15), 1);
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Robust_TwoDisjointBoxes_SplitVerts", () =>
            {
                var b1 = new Box(0, 0, 0, 3, 3, 3);
                var b2 = new Box(4, 0, 0, 6, 2, 2);
                var clean = new DMesh3();
                MeshEditor.Append(clean, BuildCleanBox(b1, 2));
                MeshEditor.Append(clean, BuildCleanBox(b2, 2));
                var solid = new BoxCsgSolid("KnownDisjoint2", "Touching", new[] { b1, b2 }, Array.Empty<Box>(), 2, 0,
                    new List<V3> { b1.Center, b2.Center }, new List<V3> { new V3(3.5, 1, 1) }, clean, b1.Volume + b2.Volume);
                var damaged = ApplySplitVertices(clean, new Random(16), 0.0);
                var r = new MeshRobustRepair(damaged);
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            // 13..18: MeshAutoRepair (default settings) on clean & mildly damaged single/multi-part solids
            cases.Add(("Auto_Clean_Bracket", () =>
            {
                var (solid, clean, _) = MakeSolid(0, 7201);
                var ar = new MeshAutoRepair(new DMesh3(clean));
                if (!ar.Apply()) return "AutoRepair returned false";
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Auto_MissingTri_Box", () =>
            {
                var b = new Box(0, 0, 0, 4, 3, 2);
                var clean = BuildCleanBox(b, 2);
                var solid = new BoxCsgSolid("KnownBox", "Bracket", new[] { b }, Array.Empty<Box>(), 1, 0,
                    new List<V3> { b.Center }, new List<V3> { new V3(-1, 1, 1) }, clean);
                var damaged = ApplyMissingTriangles(clean, new Random(17), 1);
                var ar = new MeshAutoRepair(damaged);
                if (!ar.Apply()) return "AutoRepair returned false";
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Auto_SplitVerts_Housing", () =>
            {
                var (solid, clean, _) = MakeSolid(1, 7203);
                var damaged = ApplySplitVertices(clean, new Random(18), 0.0);
                var ar = new MeshAutoRepair(damaged);
                if (!ar.Apply()) return "AutoRepair returned false";
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Auto_InsideOut_Pipe", () =>
            {
                var (solid, clean, _) = MakeSolid(2, 7204);
                var damaged = new DMesh3(clean); damaged.ReverseOrientation();
                var ar = new MeshAutoRepair(damaged);
                if (!ar.Apply()) return "AutoRepair returned false";
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Auto_DoubledTris_Box", () =>
            {
                var b = new Box(1, 2, 3, 5, 6, 7);
                var clean = BuildCleanBox(b, 2);
                var solid = new BoxCsgSolid("KnownDupBox", "Bracket", new[] { b }, Array.Empty<Box>(), 1, 0,
                    new List<V3> { b.Center }, new List<V3> { new V3(0, 0, 0) }, clean);
                var damaged = ApplyDoubledTriangles(clean, new Random(19), 0.25, reverseHalf: true);
                var ar = new MeshAutoRepair(damaged);
                if (!ar.Apply()) return "AutoRepair returned false";
                // MeshAutoRepair (default PostRepairCleanup=false) may keep a duplicate triangle; judge shape only
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: false, relVolTol: 0.005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            cases.Add(("Auto_TwoParts_OneInsideOut", () =>
            {
                var b1 = new Box(0, 0, 0, 3, 3, 3);
                var b2 = new Box(5, 0, 0, 8, 3, 3);
                var m1 = BuildCleanBox(b1, 2);
                var m2 = BuildCleanBox(b2, 2);
                var clean = new DMesh3(); MeshEditor.Append(clean, m1); MeshEditor.Append(clean, m2);
                var solid = new BoxCsgSolid("Known2PartsFlip", "Touching", new[] { b1, b2 }, Array.Empty<Box>(), 2, 0,
                    new List<V3> { b1.Center, b2.Center }, new List<V3> { new V3(4, 1.5, 1.5) }, clean, b1.Volume + b2.Volume);
                var m2Rev = new DMesh3(m2); m2Rev.ReverseOrientation();
                var damaged = new DMesh3(); MeshEditor.Append(damaged, m1); MeshEditor.Append(damaged, m2Rev);
                var ar = new MeshAutoRepair(damaged);
                if (!ar.Apply()) return "AutoRepair returned false";
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                return chk.Passed ? "" : chk.FailureReason;
            }));

            // 19..20: Thingi10K independent visible-surface judge on clean repaired models (must NOT false alarm)
            cases.Add(("ThingiJudge_CleanHousingRepair", () =>
            {
                var (_, clean, _) = MakeSolid(1, 7301);
                var damaged = ApplyMissingTriangles(ApplySplitVertices(clean, new Random(20), 0.0), new Random(21), 2);
                var r = new MeshRobustRepair(new DMesh3(damaged));
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var tv = JudgeThingi10K(damaged, r.Mesh, requireCleanTopology: true);
                return tv.Flagged ? $"{tv.Category}: {tv.Detail}" : "";
            }));

            cases.Add(("ThingiJudge_CleanPipeRepair", () =>
            {
                var (_, clean, _) = MakeSolid(2, 7302);
                var damaged = ApplyTurnedTriangles(clean, new Random(22), 0.2);
                var r = new MeshRobustRepair(new DMesh3(damaged));
                if (!r.Apply()) return $"Refused: {r.ResultReason}";
                var tv = JudgeThingi10K(damaged, r.Mesh, requireCleanTopology: true);
                return tv.Flagged ? $"{tv.Category}: {tv.Detail}" : "";
            }));

            Assert.Equal(20, cases.Count);
            int falseAlarms = 0;
            for (int i = 0; i < cases.Count; ++i)
            {
                string err = cases[i].Check();
                if (!string.IsNullOrEmpty(err))
                {
                    falseAlarms++;
                    _out.WriteLine($"[Known {i + 1:D2}/20] FALSE ALARM: {cases[i].Label} -> {err}");
                }
                else
                {
                    _out.WriteLine($"[Known {i + 1:D2}/20] PASS: {cases[i].Label}");
                }
            }
            _out.WriteLine($"Wave A Known-Answer Summary: {20 - falseAlarms}/20 passed, {falseAlarms} false alarms.");
            Assert.Equal(0, falseAlarms);
        }

        [Fact]
        public void WaveA_PlantedFaultsProbe()
        {
            // P1 (SMALL: +0.10% volume in mesh_ops/MeshRobustRepair.cs)
            {
                var (solid, clean, _) = MakeSolid(1, 8001);
                var damaged = ApplyMissingTriangles(clean, new Random(101), 1);
                var r = new MeshRobustRepair(damaged);
                Assert.True(r.Apply(), $"P1 refused: {r.ResultReason}");
                ulong hash = HashRawMesh(ExtractRaw(r.Mesh));
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                _out.WriteLine($"P1_SmallVol01Pct | hash={hash:X16} | {(chk.Passed ? "PASS" : "CAUGHT: " + chk.FailureReason)}");
                Assert.True(chk.Passed, $"P1 baseline failed: {chk.FailureReason}");
            }

            // P2 (SMALL: 1 missing triangle in mesh_ops/MeshRobustRepairCompletion.cs)
            {
                var (solid, clean, _) = MakeSolid(0, 8002);
                var damaged = ApplyMissingTriangles(clean, new Random(102), 2);
                var r = new MeshRobustRepair(damaged);
                Assert.True(r.Apply(), $"P2 refused: {r.ResultReason}");
                ulong hash = HashRawMesh(ExtractRaw(r.Mesh));
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                _out.WriteLine($"P2_OneMissingTri | hash={hash:X16} | {(chk.Passed ? "PASS" : "CAUGHT: " + chk.FailureReason)}");
                Assert.True(chk.Passed, $"P2 baseline failed: {chk.FailureReason}");
            }

            // P3 (Filled hollow in mesh_ops/MeshRobustRepairHollows.cs)
            {
                var outer = new Box(0, 0, 0, 6, 6, 6);
                var cav = new Box(1.5, 1.5, 1.5, 4.5, 4.5, 4.5);
                var clean = BuildBoxCsgMesh(new[] { outer }, new[] { cav }, 2);
                var solid = new BoxCsgSolid("P3Hollow", "Hollow", new[] { outer }, new[] { cav }, 1, 1,
                    new List<V3> { new V3(0.75, 3, 3), new V3(5.25, 3, 3) }, new List<V3> { new V3(3, 3, 3) }, clean);
                var damaged = ApplyMissingTriangles(clean, new Random(103), 1);
                var r = new MeshRobustRepair(damaged);
                Assert.True(r.Apply(), $"P3 refused: {r.ResultReason}");
                ulong hash = HashRawMesh(ExtractRaw(r.Mesh));
                var chk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                _out.WriteLine($"P3_FilledHollow  | hash={hash:X16} | {(chk.Passed ? "PASS" : "CAUGHT: " + chk.FailureReason)}");
                Assert.True(chk.Passed, $"P3 baseline failed: {chk.FailureReason}");
            }

            // P4 (Inverted orientation in mesh_ops/MeshRepairOrientation.cs)
            {
                var (solid, clean, _) = MakeSolid(2, 8004);
                var damaged = new DMesh3(clean); damaged.ReverseOrientation();
                var ar = new MeshAutoRepair(damaged);
                Assert.True(ar.Apply(), "P4 AutoRepair returned false");
                ulong hash = HashRawMesh(ExtractRaw(ar.Mesh));
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                _out.WriteLine($"P4_InsideOutPipe | hash={hash:X16} | {(chk.Passed ? "PASS" : "CAUGHT: " + chk.FailureReason)}");
                Assert.True(chk.Passed, $"P4 baseline failed: {chk.FailureReason}");
            }

            // P5 (Dropped part / unfilled hole in mesh_ops/MeshAutoRepair.cs)
            {
                var b1 = new Box(0, 0, 0, 3, 3, 3);
                var b2 = new Box(5, 0, 0, 7, 2, 2);
                var m1 = BuildCleanBox(b1, 2);
                var m2 = BuildCleanBox(b2, 2);
                var clean = new DMesh3(); MeshEditor.Append(clean, m1); MeshEditor.Append(clean, m2);
                var solid = new BoxCsgSolid("P5TwoParts", "Touching", new[] { b1, b2 }, Array.Empty<Box>(), 2, 0,
                    new List<V3> { b1.Center, b2.Center }, new List<V3> { new V3(4, 1, 1) }, clean, b1.Volume + b2.Volume);
                var damaged = ApplyMissingTriangles(clean, new Random(105), 2);
                var ar = new MeshAutoRepair(damaged);
                Assert.True(ar.Apply(), "P5 AutoRepair returned false");
                ulong hash = HashRawMesh(ExtractRaw(ar.Mesh));
                var chk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: true, relVolTol: 0.0005, minIoU: 0.98, maxSurfP95Frac: 0.005, maxSurfPeakFrac: 0.02, maxLostSurfaceShare: 0.01);
                _out.WriteLine($"P5_AutoRepairLos | hash={hash:X16} | {(chk.Passed ? "PASS" : "CAUGHT: " + chk.FailureReason)}");
                Assert.True(chk.Passed, $"P5 baseline failed: {chk.FailureReason}");
            }
        }
    }
}
