using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static g3cli.Tests.BugHuntG6.WaveC.WaveCIndependentChecker;

namespace g3cli.Tests.BugHuntG6.WaveC
{
    /// <summary>
    /// Step 2 verification of the Wave C independent checker:
    /// - 20 known-answer cases via real child-process g3cli invocations (must pass with 0 false alarms).
    /// - 5 planted-fault probes across 5 distinct tools/g3cli/*.cs files (including 2 small faults:
    ///   +0.10% volume change and 1 missing triangle).
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveC_Verification")]
    public class WaveCVerificationTests
    {
        readonly ITestOutputHelper _out;
        public WaveCVerificationTests(ITestOutputHelper output) { _out = output; }

        [Fact]
        public void WaveC_KnownAnswer20_ZeroFalseAlarms()
        {
            using var tmp = new TempWorkDir("g6_wc_k20_");
            var boxA = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var boxB = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 3);
            var denseBox = MakeBox(0, 0, 0, 2, 2, 2, 6);
            var lShape = MakeLShape(1.0, 2);
            var holeBox = MakeBoxWithHole(2.0, 3);
            var overlap = new DMesh3(boxA);
            new MeshEditor(overlap).AppendMesh(boxB);

            string pBoxA = tmp.FilePath("boxA.obj"); WriteObjIndependent(pBoxA, boxA);
            string pBoxB = tmp.FilePath("boxB.obj"); WriteObjIndependent(pBoxB, boxB);
            string pDense = tmp.FilePath("dense.obj"); WriteObjIndependent(pDense, denseBox);
            string pLShape = tmp.FilePath("lshape.obj"); WriteObjIndependent(pLShape, lShape);
            string pHole = tmp.FilePath("hole.obj"); WriteObjIndependent(pHole, holeBox);
            string pOverlap = tmp.FilePath("overlap.obj"); WriteObjIndependent(pOverlap, overlap);

            var failures = new List<string>();
            int idx = 0;

            void Check(string name, Func<string> body)
            {
                idx++;
                string err = body();
                if (!string.IsNullOrEmpty(err))
                {
                    failures.Add($"[Known {idx:00}/20] {name}: {err}");
                    _out.WriteLine($"[Known {idx:00}/20] FAIL: {name} -> {err}");
                }
                else
                {
                    _out.WriteLine($"[Known {idx:00}/20] PASS: {name}");
                }
            }

            // 1. help
            Check("CLI_Help", () =>
            {
                var r = RunCliProcess(new[] { "help" });
                try { return CheckCliSuccess(r); } finally { r.DisposeDoc(); }
            });

            // 2. version
            Check("CLI_Version", () =>
            {
                var r = RunCliProcess(new[] { "version" });
                try
                {
                    string e = CheckCliSuccess(r);
                    if (e != "") return e;
                    return r.RootJson.TryGetProperty("version", out _) ? "" : "missing version field";
                }
                finally { r.DisposeDoc(); }
            });

            // 3. measure
            Check("Measure_Box_MatchesIndependent", () =>
            {
                var r = RunCliProcess(new[] { "measure", pBoxA });
                try
                {
                    string e = CheckCliSuccess(r);
                    if (e != "") return e;
                    var m = r.RootJson.GetProperty("mesh");
                    int tris = m.GetProperty("triangles").GetInt32();
                    double vol = m.GetProperty("volume").GetDouble();
                    if (tris != boxA.TriangleCount) return $"tris {tris} != {boxA.TriangleCount}";
                    if (Math.Abs(vol - 8.0) > 1e-6) return $"vol {vol} != 8.0";
                    return "";
                }
                finally { r.DisposeDoc(); }
            });

            // 4. convert OBJ -> binary STL
            Check("Convert_ObjToStlBinary", () =>
            {
                string outPath = tmp.FilePath("k04.stl");
                var r = RunCliProcess(new[] { "convert", pBoxA, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    return e != "" ? e : CompareOutputFileVsLibrary(outPath, boxA);
                }
                finally { r.DisposeDoc(); }
            });

            // 5. convert STL -> OFF
            Check("Convert_StlToOff", () =>
            {
                string inStl = tmp.FilePath("k04.stl");
                string outPath = tmp.FilePath("k05.off");
                var r = RunCliProcess(new[] { "convert", inStl, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    return e != "" ? e : CompareOutputFileVsLibrary(outPath, boxA);
                }
                finally { r.DisposeDoc(); }
            });

            // 6. convert OFF -> PLY (ASCII)
            Check("Convert_OffToPlyAscii", () =>
            {
                string inOff = tmp.FilePath("k05.off");
                string outPath = tmp.FilePath("k06.ply");
                var r = RunCliProcess(new[] { "convert", inOff, outPath, "--binary=false" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    return e != "" ? e : CompareOutputFileVsLibrary(outPath, boxA);
                }
                finally { r.DisposeDoc(); }
            });

            // 7. boolean union
            Check("Boolean_Union_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k07.obj");
                var r = RunCliProcess(new[] { "boolean", pBoxA, pBoxB, outPath, "--op", "union" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var op = new ExactMeshBoolean(new DMesh3(boxA), new DMesh3(boxB), ExactMeshBoolean.Operations.Union);
                    Assert.True(op.Compute());
                    return CompareOutputFileVsLibrary(outPath, op.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 8. boolean difference
            Check("Boolean_Difference_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k08.obj");
                var r = RunCliProcess(new[] { "boolean", pBoxA, pBoxB, outPath, "--op", "difference" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var op = new ExactMeshBoolean(new DMesh3(boxA), new DMesh3(boxB), ExactMeshBoolean.Operations.Difference);
                    Assert.True(op.Compute());
                    return CompareOutputFileVsLibrary(outPath, op.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 9. resolve
            Check("Resolve_Overlap_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k09.obj");
                var r = RunCliProcess(new[] { "resolve", pOverlap, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var op = new ExactMeshBoolean(new DMesh3(overlap), new DMesh3(), ExactMeshBoolean.Operations.Union)
                    {
                        Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                        AllowOpenMeshes = true
                    };
                    Assert.True(op.Compute());
                    return CompareOutputFileVsLibrary(outPath, op.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 10. repair robust
            Check("Repair_Robust_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k10.obj");
                var r = RunCliProcess(new[] { "repair", pHole, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var m = new DMesh3(holeBox);
                    var rep = new MeshRobustRepair(m);
                    Assert.True(rep.Apply());
                    return CompareOutputFileVsLibrary(outPath, rep.Mesh);
                }
                finally { r.DisposeDoc(); }
            });

            // 11. remesh
            Check("Remesh_Box_ClosedManifoldVolume", () =>
            {
                string outPath = tmp.FilePath("k11.obj");
                var r = RunCliProcess(new[] { "remesh", pBoxA, outPath, "--edge-length", "0.5", "--iterations", "3" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var parsed = ParseMeshFile(outPath);
                    if (!parsed.AllFinite || parsed.BoundaryEdges > 0 || parsed.NonManifoldEdges > 0)
                        return $"not closed manifold: bdry={parsed.BoundaryEdges} nm={parsed.NonManifoldEdges}";
                    if (Math.Abs(parsed.SignedVolume - 8.0) > 0.25)
                        return $"volume drifted: {parsed.SignedVolume}";
                    return "";
                }
                finally { r.DisposeDoc(); }
            });

            // 12. simplify
            Check("Simplify_DenseBox_ReachesTarget", () =>
            {
                string outPath = tmp.FilePath("k12.obj");
                var r = RunCliProcess(new[] { "simplify", pDense, outPath, "--triangles", "48" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var parsed = ParseMeshFile(outPath);
                    if (parsed.TriangleCount > 48 || parsed.BoundaryEdges > 0)
                        return $"T={parsed.TriangleCount} bdry={parsed.BoundaryEdges}";
                    if (Math.Abs(parsed.SignedVolume - 8.0) > 0.05)
                        return $"vol={parsed.SignedVolume}";
                    return "";
                }
                finally { r.DisposeDoc(); }
            });

            // 13. hull3d
            Check("Hull3d_LShape_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k13.obj");
                var r = RunCliProcess(new[] { "hull3d", pLShape, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var hull = new ConvexHull3(lShape.Vertices().ToList()) { MergeCoplanarFaces = true };
                    Assert.True(hull.Compute());
                    return CompareOutputFileVsLibrary(outPath, hull.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 14. plane_cut
            Check("PlaneCut_BoxHalf_MatchesExactVolume", () =>
            {
                string outPath = tmp.FilePath("k14.obj");
                var r = RunCliProcess(new[] { "plane_cut", pBoxA, outPath, "--origin", "0,0,1", "--normal", "0,0,1", "--fill-holes=true" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var parsed = ParseMeshFile(outPath);
                    if (parsed.BoundaryEdges > 0 || Math.Abs(parsed.SignedVolume - 4.0) > 1e-4)
                        return $"bdry={parsed.BoundaryEdges} vol={parsed.SignedVolume}";
                    return "";
                }
                finally { r.DisposeDoc(); }
            });

            // 15. offset (mesh_offset)
            Check("Offset_MeshOffset_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k15.obj");
                var r = RunCliProcess(new[] { "offset", pBoxA, outPath, "--method", "mesh_offset", "--distance", "0.2" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var off = new MeshOffset(new DMesh3(boxA), 0.2);
                    Assert.True(off.Compute());
                    return CompareOutputFileVsLibrary(outPath, off.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 16. mitered_offset
            Check("MiteredOffset_Box_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k16.obj");
                var r = RunCliProcess(new[] { "mitered_offset", pBoxA, outPath, "--distance", "0.1" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var mo = new MeshMiteredOffset { Mesh = new DMesh3(boxA), Distance = 0.1 };
                    Assert.True(mo.Compute());
                    return CompareOutputFileVsLibrary(outPath, mo.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 17. wrap
            Check("Wrap_Box_MatchesLibrary", () =>
            {
                string outPath = tmp.FilePath("k17.obj");
                var r = RunCliProcess(new[] { "wrap", pBoxA, outPath, "--relative-alpha", "10", "--relative-offset", "100" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e != "") return e;
                    var aw = new MeshAlphaWrap(new DMesh3(boxA)) { RelativeAlpha = 10, RelativeOffset = 100 };
                    Assert.True(aw.Compute());
                    return CompareOutputFileVsLibrary(outPath, aw.Result);
                }
                finally { r.DisposeDoc(); }
            });

            // 18. missing input file -> exit 3 (read_error)
            Check("Error_MissingInput_Exit3", () =>
            {
                var r = RunCliProcess(new[] { "measure", tmp.FilePath("does_not_exist.obj") });
                try { return CheckCliFailure(r, 3, "read_error"); } finally { r.DisposeDoc(); }
            });

            // 19. unknown option -> exit 2 (invalid_arguments)
            Check("Error_UnknownOption_Exit2", () =>
            {
                var r = RunCliProcess(new[] { "measure", pBoxA, "--bogus-option" });
                try { return CheckCliFailure(r, 2, "invalid_arguments"); } finally { r.DisposeDoc(); }
            });

            // 20. non-existent output folder -> exit 4 (write_error)
            Check("Error_NonExistentOutputDir_Exit4", () =>
            {
                string badOut = System.IO.Path.Combine(tmp.FilePath("no_such_dir"), "out.obj");
                var r = RunCliProcess(new[] { "convert", pBoxA, badOut });
                try { return CheckCliFailure(r, 4, "write_error"); } finally { r.DisposeDoc(); }
            });

            _out.WriteLine($"Wave C Known-Answer Summary: {idx - failures.Count}/{idx} passed, {failures.Count} false alarms.");
            Assert.Equal(20, idx);
            Assert.Empty(failures);
        }

        /// <summary>
        /// Probe test for planted-fault verification across 5 distinct files in tools/g3cli/:
        /// P1 (small, +0.10% volume): tools/g3cli/MeshFiles.cs
        /// P2 (small, 1 missing triangle): tools/g3cli/ExactSpatialCutCommands.cs
        /// P3 (dropped ResultLosses warning): tools/g3cli/Commands.cs
        /// P4 (wrong exit 0 on write_error): tools/g3cli/CommandSpec.cs
        /// P5 (dropped BandCertified=false warning): tools/g3cli/OffsetCommand.cs
        /// On clean code all 5 pass; each planted fault changes output hash and triggers the corresponding check.
        /// </summary>
        [Fact]
        public void WaveC_PlantedFaultsProbe()
        {
            using var tmp = new TempWorkDir("g6_wc_pf_");
            var box = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var lShape = MakeLShape(1.0, 2);
            var tilted = MakeTiltedBox(2.0, 2);

            string pBox = tmp.FilePath("box.obj"); WriteObjIndependent(pBox, box);
            string pLShape = tmp.FilePath("lshape.obj"); WriteObjIndependent(pLShape, lShape);
            string pTilted = tmp.FilePath("tilted.obj"); WriteObjIndependent(pTilted, tilted);

            // Create a mesh where MeshRobustRepair marks ResultLosses != None (OuterSurface/OpenSurface/ThickenedSurface):
            // A clean box + a detached thin open sheet removed/thickened during repair, or a very small disconnected body lost during solidify!
            // Actually: box + a huge open face / non-manifold soup? Let's test two boxes where one is an open shell!
            var thinLost = MakeBox(0, 0, 0, 2, 2, 2, 2);
            // Add a tiny overlapping micro-box that causes thicken/open loss, OR a thin 0.002 open wall whose repair marks OpenSurface/ThickenedSurface:
            // Even simpler: use an open box with a 3-sided flap (2 triangles sticking out of one edge) -> MeshRobustRepair drops non-solid flap and sets ResultLosses!
            var withFlap = MakeBox(0, 0, 0, 2, 2, 2, 2);
            // Add a detached open sheet beside the box -> repair drops open sheet and marks OpenSurface / BodiesLost!
            int fv0 = withFlap.AppendVertex(new Vector3d(3.0, 0.0, 0.0));
            int fv1 = withFlap.AppendVertex(new Vector3d(4.0, 0.0, 0.0));
            int fv2 = withFlap.AppendVertex(new Vector3d(4.0, 1.0, 0.0));
            int fv3 = withFlap.AppendVertex(new Vector3d(3.0, 1.0, 0.0));
            withFlap.AppendTriangle(fv0, fv1, fv2);
            withFlap.AppendTriangle(fv0, fv2, fv3);
            string pFlap = tmp.FilePath("flap.obj"); WriteObjIndependent(pFlap, withFlap);

            // P1: MeshFiles.cs (small +0.10% volume fault in convert output)
            {
                string outPath = tmp.FilePath("p1.obj");
                var r = RunCliProcess(new[] { "convert", pBox, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e == "") e = CompareOutputFileVsLibrary(outPath, box, relVolTol: 0.0005);
                    ulong h = File.Exists(outPath) ? ParseMeshFile(outPath).GeometryHash : 0UL;
                    _out.WriteLine($"P1_SmallVol01Pct | hash={h:X16} | {(e == "" ? "PASS" : "CAUGHT: " + e)}");
                    Assert.Equal("", e);
                }
                finally { r.DisposeDoc(); }
            }

            // P2: ExactSpatialCutCommands.cs (small 1 missing triangle in hull3d output)
            {
                string outPath = tmp.FilePath("p2.obj");
                var r = RunCliProcess(new[] { "hull3d", pLShape, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    if (e == "")
                    {
                        var hull = new ConvexHull3(lShape.Vertices().ToList()) { MergeCoplanarFaces = true };
                        Assert.True(hull.Compute());
                        e = CompareOutputFileVsLibrary(outPath, hull.Result, maxTriDiff: 0, checkClosedManifold: true);
                    }
                    ulong h = File.Exists(outPath) ? ParseMeshFile(outPath).GeometryHash : 0UL;
                    _out.WriteLine($"P2_OneMissingTri | hash={h:X16} | {(e == "" ? "PASS" : "CAUGHT: " + e)}");
                    Assert.Equal("", e);
                }
                finally { r.DisposeDoc(); }
            }

            // P3: Commands.cs (dropped library warning in repair when ResultLosses != None, or LooseTrianglesLeftOut)
            {
                string outPath = tmp.FilePath("p3.obj");
                // Verify library actually sets a loss / warning on pFlap
                var libM = new DMesh3(withFlap);
                var libRep = new MeshRobustRepair(libM);
                bool libOk = libRep.Apply();
                var r = RunCliProcess(new[] { "repair", pFlap, outPath });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    // On withFlap, either ResultLosses != None or LooseTrianglesLeftOut > 0 emits a warning!
                    if (e == "" && (libRep.ResultLosses != MeshRobustRepair.Losses.None || libRep.LooseTrianglesLeftOut > 0))
                    {
                        if (r.Warnings.Count == 0)
                            e = $"library reported losses={libRep.ResultLosses} loose={libRep.LooseTrianglesLeftOut} but CLI emitted 0 warnings";
                    }
                    ulong h = (ulong)(r.ExitCode * 31 + r.Warnings.Count * 1009 + (r.Warnings.FirstOrDefault()?.GetHashCode() ?? 0));
                    _out.WriteLine($"P3_DroppedWarning | libOk={libOk} losses={libRep.ResultLosses} loose={libRep.LooseTrianglesLeftOut} warns={r.Warnings.Count} | hash={h:X16} | {(e == "" ? "PASS" : "CAUGHT: " + e)}");
                    Assert.True(libOk && (libRep.ResultLosses != MeshRobustRepair.Losses.None || libRep.LooseTrianglesLeftOut > 0),
                        $"Setup requires library loss/warning on flap mesh (losses={libRep.ResultLosses}, loose={libRep.LooseTrianglesLeftOut})");
                    Assert.Equal("", e);
                }
                finally { r.DisposeDoc(); }
            }

            // P4: CommandSpec.cs (wrong exit code 0 on write_error for non-existent output folder)
            {
                string badOut = System.IO.Path.Combine(tmp.FilePath("missing_folder"), "p4.obj");
                var r = RunCliProcess(new[] { "convert", pBox, badOut });
                try
                {
                    string e = CheckCliFailure(r, 4, "write_error");
                    ulong h = (ulong)((r.ExitCode << 8) ^ (r.Code?.GetHashCode() ?? 0));
                    _out.WriteLine($"P4_WrongExitCode | exit={r.ExitCode} code={r.Code} | hash={h:X16} | {(e == "" ? "PASS" : "CAUGHT: " + e)}");
                    Assert.Equal("", e);
                }
                finally { r.DisposeDoc(); }
            }

            // P5: OffsetCommand.cs (dropped warning or ignored option in OffsetByMeshOffset)
            {
                string outPath = tmp.FilePath("p5.obj");
                var r = RunCliProcess(new[] { "offset", pTilted, outPath, "--method", "mesh_offset", "--distance", "0.25", "--cell-size", "0.125", "--refine-missing-surface=false" });
                try
                {
                    string e = CheckCliSuccess(r, outPath);
                    var libOff = new MeshOffset(new DMesh3(tilted), 0.25) { CellSize = 0.125, RefineMissingSurface = false };
                    Assert.True(libOff.Compute());
                    if (e == "") e = CompareOutputFileVsLibrary(outPath, libOff.Result);
                    if (e == "" && (!libOff.BandCertified || !libOff.SurfaceComplete))
                    {
                        if (r.Warnings.Count == 0)
                            e = $"OffsetCommand dropped warning (BandCertified={libOff.BandCertified}, SurfaceComplete={libOff.SurfaceComplete})";
                    }
                    ulong h = (File.Exists(outPath) ? ParseMeshFile(outPath).GeometryHash : 0UL) ^ (ulong)(r.Warnings.Count * 1009);
                    _out.WriteLine($"P5_OffsetCheck | cert={libOff.BandCertified} complete={libOff.SurfaceComplete} warns={r.Warnings.Count} | hash={h:X16} | {(e == "" ? "PASS" : "CAUGHT: " + e)}");
                    Assert.Equal("", e);
                }
                finally { r.DisposeDoc(); }
            }
        }
    }
}
