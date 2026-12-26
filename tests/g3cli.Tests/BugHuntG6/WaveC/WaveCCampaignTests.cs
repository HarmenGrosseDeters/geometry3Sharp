using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static g3cli.Tests.BugHuntG6.WaveC.WaveCIndependentChecker;

namespace g3cli.Tests.BugHuntG6.WaveC
{
    /// <summary>
    /// Step 3 campaign for Wave C: runs every g3cli subcommand (all 52 commands + help/version/mcp),
    /// documented options, library-vs-CLI output file comparisons, missing files, wrong options,
    /// empty &amp; defective meshes, non-existent output folders, help-vs-CLI checks, and library warning surfacing.
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveC_Campaign")]
    public class WaveCCampaignTests
    {
        readonly ITestOutputHelper _out;
        public WaveCCampaignTests(ITestOutputHelper output) { _out = output; }

        sealed class Stats
        {
            public int Run, Right, Marked, Refused, TimedOut, SilentlyWrong;
            public readonly Dictionary<string, int> RefusedByReason = new Dictionary<string, int>();
            public readonly Dictionary<string, int> WrongByCategory = new Dictionary<string, int>();
            public readonly List<string> Samples = new List<string>();

            public void Ok() { Run++; Right++; }
            public void Mark() { Run++; Marked++; }
            public void Refuse(string reason) { Run++; Refused++; Inc(RefusedByReason, reason); }
            public void Timeout() { Run++; TimedOut++; }
            public void Wrong(string cat, string detail)
            {
                Run++; SilentlyWrong++;
                Inc(WrongByCategory, cat);
                if (Samples.Count < 100) Samples.Add($"  [{cat}] {detail}");
            }
            static void Inc(Dictionary<string, int> d, string k) { d.TryGetValue(k, out int c); d[k] = c + 1; }
        }

        [Fact]
        public void WaveC_RunFullG3CliCampaign()
        {
            var st = new Stats();
            using var tmp = new TempWorkDir("g6_wc_camp_");

            // =========================================================================
            // Generate clean & defective procedural everyday test files in temp dir
            // =========================================================================
            var boxA = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var boxB = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 3);
            var boxDisjoint = MakeBox(10, 10, 10, 12, 12, 12, 2);
            var denseBox = MakeBox(0, 0, 0, 2, 2, 2, 5);
            var lShape = MakeLShape(1.0, 2);
            var holeBox = MakeBoxWithHole(2.0, 3);
            var tiltedBox = MakeTiltedBox(2.0, 2);

            // Open sheet cutting across boxA (for sheet_extend / solid_boolean)
            var sheet = new DMesh3();
            int sv0 = sheet.AppendVertex(new Vector3d(-0.5, -0.5, 1.0));
            int sv1 = sheet.AppendVertex(new Vector3d(2.5, -0.5, 1.0));
            int sv2 = sheet.AppendVertex(new Vector3d(2.5, 2.5, 1.0));
            int sv3 = sheet.AppendVertex(new Vector3d(-0.5, 2.5, 1.0));
            sheet.AppendTriangle(sv0, sv1, sv2);
            sheet.AppendTriangle(sv0, sv2, sv3);

            // Simple terrain height mesh (flat tilted plane with a depression basin)
            var terrain = MakeTerrainGrid(8, 8, 10.0, (x, y) =>
            {
                double dx = x - 5.0, dy = y - 5.0;
                double r2 = dx * dx + dy * dy;
                return 10.0 + 0.2 * x - 1.5 * Math.Exp(-r2 / 4.0);
            });
            var terrainAfter = MakeTerrainGrid(8, 8, 10.0, (x, y) => 9.0 + 0.2 * x);

            // Overlapping two-box mesh (for resolve / repair / qa)
            var overlap = new DMesh3(boxA);
            new MeshEditor(overlap).AppendMesh(boxB);

            string pBoxA = tmp.FilePath("boxA.obj"); WriteObjIndependent(pBoxA, boxA);
            string pBoxB = tmp.FilePath("boxB.obj"); WriteObjIndependent(pBoxB, boxB);
            string pBoxDisjoint = tmp.FilePath("boxDisjoint.obj"); WriteObjIndependent(pBoxDisjoint, boxDisjoint);
            string pDense = tmp.FilePath("dense.obj"); WriteObjIndependent(pDense, denseBox);
            string pLShape = tmp.FilePath("lshape.obj"); WriteObjIndependent(pLShape, lShape);
            string pHole = tmp.FilePath("hole.obj"); WriteObjIndependent(pHole, holeBox);
            string pTilted = tmp.FilePath("tilted.obj"); WriteObjIndependent(pTilted, tiltedBox);
            string pSheet = tmp.FilePath("sheet.obj"); WriteObjIndependent(pSheet, sheet);
            string pTerrain = tmp.FilePath("terrain.obj"); WriteObjIndependent(pTerrain, terrain);
            string pTerrainAfter = tmp.FilePath("terrain_after.obj"); WriteObjIndependent(pTerrainAfter, terrainAfter);
            string pOverlap = tmp.FilePath("overlap.obj"); WriteObjIndependent(pOverlap, overlap);

            // Box with UVs, normals, and triangle groups (for convert attribute preservation check)
            string pRichObj = tmp.FilePath("rich.obj");
            WriteObjIndependent(pRichObj, boxA, writeUVs: true, writeNormals: true, writeGroups: true);

            // 2D GeoJSON polygon / square / line / points
            string pPolyA = tmp.FilePath("polyA.geojson");
            File.WriteAllText(pPolyA, "{\"type\":\"Polygon\",\"coordinates\":[[[0,0],[4,0],[4,4],[0,4],[0,0]]]}");
            string pPolyB = tmp.FilePath("polyB.geojson");
            File.WriteAllText(pPolyB, "{\"type\":\"Polygon\",\"coordinates\":[[[2,2],[6,2],[6,6],[2,6],[2,2]]]}");
            string pLine = tmp.FilePath("line.geojson");
            File.WriteAllText(pLine, "{\"type\":\"LineString\",\"coordinates\":[[1,5],[9,5]]}");
            string pToe = tmp.FilePath("toe.geojson");
            File.WriteAllText(pToe, "{\"type\":\"LineString\",\"coordinates\":[[2,2,9.0],[8,2,9.0]]}");

            // ESRI ASCII Grid DGM
            string pDgm = tmp.FilePath("grid.asc");
            File.WriteAllText(pDgm,
                "ncols 4\nnrows 4\nxllcorner 0\nyllcorner 0\ncellsize 1\nNODATA_value -9999\n" +
                "1 2 3 4\n1 2 3 4\n1 2 3 4\n1 2 3 4\n");

            // XYZ point cloud (for point_cloud .xyz help-text check!)
            string pXyz = tmp.FilePath("cloud.xyz");
            {
                var sb = new StringBuilder();
                foreach (int vid in boxA.VertexIndices())
                {
                    Vector3d p = boxA.GetVertex(vid);
                    sb.AppendFormat(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}\n", p.x, p.y, p.z);
                }
                File.WriteAllText(pXyz, sb.ToString());
            }

            // Empty & defective meshes
            string pEmptyObj = tmp.FilePath("empty.obj"); File.WriteAllText(pEmptyObj, "# empty mesh\n");
            string pZeroByteObj = tmp.FilePath("zero.obj"); File.WriteAllText(pZeroByteObj, "");
            string pNanObj = tmp.FilePath("nan.obj");
            File.WriteAllText(pNanObj, "v 0 0 0\nv NaN 1 0\nv 0 1 0\nf 1 2 3\n");
            string pTruncStl = tmp.FilePath("trunc.stl");
            {
                byte[] badStl = new byte[100]; // header says 10 triangles (needs 584 bytes), truncated at 100 bytes
                BitConverter.GetBytes(10u).CopyTo(badStl, 80);
                File.WriteAllBytes(pTruncStl, badStl);
            }
            // OBJ with 25 distinct upper-case 'V ...' lines triggering 25 distinct OBJReader warnings while reading cleanly (IOCode.Ok)!
            string pNoisyObj = tmp.FilePath("noisy_flap.obj");
            {
                var withFlap = new DMesh3(boxA);
                int fv0 = withFlap.AppendVertex(new Vector3d(3, 0, 0));
                int fv1 = withFlap.AppendVertex(new Vector3d(4, 0, 0));
                int fv2 = withFlap.AppendVertex(new Vector3d(4, 1, 0));
                withFlap.AppendTriangle(fv0, fv1, fv2);
                WriteObjIndependent(pNoisyObj, withFlap);
                var sb = new StringBuilder(File.ReadAllText(pNoisyObj));
                for (int k = 0; k < 25; ++k)
                    sb.AppendFormat(CultureInfo.InvariantCulture, "V {0} 0 0\n", 100 + k);
                File.WriteAllText(pNoisyObj, sb.ToString());
            }

            // Valid 2D PSLG JSON for mesh2d
            string pMesh2dJson = tmp.FilePath("square.json");
            File.WriteAllText(pMesh2dJson, "{\"vertices\":[[0,0],[2,0],[2,2],[0,2]],\"segments\":[[0,1],[1,2],[2,3],[3,0]]}");

            // Valid noisy terrain OBJ for terrain_basins warning-drop check
            string pNoisyTerrain = tmp.FilePath("noisy_terrain.obj");
            {
                WriteObjIndependent(pNoisyTerrain, terrain);
                File.AppendAllText(pNoisyTerrain, "V 1 2 3\n");
            }

            // Existing regular file used as bad --output-dir
            string pExistingFile = tmp.FilePath("not_a_dir.txt");
            File.WriteAllText(pExistingFile, "block dir creation");
            string pMissingDir = System.IO.Path.Combine(tmp.Root, "no_such_subdir");

            void Exec(string tag, string[] args, Action<CliRunResult> check, bool useProcess = false)
            {
                CliRunResult r = null;
                try
                {
                    r = useProcess ? RunCliProcess(args) : RunCliFast(args);
                    if (r.TimedOut) { st.Timeout(); return; }
                    check(r);
                }
                catch (Exception ex)
                {
                    st.Wrong(tag, $"exception in checker: {ex.GetType().Name}: {ex.Message}");
                }
                finally
                {
                    r?.DisposeDoc();
                }
            }

            void Record(string tag, CliRunResult r, string err, bool isRefusalExpected = false)
            {
                if (!string.IsNullOrEmpty(err))
                    st.Wrong(tag, err);
                else if (isRefusalExpected || r.ExitCode != 0)
                    st.Refuse($"{tag}:exit{r.ExitCode}:{r.Code}");
                else if (r.Warnings.Count > 0)
                    st.Mark();
                else
                    st.Ok();
            }

            // =========================================================================
            // PART 1: HELP / SCHEMA / VERSION / MCP + ALL 52 REGISTERED SUBCOMMANDS
            // =========================================================================
            var allCmdNames = new List<string>();
            Exec("Help_Root", new[] { "help" }, r =>
            {
                string e = CheckCliSuccess(r);
                if (e == "" && r.RootJson.TryGetProperty("commands", out var cmds) && cmds.ValueKind == JsonValueKind.Array)
                {
                    foreach (var c in cmds.EnumerateArray())
                        if (c.TryGetProperty("name", out var np) && np.ValueKind == JsonValueKind.String)
                            allCmdNames.Add(np.GetString());
                }
                Record("Help_Root", r, e);
            });

            // Every command advertised by `g3cli help` MUST work with `g3cli help <cmd>` and `g3cli <cmd> --help`!
            foreach (string cmdName in allCmdNames)
            {
                Exec($"Help_Cmd_{cmdName}", new[] { "help", cmdName }, r =>
                {
                    string e = CheckCliSuccess(r);
                    Record($"Help_Cmd_{cmdName}", r, e);
                });
                Exec($"HelpFlag_Cmd_{cmdName}", new[] { cmdName, "--help" }, r =>
                {
                    string e = CheckCliSuccess(r);
                    Record($"HelpFlag_Cmd_{cmdName}", r, e);
                });
            }

            // Run every one of the 52 commands on ordinary valid everyday inputs!
            var cmdSmokeRuns = new (string Name, string[] Args, string ExpectedOut)[]
            {
                ("measure", new[] { "measure", pBoxA, "--compare", pBoxB }, null),
                ("repair", new[] { "repair", pHole, tmp.FilePath("s_repair.obj") }, tmp.FilePath("s_repair.obj")),
                ("boolean", new[] { "boolean", pBoxA, pBoxB, tmp.FilePath("s_bool.obj"), "--op", "union" }, tmp.FilePath("s_bool.obj")),
                ("resolve", new[] { "resolve", pOverlap, tmp.FilePath("s_resolve.obj") }, tmp.FilePath("s_resolve.obj")),
                ("remesh", new[] { "remesh", pBoxA, tmp.FilePath("s_remesh.obj"), "--edge-length", "0.5", "--iterations", "2" }, tmp.FilePath("s_remesh.obj")),
                ("simplify", new[] { "simplify", pDense, tmp.FilePath("s_simp.obj"), "--triangles", "48" }, tmp.FilePath("s_simp.obj")),
                ("uv", new[] { "uv", pBoxA, tmp.FilePath("s_uv.obj") }, tmp.FilePath("s_uv.obj")),
                ("convert", new[] { "convert", pBoxA, tmp.FilePath("s_conv.stl") }, tmp.FilePath("s_conv.stl")),
                ("fidelity", new[] { "fidelity", pBoxA, pBoxA }, null),
                ("quality", new[] { "quality", pBoxA }, null),
                ("cell_volumes", new[] { "cell_volumes", pTerrain, pTerrainAfter, tmp.FilePath("s_cv.csv"), "--cell-size", "2.0" }, tmp.FilePath("s_cv.csv")),
                ("convex_decomp", new[] { "convex_decomp", pLShape, "--output-dir", tmp.FilePath("s_cd") }, null),
                ("curvature", new[] { "curvature", pBoxA, "--output", tmp.FilePath("s_curv.json") }, tmp.FilePath("s_curv.json")),
                ("deform", new[] { "deform", pBoxA, tmp.FilePath("s_def.obj"), "--handles", "[{\"vertex\":0,\"position\":[0.1,0,0]},{\"vertex\":5,\"position\":[2,0,0]}]" }, tmp.FilePath("s_def.obj")),
                ("smooth", new[] { "smooth", pBoxA, tmp.FilePath("s_sm.obj"), "--iterations", "2" }, tmp.FilePath("s_sm.obj")),
                ("svg_export", new[] { "svg_export", pPolyA, tmp.FilePath("s_svg.svg") }, tmp.FilePath("s_svg.svg")),
                ("dgm", new[] { "dgm", pDgm, tmp.FilePath("s_dgm.asc") }, tmp.FilePath("s_dgm.asc")),
                ("dgm_tin", new[] { "dgm_tin", pDgm, tmp.FilePath("s_tin.obj"), "--epsilon", "0.1" }, tmp.FilePath("s_tin.obj")),
                ("hull3d", new[] { "hull3d", pLShape, tmp.FilePath("s_hull3d.obj") }, tmp.FilePath("s_hull3d.obj")),
                ("plane_cut", new[] { "plane_cut", pBoxA, tmp.FilePath("s_pc.obj"), "--origin", "0,0,1", "--normal", "0,0,1" }, tmp.FilePath("s_pc.obj")),
                ("partition", new[] { "partition", $"{pBoxA},{pBoxB}", "--output-dir", tmp.FilePath("s_part") }, null),
                ("tolerance_boolean", new[] { "tolerance_boolean", pBoxA, pBoxB, "--op", "union", "--tolerance", "0.05", "--certain-output", tmp.FilePath("s_tb_c.obj"), "--possible-output", tmp.FilePath("s_tb_p.obj") }, tmp.FilePath("s_tb_c.obj")),
                ("geodesic", new[] { "geodesic", pBoxA, "--sources", "0", "--method", "polyhedral" }, null),
                ("query3d", new[] { "query3d", pBoxA, "--points", "[[1,1,1],[5,5,5]]", "--nearest=true", "--inside", "auto" }, null),
                ("hull2d", new[] { "hull2d", "--points", "[[0,0],[4,0],[4,4],[0,4],[2,2]]", "--output", tmp.FilePath("s_hull2d.geojson") }, tmp.FilePath("s_hull2d.geojson")),
                ("mesh2d", new[] { "mesh2d", pMesh2dJson, tmp.FilePath("s_mesh2d.obj") }, tmp.FilePath("s_mesh2d.obj")),
                ("mitered_offset", new[] { "mitered_offset", pBoxA, tmp.FilePath("s_mo.obj"), "--distance", "0.1" }, tmp.FilePath("s_mo.obj")),
                ("offset", new[] { "offset", pBoxA, tmp.FilePath("s_off.obj"), "--method", "mesh_offset", "--distance", "0.2" }, tmp.FilePath("s_off.obj")),
                ("icp", new[] { "icp", pBoxA, pBoxB, "--output", tmp.FilePath("s_icp.obj"), "--max-iterations", "5" }, tmp.FilePath("s_icp.obj")),
                ("point_cloud", new[] { "point_cloud", pDense, tmp.FilePath("s_pc_surf.obj") }, tmp.FilePath("s_pc_surf.obj")),
                ("remesh_quality", new[] { "remesh_quality", pBoxA, tmp.FilePath("s_rq.obj") }, tmp.FilePath("s_rq.obj")),
                ("polygon2d", new[] { "polygon2d", pPolyA, pPolyB, "--op", "union", "--output", tmp.FilePath("s_p2d.geojson") }, tmp.FilePath("s_p2d.geojson")),
                ("polygon_solids", new[] { "polygon_solids", pPolyA, tmp.FilePath("s_ps.geojson") }, tmp.FilePath("s_ps.geojson")),
                ("qa", new[] { "qa", pHole, "--output", tmp.FilePath("s_qa.obj"), "--report", tmp.FilePath("s_qa.json") }, tmp.FilePath("s_qa.obj")),
                ("quad", new[] { "quad", pBoxA, tmp.FilePath("s_quad.obj"), "--edge-length", "0.7" }, tmp.FilePath("s_quad.obj")),
                ("query2d", new[] { "query2d", pTerrain, "--points", "5,5" }, null),
                ("deviation", new[] { "deviation", pBoxA, pBoxA }, null),
                ("thickness", new[] { "thickness", pBoxA, "--method", "ray" }, null),
                ("fit", new[] { "fit", pBoxA, "--primitive", "plane" }, null),
                ("slope", new[] { "slope", pTerrain, tmp.FilePath("s_slope.obj"), "--toes-geojson", File.ReadAllText(pToe), "--tolerance", "0.5", "--slope", "1.0" }, tmp.FilePath("s_slope.obj")),
                ("solid_boolean", new[] { "solid_boolean", pBoxA, pBoxB, tmp.FilePath("s_sb.obj"), "--op", "union" }, tmp.FilePath("s_sb.obj")),
                ("solid_boolean_diagnose", new[] { "solid_boolean_diagnose", pBoxA, pBoxB, "--op", "union" }, null),
                ("sheet_extend", new[] { "sheet_extend", pSheet, pBoxA, tmp.FilePath("s_se.obj") }, tmp.FilePath("s_se.obj")),
                ("sheet_extend_diagnose", new[] { "sheet_extend_diagnose", pSheet, pBoxA }, null),
                ("sweep", new[] { "sweep", pBoxA, tmp.FilePath("s_sw.obj"), "--dx", "1", "--dy", "0", "--dz", "0" }, tmp.FilePath("s_sw.obj")),
                ("terrain_basins", new[] { "terrain_basins", pTerrain }, null),
                ("contours", new[] { "contours", pTerrain, tmp.FilePath("s_cont.geojson"), "--interval", "1.0" }, tmp.FilePath("s_cont.geojson")),
                ("profile", new[] { "profile", pTerrain, pLine, tmp.FilePath("s_prof.geojson") }, tmp.FilePath("s_prof.geojson")),
                ("tetmesh", new[] { "tetmesh", pBoxA, tmp.FilePath("s_tet.mesh"), "--relative-alpha", "8", "--relative-offset", "80", "--improve=false" }, tmp.FilePath("s_tet.mesh")),
                ("tpms", new[] { "tpms", tmp.FilePath("s_tpms.obj"), "--type", "gyroid", "--divisions", "8", "--volume-fraction", "0.5" }, tmp.FilePath("s_tpms.obj")),
                ("wrap", new[] { "wrap", pBoxA, tmp.FilePath("s_wrap.obj"), "--relative-alpha", "10", "--relative-offset", "100" }, tmp.FilePath("s_wrap.obj")),
                ("passage_wrap", new[] { "passage_wrap", pLShape, tmp.FilePath("s_pw.obj"), "--pins", "[{\"axis\":[[1.5,1.5,-0.5],[1.5,1.5,1.5]],\"radius\":0.2}]" }, tmp.FilePath("s_pw.obj")),
            };

            foreach (var (name, args, outPath) in cmdSmokeRuns)
            {
                Exec($"Smoke_{name}", args, r =>
                {
                    string e = CheckCliSuccess(r, outPath);
                    Record($"Smoke_{name}", r, e);
                });
            }

            // =========================================================================
            // PART 2: NEGATIVE / ERROR INPUTS (MISSING, WRONG OPTIONS, EMPTY, DEFECTIVE, BAD OUTPUT DIR)
            // =========================================================================
            string[] coreMeshCmds = { "measure", "repair", "remesh", "simplify", "convert", "hull3d", "offset", "mitered_offset", "wrap", "quality", "curvature", "thickness", "fit", "geodesic", "terrain_basins" };
            foreach (string cmd in coreMeshCmds)
            {
                // Missing file
                var missingArgs = cmd is "measure" or "quality" or "curvature" or "thickness" or "fit" or "geodesic" or "terrain_basins"
                    ? new[] { cmd, tmp.FilePath("missing_file.obj") }
                    : cmd == "offset" ? new[] { cmd, tmp.FilePath("missing_file.obj"), tmp.FilePath("m_out.obj"), "--distance", "0.1" }
                    : cmd == "mitered_offset" ? new[] { cmd, tmp.FilePath("missing_file.obj"), tmp.FilePath("m_out.obj"), "--distance", "0.1" }
                    : cmd == "simplify" ? new[] { cmd, tmp.FilePath("missing_file.obj"), tmp.FilePath("m_out.obj"), "--triangles", "10" }
                    : new[] { cmd, tmp.FilePath("missing_file.obj"), tmp.FilePath("m_out.obj") };
                Exec($"Err_Missing_{cmd}", missingArgs, r =>
                {
                    string e = CheckCliFailure(r, 3, "read_error");
                    Record($"Err_Missing_{cmd}", r, e, isRefusalExpected: true);
                });

                // Unknown option
                Exec($"Err_BadOpt_{cmd}", new[] { cmd, pBoxA, "--totally-unknown-flag" }, r =>
                {
                    string e = CheckCliFailure(r, 2, "invalid_arguments");
                    Record($"Err_BadOpt_{cmd}", r, e, isRefusalExpected: true);
                });

                // Empty mesh
                var emptyArgs = cmd is "measure" or "quality" or "curvature" or "thickness" or "fit" or "geodesic" or "terrain_basins"
                    ? new[] { cmd, pEmptyObj }
                    : cmd == "offset" ? new[] { cmd, pEmptyObj, tmp.FilePath("e_out.obj"), "--distance", "0.1" }
                    : cmd == "mitered_offset" ? new[] { cmd, pEmptyObj, tmp.FilePath("e_out.obj"), "--distance", "0.1" }
                    : cmd == "simplify" ? new[] { cmd, pEmptyObj, tmp.FilePath("e_out.obj"), "--triangles", "10" }
                    : new[] { cmd, pEmptyObj, tmp.FilePath("e_out.obj") };
                Exec($"Err_Empty_{cmd}", emptyArgs, r =>
                {
                    string e = CheckCliFailure(r, -1); // must NOT return exit 0!
                    Record($"Err_Empty_{cmd}", r, e, isRefusalExpected: true);
                });

                // Truncated binary STL
                var truncArgs = cmd is "measure" or "quality" or "curvature" or "thickness" or "fit" or "geodesic" or "terrain_basins"
                    ? new[] { cmd, pTruncStl }
                    : cmd == "offset" ? new[] { cmd, pTruncStl, tmp.FilePath("t_out.obj"), "--distance", "0.1" }
                    : cmd == "mitered_offset" ? new[] { cmd, pTruncStl, tmp.FilePath("t_out.obj"), "--distance", "0.1" }
                    : cmd == "simplify" ? new[] { cmd, pTruncStl, tmp.FilePath("t_out.obj"), "--triangles", "10" }
                    : new[] { cmd, pTruncStl, tmp.FilePath("t_out.obj") };
                Exec($"Err_TruncStl_{cmd}", truncArgs, r =>
                {
                    string e = CheckCliFailure(r, -1);
                    Record($"Err_TruncStl_{cmd}", r, e, isRefusalExpected: true);
                });
            }

            // Non-existent output folder across writing commands
            var badDirRuns = new (string Name, string[] Args)[]
            {
                ("convert", new[] { "convert", pBoxA, System.IO.Path.Combine(pMissingDir, "o.obj") }),
                ("repair", new[] { "repair", pHole, System.IO.Path.Combine(pMissingDir, "o.obj") }),
                ("boolean", new[] { "boolean", pBoxA, pBoxB, System.IO.Path.Combine(pMissingDir, "o.obj"), "--op", "union" }),
                ("remesh", new[] { "remesh", pBoxA, System.IO.Path.Combine(pMissingDir, "o.obj"), "--iterations", "1" }),
                ("simplify", new[] { "simplify", pDense, System.IO.Path.Combine(pMissingDir, "o.obj"), "--triangles", "48" }),
                ("hull3d", new[] { "hull3d", pLShape, System.IO.Path.Combine(pMissingDir, "o.obj") }),
                ("offset", new[] { "offset", pBoxA, System.IO.Path.Combine(pMissingDir, "o.obj"), "--method", "mesh_offset", "--distance", "0.2" }),
                ("mitered_offset", new[] { "mitered_offset", pBoxA, System.IO.Path.Combine(pMissingDir, "o.obj"), "--distance", "0.1" }),
                ("wrap", new[] { "wrap", pBoxA, System.IO.Path.Combine(pMissingDir, "o.obj"), "--relative-alpha", "10", "--relative-offset", "100" }),
                ("solid_boolean", new[] { "solid_boolean", pBoxA, pBoxB, System.IO.Path.Combine(pMissingDir, "o.obj"), "--op", "union" }),
                ("tolerance_boolean_empty", new[] { "tolerance_boolean", pBoxA, pBoxDisjoint, "--op", "intersection", "--tolerance", "0.05", "--certain-output", System.IO.Path.Combine(pMissingDir, "c.obj"), "--possible-output", System.IO.Path.Combine(pMissingDir, "p.obj") }),
                ("partition_file_as_dir", new[] { "partition", $"{pBoxA},{pBoxB}", "--output-dir", pExistingFile }),
                ("qa_refused_bad_dir", new[] { "qa", pNanObj, "--output", System.IO.Path.Combine(pMissingDir, "q.obj") }),
            };
            foreach (var (name, args) in badDirRuns)
            {
                Exec($"BadDir_{name}", args, r =>
                {
                    string e = CheckCliFailure(r, 4, "write_error");
                    Record($"BadDir_{name}", r, e, isRefusalExpected: true);
                });
            }

            // =========================================================================
            // PART 3: TARGETED CHECKS OF DOCUMENTED OPTIONS, WARNINGS, HELP, AND OUTPUT FIDELITY
            // =========================================================================

            // 1. icp positional output example from docs/analysis-commands.md
            Exec("Probe_Icp_PositionalOutput", new[] { "icp", pBoxA, pBoxB, tmp.FilePath("icp_pos.obj"), "--max-iterations", "5" }, r =>
            {
                string e = CheckCliSuccess(r, tmp.FilePath("icp_pos.obj"));
                Record("Probe_Icp_PositionalOutput", r, e);
            });

            // 2. point_cloud .xyz format promised in help text
            Exec("Probe_PointCloud_XyzFormat", new[] { "point_cloud", pXyz, tmp.FilePath("pc_xyz.obj") }, r =>
            {
                string e = CheckCliSuccess(r, tmp.FilePath("pc_xyz.obj"));
                Record("Probe_PointCloud_XyzFormat", r, e);
            });

            // 3. terrain_basins help text mentions max_nodes (nonexistent) & drops collected reader warnings!
            Exec("Probe_TerrainBasins_HelpMaxNodes", new[] { "help", "terrain_basins" }, r =>
            {
                string raw = r.Stdout;
                bool mentionsMaxNodes = raw.Contains("max_nodes", StringComparison.Ordinal);
                bool hasParamMaxNodes = raw.Contains("\"name\": \"max_nodes\"", StringComparison.Ordinal) || raw.Contains("\"name\":\"max_nodes\"", StringComparison.Ordinal);
                string e = (mentionsMaxNodes && !hasParamMaxNodes)
                    ? "help description references 'max_nodes' but no 'max_nodes' parameter exists (param is 'max_basins')"
                    : "";
                Record("Probe_TerrainBasins_HelpMaxNodes", r, e);
            });
            Exec("Probe_TerrainBasins_DropsReaderWarnings", new[] { "terrain_basins", pNoisyTerrain }, r =>
            {
                string e = CheckCliSuccess(r);
                if (e == "" && !r.HasWarningsField)
                    e = "terrain_basins collects MeshFiles reader warnings (from 'V 1 2 3') but never emits 'warnings' field in JSON output";
                Record("Probe_TerrainBasins_DropsReaderWarnings", r, e);
            });

            // 4. convert strips UVs, normals, and groups!
            Exec("Probe_Convert_PreservesAttributes", new[] { "convert", pRichObj, tmp.FilePath("conv_rich.obj") }, r =>
            {
                string outP = tmp.FilePath("conv_rich.obj");
                string e = CheckCliSuccess(r, outP);
                if (e == "")
                {
                    var before = ParseObj(pRichObj);
                    var after = ParseObj(outP);
                    var lost = new List<string>();
                    if (before.UVCount > 0 && after.UVCount == 0) lost.Add($"UVs({before.UVCount}->0)");
                    if (before.NormalCount > 0 && after.NormalCount == 0) lost.Add($"Normals({before.NormalCount}->0)");
                    if (before.GroupCount > 0 && after.GroupCount == 0) lost.Add($"Groups({before.GroupCount}->0)");
                    if (lost.Count > 0 && r.Warnings.Count == 0)
                        e = $"convert silently dropped attributes with 0 warnings: {string.Join(", ", lost)}";
                }
                Record("Probe_Convert_PreservesAttributes", r, e);
            });

            // 5. repair LossWarning omits OpenSpaceFilled (violating docs/mesh-commands.md:41: "A loss also adds a warning")!
            {
                // Cube missing ~30% of triangles + side fin -> MeshRobustRepair marks ResultLosses = OpenSpaceFilled!
                var rnd = new Random(7);
                var openCube = MakeBox(-1, -1, -1, 1, 1, 1, 2);
                foreach (int tid in openCube.TriangleIndices().ToList())
                    if (rnd.NextDouble() < 0.3) openCube.RemoveTriangle(tid, false, false);
                int fa = openCube.AppendVertex(new Vector3d(1, 1, -1)), fb = openCube.AppendVertex(new Vector3d(1, 1, 0));
                int fc = openCube.AppendVertex(new Vector3d(1.6, 1.6, 0)), fd = openCube.AppendVertex(new Vector3d(1.6, 1.6, -1));
                openCube.AppendTriangle(fa, fb, fc);
                openCube.AppendTriangle(fa, fc, fd);
                openCube = new DMesh3(openCube, true);
                string pOpenSpace = tmp.FilePath("open_space.obj");
                WriteObjIndependent(pOpenSpace, openCube);

                var libRep = new MeshRobustRepair(new DMesh3(openCube)) { SolidifyResolution = 48, WrapRelativeAlpha = 20 };
                bool libOk = libRep.Apply();
                Exec("Probe_Repair_OpenSpaceFilledWarning", new[] { "repair", pOpenSpace, tmp.FilePath("open_space_rep.obj"), "--solidify-resolution", "48", "--wrap-relative-alpha", "20" }, r =>
                {
                    string e = "";
                    if (libOk && r.ExitCode == 0 && libRep.ResultLosses != MeshRobustRepair.Losses.None && r.Warnings.Count == 0)
                        e = $"MeshRobustRepair set ResultLosses={libRep.ResultLosses} (JSON result_losses non-empty) but g3cli emitted 0 warnings";
                    Record("Probe_Repair_OpenSpaceFilledWarning", r, e);
                });
            }

            // 6. Warnings Take(20) truncation drops operation/loss warning when OBJ has >20 reader warnings!
            Exec("Probe_Warnings_Take20DropsLossWarning", new[] { "repair", pNoisyObj, tmp.FilePath("noisy_rep.obj") }, r =>
            {
                string e = CheckCliSuccess(r, tmp.FilePath("noisy_rep.obj"));
                if (e == "")
                {
                    bool hasLossWarn = r.Warnings.Any(w => w.Contains("thick", StringComparison.OrdinalIgnoreCase) || w.Contains("plate", StringComparison.OrdinalIgnoreCase) || w.Contains("lost", StringComparison.OrdinalIgnoreCase));
                    if (!hasLossWarn)
                        e = $"25 OBJ reader warnings filled Take(20) cap (warns={r.Warnings.Count}), silently dropping MeshRobustRepair ResultLosses warning!";
                }
                Record("Probe_Warnings_Take20DropsLossWarning", r, e);
            });

            // 7. tolerance_boolean returns exit 0 with missing output file when result is empty!
            {
                string certOut = tmp.FilePath("tb_empty_cert.obj");
                string possOut = tmp.FilePath("tb_empty_poss.obj");
                Exec("Probe_ToleranceBoolean_MissingOutputOnEmpty", new[] { "tolerance_boolean", pBoxA, pBoxDisjoint, "--op", "intersection", "--tolerance", "0.05", "--certain-output", certOut, "--possible-output", possOut }, r =>
                {
                    string e = CheckCliSuccess(r);
                    if (e == "" && (!File.Exists(certOut) || !File.Exists(possOut)))
                        e = $"exit 0 with missing requested output files (certainExists={File.Exists(certOut)}, possibleExists={File.Exists(possOut)}) and warnings={r.Warnings.Count}";
                    Record("Probe_ToleranceBoolean_MissingOutputOnEmpty", r, e);
                });
            }

            // 8. remesh --safe outputs parts_lost: null despite computing RemeshLoss!
            Exec("Probe_Remesh_SafeNullPartsLost", new[] { "remesh", pBoxA, tmp.FilePath("rem_safe.obj"), "--safe=true", "--iterations", "2" }, r =>
            {
                string e = CheckCliSuccess(r, tmp.FilePath("rem_safe.obj"));
                if (e == "" && r.RootJson.TryGetProperty("parts_lost", out var pl) && pl.ValueKind == JsonValueKind.Null)
                    e = "remesh --safe returned parts_lost=null even though RemeshLoss was computed";
                Record("Probe_Remesh_SafeNullPartsLost", r, e);
            });

            // 9. sheet_extend --diagnose-only with --output silently ignores output and returns exit 0!
            {
                string seOut = tmp.FilePath("se_diag_out.obj");
                Exec("Probe_SheetExtend_DiagnoseOnlyIgnoresOutput", new[] { "sheet_extend", pSheet, pBoxA, seOut, "--diagnose-only=true" }, r =>
                {
                    string e = (r.ExitCode == 0 && !File.Exists(seOut))
                        ? "sheet_extend --diagnose-only accepted output path, returned exit 0, and wrote nothing (solid_boolean rejects this with invalid_arguments)"
                        : "";
                    Record("Probe_SheetExtend_DiagnoseOnlyIgnoresOutput", r, e);
                });
            }

            // 10. Negative / out-of-range options silently accepted with no effect or disabling guard!
            Exec("Probe_Offset_NegativeMaxMissingCells", new[] { "offset", pBoxA, tmp.FilePath("off_neg.obj"), "--method", "mesh_offset", "--distance", "0.2", "--max-missing-refine-cells", "-5" }, r =>
            {
                string e = CheckCliFailure(r, 2, "invalid_arguments");
                Record("Probe_Offset_NegativeMaxMissingCells", r, e, isRefusalExpected: true);
            });
            Exec("Probe_Remesh_NegativeGuardWorkBudget", new[] { "remesh", pBoxA, tmp.FilePath("rem_neg.obj"), "--guard-work-budget", "-5", "--iterations", "1" }, r =>
            {
                string e = CheckCliFailure(r, 2, "invalid_arguments");
                Record("Probe_Remesh_NegativeGuardWorkBudget", r, e, isRefusalExpected: true);
            });
            Exec("Probe_Repair_MinVolumeIouOutOfRange", new[] { "repair", pHole, tmp.FilePath("rep_iou.obj"), "--min-volume-iou", "2.5" }, r =>
            {
                string e = CheckCliFailure(r, 2, "invalid_arguments");
                Record("Probe_Repair_MinVolumeIouOutOfRange", r, e, isRefusalExpected: true);
            });
            Exec("Probe_Version_ExtraBogusArg", new[] { "version", "--bogus-flag" }, r =>
            {
                string e = CheckCliFailure(r, 2, "invalid_arguments");
                Record("Probe_Version_ExtraBogusArg", r, e, isRefusalExpected: true);
            });
            Exec("Probe_Compact_Twice", new[] { "version", "--compact", "--compact" }, r =>
            {
                string e = CheckCliSuccess(r);
                Record("Probe_Compact_Twice", r, e);
            });

            // 11. repair --method auto silently ignores invalid robust options!
            Exec("Probe_Repair_AutoIgnoresInvalidRobustOpt", new[] { "repair", pHole, tmp.FilePath("rep_auto.obj"), "--method", "auto", "--solidify-resolution", "-5" }, r =>
            {
                string e = CheckCliFailure(r, 2, "invalid_arguments");
                Record("Probe_Repair_AutoIgnoresInvalidRobustOpt", r, e, isRefusalExpected: true);
            });

            // 12. svg_export missing 'warnings' JSON key promised by docs/2d-and-terrain.md!
            Exec("Probe_SvgExport_MissingWarningsField", new[] { "svg_export", pPolyA, tmp.FilePath("svg_w.svg") }, r =>
            {
                string e = CheckCliSuccess(r, tmp.FilePath("svg_w.svg"));
                if (e == "" && !r.HasWarningsField)
                    e = "svg_export omits 'warnings' JSON field documented in docs/2d-and-terrain.md";
                Record("Probe_SvgExport_MissingWarningsField", r, e);
            });

            // 13. convert to .glb at far coordinates (x = 1e8 -> float32 collapses 1-unit box to 0 volume with exit 0 & 0 warnings!)
            {
                var farBox = MakeBox(1e8, 0, 0, 1e8 + 1.0, 1.0, 1.0, 2);
                string pFar = tmp.FilePath("far.obj"); WriteObjIndependent(pFar, farBox);
                string outGlb = tmp.FilePath("far.glb");
                Exec("Probe_Convert_FarGlbFloat32Loss", new[] { "convert", pFar, outGlb }, r =>
                {
                    string e = CheckCliSuccess(r, outGlb);
                    if (e == "" && r.Warnings.Count == 0)
                        e = "convert to .glb at x=1e8 (float32 ulp=8, collapsing a 1-unit box to 0 volume) returned exit 0 with 0 warnings";
                    Record("Probe_Convert_FarGlbFloat32Loss", r, e);
                });
            }

            // 14. geodesic --from --to --method polyhedral silently accepts and ignores --method polyhedral!
            Exec("Probe_Geodesic_PathIgnoresPolyhedralMethod", new[] { "geodesic", pBoxA, "--from", "0", "--to", "5", "--method", "polyhedral" }, r =>
            {
                // All other distance-only options are rejected with invalid_arguments in path mode; --method polyhedral is silently ignored!
                string e = r.ExitCode == 0
                    ? "geodesic --from/--to silently accepted --method polyhedral (exit 0) and ignored it, whereas all other distance-only options are rejected"
                    : "";
                Record("Probe_Geodesic_PathIgnoresPolyhedralMethod", r, e);
            });

            // 15. Case-sensitive bool parsing: `--binary TRUE` fails with invalid_arguments!
            Exec("Probe_BoolArg_UppercaseTRUE", new[] { "convert", pBoxA, tmp.FilePath("bool_uc.stl"), "--binary", "TRUE" }, r =>
            {
                string e = CheckCliSuccess(r, tmp.FilePath("bool_uc.stl"));
                Record("Probe_BoolArg_UppercaseTRUE", r, e);
            });

            // 16. boolean --safe-rounding=false on rotated intersecting boxes: when rounding_clean==false, exit 0 with 0 warnings!
            {
                var bRot = MakeTiltedBox(2.0, 3);
                string pBRot = tmp.FilePath("b_rot.obj"); WriteObjIndependent(pBRot, bRot);
                string outBool = tmp.FilePath("bool_unclean.obj");
                Exec("Probe_Boolean_UncleanRoundingNoWarning", new[] { "boolean", pBoxA, pBRot, outBool, "--op", "union", "--safe-rounding=false" }, r =>
                {
                    string e = CheckCliSuccess(r, outBool);
                    if (e == "" && r.RootJson.TryGetProperty("rounding_clean", out var rc) && rc.ValueKind == JsonValueKind.False && r.Warnings.Count == 0)
                        e = "boolean reported rounding_clean=false (self-intersecting/degenerate rounded output) with exit 0 and 0 warnings";
                    Record("Probe_Boolean_UncleanRoundingNoWarning", r, e);
                });
            }

            // 17. Option-effect verification sweep across core commands (documented options actually change output vs default)
            Exec("OptEffect_Hull3d_MergeCoplanar", new[] { "hull3d", pLShape, tmp.FilePath("opt_hull_nomerge.obj"), "--merge-coplanar=false" }, r =>
            {
                string pMerge = tmp.FilePath("s_hull3d.obj"), pNoMerge = tmp.FilePath("opt_hull_nomerge.obj");
                string e = CheckCliSuccess(r, pNoMerge);
                if (e == "" && ParseMeshFile(pMerge).TriangleCount == ParseMeshFile(pNoMerge).TriangleCount)
                    e = "hull3d --merge-coplanar=false produced identical triangle count to default";
                Record("OptEffect_Hull3d_MergeCoplanar", r, e);
            });
            Exec("OptEffect_PlaneCut_NoFillHoles", new[] { "plane_cut", pBoxA, tmp.FilePath("opt_pc_nofill.obj"), "--origin", "0,0,1", "--normal", "0,0,1", "--fill-holes=false" }, r =>
            {
                string pNoFill = tmp.FilePath("opt_pc_nofill.obj");
                string e = CheckCliSuccess(r, pNoFill);
                if (e == "" && ParseMeshFile(pNoFill).BoundaryEdges == 0)
                    e = "plane_cut --fill-holes=false still produced closed mesh";
                Record("OptEffect_PlaneCut_NoFillHoles", r, e);
            });
            Exec("OptEffect_MiteredOffset_Inward", new[] { "mitered_offset", pBoxA, tmp.FilePath("opt_mo_in.obj"), "--distance", "0.1", "--mode", "inward" }, r =>
            {
                string pIn = tmp.FilePath("opt_mo_in.obj");
                string e = CheckCliSuccess(r, pIn);
                if (e == "" && ParseMeshFile(pIn).SignedVolume >= 8.0)
                    e = "mitered_offset --mode inward did not shrink box volume";
                Record("OptEffect_MiteredOffset_Inward", r, e);
            });
            Exec("OptEffect_Smooth_Iterations", new[] { "smooth", pLShape, tmp.FilePath("opt_sm_10.obj"), "--iterations", "10", "--alpha", "0.5" }, r =>
            {
                string pSm = tmp.FilePath("opt_sm_10.obj");
                string e = CheckCliSuccess(r, pSm);
                if (e == "" && ParseMeshFile(pSm).GeometryHash == CaptureDMesh(lShape).GeometryHash)
                    e = "smooth --iterations 10 --alpha 0.5 had no effect";
                Record("OptEffect_Smooth_Iterations", r, e);
            });

            // Summary output
            _out.WriteLine($"=== Wave C Full g3cli Campaign (all 52 commands + help/version/mcp + options + error paths) ===");
            _out.WriteLine($"run={st.Run} right={st.Right} marked={st.Marked} refused={st.Refused} timedOut={st.TimedOut} silentlyWrong={st.SilentlyWrong}");
            if (st.RefusedByReason.Count > 0)
            {
                _out.WriteLine("Refused by reason (top 25):");
                foreach (var kv in st.RefusedByReason.OrderByDescending(x => x.Value).Take(25))
                    _out.WriteLine($"  {kv.Value,4}x  {kv.Key}");
            }
            if (st.WrongByCategory.Count > 0)
            {
                _out.WriteLine("Silently wrong / anomalies by category:");
                foreach (var kv in st.WrongByCategory.OrderByDescending(x => x.Value))
                    _out.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                _out.WriteLine("Samples:");
                foreach (var s in st.Samples) _out.WriteLine(s);
            }

            Assert.True(allCmdNames.Count >= 52, $"Expected >= 52 commands in help, got {allCmdNames.Count}");
            Assert.True(st.Run >= 220);
        }

        static DMesh3 MakeTerrainGrid(int nx, int ny, double size, Func<double, double, double> zf)
        {
            var m = new DMesh3();
            int[,] v = new int[nx + 1, ny + 1];
            for (int iy = 0; iy <= ny; ++iy)
                for (int ix = 0; ix <= nx; ++ix)
                {
                    double x = size * ix / nx, y = size * iy / ny;
                    v[ix, iy] = m.AppendVertex(new Vector3d(x, y, zf(x, y)));
                }
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                {
                    m.AppendTriangle(v[ix, iy], v[ix + 1, iy], v[ix + 1, iy + 1]);
                    m.AppendTriangle(v[ix, iy], v[ix + 1, iy + 1], v[ix, iy + 1]);
                }
            return m;
        }
    }
}
