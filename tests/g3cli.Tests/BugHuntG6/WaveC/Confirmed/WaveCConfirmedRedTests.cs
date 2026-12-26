using System;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using Xunit;
using static g3cli.Tests.BugHuntG6.WaveC.WaveCIndependentChecker;

namespace g3cli.Tests.BugHuntG6.WaveC.Confirmed
{
    /// <summary>
    /// Confirmed RED tests for Wave C (g3cli end-to-end via real child process).
    /// Every test runs the actual g3cli executable via `dotnet g3cli.dll ...`, checks the documented
    /// contract against independent parsers and OS exit codes, and FAILS (RED) on current origin/master.
    /// Ordered from most easily met on everyday user inputs to least likely (10 distinct causes).
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveC_ConfirmedRed")]
    public class WaveCConfirmedRedTests
    {
        /// <summary>
        /// F01: `g3cli convert` silently strips vertex UVs, vertex normals, and triangle groups when
        /// converting between attribute-capable formats (e.g. OBJ -> OBJ), returning exit 0 with 0 warnings.
        /// (Commands.cs:1265 passes default uvs:false, groups:false; MeshFiles.cs:77-84 never enables normals/colors.)
        /// </summary>
        [Fact]
        public void F01_Convert_SilentlyStripsUVsNormalsAndGroupsWithExit0AndNoWarnings()
        {
            using var tmp = new TempWorkDir("g6_wc_f01_");
            var box = MakeBox(0, 0, 0, 2, 2, 2, 3);
            string inPath = tmp.FilePath("rich.obj");
            string outPath = tmp.FilePath("out.obj");
            WriteObjIndependent(inPath, box, writeUVs: true, writeNormals: true, writeGroups: true);

            var before = ParseObj(inPath);
            Assert.True(before.UVCount > 0 && before.NormalCount > 0 && before.GroupCount > 0);

            var r = RunCliProcess(new[] { "convert", inPath, outPath });
            try
            {
                Assert.Equal("", CheckCliSuccess(r, outPath));
                var after = ParseObj(outPath);
                bool lostAny = (after.UVCount == 0) || (after.NormalCount == 0) || (after.GroupCount == 0);
                // Either convert must preserve attributes supported by the target format, or warn the user!
                Assert.False(lostAny && r.Warnings.Count == 0,
                    $"convert returned exit 0 with 0 warnings while silently stripping attributes: " +
                    $"UVs {before.UVCount}->{after.UVCount}, Normals {before.NormalCount}->{after.NormalCount}, Groups {before.GroupCount}->{after.GroupCount}");
            }
            finally { r.DisposeDoc(); }
        }

        /// <summary>
        /// F02: `g3cli icp` fails with exit 2 (`invalid_arguments`) on the only CLI example documented in
        /// tools/g3cli/docs/analysis-commands.md:159 (`g3cli icp source target output --max-iterations 25`),
        /// because `output` omits `Positional = true` in PointCloudIcpRemeshCommands.cs:28.
        /// </summary>
        [Fact]
        public void F02_Icp_DocumentedPositionalOutputExampleFailsWithExit2()
        {
            using var tmp = new TempWorkDir("g6_wc_f02_");
            string pSrc = tmp.FilePath("src.obj"); WriteObjIndependent(pSrc, MakeBox(0, 0, 0, 2, 2, 2, 2));
            string pDst = tmp.FilePath("dst.obj"); WriteObjIndependent(pDst, MakeBox(0.1, 0, 0, 2.1, 2, 2, 2));
            string pOut = tmp.FilePath("aligned.obj");

            var r = RunCliProcess(new[] { "icp", pSrc, pDst, pOut, "--max-iterations", "10" });
            try
            {
                string err = CheckCliSuccess(r, pOut);
                Assert.True(string.IsNullOrEmpty(err),
                    $"Documented positional `g3cli icp src dst out` failed: {err}");
            }
            finally { r.DisposeDoc(); }
        }

        /// <summary>
        /// F03: `g3cli point_cloud` help text promises `.xyz` input ("from a point cloud (.ply, .xyz via mesh reader)"),
        /// and StandardMeshReader supports `.xyz`, yet MeshFiles.ReadFormats omits "xyz" so passing a `.xyz` file
        /// fails with exit 3 (`unknown_format`).
        /// </summary>
        [Fact]
        public void F03_PointCloud_HelpPromisesXyzFormatButCliRejectsXyzWithExit3()
        {
            using var tmp = new TempWorkDir("g6_wc_f03_");
            var help = RunCliProcess(new[] { "help", "point_cloud" });
            try
            {
                Assert.Equal("", CheckCliSuccess(help));
                Assert.Contains(".xyz", help.Stdout, StringComparison.OrdinalIgnoreCase);
            }
            finally { help.DisposeDoc(); }

            var dense = MakeBox(0, 0, 0, 2, 2, 2, 5);
            string pXyz = tmp.FilePath("cloud.xyz");
            string pOut = tmp.FilePath("surface.obj");
            using (var sw = new StreamWriter(pXyz))
            {
                foreach (int vid in dense.VertexIndices())
                {
                    Vector3d p = dense.GetVertex(vid);
                    sw.WriteLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", p.x, p.y, p.z));
                }
            }

            var r = RunCliProcess(new[] { "point_cloud", pXyz, pOut });
            try
            {
                string err = CheckCliSuccess(r, pOut);
                Assert.True(string.IsNullOrEmpty(err),
                    $"point_cloud advertised '.xyz' in help text but rejected cloud.xyz: {err}");
            }
            finally { r.DisposeDoc(); }
        }

        /// <summary>
        /// F04: `g3cli help` lists `mcp` in `"commands"` alongside `g3cli help <command>`, yet `g3cli help mcp`
        /// fails with exit 2 (`unknown_command`) and `g3cli mcp --help` fails with exit 2 (`invalid_arguments`).
        /// </summary>
        [Fact]
        public void F04_Help_ListsMcpCommandButHelpMcpAndMcpHelpFailWithExit2()
        {
            var rootHelp = RunCliProcess(new[] { "help" });
            try
            {
                Assert.Equal("", CheckCliSuccess(rootHelp));
                bool listsMcp = rootHelp.RootJson.GetProperty("commands").EnumerateArray()
                    .Any(c => c.GetProperty("name").GetString() == "mcp");
                Assert.True(listsMcp, "Root `g3cli help` lists 'mcp' in commands");
            }
            finally { rootHelp.DisposeDoc(); }

            var helpMcp = RunCliProcess(new[] { "help", "mcp" });
            var mcpHelp = RunCliProcess(new[] { "mcp", "--help" });
            try
            {
                string e1 = CheckCliSuccess(helpMcp);
                string e2 = CheckCliSuccess(mcpHelp);
                Assert.True(string.IsNullOrEmpty(e1) && string.IsNullOrEmpty(e2),
                    $"help mcp -> ({e1}); mcp --help -> ({e2})");
            }
            finally
            {
                helpMcp.DisposeDoc();
                mcpHelp.DisposeDoc();
            }
        }

        /// <summary>
        /// F05: CommandSpec.IsBoolText is case-sensitive (`true|false|1|0` only). Passing `--return-geojson False`
        /// (e.g. from PowerShell `$false` or Python `str(False)`) to commands with an optional positional output
        /// (`contours`, `dgm`, `cell_volumes`, `polygon_solids`) silently INVERTS the boolean to `true`, treats
        /// `"False"` as the positional output path, exits 0, and writes a stray `./False` file in the working directory.
        /// </summary>
        [Fact]
        public void F05_CaseSensitiveBoolFlag_InvertsFalseToTrueAndWritesStrayFileNamedFalse()
        {
            using var tmp = new TempWorkDir("g6_wc_f05_");
            var terrain = new DMesh3();
            int n = 4;
            int[,] v = new int[n + 1, n + 1];
            for (int iy = 0; iy <= n; ++iy)
                for (int ix = 0; ix <= n; ++ix)
                    v[ix, iy] = terrain.AppendVertex(new Vector3d(ix, iy, 0.5 * ix));
            for (int iy = 0; iy < n; ++iy)
                for (int ix = 0; ix < n; ++ix)
                {
                    terrain.AppendTriangle(v[ix, iy], v[ix + 1, iy], v[ix + 1, iy + 1]);
                    terrain.AppendTriangle(v[ix, iy], v[ix + 1, iy + 1], v[ix, iy + 1]);
                }
            string pTerrain = tmp.FilePath("terrain.obj");
            WriteObjIndependent(pTerrain, terrain);

            // Run inside isolated tmp.Root working directory so any stray `./False` is created and cleaned inside tmp!
            var r = RunCliProcess(new[] { "contours", pTerrain, "--interval", "1.0", "--return-geojson", "False" }, workingDirectory: tmp.Root);
            try
            {
                string strayFile = tmp.FilePath("False");
                bool wroteStray = File.Exists(strayFile);
                bool invertedToGeoJson = r.ValidJson && r.RootJson.TryGetProperty("geojson", out var gj) && gj.ValueKind != JsonValueKind.Null;
                // Must NEVER return exit 0 while silently inverting `--return-geojson False` to `true` and creating `./False`!
                Assert.False(r.ExitCode == 0 && (wroteStray || invertedToGeoJson),
                    $"contours --return-geojson False exited 0, inverted return_geojson={invertedToGeoJson}, and wrote stray file './False'={wroteStray}");
            }
            finally { r.DisposeDoc(); }
        }

        /// <summary>
        /// F06: `g3cli repair` leaves `--min-volume-iou` unvalidated (accepting `2.5` or `-1` with exit 0, unlike
        /// `g3cli qa` which validates `[0, 1]`), and under `--method auto` silently ignores and skips validation of
        /// robust-only options such as `--solidify-resolution -5`.
        /// </summary>
        [Fact]
        public void F06_Repair_AcceptsInvalidMinVolumeIouAndIgnoresInvalidRobustOptionsInAutoMode()
        {
            using var tmp = new TempWorkDir("g6_wc_f06_");
            string pHole = tmp.FilePath("hole.obj"); WriteObjIndependent(pHole, MakeBoxWithHole(2.0, 3));
            string out1 = tmp.FilePath("out1.obj");
            string out2 = tmp.FilePath("out2.obj");

            var rIou = RunCliProcess(new[] { "repair", pHole, out1, "--min-volume-iou", "2.5" });
            var rAuto = RunCliProcess(new[] { "repair", pHole, out2, "--method", "auto", "--solidify-resolution", "-5" });
            try
            {
                string e1 = CheckCliFailure(rIou, 2, "invalid_arguments");
                string e2 = CheckCliFailure(rAuto, 2, "invalid_arguments");
                Assert.True(string.IsNullOrEmpty(e1) && string.IsNullOrEmpty(e2),
                    $"repair --min-volume-iou 2.5 -> ({e1}); repair --method auto --solidify-resolution -5 -> ({e2})");
            }
            finally
            {
                rIou.DisposeDoc();
                rAuto.DisposeDoc();
            }
        }

        /// <summary>
        /// F07: `g3cli tolerance_boolean` skips writing `--certain-output` / `--possible-output` when the result
        /// mesh has 0 triangles (e.g. disjoint intersection), returning exit 0 with 0 warnings while leaving requested
        /// output files missing — and even accepting a non-existent output folder without returning exit 4 (`write_error`).
        /// </summary>
        [Fact]
        public void F07_ToleranceBoolean_EmptyResultReturnsExit0WithMissingFilesAndIgnoresBadOutputDir()
        {
            using var tmp = new TempWorkDir("g6_wc_f07_");
            string pA = tmp.FilePath("a.obj"); WriteObjIndependent(pA, MakeBox(0, 0, 0, 2, 2, 2, 2));
            string pB = tmp.FilePath("b.obj"); WriteObjIndependent(pB, MakeBox(10, 10, 10, 12, 12, 12, 2));
            string badCert = Path.Combine(tmp.FilePath("no_such_dir"), "certain.obj");
            string badPoss = Path.Combine(tmp.FilePath("no_such_dir"), "possible.obj");

            var r = RunCliProcess(new[] {
                "tolerance_boolean", pA, pB, "--op", "intersection", "--tolerance", "0.05",
                "--certain-output", badCert, "--possible-output", badPoss
            });
            try
            {
                string err = CheckCliFailure(r, 4, "write_error");
                Assert.True(string.IsNullOrEmpty(err),
                    $"tolerance_boolean accepted non-existent output folder on empty result: {err}");
            }
            finally { r.DisposeDoc(); }
        }

        /// <summary>
        /// F08: `g3cli terrain_basins` collects MeshFiles.Read warnings into a list (TerrainBasinsCommand.cs:37-38)
        /// and then discards them — never emitting `"warnings"` in its JSON response — AND its help text documents
        /// nonexistent `max_nodes` instead of `max_basins` (TerrainBasinsCommand.cs:18, 24).
        /// </summary>
        [Fact]
        public void F08_TerrainBasins_DiscardsReaderWarningsAndDocumentsWrongOptionName()
        {
            using var tmp = new TempWorkDir("g6_wc_f08_");
            var terrain = new DMesh3();
            int n = 4;
            int[,] v = new int[n + 1, n + 1];
            for (int iy = 0; iy <= n; ++iy)
                for (int ix = 0; ix <= n; ++ix)
                {
                    double dx = ix - 2.0, dy = iy - 2.0;
                    v[ix, iy] = terrain.AppendVertex(new Vector3d(ix, iy, 5.0 - Math.Exp(-(dx * dx + dy * dy))));
                }
            for (int iy = 0; iy < n; ++iy)
                for (int ix = 0; ix < n; ++ix)
                {
                    terrain.AppendTriangle(v[ix, iy], v[ix + 1, iy], v[ix + 1, iy + 1]);
                    terrain.AppendTriangle(v[ix, iy], v[ix + 1, iy + 1], v[ix, iy + 1]);
                }
            string pNoisy = tmp.FilePath("noisy_terrain.obj");
            WriteObjIndependent(pNoisy, terrain);
            File.AppendAllText(pNoisy, "V 1 2 3\n"); // triggers OBJReader warningEvent!

            var r = RunCliProcess(new[] { "terrain_basins", pNoisy });
            var help = RunCliProcess(new[] { "help", "terrain_basins" });
            try
            {
                Assert.Equal("", CheckCliSuccess(r));
                Assert.True(r.HasWarningsField && r.Warnings.Count > 0,
                    $"terrain_basins discarded OBJReader warning from 'V 1 2 3' (HasWarningsField={r.HasWarningsField}, count={r.Warnings.Count})");
                Assert.DoesNotContain("max_nodes", help.Stdout, StringComparison.Ordinal);
            }
            finally
            {
                r.DisposeDoc();
                help.DisposeDoc();
            }
        }

        /// <summary>
        /// F09: `g3cli geodesic` in path mode (`--from`/`--to`) rejects every other distance-only option with
        /// `invalid_arguments`, yet silently accepts and ignores `--method polyhedral` with exit 0 and 0 warnings.
        /// </summary>
        [Fact]
        public void F09_Geodesic_PathModeSilentlyAcceptsAndIgnoresMethodPolyhedral()
        {
            using var tmp = new TempWorkDir("g6_wc_f09_");
            string pBox = tmp.FilePath("box.obj"); WriteObjIndependent(pBox, MakeBox(0, 0, 0, 2, 2, 2, 3));

            var r = RunCliProcess(new[] { "geodesic", pBox, "--from", "0", "--to", "5", "--method", "polyhedral" });
            try
            {
                string err = CheckCliFailure(r, 2, "invalid_arguments");
                Assert.True(string.IsNullOrEmpty(err),
                    $"geodesic --from/--to silently accepted and ignored --method polyhedral: {err}");
            }
            finally { r.DisposeDoc(); }
        }

        /// <summary>
        /// F10: `g3cli partition --output-dir <existing-file>` crashes with an unhandled IOException -> exit 70
        /// (`internal_error`) instead of exit 4 (`write_error`), because ExactSpatialCutCommands.cs:204-205 calls
        /// Directory.CreateDirectory without a File.Exists check or try/catch (unlike ConvexDecompCommand).
        /// </summary>
        [Fact]
        public void F10_Partition_ExistingFileAsOutputDirCrashesWithExit70InternalError()
        {
            using var tmp = new TempWorkDir("g6_wc_f10_");
            string pA = tmp.FilePath("a.obj"); WriteObjIndependent(pA, MakeBox(0, 0, 0, 2, 2, 2, 2));
            string pB = tmp.FilePath("b.obj"); WriteObjIndependent(pB, MakeBox(1, 0, 0, 3, 2, 2, 2));
            string blockingFile = tmp.FilePath("existing_file.txt");
            File.WriteAllText(blockingFile, "not a directory");

            var r = RunCliProcess(new[] { "partition", $"{pA},{pB}", "--output-dir", blockingFile });
            try
            {
                string err = CheckCliFailure(r, 4, "write_error");
                Assert.True(string.IsNullOrEmpty(err),
                    $"partition --output-dir <file> crashed instead of write_error (exit 4): {err}");
            }
            finally { r.DisposeDoc(); }
        }
    }
}
