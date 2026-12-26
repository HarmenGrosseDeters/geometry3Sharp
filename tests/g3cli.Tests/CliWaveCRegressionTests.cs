// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary>
    /// Regression tests for CLI defects found in #3930 Wave C: convert attribute preservation,
    /// case-insensitive boolean flags, icp positional output, point_cloud .xyz input, help mcp,
    /// repair option validation, tolerance_boolean empty output handling, terrain_basins warnings
    /// and help text, geodesic path mode --method rejection, and partition output_dir write_error.
    /// </summary>
    public class CliWaveCRegressionTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public CliWaveCRegressionTests(TestMeshes meshes) { m = meshes; }

        static void AssertOk(int exit, JsonObject r)
        {
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["code"]));
        }

        static void AssertError(int exit, JsonObject r, string code, int expectedExit)
        {
            Assert.Equal(expectedExit, exit);
            Assert.Equal(code, S(r["code"]));
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeTerrain(int n = 4, bool depression = false)
        {
            var mesh = new DMesh3();
            int[,] v = new int[n + 1, n + 1];
            for (int iy = 0; iy <= n; ++iy)
                for (int ix = 0; ix <= n; ++ix) {
                    double z;
                    if (depression) {
                        double dx = ix - 0.5 * n, dy = iy - 0.5 * n;
                        z = 5.0 - Math.Exp(-(dx * dx + dy * dy));
                    } else {
                        z = 0.5 * ix;
                    }
                    v[ix, iy] = mesh.AppendVertex(new Vector3d(ix, iy, z));
                }
            for (int iy = 0; iy < n; ++iy)
                for (int ix = 0; ix < n; ++ix) {
                    mesh.AppendTriangle(v[ix, iy], v[ix + 1, iy], v[ix + 1, iy + 1]);
                    mesh.AppendTriangle(v[ix, iy], v[ix + 1, iy + 1], v[ix, iy + 1]);
                }
            return mesh;
        }

        [Fact]
        public void Convert_PreservesAttributesOnSupportedFormats_AndWarnsWhenFormatOmitsThem()
        {
            DMesh3 box = MakeBox(0, 0, 0, 2, 2, 2, 2);
            box.EnableVertexNormals(Vector3f.AxisZ);
            box.EnableVertexColors(new Vector3f(0.25f, 0.5f, 0.75f));
            box.EnableVertexUVs(Vector2f.Zero);
            box.EnableTriangleGroups(1);
            foreach (int vid in box.VertexIndices()) {
                Vector3d p = box.GetVertex(vid);
                Vector3f nrm = new Vector3f((float)(p.x - 1), (float)(p.y - 1), (float)(p.z - 1)).Normalized;
                box.SetVertexNormal(vid, nrm);
                box.SetVertexUV(vid, new Vector2f((float)(p.x * 0.5), (float)(p.y * 0.5)));
                box.SetVertexColor(vid, new Vector3f((float)(p.x * 0.5), (float)(p.y * 0.5), (float)(p.z * 0.5)));
            }
            int idx = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, (idx++ % 3) + 1);

            string inObj = m.Path_("conv_attr_in.obj");
            StandardMeshWriter.WriteMesh(inObj, box, new WriteOptions {
                bPerVertexNormals = true,
                bPerVertexColors = true,
                bPerVertexUVs = true,
                bWriteGroups = true,
            });

            // OBJ -> OBJ preserves normals, colors, UVs, and triangle groups without warnings.
            string outObj = m.Path_("conv_attr_out.obj");
            var (exitObj, rObj) = Run("convert", inObj, outObj);
            AssertOk(exitObj, rObj);
            Assert.Empty(rObj["warnings"].AsArray());
            DMesh3 backObj = StandardMeshReader.ReadMesh(outObj);
            Assert.True(backObj.HasVertexNormals);
            Assert.True(backObj.HasVertexColors);
            Assert.True(backObj.HasVertexUVs);
            Assert.True(backObj.HasTriangleGroups);
            Assert.True(backObj.TriangleIndices().Select(backObj.GetTriangleGroup).Distinct().Count() >= 3);

            // OBJ -> PLY preserves normals, colors, UVs and warns that PLY omits triangle groups.
            string outPly = m.Path_("conv_attr_out.ply");
            var (exitPly, rPly) = Run("convert", inObj, outPly);
            AssertOk(exitPly, rPly);
            DMesh3 backPly = StandardMeshReader.ReadMesh(outPly);
            Assert.True(backPly.HasVertexNormals);
            Assert.True(backPly.HasVertexColors);
            Assert.True(backPly.HasVertexUVs);
            Assert.Contains(rPly["warnings"].AsArray(), w => S(w).Contains("triangle groups"));

            // OBJ -> STL warns that normals, colors, UVs, and groups are omitted.
            string outStl = m.Path_("conv_attr_out.stl");
            var (exitStl, rStl) = Run("convert", inObj, outStl);
            AssertOk(exitStl, rStl);
            Assert.Contains(rStl["warnings"].AsArray(), w =>
                S(w).Contains("vertex normals") && S(w).Contains("vertex colors")
                && S(w).Contains("vertex UVs") && S(w).Contains("triangle groups"));
        }

        [Fact]
        public void Icp_AcceptsPositionalOutputPath()
        {
            string src = m.Path_("icp_pos_src.obj");
            string dst = m.Path_("icp_pos_dst.obj");
            string aligned = m.Path_("icp_pos_out.obj");
            StandardMeshWriter.WriteMesh(src, MakeBox(0.1, 0, 0, 2.1, 2, 2, 2), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(dst, MakeBox(0, 0, 0, 2, 2, 2, 2), WriteOptions.Defaults);

            var (exit, r) = Run("icp", src, dst, aligned, "--max-iterations", "20");
            AssertOk(exit, r);
            Assert.Equal(aligned, S(r["output"]));
            Assert.True(File.Exists(aligned));
        }

        [Fact]
        public void PointCloud_ReadsXyzInput()
        {
            DMesh3 dense = MakeBox(0, 0, 0, 2, 2, 2, 5);
            string xyz = m.Path_("pc_input.xyz");
            string outObj = m.Path_("pc_xyz_out.obj");
            using (var sw = new StreamWriter(xyz)) {
                foreach (int vid in dense.VertexIndices()) {
                    Vector3d p = dense.GetVertex(vid);
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", p.x, p.y, p.z));
                }
            }

            var (exit, r) = Run("point_cloud", xyz, outObj);
            AssertOk(exit, r);
            Assert.True(I(r["input_points"]) >= 100);
            Assert.True(B(r["mesh"]["closed"]));
            Assert.True(File.Exists(outObj));
        }

        [Fact]
        public void Help_SupportsMcpSubcommandAndHelpFlag()
        {
            var (e1, r1) = Run("help", "mcp");
            AssertOk(e1, r1);
            Assert.Equal("mcp", S(r1["name"]));
            Assert.NotNull(r1["arguments"]["timeout_ms"]);

            var (e2, r2) = Run("mcp", "--help");
            AssertOk(e2, r2);
            Assert.Equal("mcp", S(r2["name"]));
            Assert.NotNull(r2["arguments"]["timeout_ms"]);

            var (e3, r3) = Run("mcp", "-h");
            AssertOk(e3, r3);
            Assert.Equal("mcp", S(r3["name"]));
        }

        [Fact]
        public void BooleanFlags_AreCaseInsensitive_AndDoNotWriteStrayPositionalFile()
        {
            string terrain = m.Path_("bool_case_terrain.obj");
            StandardMeshWriter.WriteMesh(terrain, MakeTerrain(4, depression: false), WriteOptions.Defaults);

            string outFile = m.Path_("bool_case_out.geojson");
            var (e1, r1) = Run("contours", terrain, outFile, "--interval", "1.0", "--return-geojson", "False");
            AssertOk(e1, r1);
            Assert.Null(r1["result_geojson"]);
            Assert.True(File.Exists(outFile));

            // Without positional output: "False" must be parsed as the flag value, never as a filename.
            var (e2, r2) = Run("contours", terrain, "--interval", "1.0", "--return-geojson", "False");
            AssertOk(e2, r2);
            Assert.Null(r2["result_geojson"]);
            Assert.Null(r2["output"]);

            var (e3, r3) = Run("contours", terrain, "--interval", "1.0", "--return-geojson", "TRUE");
            AssertOk(e3, r3);
            Assert.NotNull(r3["result_geojson"]);

            var (e4, r4) = Run("contours", terrain, "--interval", "1.0", "--return-geojson=False");
            AssertOk(e4, r4);
            Assert.Null(r4["result_geojson"]);
        }

        [Fact]
        public void Repair_ValidatesMinVolumeIou_AndRejectsInvalidRobustOptionsInAutoMode()
        {
            string out1 = m.Path_("rep_bad_iou1.obj");
            var (e1, r1) = Run("repair", m.Open, out1, "--min-volume-iou", "2.5");
            AssertError(e1, r1, "invalid_arguments", 2);
            Assert.Contains("min_volume_iou", S(r1["message"]));

            string out2 = m.Path_("rep_bad_iou2.obj");
            var (e2, r2) = Run("repair", m.Open, out2, "--min-volume-iou", "-0.1");
            AssertError(e2, r2, "invalid_arguments", 2);
            Assert.Contains("min_volume_iou", S(r2["message"]));

            string out3 = m.Path_("rep_auto_bad_res.obj");
            var (e3, r3) = Run("repair", m.Open, out3, "--method", "auto", "--solidify-resolution", "-5");
            AssertError(e3, r3, "invalid_arguments", 2);
            Assert.Contains("solidify_resolution", S(r3["message"]));

            // Valid robust-only option in auto mode still succeeds (compatibility) and emits a warning.
            string out4 = m.Path_("rep_auto_warn.obj");
            var (e4, r4) = Run("repair", m.Cube, out4, "--method", "auto", "--solidify-resolution", "64");
            AssertOk(e4, r4);
            Assert.Contains(r4["warnings"].AsArray(), w => S(w).Contains("solidify_resolution"));
        }

        [Fact]
        public void ToleranceBoolean_EmptyResultWritesRequestedFiles_AndRejectsMissingOutputDir()
        {
            string a = m.Path_("tb_disj_a.obj");
            string b = m.Path_("tb_disj_b.obj");
            StandardMeshWriter.WriteMesh(a, MakeBox(0, 0, 0, 2, 2, 2, 2), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(b, MakeBox(10, 10, 10, 12, 12, 12, 2), WriteOptions.Defaults);

            // Missing output folder must fail with write_error even when the result mesh is empty.
            string badCert = Path.Combine(m.Path_("no_such_tb_dir"), "certain.obj");
            string badPoss = Path.Combine(m.Path_("no_such_tb_dir"), "possible.obj");
            var (eBad, rBad) = Run("tolerance_boolean", a, b, "--op", "intersection", "--tolerance", "0.05",
                "--certain-output", badCert, "--possible-output", badPoss);
            AssertError(eBad, rBad, "write_error", 4);

            // Valid output folder writes empty files and reports certain_empty / possible_empty.
            string goodCert = m.Path_("tb_empty_cert.obj");
            string goodPoss = m.Path_("tb_empty_poss.obj");
            var (eOk, rOk) = Run("tolerance_boolean", a, b, "--op", "intersection", "--tolerance", "0.05",
                "--certain-output", goodCert, "--possible-output", goodPoss);
            AssertOk(eOk, rOk);
            Assert.True(File.Exists(goodCert));
            Assert.True(File.Exists(goodPoss));
            Assert.True(B(rOk["certain_empty"]));
            Assert.True(B(rOk["possible_empty"]));
        }

        [Fact]
        public void TerrainBasins_EmitsReaderWarnings_AndHelpDocumentsMaxBasins()
        {
            string noisy = m.Path_("tb_noisy_terrain.obj");
            StandardMeshWriter.WriteMesh(noisy, MakeTerrain(4, depression: true), WriteOptions.Defaults);
            File.AppendAllText(noisy, "V 1 2 3\n");

            var (e1, r1) = Run("terrain_basins", noisy);
            AssertOk(e1, r1);
            Assert.NotNull(r1["warnings"]);
            Assert.NotEmpty(r1["warnings"].AsArray());

            var (eHelp, rHelp) = Run("help", "terrain_basins");
            AssertOk(eHelp, rHelp);
            Assert.DoesNotContain("max_nodes", S(rHelp["description"]));
            Assert.Contains("max_basins", S(rHelp["description"]));
        }

        [Fact]
        public void Geodesic_PathModeRejectsExplicitMethodOption()
        {
            var (e1, r1) = Run("geodesic", m.Cube, "--from", "0", "--to", "5", "--method", "polyhedral");
            AssertError(e1, r1, "invalid_arguments", 2);
            Assert.Contains("method", S(r1["message"]));

            var (e2, r2) = Run("geodesic", m.Cube, "--from", "0", "--to", "5", "--method", "heat");
            AssertError(e2, r2, "invalid_arguments", 2);
            Assert.Contains("method", S(r2["message"]));

            // Default path mode without --method still succeeds.
            var (e3, r3) = Run("geodesic", m.Cube, "--from", "0", "--to", "5");
            AssertOk(e3, r3);
        }

        [Fact]
        public void Partition_ExistingFileAsOutputDir_ReturnsWriteError()
        {
            string a = m.Path_("part_a.obj");
            string b = m.Path_("part_b.obj");
            StandardMeshWriter.WriteMesh(a, MakeBox(0, 0, 0, 2, 2, 2, 2), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(b, MakeBox(1, 0, 0, 3, 2, 2, 2), WriteOptions.Defaults);
            string blockingFile = m.Path_("part_blocking_file.txt");
            File.WriteAllText(blockingFile, "not a directory");

            var (exit, r) = Run("partition", $"{a},{b}", "--output-dir", blockingFile);
            AssertError(exit, r, "write_error", 4);
        }
    }
}
