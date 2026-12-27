// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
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
    /// Regression tests for CLI defects found in #3930 Wave C: convert attribute preservation
    /// (single and multi-mesh), case-insensitive boolean flags, icp positional output and .xyz input,
    /// point_cloud .xyz input and schema, help mcp, repair upfront option validation, tolerance_boolean
    /// empty/non-empty outputs and partial-write prevention, terrain_basins warnings and help text,
    /// geodesic path mode --method rejection (CLI + MCP), and partition output_dir write_error.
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

        static DMesh3 MakeAttributedBox(double x0, double y0, double z0, double x1, double y1, double z1, int groupBase)
        {
            DMesh3 box = MakeBox(x0, y0, z0, x1, y1, z1, 2);
            box.EnableVertexNormals(Vector3f.AxisZ);
            box.EnableVertexColors(new Vector3f(0.25f, 0.5f, 0.75f));
            box.EnableVertexUVs(Vector2f.Zero);
            box.EnableTriangleGroups(groupBase);
            Vector3d ctr = new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1));
            foreach (int vid in box.VertexIndices()) {
                Vector3d p = box.GetVertex(vid);
                Vector3f nrm = new Vector3f((float)(p.x - ctr.x), (float)(p.y - ctr.y), (float)(p.z - ctr.z)).Normalized;
                box.SetVertexNormal(vid, nrm);
                box.SetVertexUV(vid, new Vector2f((float)((p.x - x0) * 0.5), (float)((p.y - y0) * 0.5)));
                box.SetVertexColor(vid, new Vector3f(0.2f, 0.6f, 0.8f));
            }
            int idx = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, groupBase + (idx++ % 3));
            return box;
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
        public void Convert_PartWithoutAttributes_LeavesThemOutInsteadOfMakingThemUp()
        {
            using var dir = new TestMeshes();
            DMesh3 full = MakeAttributedBox(0, 0, 0, 1, 1, 1, 0);
            DMesh3 bare = MakeBox(3, 0, 0, 4, 1, 1);
            bare.DiscardVertexNormals();
            bare.DiscardVertexUVs();
            bare.DiscardVertexColors();
            string input = dir.Path_("two.glb"), output = dir.Path_("out.obj");
            var options = WriteOptions.Defaults;
            options.bPerVertexNormals = options.bPerVertexColors = options.bPerVertexUVs = true;
            var parts = new List<WriteMesh> { new WriteMesh(full), new WriteMesh(bare) };
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(input, parts, options).code);

            var (exit, r) = Run("convert", input, output);
            AssertOk(exit, r);
            string[] lines = File.ReadAllLines(output);
            Assert.DoesNotContain(lines, l => l.StartsWith("vn ") || l.StartsWith("vt "));
            Assert.All(lines.Where(l => l.StartsWith("v ")), l => Assert.Equal(4, l.Split(' ', StringSplitOptions.RemoveEmptyEntries).Length));
            Assert.Contains("only some parts of the file have vertex normals", r["warnings"].ToJsonString());
        }

        [Fact]
        public void Convert_CornersWithoutNormalOrUV_AreNamed()
        {
            using var dir = new TestMeshes();
            string input = dir.Path_("mixed.obj");
            File.WriteAllText(input, "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nvt 0 0\nf 1/1/1 2/1/1 3/1/1\nf 1 3 4\n");
            var (exit, r) = Run("convert", input, dir.Path_("out.obj"));
            AssertOk(exit, r);
            string warnings = r["warnings"].ToJsonString();
            Assert.Contains("some face corners name no normal", warnings);
            Assert.Contains("some face corners name no UV", warnings);
        }

        [Fact]
        public void Convert_CornersThatGetTheirVertexEntry_AreNotNamed()
        {
            using var dir = new TestMeshes();
            // as many normals as vertices, and fewer UVs but every unnamed corner's vertex is named by another face
            string input = dir.Path_("shared.obj");
            File.WriteAllText(input, "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 5 5 5\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\n" +
                "vt 0 0\nvt 1 0\nvt 1 1\nf 1/1 2/2 3/3\nf 1 3 2\n");
            var (exit, r) = Run("convert", input, dir.Path_("out.obj"));
            AssertOk(exit, r);
            Assert.DoesNotContain("face corners", r.ToJsonString());
        }

        [Fact]
        public void Convert_AsManyNormalsAsVertices_ServeTheCornersThatNameNone()
        {
            using var dir = new TestMeshes();
            // vertex 4 is named by no face corner, and still gets the fourth normal of the file
            string input = dir.Path_("byposition.obj"), output = dir.Path_("out.obj");
            File.WriteAllText(input, "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvn 1 0 0\nf 1//1 2//2 3//3\nf 1 3 4\n");
            var (exit, r) = Run("convert", input, output);
            AssertOk(exit, r);
            Assert.DoesNotContain("face corners", r.ToJsonString());
            Assert.Contains(File.ReadAllLines(output), l => l.StartsWith("vn 1"));
        }

        [Fact]
        public void Convert_LinePartAndBarePrimitive_WarnOnlyForWhatIsMadeUp()
        {
            using var dir = new TestMeshes();
            string positions = "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}";
            var data = new MemoryStream();
            var w = new BinaryWriter(data);
            foreach (float f in new float[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 })
                w.Write(f);
            string buffer = "\"buffers\":[{\"byteLength\":36,\"uri\":\"data:application/octet-stream;base64," + Convert.ToBase64String(data.ToArray()) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36}],\"accessors\":[" + positions + "],";
            string withNormals = "{\"attributes\":{\"POSITION\":0,\"NORMAL\":0}}";
            string bare = "{\"attributes\":{\"POSITION\":0}}", lines = "{\"attributes\":{\"POSITION\":0},\"mode\":1}";

            string twoMeshes = dir.Path_("lines.gltf"), twoPrimitives = dir.Path_("bare.gltf");
            File.WriteAllText(twoMeshes, "{\"asset\":{\"version\":\"2.0\"}," + buffer + "\"meshes\":[{\"primitives\":[" + withNormals + "]},{\"primitives\":[" + lines + "]}]}");
            File.WriteAllText(twoPrimitives, "{\"asset\":{\"version\":\"2.0\"}," + buffer + "\"meshes\":[{\"primitives\":[" + withNormals + "," + bare + "]}]}");

            var (e1, r1) = Run("convert", twoMeshes, dir.Path_("a.obj"));
            AssertOk(e1, r1);
            Assert.DoesNotContain("only some parts", r1.ToJsonString());
            Assert.Contains(File.ReadAllLines(dir.Path_("a.obj")), l => l.StartsWith("vn "));

            var (e2, r2) = Run("convert", twoPrimitives, dir.Path_("b.obj"));
            AssertOk(e2, r2);
            Assert.Contains("have no normals", r2["warnings"].ToJsonString());
        }

        [Theory]
        [InlineData("vn nan 0 0\nf 1//1 2//1 3//1\n", "vertex normals")]
        [InlineData("f 1 2 3\nv 0 0 1 nan 0 0\n", null)]
        public void Convert_NormalThatIsNotFinite_IsLeftOut(string tail, string named)
        {
            using var dir = new TestMeshes();
            string input = dir.Path_("nan.obj");
            string colors = named == null ? " nan 0 0" : "";
            File.WriteAllText(input, $"v 0 0 0{colors}\nv 1 0 0{colors}\nv 0 1 0{colors}\n" + (named == null ? "f 1 2 3\n" : tail));
            var (exit, r) = Run("convert", input, dir.Path_("out.ply"));
            AssertOk(exit, r);
            Assert.Contains($"some {named ?? "vertex colors"} are not finite", r["warnings"].ToJsonString());
        }

        [Theory]
        [InlineData("obj")]
        [InlineData("ply")]
        [InlineData("glb")]
        public void Convert_AttributeThatIsNotFinite_IsLeftOutAndTheGeometryWritten(string format)
        {
            using var dir = new TestMeshes();
            string input = dir.Path_("nan.obj");
            File.WriteAllText(input, "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt nan 0\nf 1/1 2/1 3/1\n");
            var (exit, r) = Run("convert", input, dir.Path_("out." + format));
            AssertOk(exit, r);
            Assert.Equal(1, (int)r["triangles"]);
            Assert.Contains("vertex UVs are not finite", r["warnings"].ToJsonString());
        }

        [Fact]
        public void Convert_PreservesAttributesOnSupportedFormats_AndWarnsWhenFormatOmitsThem()
        {
            DMesh3 box = MakeAttributedBox(0, 0, 0, 2, 2, 2, groupBase: 1);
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
            Assert.Contains(backObj.VertexIndices(), vid => backObj.GetVertexUV(vid).x > 0.5f && backObj.GetVertexUV(vid).y > 0.5f);
            Assert.Contains(backObj.VertexIndices(), vid => backObj.GetVertexColor(vid).y > 0.5f && backObj.GetVertexColor(vid).z > 0.7f);
            Assert.Contains(backObj.VertexIndices(), vid => backObj.GetVertexNormal(vid).Length > 0.9f && Math.Abs(backObj.GetVertexNormal(vid).x) > 0.2f);

            // OBJ -> PLY preserves normals, colors, UVs and warns that PLY omits triangle groups.
            string outPly = m.Path_("conv_attr_out.ply");
            var (exitPly, rPly) = Run("convert", inObj, outPly);
            AssertOk(exitPly, rPly);
            DMesh3 backPly = StandardMeshReader.ReadMesh(outPly);
            Assert.True(backPly.HasVertexNormals);
            Assert.True(backPly.HasVertexColors);
            Assert.True(backPly.HasVertexUVs);
            Assert.Contains(backPly.VertexIndices(), vid => backPly.GetVertexUV(vid).x > 0.5f);
            Assert.Contains(rPly["warnings"].AsArray(), w => S(w).Contains("triangle groups"));

            // OBJ -> STL warns that normals, colors, UVs, and groups are omitted.
            string outStl = m.Path_("conv_attr_out.stl");
            var (exitStl, rStl) = Run("convert", inObj, outStl);
            AssertOk(exitStl, rStl);
            Assert.Contains(rStl["warnings"].AsArray(), w =>
                S(w).Contains("vertex normals") && S(w).Contains("vertex colors")
                && S(w).Contains("vertex UVs") && S(w).Contains("triangle groups"));

            // Multi-mesh input (.g3mesh with two meshes) preserves all attributes across merge.
            DMesh3 box2 = MakeAttributedBox(4, 0, 0, 6, 2, 2, groupBase: 10);
            string multiIn = m.Path_("conv_multi_in.g3mesh");
            string multiOut = m.Path_("conv_multi_out.obj");
            StandardMeshWriter.WriteMeshes(multiIn, new List<DMesh3> { box, box2 }, WriteOptions.Defaults);
            var (exitMulti, rMulti) = Run("convert", multiIn, multiOut);
            AssertOk(exitMulti, rMulti);
            Assert.Empty(rMulti["warnings"].AsArray());
            DMesh3 backMulti = StandardMeshReader.ReadMesh(multiOut);
            Assert.Equal(box.TriangleCount + box2.TriangleCount, backMulti.TriangleCount);
            Assert.True(backMulti.HasVertexNormals && backMulti.HasVertexColors && backMulti.HasVertexUVs && backMulti.HasTriangleGroups);
            Assert.Contains(backMulti.VertexIndices(), vid => backMulti.GetVertexUV(vid).x > 0.5f);
            Assert.Contains(backMulti.VertexIndices(), vid => backMulti.GetVertexColor(vid).z > 0.7f);
            Assert.True(backMulti.TriangleIndices().Select(backMulti.GetTriangleGroup).Distinct().Count() >= 6);
        }

        [Fact]
        public void Icp_AcceptsPositionalOutputPath_AndReadsXyzPointCloudSource()
        {
            string src = m.Path_("icp_pos_src.obj");
            string dst = m.Path_("icp_pos_dst.obj");
            string aligned = m.Path_("icp_pos_out.obj");
            DMesh3 targetBox = MakeBox(0, 0, 0, 2, 2, 2, 3);
            DMesh3 shiftedBox = MakeBox(0.1, 0, 0, 2.1, 2, 2, 3);
            StandardMeshWriter.WriteMesh(src, shiftedBox, WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(dst, targetBox, WriteOptions.Defaults);

            var (exit, r) = Run("icp", src, dst, aligned, "--max-iterations", "40");
            AssertOk(exit, r);
            Assert.Equal(aligned, S(r["output"]));
            Assert.True(File.Exists(aligned));
            DMesh3 outMesh = StandardMeshReader.ReadMesh(aligned);
            Assert.Equal(shiftedBox.TriangleCount, outMesh.TriangleCount);
            Assert.True(Math.Abs(outMesh.GetBounds().Center.x - 1.0) < 0.05);

            // Also reads .xyz point cloud as source.
            string srcXyz = m.Path_("icp_src_cloud.xyz");
            using (var sw = new StreamWriter(srcXyz)) {
                foreach (int vid in shiftedBox.VertexIndices()) {
                    Vector3d p = shiftedBox.GetVertex(vid);
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", p.x, p.y, p.z));
                }
            }
            var (exitXyz, rXyz) = Run("icp", srcXyz, dst, "--max-iterations", "40");
            AssertOk(exitXyz, rXyz);
            Assert.True(D(rXyz["error"]) < 0.05);
        }

        [Fact]
        public void PointCloud_ReadsXyzInput_AndAdvertisesXyzInSchema()
        {
            var (eHelp, rHelp) = Run("help", "point_cloud");
            AssertOk(eHelp, rHelp);
            Assert.Contains("xyz", S(rHelp["arguments"]["input"]["description"]), StringComparison.OrdinalIgnoreCase);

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
            Assert.DoesNotContain("commands above", S(r1["description"]), StringComparison.OrdinalIgnoreCase);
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

            // Without positional output: "False" and "TRUE" must be parsed as flag values, never as filenames.
            var (e2, r2) = Run("contours", terrain, "--interval", "1.0", "--return-geojson", "False");
            AssertOk(e2, r2);
            Assert.Null(r2["result_geojson"]);
            Assert.Null(r2["output"]);

            var (e3, r3) = Run("contours", terrain, "--interval", "1.0", "--return-geojson", "TRUE");
            AssertOk(e3, r3);
            Assert.NotNull(r3["result_geojson"]);
            Assert.Null(r3["output"]);

            var (e4, r4) = Run("contours", terrain, "--interval", "1.0", "--return-geojson=False");
            AssertOk(e4, r4);
            Assert.Null(r4["result_geojson"]);
        }

        [Fact]
        public void Repair_ValidatesOptionsUpfront_AndRejectsInvalidRobustOptionsInAutoMode()
        {
            // Argument errors must be caught before reading input (even on a missing file).
            string missing = m.Path_("rep_does_not_exist.obj");
            string out1 = m.Path_("rep_bad_iou1.obj");
            var (e1, r1) = Run("repair", missing, out1, "--min-volume-iou", "2.5");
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

            // MCP path exercises ParseJson provided-key tracking for repair auto-mode warnings.
            string outMcp = m.Path_("rep_auto_mcp.obj");
            var server = new McpServer(new StringReader(""), new StringWriter());
            JsonNode call = server.Handle(new JsonObject {
                ["jsonrpc"] = "2.0",
                ["id"] = 1,
                ["method"] = "tools/call",
                ["params"] = new JsonObject {
                    ["name"] = "repair",
                    ["arguments"] = new JsonObject {
                        ["input"] = m.Cube,
                        ["output"] = outMcp,
                        ["method"] = "auto",
                        ["solidify_resolution"] = 64,
                    }
                }
            }.ToJsonString());
            Assert.False(B(call["result"]["isError"]));
            Assert.Contains(call["result"]["structuredContent"]["warnings"].AsArray(),
                w => S(w).Contains("solidify_resolution"));
        }

        [Fact]
        public void ToleranceBoolean_WritesEmptyAndNonEmptyFiles_AndPreventsPartialWriteOnBadDir()
        {
            string a = m.Path_("tb_disj_a.obj");
            string b = m.Path_("tb_disj_b.obj");
            StandardMeshWriter.WriteMesh(a, MakeBox(0, 0, 0, 2, 2, 2, 2), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(b, MakeBox(10, 10, 10, 12, 12, 12, 2), WriteOptions.Defaults);

            // Bad second output directory must fail upfront without writing the first output file.
            string validCert = m.Path_("tb_no_partial_cert.obj");
            string badPoss = Path.Combine(m.Path_("no_such_tb_dir"), "possible.obj");
            var (ePartial, rPartial) = Run("tolerance_boolean", a, b, "--op", "intersection", "--tolerance", "0.05",
                "--certain-output", validCert, "--possible-output", badPoss);
            AssertError(ePartial, rPartial, "write_error", 4);
            Assert.False(File.Exists(validCert));

            // Disjoint intersection writes empty files and reports certain_empty / possible_empty == true.
            string goodCert = m.Path_("tb_empty_cert.obj");
            string goodPoss = m.Path_("tb_empty_poss.obj");
            var (eEmpty, rEmpty) = Run("tolerance_boolean", a, b, "--op", "intersection", "--tolerance", "0.05",
                "--certain-output", goodCert, "--possible-output", goodPoss);
            AssertOk(eEmpty, rEmpty);
            Assert.True(File.Exists(goodCert));
            Assert.True(File.Exists(goodPoss));
            Assert.True(B(rEmpty["certain_empty"]));
            Assert.True(B(rEmpty["possible_empty"]));

            // Overlapping difference writes non-empty files and reports certain_empty / possible_empty == false.
            string bigA = m.Path_("tb_ov_a.obj");
            string bigB = m.Path_("tb_ov_b.obj");
            StandardMeshWriter.WriteMesh(bigA, MakeBox(0, 0, 0, 8, 8, 6, 2), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(bigB, MakeBox(2, 2, -1, 6, 6, 7, 2), WriteOptions.Defaults);
            string ovCert = m.Path_("tb_ov_cert.obj");
            string ovPoss = m.Path_("tb_ov_poss.obj");
            var (eOv, rOv) = Run("tolerance_boolean", bigA, bigB, "--op", "difference", "--tolerance", "0.1",
                "--certain-output", ovCert, "--possible-output", ovPoss);
            AssertOk(eOv, rOv);
            Assert.False(B(rOv["certain_empty"]));
            Assert.False(B(rOv["possible_empty"]));
            Assert.True(StandardMeshReader.ReadMesh(ovCert).TriangleCount > 0);
            Assert.True(StandardMeshReader.ReadMesh(ovPoss).TriangleCount > 0);
        }

        [Fact]
        public void TerrainBasins_EmitsReaderWarnings_AndHelpDocumentsMaxBasins()
        {
            string noisy = m.Path_("tb_noisy_terrain.obj");
            StandardMeshWriter.WriteMesh(noisy, MakeTerrain(4, depression: true), WriteOptions.Defaults);
            File.AppendAllText(noisy, "V 1 2 3\n");

            var (e1, r1) = Run("terrain_basins", noisy);
            AssertOk(e1, r1);
            Assert.True(I(r1["closed_basin_count"]) >= 1);
            Assert.NotNull(r1["warnings"]);
            Assert.NotEmpty(r1["warnings"].AsArray());

            var (eHelp, rHelp) = Run("help", "terrain_basins");
            AssertOk(eHelp, rHelp);
            Assert.DoesNotContain("max_nodes", S(rHelp["description"]));
            Assert.Contains("max_basins", S(rHelp["description"]));
        }

        [Fact]
        public void Geodesic_PathModeRejectsExplicitMethodOption_InCliAndMcp()
        {
            var (e1, r1) = Run("geodesic", m.Cube, "--from", "0", "--to", "5", "--method", "polyhedral");
            AssertError(e1, r1, "invalid_arguments", 2);
            Assert.Contains("method", S(r1["message"]));

            var (e2, r2) = Run("geodesic", m.Cube, "--from", "0", "--to", "5", "--method", "heat");
            AssertError(e2, r2, "invalid_arguments", 2);
            Assert.Contains("method", S(r2["message"]));

            // Default path mode without --method still succeeds and computes a positive path length.
            var (e3, r3) = Run("geodesic", m.Cube, "--from", "0", "--to", "5");
            AssertOk(e3, r3);
            Assert.True(D(r3["length"]) > 0);

            // MCP path exercises ParseJson provided-key tracking.
            var server = new McpServer(new StringReader(""), new StringWriter());
            JsonNode call = server.Handle(new JsonObject {
                ["jsonrpc"] = "2.0",
                ["id"] = 2,
                ["method"] = "tools/call",
                ["params"] = new JsonObject {
                    ["name"] = "geodesic",
                    ["arguments"] = new JsonObject {
                        ["input"] = m.Cube,
                        ["from"] = 0,
                        ["to"] = 5,
                        ["method"] = "polyhedral",
                    }
                }
            }.ToJsonString());
            Assert.True(B(call["result"]["isError"]));
            Assert.Equal("invalid_arguments", S(call["result"]["structuredContent"]["code"]));
        }

        [Fact]
        public void Partition_InvalidOutputDir_ReturnsWriteErrorOrInvalidArguments()
        {
            string a = m.Path_("part_a.obj");
            string b = m.Path_("part_b.obj");
            StandardMeshWriter.WriteMesh(a, MakeBox(0, 0, 0, 2, 2, 2, 2), WriteOptions.Defaults);
            StandardMeshWriter.WriteMesh(b, MakeBox(1, 0, 0, 3, 2, 2, 2), WriteOptions.Defaults);
            string blockingFile = m.Path_("part_blocking_file.txt");
            File.WriteAllText(blockingFile, "not a directory");

            // Existing file directly as --output-dir -> upfront write_error.
            var (e1, r1) = Run("partition", $"{a},{b}", "--output-dir", blockingFile);
            AssertError(e1, r1, "write_error", 4);

            // Nested path under an existing file -> caught in Directory.CreateDirectory as write_error.
            var (e2, r2) = Run("partition", $"{a},{b}", "--output-dir", Path.Combine(blockingFile, "sub"));
            AssertError(e2, r2, "write_error", 4);

            // Empty --output-dir -> upfront invalid_arguments.
            var (e3, r3) = Run("partition", $"{a},{b}", "--output-dir", "");
            AssertError(e3, r3, "invalid_arguments", 2);
        }
    }
}
