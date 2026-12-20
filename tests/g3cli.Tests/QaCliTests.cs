using System;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading;
using g3;
using gs;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class QaCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public QaCliTests(TestMeshes meshes) { m = meshes; }

        static void AssertMandatoryFields(JsonNode r)
        {
            Assert.NotNull(r["schema_version"]);
            Assert.NotNull(r["verdict"]);
            Assert.NotNull(r["passed"]);
            Assert.NotNull(r["pre_check"]);
            Assert.NotNull(r["repair_actions"]);
            Assert.NotNull(r["signed_deviation"]);
            Assert.NotNull(r["volume_delta"]);
            Assert.NotNull(r["failures"]);
            Assert.NotNull(r["failures"]["components"]);
            Assert.NotNull(r["failures"]["faces"]);
            Assert.NotNull(r["signed_deviation"]["available"]);
            Assert.NotNull(r["signed_deviation"]["sign_method"]);
            Assert.NotNull(r["signed_deviation"]["within_threshold"]);
            Assert.NotNull(r["volume_delta"]["available"]);
            Assert.NotNull(r["volume_delta"]["basis"]);
            Assert.NotNull(r["volume_delta"]["within_threshold"]);
        }

        static string WriteMesh(TestMeshes m, string name, DMesh3 mesh)
        {
            string path = m.Path_(name);
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(path, mesh, WriteOptions.Defaults).code);
            return path;
        }

        static DMesh3 ReadBack(string path)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader() { MeshBuilder = builder };
            Assert.Equal(IOCode.Ok, reader.Read(path, ReadOptions.Defaults).code);
            return builder.Meshes[0];
        }

        static DMesh3 MakeOpenBox(double scale = 1.0, Vector3d? offset = null, bool rotate90Z = false)
        {
            var mesh = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(scale, scale, scale))
            }.Generate().MakeDMesh();
            mesh.RemoveTriangle(0);
            if (rotate90Z) {
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(vid);
                    mesh.SetVertex(vid, new Vector3d(-p.y, p.x, p.z));
                }
            }
            if (offset.HasValue)
                MeshTransforms.Translate(mesh, offset.Value);
            return mesh;
        }

        static DMesh3 MakeInvertedBox()
        {
            var mesh = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            }.Generate().MakeDMesh();
            mesh.ReverseOrientation();
            return mesh;
        }

        static DMesh3 MakeOverlappingCubes()
        {
            var a = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            var b = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(1, 0, 0), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            new MeshEditor(a).AppendMesh(b);
            return a;
        }

        static DMesh3 MakeBoxWithDegenerateAndInconsistent()
        {
            var mesh = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            }.Generate().MakeDMesh();
            // Flip one triangle to create inconsistent orientation edges.
            Index3i t = mesh.GetTriangle(1);
            mesh.SetTriangle(1, new Index3i(t.a, t.c, t.b));
            // Append an isolated collinear (zero-area) triangle.
            int v0 = mesh.AppendVertex(new Vector3d(5, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(6, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(7, 0, 0));
            mesh.AppendTriangle(v0, v1, v2);
            return mesh;
        }

        static DMesh3 MakeBowtieMesh()
        {
            var mesh = new DMesh3();
            int c = mesh.AppendVertex(Vector3d.Zero);
            int a1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int b1 = mesh.AppendVertex(new Vector3d(-1, 0, 0));
            int b2 = mesh.AppendVertex(new Vector3d(0, -1, 0));
            mesh.AppendTriangle(c, a1, a2);
            mesh.AppendTriangle(c, b1, b2);
            return mesh;
        }

        static DMesh3 MakeFlatSheet()
        {
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(2, 2, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 2, 0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);
            return mesh;
        }

        [Fact]
        public void CleanCube_PassesAndWritesReportAndOutput()
        {
            string outMesh = m.Path_("qa_cube_out.g3mesh");
            string reportFile = m.Path_("qa_cube_report.json");
            var (exit, r) = Run("qa", m.Cube, "--output", outMesh, "--report", reportFile);

            Assert.Equal(0, exit);
            Assert.Equal(ResultCodes.Ok, S(r["code"]));
            AssertMandatoryFields(r);
            Assert.Equal("pass", S(r["verdict"]));
            Assert.True(B(r["passed"]));
            Assert.Equal("PassThrough", S(r["repair_actions"]["result_path"]));
            Assert.True(B(r["signed_deviation"]["available"]));
            Assert.Equal(0.0, D(r["signed_deviation"]["max_absolute_deviation"]));
            Assert.Equal(0.0, D(r["signed_deviation"]["max_absolute_ratio_of_diagonal"]));
            Assert.Equal("closed_signed_volume", S(r["volume_delta"]["basis"]));
            Assert.Equal(0.0, D(r["volume_delta"]["delta"]));
            Assert.Equal(1.0, D(r["volume_delta"]["volume_iou"]));
            Assert.Equal(0, I(r["failures"]["total_failing_components"]));
            Assert.Equal(0, I(r["failures"]["total_failing_faces"]));
            Assert.True(File.Exists(outMesh));
            Assert.True(File.Exists(reportFile));

            Assert.Equal("", MeshRobustRepair.NotCleanReason(ReadBack(outMesh)));
            JsonNode fromFile = JsonNode.Parse(File.ReadAllText(reportFile));
            AssertMandatoryFields(fromFile);
            Assert.Equal("pass", S(fromFile["verdict"]));
        }

        [Fact]
        public void OpenBox_RobustRepair_RepairsCleanlyAndLocalizesCapDeviation()
        {
            string path = WriteMesh(m, "qa_open_box.g3mesh", MakeOpenBox());
            string outMesh = m.Path_("qa_open_box_out.g3mesh");
            var (exit, r) = Run("qa", path, "--repair-mode", "robust", "--output", outMesh);

            Assert.Equal(0, exit);
            AssertMandatoryFields(r);
            Assert.False(B(r["pre_check"]["closed"]));
            Assert.True(B(r["post_check"]["clean"]));
            Assert.True(B(r["repair_actions"]["succeeded"]));
            Assert.True(B(r["signed_deviation"]["available"]));
            Assert.True(B(r["volume_delta"]["available"]));
            Assert.Equal("winding_iou_only", S(r["volume_delta"]["basis"]));
            Assert.InRange(D(r["volume_delta"]["volume_iou"]), 0.99, 1.0);
            // MakeOpenBox removes one half-face (right isosceles triangle of leg 1); the cap's incenter distance to the open boundary is (1 - sqrt(2)/2)/sqrt(3) ≈ 0.16910 * diag.
            double expectedRatio = (1.0 - Math.Sqrt(2.0) / 2.0) / Math.Sqrt(3.0);
            Assert.InRange(D(r["signed_deviation"]["max_absolute_ratio_of_diagonal"]), expectedRatio - 1e-3, expectedRatio + 1e-3);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.Contains("signed_deviation_exceeded", r["verdict_reasons"].AsArray().Select(S));
            // Per-triangle certified upper bounds localize the high-deviation cap face(s).
            Assert.True(I(r["failures"]["faces"]["high_deviation_face_count"]) > 0);
            Assert.NotEmpty(r["failures"]["faces"]["high_deviation_face_ids"].AsArray());
            Assert.True(I(r["failures"]["total_failing_faces"]) > 0);
            Assert.True(I(r["failures"]["total_failing_components"]) > 0);
            Assert.Contains("high deviation", r["failures"]["components"][0]["reasons"].AsArray().Select(S));
            // Persisted output is clean, closed, manifold, and finite.
            Assert.True(File.Exists(outMesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ReadBack(outMesh)));
        }

        [Fact]
        public void OpenBox_NoneMode_ReportsFailingFacesAndTruncation()
        {
            string path = WriteMesh(m, "qa_open_none.g3mesh", MakeOpenBox());
            var (exit, r) = Run("qa", path, "--repair-mode", "none", "--max-failures", "2");

            Assert.Equal(0, exit);
            Assert.Equal(ResultCodes.Ok, S(r["code"]));
            AssertMandatoryFields(r);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.False(B(r["passed"]));
            Assert.Equal("pre_check", S(r["failures"]["target"]));
            Assert.True(I(r["failures"]["total_failing_components"]) >= 1);
            int bCount = I(r["failures"]["faces"]["boundary_face_count"]);
            Assert.True(bCount >= 3);
            Assert.True(r["failures"]["faces"]["boundary_face_ids"].AsArray().Count <= 2);
            Assert.True(B(r["failures"]["faces"]["boundary_face_ids_truncated"]));
            Assert.Contains("not closed", r["failures"]["components"][0]["reasons"].AsArray().Select(S));
        }

        [Fact]
        public void RefusedRepair_FlatSheetWithoutAlphaWrap_ReportsRefusedWithoutOutput()
        {
            string path = WriteMesh(m, "qa_flat_sheet.g3mesh", MakeFlatSheet());
            string outMesh = m.Path_("qa_flat_sheet_out.g3mesh");
            var (exit, r) = Run("qa", path, "--repair-mode", "robust", "--alpha-wrap=false", "--output", outMesh);

            Assert.Equal(0, exit);
            Assert.Equal(ResultCodes.Ok, S(r["code"]));
            AssertMandatoryFields(r);
            Assert.Equal("refused", S(r["verdict"]));
            Assert.False(B(r["passed"]));
            Assert.False(B(r["repair_actions"]["succeeded"]));
            Assert.Null(r["post_check"]);
            Assert.Null(r["output"]);
            Assert.False(B(r["signed_deviation"]["available"]));
            Assert.False(B(r["volume_delta"]["available"]));
            Assert.Equal("pre_check", S(r["failures"]["target"]));
            Assert.True(I(r["failures"]["total_failing_faces"]) > 0);
            Assert.False(File.Exists(outMesh));
        }

        [Fact]
        public void OpenSheet_NoneMode_DoesNotFabricateVolumeIoU()
        {
            string path = WriteMesh(m, "qa_sheet_none.g3mesh", MakeFlatSheet());
            var (exit, r) = Run("qa", path, "--repair-mode", "none");

            Assert.Equal(0, exit);
            AssertMandatoryFields(r);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.False(B(r["volume_delta"]["available"]));
            Assert.Equal("unavailable", S(r["volume_delta"]["basis"]));
            Assert.Null(r["volume_delta"]["volume_iou"]);
            Assert.False(B(r["volume_delta"]["within_threshold"]));
        }

        [Fact]
        public void UnusedFarVertex_DoesNotSkewDiagonalOrFlagValidTriangles()
        {
            var cube = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            }.Generate().MakeDMesh();
            cube.AppendVertex(new Vector3d(1e6, 0, 0)); // unused vertex
            string path = WriteMesh(m, "qa_far_unused.g3mesh", cube);
            var (exit, r) = Run("qa", path, "--repair-mode", "none");

            Assert.Equal(0, exit);
            AssertMandatoryFields(r);
            Assert.InRange(D(r["pre_check"]["bounds"]["diagonal"]), 2.0 * Math.Sqrt(3.0) - 1e-6, 2.0 * Math.Sqrt(3.0) + 1e-6);
            Assert.Equal(0, I(r["pre_check"]["degenerate_triangles"]));
            Assert.Equal(0, I(r["failures"]["faces"]["degenerate_face_count"]));
            Assert.Equal(8, I(r["signed_deviation"]["area_weighted"]["count"]));
            Assert.Equal("pass", S(r["verdict"]));
        }

        [Fact]
        public void InvertedBox_NoneMode_ReportsInsideOutComponent()
        {
            string path = WriteMesh(m, "qa_inverted.g3mesh", MakeInvertedBox());
            var (exit, r) = Run("qa", path, "--repair-mode", "none");

            Assert.Equal(0, exit);
            AssertMandatoryFields(r);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.Equal(1, I(r["failures"]["faces"]["inverted_component_count"]));
            Assert.True(r["failures"]["faces"]["inverted_component_face_ids"].AsArray().Count > 0);
            Assert.Contains("inside-out component", r["failures"]["components"][0]["reasons"].AsArray().Select(S));
        }

        [Fact]
        public void DegenerateAndInconsistent_NoneMode_ReportsBoth()
        {
            string path = WriteMesh(m, "qa_degen_inc.g3mesh", MakeBoxWithDegenerateAndInconsistent());
            var (exit, r) = Run("qa", path, "--repair-mode", "none");

            Assert.Equal(0, exit);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.True(I(r["failures"]["faces"]["degenerate_face_count"]) >= 1);
            Assert.True(I(r["failures"]["faces"]["inconsistent_edge_count"]) >= 1);
            Assert.NotEmpty(r["failures"]["faces"]["degenerate_face_ids"].AsArray());
            Assert.NotEmpty(r["failures"]["faces"]["inconsistent_edge_face_ids"].AsArray());
        }

        [Fact]
        public void BowtieMesh_NoneMode_ReportsBowtieVertexAndFaces()
        {
            string path = WriteMesh(m, "qa_bowtie.g3mesh", MakeBowtieMesh());
            var (exit, r) = Run("qa", path, "--repair-mode", "none");

            Assert.Equal(0, exit);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.Equal(1, I(r["failures"]["faces"]["bowtie_vertex_count"]));
            Assert.Equal(2, I(r["failures"]["faces"]["bowtie_face_count"]));
        }

        [Fact]
        public void OverlappingCubes_DetectsSelfIntersectionsAndRepairsCleanly()
        {
            string path = WriteMesh(m, "qa_overlap.g3mesh", MakeOverlappingCubes());
            string outMesh = m.Path_("qa_overlap_out.g3mesh");

            var (eNone, rNone) = Run("qa", path, "--repair-mode", "none", "--max-failures", "2");
            Assert.Equal(0, eNone);
            Assert.Equal("fail", S(rNone["verdict"]));
            Assert.True(I(rNone["failures"]["faces"]["self_intersection_pair_count"]) > 2);
            Assert.Equal(2, rNone["failures"]["faces"]["self_intersection_pairs"].AsArray().Count);
            Assert.True(B(rNone["failures"]["faces"]["self_intersection_pairs_truncated"]));

            var (eRep, rRep) = Run("qa", path, "--repair-mode", "robust", "--output", outMesh);
            Assert.Equal(0, eRep);
            AssertMandatoryFields(rRep);
            Assert.True(B(rRep["post_check"]["clean"]));
            Assert.True(B(rRep["repair_actions"]["exact_resolve_used"]));
            Assert.Equal("pass", S(rRep["verdict"]));
            Assert.True(B(rRep["signed_deviation"]["available"]));
            Assert.True(B(rRep["volume_delta"]["available"]));
            Assert.Equal("winding_iou_only", S(rRep["volume_delta"]["basis"]));
            Assert.False(B(rRep["volume_delta"]["input_orientation_reliable"]));
            Assert.InRange(D(rRep["volume_delta"]["input_volume"]), 16.0 - 1e-6, 16.0 + 1e-6);
            Assert.InRange(D(rRep["volume_delta"]["output_volume"]), 12.0 - 1e-6, 12.0 + 1e-6);
            Assert.InRange(D(rRep["volume_delta"]["delta"]), -4.0 - 1e-6, -4.0 + 1e-6);
            Assert.InRange(D(rRep["volume_delta"]["volume_iou"]), 0.99, 1.0);
            Assert.True(File.Exists(outMesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ReadBack(outMesh)));
        }

        [Fact]
        public void ComponentsTruncation_RespectsMaxFailures()
        {
            var mesh = new DMesh3();
            var editor = new MeshEditor(mesh);
            for (int i = 0; i < 4; ++i)
                editor.AppendMesh(MakeOpenBox(1.0, new Vector3d(i * 5.0, 0, 0)));
            string path = WriteMesh(m, "qa_multi_open.g3mesh", mesh);
            var (exit, r) = Run("qa", path, "--repair-mode", "none", "--max-failures", "2");

            Assert.Equal(0, exit);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.Equal(4, I(r["failures"]["total_failing_components"]));
            Assert.Equal(2, r["failures"]["components"].AsArray().Count);
            Assert.True(B(r["failures"]["components_truncated"]));
        }

        [Fact]
        public void AutoMode_WorksAndReportsEffectiveTolerances()
        {
            string path = WriteMesh(m, "qa_auto_open.g3mesh", MakeOpenBox());
            var (exit, r) = Run("qa", path, "--repair-mode", "auto");

            Assert.Equal(0, exit);
            AssertMandatoryFields(r);
            Assert.Equal("auto", S(r["repair_actions"]["mode"]));
            Assert.NotNull(r["repair_actions"]["effective_repair_tolerance"]);
            Assert.NotNull(r["repair_actions"]["effective_min_edge_length"]);
        }

        [Fact]
        public void NoSelfIntersections_FailsClosed()
        {
            var (exit, r) = Run("qa", m.Cube, "--no-self-intersections");
            Assert.Equal(0, exit);
            Assert.Equal("fail", S(r["verdict"]));
            Assert.False(B(r["passed"]));
            Assert.False(B(r["post_check"]["clean"]));
            Assert.NotEmpty(r["warnings"].AsArray());
        }

        [Fact]
        public void InvalidArguments_AndWriteErrors_AreRejected()
        {
            Assert.Equal(2, Run("qa", m.Cube, "--repair-mode", "none", "--output", m.Path_("nope.stl")).exit);
            Assert.Equal(2, Run("qa", m.Cube, "--solidify-resolution", "4").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--min-volume-iou", "1.5").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--max-failures", "-1").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--max-deviation-ratio", "-0.1").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--max-deviation-ratio", "NaN").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--max-deviation-ratio", "Infinity").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--max-volume-delta-ratio", "-0.1").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--max-volume-delta-ratio", "NaN").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--certified-tolerance", "Infinity").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--volume-iou-samples", "10").exit);
            Assert.Equal(2, Run("qa", m.Cube, "--timeout-ms", "-1").exit);
            Assert.Equal(3, Run("qa", m.Path_("does_not_exist.stl")).exit);
            Assert.Equal(4, Run("qa", m.Cube, "--report", m.Path_("missing_dir/report.json")).exit);
            Assert.Equal(4, Run("qa", m.Cube, "--report", "bad\0report.json").exit);
        }

        [Fact]
        public void Cancellation_WritesNoOutputOrReport()
        {
            Command cmd = Commands.Find("qa");
            Assert.NotNull(cmd);
            string outMesh = m.Path_("qa_cancel_out.g3mesh");
            string reportFile = m.Path_("qa_cancel_report.json");
            using var cts = new CancellationTokenSource();
            cts.Cancel();

            var args = cmd.ParseJson(JsonNode.Parse($"{{\"input\":\"{m.Cube.Replace("\\", "\\\\")}\",\"output\":\"{outMesh.Replace("\\", "\\\\")}\",\"report\":\"{reportFile.Replace("\\", "\\\\")}\"}}").AsObject().ToJsonString() is string raw
                ? System.Text.Json.JsonDocument.Parse(raw).RootElement
                : default);
            args.Cancellation = cts.Token;

            JsonObject r = Commands.Run(cmd, args);
            Assert.Equal(ResultCodes.Cancelled, S(r["code"]));
            Assert.False(File.Exists(outMesh));
            Assert.False(File.Exists(reportFile));
        }

        [Fact]
        public void VolumeDelta_UnreliableClosedOutput_UsesWindingIoUOnly()
        {
            var cube = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            }.Generate().MakeDMesh();

            JsonObject unreliable = Commands.ComputeQaVolumeDelta(
                cube, cube, shortCircuitSolidIoU: false,
                inputVolume: 8.0, outputVolume: 8.0,
                inputClosed: true, outputClosed: true,
                inputOrientReliable: true, outputOrientReliable: false,
                volIoUSamples: 1000, maxVolDeltaRatio: 0.01,
                out bool available, out bool withinThreshold);

            Assert.True(available);
            Assert.True(withinThreshold);
            Assert.Equal("winding_iou_only", S(unreliable["basis"]));
            Assert.True(B(unreliable["input_orientation_reliable"]));
            Assert.False(B(unreliable["output_orientation_reliable"]));

            JsonObject reliable = Commands.ComputeQaVolumeDelta(
                cube, cube, shortCircuitSolidIoU: false,
                inputVolume: 8.0, outputVolume: 8.0,
                inputClosed: true, outputClosed: true,
                inputOrientReliable: true, outputOrientReliable: true,
                volIoUSamples: 1000, maxVolDeltaRatio: 0.01,
                out available, out withinThreshold);

            Assert.True(available);
            Assert.True(withinThreshold);
            Assert.Equal("closed_signed_volume", S(reliable["basis"]));
        }

        [Theory]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NegativeInfinity)]
        [InlineData(double.NaN)]
        public void ResolveQaDeviationBounds_NonFiniteCertifiedUpper_DoesNotFallBack(double upper)
        {
            Commands.ResolveQaDeviationBounds(
                certified: true, hausdorffUpper: upper, vertexMaxAbs: 0.0,
                inputDiag: Math.Sqrt(3.0), maxDevRatio: 0.02,
                out double maxDev, out double maxRatio, out bool available, out bool withinThreshold);

            Assert.False(available);
            Assert.False(withinThreshold);
            Assert.False(double.IsFinite(maxDev));
            Assert.False(double.IsFinite(maxRatio));

            // Uncertified mode still uses vertexMaxAbs directly.
            Commands.ResolveQaDeviationBounds(
                certified: false, hausdorffUpper: upper, vertexMaxAbs: 0.0,
                inputDiag: Math.Sqrt(3.0), maxDevRatio: 0.02,
                out maxDev, out maxRatio, out available, out withinThreshold);

            Assert.True(available);
            Assert.True(withinThreshold);
            Assert.Equal(0.0, maxDev);
            Assert.Equal(0.0, maxRatio);
        }

        [Fact]
        public void CreateQaAutoRepair_WiresCancellationToProgressCancel()
        {
            var cube = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            }.Generate().MakeDMesh();
            using var cts = new CancellationTokenSource();

            MeshAutoRepair autoRepair = Commands.CreateQaAutoRepair(cube, cts.Token);
            Assert.NotNull(autoRepair.Progress);
            Assert.False(autoRepair.Progress.Cancelled());

            cts.Cancel();
            Assert.True(autoRepair.Progress.Cancelled());
        }

        [Fact]
        public void MidComputationTimeout_WritesNoOutputOrReport()
        {
            var sphere = new Sphere3Generator_NormalizedCube() {
                Radius = 1.0,
                EdgeVertices = 24
            }.Generate().MakeDMesh();
            sphere.RemoveTriangle(0);
            string path = WriteMesh(m, "qa_timeout_sphere.g3mesh", sphere);
            string outMesh = m.Path_("qa_timeout_out.g3mesh");
            string reportFile = m.Path_("qa_timeout_report.json");

            var (exit, r) = Run("qa", path, "--repair-mode", "robust", "--timeout-ms", "15",
                "--output", outMesh, "--report", reportFile);

            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.Cancelled, S(r["code"]));
            Assert.False(File.Exists(outMesh));
            Assert.False(File.Exists(reportFile));
        }

        [Fact]
        public void McpTool_ReturnsStructuredQaReport_AndAnnotations()
        {
            var server = new McpServer(TextReader.Null, TextWriter.Null);
            JsonNode listResp = server.Handle(new JsonObject() { ["jsonrpc"] = "2.0", ["id"] = 0, ["method"] = "tools/list" }.ToJsonString());
            JsonNode qaTool = listResp["result"]["tools"].AsArray().First(t => S(t["name"]) == "qa");
            Assert.False(B(qaTool["annotations"]["readOnlyHint"]));
            Assert.True(B(qaTool["annotations"]["destructiveHint"]));
            Assert.Equal(new[] { "input" }, qaTool["inputSchema"]["required"].AsArray().Select(S).ToArray());

            JsonObject req = new JsonObject() {
                ["jsonrpc"] = "2.0", ["id"] = 1, ["method"] = "tools/call",
                ["params"] = new JsonObject() {
                    ["name"] = "qa",
                    ["arguments"] = new JsonObject() { ["input"] = m.Cube }
                }
            };
            JsonNode resp = server.Handle(req.ToJsonString());
            Assert.False(B(resp["result"]["isError"]));
            JsonNode sc = resp["result"]["structuredContent"];
            Assert.Equal("ok", S(sc["code"]));
            AssertMandatoryFields(sc);
            Assert.Equal("pass", S(sc["verdict"]));

            // Fail verdict over MCP still returns isError = false so the agent reads failures.
            string openPath = WriteMesh(m, "qa_mcp_open.g3mesh", MakeOpenBox());
            req["params"]["arguments"] = new JsonObject() { ["input"] = openPath, ["repair_mode"] = "none" };
            resp = server.Handle(req.ToJsonString());
            Assert.False(B(resp["result"]["isError"]));
            Assert.Equal("fail", S(resp["result"]["structuredContent"]["verdict"]));
            Assert.True(I(resp["result"]["structuredContent"]["failures"]["total_failing_faces"]) > 0);
        }

        [Fact]
        public void ScaleAndFrameInvariance_PowerOfTwoUtmAndRotation()
        {
            double[] ks = { -10, -3, 0, 3, 10 };
            string baseVerdict = null;
            string basePath = null;
            int? baseTris = null;
            double? baseDevRatio = null;
            double? baseIoU = null;

            foreach (double k in ks) {
                double s = Math.Pow(2.0, k);
                string path = WriteMesh(m, $"qa_scale_{k}.g3mesh", MakeOpenBox(s));
                var (exit, r) = Run("qa", path, "--repair-mode", "robust");
                Assert.Equal(0, exit);
                AssertMandatoryFields(r);

                string verdict = S(r["verdict"]);
                string rpath = S(r["repair_actions"]["result_path"]);
                int tris = I(r["post_check"]["triangles"]);
                double devRatio = D(r["signed_deviation"]["max_absolute_ratio_of_diagonal"]);
                double iou = D(r["volume_delta"]["volume_iou"]);

                if (baseVerdict == null) {
                    baseVerdict = verdict; basePath = rpath; baseTris = tris; baseDevRatio = devRatio; baseIoU = iou;
                } else {
                    Assert.Equal(baseVerdict, verdict);
                    Assert.Equal(basePath, rpath);
                    Assert.Equal(baseTris, tris);
                    Assert.Equal(baseDevRatio.Value, devRatio, 10);
                    Assert.Equal(baseIoU.Value, iou, 10);
                }
            }

            // UTM translation and 90-degree rotation invariance on the same open box.
            foreach (var (name, mesh) in new[] {
                ("utm", MakeOpenBox(1.0, new Vector3d(632000, 5712000, 0))),
                ("rot90", MakeOpenBox(1.0, null, rotate90Z: true))
            }) {
                string path = WriteMesh(m, $"qa_frame_{name}.g3mesh", mesh);
                var (exit, r) = Run("qa", path, "--repair-mode", "robust");
                Assert.Equal(0, exit);
                AssertMandatoryFields(r);
                Assert.Equal(baseVerdict, S(r["verdict"]));
                Assert.Equal(basePath, S(r["repair_actions"]["result_path"]));
                Assert.Equal(baseTris, I(r["post_check"]["triangles"]));
                Assert.InRange(D(r["signed_deviation"]["max_absolute_ratio_of_diagonal"]), baseDevRatio.Value - 1e-3, baseDevRatio.Value + 1e-3);
                Assert.InRange(D(r["volume_delta"]["volume_iou"]), baseIoU.Value - 1e-3, baseIoU.Value + 1e-3);
            }
        }

        [Fact]
        public void Determinism_RepeatedRunsMatch()
        {
            string path = WriteMesh(m, "qa_det.g3mesh", MakeOverlappingCubes());
            var (e1, r1) = Run("qa", path, "--repair-mode", "robust");
            var (e2, r2) = Run("qa", path, "--repair-mode", "robust");
            Assert.Equal(0, e1);
            Assert.Equal(0, e2);

            r1.AsObject().Remove("elapsed_ms");
            r2.AsObject().Remove("elapsed_ms");
            r1["repair_actions"].AsObject().Remove("phase_milliseconds");
            r2["repair_actions"].AsObject().Remove("phase_milliseconds");

            Assert.Equal(r1.ToJsonString(Cli.Compact), r2.ToJsonString(Cli.Compact));
        }
    }
}
