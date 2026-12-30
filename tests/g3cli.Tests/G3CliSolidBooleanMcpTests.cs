using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using g3;
using gs;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    /// <summary>
    /// Stage 5C end-to-end CLI and MCP JSON-RPC tests for solid_boolean, solid_boolean_diagnose,
    /// sheet_extend, sheet_extend_diagnose, MCP 2025-06-18 tool annotations, strict_agent policy,
    /// timeout_ms cancellation, and ParameterDelta <-> inputSchema parity.
    /// </summary>
    public class G3CliSolidBooleanMcpTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public G3CliSolidBooleanMcpTests(TestMeshes meshes) { m = meshes; }

        static JsonObject Request(int id, string method, JsonNode prms = null)
        {
            var o = new JsonObject() { ["jsonrpc"] = "2.0", ["id"] = id, ["method"] = method };
            if (prms != null) o["params"] = prms;
            return o;
        }

        static JsonObject Call(int id, string tool, JsonObject arguments) =>
            Request(id, "tools/call", new JsonObject() { ["name"] = tool, ["arguments"] = arguments });

        static JsonObject Handle(McpServer server, JsonObject request) =>
            server.Handle(request.ToJsonString())?.AsObject();

        static McpServer Server(int defaultTimeoutMs = 0, TimeProvider clock = null) =>
            new McpServer(TextReader.Null, TextWriter.Null, defaultTimeoutMs) { Clock = clock ?? TimeProvider.System };

        static void AssertOk(int exit, JsonObject r)
        {
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["status"]));
            Assert.Equal(ResultCodes.Ok, S(r["code"]));
        }

        string WriteObj(string name, DMesh3 mesh)
        {
            string path = m.Path_(name);
            var res = StandardMeshWriter.WriteMesh(path, mesh, WriteOptions.Defaults);
            Assert.Equal(IOCode.Ok, res.code);
            return path;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max, bool invert = false)
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(min, max)) }.Generate().MakeDMesh();
            if (invert) mesh.ReverseOrientation();
            return mesh;
        }

        static DMesh3 MakeFlatSheetZ(double z, double x0, double x1, double y0, double y1)
        {
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(x0, y0, z));
            int v1 = mesh.AppendVertex(new Vector3d(x1, y0, z));
            int v2 = mesh.AppendVertex(new Vector3d(x1, y1, z));
            int v3 = mesh.AppendVertex(new Vector3d(x0, y1, z));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);
            return mesh;
        }

        static void AssertValidClosedSolid(string path, double expectedVolume, double tol = 1e-4)
        {
            Assert.True(File.Exists(path), $"expected output file '{path}'");
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            Assert.True(mesh.TriangleCount > 0);
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, true));
            foreach (Vector3d p in mesh.Vertices())
                Assert.True(p.IsFinite);
            double vol = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
            Assert.InRange(vol, expectedVolume - tol, expectedVolume + tol);
        }

        [Fact]
        public void Mcp_ToolsList_Emits20250618Annotations_AndReadOnlyToolsHaveNoOutputParams()
        {
            var server = Server();
            JsonObject init = Handle(server, Request(1, "initialize", new JsonObject() { ["protocolVersion"] = "2025-06-18" }));
            Assert.Equal("2025-06-18", S(init["result"]["protocolVersion"]));
            Assert.Contains("solid_boolean_diagnose", S(init["result"]["instructions"]));
            Assert.Contains("strict_agent", S(init["result"]["instructions"]));

            JsonObject list = Handle(server, Request(2, "tools/list"));
            var tools = list["result"]["tools"].AsArray();

            var expectedReadOnly = new HashSet<string> {
                "measure", "query2d", "fidelity", "quality", "deviation", "thickness", "fit", "geodesic",
                "solid_boolean_diagnose", "sheet_extend_diagnose", "terrain_basins"
            };
            foreach (JsonNode tool in tools) {
                string name = S(tool["name"]);
                JsonObject ann = tool["annotations"].AsObject();
                bool ro = B(ann["readOnlyHint"]);
                Assert.Equal(expectedReadOnly.Contains(name), ro);
                Assert.Equal(!ro, B(ann["destructiveHint"]));
                Assert.True(B(ann["idempotentHint"]));
                Assert.False(B(ann["openWorldHint"]));

                if (ro) {
                    JsonObject props = tool["inputSchema"]["properties"].AsObject();
                    foreach (var kv in props)
                        Assert.False(kv.Key == "output" || kv.Key.EndsWith("_output", StringComparison.Ordinal),
                            $"readOnlyHint tool '{name}' must not accept output parameter '{kv.Key}'");
                }
            }
        }

        [Fact]
        public void Mcp_WorkflowA_ShortCuttingSheet_Refused_Diagnosed_Extended_AndCutCleanly()
        {
            string workpiece = WriteObj("wf_a_workpiece.obj", MakeBox(Vector3d.Zero, new Vector3d(10, 10, 10)));
            // Stops 0.1 short of x=0 and x=10 (~0.6% of diagonal < 5% MaxExtension)
            string shortSheet = WriteObj("wf_a_short_sheet.obj", MakeFlatSheetZ(5.0, 0.1, 9.9, -1.0, 11.0));
            string refusedOut = m.Path_("wf_a_refused.obj");
            string extendedSheet = m.Path_("wf_a_extended_sheet.obj");
            string finalOut = m.Path_("wf_a_final.obj");
            string retryOut = m.Path_("wf_a_retry.obj");

            var server = Server();

            // 1. Stated sheet refused (RimInsideWorkpiece) with structured remediation
            JsonObject r1 = Handle(server, Call(1, "solid_boolean", new JsonObject() {
                ["a"] = workpiece, ["b"] = shortSheet, ["output"] = refusedOut,
                ["op"] = "difference", ["input_roles"] = "solid,sheet", ["automatic_steps"] = "none"
            }));
            Assert.True(B(r1["result"]["isError"]));
            JsonObject sc1 = r1["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.OperationFailed, S(sc1["code"]));
            Assert.Equal("boolean_failed", S(sc1["pipeline_status"]));
            Assert.Equal("rim_inside_workpiece", S(sc1["sheet_reason"]));
            Assert.False(File.Exists(refusedOut));
            JsonArray rems1 = sc1["remediations"].AsArray();
            JsonNode extRem = rems1.FirstOrDefault(x => S(x["action_id"]) == "enable_sheet_extension");
            Assert.NotNull(extRem);
            Assert.Equal("stated_sheets", S(extRem["parameter_delta"]["sheet_extension"]));

            // 2. Read-only sheet_extend_diagnose reports runs, max_depth_relative, u_relative_to_workpiece
            JsonObject r2 = Handle(server, Call(2, "sheet_extend_diagnose", new JsonObject() {
                ["sheet"] = shortSheet, ["workpiece"] = workpiece
            }));
            Assert.False(B(r2["result"]["isError"]), r2.ToJsonString());
            JsonObject sc2 = r2["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.Ok, S(sc2["code"]));
            Assert.True(B(sc2["diagnosed"]));
            Assert.False(B(sc2["extended"]));
            Assert.True(D(sc2["max_depth_relative"]) > 0);
            Assert.True(D(sc2["u_relative_to_workpiece"]) >= 0);
            Assert.NotEmpty(sc2["runs"].AsArray());
            Assert.Contains("#1704", S(sc2["frame_limit_note"]));

            // 3. sheet_extend writes extended sheet
            JsonObject r3 = Handle(server, Call(3, "sheet_extend", new JsonObject() {
                ["sheet"] = shortSheet, ["workpiece"] = workpiece, ["output"] = extendedSheet
            }));
            Assert.False(B(r3["result"]["isError"]), r3.ToJsonString());
            JsonObject sc3 = r3["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.Ok, S(sc3["code"]));
            Assert.True(B(sc3["extended"]));
            Assert.True(File.Exists(extendedSheet));

            // 4. solid_boolean with extended sheet + Verification.Standard produces a verified clean Solid (volume 500)
            JsonObject r4 = Handle(server, Call(4, "solid_boolean", new JsonObject() {
                ["a"] = workpiece, ["b"] = extendedSheet, ["output"] = finalOut,
                ["op"] = "difference", ["input_roles"] = "solid,sheet", ["verification"] = "standard"
            }));
            Assert.False(B(r4["result"]["isError"]), r4.ToJsonString());
            JsonObject sc4 = r4["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.Ok, S(sc4["code"]));
            Assert.Equal("solid", S(sc4["result_kind"]));
            Assert.True(B(sc4["report"]["clean"]));
            Assert.InRange(D(sc4["report"]["exact_volume_min"]), 499.9, 500.1);
            Assert.InRange(D(sc4["report"]["exact_volume_max"]), 499.9, 500.1);
            AssertValidClosedSolid(finalOut, 500.0);

            // 5. Retrying directly on shortSheet using remediation parameter_delta (sheet_extension: "stated_sheets") also succeeds
            JsonObject r5 = Handle(server, Call(5, "solid_boolean", new JsonObject() {
                ["a"] = workpiece, ["b"] = shortSheet, ["output"] = retryOut,
                ["op"] = "difference", ["input_roles"] = "solid,sheet",
                ["sheet_extension"] = S(extRem["parameter_delta"]["sheet_extension"])
            }));
            Assert.False(B(r5["result"]["isError"]), r5.ToJsonString());
            Assert.Equal("solid", S(r5["result"]["structuredContent"]["result_kind"]));
            AssertValidClosedSolid(retryOut, 500.0);
        }

        // #1805: report.inputs_used_unsnapped lists the inputs that input_grid left as given (all of them where the snap of one folds triangles:
        // here a closed speck of 0.005 that the grid of 2^-6 collapses to a point), and is an empty array where the snap was used
        [Fact]
        public void Mcp_InputGrid_ReportsTheInputsUsedUnsnapped()
        {
            DMesh3 withSpeck = MakeBox(Vector3d.Zero, new Vector3d(10, 10, 10));
            var speck = new DMesh3();
            int a = speck.AppendVertex(new Vector3d(20, 0, 0)), b = speck.AppendVertex(new Vector3d(20.005, 0, 0));
            int c = speck.AppendVertex(new Vector3d(20, 0.005, 0)), d = speck.AppendVertex(new Vector3d(20, 0, 0.005));
            speck.AppendTriangle(a, c, b); speck.AppendTriangle(a, b, d); speck.AppendTriangle(a, d, c); speck.AppendTriangle(b, c, d);
            MeshEditor.Append(withSpeck, speck);
            string aPath = WriteObj("grid_speck_a.obj", withSpeck);
            string plainPath = WriteObj("grid_plain_a.obj", MakeBox(Vector3d.Zero, new Vector3d(10, 10, 10)));
            string bPath = WriteObj("grid_speck_b.obj", MakeBox(new Vector3d(5, 5, 5), new Vector3d(15, 15, 15)));
            var server = Server();

            JsonObject r1 = Handle(server, Call(1, "solid_boolean", new JsonObject() {
                ["a"] = aPath, ["b"] = bPath, ["output"] = m.Path_("grid_speck_out.obj"), ["op"] = "difference", ["input_grid"] = 0.015625
            }));
            Assert.False(B(r1["result"]["isError"]), r1.ToJsonString());
            JsonArray used = r1["result"]["structuredContent"]["report"]["inputs_used_unsnapped"].AsArray();
            Assert.Equal(new[] { 0, 1 }, used.Select(I).ToArray());
            Assert.Equal(0, I(r1["result"]["structuredContent"]["report"]["input_snapped_vertices"]));

            JsonObject r2 = Handle(server, Call(2, "solid_boolean", new JsonObject() {
                ["a"] = plainPath, ["b"] = bPath, ["output"] = m.Path_("grid_plain_out.obj"), ["op"] = "difference", ["input_grid"] = 0.015625
            }));
            Assert.False(B(r2["result"]["isError"]), r2.ToJsonString());
            Assert.Empty(r2["result"]["structuredContent"]["report"]["inputs_used_unsnapped"].AsArray());
        }

        [Fact]
        public void Report_SaysWhatTheRepairDidWithInnerShells()
        {
            var report = new SolidBooleanReport();
            report.RepairedInputs.Add(new SolidBooleanInputRepair { Index = 1, Method = "MeshRobustRepair", UnclearHollowSpaces = 3, UnclearShellsFilled = 2, WallsAcrossBodies = 4, WallsUnderAHole = 5, DoubtfulHollowSpaces = 6, HollowSpacesPutBack = true });
            JsonNode r = Assert.Single(Commands.SerializeSolidBooleanReport(report)["repaired_inputs"].AsArray());
            Assert.Equal(1, I(r["index"]));
            Assert.Equal(3, I(r["unclear_hollow_spaces"]));
            Assert.Equal(2, I(r["unclear_shells_filled"]));
            Assert.Equal(4, I(r["walls_across_bodies"]));
            Assert.Equal(5, I(r["walls_under_a_hole"]));
            Assert.Equal(6, I(r["hollow_spaces_doubtful"]));
            Assert.True(B(r["hollow_spaces_put_back"]));
        }

        [Fact]
        public void Report_SaysWhatTheRepairLost()
        {
            var report = new SolidBooleanReport();
            var hollow = new SolidBooleanInputRepair { Index = 0, Method = "MeshRobustRepair", RepairLosses = MeshRobustRepair.Losses.EnclosedSpace | MeshRobustRepair.Losses.DividedSpace | MeshRobustRepair.Losses.OpenSurface, DividedSpaceShare = 0.12, LostSurfaceShare = 0.04, LostOpenSurfaceShare = 0.03, WrapMissingVolumeShare = 0.66 };
            report.RepairedInputs.Add(hollow);
            report.RepairedInputs.Add(new SolidBooleanInputRepair { Index = 1, Method = "MeshAutoRepair" });
            JsonArray r = Commands.SerializeSolidBooleanReport(report)["repaired_inputs"].AsArray();
            Assert.Equal("open_surface,divided_space,enclosed_space", string.Join(",", r[0]["result_losses"].AsArray().Select(x => (string)x)));
            Assert.Equal(0.04, (double)r[0]["lost_surface_share"], 1e-12);
            Assert.Equal(0.03, (double)r[0]["lost_open_surface_share"], 1e-12);
            Assert.Equal(0.66, (double)r[0]["wrap_missing_volume_share"], 1e-12);
            Assert.Equal(0.12, (double)r[0]["divided_space_share"], 1e-12);
            Assert.Null(r[0]["thickened_surface_share"]);
            Assert.Empty(r[1]["result_losses"].AsArray());
            string text = Commands.LossWarning(Commands.LossesOf(hollow));
            Assert.Contains("66 %", text);
            Assert.Contains("12 %", text);
            Assert.Contains("open surface", text);
            Assert.Equal("", Commands.LossWarning(Commands.LossesOf(report.RepairedInputs[1])));
            Assert.Contains("a closed body", Commands.LossWarning(Commands.LossesOf(new SolidBooleanInputRepair { RepairLosses = MeshRobustRepair.Losses.Body })));
            var walls = new SolidBooleanInputRepair { RepairLosses = MeshRobustRepair.Losses.UnclearHollowSpace, WallsAcrossBodies = 21, WallsUnderAHole = 34 };
            text = Commands.LossWarning(Commands.LossesOf(walls));
            Assert.Contains("several bodies together is that of a hollow space or a body stored inside out, and the result has one of the two: 21", text);
            Assert.Contains("under a hole of the surface around it is that of a hollow space or a body stored inside out, and the result has one of the two: 34", text);
        }

        [Fact]
        public void Mcp_WorkflowB_OutwardCavityWall_BlockedByStrictAgent_ThenFixedByOrientByNesting()
        {
            // Outer box [0, 4]^3 + outward inner cavity [1, 3]^3 (winding number 2 inside cavity)
            DMesh3 cavityMesh = MakeBox(Vector3d.Zero, new Vector3d(4, 4, 4));
            MeshEditor.Append(cavityMesh, MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)));
            string cavityPath = WriteObj("wf_b_cavity.obj", cavityMesh);
            // Small lug sticking out of +x face: [3.5, 4.5] x [1.5, 2.5] x [1.5, 2.5] adds 0.5 volume outside [0,4]^3
            string lugPath = WriteObj("wf_b_lug.obj", MakeBox(new Vector3d(3.5, 1.5, 1.5), new Vector3d(4.5, 2.5, 2.5)));
            string blockedOut = m.Path_("wf_b_blocked.obj");
            string fixedOut = m.Path_("wf_b_fixed.obj");
            string cliDefaultOut = m.Path_("wf_b_cli_default.obj");

            var server = Server();

            // 1. Over MCP, policy defaults to strict_agent -> refuses winding=2 cavity BEFORE writing output
            JsonObject r1 = Handle(server, Call(1, "solid_boolean", new JsonObject() {
                ["a"] = cavityPath, ["b"] = lugPath, ["output"] = blockedOut, ["op"] = "union"
            }));
            Assert.True(B(r1["result"]["isError"]));
            JsonObject sc1 = r1["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.PolicyRefused, S(sc1["code"]));
            Assert.Equal("strict_agent", S(sc1["policy"]));
            Assert.False(File.Exists(blockedOut));
            Assert.Contains(0, sc1["report"]["inputs_with_winding_outside_zero_one"].AsArray().Select(I));
            JsonNode nestRem = sc1["remediations"].AsArray().FirstOrDefault(x => S(x["action_id"]) == "orient_by_nesting");
            Assert.NotNull(nestRem);
            Assert.Equal("by_nesting", S(nestRem["parameter_delta"]["orientation"]));

            // 2. Retry with remediation delta orientation="by_nesting" -> exact hollow solid volume = 64 - 8 + 0.5 = 56.5
            JsonObject r2 = Handle(server, Call(2, "solid_boolean", new JsonObject() {
                ["a"] = cavityPath, ["b"] = lugPath, ["output"] = fixedOut, ["op"] = "union",
                ["orientation"] = S(nestRem["parameter_delta"]["orientation"])
            }));
            Assert.False(B(r2["result"]["isError"]), r2.ToJsonString());
            JsonObject sc2 = r2["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.Ok, S(sc2["code"]));
            Assert.Equal("solid", S(sc2["result_kind"]));
            Assert.Empty(sc2["report"]["inputs_with_winding_outside_zero_one"].AsArray());
            AssertValidClosedSolid(fixedOut, 56.5);

            // 3. CLI default policy allows it (with remediation attached), while CLI --policy strict_agent refuses with exit 1
            var (cliExit, cliRes) = Run("solid_boolean", cavityPath, lugPath, cliDefaultOut, "--op", "union", "--compact");
            AssertOk(cliExit, cliRes);
            Assert.Equal("default", S(cliRes["policy"]));
            Assert.Contains(cliRes["remediations"].AsArray(), x => S(x["action_id"]) == "orient_by_nesting");

            string cliStrictOut = m.Path_("wf_b_cli_strict.obj");
            var (strictExit, strictRes) = Run("solid_boolean", cavityPath, lugPath, cliStrictOut, "--op", "union", "--policy", "strict_agent", "--compact");
            Assert.Equal(ResultCodes.ExitCode(ResultCodes.PolicyRefused), strictExit);
            Assert.Equal(ResultCodes.PolicyRefused, S(strictRes["code"]));
            Assert.False(File.Exists(cliStrictOut));
        }

        [Fact]
        public void Mcp_StrictAgent_BlocksEmptyAfterRounding_AllowsEmptyExact()
        {
            // Slab overlap of thickness 1e-12 -> exact non-empty, removed by SafeRounding -> EmptyAfterRounding
            string boxA = WriteObj("ear_a.obj", MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)));
            string boxB = WriteObj("ear_b.obj", MakeBox(new Vector3d(1.0 - 1e-12, 0, 0), new Vector3d(2.0, 1, 1)));
            string earOut = m.Path_("ear_out.obj");

            var server = Server();
            JsonObject r1 = Handle(server, Call(1, "solid_boolean", new JsonObject() {
                ["a"] = boxA, ["b"] = boxB, ["output"] = earOut, ["op"] = "intersection", ["automatic_steps"] = "none"
            }));
            Assert.True(B(r1["result"]["isError"]));
            JsonObject sc1 = r1["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.PolicyRefused, S(sc1["code"]));
            Assert.Equal("empty_after_rounding", S(sc1["result_kind"]));
            Assert.False(File.Exists(earOut));
            Assert.Contains(sc1["remediations"].AsArray(), x => S(x["action_id"]) == "inspect_empty_after_rounding");

            // Disjoint boxes -> EmptyExact is allowed by strict_agent
            string farB = WriteObj("ear_far.obj", MakeBox(new Vector3d(5, 5, 5), new Vector3d(6, 6, 6)));
            string exactEmptyOut = m.Path_("ear_exact_empty.obj");
            JsonObject r2 = Handle(server, Call(2, "solid_boolean", new JsonObject() {
                ["a"] = boxA, ["b"] = farB, ["output"] = exactEmptyOut, ["op"] = "intersection"
            }));
            Assert.False(B(r2["result"]["isError"]), r2.ToJsonString());
            JsonObject sc2 = r2["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.Ok, S(sc2["code"]));
            Assert.Equal("empty_exact", S(sc2["result_kind"]));
            Assert.True(B(sc2["empty_result"]));
        }

        [Fact]
        public void Mcp_TimeoutMs_CancelsCleanly_AndDoesNotWedgeSubsequentRequests()
        {
            // Intersecting spheres, on a clock under which every call takes 1 s (#2013): a 1 ms limit fires before the work's first
            // cancellation check, whatever the machine's speed (on the wall clock it could miss a call that finished first)
            var clock = new ElapsedClock(TimeSpan.FromSeconds(1));
            DMesh3 s1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 36, Radius = 1.0 }.Generate().MakeDMesh();
            DMesh3 s2 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 36, Radius = 1.0 }.Generate().MakeDMesh();
            foreach (int vid in s2.VertexIndices())
                s2.SetVertex(vid, s2.GetVertex(vid) + new Vector3d(0.4, 0.2, 0.1));
            string s1Path = WriteObj("to_s1.obj", s1);
            string s2Path = WriteObj("to_s2.obj", s2);
            string cancelOut = m.Path_("to_cancelled.obj");
            string okOut = m.Path_("to_followup_ok.obj");

            var server = Server(clock: clock);
            JsonObject r1 = Handle(server, Call(1, "solid_boolean", new JsonObject() {
                ["a"] = s1Path, ["b"] = s2Path, ["output"] = cancelOut, ["op"] = "union", ["timeout_ms"] = 1
            }));
            Assert.True(B(r1["result"]["isError"]));
            JsonObject sc1 = r1["result"]["structuredContent"].AsObject();
            Assert.Equal(ResultCodes.Cancelled, S(sc1["code"]));
            Assert.False(File.Exists(cancelOut));

            // Subsequent request on the SAME server instance succeeds cleanly (not wedged)
            JsonObject r2 = Handle(server, Call(2, "solid_boolean", new JsonObject() {
                ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = okOut, ["op"] = "union"
            }));
            Assert.False(B(r2["result"]["isError"]), r2.ToJsonString());
            Assert.Equal(ResultCodes.Ok, S(r2["result"]["structuredContent"]["code"]));
            AssertValidClosedSolid(okOut, 12.0);

            // Server-level defaultTimeoutMs also cancels cleanly, and explicit timeout_ms=0 cannot lift it (the server limit is a cap)
            var timedServer = Server(defaultTimeoutMs: 1, clock);
            JsonObject r3 = Handle(timedServer, Call(3, "solid_boolean", new JsonObject() {
                ["a"] = s1Path, ["b"] = s2Path, ["output"] = cancelOut, ["op"] = "union"
            }));
            Assert.Equal(ResultCodes.Cancelled, S(r3["result"]["structuredContent"]["code"]));

            string overrideOut = m.Path_("to_override.obj");
            JsonObject r4 = Handle(timedServer, Call(4, "solid_boolean", new JsonObject() {
                ["a"] = s1Path, ["b"] = s2Path, ["output"] = overrideOut, ["op"] = "union", ["timeout_ms"] = 0
            }));
            Assert.True(B(r4["result"]["isError"]), r4.ToJsonString());
            Assert.Equal(ResultCodes.Cancelled, S(r4["result"]["structuredContent"]["code"]));
            Assert.False(File.Exists(overrideOut));

            // Negative timeout_ms is invalid_arguments
            JsonObject r5 = Handle(server, Call(5, "solid_boolean_diagnose", new JsonObject() {
                ["a"] = m.Cube, ["b"] = m.Shifted, ["op"] = "union", ["timeout_ms"] = -5
            }));
            Assert.True(B(r5["result"]["isError"]));
            Assert.Equal(ResultCodes.InvalidArguments, S(r5["result"]["structuredContent"]["code"]));

            // CLI mcp --timeout-ms validation
            var (badExit, badRes) = Run("mcp", "--timeout-ms", "-1");
            Assert.Equal(ResultCodes.ExitCode(ResultCodes.InvalidArguments), badExit);
            Assert.Equal(ResultCodes.InvalidArguments, S(badRes["code"]));
        }

        [Fact]
        public void Diagnose_CliAndMcp_ClassifyOpenAndCleanInputs_AndAreDeterministic()
        {
            DMesh3 openBox = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
            double top = openBox.GetBounds().Max.z;
            foreach (int tid in openBox.TriangleIndices().ToList()) {
                Index3i tv = openBox.GetTriangle(tid);
                if (openBox.GetVertex(tv.a).z == top && openBox.GetVertex(tv.b).z == top && openBox.GetVertex(tv.c).z == top)
                    openBox.RemoveTriangle(tid);
            }
            string openPath = WriteObj("diag_open.obj", openBox);

            // CLI --diagnose-only needs no output file
            var (exit1, r1) = Run("solid_boolean", m.Cube, openPath, "--op", "union", "--diagnose-only", "--compact");
            AssertOk(exit1, r1);
            Assert.True(B(r1["diagnosed"]));
            Assert.False(B(r1["would_succeed"]));
            Assert.Equal("open_input", S(r1["pipeline_status"]));
            Assert.False(B(r1["input_diagnostics"][1]["closed"]));
            Assert.True(I(r1["input_diagnostics"][1]["boundary_edge_count"]) > 0);
            Assert.Contains(r1["remediations"].AsArray(), x => S(x["action_id"]) == "set_input_repair_auto");
            Assert.Contains(r1["remediations"].AsArray(), x => S(x["action_id"]) == "thicken_open_sheet");

            // MCP solid_boolean_diagnose matches and is deterministic across repeated calls
            var server = Server();
            JsonObject m1 = Handle(server, Call(1, "solid_boolean_diagnose", new JsonObject() {
                ["a"] = m.Cube, ["b"] = openPath, ["op"] = "union"
            }))["result"]["structuredContent"].AsObject();
            JsonObject m2 = Handle(server, Call(2, "solid_boolean_diagnose", new JsonObject() {
                ["a"] = m.Cube, ["b"] = openPath, ["op"] = "union"
            }))["result"]["structuredContent"].AsObject();
            Assert.Equal(m1["input_diagnostics"].ToJsonString(), m2["input_diagnostics"].ToJsonString());
            Assert.Equal(m1["remediations"].ToJsonString(), m2["remediations"].ToJsonString());

            // Clean inputs report would_succeed: true
            JsonObject clean = Handle(server, Call(3, "solid_boolean_diagnose", new JsonObject() {
                ["a"] = m.Cube, ["b"] = m.Shifted, ["op"] = "union"
            }))["result"]["structuredContent"].AsObject();
            Assert.True(B(clean["would_succeed"]));
            Assert.Equal("success", S(clean["pipeline_status"]));
        }

        [Fact]
        public void SolidBoolean_SolidWithBothSides_IsReadByOne_OrRefused()
        {
            DMesh3 both = MakeBox(new Vector3d(10, 0, 0), new Vector3d(12, 2, 2));
            new MeshEditor(both).AppendMesh(MakeBox(new Vector3d(10, 0, 0), new Vector3d(12, 2, 2), invert: true));
            string bothPath = WriteObj("both_sides.obj", both), a = WriteObj("both_a.obj", MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)));
            string outPath = m.Path_("both_out.obj");

            var (exit, r) = Run("solid_boolean", a, bothPath, outPath, "--op", "union", "--compact");
            AssertOk(exit, r);
            AssertValidClosedSolid(outPath, 16);
            Assert.False(B(r["report"]["repair_volume_not_confirmed"]));
            JsonNode d = Assert.Single(r["report"]["doubled_inputs"].AsArray());
            Assert.Equal((1, 1, 12), (I(d["index"]), I(d["parts"]), I(d["triangles"])));
            Assert.True(B(d["read_one_side"]));

            var (exit2, r2) = Run("solid_boolean", a, bothPath, m.Path_("both_given.obj"), "--op", "union", "--doubled-parts", "report", "--compact");
            AssertOk(exit2, r2);
            AssertValidClosedSolid(m.Path_("both_given.obj"), 8);

            var (exit3, r3) = Run("solid_boolean", a, bothPath, m.Path_("both_no.obj"), "--op", "union", "--doubled-parts", "refuse", "--compact");
            Assert.Equal(ResultCodes.ExitCode(ResultCodes.OperationFailed), exit3);
            Assert.Equal("doubled_input", S(r3["pipeline_status"]));
            Assert.Equal("read_one_side", S(Assert.Single(r3["remediations"].AsArray())["parameter_delta"]["doubled_parts"]));
        }

        [Fact]
        public void SheetExtend_DeepRimRefusal_Includes1704FrameLimitDisclosure()
        {
            string workpiece = WriteObj("se_deep_wp.obj", MakeBox(Vector3d.Zero, new Vector3d(10, 10, 10)));
            // Rim stops at x = 3 (depth = 3, > 5% of diagonal)
            string deepSheet = WriteObj("se_deep_sheet.obj", MakeFlatSheetZ(5.0, 3.0, 11.0, -1.0, 11.0));
            string outPath = m.Path_("se_deep_out.obj");

            var (exit, r) = Run("sheet_extend", deepSheet, workpiece, outPath, "--compact");
            Assert.Equal(ResultCodes.ExitCode(ResultCodes.OperationFailed), exit);
            Assert.Equal(ResultCodes.OperationFailed, S(r["code"]));
            Assert.Equal("depth_above_limit", S(r["extension_status"]));
            Assert.Contains("#1704", S(r["message"]));
            Assert.Contains("#1704", S(r["frame_limit_note"]));
            Assert.False(File.Exists(outPath));
        }

        [Fact]
        public void RemediationParameterDelta_MapsOneToOne_ToSolidBooleanInputSchema()
        {
            Command cmd = Commands.Find("solid_boolean");
            Assert.NotNull(cmd);
            JsonObject schemaProps = cmd.InputSchema()["properties"].AsObject();

            // Exercise every known C# ParameterDelta key emitted by SolidBooleanPipeline
            var sampleDeltas = new (string key, string val, int targetInput)[] {
                ("TargetTriangleCount", "0", -1),
                ("TargetFraction", "0", -1),
                ("MinEdgeLength", "0", -1),
                ("MaxQuadricError", "0", -1),
                ("MaxDeviation", "0.02", -1),
                ("MaxDeviationTwoSided", "false", -1),
                ("MinTriangleQuality", "0", -1),
                ("PairContactsMode", "Auto", -1),
                ("InputRoles", "Sheet", 1),
                ("InputRepair", "AutoRepair", 1),
                ("InputRepair", "AutoRepairThenRobust", 1),
                ("InputRepair", "ThickenOpenSheet", 1),
                ("Orientation", "ByNesting", 0),
                ("Orientation", "AreaMajority", 0),
                ("AllowInsideOutInputs", "true", 0),
                ("ThinInputs", "TreatAsEmpty", 0),
                ("ThinInputs", "Keep", 0),
                ("MinThickness", "0", 0),
                ("AutomaticSteps", "Grid", -1),
                ("AutomaticSteps", "GridAfterRoundingNotClean", -1),
                ("InputGrid", "0.0009765625", -1),
                ("ConfigureBoolean", "MaxPieces", -1),
                ("SheetExtension", "StatedSheets", 1),
                ("UncutSide", "Outside", 1),
                ("UncutSide", "Inside", 1),
                ("SeparateSelfContacts", "0.0001", -1),
            };

            foreach (var (key, val, target) in sampleDeltas) {
                var rem = new SolidBooleanRemediation {
                    ActionId = "test_" + key,
                    TargetInput = target,
                    ParameterDelta = new Dictionary<string, string> { { key, val } }
                };
                JsonObject mapped = Commands.MapRemediationParameterDelta(rem, inputCount: 2, currentMaxPieces: 0);
                Assert.Single(mapped);
                var kv = mapped.First();
                Assert.True(schemaProps.ContainsKey(kv.Key),
                    $"Mapped CLI/MCP parameter '{kv.Key}' (from C# '{key}') is missing from solid_boolean inputSchema");

                // Verify ParseJson accepts the mapped delta directly on solid_boolean
                var callArgs = new JsonObject() {
                    ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = m.Path_("parity.obj"), ["op"] = "union",
                    [kv.Key] = kv.Value.DeepClone()
                };
                using JsonDocument doc = JsonDocument.Parse(callArgs.ToJsonString());
                Args parsed = cmd.ParseJson(doc.RootElement);
                Assert.True(parsed.Has(kv.Key));
            }

            // switching pairing off also clears the boolean switch, which would turn it on again
            var off = Commands.MapRemediationParameterDelta(new SolidBooleanRemediation {
                ActionId = "test_pairing_off", TargetInput = -1,
                ParameterDelta = new Dictionary<string, string> { { "PairContactsMode", "Off" } } }, inputCount: 2, currentMaxPieces: 0);
            Assert.Equal("off", (string)off["pair_contacts_mode"]);
            Assert.False((bool)off["pair_contacts"]);

            // Overflow boundary for ConfigureBoolean=MaxPieces
            var mpRem = new SolidBooleanRemediation {
                ActionId = "increase_max_pieces",
                ParameterDelta = new Dictionary<string, string> { { "ConfigureBoolean", "MaxPieces" } }
            };
            JsonObject nearHalf = Commands.MapRemediationParameterDelta(mpRem, 2, int.MaxValue / 2 + 100);
            Assert.Equal(int.MaxValue, I(nearHalf["max_pieces"]));
            JsonObject atMax = Commands.MapRemediationParameterDelta(mpRem, 2, int.MaxValue);
            Assert.Equal(int.MaxValue, I(atMax["max_pieces"]));

            // Preserve prior InputRoles on 3-input call and handle multi-flag AutomaticSteps, unknown keys, and null values safely
            var roleRem = new SolidBooleanRemediation {
                ActionId = "set_input_role_sheet",
                TargetInput = 2,
                ParameterDelta = new Dictionary<string, string> { { "InputRoles", "Sheet" } }
            };
            var existingRoles = new[] { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
            JsonObject preserved = Commands.MapRemediationParameterDelta(roleRem, 3, 0, existingRoles);
            Assert.Equal("solid,sheet,sheet", S(preserved["input_roles"]));

            var edgeRem = new SolidBooleanRemediation {
                ActionId = "edge",
                TargetInput = int.MaxValue,
                ParameterDelta = new Dictionary<string, string> {
                    { "AutomaticSteps", "GridBeforeFallback, GridAfterRoundingNotClean" },
                    { "InputRoles", "Sheet" },
                    { "UnknownCustomOption", null },
                    { "MaxDeviation", "not_a_number" },
                }
            };
            JsonObject edgeMapped = Commands.MapRemediationParameterDelta(edgeRem, 2, 0);
            Assert.Equal("grid_before_fallback,grid_after_rounding_not_clean", S(edgeMapped["automatic_steps"]));
            Assert.Equal("sheet", S(edgeMapped["input_roles"]));
            Assert.False(edgeMapped.ContainsKey("unknown_custom_option"));      // only inputSchema keys are emitted
            Assert.Equal("not_a_number", S(edgeMapped["max_deviation"]));
        }

        [Fact]
        public void InvalidArguments_RejectedUpfront_AcrossSolidBooleanSheetExtendAndMcp()
        {
            var server = Server();
            string dummyOut = m.Path_("never_written.obj");

            void AssertInvalidMcp(string tool, JsonObject args)
            {
                JsonObject r = Handle(server, Call(1, tool, args));
                Assert.True(B(r["result"]["isError"]), $"expected error for {tool}: {r.ToJsonString()}");
                Assert.Equal(ResultCodes.InvalidArguments, S(r["result"]["structuredContent"]["code"]));
                Assert.False(File.Exists(dummyOut));
            }

            // Missing output when diagnose_only is false
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["op"] = "union" });
            AssertInvalidMcp("sheet_extend", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted });

            // solid_boolean & solid_boolean_diagnose bad scalar/flag values
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["min_thickness"] = -1.0 });
            AssertInvalidMcp("solid_boolean_diagnose", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["op"] = "union", ["input_grid"] = 0.3 });
            AssertInvalidMcp("solid_boolean_diagnose", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["op"] = "union", ["open_sheet_miter_limit"] = 0.5 });
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["target_fraction"] = 1.0 });
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["min_triangle_quality"] = 1.5 });
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["max_pieces"] = -1 });
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["input_roles"] = "," });
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["verification"] = "none,standard" });
            AssertInvalidMcp("solid_boolean", new JsonObject() { ["a"] = m.Cube, ["b"] = m.Shifted, ["output"] = dummyOut, ["op"] = "union", ["automatic_steps"] = "none,grid" });

            // sheet_extend & sheet_extend_diagnose DoS/range bounds
            AssertInvalidMcp("sheet_extend_diagnose", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["max_subdivision_depth"] = 100000 });
            AssertInvalidMcp("sheet_extend_diagnose", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["max_subdivision_depth"] = -1 });
            AssertInvalidMcp("sheet_extend_diagnose", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["diagnosis_samples"] = 2000000000 });
            AssertInvalidMcp("sheet_extend_diagnose", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["diagnosis_samples"] = 0 });
            AssertInvalidMcp("sheet_extend", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["output"] = dummyOut, ["max_extension"] = 0.0 });
            AssertInvalidMcp("sheet_extend", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["output"] = dummyOut, ["min_overshoot_units"] = -10.0 });
            AssertInvalidMcp("sheet_extend", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["output"] = dummyOut, ["delta_min"] = 1.0, ["angle_margin"] = 1.0 });
            AssertInvalidMcp("sheet_extend", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["output"] = dummyOut, ["max_u_over_smaller_part"] = -0.1 });
            AssertInvalidMcp("sheet_extend", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["output"] = dummyOut, ["max_u_over_smaller_part"] = 0.1, ["verify_with_sheet_role"] = false });
            AssertInvalidMcp("sheet_extend_diagnose", new JsonObject() { ["sheet"] = m.Cube, ["workpiece"] = m.Shifted, ["other_tools"] = ";", ["other_roles"] = "sheet" });

            // CLI g3cli mcp --timeout-ms edge cases
            Assert.Equal(ResultCodes.InvalidArguments, S(Run("mcp", "--timeout-ms").result["code"]));
            Assert.Equal(ResultCodes.InvalidArguments, S(Run("mcp", "--timeout-ms", "999999999999").result["code"]));
            Assert.Equal(ResultCodes.InvalidArguments, S(Run("mcp", "--timeout-ms=10", "--timeout-ms=20").result["code"]));
            Assert.Equal(ResultCodes.InvalidArguments, S(Run("mcp", "--unknown").result["code"]));

            // Valid --timeout-ms=10 with empty stdin exits cleanly with code 0
            using (var sw = new StringWriter()) {
                int exit = Cli.Run(new[] { "mcp", "--timeout-ms=10" }, sw, TextReader.Null);
                Assert.Equal(0, exit);
            }
        }

        [Fact]
        public void SolidBooleanDiagnose_Cancelled_ReturnsCancelledNotOk()
        {
            Command cmd = Commands.Find("solid_boolean_diagnose");
            using var doc = JsonDocument.Parse(new JsonObject() {
                ["a"] = m.Cube, ["b"] = m.Shifted, ["op"] = "union"
            }.ToJsonString());
            Args args = cmd.ParseJson(doc.RootElement);
            using var cts = new System.Threading.CancellationTokenSource();
            cts.Cancel();
            args.Cancellation = cts.Token;
            JsonObject res = Commands.Run(cmd, args);
            Assert.Equal("error", S(res["status"]));
            Assert.Equal(ResultCodes.Cancelled, S(res["code"]));
        }
    }
}
