using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json.Nodes;
using System.Threading;
using g3;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class SweepCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public SweepCliTests(TestMeshes meshes) { m = meshes; }

        static void AssertError(int exit, JsonObject r, string code)
        {
            Assert.Equal("error", S(r["status"]));
            Assert.Equal(code, S(r["code"]));
            Assert.Equal(ResultCodes.ExitCode(code), exit);
        }

        string MakeBoxFile(string name, double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            var mesh = new TrivialBox3Generator() {
                Box = new Box3d(
                    new Vector3d(0.5 * (minX + maxX), 0.5 * (minY + maxY), 0.5 * (minZ + maxZ)),
                    new Vector3d(0.5 * (maxX - minX), 0.5 * (maxY - minY), 0.5 * (maxZ - minZ)))
            }.Generate().MakeDMesh();
            string path = m.Path_(name);
            StandardMeshWriter.WriteMesh(path, mesh, WriteOptions.Defaults);
            return path;
        }

        [Fact]
        public void SingleTranslation_CleanExactVolume()
        {
            // Unit box [0,1]^3 swept by (3,0,0) => [0,4]x[0,1]x[0,1], volume 4.0
            string tool = MakeBoxFile("sw_tool.obj", 0, 0, 0, 1, 1, 1);
            string output = m.Path_("sw_single.obj");
            var (exit, r) = Run("sweep", tool, output, "--dx", "3", "--dy", "0", "--dz", "0", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("sweep", S(r["mode"]));
            Assert.Equal("success", S(r["sweep_status"]));
            Assert.Equal(2, I(r["waypoints"]));
            Assert.Equal(1, I(r["segments"]));
            Assert.True(B(r["rounding_clean"]));
            Assert.False(B(r["used_batched_tree"]));
            Assert.True(B(r["mesh"]["clean"]));
            Assert.Equal(4.0, D(r["mesh"]["volume"]), 9);
            Assert.True(File.Exists(output));
            Assert.Equal(I(r["mesh"]["triangles"]), StandardMeshReader.ReadMesh(output).TriangleCount);
        }

        [Fact]
        public void InlineAndFilePolylinePath_MatchExactVolume()
        {
            string tool = MakeBoxFile("sw_ltool.obj", 0, 0, 0, 1, 1, 1);
            // Self-overlapping path => volume 7.5 (matches SweptVolumeExample)
            string pathJson = "[[0,0,0],[3,0,0],[3,0.5,0],[0,0.5,0],[0,2,0]]";
            string outInline = m.Path_("sw_inline.obj");
            var (e1, r1) = Run("sweep", tool, outInline, "--path", pathJson, "--compact");
            Assert.Equal(0, e1);
            Assert.Equal("sweep", S(r1["mode"]));
            Assert.Equal(5, I(r1["waypoints"]));
            Assert.Equal(4, I(r1["segments"]));
            Assert.True(I(r1["cancelled_triangle_pairs"]) > 0);
            Assert.True(B(r1["mesh"]["clean"]));
            Assert.Equal(7.5, D(r1["mesh"]["volume"]), 9);

            string pathFile = m.Path_("sw_path.json");
            File.WriteAllText(pathFile, pathJson);
            string outFile = m.Path_("sw_file.obj");
            var (e2, r2) = Run("sweep", tool, outFile, "--path", "@" + pathFile, "--batch-segments", "2", "--compact");
            Assert.Equal(0, e2);
            Assert.True(B(r2["used_batched_tree"]));
            Assert.True(B(r2["mesh"]["clean"]));
            Assert.Equal(7.5, D(r2["mesh"]["volume"]), 9);
        }

        [Fact]
        public void SubtractMode_CutsStockInSingleBoolean()
        {
            string tool = MakeBoxFile("sw_sub_tool.obj", 0, 0, 0, 1, 1, 1);
            string stock = MakeBoxFile("sw_sub_stock.obj", -1, -1, -0.5, 5, 4, 1.5); // volume 60.0
            string pathJson = "[[0,0,0],[3,0,0],[3,0.5,0],[0,0.5,0],[0,2,0]]";     // swept 7.5
            string outCut = m.Path_("sw_sub_out.obj");

            var (exit, r) = Run("sweep", tool, outCut, "--path", pathJson, "--subtract", stock, "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("subtract", S(r["mode"]));
            Assert.Equal("success", S(r["sweep_status"]));
            Assert.Equal(stock, S(r["subtract"]));
            Assert.Null(r["cancelled_triangle_pairs"]);
            Assert.NotNull(r["boolean"]);
            Assert.True(B(r["rounding_clean"]));
            Assert.True(B(r["mesh"]["clean"]));
            Assert.Equal(52.5, D(r["mesh"]["volume"]), 9);
        }

        [Fact]
        public void TrackSegments_PreservesGroupsOnOutputMesh()
        {
            string tool = MakeBoxFile("sw_grp_tool.obj", 0, 0, 0, 1, 1, 1);
            string output = m.Path_("sw_grp.obj");
            var (exit, r) = Run("sweep", tool, output, "--path", "[[0,0,0],[2,0,0],[2,2,0]]", "--track-segments", "--compact");
            Assert.Equal(0, exit);
            Assert.True(B(r["mesh"]["clean"]));
            Assert.Equal(5.0, D(r["mesh"]["volume"]), 9);

            DMesh3 loaded = StandardMeshReader.ReadMesh(output);
            Assert.True(loaded.HasTriangleGroups);
            var groups = loaded.TriangleIndices().Select(t => loaded.GetTriangleGroup(t)).Distinct().OrderBy(g => g).ToArray();
            Assert.True(groups.Length >= 2, "expected multiple segment groups on output mesh");
        }

        [Fact]
        public void McpToolCall_And_PreCancelledToken()
        {
            string tool = MakeBoxFile("sw_mcp_tool.obj", 0, 0, 0, 1, 1, 1);
            string output = m.Path_("sw_mcp_out.obj");
            var reqs = new StringBuilder();
            reqs.AppendLine("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-06-18\"}}");
            reqs.AppendLine(new JsonObject {
                ["jsonrpc"] = "2.0", ["id"] = 2, ["method"] = "tools/call",
                ["params"] = new JsonObject {
                    ["name"] = "sweep",
                    ["arguments"] = new JsonObject {
                        ["input"] = tool,
                        ["output"] = output,
                        ["path"] = "[[0,0,0],[2,0,0]]"
                    }
                }
            }.ToJsonString());

            var outWriter = new StringWriter();
            new McpServer(new StringReader(reqs.ToString()), outWriter).Run();
            var lines = outWriter.ToString().Split('\n', StringSplitOptions.RemoveEmptyEntries);
            Assert.Equal(2, lines.Length);
            JsonObject resp = JsonNode.Parse(lines[1]).AsObject();
            Assert.False(B(resp["result"]["isError"]));
            Assert.Equal("ok", S(resp["result"]["structuredContent"]["code"]));
            Assert.Equal(3.0, D(resp["result"]["structuredContent"]["mesh"]["volume"]), 9);

            // Deterministic cooperative cancellation via pre-cancelled Args.Cancellation
            string cancelOut = m.Path_("sw_cancelled.obj");
            Command cmd = Commands.Find("sweep");
            var jsonArgs = JsonNode.Parse(new JsonObject {
                ["input"] = tool,
                ["output"] = cancelOut,
                ["dx"] = 2.0
            }.ToJsonString());
            Args args = cmd.ParseJson(System.Text.Json.JsonDocument.Parse(jsonArgs.ToJsonString()).RootElement);
            using var cts = new CancellationTokenSource();
            cts.Cancel();
            args.Cancellation = cts.Token;
            JsonObject cancelRes = Commands.Run(cmd, args);
            Assert.Equal("error", S(cancelRes["status"]));
            Assert.Equal(ResultCodes.Cancelled, S(cancelRes["code"]));
            Assert.False(File.Exists(cancelOut));
        }

        [Fact]
        public void InvalidArguments_And_OpenTool_WriteNothing()
        {
            string tool = MakeBoxFile("sw_err_tool.obj", 0, 0, 0, 1, 1, 1);
            string never = m.Path_("sw_never.obj");

            // Missing path and dx/dy/dz
            var (eMiss, rMiss) = Run("sweep", tool, never);
            AssertError(eMiss, rMiss, ResultCodes.InvalidArguments);
            // Both path and dx
            var (eBoth, rBoth) = Run("sweep", tool, never, "--path", "[[0,0,0],[1,0,0]]", "--dx", "1");
            AssertError(eBoth, rBoth, ResultCodes.InvalidArguments);
            // @path == output
            string pathFile = m.Path_("sw_same_path.obj");
            File.WriteAllText(pathFile, "[[0,0,0],[1,0,0]]");
            var (eSameP, rSameP) = Run("sweep", tool, pathFile, "--path", "@" + pathFile);
            AssertError(eSameP, rSameP, ResultCodes.InvalidArguments);
            // subtract == output
            string stock = MakeBoxFile("sw_same_stock.obj", 0, 0, 0, 2, 2, 2);
            var (eSameS, rSameS) = Run("sweep", tool, stock, "--dx", "1", "--subtract", stock);
            AssertError(eSameS, rSameS, ResultCodes.InvalidArguments);
            // track_segments + subtract
            var (eTrkSub, rTrkSub) = Run("sweep", tool, never, "--dx", "1", "--subtract", stock, "--track-segments");
            AssertError(eTrkSub, rTrkSub, ResultCodes.InvalidArguments);
            // Out-of-range integer options
            var (eBatch, rBatch) = Run("sweep", tool, never, "--dx", "1", "--batch-segments", "-1");
            AssertError(eBatch, rBatch, ResultCodes.InvalidArguments);
            var (ePieces, rPieces) = Run("sweep", tool, never, "--dx", "1", "--max-pieces", "-1");
            AssertError(ePieces, rPieces, ResultCodes.InvalidArguments);
            var (eRetry, rRetry) = Run("sweep", tool, never, "--dx", "1", "--repair-retry-orders", "4");
            AssertError(eRetry, rRetry, ResultCodes.InvalidArguments);
            var (eTimeout, rTimeout) = Run("sweep", tool, never, "--dx", "1", "--timeout-ms", "-1");
            AssertError(eTimeout, rTimeout, ResultCodes.InvalidArguments);
            // Malformed JSON path
            var (eJson, rJson) = Run("sweep", tool, never, "--path", "[[0,0]]");
            AssertError(eJson, rJson, ResultCodes.InvalidArguments);
            var (eJson2, rJson2) = Run("sweep", tool, never, "--path", "{not-an-array}");
            AssertError(eJson2, rJson2, ResultCodes.InvalidArguments);
            // Open tool mesh => operation_failed + not_closed + nothing written
            var openMesh = new TrivialBox3Generator() { Box = Box3d.UnitPositive }.Generate().MakeDMesh();
            openMesh.RemoveTriangle(0);
            string openFile = m.Path_("sw_open.obj");
            StandardMeshWriter.WriteMesh(openFile, openMesh, WriteOptions.Defaults);
            var (eOpen, rOpen) = Run("sweep", openFile, never, "--dx", "1");
            AssertError(eOpen, rOpen, ResultCodes.OperationFailed);
            Assert.Equal("not_closed", S(rOpen["sweep_status"]));
            Assert.False(File.Exists(never));
        }

        [Fact]
        public void EdgeCases_EmptyPathsBadNumbersAndCollapsedSubtract()
        {
            string tool = MakeBoxFile("sw_ec_tool.obj", 0, 0, 0, 1, 1, 1);
            string stock = MakeBoxFile("sw_ec_stock.obj", -1, -1, -1, 5, 5, 5);
            string never = m.Path_("sw_ec_never.obj");

            // --path "@" and --subtract "" must return invalid_arguments (not internal_error)
            var (eAt, rAt) = Run("sweep", tool, never, "--path", "@");
            AssertError(eAt, rAt, ResultCodes.InvalidArguments);
            var (eSubEmpty, rSubEmpty) = Run("sweep", tool, never, "--dx", "1", "--subtract", "");
            AssertError(eSubEmpty, rSubEmpty, ResultCodes.InvalidArguments);

            // Overflow / non-finite / out-of-range / non-numeric JSON coordinates
            var (e400, r400) = Run("sweep", tool, never, "--path", "[[0,0,0],[1e400,0,0]]");
            AssertError(e400, r400, ResultCodes.InvalidArguments);
            var (eNan, rNan) = Run("sweep", tool, never, "--dx", "NaN");
            AssertError(eNan, rNan, ResultCodes.InvalidArguments);
            var (eBig, rBig) = Run("sweep", tool, never, "--path", "[[0,0,0],[1e101,0,0]]");
            AssertError(eBig, rBig, ResultCodes.InvalidArguments);
            var (eStr, rStr) = Run("sweep", tool, never, "--path", "[[0,0,0],[\"x\",0,0]]");
            AssertError(eStr, rStr, ResultCodes.InvalidArguments);

            // Exceeding MaxSweepWaypoints (50000)
            var tooMany = "[" + string.Join(",", Enumerable.Repeat("[0,0,0]", 50001)) + "]";
            var (eMany, rMany) = Run("sweep", tool, never, "--path", tooMany);
            AssertError(eMany, rMany, ResultCodes.InvalidArguments);

            // Open workpiece in --subtract mode
            var openStock = new TrivialBox3Generator() { Box = Box3d.UnitPositive }.Generate().MakeDMesh();
            openStock.RemoveTriangle(0);
            string openStockFile = m.Path_("sw_ec_open_stock.obj");
            StandardMeshWriter.WriteMesh(openStockFile, openStock, WriteOptions.Defaults);
            var (eOpenSub, rOpenSub) = Run("sweep", tool, never, "--dx", "1", "--subtract", openStockFile);
            AssertError(eOpenSub, rOpenSub, ResultCodes.OperationFailed);
            Assert.False(File.Exists(never));

            // Collapsed 1e16 cycle in --subtract mode must fail (not silently copy untouched stock)
            var (eCol, rCol) = Run("sweep", tool, never, "--path", "[[1e16,0,0],[1e16,10,0]]", "--subtract", stock);
            AssertError(eCol, rCol, ResultCodes.OperationFailed);
            Assert.Equal("invalid_input", S(rCol["sweep_status"]));
            Assert.False(File.Exists(never));
        }

        [Fact]
        public void SubtractMode_ExceedingMemoryLimit_ReturnsBudgetExceeded()
        {
            var sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 10 }.Generate().MakeDMesh();
            Assert.True(sphere.TriangleCount >= 900 && sphere.TriangleCount <= 1200, $"unexpected sphere tris: {sphere.TriangleCount}");
            string tool = m.Path_("sw_big_tool.obj");
            StandardMeshWriter.WriteMesh(tool, sphere, WriteOptions.Defaults);
            // Non-existent workpiece proves the early tris * segments guard fires BEFORE reading --subtract.
            string missingStock = m.Path_("sw_does_not_exist.obj");
            string pathFile = m.Path_("sw_big_path.json");
            // 301 alternating waypoints => 300 segments; tris * segs in (250k, 450k), below the 2M raw entry cap.
            var pts = Enumerable.Range(0, 301).Select(i => (i % 2 == 0) ? "[0,0,0]" : "[1,0,0]");
            long product = (long)sphere.TriangleCount * 300;
            Assert.True(product > 250_000 && product < 450_000, $"expected tris*segs in (250k,450k), got {product}");
            File.WriteAllText(pathFile, "[" + string.Join(",", pts) + "]");
            string never = m.Path_("sw_big_never.obj");

            var (exit, r) = Run("sweep", tool, never, "--path", "@" + pathFile, "--subtract", missingStock);
            AssertError(exit, r, ResultCodes.OperationFailed);
            Assert.Equal("budget_exceeded", S(r["sweep_status"]));
            Assert.Contains("CLI memory limit", S(r["message"]));
            Assert.False(File.Exists(never));
        }
    }
}
