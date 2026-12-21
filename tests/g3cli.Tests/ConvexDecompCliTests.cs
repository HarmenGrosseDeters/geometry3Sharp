using System;
using System.IO;
using System.Text.Json.Nodes;
using g3;
using g3cli;
using gs;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class ConvexDecompCliTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public ConvexDecompCliTests(TestMeshes meshes) { m = meshes; }

        static string WriteLBracket(string dir, string name)
        {
            DMesh3 armX = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(1.0, 0.25, 0.5), new Vector3d(1.0, 0.25, 0.5))
            }.Generate().MakeDMesh();
            DMesh3 armY = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.25, 1.0, 0.5), new Vector3d(0.25, 1.0, 0.5))
            }.Generate().MakeDMesh();
            var union = new ExactMeshBoolean(armX, armY, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true
            };
            Assert.True(union.Compute() && union.RoundingClean);
            string path = Path.Combine(dir, name);
            var w = StandardMeshWriter.WriteMesh(path, union.Result, WriteOptions.Defaults);
            Assert.Equal(IOCode.Ok, w.code);
            return path;
        }

        [Fact]
        public void LBracket_DecomposesCleanly_AndWritesValidFiles()
        {
            string input = WriteLBracket(m.Dir, "lbracket_ok.obj");
            string outDir = Path.Combine(m.Dir, "lbracket_out");
            var (exit, r) = Run("convex_decomp", input, "--output-dir", outDir, "--concavity", "0.01", "--compact");
            Assert.Equal(0, exit);
            Assert.Equal("ok", S(r["status"]));
            Assert.Equal("Success", S(r["decomp_status"]));
            Assert.Equal(2, I(r["hull_count"]));
            Assert.True(B(r["all_parts_clean"]));
            Assert.True(B(r["all_hulls_convex_and_clean"]));
            Assert.True(D(r["max_concavity"]) <= 0.01 * D(r["reference_scale"]));
            Assert.Equal(2, r["pieces"].AsArray().Count);

            for (int i = 0; i < 2; ++i) {
                string hullPath = Path.Combine(outDir, $"hull_{i:D2}.obj");
                string partPath = Path.Combine(outDir, $"part_{i:D2}.obj");
                Assert.True(File.Exists(hullPath));
                Assert.True(File.Exists(partPath));
                DMesh3 hull = StandardMeshReader.ReadMesh(hullPath);
                DMesh3 part = StandardMeshReader.ReadMesh(partPath);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(hull, checkSelfIntersections: true));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(part, checkSelfIntersections: true));
                Assert.True(ConvexHull3.IsClosedMeshConvex(hull));
            }
        }

        [Fact]
        public void OpenMesh_IsRefused_WithoutAutoRepair()
        {
            string outDir = Path.Combine(m.Dir, "open_out");
            var (exit, r) = Run("convex_decomp", m.Open, "--output-dir", outDir, "--compact");
            Assert.Equal(ResultCodes.ExitCode(ResultCodes.OperationFailed), exit);
            Assert.Equal("error", S(r["status"]));
            Assert.Equal(ResultCodes.OperationFailed, S(r["code"]));
            Assert.Equal("NotCleanInput", S(r["decomp_status"]));
            Assert.False(Directory.Exists(outDir));
        }

        [Fact]
        public void TightMaxHullsBudget_ReturnsError_NotOk()
        {
            string input = WriteLBracket(m.Dir, "lbracket_budget.obj");
            string outDir = Path.Combine(m.Dir, "budget_out");
            var (exit, r) = Run("convex_decomp", input, "--output-dir", outDir, "--concavity", "0.01", "--max-hulls", "1", "--compact");
            Assert.Equal(ResultCodes.ExitCode(ResultCodes.OperationFailed), exit);
            Assert.Equal("error", S(r["status"]));
            Assert.Equal(ResultCodes.OperationFailed, S(r["code"]));
            Assert.Equal("BudgetExceeded", S(r["decomp_status"]));
            Assert.False(Directory.Exists(outDir));
        }

        [Fact]
        public void McpTool_ConvexDecomp_Works()
        {
            string input = WriteLBracket(m.Dir, "lbracket_mcp.obj");
            var server = new McpServer(TextReader.Null, TextWriter.Null);
            var req = new JsonObject() {
                ["jsonrpc"] = "2.0",
                ["id"] = 42,
                ["method"] = "tools/call",
                ["params"] = new JsonObject() {
                    ["name"] = "convex_decomp",
                    ["arguments"] = new JsonObject() {
                        ["input"] = input,
                        ["concavity"] = 0.01,
                        ["emit_parts"] = false
                    }
                }
            };
            JsonObject resp = server.Handle(req.ToJsonString()).AsObject();
            Assert.False(B(resp["result"]["isError"]));
            string text = S(resp["result"]["content"][0]["text"]);
            JsonObject payload = JsonNode.Parse(text).AsObject();
            Assert.Equal("ok", S(payload["status"]));
            Assert.Equal("Success", S(payload["decomp_status"]));
            Assert.Equal(2, I(payload["hull_count"]));
            Assert.True(B(payload["all_hulls_convex_and_clean"]));
        }
    }
}
