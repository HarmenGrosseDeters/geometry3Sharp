// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.IO;
using System.Text.Json.Nodes;
using g3cli.Sculptor;
using Xunit;

namespace g3cli.Tests
{
    public class SculptMcpTests : IDisposable
    {
        readonly string workDir;
        readonly string prevCwd;
        readonly string relPrefix;

        public SculptMcpTests()
        {
            prevCwd = Environment.CurrentDirectory;
            workDir = Path.Combine(Path.GetTempPath(), "g3_sculpt_mcp_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(workDir);
            relPrefix = "s";
            Directory.CreateDirectory(Path.Combine(workDir, relPrefix));
            Environment.CurrentDirectory = workDir;
        }

        public void Dispose()
        {
            Environment.CurrentDirectory = prevCwd;
            try { Directory.Delete(workDir, recursive: true); } catch { }
        }

        static JsonNode CallTool(McpServer server, int id, string toolName, JsonObject args)
        {
            var req = new JsonObject {
                ["jsonrpc"] = "2.0",
                ["id"] = id,
                ["method"] = "tools/call",
                ["params"] = new JsonObject {
                    ["name"] = toolName,
                    ["arguments"] = args
                }
            };
            return server.Handle(req.ToJsonString());
        }

        static McpServer NewServer(int defaultTimeoutMs = 0)
        {
            return new McpServer(TextReader.Null, TextWriter.Null, defaultTimeoutMs);
        }

        [Fact]
        public void FullMcpWorkflow_NewApplyShowInlineImageUndoExport()
        {
            McpServer server = NewServer();
            string sess = relPrefix + "/part.json";
            string outMesh = relPrefix + "/part.g3mesh";

            JsonNode r = CallTool(server, 1, "sculpt_new", new JsonObject {
                ["session"] = sess,
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[20,20,20],\"center\":[0,0,10]}}"
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());
            Assert.Equal("exact", (string)r["result"]["structuredContent"]["exactness"]);
            Assert.Equal(8000.0, r["result"]["structuredContent"]["volume"].GetValue<double>(), 9);

            r = CallTool(server, 2, "sculpt_apply", new JsonObject {
                ["session"] = sess,
                ["op"] = "{\"type\":\"subtract\",\"label\":\"bore\",\"params\":{\"primitive\":\"cylinder\",\"params\":{\"radius\":2.5,\"height\":30,\"segments\":24,\"centered\":true},\"transform\":{\"translate\":[0,0,10]}}}"
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(1, r["result"]["structuredContent"]["metrics"]["genus"].GetValue<int>());
            Assert.True(r["result"]["structuredContent"]["clean"].GetValue<bool>());
            Assert.True(r["result"]["structuredContent"]["all_exact"].GetValue<bool>());

            // Inline 4-view PNG content block without writing any image file to disk
            r = CallTool(server, 3, "sculpt_show", new JsonObject {
                ["session"] = sess,
                ["size"] = 256,
                ["inline_image"] = true
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());
            Assert.Null(r["result"]["structuredContent"]["_mcp_inline_image_base64"]);
            JsonArray content = r["result"]["content"].AsArray();
            Assert.Equal(2, content.Count);
            Assert.Equal("text", (string)content[0]["type"]);
            Assert.Equal("image", (string)content[1]["type"]);
            Assert.Equal("image/png", (string)content[1]["mimeType"]);
            byte[] png = Convert.FromBase64String((string)content[1]["data"]);
            Assert.Equal(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 }, png[..8]);
            Assert.True(png.Length > 500);

            // Export
            r = CallTool(server, 4, "sculpt_export", new JsonObject {
                ["session"] = sess,
                ["output"] = outMesh
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());
            Assert.True(File.Exists(Path.Combine(workDir, outMesh)));

            // Undo
            r = CallTool(server, 5, "sculpt_undo", new JsonObject {
                ["session"] = sess
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(0, r["result"]["structuredContent"]["op_count"].GetValue<int>());
            Assert.Equal(8000.0, r["result"]["structuredContent"]["volume"].GetValue<double>(), 9);
        }

        [Theory]
        [InlineData("/etc/passwd")]
        [InlineData("../outside.json")]
        [InlineData("s/../escape.json")]
        [InlineData("s/../../escape.json")]
        [InlineData("C:\\temp\\bad.json")]
        public void McpPathContainment_RejectsAbsoluteAndTraversalPaths(string badPath)
        {
            McpServer server = NewServer();
            JsonNode r = CallTool(server, 1, "sculpt_new", new JsonObject {
                ["session"] = badPath,
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}"
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);
        }

        [Fact]
        public void McpPathContainment_RejectsEscapingImageAndExportPaths()
        {
            McpServer server = NewServer();
            string sess = relPrefix + "/ok.json";
            JsonNode r = CallTool(server, 1, "sculpt_new", new JsonObject {
                ["session"] = sess,
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}"
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());

            r = CallTool(server, 2, "sculpt_show", new JsonObject {
                ["session"] = sess,
                ["image"] = "../evil.png"
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);

            r = CallTool(server, 3, "sculpt_export", new JsonObject {
                ["session"] = sess,
                ["output"] = "/tmp/evil.stl"
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);
        }

        [Theory]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[\"bad\",10,10]}}")]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[10,10]}}")]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10],\"extra\":1}}")]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[0,10,10]}}")]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[-5,10,10]}}")]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[1e309,10,10]}}")]
        [InlineData("{\"primitive\":\"cylinder\",\"params\":{\"radius\":\"nope\",\"height\":5}}")]
        [InlineData("{\"primitive\":\"cylinder\",\"params\":{\"radius\":5,\"height\":5,\"segments\":999}}")]
        [InlineData("{\"primitive\":\"sphere\",\"params\":{\"radius\":null}}")]
        [InlineData("{\"primitive\":\"torus\",\"params\":{\"major_radius\":5,\"minor_radius\":6}}")]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[5,5,5]},\"transform\":{\"rotate_axis_angle_deg\":{\"axis\":[0,0,0],\"angle_deg\":45}}}")]
        [InlineData("[]")]
        [InlineData("{not json}")]
        public void McpValidation_Issue3145Matrix_RejectsBadStockJson(string badStock)
        {
            McpServer server = NewServer();
            JsonNode r = CallTool(server, 1, "sculpt_new", new JsonObject {
                ["session"] = relPrefix + "/bad_stock.json",
                ["stock"] = badStock
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);
            Assert.False(File.Exists(Path.Combine(workDir, relPrefix, "bad_stock.json")));
        }

        [Fact]
        public void McpValidation_RejectsWrongTopLevelTypes_UnknownKeys_AndMissingRequired()
        {
            McpServer server = NewServer();

            // Wrong type for max_ops
            JsonNode r = CallTool(server, 1, "sculpt_new", new JsonObject {
                ["session"] = relPrefix + "/t.json",
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[5,5,5]}}",
                ["max_ops"] = "ten"
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);

            // Unknown top-level argument
            r = CallTool(server, 2, "sculpt_new", new JsonObject {
                ["session"] = relPrefix + "/t.json",
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[5,5,5]}}",
                ["unexpected"] = true
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);

            // Missing required stock
            r = CallTool(server, 3, "sculpt_new", new JsonObject {
                ["session"] = relPrefix + "/t.json"
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);

            // Oversized session file rejected cleanly
            string bigPath = relPrefix + "/big.json";
            File.WriteAllText(Path.Combine(workDir, bigPath), new string(' ', (int)SculptLimits.MaxSessionBytes + 16));
            r = CallTool(server, 4, "sculpt_show", new JsonObject { ["session"] = bigPath });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.PolicyRefused, (string)r["result"]["structuredContent"]["code"]);
        }

        [Fact]
        public void McpCaps_AndCancellation_LeaveSessionUnchanged()
        {
            McpServer server = NewServer();
            string sess = relPrefix + "/cap.json";

            JsonNode r = CallTool(server, 1, "sculpt_new", new JsonObject {
                ["session"] = sess,
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[20,20,20]}}",
                ["max_ops"] = 1,
                ["max_triangles"] = 400
            });
            Assert.False(r["result"]["isError"].GetValue<bool>());
            string fullPath = Path.Combine(workDir, sess);
            string hashBefore = SculptSession.Sha256File(fullPath);

            // Hard cap on max_ops > HardMaxOps
            r = CallTool(server, 2, "sculpt_new", new JsonObject {
                ["session"] = relPrefix + "/too_many.json",
                ["stock"] = "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}",
                ["max_ops"] = SculptLimits.HardMaxOps + 1
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.InvalidArguments, (string)r["result"]["structuredContent"]["code"]);

            // Timeout on rounded offset / show cancels cleanly with no mutation
            r = CallTool(server, 3, "sculpt_apply", new JsonObject {
                ["session"] = sess,
                ["op"] = "{\"type\":\"offset\",\"params\":{\"distance\":1.0,\"direction\":\"outward\",\"style\":\"rounded\"}}",
                ["timeout_ms"] = 1
            });
            Assert.True(r["result"]["isError"].GetValue<bool>());
            Assert.Equal(ResultCodes.Cancelled, (string)r["result"]["structuredContent"]["code"]);
            Assert.Equal(hashBefore, SculptSession.Sha256File(fullPath));
        }
    }
}
