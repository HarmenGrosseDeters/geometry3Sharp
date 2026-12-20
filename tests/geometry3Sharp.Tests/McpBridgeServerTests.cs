using System;
using System.Linq;
using System.Net;
using System.Net.Http;
using System.Net.Sockets;
using System.Text;
using System.Linq;
using System.Threading.Tasks;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the localhost MCP bridge must not be reachable by web pages (cross-site POST, DNS rebinding) </summary>
    public class McpBridgeServerTests : IDisposable
    {
        readonly McpBridgeServer _server;
        readonly int _port;
        readonly HttpClient _http = new HttpClient();

        public McpBridgeServerTests()
        {
            var l = new TcpListener(IPAddress.Loopback, 0); l.Start(); _port = ((IPEndPoint)l.LocalEndpoint).Port; l.Stop();
            _server = new McpBridgeServer((name, args) => Task.FromResult(new McpToolResult { Text = "ok" }), _port);
            Assert.True(_server.TryStart(), "the bridge must start on a free port");
        }

        /// <summary> every tool whose result is a groundwater, water, slope, lifecycle or quality estimate carries the NON-CERTIFIED label in its description (#2722) </summary>
        [Fact]
        public void ToolsThatReturnEstimates_AreLabelledNonCertified() => SyncAsync.Run(ToolsThatReturnEstimates_AreLabelledNonCertifiedAsync);
        async Task ToolsThatReturnEstimates_AreLabelledNonCertifiedAsync()
        {
            string json = await _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\"}");
            using var doc = System.Text.Json.JsonDocument.Parse(json);
            var desc = new System.Collections.Generic.Dictionary<string, string>();
            foreach (var t in doc.RootElement.GetProperty("result").GetProperty("tools").EnumerateArray())
                desc[t.GetProperty("name").GetString()] = t.GetProperty("description").GetString();
            string[] estimates = {
                "evaluate_plan", "set_section_overlay", "evaluate_mine_lifecycle", "set_lifecycle_overlay", "solve_groundwater_darcy", "solve_groundwater_transient",
                "build_tet_quality_model", "evaluate_slope_stability", "evaluate_slope_at_point", "evaluate_coupled_schedule", "compare_plans", "compare_terrain_epoch" };
            foreach (string name in estimates) {
                Assert.True(desc.ContainsKey(name), "tool missing: " + name);
                Assert.Contains("NON-CERTIFIED", desc[name]);
            }
        }

        public void Dispose() { _http.Dispose(); _server.Dispose(); }

        async Task<HttpStatusCode> Post(string host = null, string origin = null, string contentType = "application/json", string body = null)
        {
            using var req = new HttpRequestMessage(HttpMethod.Post, $"http://127.0.0.1:{_port}/mcp");
            req.Content = new StringContent(body ?? "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\"}", Encoding.UTF8, contentType);
            if (host != null) req.Headers.Host = host;
            if (origin != null) req.Headers.TryAddWithoutValidation("Origin", origin);
            using var resp = await _http.SendAsync(req);
            return resp.StatusCode;
        }

        [Fact] public void SetVisualOptions_IsListed_WithItsFourOptionalFlags() => SyncAsync.Run(SetVisualOptions_IsListed_WithItsFourOptionalFlagsAsync);
        async Task SetVisualOptions_IsListed_WithItsFourOptionalFlagsAsync()
        {
            // the repeatable frame-time measurement of the demo needs AO, atlas, window size and time scale set from the bridge (get_perf_trace reads the result)
            string json = await _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\"}");
            using var doc = System.Text.Json.JsonDocument.Parse(json);
            var tool = doc.RootElement.GetProperty("result").GetProperty("tools").EnumerateArray().Cast<System.Text.Json.JsonElement>().FirstOrDefault(t => t.GetProperty("name").GetString() == "set_visual_options");
            Assert.True(tool.ValueKind == System.Text.Json.JsonValueKind.Object, "tool missing: set_visual_options");
            var props = tool.GetProperty("inputSchema").GetProperty("properties");
            foreach (string k in new[] { "terrainShadowsAndAo", "showExactCutAtlas", "maximize", "timeScale" }) Assert.True(props.TryGetProperty(k, out _), k);
            Assert.Equal(1.0, props.GetProperty("timeScale").GetProperty("minimum").GetDouble());
            Assert.Equal(3000.0, props.GetProperty("timeScale").GetProperty("maximum").GetDouble());
        }

        [Fact] public void ValidHost_Is200() => Assert.Equal(HttpStatusCode.OK, SyncAsync.Run(() => Post()));
        // the bridge accepts the host name localhost; whether the .NET listener routes it depends on the platform (the Linux runner answers 404 before the bridge's check), so only a refusal by the bridge itself fails
        [Fact] public void LocalhostHost_IsNotRefusedByTheBridge() => Assert.NotEqual(HttpStatusCode.Forbidden, SyncAsync.Run(() => Post(host: $"localhost:{_port}")));
        // the listener itself answers 400 or 404 for a Host that matches none of its prefixes; the bridge's own check answers 403: either way the request is refused
        static void AssertRefused(HttpStatusCode c) => Assert.True(c == HttpStatusCode.Forbidden || c == HttpStatusCode.BadRequest || c == HttpStatusCode.NotFound, c.ToString());
        [Fact] public void ForeignHost_IsRefused() => AssertRefused(SyncAsync.Run(() => Post(host: $"evil.com:{_port}")));
        [Fact] public void WrongPortInHost_IsRefused() => AssertRefused(SyncAsync.Run(() => Post(host: "127.0.0.1:1")));
        [Fact] public void Origin_Is403() => Assert.Equal(HttpStatusCode.Forbidden, SyncAsync.Run(() => Post(origin: "http://evil.com")));
        [Fact] public void NullOrigin_Is403() => Assert.Equal(HttpStatusCode.Forbidden, SyncAsync.Run(() => Post(origin: "null")));
        [Fact] public void LocalOriginHeader_Is403() => Assert.Equal(HttpStatusCode.Forbidden, SyncAsync.Run(() => Post(origin: "http://127.0.0.1")));   // no browser page is a legitimate client
        // the 413 is answered after the client has finished sending: a server that answers and closes with the body unread resets the connection, and a loaded client sees "Broken pipe" instead of the 413 (13 of 640 posts here before the drain)
        [Fact] public void HugeBody_Is413_ForEveryConcurrentClient() => SyncAsync.Run(async () =>
        {
            string body = new string(' ', McpBridgeServer.MaxBodyBytes + 10);
            var bad = new System.Collections.Concurrent.ConcurrentBag<string>();
            await Task.WhenAll(System.Linq.Enumerable.Range(0, 64).Select(async _ => {
                for (int k = 0; k < 10; k++) {
                    try { var c = await Post(body: body); if (c != (HttpStatusCode)413) bad.Add(c.ToString()); }
                    catch (Exception e) { bad.Add(e.GetType().Name + ": " + (e.InnerException?.Message ?? e.Message)); }
                }
            }));
            Assert.True(bad.IsEmpty, bad.Count + " of 640 huge posts did not get the 413, first: " + (bad.TryPeek(out var f) ? f : ""));
        });
        [Fact] public void TextPlain_Is415() => Assert.Equal((HttpStatusCode)415, SyncAsync.Run(() => Post(contentType: "text/plain")));   // the form-POST way around CORS
        [Fact] public void HugeBody_Is413() => Assert.Equal((HttpStatusCode)413, SyncAsync.Run(() => Post(body: new string(' ', McpBridgeServer.MaxBodyBytes + 10))));

        [Fact]
        public void MissingHost_IsRefused() => SyncAsync.Run(MissingHost_IsRefusedAsync);
        async Task MissingHost_IsRefusedAsync()
        {
            using var c = new TcpClient();
            await c.ConnectAsync(IPAddress.Loopback, _port);
            var s = c.GetStream();
            string body = "{}";
            byte[] req = Encoding.ASCII.GetBytes($"POST /mcp HTTP/1.0\r\nContent-Type: application/json\r\nContent-Length: {body.Length}\r\n\r\n{body}");
            await s.WriteAsync(req, 0, req.Length);
            var buf = new byte[256]; int n = await s.ReadAsync(buf, 0, buf.Length);
            string head = Encoding.ASCII.GetString(buf, 0, n);
            Assert.DoesNotContain(" 200 ", head.Split('\n')[0]);
            Assert.DoesNotContain(" 202 ", head.Split('\n')[0]);
        }

        [Fact]
        public void McpBridge_ToolsList_ExposesAllWaterQualityDarcySlopeAndLifecycleTools() => SyncAsync.Run(McpBridge_ToolsList_ExposesAllWaterQualityDarcySlopeAndLifecycleToolsAsync);
        async Task McpBridge_ToolsList_ExposesAllWaterQualityDarcySlopeAndLifecycleToolsAsync()
        {
            using var req = new HttpRequestMessage(HttpMethod.Post, $"http://127.0.0.1:{_port}/mcp");
            req.Content = new StringContent("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\"}", Encoding.UTF8, "application/json");
            req.Headers.Host = $"127.0.0.1:{_port}";
            using var resp = await _http.SendAsync(req);
            Assert.Equal(HttpStatusCode.OK, resp.StatusCode);
            string json = await resp.Content.ReadAsStringAsync();

            foreach (string expectedTool in new[] {
                "get_simulation_state", "evaluate_plan", "build_tet_quality_model",
                "solve_groundwater_darcy", "solve_groundwater_transient", "evaluate_slope_stability",
                "set_water_well", "set_water_pump", "set_section_overlay", "evaluate_mine_lifecycle"
            })
                Assert.Contains($"\"{expectedTool}\"", json);
        }
    }
}
