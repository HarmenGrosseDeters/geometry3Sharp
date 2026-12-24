using System;
using System.Linq;
using System.Net;
using System.Net.Http;
using System.Net.Sockets;
using System.Text;
using System.Text.Json.Nodes;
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

        [Fact]
        public void JsonRpc_RejectsNonStringMethodNameAndNonObjectParams()
        {
            string r1 = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":123}"));
            Assert.Contains("\"error\"", r1);
            Assert.Contains("method", r1);

            string r2 = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":[]}"));
            Assert.Contains("\"error\"", r2);
            Assert.Contains("params", r2);

            string r3 = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":42}}"));
            Assert.Contains("\"error\"", r3);
            Assert.Contains("name", r3);

            string r4 = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"get_simulation_state\",\"arguments\":\"bad\"}}"));
            Assert.Contains("\"error\"", r4);
            Assert.Contains("arguments", r4);
        }

        [Fact]
        public void AllParameterizedHandlers_RejectWrongTypesNaNAndInfinity_ForEveryParam()
        {
            var specs = new (string tool, string[] doubles, string[] floats, string[] ints, string[] bools, string[] strings, string[] objs, string[] strArrays, string[] polys, string[] required)[]
            {
                ("evaluate_plan", Array.Empty<string>(), Array.Empty<string>(), new[] { "steps" }, new[] { "showOverlay" }, new[] { "name" }, new[] { "plan" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("save_plan", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "name" }, new[] { "plan" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("load_plan", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "apply" }, new[] { "name" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("compare_plans", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "planAName", "planBName" }, new[] { "planA", "planB" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("compare_terrain_epoch", new[] { "thresholdM", "cellM", "intervalYears" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("solve_groundwater_darcy", new[] { "kSandMps", "kClayMps", "kCoalMps" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "showWaterTable", "showDrawdownMap" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("solve_groundwater_transient", new[] { "kSandMps", "kClayMps", "kCoalMps", "totalDays" }, Array.Empty<string>(), new[] { "timeSteps" }, new[] { "useFaultBarrier", "usePumpCurve", "showWaterTable", "showDrawdownMap", "post2030Rebound" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("generate_rim_well_gallery", new[] { "totalRateM3PerH" }, Array.Empty<string>(), new[] { "wellCount" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("evaluate_hydro_economics", new[] { "electricityEurPerKWh", "rhineFeeEurPerM3", "erftaueMm3PerYr", "erftaueLiftM", "pitLakeTargetZ" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("run_coupled_lake_filling", new[] { "targetLakeZ", "rhineInflowMm3PerYr", "totalYears", "electricityEurPerKWh", "rhineFeeEurPerM3" }, Array.Empty<string>(), new[] { "timeSteps" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("rank_well_dispatch", new[] { "electricityEurPerKWh" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("apply_optimal_dispatch", new[] { "curtailFraction", "electricityEurPerKWh" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "applyToPumps" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_lake_fill_step", Array.Empty<string>(), Array.Empty<string>(), new[] { "stepIndex" }, new[] { "showBackfill" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("simulate_sulfate_transport", new[] { "rhineSulfateMgPerL", "spoilSeepSulfateMgPerL" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("optimize_epex_dispatch", new[] { "meanTariffEurPerKWh" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("export_well_schedule", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "format" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("import_well_schedule", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "csv" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("inspect_nrw_gauge", new[] { "x", "y" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "name" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("evaluate_slope_stability", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "showSlipSurface" }, new[] { "situation" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("evaluate_slope_at_point", new[] { "x", "y" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "showSlipSurface" }, new[] { "situation" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "x", "y" }),
                ("evaluate_coupled_schedule", new[] { "periodDays" }, Array.Empty<string>(), new[] { "periods" }, Array.Empty<string>(), new[] { "situation" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("scan_surface", new[] { "sizeM", "cellM", "centreX", "centreY", "noiseM", "windowEasting", "windowNorthing" }, Array.Empty<string>(), new[] { "seed" }, new[] { "nrwLidar" }, new[] { "file" }, Array.Empty<string>(), new[] { "paths" }, Array.Empty<string>(), Array.Empty<string>()),
                ("load_hambach", Array.Empty<string>(), Array.Empty<string>(), new[] { "km" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("build_tet_quality_model", new[] { "sectionPosPct" }, Array.Empty<string>(), new[] { "seed", "boreholes" }, new[] { "showSection", "sectionAlongY" }, new[] { "field" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("design_certified_slope", new[] { "faceSlopeDeg", "toeElevationZ", "toeElevationOffsetM", "benchHeightM", "bermWidthM", "rampGradePct", "safetyDistanceM" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "isCut", "auto", "includeRamp", "applyToTerrain" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "toePolygon" }, Array.Empty<string>()),
                ("set_view_mode", Array.Empty<string>(), Array.Empty<string>(), new[] { "mode" }, new[] { "texturesEnabled", "orthoPhotoEnabled", "materialsEnabled", "aerialDerivedMaterials", "clipToOsm" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("sample_terrain_and_geology", Array.Empty<string>(), new[] { "x0", "y0", "x1", "y1", "stepM" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_visual_options", Array.Empty<string>(), new[] { "timeScale" }, Array.Empty<string>(), new[] { "terrainShadowsAndAo", "showExactCutAtlas", "maximize", "resetFrameStats" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_camera", Array.Empty<string>(), new[] { "targetX", "targetY", "targetZ", "orbitDist" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "mode", "preset" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("take_over_excavator", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "unitId", "camera" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_dig_mode", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "mode" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "mode" }),
                ("get_dig_log", Array.Empty<string>(), Array.Empty<string>(), new[] { "last" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_language", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "language" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "language" }),
                ("start_auto_mode", Array.Empty<string>(), Array.Empty<string>(), new[] { "excavators", "spreaders" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "excZone", "dumpZone" }, Array.Empty<string>()),
                ("shift_dump_conveyor", Array.Empty<string>(), new[] { "offsetM" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("place_machine", Array.Empty<string>(), new[] { "x", "y" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "kind", "mode" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "x", "y", "kind" }),
                ("optimize_mining_plan", Array.Empty<string>(), Array.Empty<string>(), new[] { "excavators", "spreaders", "rollouts" }, new[] { "apply" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_water_well", new[] { "x", "y", "depthM", "screenTopM", "screenBottomM", "qM3PerH", "startDay" }, Array.Empty<string>(), new[] { "index" }, Array.Empty<string>(), new[] { "action", "name" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_water_pump", new[] { "capacityM3PerH" }, Array.Empty<string>(), new[] { "index", "wellIndex" }, new[] { "enabled" }, new[] { "action", "name" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_section_overlay", new[] { "posPct" }, Array.Empty<string>(), Array.Empty<string>(), new[] { "alongY", "show" }, new[] { "field" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("evaluate_mine_lifecycle", new[] { "riverFeedM3PerYear", "skeletalStorageCoeff" }, Array.Empty<string>(), new[] { "periods", "periodDays", "lakeRecoveryYears" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_lifecycle_overlay", Array.Empty<string>(), Array.Empty<string>(), new[] { "lakeYear" }, new[] { "showPitLake", "showBackfill", "showSubsidence" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("evaluate_earthworks_slice", new[] { "cellM", "benchHeightM", "batterDeg", "bermWidthM", "finalWallBermM", "miningDirectionDeg", "floorZ", "periodCutBudgetM3", "noiseBandM", "vegThresholdM" }, Array.Empty<string>(), new[] { "benchCount" }, new[] { "useCopernicusComparison", "showDesignSurface", "showPushbackPhases", "showRadarOverlay" }, new[] { "overlayMode" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>()),
                ("set_earthworks_overlay", Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), new[] { "showDesignSurface", "showPushbackPhases", "showRadarOverlay" }, new[] { "overlayMode" }, Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>(), Array.Empty<string>())
            };

            JsonObject BaseValid(string tool)
            {
                return tool switch {
                    "evaluate_slope_at_point" => new JsonObject { ["x"] = 100.0, ["y"] = 200.0 },
                    "set_dig_mode" => new JsonObject { ["mode"] = "exact" },
                    "set_language" => new JsonObject { ["language"] = "en" },
                    "place_machine" => new JsonObject { ["x"] = 10.0, ["y"] = 20.0, ["kind"] = "excavator" },
                    _ => new JsonObject()
                };
            }

            void AssertRejects(string tool, string key, System.Text.Json.Nodes.JsonNode badValue, string label)
            {
                var args = BaseValid(tool);
                args[key] = badValue;
                bool ok = McpHandlerArgs.TryValidateToolArgs(tool, args, out string err);
                Assert.False(ok, $"{tool}.{key} accepted {label}");
                Assert.False(string.IsNullOrWhiteSpace(err), $"{tool}.{key} returned empty error for {label}");
                Assert.Contains(key, err);
            }

            foreach (var sp in specs) {
                // Valid baseline must pass
                Assert.True(McpHandlerArgs.TryValidateToolArgs(sp.tool, BaseValid(sp.tool), out string baseErr), $"{sp.tool} valid baseline failed: {baseErr}");

                // Missing required keys must fail
                foreach (string req in sp.required) {
                    var args = BaseValid(sp.tool);
                    args.Remove(req);
                    Assert.False(McpHandlerArgs.TryValidateToolArgs(sp.tool, args, out string reqErr), $"{sp.tool} accepted missing required '{req}'");
                    Assert.Contains(req, reqErr);
                }

                // Double params: wrong type, NaN, +Inf, -Inf, string literals
                foreach (string k in sp.doubles) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("12.3"), "string");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(true), "bool");
                    AssertRejects(sp.tool, k, new JsonObject(), "object");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.NaN), "NaN");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.PositiveInfinity), "+Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.NegativeInfinity), "-Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("NaN"), "string NaN");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("Infinity"), "string +Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("-Infinity"), "string -Inf");
                }

                // Float params: wrong type, NaN, ±Inf, double-to-float overflow
                foreach (string k in sp.floats) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("1.5"), "string");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(false), "bool");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.NaN), "NaN");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.PositiveInfinity), "+Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.NegativeInfinity), "-Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(1e308), "float overflow");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(-1e308), "float underflow");
                }

                // Int params: wrong type, fractional, NaN, ±Inf, int overflow
                foreach (string k in sp.ints) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("5"), "string");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(true), "bool");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(2.5), "fractional");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.NaN), "NaN");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.PositiveInfinity), "+Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(double.NegativeInfinity), "-Inf");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create((long)int.MaxValue + 10), "long overflow");
                }

                // Bool params: wrong type
                foreach (string k in sp.bools) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("true"), "string");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(1), "int");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(), "array");
                }

                // String params: wrong type
                foreach (string k in sp.strings) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(42), "int");
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create(true), "bool");
                    AssertRejects(sp.tool, k, new JsonObject(), "object");
                }

                // Object params: wrong type
                foreach (string k in sp.objs) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("obj"), "string");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(), "array");
                }

                // String[] params: wrong container & wrong element
                foreach (string k in sp.strArrays) {
                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("wrap"), "string");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(System.Text.Json.Nodes.JsonValue.Create(123)), "int element");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray((System.Text.Json.Nodes.JsonNode)null), "null element");
                }

                // Polygon params: valid array + malformed / NaN / ±Inf / short
                foreach (string k in sp.polys) {
                    var okArgs = BaseValid(sp.tool);
                    okArgs[k] = new System.Text.Json.Nodes.JsonArray(
                        new System.Text.Json.Nodes.JsonArray(0, 0),
                        new System.Text.Json.Nodes.JsonArray(10, 0),
                        new JsonObject { ["x"] = 10, ["y"] = 10 });
                    Assert.True(McpHandlerArgs.TryValidateToolArgs(sp.tool, okArgs, out string pe), $"{sp.tool}.{k} valid polygon failed: {pe}");

                    AssertRejects(sp.tool, k, System.Text.Json.Nodes.JsonValue.Create("poly"), "string");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(new System.Text.Json.Nodes.JsonArray(0, 0)), "too few points");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(
                        new System.Text.Json.Nodes.JsonArray(0, 0),
                        new System.Text.Json.Nodes.JsonArray(double.NaN, 1),
                        new System.Text.Json.Nodes.JsonArray(1, 1)), "NaN point");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(
                        new System.Text.Json.Nodes.JsonArray(0, 0),
                        new JsonObject { ["x"] = 1, ["y"] = double.PositiveInfinity },
                        new System.Text.Json.Nodes.JsonArray(1, 1)), "+Inf point");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(
                        new System.Text.Json.Nodes.JsonArray(0, 0),
                        new JsonObject { ["x"] = double.NegativeInfinity, ["y"] = 1 },
                        new System.Text.Json.Nodes.JsonArray(1, 1)), "-Inf point");
                    AssertRejects(sp.tool, k, new System.Text.Json.Nodes.JsonArray(
                        new System.Text.Json.Nodes.JsonArray(0, 0),
                        new System.Text.Json.Nodes.JsonArray("bad", 1),
                        new System.Text.Json.Nodes.JsonArray(1, 1)), "string coord");
                }
            }

            // Explicit range & enum checks
            Assert.True(McpHandlerArgs.TryValidateToolArgs("build_tet_quality_model", new JsonObject { ["boreholes"] = 3 }, out _));
            Assert.True(McpHandlerArgs.TryValidateToolArgs("build_tet_quality_model", new JsonObject { ["boreholes"] = 100 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("build_tet_quality_model", new JsonObject { ["boreholes"] = 2 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("build_tet_quality_model", new JsonObject { ["boreholes"] = 101 }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("import_well_schedule", new JsonObject { ["csv"] = new string('a', 2 * 1024 * 1024 + 1) }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("set_dig_mode", new JsonObject { ["mode"] = "invalid" }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("set_language", new JsonObject { ["language"] = "fr" }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("place_machine", new JsonObject { ["x"] = 1, ["y"] = 2, ["kind"] = "truck" }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("generate_rim_well_gallery", new JsonObject { ["totalRateM3PerH"] = double.MaxValue }, out _));
            Assert.False(McpHandlerArgs.TryValidateToolArgs("generate_rim_well_gallery", new JsonObject { ["totalRateM3PerH"] = -1.0 }, out _));
            Assert.True(McpHandlerArgs.TryValidateToolArgs("generate_rim_well_gallery", new JsonObject { ["totalRateM3PerH"] = 0.0 }, out _));
        }

        [Fact]
        public void TryReadInt_RejectsWholeNumberFloatsAndNegativeOverflow()
        {
            // Parsed JSON floats with decimal/exponent pass double equality but throw FormatException in GetValue<int>()
            var parsedDec = JsonNode.Parse("{\"timeSteps\": 12.0}").AsObject();
            Assert.False(McpHandlerArgs.TryValidateToolArgs("solve_groundwater_transient", parsedDec, out string err1));
            Assert.Contains("timeSteps", err1);

            var parsedExp = JsonNode.Parse("{\"wellIndex\": 1e2}").AsObject();
            Assert.False(McpHandlerArgs.TryValidateToolArgs("set_water_pump", parsedExp, out string err2));
            Assert.Contains("wellIndex", err2);

            var progFloat = new JsonObject { ["stepIndex"] = JsonValue.Create(2.0) };
            Assert.False(McpHandlerArgs.TryValidateToolArgs("set_lake_fill_step", progFloat, out string err3));
            Assert.Contains("stepIndex", err3);

            var negOverflow = new JsonObject { ["last"] = JsonValue.Create((long)int.MinValue - 1L) };
            Assert.False(McpHandlerArgs.TryValidateToolArgs("get_dig_log", negOverflow, out string err4));
            Assert.Contains("last", err4);
        }

        [Fact]
        public void NotificationsWithInvalidParams_StaySilent_AndMissingNullMethodNameAreRejected()
        {
            string notif = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\",\"params\":[]}"));
            Assert.Null(notif);

            string missingMethod = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":1}"));
            Assert.Contains("\"error\"", missingMethod);
            Assert.Contains("method", missingMethod);

            string nullMethod = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":null}"));
            Assert.Contains("\"error\"", nullMethod);

            string nullName = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":null}}"));
            Assert.Contains("\"error\"", nullName);
            Assert.Contains("name", nullName);

            string nullParams = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/list\",\"params\":null}"));
            Assert.Contains("\"result\"", nullParams);

            string nullArgs = SyncAsync.Run(() => _server.HandleJsonRpcAsync("{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"get_simulation_state\",\"arguments\":null}}"));
            Assert.Contains("\"result\"", nullArgs);
        }

        [Fact]
        public void PolygonAndFloatBoundaryCases_AreRejected()
        {
            Assert.False(McpHandlerArgs.TryValidateToolArgs("shift_dump_conveyor", new JsonObject { ["offsetM"] = 1e39 }, out string fErr));
            Assert.Contains("offsetM", fErr);

            var polyOverflow = new JsonObject {
                ["toePolygon"] = new JsonArray(
                    new JsonArray(0, 0),
                    new JsonArray(1e39, 0),
                    new JsonArray(1, 1))
            };
            Assert.False(McpHandlerArgs.TryValidateToolArgs("design_certified_slope", polyOverflow, out _));

            var polyShortPoint = new JsonObject {
                ["toePolygon"] = new JsonArray(
                    new JsonArray(0),
                    new JsonArray(1, 0),
                    new JsonArray(1, 1))
            };
            Assert.False(McpHandlerArgs.TryValidateToolArgs("design_certified_slope", polyShortPoint, out _));

            var polyMissingY = new JsonObject {
                ["excZone"] = new JsonArray(
                    new JsonObject { ["x"] = 0, ["y"] = 0 },
                    new JsonObject { ["x"] = 1 },
                    new JsonObject { ["x"] = 1, ["y"] = 1 })
            };
            Assert.False(McpHandlerArgs.TryValidateToolArgs("start_auto_mode", polyMissingY, out _));
        }

        /// <summary> The slider of the app cannot read the constant (int to double in XAML): the window and the coordinator must agree on the default fleet. </summary>
        [Fact]
        public void TheExcavatorSliderStartsAtTheDefaultFleet()
        {
            string xaml = System.IO.File.ReadAllText(System.IO.Path.Combine(ExactCodeAnalyzerTests.RepoRoot(), "demos", "LigniteDesktop", "MainWindow.xaml"));
            var slider = System.Text.RegularExpressions.Regex.Match(xaml, "x:Name=\"AutoExcCountSlider\"[^>]* Value=\"(\\d+)\"");
            Assert.True(slider.Success);
            Assert.Equal(AutoMineCoordinator.DefaultExcavators, int.Parse(slider.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture));
        }

        [Fact]
        public void ValidateToolArgs_AcceptsParsedJsonIntegersForDoubleAndFloatParams()
        {
            var args = JsonNode.Parse("{\"x\": 100, \"y\": 250, \"situation\": \"BS-T\"}").AsObject();
            Assert.True(McpHandlerArgs.TryValidateToolArgs("evaluate_slope_at_point", args, out string err), err);
            Assert.True(McpArgValidation.TryGetFiniteDouble(args, "x", out double x, out err), err);
            Assert.Equal(100.0, x);
            Assert.True(McpArgValidation.TryGetFiniteFloat(args, "y", out float y, out err), err);
            Assert.Equal(250f, y);
        }
    }
}
