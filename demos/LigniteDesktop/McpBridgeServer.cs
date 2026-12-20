using System;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;

namespace LigniteDesktop
{
    public sealed class McpToolResult
    {
        public string Text { get; set; }
        public byte[] PngBytes { get; set; }
        public bool IsError { get; set; }
    }

    /// <summary>
    /// Embedded localhost-only MCP (Model Context Protocol) JSON-RPC 2.0 server over Streamable HTTP
    /// on http://127.0.0.1:5199/mcp so external AI assistants can inspect the pit, query 3D geology,
    /// capture screenshots, and plan/control excavators, conveyors, and spreaders.
    /// </summary>
    public sealed class McpBridgeServer : IDisposable
    {
        public const int DefaultPort = 5199;
        public const int MaxBodyBytes = 1_000_000;
        readonly Func<string, JsonObject, Task<McpToolResult>> _dispatchTool;
        readonly HttpListener _listener = new HttpListener();
        CancellationTokenSource _cts;
        readonly int _port;
        public string EndpointUrl { get; }
        public bool IsListening { get; private set; }

        public McpBridgeServer(Func<string, JsonObject, Task<McpToolResult>> dispatchTool, int port = DefaultPort)
        {
            _dispatchTool = dispatchTool ?? throw new ArgumentNullException(nameof(dispatchTool));
            _port = port;
            EndpointUrl = $"http://127.0.0.1:{port}/";
        }

        public bool TryStart()
        {
            try {
                _listener.Prefixes.Add(EndpointUrl);
                _listener.Prefixes.Add($"http://localhost:{_port}/");
                _listener.Start();
                _cts = new CancellationTokenSource();
                IsListening = true;
                _ = Task.Run(() => AcceptLoopAsync(_cts.Token));
                return true;
            } catch {
                IsListening = false;
                return false;
            }
        }

        async Task AcceptLoopAsync(CancellationToken ct)
        {
            while (!ct.IsCancellationRequested) {
                HttpListenerContext ctx;
                try { ctx = await _listener.GetContextAsync().ConfigureAwait(false); }
                catch { break; }
                _ = Task.Run(() => HandleHttpAsync(ctx), ct);
            }
        }

        async Task HandleHttpAsync(HttpListenerContext ctx)
        {
            try {
                // DNS-rebinding and cross-site guard: the server is for local tools, not for web pages
                string host = ctx.Request.Headers["Host"] ?? "";
                bool hostOk = host == $"127.0.0.1:{_port}" || host == $"localhost:{_port}";
                if (!hostOk || !string.IsNullOrEmpty(ctx.Request.Headers["Origin"])) {
                    ctx.Response.StatusCode = 403;
                    ctx.Response.Close();
                    return;
                }
                if (ctx.Request.HttpMethod == "OPTIONS") {
                    ctx.Response.StatusCode = 204;
                    ctx.Response.Close();
                    return;
                }
                if (ctx.Request.Url?.AbsolutePath == "/health") {
                    await WriteJsonAsync(ctx.Response, 200, "{\"ok\":true,\"protocol\":\"mcp-2025-03-26\"}");
                    return;
                }
                if (ctx.Request.HttpMethod != "POST") {
                    await WriteJsonAsync(ctx.Response, 405, "{\"error\":\"POST JSON-RPC 2.0 to /mcp\"}");
                    return;
                }
                string ctype = ctx.Request.ContentType ?? "";
                if (!ctype.StartsWith("application/json", StringComparison.OrdinalIgnoreCase)) {
                    await WriteJsonAsync(ctx.Response, 415, "{\"error\":\"Content-Type must be application/json\"}");
                    return;
                }
                if (ctx.Request.ContentLength64 > MaxBodyBytes) {
                    await DrainAsync(ctx.Request.InputStream);
                    await WriteJsonAsync(ctx.Response, 413, "{\"error\":\"body too large\"}");
                    return;
                }
                using var sr = new StreamReader(ctx.Request.InputStream, Encoding.UTF8);
                var buf = new char[MaxBodyBytes + 1];
                int got = 0, n;
                while (got < buf.Length && (n = await sr.ReadAsync(buf, got, buf.Length - got)) > 0) got += n;   // chunked bodies have no length up front
                if (got > MaxBodyBytes) {
                    await DrainAsync(ctx.Request.InputStream);
                    await WriteJsonAsync(ctx.Response, 413, "{\"error\":\"body too large\"}");
                    return;
                }
                string body = new string(buf, 0, got);
                string reply = await HandleJsonRpcAsync(body);
                if (string.IsNullOrEmpty(reply)) {
                    ctx.Response.StatusCode = 202;
                    ctx.Response.Close();
                } else {
                    await WriteJsonAsync(ctx.Response, 200, reply);
                }
            } catch (Exception ex) {
                try { await WriteJsonAsync(ctx.Response, 500, JsonSerializer.Serialize(new { error = ex.Message })); } catch { }
            }
        }

        /// <summary> reads and drops what a refused body still sends (bounded), so the client has finished writing when the 413 arrives; answering and closing with unread data resets the connection ("Broken pipe" at the client instead of the 413, seen under load) </summary>
        static async Task DrainAsync(Stream input)
        {
            try {
                var junk = new byte[81920];
                long left = 8L * MaxBodyBytes;
                int n;
                while (left > 0 && (n = await input.ReadAsync(junk, 0, junk.Length).ConfigureAwait(false)) > 0) left -= n;
            } catch (Exception) { /* the client went away: nothing to drain */ }
        }

        static async Task WriteJsonAsync(HttpListenerResponse resp, int status, string json)
        {
            byte[] buf = Encoding.UTF8.GetBytes(json);
            resp.StatusCode = status;
            resp.ContentType = "application/json; charset=utf-8";
            resp.ContentLength64 = buf.Length;
            await resp.OutputStream.WriteAsync(buf, 0, buf.Length);
            resp.Close();
        }

        public async Task<string> HandleJsonRpcAsync(string requestJson)
        {
            JsonNode root;
            try { root = JsonNode.Parse(requestJson); }
            catch (Exception ex) { return RpcError(null, -32700, "Parse error: " + ex.Message); }

            var obj = root as JsonObject;
            if (obj == null) return RpcError(null, -32600, "Invalid Request");

            JsonNode id = obj["id"]?.DeepClone();
            string method = obj["method"]?.GetValue<string>() ?? "";
            var @params = obj["params"] as JsonObject ?? new JsonObject();

            if (method == "notifications/initialized" || id == null && method.StartsWith("notifications/", StringComparison.Ordinal))
                return null;

            switch (method) {
                case "initialize":
                    return RpcResult(id, new JsonObject {
                        ["protocolVersion"] = "2025-03-26",
                        ["capabilities"] = new JsonObject { ["tools"] = new JsonObject() },
                        ["serverInfo"] = new JsonObject { ["name"] = "LigniteDesktop-MCP", ["version"] = "1.0.0" }
                    });

                case "ping":
                    return RpcResult(id, new JsonObject());

                case "tools/list":
                    return RpcResult(id, new JsonObject { ["tools"] = BuildToolSchemas() });

                case "tools/call": {
                    string name = @params["name"]?.GetValue<string>() ?? "";
                    var args = @params["arguments"] as JsonObject ?? new JsonObject();
                    try {
                        var res = await _dispatchTool(name, args);
                        var content = new JsonArray();
                        if (!string.IsNullOrEmpty(res.Text))
                            content.Add(new JsonObject { ["type"] = "text", ["text"] = res.Text });
                        if (res.PngBytes != null && res.PngBytes.Length > 0)
                            content.Add(new JsonObject {
                                ["type"] = "image",
                                ["data"] = Convert.ToBase64String(res.PngBytes),
                                ["mimeType"] = "image/png"
                            });
                        return RpcResult(id, new JsonObject {
                            ["content"] = content,
                            ["isError"] = res.IsError
                        });
                    } catch (Exception ex) {
                        return RpcResult(id, new JsonObject {
                            ["content"] = new JsonArray { new JsonObject { ["type"] = "text", ["text"] = ex.Message } },
                            ["isError"] = true
                        });
                    }
                }

                default:
                    return RpcError(id, -32601, $"Method not found: {method}");
            }
        }

        static JsonArray BuildToolSchemas()
        {
            JsonObject Schema(JsonObject props, params string[] req)
            {
                var reqArr = new JsonArray();
                foreach (var r in req) reqArr.Add(r);
                return new JsonObject { ["type"] = "object", ["properties"] = props, ["required"] = reqArr };
            }
            JsonObject Tool(string name, string desc, JsonObject schema) =>
                new JsonObject { ["name"] = name, ["description"] = desc, ["inputSchema"] = schema };

            return new JsonArray {
                Tool("get_simulation_state", "Get loaded DGM bounds, ZRef, machine poses, conveyor throughput, and excavated/dumped material volumes.", Schema(new JsonObject())),
                Tool("load_hambach", "Load the Hambach 1 m DGM region (km: 6, 10, or 20) and its cached NRW aerial + CC0 material textures.",
                    Schema(new JsonObject {
                        ["km"] = new JsonObject { ["type"] = "integer", ["default"] = 6 }
                    })),
                Tool("sample_terrain_and_geology", "Sample elevation, slope, 3D tilted horizon depth, and predicted material class over a grid.",
                    Schema(new JsonObject {
                        ["x0"] = new JsonObject { ["type"] = "number" },
                        ["y0"] = new JsonObject { ["type"] = "number" },
                        ["x1"] = new JsonObject { ["type"] = "number" },
                        ["y1"] = new JsonObject { ["type"] = "number" },
                        ["stepM"] = new JsonObject { ["type"] = "number", ["default"] = 200 }
                    }, "x0", "y0", "x1", "y1")),
                Tool("set_view_mode", "Switch DX11 shader view mode (0=strata, 1=deposit/seam-depth+synthetic Erftsprung, 2=20m contours, 3=cut/fill difference to the original DGM, 4=slope angle classes) and/or toggle aerial photo, material textures, aerial-derived materials, and OSM boundary clip.",
                    Schema(new JsonObject {
                        ["mode"] = new JsonObject { ["type"] = "integer", ["minimum"] = 0, ["maximum"] = 4 },
                        ["texturesEnabled"] = new JsonObject { ["type"] = "boolean" },
                        ["orthoPhotoEnabled"] = new JsonObject { ["type"] = "boolean" },
                        ["materialsEnabled"] = new JsonObject { ["type"] = "boolean" },
                        ["aerialDerivedMaterials"] = new JsonObject { ["type"] = "boolean" },
                        ["clipToOsm"] = new JsonObject { ["type"] = "boolean" }
                    })),
                Tool("set_camera", "Set camera preset (overview, pit, excavator, top, bagger1, bagger2, absetzer1, bandverteiler, deepest_pit) or explicit target/orbit.",
                    Schema(new JsonObject {
                        ["preset"] = new JsonObject { ["type"] = "string" },
                        ["targetX"] = new JsonObject { ["type"] = "number" },
                        ["targetY"] = new JsonObject { ["type"] = "number" },
                        ["targetZ"] = new JsonObject { ["type"] = "number" },
                        ["orbitDist"] = new JsonObject { ["type"] = "number" }
                    })),
                Tool("set_dig_mode", "Choose how excavator cuts edit the ground: 'exact' (default: exact Boolean difference of the terrain chunk solids and the wheel's reach envelope; a cut that would leave ground overhanging it is refused) or 'grid' (lowers the 1 m height grid).",
                    Schema(new JsonObject { ["mode"] = new JsonObject { ["type"] = "string", ["enum"] = new JsonArray { "exact", "grid" } } }, "mode")),
                Tool("get_dig_log", "The last cuts with mode, fall-back reason, time, triangles and removed volumes (exact Boolean, analytic sweep, grid), plus the running totals.",
                    Schema(new JsonObject { ["last"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["default"] = 50 } })),
                Tool("set_visual_options", "Toggle terrain AO/self-shadows and 3D UV-atlas cut faces, optionally maximize the window or set the time scale (for repeatable frame-time measurements with get_perf_trace).",
                    Schema(new JsonObject {
                        ["terrainShadowsAndAo"] = new JsonObject { ["type"] = "boolean" },
                        ["showExactCutAtlas"] = new JsonObject { ["type"] = "boolean" },
                        ["maximize"] = new JsonObject { ["type"] = "boolean" },
                        ["timeScale"] = new JsonObject { ["type"] = "number", ["minimum"] = 1, ["maximum"] = 3000 }
                    })),
                Tool("set_language", "Switch the LigniteDesktop UI language live between English ('en') and German ('de').",
                    Schema(new JsonObject { ["language"] = new JsonObject { ["type"] = "string", ["enum"] = new JsonArray { "en", "de" } } }, "language")),
                Tool("set_visual_options", "Toggle terrain AO/self-shadows and 3D UV-atlas cut faces, optionally maximize the window, set time scale, or reset the rolling frame-time window.",
                    Schema(new JsonObject {
                        ["terrainShadowsAndAo"] = new JsonObject { ["type"] = "boolean" },
                        ["showExactCutAtlas"] = new JsonObject { ["type"] = "boolean" },
                        ["maximize"] = new JsonObject { ["type"] = "boolean" },
                        ["timeScale"] = new JsonObject { ["type"] = "number", ["minimum"] = 1, ["maximum"] = 3000 },
                        ["resetFrameStats"] = new JsonObject { ["type"] = "boolean" }
                    })),
                Tool("start_auto_mode", "Plan and start multi-excavator & multi-spreader operation (optionally inside excZone/dumpZone polygons).",
                    Schema(new JsonObject {
                        ["excavators"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 4, ["default"] = 3 },
                        ["spreaders"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 3, ["default"] = 3 },
                        ["excZone"] = new JsonObject { ["type"] = "array" },
                        ["dumpZone"] = new JsonObject { ["type"] = "array" }
                    })),
                Tool("stop_simulation", "Stop active Auto-Mode or excavator movement.", Schema(new JsonObject())),
                Tool("shift_dump_conveyor", "Shift the dump bench conveyor laterally (Bandruecken) by offsetM metres.",
                    Schema(new JsonObject { ["offsetM"] = new JsonObject { ["type"] = "number", ["default"] = -30 } })),
                Tool("place_machine", "Place or relocate an excavator ('excavator') or spreader ('spreader') and its contour-aligned bench conveyor at (x, y) metres.",
                    Schema(new JsonObject {
                        ["kind"] = new JsonObject { ["type"] = "string", ["enum"] = new JsonArray { "excavator", "spreader" } },
                        ["x"] = new JsonObject { ["type"] = "number" },
                        ["y"] = new JsonObject { ["type"] = "number" },
                        ["mode"] = new JsonObject { ["type"] = "string", ["enum"] = new JsonArray { "low", "high", "fan" } }
                    }, "kind", "x", "y")),
                Tool("optimize_mining_plan", "Run Monte Carlo + seam-aligned slice optimization to maximize coal recovery and report P10/P50/P90 of a sensitivity study (assumed +/-6 m seam shift, not a calibrated uncertainty).",
                    Schema(new JsonObject {
                        ["excavators"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 4, ["default"] = 3 },
                        ["spreaders"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 3, ["default"] = 3 },
                        ["rollouts"] = new JsonObject { ["type"] = "integer", ["minimum"] = 10, ["maximum"] = 300, ["default"] = 80 },
                        ["apply"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    })),
                Tool("list_plans", "List the saved mine plans (versioned JSON files in the user plan folder).", Schema(new JsonObject())),
                Tool("save_plan", "Save a plan under a name: the object in 'plan' (schemaVersion 1, see load_plan output) or, without it, the current UI state. In water.wells: name, x, y, depthM (1..1000, metadata/overlay only), screenTopM, screenBottomM, qM3PerH (0..20000), startDay (-36500..36500). In water.pumps: name, capacityM3PerH (0..20000), enabled, wellIndex (-1=sump, >=0 caps that well at min(qM3PerH, sum(enabled capacity))).",
                    Schema(new JsonObject { ["name"] = new JsonObject { ["type"] = "string" }, ["plan"] = new JsonObject { ["type"] = "object" } }, "name")),
                Tool("load_plan", "Load a saved plan, return its JSON and (apply=true, default) set the UI to it.",
                    Schema(new JsonObject { ["name"] = new JsonObject { ["type"] = "string" }, ["apply"] = new JsonObject { ["type"] = "boolean", ["default"] = true } }, "name")),
                Tool("evaluate_plan", "Run a plan (by name or inline 'plan') headless on a copy of the terrain with a fixed step; returns metrics (volumes, stripping ratio, excavator utilization, belt queue, terrain fingerprint; with a 'water' section [wells: name, x, y, depthM/screenTopM/screenBottomM metadata, qM3PerH, startDay; pumps: name, capacityM3PerH, enabled, wellIndex where >=0 caps well at min(qM3PerH, sum(enabled capacity)) and -1 is pit sump] also the pit water balance, well/pump volumes and energy, drawdown and the 1 m permit line; the water results are a NON-CERTIFIED / synthetic demo estimate only). Same plan, same terrain, same result. Optional 'timeModel' (shifts, service, overhaul, failures, weather, run-up; assumed values) and 'production' (coalMtPerYear, coalDensityTPerM3, overburdenM3PerTonne: an annual plan that sets the demand factor) add fleetOee, productionUtilisation and productionFeasible to the metrics.",
                    Schema(new JsonObject { ["name"] = new JsonObject { ["type"] = "string" }, ["plan"] = new JsonObject { ["type"] = "object" }, ["steps"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 43200 }, ["showOverlay"] = new JsonObject { ["type"] = "boolean", ["default"] = true } })),
                Tool("compare_terrain_epoch", "Compare the loaded terrain with the older Copernicus DEM GLO-30 surface model (flights 2011 to 2015, downloaded at run time on first use, about 30 MB): gross cut and fill per year above a height threshold, on a 30 m grid. NON-CERTIFIED estimate. The result carries the data provider's attribution and disclaimer.",
                    Schema(new JsonObject { ["thresholdM"] = new JsonObject { ["type"] = "number", ["default"] = 8 }, ["cellM"] = new JsonObject { ["type"] = "number", ["default"] = 30 }, ["intervalYears"] = new JsonObject { ["type"] = "number", ["default"] = 10.4 } })),
                Tool("clear_water_overlay", "Remove the drawdown permit line and the wells drawn on the terrain by the last evaluate_plan of a plan with a water section.", Schema(new JsonObject())),
                Tool("set_water_well", "Add, update, move, or delete an individual dewatering well without replacing the full mine plan JSON.",
                    Schema(new JsonObject {
                        ["action"] = new JsonObject { ["type"] = "string", ["default"] = "add" },
                        ["index"] = new JsonObject { ["type"] = "integer" },
                        ["name"] = new JsonObject { ["type"] = "string" },
                        ["x"] = new JsonObject { ["type"] = "number" },
                        ["y"] = new JsonObject { ["type"] = "number" },
                        ["depthM"] = new JsonObject { ["type"] = "number" },
                        ["screenTopM"] = new JsonObject { ["type"] = "number" },
                        ["screenBottomM"] = new JsonObject { ["type"] = "number" },
                        ["qM3PerH"] = new JsonObject { ["type"] = "number" },
                        ["startDay"] = new JsonObject { ["type"] = "number" }
                    }, "action")),
                Tool("set_water_pump", "Add, update, or delete an individual pump and assign its capacity and on/off state to a well (-1 for pit sump).",
                    Schema(new JsonObject {
                        ["action"] = new JsonObject { ["type"] = "string", ["default"] = "add" },
                        ["index"] = new JsonObject { ["type"] = "integer" },
                        ["name"] = new JsonObject { ["type"] = "string" },
                        ["capacityM3PerH"] = new JsonObject { ["type"] = "number" },
                        ["enabled"] = new JsonObject { ["type"] = "boolean" },
                        ["wellIndex"] = new JsonObject { ["type"] = "integer" }
                    }, "action")),
                Tool("set_section_overlay", "Toggle the vertical geological section curtain (and cyan NON-CERTIFIED / synthetic Darcy phreatic ribbon) and choose quality field/position without rebuilding the tet mesh.",
                    Schema(new JsonObject {
                        ["show"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["field"] = new JsonObject { ["type"] = "string" },
                        ["alongY"] = new JsonObject { ["type"] = "boolean" },
                        ["posPct"] = new JsonObject { ["type"] = "number", ["minimum"] = 0, ["maximum"] = 100 }
                    })),
                Tool("evaluate_mine_lifecycle", "Evaluate multi-period extraction sequencing & stripping ratio, toy linear drawdown subsidence (without a geotechnical reference), and synthetic post-mining pit lake refilling (NON-CERTIFIED / synthetic demo estimate only).",
                    Schema(new JsonObject {
                        ["periods"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 60, ["default"] = 10 },
                        ["periodDays"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 3650, ["default"] = 180 },
                        ["lakeRecoveryYears"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 200, ["default"] = 80 },
                        ["riverFeedM3PerYear"] = new JsonObject { ["type"] = "number", ["default"] = 0 },
                        ["skeletalStorageCoeff"] = new JsonObject { ["type"] = "number", ["default"] = 0.0015 }
                    })),
                Tool("set_lifecycle_overlay", "Toggle the 3D post-mining pit lake water surface (at year 0..80), engineered shore backfill (Verkippung), and groundwater subsidence contour heatmap (NON-CERTIFIED / synthetic demo estimate only; the subsidence is a toy linear model).",
                    Schema(new JsonObject {
                        ["showPitLake"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["showBackfill"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["lakeYear"] = new JsonObject { ["type"] = "integer", ["minimum"] = 0, ["maximum"] = 80, ["default"] = 40 },
                        ["showSubsidence"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    })),
                Tool("solve_groundwater_darcy", "Solve 3D steady-state Darcy groundwater flow on the tetrahedralized layered aquifer (SparseCholesky + pit seepage face + Step 1 well sinks), build water-table and drawdown surfaces, and update the Water panel pit water level (NON-CERTIFIED / synthetic demo estimate only).",
                    Schema(new JsonObject {
                        ["kSandMps"] = new JsonObject { ["type"] = "number", ["default"] = 2e-4 },
                        ["kClayMps"] = new JsonObject { ["type"] = "number", ["default"] = 1e-7 },
                        ["kCoalMps"] = new JsonObject { ["type"] = "number", ["default"] = 5e-6 },
                        ["showWaterTable"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["showDrawdownMap"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    })),
                Tool("solve_groundwater_transient", "Solve transient 3D Darcy flow (backward Euler + lumped storage + synthetic Erftsprung fault barrier + recharge + pump curve + time-dependent well starts; NON-CERTIFIED / synthetic demo estimate only).",
                    Schema(new JsonObject {
                        ["totalDays"] = new JsonObject { ["type"] = "number", ["default"] = 365 },
                        ["timeSteps"] = new JsonObject { ["type"] = "integer", ["minimum"] = 2, ["maximum"] = 60, ["default"] = 12 },
                        ["kSandMps"] = new JsonObject { ["type"] = "number", ["default"] = 2e-4 },
                        ["kClayMps"] = new JsonObject { ["type"] = "number", ["default"] = 1e-7 },
                        ["kCoalMps"] = new JsonObject { ["type"] = "number", ["default"] = 5e-6 },
                        ["useFaultBarrier"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["usePumpCurve"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["post2030Rebound"] = new JsonObject { ["type"] = "boolean", ["default"] = false },
                        ["showWaterTable"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["showDrawdownMap"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    })),
                Tool("load_nrw_gauges", "Download/load official NRW OpenHygrisC groundwater monitoring gauges (dl-de/zero-2.0) in the loaded terrain block, render 3D pins, and report Darcy residuals.", Schema(new JsonObject())),
                Tool("generate_rim_well_gallery", "Place distributed replacement dewatering wells along the OSM Tagebau Hambach outline.", Schema(new JsonObject {
                    ["wellCount"] = new JsonObject { ["type"] = "integer", ["default"] = 20 },
                    ["totalRateM3PerH"] = new JsonObject { ["type"] = "number", ["default"] = 28000 }
                })),
                Tool("run_groundwater_sweep", "Run a 7-scenario hydrogeological sensitivity sweep (K_sand, K_clay, Erftsprung fault, shallow infiltration rim, post-2030 pumping) against loaded NRW gauges (NON-CERTIFIED / synthetic demo estimate only).", Schema(new JsonObject())),
                Tool("evaluate_hydro_economics", "Compute indicative multi-phase pumping energy (GWh/yr), electricity cost band (0.10-0.20 EUR/kWh), Post-2030 transition rebound, and Rhine pipeline lake-filling cost directly from solved 3D stratified Darcy heads. NON-CERTIFIED.",
                    Schema(new JsonObject {
                        ["electricityEurPerKWh"] = new JsonObject { ["type"] = "number", ["default"] = 0.14 },
                        ["rhineFeeEurPerM3"] = new JsonObject { ["type"] = "number", ["default"] = 0.08 },
                        ["erftaueMm3PerYr"] = new JsonObject { ["type"] = "number", ["default"] = 90.0 },
                        ["erftaueLiftM"] = new JsonObject { ["type"] = "number", ["default"] = 45.0 },
                        ["pitLakeTargetZ"] = new JsonObject { ["type"] = "number", ["default"] = 65.0 }
                    })),
                Tool("run_coupled_lake_filling", "Simulate coupled multi-decade pit-lake filling with rising hydrostatic backpressure on submerged pit nodes, after-care dewatering ramp-down, power cost, and coupled 3D slope stability Fs(t). NON-CERTIFIED.",
                    Schema(new JsonObject {
                        ["targetLakeZ"] = new JsonObject { ["type"] = "number", ["default"] = 65.0 },
                        ["rhineInflowMm3PerYr"] = new JsonObject { ["type"] = "number", ["default"] = 100.0 },
                        ["totalYears"] = new JsonObject { ["type"] = "number", ["default"] = 40.0 },
                        ["timeSteps"] = new JsonObject { ["type"] = "integer", ["default"] = 16 },
                        ["electricityEurPerKWh"] = new JsonObject { ["type"] = "number", ["default"] = 0.14 },
                        ["rhineFeeEurPerM3"] = new JsonObject { ["type"] = "number", ["default"] = 0.08 }
                    })),
                Tool("rank_well_dispatch", "Compute exact linearized 3D FEM marginal sensitivity for every active dewatering well (pit-seepage prevented per kWh) to rank wells into Essential, Flexible (EPEX shift), and Curtail/Retire tiers. NON-CERTIFIED.",
                    Schema(new JsonObject {
                        ["electricityEurPerKWh"] = new JsonObject { ["type"] = "number", ["default"] = 0.14 }
                    })),
                Tool("apply_optimal_dispatch", "Run full nonlinear 3D stratified Darcy, 80-gauge RMSE, and 3D slope stability A/B verification of curtailing the lowest-efficiency fraction of dewatering wells (default bottom 20%), optionally applying curtailment to live pumps. NON-CERTIFIED.",
                    Schema(new JsonObject {
                        ["curtailFraction"] = new JsonObject { ["type"] = "number", ["default"] = 0.20 },
                        ["applyToPumps"] = new JsonObject { ["type"] = "boolean", ["default"] = false },
                        ["electricityEurPerKWh"] = new JsonObject { ["type"] = "number", ["default"] = 0.14 }
                    })),
                Tool("set_lake_fill_step", "Scrub the 3D viewport (pit lake surface + 3D shore backfill + 3D Darcy water table) to a specific step index from the last Coupled Lake Fill (40 yr) run.",
                    Schema(new JsonObject {
                        ["stepIndex"] = new JsonObject { ["type"] = "integer", ["default"] = 16 },
                        ["showBackfill"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    })),
                Tool("simulate_sulfate_transport", "Simulate 40-year sulfate (SO4) and iron (Fe) leaching from spoil dumps into the filling pit lake, Rhine dilution, EU 250 mg/L benchmark, and indicative lime neutralization cost. NON-CERTIFIED.",
                    Schema(new JsonObject {
                        ["rhineSulfateMgPerL"] = new JsonObject { ["type"] = "number", ["default"] = 60.0 },
                        ["spoilSeepSulfateMgPerL"] = new JsonObject { ["type"] = "number", ["default"] = 1400.0 }
                    })),
                Tool("optimize_epex_dispatch", "Optimize 24-hour pumping across a German wind+solar EPEX Spot hourly tariff curve using the 3D FEM well-dispatch tiers (Essential flat 24/7, Flexible shifted out of 6 peak hours with 100% volume conserved, Curtail peak-shaved). NON-CERTIFIED.",
                    Schema(new JsonObject {
                        ["meanTariffEurPerKWh"] = new JsonObject { ["type"] = "number", ["default"] = 0.14 }
                    })),
                Tool("export_well_schedule", "Export active dewatering wells to portable CSV (UTM32 + local coords) and a standard MODFLOW .wel stress-period package.",
                    Schema(new JsonObject {
                        ["format"] = new JsonObject { ["type"] = "string", ["default"] = "both" }
                    })),
                Tool("import_well_schedule", "Import dewatering wells and pumps from CSV text (local_x/local_y or UTM32 easting/northing, depth, screens, q_m3_per_h) into the live water model.",
                    Schema(new JsonObject {
                        ["csv"] = new JsonObject { ["type"] = "string" }
                    }, "csv")),
                Tool("inspect_nrw_gauge", "Inspect the nearest loaded NRW OpenHygrisC piezometer pin to (x, y) (or by station name) plus any co-located multi-storey wells (e.g. Schloss Paffendorf Stw 1/5/6).",
                    Schema(new JsonObject {
                        ["x"] = new JsonObject { ["type"] = "number" },
                        ["y"] = new JsonObject { ["type"] = "number" },
                        ["name"] = new JsonObject { ["type"] = "string" }
                    })),
                Tool("scan_surface", "Point cloud to surface: simulate a drone scan of the current ground in real UTM coordinates (or read a thinned NRW laser-scan file made by demos/LigniteDesktop/tools/lidar_ground_points.py), then run the surface paths on it (wrap = closed alpha wrap solid on a datum base, dual = 2.5D dual contouring from the points, greedy = Garland-Heckbert TIN, gridtin = error-bounded constrained Delaunay TIN) and compare each volume above the datum with an independent volume of the ground. Returns triangles, seconds, volume, volume vs reference, vertical error against the points, and the area of cells without scan points. With a file the reference is the grid of the scan points themselves (referenceKind says so): the ratios then check the paths against each other, they do not validate against the ground. Stops on stop_simulation. NON-CERTIFIED. At most 250,000 cells (sizeM / cellM squared).",
                    Schema(new JsonObject {
                        ["sizeM"] = new JsonObject { ["type"] = "number", ["default"] = 256 },
                        ["cellM"] = new JsonObject { ["type"] = "number", ["default"] = 4 },
                        ["centreX"] = new JsonObject { ["type"] = "number" },
                        ["centreY"] = new JsonObject { ["type"] = "number" },
                        ["noiseM"] = new JsonObject { ["type"] = "number", ["default"] = 0.05 },
                        ["seed"] = new JsonObject { ["type"] = "integer", ["default"] = 1 },
                        ["paths"] = new JsonObject { ["type"] = "array", ["items"] = new JsonObject { ["type"] = "string" } },
                        ["file"] = new JsonObject { ["type"] = "string" },
                        ["nrwLidar"] = new JsonObject { ["type"] = "boolean", ["default"] = false },
                        ["windowEasting"] = new JsonObject { ["type"] = "number" },
                        ["windowNorthing"] = new JsonObject { ["type"] = "number" }
                    })),
                Tool("reconcile_survey", "Survey reconciliation: compare the as-mined ground (exact chunk solids) with the planned strips (nominal floors of every applied cut) by two exact Boolean differences per chunk. Returns over-excavation (plan stays, survey gone) and under-excavation (survey above plan) in m3, cumulative and for the period since the previous call, per 6 m bench band, with failures. Needs cuts (run Auto Mode first).",
                    Schema(new JsonObject())),
                Tool("build_tet_quality_model", "Tetrahedralize the coal seam, subtract the current pit via exact boolean, interpolate procedural boreholes, report synthetic demo tonnes by quality class (1.3 t/m3 in-bank, NON-CERTIFIED / synthetic, not a resource estimate), and overlay the field on the section view. field: Lithology, CalorificValue, AshPercent, SulphurPercent, QualityClass.",
                    Schema(new JsonObject {
                        ["seed"] = new JsonObject { ["type"] = "integer", ["default"] = 42 },
                        ["boreholes"] = new JsonObject { ["type"] = "integer", ["minimum"] = 3, ["maximum"] = 100, ["default"] = 16 },
                        ["field"] = new JsonObject { ["type"] = "string", ["default"] = "QualityClass" },
                        ["showSection"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["sectionAlongY"] = new JsonObject { ["type"] = "boolean" },
                        ["sectionPosPct"] = new JsonObject { ["type"] = "number", ["minimum"] = 0, ["maximum"] = 100 }
                    })),
                Tool("evaluate_slope_stability", "Evaluate 3D limit equilibrium on columns (Hovland, Simplified Janbu with the Janbu 1973 f0 correction, Simplified Bishop with DIN 1054 / EC7 GEO-3 utilization) and 3D FEM strength reduction coupled with Darcy pore pressures (NON-CERTIFIED / synthetic engineering demo only).",
                    Schema(new JsonObject {
                        ["situation"] = new JsonObject { ["type"] = "string", ["default"] = "Transient_BS_T" },
                        ["showSlipSurface"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    })),
                Tool("evaluate_slope_at_point", "Evaluate 3D limit equilibrium & focused FEM SSR centered at clicked/specified (x, y) terrain coordinates along the local steepest-descent azimuth (NON-CERTIFIED / synthetic engineering demo only).",
                    Schema(new JsonObject {
                        ["x"] = new JsonObject { ["type"] = "number" },
                        ["y"] = new JsonObject { ["type"] = "number" },
                        ["situation"] = new JsonObject { ["type"] = "string", ["default"] = "Transient_BS_T" },
                        ["showSlipSurface"] = new JsonObject { ["type"] = "boolean", ["default"] = true }
                    }, new[] { "x", "y" })),
                Tool("evaluate_coupled_schedule", "Run coupled multi-period excavation deepening + 3D Darcy dewatering (filtering wells by StartDay) + Bishop/GEO-3 slope stability + toy subsidence per period (NON-CERTIFIED / synthetic engineering demo only).",
                    Schema(new JsonObject {
                        ["periods"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 12, ["default"] = 4 },
                        ["periodDays"] = new JsonObject { ["type"] = "number", ["minimum"] = 1, ["maximum"] = 730, ["default"] = 90 },
                        ["situation"] = new JsonObject { ["type"] = "string", ["default"] = "Transient_BS_T" }
                    })),
                Tool("compare_plans", "Deterministically compare two mine plans (saved plan names or inline plan JSON; defaults planB to current UI state) and report coal, overburden, water energy, and Bishop Fs KPI deltas (NON-CERTIFIED / synthetic demo KPIs).",
                    Schema(new JsonObject {
                        ["planAName"] = new JsonObject { ["type"] = "string" },
                        ["planBName"] = new JsonObject { ["type"] = "string" },
                        ["planA"] = new JsonObject { ["type"] = "object" },
                        ["planB"] = new JsonObject { ["type"] = "object" }
                    })),
                Tool("design_certified_slope", "Build a geometry-certified open-pit cut (single or multi-bench with berms and optional R1 haul ramp) or spoil fill shell using TerrainGridTin, TerrainSlopeDesign, TerrainCellVolumes (3D stratum bands), and TerrainSafetyLines, optionally applying it to the 1 m DEM. " + DemoLabels.CertifiedSlopeScopeEn,
                    Schema(new JsonObject {
                        ["isCut"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["auto"] = new JsonObject { ["type"] = "boolean", ["default"] = false, ["description"] = "Mixed platform (Directions.Auto): cut where the ground is above the toe level, fill where below; single stage; default toe offset 0." },
                        ["toePolygon"] = new JsonObject { ["type"] = "array" },
                        ["faceSlopeDeg"] = new JsonObject { ["type"] = "number", ["minimum"] = 10, ["maximum"] = 70, ["default"] = 38 },
                        ["toeElevationZ"] = new JsonObject { ["type"] = "number" },
                        ["toeElevationOffsetM"] = new JsonObject { ["type"] = "number" },
                        ["benchHeightM"] = new JsonObject { ["type"] = "number", ["minimum"] = 0, ["maximum"] = 200, ["default"] = 40 },
                        ["bermWidthM"] = new JsonObject { ["type"] = "number", ["minimum"] = 0, ["maximum"] = 150, ["default"] = 35 },
                        ["includeRamp"] = new JsonObject { ["type"] = "boolean", ["default"] = false },
                        ["rampGradePct"] = new JsonObject { ["type"] = "number", ["minimum"] = 2, ["maximum"] = 20, ["default"] = 8 },
                        ["safetyDistanceM"] = new JsonObject { ["type"] = "number", ["minimum"] = 0, ["maximum"] = 250, ["default"] = 25 },
                        ["applyToTerrain"] = new JsonObject { ["type"] = "boolean", ["default"] = false }
                    })),
                Tool("undo_terrain_edit", "Undo the latest baked certified design (apply_to_terrain / Apply to terrain): puts back the cells it wrote and its volumes.", Schema(new JsonObject())),
                Tool("clear_certified_slope", "Clear the certified TerrainSlopeDesign 3D overlay, catch lines, and crest safety lines.", Schema(new JsonObject())),
                Tool("take_over_excavator", "Take manual ego control of an excavator in the active fleet (switches camera to cab, chase, or orbit; enforces all mine invariants).",
                    Schema(new JsonObject {
                        ["unitId"] = new JsonObject { ["type"] = "string", ["default"] = "Bagger_1" },
                        ["camera"] = new JsonObject { ["type"] = "string", ["default"] = "cab" }
                    })),
                Tool("release_excavator", "Release manual ego control back to Auto Mode without teleporting (routes to nearest reachable station or enters Blocked).", Schema(new JsonObject())),
                Tool("get_perf_trace", "Return live FPS, per-phase render/Present/tick/CutAtlas/worker millisecond percentiles (p50/p95/max), recent frame spikes, and recent Ego Mode input/step trace entries.", Schema(new JsonObject())),
                Tool("capture_viewport_png", "Capture the live DirectX 11 3D viewport as a PNG image.", Schema(new JsonObject()))
            };
        }

        static string RpcResult(JsonNode id, JsonObject result) =>
            new JsonObject { ["jsonrpc"] = "2.0", ["id"] = id, ["result"] = result }.ToJsonString();

        static string RpcError(JsonNode id, int code, string message) =>
            new JsonObject {
                ["jsonrpc"] = "2.0",
                ["id"] = id,
                ["error"] = new JsonObject { ["code"] = code, ["message"] = message }
            }.ToJsonString();

        public void Dispose()
        {
            try { _cts?.Cancel(); } catch { }
            try { _listener.Stop(); _listener.Close(); } catch { }
        }
    }
}
