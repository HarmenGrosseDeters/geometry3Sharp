using System;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Numerics;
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
            if (!McpArgValidation.TryGetString(obj, "method", out string method, out string methodErr))
                return RpcError(id, -32600, "Invalid Request: " + methodErr);

            if (method == "notifications/initialized" || id == null && method.StartsWith("notifications/", StringComparison.Ordinal))
                return null;

            if (obj["params"] != null && obj["params"] is not JsonObject)
                return RpcError(id, -32602, "Invalid params: 'params' must be a JSON object.");
            var @params = obj["params"] as JsonObject ?? new JsonObject();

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
                    if (!McpArgValidation.TryGetString(@params, "name", out string name, out string nameErr))
                        return RpcError(id, -32602, "Invalid params: " + nameErr);
                    if (@params["arguments"] != null && @params["arguments"] is not JsonObject)
                        return RpcError(id, -32602, "Invalid params: 'arguments' must be a JSON object.");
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
                        ["excavators"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 4, ["default"] = AutoMineCoordinator.DefaultExcavators },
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
                        ["excavators"] = new JsonObject { ["type"] = "integer", ["minimum"] = 1, ["maximum"] = 4, ["default"] = AutoMineCoordinator.DefaultExcavators },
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
                Tool("evaluate_earthworks_slice", "NON-CERTIFIED / synthetic geology vertical slice: compute rule-based DesignSurface (strictly from E0, never E2), PushbackScheduler phases, optional E0->E2 SurfaceChangeRadar & CutVolumeIoU, and upload translucent 3D overlays.",
                    Schema(new JsonObject {
                        ["cellM"] = new JsonObject { ["type"] = "number", ["default"] = 50.0, ["minimum"] = 10.0, ["maximum"] = 500.0 },
                        ["benchHeightM"] = new JsonObject { ["type"] = "number", ["default"] = 25.0, ["minimum"] = 5.0, ["maximum"] = 50.0 },
                        ["benchCount"] = new JsonObject { ["type"] = "integer", ["default"] = 3, ["minimum"] = 1, ["maximum"] = 10 },
                        ["batterDeg"] = new JsonObject { ["type"] = "number", ["default"] = 26.0, ["minimum"] = 10.0, ["maximum"] = 70.0 },
                        ["bermWidthM"] = new JsonObject { ["type"] = "number", ["default"] = 0.0, ["minimum"] = 0.0 },
                        ["finalWallBermM"] = new JsonObject { ["type"] = "number", ["default"] = 0.0, ["minimum"] = 0.0 },
                        ["miningDirectionDeg"] = new JsonObject { ["type"] = "number", ["default"] = 0.0 },
                        ["floorZ"] = new JsonObject { ["type"] = "number" },
                        ["periodCutBudgetM3"] = new JsonObject { ["type"] = "number", ["default"] = 0.0, ["minimum"] = 0.0 },
                        ["noiseBandM"] = new JsonObject { ["type"] = "number", ["default"] = 0.7, ["minimum"] = 0.0 },
                        ["vegThresholdM"] = new JsonObject { ["type"] = "number", ["default"] = 2.0, ["minimum"] = 0.1 },
                        ["useCopernicusComparison"] = new JsonObject { ["type"] = "boolean", ["default"] = false, ["description"] = "Use the older Copernicus surface as E0 and the loaded terrain as E2: design and pushbacks start from the older surface, ground dug since then is cut." },
                        ["showDesignSurface"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["showPushbackPhases"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["showRadarOverlay"] = new JsonObject { ["type"] = "boolean", ["default"] = true },
                        ["overlayMode"] = new JsonObject { ["type"] = "string", ["default"] = "PlannedVsActual" }
                    })),
                Tool("set_earthworks_overlay", "Toggle NON-CERTIFIED earthworks vertical-slice 3D overlays (DesignSurface, PushbackPhases, SurfaceChangeRadar) and switch radar colour mode (ChangeClass, SignedDelta, PlannedVsActual).",
                    Schema(new JsonObject {
                        ["showDesignSurface"] = new JsonObject { ["type"] = "boolean" },
                        ["showPushbackPhases"] = new JsonObject { ["type"] = "boolean" },
                        ["showRadarOverlay"] = new JsonObject { ["type"] = "boolean" },
                        ["overlayMode"] = new JsonObject { ["type"] = "string" }
                    })),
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

    /// <summary>
    /// Strict JSON argument readers for LigniteDesktop MCP handlers (#3145).
    /// Rejects missing required keys, wrong JSON types, NaN/±Infinity (numeric or string),
    /// double-to-float overflow, and fractional/out-of-range integers before any state mutation.
    /// </summary>
    public static class McpArgValidation
    {
        public static bool TryGetFiniteDouble(JsonObject args, string key, out double value, out string error)
        {
            value = 0.0;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null) {
                error = $"Parameter '{key}' is required and must be a finite number.";
                return false;
            }
            return TryReadFiniteDouble(node, key, out value, out error);
        }

        public static bool TryGetOptionalFiniteDouble(JsonObject args, string key, double defaultValue, out double value, out string error)
        {
            value = defaultValue;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            return TryReadFiniteDouble(node, key, out value, out error);
        }

        public static bool TryGetNullableFiniteDouble(JsonObject args, string key, out double? value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (!TryReadFiniteDouble(node, key, out double d, out error))
                return false;
            value = d;
            return true;
        }

        public static bool TryGetFiniteFloat(JsonObject args, string key, out float value, out string error)
        {
            value = 0f;
            if (!TryGetFiniteDouble(args, key, out double d, out error))
                return false;
            float f = (float)d;
            if (!float.IsFinite(f)) {
                error = $"Parameter '{key}' overflows 32-bit float range (must be finite).";
                return false;
            }
            value = f;
            return true;
        }

        public static bool TryGetOptionalFiniteFloat(JsonObject args, string key, float defaultValue, out float value, out string error)
        {
            value = defaultValue;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (!TryReadFiniteDouble(node, key, out double d, out error))
                return false;
            float f = (float)d;
            if (!float.IsFinite(f)) {
                error = $"Parameter '{key}' overflows 32-bit float range (must be finite).";
                return false;
            }
            value = f;
            return true;
        }

        public static bool TryGetNullableFiniteFloat(JsonObject args, string key, out float? value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (!TryReadFiniteDouble(node, key, out double d, out error))
                return false;
            float f = (float)d;
            if (!float.IsFinite(f)) {
                error = $"Parameter '{key}' overflows 32-bit float range (must be finite).";
                return false;
            }
            value = f;
            return true;
        }

        public static bool TryGetInt(JsonObject args, string key, out int value, out string error)
        {
            value = 0;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null) {
                error = $"Parameter '{key}' is required and must be an integer.";
                return false;
            }
            return TryReadInt(node, key, out value, out error);
        }

        public static bool TryGetOptionalInt(JsonObject args, string key, int defaultValue, out int value, out string error)
        {
            value = defaultValue;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            return TryReadInt(node, key, out value, out error);
        }

        public static bool TryGetNullableInt(JsonObject args, string key, out int? value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (!TryReadInt(node, key, out int i, out error))
                return false;
            value = i;
            return true;
        }

        public static bool TryGetBool(JsonObject args, string key, out bool value, out string error)
        {
            value = false;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null) {
                error = $"Parameter '{key}' is required and must be a boolean.";
                return false;
            }
            return TryReadBool(node, key, out value, out error);
        }

        public static bool TryGetOptionalBool(JsonObject args, string key, bool defaultValue, out bool value, out string error)
        {
            value = defaultValue;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            return TryReadBool(node, key, out value, out error);
        }

        public static bool TryGetNullableBool(JsonObject args, string key, out bool? value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (!TryReadBool(node, key, out bool b, out error))
                return false;
            value = b;
            return true;
        }

        public static bool TryGetString(JsonObject args, string key, out string value, out string error)
        {
            value = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null) {
                error = $"Parameter '{key}' is required and must be a string.";
                return false;
            }
            return TryReadString(node, key, out value, out error);
        }

        public static bool TryGetOptionalString(JsonObject args, string key, string defaultValue, out string value, out string error)
        {
            value = defaultValue;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            return TryReadString(node, key, out value, out error);
        }

        public static bool TryGetOptionalJsonObject(JsonObject args, string key, out JsonObject value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (node is JsonObject obj) {
                value = obj;
                return true;
            }
            error = $"Parameter '{key}' must be a JSON object.";
            return false;
        }

        public static bool TryGetOptionalStringArray(JsonObject args, string key, out string[] value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (node is not JsonArray arr) {
                error = $"Parameter '{key}' must be an array of strings.";
                return false;
            }
            var items = new string[arr.Count];
            for (int i = 0; i < arr.Count; ++i) {
                if (!TryReadString(arr[i], $"{key}[{i}]", out string s, out error))
                    return false;
                items[i] = s;
            }
            value = items;
            return true;
        }

        public static bool TryGetOptionalPolygon(JsonObject args, string key, out List<Vector2> value, out string error)
        {
            value = null;
            error = null;
            if (args == null || !args.TryGetPropertyValue(key, out JsonNode node) || node == null)
                return true;
            if (node is not JsonArray arr) {
                error = $"Parameter '{key}' must be an array of [x, y] or {{x, y}} points.";
                return false;
            }
            if (arr.Count < 3) {
                error = $"Parameter '{key}' must contain at least 3 points.";
                return false;
            }
            var pts = new List<Vector2>(arr.Count);
            for (int i = 0; i < arr.Count; ++i) {
                JsonNode item = arr[i];
                string itemName = $"{key}[{i}]";
                double dx, dy;
                if (item is JsonArray pair) {
                    if (pair.Count < 2) {
                        error = $"Parameter '{itemName}' must contain [x, y].";
                        return false;
                    }
                    if (!TryReadFiniteDouble(pair[0], $"{itemName}[0]", out dx, out error)
                        || !TryReadFiniteDouble(pair[1], $"{itemName}[1]", out dy, out error))
                        return false;
                } else if (item is JsonObject obj) {
                    if (!TryGetFiniteDouble(obj, "x", out dx, out string xErr)) {
                        error = $"{itemName}: {xErr}";
                        return false;
                    }
                    if (!TryGetFiniteDouble(obj, "y", out dy, out string yErr)) {
                        error = $"{itemName}: {yErr}";
                        return false;
                    }
                } else {
                    error = $"Parameter '{itemName}' must be a [x, y] array or {{x, y}} object.";
                    return false;
                }
                float fx = (float)dx, fy = (float)dy;
                if (!float.IsFinite(fx) || !float.IsFinite(fy)) {
                    error = $"Parameter '{itemName}' overflows 32-bit float range (must be finite).";
                    return false;
                }
                pts.Add(new Vector2(fx, fy));
            }
            value = pts;
            return true;
        }

        static bool TryReadFiniteDouble(JsonNode node, string key, out double value, out string error)
        {
            value = 0.0;
            error = null;
            if (node == null) {
                error = $"Parameter '{key}' must be a finite number (got null).";
                return false;
            }
            if (node is not JsonValue jv) {
                error = $"Parameter '{key}' must be a finite number (got {node.GetType().Name}).";
                return false;
            }
            if (jv.TryGetValue<string>(out string s)) {
                error = $"Parameter '{key}' must be a finite number (got string '{s}').";
                return false;
            }
            if (jv.TryGetValue<bool>(out _)) {
                error = $"Parameter '{key}' must be a finite number (got boolean).";
                return false;
            }
            if (jv.GetValueKind() != JsonValueKind.Number) {
                error = $"Parameter '{key}' must be a finite number (got {jv.GetValueKind()}).";
                return false;
            }
            double d;
            if (jv.TryGetValue<double>(out d)) {
                // ok
            } else if (jv.TryGetValue<decimal>(out decimal dec)) {
                d = (double)dec;
            } else if (jv.TryGetValue<long>(out long l)) {
                d = l;
            } else if (jv.TryGetValue<int>(out int i)) {
                d = i;
            } else if (jv.TryGetValue<float>(out float f)) {
                d = f;
            } else {
                error = $"Parameter '{key}' must be a finite number.";
                return false;
            }
            if (!double.IsFinite(d)) {
                error = $"Parameter '{key}' must be finite (got {d}).";
                return false;
            }
            value = d;
            return true;
        }

        static bool TryReadInt(JsonNode node, string key, out int value, out string error)
        {
            value = 0;
            error = null;
            if (node == null || node is not JsonValue jv) {
                error = $"Parameter '{key}' must be an integer.";
                return false;
            }
            if (jv.TryGetValue<bool>(out _) || jv.TryGetValue<string>(out _) || jv.GetValueKind() != JsonValueKind.Number) {
                error = $"Parameter '{key}' must be an integer (got {jv.GetValueKind()}).";
                return false;
            }
            if (jv.TryGetValue<int>(out int i)) {
                value = i;
                return true;
            }
            if (jv.TryGetValue<long>(out long l)) {
                if (l < int.MinValue || l > int.MaxValue) {
                    error = $"Parameter '{key}' is out of 32-bit integer range.";
                    return false;
                }
                value = (int)l;
                return true;
            }
            if (jv.TryGetValue<double>(out double d)) {
                error = !double.IsFinite(d)
                    ? $"Parameter '{key}' must be a finite integer (got {d})."
                    : $"Parameter '{key}' must be an integer without decimal/exponent (got {d}).";
                return false;
            }
            error = $"Parameter '{key}' must be an integer.";
            return false;
        }

        static bool TryReadBool(JsonNode node, string key, out bool value, out string error)
        {
            value = false;
            error = null;
            if (node == null || node is not JsonValue jv) {
                error = $"Parameter '{key}' must be a boolean.";
                return false;
            }
            JsonValueKind kind = jv.GetValueKind();
            if ((kind == JsonValueKind.True || kind == JsonValueKind.False) && jv.TryGetValue<bool>(out value))
                return true;
            error = $"Parameter '{key}' must be a boolean (got {kind}).";
            return false;
        }

        static bool TryReadString(JsonNode node, string key, out string value, out string error)
        {
            value = null;
            error = null;
            if (node == null || node is not JsonValue jv) {
                error = $"Parameter '{key}' must be a string.";
                return false;
            }
            if (jv.GetValueKind() == JsonValueKind.String && jv.TryGetValue<string>(out value))
                return true;
            error = $"Parameter '{key}' must be a string (got {jv.GetValueKind()}).";
            return false;
        }
    }

    /// <summary>
    /// Atomic per-tool argument validators for every MainWindow MCP handler (#3145).
    /// Runs before any UI or simulation state mutation so invalid inputs always return IsError=true.
    /// </summary>
    public static class McpHandlerArgs
    {
        public static bool TryValidateToolArgs(string toolName, JsonObject args, out string error)
        {
            error = null;
            args ??= new JsonObject();
            switch (toolName) {
                case "get_simulation_state":
                case "load_nrw_gauges":
                case "run_groundwater_sweep":
                case "reconcile_survey":
                case "list_plans":
                case "clear_water_overlay":
                case "capture_viewport_png":
                case "release_excavator":
                case "get_perf_trace":
                case "stop_simulation":
                case "clear_certified_slope":
                case "undo_terrain_edit":
                    return true;

                case "evaluate_plan":
                    return McpArgValidation.TryGetOptionalString(args, "name", "", out _, out error)
                        && McpArgValidation.TryGetOptionalJsonObject(args, "plan", out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "steps", 0, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showOverlay", true, out _, out error);

                case "save_plan":
                    return McpArgValidation.TryGetOptionalString(args, "name", "", out _, out error)
                        && McpArgValidation.TryGetOptionalJsonObject(args, "plan", out _, out error);

                case "load_plan":
                    return McpArgValidation.TryGetOptionalString(args, "name", "", out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "apply", true, out _, out error);

                case "compare_plans":
                    return McpArgValidation.TryGetOptionalJsonObject(args, "planA", out _, out error)
                        && McpArgValidation.TryGetOptionalJsonObject(args, "planB", out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "planAName", null, out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "planBName", null, out _, out error);

                case "compare_terrain_epoch":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "thresholdM", 8.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "cellM", 30.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "intervalYears", 10.4, out _, out error);

                case "solve_groundwater_darcy":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "kSandMps", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "kClayMps", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "kCoalMps", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showWaterTable", true, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showDrawdownMap", true, out _, out error);

                case "solve_groundwater_transient":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "kSandMps", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "kClayMps", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "kCoalMps", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "useFaultBarrier", false, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "usePumpCurve", false, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "totalDays", 365.0, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "timeSteps", 12, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showWaterTable", true, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showDrawdownMap", true, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "post2030Rebound", false, out _, out error);

                case "generate_rim_well_gallery":
                    if (!McpArgValidation.TryGetOptionalInt(args, "wellCount", 20, out _, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "totalRateM3PerH", 28000.0, out double totalRate, out error))
                        return false;
                    if (totalRate < 0.0 || !double.IsFinite(totalRate * 8766.0 / 1e6)) {
                        error = "Parameter 'totalRateM3PerH' must be non-negative and produce a finite annual volume.";
                        return false;
                    }
                    return true;

                case "evaluate_hydro_economics":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "electricityEurPerKWh", 0.14, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "rhineFeeEurPerM3", 0.08, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "erftaueMm3PerYr", 90.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "erftaueLiftM", 45.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "pitLakeTargetZ", 65.0, out _, out error);

                case "run_coupled_lake_filling":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "targetLakeZ", 65.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "rhineInflowMm3PerYr", 100.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "totalYears", 40.0, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "timeSteps", 16, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "electricityEurPerKWh", 0.14, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "rhineFeeEurPerM3", 0.08, out _, out error);

                case "rank_well_dispatch":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "electricityEurPerKWh", 0.14, out _, out error);

                case "apply_optimal_dispatch":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "curtailFraction", 0.20, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "applyToPumps", false, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "electricityEurPerKWh", 0.14, out _, out error);

                case "set_lake_fill_step":
                    return McpArgValidation.TryGetOptionalInt(args, "stepIndex", 16, out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "showBackfill", out _, out error);

                case "simulate_sulfate_transport":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "rhineSulfateMgPerL", 60.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "spoilSeepSulfateMgPerL", 1400.0, out _, out error);

                case "optimize_epex_dispatch":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "meanTariffEurPerKWh", 0.14, out _, out error);

                case "export_well_schedule":
                    return McpArgValidation.TryGetOptionalString(args, "format", "both", out _, out error);

                case "import_well_schedule":
                    if (!McpArgValidation.TryGetOptionalString(args, "csv", "", out string csv, out error))
                        return false;
                    if (csv != null && csv.Length > 2 * 1024 * 1024) {
                        error = "Parameter 'csv' exceeds 2 MB safety limit.";
                        return false;
                    }
                    return true;

                case "inspect_nrw_gauge":
                    return McpArgValidation.TryGetOptionalString(args, "name", null, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "x", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "y", out _, out error);

                case "evaluate_slope_stability":
                    return McpArgValidation.TryGetOptionalString(args, "situation", "Transient_BS_T", out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showSlipSurface", true, out _, out error);

                case "evaluate_slope_at_point":
                    return McpArgValidation.TryGetFiniteDouble(args, "x", out _, out error)
                        && McpArgValidation.TryGetFiniteDouble(args, "y", out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "situation", "Transient_BS_T", out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "showSlipSurface", true, out _, out error);

                case "evaluate_coupled_schedule":
                    return McpArgValidation.TryGetOptionalInt(args, "periods", 4, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "periodDays", 90.0, out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "situation", "Transient_BS_T", out _, out error);

                case "scan_surface":
                    return McpArgValidation.TryGetOptionalFiniteDouble(args, "sizeM", 256.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "cellM", 4.0, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "centreX", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "centreY", out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "noiseM", 0.05, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "seed", 1, out _, out error)
                        && McpArgValidation.TryGetOptionalStringArray(args, "paths", out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "nrwLidar", false, out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "file", null, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "windowEasting", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "windowNorthing", out _, out error);

                case "load_hambach":
                    return McpArgValidation.TryGetOptionalInt(args, "km", 6, out _, out error);

                case "build_tet_quality_model":
                    if (!McpArgValidation.TryGetOptionalInt(args, "seed", 42, out _, out error)
                        || !McpArgValidation.TryGetOptionalInt(args, "boreholes", 16, out int bh, out error)
                        || !McpArgValidation.TryGetOptionalString(args, "field", "QualityClass", out _, out error)
                        || !McpArgValidation.TryGetOptionalBool(args, "showSection", true, out _, out error)
                        || !McpArgValidation.TryGetNullableBool(args, "sectionAlongY", out _, out error)
                        || !McpArgValidation.TryGetNullableFiniteDouble(args, "sectionPosPct", out _, out error))
                        return false;
                    if (bh < 3 || bh > 100) {
                        error = "Parameter 'boreholes' must be between 3 and 100.";
                        return false;
                    }
                    return true;

                case "design_certified_slope":
                    return McpArgValidation.TryGetOptionalBool(args, "isCut", true, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "auto", false, out _, out error)
                        && McpArgValidation.TryGetOptionalPolygon(args, "toePolygon", out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "faceSlopeDeg", 38.0, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "toeElevationZ", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "toeElevationOffsetM", out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "benchHeightM", 40.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "bermWidthM", 35.0, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "includeRamp", false, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "rampGradePct", 8.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "safetyDistanceM", 25.0, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "applyToTerrain", false, out _, out error);

                case "set_view_mode":
                    return McpArgValidation.TryGetNullableInt(args, "mode", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "texturesEnabled", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "orthoPhotoEnabled", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "materialsEnabled", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "aerialDerivedMaterials", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "clipToOsm", out _, out error);

                case "sample_terrain_and_geology":
                    return McpArgValidation.TryGetOptionalFiniteFloat(args, "x0", 0f, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteFloat(args, "y0", 0f, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteFloat(args, "x1", 0f, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteFloat(args, "y1", 0f, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteFloat(args, "stepM", 250f, out _, out error);

                case "set_visual_options":
                    return McpArgValidation.TryGetNullableBool(args, "terrainShadowsAndAo", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "showExactCutAtlas", out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "maximize", false, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteFloat(args, "timeScale", out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "resetFrameStats", false, out _, out error);

                case "set_camera":
                    return McpArgValidation.TryGetOptionalString(args, "mode", "", out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "preset", null, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteFloat(args, "targetX", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteFloat(args, "targetY", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteFloat(args, "targetZ", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteFloat(args, "orbitDist", out _, out error);

                case "take_over_excavator":
                    return McpArgValidation.TryGetOptionalString(args, "unitId", null, out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "camera", "cab", out _, out error);

                case "set_dig_mode":
                    if (!McpArgValidation.TryGetOptionalString(args, "mode", "", out string dm, out error))
                        return false;
                    dm = (dm ?? "").Trim().ToLowerInvariant();
                    if (dm != "exact" && dm != "boolean" && dm != "grid" && dm != "heightgrid") {
                        error = "Parameter 'mode' must be 'exact' or 'grid'.";
                        return false;
                    }
                    return true;

                case "get_dig_log":
                    return McpArgValidation.TryGetOptionalInt(args, "last", 50, out _, out error);

                case "set_language":
                    if (!McpArgValidation.TryGetOptionalString(args, "language", "", out string lang, out error))
                        return false;
                    lang = (lang ?? "").Trim().ToLowerInvariant();
                    if (lang != "de" && lang != "german" && lang != "deutsch" && lang != "en" && lang != "english") {
                        error = "Parameter 'language' must be 'en' or 'de'.";
                        return false;
                    }
                    return true;

                case "start_auto_mode":
                    return McpArgValidation.TryGetOptionalInt(args, "excavators", AutoMineCoordinator.DefaultExcavators, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "spreaders", 3, out _, out error)
                        && McpArgValidation.TryGetOptionalPolygon(args, "excZone", out _, out error)
                        && McpArgValidation.TryGetOptionalPolygon(args, "dumpZone", out _, out error);

                case "shift_dump_conveyor":
                    return McpArgValidation.TryGetOptionalFiniteFloat(args, "offsetM", -30f, out _, out error);

                case "place_machine":
                    if (!McpArgValidation.TryGetFiniteFloat(args, "x", out _, out error)
                        || !McpArgValidation.TryGetFiniteFloat(args, "y", out _, out error)
                        || !McpArgValidation.TryGetString(args, "kind", out string kind, out error)
                        || !McpArgValidation.TryGetOptionalString(args, "mode", "", out _, out error))
                        return false;
                    kind = (kind ?? "").Trim().ToLowerInvariant();
                    if (kind != "excavator" && kind != "spreader") {
                        error = "Parameter 'kind' must be 'excavator' or 'spreader'.";
                        return false;
                    }
                    return true;

                case "optimize_mining_plan":
                    return McpArgValidation.TryGetOptionalInt(args, "excavators", AutoMineCoordinator.DefaultExcavators, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "spreaders", 3, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "rollouts", 80, out _, out error)
                        && McpArgValidation.TryGetOptionalBool(args, "apply", true, out _, out error);

                case "set_water_well":
                    return McpArgValidation.TryGetOptionalString(args, "action", "add", out _, out error)
                        && McpArgValidation.TryGetNullableInt(args, "index", out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "name", null, out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "x", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "y", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "depthM", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "screenTopM", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "screenBottomM", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "qM3PerH", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "startDay", out _, out error);

                case "set_water_pump":
                    return McpArgValidation.TryGetOptionalString(args, "action", "add", out _, out error)
                        && McpArgValidation.TryGetNullableInt(args, "index", out _, out error)
                        && McpArgValidation.TryGetOptionalString(args, "name", null, out _, out error)
                        && McpArgValidation.TryGetNullableInt(args, "wellIndex", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "capacityM3PerH", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "enabled", out _, out error);

                case "set_section_overlay":
                    return McpArgValidation.TryGetOptionalString(args, "field", null, out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "alongY", out _, out error)
                        && McpArgValidation.TryGetNullableFiniteDouble(args, "posPct", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "show", out _, out error);

                case "evaluate_mine_lifecycle":
                    return McpArgValidation.TryGetOptionalInt(args, "periods", 10, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "periodDays", 180, out _, out error)
                        && McpArgValidation.TryGetOptionalInt(args, "lakeRecoveryYears", 80, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "riverFeedM3PerYear", 0.0, out _, out error)
                        && McpArgValidation.TryGetOptionalFiniteDouble(args, "skeletalStorageCoeff", 1.5e-3, out _, out error);

                case "set_lifecycle_overlay":
                    return McpArgValidation.TryGetNullableInt(args, "lakeYear", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "showPitLake", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "showBackfill", out _, out error)
                        && McpArgValidation.TryGetNullableBool(args, "showSubsidence", out _, out error);

                case "evaluate_earthworks_slice":
                    if (!McpArgValidation.TryGetOptionalFiniteDouble(args, "cellM", 50.0, out double ewCellM, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "benchHeightM", 25.0, out double ewBenchH, out error)
                        || !McpArgValidation.TryGetOptionalInt(args, "benchCount", 3, out int ewBenchCnt, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "batterDeg", 26.0, out double ewBatter, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "bermWidthM", 0.0, out double ewBermW, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "finalWallBermM", 0.0, out double ewFinalBermW, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "miningDirectionDeg", 0.0, out _, out error)
                        || !McpArgValidation.TryGetNullableFiniteDouble(args, "floorZ", out _, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "periodCutBudgetM3", 0.0, out double ewBudget, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "noiseBandM", 0.7, out double ewNoise, out error)
                        || !McpArgValidation.TryGetOptionalFiniteDouble(args, "vegThresholdM", 2.0, out double ewVegThr, out error)
                        || !McpArgValidation.TryGetOptionalBool(args, "useCopernicusComparison", false, out _, out error)
                        || !McpArgValidation.TryGetOptionalBool(args, "showDesignSurface", true, out _, out error)
                        || !McpArgValidation.TryGetOptionalBool(args, "showPushbackPhases", true, out _, out error)
                        || !McpArgValidation.TryGetOptionalBool(args, "showRadarOverlay", true, out _, out error)
                        || !McpArgValidation.TryGetOptionalString(args, "overlayMode", "PlannedVsActual", out string ewMode, out error))
                        return false;
                    if (ewCellM < 10.0 || ewCellM > 500.0) { error = "Parameter 'cellM' must be in [10, 500]."; return false; }
                    if (ewBenchH < 5.0 || ewBenchH > 50.0) { error = "Parameter 'benchHeightM' must be in [5, 50]."; return false; }
                    if (ewBenchCnt < 1 || ewBenchCnt > 10) { error = "Parameter 'benchCount' must be in [1, 10]."; return false; }
                    if (ewBatter < 10.0 || ewBatter > 70.0) { error = "Parameter 'batterDeg' must be in [10, 70]."; return false; }
                    if (ewBermW < 0.0) { error = "Parameter 'bermWidthM' must be >= 0."; return false; }
                    if (ewFinalBermW < 0.0) { error = "Parameter 'finalWallBermM' must be >= 0."; return false; }
                    if (ewBudget < 0.0) { error = "Parameter 'periodCutBudgetM3' must be >= 0."; return false; }
                    if (ewNoise < 0.0) { error = "Parameter 'noiseBandM' must be >= 0."; return false; }
                    if (ewVegThr < 0.1) { error = "Parameter 'vegThresholdM' must be >= 0.1."; return false; }
                    if (!string.Equals(ewMode, "ChangeClass", StringComparison.OrdinalIgnoreCase)
                        && !string.Equals(ewMode, "SignedDelta", StringComparison.OrdinalIgnoreCase)
                        && !string.Equals(ewMode, "PlannedVsActual", StringComparison.OrdinalIgnoreCase)) {
                        error = $"Parameter 'overlayMode' must be ChangeClass, SignedDelta, or PlannedVsActual (got '{ewMode}').";
                        return false;
                    }
                    return true;

                case "set_earthworks_overlay":
                    if (!McpArgValidation.TryGetNullableBool(args, "showDesignSurface", out _, out error)
                        || !McpArgValidation.TryGetNullableBool(args, "showPushbackPhases", out _, out error)
                        || !McpArgValidation.TryGetNullableBool(args, "showRadarOverlay", out _, out error)
                        || !McpArgValidation.TryGetOptionalString(args, "overlayMode", null, out string ovMode, out error))
                        return false;
                    if (ovMode != null
                        && !string.Equals(ovMode, "ChangeClass", StringComparison.OrdinalIgnoreCase)
                        && !string.Equals(ovMode, "SignedDelta", StringComparison.OrdinalIgnoreCase)
                        && !string.Equals(ovMode, "PlannedVsActual", StringComparison.OrdinalIgnoreCase)) {
                        error = $"Parameter 'overlayMode' must be ChangeClass, SignedDelta, or PlannedVsActual (got '{ovMode}').";
                        return false;
                    }
                    return true;

                default:
                    return true;
            }
        }
    }
}
