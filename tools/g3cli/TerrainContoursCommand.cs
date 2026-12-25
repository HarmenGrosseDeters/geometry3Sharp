// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using g3;
using gs;

namespace g3cli
{
    public static partial class Commands
    {
        static Command ContoursCommand()
        {
            var c = new Command() {
                Name = "contours",
                Description = "Extract unsmoothed contour (iso-elevation) lines from a terrain TIN height field (gs.TerrainContours, experimental). " +
                    "Lines are oriented with higher ground on the left and written as RFC 7946 GeoJSON LineStrings to 'output' or, with return_geojson, " +
                    "returned inline as 'result_geojson'.",
            };
            c.Params.Add(Input("input", "input terrain TIN mesh file"));
            c.Params.Add(new Param("output", ParamType.String, "optional output GeoJSON file of contour LineStrings (properties: level, closed)") { Positional = true });
            c.Params.Add(new Param("interval", ParamType.Number, "elevation interval when 'levels' is omitted (must be finite and > 0)") { Default = 1.0 });
            c.Params.Add(new Param("base", ParamType.Number, "reference elevation for base + k * interval (default 0)") { Default = 0.0 });
            c.Params.Add(new Param("levels", ParamType.String, "optional comma-separated explicit elevation levels (overrides interval and base)"));
            c.Params.Add(new Param("max_levels", ParamType.Integer, "maximum allowed number of levels (default 10000)") { Default = TerrainContours.DefaultMaxLevels });
            c.Params.Add(new Param("up_axis", ParamType.String, "height axis: z (default), y or x") { Default = "z", Enum = new[] { "x", "y", "z" } });
            c.Params.Add(new Param("return_geojson", ParamType.Boolean, "also return the GeoJSON FeatureCollection as 'result_geojson' in the JSON result") { Default = false });
            c.Run = args => {
                string upStr = args.String("up_axis");
                TerrainUpAxis up = ParseUpAxis(upStr);
                int maxLevels = args.Integer("max_levels");
                if (maxLevels < 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_levels' must be >= 1");

                double[] explicitLevels = null;
                if (args.Has("levels")) {
                    explicitLevels = ParseCsvNumbersUnique(args.String("levels"), "levels", maxLevels);
                } else {
                    double interval = args.Number("interval");
                    double baseVal = args.Number("base");
                    if (!double.IsFinite(interval) || !(interval > 0.0))
                        throw new CommandException(ResultCodes.InvalidArguments, "'interval' must be a finite number > 0");
                    if (!double.IsFinite(baseVal))
                        throw new CommandException(ResultCodes.InvalidArguments, "'base' must be a finite number");
                }

                if (args.Has("output")) CheckTextWritable(args.String("output"));

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                if (input.TriangleCount == 0)
                    throw new CommandException(ResultCodes.EmptyMesh, "input mesh has no triangles");

                var tc = new TerrainContours(input) {
                    UpAxis = up,
                    MaxLevels = maxLevels,
                    CancelF = () => args.Cancellation.IsCancellationRequested,
                };
                if (explicitLevels != null) {
                    tc.Levels = explicitLevels;
                } else {
                    tc.Interval = args.Number("interval");
                    tc.Base = args.Number("base");
                }

                if (!tc.Compute()) {
                    if (tc.Status == TerrainContoursStatus.Cancelled)
                        throw new CommandException(ResultCodes.Cancelled, "contours cancelled");
                    string code = tc.Status == TerrainContoursStatus.InvalidInput
                        ? ResultCodes.InvalidArguments
                        : ResultCodes.OperationFailed;
                    throw new CommandException(code,
                        $"contours failed: {tc.Status}" + (string.IsNullOrEmpty(tc.Message) ? "" : ": " + tc.Message),
                        new JsonObject() { ["contours_status"] = Snake(tc.Status.ToString()) });
                }

                int openCount = 0, closedCount = 0;
                long pointCount = 0;
                for (int i = 0; i < tc.Lines.Count; ++i) {
                    TerrainContourLine ln = tc.Lines[i];
                    if (ln.Closed) closedCount++; else openCount++;
                    pointCount += ln.Points.Count;
                }

                string geojsonText = null;
                if (args.Has("output") || args.Bool("return_geojson")) {
                    var featureLines = tc.Lines.Select(l => (
                        new List<Vector3d>(l.Points),
                        l.Closed,
                        new JsonObject() {
                            ["level"] = MeshReport.Num(l.Level),
                            ["closed"] = l.Closed,
                        }));
                    var extra = new JsonObject() {
                        ["up_axis"] = upStr,
                        ["line_count"] = tc.Lines.Count,
                    };
                    geojsonText = SlopeToesGeoJson.Lines(featureLines, null, extra);
                    if (args.Has("output"))
                        WriteText(args.String("output"), geojsonText);
                }

                var o = new JsonObject() {
                    ["input"] = args.String("input"),
                    ["up_axis"] = upStr,
                    ["level_count"] = tc.ComputedLevels.Count,
                    ["line_count"] = tc.Lines.Count,
                    ["open_count"] = openCount,
                    ["closed_count"] = closedCount,
                    ["point_count"] = pointCount,
                };
                if (args.Has("output")) o["output"] = args.String("output");
                if (args.Bool("return_geojson")) o["result_geojson"] = JsonNode.Parse(geojsonText);
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static Command ProfileCommand()
        {
            var c = new Command() {
                Name = "profile",
                Description = "Extract the exact piecewise-linear height profile of a terrain TIN along a plan-view polyline (gs.TerrainProfile, experimental). " +
                    "Emits a sample at every path vertex and every triangle-edge crossing, two samples at one station on a vertical wall, " +
                    "and explicit station gaps outside the terrain or over holes. Give exactly one of 'path' (GeoJSON file), 'path_geojson' (inline GeoJSON), or 'points' ('u,v;u,v;...').",
            };
            c.Params.Add(Input("input", "input terrain TIN mesh file"));
            c.Params.Add(new Param("path", ParamType.String, "polyline path as a GeoJSON file (LineString, Feature, or single-feature FeatureCollection)") { Positional = true });
            c.Params.Add(new Param("output", ParamType.String, "optional output GeoJSON file of sampled profile LineString(s) (or Point for a single-sample graze) split across gaps") { Positional = true });
            c.Params.Add(new Param("path_geojson", ParamType.String, "polyline path as inline GeoJSON text"));
            c.Params.Add(new Param("points", ParamType.String, "polyline plan coordinates as 'u,v;u,v;...' (at least 2 points)"));
            c.Params.Add(new Param("up_axis", ParamType.String, "height axis: z (default), y or x") { Default = "z", Enum = new[] { "x", "y", "z" } });
            c.Params.Add(new Param("return_geojson", ParamType.Boolean, "also return the GeoJSON FeatureCollection as 'result_geojson' in the JSON result") { Default = false });
            c.Run = args => {
                string upStr = args.String("up_axis");
                TerrainUpAxis up = ParseUpAxis(upStr);

                int pathSources = (args.Has("path") ? 1 : 0) + (args.Has("path_geojson") ? 1 : 0) + (args.Has("points") ? 1 : 0);
                if (pathSources != 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "give exactly one of 'path' (GeoJSON file), 'path_geojson' (inline GeoJSON), or 'points' ('u,v;u,v;...')");

                if (args.Has("output")) CheckTextWritable(args.String("output"));

                JsonNode crs = null;
                List<Vector2d> pathPts;
                if (args.Has("points")) {
                    pathPts = ParsePointsSemicolon(args.String("points"), "points");
                } else if (args.Has("path_geojson")) {
                    pathPts = ParseProfileGeoJson(args.String("path_geojson"), ResultCodes.InvalidArguments, "path_geojson", up, out crs);
                } else {
                    string pfile = args.String("path");
                    if (!File.Exists(pfile))
                        throw new CommandException(ResultCodes.ReadError, $"file not found: {pfile}");
                    const long MaxGeoJsonBytes = 64L * 1024 * 1024;
                    string text;
                    try {
                        long len = new FileInfo(pfile).Length;
                        if (len > MaxGeoJsonBytes)
                            throw new CommandException(ResultCodes.ReadError, $"'{pfile}' exceeds maximum GeoJSON file size ({MaxGeoJsonBytes} bytes)");
                        text = File.ReadAllText(pfile);
                    } catch (CommandException) {
                        throw;
                    } catch (Exception e) {
                        throw new CommandException(ResultCodes.ReadError, $"cannot read '{pfile}': {e.Message}");
                    }
                    pathPts = ParseProfileGeoJson(text, ResultCodes.ReadError, "'" + pfile + "'", up, out crs);
                }

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                if (input.TriangleCount == 0)
                    throw new CommandException(ResultCodes.EmptyMesh, "input mesh has no triangles");

                var tp = new TerrainProfile(input) {
                    Path = pathPts,
                    UpAxis = up,
                    CancelF = () => args.Cancellation.IsCancellationRequested,
                };

                if (!tp.Compute()) {
                    if (tp.Status == TerrainProfileStatus.Cancelled)
                        throw new CommandException(ResultCodes.Cancelled, "profile cancelled");
                    string code = tp.Status == TerrainProfileStatus.InvalidInput
                        ? ResultCodes.InvalidArguments
                        : ResultCodes.OperationFailed;
                    throw new CommandException(code,
                        $"profile failed: {tp.Status}" + (string.IsNullOrEmpty(tp.Message) ? "" : ": " + tp.Message),
                        new JsonObject() { ["profile_status"] = Snake(tp.Status.ToString()) });
                }

                var samplesJson = new JsonArray();
                for (int i = 0; i < tp.Samples.Count; ++i) {
                    TerrainProfileSample s = tp.Samples[i];
                    samplesJson.Add(new JsonObject() {
                        ["station"] = MeshReport.Num(s.Station),
                        ["point"] = new JsonArray(MeshReport.Num(s.Point.x), MeshReport.Num(s.Point.y), MeshReport.Num(s.Point.z)),
                    });
                }

                var gapsJson = new JsonArray();
                for (int i = 0; i < tp.Gaps.Count; ++i) {
                    TerrainProfileGap g = tp.Gaps[i];
                    gapsJson.Add(new JsonObject() {
                        ["start_station"] = MeshReport.Num(g.StartStation),
                        ["end_station"] = MeshReport.Num(g.EndStation),
                    });
                }

                JsonObject geojsonObj = null;
                if (args.Has("output") || args.Bool("return_geojson")) {
                    geojsonObj = BuildProfileGeoJson(tp, upStr, crs);
                    if (args.Has("output"))
                        WriteText(args.String("output"), geojsonObj.ToJsonString(new JsonSerializerOptions() { WriteIndented = false }));
                }

                var o = new JsonObject() {
                    ["input"] = args.String("input"),
                    ["up_axis"] = upStr,
                    ["total_length"] = MeshReport.Num(tp.TotalLength),
                    ["sample_count"] = tp.Samples.Count,
                    ["gap_count"] = tp.Gaps.Count,
                    ["samples"] = samplesJson,
                    ["gaps"] = gapsJson,
                };
                if (args.Has("output")) o["output"] = args.String("output");
                if (args.Bool("return_geojson")) o["result_geojson"] = geojsonObj;
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static TerrainUpAxis ParseUpAxis(string upStr)
        {
            if (upStr == "x") return TerrainUpAxis.X;
            if (upStr == "y") return TerrainUpAxis.Y;
            return TerrainUpAxis.Z;
        }

        static double[] ParseCsvNumbersUnique(string text, string paramName, int maxUnique)
        {
            if (string.IsNullOrWhiteSpace(text))
                throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' must contain at least one finite number");
            var seen = new HashSet<double>();
            var unique = new List<double>();
            int idx = 0, start = 0;
            while (start <= text.Length) {
                int comma = text.IndexOf(',', start);
                int end = comma < 0 ? text.Length : comma;
                string raw = text.Substring(start, end - start);
                string s = raw.Trim();
                if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) || !double.IsFinite(v))
                    throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}': not a finite number at index {idx}: '{raw}'");
                if (v == 0.0) v = 0.0;
                if (seen.Add(v)) {
                    if (unique.Count >= maxUnique)
                        throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' has more than max_levels ({maxUnique}) distinct values");
                    unique.Add(v);
                }
                if (comma < 0) break;
                start = comma + 1;
                idx++;
            }
            return unique.ToArray();
        }

        static List<Vector2d> ParsePointsSemicolon(string text, string paramName)
        {
            if (string.IsNullOrWhiteSpace(text))
                throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' needs at least 2 points ('u,v;u,v')");
            string[] items = text.Split(';');
            var pts = new List<Vector2d>(items.Length);
            for (int i = 0; i < items.Length; ++i) {
                string item = items[i].Trim();
                if (item.Length == 0)
                    throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' point {i}: empty coordinate pair");
                string[] xy = item.Split(',');
                if (xy.Length != 2)
                    throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' point {i}: expected 'u,v', got '{item}'");
                if (!double.TryParse(xy[0].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double px) || !double.IsFinite(px) ||
                    !double.TryParse(xy[1].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double py) || !double.IsFinite(py))
                    throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' point {i}: not a finite coordinate pair: '{item}'");
                pts.Add(new Vector2d(px, py));
            }
            if (pts.Count < 2)
                throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}' needs at least 2 points");
            return pts;
        }

        static List<Vector2d> ParseProfileGeoJson(string json, string code, string what, TerrainUpAxis up, out JsonNode crs)
        {
            crs = null;
            JsonDocument doc;
            try {
                doc = JsonDocument.Parse(json, new JsonDocumentOptions() { MaxDepth = 32 });
            } catch (JsonException e) {
                throw new CommandException(code, what + " is not valid JSON: " + e.Message);
            }
            using (doc) {
                JsonElement root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object)
                    throw new CommandException(code, $"{what}: root must be a JSON object");
                CheckUniqueKeys(root, code, what, "the root");
                if (root.TryGetProperty("crs", out JsonElement crsEl))
                    crs = JsonNode.Parse(crsEl.GetRawText());
                string type = RequireType(root, code, what, "the root");

                JsonElement geom;
                if (type == "FeatureCollection") {
                    if (!root.TryGetProperty("features", out JsonElement features) || features.ValueKind != JsonValueKind.Array)
                        throw new CommandException(code, $"{what}: FeatureCollection needs a \"features\" array");
                    if (features.GetArrayLength() != 1)
                        throw new CommandException(code, $"{what}: FeatureCollection must contain exactly 1 LineString feature (got {features.GetArrayLength()})");
                    JsonElement f = features[0];
                    if (f.ValueKind != JsonValueKind.Object)
                        throw new CommandException(code, $"{what}: feature 0 must be a Feature");
                    CheckUniqueKeys(f, code, what, "feature 0");
                    if (RequireType(f, code, what, "feature 0") != "Feature")
                        throw new CommandException(code, $"{what}: feature 0 must be a Feature");
                    if (!f.TryGetProperty("geometry", out geom) || geom.ValueKind != JsonValueKind.Object)
                        throw new CommandException(code, $"{what}: feature 0 needs a \"geometry\" object");
                } else if (type == "Feature") {
                    if (!root.TryGetProperty("geometry", out geom) || geom.ValueKind != JsonValueKind.Object)
                        throw new CommandException(code, $"{what}: Feature needs a \"geometry\" object");
                } else {
                    geom = root;
                }

                CheckUniqueKeys(geom, code, what, "the geometry");
                string gtype = RequireType(geom, code, what, "the geometry");
                if (gtype != "LineString")
                    throw new CommandException(code, $"{what}: expected a LineString geometry, got \"{gtype}\"");
                if (!geom.TryGetProperty("coordinates", out JsonElement coords) || coords.ValueKind != JsonValueKind.Array)
                    throw new CommandException(code, $"{what}: LineString needs a \"coordinates\" array");

                var pts = new List<Vector2d>(coords.GetArrayLength());
                int idx = 0;
                foreach (JsonElement pos in coords.EnumerateArray()) {
                    if (pos.ValueKind != JsonValueKind.Array || pos.GetArrayLength() < 2)
                        throw new CommandException(code, $"{what}: position {idx} must be an array of at least 2 finite numbers");
                    double c0 = ReadFiniteNumber(pos[0], code, what, $"position {idx}[0]");
                    double c1 = ReadFiniteNumber(pos[1], code, what, $"position {idx}[1]");
                    if (pos.GetArrayLength() >= 3) {
                        double c2 = ReadFiniteNumber(pos[2], code, what, $"position {idx}[2]");
                        // For 3D positions with non-Z up axis, map (x,y,z) to plan (u,v); for Z-up, (c0, c1) is already (x,y).
                        double pu, pv;
                        if (up == TerrainUpAxis.Z) { pu = c0; pv = c1; }
                        else if (up == TerrainUpAxis.Y) { pu = c2; pv = c0; }
                        else { pu = c1; pv = c2; }
                        pts.Add(new Vector2d(pu, pv));
                    } else {
                        pts.Add(new Vector2d(c0, c1));
                    }
                    idx++;
                }
                if (pts.Count < 2)
                    throw new CommandException(code, $"{what}: LineString needs at least 2 positions");
                return pts;
            }
        }

        static void CheckUniqueKeys(JsonElement obj, string code, string what, string where)
        {
            var seen = new HashSet<string>();
            foreach (JsonProperty p in obj.EnumerateObject()) {
                if (!seen.Add(p.Name))
                    throw new CommandException(code, $"{what}: {where} has the key \"{p.Name}\" twice");
            }
        }

        static string RequireType(JsonElement obj, string code, string what, string where)
        {
            if (!obj.TryGetProperty("type", out JsonElement t) || t.ValueKind != JsonValueKind.String)
                throw new CommandException(code, $"{what}: {where} needs a \"type\" string");
            return t.GetString();
        }

        static double ReadFiniteNumber(JsonElement el, string code, string what, string where)
        {
            if (el.ValueKind != JsonValueKind.Number || !el.TryGetDouble(out double d) || !double.IsFinite(d))
                throw new CommandException(code, $"{what}: {where} is not a finite number");
            return d;
        }

        static JsonObject BuildProfileGeoJson(TerrainProfile tp, string upStr, JsonNode crs)
        {
            // Partition samples into continuous runs separated by Gaps.
            var features = new JsonArray();
            var runs = new List<List<TerrainProfileSample>>();
            int gapIdx = 0;
            List<TerrainProfileSample> current = null;

            for (int i = 0; i < tp.Samples.Count; ++i) {
                TerrainProfileSample s = tp.Samples[i];
                // Advance past any gap that ends before or at this sample after breaking the previous run.
                bool splitBefore = false;
                while (gapIdx < tp.Gaps.Count && tp.Gaps[gapIdx].EndStation <= s.Station) {
                    if (current != null && tp.Gaps[gapIdx].StartStation >= current[current.Count - 1].Station)
                        splitBefore = true;
                    gapIdx++;
                }
                if (splitBefore || current == null) {
                    current = new List<TerrainProfileSample>();
                    runs.Add(current);
                }
                current.Add(s);
            }

            for (int r = 0; r < runs.Count; ++r) {
                List<TerrainProfileSample> run = runs[r];
                var stations = new JsonArray();
                for (int i = 0; i < run.Count; ++i)
                    stations.Add(MeshReport.Num(run[i].Station));

                var props = new JsonObject() {
                    ["start_station"] = MeshReport.Num(run[0].Station),
                    ["end_station"] = MeshReport.Num(run[run.Count - 1].Station),
                    ["sample_count"] = run.Count,
                    ["stations"] = stations,
                };

                if (run.Count == 1) {
                    Vector3d p = run[0].Point;
                    features.Add(new JsonObject() {
                        ["type"] = "Feature",
                        ["geometry"] = new JsonObject() {
                            ["type"] = "Point",
                            ["coordinates"] = new JsonArray(p.x, p.y, p.z),
                        },
                        ["properties"] = props,
                    });
                } else {
                    var coords = new JsonArray();
                    for (int i = 0; i < run.Count; ++i) {
                        Vector3d p = run[i].Point;
                        coords.Add(new JsonArray(p.x, p.y, p.z));
                    }
                    features.Add(new JsonObject() {
                        ["type"] = "Feature",
                        ["geometry"] = new JsonObject() {
                            ["type"] = "LineString",
                            ["coordinates"] = coords,
                        },
                        ["properties"] = props,
                    });
                }
            }

            var gapsArr = new JsonArray();
            for (int i = 0; i < tp.Gaps.Count; ++i) {
                gapsArr.Add(new JsonObject() {
                    ["start_station"] = MeshReport.Num(tp.Gaps[i].StartStation),
                    ["end_station"] = MeshReport.Num(tp.Gaps[i].EndStation),
                });
            }

            var root = new JsonObject() {
                ["type"] = "FeatureCollection",
            };
            if (crs != null) root["crs"] = crs.DeepClone();
            root["up_axis"] = upStr;
            root["total_length"] = MeshReport.Num(tp.TotalLength);
            root["gaps"] = gapsArr;
            root["features"] = features;
            return root;
        }
    }
}
