// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using g3;

namespace g3cli
{
    public static partial class Commands
    {
        static JsonArray MakeWarnArr(List<string> warnings)
        {
            var a = new JsonArray();
            foreach (string w in warnings) a.Add(w);
            return a;
        }

        static readonly System.Text.RegularExpressions.Regex SafeSvgColorRegex =
            new System.Text.RegularExpressions.Regex(
                @"^(?:[a-zA-Z]{1,32}|#(?:[0-9a-fA-F]{3}|[0-9a-fA-F]{4}|[0-9a-fA-F]{6}|[0-9a-fA-F]{8})|rgba?\(\s*\d{1,3}%?\s*,\s*\d{1,3}%?\s*,\s*\d{1,3}%?(?:\s*,\s*(?:0|1|0?\.\d+))?\s*\))$",
                System.Text.RegularExpressions.RegexOptions.CultureInvariant);

        static string ValidateSvgColor(string value, string name)
        {
            string s = (value ?? "").Trim();
            if (s.Length == 0 || !SafeSvgColorRegex.IsMatch(s))
                throw new CommandException(ResultCodes.InvalidArguments, $"'{name}' must be a simple SVG color name, #hex, or rgb()/rgba() value");
            return s;
        }

        static Dictionary<int, Vector3d> ParseHandlesJson(string json, DMesh3 mesh)
        {
            JsonDocument doc;
            try {
                doc = JsonDocument.Parse(json, new JsonDocumentOptions { MaxDepth = 16 });
            } catch (JsonException e) {
                throw new CommandException(ResultCodes.InvalidArguments, "'handles' is not valid JSON: " + e.Message);
            }
            using (doc) {
                if (doc.RootElement.ValueKind != JsonValueKind.Array || doc.RootElement.GetArrayLength() == 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'handles' must be a non-empty JSON array of {\"vertex\": id, \"position\": [x,y,z]}");

                var handles = new Dictionary<int, Vector3d>();
                foreach (JsonElement el in doc.RootElement.EnumerateArray()) {
                    if (el.ValueKind != JsonValueKind.Object ||
                        !el.TryGetProperty("vertex", out JsonElement vEl) || !vEl.TryGetInt32(out int vid) ||
                        !el.TryGetProperty("position", out JsonElement pEl) || pEl.ValueKind != JsonValueKind.Array || pEl.GetArrayLength() != 3) {
                        throw new CommandException(ResultCodes.InvalidArguments, "each handle needs integer 'vertex' and 3-element numeric 'position'");
                    }
                    if (!mesh.IsVertex(vid))
                        throw new CommandException(ResultCodes.InvalidArguments, $"handle vertex {vid} does not exist in the mesh");
                    double[] xyz = new double[3];
                    for (int k = 0; k < 3; ++k) {
                        if (pEl[k].ValueKind != JsonValueKind.Number || !pEl[k].TryGetDouble(out xyz[k]) || !double.IsFinite(xyz[k]))
                            throw new CommandException(ResultCodes.InvalidArguments, $"handle {vid} position[{k}] must be a finite number");
                    }
                    handles[vid] = new Vector3d(xyz[0], xyz[1], xyz[2]);
                }
                return handles;
            }
        }

        static Command Deform()
        {
            var c = new Command() {
                Name = "deform",
                Description = "Handle-based mesh deformation using ARAP (ArapMeshDeformer, default) or biharmonic (BiharmonicMeshDeformer). " +
                    "Handles are supplied as a JSON array [{\"vertex\": id, \"position\": [x,y,z]}, ...].",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("handles", ParamType.String, "JSON array of handle constraints: [{\"vertex\": id, \"position\": [x,y,z]}, ...]") { Required = true });
            c.Params.Add(new Param("method", ParamType.String, "deformer: arap (default) or biharmonic") { Default = "arap", Enum = new[] { "arap", "biharmonic" } });
            c.Params.Add(new Param("max_iterations", ParamType.Integer, "ARAP maximum iterations (default 200)") { Default = 200 });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                int maxIters = args.Integer("max_iterations");
                if (maxIters < 1 || maxIters > 10000)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_iterations' must be in 1..10000");

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                Dictionary<int, Vector3d> handles = ParseHandlesJson(args.String("handles"), input);
                var mesh = new DMesh3(input, true);
                string method = args.String("method");

                string statusStr;
                bool converged;
                int iterations;
                double residual;
                DMesh3 outMesh;
                if (method == "biharmonic") {
                    var def = new BiharmonicMeshDeformer(mesh);
                    BiharmonicMeshDeformer.ResultInfo res = def.Compute(handles);
                    statusStr = Snake(res.Status.ToString());
                    converged = res.Converged;
                    iterations = res.Iterations;
                    residual = res.Residual;
                    outMesh = res.Mesh;
                    if (!res.Converged || outMesh == null) {
                        throw new CommandException(ResultCodes.OperationFailed, $"biharmonic deform failed: {res.Status}",
                            new JsonObject() { ["deform_status"] = statusStr });
                    }
                } else {
                    var def = new ArapMeshDeformer(mesh);
                    def.Options.MaxIterations = maxIters;
                    ArapMeshDeformer.ResultInfo res = def.Compute(handles);
                    statusStr = Snake(res.Status.ToString());
                    converged = res.Converged;
                    iterations = res.Iterations;
                    residual = res.Residual;
                    outMesh = res.Mesh;
                    if ((!res.Converged && res.Status != ArapMeshDeformer.Status.MaxIterations) || outMesh == null) {
                        throw new CommandException(ResultCodes.OperationFailed, $"arap deform failed: {res.Status}",
                            new JsonObject() { ["deform_status"] = statusStr });
                    }
                    if (res.Status == ArapMeshDeformer.Status.MaxIterations)
                        warnings.Add("arap reached max_iterations before full convergence");
                }

                MeshFiles.Write(args.String("output"), outMesh, args.Bool("binary"), warnings: warnings);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["method"] = method,
                    ["handle_count"] = handles.Count,
                    ["deform_status"] = statusStr,
                    ["converged"] = converged,
                    ["iterations"] = iterations,
                    ["residual"] = MeshReport.Num(residual),
                    ["mesh"] = MeshReport.Metrics(outMesh, args.Bool("self_intersections")),
                    ["warnings"] = MakeWarnArr(warnings),
                };
            };
            return c;
        }

        static Command Smooth()
        {
            var c = new Command() {
                Name = "smooth",
                Description = "Iterative surface smoothing (g3.MeshIterativeSmooth) with uniform, cotangent, or mean-value weights and optional boundary preservation.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("iterations", ParamType.Integer, "number of smoothing iterations (1..500)") { Default = 10 });
            c.Params.Add(new Param("alpha", ParamType.Number, "smoothing step size in (0, 1]") { Default = 0.25 });
            c.Params.Add(new Param("type", ParamType.String, "weight type: uniform (default), cotan or mean_value") { Default = "uniform", Enum = new[] { "uniform", "cotan", "mean_value" } });
            c.Params.Add(new Param("keep_boundary", ParamType.Boolean, "keep boundary vertices fixed") { Default = true });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                int iters = args.Integer("iterations");
                if (iters < 1 || iters > 500)
                    throw new CommandException(ResultCodes.InvalidArguments, "'iterations' must be in 1..500");
                double alpha = args.Number("alpha");
                if (!(alpha > 0 && alpha <= 1.0 && double.IsFinite(alpha)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'alpha' must be in (0, 1]");

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                var mesh = new DMesh3(input, true);

                bool keepBoundary = args.Bool("keep_boundary");
                var verts = new List<int>(mesh.VertexCount);
                foreach (int vid in mesh.VertexIndices()) {
                    if (keepBoundary && mesh.IsBoundaryVertex(vid))
                        continue;
                    verts.Add(vid);
                }
                if (verts.Count == 0)
                    throw new CommandException(ResultCodes.OperationFailed, "no free interior vertices to smooth");

                string typeStr = args.String("type");
                MeshIterativeSmooth.SmoothTypes st = typeStr == "cotan"
                    ? MeshIterativeSmooth.SmoothTypes.Cotan
                    : typeStr == "mean_value"
                        ? MeshIterativeSmooth.SmoothTypes.MeanValue
                        : MeshIterativeSmooth.SmoothTypes.Uniform;

                var smoother = new MeshIterativeSmooth(mesh, verts.ToArray()) {
                    SmoothType = st,
                    Rounds = iters,
                    Alpha = alpha
                };
                if (!smoother.Smooth())
                    throw new CommandException(ResultCodes.OperationFailed, "smooth failed");

                MeshFiles.Write(args.String("output"), mesh, args.Bool("binary"), warnings: warnings);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["type"] = typeStr,
                    ["iterations"] = iters,
                    ["alpha"] = alpha,
                    ["smoothed_vertices"] = verts.Count,
                    ["mesh"] = MeshReport.Metrics(mesh, args.Bool("self_intersections")),
                    ["warnings"] = MakeWarnArr(warnings),
                };
            };
            return c;
        }

        static Command SvgExport()
        {
            var c = new Command() {
                Name = "svg_export",
                Description = "Export 2D GeoJSON geometry (FeatureCollection, Feature, Polygon, MultiPolygon, LineString, MultiLineString) to an SVG file (g3.SVGWriter).",
            };
            c.Params.Add(new Param("input", ParamType.String, "GeoJSON file path") { Required = true, Positional = true });
            c.Params.Add(new Param("output", ParamType.String, "output .svg file path") { Required = true, Positional = true });
            c.Params.Add(new Param("stroke_width", ParamType.Number, "stroke width in SVG units") { Default = 1.0 });
            c.Params.Add(new Param("stroke_color", ParamType.String, "SVG stroke color") { Default = "black" });
            c.Params.Add(new Param("fill_color", ParamType.String, "SVG polygon fill color (default none)") { Default = "none" });
            c.Run = args => {
                string inPath = args.String("input");
                string outPath = args.String("output");
                if (!outPath.EndsWith(".svg", StringComparison.OrdinalIgnoreCase))
                    throw new CommandException(ResultCodes.UnknownFormat, $"output '{outPath}' must have extension .svg");
                double strokeWidth = args.Number("stroke_width");
                if (!(strokeWidth >= 0 && double.IsFinite(strokeWidth)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'stroke_width' must be finite and >= 0");
                if (!File.Exists(inPath))
                    throw new CommandException(ResultCodes.ReadError, $"file not found: {inPath}");

                string json;
                try {
                    json = File.ReadAllText(inPath);
                } catch (Exception e) {
                    throw new CommandException(ResultCodes.ReadError, $"cannot read '{inPath}': {e.Message}");
                }

                JsonDocument doc;
                try {
                    doc = JsonDocument.Parse(json, new JsonDocumentOptions { MaxDepth = 32 });
                } catch (JsonException e) {
                    throw new CommandException(ResultCodes.ReadError, $"invalid GeoJSON in '{inPath}': {e.Message}");
                }

                string strokeColor = ValidateSvgColor(args.String("stroke_color"), "stroke_color");
                string fillColor = ValidateSvgColor(args.String("fill_color"), "fill_color");
                var svg = new SVGWriter();
                SVGWriter.Style polyStyle = SVGWriter.Style.Filled(fillColor, strokeColor, (float)strokeWidth);
                SVGWriter.Style lineStyle = SVGWriter.Style.Outline(strokeColor, (float)strokeWidth);
                int polygons = 0, segments = 0;

                using (doc) {
                    void AddLine(JsonElement coords, bool close)
                    {
                        if (coords.ValueKind != JsonValueKind.Array || coords.GetArrayLength() < 2) return;
                        var pts = new List<Vector2d>(coords.GetArrayLength());
                        foreach (JsonElement p in coords.EnumerateArray()) {
                            if (p.ValueKind != JsonValueKind.Array || p.GetArrayLength() < 2)
                                throw new CommandException(ResultCodes.ReadError, "GeoJSON position must be [x, y]");
                            if (!p[0].TryGetDouble(out double x) || !p[1].TryGetDouble(out double y) || !double.IsFinite(x) || !double.IsFinite(y))
                                throw new CommandException(ResultCodes.ReadError, "GeoJSON position must contain finite numbers");
                            pts.Add(new Vector2d(x, y));
                        }
                        if (close) {
                            svg.AddPolygon(new Polygon2d(pts), polyStyle);
                            polygons++;
                        } else {
                            for (int i = 0; i + 1 < pts.Count; ++i) {
                                svg.AddLine(new Segment2d(pts[i], pts[i + 1]), lineStyle);
                                segments++;
                            }
                        }
                    }

                    void Visit(JsonElement el)
                    {
                        if (el.ValueKind != JsonValueKind.Object || !el.TryGetProperty("type", out JsonElement tEl) || tEl.ValueKind != JsonValueKind.String)
                            throw new CommandException(ResultCodes.ReadError, "GeoJSON object missing string 'type'");
                        switch (tEl.GetString()) {
                            case "FeatureCollection":
                                if (el.TryGetProperty("features", out JsonElement fs) && fs.ValueKind == JsonValueKind.Array)
                                    foreach (JsonElement f in fs.EnumerateArray()) Visit(f);
                                break;
                            case "Feature":
                                if (el.TryGetProperty("geometry", out JsonElement g) && g.ValueKind == JsonValueKind.Object)
                                    Visit(g);
                                break;
                            case "Polygon":
                                if (el.TryGetProperty("coordinates", out JsonElement pc) && pc.ValueKind == JsonValueKind.Array)
                                    foreach (JsonElement ring in pc.EnumerateArray()) AddLine(ring, true);
                                break;
                            case "MultiPolygon":
                                if (el.TryGetProperty("coordinates", out JsonElement mpc) && mpc.ValueKind == JsonValueKind.Array)
                                    foreach (JsonElement poly in mpc.EnumerateArray()) {
                                        if (poly.ValueKind != JsonValueKind.Array)
                                            throw new CommandException(ResultCodes.ReadError, "GeoJSON MultiPolygon member must be an array");
                                        foreach (JsonElement ring in poly.EnumerateArray()) AddLine(ring, true);
                                    }
                                break;
                            case "LineString":
                                if (el.TryGetProperty("coordinates", out JsonElement lc)) AddLine(lc, false);
                                break;
                            case "MultiLineString":
                                if (el.TryGetProperty("coordinates", out JsonElement mlc) && mlc.ValueKind == JsonValueKind.Array)
                                    foreach (JsonElement line in mlc.EnumerateArray()) AddLine(line, false);
                                break;
                        }
                    }

                    Visit(doc.RootElement);
                }

                if (polygons == 0 && segments == 0)
                    throw new CommandException(ResultCodes.EmptyMesh, "no supported GeoJSON polygons or line strings found");

                string dir = Path.GetDirectoryName(Path.GetFullPath(outPath));
                if (!Directory.Exists(dir))
                    throw new CommandException(ResultCodes.WriteError, $"cannot write '{outPath}': directory does not exist");

                IOWriteResult wr = svg.Write(outPath);
                if (wr.code != IOCode.Ok)
                    throw new CommandException(ResultCodes.WriteError, $"cannot write '{outPath}': {wr.code}: {wr.message}");

                return new JsonObject() {
                    ["input"] = inPath,
                    ["output"] = outPath,
                    ["polygons"] = polygons,
                    ["segments"] = segments,
                };
            };
            return c;
        }
    }
}
