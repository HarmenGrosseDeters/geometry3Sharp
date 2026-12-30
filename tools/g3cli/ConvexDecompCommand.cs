// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using g3;
using gs;

namespace g3cli
{
    public static partial class Commands
    {
        static Command ConvexDecompCommand()
        {
            var c = new Command() {
                Name = "convex_decomp",
                Description = "Approximate convex decomposition (MeshConvexDecomposition) of a clean, closed, self-intersection-free solid mesh " +
                    "into strictly convex collision hulls and matching watertight solid cut parts. Refuses non-clean inputs (no silent auto-repair; " +
                    "run 'repair' first) and fails explicitly on budget exhaustion (max_hulls / max_depth).",
            };
            c.Params.Add(Input());
            c.Params.Add(new Param("output_dir", ParamType.String, "optional directory to write hull_00.<format>.. and (when emit_parts is true) part_00.<format>.."));
            c.Params.Add(new Param("format", ParamType.String, "output mesh format when output_dir is set") { Default = "obj", Enum = MeshFiles.WriteFormats });
            c.Params.Add(Binary());
            c.Params.Add(new Param("concavity", ParamType.Number, "relative concavity threshold as a fraction of root convex-hull diameter (ignored when abs_concavity > 0)") { Default = 0.05 });
            c.Params.Add(new Param("abs_concavity", ParamType.Number, "absolute concavity threshold in input world units (0 = use relative concavity)") { Default = 0.0 });
            c.Params.Add(new Param("max_hulls", ParamType.Integer, "maximum number of output convex hulls (>= 1)") { Default = 64 });
            c.Params.Add(new Param("max_depth", ParamType.Integer, "maximum binary cut recursion depth (>= 0)") { Default = 16 });
            c.Params.Add(new Param("max_vertices", ParamType.Integer, "outward-conservative max vertices per convex hull (0 = unlimited, or >= 4)") { Default = 0 });
            c.Params.Add(new Param("strategy", ParamType.String, "cutting-plane search strategy") { Default = "mcts", Enum = new[] { "mcts", "greedy" } });
            c.Params.Add(new Param("plane_mode", ParamType.String, "candidate cutting-plane frame mode") { Default = "auto", Enum = new[] { "auto", "pca_axes", "world_axes" } });
            c.Params.Add(new Param("certify", ParamType.Boolean, "verify leaf and merge concavity with certified MeshHausdorffDistance") { Default = true });
            c.Params.Add(new Param("merge", ParamType.Boolean, "greedily merge adjacent pairs staying within the concavity threshold") { Default = true });
            c.Params.Add(new Param("prevent_overlap", ParamType.Boolean, "reject merges whose combined hull penetrates another hull's interior") { Default = true });
            c.Params.Add(new Param("overlap_fallback", ParamType.Boolean, "if the hulls cannot be kept apart, decompose again with overlap allowed (used_overlap_fallback says so)") { Default = true });
            c.Params.Add(new Param("emit_parts", ParamType.Boolean, "also compute and (with output_dir) write clean watertight cut parts") { Default = true });
            c.Params.Add(new Param("max_threads", ParamType.Integer, "maximum worker threads (0 = auto parallel, 1 = serial; bit-identical)") { Default = 0 });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no limit)") { Default = 0 });

            c.Run = args => {
                double concavity = args.Number("concavity");
                double absConcavity = args.Number("abs_concavity");
                int maxHulls = args.Integer("max_hulls");
                int maxDepth = args.Integer("max_depth");
                int maxVertices = args.Integer("max_vertices");
                int maxThreads = args.Integer("max_threads");

                if (!double.IsFinite(concavity) || concavity < 0.0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'concavity' must be finite and >= 0");
                if (!double.IsFinite(absConcavity) || absConcavity < 0.0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'abs_concavity' must be finite and >= 0");
                if (maxHulls < 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_hulls' must be >= 1");
                if (maxDepth < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_depth' must be >= 0");
                if (maxVertices != 0 && maxVertices < 4)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_vertices' must be 0 (unlimited) or >= 4");
                if (maxThreads < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_threads' must be >= 0");

                string outputDir = args.Has("output_dir") ? args.String("output_dir") : null;
                string format = args.String("format").ToLowerInvariant();
                bool binary = args.Bool("binary");
                if (outputDir != null && !MeshFiles.WriteFormats.Contains(format))
                    throw new CommandException(ResultCodes.UnknownFormat, $"unsupported output format '{format}'");
                if (outputDir != null && File.Exists(outputDir))
                    throw new CommandException(ResultCodes.WriteError, $"output_dir '{outputDir}' is an existing file");

                var warnings = new List<string>();
                DMesh3 mesh = MeshFiles.Read(args.String("input"), warnings);

                ConvexSearchStrategy strategy = args.String("strategy") == "greedy"
                    ? ConvexSearchStrategy.Greedy
                    : ConvexSearchStrategy.Mcts;
                string pm = args.String("plane_mode");
                ConvexPlaneSearchMode planeMode = pm == "world_axes" ? ConvexPlaneSearchMode.WorldAxes
                                                : pm == "pca_axes" ? ConvexPlaneSearchMode.PcaAxes
                                                : ConvexPlaneSearchMode.Auto;
                bool emitParts = args.Bool("emit_parts");

                var decomp = new MeshConvexDecomposition(mesh) {
                    ConcavityThreshold = concavity,
                    AbsoluteConcavityThreshold = absConcavity,
                    MaxHulls = maxHulls,
                    MaxDepth = maxDepth,
                    MaxVerticesPerHull = maxVertices,
                    SearchStrategy = strategy,
                    PlaneSearchMode = planeMode,
                    CertifyConcavity = args.Bool("certify"),
                    MergeHulls = args.Bool("merge"),
                    PreventHullOverlap = args.Bool("prevent_overlap"),
                    AllowOverlapFallback = args.Bool("overlap_fallback"),
                    EmitParts = emitParts,
                    MaxThreads = maxThreads,
                    Cancellation = args.Cancellation
                };

                bool ok = decomp.Compute();
                if (decomp.Status == ConvexDecompositionStatus.Cancelled)
                    throw new CommandException(ResultCodes.Cancelled, "operation cancelled (timeout or cancellation requested)");

                if (!ok) {
                    var errData = BuildSummary(decomp, null, format, warnings);
                    errData["input"] = args.String("input");
                    string msg = decomp.Status == ConvexDecompositionStatus.NotCleanInput
                        ? $"input mesh is not a clean solid ({decomp.Error}); run 'repair' explicitly first"
                        : $"{decomp.Status}: {decomp.Error}";
                    throw new CommandException(ResultCodes.OperationFailed, msg, errData);
                }

                List<(string HullPath, string PartPath)> written = null;
                if (outputDir != null) {
                    try {
                        Directory.CreateDirectory(outputDir);
                    } catch (Exception e) {
                        throw new CommandException(ResultCodes.WriteError, $"cannot create output_dir '{outputDir}': {e.Message}");
                    }
                    written = new List<(string, string)>(decomp.Pieces.Count);
                    for (int i = 0; i < decomp.Pieces.Count; ++i) {
                        ConvexDecompositionPiece p = decomp.Pieces[i];
                        string hullPath = Path.Combine(outputDir, $"hull_{i:D2}.{format}");
                        MeshFiles.Write(hullPath, p.Hull, binary, warnings: warnings);
                        string partPath = null;
                        if (emitParts && p.Part != null) {
                            partPath = Path.Combine(outputDir, $"part_{i:D2}.{format}");
                            MeshFiles.Write(partPath, p.Part, binary, warnings: warnings);
                        }
                        written.Add((hullPath, partPath));
                    }
                }

                var result = BuildSummary(decomp, written, format, warnings);
                result["input"] = args.String("input");
                if (outputDir != null)
                    result["output_dir"] = outputDir;
                return result;
            };
            return c;
        }

        static JsonObject BuildSummary(
            MeshConvexDecomposition decomp,
            List<(string HullPath, string PartPath)> written,
            string format,
            List<string> warnings)
        {
            var pieces = new JsonArray();
            for (int i = 0; i < decomp.Pieces.Count; ++i) {
                ConvexDecompositionPiece p = decomp.Pieces[i];
                var po = new JsonObject() {
                    ["index"] = i,
                    ["hull_vertices"] = p.Hull?.VertexCount ?? 0,
                    ["hull_triangles"] = p.Hull?.TriangleCount ?? 0,
                    ["hull_volume"] = MeshReport.Num(p.HullVolume),
                    ["part_volume"] = MeshReport.Num(p.PartVolume),
                    ["concavity"] = MeshReport.Num(p.Concavity),
                    ["relative_concavity"] = MeshReport.Num(p.RelativeConcavity),
                    ["certified"] = p.ConcavityCertified,
                    ["depth"] = p.Depth,
                };
                if (written != null && i < written.Count) {
                    po["hull_file"] = written[i].HullPath;
                    if (written[i].PartPath != null)
                        po["part_file"] = written[i].PartPath;
                }
                pieces.Add(po);
            }

            return new JsonObject() {
                ["decomp_status"] = decomp.Status.ToString(),
                ["hull_count"] = decomp.Pieces.Count,
                ["reference_scale"] = MeshReport.Num(decomp.ReferenceScale),
                ["max_concavity"] = MeshReport.Num(decomp.MaxConcavity),
                ["all_parts_clean"] = decomp.AllPartsClean,
                ["all_hulls_convex_and_clean"] = decomp.AllHullsConvexAndClean,
                ["used_overlap_fallback"] = decomp.UsedOverlapFallback,
                ["input_volume"] = MeshReport.Num(decomp.InputVolume),
                ["total_part_volume"] = MeshReport.Num(decomp.TotalPartVolume),
                ["total_hull_volume"] = MeshReport.Num(decomp.TotalHullVolume),
                ["format"] = format,
                ["pieces"] = pieces,
                ["warnings"] = Warnings(warnings),
            };
        }
    }
}
