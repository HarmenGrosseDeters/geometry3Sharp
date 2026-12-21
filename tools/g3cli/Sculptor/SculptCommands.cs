// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using g3cli.Sculptor;

namespace g3cli
{
    public static partial class Commands
    {
        static Command SculptNew()
        {
            var c = new Command {
                Name = "sculpt_new",
                Description = "Create a new sculptor session JSON op log initialized with a closed procedural starting stock solid."
            };
            c.Params.Add(new Param("session", ParamType.String, "path to the session JSON file to create") { Required = true, Positional = true });
            c.Params.Add(new Param("stock", ParamType.String, "starting primitive as JSON: {\"primitive\":\"box|cylinder|cone|sphere|torus|extrude_polygon\",\"params\":{...},\"transform\":{...}}") { Required = true });
            c.Params.Add(new Param("name", ParamType.String, "optional session name (<= 128 chars)"));
            c.Params.Add(new Param("max_ops", ParamType.Integer, $"maximum ops allowed in this session (1..{SculptLimits.HardMaxOps})") { Default = SculptLimits.DefaultMaxOps });
            c.Params.Add(new Param("max_triangles", ParamType.Integer, $"maximum triangles allowed per step (12..{SculptLimits.HardMaxTriangles})") { Default = SculptLimits.DefaultMaxTriangles });
            c.Params.Add(new Param("overwrite", ParamType.Boolean, "overwrite an existing session file") { Default = false });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                if (File.Exists(path) && !args.Bool("overwrite"))
                    throw new CommandException(ResultCodes.InvalidArguments, $"session file already exists: '{args.String("session")}' (pass overwrite=true to replace)");

                int maxOps = args.Integer("max_ops");
                int maxTris = args.Integer("max_triangles");
                string name = args.Has("name") ? args.String("name") : null;

                SculptPrimitiveSpec stock;
                using (JsonDocument doc = SculptValidation.ParseJsonObjectText(args.String("stock"), "stock", out JsonElement root))
                    stock = SculptPrimitiveSpec.Parse(root, "stock", maxTris);

                SculptSession session = SculptSession.Create(stock, name, maxOps, maxTris);
                SculptReplayResult replay = session.Replay(args.Cancellation, defaultMaxPieces: args.IsMcp ? SculptLimits.DefaultMcpMaxPieces : 0);
                session.SaveAtomic(path);

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["exactness"] = SculptExactness.Exact;
                o["exactness_method"] = SculptExactness.MethodExactArrangement;
                o["clean"] = replay.Metrics.Clean;
                o["volume"] = replay.Metrics.Volume.HasValue ? MeshReport.Num(replay.Metrics.Volume.Value) : null;
                o["triangles"] = replay.Metrics.Triangles;
                o["metrics"] = replay.Metrics.ToJson();
                return o;
            };
            return c;
        }

        static Command SculptApply()
        {
            var c = new Command {
                Name = "sculpt_apply",
                Description = "Validate and apply one sculpting op (add, subtract, intersect, offset, fillet, mirror) to a session. Refused ops leave the session file unchanged."
            };
            c.Params.Add(new Param("session", ParamType.String, "path to the session JSON file") { Required = true, Positional = true });
            c.Params.Add(new Param("op", ParamType.String, "op JSON object: {\"type\":\"add|subtract|intersect|offset|fillet|mirror\",\"params\":{...},\"label\":\"optional\"}") { Required = true });
            c.Params.Add(new Param("label", ParamType.String, "optional short label overriding op.label (<= 128 chars)"));
            c.Params.Add(new Param("require_single_component", ParamType.Boolean, "refuse the op (leaving the session unchanged) when the result has more than 1 connected component") { Default = false });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                SculptSession session = SculptSession.Load(path);

                if (session.Ops.Count >= session.MaxOps)
                    throw new CommandException(ResultCodes.PolicyRefused,
                        $"session already has {session.Ops.Count} ops (max_ops={session.MaxOps}); state unchanged");

                string labelOverride = args.Has("label") ? args.String("label") : null;
                SculptOp newOp;
                using (JsonDocument doc = SculptValidation.ParseJsonObjectText(args.String("op"), "op", out JsonElement root))
                    newOp = SculptOp.ParseForApply(root, session.NextOpId(), labelOverride, session.MaxTriangles);

                // Replay existing state first, then execute candidate op before committing to disk.
                SculptReplayResult current = session.Replay(args.Cancellation, defaultMaxPieces: args.IsMcp ? SculptLimits.DefaultMcpMaxPieces : 0);
                int defaultMaxPieces = args.IsMcp ? SculptLimits.DefaultMcpMaxPieces : 0;
                SculptStepOutcome step = SculptOps.Execute(current.Mesh, current.Metrics, newOp, session.Ops.Count, session.MaxTriangles, args.Cancellation, defaultMaxPieces);

                if (args.Bool("require_single_component") && step.Metrics.Components != 1)
                    throw new CommandException(ResultCodes.PolicyRefused,
                        $"op '{step.OpId}' ({step.Type}) produced {step.Metrics.Components} disconnected components (require_single_component=true); state unchanged");

                session.Ops.Add(newOp);
                session.SaveAtomic(path);

                current.Steps.Add(step);
                current.Mesh = step.Mesh;
                current.Metrics = step.Metrics;
                if (step.Exactness != SculptExactness.Exact) {
                    current.AllExact = false;
                    current.BandCertifiedCount++;
                }

                var warnings = new List<string>();
                if (step.Metrics.Components > 1)
                    warnings.Add($"result has {step.Metrics.Components} disconnected components (floating parts)");

                JsonObject o = BuildSessionSummary(session, current, args.String("session"));
                o["op_index"] = step.OpIndex;
                o["op_id"] = step.OpId;
                o["op_type"] = step.Type;
                o["op_label"] = step.Label;
                o["exactness"] = step.Exactness;
                o["exactness_method"] = step.ExactnessMethod;
                o["clean"] = step.Metrics.Clean;
                o["volume"] = step.Metrics.Volume.HasValue ? MeshReport.Num(step.Metrics.Volume.Value) : null;
                o["volume_delta"] = step.VolumeDelta.HasValue ? MeshReport.Num(step.VolumeDelta.Value) : null;
                o["triangles"] = step.Metrics.Triangles;
                o["metrics"] = step.Metrics.ToJson(step.VolumeDelta);
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static Command SculptUndo()
        {
            var c = new Command {
                Name = "sculpt_undo",
                Description = "Remove the last N operations (default 1) from a sculptor session and replay the remaining op log."
            };
            c.Params.Add(new Param("session", ParamType.String, "path to the session JSON file") { Required = true, Positional = true });
            c.Params.Add(new Param("count", ParamType.Integer, "number of trailing ops to remove (>= 1)") { Default = 1 });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                int count = args.Integer("count");
                if (count < 1)
                    throw SculptValidation.Invalid("'count' must be >= 1");

                SculptSession session = SculptSession.Load(path);
                if (count > session.Ops.Count)
                    throw new CommandException(ResultCodes.InvalidArguments,
                        $"cannot undo {count} ops: session has only {session.Ops.Count} ops; state unchanged");

                var removed = new JsonArray();
                for (int i = session.Ops.Count - count; i < session.Ops.Count; ++i)
                    removed.Add(session.Ops[i].Id);

                session.Ops.RemoveRange(session.Ops.Count - count, count);
                SculptReplayResult replay = session.Replay(args.Cancellation, defaultMaxPieces: args.IsMcp ? SculptLimits.DefaultMcpMaxPieces : 0);
                session.SaveAtomic(path);

                var warnings = new List<string>();
                if (replay.Metrics.Components > 1)
                    warnings.Add($"result has {replay.Metrics.Components} disconnected components (floating parts)");

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["undone_count"] = count;
                o["removed_op_ids"] = removed;
                o["clean"] = replay.Metrics.Clean;
                o["volume"] = replay.Metrics.Volume.HasValue ? MeshReport.Num(replay.Metrics.Volume.Value) : null;
                o["triangles"] = replay.Metrics.Triangles;
                o["metrics"] = replay.Metrics.ToJson();
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static Command SculptShow()
        {
            var c = new Command {
                Name = "sculpt_show",
                Description = "Replay a sculptor session, optionally write a fixed 4-view PNG render (front/side/top/iso), and report metrics (bounding box, volume, genus, cheap min_wall_thickness).",
                ReadOnly = false
            };
            c.Params.Add(new Param("session", ParamType.String, "path to the session JSON file") { Required = true, Positional = true });
            c.Params.Add(new Param("image", ParamType.String, "optional output path for the 4-view PNG render (front/side/top/iso)"));
            c.Params.Add(new Param("size", ParamType.Integer, $"contact-sheet width and height in pixels ({SculptLimits.MinRenderSize}..{SculptLimits.MaxRenderSize})") { Default = SculptLimits.DefaultRenderSize });
            c.Params.Add(new Param("no_wall_thickness", ParamType.Boolean, "skip ray-based minimum wall-thickness estimate") { Default = false });
            c.Params.Add(new Param("wall_max_triangles", ParamType.Integer, $"skip wall thickness above this triangle count (0..{SculptLimits.HardWallMaxTriangles})") { Default = SculptLimits.DefaultWallMaxTriangles });
            c.Params.Add(new Param("inline_image", ParamType.Boolean, "over MCP, return the 4-view PNG as an inline image content block") { Default = false });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                int size = args.Integer("size");
                if (size < SculptLimits.MinRenderSize || size > SculptLimits.MaxRenderSize)
                    throw SculptValidation.Invalid($"'size' must be in [{SculptLimits.MinRenderSize}, {SculptLimits.MaxRenderSize}], got {size}");
                int wallMaxTris = args.Integer("wall_max_triangles");
                if (wallMaxTris < 0 || wallMaxTris > SculptLimits.HardWallMaxTriangles)
                    throw SculptValidation.Invalid($"'wall_max_triangles' must be in [0, {SculptLimits.HardWallMaxTriangles}], got {wallMaxTris}");

                string imageOut = null;
                if (args.Has("image")) {
                    imageOut = SculptValidation.ValidatePath(args.String("image"), "image", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                    string ext = Path.GetExtension(imageOut);
                    if (!string.Equals(ext, ".png", StringComparison.OrdinalIgnoreCase))
                        throw new CommandException(ResultCodes.UnknownFormat, $"cannot write image '{args.String("image")}': only .png is supported");
                    string imgDir = Path.GetDirectoryName(imageOut);
                    if (string.IsNullOrEmpty(imgDir) || !Directory.Exists(imgDir))
                        throw new CommandException(ResultCodes.WriteError, $"cannot write image '{args.String("image")}': directory does not exist");
                }

                SculptSession session = SculptSession.Load(path);
                SculptReplayResult replay = session.Replay(args.Cancellation, defaultMaxPieces: args.IsMcp ? SculptLimits.DefaultMcpMaxPieces : 0);

                var opsArr = new JsonArray();
                foreach (SculptStepOutcome step in replay.Steps)
                    opsArr.Add(step.ToSummaryJson());

                JsonObject metricsJson = replay.Metrics.ToJson();
                AttachCheapWallThickness(replay.Mesh, replay.Metrics, metricsJson, args.Bool("no_wall_thickness"), wallMaxTris, args.Cancellation);

                var warnings = new List<string>();
                if (replay.Metrics.Components > 1)
                    warnings.Add($"result has {replay.Metrics.Components} disconnected components (floating parts)");

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["clean"] = replay.Metrics.Clean;
                o["volume"] = replay.Metrics.Volume.HasValue ? MeshReport.Num(replay.Metrics.Volume.Value) : null;
                o["triangles"] = replay.Metrics.Triangles;
                o["min_wall_thickness"] = metricsJson["min_wall_thickness"]?.DeepClone();
                o["wall_thickness_skipped_reason"] = metricsJson["wall_thickness_skipped_reason"]?.DeepClone();
                o["metrics"] = metricsJson;
                o["ops"] = opsArr;
                o["warnings"] = Warnings(warnings);

                bool inlineImage = args.IsMcp && args.Bool("inline_image");
                if (imageOut != null || inlineImage) {
                    var renderSw = System.Diagnostics.Stopwatch.StartNew();
                    byte[] png = SculptRenderer.RenderQuadViewPng(replay.Mesh, size, args.Cancellation);
                    args.Cancellation.ThrowIfCancellationRequested();
                    int actualDim = (size / 2) * 2;
                    o["image_width"] = actualDim;
                    o["image_height"] = actualDim;
                    o["image_bytes"] = png.Length;
                    o["image_views"] = new JsonArray("front", "side", "top", "iso");
                    o["render_elapsed_ms"] = renderSw.ElapsedMilliseconds;
                    if (imageOut != null) {
                        string tmp = Path.Combine(Path.GetDirectoryName(imageOut), $".{Path.GetFileName(imageOut)}.{Guid.NewGuid():N}.tmp");
                        try {
                            File.WriteAllBytes(tmp, png);
                            File.Move(tmp, imageOut, overwrite: true);
                        } catch (Exception e) {
                            try { if (File.Exists(tmp)) File.Delete(tmp); } catch { }
                            throw new CommandException(ResultCodes.WriteError, $"cannot write image '{args.String("image")}': {e.Message}");
                        }
                        o["image"] = args.String("image");
                    }
                    if (inlineImage)
                        o["_mcp_inline_image_base64"] = System.Convert.ToBase64String(png);
                }
                return o;
            };
            return c;
        }

        static void AttachCheapWallThickness(
            g3.DMesh3 mesh, SculptMetrics metrics, JsonObject metricsJson,
            bool skip, int maxTriangles, System.Threading.CancellationToken ct)
        {
            if (skip) {
                metricsJson["min_wall_thickness"] = null;
                metricsJson["wall_thickness_skipped_reason"] = "disabled by no_wall_thickness";
                return;
            }
            if (!metrics.Closed || metrics.Triangles == 0) {
                metricsJson["min_wall_thickness"] = null;
                metricsJson["wall_thickness_skipped_reason"] = "mesh is not closed";
                return;
            }
            if (metrics.Triangles > maxTriangles) {
                metricsJson["min_wall_thickness"] = null;
                metricsJson["wall_thickness_skipped_reason"] = $"triangles ({metrics.Triangles}) exceed wall_max_triangles ({maxTriangles})";
                return;
            }

            var sw = System.Diagnostics.Stopwatch.StartNew();
            var wt = new gs.MeshWallThickness(mesh) {
                Method = gs.MeshWallThickness.Methods.Ray,
                ComputeVertices = false,
                ComputeTriangles = true,
                CancelF = () => ct.IsCancellationRequested
            };
            bool ok = wt.Compute();
            if (ct.IsCancellationRequested)
                throw new OperationCanceledException(ct);
            if (!ok || wt.TriangleThickness == null) {
                metricsJson["min_wall_thickness"] = null;
                metricsJson["wall_thickness_skipped_reason"] = "wall thickness computation returned no samples";
                metricsJson["wall_thickness_elapsed_ms"] = sw.ElapsedMilliseconds;
                return;
            }

            double minWall = double.PositiveInfinity;
            double maxWall = double.NegativeInfinity;
            int validCount = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                double t = wt.TriangleThickness[tid];
                if (double.IsFinite(t) && t > 0) {
                    if (t < minWall) minWall = t;
                    if (t > maxWall) maxWall = t;
                    validCount++;
                }
            }
            metricsJson["wall_thickness_method"] = "ray";
            metricsJson["wall_thickness_samples"] = validCount;
            metricsJson["wall_thickness_elapsed_ms"] = sw.ElapsedMilliseconds;
            if (validCount > 0) {
                metricsJson["min_wall_thickness"] = MeshReport.Num(minWall);
                metricsJson["max_wall_thickness"] = MeshReport.Num(maxWall);
                metricsJson["wall_thickness_skipped_reason"] = null;
            } else {
                metricsJson["min_wall_thickness"] = null;
                metricsJson["wall_thickness_skipped_reason"] = "no valid interior ray hits";
            }
        }

        static Command SculptExport()
        {
            var c = new Command {
                Name = "sculpt_export",
                Description = "Replay a sculptor session deterministically and export the clean closed solid to a mesh file (stl, obj, off, ply, 3mf, gltf, glb, g3mesh)."
            };
            c.Params.Add(new Param("session", ParamType.String, "path to the session JSON file") { Required = true, Positional = true });
            c.Params.Add(new Param("output", ParamType.String, "output mesh path") { Required = true, Positional = true });
            c.Params.Add(new Param("binary", ParamType.Boolean, "write binary format where supported (default true)") { Default = true });
            c.Params.Add(new Param("require_single_component", ParamType.Boolean, "refuse to export when the mesh has more than 1 connected component") { Default = false });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string sessionPath = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                string outputPath = SculptValidation.ValidatePath(args.String("output"), "output", requireWithinWorkingDir: args.IsMcp, workingDirOverride: args.WorkingDirectory);
                MeshFiles.CheckWritable(outputPath);

                SculptSession session = SculptSession.Load(sessionPath);
                SculptReplayResult replay = session.Replay(args.Cancellation, defaultMaxPieces: args.IsMcp ? SculptLimits.DefaultMcpMaxPieces : 0);
                if (!replay.Metrics.Clean)
                    throw new CommandException(ResultCodes.OperationFailed,
                        $"refusing to export non-clean mesh ({replay.Metrics.NotCleanReason})");
                if (args.Bool("require_single_component") && replay.Metrics.Components != 1)
                    throw new CommandException(ResultCodes.PolicyRefused,
                        $"refusing to export {replay.Metrics.Components} disconnected components (require_single_component=true)");

                var warnings = new List<string>();
                if (replay.Metrics.Components > 1)
                    warnings.Add($"result has {replay.Metrics.Components} disconnected components (floating parts)");

                bool binary = args.Bool("binary");
                string fmt = Path.GetExtension(outputPath).TrimStart('.').ToLowerInvariant();
                bool isBinaryStl = fmt == "stl" && binary;
                MeshFiles.Write(outputPath, replay.Mesh, binary: binary, warnings: warnings);
                long bytes = new FileInfo(outputPath).Length;

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["output"] = args.String("output");
                o["format"] = fmt;
                o["float32_coordinates"] = isBinaryStl;
                o["bytes"] = bytes;
                o["clean"] = replay.Metrics.Clean;
                o["volume"] = replay.Metrics.Volume.HasValue ? MeshReport.Num(replay.Metrics.Volume.Value) : null;
                o["triangles"] = replay.Metrics.Triangles;
                o["metrics"] = replay.Metrics.ToJson();
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static JsonObject BuildSessionSummary(SculptSession session, SculptReplayResult replay, string displayPath)
        {
            return new JsonObject {
                ["session"] = displayPath,
                ["session_id"] = session.SessionId,
                ["name"] = session.Name,
                ["schema_version"] = session.SchemaVersion,
                ["op_count"] = session.Ops.Count,
                ["max_ops"] = session.MaxOps,
                ["max_triangles"] = session.MaxTriangles,
                ["all_exact"] = replay.AllExact,
                ["band_certified_ops"] = replay.BandCertifiedCount,
                ["single_component"] = replay.Metrics.Components == 1,
                ["log_sha256"] = session.LogSha256()
            };
        }
    }
}
