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
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp);
                if (File.Exists(path) && !args.Bool("overwrite"))
                    throw new CommandException(ResultCodes.InvalidArguments, $"session file already exists: '{args.String("session")}' (pass overwrite=true to replace)");

                int maxOps = args.Integer("max_ops");
                int maxTris = args.Integer("max_triangles");
                string name = args.Has("name") ? args.String("name") : null;

                SculptPrimitiveSpec stock;
                using (JsonDocument doc = SculptValidation.ParseJsonObjectText(args.String("stock"), "stock", out JsonElement root))
                    stock = SculptPrimitiveSpec.Parse(root, "stock", maxTris);

                SculptSession session = SculptSession.Create(stock, name, maxOps, maxTris);
                SculptReplayResult replay = session.Replay(args.Cancellation);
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
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp);
                SculptSession session = SculptSession.Load(path);

                if (session.Ops.Count >= session.MaxOps)
                    throw new CommandException(ResultCodes.PolicyRefused,
                        $"session already has {session.Ops.Count} ops (max_ops={session.MaxOps}); state unchanged");

                string labelOverride = args.Has("label") ? args.String("label") : null;
                SculptOp newOp;
                using (JsonDocument doc = SculptValidation.ParseJsonObjectText(args.String("op"), "op", out JsonElement root))
                    newOp = SculptOp.ParseForApply(root, session.NextOpId(), labelOverride, session.MaxTriangles);

                // Replay existing state first, then execute candidate op before committing to disk.
                SculptReplayResult current = session.Replay(args.Cancellation);
                SculptStepOutcome step = SculptOps.Execute(current.Mesh, current.Metrics, newOp, session.Ops.Count, session.MaxTriangles, args.Cancellation);

                session.Ops.Add(newOp);
                session.SaveAtomic(path);

                current.Steps.Add(step);
                current.Mesh = step.Mesh;
                current.Metrics = step.Metrics;
                if (step.Exactness != SculptExactness.Exact) {
                    current.AllExact = false;
                    current.BandCertifiedCount++;
                }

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
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp);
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
                SculptReplayResult replay = session.Replay(args.Cancellation);
                session.SaveAtomic(path);

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["undone_count"] = count;
                o["removed_op_ids"] = removed;
                o["clean"] = replay.Metrics.Clean;
                o["volume"] = replay.Metrics.Volume.HasValue ? MeshReport.Num(replay.Metrics.Volume.Value) : null;
                o["triangles"] = replay.Metrics.Triangles;
                o["metrics"] = replay.Metrics.ToJson();
                return o;
            };
            return c;
        }

        static Command SculptShow()
        {
            var c = new Command {
                Name = "sculpt_show",
                Description = "Replay a sculptor session and report its op log summary and full geometric metrics (bounding box, volume, genus, cleanliness).",
                ReadOnly = true
            };
            c.Params.Add(new Param("session", ParamType.String, "path to the session JSON file") { Required = true, Positional = true });
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string path = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp);
                SculptSession session = SculptSession.Load(path);
                SculptReplayResult replay = session.Replay(args.Cancellation);

                var opsArr = new JsonArray();
                foreach (SculptStepOutcome step in replay.Steps)
                    opsArr.Add(step.ToSummaryJson());

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["clean"] = replay.Metrics.Clean;
                o["volume"] = replay.Metrics.Volume.HasValue ? MeshReport.Num(replay.Metrics.Volume.Value) : null;
                o["triangles"] = replay.Metrics.Triangles;
                o["metrics"] = replay.Metrics.ToJson();
                o["ops"] = opsArr;
                return o;
            };
            return c;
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
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "optional timeout in milliseconds (0 = no extra limit)") { Default = 0 });
            c.Run = args => {
                string sessionPath = SculptValidation.ValidatePath(args.String("session"), "session", requireWithinWorkingDir: args.IsMcp);
                string outputPath = SculptValidation.ValidatePath(args.String("output"), "output", requireWithinWorkingDir: args.IsMcp);
                MeshFiles.CheckWritable(outputPath);

                SculptSession session = SculptSession.Load(sessionPath);
                SculptReplayResult replay = session.Replay(args.Cancellation);
                if (!replay.Metrics.Clean)
                    throw new CommandException(ResultCodes.OperationFailed,
                        $"refusing to export non-clean mesh ({replay.Metrics.NotCleanReason})");

                var warnings = new List<string>();
                MeshFiles.Write(outputPath, replay.Mesh, binary: args.Bool("binary"), warnings: warnings);
                long bytes = new FileInfo(outputPath).Length;

                JsonObject o = BuildSessionSummary(session, replay, args.String("session"));
                o["output"] = args.String("output");
                o["format"] = Path.GetExtension(outputPath).TrimStart('.').ToLowerInvariant();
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
                ["log_sha256"] = session.LogSha256()
            };
        }
    }
}
