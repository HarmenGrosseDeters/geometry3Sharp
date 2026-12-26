// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using g3;

namespace g3cli
{
    /// <summary>
    /// sweep: exact translational swept volume of a closed, outward-oriented tool mesh along a single translation or
    /// piecewise-linear polyline (ExactMeshSweptVolume, docs/internal/design/SWEPT_VOLUME.md), or direct unrounded subtraction
    /// from a closed workpiece mesh via BuildExactSweepCycle() + ExactMeshBoolean(Difference).
    /// </summary>
    public static partial class Commands
    {
        const int MaxSweepWaypoints = 50000;
        const int MaxSweepPathBytes = 4 * 1024 * 1024;
        const double MaxSweepCoord = 1e100;
        const long MaxCliCycleEntries = 2_000_000;
        const long MaxSubtractTriangleSegments = 250_000;

        static List<Vector3d> ParseSweepPath(string spec)
        {
            if (string.IsNullOrWhiteSpace(spec))
                throw new CommandException(ResultCodes.InvalidArguments, "'path' must not be empty");
            string text = spec.StartsWith("@")
                ? ReadBoundedRegularFile(spec.Substring(1), "path", MaxSweepPathBytes)
                : spec;
            if (text.Length > MaxSweepPathBytes)
                throw new CommandException(ResultCodes.InvalidArguments, $"'path': longer than {MaxSweepPathBytes} characters");

            JsonDocument doc;
            try { doc = JsonDocument.Parse(text, new JsonDocumentOptions() { MaxDepth = 8 }); }
            catch (JsonException e) { throw new CommandException(ResultCodes.InvalidArguments, $"'path': not valid JSON: {e.Message}"); }

            using (doc) {
                JsonElement root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Array)
                    throw new CommandException(ResultCodes.InvalidArguments, "'path' must be a JSON array of [x, y, z] waypoints");
                int count = root.GetArrayLength();
                if (count == 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'path' must contain at least one waypoint");
                if (count > MaxSweepWaypoints)
                    throw new CommandException(ResultCodes.InvalidArguments, $"'path' may contain at most {MaxSweepWaypoints} waypoints");

                var waypoints = new List<Vector3d>(count);
                int idx = 0;
                foreach (JsonElement ptEl in root.EnumerateArray()) {
                    if (ptEl.ValueKind != JsonValueKind.Array || ptEl.GetArrayLength() != 3)
                        throw new CommandException(ResultCodes.InvalidArguments, $"'path[{idx}]' must be [x, y, z]");
                    double[] coords = new double[3];
                    int cIdx = 0;
                    foreach (JsonElement coord in ptEl.EnumerateArray()) {
                        if (coord.ValueKind != JsonValueKind.Number || !coord.TryGetDouble(out double cv) || !double.IsFinite(cv) || Math.Abs(cv) > MaxSweepCoord)
                            throw new CommandException(ResultCodes.InvalidArguments, $"'path[{idx}][{cIdx}]' must be a finite number in [-{MaxSweepCoord}, {MaxSweepCoord}]");
                        coords[cIdx++] = cv;
                    }
                    waypoints.Add(new Vector3d(coords[0], coords[1], coords[2]));
                    idx++;
                }
                return waypoints;
            }
        }

        static double ReadFiniteSweepCoord(Args args, string name)
        {
            double v = args.Number(name);
            if (!double.IsFinite(v) || Math.Abs(v) > MaxSweepCoord)
                throw new CommandException(ResultCodes.InvalidArguments, $"'{name}' must be a finite number in [-{MaxSweepCoord}, {MaxSweepCoord}]");
            return v;
        }

        static Command Sweep()
        {
            var c = new Command() {
                Name = "sweep",
                Description = "Exact polyhedral translational swept volume (ExactMeshSweptVolume, M ⊕ polyline) of a closed, outward-oriented " +
                    "tool mesh along a single translation (dx, dy, dz) or polyline (path: JSON [[x,y,z],...] or @file.json). Resolves arbitrary " +
                    "self-intersections and preserves internal voids via exact 2-cycle cancellation and ExactMeshBoolean (w > 0). " +
                    "With subtract, builds the unrounded world-space 2-cycle (BuildExactSweepCycle) and subtracts it from the workpiece in one " +
                    "ExactMeshBoolean(Difference) with one final rounding. Rigid rotations are not implemented in this version.",
            };
            c.Params.Add(Input("input", "closed, outward-oriented tool mesh file"));
            c.Params.Add(Output());
            c.Params.Add(new Param("dx", ParamType.Number, "single-segment X translation in mesh units (mutually exclusive with path)"));
            c.Params.Add(new Param("dy", ParamType.Number, "single-segment Y translation in mesh units (mutually exclusive with path)"));
            c.Params.Add(new Param("dz", ParamType.Number, "single-segment Z translation in mesh units (mutually exclusive with path)"));
            c.Params.Add(new Param("path", ParamType.String, "JSON array of waypoints [[x,y,z], ...] or '@file.json' (mutually exclusive with dx/dy/dz)"));
            c.Params.Add(new Param("subtract", ParamType.String, "optional closed workpiece mesh file: subtract the unrounded sweep 2-cycle in one ExactMeshBoolean(Difference)"));
            c.Params.Add(SafeRounding());
            c.Params.Add(SimplifyFlatRegions());
            c.Params.Add(new Param("track_segments", ParamType.Boolean, "tag output triangles with source segment group ids (0 = start pose, k+1 = segment k; not valid with subtract)") { Default = false });
            c.Params.Add(new Param("batch_segments", ParamType.Integer, "chunk threshold for the balanced merge tree (0 = single arrangement; library default 16)") { Default = 16 });
            c.Params.Add(new Param("max_pieces", ParamType.Integer, "optional arrangement piece budget forwarded per ExactMeshBoolean call (0 = unlimited; CLI int cap)") { Default = 0 });
            c.Params.Add(new Param("repair_retry_orders", ParamType.Integer, "rounding repair edit-order retries, 0..3 (library default 0)") { Default = 0 });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Params.Add(new Param("timeout_ms", ParamType.Integer,
                "optional cooperative cancellation timeout in milliseconds (0 = no extra limit); over MCP the server's --timeout-ms still applies, the shorter one wins"));
            c.Run = args => {
                string outputPath = args.String("output");
                MeshFiles.CheckWritable(outputPath);

                bool hasPath = args.Has("path");
                bool hasDelta = args.Has("dx") || args.Has("dy") || args.Has("dz");
                if (hasPath && hasDelta)
                    throw new CommandException(ResultCodes.InvalidArguments, "give 'path' or 'dx'/'dy'/'dz', not both");
                if (!hasPath && !hasDelta)
                    throw new CommandException(ResultCodes.InvalidArguments, "give either 'path' or at least one of 'dx', 'dy', 'dz'");

                int batchSegments = args.Integer("batch_segments");
                if (batchSegments < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'batch_segments' must be >= 0");
                int maxPieces = args.Integer("max_pieces");
                if (maxPieces < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_pieces' must be >= 0");
                int retryOrders = args.Integer("repair_retry_orders");
                if (retryOrders < 0 || retryOrders > 3)
                    throw new CommandException(ResultCodes.InvalidArguments, "'repair_retry_orders' must be in 0..3");

                bool hasSubtract = args.Has("subtract");
                bool trackSegments = args.Bool("track_segments");
                if (trackSegments && hasSubtract)
                    throw new CommandException(ResultCodes.InvalidArguments, "'track_segments' cannot be combined with 'subtract'");

                string pathSpec = hasPath ? args.String("path") : null;
                if (hasPath && pathSpec.StartsWith("@")) {
                    string pathFile = pathSpec.Substring(1);
                    if (string.IsNullOrWhiteSpace(pathFile))
                        throw new CommandException(ResultCodes.InvalidArguments, "'path' file must not be empty");
                    if (SafeSamePath(pathFile, outputPath, "path"))
                        throw new CommandException(ResultCodes.InvalidArguments, "'path' file and 'output' must not be the same path");
                }

                string subtractPath = hasSubtract ? args.String("subtract") : null;
                if (hasSubtract) {
                    if (string.IsNullOrWhiteSpace(subtractPath))
                        throw new CommandException(ResultCodes.InvalidArguments, "'subtract' file must not be empty");
                    if (SafeSamePath(subtractPath, outputPath, "subtract"))
                        throw new CommandException(ResultCodes.InvalidArguments, "'subtract' file and 'output' must not be the same path");
                }

                List<Vector3d> waypoints;
                if (hasPath) {
                    waypoints = ParseSweepPath(pathSpec);
                } else {
                    double dx = args.Has("dx") ? ReadFiniteSweepCoord(args, "dx") : 0.0;
                    double dy = args.Has("dy") ? ReadFiniteSweepCoord(args, "dy") : 0.0;
                    double dz = args.Has("dz") ? ReadFiniteSweepCoord(args, "dz") : 0.0;
                    waypoints = new List<Vector3d>() { Vector3d.Zero, new Vector3d(dx, dy, dz) };
                }

                args.Cancellation.ThrowIfCancellationRequested();
                var warnings = new List<string>();
                DMesh3 tool = MeshFiles.Read(args.String("input"), warnings);
                args.Cancellation.ThrowIfCancellationRequested();

                bool safeRounding = args.Bool("safe_rounding");
                bool simplifyFlat = args.Bool("simplify_flat_regions");
                bool selfInt = args.Bool("self_intersections");

                var op = new ExactMeshSweptVolume(tool, waypoints) {
                    SafeRounding = safeRounding,
                    SimplifyFlatRegions = simplifyFlat,
                    TrackSegmentGroups = trackSegments,
                    BatchSegments = batchSegments,
                    MaxPieces = maxPieces,
                    MaxCycleEntries = MaxCliCycleEntries,
                    RepairRetryOrders = retryOrders,
                    Cancellation = args.Cancellation,
                };

                if (hasSubtract) {
                    int distinctSegs = CountDistinctSegments(waypoints);
                    if ((long)tool.TriangleCount * distinctSegs > MaxSubtractTriangleSegments) {
                        throw new CommandException(ResultCodes.OperationFailed,
                            $"sweep subtract input exceeds CLI memory limit ({tool.TriangleCount} triangles x {distinctSegs} segments > {MaxSubtractTriangleSegments})",
                            new JsonObject() { ["sweep_status"] = "budget_exceeded" });
                    }
                    DMesh3 workpiece = MeshFiles.Read(subtractPath, warnings);
                    args.Cancellation.ThrowIfCancellationRequested();

                    DMesh3 cycle = op.BuildExactSweepCycle(out SweepStatus cycleStatus, out string cycleError);
                    if (cycle == null) {
                        if (cycleStatus == SweepStatus.Cancelled || args.Cancellation.IsCancellationRequested)
                            throw new OperationCanceledException();
                        throw new CommandException(ResultCodes.OperationFailed,
                            "sweep cycle failed (" + cycleStatus + "): " + cycleError,
                            new JsonObject() { ["sweep_status"] = ToSnake(cycleStatus.ToString()) });
                    }
                    if (cycle.TriangleCount == 0)
                        throw new CommandException(ResultCodes.OperationFailed,
                            "sweep cycle is empty",
                            new JsonObject() { ["sweep_status"] = "invalid_input" });

                    args.Cancellation.ThrowIfCancellationRequested();
                    var diffOp = new ExactMeshBoolean(workpiece, cycle, ExactMeshBoolean.Operations.Difference) {
                        SafeRounding = safeRounding,
                        StrictRounding = safeRounding,
                        SimplifyFlatRegions = simplifyFlat,
                        MaxPieces = maxPieces,
                        RoundingRetryOrders = retryOrders,
                        Cancellation = args.Cancellation,
                    };
                    if (!diffOp.Compute()) {
                        if (diffOp.Status == ExactMeshBoolean.BooleanStatus.Cancelled || args.Cancellation.IsCancellationRequested)
                            throw new OperationCanceledException();
                        JsonObject failData = BooleanFailure(diffOp);
                        failData["sweep_status"] = "subtract_failed";
                        throw new CommandException(ResultCodes.OperationFailed,
                            "sweep subtract failed (" + diffOp.Status + "): " + diffOp.Error, failData);
                    }

                    MeshFiles.Write(outputPath, diffOp.Result, args.Bool("binary"), warnings: warnings);
                    var res = new JsonObject() {
                        ["input"] = args.String("input"),
                        ["output"] = outputPath,
                        ["mode"] = "subtract",
                        ["subtract"] = subtractPath,
                        ["waypoints"] = waypoints.Count,
                        ["segments"] = CountDistinctSegments(waypoints),
                        ["cancelled_triangle_pairs"] = (JsonNode)null,
                        ["used_batched_tree"] = false,
                        ["contacts"] = diffOp.Contacts,
                        ["rounding_clean"] = diffOp.RoundingClean,
                        ["sweep_status"] = "success",
                        ["boolean"] = BooleanInfo(diffOp),
                        ["input_mesh"] = MeshReport.Metrics(tool, selfInt),
                        ["mesh"] = MeshReport.Metrics(diffOp.Result, selfInt),
                        ["warnings"] = Warnings(warnings),
                    };
                    return res;
                }

                if (!op.Compute()) {
                    if (op.Status == SweepStatus.Cancelled || args.Cancellation.IsCancellationRequested)
                        throw new OperationCanceledException();
                    throw new CommandException(ResultCodes.OperationFailed,
                        "sweep failed (" + op.Status + "): " + op.Error,
                        new JsonObject() { ["sweep_status"] = ToSnake(op.Status.ToString()) });
                }

                MeshFiles.Write(outputPath, op.Result, args.Bool("binary"), groups: trackSegments, warnings: warnings);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = outputPath,
                    ["mode"] = "sweep",
                    ["waypoints"] = waypoints.Count,
                    ["segments"] = op.SegmentCount,
                    ["cancelled_triangle_pairs"] = op.CancelledTrianglePairs,
                    ["used_batched_tree"] = op.UsedBatchedTree,
                    ["contacts"] = op.Contacts,
                    ["rounding_clean"] = op.RoundingClean,
                    ["sweep_status"] = ToSnake(op.Status.ToString()),
                    ["input_mesh"] = MeshReport.Metrics(tool, selfInt),
                    ["mesh"] = MeshReport.Metrics(op.Result, selfInt),
                    ["warnings"] = Warnings(warnings),
                };
            };
            return c;
        }

        static bool SafeSamePath(string a, string b, string paramName)
        {
            try {
                return SamePath(a, b);
            } catch (Exception e) {
                throw new CommandException(ResultCodes.InvalidArguments, $"'{paramName}': invalid path '{a}': {e.Message}");
            }
        }

        static int CountDistinctSegments(List<Vector3d> waypoints)
        {
            int segs = 0;
            for (int i = 1; i < waypoints.Count; ++i) {
                Vector3d a = waypoints[i - 1];
                Vector3d b = waypoints[i];
                if ((a.x == 0.0 ? 0.0 : a.x) != (b.x == 0.0 ? 0.0 : b.x)
                    || (a.y == 0.0 ? 0.0 : a.y) != (b.y == 0.0 ? 0.0 : b.y)
                    || (a.z == 0.0 ? 0.0 : a.z) != (b.z == 0.0 ? 0.0 : b.z))
                    segs++;
            }
            return segs;
        }
    }
}
