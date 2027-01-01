// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using g3;
using gs;

namespace g3cli
{
    /// <summary>
    /// The operations on mesh files, shared by the CLI (subcommands) and the MCP server (tools). Each one
    /// reads its inputs, runs the operation and returns a JSON object; Run() turns every failure into a
    /// result with an error code, it never throws.
    /// </summary>
    public static partial class Commands
    {
        public static readonly List<Command> All = new List<Command>() {
            Measure(), Repair(), Boolean(), Resolve(), Remesh(), Simplify(), Uv(), Convert(), Mesh2d(), Query2d(), Slope(), Dgm(), DgmTin(), CellVolumes(),
            Fidelity(), Quality(), DeviationCommand(), Thickness(), Fit(), Wrap(), Geodesic(), Query3d(), Polygon2dCommand(), PolygonSolidsCommand(), Curvature(), Offset(), Hull2d(), Tpms(), TetMesh(), Quad(),
            SolidBoolean(), SolidBooleanDiagnose(), SheetExtend(), SheetExtendDiagnose(), PassageWrapCommand(), Sweep(), MiteredOffset(), TerrainBasinsCommand(), ContoursCommand(), ProfileCommand(), Hull3d(), PlaneCut(), Partition(), ToleranceBoolean(), Icp(), PointCloud(), RemeshQuality(), Deform(), Smooth(), SvgExport(), QaCommand(), ConvexDecompCommand()
        };

        public static Command Find(string name)
        {
            return All.FirstOrDefault(c => c.Name == name);
        }

        public static string Version {
            get {
                var v = typeof(Commands).Assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()?.InformationalVersion ?? "0.0.0";
                int plus = v.IndexOf('+');
                return plus >= 0 ? v.Substring(0, plus) : v;
            }
        }


        /// <summary>
        /// Runs a command on already validated arguments: { "command", "status", "code", ... }, with
        /// "message" if status is "error". Never throws.
        /// </summary>
        public static JsonObject Run(Command cmd, Args args)
        {
            var sw = Stopwatch.StartNew();
            JsonObject result;
            CancellationTokenSource timeoutCts = null, linkedCts = null;
            CancellationToken prevToken = args.Cancellation;
            try {
                if (args.Has("timeout_ms")) {
                    int timeoutMs = args.Integer("timeout_ms");
                    if (timeoutMs < 0)
                        throw new CommandException(ResultCodes.InvalidArguments, "'timeout_ms' must be >= 0");
                    if (timeoutMs > 0) {
                        // (on the clock of the call, args.Clock; linked to a caller's token, eg the MCP server's limit, so the
                        // shorter one wins)
                        timeoutCts = new CancellationTokenSource(TimeSpan.FromMilliseconds(timeoutMs), args.Clock);
                        if (prevToken != CancellationToken.None)
                            linkedCts = CancellationTokenSource.CreateLinkedTokenSource(prevToken, timeoutCts.Token);
                        args.Cancellation = (linkedCts ?? timeoutCts).Token;
                    }
                }
                result = cmd.Run(args);
                result = Ok(cmd.Name, result);
            } catch (CommandException e) {
                result = Error(cmd.Name, e);
            } catch (OperationCanceledException) {
                result = Error(cmd.Name, ResultCodes.Cancelled, "operation cancelled (timeout or cancellation requested)");
            } catch (Exception e) {
                result = Error(cmd.Name, ResultCodes.InternalError, e.GetType().Name + ": " + e.Message);
            } finally {
                args.Cancellation = prevToken;
                linkedCts?.Dispose();
                timeoutCts?.Dispose();
            }
            result["elapsed_ms"] = sw.ElapsedMilliseconds;
            return result;
        }

        public static JsonObject Ok(string command, JsonObject data)
        {
            var o = new JsonObject() { ["command"] = command, ["status"] = "ok", ["code"] = ResultCodes.Ok };
            foreach (var kv in data.ToList()) {
                data.Remove(kv.Key);
                o[kv.Key] = kv.Value;
            }
            return o;
        }

        public static JsonObject Error(string command, string code, string message)
        {
            return new JsonObject() { ["command"] = command, ["status"] = "error", ["code"] = code, ["message"] = message };
        }

        public static JsonObject Error(string command, CommandException e)
        {
            JsonObject result = Error(command, e.Code, e.Message);
            if (e.Data != null)
                foreach (var kv in e.Data.ToList()) {
                    e.Data.Remove(kv.Key);
                    if (result.ContainsKey(kv.Key) == false) result[kv.Key] = kv.Value;
                }
            return result;
        }


        // ---- parameters used by several commands ----

        static Param Input(string name = "input", string what = "input mesh file") =>
            new Param(name, ParamType.String, what + " (" + string.Join(", ", MeshFiles.ReadFormats) + ")") { Required = true, Positional = true };
        static Param Output() =>
            new Param("output", ParamType.String, "output mesh file, the format follows the extension (" + string.Join(", ", MeshFiles.WriteFormats) + ")") { Required = true, Positional = true };
        static Param Binary() =>
            new Param("binary", ParamType.Boolean, "write STL and PLY as binary (false: ASCII)") { Default = true };
        static Param SelfIntersections() =>
            new Param("self_intersections", ParamType.Boolean, "count self-intersecting triangle pairs (exact) in the reported metrics") { Default = true };
        static Param Deviation() =>
            new Param("deviation", ParamType.Boolean, "report the Hausdorff distance between input and result") { Default = false };


        static JsonObject Hausdorff(DMesh3 a, DMesh3 b, double tolerance = 0)
        {
            var h = new MeshHausdorffDistance(a, b) { Tolerance = tolerance };
            bool ok = h.Compute();
            if (ok == false)
                return null;
            return new JsonObject() {
                ["distance"] = MeshReport.Num(h.UpperBound),
                ["lower_bound"] = MeshReport.Num(h.LowerBound),
                ["upper_bound"] = MeshReport.Num(h.UpperBound),
                ["converged"] = h.Converged,
                ["worst_point"] = MeshReport.Vec(h.WorstPoint),
                ["worst_point_on"] = h.WorstPointOnB ? "b" : "a",
            };
        }

        static JsonArray Warnings(List<string> warnings)
        {
            return new JsonArray(warnings.Distinct().Take(20).Select(w => (JsonNode)w).ToArray());
        }


        // ---- measure ----

        static Command Measure()
        {
            var c = new Command() {
                Name = "measure",
                ReadOnly = true,
                Description = "Measure a mesh: counts, components, closedness, volume, area, bounds, genus, " +
                    "degenerate triangles, bowties, inconsistently oriented edges, inside-out components, self-intersections (exact) and whether it is a clean solid. " +
                    "With 'compare', also the certified Hausdorff distance to a second mesh.",
            };
            c.Params.Add(Input());
            c.Params.Add(new Param("compare", ParamType.String, "second mesh file: report the symmetric Hausdorff distance to it"));
            c.Params.Add(new Param("tolerance", ParamType.Number, "absolute tolerance of the Hausdorff distance (default 1e-4 of the bounding box diagonal)"));
            c.Params.Add(SelfIntersections());
            c.Run = args => {
                var warnings = new List<string>();
                DMesh3 mesh = MeshFiles.Read(args.String("input"), warnings);
                DMesh3 other = args.Has("compare") ? MeshFiles.Read(args.String("compare"), warnings) : null;
                var o = new JsonObject() { ["input"] = args.String("input") };
                o["mesh"] = MeshReport.Metrics(mesh, args.Bool("self_intersections"));
                if (other != null) {
                    double tol = args.Has("tolerance") ? args.Number("tolerance") : 0;
                    if (tol < 0)
                        throw new CommandException(ResultCodes.InvalidArguments, "'tolerance' must be >= 0");
                    o["compare"] = args.String("compare");
                    o["hausdorff"] = Hausdorff(mesh, other, tol)
                        ?? throw new CommandException(ResultCodes.OperationFailed, "Hausdorff distance failed (non-finite coordinates)");
                }
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }


        // ---- repair ----

        static Command Repair()
        {
            var c = new Command() {
                Name = "repair",
                Description = "Repair a mesh into a closed solid. 'robust' (default, MeshRobustRepair): MeshAutoRepair with post-repair cleanup, " +
                    "and if the result is still not clean (closed, manifold, no degenerate or inside-out parts, no self-intersections) or lost volume, " +
                    "its self-intersections resolved exactly (keeps the geometry), and if that is not clean either a winding-number solidify " +
                    "fallback (remeshes). 'auto' (MeshAutoRepair): keeps the input triangles, may leave problems.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("method", ParamType.String, "repair method") { Default = "robust", Enum = new[] { "robust", "auto" } });
            c.Params.Add(new Param("tolerance", ParamType.Number, "absolute weld / crack-closing tolerance of MeshAutoRepair (default 1e-8 of the bounding box diagonal of the triangles; exactly 1e-6 counts as the default)"));
            c.Params.Add(new Param("solidify_resolution", ParamType.Integer, "robust: grid cells along the bounding box diagonal of the solidify fallback, 8..2048") { Default = 128 });
            c.Params.Add(new Param("min_volume_iou", ParamType.Number, "robust: minimum volume IoU of the repair with the input before falling back (0 = no check)") { Default = 0.99 });
            c.Params.Add(new Param("exact_resolve", ParamType.Boolean, "robust: before the solidify, resolve the self-intersections exactly (ExactMeshBoolean.Resolve)") { Default = true });
            c.Params.Add(new Param("exact_resolve_max_pairs", ParamType.Integer, "robust: skip the exact resolve for meshes with more self-intersecting triangle pairs than this (0 = no limit)") { Default = 200000 });
            c.Params.Add(new Param("exact_resolve_max_pieces", ParamType.Integer, "robust: above exact_resolve_max_pairs, try the exact resolve after all if its arrangement has at most this many pieces, eg 2000000 (MeshRobustRepair.ExactResolveMaxPieces; can take minutes and several GB; 0 = not tried)") { Default = 0 });
            c.Params.Add(new Param("safe_rounding", ParamType.Boolean, "robust: the exact resolve repairs the self-intersections and slivers that rounding leaves (MeshRobustRepair.SafeRounding); " +
                "false: the cleanup collapses slivers and the resolve is repeated") { Default = true });
            c.Params.Add(new Param("alpha_wrap", ParamType.Boolean, "robust: last resort, alpha wrap the mesh if the solidify fails or is not clean (MeshRobustRepair.AlphaWrapFallback), or if the solidify filled a large open space such as an attic (WrapInput)") { Default = true });
            c.Params.Add(new Param("simplify_alpha_wrap", ParamType.Boolean, "robust: simplify the alpha wrap, kept only if clean and certified within half the wrap offset of the unsimplified wrap") { Default = true });
            c.Params.Add(new Param("exact_resolve_rounds", ParamType.Integer, "robust: resolves of the exact stage at most (rounding the new vertices to double can create tiny self-intersections: resolve again), 1..64") { Default = 4 });
            c.Params.Add(new Param("wrap_relative_alpha", ParamType.Number, "robust alpha wrap fallback: alpha = bounding box diagonal / this value, 1..1e6") { Default = 300.0 });
            c.Params.Add(new Param("wrap_relative_offset", ParamType.Number, "robust alpha wrap fallback: offset = bounding box diagonal / this value, 1..1e6") { Default = 3000.0 });
            c.Params.Add(new Param("refuse_wrap_missing_volume", ParamType.Boolean, "robust alpha wrap fallback: refuse a wrap that leaves out more than 5 % of the input's solid (it passed openings wider than alpha), " +
                "after a try with alpha and offset x2 and x4 (MeshRobustRepair.RefuseWrapMissingVolume)") { Default = false });
            c.Params.Add(new Param("alpha_wrap_quality_pass", ParamType.Boolean, "robust alpha wrap fallback: improve the triangle quality after the simplification (about 30 % more time, adds little)") { Default = false });
            c.Params.Add(new Param("wrap_target_triangles", ParamType.Integer, "robust alpha wrap fallback: reduce the simplified wrap further to at most this many triangles, with the wrap's guarantees kept (0 = off; MeshRobustRepair.WrapTargetTriangles; takes precedence over wrap_target_factor)") { Default = 0 });
            c.Params.Add(new Param("measure_result_iou", ParamType.Boolean, "robust: also report result_volume_iou, the volume IoU of the final result against the input (MeshRobustRepair.MeasureResultVolumeIoU; a diagnostic, not a check: the result is the same; costs about 15-25 % of the time on a clean or resolved input)") { Default = false });
            c.Params.Add(new Param("wrap_target_factor", ParamType.Number, "robust alpha wrap fallback: the target as a factor of the input's triangle count, eg 1 (0 = off; MeshRobustRepair.WrapTargetFactor)") { Default = 0.0 });
            c.Params.Add(new Param("wrap_target_max_distance", ParamType.Number, "robust alpha wrap fallback: distance in wrap offsets within which the reduction to the target is certified of the unsimplified wrap, at least 0.5 (a larger one reaches fewer triangles)") { Default = 0.5 });
            c.Params.Add(new Param("passthrough_clean_parts", ParamType.Boolean, "robust: a closed component that is clean on its own and whose bounding box meets no other component is passed through untouched, an input that is clean as a whole as it is, unless 'tolerance' is set (false: the whole input goes through the stages)") { Default = true });
            c.Params.Add(new Param("separate_fraction", ParamType.Number, "robust exact stage: how far vertices at the same position are moved towards the centroid of their neighbours to separate touching sheets, in (0, 1)") { Default = 1e-4 });
            AddRoundingTolerances(c, repair: true);
            c.Params.Add(new Param("check_lost_components", ParamType.Boolean, "robust: a result that lost a connected component of the input (eg a small part of an assembly) falls back like one that lost volume; " +
                "needs min_volume_iou > 0") { Default = false });
            c.Params.Add(new Param("reject_topology_change", ParamType.Boolean, "robust: reject an exact resolve whose genus differs from the mesh it resolved (the fallbacks run instead)") { Default = false });
            c.Params.Add(new Param("refuse_filled_hollows", ParamType.Boolean, "robust: refuse a result that fills a hollow space of the input whose wall could not be put back (false: only count it in hollow_spaces_filled, " +
                "eg for a print where only the outside counts)") { Default = true });
            c.Params.Add(new Param("wrap_input", ParamType.String, "robust: which files get the alpha wrap of the file as it is in place of a repair (MeshRobustRepair.WrapInput): none, filled_spaces (files whose repair is refused, and those where the grid step filled a large open space, eg an attic), surface_files (these, and files that are mostly surfaces without thickness), surface_files_and_failures (these, and files whose repair loses surface). The wrap is an outer shape around the surfaces, not a repair") { Default = "filled_spaces", Enum = WrapInputs });
            c.Params.Add(new Param("max_lost_surface_share", ParamType.Number, "robust: refuse a result that lost more than this share of the input's surface (MeshRobustRepair.MaxLostSurfaceShare; 1: never)") { Default = 0.1 });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                if (args.Has("tolerance") && args.Number("tolerance") <= 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'tolerance' must be > 0");
                if (args.Integer("solidify_resolution") < 8 || args.Integer("solidify_resolution") > 2048)
                    throw new CommandException(ResultCodes.InvalidArguments, "'solidify_resolution' must be in 8..2048");
                double minVolIoU = args.Number("min_volume_iou");
                if (!double.IsFinite(minVolIoU) || minVolIoU < 0 || minVolIoU > 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "'min_volume_iou' must be in 0..1");
                var rounding = RoundingTolerances(args);
                if (args.Integer("exact_resolve_max_pairs") < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'exact_resolve_max_pairs' must be >= 0");
                if (args.Integer("exact_resolve_max_pieces") < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'exact_resolve_max_pieces' must be >= 0");
                if (args.Bool("check_lost_components") && minVolIoU <= 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'check_lost_components' needs min_volume_iou > 0");
                int resolveRounds = args.Integer("exact_resolve_rounds");
                if (resolveRounds < 1 || resolveRounds > 64)
                    throw new CommandException(ResultCodes.InvalidArguments, "'exact_resolve_rounds' must be in 1..64");
                foreach (string name in new[] { "wrap_relative_alpha", "wrap_relative_offset" })
                    if (!(args.Number(name) >= 1 && args.Number(name) <= 1e6))
                        throw new CommandException(ResultCodes.InvalidArguments, "'" + name + "' must be in 1..1e6");
                if (args.Integer("wrap_target_triangles") < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'wrap_target_triangles' must be >= 0");
                if (!(args.Number("wrap_target_factor") >= 0 && args.Number("wrap_target_factor") <= 1e6))
                    throw new CommandException(ResultCodes.InvalidArguments, "'wrap_target_factor' must be in 0..1e6");
                if (!(args.Number("wrap_target_max_distance") >= 0.5 && args.Number("wrap_target_max_distance") <= 1e6))
                    throw new CommandException(ResultCodes.InvalidArguments, "'wrap_target_max_distance' must be in 0.5..1e6");
                double separate = args.Number("separate_fraction");
                if (!(separate > 0 && separate < 1))
                    throw new CommandException(ResultCodes.InvalidArguments, "'separate_fraction' must be in (0, 1)");
                if (!(args.Number("max_lost_surface_share") >= 0 && args.Number("max_lost_surface_share") <= 1))
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_lost_surface_share' must be in 0..1");

                var warnings = new List<string>();
                DMesh3 mesh = MeshFiles.Read(args.String("input"), warnings);
                bool selfInt = args.Bool("self_intersections");
                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = args.String("output"), ["method"] = args.String("method") };
                o["input_mesh"] = MeshReport.Metrics(mesh, selfInt);

                Action<MeshAutoRepair> configure = r => {
                    if (args.Has("tolerance"))
                        r.RepairTolerance = args.Number("tolerance");
                };

                DMesh3 result;
                if (args.String("method") == "auto") {
                    var ignoredRobust = c.Params
                        .Select(p => p.Name)
                        .Where(n => n != "input" && n != "output" && n != "method" && n != "tolerance" && n != "self_intersections" && n != "binary" && n != "timeout_ms" && args.WasProvided(n))
                        .ToList();
                    if (ignoredRobust.Count > 0)
                        warnings.Add($"method 'auto' ignores robust-only options: {string.Join(", ", ignoredRobust)}");
                    var repair = new MeshAutoRepair(new DMesh3(mesh)) { CheckSelfIntersections = false };   // (the result is checked below)
                    configure(repair);
                    // (false also where nothing is left, which the check below says)
                    if (repair.Apply() == false && repair.Mesh.TriangleCount > 0)
                        throw new CommandException(ResultCodes.OperationFailed, "MeshAutoRepair failed");
                    result = repair.Mesh;
                    // (additive: the walls of hollow spaces that stay hollow, those of them that may be solids turned wrong, and those that are filled because too little of the wall was left)
                    o["hollow_spaces_kept"] = repair.KeptHollowSpaces;
                    o["hollow_spaces_doubtful"] = repair.DoubtfulHollowSpaces;
                    o["hollow_spaces_unclear"] = repair.UnclearHollowSpaces;
                    if (repair.DoubtfulHollowSpaces > 0)
                        warnings.Add(repair.DoubtfulHollowSpaces + " hollow space(s) may be solid parts that are only turned wrong in the input: other parts of it are turned both ways, or the wall reaches out of the solid around it; or they were open to the outside and got a lid");
                    if (repair.UnclearHollowSpaces > 0)
                        warnings.Add(repair.UnclearHollowSpaces + " part(s) may be walls of hollow spaces, but too little of them is left to say so: they are filled");
                } else {
                    var repair = new MeshRobustRepair(new DMesh3(mesh)) {
                        ExactResolveRounds = resolveRounds,
                        WrapRelativeAlpha = args.Number("wrap_relative_alpha"),
                        WrapRelativeOffset = args.Number("wrap_relative_offset"),
                        RefuseWrapMissingVolume = args.Bool("refuse_wrap_missing_volume"),
                        AlphaWrapQualityPass = args.Bool("alpha_wrap_quality_pass"),
                        PassThroughCleanParts = args.Bool("passthrough_clean_parts"),
                        SeparateFraction = separate,
                        SolidifyResolution = args.Integer("solidify_resolution"),
                        MinVolumeIoU = minVolIoU,
                        CheckSelfIntersections = true,        // (the repair's own check; --self-intersections=false only skips the count in the reported metrics, #1834)
                        ExactResolve = args.Bool("exact_resolve"),
                        ExactResolveMaxPairs = args.Integer("exact_resolve_max_pairs"),
                        ExactResolveMaxPieces = args.Integer("exact_resolve_max_pieces"),
                        SafeRounding = args.Bool("safe_rounding"),
                        AlphaWrapFallback = args.Bool("alpha_wrap"),
                        SimplifyAlphaWrap = args.Bool("simplify_alpha_wrap"),
                        WrapTargetTriangles = args.Integer("wrap_target_triangles"),
                        WrapTargetFactor = args.Number("wrap_target_factor"),
                        MeasureResultVolumeIoU = args.Bool("measure_result_iou"),
                        WrapTargetMaxDistance = args.Number("wrap_target_max_distance"),
                        CheckLostComponents = args.Bool("check_lost_components"),
                        RejectTopologyChange = args.Bool("reject_topology_change"),
                        RefuseFilledHollows = args.Bool("refuse_filled_hollows"),
                        MaxLostSurfaceShare = args.Number("max_lost_surface_share"),
                        WrapInput = WrapInputOf(args.String("wrap_input")),
                        RoundingMaxDisplacement = rounding.MaxDisplacement, RoundingUlpFactor = rounding.UlpFactor,
                        RoundingAbsoluteTolerance = rounding.AbsoluteTolerance, StrictRounding = rounding.Strict,
                        RoundingMaxPairTests = rounding.MaxPairTests, RoundingPairTestsDefectScale = rounding.DefectScale,
                        RoundingPairTestsMaxGrowth = rounding.MaxGrowth,
                        ConfigureRepair = args.Has("tolerance") ? configure : null,       // (a configure that sets nothing would keep a clean input from being passed through, #1337)
                    };
                    if (repair.Apply() == false) {
                        var refused = new JsonObject() {
                            // (additive, #3499: the parts of the input that the refused result lacks)
                            ["lost_parts"] = LostPartsJson(repair), ["lost_part_count"] = repair.LostPartsSearched ? repair.LostParts.Count : null,
                            ["result_reason"] = repair.ResultReason == "" ? null : repair.ResultReason, ["result_code"] = ReasonCode(repair.ResultReason),
                            ["fallback_reason"] = repair.FallbackReason == "" ? null : repair.FallbackReason,
                            ["exact_resolve_reason"] = repair.ExactResolveReason == "" ? null : repair.ExactResolveReason,
                            ["exact_resolve_code"] = ReasonCode(repair.ExactResolveReason),
                        };
                        AddLosses(refused, repair);
                        throw new CommandException(ResultCodes.OperationFailed,
                            "MeshRobustRepair failed" + (repair.ResultReason != "" && repair.ResultReason != "not repaired" ? ": " + repair.ResultReason
                                : repair.FallbackReason != "" ? " (repair result: " + repair.FallbackReason + ", solidify gave no surface)" : "") + LostPartsText(repair) + LostSurfaceText(repair), refused);
                    }
                    result = repair.Mesh;
                    o["used_exact_resolve"] = repair.UsedExactResolve;
                    // genus of the mesh the exact stage resolved and of its result (null without the exact stage or where
                    // the genus is not defined); a warning where a component gained or lost handles
                    o["genus_before"] = MeshReport.Num(repair.GenusBefore);
                    o["genus_after"] = MeshReport.Num(repair.GenusAfter);
                    if (repair.TopologyChanged)
                        warnings.Add("the exact resolve changed the genus from " + repair.GenusBefore.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                            " to " + repair.GenusAfter.ToString(System.Globalization.CultureInfo.InvariantCulture) + " (self-overlapping parts form handles or tunnels)");
                    o["exact_resolve_reason"] = repair.ExactResolveReason == "" ? null : repair.ExactResolveReason;
                    o["used_solidify"] = repair.UsedSolidify;
                    o["fallback_reason"] = repair.FallbackReason == "" ? null : repair.FallbackReason;
                    o["volume_iou"] = MeshReport.Num(repair.RepairVolumeIoU);
                    o["used_input"] = repair.UsedInput;
                    // (additive: the stage that produced the result, and its volume IoU against the input, null unless --measure-result-iou)
                    o["result_path"] = repair.ResultPath.ToString();
                    o["result_volume_iou"] = MeshReport.Num(repair.ResultVolumeIoU);
                    // (additive, #3248: the surface of the input that the result is known to have lost; the repair stays a success)
                    AddLosses(o, repair);
                    string lost = LossWarning(repair);
                    if (lost != "") warnings.Add(lost);
                    if (repair.InputWrapReason != "") warnings.Add(repair.InputWrapWarning);
                    if (repair.NextStep != "") warnings.Add(NextStepText(repair));
                    o["solidify_reason"] = repair.SolidifyReason == "" ? null : repair.SolidifyReason;
                    o["used_alpha_wrap"] = repair.UsedAlphaWrap;
                    o["alpha_wrap_triangles"] = repair.AlphaWrapTriangles;
                    o["alpha_wrap_simplified"] = repair.AlphaWrapSimplified;
                    o["alpha_wrap_quality_improved"] = repair.AlphaWrapQualityImproved;
                    // (the opt-in triangle target of the wrap: the target asked for, the count reached, what limits it; 0 / 0 / null without one)
                    o["alpha_wrap_target"] = repair.AlphaWrapTarget;
                    o["alpha_wrap_target_reached"] = repair.AlphaWrapTargetReached;
                    o["alpha_wrap_target_limit"] = repair.AlphaWrapTargetLimit == "" ? null : repair.AlphaWrapTargetLimit;
                    // (measured on the alpha wrap result, null if the result is not the wrap)
                    o["alpha_wrap_min_angle"] = MeshReport.Num(repair.AlphaWrapMinAngleDegrees);
                    o["alpha_wrap_max_angle"] = MeshReport.Num(repair.AlphaWrapMaxAngleDegrees);
                    o["alpha_wrap_share_above_170"] = MeshReport.Num(repair.AlphaWrapShareAbove170);
                    // the options as the library used them (for the options added to the command later, so a script can tell)
                    o["robust_options"] = new JsonObject() {
                        ["exact_resolve_rounds"] = repair.ExactResolveRounds,
                        ["exact_resolve_max_pieces"] = repair.ExactResolveMaxPieces,
                        ["wrap_relative_alpha"] = repair.WrapRelativeAlpha,
                        ["wrap_relative_offset"] = repair.WrapRelativeOffset,
                        ["alpha_wrap_quality_pass"] = repair.AlphaWrapQualityPass,
                        ["wrap_target_triangles"] = repair.WrapTargetTriangles,
                        ["wrap_target_factor"] = repair.WrapTargetFactor,
                        ["wrap_target_max_distance"] = repair.WrapTargetMaxDistance,
                        ["passthrough_clean_parts"] = repair.PassThroughCleanParts,
                        ["separate_fraction"] = repair.SeparateFraction,
                        ["rounding_defect_scale"] = repair.RoundingPairTestsDefectScale,
                        ["rounding_max_growth"] = repair.RoundingPairTestsMaxGrowth,
                    };
                    o["exact_resolve_rounds_used"] = repair.ExactResolveRoundsUsed;
                    o["passed_through_triangles"] = repair.PassedThroughTriangles;
                    o["loose_triangles_left_out"] = repair.LooseTrianglesLeftOut;
                    if (repair.LooseTrianglesLeftOut > 0)
                        warnings.Add(repair.LooseTrianglesLeftOut + " loose triangle(s) that enclose nothing are not in the result");
                    var phases = new JsonObject();
                    foreach (var kv in repair.PhaseMilliseconds.OrderBy(k => k.Key, StringComparer.Ordinal))
                        phases[kv.Key] = kv.Value;
                    o["phase_milliseconds"] = phases;
                    // (hollow spaces of the input that the repair had filled: their walls put back, still filled, and inner shells that run the same way as the solid)
                    o["bodies_put_back"] = repair.BodiesPutBack;
                    o["bodies_lost"] = repair.BodiesLost;
                    o["parts_changed"] = repair.PartsChanged < 0 ? null : repair.PartsChanged;
                    o["hollow_spaces_put_back"] = repair.HollowSpacesPutBack;
                    o["hollow_spaces_filled"] = repair.HollowSpacesFilled;
                    o["thin_hollow_spaces_filled"] = repair.ThinHollowSpacesFilled;
                    o["unclear_shells_filled"] = repair.UnclearShellsFilled;
                    o["walls_across_bodies"] = repair.WallsAcrossBodies;
                    o["walls_under_a_hole"] = repair.WallsUnderAHole;
                    o["hollow_spaces_doubtful"] = repair.DoubtfulHollowSpaces;
                    // (what completed a result that would have been refused)
                    o["solidify_resolved"] = repair.SolidifyResolved;
                    o["lost_parts_put_back"] = repair.LostPartsPutBack;
                    o["wrap_reason"] = repair.WrapReason == "" ? null : repair.WrapReason;
                    o["wrap_missing_volume_share"] = MeshReport.Num(repair.WrapMissingVolumeShare);
                    o["result_reason"] = repair.ResultReason == "" ? null : repair.ResultReason;
                    // (the short codes of the two scale reasons, whose texts are long; null for any other reason)
                    o["result_code"] = ReasonCode(repair.ResultReason);
                    o["exact_resolve_code"] = ReasonCode(repair.ExactResolveReason);
                    // the SafeRounding repairs of the exact stage's last round (null if not run)
                    o["strict_rounding"] = repair.StrictRounding;
                    o["exact_resolve_rounding"] = RoundingInfo(repair.ExactResolveRounding);
                    o["separated_rounding"] = RoundingInfo(repair.SeparatedRounding);
                }
                if (result.TriangleCount == 0)
                    throw new CommandException(ResultCodes.OperationFailed, "repair removed all triangles");
                MeshFiles.Write(args.String("output"), result, args.Bool("binary"), warnings: warnings);
                o["mesh"] = MeshReport.Metrics(result, selfInt);
                // (a result that is not clean is said so even where the metrics skip the self-intersection count)
                string notClean = selfInt ? ((JsonObject)o["mesh"])["not_clean_reason"]?.GetValue<string>() ?? "" : MeshRobustRepair.NotCleanReason(result, true);
                if (notClean != "")
                    warnings.Add("the repair result is not clean: " + notClean
                        + (args.String("method") == "auto" && notClean.Contains("self-intersections") ? " (method 'auto' removes no crossings, use method 'robust')" : ""));
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }


        // ---- boolean, resolve ----

        static JsonObject BooleanInfo(ExactMeshBoolean op)
        {
            return new JsonObject() {
                ["intersecting_pairs"] = op.IntersectingPairs,
                ["self_intersecting_pairs"] = op.SelfIntersectingPairs,
                ["patches"] = op.Patches,
                ["non_manifold_edges"] = op.NonManifoldEdges,
                ["non_manifold_triangles"] = op.NonManifoldTriangles,
                // (SafeRounding is on by default: rounding_clean = verified free of self-intersections and slivers)
                ["safe_rounding"] = op.SafeRounding,
                ["rounding_clean"] = op.RoundingClean,
                ["simplify_flat_regions"] = op.SimplifyFlatRegions,
                ["strict_rounding"] = op.StrictRounding,
                ["rounding_max_displacement"] = op.RoundingMaxDisplacement,
                // (the effective values: strict rounding uses neither term)
                ["rounding_ulp_factor"] = op.StrictRounding ? 0 : op.RoundingUlpFactor,
                ["rounding_absolute_tolerance"] = op.StrictRounding ? 0 : op.RoundingAbsoluteTolerance,
                ["rounding_max_pair_tests"] = op.RoundingMaxPairTests,
                ["rounding_defect_scale"] = op.RoundingPairTestsDefectScale,
                ["rounding_max_growth"] = op.RoundingPairTestsMaxGrowth,
                ["removed_vertices"] = op.RemovedVertices,
                ["rounding"] = RoundingInfo(op.Rounding),
                // (the status of the exact operation, positions where the solid touches itself, reoriented input triangles, the library's counters)
                ["status"] = ToSnake(op.Status.ToString()),
                // (set by a successful Compute only: null after a failure, where the library stopped before it counted them)
                ["contacts"] = op.Status == ExactMeshBoolean.BooleanStatus.Success ? op.Contacts : (JsonNode)null,
                ["reoriented_triangles"] = op.Status == ExactMeshBoolean.BooleanStatus.Success ? op.ReorientedTriangles : (JsonNode)null,
                // (only with count_inside_out)
                ["inside_out_cells"] = op.Status == ExactMeshBoolean.BooleanStatus.Success && op.CountInsideOutCells ? op.InsideOutCells : (JsonNode)null,
                ["counts"] = op.Status == ExactMeshBoolean.BooleanStatus.Success ? CountsInfo(op.Counts) : null,
            };
        }

        static JsonObject CountsInfo(Dictionary<string, long> counts)
        {
            var o = new JsonObject();
            if (counts != null)
                foreach (var kv in counts.OrderBy(k => k.Key, StringComparer.Ordinal)) o[kv.Key] = kv.Value;
            return o;
        }

        /// <summary> data of a failed boolean / resolve: the status and the library's message </summary>
        static JsonObject BooleanFailure(ExactMeshBoolean op)
        {
            return new JsonObject() {
                ["boolean_status"] = ToSnake(op.Status.ToString()), ["boolean_error"] = op.Error,
                ["boolean"] = BooleanInfo(op),
            };
        }

        /// <summary> result_losses (the flags of MeshRobustRepair.ResultLosses as snake_case names, empty: none known) and the lost shares of the input's area (null: not measured) </summary>
        internal static void AddLosses(JsonObject o, MeshRobustRepair repair)
        {
            AddLosses(o, LossesOf(repair));
            o["thin_new_wall_share"] = MeshReport.Num(repair.ThinNewWallShare);
            o["lost_piece_length"] = MeshReport.Num(repair.LostPieceLength);
            o["filled_piece_length"] = MeshReport.Num(repair.FilledPieceLength);
            o["gone_surface_share"] = MeshReport.Num(repair.GoneSurfaceShare);
            o["input_wrap_reason"] = repair.InputWrapReason == "" ? null : repair.InputWrapReason;
            o["next_step"] = repair.NextStep == "" ? null : NextStepText(repair);
        }

        /// <summary> what a repair lost, from MeshRobustRepair or from a repaired input of SolidBooleanPipeline (Bodies: -1 if the number is not known) </summary>
        internal readonly record struct RepairLosses(MeshRobustRepair.Losses Flags, double Surface, double OpenSurface, double Thickened, double MissingVolume, double Divided, double LostPiece, double FilledPiece, int Bodies, int AcrossBodies, int UnderAHole, int Doubtful, int Changed = 0, double ThinNew = double.NaN);

        static RepairLosses LossesOf(MeshRobustRepair r) => new(r.ResultLosses, r.LostSurfaceShare, r.LostOpenSurfaceShare, r.ThickenedSurfaceShare, r.WrapMissingVolumeShare, r.DividedSpaceShare, r.LostPieceLength, r.FilledPieceLength, r.BodiesLost, r.WallsAcrossBodies, r.WallsUnderAHole, r.DoubtfulHollowSpaces, r.PartsChanged, r.ThinNewWallShare);

        internal static RepairLosses LossesOf(SolidBooleanInputRepair r) => new(r.RepairLosses, r.LostSurfaceShare, r.LostOpenSurfaceShare, r.ThickenedSurfaceShare, r.WrapMissingVolumeShare, r.DividedSpaceShare, double.NaN, double.NaN,
            r.RepairLosses.HasFlag(MeshRobustRepair.Losses.Body) ? -1 : 0, r.WallsAcrossBodies, r.WallsUnderAHole, r.DoubtfulHollowSpaces);

        internal static void AddLosses(JsonObject o, RepairLosses repair)
        {
            var losses = new JsonArray();
            foreach (MeshRobustRepair.Losses flag in Enum.GetValues<MeshRobustRepair.Losses>()) {
                if (flag != MeshRobustRepair.Losses.None && repair.Flags.HasFlag(flag))
                    losses.Add(JsonNamingPolicy.SnakeCaseLower.ConvertName(flag.ToString()));
            }
            o["result_losses"] = losses;
            o["lost_surface_share"] = MeshReport.Num(repair.Surface);
            o["lost_open_surface_share"] = MeshReport.Num(repair.OpenSurface);
            o["thickened_surface_share"] = MeshReport.Num(repair.Thickened);
            o["divided_space_share"] = MeshReport.Num(repair.Divided);
        }

        // the values of wrap_input, in the order of WrapInputOf
        internal static readonly string[] WrapInputs = { "none", "filled_spaces", "surface_files", "surface_files_and_failures" };

        internal static MeshRobustRepair.InputWraps WrapInputOf(string name)
        {
            return name switch {
                "none" => MeshRobustRepair.InputWraps.None,
                "filled_spaces" => MeshRobustRepair.InputWraps.GridFilledSpaces,
                "surface_files" => MeshRobustRepair.InputWraps.SurfaceFiles,
                "surface_files_and_failures" => MeshRobustRepair.InputWraps.SurfaceFilesAndFailures,
                _ => throw new CommandException(ResultCodes.InvalidArguments, "'wrap_input' must be one of " + string.Join(", ", WrapInputs))
            };
        }

        /// <summary> what the user can try next (MeshRobustRepair.NextStep), with the switch of this tool in place of the option of the library </summary>
        internal static string NextStepText(MeshRobustRepair repair)
        {
            return repair.NextStep.Replace("MeshRobustRepair.WrapInput = InputWraps.SurfaceFilesAndFailures", "--wrap-input surface_files_and_failures");
        }

        /// <summary> the warning for a result that lost surface of the input, made plates of it or filled a part of a closed space, or that has an unclear hollow space, "" if none is known </summary>
        internal static string LossWarning(MeshRobustRepair repair) => LossWarning(LossesOf(repair));

        internal static string LossWarning(RepairLosses repair)
        {
            string lost = SurfaceWarning(repair);
            if (repair.Flags.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace) == false)
                return lost;
            if (repair.AcrossBodies > 0)
                lost += (lost == "" ? "" : "; ") + "a wall that lies in several bodies together is that of a hollow space or a body stored inside out, and the result has one of the two: " + repair.AcrossBodies;
            if (repair.UnderAHole > 0)
                lost += (lost == "" ? "" : "; ") + "a closed wall that runs inward under a hole of the surface around it is that of a hollow space or a body stored inside out, and the result has one of the two: " + repair.UnderAHole;
            if (repair.Doubtful > 0)
                lost += (lost == "" ? "" : "; ") + "the result has a hollow space that the input does not clearly have (it was open to the outside there and got a lid, or parts of the shell around it are turned both ways): " + repair.Doubtful;
            return lost;
        }

        static string SurfaceWarning(RepairLosses repair)
        {
            string lost = LostWarning(repair);
            if (repair.Flags.HasFlag(MeshRobustRepair.Losses.DividedSpace))
                lost += (lost == "" ? "" : "; ") + "the repair filled a part of a space that the file closes on all sides (eg a notch with its own walls and faces over it): at least " +
                    (100 * repair.Divided).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " % of the volume is wrong";
            if (repair.Flags.HasFlag(MeshRobustRepair.Losses.EnclosedSpace))
                lost += (lost == "" ? "" : "; ") + "space that the input's surface encloses is empty in the result: " +
                    (100 * repair.MissingVolume).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) +
                    " % of what reads as its solid. Mostly this space was air (eg in a lampshade, in a room under a roof) and the result is right; else the alpha wrap went in through openings and the solid is gone: look at it";
            if (repair.Flags.HasFlag(MeshRobustRepair.Losses.ThinNewWall))
                lost += (lost == "" ? "" : "; ") + "the repair made a thin wall that the input does not have, eg a sheet across a bore or a window" +
                    (double.IsNaN(repair.ThinNew) ? "" : ": " + (100 * repair.ThinNew).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " % of the result's area") + ". It may be wrong: look at it";
            if (repair.Flags.HasFlag(MeshRobustRepair.Losses.ThickenedSurface) == false || double.IsNaN(repair.Thickened))
                return lost;
            return (lost == "" ? "" : lost + "; ") + "the repair made thin plates of surface without thickness (eg a flat sheet): " +
                (100 * repair.Thickened).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " % of the input's area";
        }

        static string LostWarning(RepairLosses repair)
        {
            bool wall = repair.Flags.HasFlag(MeshRobustRepair.Losses.OuterSurface), open = repair.Flags.HasFlag(MeshRobustRepair.Losses.OpenSurface);
            string bodies = repair.Bodies == 0 ? "" : repair.Bodies < 0 ? "the repair lost a closed body of the input or several, or left only a remnant of one" : "the repair lost " + repair.Bodies + (repair.Bodies == 1 ? " closed body" : " closed bodies") + " of the input";
            string percent(double share) { return (100 * share).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " %"; }
            var parts = new List<string>();
            if (bodies != "")
                parts.Add(bodies);
            if (repair.Changed > 0)
                parts.Add("the repair did not keep " + repair.Changed + (repair.Changed == 1 ? " separate part" : " separate parts") + " of the input (eg only a flat remnant is left, a very thin pin lost its ends or a thin gap is filled)");
            if (wall || open)
                parts.Add("the repair lost " + (wall && open ? "surface of a solid (eg a thin wall) and open surface" : wall ? "surface of a solid (eg a thin wall)" : "open surface (eg a sheet)") +
                " of the input: " + percent(repair.Surface) + " of its area" + (repair.Surface <= MeshRobustRepair.LostSurfaceMarkShare && repair.LostPiece > 0 ? ", the longest piece " + percent(repair.LostPiece) + " of its diagonal" : ""));
            if (repair.FilledPiece >= MeshRobustRepair.LostPieceMarkLength)
                parts.Add("the repair filled space of the input (eg a bore or a narrow gap), the longest piece " + percent(repair.FilledPiece) + " of its diagonal");
            return string.Join("; ", parts);
        }

        /// <summary> how much surface a result lacks that was refused for it, for the message; "" for another reason </summary>
        static string LostSurfaceText(MeshRobustRepair repair)
        {
            if (repair.ResultReason != MeshRobustRepair.SurfaceLost)
                return "";
            string percent(double share) { return (100 * share).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " %"; }
            return ": " + percent(repair.GoneSurfaceShare) + ", at most " + percent(repair.MaxLostSurfaceShare) + " is accepted (--max-lost-surface-share; 1 writes the result in any case)";
        }

        const int MaxLostPartsListed = 20;

        /// <summary> what a refused repair lacks, for the message: "; 6 separate parts are lost (0.1 % of the surface), 5 open, 1 closed", "" if no part is </summary>
        internal static string LostPartsText(MeshRobustRepair repair)
        {
            int n = repair.LostParts.Count, open = repair.LostParts.Count(p => p.Open), hollow = repair.LostParts.Count(p => p.Hollow);
            if (n == 0)
                return "";
            string percent(double share) { return (100 * share).ToString("0.##", System.Globalization.CultureInfo.InvariantCulture) + " %"; }
            return "; " + n + (n == 1 ? " separate part is" : " separate parts are") + " lost (" + percent(repair.LostParts.Sum(p => p.AreaShare)) + " of the surface), " +
                (open == n ? "open" : hollow == n ? "hollow space" : open + hollow == 0 ? "closed"
                    : string.Join(", ", new[] { open > 0 ? open + " open" : "", n > open + hollow ? n - open - hollow + " closed" : "", hollow > 0 ? hollow + " hollow space" : "" }.Where(s => s != ""))) +
                " (pieces of fewer than 4 triangles or close to the result are not counted)" +
                (double.IsNaN(repair.LostSurfaceShare) ? "" : "; " + percent(repair.LostSurfaceShare) + " of the whole surface is gone");
        }

        /// <summary> the largest lost parts (at most 20, by area): triangles, open, hollow, share of the area, box in the input's coordinates </summary>
        internal static JsonArray LostPartsJson(MeshRobustRepair repair)
        {
            var list = new JsonArray();
            foreach (MeshRobustRepair.LostPart p in repair.LostParts.OrderByDescending(p => p.AreaShare).Take(MaxLostPartsListed))
                list.Add(new JsonObject() {
                    ["triangles"] = p.TriangleIds.Count, ["open"] = p.Open, ["hollow"] = p.Hollow, ["area_share"] = MeshReport.Num(p.AreaShare),
                    ["min"] = new JsonArray(p.Bounds.Min.x, p.Bounds.Min.y, p.Bounds.Min.z), ["max"] = new JsonArray(p.Bounds.Max.x, p.Bounds.Max.y, p.Bounds.Max.z),
                });
            return list;
        }

        /// <summary> the short machine code of MeshRobustRepair's ScaleNotFinite, ScaleDisparity, OutsideRange, NoArea, LostFarPart, LostFarOpenPart, LostSeparatePart, LostHollowSpace, WrapTooCoarse, NestingAmbiguous, HollowFilled, InsideOutPartLost, ThinShellWrap, WrapMissingVolume, SolidifyTooCoarse, WrapPartNotKept, OpenSurfaceInput and OpenSurfaceLost reasons, else null (a test checks that every reason constant has one) </summary>
        internal static JsonNode ReasonCode(string reason)
        {
            // (MeshRobustRepair appends text to a reason: the code is set where the constant's text is part of it)
            if (string.IsNullOrEmpty(reason)) return null;
            if (reason.Contains(MeshRobustRepair.NewSurfaceNeeded)) return "new_surface_needed";     // (first: the reason of the stage before it follows in the text)
            if (reason.Contains(MeshRobustRepair.ScaleNotFinite)) return "scale_not_finite";
            if (reason.Contains(MeshRobustRepair.ScaleDisparity)) return "scale_disparity";
            if (reason.Contains(MeshRobustRepair.OutsideRange)) return "outside_range";
            if (reason.Contains(MeshRobustRepair.NoArea)) return "no_area";
            if (reason.Contains(MeshRobustRepair.LostFarPart)) return "lost_far_part";
            if (reason.Contains(MeshRobustRepair.LostFarOpenPart)) return "lost_far_open_part";
            if (reason.Contains(MeshRobustRepair.LostSeparatePart)) return "lost_separate_part";
            if (reason.Contains(MeshRobustRepair.HollowFilled)) return "hollow_filled";
            if (reason == MeshRobustRepair.SurfaceLost) return "surface_lost";
            if (reason.Contains(MeshRobustRepair.LostHollowSpace)) return "lost_hollow_space";
            if (reason.Contains(MeshRobustRepair.WrapTooCoarse)) return "wrap_too_coarse";
            if (reason.Contains(MeshRobustRepair.NestingAmbiguous)) return "nesting_ambiguous";
            if (reason.Contains(MeshRobustRepair.InsideOutPartLost)) return "inside_out_part_lost";
            if (reason.Contains(MeshRobustRepair.ThinShellWrap)) return "thin_shell_wrap";
            if (reason.Contains(MeshRobustRepair.SolidifyTooCoarse)) return "solidify_too_coarse";
            if (reason.Contains(MeshRobustRepair.WrapPartNotKept)) return "wrap_part_not_kept";
            if (reason.Contains(MeshRobustRepair.WrapMissingVolume)) return "wrap_missing_volume";
            if (reason.Contains(MeshRobustRepair.OpenSurfaceInput)) return "open_surface_input";
            if (reason.Contains(MeshRobustRepair.OpenSurfaceLost)) return "open_surface_lost";
            return null;
        }

        /// <summary> the counts of a SafeRounding repair (MeshRoundingRepair), null if it did not run </summary>
        static JsonObject RoundingInfo(MeshRoundingRepair r)
        {
            if (r == null)
                return null;
            return new JsonObject() {
                ["clean"] = r.IsClean,
                ["initial_intersections"] = r.InitialIntersections,
                ["initial_degenerate"] = r.InitialDegenerate,
                ["remaining_intersections"] = r.RemainingIntersections,
                ["remaining_degenerate"] = r.RemainingDegenerate,
                ["collapses"] = r.Collapses,
                ["flips"] = r.Flips,
                ["moves"] = r.Moves,
                ["zips"] = r.Zips,
                ["strip_zips"] = r.StripZips,
                ["removed_components"] = r.RemovedComponents,
                ["removed_resolvable"] = r.RemovedResolvable,
                ["scale_disparity"] = r.ScaleDisparity,
                ["scale_not_finite"] = r.ScaleNotFinite,
                ["removed_triangles"] = r.RemovedTriangles,
                ["max_drift"] = MeshReport.Num(r.MaxDrift),
                ["max_length"] = MeshReport.Num(r.MaxLength),
                ["max_displacement"] = r.MaxDisplacement,
                ["ulp_factor"] = r.UlpFactor,
                ["absolute_tolerance"] = r.AbsoluteTolerance,
                ["max_pair_tests"] = r.MaxPairTests,
                ["evaluation_limit_reached"] = r.EvaluationLimitReached,
                ["initial_false_contacts"] = r.InitialFalseContacts,
                ["remaining_false_contacts"] = r.RemainingFalseContacts,
                ["remaining_crossed_contacts"] = r.RemainingCrossedContacts,
                ["vertex_removals"] = r.VertexRemovals,
                // (infinity: no edit was rejected by the bound)
                ["smallest_rejected_drift"] = double.IsPositiveInfinity(r.SmallestRejectedDrift) ? null : MeshReport.Num(r.SmallestRejectedDrift),
                // (only where triangles or contacts are left, crossed ones where they are a defect; a component kept for scale disparity or removed has its place in RemainingDefectAt, but is not a defect of this report)
                ["remaining_defect_at"] = r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts > 0 || (r.RemainingCrossedContacts > 0 && r.IsClean == false) ? MeshReport.Vec(r.RemainingDefectAt) : null,
            };
        }

        static Param SafeRounding() =>
            new Param("safe_rounding", ParamType.Boolean, "repair the self-intersections and slivers that rounding the new vertices to double leaves " +
                "(ExactMeshBoolean.SafeRounding, MeshRoundingRepair: local edits checked exactly, each surface point moves at most 1e-5 of the " +
                "bounding box diagonal, or the larger bound of rounding_ulp_factor / rounding_absolute_tolerance); false: plain rounding, faster") { Default = true };
        static void AddRoundingTolerances(Command c, bool repair = false)
        {
            string prefix = repair ? "robust, exact stage: " : "";
            c.Params.Add(new Param("rounding_max_displacement", ParamType.Number, prefix + "safe_rounding's relative bound: the longest edge it contracts and " +
                "the farthest it moves the surface, as a fraction of the bounding box diagonal, in [1e-16, 1e-2] (larger bounds let the repair remove " +
                "whole components) (RoundingMaxDisplacement; MeshRoundingRepair.MaxDisplacement)") { Default = 1e-5 });
            c.Params.Add(new Param("rounding_ulp_factor", ParamType.Number, prefix + "safe_rounding far from the origin (eg UTM coordinates): beyond the relative " +
                "bound, edits may move the surface up to this many units in the last place of the largest coordinate " +
                "(no upper limit: a large factor allows large moves)") { Default = 256.0 });
            c.Params.Add(new Param("rounding_absolute_tolerance", ParamType.Number, prefix + "safe_rounding: edits may also move the surface up to this absolute " +
                "distance (RoundingAbsoluteTolerance, 0 = none; no upper limit)") { Default = 0.0 });
            c.Params.Add(new Param("rounding_max_pair_tests", ParamType.Integer, prefix + "safe_rounding's effort budget: once the exact triangle pair " +
                "tests of its evaluations exceed this (grown with the initial defects by up to 4 times), the repair stops editing (rounding.evaluation_limit_reached) and the defects left are counted; " +
                "0 stops once one pair test was made (there is no 'no limit' value), at most 2147483647 (RoundingMaxPairTests; MeshRoundingRepair.MaxPairTests)") { Default = 5000000 });
            c.Params.Add(new Param("rounding_defect_scale", ParamType.Number, prefix + "safe_rounding's growth of the effort budget with the initial " +
                "defects: the budget is rounding_max_pair_tests times min(max(1, defects / this), rounding_max_growth); 0 = no growth, >= 0 " +
                "(MeshRoundingRepair.PairTestsDefectScale)") { Default = 20000.0 });
            c.Params.Add(new Param("rounding_max_growth", ParamType.Number, prefix + "safe_rounding's ceiling of that growth, as a factor of " +
                "rounding_max_pair_tests, >= 1 (1 = no growth) (MeshRoundingRepair.PairTestsMaxGrowth)") { Default = 4.0 });
            c.Params.Add(new Param("strict_rounding", ParamType.Boolean, repair
                ? "robust, exact stage: safe_rounding within the relative bound only (no ulp or absolute term, so it cannot be combined with them): an " +
                  "exact resolve whose rounding is not clean is rejected (exact_resolve_reason 'rounding not clean (StrictRounding)') and the other stages " +
                  "run; the repair after the separation of touching vertices uses the relative bound only and does not fail (MeshRobustRepair.StrictRounding)"
                : "safe_rounding within the relative bound only (no ulp or absolute term, so it cannot be combined with them); a result that is not clean " +
                  "fails with operation_failed (status RoundingNotClean) instead of being written with defects (ExactMeshBoolean.StrictRounding)") { Default = false });
        }

        struct RoundingSettings { public double MaxDisplacement, UlpFactor, AbsoluteTolerance; public bool Strict; public long MaxPairTests; public double DefectScale, MaxGrowth; }

        static RoundingSettings RoundingTolerances(Args args)
        {
            var r = new RoundingSettings {
                MaxDisplacement = args.Number("rounding_max_displacement"), UlpFactor = args.Number("rounding_ulp_factor"),
                AbsoluteTolerance = args.Number("rounding_absolute_tolerance"), Strict = args.Bool("strict_rounding"),
                MaxPairTests = args.Integer("rounding_max_pair_tests"),
                DefectScale = args.Number("rounding_defect_scale"), MaxGrowth = args.Number("rounding_max_growth"),
            };
            // above 1e-2 of the diagonal the repair may contract whole components away; below 1e-16 it is a no-op (the ulp term dominates)
            if (!(r.MaxDisplacement >= 1e-16 && r.MaxDisplacement <= 1e-2))
                throw new CommandException(ResultCodes.InvalidArguments, "'rounding_max_displacement' must be in [1e-16, 1e-2]");
            if (!(r.UlpFactor >= 0))
                throw new CommandException(ResultCodes.InvalidArguments, "'rounding_ulp_factor' must be >= 0");
            if (!(r.AbsoluteTolerance >= 0))
                throw new CommandException(ResultCodes.InvalidArguments, "'rounding_absolute_tolerance' must be >= 0");
            if (r.MaxPairTests < 0)
                throw new CommandException(ResultCodes.InvalidArguments, "'rounding_max_pair_tests' must be >= 0");
            if (!(r.DefectScale >= 0))
                throw new CommandException(ResultCodes.InvalidArguments, "'rounding_defect_scale' must be >= 0");
            if (!(r.MaxGrowth >= 1))
                throw new CommandException(ResultCodes.InvalidArguments, "'rounding_max_growth' must be >= 1");
            if (r.Strict && args.Bool("safe_rounding") == false)
                throw new CommandException(ResultCodes.InvalidArguments, "'strict_rounding' needs safe_rounding");
            // (the defaults are filled in, so an explicit value equal to the default cannot be told apart; it changes nothing)
            if (r.Strict && (r.UlpFactor != 256 || r.AbsoluteTolerance != 0))
                throw new CommandException(ResultCodes.InvalidArguments, "'strict_rounding' uses the relative bound only: it cannot be combined with 'rounding_ulp_factor' or 'rounding_absolute_tolerance'");
            return r;
        }

        static void ApplyRoundingTolerances(ExactMeshBoolean op, Args args)
        {
            var r = RoundingTolerances(args);
            op.RoundingMaxDisplacement = r.MaxDisplacement;
            op.RoundingUlpFactor = r.UlpFactor;
            op.RoundingAbsoluteTolerance = r.AbsoluteTolerance;
            op.StrictRounding = r.Strict;
            op.RoundingMaxPairTests = r.MaxPairTests;
            op.RoundingPairTestsDefectScale = r.DefectScale;
            op.RoundingPairTestsMaxGrowth = r.MaxGrowth;
        }

        static Param SimplifyFlatRegions() =>
            new Param("simplify_flat_regions", ParamType.Boolean, "remove new vertices inside flat regions and on straight edges between them " +
                "(ExactMeshBoolean.SimplifyFlatRegions); false keeps every crossing of coplanar faces") { Default = true };

        static Command Boolean()
        {
            var c = new Command() {
                Name = "boolean",
                Description = "Exact mesh boolean (ExactMeshBoolean) of two or more meshes in one arrangement: union, intersection, " +
                    "difference (a minus all others), at_least (inside at least k of the meshes) or xor (inside an odd number of them). " +
                    "The solid of a mesh is where its winding number is positive, so self-intersecting, nested or overlapping inputs work; " +
                    "open inputs use the generalized winding number (result then generally not closed).",
            };
            c.Params.Add(Input("a", "first mesh file"));
            c.Params.Add(Input("b", "second mesh file"));
            c.Params.Add(Output());
            c.Params.Add(new Param("op", ParamType.String, "operation") { Required = true, Enum = new[] { "union", "intersection", "difference", "at_least", "xor" } });
            c.Params.Add(new Param("more", ParamType.String, "further input mesh files, separated by ';' (all inputs in one operation, in the order a, b, these)"));
            c.Params.Add(new Param("k", ParamType.Integer, "for op at_least: the number of meshes a point must be inside (1 = union, number of inputs = intersection)"));
            c.Params.Add(new Param("allow_open", ParamType.Boolean, "accept inputs that are not closed (winding number sense) and classify them by the generalized winding number above 1/2 (an open cutting surface then usually cuts nothing); false (default, as ExactMeshBoolean.AllowOpenMeshes): fail with operation_failed (OpenInput)") { Default = false });
            c.Params.Add(new Param("orientation", ParamType.String, "a closed input with inconsistently oriented faces: refuse (fail with operation_failed, boolean_status inconsistent_orientation) or area_majority (orient each component by its larger part by area, as before) or by_nesting (an input that is closed modulo 2 and embedded is oriented by the parity of the crossings of one exact ray per component: the solid is what the surface encloses; fails with boolean_status self_intersecting_inconsistent if it self-intersects and is inconsistently oriented)") { Default = "refuse", Enum = new[] { "refuse", "area_majority", "by_nesting" } });
            c.Params.Add(new Param("count_inside_out", ParamType.Boolean, "count the closed components of the inputs that are inside-out (boolean.inside_out_cells; up to about 10 percent of a boolean of 800k-triangle inputs, off: free)") { Default = false });
            c.Params.Add(new Param("refuse_inside_out", ParamType.Boolean, "refuse a closed input (or a closed part of one) that is stored inside out where the result would lack its solid (InsideOutInput); false takes the inputs as given. Not asked with op at_least and xor") { Default = true });
            c.Params.Add(SafeRounding());
            AddRoundingTolerances(c);
            c.Params.Add(SimplifyFlatRegions());
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Params.Add(VolumeGradientParam());
            c.Params.Add(MomentsGradientParam());
            c.Params.Add(Se3PivotParam());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                string opName = args.String("op");
                if (opName == "at_least" && args.Has("k") == false)
                    throw new CommandException(ResultCodes.InvalidArguments, "op at_least needs k");
                if (args.Has("k") && opName != "at_least")
                    throw new CommandException(ResultCodes.InvalidArguments, "k is only used with op at_least");
                if (args.Has("k") && args.Integer("k") < 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "k must be at least 1");
                // (off unless given: the boolean then runs as before, without RetainClassification)
                string gradientPath = args.Has("volume_gradient") ? args.String("volume_gradient") : null;
                string gradientFormat = gradientPath != null ? VolumeGradientFormat(gradientPath) : null;
                string momentsPath = args.Has("moments_gradient") ? args.String("moments_gradient") : null;
                if (momentsPath != null)
                    CheckMomentsGradientPath(momentsPath);
                if (args.Has("se3_pivot") && momentsPath == null)
                    throw new CommandException(ResultCodes.InvalidArguments, "se3_pivot is only used with moments_gradient");
                Vector3d se3Pivot = args.Has("se3_pivot") ? ParseSe3Pivot(args.String("se3_pivot")) : Vector3d.Zero;
                string outFull = Path.GetFullPath(args.String("output"));
                string gradFull = gradientPath != null ? Path.GetFullPath(gradientPath) : null;
                string momFull = momentsPath != null ? Path.GetFullPath(momentsPath) : null;
                StringComparison pathCmp = OperatingSystem.IsWindows() || OperatingSystem.IsMacOS()
                    ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal;
                if (gradFull != null && string.Equals(outFull, gradFull, pathCmp))
                    throw new CommandException(ResultCodes.InvalidArguments, "volume_gradient path must differ from output");
                if (momFull != null && string.Equals(outFull, momFull, pathCmp))
                    throw new CommandException(ResultCodes.InvalidArguments, "moments_gradient path must differ from output");
                if (gradFull != null && momFull != null && string.Equals(gradFull, momFull, pathCmp))
                    throw new CommandException(ResultCodes.InvalidArguments, "moments_gradient path must differ from volume_gradient");
                var files = new List<string>() { args.String("a"), args.String("b") };
                if (args.Has("more"))
                    files.AddRange(args.String("more").Split(';').Select(f => f.Trim()).Where(f => f.Length > 0));
                var warnings = new List<string>();
                var meshes = files.Select(f => MeshFiles.Read(f, warnings)).ToList();
                if (opName == "at_least" && args.Integer("k") > meshes.Count)
                    warnings.Add($"k = {args.Integer("k")} is more than the {meshes.Count} inputs: the result is empty");
                ExactMeshBoolean op;
                if (opName == "at_least") {
                    op = new ExactMeshBoolean(meshes, ExactMeshBoolean.AtLeast(args.Integer("k")));
                } else if (opName == "xor") {
                    // inside an odd number of the inputs (symmetric difference; for two: a xor b)
                    op = new ExactMeshBoolean(meshes, w => w.Count(x => x > 0) % 2 == 1);
                } else {
                    var ops = new Dictionary<string, ExactMeshBoolean.Operations>() {
                        ["union"] = ExactMeshBoolean.Operations.Union,
                        ["intersection"] = ExactMeshBoolean.Operations.Intersection,
                        ["difference"] = ExactMeshBoolean.Operations.Difference,
                    };
                    // (two inputs: the two-mesh boolean, as before)
                    op = (meshes.Count == 2) ? new ExactMeshBoolean(meshes[0], meshes[1], ops[opName]) : new ExactMeshBoolean(meshes, ops[opName]);
                }
                op.AllowOpenMeshes = args.Bool("allow_open");
                string orientation = args.String("orientation");
                op.Orientation = orientation == "area_majority" ? ExactMeshBoolean.OrientationModes.AreaMajority : orientation == "by_nesting" ? ExactMeshBoolean.OrientationModes.ByNesting : ExactMeshBoolean.OrientationModes.Refuse;
                op.CountInsideOutCells = args.Bool("count_inside_out");
                op.RefuseInsideOutInputs = args.Bool("refuse_inside_out");
                op.SafeRounding = args.Bool("safe_rounding");
                ApplyRoundingTolerances(op, args);
                op.SimplifyFlatRegions = args.Bool("simplify_flat_regions");
                op.RetainClassification = gradientPath != null || momentsPath != null;
                if (op.Compute() == false)
                    throw new CommandException(ResultCodes.OperationFailed, "boolean failed (" + op.Status + "): " + op.Error, BooleanFailure(op));
                // (the gradients first, to temporary files: if any computation, mesh write or move fails, no file is left)
                string gradientTemp = null, momentsTemp = null;
                JsonObject gradient = gradientPath != null ? VolumeGradient(op, meshes, gradientPath, gradientFormat, out gradientTemp) : null;
                JsonObject moments = null;
                try {
                    if (momentsPath != null)
                        moments = MomentsGradient(op, meshes, momentsPath, se3Pivot, out momentsTemp);
                } catch (Exception) {
                    if (gradientTemp != null) TryDelete(gradientTemp);
                    throw;
                }
                WriteMeshAndGradient(args.String("output"), op.Result, args.Bool("binary"), gradientTemp, gradientPath, momentsTemp, momentsPath, warnings);
                var o = new JsonObject() { ["a"] = args.String("a"), ["b"] = args.String("b"), ["output"] = args.String("output"), ["op"] = opName };
                o["inputs"] = new JsonArray(files.Select(f => (JsonNode)f).ToArray());
                if (opName == "at_least")
                    o["k"] = args.Integer("k");
                o["exact_winding_a"] = op.ExactWindingA;
                o["exact_winding_b"] = op.ExactWindingB;
                o["exact_winding"] = new JsonArray(op.ExactWinding.Select(e => (JsonNode)e).ToArray());
                o["boolean"] = BooleanInfo(op);
                o["mesh"] = MeshReport.Metrics(op.Result, args.Bool("self_intersections"));
                o["empty_result"] = op.Result.TriangleCount == 0;
                if (gradient != null)
                    o["volume_gradient"] = gradient;
                if (moments != null)
                    o["moments_gradient"] = moments;
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static Command Resolve()
        {
            var c = new Command() {
                Name = "resolve",
                Description = "Resolve one mesh exactly (ExactMeshBoolean.Resolve): the boundary of its solid (winding number > 0), " +
                    "with self-intersections, nested shells and duplicated faces removed.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(SafeRounding());
            AddRoundingTolerances(c);
            c.Params.Add(SimplifyFlatRegions());
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                var warnings = new List<string>();
                DMesh3 mesh = MeshFiles.Read(args.String("input"), warnings);
                // (resolve is a repair of one mesh: an inconsistently oriented one is oriented by area, as ExactMeshBoolean.Resolve does)
                var op = new ExactMeshBoolean(mesh, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                    SafeRounding = args.Bool("safe_rounding"), SimplifyFlatRegions = args.Bool("simplify_flat_regions"),
                    Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                    AllowOpenMeshes = true,     // (resolve repairs one mesh, open or not, as ExactMeshBoolean.Resolve)
                    RefuseInsideOutInputs = false,     // (as ExactMeshBoolean.Resolve: a mesh turned inside out gives an empty result, reported as empty_result)
                };
                ApplyRoundingTolerances(op, args);
                if (op.Compute() == false)
                    throw new CommandException(ResultCodes.OperationFailed, "resolve failed (" + op.Status + "): " + op.Error, BooleanFailure(op));
                MeshFiles.Write(args.String("output"), op.Result, args.Bool("binary"), warnings: warnings);
                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = args.String("output") };
                o["exact_winding"] = op.ExactWindingA;
                o["boolean"] = BooleanInfo(op);
                o["input_mesh"] = MeshReport.Metrics(mesh, args.Bool("self_intersections"));
                o["mesh"] = MeshReport.Metrics(op.Result, args.Bool("self_intersections"));
                o["empty_result"] = op.Result.TriangleCount == 0;
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }


        // ---- remesh, simplify ----

        static double MeanEdgeLength(DMesh3 mesh)
        {
            double sum = 0; int n = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                sum += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                n++;
            }
            return n > 0 ? sum / n : 0;
        }

        // the wall thickness of thin parts: the 10th percentile of the distances from triangle centroids inward along
        // the normal to the next surface, over up to 2000 triangles; NaN if no ray hits (eg an open sheet)
        static double WallThickness(DMesh3 mesh)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            int step = Math.Max(1, mesh.TriangleCount / 2000), k = 0;
            var dist = new List<double>();
            foreach (int tid in mesh.TriangleIndices()) {
                if (k++ % step != 0)
                    continue;
                Vector3d n = mesh.GetTriNormal(tid);
                if (n.LengthSquared < 0.5)      // degenerate
                    continue;
                var ray = new Ray3d(mesh.GetTriCentroid(tid), -n);
                tree.TriangleFilterF = t => t != tid;
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID)
                    continue;
                IntrRay3Triangle3 intr = MeshQueries.TriangleIntersection(mesh, hit, ray);
                if (intr.Result == IntersectionResult.Intersects && intr.RayParameter > 0)     // (not a coincident face)
                    dist.Add(intr.RayParameter);
            }
            if (dist.Count == 0)
                return double.NaN;
            dist.Sort();
            return dist[(dist.Count - 1) / 10];
        }

        static Command Remesh()
        {
            var c = new Command() {
                Name = "remesh",
                Description = "Isotropic remeshing (Remesher: splits, collapses, flips, smoothing) towards a target edge length, " +
                    "projected back onto the input surface. Boundary and sharp edges can be kept. Passes that would turn a closed " +
                    "part inside out are rolled back (rejected_passes), or repeated without that part if there are others (parts_kept_back); an edge length far above the wall thickness gives a warning.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("edge_length", ParamType.Number, "target edge length (default: mean edge length of the input)"));
            c.Params.Add(new Param("iterations", ParamType.Integer, "remesh passes (7: cleaner, closer to the input and in half the time of 10 passes of the order used before, measured on 200 Thingi10K models, #2229)") { Default = 7 });
            c.Params.Add(new Param("preserve_boundary", ParamType.Boolean, "keep boundary edges fixed") { Default = true });
            c.Params.Add(new Param("crease_angle", ParamType.Number, "with preserve_boundary: also keep edges whose dihedral angle exceeds this (degrees, 0 = off)") { Default = 30.0 });
            c.Params.Add(new Param("smooth", ParamType.Number, "smoothing speed per pass, 0..1") { Default = 0.5 });
            c.Params.Add(new Param("project", ParamType.Boolean, "project the vertices onto the input surface") { Default = true });
            c.Params.Add(new Param("min_quality", ParamType.Number, "guard against poor and flat triangles (Remesher.MinTriangleQuality, " +
                "0..1, 0 = off; 0.2 is also the library's default since #2664: fewer flat triangles and self-intersections at equal or better " +
                "mean fidelity on Thingi10K and CAD-like parts, about 1.5x the time, benchmarks/RemeshQualityBenchmark; 0 for thin walls far below the edge length)") { Default = 0.2 });
            c.Params.Add(new Param("safe", ParamType.Boolean, "opt-in safe preset (Remesher.ApplySafePreset): min_quality 0.2 and Remesher.PreventSelfIntersections; " +
                "no self-intersecting pair that the input did not have (those of the input stay), about 19x the time of the default on Thingi10K " +
                "(docs/perf/REMESHER_PHASE2_MEASURED.md); needs min_quality 0.2") { Default = false });
            c.Params.Add(new Param("keep_gaps", ParamType.Boolean, "stay closer to the surface, so that narrow gaps stay open and thin walls keep their thickness " +
                "(Remesher.KeepNarrowGaps, #2229): about 12% more triangles and time, slightly less regular triangles; false: off") { Default = true });
            c.Params.Add(new Param("guard_fallback", ParamType.Boolean, "without safe: if the result has a self-intersection that the input did not have, remesh the input again " +
                "with Remesher.PreventSelfIntersections, within a work budget (GuardedRemesh, #2664); false: no check and no rerun (the result may self-intersect)") { Default = true });
            c.Params.Add(new Param("guard_work_budget", ParamType.Integer, "work budget of the guarded rerun (guard_fallback): exact triangle pair tests of its edge operations " +
                "(Remesher.GuardWork), the same on every run; over it the rerun is stopped and the result without the guard is kept (status RerunBudgetExceeded). " +
                "0 = no budget. The default is GuardedRemesh.DefaultMaxRerunWork (the 95th percentile of the reruns on 3129 Thingi10K models; the time outside the count, " +
                "copies, two exact checks and the first run, is not limited)") { Default = (int)GuardedRemesh.DefaultMaxRerunWork });
            c.Params.Add(new Param("sharp_vertex_angle", ParamType.Number, "also pin vertices where the surface comes to a point (absolute " +
                "angle deficit at least this, degrees; 0 = off), such as the apex of a cone with many slices, which is no crease and " +
                "is rounded off otherwise (MeshConstraintUtil.PinSharpVertices, off in the library); vertices on kept boundaries and creases " +
                "are left to them") { Default = 75.0 });
            c.Params.Add(new Param("thickness_sizing", ParamType.Number, "target edge length at most this fraction of the local wall " +
                "thickness (Remesher.TargetEdgeLengthF, RemeshSizing.FromWallThickness; eg 1; 0 = off): thin walls are refined instead of " +
                "folded through each other, the rest is remeshed to edge_length. Costs the triangles the walls need (Thingi10K 135363, " +
                "walls 0.75 at edge length 11.6: 1.1M triangles instead of 500)") { Default = 0.0 });
            c.Params.Add(Deviation());
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                double thicknessSizing = args.Number("thickness_sizing");
                if (!(thicknessSizing >= 0) || double.IsInfinity(thicknessSizing))
                    throw new CommandException(ResultCodes.InvalidArguments, "'thickness_sizing' must be a finite number >= 0");
                double sharpAngle = args.Number("sharp_vertex_angle");
                if (!(sharpAngle >= 0) || double.IsInfinity(sharpAngle))
                    throw new CommandException(ResultCodes.InvalidArguments, "'sharp_vertex_angle' must be a finite number >= 0");
                double len = args.Has("edge_length") ? args.Number("edge_length") : MeanEdgeLength(input);
                if (len <= 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'edge_length' must be > 0");
                double diag = input.GetBounds().DiagonalLength;
                if (len < diag * 1e-4)
                    throw new CommandException(ResultCodes.InvalidArguments, $"'edge_length' {len} is too small for a mesh of size {diag} (minimum 1e-4 of the diagonal)");
                int iterations = args.Integer("iterations");
                if (iterations < 1 || iterations > 1000)
                    throw new CommandException(ResultCodes.InvalidArguments, "'iterations' must be in 1..1000");
                double smooth = args.Number("smooth");
                if (smooth < 0 || smooth > 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "'smooth' must be in 0..1");
                double minQuality = args.Number("min_quality");
                if (!(minQuality >= 0 && minQuality < 1))
                    throw new CommandException(ResultCodes.InvalidArguments, "'min_quality' must be in 0..1 (below 1)");

                bool safe = args.Bool("safe");
                if (safe && minQuality != Remesher.SafePresetMinTriangleQuality)
                    throw new CommandException(ResultCodes.InvalidArguments, "'safe' sets 'min_quality' to 0.2: leave 'min_quality' at its default or give 0.2");
                DMesh3 mesh = new DMesh3(input);
                int pinnedSharp = 0;
                var made = new List<Remesher>();
                // (everything that depends on the mesh goes into make: GuardedRemesh builds the remesher again for the guarded rerun)
                Func<DMesh3, Remesher> make = m => {
                    var rr = new Remesher(m) { SmoothSpeedT = smooth, EnableSmoothing = smooth > 0, MinTriangleQuality = minQuality, KeepNarrowGaps = args.Bool("keep_gaps") };
                    if (safe)
                        rr.ApplySafePreset();
                    if (args.Bool("project"))
                        rr.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                    if (args.Bool("preserve_boundary")) {
                        if (args.Number("crease_angle") > 0) {
                            MeshConstraintUtil.PreserveBoundaryAndFeatures(rr, args.Number("crease_angle"));
                        } else
                            MeshConstraintUtil.FixAllBoundaryEdges(rr);
                    }
                    if (sharpAngle > 0)
                        pinnedSharp = MeshConstraintUtil.PinSharpVertices(rr, sharpAngle);
                    if (thicknessSizing > 0)
                        rr.TargetEdgeLengthF = RemeshSizing.FromWallThickness(input, thicknessSizing);
                    rr.SetTargetEdgeLength(len);
                    made.Add(rr);
                    return rr;
                };
                double thickness = WallThickness(input);
                // the edge length at the thinnest walls: the global one, or with the sizing about fraction times the wall
                double wallEdge = thicknessSizing > 0 ? Math.Min(len, thicknessSizing * thickness) : len;
                if (wallEdge > 4 * thickness)
                    warnings.Add($"the edge length {wallEdge:G4} is {wallEdge / thickness:F1} times the estimated wall thickness {thickness:G4} " +
                        "(10% of the inward distances are smaller): thinner walls are folded through each other (self-intersections, " +
                        "inside-out parts); use a smaller edge length or --thickness-sizing 1" +
                        (minQuality > 0 ? ", or --min-quality 0, which keeps such walls closer to the input" : ""));
                Action<Remesher> passes = rr => { for (int k = 0; k < iterations; ++k) rr.BasicRemeshPass(); };
                long guardBudget = Math.Max(0, args.Integer("guard_work_budget"));
                string guardStatus;
                GuardedRemeshReport? report = null;
                if (safe) {
                    passes(make(mesh));                     // the preset: the guard on in every operation
                    guardStatus = "always";
                } else if (!args.Bool("guard_fallback")) {
                    passes(make(mesh));
                    guardStatus = "off";
                } else {
                    // the guard only where the result has a crossing (GuardedRemesh, #2664): a rerun of the input with PreventSelfIntersections, within a work budget
                    var st = GuardedRemesh.Run(mesh, make, passes, 0, guardBudget, out long _, out GuardedRemeshReport kept);
                    report = kept;
                    guardStatus = st.ToString();
                    if (st == GuardedRemeshStatus.RerunBudgetExceeded)
                        warnings.Add("the result has self-intersections: the remesh with the self-intersection guard needed more than " + guardBudget + " exact tests and was stopped; the result is the one without the guard");
                    else if (st == GuardedRemeshStatus.InputIntersecting)
                        warnings.Add("the input has self-intersections and the result has some: the guard cannot remove those of the input");
                }
                int invertingRejected = report?.InvertingPassesRejected ?? made[0].InvertingPassesRejected;     // (of the run whose mesh was kept)
                int siRejected = report?.SelfIntersectionsRejected ?? made[0].SelfIntersectionsRejected;
                if (mesh.TriangleCount == 0)
                    throw new CommandException(ResultCodes.OperationFailed, "remeshing removed all triangles");
                if (invertingRejected > 0)
                    warnings.Add($"{invertingRejected} of {iterations} passes were rolled back because they turned a closed part " +
                        "inside out (edge length far above the wall thickness?): the result is the state after the last pass that kept the orientation");
                int partsHeld = report?.InvertingPartsHeld ?? made[0].InvertingPartsHeld;
                if (partsHeld > 0)
                    warnings.Add($"{partsHeld} closed parts were kept as they were from some pass on, because remeshing turned them inside out (edge length far above their thickness?); the rest was remeshed");
                string percent(double ratio) => MathUtil.IsFinite(ratio) ? $"{100 * ratio:F0} %" : "(none)";
                RemeshLoss loss = report?.Loss ?? RemeshLoss.Compute(input, mesh, len);
                if (report == null) {           // (without the guard: from the remesher)
                    loss.PartsLost = made[0].PartsLost;
                    loss.PartsNotMeasured = made[0].PartsNotMeasured;
                    loss.WorstPartVolumeRatio = made[0].WorstPartVolumeRatio;
                    loss.WorstPartAreaRatio = made[0].WorstPartAreaRatio;
                    loss.SurfaceLost |= loss.PartsLost > 0;
                }
                if (loss.SurfaceLost)
                    warnings.Add($"the result has lost part of the input's shape: a point of the input is {loss.InputDistanceFound / len:F2} edge lengths away from it" +
                        (double.IsNaN(loss.VolumeRatio) ? "" : $", and it has {100 * loss.VolumeRatio:F0} % of the volume") +
                        (loss.PartsLost == 0 ? "" : $"; the volume (or the area, if open) of {loss.PartsLost} parts changed by more than {100 * RemeshLoss.MaxVolumeChange:F0} %; the worst closed part has {percent(loss.WorstPartVolumeRatio)} of its volume, the worst open one {percent(loss.WorstPartAreaRatio)} of its area") +
                        "; use a smaller edge length, or --keep-gaps and --crease-angle if they are off");
                double openArea = Remesher.OpenAreaOf(input), openAreaRatio = openArea > 0 ? Remesher.OpenAreaOf(mesh) / openArea : double.NaN;
                var changed = new List<string>();
                if (Math.Abs(loss.VolumeRatio - 1) > 0.05) changed.Add($"{percent(loss.VolumeRatio)} of the input's volume");
                if (Math.Abs(openAreaRatio - 1) > 0.05) changed.Add($"{percent(openAreaRatio)} of the area of the input's open parts");
                if (changed.Count > 0 && loss.SurfaceLost == false)
                    warnings.Add("the result has " + string.Join(" and ", changed) + ": a smaller edge length keeps more");
                MeshFiles.Write(args.String("output"), mesh, args.Bool("binary"), warnings: warnings);

                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = args.String("output") };
                o["edge_length"] = len;
                o["iterations"] = iterations;
                o["min_quality"] = minQuality;
                o["safe"] = safe;
                o["keep_gaps"] = args.Bool("keep_gaps");
                o["self_intersection_guard"] = guardStatus;
                o["self_intersections_rejected"] = siRejected;
                o["sharp_vertices_pinned"] = pinnedSharp;
                o["thickness_sizing"] = thicknessSizing;
                o["rejected_passes"] = invertingRejected;
                o["parts_kept_back"] = partsHeld;
                o["unchanged"] = report != null ? report.Value.Unchanged : null;
                o["input_distance_found"] = MathUtil.IsFinite(loss.InputDistanceFound) ? loss.InputDistanceFound : null;
                o["volume_ratio"] = double.IsNaN(loss.VolumeRatio) ? null : loss.VolumeRatio;
                o["open_area_ratio"] = MathUtil.IsFinite(openAreaRatio) ? openAreaRatio : null;
                o["parts_lost"] = loss.PartsLost;
                o["parts_not_measured"] = loss.PartsNotMeasured;
                o["worst_part_volume_ratio"] = MathUtil.IsFinite(loss.WorstPartVolumeRatio) ? loss.WorstPartVolumeRatio : null;
                o["worst_part_area_ratio"] = MathUtil.IsFinite(loss.WorstPartAreaRatio) ? loss.WorstPartAreaRatio : null;
                o["surface_lost"] = loss.SurfaceLost;
                o["input_mesh"] = MeshReport.Metrics(input, false);
                o["mesh"] = MeshReport.Metrics(mesh, args.Bool("self_intersections"));
                if (args.Bool("deviation"))
                    o["hausdorff"] = Hausdorff(input, mesh);
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        static Command Simplify()
        {
            var c = new Command() {
                Name = "simplify",
                Description = "Simplify a mesh by quadric edge collapses (Reducer). Give exactly one target: triangles, ratio, max_error or edge_length.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("triangles", ParamType.Integer, "target triangle count"));
            c.Params.Add(new Param("ratio", ParamType.Number, "target triangle count as a fraction of the input, in (0, 1]"));
            c.Params.Add(new Param("max_error", ParamType.Number, "collapse while the quadric error stays below this"));
            c.Params.Add(new Param("edge_length", ParamType.Number, "collapse edges shorter than this"));
            c.Params.Add(new Param("preserve_boundary", ParamType.Boolean, "keep the shape of boundary loops") { Default = true });
            c.Params.Add(new Param("crease_angle", ParamType.Number, "keep edges whose dihedral angle exceeds this (degrees, 0 = off)") { Default = 0.0 });
            c.Params.Add(new Param("keep_shape", ParamType.Boolean, "triangles, ratio: the shape comes before the count, and the result has more triangles, with a warning, if the count is too small for it; false: the count comes first") { Default = true });
            c.Params.Add(new Param("partitioned", ParamType.Boolean, "use PartitionedReducer: the mesh is cut into 8 slabs that are reduced in parallel and then stitched; the result is deterministic and independent of 'threads', but not the result of one serial run. Needs the target max_error; boundaries stay near their place, but their vertices are not kept, and normals, colours, UVs and groups are dropped. Meshes below 20000 triangles run serially") { Default = false });
            c.Params.Add(new Param("threads", ParamType.Integer, "partitioned: threads for the slabs (0 = platform default, 1 = serial); never changes the result") { Default = 0 });
            c.Params.Add(Deviation());
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                bool partitioned = args.Bool("partitioned");
                if (partitioned && args.Has("max_error") == false)
                    throw new CommandException(ResultCodes.InvalidArguments, "'partitioned' needs the target max_error");
                if (partitioned && !(args.Number("max_error") > 0))
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_error' must be > 0");
                if (args.Integer("threads") < 0 || args.Integer("threads") > 256)
                    throw new CommandException(ResultCodes.InvalidArguments, "'threads' must be in 0..256");
                string[] targets = new[] { "triangles", "ratio", "max_error", "edge_length" }.Where(args.Has).ToArray();
                if (targets.Length != 1)
                    throw new CommandException(ResultCodes.InvalidArguments,
                        "give exactly one of triangles, ratio, max_error, edge_length" + (targets.Length > 1 ? " (got " + string.Join(", ", targets) + ")" : ""));
                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                DMesh3 mesh = new DMesh3(input);
                var r = new Reducer(mesh) {
                    PreserveBoundaryShape = args.Bool("preserve_boundary"),
                    FeatureAngle = Math.Max(0, args.Number("crease_angle")),
                    KeepShape = args.Bool("keep_shape"),
                };
                bool usedPartition = false;
                if (partitioned) {
                    if (args.Number("max_error") <= 0)
                        throw new CommandException(ResultCodes.InvalidArguments, "'max_error' must be > 0");
                    double featureAngle = Math.Max(0, args.Number("crease_angle"));
                    var pr = new PartitionedReducer() { MaxThreads = args.Integer("threads"), Configure = rr => rr.FeatureAngle = featureAngle };
                    mesh = pr.Reduce(input, args.Number("max_error"));
                    usedPartition = pr.UsedPartition;
                    if (MeshIterators.BoundaryEdges(input).Any())
                        warnings.Add("partitioned: boundary loops stay near their place, but their vertices are not kept");
                    if (usedPartition == false)
                        warnings.Add("partitioned: the mesh is below 20000 triangles or the slabs could not be kept apart: one serial run was used");
                }
                else switch (targets[0]) {
                    case "triangles":
                        if (args.Integer("triangles") < 1)
                            throw new CommandException(ResultCodes.InvalidArguments, "'triangles' must be >= 1");
                        r.ReduceToTriangleCount(args.Integer("triangles"));
                        break;
                    case "ratio":
                        double ratio = args.Number("ratio");
                        if (ratio <= 0 || ratio > 1)
                            throw new CommandException(ResultCodes.InvalidArguments, "'ratio' must be in (0, 1]");
                        r.ReduceToTriangleCount(Math.Max(1, (int)Math.Round(ratio * input.TriangleCount)));
                        break;
                    case "max_error":
                        if (args.Number("max_error") <= 0)
                            throw new CommandException(ResultCodes.InvalidArguments, "'max_error' must be > 0");
                        r.ReduceToMaxQuadricError(args.Number("max_error"));
                        break;
                    case "edge_length":
                        if (args.Number("edge_length") <= 0)
                            throw new CommandException(ResultCodes.InvalidArguments, "'edge_length' must be > 0");
                        r.ReduceToEdgeLength(args.Number("edge_length"));
                        break;
                }
                if (mesh.TriangleCount == 0)
                    throw new CommandException(ResultCodes.OperationFailed, "simplification removed all triangles");
                MeshFiles.Write(args.String("output"), mesh, args.Bool("binary"), warnings: warnings);

                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = args.String("output"), ["target"] = targets[0] };
                o["input_mesh"] = MeshReport.Metrics(input, false);
                o["mesh"] = MeshReport.Metrics(mesh, args.Bool("self_intersections"));
                // (a result that is worse than the input, or that stops above its triangle target, is said so)
                if (MeshRobustRepair.NotCleanReason(input, true) == "") {
                    string notClean = MeshRobustRepair.NotCleanReason(mesh, true);
                    if (notClean != "")
                        warnings.Add("the simplified mesh is not clean (" + notClean + ") although the input was; the target may be too small for this shape");
                }
                int asked = targets[0] == "triangles" ? args.Integer("triangles") : targets[0] == "ratio" ? Math.Max(1, (int)Math.Round(args.Number("ratio") * input.TriangleCount)) : int.MaxValue;
                if (mesh.TriangleCount > asked)
                    warnings.Add($"the triangle target {asked} was not reached: {mesh.TriangleCount} triangles remain");
                if (partitioned) o["used_partition"] = usedPartition;
                else {
                    o["self_intersection_check"] = r.CheckStatus.ToString();     // (Repeated: reduced again with the guard)
                    o["largest_error_estimate"] = r.LargestErrorEstimate;
                    if (SolidOps.ShapeHint(r, input, mesh) is string hint)
                        warnings.Add(hint);
                    o["shape_check"] = r.ShapeStatus.ToString();     // (KeptByRepeat: reduced again with a limit on the distance)
                }
                if (args.Bool("deviation"))
                    o["hausdorff"] = Hausdorff(input, mesh);
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }


        // ---- uv ----

        static JsonObject DistortionInfo(ParameterizationDistortion d)
        {
            return new JsonObject() {
                ["mean_area"] = MeshReport.Num(d.MeanAreaDistortion),
                ["max_area"] = MeshReport.Num(d.MaxAreaDistortion),
                ["mean_conformal"] = MeshReport.Num(d.MeanConformal),
                ["max_conformal"] = MeshReport.Num(d.MaxConformal),
                ["mean_angle_error"] = MeshReport.Num(d.MeanAngleError),
                ["flipped_triangles"] = d.FlippedTriangles,
            };
        }

        static Command Uv()
        {
            var c = new Command() {
                Name = "uv",
                Description = "UV atlas (UVAtlasGenerator) of any mesh, closed or open, of any genus: seams through automatically placed cones " +
                    "(BFF with cone singularities) where that gives one overlap-free chart, otherwise charts grown by normal and flattened with BFF, " +
                    "split while a chart exceeds the distortion limits; packed into the unit square and checked for overlaps with exact predicates. " +
                    "The output has the vertices split along the seams, with per-vertex UVs (OBJ, PLY, glTF/GLB, g3mesh keep them). " +
                    "atlas_status 'distortion_limit_exceeded' means overlap-free, but max_charts was not enough for the limits.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("method", ParamType.String, "auto: cones where they work, else charts; cones; charts; single: one chart per component") {
                Default = "auto", Enum = new[] { "auto", "cones", "charts", "single" } });
            c.Params.Add(new Param("max_area_distortion", ParamType.Number, "per chart: mean |log(area ratio)| (0 = area preserving)") { Default = 0.25 });
            c.Params.Add(new Param("max_conformal_distortion", ParamType.Number, "per chart: mean conformal distortion s1/s2 (1 = conformal)") { Default = 1.2 });
            c.Params.Add(new Param("max_charts", ParamType.Integer, "at most this many charts; at 1024 a run that fails at the limit is tried again with 4096 (chart_limit reports the one used)") { Default = 1024 });
            c.Params.Add(new Param("max_normal_angle", ParamType.Number, "charts: largest angle between a triangle normal and its chart normal (degrees)") { Default = 50.0 });
            c.Params.Add(new Param("feature_weight", ParamType.Number, "seams prefer sharp edges (0 = shortest seams)") { Default = 1.0 });
            c.Params.Add(new Param("padding", ParamType.Number, "gap between charts in the unit square, in [0, 0.25); lowered (and reported) if the packer finds no layout with it") { Default = 0.005 });
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                double maxArea = args.Number("max_area_distortion"), maxConf = args.Number("max_conformal_distortion");
                double padding = args.Number("padding"), angle = args.Number("max_normal_angle");
                if (!(maxArea > 0))
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_area_distortion' must be > 0");
                if (!(maxConf >= 1))
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_conformal_distortion' must be >= 1");
                if (args.Integer("max_charts") < 1)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_charts' must be >= 1");
                if (!(padding >= 0 && padding < UVPacker.MaxPadding))
                    throw new CommandException(ResultCodes.InvalidArguments, "'padding' must be in [0, " + UVPacker.MaxPadding.ToString(System.Globalization.CultureInfo.InvariantCulture) + ")");
                if (!(angle > 0 && angle <= 180))
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_normal_angle' must be in (0, 180]");
                if (!(args.Number("feature_weight") >= 0))
                    throw new CommandException(ResultCodes.InvalidArguments, "'feature_weight' must be >= 0");
                var warnings = new List<string>();
                if (!MeshFiles.StoresUVs(args.String("output")))
                    warnings.Add("the output format does not store UVs (use " + string.Join(", ", MeshFiles.UVFormats) + ")");
                DMesh3 mesh = MeshFiles.Read(args.String("input"), warnings);
                var methods = new Dictionary<string, UVAtlasGenerator.Methods>() {
                    ["auto"] = UVAtlasGenerator.Methods.Auto, ["cones"] = UVAtlasGenerator.Methods.Cones,
                    ["charts"] = UVAtlasGenerator.Methods.Charts, ["single"] = UVAtlasGenerator.Methods.SingleChart,
                };
                var atlas = new UVAtlasGenerator(mesh) {
                    Method = methods[args.String("method")],
                    MaxAreaDistortion = maxArea, MaxConformalDistortion = maxConf,
                    MaxCharts = args.Integer("max_charts"), MaxNormalAngle = angle,
                    FeatureWeight = args.Number("feature_weight"), Padding = padding,
                };
                atlas.Compute();
                if ((atlas.Status != UVAtlasStatus.Success && atlas.Status != UVAtlasStatus.DistortionLimitExceeded && atlas.Status != UVAtlasStatus.ChartLimitExceeded) || atlas.AtlasMesh == null)
                    throw new CommandException(ResultCodes.OperationFailed, "uv atlas failed: " + atlas.Error);
                if (atlas.Status == UVAtlasStatus.DistortionLimitExceeded || atlas.Status == UVAtlasStatus.ChartLimitExceeded)
                    warnings.Add(atlas.Error);
                else if (atlas.FloatRoundingDefects > 0)
                    warnings.Add(atlas.Error ?? (atlas.FloatRoundingDefects + " stored-float UV rounding defect(s) remain (double UVs are valid)"));
                if (atlas.PaddingLowered)
                    warnings.Add("the packer found no layout with padding " + MeshReport.Num(padding) + ": the gap was lowered to " + MeshReport.Num(atlas.AchievedPadding));
                if (atlas.InconsistentWindingEdges > 0)
                    warnings.Add("input mesh has " + atlas.InconsistentWindingEdges + " inconsistently wound interior edge" + (atlas.InconsistentWindingEdges == 1 ? "" : "s") + " (split along seams; turned triangles keep their input orientation)");
                MeshFiles.Write(args.String("output"), atlas.AtlasMesh, args.Bool("binary"), uvs: true, warnings: warnings);

                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = args.String("output"), ["method"] = args.String("method") };
                o["atlas_status"] = atlas.Status == UVAtlasStatus.Success ? "success"
                    : atlas.Status == UVAtlasStatus.ChartLimitExceeded ? "chart_limit_exceeded"
                    : "distortion_limit_exceeded";
                o["charts"] = atlas.ChartCount;
                o["chart_limit"] = atlas.ChartLimit;
                o["charts_over_limit"] = atlas.ChartsOverLimit;
                o["chart_methods"] = new JsonObject(atlas.Charts.GroupBy(ch => ch.Method).OrderBy(g => g.Key)
                    .Select(g => new KeyValuePair<string, JsonNode>(g.Key, g.Count())));
                o["cones"] = atlas.ConeCount;
                o["cone_components"] = atlas.ConeComponents;
                o["seam_length"] = MeshReport.Num(atlas.SeamLength);
                o["coverage"] = MeshReport.Num(atlas.Coverage);
                o["achieved_padding"] = MeshReport.Num(atlas.AchievedPadding);
                o["padding_lowered"] = atlas.PaddingLowered;
                o["overlapping_pairs"] = atlas.Overlap.OverlappingPairs;
                o["inverted_triangles"] = atlas.Overlap.InvertedTriangles;
                o["float_rounding_defects"] = atlas.FloatRoundingDefects;
                o["distortion"] = DistortionInfo(atlas.Distortion);
                o["input_mesh"] = MeshReport.Metrics(mesh, false);
                o["vertices"] = atlas.AtlasMesh.VertexCount;
                o["triangles"] = atlas.AtlasMesh.TriangleCount;
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }


        // ---- convert ----

        static Command Convert()
        {
            var c = new Command() {
                Name = "convert",
                Description = "Convert a mesh file to another format (by extension): STL, OBJ, OFF, PLY, 3MF, glTF/GLB, g3mesh. " +
                    "All meshes of the input are merged into one.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(Binary());
            c.Run = args => {
                string outPath = args.String("output");
                MeshFiles.CheckWritable(outPath);
                var warnings = new List<string>();
                DMesh3 mesh = MeshFiles.Read(args.String("input"), warnings);
                MeshFiles.WarnDroppedAttributes(outPath, mesh, warnings);
                MeshFiles.Write(outPath, mesh, args.Bool("binary"),
                    uvs: mesh.HasVertexUVs, groups: mesh.HasTriangleGroups,
                    normals: mesh.HasVertexNormals, colors: mesh.HasVertexColors,
                    warnings: warnings);
                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = outPath };
                o["vertices"] = mesh.VertexCount;
                o["triangles"] = mesh.TriangleCount;
                o["bytes"] = new FileInfo(outPath).Length;
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }
    }
}
