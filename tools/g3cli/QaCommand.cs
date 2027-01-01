// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading;
using g3;
using gs;

namespace g3cli
{
    /// <summary>
    /// End-to-end geometry QA command ('qa') and MCP tool returning qa_report.json:
    /// pre-check metrics, post-check metrics, repair actions taken, mandatory signed deviation
    /// and volume delta against the input, and the components/faces that fail.
    /// </summary>
    public static partial class Commands
    {
        public const string QaSchemaVersion = "1.0";

        static Command QaCommand()
        {
            var c = new Command() {
                Name = "qa",
                Description = "Run geometry QA on a mesh and return qa_report.json: pre_check metrics, repair_actions taken, post_check metrics, " +
                    "mandatory signed_deviation and volume_delta against the input, and failing components and faces (boundary, bowtie, degenerate, " +
                    "inconsistent orientation, inverted components, exact self-intersection pairs, and high-deviation faces). " +
                    "A mesh verdict of 'fail' or 'refused' still returns code='ok' (MCP isError=false) so callers receive the diagnostic report; " +
                    "read/format/argument/write/cancellation errors return their normal error codes.",
            };
            c.Params.Add(Input());
            c.Params.Add(new Param("output", ParamType.String, "optional repaired mesh output path (not written if repair fails, is cancelled, or repair_mode='none')"));
            c.Params.Add(new Param("report", ParamType.String, "optional path to write qa_report.json"));
            c.Params.Add(new Param("repair_mode", ParamType.String, "repair pipeline: robust (MeshRobustRepair), auto (MeshAutoRepair), or none (check only)") {
                Default = "robust", Enum = new[] { "robust", "auto", "none" }
            });
            c.Params.Add(new Param("solidify_resolution", ParamType.Integer, "robust: grid cells along bounding-box diagonal of solidify fallback, 8..2048") { Default = 128 });
            c.Params.Add(new Param("min_volume_iou", ParamType.Number, "robust: minimum volume IoU before falling back, 0..1") { Default = 0.99 });
            c.Params.Add(new Param("exact_resolve", ParamType.Boolean, "robust: resolve self-intersections exactly before solidify") { Default = true });
            c.Params.Add(new Param("safe_rounding", ParamType.Boolean, "robust: repair rounding self-intersections and slivers after exact resolve") { Default = true });
            c.Params.Add(new Param("alpha_wrap", ParamType.Boolean, "robust: last-resort alpha wrap fallback if solidify fails or is not clean") { Default = true });
            c.Params.Add(new Param("wrap_input", ParamType.String, "robust: which files get the alpha wrap of the file as it is in place of a repair (MeshRobustRepair.WrapInput): none, filled_spaces (files whose repair is refused, and those where the grid step filled a large open space, eg an attic), surface_files (these, and files that are mostly surfaces without thickness), surface_files_and_failures (these, and files whose repair loses surface). The wrap is an outer shape around the surfaces, not a repair") { Default = "filled_spaces", Enum = WrapInputs });
            c.Params.Add(new Param("deviation_sign", ParamType.String, "sign method for MeshDeviation against the input") {
                Default = "winding_number", Enum = new[] { "winding_number", "exact_winding_number", "pseudo_normal", "unsigned" }
            });
            c.Params.Add(new Param("certified_deviation", ParamType.Boolean, "also compute certified one-sided Hausdorff bounds (MeshHausdorffDistance)") { Default = true });
            c.Params.Add(new Param("certified_tolerance", ParamType.Number, "absolute tolerance for certified Hausdorff bound (0 = 1e-4 * input diagonal)") { Default = 0.0 });
            c.Params.Add(SelfIntersections());
            c.Params.Add(new Param("max_failures", ParamType.Integer, "maximum items listed per failure list (counts remain exact), 0..10000") { Default = 100 });
            c.Params.Add(new Param("max_deviation_ratio", ParamType.Number, "pass-line ceiling on max_absolute_deviation / input_diagonal") { Default = 0.02 });
            c.Params.Add(new Param("max_volume_delta_ratio", ParamType.Number, "pass-line ceiling on |volume_delta| / |input_volume| (or 1 - volume_iou under winding_iou_only; values > 1.0 always pass winding_iou_only)") { Default = 0.05 });
            c.Params.Add(new Param("volume_iou_samples", ParamType.Integer, "deterministic sample count for MeshRepairMetrics.VolumeIoU, 100..20000000") { Default = 100000 });
            c.Params.Add(Binary());
            c.Params.Add(new Param("timeout_ms", ParamType.Integer, "cooperative timeout in milliseconds (0 = no per-call limit)") { Default = 0 });
            c.Run = RunQa;
            return c;
        }

        static JsonObject RunQa(Args args)
        {
            string inputPath = args.String("input");
            string outputPath = args.Has("output") ? args.String("output") : null;
            string reportPath = args.Has("report") ? args.String("report") : null;
            string repairMode = args.String("repair_mode");

            if (repairMode == "none" && outputPath != null)
                throw new CommandException(ResultCodes.InvalidArguments, "'output' cannot be used with repair_mode='none'");
            if (outputPath != null)
                MeshFiles.CheckWritable(outputPath);
            if (reportPath != null)
                CheckReportWritable(reportPath);

            int solidifyRes = args.Integer("solidify_resolution");
            if (solidifyRes < 8 || solidifyRes > 2048)
                throw new CommandException(ResultCodes.InvalidArguments, "'solidify_resolution' must be in 8..2048");
            double minVolIoU = args.Number("min_volume_iou");
            if (!double.IsFinite(minVolIoU) || minVolIoU < 0 || minVolIoU > 1)
                throw new CommandException(ResultCodes.InvalidArguments, "'min_volume_iou' must be a finite number in 0..1");
            double certTol = NonNegative(args, "certified_tolerance");
            int maxFailures = args.Integer("max_failures");
            if (maxFailures < 0 || maxFailures > 10000)
                throw new CommandException(ResultCodes.InvalidArguments, "'max_failures' must be in 0..10000");
            double maxDevRatio = NonNegative(args, "max_deviation_ratio");
            double maxVolDeltaRatio = NonNegative(args, "max_volume_delta_ratio");
            int volIoUSamples = args.Integer("volume_iou_samples");
            if (volIoUSamples < 100 || volIoUSamples > MaxSamples)
                throw new CommandException(ResultCodes.InvalidArguments, $"'volume_iou_samples' must be in 100..{MaxSamples}");
            var devSign = ParseEnum<MeshDeviation.Signs>(args.String("deviation_sign"));
            bool certifiedDev = args.Bool("certified_deviation");
            bool selfInt = args.Bool("self_intersections");
            bool binary = args.Bool("binary");

            var warnings = new List<string>();
            DMesh3 input = MeshFiles.Read(inputPath, warnings);
            args.Cancellation.ThrowIfCancellationRequested();

            // Use triangle-referenced bounds so unused far vertices do not skew diagonal ratios or degenerate thresholds.
            AxisAlignedBox3d inputBounds = input.TriangleCount > 0 ? MeshRepairMetrics.TriangleBounds(input) : AxisAlignedBox3d.Zero;
            double inputDiag = inputBounds.DiagonalLength;
            JsonObject preCheck = BuildQaMeshMetrics(input, inputBounds, selfInt, out List<Index2i> preSelfIntPairs);
            bool preClosed = preCheck["closed"]?.GetValue<bool>() ?? false;
            int preInconsistent = preCheck["inconsistent_orientation_edges"]?.GetValue<int>() ?? 0;
            int preInverted = preCheck["inverted_components"]?.GetValue<int>() ?? 0;
            int? preSelfInt = preCheck["self_intersections"]?.GetValue<int>();
            double inputVolume = preCheck["volume"] is JsonValue iv ? iv.GetValue<double>() : double.NaN;
            bool inputOrientReliable = preClosed && preInconsistent == 0 && preInverted == 0 && preSelfInt == 0;

            args.Cancellation.ThrowIfCancellationRequested();

            // Execute requested repair mode on a copy so input remains intact for deviation & volume delta.
            bool repairSucceeded;
            bool identicalToInput = false;
            DMesh3 result = null;
            string resultReason = null;
            JsonObject repairActions = new JsonObject() {
                ["mode"] = repairMode,
                ["applied"] = repairMode != "none",
            };

            if (repairMode == "none") {
                repairSucceeded = true;
                identicalToInput = true;
                result = input;
                repairActions["succeeded"] = true;
                repairActions["result_path"] = "None";
                repairActions["actions"] = new JsonArray();
                repairActions["result_reason"] = null;
                repairActions["result_code"] = null;
            } else if (repairMode == "auto") {
                var autoRepair = CreateQaAutoRepair(new DMesh3(input), args.Cancellation);
                repairSucceeded = autoRepair.Apply();
                if (args.Cancellation.IsCancellationRequested)
                    throw new OperationCanceledException();
                result = repairSucceeded && autoRepair.Mesh != null && autoRepair.Mesh.TriangleCount > 0 ? autoRepair.Mesh : null;
                repairSucceeded = repairSucceeded && result != null;
                resultReason = repairSucceeded ? null : "auto repair failed";
                repairActions["succeeded"] = repairSucceeded;
                repairActions["result_path"] = result != null ? "Repair" : "None";
                repairActions["actions"] = repairSucceeded ? new JsonArray("auto_repair") : new JsonArray();
                repairActions["effective_repair_tolerance"] = MeshReport.Num(autoRepair.EffectiveRepairTolerance);
                repairActions["effective_min_edge_length"] = MeshReport.Num(autoRepair.EffectiveMinEdgeLength);
                repairActions["result_reason"] = resultReason;
                repairActions["result_code"] = null;
            } else {
                var repair = new MeshRobustRepair(new DMesh3(input)) {
                    SolidifyResolution = solidifyRes,
                    MinVolumeIoU = minVolIoU,
                    CheckSelfIntersections = true,
                    ExactResolve = args.Bool("exact_resolve"),
                    SafeRounding = args.Bool("safe_rounding"),
                    AlphaWrapFallback = args.Bool("alpha_wrap"),
                    WrapInput = WrapInputOf(args.String("wrap_input")),
                    MeasureResultVolumeIoU = true,
                    CancelF = () => args.Cancellation.IsCancellationRequested,
                };
                repairSucceeded = repair.Apply();
                if (args.Cancellation.IsCancellationRequested)
                    throw new OperationCanceledException();

                // Never treat a refused repair's un-repaired input copy or rejected candidate as a repaired output.
                result = repairSucceeded && repair.Mesh != null && repair.Mesh.TriangleCount > 0 ? repair.Mesh : null;
                repairSucceeded = repairSucceeded && result != null;
                identicalToInput = repairSucceeded && repair.ResultPath == MeshRobustRepair.ResultPaths.PassThrough;
                resultReason = string.IsNullOrEmpty(repair.ResultReason)
                    ? (repairSucceeded ? null : "repair returned no valid mesh")
                    : repair.ResultReason;

                var actions = new JsonArray();
                if (repair.PassedThroughTriangles > 0) actions.Add("pass_through");
                if (repair.ResultPath != MeshRobustRepair.ResultPaths.PassThrough && repair.ResultPath != MeshRobustRepair.ResultPaths.None)
                    actions.Add("auto_repair");
                if (repair.UsedExactResolve) actions.Add("exact_resolve");
                if (repair.UsedSolidify) actions.Add("solidify");
                if (repair.UsedAlphaWrap) actions.Add("alpha_wrap");
                if (repair.ClusterCount > 0) actions.Add("per_cluster_repair");
                if (repair.ThinComponentsRemoved > 0) actions.Add("thin_components_removed");

                repairActions["succeeded"] = repairSucceeded;
                repairActions["result_path"] = repair.ResultPath.ToString();
                repairActions["actions"] = actions;
                repairActions["passed_through_triangles"] = repair.PassedThroughTriangles;
                repairActions["loose_triangles_left_out"] = repair.LooseTrianglesLeftOut;
                repairActions["exact_resolve_used"] = repair.UsedExactResolve;
                repairActions["exact_resolve_rounds_used"] = repair.ExactResolveRoundsUsed;
                repairActions["exact_resolve_reason"] = string.IsNullOrEmpty(repair.ExactResolveReason) ? null : repair.ExactResolveReason;
                repairActions["exact_resolve_code"] = ReasonCode(repair.ExactResolveReason);
                repairActions["used_input"] = repair.UsedInput;
                repairActions["fallback_reason"] = string.IsNullOrEmpty(repair.FallbackReason) ? null : repair.FallbackReason;
                repairActions["solidify_used"] = repair.UsedSolidify;
                repairActions["solidify_reason"] = string.IsNullOrEmpty(repair.SolidifyReason) ? null : repair.SolidifyReason;
                repairActions["solidify_cell_size"] = repair.Solidify != null ? MeshReport.Num(repair.Solidify.UsedCellSize) : null;
                repairActions["alpha_wrap_used"] = repair.UsedAlphaWrap;
                repairActions["alpha_wrap_reason"] = string.IsNullOrEmpty(repair.WrapReason) ? null : repair.WrapReason;
                repairActions["alpha_wrap_triangles"] = repair.AlphaWrapTriangles;
                repairActions["alpha_wrap_simplified"] = repair.AlphaWrapSimplified;
                repairActions["alpha_wrap_quality_improved"] = repair.AlphaWrapQualityImproved;
                repairActions["alpha_wrap_coarsening"] = MeshReport.Num(repair.AlphaWrapCoarsening);
                repairActions["alpha_wrap_alpha"] = repair.AlphaWrap != null ? MeshReport.Num(repair.AlphaWrap.UsedAlpha) : null;
                repairActions["alpha_wrap_offset"] = repair.AlphaWrap != null ? MeshReport.Num(repair.AlphaWrap.UsedOffset) : null;
                repairActions["cluster_count"] = repair.ClusterCount;
                repairActions["thin_components_removed"] = repair.ThinComponentsRemoved;
                repairActions["thin_components_area"] = MeshReport.Num(repair.ThinComponentsArea);
                repairActions["topology_changed"] = repair.TopologyChanged;
                repairActions["genus_before"] = MeshReport.Num(repair.GenusBefore);
                repairActions["genus_after"] = MeshReport.Num(repair.GenusAfter);
                repairActions["repair_volume_iou"] = MeshReport.Num(repair.RepairVolumeIoU);
                repairActions["result_volume_iou"] = MeshReport.Num(repair.ResultVolumeIoU);
                AddLosses(repairActions, repair);
                if (repairSucceeded) {
                    string lost = LossWarning(repair);
                    if (lost != "") warnings.Add(lost);
                    if (repair.InputWrapReason != "") warnings.Add(repair.InputWrapWarning);
                }
                if (repair.NextStep != "") warnings.Add(NextStepText(repair));
                repairActions["result_reason"] = resultReason;
                repairActions["result_code"] = ReasonCode(repair.ResultReason);
                repairActions["exact_resolve_rounding"] = RoundingInfo(repair.ExactResolveRounding);
                repairActions["separated_rounding"] = RoundingInfo(repair.SeparatedRounding);
                var phases = new JsonObject();
                foreach (var kv in repair.PhaseMilliseconds.OrderBy(k => k.Key, StringComparer.Ordinal))
                    phases[kv.Key] = kv.Value;
                repairActions["phase_milliseconds"] = phases;
            }

            args.Cancellation.ThrowIfCancellationRequested();

            JsonObject postCheck;
            List<Index2i> postSelfIntPairs;
            AxisAlignedBox3d postBounds = AxisAlignedBox3d.Zero;
            if (result == null) {
                postCheck = null;
                postSelfIntPairs = null;
            } else if (identicalToInput) {
                postCheck = (JsonObject)preCheck.DeepClone();
                postSelfIntPairs = preSelfIntPairs;
                postBounds = inputBounds;
            } else {
                postBounds = result.TriangleCount > 0 ? MeshRepairMetrics.TriangleBounds(result) : AxisAlignedBox3d.Zero;
                postCheck = BuildQaMeshMetrics(result, postBounds, selfInt, out postSelfIntPairs);
            }

            bool postClean = postCheck != null && (postCheck["clean"]?.GetValue<bool>() ?? false);
            bool postClosed = postCheck != null && (postCheck["closed"]?.GetValue<bool>() ?? false);
            int postInconsistent = postCheck?["inconsistent_orientation_edges"]?.GetValue<int>() ?? 0;
            int postInverted = postCheck?["inverted_components"]?.GetValue<int>() ?? 0;
            int? postSelfInt = postCheck?["self_intersections"]?.GetValue<int>();
            bool outputOrientReliable = postClosed && postInconsistent == 0 && postInverted == 0 && postSelfInt == 0;
            double outputVolume = postCheck != null && postCheck["volume"] is JsonValue ov ? ov.GetValue<double>() : double.NaN;

            // Mandatory field 1: signed_deviation
            double devThresholdAbs = inputDiag > 0 && double.IsFinite(inputDiag) ? maxDevRatio * inputDiag : double.NaN;
            JsonObject signedDev = ComputeQaSignedDeviation(
                input, result, inputDiag, identicalToInput, devSign, certifiedDev, certTol, maxDevRatio, devThresholdAbs,
                args.Cancellation, out bool devAvailable, out bool devWithin,
                out double[] vertexDeviation, out double[] triDevUpper);

            args.Cancellation.ThrowIfCancellationRequested();

            // Mandatory field 2: volume_delta
            bool isKnownValidSolidPassThrough = identicalToInput
                && (repairMode == "robust" || (inputOrientReliable && double.IsFinite(inputVolume) && Math.Abs(inputVolume) > 0));
            JsonObject volumeDelta = ComputeQaVolumeDelta(
                input, result, isKnownValidSolidPassThrough, inputVolume, outputVolume, preClosed, postClosed,
                inputOrientReliable, outputOrientReliable, volIoUSamples, maxVolDeltaRatio,
                out bool volAvailable, out bool volWithin);

            args.Cancellation.ThrowIfCancellationRequested();

            // Failing components and faces
            DMesh3 failureTarget = result != null ? result : input;
            AxisAlignedBox3d failureBounds = result != null ? postBounds : inputBounds;
            List<Index2i> failureSelfIntPairs = result != null ? postSelfIntPairs : preSelfIntPairs;
            string failureTargetName = result != null ? (repairMode == "none" ? "pre_check" : "post_check") : "pre_check";
            JsonObject failures = CollectQaFailures(
                failureTarget, failureBounds, failureTargetName, selfInt, failureSelfIntPairs, maxFailures,
                result != null && !identicalToInput ? vertexDeviation : null,
                result != null && !identicalToInput ? triDevUpper : null,
                devThresholdAbs,
                out int totalFailingComponents, out int totalFailingFaces);

            args.Cancellation.ThrowIfCancellationRequested();

            // Write optional --output only after all computations and cancellation checkpoints complete.
            if (outputPath != null && repairSucceeded && result != null) {
                MeshFiles.Write(outputPath, result, binary, warnings: warnings);
            }

            // Verdict per pre-registered pass line (#3125)
            var verdictReasons = new List<string>();
            if (repairMode != "none" && !repairSucceeded)
                verdictReasons.Add("repair_failed: " + (resultReason ?? "unknown"));
            if (!postClean) {
                string notClean = postCheck?["not_clean_reasons"]?.GetValue<string>()
                    ?? postCheck?["not_clean_reason"]?.GetValue<string>()
                    ?? "empty";
                verdictReasons.Add("not_clean: " + notClean);
            }
            if (!devAvailable)
                verdictReasons.Add("signed_deviation_unavailable");
            else if (!devWithin)
                verdictReasons.Add("signed_deviation_exceeded");
            if (!volAvailable)
                verdictReasons.Add("volume_delta_unavailable");
            else if (!volWithin)
                verdictReasons.Add("volume_delta_exceeded");
            if ((totalFailingComponents > 0 || totalFailingFaces > 0) && verdictReasons.Count == 0)
                verdictReasons.Add("failing_elements_present");

            string verdict = (repairMode != "none" && !repairSucceeded)
                ? "refused"
                : (verdictReasons.Count == 0 ? "pass" : "fail");
            bool passed = verdict == "pass";

            if (!selfInt)
                warnings.Add("self-intersections were skipped (--no-self-intersections); clean is false until checked");

            var o = new JsonObject() {
                ["schema_version"] = QaSchemaVersion,
                ["input"] = inputPath,
                ["output"] = outputPath != null && repairSucceeded && result != null ? outputPath : null,
                ["report_path"] = reportPath,
                ["repair_mode"] = repairMode,
                ["verdict"] = verdict,
                ["passed"] = passed,
                ["verdict_reasons"] = new JsonArray(verdictReasons.Select(r => (JsonNode)r).ToArray()),
                ["thresholds"] = new JsonObject() {
                    ["max_deviation_ratio"] = maxDevRatio,
                    ["max_volume_delta_ratio"] = maxVolDeltaRatio,
                    ["min_volume_iou"] = minVolIoU,
                    ["self_intersections_checked"] = selfInt,
                },
                ["pre_check"] = preCheck,
                ["post_check"] = postCheck,
                ["repair_actions"] = repairActions,
                ["signed_deviation"] = signedDev,
                ["volume_delta"] = volumeDelta,
                ["failures"] = failures,
                ["warnings"] = Warnings(warnings),
            };

            if (reportPath != null) {
                var fileJson = Commands.Ok("qa", (JsonObject)o.DeepClone());
                WriteQaReportFile(reportPath, fileJson);
            }
            return o;
        }

        static JsonObject BuildQaMeshMetrics(DMesh3 mesh, AxisAlignedBox3d triBounds, bool checkSelfIntersections, out List<Index2i> selfIntPairs)
        {
            JsonObject o = MeshReport.Metrics(mesh, selfIntersections: false);
            double diag = triBounds.DiagonalLength;
            int degenerate = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if (IsQaDegenerateTriangle(mesh, tid, triBounds))
                    degenerate++;
            }
            o["degenerate_triangles"] = degenerate;
            o["bounds"] = new JsonObject() {
                ["min"] = MeshReport.Vec(triBounds.Min),
                ["max"] = MeshReport.Vec(triBounds.Max),
                ["size"] = MeshReport.Vec(triBounds.Diagonal),
                ["diagonal"] = MeshReport.Num(diag),
            };

            bool closed = o["closed"]?.GetValue<bool>() ?? false;
            int bowties = o["bowtie_vertices"]?.GetValue<int>() ?? 0;
            int inconsistent = o["inconsistent_orientation_edges"]?.GetValue<int>() ?? 0;
            int inverted = o["inverted_components"]?.GetValue<int>() ?? 0;

            selfIntPairs = checkSelfIntersections && mesh.TriangleCount > 0
                ? MeshRepairMetrics.SelfIntersectionPairs(mesh)
                : null;
            int? selfInt = selfIntPairs?.Count;
            o["self_intersections"] = selfInt;

            var defects = mesh.TriangleCount == 0 ? MeshRobustRepair.Defects.Empty : MeshRobustRepair.Defects.None;
            if (mesh.TriangleCount > 0) {
                if (!closed) defects |= MeshRobustRepair.Defects.NotClosed;
                if (bowties > 0) defects |= MeshRobustRepair.Defects.Bowties;
                if (degenerate > 0) defects |= MeshRobustRepair.Defects.DegenerateTriangles;
                if (inconsistent > 0) defects |= MeshRobustRepair.Defects.InconsistentOrientation;
                if (inverted > 0) defects |= MeshRobustRepair.Defects.InsideOutComponents;
                if ((selfInt ?? 0) > 0) defects |= MeshRobustRepair.Defects.SelfIntersections;
            }
            o["clean"] = defects == MeshRobustRepair.Defects.None && selfInt.HasValue;
            o["not_clean_reason"] = defects == MeshRobustRepair.Defects.None
                ? (selfInt.HasValue ? null : "self-intersections not checked")
                : MeshRobustRepair.DescribeDefects(FirstDefectBit(defects));
            o["not_clean_reasons"] = defects == MeshRobustRepair.Defects.None ? null : MeshRobustRepair.DescribeDefects(defects);
            return o;
        }

        static bool IsQaDegenerateTriangle(DMesh3 mesh, int tid, AxisAlignedBox3d bounds)
        {
            double diag = bounds.DiagonalLength;
            if (double.IsFinite(diag) && diag > 1e-100 && diag < 1e140) {
                double area = mesh.GetTriArea(tid);
                if (!double.IsFinite(area))
                    return true;
                double areaEps = 1e-12 * diag * diag;
                return area < areaEps;
            }

            // Power-of-two scaling avoids overflow/underflow of diag*diag and triangle areas at extreme coordinates.
            Index3i t = mesh.GetTriangle(tid);
            Vector3d v0 = mesh.GetVertex(t.a);
            Vector3d v1 = mesh.GetVertex(t.b);
            Vector3d v2 = mesh.GetVertex(t.c);
            if (!double.IsFinite(v0.x) || !double.IsFinite(v0.y) || !double.IsFinite(v0.z)
                || !double.IsFinite(v1.x) || !double.IsFinite(v1.y) || !double.IsFinite(v1.z)
                || !double.IsFinite(v2.x) || !double.IsFinite(v2.y) || !double.IsFinite(v2.z))
                return true;

            double maxSpan = Math.Max(bounds.Width, Math.Max(bounds.Height, bounds.Depth));
            if (!double.IsFinite(maxSpan) || maxSpan == 0.0) {
                double sSpan = Math.Max(
                    Math.Max(Math.Abs(bounds.Max.x * 0.5 - bounds.Min.x * 0.5), Math.Abs(bounds.Max.y * 0.5 - bounds.Min.y * 0.5)),
                    Math.Abs(bounds.Max.z * 0.5 - bounds.Min.z * 0.5));
                if (sSpan == 0.0)
                    return true;
                maxSpan = sSpan;
            }
            int exp = Math.ILogB(maxSpan);
            double invScale = Math.ScaleB(1.0, -exp);
            Vector3d e1 = (v1 * invScale) - (v0 * invScale);
            Vector3d e2 = (v2 * invScale) - (v0 * invScale);
            double scaledArea = 0.5 * e1.Cross(e2).Length;
            if (!double.IsFinite(scaledArea))
                return true;
            Vector3d scaledDiag = (bounds.Max * invScale) - (bounds.Min * invScale);
            double scaledDiagSq = scaledDiag.LengthSquared;
            return scaledArea < 1e-12 * scaledDiagSq;
        }

        static JsonObject ZeroStatsReport(int count, double totalWeight)
        {
            return new JsonObject() {
                ["count"] = count,
                ["total_weight"] = MeshReport.Num(totalWeight),
                ["min"] = 0.0, ["max"] = 0.0, ["mean"] = 0.0, ["std_dev"] = 0.0, ["rms"] = 0.0,
                ["mean_absolute"] = 0.0, ["max_absolute"] = 0.0, ["median"] = 0.0,
                ["absolute_p90"] = 0.0, ["absolute_p95"] = 0.0, ["absolute_p99"] = 0.0,
            };
        }

        static int CountUsedVertices(DMesh3 mesh)
        {
            int count = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(vid) > 0)
                    count++;
            }
            return count;
        }

        static JsonObject ComputeQaSignedDeviation(
            DMesh3 input, DMesh3 result, double inputDiag, bool identicalToInput,
            MeshDeviation.Signs sign, bool certified, double certTol, double maxDevRatio, double devThresholdAbs,
            System.Threading.CancellationToken cancel,
            out bool available, out bool withinThreshold,
            out double[] vertexDeviation, out double[] triDevUpper)
        {
            vertexDeviation = null;
            triDevUpper = null;
            bool isSigned = sign != MeshDeviation.Signs.Unsigned;
            string signName = ToSnake(sign.ToString());

            if (result == null || result.TriangleCount == 0) {
                available = false;
                withinThreshold = false;
                return new JsonObject() {
                    ["available"] = false,
                    ["unavailable_reason"] = "no repaired mesh produced",
                    ["signed"] = isSigned,
                    ["sign_method"] = signName,
                    ["area_weighted"] = null,
                    ["vertex_weighted"] = null,
                    ["hausdorff_lower_bound"] = null,
                    ["hausdorff_upper_bound"] = null,
                    ["max_absolute_deviation"] = null,
                    ["max_absolute_ratio_of_diagonal"] = null,
                    ["within_threshold"] = false,
                };
            }

            if (identicalToInput) {
                double area = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).y;
                int nv = CountUsedVertices(input);
                available = true;
                withinThreshold = true;
                return new JsonObject() {
                    ["available"] = true,
                    ["unavailable_reason"] = null,
                    ["signed"] = isSigned,
                    ["sign_method"] = signName,
                    ["area_weighted"] = ZeroStatsReport(nv, area),
                    ["vertex_weighted"] = ZeroStatsReport(nv, nv),
                    ["hausdorff_lower_bound"] = certified ? (JsonNode)0.0 : null,
                    ["hausdorff_upper_bound"] = certified ? (JsonNode)0.0 : null,
                    ["max_absolute_deviation"] = 0.0,
                    ["max_absolute_ratio_of_diagonal"] = 0.0,
                    ["within_threshold"] = true,
                };
            }

            var dev = new MeshDeviation(result, input) {
                Sign = sign,
                ComputeCertifiedBound = certified,
                CertifiedTolerance = certTol,
                CancelF = () => cancel.IsCancellationRequested,
            };
            bool ok = dev.Compute();
            if (cancel.IsCancellationRequested)
                throw new OperationCanceledException();

            if (!ok || dev.Statistics == null || dev.Statistics.Count == 0) {
                available = false;
                withinThreshold = false;
                return new JsonObject() {
                    ["available"] = false,
                    ["unavailable_reason"] = "MeshDeviation failed (non-finite coordinates or empty mesh)",
                    ["signed"] = isSigned,
                    ["sign_method"] = signName,
                    ["area_weighted"] = null,
                    ["vertex_weighted"] = null,
                    ["hausdorff_lower_bound"] = null,
                    ["hausdorff_upper_bound"] = null,
                    ["max_absolute_deviation"] = null,
                    ["max_absolute_ratio_of_diagonal"] = null,
                    ["within_threshold"] = false,
                };
            }

            vertexDeviation = dev.VertexDeviation;
            ResolveQaDeviationBounds(
                certified, dev.HausdorffUpperBound, dev.Statistics.MaxAbsolute, inputDiag, maxDevRatio,
                out double maxDev, out double maxRatio, out available, out withinThreshold);

            // Lazily compute certified per-triangle upper bounds only when certified Hausdorff exceeds the threshold.
            if (certified && double.IsFinite(maxDev) && double.IsFinite(devThresholdAbs) && maxDev > devThresholdAbs) {
                var triDev = new MeshDeviation(result, input) {
                    Sign = MeshDeviation.Signs.Unsigned,
                    ComputeCertifiedBound = false,
                    ComputeTriangleBounds = true,
                    CertifiedTolerance = certTol,
                    ReferenceSpatial = dev.ReferenceSpatial,
                    CancelF = () => cancel.IsCancellationRequested,
                };
                if (triDev.Compute())
                    triDevUpper = triDev.TriangleDeviationUpper;
                if (cancel.IsCancellationRequested)
                    throw new OperationCanceledException();
            }

            return new JsonObject() {
                ["available"] = available,
                ["unavailable_reason"] = available ? null : "non-finite certified bound, deviation, or invalid input diagonal",
                ["signed"] = isSigned,
                ["sign_method"] = signName,
                ["area_weighted"] = StatsReport(dev.Statistics),
                ["vertex_weighted"] = StatsReport(dev.VertexStatistics),
                ["hausdorff_lower_bound"] = certified ? Val(dev.HausdorffLowerBound) : null,
                ["hausdorff_upper_bound"] = certified ? Val(dev.HausdorffUpperBound) : null,
                ["max_absolute_deviation"] = Val(maxDev),
                ["max_absolute_ratio_of_diagonal"] = Val(maxRatio),
                ["within_threshold"] = withinThreshold,
            };
        }

        internal static MeshAutoRepair CreateQaAutoRepair(DMesh3 working, CancellationToken cancel)
        {
            return new MeshAutoRepair(working) {
                CheckSelfIntersections = false,   // qa checks the result itself
                Progress = new ProgressCancel(() => cancel.IsCancellationRequested),
            };
        }

        internal static void ResolveQaDeviationBounds(
            bool certified, double hausdorffUpper, double vertexMaxAbs, double inputDiag, double maxDevRatio,
            out double maxDev, out double maxRatio, out bool available, out bool withinThreshold)
        {
            // When certified bounds are requested, never silently fall back to vertex-only MaxAbsolute on non-finite bounds.
            maxDev = certified ? hausdorffUpper : vertexMaxAbs;
            maxRatio = inputDiag > 0 && double.IsFinite(inputDiag) && double.IsFinite(maxDev)
                ? maxDev / inputDiag
                : (maxDev == 0 ? 0.0 : double.NaN);

            available = double.IsFinite(maxDev) && double.IsFinite(maxRatio);
            withinThreshold = available && maxRatio <= maxDevRatio;
        }

        internal static JsonObject ComputeQaVolumeDelta(
            DMesh3 input, DMesh3 result, bool shortCircuitSolidIoU,
            double inputVolume, double outputVolume, bool inputClosed, bool outputClosed,
            bool inputOrientReliable, bool outputOrientReliable, int volIoUSamples, double maxVolDeltaRatio,
            out bool available, out bool withinThreshold)
        {
            if (result == null || result.TriangleCount == 0) {
                available = false;
                withinThreshold = false;
                return new JsonObject() {
                    ["available"] = false,
                    ["unavailable_reason"] = "no repaired mesh produced",
                    ["basis"] = "unavailable",
                    ["input_volume"] = inputClosed ? MeshReport.Num(inputVolume) : null,
                    ["output_volume"] = null,
                    ["delta"] = null,
                    ["relative_delta"] = null,
                    ["input_orientation_reliable"] = inputOrientReliable,
                    ["output_orientation_reliable"] = false,
                    ["volume_iou"] = null,
                    ["volume_missing"] = null,
                    ["volume_extra"] = null,
                    ["within_threshold"] = false,
                };
            }

            double delta = inputClosed && outputClosed && double.IsFinite(inputVolume) && double.IsFinite(outputVolume)
                ? outputVolume - inputVolume
                : double.NaN;
            double relDelta = double.IsFinite(delta)
                ? (Math.Abs(inputVolume) > 0 ? Math.Abs(delta) / Math.Abs(inputVolume) : (delta == 0 ? 0.0 : double.NaN))
                : double.NaN;

            double iou, missing, extra;
            if (shortCircuitSolidIoU) {
                iou = 1.0; missing = 0.0; extra = 0.0;
            } else {
                iou = MeshRepairMetrics.VolumeIoU(input, result, out missing, out extra, volIoUSamples, seed: 1);
            }

            string basis;
            string reason = null;
            if (inputOrientReliable && outputOrientReliable && double.IsFinite(relDelta)) {
                basis = "closed_signed_volume";
                available = true;
                withinThreshold = relDelta <= maxVolDeltaRatio;
            } else if (double.IsFinite(iou)) {
                basis = "winding_iou_only";
                available = true;
                withinThreshold = iou >= 1.0 - maxVolDeltaRatio;
            } else {
                basis = "unavailable";
                available = false;
                withinThreshold = false;
                reason = "neither reliable closed signed volume nor winding IoU is available";
            }

            return new JsonObject() {
                ["available"] = available,
                ["unavailable_reason"] = reason,
                ["basis"] = basis,
                ["input_volume"] = inputClosed ? MeshReport.Num(inputVolume) : null,
                ["output_volume"] = outputClosed ? MeshReport.Num(outputVolume) : null,
                ["delta"] = MeshReport.Num(delta),
                ["relative_delta"] = MeshReport.Num(relDelta),
                ["input_orientation_reliable"] = inputOrientReliable,
                ["output_orientation_reliable"] = outputOrientReliable,
                ["volume_iou"] = MeshReport.Num(iou),
                ["volume_missing"] = MeshReport.Num(missing),
                ["volume_extra"] = MeshReport.Num(extra),
                ["within_threshold"] = withinThreshold,
            };
        }

        static JsonObject CollectQaFailures(
            DMesh3 mesh, AxisAlignedBox3d triBounds, string targetName, bool checkSelfIntersections,
            List<Index2i> precomputedSelfIntPairs, int maxFailures,
            double[] vertexDeviation, double[] triDevUpper, double devThresholdAbs,
            out int totalFailingComponents, out int totalFailingFaces)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            int numComps = comps.Count;

            var triToComp = new Dictionary<int, int>(mesh.TriangleCount);
            for (int ci = 0; ci < numComps; ++ci) {
                foreach (int tid in comps.Components[ci].Indices)
                    triToComp[tid] = ci;
            }

            var boundaryFaces = new SortedSet<int>();
            var boundaryEdgesPerComp = new int[numComps];
            foreach (int eid in MeshIterators.BoundaryEdges(mesh)) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.a != DMesh3.InvalidID) {
                    boundaryFaces.Add(et.a);
                    if (triToComp.TryGetValue(et.a, out int ci))
                        boundaryEdgesPerComp[ci]++;
                }
            }

            var bowtieVerts = new SortedSet<int>();
            var bowtieFaces = new SortedSet<int>();
            foreach (int vid in MeshIterators.BowtieVertices(mesh)) {
                bowtieVerts.Add(vid);
                foreach (int tid in mesh.VtxTrianglesItr(vid))
                    bowtieFaces.Add(tid);
            }

            var degenFaces = new SortedSet<int>();
            var degenPerComp = new int[numComps];
            foreach (int tid in mesh.TriangleIndices()) {
                if (IsQaDegenerateTriangle(mesh, tid, triBounds)) {
                    degenFaces.Add(tid);
                    if (triToComp.TryGetValue(tid, out int ci))
                        degenPerComp[ci]++;
                }
            }

            int inconsistentEdgeCount = 0;
            var inconsistentFaces = new SortedSet<int>();
            var inconsistentPerComp = new int[numComps];
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                Index3i ta = mesh.GetTriangle(et.a), tb = mesh.GetTriangle(et.b);
                if ((IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                    == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID)) {
                    inconsistentEdgeCount++;
                    inconsistentFaces.Add(et.a);
                    inconsistentFaces.Add(et.b);
                    if (triToComp.TryGetValue(et.a, out int ci))
                        inconsistentPerComp[ci]++;
                }
            }

            var invertedFaces = new SortedSet<int>();
            var invertedCompSet = new HashSet<int>();
            List<int[]> invertedComps = mesh.TriangleCount > 0 && boundaryFaces.Count == 0
                ? MeshPostRepairCleanup.FindInvertedComponents(mesh)
                : new List<int[]>();
            foreach (int[] tris in invertedComps) {
                foreach (int tid in tris) {
                    invertedFaces.Add(tid);
                    if (triToComp.TryGetValue(tid, out int ci))
                        invertedCompSet.Add(ci);
                }
            }

            List<Index2i> selfIntPairs = precomputedSelfIntPairs
                ?? (checkSelfIntersections && mesh.TriangleCount > 0
                    ? MeshRepairMetrics.SelfIntersectionPairs(mesh)
                    : new List<Index2i>());
            var selfIntFaces = new SortedSet<int>();
            var selfIntPerComp = new int[numComps];
            foreach (Index2i pair in selfIntPairs) {
                selfIntFaces.Add(pair.a);
                selfIntFaces.Add(pair.b);
                if (triToComp.TryGetValue(pair.a, out int ca))
                    selfIntPerComp[ca]++;
                if (triToComp.TryGetValue(pair.b, out int cb) && cb != ca)
                    selfIntPerComp[cb]++;
            }

            var highDevFaces = new SortedSet<int>();
            var highDevPerComp = new int[numComps];
            if (double.IsFinite(devThresholdAbs)) {
                if (triDevUpper != null) {
                    foreach (int tid in mesh.TriangleIndices()) {
                        if (tid >= 0 && tid < triDevUpper.Length) {
                            double hi = triDevUpper[tid];
                            if (!double.IsFinite(hi) || hi > devThresholdAbs) {
                                highDevFaces.Add(tid);
                                if (triToComp.TryGetValue(tid, out int ci))
                                    highDevPerComp[ci]++;
                            }
                        }
                    }
                } else if (vertexDeviation != null) {
                    foreach (int tid in mesh.TriangleIndices()) {
                        Index3i tri = mesh.GetTriangle(tid);
                        if (ExceedsThreshold(vertexDeviation, tri.a, devThresholdAbs)
                            || ExceedsThreshold(vertexDeviation, tri.b, devThresholdAbs)
                            || ExceedsThreshold(vertexDeviation, tri.c, devThresholdAbs)) {
                            highDevFaces.Add(tid);
                            if (triToComp.TryGetValue(tid, out int ci))
                                highDevPerComp[ci]++;
                        }
                    }
                }
            }

            var allFailingFaces = new HashSet<int>(boundaryFaces);
            allFailingFaces.UnionWith(bowtieFaces);
            allFailingFaces.UnionWith(degenFaces);
            allFailingFaces.UnionWith(inconsistentFaces);
            allFailingFaces.UnionWith(invertedFaces);
            allFailingFaces.UnionWith(selfIntFaces);
            allFailingFaces.UnionWith(highDevFaces);

            var failingFacesByComp = new Dictionary<int, SortedSet<int>>();
            foreach (int tid in allFailingFaces) {
                if (triToComp.TryGetValue(tid, out int ci)) {
                    if (!failingFacesByComp.TryGetValue(ci, out SortedSet<int> set))
                        failingFacesByComp[ci] = set = new SortedSet<int>();
                    set.Add(tid);
                }
            }

            var bowtiePerComp = new int[numComps];
            foreach (int tid in bowtieFaces) {
                if (triToComp.TryGetValue(tid, out int ci))
                    bowtiePerComp[ci]++;
            }

            var failingComponents = new JsonArray();
            int failingCompCount = 0;
            for (int ci = 0; ci < numComps; ++ci) {
                var reasons = new List<string>();
                if (boundaryEdgesPerComp[ci] > 0) reasons.Add("not closed");
                if (bowtiePerComp[ci] > 0) reasons.Add("bowties");
                if (degenPerComp[ci] > 0) reasons.Add("degenerate triangles");
                if (inconsistentPerComp[ci] > 0) reasons.Add("inconsistent orientation");
                if (invertedCompSet.Contains(ci)) reasons.Add("inside-out component");
                if (selfIntPerComp[ci] > 0) reasons.Add("self-intersections");
                if (highDevPerComp[ci] > 0) reasons.Add("high deviation");
                if (reasons.Count == 0)
                    continue;

                failingCompCount++;
                if (failingComponents.Count >= maxFailures)
                    continue;

                int[] tris = comps.Components[ci].Indices;
                var cBounds = AxisAlignedBox3d.Empty;
                foreach (int tid in tris) {
                    Index3i t = mesh.GetTriangle(tid);
                    cBounds.Contain(mesh.GetVertex(t.a));
                    cBounds.Contain(mesh.GetVertex(t.b));
                    cBounds.Contain(mesh.GetVertex(t.c));
                }
                bool cClosed = boundaryEdgesPerComp[ci] == 0;
                Vector3d center = cBounds.Center;
                double cVol = cClosed ? MeshMeasurements.VolumeArea(mesh, tris, vid => mesh.GetVertex(vid) - center).x : double.NaN;
                failingFacesByComp.TryGetValue(ci, out SortedSet<int> cFaces);
                int sampleCap = Math.Min(maxFailures, 20);
                var sampleFaceIds = cFaces != null ? CappedIntArray(cFaces, sampleCap) : new JsonArray();

                failingComponents.Add(new JsonObject() {
                    ["component_id"] = ci,
                    ["triangles"] = tris.Length,
                    ["closed"] = cClosed,
                    ["boundary_edges"] = boundaryEdgesPerComp[ci],
                    ["bowtie_faces"] = bowtiePerComp[ci],
                    ["degenerate_triangles"] = degenPerComp[ci],
                    ["inconsistent_orientation_edges"] = inconsistentPerComp[ci],
                    ["inverted"] = invertedCompSet.Contains(ci),
                    ["self_intersection_pairs"] = selfIntPerComp[ci],
                    ["high_deviation_faces"] = highDevPerComp[ci],
                    ["volume"] = cClosed ? MeshReport.Num(cVol) : null,
                    ["bounds"] = new JsonObject() {
                        ["min"] = MeshReport.Vec(cBounds.Min),
                        ["max"] = MeshReport.Vec(cBounds.Max),
                        ["diagonal"] = MeshReport.Num(cBounds.DiagonalLength),
                    },
                    ["reasons"] = new JsonArray(reasons.Select(r => (JsonNode)r).ToArray()),
                    ["sample_face_ids"] = sampleFaceIds,
                    ["sample_face_ids_truncated"] = cFaces != null && cFaces.Count > sampleCap,
                });
            }

            bool isEmpty = mesh.TriangleCount == 0;
            bool isClean = !isEmpty
                && checkSelfIntersections
                && boundaryFaces.Count == 0
                && bowtieVerts.Count == 0
                && degenFaces.Count == 0
                && inconsistentEdgeCount == 0
                && invertedComps.Count == 0
                && selfIntPairs.Count == 0;

            var defects = isEmpty ? MeshRobustRepair.Defects.Empty : MeshRobustRepair.Defects.None;
            if (!isEmpty) {
                if (boundaryFaces.Count > 0) defects |= MeshRobustRepair.Defects.NotClosed;
                if (bowtieVerts.Count > 0) defects |= MeshRobustRepair.Defects.Bowties;
                if (degenFaces.Count > 0) defects |= MeshRobustRepair.Defects.DegenerateTriangles;
                if (inconsistentEdgeCount > 0) defects |= MeshRobustRepair.Defects.InconsistentOrientation;
                if (invertedComps.Count > 0) defects |= MeshRobustRepair.Defects.InsideOutComponents;
                if (selfIntPairs.Count > 0) defects |= MeshRobustRepair.Defects.SelfIntersections;
            }
            string notCleanReasons = defects == MeshRobustRepair.Defects.None ? null : MeshRobustRepair.DescribeDefects(defects);
            string firstReason = defects == MeshRobustRepair.Defects.None
                ? (checkSelfIntersections ? null : "self-intersections not checked")
                : MeshRobustRepair.DescribeDefects(FirstDefectBit(defects));

            totalFailingComponents = failingCompCount;
            totalFailingFaces = allFailingFaces.Count;

            var pairArr = new JsonArray();
            foreach (Index2i p in selfIntPairs.Take(maxFailures))
                pairArr.Add(new JsonArray(p.a, p.b));

            return new JsonObject() {
                ["target"] = targetName,
                ["clean"] = isClean,
                ["not_clean_reason"] = firstReason,
                ["not_clean_reasons"] = notCleanReasons,
                ["total_failing_components"] = totalFailingComponents,
                ["total_failing_faces"] = totalFailingFaces,
                ["components"] = failingComponents,
                ["components_truncated"] = failingCompCount > maxFailures,
                ["faces"] = new JsonObject() {
                    ["boundary_face_ids"] = CappedIntArray(boundaryFaces, maxFailures),
                    ["boundary_face_count"] = boundaryFaces.Count,
                    ["boundary_face_ids_truncated"] = boundaryFaces.Count > maxFailures,
                    ["bowtie_vertex_ids"] = CappedIntArray(bowtieVerts, maxFailures),
                    ["bowtie_vertex_count"] = bowtieVerts.Count,
                    ["bowtie_vertex_ids_truncated"] = bowtieVerts.Count > maxFailures,
                    ["bowtie_face_ids"] = CappedIntArray(bowtieFaces, maxFailures),
                    ["bowtie_face_count"] = bowtieFaces.Count,
                    ["bowtie_face_ids_truncated"] = bowtieFaces.Count > maxFailures,
                    ["degenerate_face_ids"] = CappedIntArray(degenFaces, maxFailures),
                    ["degenerate_face_count"] = degenFaces.Count,
                    ["degenerate_face_ids_truncated"] = degenFaces.Count > maxFailures,
                    ["inconsistent_edge_face_ids"] = CappedIntArray(inconsistentFaces, maxFailures),
                    ["inconsistent_edge_count"] = inconsistentEdgeCount,
                    ["inconsistent_edge_face_ids_truncated"] = inconsistentFaces.Count > maxFailures,
                    ["inverted_component_face_ids"] = CappedIntArray(invertedFaces, maxFailures),
                    ["inverted_component_count"] = invertedComps.Count,
                    ["inverted_component_face_ids_truncated"] = invertedFaces.Count > maxFailures,
                    ["self_intersection_pairs"] = pairArr,
                    ["self_intersection_pair_count"] = selfIntPairs.Count,
                    ["self_intersection_pairs_truncated"] = selfIntPairs.Count > maxFailures,
                    ["high_deviation_face_ids"] = CappedIntArray(highDevFaces, maxFailures),
                    ["high_deviation_face_count"] = highDevFaces.Count,
                    ["high_deviation_face_ids_truncated"] = highDevFaces.Count > maxFailures,
                },
            };
        }

        static bool ExceedsThreshold(double[] values, int vid, double threshold)
        {
            if (vid < 0 || vid >= values.Length)
                return false;
            double v = values[vid];
            return !double.IsFinite(v) || Math.Abs(v) > threshold;
        }

        static JsonArray CappedIntArray(IEnumerable<int> ids, int cap)
        {
            var a = new JsonArray();
            if (cap <= 0)
                return a;
            int n = 0;
            foreach (int id in ids) {
                a.Add(id);
                if (++n >= cap)
                    break;
            }
            return a;
        }

        static MeshRobustRepair.Defects FirstDefectBit(MeshRobustRepair.Defects d)
        {
            if ((d & MeshRobustRepair.Defects.Empty) != 0) return MeshRobustRepair.Defects.Empty;
            if ((d & MeshRobustRepair.Defects.NotClosed) != 0) return MeshRobustRepair.Defects.NotClosed;
            if ((d & MeshRobustRepair.Defects.Bowties) != 0) return MeshRobustRepair.Defects.Bowties;
            if ((d & MeshRobustRepair.Defects.DegenerateTriangles) != 0) return MeshRobustRepair.Defects.DegenerateTriangles;
            if ((d & MeshRobustRepair.Defects.InconsistentOrientation) != 0) return MeshRobustRepair.Defects.InconsistentOrientation;
            if ((d & MeshRobustRepair.Defects.InsideOutComponents) != 0) return MeshRobustRepair.Defects.InsideOutComponents;
            if ((d & MeshRobustRepair.Defects.SelfIntersections) != 0) return MeshRobustRepair.Defects.SelfIntersections;
            return MeshRobustRepair.Defects.None;
        }

        static void CheckReportWritable(string path)
        {
            if (string.IsNullOrWhiteSpace(path))
                throw new CommandException(ResultCodes.InvalidArguments, "'report' must be a non-empty path");
            if (Directory.Exists(path))
                throw new CommandException(ResultCodes.WriteError, $"cannot write report '{path}': path is a directory");
            string dir;
            try {
                dir = Path.GetDirectoryName(Path.GetFullPath(path));
            } catch (Exception e) {
                throw new CommandException(ResultCodes.WriteError, $"cannot write report '{path}': {e.Message}");
            }
            if (string.IsNullOrEmpty(dir) || !Directory.Exists(dir))
                throw new CommandException(ResultCodes.WriteError, $"cannot write report '{path}': directory does not exist");
        }

        static void WriteQaReportFile(string path, JsonObject report)
        {
            try {
                File.WriteAllText(path, report.ToJsonString(Cli.Indented) + Environment.NewLine);
            } catch (Exception e) {
                throw new CommandException(ResultCodes.WriteError, $"cannot write report '{path}': {e.Message}");
            }
        }
    }
}
