using System.Diagnostics;
using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;

namespace RepairDesktop.Core;

/// <summary>
/// Stateless orchestrator wrapping existing PrintPrep.Core and MeshRobustRepair calls.
/// Never mutates the caller's input mesh and never reports a refused or marked result as Clean.
/// </summary>
public static class RepairSession
{
    public const double VolumeIoUWarnThreshold = 0.99;
    public const double VolumeDeltaWarnShare = 0.01;
    public const double FilledSpaceWarnShare = 0.001;
    public const double AddedSurfaceWarnShare = 0.05;
    public const double PrintableCheckBudgetSeconds = 30.0;

    public static LoadResult LoadFile(string path) => RepairPipeline.LoadMesh(path);

    public static async Task<RepairOutcome> RunAsync(
        string filePath,
        RepairOptions options,
        IProgress<ProgressUpdate>? progress = null,
        CancellationToken cancellationToken = default)
    {
        try
        {
            return await Task.Run(() => RunFile(filePath, options, progress, cancellationToken), cancellationToken)
                .ConfigureAwait(false);
        }
        catch (OperationCanceledException)
        {
            return MakeCancelled(Path.GetFileName(filePath), options.Mode, null, null, 0);
        }
    }

    public static async Task<RepairOutcome> RunAsync(
        DMesh3 input,
        RepairOptions options,
        IProgress<ProgressUpdate>? progress = null,
        CancellationToken cancellationToken = default,
        string sourceName = "mesh")
    {
        try
        {
            return await Task.Run(() => Run(input, options, progress, cancellationToken, sourceName), cancellationToken)
                .ConfigureAwait(false);
        }
        catch (OperationCanceledException)
        {
            return MakeCancelled(sourceName, options.Mode, input, null, 0);
        }
    }

    public static RepairOutcome RunFile(
        string filePath,
        RepairOptions options,
        IProgress<ProgressUpdate>? progress = null,
        CancellationToken cancellationToken = default)
    {
        var sw = Stopwatch.StartNew();
        string name = Path.GetFileName(filePath);
        progress?.Report(new ProgressUpdate("Loading file...", sw.Elapsed.TotalSeconds, name));

        LoadResult load = RepairPipeline.LoadMesh(filePath);
        if (!load.Ok || load.Mesh == null)
        {
            sw.Stop();
            return MakeFailure(
                name, options.Mode, VerdictKind.Error,
                $"Could not load file: {load.Error}",
                null, null, load.Error, sw.Elapsed.TotalSeconds);
        }

        return Run(load.Mesh, options, progress, cancellationToken, name);
    }

    public static RepairOutcome Run(
        DMesh3 input,
        RepairOptions options,
        IProgress<ProgressUpdate>? progress = null,
        CancellationToken cancellationToken = default,
        string sourceName = "mesh")
    {
        ArgumentNullException.ThrowIfNull(input);
        ArgumentNullException.ThrowIfNull(options);

        var sw = Stopwatch.StartNew();
        bool cancelFlagHit = false;
        Func<bool> cancelF = () =>
        {
            if (cancellationToken.IsCancellationRequested)
            {
                cancelFlagHit = true;
                return true;
            }
            return false;
        };

        DefectReport? before = null;
        try
        {
            // 1. Inspect input
            progress?.Report(new ProgressUpdate("Inspecting input defects...", sw.Elapsed.TotalSeconds));
            before = MeshInspector.Inspect(input, options.CheckSelfIntersections, cancellationToken);

            if (cancellationToken.IsCancellationRequested)
                return MakeCancelled(sourceName, options.Mode, input, before, sw.Elapsed.TotalSeconds);

            // 2. Repair using existing library calls on a copy so input stays untouched for comparison
            progress?.Report(new ProgressUpdate(
                options.Mode == RepairMode.PrintPrep
                    ? "Running PrintPrep repair (MeshRobustRepair + FilledHollows)..."
                    : "Running MeshRobustRepair...",
                sw.Elapsed.TotalSeconds));

            var copy = new DMesh3(input);
            var repair = new MeshRobustRepair(copy)
            {
                CheckSelfIntersections = options.CheckSelfIntersections,
                RefuseFilledHollows = options.Mode != RepairMode.PrintPrep,
                MarkLostSurface = true,
                MeasureAddedSurface = true,
                MeasureFilledSpace = true,
                MeasureResultVolumeIoU = true,
                MeasureLostArea = options.MeasureLostArea,
                CancelF = cancelF
            };

            bool applied = repair.Apply();
            string resultReason = repair.ResultReason ?? "";
            IReadOnlyList<FilledHollows.Space> filledSpaces = [];

            if (cancelFlagHit || cancellationToken.IsCancellationRequested)
                return MakeCancelled(sourceName, options.Mode, input, before, sw.Elapsed.TotalSeconds);

            if (options.Mode == RepairMode.PrintPrep && applied)
            {
                progress?.Report(new ProgressUpdate("Checking filled hollows (PrintPrep)...", sw.Elapsed.TotalSeconds));
                if (!FilledHollows.MayStay(input, repair, out List<FilledHollows.Space> spaces))
                {
                    applied = false;
                    resultReason = MeshRobustRepair.HollowFilled;
                }
                filledSpaces = spaces;
            }

            DMesh3? result = repair.Mesh;
            bool hasResult = result != null && result.TriangleCount > 0;

            string notCleanReason = hasResult
                ? MeshRobustRepair.NotCleanReason(result!, checkSelfIntersections: options.CheckSelfIntersections)
                : "empty";

            // 3. Inspect output
            DefectReport? after = null;
            bool oracleClean = false;
            string oracleReason = "empty";
            if (hasResult)
            {
                progress?.Report(new ProgressUpdate("Inspecting repaired mesh...", sw.Elapsed.TotalSeconds));
                after = MeshInspector.Inspect(result!, options.CheckSelfIntersections, cancellationToken);
                CleanlinessCheckResult oracle = MeshCleanlinessOracle.Check(result!, options.CheckSelfIntersections);
                oracleClean = oracle.Clean;
                oracleReason = oracle.Reason;
            }

            // 4. Volume IoU / missing / extra comparison (works even on refused results that left a mesh)
            double volIoU = double.NaN;
            double volMissing = double.NaN;
            double volExtra = double.NaN;
            if (hasResult && options.MeasureVolumeIoU && input.TriangleCount > 0)
            {
                progress?.Report(new ProgressUpdate("Measuring lost & added volume...", sw.Elapsed.TotalSeconds));
                cancellationToken.ThrowIfCancellationRequested();
                volIoU = MeshRepairMetrics.VolumeIoU(
                    input, result!, out volMissing, out volExtra,
                    samples: Math.Max(1000, options.VolumeSamples), seed: 1);
            }

            // 5. PrintPrep printability check (only in PrintPrep mode when we have a clean mesh)
            PrintableCheck.Result? printable = null;
            if (options.Mode == RepairMode.PrintPrep && hasResult && applied && oracleClean)
            {
                progress?.Report(new ProgressUpdate("Running PrintPrep PrintableCheck...", sw.Elapsed.TotalSeconds));
                cancellationToken.ThrowIfCancellationRequested();
                printable = PrintableCheck.Judge(input, result!, PrintableCheckBudgetSeconds, mmPerUnit: 0);
            }

            var volume = new VolumeReport(
                repair.ResultVolumeIoU,
                volIoU,
                volMissing,
                volExtra,
                repair.LostSurfaceShare,
                repair.LostOpenSurfaceShare,
                repair.AddedSurfaceShare,
                repair.FilledSpaceShare,
                repair.LostAreaShare,
                repair.LostAreaMaxDistance,
                repair.LostTriangleIds ?? []);

            var refusal = new RefusalReport(
                resultReason,
                notCleanReason,
                repair.FallbackReason ?? "",
                repair.SolidifyReason ?? "",
                repair.WrapReason ?? "",
                repair.ExactResolveReason ?? "",
                "",
                repair.LostParts ?? [],
                repair.LostPartsSearched);

            var phases = repair.PhaseMilliseconds != null
                ? new Dictionary<string, long>(repair.PhaseMilliseconds)
                : new Dictionary<string, long>();

            (VerdictKind verdict, string headline, List<string> marks) = EvaluateVerdict(
                options, applied, hasResult, oracleClean, oracleReason,
                after, repair.ResultLosses, repair.HollowSpacesFilled, repair.ThinHollowSpacesFilled,
                filledSpaces, volume, refusal, printable);

            sw.Stop();
            progress?.Report(new ProgressUpdate($"Done: {verdict}", sw.Elapsed.TotalSeconds, headline));

            return new RepairOutcome(
                sourceName,
                options.Mode,
                verdict,
                headline,
                marks,
                applied,
                false,
                repair.ResultPath,
                repair.ResultLosses,
                repair.ComponentsFlippedByNesting,
                repair.HollowSpacesFilled,
                repair.ThinHollowSpacesFilled,
                filledSpaces,
                printable,
                oracleClean,
                oracleReason,
                input,
                result,
                before,
                after,
                volume,
                refusal,
                phases,
                sw.Elapsed.TotalSeconds);
        }
        catch (OperationCanceledException)
        {
            sw.Stop();
            return MakeCancelled(sourceName, options.Mode, input, before, sw.Elapsed.TotalSeconds);
        }
        catch (Exception ex)
        {
            sw.Stop();
            return MakeFailure(
                sourceName, options.Mode, VerdictKind.Error,
                $"Repair failed with exception: {ex.GetType().Name}: {ex.Message}",
                input, before, $"{ex.GetType().Name}: {ex.Message}", sw.Elapsed.TotalSeconds);
        }
    }

    /// <summary>
    /// Strict verdict rule: never returns Clean if refused, unclean, missing checks,
    /// carrying ResultLosses flags, filled hollows/spaces, notable lost/added volume,
    /// or PrintPrep refusal.
    /// </summary>
    public static (VerdictKind Verdict, string Headline, List<string> Marks) EvaluateVerdict(
        RepairOptions options,
        bool applied,
        bool hasResult,
        bool oracleClean,
        string oracleReason,
        DefectReport? after,
        MeshRobustRepair.Losses resultLosses,
        int hollowSpacesFilled,
        int thinHollowSpacesFilled,
        IReadOnlyList<FilledHollows.Space> filledSpaces,
        VolumeReport volume,
        RefusalReport refusal,
        PrintableCheck.Result? printable)
    {
        var marks = new List<string>();

        // Hard refusal conditions
        if (!applied)
        {
            string why = FirstNonEmpty(refusal.ResultReason, refusal.NotCleanReason, refusal.SolidifyReason, refusal.WrapReason, "repair refused");
            marks.Add($"Refused by library: {why}");
            if (!string.IsNullOrEmpty(refusal.NotCleanReason) && refusal.NotCleanReason != why)
                marks.Add($"Output not clean: {refusal.NotCleanReason}");
            if (resultLosses != MeshRobustRepair.Losses.None)
                marks.Add($"Losses: {resultLosses}");
            return (VerdictKind.Refused, $"REFUSED: {why}", marks);
        }

        if (!hasResult || after == null)
        {
            marks.Add("Repair returned no triangles.");
            return (VerdictKind.Refused, "REFUSED: empty result", marks);
        }

        if (!string.IsNullOrEmpty(refusal.ResultReason))
        {
            marks.Add($"ResultReason: {refusal.ResultReason}");
            return (VerdictKind.Refused, $"REFUSED: {refusal.ResultReason}", marks);
        }

        if (!string.IsNullOrEmpty(refusal.NotCleanReason))
        {
            marks.Add($"NotCleanReason: {refusal.NotCleanReason}");
            return (VerdictKind.Refused, $"REFUSED (not clean): {refusal.NotCleanReason}", marks);
        }

        if (after.Defects != MeshRobustRepair.Defects.None)
        {
            marks.Add($"Defects remain: {after.DefectSummary}");
            return (VerdictKind.Refused, $"REFUSED (defects remain): {after.DefectSummary}", marks);
        }

        if (!oracleClean)
        {
            marks.Add($"Cleanliness oracle failed: {oracleReason}");
            return (VerdictKind.Refused, $"REFUSED (oracle): {oracleReason}", marks);
        }

        // Marked / warning conditions (geometry is closed & manifold, but NOT blindly "good")
        if (!options.CheckSelfIntersections)
            marks.Add("Self-intersection check was disabled (result not fully verified).");

        if (!options.MeasureVolumeIoU)
            marks.Add("Volume IoU check was disabled (lost/added volume not verified).");

        if (resultLosses != MeshRobustRepair.Losses.None)
            marks.Add($"ResultLosses: {resultLosses}");

        if (!double.IsFinite(volume.LostSurfaceShare))
            marks.Add("LostSurfaceShare was not measured.");
        else if (volume.LostSurfaceShare > MeshRobustRepair.LostSurfaceMarkShare && resultLosses == MeshRobustRepair.Losses.None)
            marks.Add($"Lost surface share: {volume.LostSurfaceShare:P2}");

        if (hollowSpacesFilled > 0)
            marks.Add($"Hollow spaces filled: {hollowSpacesFilled} (thin/rounding-level: {thinHollowSpacesFilled})");

        if (filledSpaces.Count > 0)
            marks.Add($"PrintPrep filled hollows recorded: {filledSpaces.Count}");

        if (double.IsFinite(volume.FilledSpaceShare) && volume.FilledSpaceShare > FilledSpaceWarnShare)
            marks.Add($"Filled open space share: {volume.FilledSpaceShare:P2}");

        if (double.IsFinite(volume.AddedSurfaceShare) && volume.AddedSurfaceShare > AddedSurfaceWarnShare)
            marks.Add($"Added surface share: {volume.AddedSurfaceShare:P2}");

        if (double.IsFinite(volume.ResultVolumeIoU) && volume.ResultVolumeIoU < VolumeIoUWarnThreshold)
            marks.Add($"Repair ResultVolumeIoU below {VolumeIoUWarnThreshold:F2}: {volume.ResultVolumeIoU:F4}");

        if (options.MeasureVolumeIoU && !double.IsFinite(volume.VolumeIoU) && !double.IsFinite(volume.ResultVolumeIoU))
            marks.Add("Volume IoU could not be measured (input may enclose no solid).");

        if (double.IsFinite(volume.VolumeIoU) && volume.VolumeIoU < VolumeIoUWarnThreshold)
            marks.Add($"Volume IoU below {VolumeIoUWarnThreshold:F2}: {volume.VolumeIoU:F4}");

        if (double.IsFinite(volume.MissingVolumeShare) && volume.MissingVolumeShare > VolumeDeltaWarnShare)
            marks.Add($"Lost volume share: {volume.MissingVolumeShare:P2}");

        if (double.IsFinite(volume.ExtraVolumeShare) && volume.ExtraVolumeShare > VolumeDeltaWarnShare)
            marks.Add($"Added volume share: {volume.ExtraVolumeShare:P2}");

        if (after.InsideOutParityDiffersFromNonZero)
            marks.Add($"Parity check ({after.InsideOutComponentCount}) differs from nonzero-winding rule (nested outward shell).");

        if (printable != null && !printable.Printable)
            marks.Add($"PrintPrep PrintableCheck failed: {printable.Reason}");

        if (marks.Count > 0)
        {
            return (VerdictKind.Marked, $"MARKED ({marks.Count}): {marks[0]}", marks);
        }

        return (VerdictKind.Clean, "CLEAN: closed, manifold, no crossings, no losses or warnings reported", marks);
    }

    private static RepairOutcome MakeCancelled(
        string sourceName, RepairMode mode, DMesh3? input, DefectReport? before, double elapsed)
    {
        return new RepairOutcome(
            sourceName, mode, VerdictKind.Cancelled,
            "CANCELLED by user", ["Cancelled before completion."],
            false, true, MeshRobustRepair.ResultPaths.None, MeshRobustRepair.Losses.None,
            0, 0, 0, [], null, false, "cancelled",
            input, null, before, null,
            EmptyVolume(),
            new RefusalReport("cancelled", "", "", "", "", "", "", [], false),
            new Dictionary<string, long>(),
            elapsed);
    }

    private static RepairOutcome MakeFailure(
        string sourceName, RepairMode mode, VerdictKind verdict, string headline,
        DMesh3? input, DefectReport? before, string errorMessage, double elapsed)
    {
        return new RepairOutcome(
            sourceName, mode, verdict,
            headline, [headline],
            false, false, MeshRobustRepair.ResultPaths.None, MeshRobustRepair.Losses.None,
            0, 0, 0, [], null, false, errorMessage,
            input, null, before, null,
            EmptyVolume(),
            new RefusalReport("", "", "", "", "", "", errorMessage, [], false),
            new Dictionary<string, long>(),
            elapsed);
    }

    private static VolumeReport EmptyVolume() =>
        new(double.NaN, double.NaN, double.NaN, double.NaN,
            double.NaN, double.NaN, double.NaN, double.NaN,
            double.NaN, double.NaN, []);

    private static string FirstNonEmpty(params string[] values)
    {
        foreach (string v in values)
            if (!string.IsNullOrWhiteSpace(v))
                return v;
        return "";
    }
}
