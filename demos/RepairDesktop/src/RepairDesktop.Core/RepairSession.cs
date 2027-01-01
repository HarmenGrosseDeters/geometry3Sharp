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
            return MakeCancelled(Path.GetFileName(filePath), Path.GetFullPath(filePath), options.Mode, null, null, 0);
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
            return MakeCancelled(sourceName, sourcePath: null, options.Mode, input, null, 0);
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
        string fullPath = Path.GetFullPath(filePath);
        progress?.Report(new ProgressUpdate("Loading file...", sw.Elapsed.TotalSeconds, name));

        LoadResult load = RepairPipeline.LoadMesh(filePath);
        if (!load.Ok || load.Mesh == null)
        {
            sw.Stop();
            return MakeFailure(
                name, options.Mode, VerdictKind.Error,
                $"Could not load file: {load.Error}",
                null, null, load.Error, sw.Elapsed.TotalSeconds) with { SourcePath = fullPath };
        }

        return RunCore(load.Mesh, options, progress, cancellationToken, name, fullPath, sw, precomputedBefore: null, onCancelPolled: null);
    }

    public static RepairOutcome Run(
        DMesh3 input,
        RepairOptions options,
        IProgress<ProgressUpdate>? progress = null,
        CancellationToken cancellationToken = default,
        string sourceName = "mesh",
        DefectReport? precomputedBefore = null,
        string? sourcePath = null)
    {
        return RunCore(input, options, progress, cancellationToken, sourceName, sourcePath, Stopwatch.StartNew(), precomputedBefore, onCancelPolled: null);
    }

    internal static RepairOutcome RunWithCancelProbe(
        DMesh3 input,
        RepairOptions options,
        CancellationToken cancellationToken,
        Action<bool> onCancelPolled,
        string sourceName = "mesh")
    {
        return RunCore(input, options, progress: null, cancellationToken, sourceName, sourcePath: null, Stopwatch.StartNew(), precomputedBefore: null, onCancelPolled);
    }

    private static RepairOutcome RunCore(
        DMesh3 input,
        RepairOptions options,
        IProgress<ProgressUpdate>? progress,
        CancellationToken cancellationToken,
        string sourceName,
        string? sourcePath,
        Stopwatch sw,
        DefectReport? precomputedBefore,
        Action<bool>? onCancelPolled)
    {
        ArgumentNullException.ThrowIfNull(input);
        ArgumentNullException.ThrowIfNull(options);

        bool cancelFlagHit = false;
        Func<bool> cancelF = () =>
        {
            bool cancel = cancellationToken.IsCancellationRequested;
            onCancelPolled?.Invoke(cancel);
            if (cancel)
            {
                cancelFlagHit = true;
                return true;
            }
            return false;
        };

        DefectReport? before = precomputedBefore;
        try
        {
            // 1. Inspect input (reuse precomputed report from UI load when available and matching options)
            if (before == null || before.SelfIntersectionsChecked != options.CheckSelfIntersections)
            {
                progress?.Report(new ProgressUpdate("Inspecting input defects...", sw.Elapsed.TotalSeconds));
                before = MeshInspector.Inspect(input, options.CheckSelfIntersections, cancellationToken);
            }

            if (cancellationToken.IsCancellationRequested)
                return MakeCancelled(sourceName, sourcePath, options.Mode, input, before, sw.Elapsed.TotalSeconds);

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
                MeasureResultVolumeIoU = options.MeasureVolumeIoU,
                ResultVolumeSamples = options.MeasureVolumeIoU ? Math.Max(1000, options.VolumeSamples) : 0,
                MeasureLostArea = options.MeasureLostArea,
                CancelF = cancelF
            };

            bool applied = repair.Apply();
            string resultReason = repair.ResultReason ?? "";
            IReadOnlyList<FilledHollows.Space> filledSpaces = [];

            if (cancelFlagHit || cancellationToken.IsCancellationRequested)
                return MakeCancelled(sourceName, sourcePath, options.Mode, input, before, sw.Elapsed.TotalSeconds);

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

            // 3. Inspect output once (exact self-intersection search runs once inside MeshInspector.Inspect).
            DefectReport? after = null;
            bool oracleClean = false;
            string oracleReason = "empty";
            string notCleanReason = "empty";
            if (hasResult)
            {
                progress?.Report(new ProgressUpdate("Inspecting repaired mesh...", sw.Elapsed.TotalSeconds));
                after = MeshInspector.Inspect(result!, options.CheckSelfIntersections, cancellationToken);
                // Re-use MeshInspector's exact self-intersection result instead of running HasSelfIntersections 3-4 times.
                notCleanReason = after.DefectSummary;
                CleanlinessCheckResult oracle = MeshCleanlinessOracle.Check(result!, checkSelfIntersections: false);
                if (oracle.Clean && options.CheckSelfIntersections && (after.Defects & MeshRobustRepair.Defects.SelfIntersections) != 0)
                    oracle = new CleanlinessCheckResult(false, "self-intersections");
                oracleClean = oracle.Clean;
                oracleReason = oracle.Reason;
            }

            // 4. Volume IoU / missing / extra comparison (works even on refused results that left a mesh)
            double volIoU = double.NaN;
            double volMissing = double.NaN;
            double volExtra = double.NaN;
            if (hasResult && options.MeasureVolumeIoU && applied && double.IsFinite(repair.MeasuredVolumeIoU))
            {
                // (the repair has measured it with the search trees it had built: seconds saved on models of millions of triangles)
                volIoU = repair.MeasuredVolumeIoU;
                volMissing = repair.ResultVolumeMissing;
                volExtra = repair.ResultVolumeExtra;
            }
            else if (hasResult && options.MeasureVolumeIoU && input.TriangleCount > 0)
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

            int lostOpenPieces = LeftoverPieces.CountLostOpenPieces(input, volume.LostTriangleIds);
            int flatTriangles = hasResult ? LeftoverPieces.CountFlatTriangles(result!) : 0;

            (VerdictKind verdict, string headline, List<string> marks) = EvaluateVerdict(
                options, applied, hasResult, oracleClean, oracleReason,
                after, repair.ResultLosses, repair.HollowSpacesFilled, repair.ThinHollowSpacesFilled,
                filledSpaces, volume, refusal, printable,
                repair.UnclearShellsFilled, repair.ComponentsFlippedByNesting, repair.ResultPath, repair.LooseTrianglesLeftOut, repair.ThinComponentsRemoved,
                lostOpenPieces, flatTriangles, repair.InputWrapWarning);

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
                sw.Elapsed.TotalSeconds)
            {
                UnclearShellsFilled = repair.UnclearShellsFilled,
                LooseTrianglesLeftOut = repair.LooseTrianglesLeftOut,
                ThinPiecesLeftOut = repair.ThinComponentsRemoved,
                OpenPiecesMissing = lostOpenPieces,
                FlatTrianglesInResult = flatTriangles,
                SourcePath = sourcePath
            };
        }
        catch (OperationCanceledException)
        {
            sw.Stop();
            return MakeCancelled(sourceName, sourcePath, options.Mode, input, before, sw.Elapsed.TotalSeconds);
        }
        catch (Exception ex)
        {
            sw.Stop();
            Exception root = ex is AggregateException agg && agg.Flatten().InnerExceptions.Count > 0
                ? agg.Flatten().InnerExceptions[0]
                : ex;
            string detail = $"{root.GetType().Name}: {root.Message}";
            return MakeFailure(
                sourceName, options.Mode, VerdictKind.Error,
                $"Repair failed: {detail}",
                input, before, detail, sw.Elapsed.TotalSeconds) with { SourcePath = sourcePath };
        }
    }

    /// <summary>
    /// Strict verdict rule: never returns Clean if refused, unclean, missing checks, rebuilt via
    /// AlphaWrap/Solidify, carrying ResultLosses flags, filled hollows/unclear shells/spaces, loose triangles left out,
    /// flipped components by nesting, any NaN required metric, notable lost/added volume,
    /// or missing/failed PrintPrep check.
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
        PrintableCheck.Result? printable,
        int unclearShellsFilled = 0,
        int componentsFlippedByNesting = 0,
        MeshRobustRepair.ResultPaths resultPath = MeshRobustRepair.ResultPaths.None,
        int looseTrianglesLeftOut = 0,
        int thinPiecesLeftOut = 0,
        int openPiecesMissing = 0,
        int flatTrianglesInResult = 0,
        string inputWrapWarning = "")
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

        // Plain-language headline warnings first for rebuilt / no-solid results
        if (options.MeasureVolumeIoU && !double.IsFinite(volume.VolumeIoU) && !double.IsFinite(volume.ResultVolumeIoU))
            marks.Add("The input encloses no solid (for example, an open sheet); the result may be a thin plate or shell invented by the repair. Compare the two views before saving.");

        if (inputWrapWarning != "")
            marks.Add("No repair of this file works: " + inputWrapWarning + ". Compare the two views before saving.");
        else if (resultPath == MeshRobustRepair.ResultPaths.AlphaWrap)
            marks.Add("The surface was rebuilt around the file (AlphaWrap); compare the two views before saving.");
        else if (resultPath == MeshRobustRepair.ResultPaths.Solidify)
            marks.Add("The surface was rebuilt on a grid (Solidify); compare the two views before saving.");

        // Marked / warning conditions (geometry is closed & manifold, but NOT blindly "good")
        if (!options.CheckSelfIntersections)
            marks.Add("Self-intersection check was disabled (result not fully verified).");

        if (!options.MeasureVolumeIoU)
            marks.Add("Volume IoU check was disabled (lost/added volume not verified).");

        if (resultLosses != MeshRobustRepair.Losses.None)
            marks.Add($"ResultLosses: {resultLosses}");

        if (looseTrianglesLeftOut > 0)
            marks.Add($"Loose triangles of the file left out of the result: {looseTrianglesLeftOut}");

        if (thinPiecesLeftOut > 0)
            marks.Add($"Pieces without thickness (loose sheets) left out of the result: {thinPiecesLeftOut}");

        if (openPiecesMissing > 0)
            marks.Add($"Open pieces of the file missing from the result: {openPiecesMissing}");

        if (flatTrianglesInResult > 0)
            marks.Add($"Places without thickness in the result (cannot be printed): {flatTrianglesInResult} triangles");

        if (unclearShellsFilled > 0)
            marks.Add($"Unclear inner shells filled as solid: {unclearShellsFilled}");

        if (componentsFlippedByNesting > 0)
            marks.Add($"Components flipped by nesting rule: {componentsFlippedByNesting}");

        if (!double.IsFinite(volume.LostSurfaceShare))
            marks.Add("LostSurfaceShare was not measured.");
        else if (volume.LostSurfaceShare > MeshRobustRepair.LostSurfaceMarkShare && resultLosses == MeshRobustRepair.Losses.None)
            marks.Add($"Lost surface share: {volume.LostSurfaceShare:P2}");

        if (hollowSpacesFilled > 0)
            marks.Add($"Hollow spaces filled: {hollowSpacesFilled} (thin/rounding-level: {thinHollowSpacesFilled})");

        if (filledSpaces.Count > 0)
            marks.Add($"PrintPrep filled hollows recorded: {filledSpaces.Count}");

        if (!double.IsFinite(volume.FilledSpaceShare))
            marks.Add("FilledSpaceShare was not measured.");
        else if (volume.FilledSpaceShare > FilledSpaceWarnShare)
            marks.Add($"Filled open space share: {volume.FilledSpaceShare:P2}");

        if (!double.IsFinite(volume.AddedSurfaceShare))
            marks.Add("AddedSurfaceShare was not measured.");
        else if (volume.AddedSurfaceShare > AddedSurfaceWarnShare)
            marks.Add($"Added surface share: {volume.AddedSurfaceShare:P2}");

        if (options.MeasureVolumeIoU)
        {
            if (!double.IsFinite(volume.ResultVolumeIoU))
                marks.Add("Repair ResultVolumeIoU was not measured.");
            else if (volume.ResultVolumeIoU < VolumeIoUWarnThreshold)
                marks.Add($"Repair ResultVolumeIoU below {VolumeIoUWarnThreshold:F2}: {volume.ResultVolumeIoU:F4}");

            if (!double.IsFinite(volume.VolumeIoU))
                marks.Add("Volume IoU was not measured (input may enclose no solid).");
            else if (volume.VolumeIoU < VolumeIoUWarnThreshold)
                marks.Add($"Volume IoU below {VolumeIoUWarnThreshold:F2}: {volume.VolumeIoU:F4}");

            if (!double.IsFinite(volume.MissingVolumeShare))
                marks.Add("Lost volume share was not measured.");
            else if (volume.MissingVolumeShare > VolumeDeltaWarnShare)
                marks.Add($"Lost volume share: {volume.MissingVolumeShare:P2}");

            if (!double.IsFinite(volume.ExtraVolumeShare))
                marks.Add("Added volume share was not measured (e.g., ClosedReference fallback).");
            else if (volume.ExtraVolumeShare > VolumeDeltaWarnShare)
                marks.Add($"Added volume share: {volume.ExtraVolumeShare:P2}");
        }

        if (after.InsideOutParityDiffersFromNonZero)
            marks.Add($"Parity check ({after.InsideOutComponentCount}) differs from nonzero-winding rule (nested outward shell).");

        if (options.Mode == RepairMode.PrintPrep && printable == null)
            marks.Add("PrintPrep PrintableCheck was not run.");
        else if (printable != null && !printable.Printable)
            marks.Add($"PrintPrep PrintableCheck failed: {printable.Reason}");

        if (marks.Count > 0)
        {
            return (VerdictKind.Marked, $"MARKED ({marks.Count}): {marks[0]}", marks);
        }

        return (VerdictKind.Clean, "CLEAN: closed, manifold, no crossings, no losses or warnings reported", marks);
    }

    private static RepairOutcome MakeCancelled(
        string sourceName, string? sourcePath, RepairMode mode, DMesh3? input, DefectReport? before, double elapsed)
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
            elapsed)
        {
            SourcePath = sourcePath
        };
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
