using System.Diagnostics;
using g3;

namespace PrintSplit.Core;

/// <summary>
/// End-to-end PrintSplit pipeline (Steps 1-6):
/// load &amp; repair -> choose flat cuts &amp; SolidPlaneCut -> add pins &amp; holes -> MeshSweepCollision assembly check -> lay flat, pack, export &amp; report.
/// </summary>
public sealed class PrintSplitPipeline
{
    public SplitOptions Options { get; set; } = new();

    public SplitResult RunFile(string inputPath, string? outputDirectory = null)
    {
        var swTotal = Stopwatch.StartNew();
        string? validationError = Options.Validate();
        if (validationError != null)
            return new SplitResult { Status = SplitStatus.InvalidOptions, Message = validationError, TotalMs = swTotal.Elapsed.TotalMilliseconds };

        // This run writes plate files and removes earlier ones; the input must not be among them.
        if (!string.IsNullOrWhiteSpace(outputDirectory) && PlatePacker.IsAmongPlates(inputPath, outputDirectory))
        {
            return new SplitResult
            {
                Status = SplitStatus.InvalidOptions,
                Message = "The input is a plate file of the output folder, or a copy of one, and could be overwritten. Choose another --out.",
                TotalMs = swTotal.Elapsed.TotalMilliseconds
            };
        }

        LoadAndRepairResult loaded = ModelLoader.LoadAndRepairFile(inputPath, Options);
        return FinishFromLoaded(loaded, outputDirectory, Path.GetFileName(inputPath), swTotal);
    }

    public SplitResult RunMesh(DMesh3 inputMesh, string? outputDirectory = null, string? label = null)
    {
        var swTotal = Stopwatch.StartNew();
        string? validationError = Options.Validate();
        if (validationError != null)
            return new SplitResult { Status = SplitStatus.InvalidOptions, Message = validationError, TotalMs = swTotal.Elapsed.TotalMilliseconds };

        LoadAndRepairResult loaded = ModelLoader.PrepareAndRepairMesh(inputMesh, Options);
        return FinishFromLoaded(loaded, outputDirectory, label ?? "procedural", swTotal);
    }

    private SplitResult FinishFromLoaded(LoadAndRepairResult loaded, string? outputDirectory, string label, Stopwatch swTotal)
    {
        var stageMs = new Dictionary<string, double>
        {
            ["load"] = loaded.LoadMs,
            ["repair"] = loaded.RepairMs
        };
        var allWarnings = new List<string>(loaded.Warnings);

        // A failed run keeps the plates of an earlier one; say that they are not of this run.
        void SayEarlierPlates()
        {
            if (!string.IsNullOrWhiteSpace(outputDirectory) && PlatePacker.HasPlates(outputDirectory))
                allWarnings.Add("The plate files in the output folder are from an earlier run, not from this one.");
        }

        if (!loaded.Ok || loaded.RepairedMesh == null)
        {
            SayEarlierPlates();
            swTotal.Stop();
            var failRes = new SplitResult
            {
                Status = loaded.Status,
                Message = loaded.Message,
                FailingLibraryCall = loaded.FailingLibraryCall,
                InputMesh = loaded.InputMesh,
                AppliedScale = loaded.AppliedScale,
                InputSizeMm = loaded.InputSizeMm,
                SizeWasAssumed = loaded.SizeWasAssumed,
                Warnings = allWarnings,
                StageMs = stageMs,
                TotalMs = swTotal.Elapsed.TotalMilliseconds
            };
            if (!string.IsNullOrWhiteSpace(outputDirectory))
                PlatePacker.WriteReports(failRes, Options, outputDirectory, label);
            return failRes;
        }

        // Steps 2 & 3: Plan cuts and cut with SolidPlaneCut.
        var swPrepare = Stopwatch.StartNew();
        PreparedSolid prepared = CutPreparation.Prepare(loaded.RepairedMesh, Options);
        stageMs["prepare"] = swPrepare.Elapsed.TotalMilliseconds;
        allWarnings.AddRange(prepared.Warnings);
        CutPlanResult cutPlan = CutPlanner.PlanAndCut(prepared.Mesh, Options);
        stageMs["cut"] = cutPlan.ElapsedMs;
        allWarnings.AddRange(cutPlan.Warnings);
        if (!cutPlan.Ok || cutPlan.Root == null)
        {
            SayEarlierPlates();
            swTotal.Stop();
            var failRes = new SplitResult
            {
                Status = SplitStatus.CutFailed,
                Message = cutPlan.Message,
                FailingLibraryCall = cutPlan.FailingLibraryCall,
                InputMesh = loaded.InputMesh,
                RepairedMesh = loaded.RepairedMesh,
                Frame = prepared.Frame,
                LeftOutSpecks = prepared.LeftOutSpecks,
                AppliedScale = loaded.AppliedScale,
                InputSizeMm = loaded.InputSizeMm,
                SizeWasAssumed = loaded.SizeWasAssumed,
                RepairedWallSummary = loaded.WallSummary,
                Warnings = allWarnings,
                Cuts = cutPlan.Cuts,
                StageMs = stageMs,
                TotalMs = swTotal.Elapsed.TotalMilliseconds
            };
            if (!string.IsNullOrWhiteSpace(outputDirectory))
                PlatePacker.WriteReports(failRes, Options, outputDirectory, label);
            return failRes;
        }

        // Step 4: Add pins and holes.
        PinPlacementResult pinned = PinPlacer.AddPinsAndHoles(cutPlan.LeafPieces, cutPlan.Cuts, Options);
        stageMs["pins"] = pinned.ElapsedMs;
        allWarnings.AddRange(pinned.Warnings);
        if (!pinned.Ok)
        {
            SayEarlierPlates();
            swTotal.Stop();
            var failRes = new SplitResult
            {
                Status = SplitStatus.PinFailed,
                Message = pinned.Message,
                FailingLibraryCall = pinned.FailingLibraryCall,
                InputMesh = loaded.InputMesh,
                RepairedMesh = loaded.RepairedMesh,
                Frame = prepared.Frame,
                LeftOutSpecks = prepared.LeftOutSpecks,
                AppliedScale = loaded.AppliedScale,
                InputSizeMm = loaded.InputSizeMm,
                SizeWasAssumed = loaded.SizeWasAssumed,
                RepairedWallSummary = loaded.WallSummary,
                Warnings = allWarnings,
                Cuts = cutPlan.Cuts,
                Pins = pinned.Pins,
                StageMs = stageMs,
                TotalMs = swTotal.Elapsed.TotalMilliseconds
            };
            if (!string.IsNullOrWhiteSpace(outputDirectory))
                PlatePacker.WriteReports(failRes, Options, outputDirectory, label);
            return failRes;
        }

        // Step 5: Verify assembly along pin directions with MeshSweepCollision.
        AssemblyCheckResult assembly = AssemblyChecker.CheckAssembly(pinned.FinalPieces, cutPlan.Root, pinned.Pins, Options);
        stageMs["assembly_sweep"] = assembly.ElapsedMs;
        if (!assembly.Ok)
        {
            SayEarlierPlates();
            swTotal.Stop();
            var failRes = new SplitResult
            {
                Status = SplitStatus.AssemblyCollision,
                Message = assembly.Message,
                FailingLibraryCall = assembly.FailingLibraryCall,
                InputMesh = loaded.InputMesh,
                RepairedMesh = loaded.RepairedMesh,
                Frame = prepared.Frame,
                LeftOutSpecks = prepared.LeftOutSpecks,
                AppliedScale = loaded.AppliedScale,
                InputSizeMm = loaded.InputSizeMm,
                SizeWasAssumed = loaded.SizeWasAssumed,
                RepairedWallSummary = loaded.WallSummary,
                Warnings = allWarnings,
                Cuts = cutPlan.Cuts,
                Pins = pinned.Pins,
                Sweeps = assembly.Sweeps,
                StageMs = stageMs,
                TotalMs = swTotal.Elapsed.TotalMilliseconds
            };
            if (!string.IsNullOrWhiteSpace(outputDirectory))
                PlatePacker.WriteReports(failRes, Options, outputDirectory, label);
            return failRes;
        }

        // Step 6: Lay flat, pack onto build plates, export STL/3MF, write report.
        PackAndExportResult packed = PlatePacker.PackAndExport(
            cutPlan.LeafPieces,
            pinned.FinalPieces,
            cutPlan.LeafCutNormals,
            pinned.Pins,
            Options,
            outputDirectory);
        stageMs["pack_export"] = packed.ElapsedMs;
        allWarnings.AddRange(packed.Warnings);
        // An export failure comes after the earlier plates are gone; a packing failure before.
        if (!packed.Ok && packed.FailingLibraryCall?.StartsWith("StandardMeshWriter") != true)
            SayEarlierPlates();

        swTotal.Stop();
        var result = new SplitResult
        {
            Status = packed.Ok ? SplitStatus.Success : (packed.FailingLibraryCall?.StartsWith("StandardMeshWriter") == true ? SplitStatus.ExportFailed : SplitStatus.PackFailed),
            Message = packed.Ok ? $"Split into {packed.Pieces.Count} piece(s) with {pinned.Pins.Count} pin(s) on {packed.Plates.Count} plate(s)." : packed.Message,
            FailingLibraryCall = packed.FailingLibraryCall,
            InputMesh = loaded.InputMesh,
            RepairedMesh = loaded.RepairedMesh,
                Frame = prepared.Frame,
                LeftOutSpecks = prepared.LeftOutSpecks,
            AppliedScale = loaded.AppliedScale,
            InputSizeMm = loaded.InputSizeMm,
            SizeWasAssumed = loaded.SizeWasAssumed,
            RepairedWallSummary = loaded.WallSummary,
            Warnings = allWarnings,
            Cuts = cutPlan.Cuts,
            Pins = pinned.Pins,
            Sweeps = assembly.Sweeps,
            Pieces = packed.Pieces,
            Plates = packed.Plates,
            StageMs = stageMs,
            TotalMs = swTotal.Elapsed.TotalMilliseconds
        };

        if (!string.IsNullOrWhiteSpace(outputDirectory))
            PlatePacker.WriteReports(result, Options, outputDirectory, label);

        return result;
    }
}
