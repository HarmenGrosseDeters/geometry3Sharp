using System.Diagnostics;
using g3;
using g3.Clipper2;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Reporting;
using PrintPrep.Core.Slicing;

namespace PrintPrep.Core.Pipeline;

public static class Stage2Runner
{
    public static Stage2Record RunFile(
        string modelId,
        string stratum,
        string meshPath,
        PreregistrationConfig config,
        int maxToolpathLayers = 24,
        FixturePlacementMode placement = FixturePlacementMode.OnMaterial,
        bool solidOnly = false,
        Action<Stage2Record>? judged = null)
    {
        var rec = new Stage2Record
        {
            ModelId = modelId,
            Stratum = stratum,
            RunId = config.RunId,
            ManifestSha256 = config.Sha256Hex
        };

        var totalSw = Stopwatch.StartNew();
        LoadResult load = RepairPipeline.LoadMesh(meshPath);
        if (!load.Ok || load.Mesh == null)
        {
            rec.Overall = CheckStatus.Fail;
            rec.EarliestFailureStage = "load";
            // a file without triangles does not count; one the reader refuses does
            if (load.Error == RepairPipeline.EmptyMesh) rec.LeftOut = "empty";
            rec.NotPrintableReason = "load";
            rec.FailureSignature = "load:failed";
            rec.ExceptionMessage = load.Error;
            rec.TotalSeconds = totalSw.Elapsed.TotalSeconds;
            return rec;
        }

        return RunAndJudge(rec, load.Mesh, config, maxToolpathLayers, placement, solidOnly, totalSw, judged);
    }

    public static Stage2Record RunMesh(
        string modelId,
        string stratum,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        int maxToolpathLayers = 24,
        FixturePlacementMode placement = FixturePlacementMode.OnMaterial,
        bool solidOnly = false,
        Action<Stage2Record>? judged = null)
    {
        var rec = new Stage2Record
        {
            ModelId = modelId,
            Stratum = stratum,
            RunId = config.RunId,
            ManifestSha256 = config.Sha256Hex
        };
        return RunAndJudge(rec, inputMesh, config, maxToolpathLayers, placement, solidOnly, Stopwatch.StartNew(), judged);
    }

    /// <summary>The chain (with solidOnly just its repair), then the solid's own verdict: a failure after the repair does not decide whether the solid is printable.
    /// judged: gets the row with its verdict before the corrections start, which can take minutes and much memory.</summary>
    private static Stage2Record RunAndJudge(
        Stage2Record rec,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        int maxToolpathLayers,
        FixturePlacementMode placement,
        bool solidOnly,
        Stopwatch totalSw,
        Action<Stage2Record>? judged)
    {
        rec.InputTriangles = inputMesh.TriangleCount;
        rec.LeftOut = PrintableCheck.LeftOut(inputMesh);
        DMesh3? repaired = null;
        try
        {
            RunMeshCore(rec, inputMesh, config, maxToolpathLayers, placement, solidOnly, totalSw, ref repaired);
        }
        catch (Exception e)
        {
            rec.ExceptionMessage = Where(e);
            Finish(rec, CheckStatus.Exception, "chain", $"chain:exception:{e.GetType().Name}", totalSw);
        }
        try { rec.SolidShare = VisibleSurface.SolidShare(inputMesh); }   // (after the repair: not on its clock)
        catch (Exception) { }
        PrintableCheck.Result? r = null;
        if (repaired == null) rec.NotPrintableReason = rec.FailureSignature ?? "repair";
        else
        {
            try
            {
                r = PrintableCheck.Judge(inputMesh, repaired);
                Fill(rec, r);
            }
            catch (Exception e)
            {
                rec.ExceptionMessage = Where(e);
                rec.NotPrintableReason = $"measure:exception:{e.GetType().Name}";
            }
        }
        if (!rec.Printable && rec.LeftOut == "")
        {
            judged?.Invoke(rec);
            Correct(rec, inputMesh, repaired, r);
        }
        return rec;
    }

    /// <summary>
    /// The automatic corrections of a part that is not printable as it is. The verdict is in the row already: whatever happens here (an
    /// exception is a reason like every other) does not touch it.
    /// </summary>
    public static void Correct(Stage2Record rec, DMesh3 input, DMesh3? repaired, PrintableCheck.Result? r)
    {
        AllThatIsWrong(rec, input, repaired, r);
        if (repaired != null && r is { Reason: "too_thin" })
        {
            Guarded(() =>
            {
                SizeCorrection.Result? scaled = SizeCorrection.Try(input, repaired, r);
                rec.PrintableScaled = scaled?.Printable;
                rec.NotPrintableScaledReason = scaled?.Reason;
                rec.NeededSizeMm = scaled is { NeededSizeMm: < double.PositiveInfinity } ? scaled.NeededSizeMm : null;
            }, reason => (rec.PrintableScaled, rec.NotPrintableScaledReason) = (false, reason));
            Guarded(() =>
            {
                ThinWallCorrection.Result? thickened = ThinWallCorrection.Try(input, repaired, r);
                rec.PrintableThickened = thickened == null ? null : thickened.Part != null;
                rec.ThickenedBy = thickened?.By;
                rec.HollowSpacesFilledThickened = thickened?.Filled.Count;
                rec.NotPrintableThickenedReason = thickened?.Reason;
            }, reason => (rec.PrintableThickened, rec.NotPrintableThickenedReason) = (false, reason));
            if (rec.PrintableScaled == false && rec.PrintableThickened == false && r.SizeMm < SizeCorrection.MaxSizeMm)
                Guarded(() =>
                {
                    double scale = SizeCorrection.MaxSizeMm / repaired.GetBounds().MaxDim;
                    DMesh3 input200 = SizeCorrection.Scaled(input, scale), part200 = SizeCorrection.Clean(SizeCorrection.Scaled(repaired, scale));
                    ThinWallCorrection.Result? both = ThinWallCorrection.Try(input200, part200, PrintableCheck.Judge(input200, part200));
                    rec.PrintableScaledThickened = both == null ? null : both.Part != null;
                    rec.NotPrintableScaledThickenedReason = both?.Reason;
                }, reason => (rec.PrintableScaledThickened, rec.NotPrintableScaledThickenedReason) = (false, reason));
        }
        Guarded(() =>
        {
            var sw = Stopwatch.StartNew();
            WrapCorrection.Result wrapped = WrapCorrection.Try(input, r?.ThinWallMm ?? double.NaN);
            FillSkin(rec, wrapped, scaled: false);
            if (wrapped.Part != null) (rec.WrappedVolume, rec.WrappedOpenShell) = Volumes(input, wrapped.Part);
            rec.WrapSeconds = sw.Elapsed.TotalSeconds;
            double extent = input.GetBounds().MaxDim;
            if (TriedLarger(wrapped, extent))
            {
                DMesh3 at100 = SizeCorrection.Scaled(input, WrapCorrection.SmallMm / extent);
                WrapCorrection.Result larger = WrapCorrection.Try(at100);
                FillSkin(rec, larger, scaled: true);
                if (larger.Part != null) (rec.ScaledWrappedVolume, rec.ScaledWrappedOpenShell) = Volumes(at100, larger.Part);
            }
            rec.WrapSeconds = sw.Elapsed.TotalSeconds;
        }, reason =>
        {
            if (rec.PrintableWrapped == null) (rec.PrintableWrapped, rec.NotPrintableWrappedReason) = (false, reason);
            else (rec.PrintableScaledWrapped, rec.NotPrintableScaledWrappedReason) = (false, reason);
        });
    }

    // the repaired part counts although the verdict refuses it: a flat bottom that the file lacks, or lost surface that was hidden inside
    internal static void AllThatIsWrong(Stage2Record rec, DMesh3 input, DMesh3? repaired, PrintableCheck.Result? r)
    {
        if (repaired == null) return;
        if (r is { Reason: "large_cap" }) Guarded(() => rec.PrintableFlatCap = FlatCap.IsAllThatIsWrong(input, repaired, r), _ => rec.PrintableFlatCap = false);
        if (r is { Reason: "shape_lost" or "detail_lost" })
            Guarded(() => rec.PrintableHiddenGone = WrapCorrection.OnlyHiddenIsGone(input, repaired, r, WrapCorrection.Unit(input, 0)), _ => rec.PrintableHiddenGone = false);
    }

    // by the verdict too, not by Part: a skin that lacks only hidden surface is no pass in the rate by the rule before, which the larger size may give
    internal static bool TriedLarger(WrapCorrection.Result skin, double extent) => skin.Reason != "" && PrintableCheck.ReadSizeMm(extent) < WrapCorrection.SmallMm;

    // printable: by the verdict alone; a skin that lacks only hidden surface is told by the strict field, so that the report can give both rates
    internal static void FillSkin(Stage2Record rec, WrapCorrection.Result skin, bool scaled)
    {
        if (scaled)
            (rec.PrintableScaledWrapped, rec.NotPrintableScaledWrappedReason, rec.ScaledWrappedVisibleKept, rec.ScaledWrappedVisibleKeptStrict)
                = (skin.Reason == "", skin.Reason, skin.VisibleKept, skin.VisibleKeptStrict);
        else
            (rec.PrintableWrapped, rec.NotPrintableWrappedReason, rec.WrappedVisibleKept, rec.WrappedVisibleKeptStrict)
                = (skin.Reason == "", skin.Reason, skin.VisibleKept, skin.VisibleKeptStrict);
    }

    // the second one only where the first refuses the skin; null too if it could not be measured
    private static (LostVolumeRow?, OpenShellRow?) Volumes(DMesh3 input, DMesh3 skin)
    {
        LostVolumeRow? all = Volume(input, skin);
        OpenShellRow? shell = null;
        if (all is { Verdict: not "kept" })
            Guarded(() =>
            {
                OpenShell.Result r = OpenShell.Measure(input, skin);
                shell = new OpenShellRow(r.Verdict, Math.Round(r.Emptied, 4), r.Sampled == null ? null : Math.Round(r.Sampled.OfPossible, 4), r.Sampled == null ? null : Math.Round(r.Sampled.PossibleToPart, 4));
            }, _ => { });
        return (all, shell);
    }

    // null: it could not be measured, which counts as "no trusted reference"
    private static LostVolumeRow? Volume(DMesh3 input, DMesh3 skin)
    {
        try
        {
            LostVolume.Result v = LostVolume.Measure(input, skin);
            return new LostVolumeRow(v.Verdict, Math.Round(v.OfSolid, 4), Math.Round(v.ToPart, 4), Math.Round(v.OfPossible, 4), Math.Round(v.PossibleToPart, 4), Math.Round(v.SolidToPart, 4), Math.Round(v.ByRays, 4), v.SolidPoints, Math.Round(v.OpenToPart, 4));
        }
        catch (Exception) { return null; }
    }

    private static void Guarded(Action correction, Action<string> failed)
    {
        try { correction(); }
        catch (Exception e) { failed($"exception:{e.GetType().Name}"); }
    }

    // the type and the place only: a message can quote numbers of the file
    private static string Where(Exception e) => Short($"{e.GetType().Name} | {e.StackTrace?.Split('\n')[0].Trim().Split(" in ")[0]}");

    private static void Fill(Stage2Record rec, PrintableCheck.Result r)
    {
        rec.Printable = r.Printable;
        rec.NotPrintableReason = r.Reason;
        rec.InputOpen = r.OpenInput;
        static double? Known(double v) => double.IsNaN(v) ? null : v;
        rec.InputSurfaceKept = Known(r.InputKept);
        rec.InputSurfaceKeptFine = Known(r.InputKeptFine);
        rec.InputMaxDistance = Known(r.InputMaxDistance);
        rec.ResultNearInput = Known(r.ResultNearInput);
        rec.ThinAreaSolid = Known(r.ThinArea);
        rec.ThinAreaSolid100 = Known(r.ThinArea100);
        rec.ThinAreaSolid200 = Known(r.ThinArea200);
        rec.ThinReachMm = Known(r.ThinReachMm);
        rec.ThinFeature = r.ThinFeature;
        rec.InputDiagonal = r.InputDiagonal;
        rec.ResultDiagonal = r.ResultDiagonal;
        rec.VisibleSurfaceKept = Known(r.VisibleKept);
        rec.VisibleSurfaceKeptFine = Known(r.VisibleKeptFine);
        rec.ShapeKeptAtResultSize = r.ShapeKeptAtResultSize;
        rec.Parts = r.Parts;
        rec.PartsOffBed = r.PartsOffBed;
        rec.SizeMm = r.SizeMm;
        rec.Rescaled = r.Rescaled;
        rec.VoidsInSolid = r.Voids;
        rec.MeasureSeconds = r.Seconds;
    }

    private static Stage2Record RunMeshCore(
        Stage2Record rec,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        int maxToolpathLayers,
        FixturePlacementMode placement,
        bool solidOnly,
        Stopwatch totalSw,
        ref DMesh3? repaired)
    {
        double perfSec = config.Parameters.SingleOpPerfFlagSeconds;
        double timeoutSec = config.Parameters.PerModelTimeoutSeconds;
        bool TimedOut() => totalSw.Elapsed.TotalSeconds > timeoutSec;

        // Upstream: Repair
        // (measurement only: the same repair with and without the change, in turn on one machine: off, on, on, off)
        foreach (bool off in new[] { true, false, false, true }) {
            DMeshAABBTree3.WindingDecisionsOff = off;
            GC.Collect();
            var cpu = System.Diagnostics.Process.GetCurrentProcess().TotalProcessorTime;
            RepairResult r = RepairPipeline.RepairForPrint(inputMesh);
            double used = (System.Diagnostics.Process.GetCurrentProcess().TotalProcessorTime - cpu).TotalSeconds;
            ulong hash = 14695981039346656037;
            if (r.Mesh != null) {
                foreach (int v in r.Mesh.VertexIndices()) { Vector3d q = r.Mesh.GetVertex(v); for (int k = 0; k < 3; ++k) hash = (hash ^ (ulong)BitConverter.DoubleToInt64Bits(q[k])) * 1099511628211; }
                foreach (int t in r.Mesh.TriangleIndices()) { Index3i q = r.Mesh.GetTriangle(t); for (int k = 0; k < 3; ++k) hash = (hash ^ (ulong)q[k]) * 1099511628211; }
            }
            Console.WriteLine($"ab| {inputMesh.TriangleCount} {(off ? "off" : "on")} wall {r.ElapsedSeconds:F2} cpu {used:F2} {r.ResultPath} {r.Applied} hash {hash:x}");
        }
        DMeshAABBTree3.WindingDecisionsOff = false;
        RepairResult repair = RepairPipeline.RepairForPrint(inputMesh, TimedOut);
        rec.RepairSeconds = repair.ElapsedSeconds;
        rec.RepairPath = repair.ResultPath.ToString();
        rec.HollowSpacesFilled = repair.HollowSpacesFilled;
        if (repair.Filled.Count > 0) rec.HollowVolumeFilled = repair.Filled.Sum(s => s.Volume);
        rec.RepairReason = Short(repair.ResultReason);
        rec.RepairNotClean = Short(repair.NotCleanReason);
        rec.ExceptionMessage = repair.ExceptionMessage == null ? null : Short(repair.ExceptionMessage);
        CheckPerf(rec, "repair", repair.ElapsedSeconds, perfSec);
        if (repair.Cancelled || TimedOut())
            return Finish(rec, CheckStatus.Timeout, "repair", "repair:timeout", totalSw);
        if (repair.ExceptionMessage != null)
            return Finish(rec, CheckStatus.Exception, "repair", "repair:exception", totalSw);
        if (!repair.Applied || repair.Mesh == null || !MeshCleanlinessOracle.Check(repair.Mesh).Clean)
        {
            rec.RepairStatus = CheckStatus.Fail;
            return Finish(rec, CheckStatus.Fail, "repair", "repair:failed", totalSw);
        }
        rec.RepairStatus = CheckStatus.Pass;
        repaired = repair.Mesh;
        if (solidOnly) return Finish(rec, CheckStatus.Skip, null, null, totalSw);

        AxisAlignedBox3d bounds = repair.Mesh.CachedBounds;
        double diag = bounds.DiagonalLength;
        double wallT = config.Parameters.WallThicknessRatio * diag;
        double extW = config.Parameters.ExtrusionWidthRatio * diag;
        double infillS = config.Parameters.InfillSpacingRatio * diag;

        // Upstream: Hollow
        var hollowSw = Stopwatch.StartNew();
        MeshOffset offset = HollowWithFallback(repair.Mesh, wallT, config, TimedOut, out double wallUsed);
        hollowSw.Stop();
        CheckPerf(rec, "hollow", hollowSw.Elapsed.TotalSeconds, perfSec);
        rec.HollowWallUsedOverRequested = wallUsed / wallT;
        rec.HollowOffsetStatus = offset.ResultStatus.ToString();
        rec.HollowBandCertified = offset.BandCertified;
        rec.HollowUncertifiedTriangles = offset.UncertifiedTriangles;
        rec.HollowRefineRounds = offset.RefineRounds;
        rec.HollowFinerCellUsed = offset.FinerCellUsed;
        wallT = wallUsed;

        if (offset.ResultStatus == MeshOffset.Status.Empty)
        {
            rec.HollowStatus = CheckStatus.RefusedTooThin;
            try
            {
                var thin = Probes.ThinDiagnostics.Measure(repair.Mesh, config);
                rec.ThinRLoOverT = thin.RLowerOverT;
                rec.ThinRUpOverT = thin.RUpperOverT;
                rec.ThinStatusAtK = thin.StatusAtK;
            }
            catch (Exception e) { rec.ThinStatusAtK = "error:" + e.GetType().Name; }
            return Finish(rec, CheckStatus.RefusedTooThin, null, null, totalSw);
        }
        if (offset.ResultStatus == MeshOffset.Status.NotResolved)
        {
            rec.HollowStatus = CheckStatus.RefusedNotResolved;
            return Finish(rec, CheckStatus.RefusedNotResolved, null, null, totalSw);
        }
        if (offset.ResultStatus == MeshOffset.Status.GridTooLarge)
        {
            rec.HollowStatus = CheckStatus.RefusedGridTooLarge;
            return Finish(rec, CheckStatus.RefusedGridTooLarge, null, null, totalSw);
        }
        if (offset.ResultStatus != MeshOffset.Status.Success || offset.Result == null)
        {
            rec.HollowStatus = offset.ResultStatus == MeshOffset.Status.Cancelled ? CheckStatus.Timeout : CheckStatus.Fail;
            return Finish(rec, rec.HollowStatus, "hollow", $"hollow:{offset.ResultStatus}", totalSw);
        }

        DMesh3 current = Canaries.CanaryGenerators.CombineHollowShell(repair.Mesh, offset.Result);
        rec.HollowStatus = offset.BandCertified ? CheckStatus.Pass : CheckStatus.Uncertified;
        if (!offset.BandCertified)
        {
            rec.EarliestFailureStage ??= "hollow";
            rec.FailureSignature ??= "hollow:c2_band_uncertified";
        }

        // Stage 2a: Drain holes (Exact Boolean Difference)
        // Without a reachable floor there is nothing to cut: the solid goes on undrilled and the record says so.
        (int piecesOuter, int voidsOuter) = FixturePlacement.CountShells(repair.Mesh, diag);
        (int piecesHollow, int voidsHollow) = FixturePlacement.CountShells(current, diag);
        rec.Cavities = voidsHollow - voidsOuter;
        rec.LoosePiecesHollow = piecesHollow - piecesOuter;
        DMesh3 cutters;
        if (placement == FixturePlacementMode.OnMaterial)
        {
            DrainPlan plan = FixturePlacement.PlanDrainHoles(repair.Mesh, offset.Result, wallT);
            cutters = ModifyPipeline.BuildDrainHoles(plan.Holes);
            rec.DrainHoles = plan.Holes.Count;
            if (plan.CavitiesWithoutHole > 0) rec.UsabilityIssues.Add("no_hole_position");
        }
        else
        {
            cutters = ModifyPipeline.BuildDrainHolePair(current, wallT);
        }

        int piecesDrained = piecesHollow, voidsDrained = voidsHollow;
        if (cutters.TriangleCount > 0)
        {
            BooleanStageResult drain = ModifyPipeline.ApplyDrainHoles(current, cutters, TimedOut);
            rec.DrainSeconds = drain.ElapsedSeconds;
            rec.DrainNotClean = drain.NotCleanReason;
            rec.DrainVolBracketOk = drain.Mesh != null ? drain.ExactVolumeBracketHolds : null;
            CheckPerf(rec, "drain", drain.ElapsedSeconds, perfSec);

            if (drain.ExceptionMessage != null)
            {
                rec.DrainStatus = CheckStatus.Exception;
                return Finish(rec, CheckStatus.Exception, "drain", $"drain:exception:{FirstWord(drain.ExceptionMessage)}", totalSw);
            }
            if (drain.Status == SolidBooleanPipeline.PipelineStatus.Cancelled || TimedOut())
            {
                rec.DrainStatus = CheckStatus.Timeout;
                return Finish(rec, CheckStatus.Timeout, "drain", "drain:timeout", totalSw);
            }
            if (!drain.Ok || drain.Mesh == null)
            {
                rec.DrainStatus = CheckStatus.Fail;
                return Finish(rec, CheckStatus.Fail, "drain", $"drain:not_clean:{FirstWord(drain.NotCleanReason)}", totalSw);
            }
            rec.DrainStatus = CheckStatus.Pass;
            current = drain.Mesh;
            (piecesDrained, voidsDrained) = FixturePlacement.CountShells(current, diag);
        }
        rec.LoosePiecesDrain = piecesDrained - piecesHollow;
        rec.SealedCavities = Math.Max(0, voidsDrained - voidsOuter);

        if (rec.SealedCavities > 0) rec.UsabilityIssues.Add("sealed_cavity");
        if (rec.LoosePiecesHollow > 0) rec.UsabilityIssues.Add("loose_piece_hollow");
        if (rec.LoosePiecesDrain > 0) rec.UsabilityIssues.Add("loose_piece_drain");

        // Stage 2c: Reducer (PreventSelfIntersections = true)
        SimplifyStageResult reduce = ModifyPipeline.ApplyReduce(current, 0.75);
        rec.ReduceSeconds = reduce.ElapsedSeconds;
        rec.ReduceTrisBefore = reduce.InputTriangles;
        rec.ReduceTrisAfter = reduce.OutputTriangles;
        rec.ReduceNotClean = reduce.NotCleanReason;
        CheckPerf(rec, "reduce", reduce.ElapsedSeconds, perfSec);

        if (reduce.ExceptionMessage != null)
        {
            rec.ReduceStatus = CheckStatus.Exception;
            return Finish(rec, CheckStatus.Exception, "reduce", $"reduce:exception:{FirstWord(reduce.ExceptionMessage)}", totalSw);
        }
        if (!reduce.Ok || reduce.Mesh == null)
        {
            rec.ReduceStatus = CheckStatus.Fail;
            // Continue toolpaths on the pre-reduce clean mesh so downstream Stage 2 checks still gather signal.
            rec.EarliestFailureStage ??= "reduce";
            rec.FailureSignature ??= $"reduce:not_clean:{FirstWord(reduce.NotCleanReason)}";
        }
        else
        {
            rec.ReduceStatus = CheckStatus.Pass;
            current = reduce.Mesh;
        }

        // Stage 2d: Slice + Clipper2 perimeters & infill + C5 nesting + islands
        var tpSw = Stopwatch.StartNew();
        double layerH = Math.Max(config.Parameters.LayerHeightRatio * diag, current.CachedBounds.Depth / Math.Max(1, maxToolpathLayers));
        List<double> heights = PlaneSlicePipeline.GenerateLayerHeights(current.CachedBounds, layerH, maxToolpathLayers);
        bool hasFrame = ToolpathPipeline.TryComputeSharedFrame(current.CachedBounds, extW * 4.0, 28, out ClipperFrame frame);

        int nestingFails = 0;
        string? firstFail = null;
        int totalInfill = 0;
        int totalIslands = 0;
        int layersChecked = 0;
        List<GeneralPolygon2d>? prevPolys = null;

        if (hasFrame)
        {
            for (int i = 0; i < heights.Count; i++)
            {
                if (TimedOut())
                    break;
                double z = heights[i];
                SliceResult slice = PlaneSlicePipeline.SliceAtZ(current, z);
                if (slice.CutLoopsFailed || slice.FoundOpenSpans)
                {
                    nestingFails++;
                    firstFail ??= slice.CutLoopsFailed ? "cut_loops_failed" : "open_spans";
                    continue;
                }

                List<GeneralPolygon2d> basePolys = ToolpathPipeline.BuildGeneralPolygons(slice.Rings);
                if (basePolys.Count == 0)
                    continue;

                bool validateExact = layersChecked < 6;
                LayerToolpath tp = ToolpathPipeline.GenerateLayerToolpath(
                    i, z, basePolys, extW, config.Parameters.PerimeterCount, infillS, frame, prevPolys, validateExact);
                layersChecked++;
                totalInfill += tp.InfillSegments.Count;
                totalIslands += tp.IslandCount;
                if (!tp.NestingCheck.Ok)
                {
                    nestingFails++;
                    firstFail ??= tp.NestingCheck.Reason;
                }
                prevPolys = tp.BasePolygons;
            }
        }
        tpSw.Stop();

        rec.ToolpathSeconds = tpSw.Elapsed.TotalSeconds;
        rec.LayersChecked = layersChecked;
        rec.C5NestingFailures = nestingFails;
        rec.C5FirstFailure = firstFail;
        rec.InfillSegmentCount = totalInfill;
        rec.IslandCount = totalIslands;
        rec.ToolpathStatus = (!hasFrame || nestingFails > 0) ? CheckStatus.Fail : CheckStatus.Pass;
        CheckPerf(rec, "toolpath", rec.ToolpathSeconds, perfSec);

        // Stage 2e: Printability checks (C8: overhang map + medial-axis thin walls)
        OverhangReport overhang = PrintabilityChecks.ComputeOverhangMap(current, config.Parameters.OverhangMaxDeg);
        rec.OverhangFraction = overhang.OverhangFraction;

        // the offset promises the wall up to its band deviation, so only a triangle below that is thin
        double wallTolerance = double.IsFinite(offset.BandDeviation) ? Math.Clamp(offset.BandDeviation, 0.0, 0.5 * wallT) : 0.0;
        ThinWallReport wall = PrintabilityChecks.ComputeThinWallsMedialAxis(current, wallT - wallTolerance, TimedOut);
        rec.WallToleranceOverWall = wallTolerance / wallT;
        rec.WallThinAreaFraction = wall.Ok ? wall.ThinAreaFraction : null;
        rec.WallCheckSeconds = wall.ElapsedSeconds;
        rec.WallCheckStatus = ClassifyWallCheck(wall.Ok, TimedOut());
        rec.WallMinInscribed = double.IsFinite(wall.MinThickness) ? wall.MinThickness : null;
        rec.WallThinTriangles = wall.ThinTriangleCount;
        CheckPerf(rec, "wall_check", wall.ElapsedSeconds, perfSec);

        return Decide(rec, firstFail, totalSw);
    }

    /// <summary>Overall status from the stage statuses (after the last stage ran); public for tests.</summary>
    public static Stage2Record Decide(Stage2Record rec, string? firstFail, Stopwatch totalSw)
    {
        if (rec.ReduceStatus != CheckStatus.Pass)
            return Finish(rec, CheckStatus.Fail, rec.EarliestFailureStage, rec.FailureSignature, totalSw);
        if (rec.ToolpathStatus != CheckStatus.Pass)
            return Finish(rec, CheckStatus.Fail, "toolpath", $"toolpath:c5:{FirstWord(firstFail ?? "frame")}", totalSw);
        if (rec.WallCheckStatus == CheckStatus.Timeout)
            return Finish(rec, CheckStatus.Timeout, "wall_check", "wall_check:timeout", totalSw);
        if (rec.WallCheckStatus != CheckStatus.Pass)
            return Finish(rec, CheckStatus.Fail, "wall_check", "wall_check:failed", totalSw);

        if (rec.UsabilityIssues.Count > 0)
            return Finish(rec, CheckStatus.Unusable, "usability", $"usability:{rec.UsabilityIssues[0]}", totalSw);

        if (rec.HollowStatus == CheckStatus.Uncertified)
            return Finish(rec, CheckStatus.Uncertified, "hollow", "hollow:c2_band_uncertified", totalSw);

        if (rec.HollowWallUsedOverRequested is < 1.0)
            return Finish(rec, CheckStatus.PassReducedWall, "hollow", $"hollow:wall_reduced:{rec.HollowWallUsedOverRequested:0.##}", totalSw);

        return Finish(rec, CheckStatus.Pass, null, null, totalSw);
    }

    private static void CheckPerf(Stage2Record rec, string stage, double seconds, double threshold)
    {
        if (seconds > threshold)
        {
            rec.PerfFlags.Add($"{stage}:{seconds:F2}s");
            rec.C7Runtime = CheckStatus.Fail;
        }
    }

    /// <summary>A wall check that did not finish because the model budget ran out is a Timeout, not a Fail (#3126 triage: 126196, 86379).</summary>
    public static string ClassifyWallCheck(bool ok, bool timedOut) =>
        ok ? CheckStatus.Pass : timedOut ? CheckStatus.Timeout : CheckStatus.Fail;

    /// <summary>Fractions of the requested wall tried in turn after a proven Empty at the full wall (#3126).</summary>
    public static readonly double[] WallFallbackFractions = [0.8, 0.5, 0.25];

    /// <summary>
    /// Re-registered 2026-12-20 (#3126): a part thinner than 2 * wall cannot hold the wall (proven Empty, the refusal is
    /// correct), so the offset is retried with the largest fitting fraction of the wall (WallFallbackFractions) and the wall
    /// actually used is returned. If no fraction fits, the result is the Empty (or NotResolved) offset at the full wall.
    /// </summary>
    public static MeshOffset HollowWithFallback(DMesh3 mesh, double wall, PreregistrationConfig config, Func<bool> timedOut, out double wallUsed)
    {
        MeshOffset offset = ComputeHollow(mesh, wall, config, timedOut);
        wallUsed = wall;
        if (offset.ResultStatus != MeshOffset.Status.Empty)
            return offset;
        foreach (double f in WallFallbackFractions)
        {
            if (timedOut()) break;
            MeshOffset tryOffset = ComputeHollow(mesh, f * wall, config, timedOut);
            if (tryOffset.ResultStatus is MeshOffset.Status.Empty or MeshOffset.Status.NotResolved) continue;
            wallUsed = f * wall;
            return tryOffset;
        }
        return offset;
    }

    private static MeshOffset ComputeHollow(DMesh3 mesh, double wall, PreregistrationConfig config, Func<bool> timedOut)
    {
        var offset = new MeshOffset(mesh, -wall)
        {
            RelativeCellSize = config.Parameters.OffsetRelativeCellSize,
            MaxGridNodes = config.Parameters.OffsetMaxGridNodes,
            MaxStoredNodes = config.Parameters.OffsetMaxStoredNodes,
            RefineUncertified = true,
            FallbackToFinerCell = true,
            UseParallel = true,
            CancelF = timedOut
        };
        offset.Compute();
        return offset;
    }

    private static Stage2Record Finish(Stage2Record rec, string overall, string? stage, string? sig, Stopwatch sw)
    {
        rec.Overall = overall;
        rec.EarliestFailureStage ??= stage;
        rec.FailureSignature ??= sig;
        rec.TotalSeconds = sw.Elapsed.TotalSeconds;
        return rec;
    }

    private static string Short(string s) => s.Length <= 300 ? s : s[..300];

    private static string FirstWord(string s)
    {
        if (string.IsNullOrWhiteSpace(s))
            return "unknown";
        int idx = s.IndexOfAny(['\r', '\n', ':']);
        string head = idx >= 0 ? s[..idx] : s;
        return head.Length > 60 ? head[..60] : head;
    }
}
