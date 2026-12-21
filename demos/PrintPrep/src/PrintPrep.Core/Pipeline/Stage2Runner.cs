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
        int maxToolpathLayers = 24)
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
            rec.FailureSignature = "load:failed";
            rec.TotalSeconds = totalSw.Elapsed.TotalSeconds;
            return rec;
        }

        return RunMeshCore(rec, load.Mesh, config, maxToolpathLayers, totalSw);
    }

    public static Stage2Record RunMesh(
        string modelId,
        string stratum,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        int maxToolpathLayers = 24)
    {
        var rec = new Stage2Record
        {
            ModelId = modelId,
            Stratum = stratum,
            RunId = config.RunId,
            ManifestSha256 = config.Sha256Hex
        };
        return RunMeshCore(rec, inputMesh, config, maxToolpathLayers, Stopwatch.StartNew());
    }

    private static Stage2Record RunMeshCore(
        Stage2Record rec,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        int maxToolpathLayers,
        Stopwatch totalSw)
    {
        double perfSec = config.Parameters.SingleOpPerfFlagSeconds;
        double timeoutSec = config.Parameters.PerModelTimeoutSeconds;
        bool TimedOut() => totalSw.Elapsed.TotalSeconds > timeoutSec;

        // Upstream: Repair
        ModifyPipeline.Pillows("raw", inputMesh);
        RepairResult repair = RepairPipeline.Repair(inputMesh, TimedOut);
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

        ModifyPipeline.Pillows("repair", repair.Mesh);
        DMesh3 current = Canaries.CanaryGenerators.CombineHollowShell(repair.Mesh, offset.Result);
        ModifyPipeline.Pillows("hollow", current);
        rec.HollowStatus = offset.BandCertified ? CheckStatus.Pass : CheckStatus.Uncertified;
        if (!offset.BandCertified)
        {
            rec.EarliestFailureStage ??= "hollow";
            rec.FailureSignature ??= "hollow:c2_band_uncertified";
        }

        // Stage 2a: Drain holes (Exact Boolean Difference)
        BooleanStageResult drain = ModifyPipeline.ApplyDrainHoles(current, wallT, TimedOut);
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
        ModifyPipeline.Pillows("drain", current);

        // Stage 2b: Embossed text (procedural PolygonFont2d + Exact Boolean Union)
        BooleanStageResult text = ModifyPipeline.ApplyEmbossedText(current, "PP", wallT, TimedOut);
        rec.TextSeconds = text.ElapsedSeconds;
        rec.TextNotClean = text.NotCleanReason;
        rec.TextVolBracketOk = text.Mesh != null ? text.ExactVolumeBracketHolds : null;
        CheckPerf(rec, "text", text.ElapsedSeconds, perfSec);

        if (text.ExceptionMessage != null)
        {
            rec.TextStatus = CheckStatus.Exception;
            return Finish(rec, CheckStatus.Exception, "text", $"text:exception:{FirstWord(text.ExceptionMessage)}", totalSw);
        }
        if (text.Status == SolidBooleanPipeline.PipelineStatus.Cancelled || TimedOut())
        {
            rec.TextStatus = CheckStatus.Timeout;
            return Finish(rec, CheckStatus.Timeout, "text", "text:timeout", totalSw);
        }
        if (!text.Ok || text.Mesh == null)
        {
            rec.TextStatus = CheckStatus.Fail;
            return Finish(rec, CheckStatus.Fail, "text", $"text:not_clean:{FirstWord(text.NotCleanReason)}", totalSw);
        }
        rec.TextStatus = CheckStatus.Pass;
        current = text.Mesh;
        ModifyPipeline.Pillows("text", current);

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

        ThinWallReport wall = PrintabilityChecks.ComputeThinWallsMedialAxis(current, wallT, TimedOut);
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

    private static string FirstWord(string s)
    {
        if (string.IsNullOrWhiteSpace(s))
            return "unknown";
        int idx = s.IndexOfAny(['\r', '\n', ':']);
        string head = idx >= 0 ? s[..idx] : s;
        return head.Length > 60 ? head[..60] : head;
    }
}
