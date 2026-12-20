using System.Diagnostics;
using System.Security.Cryptography;
using g3;
using gs;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Reporting;
using PrintPrep.Core.Slicing;

namespace PrintPrep.Core.Pipeline;

public static class Stage1Runner
{
    public static Stage1Record RunFile(
        string modelId,
        string stratum,
        string meshPath,
        PreregistrationConfig config,
        bool runScaleSweep)
    {
        var rec = new Stage1Record
        {
            ModelId = modelId,
            Stratum = stratum,
            RunId = config.RunId,
            ManifestSha256 = config.Sha256Hex
        };

        if (File.Exists(meshPath))
            rec.FileSha256 = Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(meshPath))).ToLowerInvariant();

        var totalSw = Stopwatch.StartNew();
        LoadResult load = RepairPipeline.LoadMesh(meshPath);
        rec.LoadSeconds = load.ElapsedSeconds;
        CheckPerfFlag(rec, "load", load.ElapsedSeconds, config.Parameters.SingleOpPerfFlagSeconds);

        if (!load.Ok || load.Mesh == null)
        {
            rec.LoadStatus = CheckStatus.Fail;
            rec.LoadError = load.Error;
            rec.Overall = CheckStatus.Fail;
            rec.EarliestFailureStage = "load";
            rec.FailureSignature = $"load:{FirstToken(load.Error)}";
            rec.TotalSeconds = totalSw.Elapsed.TotalSeconds;
            return rec;
        }

        rec.LoadStatus = CheckStatus.Pass;
        return RunMeshCore(rec, load.Mesh, config, runScaleSweep, totalSw);
    }

    public static Stage1Record RunMesh(
        string modelId,
        string stratum,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        bool runScaleSweep)
    {
        var rec = new Stage1Record
        {
            ModelId = modelId,
            Stratum = stratum,
            RunId = config.RunId,
            ManifestSha256 = config.Sha256Hex,
            LoadStatus = CheckStatus.Pass
        };
        return RunMeshCore(rec, inputMesh, config, runScaleSweep, Stopwatch.StartNew());
    }

    private static Stage1Record RunMeshCore(
        Stage1Record rec,
        DMesh3 inputMesh,
        PreregistrationConfig config,
        bool runScaleSweep,
        Stopwatch totalSw)
    {
        double timeoutSec = config.Parameters.PerModelTimeoutSeconds;
        double perfSec = config.Parameters.SingleOpPerfFlagSeconds;
        bool TimedOut() => totalSw.Elapsed.TotalSeconds > timeoutSec;

        rec.InputTriangles = inputMesh.TriangleCount;
        rec.InputVertices = inputMesh.VertexCount;
        rec.InputNotClean = MeshRobustRepair.NotCleanReason(inputMesh, checkSelfIntersections: true);

        // Stage 1b: Repair
        RepairResult repair = RepairPipeline.Repair(inputMesh, TimedOut);
        rec.RepairSeconds = repair.ElapsedSeconds;
        rec.RepairPath = repair.ResultPath.ToString();
        rec.RepairReason = repair.ResultReason;
        rec.RepairNotClean = repair.NotCleanReason;
        rec.RepairTriangles = repair.OutputTriangles;
        rec.RepairFlippedByNesting = repair.ComponentsFlippedByNesting;
        CheckPerfFlag(rec, "repair", repair.ElapsedSeconds, perfSec);

        if (repair.Cancelled || TimedOut())
        {
            return Finish(rec, CheckStatus.Timeout, "repair", "repair:timeout", totalSw, repairStatus: CheckStatus.Timeout);
        }
        if (repair.ExceptionMessage != null)
        {
            return Finish(rec, CheckStatus.Exception, "repair", $"repair:exception:{FirstToken(repair.ExceptionMessage)}", totalSw, repairStatus: CheckStatus.Exception);
        }
        if (!repair.Applied || repair.Mesh == null || repair.Mesh.TriangleCount == 0)
        {
            rec.RepairStatus = CheckStatus.Fail;
            rec.C1RepairClean = CheckStatus.Fail;
            return Finish(rec, CheckStatus.Fail, "repair", $"repair:not_applied:{FirstToken(repair.ResultReason)}", totalSw);
        }

        CleanlinessCheckResult repairClean = MeshCleanlinessOracle.Check(repair.Mesh, checkSelfIntersections: true);
        rec.C1RepairClean = repairClean.Clean ? CheckStatus.Pass : CheckStatus.Fail;
        if (!repairClean.Clean)
        {
            rec.RepairStatus = CheckStatus.Fail;
            rec.RepairNotClean = repairClean.Reason;
            return Finish(rec, CheckStatus.Fail, "repair", $"repair:not_clean:{repairClean.Reason}", totalSw);
        }
        rec.RepairStatus = CheckStatus.Pass;

        // Compute normalized parameters from repaired bounds.
        AxisAlignedBox3d bounds = repair.Mesh.CachedBounds;
        double diag = bounds.DiagonalLength;
        rec.BBoxDiagonal = diag;
        double wallT = config.Parameters.WallThicknessRatio * diag;
        double layerH = config.Parameters.LayerHeightRatio * diag;
        rec.WallThickness = wallT;

        if (!double.IsFinite(diag) || diag <= 0 || !double.IsFinite(wallT) || wallT <= 0)
        {
            rec.HollowStatus = CheckStatus.RefusedInputContract;
            return Finish(rec, CheckStatus.RefusedInputContract, "hollow", "hollow:invalid_bounds", totalSw);
        }

        // Stage 1c: Hollow (MeshOffset inward)
        HollowResult hollow;
        try
        {
            hollow = RunHollowWithCancel(repair.Mesh, wallT, config.Parameters, TimedOut);
        }
        catch (Exception ex)
        {
            rec.HollowStatus = CheckStatus.Exception;
            return Finish(rec, CheckStatus.Exception, "hollow", $"hollow:exception:{ex.GetType().Name}", totalSw);
        }

        rec.HollowSeconds = hollow.ElapsedSeconds;
        rec.HollowOffsetStatus = hollow.Status.ToString();
        rec.HollowSelfIntersectionFree = hollow.SelfIntersectionFree;
        rec.HollowBandCertified = hollow.BandCertified;
        rec.HollowBandDeviation = double.IsFinite(hollow.BandDeviation) ? hollow.BandDeviation : null;
        CheckPerfFlag(rec, "hollow", hollow.ElapsedSeconds, perfSec);

        if (hollow.Status == MeshOffset.Status.Cancelled || TimedOut())
        {
            rec.HollowStatus = CheckStatus.Timeout;
            return Finish(rec, CheckStatus.Timeout, "hollow", "hollow:timeout", totalSw);
        }
        if (hollow.Status == MeshOffset.Status.Empty)
        {
            rec.HollowStatus = CheckStatus.RefusedTooThin;
            return Finish(rec, CheckStatus.RefusedTooThin, null, null, totalSw);
        }
        if (hollow.Status == MeshOffset.Status.NotResolved)
        {
            rec.HollowStatus = CheckStatus.RefusedNotResolved;
            return Finish(rec, CheckStatus.RefusedNotResolved, null, null, totalSw);
        }
        if (hollow.Status == MeshOffset.Status.GridTooLarge)
        {
            rec.HollowStatus = CheckStatus.RefusedGridTooLarge;
            return Finish(rec, CheckStatus.RefusedGridTooLarge, null, null, totalSw);
        }
        if (hollow.Status == MeshOffset.Status.InvalidInput || hollow.Status == MeshOffset.Status.NotClosed
            || hollow.Status == MeshOffset.Status.InsideOut || hollow.Status == MeshOffset.Status.InvalidParameters)
        {
            rec.HollowStatus = CheckStatus.RefusedInputContract;
            return Finish(rec, CheckStatus.RefusedInputContract, "hollow", $"hollow:contract:{hollow.Status}", totalSw);
        }
        if (hollow.Status != MeshOffset.Status.Success || hollow.InnerShell == null || hollow.HollowSolid == null)
        {
            rec.HollowStatus = CheckStatus.Fail;
            return Finish(rec, CheckStatus.Fail, "hollow", $"hollow:failed:{hollow.Status}", totalSw);
        }

        // C1 on hollow solid
        CleanlinessCheckResult hollowClean = MeshCleanlinessOracle.Check(hollow.HollowSolid, checkSelfIntersections: true);
        rec.C1HollowClean = hollowClean.Clean ? CheckStatus.Pass : CheckStatus.Fail;

        // C2: wall thickness (both certified bound and operational grid margin)
        double minWall = MeshCleanlinessOracle.ComputeMinDistanceToOuter(hollow.InnerShell, repair.Mesh);
        rec.HollowMinWall = minWall;
        bool c2Cert = hollow.BandCertified && minWall >= wallT - hollow.BandDeviation;
        bool c2Grid = minWall >= wallT * (1.0 - config.Tolerances.WallThicknessGridMarginRatio);
        rec.C2WallCertified = c2Cert ? CheckStatus.Pass : CheckStatus.Fail;
        rec.C2WallGridMargin = c2Grid ? CheckStatus.Pass : CheckStatus.Fail;

        // C3: exact signed volume V(hollow) == V(outer) - V(inner)
        BigRational vOuter = ExactVolumeOracle.ComputeSignedVolume(repair.Mesh);
        BigRational vInner = ExactVolumeOracle.ComputeSignedVolume(hollow.InnerShell);
        BigRational vHollow = ExactVolumeOracle.ComputeSignedVolume(hollow.HollowSolid);
        double volRelErr = ExactVolumeOracle.RelativeError(vHollow, vOuter - vInner);
        rec.HollowVolRelErr = volRelErr;
        rec.C3HollowVolume = volRelErr <= config.Tolerances.HollowVolumeRelTol ? CheckStatus.Pass : CheckStatus.Fail;

        bool boundHolds = minWall >= wallT - hollow.BandDeviation;
        bool hollowOk = hollowClean.Clean && c2Cert && c2Grid && rec.C3HollowVolume == CheckStatus.Pass;
        bool onlyUncertified = hollowClean.Clean && !hollow.BandCertified && boundHolds && rec.C3HollowVolume == CheckStatus.Pass;
        rec.HollowStatus = hollowOk ? CheckStatus.Pass : (onlyUncertified ? CheckStatus.Uncertified : CheckStatus.Fail);

        // Stage 1d: Slice (MeshPlaneCut, copy_per_layer)
        List<double> heights = PlaneSlicePipeline.GenerateLayerHeights(
            hollow.HollowSolid.CachedBounds,
            layerH,
            config.Parameters.MaxLayers);

        double sliceOpSeconds = 0.0;
        double sliceOracleSeconds = 0.0;
        double maxAreaErr = 0.0;
        int nonGrazing = 0;
        int grazing = 0;
        int loopFailures = 0;
        int openSpans = 0;
        bool sliceTimedOut = false;
        string? sliceException = null;
        double? scaleTestZ = null;
        List<Polygon2d>? scaleTestBaseline = null;

        foreach (double z in heights)
        {
            if (totalSw.Elapsed.TotalSeconds - sliceOracleSeconds > timeoutSec)
            {
                sliceTimedOut = true;
                break;
            }

            SliceResult slice;
            try
            {
                slice = PlaneSlicePipeline.SliceAtZ(hollow.HollowSolid, z);
                sliceOpSeconds += slice.ElapsedSeconds;
            }
            catch (Exception ex)
            {
                sliceException = $"slice:exception:{ex.GetType().Name}";
                break;
            }

            if (slice.CutLoopsFailed)
                loopFailures++;
            if (slice.FoundOpenSpans)
                openSpans++;

            var oraSw = Stopwatch.StartNew();
            ExactSliceAreaResult oracle = ExactSliceAreaOracle.ComputeHorizontalSliceArea(hollow.HollowSolid, z);
            if (oracle.IsGrazing)
            {
                oraSw.Stop();
                sliceOracleSeconds += oraSw.Elapsed.TotalSeconds;
                grazing++;
                continue;
            }

            nonGrazing++;
            double exactArea = Math.Abs(oracle.ExactArea.ToDouble());
            double sliceArea = Math.Abs(ExactSliceAreaOracle.ComputePolygonListSignedArea(slice.Rings));
            oraSw.Stop();
            sliceOracleSeconds += oraSw.Elapsed.TotalSeconds;

            double relErr = Math.Abs(sliceArea - exactArea) / Math.Max(exactArea, 1e-300);
            if (relErr > maxAreaErr)
                maxAreaErr = relErr;

            if (scaleTestBaseline == null && !slice.CutLoopsFailed && !slice.FoundOpenSpans && slice.Rings.Count > 0)
            {
                scaleTestZ = z;
                scaleTestBaseline = slice.Rings;
            }
        }

        rec.SliceSeconds = sliceOpSeconds;
        rec.SliceOracleSeconds = sliceOracleSeconds;
        rec.SliceLayerCount = heights.Count;
        rec.SliceNonGrazingCount = nonGrazing;
        rec.SliceGrazingCount = grazing;
        rec.SliceCutLoopFailures = loopFailures;
        rec.SliceOpenSpans = openSpans;
        rec.SliceMaxAreaRelErr = nonGrazing > 0 ? maxAreaErr : null;
        CheckPerfFlag(rec, "slice", sliceOpSeconds, perfSec);

        if (sliceTimedOut)
        {
            rec.SliceStatus = CheckStatus.Timeout;
            rec.C4SliceArea = CheckStatus.Timeout;
        }
        else if (sliceException != null)
        {
            rec.SliceStatus = CheckStatus.Exception;
            rec.C4SliceArea = CheckStatus.Exception;
        }
        else
        {
            bool c4Ok = loopFailures == 0 && openSpans == 0
                && (nonGrazing == 0 || maxAreaErr <= config.Tolerances.SliceAreaRelTol);
            rec.C4SliceArea = c4Ok ? CheckStatus.Pass : CheckStatus.Fail;
            rec.SliceStatus = c4Ok ? CheckStatus.Pass : CheckStatus.Fail;
        }

        // C6: 2^k scale invariance on one clean non-grazing layer (when requested for this model).
        if (runScaleSweep && scaleTestZ.HasValue && scaleTestBaseline != null && !sliceTimedOut && sliceException == null)
        {
            bool scaleOk = true;
            string? detail = null;
            foreach (int k in config.Parameters.ScaleExponents)
            {
                if (totalSw.Elapsed.TotalSeconds - sliceOracleSeconds > timeoutSec)
                {
                    scaleOk = false;
                    detail = $"timeout at 2^{k}";
                    break;
                }
                DMesh3 scaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(hollow.HollowSolid, k);
                SliceResult scaledSlice = PlaneSlicePipeline.SliceAtZ(scaled, Math.ScaleB(scaleTestZ.Value, k));
                BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings(scaleTestBaseline, scaledSlice.Rings, k);
                if (!cmp.Identical)
                {
                    scaleOk = false;
                    detail = cmp.Reason;
                    break;
                }
            }
            rec.C6ScaleInvariance = scaleOk ? CheckStatus.Pass : CheckStatus.Fail;
            rec.C6Detail = detail;
        }

        // Determine overall outcome and earliest failing stage.
        if (rec.HollowStatus != CheckStatus.Pass)
        {
            string sig = rec.C1HollowClean == CheckStatus.Fail ? $"hollow:not_clean:{hollowClean.Reason}"
                : !c2Cert ? "hollow:c2_band_uncertified"
                : !c2Grid ? "hollow:c2_wall_grid_margin"
                : "hollow:c3_volume_mismatch";
            string overall = rec.HollowStatus == CheckStatus.Uncertified ? CheckStatus.Uncertified : CheckStatus.Fail;
            return Finish(rec, overall, "hollow", sig, totalSw);
        }
        if (rec.SliceStatus != CheckStatus.Pass)
        {
            string sig = sliceTimedOut ? "slice:timeout"
                : sliceException ?? (loopFailures > 0 ? "slice:cut_loops_failed"
                    : openSpans > 0 ? "slice:open_spans"
                    : "slice:c4_area_mismatch");
            return Finish(rec, rec.SliceStatus, "slice", sig, totalSw);
        }
        if (rec.C6ScaleInvariance == CheckStatus.Fail)
        {
            return Finish(rec, CheckStatus.Fail, "scale", $"scale:{rec.C6Detail}", totalSw);
        }

        return Finish(rec, CheckStatus.Pass, null, null, totalSw);
    }

    private static HollowResult RunHollowWithCancel(
        DMesh3 outer,
        double wallThickness,
        PipelineParameters parameters,
        Func<bool> cancelF)
    {
        var sw = Stopwatch.StartNew();
        var offset = new MeshOffset(outer, -wallThickness)
        {
            RelativeCellSize = parameters.OffsetRelativeCellSize,
            MaxGridNodes = parameters.OffsetMaxGridNodes,
            MaxStoredNodes = parameters.OffsetMaxStoredNodes,
            RefineUncertified = true,
            FallbackToFinerCell = true,
            UseParallel = true,
            CancelF = cancelF
        };
        offset.Compute();
        sw.Stop();

        DMesh3? hollow = null;
        if (offset.ResultStatus == MeshOffset.Status.Success && offset.Result != null)
            hollow = Canaries.CanaryGenerators.CombineHollowShell(outer, offset.Result);

        return new HollowResult(
            offset.ResultStatus,
            offset.Result,
            hollow,
            offset.SelfIntersectionFree,
            offset.BandCertified,
            offset.BandDeviation,
            offset.UsedCellSize,
            sw.Elapsed.TotalSeconds);
    }

    private static void CheckPerfFlag(Stage1Record rec, string stage, double seconds, double threshold)
    {
        if (seconds > threshold)
        {
            rec.PerfFlags.Add($"{stage}:{seconds:F2}s");
            rec.C7Runtime = CheckStatus.Fail;
        }
    }

    private static Stage1Record Finish(
        Stage1Record rec,
        string overall,
        string? stage,
        string? signature,
        Stopwatch sw,
        string? repairStatus = null)
    {
        if (repairStatus != null)
            rec.RepairStatus = repairStatus;
        rec.Overall = overall;
        rec.EarliestFailureStage = stage;
        rec.FailureSignature = signature;
        rec.TotalSeconds = sw.Elapsed.TotalSeconds;
        return rec;
    }

    private static string FirstToken(string s)
    {
        if (string.IsNullOrWhiteSpace(s))
            return "unknown";
        int idx = s.IndexOfAny(['\r', '\n', ':']);
        string head = idx >= 0 ? s[..idx] : s;
        return head.Length > 60 ? head[..60] : head;
    }
}
