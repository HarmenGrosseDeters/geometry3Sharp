using System.Diagnostics;
using g3;
using gs;

namespace PrintPrep.Core.Pipeline;

public sealed record HollowResult(
    MeshOffset.Status Status,
    DMesh3? InnerShell,
    DMesh3? HollowSolid,
    bool SelfIntersectionFree,
    bool BandCertified,
    double BandDeviation,
    double UsedCellSize,
    double ElapsedSeconds);

public static class HollowPipeline
{
    public static HollowResult ComputeInwardHollow(
        DMesh3 outer,
        double wallThickness,
        PipelineParameters parameters)
    {
        var sw = Stopwatch.StartNew();
        var offset = new MeshOffset(outer, -wallThickness)
        {
            RelativeCellSize = parameters.OffsetRelativeCellSize,
            MaxGridNodes = parameters.OffsetMaxGridNodes,
            MaxStoredNodes = parameters.OffsetMaxStoredNodes,
            RefineUncertified = true,
            FallbackToFinerCell = true,
            UseParallel = true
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
}
