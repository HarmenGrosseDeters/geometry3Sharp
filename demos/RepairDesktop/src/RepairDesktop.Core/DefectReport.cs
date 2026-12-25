using System.Globalization;
using g3;
using gs;
using PrintPrep.Core.Checks;

namespace RepairDesktop.Core;

public enum RepairMode
{
    MeshRobustRepair = 0,
    PrintPrep = 1
}

public enum VerdictKind
{
    Clean = 0,
    Marked = 1,
    Refused = 2,
    Cancelled = 3,
    Error = 4
}

public sealed record RepairOptions
{
    public RepairMode Mode { get; init; } = RepairMode.MeshRobustRepair;
    public bool CheckSelfIntersections { get; init; } = true;
    public bool MeasureVolumeIoU { get; init; } = true;
    public bool MeasureLostArea { get; init; } = true;
    public int VolumeSamples { get; init; } = 50000;
}

public sealed record ProgressUpdate(string Stage, double ElapsedSeconds, string Detail = "");

/// <summary>
/// Defects and element IDs reported directly by DMesh3, MeshRobustRepair, MeshRepairMetrics, and MeshPostRepairCleanup.
/// </summary>
public sealed record DefectReport(
    int VertexCount,
    int TriangleCount,
    int EdgeCount,
    MeshRobustRepair.Defects Defects,
    string DefectSummary,
    int OpenEdgeCount,
    IReadOnlyList<Index2i> OpenEdges,
    int BowtieVertexCount,
    int InconsistentEdgeCount,
    int SelfIntersectionPairCount,
    IReadOnlyList<Index2i> SelfIntersectionPairs,
    IReadOnlyList<int> SelfIntersectionTriangles,
    int InsideOutComponentCount,
    bool InsideOutParityDiffersFromNonZero,
    IReadOnlyList<int> InsideOutTriangles,
    bool SelfIntersectionsChecked,
    double ElapsedSeconds)
{
    public bool IsClean =>
        Defects == MeshRobustRepair.Defects.None
        && SelfIntersectionsChecked
        && TriangleCount > 0;
}

public sealed record VolumeReport(
    double ResultVolumeIoU,
    double VolumeIoU,
    double MissingVolumeShare,
    double ExtraVolumeShare,
    double LostSurfaceShare,
    double LostOpenSurfaceShare,
    double AddedSurfaceShare,
    double FilledSpaceShare,
    double LostAreaShare,
    double LostAreaMaxDistance,
    IReadOnlyList<int> LostTriangleIds)
{
    /// <summary>
    /// The report line for LostAreaShare. It counts every area of the file that is not in the result, also inner walls between overlapping parts, which the repair removes on purpose: so it is no loss.
    /// </summary>
    public string AreaNotInResultLine()
    {
        if (!double.IsFinite(LostAreaShare))
            return "File area not in result: not measured";
        string line = string.Create(CultureInfo.InvariantCulture, $"File area not in result: {LostAreaShare:P2}");
        return LostAreaShare > 0
            ? line + string.Create(CultureInfo.InvariantCulture, $" (inner walls included, no loss by itself; up to {LostAreaMaxDistance:G4} away)")
            : line;
    }
}

public sealed record RefusalReport(
    string ResultReason,
    string NotCleanReason,
    string FallbackReason,
    string SolidifyReason,
    string WrapReason,
    string ExactResolveReason,
    string ExceptionMessage,
    IReadOnlyList<MeshRobustRepair.LostPart> LostParts,
    bool LostPartsSearched);

public sealed record RepairOutcome(
    string SourceName,
    RepairMode Mode,
    VerdictKind Verdict,
    string VerdictHeadline,
    IReadOnlyList<string> VerdictMarks,
    bool ApplyReturnedTrue,
    bool Cancelled,
    MeshRobustRepair.ResultPaths ResultPath,
    MeshRobustRepair.Losses ResultLosses,
    int ComponentsFlippedByNesting,
    int HollowSpacesFilled,
    int ThinHollowSpacesFilled,
    IReadOnlyList<FilledHollows.Space> FilledSpaces,
    PrintableCheck.Result? PrintableCheckResult,
    bool OutputIsCleanByOracle,
    string OutputOracleReason,
    DMesh3? InputMesh,
    DMesh3? ResultMesh,
    DefectReport? Before,
    DefectReport? After,
    VolumeReport Volume,
    RefusalReport Refusal,
    IReadOnlyDictionary<string, long> PhaseMilliseconds,
    double TotalElapsedSeconds)
{
    /// <summary>Shells of unclear orientation that MeshRobustRepair filled as solid (never silently Clean).</summary>
    public int UnclearShellsFilled { get; init; }
    public int LooseTrianglesLeftOut { get; init; }
    /// <summary>Pieces without thickness (for example a loose sheet) that the exact step left out of the result.</summary>
    public int ThinPiecesLeftOut { get; init; }
    /// <summary>Connected open pieces of the file of which nothing is in the result (see <see cref="LeftoverPieces"/>).</summary>
    public int OpenPiecesMissing { get; init; }
    /// <summary>Triangles of the result with the opposite side directly behind them (see <see cref="LeftoverPieces"/>).</summary>
    public int FlatTrianglesInResult { get; init; }

    /// <summary>Full path of the loaded input file, when loaded from disk (prevents overwriting input on save).</summary>
    public string? SourcePath { get; init; }

    public bool CanSaveAs3Mf =>
        ResultMesh != null
        && ResultMesh.TriangleCount > 0
        && Verdict is VerdictKind.Clean or VerdictKind.Marked;

    public bool IsSafeClean => Verdict == VerdictKind.Clean;
}
