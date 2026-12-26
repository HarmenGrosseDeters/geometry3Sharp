using g3;

namespace PrintSplit.Core;

public enum OutputFormat
{
    ThreeMF,
    Stl
}

public enum SplitStatus
{
    NotRun = 0,
    Success = 1,
    LoadFailed = 2,
    NotASolid = 3,
    RepairFailed = 4,
    CutFailed = 5,
    PinFailed = 6,
    AssemblyCollision = 7,
    PackFailed = 8,
    ExportFailed = 9,
    InvalidOptions = 10
}

public sealed record SplitOptions
{
    /// <summary>Printer build volume (X width, Y depth, Z height) in mm.</summary>
    public Vector3d BuildVolume { get; init; } = new(200.0, 200.0, 200.0);

    /// <summary>Uniform gap between pin and mating hole (radial normal gap and axial tip gap) in mm.</summary>
    public double Clearance { get; init; } = 0.2;

    /// <summary>Target cylindrical pin radius (apothem of regular polygon) in mm.</summary>
    public double PinRadius { get; init; } = 3.0;

    /// <summary>Minimum adapted pin radius in mm when a cut cross-section is narrow.</summary>
    public double MinPinRadius { get; init; } = 1.0;

    /// <summary>Target protruding pin length in mm (hole depth = PinLength + Clearance).</summary>
    public double PinLength { get; init; } = 6.0;

    /// <summary>Minimum wall thickness in mm (PrintPrep default 0.4 mm; pin/hole placement keeps at least PinWallMargin).</summary>
    public double MinWall { get; init; } = 0.4;

    /// <summary>Minimum solid material kept around holes and pin bases to outer walls / cavities / other cuts.</summary>
    public double PinWallMargin { get; init; } = 1.2;

    /// <summary>Number of polygon sides for cylindrical pins and holes.</summary>
    public int PinSides { get; init; } = 32;

    /// <summary>Maximum pins to place per shared mating island (2 prevents rotation).</summary>
    public int PinsPerInterface { get; init; } = 2;

    /// <summary>Whether to add pins and holes (false produces a pinless split for verification).</summary>
    public bool AddPins { get; init; } = true;

    /// <summary>Gap between pieces and plate borders on the build plate, in mm.</summary>
    public double PlateMargin { get; init; } = 5.0;

    /// <summary>Optional uniform scale factor applied after load (0 = keep file units; >0 multiplies coordinates).</summary>
    public double Scale { get; init; } = 0.0;

    /// <summary>Optional target largest extent in mm (overrides Scale when > 0).</summary>
    public double TargetMaxExtentMm { get; init; } = 0.0;

    /// <summary>Export format for packed plates.</summary>
    public OutputFormat Format { get; init; } = OutputFormat.ThreeMF;

    /// <summary>Use binary STL when Format == OutputFormat.Stl (false writes double-precision ASCII STL).</summary>
    public bool BinaryStl { get; init; } = false;

    /// <summary>Per-model repair/operation timeout in seconds (0 = unlimited).</summary>
    public double TimeoutSeconds { get; init; } = 120.0;

    public string? Validate()
    {
        if (!IsPositiveFinite(BuildVolume.x) || !IsPositiveFinite(BuildVolume.y) || !IsPositiveFinite(BuildVolume.z))
            return "BuildVolume dimensions must be finite and positive.";
        if (!double.IsFinite(Clearance) || Clearance < 0)
            return "Clearance must be finite and non-negative.";
        if (AddPins && Clearance <= 0)
            return "Clearance must be positive when pins are enabled.";
        if (!IsPositiveFinite(PinRadius) || !IsPositiveFinite(MinPinRadius) || MinPinRadius > PinRadius)
            return "PinRadius and MinPinRadius must be finite, positive, and MinPinRadius <= PinRadius.";
        if (!IsPositiveFinite(PinLength))
            return "PinLength must be finite and positive.";
        if (!IsPositiveFinite(MinWall) || !IsPositiveFinite(PinWallMargin))
            return "MinWall and PinWallMargin must be finite and positive.";
        if (PinSides < 6 || PinSides > 256)
            return "PinSides must be between 6 and 256.";
        if (PinsPerInterface < 0 || PinsPerInterface > 8)
            return "PinsPerInterface must be between 0 and 8.";
        if (!double.IsFinite(PlateMargin) || PlateMargin < 0)
            return "PlateMargin must be finite and non-negative.";
        if (2.0 * PlateMargin >= Math.Min(BuildVolume.x, BuildVolume.y))
            return "PlateMargin leaves no usable space on the build plate.";
        if (!double.IsFinite(Scale) || Scale < 0)
            return "Scale must be finite and non-negative.";
        if (!double.IsFinite(TargetMaxExtentMm) || TargetMaxExtentMm < 0)
            return "TargetMaxExtentMm must be finite and non-negative.";
        return null;
    }

    private static bool IsPositiveFinite(double v) => double.IsFinite(v) && v > 0;
}

public sealed record CutRecord(
    int CutId,
    Vector3d PlaneOrigin,
    Vector3d PlaneNormal,
    bool UsedExactBoolean,
    bool CutFacesMatch,
    double CutAreaEstimate,
    double ElapsedMs,
    IReadOnlyList<int> KeptPieceIds,
    IReadOnlyList<int> RemovedPieceIds);

public sealed record PinPlacement(
    int PinId,
    int CutId,
    int PinPieceId,
    int HolePieceId,
    Vector3d Center,
    Vector3d Axis,
    Vector3d TangentU,
    Vector3d TangentV,
    double PinApothem,
    double PinCircumradius,
    double PinLength,
    double PinEmbed,
    double HoleApothem,
    double HoleCircumradius,
    double HoleDepth,
    double Clearance,
    int Sides,
    double MinWallAroundHole,
    double MinWallAroundPinEmbed);

public sealed record AssemblySweepRecord(
    string Label,
    int CutId,
    IReadOnlyList<int> StationaryPieceIds,
    IReadOnlyList<int> MovingPieceIds,
    Vector3d InsertionDirection,
    double StartBackoff,
    double StopGap,
    MeshSweepStatus Status,
    double EarliestTimeOfImpact,
    long CandidatePairs,
    double ElapsedMs);

public sealed record PlatePiecePlacement(
    int PieceId,
    int PlateIndex,
    Quaterniond RotationToFlat,
    Vector3d TranslationToPlate,
    Vector3d LaidFlatSize,
    AxisAlignedBox3d PlateBounds,
    double BedContactArea,
    double OverhangFraction,
    double ThinAreaFraction,
    double MinWallMm,
    int Triangles,
    double Volume);

public sealed record PlateSummary(
    int PlateIndex,
    IReadOnlyList<int> PieceIds,
    double AreaUtilization,
    string? OutputFile);

public sealed record SplitPiece(
    int PieceId,
    DMesh3 PinlessWorldMesh,
    DMesh3 FinalWorldMesh,
    DMesh3 PlateMesh,
    PlatePiecePlacement Placement);

public sealed record WallSummary(
    double ThinAreaFraction,
    double ThinReachMm,
    double ThinWallMm,
    bool HasThinFeature);

public sealed record SplitResult
{
    public SplitStatus Status { get; init; }
    public string Message { get; init; } = "";
    public string? FailingLibraryCall { get; init; }
    public DMesh3? InputMesh { get; init; }
    public DMesh3? RepairedMesh { get; init; }
    /// <summary>The pieces are in this frame: RepairedMesh turned once, so that every cut is across a coordinate axis.</summary>
    public CutFrame Frame { get; init; } = CutFrame.File;
    /// <summary>Separate solids too small to print that are in RepairedMesh but in no piece.</summary>
    public IReadOnlyList<DMesh3> LeftOutSpecks { get; init; } = [];
    public double AppliedScale { get; init; } = 1.0;
    public double InputSizeMm { get; init; }
    public bool SizeWasAssumed { get; init; }
    public WallSummary? RepairedWallSummary { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = [];
    public IReadOnlyList<CutRecord> Cuts { get; init; } = [];
    public IReadOnlyList<PinPlacement> Pins { get; init; } = [];
    public IReadOnlyList<AssemblySweepRecord> Sweeps { get; init; } = [];
    public IReadOnlyList<SplitPiece> Pieces { get; init; } = [];
    public IReadOnlyList<PlateSummary> Plates { get; init; } = [];
    public Dictionary<string, double> StageMs { get; init; } = new();
    public double TotalMs { get; init; }
}
