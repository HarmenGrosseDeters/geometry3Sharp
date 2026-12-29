using System.Text.Json;
using System.Text.Json.Serialization;

namespace PrintPrep.Core.Reporting;

public sealed class Stage2Record
{
    [JsonPropertyName("model_id")]
    public string ModelId { get; set; } = "";

    [JsonPropertyName("stratum")]
    public string Stratum { get; set; } = "";

    [JsonPropertyName("run_id")]
    public string RunId { get; set; } = "";

    [JsonPropertyName("manifest_sha256")]
    public string ManifestSha256 { get; set; } = "";

    [JsonPropertyName("overall")]
    public string Overall { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("earliest_failure_stage")]
    public string? EarliestFailureStage { get; set; }

    [JsonPropertyName("failure_signature")]
    public string? FailureSignature { get; set; }

    [JsonPropertyName("total_seconds")]
    public double TotalSeconds { get; set; }

    [JsonPropertyName("perf_flags")]
    public List<string> PerfFlags { get; set; } = [];

    // Upstream stages (separated so Stage 1 failures are never double-counted as Stage 2 defects)
    [JsonPropertyName("repair_status")]
    public string RepairStatus { get; set; } = CheckStatus.Skip;

    // how the repair went (MeshRobustRepair ResultPath, ResultReason, NotCleanReason), cut to 300 characters
    [JsonPropertyName("repair_path")]
    public string RepairPath { get; set; } = "";

    [JsonPropertyName("repair_reason")]
    public string RepairReason { get; set; } = "";

    [JsonPropertyName("repair_not_clean")]
    public string RepairNotClean { get; set; } = "";

    [JsonPropertyName("exception_message")]
    public string? ExceptionMessage { get; set; }

    [JsonPropertyName("hollow_status")]
    public string HollowStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("hollow_offset_status")]
    public string HollowOffsetStatus { get; set; } = "";

    [JsonPropertyName("hollow_band_certified")]
    public bool HollowBandCertified { get; set; }

    [JsonPropertyName("hollow_uncertified_triangles")]
    public int HollowUncertifiedTriangles { get; set; }

    [JsonPropertyName("hollow_refine_rounds")]
    public int HollowRefineRounds { get; set; }

    [JsonPropertyName("hollow_finer_cell_used")]
    public bool HollowFinerCellUsed { get; set; }

    // Wall actually used over the requested wall (1 = as requested; < 1 after a proven Empty, #3126)
    [JsonPropertyName("hollow_wall_used_over_requested")]
    public double? HollowWallUsedOverRequested { get; set; }

    // TooThin diagnostics (#3126), only on a refusal: independent max inscribed radius r over the wall t, and the MeshOffset status at k * t
    [JsonPropertyName("thin_r_lo_over_t")]
    public double? ThinRLoOverT { get; set; }

    [JsonPropertyName("thin_r_up_over_t")]
    public double? ThinRUpOverT { get; set; }

    [JsonPropertyName("thin_status_at_k")]
    public string? ThinStatusAtK { get; set; }

    // Stage 2a: Drain holes (ExactMeshBoolean / SolidBooleanPipeline Difference)
    [JsonPropertyName("drain_status")]
    public string DrainStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("drain_not_clean")]
    public string DrainNotClean { get; set; } = "";

    [JsonPropertyName("drain_vol_bracket_ok")]
    public bool? DrainVolBracketOk { get; set; }

    [JsonPropertyName("drain_seconds")]
    public double DrainSeconds { get; set; }

    // Stage 2c: Reducer (PreventSelfIntersections = true)
    [JsonPropertyName("reduce_status")]
    public string ReduceStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("reduce_not_clean")]
    public string ReduceNotClean { get; set; } = "";

    [JsonPropertyName("reduce_tris_before")]
    public int ReduceTrisBefore { get; set; }

    [JsonPropertyName("reduce_tris_after")]
    public int ReduceTrisAfter { get; set; }

    [JsonPropertyName("reduce_seconds")]
    public double ReduceSeconds { get; set; }

    // Stage 2d: Slice + Clipper2 perimeters & infill (C5)
    [JsonPropertyName("toolpath_status")]
    public string ToolpathStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("layers_checked")]
    public int LayersChecked { get; set; }

    [JsonPropertyName("c5_nesting_failures")]
    public int C5NestingFailures { get; set; }

    [JsonPropertyName("c5_first_failure")]
    public string? C5FirstFailure { get; set; }

    [JsonPropertyName("infill_segment_count")]
    public int InfillSegmentCount { get; set; }

    [JsonPropertyName("island_count")]
    public int IslandCount { get; set; }

    [JsonPropertyName("toolpath_seconds")]
    public double ToolpathSeconds { get; set; }

    // Stage 2e: Printability checks (C8)
    [JsonPropertyName("overhang_fraction")]
    public double? OverhangFraction { get; set; }

    [JsonPropertyName("wall_check_status")]
    public string WallCheckStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("wall_min_inscribed")]
    public double? WallMinInscribed { get; set; }

    [JsonPropertyName("wall_thin_triangles")]
    public int WallThinTriangles { get; set; }

    [JsonPropertyName("wall_check_seconds")]
    public double WallCheckSeconds { get; set; }

    // Triangles count from the wall minus this (the offset's own band deviation)
    [JsonPropertyName("wall_tolerance_over_wall")]
    public double? WallToleranceOverWall { get; set; }

    [JsonPropertyName("wall_thin_area_fraction")]
    public double? WallThinAreaFraction { get; set; }

    // Usability (#3248): shells counted by the sign of their volume, see FixturePlacement.CountShells
    [JsonPropertyName("cavities")]
    public int? Cavities { get; set; }

    [JsonPropertyName("drain_holes")]
    public int? DrainHoles { get; set; }

    [JsonPropertyName("sealed_cavities")]
    public int? SealedCavities { get; set; }

    [JsonPropertyName("loose_pieces_hollow")]
    public int? LoosePiecesHollow { get; set; }

    [JsonPropertyName("loose_pieces_drain")]
    public int? LoosePiecesDrain { get; set; }

    [JsonPropertyName("usability_issues")]
    public List<string> UsabilityIssues { get; set; } = [];

    // Printable as a solid part (PrintableCheck, #3248); left_out: "empty" or "flat" files do not count
    [JsonPropertyName("left_out")]
    public string LeftOut { get; set; } = "";

    [JsonPropertyName("printable")]
    public bool Printable { get; set; }

    [JsonPropertyName("not_printable_reason")]
    public string NotPrintableReason { get; set; } = "";

    [JsonPropertyName("input_triangles")]
    public int InputTriangles { get; set; }

    [JsonPropertyName("input_open")]
    public bool? InputOpen { get; set; }

    [JsonPropertyName("input_surface_kept")]
    public double? InputSurfaceKept { get; set; }

    [JsonPropertyName("input_surface_kept_fine")]
    public double? InputSurfaceKeptFine { get; set; }

    // largest distance of a sample of the input's outer surface to the result, over the diagonal
    [JsonPropertyName("input_max_distance")]
    public double? InputMaxDistance { get; set; }

    [JsonPropertyName("result_near_input")]
    public double? ResultNearInput { get; set; }

    [JsonPropertyName("thin_area_solid")]
    public double? ThinAreaSolid { get; set; }

    // the same with every part scaled to 100 mm and to 200 mm: how much the verdict depends on the unit
    [JsonPropertyName("thin_area_solid_100mm")]
    public double? ThinAreaSolid100 { get; set; }

    [JsonPropertyName("thin_area_solid_200mm")]
    public double? ThinAreaSolid200 { get; set; }

    [JsonPropertyName("input_diagonal")]
    public double? InputDiagonal { get; set; }

    [JsonPropertyName("result_diagonal")]
    public double? ResultDiagonal { get; set; }

    // a too thin part scaled up to the needed size, at most 200 mm (SizeCorrection); absent for every other verdict
    [JsonPropertyName("printable_scaled")]
    public bool? PrintableScaled { get; set; }

    [JsonPropertyName("not_printable_scaled_reason")]
    public string? NotPrintableScaledReason { get; set; }

    [JsonPropertyName("needed_size_mm")]
    public double? NeededSizeMm { get; set; }

    // a too thin part with its thin walls thickened (ThinWallCorrection): at the file's size, and at 200 mm if neither scaling nor that was enough
    [JsonPropertyName("printable_thickened")]
    public bool? PrintableThickened { get; set; }

    [JsonPropertyName("not_printable_thickened_reason")]
    public string? NotPrintableThickenedReason { get; set; }

    // "faces": only the thin walls moved; "offset": the whole part
    [JsonPropertyName("thickened_by")]
    public string? ThickenedBy { get; set; }

    [JsonPropertyName("printable_scaled_thickened")]
    public bool? PrintableScaledThickened { get; set; }

    [JsonPropertyName("not_printable_scaled_thickened_reason")]
    public string? NotPrintableScaledThickenedReason { get; set; }

    // the input wrapped half a wall outside it (WrapCorrection); absent for a printable part
    [JsonPropertyName("printable_wrapped")]
    public bool? PrintableWrapped { get; set; }

    [JsonPropertyName("not_printable_wrapped_reason")]
    public string? NotPrintableWrappedReason { get; set; }

    // whether the wrap keeps what is visible of the input and passes every other limit: a cross-check, no part of the verdict
    [JsonPropertyName("wrapped_visible_kept")]
    public bool? WrappedVisibleKept { get; set; }

    // the same, with what is visible from only a few of 2048 directions
    [JsonPropertyName("wrapped_visible_kept_strict")]
    public bool? WrappedVisibleKeptStrict { get; set; }

    // the same at 100 mm, for a smaller part that the wrap could not help at its own size
    [JsonPropertyName("printable_scaled_wrapped")]
    public bool? PrintableScaledWrapped { get; set; }

    [JsonPropertyName("not_printable_scaled_wrapped_reason")]
    public string? NotPrintableScaledWrappedReason { get; set; }

    [JsonPropertyName("scaled_wrapped_visible_kept")]
    public bool? ScaledWrappedVisibleKept { get; set; }

    [JsonPropertyName("scaled_wrapped_visible_kept_strict")]
    public bool? ScaledWrappedVisibleKeptStrict { get; set; }

    // refused only for a large cap, and that is one flat outer side the file lacks (FlatCap); absent for every other reason
    [JsonPropertyName("printable_flat_cap")]
    public bool? PrintableFlatCap { get; set; }

    // refused only for lost surface, and all of that was hidden inside (WrapCorrection.OnlyHiddenIsGone); absent for every other reason
    [JsonPropertyName("printable_hidden_gone")]
    public bool? PrintableHiddenGone { get; set; }

    // how much of the file's solid is empty in the skin (LostVolume); only for a skin that passed, no part of its verdict
    [JsonPropertyName("wrapped_volume")]
    public LostVolumeRow? WrappedVolume { get; set; }

    [JsonPropertyName("scaled_wrapped_volume")]
    public LostVolumeRow? ScaledWrappedVolume { get; set; }

    // whether that skin could count as a thin-walled shell of an open file (OpenShell); only where the verdict above is not "kept". No part of any rate but its own
    [JsonPropertyName("wrapped_open_shell")]
    public OpenShellRow? WrappedOpenShell { get; set; }

    [JsonPropertyName("scaled_wrapped_open_shell")]
    public OpenShellRow? ScaledWrappedOpenShell { get; set; }

    [JsonPropertyName("wrap_seconds")]
    public double? WrapSeconds { get; set; }

    // share of the input's visible surface that bounds a solid; below 0.5 the file is no solid (web models count those apart)
    [JsonPropertyName("solid_share")]
    public double? SolidShare { get; set; }

    // the shape limits' shares, measured on what is visible from outside instead of by winding numbers: a cross-check, no part of the verdict
    [JsonPropertyName("visible_surface_kept")]
    public double? VisibleSurfaceKept { get; set; }

    [JsonPropertyName("visible_surface_kept_fine")]
    public double? VisibleSurfaceKeptFine { get; set; }

    // the shape limits hold also with 1 % of the smaller of the two diagonals
    [JsonPropertyName("shape_kept_at_result_size")]
    public bool ShapeKeptAtResultSize { get; set; }

    // a second, stricter reading (#3248, amendment 3): printable, and no thin wire, leg or wall patch that the 5 % of area lets through
    [JsonPropertyName("thin_reach_mm")]
    public double? ThinReachMm { get; set; }

    [JsonPropertyName("thin_feature")]
    public bool ThinFeature { get; set; }

    [JsonPropertyName("parts")]
    public int? Parts { get; set; }

    [JsonPropertyName("parts_off_bed")]
    public int? PartsOffBed { get; set; }

    [JsonPropertyName("size_mm")]
    public double? SizeMm { get; set; }

    [JsonPropertyName("rescaled")]
    public bool? Rescaled { get; set; }

    [JsonPropertyName("voids_in_solid")]
    public int? VoidsInSolid { get; set; }

    /// <summary>Hollow spaces of the file that the repair filled, by the library's count; their volume in the units of the file; those that thickening filled.</summary>
    [JsonPropertyName("hollow_spaces_filled")]
    public int? HollowSpacesFilled { get; set; }

    [JsonPropertyName("hollow_volume_filled")]
    public double? HollowVolumeFilled { get; set; }

    [JsonPropertyName("hole_fills")]
    public int? HoleFills { get; set; }

    [JsonPropertyName("largest_hole_fill_share")]
    public double? LargestHoleFillShare { get; set; }

    [JsonPropertyName("hollow_spaces_filled_thickened")]
    public int? HollowSpacesFilledThickened { get; set; }

    [JsonPropertyName("repair_seconds")]
    public double RepairSeconds { get; set; }

    [JsonPropertyName("measure_seconds")]
    public double MeasureSeconds { get; set; }

    [JsonPropertyName("peak_memory_mb")]
    public double? PeakMemoryMb { get; set; }

    [JsonPropertyName("c7_runtime")]
    public string C7Runtime { get; set; } = CheckStatus.Pass;
}

public static class Stage2JsonlStore
{
    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        DefaultIgnoreCondition = JsonIgnoreCondition.Never,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals
    };

    public static void AppendRecord(string jsonlPath, Stage2Record record)
    {
        string? dir = Path.GetDirectoryName(Path.GetFullPath(jsonlPath));
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);

        string json = JsonSerializer.Serialize(record, JsonOpts);
        File.AppendAllText(jsonlPath, json + Environment.NewLine);
    }
}

/// <summary>The numbers of a LostVolume.Result; verdict: kept, hollow or unclear.</summary>
public sealed record LostVolumeRow(
    [property: JsonPropertyName("verdict")] string Verdict,
    [property: JsonPropertyName("of_solid")] double OfSolid,
    [property: JsonPropertyName("to_part")] double ToPart,
    [property: JsonPropertyName("of_possible")] double OfPossible,
    [property: JsonPropertyName("possible_to_part")] double PossibleToPart,
    [property: JsonPropertyName("solid_to_part")] double SolidToPart,
    [property: JsonPropertyName("by_rays")] double ByRays,
    [property: JsonPropertyName("solid_points")] int SolidPoints,
    [property: JsonPropertyName("open_to_part")] double OpenToPart);

/// <summary>The numbers of an OpenShell.Result; verdict: kept (a shell of an open file), hollow or unclear.</summary>
public sealed record OpenShellRow(
    [property: JsonPropertyName("verdict")] string Verdict,
    [property: JsonPropertyName("emptied")] double Emptied,
    [property: JsonPropertyName("of_possible")] double? OfPossible,
    [property: JsonPropertyName("possible_to_part")] double? PossibleToPart);
