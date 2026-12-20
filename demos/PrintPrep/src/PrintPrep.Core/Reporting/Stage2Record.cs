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

    // Stage 2b: Embossed text (procedural PolygonFont2d + SolidBooleanPipeline Union)
    [JsonPropertyName("text_status")]
    public string TextStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("text_not_clean")]
    public string TextNotClean { get; set; } = "";

    [JsonPropertyName("text_vol_bracket_ok")]
    public bool? TextVolBracketOk { get; set; }

    [JsonPropertyName("text_seconds")]
    public double TextSeconds { get; set; }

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
