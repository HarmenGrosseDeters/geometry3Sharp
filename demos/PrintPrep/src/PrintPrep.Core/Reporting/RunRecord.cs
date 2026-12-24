using System.Text.Json;
using System.Text.Json.Serialization;

namespace PrintPrep.Core.Reporting;

public static class CheckStatus
{
    public const string Pass = "Pass";
    public const string Uncertified = "Uncertified";
    /// <summary>All stages pass, but only with a fraction of the requested wall (the part is thinner than twice the wall, #3126).</summary>
    public const string PassReducedWall = "Pass:ReducedWall";
    /// <summary>Every stage gives valid geometry, but the part would be no usable print: a sealed cavity, a loose piece, or no place for a hole or the text (#3248).</summary>
    public const string Unusable = "Unusable";
    public const string Fail = "Fail";
    public const string Skip = "Skip";
    public const string RefusedTooThin = "Refused:TooThin";
    public const string RefusedNotResolved = "Refused:NotResolved";
    public const string RefusedGridTooLarge = "Refused:GridTooLarge";
    public const string RefusedInputContract = "Refused:InputContract";
    public const string Timeout = "Timeout";
    public const string Exception = "Exception";
}

public sealed class Stage1Record
{
    [JsonPropertyName("model_id")]
    public string ModelId { get; set; } = "";

    [JsonPropertyName("stratum")]
    public string Stratum { get; set; } = "";

    [JsonPropertyName("file_sha256")]
    public string FileSha256 { get; set; } = "";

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

    // Input stats
    [JsonPropertyName("input_triangles")]
    public int InputTriangles { get; set; }

    [JsonPropertyName("input_vertices")]
    public int InputVertices { get; set; }

    [JsonPropertyName("input_not_clean")]
    public string InputNotClean { get; set; } = "";

    [JsonPropertyName("bbox_diagonal")]
    public double BBoxDiagonal { get; set; }

    [JsonPropertyName("wall_thickness")]
    public double WallThickness { get; set; }

    // Stage 1a: Load
    [JsonPropertyName("load_status")]
    public string LoadStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("load_seconds")]
    public double LoadSeconds { get; set; }

    [JsonPropertyName("load_error")]
    public string? LoadError { get; set; }

    // Stage 1b: Repair
    [JsonPropertyName("repair_status")]
    public string RepairStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("repair_path")]
    public string RepairPath { get; set; } = "";

    [JsonPropertyName("repair_reason")]
    public string RepairReason { get; set; } = "";

    [JsonPropertyName("repair_not_clean")]
    public string RepairNotClean { get; set; } = "";

    [JsonPropertyName("repair_triangles")]
    public int RepairTriangles { get; set; }

    [JsonPropertyName("repair_flipped_by_nesting")]
    public int RepairFlippedByNesting { get; set; }

    [JsonPropertyName("repair_seconds")]
    public double RepairSeconds { get; set; }

    // Stage 1c: Hollow
    [JsonPropertyName("hollow_status")]
    public string HollowStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("hollow_offset_status")]
    public string HollowOffsetStatus { get; set; } = "";

    [JsonPropertyName("hollow_self_intersection_free")]
    public bool HollowSelfIntersectionFree { get; set; }

    [JsonPropertyName("hollow_band_certified")]
    public bool HollowBandCertified { get; set; }

    [JsonPropertyName("hollow_band_deviation")]
    public double? HollowBandDeviation { get; set; }

    [JsonPropertyName("hollow_min_wall")]
    public double? HollowMinWall { get; set; }

    [JsonPropertyName("hollow_vol_rel_err")]
    public double? HollowVolRelErr { get; set; }

    [JsonPropertyName("hollow_seconds")]
    public double HollowSeconds { get; set; }

    // Stage 1d: Slice
    [JsonPropertyName("slice_status")]
    public string SliceStatus { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("slice_layer_count")]
    public int SliceLayerCount { get; set; }

    [JsonPropertyName("slice_non_grazing_count")]
    public int SliceNonGrazingCount { get; set; }

    [JsonPropertyName("slice_grazing_count")]
    public int SliceGrazingCount { get; set; }

    [JsonPropertyName("slice_cut_loop_failures")]
    public int SliceCutLoopFailures { get; set; }

    [JsonPropertyName("slice_open_spans")]
    public int SliceOpenSpans { get; set; }

    [JsonPropertyName("slice_max_area_rel_err")]
    public double? SliceMaxAreaRelErr { get; set; }

    [JsonPropertyName("slice_seconds")]
    public double SliceSeconds { get; set; }

    [JsonPropertyName("slice_oracle_seconds")]
    public double SliceOracleSeconds { get; set; }

    // Checks C1..C7
    [JsonPropertyName("c1_repair_clean")]
    public string C1RepairClean { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c1_hollow_clean")]
    public string C1HollowClean { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c2_wall_certified")]
    public string C2WallCertified { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c2_wall_grid_margin")]
    public string C2WallGridMargin { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c3_hollow_volume")]
    public string C3HollowVolume { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c4_slice_area")]
    public string C4SliceArea { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c6_scale_invariance")]
    public string C6ScaleInvariance { get; set; } = CheckStatus.Skip;

    [JsonPropertyName("c6_detail")]
    public string? C6Detail { get; set; }

    [JsonPropertyName("c7_runtime")]
    public string C7Runtime { get; set; } = CheckStatus.Pass;
}

public static class JsonlStore
{
    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        DefaultIgnoreCondition = JsonIgnoreCondition.Never,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals
    };

    public static HashSet<string> LoadCompletedIds(string jsonlPath)
    {
        var done = new HashSet<string>(StringComparer.Ordinal);
        if (!File.Exists(jsonlPath))
            return done;

        foreach (string line in File.ReadLines(jsonlPath))
        {
            if (string.IsNullOrWhiteSpace(line))
                continue;
            try
            {
                using var doc = JsonDocument.Parse(line);
                if (doc.RootElement.TryGetProperty("model_id", out JsonElement idElem))
                {
                    string? id = idElem.GetString();
                    if (!string.IsNullOrEmpty(id))
                        done.Add(id);
                }
            }
            catch
            {
                // Ignore a truncated trailing line from an interrupted run.
            }
        }
        return done;
    }

    public static void AppendRecord(string jsonlPath, Stage1Record record)
    {
        string? dir = Path.GetDirectoryName(Path.GetFullPath(jsonlPath));
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);

        string json = JsonSerializer.Serialize(record, JsonOpts);
        File.AppendAllText(jsonlPath, json + Environment.NewLine);
    }
}
