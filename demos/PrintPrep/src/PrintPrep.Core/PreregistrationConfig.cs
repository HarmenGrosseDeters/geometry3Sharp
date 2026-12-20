using System.Security.Cryptography;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace PrintPrep.Core;

public sealed class PreregistrationConfig
{
    [JsonPropertyName("run_id")]
    public string RunId { get; init; } = "";

    [JsonPropertyName("schema_version")]
    public int SchemaVersion { get; init; }

    [JsonPropertyName("locked_before_thingi10k")]
    public bool LockedBeforeThingi10K { get; init; }

    [JsonPropertyName("prng_seed")]
    public int PrngSeed { get; init; }

    [JsonPropertyName("parameters")]
    public PipelineParameters Parameters { get; init; } = new();

    [JsonPropertyName("tolerances")]
    public CheckTolerances Tolerances { get; init; } = new();

    [JsonPropertyName("samples")]
    public SamplePlan Samples { get; init; } = new();

    [JsonIgnore]
    public string Sha256Hex { get; private set; } = "";

    public static PreregistrationConfig Load(string path)
    {
        byte[] bytes = File.ReadAllBytes(path);
        var config = JsonSerializer.Deserialize<PreregistrationConfig>(bytes)
            ?? throw new InvalidDataException("Failed to deserialize preregistration manifest.");
        config.Sha256Hex = Convert.ToHexString(SHA256.HashData(bytes)).ToLowerInvariant();
        return config;
    }

    public static string? FindDefaultPath()
    {
        string? dir = AppContext.BaseDirectory;
        for (int i = 0; i < 10 && dir != null; i++)
        {
            string candidate = Path.Combine(dir, "preregistration.json");
            if (File.Exists(candidate))
                return candidate;
            string demoCandidate = Path.Combine(dir, "demos", "PrintPrep", "preregistration.json");
            if (File.Exists(demoCandidate))
                return demoCandidate;
            dir = Directory.GetParent(dir)?.FullName;
        }
        return null;
    }
}

public sealed class PipelineParameters
{
    [JsonPropertyName("wall_thickness_ratio")]
    public double WallThicknessRatio { get; init; } = 0.02;

    [JsonPropertyName("layer_height_ratio")]
    public double LayerHeightRatio { get; init; } = 0.005;

    [JsonPropertyName("max_layers")]
    public int MaxLayers { get; init; } = 200;

    [JsonPropertyName("extrusion_width_ratio")]
    public double ExtrusionWidthRatio { get; init; } = 0.004;

    [JsonPropertyName("perimeter_count")]
    public int PerimeterCount { get; init; } = 3;

    [JsonPropertyName("infill_spacing_ratio")]
    public double InfillSpacingRatio { get; init; } = 0.02;

    [JsonPropertyName("overhang_max_deg")]
    public double OverhangMaxDeg { get; init; } = 45.0;

    [JsonPropertyName("offset_relative_cell_size")]
    public double OffsetRelativeCellSize { get; init; } = 0.25;

    [JsonPropertyName("offset_max_grid_nodes")]
    public long OffsetMaxGridNodes { get; init; } = 64_000_000;

    [JsonPropertyName("offset_max_stored_nodes")]
    public long OffsetMaxStoredNodes { get; init; } = 10_000_000;

    [JsonPropertyName("slice_mode")]
    public string SliceMode { get; init; } = "copy_per_layer";

    [JsonPropertyName("scale_exponents")]
    public int[] ScaleExponents { get; init; } = [-10, -3, 0, 3, 10];

    [JsonPropertyName("single_op_perf_flag_seconds")]
    public double SingleOpPerfFlagSeconds { get; init; } = 20.0;

    [JsonPropertyName("per_model_timeout_seconds")]
    public double PerModelTimeoutSeconds { get; init; } = 120.0;
}

public sealed class CheckTolerances
{
    [JsonPropertyName("hollow_volume_rel_tol")]
    public double HollowVolumeRelTol { get; init; } = 1e-9;

    [JsonPropertyName("slice_area_rel_tol")]
    public double SliceAreaRelTol { get; init; } = 1e-9;

    [JsonPropertyName("wall_thickness_grid_margin_ratio")]
    public double WallThicknessGridMarginRatio { get; init; } = 0.02;

    [JsonPropertyName("scale_bit_identical")]
    public bool ScaleBitIdentical { get; init; } = true;

    [JsonPropertyName("allow_perimeter_crossings")]
    public bool AllowPerimeterCrossings { get; init; }

    [JsonPropertyName("allow_self_intersections")]
    public bool AllowSelfIntersections { get; init; }
}

public sealed class SamplePlan
{
    [JsonPropertyName("stage1_count")]
    public int Stage1Count { get; init; } = 50;

    [JsonPropertyName("stage2_count")]
    public int Stage2Count { get; init; } = 50;

    [JsonPropertyName("stage3_count")]
    public int Stage3Count { get; init; } = 500;

    [JsonPropertyName("stage1_scale_sweep_count")]
    public int Stage1ScaleSweepCount { get; init; } = 10;

    [JsonPropertyName("stage3_scale_sweep_count")]
    public int Stage3ScaleSweepCount { get; init; } = 25;
}
