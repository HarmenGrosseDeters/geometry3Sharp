using System.Collections.Generic;
using System.Linq;

namespace Cleavestone.Core.Geometry;

public sealed record BooleanTelemetryRecord(
    string OperationType,
    MaterialKind Material,
    int InputATris,
    int InputBTris,
    int OutputTris,
    double ElapsedMs,
    string Status,
    bool RoundingClean,
    string CleanReason,
    bool UsedRobustRepair,
    bool Exceeded500Ms
);

public sealed record LibraryIssueRecord(
    string OperationType,
    MaterialKind Material,
    int InputATris,
    int InputBTris,
    double ElapsedMs,
    string Description
);

public sealed class GeometryLog
{
    public const double SlowThresholdMs = 500.0;

    private readonly List<BooleanTelemetryRecord> _records = new();
    private readonly List<LibraryIssueRecord> _issues = new();

    public IReadOnlyList<BooleanTelemetryRecord> Records => _records;
    public IReadOnlyList<LibraryIssueRecord> Issues => _issues;

    public BooleanTelemetryRecord? LastRecord => _records.Count > 0 ? _records[^1] : null;

    public void Record(
        string operationType,
        MaterialKind material,
        int inputATris,
        int inputBTris,
        int outputTris,
        double elapsedMs,
        string status,
        bool roundingClean,
        string cleanReason,
        bool usedRobustRepair)
    {
        bool slow = elapsedMs > SlowThresholdMs;
        var entry = new BooleanTelemetryRecord(
            operationType,
            material,
            inputATris,
            inputBTris,
            outputTris,
            elapsedMs,
            status,
            roundingClean,
            cleanReason,
            usedRobustRepair,
            slow
        );
        _records.Add(entry);

        if (slow || status != "Success" || !roundingClean || !string.IsNullOrEmpty(cleanReason) || usedRobustRepair)
        {
            var notes = new List<string>();
            if (slow) notes.Add($"Slow boolean ({elapsedMs:F1} ms > {SlowThresholdMs:F0} ms)");
            if (status != "Success") notes.Add($"Status={status}");
            if (!roundingClean) notes.Add("RoundingClean=false");
            if (!string.IsNullOrEmpty(cleanReason)) notes.Add($"NotCleanReason={cleanReason}");
            if (usedRobustRepair) notes.Add("Fallback MeshRobustRepair triggered");

            _issues.Add(new LibraryIssueRecord(
                operationType,
                material,
                inputATris,
                inputBTris,
                elapsedMs,
                string.Join("; ", notes)
            ));
        }
    }

    public GeometryLog Clone()
    {
        var copy = new GeometryLog();
        copy._records.AddRange(_records);
        copy._issues.AddRange(_issues);
        return copy;
    }

    public double MaxElapsedMs => _records.Count == 0 ? 0.0 : _records.Max(r => r.ElapsedMs);
    public double MeanElapsedMs => _records.Count == 0 ? 0.0 : _records.Average(r => r.ElapsedMs);

    public string FormatMarkdownReport(IReadOnlyDictionary<MaterialKind, int>? triangleCounts = null)
    {
        var sb = new System.Text.StringBuilder();
        sb.AppendLine("# geometry3Sharp Telemetry Report");
        sb.AppendLine();
        sb.AppendLine($"- Total logged operations: {_records.Count}");
        sb.AppendLine($"- Mean elapsed: {MeanElapsedMs:F2} ms");
        sb.AppendLine($"- Max elapsed: {MaxElapsedMs:F2} ms");
        sb.AppendLine($"- Recorded issues / fallbacks: {_issues.Count}");
        sb.AppendLine();

        if (triangleCounts != null && triangleCounts.Count > 0)
        {
            sb.AppendLine("## Current Triangle Counts");
            sb.AppendLine("| Material | Triangles |");
            sb.AppendLine("|---|---|");
            foreach (var kv in triangleCounts.OrderBy(k => k.Key.ToString()))
            {
                sb.AppendLine($"| {kv.Key} | {kv.Value} |");
            }
            sb.AppendLine();
        }

        if (_records.Count > 0)
        {
            sb.AppendLine("## Summary by Operation Type");
            sb.AppendLine("| Operation | Count | Mean ms | Max ms | Repaired |");
            sb.AppendLine("|---|---|---|---|---|");
            foreach (var grp in _records.GroupBy(r => r.OperationType).OrderByDescending(g => g.Max(x => x.ElapsedMs)))
            {
                sb.AppendLine($"| {grp.Key} | {grp.Count()} | {grp.Average(x => x.ElapsedMs):F2} | {grp.Max(x => x.ElapsedMs):F2} | {grp.Count(x => x.UsedRobustRepair)} |");
            }
            sb.AppendLine();
        }

        if (_issues.Count > 0)
        {
            sb.AppendLine("## Logged Issues / Anomalies");
            foreach (var iss in _issues.Take(25))
            {
                sb.AppendLine($"- `{iss.OperationType}` ({iss.Material}, A={iss.InputATris}t, B={iss.InputBTris}t, {iss.ElapsedMs:F1} ms): {iss.Description}");
            }
        }

        return sb.ToString();
    }
}
