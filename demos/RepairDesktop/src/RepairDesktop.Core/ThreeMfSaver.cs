using g3;
using gs;
using PrintPrep.Core.Pipeline;

namespace RepairDesktop.Core;

/// <summary>
/// Saves a verified or explicitly acknowledged marked result as .3mf using an atomic temp-file write
/// and read-back verification via existing reader/cleanliness checks.
/// </summary>
public static class ThreeMfSaver
{
    /// <summary>
    /// Writes outcome.ResultMesh to outputPath (.3mf only). Uses an allowlist (Clean, or Marked with allowMarked = true)
    /// and refuses to overwrite the opened input file (inputPath or outcome.SourcePath).
    /// Returns "" on success, or a human-readable error message.
    /// </summary>
    public static string Save(RepairOutcome outcome, string outputPath, bool allowMarked = false, string? inputPath = null)
    {
        ArgumentNullException.ThrowIfNull(outcome);
        if (string.IsNullOrWhiteSpace(outputPath))
            return "No output path provided.";
        if (!Path.GetExtension(outputPath).Equals(".3mf", StringComparison.OrdinalIgnoreCase))
            return "Only .3mf output is supported.";
        if (outcome.ResultMesh == null || outcome.ResultMesh.TriangleCount == 0)
            return "There is no repaired mesh to save.";

        // Allowlist: only Clean, or Marked when explicitly confirmed. Unknown enum values are refused.
        bool allowed = outcome.Verdict == VerdictKind.Clean
            || (outcome.Verdict == VerdictKind.Marked && allowMarked);
        if (!allowed)
        {
            return outcome.Verdict == VerdictKind.Marked
                ? "Result is marked with warnings and saving marked results requires explicit confirmation."
                : $"Cannot save a {outcome.Verdict} result as verified output.";
        }

        string full;
        string dir;
        string temporary;
        try
        {
            full = Path.GetFullPath(outputPath);
            string? effectiveInput = !string.IsNullOrWhiteSpace(inputPath) ? inputPath : outcome.SourcePath;
            if (!string.IsNullOrWhiteSpace(effectiveInput) && IsSameFilePath(effectiveInput, full))
                return "Refusing to overwrite the opened input file. Choose a different output path.";

            dir = Path.GetDirectoryName(full) ?? ".";
            Directory.CreateDirectory(dir);
            temporary = Path.Combine(dir, $".{Path.GetFileNameWithoutExtension(full)}-{Guid.NewGuid():N}.3mf");
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
            return $"The .3mf file could not be written: {ex.Message}";
        }

        try
        {
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteBinary = true;
            IOWriteResult written = StandardMeshWriter.WriteFile(temporary, [new WriteMesh(outcome.ResultMesh)], options);
            if (written.code != IOCode.Ok)
                return $"The .3mf file could not be written: {written.message}";

            LoadResult back = RepairPipeline.LoadMesh(temporary);
            if (!back.Ok || back.Mesh == null)
                return $"The written .3mf file could not be read back: {back.Error}";

            string notClean = MeshRobustRepair.NotCleanReason(back.Mesh, checkSelfIntersections: true);
            if (notClean.Length > 0)
                return $"The saved .3mf file did not verify clean after read-back: {notClean}.";

            File.Move(temporary, full, overwrite: true);
            return "";
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
            return $"The .3mf file could not be written: {ex.Message}";
        }
        finally
        {
            try
            {
                if (File.Exists(temporary))
                    File.Delete(temporary);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
            }
        }
    }

    private static bool IsSameFilePath(string a, string b)
    {
        string fullA = ResolvePath(a);
        string fullB = ResolvePath(b);
        return string.Equals(fullA, fullB, StringComparison.OrdinalIgnoreCase);
    }

    private static string ResolvePath(string path)
    {
        string full = Path.GetFullPath(path);
        try
        {
            FileSystemInfo? target = File.ResolveLinkTarget(full, returnFinalTarget: true);
            if (target != null)
                return Path.GetFullPath(target.FullName);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
        }
        return full;
    }
}
