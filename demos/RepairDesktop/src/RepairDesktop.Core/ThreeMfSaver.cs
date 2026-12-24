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
    /// Writes outcome.ResultMesh to outputPath (.3mf only). Refuses refused/cancelled/error/empty outcomes.
    /// Returns "" on success, or a human-readable error message.
    /// </summary>
    public static string Save(RepairOutcome outcome, string outputPath, bool allowMarked = false)
    {
        ArgumentNullException.ThrowIfNull(outcome);
        if (string.IsNullOrWhiteSpace(outputPath))
            return "No output path provided.";
        if (!Path.GetExtension(outputPath).Equals(".3mf", StringComparison.OrdinalIgnoreCase))
            return "Only .3mf output is supported.";
        if (outcome.ResultMesh == null || outcome.ResultMesh.TriangleCount == 0)
            return "There is no repaired mesh to save.";
        if (outcome.Verdict is VerdictKind.Refused or VerdictKind.Cancelled or VerdictKind.Error)
            return $"Cannot save a {outcome.Verdict.ToString().ToLowerInvariant()} result as good output.";
        if (outcome.Verdict == VerdictKind.Marked && !allowMarked)
            return "Result is marked with warnings and saving marked results requires explicit confirmation.";

        string full;
        string dir;
        string temporary;
        try
        {
            full = Path.GetFullPath(outputPath);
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
}
