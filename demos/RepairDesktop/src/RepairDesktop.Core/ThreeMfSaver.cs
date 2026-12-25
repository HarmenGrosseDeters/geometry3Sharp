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
    /// Writes outcome.ResultMesh to outputPath (.3mf only). Uses an allowlist (Clean, or Marked with allowMarked = true),
    /// never overwrites the opened input file (even with overwrite = true, including through linked folders or
    /// FileShare.Read locking on Windows), and refuses to replace any other existing file unless overwrite = true.
    /// Returns "" on success, or a human-readable error message.
    /// </summary>
    public static string Save(
        RepairOutcome outcome,
        string outputPath,
        bool allowMarked = false,
        string? inputPath = null,
        bool overwrite = false)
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
        string? effectiveInput;
        string dir;
        string temporary;
        try
        {
            full = Path.GetFullPath(outputPath);
            effectiveInput = !string.IsNullOrWhiteSpace(inputPath) ? inputPath : outcome.SourcePath;
            if (!string.IsNullOrWhiteSpace(effectiveInput) && IsSameFilePath(effectiveInput, full))
                return "Refusing to overwrite the opened input file. Choose a different output path.";
            if (!overwrite && File.Exists(full))
                return "Refusing to overwrite an existing file. Pass --overwrite (or choose another path) to replace it.";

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

            // Hold the opened input file with FileShare.Read during the move so Windows also refuses
            // replacing it through junctions, subst drives, or network paths pointing to the same file.
            using FileStream? inputLock = TryLockInputForRead(effectiveInput);
            if (!overwrite && File.Exists(full))
                return "Refusing to overwrite an existing file. Pass --overwrite (or choose another path) to replace it.";

            File.Move(temporary, full, overwrite: overwrite);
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

    internal static bool IsSameFilePath(string a, string b)
    {
        string fullA = ResolveRealPath(a);
        string fullB = ResolveRealPath(b);
        return string.Equals(fullA, fullB, StringComparison.OrdinalIgnoreCase);
    }

    // Resolves symlinks on every directory and file segment from the root downward
    // (handles linked parent folders, e.g. alias/part.3mf -> real/part.3mf, chained links,
    // file symlinks, and non-existent target files inside linked folders).
    internal static string ResolveRealPath(string path)
    {
        string current = Path.GetFullPath(path);
        const int MaxHops = 32;
        for (int hop = 0; hop < MaxHops; hop++)
        {
            string? root = Path.GetPathRoot(current);
            if (string.IsNullOrEmpty(root))
                return current;

            string rel = current.Substring(root.Length);
            string[] parts = rel.Split(
                [Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar],
                StringSplitOptions.RemoveEmptyEntries);

            string built = root;
            bool changed = false;
            for (int i = 0; i < parts.Length; i++)
            {
                built = Path.Combine(built, parts[i]);
                FileSystemInfo? target = TryResolveLink(built);
                if (target != null)
                {
                    string next = Path.GetFullPath(target.FullName);
                    for (int j = i + 1; j < parts.Length; j++)
                        next = Path.Combine(next, parts[j]);
                    if (!string.Equals(next, current, StringComparison.Ordinal))
                    {
                        current = next;
                        changed = true;
                        break;
                    }
                }
            }
            if (!changed)
                return built;
        }
        return current;
    }

    private static FileSystemInfo? TryResolveLink(string path)
    {
        try
        {
            if (File.Exists(path))
                return File.ResolveLinkTarget(path, returnFinalTarget: true);
            if (Directory.Exists(path))
                return Directory.ResolveLinkTarget(path, returnFinalTarget: true);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
        }
        return null;
    }

    private static FileStream? TryLockInputForRead(string? inputPath)
    {
        if (string.IsNullOrWhiteSpace(inputPath))
            return null;
        try
        {
            string resolved = ResolveRealPath(inputPath);
            if (!File.Exists(resolved))
                return null;
            return new FileStream(resolved, FileMode.Open, FileAccess.Read, FileShare.Read);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }
}
