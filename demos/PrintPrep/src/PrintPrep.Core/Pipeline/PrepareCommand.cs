using System.Globalization;
using g3;
using PrintPrep.Core.Checks;

namespace PrintPrep.Core.Pipeline;

/// <summary>The command `prepare`: reads a model, prepares it (<see cref="PartPreparation"/>) and writes the part. Exit codes: 0 written, 1 nothing written, 2 wrong usage.</summary>
public static class PrepareCommand
{
    public const string Usage = "Usage: prepare <model file> --out <part.3mf or part.stl> [--size <largest extent in mm, 5 to 300>] [--open-shells]";

    /// <summary>args: what follows the word "prepare".</summary>
    public static int Run(string[] args, TextWriter output, TextWriter error)
    {
        int Fail(int code, string message)
        {
            error.WriteLine(message);
            return code;
        }

        string? model = null, outPath = null;
        double size = 0;
        bool openShells = false;
        for (int i = 0; i < args.Length; i++)
        {
            string? value = i + 1 < args.Length ? args[i + 1] : null;
            switch (args[i])
            {
                case "--out" when outPath == null && value != null && Path.GetExtension(value).ToLowerInvariant() is ".3mf" or ".stl":
                    outPath = value;
                    i++;
                    break;
                case "--size" when size == 0 && double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out size)
                        && size >= PrintableCheck.MinSizeMm && size <= PrintableCheck.MaxSizeMm:
                    i++;
                    break;
                case "--open-shells" when !openShells:
                    openShells = true;
                    break;
                case var file when model == null && !file.StartsWith('-'):
                    model = file;
                    break;
                default:
                    return Fail(2, $"Not understood: {args[i]}\n{Usage}");
            }
        }
        if (model == null || outPath == null) return Fail(2, Usage);
        if (SameFile(model, outPath)) return Fail(2, "The file for --out is the model itself or a copy of it. Choose another one.");

        LoadResult load = RepairPipeline.LoadMesh(model);
        if (!load.Ok || load.Mesh == null) return Fail(1, $"The file could not be read: {load.Error}");
        PartPreparation.Result r = PartPreparation.Prepare(load.Mesh, size, openShells);
        if (!r.Printable) return Fail(1, $"Not printable, nothing written. {r.Message}");
        if (Write(r.Part!, outPath) is { Length: > 0 } problem) return Fail(1, problem);
        AxisAlignedBox3d b = r.Part!.GetBounds();
        output.WriteLine(FormattableString.Invariant($"Printable: {b.Width:0.##} x {b.Height:0.##} x {b.Depth:0.##} mm, {r.Part.TriangleCount} triangles, written to {outPath}. {r.Message}"));
        return 0;
    }

    /// <summary>
    /// Writes the part in mm, or says why not and leaves what was at the path as it was: the file is written beside it, read back and checked
    /// (STL rounds the coordinates, which can flatten triangles), and only then moved there.
    /// </summary>
    public static string Write(DMesh3 part, string path)
    {
        string full = Path.GetFullPath(path), extension = Path.GetExtension(full);
        string temporary = Path.Combine(Path.GetDirectoryName(full)!, $".{Path.GetFileNameWithoutExtension(full)}-{Guid.NewGuid():N}{extension}");
        try
        {
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteBinary = true;
            IOWriteResult written = StandardMeshWriter.WriteFile(temporary, [new WriteMesh(part)], options);
            if (written.code != IOCode.Ok) return $"The part could not be written: {written.message}";
            LoadResult back = RepairPipeline.LoadMesh(temporary);
            if (!back.Ok || back.Mesh == null) return "The part could not be written completely.";
            if (!PrintableCheck.Judge(part, back.Mesh, mmPerUnit: 1).Printable)
                return $"The part is printable, but not any more as it is stored in {extension}." + (extension.Equals(".stl", StringComparison.OrdinalIgnoreCase) ? " Write a .3mf file instead." : "");
            File.Move(temporary, full, overwrite: true);
            return "";
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return $"The part could not be written: {e.Message}";
        }
        finally
        {
            try { File.Delete(temporary); }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException) { }
        }
    }

    // By content: a link to the model, or a folder on the way that is one, is found without resolving any path.
    private static bool SameFile(string a, string b)
    {
        if (string.Equals(Path.GetFullPath(a), Path.GetFullPath(b), StringComparison.OrdinalIgnoreCase)) return true;
        return File.Exists(a) && File.Exists(b) && File.ReadAllBytes(a).AsSpan().SequenceEqual(File.ReadAllBytes(b));
    }
}
