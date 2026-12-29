using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;

namespace PrintPrep.Core.Pipeline;

/// <summary>
/// The command `compare` of the comparison with other tools (tools/compare_tools.py): the same input and the same judge for every tool.
/// `input` writes a model as our reader takes it, for the judge; `run` makes one of our results from the model itself; `judge` judges any result.
/// The time of `run` is reading, the work and writing an STL, the same span as for the other tools.
/// </summary>
public static class CompareCommand
{
    public const string Usage = "Usage: compare input <model> <input.obj> | compare run repair|wrap|prepare <model> <result.obj> | compare judge <input.obj> <result.obj>";

    /// <summary>What a judge row says: "" printable; "too_thin" clean and the right shape; "hidden_lost" clean, and only surface hidden inside is gone; "flat_side" printable but for one flat side that the file lacks (FlatCap).</summary>
    public sealed record Verdict(string Reason, string NotClean, int Triangles, double Kept, double KeptFine, double VisibleKept, double NearInput, double ThinArea);

    public static int Run(string[] args, TextWriter output, TextWriter error)
    {
        switch (args)
        {
            case ["input", var model, var to]:
                Write(Read(model), to);
                return 0;
            case ["run", ("repair" or "wrap" or "prepare" or "wrapmark" or "wrapdefault") and var way, var from, var to]:
                // once, compiling the code included: the comparison's time limit is for one run, like the other tools
                (DMesh3? result, string note, double[]? place, double seconds, double work) = Timed(way, from, to + ".timed.stl");
                if (result != null) Write(result, to);      // every digit, for the judge; not timed
                double checking = LossMark.Last?.GetValueOrDefault("check_s") is double c ? c : 0;
                (seconds, work) = (seconds - checking, work - checking);
                output.WriteLine(JsonSerializer.Serialize(new { ok = result != null, note, place, seconds, work, mark = LossMark.Last }));
                return 0;
            case ["judge", var from, var to]:
                output.WriteLine(JsonSerializer.Serialize(Judge(Read(from), Read(to))));
                return 0;
            default:
                error.WriteLine(Usage);
                return 2;
        }
    }

    /// <summary>The unchanged limits of <see cref="PrintableCheck"/>, at the size of the input, and the strict reading of hidden surface for every tool alike.</summary>
    public static Verdict Judge(DMesh3 input, DMesh3 result)
    {
        double mmPerUnit = WrapCorrection.Unit(input, 0);
        PrintableCheck.Result r = PrintableCheck.Judge(input, result, mmPerUnit: mmPerUnit);
        string reason = r.Reason;
        if (reason is "shape_lost" or "detail_lost" && WrapCorrection.OnlyHiddenIsLost(input, result, r, mmPerUnit)) reason = "hidden_lost";
        if (FlatCap.IsAllThatIsWrong(input, result, r)) reason = "flat_side";
        // (#3248, comment 7981972918: the surface can be all there and the solid empty)
        if (reason is "" or "hidden_lost" && LostVolume.Measure(input, result) is { Verdict: not "kept" } lost) reason = lost.Verdict;
        return new Verdict(reason, reason == "not_clean" ? MeshCleanlinessOracle.Check(result).Reason : "", result.TriangleCount, Number(r.InputKept), Number(r.InputKeptFine), Number(r.VisibleKept), Number(r.ResultNearInput), Number(r.ThinArea));
    }

    private static double Number(double v) => double.IsFinite(v) ? v : -1;   // (JSON has no NaN)

    // Place: where the model is in the part, scale and move; null if it was not moved. Seconds: with reading and writing; Work: without
    private static (DMesh3? Result, string Note, double[]? Place, double Seconds, double Work) Timed(string way, string from, string stl)
    {
        var sw = Stopwatch.StartNew();
        DMesh3 input = Read(from);
        double read = sw.Elapsed.TotalSeconds;
        (DMesh3? result, string note, double[]? place) = way switch
        {
            "repair" => RepairPipeline.Repair(input) is { Applied: true } r ? (r.Mesh, r.ResultPath.ToString(), null) : (null, "refused", null),
            "prepare" => PartPreparation.Prepare(input, openShells: false) is var p ? (p.Part, p.Message, [p.Scale, p.Moved.x, p.Moved.y, p.Moved.z]) : default,
            "wrapmark" => LossMark.Wrap(input, plainDefaults: false),
            "wrapdefault" => LossMark.Wrap(input, plainDefaults: true),
            _ => Wrap(input)
        };
        double worked = sw.Elapsed.TotalSeconds;
        if (result != null) StandardMeshWriter.WriteFile(stl, [new WriteMesh(result)], new WriteOptions { bWriteBinary = true });
        return (result, note, place, sw.Elapsed.TotalSeconds, worked - read);
    }

    private static (DMesh3?, string, double[]?) Wrap(DMesh3 input)
    {
        double unit = 1 / WrapCorrection.Unit(input, 0);
        var wrap = new MeshAlphaWrap(input) { Alpha = WrapCorrection.CoarseDetailMm * unit, Offset = WrapCorrection.DistanceMm * unit };
        return wrap.Compute() && wrap.Status == MeshAlphaWrap.WrapStatus.Success ? (wrap.Result, "", null) : (null, wrap.Status.ToString(), null);
    }

    private static DMesh3 Read(string path) =>
        RepairPipeline.LoadMesh(path) is { Ok: true, Mesh: { } mesh } ? mesh : throw new IOException("not readable");

    // every digit, so that no tool's result is changed by the file
    private static void Write(DMesh3 mesh, string path)
    {
        using var w = new StreamWriter(path);
        var at = new Dictionary<int, int>();
        foreach (int v in mesh.VertexIndices())
        {
            Vector3d p = mesh.GetVertex(v);
            w.WriteLine(string.Create(CultureInfo.InvariantCulture, $"v {p.x:R} {p.y:R} {p.z:R}"));
            at[v] = at.Count + 1;
        }
        foreach (Index3i t in mesh.Triangles()) w.WriteLine($"f {at[t.a]} {at[t.b]} {at[t.c]}");
    }
}
