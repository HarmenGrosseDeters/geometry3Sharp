// The comparison with Valque and Lazard 2025 (CGF 44(5), "Resolving self-intersections in 3D meshes while preserving floating-point
// coordinates"; docs/sources/exact-arithmetic-and-booleans.md): MeshRobustRepair on one self-intersecting Thingi10K model
// (thingi-pairs/selfint_models.csv, the metadata's 4524), with SafeRounding off or on. One case per process (the driver
// data/certify_thingi.py runs each with a timeout); the output is one JSON row on stdout. No mesh and no derived mesh is written.
//
//   rounding-thingi <mesh> off|on
//
// The row: the input's triangles and diagonal; Apply()'s value, the stage that made the result (ResultPath) and its reason;
// MeshRobustRepair.NotCleanReason of the result with the self-intersection check, computed here apart from the repair (the verdict:
// "clean" when it is empty); the exact resolve's reason and rounds; the rounding repairs of the last resolve round (the resolve's
// and the one after SeparateTouchingVertices): clean, the defects left, the largest drift (absolute and over the input's
// diagonal, both from the repair's working frame back to the input's units), the triangles removed; the milliseconds of the whole Apply() and of all its phases and sub-phases. The rounding has no clock of its own
// here: the exact resolve's time with SafeRounding on less the time with it off bounds its cost (the summary of the driver).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using BoolCmp;
using g3;
using gs;

static class RoundingThingi
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;

    public static int Run(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length < 2 || args.Length > 3 || (args[1] != "off" && args[1] != "on")
            || (args.Length == 3 && args[2] != "localized-replay")) {
            Console.Error.WriteLine("usage: rounding-thingi <mesh> off|on [localized-replay]");
            return 1;
        }
        bool on = args[1] == "on";
        bool localizedReplay = args.Length == 3 && args[2] == "localized-replay";
        WindingContouring.UseLocalizedReplay = localizedReplay;
        MeshRobustRepair.UseLocalizedReplay = localizedReplay;
        var row = new Dictionary<string, object> { ["kind"] = "rounding", ["id"] = Path.GetFileNameWithoutExtension(args[0]), ["mode"] = args[1] };
        if (localizedReplay) row["localized_replay"] = true;
        DMesh3 mesh = Program.Load(args[0]);
        if (mesh == null) { row["verdict"] = "error"; row["message"] = "load failed"; Emit(row); return 0; }
        row["tris_in"] = mesh.TriangleCount;
        // (the diagonal of the triangles: Apply() drops unused vertices first)
        double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        row["diag"] = diag;
        var repair = new MeshRobustRepair(mesh) { SafeRounding = on };
        var sw = Stopwatch.StartNew();
        bool ok;
        try {
            ok = repair.Apply();
        } catch (Exception e) {
            row["verdict"] = "exception";
            row["message"] = e.GetType().Name + ": " + e.Message;
            row["total_ms"] = sw.ElapsedMilliseconds;
            Emit(row);
            return 0;
        }
        row["total_ms"] = sw.ElapsedMilliseconds;
        row["apply"] = ok;
        row["path"] = repair.ResultPath.ToString();
        row["reason"] = repair.ResultReason;
        row["exact_reason"] = repair.ExactResolveReason;
        row["exact_rounds"] = repair.ExactResolveRoundsUsed;
        // (every phase, the sub-phases too: solidify.check, solidify.finish and the wrap's are top-level phases with a dotted name,
        // the driver's summary tells them apart)
        foreach (var kv in repair.PhaseMilliseconds)
            row["ms_" + kv.Key.Replace('.', '_')] = kv.Value;
        // (the rounding repairs' lengths stay in the repair's working frame, scaled by a power of two to an extent in [1, 2): back to the
        // caller's units by the frame scale, exactly)
        double frame = repair.LastFrameScale;
        row["frame_scale"] = frame;
        Rounding(row, "resolve", repair.ExactResolveRounding, diag, frame);
        Rounding(row, "separated", repair.SeparatedRounding, diag, frame);
        DMesh3 result = repair.Mesh;
        row["tris_out"] = result?.TriangleCount ?? 0;
        // (the verdict is computed here, with the self-intersection check, not taken from the repair's own reason)
        string notClean = result == null || result.TriangleCount == 0 ? "empty" : MeshRobustRepair.NotCleanReason(result, true);
        row["not_clean"] = notClean;
        row["verdict"] = !ok ? "failed" : notClean == "" ? "clean" : "not clean";
        Emit(row);
        return 0;
    }

    static void Rounding(Dictionary<string, object> row, string name, MeshRoundingRepair r, double diag, double frame)
    {
        if (r == null)
            return;
        row[name + "_clean"] = r.IsClean;
        row[name + "_intersections"] = r.RemainingIntersections;
        row[name + "_degenerate"] = r.RemainingDegenerate;
        row[name + "_contacts"] = r.RemainingFalseContacts;
        double drift = r.MaxDrift / frame;            // (in the caller's units)
        row[name + "_drift"] = drift;
        row[name + "_drift_rel"] = diag > 0 ? drift / diag : double.NaN;
        row[name + "_removed_tris"] = r.RemovedTriangles;
        row[name + "_limit"] = r.EvaluationLimitReached;
    }

    static void Emit(Dictionary<string, object> row)
    {
        // (NaN and infinities as strings: JSON has no literal for them)
        var o = row.ToDictionary(kv => kv.Key, kv => kv.Value is double d && (double.IsNaN(d) || double.IsInfinity(d)) ? (object)d.ToString(ci) : kv.Value);
        Console.WriteLine(JsonSerializer.Serialize(o));
    }
}
