// MeshMiteredOffset on real solids (Thingi10K), judged by MiteredOffsetOracle. One process = one case
// (mesh, mode, distance as a fraction of the bounding box diagonal); the case prints exactly one JSON row. The row holds ids,
// sizes, verdicts and counts, never a coordinate or a mesh. The driver is thingi_offset.py (README.md).
//
//   MeshMiteredOffsetThingi <mesh> <Outward|Inward> <fraction> [miter_limit]
//
// verdict: ok (Success, clean, oracle passed), empty (an Inward inset that consumed the solid: Compute() true, no result),
// oracle-fail (Success but the oracle found a violation), not-clean (Success but the result is not a clean closed solid),
// refused (a status other than Success/Empty: the status name is in "status"), error (an exception), load-failed.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;
using gs;
using geometry3Sharp.Tests;

static class Program
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length < 3) {
            Console.Error.WriteLine("usage: MeshMiteredOffsetThingi <mesh> <Outward|Inward> <fraction> [miter_limit]");
            return 1;
        }
        string id = Path.GetFileNameWithoutExtension(args[0]);
        if (!Enum.TryParse(args[1], out MeshMiteredOffset.OffsetModes mode) || mode == MeshMiteredOffset.OffsetModes.DoubleSided) {
            Console.Error.WriteLine("mode must be Outward or Inward");
            return 1;
        }
        double frac = double.Parse(args[2], ci);
        double miter = args.Length > 3 ? double.Parse(args[3], ci) : 4.0;
        var row = new Dictionary<string, object> { ["id"] = id, ["mode"] = mode.ToString(), ["fraction"] = frac, ["miter_limit"] = miter };

        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        double diag = mesh.CachedBounds.DiagonalLength;
        double d = frac * diag;
        row["tris"] = mesh.TriangleCount;
        row["distance"] = d;
        try {
            var sw = Stopwatch.StartNew();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter,
                SafeRounding = true, SimplifyFlatRegions = true
            };
            bool ok = op.Compute();
            row["ms"] = sw.ElapsedMilliseconds;
            row["status"] = op.Status.ToString();
            if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) { Emit(row, "empty"); return 0; }
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success || op.Result == null) {
                row["error"] = Head(op.Error);
                Emit(row, "refused");
                return 0;
            }
            DMesh3 res = op.Result;
            row["res_tris"] = res.TriangleCount;
            // the same checks as the oracle tests (AssertCleanSolid)
            string notClean = !res.IsClosed() ? "not closed"
                : !Invariance.AllFinite(res) ? "non-finite"
                : MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
            if (!string.IsNullOrEmpty(notClean)) { row["not_clean"] = Head(notClean); Emit(row, "not-clean"); return 0; }
            var rep = MiteredOffsetOracle.CheckSampledContainment(mesh, res, mode, d, miter);
            row["samples"] = rep.SamplesChecked;
            row["surface_samples"] = rep.SurfaceSamplesChecked;
            row["inside_violations"] = rep.MustBeInsideViolations;
            row["outside_violations"] = rep.MustBeOutsideViolations;
            row["distance_violations"] = rep.SurfaceDistanceViolations;
            row["min_surface_dist_over_d"] = rep.MinObservedSurfaceDist / d;
            row["max_surface_dist_over_d"] = rep.MaxObservedSurfaceDist / d;
            if (!rep.Passed) { row["oracle"] = Head(rep.FailureSummary); Emit(row, "oracle-fail"); return 0; }
            Emit(row, "ok");
        }
        catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit(row, "error");
        }
        return 0;
    }

    // the first line of a message, numbers masked so that the failure classes group (a class is the text without digits)
    static string Head(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        int nl = s.IndexOfAny(new[] { '\r', '\n' });
        if (nl >= 0) s = s.Substring(0, nl);
        return s.Length > 160 ? s.Substring(0, 160) : s;
    }

    static void Emit(Dictionary<string, object> row, string verdict)
    {
        row["verdict"] = verdict;
        Console.WriteLine(JsonSerializer.Serialize(row));
        Console.Out.Flush();
    }

    static DMesh3 Load(string file)
    {
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
        DMesh3 a = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
        return a;
    }
}
