// Real-data check of the repair on inputs that are not clean (Objaverse scenes, scanned objects): MeshRobustRepair with its defaults, as the library's users call it.
// Same conventions as Program.cs (one case per process, one JSON row, defect classes, no geometry). The verdict is "ok" (applied, result clean), "refused" (Apply() is false:
// the library's own account in ResultReason, a status and not a defect, but counted) or "defects": a class per violated oracle:
//   apply_true_not_clean   Apply() is true although NotCleanReason of the result is not empty (a silent success)
//   apply_over_20s         the repair took more than 20 s (CLAUDE.md: a potential defect on one input); the value is the seconds
//   result_empty           Apply() is true with an empty result
// The row also holds what the input looked like (the defect flags of FindDefects, parts) and how the repair ended (path, reasons, UsedInput, phases), plus the volume of the
// result for the canary (a procedural union with a known volume, checked by the summary).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    const int SelfIntersectionCheckCap = 250000;   // (triangles: the input's self-intersection flag costs seconds up to here)


    static void RepairModule(DMesh3 mesh, double diag, ulong seed)
    {
        bool siChecked = mesh.TriangleCount == 24;
        row["si_checked"] = siChecked;      // (false: defects_in has no self-intersection flag; the GSO run of #2729 had 12 inputs of 65k to 101k triangles that the hole fill module found self-intersecting)
        row["defects_in"] = MeshRobustRepair.DescribeDefects(MeshRobustRepair.FindDefects(mesh, siChecked));
        row["boundary_edges_in"] = mesh.BoundaryEdgeIndices().Count();
        foreach (int vid in mesh.VertexIndices()) {
            Vector3d v = mesh.GetVertex(vid);
            if (double.IsNaN(v.x + v.y + v.z) || double.IsInfinity(v.x + v.y + v.z)) { refused = "input has non-finite coordinates"; skipped = true; return; }   // (a status of the input, not a repair defect)
        }
        var repair = new MeshRobustRepair(new DMesh3(mesh));
        var sw = Stopwatch.StartNew();
        bool ok = repair.Apply();
        double s = sw.Elapsed.TotalSeconds;
        row["apply"] = ok; row["apply_s"] = s;
        row["path"] = repair.ResultPath.ToString();
        row["reason"] = Head(repair.ResultReason);
        row["exact_reason"] = Head(repair.ExactResolveReason);
        row["used_input"] = repair.UsedInput;
        row["repair_iou"] = repair.RepairVolumeIoU;
        foreach (var kv in repair.PhaseMilliseconds) row["ms_" + kv.Key.Replace('.', '_')] = kv.Value;
        DMesh3 result = repair.Mesh;
        row["tris_out"] = result?.TriangleCount ?? 0;
        row["dropped"] = repair.RepeatedTrianglesDropped; row["second_reading"] = repair.UsedFullReading; row["losses"] = repair.ResultLosses.ToString(); row["lost_share"] = repair.LostSurfaceShare;
        row["mb"] = Process.GetCurrentProcess().PeakWorkingSet64 >> 20;
        if (result != null) { row["hash"] = HashOf(result); ShapeJudge.Run(mesh, result, row); }
        int copies = MeshRobustRepair.ProbeSameWay(new DMesh3(mesh)), sharp = MeshPostRepairCleanup.ProbeSharp;
        row["same_way_copies"] = copies; row["sharp"] = sharp;
        if (copies + sharp > 0) {       // (else both are the same) before: copies kept, sharp edges flipped; then each fix alone
            Before("before", mesh, true, true);
            if (copies > 0 && sharp > 0) { Before("only_copies_fix", mesh, false, true); Before("only_sharp_fix", mesh, true, false); }
        }
        if (s > 20) Defect("apply_over_20s", s);
        if (!ok) { refused = string.IsNullOrEmpty(repair.ResultReason) ? "apply false" : repair.ResultReason; return; }
        if (result == null || result.TriangleCount == 0) { Defect("result_empty", 1); return; }
        string notClean = MeshRobustRepair.NotCleanReason(result, true);
        if (!string.IsNullOrEmpty(notClean)) { row["not_clean"] = Head(notClean); Defect("apply_true_not_clean", 1); }
        row["vol_out"] = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
    }

    static void Before(string name, DMesh3 mesh, bool keepCopies, bool flipSharp)
    {
        MeshRobustRepair.KeepRepeatsForTests = keepCopies; MeshPostRepairCleanup.ProbeFlipSharp = flipSharp;
        var r = new MeshRobustRepair(new DMesh3(mesh)); var o = new Dictionary<string, object>();
        o["apply"] = r.Apply(); o["path"] = r.ResultPath.ToString(); o["reason"] = Head(r.ResultReason); o["losses"] = r.ResultLosses.ToString(); o["lost_share"] = r.LostSurfaceShare; o["hash"] = HashOf(r.Mesh);
        ShapeJudge.Run(mesh, r.Mesh, o);
        foreach (var kv in o) row[name + "." + kv.Key] = kv.Value;
    }

    static string HashOf(DMesh3 m)
    {
        using var h = System.Security.Cryptography.SHA256.Create();
        var ms = new System.IO.MemoryStream(); var w = new System.IO.BinaryWriter(ms);
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); }
        foreach (Index3i t in m.Triangles()) { w.Write(t.a); w.Write(t.b); w.Write(t.c); }
        w.Flush();
        return Convert.ToHexString(h.ComputeHash(ms.ToArray()))[..12];
    }
}
