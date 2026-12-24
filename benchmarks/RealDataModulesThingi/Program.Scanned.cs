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
        bool siChecked = mesh.TriangleCount <= SelfIntersectionCheckCap;
        row["si_checked"] = siChecked;      // (false: defects_in has no self-intersection flag; the GSO run of #2729 had 12 inputs of 65k to 101k triangles that the hole fill module found self-intersecting)
        row["defects_in"] = MeshRobustRepair.DescribeDefects(MeshRobustRepair.FindDefects(mesh, siChecked));
        row["boundary_edges_in"] = mesh.BoundaryEdgeIndices().Count();
        foreach (int vid in mesh.VertexIndices()) {
            Vector3d v = mesh.GetVertex(vid);
            if (double.IsNaN(v.x + v.y + v.z) || double.IsInfinity(v.x + v.y + v.z)) { refused = "input has non-finite coordinates"; skipped = true; return; }   // (a status of the input, not a repair defect)
        }
        var repair = new MeshRobustRepair(new DMesh3(mesh)) { MeasureFilledSpace = true };     // (#3733, this branch only)
        var sw = Stopwatch.StartNew();
        bool ok = repair.Apply();
        double s = sw.Elapsed.TotalSeconds;
        row["apply"] = ok; row["apply_s"] = s;
        row["path"] = repair.ResultPath.ToString();
        row["reason"] = Head(repair.ResultReason);
        row["exact_reason"] = Head(repair.ExactResolveReason);
        row["used_input"] = repair.UsedInput;
        row["repair_iou"] = repair.RepairVolumeIoU;
        row["filled_space"] = double.IsNaN(repair.FilledSpaceShare) ? -1 : repair.FilledSpaceShare; row["losses"] = repair.ResultLosses.ToString();
        // (#3759, this branch only: the same repair with the wrap where the grid filled a space, for every such result and for one file in ten else, where nothing may change)
        bool asked = ok && repair.ResultPath == MeshRobustRepair.ResultPaths.Solidify && repair.FilledSpaceShare > MeshRobustRepair.FilledSpaceLimit;
        row["asked"] = asked;
        if (asked || mesh.TriangleCount % 10 == 0) {
            var cured = new MeshRobustRepair(new DMesh3(mesh)) { MeasureFilledSpace = true, WrapInput = MeshRobustRepair.InputWraps.GridFilledSpaces };
            var sw2 = Stopwatch.StartNew();
            bool okCured = cured.Apply();
            row["c_s"] = sw2.Elapsed.TotalSeconds; row["c_apply"] = okCured; row["c_why"] = cured.InputWrapReason; row["c_path"] = cured.ResultPath.ToString(); row["c_losses"] = cured.ResultLosses.ToString();
            row["c_filled"] = double.IsNaN(cured.FilledSpaceShare) ? -1 : cured.FilledSpaceShare; row["c_lost"] = double.IsNaN(cured.LostSurfaceShare) ? -1 : cured.LostSurfaceShare; row["lost"] = double.IsNaN(repair.LostSurfaceShare) ? -1 : repair.LostSurfaceShare;
            row["c_tris"] = cured.Mesh.TriangleCount; row["c_same"] = okCured == ok && SameMeshBits(repair.Mesh, cured.Mesh);
            string bad = okCured ? MeshRobustRepair.NotCleanReason(cured.Mesh, true) : ""; row["c_not_clean"] = Head(bad);
            foreach (string k in new[] { "surface.wrap", "surface.simplify", "surface.reports" }) if (cured.PhaseMilliseconds.TryGetValue(k, out long ms)) row["c_ms_" + k.Substring(8)] = ms;
        }
        foreach (var kv in repair.PhaseMilliseconds) row["ms_" + kv.Key.Replace('.', '_')] = kv.Value;
        DMesh3 result = repair.Mesh;
        row["tris_out"] = result?.TriangleCount ?? 0;
        if (s > 20) Defect("apply_over_20s", s);
        if (!ok) { refused = string.IsNullOrEmpty(repair.ResultReason) ? "apply false" : repair.ResultReason; return; }
        if (result == null || result.TriangleCount == 0) { Defect("result_empty", 1); return; }
        string notClean = MeshRobustRepair.NotCleanReason(result, true);
        if (!string.IsNullOrEmpty(notClean)) { row["not_clean"] = Head(notClean); Defect("apply_true_not_clean", 1); }
        row["vol_out"] = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
    }

    static bool SameMeshBits(DMesh3 a, DMesh3 b)
    {
        if (a.TriangleCount != b.TriangleCount || a.VertexCount != b.VertexCount || a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) return false;
        foreach (int v in a.VertexIndices()) if (!b.IsVertex(v) || a.GetVertex(v) != b.GetVertex(v)) return false;
        foreach (int t in a.TriangleIndices()) if (!b.IsTriangle(t) || a.GetTriangle(t) != b.GetTriangle(t)) return false;
        return true;
    }
}
