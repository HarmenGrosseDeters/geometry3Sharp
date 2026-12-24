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
        var repair = new MeshRobustRepair(new DMesh3(mesh)) { ResolveLostParts = true };     // (#3413, this branch only)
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
        // (PR 3677, this branch only: what the put-back of lost bodies did, against the repair without it)
        row["bodies_back"] = repair.BodiesPutBack; row["bodies_lost"] = repair.BodiesLost;
        if (repair.ResolvedOpenInput || repair.BodiesPutBack > 0) CompareLostParts(mesh, repair, ok);
        row["losses"] = repair.ResultLosses.ToString(); row["acted"] = repair.ResolvedOpenInput;
        row["tris_out"] = result?.TriangleCount ?? 0;
        if (s > 20) Defect("apply_over_20s", s);
        if (!ok) { refused = string.IsNullOrEmpty(repair.ResultReason) ? "apply false" : repair.ResultReason; return; }
        if (result == null || result.TriangleCount == 0) { Defect("result_empty", 1); return; }
        string notClean = MeshRobustRepair.NotCleanReason(result, true);
        if (!string.IsNullOrEmpty(notClean)) { row["not_clean"] = Head(notClean); Defect("apply_true_not_clean", 1); }
        row["vol_out"] = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
    }
    static void CompareLostParts(DMesh3 mesh, MeshRobustRepair on, bool okOn)
    {
        var off = new MeshRobustRepair(new DMesh3(mesh)) { ResolveLostParts = false };
        if (on.BodiesPutBack > 0)
            typeof(MeshRobustRepair).GetField("NoBodiesPutBack", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance).SetValue(off, true);
        var sw = Stopwatch.StartNew();
        bool okOff = off.Apply();
        row["off_ms"] = sw.ElapsedMilliseconds;
        Outputs("on_", on, okOn); Outputs("off_", off, okOff);
        if (!okOn || !okOff) return;
        // points at which the two results differ, by the winding number of the file as given: 0, at least 3/4 either way round, or between
        var tOn = new DMeshAABBTree3(on.Mesh, true); var tOff = new DMeshAABBTree3(off.Mesh, true); var tIn = new DMeshAABBTree3(mesh, true);
        AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(mesh);
        var rnd = new Random(3);
        int solid = 0; var onlyOn = new int[3]; var onlyOff = new int[3];
        for (int i = 0; i < 200000; ++i) {
            var p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
            bool a = tOn.FastWindingNumber(p) > 0.5, b = tOff.FastWindingNumber(p) > 0.5;
            if (a || b) ++solid;
            if (a == b) continue;
            double w = Math.Abs(tIn.FastWindingNumber(p));
            ++(a ? onlyOn : onlyOff)[w < 0.25 ? 0 : w > 0.75 ? 1 : 2];
        }
        row["solid_points"] = solid; row["only_on"] = string.Join(" ", onlyOn); row["only_off"] = string.Join(" ", onlyOff);
    }
    static void Outputs(string p, MeshRobustRepair r, bool ok)
    {
        row[p + "ok"] = ok; row[p + "path"] = r.ResultPath.ToString(); row[p + "reason"] = Head(r.ResultReason);
        row[p + "lost"] = r.LostSurfaceShare; row[p + "lost_open"] = r.LostOpenSurfaceShare; row[p + "losses"] = r.ResultLosses.ToString();
        row[p + "tris"] = r.Mesh?.TriangleCount ?? 0;
        row[p + "clean"] = r.Mesh != null && r.Mesh.TriangleCount > 0 && MeshRobustRepair.NotCleanReason(r.Mesh, true) == "";
    }
    static ulong Hash(DMesh3 m)
    {
        ulong h = 1469598103934665603;
        if (m == null) return h;
        foreach (int t in m.TriangleIndices()) {
            Index3i v = m.GetTriangle(t);
            for (int j = 0; j < 3; ++j) {
                Vector3d x = m.GetVertex(v[j]);
                foreach (double z in new[] { x.x, x.y, x.z }) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(z)) * 1099511628211;
            }
        }
        return h;
    }
}
