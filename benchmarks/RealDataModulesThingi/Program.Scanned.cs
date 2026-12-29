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

    static ulong HashOf(DMesh3 m)
    {
        if (m == null) return 0;
        ulong h = 1469598103934665603;
        void A(ulong x) { h = (h ^ x) * 1099511628211; h ^= h >> 29; }
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); A((ulong)BitConverter.DoubleToInt64Bits(p.x)); A((ulong)BitConverter.DoubleToInt64Bits(p.y)); A((ulong)BitConverter.DoubleToInt64Bits(p.z)); }
        foreach (int t in m.TriangleIndices()) { Index3i q = m.GetTriangle(t); A((ulong)q.a); A((ulong)q.b); A((ulong)q.c); }
        return h;
    }

    // run branch of #4548 (never merged): the union of the file as given with a turned copy, with the boundary trees of before ("old") and with groups of loops ("new"),
    // and once with every traced piece checked against the full sum. Same bits, no mismatch, the times.
    static ulong OpenUnion(DMesh3 a, DMesh3 b, bool old, bool verify, string tag, bool trees = true)
    {
        ExactMeshBoolean.AntipodalTree.OldTrees = old;
        var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, AntipodalTheta = old ? 0.25 : 0.35, VerifyTracedOpenWinding = verify, AntipodalHierarchical = trees };
        var sw = Stopwatch.StartNew();
        op.Compute();
        if (tag == null) return 0;
        row["segments"] = op.OpenBoundarySegments == null ? "" : string.Join(",", op.OpenBoundarySegments);
        double ms = sw.Elapsed.TotalMilliseconds, cl = op.PhaseMilliseconds.TryGetValue("classification", out long c) ? c : 0;
        if (verify) { row["mismatches"] = op.TracedMismatches; if (op.TracedMismatches != 0) Defect("traced_mismatch", op.TracedMismatches); }
        else {
            row["ms_" + tag] = ms; row["class_" + tag] = cl; row["culled_" + tag] = op.OpenRegionCulled; row["evals_" + tag] = op.OpenRegionCullEvaluations; row["status_" + tag] = op.Status.ToString();
            foreach (string k in new[] { "antipodal_hierarchical", "antipodal_hierarchical_fallbacks" }) row[k.Replace("antipodal_hierarchical", "tree") + "_" + tag] = op.Counts.TryGetValue(k, out var n) ? n : 0;
        }
        return HashOf(op.Result) ^ (ulong)op.Status;
    }

    static void OpenCompare(DMesh3 mesh, double diag, ulong seed)
    {
        int open = mesh.BoundaryEdgeIndices().Count();
        row["boundary_edges_in"] = open;
        // (a random share of the files, and every file for which a boolean builds the boundary trees: 1,000 to 20,000 open edges after joining equal points)
        int welded = ExactMeshBoolean.BoundarySegments(mesh).Length / 2;
        bool trees = welded >= 1000 && welded < 20000;
        row["boundary_welded"] = welded; row["random_share"] = seed % 16 == 0;
        if (seed % 16 != 0 && trees == false) { skipped = true; return; }
        DMesh3 rot = new DMesh3(mesh);
        MeshTransforms.Rotate(rot, mesh.CachedBounds.Center, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
        MeshTransforms.Translate(rot, new Vector3d(0.1, 0.05, 0.02) * diag);
        // (compile both ways first, on 1,600 loose triangles)
        var small = new DMesh3();
        for (int i = 0; i < 1600; ++i) { var o = new Vector3d(i % 40, i / 40, 0.3 * (i % 3)); small.AppendTriangle(small.AppendVertex(o), small.AppendVertex(o + new Vector3d(0.8, 0.1, 0)), small.AppendVertex(o + new Vector3d(0.2, 0.7, 0.2))); }
        DMesh3 small2 = new DMesh3(small); MeshTransforms.Rotate(small2, new Vector3d(20, 20, 0), new Quaterniond(new Vector3d(1, 2, 3).Normalized, 7));
        for (int k = 0; k < 3; ++k) { OpenUnion(small, small2, true, false, null); OpenUnion(small, small2, false, false, null); }
        // (which of the two runs first alternates by file, so that neither has the warm last place in all of them)
        bool first = (seed >> 8) % 2 == 0;
        row["old_first"] = first;
        ulong x = OpenUnion(mesh, rot, first, false, first ? "old1" : "new1"), y = OpenUnion(mesh, rot, !first, false, first ? "new1" : "old1"), a = first ? x : y, b = first ? y : x;
        row["hash_old"] = a.ToString("x"); row["hash_new"] = b.ToString("x");
        if (a != b) Defect("result_differs", 1);
        if ((double)row["ms_old1"] < 40000) {
            if (OpenUnion(mesh, rot, !first, false, first ? "new2" : "old2") != y) Defect("not_repeatable", 1);
            if (OpenUnion(mesh, rot, first, false, first ? "old2" : "new2") != x) Defect("not_repeatable", 1);
        }
        // the reference: no trees at all
        ulong none = OpenUnion(mesh, rot, false, false, "none", false);
        row["hash_none"] = none.ToString("x");
        if (none != b) Defect("differs_from_no_trees", 1);
        if (OpenUnion(mesh, rot, false, true, "verify") != b) Defect("verify_differs", 1);
    }

    static void RepairModule(DMesh3 mesh, double diag, ulong seed)
    {
        if ((string)row["id"] != "canary-boxes") { OpenCompare(mesh, diag, seed); return; }
        bool siChecked = mesh.TriangleCount <= SelfIntersectionCheckCap;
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
        if (s > 20) Defect("apply_over_20s", s);
        if (!ok) { refused = string.IsNullOrEmpty(repair.ResultReason) ? "apply false" : repair.ResultReason; return; }
        if (result == null || result.TriangleCount == 0) { Defect("result_empty", 1); return; }
        string notClean = MeshRobustRepair.NotCleanReason(result, true);
        if (!string.IsNullOrEmpty(notClean)) { row["not_clean"] = Head(notClean); Defect("apply_true_not_clean", 1); }
        row["vol_out"] = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
    }
}
