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
        row["losses"] = repair.ResultLosses.ToString(); row["thick"] = double.IsNaN(repair.ThickenedSurfaceShare) ? -1 : repair.ThickenedSurfaceShare; row["closed_in"] = mesh.IsClosed(); row["clusters"] = repair.ClusterCount;
        if (ok && repair.Mesh != null && repair.Mesh.TriangleCount > 0) { var pl = Plates(mesh, repair.Mesh); row["plate"] = pl.plate; row["plate_no_solid"] = pl.noSolid; }     // (#3838, this branch only)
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

    // (#3838, this branch only) the share of the result's area that is plate thinner than 1 % of the diagonal, and of that the part whose middle lies in no solid of the input: a measure that looks from the result
    static (double plate, double noSolid) Plates(DMesh3 given, DMesh3 result)
    {
        var made = new DMeshAABBTree3(result, true); var from = new DMeshAABBTree3(Oriented(given), true); double diag = given.CachedBounds.DiagonalLength, all = 0, plate = 0, none = 0;
        int stride = Math.Max(1, result.TriangleCount / 20000), k = 0;
        from.FastWindingNumber(given.CachedBounds.Center);
        foreach (int t in result.TriangleIndices()) {
            if (k++ % stride != 0) continue;
            double a = result.GetTriArea(t); all += a; Vector3d n = result.GetTriNormal(t), c = result.GetTriCentroid(t);
            if (n.LengthSquared < 0.5) continue;
            var ray = new Ray3d(c - 1e-7 * diag * n, -n, true); int h = made.FindNearestHitTriangle(ray);
            if (h == DMesh3.InvalidID) continue;
            double d = MeshQueries.TriangleIntersection(result, h, ray).RayParameter;
            if (d > 0.01 * diag) continue;
            plate += a;
            if (Math.Max(Math.Abs(from.FastWindingNumber(c - 0.4 * d * n)), Math.Abs(from.FastWindingNumber(c - 0.6 * d * n))) < 0.75) none += a;
        }
        return all > 0 ? (plate / all, none / all) : (0, 0);
    }

    // (#3838, this branch only) corners joined by position, repeated triangles once, parts oriented: else the winding number of a file with mixed faces says nothing
    static DMesh3 Oriented(DMesh3 given)
    {
        var m = new DMesh3(); var at = new Dictionary<Vector3d, int>(); var known = new HashSet<(int, int, int)>();
        int V(Vector3d p) { if (!at.TryGetValue(p, out int v)) at[p] = v = m.AppendVertex(p); return v; }
        foreach (int t in given.TriangleIndices()) {
            Vector3d a = Vector3d.Zero, b = a, c = a; given.GetTriVertices(t, ref a, ref b, ref c);
            if (a == b || b == c || c == a) continue;
            int i = V(a), j = V(b), k = V(c); var s = new[] { i, j, k }; Array.Sort(s);
            if (!known.Add((s[0], s[1], s[2]))) continue;
            if (m.AppendTriangle(i, j, k) < 0) m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
        }
        new MeshRepairOrientation(m).OrientComponents();
        return m;
    }
}
