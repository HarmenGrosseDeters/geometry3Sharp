using System.Linq;
// Repair fidelity on real data: MeshRobustRepair on one self-intersecting Thingi10K model, then how far the result is from the input.
// One process = one case (mesh); one JSON row on stdout (ids, sizes, verdicts, ratios; never a coordinate or a mesh). The driver is
// thingi_fidelity.py (README.md).
//
//   RepairFidelityThingi <mesh> [on|off] [budget_s] [probe]
//   probe: no repair, the orientation steps of the repair stage on the input (components' signed volumes after OrientComponents, after SolveGlobalOrientation, inverted components)
//
// The measures, all relative to the input's bounding box diagonal (distances) or to the reference solid (volumes). The reference solid is the winding
// number solid of the input with inside-out parts oriented as MeshFidelityMetrics reads it:
//   vol_change  = VolumeExtra - VolumeMissing (net volume change of the result against the reference solid), vol_missing, vol_extra, vol_iou
//   outer_*     = the same against the solid of the input's outer faces only (interior walls and double layers dropped by design)
//   hd_res_in   = certified upper bound of the one-sided Hausdorff distance result -> input (the result must lie on the input's surface, up to the
//                 rounding and the cleanups; a large value is geometry the repair invented), over diag
//   outer_max_in_res = sampled largest distance of the input's OUTER surface to the result (a lower bound of the one-sided Hausdorff distance
//                 input -> result; interior walls are left out, so a repair that drops them is not counted as lost)
//   max_res_in, max_in_res, chamfer = the sampled (lower bound) maxima and the mean over both directions
//   inconsistent_edges_in / ref_oriented = the input has edges whose two triangles disagree in orientation; its reference for the volume and winding measures is then its
//                 consistently oriented copy (the repair's own reading), not the raw input, whose winding number is not a solid
//   open_edges_in/out, parts_in, inside_out_parts_in = what kind of input it is; far_area_share_1e3/1e2 = share of the result's area (by triangle centroid) farther than
//                 1e-3 / 1e-2 of the diagonal from the input's surface (hole caps and invented geometry show here)
//   wn_matrix = 16 counts [input bin * 4 + result bin] of the winding numbers at 20000 points (bins: < -0.5, |w| < 0.5, one layer, >= 1.5)
//   signed_vol_in / signed_vol_out = the divergence theorem volumes (diagnostics: the input's is not a volume where it intersects itself)
// verdict: clean (Apply() true and NotCleanReason empty), not clean, failed (Apply() false, the library says no: no fidelity measures),
// exception, load-failed. A measure that ran out of its budget (budget_s, default 60 per measure) is NaN and its "*_timeout" flag is set.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;
using gs;

static class Program
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length >= 3 && args[1] == "compare") return Compare(args);
        if (args.Length < 1 || args.Length > 4 || (args.Length > 1 && args[1] != "on" && args[1] != "off") || (args.Length > 3 && args[3] != "probe")) {
            Console.Error.WriteLine("usage: RepairFidelityThingi <mesh> [on|off] [budget_s] [probe]");
            return 1;
        }
        string id = Path.GetFileNameWithoutExtension(args[0]);
        bool rounding = args.Length < 2 || args[1] == "on";
        double budget = args.Length > 2 ? double.Parse(args[2], ci) : 60;
        var row = new Dictionary<string, object> { ["id"] = id, ["rounding"] = rounding ? "on" : "off" };
        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        row["tris_in"] = mesh.TriangleCount;
        row["diag"] = diag;
        // the closed parts of the input by the sign of their volume, and the open ones (the nesting classes of the summary, #2609)
        {
            var pc = new MeshConnectedComponents(mesh); pc.FindConnectedT();
            int pos = 0, neg = 0, open = 0;
            foreach (var comp in pc.Components) {
                bool isOpen = false;
                foreach (int tid in comp.Indices) {
                    Index3i te = mesh.GetTriEdges(tid);
                    if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c)) { isOpen = true; break; }
                }
                if (isOpen) ++open;
                else if (MeshMeasurements.VolumeArea(mesh, comp.Indices, mesh.GetVertex).x < 0) ++neg;
                else ++pos;
            }
            row["closed_pos_parts_in"] = pos; row["closed_neg_parts_in"] = neg; row["open_parts_in"] = open;
        }
        bool probe = args.Length > 3 && args[3] == "probe";
        if (probe) {
            // the orientation steps of the repair stage on the input, step by step (signed volumes of the components, no geometry): what makes a closed
            // single-part input of mixed winding end up with other triangle orientations
            row["inconsistent_edges_in"] = MeshRepairMetrics.InconsistentlyOrientedEdges(mesh);
            row["part_vols_in"] = PartVolumes(mesh);
            var m2 = new DMesh3(mesh);
            var orient = new MeshRepairOrientation(m2);
            orient.OrientComponents();
            row["part_vols_after_orient_components"] = PartVolumes(m2);
            row["inconsistent_edges_after_orient_components"] = MeshRepairMetrics.InconsistentlyOrientedEdges(m2);
            orient.SolveGlobalOrientation();
            row["part_vols_after_global"] = PartVolumes(m2);
            var inv = MeshPostRepairCleanup.FindInvertedComponents(m2);
            row["inverted_components_after_global"] = inv.Count;
            row["inverted_sizes"] = inv.ConvertAll(c => c.Length);
            row["shells"] = Shells(m2, mesh);
            Emit(row, "probe");
            return 0;
        }
        try {
            var repair = new MeshRobustRepair(new DMesh3(mesh)) { SafeRounding = rounding };
            var sw = Stopwatch.StartNew();
            bool ok = repair.Apply();
            row["apply_ms"] = sw.ElapsedMilliseconds;
            // (stderr marker: a case that times out in the measures below has no row, and this line tells Apply() from the measures)
            Console.Error.WriteLine("apply_done ms=" + sw.ElapsedMilliseconds + " ok=" + ok + " path=" + repair.ResultPath);
            row["apply"] = ok;
            row["path"] = repair.ResultPath.ToString();
            row["reason"] = Head(repair.ResultReason);
            row["topology_changed"] = repair.TopologyChanged;
            // the library's own account of the result: its volume check against the input (RepairVolumeIoU, NaN where not computed), the components it flipped by
            // nesting, the exact resolve's reason and rounds, thin components removed, whether the input was returned, and the phases (ms) of the pipeline
            row["repair_iou"] = repair.RepairVolumeIoU;
            row["flipped_by_nesting"] = repair.ComponentsFlippedByNesting;
            row["exact_reason"] = Head(repair.ExactResolveReason);
            row["exact_rounds"] = repair.ExactResolveRoundsUsed;
            row["thin_removed"] = repair.ThinComponentsRemoved;
            row["used_input"] = repair.UsedInput;
            foreach (var kv in repair.PhaseMilliseconds) row["ms_" + kv.Key.Replace('.', '_')] = kv.Value;
            // the alpha wrap fallback's size record (#2430: is the wrap's output far larger than the input?): triangles before the simplification, the used alpha and
            // offset relative to the diagonal, and whether the result is the simplified wrap
            if (repair.AlphaWrap != null) {
                row["wrap_tris_raw"] = repair.AlphaWrapTriangles;
                row["wrap_alpha_rel"] = repair.AlphaWrap.UsedAlpha / diag;
                row["wrap_offset_rel"] = repair.AlphaWrap.UsedOffset / diag;
                row["wrap_simplified"] = repair.AlphaWrapSimplified;
                row["wrap_coarsening"] = repair.AlphaWrapCoarsening;
            }
            DMesh3 result = repair.Mesh;
            row["tris_out"] = result?.TriangleCount ?? 0;
            string notClean = result == null || result.TriangleCount == 0 ? "empty" : MeshRobustRepair.NotCleanReason(result, true);
            if (!string.IsNullOrEmpty(notClean)) row["not_clean"] = Head(notClean);
            Action rawProbe = () => {
                // (#2919 probe) the same Apply with the volume check's reference switched to the raw input; fields prefixed raw_
                try {
                    var r3 = new MeshRobustRepair(new DMesh3(mesh)) { SafeRounding = rounding, ProbeRawReference = true };
                    var sw3 = Stopwatch.StartNew();
                    bool ok3 = r3.Apply();
                    var sub3 = new Dictionary<string, object> { ["apply_ms"] = sw3.ElapsedMilliseconds, ["apply"] = ok3, ["path"] = r3.ResultPath.ToString(), ["exact_reason"] = Head(r3.ExactResolveReason), ["tris_out"] = r3.Mesh?.TriangleCount ?? 0, ["repair_iou"] = r3.RepairVolumeIoU };
                    if (ok3 && r3.Mesh != null && r3.Mesh.TriangleCount > 0) {
                        string nc3 = MeshRobustRepair.NotCleanReason(r3.Mesh, true);
                        if (!string.IsNullOrEmpty(nc3)) sub3["not_clean"] = Head(nc3);
                        Measure(sub3, mesh, r3.Mesh, diag, budget);
                    }
                    if (ok3 && r3.Mesh != null && r3.Mesh.TriangleCount > 0) {
                        var pv = PartVolumes(r3.Mesh);
                        var neg = pv.FindAll(v => v < 0); var pos = pv.FindAll(v => v > 0);
                        sub3["pv_n"] = pv.Count; sub3["pv_neg_n"] = neg.Count; sub3["pv_neg_sum"] = neg.Count > 0 ? neg.Sum() : 0.0; sub3["pv_neg_maxabs"] = neg.Count > 0 ? neg.Min() : 0.0; sub3["pv_pos_max"] = pos.Count > 0 ? pos.Max() : 0.0; sub3["pv_pos_sum"] = pos.Count > 0 ? pos.Sum() : 0.0;
                    }
                    if (ok3 && r3.Mesh != null && r3.Mesh.TriangleCount > 0) {
                        // all parts (no cap): the negative ones with size, volume and whether their triangles coincide with the input's surface and keep its orientation (inherited) 
                        var cc3 = new MeshConnectedComponents(r3.Mesh); cc3.FindConnectedT();
                        var inTree3 = new DMeshAABBTree3(mesh, true); inTree3.Build();
                        var negs = new List<Dictionary<string, object>>(); int nParts = 0; double posSum = 0, negSum = 0;
                        foreach (var comp in cc3.Components) {
                            nParts++;
                            double vol = MeshMeasurements.VolumeArea(r3.Mesh, comp.Indices, r3.Mesh.GetVertex).x;
                            if (vol >= 0) { posSum += vol; continue; }
                            negSum += vol;
                            int near = 0, same = 0, n = 0;
                            foreach (int t in comp.Indices) {
                                if (n++ >= 200) break;
                                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; r3.Mesh.GetTriVertices(t, ref a, ref b, ref c);
                                Vector3d ctr = (a + b + c) / 3, nrm = Vector3d.Cross(b - a, c - a);
                                int nt = inTree3.FindNearestTriangle(ctr, out double dsq);
                                if (dsq < 1e-8 * diag * diag) {
                                    near++;
                                    Vector3d ia = Vector3d.Zero, ib = Vector3d.Zero, ic = Vector3d.Zero; mesh.GetTriVertices(nt, ref ia, ref ib, ref ic);
                                    if (nrm.Dot(Vector3d.Cross(ib - ia, ic - ia)) > 0) same++;
                                }
                            }
                            negs.Add(new Dictionary<string, object> { ["vol"] = vol, ["tris"] = comp.Indices.Length, ["near_share"] = n > 0 ? near / (double)Math.Min(n, comp.Indices.Length) : 0.0, ["same_orient_share"] = near > 0 ? same / (double)near : 0.0 });
                        }
                        {   // canary: the input's own negative parts against the input itself must give near 1 and same-orientation 1
                            var ci3 = new MeshConnectedComponents(mesh); ci3.FindConnectedT(); int cn = 0, cNear = 0, cSame = 0, cTot = 0;
                            foreach (var comp in ci3.Components) {
                                if (MeshMeasurements.VolumeArea(mesh, comp.Indices, mesh.GetVertex).x >= 0) continue;
                                if (cn++ >= 5) break;
                                int k = 0;
                                foreach (int t in comp.Indices) {
                                    if (k++ >= 50) break;
                                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; mesh.GetTriVertices(t, ref a, ref b, ref c);
                                    int nt = inTree3.FindNearestTriangle((a + b + c) / 3, out double dsq); cTot++;
                                    if (dsq < 1e-8 * diag * diag) { cNear++; Vector3d ia = Vector3d.Zero, ib = Vector3d.Zero, ic = Vector3d.Zero; mesh.GetTriVertices(nt, ref ia, ref ib, ref ic); if (Vector3d.Cross(b - a, c - a).Dot(Vector3d.Cross(ib - ia, ic - ia)) > 0) cSame++; }
                                }
                            }
                            sub3["canary_input_neg"] = new[] { cTot, cNear, cSame };
                        }
                        negs.Sort((x, y) => ((double)x["vol"]).CompareTo((double)y["vol"]));
                        sub3["all_parts"] = nParts; sub3["all_neg_parts"] = negs.Count; sub3["all_neg_sum"] = negSum; sub3["all_pos_sum"] = posSum;
                        sub3["neg_top"] = negs.Count > 10 ? negs.GetRange(0, 10) : negs;
                    }
                    if (r3.ProbeRawMesh != null) {
                        // what the weld removed: the area share of the raw triangles whose centroid is farther than 1e-4 diag from the welded mesh (real surface), duplicates, zero area
                        var raw = r3.ProbeRawMesh; var wel = r3.ProbeWeldedMesh ?? raw;
                        double dg = MeshRepairMetrics.TriangleBounds(raw).DiagonalLength;
                        var wt = new DMeshAABBTree3(wel, true); wt.Build();
                        double areaAll = 0, areaFar = 0; int far = 0, dup = 0, zero = 0; var seen = new HashSet<(long, long, long)>();
                        foreach (int t in raw.TriangleIndices()) {
                            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; raw.GetTriVertices(t, ref a, ref b, ref c);
                            double ar = Vector3d.Cross(b - a, c - a).Length * 0.5; areaAll += ar;
                            if (ar < 1e-12 * dg * dg) zero++;
                            wt.FindNearestTriangle((a + b + c) / 3, out double dsq);
                            if (dsq > 1e-8 * dg * dg) { far++; areaFar += ar; }
                            var ks = new[] { a, b, c }; Array.Sort(ks, (u, v) => u.x != v.x ? u.x.CompareTo(v.x) : u.y != v.y ? u.y.CompareTo(v.y) : u.z.CompareTo(v.z));
                            long H(Vector3d v) => (long)(v.x * 1e6 / dg) * 73856093L ^ (long)(v.y * 1e6 / dg) * 19349663L ^ (long)(v.z * 1e6 / dg) * 83492791L;
                            if (!seen.Add((H(ks[0]), H(ks[1]), H(ks[2])))) dup++;
                        }
                        sub3["weld_tris_raw"] = raw.TriangleCount; sub3["weld_tris_welded"] = wel.TriangleCount; sub3["weld_far_tris"] = far; sub3["weld_far_area_share"] = areaAll > 0 ? areaFar / areaAll : 0; sub3["weld_dup"] = dup; sub3["weld_zero_area"] = zero;
                    }
                    foreach (var kv in sub3) row["raw_" + kv.Key] = kv.Value;
                } catch (Exception e3) { row["raw_error"] = Head(e3.GetType().Name + ": " + e3.Message); }
                        };
            if (!ok || result == null || result.TriangleCount == 0) { if (row.TryGetValue("exact_reason", out object erf) && erf is string ersf && ersf.StartsWith("volume differs")) rawProbe(); Emit(row, ok ? "not clean" : "failed"); return 0; }
            Measure(row, mesh, result, diag, budget);
            if (repair.ResultPath == MeshRobustRepair.ResultPaths.Solidify && (row.TryGetValue("exact_reason", out object er0) && er0 is string ers0 && ers0.StartsWith("volume differs"))) rawProbe();
            if (Environment.GetEnvironmentVariable("G3_OI") == "1" && repair.ResultPath == MeshRobustRepair.ResultPaths.Solidify && (row.TryGetValue("exact_reason", out object er) && er is string ers && ers.StartsWith("volume differs"))) {
                // (A/B of #2427 OpenInputMinOccupiedIoU) the same Apply with the option at 0.99 and 0.95; the fields of the Apply are prefixed oi99_ / oi95_
                foreach (double thr in new[] { 0.99, 0.95 }) {
                    string pre = thr == 0.99 ? "oi99_" : "oi95_";
                    try {
                        MeshRobustRepair.DebugOi = ""; var r2 = new MeshRobustRepair(new DMesh3(mesh)) { SafeRounding = rounding, OpenInputMinOccupiedIoU = thr };
                        var sw2 = Stopwatch.StartNew();
                        bool ok2 = r2.Apply();
                        var sub = new Dictionary<string, object> { ["apply_ms"] = sw2.ElapsedMilliseconds, ["apply"] = ok2, ["path"] = r2.ResultPath.ToString(), ["reason"] = Head(r2.ResultReason), ["exact_reason"] = Head(r2.ExactResolveReason), ["tris_out"] = r2.Mesh?.TriangleCount ?? 0, ["repair_iou"] = r2.RepairVolumeIoU };
                        if (ok2 && r2.Mesh != null && r2.Mesh.TriangleCount > 0) {
                            string nc2 = MeshRobustRepair.NotCleanReason(r2.Mesh, true);
                            if (!string.IsNullOrEmpty(nc2)) sub["not_clean"] = Head(nc2);
                            Measure(sub, mesh, r2.Mesh, diag, budget);
                        }
                        sub["dbg"] = MeshRobustRepair.DebugOi;
                        {
                            // (classes of the input's triangles that a weld within a hundredth of the shortest edge removes: duplicates, collapsed edges, zero area)
                            var edgeLens = new List<double>(); int zeroArea = 0, shortEdge = 0, dupTri = 0;
                            var seen = new HashSet<(long, long, long)>();
                            foreach (int t in mesh.TriangleIndices()) {
                                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; mesh.GetTriVertices(t, ref a, ref b, ref c);
                                edgeLens.Add(Math.Min(a.Distance(b), Math.Min(b.Distance(c), c.Distance(a))));
                            }
                            edgeLens.Sort(); double med = edgeLens.Count > 0 ? edgeLens[edgeLens.Count / 2] : 0;
                            foreach (int t in mesh.TriangleIndices()) {
                                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; mesh.GetTriVertices(t, ref a, ref b, ref c);
                                double ar = Vector3d.Cross(b - a, c - a).Length * 0.5;
                                if (ar < 1e-12 * diag * diag) zeroArea++;
                                if (Math.Min(a.Distance(b), Math.Min(b.Distance(c), c.Distance(a))) < 1e-2 * med) shortEdge++;
                                var ks = new[] { a, b, c }; Array.Sort(ks, (u, v) => u.x != v.x ? u.x.CompareTo(v.x) : u.y != v.y ? u.y.CompareTo(v.y) : u.z.CompareTo(v.z));
                                long H(Vector3d v) => (long)(v.x * 1e6) * 73856093L ^ (long)(v.y * 1e6) * 19349663L ^ (long)(v.z * 1e6) * 83492791L;
                                if (!seen.Add((H(ks[0]), H(ks[1]), H(ks[2])))) dupTri++;
                            }
                            sub["cls_zero_area"] = zeroArea; sub["cls_short_edge"] = shortEdge; sub["cls_duplicate"] = dupTri; sub["cls_tris"] = mesh.TriangleCount;
                        }
                        if (r2.ResultPath != MeshRobustRepair.ResultPaths.Solidify && r2.Mesh != null) {
                            // (same-process comparison of the occupied-space IoU on the same mesh: public sampler on |w| > 1/2 of the input, 20000 and 100000 uniform points of the input's box)
                            var cmpTree = new DMeshAABBTree3(mesh, true); cmpTree.FastWindingNumber(Vector3d.Zero);
                            var cmpBox = MeshRepairMetrics.TriangleBounds(mesh);
                            double iou20, iou100, ms_, ex_;
                            MeshRepairMetrics.VolumeIoUAtLeast(q => Math.Abs(cmpTree.FastWindingNumber(q)) > 0.5, cmpBox, r2.Mesh, 0.9999, out iou20, 20000);
                            MeshRepairMetrics.VolumeIoUAtLeast(q => Math.Abs(cmpTree.FastWindingNumber(q)) > 0.5, cmpBox, r2.Mesh, 0.9999, out iou100, 100000);
                            sub["cmp_pub_iou_20k"] = iou20; sub["cmp_pub_iou_100k"] = iou100;
                            // canary: unit cube against a cube of side 0.9 (IoU 0.729)
                            var cubeA = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
                            var cubeB = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.45, 0.45, 0.45)) }.Generate().MakeDMesh();
                            var cubeTree = new DMeshAABBTree3(cubeA, true); cubeTree.FastWindingNumber(Vector3d.Zero);
                            double cIoU;
                            MeshRepairMetrics.VolumeIoUAtLeast(q => Math.Abs(cubeTree.FastWindingNumber(q)) > 0.5, MeshRepairMetrics.TriangleBounds(cubeA), cubeB, 0.9999, out cIoU, 20000);
                            sub["cmp_canary_iou"] = cIoU;
                        } foreach (var kv in sub) row[pre + kv.Key] = kv.Value;
                    } catch (Exception e2) { row[pre + "error"] = Head(e2.GetType().Name + ": " + e2.Message); }
                }
            }
            Emit(row, string.IsNullOrEmpty(notClean) ? "clean" : "not clean");
        } catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit(row, "exception");
        }
        return 0;
    }

    // the measures of a result against the input (all below the repair itself: they also judge the result of another tool)
    // (stderr markers: a case that times out has no row, and the last marker names the stage it hung in; see #2818)
    static readonly Stopwatch measureClock = Stopwatch.StartNew();
    static void Mark(string stage) { Console.Error.WriteLine("measure_stage " + stage + " t_ms=" + measureClock.ElapsedMilliseconds); }

    static void Measure(Dictionary<string, object> row, DMesh3 mesh0, DMesh3 result, double diag, double budget)
    {
        measureClock.Restart();
        Mark("start");
        // the reference: an input whose triangles disagree in orientation along some edges has no winding number solid (patches of opposite orientation make the
        // winding number non-integer and the signed volume a sum of both signs); the repair reads it as the one consistent orientation of the surface (up to the
        // global sign, and a closed orientable component has just two), so that is the reference here (OrientComponents, then outward by the signed volume).
        // Without such edges the input itself is the reference
        Mark("orientation");
        int inconsistent = MeshRepairMetrics.InconsistentlyOrientedEdges(mesh0);
        row["inconsistent_edges_in"] = inconsistent;
        DMesh3 mesh = mesh0;
        if (inconsistent > 0) {
            mesh = new DMesh3(mesh0);
            new MeshRepairOrientation(mesh).OrientComponents();
            row["inconsistent_edges_after_orient"] = MeshRepairMetrics.InconsistentlyOrientedEdges(mesh);
            if (mesh.IsClosed() && MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x < 0)
                mesh.ReverseOrientation(false);
            row["ref_oriented"] = true;
        }
        Mark("parts");
        // diagnostics: what kind of input is this (open edges, parts, inside-out parts) and how much of the result lies away from the input's surface
        row["open_edges_in"] = CountBoundaryEdges(mesh);
        row["open_edges_out"] = CountBoundaryEdges(result);
        var comps = new MeshConnectedComponents(mesh); comps.FindConnectedT();
        int negParts = 0;
        foreach (var comp in comps.Components)
            if (MeshMeasurements.VolumeArea(mesh, comp.Indices, mesh.GetVertex).x < 0) ++negParts;
        row["parts_in"] = comps.Count;
        var compsOut = new MeshConnectedComponents(result); compsOut.FindConnectedT();
        var partVols = new List<double>();
        foreach (var comp in compsOut.Components) partVols.Add(MeshMeasurements.VolumeArea(result, comp.Indices, result.GetVertex).x);
        row["parts_out"] = compsOut.Count;
        row["inside_out_parts_out"] = partVols.FindAll(v => v < 0).Count;
        if (partVols.Count <= 8) row["part_vols_out"] = partVols;
        row["inside_out_parts_in"] = negParts;
        Mark("far_area");
        var tree = new DMeshAABBTree3(mesh, true);
        foreach (double fr in new[] { 1e-3, 1e-2 }) {
            double area = 0, far = 0, d2cut = fr * diag * fr * diag;
            foreach (int tid in result.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; result.GetTriVertices(tid, ref a, ref b, ref c);
                double ar = Vector3d.Cross(b - a, c - a).Length * 0.5;
                area += ar;
                tree.FindNearestTriangle((a + b + c) / 3, out double dsq);
                if (dsq > d2cut) far += ar;
            }
            row["far_area_share_" + (fr == 1e-3 ? "1e3" : "1e2")] = area > 0 ? far / area : 0.0;
        }
        // winding number of the input against that of the result at 20000 seeded points of the input's box: counts[in * 4 + out] with the bins
        // w < -0.5 (inside-out), |w| < 0.5 (outside), 0.5..1.5 (one layer), >= 1.5 (overlap): where the repair keeps, drops or flips space
        Mark("wn_matrix");
        if (mesh.TriangleCount <= 300000) {
            var inTree = tree; var outTree = new DMeshAABBTree3(result, true);
            var box = MeshRepairMetrics.TriangleBounds(mesh);
            var rnd = new Random(1);
            var wm = new int[16];
            for (int i = 0; i < 20000; ++i) {
                var q = new Vector3d(box.Min.x + rnd.NextDouble() * box.Width, box.Min.y + rnd.NextDouble() * box.Height, box.Min.z + rnd.NextDouble() * box.Depth);
                wm[WBin(inTree.FastWindingNumber(q)) * 4 + WBin(outTree.FastWindingNumber(q))]++;
            }
            row["wn_matrix"] = wm;
        }
        row["signed_vol_in"] = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        row["signed_vol_out"] = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;

        Mark("fidelity_metrics");
        // sampled measures (MeshFidelityMetrics) against the input
        var fm = new MeshFidelityMetrics(mesh, result) {   // (the volume measures orient the reference themselves)
            SurfaceSamples = 20000, VolumeSamples = 100000, Curvature = false, OuterSurface = true,
            RelativeThresholds = new[] { 0.001, 0.01 }, CancelF = Deadline(budget)
        };
        var sw2 = Stopwatch.StartNew();
        bool fmOk = fm.Compute();
        row["fm_ms"] = sw2.ElapsedMilliseconds;
        row["fm_ok"] = fmOk;
        if (fmOk) {
            row["vol_iou"] = fm.VolumeIoU; row["vol_missing"] = fm.VolumeMissing; row["vol_extra"] = fm.VolumeExtra;
            row["vol_change"] = fm.VolumeExtra - fm.VolumeMissing;
            row["outer_vol_iou"] = fm.OuterVolumeIoU; row["outer_vol_missing"] = fm.OuterVolumeMissing; row["outer_vol_extra"] = fm.OuterVolumeExtra;
            row["outer_vol_change"] = fm.OuterVolumeExtra - fm.OuterVolumeMissing;
            row["outer_share"] = fm.OuterShare;
            row["max_res_in"] = fm.MaxDistanceMeshToReference; row["max_in_res"] = fm.MaxDistanceReferenceToMesh;
            row["outer_max_in_res"] = fm.OuterMaxDistanceReferenceToMesh;
            row["chamfer"] = fm.Chamfer;
            row["recall_001"] = fm.Recall[0]; row["precision_001"] = fm.Precision[0];
            row["outer_recall_001"] = fm.OuterRecall != null ? fm.OuterRecall[0] : double.NaN;
        } else row["fm_timeout"] = true;

        Mark("hausdorff");
        // certified one-sided Hausdorff distance result -> input
        var hd = new MeshHausdorffDistance(result, mesh) { Symmetric = false, RelativeTolerance = 1e-6, MaxSubdivisions = 2000000, CancelF = Deadline(budget) };
        var sw3 = Stopwatch.StartNew();
        bool hdOk = hd.Compute();
        row["hd_ms"] = sw3.ElapsedMilliseconds;
        row["hd_ok"] = hdOk;
        row["hd_converged"] = hd.Converged;
        if (hdOk) { row["hd_res_in"] = hd.UpperBound / diag; row["hd_res_in_lo"] = hd.LowerBound / diag; } else row["hd_timeout"] = true;
    }

    // RepairFidelityThingi <input> compare <result> [budget_s] [label]: the same measures for a result file of another tool (an external repair, black box)
    static int Compare(string[] args)
    {
        string id = Path.GetFileNameWithoutExtension(args[0]);
        double budget = args.Length > 3 ? double.Parse(args[3], ci) : 60;
        var row = new Dictionary<string, object> { ["id"] = id, ["tool"] = args.Length > 4 ? args[4] : "external" };
        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        row["tris_in"] = mesh.TriangleCount;
        row["diag"] = diag;
        DMesh3 result = Load(args[2]);
        if (result == null || result.TriangleCount == 0) { Emit(row, "empty"); return 0; }
        row["tris_out"] = result.TriangleCount;
        try {
            string notClean = !result.IsClosed() ? "not closed" : MeshRobustRepair.NotCleanReason(result, true);
            if (!string.IsNullOrEmpty(notClean)) row["not_clean"] = Head(notClean);
            Measure(row, mesh, result, diag, budget);
            Emit(row, string.IsNullOrEmpty(notClean) ? "clean" : "not clean");
        } catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit(row, "exception");
        }
        return 0;
    }

    // the closed shells of a mesh (after the repair's orientation steps) and how they nest, numbers only: per shell (the 16 largest by |volume| plus the
    // negative ones, at most 40) the triangle count, signed volume, area, the smallest shell that contains it (all of 4 sample vertices inside by
    // winding number), the nesting depth, the volume ratio to that container and the sampled distance to the container's surface relative to sqrt(area)
    // (near 0 with a ratio near 1: a copy of the container's surface, not a cavity)
    static List<Dictionary<string, object>> Shells(DMesh3 m, DMesh3 input)
    {
        var cc = new MeshConnectedComponents(m); cc.FindConnectedT();
        var sh = new List<(int[] tris, double vol, double area, bool open)>();
        foreach (var comp in cc.Components) {
            bool isOpen = false;
            foreach (int tid in comp.Indices) {
                Index3i te = m.GetTriEdges(tid);
                if (m.IsBoundaryEdge(te.a) || m.IsBoundaryEdge(te.b) || m.IsBoundaryEdge(te.c)) { isOpen = true; break; }
            }
            if (isOpen) continue;
            var va = MeshMeasurements.VolumeArea(m, comp.Indices, m.GetVertex);
            sh.Add((comp.Indices, va.x, va.y, false));
        }
        var order = new List<int>();
        for (int i = 0; i < sh.Count; i++) order.Add(i);
        order.Sort((a, b) => Math.Abs(sh[b].vol).CompareTo(Math.Abs(sh[a].vol)));
        var pick = new List<int>();
        foreach (int i in order) if (pick.Count < 16) pick.Add(i);
        foreach (int i in order) if (pick.Count < 40 && sh[i].vol < 0 && !pick.Contains(i)) pick.Add(i);
        var trees = new List<DMeshAABBTree3>(); var samples = new List<Vector3d[]>();
        foreach (int i in pick) {
            var sub = new DSubmesh3(m, sh[i].tris).SubMesh;
            trees.Add(new DMeshAABBTree3(sub, true));
            var pts = new Vector3d[4];
            for (int k = 0; k < 4; k++) { int tid = sh[i].tris[(int)((long)sh[i].tris.Length * k / 4)]; pts[k] = m.GetVertex(m.GetTriangle(tid).a); }
            samples.Add(pts);
        }
        foreach (var t in trees) t.FastWindingNumber(Vector3d.Zero);
        // the winding number of everything else (open parts included) at the shell's sample vertices: the whole mesh minus the shell's own contribution
        var whole = new DMeshAABBTree3(m, true); whole.FastWindingNumber(Vector3d.Zero);
        var res = new List<Dictionary<string, object>>();
        for (int a = 0; a < pick.Count; a++) {
            int parent = -1; int depth = 0;
            for (int b = 0; b < pick.Count; b++) {
                if (b == a) continue;
                bool inside = true;
                foreach (var q in samples[a]) if (Math.Abs(trees[b].FastWindingNumber(q)) < 0.5) { inside = false; break; }
                if (!inside) continue;
                ++depth;
                if (parent < 0 || Math.Abs(sh[pick[b]].vol) < Math.Abs(sh[pick[parent]].vol)) parent = b;
            }
            var o = new Dictionary<string, object>();
            double wr = 0;
            foreach (var q in samples[a]) wr += whole.FastWindingNumber(q) - trees[a].FastWindingNumber(q);
            o["w_rest"] = wr / 4;
            // vol_in indexes the input with the triangle ids of m: valid only in probe mode, where m is `new DMesh3(input)` with the orientation steps applied in
            // place (the copy and the steps keep the triangle ids); the repaired mesh of a normal run has other ids
            o["vol_in"] = MeshMeasurements.VolumeArea(input, sh[pick[a]].tris, input.GetVertex).x;
            o["tris"] = sh[pick[a]].tris.Length; o["vol"] = sh[pick[a]].vol; o["area"] = sh[pick[a]].area; o["depth"] = depth; o["parent"] = parent;
            if (parent >= 0) {
                o["vr"] = Math.Abs(sh[pick[a]].vol) / Math.Max(1e-300, Math.Abs(sh[pick[parent]].vol));
                double dm = double.MaxValue;
                foreach (var q in samples[a]) { trees[parent].FindNearestTriangle(q, out double d2); dm = Math.Min(dm, d2); }
                o["dist_rel"] = Math.Sqrt(dm) / Math.Sqrt(Math.Max(1e-300, sh[pick[a]].area));
            }
            foreach (string key in new List<string>(o.Keys))   // (NaN and infinities as strings, as Emit does at the top level: JSON has no literal for them)
                if (o[key] is double dv && (double.IsNaN(dv) || double.IsInfinity(dv))) o[key] = dv.ToString(ci);
            res.Add(o);
        }
        return res;
    }

    static List<double> PartVolumes(DMesh3 m)
    {
        var c = new MeshConnectedComponents(m); c.FindConnectedT();
        var l = new List<double>();
        foreach (var comp in c.Components) { if (l.Count >= 8) break; l.Add(MeshMeasurements.VolumeArea(m, comp.Indices, m.GetVertex).x); }
        return l;
    }

    static int WBin(double w) => w < -0.5 ? 0 : w < 0.5 ? 1 : w < 1.5 ? 2 : 3;

    static int CountBoundaryEdges(DMesh3 m)
    {
        int n = 0;
        foreach (int e in m.BoundaryEdgeIndices()) ++n;
        return n;
    }

    static Func<bool> Deadline(double seconds)
    {
        var sw = Stopwatch.StartNew();
        return () => sw.Elapsed.TotalSeconds > seconds;
    }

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
        var o = new Dictionary<string, object>();
        foreach (var kv in row)   // (NaN and infinities as strings: JSON has no literal for them)
            o[kv.Key] = kv.Value is double d && (double.IsNaN(d) || double.IsInfinity(d)) ? (object)d.ToString(ci) : kv.Value;
        Console.WriteLine(JsonSerializer.Serialize(o));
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
