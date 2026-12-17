// MeshOffset (signed distance field + dual contouring) on real solids (Thingi10K). One process = one case (mesh, mode, distance as a fraction
// of the bounding box diagonal); the case prints exactly one JSON row. The row holds ids, sizes, verdicts, counts and times, never a coordinate
// or a mesh. The driver is thingi_sdf_offset.py (README.md), which reuses the planning, fetching and running of ../MeshMiteredOffsetThingi.
//
//   MeshOffsetThingi <mesh> <Outward|Inward> <fraction> [--no-ref] [--ref-budget S] [--band-tol F]
//   --band-tol F  (a test hook) BandTolerance = F * |Distance| instead of half a cell: F small makes a case band-uncertified, for the diag_* fields
//
// verdict:
//   ok            Success, closed, finite, MeshRobustRepair.NotCleanReason empty (no degenerate triangle), SelfIntersectionFree and BandCertified
//   empty         Status Empty: an inset that consumed the solid (a correct answer)
//   defect        Success, but one of the guarantees is not met: "defects" lists them (not-closed, non-finite, not-clean, intersecting, band-uncertified)
//   refused-input InvalidInput, NotClosed or InsideOut: the documented refusals of the input (winding number outside {0, 1}, open, inside out)
//   refused       any other status (Failed, GridTooLarge, NotResolved, Cancelled, InvalidParameters)
//   error         an exception
//   load-failed   the file did not load
// For a band-uncertified defect the row also holds diag_* fields (the sampled true band error and the feature kinds of its worst points; BandDiagnostics, #2623).
// For a refused-input case a second column is run: the input repaired by MeshRobustRepair, then MeshOffset again (fields rep_*).
// For an ok case the MeshMiteredOffset result of the same case is computed afterwards (a budget in seconds, fields ref_*) and the
// symmetric Hausdorff distance between both results is reported as a fraction of the offset distance (hd_over_d, certified upper bound). The two
// differ by design at convex corners (the offset surface is round, the mitered one has miter points), so this is a comparison, not an error.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using g3;
using gs;

static class Program
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;
    static double bandTolOverD = 0;

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length < 3) {
            Console.Error.WriteLine("usage: MeshOffsetThingi <mesh> <Outward|Inward> <fraction> [--no-ref] [--ref-budget S]");
            return 1;
        }
        string id = Path.GetFileNameWithoutExtension(args[0]);
        bool outward;
        if (args[1] == "Outward") outward = true;
        else if (args[1] == "Inward") outward = false;
        else { Console.Error.WriteLine("mode must be Outward or Inward"); return 1; }
        double frac = double.Parse(args[2], ci);
        bool wantRef = Array.IndexOf(args, "--no-ref") < 0;
        double refBudget = 60;
        int bi = Array.IndexOf(args, "--ref-budget");
        if (bi >= 0 && bi + 1 < args.Length) refBudget = double.Parse(args[bi + 1], ci);
        var row = new Dictionary<string, object> { ["id"] = id, ["mode"] = args[1], ["fraction"] = frac };

        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        double diag = mesh.CachedBounds.DiagonalLength;
        double d = frac * diag;
        row["tris"] = mesh.TriangleCount;
        row["distance"] = d;
        try {
            int bt = Array.IndexOf(args, "--band-tol");
            if (bt >= 0 && bt + 1 < args.Length) bandTolOverD = double.Parse(args[bt + 1], ci);     // (a test hook: a tight tolerance makes a band-uncertified case)
            MeshOffset op = RunOffset(mesh, outward ? d : -d, row, "");
            string v = (string)row["verdict_raw"];
            row.Remove("verdict_raw");
            if (Array.IndexOf(args, "--mc-probe") >= 0 && !outward) MultiCrossingProbe(mesh, op.UsedCellSize > 0 ? op.UsedCellSize : d, d, row);   // (a test hook: the probe on any Inward case)
            if (v == "refused-input") {
                // second column: repair, then offset
                try {
                    var sw = Stopwatch.StartNew();
                    var repair = new MeshRobustRepair(new DMesh3(mesh));
                    bool rok = repair.Apply();
                    row["rep_repair_ms"] = sw.ElapsedMilliseconds;
                    row["rep_repair_ok"] = rok;
                    DMesh3 fixedMesh = repair.Mesh;
                    if (!rok || fixedMesh == null || fixedMesh.TriangleCount == 0) {
                        row["rep_verdict"] = "repair-failed";
                    } else {
                        var rrow = new Dictionary<string, object>();
                        RunOffset(fixedMesh, outward ? d : -d, rrow, "rep_");
                        foreach (var kv in rrow) row[kv.Key] = kv.Value;
                        row["rep_verdict"] = rrow["rep_verdict_raw"];
                        row.Remove("rep_verdict_raw");
                    }
                } catch (Exception e) {
                    row["rep_verdict"] = "error";
                    row["rep_error"] = Head(e.GetType().Name + ": " + e.Message);
                }
            }
            if (wantRef && v == "ok" && op?.Result != null)
                Reference(mesh, op.Result, outward, d, refBudget, row);
            Emit(row, v);
        }
        catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit(row, "error");
        }
        // an abandoned reference computation (budget) must not keep the process alive
        Environment.Exit(0);
        return 0;
    }

    // MeshOffset on a copy; fills the row (prefix p) and the raw verdict
    static MeshOffset RunOffset(DMesh3 input, double signedDistance, Dictionary<string, object> row, string p)
    {
        var sw = Stopwatch.StartNew();
        var op = new MeshOffset(new DMesh3(input), signedDistance);
        if (bandTolOverD > 0 && p == "") op.BandTolerance = bandTolOverD * Math.Abs(signedDistance);
        bool ok = op.Compute();
        row[p + "ms"] = sw.ElapsedMilliseconds;
        var st = op.ResultStatus;
        row[p + "status"] = st.ToString();
        row[p + "cell"] = op.UsedCellSize;
        if (p == "") row["dense_nodes"] = DenseNodes(input, signedDistance);
        foreach (var kv in op.PhaseMilliseconds) row[p + "ms_" + kv.Key.Replace('.', '_').Replace(' ', '_')] = kv.Value;
        string verdict;
        if (st == MeshOffset.Status.Empty) verdict = "empty";
        else if (st == MeshOffset.Status.InvalidInput || st == MeshOffset.Status.NotClosed || st == MeshOffset.Status.InsideOut) verdict = "refused-input";
        else if (st != MeshOffset.Status.Success || op.Result == null) {
            verdict = "refused";
            row[p + "non_manifold_tris"] = op.NonManifoldTriangles;
            if (p == "" && st == MeshOffset.Status.GridTooLarge) LipschitzProbe(input, signedDistance, row);
            if (op.SuggestedCellSize > 0) row[p + "suggested_cell_over_used"] = op.SuggestedCellSize / op.UsedCellSize;
            if (p == "" && st == MeshOffset.Status.NotResolved && signedDistance < 0) { MultiCrossingProbe(input, op.UsedCellSize, -signedDistance, row); RetryAtSuggested(input, signedDistance, op.SuggestedCellSize, row); }
        } else {
            DMesh3 res = op.Result;
            double dd = Math.Abs(signedDistance);
            row[p + "res_tris"] = res.TriangleCount;
            row[p + "res_verts"] = res.VertexCount;
            row[p + "self_intersection_free"] = op.SelfIntersectionFree;
            row[p + "band_certified"] = op.BandCertified;
            row[p + "band_deviation_over_d"] = op.BandDeviation / dd;
            row[p + "uncertified_tris"] = op.UncertifiedTriangles;
            bool closed = res.IsClosed();
            bool finite = AllFinite(res);
            string notClean = !closed || !finite ? "" : (res.TriangleCount > 3000000 ? "" : MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));   // (probe: the self-intersection check of 3.6M+ triangles runs the runner out of memory)
            row[p + "degenerate_tris"] = CountDegenerate(res);
            var defects = new List<string>();
            if (!closed) defects.Add("not-closed");
            if (!finite) defects.Add("non-finite");
            if (!string.IsNullOrEmpty(notClean)) { defects.Add("not-clean"); row[p + "not_clean"] = Head(notClean); }
            if (!op.SelfIntersectionFree) defects.Add("intersecting");
            if (!op.BandCertified) defects.Add("band-uncertified");
            if (defects.Count > 0) {
                verdict = "defect"; row[p + "defects"] = string.Join(",", defects);
                bool rfOnly = res.TriangleCount > 1000000;   // (probe: the diagnostics and depth recomputes ran out of memory at 3.6M+ triangles)
                if (p == "" && !op.BandCertified && !rfOnly) BandDiagnostics(input, op, signedDistance, row);
                if (p == "" && !op.BandCertified) RefineProbe(input, op, signedDistance, row);
            }
            else verdict = "ok";
        }
        row[p + "verdict_raw"] = verdict;
        if (p != "") row[p + "verdict"] = verdict;
        return op;
    }

    // #2623 step 2 probe: the same case with RefineUncertified (one refinement of the cells around the uncertified triangles; the tolerance stays that of the requested cell)
    static void RefineProbe(DMesh3 input, MeshOffset op, double signedDistance, Dictionary<string, object> row)
    {
        bool rfDeep = op.Result == null || op.Result.TriangleCount <= 1000000;
        var sw = Stopwatch.StartNew();
        var o = new MeshOffset(new DMesh3(input), signedDistance) { RelativeCellSize = op.RelativeCellSize, RefineUncertified = true };
        bool ok;
        try { ok = o.Compute(); } catch (Exception ex) { row["rf_error"] = ex.GetType().Name; row["rf_peak_ws_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 / (1 << 20); return; }
        row["rf_ms"] = sw.ElapsedMilliseconds; row["rf_status"] = o.ResultStatus.ToString();
        row["rf_flagged"] = o.RefineFlaggedCells; row["rf_refined"] = o.RefinedCells; row["rf_rounds"] = o.RefineRounds; row["rf_reject"] = o.RefineRejectReason;
        if (ok && o.Result != null) {
            row["rf_certified"] = o.BandCertified; row["rf_dev_over_d"] = o.BandDeviation / Math.Abs(signedDistance); row["rf_tris"] = o.Result.TriangleCount;
            row["rf_unc"] = o.UncertifiedTriangles; row["rf_free"] = o.SelfIntersectionFree;
            row["rf_notclean"] = Head(MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }
        row["rf_peak_ws_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 / (1 << 20);
        if (ok && o.Result != null && !o.BandCertified && o.LastBadTriangles.Count > 0 && o.LastBadTriangles.Count <= 12) {
            // the true error on the uncertified triangles (sampled), against their bound: is the certificate loose there or the surface really off?
            var tr = new DMeshAABBTree3(input, autoBuild: true);
            double dd = Math.Abs(signedDistance), maxTrue = 0, maxArea = 0;
            var rnd = new Random(1);
            foreach (int tid in o.LastBadTriangles) {
                Triangle3d T = new Triangle3d(); o.Result.GetTriVertices(tid, ref T.V0, ref T.V1, ref T.V2);
                maxArea = Math.Max(maxArea, T.Area);
                for (int k = 0; k < 3000; ++k) {
                    double a = rnd.NextDouble(), b = rnd.NextDouble(); if (a + b > 1) { a = 1 - a; b = 1 - b; }
                    Vector3d q = T.V0 + a * (T.V1 - T.V0) + b * (T.V2 - T.V0);
                    tr.FindNearestTriangle(q, out double dsq);
                    double sd = Math.Sqrt(dsq) * (tr.IsInside(q) ? -1 : 1);
                    maxTrue = Math.Max(maxTrue, Math.Abs(sd - signedDistance) / dd);
                }
            }
            // where is the worst point: its cell, whether that cell is in the refined region and how many of its 26 neighbours are, the sign of the error, the feature of the input nearest to it
            {
                Vector3d wp = default(Vector3d); double wErr = 0, wSigned = 0; int wTid = -1;
                var rnd2 = new Random(1);
                foreach (int tid in o.LastBadTriangles) {
                    Triangle3d T2 = new Triangle3d(); o.Result.GetTriVertices(tid, ref T2.V0, ref T2.V1, ref T2.V2);
                    for (int k = 0; k < 3000; ++k) {
                        double a2 = rnd2.NextDouble(), b2 = rnd2.NextDouble(); if (a2 + b2 > 1) { a2 = 1 - a2; b2 = 1 - b2; }
                        Vector3d q = T2.V0 + a2 * (T2.V1 - T2.V0) + b2 * (T2.V2 - T2.V0);
                        tr.FindNearestTriangle(q, out double dsq2);
                        double sd = Math.Sqrt(dsq2) * (tr.IsInside(q) ? -1 : 1);
                        double e = Math.Abs(sd - signedDistance) / dd;
                        if (e > wErr) { wErr = e; wp = q; wSigned = (sd - signedDistance) / dd; wTid = tid; }
                    }
                }
                row["rb_worst_signed_err"] = wSigned;
                row["rb_refpt_zero"] = o.LastRefPt.LengthSquared == 0; row["rb_scale"] = o.LastS;
                if (o.LastRegion != null && o.LastH > 0) {
                    Vector3d wl = o.LastS * wp - o.LastRefPt;     // the frame the grid was made in
                    int ci = (int)Math.Floor((wl.x - o.LastOrigin.x) / o.LastH), cj = (int)Math.Floor((wl.y - o.LastOrigin.y) / o.LastH), cl = (int)Math.Floor((wl.z - o.LastOrigin.z) / o.LastH);
                    var set = new HashSet<(int, int, int)>(); foreach (var c in o.LastRegion) set.Add((c.x, c.y, c.z));
                    int nb = 0; for (int dl = -1; dl <= 1; ++dl) for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) if ((di | dj | dl) != 0 && set.Contains((ci + di, cj + dj, cl + dl))) nb++;
                    row["rb_worst_in_region"] = set.Contains((ci, cj, cl)); row["rb_worst_region_neighbours"] = nb;
                    row["rb_worst_cellfrac"] = new[] { Math.Round((wl.x - o.LastOrigin.x) / o.LastH - ci, 2), Math.Round((wl.y - o.LastOrigin.y) / o.LastH - cj, 2), Math.Round((wl.z - o.LastOrigin.z) / o.LastH - cl, 2) };
                }
                int nt = tr.FindNearestTriangle(wp, out double dsq3);
                var it = input.GetTriangle(nt); Triangle3d IT = new Triangle3d(); input.GetTriVertices(nt, ref IT.V0, ref IT.V1, ref IT.V2);
                var dist = new DistPoint3Triangle3(wp, IT); dist.GetSquared();
                Vector3d bc = dist.TriangleBaryCoords; int zeros = (bc.x < 1e-6 ? 1 : 0) + (bc.y < 1e-6 ? 1 : 0) + (bc.z < 1e-6 ? 1 : 0);
                row["rb_worst_feature"] = zeros == 2 ? "vertex" : zeros == 1 ? "edge" : "face";
                double minv = Math.Min(IT.V0.Distance(wp), Math.Min(IT.V1.Distance(wp), IT.V2.Distance(wp)));
                row["rb_worst_dist_to_tri_vertex_over_d"] = minv / dd;
                // a global half cell with the same tolerance (is it the cell size?)
                var sw3 = Stopwatch.StartNew();
                var g2 = new MeshOffset(new DMesh3(input), signedDistance) { RelativeCellSize = op.RelativeCellSize * 0.5, BandTolerance = 0.5 * op.UsedCellSize };
                bool okg = g2.Compute();
                row["rb_g2_ms"] = sw3.ElapsedMilliseconds;
                if (okg && g2.Result != null) { row["rb_g2_dev_over_d"] = g2.BandDeviation / dd; row["rb_g2_cert"] = g2.BandCertified; row["rb_g2_unc"] = g2.UncertifiedTriangles; }
            }
            // variants of the refinement on the same case: a wider ring of cells around the uncertified triangles (2, 3), more rounds (5), both
            if (op.Result != null && op.Result.TriangleCount < 300000) {
                foreach (var v in new[] { (ring: 2, rounds: 3), (ring: 3, rounds: 3), (ring: 1, rounds: 5), (ring: 2, rounds: 5) }) {
                    var swv = Stopwatch.StartNew();
                    var q = new MeshOffset(new DMesh3(input), signedDistance) { RelativeCellSize = op.RelativeCellSize, RefineUncertified = true, RefineRing = v.ring, RefineMaxRounds = v.rounds };
                    bool okv = q.Compute();
                    string pre = "rv" + v.ring + "_" + v.rounds + "_";
                    row[pre + "ms"] = swv.ElapsedMilliseconds;
                    if (okv && q.Result != null) { row[pre + "cert"] = q.BandCertified; row[pre + "dev_over_d"] = q.BandDeviation / dd; row[pre + "unc"] = q.UncertifiedTriangles; row[pre + "tris"] = q.Result.TriangleCount; row[pre + "rounds"] = q.RefineRounds; row[pre + "free"] = q.SelfIntersectionFree; }
                }
            }
            row["rb_n"] = o.LastBadTriangles.Count; row["rb_true_max_over_d"] = maxTrue; row["rb_max_area_over_cell2"] = maxArea / (o.UsedCellSize * o.UsedCellSize);
        }
        if (!(ok && o.BandCertified) && rfDeep) {
            // is the bound the certificate's floor (split depth) or the surface? the same plain case with deeper band splits
            foreach (int depth in new[] { 9, 12 }) {
                var sw2 = Stopwatch.StartNew();
                var q = new MeshOffset(new DMesh3(input), signedDistance) { RelativeCellSize = op.RelativeCellSize, MaxBandSplitDepth = depth };
                bool okq = q.Compute();
                row["dp" + depth + "_ms"] = sw2.ElapsedMilliseconds;
                if (okq && q.Result != null) { row["dp" + depth + "_dev_over_d"] = q.BandDeviation / Math.Abs(signedDistance); row["dp" + depth + "_unc"] = q.UncertifiedTriangles; row["dp" + depth + "_cert"] = q.BandCertified; }
            }
        }
    }

    // #2623: is a band-uncertified result really off by more than the tolerance, or is the certificate loose? The true error |sd(x) - Distance| / |Distance| at
    // up to 300000 sampled points of the result (a triangle's centroid and two other barycentric points; exact nearest distance, sign from the parity test),
    // its largest value, the share above the tolerance (half a cell), and the kind of input feature nearest to the worst points (coordinate-free). (A recompute with a deeper
    // MaxBandSplitDepth was dropped: it took several times the offset itself and changed nothing, #2623.)
    static void BandDiagnostics(DMesh3 input, MeshOffset op, double signedDistance, Dictionary<string, object> row)
    {
        double dd = Math.Abs(signedDistance), tol = (op.BandTolerance > 0 ? op.BandTolerance : 0.5 * op.UsedCellSize) / dd;
        DMesh3 res = op.Result;
        var tree = new DMeshAABBTree3(input, autoBuild: true);
        int step = Math.Max(1, res.TriangleCount / 100000);
        var errs = new List<(double err, Vector3d pt)>();
        var bary = new[] { new Vector3d(1 / 3.0, 1 / 3.0, 1 / 3.0), new Vector3d(0.6, 0.2, 0.2), new Vector3d(0.15, 0.15, 0.7) };
        int k = 0;
        foreach (int t in res.TriangleIndices()) {
            if ((k++) % step != 0) continue;
            Triangle3d tri = new Triangle3d(); res.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
            foreach (var b in bary) {
                Vector3d q = b.x * tri.V0 + b.y * tri.V1 + b.z * tri.V2;
                tree.FindNearestTriangle(q, out double dsq);
                double sd = Math.Sqrt(dsq) * (tree.IsInside(q) ? -1 : 1);
                errs.Add((Math.Abs(sd - signedDistance) / dd, q));
            }
        }
        errs.Sort((a, b) => b.err.CompareTo(a.err));
        row["diag_samples"] = errs.Count;
        row["diag_tol_over_d"] = tol;
        row["diag_max_err_over_d"] = errs.Count > 0 ? errs[0].err : 0.0;
        row["diag_p999_err_over_d"] = errs.Count > 0 ? errs[errs.Count / 1000].err : 0.0;
        row["diag_above_tol"] = errs.FindAll(e => e.err > tol).Count;
        row["diag_above_2tol"] = errs.FindAll(e => e.err > 2 * tol).Count;
        var kinds = new List<string>();
        for (int i = 0; i < Math.Min(8, errs.Count); ++i) {
            Vector3d q = errs[i].pt;
            int tid = tree.FindNearestTriangle(q);
            Triangle3d it = new Triangle3d(); input.GetTriVertices(tid, ref it.V0, ref it.V1, ref it.V2);
            Vector3d bc = new DistPoint3Triangle3(q, it).Compute().TriangleBaryCoords;
            double eps = 1e-7;
            int zeros = (bc.x < eps ? 1 : 0) + (bc.y < eps ? 1 : 0) + (bc.z < eps ? 1 : 0);
            string kind = zeros == 0 ? "F" : zeros == 1 ? "E " + EdgeKind(input, input.GetTriEdge(tid, bc.x < eps ? 0 : bc.y < eps ? 1 : 2)) : "V";
            kinds.Add($"{errs[i].err:F3} {kind} {(tree.IsInside(q) ? "inside" : "outside")}");
        }
        row["diag_worst"] = kinds;
    }

    // A thin-part probe for NotResolved Inward cases (design question: would a contourer that keeps several crossings per grid edge, as Subgrid Marching
    // Tetrahedra does, see the part?). On a regular grid of cell h spanning the bounds, f = sd + d (sd < 0 inside) is the inset surface. An edge can hold two
    // crossings only if both end nodes have |f| <= h (f is 1-Lipschitz). For such edges f is sampled at 17 points: "hidden" edges have end nodes of equal sign
    // and at least two sign changes inside (invisible to marching/dual contouring on that grid), "multi" edges have at least two sign changes in all.
    // Counts only, per cell size h (the used cell and a quarter of it); coordinate-free.
    static void MultiCrossingProbe(DMesh3 input, double usedCell, double d, Dictionary<string, object> row)
    {
        var tree = new DMeshAABBTree3(input, autoBuild: true);
        AxisAlignedBox3d bb = input.CachedBounds;
        var sw = Stopwatch.StartNew();
        foreach (double div in new[] { 1.0, 4.0 }) {
            double h = usedCell / div;
            string k = div == 1.0 ? "mc1_" : "mc4_";
            double dx = Math.Ceiling(bb.Width / h) + 1, dy = Math.Ceiling(bb.Height / h) + 1, dz = Math.Ceiling(bb.Depth / h) + 1;
            double nodesD = dx * dy * dz;                                   // in double: the int casts below are only reached after the size check
            row[k + "nodes"] = nodesD < 9e18 ? (object)(long)nodesD : null;
            if (!(nodesD <= 6000000) || sw.Elapsed.TotalSeconds > 150) { row[k + "skipped"] = true; continue; }
            int nx = (int)dx, ny = (int)dy, nz = (int)dz;
            long nodes = (long)nx * ny * nz;
            Func<double, double, double, double> f = (x, y, z) => {
                var q = new Vector3d(x, y, z);
                tree.FindNearestTriangle(q, out double dsq);
                return (tree.IsInside(q) ? -Math.Sqrt(dsq) : Math.Sqrt(dsq)) + d;
            };
            var fv = new float[nx * ny * nz];
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) for (int l = 0; l < nz; ++l)
                fv[(i * ny + j) * nz + l] = (float)f(bb.Min.x + i * h, bb.Min.y + j * h, bb.Min.z + l * h);
            long cand = 0, multi = 0, hidden = 0, nodeNeg = 0, signEdges = 0;
            foreach (float v in fv) if (v < 0) ++nodeNeg;
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) for (int l = 0; l < nz; ++l) {
                float a = fv[(i * ny + j) * nz + l];
                for (int axis = 0; axis < 3; ++axis) {
                    int i2 = i + (axis == 0 ? 1 : 0), j2 = j + (axis == 1 ? 1 : 0), l2 = l + (axis == 2 ? 1 : 0);
                    if (i2 >= nx || j2 >= ny || l2 >= nz) continue;
                    float b = fv[(i2 * ny + j2) * nz + l2];
                    if ((a < 0) != (b < 0)) ++signEdges;
                    if (Math.Abs(a) > h || Math.Abs(b) > h) continue;
                    ++cand;
                    int changes = 0; bool prevNeg = a < 0;
                    for (int s = 1; s <= 16; ++s) {
                        double t = s / 16.0;
                        double fx = s == 16 ? b : f(bb.Min.x + (i + t * (i2 - i)) * h, bb.Min.y + (j + t * (j2 - j)) * h, bb.Min.z + (l + t * (l2 - l)) * h);
                        bool neg = fx < 0;
                        if (neg != prevNeg) ++changes;
                        prevNeg = neg;
                    }
                    if (changes >= 2) { ++multi; if ((a < 0) == (b < 0)) ++hidden; }
                }
            }
            row[k + "nodes_inside_inset"] = nodeNeg;     // nodes with f < 0, ie farther than d inside the part
            row[k + "sign_edges"] = signEdges;
            row[k + "candidate_edges"] = cand;
            row[k + "multi_edges"] = multi;
            row[k + "hidden_edges"] = hidden;
        }
        row["mc_ms"] = sw.ElapsedMilliseconds;
    }

    // #2625: the NotResolved case again at the suggested cell with the node limits raised (to the hard cap of 2^28 nodes): Empty, a result (thin part found) or still
    // NotResolved / GridTooLarge. Fields rt_*; the result's size and the band verdict only, no geometry.
    static void RetryAtSuggested(DMesh3 input, double signedDistance, double cell, Dictionary<string, object> row)
    {
        if (!(cell > 0)) return;
        var sw = Stopwatch.StartNew();
        try {
            var op = new MeshOffset(new DMesh3(input), signedDistance) { CellSize = cell, MaxGridNodes = 250000000, MaxRefinementNodes = 250000000 };
            op.Compute();
            row["rt_ms"] = sw.ElapsedMilliseconds;
            row["rt_status"] = op.ResultStatus.ToString();
            row["rt_cell"] = op.UsedCellSize;
            if (op.Result != null) {
                row["rt_tris"] = op.Result.TriangleCount;
                row["rt_closed"] = op.Result.IsClosed();
                row["rt_band_certified"] = op.BandCertified;
            }
        } catch (Exception e) { row["rt_status"] = "error"; row["rt_error"] = Head(e.GetType().Name + ": " + e.Message); }
    }

    // "convex 90" / "concave 90" / "flat" / "open": the dihedral angle of an input edge, as seen from outside the solid
    static string EdgeKind(DMesh3 m, int eid)
    {
        Index2i et = m.GetEdgeT(eid);
        if (et.b == DMesh3.InvalidID) return "open";
        Vector3d n1 = m.GetTriNormal(et.a), n2 = m.GetTriNormal(et.b);
        double ang = Math.Acos(Math.Max(-1.0, Math.Min(1.0, n1.Dot(n2)))) * 180 / Math.PI;
        Index2i ov = m.GetEdgeOpposingV(eid);
        bool convex = (m.GetVertex(ov.b) - m.GetVertex(m.GetEdgeV(eid).a)).Dot(n1) < 0;
        return ang < 1 ? "flat" : (convex ? "convex " : "concave ") + Math.Round(ang);
    }

    // The grid constants below are copies of MeshOffset.compute_once (default cell d / 4 = RelativeCellSize, margin = offset outward plus two cells, grid shift
    // of a fraction of a cell per axis so that no node sits on a symmetry plane); they must follow it, the benchmark cannot read the private values.
    // the nodes of the dense grid of MeshOffset (default cell d / 4, its margin and shift; MeshOffset.compute_once): what it would allocate
    static double DenseNodes(DMesh3 input, double signedDistance)
    {
        double ad = Math.Abs(signedDistance), h = 0.25 * ad, margin = Math.Max(signedDistance, 0) + 2 * h;
        AxisAlignedBox3d box = input.CachedBounds;
        Vector3d shift = new Vector3d(0.1371, 0.2713, 0.3891);
        double n = 1;
        for (int a = 0; a < 3; ++a) {
            double origin = box.Min[a] - margin - h * shift[a], far = box.Max[a] + margin;
            n *= Math.Ceiling((far - origin) / h) + 1;
        }
        return n;
    }

    // #2624 (the narrow-band design is described there): how many cells survive hierarchical Lipschitz pruning of F = d - sd (1-Lipschitz: a cell of
    // half-diagonal R can hold a zero only if |d - u| <= R or |d + u| <= R, u the unsigned distance at its centre, so no sign is needed). From a coarse grid of
    // the dense grid's lattice (cell h 2^K, at most about 32 cells per axis), every surviving cell is split in 8, down to the cell h. Rows: the cells that
    // survive at each level and the evaluations (one nearest-triangle query per centre) in all, the finest cells against the dense nodes, and the time.
    static void LipschitzProbe(DMesh3 input, double signedDistance, Dictionary<string, object> row)
    {
        var sw = Stopwatch.StartNew();
        double ad = Math.Abs(signedDistance), h = 0.25 * ad, margin = Math.Max(signedDistance, 0) + 2 * h;
        AxisAlignedBox3d box = input.CachedBounds;
        Vector3d shift = new Vector3d(0.1371, 0.2713, 0.3891);
        var origin = new Vector3d(); var n = new int[3];
        int maxN = 0;
        for (int a = 0; a < 3; ++a) {
            origin[a] = box.Min[a] - margin - h * shift[a];
            double cells = Math.Ceiling((box.Max[a] + margin - origin[a]) / h);   // cells per axis
            if (!(cells >= 1 && cells < 1e6)) { row["lip_skipped"] = "axis size"; return; }   // guard the int cast (also NaN)
            n[a] = (int)cells;
            maxN = Math.Max(maxN, n[a]);
        }
        int K = 0;
        while ((maxN >> K) > 32) ++K;
        var tree = new DMeshAABBTree3(input, autoBuild: true);
        // level L: cells of size h 2^L; start at L = K with all cells of the lattice that cover the box
        var cur = new List<(int, int, int)>();
        int[] m = new int[3];
        for (int a = 0; a < 3; ++a) m[a] = ((n[a] - 1) >> K) + 1;
        for (int i = 0; i < m[0]; ++i) for (int j = 0; j < m[1]; ++j) for (int l = 0; l < m[2]; ++l) cur.Add((i, j, l));
        long evals = 0;
        var perLevel = new List<long>();
        for (int L = K; L >= 0; --L) {
            double size = h * (1L << L), R = Math.Sqrt(3.0) / 2 * size * (1 + 1e-9) + 1e-12 * ad;
            double cap = ad + 2 * R;
            var keep = new bool[cur.Count];
            var curL = cur; int Lc = L;
            System.Threading.Tasks.Parallel.For(0, curL.Count, idx => {
                var (i, j, l) = curL[idx];
                var c = new Vector3d(origin.x + size * (i + 0.5), origin.y + size * (j + 0.5), origin.z + size * (l + 0.5));
                int t = tree.FindNearestTriangle(c, out double dsq, cap);
                double u = t == DMesh3.InvalidID ? cap : Math.Min(Math.Sqrt(dsq), cap);
                keep[idx] = Math.Abs(signedDistance - u) <= R || Math.Abs(signedDistance + u) <= R;
            });
            evals += cur.Count;
            var next = new List<(int, int, int)>();
            for (int q = 0; q < cur.Count; ++q) {
                if (!keep[q]) continue;
                var (i, j, l) = cur[q];
                if (L == 0) { next.Add((i, j, l)); continue; }
                for (int o = 0; o < 8; ++o) next.Add((2 * i + (o & 1), 2 * j + ((o >> 1) & 1), 2 * l + ((o >> 2) & 1)));
            }
            perLevel.Add(next.Count == 0 ? 0 : (L == 0 ? next.Count : next.Count / 8));
            cur = next;
            if (cur.Count == 0) break;
        }
        row["lip_levels"] = K + 1;
        row["lip_coarse_cells"] = (long)m[0] * m[1] * m[2];
        row["lip_survivors_per_level"] = perLevel;          // coarse to fine
        row["lip_finest_cells"] = perLevel.Count > 0 ? perLevel[perLevel.Count - 1] : 0L;
        row["lip_evaluations"] = evals;
        row["lip_ms"] = sw.ElapsedMilliseconds;
    }

    // triangles with an area below 1e-12 of the squared bounding box diagonal (the threshold of MeshRobustRepair.NotCleanReason)
    static int CountDegenerate(DMesh3 m)
    {
        double diag = m.CachedBounds.DiagonalLength;
        double floor = 1e-12 * diag * diag;
        int n = 0;
        foreach (int t in m.TriangleIndices()) if (m.GetTriArea(t) < floor) ++n;
        return n;
    }

    static bool AllFinite(DMesh3 m)
    {
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            if (double.IsNaN(p.x + p.y + p.z) || double.IsInfinity(p.x) || double.IsInfinity(p.y) || double.IsInfinity(p.z)) return false;
        }
        return true;
    }

    // MeshMiteredOffset of the same case within a budget; the Hausdorff distance between both results where it succeeded
    static void Reference(DMesh3 mesh, DMesh3 result, bool outward, double d, double budgetS, Dictionary<string, object> row)
    {
        var sw = Stopwatch.StartNew();
        MeshMiteredOffset mo = null;
        var task = Task.Run(() => {
            mo = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh), Mode = outward ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.Inward,
                Distance = d, MiterLimit = 4.0, SafeRounding = true, SimplifyFlatRegions = true };
            return mo.Compute();
        });
        if (!task.Wait(TimeSpan.FromSeconds(budgetS))) { row["ref_status"] = "timeout"; return; }
        if (task.IsFaulted) { row["ref_status"] = "error"; return; }
        row["ref_ms"] = sw.ElapsedMilliseconds;
        row["ref_status"] = mo.Status.ToString();
        if (mo.Status != MeshMiteredOffset.OffsetStatus.Success || mo.Result == null) return;
        row["ref_tris"] = mo.Result.TriangleCount;
        var deadline = Stopwatch.StartNew();
        var hd = new MeshHausdorffDistance(result, mo.Result) {
            Symmetric = true, RelativeTolerance = 1e-3, CertifiedUpper = true, MaxSubdivisions = 2000000,
            CancelF = () => deadline.Elapsed.TotalSeconds > 60 };
        hd.Compute();
        row["hd_ms"] = deadline.ElapsedMilliseconds;
        row["hd_over_d"] = hd.UpperBound / d;
        row["hd_converged"] = hd.Converged;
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
        // System.Text.Json throws on NaN and infinity (eg BandDeviation of an uncertified result): such a value is written as null
        foreach (var k in new List<string>(row.Keys))
            if (row[k] is double x && !double.IsFinite(x)) row[k] = null;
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
