using System.Reflection;
using System.Linq;
// MeshOffset (signed distance field + dual contouring) on real solids (Thingi10K). One process = one case (mesh, mode, distance as a fraction
// of the bounding box diagonal); the case prints exactly one JSON row. The row holds ids, sizes, verdicts, counts and times, never a coordinate
// or a mesh. The driver is thingi_sdf_offset.py (README.md), which reuses the planning, fetching and running of ../MeshMiteredOffsetThingi.
//
//   MeshOffsetThingi <mesh> <Outward|Inward> <fraction> [--no-ref] [--ref-budget S] [--band-tol F]
//   --band-tol F  (a test hook) BandTolerance = F * |Distance| instead of half a cell: F small makes a case band-uncertified, for the diag_* fields
//
// verdict:
//   ok            Success, closed, finite, MeshRobustRepair.NotCleanReason empty (no degenerate triangle; self-intersection pass skipped above 1M tris, logged as not_clean_check=skipped_size), SelfIntersectionFree and BandCertified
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
    const int NotCleanSelfIntMaxTris = 1_000_000;   // #3193: above 1M tris skip NotCleanReason's self-intersection pass and trust MeshOffset.SelfIntersectionFree
    static double bandTolOverD = 0;
    static bool optRefine, optFallback, optCoarser, optRepairFirst, optLfs;      // (--refine, --fallback, --coarser, --repair-first, --lfs)
    static bool plainDefaults;                // (--plain-defaults: the library defaults, RefineMissingSurface on; run 2 of #4466)
    static string dumpPath;                  // (--dump <file>: the Success result as a G3M1 file for the shared checker, benchmarks/OffsetBlackbox)

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length == 2 && args[0] == "--selfint")
            return SelfIntersectionCheck(args[1]);
        if (args.Length > 0 && args[0] == "--notclean-selftest")
            return RunNotCleanSelfTest();
        if (args.Length > 0 && args[0] == "--lfs-canary")
            return RunLfsCanaries();
        if (args.Length > 0 && args[0] == "--canary") {
            optRefine = Array.IndexOf(args, "--refine") >= 0;
            optFallback = Array.IndexOf(args, "--fallback") >= 0;
            optCoarser = Array.IndexOf(args, "--coarser") >= 0;
            return RunCanaries();
        }
        if (args.Length < 3) {
            Console.Error.WriteLine("usage: MeshOffsetThingi <mesh> <Outward|Inward> <fraction> [--no-ref] [--ref-budget S] [--dump f] [--refine] [--fallback] [--coarser] [--repair-first] [--lfs]  |  --canary [--refine] [--fallback] [--coarser]  |  --lfs-canary  |  --notclean-selftest  |  --selfint <file.g3m1>");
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
        optRefine = Array.IndexOf(args, "--refine") >= 0; optFallback = Array.IndexOf(args, "--fallback") >= 0;
        optCoarser = Array.IndexOf(args, "--coarser") >= 0; optRepairFirst = Array.IndexOf(args, "--repair-first") >= 0;
        optLfs = Array.IndexOf(args, "--lfs") >= 0;
        plainDefaults = Array.IndexOf(args, "--plain-defaults") >= 0;
        int di = Array.IndexOf(args, "--dump");
        if (di >= 0 && di + 1 < args.Length) dumpPath = args[di + 1];
        var row = new Dictionary<string, object> { ["id"] = id, ["mode"] = args[1], ["fraction"] = frac };

        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        if (optRepairFirst) {
            try {
                var rsw = Stopwatch.StartNew();
                var repair = new MeshRobustRepair(new DMesh3(mesh)) { CheckSelfIntersections = true };
                bool rok = repair.Apply();
                row["rep_repair_ms"] = rsw.ElapsedMilliseconds;
                row["rep_repair_ok"] = rok;
                row["rep_repair_tris_in"] = mesh.TriangleCount;
                if (!rok || repair.Mesh == null || repair.Mesh.TriangleCount == 0) {
                    row["error"] = "repair failed";
                    Emit(row, "repair-failed");
                    return 0;
                }
                mesh = repair.Mesh;
            } catch (Exception e) {
                row["error"] = Head(e.GetType().Name + ": " + e.Message);
                string inner = InnerSummary(e);
                if (inner != null) row["inner"] = inner;
                Emit(row, "repair-failed");
                return 0;
            }
        }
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
            if (optLfs) {
                double usedCell = op.UsedCellSize > 0 ? op.UsedCellSize : 0.25 * d;
                double bandTol = op.BandTolerance > 0 ? op.BandTolerance : 0.5 * usedCell;
                ComputeLfs(mesh, usedCell, d, bandTol, row);
            }
            if (Array.IndexOf(args, "--mc-probe") >= 0 && !outward) MultiCrossingProbe(mesh, op.UsedCellSize > 0 ? op.UsedCellSize : d, d, row);   // (a test hook: the probe on any Inward case)
            if (v == "refused-input" && !optRepairFirst) {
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
                    string inner = InnerSummary(e);
                    if (inner != null) row["rep_inner"] = inner;
                }
            }
            if (wantRef && v == "ok" && op?.Result != null)
                Reference(mesh, op.Result, outward, d, refBudget, row);
            Emit(row, v);
        }
        catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            string inner = InnerSummary(e);
            if (inner != null) row["inner"] = inner;
            Emit(row, "error");
        }
        // an abandoned reference computation (budget) must not keep the process alive
        Environment.Exit(0);
        return 0;
    }

    // the result written for the black-box checker must be the one of the library defaults (#4466): every public settable field and property of the object used is compared
    // with a freshly constructed one, each difference is printed, and one that is not registered stops the run
    static readonly string[] RegisteredDifferences = { };
    static void StopUnlessDefaults(object used, object fresh)
    {
        const BindingFlags all = BindingFlags.Public | BindingFlags.Instance;
        var settings = used.GetType().GetFields(all).Where(f => !f.IsInitOnly).Select(f => (f.Name, Get: (Func<object, object>)f.GetValue))
            .Concat(used.GetType().GetProperties(all).Where(q => q.CanWrite && q.CanRead && q.GetSetMethod() != null && q.GetIndexParameters().Length == 0)
                .Select(q => (q.Name, Get: (Func<object, object>)q.GetValue))).ToList();
        if (settings.Count == 0) throw new InvalidOperationException("no settings found to compare");
        int unregistered = 0;
        foreach (var (name, get) in settings) {
            object a = get(used), b = get(fresh);
            bool same = a is DMesh3 && b is DMesh3 || Equals(a, b)
                || a is System.Collections.IEnumerable x && a is not string && b is System.Collections.IEnumerable y && x.Cast<object>().SequenceEqual(y.Cast<object>());
            if (same) continue;
            Console.Error.WriteLine($"setting differs from the default: {name} = {a ?? "null"}, default {b ?? "null"}");
            if (!RegisteredDifferences.Contains(name)) ++unregistered;
        }
        Console.Error.WriteLine($"settings compared with a fresh {used.GetType().Name}: {settings.Count}, unregistered differences: {unregistered}");
        if (unregistered > 0) Environment.Exit(3);
    }

    // MeshOffset on a copy; fills the row (prefix p) and the raw verdict
    static MeshOffset RunOffset(DMesh3 input, double signedDistance, Dictionary<string, object> row, string p)
    {
        var sw = Stopwatch.StartNew();
        var op = new MeshOffset(new DMesh3(input), signedDistance);
        if (!plainDefaults || p != "") op.RefineMissingSurface = false;      // (RefineMissing below runs the default)
        if (bandTolOverD > 0 && p == "") op.BandTolerance = bandTolOverD * Math.Abs(signedDistance);
        if (p == "") { op.RefineUncertified = optRefine; op.FallbackToFinerCell = optFallback; op.AllowCoarserCell = optCoarser; }
        if (p == "" && dumpPath != null) StopUnlessDefaults(op, new MeshOffset(new DMesh3(input), signedDistance));
        bool ok = op.Compute();
        row[p + "ms"] = sw.ElapsedMilliseconds;
        var st = op.ResultStatus;
        row[p + "status"] = st.ToString();
        row[p + "cell"] = op.UsedCellSize;
        if (p == "") {
            row["dense_nodes"] = DenseNodes(input, signedDistance);
            // MeshOffset computes a part around the origin where a coordinate of its centre is beyond 16 extents; the way back then adds a rounding to its bounds
            AxisAlignedBox3d b = input.CachedBounds;
            row["centre_over_extent"] = b.Center.Abs.Max / Math.Max(b.MaxDim, Math.Abs(signedDistance));
        }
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
            if (p == "" && dumpPath != null) DumpG3M1(res, dumpPath);
            row[p + "res_tris"] = res.TriangleCount;
            row[p + "res_verts"] = res.VertexCount;
            row[p + "self_intersection_free"] = op.SelfIntersectionFree;
            row[p + "band_certified"] = op.BandCertified;
            row[p + "band_deviation_over_d"] = op.BandDeviation / dd;
            row[p + "uncertified_tris"] = op.UncertifiedTriangles;
            bool closed = res.IsClosed();
            bool finite = AllFinite(res);
            var (notClean, notCleanCheck) = CheckNotClean(res, closed, finite);
            row[p + "not_clean_check"] = notCleanCheck;
            row[p + "degenerate_tris"] = CountDegenerate(res);
            var defects = new List<string>();
            if (!closed) defects.Add("not-closed");
            if (!finite) defects.Add("non-finite");
            if (!string.IsNullOrEmpty(notClean)) { defects.Add("not-clean"); row[p + "not_clean"] = Head(notClean); }
            if (!op.SelfIntersectionFree) defects.Add("intersecting");
            row[p + "surface_complete"] = op.SurfaceComplete;
            row[p + "missing_points"] = op.MissingPoints;
            row[p + "missing_thin_points"] = op.MissingThinPoints;
            row[p + "missing_thin_distance_over_d"] = op.MissingThinDistance / dd;
            row[p + "missing_distance_over_d"] = op.MissingDistance / dd;
            row[p + "missing_bound_over_d"] = op.MissingBound / dd;
            bool band = op.BandCertified || op.UncertifiedTriangles == 0;      // (the certificate needs both: the result near the offset surface, and all of that surface there)
            if (!band) defects.Add("band-uncertified");
            if (!op.SurfaceComplete) defects.Add("missing-surface");
            if (p == "" && !op.SurfaceComplete) RefineMissing(input, op, signedDistance, row);
            if (defects.Count > 0) {
                verdict = "defect"; row[p + "defects"] = string.Join(",", defects);
                if (p == "" && !band) BandDiagnostics(input, op, signedDistance, row);
            }
            else verdict = "ok";
        }
        row[p + "verdict_raw"] = verdict;
        if (p != "") row[p + "verdict"] = verdict;
        return op;
    }

    // #2623: the same case with RefineMissingSurface, where the result without it does not hold all of the offset surface: what comes back, and its cost in the same process (rm_*)
    static void RefineMissing(DMesh3 input, MeshOffset plain, double signedDistance, Dictionary<string, object> row)
    {
        double dd = Math.Abs(signedDistance);
        row["peak_mb"] = PeakMB();
        var sw = Stopwatch.StartNew();
        try {
            var op = new MeshOffset(new DMesh3(input), signedDistance) { BandTolerance = plain.BandTolerance, RefineMissingSurface = true,
                RefineUncertified = optRefine, FallbackToFinerCell = optFallback, AllowCoarserCell = optCoarser };
            op.Compute();
            row["rm_ms"] = sw.ElapsedMilliseconds;
            row["rm_peak_mb"] = PeakMB();
            row["rm_status"] = op.ResultStatus.ToString();
            if (op.Result == null) return;
            row["rm_tris"] = op.Result.TriangleCount;
            row["rm_band_certified"] = op.BandCertified;
            row["rm_uncertified_tris"] = op.UncertifiedTriangles;
            row["rm_surface_complete"] = op.SurfaceComplete;
            row["rm_missing_points"] = op.MissingPoints;
            row["rm_missing_distance_over_d"] = op.MissingDistance / dd;
            row["rm_missing_bound_over_d"] = op.MissingBound / dd;
            row["rm_factor"] = op.MissingRefineFactor;
            row["rm_reject"] = op.RefineRejectReason;
            row["rm_self_intersection_free"] = op.SelfIntersectionFree;
            row["rm_clean"] = op.Result.IsClosed() && string.IsNullOrEmpty(CheckNotClean(op.Result, true, AllFinite(op.Result)).Item1);
        } catch (Exception e) { row["rm_status"] = "error"; row["rm_error"] = Head(e.GetType().Name + ": " + e.Message); }
    }
    static double PeakMB() { using (var me = Process.GetCurrentProcess()) return Math.Round(me.PeakWorkingSet64 / 1048576.0); }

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

    static string NotCleanCheckMode(int triCount, bool closed, bool finite)
    {
        if (!closed || !finite) return "skipped_open_or_nonfinite";
        return triCount <= NotCleanSelfIntMaxTris ? "full" : "skipped_size";
    }

    static (string reason, string checkMode) CheckNotClean(DMesh3 res, bool closed, bool finite)
    {
        string mode = NotCleanCheckMode(res.TriangleCount, closed, finite);
        if (mode == "skipped_open_or_nonfinite") return ("", mode);
        string reason = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: mode == "full");
        return (reason, mode);
    }

    static int RunNotCleanSelfTest()
    {
        bool allPass = true;
        void Record(string name, int tris, string mode, string reason, int degen, bool ok, Dictionary<string, object> extra = null)
        {
            var row = new Dictionary<string, object> {
                ["selftest"] = true, ["id"] = name, ["tris"] = tris,
                ["not_clean_check"] = mode, ["not_clean"] = reason, ["degenerate_tris"] = degen,
                ["pass"] = ok
            };
            if (extra != null) foreach (var kv in extra) row[kv.Key] = kv.Value;
            if (!ok) allPass = false;
            Emit(row, ok ? "ok" : "fail");
        }

        // Exact threshold boundary (kills <= -> < and shifted threshold constants).
        bool bAtCap = NotCleanCheckMode(1_000_000, true, true) == "full";
        bool bAboveCap = NotCleanCheckMode(1_000_001, true, true) == "skipped_size";
        bool bNonFinite = NotCleanCheckMode(12, true, false) == "skipped_open_or_nonfinite";
        bool bOpen = NotCleanCheckMode(12, false, true) == "skipped_open_or_nonfinite";
        Record("threshold-boundary", 1_000_000, "full/skipped_size", "", 0, bAtCap && bAboveCap && bNonFinite && bOpen,
            new Dictionary<string, object> { ["at_cap"] = bAtCap, ["above_cap"] = bAboveCap, ["non_finite"] = bNonFinite, ["open"] = bOpen });

        DMesh3 cube = MakeBox(0, 0, 0, 100, 100, 100);
        bool cClosed = cube.IsClosed(), cFinite = AllFinite(cube);
        var (cReason, cMode) = CheckNotClean(cube, cClosed, cFinite);
        int cDegen = CountDegenerate(cube);
        Record("cube-below-cap", cube.TriangleCount, cMode, cReason, cDegen,
            cClosed && cFinite && cMode == "full" && string.IsNullOrEmpty(cReason) && cDegen == 0);

        // Closed self-intersecting two-box mesh below cap (kills disabling checkSelfIntersections when mode == "full").
        DMesh3 overlap = MakeBox(0, 0, 0, 10, 10, 10);
        MeshEditor.Append(overlap, MakeBox(5, 5, 5, 15, 15, 15));
        bool xClosed = overlap.IsClosed(), xFinite = AllFinite(overlap);
        var (xReason, xMode) = CheckNotClean(overlap, xClosed, xFinite);
        int xDegen = CountDegenerate(overlap);
        Record("overlap-below-cap", overlap.TriangleCount, xMode, xReason, xDegen,
            xClosed && xFinite && xMode == "full" && xReason == "self-intersections" && xDegen == 0);

        DMesh3 openCube = MakeBox(0, 0, 0, 100, 100, 100);
        openCube.RemoveTriangle(0);
        bool oClosed = openCube.IsClosed(), oFinite = AllFinite(openCube);
        var (oReason, oMode) = CheckNotClean(openCube, oClosed, oFinite);
        int oDegen = CountDegenerate(openCube);
        Record("open-cube", openCube.TriangleCount, oMode, oReason, oDegen,
            !oClosed && oFinite && oMode == "skipped_open_or_nonfinite" && string.IsNullOrEmpty(oReason) && oDegen == 0);

        var sw = Stopwatch.StartNew();
        DMesh3 torus = MakeTorus(100.0, 20.0, 708, 708);   // 708 * 708 * 2 = 1,002,528 tris (> 1,000,000)
        bool tClosed = torus.IsClosed(), tFinite = AllFinite(torus);
        var (tReason, tMode) = CheckNotClean(torus, tClosed, tFinite);
        int tDegen = CountDegenerate(torus);
        var lfsRow = new Dictionary<string, object>();
        ComputeLfs(torus, 1.0, 4.0, 0.5, lfsRow);
        bool lfsOk = !lfsRow.ContainsKey("lfs_error") && lfsRow.TryGetValue("lfs_vol_thickness", out object vt) && vt is double v && double.IsFinite(v);
        lfsRow["ms"] = sw.ElapsedMilliseconds;
        lfsRow["lfs_ok"] = lfsOk;
        Record("torus-above-cap", torus.TriangleCount, tMode, tReason, tDegen,
            torus.TriangleCount > NotCleanSelfIntMaxTris && tClosed && tFinite && tMode == "skipped_size" && string.IsNullOrEmpty(tReason) && tDegen == 0 && lfsOk,
            lfsRow);

        return allPass ? 0 : 1;
    }

    static DMesh3 MakeTorus(double majorR, double minorR, int nu, int nv)
    {
        var m = new DMesh3(false, false, false, false);
        var vids = new int[nu * nv];
        for (int i = 0; i < nu; i++) {
            double u = 2.0 * Math.PI * i / nu;
            double cu = Math.Cos(u), su = Math.Sin(u);
            for (int j = 0; j < nv; j++) {
                double v = 2.0 * Math.PI * j / nv;
                double r = majorR + minorR * Math.Cos(v);
                vids[i * nv + j] = m.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
            }
        }
        for (int i = 0; i < nu; i++) {
            int i1 = (i + 1) % nu;
            for (int j = 0; j < nv; j++) {
                int j1 = (j + 1) % nv;
                int a = vids[i * nv + j];
                int b = vids[i1 * nv + j];
                int c = vids[i1 * nv + j1];
                int d = vids[i * nv + j1];
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
        }
        return m;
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

    static string Head(string s, int max = 160)
    {
        if (string.IsNullOrEmpty(s)) return "";
        int nl = s.IndexOfAny(new[] { '\r', '\n' });
        if (nl >= 0) s = s.Substring(0, nl);
        return s.Length > max ? s.Substring(0, max) : s;
    }

    static string InnerSummary(Exception e, int maxParts = 3)
    {
        if (e == null || e.InnerException == null) return null;
        var parts = new List<string>();
        var queue = new Queue<Exception>();
        if (e is AggregateException root) {
            foreach (Exception inner in root.Flatten().InnerExceptions)
                queue.Enqueue(inner);
        } else {
            queue.Enqueue(e.InnerException);
        }
        while (queue.Count > 0 && parts.Count < maxParts) {
            Exception cur = queue.Dequeue();
            if (cur is AggregateException agg) {
                foreach (Exception inner in agg.Flatten().InnerExceptions)
                    queue.Enqueue(inner);
                continue;
            }
            parts.Add(Head(cur.GetType().Name + ": " + cur.Message, 120));
            if (cur.InnerException != null) queue.Enqueue(cur.InnerException);
        }
        return parts.Count > 0 ? Head(string.Join(" | ", parts), 360) : null;
    }

    // G3M1: 4 bytes "G3M1", int64 vertex count, int64 triangle count, float64 x y z per vertex, int32 a b c per triangle (compacted indices), little endian
    static void DumpG3M1(DMesh3 m, string file)
    {
        var map = new int[m.MaxVertexID];
        int nv = 0;
        foreach (int v in m.VertexIndices()) map[v] = nv++;
        using var w = new BinaryWriter(File.Create(file));
        w.Write(new[] { (byte)'G', (byte)'3', (byte)'M', (byte)'1' });
        w.Write((long)nv); w.Write((long)m.TriangleCount);
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); }
        foreach (int t in m.TriangleIndices()) { Index3i tri = m.GetTriangle(t); w.Write(map[tri.a]); w.Write(map[tri.b]); w.Write(map[tri.c]); }
    }

    // --selfint <G3M1 file>: the exact count of intersecting triangle pairs of the library (MeshRepairMetrics.SelfIntersections: ExactTriangleIntersection, pairs that
    // share a vertex or an edge included where they intersect beyond it, degenerate triangles skipped), counted up to a limit; the shared checker of benchmarks/OffsetBlackbox
    static int SelfIntersectionCheck(string file)
    {
        using var r = new BinaryReader(File.OpenRead(file));
        if (r.ReadByte() != 'G' || r.ReadByte() != '3' || r.ReadByte() != 'M' || r.ReadByte() != '1') { Console.Error.WriteLine("not a G3M1 file"); return 3; }
        long nv = r.ReadInt64(), nt = r.ReadInt64();
        var m = new DMesh3(false, false, false, false);
        for (long i = 0; i < nv; ++i) { double x = r.ReadDouble(), y = r.ReadDouble(), z = r.ReadDouble(); m.AppendVertex(new Vector3d(x, y, z)); }
        for (long i = 0; i < nt; ++i) { int a = r.ReadInt32(), b = r.ReadInt32(), c = r.ReadInt32(); m.AppendTriangle(a, b, c); }      // (a triangle that DMesh3 refuses, a third on an edge, is missing from tris: the checker then does not trust the count)
        const int limit = 100000;
        int pairs = MeshRepairMetrics.SelfIntersectionsAtMost(m, limit);
        Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["selfint_pairs"] = pairs, ["capped"] = pairs > limit, ["tris"] = (long)m.TriangleCount, ["tris_in_file"] = nt }));
        return 0;
    }

    // Procedural canaries for #3134: cube [0,100]^3, icosphere R=50 (subdiv 3), and thin plate [0,100]x[0,100]x[0,1].
    // Any failure (wrong verdict, non-clean, uncertified, or >= 20 s) returns exit code 1 to void the shard.
    static int RunCanaries()
    {
        var cases = new (string name, DMesh3 mesh, string mode, double frac, string expect)[] {
            ("canary-cube", MakeBox(0, 0, 0, 100, 100, 100), "Outward", 0.02, "ok"),
            ("canary-cube", MakeBox(0, 0, 0, 100, 100, 100), "Inward", 0.02, "ok"),
            ("canary-icosphere", MakeIcosphere(50.0, 3), "Outward", 0.02, "ok"),
            ("canary-icosphere", MakeIcosphere(50.0, 3), "Inward", 0.02, "ok"),
            ("canary-thin-plate", MakeBox(0, 0, 0, 100, 100, 1), "Inward", 0.02, "empty"),
        };
        bool allPass = true;
        foreach (var c in cases) {
            double diag = c.mesh.CachedBounds.DiagonalLength;
            double d = c.frac * diag;
            var row = new Dictionary<string, object> {
                ["canary"] = true, ["id"] = c.name, ["mode"] = c.mode, ["fraction"] = c.frac,
                ["tris"] = c.mesh.TriangleCount, ["distance"] = d, ["expected"] = c.expect
            };
            string v;
            try {
                RunOffset(c.mesh, c.mode == "Outward" ? d : -d, row, "");
                v = (string)row["verdict_raw"];
                row.Remove("verdict_raw");
            } catch (Exception e) {
                row["error"] = Head(e.GetType().Name + ": " + e.Message);
                string inner = InnerSummary(e);
                if (inner != null) row["inner"] = inner;
                v = "error";
            }
            long ms = row.TryGetValue("ms", out object mv) ? (long)mv : long.MaxValue;
            bool pass = v == c.expect && ms < 20000;
            row["canary_pass"] = pass;
            if (!pass) allPass = false;
            Emit(row, v);
        }
        return allPass ? 0 : 1;
    }

    // K4 Step 0 (#3134): coordinate-free local feature size (LFS) estimate and ratios against cell / |d| / band tolerance.
    // Never changes the offset verdict; catches and logs any error under lfs_error.
    static void ComputeLfs(DMesh3 mesh, double usedCell, double absD, double bandTol, Dictionary<string, object> row)
    {
        var sw = Stopwatch.StartNew();
        try {
            double diag = mesh.CachedBounds.DiagonalLength;
            Vector3d center = mesh.CachedBounds.Center;
            // 1. Volumetric thickness: 2 * |V| / A (same definition as AlphaWrapEstimate), centered for numerical stability.
            double vol6 = 0, area = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                Vector3d ac = a - center, bc = b - center, cc = c - center;
                vol6 += ac.Dot(bc.Cross(cc));
                area += 0.5 * (b - a).Cross(c - a).Length;
            }
            double volThick = area > 0 ? (2.0 * Math.Abs(vol6) / 6.0) / area : double.NaN;
            row["lfs_vol_thickness"] = volThick;

            // 2. Edge lengths.
            var edges = new List<double>(mesh.EdgeCount);
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                double len = mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                if (len > 0 && double.IsFinite(len)) edges.Add(len);
            }
            edges.Sort();
            double edgeMin = edges.Count > 0 ? edges[0] : double.NaN;
            double edgeP05 = Quantile(edges, 0.05);
            double edgeP50 = Quantile(edges, 0.50);
            row["lfs_edge_min"] = edgeMin;
            row["lfs_edge_p05"] = edgeP05;
            row["lfs_edge_p50"] = edgeP50;

            // 3. Convex dihedral half-angles (skips flat creases < 1 deg exterior normal turn so tessellation flats do not hide creases).
            var convexHalfDeg = new List<double>();
            int openEdges = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) { openEdges++; continue; }
                Vector3d n1 = mesh.GetTriNormal(et.a), n2 = mesh.GetTriNormal(et.b);
                if (!(n1.LengthSquared >= 1e-24) || !(n2.LengthSquared >= 1e-24)) continue;
                double dot = Math.Max(-1.0, Math.Min(1.0, n1.Dot(n2)));
                double extDeg = Math.Acos(dot) * 180.0 / Math.PI;
                if (!(extDeg >= 1.0)) continue;
                Index2i ov = mesh.GetEdgeOpposingV(eid);
                Vector3d p0 = mesh.GetVertex(mesh.GetEdgeV(eid).a);
                bool convex = (mesh.GetVertex(ov.b) - p0).Dot(n1) < 0;
                if (!convex) continue;
                double halfDeg = Math.Max(0.0, 0.5 * (180.0 - extDeg));
                convexHalfDeg.Add(halfDeg);
            }
            convexHalfDeg.Sort();
            row["lfs_open_edges"] = openEdges;
            row["lfs_convex_crease_count"] = convexHalfDeg.Count;
            double minHalfDeg = convexHalfDeg.Count > 0 ? convexHalfDeg[0] : double.NaN;
            double p05HalfDeg = Quantile(convexHalfDeg, 0.05);
            row["lfs_min_convex_half_angle_deg"] = minHalfDeg;
            row["lfs_p05_convex_half_angle_deg"] = p05HalfDeg;

            // 4. Connected components (edge-connected shells via iterative DFS) and smallest component diagonal.
            var visited = new bool[mesh.MaxTriangleID];
            var stack = new Stack<int>();
            int compCount = 0;
            double minCompDiag = double.PositiveInfinity;
            foreach (int seed in mesh.TriangleIndices()) {
                if (visited[seed]) continue;
                compCount++;
                visited[seed] = true;
                stack.Push(seed);
                AxisAlignedBox3d cb = AxisAlignedBox3d.Empty;
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    mesh.GetTriVertices(t, ref a, ref b, ref c);
                    cb.Contain(a); cb.Contain(b); cb.Contain(c);
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    if (nbrs.a != DMesh3.InvalidID && !visited[nbrs.a]) { visited[nbrs.a] = true; stack.Push(nbrs.a); }
                    if (nbrs.b != DMesh3.InvalidID && !visited[nbrs.b]) { visited[nbrs.b] = true; stack.Push(nbrs.b); }
                    if (nbrs.c != DMesh3.InvalidID && !visited[nbrs.c]) { visited[nbrs.c] = true; stack.Push(nbrs.c); }
                }
                double cd = cb.DiagonalLength;
                if (double.IsFinite(cd) && cd < minCompDiag) minCompDiag = cd;
            }
            bool validCompDiag = compCount > 0 && double.IsFinite(minCompDiag);
            row["lfs_comp_count"] = compCount;
            row["lfs_min_comp_diag"] = validCompDiag ? minCompDiag : double.NaN;
            row["lfs_min_comp_diag_over_diag"] = (validCompDiag && diag > 0) ? minCompDiag / diag : double.NaN;

            // 5. Inscribed-sphere wall thickness (<= 20k tris, 10 s cap so LFS never dominates shard wall time).
            double wallMin = double.NaN, wallP05 = double.NaN, wallP50 = double.NaN;
            if (mesh.TriangleCount > 20000) {
                row["lfs_wall_skipped"] = true;
            } else {
                var wsw = Stopwatch.StartNew();
                bool timedOut = false;
                var wt = new MeshWallThickness(mesh) {
                    Method = MeshWallThickness.Methods.InscribedSphere,
                    ComputeVertices = false,
                    ComputeTriangles = true,
                    MaxBallIterations = 100,
                    SeparationAngle = 30.0,
                    CancelF = () => { if (wsw.Elapsed.TotalSeconds > 10.0) { Volatile.Write(ref timedOut, true); return true; } return false; }
                };
                bool wtOk = wt.Compute();
                bool cancelled = Volatile.Read(ref timedOut) || !wtOk;
                row["lfs_wall_ms"] = wsw.ElapsedMilliseconds;
                row["lfs_wall_cancelled"] = cancelled;
                var vals = new List<double>();
                int nanCount = 0;
                if (wt.TriangleThickness != null) {
                    foreach (int t in mesh.TriangleIndices()) {
                        double v = wt.TriangleThickness[t];
                        if (v > 0 && double.IsFinite(v)) vals.Add(v);
                        else nanCount++;
                    }
                }
                row["lfs_wall_samples"] = vals.Count;
                row["lfs_wall_nan"] = nanCount;
                // Do not publish partial thread-schedule-dependent stats when cancelled.
                if (!cancelled && vals.Count > 0) {
                    vals.Sort();
                    wallMin = vals[0];
                    wallP05 = Quantile(vals, 0.05);
                    wallP50 = Quantile(vals, 0.50);
                }
                row["lfs_wall_min"] = wallMin;
                row["lfs_wall_p05"] = wallP05;
                row["lfs_wall_p50"] = wallP50;
            }

            // 6. Scale-vs-LFS ratios (higher = scale coarser than feature; for min_comp_diag_over_diag lower = more disparity).
            if (usedCell > 0) {
                row["cell_over_lfs_wall_min"] = wallMin > 0 ? usedCell / wallMin : double.NaN;
                row["cell_over_lfs_wall_p05"] = wallP05 > 0 ? usedCell / wallP05 : double.NaN;
                row["cell_over_lfs_wall_p50"] = wallP50 > 0 ? usedCell / wallP50 : double.NaN;
                row["cell_over_lfs_edge_p05"] = edgeP05 > 0 ? usedCell / edgeP05 : double.NaN;
            }
            if (absD > 0) {
                row["d_over_lfs_wall_p50"] = wallP50 > 0 ? absD / wallP50 : double.NaN;
                row["d_over_lfs_vol"] = volThick > 0 ? absD / volThick : double.NaN;
                if (usedCell > 0 && minHalfDeg > 1e-4)
                    row["lfs_acute_tip_over_d"] = usedCell / (2.0 * Math.Tan(minHalfDeg * Math.PI / 180.0)) / absD;
                else
                    row["lfs_acute_tip_over_d"] = double.NaN;
            }
            if (bandTol > 0)
                row["tol_over_lfs_wall_min"] = wallMin > 0 ? bandTol / wallMin : double.NaN;
        } catch (Exception e) {
            row["lfs_error"] = Head(e.GetType().Name + ": " + e.Message);
            string inner = InnerSummary(e);
            if (inner != null) row["lfs_inner"] = inner;
        }
        row["lfs_ms"] = sw.ElapsedMilliseconds;
    }

    static double Quantile(List<double> sorted, double q)
    {
        if (sorted == null || sorted.Count == 0) return double.NaN;
        double pos = q * (sorted.Count - 1);
        int i = (int)pos;
        double f = pos - i;
        return i + 1 < sorted.Count ? sorted[i] * (1.0 - f) + sorted[i + 1] * f : sorted[i];
    }

    // Known-answer procedural canaries for K4 Step 0 (--lfs-canary).
    static int RunLfsCanaries()
    {
        bool allPass = true;
        bool Check(string name, DMesh3 mesh, Func<Dictionary<string, object>, (bool ok, string detail)> pred)
        {
            double diag = mesh.CachedBounds.DiagonalLength;
            double d = 0.02 * diag;
            double cell = 0.25 * d;
            var row = new Dictionary<string, object> {
                ["lfs_canary"] = true, ["id"] = name, ["tris"] = mesh.TriangleCount
            };
            ComputeLfs(mesh, cell, d, 0.5 * cell, row);
            var (ok, detail) = pred(row);
            bool clean = ok && !row.ContainsKey("lfs_error") && row.TryGetValue("lfs_wall_cancelled", out object wc) && wc is false;
            row["canary_pass"] = clean;
            row["check"] = detail;
            if (!clean) allPass = false;
            Emit(row, clean ? "ok" : "fail");
            return clean;
        }
        bool DIn(Dictionary<string, object> r, string k, double lo, double hi)
            => r.TryGetValue(k, out object v) && v is double x && double.IsFinite(x) && x >= lo && x <= hi;
        bool IEq(Dictionary<string, object> r, string k, int want)
            => r.TryGetValue(k, out object v) && v is int x && x == want;

        Check("lfs-cube-100", MakeBox(0, 0, 0, 100, 100, 100), r => (
            IEq(r, "lfs_comp_count", 1) && IEq(r, "lfs_open_edges", 0) &&
            DIn(r, "lfs_vol_thickness", 33.0, 33.7) &&
            DIn(r, "lfs_min_convex_half_angle_deg", 44.5, 45.5) &&
            DIn(r, "lfs_wall_p50", 65.0, 68.0),   // 12-tri cube: triangle centroids sit L/3 from adjacent face -> inscribed sphere diameter 2L/3 = 66.67
            "comp=1 open=0 vol~33.33 half~45 wall_p50~66.67"));

        Check("lfs-thin-slab-2", MakeBox(0, 0, 0, 100, 100, 2), r => (
            IEq(r, "lfs_comp_count", 1) && IEq(r, "lfs_open_edges", 0) &&
            DIn(r, "lfs_wall_min", 1.25, 1.45) &&  // 12-tri slab: side-face centroids sit t/3 from top/bottom -> inscribed sphere diameter 2t/3 = 1.333
            DIn(r, "lfs_vol_thickness", 1.8, 2.05),
            "comp=1 open=0 wall_min~1.333 vol~1.92"));

        Check("lfs-two-part-disparity", MakeTwoPartBox(), r => (
            IEq(r, "lfs_comp_count", 2) && IEq(r, "lfs_open_edges", 0) &&
            DIn(r, "lfs_min_comp_diag_over_diag", 0.008, 0.012),
            "comp=2 open=0 min_comp_diag_over_diag~0.0099"));

        Check("lfs-acute-wedge-30deg", MakeWedge(100, 15.0, 50), r => (
            IEq(r, "lfs_comp_count", 1) && IEq(r, "lfs_open_edges", 0) &&
            DIn(r, "lfs_min_convex_half_angle_deg", 14.5, 15.5),
            "comp=1 open=0 min_convex_half_angle_deg~15"));

        return allPass ? 0 : 1;
    }

    static DMesh3 MakeTwoPartBox()
    {
        DMesh3 m = MakeBox(0, 0, 0, 100, 100, 100);
        DMesh3 small = MakeBox(200, 200, 200, 202, 202, 202);
        MeshEditor.Append(m, small);
        return m;
    }

    static DMesh3 MakeWedge(double length, double halfAngleDeg, double height)
    {
        double h = length * Math.Tan(halfAngleDeg * Math.PI / 180.0);
        var m = new DMesh3(false, false, false, false);
        int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
        int b0 = m.AppendVertex(new Vector3d(length, -h, 0));
        int c0 = m.AppendVertex(new Vector3d(length, h, 0));
        int a1 = m.AppendVertex(new Vector3d(0, 0, height));
        int b1 = m.AppendVertex(new Vector3d(length, -h, height));
        int c1 = m.AppendVertex(new Vector3d(length, h, height));
        int[][] tris = {
            new[] { a0, c0, b0 }, // -Z
            new[] { a1, b1, c1 }, // +Z
            new[] { a0, b0, b1 }, new[] { a0, b1, a1 }, // AB
            new[] { b0, c0, c1 }, new[] { b0, c1, b1 }, // BC
            new[] { c0, a0, a1 }, new[] { c0, a1, c1 }, // CA
        };
        foreach (var t in tris) m.AppendTriangle(t[0], t[1], t[2]);
        return m;
    }

    static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
    {
        var m = new DMesh3(false, false, false, false);
        int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
        int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
        int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
        int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
        int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
        int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
        int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
        int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
        int[][] tris = {
            new[] { v0, v2, v1 }, new[] { v0, v3, v2 }, // -Z
            new[] { v4, v5, v6 }, new[] { v4, v6, v7 }, // +Z
            new[] { v0, v1, v5 }, new[] { v0, v5, v4 }, // -Y
            new[] { v2, v3, v7 }, new[] { v2, v7, v6 }, // +Y
            new[] { v0, v4, v7 }, new[] { v0, v7, v3 }, // -X
            new[] { v1, v2, v6 }, new[] { v1, v6, v5 }, // +X
        };
        foreach (var t in tris) m.AppendTriangle(t[0], t[1], t[2]);
        return m;
    }

    static DMesh3 MakeIcosphere(double radius, int subdivisions)
    {
        double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
        var verts = new List<Vector3d> {
            new Vector3d(-1, phi, 0), new Vector3d(1, phi, 0), new Vector3d(-1, -phi, 0), new Vector3d(1, -phi, 0),
            new Vector3d(0, -1, phi), new Vector3d(0, 1, phi), new Vector3d(0, -1, -phi), new Vector3d(0, 1, -phi),
            new Vector3d(phi, 0, -1), new Vector3d(phi, 0, 1), new Vector3d(-phi, 0, -1), new Vector3d(-phi, 0, 1),
        };
        for (int i = 0; i < verts.Count; i++) verts[i] = verts[i].Normalized;
        var tris = new List<(int a, int b, int c)> {
            (0,11,5),(0,5,1),(0,1,7),(0,7,10),(0,10,11),
            (1,5,9),(5,11,4),(11,10,2),(10,7,6),(7,1,8),
            (3,9,4),(3,4,2),(3,2,6),(3,6,8),(3,8,9),
            (4,9,5),(2,4,11),(6,2,10),(8,6,7),(9,8,1),
        };
        for (int s = 0; s < subdivisions; s++) {
            var midCache = new Dictionary<(int, int), int>();
            int Mid(int i, int j) {
                var key = i < j ? (i, j) : (j, i);
                if (midCache.TryGetValue(key, out int id)) return id;
                id = verts.Count;
                verts.Add(((verts[i] + verts[j]) * 0.5).Normalized);
                midCache[key] = id;
                return id;
            }
            var next = new List<(int a, int b, int c)>(tris.Count * 4);
            foreach (var (a, b, c) in tris) {
                int ab = Mid(a, b), bc = Mid(b, c), ca = Mid(c, a);
                next.Add((a, ab, ca)); next.Add((b, bc, ab));
                next.Add((c, ca, bc)); next.Add((ab, bc, ca));
            }
            tris = next;
        }
        var m = new DMesh3(false, false, false, false);
        foreach (var v in verts) m.AppendVertex(v * radius);
        foreach (var (a, b, c) in tris) m.AppendTriangle(a, b, c);
        return m;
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
