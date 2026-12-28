// Real-data checks of the modules that were tested on procedural shapes only: geodesic distances, ARAP, biharmonic deformation, hole filling, TPMS lattices; second set (Program.Extra.cs): remesher, winding-number contouring, Clipper2 and the constrained Delaunay triangulation on planar sections.
// One process = one case (clean closed Thingi10K model x module); one JSON row on stdout (ids, sizes, verdict, ratios, defect classes; never a
// coordinate or a mesh). The driver is thingi_modules.py (README.md).
//
//   RealDataModulesThingi <mesh> <geodesic|arap|biharmonic|holefill|tpms|remesh|contour|slice2d|repair> [budget_s]
//
// Every module has oracles that need no external tool. A violated oracle is a defect class: it is put into the row's "defects" (class -> worst value) and
// the summary counts it per module; a clean row has none. The verdict is "ok" (no defect), "defects", "refused" (the library says no and says so: a status, not a
// defect, but counted; a case that also has a defect is "defects"), "exception", "load-failed", "skipped" (the input does not fit the module's premise, eg an inverted solid).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static partial class Program
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;
    static Dictionary<string, object> row;
    static Dictionary<string, double> defects = new Dictionary<string, double>();
    static double budgetS = 60;
    static string refused = null;
    static bool skipped = false;

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length == 2 && args[0] == "sheets" && Directory.Exists(args[1])) return SheetsFolder(args[1]);
        if (args.Length < 2 || args.Length > 3) { Console.Error.WriteLine("usage: RealDataModulesThingi <mesh> <geodesic|arap|biharmonic|holefill|tpms|remesh|contour|slice2d|repair|sweep|sweep_planes|convex|sheets> [budget_s], or: sheets <data folder>"); return 1; }
        string id = Path.GetFileNameWithoutExtension(args[0]);
        string module = args[1];
        if (args.Length > 2) budgetS = double.Parse(args[2], ci);
        row = new Dictionary<string, object> { ["id"] = id, ["module"] = module };
        if (module == "sheets") row["case"] = id;   // (before the load, so the row of an unreadable file has it too: the summary of thingi_modules.py keeps one row per case)
        DMesh3 mesh = LoadSweepProcedural(args[0], id, module) ?? (id == "canary-lbracket" ? MakeLBracket() : id == "canary-sheets" ? MakeSheetCanary() : Load(args[0]));
        if (mesh == null || mesh.TriangleCount == 0) { Emit("load-failed"); return 0; }
        mesh = Compact(mesh);
        double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        row["tris_in"] = mesh.TriangleCount; row["verts_in"] = mesh.VertexCount; row["diag"] = diag;
        var cc = new MeshConnectedComponents(mesh); cc.FindConnectedT();
        row["parts_in"] = cc.Components.Count;
        sweepPlanes = module == "sweep_planes";
        ulong seed = SeedOf(id, sweepPlanes ? "sweep" : module);
        try {
            switch (module) {
                case "geodesic": Geodesic(mesh, diag, seed); break;
                case "arap": if (Environment.GetEnvironmentVariable("ARAP_SI") == "1") ArapSi(mesh, diag, seed); else Deform(mesh, diag, seed, true); break;   // ARAP_SI=1: introduced-self-intersection measurement (opt-in; ARAP_GUARD_PROBE=1 adds the guard probe to the default path)
                case "biharmonic": Deform(mesh, diag, seed, false); break;
                case "holefill": QuadRobustProbe(mesh, diag); break;
                case "tpms": Tpms(mesh, diag, seed); break;
                case "remesh": Remesh(mesh, diag, seed); break;
                case "remesh_ext": RemeshExt(mesh, diag, seed); break;
                case "reduce_ext": ReduceExt(mesh, diag, seed); break;
                case "contour": Contour(mesh, diag, seed); break;
                case "slice2d": Slice2d(mesh, diag, seed); break;
                case "repair": RepairModule(mesh, diag, seed); break;
                case "alphawrap_frame": AlphaFrame(mesh, diag, seed); break;
                case "sweep": case "sweep_planes": Sweep(mesh, diag, seed, id); break;
                case "convex": Convex(mesh); break;
                case "reduce_parts": ReduceParts(mesh, diag); break;
                case "sheets": Sheets(mesh, seed, id); break;
                default: Console.Error.WriteLine("unknown module"); return 1;
            }
            Emit(defects.Count > 0 ? "defects" : skipped ? "skipped" : refused != null ? "refused" : "ok");
            FlushPendingSweepRows();
        } catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit("exception");
        }
        return 0;
    }

    // ---------------------------------------------------------------- geodesic
    // Oracles (the mesh is a closed real model, the sources are seeded vertices):
    //  - the distance of every vertex is at least the straight line distance and at most the Dijkstra distance along the mesh edges (the heat method gets the documented
    //    band of 2 % + half a mean edge length, the polyhedral window propagation a rounding band)
    //  - zero at the source, finite exactly on the source's component, non negative
    //  - symmetry: the distance s -> t equals the distance t -> s (polyhedral)
    //  - the heat method against the polyhedral distance (its documented accuracy), determinism of both (a second run gives the same bits)
    static void Geodesic(DMesh3 mesh, double diag, ulong seed)
    {
        int n = mesh.MaxVertexID;
        var rng = new Rng(seed);
        int s = rng.Below(n), t = rng.Below(n);
        while (t == s && n > 1) t = rng.Below(n);
        double meanEdge = MeanEdge(mesh);
        row["mean_edge_over_diag"] = meanEdge / diag;
        double[] dij = Dijkstra(mesh, s);
        Vector3d ps = mesh.GetVertex(s);

        // polyhedral (windows)
        var sw = Stopwatch.StartNew();
        var poly = new PolyhedralGeodesicDistance(mesh) { CancelRequested = Deadline(budgetS) };
        PolyhedralGeodesicStatus st = poly.Compute(new[] { s });
        row["poly_ms"] = sw.ElapsedMilliseconds; row["poly_status"] = st.ToString(); row["poly_windows"] = poly.Windows;
        double[] dp = null;
        if (st == PolyhedralGeodesicStatus.Ok) {
            dp = poly.Distance;
            Bounds("poly", mesh, s, dp, dij, ps, 1e-6, 0, diag);
            // symmetry
            var poly2 = new PolyhedralGeodesicDistance(mesh) { CancelRequested = Deadline(budgetS) };
            if (poly2.Compute(new[] { t }) == PolyhedralGeodesicStatus.Ok) {
                double a = dp[t], b = poly2.Distance[s];
                double rel = Math.Abs(a - b) / Math.Max(1e-300, Math.Max(a, b));
                row["poly_symmetry_rel"] = rel;
                if (rel > 1e-3) Defect("poly_asymmetric", rel);
            }
            var poly3 = new PolyhedralGeodesicDistance(mesh) { CancelRequested = Deadline(budgetS) };
            if (poly3.Compute(new[] { s }) == PolyhedralGeodesicStatus.Ok && !SameBits(dp, poly3.Distance)) Defect("poly_not_deterministic", 1);
        } else if (st == PolyhedralGeodesicStatus.Cancelled || st == PolyhedralGeodesicStatus.WindowLimit) row["poly_budget"] = true;
        else if (st != PolyhedralGeodesicStatus.PartiallyReached) Defect("poly_status_" + st, 1);
        else row["poly_unreached"] = poly.UnreachedVertices;

        // certified enclosure (ExactMeshGeodesicDistance, internal): small models only (its windows are exact and many)
        if (mesh.TriangleCount <= 20000) {
            sw.Restart();
            var ex = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 3_000_000 };
            var er = ex.Compute(new[] { s });
            row["exact_ms"] = sw.ElapsedMilliseconds; row["exact_status"] = er.ToString(); row["exact_windows"] = ex.Windows;
            if (er == ExactMeshGeodesicDistance.Result.Ok) {
                int bad = 0, outsideEnc = 0, nonmono = 0, loBelowLine = 0, cnt = 0; double worstW = 0; var widths = new List<double>();
                for (int v = 0; v < n; ++v) {
                    if (!mesh.IsVertex(v)) continue;
                    double lo = ex.Lower[v], hi = ex.Upper[v];
                    if (double.IsNaN(lo) || double.IsNaN(hi)) { if (!double.IsInfinity(dij[v])) ++bad; continue; }
                    if (double.IsInfinity(dij[v])) { ++bad; continue; }
                    ++cnt;
                    double e = (mesh.GetVertex(v) - ps).Length;
                    double tol = 1e-9 * diag;
                    // the true distance is in [lo, hi], at least the line, at most Dijkstra: a real inconsistency is lo > hi, hi below the line or lo above Dijkstra.
                    // lo below the line is only the width of the enclosure at a vertex whose distance is the line (#2659: 681 flags on 24 models, all of this kind, hi equal to the line), so it is counted apart
                    if (lo > hi || hi < e * (1 - 1e-12) || lo > dij[v] + tol) ++nonmono;
                    if (lo < e * (1 - 1e-9) - tol) ++loBelowLine;
                    if (dp != null && !double.IsNaN(dp[v]) && (dp[v] < lo - 1e-6 * diag || dp[v] > hi + 1e-6 * diag)) ++outsideEnc;
                    if (v != s) { double w = (hi - lo) / Math.Max(hi, 1e-300); widths.Add(w); worstW = Math.Max(worstW, w); }
                }
                row["exact_width_rel_p50"] = Pct(widths, 0.5); row["exact_width_rel_max"] = worstW;
                row["exact_enclosure_violations"] = nonmono; row["exact_lo_below_line"] = loBelowLine; row["exact_poly_outside_enclosure"] = outsideEnc;
                if (bad > 0) Defect("exact_reach_mismatch", bad);
                if (nonmono > 0) Defect("exact_enclosure_inconsistent", nonmono);
                if (outsideEnc > 0) Defect("poly_outside_exact_enclosure", outsideEnc);
                var ex2 = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 3_000_000 };
                if (ex2.Compute(new[] { t }) == ExactMeshGeodesicDistance.Result.Ok) {
                    // symmetry: the enclosures of s -> t and t -> s both hold the one distance
                    double l1 = ex.Lower[t], u1 = ex.Upper[t], l2 = ex2.Lower[s], u2 = ex2.Upper[s];
                    if (!double.IsNaN(l1) && !double.IsNaN(l2) && (l1 > u2 + 1e-9 * diag || l2 > u1 + 1e-9 * diag)) Defect("exact_symmetry_enclosures_disjoint", Math.Max(l1 - u2, l2 - u1) / diag);
                }
            } else if (er != ExactMeshGeodesicDistance.Result.WindowLimit) { row["exact_refused"] = er.ToString(); if (er != ExactMeshGeodesicDistance.Result.NonManifoldInput && er != ExactMeshGeodesicDistance.Result.DegenerateTriangles && er != ExactMeshGeodesicDistance.Result.PositionTooWide) Defect("exact_status_" + er, 1); }
        }

        // heat method
        sw.Restart();
        var heat = new MeshGeodesicDistance(mesh);
        bool hok = heat.Compute(new[] { s });
        row["heat_ms"] = sw.ElapsedMilliseconds; row["heat_ok"] = hok;
        if (!hok) { Defect("heat_failed", 1); }
        else {
            double[] dh = heat.Distance;
            Bounds("heat", mesh, s, dh, dij, ps, 0.02, 0.5 * meanEdge, diag);
            var heat2 = new MeshGeodesicDistance(mesh);
            if (heat2.Compute(new[] { s }) && !SameBits(dh, heat2.Distance)) Defect("heat_not_deterministic", 1);
            if (dp != null) {
                var errs = new List<double>(); int outside = 0, cmp = 0;
                for (int v = 0; v < n; ++v) {
                    if (!mesh.IsVertex(v) || v == s || double.IsNaN(dh[v]) || double.IsNaN(dp[v])) continue;
                    if (dp[v] < 3 * meanEdge) continue;
                    ++cmp;
                    errs.Add(Math.Abs(dh[v] - dp[v]) / dp[v]);
                    if (Math.Abs(dh[v] - dp[v]) > 0.02 * dp[v] + 0.5 * meanEdge) ++outside;
                }
                row["heat_vs_poly_compared"] = cmp;
                if (cmp > 0) {
                    row["heat_vs_poly_rel_p50"] = Pct(errs, 0.5); row["heat_vs_poly_rel_p99"] = Pct(errs, 0.99); row["heat_vs_poly_rel_max"] = errs.Max();
                    row["heat_vs_poly_outside_band"] = outside / (double)cmp;
                    if (outside / (double)cmp > 0.01) Defect("heat_outside_documented_band", outside / (double)cmp);
                }
            }
        }
    }

    static void Bounds(string tag, DMesh3 mesh, int s, double[] d, double[] dij, Vector3d ps, double relBand, double absBand, double diag)
    {
        int bad = 0, nan = 0, total = 0, lowViol = 0, upViol = 0, reachMismatch = 0;
        double worstLow = 0, worstUp = 0;
        for (int v = 0; v < mesh.MaxVertexID; ++v) {
            if (!mesh.IsVertex(v)) continue;
            ++total;
            bool reachable = !double.IsInfinity(dij[v]);
            double x = d[v];
            if (double.IsNaN(x) || double.IsInfinity(x)) { ++nan; if (reachable) ++reachMismatch; continue; }
            if (!reachable) { ++reachMismatch; continue; }
            if (x < 0 || (v == s && x != 0)) ++bad;
            double e = (mesh.GetVertex(v) - ps).Length;
            double lo = e * (1 - relBand) - absBand;
            if (x < lo - 1e-12 * diag) { ++lowViol; worstLow = Math.Max(worstLow, (lo - x) / diag); }
            double hi = dij[v] * (1 + relBand) + absBand;
            if (x > hi + 1e-12 * diag) { ++upViol; worstUp = Math.Max(worstUp, (x - hi) / diag); }
        }
        row[tag + "_below_euclid_count"] = lowViol; row[tag + "_below_euclid_worst"] = worstLow;
        row[tag + "_above_dijkstra_count"] = upViol; row[tag + "_above_dijkstra_worst"] = worstUp;
        row[tag + "_reach_mismatch"] = reachMismatch;
        if (bad > 0) Defect(tag + "_negative_or_source_nonzero", bad);
        if (reachMismatch > 0) Defect(tag + "_reach_mismatch", reachMismatch);
        if (lowViol > 0) Defect(tag + "_below_euclid", worstLow);
        if (upViol > 0) Defect(tag + "_above_dijkstra", worstUp);
    }

    static double[] Dijkstra(DMesh3 mesh, int s)
    {
        var d = new double[mesh.MaxVertexID];
        for (int i = 0; i < d.Length; ++i) d[i] = double.PositiveInfinity;
        d[s] = 0;
        var pq = new PriorityQueue<int, double>();
        pq.Enqueue(s, 0);
        while (pq.TryDequeue(out int v, out double dv)) {
            if (dv > d[v]) continue;
            Vector3d pv = mesh.GetVertex(v);
            foreach (int w in mesh.VtxVerticesItr(v)) {
                double nd = dv + (mesh.GetVertex(w) - pv).Length;
                if (nd < d[w]) { d[w] = nd; pq.Enqueue(w, nd); }
            }
        }
        return d;
    }

    // ---------------------------------------------------------------- arap / biharmonic
    // Handles: per connected part 6 vertices by farthest point sampling from a seeded vertex (a part without a handle is refused by the library by design).
    //  rigid motion case (arap): all handles follow one rigid motion; the result must be the rigid motion of the whole input (energy 0, max error over the diagonal)
    //  translation case (both): all handles follow one translation; the result must be the translated input (the Laplacian of a constant displacement is zero)
    //  bend case: half of the handles of every part stay, the others move by a seeded vector of 10 % of the diagonal: Success, handles exact, finite, flipped
    //             triangles and degenerate triangles counted (a report), determinism (second run same bits), arap: energy of the converged result at most the energy
    //             after one iteration, and the result does not depend on whether the factorization is prepared first (Prepare + Solve equals Compute)
    static void Deform(DMesh3 mesh, double diag, ulong seed, bool arap)
    {
        var rng = new Rng(seed);
        var handleSets = PickHandles(mesh, rng, 6);
        row["handle_parts"] = handleSets.Count;
        var all = handleSets.SelectMany(x => x).ToList();
        row["handles"] = all.Count;
        Vector3d c = mesh.GetBounds().Center;

        // rigid
        if (arap) {
            Matrix3d R = new Quaterniond(rng.Unit(), 20 + 40 * rng.Uniform()).ToRotationMatrix();
            Vector3d tr = rng.Unit() * (0.3 * diag);
            var h = new Dictionary<int, Vector3d>();
            foreach (int v in all) h[v] = R * (mesh.GetVertex(v) - c) + c + tr;
            var info = Run(mesh, h, true, null);
            if (info.status == "MaxIterations") row["arap_rigid_max_iterations"] = true;
            Check(row, "arap_rigid", info.status, info.mesh, mesh, v => R * (mesh.GetVertex(v) - c) + c + tr, diag, "rigid_not_reproduced", 1e-3);
            row["arap_rigid_energy"] = info.energy;
            if (info.status == "Success" && info.energy > 1e-9) Defect("rigid_energy_not_zero", info.energy);
        }
        // translation
        {
            Vector3d tr = rng.Unit() * (0.2 * diag);
            var h = new Dictionary<int, Vector3d>();
            foreach (int v in all) h[v] = mesh.GetVertex(v) + tr;
            var info = Run(mesh, h, arap, null);
            Check(row, "translation", info.status, info.mesh, mesh, v => mesh.GetVertex(v) + tr, diag, "translation_not_reproduced", 1e-6);
        }
        // bend
        {
            var h = new Dictionary<int, Vector3d>();
            Vector3d disp = rng.Unit() * (0.1 * diag);
            double maxH = 0;
            foreach (var set in handleSets)
                for (int i = 0; i < set.Count; ++i) {
                    Vector3d p = mesh.GetVertex(set[i]);
                    if (i < set.Count / 2) h[set[i]] = p; else { h[set[i]] = p + disp; maxH = disp.Length; }
                }
            var info = Run(mesh, h, arap, null);
            row["bend_status"] = info.status;
            if (info.status != "Success") {
                if (info.status == "MaxIterations") row["bend_max_iterations"] = true;
                else if (info.status == "UnanchoredComponent" || info.status == "InvalidInput" || info.status == "ResourceLimit") { refused = info.status; row["bend_refused"] = info.status; }
                else Defect("bend_status_" + info.status, 1);
            }
            if (info.mesh != null) {
                DMesh3 r = info.mesh;
                int bad = 0, flips = 0, degenerate = 0; double maxHandleErr = 0, maxMove = 0;
                for (int v = 0; v < mesh.MaxVertexID; ++v) {
                    if (!mesh.IsVertex(v)) continue;
                    Vector3d q = r.GetVertex(v);
                    if (double.IsNaN(q.x + q.y + q.z) || double.IsInfinity(q.x + q.y + q.z)) { ++bad; continue; }
                    maxMove = Math.Max(maxMove, (q - mesh.GetVertex(v)).Length);
                    if (h.TryGetValue(v, out Vector3d want)) maxHandleErr = Math.Max(maxHandleErr, (q - want).Length);
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    Vector3d n0 = mesh.GetTriNormal(tid), n1 = r.GetTriNormal(tid);
                    double a0 = mesh.GetTriArea(tid), a1 = r.GetTriArea(tid);
                    if (a1 <= 1e-12 * a0 || a1 <= 0) { ++degenerate; continue; }
                    if (n0.Dot(n1) < 0) ++flips;
                }
                row["bend_nonfinite"] = bad; row["bend_handle_err_over_diag"] = maxHandleErr / diag; row["bend_flipped_share"] = flips / (double)mesh.TriangleCount;
                row["bend_degenerate_share"] = degenerate / (double)mesh.TriangleCount; row["bend_max_move_over_handle"] = maxH > 0 ? maxMove / maxH : double.NaN;
                row["bend_energy"] = info.energy; row["bend_iterations"] = info.iterations;
                if (bad > 0) Defect("nonfinite_vertices", bad);
                if (maxHandleErr > 1e-12 * diag) Defect("handles_not_exact", maxHandleErr / diag);
                if (degenerate > 0) Defect("degenerate_triangles", degenerate / (double)mesh.TriangleCount);
                // flips are a property of a large deformation, not a defect by themselves: a high share is a defect class of its own, the share is in the row
                if (flips / (double)mesh.TriangleCount > 0.01) Defect("flipped_triangles_over_1_percent", flips / (double)mesh.TriangleCount);
                // determinism: second run
                string bendPath = lastBiharmonicPath;
                var info2 = Run(mesh, h, arap, null);
                if (info2.mesh != null && !SamePositions(r, info2.mesh)) Defect("not_deterministic", 1);
                if (!arap) BiharmonicNumbering(mesh, h, info.status, bendPath, r, seed);
                if (arap) {
                    // the energy of the converged result against one iteration: more iterations never raise it
                    var one = Run(mesh, h, true, 1);
                    if (one.mesh != null && !double.IsNaN(one.energy) && !double.IsNaN(info.energy)) {
                        row["bend_energy_one_iteration"] = one.energy;
                        if (info.energy > one.energy * (1 + 1e-9) + 1e-15) Defect("energy_rises_with_iterations", info.energy / Math.Max(1e-300, one.energy));
                    }
                    // Prepare + Solve against Compute
                    var d = new ArapMeshDeformer(mesh);
                    var prep = d.Prepare(h.Keys);
                    if (prep.Status == ArapMeshDeformer.Status.Success) {
                        var s2 = d.Solve(prep, h);
                        if (s2.Mesh != null && !SamePositions(r, s2.Mesh)) Defect("prepare_solve_differs_from_compute", 1);
                    }
                }
                if (arap && Environment.GetEnvironmentVariable("ARAP_GUARD_PROBE") == "1") {
                    // spike (research track 4, stopped; off unless ARAP_GUARD_PROBE=1; run 49090382666 used commit d41f291f where it was on): the clearance guard against a sweep per frame on the bend case as a drag
                    var rest = new Dictionary<int, Vector3d>(); foreach (var kv in h) rest[kv.Key] = mesh.GetVertex(kv.Key);
                    Func<double, Dictionary<int, Vector3d>> at = t => { var hh = new Dictionary<int, Vector3d>(); foreach (var kv in h) hh[kv.Key] = rest[kv.Key] + (kv.Value - rest[kv.Key]) * t; return hh; };
                    foreach (var dens in new[] { 0.5, 0.1 }) {
                        string tag = "guard_d" + (dens == 0.5 ? "05" : "01") + "_";
                        var gr = GuardRun.Measure(mesh, at, dens, 200, tag);
                        foreach (var kv in gr) row[kv.Key] = kv.Value;
                        if (gr.TryGetValue(tag + "same_stop", out object ss) && (!(bool)ss || (int)gr[tag + "disagree"] != 0 || !(bool)gr[tag + "final_clean"])) Defect("arap_guard_unsound_" + tag.Trim('_'), 1);
                    }
                }
            }
        }
    }

    static string lastBiharmonicPath = "";

    // K2 (#2829, #2841): the route and the result of the biharmonic bend case must not depend on the numbering. Runs the same case on
    // a copy with reversed ids and on a copy with seeded shuffled ids; rows: route, status, bits of the mapped result against the base run.
    static void BiharmonicNumbering(DMesh3 mesh, Dictionary<int, Vector3d> h, string baseStatus, string basePath, DMesh3 baseResult, ulong seed)
    {
        row["bh_path"] = basePath;
        foreach (string kind in new[] { "rev", "shuf" }) {
            var vids = mesh.VertexIndices().ToList();
            var tids = mesh.TriangleIndices().ToList();
            var rng2 = new Rng(seed ^ 0x9E3779B97F4A7C15UL);
            if (kind == "rev") { vids.Reverse(); tids.Reverse(); }
            else {
                for (int i = vids.Count - 1; i > 0; --i) { int j = rng2.Below(i + 1); (vids[i], vids[j]) = (vids[j], vids[i]); }
                for (int i = tids.Count - 1; i > 0; --i) { int j = rng2.Below(i + 1); (tids[i], tids[j]) = (tids[j], tids[i]); }
            }
            var map = new int[mesh.MaxVertexID];
            var pm = new DMesh3();
            foreach (int v in vids) map[v] = pm.AppendVertex(mesh.GetVertex(v));
            for (int i = 0; i < tids.Count; ++i) {
                Index3i t = mesh.GetTriangle(tids[i]);
                int r0 = kind == "rev" ? i % 3 : rng2.Below(3);
                pm.AppendTriangle(map[t[r0]], map[t[(r0 + 1) % 3]], map[t[(r0 + 2) % 3]]);
            }
            var ph = new Dictionary<int, Vector3d>();
            foreach (var kv in h) ph[map[kv.Key]] = kv.Value;
            var info = Run(pm, ph, false, null);
            string path = lastBiharmonicPath;
            row["bh_" + kind + "_path"] = path; row["bh_" + kind + "_status"] = info.status;
            bool sameRoute = path == basePath && info.status == baseStatus;
            bool bits = baseResult != null && info.mesh != null;
            if (bits) foreach (int v in vids) {
                Vector3d a = baseResult.GetVertex(v), b = info.mesh.GetVertex(map[v]);
                if (BitConverter.DoubleToInt64Bits(a.x) != BitConverter.DoubleToInt64Bits(b.x) || BitConverter.DoubleToInt64Bits(a.y) != BitConverter.DoubleToInt64Bits(b.y) || BitConverter.DoubleToInt64Bits(a.z) != BitConverter.DoubleToInt64Bits(b.z)) { bits = false; break; }
            }
            row["bh_" + kind + "_same_route"] = sameRoute; row["bh_" + kind + "_bits_equal"] = bits;
        }
    }

    static (string status, DMesh3 mesh, double energy, int iterations) Run(DMesh3 mesh, Dictionary<int, Vector3d> h, bool arap, int? maxIter)
    {
        var sw = Stopwatch.StartNew();
        if (arap) {
            var d = new ArapMeshDeformer(mesh);
            if (maxIter.HasValue) d.Options.MaxIterations = maxIter.Value;
            var r = d.Compute(h);
            row["ms_arap_" + (maxIter.HasValue ? "one" : "full")] = sw.ElapsedMilliseconds;
            return (r.Status.ToString(), r.Mesh, r.Energy, r.Iterations);
        } else {
            var d = new BiharmonicMeshDeformer(mesh);
            var r = d.Compute(h);
            row["ms_biharmonic"] = sw.ElapsedMilliseconds;
            lastBiharmonicPath = d.LastSolvePath.ToString();
            return (r.Status.ToString(), r.Mesh, double.NaN, r.Iterations);
        }
    }

    static void Check(Dictionary<string, object> row, string tag, string status, DMesh3 res, DMesh3 mesh, Func<int, Vector3d> want, double diag, string defect, double tol)
    {
        row[tag + "_status"] = status;
        if (status != "Success" && status != "MaxIterations") {
            if (status == "InvalidInput" || status == "UnanchoredComponent" || status == "ResourceLimit") { refused = status; row[tag + "_refused"] = status; } else Defect(tag + "_status_" + status, 1);
            return;
        }
        if (res == null) { Defect(tag + "_no_mesh", 1); return; }
        double err = 0;
        for (int v = 0; v < mesh.MaxVertexID; ++v) if (mesh.IsVertex(v)) err = Math.Max(err, (res.GetVertex(v) - want(v)).Length);
        row[tag + "_err_over_diag"] = err / diag;
        if (err / diag > tol) Defect(defect, err / diag);
    }

    // per connected part (by vertices): k vertices by farthest point sampling (Euclid), from a seeded start
    static List<List<int>> PickHandles(DMesh3 mesh, Rng rng, int k)
    {
        var cc = new MeshConnectedComponents(mesh); cc.FindConnectedT();
        var sets = new List<List<int>>();
        foreach (var comp in cc.Components) {
            var vs = new HashSet<int>();
            foreach (int t in comp.Indices) { Index3i tri = mesh.GetTriangle(t); vs.Add(tri.a); vs.Add(tri.b); vs.Add(tri.c); }
            var list = vs.OrderBy(x => x).ToList();
            if (list.Count < k) k = Math.Max(3, Math.Min(k, list.Count));
            var pick = new List<int> { list[rng.Below(list.Count)] };
            var dmin = list.Select(v => (mesh.GetVertex(v) - mesh.GetVertex(pick[0])).LengthSquared).ToArray();
            while (pick.Count < Math.Min(k, list.Count)) {
                int bi = 0; for (int i = 1; i < list.Count; ++i) if (dmin[i] > dmin[bi]) bi = i;
                pick.Add(list[bi]);
                for (int i = 0; i < list.Count; ++i) dmin[i] = Math.Min(dmin[i], (mesh.GetVertex(list[i]) - mesh.GetVertex(list[bi])).LengthSquared);
            }
            sets.Add(pick);
            if (sets.Count >= 100) break;   // (a model of hundreds of parts: the first 100 largest... the order is the library's; the rest stays free and is refused)
        }
        return sets;
    }

    // ---------------------------------------------------------------- hole filling
    // A hole is punched procedurally: the triangles reached first by a breadth first search over the triangle adjacency from a seeded triangle (N of them, N in {20, 200, 2000}
    // but at most a tenth of the mesh); only holes with exactly one boundary loop and a still closed-manifold rest are used (else another seed). Each filler fills the loop on a copy:
    // Apply true, the mesh closed and clean (MeshRobustRepair.NotCleanReason), the patch near the removed original: the distance of random patch points to the original
    // surface and of random points of the removed triangles to the filled mesh, both over the hole diameter (hole_diam = diagonal of the removed triangles' box).
    static void HoleFill(DMesh3 mesh, double diag, ulong seed)
    {
        var orig = new DMeshAABBTree3(mesh, true);
        row["orig_not_clean"] = MeshRobustRepair.NotCleanReason(mesh, true);   // (#2657: is the input itself clean, self-intersections included)
        int[] sizes = { 20, 200, 2000 };
        int holesDone = 0;
        foreach (int target in sizes) {
            if (target * 10 > mesh.TriangleCount) continue;
            var rng = new Rng(seed ^ (ulong)(target * 0x9E3779B1L));   // (one stream per hole size: a filler's sampling does not move the next hole)
            DMesh3 punched = null; List<int> removed = null; EdgeLoop loop = null;
            for (int attempt = 0; attempt < 30 && punched == null; ++attempt) {
                int t0 = rng.Below(mesh.MaxTriangleID);
                if (!mesh.IsTriangle(t0)) continue;
                var set = new List<int> { t0 }; var inSet = new HashSet<int> { t0 };
                for (int qi = 0; qi < set.Count && set.Count < target; ++qi)
                    foreach (int nb in mesh.TriTrianglesItr(set[qi])) {
                        if (set.Count >= target) break;
                        if (inSet.Add(nb)) set.Add(nb);
                    }
                if (set.Count < target) continue;
                var m = new DMesh3(mesh);
                foreach (int t in set) m.RemoveTriangle(t, true, false);
                var loops = new MeshBoundaryLoops(m);
                if (loops.Loops.Count != 1 || loops.SawOpenSpans || loops.Spans.Count > 0) continue;
                if (MeshRobustRepair.NotCleanReason(m, false) == "" ) continue;   // (a hole must show up as exactly "not closed"; a closed result means nothing was removed)
                punched = m; removed = set; loop = loops.Loops[0];
            }
            string key = "h" + target;
            if (punched == null) { row[key + "_no_hole"] = true; continue; }
            ++holesDone;
            var box = AxisAlignedBox3d.Empty;
            foreach (int t in removed) box.Contain(mesh.GetTriBounds(t));
            double holeDiam = box.DiagonalLength;
            row[key + "_diam_over_diag"] = holeDiam / diag; row[key + "_loop_vertices"] = loop.VertexCount; row[key + "_removed"] = removed.Count;
            double removedArea = removed.Sum(t => mesh.GetTriArea(t));
            double meanLoopEdge = MeanLoopEdge(punched, loop);
            {   // (#2749: one untimed fill first, so that the guard-on fill, which runs before the guard-off one, is not charged with the JIT)
                var w = new DMesh3(punched);
                try { new SmoothedHoleFill(w, new MeshBoundaryLoops(w).Loops[0]) { TargetEdgeLength = meanLoopEdge }.Apply(); } catch (Exception) { }
            }
            foreach (string filler in new[] { "minimal", "smoothed", "smoothed0", "liepa", "biharmonic", "auto" }) {   // (smoothed0: the old behaviour, volume guard and fallback off, #2749)
                string k = key + "_" + filler;
                var m = new DMesh3(punched);
                var loops = new MeshBoundaryLoops(m);
                EdgeLoop lp = loops.Loops[0];
                int[] fillTris = null; bool ok; string minimalReason = null; var sw = Stopwatch.StartNew();
                try {
                    switch (filler) {
                        case "minimal": {
                            var f = new MinimalHoleFill(m, lp); ok = f.Apply(); fillTris = f.FillTriangles;
                            minimalReason = f.FailureReason;
                            break;
                        }
                        case "smoothed": { var f = new SmoothedHoleFill(m, lp) { TargetEdgeLength = meanLoopEdge }; ok = f.Apply(); fillTris = f.FillTriangles; row[k + "_guard_retried"] = f.VolumeGuardRetried; row[k + "_guard_change"] = f.VolumeChange; row[k + "_fallback"] = f.ConstrainedFallbackUsed; row[k + "_remeshed"] = f.SurroundingsRemeshed; break; }
                        case "smoothed0": { var f = new SmoothedHoleFill(m, lp) { TargetEdgeLength = meanLoopEdge, KeepSurroundings = false, VolumeGuard = 0, FallBackToConstrained = false }; ok = f.Apply(); fillTris = f.FillTriangles; break; }
                        case "liepa": { var f = new LiepaHoleFill(m, lp); ok = f.Apply(); fillTris = f.FillTriangles; break; }
                        case "biharmonic": { var f = new BiharmonicHoleFill(m, lp) { MaxFillTriangles = 200000 }; ok = f.Apply(); fillTris = f.FillTriangles; if (!ok) row[k + "_reason"] = Head(f.FailureReason); break; }
                        default: { var f = new AutoHoleFill(m, lp) { TargetEdgeLength = meanLoopEdge }; ok = f.Apply(); fillTris = f.FillTriangles; row[k + "_used"] = f.UsedFill; break; }
                    }
                } catch (Exception e) { Defect(filler + "_exception", 1); row[k + "_error"] = Head(e.GetType().Name + ": " + e.Message); continue; }
                row[k + "_ms"] = sw.ElapsedMilliseconds;
                if (filler == "minimal") {   // (after the timing: these runs are not part of minimal_ms)
                            {   // (#2657: is the unchecked Minimal fill the same on a second run)
                                string K(DMesh3 q) => string.Join(";", q.TriangleIndices().Select(t => q.GetTriangle(t)).Select(t => t.a + "," + t.b + "," + t.c).OrderBy(x => x, StringComparer.Ordinal));
                                var u1 = new DMesh3(punched); var u2 = new DMesh3(punched);
                                new MinimalHoleFill(u1, new MeshBoundaryLoops(u1).Loops[0]) { CheckFill = false }.Apply();
                                new MinimalHoleFill(u2, new MeshBoundaryLoops(u2).Loops[0]) { CheckFill = false }.Apply();
                                row[k + "_repeat_same"] = K(u1) == K(u2);
                            }
                            if (!ok) row[k + "_reason"] = Head(minimalReason);
                            {   // (#2657: warm timing of the check: both fills once untimed, then the unchecked one first, 3 repetitions each, the median; the _ms above is the cold first call)
                                double Time(bool check) {
                                    var q = new DMesh3(punched); var qf = new MinimalHoleFill(q, new MeshBoundaryLoops(q).Loops[0]) { CheckFill = check };
                                    long t0 = Stopwatch.GetTimestamp(); qf.Apply();
                                    return (Stopwatch.GetTimestamp() - t0) * 1000.0 / Stopwatch.Frequency;
                                }
                                Time(false); Time(true);
                                var tu = new double[3]; var tc = new double[3];
                                for (int rep = 0; rep < 3; ++rep) { tu[rep] = Time(false); tc[rep] = Time(true); }
                                Array.Sort(tu); Array.Sort(tc);
                                row[k + "_warm_unchecked_ms"] = tu[1]; row[k + "_warm_checked_ms"] = tc[1];
                            }
                            {   // (#2657: the unchecked fill = the behaviour before the check, for the comparison within one run)
                                var u = new DMesh3(punched); var uf = new MinimalHoleFill(u, new MeshBoundaryLoops(u).Loops[0]) { CheckFill = false };
                                var swu = Stopwatch.StartNew();
                                row[k + "_unchecked_ok"] = uf.Apply();
                                row[k + "_unchecked_ms"] = swu.ElapsedMilliseconds;
                                if (row[k + "_unchecked_ok"] is bool ub && ub) row[k + "_unchecked_notclean"] = MeshRobustRepair.NotCleanReason(u, true);
                            }
                }
                row[k + "_ok"] = ok;
                if (!ok) { row[k + "_declined"] = true; continue; }   // (a filler may decline a hole: counted, not a defect; an accepted fill must be right)
                fillTris = NewTriangles(punched, m);   // (not the filler's own list: AutoHoleFill never sets it; a triangle is new when no triangle of the punched mesh has its vertices)
                if (fillTris.Length == 0) { Defect(filler + "_ok_without_triangles", 1); continue; }
                if (!m.IsClosed()) { Defect(filler + "_not_closed", 1); continue; }
                string nc = MeshRobustRepair.NotCleanReason(m, true);
                if (nc != "") {
                    Defect(filler + "_not_clean", 1); row[k + "_not_clean"] = Head(nc);
                    if (nc == "self-intersections") {   // (#2657: which pairs: old/new triangles by vertex triple, and whether a vertex of the punched mesh moved)
                        var oldKeys = new HashSet<(int, int, int)>(); foreach (int t in punched.TriangleIndices()) oldKeys.Add(Key(punched.GetTriangle(t)));
                        int oo = 0, on = 0, nn2 = 0, pc = 0;
                        foreach (var pr in MeshRepairMetrics.SelfIntersectionPairs(m)) {
                            ++pc; bool a1 = oldKeys.Contains(Key(m.GetTriangle(pr.a))), b1 = oldKeys.Contains(Key(m.GetTriangle(pr.b)));
                            if (a1 && b1) oo++; else if (a1 || b1) on++; else nn2++;
                        }
                        {   // the first pairs in detail
                            int shown = 0; var det = new List<string>();
                            foreach (var pr in MeshRepairMetrics.SelfIntersectionPairs(m)) {
                                if (shown++ >= 3) break;
                                Index3i ta = m.GetTriangle(pr.a), tb = m.GetTriangle(pr.b);
                                int sh = 0; for (int x = 0; x < 3; ++x) for (int y = 0; y < 3; ++y) if (ta[x] == tb[y]) sh++;
                                bool aNew = !oldKeys.Contains(Key(ta)), bNew = !oldKeys.Contains(Key(tb));
                                int ntid = aNew ? pr.a : pr.b;
                                det.Add($"shared={sh} aNew={aNew} bNew={bNew} aInFill={Array.IndexOf(fillTris, pr.a) >= 0} bInFill={Array.IndexOf(fillTris, pr.b) >= 0} newAloneIntersects={SmoothedHoleFill.FillIntersectsMesh(m, new[] { ntid })} fillIntersects={SmoothedHoleFill.FillIntersectsMesh(m, fillTris)} aDeg={m.GetTriArea(pr.a):G3} bDeg={m.GetTriArea(pr.b):G3}");
                            }
                            row[k + "_si_detail"] = string.Join(" | ", det);
                        }
                        int moved = 0; foreach (int v in punched.VertexIndices()) if (m.IsVertex(v) && (m.GetVertex(v) - punched.GetVertex(v)).LengthSquared > 0) moved++;
                        row[k + "_si_pairs"] = pc; row[k + "_si_oldold"] = oo; row[k + "_si_oldnew"] = on; row[k + "_si_newnew"] = nn2; row[k + "_moved_vertices"] = moved;
                        row[k + "_tri_delta"] = m.TriangleCount - punched.TriangleCount; row[k + "_loop_n"] = loop.VertexCount;
                    }
                    continue;
                }
                {   // (#2749: the volume the fill added to the model, signed, over the cube of the hole's size; the hole was punched out of a closed model, so the original volume is the reference)
                    double v1 = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x, v0 = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
                    row[k + "_vol_change_over_diam3"] = (v1 - v0) / (holeDiam * holeDiam * holeDiam);
                }
                double fillArea = fillTris.Sum(t => m.GetTriArea(t));
                // (#2749, owner OK 2026-12-17: the area of the fill is judged against the surface it replaces: the removed hole plus the triangles of the punched mesh that the filler
                // took away with it (SmoothedHoleFill with KeepSurroundings = false remeshes the ring around the hole; against the removed area alone every small hole "blew up", about 10x at 20 triangles).
                // The raw ratio stays in the row as _area_ratio_raw)
                double replacedOld = 0;
                {
                    var now = new HashSet<(int, int, int)>(); foreach (int t in m.TriangleIndices()) now.Add(Key(m.GetTriangle(t)));
                    foreach (int t in punched.TriangleIndices()) if (!now.Contains(Key(punched.GetTriangle(t)))) replacedOld += punched.GetTriArea(t);
                }
                row[k + "_area_ratio_raw"] = fillArea / removedArea;
                row[k + "_replaced_old_area_over_removed"] = replacedOld / removedArea;
                row[k + "_area_ratio"] = fillArea / (removedArea + replacedOld);
                // patch -> original, original removed part -> filled mesh
                double a = 0, b = 0;
                var filled = new DMeshAABBTree3(m, true);
                for (int i = 0; i < 400; ++i) {
                    int ft = fillTris[rng.Below(fillTris.Length)];
                    Vector3d p = RandomPoint(m, ft, rng);
                    int nt = orig.FindNearestTriangle(p, out double d2); a = Math.Max(a, Math.Sqrt(d2));
                    int rt = removed[rng.Below(removed.Count)];
                    Vector3d q = RandomPoint(mesh, rt, rng);
                    filled.FindNearestTriangle(q, out double e2); b = Math.Max(b, Math.Sqrt(e2));
                }
                row[k + "_patch_to_orig"] = a / holeDiam; row[k + "_orig_to_patch"] = b / holeDiam;
                // a patch must stay near the surface it replaces: over the hole diameter (the documented use is holes of small and medium size)
                if (Math.Max(a, b) / holeDiam > 0.5) Defect(filler + "_far_from_original", Math.Max(a, b) / holeDiam);
                if (fillArea / (removedArea + replacedOld) > 4) Defect(filler + "_area_blowup", fillArea / (removedArea + replacedOld));
            }
        }
        BulkHoleFill(mesh, seed);
        row["holes_done"] = holesDone;
        if (holesDone == 0) { refused = "no punchable hole"; }
    }

    // #2657: many holes of 10 triangles in one mesh, filled one after the other by the checked and by the unchecked Minimal fill (the cost of the check per hole)
    static void BulkHoleFill(DMesh3 mesh, ulong seed)
    {
        int holes = Math.Min(100, mesh.TriangleCount / 200);
        if (holes < 5) return;
        var rng = new Rng(seed ^ 0xB01D5EEDUL);
        var m = new DMesh3(mesh);
        var used = new HashSet<int>();
        int made = 0;
        for (int attempt = 0; attempt < holes * 20 && made < holes; ++attempt) {
            int t0 = rng.Below(m.MaxTriangleID);
            if (!m.IsTriangle(t0) || used.Contains(t0)) continue;
            var set = new List<int> { t0 }; var inSet = new HashSet<int> { t0 };
            for (int qi = 0; qi < set.Count && set.Count < 10; ++qi)
                foreach (int nb in m.TriTrianglesItr(set[qi])) { if (set.Count >= 10) break; if (inSet.Add(nb)) set.Add(nb); }
            if (set.Count < 10) continue;
            // (keep the holes apart: no triangle around a removed one is shared with another hole)
            var halo = new HashSet<int>(set);
            foreach (int t in set) foreach (int nb in m.TriTrianglesItr(t)) halo.Add(nb);
            if (halo.Any(used.Contains)) continue;
            foreach (int t in halo) used.Add(t);
            foreach (int t in set) m.RemoveTriangle(t, true, false);
            ++made;
        }
        var probe = new MeshBoundaryLoops(m) { SpanBehavior = MeshBoundaryLoops.SpanBehaviors.Ignore };
        if (probe.Loops.Count < 5 || probe.Loops.Count > made + 50) return;
        row["bulk_holes"] = probe.Loops.Count;
        foreach (bool check in new[] { true, false }) {
            var c = new DMesh3(m);
            var loops = new MeshBoundaryLoops(c) { SpanBehavior = MeshBoundaryLoops.SpanBehaviors.Ignore }.Loops.ToList();
            int declined = 0, okCount = 0;
            var sw = Stopwatch.StartNew();
            foreach (EdgeLoop l in loops) {
                try { if (new MinimalHoleFill(c, l) { CheckFill = check }.Apply()) ++okCount; else ++declined; }
                catch (Exception) { ++declined; }
            }
            string name = check ? "bulk_checked" : "bulk_unchecked";
            row[name + "_ms"] = sw.ElapsedMilliseconds; row[name + "_ok"] = okCount; row[name + "_declined"] = declined;
            if (!check) row["bulk_unchecked_notclean"] = MeshRobustRepair.NotCleanReason(c, true);
            else row["bulk_checked_notclean"] = MeshRobustRepair.NotCleanReason(c, true);
        }
    }

    static int[] NewTriangles(DMesh3 before, DMesh3 after)
    {
        var old = new HashSet<(int, int, int)>();
        foreach (int t in before.TriangleIndices()) old.Add(Key(before.GetTriangle(t)));
        return after.TriangleIndices().Where(t => !old.Contains(Key(after.GetTriangle(t)))).ToArray();
    }

    static (int, int, int) Key(Index3i t)
    {
        int a = t.a, b = t.b, c = t.c, x;
        if (a > b) { x = a; a = b; b = x; }
        if (b > c) { x = b; b = c; c = x; }
        if (a > b) { x = a; a = b; b = x; }
        return (a, b, c);
    }

    static double MeanLoopEdge(DMesh3 m, EdgeLoop lp)
    {
        double s = 0; int n = lp.VertexCount;
        for (int i = 0; i < n; ++i) s += (m.GetVertex(lp.Vertices[i]) - m.GetVertex(lp.Vertices[(i + 1) % n])).Length;
        return s / n;
    }

    static Vector3d RandomPoint(DMesh3 m, int tid, Rng rng)
    {
        double u = rng.Uniform(), v = rng.Uniform();
        if (u + v > 1) { u = 1 - u; v = 1 - v; }
        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
        m.GetTriVertices(tid, ref a, ref b, ref c);
        return a + u * (b - a) + v * (c - a);
    }

    // ---------------------------------------------------------------- tpms
    // The model is the DomainMesh of a lattice: a closed manifold solid with positive volume. Two lattices (gyroid sheet at 30 %, Schwarz D skeletal at 40 %) on the cell size
    // diag / 6 (12 cubes per cell). Oracles: Status Ok (or NotResolved: refused with the message, counted separately; any other status is a defect), the mesh passes
    // NotCleanReason (closed, manifold, oriented, no self intersections), the solid lies inside the domain (sampled vertices: outside the domain by at most half a cube plus the sliver guard (2/256 cube; proof in docs/guides/contouring-and-offsets.md), the linear interpolation of the marching cubes edges),
    // volume of the lattice over the volume of the domain equals RealizedVolumeFraction, a second Compute on the same instance and a fresh instance give the same bits.
    // The realized fraction against the target is reported (in the domain it depends on the cell count: ratio and domain size in cells are in the row).
    static void Tpms(DMesh3 mesh, double diag, ulong seed)
    {
        double vol = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        row["domain_volume_over_diag3"] = vol / (diag * diag * diag);
        if (!(vol > 0)) { refused = "domain volume not positive"; skipped = true; return; }
        if (MeshRobustRepair.NotCleanReason(mesh, false) != "") { refused = "domain not clean"; skipped = true; return; }
        var configs = new[] { (TpmsType.Gyroid, TpmsStyle.Sheet, 0.30, "gyroid_sheet"), (TpmsType.SchwarzD, TpmsStyle.SkeletalLow, 0.40, "schwarzd_skeletal") };
        var tree = new DMeshAABBTree3(mesh, true);
        foreach (var (type, style, frac, name) in configs) {
            double cell = diag / 6;
            Func<TpmsLattice> make = () => new TpmsLattice { Type = type, Style = style, CellSize = cell, Divisions = 12, VolumeFraction = frac, DomainMesh = mesh, VerifySelfIntersections = true, CancelF = Deadline(budgetS) };
            var sw = Stopwatch.StartNew();
            var t = make();
            t.Compute();
            row[name + "_ms"] = sw.ElapsedMilliseconds; row[name + "_status"] = t.Status.ToString();
            row[name + "_realized"] = t.RealizedVolumeFraction; row[name + "_target"] = frac; row[name + "_wall"] = t.MeanWallThickness; row[name + "_cubes"] = t.CellsEvaluated;
            if (t.Status == TpmsStatus.Cancelled) { row[name + "_budget"] = true; continue; }
            // a domain that holds no lattice at all (thinner than a cube: no cube of the grid inside) is a documented refusal (#2658), not a defect
            bool emptyDomain = t.Status == TpmsStatus.ContouringFailed && t.Message == "the lattice is empty in this domain";
            if (t.Status == TpmsStatus.NotResolved || t.Status == TpmsStatus.TooLarge || emptyDomain) { refused = name + ": " + t.Status; row[name + "_message"] = Head(t.Message); continue; }
            if (t.Status != TpmsStatus.Ok) { Defect(name + "_status_" + t.Status, 1); row[name + "_message"] = Head(t.Message); continue; }
            DMesh3 res = t.Mesh;
            row[name + "_tris"] = res.TriangleCount;
            string nc = res.TriangleCount == 0 ? "empty" : MeshRobustRepair.NotCleanReason(res, true);
            if (nc != "") { Defect(name + "_ok_but_not_clean", 1); row[name + "_not_clean"] = Head(nc); continue; }
            double lv = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
            row[name + "_fraction_in_domain"] = lv / vol;
            if (Math.Abs(lv / vol - t.RealizedVolumeFraction) > 1e-6 * Math.Max(1, lv / vol)) Defect(name + "_realized_fraction_differs_from_mesh_volume", Math.Abs(lv / vol - t.RealizedVolumeFraction));
            if (t.RealizedVolumeFraction > 0) row[name + "_realized_over_target"] = t.RealizedVolumeFraction / frac;
            // inside the domain
            var rng = new Rng(seed ^ 0x5851F42D4C957F2DUL);
            double cube = cell / 12, worst = 0; int outside = 0, checkedN = 0;
            for (int i = 0; i < 3000; ++i) {
                int v = rng.Below(res.MaxVertexID);
                if (!res.IsVertex(v)) continue;
                Vector3d p = res.GetVertex(v); ++checkedN;
                if (tree.IsInside(p)) continue;
                tree.FindNearestTriangle(p, out double d2);
                double dist = Math.Sqrt(d2) / cube;
                if (dist > 0.5 + 2.0 / 256) { ++outside; worst = Math.Max(worst, dist); }   // the proven bound: half a cube plus the two Snap of the sliver guard (PR 2928, #2658; was a quarter cube, an assumption)
            }
            row[name + "_outside_domain_vertices"] = outside; row[name + "_outside_worst_cubes"] = worst;
            if (outside > 0) Defect(name + "_outside_domain", worst);
            // reuse and determinism
            t.Compute();
            if (t.Status != TpmsStatus.Ok || !SamePositions(res, t.Mesh) || res.TriangleCount != t.Mesh.TriangleCount) Defect(name + "_reuse_differs", 1);
            var t2 = make(); t2.Compute();
            if (t2.Status != TpmsStatus.Ok || !SamePositions(res, t2.Mesh) || res.TriangleCount != t2.Mesh.TriangleCount) Defect(name + "_not_deterministic", 1);
        }
    }

    // ---------------------------------------------------------------- helpers
    static void Defect(string name, double value)
    {
        if (!defects.TryGetValue(name, out double old) || value > old) defects[name] = value;
    }

    static double MeanEdge(DMesh3 m)
    {
        double s = 0; int n = 0;
        foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); s += (m.GetVertex(ev.a) - m.GetVertex(ev.b)).Length; ++n; }
        return n > 0 ? s / n : 0;
    }

    static bool SameBits(double[] a, double[] b)
    {
        if (a.Length != b.Length) return false;
        for (int i = 0; i < a.Length; ++i) if (BitConverter.DoubleToInt64Bits(a[i]) != BitConverter.DoubleToInt64Bits(b[i])) return false;
        return true;
    }

    static bool SamePositions(DMesh3 a, DMesh3 b)
    {
        if (a.MaxVertexID != b.MaxVertexID) return false;
        for (int v = 0; v < a.MaxVertexID; ++v) {
            if (a.IsVertex(v) != b.IsVertex(v)) return false;
            if (!a.IsVertex(v)) continue;
            Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
            if (BitConverter.DoubleToInt64Bits(p.x) != BitConverter.DoubleToInt64Bits(q.x) || BitConverter.DoubleToInt64Bits(p.y) != BitConverter.DoubleToInt64Bits(q.y)
                || BitConverter.DoubleToInt64Bits(p.z) != BitConverter.DoubleToInt64Bits(q.z)) return false;
        }
        return true;
    }

    static double Pct(List<double> a, double q)
    {
        if (a.Count == 0) return double.NaN;
        a.Sort();
        return a[Math.Min(a.Count - 1, (int)(q * a.Count))];
    }

    static Func<bool> Deadline(double seconds)
    {
        var sw = Stopwatch.StartNew();
        return () => sw.Elapsed.TotalSeconds > seconds;
    }

    static DMesh3 Compact(DMesh3 m) { return m.IsCompact ? m : new DMesh3(m, true); }

    static ulong SeedOf(string id, string module)
    {
        ulong h = 1469598103934665603UL;
        foreach (char c in id + "/" + module) { h ^= c; h *= 1099511628211UL; }
        return h;
    }

    sealed class Rng
    {
        ulong s;
        public Rng(ulong seed) { s = seed; }
        public ulong Next() { ulong z = (s += 0x9E3779B97F4A7C15UL); z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL; z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL; return z ^ (z >> 31); }
        public int Below(int n) { return (int)(Next() % (ulong)Math.Max(1, n)); }
        public double Uniform() { return (Next() >> 11) * (1.0 / 9007199254740992.0); }
        public Vector3d Unit()
        {
            while (true) {
                var v = new Vector3d(2 * Uniform() - 1, 2 * Uniform() - 1, 2 * Uniform() - 1);
                double l = v.LengthSquared;
                if (l > 1e-4 && l <= 1) return v / Math.Sqrt(l);
            }
        }
    }

    static string Head(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        int nl = s.IndexOfAny(new[] { '\r', '\n' });
        if (nl >= 0) s = s.Substring(0, nl);
        return s.Length > 160 ? s.Substring(0, 160) : s;
    }

    static void Emit(string verdict)
    {
        row["verdict"] = verdict;
        if (refused != null) row["refused"] = Head(refused);
        row["defects"] = defects.ToDictionary(kv => kv.Key, kv => (object)(double.IsNaN(kv.Value) || double.IsInfinity(kv.Value) ? (object)kv.Value.ToString(ci) : kv.Value));
        var o = new Dictionary<string, object>();
        foreach (var kv in row)   // (NaN and infinities as strings: JSON has no literal for them)
            o[kv.Key] = kv.Value is double d && (double.IsNaN(d) || double.IsInfinity(d)) ? (object)d.ToString(ci) : kv.Value;
        Console.WriteLine(JsonSerializer.Serialize(o));
        Console.Out.Flush();
    }

    static DMesh3 Load(string file)
    {
        if (file.EndsWith(".tif", StringComparison.OrdinalIgnoreCase)) return LoadElevation(file);
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
        DMesh3 a = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
        // G3_WELD=1 (the scanned-sets workflow, OBJ files of scans: the reader keeps a vertex per texture seam, so the surface is open along the seams): join the coincident edges first
        if (Environment.GetEnvironmentVariable("G3_WELD") == "1") new MergeCoincidentEdges(a).Apply();
        return a;
    }

    // Branch-only G5 QuadRemesher robustness probe (#2535)
    static void QuadRobustProbe(DMesh3 mesh, double diag)
    {
        double edge = 0.04 * mesh.GetBounds().DiagonalLength;
        row["edge"] = edge;
        row["in_euler"] = mesh.VertexCount - mesh.EdgeCount + mesh.TriangleCount;
        row["in_closed"] = mesh.IsClosed();
        var inComps = new MeshConnectedComponents(mesh);
        inComps.FindConnectedT();
        row["in_comps"] = inComps.Count;

        var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge };
        var sw = Stopwatch.StartNew();
        qr.Compute();
        row["quad_ms"] = sw.ElapsedMilliseconds;
        row["q_status"] = qr.Status.ToString();
        row["not_clean_reason"] = qr.NotCleanReason;
        row["q_error"] = Head(qr.Error);
        row["qr_folded"] = qr.FoldedFaces;
        row["qr_dist"] = qr.ResultDistance;
        row["finer_scale"] = qr.FinerScale;
        row["remeshed_run"] = qr.RemeshedRun;

        if (qr.Status == QuadRemeshStatus.NoFaces || qr.Status == QuadRemeshStatus.NotClean) {
            double wall2p05 = QuadWall2P05(mesh);
            double ratio = edge > 0 && wall2p05 > 0 ? wall2p05 / edge : -1;
            row["wall_2p05_over_e"] = ratio;
            row["is_thin_wall"] = wall2p05 > 0 && wall2p05 <= 0.97 * edge;
            refused = qr.Status.ToString();
            return;
        }
        if (qr.Status != QuadRemeshStatus.Success) {
            refused = qr.Status.ToString();
            return;
        }

        bool silent = qr.NotCleanReason == null;
        row["reported_unclean"] = !silent;

        DPolyMesh pm = qr.Result;
        if (pm == null || pm.FaceCount == 0) {
            row["finite"] = false;
            if (silent) Defect("silent_empty", 1);
            return;
        }
        row["faces"] = pm.FaceCount;
        row["verts"] = pm.VertexCount;

        bool finite = true;
        for (int i = 0; i < pm.VertexCount; i++) {
            Vector3d p = pm.GetVertex(i);
            if (!double.IsFinite(p.x) || !double.IsFinite(p.y) || !double.IsFinite(p.z)) { finite = false; break; }
        }
        row["finite"] = finite;
        if (!finite) {
            if (silent) Defect("silent_non_finite", 1);
            return;
        }

        int quads = 0, degenFaces = 0;
        var uEdges = new Dictionary<long, List<int>>();
        var dEdges = new Dictionary<long, int>();
        var vFaces = new List<int>[pm.VertexCount];
        long nv = pm.VertexCount;
        long UK(int a, int b) => a < b ? a * nv + b : b * nv + a;
        long DK(int a, int b) => a * nv + b;
        double vol6 = 0;
        for (int f = 0; f < pm.FaceCount; f++) {
            int fn = pm.FaceVertexCount(f);
            if (fn == 4) quads++;
            if (fn < 3) { degenFaces++; continue; }
            var fvs = new int[fn];
            bool bad = false;
            for (int k = 0; k < fn; k++) {
                int vid = pm.GetFaceVertex(f, k);
                if (vid < 0 || vid >= pm.VertexCount) { bad = true; break; }
                fvs[k] = vid;
                if (vFaces[vid] == null) vFaces[vid] = new List<int>(4);
                vFaces[vid].Add(f);
            }
            if (bad) { degenFaces++; continue; }
            bool dup = false;
            for (int i = 0; i < fn && !dup; i++)
                for (int j = i + 1; j < fn; j++)
                    if (fvs[i] == fvs[j]) { dup = true; break; }
            if (dup) { degenFaces++; continue; }
            for (int k = 0; k < fn; k++) {
                int a = fvs[k], b = fvs[(k + 1) % fn];
                long uk = UK(a, b);
                if (!uEdges.TryGetValue(uk, out var list)) { list = new List<int>(2); uEdges[uk] = list; }
                list.Add(f);
                long dk = DK(a, b);
                dEdges[dk] = dEdges.TryGetValue(dk, out int dc) ? dc + 1 : 1;
            }
            Vector3d p0 = pm.GetVertex(fvs[0]);
            for (int k = 1; k + 1 < fn; k++) {
                Vector3d p1 = pm.GetVertex(fvs[k]), p2 = pm.GetVertex(fvs[k + 1]);
                vol6 += p0.Dot(p1.Cross(p2));
            }
        }
        row["quad_frac"] = (double)quads / pm.FaceCount;

        int boundaryEdges = 0, nonManifoldEdges = 0, inconsistentOrient = 0, bowtieVerts = 0;
        foreach (var kv in uEdges) {
            if (kv.Value.Count == 1) boundaryEdges++;
            else if (kv.Value.Count > 2) nonManifoldEdges++;
        }
        foreach (var kv in dEdges) if (kv.Value != 1) inconsistentOrient++;
        for (int vid = 0; vid < pm.VertexCount; vid++) {
            var inc = vFaces[vid];
            if (inc == null || inc.Count <= 2) continue;
            var localSet = new HashSet<int>(inc);
            var seen = new HashSet<int>();
            var q = new Queue<int>();
            q.Enqueue(inc[0]); seen.Add(inc[0]);
            while (q.Count > 0) {
                int cf = q.Dequeue();
                int fn = pm.FaceVertexCount(cf);
                for (int k = 0; k < fn; k++) {
                    int a = pm.GetFaceVertex(cf, k), b = pm.GetFaceVertex(cf, (k + 1) % fn);
                    if (a != vid && b != vid) continue;
                    foreach (int nb in uEdges[UK(a, b)])
                        if (localSet.Contains(nb) && seen.Add(nb)) q.Enqueue(nb);
                }
            }
            if (seen.Count != inc.Count) bowtieVerts++;
        }

        var skipped = new List<int>();
        DMesh3 tris = pm.ToDMesh3(out int[] _, skipped);
        bool triClosed = skipped.Count == 0 && tris.TriangleCount > 0 && tris.IsClosed();
        bool topoOk = triClosed && QuadComponentEulers(mesh).SequenceEqual(QuadComponentEulers(tris));

        var prc = new PolyRemeshCheck(mesh, pm, edge) { ComputeDistance = triClosed };
        bool prcRan = prc.Compute();
        degenFaces = Math.Max(degenFaces, prcRan ? prc.DegenerateFaces.Count : 0);
        bool orientOk = triClosed && prcRan && !prc.InsideOut && vol6 > 0;
        int foldedPrc = prcRan ? prc.FoldedFaces : -1;
        double hCertE = prcRan ? prc.Hausdorff : double.NaN;

        var inTree = new DMeshAABBTree3(mesh, true);
        var outDists = new List<double>(pm.VertexCount);
        for (int i = 0; i < pm.VertexCount; i++) {
            inTree.FindNearestTriangle(pm.GetVertex(i), out double d2);
            outDists.Add(Math.Sqrt(Math.Max(0, d2)));
        }
        outDists.Sort();
        double maxOutE = outDists.Count > 0 && edge > 0 ? outDists[outDists.Count - 1] / edge : double.NaN;
        double p95OutE = outDists.Count > 0 && edge > 0 ? outDists[(int)Math.Min(outDists.Count - 1, Math.Round(0.95 * (outDists.Count - 1)))] / edge : double.NaN;

        double maxInE = double.NaN, p95InE = double.NaN;
        if (tris.TriangleCount > 0) {
            var outTree = new DMeshAABBTree3(tris, true);
            var inDists = new List<double>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices()) {
                outTree.FindNearestTriangle(mesh.GetVertex(vid), out double d2);
                inDists.Add(Math.Sqrt(Math.Max(0, d2)));
            }
            inDists.Sort();
            maxInE = inDists.Count > 0 && edge > 0 ? inDists[inDists.Count - 1] / edge : double.NaN;
            p95InE = inDists.Count > 0 && edge > 0 ? inDists[(int)Math.Min(inDists.Count - 1, Math.Round(0.95 * (inDists.Count - 1)))] / edge : double.NaN;
        }

        int selfInt = -1;
        try { selfInt = tris.TriangleCount > 0 ? MeshRepairMetrics.SelfIntersections(tris) : -1; }
        catch { selfInt = -2; }

        row["non_manifold_edges"] = nonManifoldEdges;
        row["boundary_edges"] = boundaryEdges;
        row["inconsistent_orient"] = inconsistentOrient;
        row["bowtie_verts"] = bowtieVerts;
        row["degen_faces"] = degenFaces;
        row["tri_closed"] = triClosed;
        row["tri_skipped"] = skipped.Count;
        row["topo_ok"] = topoOk;
        row["orient_ok"] = orientOk;
        row["signed_vol"] = vol6 / 6.0;
        row["prc_ran"] = prcRan;
        row["folded_prc"] = foldedPrc;
        row["crossed"] = prcRan ? prc.CrossedFaces.Count : -1;
        row["opposed"] = prcRan ? prc.OpposedFaces.Count : -1;
        row["layered"] = prcRan ? prc.LayeredFaces.Count : -1;
        row["against_nearest"] = prcRan ? prc.AgainstNearest : -1;
        row["h_cert_e"] = hCertE;
        row["max_out_e"] = maxOutE;
        row["max_in_e"] = maxInE;
        row["p95_out_e"] = p95OutE;
        row["p95_in_e"] = p95InE;
        row["self_int"] = selfInt;
        row["self_int_clean_silent"] = silent && selfInt > 0;

        if (silent) {
            if (nonManifoldEdges > 0) Defect("silent_non_manifold", nonManifoldEdges);
            if (boundaryEdges > 0) Defect("silent_open_boundary", boundaryEdges);
            if (inconsistentOrient > 0) Defect("silent_inconsistent_orient", inconsistentOrient);
            if (bowtieVerts > 0) Defect("silent_bowtie", bowtieVerts);
            if (!triClosed) Defect("silent_tri_open", Math.Max(1, skipped.Count));
            if (!topoOk) Defect("silent_topo_mismatch", 1);
            if (!orientOk) Defect("silent_orient_inverted", 1);
            if (foldedPrc > 0) Defect("silent_folded", foldedPrc);
            if (degenFaces > 0) Defect("silent_degen_faces", degenFaces);
            if (!(hCertE <= 1.0)) Defect("silent_h_cert_far", double.IsFinite(hCertE) ? hCertE : -1);
            if (!(maxOutE <= 1.0)) Defect("silent_max_out_far", double.IsFinite(maxOutE) ? maxOutE : -1);
            if (!(maxInE <= 1.0)) Defect("silent_max_in_far", double.IsFinite(maxInE) ? maxInE : -1);
        }
    }

    static int[] QuadComponentEulers(DMesh3 m)
    {
        var comps = new MeshConnectedComponents(m);
        comps.FindConnectedT();
        var r = new List<int>();
        foreach (var c in comps.Components) {
            var vs = new HashSet<int>(); var es = new HashSet<int>();
            foreach (int t in c.Indices) {
                Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) { vs.Add(tv[k]); es.Add(te[k]); }
            }
            r.Add(vs.Count - es.Count + c.Indices.Length);
        }
        r.Sort();
        return r.ToArray();
    }

    static double QuadWall2P05(DMesh3 caller)
    {
        DMesh3 copy = new DMesh3(caller);
        var wt = new MeshWallThickness(copy) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
        if (!wt.Compute()) return 0;
        var items = new List<KeyValuePair<double, double>>();
        double total = 0;
        foreach (int t in copy.TriangleIndices()) {
            double th = wt.TriangleThickness[t];
            if (!(th > 0) || double.IsInfinity(th)) continue;
            double area = copy.GetTriArea(t);
            if (!(area > 0) || double.IsInfinity(area)) continue;
            items.Add(new KeyValuePair<double, double>(th, area)); total += area;
        }
        if (items.Count == 0 || !(total > 0)) return 0;
        items.Sort((x, y) => { int c = x.Key.CompareTo(y.Key); return c != 0 ? c : x.Value.CompareTo(y.Value); });
        double acc = 0, p05 = items[items.Count - 1].Key;
        foreach (var it in items) { acc += it.Value; if (acc >= 0.05 * total) { p05 = it.Key; break; } }
        double twoP05 = 2.0 * p05;
        return MathUtil.IsFinite(twoP05) && twoP05 > 0 ? twoP05 : 0;
    }
}
