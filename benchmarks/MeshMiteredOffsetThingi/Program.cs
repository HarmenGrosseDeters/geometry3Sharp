// MeshMiteredOffset on real solids (Thingi10K), judged by MiteredOffsetOracle. One process = one case
// (mesh, mode, distance as a fraction of the bounding box diagonal); the case prints exactly one JSON row. The row holds ids,
// sizes, verdicts and counts, never a coordinate or a mesh. The driver is thingi_offset.py (README.md).
//
//   MeshMiteredOffsetThingi <mesh> <Outward|Inward> <fraction> [miter_limit] [--variant master|B|abs|Babs] [--perm N]
//
// --variant switches the internal probe switches of #2363 (B: apex of a wedge with one shifted face moved onto both planes; abs: legacy corner clipped
// in the absolute frame; default master = both off); --perm N (N > 0) lists the triangles of the input in a seeded random order (the same solid, N = 0: the file's
// order), to measure how often the outcome depends on the order. N >= 50: the work mesh is renumbered by coordinates first (CanonicalInputOrderEnabled, #2764) after the
// permutation N - 50 (50: the file's order), so two such orders of one case must give the identical row. The row names both.
// N = 90 to 94 (#2764 frame check): the canonical order, the file's triangle order, and the input rotated by one of five fixed rotations about an axis through the origin
// (seeded, 10 to 350 degrees); N = 95: mirrored at x = 0 (winding flipped). The distance is that of the unrotated input (a fraction of its bounding box diagonal), so all
// frames offset the same solid by the same distance; a flip of the outcome between N = 50 and N = 90 to 95 is a dependence on the coordinate frame.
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
        double miter = args.Length > 3 && !args[3].StartsWith("--") ? double.Parse(args[3], ci) : 4.0;
        string variant = Opt(args, "--variant") ?? "master";
        if (variant != "master" && variant != "B" && variant != "abs" && variant != "Babs") { Console.Error.WriteLine("variant must be master, B, abs or Babs"); return 1; }
        int perm = int.Parse(Opt(args, "--perm") ?? "0", ci);
        MiteredOffsetHooks.SetProbeSwitches(wedgeApexShift: variant == "B" || variant == "Babs", cornerAbsoluteFrame: variant == "abs" || variant == "Babs");
        var row = new Dictionary<string, object> { ["id"] = id, ["mode"] = mode.ToString(), ["fraction"] = frac, ["miter_limit"] = miter, ["variant"] = variant, ["perm"] = perm };

        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        bool canonical = perm >= 50;  // (70..76 too)
        int shuffleSeed = perm >= 70 || (perm >= 40 && perm <= 45) ? 0 : canonical ? perm - 50 : perm;
        // perm 40..45 (#2764 retro): the file order (no canonical order) in frame 0..5, the old default seen in the frames of 90..95
        // perm 80..84 (#2641 probe): canonical order in the original frame with the rounding drift bound times 1.01, 1.02, 1.05, 1.1, 1.5
        if (perm >= 80 && perm <= 84) { double bf = new[] { 1.01, 1.02, 1.05, 1.1, 1.5 }[perm - 80]; MiteredOffsetHooks.SetProbeBoundFactor(bf); row["bound_factor"] = bf; }
        if (shuffleSeed > 0) mesh = Permuted(mesh, shuffleSeed);
        double diag = mesh.CachedBounds.DiagonalLength;          // (of the input as it is in the file, also where the frame is changed below)
        if (perm >= 90) mesh = Framed(mesh, perm - 90);
        if (perm >= 40 && perm <= 45) mesh = Framed(mesh, perm - 40);
        // perm 70..76 (#2641): canonical order with RepairRetryOrders = 3, in the original frame (70) or in frame 0..5 (71..76)
        int retryOrders = perm >= 70 && perm <= 76 ? 3 : 0;
        if (perm >= 71 && perm <= 76) mesh = Framed(mesh, perm - 71);
        double d = frac * diag;
        row["tris"] = mesh.TriangleCount;
        row["distance"] = d;
        try {
            var sw = Stopwatch.StartNew();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter,
                SafeRounding = true, SimplifyFlatRegions = true, RepairRetryOrders = retryOrders
            };
            MiteredOffsetHooks.SetCanonicalInputOrder(op, canonical);
            // the result that the 0.9 d verification refuses is examined before it is thrown away (the vertices closer than 0.9 d to the input, one line each)
            // the hook only keeps references (no cost on passing runs); the lines are built after a refusal and are not part of "ms"
            (DMesh3 r, DMesh3 inp, double dw)? lastVerify = null;
            MiteredOffsetHooks.SetVerifyHook(op, (r, inp, dw) => { lastVerify = (r, inp, dw); });
            var stages = MiteredOffsetHooks.StageProbe.Attach(op);
            var repairLog = new List<string>();
            MiteredOffsetHooks.SetRepairLog(l => repairLog.Add(l));
            bool ok;
            try { ok = op.Compute(); } finally { MiteredOffsetHooks.SetRepairLog(null); }
            row["repair_log"] = repairLog;
            row["stage_partition"] = stages.Partition; row["stage_normals"] = stages.Normals; row["stage_flags"] = stages.PlaneFlags; row["stage_pieces"] = stages.Pieces;
            row["patches"] = stages.Patches; row["active_patches"] = stages.ActivePatches; row["piece_tris"] = stages.PieceTriangles;
            { var c = MiteredOffsetHooks.RunCounters(op); row["boolean_pieces"] = c.pieces; row["convex_fell_back"] = c.convexFellBack; row["small_runs"] = c.smallRuns; row["thin_runs"] = c.thinRuns; }
            row["ms"] = sw.ElapsedMilliseconds;
            row["status"] = op.Status.ToString();
            if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) { Emit(row, "empty"); return 0; }
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success || op.Result == null) {
                row["error"] = Head(op.Error ?? "", 1400);
                if (lastVerify != null && (op.Error ?? "").Contains("below offset distance bound")) {
                    // 0.9 copies the verifier's bound (verify_result_distances_core minFactor)
                    var below = NotchDiagnostics(lastVerify.Value.inp, lastVerify.Value.r, lastVerify.Value.dw, 0.9);
                    if (below.Count > 0) row["below"] = below;
                }
                try { var loc = DegenerateLocation(op.Error ?? "", stages, mesh, d); if (loc != null) row["degenerate_at"] = loc; } catch (Exception) { }
                // #2763: a refusal that stopped on the pair-test budget is run again with 4 times the budget and, if it is still refused, with 16 times (the same input,
                // the same order); a rescued result gets the same checks as an ordinary success (closed, finite, clean, distance of the vertices, sampled oracle)
                if (repairLog.Exists(l => l.Contains("by_pair_tests=True"))) {
                    var probes = new List<string>();
                    foreach (long b in new[] { 20000000L, 80000000L }) {
                        var sw2 = Stopwatch.StartNew();
                        var log2 = new List<string>();
                        MiteredOffsetHooks.SetProbeBudget(b);
                        MiteredOffsetHooks.SetRepairLog(l => log2.Add(l));
                        var op2 = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter, SafeRounding = true, SimplifyFlatRegions = true };
                        MiteredOffsetHooks.SetCanonicalInputOrder(op2, canonical);
                        string outcome; bool rescued = false;
                        try {
                            if (op2.Compute()) {
                                rescued = true;
                                DMesh3 r2 = op2.Result;
                                string nc = !r2.IsClosed() ? "not closed" : !Invariance.AllFinite(r2) ? "non-finite" : MeshRobustRepair.NotCleanReason(r2, checkSelfIntersections: true);
                                var rep2 = MiteredOffsetOracle.CheckSampledContainment(mesh, r2, mode, d, miter);
                                var vt2 = new DMeshAABBTree3(mesh, autoBuild: true);
                                double vmin2 = double.MaxValue; int below2 = 0;
                                foreach (int vid in r2.VertexIndices()) { vt2.FindNearestTriangle(r2.GetVertex(vid), out double dq); double q = Math.Sqrt(dq) / d; if (q < vmin2) vmin2 = q; if (q < 0.9) ++below2; }
                                outcome = $"Success res_tris={r2.TriangleCount} clean={(string.IsNullOrEmpty(nc) ? "yes" : nc)} oracle={(rep2.Passed ? "ok" : "FAIL")} in_viol={rep2.MustBeInsideViolations} out_viol={rep2.MustBeOutsideViolations} dist_viol={rep2.SurfaceDistanceViolations} min_vertex_dist_over_d={vmin2:F6} below_0_9={below2}";
                            }
                            else outcome = "refused: " + Head(op2.Error ?? "", 160);
                        } catch (Exception e) { outcome = "error: " + e.GetType().Name; }
                        finally { MiteredOffsetHooks.SetProbeBudget(0); MiteredOffsetHooks.SetRepairLog(null); }
                        probes.Add($"budget {b}: {outcome} ({sw2.ElapsedMilliseconds} ms); " + string.Join(" | ", log2));
                        if (rescued) break;
                    }
                    row["budget_probe"] = probes;
                }
                // #2641 retry probe: a RoundingNotClean refusal without a budget stop is run again with the repair edit order variants 1, 2, 3 (same input, same order)
                if (retryOrders == 0 && (op.Error ?? "").Contains("RoundingNotClean") && !repairLog.Exists(l => l.Contains("by_pair_tests=True"))) {
                    var tries = new List<string>();
                    foreach (int vr in new[] { 1, 2, 3 }) {
                        var sw3 = Stopwatch.StartNew();
                        MiteredOffsetHooks.SetProbeVariant(vr);
                        var op3 = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter, SafeRounding = true, SimplifyFlatRegions = true };
                        MiteredOffsetHooks.SetCanonicalInputOrder(op3, canonical);
                        string outcome; bool rescued = false;
                        try {
                            if (op3.Compute()) {
                                rescued = true;
                                DMesh3 r3 = op3.Result;
                                string nc = !r3.IsClosed() ? "not closed" : !Invariance.AllFinite(r3) ? "non-finite" : MeshRobustRepair.NotCleanReason(r3, checkSelfIntersections: true);
                                var rep3 = MiteredOffsetOracle.CheckSampledContainment(mesh, r3, mode, d, miter);
                                var vt3 = new DMeshAABBTree3(mesh, autoBuild: true);
                                double vmin3 = double.MaxValue; int below3 = 0;
                                foreach (int vid in r3.VertexIndices()) { vt3.FindNearestTriangle(r3.GetVertex(vid), out double dq); double q = Math.Sqrt(dq) / d; if (q < vmin3) vmin3 = q; if (q < 0.9) ++below3; }
                                outcome = $"Success res_tris={r3.TriangleCount} clean={(string.IsNullOrEmpty(nc) ? "yes" : nc)} oracle={(rep3.Passed ? "ok" : "FAIL")} min_vertex_dist_over_d={vmin3:F6} below_0_9={below3}";
                            }
                            else outcome = "refused: " + Head(op3.Error ?? "", 120);
                        } catch (Exception e) { outcome = "error: " + e.GetType().Name; }
                        finally { MiteredOffsetHooks.SetProbeVariant(0); }
                        tries.Add($"variant {vr}: {outcome} ({sw3.ElapsedMilliseconds} ms)");
                        if (rescued) break;
                    }
                    row["retry_probe"] = tries;
                }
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
            // #2740: the distance of every result vertex to the input, in units of d: the minimum and the count in the band the 0.9 d verification does not see
            // (0.9 d <= dist < 1 - 1e-5 of d); DoubleSided rim vertices are exempt in the verifier up to 1.1 d from open edges, so that mode is only reported
            {
                var vtree = new DMeshAABBTree3(mesh, autoBuild: true);
                double vmin = double.MaxValue; int band = 0, below = 0, nv = 0;
                foreach (int vid in res.VertexIndices()) {
                    vtree.FindNearestTriangle(res.GetVertex(vid), out double dsq);
                    double r = Math.Sqrt(dsq) / d; ++nv;
                    if (r < vmin) vmin = r;
                    if (r < 0.9) ++below; else if (r < 1 - 1e-5) ++band;
                }
                row["min_vertex_dist_over_d"] = vmin; row["vertices_in_band"] = band; row["vertices_below_0_9"] = below; row["result_vertices"] = nv;
            }
            var rep = MiteredOffsetOracle.CheckSampledContainment(mesh, res, mode, d, miter);
            row["samples"] = rep.SamplesChecked;
            row["surface_samples"] = rep.SurfaceSamplesChecked;
            row["inside_violations"] = rep.MustBeInsideViolations;
            row["outside_violations"] = rep.MustBeOutsideViolations;
            row["distance_violations"] = rep.SurfaceDistanceViolations;
            row["min_surface_dist_over_d"] = rep.MinObservedSurfaceDist / d;
            row["max_surface_dist_over_d"] = rep.MaxObservedSurfaceDist / d;
            if (Array.IndexOf(args, "--diag") >= 0) row["diag_test"] = NotchDiagnostics(mesh, res, d, 2.0);      // (exercises the diagnostics on a passing case)
            if (!rep.Passed) {
                row["oracle"] = Head(rep.FailureSummary);
                row["notches"] = NotchDiagnostics(mesh, res, d);
                Emit(row, "oracle-fail");
                return 0;
            }
            Emit(row, "ok");
        }
        catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit(row, "error");
        }
        return 0;
    }


    // #2764 frame check: the same solid in another coordinate frame: k = 0 to 4 rotations about seeded axes through the origin (10 to 350 degrees), k = 5 a mirror at x = 0
    // (the winding is flipped, so the solid stays outward)
    static DMesh3 Framed(DMesh3 m, int k)
    {
        var rnd = new Random(7000 + k);
        Matrix3d rot = Matrix3d.Identity;
        if (k < 5) {
            var axis = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
            rot = Matrix3d.AxisAngleD(axis, 10 + 340 * rnd.NextDouble());
        }
        var r = new DMesh3();
        var map = new int[m.MaxVertexID];
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            map[v] = r.AppendVertex(k < 5 ? rot * p : new Vector3d(-p.x, p.y, p.z));
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i tr = m.GetTriangle(t);
            if (k < 5) r.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]);
            else r.AppendTriangle(map[tr.a], map[tr.c], map[tr.b]);
        }
        return r;
    }

    // #2764 cause analysis: the rounding repair's message names where a degenerate triangle is left ("eg at x y z", work frame). One coordinate-free line: the kind of input
    // feature nearest to it (as NotchDiagnostics) and the nearest triangle's patch (size, shifted-plane flag, spread in units of d).
    static List<string> DegenerateLocation(string error, MiteredOffsetHooks.StageProbe st, DMesh3 input, double d)
    {
        var m = System.Text.RegularExpressions.Regex.Match(error, @"eg at (\S+) (\S+) (\S+?)[;,]");
        if (!m.Success || st.WorkMesh == null) return null;
        var p = new Vector3d(double.Parse(m.Groups[1].Value, ci), double.Parse(m.Groups[2].Value, ci), double.Parse(m.Groups[3].Value, ci));
        double ratio = st.WorkMesh.CachedBounds.DiagonalLength / input.CachedBounds.DiagonalLength;      // (2^-scaleExp)
        double dw = d * ratio;
        var probe = new DMesh3(); probe.AppendVertex(p);
        var lines = NotchDiagnostics(st.WorkMesh, probe, dw, 1e9);
        var tree = new DMeshAABBTree3(st.WorkMesh, autoBuild: true);
        int tid = tree.FindNearestTriangle(p, out double dsq);
        int pid = st.TriPatch != null && tid >= 0 && tid < st.TriPatch.Length ? st.TriPatch[tid] : -1;
        string patch = pid < 0 ? "no patch" : $"patch_tris={st.PatchSize.GetValueOrDefault(pid)} active={st.PatchActive(pid)} spread_over_d={st.PatchSpread(pid) / dw:E2}";
        for (int i = 0; i < lines.Count; ++i) lines[i] = lines[i] + $" | dist_over_d={Math.Sqrt(dsq) / dw:F3} {patch}";
        return lines;
    }

    // Where the result is closer than 0.98 d to the input: one coordinate-free line per vertex (worst first, at most 12): the deficit
    // 1 - dist/d, the kind of input feature the vertex is nearest to (F face interior, E edge, V vertex) with its dihedral angles (convex
    // or concave, degrees), the number of input triangles within 1.5 d and of distinct normal directions among them (5 degrees). Used to find
    // the corner type of a notch and to build a procedural repro; no coordinate, id of the model only in the row.
    static List<string> NotchDiagnostics(DMesh3 input, DMesh3 result, double d, double below = 0.98)
    {
        var tree = new DMeshAABBTree3(input, autoBuild: true);
        var found = new List<(double dist, int vid)>();
        foreach (int vid in result.VertexIndices()) {
            tree.FindNearestTriangle(result.GetVertex(vid), out double dsq);
            if (Math.Sqrt(dsq) < below * d) found.Add((Math.Sqrt(dsq), vid));
        }
        found.Sort((a, b) => a.dist.CompareTo(b.dist));
        var lines = new List<string>();
        foreach (var (dist, vid) in found) {
            if (lines.Count >= 12) break;
            Vector3d p = result.GetVertex(vid);
            int tid = tree.FindNearestTriangle(p);
            Triangle3d tri = new Triangle3d(); input.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
            var dp = new DistPoint3Triangle3(p, tri).Compute();
            Vector3d b = dp.TriangleBaryCoords;
            double eps = 1e-7;
            int zeros = (b.x < eps ? 1 : 0) + (b.y < eps ? 1 : 0) + (b.z < eps ? 1 : 0);
            string kind;
            if (zeros == 0) kind = "F";
            else if (zeros == 1) kind = "E " + EdgeAngle(input, tid, b.x < eps ? 0 : b.y < eps ? 1 : 2);
            else {
                Index3i tv = input.GetTriangle(tid);
                int iv = b.x >= eps ? tv.a : b.y >= eps ? tv.b : tv.c;
                var angles = new List<string>();
                foreach (int eid in input.VtxEdgesItr(iv)) {
                    Index2i et = input.GetEdgeT(eid);
                    if (et.b == DMesh3.InvalidID) { angles.Add("open"); continue; }
                    angles.Add(EdgeAngleOfEdge(input, eid));
                }
                kind = "V val=" + angles.Count + " [" + string.Join(" ", angles) + "]";
            }
            int near = 0; var normals = new List<Vector3d>();
            foreach (int t in input.TriangleIndices()) {
                input.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                if (new DistPoint3Triangle3(p, tri).Get() > 1.5 * d) continue;
                near++;
                Vector3d n = input.GetTriNormal(t);
                bool dup = false;
                foreach (var m in normals) if (n.Dot(m) > Math.Cos(5 * Math.PI / 180)) { dup = true; break; }
                if (!dup) normals.Add(n);
            }
            lines.Add($"deficit={1 - dist / d:F4} {kind} near_tris={near} directions={normals.Count} res_valence={result.GetVtxEdgeCount(vid)}");
        }
        return lines;
    }

    static string EdgeAngle(DMesh3 m, int tid, int localEdge)
        => EdgeAngleOfEdge(m, m.GetTriEdge(tid, localEdge));

    // signed dihedral of an edge in degrees: "convex 90" (the solid's outside angle), "concave 90", "flat"
    static string EdgeAngleOfEdge(DMesh3 m, int eid)
    {
        Index2i et = m.GetEdgeT(eid);
        if (et.b == DMesh3.InvalidID) return "open";
        Vector3d n1 = m.GetTriNormal(et.a), n2 = m.GetTriNormal(et.b);
        double ang = Math.Acos(Math.Max(-1.0, Math.Min(1.0, n1.Dot(n2)))) * 180 / Math.PI;
        Index2i ov = m.GetEdgeOpposingV(eid);
        Vector3d p0 = m.GetVertex(m.GetEdgeV(eid).a);
        bool convex = (m.GetVertex(ov.b) - p0).Dot(n1) < 0;
        return ang < 1 ? "flat " + ang.ToString("0.000", ci) : (convex ? "convex " : "concave ") + Math.Round(ang, ang < 10 ? 2 : 0);
    }

    // the first line of a message, numbers masked so that the failure classes group (a class is the text without digits)
    static string Head(string s, int max = 160)
    {
        if (string.IsNullOrEmpty(s)) return "";
        int nl = s.IndexOfAny(new[] { '\r', '\n' });
        if (nl >= 0) s = s.Substring(0, nl);
        return s.Length > max ? s.Substring(0, max) : s;
    }

    static string Opt(string[] args, string name)
    {
        int i = Array.IndexOf(args, name);
        return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
    }

    // the same solid with the triangles listed in another order (seeded Fisher-Yates; vertices and the orientation of every triangle unchanged)
    static DMesh3 Permuted(DMesh3 m, int seed)
    {
        var map = new Dictionary<int, int>();
        var r = new DMesh3();
        foreach (int v in m.VertexIndices()) map[v] = r.AppendVertex(m.GetVertex(v));
        var tris = new List<Index3i>();
        foreach (int t in m.TriangleIndices()) { Index3i f = m.GetTriangle(t); tris.Add(new Index3i(map[f.a], map[f.b], map[f.c])); }
        var rng = new Random(seed * 7919 + 1);
        for (int i = tris.Count - 1; i > 0; --i) { int j = rng.Next(i + 1); (tris[i], tris[j]) = (tris[j], tris[i]); }
        foreach (Index3i f in tris) r.AppendTriangle(f);
        return r;
    }

    static void Emit(Dictionary<string, object> row, string verdict)
    {
        row["verdict"] = verdict;
        row["peak_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 / (1024 * 1024);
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
