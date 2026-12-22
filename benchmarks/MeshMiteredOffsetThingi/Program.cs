using System.Linq;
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
        if (args.Length > 0 && args[0] == "--canary")
            return RunCanaries();
        if (args.Length < 3) {
            Console.Error.WriteLine("usage: MeshMiteredOffsetThingi <mesh> <Outward|Inward|DoubleSided> <fraction> [miter_limit] [--variant master|B|abs|Babs] [--perm N] [--canonical on|off] [--repair-first]  |  --canary");
            return 1;
        }
        string id = Path.GetFileNameWithoutExtension(args[0]);
        if (string.IsNullOrEmpty(args[1]) || !char.IsLetter(args[1][0]) || !Enum.TryParse(args[1], out MeshMiteredOffset.OffsetModes mode) || !Enum.IsDefined(typeof(MeshMiteredOffset.OffsetModes), mode)) {
            Console.Error.WriteLine("mode must be Outward, Inward or DoubleSided");
            return 1;
        }
        double frac = double.Parse(args[2], ci);
        double miter = args.Length > 3 && !args[3].StartsWith("--") ? double.Parse(args[3], ci) : 4.0;
        string variant = Opt(args, "--variant") ?? "master";
        if (variant != "master" && variant != "B" && variant != "abs" && variant != "Babs") { Console.Error.WriteLine("variant must be master, B, abs or Babs"); return 1; }
        string permOpt = Opt(args, "--perm");
        int perm = int.Parse(permOpt ?? "0", ci);
        int canonIdx = Array.IndexOf(args, "--canonical");
        bool canonical;
        if (canonIdx >= 0) {
            string canonOpt = canonIdx + 1 < args.Length ? args[canonIdx + 1] : null;
            if (canonOpt == "on") canonical = true;
            else if (canonOpt == "off") canonical = false;
            else { Console.Error.WriteLine("canonical must be on or off"); return 1; }
        } else canonical = permOpt == null || perm >= 50;      // match shipped master default (CanonicalInputOrderEnabled = true) when --perm is omitted
        bool repairFirst = Array.IndexOf(args, "--repair-first") >= 0;
        MiteredOffsetHooks.SetProbeSwitches(wedgeApexShift: variant == "B" || variant == "Babs", cornerAbsoluteFrame: variant == "abs" || variant == "Babs");
        var row = new Dictionary<string, object> { ["id"] = id, ["mode"] = mode.ToString(), ["fraction"] = frac, ["miter_limit"] = miter, ["variant"] = variant, ["perm"] = perm, ["canonical"] = canonical };

        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        if (repairFirst) {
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
        int shuffleSeed = perm >= 50 ? perm - 50 : perm;
        if (shuffleSeed > 0) mesh = Permuted(mesh, shuffleSeed);
        double diag = mesh.CachedBounds.DiagonalLength;
        double d = frac * diag;
        row["tris"] = mesh.TriangleCount;
        row["distance"] = d;
        try {
            var sw = Stopwatch.StartNew();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter,
                SafeRounding = true, SimplifyFlatRegions = true
            };
            MiteredOffsetHooks.SetCanonicalInputOrder(op, canonical);
            // the result that the 0.9 d verification refuses is examined before it is thrown away (the vertices closer than 0.9 d to the input, one line each)
            // the hook only keeps references (no cost on passing runs); the lines are built after a refusal and are not part of "ms"
            (DMesh3 r, DMesh3 inp, double dw)? lastVerify = null;
            MiteredOffsetHooks.SetVerifyHook(op, (r, inp, dw) => { lastVerify = (r, inp, dw); });
            DMesh3 pieces = null; var rejected = MiteredOffsetHooks.LogRejectedPieces(); MiteredOffsetHooks.CapturePatches(op);
            MiteredOffsetHooks.SetPiecesHook(op, (wm, comb) => { pieces = comb; });
            bool ok = op.Compute();
            row["ms"] = sw.ElapsedMilliseconds;
            row["status"] = op.Status.ToString();
            row["cut_back_corners"] = MiteredOffsetHooks.CutBackCornerCount(op);
            if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) { Emit(row, "empty"); return 0; }
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success || op.Result == null) {
                row["error"] = Head(op.Error ?? "", 1400);
                if (lastVerify != null && (op.Error ?? "").Contains("below offset distance bound")) {
                    // 0.9 copies the verifier's bound (verify_result_distances_core minFactor)
                    var below = NotchDiagnostics(lastVerify.Value.inp, lastVerify.Value.r, lastVerify.Value.dw, 0.9);
                    if (below.Count > 0) row["below"] = below;
                    if (pieces != null) row["coverage"] = CoverageDiagnostics(lastVerify.Value.inp, pieces, lastVerify.Value.r, lastVerify.Value.dw, 0.9, rejected);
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
            var rep = MiteredOffsetOracle.CheckSampledContainment(mesh, res, mode, d, miter);
            row["samples"] = rep.SamplesChecked;
            row["surface_samples"] = rep.SurfaceSamplesChecked;
            row["inside_violations"] = rep.MustBeInsideViolations;
            row["outside_violations"] = rep.MustBeOutsideViolations;
            row["distance_violations"] = rep.SurfaceDistanceViolations;
            row["min_surface_dist_over_d"] = rep.MinObservedSurfaceDist / d;
            row["max_surface_dist_over_d"] = rep.MaxObservedSurfaceDist / d;
            if (Array.IndexOf(args, "--diag") >= 0 && lastVerify != null && pieces != null)
                row["coverage_test"] = CoverageDiagnostics(lastVerify.Value.inp, pieces, lastVerify.Value.r, lastVerify.Value.dw, 2.0, rejected);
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
            string inner = InnerSummary(e);
            if (inner != null) row["inner"] = inner;
            Emit(row, "error");
        }
        return 0;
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

    // #2363: is a too-close spot left open by the offset pieces, or did the boolean and its repair lose a covered spot? One coordinate-free line
    // per vertex (worst first, one per result component and nearest input triangle, at most 14). "out" is the point 1e-3 d outside the result
    // at the vertex; "up h" the point h*d above the nearest input triangle. Each gives the winding numbers input/pieces/result:
    // pieces 0 = no piece covers the point, pieces >= 1 with result 0 = covered, but missing in the result.
    static List<string> CoverageDiagnostics(DMesh3 input, DMesh3 pieces, DMesh3 result, double d, double below, List<(Vector3d at, string why)> rejected)
    {
        var tree = new DMeshAABBTree3(input, autoBuild: true);
        int[] comp = Components(result);
        var pieceComp = Components(pieces);
        var found = new List<(double dist, int vid, int tid, Vector3d near)>();
        foreach (int vid in result.VertexIndices()) {
            Vector3d p = result.GetVertex(vid);
            int tid = tree.FindNearestTriangle(p, out double dsq);
            if (Math.Sqrt(dsq) >= below * d) continue;
            Triangle3d tri = new Triangle3d(); input.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
            var dp = new DistPoint3Triangle3(p, tri).Compute();
            found.Add((Math.Sqrt(dsq), vid, tid, dp.TriangleClosest));
        }
        found.Sort((a, b) => a.dist != b.dist ? a.dist.CompareTo(b.dist) : a.vid.CompareTo(b.vid));
        var lines = new List<string> { $"vertices={found.Count} result_components={comp.Where(c => c >= 0).Distinct().Count()} input_wn_components={Components(input).Where(c => c >= 0).Distinct().Count()} rejected: {string.Join(" ", rejected.GroupBy(r => r.why).OrderBy(g => g.Key, StringComparer.Ordinal).Select(g => g.Key + "x" + g.Count()))}" };
        // (a closed piece whose box does not hold the point adds nothing)
        int npc = pieceComp.Length == 0 ? 0 : pieceComp.Max() + 1;
        var box = new AxisAlignedBox3d[npc]; var ptris = new List<int>[npc];
        for (int i = 0; i < npc; ++i) { box[i] = AxisAlignedBox3d.Empty; ptris[i] = new List<int>(); }
        foreach (int t in pieces.TriangleIndices()) { Index3i f = pieces.GetTriangle(t); int c = pieceComp[t]; ptris[c].Add(t); box[c].Contain(pieces.GetVertex(f.a)); box[c].Contain(pieces.GetVertex(f.b)); box[c].Contain(pieces.GetVertex(f.c)); }
        bool covered(Vector3d q) { for (int i = 0; i < npc; ++i) if (box[i].Contains(q)) { double w = 0; foreach (int t in ptris[i]) w += SolidAngle(pieces, t, q); if (w > 0.25) return true; } return false; }
        var seen = new HashSet<(int, int)>();
        foreach (var (dist, vid, tid, near) in found) {
            if (lines.Count >= 15) break;
            int rc = -1; Vector3d vn = Vector3d.Zero;
            foreach (int t in result.VtxTrianglesItr(vid)) { rc = comp[t]; vn += result.GetTriNormal(t); }
            if (!seen.Add((rc, tid))) continue;
            double vol = 0; int rtris = 0;
            foreach (int t in result.TriangleIndices()) {
                if (comp[t] != rc) continue;
                Index3i f = result.GetTriangle(t); rtris++;
                vol += (result.GetVertex(f.a) - near).Dot((result.GetVertex(f.b) - near).Cross(result.GetVertex(f.c) - near)) / 6;
            }
            Vector3d a = input.GetVertex(input.GetTriangle(tid).a), b = input.GetVertex(input.GetTriangle(tid).b), c = input.GetVertex(input.GetTriangle(tid).c);
            Vector3d n = (b - a).Cross(c - a).Normalized;
            double longest = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
            double alt = (b - a).Cross(c - a).Length / longest;
            string Wn(Vector3d q) => $"{Winding(input, q):F2}/{Winding(pieces, q):F2}/{Winding(result, q):F2}";
            int hit = tree.FindNearestHitTriangle(new Ray3d(near + 1e-6 * d * n, n));
            string wall = "none";
            if (hit != DMesh3.InvalidID) { var rh = MeshQueries.TriangleIntersection(input, hit, new Ray3d(near + 1e-6 * d * n, n)); wall = (rh.RayParameter / d).ToString("F3"); }
            var sb = new System.Text.StringBuilder();
            sb.Append($"dist={dist / d:F4} comp_tris={rtris} comp_vol={vol / (d * d * d):G4} tri_long={longest / d:G4} tri_alt={alt / d:G4} next_wall={wall}");
            if (vn.Normalize() > 0) sb.Append(" out " + Wn(result.GetVertex(vid) + 1e-3 * d * vn));
            foreach (double h in new[] { 0.02, 0.25, 0.5, 0.75, 0.95 }) sb.Append($" up{h} " + Wn(near + h * d * n));
            // open points around the vertex: outside the input and the result although closer than 0.9 d to the input; is any piece there?
            int open = 0, uncovered = 0, unclear = 0;
            Vector3d rv = result.GetVertex(vid);
            foreach (int t in result.VtxTrianglesItr(vid))      // just outside the result faces at the vertex: a gap can be far thinner than any fixed ring of points
                foreach (double w in new[] { 0.03, 0.1, 0.3 })
                foreach (double eps in new[] { 1e-3, 1e-4, 1e-5 }) {
                    Vector3d q = rv + w * (result.GetTriCentroid(t) - rv) + eps * d * result.GetTriNormal(t);
                    if (Math.Abs(Winding(input, q)) > 0.01 || Math.Abs(Winding(result, q)) > 0.01) continue;
                    tree.FindNearestTriangle(q, out double qsq);
                    if (Math.Sqrt(qsq) >= 0.9 * d) continue;
                    open++;
                    double wp = Winding(pieces, q);
                    if (Math.Abs(wp) < 0.01) uncovered++; else if (Math.Abs(wp - Math.Round(wp)) > 0.01) unclear++;
                }
            sb.Append($" open={open} uncovered={uncovered} unclear={unclear}");
            Vector3d mid = (a + b + c) / 3;
            sb.Append(" centroid_up0.5 " + Wn(mid + 0.5 * d * n));
            sb.Append(" covering_pieces_up0.5=" + CoveringPieces(pieces, pieceComp, near + 0.5 * d * n));
            sb.Append(" || " + MiteredOffsetHooks.EdgeReport(near, d, covered) + " ||");
            foreach (var (at, why) in rejected.OrderBy(r => r.at.Distance(near)).Take(3)) sb.Append($" rejected {why} at {at.Distance(near) / d:F3}d");
            lines.Add(sb.ToString());
        }
        return lines;
    }

    // connected component of every triangle (-1: no such triangle)
    static int[] Components(DMesh3 m)
    {
        var comp = new int[m.MaxTriangleID]; Array.Fill(comp, -1);
        int n = 0; var stack = new Stack<int>();
        foreach (int s in m.TriangleIndices()) {
            if (comp[s] >= 0) continue;
            comp[s] = n; stack.Push(s);
            while (stack.Count > 0) {
                Index3i nb = m.GetTriNeighbourTris(stack.Pop());
                for (int j = 0; j < 3; ++j) if (nb[j] >= 0 && comp[nb[j]] < 0) { comp[nb[j]] = n; stack.Push(nb[j]); }
            }
            n++;
        }
        return comp;
    }

    static double SolidAngle(DMesh3 m, int t, Vector3d q)
    {
        Index3i f = m.GetTriangle(t);
        Vector3d a = m.GetVertex(f.a) - q, b = m.GetVertex(f.b) - q, c = m.GetVertex(f.c) - q;
        double la = a.Length, lb = b.Length, lc = c.Length;
        return 2 * Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb) / (4 * Math.PI);
    }

    static double Winding(DMesh3 m, Vector3d q)
    {
        double w = 0;
        foreach (int t in m.TriangleIndices()) w += SolidAngle(m, t, q);
        return w;
    }

    static int CoveringPieces(DMesh3 m, int[] comp, Vector3d q)
    {
        var w = new Dictionary<int, double>();
        foreach (int t in m.TriangleIndices()) { w.TryGetValue(comp[t], out double x); w[comp[t]] = x + SolidAngle(m, t, q); }
        return w.Values.Count(x => x > 0.5);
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
        return ang < 1 ? "flat" : (convex ? "convex " : "concave ") + Math.Round(ang);
    }

    // the first line of a message, numbers masked so that the failure classes group (a class is the text without digits)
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

    // Procedural canaries for #3134: cube [0,100]^3, icosphere R=50 (subdiv 3), thin plate [0,100]x[0,100]x[0,1],
    // and open wave sheet (DoubleSided at 0.01 * diag, total wall 2 * d). Any failure exits 1 to void the shard.
    static int RunCanaries()
    {
        var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double frac, string expect)[] {
            ("canary-cube", MakeBox(0, 0, 0, 100, 100, 100), MeshMiteredOffset.OffsetModes.Outward, 0.02, "ok"),
            ("canary-cube", MakeBox(0, 0, 0, 100, 100, 100), MeshMiteredOffset.OffsetModes.Inward, 0.02, "ok"),
            ("canary-icosphere", MakeIcosphere(50.0, 3), MeshMiteredOffset.OffsetModes.Outward, 0.02, "ok"),
            ("canary-icosphere", MakeIcosphere(50.0, 3), MeshMiteredOffset.OffsetModes.Inward, 0.02, "ok"),
            ("canary-thin-plate", MakeBox(0, 0, 0, 100, 100, 1), MeshMiteredOffset.OffsetModes.Inward, 0.02, "empty"),
            ("canary-wavesheet", MakeWaveSheet(8, 8), MeshMiteredOffset.OffsetModes.DoubleSided, 0.01, "ok"),
        };
        bool allPass = true;
        foreach (var c in cases) {
            double diag = c.mesh.CachedBounds.DiagonalLength;
            double d = c.frac * diag;
            var row = new Dictionary<string, object> {
                ["canary"] = true, ["id"] = c.name, ["mode"] = c.mode.ToString(), ["fraction"] = c.frac,
                ["tris"] = c.mesh.TriangleCount, ["distance"] = d, ["canonical"] = true, ["expected"] = c.expect
            };
            string v;
            try {
                var sw = Stopwatch.StartNew();
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(c.mesh), Mode = c.mode, Distance = d, MiterLimit = 4.0,
                    SafeRounding = true, SimplifyFlatRegions = true
                };
                MiteredOffsetHooks.SetCanonicalInputOrder(op, true);
                bool ok = op.Compute();
                row["ms"] = sw.ElapsedMilliseconds;
                row["status"] = op.Status.ToString();
                if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) v = "empty";
                else if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success || op.Result == null) {
                    row["error"] = Head(op.Error ?? "");
                    v = "refused";
                } else {
                    DMesh3 res = op.Result;
                    row["res_tris"] = res.TriangleCount;
                    string notClean = !res.IsClosed() ? "not closed"
                        : !Invariance.AllFinite(res) ? "non-finite"
                        : MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
                    if (!string.IsNullOrEmpty(notClean)) { row["not_clean"] = Head(notClean); v = "not-clean"; }
                    else {
                        var rep = MiteredOffsetOracle.CheckSampledContainment(c.mesh, res, c.mode, d, 4.0);
                        row["inside_violations"] = rep.MustBeInsideViolations;
                        row["outside_violations"] = rep.MustBeOutsideViolations;
                        row["distance_violations"] = rep.SurfaceDistanceViolations;
                        if (!rep.Passed) { row["oracle"] = Head(rep.FailureSummary); v = "oracle-fail"; }
                        else v = "ok";
                    }
                }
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
            new[] { v0, v2, v1 }, new[] { v0, v3, v2 },
            new[] { v4, v5, v6 }, new[] { v4, v6, v7 },
            new[] { v0, v1, v5 }, new[] { v0, v5, v4 },
            new[] { v2, v3, v7 }, new[] { v2, v7, v6 },
            new[] { v0, v4, v7 }, new[] { v0, v7, v3 },
            new[] { v1, v2, v6 }, new[] { v1, v6, v5 },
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

    static DMesh3 MakeWaveSheet(int nx, int ny)
    {
        var m = new DMesh3(false, false, false, false);
        var vid = new int[nx + 1, ny + 1];
        for (int i = 0; i <= nx; i++) {
            double u = (double)i / nx;
            for (int j = 0; j <= ny; j++) {
                double v = (double)j / ny;
                double z = 0.08 * (u - 0.5) * (v - 0.5) * 4.0 + 0.03 * ((i + j) & 1);
                vid[i, j] = m.AppendVertex(new Vector3d(u, v, z));
            }
        }
        for (int i = 0; i < nx; i++) {
            for (int j = 0; j < ny; j++) {
                m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
            }
        }
        return m;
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
