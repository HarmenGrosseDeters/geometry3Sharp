// MeshMiteredOffset on real solids (Thingi10K), judged by MiteredOffsetOracle. One process = one case
// (mesh, mode, distance as a fraction of the bounding box diagonal); the case prints exactly one JSON row. The row holds ids,
// sizes, verdicts and counts, never a coordinate or a mesh. The driver is thingi_offset.py (README.md).
//
//   MeshMiteredOffsetThingi <mesh> <Outward|Inward> <fraction> [miter_limit]
//
// verdict: ok (Success, clean, oracle passed), empty (an Inward inset that consumed the solid: Compute() true, no result),
// oracle-fail (Success but the oracle found a violation), not-clean (Success but the result is not a clean closed solid),
// refused (a status other than Success/Empty: the status name is in "status"), error (an exception), load-failed.
using System;
using System.Linq;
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
        var row = new Dictionary<string, object> { ["id"] = id, ["mode"] = mode.ToString(), ["fraction"] = frac, ["miter_limit"] = miter };

        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        double diag = mesh.CachedBounds.DiagonalLength;
        double d = frac * diag;
        row["tris"] = mesh.TriangleCount;
        row["distance"] = d;
        try {
            var sw = Stopwatch.StartNew();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter,
                SafeRounding = true, SimplifyFlatRegions = false
            };
            // the result that the 0.9 d verification refuses is examined before it is thrown away (the vertices closer than 0.9 d to the input, one line each)
            // the hook only keeps references (no cost on passing runs); the lines are built after a refusal and are not part of "ms"
            (DMesh3 r, DMesh3 inp, double dw)? lastVerify = null;
            (ExactMeshBoolean bo, byte[] k0, byte[] k1)? lastBool = null;
            MiteredOffsetHooks.SetProvenanceHook(op, (bo, k0, k1) => { lastBool = (bo, k0, k1); });
            MiteredOffsetHooks.SetVerifyHook(op, (r, inp, dw) => { lastVerify = (r, inp, dw); });
            bool ok = op.Compute();
            row["ms"] = sw.ElapsedMilliseconds;
            row["status"] = op.Status.ToString();
            if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) { Emit(row, "empty"); return 0; }
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success || op.Result == null) {
                row["error"] = Head(op.Error ?? "", 1400);
                if (lastVerify != null && (op.Error ?? "").Contains("below offset distance bound")) {
                    // 0.9 copies the verifier's bound (verify_result_distances_core minFactor)
                    var below = NotchDiagnostics(lastVerify.Value.inp, lastVerify.Value.r, lastVerify.Value.dw, 0.9);
                    if (below.Count > 0) row["below"] = below;
                    if (lastBool != null) row["below_kinds"] = KindDiagnostics(lastVerify.Value.inp, lastVerify.Value.r, lastVerify.Value.dw, lastBool.Value);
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

    // (diag #2640) per result vertex below 0.9 d: the primitive kinds (W work mesh, P prism, E wedge, C corner, S corner slab, F filler) and operand (0/1) of the
    // arrangement triangles around it, as counts; no coordinate. The vertex is matched to the boolean's result by its coordinates.
    static List<string> KindDiagnostics(DMesh3 input, DMesh3 verified, double d, (ExactMeshBoolean bo, byte[] k0, byte[] k1) b)
    {
        var lines = new List<string>();
        DMesh3 boolRes = b.bo.Result;
        var prov = b.bo.ResultProvenance;
        if (boolRes == null || prov == null) { lines.Add("no provenance"); return lines; }
        var byPos = new Dictionary<(double, double, double), int>();
        foreach (int v in boolRes.VertexIndices()) { Vector3d q = boolRes.GetVertex(v); byPos[(q.x, q.y, q.z)] = v; }
        var tree = new DMeshAABBTree3(input, autoBuild: true);
        const string letters = "WPECSF";
        foreach (int vid in verified.VertexIndices()) {
            Vector3d p = verified.GetVertex(vid);
            tree.FindNearestTriangle(p, out double dsq);
            if (Math.Sqrt(dsq) >= 0.9 * d) continue;
            if (lines.Count >= 12) break;
            if (!byPos.TryGetValue((p.x, p.y, p.z), out int bv)) { lines.Add("vertex not in the boolean result (moved after it)"); continue; }
            var counts = new SortedDictionary<string, int>();
            foreach (int t in boolRes.VtxTrianglesItr(bv)) {
                var pr = prov[t];
                if (!pr.IsValid) { counts["none"] = counts.GetValueOrDefault("none") + 1; continue; }
                byte[] kinds = pr.MeshIndex == 0 ? b.k0 : b.k1;
                string key = "m" + pr.MeshIndex + ":" + (kinds != null && pr.SourceTriangle < kinds.Length ? letters[kinds[pr.SourceTriangle]].ToString() : "?");
                counts[key] = counts.GetValueOrDefault(key) + 1;
            }
            lines.Add(string.Join(" ", counts.Select(kv => kv.Key + "x" + kv.Value)));
        }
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

    static void Emit(Dictionary<string, object> row, string verdict)
    {
        row["verdict"] = verdict;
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
