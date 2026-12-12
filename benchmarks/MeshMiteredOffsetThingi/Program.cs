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
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text.Json;
using System.Threading;
using g3;
using gs;
using geometry3Sharp.Tests;

static class Program
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;
    static object _lastSnap;
    static void OnSnap(object snap) => _lastSnap = snap;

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
            using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(600));
            var sw = Stopwatch.StartNew();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = miter,
                SafeRounding = true, SimplifyFlatRegions = true, Cancellation = cts.Token
            };
            var provField = typeof(MeshMiteredOffset).GetField("ArrangementProvenanceHook", BindingFlags.Instance | BindingFlags.NonPublic);
            if (provField != null) {
                var handlerMethod = typeof(Program).GetMethod(nameof(OnSnap), BindingFlags.Static | BindingFlags.NonPublic);
                _lastSnap = null;
                provField.SetValue(op, Delegate.CreateDelegate(provField.FieldType, handlerMethod));
            }
            // the result that the 0.9 d verification refuses is examined before it is thrown away (the vertices closer than 0.9 d to the input, one line each)
            // the hook only keeps references (no cost on passing runs); the lines are built after a refusal and are not part of "ms"
            (DMesh3 r, DMesh3 inp, double dw)? lastVerify = null;
            MiteredOffsetHooks.SetVerifyHook(op, (r, inp, dw) => { lastVerify = (r, inp, dw); });
            bool ok = op.Compute();
            long totalMs = sw.ElapsedMilliseconds;
            row["ms"] = totalMs;
            row["status"] = op.Status.ToString();

            ExactMeshBoolean boolOp = null;
            if (_lastSnap != null) {
                var boolField = _lastSnap.GetType().GetField("Boolean", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
                if (boolField != null) boolOp = boolField.GetValue(_lastSnap) as ExactMeshBoolean;
            }
            long candPairs = 0, interPairs = 0, arrOutTris = 0;
            long arrMs = 0, classMs = 0, roundMs = 0, cleanMs = 0;
            string domPhase = op.Status == MeshMiteredOffset.OffsetStatus.Empty ? "octree.empty" : "pre-boolean";
            if (boolOp != null) {
                var phases = boolOp.PhaseMilliseconds;
                if (boolOp.Counts.TryGetValue("candidate_pairs", out long cp)) candPairs = cp;
                if (boolOp.Counts.TryGetValue("intersecting_pairs", out long ip)) interPairs = ip;
                if (boolOp.Counts.TryGetValue("pieces", out long pcs)) arrOutTris = pcs;
                if (candPairs == 0) {
                    var arr = typeof(ExactMeshBoolean).GetProperty("Arrangement", BindingFlags.Instance | BindingFlags.NonPublic)?.GetValue(boolOp);
                    var cpField = arr?.GetType().GetField("CandidatePairs", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
                    if (cpField != null) candPairs = Convert.ToInt64(cpField.GetValue(arr));
                }
                long GetP(string k) => phases != null && phases.TryGetValue(k, out long v) ? v : 0;
                long setupPts = GetP("setup.points") + GetP("setup.triangles");
                long interMs = GetP("intersections.trees") + GetP("intersections.cull") + GetP("intersections.pairs")
                             + GetP("intersections.planes") + GetP("intersections.intersect");
                long mergeMs = GetP("merge.points") + GetP("merge.cull_open") + GetP("merge.endpoint_budget")
                             + GetP("merge.crossings") + GetP("merge.points2") + GetP("merge.predict");
                long arrTotal = GetP("total");
                long triMs = arrTotal > 0 ? Math.Max(0, arrTotal - setupPts - interMs - mergeMs) : 0;
                arrMs = setupPts + interMs + mergeMs + triMs;
                classMs = GetP("classification") + GetP("assembly");
                roundMs = GetP("rounding");
                cleanMs = GetP("simplify");
                long accounted = arrMs + classMs + roundMs + cleanMs;
                long rem = Math.Max(0, totalMs - accounted);
                if (op.Status == MeshMiteredOffset.OffsetStatus.Cancelled) {
                    if (phases == null || !phases.ContainsKey("intersections.intersect") || !phases.ContainsKey("merge.predict") || !phases.ContainsKey("total"))
                        arrMs += rem;
                    else if (!phases.ContainsKey("classification") || !phases.ContainsKey("assembly"))
                        classMs += rem;
                    else if (!phases.ContainsKey("rounding"))
                        roundMs += rem;
                    else
                        cleanMs += rem;
                } else if (rem > 0) {
                    cleanMs += rem;
                }
                var buckets = new (string name, long ms)[] {
                    ("arrangement pairs", arrMs), ("classification", classMs), ("rounding", roundMs), ("cleanup", cleanMs)
                };
                Array.Sort(buckets, (a, b) => b.ms.CompareTo(a.ms));
                domPhase = buckets[0].name;
            }
            row["candidate_pairs"] = candPairs;
            row["intersecting_pairs"] = interPairs;
            row["pieces"] = arrOutTris;
            row["dominant_phase"] = domPhase;
            row["arr_ms"] = arrMs;
            row["class_ms"] = classMs;
            row["round_ms"] = roundMs;
            row["clean_ms"] = cleanMs;

            if (op.Status == MeshMiteredOffset.OffsetStatus.Empty) { Emit(row, "empty"); return 0; }
            if (op.Status == MeshMiteredOffset.OffsetStatus.Cancelled) { Emit(row, "timeout"); return 0; }
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success || op.Result == null) {
                row["error"] = Head(op.Error ?? "", 600);
                if (lastVerify != null && (op.Error ?? "").Contains("below offset distance bound")) {
                    // 0.9 copies the verifier's bound (verify_result_distances_core minFactor)
                    var below = NotchDiagnostics(lastVerify.Value.inp, lastVerify.Value.r, lastVerify.Value.dw, 0.9);
                    if (below.Count > 0) row["below"] = below;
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
