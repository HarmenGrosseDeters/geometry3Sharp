// MeshOffset (signed distance field + dual contouring) on real solids (Thingi10K). One process = one case (mesh, mode, distance as a fraction
// of the bounding box diagonal); the case prints exactly one JSON row. The row holds ids, sizes, verdicts, counts and times, never a coordinate
// or a mesh. The driver is thingi_sdf_offset.py (README.md), which reuses the planning, fetching and running of ../MeshMiteredOffsetThingi.
//
//   MeshOffsetThingi <mesh> <Outward|Inward> <fraction> [--no-ref] [--ref-budget S]
//
// verdict:
//   ok            Success, closed, finite, MeshRobustRepair.NotCleanReason empty (no degenerate triangle), SelfIntersectionFree and BandCertified
//   empty         Status Empty: an inset that consumed the solid (a correct answer)
//   defect        Success, but one of the guarantees is not met: "defects" lists them (not-closed, non-finite, not-clean, intersecting, band-uncertified)
//   refused-input InvalidInput, NotClosed or InsideOut: the documented refusals of the input (winding number outside {0, 1}, open, inside out)
//   refused       any other status (Failed, GridTooLarge, NotResolved, Cancelled, InvalidParameters)
//   error         an exception
//   load-failed   the file did not load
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
            MeshOffset op = RunOffset(mesh, outward ? d : -d, row, "");
            string v = (string)row["verdict_raw"];
            row.Remove("verdict_raw");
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
        bool ok = op.Compute();
        row[p + "ms"] = sw.ElapsedMilliseconds;
        var st = op.ResultStatus;
        row[p + "status"] = st.ToString();
        row[p + "cell"] = op.UsedCellSize;
        foreach (var kv in op.PhaseMilliseconds) row[p + "ms_" + kv.Key.Replace('.', '_').Replace(' ', '_')] = kv.Value;
        string verdict;
        if (st == MeshOffset.Status.Empty) verdict = "empty";
        else if (st == MeshOffset.Status.InvalidInput || st == MeshOffset.Status.NotClosed || st == MeshOffset.Status.InsideOut) verdict = "refused-input";
        else if (st != MeshOffset.Status.Success || op.Result == null) {
            verdict = "refused";
            row[p + "non_manifold_tris"] = op.NonManifoldTriangles;
            if (op.SuggestedCellSize > 0) row[p + "suggested_cell_over_used"] = op.SuggestedCellSize / op.UsedCellSize;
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
            string notClean = !closed || !finite ? "" : MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
            row[p + "degenerate_tris"] = CountDegenerate(res);
            var defects = new List<string>();
            if (!closed) defects.Add("not-closed");
            if (!finite) defects.Add("non-finite");
            if (!string.IsNullOrEmpty(notClean)) { defects.Add("not-clean"); row[p + "not_clean"] = Head(notClean); }
            if (!op.SelfIntersectionFree) defects.Add("intersecting");
            if (!op.BandCertified) defects.Add("band-uncertified");
            if (defects.Count > 0) { verdict = "defect"; row[p + "defects"] = string.Join(",", defects); }
            else verdict = "ok";
        }
        row[p + "verdict_raw"] = verdict;
        if (p != "") row[p + "verdict"] = verdict;
        return op;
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
