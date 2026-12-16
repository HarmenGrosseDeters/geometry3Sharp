using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Round 17 (#2655/#2708): quasi-Newton (QuasiNewtonHistory 5, 4 halvings) vs Anderson inside BacktrackToClean. Motions as ArapSi.
// Research track 4 (branch measurement): how often does ARAP on master produce a self-intersecting result from a clean input, with the handle
// motions of the module (bend of 0.1 of the diagonal on 6 handles per part) and of DeformDemo (end bands: bend 0.45 and 1.0, twist 1.0, stretch 0.45)?
// Introduced self-intersection = the input has none (exact) and the output of a solve (Success or MaxIterations) has at least one (exact,
// MeshRepairMetrics, pairs that share a vertex count if they intersect elsewhere). Also timed: the exact check of the output and one
// MeshSweepCollision (serial) of the linear path input -> output. A canary (two cubes, one translated through the other) must be detected by both.
static partial class Program
{
    static void ArapBt(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        int n = mesh.VertexCount;
        double meanEdge = 0; int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; }
        meanEdge /= Math.Max(1, ec);
        int sliver = 0; foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); var A = mesh.GetVertex(tr.a); var B = mesh.GetVertex(tr.b); var C = mesh.GetVertex(tr.c);
            double l = Math.Max((A - B).Length, Math.Max((B - C).Length, (C - A).Length)); if (l <= 0 || 2 * mesh.GetTriArea(t) / l < 0.1 * meanEdge) ++sliver; }
        row["mean_edge"] = meanEdge; row["sliver_share"] = sliver / (double)mesh.TriangleCount;
        row["si_canary"] = BtCanary(); row["lb_probe"] = "round18_trials";
        var sw0 = Stopwatch.StartNew(); bool inputClean = !MeshRepairMetrics.HasSelfIntersections(mesh); row["ms_input_check"] = sw0.ElapsedMilliseconds;
        row["input_clean"] = inputClean;
        if (!inputClean) { skipped = true; return; }
        var rng = new Rng(seed);
        var handleSets = PickHandles(mesh, rng, 6);
        var motions = new List<(string name, Dictionary<int, Vector3d> h)>();
        {   // the module's bend: half of the 6 handles of each part stay, the others move by a seeded vector of 0.1 of the diagonal
            var h = new Dictionary<int, Vector3d>(); Vector3d disp = rng.Unit() * (0.1 * diag);
            foreach (var set in handleSets) for (int i = 0; i < set.Count; ++i) { Vector3d p = mesh.GetVertex(set[i]); h[set[i]] = i < set.Count / 2 ? p : p + disp; }
            motions.Add(("mod_bend", h));
        }
        {   // DeformDemo: the -x end band stays, the +x end band moves
            var box = mesh.GetBounds(); double span = Math.Max(box.Width, 1e-12), band = 0.12 * span;
            Vector3d rightCenter = new Vector3d(box.Max.x, box.Center.y, box.Center.z);
            foreach (var (name, motion, amount) in new[] { ("demo_bend45", "bend", 0.45), ("demo_bend100", "bend", 1.0), ("demo_twist100", "twist", 1.0), ("demo_stretch45", "stretch", 0.45) }) {
                var h = new Dictionary<int, Vector3d>(); Vector2d rot = new Vector2d(Math.Cos(2 * Math.PI * amount * 0.25), Math.Sin(2 * Math.PI * amount * 0.25));   // (DeformDemo: Shapes.Circle(Amount * 0.25), a turn fraction; 90 degrees at Amount 1)
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    if (v.x <= box.Min.x + band) h[vid] = v;
                    else if (v.x >= box.Max.x - band) {
                        if (motion == "twist") { Vector3d d = v - rightCenter; h[vid] = rightCenter + new Vector3d(d.x, d.y * rot.x - d.z * rot.y, d.y * rot.y + d.z * rot.x); }
                        else if (motion == "stretch") h[vid] = v + new Vector3d(amount * 0.45 * span, 0, 0);
                        else h[vid] = v + new Vector3d(-0.12 * amount * amount * span, 0, amount * 0.45 * span);
                    }
                }
                motions.Add((name, h));
            }
        }
        foreach (var (name, h) in motions) {
            string t = name + "_";
            if (total.Elapsed.TotalSeconds > 700) { row[t + "skip"] = "time"; continue; }
            // the bisection of BacktrackToClean replayed through the public API (no backtrack option): per trial fraction, iterations, ms, energy, exact verdict
            foreach (int qn in new[] { 0, 5 }) {
                string arm = qn == 0 ? "a" : "q"; var tr = new List<double[]>();
                double lo = 0, hi = 1; bool fullClean = false;
                for (int step = -1; step < 6; ++step) {
                    double f = step < 0 ? 1.0 : 0.5 * (lo + hi);
                    var sc = new Dictionary<int, Vector3d>(h.Count);
                    foreach (var kv in h) { Vector3d r0 = mesh.GetVertex(kv.Key); sc[kv.Key] = r0 + f * (kv.Value - r0); }
                    var d = new ArapMeshDeformer(mesh); d.Options.QuasiNewtonHistory = qn;
                    var sw = Stopwatch.StartNew(); var r = d.Compute(sc); double ms = sw.Elapsed.TotalMilliseconds;
                    bool clean = r.Mesh != null && !MeshRepairMetrics.HasSelfIntersections(r.Mesh);
                    tr.Add(new[] { f, r.Iterations, ms, r.Energy, clean ? 1 : 0, r.Status == ArapMeshDeformer.Status.Success ? 1 : 0, qn > 0 ? r.QuasiNewtonLocalSteps : r.Iterations });
                    if (step < 0) { fullClean = clean; if (clean || r.Mesh == null) break; }
                    else if (clean) lo = f; else hi = f;
                }
                row[t + arm + "_trials"] = tr; row[t + arm + "_fullclean"] = fullClean; row[t + arm + "_lo"] = lo;
            }
        }
    }

    // canary: two cubes, the first pushed through the second; BacktrackToClean must return a clean mesh at a fraction in (0,1) for both solvers
    static string BtCanary()
    {
        string res = "ok";
        foreach (int qn in new[] { 0, 5 }) {
            var g = new GridBox3Generator { EdgeVertices = 4 }; g.Generate(); DMesh3 a = g.MakeDMesh();
            var g2 = new GridBox3Generator { EdgeVertices = 4 }; g2.Generate(); DMesh3 b = g2.MakeDMesh(); MeshTransforms.Translate(b, new Vector3d(2, 0, 0));
            int na = a.VertexCount; MeshEditor.Append(a, b);
            var h = new Dictionary<int, Vector3d>();
            for (int v = 0; v < na; ++v) h[v] = a.GetVertex(v) + new Vector3d(1.5, 0, 0);
            foreach (int v in a.VertexIndices().Where(v => v >= na).Take(8)) h[v] = a.GetVertex(v);
            var d = new ArapMeshDeformer(a); d.Options.BacktrackToClean = true; d.Options.QuasiNewtonHistory = qn;
            var r = d.Compute(h);
            if (r.Mesh == null || MeshRepairMetrics.HasSelfIntersections(r.Mesh) || !(r.HandleFraction > 0 && r.HandleFraction < 1)) res = $"FAILED qn={qn} frac={r.HandleFraction}";
        }
        if (res != "ok") Defect("bt_canary_failed", 1);
        return res;
    }
}
