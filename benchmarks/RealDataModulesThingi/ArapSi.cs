using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4 (branch measurement): how often does ARAP on master produce a self-intersecting result from a clean input, with the handle
// motions of the module (bend of 0.1 of the diagonal on 6 handles per part) and of DeformDemo (end bands: bend 0.45 and 1.0, twist 1.0, stretch 0.45)?
// Introduced self-intersection = the input has none (exact) and the output of a solve (Success or MaxIterations) has at least one (exact,
// MeshRepairMetrics, pairs that share a vertex count if they intersect elsewhere). Also timed: the exact check of the output and one
// MeshSweepCollision (serial) of the linear path input -> output. A canary (two cubes, one translated through the other) must be detected by both.
static partial class Program
{
    static void ArapSi(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        int n = mesh.VertexCount;
        double meanEdge = 0; int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; }
        meanEdge /= Math.Max(1, ec);
        int sliver = 0; foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); var A = mesh.GetVertex(tr.a); var B = mesh.GetVertex(tr.b); var C = mesh.GetVertex(tr.c);
            double l = Math.Max((A - B).Length, Math.Max((B - C).Length, (C - A).Length)); if (l <= 0 || 2 * mesh.GetTriArea(t) / l < 0.1 * meanEdge) ++sliver; }
        row["mean_edge"] = meanEdge; row["sliver_share"] = sliver / (double)mesh.TriangleCount;
        row["si_canary"] = Canary();
        {   // #2708 pilot follow-up: a sweep with zero motion on the input; NoCollision is expected for a clean mesh
            foreach (bool exact in new[] { false, true }) {
                var end0 = new Vector3d[mesh.MaxVertexID]; foreach (int v in mesh.VertexIndices()) end0[v] = mesh.GetVertex(v);
                var sw1 = new MeshSweepCollision(mesh, end0) { Parallel = false, CollectAll = false, ExactCertification = exact };
                var st1 = sw1.Compute(); string k = exact ? "static_exact_" : "static_";
                row[k + "status"] = st1.ToString(); row[k + "toi"] = sw1.EarliestTimeOfImpact.ToString("g6");
                row[k + "contacts"] = sw1.Contacts.Count;
                if (sw1.Contacts.Count > 0) { var c = sw1.Contacts[0]; row[k + "kind"] = c.Kind.ToString(); row[k + "pair_status"] = c.Result.Status.ToString(); row[k + "error_bound"] = c.Result.ErrorBound.ToString("g6"); if (exact) row[k + "exact_time"] = c.ExactTime.ToString(); }
            }
        } row["arap_probe"] = "path8";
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
        foreach (var (name, h) in motions.Where(m => m.name == "mod_bend" || m.name == "demo_bend100" || m.name == "demo_twist100")) {   // #2708 follow-up: the smallest trial of ComputePath's first step, t = 1/512
            var hs = new Dictionary<int, Vector3d>(); foreach (var kv in h) { var r0 = mesh.GetVertex(kv.Key); hs[kv.Key] = r0 + (1.0 / 512) * (kv.Value - r0); }
            var rr = new ArapMeshDeformer(mesh).Compute(hs); string k = name + "_tiny_"; if (rr.Mesh == null) { row[k + "status"] = rr.Status.ToString(); continue; }
            double mx = 0; var end1 = new Vector3d[mesh.MaxVertexID]; foreach (int v in mesh.VertexIndices()) { end1[v] = rr.Mesh.GetVertex(v); mx = Math.Max(mx, (end1[v] - mesh.GetVertex(v)).Length); }
            row[k + "status"] = rr.Status.ToString(); row[k + "move_edges"] = mx / meanEdge; row[k + "handle_move_edges"] = hs.Max(kv => (kv.Value - mesh.GetVertex(kv.Key)).Length) / meanEdge;
            row[k + "end_clean"] = !MeshRepairMetrics.HasSelfIntersections(rr.Mesh);
            foreach (bool exact in new[] { false, true }) {
                var sw2 = new MeshSweepCollision(mesh, end1) { Parallel = false, CollectAll = false, ExactCertification = exact };
                var st2 = sw2.Compute(); string kk = k + (exact ? "exact_" : "cons_");
                row[kk + "status"] = st2.ToString(); row[kk + "toi"] = sw2.EarliestTimeOfImpact.ToString("g6"); row[kk + "contacts"] = sw2.Contacts.Count;
                if (sw2.Contacts.Count > 0) { var c = sw2.Contacts[0]; row[kk + "kind"] = c.Kind.ToString(); row[kk + "pair_status"] = c.Result.Status.ToString(); row[kk + "near_time"] = c.Result.NearContactTime.ToString("g6"); if (exact) row[kk + "exact_time"] = c.ExactTime.ToString(); }
            }
        }
        foreach (var (name, h) in motions) {
            string t = name + "_";
            double step = 0; foreach (var kv in h) step = Math.Max(step, (kv.Value - mesh.GetVertex(kv.Key)).Length);
            row[t + "step_edges"] = step / meanEdge; row[t + "handles"] = h.Count;
            var sw = Stopwatch.StartNew();
            var d = new ArapMeshDeformer(mesh); var r = d.Compute(h);
            row[t + "status"] = r.Status.ToString(); row[t + "ms_arap"] = sw.ElapsedMilliseconds;
            if ((name == "mod_bend" || name == "demo_bend100" || name == "demo_twist100") && total.Elapsed.TotalSeconds < 500) {   // (#2708 re-measure: the stepped drag of the same motion, 8 steps, warm start, backtrack and the sweep between poses on: how far does it get?)
                var dd = new ArapMeshDeformer(mesh); dd.Options.BacktrackToClean = true; dd.Options.CheckSelfIntersections = true; dd.Options.VerifyContinuousPath = true;
                sw.Restart(); var pr = dd.ComputePath(h, 8); row[t + "path8_ms"] = sw.ElapsedMilliseconds;
                row[t + "path8_status"] = pr.Status.ToString(); row[t + "path8_fraction"] = pr.HandleFraction; row[t + "path8_contact"] = pr.FirstContactTime;
                row[t + "path8_mesh_clean"] = pr.Mesh != null && !MeshRepairMetrics.HasSelfIntersections(pr.Mesh);
            }
            if (r.Mesh == null) continue;
            sw.Restart(); bool si = MeshRepairMetrics.HasSelfIntersections(r.Mesh); row[t + "ms_check"] = sw.ElapsedMilliseconds; row[t + "si"] = si;
            if (si) {
                var pairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(r.Mesh, 20000); int local = 0;
                foreach (var p in pairs) { Index3i a = r.Mesh.GetTriangle(p.a), b = r.Mesh.GetTriangle(p.b); if (a.a == b.a || a.a == b.b || a.a == b.c || a.b == b.a || a.b == b.b || a.b == b.c || a.c == b.a || a.c == b.b || a.c == b.c) ++local; }
                row[t + "si_pairs"] = pairs.Count; row[t + "si_pairs_local_share"] = pairs.Count > 0 ? local / (double)pairs.Count : 0.0;
            }
            if (total.Elapsed.TotalSeconds > 650) { row[t + "sweep"] = "not run (time)"; continue; }
            var end = new Vector3d[mesh.MaxVertexID]; foreach (int v in mesh.VertexIndices()) end[v] = r.Mesh.GetVertex(v);
            sw.Restart(); var sweep = new MeshSweepCollision(mesh, end) { Parallel = false }; var st = sweep.Compute();
            row[t + "ms_sweep"] = sw.ElapsedMilliseconds; row[t + "sweep"] = st.ToString();
        }
    }

    // two cubes, the first translated through the second (must be detected), and a control that stays clear (must not be)
    static string Canary()
    {
        bool Run(double shift, out bool sweepHit)
        {
            var g = new GridBox3Generator { EdgeVertices = 4 }; g.Generate(); DMesh3 a = g.MakeDMesh();
            var g2 = new GridBox3Generator { EdgeVertices = 4 }; g2.Generate(); DMesh3 b = g2.MakeDMesh(); MeshTransforms.Translate(b, new Vector3d(2, 0, 0));
            int na = a.VertexCount; MeshEditor.Append(a, b);
            var h = new Dictionary<int, Vector3d>();
            for (int v = 0; v < na; ++v) h[v] = a.GetVertex(v) + new Vector3d(shift, 0, 0);
            foreach (int v in a.VertexIndices().Where(v => v >= na).Take(8)) h[v] = a.GetVertex(v);
            var r = new ArapMeshDeformer(a).Compute(h);
            sweepHit = false; if (r.Mesh == null) return false;
            var end = new Vector3d[a.MaxVertexID]; foreach (int v in a.VertexIndices()) end[v] = r.Mesh.GetVertex(v);
            sweepHit = new MeshSweepCollision(a, end) { Parallel = false }.Compute() != MeshSweepStatus.NoCollision;
            return MeshRepairMetrics.HasSelfIntersections(r.Mesh);
        }
        bool siHit = Run(1.5, out bool swHit), siCtl = Run(0.3, out bool swCtl);
        string res = (siHit && swHit && !siCtl && !swCtl) ? "ok" : $"FAILED hit si={siHit} sweep={swHit} control si={siCtl} sweep={swCtl}";
        if (res != "ok") Defect("si_canary_failed", 1);
        return res;
    }
}
