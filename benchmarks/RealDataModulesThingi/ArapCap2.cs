using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4, round 5 (iteration-capped backtracking trials) (#2708, #2655): does more ARAP iteration change the self-intersection verdict and the energy? Per motion and per fraction (1/8 and 1) of the
// handle displacement: solve at MaxIterations 50 (default), 500 and 2000 from the default start; record status, iterations, residual, energy, ms and the exact verdict.
// Question 1 (#2655): how far from converged is a MaxIterations result (energy gap 50 vs 2000)? Question 2 (#2708): are the crossings at 1/8 of the motion converged-state crossings?
static partial class Program
{
    static void ArapCap2(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["cap_probe"] = "round6b";
        bool inputClean = !MeshRepairMetrics.HasSelfIntersections(mesh); row["input_clean"] = inputClean;
        if (!inputClean) { skipped = true; return; }
        double meanEdge = 0; int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; }
        meanEdge /= Math.Max(1, ec);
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


        Func<DMesh3, Dictionary<int, Vector3d>> VertsOfM = m => { var dd = new Dictionary<int, Vector3d>(m.VertexCount); foreach (int v in m.VertexIndices()) dd[v] = m.GetVertex(v); return dd; };
        var restVerts = VertsOfM(mesh);
        foreach (var (name, h) in motions) {
            string t = name + "_";
            if (total.Elapsed.TotalSeconds > 620) { row[t + "skip"] = "time"; continue; }
            Func<double, Dictionary<int, Vector3d>> At = s => { var o = new Dictionary<int, Vector3d>(h.Count); foreach (var kv in h) { Vector3d r = mesh.GetVertex(kv.Key); o[kv.Key] = r + s * (kv.Value - r); } return o; };
            var d = new ArapMeshDeformer(mesh); var prep = d.Prepare(h.Keys);
            if (prep.Status != ArapMeshDeformer.Status.Success) { row[t + "prep"] = prep.Status.ToString(); continue; }
            var sw = Stopwatch.StartNew(); var full = d.Solve(prep, h); long tSolve = sw.ElapsedMilliseconds; row[t + "status"] = full.Status.ToString(); row[t + "ms_solve"] = tSolve;
            if (full.Mesh == null) continue;
            sw.Restart(); bool fullClean = CleanMeshC(full.Mesh); long tCheck = sw.ElapsedMilliseconds; row[t + "ms_check"] = tCheck; row[t + "full_clean"] = fullClean;
            if (fullClean) continue;
            // capped trials (20 iterations, cold, 6 steps): the pose at the returned fraction vs the converged pose at the same fraction, and a polish solve
            foreach (int cap in new[] { 20, 50, 10 }) {
                string c = t + "c" + cap + "_";
                var dc = new ArapMeshDeformer(mesh); dc.Options.MaxIterations = cap; var pc = dc.Prepare(h.Keys);
                double lo = 0, hi = 1; ArapMeshDeformer.ResultInfo bestR = null;
                for (int s = 0; s < 6; ++s) {
                    double tm = 0.5 * (lo + hi); var r = dc.Solve(pc, At(tm));
                    if (r.Mesh != null && CleanMeshC(r.Mesh)) { lo = tm; bestR = r; } else hi = tm;
                }
                row[c + "frac"] = lo;
                if (bestR != null) {
                    row[c + "energy"] = bestR.Energy; row[c + "status"] = bestR.Status.ToString();
                    var dv = new ArapMeshDeformer(mesh); dv.Options.MaxIterations = 2000;
                    sw.Restart(); var rv = dv.Compute(At(lo)); row[c + "conv_ms"] = sw.ElapsedMilliseconds;
                    row[c + "conv_energy"] = rv.Energy; row[c + "conv_status"] = rv.Status.ToString(); row[c + "conv_clean"] = CleanMeshC(rv.Mesh);
                    // max vertex displacement between the capped pose and the converged pose, in mean edges
                    double dev = 0; foreach (int v in mesh.VertexIndices()) dev = Math.Max(dev, (bestR.Mesh.GetVertex(v) - rv.Mesh.GetVertex(v)).Length);
                    row[c + "dev_edges"] = dev / meanEdge;
                    // polish: 50 more iterations from the capped pose; kept only if clean
                    var dpol = new ArapMeshDeformer(mesh); dpol.Options.MaxIterations = 50; var pp = dpol.Prepare(h.Keys);
                    var init = new Dictionary<int, Vector3d>(); foreach (int v in mesh.VertexIndices()) init[v] = bestR.Mesh.GetVertex(v);
                    sw.Restart(); var rp = dpol.Solve(pp, At(lo), init); row[c + "pol_ms"] = sw.ElapsedMilliseconds;
                    row[c + "pol_energy"] = rp.Energy; row[c + "pol_status"] = rp.Status.ToString(); row[c + "pol_clean"] = CleanMeshC(rp.Mesh);
                }
            }
        }
    }
}
