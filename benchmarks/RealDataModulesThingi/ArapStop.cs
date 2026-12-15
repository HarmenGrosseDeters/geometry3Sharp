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
    static void ArapStop(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["stop_probe"] = "round9";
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
            if (total.Elapsed.TotalSeconds > 560) { row[t + "skip"] = "time"; continue; }
            // reference: default depth, no stop, 3000 iterations; baselines: 50 and 200 iterations without the stop; variants: energy tolerance x cap, window 5
            var plan = new List<(string key, double tol, int cap)> { ("ref", 0, 3000), ("b50", 0, 50), ("b200", 0, 200) };
            foreach (double tol in new[] { 1e-4, 1e-6, 1e-8 }) foreach (int cap in new[] { 200, 500 }) plan.Add(("t" + tol.ToString("0e0", System.Globalization.CultureInfo.InvariantCulture) + "c" + cap, tol, cap));
            foreach (var (key, tol, cap) in plan) {
                if (total.Elapsed.TotalSeconds > 580) break;
                var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = cap; d.Options.EnergyTolerance = tol;
                var sw = Stopwatch.StartNew(); var r = d.Compute(h); long ms = sw.ElapsedMilliseconds;
                string k = t + key + "_"; row[k + "status"] = r.Status.ToString();
                if (r.Mesh == null) continue;
                row[k + "energy"] = r.Energy; row[k + "iters"] = r.Iterations; row[k + "ms"] = ms;
            }
        }
    }
}
