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
    static void ArapStop2(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["stop_probe"] = "round10";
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
            // reference pose: 3000 iterations, no stop. Variants: pose deviation from the reference (max vertex distance in mean edges, and 99th percentile of vertices) and the exact intersection verdict of every pose.
            ArapMeshDeformer.ResultInfo Run(int cap, double tol) { var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = cap; d.Options.EnergyTolerance = tol; return d.Compute(h); }
            var rr = Run(3000, 0); row[t + "ref_status"] = rr.Status.ToString(); if (rr.Mesh == null) continue;
            row[t + "ref_energy"] = rr.Energy; row[t + "ref_iters"] = rr.Iterations;
            bool refClean = !MeshRepairMetrics.HasSelfIntersections(rr.Mesh); row[t + "ref_clean"] = refClean;
            foreach (var (key, cap, tol) in new[] { ("b50", 50, 0.0), ("b200", 200, 0.0), ("t1e-6c200", 200, 1e-6), ("t1e-4c200", 200, 1e-4) }) {
                if (total.Elapsed.TotalSeconds > 580) break;
                var sw = Stopwatch.StartNew(); var r = Run(cap, tol); long ms = sw.ElapsedMilliseconds; string k = t + key + "_";
                row[k + "status"] = r.Status.ToString(); if (r.Mesh == null) continue;
                var dev = new List<double>(); foreach (int v in mesh.VertexIndices()) dev.Add((r.Mesh.GetVertex(v) - rr.Mesh.GetVertex(v)).Length / meanEdge);
                dev.Sort(); row[k + "ms"] = ms; row[k + "iters"] = r.Iterations; row[k + "energy"] = r.Energy;
                row[k + "dev_max"] = dev[dev.Count - 1]; row[k + "dev_p99"] = dev[(int)(0.99 * (dev.Count - 1))]; row[k + "dev_med"] = dev[dev.Count / 2];
                row[k + "clean"] = !MeshRepairMetrics.HasSelfIntersections(r.Mesh);
            }
        }
    }
}
