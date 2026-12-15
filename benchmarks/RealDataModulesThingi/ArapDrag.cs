using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4, round 7 (real drag trajectories: several path families and speeds) (#2708, #2655): does more ARAP iteration change the self-intersection verdict and the energy? Per motion and per fraction (1/8 and 1) of the
// handle displacement: solve at MaxIterations 50 (default), 500 and 2000 from the default start; record status, iterations, residual, energy, ms and the exact verdict.
// Question 1 (#2655): how far from converged is a MaxIterations result (energy gap 50 vs 2000)? Question 2 (#2708): are the crossings at 1/8 of the motion converged-state crossings?
static partial class Program
{
    static void ArapDrag(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["drag_probe"] = "round7";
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
        var restV = new Dictionary<int, Vector3d>(); foreach (int v in mesh.VertexIndices()) restV[v] = mesh.GetVertex(v);
        foreach (var (name, h) in motions) {
            if (name != "mod_bend" && name != "demo_bend100") continue;
            string t = name + "_";
            var d = new ArapMeshDeformer(mesh); var prep = d.Prepare(h.Keys);
            if (prep.Status != ArapMeshDeformer.Status.Success) { row[t + "prep"] = prep.Status.ToString(); continue; }
            Vector3d dbar = Vector3d.Zero; int moved = 0; foreach (var kv in h) { Vector3d dv = kv.Value - mesh.GetVertex(kv.Key); if (dv.LengthSquared > 0) { dbar += dv; ++moved; } }
            if (moved == 0) continue; dbar /= moved; double dlen = dbar.Length; if (!(dlen > 0)) continue;
            Vector3d ax = Math.Abs(dbar.x) < 0.9 * dlen ? Vector3d.AxisX : Vector3d.AxisY; Vector3d nrm = dbar.Cross(ax).Normalized;
            var prng = new Rng(seed ^ 0x9E3779B97F4A7C15UL); double ph1 = prng.Uniform() * 2 * Math.PI, ph2 = prng.Uniform() * 2 * Math.PI;
            // path families: parameter s in [0,1]; extent(s) scales the full displacement, side(s) adds a sideways excursion (in units of 0.25 |mean displacement|)
            Func<string, double, (double ext, double side)> Fam = (fam, s) => {
                switch (fam) {
                    case "ramp": return (s, 0);
                    case "ease": return (s * s * (3 - 2 * s), 0);
                    case "outback": return (Math.Sin(Math.PI * s), 0);
                    default: return (s * (1 + 0.3 * Math.Sin(4 * Math.PI * s + ph1)), Math.Sin(3 * Math.PI * s + ph2));   // wiggle: a drifting, oscillating drag
                }
            };
            var plan = new List<(string fam, int steps, int cap)>();
            foreach (var fam in new[] { "ramp", "ease", "outback", "wiggle" }) foreach (int st in new[] { 12, 48 }) plan.Add((fam, st, 20));
            plan.Add(("ramp", 144, 20)); plan.Add(("ramp", 48, 50));
            foreach (var (fam, steps, cap) in plan) {
                if (total.Elapsed.TotalSeconds > 560) { row[t + "stop"] = "time"; break; }
                string k = t + fam + steps + "c" + cap + "_";
                Func<int, Dictionary<int, Vector3d>> Path = idx => { double s = (double)idx / steps; var (ext, side) = Fam(fam, s); var o = new Dictionary<int, Vector3d>(h.Count);
                    Vector3d arc = 0.25 * side * dlen * nrm;
                    foreach (var kv in h) { Vector3d r = restV[kv.Key]; Vector3d dv = kv.Value - r; o[kv.Key] = dv.LengthSquared > 0 ? r + ext * dv + arc : r; } return o; };
                var cur = new Dictionary<int, Vector3d>(); foreach (var kv in h) cur[kv.Key] = restV[kv.Key];
                var prevClean = restV; DMesh3 curMesh = mesh; int full = 0, partial = 0, blocked = 0, tunnels = 0, swept = 0; var frameMs = new List<long>(); var plainMs = new List<long>(); bool tcheck = steps == 48 && (fam == "wiggle" || fam == "ramp");
                var dt = new ArapMeshDeformer(mesh); dt.Options.MaxIterations = cap; var pt = dt.Prepare(h.Keys);
                for (int idx = 1; idx <= steps; ++idx) {
                    var sw = Stopwatch.StartNew(); var target = Path(idx);
                    Func<double, Dictionary<int, Vector3d>> Mix = b => { var o = new Dictionary<int, Vector3d>(h.Count); foreach (var kv in target) o[kv.Key] = cur[kv.Key] + b * (kv.Value - cur[kv.Key]); return o; };
                    var r = d.Solve(prep, target, prevClean); plainMs.Add(sw.ElapsedMilliseconds);
                    DMesh3 accepted = null; Dictionary<int, Vector3d> acceptedH = null;
                    if (r.Mesh != null && CleanMeshC(r.Mesh)) { accepted = r.Mesh; acceptedH = target; ++full; }
                    else {
                        double lo = 0, hi = 1;
                        for (int s = 0; s < 4; ++s) { double bm = 0.5 * (lo + hi); var hb = Mix(bm); var rb = dt.Solve(pt, hb, prevClean);
                            if (rb.Mesh != null && CleanMeshC(rb.Mesh)) { lo = bm; accepted = rb.Mesh; acceptedH = hb; } else hi = bm; }
                        if (accepted != null) ++partial; else ++blocked;
                    }
                    if (accepted != null) {
                        if (tcheck && total.Elapsed.TotalSeconds < 600) { var end = new Vector3d[mesh.MaxVertexID]; foreach (int v in accepted.VertexIndices()) end[v] = accepted.GetVertex(v); ++swept;
                            if (new MeshSweepCollision(curMesh, end) { Parallel = false }.Compute() != MeshSweepStatus.NoCollision) ++tunnels; }
                        curMesh = accepted; prevClean = VertsOfD(accepted); cur = acceptedH;
                    }
                    frameMs.Add(sw.ElapsedMilliseconds);
                }
                // gap at the end: distance of the last clean handle positions from the final target, relative to the full displacement
                var fin = Path(steps); double num = 0, den = 0; foreach (var kv in h) { Vector3d dv = kv.Value - restV[kv.Key]; if (dv.LengthSquared > 0) { num += (cur[kv.Key] - fin[kv.Key]).Length; den += dv.Length; } }
                frameMs.Sort(); plainMs.Sort();
                row[k + "full"] = full; row[k + "partial"] = partial; row[k + "blocked"] = blocked; row[k + "gap"] = num / Math.Max(1e-300, den); row[k + "final_clean"] = CleanMeshC(curMesh);
                row[k + "ms_med"] = frameMs[frameMs.Count / 2]; row[k + "ms_p90"] = frameMs[(int)(0.9 * (frameMs.Count - 1))]; row[k + "plain_med"] = plainMs[plainMs.Count / 2];
                row[k + "swept"] = swept; row[k + "tunnels"] = tunnels;
            }
        }
    }
    static Dictionary<int, Vector3d> VertsOfD(DMesh3 m) { var dd = new Dictionary<int, Vector3d>(m.VertexCount); foreach (int v in m.VertexIndices()) dd[v] = m.GetVertex(v); return dd; }
}
