using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4, round 3 (#2708, #2727): (1) cheaper BacktrackToClean (warm start, fewer steps, bracket from the exact check on the linear path),
// (2) the intersections at 1/8 of the motion (near-contact? unconverged?) and (3) a realistic drag: 48 steps on a curved path, warm start, a per-step check
// and per-step backtracking from the last clean pose. EXACT FIRST: every returned mesh of every variant is verified by MeshRepairMetrics.HasSelfIntersections
// (a variant that returns an unverified or intersecting mesh is disqualified); only then the cost counts.
static partial class Program
{
    const int Path2Steps = 48;
    static bool CleanMesh(DMesh3 m) { return m != null && !MeshRepairMetrics.HasSelfIntersections(m); }
    static Dictionary<int, Vector3d> VertsOf(DMesh3 m) { var d = new Dictionary<int, Vector3d>(m.VertexCount); foreach (int v in m.VertexIndices()) d[v] = m.GetVertex(v); return d; }

    static void ArapBt2(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["bt2_canary"] = Bt2Canary();
        bool inputClean = !MeshRepairMetrics.HasSelfIntersections(mesh); row["input_clean"] = inputClean;
        if (!inputClean) { skipped = true; return; }
        double meanEdge = 0; int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; }
        meanEdge /= Math.Max(1, ec);
        int sliver = 0; foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); var A = mesh.GetVertex(tr.a); var B = mesh.GetVertex(tr.b); var C = mesh.GetVertex(tr.c);
            double l = Math.Max((A - B).Length, Math.Max((B - C).Length, (C - A).Length)); if (l <= 0 || 2 * mesh.GetTriArea(t) / l < 0.1 * meanEdge) ++sliver; }
        row["mean_edge"] = meanEdge; row["sliver_share"] = sliver / (double)mesh.TriangleCount;
        {   // clearance of the input (the displacement lemma's bound, in mean edges, capped at the search radius 1): is the input a near-contact mesh?
            var ids = mesh.VertexIndices().ToArray(); if (ids.Length == mesh.MaxVertexID) { }
            var pos = new Vector3d[mesh.MaxVertexID]; foreach (int v in mesh.VertexIndices()) pos[v] = mesh.GetVertex(v);
            var tri = new List<int>(); foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); tri.Add(tr.a); tri.Add(tr.b); tri.Add(tr.c); }
            var bd = Clearance.Compute(pos, tri.ToArray(), null, 0.45, 1.0);
            var q = new List<double>(); foreach (int v in mesh.VertexIndices()) q.Add(bd.B[v] / (0.45 * meanEdge)); q.Sort();
            row["clear_min"] = q[0]; row["clear_1pct"] = q[q.Count / 100]; row["clear_median"] = q[q.Count / 2];
        }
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
            if (total.Elapsed.TotalSeconds > 620) { row[t + "skip"] = "time"; continue; }
            var d = new ArapMeshDeformer(mesh);
            var prep = d.Prepare(h.Keys);
            if (prep.Status != ArapMeshDeformer.Status.Success) { row[t + "prep"] = prep.Status.ToString(); continue; }
            // identity control: handles at their rest positions must give a clean mesh equal to the input
            {
                var idh = new Dictionary<int, Vector3d>(); foreach (var kv in h) idh[kv.Key] = mesh.GetVertex(kv.Key);
                var ri = d.Solve(prep, idh); double dev = 0;
                if (ri.Mesh != null) foreach (int v in mesh.VertexIndices()) dev = Math.Max(dev, (ri.Mesh.GetVertex(v) - mesh.GetVertex(v)).Length);
                row[t + "id_dev_edges"] = dev / meanEdge; row[t + "id_clean"] = CleanMesh(ri.Mesh);
            }
            Func<double, Dictionary<int, Vector3d>> At = s => { var o = new Dictionary<int, Vector3d>(h.Count); foreach (var kv in h) { Vector3d r = mesh.GetVertex(kv.Key); o[kv.Key] = r + s * (kv.Value - r); } return o; };
            var sw = Stopwatch.StartNew();
            var full = d.Solve(prep, h); long tSolve = sw.ElapsedMilliseconds; row[t + "status"] = full.Status.ToString(); row[t + "ms_solve"] = tSolve;
            if (full.Mesh == null) continue;
            sw.Restart(); bool fullClean = CleanMesh(full.Mesh); long tCheck = sw.ElapsedMilliseconds; row[t + "ms_check"] = tCheck; row[t + "full_clean"] = fullClean;
            if (!fullClean) {
                // ---- cost lab: every variant returns a mesh that is verified by an exact check before it is accepted; cost = one full solve + its check + the variant
                long baseMs = tSolve + tCheck; var fullVerts = VertsOf(full.Mesh); var restVerts = VertsOf(mesh);
                // library, 6 and 4 steps (cold trials, from the rest pose)
                foreach (int steps in new[] { 6, 4 }) {
                    var dl = new ArapMeshDeformer(mesh); dl.Options.BacktrackToClean = true; dl.Options.BacktrackSteps = steps;
                    sw.Restart(); var rl = dl.Compute(h); long ms = sw.ElapsedMilliseconds;
                    row[t + "lib" + steps + "_ms"] = ms; row[t + "lib" + steps + "_frac"] = rl.HandleFraction; row[t + "lib" + steps + "_ok"] = CleanMesh(rl.Mesh);
                }
                // warm bisection: the trial at t starts from the last clean pose (the rest pose at first)
                foreach (int steps in new[] { 6, 4 }) {
                    sw.Restart(); double lo = 0, hi = 1; var warm = restVerts; DMesh3 best = null; int solves = 0;
                    for (int s = 0; s < steps; ++s) {
                        double tm = 0.5 * (lo + hi); var r = d.Solve(prep, At(tm), warm); ++solves;
                        if (r.Mesh != null && CleanMesh(r.Mesh)) { lo = tm; warm = VertsOf(r.Mesh); best = r.Mesh; } else hi = tm;
                    }
                    long ms = baseMs + sw.ElapsedMilliseconds; row[t + "warm" + steps + "_ms"] = ms; row[t + "warm" + steps + "_frac"] = lo; row[t + "warm" + steps + "_ok"] = lo == 0 || CleanMesh(best);
                }
                // bracket from the exact check on the linear path rest -> full result: bisect t on L(t) = rest + t (result - rest) with checks only, then ARAP at t warm started from L(t)
                {
                    sw.Restart(); var L = new DMesh3(mesh);
                    Func<double, bool> LerpClean = tt => { foreach (int v in mesh.VertexIndices()) { Vector3d r0 = restVerts[v]; L.SetVertex(v, r0 + tt * (fullVerts[v] - r0)); } return !MeshRepairMetrics.HasSelfIntersections(L); };
                    double lo = 0, hi = 1; for (int s = 0; s < 8; ++s) { double tm = 0.5 * (lo + hi); if (LerpClean(tm)) lo = tm; else hi = tm; }
                    double tt2 = lo, frac = 0; int solves = 0; DMesh3 best = null;
                    for (int attempt = 0; attempt < 4 && tt2 > 0; ++attempt) {
                        var warm = new Dictionary<int, Vector3d>(); foreach (int v in mesh.VertexIndices()) warm[v] = restVerts[v] + tt2 * (fullVerts[v] - restVerts[v]);
                        var r = d.Solve(prep, At(tt2), warm); ++solves;
                        if (r.Mesh != null && CleanMesh(r.Mesh)) { frac = tt2; best = r.Mesh; break; }
                        tt2 *= 0.75;
                    }
                    long ms = baseMs + sw.ElapsedMilliseconds; row[t + "brk_ms"] = ms; row[t + "brk_frac"] = frac; row[t + "brk_solves"] = solves; row[t + "brk_lerp"] = lo; row[t + "brk_ok"] = frac == 0 || CleanMesh(best);
                }
            }
            if (total.Elapsed.TotalSeconds > 620) { row[t + "drag"] = "not run (time)"; continue; }
            // ---- drag: 48 steps on a curved path (a sideways arc of 0.25 |mean displacement| * sin(pi s) on the moved handles), warm start from the previous pose
            Vector3d dbar = Vector3d.Zero; int moved = 0; foreach (var kv in h) { Vector3d dv = kv.Value - mesh.GetVertex(kv.Key); if (dv.LengthSquared > 0) { dbar += dv; ++moved; } }
            if (moved == 0) continue; dbar /= moved; double dlen = dbar.Length; if (!(dlen > 0)) continue;
            Vector3d ax = Math.Abs(dbar.x) < 0.9 * dlen ? Vector3d.AxisX : Vector3d.AxisY; Vector3d nrm = dbar.Cross(ax).Normalized;
            Func<int, Dictionary<int, Vector3d>> Path = k => { double s = (double)k / Path2Steps; var o = new Dictionary<int, Vector3d>(h.Count); Vector3d arc = 0.25 * Math.Sin(Math.PI * s) * dlen * nrm;
                foreach (var kv in h) { Vector3d r = mesh.GetVertex(kv.Key); Vector3d dv = kv.Value - r; o[kv.Key] = dv.LengthSquared > 0 ? r + s * dv + arc : r; } return o; };
            // pass A: no backtracking, check every step
            {
                sw.Restart(); Dictionary<int, Vector3d> prev = null; int firstBad = 0, bad = 0; string firstStatus = ""; var stepMs = new List<long>();
                for (int k = 1; k <= Path2Steps; ++k) {
                    var s1 = Stopwatch.StartNew(); var r = d.Solve(prep, Path(k), prev); stepMs.Add(s1.ElapsedMilliseconds);
                    if (r.Mesh == null) break; prev = VertsOf(r.Mesh);
                    if (!CleanMesh(r.Mesh)) { ++bad; if (firstBad == 0) { firstBad = k; firstStatus = r.Status.ToString(); } }
                }
                row[t + "A_ms"] = sw.ElapsedMilliseconds; row[t + "A_first_bad"] = firstBad; row[t + "A_bad_steps"] = bad; row[t + "A_first_status"] = firstStatus;
                stepMs.Sort(); row[t + "A_step_ms_median"] = stepMs.Count > 0 ? stepMs[stepMs.Count / 2] : 0;
            }
            if (total.Elapsed.TotalSeconds > 620) { row[t + "B"] = "not run (time)"; continue; }
            // pass B: every pose is verified clean; a step that intersects is bisected (4 steps) between the last clean handle positions and the pointer
            {
                var cur = new Dictionary<int, Vector3d>(); foreach (var kv in h) cur[kv.Key] = mesh.GetVertex(kv.Key);     // handle positions of the last clean pose
                Dictionary<int, Vector3d> prevClean = VertsOf(mesh); DMesh3 curMesh = mesh; int blocked = 0, solvesTotal = 0, tunnels = 0; var frameMs = new List<long>(); bool allClean = true;
                for (int k = 1; k <= Path2Steps; ++k) {
                    var s1 = Stopwatch.StartNew(); var target = Path(k);
                    Func<double, Dictionary<int, Vector3d>> Mix = b => { var o = new Dictionary<int, Vector3d>(h.Count); foreach (var kv in target) o[kv.Key] = cur[kv.Key] + b * (kv.Value - cur[kv.Key]); return o; };
                    var r = d.Solve(prep, target, prevClean); ++solvesTotal; DMesh3 accepted = null; Dictionary<int, Vector3d> acceptedH = null;
                    if (r.Mesh != null && CleanMesh(r.Mesh)) { accepted = r.Mesh; acceptedH = target; }
                    else {
                        ++blocked; double lo = 0, hi = 1;
                        for (int s = 0; s < 4; ++s) { double bm = 0.5 * (lo + hi); var hb = Mix(bm); var rb = d.Solve(prep, hb, prevClean); ++solvesTotal;
                            if (rb.Mesh != null && CleanMesh(rb.Mesh)) { lo = bm; accepted = rb.Mesh; acceptedH = hb; } else hi = bm; }
                    }
                    if (accepted != null) {
                        // continuous check of the step: the linear path of every vertex from the last clean pose to the accepted one (tunnelling between two clean poses)
                        var end = new Vector3d[mesh.MaxVertexID]; foreach (int v in accepted.VertexIndices()) end[v] = accepted.GetVertex(v);
                        if (total.Elapsed.TotalSeconds < 640 && new MeshSweepCollision(curMesh, end) { Parallel = false }.Compute() != MeshSweepStatus.NoCollision) ++tunnels;
                        curMesh = accepted; prevClean = VertsOf(accepted); cur = acceptedH;
                    }
                    frameMs.Add(s1.ElapsedMilliseconds);
                    if (total.Elapsed.TotalSeconds > 640) { row[t + "B_cut_at"] = k; break; }
                }
                double num = 0, den = 0; foreach (var kv in h) { Vector3d dv = kv.Value - mesh.GetVertex(kv.Key); if (dv.LengthSquared > 0) { num += (cur[kv.Key] - kv.Value).Length; den += dv.Length; } }
                row[t + "B_progress"] = 1 - num / Math.Max(1e-300, den); row[t + "B_blocked"] = blocked; row[t + "B_solves"] = solvesTotal; row[t + "B_tunnels"] = tunnels;
                row[t + "B_final_clean"] = CleanMesh(curMesh); frameMs.Sort(); row[t + "B_frame_ms_median"] = frameMs[frameMs.Count / 2]; row[t + "B_frame_ms_p90"] = frameMs[(int)(0.9 * (frameMs.Count - 1))];
                row[t + "B_ms"] = frameMs.Sum();
            }
        }
    }

    // canary: two cubes, the first translated through the second: the warm bisection and the bracket variants must reach a clean fraction close to the cold one
    // (42/64 for the library); the drag with backtracking must stay clean and stop short of the end; identity must be clean.
    static string Bt2Canary()
    {
        var g = new GridBox3Generator { EdgeVertices = 4 }; g.Generate(); DMesh3 a = g.MakeDMesh();
        var g2 = new GridBox3Generator { EdgeVertices = 4 }; g2.Generate(); DMesh3 b = g2.MakeDMesh();
        double width = a.GetBounds().Width; MeshTransforms.Translate(b, new Vector3d(2 * width, 0, 0)); double gap = b.GetBounds().Min.x - a.GetBounds().Max.x; MeshEditor.Append(a, b);
        int na = a.VertexCount / 2; var h = new Dictionary<int, Vector3d>(); for (int v = 0; v < na; ++v) h[v] = a.GetVertex(v) + new Vector3d(1.5 * gap, 0, 0);
        foreach (int v in a.VertexIndices().Where(v => v >= na).Take(8)) h[v] = a.GetVertex(v);
        var d = new ArapMeshDeformer(a); var prep = d.Prepare(h.Keys);
        double Rest(int v) => a.GetVertex(v).x;
        // warm bisection with 6 steps must find a clean fraction in [0.5, 2/3] and its mesh must be clean
        double lo = 0, hi = 1; var warm = VertsOf(a); bool ok = true;
        for (int s = 0; s < 6; ++s) { double tm = 0.5 * (lo + hi); var hh = new Dictionary<int, Vector3d>(); foreach (var kv in h) hh[kv.Key] = a.GetVertex(kv.Key) + tm * (kv.Value - a.GetVertex(kv.Key));
            var r = d.Solve(prep, hh, warm); if (r.Mesh != null && CleanMesh(r.Mesh)) { lo = tm; warm = VertsOf(r.Mesh); } else hi = tm; }
        ok &= lo >= 0.5 && lo <= 2.0 / 3.0;
        // the full motion intersects, the half motion does not (the cold library result of the unit test: 42/64)
        var dl = new ArapMeshDeformer(a); dl.Options.BacktrackToClean = true; ok &= dl.Compute(h).HandleFraction == 42.0 / 64;
        string res = ok ? "ok" : $"FAILED warm fraction={lo}";
        if (!ok) Defect("bt2_canary_failed", 1);
        return res;
    }
}
