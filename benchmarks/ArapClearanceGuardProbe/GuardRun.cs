using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// The measurement of the probe as a function, for the real-data benchmark (RealDataModulesThingi, branch only): one ARAP drag
// (handles move linearly), the baseline "MeshSweepCollision per frame" against the clearance guard, at a given density
// (the median over frames of the largest vertex displacement of the frame, in mean edge lengths).
static class GuardRun
{
    public static Dictionary<string, object> Measure(DMesh3 mesh, Func<double, Dictionary<int, Vector3d>> handles, double density, double deadlineSeconds, string tag, int hops = 0)
    {
        var o = new Dictionary<string, object>();
        var total = Stopwatch.StartNew();
        int n = mesh.MaxVertexID;
        if (n != mesh.VertexCount) { o[tag + "skip"] = "not compact"; return o; }
        var tri = new List<int>(); foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); tri.Add(tr.a); tri.Add(tr.b); tri.Add(tr.c); }
        var triA = tri.ToArray();
        double meanEdge = 0; int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; }
        meanEdge /= Math.Max(1, ec);
        var near = hops == 0 ? null : Clearance.NearSets(n, tri.ToArray(), hops);
        o[tag + "hops"] = hops;
        var h1 = handles(1);
        var solver = new ArapMeshDeformer(mesh) { Options = { MaxIterations = 200 } };
        var prep = solver.Prepare(h1.Keys);
        if (prep.Status != ArapMeshDeformer.Status.Success) { o[tag + "skip"] = "prepare " + prep.Status; return o; }
        if (MeshRepairMetrics.HasSelfIntersections(mesh)) { o[tag + "skip"] = "start intersects"; return o; }
        // the handle step in mean edges (the module's single jump)
        double hs = 0; foreach (var kv in h1) hs = Math.Max(hs, (kv.Value - mesh.GetVertex(kv.Key)).Length);
        o[tag + "handle_jump_edges"] = hs / meanEdge;
        // frames: start from the jump estimate and double until the median largest per-frame displacement is at most density edges
        int frames = (int)Math.Max(2, Math.Min(64, Math.Ceiling(hs / (density * meanEdge))));
        List<Vector3d[]> states;
        while (true) {
            states = new List<Vector3d[]> { Positions(mesh, n) }; Dictionary<int, Vector3d> prev = null;
            for (int k = 1; k <= frames; ++k) {
                if (total.Elapsed.TotalSeconds > deadlineSeconds) { o[tag + "skip"] = "deadline in ARAP"; return o; }
                var res = solver.Solve(prep, handles((double)k / frames), prev);
                if (res.Mesh == null) { o[tag + "skip"] = "arap " + res.Status; return o; }
                prev = new Dictionary<int, Vector3d>(); var st = new Vector3d[n];
                foreach (int v in res.Mesh.VertexIndices()) { st[v] = res.Mesh.GetVertex(v); prev[v] = st[v]; }
                states.Add(st);
            }
            var per = new List<double>();
            for (int k = 1; k <= frames; ++k) { double m = 0; for (int i = 0; i < n; ++i) m = Math.Max(m, (states[k][i] - states[k - 1][i]).Length); per.Add(m); }
            per.Sort(); double med = per[per.Count / 2];
            o[tag + "median_step_edges"] = med / meanEdge; o[tag + "frames"] = frames;
            if (med <= density * meanEdge || frames >= 2048) break;
            frames = Math.Min(2048, (int)Math.Ceiling(frames * Math.Max(2.0, med / (density * meanEdge) * 0.9)));
        }
        var cur = new DMesh3(mesh);
        MeshSweepStatus Sweep(Vector3d[] a, Vector3d[] b)
        {
            for (int i = 0; i < n; ++i) cur.SetVertex(i, a[i]);
            return new MeshSweepCollision(cur, b) { Parallel = false }.Compute();
        }
        // baseline
        double bestBase = double.MaxValue; int stopBase = frames;
        for (int rep = 0; rep < 2; ++rep) {
            var sw = Stopwatch.StartNew(); int stop = frames;
            for (int k = 1; k <= frames; ++k) if (Sweep(states[k - 1], states[k]) != MeshSweepStatus.NoCollision) { stop = k - 1; break; }
            bestBase = Math.Min(bestBase, sw.Elapsed.TotalSeconds); stopBase = stop;
            if (total.Elapsed.TotalSeconds > deadlineSeconds) { o[tag + "skip"] = "deadline in baseline"; return o; }
        }
        // bound statistics at the start
        {
            var b0 = Clearance.Compute(states[0], triA, near, 0.45, 1.0);
            var q = b0.B.Select(x => x / (0.45 * meanEdge)).OrderBy(x => x).ToArray();   // clearance in mean edges, capped at the radius 1
            o[tag + "clearance_min"] = q[0]; o[tag + "clearance_1pct"] = q[q.Length / 100]; o[tag + "clearance_median"] = q[q.Length / 2];
            int sliver = 0; foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); var A = mesh.GetVertex(tr.a); var B = mesh.GetVertex(tr.b); var C = mesh.GetVertex(tr.c);
                double l = Math.Max((A - B).Length, Math.Max((B - C).Length, (C - A).Length)); double alt = l > 0 ? 2 * mesh.GetTriArea(t) / l : 0; if (alt < 0.1 * meanEdge) ++sliver; }
            o[tag + "sliver_share"] = sliver / (double)mesh.TriangleCount;
        }
        // guard
        var gamma = 0.45; double bestGuard = double.MaxValue; int stopG = 0, cert = 0, fallback = 0, refresh = 0; var certified = new List<int>();
        for (int rep = 0; rep < 2; ++rep) {
            var sw = Stopwatch.StartNew(); Bounds bd = null; int stop = frames; cert = fallback = refresh = 0; certified.Clear();
            for (int k = 1; k <= frames; ++k) {
                var A = states[k - 1]; var X = states[k]; int ex; bool ok = bd != null && Clearance.Within(X, bd, out ex);
                if (!ok) {
                    if (bd == null || !ReferenceEquals(bd.Ref, A)) { bd = Clearance.Compute(A, triA, near, gamma, 1.0); ++refresh; }
                    ok = Clearance.Within(X, bd, out ex);
                }
                if (ok) { ++cert; certified.Add(k); continue; }
                ++fallback; if (Sweep(A, X) != MeshSweepStatus.NoCollision) { stop = k - 1; break; }
            }
            bestGuard = Math.Min(bestGuard, sw.Elapsed.TotalSeconds); stopG = stop;
            if (total.Elapsed.TotalSeconds > deadlineSeconds) { o[tag + "skip"] = "deadline in guard"; return o; }
        }
        // variant with a circuit breaker: after a refresh that did not certify its frame, the next 1, 2, 4 ... 16 frames skip the refresh and sweep directly
        double bestBo = double.MaxValue; int stopBo = 0, certBo = 0, refBo = 0;
        for (int rep = 0; rep < 2; ++rep) {
            var sw = Stopwatch.StartNew(); Bounds bd = null; int stop = frames, skip = 0, wait = 1; certBo = refBo = 0;
            for (int k = 1; k <= frames; ++k) {
                var A = states[k - 1]; var X = states[k]; int ex; bool ok = bd != null && Clearance.Within(X, bd, out ex);
                if (!ok && skip > 0) --skip;
                else if (!ok) {
                    if (bd == null || !ReferenceEquals(bd.Ref, A)) { bd = Clearance.Compute(A, triA, near, gamma, 1.0); ++refBo; }
                    ok = Clearance.Within(X, bd, out ex);
                    if (ok) wait = 1; else { skip = wait; wait = Math.Min(16, wait * 2); }
                }
                if (ok) { ++certBo; continue; }
                if (Sweep(A, X) != MeshSweepStatus.NoCollision) { stop = k - 1; break; }
            }
            bestBo = Math.Min(bestBo, sw.Elapsed.TotalSeconds); stopBo = stop;
            if (total.Elapsed.TotalSeconds > deadlineSeconds) { o[tag + "skip"] = "deadline in backoff"; return o; }
        }
        o[tag + "guard_backoff_ms"] = bestBo * 1000; o[tag + "saving_backoff"] = 1 - bestBo / bestBase; o[tag + "refreshes_backoff"] = refBo; o[tag + "certified_backoff"] = certBo; o[tag + "same_stop_backoff"] = stopBo == stopBase;
        int disagree = 0; foreach (int k in certified) if (k <= Math.Min(frames, stopBase + 1) && Sweep(states[k - 1], states[k]) != MeshSweepStatus.NoCollision) ++disagree;
        var fin = new DMesh3(mesh); for (int i = 0; i < n; ++i) fin.SetVertex(i, states[stopG][i]);
        bool clean = !MeshRepairMetrics.HasSelfIntersections(fin);
        o[tag + "baseline_ms"] = bestBase * 1000; o[tag + "guard_ms"] = bestGuard * 1000; o[tag + "saving"] = 1 - bestGuard / bestBase;
        o[tag + "certified_share"] = cert / (double)Math.Max(1, stopG); o[tag + "refreshes"] = refresh; o[tag + "fallback_sweeps"] = fallback;
        o[tag + "same_stop"] = stopBase == stopG; o[tag + "disagree"] = disagree; o[tag + "final_clean"] = clean; o[tag + "stop_frame"] = stopBase;
        return o;
    }
    static Vector3d[] Positions(DMesh3 m, int n) { var p = new Vector3d[n]; for (int i = 0; i < n; ++i) p[i] = m.GetVertex(i); return p; }
}
