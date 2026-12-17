// Real-data checks, second set: the remesher, the winding-number contouring, and the 2D modules (Clipper2 booleans and offsets, the constrained Delaunay
// triangulation with snap rounding) on slices of the Thingi10K models. Same conventions as Program.cs: one case per process, one JSON row, defect classes.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using g3;
using g3.Clipper2;
using gs;

static partial class Program
{
    // ---------------------------------------------------------------- remesh
    // The clean closed model is remeshed with the CLI recipe (projection onto the input, creases kept at 30 degrees, smoothing 0.5, 10 passes) at the target
    // edge length max(mean edge, diag / 120): once with the defaults and once with the safe preset. Oracles per configuration: the result is closed, manifold,
    // oriented and has no self-intersections (NotCleanReason), finite, the topology (components, genus) is unchanged, the Hausdorff distance to the input is at
    // most 1 % of the diagonal. The safe configuration runs twice (same bits). Time over the budget: refused (not a defect).
    static void Remesh(DMesh3 mesh, double diag, ulong seed)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        double target1 = Math.Max(MeanEdge(mesh), diag / 120);
        row["target_over_diag"] = target1 / diag;
        var topoIn = MeshTopologySummary.Compute(mesh);
        // two target edge lengths (the second twice the first), and a refinement target t3_ (diag / 150, only for coarse inputs); three modes: "noguard" (the library default,
        // MinTriangleQuality 0.2, PreventSelfIntersections false), "guard" (PreventSelfIntersections true: option B of #2664) and "guarded" (GuardedRemesh.Run: option C,
        // the guard only for a result with a crossing, always rerun in this driver; its _status says which). At t3_ without "guard" (too slow). On a quarter of the
        // models (by seed) "guarded" runs a second time: the same bits, and the time of the repeat (_ms2) gives a spread of the timings. A small remesh before the first
        // timed one takes the JIT out of the timing.
        // untimed warm-up on the model itself at the second target (cheap): the first remesh of a process pays for static tables, the thread pool and the JIT of the paths
        // this model takes (a box did not warm them: the first mode was 60 times slower than the same mode afterwards)
        for (int w = 0; w < 3; ++w) RemeshOnce(mesh, 2 * target1, w, out bool _t, out GuardedRemeshStatus _s, out long _g);
        bool repeat = seed % 4 == 0;
        row["repeat"] = repeat;
        var targets = new List<(string, double)> { ("", target1), ("t2_", 2 * target1) };
        double meanE = MeanEdge(mesh);
        if (diag / 150 < 0.5 * meanE) targets.Add(("t3_", diag / 150));       // a true refinement (the input's edges are more than twice the target), for the coarse CAD-like inputs
        row["t3_refinement"] = targets.Count == 3;
        int targetIx = 0;
        foreach (var (pre, target) in targets) {
            var modes = pre == "t3_" ? new[] { ("noguard", 0), ("guarded", 2) } : pre == "" ? new[] { ("noguard", 0), ("guard", 1), ("guarded", 2), ("budgeted", 3) } : new[] { ("noguard", 0), ("guard", 1), ("guarded", 2) };
            int rot = (int)((seed + (ulong)targetIx++) % (ulong)modes.Length);      // (the mode that runs first in a process is timed cold: every mode comes first in a third of the models)
            modes = modes.Skip(rot).Concat(modes.Take(rot)).ToArray();
            row[pre + "mode_order"] = string.Join(",", modes.Select(m => m.Item1));
            foreach (var (name0, mode) in modes) {
                string name = pre + name0;
                var sw = Stopwatch.StartNew();
                DMesh3 res = RemeshOnce(mesh, target, mode, out bool timedOut, out GuardedRemeshStatus gstatus, out long gwork);
                if (mode != 0) row[name + "_work"] = gwork;
                if (mode >= 2) row[name + "_status"] = gstatus.ToString();
                row[name + "_ms"] = sw.ElapsedMilliseconds;
                if (timedOut) { row[name + "_timeout"] = true; refused = "remesh over the budget"; continue; }
                row[name + "_tris"] = res.TriangleCount;
                bool finite = true;
                foreach (int v in res.VertexIndices()) { Vector3d p = res.GetVertex(v); if (double.IsNaN(p.x + p.y + p.z) || double.IsInfinity(p.x + p.y + p.z)) { finite = false; break; } }
                if (!finite) { Defect(name + "_nonfinite", 1); continue; }
                var swc = Stopwatch.StartNew();
                string nc = MeshRobustRepair.NotCleanReason(res, true);
                row[name + "_check_ms"] = swc.ElapsedMilliseconds;       // (option C: the final check, then a rerun with the guard if it fails)
                if (nc != "") { Defect(name + "_not_clean", 1); row[name + "_not_clean"] = Head(nc); }
                var topo = MeshTopologySummary.Compute(res);
                var ch = MeshTopologySummary.Compare(topoIn, topo);
                if (ch != MeshTopologySummary.Changes.None) { Defect(name + "_topology_changed", 1); row[name + "_topology"] = ch.ToString(); }
                var hd = new MeshHausdorffDistance(mesh, res) { Tolerance = 0.001 * diag, CancelF = Deadline(budgetS) };
                var swh = Stopwatch.StartNew();
                hd.Compute();
                if (!hd.Converged && swh.Elapsed.TotalSeconds > budgetS) { row[name + "_hausdorff_timeout"] = true; refused = "Hausdorff distance over the budget"; continue; }
                row[name + "_hausdorff_over_diag"] = hd.UpperBound / diag; row[name + "_hausdorff_over_target"] = hd.UpperBound / target;
                if (hd.UpperBound > 0.5 * target) Defect(name + "_far_from_input", hd.UpperBound / target);
                if ((repeat || pre == "" && mode == 3) && mode >= 2) {
                    sw.Restart();
                    DMesh3 res2 = RemeshOnce(mesh, target, mode, out bool to2, out GuardedRemeshStatus _, out long _w);
                    row[name + "_ms2"] = sw.ElapsedMilliseconds;
                    if (!to2 && !SamePositions(res, res2)) Defect(name0 + "_not_deterministic", 1);
                }
            }
        }
    }

    // ---------------------------------------------------------------- remesh_ext (#2229)
    // The pmp-library isotropic remesher (black box, benchmarks/RemeshReference/pmp_remesh.cpp, the executable named by PMP_REMESH) and our Remesher (default recipe
    // "noguard", and GuardedRemesh with the work budget "budgeted") on the same model at the same target edge length (the first target of the remesh module). Per result:
    // NotCleanReason, topology change, Hausdorff distance to the input, triangles, time. The pmp tool gets the input as OBJ in a temporary directory that is deleted after.
    // Canary (once per process, written on the first row of each shard): a procedural unit sphere remeshed to edge 0.15 by our two modes must be clean, have about 4 pi / (sqrt(3)/4 * 0.15^2) = 1290
    // triangles (accepted: 0.6x to 1.6x) and stay within a quarter edge of the sphere; canary_ok false means the harness, not the remesher, is suspect
    static double CreaseShare(DMesh3 m, double degrees)
    {
        double cosLim = Math.Cos(degrees * Math.PI / 180.0);
        int n = 0, tot = 0;
        foreach (int t in m.TriangleIndices()) {
            tot++;
            Vector3d nt = m.GetTriNormal(t);
            Index3i te = m.GetTriNeighbourTris(t);
            for (int k = 0; k < 3; ++k) {
                int o = te[k];
                if (o >= 0 && o != DMesh3.InvalidID && nt.Dot(m.GetTriNormal(o)) < cosLim) { n++; break; }
            }
        }
        return tot == 0 ? 0 : (double)n / tot;
    }
    // Where the low-quality triangles are (pre-registered question: are pmp's better minimum qualities explained by creases or by what the input already has?): per result the number of
    // triangles with radius-ratio quality below 0.1, how many of them have a crease vertex (an incident edge with a dihedral angle above 30 degrees), the crease-vertex share of all triangles,
    // and the number below 0.01
    static void QualityWhere(DMesh3 m, string pre)
    {
        double cosLim = Math.Cos(30.0 * Math.PI / 180.0);
        var crease = new bool[m.MaxVertexID];
        foreach (int e in m.EdgeIndices()) {
            Index2i et = m.GetEdgeT(e);
            if (et.b == DMesh3.InvalidID || et.a == DMesh3.InvalidID) continue;
            if (m.GetTriNormal(et.a).Dot(m.GetTriNormal(et.b)) < cosLim) { Index2i ev = m.GetEdgeV(e); crease[ev.a] = true; crease[ev.b] = true; }
        }
        int n = 0, low = 0, lowCrease = 0, low2 = 0, anyCrease = 0;
        foreach (int t in m.TriangleIndices()) {
            Index3i tr = m.GetTriangle(t);
            Vector3d a = m.GetVertex(tr.a), b = m.GetVertex(tr.b), c = m.GetVertex(tr.c);
            double l0 = a.Distance(b), l1 = b.Distance(c), l2 = c.Distance(a), area = m.GetTriArea(t);
            double d = l0 * l0 + l1 * l1 + l2 * l2;
            double q = d > 0 ? 4 * Math.Sqrt(3) * area / d : 0;
            bool cr = crease[tr.a] || crease[tr.b] || crease[tr.c];
            n++; if (cr) anyCrease++;
            if (q < 0.1) { low++; if (cr) lowCrease++; }
            if (q < 0.01) low2++;
        }
        row[pre + "tris"] = n; row[pre + "low01"] = low; row[pre + "low01_crease"] = lowCrease; row[pre + "low001"] = low2; row[pre + "crease_tris"] = anyCrease;
    }
    // DEGEN_PROBE=1 (TEMPORARY): births of degenerate triangles per stage and pass of the unguarded recipe, 15 passes, the first degenerate triangle's position
    static void DegenOnce(DMesh3 input, double diag, double target)
    {
        DMesh3 m = new DMesh3(input);
        var r = new DegenRemesher(m, diag);
        r.SmoothSpeedT = 0.5;
        r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
        MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
        r.SetTargetEdgeLength(target);
        for (int k = 1; k <= 15; ++k) { r.Pass = k; r.BasicRemeshPass(); }
        foreach (var kv in r.Births) row["degen_" + kv.Key] = kv.Value;
        int n = 0; int firstT = -1;
        foreach (int t in m.TriangleIndices()) if (m.GetTriArea(t) < r.Limit) { n++; if (firstT < 0) firstT = t; }
        row["degen_final"] = n;
        if (firstT >= 0) {
            Index3i tr = m.GetTriangle(firstT);
            Vector3d a = m.GetVertex(tr.a), b = m.GetVertex(tr.b), c = m.GetVertex(tr.c);
            row["degen_first_edges_over_target"] = new[] { a.Distance(b) / target, b.Distance(c) / target, c.Distance(a) / target };
            row["degen_first_boundary_or_crease_nbrs"] = m.GetTriNeighbourTris(firstT).array.Count(x => x < 0);
        }
    }
    static bool canaryDone;
    static void RemeshCanary()
    {
        if (canaryDone) return;
        canaryDone = true;
        var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 14 };
        gen.Generate();
        DMesh3 sphere = gen.MakeDMesh();
        bool ok = true;
        double expected = 4 * Math.PI / (Math.Sqrt(3) / 4 * 0.15 * 0.15);
        foreach (var (name, mode) in new[] { ("noguard", 0), ("budgeted", 3) }) {
            DMesh3 r = RemeshOnce(sphere, 0.15, mode, out bool to, out GuardedRemeshStatus st, out long gw);
            string nc = to ? "timeout" : MeshRobustRepair.NotCleanReason(r, true);
            double maxDev = 0;
            foreach (int v in r.VertexIndices()) maxDev = Math.Max(maxDev, Math.Abs(r.GetVertex(v).Length - 1.0));
            row["canary_" + name + "_tris"] = r.TriangleCount; row["canary_" + name + "_clean"] = nc == ""; row["canary_" + name + "_max_radial_dev"] = maxDev;
            ok &= nc == "" && r.TriangleCount > 0.6 * expected && r.TriangleCount < 1.6 * expected && maxDev < 0.0375;
        }
        row["canary_ok"] = ok;
        if (!ok) Defect("canary_failed", 1);
    }

    static void RemeshExt(DMesh3 mesh, double diag, ulong seed)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        string tool = Environment.GetEnvironmentVariable("PMP_REMESH");
        if (string.IsNullOrEmpty(tool) || !System.IO.File.Exists(tool)) { refused = "PMP_REMESH not set"; skipped = true; return; }
        RemeshCanary();
        double target = Math.Max(MeanEdge(mesh), diag / 120);
        row["target_over_diag"] = target / diag;
        QualityWhere(mesh, "input_qw_");
        if (mesh.TriangleCount <= 70000) DegenOnce(mesh, diag, MeanEdge(mesh) > 0 ? Math.Max(MeanEdge(mesh), diag / 120) : diag / 120);
        row["crease_share"] = CreaseShare(mesh, 30.0);     // (stratum key: share of triangles with an edge whose dihedral angle exceeds 30 degrees)
        var topoIn = MeshTopologySummary.Compute(mesh);
        foreach (int w in new[] { 0, 3 }) RemeshOnce(mesh, 2 * target, w, out bool _t, out GuardedRemeshStatus _s, out long _g);      // (warm-up, as in the remesh module)
        string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "pmpref_" + Guid.NewGuid().ToString("N"));
        System.IO.Directory.CreateDirectory(dir);
        try {
            string inFile = System.IO.Path.Combine(dir, "in.obj"), outFile = System.IO.Path.Combine(dir, "out.obj");
            StandardMeshWriter.WriteMesh(inFile, mesh, WriteOptions.Defaults);
            var results = new List<(string, DMesh3)>();
            // (the order rotates with the seed so that no tool is always the first of its process)
            // (all 6 permutations over the seed; each mode is timed 3 times and the minimum is reported as <mode>_min_ms, which removes most of the first-in-process cost)
            string[][] perms = { new[] { "pmp", "noguard", "budgeted" }, new[] { "pmp", "budgeted", "noguard" }, new[] { "noguard", "pmp", "budgeted" }, new[] { "noguard", "budgeted", "pmp" }, new[] { "budgeted", "pmp", "noguard" }, new[] { "budgeted", "noguard", "pmp" } };
            string[] order = perms[(int)(seed % 6)];
            row["order"] = string.Join(",", order);
            foreach (string name in order) {
                DMesh3 res = null;
                var sw = Stopwatch.StartNew();
                if (name == "pmp") {
                    var psi = new ProcessStartInfo(tool, $"\"{inFile}\" \"{outFile}\" {target.ToString("R", System.Globalization.CultureInfo.InvariantCulture)} 10 30") { RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false };
                    using (var proc = Process.Start(psi)) {
                        // (both streams are read asynchronously: a full pipe would block the tool, and a blocked tool is a false timeout)
                        var so = new System.Text.StringBuilder(); var se = new System.Text.StringBuilder();
                        proc.OutputDataReceived += (o, e) => { if (e.Data != null) lock (so) so.AppendLine(e.Data); };
                        proc.ErrorDataReceived += (o, e) => { if (e.Data != null) lock (se) se.AppendLine(e.Data); };
                        proc.BeginOutputReadLine(); proc.BeginErrorReadLine();
                        if (!proc.WaitForExit((int)(budgetS * 1000))) { try { proc.Kill(true); } catch { } row["pmp_timeout"] = true; Defect("pmp_timeout", 1); continue; }
                        proc.WaitForExit();     // (flushes the async readers)
                        row["pmp_ms"] = sw.ElapsedMilliseconds;     // (the whole process: read, remesh, write, start-up; the comparison uses pmp_tool_ms)
                        string outText; lock (so) outText = so.ToString();
                        foreach (string line in outText.Split('\n')) if (line.StartsWith("pmp_ms ")) row["pmp_tool_ms"] = long.Parse(line.Substring(7).Trim(), System.Globalization.CultureInfo.InvariantCulture);
                        if (proc.ExitCode != 0) { row["pmp_exit"] = proc.ExitCode; Defect("pmp_failed", 1); continue; }
                    }
                    res = Load(outFile);
                    if (res == null || res.TriangleCount == 0) { Defect("pmp_unreadable", 1); continue; }
                    res = Compact(res);
                } else {
                    res = RemeshOnce(mesh, target, name == "noguard" ? 0 : 3, out bool to, out GuardedRemeshStatus st, out long gw);
                    row[name + "_ms"] = sw.ElapsedMilliseconds;
                    if (name == "budgeted") row["budgeted_status"] = st.ToString();
                    if (to) { row[name + "_timeout"] = true; continue; }
                    long best = sw.ElapsedMilliseconds;
                    for (int rep = 0; rep < 2; ++rep) { var sw2 = Stopwatch.StartNew(); RemeshOnce(mesh, target, name == "noguard" ? 0 : 3, out bool _to2, out GuardedRemeshStatus _st2, out long _gw2); best = Math.Min(best, sw2.ElapsedMilliseconds); }
                    row[name + "_min_ms"] = best;
                }
                row[name + "_tris"] = res.TriangleCount;
                string nc = MeshRobustRepair.NotCleanReason(res, true);
                if (nc != "") row[name + "_not_clean"] = Head(nc);
                var ch = MeshTopologySummary.Compare(topoIn, MeshTopologySummary.Compute(res));
                if (ch != MeshTopologySummary.Changes.None) row[name + "_topology"] = ch.ToString();
                var hd = new MeshHausdorffDistance(mesh, res) { Tolerance = 0.001 * diag, CancelF = Deadline(budgetS) };
                hd.Compute();
                if (hd.Converged || hd.UpperBound > 0) row[name + "_hausdorff_over_target"] = hd.UpperBound / target;
                // (minimum and mean triangle quality: MeshRefinerBase.TriangleQuality is not public, use the radius ratio via the edge lengths)
                double qSum = 0, qMin = 1; int qn = 0;
                foreach (int t in res.TriangleIndices()) {
                    Index3i tr = res.GetTriangle(t);
                    Vector3d a = res.GetVertex(tr.a), b = res.GetVertex(tr.b), c = res.GetVertex(tr.c);
                    double l0 = a.Distance(b), l1 = b.Distance(c), l2 = c.Distance(a), area = res.GetTriArea(t);
                    double q = (l0 * l0 + l1 * l1 + l2 * l2) > 0 ? 4 * Math.Sqrt(3) * area / (l0 * l0 + l1 * l1 + l2 * l2) : 0;
                    qSum += q; qMin = Math.Min(qMin, q); qn++;
                }
                row[name + "_quality_mean"] = qn > 0 ? qSum / qn : 0; row[name + "_quality_min"] = qMin;
                row[name + "_edge_over_target_mean"] = MeanEdge(res) / target;
                QualityWhere(res, name + "_qw_");
            }
            // pass-count sweep of the guarded recipe (pre-registered: do 15/20/30 passes or a convergence stop reach pmp's sliver count with the guard clean, and at what time?), at the target and at 1.5x
            foreach (double scale in new[] { 1.0, 1.5 }) {
                double tg = target * scale; string sp = scale == 1.0 ? "" : "x15";
                foreach (int passes in new[] { 10, 15, 20, 30, -1 }) {
                    string vn = "sw" + sp + "_" + (passes < 0 ? "conv" : passes.ToString());
                    var sw3 = Stopwatch.StartNew();
                    DMesh3 v = GuardedSweep(mesh, tg, passes, out GuardedRemeshStatus vst, out int passesRun);
                    row[vn + "_ms"] = sw3.ElapsedMilliseconds; row[vn + "_tris"] = v.TriangleCount; row[vn + "_status"] = vst.ToString(); row[vn + "_passes"] = passesRun;
                    string vnc = MeshRobustRepair.NotCleanReason(v, true); if (vnc != "") row[vn + "_not_clean"] = Head(vnc);
                    QualityWhere(v, vn + "_qw_");
                }
            }
        } finally {
            try { System.IO.Directory.Delete(dir, true); } catch { }
        }
    }

    const long BudgetedRerunWork = GuardedRemesh.DefaultMaxRerunWork;

    // mode 3: GuardedRemesh.Run with the work budget BudgetedRerunWork (no size limit). Mode 0: PreventSelfIntersections off (the library default); 1: on (option B); 2: GuardedRemesh.Run (option C: the guard only for a result with a crossing)
    // GuardedRemesh (the work budget of the default) with passes passes, or with passes < 0 until the number of triangles below quality 0.05 has not fallen for two passes (at most 40)
    static DMesh3 GuardedSweep(DMesh3 input, double target, int passes, out GuardedRemeshStatus status, out int passesRun)
    {
        var sw = Stopwatch.StartNew();
        int run = 0;
        Func<DMesh3, Remesher> make = m => {
            var r = new Remesher(m);
            r.SmoothSpeedT = 0.5;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(target);
            return r;
        };
        Action<Remesher> doRun = r => {
            run = 0;
            int best = int.MaxValue, stale = 0;
            int max = passes < 0 ? 40 : passes;
            for (int k = 0; k < max; ++k) {
                r.BasicRemeshPass(); run++;
                if (sw.Elapsed.TotalSeconds > budgetS) break;
                if (passes < 0) {
                    int low = 0;
                    foreach (int t in r.Mesh.TriangleIndices()) {
                        Index3i tr = r.Mesh.GetTriangle(t);
                        Vector3d a = r.Mesh.GetVertex(tr.a), b = r.Mesh.GetVertex(tr.b), c = r.Mesh.GetVertex(tr.c);
                        double d = a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a);
                        if (d > 0 && 4 * Math.Sqrt(3) * r.Mesh.GetTriArea(t) / d < 0.05) low++; else if (d <= 0) low++;
                    }
                    if (low < best) { best = low; stale = 0; } else if (++stale >= 2) break;
                    if (low == 0) break;
                }
            }
        };
        DMesh3 mesh = new DMesh3(input);
        status = GuardedRemesh.Run(mesh, make, doRun, 0, BudgetedRerunWork, out long gw);
        passesRun = run;
        return mesh;
    }

    // Ablation variants of the unguarded recipe (same options as RemeshOnce mode 0, one thing changed): passes, MinTriangleQuality, smoothing speed
    static DMesh3 RemeshVariant(DMesh3 input, double target, int passes, double minQuality, double smooth)
    {
        DMesh3 mesh = new DMesh3(input);
        var r = new Remesher(mesh);
        r.SmoothSpeedT = smooth;
        r.MinTriangleQuality = minQuality;
        r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
        MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
        r.SetTargetEdgeLength(target);
        var sw = Stopwatch.StartNew();
        for (int k = 0; k < passes; ++k) { r.BasicRemeshPass(); if (sw.Elapsed.TotalSeconds > budgetS) break; }
        return mesh;
    }

    static DMesh3 RemeshOnce(DMesh3 input, double target, int mode, out bool timedOut, out GuardedRemeshStatus status, out long guardWork)
    {
        timedOut = false;
        guardWork = 0;
        status = GuardedRemeshStatus.Unguarded;
        var sw = Stopwatch.StartNew();
        bool to = false;
        Func<DMesh3, Remesher> make = m => {
            var r = new Remesher(m);
            r.SmoothSpeedT = 0.5;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(target);
            return r;
        };
        Action<Remesher> run = r => {
            for (int k = 0; k < 10; ++k) {
                r.BasicRemeshPass();
                if (sw.Elapsed.TotalSeconds > budgetS) { to = true; break; }
            }
        };
        DMesh3 mesh = new DMesh3(input);
        if (mode == 3) {
            status = GuardedRemesh.Run(mesh, make, run, 0, BudgetedRerunWork, out guardWork);       // (work budget at the 95th percentile of the reruns of run 49168264521)
        } else if (mode == 2) {
            status = GuardedRemesh.Run(mesh, make, run, 0, 0, out guardWork);       // (always rerun here: the size and work limits are simulated from the rows, guard_work and the sizes)
        } else {
            Remesher r = make(mesh);
            r.PreventSelfIntersections = mode == 1;
            run(r);
            guardWork = r.GuardWork;
        }
        timedOut = to;
        return mesh;
    }

    // ---------------------------------------------------------------- contour
    // MeshWindingNumberSolidify (winding number field, dual contouring) of the clean model at grid resolution 64: plain, and adaptive with the topology certificate.
    // Oracles: Compute succeeds (or reports a reason), the result is closed, manifold, oriented, without self-intersections; the volume IoU with the input
    // (sampled) is at least the option's MinVolumeIoU; a CERTIFIED result must have the input's topology (components, genus); a second run gives the same bits.
    // The topology changes of uncertified results are reported (rate), not a defect: a grid of 64 cells loses thin features.
    static void Contour(DMesh3 mesh, double diag, ulong seed)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        var topoIn = MeshTopologySummary.Compute(mesh);
        foreach (var (name, adaptive) in new[] { ("plain", false), ("adaptive", true) }) {
            Func<MeshWindingNumberSolidify> make = () => new MeshWindingNumberSolidify(mesh) {
                GridResolution = 64, Adaptive = adaptive, ComputeTopologyCertificate = adaptive, CancelF = Deadline(budgetS) };
            var sw = Stopwatch.StartNew();
            var s = make();
            bool ok = s.Compute();
            row[name + "_ms"] = sw.ElapsedMilliseconds;
            if (s.RetriedOnSelfIntersections) row[name + "_retried_si"] = true;      // (#2665) the half-cell rerun of the self-intersection check
            bool overBudget = sw.Elapsed.TotalSeconds > budgetS;
            if (!ok || s.Result == null) {
                row[name + "_reason"] = Head(s.ResultReason);
                if (overBudget) { row[name + "_timeout"] = true; refused = "contouring over the budget"; }
                else if (s.ResultReason == MeshWindingNumberSolidify.EmptyResult || s.ResultReason == MeshWindingNumberSolidify.NestingAmbiguous) refused = Head(s.ResultReason);
                else Defect(name + "_failed", 1);      // (an empty reason too: grid too large and the like)
                continue;
            }
            DMesh3 res = s.Result;
            row[name + "_tris"] = res.TriangleCount;
            string nc = MeshRobustRepair.NotCleanReason(res, true);
            if (nc != "") { Defect(name + "_not_clean", 1); row[name + "_not_clean"] = Head(nc); }
            double iou = MeshRepairMetrics.VolumeIoU(mesh, res, out double _m, out double _e, 20000, 1);
            row[name + "_iou"] = iou;
            if (iou < s.MinVolumeIoU) Defect(name + "_iou_below_min", s.MinVolumeIoU - iou);
            var ch = MeshTopologySummary.Compare(topoIn, MeshTopologySummary.Compute(res));
            row[name + "_topology_changed"] = ch != MeshTopologySummary.Changes.None;
            if (adaptive) {
                row["certified"] = s.TopologyCertified; row["certificate_status"] = s.TopologyCertificateStatus.ToString();
                if (s.TopologyCertified && ch != MeshTopologySummary.Changes.None) Defect("certified_but_topology_changed", 1);
            }
            var s2 = make();
            if (s2.Compute() && s2.Result != null && !SamePositions(res, s2.Result)) Defect(name + "_not_deterministic", 1);
            if (name == "plain") plainCell = s.UsedCellSize;
        }
        if (defects.Count > 0) ContourDiagnostics(mesh, diag, plainCell);
    }

    // (#2665) for a case with a defect: the wall thickness of the input against the cell of the 64 grid (min and 5th percentile of the vertex thickness over the cell),
    // and the same contouring at 128 cells and at 64 without the cleanup: status, not-clean reason, IoU and certificate status of each. Numbers only.
    static double plainCell;
    static void ContourDiagnostics(DMesh3 mesh, double diag, double cell)
    {
        try {
            var wt = new MeshWallThickness(mesh) { ComputeTriangles = false };
            if (wt.Compute() && wt.VertexThickness != null && cell > 0) {
                var t = wt.VertexThickness.Where(x => x > 0 && !double.IsInfinity(x) && !double.IsNaN(x)).OrderBy(x => x).ToArray();
                if (t.Length > 0) {
                    row["diag_cell"] = cell; row["diag_thick_min_over_cell"] = t[0] / cell;
                    row["diag_thick_p05_over_cell"] = t[(int)(0.05 * (t.Length - 1))] / cell; row["diag_thick_p50_over_cell"] = t[t.Length / 2] / cell;
                }
            }
        } catch (Exception e) { row["diag_thick_error"] = Head(e.GetType().Name); }
        foreach (var (tag, res, adaptive, cleanup) in new[] { ("r128_plain", 128, false, true), ("r128_adaptive", 128, true, true), ("r64_nocleanup_plain", 64, false, false), ("r64_nocleanup_adaptive", 64, true, false) }) {
            try {
                var s = new MeshWindingNumberSolidify(mesh) { GridResolution = res, Adaptive = adaptive, ComputeTopologyCertificate = adaptive, CleanupResult = cleanup, CancelF = Deadline(budgetS) };
                var sw = Stopwatch.StartNew();
                bool ok = s.Compute();
                row["diag_" + tag + "_ms"] = sw.ElapsedMilliseconds;
                if (!ok || s.Result == null) { row["diag_" + tag + "_reason"] = Head(s.ResultReason); continue; }
                row["diag_" + tag + "_tris"] = s.Result.TriangleCount;
                row["diag_" + tag + "_not_clean"] = Head(MeshRobustRepair.NotCleanReason(s.Result, true));
                row["diag_" + tag + "_iou"] = MeshRepairMetrics.VolumeIoU(mesh, s.Result, out double _m, out double _e, 20000, 1);
                if (adaptive) row["diag_" + tag + "_cert"] = s.TopologyCertificateStatus.ToString();
            } catch (Exception e) { row["diag_" + tag + "_error"] = Head(e.GetType().Name); }
        }
    }

    // ---------------------------------------------------------------- slice2d
    // Two parallel planar sections of the model (loops of MeshIsoCurves, one axis and two heights from the seed, near the middle of the box) are the 2D data.
    // Clipper2 (even-odd, so loop orientation does not matter), A and B the polygon sets of the two sections:
    //   |A u B| + |A n B| = |A| + |B|, |A xor B| = |A u B| - |A n B|, |A - B| = |A| - |A n B|, offset by +d does not shrink and by -d does not grow the area,
    //   a second run gives the same area bits, all calls Success. Area tolerance 1e-9 of the squared diagonal (the frame rounds to a grid).
    // ConstrainedDelaunayMesh2 of the segments of both sections together (they cross and touch: a real constraint set), without and with SnapTolerance = diag * 1e-6:
    //   Success, every triangle positive, every constraint piece is an edge, every edge that is not a constraint is locally Delaunay (floating point filter), a second run
    //   gives the same triangles.
    static void Slice2d(DMesh3 mesh, double diag, ulong seed)
    {
        var rng = new Rng(seed);
        int axis = rng.Below(3);
        var box = mesh.GetBounds();
        double lo = box.Min[axis], hi = box.Max[axis];
        double h1 = lo + (0.35 + 0.1 * rng.Uniform()) * (hi - lo), h2 = lo + (0.55 + 0.1 * rng.Uniform()) * (hi - lo);
        var A = Section(mesh, axis, h1, out int pathsA); var B = Section(mesh, axis, h2, out int pathsB);
        row["axis"] = axis; row["loops_a"] = A.Count; row["loops_b"] = B.Count; row["open_paths"] = pathsA + pathsB;
        if (A.Count == 0 || B.Count == 0) { refused = "a section is empty"; skipped = true; return; }
        row["points"] = A.Sum(p => p.VertexCount) + B.Sum(p => p.VertexCount);
        ClipperChecks(A, B, diag);
        Cdt(A, B, diag);
    }

    static List<Polygon2d> Section(DMesh3 mesh, int axis, double h, out int paths)
    {
        var iso = new MeshIsoCurves(mesh, p => p[axis] - h);
        iso.Compute();
        var res = new List<Polygon2d>(); paths = 0;
        if (iso.Graph == null) return res;
        var curves = DGraph3Util.ExtractCurves(iso.Graph);
        paths = curves.Paths.Count;
        int a = (axis + 1) % 3, b = (axis + 2) % 3;
        foreach (var loop in curves.Loops) {
            if (loop.VertexCount < 3) continue;
            var poly = new Polygon2d();
            foreach (var v in loop.Vertices) poly.AppendVertex(new Vector2d(v[a], v[b]));
            res.Add(poly);
        }
        return res;
    }

    static void ClipperChecks(List<Polygon2d> A, List<Polygon2d> B, double diag)
    {
        var opt = new Clipper2Options { FillRule = FillRule.EvenOdd };
        double tol = 1e-9 * diag * diag;
        var none = new List<Polygon2d>();
        Func<ClipType, List<Polygon2d>, List<Polygon2d>, Clipper2Result> op = (t, s, c) => Clipper2Polygons.BooleanPaths(t, s, c, opt);
        var sw = Stopwatch.StartNew();
        var rA = op(ClipType.Union, A, none); var rB = op(ClipType.Union, B, none);
        var rU = op(ClipType.Union, A, B); var rI = op(ClipType.Intersection, A, B);
        var rX = op(ClipType.Xor, A, B); var rD = op(ClipType.Difference, A, B);
        row["clipper_ms"] = sw.ElapsedMilliseconds;
        foreach (var (n, r) in new[] { ("a", rA), ("b", rB), ("union", rU), ("intersection", rI), ("xor", rX), ("difference", rD) })
            if (!r.Ok) { Defect("clipper_status_" + n, 1); row["clipper_" + n + "_status"] = r.Status.ToString(); return; }
        double aA = rA.Area, aB = rB.Area, aU = rU.Area, aI = rI.Area, aX = rX.Area, aD = rD.Area;
        row["clipper_area_a_over_diag2"] = aA / (diag * diag);
        double e1 = Math.Abs(aU + aI - aA - aB), e2 = Math.Abs(aX - (aU - aI)), e3 = Math.Abs(aD - (aA - aI));
        row["clipper_inclusion_exclusion_err"] = e1 / (diag * diag);
        if (e1 > tol) Defect("clipper_inclusion_exclusion", e1 / (diag * diag));
        if (e2 > tol) Defect("clipper_xor_identity", e2 / (diag * diag));
        if (e3 > tol) Defect("clipper_difference_identity", e3 / (diag * diag));
        if (aI > Math.Min(aA, aB) + tol) Defect("clipper_intersection_exceeds_input", (aI - Math.Min(aA, aB)) / (diag * diag));
        if (aU < Math.Max(aA, aB) - tol) Defect("clipper_union_below_input", (Math.Max(aA, aB) - aU) / (diag * diag));
        // offsets of the normalized set
        double d = 0.002 * diag;
        var gA = rA.Polygons;
        var oPos = Clipper2Polygons.Offset(gA, d, new Clipper2Options { FillRule = FillRule.EvenOdd });
        var oNeg = Clipper2Polygons.Offset(gA, -d, new Clipper2Options { FillRule = FillRule.EvenOdd });
        if (!oPos.Ok) Defect("clipper_offset_status", 1);
        else if (oPos.Area < aA - tol) Defect("clipper_offset_out_shrinks", (aA - oPos.Area) / (diag * diag));
        if (!oNeg.Ok) Defect("clipper_offset_status", 1);
        else if (oNeg.Area > aA + tol) Defect("clipper_offset_in_grows", (oNeg.Area - aA) / (diag * diag));
        var rU2 = op(ClipType.Union, A, B);
        if (BitConverter.DoubleToInt64Bits(rU2.Area) != BitConverter.DoubleToInt64Bits(aU)) Defect("clipper_not_deterministic", 1);
    }

    static void Cdt(List<Polygon2d> A, List<Polygon2d> B, double diag)
    {
        var input = new ConstrainedMesh2Input();
        foreach (var poly in A.Concat(B)) {
            int first = input.Points.Count, n = poly.VertexCount;
            for (int i = 0; i < n; ++i) input.Points.Add(poly[i]);
            for (int i = 0; i < n; ++i) input.Segments.Add(new Mesh2Segment(first + i, first + (i + 1) % n));
        }
        foreach (var (name, snap) in new[] { ("cdt", 0.0), ("cdt_snap", 1e-6 * diag) }) {
            var sw = Stopwatch.StartNew();
            var res = new ConstrainedDelaunayMesh2 { SnapTolerance = snap }.Compute(input);
            row[name + "_ms"] = sw.ElapsedMilliseconds;
            row[name + "_status"] = res.Status.ToString();
            if (res.Status == Triangulation2Status.Empty) { row[name + "_empty"] = true; refused = "cdt: empty mesh"; continue; }     // (a refusal, owner 2026-12-13)
            if (res.Status != Triangulation2Status.Success) {
                row[name + "_detail"] = Head(res.FailureDetail ?? res.FailureKind.ToString());
                Defect(name + "_status_" + res.Status + "_" + res.FailureKind, 1);
                continue;
            }
            var m = res.Mesh;
            row[name + "_tris"] = m.Triangles.Count;
            int bad, degenerate, missing, nonDelaunay;
            Check2d(m, out bad, out degenerate, out missing, out nonDelaunay);
            if (bad > 0) Defect(name + "_triangle_not_positive", bad / (double)m.Triangles.Count);
            if (degenerate > 0) Defect(name + "_triangle_degenerate", degenerate / (double)m.Triangles.Count);
            if (missing > 0) Defect(name + "_constraint_not_an_edge", missing / (double)Math.Max(1, m.Subsegments.Count));
            if (nonDelaunay > 0) Defect(name + "_not_delaunay", nonDelaunay / (double)m.Triangles.Count);
            var res2 = new ConstrainedDelaunayMesh2 { SnapTolerance = snap }.Compute(input);
            if (res2.Status != res.Status || (res2.Mesh != null && !SameTriangles(m, res2.Mesh))) Defect(name + "_not_deterministic", 1);
        }
    }

    static bool SameTriangles(ConstrainedMesh2 a, ConstrainedMesh2 b)
    {
        if (a.Triangles.Count != b.Triangles.Count || a.Vertices.Count != b.Vertices.Count) return false;
        for (int i = 0; i < a.Triangles.Count; ++i) if (a.Triangles[i] != b.Triangles[i]) return false;
        for (int i = 0; i < a.Vertices.Count; ++i) if (a.Vertices[i] != b.Vertices[i]) return false;
        return true;
    }

    // orientation (counter clockwise expected), degenerate, constraints present as edges, local Delaunay for the edges that are not constraints (the incircle
    // determinant is compared with a Shewchuk style error bound, so a rounding case is not counted)
    static void Check2d(ConstrainedMesh2 m, out int bad, out int degenerate, out int missing, out int nonDelaunay)
    {
        bad = degenerate = missing = nonDelaunay = 0;
        var V = m.Vertices; var T = m.Triangles;
        var edgeTri = new Dictionary<(int, int), int>();      // directed edge -> triangle
        int neg = 0, pos = 0;
        for (int t = 0; t < T.Count; ++t) {
            var tri = T[t];
            double o = Orient(V[tri.a], V[tri.b], V[tri.c], out double err);
            if (Math.Abs(o) <= err) o = ExactOrient(V[tri.a], V[tri.b], V[tri.c]);
            if (o == 0) ++degenerate; else if (o < 0) ++neg; else ++pos;
            edgeTri[(tri.a, tri.b)] = t; edgeTri[(tri.b, tri.c)] = t; edgeTri[(tri.c, tri.a)] = t;
        }
        bad = Math.Min(neg, pos);     // all one orientation is a convention; a mix is the defect
        var constrained = new HashSet<(int, int)>();
        foreach (var s in m.Subsegments) { constrained.Add((s.A, s.B)); constrained.Add((s.B, s.A)); if (!edgeTri.ContainsKey((s.A, s.B)) && !edgeTri.ContainsKey((s.B, s.A))) ++missing; }
        foreach (var kv in edgeTri) {
            var (a, b) = kv.Key;
            if (a > b || constrained.Contains((a, b))) continue;
            if (!edgeTri.TryGetValue((b, a), out int t2)) continue;
            var tri = T[kv.Value]; var tri2 = T[t2];
            int c = tri.a != a && tri.a != b ? tri.a : tri.b != a && tri.b != b ? tri.b : tri.c;
            int d = tri2.a != a && tri2.a != b ? tri2.a : tri2.b != a && tri2.b != b ? tri2.b : tri2.c;
            // incircle of (a, b, c) for d; sign depends on the orientation of (a, b, c)
            double ic = InCircle(V[a], V[b], V[c], V[d], out double ierr);
            double o = Orient(V[a], V[b], V[c], out double oerr);
            // (a near collinear triangle: the floating point orientation may have the wrong sign, so it needs the exact one too)
            double signed = (Math.Abs(ic) <= ierr || Math.Abs(o) <= oerr)
                ? ExactInCircle(V[a], V[b], V[c], V[d]) * (ExactOrient(V[a], V[b], V[c]) > 0 ? 1 : -1)
                : (o > 0 ? ic : -ic);
            if (signed > 0) ++nonDelaunay;
        }
    }

    // exact signs: every double is an integer times 2^-1074, so the determinants are exact over BigInteger
    static BigInteger Big(double x)
    {
        long bits = BitConverter.DoubleToInt64Bits(x);
        int exp = (int)((bits >> 52) & 0x7FF); long man = bits & 0xFFFFFFFFFFFFFL;
        if (exp == 0) exp = 1; else man |= 1L << 52;
        BigInteger v = new BigInteger(man) << (exp - 1);      // x = v * 2^-1074
        return bits < 0 ? -v : v;
    }
    static double ExactOrient(Vector2d a, Vector2d b, Vector2d c)
    {
        BigInteger ax = Big(a.x), ay = Big(a.y), bx = Big(b.x), by = Big(b.y), cx = Big(c.x), cy = Big(c.y);
        return (double)(((ax - cx) * (by - cy) - (ay - cy) * (bx - cx)).Sign);
    }
    static double ExactInCircle(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
    {
        BigInteger dx = Big(d.x), dy = Big(d.y);
        BigInteger adx = Big(a.x) - dx, ady = Big(a.y) - dy, bdx = Big(b.x) - dx, bdy = Big(b.y) - dy, cdx = Big(c.x) - dx, cdy = Big(c.y) - dy;
        BigInteger det = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy) + (bdx * bdx + bdy * bdy) * (cdx * ady - adx * cdy) + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
        return (double)det.Sign;
    }

    const double Eps = 1.1102230246251565e-16;
    static double Orient(Vector2d a, Vector2d b, Vector2d c, out double err)
    {
        double l = (a.x - c.x) * (b.y - c.y), r = (a.y - c.y) * (b.x - c.x);
        err = (3 + 16 * Eps) * Eps * (Math.Abs(l) + Math.Abs(r));
        return l - r;
    }
    static double InCircle(Vector2d a, Vector2d b, Vector2d c, Vector2d d, out double err)
    {
        double adx = a.x - d.x, ady = a.y - d.y, bdx = b.x - d.x, bdy = b.y - d.y, cdx = c.x - d.x, cdy = c.y - d.y;
        double bdxcdy = bdx * cdy, cdxbdy = cdx * bdy, alift = adx * adx + ady * ady;
        double cdxady = cdx * ady, adxcdy = adx * cdy, blift = bdx * bdx + bdy * bdy;
        double adxbdy = adx * bdy, bdxady = bdx * ady, clift = cdx * cdx + cdy * cdy;
        double det = alift * (bdxcdy - cdxbdy) + blift * (cdxady - adxcdy) + clift * (adxbdy - bdxady);
        double perm = (Math.Abs(bdxcdy) + Math.Abs(cdxbdy)) * alift + (Math.Abs(cdxady) + Math.Abs(adxcdy)) * blift + (Math.Abs(adxbdy) + Math.Abs(bdxady)) * clift;
        err = (10 + 96 * Eps) * Eps * perm;
        return det;
    }
}
