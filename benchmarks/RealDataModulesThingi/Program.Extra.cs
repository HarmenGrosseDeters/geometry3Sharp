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
        // MEASUREMENT BRANCH ONLY: our remesher at its final settings, CGAL and MMG on the same machine, one judge
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        double target = Math.Max(MeanEdge(mesh), diag / 120);
        var comp = new MeshConnectedComponents(mesh); comp.FindConnectedT();
        int n = comp.Components.Count;
        var triPart = new int[mesh.MaxTriangleID]; var vol = new double[n];
        for (int i = 0; i < n; ++i) {
            foreach (int t in comp.Components[i].Indices) triPart[t] = i;
            vol[i] = MeshMeasurements.VolumeArea(mesh, comp.Components[i].Indices, mesh.GetVertex).x;
        }
        row["parts"] = n;
        JudgeCanary();
        string depthsIn = Depths(mesh, out double[] volIn); row["depths"] = depthsIn;
        var tree = new DMeshAABBTree3(mesh, true);
        // sample points in the middle of thin gaps (outside) and thin walls (inside): from a surface point along the normal to the next sheet within one target edge
        var points = new List<Vector3d>(); var isWall = new List<bool>();
        Samples(mesh, tree, diag, target, seed, points, isWall);
        row["walls"] = isWall.Count(w => w); row["gaps"] = isWall.Count(w => !w);
        string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "rmref_" + Guid.NewGuid().ToString("N"));
        System.IO.Directory.CreateDirectory(dir);
        try {
        string python = "";
        WarmUp();
        string inFile = System.IO.Path.Combine(dir, "in.off");
        WriteOff(mesh, inFile);
        // all arms one after another in this process's time, order by the seed; ours at the final settings (checked passes, separate sweeps, 7 passes)
        // base: KeepNarrowGaps off; k20: on, with the rule for flips (measured in run 51277201955); new: also with the rule for knife edges
        var arms = seed % 3 == 0 ? new[] { "base_", "k20_", "new_" } : seed % 3 == 1 ? new[] { "k20_", "new_", "base_" } : new[] { "new_", "base_", "k20_" };
        for (int arm = 0; arm < arms.Length; ++arm) {
            string pre = arms[arm];
            DMesh3 res;
            if (pre != "mmgf_") {
                Remesher used = null; long work = 0; var st = default(GuardedRemeshStatus); res = null;
                if (pre == "km_" && !row.ContainsKey("mmgf_tris")) continue;
                double tu = target, dev = 0.05 * target; int want = pre == "ku_" ? (int)row["kd_tris"] : pre == "km_" ? (int)row["mmgf_tris"] : 0;
                var sw = Stopwatch.StartNew();
                for (int round = 0; round < (want > 0 ? 6 : 1); ++round) {
                    if (round > 0) { double q = Math.Sqrt(res.TriangleCount / (double)want); if (Math.Abs(q - 1) < 0.01) break; if (pre == "ku_") tu *= q; else dev *= q * q; }
                    sw.Restart();
                    var field = pre == "kd_" || pre == "km_" ? RemeshSizing.FromCurvature(mesh, dev, 0.2 * target) : null;
                    Func<DMesh3, Remesher> make = c => { used = Recipe(mesh, tu)(c); used.KeepNarrowGaps = pre != "base_"; Remesher.MeasureOldKnife = pre == "k20_"; used.TargetEdgeLengthF = field; return used; };
                    res = new DMesh3(mesh);
                    st = GuardedRemesh.Run(res, make, r => { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); }, 0, GuardedRemesh.DefaultMaxRerunWork, out work);
                }
                row[pre + "ms"] = sw.ElapsedMilliseconds;
                { var plain = new DMesh3(mesh); var pr = Recipe(mesh, target)(plain); pr.KeepNarrowGaps = pre != "base_"; for (int k = 0; k < 7; ++k) pr.BasicRemeshPass(); row[pre + "plain_pairs"] = MeshRepairMetrics.SelfIntersections(plain); }
                // the plain Remesher without held edges (KeepNarrowGaps on knife edges)
                { var bare = new DMesh3(mesh); var br = new Remesher(bare) { SmoothSpeedT = 0.5, KeepNarrowGaps = pre != "base_" }; br.SetProjectionTarget(MeshProjectionTarget.Auto(mesh)); br.SetTargetEdgeLength(target);
                  var bw = Stopwatch.StartNew(); for (int k = 0; k < 7; ++k) br.BasicRemeshPass(); row[pre + "bare_ms"] = bw.ElapsedMilliseconds;
                  row[pre + "bare_pairs"] = MeshRepairMetrics.SelfIntersections(bare); row[pre + "bare_tris"] = bare.TriangleCount;
                  row[pre + "bare_vol"] = MeshMeasurements.VolumeArea(bare, bare.TriangleIndices(), bare.GetVertex).x / vol.Sum();
                  var bt = new DMeshAABBTree3(bare, true); bt.FastWindingNumber(Vector3d.Zero); int bww = 0, bgw = 0;
                  for (int i = 0; i < points.Count; ++i) if ((Math.Abs(bt.FastWindingNumber(points[i])) > 0.5) != isWall[i]) { if (isWall[i]) bww++; else bgw++; }
                  row[pre + "bare_walls_wrong"] = bww; row[pre + "bare_gaps_wrong"] = bgw; 
                  var gb = new DMesh3(mesh); Func<DMesh3, Remesher> mb = c => { var x = new Remesher(c) { SmoothSpeedT = 0.5, KeepNarrowGaps = pre != "base_" }; x.SetProjectionTarget(MeshProjectionTarget.Auto(mesh)); x.SetTargetEdgeLength(target); return x; };
                  bw.Restart(); row[pre + "bareg_status"] = GuardedRemesh.Run(gb, mb, r => { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); }, 0, GuardedRemesh.DefaultMaxRerunWork, out long _).ToString(); row[pre + "bareg_ms"] = bw.ElapsedMilliseconds;
                  row[pre + "bareg_not_clean"] = Head(MeshRobustRepair.NotCleanReason(gb, true)); row[pre + "bareg_tris"] = gb.TriangleCount; }
                row[pre + "status"] = st.ToString(); row[pre + "work"] = work; row[pre + "undone"] = used.InvertingPassesRejected;
            } else {
                string outFile = System.IO.Path.Combine(dir, pre + "out.off");
                long ms = RunTool(python, pre.TrimEnd('_', '7', 'f') + (pre == "mmgf_" ? "f" : ""), inFile, outFile, pre == "cgalf_" ? 0.9 * target : target, 7, 250, out string error);
                row[pre + "ms"] = ms; row[pre + "status"] = error;
                if (error != "ok") { row[pre + "not_clean"] = "no result: " + error; continue; }
                res = ReadOff(outFile, out int rejected);
                row[pre + "rejected"] = rejected;
                if (rejected > 0) { row[pre + "not_clean"] = "not manifold"; continue; }
            }
            row[pre + "tris"] = res.TriangleCount;
            row[pre + "not_clean"] = Head(MeshRobustRepair.NotCleanReason(res, true));
            var hd = new MeshHausdorffDistance(mesh, res) { Tolerance = 0.02 * target }; hd.Compute();
            row[pre + "dist"] = hd.UpperBound / target;
            int edgesOk = 0, folds = 0, slivers = 0;
            foreach (int e in res.EdgeIndices()) {
                Index2i ev = res.GetEdgeV(e), et = res.GetEdgeT(e);
                double len = res.GetVertex(ev.a).Distance(res.GetVertex(ev.b)) / target;
                if (len >= 0.6 && len <= 1.5) edgesOk++;
                if (et.b >= 0 && res.GetTriNormal(et.a).Dot(res.GetTriNormal(et.b)) < -0.985) folds++;
            }
            foreach (int t in res.TriangleIndices()) {
                Index3i q = res.GetTriangle(t); Vector3d A = res.GetVertex(q.a), B = res.GetVertex(q.b), C = res.GetVertex(q.c);
                if (2 * Math.Sqrt(3) * (B - A).Cross(C - A).Length / (A.DistanceSquared(B) + B.DistanceSquared(C) + C.DistanceSquared(A)) < 0.01) slivers++;
            }
            row[pre + "edges_ok"] = edgesOk / (double)Math.Max(1, res.EdgeCount); row[pre + "folds"] = folds; row[pre + "slivers"] = slivers;
            var outVol = new double[n];
            var oc = new MeshConnectedComponents(res); oc.FindConnectedT();
            foreach (var c in oc.Components) {
                var votes = new Dictionary<int, int>(); int step = Math.Max(1, c.Indices.Length / 30);
                for (int x = 0; x < c.Indices.Length; x += step) { int p = triPart[tree.FindNearestTriangle(res.GetTriCentroid(c.Indices[x]))]; votes[p] = votes.TryGetValue(p, out int q) ? q + 1 : 1; }
                outVol[votes.OrderByDescending(kv => kv.Value).First().Key] += MeshMeasurements.VolumeArea(res, c.Indices, res.GetVertex).x;
            }
            var ratio = Enumerable.Range(0, n).Select(i => outVol[i] / vol[i]).ToArray();
            row[pre + "bad_parts"] = ratio.Count(q => !(q >= 0.5)); row[pre + "worst_part"] = ratio.Min(); row[pre + "part_dev"] = ratio.Max(q => Math.Abs(q - 1));
            row[pre + "part_dev_sum"] = ratio.Sum(q => Math.Abs(q - 1));
            row[pre + "comps"] = oc.Components.Count;
            var rt = new DMeshAABBTree3(res, true); rt.FastWindingNumber(Vector3d.Zero);
            int ww = 0, gw = 0;
            for (int i = 0; i < points.Count; ++i) if ((Math.Abs(rt.FastWindingNumber(points[i])) > 0.5) != isWall[i]) { if (isWall[i]) ww++; else gw++; }
            row[pre + "walls_wrong"] = ww; row[pre + "gaps_wrong"] = gw;
            // a part that passed completely through another one leaves no crossing: compare how deep each part lies in others, and which input part it is by origin and by place
            string depths = Depths(res, out double[] volAt);
            row[pre + "depths"] = depths; row[pre + "depth_changed"] = depths != depthsIn;
            row[pre + "depth_vol_dev"] = volAt.Length == volIn.Length ? Enumerable.Range(0, volAt.Length).Max(i => Math.Abs(volAt[i] - volIn[i]) / Math.Max(1e-300, volIn.Sum())) : 1.0;
            var angles = res.TriangleIndices().Select(t => { Vector3d A = res.GetTriVertex(t, 0), B = res.GetTriVertex(t, 1), C = res.GetTriVertex(t, 2); return Math.Min(Vector3d.AngleD((B - A).Normalized, (C - A).Normalized), Math.Min(Vector3d.AngleD((A - B).Normalized, (C - B).Normalized), Vector3d.AngleD((A - C).Normalized, (B - C).Normalized))); }).OrderBy(g => g).ToArray();
            row[pre + "angle_med"] = angles[angles.Length / 2]; row[pre + "angle_p01"] = angles[angles.Length / 100];
        }
        } finally { System.IO.Directory.Delete(dir, true); }
    }

    static void Samples(DMesh3 mesh, DMeshAABBTree3 tree, double diag, double target, ulong seed, List<Vector3d> points, List<bool> isWall)
    {
        var rng = new Rng(seed);
        var tris = mesh.TriangleIndices().ToArray(); var cum = new double[tris.Length]; double area = 0;
        for (int i = 0; i < tris.Length; ++i) { area += mesh.GetTriArea(tris[i]); cum[i] = area; }
        for (int s = 0; s < 20000; ++s) {
            int k = Array.BinarySearch(cum, rng.Uniform() * area); if (k < 0) k = Math.Min(~k, tris.Length - 1);
            double u = Math.Sqrt(rng.Uniform()), v = rng.Uniform();
            Vector3d p = mesh.GetTriBaryPoint(tris[k], 1 - u, u * (1 - v), u * v), nn = mesh.GetTriNormal(tris[k]);
            bool wall = (s & 1) == 0;
            Vector3d d = wall ? -nn : nn;
            var ray = new Ray3d(p + 1e-6 * diag * d, d);
            int hit = tree.FindNearestHitTriangle(ray, target);
            if (hit == DMesh3.InvalidID) continue;
            double h = MeshQueries.TriangleIntersection(mesh, hit, ray).RayParameter;
            if (h < 1e-4 * target) continue;
            Vector3d m = ray.Origin + 0.5 * h * d;
            if ((Math.Abs(tree.FastWindingNumber(m)) > 0.5) != wall) continue;
            points.Add(m); isWall.Add(wall);
        }
    }

    static Func<DMesh3, Remesher> Recipe(DMesh3 input, double target) => m => {
        var r = new Remesher(m) { SmoothSpeedT = 0.5, SeparateSweeps = true };
        r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
        MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
        r.SetTargetEdgeLength(target);
        return r;
    };

    static DMesh3 TestBox() { var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3)), EdgeVertices = 5 }; g.Generate(); DMesh3 b = g.MakeDMesh(); new MergeCoincidentEdges(b).Apply(); return b; }

    // the tools run as compiled code from the start: our first call must not pay for the JIT
    static void WarmUp()
    {
        for (int k = 0; k < 4; ++k) {
            DMesh3 b = TestBox();
            GuardedRemesh.Run(b, Recipe(TestBox(), 0.2), r => { if (k > 1) r.PreventSelfIntersections = true; for (int q = 0; q < 7; ++q) r.BasicRemeshPass(); }, 0, GuardedRemesh.DefaultMaxRerunWork, out long _);
        }
    }

    // a box remeshed by each tool must come back clean, with its volume and with edges near the target: else the tool or the exchange of the files is broken
    static void ToolCanary(string python, string dir)
    {
        string inFile = System.IO.Path.Combine(dir, "canary.off"), outFile = System.IO.Path.Combine(dir, "canary_out.off");
        WriteOff(TestBox(), inFile);
        foreach (string tool in new[] { "cgal", "mmg" }) {
            RunTool(python, tool, inFile, outFile, 0.3, 10, 60, out string error);
            if (error != "ok") throw new Exception($"canary: {tool} {error}");
            DMesh3 m = ReadOff(outFile, out int rejected);
            double v = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x, mean = MeanEdge(m);
            if (rejected > 0 || MeshRobustRepair.NotCleanReason(m, true) != "" || Math.Abs(v - 48) > 0.01 || mean < 0.18 || mean > 0.45) throw new Exception($"canary: {tool} volume {v} mean edge {mean}");
        }
        row["canary_tools"] = "ok";
    }

    // REMESH_PYTHON, or a virtual environment made by the first case of the job with the pinned packages
    static string RemeshTools()
    {
        string python = Environment.GetEnvironmentVariable("REMESH_PYTHON");
        if (!string.IsNullOrEmpty(python)) return python;
        string env = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "remesh_tools_env"), done = System.IO.Path.Combine(env, "installed");
        python = System.IO.Path.Combine(env, "bin", "python");
        if (!System.IO.File.Exists(done)) {
            void sh(string exe, string args) { using var p = Process.Start(new ProcessStartInfo(exe, args) { RedirectStandardOutput = true }); p.StandardOutput.ReadToEnd(); p.WaitForExit(); if (p.ExitCode != 0) throw new Exception(exe + " " + args + " failed"); }
            sh("python3", $"-m venv \"{env}\"");
            sh(python, "-m pip install -q cgal==6.2.1.post202612162330 mmgpy==0.18.0 numpy");
            System.IO.File.WriteAllText(done, "ok");
        }
        return python;
    }

    static long RunTool(string python, string tool, string inFile, string outFile, double target, int iterations, int timeoutS, out string error)
    {
        string script = System.IO.Path.Combine(AppContext.BaseDirectory, "remesh_tool.py");
        System.IO.File.Delete(outFile);
        var psi = new ProcessStartInfo(python, $"\"{script}\" {tool} \"{inFile}\" \"{outFile}\" {target.ToString("R", System.Globalization.CultureInfo.InvariantCulture)} {iterations}") { RedirectStandardOutput = true, RedirectStandardError = true };
        var clock = Stopwatch.StartNew();
        using var p = Process.Start(psi);
        var so = new System.Text.StringBuilder();
        p.OutputDataReceived += (o, e) => { if (e.Data != null) lock (so) so.AppendLine(e.Data); };
        p.ErrorDataReceived += (o, e) => { };
        p.BeginOutputReadLine(); p.BeginErrorReadLine();
        if (!p.WaitForExit(timeoutS * 1000)) { p.Kill(true); error = "timeout"; return clock.ElapsedMilliseconds; }
        p.WaitForExit();
        string text; lock (so) text = so.ToString();
        string line = text.Split('\n').FirstOrDefault(l => l.StartsWith("ms "));
        error = p.ExitCode != 0 ? "exit " + p.ExitCode : line == null || !System.IO.File.Exists(outFile) ? "no output" : "ok";
        return error == "ok" ? long.Parse(line.Substring(3).Trim()) : clock.ElapsedMilliseconds;
    }

    static void WriteOff(DMesh3 mesh, string file)
    {
        var m = new DMesh3(mesh, true); var c = System.Globalization.CultureInfo.InvariantCulture;
        using var w = new System.IO.StreamWriter(file);
        w.Write($"OFF\n{m.VertexCount} {m.TriangleCount} 0\n");
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); w.Write(string.Format(c, "{0:R} {1:R} {2:R}\n", p.x, p.y, p.z)); }
        foreach (int t in m.TriangleIndices()) { Index3i q = m.GetTriangle(t); w.Write($"3 {q.a} {q.b} {q.c}\n"); }
    }

    static DMesh3 ReadOff(string file, out int rejected)
    {
        var c = System.Globalization.CultureInfo.InvariantCulture; string[] l = System.IO.File.ReadAllLines(file);
        var h = l[1].Split(' ').Select(int.Parse).ToArray(); var m = new DMesh3(); rejected = 0;
        for (int i = 0; i < h[0]; ++i) { var s = l[2 + i].Split(' '); m.AppendVertex(new Vector3d(double.Parse(s[0], c), double.Parse(s[1], c), double.Parse(s[2], c))); }
        for (int i = 0; i < h[1]; ++i) { var s = l[2 + h[0] + i].Split(' '); if (m.AppendTriangle(int.Parse(s[1]), int.Parse(s[2]), int.Parse(s[3])) < 0) rejected++; }
        // (unused vertices are not part of the surface)
        foreach (int v in m.VertexIndices().ToArray()) if (m.GetVtxEdgeCount(v) == 0) m.RemoveVertex(v);
        return m;
    }

    // how many closed parts lie at which depth (inside how many others; by the solid angle sums of the other parts, not by the library's ShellNesting), as "count count ...", and the volume there
    static string Depths(DMesh3 m, out double[] volAt)
    {
        var c = new MeshConnectedComponents(m); c.FindConnectedT();
        int n = c.Components.Count;
        var box = new AxisAlignedBox3d[n];
        for (int i = 0; i < n; ++i) { box[i] = AxisAlignedBox3d.Empty; foreach (int t in c.Components[i].Indices) box[i].Contain(m.GetTriBounds(t)); }
        var depth = new int[n];
        System.Threading.Tasks.Parallel.For(0, n, a => {
            // the middle of a triangle: parts can share a vertex
            Vector3d p = m.GetTriCentroid(c.Components[a].Indices[0]);
            for (int b = 0; b < n; ++b) {
                if (a == b || !box[b].Contains(p)) continue;
                double sum = 0;
                foreach (int t in c.Components[b].Indices) sum += m.GetTriSolidAngle(t, ref p);
                if (Math.Abs(sum) > 2 * Math.PI) depth[a]++;
            }
        });
        int deepest = n == 0 ? 0 : depth.Max() + 1;
        var count = new int[deepest]; volAt = new double[deepest];
        for (int i = 0; i < n; ++i) { count[depth[i]]++; volAt[depth[i]] += Math.Abs(MeshMeasurements.VolumeArea(m, c.Components[i].Indices, m.GetVertex).x); }
        return string.Join(" ", count);
    }

    // parts of the result that come from another input part (by the triangle group, which holds the part and which every split passes on) than the one they lie on now (nearest input triangles that face the same way): "from>to"
    static void SetGroups(DMesh3 m) { m.EnableTriangleGroups(); var c = new MeshConnectedComponents(m); c.FindConnectedT(); for (int i = 0; i < c.Components.Count; ++i) foreach (int t in c.Components[i].Indices) m.SetTriangleGroup(t, i); }

    static List<string> MovedParts(DMesh3 input, DMeshAABBTree3 tree, int[] triPart, DMesh3 res)
    {
        var moved = new List<string>();
        var c = new MeshConnectedComponents(res); c.FindConnectedT();
        foreach (var part in c.Components) {
            var ids = new Dictionary<int, int>(); var place = new Dictionary<int, int>();
            foreach (int t in part.Indices) ids[res.GetTriangleGroup(t)] = ids.TryGetValue(res.GetTriangleGroup(t), out int q) ? q + 1 : 1;
            int step = Math.Max(1, part.Indices.Length / 200);
            for (int x = 0; x < part.Indices.Length; x += step) {
                int near = tree.FindNearestTriangle(res.GetTriCentroid(part.Indices[x]));
                if (input.GetTriNormal(near).Dot(res.GetTriNormal(part.Indices[x])) > 0.3) place[triPart[near]] = place.TryGetValue(triPart[near], out int q) ? q + 1 : 1;
            }
            if (ids.Count == 0 || place.Count == 0) continue;
            int from = ids.OrderByDescending(kv => kv.Value).ThenBy(kv => kv.Key).First().Key, to = place.OrderByDescending(kv => kv.Value).ThenBy(kv => kv.Key).First().Key;
            if (from != to) moved.Add(from + ">" + to);
        }
        return moved;
    }

    // planted passages: a ball that left its hollow, one that moved inside it, two balls beside each other that swapped places. The process ends if the judge misses one
    static void JudgeCanary()
    {
        DMesh3 ball(double x, double r, bool hollow) {
            var g = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = 5 }; g.Generate(); DMesh3 b = g.MakeDMesh();
            if (hollow) b.ReverseOrientation();
            MeshTransforms.Translate(b, new Vector3d(x, 0, 0)); return b;
        }
        DMesh3 join(params DMesh3[] p) { var m = new DMesh3(); foreach (DMesh3 b in p) new MeshEditor(m).AppendMesh(b); return m; }
        DMesh3 input = join(ball(0, 3, false), ball(0, 2, true), ball(0, 0.5, false), ball(10, 0.5, false));
        var comp = new MeshConnectedComponents(input); comp.FindConnectedT();
        var triPart = new int[input.MaxTriangleID];
        for (int i = 0; i < comp.Components.Count; ++i) foreach (int t in comp.Components[i].Indices) triPart[t] = i;
        var tree = new DMeshAABBTree3(input, true);
        (string, int) judge(DMesh3 m) { SetGroups(m); return (Depths(m, out double[] _), MovedParts(input, tree, triPart, m).Count); }
        var same = judge(input); var inside = judge(join(ball(0, 3, false), ball(0, 2, true), ball(0.1, 0.5, false), ball(10, 0.5, false)));
        var left = judge(join(ball(0, 3, false), ball(0, 2, true), ball(5, 0.5, false), ball(10, 0.5, false)));
        var swapped = judge(join(ball(0, 3, false), ball(0, 2, true), ball(10, 0.5, false), ball(0, 0.5, false)));
        if (same != ("2 1 1", 0) || inside != same || left.Item1 != "3 1" || swapped != ("2 1 1", 2))
            throw new Exception($"the judge misses a planted passage: {same} {inside} {left} {swapped}");
    }

    // ---------------------------------------------------------------- reduce_ext (#2229)
    // meshoptimizer (MIT, black box benchmarks/RemeshReference/meshopt_simplify.cpp, the executable named by MESHOPT_SIMPLIFY) and our Reducer (plain, and with PreventSelfIntersections) on
    // the same model, for two ratios of the triangle count (0.5 and 0.1). meshoptimizer runs first and may stop above the target (its own error limit): our Reducer is then asked for the
    // triangle count meshoptimizer reached, so both results have the same size. Per result: NotCleanReason, the Hausdorff distance to the input (upper bound, over the diagonal), triangles, time.
    // The tool writes the kept triangles as indices into the input vertices; the judge takes the double precision positions from its own copy.
    static void ReduceExt(DMesh3 mesh, double diag, ulong seed)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        string tool = Environment.GetEnvironmentVariable("MESHOPT_SIMPLIFY");
        if (string.IsNullOrEmpty(tool) || !System.IO.File.Exists(tool)) { refused = "MESHOPT_SIMPLIFY not set"; skipped = true; return; }
        // the tool's indices refer to the vertex ids of the OBJ it reads: write and keep a compact copy
        DMesh3 input = Compact(mesh);
        string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "moref_" + Guid.NewGuid().ToString("N"));
        System.IO.Directory.CreateDirectory(dir);
        try {
            string inFile = System.IO.Path.Combine(dir, "in.obj");
            var sbObj = new System.Text.StringBuilder();
            foreach (int v in input.VertexIndices()) { Vector3d p = input.GetVertex(v); sbObj.Append("v ").Append(p.x.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(' ').Append(p.y.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(' ').Append(p.z.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append('\n'); }
            foreach (int t in input.TriangleIndices()) { Index3i tr = input.GetTriangle(t); sbObj.Append("f ").Append(tr.a + 1).Append(' ').Append(tr.b + 1).Append(' ').Append(tr.c + 1).Append('\n'); }
            System.IO.File.WriteAllText(inFile, sbObj.ToString());
            row["canary_reduce_input_tris"] = input.TriangleCount;
            // untimed warm-up of our Reducer on the model (the first reduction of a process pays for the JIT)
            { DMesh3 w = new DMesh3(input); new Reducer(w).ReduceToTriangleCount(Math.Max(4, input.TriangleCount / 2)); }
            foreach (double ratio in new[] { 0.5, 0.1 }) {
                string pre = ratio == 0.5 ? "r50_" : "r10_";
                int asked = Math.Max(4, (int)(input.TriangleCount * ratio));
                string faces = System.IO.Path.Combine(dir, pre + "faces.txt");
                var sw = Stopwatch.StartNew();
                var psi = new ProcessStartInfo(tool, $"\"{inFile}\" \"{faces}\" {asked} 0.5") { RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false };
                string outText;
                using (var proc = Process.Start(psi)) {
                    var so = new System.Text.StringBuilder();
                    proc.OutputDataReceived += (o, e) => { if (e.Data != null) lock (so) so.AppendLine(e.Data); };
                    proc.ErrorDataReceived += (o, e) => { };
                    proc.BeginOutputReadLine(); proc.BeginErrorReadLine();
                    if (!proc.WaitForExit((int)(budgetS * 1000))) { try { proc.Kill(true); } catch { } row[pre + "mo_timeout"] = true; Defect("meshopt_timeout", 1); continue; }
                    proc.WaitForExit();
                    lock (so) outText = so.ToString();
                    if (proc.ExitCode != 0) { row[pre + "mo_exit"] = proc.ExitCode; Defect("meshopt_failed", 1); continue; }
                }
                foreach (string line in outText.Split('\n')) {
                    if (line.StartsWith("mo_ms ")) row[pre + "mo_tool_ms"] = long.Parse(line.Substring(6).Trim(), System.Globalization.CultureInfo.InvariantCulture);
                    if (line.StartsWith("mo_error ")) row[pre + "mo_error"] = double.Parse(line.Substring(9).Trim(), System.Globalization.CultureInfo.InvariantCulture);
                    if (line.StartsWith("mo_scale ")) row[pre + "mo_scale"] = double.Parse(line.Substring(9).Trim(), System.Globalization.CultureInfo.InvariantCulture);
                }
                var moMesh = new DMesh3(false, false, false, false);
                var map = new Dictionary<int, int>();
                foreach (string line in System.IO.File.ReadAllLines(faces)) {
                    var parts = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
                    if (parts.Length != 3) continue;
                    int[] ids = new int[3];
                    for (int k = 0; k < 3; ++k) {
                        int old = int.Parse(parts[k]);
                        if (!map.TryGetValue(old, out int nv)) { nv = moMesh.AppendVertex(input.GetVertex(old)); map[old] = nv; }
                        ids[k] = nv;
                    }
                    moMesh.AppendTriangle(ids[0], ids[1], ids[2]);
                }
                row[pre + "asked"] = asked;
                int reached = moMesh.TriangleCount;
                row[pre + "mo_ms_whole"] = sw.ElapsedMilliseconds;
                ReduceJudge(input, moMesh, diag, pre + "mo_");
                // our Reducer at the size meshoptimizer reached (same size, same input)
                foreach (var (name, safe) in new[] { ("red", false), ("redsafe", true) }) {
                    DMesh3 m = new DMesh3(input);
                    var swr = Stopwatch.StartNew();
                    var red = new Reducer(m) { PreventSelfIntersections = safe };
                    red.ReduceToTriangleCount(Math.Max(4, reached));
                    row[pre + name + "_ms"] = swr.ElapsedMilliseconds;
                    ReduceJudge(input, m, diag, pre + name + "_");
                }
            }
        } finally {
            try { System.IO.Directory.Delete(dir, true); } catch { }
        }
    }

    static void ReduceJudge(DMesh3 input, DMesh3 res, double diag, string pre)
    {
        res = Compact(res);
        row[pre + "tris"] = res.TriangleCount;
        string nc = MeshRobustRepair.NotCleanReason(res, true);
        if (nc != "") row[pre + "not_clean"] = Head(nc);
        var ch = MeshTopologySummary.Compare(MeshTopologySummary.Compute(input), MeshTopologySummary.Compute(res));
        if (ch != MeshTopologySummary.Changes.None) row[pre + "topology"] = ch.ToString();
        var hd = new MeshHausdorffDistance(input, res) { Tolerance = 0.0005 * diag, CancelF = Deadline(budgetS) };
        hd.Compute();
        if (hd.Converged || hd.UpperBound > 0) row[pre + "hausdorff_over_diag"] = hd.UpperBound / diag;
    }

    // ---------------------------------------------------------------- remesh_ext (#2229)
    // The pmp-library isotropic remesher (black box, benchmarks/RemeshReference/pmp_remesh.cpp, the executable named by PMP_REMESH) and our Remesher (default recipe
    // "noguard", and GuardedRemesh with the work budget "budgeted") on the same model at the same target edge length (the first target of the remesh module). Per result:
    // NotCleanReason, topology change, Hausdorff distance to the input, triangles, time. The pmp tool gets the input as OBJ in a temporary directory that is deleted after.
    static void RemeshExt(DMesh3 mesh, double diag, ulong seed)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        string tool = Environment.GetEnvironmentVariable("PMP_REMESH");
        if (string.IsNullOrEmpty(tool) || !System.IO.File.Exists(tool)) { refused = "PMP_REMESH not set"; skipped = true; return; }
        double target = Math.Max(MeanEdge(mesh), diag / 120);
        row["target_over_diag"] = target / diag;
        var topoIn = MeshTopologySummary.Compute(mesh);
        foreach (int w in new[] { 0, 3 }) RemeshOnce(mesh, 2 * target, w, out bool _t, out GuardedRemeshStatus _s, out long _g);      // (warm-up, as in the remesh module)
        string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "pmpref_" + Guid.NewGuid().ToString("N"));
        System.IO.Directory.CreateDirectory(dir);
        try {
            string inFile = System.IO.Path.Combine(dir, "in.obj"), outFile = System.IO.Path.Combine(dir, "out.obj");
            StandardMeshWriter.WriteMesh(inFile, mesh, WriteOptions.Defaults);
            var results = new List<(string, DMesh3)>();
            // (the order rotates with the seed so that no tool is always the first of its process)
            string[] order = (seed % 2 == 0) ? new[] { "pmp", "noguard", "budgeted" } : new[] { "noguard", "budgeted", "pmp" };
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
            }
        } finally {
            try { System.IO.Directory.Delete(dir, true); } catch { }
        }
    }

    const long BudgetedRerunWork = GuardedRemesh.DefaultMaxRerunWork;

    // mode 3: GuardedRemesh.Run with the work budget BudgetedRerunWork (no size limit). Mode 0: PreventSelfIntersections off (the library default); 1: on (option B); 2: GuardedRemesh.Run (option C: the guard only for a result with a crossing)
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
        ConvexPartitionChecks(A, B, diag);
        NavChecks(A, B, diag);
        VisibilityChecks(A, B, diag);
        FractureChecks(A, B, diag);
    }

    // ConvexPartition2d (Hertel-Mehlhorn, issue 3210 feature 5) on the resolved polygons of both sections (Clipper2 union, even-odd: outers with holes, as a game
    // cut would hand them over). Per polygon: Success, every piece strictly convex (exact orientation), the piece areas add up to the polygon area (1e-9 of the squared
    // diagonal), with KeepCollinearVertices no directed edge is used twice and every edge that is not on the polygon boundary has its reverse in another piece, the piece
    // count is at most 2r - h + 1 (r reflex vertices, h holes), a second run gives the same pieces. Canary (known result): a 40 x 40 square with a 20 x 20 hole has
    // exact area 1200 and at least four pieces; a wrong canary is a defect and the row is invalid.
    static void ConvexPartitionChecks(List<Polygon2d> A, List<Polygon2d> B, double diag)
    {
        var canary = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(40, 0), new Vector2d(40, 40), new Vector2d(0, 40) }));
        canary.AddHole(new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(10, 30), new Vector2d(30, 30), new Vector2d(30, 10) }), false, false);
        var cr = ConvexPartition2d.HertelMehlhorn(canary);
        if (!cr.Ok || cr.Pieces.Count < 4 || cr.Pieces.Sum(q => q.Area) != 1200.0) Defect("convexpart_canary", 1);
        var opt = new Clipper2Options { FillRule = FillRule.EvenOdd };
        var u = Clipper2Polygons.BooleanPaths(ClipType.Union, A.Concat(B).ToList(), new List<Polygon2d>(), opt);
        if (!u.Ok) { row["convexpart_union_status"] = u.Status.ToString(); return; }
        double tol = 1e-9 * diag * diag;
        int polys = 0, pieces = 0; long ms = 0, maxMs = 0;
        foreach (GeneralPolygon2d g in u.Polygons) {
            if (g.Outer == null || g.Outer.VertexCount < 3) continue;
            ++polys;
            var sw = Stopwatch.StartNew();
            var res = ConvexPartition2d.HertelMehlhorn(g);
            long t = sw.ElapsedMilliseconds; ms += t; maxMs = Math.Max(maxMs, t);
            if (res.Status == ConvexPartition2dStatus.Empty) { row["convexpart_empty"] = true; if (g.Area > tol) Defect("convexpart_empty_with_area", g.Area / (diag * diag)); continue; }
            if (res.Status != ConvexPartition2dStatus.Success) { Defect("convexpart_status_" + res.Status, 1); row["convexpart_detail"] = Head(res.Detail); continue; }
            pieces += res.Pieces.Count;
            double area = 0; bool convex = true;
            foreach (Polygon2d q in res.Pieces) {
                area += q.Area;
                for (int i = 0; i < q.VertexCount; ++i)
                    if (ExactPredicates.Orient2d(q[i], q[(i + 1) % q.VertexCount], q[(i + 2) % q.VertexCount]) <= 0) convex = false;
            }
            if (!convex) Defect("convexpart_piece_not_strictly_convex", 1);
            double want = g.Area;
            if (Math.Abs(area - want) > tol) Defect("convexpart_area_mismatch", Math.Abs(area - want) / (diag * diag));
            int r = 0;
            foreach (Polygon2d ring in new[] { g.Outer }.Concat(g.Holes)) {
                bool cw = ring.IsClockwise, hole = !ReferenceEquals(ring, g.Outer);
                for (int i = 0; i < ring.VertexCount; ++i) {
                    int o = ExactPredicates.Orient2d(ring[(i + ring.VertexCount - 1) % ring.VertexCount], ring[i], ring[(i + 1) % ring.VertexCount]);
                    if (hole != cw) o = -o;   // normalize: domain on the left (outer counter-clockwise, hole clockwise)
                    if (o < 0) ++r;
                }
            }
            if (res.Pieces.Count > Math.Max(1, 2 * r - g.Holes.Count + 1)) Defect("convexpart_piece_count_above_bound", res.Pieces.Count - (2 * r - g.Holes.Count + 1));
            var keep = ConvexPartition2d.HertelMehlhorn(g, new ConvexPartition2dOptions { KeepCollinearVertices = true });
            var used = new HashSet<(int, int)>(); bool twice = false;
            foreach (int[] ids in keep.PieceVertices)
                for (int i = 0; i < ids.Length; ++i) if (!used.Add((ids[i], ids[(i + 1) % ids.Length]))) twice = true;
            var boundary = new HashSet<(int, int)>();
            foreach (var sseg in keep.Mesh.Subsegments) { boundary.Add((sseg.A, sseg.B)); boundary.Add((sseg.B, sseg.A)); }
            bool orphan = used.Any(e => !used.Contains((e.Item2, e.Item1)) && !boundary.Contains(e));
            if (twice) Defect("convexpart_edge_used_twice", 1);
            if (orphan) Defect("convexpart_edge_without_partner", 1);
            var again = ConvexPartition2d.HertelMehlhorn(g);
            bool same = again.PieceVertices.Count == res.PieceVertices.Count;
            for (int i = 0; same && i < res.PieceVertices.Count; ++i) same = res.PieceVertices[i].SequenceEqual(again.PieceVertices[i]);
            if (!same) Defect("convexpart_not_deterministic", 1);
        }
        row["convexpart_polygons"] = polys; row["convexpart_pieces"] = pieces; row["convexpart_ms"] = ms; row["convexpart_max_ms"] = maxMs;
        if (maxMs > 20000) Defect("convexpart_over_20s", maxMs / 1000.0);
    }

    // NavMeshPath2d (funnel, issue 3210 feature 3) on the resolved polygons: per polygon (the three largest) a constrained Delaunay mesh, 12 seeded pairs of triangle centroids.
    // Per pair: Success; the path starts and ends at the query points, its corners are mesh vertices, no collinear interior vertex, it touches every portal of the corridor in
    // order, is not longer than the polyline through the portal midpoints and not shorter than the straight line; for corridors of at most 120 triangles its length equals
    // the shortest path inside the corridor (through the corridor's portals in order, exact orientation tests); a second query on the same instance gives the same path.
    // Canary: an L shaped room, path from (7,2) to (2,7) bends at (4,4), length 2 sqrt(13).
    static void NavChecks(List<Polygon2d> A, List<Polygon2d> B, double diag)
    {
        var lroom = new ConstrainedMesh2Input();
        lroom.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 4), new Vector2d(4, 4), new Vector2d(4, 8), new Vector2d(0, 8) });
        lroom.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5 }));
        var cn = new NavMeshPath2d(new ConstrainedDelaunayMesh2().Compute(lroom).Mesh).Find(new Vector2d(7, 2), new Vector2d(2, 7));
        if (!cn.Ok || cn.Path.Count != 3 || cn.Path[1] != new Vector2d(4, 4) || Math.Abs(cn.Length - 2 * Math.Sqrt(13)) > 1e-12) Defect("nav_canary", 1);
        var opt = new Clipper2Options { FillRule = FillRule.EvenOdd };
        var u = Clipper2Polygons.BooleanPaths(ClipType.Union, A.Concat(B).ToList(), new List<Polygon2d>(), opt);
        if (!u.Ok) return;
        var rng = new Rng(SeedOf("nav", "slice2d"));
        int pairs = 0, bruteChecked = 0; long maxMs = 0; double worstDetour = 1;
        foreach (GeneralPolygon2d g in u.Polygons.OrderByDescending(p => p.Area).Take(3)) {
            var input = new ConstrainedMesh2Input();
            void AddRing(Polygon2d ring, bool hole) {
                if (ring.VertexCount < 3) return;
                var ids = new int[ring.VertexCount];
                for (int i = 0; i < ids.Length; ++i) { ids[i] = input.Points.Count; input.Points.Add(ring[i]); }
                input.Rings.Add(new Mesh2Ring(ids, hole));
            }
            AddRing(g.Outer, false);
            foreach (var h in g.Holes) AddRing(h, true);
            if (input.Rings.Count == 0) continue;
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            if (tri.Status != Triangulation2Status.Success) continue;      // (CDT status is the slice2d cdt check's business)
            var mesh = tri.Mesh;
            var nav = new NavMeshPath2d(mesh);
            for (int k = 0; k < 12; ++k) {
                int t1 = rng.Below(mesh.Triangles.Count), t2 = rng.Below(mesh.Triangles.Count);
                Vector2d c1 = TriCentroid(mesh, t1), c2 = TriCentroid(mesh, t2);
                var sw = Stopwatch.StartNew();
                var res = nav.Find(c1, c2);
                maxMs = Math.Max(maxMs, sw.ElapsedMilliseconds);
                ++pairs;
                if (!res.Ok) { Defect("nav_status_" + res.Status, 1); continue; }
                string bad = NavCheck(mesh, res, c1, c2, out bool brute);
                if (bad != null) Defect("nav_" + bad, 1);
                if (brute) ++bruteChecked;
                double straight = (c2 - c1).Length;
                if (straight > 0) worstDetour = Math.Max(worstDetour, res.Length / straight);
                var again = nav.Find(c1, c2);
                if (!again.Ok || !again.Path.SequenceEqual(res.Path)) Defect("nav_not_deterministic", 1);
            }
        }
        row["nav_pairs"] = pairs; row["nav_brute_checked"] = bruteChecked; row["nav_max_ms"] = maxMs; row["nav_worst_detour"] = worstDetour;
        if (maxMs > 20000) Defect("nav_over_20s", maxMs / 1000.0);
    }

    // PolygonFracture2d.Voronoi (issue 3210 feature 2) on the three largest resolved section polygons: 40 seeded sites in the bounds. Per polygon:
    // Success; the shard areas add up to the polygon area (perimeter times grid spacing); the mean of a shard's vertices (where inside it) is
    // nearest to the shard's site; a second run gives the same vertices. Canary: four sites in a square give four shards of area 16.
    static void FractureChecks(List<Polygon2d> A, List<Polygon2d> B, double diag)
    {
        var square = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 8), new Vector2d(0, 8) }));
        var canary = PolygonFracture2d.Voronoi(square, new[] { new Vector2d(2, 2), new Vector2d(6, 2), new Vector2d(6, 6), new Vector2d(2, 6) });
        if (!canary.Ok || canary.Shards.Count != 4 || canary.Shards.Any(s => s.Polygon.Area != 16.0)) Defect("fracture_canary", 1);
        var opt = new Clipper2Options { FillRule = FillRule.EvenOdd };
        var u = Clipper2Polygons.BooleanPaths(ClipType.Union, A.Concat(B).ToList(), new List<Polygon2d>(), opt);
        if (!u.Ok) return;
        var rng = new Rng(SeedOf("fracture", "slice2d"));
        int polys = 0, shards = 0, merged = 0; long maxMs = 0; double worstArea = 0;
        foreach (GeneralPolygon2d g in u.Polygons.OrderByDescending(p => p.Area).Take(3)) {
            if (g.Outer == null || g.Outer.VertexCount < 3 || g.Area <= 1e-9 * diag * diag) continue;
            ++polys;
            AxisAlignedBox2d box = g.Outer.Bounds;
            var sites = new Vector2d[40];
            for (int i = 0; i < sites.Length; ++i)
                sites[i] = new Vector2d(box.Min.x + box.Width * (rng.Below(1000000) / 1e6), box.Min.y + box.Height * (rng.Below(1000000) / 1e6));
            var sw = Stopwatch.StartNew();
            var res = PolygonFracture2d.Voronoi(g, sites);
            maxMs = Math.Max(maxMs, sw.ElapsedMilliseconds);
            if (!res.Ok) { Defect("fracture_status_" + res.Status, 1); row["fracture_detail"] = Head(res.Error); continue; }
            shards += res.Shards.Count; merged += res.MergedSites.Count;
            double perimeter = res.Shards.Sum(s => s.Polygon.Outer.ArcLength + s.Polygon.Holes.Sum(h => h.ArcLength));
            double err = Math.Abs(res.Shards.Sum(s => s.Polygon.Area) - g.Area);
            worstArea = Math.Max(worstArea, err / (diag * diag));
            if (err > perimeter * res.Frame.Resolution + 1e-12 * diag * diag) Defect("fracture_area_mismatch", err / (diag * diag));
            foreach (var s in res.Shards) {
                // a point inside the shard: the mean of its outer vertices, where that lies inside (skipped otherwise)
                Polygon2d o = s.Polygon.Outer;
                Vector2d mean = Vector2d.Zero;
                foreach (Vector2d v in o.Vertices) mean += v;
                mean /= o.VertexCount;
                if (!o.Contains(mean) || s.Polygon.Holes.Any(h => h.Contains(mean))) continue;
                double own = sites[s.Site].Distance(mean), best = sites.Min(q => q.Distance(mean));
                if (own > best + 1e-6 * diag) Defect("fracture_wrong_site", (own - best) / diag);
            }
            var again = PolygonFracture2d.Voronoi(g, sites);
            if (!again.Ok || !again.Shards.SelectMany(s => s.Polygon.Outer.Vertices).SequenceEqual(res.Shards.SelectMany(s => s.Polygon.Outer.Vertices)))
                Defect("fracture_not_deterministic", 1);
        }
        row["fracture_polygons"] = polys; row["fracture_shards"] = shards; row["fracture_merged_sites"] = merged;
        row["fracture_max_ms"] = maxMs; row["fracture_worst_area_err"] = worstArea;
        if (maxMs > 20000) Defect("fracture_over_20s", maxMs / 1000.0);
    }

    static Vector2d TriCentroid(ConstrainedMesh2 m, int t) { Index3i tr = m.Triangles[t]; return (m.Vertices[tr.a] + m.Vertices[tr.b] + m.Vertices[tr.c]) / 3.0; }

    static bool NavOnSeg(Vector2d a, Vector2d b, Vector2d p) =>
        ExactPredicates.Orient2d(a, b, p) == 0 && Math.Min(a.x, b.x) <= p.x && p.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= p.y && p.y <= Math.Max(a.y, b.y);

    static bool NavTouch(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
    {
        int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d), o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
        return (o1 * o2 < 0 && o3 * o4 < 0) || NavOnSeg(a, b, c) || NavOnSeg(a, b, d) || NavOnSeg(c, d, a) || NavOnSeg(c, d, b);
    }

    static bool NavInside(ConstrainedMesh2 m, int t, Vector2d p)
    {
        Index3i tr = m.Triangles[t];
        for (int k = 0; k < 3; ++k) if (ExactPredicates.Orient2d(m.Vertices[tr[k]], m.Vertices[tr[(k + 1) % 3]], p) < 0) return false;
        return true;
    }

    /// <summary> null if all checks hold, else the defect name. </summary>
    static string NavCheck(ConstrainedMesh2 mesh, NavPathResult res, Vector2d from, Vector2d to, out bool brute)
    {
        brute = false;
        if (res.Path[0] != from || res.Path[res.Path.Count - 1] != to) return "endpoints";
        var vset = new HashSet<Vector2d>(mesh.Vertices);
        for (int i = 1; i + 1 < res.Path.Count; ++i) {
            if (!vset.Contains(res.Path[i])) return "corner_not_a_vertex";
            if (ExactPredicates.Orient2d(res.Path[i - 1], res.Path[i], res.Path[i + 1]) == 0) return "collinear_corner";
        }
        var portals = new List<(Vector2d l, Vector2d r)>();
        for (int i = 0; i + 1 < res.Corridor.Count; ++i) {
            int t = res.Corridor[i]; Index3i tr = mesh.Triangles[t];
            for (int k = 0; k < 3; ++k) if (mesh.Neighbours[t][k] == res.Corridor[i + 1]) portals.Add((mesh.Vertices[tr[(k + 2) % 3]], mesh.Vertices[tr[(k + 1) % 3]]));
        }
        int seg = 0;
        foreach (var (l, r) in portals) {
            while (seg < res.Path.Count - 1 && !NavTouch(res.Path[seg], res.Path[seg + 1], l, r)) ++seg;
            if (seg >= res.Path.Count - 1) return "portal_missed";
        }
        double mids = 0; Vector2d cur = from;
        foreach (var (l, r) in portals) { Vector2d m = (l + r) * 0.5; mids += (m - cur).Length; cur = m; }
        mids += (to - cur).Length;
        double eps = 1e-9 * Math.Max(1.0, mids);
        if (res.Length > mids + eps) return "longer_than_midpoint_polyline";
        if (res.Length < (to - from).Length - eps) return "shorter_than_straight_line";
        if (res.Corridor.Count > 120) return null;
        brute = true;
        double want = NavBrute(mesh, res.Corridor, from, to);
        return Math.Abs(want - res.Length) > 1e-9 * Math.Max(1.0, want) ? "not_shortest_in_corridor" : null;
    }

    static double NavBrute(ConstrainedMesh2 mesh, IReadOnlyList<int> corridor, Vector2d from, Vector2d to)
    {
        var portals = new List<(Vector2d l, Vector2d r)> { (from, from) };
        for (int i = 0; i + 1 < corridor.Count; ++i) {
            Index3i tr = mesh.Triangles[corridor[i]];
            for (int k = 0; k < 3; ++k)
                if (mesh.Neighbours[corridor[i]][k] == corridor[i + 1]) portals.Add((mesh.Vertices[tr[(k + 2) % 3]], mesh.Vertices[tr[(k + 1) % 3]]));
        }
        portals.Add((to, to));
        var nodes = new List<(int level, Vector2d p)> { (0, from) };
        for (int i = 1; i + 1 < portals.Count; ++i) { nodes.Add((i, portals[i].l)); nodes.Add((i, portals[i].r)); }
        nodes.Add((portals.Count - 1, to));
        var dist = Enumerable.Repeat(double.PositiveInfinity, nodes.Count).ToArray();
        dist[0] = 0;
        for (int j = 1; j < nodes.Count; ++j)
            for (int i = 0; i < j; ++i) {
                if (nodes[i].level >= nodes[j].level || double.IsPositiveInfinity(dist[i])) continue;
                Vector2d u = nodes[i].p, v = nodes[j].p;
                double d = dist[i] + (u - v).Length;
                if (d >= dist[j]) continue;
                bool ok = true;
                double t = 0;      // how far along u-v the portals crossed so far are
                for (int k = nodes[i].level + 1; ok && k < nodes[j].level; ++k) {
                    var (a, b) = portals[k];
                    if (u == v) ok = NavOnSeg(a, b, u);
                    else {
                        ok = SleeveSpan(u, v, a, b, out double lo, out double hi) && hi >= t - 1e-12;
                        t = Math.Max(t, lo);
                    }
                }
                if (ok) dist[j] = d;
            }
        return dist[nodes.Count - 1];
    }

    /// <summary> Parameter range on u-v (u != v) where it meets the closed segment a-b. </summary>
    static bool SleeveSpan(Vector2d u, Vector2d v, Vector2d a, Vector2d b, out double lo, out double hi)
    {
        lo = hi = 0;
        int o1 = ExactPredicates.Orient2d(u, v, a), o2 = ExactPredicates.Orient2d(u, v, b);
        Vector2d d = v - u, e = b - a, f = a - u;
        if (o1 == 0 && o2 == 0) {
            double ta = f.Dot(d) / d.LengthSquared, tb = (b - u).Dot(d) / d.LengthSquared;
            lo = Math.Max(0, Math.Min(ta, tb));
            hi = Math.Min(1, Math.Max(ta, tb));
            return lo <= hi + 1e-12;
        }
        if (o1 * o2 > 0 || ExactPredicates.Orient2d(a, b, u) * ExactPredicates.Orient2d(a, b, v) > 0) return false;
        lo = hi = (f.x * e.y - f.y * e.x) / (d.x * e.y - d.y * e.x);
        return true;
    }

    // Visibility2d (triangular expansion, issue 3210 feature 4) on the resolved polygons: per polygon (the three largest) 8 seeded eyes (triangle centroids) and 200 seeded
    // sample points per eye inside the domain. Per eye: Success (or EyeOnWall), the result is counter-clockwise, a sample is in the result iff the segment from the eye to it
    // crosses no wall (exact orientation tests; samples within 1e-9 of the diagonal of the result boundary are left out), a second query gives the same polygon.
    // Canary: a 10 x 10 room with a square pillar, eye (2,5): the visible area is 70.
    static void VisibilityChecks(List<Polygon2d> A, List<Polygon2d> B, double diag)
    {
        var room = new ConstrainedMesh2Input();
        room.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10), new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 6), new Vector2d(4, 6) });
        room.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
        room.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, true));
        var cr = new Visibility2d(new ConstrainedDelaunayMesh2().Compute(room).Mesh).Compute(new Vector2d(2, 5));
        if (!cr.Ok || Math.Abs(cr.Polygon.Area - 70) > 1e-9) Defect("vis_canary", 1);
        var opt = new Clipper2Options { FillRule = FillRule.EvenOdd };
        var u = Clipper2Polygons.BooleanPaths(ClipType.Union, A.Concat(B).ToList(), new List<Polygon2d>(), opt);
        if (!u.Ok) return;
        var rng = new Rng(SeedOf("vis", "slice2d"));
        int eyes = 0, samples = 0, wrong = 0; long maxMs = 0, onWall = 0;
        foreach (GeneralPolygon2d g in u.Polygons.OrderByDescending(p => p.Area).Take(3)) {
            var input = new ConstrainedMesh2Input();
            void AddRing(Polygon2d ring, bool hole) {
                if (ring.VertexCount < 3) return;
                var ids = new int[ring.VertexCount];
                for (int i = 0; i < ids.Length; ++i) { ids[i] = input.Points.Count; input.Points.Add(ring[i]); }
                input.Rings.Add(new Mesh2Ring(ids, hole));
            }
            AddRing(g.Outer, false);
            foreach (var h in g.Holes) AddRing(h, true);
            if (input.Rings.Count == 0) continue;
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            if (tri.Status != Triangulation2Status.Success) continue;
            var mesh = tri.Mesh;
            var walls = mesh.Subsegments.Select(x => (mesh.Vertices[x.A], mesh.Vertices[x.B])).ToList();
            var vis = new Visibility2d(mesh);
            var box = g.Outer.GetBounds();
            for (int k = 0; k < 8; ++k) {
                Vector2d eye = TriCentroid(mesh, rng.Below(mesh.Triangles.Count));
                var sw = Stopwatch.StartNew();
                var res = vis.Compute(eye);
                maxMs = Math.Max(maxMs, sw.ElapsedMilliseconds);
                if (res.Status == Visibility2dStatus.EyeOnWall) { ++onWall; continue; }
                if (!res.Ok) { Defect("vis_status_" + res.Status, 1); continue; }
                ++eyes;
                var p = res.Polygon;
                if (p.VertexCount < 3 || p.IsClockwise) Defect("vis_orientation", 1);
                int done = 0, bad = 0;
                for (int tries = 0; tries < 4000 && done < 200; ++tries) {
                    var q = new Vector2d(box.Min.x + rng.Uniform() * box.Width, box.Min.y + rng.Uniform() * box.Height);
                    if (!mesh.TryLocate(q, out _)) continue;
                    bool near = false;
                    for (int i = 0; i < p.VertexCount && !near; ++i) near = VisDistance(q, p[i], p[(i + 1) % p.VertexCount]) < 1e-9 * diag;
                    if (near) continue;
                    ++done;
                    bool blocked = false;
                    foreach (var (a, b) in walls) {
                        int o1 = ExactPredicates.Orient2d(eye, q, a), o2 = ExactPredicates.Orient2d(eye, q, b);
                        if (o1 * o2 <= 0 && ExactPredicates.Orient2d(a, b, eye) * ExactPredicates.Orient2d(a, b, q) <= 0 && !(o1 == 0 && o2 == 0)) { blocked = true; break; }
                    }
                    if (blocked == p.Contains(q)) ++bad;
                }
                samples += done; wrong += bad;
                if (bad > 0) Defect("vis_sample_mismatch", bad / (double)done);
                var again = vis.Compute(eye);
                if (!again.Ok || !again.Polygon.Vertices.SequenceEqual(p.Vertices)) Defect("vis_not_deterministic", 1);
            }
        }
        row["vis_eyes"] = eyes; row["vis_samples"] = samples; row["vis_wrong"] = wrong; row["vis_eye_on_wall"] = onWall; row["vis_max_ms"] = maxMs;
        if (maxMs > 20000) Defect("vis_over_20s", maxMs / 1000.0);
    }

    static double VisDistance(Vector2d p, Vector2d a, Vector2d b)
    {
        Vector2d d = b - a;
        double t = d.LengthSquared == 0 ? 0 : Math.Max(0, Math.Min(1, (p - a).Dot(d) / d.LengthSquared));
        return (a + t * d - p).Length;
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
