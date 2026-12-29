// Release gate for Remesher and Reducer (#2229, criteria registered in comment 8077620718). Run branch only.
//   screen <mesh>   -> prints "clean <tris>" if the mesh as read is clean and has at most 150,000 triangles, else "no <why>"
//   run <mesh> <id> -> one JSON row per operation (flushed), judged from the meshes
//   canary          -> a known good case must pass, three planted faults must fail
// G3_WELD=1 joins coincident edges first (web GLB files keep a vertex per texture seam).
using System.IO;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class Program
{
    static int MinTris = 0, MaxTris = 150000;
    const double BorderLimit = 0.005;     // of the diagonal

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (args.Length == 1 && args[0] == "canary") return Canary();
        if (int.TryParse(Environment.GetEnvironmentVariable("RR_MIN_TRIS"), out int lo)) MinTris = lo;
        if (int.TryParse(Environment.GetEnvironmentVariable("RR_MAX_TRIS"), out int hi)) MaxTris = hi;
        if (args.Length >= 2 && args[0] == "screen") {
            DMesh3 m = Load(args[1]);
            // prints "clean closed|open <tris>": open = nothing wrong but "not closed"
            if (m == null) Console.WriteLine("no load-failed");
            else if (m.TriangleCount < Math.Max(4, MinTris)) Console.WriteLine("no too-small");
            else if (m.TriangleCount > MaxTris) Console.WriteLine("no too-large");
            else {
                var d = MeshRobustRepair.FindDefects(m);
                if (d == MeshRobustRepair.Defects.None) Console.WriteLine("clean closed " + m.TriangleCount);
                else if (d == MeshRobustRepair.Defects.NotClosed) Console.WriteLine("clean open " + m.TriangleCount);
                else Console.WriteLine("no " + MeshRobustRepair.DescribeDefects(d));
            }
            return 0;
        }
        if (args.Length == 3 && args[0] == "run") {
            DMesh3 m = Load(args[1]);
            if (m == null) { Console.WriteLine("{\"error\":\"load-failed\"}"); return 1; }
            foreach (var op in Ops) Run(m, args[2], op);
            return 0;
        }
        if (args.Length == 3 && args[0] == "defaults") {
            DMesh3 m = Load(args[1]);
            if (m == null) { Console.WriteLine("{\"error\":\"load-failed\"}"); return 1; }
            var warm = TwoBalls();
            foreach (var op in DefaultOps) { Scale w = ScaleOf(warm); w.Row = new Dictionary<string, object>(); op.Apply(warm, w); }
            foreach (var op in DefaultOps) RunDefault(m, args[2], op);
            return 0;
        }
        if (args.Length == 3 && args[0] == "area") {
            DMesh3 m = Load(args[1]); double a0 = MeshMeasurements.AreaT(m, m.TriangleIndices());
            foreach (string name in new[] { "remesh_def", "remesh_defnew" }) {
                Op op = System.Linq.Enumerable.First(DefaultOps, o => o.Name == name);
                string t = args[2].Substring(0, Math.Min(8, args[2].Length)) + " " + name;
                for (int k = -6; k <= 6; k += 2) {
                    Scale s = ScaleOf(m); s.H *= 1 + 0.01 * k; s.Row = new Dictionary<string, object>();
                    DMesh3 r = op.Apply(m, s).Mesh; t += string.Format(" {0:0.0}", 100 * (MeshMeasurements.AreaT(r, r.TriangleIndices()) / a0 - 1));
                }
                Console.WriteLine(t);
            }
            return 0;
        }
        if (args.Length == 3 && args[0] == "parts") {
            DMesh3 m = Load(args[1]);
            void P(string t, DMesh3 r) { var c = new MeshConnectedComponents(r); c.FindConnectedT();
                var l = new List<(double, string)>(); foreach (var x in c.Components) { AxisAlignedBox3d b = AxisAlignedBox3d.Empty; foreach (int i in x.Indices) b.Contain(r.GetTriBounds(i)); double A = MeshMeasurements.AreaT(r, x.Indices); l.Add((-A, string.Format("{0:0.000}[{1}]@{2:0.00},{3:0.00},{4:0.00} size {5:0.00},{6:0.00},{7:0.00}", A, x.Indices.Length, b.Center.x, b.Center.y, b.Center.z, b.Width, b.Height, b.Depth))); }
                l.Sort(); Console.WriteLine(t + " parts " + l.Count + " diag " + r.GetBounds().DiagonalLength); for (int i = 0; i < Math.Min(14, l.Count); ++i) Console.WriteLine("   " + l[i].Item2); }
            P("input", m);
            foreach (string name in new[] { "remesh_def", "remesh_defnew" }) { Scale s = ScaleOf(m); s.Row = new Dictionary<string, object>(); P(name + " H " + s.H, System.Linq.Enumerable.First(DefaultOps, o => o.Name == name).Apply(m, s).Mesh); }
            return 0;
        }
        if (args.Length == 3 && args[0] == "border") {
            DMesh3 m = Load(args[1]); double diag = m.GetBounds().DiagonalLength, a0 = MeshMeasurements.AreaT(m, m.TriangleIndices());
            foreach (string len in new[] { "def", "twice", "four" })
                foreach (string rule in new[] { "", "new", "lim" }) {
                    Remesher.LimitCut = rule == "lim"; double sh = 0;
                    Op op = System.Linq.Enumerable.First(DefaultOps, o => o.Name == "remesh_" + len + (rule == "" ? "" : "new"));
                    double b = 0, bm = 0, ar = 0, tr = 0, cr = 0; string t = "";
                    for (int k = -6; k <= 6; k += 2) {
                        Scale s = ScaleOf(m); s.H *= 1 + 0.01 * k; s.Row = new Dictionary<string, object>();
                        DMesh3 r = op.Apply(m, s).Mesh; double d = 100 * BorderDistance(m, r) / diag;
                        b += d / 7; bm = Math.Max(bm, d); ar += 100 * (MeshMeasurements.AreaT(r, r.TriangleIndices()) / a0 - 1) / 7; tr += r.TriangleCount / 7.0; cr += MeshRepairMetrics.SelfIntersections(r) / 7.0;
                        int ns = 0; foreach (int e in r.EdgeIndices()) { Index2i ev = r.GetEdgeV(e); if (r.GetVertex(ev.a).Distance(r.GetVertex(ev.b)) < 0.5 * s.H * op.Longer) ++ns; } sh += 100.0 * ns / r.EdgeCount / 7;
                    }
                    Console.WriteLine(string.Format("{0} {1} {2} {3:0.000} {4:0.000} {5:0.00} {6:0} {7:0.0} {8:0.0}", args[2].Substring(0, Math.Min(8, args[2].Length)), len, rule == "" ? "old" : rule, b, bm, ar, tr, cr, sh));
                }
            Remesher.LimitCut = true;
            return 0;
        }
        if (args.Length == 3 && args[0] == "lost") {
            DMesh3 m = Load(args[1]); Scale s = ScaleOf(m); s.Row = new Dictionary<string, object>(); var R = new DMeshAABBTree3[2]; var M = new DMesh3[2];
            for (int i = 0; i < 2; ++i) { M[i] = System.Linq.Enumerable.First(DefaultOps, o => o.Name == (i == 0 ? "remesh_def" : "remesh_defnew")).Apply(m, s).Mesh; R[i] = new DMeshAABBTree3(M[i], true); }
            Console.WriteLine($"H {s.H:0.000} diag {m.GetBounds().DiagonalLength:0.0}");
            var l = new List<(double, string)>(); var em = new Dictionary<int, int>();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); double a = MeshQueries.NearestPointDistance(M[0], R[0], p), b = MeshQueries.NearestPointDistance(M[1], R[1], p);
                double defect = 2 * Math.PI, big = 0, area = 0; int border = m.IsBoundaryVertex(v) ? 1 : 0; foreach (int t in m.VtxTrianglesItr(v)) { Index3i tv = m.GetTriangle(t); int j = tv.a == v ? 0 : tv.b == v ? 1 : 2; defect -= m.GetTriInternalAngleR(t, j); area += m.GetTriArea(t); }
                foreach (int e in m.VtxEdgesItr(v)) { double x = MeshUtil.OpeningAngleD(m, e); if (x < 1e6) big = Math.Max(big, x); }
                l.Add((a - b, $"old {a / s.H:0.00} new {b / s.H:0.00} at {p.x:0.0} {p.y:0.0} {p.z:0.0} border {border} defect {defect * 57.3:0} maxdihedral {big:0} valence {m.GetVtxEdgeCount(v)}")); }
            l.Sort(); for (int i = 0; i < 14; ++i) Console.WriteLine(l[i].Item2); Console.WriteLine("..."); for (int i = l.Count - 5; i < l.Count; ++i) Console.WriteLine(l[i].Item2);
            return 0;
        }
        if (args.Length == 3 && args[0] == "vary") {     // crossing or not at 17 edge lengths around the usual one
            DMesh3 m = Load(args[1]);
            foreach (string name in new[] { "remesh_guide", "remesh_guidenew", "remesh_guideeq", "remesh_def", "remesh_defnew", "remesh_defeq" }) {
                Op op = System.Linq.Enumerable.First(DefaultOps, o => o.Name == name);
                var c = new List<int>();
                for (int k = -8; k <= 8; ++k) {
                    Scale s = ScaleOf(m); s.H *= 1 + 0.01 * k; s.Row = new Dictionary<string, object>();
                    c.Add(MeshRepairMetrics.SelfIntersections(op.Apply(m, s).Mesh));
                }
                Console.WriteLine(args[2] + " " + name + " " + string.Join(" ", c));
            }
            return 0;
        }
        Console.Error.WriteLine("usage: screen <mesh> | run <mesh> <id> | canary");
        return 2;
    }

    static DMesh3 Load(string file)
    {
        try {
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
            DMesh3 a = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
            if (Environment.GetEnvironmentVariable("G3_WELD") == "1") new MergeCoincidentEdges(a).Apply();
            return a.IsCompact ? a : new DMesh3(a, true);
        } catch (Exception) { return null; }
    }

    // ---- operations ----

    sealed class Outcome
    {
        public DMesh3 Mesh;
        public string Flag = "";     // what the library itself says is wrong
        public string Status = "";
    }

    sealed class Op
    {
        public string Name;
        public Func<DMesh3, Scale, Outcome> Apply;
        public Func<DMesh3, double> Limit;   // distance limit of the input mesh, 0: none promised
        public bool VolumeRule;
        public double Longer = 1;
    }

    struct Scale { public double H, Dev; public int Target; public Dictionary<string, object> Row; }

    static Scale ScaleOf(DMesh3 m)
    {
        double diag = m.GetBounds().DiagonalLength, sum = 0; int n = 0;
        foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); sum += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); ++n; }
        return new Scale { H = Math.Max(sum / Math.Max(1, n), diag / 120), Dev = 0.005 * diag, Target = m.TriangleCount };
    }

    static readonly Op[] Ops = {
        new Op { Name = "remesh", VolumeRule = true, Limit = m => ScaleOf(m).H, Apply = (input, s) => {
            var m = new DMesh3(input);
            var status = GuardedRemesh.Remesh(m, s.H, out GuardedRemeshReport rep);
            var o = new Outcome { Mesh = m, Status = status.ToString() };
            if (rep.Loss.SurfaceLost) o.Flag = "SurfaceLost";
            else if (status == GuardedRemeshStatus.TooLargeForRerun || status == GuardedRemeshStatus.InputIntersecting || status == GuardedRemeshStatus.RerunBudgetExceeded) o.Flag = status.ToString();
            return o;
        } },
        Reduce("r50", 0.5, false),
        Reduce("r10", 0.1, false),
        Reduce("r10d", 0.1, true),
    };

    static Op Reduce(string name, double ratio, bool limit) => new Op {
        Name = name,
        Limit = m => limit ? ScaleOf(m).Dev : 0,
        Apply = (input, s) => {
            var m = new DMesh3(input);
            var r = new Reducer(m) { PreventSelfIntersections = true };
            if (limit) { r.MaxDeviation = s.Dev; r.MaxDeviationTwoSided = true; }
            r.ReduceToTriangleCount(Math.Max(4, (int)(s.Target * ratio)));
            return new Outcome { Mesh = m };
        }
    };

    static void Run(DMesh3 input, string id, Op op)
    {
        var row = new Dictionary<string, object> { ["id"] = id, ["op"] = op.Name, ["tris_in"] = input.TriangleCount };
        Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["start"] = id, ["op"] = op.Name }));
        Console.Out.Flush();
        try {
            Scale s = ScaleOf(input);
            var sw = Stopwatch.StartNew();
            Outcome a = op.Apply(input, s);
            row["seconds"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
            row["status"] = a.Status; row["flag"] = a.Flag;
            row["tris_out"] = a.Mesh.TriangleCount;
            var faults = Judge(input, a.Mesh, op.Limit(input), op.VolumeRule, row);
            row["faults"] = faults;
            // the same input again, and the input scaled by 2^10
            Outcome b = op.Apply(input, s);
            row["same_twice"] = SameBits(a.Mesh, b.Mesh, 1);
            var big = new DMesh3(input);
            foreach (int v in big.VertexIndices()) big.SetVertex(v, big.GetVertex(v) * 1024.0);
            Outcome c = op.Apply(big, new Scale { H = s.H * 1024, Dev = s.Dev * 1024, Target = s.Target });
            row["same_scaled"] = SameBits(a.Mesh, c.Mesh, 1024);
            row["verdict"] = faults.Count == 0 ? "good" : a.Flag != "" ? "flagged" : "silent_wrong";
        } catch (Exception e) {
            string msg = e.GetType().Name + ": " + e.Message.Split('\n')[0];
            row["verdict"] = "exception"; row["error"] = msg.Length > 200 ? msg.Substring(0, 200) : msg;
        }
        Console.WriteLine(JsonSerializer.Serialize(row));
        Console.Out.Flush();
    }

    static readonly Op[] DefaultOps = MakeDefaultOps();

    static DMesh3 Reduced(DMesh3 input, int triangles, bool target, bool guard)
    {
        var m = new DMesh3(input);
        var r = new Reducer(m) { PreventSelfIntersections = guard, CheckSelfIntersections = false };
        if (target) r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
        r.ReduceToTriangleCount(triangles);
        return m;
    }

    // "check, repeat only if needed": the plain run, the crossing check, and the guarded run only where the result has more
    // crossing pairs than the input
    static Outcome CheckAndRepeat(DMesh3 input, int triangles, bool target, Dictionary<string, object> row)
    {
        var sw = Stopwatch.StartNew();
        long before = GC.GetAllocatedBytesForCurrentThread();
        var keep = new DMesh3(input);
        row["copy_mb"] = Math.Round((GC.GetAllocatedBytesForCurrentThread() - before) / 1048576.0, 2);
        row["copy_s"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
        sw.Restart();
        DMesh3 first = Reduced(keep, triangles, target, false);
        row["plain_s"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
        sw.Restart();
        bool crossing = MeshRepairMetrics.HasSelfIntersections(first);
        int found = 0, had = 0;
        if (crossing) { found = MeshRepairMetrics.SelfIntersections(first); had = MeshRepairMetrics.SelfIntersections(input); }
        row["check_s"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
        row["crossings_first"] = found; row["crossings_input"] = had;
        bool repeat = found > had;
        row["repeated"] = repeat;
        if (!repeat) return new Outcome { Mesh = first, Status = crossing ? "CrossingsLeft" : "Clean" };
        sw.Restart();
        DMesh3 again = Reduced(keep, triangles, target, true);
        row["repeat_s"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
        return new Outcome { Mesh = again, Status = MeshRepairMetrics.HasSelfIntersections(again) ? "CrossingsLeft" : "Repeated" };
    }

    static Op[] MakeDefaultOps()
    {
        var list = new List<Op>();
        foreach (var (name, ratio) in new[] { ("r50", 0.5), ("r25", 0.25), ("r10", 0.1) })
            foreach (string arm in new[] { "def", "tgt", "on", "chk", "chk_tgt", "lib", "lib_tgt" }) {
                double q = ratio; string how = arm;
                list.Add(new Op { Name = name + "_" + arm, Limit = m => 0, Apply = (input, s) => {
                    int n = Math.Max(4, (int)(s.Target * q));
                    if (how.StartsWith("lib")) {
                        var m = new DMesh3(input);
                        var r = new Reducer(m);
                        if (how == "lib_tgt") r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                        r.ReduceToTriangleCount(n);
                        return new Outcome { Mesh = m, Status = r.CheckStatus.ToString() };
                    }
                    if (how.StartsWith("chk")) return CheckAndRepeat(input, n, how == "chk_tgt", s.Row);
                    return new Outcome { Mesh = Reduced(input, n, how == "tgt", how == "on") };
                } });
            }
        foreach (string end in new[] { "", "new", "eq" })
        foreach (string arm in new[] { "def", "guide", "guarded", "twice", "four" }) {
            string how = arm; string which = end; double longer = arm == "twice" ? 2 : arm == "four" ? 4 : 1;     // the defaults at coarser lengths
            if (end == "eq" && longer > 1) continue;
            list.Add(new Op { Name = "remesh_" + arm + end, Longer = longer, VolumeRule = true, Limit = m => longer * ScaleOf(m).H, Apply = (input, s) => {
                Remesher.FixedEnd = which == "";
                if (which == "eq") s.H *= 0.945;
                s.H *= longer;
                if (how == "guarded") return Ops[0].Apply(input, s);
                var m = new DMesh3(input);
                var r = new Remesher(m);
                r.SetTargetEdgeLength(s.H);
                if (how == "guide") {
                    r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                    MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
                }
                for (int k = 0; k < 7; ++k) r.BasicRemeshPass();
                return new Outcome { Mesh = m };
            } });
        }
        list.Add(Ops[0]);
        // reference tools as black boxes (MIT), if their drivers are given: meshoptimizer at our triangle count, PMP at our edge length
        string mo = Environment.GetEnvironmentVariable("RR_MESHOPT"), pmp = Environment.GetEnvironmentVariable("RR_PMP");
        if (!string.IsNullOrEmpty(mo))
            foreach (var name in new[] { "r50", "r25", "r10" }) {
                string ours = name + "_def";
                list.Add(new Op { Name = name + "_mo", Limit = m => 0, Apply = (input, s) =>
                    Reference(mo, input, "simplify", (Kept.TryGetValue(ours, out DMesh3 k) ? k.TriangleCount : input.TriangleCount / 2) / (double)input.TriangleCount, s.Row) });
            }
        if (!string.IsNullOrEmpty(pmp))
            foreach (var (name, mode) in new[] { ("remesh_def_pmp", "remesh"), ("remesh_pmp", "remesh_features") }) {
                string how = mode;
                list.Add(new Op { Name = name, VolumeRule = true, Limit = m => ScaleOf(m).H, Apply = (input, s) => Reference(pmp, input, how, s.H, s.Row) });
            }
        string only = Environment.GetEnvironmentVariable("RR_ARMS");
        if (!string.IsNullOrEmpty(only)) list.RemoveAll(o => !System.Text.RegularExpressions.Regex.IsMatch(o.Name, only));
        return list.ToArray();
    }

    static Outcome Reference(string driver, DMesh3 input, string mode, double value, Dictionary<string, object> row)
    {
        string dir = Directory.CreateTempSubdirectory("rrref").FullName;
        try {
            string inFile = Path.Combine(dir, "in.obj"), outFile = Path.Combine(dir, "out.obj");
            var written = StandardMeshWriter.WriteMesh(inFile, new DMesh3(input, true), new WriteOptions { RealPrecisionDigits = 17 });
            if (written.code != IOCode.Ok) throw new IOException("write: " + written.code);
            var info = new ProcessStartInfo(driver) { RedirectStandardOutput = true };
            foreach (string a in new[] { inFile, outFile, mode, value.ToString("R", CultureInfo.InvariantCulture) }) info.ArgumentList.Add(a);
            using var p = Process.Start(info);
            var said = p.StandardOutput.ReadToEndAsync();
            if (!p.WaitForExit(120_000)) {      // (a tool that does not end: no result, said in the row)
                p.Kill(); p.WaitForExit();
                return new Outcome { Mesh = new DMesh3(), Status = "timeout", Flag = "reference timeout 120 s" };
            }
            string line = said.Result.Trim();
            if (p.ExitCode != 0 || !File.Exists(outFile)) return new Outcome { Mesh = new DMesh3(), Status = "failed", Flag = line.Length > 150 ? line.Substring(0, 150) : line };
            if (row != null) {
                using var doc = JsonDocument.Parse(line);
                if (doc.RootElement.TryGetProperty("ms", out var ms)) row["tool_s"] = ms.GetDouble() / 1000;
            }
            var builder = new DMesh3Builder();
            var read = new StandardMeshReader() { MeshBuilder = builder }.Read(outFile, ReadOptions.Defaults);
            if (read.code != IOCode.Ok) throw new IOException("read: " + read.code);
            DMesh3 result = builder.Meshes[0];
            if (mode == "simplify") RestoreDoubles(input, result);
            return new Outcome { Mesh = result, Status = "ok" };
        } finally {
            Directory.Delete(dir, true);
        }
    }

    /// <summary>meshoptimizer keeps a subset of the input's vertices but holds them as float; put the double coordinates back,
    /// as a caller that uses its indices on its own vertices would have them.</summary>
    static void RestoreDoubles(DMesh3 input, DMesh3 result)
    {
        var at = new Dictionary<(float, float, float), Vector3d>();
        foreach (int v in input.VertexIndices()) {
            Vector3d p = input.GetVertex(v);
            at[((float)p.x, (float)p.y, (float)p.z)] = p;
        }
        foreach (int v in result.VertexIndices()) {
            Vector3d p = result.GetVertex(v);
            if (at.TryGetValue(((float)p.x, (float)p.y, (float)p.z), out Vector3d q)) result.SetVertex(v, q);
        }
    }

    // the wider quality measures (bars on #2229, comment 8147413344): library classes only
    static void Measures(DMesh3 input, DMesh3 res, double h, Dictionary<string, object> row)
    {
        double diag = input.GetBounds().DiagonalLength;
        var f = new MeshFidelityMetrics(input, res) { SurfaceSamples = 20000, EdgeSamples = 5000, VolumeSamples = 0, Curvature = false, OuterSurface = false };
        // shares within these distances; the size is about the diagonal, so they are set from the diagonal
        double probe = new MeshFidelityMetrics(input, input) { SurfaceSamples = 1, EdgeSamples = 1, VolumeSamples = 0, Curvature = false, OuterSurface = false } is var g && g.Compute() ? g.Size : diag;
        f.RelativeThresholds = new[] { 0.002 * diag / probe, 0.004 * diag / probe, 0.01 * diag / probe, 0.25 * h / probe };
        if (f.Compute()) {
            double k = f.Size / diag;
            row["mean_mr"] = f.DistanceMeshToReference * k; row["mean_rm"] = f.DistanceReferenceToMesh * k;
            row["max_mr"] = f.MaxDistanceMeshToReference * k; row["max_rm"] = f.MaxDistanceReferenceToMesh * k;
            row["within_mr"] = f.Precision.Select(x => Math.Round(x, 4)).ToArray();     // 0.2 %, 0.4 %, 1 % of the diagonal, H / 4
            row["within_rm"] = f.Recall.Select(x => Math.Round(x, 4)).ToArray();
            row["normals"] = Math.Round(f.NormalConsistency, 4);
            if (f.EdgeRecall != null && f.SharpEdgeLengthReference > 0) {
                row["sharp_len_over_diag"] = f.SharpEdgeLengthReference * k;
                row["sharp_found"] = f.EdgeRecall.Select(x => double.IsNaN(x) ? 0 : Math.Round(x, 4)).ToArray();
            }
        }
        Vector2d va = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex), vb = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex);
        if (input.IsClosed() && va.x != 0) row["volume_change"] = vb.x / va.x - 1;
        if (va.y != 0) row["area_change"] = vb.y / va.y - 1;
        var angles = new List<double>();
        foreach (int t in res.TriangleIndices()) {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            res.GetTriVertices(t, ref a, ref b, ref c);
            TriangleQualityStatistics.Measure(a, b, c, out double min, out double _, out double _, out double _, out double _);
            angles.Add(min);
        }
        angles.Sort();
        if (angles.Count > 0) {
            row["min_angle_median"] = Math.Round(angles[angles.Count / 2], 2);
            row["min_angle_p1"] = Math.Round(angles[angles.Count / 100], 2);
        }
        var lengths = res.EdgeIndices().Select(e => { Index2i v = res.GetEdgeV(e); return res.GetVertex(v.a).Distance(res.GetVertex(v.b)) / h; }).ToList();
        lengths.Sort();
        if (lengths.Count > 0) {
            row["edge_over_h_median"] = Math.Round(lengths[lengths.Count / 2], 3);
            row["edge_in_half_to_1_5"] = Math.Round(lengths.Count(x => x >= 0.5 && x <= 1.5) / (double)lengths.Count, 4);
        }
    }

    static readonly Dictionary<string, DMesh3> Kept = new Dictionary<string, DMesh3>();

    static int inputCrossings = -1;
    static int InputCrossings(DMesh3 input) { if (inputCrossings < 0) inputCrossings = MeshRepairMetrics.SelfIntersections(input); return inputCrossings; }

    static void RunDefault(DMesh3 input, string id, Op op)
    {
        var row = new Dictionary<string, object> { ["id"] = id, ["op"] = op.Name, ["tris_in"] = input.TriangleCount, ["closed"] = input.IsClosed() };
        Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["start"] = id, ["op"] = op.Name }));
        Console.Out.Flush();
        try {
            Scale s = ScaleOf(input);
            s.Row = row;
            var sw = Stopwatch.StartNew();
            Outcome a = op.Apply(input, s);
            row["seconds"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
            row["status"] = a.Status; row["flag"] = a.Flag;
            row["tris_out"] = a.Mesh.TriangleCount;
            Kept[op.Name] = a.Mesh;
            // a check-and-repeat result must be the plain one (not repeated) or the guarded one (repeated), bit for bit
            if (op.Name.Contains("_chk")) {
                bool repeated = (bool)row["repeated"];
                string twin = op.Name.Replace("chk_tgt", repeated ? "" : "tgt").Replace("chk", repeated ? "on" : "def");
                if (Kept.TryGetValue(twin, out DMesh3 other)) {
                    row["same_as"] = twin; row["same_bits"] = SameBits(a.Mesh, other, 1);
                    if ((bool)row["same_bits"]) { Console.WriteLine(JsonSerializer.Serialize(row)); Console.Out.Flush(); return; }
                }
            }
            if (op.Name.Contains("_lib")) {
                string twin = op.Name.Replace("lib", "chk");
                if (Kept.TryGetValue(twin, out DMesh3 other)) {
                    row["same_as"] = twin; row["same_bits"] = SameBits(a.Mesh, other, 1);
                    Console.WriteLine(JsonSerializer.Serialize(row)); Console.Out.Flush(); return;
                }
            }
            sw.Restart();
            row["crossings"] = MeshRepairMetrics.SelfIntersections(a.Mesh); row["crossings_input"] = InputCrossings(input);
            var faults = Judge(input, a.Mesh, op.Limit(input), op.VolumeRule, row);
            if (SideChanged(input, a.Mesh)) faults.Add("side");
            row["faults"] = faults;
            row["verdict"] = faults.Count == 0 ? "good" : a.Flag != "" ? "flagged" : "silent_wrong";
            if (a.Mesh.TriangleCount > 0 && !faults.Contains("not_finite")) Measures(input, a.Mesh, op.Longer * s.H, row);
            row["judge_s"] = Math.Round(sw.Elapsed.TotalSeconds, 3);
        } catch (Exception e) {
            string msg = e.GetType().Name + ": " + e.Message.Split('\n')[0];
            row["verdict"] = "exception"; row["error"] = msg.Length > 200 ? msg.Substring(0, 200) : msg;
        }
        Console.WriteLine(JsonSerializer.Serialize(row, new JsonSerializerOptions { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals }));
        Console.Out.Flush();
    }

    /// <summary> did a part move into or out of a closed one? By winding numbers of up to 50 vertices; parts matched as in Judge </summary>
    static bool SideChanged(DMesh3 input, DMesh3 res)
    {
        DMesh3[] a = MeshConnectedComponents.Separate(input), b = MeshConnectedComponents.Separate(res);
        if (a.Length != b.Length || a.Length < 2) return false;      // (another number of parts is its own fault)
        (Vector3d, double) Key(DMesh3 m) => (m.GetBounds().Center, m.GetBounds().DiagonalLength);
        var left = b.ToList(); var match = new DMesh3[a.Length];
        foreach (int i in Enumerable.Range(0, a.Length).OrderByDescending(i => a[i].GetBounds().DiagonalLength)) {
            var (c, d) = Key(a[i]);
            match[i] = left.OrderBy(q => c.Distance(Key(q).Item1) + Math.Abs(d - Key(q).Item2)).First();
            left.Remove(match[i]);
        }
        int State(DMeshAABBTree3 tree, AxisAlignedBox3d box, DMesh3 part) {
            int n = 0, inside = 0, step = Math.Max(1, part.VertexCount / 50), k = 0;
            foreach (int v in part.VertexIndices()) {
                if (k++ % step != 0) continue;
                Vector3d p = part.GetVertex(v); ++n;
                if (box.Contains(p) && Math.Abs(tree.WindingNumber(p)) > 0.5) ++inside;
            }
            return inside == 0 ? 0 : inside == n ? 1 : 2;
        }
        for (int i = 0; i < a.Length; ++i) {
            if (!a[i].IsClosed() || !match[i].IsClosed()) continue;
            DMeshAABBTree3 ta = null, tb = null;
            AxisAlignedBox3d ba = a[i].GetBounds(), bb = match[i].GetBounds();
            for (int j = 0; j < a.Length; ++j) {
                if (j == i || (!ba.Intersects(a[j].GetBounds()) && !bb.Intersects(match[j].GetBounds()))) continue;
                ta = ta ?? new DMeshAABBTree3(a[i], true); tb = tb ?? new DMeshAABBTree3(match[i], true);
                int was = State(ta, ba, a[j]);
                if (was != 2 && State(tb, bb, match[j]) != was) return true;
            }
        }
        return false;
    }

    static bool SameBits(DMesh3 a, DMesh3 b, double factor)
    {
        if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount || a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) return false;
        foreach (int v in a.VertexIndices()) {
            if (!b.IsVertex(v)) return false;
            Vector3d p = a.GetVertex(v) * factor, q = b.GetVertex(v);
            if (p.x != q.x || p.y != q.y || p.z != q.z) return false;
        }
        foreach (int t in a.TriangleIndices()) {
            if (!b.IsTriangle(t)) return false;
            Index3i x = a.GetTriangle(t), y = b.GetTriangle(t);
            if (x.a != y.a || x.b != y.b || x.c != y.c) return false;
        }
        return true;
    }

    // ---- judge ----

    static List<string> Judge(DMesh3 input, DMesh3 res, double limit, bool volumeRule, Dictionary<string, object> row)
    {
        var f = new List<string>();
        if (res.TriangleCount == 0) { f.Add("empty"); return f; }
        foreach (int v in res.VertexIndices()) {
            Vector3d p = res.GetVertex(v);
            if (!double.IsFinite(p.x) || !double.IsFinite(p.y) || !double.IsFinite(p.z)) { f.Add("not_finite"); return f; }
        }
        var c = res.IsCompact ? res : new DMesh3(res, true);
        bool open = !input.IsClosed();
        var found = MeshRobustRepair.FindDefects(c);     // self-intersections included; a closed input must stay closed
        if (open) found &= ~MeshRobustRepair.Defects.NotClosed;
        string nc = MeshRobustRepair.DescribeDefects(found);
        if (nc != "") f.Add("not_clean:" + (nc.Length > 60 ? nc.Substring(0, 60) : nc));
        MeshTopologySummary ti = MeshTopologySummary.Compute(input), tr = MeshTopologySummary.Compute(c);
        if (ti.Components != tr.Components) f.Add($"parts:{ti.Components}->{tr.Components}");
        if (ti.Genus != tr.Genus) f.Add($"genus:{ti.Genus}->{tr.Genus}");
        if (ti.BoundaryLoops != tr.BoundaryLoops) f.Add($"borders:{ti.BoundaryLoops}->{tr.BoundaryLoops}");
        List<(Vector3d center, double size, double volume, double area, bool closed)> pi = Parts(input), pr = Parts(c);
        if (pi.Count == pr.Count) {
            var left = new List<(Vector3d center, double size, double volume, double area, bool closed)>(pr);
            double worst = 0, worstArea = 0;
            foreach (var p in pi.OrderByDescending(p => Math.Abs(p.volume))) {
                int best = 0;
                for (int k = 1; k < left.Count; ++k)
                    if (Apart(p, left[k]) < Apart(p, left[best])) best = k;     // by centre AND size: nested parts share the centre
                var q = left[best]; left.RemoveAt(best);
                if (p.closed && p.volume != 0 && Math.Sign(p.volume) != Math.Sign(q.volume)) { if (!f.Contains("inside_out")) f.Add("inside_out"); }
                if (p.closed && p.volume != 0) worst = Math.Max(worst, Math.Abs(q.volume / p.volume - 1));
                if (!p.closed && p.area != 0) worstArea = Math.Max(worstArea, Math.Abs(q.area / p.area - 1));
            }
            row["worst_part_volume_change"] = Math.Round(worst, 4);
            row["worst_open_part_area_change"] = Math.Round(worstArea, 4);
            if (volumeRule && worst > 0.25) f.Add("volume");
            if (volumeRule && worstArea > 0.25) f.Add("area");
        }
        double diag = input.GetBounds().DiagonalLength;
        if (open) {
            double border = BorderDistance(input, c) / diag;
            row["border_over_diag"] = border;
            if (limit > 0 && !(border <= BorderLimit)) f.Add("border");
        }
        var sw = Stopwatch.StartNew();
        var hd = new MeshHausdorffDistance(input, c) { Tolerance = limit > 0 ? 0.01 * limit : 0.0005 * diag, CancelF = () => sw.Elapsed.TotalSeconds > 300 };
        hd.Compute();
        row["distance_lower_over_diag"] = hd.LowerBound / diag; row["distance_upper_over_diag"] = hd.UpperBound / diag;
        if (limit > 0) {
            row["limit_over_diag"] = limit / diag;
            if (hd.LowerBound > limit * (1 + 1e-9)) f.Add("distance");
            else if (!(hd.UpperBound <= limit * 1.02)) f.Add("distance_undecided");
        }
        return f;
    }

    static double Apart((Vector3d center, double size, double volume, double area, bool closed) a, (Vector3d center, double size, double volume, double area, bool closed) b) =>
        a.center.Distance(b.center) + Math.Abs(a.size - b.size);

    /// <summary> per connected part: bounding box centre, box diagonal, signed volume, area, closed </summary>
    static List<(Vector3d, double, double, double, bool)> Parts(DMesh3 m)
    {
        var cc = new MeshConnectedComponents(m);
        cc.FindConnectedT();
        var list = new List<(Vector3d, double, double, double, bool)>();
        foreach (var comp in cc.Components) {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in comp.Indices) { Index3i tv = m.GetTriangle(t); box.Contain(m.GetVertex(tv.a)); box.Contain(m.GetVertex(tv.b)); box.Contain(m.GetVertex(tv.c)); }
            Vector3d o = box.Center; double vol = 0, area = 0; bool closed = true;
            foreach (int t in comp.Indices) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a) - o, b = m.GetVertex(tv.b) - o, d = m.GetVertex(tv.c) - o;
                vol += a.Dot(b.Cross(d)) / 6;
                area += 0.5 * (b - a).Cross(d - a).Length;
                Index3i te = m.GetTriEdges(t);
                if (m.IsBoundaryEdge(te.a) || m.IsBoundaryEdge(te.b) || m.IsBoundaryEdge(te.c)) closed = false;
            }
            list.Add((o, box.DiagonalLength, vol, area, closed));
        }
        return list;
    }

    /// <summary> the two-sided distance of the border edges, sampled at vertices and edge midpoints </summary>
    static double BorderDistance(DMesh3 a, DMesh3 b)
    {
        double worst = 0;
        foreach (var (from, to) in new[] { (a, b), (b, a) }) {
            var segments = new List<Segment3d>();
            foreach (int e in to.BoundaryEdgeIndices()) { Index2i ev = to.GetEdgeV(e); segments.Add(new Segment3d(to.GetVertex(ev.a), to.GetVertex(ev.b))); }
            var samples = new List<Vector3d>();
            foreach (int e in from.BoundaryEdgeIndices()) {
                Index2i ev = from.GetEdgeV(e);
                Vector3d p = from.GetVertex(ev.a), q = from.GetVertex(ev.b);
                samples.Add(p); samples.Add(q); samples.Add(0.5 * (p + q));
            }
            if (samples.Count == 0) continue;
            if (segments.Count == 0) return double.PositiveInfinity;
            // segments sorted by their lower x: a sample only looks at those that can be nearer than the best so far
            var sorted = segments.OrderBy(g => Math.Min(g.P0.x, g.P1.x)).ToArray();
            var lows = sorted.Select(g => Math.Min(g.P0.x, g.P1.x)).ToArray();
            double longest = sorted.Max(g => Math.Abs(g.P0.x - g.P1.x));
            foreach (var p in samples) {
                int at = Array.BinarySearch(lows, p.x);
                if (at < 0) at = ~at;
                double best = double.MaxValue;
                for (int i = at; i < sorted.Length && (lows[i] - p.x) * (lows[i] - p.x) < best; ++i) best = Math.Min(best, sorted[i].DistanceSquared(p));
                for (int i = at - 1; i >= 0 && (p.x - lows[i] - longest <= 0 || (p.x - lows[i] - longest) * (p.x - lows[i] - longest) < best); --i) best = Math.Min(best, sorted[i].DistanceSquared(p));
                worst = Math.Max(worst, Math.Sqrt(best));
            }
        }
        return worst;
    }

    // ---- canary ----

    static DMesh3 TwoBalls()
    {
        var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 17 };
        DMesh3 a = g.Generate().MakeDMesh();
        DMesh3 b = new DMesh3(a);
        foreach (int v in b.VertexIndices()) b.SetVertex(v, b.GetVertex(v) * 0.5 + new Vector3d(3, 0, 0));
        MeshEditor.Append(a, b);
        return a.IsCompact ? a : new DMesh3(a, true);
    }

    static DMesh3 Torus()
    {
        const int n = 24, k = 12;
        var m = new DMesh3();
        for (int i = 0; i < n; ++i) for (int j = 0; j < k; ++j) {
            double a = 2 * Math.PI * i / n, b = 2 * Math.PI * j / k, r = 1 + 0.3 * Math.Cos(b);
            m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0.3 * Math.Sin(b)));
        }
        for (int i = 0; i < n; ++i) for (int j = 0; j < k; ++j) {
            int a = i * k + j, b = (i + 1) % n * k + j, c = (i + 1) % n * k + (j + 1) % k, d = i * k + (j + 1) % k;
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
        }
        return m;
    }

    static int Canary()
    {
        DMesh3 m = TwoBalls();
        var bad = new List<string>();
        if (MeshRobustRepair.NotCleanReason(m) != "") bad.Add("canary input not clean: " + MeshRobustRepair.NotCleanReason(m));
        foreach (var op in Ops) {
            var o = op.Apply(m, ScaleOf(m));
            var f = Judge(m, o.Mesh, op.Limit(m), op.VolumeRule, new Dictionary<string, object>());
            if (f.Count > 0) bad.Add(op.Name + " on the good case: " + string.Join(",", f));
        }
        double limit = ScaleOf(m).Dev;
        var hole = new DMesh3(m); hole.RemoveTriangle(hole.TriangleIndices().First());
        var lost = new DMesh3(m);
        foreach (int t in lost.TriangleIndices().ToList()) if (lost.GetTriCentroid(t).x > 2) lost.RemoveTriangle(t);
        var moved = new DMesh3(m); int vid = moved.VertexIndices().First();
        moved.SetVertex(vid, moved.GetVertex(vid) * (1 + 3 * limit));
        var crossed = new DMesh3(m);     // the small ball pushed into the large one
        foreach (int v in crossed.VertexIndices().ToList()) if (crossed.GetVertex(v).x > 2) crossed.SetVertex(v, crossed.GetVertex(v) - new Vector3d(1.9, 0, 0));
        foreach (var (name, fault, want) in new[] { ("crossing", crossed, "not_clean:self-intersections"), ("hole", hole, "not_clean"), ("lost part", lost, "parts"), ("moved vertex", moved, "distance") }) {
            var f = Judge(m, fault, limit, true, new Dictionary<string, object>());
            if (!f.Any(x => x.StartsWith(want))) bad.Add(name + " not rejected: " + string.Join(",", f));
        }
        {   // the measures see a known distance: two spheres 0.01 apart
            var one = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 40 }.Generate().MakeDMesh();
            var two = new DMesh3(one);
            foreach (int v in two.VertexIndices()) two.SetVertex(v, two.GetVertex(v) * 1.01);
            var row = new Dictionary<string, object>();
            Measures(one, two, 0.1, row);
            double d = one.GetBounds().DiagonalLength, mr = (double)row["max_mr"] * d, rm = (double)row["max_rm"] * d;
            if (!(Math.Abs(mr - 0.01) < 0.001 && Math.Abs(rm - 0.01) < 0.001)) bad.Add($"measured distance of the spheres: {mr} {rm}");
        }
        {   // the reference tools give a known result on a sphere (and a spike is refused like any surface too far away)
            var globe = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 40 }.Generate().MakeDMesh();
            string mo = Environment.GetEnvironmentVariable("RR_MESHOPT"), pmp = Environment.GetEnvironmentVariable("RR_PMP");
            var runs = new List<(string Name, string Driver, string Mode, double Value, int Low, int High)>();
            int n = globe.TriangleCount;
            if (!string.IsNullOrEmpty(mo)) runs.Add(("meshoptimizer", mo, "simplify", 0.5, n * 48 / 100, n * 52 / 100));
            if (!string.IsNullOrEmpty(pmp)) { runs.Add(("pmp", pmp, "remesh", 0.1, 1000, 8000)); runs.Add(("pmp features", pmp, "remesh_features", 0.1, 1000, 8000)); }
            foreach (var r in runs) {
                var o = Reference(r.Driver, globe, r.Mode, r.Value, null);
                var f = o.Mesh.TriangleCount < r.Low || o.Mesh.TriangleCount > r.High ? new List<string> { "count " + o.Mesh.TriangleCount }
                    : Judge(globe, o.Mesh, 0.02, false, new Dictionary<string, object>());
                if (f.Count > 0) bad.Add(r.Name + " on the sphere: " + o.Status + " " + string.Join(",", f));
            }
            var spike = new DMesh3(globe); int at = spike.VertexIndices().First();
            spike.SetVertex(at, spike.GetVertex(at) * 1.3);
            if (!Judge(globe, spike, 0.02, false, new Dictionary<string, object>()).Any(x => x.StartsWith("distance"))) bad.Add("spike not rejected");
        }
        // parts with one centre (a ball inside a ball), listed the other way round in the copy
        var sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 9 }.Generate().MakeDMesh();
        var small = new DMesh3(sphere);
        foreach (int v in small.VertexIndices()) small.SetVertex(v, small.GetVertex(v) * 0.5);
        DMesh3 nest = new DMesh3(sphere), swapped = new DMesh3(small);
        MeshEditor.Append(nest, small); MeshEditor.Append(swapped, sphere);
        var same = Judge(nest, swapped, 0, true, new Dictionary<string, object>());
        if (same.Count > 0) bad.Add("nested parts in another order: " + string.Join(",", same));
        var turned = new DMesh3(m);     // the small ball inside out
        foreach (int t in turned.TriangleIndices().ToList()) if (turned.GetTriCentroid(t).x > 2) turned.ReverseTriOrientation(t);
        var shrunk = new DMesh3(m);     // the small ball at 0.8 of its size: half its volume
        foreach (int v in shrunk.VertexIndices().ToList()) { var p = shrunk.GetVertex(v); if (p.x > 2) shrunk.SetVertex(v, new Vector3d(3, 0, 0) + 0.8 * (p - new Vector3d(3, 0, 0))); }
        var torus = Torus();
        var ball = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 9 }.Generate().MakeDMesh();
        foreach (var (name, input, fault, want) in new[] { ("inside out", m, turned, "inside_out"), ("shrunk part", m, shrunk, "volume"), ("handle", ball, torus, "genus") }) {
            var f = Judge(input, fault, 0, true, new Dictionary<string, object>());
            if (!f.Any(x => x.StartsWith(want) || name == "inside out" && x.Contains("inside-out"))) bad.Add(name + " not rejected: " + string.Join(",", f));
        }
        // open meshes: a disc-like cap of a ball; good when unchanged or reduced, bad when the border is cut back or a second hole appears
        var cap = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 17 }.Generate().MakeDMesh();
        foreach (int t in cap.TriangleIndices().ToList()) if (cap.GetTriCentroid(t).z > 0.5) cap.RemoveTriangle(t);
        cap = new DMesh3(cap, true);
        foreach (var op in Ops) {
            var o = op.Apply(cap, ScaleOf(cap));
            var f = Judge(cap, o.Mesh, op.Limit(cap), op.VolumeRule, new Dictionary<string, object>());
            if (f.Count > 0) bad.Add(op.Name + " on the open case: " + string.Join(",", f));
        }
        var cut = new DMesh3(cap);     // the triangles along the border removed
        foreach (int t in cut.TriangleIndices().ToList()) { var tv = cap.GetTriangle(t); if (cap.IsBoundaryVertex(tv.a) || cap.IsBoundaryVertex(tv.b) || cap.IsBoundaryVertex(tv.c)) cut.RemoveTriangle(t); }
        var holed = new DMesh3(cap);
        foreach (int t in holed.TriangleIndices()) if (!holed.GetTriEdges(t).array.Any(holed.IsBoundaryEdge) && holed.GetTriCentroid(t).z < -0.9) { holed.RemoveTriangle(t); break; }
        foreach (var (name, fault, want) in new[] { ("cut back border", cut, "border"), ("new hole", holed, "borders") }) {
            var f = Judge(cap, fault, 0.05, true, new Dictionary<string, object>());
            if (!f.Any(x => x == want || x.StartsWith(want + ":"))) bad.Add(name + " not rejected: " + string.Join(",", f));
        }
        var outer = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 9 }.Generate().MakeDMesh();
        DMesh3 held = new DMesh3(outer), gone = new DMesh3(outer), tiny = new DMesh3(outer), away = new DMesh3(outer);
        foreach (int v in tiny.VertexIndices()) tiny.SetVertex(v, tiny.GetVertex(v) * 0.05 + new Vector3d(0.7, 0, 0));
        foreach (int v in away.VertexIndices()) away.SetVertex(v, away.GetVertex(v) * 0.05 + new Vector3d(1.3, 0, 0));
        MeshEditor.Append(held, tiny); MeshEditor.Append(gone, away);
        if (SideChanged(held, held)) bad.Add("side change on a copy");
        if (!SideChanged(held, gone)) bad.Add("part moved outside not seen");
        if (!SameBits(m, new DMesh3(m), 1)) bad.Add("SameBits false on a copy");
        if (SameBits(m, moved, 1)) bad.Add("SameBits true on a changed mesh");
        Console.WriteLine(bad.Count == 0 ? "canary ok" : "CANARY WRONG: " + string.Join(" | ", bad));
        return bad.Count == 0 ? 0 : 1;
    }
}
