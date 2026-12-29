// RUN BRANCH ONLY: open borders of the Remesher, KeepOpenBorders off and on (#4590, registration in comment 8166801821).
//   screen <mesh>   -> "clean closed|open <tris>" or "no <why>"        run <mesh> <id> -> one JSON row per arm        canary
//   pictures <mesh> <out.json> -> outlines of the border before and after (own machine only)
using System; using System.Collections.Generic; using System.Diagnostics; using System.Globalization; using System.Linq; using System.Text.Json; using g3; using gs;

static class Program
{
    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (args[0] == "canary") return Canary();
        DMesh3 m = Load(args[1]);
        if (args[0] == "screen") {
            int lo = int.Parse(Environment.GetEnvironmentVariable("RR_MIN_TRIS") ?? "500"), hi = int.Parse(Environment.GetEnvironmentVariable("RR_MAX_TRIS") ?? "150000");
            if (m == null) Console.WriteLine("no load-failed");
            else if (m.TriangleCount < lo) Console.WriteLine("no too-small");
            else if (m.TriangleCount > hi) Console.WriteLine("no too-large");
            else {
                var d = MeshRobustRepair.FindDefects(m);
                int open = m.BoundaryEdgeIndices().Count();
                if (d == MeshRobustRepair.Defects.None) Console.WriteLine("clean closed " + m.TriangleCount);
                else if ((d & ~MeshRobustRepair.Defects.SelfIntersections) == MeshRobustRepair.Defects.NotClosed) Console.WriteLine(open >= 12 ? "clean open " + m.TriangleCount : "no few-border-edges");
                else Console.WriteLine("no " + MeshRobustRepair.DescribeDefects(d));
            }
            return 0;
        }
        if (m == null) return 1;
        Run(m, args[2]);
        return 0;
    }

    static DMesh3 Load(string file)
    {
        try {
            var builder = new DMesh3Builder();
            if (StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder).code != IOCode.Ok || builder.Meshes.Count == 0) return null;
            DMesh3 a = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
            if (Environment.GetEnvironmentVariable("G3_WELD") == "1") new MergeCoincidentEdges(a).Apply();
            return a.IsCompact ? a : new DMesh3(a, true);
        } catch (Exception) { return null; }
    }

    static double MeanEdge(DMesh3 m) => m.EdgeIndices().Average(e => Length(m, e));
    static double Length(DMesh3 m, int e) { Index2i v = m.GetEdgeV(e); return m.GetVertex(v.a).Distance(m.GetVertex(v.b)); }
    static double Area(DMesh3 m) => m.TriangleIndices().Sum(t => m.GetTriArea(t));

    static DMesh3 Apply(string op, bool keep, DMesh3 input, double h, out string status, out double seconds)
    {
        var m = new DMesh3(input);
        status = "";
        var sw = Stopwatch.StartNew();
        Remesher make(DMesh3 x) {
            var r = new Remesher(x) { KeepOpenBorders = keep };
            if (op == "held") { r.SetProjectionTarget(MeshProjectionTarget.Auto(input)); MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30); }
            if (op == "fixed") MeshConstraintUtil.FixAllBoundaryEdges(r);     // (what is lost inside, whatever the border does)
            r.SetTargetEdgeLength(h);
            return r;
        }
        void passes(Remesher r) { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); }
        if (op == "guarded") status = GuardedRemesh.Run(m, make, passes).ToString();
        else if (op == "pro") {
            var r = new RemesherPro(m) { KeepOpenBorders = keep };
            r.SetTargetEdgeLength(h);
            r.FastestRemesh();
        } else if (op == "region") {        // half of the triangles, cut across the longest side of the box
            AxisAlignedBox3d box = input.GetBounds();
            int axis = box.Width >= box.Height && box.Width >= box.Depth ? 0 : box.Height >= box.Depth ? 1 : 2;
            var at = input.TriangleIndices().Select(t => input.GetTriCentroid(t)[axis]).OrderBy(x => x).ToArray();
            double middle = at[at.Length / 2];
            var r = new RegionRemesher(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t)[axis] < middle).ToArray()) { KeepOpenBorders = keep };
            r.SetTargetEdgeLength(h);
            passes(r);
            status = r.BackPropropagate() ? "" : "NotPutBack";
        } else passes(make(m));
        seconds = sw.Elapsed.TotalSeconds;
        return m;
    }

    static void Run(DMesh3 input, string id)
    {
        double h = Math.Max(MeanEdge(input), input.GetBounds().DiagonalLength / 200);
        { DMesh3 warm = Sheet(20, 0.5); foreach (string op in new[] { "plain", "guarded", "pro", "region" }) foreach (bool k in new[] { false, true }) Apply(op, k, warm, 1.5, out _, out _); }
        bool closed = input.IsClosed();
        var (had, hadBorder) = Crossings(input);
        foreach (var (op, how, factor) in new[] { ("plain1", "plain", 1.0), ("plain2", "plain", 2.0), ("guarded1", "guarded", 1.0), ("pro1", "pro", 1.0), ("region1", "region", 1.0), ("region2", "region", 2.0), ("held1", "held", 1.0), ("held2", "held", 2.0), ("fixed1", "fixed", 1.0), ("fixed2", "fixed", 2.0) }) {
            if ((how == "held" || how == "fixed") && closed) continue;
            Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["start"] = id, ["op"] = op })); Console.Out.Flush();
            var row = new Dictionary<string, object> { ["id"] = id, ["op"] = op, ["tris_in"] = input.TriangleCount, ["border_edges"] = input.BoundaryEdgeIndices().Count(), ["crossings_in"] = had, ["crossings_border_in"] = hadBorder };
            try {
                double t0 = 0, t1 = 0; string s0 = "", s1 = "";
                DMesh3 before = how == "held" || how == "fixed" ? null : Apply(how, false, input, factor * h, out s0, out t0), after = Apply(how, true, input, factor * h, out s1, out t1);
                // (the second time of each, in the other order: the first run of an arm is not always the slower one)
                if (before != null) { Apply(how, true, input, factor * h, out _, out double t3); Apply(how, false, input, factor * h, out _, out double t2); t0 = Math.Min(t0, t2); t1 = Math.Min(t1, t3); }
                if (closed) { row["same_bits"] = Same(before, after); row["old"] = new Dictionary<string, object> { ["s"] = Math.Round(t0, 4) }; row["new"] = new Dictionary<string, object> { ["s"] = Math.Round(t1, 4) }; }
                else {
                    if (before != null) row["old"] = Measure(input, before, factor * h, t0, s0);
                    row["new"] = Measure(input, after, factor * h, t1, s1);
                }
            } catch (Exception e) { row["error"] = e.GetType().Name; }
            Console.WriteLine(JsonSerializer.Serialize(row)); Console.Out.Flush();
        }
    }

    // pairs of triangles that cross or lie on each other: all, and those where both have a border edge (the border runs through another piece of border)
    static (int All, int Border) Crossings(DMesh3 m)
    {
        var pairs = MeshRepairMetrics.SelfIntersectionPairs(m);
        bool border(int t) { Index3i e = m.GetTriEdges(t); return m.IsBoundaryEdge(e.a) || m.IsBoundaryEdge(e.b) || m.IsBoundaryEdge(e.c); }
        return (pairs.Count, pairs.Count(p => border(p.a) && border(p.b)));
    }

    static bool Same(DMesh3 a, DMesh3 b)
    {
        if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount || a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) return false;
        foreach (int v in a.VertexIndices()) { if (!b.IsVertex(v)) return false; Vector3d p = a.GetVertex(v), q = b.GetVertex(v); if (p.x != q.x || p.y != q.y || p.z != q.z) return false; }
        foreach (int t in a.TriangleIndices()) { if (!b.IsTriangle(t)) return false; Index3i x = a.GetTriangle(t), y = b.GetTriangle(t); if (x.a != y.a || x.b != y.b || x.c != y.c) return false; }
        return true;
    }

    // (the samples are the middles of tenths, so a corner is seen from 0.05 beside it)
    // mean (by length) and largest distance from the border of a to that of b, sampled at every tenth of an edge length
    static (double Mean, double Max) BorderDistance(DMesh3 a, DMesh3 b, double h)
    {
        var target = b.BoundaryEdgeIndices().ToArray();
        if (target.Length == 0) return (double.NaN, double.NaN);
        // the border as thin triangles in a tree (a segment is a triangle with a doubled corner)
        var lines = new DMesh3();
        foreach (int e in target) { Index2i v = b.GetEdgeV(e); int p = lines.AppendVertex(b.GetVertex(v.a)), q = lines.AppendVertex(b.GetVertex(v.b)), r = lines.AppendVertex(b.GetVertex(v.b)); lines.AppendTriangle(p, q, r); }
        var tree = new DMeshAABBTree3(lines, true);
        double sum = 0, weight = 0, max = 0;
        foreach (int e in a.BoundaryEdgeIndices()) {
            Index2i v = a.GetEdgeV(e); Vector3d p = a.GetVertex(v.a), q = a.GetVertex(v.b);
            double len = p.Distance(q); int n = Math.Min(200, Math.Max(1, (int)Math.Ceiling(10 * len / h)));
            for (int i = 0; i < n; ++i) {
                Vector3d x = Vector3d.Lerp(p, q, (i + 0.5) / n);
                int t = tree.FindNearestTriangle(x);
                Index3i tv = lines.GetTriangle(t);
                double d = new Segment3d(lines.GetVertex(tv.a), lines.GetVertex(tv.b)).DistanceSquared(x);
                d = Math.Sqrt(d); max = Math.Max(max, d); sum += d * len / n; weight += len / n;
            }
        }
        return (sum / Math.Max(weight, 1e-300) / h, max / h);
    }

    static double[] Angles(DMesh3 m, bool border)
    {
        var list = new List<double>();
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            if ((m.IsBoundaryVertex(tv.a) || m.IsBoundaryVertex(tv.b) || m.IsBoundaryVertex(tv.c)) != border) continue;
            TriangleQualityStatistics.Measure(m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c), out double min, out double _, out double _, out double _, out double _);
            list.Add(double.IsNaN(min) ? 0 : min);
        }
        list.Sort();
        return list.ToArray();
    }

    static Dictionary<string, object> Measure(DMesh3 input, DMesh3 m, double h, double seconds, string status)
    {
        var row = new Dictionary<string, object> { ["s"] = Math.Round(seconds, 4), ["status"] = status, ["tris"] = m.TriangleCount, ["valid"] = m.CheckValidity(eFailMode: FailMode.ReturnOnly) };
        row["area"] = Math.Round(Area(m) / Area(input), 6);
        double B = input.BoundaryEdgeIndices().Sum(e => Length(input, e));
        row["border_len"] = Math.Round(m.BoundaryEdgeIndices().Sum(e => Length(m, e)) / B, 5);
        var (ab, abm) = BorderDistance(input, m, h); var (ba, bam) = BorderDistance(m, input, h);
        void put(string k, double x, int n = 5) { if (double.IsFinite(x)) row[k] = Math.Round(x, n); }
        put("d_old_new", ab); put("dmax_old_new", abm); put("d_new_old", ba); put("dmax_new_old", bam);
        foreach (bool border in new[] { true, false }) {
            double[] a = Angles(m, border); string p = border ? "b_" : "i_";
            row[p + "n"] = a.Length;
            if (a.Length > 0) { put(p + "med", a[a.Length / 2], 2); put(p + "p5", a[a.Length / 20], 2); put(p + "low", a.Count(x => x < 10) / (double)a.Length); }
        }
        var (all, atBorder) = Crossings(m);
        row["crossings"] = all; row["crossings_border"] = atBorder;
        return row;
    }

    static DMesh3 Sheet(int n, double wave)
    {
        var m = new DMesh3();
        for (int i = 0; i <= n; ++i) for (int j = 0; j <= n; ++j) m.AppendVertex(new Vector3d(i, j, wave * Math.Sin(0.4 * i) * Math.Cos(0.3 * j)));
        for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) { int a = i * (n + 1) + j, b = a + n + 1; m.AppendTriangle(a, b, b + 1); m.AppendTriangle(a, b + 1, a + 1); }
        return m;
    }

    static int Canary()
    {
        var bad = new List<string>();
        foreach (double wave in new[] { 0, 1.0 }) foreach (string op in new[] { "plain", "guarded", "pro", "region" }) {
            DMesh3 m = Sheet(24, wave);
            double a0 = Area(Apply(op, false, m, 2.5, out _, out _)) / Area(m), a1 = Area(Apply(op, true, m, 2.5, out _, out _)) / Area(m);
            Console.WriteLine($"{op} wave {wave}: {a0:F4} {a1:F4}");
            if (!(a0 < (op == "region" ? 0.97 : 0.95))) bad.Add($"{op} {wave}: the old rule keeps {a0}");
            if (!(a1 > 0.995 - 0.02 * wave && a1 < 1.005)) bad.Add($"{op} {wave}: the new rule keeps {a1}");
        }
        DMesh3 flat = Sheet(24, 0), moved = new DMesh3(flat);
        foreach (int v in moved.VertexIndices()) { Vector3d p = moved.GetVertex(v); moved.SetVertex(v, new Vector3d(12 + (p.x - 12) * 0.95, 12 + (p.y - 12) * 0.95, 0)); }
        var (mean, max) = BorderDistance(flat, moved, 1); var (back, _) = BorderDistance(moved, flat, 1);
        Console.WriteLine($"moved by 0.6: {mean:F4} {back:F4} largest {max:F4}");
        if (Math.Abs(back - 0.6) > 0.001 || Math.Abs(mean - 0.6) > 0.02 || Math.Abs(max - Math.Sqrt(0.55 * 0.55 + 0.6 * 0.6)) > 0.001) bad.Add("border distance");
        if (Same(flat, moved) || !Same(flat, new DMesh3(flat))) bad.Add("same bits");
        // two strips on one plane: apart, then crossing in the middle
        foreach (double angle in new[] { 0.0, 1.5 }) {
            var two = new DMesh3();
            for (int k = 0; k < 2; ++k) {
                Vector3d d = k == 0 || angle == 0 ? Vector3d.AxisX : Vector3d.AxisY, side = d.x == 1 ? Vector3d.AxisY : Vector3d.AxisX, at = angle == 0 ? 5 * k * Vector3d.AxisY : Vector3d.Zero;
                int a = two.AppendVertex(at - 5 * d - side), b = two.AppendVertex(at + 5 * d - side), c = two.AppendVertex(at + 5 * d + side), e = two.AppendVertex(at - 5 * d + side);
                two.AppendTriangle(a, b, c); two.AppendTriangle(a, c, e);
            }
            var (n, nb) = Crossings(two);
            Console.WriteLine($"strips {angle}: {n} {nb}");
            if (angle == 0 ? n != 0 : nb == 0 || nb != n) bad.Add("crossings of two strips");
        }
        Console.WriteLine(bad.Count == 0 ? "canary ok" : "canary WRONG: " + string.Join("; ", bad));
        return bad.Count == 0 ? 0 : 1;
    }
}
