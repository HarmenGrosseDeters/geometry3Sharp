// RUN BRANCH ONLY: RemesherPro and RegionRemesher with their old defaults and with those of the Remesher (#4607, registration in comment 8170023140).
//   screen <mesh>   -> "clean closed|open <tris>" or "no <why>"        run <mesh> <id> -> one JSON row per arm        canary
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

    static DMesh3 Apply(string op, bool rules, DMesh3 input, double h, out double seconds)
    {
        var m = new DMesh3(input);
        Remesher r;
        if (op.StartsWith("pro")) r = new RemesherPro(m);
        else if (op == "region") {        // half of the triangles, cut across the longest side of the box
            AxisAlignedBox3d box = input.GetBounds();
            int axis = box.Width >= box.Height && box.Width >= box.Depth ? 0 : box.Height >= box.Depth ? 1 : 2;
            var at = input.TriangleIndices().Select(t => input.GetTriCentroid(t)[axis]).OrderBy(x => x).ToArray();
            double middle = at[at.Length / 2];
            r = new RegionRemesher(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t)[axis] < middle).ToArray());
        } else r = new Remesher(m);
        if (!rules) r.SeparateSweeps = r.KeepNarrowGaps = false;      // the defaults of the two classes until now
        else if (!(r.SeparateSweeps && r.KeepNarrowGaps)) throw new Exception("the library does not have the new defaults");
        r.SetTargetEdgeLength(h);
        if (op == "proheld") { r.SetProjectionTarget(MeshProjectionTarget.Auto(input)); MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30); }
        var sw = Stopwatch.StartNew();
        if (r is RemesherPro p) p.FastestRemesh(); else for (int k = 0; k < 7; ++k) r.BasicRemeshPass();
        if (r is RegionRemesher g && !g.BackPropropagate()) throw new Exception("not put back");
        seconds = sw.Elapsed.TotalSeconds;
        return m;
    }

    static void Run(DMesh3 input, string id)
    {
        double h = Math.Max(MeanEdge(input), input.GetBounds().DiagonalLength / 200);
        { DMesh3 warm = Sheet(20, 0.5); foreach (string op in new[] { "plain", "pro", "region" }) foreach (bool k in new[] { false, true }) Apply(op, k, warm, 1.5, out _); }
        bool closed = input.IsClosed();
        var (had, hadBorder) = Crossings(input);
        foreach (var (op, how, factor) in new[] { ("pro1", "pro", 1.0), ("pro2", "pro", 2.0), ("region1", "region", 1.0), ("plain1", "plain", 1.0), ("proheld1", "proheld", 1.0) }) {
            Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["start"] = id, ["op"] = op })); Console.Out.Flush();
            var row = new Dictionary<string, object> { ["id"] = id, ["op"] = op, ["tris_in"] = input.TriangleCount, ["crossings_in"] = had, ["low_in"] = Low(input) };
            try {
                bool both = how == "pro" || how == "region";
                double t0 = 0;
                DMesh3 before = both ? Apply(how, false, input, factor * h, out t0) : null, after = Apply(how, true, input, factor * h, out double t1);
                if (both) { Apply(how, true, input, factor * h, out double t3); Apply(how, false, input, factor * h, out double t2); t0 = Math.Min(t0, t2); t1 = Math.Min(t1, t3); row["old"] = Measure(input, before, factor * h, t0, closed); }
                row["new"] = Measure(input, after, factor * h, t1, closed);
            } catch (Exception e) { row["error"] = e.GetType().Name + " " + e.Message; }
            Console.WriteLine(JsonSerializer.Serialize(row)); Console.Out.Flush();
        }
    }

    static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
    static double Low(DMesh3 m) { double[] a = Angles(m, false).Concat(Angles(m, true)).ToArray(); return a.Length == 0 ? 0 : Math.Round(a.Count(x => x < 10) / (double)a.Length, 5); }

    // mean distance (by area) from the triangles of a to b, in edge lengths
    static double Distance(DMesh3 a, DMesh3 b, double h)
    {
        if (b.TriangleCount == 0) return 1e9;
        var tree = new DMeshAABBTree3(b, true); double sum = 0, w = 0; int step = Math.Max(1, a.TriangleCount / 20000), k = 0;
        foreach (int t in a.TriangleIndices()) {
            if (k++ % step != 0) continue;
            Vector3d c = a.GetTriCentroid(t); double A = a.GetTriArea(t);
            sum += A * Math.Sqrt(MeshQueries.TriDistanceSqr(b, tree.FindNearestTriangle(c), c)); w += A;
        }
        return Math.Round(sum / Math.Max(w, 1e-300) / h, 5);
    }

    static Dictionary<string, object> Measure(DMesh3 input, DMesh3 m, double h, double seconds, bool closed)
    {
        var row = new Dictionary<string, object> { ["s"] = Math.Round(seconds, 4), ["tris"] = m.TriangleCount, ["valid"] = m.CheckValidity(eFailMode: FailMode.ReturnOnly), ["area"] = Math.Round(Area(m) / Area(input), 6) };
        if (closed) { double v = Volume(m) / Volume(input); if (double.IsFinite(v)) row["volume"] = Math.Round(v, 6); }
        row["d_in_out"] = Distance(input, m, h); row["d_out_in"] = Distance(m, input, h); row["low"] = Low(m);
        row["short"] = Math.Round(m.EdgeIndices().Count(e => Length(m, e) < 0.5 * h) / (double)Math.Max(1, m.EdgeCount), 5);
        var (all, border) = Crossings(m); row["crossings"] = all; row["crossings_border"] = border;
        return row;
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

    // pairs of triangles that cross or lie on each other: all, and those where both have a border edge (the border runs through another piece of border)
    static (int All, int Border) Crossings(DMesh3 m)
    {
        var pairs = MeshRepairMetrics.SelfIntersectionPairs(m);
        bool border(int t) { Index3i e = m.GetTriEdges(t); return m.IsBoundaryEdge(e.a) || m.IsBoundaryEdge(e.b) || m.IsBoundaryEdge(e.c); }
        return (pairs.Count, pairs.Count(p => border(p.a) && border(p.b)));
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
        DMesh3 wavy = Sheet(24, 3.0), plate = GridBox3Generator(new Vector3d(24, 24, 2));
        double a0 = 1 - Area(Apply("pro", false, wavy, 2.5, out _)) / Area(wavy), a1 = 1 - Area(Apply("pro", true, wavy, 2.5, out _)) / Area(wavy);
        double v0 = 1 - Volume(Apply("pro", false, plate, 1, out _)) / Volume(plate), v1 = 1 - Volume(Apply("pro", true, plate, 1, out _)) / Volume(plate);
        Console.WriteLine($"lost: sheet {a0:F4} {a1:F4} plate {v0:F4} {v1:F4}");
        if (!(a0 > 0.05 && a1 < a0 / 2)) bad.Add("sheet"); if (!(v0 > 0.05 && v1 < v0 / 2)) bad.Add("plate");
        if (Distance(wavy, wavy, 1) > 1e-9) bad.Add("distance");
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

    static DMesh3 GridBox3Generator(Vector3d size)
    {
        var g = new g3.GridBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * size), EdgeVertices = 24, NoSharedVertices = false };
        return g.Generate().MakeDMesh();
    }
}
