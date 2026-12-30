// Reducer.PatchMode against one core (#2229). One model per process, numbers only.
//   canary | speed <mesh> <id> | memory <mesh> <id> <off|on> <ratio> | quality <mesh> <id> <orders> [<meshopt tool> <folder>]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Globalization;
using g3;
using gs;

static class Program
{
    static readonly double[] Ratios = { 0.5, 0.25, 0.1 };

    static DMesh3 Load(string file)
    {
        var b = new DMesh3Builder();
        StandardMeshReader.ReadFile(file, ReadOptions.Defaults, b);
        DMesh3 a = b.Meshes[0];
        for (int i = 1; i < b.Meshes.Count; ++i) MeshEditor.Append(a, b.Meshes[i]);
        new MergeCoincidentEdges(a).Apply();
        DMesh3 r = DMesh3.WithoutNormals();
        var map = new Dictionary<int, int>();
        foreach (int t in a.TriangleIndices()) {
            Index3i tv = a.GetTriangle(t);
            for (int j = 0; j < 3; ++j) if (!map.ContainsKey(tv[j])) map[tv[j]] = r.AppendVertex(a.GetVertex(tv[j]));
            r.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
        }
        return r;
    }

    static DMesh3 Shuffled(DMesh3 m, int seed)
    {
        if (seed == 0) return new DMesh3(m);
        var r = new Random(seed);
        int[] v = m.VertexIndices().ToArray(), t = m.TriangleIndices().ToArray();
        r.Shuffle(v); r.Shuffle(t);
        DMesh3 n = DMesh3.WithoutNormals();
        var map = new int[m.MaxVertexID];
        // (another order alone changes little on one core, so it would look free of noise: every vertex also moves by up to a thousandth of the mean edge)
        double move = 1e-3 * m.EdgeIndices().Average(e => { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); });
        foreach (int x in v) map[x] = n.AppendVertex(m.GetVertex(x) + move * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
        foreach (int x in t) { Index3i c = m.GetTriangle(x); int k = r.Next(3); n.AppendTriangle(map[c[k]], map[c[(k + 1) % 3]], map[c[(k + 2) % 3]]); }
        return n;
    }

    static ulong Hash(DMesh3 m)
    {
        ulong h = 1469598103934665603;
        void add(long x) { h = (h ^ (ulong)x) * 1099511628211; }
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); add(v); for (int j = 0; j < 3; ++j) add(BitConverter.DoubleToInt64Bits(p[j])); }
        foreach (int t in m.TriangleIndices()) { Index3i c = m.GetTriangle(t); add(t); add(c.a); add(c.b); add(c.c); }
        return h;
    }

    static double Share = 1.0 / 16; static bool CountsRefused;
    static double Reduce(DMesh3 c, int count, bool on, out Reducer r, bool guard = false, bool check = false)
    {
        GC.Collect(); GC.WaitForPendingFinalizers();
        var s = Stopwatch.StartNew();
        r = new Reducer(c) { PatchMode = !on ? ReducerPatchMode.Off : check ? ReducerPatchMode.Automatic : ReducerPatchMode.On, CheckSelfIntersections = check, PreventSelfIntersections = guard };
        if (on) { r.PatchErrorShare = Share; r.PatchCountsRefused = CountsRefused; }
        if (on && !check) r.BorderPositions = new List<Vector3d>();
        r.ReduceToTriangleCount(count);
        return s.Elapsed.TotalSeconds;
    }

    static void Warm()
    {
        DMesh3 w = new Sphere3Generator_NormalizedCube { EdgeVertices = 70 }.Generate().MakeDMesh();
        for (int i = 0; i < 12; ++i) foreach (bool on in new[] { false, true }) Reduce(new DMesh3(w), w.TriangleCount / (2 + 4 * (i % 3)), on, out _, i % 6 == 5);
    }

    static string F(double x) => double.IsFinite(x) ? x.ToString("G5", CultureInfo.InvariantCulture) : "null";

    static void Speed(DMesh3 m, string id)
    {
        Warm();
        foreach (double q in Ratios)
            foreach (bool plain in new[] { false, true }) {              // plain: everything as a user gets it, Automatic, with the check for crossings
                if (plain && q != 0.25) continue;
                double[] best = { 1e9, 1e9 }; string status = ""; ulong hash = 0; int n = 0;
                for (int rep = 0; rep < (plain ? 2 : 3); ++rep)
                    for (int on = 0; on < 2; ++on) {
                        var c = new DMesh3(m);
                        best[on] = Math.Min(best[on], Reduce(c, (int)(m.TriangleCount * q), on == 1, out Reducer r, false, plain));
                        if (on == 1) { status = r.PatchStatus + r.PatchesNotUsedBecause; hash = Hash(c); n = c.TriangleCount; }
                    }
                Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"speed\",\"cores\":{Environment.ProcessorCount},\"tris\":{m.TriangleCount},\"ratio\":{F(q)},\"plain\":{(plain ? 1 : 0)},\"off_s\":{F(best[0])},\"on_s\":{F(best[1])},\"status\":\"{status}\",\"hash\":\"{hash:x}\",\"out\":{n}}}");
            }
    }

    static long Kilobytes(string key) { return long.Parse(new string(System.IO.File.ReadLines("/proc/self/status").First(l => l.StartsWith(key)).Where(char.IsDigit).ToArray())); }

    static void Memory(DMesh3 m, string id, bool on, double q)
    {
        // (the peak of loading would hide that of the reduction: it is set back first)
        for (int k = 0; k < 3; ++k) { GC.Collect(2, GCCollectionMode.Aggressive, true, true); GC.WaitForPendingFinalizers(); }
        System.IO.File.WriteAllText("/proc/self/clear_refs", "5");
        long before = Kilobytes("VmRSS") << 10;
        Reduce(m, (int)(m.TriangleCount * q), on, out _, false, true);
        long peak = Kilobytes("VmHWM") << 10;
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"memory\",\"mode\":\"{(on ? "on" : "off")}\",\"ratio\":{F(q)},\"before_mb\":{before >> 20},\"peak_mb\":{peak >> 20}}}");
    }

    struct Q { public double Largest, Mean, Angle, P01, BorderAngle, BorderDistance, BorderTriangles; public int Triangles, Crossings; public string Defects; }

    // the exact largest distance both ways, within 2 % (random samples miss the farthest point of a large mesh)
    static double Farthest(DMesh3 a, DMeshAABBTree3 ta, DMesh3 b, DMeshAABBTree3 tb)
    {
        double some = Math.Max(FromPoints(a, tb), FromPoints(b, ta));
        if (some < 1e-9 * a.GetBounds().DiagonalLength) return some;        // (the flat box of the canary: large flat triangles over small ones never meet a tolerance near 0)
        var h = new MeshHausdorffDistance(a, b) { SpatialA = ta, SpatialB = tb, PatchBound = true, Tolerance = Math.Max(0.02 * some, 1e-6 * a.GetBounds().DiagonalLength) };
        return h.Compute() && h.Converged ? Math.Max(some, h.LowerBound) : double.NaN;
    }
    static double FromPoints(DMesh3 a, DMeshAABBTree3 to)
    {
        Vector3d[] p = a.VertexIndices().Select(a.GetVertex).Concat(a.TriangleIndices().Select(a.GetTriCentroid)).ToArray();
        double[] d = new double[p.Length];
        Parallel.For(0, p.Length, i => d[i] = MeshQueries.TriangleDistance(to.Mesh, to.FindNearestTriangle(p[i]), p[i]).GetSquared());
        return Math.Sqrt(d.Max());
    }

    static Q Measure(DMesh3 m, DMeshAABBTree3 tree, DMesh3 c, List<Vector3d> border, double radius)
    {
        var f = new MeshFidelityMetrics(m, c) { SurfaceSamples = 40000, EdgeSamples = 10000, VolumeSamples = 0, Curvature = false, OuterSurface = false };
        f.Compute();
        double k = f.Size / m.GetBounds().DiagonalLength * 100;
        var grid = new PointHashGrid3d<int>(radius * 1.01, -1);
        for (int i = 0; i < border.Count; ++i) grid.InsertPoint(i, border[i]);
        int[] ts = c.TriangleIndices().ToArray();
        double[] angle = new double[ts.Length], dist = new double[ts.Length], area = new double[ts.Length]; bool[] near = new bool[ts.Length];
        Parallel.For(0, ts.Length, i => {
            Vector3d a = c.GetTriVertex(ts[i], 0), b = c.GetTriVertex(ts[i], 1), d = c.GetTriVertex(ts[i], 2), g = c.GetTriCentroid(ts[i]);
            angle[i] = Math.Min(Vector3d.AngleD((b - a).Normalized, (d - a).Normalized), Math.Min(Vector3d.AngleD((a - b).Normalized, (d - b).Normalized), Vector3d.AngleD((a - d).Normalized, (b - d).Normalized)));
            near[i] = grid.FindNearestInRadius(g, radius, j => g.Distance(border[j])).Key != -1;
            area[i] = c.GetTriArea(ts[i]);
            if (near[i]) dist[i] = Math.Sqrt(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(g), g).GetSquared());
        });
        int[] at = Enumerable.Range(0, ts.Length).Where(i => near[i]).ToArray();
        double[] sorted = angle.OrderBy(x => x).ToArray();
        return new Q {
            Largest = 100 / m.GetBounds().DiagonalLength * Farthest(m, tree, c, new DMeshAABBTree3(c, true)), Mean = k * Math.Max(f.DistanceMeshToReference, f.DistanceReferenceToMesh),
            Angle = angle.Average(), P01 = sorted[sorted.Length / 100], BorderAngle = at.Length == 0 ? 0 : at.Average(i => angle[i]),
            BorderDistance = 100 / m.GetBounds().DiagonalLength * at.Sum(i => area[i] * dist[i]) / Math.Max(1e-300, at.Sum(i => area[i])), BorderTriangles = at.Length,
            Triangles = c.TriangleCount, Crossings = MeshRepairMetrics.SelfIntersections(c), Defects = MeshRobustRepair.FindDefects(c, false).ToString()
        };
    }

    static void Print(string id, DMesh3 m, double q, int order, string mode, Q x, double seconds)
    {
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"quality\",\"mode\":\"{mode}\",\"tris\":{m.TriangleCount},\"ratio\":{F(q)},\"order\":{order},\"out\":{x.Triangles},\"largest\":{F(x.Largest)},\"mean\":{F(x.Mean)},\"angle\":{F(x.Angle)},\"p01\":{F(x.P01)},\"border_angle\":{F(x.BorderAngle)},\"border_distance\":{F(x.BorderDistance)},\"border_tris\":{F(x.BorderTriangles)},\"crossings\":{x.Crossings},\"defects\":\"{x.Defects}\",\"s\":{F(seconds)}}}");
    }

    static void Quality(DMesh3 input, string id, int orders, string meshopt, string folder)
    {
        for (int order = 0; order < orders; ++order) {
            DMesh3 m = Shuffled(input, order);
            var tree = new DMeshAABBTree3(m, true);
            double total = m.TriangleIndices().Sum(t => m.GetTriArea(t));
            foreach (double q in Ratios.Append(0.02)) {
                int count = (int)(m.TriangleCount * q);
                DMesh3 off = new DMesh3(m);
                double s0 = Reduce(off, count, false, out _), radius = Math.Sqrt(2.3 * total / count);
                Reducer r = null;
                foreach (string arm in new[] { "on16", "on64", "on64c" }) {     // (#4714: the limit of a patch's collapses, c: the refused ones count as done)
                    Share = arm == "on16" ? 1.0 / 16 : 1.0 / 64; CountsRefused = arm == "on64c";
                    var on = new DMesh3(m);
                    double s1 = Reduce(on, count, true, out r);
                    Print(id, m, q, order, arm, Measure(m, tree, on, r.BorderPositions, radius), s1);
                }
                Print(id, m, q, order, "off", Measure(m, tree, off, r.BorderPositions, radius), s0);
                if (meshopt == null || order > 0) continue;
                string obj = Path.Combine(folder, "m.obj"), faces = Path.Combine(folder, "f.txt");
                Vector3d center = m.GetBounds().Center;
                using (var w = new StreamWriter(obj)) {
                    foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v) - center; w.WriteLine(FormattableString.Invariant($"v {p.x:R} {p.y:R} {p.z:R}")); }
                    foreach (int t in m.TriangleIndices()) { Index3i c = m.GetTriangle(t); w.WriteLine($"f {c.a + 1} {c.b + 1} {c.c + 1}"); }
                }
                using (Process p = Process.Start(new ProcessStartInfo(meshopt, $"\"{obj}\" \"{faces}\" {count} 1") { RedirectStandardOutput = true })) {
                    string text = p.StandardOutput.ReadToEnd(); p.WaitForExit();
                    double ms = double.NaN;
                    foreach (string l in text.Split('\n')) if (l.StartsWith("mo_ms")) ms = double.Parse(l.Split(' ')[1], CultureInfo.InvariantCulture);
                    var c = DMesh3.WithoutNormals(); var map = new Dictionary<int, int>(); int lost = 0;
                    foreach (string l in File.ReadLines(faces)) {
                        int[] tv = l.Split(' ').Select(int.Parse).ToArray();
                        foreach (int v in tv) if (!map.ContainsKey(v)) map[v] = c.AppendVertex(m.GetVertex(v));
                        if (c.AppendTriangle(map[tv[0]], map[tv[1]], map[tv[2]]) < 0) ++lost;
                    }
                    if (c.TriangleCount > 0) Print(id, m, q, order, lost == 0 ? "meshopt" : "meshopt_lost" + lost, Measure(m, tree, c, r.BorderPositions, radius), ms / 1000);
                }
                File.Delete(obj); File.Delete(faces);
            }
        }
    }

    static int Canary()
    {
        // known results: a cube face grid reduces to flat faces without any distance, and a planted dent is found
        DMesh3 m = new GridBox3Generator { EdgeVertices = 75 }.Generate().MakeDMesh();
        new MergeCoincidentEdges(m).Apply();
        var bad = new List<string>();
        var tree = new DMeshAABBTree3(m, true);
        foreach (bool on in new[] { false, true }) {
            var c = new DMesh3(m);
            Reduce(c, m.TriangleCount / 10, on, out Reducer r);
            if (on && r.PatchStatus != ReducerPatchStatus.Used) bad.Add("patches not used: " + r.PatchStatus);
            Q q = Measure(m, tree, c, new List<Vector3d>(), 0.1);
            if (q.Largest > 1e-4 || q.Triangles > m.TriangleCount / 10 || q.Defects != "None") bad.Add($"{on}: largest {q.Largest} triangles {q.Triangles} {q.Defects}");
            int v = c.VertexIndices().First();
            c.SetVertex(v, c.GetVertex(v) * 1.1);
            q = Measure(m, tree, c, new List<Vector3d>(), 0.1);
            double expected = 0.1 * m.GetVertex(0).Length / m.GetBounds().DiagonalLength * 100;
            if (!(q.Largest > 0.3 * expected)) bad.Add($"{on}: the dent was not seen, {q.Largest} of {expected}");
        }
        Console.WriteLine(bad.Count == 0 ? "canary ok " + m.TriangleCount : "CANARY WRONG: " + string.Join(" | ", bad));
        return bad.Count == 0 ? 0 : 1;
    }

    static int Main(string[] a)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        if (a[0] == "canary") return Canary();
        DMesh3 m = Load(a[1]);
        if (a[0] == "speed") Speed(m, a[2]);
        else if (a[0] == "memory") Memory(m, a[2], a[3] == "on", double.Parse(a[4], CultureInfo.InvariantCulture));
        else if (a[0] == "quality") Quality(m, a[2], int.Parse(a[3]), a.Length > 4 ? a[4] : null, a.Length > 5 ? a[5] : null);
        return 0;
    }
}
