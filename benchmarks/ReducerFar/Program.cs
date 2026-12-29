// The Reducer's order in flat areas (#4644): the code of PR 4625 (before) and with the new order (flat). Copy 0 is the file, copy 9 the same with its triangles in another order. One model per process, numbers only, plain defaults.
//   canary | run <mesh> <id> <copy>
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

static class Program
{
    static readonly double[] Ratios = { 0.5, 0.25, 0.1 };
    static readonly (string name, bool old)[] Arms = { ("before", true), ("flat", false) };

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
        double move = seed == 9 ? 0 : 1e-3 * m.EdgeIndices().Average(e => { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); });
        foreach (int x in v) map[x] = n.AppendVertex(m.GetVertex(x) + move * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
        foreach (int x in t) { Index3i c = m.GetTriangle(x); int k = r.Next(3); n.AppendTriangle(map[c[k]], map[c[(k + 1) % 3]], map[c[(k + 2) % 3]]); }
        return n;
    }

    // the exact largest distance both ways, within 2 % (random samples miss the farthest point of a large mesh)
    static bool Sure;
    static double Farthest(DMesh3 a, DMeshAABBTree3 ta, DMesh3 b, DMeshAABBTree3 tb)
    {
        double some = Math.Max(FromPoints(a, tb), FromPoints(b, ta));
        Sure = true;
        if (some < 1e-9 * a.GetBounds().DiagonalLength) return some;        // (the flat box of the canary: large flat triangles over small ones never meet a tolerance near 0)
        var h = new MeshHausdorffDistance(a, b) { SpatialA = ta, SpatialB = tb, PatchBound = true, Tolerance = Math.Max(0.02 * some, 1e-6 * a.GetBounds().DiagonalLength) };
        // (flat copies hardly converge: after 20 s the largest distance found so far is taken, and the row says so)
        var clock = Stopwatch.StartNew(); h.CancelF = () => clock.Elapsed.TotalSeconds > 20;
        Sure = h.Compute() && h.Converged;
        return double.IsFinite(h.LowerBound) ? Math.Max(some, h.LowerBound) : some;
    }
    // (#4641) the largest distance of about 2,000 vertices of the original, evenly by id, to the result
    static double Sampled(DMesh3 m, DMesh3 c)
    {
        Vector3d[] p = m.Vertices().ToArray();
        int step = Math.Max(1, (p.Length + 1999) / 2000);
        var tree = new DMeshAABBTree3(c, true);
        double d = 0;
        for (int i = 0; i < p.Length; i += step) d = Math.Max(d, MeshQueries.TriangleDistance(c, tree.FindNearestTriangle(p[i]), p[i]).GetSquared());
        return Math.Sqrt(d);
    }
    static double FromPoints(DMesh3 a, DMeshAABBTree3 to)
    {
        Vector3d[] p = a.VertexIndices().Select(a.GetVertex).Concat(a.TriangleIndices().Select(a.GetTriCentroid)).ToArray();
        double[] d = new double[p.Length];
        Parallel.For(0, p.Length, i => d[i] = MeshQueries.TriangleDistance(to.Mesh, to.FindNearestTriangle(p[i]), p[i]).GetSquared());
        return Math.Sqrt(d.Max());
    }

    static double Reduce(DMesh3 c, int count, int arm, out Reducer r)
    {
        var s = Stopwatch.StartNew();
        r = new Reducer(c) { QueueByRounding = Arms[arm].old };
        r.ReduceToTriangleCount(count);
        return s.Elapsed.TotalSeconds;
    }

    static string F(double x) => double.IsFinite(x) ? x.ToString("G5", CultureInfo.InvariantCulture) : "null";

    static bool Same(DMesh3 a, DMesh3 b) => a.VertexCount == b.VertexCount && a.TriangleCount == b.TriangleCount && a.Vertices().SequenceEqual(b.Vertices()) && a.Triangles().SequenceEqual(b.Triangles());

    static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

    static int Rims(DMesh3 m) => m.EdgeIndices().Count(e => { Index2i t = m.GetEdgeT(e); return t.b >= 0 && m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) < -0.99; });

    static void Row(string id, DMesh3 m, DMeshAABBTree3 tree, double q, int copy, int arm, DMesh3 c, Reducer r, double seconds, bool same)
    {
        AxisAlignedBox3d box = m.GetBounds();
        double D = box.DiagonalLength;
        var f = new MeshFidelityMetrics(m, c) { SurfaceSamples = 40000, EdgeSamples = 1, VolumeSamples = 0, Curvature = false, OuterSurface = false };
        f.Compute();
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"reduce\",\"arm\":\"{Arms[arm].name}\",\"ratio\":{F(q)},\"copy\":{copy},\"asked\":{(int)(m.TriangleCount * q)},\"out\":{c.TriangleCount},\"reached\":{(r.TargetReached ? 1 : 0)},"
            + $"\"estimate\":{F(r.LargestErrorEstimate / D)},\"sampled\":{F(Sampled(m, c) / D)},\"largest\":{F(Farthest(m, tree, c, new DMeshAABBTree3(c, true)) / D)},\"mean\":{F(Math.Max(f.DistanceMeshToReference, f.DistanceReferenceToMesh) * f.Size / D)},"
            + $"\"sure\":{(Sure ? 1 : 0)},\"same\":{(same ? 1 : 0)},\"volume\":{F(m.IsClosed() ? Volume(c) / Volume(m) : double.NaN)},\"outside\":{F(c.Vertices().Max(p => box.Distance(p)) / D)},\"check\":\"{r.CheckStatus}\",\"crossings\":{MeshRepairMetrics.SelfIntersections(c)},\"defects\":\"{MeshRobustRepair.FindDefects(c, false)}\",\"s\":{F(seconds)}}}");
    }

    static (double median, double thin, int star) Shape(DMesh3 m)
    {
        double[] a = m.TriangleIndices().Select(t => {
            Vector3d p = Vector3d.Zero, q = p, r = p; m.GetTriVertices(t, ref p, ref q, ref r);
            double x = Math.Min(Vector3d.AngleD((q - p).Normalized, (r - p).Normalized), Math.Min(Vector3d.AngleD((p - q).Normalized, (r - q).Normalized), Vector3d.AngleD((p - r).Normalized, (q - r).Normalized)));
            return double.IsNaN(x) ? 0 : x; }).OrderBy(x => x).ToArray();
        return (a[a.Length / 2], a.Count(x => x < 5) / (double)a.Length, m.VertexIndices().Max(m.GetVtxEdgeCount));
    }

    static void Run(DMesh3 input, string id, int only)
    {
        DMesh3 w = new Sphere3Generator_NormalizedCube { EdgeVertices = 50 }.Generate().MakeDMesh();
        for (int i = 0; i < 12; ++i) for (int arm = 0; arm < 2; ++arm) Reduce(new DMesh3(w), w.TriangleCount / 3, arm, out _);
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"input\",\"tris\":{input.TriangleCount},\"star\":{input.VertexIndices().Max(input.GetVtxEdgeCount)},\"crossings\":{MeshRepairMetrics.SelfIntersections(input)},\"defects\":\"{MeshRobustRepair.FindDefects(input, false)}\"}}");
        foreach (int copy in new[] { 0, 9 }) {
            DMesh3 m = Shuffled(input, copy);
            var tree = copy == 0 ? new DMeshAABBTree3(m, true) : null;
            foreach (double q in copy == 0 ? Ratios : new[] { 0.5, 0.1 }) {
                var c = new DMesh3[2]; var r = new Reducer[2]; double[] s = { 1e9, 1e9 };
                for (int rep = 0; rep < (copy == 0 && input.TriangleCount < 500000 ? 2 : 1); ++rep)
                    for (int k = 0; k < 2; ++k) {       // (another order in each round: no arm always runs first)
                        int arm = (k + rep + copy) % 2;
                        c[arm] = new DMesh3(m);
                        s[arm] = Math.Min(s[arm], Reduce(c[arm], (int)(m.TriangleCount * q), arm, out r[arm]));
                    }
                for (int arm = 0; arm < 2; ++arm) {
                    var z = Shape(c[arm]);
                    Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"time\",\"arm\":\"{Arms[arm].name}\",\"ratio\":{F(q)},\"copy\":{copy},\"s\":{F(s[arm])},\"star\":{z.star},\"angle\":{F(z.median)},\"thin\":{F(z.thin)}}}");
                    if (copy == 0) Row(id, m, tree, q, copy, arm, c[arm], r[arm], s[arm], Same(c[0], c[arm]));
                }
            }
        }
    }

    // a flat square in the plane z = 0, or turned
    static DMesh3 Square(int n, bool turned)
    {
        var m = DMesh3.WithoutNormals();
        var turn = new Quaterniond(new Vector3d(0.3, 0.5, 0.8).Normalized, turned ? 37 : 0);
        for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) m.AppendVertex(turn * new Vector3d(i * 0.01, j * 0.01, 0));
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { int a = j * (n + 1) + i; m.AppendTriangle(a, a + 1, a + n + 2); m.AppendTriangle(a, a + n + 2, a + n + 1); }
        return m;
    }

    static int Canary()
    {
        // known: a turned flat square builds a large star before and none with the new order; a ball gives the same mesh in both arms; a planted far vertex is measured
        var bad = new List<string>();
        int[] star = new int[2];
        for (int arm = 0; arm < 2; ++arm) { DMesh3 c = Square(100, true); Reduce(c, c.TriangleCount / 5, arm, out _); star[arm] = Shape(c).star; }
        if (!(star[0] > 60 && star[1] < 20)) bad.Add("square " + star[0] + " " + star[1]);
        DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 40 }.Generate().MakeDMesh(); var tb = new DMeshAABBTree3(ball, true);
        var outs = new DMesh3[2];
        for (int arm = 0; arm < 2; ++arm) { outs[arm] = new DMesh3(ball); Reduce(outs[arm], ball.TriangleCount / 4, arm, out _); }
        if (!outs[0].Vertices().SequenceEqual(outs[1].Vertices())) bad.Add("ball differs");
        int x = outs[0].VertexIndices().First(); outs[0].SetVertex(x, 3 * outs[0].GetVertex(x));
        double d = Farthest(ball, tb, outs[0], new DMeshAABBTree3(outs[0], true)) / ball.GetVertex(0).Length;
        if (!(Math.Abs(d - 2) < 0.05)) bad.Add("planted vertex at " + F(d));
        Console.WriteLine(bad.Count == 0 ? "canary ok square " + star[0] + " " + star[1] : "CANARY WRONG: " + string.Join(" | ", bad));
        return bad.Count == 0 ? 0 : 1;
    }

    static int Main(string[] a)
    {
        if (a[0] == "canary") return Canary();
        Run(Load(a[1]), a[2], int.Parse(a[3]));
        return 0;
    }
}
