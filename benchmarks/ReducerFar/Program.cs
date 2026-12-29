// The Reducer's vertex placement (#4622): today's rule, the reach limit, the held rims, both. One model per process, numbers only, plain defaults.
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
    static readonly (string name, bool limit, double rim)[] Arms = { ("today", false, -1), ("limit", true, -1), ("rim", false, -0.99), ("both", true, -0.99) };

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

    // the exact largest distance both ways, within 2 % (random samples miss the farthest point of a large mesh)
    static double Farthest(DMesh3 a, DMeshAABBTree3 ta, DMesh3 b, DMeshAABBTree3 tb)
    {
        double some = Math.Max(FromPoints(a, tb), FromPoints(b, ta));
        if (some < 1e-9 * a.GetBounds().DiagonalLength) return some;        // (the flat box of the canary: large flat triangles over small ones never meet a tolerance near 0)
        var h = new MeshHausdorffDistance(a, b) { SpatialA = ta, SpatialB = tb, PatchBound = true, Tolerance = Math.Max(0.02 * some, 1e-6 * a.GetBounds().DiagonalLength) };
        return h.Compute() && h.Converged ? Math.Max(some, h.LowerBound) : double.NaN;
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
        r = new Reducer(c) { LimitOptimalPoint = Arms[arm].limit, RimDot = Arms[arm].rim };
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
            + $"\"same\":{(same ? 1 : 0)},\"volume\":{F(m.IsClosed() ? Volume(c) / Volume(m) : double.NaN)},\"outside\":{F(c.Vertices().Max(p => box.Distance(p)) / D)},\"check\":\"{r.CheckStatus}\",\"crossings\":{MeshRepairMetrics.SelfIntersections(c)},\"defects\":\"{MeshRobustRepair.FindDefects(c, false)}\",\"s\":{F(seconds)}}}");
    }

    static void Run(DMesh3 input, string id, int onlyCopy)
    {
        DMesh3 w = new Sphere3Generator_NormalizedCube { EdgeVertices = 50 }.Generate().MakeDMesh();
        for (int i = 0; i < 8; ++i) for (int arm = 0; arm < 4; ++arm) Reduce(new DMesh3(w), w.TriangleCount / 3, arm, out _);
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"input\",\"tris\":{input.TriangleCount},\"rims\":{Rims(input)},\"edges\":{input.EdgeCount},\"border\":{input.BoundaryEdgeIndices().Count()},\"crossings\":{MeshRepairMetrics.SelfIntersections(input)},\"defects\":\"{MeshRobustRepair.FindDefects(input, false)}\"}}");
        for (int copy = onlyCopy; copy <= onlyCopy; ++copy) {
            DMesh3 m = Shuffled(input, copy);
            var tree = new DMeshAABBTree3(m, true);
            foreach (double q in Ratios) {
                var c = new DMesh3[4]; var r = new Reducer[4]; double[] s = { 1e9, 1e9, 1e9, 1e9 };
                for (int rep = 0; rep < (copy == 0 && input.TriangleCount < 500000 ? 2 : 1); ++rep)
                    for (int k = 0; k < 4; ++k) {       // (another order in each round: no arm always runs first)
                        int arm = (k + rep) % 4;
                        c[arm] = new DMesh3(m);
                        s[arm] = Math.Min(s[arm], Reduce(c[arm], (int)(m.TriangleCount * q), arm, out r[arm]));
                    }
                for (int arm = 0; arm < 4; ++arm) Row(id, m, tree, q, copy, arm, c[arm], r[arm], s[arm], Same(c[0], c[arm]));
            }
        }
    }

    // bent sheets with two sides, welded along three sides and open at the fourth
    static DMesh3 Leaves(int n, int nu, int nv, double bend)
    {
        var rnd = new Random(3); var m = DMesh3.WithoutNormals();
        for (int k = 0; k < n; ++k) {
            var at = 10 * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
            double turn = 6 * rnd.NextDouble(), size = 0.6 + 0.8 * rnd.NextDouble();
            int[,] f = new int[nu + 1, nv + 1], b = new int[nu + 1, nv + 1];
            for (int i = 0; i <= nu; ++i) for (int j = 0; j <= nv; ++j) {
                double u = 2.0 * i / nu, v = ((double)j / nv - 0.5) * 0.7 * (1 - 0.25 * u), z = bend * (0.4 * u * u + 1.5 * v * v) + 0.004 * (rnd.NextDouble() - 0.5);
                Vector3d p = at + size * new Vector3d(u * Math.Cos(turn) - v * Math.Sin(turn), u * Math.Sin(turn) + v * Math.Cos(turn), z);
                f[i, j] = m.AppendVertex(p); b[i, j] = j == 0 || j == nv || i == nu ? f[i, j] : m.AppendVertex(p);
            }
            for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j)
                foreach (int[,] g in new[] { f, b }) {
                    int A = g[i, j], B = g[i + 1, j], C = g[i + 1, j + 1], E = g[i, j + 1];
                    Index3i[] ts = (i < nu / 2.0) == (j < nv / 2.0) ? new[] { new Index3i(A, B, C), new Index3i(A, C, E) } : new[] { new Index3i(A, B, E), new Index3i(B, C, E) };
                    foreach (Index3i t in ts) if ((g == f ? m.AppendTriangle(t) : m.AppendTriangle(t.a, t.c, t.b)) < 0) throw new Exception("leaf");
                }
        }
        return m;
    }

    static int Canary()
    {
        // known: leaves lose their shape without the rims and keep it with them; a ball gives the same mesh in every arm; a planted far vertex is measured
        var bad = new List<string>();
        DMesh3 m = Leaves(40, 12, 6, 0.3); double D = m.GetBounds().DiagonalLength; var tree = new DMeshAABBTree3(m, true);
        double[] far = new double[4];
        for (int arm = 0; arm < 4; ++arm) {
            var c = new DMesh3(m); new Reducer(c) { LimitOptimalPoint = Arms[arm].limit, RimDot = Arms[arm].rim, CheckSelfIntersections = false }.ReduceToTriangleCount(m.TriangleCount / 2);
            far[arm] = Farthest(m, tree, c, new DMeshAABBTree3(c, true)) / D;
        }
        if (!(far[0] > 0.01 && far[2] < 0.001 && far[3] < 0.001)) bad.Add("leaves " + string.Join(" ", far.Select(F)));
        DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 40 }.Generate().MakeDMesh(); var tb = new DMeshAABBTree3(ball, true);
        var outs = new DMesh3[4];
        for (int arm = 0; arm < 4; ++arm) { outs[arm] = new DMesh3(ball); Reduce(outs[arm], ball.TriangleCount / 4, arm, out _); }
        for (int arm = 1; arm < 4; ++arm) if (!outs[0].Vertices().SequenceEqual(outs[arm].Vertices())) bad.Add("ball differs in arm " + arm);
        // known: folds in a closed ball are no rims
        DMesh3 folded = new DMesh3(ball); new MergeCoincidentEdges(folded).Apply(); folded = new DMesh3(folded, true); var rnd = new Random(1);
        foreach (int v in folded.VertexIndices().ToArray()) if (rnd.Next(60) == 0) { Vector3d w = folded.GetVertex(folded.VtxVerticesItr(v).First()); folded.SetVertex(v, w + 1.3 * (w - folded.GetVertex(v))); }
        DMesh3 f0 = new DMesh3(folded), f2 = new DMesh3(folded); Reduce(f0, folded.TriangleCount / 10, 0, out _); Reduce(f2, folded.TriangleCount / 10, 2, out _);
        if (Rims(folded) < 20 || !Same(f0, f2)) bad.Add("folds " + Rims(folded));
        int x = outs[0].VertexIndices().First(); outs[0].SetVertex(x, 3 * outs[0].GetVertex(x));
        double d = Farthest(ball, tb, outs[0], new DMeshAABBTree3(outs[0], true)) / ball.GetVertex(0).Length;
        if (!(Math.Abs(d - 2) < 0.05)) bad.Add("planted vertex at " + F(d));
        Console.WriteLine(bad.Count == 0 ? "canary ok leaves " + string.Join(" ", far.Select(F)) : "CANARY WRONG: " + string.Join(" | ", bad));
        return bad.Count == 0 ? 0 : 1;
    }

    static int Main(string[] a)
    {
        if (a[0] == "canary") return Canary();
        Run(Load(a[1]), a[2], int.Parse(a[3]));
        return 0;
    }
}
