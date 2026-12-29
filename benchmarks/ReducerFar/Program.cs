// The Reducer with fixed vertices (#4663): edges ranked by their free best point (old) and by the point the collapse uses (now). Copies 1.. have moved vertices. One model per process, numbers only, plain defaults.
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
    static readonly double[] Ratios = { 0.9, 0.5, 0.25 };
    static readonly (string name, bool old)[] Arms = { ("old", true), ("now", false) };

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

    static double Reduce(DMesh3 c, int count, int arm, out Reducer r, MeshConstraints pins = null)
    {
        var s = Stopwatch.StartNew();
        r = new Reducer(c) { CostConstrainedPoint = !Arms[arm].old };
        if (pins != null) r.SetExternalConstraints(pins);
        r.ReduceToTriangleCount(count);
        return s.Elapsed.TotalSeconds;
    }

    static string F(double x) => double.IsFinite(x) ? x.ToString("G5", CultureInfo.InvariantCulture) : "null";

    static bool Same(DMesh3 a, DMesh3 b) => a.VertexCount == b.VertexCount && a.TriangleCount == b.TriangleCount && a.Vertices().SequenceEqual(b.Vertices()) && a.Triangles().SequenceEqual(b.Triangles());

    static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

    static int Rims(DMesh3 m) => m.EdgeIndices().Count(e => { Index2i t = m.GetEdgeT(e); return t.b >= 0 && m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) < -0.99; });

    static void Row(string pins, int count, string id, DMesh3 m, DMeshAABBTree3 tree, double q, int copy, int arm, DMesh3 c, Reducer r, double seconds, bool same)
    {
        AxisAlignedBox3d box = m.GetBounds();
        double D = box.DiagonalLength;
        var f = new MeshFidelityMetrics(m, c) { SurfaceSamples = 40000, EdgeSamples = 1, VolumeSamples = 0, Curvature = false, OuterSurface = false };
        f.Compute();
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"reduce\",\"pins\":\"{pins}\",\"pinned\":{count},\"arm\":\"{Arms[arm].name}\",\"ratio\":{F(q)},\"copy\":{copy},\"asked\":{(int)(m.TriangleCount * q)},\"out\":{c.TriangleCount},\"reached\":{(r.TargetReached ? 1 : 0)},"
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

    static readonly string[] Kinds = { "inside", "patch", "edges", "none" };

    // inside: 3 % of the vertices whose triangles all lie in one plane; patch: the border of a connected sixth of the triangles; edges: the vertices on edges
    // sharper than 40 degrees and on open borders
    static MeshConstraints Pins(DMesh3 m, string kind, out int count)
    {
        var c = new MeshConstraints(); var fix = new HashSet<int>(); var r = new Random(5);
        if (kind == "inside") {
            foreach (int v in m.VertexIndices()) {
                Vector3d[] n = m.VtxTrianglesItr(v).Select(m.GetTriNormal).ToArray();
                if (n.Length > 2 && !m.IsBoundaryVertex(v) && n.All(x => x.Dot(n[0]) > 1 - 1e-6) && r.NextDouble() < 0.03) fix.Add(v);
            }
        } else if (kind == "patch") {
            int start = m.TriangleIndices().ElementAt(r.Next(m.TriangleCount));
            var set = new HashSet<int> { start }; var front = new List<int> { start };
            while (set.Count < m.TriangleCount / 6 && front.Count > 0) {
                var next = new List<int>();
                foreach (int t in front) foreach (int u in m.TriTrianglesItr(t)) if (u >= 0 && set.Add(u)) next.Add(u);
                front = next;
            }
            foreach (int e in m.EdgeIndices()) {
                Index2i t = m.GetEdgeT(e), v = m.GetEdgeV(e);
                if (t.b < 0 || set.Contains(t.a) == set.Contains(t.b)) continue;
                c.SetOrUpdateEdgeConstraint(e, EdgeConstraint.FullyConstrained); fix.Add(v.a); fix.Add(v.b);
            }
        } else if (kind == "edges") {
            foreach (int e in m.EdgeIndices()) {
                Index2i t = m.GetEdgeT(e), v = m.GetEdgeV(e);
                if (t.b >= 0 && m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) > Math.Cos(40 * MathUtil.Deg2Rad)) continue;
                if (r.NextDouble() < 0.2) { fix.Add(v.a); fix.Add(v.b); }
            }
        }
        foreach (int v in fix) c.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
        count = fix.Count;
        return kind == "none" ? null : c;
    }

    static void Run(DMesh3 input, string id, int copy)
    {
        DMesh3 w = new Sphere3Generator_NormalizedCube { EdgeVertices = 50 }.Generate().MakeDMesh();
        for (int i = 0; i < 12; ++i) for (int arm = 0; arm < 2; ++arm) Reduce(new DMesh3(w), w.TriangleCount / 3, arm, out _);
        Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"input\",\"tris\":{input.TriangleCount},\"crossings\":{MeshRepairMetrics.SelfIntersections(input)},\"defects\":\"{MeshRobustRepair.FindDefects(input, false)}\"}}");
        DMesh3 m = Shuffled(input, copy);
        var tree = new DMeshAABBTree3(m, true);
        foreach (string kind in Kinds)
            foreach (double q in kind == "none" ? new[] { 0.25 } : Ratios) {
                Pins(m, kind, out int count);
                if (kind != "none" && count == 0) continue;
                var c = new DMesh3[2]; var r = new Reducer[2]; double[] s = { 1e9, 1e9 };
                for (int rep = 0; rep < 2; ++rep)
                    for (int k = 0; k < 2; ++k) {
                        int arm = (k + rep) % 2;
                        c[arm] = new DMesh3(m);
                        s[arm] = Math.Min(s[arm], Reduce(c[arm], (int)(m.TriangleCount * q), arm, out r[arm], Pins(m, kind, out _)));
                    }
                for (int arm = 0; arm < 2; ++arm)
                    if (kind == "none") Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"none\",\"arm\":\"{Arms[arm].name}\",\"same\":{(Same(c[0], c[arm]) ? 1 : 0)}}}");
                    else Row(kind, count, id, m, tree, q, copy, arm, c[arm], r[arm], s[arm], Same(c[0], c[arm]));
            }
    }

    // known: a cube with flat faces and fixed vertices inside them is damaged by the old rule and kept by the new one; without them both give the same; a planted far vertex is measured
    static void Lengths(DMesh3 m, string id)
    {
        var tree = new DMeshAABBTree3(m, true);
        double mean = m.EdgeIndices().Average(e => { Index2i v = m.GetEdgeV(e); return m.GetVertex(v.a).Distance(m.GetVertex(v.b)); }), D = m.GetBounds().DiagonalLength;
        foreach (string kind in Kinds) foreach (double f in new[] { 1.0, 2.0, 4.0 }) {
            Pins(m, kind, out int count); if (count == 0 && kind != "none") continue;
            var o = new string[2]; var c = new DMesh3[2];
            for (int arm = 0; arm < 2; ++arm) {
                c[arm] = new DMesh3(m); var r = new Reducer(c[arm]) { CostConstrainedPoint = !Arms[arm].old }; var p = Pins(m, kind, out _); if (p != null) r.SetExternalConstraints(p);
                r.ReduceToEdgeLength(f * mean);
                double d = c[arm].TriangleCount == 0 ? -1 : Farthest(m, tree, c[arm], new DMeshAABBTree3(c[arm], true)) / D;
                o[arm] = $"\"{Arms[arm].name}\":[{c[arm].TriangleCount},{F(d)},{F(Sampled(m, c[arm]))},{MeshRepairMetrics.SelfIntersections(c[arm])}]";
            }
            Console.WriteLine($"{{\"id\":\"{id}\",\"op\":\"length\",\"pins\":\"{kind}\",\"f\":{F(f)},\"tris\":{m.TriangleCount},\"same\":{(Same(c[0], c[1]) ? 1 : 0)},{o[0]},{o[1]}}}");
        }
    }

    static int Canary()
    {
        var bad = new List<string>();
        DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
        new MergeCoincidentEdges(m).Apply();
        for (int i = 0; i < 4; ++i) { DMesh3 n = DMesh3.WithoutNormals(); var map = m.VertexIndices().ToDictionary(v => v, v => n.AppendVertex(m.GetVertex(v))); var mid = m.EdgeIndices().ToDictionary(e => e, e => n.AppendVertex(m.GetEdgePoint(e, 0.5)));
            foreach (int t in m.TriangleIndices()) { Index3i v = m.GetTriangle(t), e = m.GetTriEdges(t); int a = map[v.a], b = map[v.b], c = map[v.c], x = mid[e.a], y = mid[e.b], z = mid[e.c]; n.AppendTriangle(a, x, z); n.AppendTriangle(x, b, y); n.AppendTriangle(z, y, c); n.AppendTriangle(x, y, z); } m = n; }
        var tree = new DMeshAABBTree3(m, true); double D = m.GetBounds().DiagonalLength; double[] far = new double[2];
        for (int arm = 0; arm < 2; ++arm) { var c = new DMesh3(m); Reduce(c, m.TriangleCount / 2, arm, out _, Pins(m, "inside", out int n)); far[arm] = Farthest(m, tree, c, new DMeshAABBTree3(c, true)) / D; if (n < 10) bad.Add("pins " + n); }
        if (!(far[0] > 0.01 && far[1] < 1e-6)) bad.Add("cube " + F(far[0]) + " " + F(far[1]));
        var o = new DMesh3[2]; for (int arm = 0; arm < 2; ++arm) { o[arm] = new DMesh3(m); Reduce(o[arm], m.TriangleCount / 4, arm, out _); }
        if (!Same(o[0], o[1])) bad.Add("differs without pins");
        int p = o[0].VertexIndices().First(); o[0].SetVertex(p, 3 * o[0].GetVertex(p) + Vector3d.One);
        if (!(Farthest(m, tree, o[0], new DMeshAABBTree3(o[0], true)) > 0.3)) bad.Add("planted vertex");
        Console.WriteLine(bad.Count == 0 ? "canary ok cube " + F(far[0]) + " " + F(far[1]) : "CANARY WRONG: " + string.Join(" | ", bad));
        return bad.Count == 0 ? 0 : 1;
    }

    static int Main(string[] a)
    {
        if (a[0] == "canary") return Canary();
        if (a[0] == "lengths") { Lengths(Load(a[1]), a[2]); return 0; }
        Run(Load(a[1]), a[2], int.Parse(a[3]));
        return 0;
    }
}
