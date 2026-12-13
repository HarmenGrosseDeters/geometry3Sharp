// Hole filling quality on procedural holes: SimpleHoleFiller, MinimalHoleFill, SmoothedHoleFill (constrained) and
// LiepaHoleFill on the same holes cut from known surfaces. The removed surface is known, so the deviation of the fill
// from it is measured directly. See README.md.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

static class Program
{
    sealed class Case
    {
        public string Name;
        public DMesh3 Original;
        public DMeshAABBTree3 OriginalTree;
        public Vector3d Center;
        public double Radius;
    }

    static DMesh3 Sphere(int ev, Func<Vector3d, Vector3d> warp = null)
    {
        var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = ev }; g.Generate();
        DMesh3 m = g.MakeDMesh();
        if (warp != null)
            foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, warp(m.GetVertex(v)));
        return m;
    }

    static DMesh3 Box(int ev)
    {
        var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = ev }; g.Generate();
        return g.MakeDMesh();
    }

    static DMesh3 Cylinder()
    {
        var g = new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 3, Slices = 48 }; g.Generate();
        DMesh3 m = g.MakeDMesh();
        var r = new Remesher(m) { MinTriangleQuality = 0, PreventSelfIntersections = false }; r.SetTargetEdgeLength(0.12); MeshConstraintUtil.PreserveBoundaryLoops(r);
        for (int k = 0; k < 10; ++k) r.BasicRemeshPass();
        return m;
    }

    static DMesh3 Terrain(int n, int seed)
    {
        var m = new DMesh3();
        var rnd = new Random(seed);
        int[,] id = new int[n, n];
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i)
            id[i, j] = m.AppendVertex(new Vector3d(i, j, 2 * Math.Sin(i * 0.4) * Math.Cos(j * 0.3) + 0.2 * rnd.NextDouble()));
        for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) {
            m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
            m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
        }
        return m;
    }

    static IEnumerable<Case> Cases()
    {
        Func<Vector3d, Vector3d> bumpy = p => p * (1 + 0.12 * Math.Sin(5 * p.x) * Math.Sin(4 * p.y + 1) * Math.Cos(3 * p.z));
        var shapes = new (string, Func<DMesh3>, Vector3d[], double[])[] {
            ("sphere", () => Sphere(24), new[] { new Vector3d(0.3, 0.2, 0.93), new Vector3d(-0.7, 0.1, -0.7), new Vector3d(0.6, -0.6, 0.5) }, new[] { 0.15, 0.35, 0.6 }),
            ("bumpy", () => Sphere(28, bumpy), new[] { new Vector3d(0.3, 0.2, 0.93), new Vector3d(-0.7, 0.1, -0.7), new Vector3d(0.1, -0.9, 0.3) }, new[] { 0.15, 0.35, 0.6 }),
            ("box", () => Box(12), new[] { new Vector3d(0.5, 0.45, 1), new Vector3d(0.05, 0.5, 1), new Vector3d(1, 1, 1) }, new[] { 0.12, 0.25, 0.4 }),
            ("cylinder", Cylinder, new[] { new Vector3d(1, 1.5, 0), new Vector3d(0, 0.05, 1) }, new[] { 0.3, 0.6 }),
            ("terrain", () => Terrain(30, 5), new[] { new Vector3d(14.3, 15.1, 0), new Vector3d(8.2, 20.4, 0) }, new[] { 2.0, 4.5 }),
        };
        foreach (var (name, make, centers, radii) in shapes) {
            DMesh3 orig = make();
            var tree = new DMeshAABBTree3(orig, true);
            foreach (Vector3d c0 in centers) {
                // project the centre onto the surface
                int tid = tree.FindNearestTriangle(c0);
                Vector3d c = MeshQueries.TriangleDistance(orig, tid, c0).TriangleClosest;
                foreach (double r in radii)
                    yield return new Case { Name = $"{name} c=({c0.x:F2},{c0.y:F2},{c0.z:F2}) r={r}", Original = orig, OriginalTree = tree, Center = c, Radius = r };
            }
        }
    }

    sealed class Result
    {
        public bool Ok;
        public bool Intersects;
        public double MaxSeamDeg, MaxInnerDeg, MinAngleDeg, Deviation, Ms;
        public int NewVertices;
        public string Reason = "";
    }

    static Result Run(Case cs, string filler, out int loopLen)
    {
        DMesh3 m = new DMesh3(cs.Original);
        foreach (int t in m.TriangleIndices().ToList())
            if (m.GetTriCentroid(t).Distance(cs.Center) < cs.Radius) m.RemoveTriangle(t, true, false);
        var loops = new MeshBoundaryLoops(m);
        // the hole is the loop nearest to the centre
        EdgeLoop loop = loops.Loops.OrderBy(l => l.Vertices.Min(v => m.GetVertex(v).Distance(cs.Center))).First();
        loopLen = loop.VertexCount;
        int vBefore = m.VertexCount;
        HashSet<int> before = new HashSet<int>(m.TriangleIndices());
        double meanEdge = 0;
        foreach (int e in loop.Edges) { Index2i ev = m.GetEdgeV(e); meanEdge += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }
        meanEdge /= loop.EdgeCount;

        var sw = Stopwatch.StartNew();
        bool ok;
        string reason = "";
        switch (filler) {
            case "simple": ok = new SimpleHoleFiller(m, loop).Fill(); break;
            case "minimal": ok = new MinimalHoleFill(m, loop).Apply(); break;
            case "liepa+minimal":       // what MeshAutoRepair's Liepa mode does
                ok = new LiepaHoleFill(m, loop).Apply() || new MinimalHoleFill(m, loop).Apply();
                break;
            case "smoothed": ok = new SmoothedHoleFill(m, loop) { TargetEdgeLength = meanEdge, ConstrainToHoleInterior = true }.Apply(); break;
            default: {
                var lf = new LiepaHoleFill(m, loop);
                ok = lf.Apply();
                reason = lf.FailureReason;
                break;
            }
        }
        double ms = sw.Elapsed.TotalMilliseconds;
        var res = new Result { Ok = ok, Ms = ms, Reason = ok ? "" : reason };
        if (!ok) return res;

        List<int> fill = m.TriangleIndices().Where(t => !before.Contains(t)).ToList();
        HashSet<int> fillSet = new HashSet<int>(fill);
        res.NewVertices = m.VertexCount - vBefore;
        res.Intersects = MeshRepairMetrics.SelfIntersectionPairs(m).Any(p => fillSet.Contains(p.a) || fillSet.Contains(p.b));
        double seam = 0, inner = 0, minAng = 180;
        foreach (int t in fill) {
            for (int j = 0; j < 3; ++j) minAng = Math.Min(minAng, m.GetTriInternalAngleR(t, j) * MathUtil.Rad2Deg);
            Index3i te = m.GetTriEdges(t);
            for (int j = 0; j < 3; ++j) {
                Index2i et = m.GetEdgeT(te[j]);
                if (et.b == DMesh3.InvalidID) continue;
                int o = et.a == t ? et.b : et.a;
                double a = Vector3d.AngleD(m.GetTriNormal(t), m.GetTriNormal(o));
                if (fillSet.Contains(o)) inner = Math.Max(inner, a); else seam = Math.Max(seam, a);
            }
        }
        // deviation of the fill from the removed surface: samples on each fill triangle against the original mesh
        double dev = 0;
        foreach (int t in fill) {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(t, ref a, ref b, ref c);
            foreach (var (u, v) in new[] { (1.0 / 3, 1.0 / 3), (0.5, 0.0), (0.0, 0.5), (0.5, 0.5), (0.25, 0.25), (0.6, 0.2), (0.2, 0.6) }) {
                Vector3d p = a + u * (b - a) + v * (c - a);
                int nt = cs.OriginalTree.FindNearestTriangle(p);
                dev = Math.Max(dev, MeshQueries.TriangleDistance(cs.Original, nt, p).DistanceSquared);
            }
        }
        res.Deviation = Math.Sqrt(dev) / cs.Original.CachedBounds.DiagonalLength;
        res.MaxSeamDeg = seam; res.MaxInnerDeg = inner; res.MinAngleDeg = minAng;
        return res;
    }

    static double Median(IEnumerable<double> xs) { var a = xs.OrderBy(x => x).ToArray(); return a.Length == 0 ? double.NaN : a[a.Length / 2]; }

    static void Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        string[] fillers = { "simple", "minimal", "smoothed", "liepa", "liepa+minimal" };
        int reps = args.Length > 0 ? int.Parse(args[0]) : 5;
        if (reps < 1) throw new ArgumentOutOfRangeException(nameof(args), "reps must be >= 1");
        var all = new Dictionary<string, List<Result>>();
        foreach (string f in fillers) all[f] = new List<Result>();
        Console.WriteLine("case\tloop\tfiller\tok\tintersects\tseam_deg\tinner_deg\tmin_angle_deg\tdeviation_rel\tnew_vertices\tms_median\tfailure");
        foreach (Case cs in Cases()) {
            foreach (string f in fillers) {
                Run(cs, f, out _);      // warm-up
                var runs = new List<Result>();
                int len = 0;
                for (int k = 0; k < reps; ++k) runs.Add(Run(cs, f, out len));
                Result r = runs[0];
                r.Ms = Median(runs.Select(x => x.Ms));
                all[f].Add(r);
                Console.WriteLine($"{cs.Name}\t{len}\t{f}\t{r.Ok}\t{r.Intersects}\t{r.MaxSeamDeg:F2}\t{r.MaxInnerDeg:F2}\t{r.MinAngleDeg:F2}\t{r.Deviation:E3}\t{r.NewVertices}\t{r.Ms:F2}\t{r.Reason}");
            }
        }
        Console.WriteLine();
        Console.WriteLine("| filler | filled | fill intersects mesh | seam dihedral median / max (deg) | inner dihedral median / max (deg) | min angle median (deg) | deviation median / max (% diag) | time median (ms) |");
        Console.WriteLine("|---|---|---|---|---|---|---|---|");
        foreach (string f in fillers) {
            var rs = all[f]; var ok = rs.Where(r => r.Ok).ToList();
            Console.WriteLine($"| {f} | {ok.Count}/{rs.Count} | {ok.Count(r => r.Intersects)} | {Median(ok.Select(r => r.MaxSeamDeg)):F1} / {ok.Select(r => r.MaxSeamDeg).DefaultIfEmpty(double.NaN).Max():F1} | " +
                $"{Median(ok.Select(r => r.MaxInnerDeg)):F1} / {ok.Select(r => r.MaxInnerDeg).DefaultIfEmpty(double.NaN).Max():F1} | {Median(ok.Select(r => r.MinAngleDeg)):F1} | " +
                $"{100 * Median(ok.Select(r => r.Deviation)):F2} / {100 * ok.Select(r => r.Deviation).DefaultIfEmpty(double.NaN).Max():F2} | {Median(rs.Select(r => r.Ms)):F2} |");
        }
    }
}
