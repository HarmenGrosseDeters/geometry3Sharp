// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Cost of the exact self-intersection checks: Reducer.PreventSelfIntersections and Remesher.PreventSelfIntersections,
// on generic, tilted and axis-flat meshes (procedural), and optionally a Thingi10K mesh fetched at run time (never
// committed). Prints time and a fingerprint of the result (a hash of every vertex coordinate bit and triangle), so
// runs of two builds can be checked for bit-identical results. See README.md.
//
//   dotnet run -c Release --project benchmarks/SelfIntersectionBenchmark -- [reducer] [remesher] [runs=3] [only=<regex>]
//       [thingi=<file>] [thingi_passes=5] [thingi_runs=1] [thingi_factor=1] (target edge = factor x mean edge)
//   (build with -p:G3PredicateStats=true to also print the predicate calls and their exact stages)
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text.RegularExpressions;
using g3;
using gs;

static class Program
{
    static int Main(string[] args)
    {
        var A = args.Select(a => a.Split('=', 2)).ToDictionary(a => a[0], a => a.Length > 1 ? a[1] : "");
        int runs = A.ContainsKey("runs") ? int.Parse(A["runs"]) : 3;
        var only = A.ContainsKey("only") ? new Regex(A["only"]) : null;
        bool all = !A.ContainsKey("reducer") && !A.ContainsKey("remesher") && !A.ContainsKey("boolean") && !A.ContainsKey("metric") && !A.ContainsKey("rounding");
        Console.WriteLine($"| case | triangles in | out | rejected | time ms (min of {runs}) | all runs ms | fingerprint |");
        Console.WriteLine("|---|---:|---:|---:|---:|---|---|");
        if (all || A.ContainsKey("reducer")) {
            // the four cases of the review harness of #239, as given (HarnessPlate, HarnessTilt; target triangles / 10)
            Reduce("reducer_harness_plate50_jitter0.5", HarnessPlate(50, 0.5), 500, runs, only);
            Reduce("reducer_harness_tilt_plate50_jitter0.5", HarnessTilt(HarnessPlate(50, 0.5)), 500, runs, only);
            Reduce("reducer_harness_tilt_plate50", HarnessTilt(HarnessPlate(50)), 500, runs, only);
            Reduce("reducer_harness_plate100", HarnessPlate(100), 2000, runs, only);
            Reduce("reducer_jitter_plate_z0", JitterPlate(50, 0.3, 1), 500, runs, only);
            Reduce("reducer_jitter_plate_z0_to50", JitterPlate(50, 0.3, 1), 50, runs, only);
            Reduce("reducer_jitter_plate_tilted_to50", Tilted(JitterPlate(50, 0.3, 1)), 50, runs, only);
            Reduce("reducer_jitter_plate_tilted", Tilted(JitterPlate(50, 0.3, 1)), 500, runs, only);
            Reduce("reducer_integer_plate", Plate(100), 2000, runs, only);
            Reduce("reducer_bumpy_sphere", BumpySphere(40), 1000, runs, only);
            Reduce("reducer_box_grid", GridBox(30), 600, runs, only);
        }
        if (all || A.ContainsKey("remesher")) {
            foreach (bool prevent in new[] { false, true }) {
                string s = prevent ? "_si" : "";
                Remesh("remesher_bumpy_sphere" + s, BumpySphere(40), 1.0, 10, prevent, runs, only);
                Remesh("remesher_jitter_plate_z0" + s, JitterPlate(40, 0.3, 1), 1.0, 10, prevent, runs, only);
                Remesh("remesher_jitter_plate_tilted" + s, Tilted(JitterPlate(40, 0.3, 1)), 1.0, 10, prevent, runs, only);
                Remesh("remesher_box_grid" + s, GridBox(30), 1.0, 10, prevent, runs, only);
            }
        }
        if (all || A.ContainsKey("boolean")) {
            // ExactMeshBoolean (serial, so that the probe's per-site times add up to the wall time) on procedural spheres
            Boolean("boolean_union_bumpy_spheres", BumpySphere(40), Moved(BumpySphere(40), new Vector3d(0.7, 0.3, 0.2)), ExactMeshBoolean.Operations.Union, runs, only);
            Boolean("boolean_difference_box_sphere", GridBox(30), Moved(Scaled(BumpySphere(40), 4), new Vector3d(9, 8, 7)), ExactMeshBoolean.Operations.Difference, runs, only);
            Boolean("boolean_union_tilted_plates_coplanar", Tilted(Slab(JitterPlate(40, 0.3, 1))), Tilted(Moved(Slab(JitterPlate(40, 0.3, 2)), new Vector3d(10.5, 10.5, 0))), ExactMeshBoolean.Operations.Union, runs, only);
        }
        if (A.ContainsKey("rounding"))
            RoundingSearch.Run(runs, A.ContainsKey("file") ? A["file"] : null);
        if (A.ContainsKey("s2chain")) {
            // the ScenarioS2 chain through SolidBooleanPipeline with and without the certificates of the clean results (#2273)
            S2Chain.Run(A.ContainsKey("runs") ? runs : 5);
        }
        if (A.ContainsKey("fancap")) {
            // ExactMeshBoolean, serial, of a fan-capped cylinder (4 n triangles, a hub of degree n on each cap) with a small sphere on the top hub:
            // the simplification of the cap clips link polygons that grow with n (#2257)
            foreach (int n in new[] { 2000, 4000, 8000, 16000 }) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
                ball = Moved(ball, new Vector3d(0, 0, 10));
                Boolean("fancap_union_hub_" + 4 * n / 1000 + "k", FanCylinder(n), ball, ExactMeshBoolean.Operations.Union, runs, only);
            }
        }
        if (A.ContainsKey("metric")) {
            // the self-intersection join of MeshRepairMetrics (HasSelfIntersections, NotCleanReason) on vertex stars (#2230): hubs off (the
            // plain box join) against the default HubDegree. runs=1 is enough: the 128k row of the plain join takes about a minute
            Console.WriteLine();
            Console.WriteLine($"| metric case | triangles | box join ms (hubs off) | with hubs ms | speed-up | hubs | work off | work with hubs | pairs equal |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|");
            int mruns = A.ContainsKey("metric_runs") ? int.Parse(A["metric_runs"]) : 1;
            foreach (var (name, mesh) in new[] {
                ("fan_disk_8000", Tilted(FanDisk(8000))), ("fan_disk_20000", Tilted(FanDisk(20000))),
                ("cylinder_fan_caps_32k", Tilted(FanCylinder(8000))), ("cylinder_fan_caps_64k", Tilted(FanCylinder(16000))),
                ("cylinder_fan_caps_128k", Tilted(FanCylinder(32000))), ("cylinder_zigzag_caps_32k", Tilted(ZigzagCylinder(8000))),
                ("uv_sphere_65k_poles_256", Tilted(UvSphere(256, 128))), ("bumpy_sphere_18k", BumpySphere(40)) })
                MetricStars(name, mesh, mruns, only);
            // many hubs: a flat grid of 200 x 200 cells, HubDegree 6, so every interior vertex is a hub (the join of the hub groups themselves)
            MetricStars("grid_80k_every_vertex_hub (HubDegree 6)", Tilted(GridMesh(200)), mruns, only, 6);
        }
        if (A.ContainsKey("thingi")) {
            DMesh3 m = StandardMeshReader.ReadMergedMesh(A["thingi"]);
            int passes = A.ContainsKey("thingi_passes") ? int.Parse(A["thingi_passes"]) : 5;
            string name = "thingi_" + System.IO.Path.GetFileNameWithoutExtension(A["thingi"]);
            double factor = A.ContainsKey("thingi_factor") ? double.Parse(A["thingi_factor"], System.Globalization.CultureInfo.InvariantCulture) : 1.0;
            foreach (bool prevent in new[] { false, true })
                Remesh(name + (prevent ? "_si" : ""), m, factor, passes, prevent, A.ContainsKey("thingi_runs") ? int.Parse(A["thingi_runs"]) : 1, only);
        }
        return 0;
    }

    static void MetricStars(string name, DMesh3 mesh, int runs, Regex only, int hubDegree = -1)
    {
        if (only != null && !only.IsMatch(name)) return;
        long[] ms = new long[2]; long[] work = new long[2]; int hubs = 0; var pairs = new List<Index2i>[2];
        int old = MeshRepairMetrics.HubDegree;
        try {
            for (int k = 0; k < 2; ++k) {
                MeshRepairMetrics.HubDegree = k == 0 ? int.MaxValue : hubDegree > 0 ? hubDegree : old;
                long best = long.MaxValue;
                for (int r = 0; r < runs; ++r) {
                    var sw = Stopwatch.StartNew();
                    pairs[k] = MeshRepairMetrics.SelfIntersectionPairs(mesh);
                    best = Math.Min(best, sw.ElapsedMilliseconds);
                }
                ms[k] = best; work[k] = MeshRepairMetrics.LastJoinWork;
                if (k == 1) hubs = MeshRepairMetrics.LastJoinHubs;
            }
        } finally { MeshRepairMetrics.HubDegree = old; }
        bool equal = pairs[0].Count == pairs[1].Count && pairs[0].SequenceEqual(pairs[1]);
        Console.WriteLine($"| {name} | {mesh.TriangleCount} | {ms[0]} | {ms[1]} | {(ms[1] > 0 ? (double)ms[0] / ms[1] : 0):F1} | {hubs} | {work[0]} | {work[1]} | {(equal ? "yes (" + pairs[0].Count + ")" : "NO")} |");
    }

    // a flat grid of n x n cells (z = 0), two triangles per cell: interior vertices have degree 6
    static DMesh3 GridMesh(int n)
    {
        var m = new DMesh3();
        var id = new int[n + 1, n + 1];
        for (int i = 0; i <= n; ++i)
            for (int j = 0; j <= n; ++j) id[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) {
                m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
            }
        return m;
    }

    // a planar disk of d triangles around one hub (radius 50, z = 0)
    static DMesh3 FanDisk(int d)
    {
        var m = new DMesh3();
        int hub = m.AppendVertex(Vector3d.Zero);
        var rim = new int[d];
        for (int i = 0; i < d; ++i) { double a = 2 * Math.PI * i / d; rim[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 0)); }
        for (int i = 0; i < d; ++i) m.AppendTriangle(hub, rim[i], rim[(i + 1) % d]);
        return m;
    }

    // a closed cylinder (radius 50, height 10) of n slices with a fan on each cap: 4 n triangles, two hubs of degree n
    static DMesh3 FanCylinder(int n)
    {
        var m = new DMesh3();
        int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
        var lo = new int[n]; var hi = new int[n];
        for (int i = 0; i < n; ++i) {
            double a = 2 * Math.PI * i / n;
            lo[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 0));
            hi[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 10));
        }
        for (int i = 0; i < n; ++i) {
            int j = (i + 1) % n;
            m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
            m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
        }
        return m;
    }

    // the same cylinder with the caps triangulated as a zigzag: every vertex of degree at most 6 (the control of #2230: long thin triangles, no hub)
    static DMesh3 ZigzagCylinder(int n)
    {
        var m = new DMesh3(); var lo = new int[n]; var hi = new int[n];
        for (int i = 0; i < n; ++i) {
            double a = 2 * Math.PI * i / n;
            lo[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 0));
            hi[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 10));
        }
        for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]); }
        foreach (bool up in new[] { true, false }) {
            int[] ring = up ? hi : lo; int l = 0, r = n - 1; bool left = true;
            while (r - l >= 2) {
                int a, b, c;
                if (left) { a = l; b = l + 1; c = r; ++l; } else { a = l; b = r - 1; c = r; --r; }
                if (up) m.AppendTriangle(ring[a], ring[b], ring[c]); else m.AppendTriangle(ring[a], ring[c], ring[b]);
                left = !left;
            }
        }
        return m;
    }

    // a UV sphere with poles of degree lon (an ordinary mesh with two modest hubs)
    static DMesh3 UvSphere(int lon, int lat)
    {
        var m = new DMesh3();
        int top = m.AppendVertex(new Vector3d(0, 0, 1)), bot = m.AppendVertex(new Vector3d(0, 0, -1));
        var ring = new int[lat - 1][];
        for (int j = 1; j < lat; ++j) {
            double t = Math.PI * j / lat; ring[j - 1] = new int[lon];
            for (int i = 0; i < lon; ++i) { double a = 2 * Math.PI * i / lon; ring[j - 1][i] = m.AppendVertex(new Vector3d(Math.Sin(t) * Math.Cos(a), Math.Sin(t) * Math.Sin(a), Math.Cos(t))); }
        }
        for (int i = 0; i < lon; ++i) { int k = (i + 1) % lon; m.AppendTriangle(top, ring[0][i], ring[0][k]); m.AppendTriangle(bot, ring[lat - 2][k], ring[lat - 2][i]); }
        for (int j = 0; j < lat - 2; ++j) for (int i = 0; i < lon; ++i) { int k = (i + 1) % lon; m.AppendTriangle(ring[j][i], ring[j + 1][i], ring[j + 1][k]); m.AppendTriangle(ring[j][i], ring[j + 1][k], ring[j][k]); }
        return m;
    }

    static void Reduce(string name, DMesh3 input, int target, int runs, Regex only)
    {
        if (only != null && !only.IsMatch(name)) return;
        Run(name, input, runs, (mesh) => {
            var r = new Reducer(mesh) { PreventSelfIntersections = true };
            r.ReduceToTriangleCount(target);
            return -1;
        });
    }

    // the settings of `g3cli remesh` (tools/g3cli/Commands.cs): smoothing 0.5, projection onto the input, boundary and
    // 30 degree creases kept; target edge length: factor times the mean edge length of the input
    static void Remesh(string name, DMesh3 input, double factor, int passes, bool prevent, int runs, Regex only)
    {
        if (only != null && !only.IsMatch(name)) return;
        double target = factor * MeanEdge(input);
        Run(name, input, runs, (mesh) => {
            var r = new Remesher(mesh) { MinTriangleQuality = 0, SmoothSpeedT = 0.5, PreventSelfIntersections = prevent };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(target);
            for (int k = 0; k < passes; ++k)
                r.BasicRemeshPass();
            return r.SelfIntersectionsRejected;
        });
    }

    static void Boolean(string name, DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, int runs, Regex only)
    {
        if (only != null && !only.IsMatch(name)) return;
        Run(name, a, runs, (mesh) => {
            bool serial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var e = new ExactMeshBoolean(mesh, b, op);
                if (e.Compute() == false) throw new Exception(name + ": boolean failed");
                // (the fingerprint of the result)
                mesh.Copy(e.Result);
            } finally { gParallel.SerialOnThisThread = serial; }
            return -1;
        });
    }

    static void Run(string name, DMesh3 input, int runs, Func<DMesh3, int> op)
    {
        var times = new List<double>();
        string print = null; int tris = 0, rejected = 0;
        for (int k = 0; k < runs; ++k) {
            DMesh3 mesh = new DMesh3(input);
            ResetStats();
#if TRITRI_PROBE
            TriTriProbeRun.Begin();
#endif
            var sw = Stopwatch.StartNew();
#if TRITRI_PROBE
            // (serial, so that the probe's per-site times add up to the wall time)
            gParallel.SerialOnThisThread = true;
#endif
            rejected = op(mesh);
            times.Add(sw.Elapsed.TotalMilliseconds);
            string p = Fingerprint(mesh);
            if (print != null && p != print)
                throw new Exception($"{name}: run {k} differs from run 0");
            print = p; tris = mesh.TriangleCount;
        }
        Console.WriteLine($"| {name} | {input.TriangleCount} | {tris} | {(rejected < 0 ? "" : rejected.ToString())} | {times.Min():F0} | " +
            $"{string.Join(", ", times.Select(t => t.ToString("F0")))} | {print} |");
        string stats = Stats();
        if (stats != null)
            Console.WriteLine($"|   {name} predicates (last run) | {stats} | | | | | |");
#if TRITRI_PROBE
        TriTriProbeRun.Report(name, times[times.Count - 1], () => op(new DMesh3(input)));
#endif
    }

    static void ResetStats() { PredicateStats.Reset(); }

    static string Stats()
    {
        if (PredicateStats.Enabled == false) return null;
        var s = new List<string>();
        foreach (var k in new[] { PredicateStats.Kind.Orient2d, PredicateStats.Kind.Orient3d }) {
            long calls = PredicateStats.Calls((int)k), exact = PredicateStats.ExactStages((int)k);
            s.Add($"{PredicateStats.Names[(int)k]} {calls} calls, {exact} exact ({(calls > 0 ? 100.0 * exact / calls : 0):F1} %)");
        }
        return string.Join("; ", s);
    }

    // FNV-1a over the bits of every vertex coordinate and every triangle, in index order (compact meshes only differ
    // if the operations differ)
    static string Fingerprint(DMesh3 mesh)
    {
        ulong h = 14695981039346656037UL;
        void add(long v) { for (int i = 0; i < 8; ++i) { h ^= (ulong)((v >> (8 * i)) & 0xff); h *= 1099511628211UL; } }
        foreach (int vid in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(vid);
            add(vid); add(BitConverter.DoubleToInt64Bits(p.x)); add(BitConverter.DoubleToInt64Bits(p.y)); add(BitConverter.DoubleToInt64Bits(p.z));
        }
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            add(tid); add(t.a); add(t.b); add(t.c);
        }
        return h.ToString("x16");
    }

    static double MeanEdge(DMesh3 m)
    {
        double sum = 0; int n = 0;
        foreach (int eid in m.EdgeIndices()) {
            Index2i ev = m.GetEdgeV(eid);
            sum += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); n++;
        }
        return sum / n;
    }

    // ---- inputs (procedural) ----

    // the plate of the review harness of #239: spacing 1, z = 0, the jitter is the full width (0.5: +-0.25 per axis),
    // boundary vertices not moved in the direction across the boundary (exactly as given, including the order of the
    // random numbers)
    static DMesh3 HarnessPlate(int n, double jitter = 0, int seed = 1)
    {
        var r = new Random(seed); var m = new DMesh3();
        for (int j = 0; j <= n; j++) for (int i = 0; i <= n; i++) {
            double dx = (i > 0 && i < n) ? jitter * (r.NextDouble() - .5) : 0;
            double dy = (j > 0 && j < n) ? jitter * (r.NextDouble() - .5) : 0;
            m.AppendVertex(new Vector3d(i + dx, j + dy, 0));
        }
        for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
            int a = i + j * (n + 1), b = a + 1, c = a + n + 2, d = a + n + 1;
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
        }
        return m;
    }

    static DMesh3 HarnessTilt(DMesh3 m)
    {
        var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0);
        var c = new DMesh3(m);
        foreach (int v in c.VertexIndices()) c.SetVertex(v, q * c.GetVertex(v));
        return c;
    }

    // n x n cells of size 1 in the plane z = 0, integer coordinates, two triangles per cell
    static DMesh3 Plate(int n)
    {
        return JitterPlate(n, 0, 0);
    }

    // n x n cells of size 1 in the plane z = 0, interior vertices moved by up to +-jitter in x and y
    static DMesh3 JitterPlate(int n, double jitter, int seed)
    {
        var rand = new Random(seed);
        var mesh = new DMesh3();
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) {
                double x = i, y = j;
                if (jitter > 0 && i > 0 && j > 0 && i < n && j < n) {
                    x += jitter * (2 * rand.NextDouble() - 1);
                    y += jitter * (2 * rand.NextDouble() - 1);
                }
                mesh.AppendVertex(new Vector3d(x, y, 0));
            }
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                int a = i + j * (n + 1), b = a + 1, c = a + n + 2, d = a + n + 1;
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            }
        return mesh;
    }

    // rotated out of every axis plane (no coordinate stays constant over a triangle)
    static DMesh3 Tilted(DMesh3 m)
    {
        var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37);
        DMesh3 r = new DMesh3(m);
        foreach (int vid in r.VertexIndices())
            r.SetVertex(vid, q * r.GetVertex(vid));
        return r;
    }

    static DMesh3 BumpySphere(int edgeVertices)
    {
        DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        foreach (int vid in m.VertexIndices()) {
            Vector3d p = m.GetVertex(vid);
            m.SetVertex(vid, p * (1 + 0.1 * Math.Sin(5 * p.x + 1) * Math.Cos(4 * p.y - 0.5) + 0.05 * Math.Sin(9 * p.z)));
        }
        return m;
    }

    static DMesh3 Moved(DMesh3 m, Vector3d d)
    {
        var c = new DMesh3(m);
        foreach (int v in c.VertexIndices()) c.SetVertex(v, c.GetVertex(v) + d);
        return c;
    }

    static DMesh3 Scaled(DMesh3 m, double s)
    {
        var c = new DMesh3(m);
        foreach (int v in c.VertexIndices()) c.SetVertex(v, s * c.GetVertex(v));
        return c;
    }

    // a closed slab: the plate (z = 0, normals down after the flip) and a copy at z = 1, joined along the boundary
    static DMesh3 Slab(DMesh3 plate)
    {
        var m = new DMesh3();
        int nv = plate.MaxVertexID;
        foreach (int v in plate.VertexIndices()) m.AppendVertex(plate.GetVertex(v));
        foreach (int v in plate.VertexIndices()) m.AppendVertex(plate.GetVertex(v) + new Vector3d(0, 0, 1));
        foreach (int t in plate.TriangleIndices()) {
            Index3i tr = plate.GetTriangle(t);
            m.AppendTriangle(tr.a, tr.c, tr.b);
            m.AppendTriangle(tr.a + nv, tr.b + nv, tr.c + nv);
        }
        foreach (int e in plate.BoundaryEdgeIndices()) {
            Index2i ev = plate.GetOrientedBoundaryEdgeV(e);
            m.AppendTriangle(ev.a, ev.b, ev.b + nv);
            m.AppendTriangle(ev.a, ev.b + nv, ev.a + nv);
        }
        return m;
    }

    // a closed box with regular grids on its faces: every triangle lies in an axis plane
    static DMesh3 GridBox(int edgeVertices)
    {
        return new GridBox3Generator() { EdgeVertices = edgeVertices, Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10)) }.Generate().MakeDMesh();
    }
}
