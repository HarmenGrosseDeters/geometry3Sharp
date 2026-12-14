using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

// Pre-registered check of docs/design/TERRAIN_BASINS.md section 6 (H1 to H4 and the kill rule). The terrain is never committed:
//   canary                      the checks on a pyramid pit with a known volume curve and on a random rimmed terrain
//   tiles <dir> [eps ...]       the checks on every .tif of a directory (DGM1 tiles), plain grid and TerrainGridTin at each epsilon (default 0.1 0.5)
// Exit code 1 on any mismatch or on a broken kill rule. The log names the commit (GITHUB_SHA or git rev-parse HEAD).
static class Program
{
    static int failures;
    static void Fail(string msg) { ++failures; Console.WriteLine("  MISMATCH: " + msg); }

    static int Main(string[] args)
    {
        Console.WriteLine("commit: " + Commit());
        string mode = args.Length > 0 ? args[0] : "canary";
        if (mode == "canary") { Canary(); }
        else if (mode == "tiles" && args.Length > 1) {
            var eps = args.Skip(2).Select(a => double.Parse(a, System.Globalization.CultureInfo.InvariantCulture)).ToList();
            if (eps.Count == 0) { eps.Add(0.1); eps.Add(0.5); }
            Canary();   // the run is invalid if the canary is wrong
            if (failures > 0) { Console.WriteLine("canary FAILED: run invalid"); return 1; }
            foreach (string path in Directory.GetFiles(args[1], "*.tif").OrderBy(p => p, StringComparer.Ordinal)) Tile(path, eps);
        } else if (mode == "speed") { Speed(); }
        else { Console.WriteLine("usage: canary | speed | tiles <dir> [epsilon ...]"); return 2; }
        Console.WriteLine(failures == 0 ? "RESULT: all hypotheses held" : "RESULT: " + failures + " mismatches");
        return failures == 0 ? 0 : 1;
    }

    // the speed rule (20 s per operation, 2 s for 10^6 vertices) on procedural terrains: a 1000 x 1000 sine grid and a staircase of 10^5 nested basins
    static void Speed()
    {
        int n = 1000;
        var m = new DMesh3();
        for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) m.AppendVertex(new Vector3d(i, j, 20 * Math.Sin(i * 0.05) * Math.Cos(j * 0.07) + 3 * Math.Sin(i * 0.9 + j * 0.4)));
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { int a = j * (n + 1) + i, b = a + 1, c = b + n + 1, d = a + n + 1; m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
        var sw = Stopwatch.StartNew();
        var t = new TerrainBasins { Terrain = m }; bool ok = t.Compute();
        Console.WriteLine("sine grid 10^6 vertices: Compute " + ok + " " + sw.Elapsed.TotalSeconds.ToString("F2") + " s, " + t.Nodes.Count + " nodes");
        sw.Restart(); long acc = 0;
        for (int v = 0; v < m.MaxVertexID; v += 10) acc += t.NodeAtLevel(v, 5.0);
        Console.WriteLine("  10^5 NodeAtLevel: " + sw.Elapsed.TotalSeconds.ToString("F2") + " s (" + acc + ")");
        int D = 100000, nx = 2 * D;
        var s = new DMesh3();
        for (int j = 0; j <= 2; ++j) for (int i = 0; i <= nx; ++i) s.AppendVertex(new Vector3d(i, j, (j != 1 || i == 0 || i == nx) ? 1e9 : ((i & 1) == 1 ? 0.0 : i / 2.0)));
        for (int j = 0; j < 2; ++j) for (int i = 0; i < nx; ++i) { int a = j * (nx + 1) + i, b = a + 1, c = b + nx + 1, d = a + nx + 1; s.AppendTriangle(a, b, c); s.AppendTriangle(a, c, d); }
        sw.Restart();
        var ts = new TerrainBasins { Terrain = s }; ok = ts.Compute();
        Console.WriteLine("staircase of " + D + " nested basins: Compute " + ok + " " + sw.Elapsed.TotalSeconds.ToString("F2") + " s");
        sw.Restart(); acc = 0;
        for (int i = 1; i < nx; i += 2) acc += ts.NodeAtLevel((nx + 1) + i, D / 2 + 0.5);
        Console.WriteLine("  " + D + " NodeAtLevel: " + sw.Elapsed.TotalSeconds.ToString("F2") + " s (" + acc + ")");
    }

    static string Commit()
    {
        string sha = Environment.GetEnvironmentVariable("GITHUB_SHA");
        if (!string.IsNullOrEmpty(sha)) return sha;
        try {
            var p = Process.Start(new ProcessStartInfo("git", "rev-parse HEAD") { RedirectStandardOutput = true, UseShellExecute = false });
            string o = p.StandardOutput.ReadToEnd().Trim(); p.WaitForExit(); return o;
        } catch { return "unknown"; }
    }

    // ------------------------------------------------------------------ canary

    static void Canary()
    {
        Console.WriteLine("canary: pyramid pit, volume below h is 4 h^3 / 3");
        var m = new DMesh3();
        int c = m.AppendVertex(new Vector3d(0, 0, 0));
        int[] r = { m.AppendVertex(new Vector3d(1, 1, 1)), m.AppendVertex(new Vector3d(-1, 1, 1)), m.AppendVertex(new Vector3d(-1, -1, 1)), m.AppendVertex(new Vector3d(1, -1, 1)) };
        for (int i = 0; i < 4; ++i) m.AppendTriangle(c, r[i], r[(i + 1) % 4]);
        var b = new TerrainBasins { Terrain = m };
        if (!b.Compute()) { Fail("canary compute: " + b.Message); return; }
        int leaf = b.Nodes.First(n => n.IsLeaf && !n.IsOutside).Id;
        foreach (double h in new[] { 0.1, 0.5, 0.9 })
            if (Math.Abs(b.VolumeBelow(leaf, h) - 4.0 * h * h * h / 3.0) > 1e-14) Fail("pyramid volume at " + h);
        if (b.Nodes[leaf].SpillLevel != 1.0) Fail("pyramid spill level");

        Console.WriteLine("canary: random rimmed terrain against the brute-force oracle");
        var rnd = new Random(7);
        int n = 40;
        var z = new double[(n + 1) * (n + 1)];
        for (int i = 0; i < z.Length; ++i) z[i] = rnd.Next(0, 50);
        var g = new HeightGrid(z, n + 1, n + 1, 0, 0, 1);
        for (int i = 0; i <= n; ++i) { g[i, 0] = g[i, n] = g[0, i] = g[n, i] = 60; }
        Check("canary-random", g.BuildMesh(), 12, 50, 0);
    }

    // ------------------------------------------------------------------ tiles

    static void Tile(string path, List<double> eps)
    {
        var res = HeightGridReader.ReadGeoTiffFile(path);
        string name = Path.GetFileName(path);
        if (res.Status != HeightGridStatus.Ok) { Fail(name + ": read " + res.Status + " " + res.Message); return; }
        HeightGrid grid = res.Grid;
        Console.WriteLine($"{name}: {grid.NX} x {grid.NY}, {grid.ValidNodeCount()} valid nodes");
        Check(name + " plain", grid.BuildMesh(), 6, 50, 1);
        foreach (double e in eps) {
            var tin = new TerrainGridTin { Grid = grid, Epsilon = e };
            if (!tin.Compute()) { Fail($"{name} TIN eps {e}: {tin.Status} {tin.Message}"); continue; }
            Check($"{name} tin eps {e}", tin.Result, 8, 50, 2);
        }
    }

    // ------------------------------------------------------------------ the checks on one mesh

    static void Check(string label, DMesh3 mesh, int basinsToCheck, int levelsPerBasin, int seed)
    {
        long mem0 = GC.GetTotalMemory(true);
        var sw = Stopwatch.StartNew();
        var b = new TerrainBasins { Terrain = mesh };
        bool ok = b.Compute();
        sw.Stop();
        long mem1 = GC.GetTotalMemory(false);
        if (!ok) { Fail(label + ": compute " + b.Status + " " + b.Message); return; }
        int nv = mesh.VertexCount;
        double secPerM = sw.Elapsed.TotalSeconds / Math.Max(1e-9, nv / 1e6);
        double mb = (mem1 - mem0) / 1048576.0;
        Console.WriteLine($"  {label}: {nv} vertices, {b.LeafCount} basins, {sw.Elapsed.TotalSeconds:F2} s ({secPerM:F2} s per 10^6 vertices), about {mb:F0} MB");
        if (nv >= 100000 && secPerM > 2.0) Fail(   // small meshes measure JIT time, not the algorithm
$"{label}: {secPerM:F2} s per 10^6 vertices exceeds the 2 s kill rule (one core)");
        if (mb > 500.0) Fail($"{label}: {mb:F0} MB exceeds the 500 MB kill rule");

        var o = new Oracle(mesh);
        var rnd = new Random(1234 + seed);
        var leaves = b.Nodes.Where(x => x.IsLeaf && !x.IsOutside).Select(x => x.Id).ToList();
        // basins with a real spill (not draining at once), a deterministic sample
        var pick = leaves.Where(l => !double.IsInfinity(b.Nodes[l].SpillLevel) && b.Nodes[l].SpillLevel > b.Nodes[l].MinHeight).OrderBy(_ => rnd.Next()).Take(basinsToCheck).ToList();
        int h1 = 0, h2 = 0;
        foreach (int leaf in pick) {
            TerrainBasinNode nd = b.Nodes[leaf];
            // H2: spill vertex and level from the minimax search
            int sv = o.SpillVertexOfMinimum(nd.MinVertex);
            if (sv != nd.SpillVertex || (sv >= 0 && o.Z[sv] != nd.SpillLevel)) Fail($"{label} basin {leaf}: spill vertex {nd.SpillVertex} level {nd.SpillLevel} against minimax {sv}");
            ++h2;
            // H1: the vertex set at levels between the minimum and the spill level
            for (int k = 1; k <= levelsPerBasin; ++k) {
                double level = nd.MinHeight + (nd.SpillLevel - nd.MinHeight) * k / (levelsPerBasin + 1.0);
                HashSet<int> comp = o.Component(nd.MinVertex, level);
                int viaTree = 0;
                int target = b.NodeAtLevel(nd.MinVertex, level);
                bool same = true;
                foreach (int v in mesh.VertexIndices()) {
                    if (!(o.Z[v] < level)) continue;
                    bool inTree = b.NodeAtLevel(v, level) == target;
                    if (inTree) ++viaTree;
                    if (inTree != comp.Contains(v)) { same = false; break; }
                }
                if (!same || viaTree != comp.Count) { Fail($"{label} basin {leaf} level {level}: vertex set differs (flood {comp.Count}, tree {viaTree})"); break; }
                ++h1;
            }
            // H3: volume against the decimal closed form of the same triangles (a rounding check; the formula itself is checked by the test suite against exact rationals)
            double lv = nd.MinHeight + (nd.SpillLevel - nd.MinHeight) * 0.5;
            double vol = b.VolumeBelow(leaf, lv);
            decimal refVol = o.DecimalVolume(o.Component(nd.MinVertex, lv), lv);
            double rel = Math.Abs(vol - (double)refVol) / Math.Max(1e-12, Math.Abs((double)refVol));
            if (rel > 1e-9) Fail($"{label} basin {leaf}: volume {vol} against {refVol} (relative {rel:E2})");
        }
        Console.WriteLine($"    H1 {h1} level checks, H2 {h2} spill checks, H3 {pick.Count} volumes");
        // H4: connected volume against the plane volume at a level that fills the biggest sampled basin halfway (the unreachable depressions are the difference)
        if (pick.Count > 0) {
            int big = pick.OrderByDescending(l => b.Capacity(l)).First();
            double lv = b.Nodes[big].MinHeight + (b.Nodes[big].SpillLevel - b.Nodes[big].MinHeight) * 0.5;
            double connected = b.VolumeBelow(big, lv);
            decimal plane = o.DecimalVolume(new HashSet<int>(mesh.VertexIndices().Where(v => o.Z[v] < lv)), lv);
            Console.WriteLine($"    H4 level {lv:F2}: connected {connected:F1} m3, plane {plane:F1} m3 (plane includes depressions the water cannot reach)");
            if ((decimal)connected > plane * 1.000000001m) Fail($"{label} H4: connected volume above the plane volume");
        }
    }

    // ------------------------------------------------------------------ oracle (independent of the library: BFS and Dijkstra over vertices and edges, decimal arithmetic)

    sealed class Oracle
    {
        public readonly double[] Z;
        readonly double[] X, Y;
        readonly List<int>[] adj;
        readonly bool[] boundary;
        readonly int[] order, pos;
        readonly List<(int a, int b, int c)> tris = new List<(int, int, int)>();

        public Oracle(DMesh3 mesh)
        {
            int V = mesh.MaxVertexID;
            Z = new double[V]; X = new double[V]; Y = new double[V];
            adj = new List<int>[V]; boundary = new bool[V];
            for (int v = 0; v < V; ++v) { adj[v] = new List<int>(); if (!mesh.IsVertex(v)) continue; Vector3d p = mesh.GetVertex(v); X[v] = p.x; Y[v] = p.y; Z[v] = p.z; }
            var edgeCount = new Dictionary<long, int>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tr = mesh.GetTriangle(t);
                tris.Add((tr.a, tr.b, tr.c));
                void E(int p, int q) { long k = p < q ? (long)p * V + q : (long)q * V + p; edgeCount[k] = edgeCount.TryGetValue(k, out int c) ? c + 1 : 1; }
                E(tr.a, tr.b); E(tr.b, tr.c); E(tr.c, tr.a);
            }
            foreach (var kv in edgeCount) {
                int p = (int)(kv.Key / V), q = (int)(kv.Key % V);
                adj[p].Add(q); adj[q].Add(p);
                if (kv.Value == 1) { boundary[p] = true; boundary[q] = true; }
            }
            order = Enumerable.Range(0, V).Where(v => adj[v].Count > 0).OrderBy(v => Z[v]).ThenBy(v => v).ToArray();
            pos = new int[V];
            for (int i = 0; i < V; ++i) pos[i] = -1;
            for (int i = 0; i < order.Length; ++i) pos[order[i]] = i;
        }

        bool IsLocalMin(int v) { foreach (int u in adj[v]) if (pos[u] < pos[v]) return false; return true; }

        public HashSet<int> Component(int start, double level)
        {
            var set = new HashSet<int>();
            if (!(Z[start] < level)) return set;
            var q = new Queue<int>(); q.Enqueue(start); set.Add(start);
            while (q.Count > 0) {
                int v = q.Dequeue();
                foreach (int u in adj[v]) if (Z[u] < level && set.Add(u)) q.Enqueue(u);
            }
            return set;
        }

        /// <summary> minimax path search in the vertex order: the first other local minimum or boundary vertex reached; the spill vertex is the highest vertex on the best path </summary>
        public int SpillVertexOfMinimum(int m)
        {
            if (boundary[m]) return m;
            var best = new Dictionary<int, int> { [m] = pos[m] };
            var pq = new PriorityQueue<int, int>();
            pq.Enqueue(m, pos[m]);
            var done = new HashSet<int>();
            while (pq.TryDequeue(out int v, out int key)) {
                if (!done.Add(v)) continue;
                if (v != m && (IsLocalMin(v) || boundary[v])) return order[key];
                foreach (int u in adj[v]) {
                    int k = Math.Max(key, pos[u]);
                    if (!best.TryGetValue(u, out int old) || k < old) { best[u] = k; pq.Enqueue(u, k); }
                }
            }
            return -1;
        }

        /// <summary> decimal closed form of the volume between the plane and the triangles whose three vertices lie in <paramref name="inside"/> or that touch it, below the level </summary>
        public decimal DecimalVolume(HashSet<int> inside, double level)
        {
            decimal h = (decimal)level, total = 0m;
            foreach (var (a, b, c) in tris) {
                if (!(inside.Contains(a) || inside.Contains(b) || inside.Contains(c))) continue;
                decimal area = Math.Abs((decimal)(X[b] - X[a]) * (decimal)(Y[c] - Y[a]) - (decimal)(Y[b] - Y[a]) * (decimal)(X[c] - X[a])) / 2m;
                decimal[] zs = { (decimal)Z[a], (decimal)Z[b], (decimal)Z[c] };
                Array.Sort(zs);
                decimal z1 = zs[0], z2 = zs[1], z3 = zs[2];
                if (!(h > z1)) continue;
                if (h <= z2) { decimal s = (h - z1) / (z2 - z1), u = (h - z1) / (z3 - z1); total += area * s * u * (h - z1) / 3m; }
                else if (h < z3) { decimal p = (z3 - h) / (z3 - z1), q = (z3 - h) / (z3 - z2); total += area * (h - (z1 + z2 + z3) / 3m) + area * p * q * (z3 - h) / 3m; }
                else total += area * (h - (z1 + z2 + z3) / 3m);
            }
            return total;
        }
    }
}
