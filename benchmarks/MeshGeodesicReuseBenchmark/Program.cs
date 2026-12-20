using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;
using gs;

/// <summary>
/// Interleaved-ready benchmark for MeshGeodesicPath triangulation reuse (#2970).
/// Runs a closed-form flat-grid canary (exact diagonal 1000.0 m) first and exits with code 2 if wrong.
/// Pass one or more --mesh &lt;file&gt; arguments to measure real meshes (e.g. Thingi10K STLs outside the repo);
/// with no --mesh arguments it measures a procedural 720k-triangle terrain grid and 125k-triangle irregular grid.
/// </summary>
class Program
{
    static readonly CultureInfo CI = CultureInfo.InvariantCulture;

    static int Main(string[] args)
    {
        string commit = "unknown";
        string tag = "run";
        string jsonlPath = null;
        var meshes = new List<string>();
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--commit" && i + 1 < args.Length) commit = args[++i];
            else if (args[i] == "--tag" && i + 1 < args.Length) tag = args[++i];
            else if (args[i] == "--jsonl" && i + 1 < args.Length) jsonlPath = args[++i];
            else if (args[i] == "--mesh" && i + 1 < args.Length) meshes.Add(args[++i]);
            else {
                Console.Error.WriteLine("usage: MeshGeodesicReuseBenchmark [--commit SHA] [--tag LABEL] [--jsonl OUT] [--mesh FILE ...]");
                return 1;
            }
        }

        Console.WriteLine($"[{tag}] commit={commit}");

        // 1. Canary: exact diagonal on a flat 100x100 grid (10 m spacing), (0,0) -> (80,60) = 1000.0 m.
        if (!RunCanary()) return 2;

        using StreamWriter jsonl = jsonlPath != null ? new StreamWriter(jsonlPath, append: true) : null;

        if (meshes.Count > 0) {
            foreach (string path in meshes) {
                DMesh3 mesh = LoadMesh(path);
                string name = Path.GetFileNameWithoutExtension(path);
                if (mesh == null || mesh.TriangleCount == 0) {
                    Console.Error.WriteLine($"SKIP {name}: failed to load {path}");
                    continue;
                }
                RunRealMesh(commit, name, mesh, jsonl);
            }
        } else {
            var grid720k = MakeGrid(600, 10.0, jitter: false, seed: 1);
            RunGrid(commit, $"grid720k({grid720k.TriangleCount})", grid720k, 601, 300, 300, new[] { 2, 20, 200 }, jsonl);
            var irr125k = MakeGrid(250, 10.0, jitter: true, seed: 2);
            RunGrid(commit, $"irr125k({irr125k.TriangleCount})", irr125k, 251, 125, 125, new[] { 2, 20, 80 }, jsonl);
        }
        return 0;
    }

    static bool RunCanary()
    {
        var grid = MakeFlatGrid(100, 10.0);
        int a = 0;
        int b = 60 * 101 + 80;
        const double expected = 1000.0;
        var g = new MeshGeodesicPath(grid);
        var st1 = g.Compute(a, b);
        long bits1 = BitConverter.DoubleToInt64Bits(g.Length);
        int flips1 = g.Flips;
        double len1 = g.Length;

        var st2 = g.Compute(a, b);
        long bits2 = BitConverter.DoubleToInt64Bits(g.Length);
        bool ok = st1 == GeodesicPathStatus.Success && st2 == GeodesicPathStatus.Success
            && Math.Abs(len1 - expected) <= 1e-9
            && bits1 == bits2 && flips1 == g.Flips;
        Console.WriteLine(string.Format(CI,
            "CANARY flat_diag_1000m: {0} len={1:F12} (expected {2:F1}) bits=0x{3:X16} flips={4} repeat_exact={5}",
            ok ? "OK" : "FAIL", len1, expected, (ulong)bits1, flips1, bits1 == bits2));
        return ok;
    }

    static DMesh3 MakeFlatGrid(int n, double h)
    {
        var m = new DMesh3();
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i)
                m.AppendVertex(new Vector3d(i * h, j * h, 0.0));
        int stride = n + 1;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                int a = j * stride + i, b = a + 1, c = a + stride + 1, d = a + stride;
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
        return m;
    }

    static DMesh3 MakeGrid(int n, double h, bool jitter, int seed)
    {
        var rng = new Random(seed);
        var m = new DMesh3();
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) {
                bool inner = jitter && i > 0 && j > 0 && i < n && j < n;
                double dx = inner ? 0.3 * h * (rng.NextDouble() - 0.5) : 0;
                double dy = inner ? 0.3 * h * (rng.NextDouble() - 0.5) : 0;
                double x = i * h + dx, y = j * h + dy;
                double z = 25.0 * Math.Sin(0.015 * x) * Math.Cos(0.012 * y) + 12.0 * Math.Sin(0.004 * (x + y));
                m.AppendVertex(new Vector3d(x, y, z));
            }
        int stride = n + 1;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                int a = j * stride + i, b = a + 1, c = a + stride + 1, d = a + stride;
                if (!jitter || rng.Next(2) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
            }
        return m;
    }

    static DMesh3 LoadMesh(string file)
    {
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
        DMesh3 a = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
        return new DMesh3(a, bCompact: true);
    }

    static (int src, List<(int dst, int hops)> targets) PickBfsTargets(DMesh3 mesh)
    {
        var cc = new MeshConnectedComponents(mesh);
        cc.FindConnectedT();
        int largestIdx = 0;
        for (int i = 1; i < cc.Components.Count; ++i)
            if (cc.Components[i].Indices.Length > cc.Components[largestIdx].Indices.Length)
                largestIdx = i;
        int seedTri = cc.Components[largestIdx].Indices[0];
        int src = mesh.GetTriangle(seedTri).a;

        var dist = new int[mesh.MaxVertexID];
        Array.Fill(dist, -1);
        var order = new List<int>();
        var q = new Queue<int>();
        dist[src] = 0;
        q.Enqueue(src);
        while (q.Count > 0) {
            int u = q.Dequeue();
            order.Add(u);
            foreach (int v in mesh.VtxVerticesItr(u)) {
                if (dist[v] != -1) continue;
                dist[v] = dist[u] + 1;
                q.Enqueue(v);
            }
        }
        int maxHops = order.Count > 0 ? dist[order[order.Count - 1]] : 0;
        int PickAtHop(int desired, int offset)
        {
            int targetH = Math.Clamp(desired, 1, Math.Max(1, maxHops));
            int found = -1, seen = 0;
            for (int i = order.Count - 1; i >= 1; --i) {
                int v = order[i];
                if (dist[v] == targetH) {
                    found = v;
                    if (seen++ == offset) return v;
                }
            }
            if (found >= 0) return found;
            return order[Math.Clamp(order.Count - 1 - offset, 1, order.Count - 1)];
        }

        int hShort = Math.Min(3, Math.Max(1, maxHops / 6));
        int hMed = Math.Min(15, Math.Max(hShort + 1, maxHops / 3));
        int hLong = Math.Min(50, Math.Max(hMed + 1, (2 * maxHops) / 3));
        var targets = new List<(int dst, int hops)>();
        foreach (var (h, off) in new[] { (hShort, 0), (hShort, 1), (hMed, 0), (hMed, 1), (hLong, 0), (hLong, 1) }) {
            int v = PickAtHop(h, off);
            targets.Add((v, dist[v]));
        }
        return (src, targets);
    }

    static void RunRealMesh(string commit, string name, DMesh3 mesh, StreamWriter jsonl)
    {
        var (src, targets) = PickBfsTargets(mesh);
        // Warm up JIT once on a separate short instance.
        new MeshGeodesicPath(mesh).Compute(src, targets[0].dst);

        var g = new MeshGeodesicPath(mesh);
        double firstMs = 0, sumRest = 0, minRest = double.MaxValue, maxRest = 0;
        for (int q = 0; q < targets.Count; ++q) {
            var (dst, hops) = targets[q];
            var sw = Stopwatch.StartNew();
            GeodesicPathStatus st = g.Compute(src, dst);
            sw.Stop();
            double ms = sw.Elapsed.TotalMilliseconds;
            if (q == 0) firstMs = ms;
            else {
                sumRest += ms;
                if (ms < minRest) minRest = ms;
                if (ms > maxRest) maxRest = ms;
            }
            ulong bits = (ulong)BitConverter.DoubleToInt64Bits(g.Length);
            jsonl?.WriteLine(JsonSerializer.Serialize(new {
                commit,
                model = name,
                tris = mesh.TriangleCount,
                verts = mesh.VertexCount,
                query = q,
                hops,
                src,
                dst,
                ms,
                status = st.ToString(),
                length_bits = bits.ToString("X16", CI),
                length = g.Length,
                flips = g.Flips,
                iterations = g.Iterations,
                path_verts = g.PathVertices.Count
            }));
        }
        double restAvg = targets.Count > 1 ? sumRest / (targets.Count - 1) : firstMs;
        Console.WriteLine(string.Format(CI,
            "MODEL {0,-10} tris={1,7} verts={2,7}  call1={3,7:F2}ms  rest_avg={4,7:F2}ms (min={5,6:F2}, max={6,6:F2})",
            name, mesh.TriangleCount, mesh.VertexCount, firstMs, restAvg, minRest, maxRest));
    }

    static void RunGrid(string commit, string label, DMesh3 mesh, int stride, int centerRow, int centerCol, int[] steps, StreamWriter jsonl)
    {
        int c = centerRow * stride + centerCol;
        new MeshGeodesicPath(mesh).Compute(c, c + 1);
        foreach (int k in steps) {
            double firstMs = 0, sumRest = 0, minRest = double.MaxValue, maxRest = 0;
            double lenCheck = 0;
            int flipsCheck = 0;
            var g = new MeshGeodesicPath(mesh);
            for (int rep = 0; rep < 6; ++rep) {
                int dst = c + k * (rep % 2 == 0 ? 1 : -1) + (rep / 2) * stride;
                var sw = Stopwatch.StartNew();
                var st = g.Compute(c, dst);
                sw.Stop();
                double ms = sw.Elapsed.TotalMilliseconds;
                if (rep == 0) { firstMs = ms; lenCheck = g.Length; flipsCheck = g.Flips; }
                else {
                    sumRest += ms;
                    if (ms < minRest) minRest = ms;
                    if (ms > maxRest) maxRest = ms;
                }
                ulong bits = (ulong)BitConverter.DoubleToInt64Bits(g.Length);
                jsonl?.WriteLine(JsonSerializer.Serialize(new {
                    commit,
                    model = $"{label}_{k * 10}m",
                    tris = mesh.TriangleCount,
                    verts = mesh.VertexCount,
                    query = rep,
                    hops = k,
                    src = c,
                    dst,
                    ms,
                    status = st.ToString(),
                    length_bits = bits.ToString("X16", CI),
                    length = g.Length,
                    flips = g.Flips,
                    iterations = g.Iterations,
                    path_verts = g.PathVertices.Count
                }));
                if (st != GeodesicPathStatus.Success && st != GeodesicPathStatus.NotConverged)
                    throw new InvalidOperationException($"unexpected status {st}");
            }
            Console.WriteLine(string.Format(CI,
                "{0,-18} {1,4}m  call1={2,7:F1}ms  rest_avg={3,7:F2}ms (min={4,6:F2}, max={5,6:F2})  len={6:F4}  flips={7}",
                label, k * 10, firstMs, sumRest / 5.0, minRest, maxRest, lenCheck, flipsCheck));
        }
    }
}
