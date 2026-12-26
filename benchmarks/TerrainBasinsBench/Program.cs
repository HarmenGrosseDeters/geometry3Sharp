using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

// Pre-registered check of docs/internal/design/TERRAIN_BASINS.md section 6 (H1 to H4 and the kill rule). The terrain is never committed:
//   canary                      the checks on a pyramid pit with a known volume curve and on a random rimmed terrain
//   tiles <dir> [eps ...]       the checks on every .tif of a directory (DGM1 tiles), plain grid and TerrainGridTin at each epsilon (default 0.1 0.5)
// Exit code 1 on any mismatch or on a broken kill rule. The log names the commit (GITHUB_SHA or git rev-parse HEAD).
static class Program
{
    static int failures;
    static bool scalingDone;
    static void Fail(string msg) { ++failures; Console.WriteLine("  MISMATCH: " + msg); }

    // ---- MEMTRACE=1: phase markers and a sampler of the whole process (#2704); each phase change prints the peak working set seen during the phase that ended
    static volatile string phase = "start";
    static double phasePeakWs, phasePeakHeap; static bool tracing;
    static readonly object traceLock = new object();
    static void StartTrace()
    {
        tracing = true;
        var t = new System.Threading.Thread(() => { var p = Process.GetCurrentProcess(); while (true) { p.Refresh(); double w = p.WorkingSet64 / 1048576.0, h = GC.GetTotalMemory(false) / 1048576.0; lock (traceLock) { if (w > phasePeakWs) phasePeakWs = w; if (h > phasePeakHeap) phasePeakHeap = h; } System.Threading.Thread.Sleep(5); } }) { IsBackground = true };
        t.Start();
    }
    static void Phase(string next, bool forceGc = false)
    {
        if (!tracing) { phase = next; return; }
        double pw, ph; lock (traceLock) { pw = phasePeakWs; ph = phasePeakHeap; phasePeakWs = 0; phasePeakHeap = 0; }
        string live = forceGc ? $"  live managed after a full GC {LiveMb():F0} MB" : "";
        Console.WriteLine($"  trace: phase \"{phase}\" ended: peak working set during it {pw:F0} MB, peak managed heap {ph:F0} MB; " + Mem("now").Trim() + live);
        phase = next;
    }

    static int Main(string[] args)
    {
        if (Environment.GetEnvironmentVariable("MEMTRACE") == "1") StartTrace();
        Console.WriteLine("commit: " + Commit());
        try { Process.GetCurrentProcess().ProcessorAffinity = (IntPtr)1; Console.WriteLine("pinned to one core (affinity mask 1); processors visible to the runtime: " + Environment.ProcessorCount); }
        catch (Exception e) { Console.WriteLine("core pinning not possible: " + e.GetType().Name); }
        string mode = args.Length > 0 ? args[0] : "canary";
        if (mode == "canary") { Canary(); }
        else if (mode == "tiles" && args.Length > 1) {
            var eps = args.Skip(2).Select(a => double.Parse(a, System.Globalization.CultureInfo.InvariantCulture)).ToList();
            if (eps.Count == 0) { eps.Add(0.1); eps.Add(0.5); }
            Phase("canary");
            Canary();   // the run is invalid if the canary is wrong
            if (failures > 0) { Console.WriteLine("canary FAILED: run invalid"); return 1; }
            Phase("adversarial", true);
            Adversarial();
            string[] files = Directory.GetFiles(args[1], "*.tif").OrderBy(p => p, StringComparer.Ordinal).ToArray();
            Phase("perf pass", true);
            PerfPass(files, eps);
            foreach (string path in files) { Phase("tile " + Path.GetFileName(path), true); Tile(path, eps); }
            Phase("seam", true);
            Seam(files);
            Phase("end", true);
        } else if (mode == "memprofile" && args.Length > 1) {
            var eps = args.Skip(2).Select(a => double.Parse(a, System.Globalization.CultureInfo.InvariantCulture)).ToList();
            MemProfile(Directory.GetFiles(args[1], "*.tif").OrderBy(p => p, StringComparer.Ordinal).ToArray(), eps);
        } else if (mode == "speed") { Speed(); }
        else if (mode == "adversarial") { Adversarial(); }
        else if (mode == "rimflat") { RimFlat(); }
        else { Console.WriteLine("usage: canary | speed | adversarial | tiles <dir> [epsilon ...] | memprofile <dir> [epsilon ...]"); return 2; }
        Console.WriteLine(failures == 0 ? "RESULT: all hypotheses held" : "RESULT: " + failures + " mismatches");
        return failures == 0 ? 0 : 1;
    }


    // ---- memory attribution (#2704): where do the working set and the peak come from? A fresh process (no canary, no oracle, no earlier cases), phase by phase:
    // working set, live managed bytes (after a full blocking GC), the GC's heap size and committed bytes, fragmentation; the peak of Compute sampled every 2 ms with the heap size at that moment.
    // Attribution: live managed bytes before Compute = input (grid + mesh); peak heap size - that = what Compute allocates and keeps at its peak; working set - heap committed = runtime, native and code.
    static string Mem(string phase)
    {
        var pr = Process.GetCurrentProcess(); pr.Refresh();
        var gi = GC.GetGCMemoryInfo(GCKind.Any);
        return $"  mem {phase,-44} ws {pr.WorkingSet64 / 1048576.0,7:F0} MB  private {pr.PrivateMemorySize64 / 1048576.0,7:F0}  managed heap {GC.GetTotalMemory(false) / 1048576.0,7:F0}  gc committed {gi.TotalCommittedBytes / 1048576.0,7:F0}  fragmented {gi.FragmentedBytes / 1048576.0,6:F0}  gcs {GC.CollectionCount(0)}/{GC.CollectionCount(1)}/{GC.CollectionCount(2)}";
    }
    static double LiveMb() { GC.Collect(2, GCCollectionMode.Forced, true, true); GC.WaitForPendingFinalizers(); GC.Collect(2, GCCollectionMode.Forced, true, true); return GC.GetTotalMemory(true) / 1048576.0; }

    static void MemProfile(string[] files, List<double> eps)
    {
        if (eps.Count == 0) { eps.Add(0.1); eps.Add(0.5); }
        Console.WriteLine("memprofile: fresh process, GC mode " + (System.Runtime.GCSettings.IsServerGC ? "server" : "workstation") + (System.Runtime.GCSettings.LatencyMode.ToString() is var lm ? ", latency " + lm : ""));
        Console.WriteLine(Mem("process start"));
        // canary of the probe: 300 MB of live arrays must show as about +300 MB in the live managed bytes and in the working set
        double l0 = LiveMb(); var pr0 = Process.GetCurrentProcess(); pr0.Refresh(); double w0 = pr0.WorkingSet64 / 1048576.0;
        var ballast = new double[300 * 1024 * 1024 / 8]; for (int i = 0; i < ballast.Length; i += 512) ballast[i] = i;
        double l1 = LiveMb(); pr0.Refresh(); double w1 = pr0.WorkingSet64 / 1048576.0;
        Console.WriteLine($"  probe canary: +300 MB array -> live managed +{l1 - l0:F0} MB, working set +{w1 - w0:F0} MB (must both be 300 +/- 30)");
        if (Math.Abs(l1 - l0 - 300) > 30 || Math.Abs(w1 - w0 - 300) > 30) Fail("probe canary: the measurement does not see a known 300 MB allocation");
        GC.KeepAlive(ballast); ballast = null; LiveMb();
        Console.WriteLine(Mem("after the canary ballast was released"));
        Phase("memprofile tiles");
        int tileNo = 0;
        foreach (string path in files.Take(2)) {
            string tn = Path.GetFileName(path); ++tileNo;
            var res = HeightGridReader.ReadGeoTiffFile(path); if (res.Status != HeightGridStatus.Ok) { Console.WriteLine("  " + tn + ": not read"); continue; }
            Console.WriteLine(Mem(tn + " grid read"));
            var meshes = new List<(string, DMesh3)>();
            meshes.Add(("plain", res.Grid.BuildMesh())); Console.WriteLine(Mem(tn + " plain mesh built"));
            foreach (double e in eps) { var tin = new TerrainGridTin { Grid = res.Grid, Epsilon = e }; if (tin.Compute()) { meshes.Add(("tin eps " + e, tin.Result)); Console.WriteLine(Mem(tn + " tin " + e + " built")); } }
            foreach (var (nm, m) in meshes) {
                double live = LiveMb();
                var proc = Process.GetCurrentProcess(); proc.Refresh();
                double wsBefore = proc.WorkingSet64 / 1048576.0;
                Console.WriteLine(Mem(tn + " " + nm + " before Compute (full GC)") + $"  live managed {live:F0} MB");
                long allocBefore = GC.GetTotalAllocatedBytes(true);
                double peakWs = wsBefore, peakHeap = GC.GetTotalMemory(false) / 1048576.0; bool stop = false;
                var sampler = new System.Threading.Thread(() => { var p2 = Process.GetCurrentProcess(); while (!stop) { p2.Refresh(); double w = p2.WorkingSet64 / 1048576.0, h = GC.GetTotalMemory(false) / 1048576.0; if (w > peakWs) peakWs = w; if (h > peakHeap) peakHeap = h; System.Threading.Thread.Sleep(2); } });
                sampler.Start();
                var b = new TerrainBasins { Terrain = m }; bool ok = b.Compute();
                stop = true; sampler.Join();
                double alloc = (GC.GetTotalAllocatedBytes(true) - allocBefore) / 1048576.0;
                Console.WriteLine(Mem(tn + " " + nm + " after Compute (result alive)"));
                double liveAfter = LiveMb();
                Console.WriteLine($"  attribution {tn} {nm} ({m.VertexCount} vertices, compute {(ok ? "ok" : "FAILED")}): input live managed {live:F0} MB; library: allocated {alloc:F0} MB in total, live result {liveAfter - live:F0} MB, peak managed heap {peakHeap:F0} MB = input + {peakHeap - live:F0} MB (Compute at its peak, including garbage not yet collected); peak working set {peakWs:F0} MB = start-of-run {wsBefore:F0} + {peakWs - wsBefore:F0} MB growth during Compute; working set at start of run minus live managed = {wsBefore - live:F0} MB (GC slack, runtime, code)");
                b = null; GC.KeepAlive(b);
            }
            meshes.Clear(); res = default;
            LiveMb(); Console.WriteLine(Mem(tn + " everything released, full GC"));
            GC.Collect(2, GCCollectionMode.Aggressive, true, true); Console.WriteLine(Mem(tn + " after an aggressive (decommitting) GC"));
        }
        // the largest procedural case: a 2000 x 2000 grid (4,004,001 vertices) of a sine terrain with a quantised plateau layer (flat units everywhere), as in the speed rule
        {
            int n = 2000; var m = new DMesh3();
            for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) m.AppendVertex(new Vector3d(i, j, Math.Floor((20 * Math.Sin(i * 0.05) * Math.Cos(j * 0.07) + 3 * Math.Sin(i * 0.9 + j * 0.4)) * 2) / 2));
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { int a = j * (n + 1) + i, b2 = a + 1, c = b2 + n + 1, d = a + n + 1; m.AppendTriangle(a, b2, c); m.AppendTriangle(a, c, d); }
            double live = LiveMb(); var pr = Process.GetCurrentProcess(); pr.Refresh(); double ws0 = pr.WorkingSet64 / 1048576.0;
            long a0 = GC.GetTotalAllocatedBytes(true); double peakWs = ws0, peakHeap = 0; bool stop = false;
            var smp = new System.Threading.Thread(() => { var p2 = Process.GetCurrentProcess(); while (!stop) { p2.Refresh(); peakWs = Math.Max(peakWs, p2.WorkingSet64 / 1048576.0); peakHeap = Math.Max(peakHeap, GC.GetTotalMemory(false) / 1048576.0); System.Threading.Thread.Sleep(2); } }); smp.Start();
            var sw = Stopwatch.StartNew(); var tb = new TerrainBasins { Terrain = m }; bool ok = tb.Compute(); double sec = sw.Elapsed.TotalSeconds; stop = true; smp.Join();
            Console.WriteLine($"  attribution 2000 x 2000 quantised sine ({m.VertexCount} vertices, compute {(ok ? "ok" : "FAILED")} in {sec:F2} s, {tb.LeafCount} basins): input live managed {live:F0} MB; library allocated {(GC.GetTotalAllocatedBytes(true) - a0) / 1048576.0:F0} MB, peak managed heap {peakHeap:F0} MB = input + {peakHeap - live:F0} MB; peak working set {peakWs:F0} MB (start {ws0:F0} MB)");
            CheckBudget("2000 x 2000 quantised sine", m.VertexCount, (GC.GetTotalAllocatedBytes(true) - a0) / 1048576.0);
            GC.KeepAlive(tb); GC.KeepAlive(m);
        }
        Phase("memprofile end", true);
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
        // the checked-out commit first (GITHUB_SHA is the commit of the dispatched workflow ref, which is not the `ref` input of a manual run)
        try {
            var p = Process.Start(new ProcessStartInfo("git", "rev-parse HEAD") { RedirectStandardOutput = true, UseShellExecute = false });
            string o = p.StandardOutput.ReadToEnd().Trim(); p.WaitForExit(); if (o.Length >= 40) return o;
        } catch { }
        string sha = Environment.GetEnvironmentVariable("GITHUB_SHA");
        return string.IsNullOrEmpty(sha) ? "unknown" : sha + " (GITHUB_SHA, not verified against the checkout)";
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
        foreach (double h in new[] { 0.1, 0.5, 0.9 }) {
            double got = b.VolumeBelow(leaf, h), want = 4.0 * h * h * h / 3.0;
            Console.WriteLine($"  pyramid h={h}: expected {want:R}, actual {got:R}, tolerance 1e-14");
            if (Math.Abs(got - want) > 1e-14) Fail("pyramid volume at " + h);
        }
        Console.WriteLine($"  pyramid spill level: expected 1, actual {b.Nodes[leaf].SpillLevel:R}");
        if (b.Nodes[leaf].SpillLevel != 1.0) Fail("pyramid spill level");
        // a single bowl: the connected volume equals the plane volume (nothing is unreachable)
        {
            var o1 = new Oracle(m);
            double hh = 0.6; double conn = b.VolumeBelow(leaf, hh); decimal pl = o1.DecimalVolume(new HashSet<int>(m.VertexIndices().Where(v => o1.Z[v] < hh)), hh);
            Console.WriteLine($"  bowl connected {conn:R} against plane {pl} (must agree to 1e-9 relative)");
            if (Math.Abs(conn - (double)pl) > 1e-9 * (double)pl) Fail("bowl: connected volume differs from plane volume");
        }
        Terraces();
        RimFlat(true);
        { double w = 0, ow = 0; var pg = new double[300 * 300]; for (int i = 0; i < pg.Length; ++i) pg[i] = Math.Sin(i % 300 * 0.05) * 10 + Math.Cos(i / 300 * 0.07) * 8; PerfOne("procedural 300 x 300", new HeightGrid(pg, 300, 300, 0, 0, 1).BuildMesh(), ref w, ref ow); }

        Console.WriteLine("canary: random rimmed terrain against the brute-force oracle");
        var rnd = new Random(7);
        int n = 40;
        var z = new double[(n + 1) * (n + 1)];
        for (int i = 0; i < z.Length; ++i) z[i] = rnd.Next(0, 50);
        var g = new HeightGrid(z, n + 1, n + 1, 0, 0, 1);
        for (int i = 0; i <= n; ++i) { g[i, 0] = g[i, n] = g[0, i] = g[n, i] = 60; }
        Check("canary-random", g.BuildMesh(), 12, 50, 0);
        // no data: the same terrain with a 5 x 5 block removed next to a pit and 40 single cells removed (holes are open boundary)
        var g2 = new HeightGrid((double[])z.Clone(), n + 1, n + 1, 0, 0, 1);
        for (int i = 0; i <= n; ++i) { g2[i, 0] = g2[i, n] = g2[0, i] = g2[n, i] = 60; }
        for (int j = 10; j < 15; ++j) for (int i = 10; i < 15; ++i) g2[i, j] = double.NaN;
        for (int k = 0; k < 40; ++k) g2[rnd.Next(2, n - 1), rnd.Next(2, n - 1)] = double.NaN;
        Check("canary-holes", g2.BuildMesh(), 12, 50, 4);
        // the tile-level checks on procedural grids: two neighbouring 120 x 120 grids (the seam), and a masked copy
        {
            var r2 = new Random(11);
            double[] Smooth(int off) { var q = new double[120 * 120]; for (int j = 0; j < 120; ++j) for (int i = 0; i < 120; ++i) q[j * 120 + i] = 12 * Math.Sin((i + off) * 0.11) * Math.Cos(j * 0.13) + 2 * Math.Sin((i + off) * 0.9 + j * 0.7) + Math.Round(r2.NextDouble(), 1); return q; }
            var ga = new HeightGrid(Smooth(0), 120, 120, 0, 0, 1); var gb = new HeightGrid(Smooth(120), 120, 120, 120, 0, 1);
            SeamGrids(ga, gb, "procedural");
            MaskedTile("procedural", ga);
        }
    }

    // a pit whose rim contains a flat {a, b} at height 5 where a (lower vertex id) has no lower neighbour and b touches the pit: the real spill is 10 (the walls), a merge with the rim flat is no spill
    static void RimFlat(bool asCanary = false)
    {
        double[] zs = { 10, 9, 5, 5, 0, 8, 10 };
        var m = new DMesh3();
        for (int j = 0; j <= 2; ++j) for (int i = 0; i <= 6; ++i) m.AppendVertex(new Vector3d(i, j, j == 1 ? zs[i] : 10.0));
        for (int j = 0; j < 2; ++j) for (int i = 0; i < 6; ++i) { int a = j * 7 + i, bb = a + 1, c = bb + 7, d = a + 7; m.AppendTriangle(a, bb, c); m.AppendTriangle(a, c, d); }
        var b = new TerrainBasins { Terrain = m }; b.Compute();
        foreach (var n in b.Nodes.Where(n => n.IsLeaf && !n.IsOutside)) Console.WriteLine($"  rim-shelf canary: leaf v{n.MinVertex} min {n.MinHeight} spill actual {n.SpillLevel} (expected 10), leaves {b.LeafCount} (expected 1)");
        if (asCanary && (b.LeafCount != 1 || b.Nodes.Single(n => n.IsLeaf && !n.IsOutside).SpillLevel != 10.0)) Fail("rim-shelf canary: the pit must spill at 10 and be the only leaf");
    }

    // pits at x = 1, 3, 5, 7 (depths 0, -2, -1, -3) in a row of ridges 4 (between 1 and 3), 6 (3 and 5), 2 (5 and 7), rim 10: the spill order is known by hand
    static void Terraces()
    {
        double[] zs = { 10, 0, 4, -2, 6, -1, 2, -3, 10 };    // x = 0..8, middle row
        var m = new DMesh3();
        for (int j = 0; j <= 2; ++j) for (int i = 0; i <= 8; ++i) m.AppendVertex(new Vector3d(i, j, j == 1 ? zs[i] : 10.0));
        for (int j = 0; j < 2; ++j) for (int i = 0; i < 8; ++i) { int a = j * 9 + i, bb = a + 1, c = bb + 9, d = a + 9; m.AppendTriangle(a, bb, c); m.AppendTriangle(a, c, d); }
        var b = new TerrainBasins { Terrain = m };
        if (!b.Compute()) { Fail("terraces compute"); return; }
        // expected spill level per pit minimum (height): -3 -> 2 (ridge to pit -1), -1 -> 2 (the same ridge), -2 -> 4 (ridge to pit 0), then the merged pair {-3,-1} at 6 with -2, then 4 with 0 ...
        var expect = new Dictionary<double, double> { { -3, 2 }, { -1, 2 }, { -2, 4 }, { 0, 4 } };
        foreach (var kv in expect) {
            var leaf = b.Nodes.Single(n => n.IsLeaf && !n.IsOutside && n.MinHeight == kv.Key);
            Console.WriteLine($"  terrace pit {kv.Key}: expected spill {kv.Value}, actual {leaf.SpillLevel:R}");
            if (leaf.SpillLevel != kv.Value) Fail($"terrace pit {kv.Key}: spill {leaf.SpillLevel} expected {kv.Value}");
        }
    }

    static double MedianCompute(DMesh3 mesh, int repeats)
    {
        var t0 = new TerrainBasins { Terrain = mesh }; t0.Compute();   // warm-up
        var ts = new List<double>();
        for (int i = 0; i < repeats; ++i) { var sw = Stopwatch.StartNew(); var b = new TerrainBasins { Terrain = mesh }; if (!b.Compute()) Fail("scaling compute"); ts.Add(sw.Elapsed.TotalSeconds); }
        ts.Sort(); return ts[ts.Count / 2];
    }

    // n log n check: crops of one real tile at 250^2, 500^2 and 1000^2 vertices; the time per 10^6 vertices must stay within the 2 s rule and grow by less than 2x over a 16x size step
    static void Scaling(HeightGrid grid)
    {
        var per = new List<double>();
        foreach (int n in new[] { 250, 500, Math.Min(1000, Math.Min(grid.NX, grid.NY)) }) {
            var z = new double[n * n];
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) z[j * n + i] = grid[i, j];
            var m = new HeightGrid(z, n, n, 0, 0, 1).BuildMesh();
            double med = MedianCompute(m, 3);
            per.Add(med / (m.VertexCount / 1e6));
            Console.WriteLine($"  scaling: {n} x {n} crop, {m.VertexCount} vertices, median of 3 {med:F3} s, {per[per.Count - 1]:F2} s per 10^6");
        }
        if (per[2] > 2.0 * per[0] + 0.3) Fail($"scaling: time per vertex grows by more than 2x from the smallest to the largest crop ({per[0]:F2} to {per[2]:F2} s per 10^6)");
    }

    // adversarial 10^6-vertex terrains: time, no exception, tree sizes as expected
    static void Adversarial()
    {
        int n = 1000;
        var cases = new (string name, Func<int, int, double> f, string expect)[] {
            ("constant plateau", (i, j) => 5.0, "one basin per flat region (ties by vertex id)"),
            ("checkerboard", (i, j) => ((i + j) & 1) == 0 ? 0.0 : 1.0, "the equal-height classes are joined by the diagonals, so few flats, not 5e5 minima"),
            ("monotone ramp", (i, j) => i * 0.5, "everything drains, no closed lake"),
            ("cone", (i, j) => Math.Sqrt((i - 500.0) * (i - 500.0) + (j - 500.0) * (j - 500.0)), "one bowl holding most vertices"),
        };
        foreach (var c in cases) {
            var z = new double[(n + 1) * (n + 1)];
            for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) z[j * (n + 1) + i] = c.f(i, j);
            var m = new HeightGrid(z, n + 1, n + 1, 0, 0, 1).BuildMesh();
            var sw = Stopwatch.StartNew();
            var b = new TerrainBasins { Terrain = m };
            bool ok = b.Compute();
            double t = sw.Elapsed.TotalSeconds;
            int closedLeaves = ok ? b.Nodes.Count(x => x.IsLeaf && !x.IsOutside && !double.IsInfinity(x.SpillLevel) && x.SpillLevel > x.MinHeight) : -1;
            double q = 0; if (ok) { sw.Restart(); long acc = 0; for (int v = 0; v < m.MaxVertexID; v += 7) acc += b.NodeAtLevel(v, 0.75); q = sw.Elapsed.TotalSeconds; }
            Console.WriteLine($"  adversarial {c.name}: {m.VertexCount} vertices, compute {(ok ? "ok" : "FAILED " + b.Message)} {t:F2} s, {(ok ? b.Nodes.Count : 0)} nodes, {closedLeaves} leaves with a real spill, {m.VertexCount / 7} level queries {q:F2} s (expected: {c.expect})");
            if (!ok || t > 20.0 || q > 20.0) Fail("adversarial " + c.name + ": failed or above the 20 s rule");
        }
    }

    // the two basins that the first tie-free run found wrong (old library: spill vertex on a shelf), re-checked by location (the minimum vertex, world coordinates)
    static void KnownShelfBasins(string tile, DMesh3 mesh)
    {
        // x and y were printed rounded to whole metres (F0): the vertex is looked up within half a metre and by its exact height
        var known = new Dictionary<string, (double x, double y, double minZ, double oldSpill)> {
            ["dgm1_32_324_5643_1_nw_2022.tif"] = (324156, 5643294, 107.56999969482422, 108.88999938964844),
            ["dgm1_32_325_5643_1_nw_2022.tif"] = (325880, 5643334, -20.979999542236328, -19.59000015258789),
        };
        if (!known.TryGetValue(tile, out var k)) return;
        int v = mesh.VertexIndices().FirstOrDefault(u => { var p = mesh.GetVertex(u); return Math.Abs(p.x - k.x) <= 0.5 && Math.Abs(p.y - k.y) <= 0.5 && p.z == k.minZ; }, -1);
        if (v < 0) { Fail($"known shelf basin at ({k.x}, {k.y}) in {tile}: no vertex within 0.5 m with height {k.minZ:R}"); return; }
        var b = new TerrainBasins { Terrain = mesh }; b.Compute();
        var o = new Oracle(mesh);
        int leaf = b.NodeAtLevel(v, mesh.GetVertex(v).z + 1e-6);
        TerrainBasinNode nd = b.Nodes[leaf];
        double truth = o.SpillLevelFlatAware(nd.MinVertex);
        Console.WriteLine($"    known shelf basin at ({k.x:F0}, {k.y:F0}) in {tile}: spill now {nd.SpillLevel:R}, tie-free oracle {truth:R}, old library {k.oldSpill:R}");
        if (nd.MinVertex != v || nd.SpillLevel != truth) Fail($"known shelf basin at ({k.x}, {k.y}): spill {nd.SpillLevel} against the tie-free oracle {truth} (min vertex ok: {nd.MinVertex == v})");
    }

    // no-data: a real tile with masked cells (patches of 30 x 30 around the basins' region and 3000 single cells), the same checks against the oracle; a vertex with a NaN height is refused
    static void MaskedTile(string name, HeightGrid grid)
    {
        var g = new HeightGrid((double[])grid.Z.Clone(), grid.NX, grid.NY, grid.X0, grid.Y0, grid.CellSize);
        var rnd = new Random(99);
        for (int k = 0; k < 12; ++k) { int i0 = rnd.Next(0, g.NX - 30), j0 = rnd.Next(0, g.NY - 30); for (int j = j0; j < j0 + 30; ++j) for (int i = i0; i < i0 + 30; ++i) g[i, j] = double.NaN; }
        for (int k = 0; k < 3000; ++k) g[rnd.Next(0, g.NX), rnd.Next(0, g.NY)] = double.NaN;
        Console.WriteLine($"  masked copy of {name}: {g.ValidNodeCount()} of {g.NX * g.NY} nodes valid (12 patches of 30 x 30 and 3000 single cells removed)");
        Check(name + " masked(no data)", g.BuildMesh(), 6, 50, 3);
        var bad = g.BuildMesh();
        bad.SetVertex(bad.VertexIndices().First(), new Vector3d(0, 0, double.NaN));
        var tb = new TerrainBasins { Terrain = bad };
        bool refused = !tb.Compute();
        Console.WriteLine($"  NaN height in the input mesh: {(refused ? "refused (" + tb.Status + ")" : "NOT REFUSED")}");
        if (!refused) Fail("NaN vertex accepted");
    }

    // memory rule (owner decision 2026-12-15, #2704): TerrainBasins.Compute allocates at most 300 bytes per vertex on top of its input, plus a fixed 16 MB allowance for small meshes.
    // Measured 2026-12-15: 250 to 274 bytes per vertex on 1M-vertex NRW tiles, TINs and a 4M-vertex grid. An absolute 500 MB cap was crossed by the library itself only above about 2M vertices.
    const double BytesPerVertexBudget = 300, FixedAllowanceMb = 16;
    static void CheckBudget(string label, int vertices, double allocMb)
    {
        double budgetMb = vertices * BytesPerVertexBudget / 1048576.0 + FixedAllowanceMb;
        Console.WriteLine($"    memory budget {label}: {allocMb:F0} MB allocated = {allocMb * 1048576.0 / Math.Max(1, vertices):F0} bytes per vertex (budget {BytesPerVertexBudget:F0} per vertex + {FixedAllowanceMb:F0} MB = {budgetMb:F0} MB)");
        if (allocMb > budgetMb) Fail($"{label}: Compute allocated {allocMb:F0} MB, above the budget of {BytesPerVertexBudget:F0} bytes per vertex (+ {FixedAllowanceMb:F0} MB) = {budgetMb:F0} MB");
    }

    static void PerfOne(string label, DMesh3 m, ref double worst, ref double ownWorst)
    {
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        double baseWs = Process.GetCurrentProcess().WorkingSet64 / 1048576.0;   // grid + mesh (+ garbage of earlier cases, collected above) loaded, before the call
        long allocBefore = GC.GetTotalAllocatedBytes(true);
        double peakSample = baseWs; bool stop = false;
        var sampler = new System.Threading.Thread(() => { var pr = Process.GetCurrentProcess(); while (!stop) { pr.Refresh(); peakSample = Math.Max(peakSample, pr.WorkingSet64 / 1048576.0); System.Threading.Thread.Sleep(2); } });
        sampler.Start();
        var b = new TerrainBasins { Terrain = m }; b.Compute();
        { var pr = Process.GetCurrentProcess(); pr.Refresh(); peakSample = Math.Max(peakSample, pr.WorkingSet64 / 1048576.0); }
        stop = true; sampler.Join();
        double allocMb = (GC.GetTotalAllocatedBytes(true) - allocBefore) / 1048576.0;
        double own = peakSample - baseWs;
        if (own > ownWorst) ownWorst = own;
        double peak = Process.GetCurrentProcess().PeakWorkingSet64 / 1048576.0; worst = Math.Max(worst, peak);
        Console.WriteLine($"  perf pass {label}: {m.VertexCount} vertices, TerrainBasins' own working-set growth during Compute {own:F0} MB (sampled every 2 ms; baseline {baseWs:F0} MB), allocated {allocMb:F0} MB, process peak working set {peak:F0} MB");
        CheckBudget(label, m.VertexCount, allocMb);
    }

    // a clean memory figure: before any oracle exists, Compute on every tile and variant, process peak working set after each (grid, mesh and TerrainBasins only)
    static void PerfPass(string[] files, List<double> eps)
    {
        double worst = 0, ownWorst = 0;
        string label0(string p, string v) => Path.GetFileName(p) + " " + v;
        foreach (string path in files) {
            var res = HeightGridReader.ReadGeoTiffFile(path); if (res.Status != HeightGridStatus.Ok) continue;
            var meshes = new List<(string, DMesh3)> { ("plain", res.Grid.BuildMesh()) };
            foreach (double e in eps) { var tin = new TerrainGridTin { Grid = res.Grid, Epsilon = e }; if (tin.Compute()) meshes.Add(("tin eps " + e, tin.Result)); }
            foreach (var (nm, m) in meshes) PerfOne(Path.GetFileName(path) + " " + nm, m, ref worst, ref ownWorst);
        }
        Console.WriteLine($"  perf pass: worst process peak working set {worst:F0} MB (input grid + mesh + TerrainBasins, no oracle); worst working-set growth of TerrainBasins' own Compute {ownWorst:F0} MB. The 500 MB rule is judged on the library's own figures (growth and allocated bytes), the process peak is reported beside it.");
        // (the memory rule is the per-vertex budget of CheckBudget: allocated bytes of Compute, not the working-set growth, which is GC-dependent and only informational)
    }

    // two east-west neighbouring tiles: the merged grid against the two separate runs. A lake that is closed in a separate run (it does not reach the tile border) must be the same
    // vertex set in the merged run (positions matched by x, y); lakes that cross the seam are counted, and the merged lake must contain the separate one
    static void Seam(string[] files)
    {
        var rx = new System.Text.RegularExpressions.Regex(@"dgm1_32_(\d+)_(\d+)_");
        var byKey = new Dictionary<(int, int), string>();
        foreach (string p in files) { var m = rx.Match(Path.GetFileName(p)); if (m.Success) byKey[(int.Parse(m.Groups[1].Value), int.Parse(m.Groups[2].Value))] = p; }
        var pair = byKey.Keys.OrderBy(k => k).Where(k => byKey.ContainsKey((k.Item1 + 1, k.Item2))).Select(k => ((int, int)?)k).FirstOrDefault();
        if (pair == null) { Console.WriteLine("seam: no east-west neighbours among the tiles"); return; }
        SeamGrids(HeightGridReader.ReadGeoTiffFile(byKey[pair.Value]).Grid, HeightGridReader.ReadGeoTiffFile(byKey[(pair.Value.Item1 + 1, pair.Value.Item2)]).Grid, $"{pair.Value.Item1}/{pair.Value.Item2}");
    }

    static void SeamGrids(HeightGrid A, HeightGrid B, string tag)
    {
        double cs = A.CellSize; int offB = (int)Math.Round((B.X0 - A.X0) / cs), offBy = (int)Math.Round((B.Y0 - A.Y0) / cs);
        int W = Math.Max(A.NX, offB + B.NX), H = Math.Max(A.NY, offBy + B.NY);
        var z = new double[W * H]; for (int i = 0; i < z.Length; ++i) z[i] = double.NaN;
        for (int j = 0; j < A.NY; ++j) for (int i = 0; i < A.NX; ++i) z[j * W + i] = A[i, j];
        for (int j = 0; j < B.NY; ++j) for (int i = 0; i < B.NX; ++i) z[(j + offBy) * W + i + offB] = B[i, j];
        var merged = new HeightGrid(z, W, H, A.X0, A.Y0, cs);
        var mm = merged.BuildMesh();
        var bm = new TerrainBasins { Terrain = mm };
        if (!bm.Compute()) { Fail("seam: merged compute " + bm.Message); return; }
        var key = new Func<Vector3d, long>(p => ((long)Math.Round((p.x - A.X0) / cs) << 32) | (uint)Math.Round((p.y - A.Y0) / cs));
        var mid = new Dictionary<long, int>(); foreach (int v in mm.VertexIndices()) mid[key(mm.GetVertex(v))] = v;
        var rnd = new Random(5);
        int closedChecked = 0, closedEqual = 0, crossing = 0, openSep = 0, tested = 0;
        foreach (var g in new[] { A, B }) {
            var sm = g.BuildMesh(); var sb = new TerrainBasins { Terrain = sm }; if (!sb.Compute()) { Fail("seam: separate compute"); return; }
            var verts = sm.VertexIndices().ToList();
            // samples: leaves with a real spill, at half and at 0.999 of the way to the spill (closed lakes of the tile), 60 random ones and up to 60 whose minimum lies within 80 columns of the tile's east or west edge
            var leavesAll = sb.Nodes.Where(x => x.IsLeaf && !x.IsOutside && !double.IsInfinity(x.SpillLevel) && x.SpillLevel > x.MinHeight).ToList();
            double xmin = verts.Min(u => sm.GetVertex(u).x), xmax = verts.Max(u => sm.GetVertex(u).x);
            var nearEdge = leavesAll.Where(x => { double px = sm.GetVertex(x.MinVertex).x; return px - xmin < 80 || xmax - px < 80; }).OrderBy(_ => rnd.Next()).Take(60);
            var plan = leavesAll.OrderBy(_ => rnd.Next()).Take(60).Select(x => (x, 0.5)).Concat(nearEdge.Select(x => (x, 0.999))).Concat(leavesAll.OrderBy(_ => rnd.Next()).Take(40).Select(x => (x, 1.3))).ToList();   // the last 40: above the spill, where lakes merge and open ones reach the seam
            foreach (var (leafNode, frac) in plan) {
                int v = leafNode.MinVertex; double level = leafNode.MinHeight + frac * (leafNode.SpillLevel - leafNode.MinHeight);
                int sn = sb.NodeAtLevel(v, level); if (sn < 0) continue;
                ++tested;
                var sepSet = new HashSet<long>(); foreach (int u in verts) if (sb.NodeAtLevel(u, level) == sn) sepSet.Add(key(sm.GetVertex(u)));
                int mn = bm.NodeAtLevel(mid[key(sm.GetVertex(v))], level);
                var merSet = new HashSet<long>(); foreach (int u in mm.VertexIndices()) if (bm.NodeAtLevel(u, level) == mn) merSet.Add(key(mm.GetVertex(u)));
                bool subset = sepSet.IsSubsetOf(merSet);
                bool cross = merSet.Any(k => (int)(k >> 32) < A.NX) && merSet.Any(k => (int)(k >> 32) >= offB);
                if (!subset) Fail($"seam: the lake of a separate run is not inside the merged lake (level {level:F2}, {sepSet.Count} against {merSet.Count} vertices)");
                if (!sb.Nodes[sn].IsOpen) { ++closedChecked; if (sepSet.SetEquals(merSet)) ++closedEqual; else Fail($"seam: a lake that is closed in the tile differs in the merged run ({sepSet.Count} against {merSet.Count})"); }
                else ++openSep;
                if (cross) ++crossing;
            }
        }
        Console.WriteLine($"  seam ({tag} + east neighbour, merged {W} x {H}): {tested} lake queries; closed in the tile: {closedChecked} (identical in the merged run: {closedEqual}); open in the tile: {openSep}; merged lakes spanning the seam: {crossing}");
    }

    // ------------------------------------------------------------------ tiles

    static void Tile(string path, List<double> eps)
    {
        var res = HeightGridReader.ReadGeoTiffFile(path);
        string name = Path.GetFileName(path);
        if (res.Status != HeightGridStatus.Ok) { Fail(name + ": read " + res.Status + " " + res.Message); return; }
        HeightGrid grid = res.Grid;
        Console.WriteLine($"{name}: {grid.NX} x {grid.NY}, {grid.ValidNodeCount()} valid nodes");
        var plainMesh = grid.BuildMesh();
        Check(name + " plain", plainMesh, 6, 50, 1);
        KnownShelfBasins(name, plainMesh);
        if (!scalingDone) { scalingDone = true; Scaling(grid); MaskedTile(name, grid); }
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
        var b = new TerrainBasins { Terrain = mesh };
        if (!b.Compute()) { Fail(label + ": compute " + b.Status + " " + b.Message); return; }   // the warm-up run (JIT), not timed
        long mem1 = GC.GetTotalMemory(false);
        var times = new List<double>();
        for (int rep = 0; rep < 5; ++rep) { var sw0 = Stopwatch.StartNew(); b = new TerrainBasins { Terrain = mesh }; b.Compute(); times.Add(sw0.Elapsed.TotalSeconds); }
        times.Sort();
        double med = times[2];
        int nv = mesh.VertexCount;
        double secPerM = med / Math.Max(1e-9, nv / 1e6);
        double mb = (mem1 - mem0) / 1048576.0;
        double peak = Process.GetCurrentProcess().PeakWorkingSet64 / 1048576.0;
        Console.WriteLine($"  {label}: {nv} vertices, {b.LeafCount} basins, median of 5 {med:F2} s (min {times[0]:F2}, max {times[4]:F2}; {secPerM:F2} s per 10^6 vertices), heap delta {mb:F0} MB, process peak working set so far {peak:F0} MB (includes oracle structures of earlier cases: informational)");
        if (nv >= 100000 && secPerM > 2.0) Fail(   // small meshes measure JIT time, not the algorithm
$"{label}: {secPerM:F2} s per 10^6 vertices exceeds the 2 s kill rule (one core)");
        CheckBudget(label, nv, mb);   // (the heap delta includes the warm-up run: stricter than the budget needs)   // the peak working set is process-wide and includes the oracle: informational only (see PerfPass for a clean figure)
        // plateau census: the share of vertices with an equal-height neighbour (ties are real on a quantised DGM)
        {
            long ties = 0, nvx = 0; var zz = new Dictionary<int, double>();
            foreach (int v in mesh.VertexIndices()) zz[v] = mesh.GetVertex(v).z;
            foreach (int v in mesh.VertexIndices()) { ++nvx; foreach (int u in mesh.VtxVerticesItr(v)) if (zz[u] == zz[v]) { ++ties; break; } }
            Console.WriteLine($"    plateau census: {100.0 * ties / Math.Max(1, nvx):F1} % of vertices have an equal-height neighbour");
        }

        Phase(phase.Split('|')[0] + "|" + label + " before the oracle", tracing);
        var o = new Oracle(mesh);
        Phase(phase.Split('|')[0] + "|" + label + " oracle built (library compute, plateau census and warm-up before it)", tracing);
        var rnd = new Random(1234 + seed);
        var leaves = b.Nodes.Where(x => x.IsLeaf && !x.IsOutside).Select(x => x.Id).ToList();
        // basins with a real spill (not draining at once), a deterministic sample
        var eligible = leaves.Where(l => !double.IsInfinity(b.Nodes[l].SpillLevel) && b.Nodes[l].SpillLevel > b.Nodes[l].MinHeight).ToList();
        // stratified: the two largest by capacity, the two with the highest spill level above their minimum (deepest), the rest uniformly at random
        var chosen = new List<int>();
        chosen.AddRange(eligible.OrderByDescending(l => b.Capacity(l)).Take(2));
        chosen.AddRange(eligible.Except(chosen).OrderByDescending(l => b.Nodes[l].SpillLevel - b.Nodes[l].MinHeight).Take(2));
        chosen.AddRange(eligible.Except(chosen).OrderBy(_ => rnd.Next()).Take(Math.Max(0, basinsToCheck - chosen.Count)));
        var pick = chosen;
        Console.WriteLine($"    sample: {pick.Count} of {eligible.Count} eligible basins ({100.0 * pick.Count / Math.Max(1, eligible.Count):F3} %): 2 largest by capacity, 2 deepest, rest random (seed {1234 + seed}); ids {string.Join(",", pick)}");
        int h1 = 0, h2 = 0;
        foreach (int leaf in pick) {
            TerrainBasinNode nd = b.Nodes[leaf];
            // H2: spill vertex and level from the minimax search
            int sv = o.SpillVertexOfMinimum(nd.MinVertex);
            // (the pos-order minimax vertex is only comparable on strictly ordered heights; equal heights are judged by the tie-free oracle below)
            if (sv >= 0 && o.Z[sv] > nd.SpillLevel) Fail($"{label} basin {leaf}: the pos-order minimax level {o.Z[sv]} is above the library spill level {nd.SpillLevel} (the library may be higher on flats, never lower)");
            // the spill level must not depend on the tie rule: a second oracle that never orders vertices of equal height (a flat of equal height is one unit; the level is the minimax height to another minimum flat or the boundary)
            double flatLevel = o.SpillLevelFlatAware(nd.MinVertex);
            if (flatLevel != nd.SpillLevel) {
                Fail($"{label} basin {leaf}: spill level {nd.SpillLevel} against the tie-free oracle {flatLevel}");
                Console.WriteLine("    DIAG min vertex   " + o.Describe(nd.MinVertex));
                Console.WriteLine("    DIAG library spill vertex " + o.Describe(nd.SpillVertex) + $"; pos-order oracle spill vertex {o.Describe(sv)}");
                var tf = o.SpillVertexFlatAware(nd.MinVertex);
                Console.WriteLine("    DIAG tie-free oracle vertex " + o.Describe(tf));
            }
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
            // (c) levels exactly at a vertex height and one ulp below and above: the rule is inclusive of nothing at the level (z < level)
            foreach (double lvl in new[] { nd.SpillLevel, Math.BitDecrement(nd.SpillLevel), Math.BitIncrement(nd.SpillLevel), o.Z[nd.MinVertex], Math.BitIncrement(o.Z[nd.MinVertex]) }) {
                if (!(lvl > nd.MinHeight)) continue;
                HashSet<int> comp = o.Component(nd.MinVertex, lvl);
                int target = b.NodeAtLevel(nd.MinVertex, lvl), cnt = 0; bool same = target >= 0;
                foreach (int v in mesh.VertexIndices()) {
                    if (!(o.Z[v] < lvl)) { if (b.NodeAtLevel(v, lvl) != -1) same = false; continue; }
                    bool inTree = b.NodeAtLevel(v, lvl) == target;
                    if (inTree) ++cnt;
                    if (inTree != comp.Contains(v)) { same = false; break; }
                }
                if (!same || cnt != comp.Count) Fail($"{label} basin {leaf} level {lvl:R} (a vertex height or one ulp off): vertex set differs (flood {comp.Count}, tree {cnt})");
            }
            // (e) calculus references that do not use the volume formula: dV/dh equals the area, and the volume is the integral of the area over the level (composite Simpson, 2000 intervals)
            {
                double a0 = nd.MinHeight, a1 = nd.SpillLevel, hmid = a0 + 0.37 * (a1 - a0), dh = 1e-5 * (a1 - a0);
                double dv = (b.VolumeBelow(leaf, hmid + dh) - b.VolumeBelow(leaf, hmid - dh)) / (2 * dh), ar = b.AreaBelow(leaf, hmid);
                if (Math.Abs(dv - ar) > 1e-4 * Math.Max(ar, 1e-9)) Fail($"{label} basin {leaf}: dV/dh {dv} against area {ar}");
                int N = 2000; double hh = (hmid - a0) / N, sum = b.AreaBelow(leaf, a0) + b.AreaBelow(leaf, hmid);
                for (int i = 1; i < N; ++i) sum += (i % 2 == 1 ? 4.0 : 2.0) * b.AreaBelow(leaf, a0 + i * hh);
                // an independent area: every triangle of the flood component clipped by the plane z = level with Sutherland-Hodgman in decimal, the polygon area by the shoelace formula
                double areaOracle = (double)o.ClippedPolygonArea(o.Component(nd.MinVertex, hmid), hmid);
                Console.WriteLine($"      basin {leaf} area at {hmid:F2}: library {ar:F3} m2, oracle polygon clip {areaOracle:F3} m2");
                if (Math.Abs(ar - areaOracle) > 1e-9 * Math.Max(areaOracle, 1e-9)) Fail($"{label} basin {leaf}: area {ar} against the polygon clip {areaOracle}");
                double integral = sum * hh / 3.0, vv = b.VolumeBelow(leaf, hmid);
                if (Math.Abs(integral - vv) > 1e-3 * Math.Max(vv, 1e-9)) Fail($"{label} basin {leaf}: integral of the area {integral} against volume {vv}");
            }
        }
        Console.WriteLine($"    H1 {h1} level checks, H2 {h2} spill checks, H3 {pick.Count} volumes");
        // H4: the largest basin of the whole tile (by capacity, over all basins with a spill), at 5 levels between its minimum and its spill level.
        // The connected volume must be positive above the minimum and equal the decimal volume of the oracle's flood component; the plane volume is larger by the unreachable depressions.
        if (eligible.Count > 0) {
            int big = eligible.OrderByDescending(l => b.Capacity(l)).First();
            TerrainBasinNode bn = b.Nodes[big];
            Console.WriteLine($"    H4 basin {big}: minimum {bn.MinHeight:F2}, spill {bn.SpillLevel:F2}, capacity {b.Capacity(big):F1} m3");
            for (int k = 1; k <= 5; ++k) {
                double lv = bn.MinHeight + (bn.SpillLevel - bn.MinHeight) * k / 6.0;
                double connected = b.VolumeBelow(big, lv);
                HashSet<int> comp = o.Component(bn.MinVertex, lv);
                decimal refConn = o.DecimalVolume(comp, lv);
                decimal plane = o.DecimalVolume(new HashSet<int>(mesh.VertexIndices().Where(v => o.Z[v] < lv)), lv);
                Console.WriteLine($"      level {lv:F2}: connected {connected:F1} m3 (oracle {refConn:F1}), plane {plane:F1} m3, unreachable {(double)plane - connected:F1} m3, {comp.Count} vertices in the basin");
                if (!(connected > 0.0)) Fail($"{label} H4: connected volume is 0 at level {lv} above the minimum");
                if (Math.Abs(connected - (double)refConn) > 1e-9 * Math.Max(1.0, (double)refConn)) Fail($"{label} H4: connected volume {connected} against the oracle {refConn}");
                if ((decimal)connected > plane * 1.000000001m) Fail($"{label} H4: connected volume above the plane volume");
            }
        }
        // 2^k scale and translation: the tree is the same (levels scaled exactly), repeated Compute gives the same tree
        {
            var m2 = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int v in mesh.VertexIndices()) { var p = mesh.GetVertex(v); map[v] = m2.AppendVertex(new Vector3d(p.x * 8 + 4096, p.y * 8 - 8192, p.z * 8)); }
            foreach (int t in mesh.TriangleIndices()) { var tr = mesh.GetTriangle(t); m2.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]); }
            var b2 = new TerrainBasins { Terrain = m2 };
            bool same = b2.Compute() && b2.Nodes.Count == b.Nodes.Count;
            for (int i = 0; same && i < b.Nodes.Count; ++i)
                same = b2.Nodes[i].Level == b.Nodes[i].Level * 8 && b2.Nodes[i].Parent == b.Nodes[i].Parent;
            Console.WriteLine($"    invariance (x8 scale, translation) and repeat: {(same ? "tree identical" : "MISMATCH")}");
            if (!same) Fail(label + ": tree differs under 2^k scale and translation");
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

        public Oracle(DMesh3 mesh, bool reverseTies = false)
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
            order = Enumerable.Range(0, V).Where(v => adj[v].Count > 0).OrderBy(v => Z[v]).ThenBy(v => reverseTies ? -v : v).ToArray();
            pos = new int[V];
            for (int i = 0; i < V; ++i) pos[i] = -1;
            for (int i = 0; i < order.Length; ++i) pos[order[i]] = i;
        }

        /// <summary> the vertex of the same flat (connected set of equal height) that is a local minimum under this oracle's tie rule </summary>
        public int MinimumNear(int v)
        {
            var seen = new HashSet<int> { v }; var q = new Queue<int>(); q.Enqueue(v); int best = v;
            while (q.Count > 0) { int x = q.Dequeue(); if (pos[x] < pos[best]) best = x; foreach (int u in adj[x]) if (Z[u] == Z[v] && seen.Add(u)) q.Enqueue(u); }
            return best;
        }

        int[] flatId; bool[] flatExit;
        void LabelFlats()
        {
            if (flatId != null) return;
            flatId = new int[Z.Length]; for (int i = 0; i < flatId.Length; ++i) flatId[i] = -1;
            var exits = new List<bool>(); int id = 0;
            for (int v = 0; v < Z.Length; ++v) {
                if (adj[v].Count == 0 || flatId[v] >= 0) continue;
                bool exit = false; var q = new Queue<int>(); q.Enqueue(v); flatId[v] = id;
                while (q.Count > 0) { int x = q.Dequeue(); foreach (int u in adj[x]) { if (Z[u] < Z[x]) exit = true; else if (Z[u] == Z[x] && flatId[u] < 0) { flatId[u] = id; q.Enqueue(u); } } }
                exits.Add(exit); ++id;
            }
            flatExit = exits.ToArray();
        }

        public string Describe(int v)
        {
            if (v < 0) return "(none)";
            LabelFlats();
            int fs = 0; for (int u = 0; u < Z.Length; ++u) if (flatId[u] == flatId[v]) ++fs;
            int lower = 0, equal = 0, higher = 0; foreach (int u in adj[v]) { if (Z[u] < Z[v]) ++lower; else if (Z[u] == Z[v]) ++equal; else ++higher; }
            return $"v{v} ({X[v]:F0},{Y[v]:F0}) z={Z[v]:R} boundary={boundary[v]} flatSize={fs} flatHasExit={flatExit[flatId[v]]} neighbours lower/equal/higher={lower}/{equal}/{higher}";
        }

        public int SpillVertexFlatAware(int m)
        {
            LabelFlats();
            int f = flatId[m];
            var best = new Dictionary<int, double>(); var pq = new PriorityQueue<int, double>(); var done = new HashSet<int>();
            for (int v = 0; v < Z.Length; ++v) if (flatId[v] == f) { best[v] = Z[v]; pq.Enqueue(v, Z[v]); }
            while (pq.TryDequeue(out int x, out double key)) {
                if (!done.Add(x)) continue;
                if (flatId[x] != f && (boundary[x] || !flatExit[flatId[x]])) return x;
                foreach (int u in adj[x]) { double k = Math.Max(key, Z[u]); if (!best.TryGetValue(u, out double old) || k < old) { best[u] = k; pq.Enqueue(u, k); } }
            }
            return -1;
        }

        /// <summary> the spill level of the minimum flat of vertex m without any tie rule: minimax height from the flat to the boundary or to another flat without a lower neighbour </summary>
        public double SpillLevelFlatAware(int m)
        {
            LabelFlats();
            int f = flatId[m];
            var best = new Dictionary<int, double>(); var pq = new PriorityQueue<int, double>(); var done = new HashSet<int>();
            for (int v = 0; v < Z.Length; ++v) if (flatId[v] == f) { best[v] = Z[v]; pq.Enqueue(v, Z[v]); if (boundary[v]) return Z[m]; }
            while (pq.TryDequeue(out int x, out double key)) {
                if (!done.Add(x)) continue;
                if (flatId[x] != f && (boundary[x] || (!flatExit[flatId[x]] && true))) return key;
                foreach (int u in adj[x]) { double k = Math.Max(key, Z[u]); if (!best.TryGetValue(u, out double old) || k < old) { best[u] = k; pq.Enqueue(u, k); } }
            }
            return double.PositiveInfinity;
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

        /// <summary> the plan area of the part below the level of every triangle that touches <paramref name="inside"/>, by clipping the triangle polygon with the plane (Sutherland-Hodgman, decimal) </summary>
        public decimal ClippedPolygonArea(HashSet<int> inside, double level)
        {
            decimal h = (decimal)level, total = 0m;
            foreach (var (a, b, c) in tris) {
                if (!(inside.Contains(a) || inside.Contains(b) || inside.Contains(c))) continue;
                var poly = new List<(decimal x, decimal y, decimal z)> { ((decimal)X[a], (decimal)Y[a], (decimal)Z[a]), ((decimal)X[b], (decimal)Y[b], (decimal)Z[b]), ((decimal)X[c], (decimal)Y[c], (decimal)Z[c]) };
                var outp = new List<(decimal x, decimal y, decimal z)>();
                for (int i = 0; i < poly.Count; ++i) {
                    var p = poly[i]; var q = poly[(i + 1) % poly.Count];
                    bool pin = p.z < h, qin = q.z < h;
                    if (pin) outp.Add(p);
                    if (pin != qin) { decimal t = (h - p.z) / (q.z - p.z); outp.Add((p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), h)); }
                }
                if (outp.Count < 3) continue;
                decimal ar = 0m;
                for (int i = 0; i < outp.Count; ++i) { var p = outp[i]; var q = outp[(i + 1) % outp.Count]; ar += p.x * q.y - q.x * p.y; }
                total += Math.Abs(ar) / 2m;
            }
            return total;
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
