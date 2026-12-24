// Newer library features on real terrain (#3204): swept volume and Minkowski sum against an oracle that shares no code with them.
// Usage: -- canary | walls | -- sweep [block ...] | -- mink | chain | collision | proxy | offset [block ...]      (the real blocks need the NRW DGM1 download, never committed)
// One JSON row per case on stdout: no geometry, no local paths. The exit code is 1 if a canary is wrong.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text.Json;
using System.Threading;
using g3;
using gs;
using LigniteDesktop;

static partial class Program
{
    /// <summary> the NRW DGM1 block, or, with G3_TERRAIN_RAW, a 10 x 10 km square of 1 m heights from another source: float32, 10,000 x 10,000, north row first </summary>
    static DgmTileStore LoadTerrain()
    {
        string raw = Environment.GetEnvironmentVariable("G3_TERRAIN_RAW");
        if (raw == null) return DgmTileStore.DownloadHambach1mAsync(10).GetAwaiter().GetResult();
        const int n = 10, t = DgmTileStore.TileSize; var tiles = new float[n * n][]; var row = new byte[4 * n * t];
        using (var f = System.IO.File.OpenRead(raw)) {
            if (f.Length != 4L * n * t * n * t) throw new InvalidOperationException($"G3_TERRAIN_RAW has {f.Length} bytes, not {4L * n * t * n * t}");
            for (int i = 0; i < tiles.Length; ++i) tiles[i] = new float[t * t];
            for (int y = 0; y < n * t; ++y) {
                f.ReadExactly(row); int ty = n - 1 - y / t;
                for (int tx = 0; tx < n; ++tx) Buffer.BlockCopy(row, 4 * t * tx, tiles[ty * n + tx], 4 * t * (y % t), 4 * t);
            }
        }
        string source = Environment.GetEnvironmentVariable("G3_TERRAIN_SOURCE") ?? "unnamed raster";
        long noData = 0; foreach (var r in tiles) foreach (float v in r) if (!(v > -1000 && v < 9000)) ++noData;
        Row(new { kind = "terrain", source, noDataShare = noData / (double)(n * t * (long)(n * t)) });
        return DgmTileStore.FromRasterTiles(n, n, tiles, 0, 0, source);
    }

    const double Utm0E = 319000, Utm0N = 5637000;      // the UTM origin of the 10 km block, used for the frame check
    static bool canaryFailed;

    static int Main(string[] args)
    {
        string mode = args.Length > 0 ? args[0] : "canary";
        var (sha, dirty) = Commit(); string lib = System.Reflection.CustomAttributeExtensions.GetCustomAttribute<System.Reflection.AssemblyInformationalVersionAttribute>(typeof(DMesh3).Assembly)?.InformationalVersion ?? "unknown";
        Row(new { kind = "run", mode, args = string.Join(" ", args.Skip(1)), sha, dirty, library = lib, cores = Environment.ProcessorCount });
        if (sha == "unknown" && mode != "canary" && !mode.EndsWith("-dry")) { Row(new { kind = "invalid", reason = "no commit: run inside the repository or set G3_REF_SHA" }); return 1; }
        Canaries(); CollisionCanaries(); CoverCanaries(); CutCanaries(); SimplifyCanaries(); GeodesicCanaries(); RoundOffsetCanaries(); TetCanaries(); TetLocationCanary(); MissingCanaries();
        if (canaryFailed) { Row(new { kind = "invalid", reason = "a canary is wrong" }); return 1; }
        if (mode == "canary") return 0;
        if (mode == "tet-dry") { foreach (var g in MakeGrounds(-1, "canary", WavyHeight, 8, 1)) { TetCase(g, true); TetCase(g, false); } return Totals(); }
        if (mode == "tet-limits") { foreach (var g in MakeGrounds(-1, "canary", WavyHeight, 32, 1)) TetLimits(g); return 0; }
        if (mode is "planecut-dry" or "fracture-dry" or "tettol-dry" or "damaged-dry") { foreach (var g in MakeGrounds(-1, "canary", WavyHeight, 32, 1)) Round4(mode[..^4], g); return Totals(); }
        if (mode.EndsWith("-dry")) { if (mode == "geodesic-dry") GeodesicSheetsDry(); foreach (var g in MakeGrounds(-1, "canary", WavyHeight, 12, 1)) RunGround(mode[..^4], g); return Totals(); }       // the second round on the procedural ground, without a download
        if (mode == "walls") { WallCost(); return 0; }
        var store = LoadTerrain();
        var blocks = PickBlocks(store);
        if (mode is "grounds" or "cut" or "reduce" or "remesh" or "geodesic" or "hole" or "round" or "missing" or "deform") blocks.AddRange(PickHardPlaces(store));      // ids 8 to 11, only for the second round
        var only = args.Skip(1).Select(int.Parse).ToArray();
        if (mode == "tet") {
            blocks.AddRange(PickHardPlaces(store));
            for (int i = 0; i < blocks.Count; ++i) {
                if (only.Length > 0 && !only.Contains(i)) continue;
                var b = blocks[i];
                foreach (var g in MakeGrounds(i, b.Class, (x, y) => H(store, b.X + x, b.Y + y), 8, 1)) TetCase(g, true);
                foreach (var g in Grounds(store, i, b)) TetCase(g, false);
            }
            return Totals();
        }
        if (mode is "planecut" or "fracture" or "tettol" or "damaged") {
            blocks.AddRange(PickHardPlaces(store));
            for (int i = 0; i < blocks.Count; ++i) {
                if (only.Length > 0 && !only.Contains(i)) continue;
                foreach (var g in Grounds(store, i, blocks[i])) Round4(mode, g);
            }
            return Totals();
        }
        for (int i = 0; i < blocks.Count; ++i) {
            if (only.Length > 0 && !only.Contains(i)) continue;
            if (mode is "grounds" or "cut" or "reduce" or "remesh" or "geodesic" or "hole" or "round" or "missing" or "deform") foreach (var g in Grounds(store, i, blocks[i])) RunGround(mode, g);
            if (mode == "geodesic") GeodesicSheets(store, i, blocks[i]);
            if (mode == "sweep") SweepBlock(store, i, blocks[i]);
            if (mode == "mink") MinkowskiBlock(store, i, blocks[i]);
            if (mode == "chain") ChainBlock(store, i, blocks[i]);
            if (mode == "proxy") ProxyBlock(store, i, blocks[i]);
            if (mode == "offset") OffsetBlock(store, i, blocks[i]);
            if (mode == "collision") { CollisionBlock(store, i, blocks[i]); CollisionBlock(store, i, blocks[i], Utm0E, Utm0N); }
        }
        return Totals();
    }

    static void Round4(string mode, Ground g)
    {
        if (mode == "planecut") PlaneCutGround(g);
        if (mode == "fracture") { FractureGround(g, 50); if (g.Kind == "plain") FractureGround(g, 200); }
        if (mode == "tettol") TetToleranceGround(g);
        if (mode == "damaged") DamagedGround(g);
    }

    static int Totals()
    {
        int wrong = 0;
        foreach (var kv in Verdicts) { wrong += kv.Value.wrong + kv.Value.notJudged; Row(new { kind = "total", of = kv.Key, kv.Value.right, kv.Value.wrong, kv.Value.refused, kv.Value.notJudged, undecidedPointsUpTo = kv.Key == "offset" && largestUndecided >= 0 ? largestUndecided : (double?)null, all = kv.Value.right + kv.Value.wrong + kv.Value.refused + kv.Value.notJudged }); }
        return wrong > 0 ? 2 : 0;
    }

    static readonly SortedDictionary<string, (int right, int wrong, int refused, int notJudged)> Verdicts = new();
    /// <summary> the verdict of a row, also counted for the total at the end. A row counts as right only if the judge, on this very input, sees the planted wrong results in both directions (<paramref name="plantsSeen"/>) </summary>
    static string Verdict(string of, bool success, bool right, bool plantsSeen)
    {
        Verdicts.TryGetValue(of, out var v); string s = !success ? "refused" : !right ? "wrong" : plantsSeen ? "right" : "not judged";
        if (s == "refused") ++v.refused; else if (s == "wrong") ++v.wrong; else if (s == "right") ++v.right; else ++v.notJudged; Verdicts[of] = v; return s;
    }

    /// <summary> the checked-out commit and whether tracked files differ from it </summary>
    static (string sha, bool dirty) Commit()
    {
        string set = Environment.GetEnvironmentVariable("G3_REF_SHA");
        string Git(string a) { try { var i = new ProcessStartInfo("git", a) { RedirectStandardOutput = true, RedirectStandardError = true }; using var p = Process.Start(i); string r = p.StandardOutput.ReadToEnd().Trim(); p.WaitForExit(); return p.ExitCode == 0 ? r : null; } catch (System.ComponentModel.Win32Exception) { return null; } }
        string head = Git("rev-parse HEAD"); return (set ?? head ?? "unknown", head != null && Git("status --porcelain --untracked-files=no") != "");
    }

    static void RunGround(string mode, Ground g)
    {
        if (mode == "cut") CutGround(g); if (mode == "reduce") ReduceGround(g); if (mode == "remesh") RemeshGround(g); if (mode == "geodesic") GeodesicGround(g); if (mode == "hole") HoleGround(g); if (mode == "round") RoundOffsetGround(g); if (mode == "missing") MissingGround(g); if (mode == "deform") DeformGround(g);
    }

    static readonly JsonSerializerOptions Json = new JsonSerializerOptions { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals };
    static void Row(object o) { Console.WriteLine(JsonSerializer.Serialize(o, Json)); Console.Out.Flush(); }

    // ---------------------------------------------------------------- terrain

    public sealed record Block(string Class, int X, int Y, double Relief);

    /// <summary> 8 places of the 10 km block, two per class of relief within 100 m (flat, gentle, bench, steep), drawn with a fixed seed before any run </summary>
    static List<Block> PickBlocks(DgmTileStore s)
    {
        var want = new (string name, double lo, double hi)[] { ("flat", 0, 1.5), ("gentle", 2, 6), ("bench", 10, 20), ("steep", 25, 60) };
        var res = new List<Block>(); var rng = new SplitMix(3204);
        foreach (var w in want) for (int k = 0, guard = 0; k < 2 && guard < 200000; ++guard) {
            int x = 300 + (int)(rng.Next() * (s.WidthMetres - 600)), y = 300 + (int)(rng.Next() * (s.HeightMetres - 600));
            double lo = double.MaxValue, hi = double.MinValue;
            for (int j = -50; j <= 50; j += 10) for (int i = -50; i <= 50; i += 10) { double h = H(s, x + i, y + j); lo = Math.Min(lo, h); hi = Math.Max(hi, h); }
            if (hi - lo < w.lo || hi - lo > w.hi) continue;
            res.Add(new Block(w.name, x, y, hi - lo)); ++k;
        }
        return res;
    }
    static double H(DgmTileStore s, double x, double y) => s.SampleHeight(x + 0.5, y + 0.5);      // integer coordinates are sample points: the height is the measured one

    static double Vol(DMesh3 m) => m.TriangleCount == 0 ? 0 : PitSafetyZones.Volume(m);
    static string Clean(DMesh3 m) { try { return MeshRobustRepair.NotCleanReason(m) ?? ""; } catch (Exception e) when (e is ArgumentException || e is AggregateException { InnerException: ArgumentException }) { return "check refused: " + e.Message; } }       // (it throws on a coordinate that is not finite)

    // ---------------------------------------------------------------- tools

    /// <summary> convex parts and the closed mesh of a tool, about the middle of its lower edge </summary>
    public sealed class Tool { public string Name; public DMesh3 Mesh; public List<Vector3d[]> Parts = new List<Vector3d[]>(); }

    static Vector3d[] BoxPts(double x0, double y0, double z0, double x1, double y1, double z1)
        => new[] { new Vector3d(x0, y0, z0), new Vector3d(x1, y0, z0), new Vector3d(x1, y1, z0), new Vector3d(x0, y1, z0), new Vector3d(x0, y0, z1), new Vector3d(x1, y0, z1), new Vector3d(x1, y1, z1), new Vector3d(x0, y1, z1) };
    static DMesh3 BoxMesh(Vector3d[] p)
    {
        var m = new DMesh3(); foreach (var q in p) m.AppendVertex(q);
        int[] t = { 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7 };
        for (int i = 0; i < t.Length; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
        return m;
    }
    static Vector3d Rot(Vector3d p, double deg) { double a = deg * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a); return new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z); }

    /// <summary> a straight dozer blade: 1 m deep, 8 m wide, 3 m high, looking along +x turned by the heading </summary>
    static Tool Blade(double heading)
    {
        var p = BoxPts(-0.5, -4, 0, 0.5, 4, 3); if (heading != 0) p = p.Select(q => Rot(q, heading)).ToArray();
        return new Tool { Name = "blade", Mesh = BoxMesh(p), Parts = { p } };
    }
    /// <summary> a U blade: the straight blade with two side plates that reach 2 m ahead (not convex) </summary>
    static Tool UBlade(double heading)
    {
        var ring = new List<(double X, double Y)> { (-0.5, -4), (2.5, -4), (2.5, -3.5), (0.5, -3.5), (0.5, 3.5), (2.5, 3.5), (2.5, 4), (-0.5, 4) };
        if (heading != 0) ring = ring.Select(q => { var r = Rot(new Vector3d(q.X, q.Y, 0), heading); return (r.x, r.y); }).ToList();
        Vector3d[] Prism(params int[] ids) => ids.Select(i => new Vector3d(ring[i].X, ring[i].Y, 0)).Concat(ids.Select(i => new Vector3d(ring[i].X, ring[i].Y, 3))).ToArray();
        var t = new Tool { Name = "ublade", Mesh = PitSolids.ExtrudeFootprint(ring, 0, 3) };
        // the back plate as the hull of its 4 outer and 2 inner corners, the side plates as their own quads extended to the back edge
        t.Parts.Add(Prism(0, 3, 4, 7)); t.Parts.Add(Prism(0, 1, 2, 3)); t.Parts.Add(Prism(4, 5, 6, 7));
        return t;
    }
    /// <summary> a bucket wheel: a 16-gon of radius 6 m, 2 m wide, axis level and square to the heading; the lowest point at z = 0 </summary>
    static Tool Wheel(double heading)
    {
        int n = 16; var p = new List<Vector3d>();
        for (int side = 0; side < 2; ++side) for (int i = 0; i < n; ++i) { double a = 2 * Math.PI * (i + 0.5) / n; p.Add(Rot(new Vector3d(6 * Math.Cos(a), side == 0 ? -1 : 1, 6 + 6 * Math.Sin(a)), heading)); }
        var m = new DMesh3(); foreach (var q in p) m.AppendVertex(q);
        for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(i, n + i, n + j); m.AppendTriangle(i, n + j, j); if (i > 0 && j > 0) { m.AppendTriangle(0, i, j); m.AppendTriangle(n, n + j, n + i); } }
        if (Vol(m) < 0) m.ReverseOrientation();
        return new Tool { Name = "wheel", Mesh = m, Parts = { p.ToArray() } };
    }

    // ---------------------------------------------------------------- swept volume

    /// <summary> what the turned wheel costs, without terrain: side walls exactly in one plane, the same walls turned, and the walls of the first case with every corner off its plane by at most one step of the last bit </summary>
    static void WallCost()
    {
        double Wave(double x) => 2 * Math.Sin(0.15 * x) + 0.3 * Math.Cos(1.1 * x);
        foreach (string kind in new[] { "in-plane", "turned", "in-plane-off-by-one-bit" }) {
            double h = kind == "turned" ? 36.86989764584402 : 0; var t = Wheel(h).Mesh; var dir = h == 0 ? new Vector3d(1, 0, 0) : new Vector3d(0.8, 0.6, 0); var rng = new SplitMix(5);
            if (kind == "in-plane-off-by-one-bit") foreach (int v in t.VertexIndices()) { var p = t.GetVertex(v); double r = rng.Next(); if (r < 1 / 3.0) p.y = Math.BitIncrement(p.y); else if (r < 2 / 3.0) p.y = Math.BitDecrement(p.y); t.SetVertex(v, p); }
            var path = Enumerable.Range(-20, 41).Select(i => dir * i + new Vector3d(0, 0, Wave(i))).ToArray(); var ms = new List<double>(); ExactMeshSweptVolume op = null;
            for (int k = 0; k < 6; ++k) { op = new ExactMeshSweptVolume(t, path); var sw = Stopwatch.StartNew(); op.Compute(); ms.Add(sw.Elapsed.TotalMilliseconds); }
            Row(new { kind = "walls", walls = kind, status = op.Status.ToString(), medianMs = Math.Round(ms.Skip(1).OrderBy(x => x).ElementAt(2)), tris = op.Result?.TriangleCount ?? 0, cancelled = op.CancelledTrianglePairs });
        }
    }

    static List<Vector3d[]> SweepHulls(Tool t, IReadOnlyList<Vector3d> path)
    {
        var r = new List<Vector3d[]>();
        for (int i = 0; i + 1 < path.Count; ++i) { Vector3d a = path[i], b = path[i + 1]; if (a != b) foreach (var part in t.Parts) r.Add(part.Select(p => p + a).Concat(part.Select(p => p + b)).ToArray()); }
        return r;
    }

    /// <summary> the path of a tool whose lower edge follows the terrain 0.5 m below it, one waypoint per metre </summary>
    static List<Vector3d> Path(DgmTileStore s, Block b, string kind, double depth)
    {
        var p = new List<Vector3d>(); Vector3d At(double x, double y) => new Vector3d(x, y, H(s, b.X + x, b.Y + y) - depth);
        if (kind == "grid") for (int i = -20; i <= 20; ++i) p.Add(At(i, 0));                                     // along a grid line, every waypoint under a sample
        else if (kind == "heading") for (int i = -20; i <= 20; ++i) p.Add(At(i * 0.8, i * 0.6));                    // 36.87 degrees, exactly 1 m apart
        else {                                                                                                     // lanes there and back: "abut" shares its side walls, "overlap" by 1 m
            double lane = kind == "abut" ? 8 : 7;
            for (int k = 0; k < 3; ++k) for (int i = -12; i <= 12; ++i) p.Add(At(k % 2 == 0 ? i : -i, (k - 1) * lane));
        }
        return p;
    }

    static DMesh3 Terrain(DgmTileStore s, Block b, double half, double cell)
        => PitSolids.TerrainBlock((x, y) => H(s, b.X + x, b.Y + y), -half, -half, half, half, cell, Enumerable.Range(0, 100).Min(i => H(s, b.X - half + i % 10 * half / 4.5, b.Y - half + i / 10 * half / 4.5)) - 60);

    static void SweepBlock(DgmTileStore s, int id, Block b)
    {
        var ground = Terrain(s, b, 32, 1);
        Row(new { kind = "block", id, b.Class, b.X, b.Y, relief = Math.Round(b.Relief, 2), tris = ground.TriangleCount, clean = Clean(ground) });
        foreach (string pk in new[] { "grid", "heading", "overlap", "abut" })
            foreach (var tool in pk == "heading" ? new[] { Blade(36.86989764584402), UBlade(36.86989764584402), Wheel(36.86989764584402) } : new[] { Blade(0), UBlade(0), Wheel(0) })
                SweepCase(id, b.Class, pk, tool, Path(s, b, pk, 0.5), ground);
    }

    static void SweepCase(int id, string cls, string pk, Tool tool, List<Vector3d> path, DMesh3 ground)
    {
        var hulls = SweepHulls(tool, path);
        var op = new ExactMeshSweptVolume(tool.Mesh, path);
        var sw = Stopwatch.StartNew(); bool ok = op.Compute(); double ms = sw.Elapsed.TotalMilliseconds;
        string clean = ok ? Clean(op.Result) : "";
        var o = ok ? ColumnOracle.Check(op.Result, null, hulls, false, 250, 1, 1e-6) : null;

        // the cut without a rounding in between, and in two steps
        sw.Restart(); var direct = new ExactMeshSweptVolume(tool.Mesh, path).ToExactMesh(out SweepStatus st, out string err);
        var cut = direct != null ? ExactMesh.FromDMesh(ground).Difference(direct).Round() : null; double cutMs = sw.Elapsed.TotalMilliseconds;
        var oc = cut != null ? ColumnOracle.Check(cut, ground, hulls, true, 250, 2, 1e-6) : null;
        double twoStep = double.NaN; string twoStatus = ""; ColumnOracle.Outcome o2 = null; string clean2 = "";
        // planted: the same results against a path 1 cm higher and 1 cm lower, and an empty result
        bool Seen(DMesh3 m, bool isCut) => new[] { 0.01, -0.01 }.All(h => ColumnOracle.Check(m, isCut ? ground : null, SweepHulls(tool, path.Select(p => p + new Vector3d(0, 0, h)).ToList()), isCut, 250, 1, 1e-6).Bad > 0) && (isCut ? ColumnOracle.Check(ground, ground, hulls, true, 250, 2, 1e-6) : ColumnOracle.Check(new DMesh3(), null, hulls, false, 250, 1, 1e-6)).Bad > 0;
        if (ok) { var bo = new ExactMeshBoolean(ground, op.Result, ExactMeshBoolean.Operations.Difference) { SafeRounding = true }; if (bo.Compute()) { twoStep = Vol(bo.Result); clean2 = Clean(bo.Result); o2 = ColumnOracle.Check(bo.Result, ground, hulls, true, 250, 2, RoundingTol); } twoStatus = bo.Status + (bo.Result != null ? " " + Clean(bo.Result) : ""); }

        // frames: UTM (the same status and volume) and 8 times larger (the same bits)
        var utm = new ExactMeshSweptVolume(tool.Mesh, path.Select(p => p + new Vector3d(Utm0E, Utm0N, 0)).ToArray()); bool okUtm = utm.Compute();
        var big = new ExactMeshSweptVolume(Scaled(tool.Mesh, 8), path.Select(p => p * 8).ToArray()); bool okBig = big.Compute();
        Row(new {
            kind = "sweep", id, cls, path = pk, tool = tool.Name, segments = path.Count - 1, status = op.Status.ToString(), error = op.Error ?? "", ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0, clean, op.Contacts,
            vol = ok ? Vol(op.Result) : double.NaN, bad = o?.Bad, worst = o?.WorstM, unbalanced = o?.Unbalanced, at = o?.Bad > 0 ? o.WorstAt : "",
            cutStatus = st.ToString() + (err != null ? " " + err : ""), cutMs = Math.Round(cutMs), cutTris = cut?.TriangleCount ?? 0, cutClean = cut != null ? Clean(cut) : "none", cutBad = oc?.Bad, cutWorst = oc?.WorstM, cutUnbalanced = oc?.Unbalanced,
            removed = cut != null ? Vol(ground) - Vol(cut) : double.NaN, twoStep = Vol(ground) - twoStep, twoStatus,
            meanLen = o?.ColumnVolume, cutMeanLen = oc?.ColumnVolume, twoBad = o2?.Bad,
            verdict = Verdict("sweep", ok, clean == "" && Near(o), ok && Seen(op.Result, false)), cutVerdict = Verdict("sweep-cut", cut != null, cut != null && Clean(cut) == "" && Near(oc), cut != null && Seen(cut, true)), twoStepVerdict = Verdict("sweep-cut-two-steps", o2 != null, clean2 == "" && Near(o2), o2 != null),
            utmStatus = utm.Status.ToString(), utmVolRel = ok && okUtm ? Math.Abs(Vol(utm.Result) / Vol(op.Result) - 1) : double.NaN, scaleBits = ok && okBig ? SameBits(op.Result, big.Result, 8) : ok == okBig });
        if (o?.Bad > 0 || oc?.Bad > 0) Explain(id, pk, tool, path, ground, hulls);
    }

    // the rounding repair may move the surface (documented: up to 1e-5 of the diagonal, above 1e-3 m here); a line that is off by more than 1e-4 m is wrong in any case, one between 1e-6 and 1e-4 m is explained by a rerun without the repair (Explain)
    const double RoundingTol = 1e-4;
    static bool Near(ColumnOracle.Outcome o) => o != null && o.Unbalanced == 0 && o.ColumnVolume > 0 && o.WorstM <= RoundingTol;

    /// <summary> a line that differs: is it the rounding repair (gone without it, and within the drift it reports) or the exact result? </summary>
    static void Explain(int id, string pk, Tool tool, List<Vector3d> path, DMesh3 ground, List<Vector3d[]> hulls)
    {
        var cycle = new ExactMeshSweptVolume(tool.Mesh, path).BuildExactSweepCycle(out _, out _);
        foreach (bool cut in new[] { false, true }) foreach (bool safe in new[] { true, false }) {
            var bo = cut ? new ExactMeshBoolean(ground, cycle, ExactMeshBoolean.Operations.Difference) : new ExactMeshBoolean(new[] { cycle }, w => w[0] > 0);
            bo.SafeRounding = safe; bool ok = bo.Compute();
            var o = ok ? ColumnOracle.Check(bo.Result, cut ? ground : null, hulls, cut, 250, cut ? 2UL : 1UL, 1e-6) : null;
            Row(new { kind = "explain", id, path = pk, tool = tool.Name, cut, safe, ok, o?.Bad, o?.WorstM, drift = bo.Rounding?.MaxDrift, clean = ok ? Clean(bo.Result) : "" });
        }
    }

    static DMesh3 Scaled(DMesh3 m, double f) { var c = new DMesh3(m); foreach (int v in c.VertexIndices()) c.SetVertex(v, c.GetVertex(v) * f); return c; }
    static DMesh3 Moved(DMesh3 m, Vector3d t) { var c = new DMesh3(m); foreach (int v in c.VertexIndices()) c.SetVertex(v, c.GetVertex(v) + t); return c; }
    static bool SameBits(DMesh3 a, DMesh3 b, double f)
        => a.TriangleCount == b.TriangleCount && a.VertexCount == b.VertexCount && a.VertexIndices().Zip(b.VertexIndices()).All(p => a.GetVertex(p.First) * f == b.GetVertex(p.Second))
           && a.TriangleIndices().Zip(b.TriangleIndices()).All(p => a.GetTriangle(p.First).Equals(b.GetTriangle(p.Second)));

    // ---------------------------------------------------------------- Minkowski sum

    static (string name, Vector3d[] pts, DMesh3 mesh) Clearance(string name, double r)
    {
        if (name == "box") { var p = BoxPts(-r, -r, -r, r, r, r); return (name, p, BoxMesh(p)); }
        double g = (1 + Math.Sqrt(5)) / 2, l = Math.Sqrt(1 + g * g); var q = new List<Vector3d>();
        foreach (int a in new[] { -1, 1 }) foreach (int b in new[] { -1, 1 }) { q.Add(new Vector3d(0, a, b * g) * (r / l)); q.Add(new Vector3d(a, b * g, 0) * (r / l)); q.Add(new Vector3d(b * g, 0, a) * (r / l)); }
        var hull = new ConvexHull3(q.ToArray()); if (!hull.Compute()) throw new InvalidOperationException("ball hull");
        return (name, q.ToArray(), hull.Result);
    }

    static List<Vector3d[]> SumHulls(DMesh3 g, Vector3d[] c)
        => g.TriangleIndices().Select(t => { var v = g.GetTriangle(t); return new[] { v.a, v.b, v.c }.SelectMany(i => c.Select(q => g.GetVertex(i) + q)).ToArray(); }).ToList();

    static void MinkowskiBlock(DgmTileStore s, int id, Block b)
    {
        foreach (var (half, cell) in new[] { (10.0, 1.0), (100.0, 10.0) }) {
            var ground = Terrain(s, b, half, cell);
            foreach (string tool in new[] { "box", "ball" }) MinkowskiCase(id, b.Class, ground, cell, tool, 2.0);
        }
    }

    static void MinkowskiCase(int id, string cls, DMesh3 ground, double cell, string toolName, double r)
    {
        var c = Clearance(toolName, r);
        var op = new ExactMeshMinkowskiSum(ground, c.mesh);
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(120)); op.Cancellation = cts.Token;
        var sw = Stopwatch.StartNew(); bool ok = op.Compute(); double ms = sw.Elapsed.TotalMilliseconds;
        sw.Restart(); var o = ok ? ColumnOracle.Check(op.Result, ground, SumHulls(ground, c.pts), false, 150, 3, 1e-6) : null; double oracleMs = sw.Elapsed.TotalMilliseconds;
        bool? scale = null; string utm = "";
        if (ms < 15000) {
            var big = new ExactMeshMinkowskiSum(Scaled(ground, 8), Scaled(c.mesh, 8)); bool okBig = big.Compute(); scale = ok && okBig ? SameBits(op.Result, big.Result, 8) : ok == okBig;
            var u = new ExactMeshMinkowskiSum(Moved(ground, new Vector3d(Utm0E, Utm0N, 0)), c.mesh); bool okU = u.Compute(); utm = u.Status + (ok && okU ? $" {Math.Abs(Vol(u.Result) / Vol(op.Result) - 1):E1}" : "");
        }
        // planted: the result against a clearance 1 % larger and 1 % smaller, and an empty result
        bool seen = ok && new[] { 1.01, 0.99 }.All(f => ColumnOracle.Check(op.Result, ground, SumHulls(ground, Clearance(toolName, f * r).pts), false, 40, 3, 1e-6).Bad > 0) && ColumnOracle.Check(new DMesh3(), ground, SumHulls(ground, c.pts), false, 40, 3, 1e-6).Bad > 0;
        Row(new { kind = "mink", verdict = Verdict("mink", ok, ok && Clean(op.Result) == "" && o.Right, seen), meanLen = o?.ColumnVolume, id, cls, cell, tool = toolName, r, inTris = ground.TriangleCount, status = op.Status.ToString(), error = op.Error ?? "", path = op.ExecutionPath.ToString(), ms = Math.Round(ms), tris = op.Result?.TriangleCount ?? 0,
            clean = ok ? Clean(op.Result) : "", op.RoundingClean, drift = op.MaxRoundingDrift, relVol = op.RoundingVolumeRelativeDifference, bad = o?.Bad, worst = o?.WorstM, unbalanced = o?.Unbalanced, at = o?.Bad > 0 ? o.WorstAt : "", utm, scaleBits = scale,
            oracleMs = Math.Round(oracleMs), pieces = op.Counts.TryGetValue("arrangement_pieces", out long pc) ? pc : -1 });
    }

    // ---------------------------------------------------------------- canaries

    static void Expect(string name, bool ok, object detail) { if (!ok) canaryFailed = true; Row(new { kind = "canary", name, ok, detail }); }

    static void Canaries()
    {
        // known volumes: a box of 1 x 8 x 3 moved by (20, 0, 5): 24 + 20 * 8 * 3 + 5 * 8 * 1; the oracle agrees, and sees a vertex that is 1 cm off
        var blade = Blade(0); var path = new[] { Vector3d.Zero, new Vector3d(20, 0, 5) };
        var sv = new ExactMeshSweptVolume(blade.Mesh, path); bool ok = sv.Compute(); double want = 24 + 20 * 24 + 5 * 8;
        var o = ok ? ColumnOracle.Check(sv.Result, null, SweepHulls(blade, path), false, 300, 1, 1e-9) : null;
        Expect("sweep-box", ok && Math.Abs(Vol(sv.Result) / want - 1) < 1e-12 && o.Bad == 0 && o.Unbalanced == 0, new { vol = ok ? Vol(sv.Result) : 0, want, o?.Bad, o?.WorstM });
        if (ok) { var bad = new DMesh3(sv.Result); int v = bad.VertexIndices().First(); bad.SetVertex(v, bad.GetVertex(v) + new Vector3d(0.01, 0.01, 0.01)); var ob = ColumnOracle.Check(bad, null, SweepHulls(blade, path), false, 300, 1, 1e-6); Expect("sweep-moved-vertex-is-seen", ob.Bad > 0, new { ob.Bad, ob.WorstM }); }

        // every tool on a wavy procedural ground: the convex parts really make up the tool (the oracle's own input is right)
        foreach (var t in new[] { Blade(0), UBlade(0), Wheel(0), Blade(30), UBlade(30), Wheel(30) }) {
            var self = ColumnOracle.Check(t.Mesh, null, t.Parts, false, 300, 5, 1e-9);
            Expect("tool-parts-" + t.Name, self.Bad == 0 && self.Unbalanced == 0 && Clean(t.Mesh) == "", new { self.Bad, self.WorstM, clean = Clean(t.Mesh) });
        }
        // box + box, L + box: known sums
        var c = Clearance("box", 1); var m = new ExactMeshMinkowskiSum(BoxMesh(BoxPts(0, 0, 0, 10, 6, 4)), c.mesh); ok = m.Compute();
        Expect("mink-box", ok && Math.Abs(Vol(m.Result) / (12.0 * 8 * 6) - 1) < 1e-12, new { vol = ok ? Vol(m.Result) : 0 });
        double Wave(double x, double y) => 2 * Math.Sin(0.4 * x) + Math.Cos(0.7 * y);
        var wavy = PitSolids.TerrainBlock(Wave, -8, -8, 8, 8, 2, -20);
        var mw = new ExactMeshMinkowskiSum(wavy, c.mesh); ok = mw.Compute(); var om = ok ? ColumnOracle.Check(mw.Result, wavy, SumHulls(wavy, c.pts), false, 200, 3, 1e-9) : null;
        Expect("mink-wavy", ok && om.Bad == 0 && om.Unbalanced == 0 && Clean(mw.Result) == "", new { status = mw.Status.ToString(), om?.Bad, om?.WorstM });
        if (ok) { var os = ColumnOracle.Check(mw.Result, wavy, SumHulls(wavy, Clearance("box", 1.001).pts), false, 200, 3, 1e-6); Expect("mink-1mm-is-seen", os.Bad > 100, new { os.Bad, os.WorstM }); }
        // the cut of a wavy ground, both ways
        var wp = Enumerable.Range(-6, 13).Select(i => new Vector3d(i * 0.5, 0, Wave(i * 0.5, 0) - 0.5)).ToList();
        var ex = new ExactMeshSweptVolume(blade.Mesh, wp).ToExactMesh(out _, out _); var cut = ex != null ? ExactMesh.FromDMesh(wavy).Difference(ex).Round() : null;
        var oc = cut != null ? ColumnOracle.Check(cut, wavy, SweepHulls(blade, wp), true, 300, 2, 1e-9) : null;
        Expect("cut-wavy", oc != null && oc.Bad == 0 && oc.Unbalanced == 0 && oc.ColumnVolume > 0, new { oc?.Bad, oc?.WorstM, oc?.ColumnVolume });
    }
}
