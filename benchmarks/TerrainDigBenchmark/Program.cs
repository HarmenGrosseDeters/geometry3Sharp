// Terrain cuts as a real-data class for the exact Boolean: the lignite demo's excavator cuts (ExactDigWorld, chunk solids minus the wheel's reach
// envelope) replayed on the NRW DGM1 Hambach block. The terrain is fetched at run time by the demo's own loader (DgmTileStore.DownloadHambach1mAsync,
// opengeodata.nrw.de, licence dl-de/zero-2-0, cached in the local app data; nothing is committed). The committed cut list holds cut parameters only.
//
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- replay benchmarks/TerrainDigBenchmark/cuts-hambach-6h.csv [--chunk 16] [--out dir] [--limit n]
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- record [--hours 6] [--out dir] [--ui] [--km n] [--frame-dt s] [--time-scale x] [--hourly] [--machines] [--trace] [--serial|--parallel] [--reactive]      (auto mode, UI defaults: writes a new cut list)
//     --ui: as the demo runs Auto Mode (10 km region, frame step 1/60 s x time scale 40); --hourly: progress every simulated hour; --spec n: excavator preset (0 = Bagger 288, 1 = 289, 2 = 290); --terraces n; --top-down (default bottom-to-top); invariants I1-I10 are checked every 12 simulated hours; --machines: with machine states
//     --reactive: per-strip pullback instead of the planned cut blocks; --bottom-up: terraces bottom-to-top also without --ui
//
// Every run first checks the canary (a cut on flat ground with a known volume) and prints the commit; a run whose canary fails is invalid.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using G3Demos.Demos;
using LigniteDesktop;

static class Program
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    static int Main(string[] args)
    {
        if (args.Length == 0) { Console.Error.WriteLine("usage: selftest | replay <cuts.csv> [--chunk n] [--out dir] [--limit n] [--grid] | record [--hours h] [--out dir] [--ui] [--km n] [--frame-dt s] [--time-scale x] [--hourly] [--machines] [--trace [--trace-min m]] [--reactive] [--bottom-up] [--serial|--parallel]"); return 2; }
        if (args[0] == "selftest") return SelfTest.Run();
        string Opt(string name, string def) { int i = Array.IndexOf(args, name); return i >= 0 && i + 1 < args.Length ? args[i + 1] : def; }
        string outDir = Opt("--out", "terrain-dig-out");
        ExactDigWorld.ChunkCells = int.Parse(Opt("--chunk", ExactDigWorld.ChunkCells.ToString(Inv)), Inv);
        if (ExactDigWorld.ChunkCells < 2 || ExactDigWorld.ChunkCells > 1024) { Console.Error.WriteLine("--chunk must be 2..1024"); return 2; }
        Directory.CreateDirectory(outDir);
        Console.WriteLine($"commit {Commit()}  chunk {ExactDigWorld.ChunkCells} m  cores {Environment.ProcessorCount}");
        if (!Canary()) return 1;

        // --ui: as the demo's Auto Mode runs with its defaults (same flags as PR 2901): the 10 km region the UI loads and the render loop's step (frame time
        // 1/60 s x time scale 40, cut into sub-steps of at most 6 s), terraces bottom-to-top unless --top-down
        bool ui = Array.IndexOf(args, "--ui") >= 0;
        bool hourly = Array.IndexOf(args, "--hourly") >= 0;
        bool parallelCuts = Array.IndexOf(args, "--serial") < 0;
        int km = int.Parse(Opt("--km", ui ? "10" : "6"), Inv);
        var store = DgmTileStore.DownloadHambach1mAsync(km, s => Console.Error.WriteLine(s)).GetAwaiter().GetResult();
        store.DigMode = Array.IndexOf(args, "--grid") >= 0 ? DigMode.HeightGrid : DigMode.ExactBoolean;
        var all = new List<DigCutRecord>();   // every cut (the store's own log keeps the last DigLogLimit)
        store.DigLogged += all.Add;
        var proc = Process.GetCurrentProcess();
        TimeSpan cpuBefore = proc.TotalProcessorTime;
        // --trace: per-machine time series every --trace-min simulated minutes (default 10), cut events, and the anomaly report (LigniteTrace.cs, AnomalyDetectors.cs)
        bool traceOn = Array.IndexOf(args, "--trace") >= 0;
        var trace = new Trace { IntervalS = double.Parse(Opt("--trace-min", "10"), Inv) * 60 };
        double simT = 0;
        if (traceOn) store.DigLogged += r => {
            var (fc, fs) = LigniteTrace.Fins(store, r.Px, r.Py, r.ROut + 10);
            trace.Cuts.Add(new CutEvent { T = simT, Seq = r.Seq, Px = r.Px, Py = r.Py, Refused = r.Refused, FellBack = r.FellBack, Reason = r.Reason, FinCells = fc, FinSamples = fs, ExactM3 = r.ExactRemovedM3 });
        };
        var sw = Stopwatch.StartNew();
        long parallelBatches = 0, parallelMultiCutBatches = 0, parallelSteps = 0, overlapFallbacks = 0;
        if (args[0] == "replay") {
            var lines = File.ReadAllLines(args[1]);
            string[] hdr = lines[0].Split(',');
            int limit = int.Parse(Opt("--limit", "1000000"), Inv);
            foreach (string l in lines.Skip(1).Take(limit)) {
                string[] f = l.Split(',');
                double G(string k) => double.Parse(f[Array.IndexOf(hdr, k)], Inv);
                store.Carve(G("px"), G("py"), G("axis"), G("lo"), G("hi"), G("rin"), G("rout"), G("floor"), G("window"), G("tanb"), out _);
            }
            string fp = Opt("--finprobe", null);   // x,y,r: list the fin cells (z, the four neighbours 4 m away) after the replayed cuts
            if (fp != null) {
                var q = fp.Split(',').Select(v => double.Parse(v, Inv)).ToArray();
                LigniteTrace.DumpFins(store, q[0], q[1], q[2]);
            }
        } else if (args[0] == "record") {
            double hours = double.Parse(Opt("--hours", "6"), Inv);
            var spec = ExcavatorSpec.Presets[Math.Clamp(int.Parse(Opt("--spec", "0"), Inv), 0, ExcavatorSpec.Presets.Length - 1)];   // the UI's excavator combo (0 = Bagger 288)
            bool topDown = ui ? Array.IndexOf(args, "--top-down") >= 0 : Array.IndexOf(args, "--bottom-up") < 0;   // UI: bottom-to-top unless --top-down; old recorder: top-down
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true, Slices = 1, Pendel = true, SweepTotalDeg = 80, CutDepth = 6,
                HighWindow = (float)Math.Min(30, spec.MaxBench), DeepWindow = 8, BatterDeg = 38, Terraces = int.Parse(Opt("--terraces", "0"), Inv), TopDown = topDown, BothDirections = true, Spec = spec,
                PlannedBlocks = Array.IndexOf(args, "--reactive") < 0 };   // UI defaults; --reactive: the per-strip pullback instead of planned blocks
            int nExc = int.Parse(Opt("--excavators", "3"), Inv);
            int nSp = int.Parse(Opt("--spreaders", "2"), Inv);
            var invCount = new Dictionary<string, int>(); var invFirstStep = new Dictionary<string, int>();
            bool faces = Array.IndexOf(args, "--faces") >= 0; bool invFirstSeen = false; double invEveryMin = Array.IndexOf(args, "--inv-every") >= 0 ? double.Parse(args[Array.IndexOf(args, "--inv-every") + 1], CultureInfo.InvariantCulture) : 0;   // single-face angle statistics of the real terrain now and of the demo's cut faces after the run (FaceAngles.cs)
            DgmTileStore original = null;
            if (faces) {
                original = store.Clone();
                var real = FaceAngles.Measure(store, new[] { 5.0, 10.0 }, null);
                Console.WriteLine("FACES real terrain: h=5 m " + FaceAngles.Describe(real[0]) + " | h=10 m " + FaceAngles.Describe(real[1]));
            }
            var net = new ConveyorNetwork(); var coord = new AutoMineCoordinator { ParallelExcavatorCuts = parallelCuts };
            coord.Flow.Seed = ulong.Parse(Opt("--seed", "1"), Inv);   // the flow model's seed (breakdowns, weather): a second seed shows whether a result depends on one random draw
            Console.WriteLine(coord.BuildAndStart(store, net, nExc, nSp, opts));
            Console.WriteLine("dump room at start (loose m3): " + string.Join(", ", coord.DumpRoomAtStartM3.Select(v => v.ToString("F0", Inv))));
            Console.WriteLine(FormattableString.Invariant($"setup: region {km} km, spec {spec.Name}, terraces {(topDown ? "top-down" : "bottom-to-top")}, planned blocks {opts.PlannedBlocks}"));
            // --ui matches the demo's frame loop: one coordinator step per frame of --frame-dt s at --time-scale x, split into sub-steps of at most 6 s
            float frameDt = float.Parse(Opt("--frame-dt", ui ? "0.016667" : "0"), Inv), timeScale = float.Parse(Opt("--time-scale", "40"), Inv);
            float stepDt = frameDt > 0 ? frameDt * timeScale : 6f;
            int subSteps = Math.Clamp((int)MathF.Ceiling(stepDt / 6f), 1, 32);
            int perHour = Math.Max(1, (int)Math.Round(3600.0 / stepDt));
            int steps = (int)Math.Round(hours * perHour);
            int printEvery = hourly ? perHour : perHour * 24;
            int traceEvery = Math.Max(1, (int)Math.Round(trace.IntervalS / stepDt));
            if (traceOn) {
                var fb = coord.Excavators.Select(e => LigniteTrace.Fins(store, e.Pos.X, e.Pos.Y, 90)).ToList();
                trace.FinBaseline = (double)fb.Sum(f => f.cells) / Math.Max(1, fb.Sum(f => f.samples));
                Console.WriteLine($"trace every {trace.IntervalS / 60:F0} min; fin control rate on the untouched terrain {100 * trace.FinBaseline:F3} %");
                LigniteTrace.Snapshot(trace, 0, coord, store, net, true);
            }
            if (invEveryMin > 0) {   // --inv-every <minutes>: the invariants at every check of this cadence (0.001 = every step), and once before the first step (start-up states that a 12 h cadence hides)
                var v00 = MineInvariants.Check(coord, store, net, 0.0001);
                { var hp = net.HeightPlan; if (hp != null) Console.WriteLine($"  NETPLAN feasible={hp.Feasible} vertices={hp.Vertices} constraints={hp.Constraints} maxPlannedGrade={hp.MaxPlannedGradeDeg:F1} cycle=[{string.Join(" | ", hp.Cycle)}]"); }
                { { var segs = new List<(string n, IReadOnlyList<System.Numerics.Vector2> p)>(); foreach (var sg in net.Segments) if (sg.Points != null && sg.Points.Count >= 2 && sg.Name != null && !sg.Name.StartsWith("Kipp")) segs.Add((sg.Name, sg.Points));
                  Func<System.Numerics.Vector2, IReadOnlyList<System.Numerics.Vector2>, double> dist = (q, pl) => { double bd = 1e9; for (int k = 0; k + 1 < pl.Count; ++k) { var a = pl[k]; var b = pl[k+1]; var ab = b - a; float l2 = ab.LengthSquared(); float t = l2 > 0 ? Math.Clamp(System.Numerics.Vector2.Dot(q - a, ab) / l2, 0f, 1f) : 0f; bd = Math.Min(bd, (q - (a + t * ab)).Length()); } return bd; };
                  for (int a = 0; a < segs.Count; ++a) for (int b = 0; b < segs.Count; ++b) { if (a == b) continue; double len = 0; int cnt = 0; var pa = segs[a].p; double tot = 0; for (int k = 0; k + 1 < pa.Count; ++k) { double L = (pa[k+1]-pa[k]).Length(); int m = Math.Max(1, (int)(L / 5)); for (int j = 0; j < m; ++j) { var q = pa[k] + (pa[k+1]-pa[k]) * ((j + 0.5f) / m); tot += L / m; if (dist(q, segs[b].p) < 8.0) len += L / m; } } if (len > 20) Console.WriteLine($"  OVERLAP {segs[a].n} within 8 m of {segs[b].n}: {len:F0} m of {tot:F0} m"); } }
                var hp2 = net.HeightPlan; if (hp2 != null) foreach (var kv in hp2.Profiles) { var (pp, pz) = kv.Value; string nm = null; foreach (var sg in net.Segments) if (ReferenceEquals(sg.Points, kv.Key)) nm = sg.Name; if (nm == null || !(nm.StartsWith("Strossenband (Bagger_1)")||nm.StartsWith("Sammelband (Bagger_1)"))) continue; var sb = new System.Text.StringBuilder(); for (int q = (nm.StartsWith("Samm")?0:Math.Max(0, pp.Count - 6)); q < pp.Count; ++q) sb.Append($" [{q}] ({pp[q].X:F0},{pp[q].Y:F0}) plan {pz[q]:F1} ground {store.SampleHeight(pp[q].X, pp[q].Y):F1} stand={store.StandLevelAt(pp[q].X, pp[q].Y, out double _sz)}"); Console.WriteLine($"  PLANTAIL {nm} n={pp.Count}:{sb} giveUps={store.RepairGiveUps}"); } }
                Console.WriteLine("  INVPRE before any step: " + (v00.Count == 0 ? "all hold" : string.Join("; ", v00)) + $" (stepDt {stepDt}, subSteps {subSteps})");
                foreach (var sg in net.Segments) {
                    if (!ConveyorNetwork.IsGroundBelt(sg)) continue;
                    double gg = TerrainPlanner.MaxGradeDeg(store, sg.Points); if (gg <= 16.8) continue;
                    { var pp = sg.Points; double dacc = 0; var smp = new List<(double d, double z)>(); for (int k = 1; k < pp.Count; ++k) { double L = System.Numerics.Vector2.Distance(pp[k - 1], pp[k]); for (double t = 0; t < L; t += 1.5) { var q = System.Numerics.Vector2.Lerp(pp[k - 1], pp[k], (float)(t / L)); smp.Add((dacc + t, store.SampleHeight(q.X, q.Y))); } dacc += L; }
                      { double wd = 0, wg = 0; for (int a = 0; a < smp.Count; ++a) for (int b = a + 1; b < smp.Count; ++b) { double ds = smp[b].d - smp[a].d; if (ds < 3 || ds > 6.01) continue; double g = Math.Atan(Math.Abs(smp[b].z - smp[a].z) / ds) * 180 / Math.PI; if (g > wg) { wg = g; wd = smp[a].d; } }
                        Console.WriteLine(FormattableString.Invariant($"  INVPRE worst {wg:F1} deg at arc {wd:F0} of {dacc:F0} m: ") + string.Join(" ", smp.Where(q => Math.Abs(q.d - wd) < 20).Where((q, i) => i % 2 == 0).Select(q => $"{q.d:F0}:{q.z:F1}"))); }
                      Console.WriteLine("  INVPRE profile first 60 m: " + string.Join(" ", smp.Where(q => q.d < 60).Where((q, i) => i % 2 == 0).Select(q => $"{q.d:F0}:{q.z:F1}")));
                      Console.WriteLine("  INVPRE profile (every 3 m, last 60 m): " + string.Join(" ", smp.Where(q => q.d > dacc - 60).Where((q, i) => i % 2 == 0).Select(q => $"{q.d - dacc:F0}:{q.z:F1}"))); }
                    Console.WriteLine(FormattableString.Invariant($"  INVPRE belt {sg.Name}: {sg.Points.Count} points, worst {gg:F1} deg, from {sg.From.Position.X:F0},{sg.From.Position.Y:F0} to {sg.To.Position.X:F0},{sg.To.Position.Y:F0}: {string.Join(" ", sg.Points.Take(4).Select(pt => $"({pt.X:F0},{pt.Y:F0})"))}"));
                }
            }
            for (int i = 0; i < steps; ++i) {
                simT = (i + 1) * (double)stepDt;
                for (int s = 0; s < subSteps; ++s)
                    coord.Step(stepDt / subSteps, 0f, store, net, out _);
                if ((i + 1) % Math.Max(1, perHour / 2) == 0) foreach (var e in coord.Excavators) {
                    double th = (i + 1) / (double)perHour; double capB = e.Spec.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor;
                    Console.WriteLine(FormattableString.Invariant($"  UTIL {th:F1} h {e.Id} dug {e.ExcavatedBankM3:F0} nameplate {capB * th:F0} util {e.ExcavatedBankM3 / (capB * th):F2} phase {e.Phase} cutS {e.PhaseSeconds[(int)ExcavatorPhase.Cutting]:F0} blockedS {e.BlockedSeconds:F0} downS {e.DownSeconds:F0} cd {e.CooldownSeconds:F0}"));
                }
                if (traceOn && (i + 1) % traceEvery == 0) LigniteTrace.Snapshot(trace, simT, coord, store, net, ((i + 1) / traceEvery) % 3 == 0);
                if (hourly && Array.IndexOf(args, "--machines") >= 0 && (i + 1) % perHour == 0) {   // spreaders and excavators, once per simulated hour
                    double hr = (i + 1) / (double)perHour;
                    foreach (var sp in coord.Spreaders)
                        Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {sp.id} {sp.agent.Mode} {sp.agent.State}: buffer {sp.agent.PendingBankM3:F0}/{sp.agent.BufferBankM3:F0} m3, placed {sp.agent.PlacedLooseM3:F0} m3 loose, stalled {sp.agent.StalledSeconds:F0} s, planum {sp.agent.BenchPlanumZ:F1} m, at {sp.agent.BswDistanceM:F0}/{sp.dumpBench.LengthM:F0} m of its bench"));
                    foreach (var e in coord.Excavators)
                        Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {e.Id} {e.Phase}: station {e.StationIndex}/{e.Stations.Count}, stand z {e.Z:F1}, slice {e.TerraceIndex + 1}/{e.TerraceCount} floor {e.ActiveTerraceFloorZ:F1}, reach top {e.StationReachTopZ:F1}, blocked by the belt {e.IsBlockedDownstream}, dug {e.ExcavatedBankM3:F0} m3"));
                }
                if (invEveryMin > 0 && (i + 1) % Math.Max(1, (int)(perHour * invEveryMin / 60.0)) == 0) {
                    var v0 = MineInvariants.Check(coord, store, net, (i + 1) / (double)perHour);
                    foreach (var vv in v0) { string code = vv.Id; invCount[code] = invCount.GetValueOrDefault(code) + 1; if (!invFirstStep.ContainsKey(code)) { invFirstStep[code] = i + 1; Console.WriteLine(FormattableString.Invariant($"  INVNEW {code} first at step {i + 1} ({(i + 1) / (double)perHour:F3} h): {vv.ToString()}")); }
                        if (code != "I5") { foreach (var sg in net.Segments) { if (sg.Points == null || !vv.Message.Contains(sg.Name)) continue; var rs = TerrainPlanner.Resample(new List<System.Numerics.Vector2>(sg.Points), 3f); int bi = 0; double bg = 0; for (int q = 1; q < rs.Count; ++q) { double gg = Math.Abs(store.SampleHeight(rs[q].X, rs[q].Y) - store.SampleHeight(rs[q-1].X, rs[q-1].Y)); if (gg > bg) { bg = gg; bi = q; } }
                            var sbx = new System.Text.StringBuilder(); for (int q = Math.Max(0, bi - 8); q < Math.Min(rs.Count, bi + 8); ++q) sbx.Append($" {q*3}:{store.SampleHeight(rs[q].X, rs[q].Y):F1}");
                            Console.WriteLine($"  INVDIAG {sg.Name} pts={sg.Points.Count} len={(rs.Count-1)*3} worstStep {bg:F2} m at arc {bi*3} ({rs[bi].X:F0},{rs[bi].Y:F0}) hasPlan={store.TryGetBeltPlan(sg.Points, out var dpts, out var dz)} giveUps={store.RepairGiveUps} stand={store.StandLevelAt(rs[bi].X, rs[bi].Y, out double dsz)} profile:{sbx}");
                            if (store.TryGetBeltPlan(sg.Points, out var pp2, out var pz2)) { double bestd = 1e9; int bj = 0; for (int q = 0; q < pp2.Count; ++q) { double dd = System.Numerics.Vector2.Distance(pp2[q], rs[bi]); if (dd < bestd) { bestd = dd; bj = q; } } Console.WriteLine($"  INVDIAG nearest plan point {bj}/{pp2.Count} at {bestd:F1} m: plan z {pz2[bj]:F1} ground {store.SampleHeight(pp2[bj].X, pp2[bj].Y):F1}"); }
                            foreach (var kv in store.ProtectedRepairsBySource) Console.WriteLine("  INVDIAG repairs " + kv.Key + " " + kv.Value); } } }
                    if (v0.Count > 0 && !invFirstSeen) {
                        invFirstSeen = true;
                        Console.WriteLine(FormattableString.Invariant($"  INVFIRST at step {i + 1} ({(i + 1) / (double)perHour:F3} h), cuts so far {all.Count}: {string.Join("; ", v0)}"));
                        foreach (var kv in store.ProtectedRepairsBySource) Console.WriteLine("  INVFIRST repairs " + kv.Key + " " + kv.Value);
                    }
                }
                if ((i + 1) % (12 * perHour) == 0) {   // invariants (I1-I10) as a state check, twice a day
                    var viol = MineInvariants.Check(coord, store, net, (i + 1) / (double)perHour);
                    Console.WriteLine(viol.Count == 0 ? "  INVARIANTS: all hold" : "  INVARIANTS VIOLATED: " + string.Join("; ", viol)); Console.WriteLine($"  PLANSTATS standRefusals={store.StandRefusals} ({string.Join(",", store.StandRefusalsByMachine.Select(kv => kv.Key + "=" + kv.Value))}) stale={store.PlanStale} fallbacks={store.PlanFallbacks} resolves={net.PlanResolves} by belt: " + (store.PlanFallbacksByBelt.Count == 0 ? "none" : string.Join(", ", store.PlanFallbacksByBelt.Select(kv => kv.Key + "=" + kv.Value)))); Console.WriteLine("  INVCOUNTS (per-step checks with a violation, by invariant): " + (invCount.Count == 0 ? "none" : string.Join(", ", invCount.Select(kv => kv.Key + "=" + kv.Value))));
                    Console.WriteLine("  stand ranges / shortfalls / refused steps: " + string.Join(" | ", coord.Excavators.Select(u => $"{u.Id} {u.MaxStandRangeM:F2} m / {u.FaceAdvanceShortfalls} / {u.RefusedTravelSteps}")));
                }
                if ((i + 1) % printEvery == 0 || i == steps - 1) {
                    double simH = (i + 1) * stepDt / 3600.0;
                    if (traceOn) {
                        foreach (var (sid, _, sp, _) in coord.Spreaders)
                            Console.WriteLine(FormattableString.Invariant($"  {simH,5:F0} h {sid} {sp.Mode}: buffer {sp.PendingBankM3:F0}/{sp.BufferBankM3:F0} m3, placed {sp.PlacedLooseM3:F0} m3 loose, shifts {coord.GetSpreaderShiftCount(sid)}, z {sp.Z:F1} m"));
                        foreach (var ex in coord.Excavators)
                            Console.WriteLine(FormattableString.Invariant($"  {simH,5:F0} h {ex.Id}->{ex.AssignedSpreaderId} {ex.Phase}: station {ex.StationIndex + 1}/{ex.Stations.Count}, stand z {ex.Z:F1}, slice {ex.TerraceIndex + 1}/{ex.TerraceCount} floor {ex.ActiveTerraceFloorZ:F1}, blocked {ex.BlockedSeconds / 3600:F2} h, dug {ex.ExcavatedBankM3:F0} m3"));
                    }
                    Console.WriteLine(FormattableString.Invariant($"  {simH:F0} h: {all.Count} cuts, refused {store.RefusedCuts}, pulled back {store.PulledBackStrips}, fall-backs {store.FallbackCuts}, skipped strips {store.UnreachableStrips}, wall {sw.Elapsed.TotalSeconds:F0} s"));
                }
            }
            if (faces) {
                bool Changed(double x, double y) { for (int dx = -15; dx <= 15; dx += 15) for (int dy = -15; dy <= 15; dy += 15) if (Math.Abs(store.SampleHeight(x + dx, y + dy) - original.SampleHeight(x + dx, y + dy)) > 0.3) return true; return false; }
                var cut = FaceAngles.Measure(store, new[] { 5.0, 10.0 }, Changed);
                Console.WriteLine("FACES demo cut faces (changed area): h=5 m " + FaceAngles.Describe(cut[0]) + " | h=10 m " + FaceAngles.Describe(cut[1]));
                foreach (var (name, sign) in new[] { ("lowered (cut) cells", 1.0), ("raised (dump) cells", -1.0) }) {
                    var part = FaceAngles.Measure(store, new[] { 5.0, 10.0 }, (x, y) => sign * (original.SampleHeight(x, y) - store.SampleHeight(x, y)) > 1.0);
                    Console.WriteLine("FACES demo " + name + ": h=5 m " + FaceAngles.Describe(part[0]) + " | h=10 m " + FaceAngles.Describe(part[1]));
                    var steep = new List<(double x, double y, double a, double sEnd)>();
                    FaceAngles.Measure(store, new[] { 5.0, 10.0 }, (x, y) => sign * (original.SampleHeight(x, y) - store.SampleHeight(x, y)) > 1.0, 4.0, steep);
                    foreach (var q in steep.Where((_, i) => i % 40 == 0).Take(3)) {
                        double px = q.x, py = q.y; var sb2 = new StringBuilder();
                        for (int i = 0; i < 60; ++i) {
                            double gx = (store.SampleHeight(px + 1, py) - store.SampleHeight(px - 1, py)) / 2, gy = (store.SampleHeight(px, py + 1) - store.SampleHeight(px, py - 1)) / 2, g = Math.Sqrt(gx * gx + gy * gy); if (g < 1e-3) break;
                            sb2.Append(FormattableString.Invariant($" [{px:F0},{py:F0} z{store.SampleHeight(px, py):F1} o{original.SampleHeight(px, py):F1}]")); px -= gx / g; py -= gy / g;
                        }
                        Console.WriteLine("  PROFILE " + q.x.ToString("F0") + "," + q.y.ToString("F0") + ":" + sb2);
                    }
                    foreach (var q in steep.Take(25)) {
                        double near = double.MaxValue; string who = "";
                        foreach (var (sid, _, sp, _) in coord.Spreaders) { double d = Math.Sqrt((sp.Pos.X - q.x) * (sp.Pos.X - q.x) + (sp.Pos.Y - q.y) * (sp.Pos.Y - q.y)); if (d < near) { near = d; who = sid; } }
                        Console.WriteLine(FormattableString.Invariant($"  STEEP[{name}] at {q.x:F0},{q.y:F0} angle {q.a:F1} z {store.SampleHeight(q.x, q.y):F1} dz {original.SampleHeight(q.x, q.y) - store.SampleHeight(q.x, q.y):F1} slope2m {SlopeDeg(store, q.x, q.y):F1} nearest spreader {who} {near:F0} m"));
                    }
                }
            }
            parallelBatches = coord.ParallelCutBatches;
            parallelMultiCutBatches = coord.ParallelMultiCutBatches;
            parallelSteps = coord.ParallelPreparedExcavatorSteps;
            overlapFallbacks = coord.SerialOverlapFallbacks;
            var list = new StringBuilder("px,py,axis,lo,hi,rin,rout,floor,window,tanb\n");
            foreach (var r in all)
                list.Append(string.Join(",", new[] { r.Px, r.Py, r.Axis, r.Lo, r.Hi, r.RIn, r.ROut, r.FloorZ, r.Window, r.TanBatter }.Select(v => v.ToString("R", Inv)))).Append('\n');
            File.WriteAllText(Path.Combine(outDir, "cuts.csv"), list.ToString());
            if (traceOn) {
                LigniteTrace.Write(trace, outDir, hours, Commit());
                var an = AnomalyDetectors.Run(trace);
                Console.WriteLine($"trace: {an.Count} anomalies ({an.Count(a => a.Severity == "critical")} critical): " + string.Join(", ", an.GroupBy(a => a.Detector).Select(g => $"{g.Key} {g.Count()}")));
            }
            Console.WriteLine($"{all.Count} cuts in {hours} h sim = {all.Count / hours:F1} cuts per simulated hour");
            Console.WriteLine(FormattableString.Invariant($"planned blocks {opts.PlannedBlocks}: excavated {store.ExcavatedM3:F0} m3, terraces skipped at plan time {coord.Excavators.Sum(e => e.UnreachableTerraces)}, bench raise steps [{string.Join(", ", coord.BenchRaiseSteps)}]"));
        } else { Console.Error.WriteLine("unknown mode " + args[0]); return 2; }
        double wall = sw.Elapsed.TotalSeconds;
        double cpuSec = (proc.TotalProcessorTime - cpuBefore).TotalSeconds;
        double avgCores = wall > 1e-6 ? cpuSec / wall : 0.0;
        double cpuPct = 100.0 * avgCores / Math.Max(1, Environment.ProcessorCount);
        Report(all, outDir, wall);
        string terrainHash = MinePlan.TerrainRefOf(store).Id;
        string cutLogHash = ComputeDeterministicCutLogHash(all);
        string cutsCsvHash = File.Exists(Path.Combine(outDir, "cuts.csv")) ? Sha256Hex(File.ReadAllBytes(Path.Combine(outDir, "cuts.csv"))) : "-";
        // the no-overhang invariant as a state check over every chunk the run built (independent of the cut-time check that refuses)
        int overhangColumns = store.ExactWorld?.WorldOverhangColumns() ?? 0;
        // the repair folds the cut-time check leaves out (it judges only the roof a cut adds): logged so these defects stay visible
        var folds = store.ExactWorld?.WorldFolds() ?? (0, 0, 0.0, 0.0);
        string foldLine = FormattableString.Invariant($"downward folds in the world: {folds.triangles} triangles in {folds.chunks} chunks, plan area {folds.totalM2:G3} m2, largest triangle {folds.maxTriangleM2:G3} m2; old fold area inside cut chunks (not judged): sum {all.Sum(r => r.OldFoldAreaM2):G3} m2, max per cut {(all.Count > 0 ? all.Max(r => r.OldFoldAreaM2) : 0):G3} m2\n");
        string tail = string.Concat(
            FormattableString.Invariant($"mode={(parallelCuts ? "parallel" : "serial")}  wall={wall:F2} s  cpu={cpuSec:F2} s  avg_cores={avgCores:F2}/{Environment.ProcessorCount} ({cpuPct:F1}%)\n"),
            FormattableString.Invariant($"parallel_batches={parallelBatches}  parallel_multicut_batches={parallelMultiCutBatches}  parallel_exc_steps={parallelSteps}  overlap_fallbacks={overlapFallbacks}  exact_chunks={store.ExactWorld?.ChunkCount ?? 0}  exact_tris={store.ExactWorld?.TotalTriangles ?? 0}\n"),
            $"terrain_sha256={terrainHash}\n",
            $"cutlog_sha256={cutLogHash}\n",
            $"cutscsv_sha256={cutsCsvHash}\n",
            FormattableString.Invariant($"grid-mode removed {all.Sum(r => r.GridRemovedM3):F0} m3 (grid cuts {store.GridCuts}); refused {store.RefusedCuts}; pullback retries {store.PullbackRetries}; strips pulled back {store.PulledBackStrips}; strips skipped (ground above the reach) {store.UnreachableStrips}; overhang columns in the world {overhangColumns}\n"),
            foldLine);
        File.AppendAllText(Path.Combine(outDir, "summary.md"), tail);
        Console.Write(tail);
        return store.FallbackCuts != 0 ? 3 : overhangColumns != 0 ? 4 : 0;
    }

    static double SlopeDeg(DgmTileStore st, double x, double y) { double gx = (st.SampleHeight(x + 1, y) - st.SampleHeight(x - 1, y)) / 2, gy = (st.SampleHeight(x, y + 1) - st.SampleHeight(x, y - 1)) / 2; return Math.Atan(Math.Sqrt(gx * gx + gy * gy)) * 180 / Math.PI; }

    static string Sha256Hex(byte[] data)
    {
        using var sha = SHA256.Create();
        return Convert.ToHexString(sha.ComputeHash(data)).ToLowerInvariant();
    }

    static string ComputeDeterministicCutLogHash(List<DigCutRecord> log)
    {
        var sb = new StringBuilder();
        foreach (var r in log) {
            sb.Append(FormattableString.Invariant($"{r.Seq}|{(int)r.RequestedMode}|{(int)r.UsedMode}|{r.FellBack}|{r.Refused}|{r.Reason}|{r.ChunksCut}|{r.ChunksChanged}|{r.TrisBefore}|{r.TrisAfter}|{r.CutterTriangles}|{r.FootprintColumns}|{r.CandidatePairs}|{r.IntersectingPairs}|"));
            sb.Append(FormattableString.Invariant($"{BitConverter.DoubleToInt64Bits(r.ExactRemovedM3)}|{BitConverter.DoubleToInt64Bits(r.BookedM3)}|{BitConverter.DoubleToInt64Bits(r.AnalyticSweepM3)}|{BitConverter.DoubleToInt64Bits(r.GridRemovedM3)}|"));
            sb.Append(FormattableString.Invariant($"{BitConverter.DoubleToInt64Bits(r.OverhangAreaM2)}|{BitConverter.DoubleToInt64Bits(r.RepairFoldAreaM2)}|"));
            sb.Append(FormattableString.Invariant($"{r.OverhangCells}|{r.SeamMismatches}|{r.ChunksWithTinyTriangles}|{r.ChunksResynced}|{r.RepairEdits}|{r.RoundingCrossings}|{r.SeamSplits}|{r.SeamSnaps}|{r.EmptyShells}|"));
            sb.Append(FormattableString.Invariant($"{BitConverter.DoubleToInt64Bits(r.Px)}|{BitConverter.DoubleToInt64Bits(r.Py)}|{BitConverter.DoubleToInt64Bits(r.Axis)}|{BitConverter.DoubleToInt64Bits(r.Lo)}|{BitConverter.DoubleToInt64Bits(r.Hi)}|"));
            sb.Append(FormattableString.Invariant($"{BitConverter.DoubleToInt64Bits(r.RIn)}|{BitConverter.DoubleToInt64Bits(r.ROut)}|{BitConverter.DoubleToInt64Bits(r.FloorZ)}|{BitConverter.DoubleToInt64Bits(r.Window)}|{BitConverter.DoubleToInt64Bits(r.TanBatter)}\n"));
        }
        return Sha256Hex(Encoding.UTF8.GetBytes(sb.ToString()));
    }

    /// <summary> the build that produced a run: the full SHA of HEAD, "-dirty" when the working tree differs from it, and the branch; runs of different builds must never look alike in a log </summary>
    static string Commit()
    {
        string sha = Environment.GetEnvironmentVariable("GITHUB_SHA");
        string Git(string args) {
            try {
                var p = Process.Start(new ProcessStartInfo("git", args) { RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false });
                string o = p.StandardOutput.ReadToEnd().Trim(); p.WaitForExit(); return p.ExitCode == 0 ? o : null;
            } catch (Exception) { return null; }
        }
        string head = string.IsNullOrEmpty(sha) ? Git("rev-parse HEAD") : sha;
        if (head == null) return "unknown";
        string status = Git("status --porcelain --untracked-files=no");
        string branch = Git("rev-parse --abbrev-ref HEAD");
        return head + (string.IsNullOrEmpty(status) ? "" : "-dirty") + (branch != null && branch != "HEAD" ? " (" + branch + ")" : "");
    }

    /// <summary> flat ground at 50 m, a 2 rad sector of the ring 0.5..30 m with a 45 deg batter to 40 m, floor 30 m: exact volume against the analytic sweep </summary>
    static bool Canary()
    {
        var flat = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
        flat.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 30.0, 30.0, 40.0, 1.0, out double booked);
        var r = flat.DigLog[^1];
        double rel = Math.Abs(r.ExactRemovedM3 / r.AnalyticSweepM3 - 1.0);
        bool ok = r.Clean && rel < 0.005 && Math.Abs(booked / r.ExactRemovedM3 - 1.0) < 0.01;
        Console.WriteLine($"canary: exact {r.ExactRemovedM3:F1} m3, analytic {r.AnalyticSweepM3:F1} m3, booked {booked:F1} m3 -> {(ok ? "OK" : "FAILED")}");
        return ok;
    }

    static double Q(List<double> v, double p) { if (v.Count == 0) return double.NaN; var s = v.OrderBy(x => x).ToList(); return s[Math.Min(s.Count - 1, (int)(p * s.Count))]; }

    static void Report(List<DigCutRecord> log, string outDir, double wall)
    {
        var keys = log.SelectMany(r => r.Phases.Keys).Distinct().OrderBy(k => k).ToList();
        var csv = new StringBuilder("seq,used,fellback,refused,overhang_m2,repair_fold_m2,old_fold_m2,reason,chunks,changed,ms,tris_before,tris_after,cutter_tris,footprint,candidate_pairs,intersecting_pairs,exact_m3,booked_m3,analytic_m3,grid_m3,overhang_cells,seam_mismatches,tiny_chunks,resynced,repair_edits,rounding_crossings," + string.Join(",", keys) + "\n");
        foreach (var r in log)
            csv.Append(FormattableString.Invariant($"{r.Seq},{r.UsedMode},{r.FellBack},{r.Refused},{r.OverhangAreaM2:F4},{r.RepairFoldAreaM2:G3},{r.OldFoldAreaM2:G3},\"{r.Reason.Replace('"', '\'')}\",{r.ChunksCut},{r.ChunksChanged},{r.Ms:F2},{r.TrisBefore},{r.TrisAfter},{r.CutterTriangles},{r.FootprintColumns},{r.CandidatePairs},{r.IntersectingPairs},{r.ExactRemovedM3:F3},{r.BookedM3:F3},{r.AnalyticSweepM3:F3},{r.GridRemovedM3:F3},{r.OverhangCells},{r.SeamMismatches},{r.ChunksWithTinyTriangles},{r.ChunksResynced},{r.RepairEdits},{r.RoundingCrossings},"))
               .Append(string.Join(",", keys.Select(k => r.Phases.TryGetValue(k, out double v) ? v.ToString("F2", Inv) : "0"))).Append('\n');
        File.WriteAllText(Path.Combine(outDir, "cuts-result.csv"), csv.ToString());

        var ok = log.Where(r => r.UsedMode == DigMode.ExactBoolean && !r.FellBack && !r.Refused).ToList();
        var ms = ok.Select(r => r.Ms).ToList();
        double exact = ok.Sum(r => r.ExactRemovedM3), booked = ok.Sum(r => r.BookedM3);
        var sb = new StringBuilder();
        sb.AppendLine($"cuts {log.Count}, exact {ok.Count}, refused (would overhang) {log.Count(r => r.Refused)}, fall-backs {log.Count(r => r.FellBack)}, overhang cells committed {log.Sum(r => r.OverhangCells)}, seam mismatches {log.Sum(r => r.SeamMismatches)}, wall {wall:F1} s");
        sb.AppendLine(FormattableString.Invariant($"empty shells removed: {log.Sum(r => r.EmptyShells)}, seam snaps {log.Sum(r => r.SeamSnaps)}, seam splits {log.Sum(r => r.SeamSplits)}"));
        sb.AppendLine(FormattableString.Invariant($"per cut ms: mean {ms.DefaultIfEmpty(0).Average():F1}, p50 {Q(ms, 0.5):F1}, p95 {Q(ms, 0.95):F1}, max {ms.DefaultIfEmpty(0).Max():F1}"));
        sb.AppendLine(FormattableString.Invariant($"volume: exact {exact:F0} m3, booked {booked:F0} m3 ({100 * (booked - exact) / Math.Max(1, exact):F2} %)"));
        sb.AppendLine("| phase | sum s | % of cut wall | p50 ms | p95 ms |");
        sb.AppendLine("|---|---:|---:|---:|---:|");
        double tot = ms.Sum();
        foreach (string k in keys) {
            var v = ok.Select(r => r.Phases.TryGetValue(k, out double x) ? x : 0).ToList();
            sb.AppendLine(FormattableString.Invariant($"| {k} | {v.Sum() / 1000:F2} | {100 * v.Sum() / Math.Max(1e-9, tot):F1} | {Q(v, 0.5):F1} | {Q(v, 0.95):F1} |"));
        }
        foreach (var (name, sel) in new (string, Func<DigCutRecord, double>)[] {
            ("chunk triangles before", r => r.TrisBefore), ("cutter triangles", r => r.CutterTriangles), ("chunks", r => r.ChunksCut), ("chunks changed", r => r.ChunksChanged),
            ("candidate pairs", r => r.CandidatePairs), ("intersecting pairs", r => r.IntersectingPairs), ("rounding crossings", r => r.RoundingCrossings) }) {
            var v = ok.Select(sel).ToList();
            sb.AppendLine(FormattableString.Invariant($"{name}: p50 {Q(v, 0.5):F0}, p95 {Q(v, 0.95):F0}, sum {v.Sum():F0}"));
        }
        File.WriteAllText(Path.Combine(outDir, "summary.md"), sb.ToString());
        Console.Write(sb.ToString());
    }
}
