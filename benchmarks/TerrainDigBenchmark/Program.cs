// Terrain cuts as a real-data class for the exact Boolean: the lignite demo's excavator cuts (ExactDigWorld, chunk solids minus the wheel's reach
// envelope) replayed on the NRW DGM1 Hambach block. The terrain is fetched at run time by the demo's own loader (DgmTileStore.DownloadHambach1mAsync,
// opengeodata.nrw.de, licence dl-de/zero-2-0, cached in the local app data; nothing is committed). The committed cut list holds cut parameters only.
//
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- replay benchmarks/TerrainDigBenchmark/cuts-hambach-6h.csv [--chunk 16] [--out dir] [--limit n]
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- record [--hours 6] [--out dir] [--reactive]      (auto mode, UI defaults: writes a new cut list; --reactive: per-strip pullback instead of planned blocks)
//   record --ui [--hours h] [--reactive] [--top-down] [--hourly]: as the demo runs Auto Mode (10 km region, frame step 1/60 s x 40, terraces bottom-to-top), flags as PR 2901
//
// Every run first checks the canary (a cut on flat ground with a known volume) and prints the commit; a run whose canary fails is invalid.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using G3Demos.Demos;
using LigniteDesktop;

static class Program
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    static int Main(string[] args)
    {
        if (args.Length == 0) { Console.Error.WriteLine("usage: replay <cuts.csv> [--chunk n] [--out dir] [--limit n] [--grid] | record [--hours h] [--out dir] [--reactive] [--ui] [--km n] [--frame-dt s] [--time-scale x] [--spec n] [--terraces n] [--top-down|--bottom-up] [--hourly]"); return 2; }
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
        int km = int.Parse(Opt("--km", ui ? "10" : "6"), Inv);
        var store = DgmTileStore.DownloadHambach1mAsync(km, s => Console.Error.WriteLine(s)).GetAwaiter().GetResult();
        store.DigMode = Array.IndexOf(args, "--grid") >= 0 ? DigMode.HeightGrid : DigMode.ExactBoolean;
        var all = new List<DigCutRecord>();   // every cut (the store's own log keeps the last DigLogLimit)
        store.DigLogged += all.Add;
        var sw = Stopwatch.StartNew();
        if (args[0] == "replay") {
            var lines = File.ReadAllLines(args[1]);
            string[] hdr = lines[0].Split(',');
            int limit = int.Parse(Opt("--limit", "1000000"), Inv);
            foreach (string l in lines.Skip(1).Take(limit)) {
                string[] f = l.Split(',');
                double G(string k) => double.Parse(f[Array.IndexOf(hdr, k)], Inv);
                store.Carve(G("px"), G("py"), G("axis"), G("lo"), G("hi"), G("rin"), G("rout"), G("floor"), G("window"), G("tanb"), out _);
            }
        } else if (args[0] == "record") {
            double hours = double.Parse(Opt("--hours", "6"), Inv);
            var spec = ExcavatorSpec.Presets[Math.Clamp(int.Parse(Opt("--spec", "0"), Inv), 0, ExcavatorSpec.Presets.Length - 1)];   // the UI's excavator combo (0 = Bagger 288)
            bool topDown = ui ? Array.IndexOf(args, "--top-down") >= 0 : Array.IndexOf(args, "--bottom-up") < 0;   // UI: bottom-to-top unless --top-down; old recorder: top-down
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true, Slices = 1, Pendel = true, SweepTotalDeg = 80, CutDepth = 6,
                HighWindow = (float)Math.Min(30, spec.MaxBench), DeepWindow = 8, BatterDeg = 38, Terraces = int.Parse(Opt("--terraces", "0"), Inv), TopDown = topDown, BothDirections = true, Spec = spec,
                PlannedBlocks = Array.IndexOf(args, "--reactive") < 0 };   // UI defaults; --reactive: the per-strip pullback instead of planned blocks
            var net = new ConveyorNetwork(); var coord = new AutoMineCoordinator();
            Console.WriteLine(coord.BuildAndStart(store, net, 3, 2, opts));
            Console.WriteLine(FormattableString.Invariant($"setup: region {km} km, spec {spec.Name}, terraces {(topDown ? "top-down" : "bottom-to-top")}, planned blocks {opts.PlannedBlocks}"));
            float frameDt = float.Parse(Opt("--frame-dt", ui ? "0.016667" : "0"), Inv), timeScale = float.Parse(Opt("--time-scale", "40"), Inv);
            float stepDt = frameDt > 0 ? frameDt * timeScale : 6f;
            int subSteps = Math.Clamp((int)MathF.Ceiling(stepDt / 6f), 1, 32);
            int perHour = (int)Math.Round(3600.0 / stepDt);
            int steps = (int)(hours * perHour);
            bool hourly = Array.IndexOf(args, "--hourly") >= 0;
            for (int i = 0; i < steps; ++i) {
                for (int s = 0; s < subSteps; ++s) coord.Step(stepDt / subSteps, frameDt / subSteps, store, net, out _);
                if ((i + 1) % (24 * perHour) == 0 || (hourly && (i + 1) % perHour == 0))   // every 24 simulated hours (or hourly)
                    Console.WriteLine(FormattableString.Invariant($"  {(i + 1) / (double)perHour:F0} h: {all.Count} cuts, refused {store.RefusedCuts}, fall-backs {store.FallbackCuts}, skipped strips {store.UnreachableStrips}, dug {store.ExcavatedM3:F0} m3, wall {sw.Elapsed.TotalSeconds:F0} s"));
            }
            var list = new StringBuilder("px,py,axis,lo,hi,rin,rout,floor,window,tanb\n");
            foreach (var r in all)
                list.Append(string.Join(",", new[] { r.Px, r.Py, r.Axis, r.Lo, r.Hi, r.RIn, r.ROut, r.FloorZ, r.Window, r.TanBatter }.Select(v => v.ToString("R", Inv)))).Append('\n');
            File.WriteAllText(Path.Combine(outDir, "cuts.csv"), list.ToString());
            Console.WriteLine($"{all.Count} cuts in {hours} h sim = {all.Count / hours:F1} cuts per simulated hour");
            Console.WriteLine(FormattableString.Invariant($"planned blocks {opts.PlannedBlocks}: excavated {store.ExcavatedM3:F0} m3, terraces skipped at plan time {coord.Excavators.Sum(e => e.UnreachableTerraces)}, bench raise steps [{string.Join(", ", coord.BenchRaiseSteps)}]"));
        } else { Console.Error.WriteLine("unknown mode " + args[0]); return 2; }
        double wall = sw.Elapsed.TotalSeconds;
        Report(all, outDir, wall);
        // the no-overhang invariant as a state check over every chunk the run built (independent of the cut-time check that refuses)
        int overhangColumns = store.ExactWorld?.WorldOverhangColumns() ?? 0;
        // the repair folds the cut-time check leaves out (it judges only the roof a cut adds): logged so these defects stay visible
        var folds = store.ExactWorld?.WorldFolds() ?? (0, 0, 0.0, 0.0);
        string foldLine = FormattableString.Invariant($"downward folds in the world: {folds.triangles} triangles in {folds.chunks} chunks, plan area {folds.totalM2:G3} m2, largest triangle {folds.maxTriangleM2:G3} m2; old fold area inside cut chunks (not judged): sum {all.Sum(r => r.OldFoldAreaM2):G3} m2, max per cut {(all.Count > 0 ? all.Max(r => r.OldFoldAreaM2) : 0):G3} m2\n");
        string tail = FormattableString.Invariant($"grid-mode removed {all.Sum(r => r.GridRemovedM3):F0} m3 (grid cuts {store.GridCuts}); refused {store.RefusedCuts}; pullback retries {store.PullbackRetries}; strips pulled back {store.PulledBackStrips}; strips skipped (ground above the reach) {store.UnreachableStrips}; overhang columns in the world {overhangColumns}\n") + foldLine;
        File.AppendAllText(Path.Combine(outDir, "summary.md"), tail);
        Console.Write(tail);
        return store.FallbackCuts != 0 ? 3 : overhangColumns != 0 ? 4 : 0;
    }

    static string Commit()
    {
        string sha = Environment.GetEnvironmentVariable("GITHUB_SHA");
        if (!string.IsNullOrEmpty(sha)) return sha;
        try {
            var p = Process.Start(new ProcessStartInfo("git", "rev-parse HEAD") { RedirectStandardOutput = true, UseShellExecute = false });
            string s = p.StandardOutput.ReadToEnd().Trim(); p.WaitForExit(); return s;
        } catch (Exception) { return "unknown"; }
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
