// Terrain cuts as a real-data class for the exact Boolean: the lignite demo's excavator cuts (ExactDigWorld, chunk solids minus the wheel's reach
// envelope) replayed on the NRW DGM1 Hambach block. The terrain is fetched at run time by the demo's own loader (DgmTileStore.DownloadHambach1mAsync,
// opengeodata.nrw.de, licence dl-de/zero-2-0, cached in the local app data; nothing is committed). The committed cut list holds cut parameters only.
//
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- replay benchmarks/TerrainDigBenchmark/cuts-hambach-6h.csv [--chunk 16] [--out dir] [--limit n]
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- record [--hours 6] [--out dir]      (auto mode, UI defaults: writes a new cut list)
//     --ui: as the demo runs Auto Mode (10 km region, frame step 1/60 s x time scale 40); --hourly: progress every simulated hour; --machines: with machine states; --trace: track full spreader bench coverage, mound height vs planned target, shifts, link-belt distance, and excavator belt-blocked share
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
        if (args.Length == 0) { Console.Error.WriteLine("usage: replay <cuts.csv> [--chunk n] [--out dir] [--limit n] [--grid] | record [--hours h] [--out dir] [--ui] [--km n] [--frame-dt s] [--time-scale x] [--hourly] [--machines] [--trace]"); return 2; }
        string Opt(string name, string def) { int i = Array.IndexOf(args, name); return i >= 0 && i + 1 < args.Length ? args[i + 1] : def; }
        string outDir = Opt("--out", "terrain-dig-out");
        ExactDigWorld.ChunkCells = int.Parse(Opt("--chunk", ExactDigWorld.ChunkCells.ToString(Inv)), Inv);
        if (ExactDigWorld.ChunkCells < 2 || ExactDigWorld.ChunkCells > 1024) { Console.Error.WriteLine("--chunk must be 2..1024"); return 2; }
        Directory.CreateDirectory(outDir);
        Console.WriteLine($"commit {Commit()}  chunk {ExactDigWorld.ChunkCells} m  cores {Environment.ProcessorCount}");
        if (!Canary()) return 1;

        // --ui: what the demo's Auto Mode does with its defaults: the 10 km region the UI loads, and the render loop's step (frame time x time scale 40,
        // sub-stepped to at most 6 s like MainWindow.Viewport_OnFrameTick)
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
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true, Slices = 1, Pendel = true, SweepTotalDeg = 80, CutDepth = 6,
                HighWindow = (float)Math.Min(30, ExcavatorSpec.Bagger288.MaxBench), DeepWindow = 8, BatterDeg = 38, Terraces = 0, BothDirections = true, Spec = ExcavatorSpec.Bagger288 };   // UI defaults
            var net = new ConveyorNetwork(); var coord = new AutoMineCoordinator();
            Console.WriteLine(coord.BuildAndStart(store, net, 3, 2, opts));
            Console.WriteLine("dump room at start (loose m3): " + string.Join(", ", coord.DumpRoomAtStartM3.Select(v => v.ToString("F0", Inv))));
            bool trace = Array.IndexOf(args, "--trace") >= 0;
            bool showMachines = Array.IndexOf(args, "--machines") >= 0 || trace;
            float frameDt = float.Parse(Opt("--frame-dt", ui ? "0.016667" : "0"), Inv), timeScale = float.Parse(Opt("--time-scale", "40"), Inv);
            float stepDt = frameDt > 0 ? frameDt * timeScale : 6f;
            int subSteps = Math.Clamp((int)MathF.Ceiling(stepDt / 6f), 1, 32);
            int perHour = (int)Math.Round(3600.0 / stepDt);
            int steps = (int)(hours * perHour);
            var spBufFullSec = new Dictionary<string, double>();
            var spMinPosLinkDist = new Dictionary<string, double>();
            var spMinTipLinkDist = new Dictionary<string, double>();
            var spMaxMoundZ = new Dictionary<string, double>();
            var spPrevPlaced = new Dictionary<string, double>();
            foreach (var sp in coord.Spreaders) {
                spBufFullSec[sp.id] = 0.0;
                spMinPosLinkDist[sp.id] = double.PositiveInfinity;
                spMinTipLinkDist[sp.id] = double.PositiveInfinity;
                spMaxMoundZ[sp.id] = double.NegativeInfinity;
                spPrevPlaced[sp.id] = 0.0;
            }
            for (int i = 0; i < steps; ++i) {
                for (int s = 0; s < subSteps; ++s) {
                    float subDt = stepDt / subSteps;
                    coord.Step(subDt, frameDt / subSteps, store, net, out _);
                    foreach (var sp in coord.Spreaders) {
                        if (!sp.agent.CanReceive) spBufFullSec[sp.id] += subDt;
                        double dPos = net.DistanceToSpreaderLinkBelt(sp.id, sp.agent.Pos);
                        double dTip = net.DistanceToSpreaderLinkBelt(sp.id, sp.agent.DischargeTip);
                        if (dPos < spMinPosLinkDist[sp.id]) spMinPosLinkDist[sp.id] = dPos;
                        if (dTip < spMinTipLinkDist[sp.id]) spMinTipLinkDist[sp.id] = dTip;
                        if (sp.agent.PlacedLooseM3 > spPrevPlaced[sp.id] + 0.5) {
                            spPrevPlaced[sp.id] = sp.agent.PlacedLooseM3;
                            var tip = sp.agent.DischargeTip;
                            double tz = store.SampleHeight(Math.Clamp(tip.X, 10.0, store.WidthMetres - 10.0), Math.Clamp(tip.Y, 10.0, store.HeightMetres - 10.0));
                            if (tz > spMaxMoundZ[sp.id]) spMaxMoundZ[sp.id] = tz;
                        }
                    }
                }
                bool hourly = Array.IndexOf(args, "--hourly") >= 0 && (i + 1) % perHour == 0;
                bool daily = (i + 1) % (24 * perHour) == 0;
                if ((hourly || (trace && daily)) && showMachines) {
                    double hr = (i + 1) / (double)perHour;
                    foreach (var sp in coord.Spreaders) {
                        double len = Math.Max(1.0, sp.dumpBench.LengthM);
                        double margin = Math.Min(20.0, len * 0.1);
                        double usable = Math.Max(1.0, len - 2.0 * margin);
                        double covPct = 100.0 * Math.Clamp((sp.agent.MaxObservedBswDistM - sp.agent.MinObservedBswDistM) / usable, 0.0, 1.0);
                        double moundZ = double.IsNegativeInfinity(spMaxMoundZ[sp.id]) ? sp.agent.BenchPlanumZ : spMaxMoundZ[sp.id];
                        Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {sp.id} {sp.agent.Mode} {sp.agent.State}: buffer {sp.agent.PendingBankM3:F0}/{sp.agent.BufferBankM3:F0} m3, bufFull {spBufFullSec[sp.id] / 3600.0:F2} h, placed {sp.agent.PlacedLooseM3:F0} m3 loose, shifts {coord.GetSpreaderShiftCount(sp.id)}, stalled {sp.agent.StalledSeconds:F0} s, planum {sp.agent.BenchPlanumZ:F1} m, z {sp.agent.Z:F1} m, mound {moundZ:F1}/{sp.agent.PlannedTargetZ:F1} m, span {sp.agent.MinObservedBswDistM:F0}..{sp.agent.MaxObservedBswDistM:F0}/{len:F0} m ({covPct:F0}%), linkDist min pos {spMinPosLinkDist[sp.id]:F1} m / tip {spMinTipLinkDist[sp.id]:F1} m"));
                    }
                    foreach (var e in coord.Excavators)
                        Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {e.Id}->{e.AssignedSpreaderId} {e.Phase}: station {e.StationIndex}/{e.Stations.Count}, stand z {e.Z:F1}, slice {e.TerraceIndex + 1}/{e.TerraceCount} floor {e.ActiveTerraceFloorZ:F1}, reach top {e.StationReachTopZ:F1}, blocked {e.BlockedSeconds / 3600.0:F2} h ({100.0 * e.BlockedSeconds / Math.Max(1.0, hr * 3600.0):F1}%), down {e.DownSeconds / 3600.0:F2} h, dug {e.ExcavatedBankM3:F0} m3"));
                }
                if (daily || hourly)   // every 24 simulated hours
                    Console.WriteLine(FormattableString.Invariant($"  {(i + 1) / (double)perHour:F0} h: {all.Count} cuts, refused {store.RefusedCuts}, fall-backs {store.FallbackCuts}, skipped strips {store.UnreachableStrips}, wall {sw.Elapsed.TotalSeconds:F0} s"));
            }
            Console.WriteLine("--- Machine summary ---");
            foreach (var sp in coord.Spreaders) {
                double len = Math.Max(1.0, sp.dumpBench.LengthM);
                double margin = Math.Min(20.0, len * 0.1);
                double usable = Math.Max(1.0, len - 2.0 * margin);
                double covPct = 100.0 * Math.Clamp((sp.agent.MaxObservedBswDistM - sp.agent.MinObservedBswDistM) / usable, 0.0, 1.0);
                double moundZ = double.IsNegativeInfinity(spMaxMoundZ[sp.id]) ? sp.agent.BenchPlanumZ : spMaxMoundZ[sp.id];
                double excessM = moundZ - sp.agent.PlannedTargetZ;
                Console.WriteLine(FormattableString.Invariant($"  Spreader {sp.id} ({sp.agent.Mode}): planum {sp.agent.BenchPlanumZ:F1} m, z {sp.agent.Z:F1} m, plannedTargetZ {sp.agent.PlannedTargetZ:F1} m, maxMoundZ {moundZ:F1} m (excess {excessM:+0.00;-0.00;0.00} m), placed {sp.agent.PlacedLooseM3:F0} m3 loose, shifts {coord.GetSpreaderShiftCount(sp.id)}, span {sp.agent.MinObservedBswDistM:F0}..{sp.agent.MaxObservedBswDistM:F0}/{len:F0} m ({covPct:F1}%), buffer-full {spBufFullSec[sp.id] / 3600.0:F2} h, linkDist min pos {spMinPosLinkDist[sp.id]:F1} m / tip {spMinTipLinkDist[sp.id]:F1} m"));
            }
            foreach (var e in coord.Excavators)
                Console.WriteLine(FormattableString.Invariant($"  Excavator {e.Id} (assigned {e.AssignedSpreaderId}; clay->Absetzer_1, topsoil->Absetzer_2, sand/gravel shared): dug {e.ExcavatedBankM3:F0} m3, belt-blocked {e.BlockedSeconds / 3600.0:F2} h ({100.0 * e.BlockedSeconds / Math.Max(1.0, hours * 3600.0):F1}%), down {e.DownSeconds / 3600.0:F2} h"));
            var list = new StringBuilder("px,py,axis,lo,hi,rin,rout,floor,window,tanb\n");
            foreach (var r in all)
                list.Append(string.Join(",", new[] { r.Px, r.Py, r.Axis, r.Lo, r.Hi, r.RIn, r.ROut, r.FloorZ, r.Window, r.TanBatter }.Select(v => v.ToString("R", Inv)))).Append('\n');
            File.WriteAllText(Path.Combine(outDir, "cuts.csv"), list.ToString());
            Console.WriteLine($"{all.Count} cuts in {hours} h sim = {all.Count / hours:F1} cuts per simulated hour");
        } else { Console.Error.WriteLine("unknown mode " + args[0]); return 2; }
        double wall = sw.Elapsed.TotalSeconds;
        Report(all, outDir, wall);
        // the no-overhang invariant as a state check over every chunk the run built (independent of the cut-time check that refuses)
        int overhangColumns = store.ExactWorld?.WorldOverhangColumns() ?? 0;
        string tail = FormattableString.Invariant($"grid-mode removed {all.Sum(r => r.GridRemovedM3):F0} m3 (grid cuts {store.GridCuts}); refused {store.RefusedCuts}; strips skipped (ground above the reach) {store.UnreachableStrips}; overhang columns in the world {overhangColumns}\n");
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
        var csv = new StringBuilder("seq,used,fellback,refused,overhang_m2,repair_fold_m2,reason,chunks,changed,ms,tris_before,tris_after,cutter_tris,footprint,candidate_pairs,intersecting_pairs,exact_m3,booked_m3,analytic_m3,grid_m3,overhang_cells,seam_mismatches,tiny_chunks,resynced,repair_edits,rounding_crossings," + string.Join(",", keys) + "\n");
        foreach (var r in log)
            csv.Append(FormattableString.Invariant($"{r.Seq},{r.UsedMode},{r.FellBack},{r.Refused},{r.OverhangAreaM2:F4},{r.RepairFoldAreaM2:G3},\"{r.Reason.Replace('"', '\'')}\",{r.ChunksCut},{r.ChunksChanged},{r.Ms:F2},{r.TrisBefore},{r.TrisAfter},{r.CutterTriangles},{r.FootprintColumns},{r.CandidatePairs},{r.IntersectingPairs},{r.ExactRemovedM3:F3},{r.BookedM3:F3},{r.AnalyticSweepM3:F3},{r.GridRemovedM3:F3},{r.OverhangCells},{r.SeamMismatches},{r.ChunksWithTinyTriangles},{r.ChunksResynced},{r.RepairEdits},{r.RoundingCrossings},"))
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
