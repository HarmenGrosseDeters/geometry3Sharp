// Terrain cuts as a real-data class for the exact Boolean: the lignite demo's excavator cuts (ExactDigWorld, chunk solids minus the wheel's reach
// envelope) replayed on the NRW DGM1 Hambach block. The terrain is fetched at run time by the demo's own loader (DgmTileStore.DownloadHambach1mAsync,
// opengeodata.nrw.de, licence dl-de/zero-2-0, cached in the local app data; nothing is committed). The committed cut list holds cut parameters only.
//
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- slab [--n 70 --reps 12]      (known-gain case of the self-join skip: a 20k-triangle slab minus a 12-triangle cutter)
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- ego [--frames 800] [--max-ms 5.0]  (EgoKinematicsEngine step-time guard on an immutable snapshot)
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- replay benchmarks/TerrainDigBenchmark/cuts-hambach-6h.csv [--chunk 16] [--out dir] [--limit n] [--certify-chunks]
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
        if (args.Length == 0) { Console.Error.WriteLine("usage: selftest | ego [--frames n] [--max-ms x] | slab [--n n --reps r] | replay <cuts.csv> [--chunk n] [--out dir] [--limit n] [--grid] | record [--hours h] [--out dir] [--ui] [--km n] [--frame-dt s] [--time-scale x] [--hourly] [--machines] [--trace [--trace-min m]] [--reactive] [--bottom-up] [--serial|--parallel]"); return 2; }
        if (args[0] == "selftest") return SelfTest.Run();
        if (args[0] == "slab") return SlabKnownGain.Run(args.Length > 2 && args[1] == "--n" ? int.Parse(args[2], Inv) : 70, args.Length > 4 && args[3] == "--reps" ? int.Parse(args[4], Inv) : 12);   // known-gain case of the self-join skip (issue 2751, 1a)
        string Opt(string name, string def) { int i = Array.IndexOf(args, name); return i >= 0 && i + 1 < args.Length ? args[i + 1] : def; }
        if (args[0] == "ego") {
            if (!int.TryParse(Opt("--frames", "800"), NumberStyles.Integer, Inv, out int frames)
                || !double.TryParse(Opt("--max-ms", "5.0"), NumberStyles.Float, Inv, out double maxMs)) {
                Console.Error.WriteLine("ego: invalid --frames or --max-ms value.");
                return 2;
            }
            return EgoBench.Run(frames, maxMs);
        }
        string outDir = Opt("--out", "terrain-dig-out");
        ExactDigWorld.ChunkCells = int.Parse(Opt("--chunk", ExactDigWorld.ChunkCells.ToString(Inv)), Inv);
        if (ExactDigWorld.ChunkCells < 2 || ExactDigWorld.ChunkCells > 1024) { Console.Error.WriteLine("--chunk must be 2..1024"); return 2; }
        Directory.CreateDirectory(outDir);
        ExactDigWorld.MeasureCertifiedChunks = Array.IndexOf(args, "--certify-chunks") >= 0;   // measurement of the self-join skip (issue 2751, 1a); off by default
        Console.WriteLine($"commit {Commit()}  chunk {ExactDigWorld.ChunkCells} m  cores {Environment.ProcessorCount}  certify_chunks={ExactDigWorld.MeasureCertifiedChunks}");
        if (!Canary()) return 1;

        // --ui: as the demo's Auto Mode runs with its defaults (same flags as PR 2901): the 10 km region the UI loads and the render loop's step (frame time
        // 1/60 s x time scale 40, cut into sub-steps of at most 6 s), terraces bottom-to-top unless --top-down
        bool ui = Array.IndexOf(args, "--ui") >= 0;
        bool hourly = Array.IndexOf(args, "--hourly") >= 0;
        bool parallelCuts = Array.IndexOf(args, "--serial") < 0;
        int km = int.Parse(Opt("--km", ui ? "10" : "6"), Inv);
        var store = DgmTileStore.DownloadHambach1mAsync(km, s => Console.Error.WriteLine(s)).GetAwaiter().GetResult();
        store.DigMode = Array.IndexOf(args, "--grid") >= 0 ? DigMode.HeightGrid : DigMode.ExactBoolean;
        // printed heights are relative to the ground in the middle of the block before the run: the log of a run on real terrain holds no absolute heights
        double zMiddle = store.SampleHeight(store.WidthMetres / 2, store.HeightMetres / 2);
        double Rel(double z) => z - zMiddle;
        var all = new List<DigCutRecord>();   // every cut (the store's own log keeps the last DigLogLimit)
        store.DigLogged += all.Add;
        // --survey [n]: survey reconciliation (issue 2958) of the as-mined ground against the planned strips (nominal floors of every cut), cumulative, after the
        // run and (record) every n simulated hours; the plan is the cut list itself, the survey the exact chunk solids
        bool survey = Array.IndexOf(args, "--survey") >= 0;
        int surveyEveryH = int.Parse(Opt("--survey-hours", "0"), Inv);
        SurveyPlan surveyPlan = null;
        if (survey) { store.CaptureOriginal(); surveyPlan = new SurveyPlan(store.Original); store.DigLogged += surveyPlan.AddCut; }
        void RunSurvey(string label)
        {
            if (surveyPlan == null || surveyPlan.Cuts == 0) return;
            var bands = new List<(string, double, double)>();
            double zLo = double.MaxValue, zHi = double.MinValue;
            foreach (var c in all) if (!c.Refused) { zLo = Math.Min(zLo, c.FloorZ); zHi = Math.Max(zHi, c.FloorZ); }
            double zLowest = Math.Floor(zLo / 6.0) * 6.0;   // the bands are printed relative to the lowest one: their edges are multiples of 6 m, which relative to zMiddle would give its height modulo 6 m
            for (double z = zLowest; z <= zHi + 1e-9; z += 6.0) bands.Add((FormattableString.Invariant($"band +{z - zLowest:F0} m"), z - 3.0, z + 3.0));
            if (bands.Count > 0) { bands[0] = (bands[0].Item1, double.NegativeInfinity, bands[0].Item3); bands[^1] = (bands[^1].Item1, bands[^1].Item2, double.PositiveInfinity); }
            var rep = SurveyReconciliation.Reconcile(store, surveyPlan.Height, bands, chunkRange: surveyPlan.ChunkRange(ExactDigWorld.ChunkCells));
            Console.WriteLine($"SURVEY {label}: {surveyPlan.Cuts} planned strips; " + rep.Summary(zLowest));
            Console.WriteLine(FormattableString.Invariant($"SURVEY {label}: prism reference over {rep.RefOverM3:F1} under {rep.RefUnderM3:F1} m3; ratio over {rep.OverM3 / Math.Max(1e-9, rep.RefOverM3):F4} under {rep.UnderM3 / Math.Max(1e-9, rep.RefUnderM3):F4}"));
            foreach (var c in rep.Chunks.Where(c => c.Failure.Length > 0)) Console.WriteLine("SURVEY FAILURE " + c);
            double maxDiff = rep.Chunks.Where(c => !c.Skipped && c.Failure.Length == 0).Select(c => Math.Max(Math.Abs(c.OverM3 - c.RefOverM3), Math.Abs(c.UnderM3 - c.RefUnderM3))).DefaultIfEmpty(0).Max();
            Console.WriteLine(FormattableString.Invariant($"SURVEY {label}: largest |exact - prism reference| over the clean chunks {maxDiff:G3} m3"));
            var slow = rep.Chunks.OrderByDescending(c => c.Ms).Take(3).Select(c => $"({c.Cx},{c.Cy}) {c.Ms:F0} ms");
            Console.WriteLine("SURVEY slowest chunks: " + string.Join(", ", slow));
        }
        var proc = Process.GetCurrentProcess();
        TimeSpan cpuBefore = proc.TotalProcessorTime;
        // --trace: per-machine time series every --trace-min simulated minutes (default 10), cut events, and the anomaly report (LigniteTrace.cs, AnomalyDetectors.cs)
        bool traceOn = Array.IndexOf(args, "--trace") >= 0;
        var trace = new Trace { IntervalS = double.Parse(Opt("--trace-min", "10"), Inv) * 60 };
        var stalls = new StallTracker();   // --trace: belt-full stall events and travel per machine (StallLog.cs)
        double simT = 0;
        if (traceOn) store.DigLogged += r => {
            var (fc, fs) = LigniteTrace.Fins(store, r.Px, r.Py, r.ROut + 10);
            trace.Cuts.Add(new CutEvent { T = simT, Seq = r.Seq, Px = r.Px, Py = r.Py, Refused = r.Refused, FellBack = r.FellBack, Reason = r.Reason, FinCells = fc, FinSamples = fs, ExactM3 = r.ExactRemovedM3 });
        };
        bool perfCensusOn = Array.IndexOf(args, "--perf-census") >= 0;
        var perfCensus = perfCensusOn ? new SimPerfCensus() : null;
        SimPerfCensus.Active = perfCensus;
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
            RunSurvey("after replay");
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
            int nExc = int.Parse(Opt("--excavators", AutoMineCoordinator.DefaultExcavators.ToString(Inv)), Inv);
            int nSp = int.Parse(Opt("--spreaders", "3"), Inv);   // fleet B+C default (concept doc 9.12)
            var net = new ConveyorNetwork { TakeoverWhenFull = Array.IndexOf(args, "--no-takeover") < 0 }; var coord = new AutoMineCoordinator { ParallelExcavatorCuts = parallelCuts, ThrottleExcavatorsToBelt = Array.IndexOf(args, "--no-throttle") < 0, ExcavatorWheelFeed = Array.IndexOf(args, "--no-wheel-feed") < 0, CitedSpreaderClass = Array.IndexOf(args, "--legacy-capacity") < 0, SpreaderSlewingBlocks = Array.IndexOf(args, "--old-advance") < 0, DeepCutFromFlatTop = Array.IndexOf(args, "--no-deep-top") < 0, MeasuredStripCapacity = Array.IndexOf(args, "--old-strip-capacity") < 0, LevelSpreaderTrack = Array.IndexOf(args, "--old-dump-layout") < 0, BoundShiftEarthwork = Array.IndexOf(args, "--no-shift-bound") < 0, ShiftGradeToChord = Array.IndexOf(args, "--old-shift-grading") < 0, ForceShiftEveryHours = double.Parse(Opt("--force-shift-h", "NaN"), Inv) };   // --no-shift-bound: dump bench moves up to 400,000 m3 of dozer work (before doc 9.14)   // --force-shift-h H: canary, every spreader tries a bench move H hours after its last one   // --old-dump-layout: the layout before the dump plan's level-track rule (concept doc 9.2)   // --old-strip-capacity: planned dump-bench move at 0.9 x the 25 m x 60 m model strip (before doc 9.13i)   // --no-deep-top: a raised flat-top stand cuts high only (before doc 9.13h)   // --old-advance: spreaders advance after every half slew (before R4)   // --legacy-capacity: spreaders and their belts at the excavator's 10,000 loose m3/h (before B+C)
            coord.Flow.Seed = ulong.Parse(Opt("--seed", "1"), Inv);   // breakdown draws   // --no-wheel-feed: a cut goes onto the face belt as one packet (before R2b)   // --no-throttle: excavators dig at full rate until the interlock stops them   // --no-takeover: the distributor holds a packet whose class spreader is full
            TerrainPlanner.StraightLineFirst = Array.IndexOf(args, "--old-route-search") < 0;   // --old-route-search: crawler routes from the grid search only (before doc 9.13c)
            Console.WriteLine(coord.BuildAndStart(store, net, nExc, nSp, opts));
            if (Array.IndexOf(args, "--face-census") >= 0) {
                // face census: mean ground height above the stand level along each station's swing axis, 10..120 m into the face, and the bank
                // volume in front of the stations per metre of bench (strip 0..100 m deep): how much one stand can win
                foreach (var e in coord.Excavators) {
                    double zs = e.Z; var sb = new StringBuilder(FormattableString.Invariant($"face census {e.Id} (stand {Rel(zs):+0.0;-0.0} m from the ground in the middle of the block, {e.Stations.Count} stations):"));
                    double vol = 0.0;
                    for (int k = 10; k <= 120; k += 10) {
                        double sum = 0.0; int n = 0;
                        foreach (var st in e.Stations) {
                            var q = st.Pivot + k * new System.Numerics.Vector2(MathF.Cos(st.Axis), MathF.Sin(st.Axis));
                            if (q.X < 10 || q.Y < 10 || q.X > store.WidthMetres - 10 || q.Y > store.HeightMetres - 10) continue;
                            sum += Math.Max(0.0, store.SampleHeight(q.X, q.Y) - zs); ++n;
                        }
                        double mh = n > 0 ? sum / n : 0.0;
                        if (k <= 100) vol += mh * 10.0;
                        sb.Append(FormattableString.Invariant($" {k} m {mh:F1}"));
                    }
                    double spacing = e.Stations.Count > 1 ? System.Numerics.Vector2.Distance(e.Stations[0].Pivot, e.Stations[e.Stations.Count - 1].Pivot) / (e.Stations.Count - 1) : 0.0;
                    Console.WriteLine(sb.Append(FormattableString.Invariant($"; bank m3 per m of bench (0-100 m) {vol:F0}, station spacing {spacing:F1} m")).ToString());
                }
            }
            Console.WriteLine("deep cut from a flat top: " + (coord.DeepTopStands.Count == 0 ? "none" : string.Join(", ", coord.DeepTopStands)) + "; mean face height in front of the stations: " + string.Join(", ", coord.Excavators.Select(e => FormattableString.Invariant($"{e.Id} {AutoMineCoordinator.MeanFaceHeightM(store, e.Stations, e.Z):F1} m"))));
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
                stalls.SampleSpreaders(0, coord, store, true);
            }
            for (int i = 0; i < steps; ++i) {
                simT = (i + 1) * (double)stepDt;
                for (int s = 0; s < subSteps; ++s)
                    coord.Step(stepDt / subSteps, 0f, store, net, out _);
                if (traceOn) stalls.Step(simT, stepDt, coord, store, net);
                if (traceOn && (i + 1) % traceEvery == 0) {
                    LigniteTrace.Snapshot(trace, simT, coord, store, net, ((i + 1) / traceEvery) % 3 == 0);
                    stalls.SampleSpreaders(simT, coord, store, ((i + 1) / traceEvery) % 3 == 0);
                }
                if (hourly && Array.IndexOf(args, "--machines") >= 0 && (i + 1) % perHour == 0) {   // spreaders and excavators, once per simulated hour
                    double hr = (i + 1) / (double)perHour;
                    foreach (var sp in coord.Spreaders)
                        Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {sp.id} {sp.agent.Mode} {sp.agent.State}: buffer {sp.agent.PendingBankM3:F0}/{sp.agent.BufferBankM3:F0} m3, placed {sp.agent.PlacedLooseM3:F0} m3 loose, stalled {sp.agent.StalledSeconds:F0} s, planum {Rel(sp.agent.BenchPlanumZ):+0.0;-0.0} m, at {sp.agent.BswDistanceM:F0}/{sp.dumpBench.LengthM:F0} m of its bench"));
                    foreach (var e in coord.Excavators)
                        foreach (var w in e.EarthworkWaitLog.Where(w => w.StartH > hr - 1.0 - 1e-9 && w.StartH <= hr + 1e-9))
                            Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {e.Id} earthwork wait from {w.StartH:F2} h to station {w.Station}: {w.Kind} {w.EarthM3:F0} m3 cut+fill, {w.Hours:F2} h, distance {w.DistM:F0} m"));
                    foreach (var e in coord.Excavators)
                        Console.WriteLine(FormattableString.Invariant($"   {hr:F0} h {e.Id} {e.Phase}: station {e.StationIndex}/{e.Stations.Count}, stand {Rel(e.Z):+0.0;-0.0} m, slice {e.TerraceIndex + 1}/{e.TerraceCount} floor {Rel(e.ActiveTerraceFloorZ):+0.0;-0.0} m, reach top {Rel(e.StationReachTopZ):+0.0;-0.0} m, blocked by the belt {e.IsBlockedDownstream}, dug {e.ExcavatedBankM3:F0} m3"));
                }
                if (surveyEveryH > 0 && (i + 1) % (surveyEveryH * perHour) == 0) RunSurvey($"{(i + 1) / (double)perHour:F0} h");
                if ((i + 1) % (12 * perHour) == 0) {   // invariants (I1-I10) as a state check, twice a day
                    var viol = MineInvariants.Check(coord, store, net, (i + 1) / (double)perHour);
                    Console.WriteLine(viol.Count == 0 ? "  INVARIANTS: all hold" : "  INVARIANTS VIOLATED: " + string.Join("; ", viol));
                    Console.WriteLine("  stand ranges / shortfalls / refused steps: " + string.Join(" | ", coord.Excavators.Select(u => $"{u.Id} {u.MaxStandRangeM:F2} m / {u.FaceAdvanceShortfalls} / {u.RefusedTravelSteps}")));
                }
                if ((i + 1) % printEvery == 0 || i == steps - 1) {
                    double simH = (i + 1) * stepDt / 3600.0;
                    if (traceOn) {
                        foreach (var (sid, _, sp, _) in coord.Spreaders) {
                            Console.WriteLine(FormattableString.Invariant($"  {simH,5:F0} h {sid} {sp.Mode}: buffer {sp.PendingBankM3:F0}/{sp.BufferBankM3:F0} m3, placed {sp.PlacedLooseM3:F0} m3 loose, shifts {coord.GetSpreaderShiftCount(sid)}, stand {Rel(sp.Z):+0.0;-0.0} m"));
                            Console.WriteLine(FormattableString.Invariant($"  {simH,5:F0} h {sid} diag: kept {sp.DiagKept}, advances {sp.DiagAdvances}, advance blocked {sp.DiagAdvanceBlocked}, dumps {sp.DiagDumps}, refused {sp.DiagRefused} (tip low {sp.DiagRefusedTipLow}), at {sp.BswDistanceM:F1} m, state {sp.State}")); }
                        foreach (var ex in coord.Excavators)
                            Console.WriteLine(FormattableString.Invariant($"  {simH,5:F0} h {ex.Id}->{ex.AssignedSpreaderId} {ex.Phase}: station {ex.StationIndex + 1}/{ex.Stations.Count}, stand {Rel(ex.Z):+0.0;-0.0} m, slice {ex.TerraceIndex + 1}/{ex.TerraceCount} floor {Rel(ex.ActiveTerraceFloorZ):+0.0;-0.0} m, blocked {ex.BlockedSeconds / 3600:F2} h, dug {ex.ExcavatedBankM3:F0} m3"));
                    }
                    Console.WriteLine(FormattableString.Invariant($"  {simH:F0} h: {all.Count} cuts, refused {store.RefusedCuts}, pulled back {store.PulledBackStrips}, fall-backs {store.FallbackCuts}, skipped strips {store.UnreachableStrips}, wall {sw.Elapsed.TotalSeconds:F0} s"));
                }
            }
            if (surveyEveryH == 0) RunSurvey("end of run");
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
                stalls.Write(outDir);
                File.AppendAllText(Path.Combine(outDir, "anomaly-report.md"), "\n" + stalls.Census());
                Console.WriteLine(stalls.Census());
                string thr = FormattableString.Invariant($"throttle {(coord.ThrottleExcavatorsToBelt ? "on" : "off")}: ") + string.Join(", ", coord.Excavators.Select(e => FormattableString.Invariant($"{e.Id} throttled {e.ThrottledSeconds / 3600:F2} h, blocked {e.BlockedSeconds / 3600:F2} h")));
                Console.WriteLine(thr);
                foreach (var e in coord.Excavators) {
                    Console.WriteLine(FormattableString.Invariant($"earthwork waits {e.Id}: {e.EarthworkWaitHours:F2} h in {e.EarthworkWaitLog.Count} moves"));
                    foreach (var w in e.EarthworkWaitLog.Where(w => w.Hours >= 1.0))
                        Console.WriteLine(FormattableString.Invariant($"  at {w.StartH:F1} h to station {w.Station}: {w.Kind} {w.EarthM3:F0} m3 cut+fill, wait {w.Hours:F1} h, distance {w.DistM:F0} m"));
                }
                Console.WriteLine(FormattableString.Invariant($"slewing blocks {(coord.SpreaderSlewingBlocks ? "on" : "off")}: stands kept ") + string.Join(", ", coord.Spreaders.Select(x => FormattableString.Invariant($"{x.id} {x.agent.StandsKept}"))));
                string feed = FormattableString.Invariant($"wheel feed {(coord.ExcavatorWheelFeed ? "on" : "off")}: still on the wheels {net.WheelFeedBankM3():F0} bank m3; peak face queue ") + string.Join(", ", coord.Excavators.Select(e => { var f = net.ResolveFaceSegment(e.Id); return FormattableString.Invariant($"{e.Id} {f?.PeakQueueBankM3 ?? 0:F0}/{f?.BufferBankM3 ?? 0:F0}"); }));
                Console.WriteLine(feed);
                File.AppendAllText(Path.Combine(outDir, "anomaly-report.md"), feed + "\n");
                File.AppendAllText(Path.Combine(outDir, "anomaly-report.md"), "\n" + thr + "\n");
                Console.WriteLine(FormattableString.Invariant($"dump bench moves (bound {(coord.BoundShiftEarthwork ? SpreaderAgent.ShiftEarthworkBoundM3 : 400_000.0):F0} m3): ") + string.Join(", ", coord.Spreaders.Select(x => FormattableString.Invariant($"{x.id} moves {coord.GetSpreaderShiftCount(x.id)}, dozer hold {x.agent.TotalDozerHoldHours:F1} h, refused by bound {x.agent.ShiftsRefusedByBound} (last {x.agent.LastRefusedShiftEarthworkM3:F0} m3), unusable after grading {x.agent.ShiftsUnusableAfterGrading}"))));
                Console.WriteLine(FormattableString.Invariant($"takeover routing {(net.TakeoverWhenFull ? "on" : "off")}: {net.TakeoverBankM3:F0} bank m3 sent to another spreader than its class's"));
                var an = AnomalyDetectors.Run(trace);
                Console.WriteLine($"trace: {an.Count} anomalies ({an.Count(a => a.Severity == "critical")} critical): " + string.Join(", ", an.GroupBy(a => a.Detector).Select(g => $"{g.Key} {g.Count()}")));
            }
            Console.WriteLine($"{all.Count} cuts in {hours} h sim = {all.Count / hours:F1} cuts per simulated hour");
            Console.WriteLine(FormattableString.Invariant($"planned blocks {opts.PlannedBlocks}: excavated {store.ExcavatedM3:F0} m3, coal delivered {net.CoalDeliveredBankM3:F0} m3 bank (+ {net.CoalInTransitBankM3:F0} on the belts), terraces skipped at plan time {coord.Excavators.Sum(e => e.UnreachableTerraces)}, bench raise steps [{string.Join(", ", coord.BenchRaiseSteps)}]"));
        } else { Console.Error.WriteLine("unknown mode " + args[0]); return 2; }
        double wall = sw.Elapsed.TotalSeconds;
        double cpuSec = (proc.TotalProcessorTime - cpuBefore).TotalSeconds;
        double avgCores = wall > 1e-6 ? cpuSec / wall : 0.0;
        double cpuPct = 100.0 * avgCores / Math.Max(1, Environment.ProcessorCount);
        Report(all, outDir, wall);
        if (perfCensus != null) {
            SimPerfCensus.Active = null;
            double censusH = args[0] == "record" ? double.Parse(Opt("--hours", "6"), Inv) : 0.0;
            string md = perfCensus.FormatMarkdown(censusH, wall);
            Console.WriteLine();
            Console.WriteLine(md);
            File.WriteAllText(Path.Combine(outDir, "perf-census.md"), md);
        }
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
            $"certify_chunks={ExactDigWorld.MeasureCertifiedChunks}  self_joins_skipped={ExactDigWorld.SelfJoinsSkipped}\n",
            $"cutscsv_sha256={cutsCsvHash}\n",
            FormattableString.Invariant($"grid-mode removed {all.Sum(r => r.GridRemovedM3):F0} m3 (grid cuts {store.GridCuts}); refused {store.RefusedCuts}; pullback retries {store.PullbackRetries}; strips pulled back {store.PulledBackStrips}; strips skipped (ground above the reach) {store.UnreachableStrips}; overhang columns in the world {overhangColumns}\n"),
            foldLine);
        File.AppendAllText(Path.Combine(outDir, "summary.md"), tail);
        Console.Write(tail);
        return store.FallbackCuts != 0 ? 3 : overhangColumns != 0 ? 4 : 0;
    }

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
