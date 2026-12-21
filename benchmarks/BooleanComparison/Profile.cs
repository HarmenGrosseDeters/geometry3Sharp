// Profile of ExactMeshBoolean: phase times, allocations, GC, counts, filter failures of the predicates and a hash of
// the result, per case and operation (one JSON line each). For before/after comparisons of optimizations: the
// hashes must stay the same (bit-identical results).
//   profile [options] <case>...
//     <case>: a directory with A.off and B.off (export / pair), a text file listing such directories (one per
//             line), grid:<n> / spheres:<k> (the one-pass n-ary boolean of `nary`), or a directory with N000.off,
//             N001.off, ... (components / array: the one-pass union of all of them)
//     --ops union,intersection,difference   operations of the pair cases (default all three)
//     --repeat <r>                           timed runs per case and operation (default 3); reports all times,
//                                            the phases of the fastest run
//     --median                               report the phases, counts and GC of the median run (by time) instead
//                                            of the fastest
//     --exact                                also hash the exact result vertices (ComputeExactVertices; slower)
//     --safe-rounding                        SafeRounding = true (reports rounding_clean and rounding_limit, ie
//                                            Rounding.EvaluationLimitReached)
//     --rounding-max-pair-tests <n>          RoundingMaxPairTests (the rounding's pair-test budget; default 5M)
//     --tree-parallel-from <n>               TriangleBoxTree.ParallelBuildFrom = n (default 8192: trees of fewer boxes are built
//                                            serially; the tree, and so every result, is the same, see docs/perf/BOOLEAN_THREAD_SCALING.md)
//     --footprint-counts                     count the candidates the footprint dropped and passed (a shared counter on each step, so
//                                            timings with it are not those of the default)
//     --antipodal-unlimited                  AntipodalMaxBoundarySegments and AntipodalMaxTriangles unlimited (the
//                                            open-operand classification on the Antipodal path everywhere; T5 option A)
//     --ab <switch>                          in-process A/B of one switch: every repeat runs the case twice, side A (switch off) and side B
//                                            (switch on), in alternating order (AB, BA, ...), in this one process after one warm-up; one
//                                            row per side with "side":"A"|"B" and its own times and hash (workflow benchmark-ab.yml).
//                                            Switches: see AbSwitches (a new lever adds one entry there).
//   env BOOLCMP_REPAIR_DIAG=1|2              the rounding's diagnostics (#1047): a `diag ...` line per case, op and side after its first run
//                                            (2: also a `diag_defect ...` line per defect left); results and hashes are unchanged; on
//                                            for that run only (the later timed runs are without it)
// Filter failures are counted only by a library built with -p:G3PredicateStats=true (PredicateStats); in a normal
// build they are absent. The process uses all cores; run it under `taskset -c 0` (and DOTNET_PROCESSOR_COUNT=1)
// for one core.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using g3;
using gs;

static class Profile
{
    // the switches that --ab can flip: name -> how to set it on an instance (true = side B). A lever that wants an A/B adds a line.
    static readonly Dictionary<string, Action<ExactMeshBoolean, bool>> AbSwitches = new Dictionary<string, Action<ExactMeshBoolean, bool>> {
        ["safe-rounding"] = (b, on) => { if (b != null) b.SafeRounding = on; },
        ["keep-local-after-grow"] = (_, on) => WindingContouring.DefaultKeepLocalAfterGrow = on,
        ["footprint"] = (b, on) => { if (b != null) b.CrossingFootprint = on; },
        ["local-first-search"] = (_, on) => MeshRoundingRepair.NoLocalFirstSearchOnThisThread = on == false,
    };

    public static int Run(string[] args)
    {
        var ops = new List<string> { "union", "intersection", "difference" };
        int repeat = 3;
        bool exact = false, safe = false, antipodalUnlimited = false, median = false;
        long maxPairTests = -1;
        bool footprintCounts = false;
        string ab = null;
        int treeParallelFrom = -1;
        int repairDiag = 0;
        int.TryParse(Environment.GetEnvironmentVariable("BOOLCMP_REPAIR_DIAG") ?? "0", out repairDiag);
        var cases = new List<string>();
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--ops") ops = args[++i].Split(',').ToList();
            else if (args[i] == "--repeat") repeat = int.Parse(args[++i]);
            else if (args[i] == "--exact") exact = true;
            else if (args[i] == "--safe-rounding") safe = true;
            else if (args[i] == "--antipodal-unlimited") antipodalUnlimited = true;
            else if (args[i] == "--median") median = true;
            else if (args[i] == "--footprint-counts") footprintCounts = true;
            else if (args[i] == "--ab") { ab = args[++i]; if (AbSwitches.ContainsKey(ab) == false) throw new ArgumentException("--ab " + string.Join("|", AbSwitches.Keys)); }
            else if (args[i] == "--rounding-max-pair-tests") maxPairTests = long.Parse(args[++i]);
            else if (args[i] == "--tree-parallel-from") treeParallelFrom = int.Parse(args[++i]);
            else if (File.Exists(args[i]) && Directory.Exists(args[i]) == false)
                cases.AddRange(File.ReadAllLines(args[i]).Select(l => l.Trim()).Where(l => l.Length > 0 && l.StartsWith("#") == false));
            else cases.Add(args[i]);
        }
        var opOf = new Dictionary<string, ExactMeshBoolean.Operations> {
            ["union"] = ExactMeshBoolean.Operations.Union, ["intersection"] = ExactMeshBoolean.Operations.Intersection,
            ["difference"] = ExactMeshBoolean.Operations.Difference };

        if (treeParallelFrom >= 0)
            TriangleBoxTree.ParallelBuildFrom = treeParallelFrom;
        bool prevKeepLocalAfterGrow = WindingContouring.DefaultKeepLocalAfterGrow;
        try {
        bool warmedBoolean = false, warmedRepair = false;
        foreach (string c in cases) {
            if (c.StartsWith("repair:")) {
                RunRepairCase(c, safe, ab, repeat, median, ref warmedRepair);
                continue;
            }
            if (!warmedBoolean) {
                warm_boolean(opOf.Values, ab, exact, safe);
                warmedBoolean = true;
            }
            List<KeyValuePair<string, Func<ExactMeshBoolean>>> runs = new List<KeyValuePair<string, Func<ExactMeshBoolean>>>();
            DMesh3 floorA = null, floorB = null;   // floor probe (#2751): the two inputs of a pair case
            if (c.StartsWith("grid:") || c.StartsWith("spheres:")) {
                string kind = c.Substring(0, c.IndexOf(':'));
                int n = int.Parse(c.Substring(c.IndexOf(':') + 1));
                List<DMesh3> cubes, voids; Func<int[], bool> predicate; double expected;
                Nary.Inputs(kind, n, out cubes, out voids, out predicate, out expected);
                var all = cubes.Concat(voids).ToList();
                runs.Add(new KeyValuePair<string, Func<ExactMeshBoolean>>("onepass", () => new ExactMeshBoolean(all, predicate) { AllowOpenMeshes = true }));
            } else if (File.Exists(Path.Combine(c, "N000.off"))) {
                var inputs = Directory.GetFiles(c, "N*.off").OrderBy(f => f, StringComparer.Ordinal).Select(f => StandardMeshReader.ReadMesh(f)).ToList();
                if (inputs.Any(m => m == null)) {
                    Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["case"] = c, ["error"] = "load failed" }));
                    continue;
                }
                Func<int[], bool> union = (w) => {
                    for (int m = 0; m < w.Length; ++m)
                        if (w[m] > 0)
                            return true;
                    return false;
                };
                runs.Add(new KeyValuePair<string, Func<ExactMeshBoolean>>("onepass", () => new ExactMeshBoolean(inputs, union) { AllowOpenMeshes = true }));
            } else {
                DMesh3 a = StandardMeshReader.ReadMesh(Path.Combine(c, "A.off")), b = StandardMeshReader.ReadMesh(Path.Combine(c, "B.off"));
                if (a == null || b == null) {
                    Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["case"] = c, ["error"] = "load failed" }));
                    continue;
                }
                floorA = a; floorB = b;
                foreach (string op in ops) {
                    var o = opOf[op];
                    runs.Add(new KeyValuePair<string, Func<ExactMeshBoolean>>(op, () => new ExactMeshBoolean(a, b, o) { AllowOpenMeshes = true }));
                }
            }
            foreach (var run in runs) {
                int sides = ab == null ? 1 : 2;
                var timesS = new List<long>[sides];
                var bestS = new Dictionary<string, object>[sides];
                var bestMsS = new long[sides];
                var hashesS = new HashSet<string>[sides];
                var everyRunS = new List<KeyValuePair<long, Dictionary<string, object>>>[sides];
                for (int sd = 0; sd < sides; ++sd) {
                    timesS[sd] = new List<long>(); bestMsS[sd] = long.MaxValue; hashesS[sd] = new HashSet<string>();
                    everyRunS[sd] = new List<KeyValuePair<long, Dictionary<string, object>>>();
                }
                ExactMeshBoolean floorRun = null;
                for (int r = 0; r < repeat; ++r)
                for (int sk = 0; sk < sides; ++sk) {
                    int sd = (r % 2 == 0) ? sk : sides - 1 - sk;   // alternating order: AB, BA, AB, ...
                    var times = timesS[sd]; var hashes = hashesS[sd]; var everyRun = everyRunS[sd];
                    long bestMs = bestMsS[sd];
                    GC.Collect();
                    GC.WaitForPendingFinalizers();
                    GC.Collect();
                    PredicateStats.Reset();
                    int gc0 = GC.CollectionCount(0), gc1 = GC.CollectionCount(1), gc2 = GC.CollectionCount(2);
                    TimeSpan pause0 = NetCompat.GcPause();
                    long alloc0 = NetCompat.AllocatedBytes();
                    var boolean = run.Value();
                    boolean.ComputeExactVertices = exact;
                    boolean.SafeRounding = safe;
                    boolean.CountFootprint = footprintCounts;
                    if (ab != null)
                        AbSwitches[ab](boolean, sd == 1);
                    if (maxPairTests >= 0)
                        boolean.RoundingMaxPairTests = maxPairTests;
                    if (antipodalUnlimited) {
                        boolean.AntipodalMaxBoundarySegments = int.MaxValue;
                        boolean.AntipodalMaxTriangles = int.MaxValue;
                    }
                    // (BOOLCMP_REPAIR_DIAG=1: the rounding's diagnostics, #1047, a `diag ...` line per case, operation and side after its first
                    // run; 2: also one `diag_defect ...` line per defect left. Read only: the result and its hash are the same. On for the first
                    // run only, so the timed runs after it carry no cost of the diagnostics)
                    MeshRoundingRepair.DiagnosticsOnThisThread = repairDiag > 0 && r == 0;
                    var sw = Stopwatch.StartNew();
                    bool ok;
                    string error = null;
                    try {
                        ok = boolean.Compute();
                        error = boolean.Error;
                    } catch (Exception e) {
                        ok = false;
                        error = e.GetType().Name + ": " + e.Message;
                    } finally {
                        MeshRoundingRepair.DiagnosticsOnThisThread = false;
                    }
                    long ms = sw.ElapsedMilliseconds;
                    times.Add(ms);
                    if (repairDiag > 0 && r == 0)
                        PrintRepairDiag(c, run.Key, ab == null ? null : (sd == 0 ? "A" : "B"), boolean.Rounding, repairDiag > 1);
                    if (ok && sd == 0)
                        floorRun = boolean;
                    string hash = ok ? Hash(boolean.Result) : "-";
                    if (ok && exact)
                        hash += "/" + HashExact(boolean.ResultExactVertices);
                    hashes.Add(hash);
                    if (median == false && ms >= bestMsS[sd])
                        continue;
                    bestMs = Math.Min(bestMs, ms);
                    bestMsS[sd] = bestMs;
                    var stats = new Dictionary<string, object>();
                    if (PredicateStats.Enabled)
                        for (int k = 0; k < (int)PredicateStats.Kind.Count; ++k)
                            if (PredicateStats.Calls(k) > 0 || PredicateStats.ExactStages(k) > 0)
                                stats[PredicateStats.Names[k]] = new[] { PredicateStats.Calls(k), PredicateStats.ExactStages(k) };
                    var best = new Dictionary<string, object> {
                        ["case"] = c, ["op"] = run.Key, ["ok"] = ok, ["status"] = boolean.Status.ToString(),
                        ["cores"] = Environment.ProcessorCount,
                        ["phases_ms"] = boolean.PhaseMilliseconds,
                        ["phases_alloc_mb"] = boolean.PhaseAllocatedBytes.ToDictionary(kv => kv.Key, kv => Math.Round(kv.Value / 1048576.0, 1)),
                        ["alloc_mb"] = Math.Round((NetCompat.AllocatedBytes() - alloc0) / 1048576.0, 1),
                        ["gc"] = new Dictionary<string, object> { ["gen0"] = GC.CollectionCount(0) - gc0, ["gen1"] = GC.CollectionCount(1) - gc1,
                            ["gen2"] = GC.CollectionCount(2) - gc2, ["pause_ms"] = (long)(NetCompat.GcPause() - pause0).TotalMilliseconds },
                        ["counts"] = boolean.Counts,
                        ["footprint"] = new Dictionary<string, object> { ["on"] = boolean.CrossingFootprint, ["dropped"] = boolean.FootprintDropped, ["passed"] = boolean.FootprintPassed },
                        ["triangles"] = ok ? boolean.Result.TriangleCount : -1,
                    };
                    if (boolean.Rounding != null) {
                        best["rounding_clean"] = boolean.RoundingClean;
                        best["rounding_limit"] = boolean.Rounding.EvaluationLimitReached;
                    }
                    if (stats.Count > 0)
                        best["predicates"] = stats;
                    if (error != null)
                        best["error"] = error;
                    everyRun.Add(new KeyValuePair<long, Dictionary<string, object>>(ms, best));
                    bestS[sd] = best;
                }
                for (int sd = 0; sd < sides; ++sd) {
                    var best = bestS[sd];
                    if (best == null)
                        continue;
                    if (median)
                        best = everyRunS[sd].OrderBy(kv => kv.Key).ElementAt(everyRunS[sd].Count / 2).Value;
                    best["ms"] = timesS[sd];
                    best["hash"] = string.Join(" ", hashesS[sd]);
                    best["deterministic"] = hashesS[sd].Count == 1;
                    if (sd == 0 && floorRun != null && floorA != null) {
                        long isect;
                        floorRun.Counts.TryGetValue("intersecting_pairs", out isect);
                        var fl = FloorProbe.Measure(floorA, floorB, floorRun.Result, isect);
                        // the pair phase without the self-join: the same boolean with both inputs certified (median of 3 runs)
                        var pairsCert = new List<long>(); var hashCert = new HashSet<string>();
                        for (int k = 0; k < 3; ++k) {
                            var bc = run.Value();
                            bc.ComputeExactVertices = exact; bc.SafeRounding = safe; bc.CountFootprint = footprintCounts;
                            bc.CertifiedInputs = new[] { true, true };
                            bool okc = bc.Compute();
                            long pc; bc.PhaseMilliseconds.TryGetValue("intersections.pairs", out pc);
                            pairsCert.Add(pc);
                            hashCert.Add(okc ? Hash(bc.Result) : "-");
                        }
                        pairsCert.Sort();
                        fl["pairs_certified_ms"] = pairsCert[1];
                        // the same at one thread (gParallel serial), plain and certified, median of 3 each: the self-join at P = 1,
                        // and the library's self-join box pairs (counted in TriangleBoxTree.SelfPairs)
                        var pairsSer = new List<long>(); var pairsCertSer = new List<long>(); long selfBox = 0;
                        var phasesSer = new Dictionary<string, List<long>>(); var phasesPar = new Dictionary<string, List<long>>(); var parMs = new List<long>(); bool parHashEq = true; long parSkipped = 0;
                        bool prevSerial = gParallel.SerialOnThisThread;
                        gParallel.SerialOnThisThread = true;
                        try {
                            for (int k = 0; k < 3; ++k)
                                for (int cert = 0; cert < 2; ++cert) {
                                    var bs = run.Value();
                                    bs.ComputeExactVertices = exact; bs.SafeRounding = safe; bs.CountFootprint = footprintCounts;
                                    if (cert == 1) bs.CertifiedInputs = new[] { true, true };
                                    long box0 = TriangleBoxTree.ProbeSelfBoxPairs;
                                    bs.Compute();
                                    if (cert == 0) selfBox = TriangleBoxTree.ProbeSelfBoxPairs - box0;
                                    long pc; bs.PhaseMilliseconds.TryGetValue("intersections.pairs", out pc);
                                    (cert == 0 ? pairsSer : pairsCertSer).Add(pc);
                                    if (cert == 0) {
                                        foreach (var kv in bs.PhaseMilliseconds) {
                                            if (!phasesSer.ContainsKey(kv.Key)) phasesSer[kv.Key] = new List<long>();
                                            phasesSer[kv.Key].Add(kv.Value);
                                        }
                                        // the same at all threads right after it (same warmth): the 4-thread side of the comparison
                                        gParallel.SerialOnThisThread = prevSerial;
                                        var bp = run.Value();
                                        bp.ComputeExactVertices = exact; bp.SafeRounding = safe; bp.CountFootprint = footprintCounts;
                                        var swp = Stopwatch.StartNew();
                                        bool okp = bp.Compute();
                                        parMs.Add(swp.ElapsedMilliseconds);
                                        gParallel.SerialOnThisThread = true;
                                        parHashEq &= okp && Hash(bp.Result) == Hash(floorRun.Result);
                                        long sk; bp.Counts.TryGetValue("self_join_skipped", out sk); parSkipped += sk;
                                        foreach (var kv in bp.PhaseMilliseconds) {
                                            if (!phasesPar.ContainsKey(kv.Key)) phasesPar[kv.Key] = new List<long>();
                                            phasesPar[kv.Key].Add(kv.Value);
                                        }
                                        if (bp.Rounding != null)   // the rounding's step laps of this warm 4-thread run, in us
                                            foreach (var kv in bp.Rounding.StepMs) {
                                                string key = "rounding." + kv.Key + "_us";
                                                if (!phasesPar.ContainsKey(key)) phasesPar[key] = new List<long>();
                                                phasesPar[key].Add((long)Math.Round(kv.Value * 1000.0));
                                            }
                                    }
                                }
                            // step 0 of the rounding per-test lever (#2751): one more serial run records every pair test of the
                            // rounding; the replay times its three parts (fetch, canonical ids, filter / exact test)
                            var br = run.Value();
                            br.ComputeExactVertices = exact; br.SafeRounding = safe; br.CountFootprint = footprintCounts;
                            var tests = new List<MeshRoundingRepair.ProbeTest>();
                            MeshRoundingRepair.ProbeTests = tests;
                            bool okr;
                            try { okr = br.Compute(); } finally { MeshRoundingRepair.ProbeTests = null; }
                            if (!rtCanaryDone) {
                                // canary (first case of the process): on overlapping procedural spheres, with the library's own
                                // test counter on (CheckOnThisThread), the recorded pair tests must equal its count, and the
                                // replay must give the recorded answers
                                rtCanaryDone = true;
                                DMesh3 c1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 24 }.Generate().MakeDMesh();
                                DMesh3 c2 = new DMesh3(c1);
                                MeshTransforms.Translate(c2, new Vector3d(0.37, 0.21, 0.13));
                                var cb = new ExactMeshBoolean(c1, c2, ExactMeshBoolean.Operations.Union);
                                var ct = new List<MeshRoundingRepair.ProbeTest>();
                                MeshRoundingRepair.ProbeTests = ct; MeshRoundingRepair.CheckOnThisThread = true;
                                try { cb.Compute(); } finally { MeshRoundingRepair.ProbeTests = null; MeshRoundingRepair.CheckOnThisThread = false; }
                                long libCount = cb.Rounding != null ? cb.Rounding.PairTestsChecked : -1;
                                long mism = cb.Rounding != null ? cb.Rounding.ProbeReplay(ct, 2) : -1;
                                fl["rt_canary"] = new Dictionary<string, object> { ["recorded"] = ct.Count, ["library"] = libCount, ["mismatch"] = mism,
                                    ["ok"] = ct.Count > 0 && ct.Count == libCount && mism == 0 };
                            }
                            fl["rt_hash_equal"] = okr && Hash(br.Result) == Hash(floorRun.Result);
                            fl["rt_tests"] = tests.Count;
                            if (br.Rounding != null && tests.Count > 0) {
                                for (int kind = 0; kind < 3; ++kind) {
                                    br.Rounding.ProbeReplay(tests, kind);   // warm
                                    var t3 = new List<double>(); long chk = 0;
                                    for (int k = 0; k < 5; ++k) {
                                        var sw3 = Stopwatch.StartNew();
                                        chk = br.Rounding.ProbeReplay(tests, kind);
                                        t3.Add(sw3.Elapsed.TotalMilliseconds);
                                    }
                                    t3.Sort();
                                    fl[new[] { "rt_fetch_ms", "rt_canon_ms", "rt_pred_ms" }[kind]] = Math.Round(t3[2], 3);
                                    if (kind == 2) fl["rt_replay_mismatch"] = chk;
                                }
                            }
                        } finally {
                            gParallel.SerialOnThisThread = prevSerial;
                        }
                        pairsSer.Sort(); pairsCertSer.Sort();
                        fl["pairs_serial_ms"] = pairsSer[1];
                        fl["pairs_certified_serial_ms"] = pairsCertSer[1];
                        fl["lib_self_box_pairs"] = selfBox;
                        fl["phases_serial_ms"] = phasesSer.ToDictionary(kv => kv.Key, kv => kv.Value.OrderBy(x => x).ElementAt(kv.Value.Count / 2));
                        fl["par_interleaved_total_ms"] = parMs; fl["par_interleaved_hash_equal"] = parHashEq; fl["par_interleaved_self_join_skipped"] = parSkipped;
                        fl["phases_par_interleaved_ms"] = phasesPar.ToDictionary(kv => kv.Key, kv => kv.Value.OrderBy(x => x).ElementAt(kv.Value.Count / 2));
                        // PROBE (#2751, final-check certificate, prereg 7904351267): the pipeline with the certificate checked against the full
                        // search (CheckRoundingCertificateOnThisThread: throws on a difference), then an interleaved A/B (A: certificate off,
                        // B: on; order AB, BA, ...) of the pipeline's total time, result hash and report fields per side
                        fl["cpu"] = Program.CpuModel();
                        if (!fcCanaryDone) {
                            fcCanaryDone = true;
                            DMesh3 q1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 80 }.Generate().MakeDMesh();
                            DMesh3 q2 = new DMesh3(q1);
                            MeshTransforms.Translate(q2, new Vector3d(0.37, 0.21, 0.13));
                            fl["fc_canary"] = PipelineAB(q1, q2, ExactMeshBoolean.Operations.Union, FcPairs);
                        }
                        fl["fc_ab"] = PipelineAB(floorA, floorB, floorRun.Operation, FcPairs);
                        fl["certified_hash_equal"] = hashCert.Count == 1 && hashCert.Contains(Hash(floorRun.Result));
                        best["floor"] = fl;
                    }
                    if (ab != null) {
                        best["ab"] = ab;
                        best["side"] = sd == 0 ? "A" : "B";
                    }
                    Console.WriteLine(JsonSerializer.Serialize(best));
                }
            }
        }
        return 0;
        } finally {
            WindingContouring.DefaultKeepLocalAfterGrow = prevKeepLocalAfterGrow;
        }
    }

    // the `diag ...` line of the rounding's diagnostics (RepairDiagnostics.Summary) next to the JSON line of the case, with the
    // remaining counts it must add up to; perDefect: one `diag_defect ...` line per defect left
    static bool rtCanaryDone;   // PROBE (#2751)

    static void PrintRepairDiag(string c, string op, string side, MeshRoundingRepair rounding, bool perDefect)
    {
        string head = "diag case=" + c + " op=" + op + (side != null ? " side=" + side : "");
        RepairDiagnostics d = rounding?.Diagnostics;
        if (d == null) {
            Console.WriteLine(head + " none");
            return;
        }
        Console.WriteLine(head + " remaining=" + rounding.RemainingDegenerate + "," + rounding.RemainingIntersections + "," + rounding.RemainingFalseContacts + " " + d.Summary());
        if (perDefect)
            foreach (string line in d.Lines())
                Console.WriteLine("diag_defect case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + line);
    }

    static void warm_boolean(IEnumerable<ExactMeshBoolean.Operations> ops, string ab, bool exact, bool safe)
    {
        DMesh3 w1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 6 }.Generate().MakeDMesh();
        DMesh3 w2 = new DMesh3(w1);
        MeshTransforms.Translate(w2, new Vector3d(0.3, 0.2, 0.1));
        for (int k = 0; k < 3; ++k)
            foreach (var o in ops)
                foreach (bool side in ab == null ? new[] { false } : new[] { false, true }) {
                    var wb = new ExactMeshBoolean(w1, w2, o) { AllowOpenMeshes = true, ComputeExactVertices = exact, SafeRounding = safe };
                    if (ab != null)
                        AbSwitches[ab](wb, side);
                    wb.Compute();
                }
    }

    static void RunRepairCase(string c, bool safe, string ab, int repeat, bool median, ref bool warmedRepair)
    {
        string path = c.Substring("repair:".Length);
        DMesh3 input = BenchMesh.Load(path);
        if (input == null) {
            Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["case"] = c, ["error"] = "load failed" }));
            return;
        }
        if (!warmedRepair) {
            DMesh3 g1 = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3 g2 = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            MeshEditor.Append(g1, g2);
            foreach (bool side in ab == null ? new[] { false } : new[] { false, true }) {
                if (ab != null) AbSwitches[ab](null, side);
                var wr = new MeshRobustRepair(new DMesh3(g1)) { ExactResolve = false, SolidifyResolution = 12, SafeRounding = safe };
                wr.Apply();
            }
            warmedRepair = true;
        }

        int sides = ab == null ? 1 : 2;
        var timesS = new List<long>[sides];
        var bestS = new Dictionary<string, object>[sides];
        var bestMsS = new long[sides];
        var hashesS = new HashSet<string>[sides];
        var everyRunS = new List<KeyValuePair<long, Dictionary<string, object>>>[sides];
        for (int sd = 0; sd < sides; ++sd) {
            timesS[sd] = new List<long>(); bestMsS[sd] = long.MaxValue; hashesS[sd] = new HashSet<string>();
            everyRunS[sd] = new List<KeyValuePair<long, Dictionary<string, object>>>();
        }
        for (int r = 0; r < repeat; ++r)
        for (int sk = 0; sk < sides; ++sk) {
            int sd = (r % 2 == 0) ? sk : sides - 1 - sk;
            var times = timesS[sd]; var hashes = hashesS[sd]; var everyRun = everyRunS[sd];
            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            int gc0 = GC.CollectionCount(0), gc1 = GC.CollectionCount(1), gc2 = GC.CollectionCount(2);
            TimeSpan pause0 = NetCompat.GcPause();
            long alloc0 = NetCompat.AllocatedBytes();
            if (ab != null)
                AbSwitches[ab](null, sd == 1);
            WindingContouring.LastRefinementStats = null;
            var repair = new MeshRobustRepair(new DMesh3(input)) {
                SafeRounding = ab == "safe-rounding" ? (sd == 1) : safe
            };
            var sw = Stopwatch.StartNew();
            bool ok = repair.Apply();
            long ms = sw.ElapsedMilliseconds;
            times.Add(ms);
            string hash = repair.Mesh != null ? Hash(repair.Mesh) : "-";
            hashes.Add(hash);
            if (median == false && ms >= bestMsS[sd])
                continue;
            bestMsS[sd] = Math.Min(bestMsS[sd], ms);
            var stats = WindingContouring.LastRefinementStats;
            var counts = new Dictionary<string, object>();
            if (stats != null) {
                counts["used_global"] = stats.UsedGlobalFallback;
                counts["kept_local_after_grow"] = stats.KeptLocalAfterGrow;
                counts["init_local_frac"] = stats.InitialLocalFraction;
                counts["final_local_frac"] = stats.FinalLocalFraction;
                counts["grow_rounds"] = stats.GrowRounds;
                counts["refine_factor"] = stats.RefineFactor;
            }
            var best = new Dictionary<string, object> {
                ["case"] = Path.GetFileNameWithoutExtension(path),
                ["op"] = "repair",
                ["ok"] = ok,
                ["path"] = repair.ResultPath.ToString(),
                ["reason"] = repair.ResultReason,
                ["cores"] = Environment.ProcessorCount,
                ["phases_ms"] = new Dictionary<string, long>(repair.PhaseMilliseconds),
                ["alloc_mb"] = Math.Round((NetCompat.AllocatedBytes() - alloc0) / 1048576.0, 1),
                ["gc"] = new Dictionary<string, object> { ["gen0"] = GC.CollectionCount(0) - gc0, ["gen1"] = GC.CollectionCount(1) - gc1,
                    ["gen2"] = GC.CollectionCount(2) - gc2, ["pause_ms"] = (long)(NetCompat.GcPause() - pause0).TotalMilliseconds },
                ["counts"] = counts,
                ["triangles"] = repair.Mesh != null ? repair.Mesh.TriangleCount : -1,
            };
            everyRun.Add(new KeyValuePair<long, Dictionary<string, object>>(ms, best));
            bestS[sd] = best;
        }
        for (int sd = 0; sd < sides; ++sd) {
            var best = bestS[sd];
            if (best == null)
                continue;
            if (median)
                best = everyRunS[sd].OrderBy(kv => kv.Key).ElementAt(everyRunS[sd].Count / 2).Value;
            best["ms"] = timesS[sd];
            best["hash"] = string.Join(" ", hashesS[sd]);
            best["deterministic"] = hashesS[sd].Count == 1;
            if (ab != null) {
                best["ab"] = ab;
                best["side"] = sd == 0 ? "A" : "B";
            }
            Console.WriteLine(JsonSerializer.Serialize(best));
        }
    }

    // vertex coordinates (bits) and triangles, in the order of the mesh
    // PROBE (#2751): the final-check certificate A/B of SolidBooleanPipeline on one pair (see the call)
    static bool fcCanaryDone;
    static readonly int FcPairs = int.TryParse(Environment.GetEnvironmentVariable("BOOLCMP_FC_PAIRS"), out int fp) && fp >= 1 ? fp : 7;
    static Dictionary<string, object> PipelineAB(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, int pairs)
    {
        var res = new Dictionary<string, object>();
        long uses0 = SolidBooleanPipeline.RoundingCertificateUsesOnThisThread;
        string checkError = null;
        SolidBooleanPipeline.CheckRoundingCertificateOnThisThread = true;
        try { new SolidBooleanPipeline(new List<DMesh3> { a, b }, op).Compute(); }
        catch (Exception e) { checkError = e.GetType().Name; }
        finally { SolidBooleanPipeline.CheckRoundingCertificateOnThisThread = false; }
        res["check_ok"] = checkError == null;
        if (checkError != null) res["check_error"] = checkError;
        res["used"] = SolidBooleanPipeline.RoundingCertificateUsesOnThisThread - uses0;
        var ms = new[] { new List<long>(), new List<long>() };
        var fcMs = new[] { new List<long>(), new List<long>() };
        var keys = new[] { new HashSet<string>(), new HashSet<string>() };
        for (int r = 0; r < pairs; ++r)
            for (int k = 0; k < 2; ++k) {
                int side = r % 2 == 0 ? k : 1 - k;
                GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                var sp = new SolidBooleanPipeline(new List<DMesh3> { a, b }, op);
                SolidBooleanPipeline.NoRoundingCertificateOnThisThread = side == 0;
                var w = Stopwatch.StartNew();
                try { sp.Compute(); } finally { SolidBooleanPipeline.NoRoundingCertificateOnThisThread = false; }
                ms[side].Add(w.ElapsedMilliseconds);
                fcMs[side].Add(sp.Report.FinalCheckMilliseconds);
                var rep = sp.Report;
                keys[side].Add(sp.Status + "/" + (sp.Result != null ? Hash(sp.Result) : "-") + "/" + rep.NotCleanReason + "/" + rep.ContactsResult + "/" + rep.SelfIntersectingTriangles + "/" + rep.OnlyContacts + "/" + rep.ResultTriangles);
            }
        Func<List<long>, double> med = (l) => { var t = l.OrderBy(x => x).ToList(); return t.Count % 2 == 1 ? t[t.Count / 2] : 0.5 * (t[t.Count / 2 - 1] + t[t.Count / 2]); };
        res["a_ms"] = ms[0]; res["b_ms"] = ms[1];
        res["a_fc_ms"] = fcMs[0]; res["b_fc_ms"] = fcMs[1];
        res["a_med"] = med(ms[0]); res["b_med"] = med(ms[1]);
        res["r"] = med(ms[0]) > 0 ? Math.Round(1 - med(ms[1]) / med(ms[0]), 4) : 0;
        res["deterministic"] = keys[0].Count == 1 && keys[1].Count == 1;
        res["equal"] = keys[0].Count == 1 && keys[0].SetEquals(keys[1]);
        res["status"] = keys[0].FirstOrDefault()?.Split('/')[0];
        res["reason"] = keys[0].FirstOrDefault()?.Split('/')[2];
        return res;
    }

    internal static string Hash(DMesh3 mesh)
    {
        var sb = new StringBuilder();
        foreach (int vid in mesh.VertexIndices()) {
            Vector3d v = mesh.GetVertex(vid);
            sb.Append(vid).Append(':').Append(BitConverter.DoubleToInt64Bits(v.x)).Append(',')
                .Append(BitConverter.DoubleToInt64Bits(v.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(v.z)).Append(';');
        }
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            sb.Append(tid).Append(':').Append(t.a).Append(',').Append(t.b).Append(',').Append(t.c).Append(';');
        }
        return NetCompat.Sha256Hex16(sb.ToString());
    }

    static string HashExact(ExactPoint3[] v)
    {
        if (v == null)
            return "-";
        var sb = new StringBuilder();
        foreach (ExactPoint3 p in v)
            sb.Append(p.X).Append(',').Append(p.Y).Append(',').Append(p.Z).Append(',').Append(p.W).Append(';');
        return NetCompat.Sha256Hex16(sb.ToString());
    }
}
