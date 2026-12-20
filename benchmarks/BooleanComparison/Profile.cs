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
            DMesh3 probeA = null, probeB = null;   // (A1 probe: the operands of a pair case)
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
                probeA = a; probeB = b;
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
                    if (median && ab == null && probeA != null && opOf.ContainsKey(run.Key))
                    {
                        var u = UntouchedProbe.Measure(probeA, probeB, opOf[run.Key], safe, repeat, 0);
                        // (the known-gain case and its negative control, once per process, on the first pair's union: procedural spheres)
                        if (run.Key == "union" && Path.GetFileName(c.TrimEnd('/', '\\')).StartsWith("p0000_")) {
                            u["canary_spheres"] = UntouchedProbe.Measure(UntouchedProbe.Sphere(166, 0), UntouchedProbe.Sphere(166, 1.999), opOf[run.Key], safe, repeat);
                            u["canary_control"] = UntouchedProbe.Measure(UntouchedProbe.Sphere(40, 0), UntouchedProbe.RotatedSphere(40, 10), opOf[run.Key], safe, repeat);
                        }
                        best["untouched"] = u;
                    }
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
        }
        return 0;
        } finally {
            WindingContouring.DefaultKeepLocalAfterGrow = prevKeepLocalAfterGrow;
        }
    }

    // the `diag ...` line of the rounding's diagnostics (RepairDiagnostics.Summary) next to the JSON line of the case, with the
    // remaining counts it must add up to; perDefect: one `diag_defect ...` line per defect left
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

// A1 probe (thread "Measure skipping untouched triangles in booleans", pre-registration on #2751): the share of input triangles that no
// intersection touches, and the marginal time per phase of an untouched triangle, measured by adding m disjoint translated copies of operand A
// (they cannot be touched) to A and taking the phase differences of the unmodified ExactMeshBoolean. Measurement only; the library is not changed.
static class UntouchedProbe
{
    static readonly int[] Copies = { 1, 3 };
    // A1c: the copies were measured by run 50599610570; this probe commit measures the rounding's steps on the base configuration only
    internal static bool StepsOnly = true;

    // the same sphere turned by an angle (degrees) about the z axis and a little about x: its surface crosses the other's almost everywhere
    internal static DMesh3 RotatedSphere(int edgeVertices, double degrees)
    {
        DMesh3 m = Sphere(edgeVertices, 0);
        MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, degrees) * Quaterniond.AxisAngleD(Vector3d.AxisX, degrees / 3));
        return m;
    }

    // a unit sphere (a normalized cube, 12 * (edgeVertices - 1)^2 triangles) centred at (x, 0, 0)
    internal static DMesh3 Sphere(int edgeVertices, double x)
    {
        DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        MeshTransforms.Translate(m, new Vector3d(x, 0, 0));
        return m;
    }

    static readonly string[] TopPhases = { "input", "setup", "intersections", "merge", "triangulation", "classification", "assembly", "rounding" };
    static long PhaseSum(Dictionary<string, long> ph) { long t = 0; foreach (string k in TopPhases) { long v; if (ph.TryGetValue(k, out v)) t += v; } return t; }

    // gate: the probe runs only where a first base run has a phase sum of at least gateMs (A1b); gateMs 0: always
    public static Dictionary<string, object> Measure(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool safe, int repeat, long gateMs = 0)
    {
        var row = new Dictionary<string, object>();
        try {
            if (gateMs > 0) {
                var first = new ExactMeshBoolean(a, b, op) { AllowOpenMeshes = true, SafeRounding = safe };
                first.Compute();
                long ps = PhaseSum(first.PhaseMilliseconds);
                row["gate_phase_sum_ms"] = ps;
                if (ps < gateMs) { row["skipped"] = "phase sum below " + gateMs + " ms"; return row; }
            }
            // census: the arrangement as ExactMeshBoolean configures it
            var arr = new ExactMeshArrangement(new List<DMesh3> { a, b }) { SelfIntersections = true, RegionClipping = true, LocalFilters = true, CandidateBatchSize = 1 << 24 };
            arr.Compute();
            int input = a.TriangleCount + b.TriangleCount, touched = arr.TriangulatedTriangles;
            row["input_triangles"] = input; row["a_triangles"] = a.TriangleCount; row["touched_triangles"] = touched;
            row["untouched_triangles"] = input - touched; row["untouched_share"] = Math.Round((input - touched) / (double)Math.Max(1, input), 6);
            row["arr_pieces"] = arr.Output.Count; row["arr_intersecting_pairs"] = arr.IntersectingPairs; row["arr_self_pairs"] = arr.SelfIntersectingPairs;
            // pass-through floor: the untouched triangles = sources with exactly one output piece
            var pieceCount = new int[arr.Triangles.Count];
            foreach (var ot in arr.Output) pieceCount[ot.Source]++;
            var untouchedList = new List<KeyValuePair<int, int>>();   // (mesh, tid)
            for (int ti = 0; ti < arr.Triangles.Count; ++ti)
                if (pieceCount[ti] == 1) untouchedList.Add(new KeyValuePair<int, int>(arr.Triangles[ti].Mesh, arr.Triangles[ti].Tid));
            row["one_piece_triangles"] = untouchedList.Count;
            var meshes = new[] { a, b };
            var copyMs = new List<double>(); var scanMs = new List<double>();
            for (int r = 0; r < Math.Max(1, repeat); ++r) {
                var sw = Stopwatch.StartNew();
                var dst = new DMesh3();
                var remap = new int[2][] { new int[a.MaxVertexID], new int[b.MaxVertexID] };
                for (int k = 0; k < 2; ++k) System.Array.Fill(remap[k], -1);
                foreach (var kv in untouchedList) {
                    Index3i t = meshes[kv.Key].GetTriangle(kv.Value);
                    int[] rm = remap[kv.Key];
                    for (int c = 0; c < 3; ++c)
                        if (rm[t[c]] < 0) rm[t[c]] = dst.AppendVertex(meshes[kv.Key].GetVertex(t[c]));
                    dst.AppendTriangle(rm[t.a], rm[t.b], rm[t.c]);
                }
                copyMs.Add(sw.Elapsed.TotalMilliseconds);
                sw.Restart();
                double acc = 0; int bad = 0;
                foreach (var kv in untouchedList) {
                    Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero; meshes[kv.Key].GetTriVertices(kv.Value, ref v0, ref v1, ref v2);
                    double area2 = (v1 - v0).Cross(v2 - v0).LengthSquared;
                    acc += area2; if (area2 <= 1e-300) bad++;
                }
                scanMs.Add(sw.Elapsed.TotalMilliseconds);
                GC.KeepAlive(dst); if (acc < 0 || bad < 0) throw new InvalidOperationException();
            }
            // step 0 additions (seams and ids of a pass-through): the seam edges (untouched triangle next to a non-untouched one) and a sort of the untouched corner points by (x, y, z)
            {
                var inSet = new HashSet<long>();
                foreach (var kv in untouchedList) inSet.Add(((long)kv.Key << 40) | (uint)kv.Value);
                var seamSamples = new List<double>(); var sortSamples = new List<double>(); long seamEdges = 0; int cornerCount = 0;
                for (int r = 0; r < Math.Max(1, repeat); ++r) {
                    var sw2 = Stopwatch.StartNew(); long seam = 0;
                    foreach (var kv in untouchedList) {
                        Index3i nb = meshes[kv.Key].GetTriNeighbourTris(kv.Value);
                        for (int c = 0; c < 3; ++c) { int n = nb[c]; if (n < 0 || !inSet.Contains(((long)kv.Key << 40) | (uint)n)) seam++; }
                    }
                    seamSamples.Add(sw2.Elapsed.TotalMilliseconds); seamEdges = seam;
                    sw2.Restart();
                    var pts = new List<Vector3d>(untouchedList.Count * 3);
                    foreach (var kv in untouchedList) { Index3i t = meshes[kv.Key].GetTriangle(kv.Value); for (int c = 0; c < 3; ++c) pts.Add(meshes[kv.Key].GetVertex(t[c])); }
                    pts.Sort((p1, p2) => { int cx = p1.x.CompareTo(p2.x); if (cx != 0) return cx; int cy = p1.y.CompareTo(p2.y); return cy != 0 ? cy : p1.z.CompareTo(p2.z); });
                    sortSamples.Add(sw2.Elapsed.TotalMilliseconds); cornerCount = pts.Count;
                }
                seamSamples.Sort(); sortSamples.Sort();
                row["pass_seam_ms"] = Math.Round(seamSamples[seamSamples.Count / 2], 3); row["pass_idsort_ms"] = Math.Round(sortSamples[sortSamples.Count / 2], 3);
                row["seam_edges"] = seamEdges; row["untouched_corners"] = cornerCount;
            }
            copyMs.Sort(); scanMs.Sort();
            row["pass_copy_ms"] = Math.Round(copyMs[copyMs.Count / 2], 3); row["pass_scan_ms"] = Math.Round(scanMs[scanMs.Count / 2], 3);
            { var tsw = Stopwatch.StartNew(); bool tt = MeshRoundingRepair.IsThinOrTiny(a, 1e-5, 1e-12) | MeshRoundingRepair.IsThinOrTiny(b, 1e-5, 1e-12); row["thin_or_tiny_inputs_ms"] = Math.Round(tsw.Elapsed.TotalMilliseconds, 3); row["thin_or_tiny"] = tt; }
            arr = null; pieceCount = null; untouchedList = null;
            // configurations, run round-robin inside every repeat (interleaved): 0 = base, then the padded ones
            AxisAlignedBox3d box = a.GetBounds(); box.Contain(b.GetBounds());
            double step = 2.5 * Math.Max(box.Width, Math.Max(box.Height, box.Depth)) + 1.0;
            var cfgA = new List<DMesh3> { a }; var names = new List<string> { "base" };
            foreach (int m in StepsOnly ? new int[0] : Copies) {
                DMesh3 padded = new DMesh3(a);
                for (int k = 1; k <= m; ++k) {
                    DMesh3 copy = new DMesh3(a);
                    MeshTransforms.Translate(copy, new Vector3d(k * step, 0, 0));
                    MeshEditor.Append(padded, copy);
                }
                cfgA.Add(padded); names.Add("m" + m);
            }
            var runs = new List<(long ms, Dictionary<string, long> phases, long pieces, string hash, int tris, Dictionary<string, double> steps)>[cfgA.Count];
            for (int c = 0; c < cfgA.Count; ++c) runs[c] = new List<(long, Dictionary<string, long>, long, string, int, Dictionary<string, double>)>();
            for (int r = 0; r < Math.Max(1, repeat); ++r)
                for (int c = 0; c < cfgA.Count; ++c) {
                    GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                    var boolean = new ExactMeshBoolean(cfgA[c], b, op) { AllowOpenMeshes = true, SafeRounding = safe };
                    var sw = Stopwatch.StartNew();
                    bool ok = boolean.Compute();
                    long ms = sw.ElapsedMilliseconds;
                    if (ok == false) throw new InvalidOperationException("boolean failed: " + boolean.Status);
                    runs[c].Add((ms, boolean.PhaseMilliseconds, boolean.Counts.ContainsKey("pieces") ? boolean.Counts["pieces"] : -1, Profile.Hash(boolean.Result), boolean.Result.TriangleCount, boolean.Rounding != null ? new Dictionary<string, double>(boolean.Rounding.StepMs) : null));
                }
            for (int c = 0; c < cfgA.Count; ++c) {
                var med = runs[c].OrderBy(kv => kv.ms).ElementAt(runs[c].Count / 2);
                var res = new Dictionary<string, object> { ["ms"] = med.ms, ["all_ms"] = runs[c].Select(kv => kv.ms).ToList(), ["input_triangles"] = cfgA[c].TriangleCount + b.TriangleCount,
                    ["result_triangles"] = med.tris, ["phases_ms"] = med.phases, ["pieces"] = med.pieces,
                    ["hashes_equal"] = runs[c].Select(kv => kv.hash).Distinct().Count() == 1, ["rounding_steps_ms"] = med.steps };
                row[names[c]] = res;
                row[names[c] + "_hash"] = med.hash;
            }
        } catch (Exception e) {
            row["error"] = e.GetType().Name + ": " + e.Message;
        }
        return row;
    }

    // the phases (ms; sub-steps in us as the library names them) of the median run by total time, and the hash of its result
    static Dictionary<string, object> Phases(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool safe, int repeat, out string hash)
    {
        var runs = new List<KeyValuePair<long, ExactMeshBoolean>>();
        hash = "-";
        for (int r = 0; r < Math.Max(1, repeat); ++r) {
            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
            var boolean = new ExactMeshBoolean(a, b, op) { AllowOpenMeshes = true, SafeRounding = safe };
            var sw = Stopwatch.StartNew();
            bool ok = boolean.Compute();
            long ms = sw.ElapsedMilliseconds;
            if (ok == false)
                throw new InvalidOperationException("boolean failed: " + boolean.Status);
            runs.Add(new KeyValuePair<long, ExactMeshBoolean>(ms, boolean));
        }
        var med = runs.OrderBy(kv => kv.Key).ElementAt(runs.Count / 2);
        hash = Profile.Hash(med.Value.Result);
        var res = new Dictionary<string, object> { ["ms"] = med.Key, ["input_triangles"] = a.TriangleCount + b.TriangleCount,
            ["result_triangles"] = med.Value.Result.TriangleCount, ["phases_ms"] = med.Value.PhaseMilliseconds };
        res["pieces"] = med.Value.Counts.ContainsKey("pieces") ? med.Value.Counts["pieces"] : -1;
        return res;
    }
}
