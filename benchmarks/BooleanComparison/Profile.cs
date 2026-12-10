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
//     --footprint on|off                     ExactMeshBoolean.CrossingFootprint (#2409 B1, default on): off is the box test of the
//                                            crossing grid alone; the output hash is the same; the "footprint" object
//                                            reports the candidates of carried_crossings dropped and passed
//     --footprint-counts                     count the candidates the footprint dropped and passed (a shared counter on each step, so
//                                            timings with it are not those of the default)
//     --antipodal-unlimited                  AntipodalMaxBoundarySegments and AntipodalMaxTriangles unlimited (the
//                                            open-operand classification on the Antipodal path everywhere; T5 option A)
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

static class Profile
{
    public static int Run(string[] args)
    {
        var ops = new List<string> { "union", "intersection", "difference" };
        int repeat = 3;
        bool exact = false, safe = false, antipodalUnlimited = false, median = false;
        long maxPairTests = -1;
        bool footprint = true, footprintCounts = false;
        int treeParallelFrom = -1;
        var cases = new List<string>();
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--ops") ops = args[++i].Split(',').ToList();
            else if (args[i] == "--repeat") repeat = int.Parse(args[++i]);
            else if (args[i] == "--exact") exact = true;
            else if (args[i] == "--safe-rounding") safe = true;
            else if (args[i] == "--antipodal-unlimited") antipodalUnlimited = true;
            else if (args[i] == "--median") median = true;
            else if (args[i] == "--footprint") { string v = args[++i]; if (v != "on" && v != "off") throw new ArgumentException("--footprint on|off"); footprint = v == "on"; }
            else if (args[i] == "--footprint-counts") footprintCounts = true;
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
        // warm-up (JIT), as in `run`
        DMesh3 w1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 6 }.Generate().MakeDMesh();
        DMesh3 w2 = new DMesh3(w1);
        MeshTransforms.Translate(w2, new Vector3d(0.3, 0.2, 0.1));
        for (int k = 0; k < 3; ++k)
            foreach (var o in opOf.Values)
                new ExactMeshBoolean(w1, w2, o) { AllowOpenMeshes = true, ComputeExactVertices = exact, SafeRounding = safe }.Compute();

        foreach (string c in cases) {
            List<KeyValuePair<string, Func<ExactMeshBoolean>>> runs = new List<KeyValuePair<string, Func<ExactMeshBoolean>>>();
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
                foreach (string op in ops) {
                    var o = opOf[op];
                    runs.Add(new KeyValuePair<string, Func<ExactMeshBoolean>>(op, () => new ExactMeshBoolean(a, b, o) { AllowOpenMeshes = true }));
                }
            }
            foreach (var run in runs) {
                var times = new List<long>();
                Dictionary<string, object> best = null;
                long bestMs = long.MaxValue;
                var hashes = new HashSet<string>();
                var everyRun = new List<KeyValuePair<long, Dictionary<string, object>>>();
                for (int r = 0; r < repeat; ++r) {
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
                    boolean.CrossingFootprint = footprint;
                    boolean.CountFootprint = footprintCounts;
                    if (maxPairTests >= 0)
                        boolean.RoundingMaxPairTests = maxPairTests;
                    if (antipodalUnlimited) {
                        boolean.AntipodalMaxBoundarySegments = int.MaxValue;
                        boolean.AntipodalMaxTriangles = int.MaxValue;
                    }
                    var sw = Stopwatch.StartNew();
                    bool ok;
                    string error = null;
                    try {
                        ok = boolean.Compute();
                        error = boolean.Error;
                    } catch (Exception e) {
                        ok = false;
                        error = e.GetType().Name + ": " + e.Message;
                    }
                    long ms = sw.ElapsedMilliseconds;
                    times.Add(ms);
                    string hash = ok ? Hash(boolean.Result) : "-";
                    if (ok && exact)
                        hash += "/" + HashExact(boolean.ResultExactVertices);
                    hashes.Add(hash);
                    if (median == false && ms >= bestMs)
                        continue;
                    bestMs = Math.Min(bestMs, ms);
                    var stats = new Dictionary<string, object>();
                    if (PredicateStats.Enabled)
                        for (int k = 0; k < (int)PredicateStats.Kind.Count; ++k)
                            if (PredicateStats.Calls(k) > 0 || PredicateStats.ExactStages(k) > 0)
                                stats[PredicateStats.Names[k]] = new[] { PredicateStats.Calls(k), PredicateStats.ExactStages(k) };
                    best = new Dictionary<string, object> {
                        ["case"] = c, ["op"] = run.Key, ["ok"] = ok, ["status"] = boolean.Status.ToString(),
                        ["cores"] = Environment.ProcessorCount,
                        ["phases_ms"] = boolean.PhaseMilliseconds,
                        ["phases_alloc_mb"] = boolean.PhaseAllocatedBytes.ToDictionary(kv => kv.Key, kv => Math.Round(kv.Value / 1048576.0, 1)),
                        ["alloc_mb"] = Math.Round((NetCompat.AllocatedBytes() - alloc0) / 1048576.0, 1),
                        ["gc"] = new Dictionary<string, object> { ["gen0"] = GC.CollectionCount(0) - gc0, ["gen1"] = GC.CollectionCount(1) - gc1,
                            ["gen2"] = GC.CollectionCount(2) - gc2, ["pause_ms"] = (long)(NetCompat.GcPause() - pause0).TotalMilliseconds },
                        ["counts"] = boolean.Counts,
                        ["footprint"] = new Dictionary<string, object> { ["on"] = footprint, ["dropped"] = boolean.FootprintDropped, ["passed"] = boolean.FootprintPassed },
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
                }
                if (median)
                    best = everyRun.OrderBy(kv => kv.Key).ElementAt(everyRun.Count / 2).Value;
                best["ms"] = times;
                best["hash"] = string.Join(" ", hashes);
                best["deterministic"] = hashes.Count == 1;
                Console.WriteLine(JsonSerializer.Serialize(best));
            }
        }
        return 0;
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
