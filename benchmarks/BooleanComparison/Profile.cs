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
//     --cluster-move                         the rounding's cluster stage (spike, #1047 H3: MeshRoundingRepair.ClusterMoveOnThisThread)
//                                            for every run of this process; rows get "cluster_moves" / "cluster_proposals". Also an --ab
//                                            switch (cluster-move): side B with the stage
//     --ab <switch>                          in-process A/B of one switch: every repeat runs the case twice, side A (switch off) and side B
//                                            (switch on), in alternating order (AB, BA, ...), in this one process after one warm-up; one
//                                            row per side with "side":"A"|"B" and its own times and hash (workflow benchmark-ab.yml).
//                                            Switches: see AbSwitches (a new lever adds one entry there).
//   env BOOLCMP_REPAIR_DIAG=1|2              the rounding's diagnostics (#1047): a `diag ...` line per case, op and side after its first run
//                                            (2: also a `diag_defect ...` line per defect left); results and hashes are unchanged; on
//                                            for that run only (the later timed runs are without it)
//                                            Where the cluster stage ran (--cluster-move): one `diag_cluster_summary ...` line (the
//                                            RepairDiagnostics.ClusterRejects table) and one `diag_cluster ...` line per cluster (first 40)
//                                            with best_all (the best recounted candidate: fewest defects after, most removed, smallest
//                                            step, then sign: best_step_exp, best_removed, best_added_adj, best_added_in); over all clusters
//                                            one `diag_cluster_class ...` line (clusters by category) and `diag_rung kind=K sign=S
//                                            e=E:n/removes_some/removed/added_adjacent/added_inside/clean/accepted ...` lines (the step is
//                                            2^E ulps; sign 0: the plane projection; added_adjacent: a triangle outside the cluster);
//                                            and `diag_audit e=E ...` lines (RepairDiagnostics.AuditLines: the pairs added by the patch
//                                            candidates of sign + at the rungs 0, 1, 4, 8, classified; the recount's pair sets against
//                                            brute force over every triangle); `diag_contact k=K ...` lines (RepairDiagnostics.
//                                            ContactLines: per k = 0, 4, 8 the near-contact component of each cluster at its first try,
//                                            triangles within 2^k ulps of the largest coordinate: ring, closure, capped, the share not
//                                            mesh-adjacent, the gap in log2 ulps); each `diag_cluster` line ends with contact_k8_closure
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
        ["cluster-move"] = (_, on) => MeshRoundingRepair.ClusterMoveOnThisThread = on,
        ["sign-potential"] = (b, on) => { if (b != null) { b.SignPotentialSpike = on; if (on) b.ComputeExactVertices = true; } },
    };

    public static int Run(string[] args)
    {
        var ops = new List<string> { "union", "intersection", "difference" };
        int repeat = 3;
        bool exact = false, safe = false, antipodalUnlimited = false, median = false;
        long maxPairTests = -1;
        double maxDisplacement = -1;
        bool footprintCounts = false;
        string ab = null;
        int treeParallelFrom = -1;
        int repairDiag = 0;
        bool clusterMove = false;
        int.TryParse(Environment.GetEnvironmentVariable("BOOLCMP_REPAIR_DIAG") ?? "0", out repairDiag);
        var cases = new List<string>();
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--ops") ops = args[++i].Split(',').ToList();
            else if (args[i] == "--repeat") repeat = int.Parse(args[++i]);
            else if (args[i] == "--exact") exact = true;
            else if (args[i] == "--census-selftest") return CensusSelfTest.Run();
            else if (args[i] == "--safe-rounding") safe = true;
            else if (args[i] == "--antipodal-unlimited") antipodalUnlimited = true;
            else if (args[i] == "--median") median = true;
            else if (args[i] == "--cluster-move") clusterMove = true;
            else if (args[i] == "--footprint-counts") footprintCounts = true;
            else if (args[i] == "--ab") { ab = args[++i]; if (AbSwitches.ContainsKey(ab) == false) throw new ArgumentException("--ab " + string.Join("|", AbSwitches.Keys)); }
            else if (args[i] == "--rounding-max-pair-tests") maxPairTests = long.Parse(args[++i]);
            else if (args[i] == "--rounding-max-displacement") maxDisplacement = double.Parse(args[++i], System.Globalization.CultureInfo.InvariantCulture);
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
        // (the switch of this thread: the boolean's rounding runs inside it; --ab cluster-move sets it per side)
        MeshRoundingRepair.ClusterMoveOnThisThread = clusterMove;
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
            DMesh3[] censusInputs = new DMesh3[0];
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
                censusInputs = new[] { a, b };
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
                    boolean.ComputeExactVertices = exact || Environment.GetEnvironmentVariable("BOOLCMP_CENSUS") == "1";
                    boolean.SafeRounding = safe;
                    boolean.CountFootprint = footprintCounts;
                    if (ab != null)
                        AbSwitches[ab](boolean, sd == 1);
                    if (maxPairTests >= 0)
                        boolean.RoundingMaxPairTests = maxPairTests;
                    if (maxDisplacement >= 0)
                        boolean.RoundingMaxDisplacement = maxDisplacement;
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
                    if (repairDiag > 1 && r == 0)
                        PrintStuckPairs(c, run.Key, boolean.Rounding);
                    if (r == 0 && Environment.GetEnvironmentVariable("BOOLCMP_CENSUS") == "1")
                        Census.Print(c, run.Key + (ab == null ? "" : (sd == 0 ? "-A" : "-B")), boolean, censusInputs);
                    if (r == 0 && ok)
                        P1Dump.Write(Environment.GetEnvironmentVariable("BOOLCMP_P1_DUMP"), c, run.Key + (ab == null ? "" : (sd == 0 ? "-A" : "-B")) + (boolean.SafeRounding ? "-safe" : "-raw"), boolean);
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
                        if (MeshRoundingRepair.ClusterMoveOnThisThread || boolean.Rounding.ClusterStageRuns > 0) {
                            best["cluster_moves"] = boolean.Rounding.ClusterMoves;
                            best["cluster_proposals"] = boolean.Rounding.ClusterProposals;
                        }
                    }
                    // (#1047) one line per run on stdout (benchmark_ab echoes the lines that start with "quality "; its parser ignores them): case name,
                    // operation, status, rounding_clean, the repair's remaining defects, why it stopped and NotCleanReason: numbers and category names, no geometry
                    if (ok && boolean.Rounding != null && Environment.GetEnvironmentVariable("BOOLCMP_QUALITY_LINE") != "0") {
                        var rr = boolean.Rounding;
                        Console.WriteLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "quality {0} | {1} | tris {2} | rounding_clean {3} | remaining_degenerate {4} | remaining_intersections {5} | remaining_false_contacts {6} | limit_reached {7} | stopped_by_pair_tests {8} | max_drift {9:G3} of {10:G3} | removed_components {11} | not_clean_reason '{12}'",
                            System.IO.Path.GetFileName(c), run.Key, boolean.Result.TriangleCount, boolean.RoundingClean, rr.RemainingDegenerate, rr.RemainingIntersections, rr.RemainingFalseContacts,
                            rr.EvaluationLimitReached, rr.StoppedByPairTests, rr.MaxDrift, rr.MaxLength, rr.RemovedComponents, MeshRobustRepair.NotCleanReason(boolean.Result)));
                    }
                    // (#1047) the terms of IsClean, to name why a run with no remaining defect is not clean: numbers only
                    if (ok && boolean.Rounding != null && Environment.GetEnvironmentVariable("BOOLCMP_QUALITY_LINE") != "0") {
                        var rr3 = boolean.Rounding;
                        Console.WriteLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "diag clean_terms {0} | {1} | is_clean {2} | removed_resolvable {3} | scale_disparity {4} | scale_not_finite {5} | outside_range {6} | removed_components {7}",
                            System.IO.Path.GetFileName(c), run.Key, rr3.IsClean, rr3.RemovedResolvable, rr3.ScaleDisparity, rr3.ScaleNotFinite, rr3.OutsideRange, rr3.RemovedComponents));
                    }
                    // (#1630) effort of the rounding next to its time, and the largest vertex degree of the result (a hub is a high degree): numbers only
                    if (ok && boolean.Rounding != null && Environment.GetEnvironmentVariable("BOOLCMP_QUALITY_LINE") != "0") {
                        var rr2 = boolean.Rounding; int maxDeg = 0;
                        foreach (int vid in boolean.Result.VertexIndices()) maxDeg = Math.Max(maxDeg, boolean.Result.GetVtxEdgeCount(vid));
                        long rms; boolean.PhaseMilliseconds.TryGetValue("rounding", out rms);
                        Console.WriteLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "diag effort {0} | {1} | tris {2} | max_vertex_degree {3} | rounding_ms {4} | evaluations {5} | pair_tests {6} | scan_units {7} | star_visits {8} | initial_degenerate {9} | collapses {10} | initial_intersections {11} | initial_false_contacts {12}",
                            System.IO.Path.GetFileName(c), run.Key, boolean.Result.TriangleCount, maxDeg, rms, rr2.Evaluations, rr2.PairTests, rr2.ScanUnits, rr2.StarVisits, rr2.InitialDegenerate, rr2.Collapses, rr2.InitialIntersections, rr2.InitialFalseContacts));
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
            MeshRoundingRepair.ClusterMoveOnThisThread = false;
        }
    }

    // the `diag ...` line of the rounding's diagnostics (RepairDiagnostics.Summary) next to the JSON line of the case, with the
    // remaining counts it must add up to; perDefect: one `diag_defect ...` line per defect left
    // (#1047) numbers-only characterisation of the intersecting pairs the repair left: the angle between the two triangle planes, the largest distance of
    // the corners of one triangle from the plane of the other (over the ulp of the largest coordinate and over the mesh diagonal), and the size of the
    // connected group of stuck triangles (pairs and shared vertices). No coordinates are printed.
    static void PrintStuckPairs(string c, string op, MeshRoundingRepair rr)
    {
        RepairDiagnostics d = rr?.Diagnostics;
        DMesh3 m = rr?.Mesh;
        if (d == null || m == null)
            return;
        AxisAlignedBox3d box = m.GetBounds();
        double diag = box.Diagonal.Length;
        double mx = Math.Max(Math.Max(Math.Abs(box.Min.x), Math.Abs(box.Max.x)), Math.Max(Math.Max(Math.Abs(box.Min.y), Math.Abs(box.Max.y)), Math.Max(Math.Abs(box.Min.z), Math.Abs(box.Max.z))));
        double ulp = Math.BitIncrement(mx) - mx;
        var pairs = d.Remaining.Where(e => e.Kind == RepairDiagnostics.DefectKind.Intersection && e.T1 >= 0 && m.IsTriangle(e.T0) && m.IsTriangle(e.T1)).ToList();
        var parent = new Dictionary<int, int>();
        Func<int, int> find = null;
        find = x => { if (!parent.ContainsKey(x)) parent[x] = x; return parent[x] == x ? x : (parent[x] = find(parent[x])); };
        var byVertex = new Dictionary<int, int>();
        foreach (var e in pairs) {
            parent[find(e.T0)] = find(e.T1);
            foreach (int t in new[] { e.T0, e.T1 }) {
                Index3i tv = m.GetTriangle(t);
                foreach (int v in new[] { tv.a, tv.b, tv.c }) {
                    int o;
                    if (byVertex.TryGetValue(v, out o)) parent[find(t)] = find(o); else byVertex[v] = t;
                }
            }
        }
        var size = new Dictionary<int, int>();
        foreach (int t in parent.Keys.ToList()) { int rt = find(t); size[rt] = size.ContainsKey(rt) ? size[rt] + 1 : 1; }
        var sizes = size.Values.OrderBy(x => x).ToList();
        Console.WriteLine("diag_groups case=" + System.IO.Path.GetFileName(c) + " op=" + op + " stuck_pairs=" + pairs.Count + " groups=" + sizes.Count + " group_sizes_triangles(min/median/max)=" + (sizes.Count > 0 ? sizes[0] + "/" + sizes[sizes.Count / 2] + "/" + sizes[sizes.Count - 1] : "-") + " ulp=" + ulp.ToString("G3", System.Globalization.CultureInfo.InvariantCulture));
        foreach (var e in pairs) {
            Triangle3d a = new Triangle3d(), b = new Triangle3d(); m.GetTriVertices(e.T0, ref a.V0, ref a.V1, ref a.V2); m.GetTriVertices(e.T1, ref b.V0, ref b.V1, ref b.V2);
            Vector3d na = a.Normal, nb = b.Normal;
            double ang = Math.Acos(Math.Min(1.0, Math.Abs(na.Dot(nb)))) * 180.0 / Math.PI;
            double dab = 0, dba = 0;
            for (int i = 0; i < 3; ++i) { dab = Math.Max(dab, Math.Abs((b[i] - a.V0).Dot(na))); dba = Math.Max(dba, Math.Abs((a[i] - b.V0).Dot(nb))); }
            double dminSide = Math.Min(dab, dba);
            Console.WriteLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "diag_pair case={0} op={1} cause={2} angle_deg={3:G3} dist_over_ulp={4:G3} dist_over_diag={5:G3} group_triangles={6}",
                System.IO.Path.GetFileName(c), op, RepairDiagnostics.CauseNames[(int)e.Cause], ang, dminSide / ulp, dminSide / diag, size[find(e.T0)]));
        }
    }

    static void PrintRepairDiag(string c, string op, string side, MeshRoundingRepair rounding, bool perDefect)
    {
        string head = "diag case=" + c + " op=" + op + (side != null ? " side=" + side : "");
        RepairDiagnostics d = rounding?.Diagnostics;
        if (d == null) {
            Console.WriteLine(head + " none");
            return;
        }
        Console.WriteLine(head + " remaining=" + rounding.RemainingDegenerate + "," + rounding.RemainingIntersections + "," + rounding.RemainingFalseContacts + " " + d.Summary()
            + (rounding.ClusterStageRuns > 0 ? " cluster_moves=" + rounding.ClusterMoves + " cluster_proposals=" + rounding.ClusterProposals : ""));
        // (the cluster stage, #1047 H3: why its candidates were rejected; numbers only, the first 40 clusters)
        if (rounding.ClusterStageRuns > 0) {
            Console.WriteLine("diag_cluster_summary case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + d.ClusterSummary());
            foreach (string line in d.ClusterLines(40))
                Console.WriteLine("diag_cluster case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + line);
            // (every cluster tried, not only the first 40: the categories, and the recounted candidates by kind, sign and rung)
            Console.WriteLine("diag_cluster_class case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + d.ClusterClassSummary());
            foreach (string line in d.ClusterRungLines())
                Console.WriteLine("diag_rung case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + line);
            // (the audit of the pair counting: the added pairs of the candidates of kind patch, sign +, rungs 0, 1, 4, 8, classified)
            foreach (string line in d.AuditLines())
                Console.WriteLine("diag_audit case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + line);
            // (the near-contact component of each cluster at its first try, the mesh at the stage's entry: one line per k = 0, 4, 8)
            foreach (string line in d.ContactLines())
                Console.WriteLine("diag_contact case=" + c + " op=" + op + (side != null ? " side=" + side : "") + " " + line);
        }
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
