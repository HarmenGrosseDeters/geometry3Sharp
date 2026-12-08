// The defects the rounding leaves when it stops at its budget, as clusters (the lever comparison for #1630 and #1047): one boolean,
// then on its result the self-intersecting triangle pairs and the degenerate triangles (area below MeshRoundingRepair.DegenerateArea
// times the squared diagonal of the result's triangles), grouped into clusters (two defect triangles are in one cluster if they
// intersect or share a vertex). The output is one JSON row: the histogram of the clusters' vertex counts, with the rounding's counters
// (stop reason, evaluations, pair tests counted and made, defects, drift) and its time. Measurement only (lever 3 of the lever
// comparison: a joint labelling of a cluster is only feasible for small clusters). The hosted runs go through data/certify_thingi.py
// (only_case clusters-<id>-<op>[-<budget>]).
//   defect-clusters fans:<slices> union [budget]           the capped cylinder and its 2-ulp x shift (#1630)
//   defect-clusters rotated:<mesh> union|difference [budget]  the mesh and its rotated, shifted copy (as export; #1047, 42327)
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class DefectClusters
{
    internal static readonly int[] BinEdges = { 3, 5, 10, 15, 20, 50, 100, 1000, int.MaxValue };

    // the clusters of the defect triangles (union-find: an intersecting pair, or two defect triangles with a common vertex, are in one), each
    // with its triangles and its distinct vertices
    internal static List<(int tris, int verts)> Clusters(DMesh3 m, HashSet<int> defect, List<Index2i> pairs)
    {
        var parent = defect.ToDictionary(t => t, t => t);
        int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
        void Union(int x, int y) { x = Find(x); y = Find(y); if (x != y) parent[Math.Max(x, y)] = Math.Min(x, y); }
        foreach (var p in pairs) Union(p.a, p.b);
        var byVertex = new Dictionary<int, int>();
        foreach (int t in defect.OrderBy(t => t)) {
            Index3i tri = m.GetTriangle(t);
            foreach (int v in new[] { tri.a, tri.b, tri.c }) {
                int other;
                if (byVertex.TryGetValue(v, out other)) Union(t, other); else byVertex[v] = t;
            }
        }
        return defect.GroupBy(Find).Select(g => (g.Count(), g.SelectMany(t => { Index3i x = m.GetTriangle(t); return new[] { x.a, x.b, x.c }; }).Distinct().Count())).ToList();
    }

    static double NextUp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1);

    public static int Run(string[] args)
    {
        if (args.Length < 2) {
            Console.Error.WriteLine("usage: defect-clusters fans:<slices>|rotated:<mesh> union|intersection|difference [budget]");
            return 1;
        }
        DMesh3 a, b;
        if (args[0].StartsWith("fans:")) {
            int n = int.Parse(args[0].Substring(5));
            a = new CappedCylinderGenerator { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = n }.Generate().MakeDMesh();
            double maxAbs = a.Vertices().Max(v => Math.Abs(v.x));
            double step = 2 * (NextUp(maxAbs) - maxAbs);
            b = new DMesh3(a);
            foreach (int v in b.VertexIndices()) { Vector3d p = b.GetVertex(v); p.x += step; b.SetVertex(v, p); }
        } else if (args[0].StartsWith("rotated:")) {
            a = Program.Load(args[0].Substring(8));
            if (a == null) {
                Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["kind"] = "clusters", ["verdict"] = "error", ["message"] = "load failed" }));
                return 0;
            }
            b = new DMesh3(a);
            AxisAlignedBox3d bounds = a.CachedBounds;
            MeshTransforms.Rotate(b, bounds.Center, Quaterniond.AxisAngleD(new Vector3d(1, 1, 0).Normalized, 20));
            MeshTransforms.Translate(b, 0.25 * new Vector3d(bounds.Width, bounds.Height, bounds.Depth));
        } else {
            Console.Error.WriteLine("unknown input " + args[0]);
            return 1;
        }
        if (args[1] != "union" && args[1] != "intersection" && args[1] != "difference") {
            Console.Error.WriteLine("unknown operation " + args[1]);
            return 1;
        }
        var opKind = args[1] == "union" ? ExactMeshBoolean.Operations.Union : args[1] == "intersection" ? ExactMeshBoolean.Operations.Intersection
            : ExactMeshBoolean.Operations.Difference;
        var op = new ExactMeshBoolean(a, b, opKind);
        // (MEASUREMENT DRAFT) an optional budget, then toggles: no-tie-exit, no-4a, no-dup-cache (the levers of the tie-exit draft)
        var flags = new HashSet<string>();
        foreach (string x in args.Skip(2)) {
            if (long.TryParse(x, out long budget)) op.RoundingMaxPairTests = budget;
            else flags.Add(x);
        }
        MeshRoundingRepair.NoTieExitOnThisThread = flags.Contains("no-tie-exit");
        MeshRoundingRepair.NoOldPartnersFirstOnThisThread = flags.Contains("no-4a");
        MeshRoundingRepair.NoDupCacheOnThisThread = flags.Contains("no-dup-cache");
        var sw = System.Diagnostics.Stopwatch.StartNew();
        bool ok = op.Compute();
        long totalMs = sw.ElapsedMilliseconds;
        if (ok == false) {
            Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["kind"] = "clusters", ["verdict"] = "error", ["message"] = "boolean failed: " + op.Error }));
            return 0;
        }
        MeshRoundingRepair r = op.Rounding;
        long rms;
        op.PhaseMilliseconds.TryGetValue("rounding", out rms);
        DMesh3 m = op.Result;
        var row = new Dictionary<string, object> {
            ["kind"] = "clusters", ["verdict"] = "measured", ["input"] = args[0], ["op"] = args[1], ["budget"] = op.RoundingMaxPairTests,
            ["tris_a"] = a.TriangleCount, ["tris_b"] = b.TriangleCount, ["tris_out"] = m.TriangleCount, ["total_ms"] = totalMs, ["rounding_ms"] = rms,
            ["stopped"] = r.EvaluationLimitReached ? (r.StoppedByPairTests ? "pair tests" : "evaluations") : "no",
            ["evaluations"] = r.Evaluations, ["max_evaluations"] = r.MaxEvaluations, ["pair_tests"] = r.PairTests, ["exact_tests"] = r.ExactPairTests,
            ["initial_intersections"] = r.InitialIntersections, ["initial_degenerate"] = r.InitialDegenerate,
            ["remaining_intersections"] = r.RemainingIntersections, ["remaining_degenerate"] = r.RemainingDegenerate,
            ["remaining_false_contacts"] = r.RemainingFalseContacts,
            // (the evaluations rejected on the count, newI > oldI: their new-side exact tests against the fewest, oldI + 1, and the histogram
            // of made over fewest below 2, 4, 8, 16, 64 and above; the bound of lever 4a)
            ["count_rejections"] = r.CountRejections, ["count_rejection_tests"] = r.CountRejectionTests,
            ["count_rejection_fewest"] = r.CountRejectionFewestTests, ["count_rejection_ratios"] = r.CountRejectionRatios.ToArray(),
            ["exact_tests_old"] = r.ExactPairTestsOld,
            // (the pass of the old partners, lever 4a: its exact tests, the intersecting pairs it found and the evaluations it rejected)
            ["witness_tests"] = r.WitnessTests, ["witness_hits"] = r.WitnessHits, ["witness_exits"] = r.WitnessExits,
            ["tie_exits"] = r.TieExits, ["dup_cache_hits"] = r.DupCacheHits, ["flags"] = string.Join(" ", flags.OrderBy(x => x)),
            // (DIAGNOSTIC DRAFT, H1/H2: evaluations and exact tests by outcome: before the loop, on the count, tie, accepted, other)
            ["diag_evals"] = r.DiagEvals.ToArray(), ["diag_tests"] = r.DiagTests.ToArray(), ["diag_tie_tests_to_reach"] = r.DiagTieTestsToReach,
            ["diag_dup_evals"] = r.DiagDupEvals, ["diag_dup_tests"] = r.DiagDupTests,
            ["diag_linkfail_evals"] = r.DiagLinkFailEvals, ["diag_linkfail_tests"] = r.DiagLinkFailTests,
            ["max_drift"] = double.IsNaN(r.MaxDrift) || double.IsInfinity(r.MaxDrift) ? (object)r.MaxDrift.ToString(System.Globalization.CultureInfo.InvariantCulture) : r.MaxDrift,
        };

        // the defect triangles: self-intersecting pairs and degenerate triangles of the result
        var sws = System.Diagnostics.Stopwatch.StartNew();
        List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(m);
        double diag = MeshRepairMetrics.TriangleBounds(m).DiagonalLength;
        double minArea = 1e-12 * diag * diag;
        var defect = new HashSet<int>();
        foreach (var p in pairs) { defect.Add(p.a); defect.Add(p.b); }
        int degenerate = 0;
        foreach (int t in m.TriangleIndices())
            if (m.GetTriArea(t) < minArea) { defect.Add(t); degenerate++; }
        var clusters = Clusters(m, defect, pairs);
        row["defect_triangles"] = defect.Count;
        row["intersecting_pairs"] = pairs.Count;
        row["degenerate_triangles"] = degenerate;
        row["clusters"] = clusters.Count;
        row["check_ms"] = sws.ElapsedMilliseconds;
        // (the histogram of the clusters' vertex counts: bins up to 3, 5, 10, 15, 20, 50, 100, 1000 vertices and above; per bin the clusters and
        // their defect triangles)
        var bins = new List<object>();
        int lo = 0;
        foreach (int hi in BinEdges) {
            var sel = clusters.Where(c => c.verts > lo && c.verts <= hi).ToList();
            bins.Add(new Dictionary<string, object> { ["max_vertices"] = hi == int.MaxValue ? -1 : hi, ["clusters"] = sel.Count, ["triangles"] = sel.Sum(c => c.tris) });
            lo = hi;
        }
        row["bins"] = bins;
        if (clusters.Count > 0) {
            var sizes = clusters.Select(c => c.verts).OrderBy(x => x).ToList();
            row["cluster_vertices_median"] = sizes[sizes.Count / 2];
            row["cluster_vertices_p90"] = sizes[(int)(0.9 * (sizes.Count - 1))];
            row["cluster_vertices_max"] = sizes[sizes.Count - 1];
        }
        Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }
}
