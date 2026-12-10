// The defects the rounding leaves when it stops at its budget, as clusters (the lever comparison for #1630 and #1047): one boolean,
// then on its result the self-intersecting triangle pairs and the degenerate triangles (area below MeshRoundingRepair.DegenerateArea
// times the squared diagonal of the result's triangles), grouped into clusters (two defect triangles are in one cluster if they
// intersect or share a vertex). The output is one JSON row: the histogram of the clusters' vertex counts, with the rounding's counters
// (stop reason, evaluations, pair tests counted and made, defects, drift) and its time. Measurement only (lever 3 of the lever
// comparison: a joint labelling of a cluster is only feasible for small clusters). The hosted runs go through data/certify_thingi.py
// (only_case clusters-<id>-<op>[-<budget>]).
//   defect-clusters fans:<slices> union [budget]           the capped cylinder and its 2-ulp x shift (#1630)
//   defect-clusters rotated:<mesh> union|difference [budget]  the mesh and its rotated, shifted copy (as export; #1047, 42327)
//   defect-clusters hub:<v>:box|sphere union|intersection|difference [budget]  the strata family hub (StrataFamilies.Hub; phase 2: v 16384 box)
//   defect-clusters repair:<mesh> [k]                      MeshRobustRepair (RoundingMaxPairTests k times the default) (SafeRounding on) on one model: the census of the stop state of
//                                                          each exact resolve's rounding (probe hook, branch claude/project-thread-89lj1d)
// The census (Brief 5, #2427): per cluster the patch P_3 (the defect triangles grown by 3 vertex rings plus every triangle whose box meets
// the defect box inflated by the drift limit), its share of the mesh, the headroom (limit - B(t)) over P_3, and the share of the
// intersecting pairs that are vertex-disjoint with |n_a . n_b| >= cos 15 deg (opposite sheets); a cluster qualifies for a patch fallback
// when the mesh is closed, the cluster has an intersecting pair, |P_3| <= 16384, share <= 0.35 and p10 headroom >= 0.25 limit.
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
        if (args.Length >= 1 && args[0].StartsWith("repair:"))
            return RunRepair(args[0].Substring(7), args.Length > 1 ? int.Parse(args[1]) : 1);
        if (args.Length < 2) {
            Console.Error.WriteLine("usage: defect-clusters fans:<slices>|rotated:<mesh>|hub:<v>:box|sphere union|intersection|difference [budget] | repair:<mesh>");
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
        } else if (args[0].StartsWith("hub:")) {
            string[] hp = args[0].Split(':');
            var pt = StrataFamilies.Hub(int.Parse(hp[1]), hp.Length > 2 ? hp[2] : "box");
            a = pt.A;
            b = pt.B;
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
        if (args.Length > 2)
            op.RoundingMaxPairTests = long.Parse(args[2]);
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
            ["witness_tests"] = r.WitnessTests, ["witness_hits"] = r.WitnessHits, ["witness_exits"] = r.WitnessExits, ["tie_exits"] = r.TieExits,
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
        Census(r, row);
        Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }

    // MeshRobustRepair on one model, SafeRounding on (the full-corpus run's setting); the census of every exact resolve's rounding at its stop,
    // taken by the probe hook before MeshRobustRepair's cleanups edit the mesh
    static int RunRepair(string path, int budgetFactor)
    {
        DMesh3 mesh = Program.Load(path);
        string id = System.IO.Path.GetFileNameWithoutExtension(path);
        if (mesh == null) {
            Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["kind"] = "clusters", ["input"] = "repair:" + id, ["verdict"] = "error", ["message"] = "load failed" }));
            return 0;
        }
        var rounds = new List<Dictionary<string, object>>();
        MeshRobustRepair.ResolveRoundingProbe = r => {
            var rr = new Dictionary<string, object> {
                ["stopped"] = r.EvaluationLimitReached ? (r.StoppedByPairTests ? "pair tests" : "evaluations") : "no",
                ["evaluations"] = r.Evaluations, ["pair_tests"] = r.PairTests,
                ["remaining_intersections"] = r.RemainingIntersections, ["remaining_degenerate"] = r.RemainingDegenerate,
                ["max_drift"] = r.MaxDrift, ["max_length"] = r.MaxLength, ["tris"] = r.Mesh.TriangleCount,
            };
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Census(r, rr);
            rr["census_ms"] = sw.ElapsedMilliseconds;
            rounds.Add(rr);
        };
        var repair = new MeshRobustRepair(new DMesh3(mesh)) { SafeRounding = true };
        repair.RoundingMaxPairTests *= budgetFactor;
        var tsw = System.Diagnostics.Stopwatch.StartNew();
        bool ok = repair.Apply();
        MeshRobustRepair.ResolveRoundingProbe = null;
        var row = new Dictionary<string, object> {
            ["kind"] = "clusters", ["verdict"] = "measured", ["input"] = "repair:" + id, ["op"] = "repair", ["tris_in"] = mesh.TriangleCount,
            ["apply"] = ok, ["path"] = repair.ResultPath.ToString(), ["exact_reason"] = repair.ExactResolveReason, ["total_ms"] = tsw.ElapsedMilliseconds,
            ["resolve_rounds"] = rounds, ["budget_factor"] = budgetFactor, ["max_pair_tests"] = repair.RoundingMaxPairTests,
            ["ms_exact_resolve"] = repair.PhaseMilliseconds.TryGetValue("exact.resolve", out long er) ? er : -1,
            ["not_clean"] = MeshRobustRepair.NotCleanReason(repair.Mesh, true),
        };
        Console.WriteLine(JsonSerializer.Serialize(row));
        return 0;
    }

    const int MaxPatchTriangles = 16384, GiantPatchTriangles = 20000;
    const double MaxPatchShare = 0.35, GiantPatchShare = 0.5, MinHeadroom = 0.25;

    // the census of the defects of r.Mesh at the rounding's stop (Brief 5): adds the summary and the largest clusters to row
    internal static void Census(MeshRoundingRepair r, Dictionary<string, object> row)
    {
        DMesh3 m = r.Mesh;
        // (the rounding's own lists at its stop: vertices at one position count as shared there, so a touch at a shared position is no pair;
        // MeshRepairMetrics.SelfIntersectionPairs counts those touches)
        List<Index2i> pairs = (r.ProbeRemainingPairs ?? new List<Index2i>()).Where(p => m.IsTriangle(p.a) && m.IsTriangle(p.b)).ToList();
        var defect = new HashSet<int>();
        foreach (var p in pairs) { defect.Add(p.a); defect.Add(p.b); }
        foreach (int t in r.ProbeRemainingBad ?? new List<int>())
            if (m.IsTriangle(t)) defect.Add(t);
        // (a vertex by its position: canonical ids as in the rounding)
        var canon = new Dictionary<Vector3d, int>();
        int Canon(int v) { Vector3d q = m.GetVertex(v); if (!canon.TryGetValue(q, out int c)) canon[q] = c = v; return c; }
        int boundaryEdges = m.BoundaryEdgeIndices().Count();
        bool closed = boundaryEdges == 0;
        int T = m.TriangleCount;
        // clusters with their members
        var parent = defect.ToDictionary(t => t, t => t);
        int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
        void Union(int x, int y) { x = Find(x); y = Find(y); if (x != y) parent[Math.Max(x, y)] = Math.Min(x, y); }
        foreach (var p in pairs) Union(p.a, p.b);
        var byVertex = new Dictionary<int, int>();
        foreach (int t in defect.OrderBy(t => t)) {
            Index3i tri = m.GetTriangle(t);
            foreach (int v in new[] { Canon(tri.a), Canon(tri.b), Canon(tri.c) }) {
                int other;
                if (byVertex.TryGetValue(v, out other)) Union(t, other); else byVertex[v] = t;
            }
        }
        var members = defect.GroupBy(Find).Select(g => g.OrderBy(t => t).ToList()).OrderByDescending(g => g.Count).ThenBy(g => g[0]).ToList();
        var pairsOf = new Dictionary<int, List<Index2i>>();
        foreach (var p in pairs) {
            int c = Find(p.a);
            if (!pairsOf.TryGetValue(c, out var l)) pairsOf[c] = l = new List<Index2i>();
            l.Add(p);
        }
        var tree = new DMeshAABBTree3(m, true);
        double cos15 = Math.Cos(15 * Math.PI / 180);
        var stats = new List<Dictionary<string, object>>();
        int qualifying = 0, qualifyingStrict = 0, withPairs = 0;
        long defectInGiant = 0;
        foreach (var cl in members) {
            int root = Find(cl[0]);
            pairsOf.TryGetValue(root, out var cp);
            int np = cp?.Count ?? 0;
            // the patch: 3 vertex rings around the defect triangles, then the spatial closure by the drift limit
            var patch = new HashSet<int>(cl);
            var frontier = new List<int>(cl);
            for (int ring = 0; ring < 3; ++ring) {
                var next = new List<int>();
                foreach (int t in frontier) {
                    Index3i tri = m.GetTriangle(t);
                    foreach (int v in new[] { tri.a, tri.b, tri.c })
                        foreach (int u in m.VtxTrianglesItr(v))
                            if (patch.Add(u)) next.Add(u);
                }
                frontier = next;
            }
            var box = AxisAlignedBox3d.Empty;
            double limit = 0;
            foreach (int t in cl) {
                box.Contain(m.GetTriBounds(t));
                Index3i tri = m.GetTriangle(t);
                double l = r.ProbeMaxLengthOf(tri.a);
                if (l > limit) limit = l;
            }
            if (!(limit > 0)) limit = r.MaxLength;
            box.Expand(limit);
            tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                NextBoxDF = (b, depth) => b.Intersects(box),
                NextTriangleF = t => { if (m.GetTriBounds(t).Intersects(box)) patch.Add(t); }
            });
            // the headroom over the patch
            var head = new List<double>();
            foreach (int t in patch) {
                double bt = r.ProbeTriangleBound(t);
                if (double.IsNaN(bt)) continue;
                Index3i tri = m.GetTriangle(t);
                double l = r.ProbeMaxLengthOf(tri.a);
                if (double.IsNaN(l)) l = r.MaxLength;
                head.Add((l - bt) / l);
            }
            head.Sort();
            // (the headroom over the defect triangles alone: the patch's p10 is mostly untouched triangles)
            var headD = new List<double>();
            foreach (int t in cl) {
                double bt = r.ProbeTriangleBound(t);
                if (double.IsNaN(bt)) continue;
                double l = r.ProbeMaxLengthOf(m.GetTriangle(t).a);
                if (double.IsNaN(l)) l = r.MaxLength;
                headD.Add((l - bt) / l);
            }
            headD.Sort();
            double dP10 = headD.Count > 0 ? headD[(int)(0.1 * (headD.Count - 1))] : double.NaN, dMed = headD.Count > 0 ? headD[headD.Count / 2] : double.NaN;
            double hMin = head.Count > 0 ? head[0] : double.NaN, hP10 = head.Count > 0 ? head[(int)(0.1 * (head.Count - 1))] : double.NaN;
            // opposite sheets: vertex-disjoint intersecting pairs with near-parallel normals
            int disjointParallel = 0;
            if (cp != null)
                foreach (var p in cp) {
                    Index3i ta0 = m.GetTriangle(p.a), tb0 = m.GetTriangle(p.b);
                    var ta = new Index3i(Canon(ta0.a), Canon(ta0.b), Canon(ta0.c));
                    var tb = new Index3i(Canon(tb0.a), Canon(tb0.b), Canon(tb0.c));
                    bool shares = ta.a == tb.a || ta.a == tb.b || ta.a == tb.c || ta.b == tb.a || ta.b == tb.b || ta.b == tb.c || ta.c == tb.a || ta.c == tb.b || ta.c == tb.c;
                    if (shares) continue;
                    Vector3d na = m.GetTriNormal(p.a), nb = m.GetTriNormal(p.b);
                    if (Math.Abs(na.Dot(nb)) >= cos15) disjointParallel++;
                }
            double share = T > 0 ? patch.Count / (double)T : 0;
            bool giant = patch.Count > GiantPatchTriangles || share > GiantPatchShare;
            if (giant) defectInGiant += cl.Count;
            bool q = closed && np > 0 && patch.Count <= MaxPatchTriangles && share <= MaxPatchShare && hP10 >= MinHeadroom;
            bool qStrict = q && dP10 >= MinHeadroom;
            if (np > 0) withPairs++;
            if (q) qualifying++;
            if (qStrict) qualifyingStrict++;
            if (stats.Count < 25 || np > 0 && stats.Count < 60)
                stats.Add(new Dictionary<string, object> {
                    ["defect_tris"] = cl.Count, ["pairs"] = np, ["patch_tris"] = patch.Count, ["share"] = share,
                    ["headroom_min"] = hMin, ["headroom_p10"] = hP10, ["opposite_share"] = np > 0 ? disjointParallel / (double)np : 0.0,
                    ["headroom_defect_p10"] = dP10, ["headroom_defect_median"] = dMed, ["giant"] = giant, ["qualifies"] = q, ["qualifies_defect_headroom"] = qStrict,
                });
        }
        row["census_closed"] = closed;
        row["census_boundary_edges"] = boundaryEdges;
        row["census_defect_triangles"] = defect.Count;
        row["census_intersecting_pairs"] = pairs.Count;
        row["census_clusters"] = members.Count;
        row["census_clusters_with_pairs"] = withPairs;
        row["census_qualifying_clusters"] = qualifying;
        row["census_qualifying_clusters_defect_headroom"] = qualifyingStrict;
        row["census_pair_cluster_sizes"] = members.Where(c => pairsOf.ContainsKey(Find(c[0]))).Select(c => c.Count).ToArray();
        row["census_giant_defect_share"] = defect.Count > 0 ? defectInGiant / (double)defect.Count : 0.0;
        row["census_cluster_list"] = stats;
    }
}
