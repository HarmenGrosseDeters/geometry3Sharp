using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

// The cheap features of the stratified boolean benchmark (docs/internal/design/BOOLEAN_BENCHMARK_STRATIFICATION.md): numbers computed before a
// run and without a boolean, per model and per placed pair, from which data/strata.py assigns the strata of the eight axes. Everything
// here is O(T log T) plus the box sweep (capped by MaxSweepTests box comparisons and MaxCandidatePairs candidates); no exact
// triangle-triangle test is made. Exact predicates are used only for coplanarity: Orient3d of a vertex against a triangle's plane, once
// per mesh edge (the coplanar patches) and up to three times per candidate pair.
//
//   model-features <out.csv> <mesh>...   one line per mesh (resumes: ids already in the file are skipped): id and the model features
//   pair-features <dir>                  the features of the placed pair <dir>/A.off, <dir>/B.off as one JSON line
static class Features
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;

    // the candidate pairs the sweep enumerates at most (a face-amplified pair can have very many); beyond it the counts are lower bounds
    internal const long MaxCandidatePairs = 50_000_000;
    // the box comparisons of the sweep at most (the candidates are a part of them; a long active list can make many more comparisons than
    // candidates); beyond it the counts are lower bounds and candidates_truncated is set
    internal const long MaxSweepTests = 500_000_000;
    // the cell of the cluster hash, relative to the diagonal of the box considered
    internal const double ClusterCell = 1e-5;
    // near-coincident: candidate triangles that are not exactly coplanar, with normals within this angle and planes this close (x diagonal)
    internal const double NearAngle = 1e-4, NearDistance = 1e-4;

    internal static readonly string[] ModelColumns = {
        "id", "tris", "verts", "components", "boundary_edges", "nonmanifold_edges", "reason", "diag", "center_over_diag",
        "full_mantissa", "edge_p01_over_diag", "aspect_p99", "min_angle_deg", "max_valence", "valence_p99", "largest_coplanar_patch",
        "max_cluster_cell" };

    // ---------------------------------------------------------------- per mesh

    internal sealed class MeshFeatures
    {
        public int Tris, Verts, Components, BoundaryEdges, NonManifoldEdges, MaxValence, ValenceP99, LargestCoplanarPatch, MaxClusterCell;
        public double Diag, CenterOverDiag, FullMantissa, EdgeP01OverDiag, AspectP99, MinAngleDeg;
        public string Reason = "";
        public int[] PatchOf = Array.Empty<int>();     // the coplanar patch of each triangle id (-1: not a triangle)
        public int[] PatchSize = Array.Empty<int>();
    }

    // the features of a whole mesh (the model table); the patches are kept for the pair features
    internal static MeshFeatures OfMesh(DMesh3 m, bool notClean = true)
    {
        var f = new MeshFeatures { Tris = m.TriangleCount, Verts = m.VertexCount };
        AxisAlignedBox3d box = m.CachedBounds;
        f.Diag = box.DiagonalLength;
        f.CenterOverDiag = f.Diag > 0 ? box.Center.Length / f.Diag : 0;
        var comps = new MeshConnectedComponents(m);
        comps.FindConnectedT();
        f.Components = comps.Count;
        foreach (int e in m.EdgeIndices()) {
            if (m.IsBoundaryEdge(e)) f.BoundaryEdges++;
        }
        f.NonManifoldEdges = NonManifoldEdges(m);
        f.Reason = notClean ? MeshRobustRepair.NotCleanReason(m) : "";
        // coordinates: the share of the coordinate values that a single precision value cannot hold ("full mantissa")
        long coords = 0, full = 0;
        foreach (Vector3d v in m.Vertices())
            for (int k = 0; k < 3; ++k) {
                coords++;
                if ((double)(float)v[k] != v[k]) full++;
            }
        f.FullMantissa = coords > 0 ? (double)full / coords : 0;
        // shape: edge lengths, aspect (longest edge over the smallest altitude), smallest angle
        var edges = new List<double>(m.EdgeCount);
        foreach (int e in m.EdgeIndices()) {
            Index2i ev = m.GetEdgeV(e);
            edges.Add(m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)));
        }
        edges.Sort();
        f.EdgeP01OverDiag = edges.Count > 0 && f.Diag > 0 ? Percentile(edges, 0.01) / f.Diag : 0;
        var aspects = new List<double>(m.TriangleCount);
        double minAngle = 180;
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            Vector3d p = m.GetVertex(tv.a), q = m.GetVertex(tv.b), s = m.GetVertex(tv.c);
            aspects.Add(Aspect(p, q, s));
            minAngle = Math.Min(minAngle, MinAngle(p, q, s));
        }
        aspects.Sort();
        f.AspectP99 = aspects.Count > 0 ? Percentile(aspects, 0.99) : 0;
        f.MinAngleDeg = m.TriangleCount > 0 ? minAngle : 0;
        var valences = new List<int>(m.VertexCount);
        foreach (int v in m.VertexIndices())
            valences.Add(m.GetVtxTriangleCount(v));
        valences.Sort();
        f.MaxValence = valences.Count > 0 ? valences[valences.Count - 1] : 0;
        f.ValenceP99 = valences.Count > 0 ? valences[Math.Min(valences.Count - 1, (int)(0.99 * valences.Count))] : 0;
        CoplanarPatches(m, out f.PatchOf, out f.PatchSize);
        f.LargestCoplanarPatch = f.PatchSize.Length > 0 ? f.PatchSize.Max() : 0;
        f.MaxClusterCell = MaxCell(m.Vertices(), box, f.Diag);
        return f;
    }

    internal static double Aspect(Vector3d a, Vector3d b, Vector3d c)
    {
        double l = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
        double area2 = (b - a).Cross(c - a).Length;        // twice the area
        if (!(area2 > 0)) return double.PositiveInfinity;
        return l * l / area2;                               // longest edge over the altitude onto it
    }

    internal static double MinAngle(Vector3d a, Vector3d b, Vector3d c)
    {
        double A = Vector3d.AngleD((b - a).Normalized, (c - a).Normalized);
        double B = Vector3d.AngleD((a - b).Normalized, (c - b).Normalized);
        double C = 180 - A - B;
        double r = Math.Min(A, Math.Min(B, C));
        return double.IsNaN(r) ? 0 : r;
    }

    // JSON has no infinity: the aspect of a degenerate triangle (infinite) is written as the largest double
    static double Finite(double x) => double.IsPositiveInfinity(x) || double.IsNaN(x) ? double.MaxValue : x;

    static double Percentile(List<double> sorted, double p) => sorted[Math.Min(sorted.Count - 1, (int)(p * sorted.Count))];

    static int NonManifoldEdges(DMesh3 m)
    {
        // DMesh3 keeps at most two triangles per edge; a mesh read as non-manifold has its extra triangles' edges duplicated as boundary
        // edges at the same positions: count the boundary edges whose position pair occurs more than once
        var seen = new Dictionary<(Vector3d, Vector3d), int>();
        foreach (int e in m.BoundaryEdgeIndices()) {
            Index2i ev = m.GetEdgeV(e);
            Vector3d p = m.GetVertex(ev.a), q = m.GetVertex(ev.b);
            var key = Less(p, q) ? (p, q) : (q, p);
            seen[key] = seen.TryGetValue(key, out int n) ? n + 1 : 1;
        }
        return seen.Values.Count(n => n > 1);
    }

    static bool Less(Vector3d p, Vector3d q) => p.x != q.x ? p.x < q.x : p.y != q.y ? p.y < q.y : p.z < q.z;

    // the coplanar patches: triangles joined across an edge when the far vertex of the neighbour is exactly on the plane (Orient3d == 0)
    static void CoplanarPatches(DMesh3 m, out int[] patchOf, out int[] patchSize)
    {
        int n = m.MaxTriangleID;
        var parent = new int[n];
        for (int t = 0; t < n; ++t) parent[t] = t;
        int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
        foreach (int e in m.EdgeIndices()) {
            Index2i et = m.GetEdgeT(e);
            if (et.b < 0) continue;
            Index3i ta = m.GetTriangle(et.a), tb = m.GetTriangle(et.b);
            int far = tb.a != ta.a && tb.a != ta.b && tb.a != ta.c ? tb.a : tb.b != ta.a && tb.b != ta.b && tb.b != ta.c ? tb.b : tb.c;
            if (ExactPredicates.Orient3d(m.GetVertex(ta.a), m.GetVertex(ta.b), m.GetVertex(ta.c), m.GetVertex(far)) == 0) {
                int ra = Find(et.a), rb = Find(et.b);
                if (ra != rb) parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
            }
        }
        patchOf = Enumerable.Repeat(-1, n).ToArray();
        var ids = new Dictionary<int, int>();
        var sizes = new List<int>();
        foreach (int t in m.TriangleIndices()) {
            int r = Find(t);
            if (!ids.TryGetValue(r, out int id)) { id = sizes.Count; ids[r] = id; sizes.Add(0); }
            patchOf[t] = id;
            sizes[id]++;
        }
        patchSize = sizes.ToArray();
    }

    // the most vertices in one cell of a grid of ClusterCell x diagonal (the micro-cluster feature), over the points inside box
    internal static int MaxCell(IEnumerable<Vector3d> points, AxisAlignedBox3d box, double diag)
    {
        double h = ClusterCell * diag;
        if (!(h > 0)) return 0;
        var cells = new Dictionary<(long, long, long), int>();
        int best = 0;
        foreach (Vector3d p in points) {
            if (!box.Contains(p)) continue;
            var c = ((long)Math.Floor((p.x - box.Min.x) / h), (long)Math.Floor((p.y - box.Min.y) / h), (long)Math.Floor((p.z - box.Min.z) / h));
            int k = cells.TryGetValue(c, out int n) ? n + 1 : 1;
            cells[c] = k;
            if (k > best) best = k;
        }
        return best;
    }

    static string Row(string id, MeshFeatures f)
    {
        string g(double x) => x.ToString("R", ci);
        return string.Join(",", new[] { id, f.Tris.ToString(ci), f.Verts.ToString(ci), f.Components.ToString(ci), f.BoundaryEdges.ToString(ci),
            f.NonManifoldEdges.ToString(ci), f.Reason.Replace(',', ';'), g(f.Diag), g(f.CenterOverDiag), g(f.FullMantissa), g(f.EdgeP01OverDiag),
            g(f.AspectP99), g(f.MinAngleDeg), f.MaxValence.ToString(ci), f.ValenceP99.ToString(ci), f.LargestCoplanarPatch.ToString(ci),
            f.MaxClusterCell.ToString(ci) });
    }

    public static int Model(string[] args)
    {
        string outPath = args[0];
        var done = new HashSet<string>();
        if (File.Exists(outPath))
            foreach (string line in File.ReadLines(outPath).Skip(1))
                done.Add(line.Split(',')[0]);
        else
            File.WriteAllText(outPath, string.Join(",", ModelColumns) + "\n");
        foreach (string path in args.Skip(1)) {
            string id = Path.GetFileNameWithoutExtension(path);
            if (done.Contains(id)) continue;
            DMesh3 m = null;
            string row;
            try {
                m = Program.Load(path);
                row = m == null ? null : Row(id, OfMesh(m));
            } catch (Exception ex) {        // (a mesh the features cannot measure is a row with its reason, the others go on)
                row = id + ",0,0,0,0,0," + ("features failed: " + ex.GetType().Name).Replace(',', ';') + new string(',', ModelColumns.Length - 7);
            }
            File.AppendAllText(outPath, (row ?? id + ",0,0,0,0,0,load failed" + new string(',', ModelColumns.Length - 7)) + "\n");
        }
        return 0;
    }

    // ---------------------------------------------------------------- per placed pair

    // the triangle boxes of a mesh that meet box (ids and boxes)
    static List<(int t, AxisAlignedBox3d b)> BoxesIn(DMesh3 m, AxisAlignedBox3d box)
    {
        var list = new List<(int, AxisAlignedBox3d)>();
        foreach (int t in m.TriangleIndices()) {
            AxisAlignedBox3d b = m.GetTriBounds(t);
            if (Closed(b, box)) list.Add((t, b));
        }
        return list;
    }

    internal sealed class PairFeatures : Dictionary<string, object> { }

    // the pair features of A and B as placed: the overlap box, the box candidates (sweep on x, closed boxes), their coplanarity, and
    // the per-model features restricted to the overlap box
    internal static PairFeatures OfPair(DMesh3 a, DMesh3 b)
    {
        var r = new PairFeatures();
        MeshFeatures fa = OfMesh(a), fb = OfMesh(b);
        AxisAlignedBox3d ba = a.CachedBounds, bb = b.CachedBounds;
        AxisAlignedBox3d union = ba; union.Contain(bb);
        double diag = union.DiagonalLength;
        r["tris_a"] = fa.Tris; r["tris_b"] = fb.Tris;
        r["size_ratio"] = Math.Max(fa.Tris, fb.Tris) / (double)Math.Max(1, Math.Min(fa.Tris, fb.Tris));
        r["reason_a"] = fa.Reason; r["reason_b"] = fb.Reason;
        r["components_a"] = fa.Components; r["components_b"] = fb.Components;
        r["center_over_diag"] = diag > 0 ? union.Center.Length / diag : 0;
        r["diag_ratio"] = Math.Max(fa.Diag, fb.Diag) / Math.Max(double.Epsilon, Math.Min(fa.Diag, fb.Diag));
        r["full_mantissa"] = Math.Max(fa.FullMantissa, fb.FullMantissa);
        r["edge_p01_over_diag"] = Math.Min(fa.EdgeP01OverDiag, fb.EdgeP01OverDiag);
        r["aspect_p99"] = Finite(Math.Max(fa.AspectP99, fb.AspectP99));
        r["min_angle_deg"] = Math.Min(fa.MinAngleDeg, fb.MinAngleDeg);
        // (closed boxes: a face contact has a flat overlap box, which counts; AxisAlignedBox3d.Intersects is open)
        bool overlaps = Closed(ba, bb);
        AxisAlignedBox3d o = overlaps ? new AxisAlignedBox3d(Math.Max(ba.Min.x, bb.Min.x), Math.Max(ba.Min.y, bb.Min.y), Math.Max(ba.Min.z, bb.Min.z),
            Math.Min(ba.Max.x, bb.Max.x), Math.Min(ba.Max.y, bb.Max.y), Math.Min(ba.Max.z, bb.Max.z)) : AxisAlignedBox3d.Empty;   // (Intersect returns Empty for a flat box)
        r["boxes_overlap"] = overlaps;
        r["box_contained"] = overlaps && (ba.Contains(bb) || bb.Contains(ba));
        var ta = overlaps ? BoxesIn(a, o) : new List<(int t, AxisAlignedBox3d b)>();
        var tb = overlaps ? BoxesIn(b, o) : new List<(int t, AxisAlignedBox3d b)>();
        r["overlap_fraction"] = (ta.Count + tb.Count) / (double)Math.Max(1, fa.Tris + fb.Tris);
        // the box candidates: sort both lists by min x, sweep
        long pairs = 0, coplanar = 0, near = 0, tests = 0;
        bool truncated = false;
        var perA = new Dictionary<int, int>(); var perB = new Dictionary<int, int>();
        if (ta.Count > 0 && tb.Count > 0) {
            var all = ta.Select(x => (x.t, x.b, side: 0)).Concat(tb.Select(x => (x.t, x.b, side: 1))).OrderBy(x => x.b.Min.x).ThenBy(x => x.side).ThenBy(x => x.t).ToList();
            var activeA = new List<(int t, AxisAlignedBox3d b)>(); var activeB = new List<(int t, AxisAlignedBox3d b)>();
            foreach (var x in all) {
                var other = x.side == 0 ? activeB : activeA;
                other.RemoveAll(y => y.b.Max.x < x.b.Min.x);
                foreach (var y in other) {
                    if (++tests > MaxSweepTests) { truncated = true; break; }
                    if (y.b.Max.y < x.b.Min.y || x.b.Max.y < y.b.Min.y || y.b.Max.z < x.b.Min.z || x.b.Max.z < y.b.Min.z) continue;
                    int tA = x.side == 0 ? x.t : y.t, tB = x.side == 0 ? y.t : x.t;
                    pairs++;
                    perA[tA] = perA.TryGetValue(tA, out int na) ? na + 1 : 1;
                    perB[tB] = perB.TryGetValue(tB, out int nb) ? nb + 1 : 1;
                    switch (Coplanarity(a, tA, b, tB, diag)) { case 2: coplanar++; break; case 1: near++; break; }
                    if (pairs >= MaxCandidatePairs) { truncated = true; break; }
                }
                if (truncated) break;
                (x.side == 0 ? activeA : activeB).Add((x.t, x.b));
            }
        }
        int maxPer = Math.Max(perA.Values.DefaultIfEmpty(0).Max(), perB.Values.DefaultIfEmpty(0).Max());
        r["candidate_pairs"] = pairs;
        r["candidates_truncated"] = truncated;
        r["candidates_per_tri_mean"] = (perA.Count + perB.Count) > 0 ? 2.0 * pairs / (perA.Count + perB.Count) : 0;
        r["candidates_per_tri_max"] = maxPer;
        // the p99 of the candidates per triangle, over the triangles with a candidate (owner 2026-12-09: face amplification on the p99, not the maximum)
        var per = perA.Values.Concat(perB.Values).OrderBy(x => x).ToList();
        r["candidates_per_tri_p99"] = per.Count > 0 ? per[Math.Min(per.Count - 1, (int)(0.99 * per.Count))] : 0;
        r["coplanar_pairs"] = coplanar;
        r["near_coincident_pairs"] = near;
        // restricted to the overlap box: valence, boundary and defect vertices, coplanar patches, the cluster cell
        r["max_valence_overlap"] = Math.Max(MaxValenceIn(a, o, overlaps), MaxValenceIn(b, o, overlaps));
        r["boundary_vertices_overlap"] = BoundaryVerticesIn(a, o, overlaps) + BoundaryVerticesIn(b, o, overlaps);
        r["boundary_edges"] = fa.BoundaryEdges + fb.BoundaryEdges;
        r["largest_coplanar_patch_overlap"] = Math.Max(PatchIn(a, fa, ta), PatchIn(b, fb, tb));
        r["max_cluster_cell_overlap"] = overlaps ? MaxCell(VerticesIn(a, o).Concat(VerticesIn(b, o)), o, diag) : 0;
        // the triangles whose boxes meet the overlap box, and their shape (owner 2026-12-09: slivers count inside the overlap only)
        r["overlap_tris"] = ta.Count + tb.Count;
        var aspects = new List<double>(ta.Count + tb.Count);
        double minAngle = 180;
        foreach (var (m, list) in new[] { (a, ta), (b, tb) })
            foreach (var (t, _) in list) {
                Index3i tv = m.GetTriangle(t);
                Vector3d p = m.GetVertex(tv.a), q = m.GetVertex(tv.b), w = m.GetVertex(tv.c);
                aspects.Add(Aspect(p, q, w));
                minAngle = Math.Min(minAngle, MinAngle(p, q, w));
            }
        aspects.Sort();
        r["aspect_p99_overlap"] = aspects.Count > 0 ? Finite(Percentile(aspects, 0.99)) : 0;
        r["min_angle_deg_overlap"] = aspects.Count > 0 ? minAngle : 180;
        return r;
    }

    // 2: B's triangle lies exactly in A's triangle's plane; 1: near-coincident (normals within NearAngle, B's vertices within
    // NearDistance x diag of A's plane, not exactly coplanar); 0: otherwise. A degenerate triangle is 0.
    static int Coplanarity(DMesh3 a, int tA, DMesh3 b, int tB, double diag)
    {
        Index3i x = a.GetTriangle(tA), y = b.GetTriangle(tB);
        Vector3d p = a.GetVertex(x.a), q = a.GetVertex(x.b), s = a.GetVertex(x.c);
        Vector3d u = b.GetVertex(y.a), v = b.GetVertex(y.b), w = b.GetVertex(y.c);
        if (ExactPredicates.Orient3d(p, q, s, u) == 0 && ExactPredicates.Orient3d(p, q, s, v) == 0 && ExactPredicates.Orient3d(p, q, s, w) == 0) {
            Vector3d n0 = (q - p).Cross(s - p);
            return n0.LengthSquared > 0 ? 2 : 0;
        }
        Vector3d na = (q - p).Cross(s - p), nb = (v - u).Cross(w - u);
        double la = na.Length, lb = nb.Length;
        if (!(la > 0 && lb > 0)) return 0;
        na /= la; nb /= lb;
        double sin = na.Cross(nb).Length;
        if (sin > NearAngle) return 0;
        double d = NearDistance * diag;
        return Math.Abs((u - p).Dot(na)) <= d && Math.Abs((v - p).Dot(na)) <= d && Math.Abs((w - p).Dot(na)) <= d ? 1 : 0;
    }

    // whether the closed boxes meet (touching counts)
    internal static bool Closed(AxisAlignedBox3d a, AxisAlignedBox3d b) =>
        a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;

    static IEnumerable<Vector3d> VerticesIn(DMesh3 m, AxisAlignedBox3d o) => m.Vertices().Where(o.Contains);

    static int MaxValenceIn(DMesh3 m, AxisAlignedBox3d o, bool overlaps)
    {
        if (!overlaps) return 0;
        int best = 0;
        foreach (int v in m.VertexIndices())
            if (o.Contains(m.GetVertex(v))) best = Math.Max(best, m.GetVtxTriangleCount(v));
        return best;
    }

    static int BoundaryVerticesIn(DMesh3 m, AxisAlignedBox3d o, bool overlaps)
    {
        if (!overlaps) return 0;
        var vs = new HashSet<int>();
        foreach (int e in m.BoundaryEdgeIndices()) {
            Index2i ev = m.GetEdgeV(e);
            if (o.Contains(m.GetVertex(ev.a))) vs.Add(ev.a);
            if (o.Contains(m.GetVertex(ev.b))) vs.Add(ev.b);
        }
        return vs.Count;
    }

    // the most triangles of one coplanar patch among the triangles whose boxes meet the overlap box
    static int PatchIn(DMesh3 m, MeshFeatures f, List<(int t, AxisAlignedBox3d b)> inside)
    {
        var count = new Dictionary<int, int>();
        int best = 0;
        foreach (var (t, _) in inside) {
            int p = f.PatchOf[t];
            int k = count.TryGetValue(p, out int n) ? n + 1 : 1;
            count[p] = k;
            if (k > best) best = k;
        }
        return best;
    }

    public static int Pair(string[] args)
    {
        DMesh3 a = Program.Load(Path.Combine(args[0], "A.off")), b = Program.Load(Path.Combine(args[0], "B.off"));
        if (a == null || b == null) {
            Console.WriteLine(JsonSerializer.Serialize(new Dictionary<string, object> { ["error"] = "load failed" }));
            return 0;
        }
        var sw = System.Diagnostics.Stopwatch.StartNew();
        PairFeatures f = OfPair(a, b);
        f["features_ms"] = sw.ElapsedMilliseconds;
        Console.WriteLine(JsonSerializer.Serialize(f));
        return 0;
    }
}
