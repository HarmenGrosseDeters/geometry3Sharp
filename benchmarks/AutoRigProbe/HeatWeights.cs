using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;

/// <summary>
/// Skin weights by heat (Baran and Popovic 2007, section 4): every point of the closed surface is warmed by the nearest bone it can see
/// through the inside, as strongly as the inverse square of the distance, and the heat spreads over the surface. Points that see
/// no bone get heat only from their neighbours.
/// The figure's own vertices then take the weights of the nearest place on the closed surface.
/// </summary>
public static class HeatWeights
{
    const int Trunk = 3, Head = 4; // hips, spine, chest; then neck (3) and head (4); then two arms and two legs of three bones each
    static int Limb(int bone) => bone < 5 ? 0 : 1 + (bone - 5) / 3;

    /// <summary>
    /// The nearest place of a bone. The trunk is as wide as hips and shoulders: its three bones share the flat area between those four
    /// joints, cut by height along the middle line. The middle line alone would leave the sides of a wide body to arms and legs.
    /// </summary>
    static void Nearest(MarkedRig rig, Vector3d p, Vector3d[] at, double[] far)
    {
        var bones = rig.Bones;
        for (int b = 0; b < bones.Length; b++) { at[b] = bones[b].NearestPoint(p); far[b] = at[b].Distance(p); }
        Vector3d lh = rig.Joints["LeftHip"], rh = rig.Joints["RightHip"], ls = rig.Joints["LeftShoulder"], rs = rig.Joints["RightShoulder"];
        var best = at[0]; double d = double.MaxValue;
        foreach (var t in new[] { new Triangle3d(lh, rh, rs), new Triangle3d(lh, rs, ls) }) {
            var dist = new DistPoint3Triangle3(p, t);
            double x = dist.GetSquared();
            if (x < d) { d = x; best = dist.TriangleClosest; }
        }
        double along = (best - bones[0].P0).Dot((bones[Trunk - 1].P1 - bones[0].P0).Normalized), end = 0;
        for (int b = 0; b < Trunk; b++) {
            end += bones[b].P0.Distance(bones[b].P1);
            if (along <= end || b == Trunk - 1) { if (Math.Sqrt(d) < far[b]) { far[b] = Math.Sqrt(d); at[b] = best; } break; }
        }
    }

    /// <summary>A limb clearly farther away than the nearest one loses its share: inner thighs, a hand beside the leg.</summary>
    static void Fade(double[] far, double[] w)
    {
        var limb = new double[5];
        for (int l = 1; l < 5; l++) limb[l] = Enumerable.Range(5 + 3 * (l - 1), 3).Min(b => far[b]);
        double first = limb.Skip(1).Min();
        for (int b = 5; b < w.Length; b++) w[b] *= Math.Min(1, Math.Max(0, (first / Math.Max(limb[Limb(b)], 1e-300) - 0.6) / 0.4));
    }

    /// <returns>[bone][vertex id of body], each vertex sums to 1</returns>
    public static double[][] OnBody(DMesh3 body, DMeshAABBTree3 tree, MarkedRig rig)
    {
        int n = body.MaxVertexID, m = rig.Bones.Length;
        double size = body.CachedBounds.MaxDim;
        var near = new double[n];
        var share = new double[n][];
        Parallel.For(0, n, (int v) => {
            if (!body.IsVertex(v)) return;
            var p = body.GetVertex(v);
            var inside = p - (Vector3d)body.GetVertexNormal(v) * (1e-4 * size);
            near[v] = double.MaxValue;
            var far = new double[m]; var at = new Vector3d[m];
            Nearest(rig, p, at, far);
            foreach (int b in Enumerable.Range(0, m).OrderBy(b => far[b])) {
                if (0.9 * far[b] >= near[v]) break;
                var way = at[b] - inside;
                double length = way.Normalize();
                if (length > 0 && tree.FindNearestHitTriangle(new Ray3d(inside, way), length) != DMesh3.InvalidID) continue;
                // bones at nearly the same distance warm the point together
                near[v] = Math.Min(near[v], far[b]);
                (share[v] ??= new double[m])[b] = far[b] > 0 ? (near[v] / far[b] - 0.9) / 0.1 : 1;
            }
            if (share[v] != null) { double sum = share[v].Sum(); for (int b = 0; b < m; b++) share[v][b] /= sum; }
        });

        var solver = new SparseCholesky(n);
        var diagonal = new double[n]; var area = new double[n]; var heat = new double[n];
        var edges = new Dictionary<Index2i, double>();
        foreach (int t in body.TriangleIndices()) {
            var tri = body.GetTriangle(t);
            double third = body.GetTriArea(t) / 3;
            for (int k = 0; k < 3; k++) {
                int i = tri[k], j = tri[(k + 1) % 3], o = tri[(k + 2) % 3];
                area[i] += third;
                Vector3d a = body.GetVertex(i) - body.GetVertex(o), b = body.GetVertex(j) - body.GetVertex(o);
                var key = new Index2i(Math.Min(i, j), Math.Max(i, j));
                edges.TryGetValue(key, out double w);
                edges[key] = w + 0.5 * a.Dot(b) / Math.Max(1e-300, a.Cross(b).Length);
            }
        }
        foreach (var e in edges) {
            double k = Math.Max(1e-6, e.Value); // a negative weight would let a bone push
            solver.Add(e.Key.a, e.Key.b, -k);
            diagonal[e.Key.a] += k; diagonal[e.Key.b] += k;
        }
        var parts = new MeshConnectedComponents(body);
        parts.FindConnectedT();
        var cold = new HashSet<int>();
        var warmParts = new List<int[]>(); var coldParts = new List<int[]>();
        foreach (var part in parts.Components) {
            var vs = new HashSet<int>(part.Indices.SelectMany(t => { var x = body.GetTriangle(t); return new[] { x.a, x.b, x.c }; }));
            if (vs.All(v => share[v] == null)) { cold.UnionWith(vs); coldParts.Add(vs.ToArray()); } else warmParts.Add(part.Indices);
        }
        for (int v = 0; v < n; v++) {
            if (body.IsVertex(v) && share[v] != null) heat[v] = area[v] / Math.Pow(Math.Max(near[v], 0.005 * size), 2);
            solver.Add(v, v, body.IsVertex(v) ? diagonal[v] + (cold.Contains(v) ? 1 : heat[v]) : 1);
        }
        if (!solver.Factorize()) throw new InvalidOperationException("heat weights: " + solver.Error);
        var result = new double[m][];
        for (int b = 0; b < m; b++) {
            var rhs = new double[n];
            for (int v = 0; v < n; v++) if (share[v] != null) rhs[v] = heat[v] * share[v][b];
            solver.Solve(rhs, result[b] = new double[n]);
        }
        Hang(body, coldParts, warmParts, result);
        for (int v = 0; v < n; v++) {
            double sum = 0;
            for (int b = 0; b < m; b++) sum += result[b][v] = Math.Max(0, result[b][v]);
            for (int b = 0; b < m && sum > 0; b++) result[b][v] /= sum;
        }
        return result;
    }

    /// <summary>Parts that see no bone follow rigidly the place where they come nearest to a part that has weights, the smallest gap first.</summary>
    static void Hang(DMesh3 body, List<int[]> cold, List<int[]> warm, double[][] weights)
    {
        if (cold.Count == 0) return;
        var gap = cold.Select(_ => double.MaxValue).ToArray();
        var from = new int[cold.Count];
        void Offer(DMesh3 part, Func<int, int> name) {
            var tree = new DMeshAABBTree3(part, true);
            Parallel.For(0, cold.Count, (int c) => {
                if (cold[c] == null) return;
                foreach (int v in cold[c]) {
                    int t = tree.FindNearestTriangle(body.GetVertex(v), out double d, gap[c]);
                    if (t != DMesh3.InvalidID && d < gap[c] * gap[c]) { gap[c] = Math.Sqrt(d); from[c] = name(part.GetTriangle(t).a); }
                }
            });
        }
        var all = new DSubmesh3(body, warm.SelectMany(t => t));
        Offer(all.SubMesh, all.MapVertexToBaseMesh);
        for (int step = 0; step < cold.Count; step++) {
            int c = Enumerable.Range(0, cold.Count).Where(i => cold[i] != null).OrderBy(i => gap[i]).First();
            var part = cold[c]; cold[c] = null;
            foreach (int v in part) for (int b = 0; b < weights.Length; b++) weights[b][v] = weights[b][from[c]];
            var triangles = new HashSet<int>(part.SelectMany(v => body.VtxTrianglesItr(v)));
            var sub = new DSubmesh3(body, triangles);
            Offer(sub.SubMesh, sub.MapVertexToBaseMesh);
        }
    }

    /// <summary>
    /// The limbs whose bones run through the inside of each separate piece of the figure; a piece without any is not listed. A robe
    /// follows the legs in it and not the hand beside it, a hand not the hip it hangs against.
    /// </summary>
    static Dictionary<int, bool[]> Through(DMesh3 figure, Func<int, int> piece, MarkedRig rig)
    {
        var parts = figure.TriangleIndices().GroupBy(t => piece(figure.GetTriangle(t).a)).ToDictionary(g => g.Key, g => g.ToArray());
        var result = new Dictionary<int, bool[]>();
        foreach (var part in parts) {
            var tree = new DMeshAABBTree3(new DSubmesh3(figure, part.Value).SubMesh, true);
            var box = tree.Bounds;
            var limb = new bool[5]; limb[0] = true;
            for (int b = 5; b < 17; b++) for (int k = 1; k < 8 && !limb[Limb(b)]; k++) {
                var p = Vector3d.Lerp(rig.Bones[b].P0, rig.Bones[b].P1, k / 8.0);
                if (box.Contains(p) && tree.FastWindingNumber(p) > 0.5) limb[Limb(b)] = true;
            }
            if (limb.Skip(1).Any(x => x)) result[part.Key] = limb;
        }
        return result;
    }

    /// <summary>
    /// No vertex follows two limbs. The nearest limb wins: heat leaks where two limbs touch. What it shares with the others goes to the trunk where the trunk pulls too (the
    /// crotch: both thighs fade out towards the middle), and to the nearest limb where it does not (feet that touch).
    /// </summary>
    static void OneLimb(double[] w, double[] far)
    {
        var limb = new double[5];
        for (int b = 0; b < w.Length; b++) limb[Limb(b)] += w[b];
        int first = Enumerable.Range(1, 4).OrderByDescending(l => limb[l] / Math.Pow(Enumerable.Range(5 + 3 * (l - 1), 3).Min(b => far[b]) + 1e-300, 2)).First();
        double others = limb.Skip(1).Sum() - limb[first], trunk = limb[0], all = trunk + limb[first] + others;
        if (others <= 0) return;
        double middle = Math.Min(1, trunk / (0.2 * all));
        double up = Math.Max(0, limb[first] + others - 2 * middle * others) / limb[first];
        for (int b = 5; b < w.Length; b++) w[b] = Limb(b) == first ? w[b] * up : 0;
        if (trunk > 0) for (int b = 0; b < 5; b++) w[b] *= (all - up * limb[first]) / trunk;
    }

    /// <summary>
    /// The four strongest bones of every vertex of the figure as given: [vertex][bone], sum 1. A separate piece that reaches the head but
    /// no forearm or shin (long hair, a hood, a helmet) gets no limb bones, although it may lie on the shoulders. One that reaches a
    /// single forearm or shin, but neither the head nor the middle (an arm stuck into the body), gets no trunk bones.
    /// </summary>
    public static double[][] Carry(DMesh3 body, DMeshAABBTree3 tree, double[][] weights, DMesh3 figure, MarkedRig rig)
    {
        double h = figure.CachedBounds.Depth;
        // corners split at texture seams belong to one piece
        var parent = Enumerable.Range(0, figure.MaxVertexID).ToArray();
        int Find(int x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
        var place = new Dictionary<Vector3d, int>();
        foreach (int v in figure.VertexIndices()) { var p = figure.GetVertex(v); if (place.TryGetValue(p, out int u)) parent[Find(v)] = Find(u); else place[p] = v; }
        foreach (int t in figure.TriangleIndices()) { var x = figure.GetTriangle(t); parent[Find(x.b)] = Find(x.a); parent[Find(x.c)] = Find(x.a); }
        var head = new HashSet<int>(); var limbs = new Dictionary<int, HashSet<int>>(); var middle = new HashSet<int>();
        double cx = rig.Joints["NeckBase"].x; var side = new Dictionary<int, int>();
        var at = new Vector3d[17]; var far = new double[17];
        foreach (int v in figure.VertexIndices()) {
            Nearest(rig, figure.GetVertex(v), at, far);
            if (far[Head] <= far.Min()) head.Add(Find(v));
            for (int b = 6; b < 17; b += 3) if (Math.Min(far[b], far[b + 1]) < 0.05 * h) { if (!limbs.TryGetValue(Find(v), out var l)) limbs[Find(v)] = l = new HashSet<int>(); l.Add(b); }
            int s = Math.Sign(figure.GetVertex(v).x - cx);
            if (side.TryGetValue(Find(v), out int other) && s != other) middle.Add(Find(v)); else side[Find(v)] = s;
        }
        var through = Through(figure, Find, rig);
        var loose = new bool[figure.MaxVertexID]; var limbOnly = new int[figure.MaxVertexID];
        foreach (int v in figure.VertexIndices()) {
            int piece = Find(v);
            limbs.TryGetValue(piece, out var l);
            loose[v] = head.Contains(piece) && l == null;
            if (l != null && l.Count == 1 && !head.Contains(piece) && !middle.Contains(piece)) limbOnly[v] = Limb(l.First());
        }

        var result = new double[figure.MaxVertexID][];
        Parallel.For(0, result.Length, (int v) => {
            if (!figure.IsVertex(v)) return;
            var p = figure.GetVertex(v);
            int t = tree.FindNearestTriangle(p);
            var bary = MeshQueries.TriangleDistance(body, t, p).TriangleBaryCoords;
            var tri = body.GetTriangle(t);
            var w = weights.Select(b => bary.x * b[tri.a] + bary.y * b[tri.b] + bary.z * b[tri.c]).ToArray();
            if (loose[v]) { for (int b = 5; b < w.Length; b++) w[b] = 0; if (w.Sum() < 1e-6) w[Head] = 1; }
            if (through.TryGetValue(Find(v), out var own)) { var all = w.ToArray(); for (int b = 5; b < w.Length; b++) if (!own[Limb(b)]) w[b] = 0; if (w.Sum() < 1e-6) w = all; }
            var near = new Vector3d[17]; var d = new double[17];
            Nearest(rig, p, near, d);
            if (limbOnly[v] > 0) {
                for (int b = 0; b < w.Length; b++) if (Limb(b) != limbOnly[v]) w[b] = 0;
                if (w.Sum() < 0.01) w[Enumerable.Range(5, 12).Where(b => Limb(b) == limbOnly[v]).OrderBy(b => d[b]).First()] = 1;
            } else { var kept = w.ToArray(); Fade(d, w); if (w.Sum() < 1e-6) w = kept; }
            OneLimb(w, d);
            double fourth = w.OrderByDescending(x => x).ElementAt(3), sum = 0;
            for (int b = 0; b < w.Length; b++) { if (w[b] < fourth) w[b] = 0; sum += w[b]; }
            for (int b = 0; b < w.Length; b++) w[b] /= sum;
            result[v] = w;
        });
        return result;
    }
}
