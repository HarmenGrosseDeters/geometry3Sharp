using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace TetEnvelopeMesher
{
    /// <summary>
    /// Puts the triangles of a surface into a tet mesh whose vertices include the surface's vertices (Hu et al., "Fast Tetrahedral Meshing in the Wild",
    /// arXiv 1908.03581, section 3.4). Different from the paper: there is no table of subdivisions. The edges that the plane of a triangle cuts, in the tets the
    /// triangle passes THROUGH (touching does not count, figure 6), are split one after the other in one order for the whole mesh. A split edge gives two edges that end on
    /// the plane, and every new edge has an end on the plane, so afterwards no tet has corners on both sides, and the mesh stays conforming whatever is cut.
    /// Vertices closer than Delta to the plane count as on it; they are not moved.
    /// </summary>
    sealed class SurfaceInserter
    {
        readonly TetComplex M; readonly DMesh3 S; readonly int[] sv;      // surface vertex -> mesh vertex
        public double Delta, MinVol6; public Action<string> Log;
        int refusedAt; public int Moved, Inserted, Refused, Degenerate, EdgeSplits, RimSplits;
        public List<int> NeverInserted = new List<int>(); public int MaxTets = int.MaxValue;

        // sets of triangles that cover a face: 0 is the empty set
        public readonly List<int[]> TagSets = new List<int[]> { new int[0] };
        readonly Dictionary<(int, int), int> tagUnion = new Dictionary<(int, int), int>();
        int with(int set, int tri)
        {
            int[] s = TagSets[set];
            if (Array.IndexOf(s, tri) >= 0) return set;
            if (tagUnion.TryGetValue((set, tri), out int r)) return r;
            var n = new int[s.Length + 1]; Array.Copy(s, n, s.Length); n[s.Length] = tri;
            TagSets.Add(n); return tagUnion[(set, tri)] = TagSets.Count - 1;
        }

        public SurfaceInserter(TetComplex mesh, DMesh3 surface, int[] surfaceToMesh) { M = mesh; S = surface; sv = surfaceToMesh; }

        // the triangle being inserted
        int ia, ib, ic; Vector3d A, B, C, N; int drop; Vector2d a2, b2, c2;
        int[] sideStamp = new int[1024], side = new int[1024], seen = new int[1024]; int stamp;
        int Side(int v)
        {
            if (v >= sideStamp.Length) { Array.Resize(ref sideStamp, M.P.Length); Array.Resize(ref side, M.P.Length); }
            if (sideStamp[v] == stamp) return side[v];
            int s = v == ia || v == ib || v == ic ? 0 : ExactPredicates.Orient3d(A, B, C, M.P[v]);
            sideStamp[v] = stamp; return side[v] = s > 0 ? 1 : s < 0 ? -1 : 0;
        }
        bool visit(int t) { if (t >= seen.Length) Array.Resize(ref seen, 2 * Math.Max(t + 1, seen.Length)); if (seen[t] == visitStamp) return false; seen[t] = visitStamp; return true; }
        int visitStamp;
        Vector2d flat(in Vector3d p) => drop == 0 ? new Vector2d(p.y, p.z) : drop == 1 ? new Vector2d(p.z, p.x) : new Vector2d(p.x, p.y);
        Vector3d cut(int p, int q)
        {
            if (p > q) (p, q) = (q, p);
            double dp = N.Dot(M.P[p] - A), dq = N.Dot(M.P[q] - A), s = dp - dq != 0 ? dp / (dp - dq) : 0.5;
            return M.P[p] + Math.Clamp(s, 0.0, 1.0) * (M.P[q] - M.P[p]);
        }

        // do the convex hull of pts[0..n) and the triangle have an area in common (not only a point or a piece of an edge)? Separating axes in the projection
        readonly Vector2d[] pts = new Vector2d[8];
        const double Touch = 1e-12;
        bool overlaps(int n)
        {
            if (n < 3) return false;
            if (separates(b2 - a2, n) || separates(c2 - b2, n) || separates(a2 - c2, n)) return false;
            for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) if (separates(pts[j] - pts[i], n)) return false;
            return true;
        }
        bool separates(Vector2d e, int n)
        {
            double l = e.Length; if (!(l > 0)) return false;
            double x = -e.y / l, y = e.x / l;
            double u = x * a2.x + y * a2.y, v = x * b2.x + y * b2.y, w = x * c2.x + y * c2.y, tmin = Math.Min(u, Math.Min(v, w)), tmax = Math.Max(u, Math.Max(v, w));
            double pmin = double.MaxValue, pmax = double.MinValue;
            for (int i = 0; i < n; ++i) { double s = x * pts[i].x + y * pts[i].y; pmin = Math.Min(pmin, s); pmax = Math.Max(pmax, s); }
            return pmax <= tmin + Touch || tmax <= pmin + Touch;
        }

        // 1: the triangle passes through the tet; 2: it covers part of a face that lies in the plane; 0 neither
        int relation(int t)
        {
            int o = 4 * t, np = 0, nm = 0, n = 0;
            for (int i = 0; i < 4; ++i) { int s = Side(M.V[o + i]); if (s > 0) np++; else if (s < 0) nm++; else pts[n++] = flat(M.P[M.V[o + i]]); }
            if (np > 0 && nm > 0) {
                for (int e = 0; e < 6; ++e) { int p = M.V[o + TetComplex.E[2 * e]], q = M.V[o + TetComplex.E[2 * e + 1]]; if (Side(p) * Side(q) < 0) pts[n++] = flat(cut(p, q)); }
                return overlaps(n) ? 1 : 0;
            }
            return n >= 3 && overlaps(n) ? 2 : 0;
        }

        readonly List<int> through = new List<int>(), flush = new List<int>(); readonly Queue<int> queue = new Queue<int>();
        void collect()
        {
            through.Clear(); flush.Clear(); queue.Clear(); visitStamp++;
            foreach (int t in M.VT[ia].Span) if (visit(t)) queue.Enqueue(t);
            foreach (int t in M.VT[ib].Span) if (visit(t)) queue.Enqueue(t);
            foreach (int t in M.VT[ic].Span) if (visit(t)) queue.Enqueue(t);
            while (queue.Count > 0) {
                int t = queue.Dequeue(), r = relation(t);
                if (r == 0) continue;
                (r == 1 ? through : flush).Add(t);
                for (int i = 0; i < 4; ++i) {
                    int nb = M.Neighbour(t, i); if (nb >= 0 && visit(nb)) queue.Enqueue(nb);
                    int v = M.V[4 * t + i];
                    if (Side(v) == 0) foreach (int s in M.VT[v].Span) if (visit(s)) queue.Enqueue(s);
                }
            }
        }

        public bool Insert(int tri)
        {
            Index3i st = S.GetTriangle(tri);
            ia = sv[st.a]; ib = sv[st.b]; ic = sv[st.c]; A = M.P[ia]; B = M.P[ib]; C = M.P[ic];
            N = (B - A).Cross(C - A); double l = N.Length;
            // (a triangle thinner than what counts as touching covers nothing)
            double longest = Math.Max(A.Distance(B), Math.Max(B.Distance(C), C.Distance(A)));
            if (!(l > 4 * Touch * longest)) { Degenerate++; return true; }
            N /= l;
            double ax = Math.Abs(N.x), ay = Math.Abs(N.y), az = Math.Abs(N.z);
            drop = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
            a2 = flat(A); b2 = flat(B); c2 = flat(C);
            stamp++;
            for (;;) {
                collect();
                bool changed = false;
                foreach (var list in new[] { through, flush }) foreach (int t in list) for (int i = 0; i < 4; ++i) {
                    int v = M.V[4 * t + i];
                    if (Side(v) != 0 && Math.Abs(N.Dot(M.P[v] - A)) < Delta) { side[v] = 0; changed = true; }
                }
                if (!changed) break;
            }
            // the edges to split, longest first
            var edges = new Dictionary<(int, int), double>();
            foreach (int t in through) for (int e = 0; e < 6; ++e) {
                int p = M.V[4 * t + TetComplex.E[2 * e]], q = M.V[4 * t + TetComplex.E[2 * e + 1]];
                if (Side(p) * Side(q) < 0) { if (p > q) (p, q) = (q, p); edges[(p, q)] = M.P[p].DistanceSquared(M.P[q]); }
            }
            var order = edges.Select(e => (p: e.Key.Item1, q: e.Key.Item2, len: e.Value)).OrderByDescending(e => e.len).ThenBy(e => e.p).ThenBy(e => e.q).ToList();
            var splits = order.Select(e => (e.p, e.q, cut(e.p, e.q))).ToList();
            var touched = new HashSet<int>(through); touched.UnionWith(flush);
            List<int> made = Split(splits, out int firstNew);
            if (made == null) { splits.Reverse(); made = Split(splits, out firstNew); }
            // a tet that is flat up to rounding (points on one face of the surface) can turn over by the rounding of the new points: the cuts through it are moved along their edges,
            // by less than half of Delta off the plane, until the rounding is kind
            for (int k = 0; made == null && k < 60; ++k) {
                for (int i = 0; i < splits.Count; ++i) {
                    var (p, q, at) = splits[i]; if (!M.Has(refusedAt, p) || !M.Has(refusedAt, q)) continue;
                    double slope = Math.Abs(N.Dot(M.P[q] - M.P[p])), part = (((k * 7919L + i) * 2654435761L) & 0xffff) / 65536.0 - 0.5;
                    Vector3d moved = cut(p, q) + (part * Delta / slope) * (M.P[q] - M.P[p]);
                    if (slope > 2 * Delta) splits[i] = (p, q, moved);
                }
                made = Split(splits, out firstNew); if (made != null) Moved++;
            }
            if (made == null) return false;
            EdgeSplits += splits.Count;
            for (int v = firstNew; v < M.NV; ++v) { if (v >= sideStamp.Length) { Array.Resize(ref sideStamp, M.P.Length); Array.Resize(ref side, M.P.Length); } sideStamp[v] = stamp; side[v] = 0; }
            // the faces that now cover the triangle
            foreach (int t in made.Concat(flush)) {
                if (!M.Alive(t)) continue;
                for (int f = 0; f < 4; ++f) {
                    int a = M.V[4 * t + TetComplex.F[3 * f]], b = M.V[4 * t + TetComplex.F[3 * f + 1]], c = M.V[4 * t + TetComplex.F[3 * f + 2]];
                    if (Side(a) != 0 || Side(b) != 0 || Side(c) != 0) continue;
                    pts[0] = flat(M.P[a]); pts[1] = flat(M.P[b]); pts[2] = flat(M.P[c]);
                    if (!overlaps(3)) continue;
                    int tag = with(M.Tag[4 * t + f], tri), nb = M.Neighbour(t, f);
                    M.Tag[4 * t + f] = tag;
                    if (nb >= 0) M.Tag[4 * nb + M.FaceIndex(nb, a, b, c)] = tag;
                }
            }
            return true;
        }

        /// <summary>
        /// splits the edges (p, q) at the given points, in this order, in all tets around them. Null and nothing changed if a new tet would not be positive.
        /// The new tets are returned; the new vertices are firstNew, firstNew + 1, ...
        /// </summary>
        public List<int> Split(List<(int p, int q, Vector3d at)> splits, out int firstNew)
        {
            firstNew = M.NV;
            var affected = new List<int>(); visitStamp++;
            var rank = new Dictionary<(int, int), int>();
            for (int i = 0; i < splits.Count; ++i) {
                var (p, q, at) = splits[i]; rank[p < q ? (p, q) : (q, p)] = i;
                foreach (int t in M.VT[p].Span) if (M.Has(t, q) && visit(t)) affected.Add(t);
            }
            Vector3d pos(int v) => v < M.NV ? M.P[v] : splits[v - M.NV].at;
            var result = new List<(int[] v, int[] tag, byte label, int parent)>();
            var mine = new List<int>(); var parts = new List<(int[] v, int[] tag)>(); var next = new List<(int[] v, int[] tag)>();
            foreach (int t in affected) {
                mine.Clear();
                for (int e = 0; e < 6; ++e) { int p = M.V[4 * t + TetComplex.E[2 * e]], q = M.V[4 * t + TetComplex.E[2 * e + 1]]; if (rank.TryGetValue(p < q ? (p, q) : (q, p), out int r)) mine.Add(r); }
                mine.Sort(); parts.Clear();
                parts.Add((new[] { M.V[4 * t], M.V[4 * t + 1], M.V[4 * t + 2], M.V[4 * t + 3] }, new[] { M.Tag[4 * t], M.Tag[4 * t + 1], M.Tag[4 * t + 2], M.Tag[4 * t + 3] }));
                foreach (int r in mine) {
                    var (p, q, _) = splits[r]; int m = M.NV + r; next.Clear();
                    foreach (var part in parts) {
                        int i = Array.IndexOf(part.v, p), j = Array.IndexOf(part.v, q);
                        if (i < 0 || j < 0) { next.Add(part); continue; }
                        // the half at q: p becomes m; its face opposite q is new. The half at p: q becomes m; its face opposite p is new
                        var v0 = (int[])part.v.Clone(); v0[i] = m; var t0 = (int[])part.tag.Clone(); t0[j] = 0;
                        var v1 = (int[])part.v.Clone(); v1[j] = m; var t1 = (int[])part.tag.Clone(); t1[i] = 0;
                        next.Add((v0, t0)); next.Add((v1, t1));
                    }
                    (parts, next) = (next, parts);
                }
                foreach (var part in parts) {
                    Vector3d a = pos(part.v[0]), b = pos(part.v[1]), c = pos(part.v[2]), d = pos(part.v[3]);
                    int o3 = ExactPredicates.Orient3d(a, b, c, d);
                    if (o3 <= 0 || !(TetComplex.Vol6(a, b, c, d) > MinVol6)) { Log?.Invoke($"    split refused: orientation {o3}, 6 volume {TetComplex.Vol6(a, b, c, d):G3} of {M.Vol6(t):G3}, corners {string.Join(" ", part.v)} of {M.V[4 * t]} {M.V[4 * t + 1]} {M.V[4 * t + 2]} {M.V[4 * t + 3]}, edges {a.Distance(b):G3} {a.Distance(c):G3} {a.Distance(d):G3} {b.Distance(c):G3} {b.Distance(d):G3} {c.Distance(d):G3}"); refusedAt = t; return null; }
                    result.Add((part.v, part.tag, M.Label[t], M.Parent[t]));
                }
            }
            foreach (var (p, q, at) in splits) M.AddVertex(at, on_hull(p, q));
            foreach (int t in affected) M.RemoveTet(t);
            var made = new List<int>(result.Count);
            foreach (var (v, tag, label, parent) in result) made.Add(M.AddTet(v[0], v[1], v[2], v[3], label, tag[0], tag[1], tag[2], tag[3], parent));
            return made;
        }
        bool on_hull(int p, int q)
        {
            if (!M.Hull[p] || !M.Hull[q]) return false;
            foreach (int t in M.VT[p].Span) {
                if (!M.Has(t, q)) continue;
                int i = M.IndexOf(t, p), j = M.IndexOf(t, q);
                for (int f = 0; f < 4; ++f) if (f != i && f != j && M.Neighbour(t, f) < 0) return true;
            }
            return false;
        }

        IEnumerable<int> All() { for (int t = 0; t < M.NT; ++t) if (M.Alive(t)) yield return t; }
        /// <summary> all triangles, in the given order; what is refused is tried once more at the end </summary>
        public void InsertAll(IEnumerable<int> order)
        {
            var again = new List<int>();
            foreach (int t in order) {
                if (M.Count > MaxTets) throw new EnvelopeMesher.TooManyTets("the surface was inserted");
                if (Insert(t)) Inserted++; else { Refused++; again.Add(t); continue; }
                if (Log != null) { double cv = CoverProbe.Covered(M, TagSets, t, A, B, C, All(), out int nf); if (Math.Abs(cv - 1) > 1e-6) Log($"    after its insertion triangle {t} is covered {cv:F6} by {nf} faces"); }
            }
            if (Log != null) foreach (int t in S.TriangleIndices()) {
                Index3i st = S.GetTriangle(t); double cv = CoverProbe.Covered(M, TagSets, t, M.P[sv[st.a]], M.P[sv[st.b]], M.P[sv[st.c]], All(), out int nf); if (Math.Abs(cv - 1) > 1e-6) Log($"    in the end triangle {t} is covered {cv:F6} by {nf} faces");
            }
            MinVol6 = 0;        // (the bound only keeps later insertions easy; the exact test decides what is valid)
            foreach (int t in again) if (Insert(t)) Inserted++; else NeverInserted.Add(t);
        }

        /// <summary>
        /// splits the covering faces along the rims of an open surface (paper, section 3.4.3): an edge used by one triangle, or only by triangles on one side of it in one plane.
        /// At every other edge the plane of the next triangle has cut the faces
        /// </summary>
        public void InsertRims()
        {
            // the tets with a face that covers a triangle at an open edge
            var open = new HashSet<int>(); foreach (int e in S.EdgeIndices()) if (S.GetEdgeT(e).b < 0) open.Add(S.GetEdgeT(e).a);
            if (open.Count == 0) return;
            var at_tri = open.ToDictionary(t => t, t => new List<int>());
            void index(int t) { for (int f = 0; f < 4; ++f) foreach (int tri in TagSets[M.Tag[4 * t + f]]) if (at_tri.TryGetValue(tri, out var l) && (l.Count == 0 || l[l.Count - 1] != t)) l.Add(t); }
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t)) index(t);
            foreach (int eid in S.EdgeIndices().ToList()) {
                if (S.GetEdgeT(eid).b >= 0) continue;
                Index2i ev = S.GetEdgeV(eid); int tri = S.GetEdgeT(eid).a; Index3i st = S.GetTriangle(tri);
                ia = sv[st.a]; ib = sv[st.b]; ic = sv[st.c]; A = M.P[ia]; B = M.P[ib]; C = M.P[ic];
                N = (B - A).Cross(C - A); double l = N.Length; if (!(l > 0)) continue; N /= l;
                double ax = Math.Abs(N.x), ay = Math.Abs(N.y), az = Math.Abs(N.z); drop = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
                int p0 = sv[ev.a], p1 = sv[ev.b]; Vector2d a = flat(M.P[p0]), b = flat(M.P[p1]), dir = b - a; double len = dir.Length; if (!(len > 0)) continue; dir /= len;
                double off(int v) { if (v == p0 || v == p1) return 0; Vector2d w = flat(M.P[v]) - a; double s = dir.x * w.y - dir.y * w.x; return Math.Abs(s) < Delta ? 0 : s; }
                double along(int v) { Vector2d w = flat(M.P[v]) - a; return dir.x * w.x + dir.y * w.y; }
                var cuts = new Dictionary<(int, int), Vector3d>();
                foreach (int t in at_tri[tri]) {
                    if (!M.Alive(t)) continue;
                    for (int f = 0; f < 4; ++f) {
                        if (Array.IndexOf(TagSets[M.Tag[4 * t + f]], tri) < 0) continue;
                        for (int k = 0; k < 3; ++k) {
                            int p = M.V[4 * t + TetComplex.F[3 * f + k]], q = M.V[4 * t + TetComplex.F[3 * f + (k + 1) % 3]]; if (p > q) (p, q) = (q, p);
                            double dp = off(p), dq = off(q); if (!(dp * dq < 0)) continue;
                            double s = dp / (dp - dq), at = along(p) + s * (along(q) - along(p));
                            if (at <= 0 || at >= len) continue;
                            cuts[(p, q)] = M.P[p] + s * (M.P[q] - M.P[p]);
                        }
                    }
                }
                if (cuts.Count == 0) continue;
                var list = cuts.Select(c => (c.Key.Item1, c.Key.Item2, c.Value)).OrderByDescending(c => M.P[c.Item1].DistanceSquared(M.P[c.Item2])).ThenBy(c => c.Item1).ThenBy(c => c.Item2).ToList();
                List<int> made = Split(list, out _); if (made == null) continue;
                RimSplits += list.Count; foreach (int t in made) index(t);
            }
        }

        /// <summary>
        /// untags the faces whose centroid is off the surface: a triangle also covers faces that reach past its edges, where the mesh was cut later. The test is the distance to the
        /// whole surface and not whether the centroid lies in the covered triangle: where two triangles meet nearly flat their covers are two sheets less than Delta apart, and a
        /// face of one that reaches over the common edge closes the gap between them
        /// </summary>
        public int DropFins()
        {
            int tracked = 0; var tree = new DMeshAABBTree3(S, true);
            for (int t = 0; t < M.NT; ++t) {
                if (!M.Alive(t)) continue;
                for (int f = 0; f < 4; ++f) {
                    if (M.Tag[4 * t + f] == 0) continue;
                    int a = M.V[4 * t + TetComplex.F[3 * f]], b = M.V[4 * t + TetComplex.F[3 * f + 1]], c = M.V[4 * t + TetComplex.F[3 * f + 2]], nb = M.Neighbour(t, f);
                    if (nb >= 0 && nb < t) continue;           // (decided from the other side)
                    if (tree.FindNearestTriangle((M.P[a] + M.P[b] + M.P[c]) / 3, out _, 2 * Delta) != DMesh3.InvalidID) { tracked++; continue; }
                    M.Tag[4 * t + f] = 0; if (nb >= 0) M.Tag[4 * nb + M.FaceIndex(nb, a, b, c)] = 0;
                }
            }
            return tracked;
        }
    }
}
