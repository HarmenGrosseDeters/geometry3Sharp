// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeMap: the faces as a mesh (Undercuts, Realize, merge and stitch of rounded vertices, triangulation)
namespace gs
{
    internal partial class SlopeMap
    {
        // ---------------------------------------------------------------- results

        /// <summary> pieces whose toe segment has a face of another piece on it, lower than the toe by more than tol </summary>
        public List<int> Undercuts(List<Vector3d[]> pieceEnds, double tol)
        {
            List<UndercutCause> causes;
            return Undercuts(pieceEnds, tol, out causes);
        }

        /// <summary> an undercut toe segment (piece), the piece whose face lies on it, and a point of it where it does </summary>
        public struct UndercutCause { public int Piece, Cause; public Vector2d At; }

        /// <summary> Undercuts, with the first cause of each undercut segment (in the order of OrderedFaces) </summary>
        public List<int> Undercuts(List<Vector3d[]> pieceEnds, double tol, out List<UndercutCause> causes)
        {
            var result = new SortedSet<int>();
            var first = new Dictionary<int, UndercutCause>();
            foreach (int h in OrderedFaces().SelectMany(cycle)) {
                int b = hBar[h], f = hFace[h];
                if (b < 0 || b >= toeBarriers) continue;
                int o;
                if (owner.TryGetValue(fLabel[f], out o) == false || o == b || o < 0) continue;
                Vector3d A = pieceEnds[b][0], B = pieceEnds[b][1];
                foreach (int v in new[] { hOrig[h], hOrig[hTwin[h]] }) {
                    Vector2d q = K.Rounded(v);
                    double t = (q - A.xy).Dot(B.xy - A.xy) / (B.xy - A.xy).LengthSquared;
                    double z = A.z + t * (B.z - A.z);
                    if (z - K.ApproxHeight(fLabel[f], q.x, q.y) > tol) {
                        result.Add(b);
                        if (first.ContainsKey(b) == false) first[b] = new UndercutCause() { Piece = b, Cause = o, At = q };
                    }
                }
            }
            causes = result.Select(b => first[b]).ToList();
            return result.ToList();
        }

        /// <summary>
        /// the slope faces as a TIN: vertices rounded to the nearest doubles, z the lowest incident plane there minus
        /// 'lower' (rounded to nearest from the exact value), faces triangulated at their exact corners; group id = piece;
        /// z negated for fill
        /// </summary>
        public DMesh3 Realize(int cap, bool fill, double mergeRadius = 0, double lower = 0, bool strict = false, bool zip = false)
        {
            var mesh = new DMesh3(false, false, false, true);
            // the planes incident to each rounded position (all domain faces, the cap too)
            var labelsAt = new Dictionary<Vector2d, List<int>>();
            var faces = new List<int>();
            foreach (int f in OrderedFaces()) {
                foreach (int h in cycle(f)) {
                    Vector2d r = K.Rounded(hOrig[h]);
                    List<int> ls;
                    if (labelsAt.TryGetValue(r, out ls) == false) { ls = new List<int>(); labelsAt[r] = ls; }
                    if (ls.Contains(fLabel[f]) == false) ls.Add(fLabel[f]);
                }
                if (fLabel[f] != cap) faces.Add(f);
            }
            Dictionary<long, int> sectorOf = null;                  // (face, kernel vertex) at a step -> its sector
            Dictionary<int, List<int>> sectorLabels = null;
            int faceNow = -1;
            var outId = new Dictionary<Vector2d, int>();
            var sectorId = new Dictionary<int, int>();
            var repOf = new Dictionary<Vector2d, Vector2d>();
            Func<int, int> outVertex = (v) => {
                Vector2d r = K.Rounded(v);
                Vector2d rep;
                if (repOf.TryGetValue(r, out rep)) r = rep;
                int o;
                int sector;
                if (sectorOf != null && sectorOf.TryGetValue(key(faceNow, v), out sector)) {
                    if (sectorId.TryGetValue(sector, out o)) return o;
                    double zs = double.MaxValue;
                    foreach (int l in sectorLabels[sector]) zs = MathUtil.MinExact(zs, K.Height(l, r.x, r.y, lower));
                    o = mesh.AppendVertex(new Vector3d(r.x, r.y, fill ? -zs : zs));
                    sectorId[sector] = o;
                    OutLabels.Add(sectorLabels[sector]);
                    return o;
                }
                if (outId.TryGetValue(r, out o)) return o;
                double z = double.MaxValue;
                foreach (int l in labelsAt[r]) z = MathUtil.MinExact(z, K.Height(l, r.x, r.y, lower));     // (the output height: one zero on every runtime)
                o = mesh.AppendVertex(new Vector3d(r.x, r.y, fill ? -z : z));
                outId[r] = o;
                OutLabels.Add(labelsAt[r]);
                return o;
            };
            OutLabels.Clear();
            OnBarrier.Clear();
            var barrierPos = new HashSet<Vector2d>();
            BarriersAt.Clear();
            Action<Vector2d, int> at = (p, bar) => {
                List<int> l;
                if (BarriersAt.TryGetValue(p, out l) == false) { l = new List<int>(); BarriersAt[p] = l; }
                if (l.Contains(bar) == false) l.Add(bar);
            };
            for (int h = 0; h < hOrig.Count; ++h)
                if (hAlive[h] && hBar[h] >= 0 && hFace[h] >= 0 && fDomain[hFace[h]]) {
                    Vector2d p = K.Rounded(hOrig[h]), q = K.Rounded(hOrig[hTwin[h]]);
                    barrierPos.Add(p); barrierPos.Add(q);
                    at(p, hBar[h]); at(q, hBar[h]);
                }
            foreach (var l in BarriersAt.Values) l.Sort();
            merge_close_positions(labelsAt, barrierPos, BarriersAt, mergeRadius, repOf);
            find_sectors(repOf, out sectorOf, out sectorLabels);
            DroppedTriangles = append_faces(mesh,
                faces.Select(f => { faceNow = f; return f; }).Select(f => new KeyValuePair<int, List<int>>(owner[fLabel[f]], cycle(f).Select(h => hOrig[h]).ToList())),
                triangulate, outVertex, strict, mergeRadius, zip);
            foreach (int v in mesh.VertexIndices()) OnBarrier.Add(barrierPos.Contains(mesh.GetVertex(v).xy));
            return mesh;
        }

        // where the surface steps (an end line or a toe with slope faces on both sides), the corners of the faces at a position are
        // grouped into sectors that are connected without crossing a barrier: each gets its own vertex. Likewise where two parts of the
        // domain touch in a point only (an end line that passes the end of another toe), if their heights there differ
        void find_sectors(Dictionary<Vector2d, Vector2d> repOf, out Dictionary<long, int> sectorOf, out Dictionary<int, List<int>> labels)
        {
            sectorOf = null; labels = null;
            Func<int, Vector2d> at = (v) => { Vector2d r = K.Rounded(v), q; return repOf.TryGetValue(r, out q) ? q : r; };
            var stepAt = new HashSet<Vector2d>();
            for (int h = 0; h < hOrig.Count; ++h)
                if (hAlive[h] && hBar[h] >= 0 && in_domain(hFace[h]) && in_domain(hFace[hTwin[h]])) { stepAt.Add(at(hOrig[h])); stepAt.Add(at(hOrig[hTwin[h]])); }
            // (elsewhere one edge of the domain's boundary starts at a position)
            var once = new HashSet<Vector2d>();
            var touchAt = new HashSet<Vector2d>();
            for (int h = 0; h < hOrig.Count; ++h) {
                if (hAlive[h] == false || in_domain(hFace[h]) == false || in_domain(hFace[hTwin[h]])) continue;
                Vector2d p = at(hOrig[h]);
                if (p != at(hOrig[hTwin[h]]) && once.Add(p) == false && stepAt.Contains(p) == false) touchAt.Add(p);
            }
            if (stepAt.Count == 0 && touchAt.Count == 0) return;
            var uf = new int[hOrig.Count];
            for (int i = 0; i < uf.Length; ++i) uf[i] = i;
            for (int h = 0; h < hOrig.Count; ++h) {
                if (hAlive[h] == false || in_domain(hFace[h]) == false) continue;
                if (at(hOrig[h]) == at(hOrig[hNext[h]])) union(uf, h, hNext[h]);
                int t = hTwin[h];
                // (a toe that another toe's slope runs across at its height is no step)
                if (in_domain(hFace[t]) && (hBar[h] < 0 || fLabel[hFace[t]] == fLabel[hFace[h]])) union(uf, h, hNext[t]);
            }
            sectorOf = new Dictionary<long, int>(EdgeKeyComparer.Instance); labels = new Dictionary<int, List<int>>();
            if (touchAt.Count > 0) {
                var low = new Dictionary<Vector2d, Dictionary<int, double>>();
                foreach (int f in OrderedFaces())
                    foreach (int h in cycle(f)) {
                        Vector2d p = at(hOrig[h]);
                        if (touchAt.Contains(p) == false) continue;
                        Dictionary<int, double> heights;
                        if (low.TryGetValue(p, out heights) == false) low[p] = heights = new Dictionary<int, double>();
                        int root = find(uf, h);
                        double z = K.Height(fLabel[f], p.x, p.y), z0;
                        heights[root] = heights.TryGetValue(root, out z0) ? MathUtil.MinExact(z0, z) : z;
                    }
                foreach (var kv in low)
                    if (kv.Value.Values.Distinct().Count() > 1) stepAt.Add(kv.Key);
            }
            foreach (int f in OrderedFaces())
                foreach (int h in cycle(f)) {
                    if (stepAt.Contains(at(hOrig[h])) == false) continue;
                    int root = find(uf, h);
                    sectorOf[key(f, hOrig[h])] = root;
                    List<int> l;
                    if (labels.TryGetValue(root, out l) == false) { l = new List<int>(); labels[root] = l; }
                    if (l.Contains(fLabel[f]) == false) l.Add(fLabel[f]);
                }
        }

        // Positions nearer than the radius become one vertex (z the lowest of the planes of all of them; the exact check
        // of every triangle decides), and a position on a barrier only goes to another one on a barrier. Near-degenerate
        // inputs need it: on a regular polygon the line where the strips of two pieces are equal passes within a few
        // ulps of the opposite vertex, which leaves a cluster of map vertices there; collapsing their edges one by one
        // can fail the link condition and leave a degenerate triangle.
        void merge_close_positions(Dictionary<Vector2d, List<int>> labelsAt, HashSet<Vector2d> barrierPos,
                                          Dictionary<Vector2d, List<int>> barriersAt, double radius,
                                          Dictionary<Vector2d, Vector2d> repOf)
        {
            MergedCount = 0;
            merge_at_straight_points(labelsAt, barriersAt, repOf);
            if (!(radius > 0)) return;
            var order = labelsAt.Keys.Where(p => repOf.ContainsKey(p) == false).ToList();
            order.Sort((a, b) => {
                bool ba = barrierPos.Contains(a), bb = barrierPos.Contains(b);
                if (ba != bb) return ba ? -1 : 1;
                int ca = labelsAt[a].Count, cb = labelsAt[b].Count;
                if (ca != cb) return cb.CompareTo(ca);
                return a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y);
            });
            var grid = new Dictionary<long, List<Vector2d>>(EdgeKeyComparer.Instance);
            Func<double, long> cell = (x) => MathUtil.FloorToLongSaturating(x / radius);     // (NaN and overflow: the same cell on every runtime, #804)
            foreach (Vector2d p in order) {
                long cx = cell(p.x), cy = cell(p.y);
                Vector2d best = p;
                double bestD = radius;
                for (long i = cx - 1; i <= cx + 1; ++i)
                    for (long j = cy - 1; j <= cy + 1; ++j) {
                        List<Vector2d> reps;
                        if (grid.TryGetValue(i * 0x100000007L + j, out reps) == false) continue;
                        foreach (Vector2d q in reps) {
                            double d = p.Distance(q);
                            if (d >= bestD) continue;
                            if (barrierPos.Contains(p) && barrierPos.Contains(q) == false) continue;
                            best = q; bestD = d;
                        }
                    }
                if (best != p) {
                    repOf[p] = best;
                    MergedCount++;
                    foreach (int l in labelsAt[p]) if (labelsAt[best].Contains(l) == false) labelsAt[best].Add(l);
                    // (and its barriers: the vertex is on the barriers of both, which classifies its boundary edges)
                    List<int> bp, bq;
                    if (barriersAt.TryGetValue(p, out bp) && barriersAt.TryGetValue(best, out bq))
                        foreach (int bar in bp) if (bq.Contains(bar) == false) bq.Add(bar);
                    continue;
                }
                long k = cx * 0x100000007L + cy;
                List<Vector2d> list;
                if (grid.TryGetValue(k, out list) == false) { list = new List<Vector2d>(); grid[k] = list; }
                list.Add(p);
            }
            foreach (Vector2d p in repOf.Keys.ToList()) { Vector2d q; if (repOf.TryGetValue(repOf[p], out q)) repOf[p] = q; }
        }

        // the positions around the points inside straight stretches go to them (StraightPoint): only corners of the stretch's own planes and of
        // planes that the point itself lies on (a facing toe's surface can start on this toe's line), on no other barrier than the two
        // segments at the point
        void merge_at_straight_points(Dictionary<Vector2d, List<int>> labelsAt, Dictionary<Vector2d, List<int>> barriersAt, Dictionary<Vector2d, Vector2d> repOf)
        {
            var at = new List<KeyValuePair<Vector2d, StraightPoint>>();
            foreach (var s in StraightPoints) {
                Vector2d p = K.Rounded(s.Vertex);
                if (s.Radius > 0 && labelsAt.ContainsKey(p)) at.Add(new KeyValuePair<Vector2d, StraightPoint>(p, s));
            }
            if (at.Count == 0) return;
            at = at.OrderBy(kv => kv.Key.x).ThenBy(kv => kv.Key.y).ToList();
            double most = at.Max(kv => kv.Value.Radius);
            var own = at.Select(kv => new HashSet<int>(labelsAt[kv.Key])).ToList();     // (before the merges add to them)
            List<double> xs = at.Select(kv => kv.Key.x).ToList();
            foreach (Vector2d p in labelsAt.Keys.OrderBy(p => p.x).ThenBy(p => p.y).ToList()) {
                int i = xs.BinarySearch(p.x - most);
                for (i = i < 0 ? ~i : i; i < at.Count && xs[i] <= p.x + most; ++i) {
                    Vector2d q = at[i].Key;
                    StraightPoint s = at[i].Value;
                    if (p == q || p.Distance(q) > s.Radius || labelsAt[p].All(l => s.Pieces.Contains(owner[l]) || own[i].Contains(l)) == false) continue;
                    List<int> bp, bq;
                    if (barriersAt.TryGetValue(p, out bp) && (barriersAt.TryGetValue(q, out bq) == false || bp.All(b => bq.Contains(b)) == false)) continue;
                    repOf[p] = q;
                    foreach (int l in labelsAt[p]) if (labelsAt[q].Contains(l) == false) labelsAt[q].Add(l);
                    break;
                }
            }
        }
        public int ToeBarrierCount { get { return toeBarriers; } }
        /// <summary> after collapses (kept end, removed end): the kept position is on the barriers of both </summary>
        internal void JoinBarriers(List<Vector2d[]> made)
        {
            foreach (Vector2d[] m in made) {
                List<int> kept, removed;
                if (BarriersAt.TryGetValue(m[1], out removed) == false) continue;
                if (BarriersAt.TryGetValue(m[0], out kept) == false) { kept = new List<int>(); BarriersAt[m[0]] = kept; }
                foreach (int bar in removed) if (kept.Contains(bar) == false) kept.Add(bar);
                kept.Sort();
            }
        }
        /// <summary> Realize: a triangle would make the mesh non-manifold (a merge can; caught to realize without it) </summary>
        public sealed class NonManifoldRealization : InvalidOperationException
        {
            public NonManifoldRealization() : base("SlopeMap: non-manifold realization") { }
        }

        // The faces (group, corners as kernel vertices) triangulated at their exact corners and appended with their
        // rounded vertices (outVertex). A face narrower than the rounding, eg between two creases a few ulps apart, has
        // no area once rounded: its triangles are dropped (kept, they would be vertical walls over their neighbours) and
        // the neighbours stitched, which leaves no gap. Returns the number dropped. (Static: tests feed it faces.)
        // Strict (#1539, the retry after a NonManifoldRealization): the same for a sliver that the rounding turned over
        // (clockwise) or that runs along an edge in the direction a triangle of the mesh does (it lies over that triangle):
        // near-degenerate clusters, where slivers of different faces a few ulps wide lie along one line, round to such
        // triangles. Not the default: a turned-over sliver that is not in the way is kept (later repairs remove it), and
        // dropping it can leave a crack. Only a sliver is dropped (is_sliver, radius = the merge radius of the realization);
        // a thicker triangle that turns over or overlaps is a real defect: NonManifoldRealization. Zip (#1539, the retry after strict
        // failed): a real triangle over appended slivers removes them, and zip_strips replaces stitch. A triangle that the mesh
        // refuses throws as well: in strict mode an edge never has two triangles in one direction (overlaps drops those), so
        // two triangles on an edge run in opposite directions and a third one runs along one of them in the same direction,
        // which overlaps catches first; the refusal cannot happen (and has no test), the throw is a guard.
        internal static int append_faces(DMesh3 mesh, IEnumerable<KeyValuePair<int, List<int>>> faces,
                                         Func<List<int>, List<Index3i>> triangulate, Func<int, int> outVertex, bool strict = false,
                                         double radius = 0, bool zip = false)
        {
            var dropped = new List<Index3i>();
            foreach (var face in faces) {
                foreach (Index3i t in triangulate(face.Value)) {
                    int a = outVertex(t.a), b = outVertex(t.b), c = outVertex(t.c);
                    if (a == b || b == c || c == a) continue;
                    Vector2d pa = mesh.GetVertex(a).xy, pb = mesh.GetVertex(b).xy, pc = mesh.GetVertex(c).xy;
                    int orient = ExactPredicates.Orient2d(pa, pb, pc);
                    if (orient == 0) {
                        dropped.Add(new Index3i(a, b, c));
                        continue;
                    }
                    if (strict && (orient < 0 || overlaps(mesh, a, b, c))) {
                        if (is_sliver(pa, pb, pc, radius)) {
                            dropped.Add(new Index3i(a, b, c));
                            continue;
                        }
                        // (zip: a real triangle lies over appended ones: those must be slivers, which go instead of it. Without it, a
                        // real triangle that turned over or lies over another is a defect)
                        if (zip == false || orient < 0) throw new NonManifoldRealization();
                        foreach (int over in overlapped(mesh, a, b, c)) {
                            Index3i ov = mesh.GetTriangle(over);
                            if (is_sliver(mesh.GetVertex(ov.a).xy, mesh.GetVertex(ov.b).xy, mesh.GetVertex(ov.c).xy, radius) == false) throw new NonManifoldRealization();
                            dropped.Add(ov);
                            mesh.RemoveTriangle(over, false, false);
                        }
                    }
                    int tid = mesh.AppendTriangle(a, b, c, face.Key);
                    if (tid < 0) throw new NonManifoldRealization();
                }
            }
            if (strict && zip) zip_strips(mesh, dropped, radius); else stitch(mesh, dropped);
            return dropped.Count;
        }

        // A triangle that the rounding can have turned over or laid over a neighbour. With M the largest coordinate and
        // d = ulp(M) + radius: a corner is at most ulp(M) from the exact one (a coordinate is rounded by at most half an ulp of
        // M, so the point moves by at most 0.71 ulp) and at most radius further if merged (a merge takes a position to a
        // representative within the radius, which is not merged itself), so at most d. The exact triangle is counter-clockwise,
        // so its apex is above its longest edge; moving the two ends of that edge and the apex by at most d each puts the apex
        // at most 2 d on the other side of the edge (it projects inside the longest edge, whose acute base angles put the
        // apex inside the strip over it, so the edge's line moves by at most d there). The computed height is |cross| / L:
        // with u = 2^-53 and edge lengths at most L, the differences have relative error u, each product 3.1 u, the
        // subtraction u of its result, so the cross product is off by at most 5 u (|X Y| + |X' Y'|) <= 10 u L^2 (the components
        // of two edges are at most L; no underflow: the differences of doubles are exact below the normal range), so the cross
        // product divided by the exact L is off by at most 10 u L. L itself (a square root of a sum of squares) has relative
        // error at most 3 u, which changes the height h <= L by at most 3 u L, and the division adds u h <= u L: the computed
        // height is off by at most 14 u L. The bound is 2 d + 16 u L: a margin of 2 u L over that, for the sums 2 (ulp + radius)
        // and 16 u L themselves (each at most u relative, so at most 2 u L together at this size). So every triangle that
        // rounding turned over or laid over a neighbour passes, and a triangle thicker than 2 d + 16 u L (about 2 ulp(M) + 16 u L)
        // is no rounding artefact.
        internal static bool is_sliver(Vector2d a, Vector2d b, Vector2d c, double radius)
        {
            double m = Math.Max(Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(a.y)), Math.Max(Math.Abs(b.x), Math.Abs(b.y))), Math.Max(Math.Abs(c.x), Math.Abs(c.y)));
            double ulp = ExactInterval.Up(m) - m;
            double l2 = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
            if (!(l2 > 0)) return true;
            double l = Math.Sqrt(l2);
            double height = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / l;
            return height <= 2 * (ulp + radius) + 16 * 1.1102230246251565E-16 * l;
        }

        // an edge of (a, b, c) that a triangle of the mesh runs along in the same direction: the two overlap
        static bool overlaps(DMesh3 mesh, int a, int b, int c)
        {
            return same_direction(mesh, a, b) || same_direction(mesh, b, c) || same_direction(mesh, c, a);
        }

        // the triangles of the mesh that run along an edge of (a, b, c) in the same direction
        static List<int> overlapped(DMesh3 mesh, int a, int b, int c)
        {
            var result = new List<int>();
            foreach (var uv in new[] { new Index2i(a, b), new Index2i(b, c), new Index2i(c, a) }) {
                int e = mesh.FindEdge(uv.a, uv.b);
                if (e < 0) continue;
                Index2i et = mesh.GetEdgeT(e);
                foreach (int t in new[] { et.a, et.b }) {
                    if (t < 0 || result.Contains(t)) continue;
                    Index3i tv = mesh.GetTriangle(t);
                    if ((tv.a == uv.a && tv.b == uv.b) || (tv.b == uv.a && tv.c == uv.b) || (tv.c == uv.a && tv.a == uv.b)) result.Add(t);
                }
            }
            return result;
        }

        static bool same_direction(DMesh3 mesh, int u, int v)
        {
            int e = mesh.FindEdge(u, v);
            if (e < 0) return false;
            Index2i et = mesh.GetEdgeT(e);
            foreach (int t in new[] { et.a, et.b }) {
                if (t < 0) continue;
                Index3i tv = mesh.GetTriangle(t);
                if ((tv.a == u && tv.b == v) || (tv.b == u && tv.c == v) || (tv.c == u && tv.a == v)) return true;
            }
            return false;
        }

        // The strict counterpart of stitch (#1539): the dropped slivers and the kept slivers that share an edge with them (also
        // chained: a sliver sharing an edge with one of those) are removed, which leaves a cavity of no area along one line,
        // bounded by the edges of real triangles of both sides. It is closed by the vertices of the removed slivers: each one that
        // lies strictly inside a boundary edge, within the sliver bound of its line, splits the triangle of that edge there, until no
        // vertex does. Then the two sides of the cavity have the same vertices in the same order, and their triangles share
        // edges. stitch alone needs the long edge of each dropped sliver to be a boundary edge, and the edge from the split
        // vertex to the apex not to exist: both fail where slivers of different faces lie one over another (the kept sliver
        // of a face, whose diagonal is that very edge). A split that would turn a triangle over or doubles an edge throws
        // NonManifoldRealization.
        internal static void zip_strips(DMesh3 mesh, List<Index3i> dropped, double radius)
        {
            var strip = new HashSet<long>(EdgeKeyComparer.Instance);
            var vertices = new HashSet<int>();
            Action<int, int, int> addTriangle = (a, b, c) => {
                strip.Add(edge_key(a, b)); strip.Add(edge_key(b, c)); strip.Add(edge_key(c, a));
                vertices.Add(a); vertices.Add(b); vertices.Add(c);
            };
            foreach (Index3i d in dropped) addTriangle(d.a, d.b, d.c);
            // the kept slivers chained to the dropped ones by shared edges: only triangles at the strip's vertices are looked at
            var removed = new HashSet<int>();
            for (bool again = true; again;) {
                again = false;
                foreach (int v in vertices.OrderBy(i => i).ToList())
                    foreach (int t in mesh.VtxTrianglesItr(v).ToList()) {
                        if (removed.Contains(t)) continue;
                        Index3i tv = mesh.GetTriangle(t);
                        if (strip.Contains(edge_key(tv.a, tv.b)) == false && strip.Contains(edge_key(tv.b, tv.c)) == false && strip.Contains(edge_key(tv.c, tv.a)) == false)
                            continue;
                        if (is_sliver(mesh.GetVertex(tv.a).xy, mesh.GetVertex(tv.b).xy, mesh.GetVertex(tv.c).xy, radius) == false) continue;
                        removed.Add(t);
                        addTriangle(tv.a, tv.b, tv.c);
                        again = true;
                    }
            }
            foreach (int t in removed.OrderBy(i => i)) mesh.RemoveTriangle(t, false, false);
            // the splits, one at a time (a split changes the boundary: the candidates are collected again after each)
            while (split_boundary_edge(mesh, vertices, radius)) { }
            // a split can join two boundary loops at the vertex it inserts (a vertex that is a corner of a triangle elsewhere, in the
            // line of the edge: the mesh pinches there); a vertex of the strip with more than two boundary edges is such a bowtie
            foreach (int v in vertices)
                if (mesh.IsVertex(v) && mesh.VtxEdgesItr(v).Count(mesh.IsBoundaryEdge) > 2) throw new NonManifoldRealization();
        }

        // one split of zip_strips: a boundary edge with both ends in the strip's vertices (an outer toe or cap edge only where the strip
        // reaches its ends), and a strip vertex strictly inside it within the sliver bound of its line: the triangle of the edge
        // is split there
        static bool split_boundary_edge(DMesh3 mesh, HashSet<int> vertices, double radius)
        {
            var sorted = vertices.OrderBy(i => i).ToList();
            var edges = new List<Index2i>();
            foreach (int u in sorted)
                foreach (int e in mesh.VtxEdgesItr(u).ToList()) {
                    if (mesh.IsBoundaryEdge(e) == false) continue;
                    Index2i ev = mesh.GetEdgeV(e);
                    int w = ev.a == u ? ev.b : ev.a;
                    if (u < w && vertices.Contains(w)) edges.Add(new Index2i(u, w));
                }
            foreach (Index2i uw in edges)
                foreach (int v in sorted) {
                    int p = uw.a, q = uw.b;
                    if (v == p || v == q) continue;
                    Vector2d pv = mesh.GetVertex(v).xy, pp = mesh.GetVertex(p).xy, pq = mesh.GetVertex(q).xy;
                    if ((pv - pp).Dot(pq - pp) <= 0 || (pv - pq).Dot(pp - pq) <= 0) continue;
                    if (is_sliver(pp, pq, pv, radius) == false) continue;
                    int t = mesh.GetEdgeT(mesh.FindEdge(p, q)).a;
                    Index3i tv = mesh.GetTriangle(t);
                    if (tv.a == v || tv.b == v || tv.c == v) continue;
                    int x = tv.a != p && tv.a != q ? tv.a : (tv.b != p && tv.b != q ? tv.b : tv.c);
                    bool forward = (tv.a == p && tv.b == q) || (tv.b == p && tv.c == q) || (tv.c == p && tv.a == q);
                    int g = mesh.GetTriangleGroup(t);
                    if (mesh.FindEdge(v, x) >= 0) throw new NonManifoldRealization();
                    Index3i first = forward ? new Index3i(p, v, x) : new Index3i(q, v, x), second = forward ? new Index3i(v, q, x) : new Index3i(v, p, x);
                    foreach (Index3i n in new[] { first, second })
                        if (ExactPredicates.Orient2d(mesh.GetVertex(n.a).xy, mesh.GetVertex(n.b).xy, mesh.GetVertex(n.c).xy) <= 0) throw new NonManifoldRealization();
                    mesh.RemoveTriangle(t, false, false);
                    if (mesh.AppendTriangle(first.a, first.b, first.c, g) < 0 || mesh.AppendTriangle(second.a, second.b, second.c, g) < 0)
                        throw new NonManifoldRealization();
                    return true;
                }
            return false;
        }

        static long edge_key(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }

        // A dropped triangle (rounded corners exactly collinear) leaves its middle corner m on the long edge (e0, e1) of
        // the triangle on the other side: that triangle is split at m, which lies exactly on the edge, so the mesh stays
        // conforming (no T-junction, no crack). Repeated until nothing changes (slivers next to each other).
        internal static void stitch(DMesh3 mesh, List<Index3i> dropped)
        {
            for (bool again = dropped.Count > 0; again;) {
                again = false;
                foreach (Index3i d in dropped) {
                    int[] v = { d.a, d.b, d.c };
                    // the middle corner: between the other two along their line
                    for (int k = 0; k < 3; ++k) {
                        int m = v[k], e0 = v[(k + 1) % 3], e1 = v[(k + 2) % 3];
                        Vector2d pm = mesh.GetVertex(m).xy, p0 = mesh.GetVertex(e0).xy, p1 = mesh.GetVertex(e1).xy;
                        if ((pm - p0).Dot(p1 - p0) <= 0 || (pm - p1).Dot(p0 - p1) <= 0) continue;
                        int e = mesh.FindEdge(e0, e1);
                        if (e < 0) break;
                        Index2i et = mesh.GetEdgeT(e);
                        if (et.b >= 0) break;
                        int t = et.a;
                        Index3i tv = mesh.GetTriangle(t);
                        // the triangle runs e0 -> e1 or e1 -> e0; x is its third vertex
                        int x = tv.a != e0 && tv.a != e1 ? tv.a : (tv.b != e0 && tv.b != e1 ? tv.b : tv.c);
                        bool forward = (tv.a == e0 && tv.b == e1) || (tv.b == e0 && tv.c == e1) || (tv.c == e0 && tv.a == e1);
                        int g = mesh.GetTriangleGroup(t);
                        mesh.RemoveTriangle(t, false, false);
                        // (an edge m x that exists already would leave a hole: non-manifold, as for any other triangle)
                        bool ok = forward ? mesh.AppendTriangle(e0, m, x, g) >= 0 && mesh.AppendTriangle(m, e1, x, g) >= 0
                                          : mesh.AppendTriangle(e1, m, x, g) >= 0 && mesh.AppendTriangle(m, e0, x, g) >= 0;
                        if (ok == false) throw new NonManifoldRealization();
                        again = true;
                        break;
                    }
                }
            }
        }

        /// <summary> Realize: triangles dropped because their rounded corners are collinear </summary>
        public int DroppedTriangles;

        /// <summary> Realize: the positions merged into another one (0 without a merge radius) </summary>
        public int MergedCount;

        // the triangles of 'remove' that stay (those without 'keep') with 'keep' in its place: counter-clockwise (exact)
        // and not thinner than half the collapse threshold minLength unless they were before (a collapse next to
        // collinear vertices can
        // otherwise leave a needle whose slope no margin covers)
        static bool collapse_keeps_shapes(DMesh3 mesh, int keep, int remove, double minLength)
        {
            Vector2d k = mesh.GetVertex(keep).xy;
            foreach (int t in mesh.VtxTrianglesItr(remove)) {
                Index3i tv = mesh.GetTriangle(t);
                if (tv.a == keep || tv.b == keep || tv.c == keep) continue;
                Vector2d a = mesh.GetVertex(tv.a).xy, b = mesh.GetVertex(tv.b).xy, c = mesh.GetVertex(tv.c).xy;
                double before = altitude(a, b, c);
                if (tv.a == remove) a = k; else if (tv.b == remove) b = k; else c = k;
                if (ExactPredicates.Orient2d(a, b, c) <= 0) return false;
                double after = altitude(a, b, c);
                if (after < 0.5 * minLength && after < before) return false;
            }
            return true;
        }

        static double altitude(Vector2d a, Vector2d b, Vector2d c)
        {
            double area2 = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            double l = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
            return l > 0 ? area2 / l : 0;
        }

        // A triangulation of a convex polygon (with collinear points) without triangles across collinear points,
        // maximizing the smallest quality (altitude / longest edge) by dynamic programming: no needles at nearly flat
        // corners where another triangulation exists. Collinearity is exact (Orient); quality is approximate.
        List<Index3i> triangulate(List<int> v)
        {
            int n = v.Count;
            var tris = new List<Index3i>();
            if (n == 3) {
                if (K.Orient(v[0], v[1], v[2]) != 0) tris.Add(new Index3i(v[0], v[1], v[2]));
                return tris;
            }
            if (n > 64)
                return triangulate_ears(v);
            // (the rounded positions, a function of the exact corners: Approx depends on the lines that define a vertex and on
            // whether it was rounded before, so the choice would depend on the construction's history)
            var pos = v.Select(K.Rounded).ToList();
            // (a toe end that a limit bends at by the rounding is a reflex corner, see reflex: a triangle across it is turned over)
            bool bends = v.Any(straightCorners.Contains);
            // best[i, j]: the best smallest quality of the sub-polygon i..j (j > i + 1), -1 if none
            var best = new double[n, n];
            var choice = new int[n, n];
            for (int len = 2; len < n; ++len)
                for (int i = 0; i + len < n; ++i) {
                    int j = i + len;
                    best[i, j] = -1; choice[i, j] = -1;
                    for (int k = i + 1; k < j; ++k) {
                        double left = (k - i >= 2) ? best[i, k] : double.MaxValue, right = (j - k >= 2) ? best[k, j] : double.MaxValue;
                        if (left < 0 || right < 0) continue;
                        double q = tri_quality(pos[i], pos[k], pos[j]);
                        if (q <= 0 && K.Orient(v[i], v[k], v[j]) == 0) continue;
                        if (bends && q < 1e-6 && K.Orient(v[i], v[k], v[j]) < 0) continue;
                        if (q <= 0) q = 1e-300;
                        double m = Math.Min(q, Math.Min(left, right));
                        if (m > best[i, j]) { best[i, j] = m; choice[i, j] = k; }
                    }
                }
            if (choice[0, n - 1] < 0)
                return triangulate_ears(v);
            var stack = new Stack<Index2i>();
            stack.Push(new Index2i(0, n - 1));
            while (stack.Count > 0) {
                Index2i ij = stack.Pop();
                if (ij.b - ij.a < 2) continue;
                int k = choice[ij.a, ij.b];
                tris.Add(new Index3i(v[ij.a], v[k], v[ij.b]));
                stack.Push(new Index2i(ij.a, k));
                stack.Push(new Index2i(k, ij.b));
            }
            return tris;
        }

        // altitude / longest edge (0 for collinear points, approximate)
        static double tri_quality(Vector2d a, Vector2d b, Vector2d c)
        {
            double area2 = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            double l = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
            return l > 0 ? area2 / l : 0;
        }

        // ears at exact corners of a convex polygon with collinear points: no triangle across collinear points
        List<Index3i> triangulate_ears(List<int> v)
        {
            var tris = new List<Index3i>();
            var poly = new List<int>(v);
            Func<int, bool> corner = (i) => K.Orient(poly[(i + poly.Count - 1) % poly.Count], poly[i], poly[(i + 1) % poly.Count]) > 0;
            while (poly.Count > 3) {
                int n = poly.Count;
                var isCorner = new bool[n];
                bool anyFlat = false;
                for (int i = 0; i < n; ++i) { isCorner[i] = corner(i); if (isCorner[i] == false) anyFlat = true; }
                int best = -1;
                double bestQ = -1;
                for (int i = 0; i < n; ++i) {
                    if (isCorner[i] == false) continue;
                    if (anyFlat && isCorner[(i + n - 1) % n] && isCorner[(i + 1) % n]) continue;
                    double q = quality(poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]);
                    if (q > bestQ) { bestQ = q; best = i; }
                }
                if (best < 0) throw new InvalidOperationException("SlopeMap: no ear");
                tris.Add(new Index3i(poly[(best + n - 1) % n], poly[best], poly[(best + 1) % n]));
                poly.RemoveAt(best);
            }
            if (poly.Count == 3 && K.Orient(poly[0], poly[1], poly[2]) != 0)
                tris.Add(new Index3i(poly[0], poly[1], poly[2]));
            return tris;
        }

        // smallest angle (approximate), for choosing ears
        double quality(int a, int b, int c)
        {
            Vector2d p = K.Rounded(a), q = K.Rounded(b), r = K.Rounded(c);
            Func<Vector2d, Vector2d, Vector2d, double> angle = (x, y, z) => {
                Vector2d u = y - x, w = z - x;
                return Math.Abs(CoreMath.Atan2(u.x * w.y - u.y * w.x, u.Dot(w)));
            };
            return Math.Min(angle(p, q, r), Math.Min(angle(q, r, p), angle(r, p, q)));
        }
    }
}
