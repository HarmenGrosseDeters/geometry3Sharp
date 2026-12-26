// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Tet improver: contraction, edge removal and face removal
namespace gs
{
    internal partial class TetMeshImprover
    {
        double nbmin(List<int> nb)
        {
            double q = 180;
            var seen = new HashSet<int>();
            foreach (int x in nb) foreach (int id in vtets[x]) if (seen.Add(id)) q = Math.Min(q, quality(id));
            return q;
        }

        void add_face(int f)
        {
            Index3i t = bfaces[f];
            boundaryFaces.Add(key(t.a, t.b, t.c));
            for (int j = 0; j < 3; ++j) vfaces[t[j]].Add(f);
            if (cell == 0) return;            // the grid is built later from orig (which has the new vertex)
            AxisAlignedBox3d b = reach_box(f);
            if (cell_count(b) > MaxCellsPerFace) { bigFaces.Add(f); gridLog?.Add(bigFaces); }
            else foreach (var k in cells(b)) { if (!grid.TryGetValue(k, out var l)) grid[k] = l = new List<int>(); l.Add(f); gridLog?.Add(l); }
        }

        // the faces at v against the other boundary faces near them (exact)
        bool faces_ok(int v)
        {
            foreach (int f in vfaces[v]) {
                Index3i ia = bfaces[f];
                var A = new Triangle3d(pos[ia.a], pos[ia.b], pos[ia.c]);
                var box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                List<int> seen = near_faces(box);
                foreach (int o in seen) {
                    if (o == f || o >= bfaces.Count) continue;
                    Index3i ib = bfaces[o];
                    if (!boundaryFaces.Contains(key(ib.a, ib.b, ib.c))) continue;
                    var B = new Triangle3d(pos[ib.a], pos[ib.b], pos[ib.c]);
                    if (boxes_meet(ref A, ref B) && TriangleTriangleFilter.IntersectsBeyondShared(ia, ref A, ib, ref B)) return false;
                }
            }
            return true;
        }

        // the edges of tet id, shortest first; each tried in both directions
        bool try_contract_tet(int id)
        {
            Index4i t = tets[id];
            var e = new List<(double, int, int)>();
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((pos[t[i]].DistanceSquared(pos[t[j]]), t[i], t[j]));
            e.Sort();
            foreach (var (_, a, b) in e) {
                if (try_contract(a, b)) return true;
                if (try_contract(b, a)) return true;
            }
            return false;
        }

        bool is_bedge(int a, int b)
        {
            foreach (int f in vfaces[a]) { Index3i t = bfaces[f]; if (t.a == b || t.b == b || t.c == b) return true; }
            return false;
        }

        /// <summary>
        /// merge the interior vertex u into w (w keeps its position; the boundary does not change, u has no boundary facet). The link
        /// condition (Dey, Edelsbrunner, Guha, Nekhayev 1999) keeps the complex a triangulation: every vertex, edge and triangle in the
        /// links of both u and w is in the link of the edge (u, w). Every new tet is exactly positive, and the smallest dihedral angle
        /// of the changed tets (u's star) strictly increases.
        /// </summary>
        bool try_contract(int u, int w)
        {
            lastContract = "boundary";
            if (boundaryVertex[u]) return false;
            lastContract = "link";
            // the link condition or the quality first gives the same answer; the quality is mostly settled by the first tets. The diagnosis
            // names the reason and the objective counts refusals, so they keep the order
            bool linkFirst = dry || ReferenceHillClimb || objective_on();
            if (linkFirst && !link_ok(u, w)) return false;
            List<int> su = vtets[u];
            lastContract = "not_better";
            double old = 180;
            foreach (int id in su) old = Math.Min(old, star_quality(id));
            double q = 180;
            double gf = allowQualityDip ? double.NegativeInfinity : guard_floor(su);
            foreach (int id in su) {
                Index4i t = tets[id];
                if (idx2(t, w)) continue;
                Index4i nt = t; for (int i = 0; i < 4; ++i) if (nt[i] == u) nt[i] = w;
                guardFloor = gf; long gt = guardTrips;
                q = Math.Min(q, quality(nt.a, nt.b, nt.c, nt.d));
                guardFloor = double.NegativeInfinity; note_guard("contract", gt);
                if (double.IsNaN(q) || invalid_q(q)) return false;
                if (!(q > old) && !IgnoreQualityForTest && !allowQualityDip) return false;
            }
            if (!linkFirst && !link_ok(u, w)) return false;
            lastContract = "ok";
            if (dry) return true;
            var changed = new List<Index4i>();
            foreach (int id in new List<int>(su)) {
                Index4i t = tets[id];
                remove_tet(id);
                if (idx2(t, w)) continue;
                for (int i = 0; i < 4; ++i) if (t[i] == u) t[i] = w;
                changed.Add(t);
            }
            foreach (Index4i t in changed) add_tet(t);
            Counts["contractions"]++;
            return true;
        }

        /// <summary>
        /// the link condition of the edge (u, w) for an interior u (Dey, Edelsbrunner, Guha, Nekhayev 1999): every vertex, edge and
        /// triangle in the links of both u and w is in the link of (u, w). False if (u, w) is not an edge.
        /// </summary>
        internal bool link_ok(int u, int w)
        {
            List<int> su = vtets[u], sw = vtets[w];
            lkuw.Clear();
            int nEdgeTets = 0;
            foreach (int id in su) {
                if (!idx2(tets[id], w)) continue;
                nEdgeTets++;
                others(tets[id], u, w, out int c, out int d); lkuw.Add(c); lkuw.Add(d);
            }
            if (nEdgeTets == 0) return false;
            // the vertices first: most edges fail there, and that needs none of the sets of edges and triangles
            begin_vertex_marks();
            foreach (int id in sw) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) mark_vertex(t[i]); }
            foreach (int id in su) {
                Index4i t = tets[id];
                if (idx2(t, w)) continue;
                for (int i = 0; i < 4; ++i) if (t[i] != u && vertexMark[t[i]] == vertexStamp && !lkuw.Contains(t[i])) return false;
            }
            lkuwE.Clear(); ew.Clear(); fw.Clear();
            foreach (int id in su) if (idx2(tets[id], w)) { others(tets[id], u, w, out int c, out int d); lkuwE.Add(c < d ? (c, d) : (d, c)); }
            List<int> o = linkOthers;
            foreach (int id in sw) {
                Index4i t = tets[id]; o.Clear();
                for (int i = 0; i < 4; ++i) if (t[i] != w) o.Add(t[i]);
                for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j) ew.Add(o[i] < o[j] ? (o[i], o[j]) : (o[j], o[i]));
                fw.Add(key(o[0], o[1], o[2]));
            }
            foreach (int id in su) {
                Index4i t = tets[id];
                if (idx2(t, w)) continue;
                o.Clear();
                for (int i = 0; i < 4; ++i) if (t[i] != u) o.Add(t[i]);
                for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j) { var k = o[i] < o[j] ? (o[i], o[j]) : (o[j], o[i]); if (ew.Contains(k) && !lkuwE.Contains(k)) return false; }
                if (fw.Contains(key(o[0], o[1], o[2]))) return false;
            }
            return true;
        }

        // the closed ring of vertices around edge (a, b), in order; false if the edge is on the boundary (open ring) or too long
        bool edge_ring(int a, int b)
        {
            ring.Clear(); ringTets.Clear();
            foreach (int id in vtets[a])
                if (tets[id].a == b || tets[id].b == b || tets[id].c == b || tets[id].d == b) ringTets.Add(id);
            int m = ringTets.Count;
            if (m < 3 || m > MaxRing) return false;
            // orient: in the first tet (a, b, c, d) positively oriented with a, b first means the ring goes c -> d around a -> b
            int first = ringTets[0];
            others(tets[first], a, b, out int c, out int d);
            ring.Add(c);
            int cur = first, next = d;
            if (ringUsed.Length < m) ringUsed = new bool[m];
            Array.Clear(ringUsed, 0, m);
            ringUsed[0] = true;
            for (int k = 1; k < m; ++k) {
                ring.Add(next);
                int found = -1;
                for (int n = 0; n < m; ++n) {
                    if (ringUsed[n]) continue;
                    Index4i q = tets[ringTets[n]];
                    if (q.a == next || q.b == next || q.c == next || q.d == next) { found = ringTets[n]; ringUsed[n] = true; break; }
                }
                if (found < 0) return false;            // open ring: a boundary edge
                others(tets[found], a, b, out int x, out int y);
                next = x == next ? y : x;
                cur = found;
            }
            if (next != c) return false;                // not closed
            return true;
        }

        // the two other vertices of tet t (besides a, b), ordered so that (a, b, c, d) is positively oriented as a permutation
        void others(Index4i t, int a, int b, out int c, out int d)
        {
            c = d = -1;
            for (int i = 0; i < 4; ++i) {
                int v = t[i];
                if (v == a || v == b) continue;
                if (c < 0) c = v; else d = v;
            }
            // parity: (a, b, c, d) has the orientation of t if it is an even permutation of t
            if (!even_permutation(t, a, b, c, d)) { int x = c; c = d; d = x; }
        }

        static bool even_permutation(Index4i t, int a, int b, int c, int d)
        {
            int p0 = idx(t, a), p1 = idx(t, b), p2 = idx(t, c), p3 = idx(t, d);
            int inv = (p0 > p1 ? 1 : 0) + (p0 > p2 ? 1 : 0) + (p0 > p3 ? 1 : 0) + (p1 > p2 ? 1 : 0) + (p1 > p3 ? 1 : 0) + (p2 > p3 ? 1 : 0);
            return (inv & 1) == 0;
        }
        static int idx(Index4i t, int v) { return t.a == v ? 0 : t.b == v ? 1 : t.c == v ? 2 : 3; }

        bool try_edge_removal(int a, int b)
        {
            if (!edge_ring(a, b)) return false;
            int m = ring.Count;
            double old = 180;
            foreach (int id in ringTets) old = Math.Min(old, quality(id));
            double none = objective_on() ? double.NegativeInfinity : -1;     // below every quality of a valid tet (the objective's go below -1)
            guardFloor = guard_floor(ringTets); long gt = guardTrips;
            // only a result above old counts, so whatever is not above it need not be told apart; except for the diagnosis (dry), which
            // reports the value, and for the objective, which counts its guard's refusals
            bool all = dry || ReferenceHillClimb || objective_on();
            if (!all) none = old;
            // DP over the ring polygon r0..r(m-1): best[i * m + k] = best min quality triangulating r_i..r_k (k - i >= 2)
            // (kept arrays, row i starts at i * m; an entry is read only after this call has written it)
            if (dpBest.Length < m * m) { dpBest = new double[m * m]; dpSplit = new int[m * m]; }
            double[] best = dpBest; int[] split = dpSplit;
            for (int len = 2; len < m; ++len)
                for (int i = 0; i + len < m; ++i) {
                    int k = i + len;
                    best[i * m + k] = none; split[i * m + k] = -1;
                    for (int j = i + 1; j < k; ++j) {
                        // triangle (r_i, r_j, r_k): the ring runs c -> d with Orient3d(a, b, c, d) > 0, which is clockwise seen from
                        // a, so (r_i, r_j, r_k, b) and (r_k, r_j, r_i, a) are the positive orientations
                        double q = 180;
                        if (j - i >= 2) q = Math.Min(q, best[i * m + j]);
                        if (k - j >= 2) q = Math.Min(q, best[j * m + k]);
                        if (!all && !(q > best[i * m + k])) continue;
                        q = Math.Min(q, quality(ring[i], ring[j], ring[k], b));
                        if (!all && !(q > best[i * m + k])) continue;
                        q = Math.Min(q, quality(ring[k], ring[j], ring[i], a));
                        if (q > best[i * m + k]) { best[i * m + k] = q; split[i * m + k] = j; }
                    }
                }
            guardFloor = double.NegativeInfinity;
            lastDp = best[m - 1];
            if (guardTrips != gt && !(best[m - 1] > old)) note_guard("edge_removal", gt);
            if (!(best[m - 1] > old)) return false;
            if (dry) return true;
            foreach (int id in ringTets) remove_tet(id);
            emit(0, m - 1, m, a, b);
            Counts["edge_removals"]++;
            return true;
        }

        void emit(int i, int k, int m, int a, int b)
        {
            if (k - i < 2) return;
            int j = dpSplit[i * m + k];
            add_tet(new Index4i(ring[i], ring[j], ring[k], b));
            add_tet(new Index4i(ring[k], ring[j], ring[i], a));
            emit(i, j, m, a, b);
            emit(j, k, m, a, b);
        }

        // ---- face removal (2-3) ----

        bool try_face_removal(int id, int i)
        {
            Index4i t = tets[id];
            int e = t[i];
            int f0 = t[Delaunay3.FacetIndices[i, 0]], f1 = t[Delaunay3.FacetIndices[i, 1]], f2 = t[Delaunay3.FacetIndices[i, 2]];
            // the other tet on facet (f0, f1, f2); none for a boundary facet
            int other = -1, d = -1;
            foreach (int k in vtets[f0]) {
                if (k == id) continue;
                Index4i ot = tets[k];
                if (idx2(ot, f1) && idx2(ot, f2)) {
                    other = k;
                    for (int s = 0; s < 4; ++s) if (ot[s] != f0 && ot[s] != f1 && ot[s] != f2) d = ot[s];
                    break;
                }
            }
            if (other < 0) return false;
            double old = Math.Min(quality(id), quality(other));
            guardFloor = objective_on() ? guard_floor(new[] { id, other }) : double.NegativeInfinity; long gt = guardTrips;
            // the outward facet (f0, f1, f2) of t: e is behind it, d in front (Orient3d(f0, f1, f2, d) > 0). New tets around edge
            // (d, e), one per facet edge, oriented as t: (f1, f0, d, e) etc.; all three positive exactly iff the segment de
            // crosses the facet's interior (the 2-3 flip is valid)
            double q0 = quality(f1, f0, d, e), q1 = quality(f2, f1, d, e), q2 = quality(f0, f2, d, e);
            double q = Math.Min(q0, Math.Min(q1, q2));
            guardFloor = double.NegativeInfinity; note_guard("face_removal", gt);
            if (!(q > old)) { lastFace = invalid_q(q) ? "invalid" : "not_better"; return false; }
            if (dry) return true;
            remove_tet(id); remove_tet(other);
            add_tet(new Index4i(f1, f0, d, e)); add_tet(new Index4i(f2, f1, d, e)); add_tet(new Index4i(f0, f2, d, e));
            Counts["face_removals"]++;
            return true;
        }
        static bool idx2(Index4i q, int v) { return q.a == v || q.b == v || q.c == v || q.d == v; }
    }
}
