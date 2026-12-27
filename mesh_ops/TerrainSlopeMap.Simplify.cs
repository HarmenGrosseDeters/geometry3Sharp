// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeMap: the canonical partition of the labelled domain (Compact, Simplify)
namespace gs
{
    internal partial class SlopeMap
    {
        // ---------------------------------------------------------------- merging during insertion (an alternative construction)

        /// <summary>
        /// merge neighbouring domain faces of one label across non-barrier edges while the union stays convex, starting from the
        /// faces labelled since the last call (an alternative construction: fewer live faces during insertion; after Simplify the
        /// same partition). Returns the number of merges.
        /// </summary>
        public int Compact()
        {
            ordered = null;
            // (only the faces that the pieces inserted since the last call labelled: the rest was compact already)
            touched.Sort();
            int merges = 0, last = -1;
            foreach (int f in touched) {
                if (f == last || in_domain(f) == false) continue;
                last = f;
                for (bool again = true; again;) {
                    again = false;
                    int h0 = fEdge[f], h = h0;
                    do {
                        int t = hTwin[h], g = t >= 0 ? hFace[t] : -1;
                        if (g >= 0 && g != f && hBar[h] < 0 && in_domain(g) && fLabel[g] == fLabel[f] && try_merge(f, g, h)) { again = true; ++merges; break; }
                        h = hNext[h];
                    } while (h != h0);
                }
            }
            touched.Clear();
            return merges;
        }
        /// <summary> record the faces for Compact </summary>
        internal bool Compacting;

        // merge face g into f across the run of their shared edges that contains h (f's half-edge with g behind it), if the
        // union is convex (exact: Orient, or the corner's two edges on one kernel line)
        bool try_merge(int f, int g, int h)
        {
            int s = h, guard = 0;
            while (hFace[hTwin[hPrev[s]]] == g && hPrev[s] != h) { s = hPrev[s]; if (++guard > 100000) return false; }
            int e = s, m = 1;
            while (hFace[hTwin[hNext[e]]] == g && hNext[e] != s) { e = hNext[e]; ++m; if (m > 100000) return false; }
            int shared = 0, nf = 0, ng = 0;
            { int x = fEdge[f]; do { ++nf; if (hFace[hTwin[x]] == g) ++shared; x = hNext[x]; } while (x != fEdge[f]); }
            { int x = fEdge[g]; do { ++ng; x = hNext[x]; } while (x != fEdge[g]); }
            if (shared != m || m >= nf || m >= ng) return false;
            for (int x = s, i = 0; i < m; x = hNext[x], ++i)
                if (hBar[x] >= 0 || hBar[hTwin[x]] >= 0) return false;
            int ts = hTwin[s], te = hTwin[e];
            // (the inner vertices of the run: degree 2, nothing else meets them)
            for (int x = s, i = 0; i + 1 < m; x = hNext[x], ++i)
                if (hNext[hTwin[hNext[x]]] != hTwin[x]) return false;
            int a = hPrev[s], b = hNext[e], c = hPrev[te], d = hNext[ts];
            // the corners of the union at the ends of the run: a then d at the origin of s, c then b at the end of e
            if (on_one_line(a, d) == false && K.Orient(hOrig[a], hOrig[s], hOrig[hTwin[d]]) < 0) return false;
            if (on_one_line(c, b) == false && K.Orient(hOrig[c], hOrig[te], hOrig[hTwin[b]]) < 0) return false;
            for (int x = s, i = 0; i < m; x = hNext[x], ++i) { hAlive[x] = false; hAlive[hTwin[x]] = false; }
            hNext[a] = d; hPrev[d] = a; hNext[c] = b; hPrev[b] = c;
            fEdge[f] = a;
            int y = a;
            do { hFace[y] = f; y = hNext[y]; } while (y != a);
            fAlive[g] = false;
            if (fQt[g] >= 0) { qt.Remove(fQt[g]); fQt[g] = -1; }
            qt_update(f);
            return true;
        }

        /// <summary>
        /// tests: the live half-edges on a barrier with domain faces on both sides. BuildDomain gives the two sides of a barrier
        /// opposite verdicts, so there are none; this makes the barrier checks of Compact redundant with in_domain
        /// </summary>
        internal int BarriersWithDomainOnBothSides()
        {
            int n = 0;
            for (int h = 0; h < hOrig.Count; ++h) {
                if (hAlive[h] == false || hBar[h] < 0) continue;
                if (in_domain(hFace[h]) && in_domain(hFace[hTwin[h]])) ++n;
            }
            return n;
        }

        /// <summary> tests: the partition after Simplify as text (per face in OrderedFaces: label, then the rounded corners) </summary>
        internal string PartitionText()
        {
            var sb = new System.Text.StringBuilder();
            foreach (int f in OrderedFaces()) {
                sb.Append(fLabel[f]);
                foreach (int h in cycle(f)) { Vector2d r = K.Rounded(hOrig[h]); sb.Append(FormattableString.Invariant($" {r.x:R},{r.y:R}")); }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        // ---------------------------------------------------------------- simplification

        /// <summary>
        /// Replace the faces by the canonical partition of the labelled domain, a function of the labels only and not of
        /// the order in which the pieces split the faces (docs/design/TERRAIN_1C_PLAN.md, section 9):
        /// a component (the faces of one label, connected across edges that are no barrier) is cut along a ray from
        /// each of its reflex corners, the extension of the edge into the corner up to the first point of the
        /// component's boundary; each part of a component between the rays is one convex face, and a vertex of degree
        /// two between collinear edges of one barrier (or none) is removed. A convex component is one face. Exact:
        /// Orient and Side only. The faces are then listed in a canonical order (OrderedFaces).
        /// </summary>
        public void Simplify()
        {
            int nf = fEdge.Count;
            // (an end limit with the same slope on both sides is no step)
            for (int h = 0; h < hOrig.Count; ++h)
                if (hAlive[h] && hBar[h] >= toeBarriers && in_domain(hFace[h]) && in_domain(hFace[hTwin[h]]) && fLabel[hFace[h]] == fLabel[hFace[hTwin[h]]])
                    hBar[h] = hBar[hTwin[h]] = -1;
            // the components
            var uf = new int[nf];
            for (int i = 0; i < nf; ++i) uf[i] = i;
            for (int f = 0; f < nf; ++f) {
                if (in_domain(f) == false) continue;
                int h0 = fEdge[f], h = h0;
                do {
                    int g = hFace[hTwin[h]];
                    if (hBar[h] < 0 && g >= 0 && in_domain(g) && fLabel[g] == fLabel[f]) union(uf, f, g);
                    h = hNext[h];
                } while (h != h0);
            }
            comp = new List<int>(nf);
            for (int f = 0; f < nf; ++f) comp.Add(in_domain(f) ? find(uf, f) : -1);
            cut = new HashSet<int>();
            // the reflex corners of their boundaries: (the boundary edge out of the corner, the line of the edge into
            // it, the start of that edge)
            var rays = new List<Index3i>();
            for (int f = 0; f < nf; ++f) {
                if (comp[f] < 0) continue;
                int h0 = fEdge[f], h = h0;
                do {
                    if (separates(h)) {
                        int x = next_boundary(h);
                        if (reflex(h, x)) rays.Add(new Index3i(x, hLine[h], hOrig[h]));
                    }
                    h = hNext[h];
                } while (h != h0);
            }
            foreach (Index3i r in rays) cut_ray(r.a, r.b, r.c);
            RayCount = rays.Count;
            // the parts between the rays: one face each
            nf = fEdge.Count;
            uf = new int[nf];
            for (int i = 0; i < nf; ++i) uf[i] = i;
            for (int f = 0; f < nf; ++f) {
                if (fAlive[f] == false || comp[f] < 0) continue;
                int h0 = fEdge[f], h = h0;
                do {
                    if (separates(h) == false && cut.Contains(h) == false) union(uf, f, hFace[hTwin[h]]);
                    h = hNext[h];
                } while (h != h0);
            }
            var members = new Dictionary<int, List<int>>();
            for (int f = 0; f < nf; ++f) {
                if (fAlive[f] == false || comp[f] < 0) continue;
                int r = find(uf, f);
                List<int> l;
                if (members.TryGetValue(r, out l) == false) { l = new List<int>(); members[r] = l; }
                l.Add(f);
            }
            foreach (var kv in members)
                if (kv.Value.Count > 1) merge_part(kv.Key, kv.Value);
            // the vertices left in the middle of a straight edge
            for (int f = 0; f < nf; ++f) {
                if (fAlive[f] == false || comp[f] < 0) continue;
                for (bool again = true; again;) {
                    again = false;
                    foreach (int h in cycle(f))
                        if (hAlive[h] && hFace[h] == f && try_remove_vertex(h)) again = true;
                }
            }
            comp = null; cut = null;
            ordered = null;
            OrderedFaces();
        }

        /// <summary> Simplify: the number of rays cut (the reflex corners of the components) </summary>
        internal int RayCount;
        /// <summary>
        /// a point of a toe inside a straight stretch, beside its line by the rounding only: no corner. Pieces: those of the stretch. Within
        /// Radius their planes meet in a tangle around the point; Realize takes it as the point
        /// </summary>
        internal sealed class StraightPoint { public int Toe, Point, Vertex; public HashSet<int> Pieces; public double Drop, Radius; }
        List<int> comp;
        HashSet<int> cut;
        List<int> ordered;

        bool in_domain(int f) { return f >= 0 && fAlive[f] && fDomain[f]; }

        static int find(int[] uf, int x)
        {
            while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
            return x;
        }

        // (the smaller root becomes the root: the roots do not depend on the order of the unions)
        static void union(int[] uf, int a, int b)
        {
            a = find(uf, a); b = find(uf, b);
            if (a < b) uf[b] = a; else if (b < a) uf[a] = b;
        }

        int comp_of(int f) { return (f < 0 || f >= comp.Count) ? -1 : comp[f]; }

        // the half-edge lies between two components (a barrier, or another label, or outside the domain)
        bool separates(int h) { return hBar[h] >= 0 || comp_of(hFace[h]) != comp_of(hFace[hTwin[h]]); }

        // the next boundary half-edge of the component after h (around the end of h, through the component's faces)
        int next_boundary(int h)
        {
            int x = hNext[h];
            for (int guard = 0; separates(x) == false; ++guard) {
                if (guard > 100000) throw new InvalidOperationException("SlopeMap: broken boundary");
                x = hNext[hTwin[x]];
            }
            return x;
        }

        // the component's corner between its boundary edges h (u -> v) and x (v -> w) is reflex (the component lies to
        // the left of its boundary: the faces are counter-clockwise); a slit's tip (w = u) is a full turn
        bool reflex(int h, int x)
        {
            int u = hOrig[h], v = hOrig[x], w = hOrig[hTwin[x]];
            if (u == w) return true;
            if (on_one_line(h, x)) return false;
            // (a limit that goes through another toe's end bends there by the rounding only: a ray would leave a sliver beside it)
            if (hBar[h] >= toeBarriers == hBar[x] >= toeBarriers && straightCorners.Contains(v)) return false;
            return K.Orient(u, v, w) < 0;
        }
        List<int> outgoing(int e0)
        {
            var r = outBuffer;
            r.Clear();
            int e = e0;
            bool open = false;
            do {
                r.Add(e);
                if (r.Count > 100000) throw new InvalidOperationException("SlopeMap: broken vertex");
                int t = hTwin[e];
                if (hFace[t] < 0) { open = true; break; }
                e = hNext[t];
            } while (e != e0);
            if (open) {
                e = e0;
                while (hFace[e] >= 0) {
                    e = hTwin[hPrev[e]];
                    if (e == e0) break;
                    r.Add(e);
                    if (r.Count > 100000) throw new InvalidOperationException("SlopeMap: broken vertex");
                }
            }
            return r;
        }

        // the line crosses the face's interior (corners on both sides)
        bool crosses(int f, int line)
        {
            bool neg = false, pos = false;
            int h0 = fEdge[f], h = h0;
            do {
                int s = K.Side(hOrig[h], line);
                if (s < 0) neg = true; else if (s > 0) pos = true;
                if (neg && pos) return true;
                h = hNext[h];
            } while (h != h0);
            return false;
        }

        // Cut the component along the ray from the corner (the origin of x) on the line, away from u, up to the first
        // point of the component's boundary. The faces are convex, so the ray crosses each face it enters along one
        // chord that a split by the whole line makes; at a vertex it goes on in the face that the line crosses there
        // (the face behind holds the chord, and no face has the line through its interior behind the corner: the
        // edge into the corner is there), or along an edge on the line.
        void cut_ray(int x, int line, int u)
        {
            int c = comp_of(hFace[x]);
            int e = x, at = hOrig[x];
            // the points of a line are in the order of CompareXY along it: the ray's direction in that order
            int dir = K.CompareXY(at, u);
            for (int guard = 0; ; ++guard) {
                if (guard > hOrig.Count) throw new InvalidOperationException("SlopeMap: ray");
                List<int> outs = outgoing(e);
                if (guard > 0)
                    foreach (int o in outs) if (separates(o)) return;
                int ahead = -1, along = -1;
                foreach (int o in outs) {
                    int f = hFace[o];
                    if (comp_of(f) != c) continue;
                    if (crosses(f, line)) { ahead = f; break; }
                    int w = hOrig[hTwin[o]];
                    if (along < 0 && K.Side(w, line) == 0 && K.CompareXY(w, at) == dir) along = o;
                }
                if (ahead >= 0) {
                    int neg, pos, chord;
                    split_face(ahead, line, out neg, out pos, out chord);
                    while (comp.Count < fEdge.Count) comp.Add(c);
                    cut.Add(chord); cut.Add(hTwin[chord]);
                    int a0 = hOrig[chord], a1 = hOrig[hTwin[chord]];
                    if (a0 == at) { at = a1; e = hTwin[chord]; }
                    else if (a1 == at) { at = a0; e = chord; }
                    else throw new InvalidOperationException("SlopeMap: ray chord");
                    continue;
                }
                if (along < 0 || separates(along)) throw new InvalidOperationException("SlopeMap: ray");
                cut.Add(along); cut.Add(hTwin[along]);
                at = hOrig[hTwin[along]];
                e = hTwin[along];
            }
        }

        // the faces of a part (convex, simply connected) become the face 'rep': its boundary half-edges linked in one
        // cycle, the half-edges inside removed
        void merge_part(int rep, List<int> faces)
        {
            Func<int, bool> bound = (h) => separates(h) || cut.Contains(h);
            var boundary = new List<int>();
            foreach (int f in faces)
                foreach (int h in cycle(f)) {
                    if (bound(h)) boundary.Add(h);
                    else hAlive[h] = false;
                }
            var next = new Dictionary<int, int>(boundary.Count);
            foreach (int h in boundary) {
                int x = hNext[h];
                for (int guard = 0; bound(x) == false; ++guard) {
                    if (guard > 100000) throw new InvalidOperationException("SlopeMap: broken part");
                    x = hNext[hTwin[x]];
                }
                next[h] = x;
            }
            int h0 = boundary[0], y = h0, count = 0;
            do {
                int z = next[y];
                hNext[y] = z; hPrev[z] = y; hFace[y] = rep;
                ++count;
                y = z;
            } while (y != h0 && count <= boundary.Count);
            if (count != boundary.Count)
                throw new InvalidOperationException("SlopeMap: a part is not simply connected");
            foreach (int f in faces) if (f != rep) fAlive[f] = false;
            fEdge[rep] = h0;
        }

        /// <summary>
        /// the domain faces in a canonical order (their corners from the lowest in CompareXY, compared in turn, then the
        /// label), each face's cycle starting at its lowest corner: after Simplify, a function of the partition only
        /// </summary>
        public List<int> OrderedFaces()
        {
            if (ordered != null) return ordered;
            var faces = new List<int>();
            for (int f = 0; f < fEdge.Count; ++f) {
                if (in_domain(f) == false) continue;
                int best = fEdge[f];
                foreach (int h in cycle(f))
                    if (K.CompareXY(hOrig[h], hOrig[best]) < 0) best = h;
                fEdge[f] = best;
                faces.Add(f);
            }
            faces.Sort((a, b) => {
                if (a == b) return 0;
                int ha = fEdge[a], hb = fEdge[b];
                do {
                    int c = K.CompareXY(hOrig[ha], hOrig[hb]);
                    if (c != 0) return c;
                    ha = hNext[ha]; hb = hNext[hb];
                } while (ha != fEdge[a] && hb != fEdge[b]);
                if (ha == fEdge[a] && hb != fEdge[b]) return -1;
                if (hb == fEdge[b] && ha != fEdge[a]) return 1;
                if (fLabel[a] != fLabel[b]) return fLabel[a].CompareTo(fLabel[b]);
                return a.CompareTo(b);
            });
            ordered = faces;
            return ordered;
        }

        // the half-edges x and y lie on the same line of the kernel (both ends of every half-edge lie exactly on its line:
        // the crossings of a split are on both lines, a chord is on the splitting line, and a merge or a vertex removal
        // keeps the lines of the edges it keeps), so their ends are exactly collinear
        bool on_one_line(int x, int y) { return hLine[x] >= 0 && hLine[x] == hLine[y]; }

        // h: v -> w in a face; v of degree 2 (its two edges are h and the twin of hPrev[h]) and straight: remove it
        bool try_remove_vertex(int h)
        {
            if (removable(h) == false) return false;
            int p = hPrev[h];
            int t = hTwin[h], tp = hTwin[p];        // t: w -> v, tp: v -> u
            int w = hOrig[t];
            int f = hFace[h], g = hFace[t];
            // keep p (u -> v becomes u -> w) and its twin tp (v -> u becomes w -> u)
            int hn = hNext[h], tn = hPrev[t];
            hNext[p] = hn; hPrev[hn] = p;
            hOrig[tp] = w;
            if (tn >= 0) { hNext[tn] = tp; hPrev[tp] = tn; }
            hAlive[h] = false; hAlive[t] = false;
            if (f >= 0 && fEdge[f] == h) fEdge[f] = p;
            if (g >= 0 && fEdge[g] == t) fEdge[g] = tp;
            return true;
        }

        bool removable(int h)
        {
            int p = hPrev[h];
            int v = hOrig[h];
            int t = hTwin[h], tp = hTwin[p];        // t: w -> v, tp: v -> u
            if (hFace[h] < 0) return false;
            if (hFace[t] < 0 || hFace[tp] < 0) {
                // on the box boundary: both edges on it (nothing is outside)
                if (hFace[t] >= 0 || hFace[tp] >= 0) return false;
            } else if (hNext[t] != tp) return false;       // another edge at v
            if (hBar[h] != hBar[p]) return false;
            int u = hOrig[p], w = hOrig[t];
            if (on_one_line(p, h) == false && K.Orient(u, v, w) != 0) return false;
            return true;
        }

        /// <summary>
        /// tests: what makes the faces no canonical partition after Simplify ("" if nothing): a domain face that is not
        /// strictly convex at a corner (exact), or a vertex that Simplify removes
        /// </summary>
        internal string CanonicalProblem()
        {
            // the links: every live half-edge of a domain face in one cycle of that face, twins paired
            var inCycle = new HashSet<int>();
            foreach (int f in OrderedFaces()) {
                foreach (int h in cycle(f)) {
                    if (hAlive[h] == false) return $"face {f}: a dead half-edge in its cycle";
                    if (hFace[h] != f) return $"face {f}: a half-edge of face {hFace[h]} in its cycle";
                    if (hPrev[hNext[h]] != h) return $"face {f}: next and prev disagree";
                    if (hTwin[hTwin[h]] != h || hOrig[hTwin[h]] != hOrig[hNext[h]]) return $"face {f}: a twin does not match";
                    if (inCycle.Add(h) == false) return $"face {f}: a half-edge twice";
                }
            }
            for (int h = 0; h < hOrig.Count; ++h)
                if (hAlive[h] && in_domain(hFace[h]) && inCycle.Contains(h) == false) return $"half-edge {h} of face {hFace[h]} is in no cycle";
            foreach (int f in OrderedFaces()) {
                var c = cycle(f);
                bool turns = false;
                for (int i = 0; i < c.Count; ++i) {
                    int o = K.Orient(hOrig[c[i]], hOrig[c[(i + 1) % c.Count]], hOrig[c[(i + 2) % c.Count]]);
                    if (o < 0) return $"face {f} is not convex";
                    if (o > 0) turns = true;
                    if (removable(c[i])) return $"face {f}: a vertex of degree 2 on a straight edge";
                }
                if (turns == false) return $"face {f} has no area";
            }
            return "";
        }
    }
}
