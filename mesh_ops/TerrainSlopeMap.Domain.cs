// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeMap: the domain, the box minus the design side of the toes, cut at their lateral limits
namespace gs
{
    internal partial class SlopeMap
    {
        // ---------------------------------------------------------------- the domain

        /// <summary>
        /// The box minus the design side of the toes, cut at the lateral limits of open toes (the normal rays at
        /// their ends); false with a reason if the sides of the toes do not agree
        /// </summary>
        public bool BuildDomain(List<List<Vector3d>> toes, List<bool> closed, List<SlopeToe.Sides> sides, AxisAlignedBox2d box,
                                out string why, out Index2i where, double tolerance = 0)
        {
            why = ""; where = new Index2i(-1, -1);
            var pts = new List<Vector2d>();
            pts.Add(box.Min); pts.Add(new Vector2d(box.Max.x, box.Min.y)); pts.Add(box.Max); pts.Add(new Vector2d(box.Min.x, box.Max.y));
            var toeIndex = new List<int>();
            foreach (var t in toes) { toeIndex.Add(pts.Count); foreach (var p in t) pts.Add(p.xy); }
            int nIn = pts.Count;
            Vector2d c = box.Center;
            double S = box.MaxDim;
            pts.Add(new Vector2d(c.x - 10 * S, c.y - 10 * S)); pts.Add(new Vector2d(c.x + 10 * S, c.y - 10 * S)); pts.Add(new Vector2d(c.x, c.y + 10 * S));
            Func<int, int, int, int> orient = (a, b, d) => ExactPredicates.Orient2d(pts[a], pts[b], pts[d]);
            Func<int, int, int, int, int> incircle = (a, b, d, e) => ExactPredicates.InCircle(pts[a], pts[b], pts[d], pts[e]);
            var cdt = new ExactTriangulation2(nIn, nIn + 1, nIn + 2, orient, incircle);
            for (int i = 0; i < nIn; ++i) cdt.InsertPoint(i);
            for (int i = 0; i < 4; ++i) cdt.InsertConstraint(i, (i + 1) % 4);
            var segOf = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var domainSign = new List<int>();
            for (int t = 0; t < toes.Count; ++t) {
                int n = toes[t].Count, m = closed[t] ? n : n - 1;
                int sign;
                if (closed[t]) {
                    bool ccw = polygon_ccw(toes[t]);
                    bool inside = sides[t] == SlopeToe.Sides.Inside;
                    sign = (inside == ccw) ? 1 : -1;
                } else sign = (sides[t] == SlopeToe.Sides.Left) ? 1 : -1;
                domainSign.Add(sign);
                for (int i = 0; i < m; ++i) {
                    int a = toeIndex[t] + i, b = toeIndex[t] + (i + 1) % n;
                    cdt.InsertConstraint(a, b);
                    segOf[key(a, b)] = barToe.Count;
                    barToe.Add(t); barSeg.Add(i); barDomainSign.Add(sign);
                }
            }
            toeBarriers = barToe.Count;
            // open toes whose two end limits are one line, run towards each other (a U with level ends and the slope inside):
            // the limit is the segment between the ends
            var mouth = new bool[toes.Count];
            for (int t = 0; t < toes.Count; ++t) {
                if (closed[t] || ends_face_each_other(toes, closed, t, domainSign[t], S, tolerance) == false) continue;
                int a = toeIndex[t] + toes[t].Count - 1, b = toeIndex[t];
                cdt.InsertConstraint(a, b);
                segOf[key(a, b)] = barToe.Count;
                barToe.Add(t); barSeg.Add(0); barDomainSign.Add(domainSign[t]);
                mouth[t] = true;
                ++mouthBars;
            }
            cdt.MakeDelaunay();

            // faces from the triangles inside the box
            var kv = new int[nIn];
            for (int i = 0; i < nIn; ++i) kv[i] = K.PointVertex(pts[i]);
            var he = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var lineOf = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            foreach (Index3i tri in cdt.Triangles()) {
                if (tri.a >= nIn || tri.b >= nIn || tri.c >= nIn) continue;
                int[] v = { tri.a, tri.b, tri.c };
                if (ExactPredicates.Orient2d(pts[v[0]], pts[v[1]], pts[v[2]]) < 0) { int x = v[1]; v[1] = v[2]; v[2] = x; }
                int f = fEdge.Count;
                fEdge.Add(-1); fLabel.Add(-1); fDomain.Add(false); fClip.Add(0); fQt.Add(-1); fAlive.Add(true); fBox.Add(AxisAlignedBox2d.Empty);
                var hs = new int[3];
                for (int k = 0; k < 3; ++k) {
                    int a = v[k], b = v[(k + 1) % 3];
                    long uk = a < b ? key(a, b) : key(b, a);
                    int line;
                    if (lineOf.TryGetValue(uk, out line) == false) {
                        line = K.PointLine(pts[Math.Min(a, b)], pts[Math.Max(a, b)]);
                        lineOf[uk] = line;
                    }
                    hs[k] = new_half_edge(kv[a], f, line);
                    he[key(a, b)] = hs[k];
                    int bar;
                    if (segOf.TryGetValue(key(a, b), out bar)) { hBar[hs[k]] = bar; hBarSide[hs[k]] = 1; }
                    else if (segOf.TryGetValue(key(b, a), out bar)) { hBar[hs[k]] = bar; hBarSide[hs[k]] = -1; }
                }
                for (int k = 0; k < 3; ++k) { hNext[hs[k]] = hs[(k + 1) % 3]; hPrev[hs[(k + 1) % 3]] = hs[k]; }
                fEdge[f] = hs[0];
            }
            // twins; box edges get twins outside (face -1)
            foreach (var e in he.ToList()) {
                int a = (int)(e.Key >> 32), b = (int)(e.Key & 0xFFFFFFFF);
                int t;
                if (he.TryGetValue(key(b, a), out t)) { hTwin[e.Value] = t; continue; }
                int o = new_half_edge(kv[b], -1, hLine[e.Value]);
                hTwin[e.Value] = o; hTwin[o] = e.Value;
            }
            qt = new LooseQuadtree2d(new AxisAlignedBox2d[] { to_local_outward(box) }, false);
            qt.Remove(0);
            qtFace.Add(-1);
            for (int f = 0; f < fEdge.Count; ++f) qt_update(f);

            foreach (var p in StraightPoints) { p.Vertex = kv[toeIndex[p.Toe] + p.Point]; straightCorners.Add(p.Vertex); }
            // lateral limits: the normal rays at the ends of open toes, each through the toe ends that it passes within rounding
            var limits = new List<OwnLimit>();
            Dictionary<int, Vector2d> limitDir;
            var through = limits_through_ends(toes, closed, domainSign, toeIndex, S, out limitDir);
            for (int t = 0; t < toes.Count; ++t) {
                if (closed[t] || mouth[t]) continue;
                var p = toes[t];
                int n = p.Count;
                Vector2d u0 = (p[1].xy - p[0].xy).Normalized, u1 = (p[n - 1].xy - p[n - 2].xy).Normalized;
                Action<int, Vector2d, int> add = (end, domainDir, seg) => {
                    List<int> ends = through[end];
                    var l = new OwnLimit { Toe = t, Lines = new List<int>(), Ahead = new List<int>() };
                    for (int i = 0; i + 1 < ends.Count; ++i) {
                        Vector2d a = pts[ends[i]], b = pts[ends[i + 1]];
                        l.Lines.Add(K.PointLine(a, b));
                        l.Ahead.Add(K.PointLine(a, a + new Vector2d(-(b.y - a.y), b.x - a.x)));
                        straightCorners.Add(kv[ends[i + 1]]);
                    }
                    // (past the last end as the last of them whose own limit runs the same way, so that both are one line)
                    Vector2d last = pts[ends[ends.Count - 1]], dir = limitDir[ends.Last(q => limitDir[q].Dot(limitDir[end]) > 0)], far = last + 4 * S * dir;
                    l.Lines.Add(K.PointLine(last, far));
                    // ahead of the point: negative side of the line through it and it + perp(dir)
                    l.Ahead.Add(K.PointLine(last, last + 4 * S * new Vector2d(-dir.y, dir.x)));
                    l.Bar = barToe.Count;
                    barToe.Add(t); barSeg.Add(seg); barDomainSign.Add(ExactPredicates.Orient2d(last, far, last + 4 * S * domainDir));
                    for (int i = 0; i < l.Lines.Count; ++i) split_along(l, i);
                    limits.Add(l);
                };
                add(toeIndex[t], u0, 0);
                add(toeIndex[t] + n - 1, -u1, n - 2);
            }

            return set_reach(closed, limits, out why, out where);
        }

        // an end limit of an open toe: the ray along the normal at that end, away from the design side (all of it, also past a toe). Where
        // it passes ends of other toes within rounding (limits_through_ends), the segments through them, then the ray from the last:
        // piece i is on Lines[i], from Ahead[i] to Ahead[i + 1]
        struct OwnLimit
        {
            public int Toe, Bar;
            public List<int> Lines, Ahead;
        }

        bool on_piece(OwnLimit l, int i, int v)
        {
            return K.Side(v, l.Lines[i]) == 0 && K.Side(v, l.Ahead[i]) <= 0 && (i + 1 == l.Lines.Count || K.Side(v, l.Ahead[i + 1]) >= 0);
        }

        // the piece of the limit that the edge from a to b lies on, -1 if none
        int piece_at(OwnLimit l, int a, int b)
        {
            for (int i = 0; i < l.Lines.Count; ++i)
                if (on_piece(l, i, a) && on_piece(l, i, b)) return i;
            return -1;
        }

        // the bar of the first of these limits that half-edge h lies on, -1 if none
        int limit_at(List<OwnLimit> own, int h)
        {
            int a = hOrig[h], b = hOrig[hTwin[h]];
            foreach (var l in own)
                if (piece_at(l, a, b) >= 0) return l.Bar;
            return -1;
        }

        // a segment of toe t itself, or the segment between its ends that limits it (a U with level ends)
        bool own_bar(int t, int h) { return hBar[h] >= 0 && barToe[hBar[h]] == t && hBar[h] < toeBarriers + mouthBars; }

        // The domain is what at least one toe's slope reaches: each toe's slope goes from its slope side up to its own end limits,
        // whatever the end limits and the open toes of the others do (#3891, #4045). Closed toes stop every slope. Faces that some
        // toes do not reach are marked (fClip), and the edge between two faces reached by different toes is a barrier: the surface
        // may step there. False if a toe's own segments and limits do not bound a side of it
        bool set_reach(List<bool> closed, List<OwnLimit> limits, out string why, out Index2i where)
        {
            why = ""; where = new Index2i(-1, -1);
            int nToes = closed.Count, nf = fEdge.Count;
            var ownOf = new List<OwnLimit>[nToes];
            var reach = new bool[nToes][];
            for (int t = 0; t < nToes; ++t) {
                ownOf[t] = limits.Where(l => l.Toe == t).ToList();
                int b = side_conflict(t, ownOf[t]);
                if (b >= 0) {
                    why = $"the sides of the toes do not agree (toe {t}): a region lies on both the slope side and the design side of this toe. Check its side; an open toe's slope is limited by the normals at its two ends, so where they run past each other (a U with the slope inside and ends that are not level) end both arms level or close the toe";
                    where = new Index2i(t, barSeg[b]);
                    return false;
                }
                reach[t] = reached_by(t, ownOf[t], closed);
            }
            var ids = new Dictionary<string, int>();
            for (int f = 0; f < nf; ++f) {
                var not = Enumerable.Range(0, nToes).Where(t => reach[t][f] == false).ToList();
                fDomain[f] = not.Count < nToes;
                if (not.Count == 0 || not.Count == nToes) continue;
                string k = string.Join(",", not);
                int id;
                if (ids.TryGetValue(k, out id) == false) { ids[k] = id = excluded.Count; excluded.Add(new HashSet<int>(not)); }
                fClip[f] = id;
            }
            if (fDomain.Any(d => d) == false) {
                why = "no slope region on the chosen sides";
                return false;
            }
            for (int h = 0; h < hOrig.Count; ++h) {
                int f = hFace[h], g = hFace[hTwin[h]];
                if (hAlive[h] == false || f < 0 || g < 0 || h > hTwin[h] || (hBar[h] >= 0 && hBar[h] < toeBarriers)) continue;
                int bar = -1;
                if (fClip[f] != fClip[g] || fDomain[f] != fDomain[g]) {
                    if (hBar[h] >= 0 && hBar[h] < toeBarriers + mouthBars) bar = hBar[h];
                    for (int t = 0; t < nToes && bar < 0; ++t)
                        if (reach[t][f] != reach[t][g]) bar = limit_at(ownOf[t], h);
                    if (bar < 0) throw new InvalidOperationException("SlopeMap: a toe's reach ends at none of its limits");
                }
                hBar[h] = hBar[hTwin[h]] = bar;
            }
            return true;
        }

        // Toe t by itself: each area between its segments and its end limits, each up to where it first meets the toe or the other
        // limit, lies on one side of all of them. Returns a barrier where it does not, else -1
        int side_conflict(int t, List<OwnLimit> own)
        {
            var limitAt = new Dictionary<int, OwnLimit>();
            for (int i = 0; i < own.Count; ++i)
                foreach (int h in up_to_first_hit(t, own[i], own[1 - i])) limitAt[h] = own[i];
            // 1: h's face lies on the slope side, -1: on the design side, 0: no barrier of this toe
            Func<int, int> side_at = (h) => {
                if (own_bar(t, h)) return hBarSide[h] == barDomainSign[hBar[h]] ? 1 : -1;
                OwnLimit l;
                if (limitAt.TryGetValue(h, out l) == false) return 0;
                int line = l.Lines[piece_at(l, hOrig[h], hOrig[hTwin[h]])];
                foreach (int x in cycle(hFace[h])) {
                    int s = K.Side(hOrig[x], line);
                    if (s != 0) return s == barDomainSign[l.Bar] ? 1 : -1;
                }
                return 0;
            };
            var seen = new bool[fEdge.Count];
            var stack = new Stack<int>();
            for (int f0 = 0; f0 < seen.Length; ++f0) {
                if (seen[f0]) continue;
                stack.Push(f0); seen[f0] = true;
                int side = 0;
                while (stack.Count > 0)
                    foreach (int h in cycle(stack.Pop())) {
                        int s = side_at(h), g = hFace[hTwin[h]];
                        if (s == 0) {
                            if (g >= 0 && seen[g] == false) { seen[g] = true; stack.Push(g); }
                        } else if (side == 0) side = s;
                        else if (side != s) return own_bar(t, h) ? hBar[h] : limitAt[h].Bar;
                    }
            }
            return -1;
        }

        // the half-edges (both of each edge) on limit l of toe t, from the toe's end to the first point on the toe or on its other limit
        List<int> up_to_first_hit(int t, OwnLimit l, OwnLimit other)
        {
            var from = new Dictionary<int, List<int>>();
            var onToe = new HashSet<int>();
            int v = -1;
            for (int h = 0; h < hOrig.Count; ++h) {
                if (hAlive[h] == false) continue;
                int a = hOrig[h];
                if (own_bar(t, h)) { onToe.Add(a); onToe.Add(hOrig[hTwin[h]]); }
                if (piece_at(l, a, hOrig[hTwin[h]]) < 0) continue;
                List<int> at;
                if (from.TryGetValue(a, out at) == false) from[a] = at = new List<int>();
                at.Add(h);
                if (K.Side(a, l.Ahead[0]) == 0) v = a;
            }
            var result = new List<int>();
            for (int last = -1; v >= 0; ) {
                int next = -1;
                foreach (int h in from[v]) if (dest(h) != last) next = h;
                if (next < 0) break;
                result.Add(next); result.Add(hTwin[next]);
                last = v; v = dest(next);
                // (limits that run towards each other on one line do not end each other)
                if (onToe.Contains(v) || Enumerable.Range(0, other.Lines.Count).Any(i => on_piece(other, i, v) && K.Side(last, other.Lines[i]) != 0)) break;
            }
            return result;
        }

        // the faces connected to toe t's slope side without crossing the toe, a closed toe or its own end limits. (A limit is the whole
        // ray here, also past the toe itself: what lies on both sides there is next to the toe, so both are reached)
        bool[] reached_by(int t, List<OwnLimit> own, List<bool> closed)
        {
            var reached = new bool[fEdge.Count];
            var stack = new Stack<int>();
            for (int f = 0; f < fEdge.Count; ++f)
                foreach (int h in cycle(f))
                    if (own_bar(t, h) && hBarSide[h] == barDomainSign[hBar[h]] && reached[f] == false) { reached[f] = true; stack.Push(f); }
            while (stack.Count > 0)
                foreach (int h in cycle(stack.Pop())) {
                    int g = hFace[hTwin[h]];
                    if (g < 0 || reached[g] || own_bar(t, h) || limit_at(own, h) >= 0) continue;
                    if (hBar[h] >= 0 && hBar[h] < toeBarriers && closed[barToe[hBar[h]]]) continue;
                    reached[g] = true; stack.Push(g);
                }
            return reached;
        }

        // Two end limits on one line up to rounding (toes whose ends lie level, facing each other or one behind the other) leave a strip
        // between them of 1e-16 of the size, with slopes of its own: a ridge across it is shorter than a rounding, and the surface or the
        // composite closes over it. So a limit that passes the end of another open toe within rounding, along that toe's own limit,
        // goes through that end. Per end of an open toe (its point's index) the ends its limit goes through, itself first.
        // dirs: the direction of the limit at each end.
        Dictionary<int, List<int>> limits_through_ends(List<List<Vector3d>> toes, List<bool> closed, List<int> domainSign, List<int> toeIndex, double S,
                                                       out Dictionary<int, Vector2d> dirs)
        {
            dirs = new Dictionary<int, Vector2d>();
            var result = new Dictionary<int, List<int>>();
            var at = new Dictionary<int, Vector2d>();
            var length = new Dictionary<int, double>();
            double far = 0;
            for (int t = 0; t < toes.Count; ++t) {
                var p = toes[t];
                int n = p.Count;
                foreach (Vector3d v in p) far = Math.Max(far, Math.Max(Math.Abs(v.x), Math.Abs(v.y)));
                if (closed[t]) continue;
                foreach (int i in new[] { 0, n - 1 }) {
                    Vector2d d = i == 0 ? p[1].xy - p[0].xy : p[n - 1].xy - p[n - 2].xy, run;
                    if (StraightEnds.TryGetValue(new Index2i(t, i), out run)) d = run;
                    Vector2d u = d.Normalized;
                    int id = toeIndex[t] + i;
                    at[id] = p[i].xy; length[id] = d.Length;
                    dirs[id] = domainSign[t] > 0 ? new Vector2d(-u.y, u.x) : new Vector2d(u.y, -u.x);
                }
            }
            // (4e-9 of the size: twice MinFeatureSize, below which vertices merge, of a design near the origin or in a local frame at the
            // default margin; and no finer than the rounding of the coordinates. That rounding over a segment's length turns its normal)
            double rounding = 8 * MathUtil.Epsilon * far, eps = Math.Max(4e-9 * S, rounding);
            foreach (int e in at.Keys.OrderBy(x => x)) {
                Vector2d p = at[e], dir = dirs[e];
                var passed = new List<KeyValuePair<double, int>>();
                foreach (int q in at.Keys) {
                    Vector2d d = at[q] - p;
                    double along = d.Dot(dir);
                    if (!(along > eps) || Math.Abs(d.DotPerp(dir)) > eps + rounding * along / length[e]) continue;
                    if (Math.Abs(dirs[q].DotPerp(dir)) > eps / S + rounding / length[e] + rounding / length[q]) continue;
                    passed.Add(new KeyValuePair<double, int>(along, q));
                }
                var ends = new List<int> { e };
                ends.AddRange(passed.OrderBy(x => x.Key).ThenBy(x => x.Value).Select(x => x.Value));
                result[e] = ends;
            }
            return result;
        }

        // the normals at both ends of open toe t point along the segment between the ends, towards the other end (to within
        // 1e-9 of the size, so that a turned or shifted U counts as the U it is), and no toe crosses that segment
        bool ends_face_each_other(List<List<Vector3d>> toes, List<bool> closed, int t, int sign, double S, double tolerance)
        {
            var p = toes[t];
            int n = p.Count;
            if (n < 3) return false;
            Vector2d a = p[0].xy, b = p[n - 1].xy, d = b - a;
            // (and no finer than the rounding of the coordinates themselves, which a small design far from the origin has)
            double far = Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(a.y)), Math.Max(Math.Abs(b.x), Math.Abs(b.y)));
            double length = d.Length, eps = Math.Max(1e-9 * S, 8 * MathUtil.Epsilon * far);
            if (!(length > eps)) return false;
            Vector2d u0 = (p[1].xy - a).Normalized, u1 = (b - p[n - 2].xy).Normalized;
            // (the normals are perpendicular to the end segments, so they run along d where the segments are perpendicular to it; with each normal towards the other end, both end segments then lie on the
            // slope side of the segment between the ends)
            double past0 = d.Dot(u0), past1 = d.Dot(u1);      // how far each limit passes outside the other end (negative: it meets the toe)
            // (coordinates rounded to millimetres miss by more than eps. Limits that both pass, or both meet the toe, bound the slope by
            // themselves. Any other pair, also one with a limit exactly through the other end, does not, so a miss up to the tolerance is taken as level)
            if (Math.Min(past0, past1) <= eps && Math.Max(past0, past1) >= -eps) eps = Math.Max(eps, tolerance);
            if (Math.Abs(past0) > eps || Math.Abs(past1) > eps) return false;
            Vector2d n0 = sign > 0 ? new Vector2d(-u0.y, u0.x) : new Vector2d(u0.y, -u0.x);
            Vector2d n1 = sign > 0 ? new Vector2d(-u1.y, u1.x) : new Vector2d(u1.y, -u1.x);
            if (!(d.Dot(n0) > 0 && d.Dot(n1) < 0)) return false;
            // (nothing of any toe between the two ends)
            for (int k = 0; k < toes.Count; ++k) {
                int m = toes[k].Count, segments = closed[k] ? m : m - 1;
                for (int i = 0; i < segments; ++i) {
                    Vector2d c0 = toes[k][i].xy, c1 = toes[k][(i + 1) % m].xy;
                    if (k == t && (i == 0 || i == n - 2)) continue;
                    if (segments_meet(a, b, c0, c1)) return false;
                }
            }
            return true;
        }

        static bool segments_meet(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int c0 = ExactPredicates.Orient2d(a, b, c), c1 = ExactPredicates.Orient2d(a, b, d);
            int a0 = ExactPredicates.Orient2d(c, d, a), a1 = ExactPredicates.Orient2d(c, d, b);
            if (c0 == 0 && c1 == 0)
                return Math.Max(Math.Min(a.x, b.x), Math.Min(c.x, d.x)) <= Math.Min(Math.Max(a.x, b.x), Math.Max(c.x, d.x))
                    && Math.Max(Math.Min(a.y, b.y), Math.Min(c.y, d.y)) <= Math.Min(Math.Max(a.y, b.y), Math.Max(c.y, d.y));
            return c0 * c1 <= 0 && a0 * a1 <= 0;
        }

        // the faces split along piece i of the limit (Simplify takes the edges beyond it out again)
        void split_along(OwnLimit l, int i)
        {
            int nf = fEdge.Count;
            for (int f = 0; f < nf; ++f) {
                bool ahead = false, before = i + 1 == l.Ahead.Count;
                foreach (int h in cycle(f)) {
                    ahead |= K.Side(hOrig[h], l.Ahead[i]) < 0;
                    before = before || K.Side(hOrig[h], l.Ahead[i + 1]) > 0;
                }
                int neg, pos, chord;
                if (ahead && before) split_face(f, l.Lines[i], out neg, out pos, out chord);
            }
        }

        internal static bool polygon_ccw(List<Vector3d> p)
        {
            int best = 0;
            for (int i = 1; i < p.Count; ++i)
                if (p[i].x < p[best].x || (p[i].x == p[best].x && p[i].y < p[best].y)) best = i;
            int n = p.Count;
            return ExactPredicates.Orient2d(p[(best + n - 1) % n].xy, p[best].xy, p[(best + 1) % n].xy) > 0;
        }

        static long key(int a, int b) { return ((long)a << 32) | (uint)b; }
    }
}
