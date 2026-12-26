// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary>
    /// The planar map of the slope envelope (docs/design/TERRAIN_1A_PLAN.md): convex faces in a half-edge structure,
    /// each labelled with a plane (the cap, or a plane of a toe piece). Faces are split along lines of the exact kernel
    /// only, so neighbouring faces share their vertices. All decisions are exact (ExactSlopeKernel); approximations
    /// serve the bounding boxes and a conservative prefilter only.
    /// </summary>
    internal sealed class SlopeMap
    {
        readonly ExactSlopeKernel K;

        // half-edges
        readonly List<int> hOrig = new List<int>(), hTwin = new List<int>(), hNext = new List<int>(), hPrev = new List<int>(),
            hFace = new List<int>(), hLine = new List<int>(), hBar = new List<int>(), hBarSide = new List<int>();
        // faces
        readonly List<int> fEdge = new List<int>(), fLabel = new List<int>(), fQt = new List<int>();
        // the box of each face in the quadtree (as of its last qt_update)
        readonly List<AxisAlignedBox2d> fBox = new List<AxisAlignedBox2d>();
        readonly List<bool> fDomain = new List<bool>(), fAlive = new List<bool>();
        // several toes: those whose slope does not reach the face (it lies beyond the toe or its own end limits), as
        // an index into excluded; 0: every toe reaches it
        readonly List<int> fClip = new List<int>();
        readonly List<HashSet<int>> excluded = new List<HashSet<int>>() { new HashSet<int>() };
        readonly List<bool> hAlive = new List<bool>();
        LooseQuadtree2d qt;
        readonly List<int> qtFace = new List<int>();
        // barriers: the toe segments in order (barrier id = piece index), then the lateral rays
        readonly List<int> barToe = new List<int>(), barSeg = new List<int>(), barDomainSign = new List<int>();
        int toeBarriers, mouthBars;      // (the toe segments, then the segments between the ends of a U with level ends)
        // plane -> piece (-1: the cap)
        readonly Dictionary<int, int> owner = new Dictionary<int, int>();

        public SlopeMap(ExactSlopeKernel kernel) { K = kernel; }
        /// <summary>
        /// an upper bound of the gradient of every plane handed to the map so far (the cap and the pieces' planes, from the
        /// kernel's enclosures of their normals): the prefilter's error of a label's height at an approximate corner
        /// </summary>
        public double MaxGradient { get; private set; }

        void bound_gradients(List<int> planes)
        {
            foreach (int p in planes) MaxGradient = Math.Max(MaxGradient, K.GradientBound(p));
        }
        public int FaceCount { get { return fEdge.Count; } }
        /// <summary> tests and benchmarks: the calls of split_face so far </summary>
        internal long SplitCalls;

        // ---------------------------------------------------------------- structure

        int new_half_edge(int orig, int face, int line)
        {
            hAlive.Add(true);
            hOrig.Add(orig); hTwin.Add(-1); hNext.Add(-1); hPrev.Add(-1); hFace.Add(face); hLine.Add(line); hBar.Add(-1); hBarSide.Add(0);
            return hOrig.Count - 1;
        }

        int dest(int h) { return hOrig[hTwin[h]]; }

        List<int> cycle(int f)
        {
            var c = new List<int>(8);
            int h0 = fEdge[f], h = h0;
            do { c.Add(h); h = hNext[h]; if (c.Count > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (h != h0);
            return c;
        }

        Vector2d to_local(Vector2d p)
        {
            Vector2d o = K.Origin;
            return (o.x == 0 && o.y == 0) ? p : new Vector2d(p.x - o.x, p.y - o.y);
        }

        internal AxisAlignedBox2d to_local_outward(AxisAlignedBox2d b)
        {
            Vector2d o = K.Origin;
            if (o.x == 0 && o.y == 0) return b;
            double minX = ExactSlopeKernel.ExactDifference(b.Min.x, o.x) ? b.Min.x - o.x : ExactInterval.Down(b.Min.x - o.x);
            double minY = ExactSlopeKernel.ExactDifference(b.Min.y, o.y) ? b.Min.y - o.y : ExactInterval.Down(b.Min.y - o.y);
            double maxX = ExactSlopeKernel.ExactDifference(b.Max.x, o.x) ? b.Max.x - o.x : ExactInterval.Up(b.Max.x - o.x);
            double maxY = ExactSlopeKernel.ExactDifference(b.Max.y, o.y) ? b.Max.y - o.y : ExactInterval.Up(b.Max.y - o.y);
            return new AxisAlignedBox2d(minX, minY, maxX, maxY);
        }

        AxisAlignedBox2d face_box(int f)
        {
            var b = AxisAlignedBox2d.Empty;
            int h0 = fEdge[f], h = h0, guard = 0;
            do { b.Contain(K.ApproxLocal(hOrig[h])); h = hNext[h]; if (++guard > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (h != h0);
            b.Expand(1e-9 * (b.MaxDim + Math.Max(Math.Max(Math.Abs(b.Min.x), Math.Abs(b.Max.x)), Math.Max(Math.Abs(b.Min.y), Math.Abs(b.Max.y)))));
            return b;
        }

        void qt_update(int f) { qt_set(f, face_box(f)); }

        void qt_set(int f, AxisAlignedBox2d box)
        {
            if (fQt[f] >= 0) qt.Remove(fQt[f]);
            fBox[f] = box;
            int id = qt.Insert(box);
            while (qtFace.Count <= id) qtFace.Add(-1);
            qtFace[id] = f;
            fQt[f] = id;
        }

        // split the edge h (and its twin) at vertex v, which lies on its line strictly between its ends
        void split_edge(int h, int v)
        {
            int t = hTwin[h];
            int h2 = new_half_edge(v, hFace[h], hLine[h]);
            int t2 = new_half_edge(v, hFace[t], hLine[t]);
            hBar[h2] = hBar[h]; hBarSide[h2] = hBarSide[h];
            hBar[t2] = hBar[t]; hBarSide[t2] = hBarSide[t];
            // (Simplify: a ray's chord split by a later ray stays a cut)
            if (cut != null) {
                if (cut.Contains(h)) cut.Add(h2);
                if (cut.Contains(t)) cut.Add(t2);
            }
            // h: u -> v, h2: v -> w; t: w -> v, t2: v -> u
            int hn = hNext[h], tn = hNext[t];
            hNext[h] = h2; hPrev[h2] = h; hNext[h2] = hn; if (hn >= 0) hPrev[hn] = h2;
            hNext[t] = t2; hPrev[t2] = t; hNext[t2] = tn; if (tn >= 0) hPrev[tn] = t2;
            hTwin[h] = t2; hTwin[t2] = h;
            hTwin[h2] = t; hTwin[t] = h2;
        }

        /// <summary>
        /// split face f by the line: neg is the part where the line's sign is negative, pos the rest (either -1 if
        /// the line does not cut f; all zero counts as pos). chord: the new half-edge in neg (-1 if no cut).
        /// </summary>
        readonly List<int> splitCycle = new List<int>();
        int[] splitSigns = new int[64], splitSigns2 = new int[64];

        bool split_face(int f, int line, out int neg, out int pos, out int chord)
        {
            neg = -1; pos = -1; chord = -1;
            SplitCalls++;
            // (most calls do not cut: the signs first, into reused buffers, the same predicates as before)
            List<int> c = splitCycle;
            c.Clear();
            { int h0 = fEdge[f], x = h0; do { c.Add(x); x = hNext[x]; if (c.Count > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (x != h0); }
            int n = c.Count;
            if (splitSigns.Length < n) splitSigns = new int[2 * n];
            int[] s = splitSigns;
            bool anyNeg = false, anyPos = false;
            for (int i = 0; i < n; ++i) {
                s[i] = K.Side(hOrig[c[i]], line);
                if (s[i] < 0) anyNeg = true;
                if (s[i] > 0) anyPos = true;
            }
            if (anyNeg == false) { pos = f; return false; }
            if (anyPos == false) { neg = f; return false; }
            // (c is reused buffers' content: copy the cycle, which split_edge below changes; the signs s stay as they are, the buffer is not
            // touched before the loop below ends. A clone of s copied the whole buffer, which grows with the largest face ever seen)
            c = new List<int>(c);
            // split the edges whose ends are strictly on both sides
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                if (s[i] * s[j] < 0) {
                    int v = K.Crossing(hLine[c[i]], line);
                    if (v < 0) throw new InvalidOperationException("SlopeMap: parallel crossing");
                    split_edge(c[i], v);
                }
            }
            c = cycle(f);
            n = c.Count;
            if (splitSigns2.Length < n) splitSigns2 = new int[2 * n];
            s = splitSigns2;
            for (int i = 0; i < n; ++i) s[i] = K.Side(hOrig[c[i]], line);
            // the two zero vertices: z1 between the negative and the positive run, z2 after the positive run
            int i1 = -1, i2 = -1;
            for (int i = 0; i < n; ++i) {
                if (s[i] != 0) continue;
                int prev = s[(i + n - 1) % n], next = s[(i + 1) % n];
                if (prev < 0 && next > 0) i1 = i;
                else if (prev > 0 && next < 0) i2 = i;
            }
            if (i1 < 0 || i2 < 0)
                throw new InvalidOperationException("SlopeMap: face is not convex");
            int z1out = c[i1], z1in = c[(i1 + n - 1) % n], z2out = c[i2], z2in = c[(i2 + n - 1) % n];
            int g = fEdge.Count;
            fEdge.Add(-1); fLabel.Add(fLabel[f]); fDomain.Add(fDomain[f]); fClip.Add(fClip[f]); fQt.Add(-1); fAlive.Add(true); fBox.Add(AxisAlignedBox2d.Empty);
            int n1 = new_half_edge(hOrig[z1out], f, line);      // z1 -> z2, in neg (f)
            int n2 = new_half_edge(hOrig[z2out], g, line);      // z2 -> z1, in pos (g)
            hTwin[n1] = n2; hTwin[n2] = n1;
            hNext[z1in] = n1; hPrev[n1] = z1in; hNext[n1] = z2out; hPrev[z2out] = n1;
            hNext[z2in] = n2; hPrev[n2] = z2in; hNext[n2] = z1out; hPrev[z1out] = n2;
            fEdge[f] = n1;
            fEdge[g] = n2;
            int h = n2;
            do { hFace[h] = g; h = hNext[h]; } while (h != n2);
            qt_update(f);
            qt_update(g);
            neg = f; pos = g; chord = n1;
            return true;
        }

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

        public void LabelDomain(int cap)
        {
            owner[cap] = -1;
            MaxGradient = Math.Max(MaxGradient, K.GradientBound(cap));
            for (int f = 0; f < fEdge.Count; ++f) fLabel[f] = fDomain[f] ? cap : -1;
        }

        // ---------------------------------------------------------------- inserting a piece

        /// <summary>
        /// the faces where F_k = max of the piece's planes is lower than their label get the piece's planes
        /// (ties keep the earlier label). A, B: the piece's (lowered) end points; zmin, slb: F_k &gt;= zmin + slb * distance
        /// to the segment (the prefilter); reach: no effect beyond it.
        /// </summary>
        public void InsertPiece(int k, List<int> strip, List<int> fanA, List<double> angA, List<int> fanB, List<double> angB,
                                Vector3d A, Vector3d B, double zmin, double slb, AxisAlignedBox2d reach, double theta, int toe = -1)
        {
            ordered = null;
            foreach (int p in strip) owner[p] = k;
            foreach (int p in fanA) owner[p] = k;
            foreach (int p in fanB) owner[p] = k;
            // (the labels a face can have: the cap and the planes of the pieces inserted so far, this one's included)
            bound_gradients(strip); bound_gradients(fanA); bound_gradients(fanB);
            AxisAlignedBox2d reachLoc = to_local_outward(reach);
            Vector2d aLoc = to_local(A.xy), bLoc = to_local(B.xy);
            var hits = hitBuffer;
            hits.Clear();
            qt.QueryRectangle(reachLoc, hits);
            // (the live domain faces of the hits, each once, in ascending id: a stamp per face instead of Distinct and OrderBy)
            if (faceStamp.Length < fEdge.Count) Array.Resize(ref faceStamp, 2 * fEdge.Count);
            ++stampNow;
            var faces = faceBuffer;
            faces.Clear();
            foreach (int id in hits) {
                int f = qtFace[id];
                if (f >= 0 && fAlive[f] && fDomain[f] && faceStamp[f] != stampNow && excluded[fClip[f]].Contains(toe) == false) { faceStamp[f] = stampNow; faces.Add(f); }
            }
            faces.Sort();
            var relevant = new List<int>();
            foreach (int f in faces) {
                int label = fLabel[f];
                // the same prefilter on the face's box first (no cycle): the box's highest corner bounds the plane over
                // the face from above, its distance to the segment bounds the face's from below, so it skips no face
                // the test below keeps; except a face narrower than the rounding, whose approximate corners are one
                // point: the polygon test below takes its distance as 0 (a degenerate polygon counts as containing the
                // segment's end), the box (which contains the face, its expansion exceeds the error of Approx) does not
                {
                    AxisAlignedBox2d bb = fBox[f];
                    double upperB = double.MinValue;
                    for (int i = 0; i < 4; ++i) { Vector2d q = bb.GetCorner(i); upperB = Math.Max(upperB, K.ApproxHeightLocal(label, q.x, q.y)); }
                    double dminB = box_segment_distance(bb, aLoc, bLoc);
                    double lowerB = zmin + slb * dminB;
                    double sizeB = bb.Diagonal.Length;
                    if (NoPrefilters == false && lowerB > upperB + 1e-9 * (Math.Abs(upperB) + Math.Abs(lowerB) + slb * (sizeB + dminB)))
                        continue;
                }
                var pos = prefilterPos;
                pos.Clear(); prefilterVerts.Clear();
                { int h0 = fEdge[f], h = h0; do { pos.Add(K.ApproxLocal(hOrig[h])); prefilterVerts.Add(hOrig[h]); h = hNext[h]; } while (h != h0); }
                // prefilter (conservative): F_k over the face is at least zmin + slb * dmin, with the corners' error
                double upper = double.MinValue;
                foreach (var q in pos) upper = Math.Max(upper, K.ApproxHeightLocal(label, q.x, q.y));
                if (NoPrefilters == false && prefilter_skips(pos, upper, zmin, slb, aLoc, bLoc, MaxGradient))
                    continue;
                relevant.Clear();
                relevant.AddRange(strip);
                add_sector(relevant, fanB, angB, B.xy, pos, theta);
                add_sector(relevant, fanA, angA, A.xy, pos, theta);
                set_sectors(strip, theta, fanB, angB, B.xy, fanA, angA, A.xy);
                insert_into(f, label, relevant);
            }
        }

        /// <summary>
        /// the second prefilter of InsertPiece (conservative): a face with the approximate corners pos, whose label is at
        /// most 'upper' at them, is skipped if the piece (at least zmin + slb x the distance to the segment AB) is higher
        /// everywhere on it. The corners are within e = 4e-12 (|x| + |y|) (+ the smallest double) of the exact ones
        /// (ExactSlopeKernel.Approx / ApproxLocal): the distance is taken e shorter, and the label's height at a corner may be off by
        /// maxGradient x e. Without both, a face smaller than e (at an apex where many planes meet) was skipped by its
        /// approximate distance alone, although the piece is lower there, and differently at different scales
        /// </summary>
        internal static bool prefilter_skips(List<Vector2d> pos, double upper, double zmin, double slb, Vector2d A, Vector2d B, double maxGradient)
        {
            double e = 0;
            foreach (var q in pos) e = Math.Max(e, Math.Abs(q.x) + Math.Abs(q.y));
            e = 4e-12 * e + double.Epsilon;
            double dmin = poly_segment_distance(pos, A, B);
            double lowerF = zmin + slb * Math.Max(0, dmin - e);
            double size = 0;
            foreach (var q in pos) size = Math.Max(size, q.Distance(pos[0]));
            return lowerF > upper + maxGradient * e + 1e-9 * (Math.Abs(upper) + Math.Abs(lowerF) + slb * (size + dmin));
        }

        /// <summary>
        /// A convex polygon piece (a ramp's road part, docs/internal/design/TERRAIN_RAMPS.md): F = max(the road plane, the walls'
        /// strip planes, the corner fans), which is the road plane on the polygon and its slope cone outside. The faces
        /// where F is lower than their label get its planes, as InsertPiece does; the road plane is owned by roadOwner,
        /// the wall planes by wallOwner. zmin, slb: F &gt;= zmin + slb * distance to the polygon (its box bounds the
        /// distance from below, the prefilter); reach: no effect beyond it.
        /// </summary>
        public void InsertPolygonPiece(int roadOwner, int wallOwner, int roadPlane, List<int> walls, List<Vector2d> apexes,
                                       List<List<int>> fans, List<List<double>> angles, AxisAlignedBox2d polyBox, double zmin,
                                       double slb, AxisAlignedBox2d reach, double theta)
        {
            InsertPolygonPiece(roadOwner, wallOwner, roadPlane, walls, apexes, fans, angles, polyBox, zmin, slb, reach, theta, null);
        }

        /// <summary> InsertPolygonPiece with the polygon (counter-clockwise, its corners: apexes) for the distance prefilter </summary>
        public void InsertPolygonPiece(int roadOwner, int wallOwner, int roadPlane, List<int> walls, List<Vector2d> apexes,
                                       List<List<int>> fans, List<List<double>> angles, AxisAlignedBox2d polyBox, double zmin,
                                       double slb, AxisAlignedBox2d reach, double theta, List<Vector2d> polygon)
        {
            ordered = null;
            owner[roadPlane] = roadOwner;
            foreach (int p in walls) owner[p] = wallOwner;
            foreach (var l in fans) foreach (int p in l) owner[p] = wallOwner;
            // (the labels a face can have include these planes from now on)
            bound_gradients(new List<int> { roadPlane }); bound_gradients(walls); foreach (var l in fans) bound_gradients(l);
            AxisAlignedBox2d reachLoc = to_local_outward(reach);
            AxisAlignedBox2d polyBoxLoc = to_local_outward(polyBox);
            List<Vector2d> polygonLoc = null;
            if (polygon != null) {
                if (K.Origin.x == 0 && K.Origin.y == 0) polygonLoc = polygon;
                else {
                    polygonLoc = new List<Vector2d>(polygon.Count);
                    for (int i = 0; i < polygon.Count; ++i) polygonLoc.Add(to_local(polygon[i]));
                }
            }
            var hits = hitBuffer;
            hits.Clear();
            qt.QueryRectangle(reachLoc, hits);
            if (faceStamp.Length < fEdge.Count) Array.Resize(ref faceStamp, 2 * fEdge.Count);
            ++stampNow;
            var faces = faceBuffer;
            faces.Clear();
            foreach (int id in hits) {
                int f = qtFace[id];
                if (f >= 0 && fAlive[f] && fDomain[f] && faceStamp[f] != stampNow) { faceStamp[f] = stampNow; faces.Add(f); }
            }
            faces.Sort();
            var relevant = new List<int>();
            foreach (int f in faces) {
                int label = fLabel[f];
                AxisAlignedBox2d bb = fBox[f];
                double upperB = double.MinValue;
                for (int i = 0; i < 4; ++i) { Vector2d q = bb.GetCorner(i); upperB = Math.Max(upperB, K.ApproxHeightLocal(label, q.x, q.y)); }
                // (the distance of the boxes is at most the distance of the face to the polygon)
                double dx = Math.Max(Math.Max(polyBoxLoc.Min.x - bb.Max.x, bb.Min.x - polyBoxLoc.Max.x), 0);
                double dy = Math.Max(Math.Max(polyBoxLoc.Min.y - bb.Max.y, bb.Min.y - polyBoxLoc.Max.y), 0);
                double dminB = Math.Sqrt(dx * dx + dy * dy);
                double lowerB = zmin + slb * dminB;
                if (NoPrefilters == false && lowerB > upperB + 1e-9 * (Math.Abs(upperB) + Math.Abs(lowerB) + slb * (bb.Diagonal.Length + polyBoxLoc.Diagonal.Length + dminB)))
                    continue;
                var pos = prefilterPos;
                pos.Clear(); prefilterVerts.Clear();
                { int h0 = fEdge[f], h = h0; do { pos.Add(K.ApproxLocal(hOrig[h])); prefilterVerts.Add(hOrig[h]); h = hNext[h]; } while (h != h0); }
                if (polygonLoc != null && NoPrefilters == false) {
                    // the prefilter on the face's approximate corners (as InsertPiece's): the distance of the face to the
                    // polygon taken e shorter, the label's heights at the corners off by at most MaxGradient e
                    double upper = double.MinValue, e = 0;
                    foreach (var q in pos) { upper = Math.Max(upper, K.ApproxHeightLocal(label, q.x, q.y)); e = Math.Max(e, Math.Abs(q.x) + Math.Abs(q.y)); }
                    e = 4e-12 * e + double.Epsilon;
                    double dmin = poly_poly_distance(pos, polygonLoc);
                    double lowerF = zmin + slb * Math.Max(0, dmin - e);
                    double size = 0;
                    foreach (var q in pos) size = Math.Max(size, q.Distance(pos[0]));
                    if (lowerF > upper + MaxGradient * e + 1e-9 * (Math.Abs(upper) + Math.Abs(lowerF) + slb * (size + polyBoxLoc.Diagonal.Length + dmin)))
                        continue;
                }
                relevant.Clear();
                relevant.Add(roadPlane);
                relevant.AddRange(walls);
                for (int i = 0; i < apexes.Count; ++i) add_sector(relevant, fans[i], angles[i], apexes[i], pos, theta);
                sectorFixed.Clear(); sectorFixed.Add(roadPlane); sectorFixed.AddRange(walls);
                sectorFans.Clear();
                for (int i = 0; i < apexes.Count; ++i) sectorFans.Add((fans[i], angles[i], apexes[i]));
                sectorTheta = theta;
                insert_into(f, label, relevant);
            }
        }

        // the distance of two convex counter-clockwise polygons (approximate, as poly_segment_distance): 0 if one contains a
        // corner of the other or their edges cross
        static double poly_poly_distance(List<Vector2d> a, List<Vector2d> b)
        {
            foreach (Vector2d p in a) if (inside_convex(b, p)) return 0;
            foreach (Vector2d p in b) if (inside_convex(a, p)) return 0;
            double d = double.MaxValue;
            for (int i = 0; i < b.Count; ++i) {
                double di = poly_segment_distance(a, b[i], b[(i + 1) % b.Count]);
                if (di == 0) return 0;
                d = Math.Min(d, di);
            }
            return d;
        }

        static bool inside_convex(List<Vector2d> poly, Vector2d p)
        {
            if (poly.Count < 3) return false;
            for (int i = 0; i < poly.Count; ++i)
                if (cross(poly[(i + 1) % poly.Count] - poly[i], p - poly[i]) < 0) return false;
            return true;
        }

        readonly List<int> hitBuffer = new List<int>(), faceBuffer = new List<int>();
        int[] faceStamp = new int[0];
        int stampNow;
        readonly List<Vector2d> prefilterPos = new List<Vector2d>();
        readonly List<int> prefilterVerts = new List<int>();

        internal void add_sector(List<int> relevant, List<int> fan, List<double> ang, Vector2d apex, List<Vector2d> pos, double theta)
        {
            if (fan.Count == 0) return;
            if (NoPrefilters) { relevant.AddRange(fan); return; }
            Vector2d apexLoc = to_local(apex);
            double refAngle = double.NaN, lo = 0, hi = 0;
            for (int i = 0; i < pos.Count; ++i) {
                Vector2d q = pos[i];
                Vector2d d = q - apexLoc;
                // (a corner at the apex (exact) has no direction: the corners next to it bound the face's. A corner near
                // it: its approximate position (within 1e-12 of its coordinates, ApproxLocal) gives its direction within
                // 0.1 theta only from a distance of 1e-11 / theta of the coordinates; nearer, all of the fan)
                if (d.x == 0 && d.y == 0 && K.IsAt(prefilterVerts[i], apex)) continue;
                double near = 1e-11 * (Math.Abs(q.x) + Math.Abs(q.y) + Math.Abs(apexLoc.x) + Math.Abs(apexLoc.y)) / theta;
                if (d.Length < near) { relevant.AddRange(fan); return; }
                double a = CoreMath.Atan2(d.y, d.x);
                if (double.IsNaN(refAngle)) { refAngle = a; continue; }
                double r = wrap(a - refAngle);
                lo = Math.Min(lo, r); hi = Math.Max(hi, r);
            }
            if (double.IsNaN(refAngle)) { relevant.AddRange(fan); return; }
            if (hi - lo > Math.PI - 4 * theta) { relevant.AddRange(fan); return; }
            // centred on the sector, so that the window never wraps (its half width is below pi / 2 + 2 theta)
            double mid = refAngle + 0.5 * (lo + hi), half = 0.5 * (hi - lo) + 2 * theta;
            // (and the first plane beyond each end of the window: the fan's planes are tangent planes of one cone at the apex, so
            // in a direction the highest is the nearest in angle on either side. Where the fan has a gap wider than the margin
            // (the design side between its end planes, or directions left out next to a wall), the nearest one lies outside the
            // window, and leaving it out lowered the piece there: #1530)
            int below = -1, above = -1;
            double dBelow = double.MaxValue, dAbove = double.MaxValue;
            for (int i = 0; i < fan.Count; ++i) {
                double w = wrap(ang[i] - mid);
                if (Math.Abs(w) <= half) { relevant.Add(fan[i]); continue; }
                // (beyond the upper end: w - half > 0 going up from mid; beyond the lower end: going down)
                double up = w > half ? w - half : w + 2 * Math.PI - half, down = w < -half ? -half - w : 2 * Math.PI - half - w;
                if (up < dAbove) { dAbove = up; above = i; }
                if (down < dBelow) { dBelow = down; below = i; }
            }
            if (above >= 0) relevant.Add(fan[above]);
            if (below >= 0 && below != above) relevant.Add(fan[below]);
        }


        static double wrap(double a)
        {
            while (a > Math.PI) a -= 2 * Math.PI;
            while (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }

        // the distance of the box to the segment ab (0 if they meet), approximate as poly_segment_distance
        static double box_segment_distance(AxisAlignedBox2d box, Vector2d a, Vector2d b)
        {
            if (box.Contains(a) || box.Contains(b)) return 0;
            double d = Math.Min(point_box_distance(box, a), point_box_distance(box, b));
            var s = new Segment2d(a, b);
            for (int i = 0; i < 4; ++i) {
                Vector2d p = box.GetCorner(i), q = box.GetCorner((i + 1) % 4);
                if (segments_cross(a, b, p, q)) return 0;
                d = Math.Min(d, Math.Sqrt(s.DistanceSquared(p)));
            }
            return d;
        }

        static double point_box_distance(AxisAlignedBox2d box, Vector2d p)
        {
            double dx = Math.Max(Math.Max(box.Min.x - p.x, p.x - box.Max.x), 0), dy = Math.Max(Math.Max(box.Min.y - p.y, p.y - box.Max.y), 0);
            return Math.Sqrt(dx * dx + dy * dy);
        }

        static double poly_segment_distance(List<Vector2d> poly, Vector2d a, Vector2d b)
        {
            // inside (convex, counter-clockwise): 0
            bool inside = true;
            for (int i = 0; i < poly.Count && inside; ++i) {
                Vector2d p = poly[i], q = poly[(i + 1) % poly.Count];
                if (cross(q - p, a - p) < 0) inside = false;
            }
            if (inside) return 0;
            double d = double.MaxValue;
            var s = new Segment2d(a, b);
            for (int i = 0; i < poly.Count; ++i) {
                var e = new Segment2d(poly[i], poly[(i + 1) % poly.Count]);
                d = Math.Min(d, Math.Sqrt(s.DistanceSquared(poly[i])));
                d = Math.Min(d, Math.Sqrt(e.DistanceSquared(a)));
                d = Math.Min(d, Math.Sqrt(e.DistanceSquared(b)));
                if (segments_cross(a, b, poly[i], poly[(i + 1) % poly.Count])) return 0;
            }
            return d;
        }

        static double cross(Vector2d u, Vector2d v) { return u.x * v.y - u.y * v.x; }

        static bool segments_cross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double o1 = cross(b - a, c - a), o2 = cross(b - a, d - a), o3 = cross(d - c, a - c), o4 = cross(d - c, b - c);
            return o1 * o2 <= 0 && o3 * o4 <= 0;
        }

        // the sector context of the piece being inserted (InsertPiece, InsertPolygonPiece): the planes every part takes, the fans
        readonly List<int> sectorFixed = new List<int>();
        readonly List<(List<int> fan, List<double> ang, Vector2d apex)> sectorFans = new List<(List<int>, List<double>, Vector2d)>();
        double sectorTheta;
        /// <summary> tests: filter the planes per part of a face by its sector (default); false: every part takes every plane of the face </summary>
        internal bool PartSectors = true;
        /// <summary> tests: no prefilter and no fan sectors in the insertion (every face the reach box meets is clipped exactly with every plane: the reference labels) </summary>
        internal bool NoPrefilters;

        void set_sectors(List<int> strip, double theta, List<int> fanB, List<double> angB, Vector2d b, List<int> fanA, List<double> angA, Vector2d a)
        {
            sectorFixed.Clear(); sectorFixed.AddRange(strip);
            sectorFans.Clear();
            sectorFans.Add((fanB, angB, b)); sectorFans.Add((fanA, angA, a));
            sectorTheta = theta;
        }

        readonly List<int> partPlanes = new List<int>();

        bool part_allows(Dictionary<int, HashSet<int>> allowed, int g, int p)
        {
            if (PartSectors == false) return true;
            HashSet<int> set;
            if (allowed.TryGetValue(g, out set) == false) {
                var pos = prefilterPos;
                pos.Clear(); prefilterVerts.Clear();
                { int h0 = fEdge[g], h = h0; do { pos.Add(K.ApproxLocal(hOrig[h])); prefilterVerts.Add(hOrig[h]); h = hNext[h]; } while (h != h0); }
                partPlanes.Clear();
                partPlanes.AddRange(sectorFixed);
                foreach (var fa in sectorFans) add_sector(partPlanes, fa.fan, fa.ang, fa.apex, pos, sectorTheta);
                set = new HashSet<int>(partPlanes);
                allowed[g] = set;
            }
            return set.Contains(p);
        }

        void insert_into(int f, int label, List<int> planes)
        {
            // W = f ∩ {P_j < label for all j}, clipped virtually first, so that f is only split if W is not empty
            // (the corners and the lines of the edges from them, walked in place into lists of the right size)
            int n = 0;
            { int h0 = fEdge[f], h = h0; do { ++n; h = hNext[h]; if (n > 100000) throw new InvalidOperationException("SlopeMap: broken cycle"); } while (h != h0); }
            var verts = new List<int>(n + 2);
            var elines = new List<int>(n + 2);
            { int h0 = fEdge[f], h = h0; do { verts.Add(hOrig[h]); elines.Add(hLine[h]); h = hNext[h]; } while (h != h0); }
            // (a plane the same as the label's, a line that is zero everywhere: F_k equals the label where it is the
            // maximum; the lower plane id wins the tie, so that the labels do not depend on the order of the pieces)
            var applied = new List<int>();
            int tied = int.MaxValue;
            foreach (int p in planes) {
                int line = K.PlaneLine(p, label);
                int r = clip(ref verts, ref elines, line);
                if (r < 0)
                    return;     // empty
                if (r == 0) { tied = Math.Min(tied, p); continue; }
                applied.Add(line);
            }
            if (tied < int.MaxValue && tied > label)
                return;
            // replay the lines that bound W, in order
            var bounding = new HashSet<int>(elines);
            int cur = f;
            foreach (int line in applied) {
                if (bounding.Contains(line) == false) continue;
                int neg, pos, chord;
                split_face(cur, line, out neg, out pos, out chord);
                if (neg < 0) throw new InvalidOperationException("SlopeMap: replay");
                cur = neg;
            }
            // W gets the maximum of the planes (incremental: the parts where the next plane is higher)
            var parts = new List<int>() { cur };
            fLabel[cur] = planes[0];
            // (each part takes only the planes that can be the piece's maximum on it: the fixed ones and the fan planes of its own
            // sector, add_sector on the part's corners. A part lies in the face, so its window lies in the face's, and a fan plane
            // outside the part's window is below one inside it there: the maximum, and so every label, is the same as with all
            // planes; only the splits by planes that lose at once are left out)
            var allowed = new Dictionary<int, HashSet<int>>();
            for (int i = 1; i < planes.Count; ++i) {
                int p = planes[i];
                var next = new List<int>();
                foreach (int g in parts) {
                    if (part_allows(allowed, g, p) == false) { next.Add(g); continue; }
                    int neg, pos, chord;
                    if (split_face(g, K.PlaneLine(p, fLabel[g]), out neg, out pos, out chord)) allowed.Remove(g);
                    if (neg >= 0) next.Add(neg);
                    if (pos >= 0) {
                        // all zero: the same plane, the lower id
                        if (neg >= 0 || all_positive(pos, K.PlaneLine(p, fLabel[pos])))
                            fLabel[pos] = p;
                        else
                            fLabel[pos] = Math.Min(p, fLabel[pos]);
                        next.Add(pos);
                    }
                }
                parts = next;
            }
            if (Compacting) touched.AddRange(parts);
        }

        bool all_positive(int f, int line)
        {
            bool any = false;
            foreach (int h in cycle(f)) {
                int s = K.Side(hOrig[h], line);
                if (s < 0) return false;
                if (s > 0) any = true;
            }
            return any;
        }

        // keep the part of the polygon where the line is negative or zero: -1 if no corner is negative (nothing is
        // left, or a line zero at every corner, of two planes that are the same, which leaves the polygon as it is: 0)
        int clip(ref List<int> verts, ref List<int> elines, int line)
        {
            int n = verts.Count;
            var s = new int[n];
            bool anyNeg = false, anyPos = false;
            for (int i = 0; i < n; ++i) {
                s[i] = K.Side(verts[i], line);
                if (s[i] < 0) anyNeg = true; else if (s[i] > 0) anyPos = true;
            }
            if (anyNeg == false) return anyPos ? -1 : 0;
            if (anyPos == false) return 1;
            // (vertex, line of the edge from it) of the part where the line is negative or zero
            var nv = new List<int>(n + 2); var nl = new List<int>(n + 2);
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                if (s[i] <= 0) {
                    nv.Add(verts[i]);
                    nl.Add((s[j] > 0 && s[i] == 0) ? line : elines[i]);    // leaving at a vertex on the line: along it
                    if (s[i] < 0 && s[j] > 0) {
                        nv.Add(K.Crossing(elines[i], line));               // leaving inside the edge
                        nl.Add(line);
                    }
                } else if (s[j] < 0) {
                    nv.Add(K.Crossing(elines[i], line));                   // entering inside the edge
                    nl.Add(elines[i]);
                }
            }
            verts = nv; elines = nl;
            return 1;
        }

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

        // the faces insert_into labelled since the last Compact (while Compacting)
        readonly List<int> touched = new List<int>();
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

        // the toe ends that the end limits of other toes go through (limits_through_ends)
        readonly HashSet<int> straightCorners = new HashSet<int>();
        /// <summary> planes that are one plane (the strips of the segments of a straight stretch): the first of them, for OutLabels </summary>
        public Dictionary<int, int> SamePlane = new Dictionary<int, int>();
        List<int> distinct_planes(List<int> l)
        {
            if (SamePlane.Count == 0) return l;
            return l.Select(p => { int q; return SamePlane.TryGetValue(p, out q) ? q : p; }).Distinct().ToList();
        }
        /// <summary>
        /// a point of a toe inside a straight stretch, beside its line by the rounding only: no corner. Pieces: those of the stretch. Within
        /// Radius their planes meet in a tangle around the point; Realize takes it as the point
        /// </summary>
        internal sealed class StraightPoint { public int Toe, Point, Vertex; public HashSet<int> Pieces; public double Drop, Radius; }
        internal List<StraightPoint> StraightPoints = new List<StraightPoint>();
        /// <summary> per end (toe, point) of an open toe that a straight stretch of several segments ends at: the stretch, first to last point </summary>
        internal Dictionary<Index2i, Vector2d> StraightEnds = new Dictionary<Index2i, Vector2d>();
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

        // the half-edges out of the origin of e (all of them: around the box boundary from one outside half-edge to
        // the other)
        readonly List<int> outBuffer = new List<int>();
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
                    OutLabels.Add(distinct_planes(sectorLabels[sector]));
                    return o;
                }
                if (outId.TryGetValue(r, out o)) return o;
                double z = double.MaxValue;
                foreach (int l in labelsAt[r]) z = MathUtil.MinExact(z, K.Height(l, r.x, r.y, lower));     // (the output height: one zero on every runtime)
                o = mesh.AppendVertex(new Vector3d(r.x, r.y, fill ? -z : z));
                outId[r] = o;
                OutLabels.Add(distinct_planes(labelsAt[r]));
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

        // the positions around the points inside straight stretches go to them (StraightPoint): only corners of the stretch's own planes, on no
        // other barrier than the two segments at the point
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
            List<double> xs = at.Select(kv => kv.Key.x).ToList();
            foreach (Vector2d p in labelsAt.Keys.OrderBy(p => p.x).ThenBy(p => p.y).ToList()) {
                int i = xs.BinarySearch(p.x - most);
                for (i = i < 0 ? ~i : i; i < at.Count && xs[i] <= p.x + most; ++i) {
                    Vector2d q = at[i].Key;
                    StraightPoint s = at[i].Value;
                    if (p == q || p.Distance(q) > s.Radius || labelsAt[p].All(l => s.Pieces.Contains(owner[l])) == false) continue;
                    List<int> bp, bq;
                    if (barriersAt.TryGetValue(p, out bp) && (barriersAt.TryGetValue(q, out bq) == false || bp.All(b => bq.Contains(b)) == false)) continue;
                    repOf[p] = q;
                    foreach (int l in labelsAt[p]) if (labelsAt[q].Contains(l) == false) labelsAt[q].Add(l);
                    break;
                }
            }
        }

        /// <summary> Realize: per vertex of the mesh, the planes of its faces, and whether it lies on a toe or a lateral limit </summary>
        public readonly List<List<int>> OutLabels = new List<List<int>>();
        public readonly List<bool> OnBarrier = new List<bool>();
        /// <summary> Realize: the barriers (toe segments first, then the lateral limits) through each rounded position on one </summary>
        public readonly Dictionary<Vector2d, List<int>> BarriersAt = new Dictionary<Vector2d, List<int>>();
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

        /// <summary>
        /// Repair of needles: a triangle thinner than minAltitude has its longest edge flipped if the two new triangles
        /// are proper (the old diagonal's ends strictly on both sides of the new one, exact; counter-clockwise when the
        /// old ones are, and the exact check of every triangle afterwards catches any other) and the thinner of them is thicker than the thinner of the two old ones; both
        /// take the piece (group) of the thicker old triangle. A face of the map narrower than the rounding (two creases
        /// that meet at an angle of 1e-12, from nearly coplanar tangent planes of neighbouring apexes) can only be
        /// triangulated into needles; across its sides the flips remove them. Vertices do not move; the exact check of
        /// every triangle decides afterwards. Each triangle carries a bound of its deviation from the realization (0 for
        /// the realized ones): a flip changes the surface most at the crossing X of the two diagonals, by
        /// |z_ab(X) - z_cd(X)|, so the new triangles get the larger bound of the old two plus that (and the rounding of
        /// its evaluation); a flip whose bound would exceed maxDeviation is not made (the share reserved for it,
        /// TerrainSlopeDesign.MergeShare and RepairLambda). The new
        /// triangles are checked against the thicker old triangle's piece; reaching less than w into a neighbouring
        /// piece, they may be steeper than that piece's spec allows only within the reserved shares. Returns the number
        /// of flips.
        /// </summary>
        public static int FlipNeedles(DMesh3 mesh, double minAltitude, double maxDeviation)
        {
            int refused;
            double largest;
            return FlipNeedles(mesh, minAltitude, maxDeviation, out refused, out largest);
        }

        /// <summary>
        /// FlipNeedles; refusedForBound counts the flips refused because their deviation bound exceeds maxDeviation, and
        /// largestRefusedBound is the largest of those bounds (0 if none)
        /// </summary>
        internal static int FlipNeedles(DMesh3 mesh, double minAltitude, double maxDeviation, out int refusedForBound, out double largestRefusedBound)
        {
            refusedForBound = 0; largestRefusedBound = 0;
            int count = 0;
            var dev = new Dictionary<int, double>();
            Func<int, double> devOf = (x) => { double v; return dev.TryGetValue(x, out v) ? v : 0; };
            for (int pass = 0; pass < 64; ++pass) {
                int flips = 0;
                var needles = mesh.TriangleIndices().Where(t => tri_altitude(mesh, t) < minAltitude).ToList();
                needles.Sort();
                foreach (int t in needles) {
                    if (mesh.IsTriangle(t) == false || tri_altitude(mesh, t) >= minAltitude) continue;
                    Index3i tv = mesh.GetTriangle(t);
                    Index3i te = mesh.GetTriEdges(t);
                    // the longest edge
                    int best = -1;
                    double bl = -1;
                    for (int j = 0; j < 3; ++j) {
                        double l = mesh.GetVertex(tv[j]).xy.Distance(mesh.GetVertex(tv[(j + 1) % 3]).xy);
                        if (l > bl) { bl = l; best = j; }
                    }
                    int e = te[best];
                    if (mesh.IsBoundaryEdge(e)) continue;
                    Index2i et = mesh.GetEdgeT(e);
                    int t2 = et.a == t ? et.b : et.a;
                    Index2i ev = mesh.GetEdgeV(e);
                    Index2i ov = mesh.GetEdgeOpposingV(e);
                    Vector2d a = mesh.GetVertex(ev.a).xy, b = mesh.GetVertex(ev.b).xy, c = mesh.GetVertex(ov.a).xy, d = mesh.GetVertex(ov.b).xy;
                    // the new triangles (c, d, b) and (d, c, a) in some orientation: both must be strictly on one side
                    int o1 = ExactPredicates.Orient2d(c, d, a), o2 = ExactPredicates.Orient2d(c, d, b);
                    if (o1 == 0 || o2 == 0 || o1 == o2) continue;
                    double before = Math.Min(tri_altitude(mesh, t), tri_altitude(mesh, t2));
                    double after = Math.Min(altitude(c, d, a), altitude(c, d, b));
                    if (!(after > before)) continue;
                    double change = diagonal_change(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), mesh.GetVertex(ov.a), mesh.GetVertex(ov.b));
                    double bound = ExactInterval.Up(Math.Max(devOf(t), devOf(t2)) + change);    // (rounded up: an upper bound)
                    if (!(bound <= maxDeviation)) { refusedForBound++; if (bound > largestRefusedBound) largestRefusedBound = bound; continue; }
                    int group = tri_altitude(mesh, t) >= tri_altitude(mesh, t2) ? mesh.GetTriangleGroup(t) : mesh.GetTriangleGroup(t2);
                    DMesh3.EdgeFlipInfo info;
                    if (mesh.FlipEdge(e, out info) != MeshResult.Ok) continue;
                    mesh.SetTriangleGroup(info.t0, group);
                    mesh.SetTriangleGroup(info.t1, group);
                    dev[info.t0] = bound; dev[info.t1] = bound;
                    flips++;
                }
                count += flips;
                if (flips == 0) break;
            }
            return count;
        }

        // |z on ab - z on cd| at the crossing of the diagonals ab and cd of a convex quad (an upper bound of the change
        // of the surface by the flip), exact and rounded up: in doubles the crossing of nearly parallel diagonals (the
        // case of two needles on one long edge) is off by eps / sin of their angle, far more than ulps of z.
        // z1 - z2 = N / den with den = u x w, N = (a.z - c.z) den + (r x w)(b.z - a.z) - (r x u)(d.z - c.z)
        internal static double diagonal_change(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Func<double, ExactDyadic> E = ExactDyadic.Of;
            if (MathUtil.IsFinite(a.x + a.y + a.z + b.x + b.y + b.z + c.x + c.y + c.z + d.x + d.y + d.z) == false)
                return double.MaxValue;
            ExactDyadic ux = E(b.x) - E(a.x), uy = E(b.y) - E(a.y), wx = E(d.x) - E(c.x), wy = E(d.y) - E(c.y);
            ExactDyadic rx = E(c.x) - E(a.x), ry = E(c.y) - E(a.y);
            ExactDyadic den = ux * wy - uy * wx;
            if (den.Sign == 0) return double.MaxValue;
            ExactDyadic n = (E(a.z) - E(c.z)) * den + (rx * wy - ry * wx) * (E(b.z) - E(a.z)) - (rx * uy - ry * ux) * (E(d.z) - E(c.z));
            if (n.Sign == 0) return 0;
            double q = Math.Abs(ExactDyadic.Quotient(n, den));
            // (rounded to nearest: one step up is above the exact value)
            double ch = ExactInterval.Up(q);
            return MathUtil.IsFinite(ch) ? ch : double.MaxValue;
        }

        /// <summary> the XY altitude of a triangle (twice its area over its longest edge; 0 if degenerate) </summary>
        internal static double TriangleAltitude(DMesh3 mesh, int t) { return tri_altitude(mesh, t); }

        static double tri_altitude(DMesh3 mesh, int t)
        {
            Index3i tv = mesh.GetTriangle(t);
            return altitude(mesh.GetVertex(tv.a).xy, mesh.GetVertex(tv.b).xy, mesh.GetVertex(tv.c).xy);
        }

        /// <summary>
        /// Repair (TERRAIN.md 5.4): collapse the edges shorter than minLength, shortest first, onto the end whose planes
        /// contain the other end's planes, so the triangles stay in their cells; vertices on the toe or a lateral limit
        /// are only removed onto another such vertex, and (barriersAt) over more than cornerMove only onto one that is on all of its barriers.
        /// Where the surface steps, all sides of the step go together ('height': of a vertex, for a side that ends there). Returns the number of collapses.
        /// </summary>
        public static int CollapseShortEdges(DMesh3 mesh, List<List<int>> labels, List<bool> onBarrier, double minLength)
        {
            return CollapseShortEdges(mesh, labels, onBarrier, minLength, null);
        }

        /// <summary>
        /// CollapseShortEdges, appending the collapses made to 'made' (the kept and the removed end in XY, in order), for
        /// ReplayCollapses on a realization with the same vertices in XY (another lowering λ: the lengths are in 3D, so
        /// they move with z, and the decisions are made once per build, TERRAIN.md 5.4)
        /// </summary>
        internal static int CollapseShortEdges(DMesh3 mesh, List<List<int>> labels, List<bool> onBarrier, double minLength, List<Vector2d[]> made,
                                               Func<int, double> height = null, Dictionary<Vector2d, List<int>> barriersAt = null, double cornerMove = 0)
        {
            int count = 0;
            var steps = step_vertices(mesh);
            for (bool again = true; again;) {
                again = false;
                var edges = mesh.EdgeIndices().Select(e => new KeyValuePair<double, int>(edge_length(mesh, e), e))
                    .Where(kv => kv.Key < minLength).OrderBy(kv => kv.Key).ThenBy(kv => kv.Value).ToList();
                foreach (var kv in edges) {
                    int e = kv.Value;
                    if (mesh.IsEdge(e) == false) continue;
                    Index2i ev = mesh.GetEdgeV(e);
                    foreach (var pair in new[] { new Index2i(ev.a, ev.b), new Index2i(ev.b, ev.a) }) {
                        int keep = pair.a, remove = pair.b;
                        if (labels[remove].All(l => labels[keep].Contains(l)) == false) continue;
                        if (onBarrier[remove] && onBarrier[keep] == false) continue;
                        if (collapse_keeps_shapes(mesh, keep, remove, minLength) == false) continue;
                        DMesh3.EdgeCollapseInfo info;
                        Vector3d kp = mesh.GetVertex(keep);
                        Vector2d rp = mesh.GetVertex(remove).xy;
                        // (a corner of the domain that goes takes the area beside its other barrier with it, up to its move times that barrier's length)
                        List<int> br, bk;
                        if (barriersAt != null && kp.xy.Distance(rp) > cornerMove && barriersAt.TryGetValue(rp, out br) && (barriersAt.TryGetValue(kp.xy, out bk) == false || br.All(x => bk.Contains(x)) == false)) continue;
                        List<int> other;
                        if (steps.TryGetValue(rp, out other) && other.All(w => {
                            if (w == remove) return true;
                            int k = neighbour_at(mesh, w, kp.xy);
                            if (k < 0) return height != null && collapse_keeps_shapes(mesh, keep, w, minLength);
                            return labels[w].All(l => labels[k].Contains(l)) && collapse_keeps_shapes(mesh, k, w, minLength);
                        }) == false) continue;
                        if (mesh.CollapseEdge(keep, remove, out info) == MeshResult.Ok) {
                            mesh.SetVertex(keep, kp);
                            collapse_other_sides(mesh, steps, keep, remove, kp.xy, rp, height);
                            if (made != null) made.Add(new[] { kp.xy, rp });
                            count++;
                            again = true;
                            break;
                        }
                    }
                }
            }
            return count;
        }

        // where the surface steps, each side has its own vertex at a place, and the composite takes a step only from equal edges on both sides:
        // the places with more than one vertex
        static Dictionary<Vector2d, List<int>> step_vertices(DMesh3 mesh)
        {
            var first = new Dictionary<Vector2d, int>();
            var steps = new Dictionary<Vector2d, List<int>>();
            foreach (int v in mesh.VertexIndices()) {
                Vector2d p = mesh.GetVertex(v).xy;
                int f;
                List<int> l;
                if (first.TryGetValue(p, out f) == false) { first[p] = v; continue; }
                if (steps.TryGetValue(p, out l) == false) steps[p] = l = new List<int> { f };
                l.Add(v);
            }
            return steps;
        }

        static int neighbour_at(DMesh3 mesh, int v, Vector2d p)
        {
            foreach (int n in mesh.VtxVerticesItr(v)) if (mesh.GetVertex(n).xy == p) return n;
            return -1;
        }

        // 'remove' at rp has gone to 'keep' at kp: the vertices of the other sides at rp go there too, into their neighbour there, or where
        // that side has no vertex there (it ends at rp) they move, onto the lowest of their planes ('height', mirrored for fill)
        static void collapse_other_sides(DMesh3 mesh, Dictionary<Vector2d, List<int>> steps, int keep, int remove, Vector2d kp, Vector2d rp,
                                         Func<int, double> height)
        {
            List<int> other, there;
            if (steps.TryGetValue(rp, out other) == false) return;
            steps.Remove(rp);
            if (steps.TryGetValue(kp, out there) == false) steps[kp] = there = new List<int> { keep };
            foreach (int w in other) {
                if (w == remove) continue;
                int k = neighbour_at(mesh, w, kp);
                Vector3d p = k >= 0 ? mesh.GetVertex(k) : Vector3d.Zero;
                DMesh3.EdgeCollapseInfo info;
                if (k >= 0 && mesh.CollapseEdge(k, w, out info) == MeshResult.Ok) { mesh.SetVertex(k, p); continue; }
                if (k >= 0 || height == null) continue;
                mesh.SetVertex(w, new Vector3d(kp.x, kp.y, mesh.GetVertex(w).z));
                mesh.SetVertex(w, new Vector3d(kp.x, kp.y, height(w)));
                there.Add(w);
            }
        }

        /// <summary>
        /// The collapses of CollapseShortEdges again, on a realization with the same vertices in XY: each the edge
        /// between the vertices at the recorded ends, in order, onto the kept one (its position kept). Returns the
        /// number made (fewer if an edge is not there; the exact check of every triangle decides).
        /// </summary>
        internal static int ReplayCollapses(DMesh3 mesh, List<Vector2d[]> made, Func<int, double> height = null)
        {
            var at = new Dictionary<Vector2d, int>();
            foreach (int v in mesh.VertexIndices()) at[mesh.GetVertex(v).xy] = v;
            var steps = step_vertices(mesh);
            int count = 0;
            foreach (Vector2d[] c in made) {
                int keep = -1, remove;
                if (at.TryGetValue(c[1], out remove) == false) continue;
                List<int> sides;
                if (steps.TryGetValue(c[1], out sides) == false) keep = neighbour_at(mesh, remove, c[0]);
                else
                    foreach (int v in sides) {
                        int k = neighbour_at(mesh, v, c[0]);
                        if (k >= 0) { keep = k; remove = v; break; }
                    }
                if (keep < 0) continue;
                Vector3d kp = mesh.GetVertex(keep);
                DMesh3.EdgeCollapseInfo info;
                if (mesh.CollapseEdge(keep, remove, out info) != MeshResult.Ok) continue;
                mesh.SetVertex(keep, kp);
                collapse_other_sides(mesh, steps, keep, remove, c[0], c[1], height);
                at.Remove(c[1]);
                count++;
            }
            return count;
        }

        /// <summary> the height of a vertex of a realization: the lowest of its planes, lowered by 'lower' (as Realize) </summary>
        internal Func<int, double> HeightOf(DMesh3 mesh, double lower, bool fill)
        {
            return v => {
                Vector3d p = mesh.GetVertex(v);
                double z = double.MaxValue;
                foreach (int l in OutLabels[v]) z = MathUtil.MinExact(z, K.Height(l, p.x, p.y, lower));
                return fill ? -z : z;
            };
        }

        static double edge_length(DMesh3 m, int e)
        {
            Index2i ev = m.GetEdgeV(e);
            return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
        }

        // (in XY: the band merge's decisions do not depend on the lowering λ, which moves z only)
        // an upper bound of |a - b| (each step rounded up: the difference, its square, the sum, the root; exactly 0 for
        // a = b). Scales bitwise with 2^k away from subnormals
        internal static double distance_up(Vector2d a, Vector2d b)
        {
            double dx = a.x - b.x, dy = a.y - b.y;
            dx = dx == 0 ? 0 : ExactInterval.Up(Math.Abs(dx));
            dy = dy == 0 ? 0 : ExactInterval.Up(Math.Abs(dy));
            double sx = dx == 0 ? 0 : ExactInterval.Up(dx * dx), sy = dy == 0 ? 0 : ExactInterval.Up(dy * dy);
            double sum = sx + sy;
            if (sum == 0) return 0;
            return ExactInterval.Up(Math.Sqrt(ExactInterval.Up(sum)));
        }

        static double edge_length_xy(DMesh3 m, int e)
        {
            Index2i ev = m.GetEdgeV(e);
            return m.GetVertex(ev.a).xy.Distance(m.GetVertex(ev.b).xy);
        }

        /// <summary>
        /// The targeted merge of the band (TERRAIN.md 5.4, "Repair of the band") on a realization: see the static
        /// overload; the heights are the planes' at 'lower' (as Realize).
        /// </summary>
        internal int BandMerge(DMesh3 mesh, double maxLength, double lower, bool fill, Func<int, bool> fails, out double merged)
        {
            return BandMerge(mesh, OutLabels, OnBarrier, (l, x, y) => K.Height(l, x, y, lower), maxLength, fill, fails, out merged);
        }

        /// <summary>
        /// The targeted merge of the band: an edge with XY length at most maxLength (at most MinFeatureSize, so both its
        /// triangles are needles: a triangle's altitude is at most its shortest edge), whose ends are on no barrier and
        /// have different plane sets (a near-quadruple point, which CollapseShortEdges may not collapse, or nested sets
        /// that it left: it refuses a collapse that shrinks a thin altitude, and it measures in 3D), is collapsed onto one end (more labels first, then x,
        /// then y). The kept vertex takes the union of the plane sets and the lowest of those planes at its XY
        /// ('height', mirrored for fill). Made only if every other triangle of the removed vertex stays counter-clockwise,
        /// the link condition holds, and no original position merged into the removed vertex (its own and those merged
        /// into it before) moves by more than maxLength in XY (an upper bound of the distance, rounded up): chains (clusters of triple points) are merged, the
        /// cumulative move of every position capped by maxLength. Passes until one merges nothing (each merge removes a
        /// vertex, so finitely many); in a pass shortest edges first, then by id. Only where a triangle of the edge fails
        /// ('fails', the exact checks on the current mesh; null: all qualify), so a needle that passes is left as it is,
        /// and not at the mesh's boundary (the cap's level line: a collapse there would move it). Decisions in XY and by
        /// those checks, so they depend on the realization through the checks only. Returns the number of merges;
        /// 'merged' is an upper bound of the largest move of an original position (0 if none).
        /// </summary>
        internal static int BandMerge(DMesh3 mesh, List<List<int>> labels, List<bool> onBarrier, Func<int, double, double, double> height,
                                      double maxLength, bool fill, Func<int, bool> fails, out double merged)
        {
            merged = 0;
            int count = 0;
            if (!(maxLength > 0)) return 0;
            // the original XY positions merged into a vertex before (absent: only its own); a vertex keeps its XY
            var origins = new Dictionary<int, List<Vector2d>>();
            for (bool more = true; more; ) {
                more = false;
                var candidates = mesh.EdgeIndices().Select(e => new KeyValuePair<double, int>(edge_length_xy(mesh, e), e))
                    .Where(kv => kv.Key <= maxLength).OrderBy(kv => kv.Key).ThenBy(kv => kv.Value).ToList();
                foreach (var kv in candidates) {
                    int e = kv.Value;
                    // (an edge of a removed vertex goes to the kept one in a collapse, and its length changes: the cap on
                    // the move below covers it, as the removed end moves by the edge's length)
                    if (mesh.IsEdge(e) == false) continue;
                    Index2i ev = mesh.GetEdgeV(e);
                    if (onBarrier[ev.a] || onBarrier[ev.b]) continue;
                    if (mesh.IsBoundaryVertex(ev.a) || mesh.IsBoundaryVertex(ev.b)) continue;
                    List<int> la = labels[ev.a], lb = labels[ev.b];
                    if (la.Count == lb.Count && la.All(l => lb.Contains(l))) continue;
                    if (fails != null) {
                        Index2i et = mesh.GetEdgeT(e);
                        if (fails(et.a) == false && (et.b < 0 || fails(et.b) == false)) continue;
                    }
                    Vector3d pa = mesh.GetVertex(ev.a), pb = mesh.GetVertex(ev.b);
                    bool keepA = la.Count != lb.Count ? la.Count > lb.Count : (pa.x != pb.x ? pa.x < pb.x : pa.y < pb.y);
                    int keep = keepA ? ev.a : ev.b, remove = keepA ? ev.b : ev.a;
                    Vector3d kp = mesh.GetVertex(keep);
                    // (the moves of the positions merged into 'remove', to the kept XY)
                    List<Vector2d> moved;
                    if (origins.TryGetValue(remove, out moved) == false) moved = new List<Vector2d> { mesh.GetVertex(remove).xy };
                    double move = moved.Max(o => distance_up(o, kp.xy));
                    if (move > maxLength) continue;
                    if (stays_counter_clockwise(mesh, keep, remove) == false) continue;
                    var union = new List<int>(labels[keep]);
                    foreach (int l in labels[remove]) if (union.Contains(l) == false) union.Add(l);
                    DMesh3.EdgeCollapseInfo info;
                    if (mesh.CollapseEdge(keep, remove, out info) != MeshResult.Ok) continue;
                    double z = double.MaxValue;
                    foreach (int l in union) z = MathUtil.MinExact(z, height(l, kp.x, kp.y));
                    mesh.SetVertex(keep, new Vector3d(kp.x, kp.y, fill ? -z : z));
                    labels[keep] = union;
                    List<Vector2d> kept;
                    if (origins.TryGetValue(keep, out kept) == false) origins[keep] = kept = new List<Vector2d> { kp.xy };
                    kept.AddRange(moved);
                    origins.Remove(remove);
                    merged = Math.Max(merged, move);
                    count++;
                    more = true;
                }
            }
            return count;
        }

        // every triangle of 'remove' that does not contain 'keep' stays counter-clockwise with 'remove' at 'keep' (exact)
        static bool stays_counter_clockwise(DMesh3 mesh, int keep, int remove)
        {
            Vector2d k = mesh.GetVertex(keep).xy;
            foreach (int t in mesh.VtxTrianglesItr(remove)) {
                Index3i tv = mesh.GetTriangle(t);
                if (tv.a == keep || tv.b == keep || tv.c == keep) continue;
                Vector2d a = mesh.GetVertex(tv.a).xy, b = mesh.GetVertex(tv.b).xy, c = mesh.GetVertex(tv.c).xy;
                if (tv.a == remove) a = k; else if (tv.b == remove) b = k; else c = k;
                if (ExactPredicates.Orient2d(a, b, c) <= 0) return false;
            }
            return true;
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
