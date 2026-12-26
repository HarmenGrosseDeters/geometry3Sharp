using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

// Snap rounding: order of the pixels along a segment, critical pixels and building the result
namespace g3
{
    internal partial class SnapRounding2
    {
        /// <summary>
        /// the order in which the hot pixels a segment meets lie along it: by the entry parameter, then the exit parameter (exact fractions with
        /// positive denominators, compared by cross-multiplication), then the pixel itself: 0 only for the same entry, exit and pixel, so for
        /// distinct pixels a total order, and the sorted list does not depend on the order of the unstable sort (determinism proof, R11)
        /// </summary>
        internal static int CompareMet((((BigInteger num, BigInteger den) entry, (BigInteger num, BigInteger den) exit) t, (long, long) p) u,
            (((BigInteger num, BigInteger den) entry, (BigInteger num, BigInteger den) exit) t, (long, long) p) v)
        {
            int c = u.t.entry.den == v.t.entry.den
                ? u.t.entry.num.CompareTo(v.t.entry.num)
                : (u.t.entry.num * v.t.entry.den).CompareTo(v.t.entry.num * u.t.entry.den);
            if (c != 0) return c;
            c = u.t.exit.den == v.t.exit.den
                ? u.t.exit.num.CompareTo(v.t.exit.num)
                : (u.t.exit.num * v.t.exit.den).CompareTo(v.t.exit.num * u.t.exit.den);
            if (c != 0) return c;
            c = u.p.Item1.CompareTo(v.p.Item1);
            return c != 0 ? c : u.p.Item2.CompareTo(v.p.Item2);
        }

        static ((long, long), (long, long)) OrderedPixel((long, long) p, (long, long) q)
            => p.Item1 < q.Item1 || (p.Item1 == q.Item1 && p.Item2 <= q.Item2) ? (p, q) : (q, p);

        static void SortPixelsXY(List<(long, long)> hits)
        {
            for (int i = 1; i < hits.Count; ++i) {
                var cur = hits[i];
                int j = i - 1;
                while (j >= 0 && (hits[j].Item1 > cur.Item1 || (hits[j].Item1 == cur.Item1 && hits[j].Item2 > cur.Item2))) {
                    hits[j + 1] = hits[j];
                    --j;
                }
                hits[j + 1] = cur;
            }
        }

        /// <summary> critical pixels: a hot pixel whose interior an output edge crosses, the edge's ends outside it </summary>
        List<((long, long) cp, int chain, int edge)> Critical()
        {
            bool incremental = incrementalRound;
            var list = new List<((long, long), int, int)>();
            // Lookup-only caches per unique undirected chain edge (never enumerated).
            // For unchanged chains in incremental rounds (r >= 2), every edge already crossed zero pixels of H_{r-1}:
            // Restore only chooses pixels contact-met by the critical chain's segment (via Meets(..., interior: true),
            // which implies half-open contact Meets(..., false) / MeetsContactLong), forcing chainChanged[c] == true.
            // As a local defense-in-depth invariant, prevRoundCritical[c] also forces queryFull for every chain that had
            // a critical entry in round r - 1 regardless of chainChanged[c].
            var edgeCacheFull = new Dictionary<((long, long), (long, long)), List<(long, long)>>();
            var edgeCacheDelta = incremental ? new Dictionary<((long, long), (long, long)), List<(long, long)>>() : null;
            bool hasDelta = incremental && latestDeltaTree.NodeCount > 0;
            long dMinX = 0, dMaxX = -1, dMinY = 0, dMaxY = -1;
            if (hasDelta) {
                var dr = latestDeltaTree.Nodes[0];
                dMinX = dr.MinX; dMaxX = dr.MaxX; dMinY = dr.MinY; dMaxY = dr.MaxY;
            }
            for (int c = 0; c < chains.Count; ++c) {
                var ch = chains[c];
                if ((c & 255) == 0) cancel.ThrowIfCancellationRequested();
                if (incremental && chainChanged[c]) ++WorkChangedChainsR2Plus;
                bool queryFull = !incremental || chainChanged[c] || prevRoundCritical[c];
                for (int e = 0; e + 1 < ch.Count; ++e) {
                    var p = ch[e]; var q = ch[e + 1];
                    // A 1-step pixel-adjacent edge (|dx| <= 1, |dy| <= 1) cannot cross the open interior of any third
                    // pixel: horizontal/vertical steps contain no third pixel in their box, and a diagonal 1-step edge
                    // touches the two off-diagonal neighbors only at their shared corner (p + q) / 2.
                    long pdx = p.Item1 - q.Item1, pdy = p.Item2 - q.Item2;
                    if (!DisableIncrementalForTests && (ulong)(pdx + 1) <= 2UL && (ulong)(pdy + 1) <= 2UL) {
                        ++WorkCriticalOneStepSkipped;
                        continue;
                    }
                    long lx = p.Item1 < q.Item1 ? p.Item1 : q.Item1, hx = p.Item1 > q.Item1 ? p.Item1 : q.Item1;
                    long ly = p.Item2 < q.Item2 ? p.Item2 : q.Item2, hy = p.Item2 > q.Item2 ? p.Item2 : q.Item2;
                    if (!queryFull) {
                        if (!hasDelta || hx < dMinX || lx > dMaxX || hy < dMinY || ly > dMaxY) continue;
                        var keyD = OrderedPixel(p, q);
                        if (!edgeCacheDelta.TryGetValue(keyD, out var hitsD)) {
                            ++WorkCriticalDeltaTreeQueries;
                            hitsD = null;
                            foreach (var h in QueryHotTree(in latestDeltaTree, p.Item1, p.Item2, q.Item1, q.Item2, lx, hx, ly, hy)) {
                                if (!h.Equals(p) && !h.Equals(q) && MeetsPixelCentreInterior(p, q, h)) {
                                    if (hitsD == null) hitsD = new List<(long, long)>();
                                    hitsD.Add(h);
                                }
                            }
                            if (hitsD != null && hitsD.Count > 1) SortPixelsXY(hitsD);
                            edgeCacheDelta.Add(keyD, hitsD);
                        }
                        if (hitsD != null) {
                            WorkCriticalDeltaTreeHits += hitsD.Count;
                            for (int i = 0; i < hitsD.Count; ++i) list.Add((hitsD[i], c, e));
                        }
                        continue;
                    }
                    var key = OrderedPixel(p, q);
                    if (!edgeCacheFull.TryGetValue(key, out var hits)) {
                        ++WorkCriticalFullTreeQueries;
                        hits = null;
                        foreach (var h in QueryHotAllTrees(p.Item1, p.Item2, q.Item1, q.Item2, lx, hx, ly, hy)) {
                            if (!h.Equals(p) && !h.Equals(q) && MeetsPixelCentreInterior(p, q, h)) {
                                if (hits == null) hits = new List<(long, long)>();
                                hits.Add(h);
                            }
                        }
                        if (hits != null && hits.Count > 1) SortPixelsXY(hits);
                        edgeCacheFull.Add(key, hits);
                    }
                    if (hits != null) {
                        for (int i = 0; i < hits.Count; ++i) list.Add((hits[i], c, e));
                    }
                }
            }
            return list;
        }

        /// <summary> does pixel p's centre project onto segment s strictly between the centres of a and b (in the order of s) </summary>
        bool Between(int sa, int sb, (long, long) a, (long, long) b, (long, long) p)
        {
            BigInteger dx = X[sb] - X[sa], dy = Y[sb] - Y[sa];
            BigInteger Along((long, long) q) => (Cx(q) - X[sa]) * dx + (Cy(q) - Y[sa]) * dy;
            BigInteger ta = Along(a), tb = Along(b), tp = Along(p);
            return BigInteger.Min(ta, tb) < tp && tp < BigInteger.Max(ta, tb);
        }

        /// <summary> the pixel whose centre is nearest to segment ab, exactly; ties by pixel coordinates </summary>
        (long, long) Nearest(List<(long, long)> pixels, int a, int b)
        {
            if (pixels.Count == 1) return pixels[0];
            BigInteger dx = X[b] - X[a], dy = Y[b] - Y[a], len2 = dx * dx + dy * dy;
            (BigInteger num, BigInteger den) Dist2((long, long) p)
            {
                BigInteger ux = Cx(p) - X[a], uy = Cy(p) - Y[a], dot = ux * dx + uy * dy;
                if (dot.Sign <= 0 || len2.IsZero) return (ux * ux + uy * uy, BigInteger.One);
                if (dot >= len2) { BigInteger vx = Cx(p) - X[b], vy = Cy(p) - Y[b]; return (vx * vx + vy * vy, BigInteger.One); }
                BigInteger cr = ux * dy - uy * dx;
                return (cr * cr, len2);
            }
            var best = pixels[0]; var bd = Dist2(best);
            foreach (var p in pixels.Skip(1)) {
                var d = Dist2(p);
                int c = (d.num * bd.den).CompareTo(bd.num * d.den);
                if (c < 0 || (c == 0 && (p.Item1 < best.Item1 || (p.Item1 == best.Item1 && p.Item2 < best.Item2)))) { best = p; bd = d; }
            }
            return best;
        }

        // ------------------------------------------------------------ the snapped input

        void Build()
        {
            Grid = grid;
            int n = input.Points.Count;
            var points = new List<Vector2d>(n);
            var rep = new Dictionary<(long, long), int>();
            for (int i = 0; i < n; ++i) {
                var p = input.Points[i];
                var c = new Vector2d(Grid.Centre(KX[i]), Grid.Centre(KY[i]));
                points.Add(c);
                MaxDisplacement = Math.Max(MaxDisplacement, Math.Max(Math.Abs(c.x - p.x), Math.Abs(c.y - p.y)));
                if (!rep.ContainsKey((KX[i], KY[i]))) rep.Add((KX[i], KY[i]), i);
            }
            // extra hot pixels (crossings and restore) as new points, in a deterministic order
            var source = new Dictionary<(long, long), int>();
            for (int c = 0; c < chains.Count; ++c) {
                var ch = chains[c];
                for (int i = 0; i < ch.Count; ++i) {
                    var p = ch[i];
                    if (!source.ContainsKey(p) && !rep.ContainsKey(p)) source.Add(p, c);
                }
            }
            foreach (var p in source.Keys.OrderBy(p => p.Item2).ThenBy(p => p.Item1)) { rep.Add(p, points.Count); points.Add(new Vector2d(Grid.Centre(p.Item1), Grid.Centre(p.Item2))); }

            var chainVerts = new int[chains.Count][];
            for (int c = 0; c < chains.Count; ++c) {
                var ch = chains[c];
                var cv = new int[ch.Count];
                for (int i = 0; i < ch.Count; ++i) cv[i] = rep[ch[i]];
                chainVerts[c] = cv;
            }

            List<int> ChainOf(int a, int b)
            {
                var key = a < b ? (a, b) : (b, a);
                var chain = chainVerts[routedIndex[key]].Select(v => v).ToList();
                if (key.Item1 != a) chain.Reverse();
                return chain;
            }
            // When all routed segments have distinct endpoint-coordinate pairs, monotonically increasing chain index c
            // guarantees o cannot already be in list except at list[list.Count - 1] (O(1) dedup instead of O(k)).
            // Lookup-only HashSets / Dictionaries below are never enumerated.
            bool uniqueOriginCoords = true;
            var seenOrigins = new HashSet<(Vector2d, Vector2d)>();
            for (int c = 0; c < routed.Count; ++c) {
                var (oa, ob) = routed[c];
                if (!seenOrigins.Add((input.Points[oa], input.Points[ob]))) { uniqueOriginCoords = false; break; }
            }
            var edgeToList = new Dictionary<long, List<(Vector2d, Vector2d)>>(EdgeKeyComparer.Instance);
            Dictionary<List<(Vector2d, Vector2d)>, HashSet<(Vector2d, Vector2d)>> originSets = null;
            for (int c = 0; c < chains.Count; ++c) {
                var cv = chainVerts[c];
                if (cv.Length < 2) continue;
                var (oa, ob) = routed[c];
                var o = (input.Points[oa], input.Points[ob]);
                int prevId = cv[0];
                for (int e = 1; e < cv.Length; ++e) {
                    int nextId = cv[e];
                    long idKey = prevId < nextId ? (((long)prevId << 32) | (uint)nextId) : (((long)nextId << 32) | (uint)prevId);
                    if (!edgeToList.TryGetValue(idKey, out var list)) {
                        var key = Ordered(points[prevId], points[nextId]);
                        if (!Origin.TryGetValue(key, out list)) {
                            list = new List<(Vector2d, Vector2d)>();
                            Origin.Add(key, list);
                        }
                        edgeToList.Add(idKey, list);
                    }
                    prevId = nextId;
                    if (list.Count == 0) {
                        list.Add(o);
                    } else if (uniqueOriginCoords) {
                        if (!list[list.Count - 1].Equals(o)) list.Add(o);
                    } else if (!list[list.Count - 1].Equals(o)) {
                        if (list.Count < 8) {
                            if (!list.Contains(o)) list.Add(o);
                        } else {
                            if (originSets == null) originSets = new Dictionary<List<(Vector2d, Vector2d)>, HashSet<(Vector2d, Vector2d)>>();
                            if (!originSets.TryGetValue(list, out var set)) {
                                set = new HashSet<(Vector2d, Vector2d)>();
                                for (int k = 0; k < list.Count; ++k) set.Add(list[k]);
                                originSets.Add(list, set);
                            }
                            if (set.Add(o)) list.Add(o);
                        }
                    }
                }
            }
            var result = new ConstrainedMesh2Input { Points = points, HoleSeeds = new List<Vector2d>(), Regions = new List<Mesh2Region>() };
            SegmentChainStart = new int[input.Segments.Count + 1];
            int estSegs = 0;
            for (int si = 0; si < input.Segments.Count; ++si) {
                var s = input.Segments[si];
                if (s.A == s.B) { ++estSegs; continue; }
                var key = s.A < s.B ? (s.A, s.B) : (s.B, s.A);
                int len = chainVerts[routedIndex[key]].Length;
                if (len >= 2) estSegs += len - 1;
            }
            if (result.Segments.Capacity < estSegs) result.Segments.Capacity = estSegs;
            for (int si = 0; si < input.Segments.Count; ++si) {
                var s = input.Segments[si];
                SegmentChainStart[si] = result.Segments.Count;
                if (s.A == s.B) { result.Segments.Add(new Mesh2Segment(rep[(KX[s.A], KY[s.A])], rep[(KX[s.A], KY[s.A])], s.Marker, s.Locked)); continue; }
                var key = s.A < s.B ? (s.A, s.B) : (s.B, s.A);
                var cv = chainVerts[routedIndex[key]];
                if (cv.Length < 2) { ++CollapsedSegments; continue; }
                if (s.A < s.B) {
                    for (int i = 0; i + 1 < cv.Length; ++i) result.Segments.Add(new Mesh2Segment(cv[i], cv[i + 1], s.Marker, s.Locked));
                } else {
                    for (int i = cv.Length - 1; i > 0; --i) result.Segments.Add(new Mesh2Segment(cv[i], cv[i - 1], s.Marker, s.Locked));
                }
            }
            SegmentChainStart[input.Segments.Count] = result.Segments.Count;
            List<int> Expand(IReadOnlyList<int> ring)
            {
                var list = new List<int>();
                for (int i = 0; i < ring.Count; ++i) {
                    int a = ring[i], b = ring[(i + 1) % ring.Count];
                    var chain = a == b ? new List<int> { rep[(KX[a], KY[a])] } : ChainOf(a, b);
                    foreach (int v in chain) if (list.Count == 0 || list[list.Count - 1] != v) list.Add(v);
                }
                while (list.Count > 1 && list[0] == list[list.Count - 1]) list.RemoveAt(list.Count - 1);
                return list;
            }
            for (int r = 0; r < input.Rings.Count; ++r) {
                var ring = input.Rings[r];
                var list = Expand(ring.Vertices);
                if (!Collapsed(list)) { result.Rings.Add(new Mesh2Ring(list.ToArray(), ring.Hole, ring.Marker, ring.Locked)); continue; }
                // a ring that collapsed to a line or a point removes and adds nothing; its pieces stay as segments
                ++CollapsedRings;
                Diagnostics.Add("snap: ring " + I(r) + " collapsed below the tolerance" + (list.Distinct().Count() >= 2 ? "; its edges stay as segments" : ""));
                for (int i = 0; i < list.Count && list.Count >= 2; ++i)
                    if (list[i] != list[(i + 1) % list.Count]) result.Segments.Add(new Mesh2Segment(list[i], list[(i + 1) % list.Count], ring.Marker, ring.Locked));
            }
            OuterRingsCollapsed = input.Rings.Any(r => !r.Hole) && !result.Rings.Any(r => !r.Hole);
            if (OuterRingsCollapsed) Diagnostics.Add("snap: every outer ring collapsed below the tolerance; the domain is empty (not the convex hull: D13 is for input without outer rings)");
            // A hole or region seed that snapping swept (constraint geometry moved across it or onto it, eg a contour that collapsed around
            // it) is dropped: left on the other side, it would remove or label the cell there, eg the whole domain (clean-room answer 6,
            // MESHING2D_SNAP_QA.md; review of #277: a hole collapsing to a line, a seed next to an edge that moved over it). Any other seed,
            // also one close to moved geometry, keeps its meaning (second review of #277).
            foreach (var seed in input.HoleSeeds) {
                if (Swept(seed)) { ++DroppedSeeds; Diagnostics.Add("snap: hole seed " + seed + " dropped: snapping moved constraints across it"); continue; }
                result.HoleSeeds.Add(seed);
            }
            foreach (var g in input.Regions) {
                if (g.Ring == null) {
                    if (Swept(g.Seed)) { ++DroppedSeeds; Diagnostics.Add("snap: region seed " + g.Seed + " with label " + I(g.Label) + " dropped: snapping moved constraints across it"); continue; }
                    result.Regions.Add(g);
                    continue;
                }
                var list = Expand(g.Ring);
                if (!Collapsed(list)) result.Regions.Add(Mesh2Region.ByRing(list.ToArray(), g.Label, g.MaxArea));
                else Diagnostics.Add("snap: region ring with label " + I(g.Label) + " collapsed below the tolerance");
            }
            if (input.Heights != null) {
                var heights = new List<double>(input.Heights);
                foreach (var p in source.Keys.OrderBy(p => p.Item2).ThenBy(p => p.Item1)) {
                    var (a, b) = routed[source[p]];
                    double ax = input.Points[a].x, ay = input.Points[a].y, dx = input.Points[b].x - ax, dy = input.Points[b].y - ay;
                    double t = MathUtil.MaxExact(0, MathUtil.MinExact(1, ((Grid.Centre(p.Item1) - ax) * dx + (Grid.Centre(p.Item2) - ay) * dy) / (dx * dx + dy * dy)));
                    heights.Add(input.Heights[a] + t * (input.Heights[b] - input.Heights[a]));
                }
                result.Heights = heights;
            }
            if (CollapsedSegments > 0) Diagnostics.Add("snap: " + I(CollapsedSegments) + " segments collapsed below the tolerance");
            Result = result;
        }

        /// <summary>
        /// a ring of output points encloses nothing by the even-odd rule: every edge is passed an even number of times (a ring collapsed to
        /// a line or a point); a self-intersecting ring whose signed area is zero, eg a bowtie, still encloses its odd parts
        /// </summary>
        static bool Collapsed(List<int> ring)
        {
            if (ring.Count < 2) return true;
            var count = new Dictionary<(int, int), int>();
            for (int i = 0; i < ring.Count; ++i) {
                int a = ring[i], b = ring[(i + 1) % ring.Count];
                if (a == b) continue;
                var key = a < b ? (a, b) : (b, a);
                count.TryGetValue(key, out int c);
                count[key] = c + 1;
            }
            return count.Values.All(c => c % 2 == 0);
        }

        /// <summary>
        /// Snapping swept the seed: it lies in the region between an input constraint and its snapped chain (the polygon of the input
        /// segment and the chain back), or on its boundary, so the geometry moved across it or onto it and its side is not that of the
        /// input any more; a contour that collapsed sweeps everything inside it. Exact, by the winding number in the doubled units.
        /// </summary>
        bool Swept(Vector2d seed)
        {
            // the seed in units of 2^emin, doubled like the other coordinates; den > 1 if its exponent is below emin
            ExactPoint3.Decompose(seed.x, out var mx, out int ex);
            ExactPoint3.Decompose(seed.y, out var my, out int ey);
            int lo = Math.Min(emin, Math.Min(mx.IsZero ? emin : ex, my.IsZero ? emin : ey));
            BigInteger den = BigInteger.One << (emin - lo);
            BigInteger sx = mx.IsZero ? BigInteger.Zero : 2 * (mx << (ex - lo)), sy = my.IsZero ? BigInteger.Zero : 2 * (my << (ey - lo));
            var px = new List<BigInteger>(); var py = new List<BigInteger>();
            for (int c = 0; c < chains.Count; ++c) {
                var (oa, ob) = routed[c];
                var ch = chains[c];
                px.Clear(); py.Clear();
                px.Add(X[oa] * den); py.Add(Y[oa] * den);
                px.Add(X[ob] * den); py.Add(Y[ob] * den);
                for (int k = ch.Count - 1; k >= 0; --k) { px.Add(Cx(ch[k]) * den); py.Add(Cy(ch[k]) * den); }
                // a chain on its segment sweeps nothing but the segment itself (every point is on the boundary then: not a sweep)
                bool still = true;
                for (int k = 2; k < px.Count && still; ++k) still = Orient(px[0], py[0], px[1], py[1], px[k], py[k]) == 0;
                if (still) continue;
                BigInteger x0 = px.Min(), x1 = px.Max(), y0 = py.Min(), y1 = py.Max();
                if (sx < x0 || sx > x1 || sy < y0 || sy > y1) continue;
                int winding = 0;
                bool boundary = false;
                for (int k = 0; k < px.Count && !boundary; ++k) {
                    int n = (k + 1) % px.Count;
                    int o = Orient(px[k], py[k], px[n], py[n], sx, sy);
                    if (o == 0 && sx >= BigInteger.Min(px[k], px[n]) && sx <= BigInteger.Max(px[k], px[n]) && sy >= BigInteger.Min(py[k], py[n]) && sy <= BigInteger.Max(py[k], py[n])) boundary = true;
                    else if (py[k] <= sy) { if (py[n] > sy && o > 0) ++winding; }
                    else if (py[n] <= sy && o < 0) --winding;
                }
                if (boundary || winding != 0) return true;
            }
            return false;
        }

        /// <summary> the chain of the constraint between input points a and b, as output coordinates from a to b (for tests) </summary>
        public List<Vector2d> ChainPoints(int a, int b)
        {
            var key = a < b ? (a, b) : (b, a);
            var chain = chains[routedIndex[key]].Select(p => new Vector2d(Grid.Centre(p.Item1), Grid.Centre(p.Item2))).ToList();
            if (key.Item1 != a) chain.Reverse();
            return chain;
        }
    }
}
