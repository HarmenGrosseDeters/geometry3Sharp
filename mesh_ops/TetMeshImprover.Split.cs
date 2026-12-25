// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Tet improver: splitting edges, faces and tets, with the cavity and its undo
namespace gs
{
    internal partial class TetMeshImprover
    {
        int vertexStamp;
        void begin_vertex_marks()
        {
            if (vertexMark.Length < pos.Count) Array.Resize(ref vertexMark, Math.Max(pos.Count, 2 * vertexMark.Length));
            if (++vertexStamp == int.MaxValue) { Array.Clear(vertexMark, 0, vertexMark.Length); vertexStamp = 1; }
        }
        bool mark_vertex(int v) { if (vertexMark[v] == vertexStamp) return false; vertexMark[v] = vertexStamp; return true; }

        long ring_signature(Index4i t)
        {
            long h = 17;
            begin_vertex_marks();
            for (int i = 0; i < 4; ++i) foreach (int id in vtets[t[i]]) { Index4i q = tets[id]; for (int k = 0; k < 4; ++k) if (mark_vertex(q[k])) h = h * 31 + ((long)q[k] << 20) + ver_of(q[k]); }
            return h;
        }

        bool try_split_tet(int id)
        {
            Index4i t = tets[id];
            long sig = 0;
            if (!ignoreSplitFailed) {
                sig = ring_signature(t);
                if (splitFailed.TryGetValue(t, out long s0) && s0 == sig) return false;
            }
            bool r = try_split_tet_core(t);
            if (!r && !ignoreSplitFailed) splitFailed[t] = sig;       // (a split that fails leaves the stars and their versions as they were)
            return r;
        }

        bool try_split_tet_core(Index4i t)
        {
            var e = new List<(double, int, int)>();
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((-pos[t[i]].DistanceSquared(pos[t[j]]), t[i], t[j]));
            e.Sort();                                       // longest first
            foreach (var (_, a, b) in e) if (try_split(a, b)) return true;
            return InPlaneInsertion && try_points(t, e);
        }

        // boundary edges first (longest first), then boundary faces, then the interior
        bool try_points(Index4i t, List<(double, int, int)> edges)
        {
            foreach (var (_, a, b) in edges) {
                if (!is_bedge(a, b)) continue;
                var ring = new List<int>();
                foreach (int x in vtets[a]) if (idx2(tets[x], b)) ring.Add(x);
                var split = new List<int>();
                foreach (int f in vfaces[a]) { Index3i ft = bfaces[f]; if (Has(ft, b)) split.Add(f); }
                if (split.Count == 2 && try_cavity(0, 0.5 * (pos[a] + pos[b]), ring, split, a, b)) return true;
            }
            int id = -1;
            foreach (int x in vtets[t.a]) if (tets[x] == t) id = x;
            if (id < 0) return false;
            var faces = new List<int>();
            foreach (int x in new[] { t.a, t.b }) foreach (int f in vfaces[x]) { Index3i ft = bfaces[f]; if (idx2(t, ft.a) && idx2(t, ft.b) && idx2(t, ft.c) && !faces.Contains(f)) faces.Add(f); }
            foreach (int f in faces) {
                Index3i ft = bfaces[f];
                if (try_cavity(1, (pos[ft.a] + pos[ft.b] + pos[ft.c]) / 3.0, new List<int> { id }, new List<int> { f }, -1, -1)) return true;
            }
            return try_cavity(2, 0.25 * (pos[t.a] + pos[t.b] + pos[t.c] + pos[t.d]), new List<int> { id }, new List<int>(), -1, -1);
        }

        static bool Has(Index3i t, int v) => t.a == v || t.b == v || t.c == v;

        (int, int, int) face_key(Index4i t, int slot) => key(t[(slot + 1) % 4], t[(slot + 2) % 4], t[(slot + 3) % 4]);

        // the faces of the cavity's surface (valid until the next call), each as a tet and the slot of the vertex it is opposite to
        List<(int tet, int slot)> cavity_surface(List<int> cav)
        {
            var count = cavityFaces; count.Clear();
            foreach (int id in cav)
                for (int i = 0; i < 4; ++i) {
                    var k = face_key(tets[id], i);
                    count[k] = count.TryGetValue(k, out var o) ? (o.n + 1, o.tet, o.slot) : (1, id, i);
                }
            var r = cavitySurface; r.Clear();
            foreach (var x in count.Values) if (x.n == 1) r.Add((x.tet, x.slot));
            r.Sort();
            return r;
        }

        // the worst tet the point makes with the cavity's surface (split faces make none); the surface face that makes it
        double cavity_quality(List<int> cav, Vector3d m, HashSet<(int, int, int)> splitKeys, out int worstTet, out int worstSlot)
        {
            double q = 180; worstTet = -1; worstSlot = -1;
            HashSet<int> used = cavityUsed, all = cavityAll; used.Clear(); all.Clear();
            foreach (int id in cav) for (int i = 0; i < 4; ++i) all.Add(tets[id][i]);
            foreach (var (id, i) in cavity_surface(cav)) {
                Index4i t = tets[id];
                for (int j = 1; j < 4; ++j) used.Add(t[(i + j) % 4]);
                if (splitKeys.Contains(face_key(t, i))) continue;
                double x = Quality(i == 0 ? m : pos[t.a], i == 1 ? m : pos[t.b], i == 2 ? m : pos[t.c], i == 3 ? m : pos[t.d]);
                if (x < q) { q = x; worstTet = id; worstSlot = i; }
            }
            return used.Count == all.Count ? q : -1;       // no vertex may be swallowed
        }

        // one point m into the tets of start (grown across the face of the worst new tet while that improves); split: the boundary faces
        // m lies on (one face, or the two at the edge (ea, eb)). Kept only if the worst new tet beats the worst one gone
        bool try_cavity(int kind, Vector3d m, List<int> start, List<int> split, int ea, int eb)
        {
            Census[2 * kind]++;
            var cav = new List<int>(start);
            var splitKeys = new HashSet<(int, int, int)>();
            foreach (int f in split) { Index3i ft = bfaces[f]; splitKeys.Add(key(ft.a, ft.b, ft.c)); }
            double q = cavity_quality(cav, m, splitKeys, out int wt, out int ws);
            while (cav.Count < 64 && wt >= 0) {
                Index4i t = tets[wt];
                int other = -1;
                foreach (int x in vtets[t[(ws + 1) % 4]]) {
                    Index4i o = tets[x];
                    if (!idx2(o, t[(ws + 2) % 4]) || !idx2(o, t[(ws + 3) % 4]) || cav.Contains(x)) continue;
                    other = x;
                }
                if (other < 0) break;
                cav.Add(other);
                double q2 = cavity_quality(cav, m, splitKeys, out int wt2, out int ws2);
                if (!(q2 > q)) { cav.Remove(other); break; }
                q = q2; wt = wt2; ws = ws2;
            }
            if (!(q >= 0)) return false;
            var surface = new List<(Index4i t, int slot)>();
            foreach (var (id, slot) in cavity_surface(cav)) surface.Add((tets[id], slot));
            var nbSet = new SortedSet<int>();
            foreach (int id in cav) for (int i = 0; i < 4; ++i) nbSet.Add(tets[id][i]);
            var nb = new List<int>(nbSet);
            begin_snapshots();
            foreach (int x in nb) vtetsSnap.Add((x, copy_of(vtets[x]), ver_of(x)));
            int v = pos.Count;
            // a point on a boundary that may move: its cap counts from the first positions of its edge or face, as in try_split. Without that a new
            // point would start with a full cap at a place that has already moved
            Vector3d om = m; double margin = 0;
            if (split.Count > 0 && slides) {
                Index3i ft = bfaces[split[0]]; int[] on = ea >= 0 ? new[] { ea, eb } : new[] { ft.a, ft.b, ft.c };
                om = Vector3d.Zero;
                foreach (int x in on) { om += orig[x]; margin = Math.Max(margin, slide_margin(x)); }
                om /= on.Length;
                foreach (int x in on) margin += 8 * MathUtil.Epsilon * orig[x].MaxAbs;
                if (!(m.Distance(om) <= BoundarySlideLimit - margin)) return false;
            }
            pos.Add(m); orig.Add(om); vtets.Add(empty_list()); vfaces.Add(empty_list());
            while (slideMargin.Count < v) slideMargin.Add(0);
            slideMargin.Add(margin);
            boundaryVertex.Add(split.Count > 0);
            tetLog = tetLogBuffer;
            gridLog = gridLogBuffer;
            var countsBefore = new Dictionary<string, long>(Counts);
            int nfaces0 = bfaces.Count;
            cav.Sort();
            foreach (int id in cav) remove_tet(id);
            foreach (var (t, slot) in surface) {
                if (splitKeys.Contains(face_key(t, slot))) continue;
                Index4i c = t; c[slot] = v; add_tet(c);
            }
            foreach (int f in split) {
                Index3i t = bfaces[f];
                faceLog.Add((f, t));
                for (int j = 0; j < 3; ++j) snapshot_faces(t[j]);
                boundaryFaces.Remove(key(t.a, t.b, t.c));
                for (int j = 0; j < 3; ++j) vfaces[t[j]].Remove(f);
                // v replaces each corner in turn, keeping the orientation; not the one opposite the edge v lies on
                bool first = true;
                for (int j = 0; j < 3; ++j) {
                    if (ea >= 0 && t[j] != ea && t[j] != eb) continue;
                    Index3i fj = t; fj[j] = v;
                    if (first) { bfaces[f] = fj; add_face(f); first = false; } else { bfaces.Add(fj); add_face(bfaces.Count - 1); }
                }
            }
            if (split.Count == 0) for (int it = 0; it < SmoothIterations; ++it) if (!try_smooth(v)) break;
            foreach (int x in nb) try_edge_removal(v, x);
            var born = new List<Index4i>(); var gone = new List<Index4i>();
            foreach (var (_, t, added, _) in tetLog) {
                if (added) born.Add(t);
                else if (!born.Remove(t)) gone.Add(t);
            }
            double before = 180, after = 180;
            foreach (var t in gone) before = Math.Min(before, Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d]));
            foreach (var t in born) after = Math.Min(after, Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d]));
            if (after > before) {
                Census[2 * kind + 1]++;
                Counts["insertions"]++;
                if (compoundJournal != null) compoundJournal.RecordSplit(vtetsSnap, vfacesSnap, faceLog, tetLog, gridLog, this);
                tetLog = null; gridLog = null;
                return true;
            }
            undo_split(v, split.Count > 0, nfaces0);
            Counts.Clear(); foreach (var kv in countsBefore) Counts[kv.Key] = kv.Value;
            return false;
        }
        /// <summary> (tests) split attempts the early rejection skipped </summary>
        internal long SplitEarlyRejects;

        // the refusal try_split would record for a boundary split at m, without changing anything: the halves of the ring tets must
        // be positive (else the attempt is not refused by the input, the old code's ok is false before the faces), then the first
        // boundary triangle on (a, b) whose flat tet with m touches the input
        bool split_refused_input(List<int> ringT, int a, int b, Vector3d m)
        {
            foreach (int id in ringT) {
                Index4i t = tets[id];
                Vector3d p1a = t.a == a ? m : pos[t.a], p1b = t.b == a ? m : pos[t.b], p1c = t.c == a ? m : pos[t.c], p1d = t.d == a ? m : pos[t.d];
                Vector3d p2a = t.a == b ? m : pos[t.a], p2b = t.b == b ? m : pos[t.b], p2c = t.c == b ? m : pos[t.c], p2d = t.d == b ? m : pos[t.d];
                if (Quality(p1a, p1b, p1c, p1d) < 0 || Quality(p2a, p2b, p2c, p2d) < 0) return false;
            }
            foreach (int f in vfaces[a]) {
                Index3i t = bfaces[f];
                if (!(t.a == b || t.b == b || t.c == b)) continue;
                int c = t.a != a && t.a != b ? t.a : t.b != a && t.b != b ? t.b : t.c;
                if (TetTouchesInput(pos[a], pos[b], pos[c], m)) return true;
            }
            return false;
        }
        int markStamp;

        void begin_snapshots()
        {
            foreach (var s in vtetsSnap) keep_list(s.tets);
            foreach (var s in vfacesSnap) keep_list(s.faces);
            vtetsSnap.Clear(); vfacesSnap.Clear(); faceLog.Clear(); tetLogBuffer.Clear(); gridLogBuffer.Clear();
        }

        void snapshot_faces(int x)
        {
            foreach (var s in vfacesSnap) if (s.x == x) return;
            vfacesSnap.Add((x, copy_of(vfaces[x])));
        }

        List<int> empty_list() => spareLists.Count > 0 ? spareLists.Pop() : new List<int>();
        List<int> copy_of(List<int> l) { List<int> c = empty_list(); c.AddRange(l); return c; }
        void keep_list(List<int> l) { l.Clear(); spareLists.Push(l); }

        bool try_split(int a, int b)
        {
            bool be = is_bedge(a, b);
            if (be && !slides) return false;
            List<int> ringT = splitRing; ringT.Clear();
            foreach (int id in vtets[a]) if (idx2(tets[id], b)) ringT.Add(id);
            if (ringT.Count == 0) return false;
            if (ringMark.Length < tets.Count) { int n = Math.Max(tets.Count, 2 * ringMark.Length); Array.Resize(ref ringMark, n); Array.Resize(ref seenMark, n); }
            if (nbMark.Length < pos.Count) Array.Resize(ref nbMark, Math.Max(pos.Count, 2 * nbMark.Length));
            if (++markStamp == int.MaxValue) { Array.Clear(ringMark, 0, ringMark.Length); Array.Clear(seenMark, 0, seenMark.Length); Array.Clear(nbMark, 0, nbMark.Length); markStamp = 1; }
            // the neighbourhood: tets at a, b and the ring vertices
            List<int> nb = splitNb; nb.Clear(); nb.Add(a); nb.Add(b);
            nbMark[a] = markStamp; nbMark[b] = markStamp;
            foreach (int id in ringT) { ringMark[id] = markStamp; Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (nbMark[t[i]] != markStamp) { nbMark[t[i]] = markStamp; nb.Add(t[i]); } }
            // old: the smallest quality over the stars of nb; untouched: the same over the tets that are not in the ring
            double old = 180, untouched = 180;
            bool guardOn = objective_on() && MaxDihedralGuard, splitTripped = false;
            double gmin = TargetDegrees;                // the guard's floor: min(TargetDegrees, the smallest dihedral of the neighbourhood's tets)
            // the early rejection below asks only whether a tet outside the ring is as bad as the ring's worst (untouched <= old): the first
            // one found answers it. In a wide star that saves most of the scan
            bool early = SplitEarlyReject && !IgnoreQualityForTest && !allowQualityDip, rejected = false;
            double ringWorst = double.NegativeInfinity;
            if (early && !guardOn && !ReferenceHillClimb) { ringWorst = 180; foreach (int id in ringT) ringWorst = Math.Min(ringWorst, star_quality(id)); }
            foreach (int x in nb) {
                if (rejected) break;
                foreach (int id in vtets[x]) {
                    if (seenMark[id] == markStamp) continue;
                    seenMark[id] = markStamp;
                    double qi = star_quality(id);
                    if (guardOn) { Index4i gt = tets[id]; gmin = Math.Min(gmin, Quality(pos[gt.a], pos[gt.b], pos[gt.c], pos[gt.d])); }
                    old = Math.Min(old, qi);
                    if (ringMark[id] == markStamp) continue;
                    untouched = Math.Min(untouched, qi);
                    if (qi <= ringWorst) { rejected = true; break; }
                }
            }
            Vector3d m = SplitPointForTest != null ? SplitPointForTest(pos[a], pos[b]) : 0.5 * (pos[a] + pos[b]);
            // the new vertex. Its slide cap is measured from the midpoint of the edge's first positions, which lies on the wrap surface
            // (up to rounding): boundary edges only ever get split, so each lies in one wrap triangle; and the vertex starts within the
            // cap of there (the mean of two vertices within the cap of theirs)
            if (cell == 0 && be) build_grid();
            int v = pos.Count;
            Vector3d om = 0.5 * (orig[a] + orig[b]);
            // the rounding of om (it is on the wrap only up to that): taken off the new vertex's cap, so that its distance to the wrap
            // stays within BoundarySlideLimit; a vertex that starts beyond its cap is not inserted
            double margin = Math.Max(slide_margin(a), slide_margin(b)) + 4 * MathUtil.Epsilon * (orig[a].MaxAbs + orig[b].MaxAbs);
            if (be && !(m.Distance(om) <= BoundarySlideLimit - margin)) return false;
            // Early rejection (#1154), exact: the split is kept only if now > old (below), where now is the smallest quality over the stars
            // of nb and v after the split, the smoothing of v and the edge removals around v. Those three only replace tets that contain
            // v: the split replaces the ring tets (those at a and b) by tets at v; smoothing moves v only (try_smooth,
            // try_smooth_boundary); try_edge_removal(v, x) removes the tets around the edge (v, x), all at v, and adds tets of its own.
            // So every tet of the stars of nb that is not in the ring survives unchanged (its vertices do not move, and it is still in
            // the star of the same nb vertex), and now <= untouched, the smallest quality of those. If untouched <= old (it is never
            // below: old is the minimum over a superset) the strict test must fail, and the attempt is undone with the same tets, ids,
            // free list, lists' order and counts (not the dead entries it leaves in ver and slideMargin, which only change hash values of the memo), except for Counts["split_refused_input"] and, with MaxDihedralDegrees, the diagnostic Counts["guard_trips_split"] (not evaluated here), which the refusal of a boundary split by the
            // input keeps: reproduced below by the same pure checks (inverted halves, then TetTouchesInput of the boundary triangles).
            if (early && (rejected || untouched <= old)) {
                SplitEarlyRejects++;
                if (be && split_refused_input(ringT, a, b, m)) Counts["split_refused_input"]++;
                return false;
            }
            // what the undo restores besides the journal: the order of the tet lists at the neighbourhood (later sums run over
            // them), and the vertices' versions (a refused split must not look like a change to the memo)
            begin_snapshots();
            foreach (int x in nb) vtetsSnap.Add((x, copy_of(vtets[x]), ver_of(x)));
            pos.Add(m); orig.Add(om); vtets.Add(empty_list()); vfaces.Add(empty_list());
            while (slideMargin.Count < v) slideMargin.Add(0);
            slideMargin.Add(margin);
            boundaryVertex.Add(be);
            tetLog = tetLogBuffer;
            gridLog = gridLogBuffer;
            var countsBefore = new Dictionary<string, long>(Counts);
            int nfaces0 = bfaces.Count;
            bool ok = true, refusedInput = false;
            foreach (int id in ringT) {
                Index4i t = tets[id];
                remove_tet(id);
                Index4i t1 = t, t2 = t;
                for (int i = 0; i < 4; ++i) { if (t1[i] == a) t1[i] = v; if (t2[i] == b) t2[i] = v; }
                if (ExactPredicates.Orient3d(pos[t1.a], pos[t1.b], pos[t1.c], pos[t1.d]) <= 0 || ExactPredicates.Orient3d(pos[t2.a], pos[t2.b], pos[t2.c], pos[t2.d]) <= 0) ok = false;
                add_tet(t1); add_tet(t2);
            }
            if (ok && be) {
                // the two boundary triangles on (a, b) become four; the new ones lie in the old ones' planes up to the rounding of m:
                // checked exactly as a move of v from the old triangles
                foreach (int f in new List<int>(vfaces[a])) {
                    Index3i t = bfaces[f];
                    if (!(t.a == b || t.b == b || t.c == b)) continue;
                    faceLog.Add((f, t));
                    for (int j = 0; j < 3; ++j) snapshot_faces(t[j]);
                    boundaryFaces.Remove(key(t.a, t.b, t.c));
                    for (int j = 0; j < 3; ++j) vfaces[t[j]].Remove(f);
                    Index3i f1 = t, f2 = t;
                    for (int j = 0; j < 3; ++j) { if (f1[j] == a) f1[j] = v; if (f2[j] == b) f2[j] = v; }
                    bfaces[f] = f1; add_face(f);
                    bfaces.Add(f2); add_face(bfaces.Count - 1);
                    int c = t.a != a && t.a != b ? t.a : t.b != a && t.b != b ? t.b : t.c;
                    if (ok && TetTouchesInput(pos[a], pos[b], pos[c], m)) { ok = false; refusedInput = true; }
                }
                if (ok) ok = faces_ok(v);
            }
            if (ok) {
                // smooth the new vertex (and its neighbours' tets by edge removal around it)
                for (int it = 0; it < SmoothIterations; ++it) {
                    bool moved = be ? try_smooth_boundary(v) : try_smooth(v);
                    if (!moved) break;
                }
                foreach (int x in nb) try_edge_removal(v, x);
                nb.Add(v);
                if (allowQualityDip) {
                    ok = true;
                } else {
                    guardFloor = guardOn ? gmin : double.NegativeInfinity; long gt = guardTrips;
                    double now = nbmin(nb);
                    guardFloor = double.NegativeInfinity; splitTripped = guardTrips != gt;
                    ok = now > old || IgnoreQualityForTest;
                }
            }
            if (ok) {
                Counts["insertions"]++;
                if (compoundJournal != null) compoundJournal.RecordSplit(vtetsSnap, vfacesSnap, faceLog, tetLog, gridLog, this);
                tetLog = null; gridLog = null;
                return true;
            }
            undo_split(v, be, nfaces0);
            // the counts of the undone operations go, the refusal stays
            Counts.Clear(); foreach (var kv in countsBefore) Counts[kv.Key] = kv.Value;
            if (refusedInput) Counts["split_refused_input"]++;
            if (splitTripped) Counts["guard_trips_split"] = (Counts.TryGetValue("guard_trips_split", out long gs) ? gs : 0) + 1;
            return false;
        }

        void undo_split(int v, bool be, int nfaces0)
        {
            // undo, in reverse: tets, alive and the free stack exactly as before
            var tl = tetLog; tetLog = null;
            for (int k = tl.Count - 1; k >= 0; --k) {
                var (id, t, added, fromFree) = tl[k];
                for (int i = 0; i < 4; ++i) { if (added) vtets[t[i]].Remove(id); else vtets[t[i]].Add(id); }
                if (added) {
                    alive[id] = false;
                    if (fromFree) free.Push(id);
                    else { tets.RemoveAt(tets.Count - 1); alive.RemoveAt(alive.Count - 1); }   // the last appended id
                } else {
                    tets[id] = t; alive[id] = true;
                    free.Pop();                                     // remove_tet pushed id last among what is still on the stack
                }
            }
            foreach (var (x, l, vv) in vtetsSnap) { vtets[x].Clear(); vtets[x].AddRange(l); ver[x] = vv; }
            var gl = gridLog; gridLog = null;
            for (int k = gl.Count - 1; k >= 0; --k) gl[k].RemoveAt(gl[k].Count - 1);
            if (be) {
                for (int f = bfaces.Count - 1; f >= nfaces0; --f) { Index3i t = bfaces[f]; boundaryFaces.Remove(key(t.a, t.b, t.c)); for (int j = 0; j < 3; ++j) vfaces[t[j]].Remove(f); }
                bfaces.RemoveRange(nfaces0, bfaces.Count - nfaces0);
                foreach (var (f, t) in faceLog) {
                    Index3i cur = bfaces[f]; boundaryFaces.Remove(key(cur.a, cur.b, cur.c));
                    bfaces[f] = t; boundaryFaces.Add(key(t.a, t.b, t.c));
                }
                foreach (var (x, l) in vfacesSnap) { vfaces[x].Clear(); vfaces[x].AddRange(l); }
            }
            keep_list(vtets[v]); keep_list(vfaces[v]);
            pos.RemoveAt(v); orig.RemoveAt(v); vtets.RemoveAt(v); vfaces.RemoveAt(v); boundaryVertex.RemoveAt(v); slideMargin.RemoveAt(v);
        }
        double slide_margin(int v) { return v < slideMargin.Count ? slideMargin[v] : 0; }
        double slide_limit(int v) { return BoundarySlideLimit - slide_margin(v); }
    }
}
