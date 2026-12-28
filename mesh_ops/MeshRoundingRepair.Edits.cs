// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// Rounding repair: the edits (collapse, flip, zip, strips, separating, removing, sliding and moving vertices)
namespace g3
{
    public partial class MeshRoundingRepair
    {
        // (check mode) after a displacement edit: the bounds it changed, computed from the mesh, do not exceed its
        // drift: the triangles that kept their reference, and every triangle at the kept vertex if it moved, and every
        // ghost at the kept vertex
        void check_bounds(bool keptMoved)
        {
            var tids = new List<int>();
            for (int i = 0; i < added.Count; ++i)
                tids.Add(removed[addedFrom[i]]);
            if (keptMoved)
                tids.AddRange(Mesh.VtxTrianglesItr(editKept));
            if (keptMoved && editKept2 >= 0)
                tids.AddRange(Mesh.VtxTrianglesItr(editKept2));
            foreach (int t in tids) {
                Index3i tv = Mesh.GetTriangle(t);
                double b = triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c));
                if (!(b <= editDrift))
                    throw new InvalidOperationException("MeshRoundingRepair check: the bound " + b + " of triangle " + t + " exceeds the edit's drift " + editDrift);
            }
            List<Ghost> list;
            foreach (int kept in new[] { editKept, editKept2 })
                if (kept >= 0 && ghostsAt.TryGetValue(kept, out list))
                    foreach (Ghost g in list)
                        if (!(ghost_bound(g, -1, -1, Vector3d.Zero) <= editDrift))
                            throw new InvalidOperationException("MeshRoundingRepair check: the bound of the ghost at " + g.at + " exceeds the edit's drift " + editDrift);
        }

        // (check mode) every ghost at v lies on a vertex or an edge of the mesh, v among its vertices, and is not lost
        void check_ghosts(int v)
        {
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list) == false)
                return;
            foreach (Ghost g in list) {
                int u = g.at.a, w = (g.at.b != u) ? g.at.b : g.at.c;
                if (g.lost || (u != v && w != v) || (g.at.c != u && g.at.c != w) || Mesh.IsVertex(u) == false || Mesh.IsVertex(w) == false
                    || (u != w && Mesh.FindEdge(u, w) < 0))
                    throw new InvalidOperationException("MeshRoundingRepair check: the ghost at " + g.at + " is not on a vertex or an edge of the mesh");
            }
        }

        // (check mode, after the edits) every bound of a triangle and of a ghost, recomputed from the mesh, is at most
        // MaxDrift, and every ghost lies on a vertex or an edge of the mesh
        void check_all_bounds()
        {
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t);
                double b = triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c));
                if (!(b <= MaxDrift))
                    throw new InvalidOperationException("MeshRoundingRepair check: the bound " + b + " of triangle " + t + " exceeds MaxDrift " + MaxDrift);
            }
            foreach (KeyValuePair<int, List<Ghost>> e in ghostsAt) {
                check_ghosts(e.Key);
                foreach (Ghost g in e.Value)
                    if (!(ghost_bound(g, -1, -1, Vector3d.Zero) <= MaxDrift))
                        throw new InvalidOperationException("MeshRoundingRepair check: the bound of the ghost at " + g.at + " exceeds MaxDrift " + MaxDrift);
            }
        }

        // are a, b, c, d in one plane with the segments a-b and c-d crossing properly (exact): then (a, b, c), (b, a, d)
        // and (c, d, b), (d, c, a) cover the same convex quad
        static bool flat_convex(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (ExactPredicates.Orient3d(a, b, c, d) != 0)
                return false;
            for (int k = 0; k < 3; ++k) {
                Vector2d a2 = drop(a, k), b2 = drop(b, k), c2 = drop(c, k), d2 = drop(d, k);
                int o1 = ExactPredicates.Orient2d(a2, b2, c2), o2 = ExactPredicates.Orient2d(a2, b2, d2);
                int o3 = ExactPredicates.Orient2d(c2, d2, a2), o4 = ExactPredicates.Orient2d(c2, d2, b2);
                if (o1 == 0 && o2 == 0 && o3 == 0 && o4 == 0)
                    continue;       // (this projection maps the plane to a line)
                return o1 * o2 < 0 && o3 * o4 < 0;
            }
            return false;
        }

        static Vector2d drop(Vector3d v, int axis)
        {
            return (axis == 0) ? new Vector2d(v.y, v.z) : (axis == 1) ? new Vector2d(v.z, v.x) : new Vector2d(v.x, v.y);
        }

        // distance of the segments p0-p1 and q0-q1 (Ericson, Real-Time Collision Detection, 5.1.9; either may have zero
        // length)
        static double segments_distance(Vector3d p0, Vector3d p1, Vector3d q0, Vector3d q1)
        {
            Vector3d d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
            double a = d1.LengthSquared, e = d2.LengthSquared, f = d2.Dot(r);
            double s, t;
            if (a <= 0 && e <= 0) {
                s = t = 0;
            } else if (a <= 0) {
                s = 0;
                t = MathUtil.Clamp(f / e, 0, 1);
            } else {
                double c = d1.Dot(r);
                if (e <= 0) {
                    t = 0;
                    s = MathUtil.Clamp(-c / a, 0, 1);
                } else {
                    double b = d1.Dot(d2), denom = a * e - b * b;
                    s = (denom > 0) ? MathUtil.Clamp((b * f - c * e) / denom, 0, 1) : 0;
                    t = (b * s + f) / e;
                    if (t < 0) {
                        t = 0;
                        s = MathUtil.Clamp(-c / a, 0, 1);
                    } else if (t > 1) {
                        t = 1;
                        s = MathUtil.Clamp((b - c) / a, 0, 1);
                    }
                }
            }
            // (any pair of points on the segments bounds the distance from above; these are the nearest up to rounding)
            return (p0 + s * d1).Distance(q0 + t * d2);
        }

        // distance of p to the segment a-b
        static double segment_distance(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double l2 = ab.LengthSquared;
            double t = (l2 > 0) ? MathUtil.Clamp((p - a).Dot(ab) / l2, 0, 1) : 0;
            return p.Distance(a + t * ab);
        }

        // an upper bound of the distance of p to the triangle (a, b, c): to its nearest edge
        static double triangle_distance_bound(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            return Math.Min(segment_distance(p, a, b), Math.Min(segment_distance(p, b, c), segment_distance(p, c, a)));
        }

        // (where the coordinates are coarse only with FixedWhereCoarse)
        bool is_fixed(int v)
        {
            return (coarse_at(v) == false || FixedWhereCoarse) && FixedVertexF != null && FixedVertexF(v);
        }

        // contracting edge eid = (a, b), b kept at p, keeps the boundary curve (see class comment): a boundary
        // vertex keeps its coordinates and vanishes only along a boundary edge, no edge between two boundary
        // vertices across the interior, no bowties
        bool collapse_keeps_boundary(int a, int b, int eid, Vector3d p)
        {
            if (Mesh.IsBowtieVertex(a) || Mesh.IsBowtieVertex(b))
                return false;
            if (Mesh.IsBoundaryVertex(b) && p != Mesh.GetVertex(b))
                return false;
            return Mesh.IsBoundaryEdge(eid) || Mesh.IsBoundaryVertex(a) == false;
        }

        bool added_has_edge(int u, int v)
        {
            foreach (Index3i t in added)
                if ((t.a == u || t.b == u || t.c == u) && (t.a == v || t.b == v || t.c == v))
                    return true;
            return false;
        }

        // a bound on the distance of every point of the triangle (b, x, y) to what stays of its border: the segment b-x if keepX, b-y if keepY, always the
        // point b. The distance to a segment is convex, so over the triangle it is largest at a corner: at the one opposite the segment. With both
        // segments: a parallel to x-y meets the triangle in a segment no longer than x-y whose ends lie on b-x and b-y, so half of x-y is a bound, and
        // so is the distance of b to x-y: where b projects into x-y, the parallels to that altitude lead from every point to b-x or b-y within its length,
        // and where it does not, that distance is |b-x| or |b-y|, not less than the distance of that corner to the other segment (#3250)
        internal static double RemovedFoldDistance(Vector3d b, Vector3d x, Vector3d y, bool keepX, bool keepY)
        {
            double d = Math.Max(b.Distance(x), b.Distance(y));
            if (keepX)
                d = Math.Min(d, segment_distance(y, b, x));
            if (keepY)
                d = Math.Min(d, segment_distance(x, b, y));
            if (keepX && keepY)
                d = Math.Min(d, Math.Min(0.5 * x.Distance(y), segment_distance(b, x, y)));
            return d;
        }

        // (AllowZeroVolumePocketRemoval) merge the end a of the zero-length edge a-b into b; see the option
        bool try_merge_zero_length(int a, int b)
        {
            // (FixedHard holds vertex ids: a free b in the place of a fixed a could be moved by a later edit)
            if (hard_fixed(a) && hard_fixed(b) == false)
                return false;
            if (LockedEdges != null || RuleLockedEdges != null) {
                foreach (int x in Mesh.VtxVerticesItr(a))
                    if ((LockedEdges != null && LockedEdges.Contains(LockedKey(a, x))) || (RuleLockedEdges != null && RuleLockedEdges.Contains(LockedKey(a, x))))
                        return false;
            }
            begin_edit();
            var ta = new List<int>(Mesh.VtxTrianglesItr(a));
            var taSet = new HashSet<int>(ta);
            foreach (int t in ta) removed.Add(t);
            var candidates = new List<Index3i>();
            var candidateFrom = new List<int>();   // (index in removed: a renamed triangle is compared with itself; the sum of the star's normals says nothing on a thin sheet, #2904)
            for (int j = 0; j < ta.Count; ++j) {
                Index3i tv = Mesh.GetTriangle(ta[j]);
                var n = new Index3i(tv.a == a ? b : tv.a, tv.b == a ? b : tv.b, tv.c == a ? b : tv.c);
                if (n.a == n.b || n.b == n.c || n.c == n.a) continue;   // (the two triangles of the edge)
                candidates.Add(n);
                candidateFrom.Add(j);
            }
            // (a coincident pair: a candidate (b, x, y) and a triangle at b on the same three vertices; they share the edge x-y, found by its edge, so their
            // orientations are opposite whenever the mesh is a valid one; two candidates cannot share three vertices, they come from the distinct triangles of one star)
            var dead = new bool[candidates.Count];
            var existingDead = new HashSet<int>();
            for (int i = 0; i < candidates.Count; ++i) {
                Index3i n = candidates[i];
                int k = n.a == b ? 0 : n.b == b ? 1 : 2;
                int exy = Mesh.FindEdge(n[(k + 1) % 3], n[(k + 2) % 3]);
                if (exy < 0) continue;
                Index2i xt = Mesh.GetEdgeT(exy);
                foreach (int t in new[] { xt.a, xt.b }) {
                    if (t == DMesh3.InvalidID || taSet.Contains(t) || existingDead.Contains(t)) continue;
                    Index3i tv = Mesh.GetTriangle(t);
                    if (tv.a == b || tv.b == b || tv.c == b) { dead[i] = true; existingDead.Add(t); break; }
                }
            }
            // (the pair that goes with a removes the edges of its triangles at b too: b-x, b-y and x-y; a locked one stays, as every edit keeps them)
            if (LockedEdges != null || RuleLockedEdges != null) {
                foreach (int t in existingDead) {
                    Index3i tv = Mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k) {
                        long key = LockedKey(tv[k], tv[(k + 1) % 3]);
                        if ((LockedEdges != null && LockedEdges.Contains(key)) || (RuleLockedEdges != null && RuleLockedEdges.Contains(key)))
                            return false;
                    }
                }
            }
            foreach (int t in existingDead) removed.Add(t);
            for (int i = 0; i < candidates.Count; ++i)
                if (dead[i] == false) { added.Add(candidates[i]); addedFrom.Add(candidateFrom[i]); }
            // (the edges x-y of the candidates keep their triangle on the other side with the same direction; only the edges b-x are new: the link check below covers them)
            // (nothing added: the star of b would vanish, with a closed component of its own at times: not a merge)
            if (added.Count == 0) return false;
            // the triangles at b after the edit must close one cycle around b (every b-x edge then has one triangle per direction; an input vertex on the rim or a bowtie, a direction used twice, or a merge that splits the link in two is refused)
            {
                var next = new Dictionary<int, int>();
                int links = 0;
                bool ok = true;
                void Link(Index3i t) {
                    int k = t.a == b ? 0 : t.b == b ? 1 : 2;
                    int u = t[(k + 1) % 3], v = t[(k + 2) % 3];
                    ++links;
                    if (next.ContainsKey(u)) ok = false; else next[u] = v;
                }
                foreach (int t in Mesh.VtxTrianglesItr(b))
                    if (taSet.Contains(t) == false && existingDead.Contains(t) == false) Link(Mesh.GetTriangle(t));
                // (nor may all of the other triangles at b go in pairs: then they are a closed fan of its own, a pillow that hangs on a, and the merge would delete it)
                if (links == 0 && existingDead.Count > 0) return false;
                foreach (Index3i t in added) Link(t);
                if (ok) {
                    int start = -1;
                    foreach (var kv in next) { start = kv.Key; break; }
                    int cur = start, steps = 0;
                    do {
                        if (next.TryGetValue(cur, out int nx) == false) { ok = false; break; }
                        cur = nx; ++steps;
                    } while (cur != start && steps <= links);
                    if (ok && steps != links) ok = false;
                }
                if (ok == false) return false;
            }
            // (no point moves, but what goes can leave its place uncovered: that distance is the edit's surface bound, #3250. Every triangle of a is the one it is
            // renamed to, at distance 0, but for two kinds. A pair: both are the same triangle of points, so the one at b stands for both. A triangle (a, b, x) of
            // the edge a-b: the segment b-x, covered by an added triangle with that edge, or in the bound of a pair with it; otherwise nothing of it need stay but b)
            double uncovered = 0;
            foreach (int t in existingDead) {
                Index3i tv = Mesh.GetTriangle(t);
                int k = tv.a == b ? 0 : tv.b == b ? 1 : 2;
                int x = tv[(k + 1) % 3], y = tv[(k + 2) % 3];
                uncovered = Math.Max(uncovered, RemovedFoldDistance(Mesh.GetVertex(b), Mesh.GetVertex(x), Mesh.GetVertex(y), added_has_edge(b, x), added_has_edge(b, y)));
            }
            foreach (int t in ta) {
                Index3i tv = Mesh.GetTriangle(t);
                if (tv.a != b && tv.b != b && tv.c != b) continue;
                int x = tv.a != a && tv.a != b ? tv.a : tv.b != a && tv.b != b ? tv.b : tv.c;
                bool inPair = false;
                foreach (int p in existingDead) {
                    Index3i pv = Mesh.GetTriangle(p);
                    if (pv.a == x || pv.b == x || pv.c == x) inPair = true;
                }
                if (inPair == false && added_has_edge(b, x) == false)
                    uncovered = Math.Max(uncovered, Mesh.GetVertex(b).Distance(Mesh.GetVertex(x)));
            }
            if (improves(0, uncovered, true) == false)
                return false;
            Vector3d pa = Mesh.GetVertex(a);
            var old = new List<Index3i>();
            var references = save_references(removed);
            foreach (int t in removed) { old.Add(Mesh.GetTriangle(t)); remove_triangle(t); }
            var tids = new List<int>();
            foreach (Index3i t in added) {
                int tid = Mesh.AppendTriangle(t.a, t.b, t.c);
                if (tid < 0) {
                    foreach (int u in tids) remove_triangle(u);
                    for (int j = 0; j < old.Count; ++j) {
                        int back = Mesh.AppendTriangle(old[j].a, old[j].b, old[j].c);
                        if (back >= 0) { mark_dirty(back); restore_reference(back, references[j]); }
                    }
                    return false;
                }
                tids.Add(tid);
                mark_dirty(tid);
            }
            if (Mesh.GetVtxEdgeCount(a) == 0) {
                if (atPosition != null) position_remove(a, pa);
                Mesh.RemoveVertex(a);
            }
            // (a vertex that lost all its triangles with the pair is not kept)
            foreach (Index3i t in old)
                for (int k = 0; k < 3; ++k)
                    if (t[k] != a && Mesh.IsVertex(t[k]) && Mesh.GetVtxEdgeCount(t[k]) == 0) {
                        if (atPosition != null) position_remove(t[k], Mesh.GetVertex(t[k]));
                        Mesh.RemoveVertex(t[k]);
                    }
            touched.Add(b);
            addedIds.AddRange(tids);
            commit_drift();
            ZeroLengthEdgesMerged++;
            return true;
        }

        // (AllowZeroVolumePocketRemoval) ta and tb share an edge and their third corners c, d are two vertices at exactly the same position: the
        // same triangle twice, once in each direction, a fold that encloses nothing (#2904: a fold on a seam, whose vertices are fixed, so that no
        // move or contraction opens it). Both are removed and c is merged into d, or d into c (a fixed one is kept first); no point moves. The
        // merge is the one of a zero-length edge, with its checks: the triangles around the kept vertex close one cycle, and improves
        bool try_remove_folded_pair(int ta, int tb)
        {
            if (stopped)
                return false;
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            for (int k = 0; k < 3; ++k) {
                if (across(ta, a[k], a[(k + 1) % 3]) != tb)
                    continue;
                int c = a[(k + 2) % 3], d = IndexUtil.find_tri_other_vtx(a[k], a[(k + 1) % 3], b.array);
                if (d < 0 || c == d || Mesh.GetVertex(c) != Mesh.GetVertex(d))
                    continue;
                if (is_fixed(c) && is_fixed(d) == false) { int x = c; c = d; d = x; }
                return try_merge_zero_length(c, d) || try_merge_zero_length(d, c);
            }
            return false;
        }

        internal static bool IsZeroLengthContraction(Vector3d pa, Vector3d pb, Vector3d p) { return p == pb && pa == p; }

        // contract edge (a, b): b is kept, at position p
        [MethodImpl(JitHints.Optimize)]
        bool try_collapse(int a, int b, Vector3d p)
        {
            int eid = Mesh.FindEdge(a, b);
            // (the merge first; where it refuses, the plain contraction below gets its turn, so, edit by edit, the option does no worse than the default; the final counts are not guaranteed to be better)
            if (AllowZeroVolumePocketRemoval && eid >= 0 && stopped == false && IsZeroLengthContraction(Mesh.GetVertex(a), Mesh.GetVertex(b), p) && try_merge_zero_length(a, b))
                return true;
            if (stopped || eid < 0 || collapse_keeps_boundary(a, b, eid, p) == false)
                return false;
            if (FixedHard && (hard_fixed(a) || (hard_fixed(b) && p != Mesh.GetVertex(b))))
                return false;
            if (AllowedPositionF != null && p != Mesh.GetVertex(b) && AllowedPositionF(b, p) == false)
                return false;
            bool lockedEdge = has_locks && locked(a, b);
            if (lockedEdge && AllowLockedContraction == false)
                return false;
            // (a rule-locked edge at a moves with the contraction to b: it must be locked there as well, else it would be lost;
            // in the final stage of RuleLocksFollow a lock of RuleLockedEdges moves with it instead)
            if (LockedEdgeF != null || RuleLockedEdges != null) {
                foreach (int x in Mesh.VtxVerticesItr(a)) {
                    if (x == b || rule_locked(a, x) == false)
                        continue;
                    bool follows = followRuleLocks && RuleLockedEdges.Contains(LockedKey(a, x)) && (LockedEdgeF == null || LockedEdgeF(a, x) == false);
                    if (follows == false && rule_locked(b, x) == false && (LockedEdges == null || LockedEdges.Contains(LockedKey(b, x)) == false))
                        return false;
                }
            }
            bool setLocked = LockedEdges != null && LockedEdges.Contains(LockedKey(a, b));
            begin_edit();
            foreach (int t in Mesh.VtxTrianglesItr(a)) {
                removed.Add(t);
                Index3i tv = Mesh.GetTriangle(t);
                if (tv.a == b || tv.b == b || tv.c == b)
                    continue;
                added.Add(new Index3i(tv.a == a ? b : tv.a, tv.b == a ? b : tv.b, tv.c == a ? b : tv.c));
                addedFrom.Add(removed.Count - 1);
            }
            if (p != Mesh.GetVertex(b)) {
                foreach (int t in Mesh.VtxTrianglesItr(b)) {
                    Index3i tv = Mesh.GetTriangle(t);
                    if (tv.a == a || tv.b == a || tv.c == a)
                        continue;
                    removed.Add(t);
                    added.Add(tv);
                    addedFrom.Add(removed.Count - 1);
                }
            }
            movedV = b; movedPos = p; vanishing = a;
            bool ok = improves(Math.Max(p.Distance(Mesh.GetVertex(a)), p.Distance(Mesh.GetVertex(b))));
            movedV = -1;
            if (ok == false)
                return false;
            Vector3d pa = Mesh.GetVertex(a);
            DMesh3.EdgeCollapseInfo info;
            // (the triangles of a: removed or moved to b)
            foreach (int t in Mesh.VtxTrianglesItr(a))
                pairsStale.Add(t);
            // (the locks at a move to b; a locked edge that is contracted is gone)
            List<int> lockedAtA = null;
            if (LockedEdges != null && LockedEdges.Count > 0) {
                foreach (int x in Mesh.VtxVerticesItr(a))
                    if (x != b && LockedEdges.Contains(LockedKey(a, x))) (lockedAtA ?? (lockedAtA = new List<int>())).Add(x);
            }
            List<int> ruleLockedAtA = null;
            if (followRuleLocks) {
                foreach (int x in Mesh.VtxVerticesItr(a))
                    if (x != b && RuleLockedEdges.Contains(LockedKey(a, x))) (ruleLockedAtA ?? (ruleLockedAtA = new List<int>())).Add(x);
            }
            if (Mesh.CollapseEdge(b, a, out info) != MeshResult.Ok)
                return false;
            // (two triangles are gone without a mark_dirty)
            foreach (int t in removed)
                drop_from_far_trees(t);
            if (ruleLockedAtA != null) {
                if (RuleLockedEdges.Contains(LockedKey(a, b)) == false) {
                    if (FixedVertexF != null && FixedVertexF(b)) RuleLocksReroutedThroughFixed++;
                    else RuleLocksReroutedThroughOther++;
                }
                foreach (int x in ruleLockedAtA) {
                    RuleLockedEdges.Remove(LockedKey(a, x));
                    RuleLockedEdges.Add(LockedKey(b, x));
                }
            }
            if (lockedAtA != null) {
                foreach (int x in lockedAtA) {
                    LockedEdges.Remove(LockedKey(a, x));
                    LockedEdges.Add(LockedKey(b, x));
                }
            }
            if (lockedEdge) {
                LockedEdges?.Remove(LockedKey(a, b));
                if (followRuleLocks) RuleLockedEdges.Remove(LockedKey(a, b));
                if (setLocked) LockedContractions++;
                else RuleLockedContractions++;
            }
            if (atPosition != null)
                position_remove(a, pa);
            set_vertex(b, p);
            foreach (int t in Mesh.VtxTrianglesItr(b))
                mark_dirty(t);
            touched.Add(b);
            commit_drift();
            Collapses++;
            if (lastAcceptWasNeutral)
                NeutralContractions++;
            return true;
        }

        // (AllowZeroAreaLockedFlips) the flip of edge a-b of the triangles (a, b, c) and (b, a, d): one of them has exactly zero area with a-b its longest edge,
        // and the two new triangles (c, d, b) and (d, c, a) both have a positive area: the covered set is the same
        bool zero_area_long_edge_flip(int a, int b, int c, int d)
        {
            return ZeroAreaLongEdgeFlip(Mesh.GetVertex(a), Mesh.GetVertex(b), Mesh.GetVertex(c), Mesh.GetVertex(d));
        }

        internal static bool ZeroAreaLongEdgeFlip(Vector3d pa, Vector3d pb, Vector3d pc, Vector3d pd)
        {
            // (exact: IsDegenerate decides collinearity with exact predicates, as is_bad does)
            Triangle3d t0 = new Triangle3d(pa, pb, pc), t1 = new Triangle3d(pb, pa, pd);
            bool z0 = ExactTriangleIntersection.IsDegenerate(ref t0), z1 = ExactTriangleIntersection.IsDegenerate(ref t1);
            if (z0 == z1)
                return false;   // (both zero: no flip makes positive areas; none zero: not a sliver flip)
            // the apex of the zero-area triangle lies on a-b: collinear (exact) and inside the box of a-b, then on the segment, so a-b is the longest edge
            Vector3d x = z0 ? pc : pd;
            if (x.x < Math.Min(pa.x, pb.x) || x.x > Math.Max(pa.x, pb.x) || x.y < Math.Min(pa.y, pb.y) || x.y > Math.Max(pa.y, pb.y) || x.z < Math.Min(pa.z, pb.z) || x.z > Math.Max(pa.z, pb.z))
                return false;
            Triangle3d n0 = new Triangle3d(pc, pd, pb), n1 = new Triangle3d(pd, pc, pa);
            return ExactTriangleIntersection.IsDegenerate(ref n0) == false && ExactTriangleIntersection.IsDegenerate(ref n1) == false;
        }

        bool try_flip(int eid)
        {
            if (stopped || Mesh.IsEdge(eid) == false || Mesh.IsBoundaryEdge(eid))
                return false;
            // as DMesh3.FlipEdge: edge a -> b in t0 = (a, b, c), t1 has d; afterwards t0 = (c, d, b), t1 = (d, c, a)
            Index2i ev = Mesh.GetEdgeV(eid), et = Mesh.GetEdgeT(eid);
            int a = ev.a, b = ev.b;
            int[] t0v = Mesh.GetTriangle(et.a).array, t1v = Mesh.GetTriangle(et.b).array;
            int c = IndexUtil.orient_tri_edge_and_find_other_vtx(ref a, ref b, t0v);
            int d = IndexUtil.find_tri_other_vtx(a, b, t1v);
            if (c < 0 || d < 0 || c == d || Mesh.FindEdge(c, d) >= 0)
                return false;
            bool degenerateFlip = false;
            if (has_locks && locked(a, b)) {
                if (AllowZeroAreaLockedFlips == false || (LockedEdges != null && LockedEdges.Contains(LockedKey(a, b))) || (RuleLockedEdges != null && RuleLockedEdges.Contains(LockedKey(a, b))) || zero_area_long_edge_flip(a, b, c, d) == false)
                    return false;
                degenerateFlip = true;
            }
            begin_edit();
            removed.Add(et.a); removed.Add(et.b);
            added.Add(new Index3i(c, d, b)); addedFrom.Add(-1);
            added.Add(new Index3i(d, c, a)); addedFrom.Add(-1);
            // how far the surface moves, the smallest of three bounds. (1) Let p on a-b and q on c-d be their nearest
            // points; with c and d moved by p - q, the segment c-d meets a-b at p (on both closed segments), so the
            // four points lie in one plane and both pairs of triangles cover the same convex quad (or triangle): twice
            // the distance of the segments. (2) A point of (c, d, b) or (d, c, a) with c replaced by its nearest point
            // in (a, b, d) lies in it: the new triangles are within the distance of c to (a, b, d) of the old ones; the
            // old ones within the distance of a to (c, d, b) or of b to (d, c, a) of the new ones, by the same
            // argument. (3) A convex quad in one plane (exact: coplanar, the diagonals cross properly): the same set, 0
            Vector3d pa = pos(a), pb = pos(b), pc = pos(c), pd = pos(d);
            double crossing = 2 * segments_distance(pa, pb, pc, pd);
            double general = Math.Max(Math.Min(triangle_distance_bound(pc, pa, pb, pd), triangle_distance_bound(pd, pa, pb, pc)),
                Math.Min(triangle_distance_bound(pa, pc, pd, pb), triangle_distance_bound(pb, pd, pc, pa)));
            double surface = Math.Min(crossing, general);
            if (surface > 0 && flat_convex(pa, pb, pc, pd))
                surface = 0;
            if (improves(0, surface, true) == false)
                return false;
            DMesh3.EdgeFlipInfo info;
            if (Mesh.FlipEdge(eid, out info) != MeshResult.Ok)
                return false;
            mark_dirty(et.a); mark_dirty(et.b);
            touched.Add(a); touched.Add(b);
            // (FlipEdge keeps the two ids: t0 = (c, d, b), t1 = (d, c, a))
            addedIds.Add(et.a); addedIds.Add(et.b);
            commit_drift();
            Flips++;
            if (degenerateFlip) ZeroAreaLockedFlips++;
            return true;
        }

        // the triangle across edge (u, v) from t, or -1
        int across(int t, int u, int v)
        {
            int eid = Mesh.FindEdge(u, v);
            if (eid < 0) return -1;
            Index2i et = Mesh.GetEdgeT(eid);
            return (et.a == t) ? et.b : (et.b == t) ? et.a : -1;
        }

        // two caps on both sides of edge (a, b), T = (a, b, c) and U = (b, a, d), whose apexes lie between a and b
        // (a flip gives two caps again): T and U removed, and the edges of their neighbours that run along
        // the segment split at the other apex, so that the two sides are zipped together. With the order a, c,
        // d, b along the edge: N1 = (c, b, x) across (b, c) becomes (c, d, x), (d, b, x); N2 = (d, a, y) across
        // (a, d) becomes (d, c, y), (c, a, y).
        [MethodImpl(JitHints.Optimize)]
        bool try_zip(int eid)
        {
            if (stopped || Mesh.IsEdge(eid) == false || Mesh.IsBoundaryEdge(eid))
                return false;
            Index2i ev = Mesh.GetEdgeV(eid), et = Mesh.GetEdgeT(eid);
            int a = ev.a, b = ev.b;
            int tT = et.a, tU = et.b;
            int c = IndexUtil.orient_tri_edge_and_find_other_vtx(ref a, ref b, Mesh.GetTriangle(tT).array);
            int d = IndexUtil.find_tri_other_vtx(a, b, Mesh.GetTriangle(tU).array);
            if (c < 0 || d < 0 || c == d || Mesh.FindEdge(c, d) >= 0)
                return false;
            if (has_locks && (triangle_locked(tT) || triangle_locked(tU)))
                return false;
            Vector3d pa = pos(a), ab = pos(b) - pa;
            double sc = (pos(c) - pa).Dot(ab) / ab.LengthSquared, sd = (pos(d) - pa).Dot(ab) / ab.LengthSquared;
            if (!(sc > 0 && sc < 1 && sd > 0 && sd < 1) || sc == sd)
                return false;
            int n1, n2, x, y;
            begin_edit();
            removed.Add(tT); removed.Add(tU);
            if (sc < sd) {
                n1 = across(tT, b, c); n2 = across(tU, a, d);
                if (n1 < 0 || n2 < 0) return false;
                x = IndexUtil.find_tri_other_vtx(b, c, Mesh.GetTriangle(n1).array);
                y = IndexUtil.find_tri_other_vtx(a, d, Mesh.GetTriangle(n2).array);
                added.Add(new Index3i(c, d, x)); added.Add(new Index3i(d, b, x));
                added.Add(new Index3i(d, c, y)); added.Add(new Index3i(c, a, y));
            } else {
                // order a, d, c, b: N1 = (a, c, x) across (c, a) becomes (a, d, x), (d, c, x); N2 = (b, d, y) across
                // (d, b) becomes (b, c, y), (c, d, y)
                n1 = across(tT, c, a); n2 = across(tU, d, b);
                if (n1 < 0 || n2 < 0) return false;
                x = IndexUtil.find_tri_other_vtx(c, a, Mesh.GetTriangle(n1).array);
                y = IndexUtil.find_tri_other_vtx(d, b, Mesh.GetTriangle(n2).array);
                added.Add(new Index3i(a, d, x)); added.Add(new Index3i(d, c, x));
                added.Add(new Index3i(b, c, y)); added.Add(new Index3i(c, d, y));
            }
            if (n1 == n2 || n1 == tU || n2 == tT || x < 0 || y < 0 || x == d || y == c || x == y)
                return false;
            removed.Add(n1); removed.Add(n2);
            for (int k = 0; k < 4; ++k)
                addedFrom.Add(k < 2 ? 2 : 3);
            // (the new edges must not exist yet: (d, x), (c, y))
            if (Mesh.FindEdge(d, x) >= 0 || Mesh.FindEdge(c, y) >= 0)
                return false;
            // how far the surface moves: with c and d moved onto the segment a-b, the old and the new triangles cover
            // the same set, so at most twice the larger distance of c, d to the segment
            double surface = 2 * Math.Max(segment_distance(pos(c), pa, pos(b)), segment_distance(pos(d), pa, pos(b)));
            if (improves(0, surface, true) == false)
                return false;
            var old = new List<Index3i>();
            var references = save_references(removed);
            foreach (int t in removed) {
                old.Add(Mesh.GetTriangle(t));
                remove_triangle(t);
            }
            var tids = new List<int>();
            foreach (Index3i t in added) {
                int tid = Mesh.AppendTriangle(t.a, t.b, t.c);
                if (tid < 0) {
                    // (not expected: the checks above keep the mesh manifold) undone, the old triangles with their
                    // references
                    foreach (int u in tids)
                        remove_triangle(u);
                    for (int j = 0; j < old.Count; ++j) {
                        int back = Mesh.AppendTriangle(old[j].a, old[j].b, old[j].c);
                        mark_dirty(back);
                        if (back >= 0)
                            restore_reference(back, references[j]);
                    }
                    return false;
                }
                tids.Add(tid);
                mark_dirty(tid);
            }
            touched.Add(c); touched.Add(d);
            addedIds.AddRange(tids);
            commit_drift();
            Zips++;
            return true;
        }

        // a strip: the degenerate triangles and slivers (below OrientedArea times the degenerate area) connected to t0
        // across edges (at most MaxStripTriangles; or a part of them, see below), a disk whose
        // boundary is one simple loop, all of its vertices between the two loop vertices farthest apart (e0, e1) along
        // the segment between them, and the loop strictly monotone along it on both sides (the two chains from e0 to
        // e1). A flip gives slivers again, as for the zip of two caps, which this generalizes: the strip is removed and
        // the triangles outside it along both chains are split at the vertices of the other chain, so that both sides
        // share one chain, the vertices of both in their order along the segment; the strip's inner vertices are
        // removed. Each outer triangle (r, p, x) across the loop edge (p, r) becomes (s1, p, x), (s2, s1, x), ...,
        // (r, sm, x), with s1..sm the merged chain's vertices between p and r.
        [MethodImpl(JitHints.Optimize)]
        bool try_strip(int t0)
        {
            // first along the line of t0's longest edge (its vertices within maxLength / 2 of it: a strip that branches
            // is no disk with a monotone boundary, its branches are), then in all directions
            Index3i tv = Mesh.GetTriangle(t0);
            int kl = 0;
            for (int k = 1; k < 3; ++k)
                if (pos(tv[k]).DistanceSquared(pos(tv[(k + 1) % 3])) > pos(tv[kl]).DistanceSquared(pos(tv[(kl + 1) % 3])))
                    kl = k;
            Vector3d l0 = pos(tv[kl]), l1 = pos(tv[(kl + 1) % 3]);
            // (every proposal counts, also those that fail before they are evaluated: at most MaxStripProposals per
            // degenerate triangle, so the cost stays linear in MaxStripTriangles)
            int tried = 0;
            if (EvaluationLimitReached)
                return false;
            foreach (bool alongLine in new[] { true, false }) {
                List<int> strip = strip_around(t0, alongLine ? l0 : Vector3d.Zero, alongLine ? l1 : Vector3d.Zero, alongLine);
                if (strip == null)
                    return false;
                // the largest part of it (in breadth first order) that can be zipped
                for (int m = strip.Count; m >= 2 && tried < MaxStripProposals; --m) {
                    tried++;
                    if (zip_strip(strip.GetRange(0, m), out bool undone))
                        return true;
                    // (an undone edit gives the restored triangles new ids: the strip's ids are stale)
                    if (undone || EvaluationLimitReached)
                        return false;
                }
            }
            return false;
        }

        // the degenerate triangles and slivers connected to t0 across edges, breadth first (at most MaxStripTriangles;
        // alongLine: only those with their vertices within maxLength / 2 of the line through l0 and l1); null if one is
        // at the boundary
        [MethodImpl(JitHints.Optimize)]
        List<int> strip_around(int t0, Vector3d l0, Vector3d l1, bool alongLine)
        {
            // (the direction not normalized: Normalized has an absolute threshold, which would depend on the scale)
            Vector3d dir = l1 - l0;
            double len2 = dir.LengthSquared;
            Index3i t0v = Mesh.GetTriangle(t0);
            double half = 0.5 * maxLength_of(t0v.a), eps = areaEps_of(t0v.a);
            Func<int, bool> near = (v) => {
                Vector3d d = pos(v) - l0;
                return len2 > 0 && (d - (d.Dot(dir) / len2) * dir).Length <= half;
            };
            var strip = new List<int> { t0 };
            var inStrip = new HashSet<int> { t0 };
            for (int i = 0; i < strip.Count && strip.Count < MaxStripTriangles; ++i) {
                Index3i te = Mesh.GetTriEdges(strip[i]);
                for (int k = 0; k < 3 && strip.Count < MaxStripTriangles; ++k) {
                    Index2i et = Mesh.GetEdgeT(te[k]);
                    if (et.b == DMesh3.InvalidID)
                        return null;
                    int nb = (et.a == strip[i]) ? et.b : et.a;
                    // (slivers just above the degenerate area too: a flip of a cap onto one gives a degenerate triangle)
                    if (inStrip.Contains(nb) || (area(nb) >= OrientedArea * eps && is_bad(nb) == false))
                        continue;
                    if (alongLine) {
                        Index3i nv = Mesh.GetTriangle(nb);
                        if (near(nv.a) == false || near(nv.b) == false || near(nv.c) == false)
                            continue;
                    }
                    strip.Add(nb); inStrip.Add(nb);
                }
            }
            return strip;
        }

        // zip the strip (see try_strip) if it is a disk with a monotone boundary and the edit improves
        [MethodImpl(JitHints.Optimize)]
        bool zip_strip(List<int> strip, out bool undone)
        {
            undone = false;
            // (a strip zip removes vertices and edges of its triangles: not where one is fixed hard or locked)
            if (FixedHard || has_locks) {
                foreach (int t in strip) {
                    Index3i stv = Mesh.GetTriangle(t);
                    if (triangle_locked(t) || hard_fixed(stv.a) || hard_fixed(stv.b) || hard_fixed(stv.c))
                        return false;
                }
            }
            var inStrip = new HashSet<int>(strip);
            // its boundary: the directed edges of the strip's triangles whose other side is outside it
            var next = new Dictionary<int, int>();
            var outer = new Dictionary<int, int>();     // the triangle across the loop edge from v to next[v]
            var verts = new HashSet<int>();
            int innerSides = 0;
            foreach (int t in strip) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int u = tv[k], v = tv[(k + 1) % 3];
                    verts.Add(u);
                    int nb = across(t, u, v);
                    if (nb < 0)
                        return false;
                    if (inStrip.Contains(nb)) {
                        innerSides++;
                        continue;
                    }
                    if (next.ContainsKey(u))
                        return false;   // (the boundary passes u twice)
                    next[u] = v;
                    outer[u] = nb;
                }
            }
            // a disk: one loop through all boundary vertices, and Euler characteristic 1
            int n = next.Count, start = int.MaxValue, steps = 0;
            foreach (int v in next.Keys)
                start = Math.Min(start, v);
            for (int v = start; ; ) {
                int nv;
                if (next.TryGetValue(v, out nv) == false || ++steps > n)
                    return false;
                v = nv;
                if (v == start)
                    break;
            }
            if (steps != n || verts.Count - (innerSides / 2 + n) + strip.Count != 1)
                return false;
            var loop = new List<int>(n);
            for (int v = start; loop.Count < n; v = next[v])
                loop.Add(v);
            // the ends: the loop vertices farthest apart
            int i0 = 0, i1 = 0;
            double far = -1;
            for (int i = 0; i < n; ++i)
                for (int j = i + 1; j < n; ++j) {
                    double dd = pos(loop[i]).DistanceSquared(pos(loop[j]));
                    if (dd > far) { far = dd; i0 = i; i1 = j; }
                }
            Vector3d e0 = pos(loop[i0]), dir = pos(loop[i1]) - e0;
            double len2 = dir.LengthSquared;
            if (!(len2 > 0))
                return false;
            var param = new Dictionary<int, double>();
            // every vertex between the ends along the segment; w: the largest distance to the line through them
            double w = 0;
            // (relative to e0, which is exact for nearby points: e0 + s dir would carry the rounding error of the
            // coordinates' size into w)
            foreach (int v in verts) {
                Vector3d dv = pos(v) - e0;
                double s = dv.Dot(dir) / len2;
                if (!(s >= 0 && s <= 1))
                    return false;
                param[v] = s;
                w = Math.Max(w, (dv - s * dir).Length);
            }
            // both chains strictly monotone: from e0 to e1 along the loop, and against it
            var chainA = new List<int>();
            for (int i = i0; ; i = (i + 1) % n) {
                chainA.Add(loop[i]);
                if (i == i1) break;
            }
            var chainB = new List<int>();
            for (int i = i0; ; i = (i + n - 1) % n) {
                chainB.Add(loop[i]);
                if (i == i1) break;
            }
            for (int i = 1; i < chainA.Count; ++i)
                if (!(param[chainA[i]] > param[chainA[i - 1]]))
                    return false;
            for (int i = 1; i < chainB.Count; ++i)
                if (!(param[chainB[i]] > param[chainB[i - 1]]))
                    return false;
            // the merged chain, in the order along the segment (ties by id, so that it is deterministic)
            var merged = new List<int>(chainA);
            merged.AddRange(chainB.GetRange(1, chainB.Count - 2));
            merged.Sort((x, y) => { int c = param[x].CompareTo(param[y]); return c != 0 ? c : x.CompareTo(y); });
            var rank = new Dictionary<int, int>();
            for (int i = 0; i < merged.Count; ++i)
                rank[merged[i]] = i;
            // the edit: the strip and the split outer triangles removed, those outer triangles split along the merged
            // chain. An outer triangle with |rank[r] - rank[p]| == 1 is not split at all; leaving it untouched avoids
            // stamping the strip's editDrift onto it (#2355). Proof of Hausdorff(R, A) <= 2 w and (J1)-(J3):
            // docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md section 3.6.
            begin_edit();
            removed.AddRange(strip);
            var outerSet = new HashSet<int>();
            foreach (int p in loop) {
                int r = next[p], o = outer[p];
                int x = IndexUtil.find_tri_other_vtx(p, r, Mesh.GetTriangle(o).array);
                if (x < 0 || verts.Contains(x) || outerSet.Add(o) == false)
                    return false;
                int ip = rank[p], ir = rank[r], step = (ir > ip) ? 1 : -1;
                if (ir == ip + step)
                    continue;
                removed.Add(o);
                int from = removed.Count - 1;
                for (int i = ip; i != ir; i += step) {
                    added.Add(new Index3i(merged[i + step], merged[i], x));
                    addedFrom.Add(from);
                }
            }
            // manifold afterwards: every directed edge of the added triangles once, on an edge that no kept triangle
            // runs through in the same direction and at most one kept triangle uses
            var removedSet = new HashSet<int>(removed);
            var directed = new HashSet<Index2i>();
            foreach (Index3i t in added)
                for (int k = 0; k < 3; ++k) {
                    int u = t[k], v = t[(k + 1) % 3];
                    if (directed.Add(new Index2i(u, v)) == false)
                        return false;
                    int eid = Mesh.FindEdge(u, v);
                    if (eid < 0)
                        continue;
                    Index2i et = Mesh.GetEdgeT(eid);
                    int kept = 0;
                    foreach (int kt in new[] { et.a, et.b }) {
                        if (kt == DMesh3.InvalidID || removedSet.Contains(kt))
                            continue;
                        kept++;
                        if (runs(Mesh.GetTriangle(kt), u, v))
                            return false;
                    }
                    if (kept > 1)
                        return false;
                }
            // how far the surface moves: with every vertex of the strip moved onto the line through e0 and e1 (by at
            // most w, in their order along it), the strip is a segment covered by the merged chain, and each outer
            // triangle and its split cover the same set; so do the old and the new triangles: at most 2 w
            if (improves(0, 2 * w, true) == false)
                return false;
            // (the split triangles keep the group of the outer triangle they replace)
            var old = new List<Index3i>();
            var groups = new List<int>();
            var references = save_references(removed);
            foreach (int t in removed) {
                old.Add(Mesh.GetTriangle(t));
                groups.Add(Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(t) : -1);
                remove_triangle(t);
            }
            var tids = new List<int>();
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                int tid = Mesh.AppendTriangle(t.a, t.b, t.c, groups[addedFrom[i]]);
                if (tid < 0) {
                    // (not expected: the checks above keep the mesh manifold) undone
                    foreach (int u in tids)
                        remove_triangle(u);
                    for (int j = 0; j < old.Count; ++j) {
                        int back = Mesh.AppendTriangle(old[j].a, old[j].b, old[j].c, groups[j]);
                        if (back >= 0) {
                            mark_dirty(back);
                            restore_reference(back, references[j]);
                        }
                    }
                    undone = true;
                    return false;
                }
                tids.Add(tid);
                mark_dirty(tid);
            }
            // the strip's inner vertices are left without triangles
            foreach (int v in verts)
                if (rank.ContainsKey(v) == false && Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0) {
                    if (atPosition != null)
                        position_remove(v, Mesh.GetVertex(v));
                    Mesh.RemoveVertex(v, false, false);
                }
            foreach (int v in verts)
                touched.Add(v);
            addedIds.AddRange(tids);
            commit_drift();
            Zips++;
            StripZips++;
            return true;
        }

        // v / |v|, or 0 if v is 0 or not finite, computed as Vector3d.Normalize does (times 1 / |v|, so the bits are the
        // same where that one is above its threshold) but without the threshold: Normalized returns 0 below the absolute
        // MathUtil.Epsilon, which made the edits depend on the scale. Components below 1e-150 or above 1e150, whose
        // squares would underflow or overflow, are first scaled by an exact power of two. So 2^k v gives the same unit
        // vector as v, bit for bit
        internal static Vector3d unit(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0 && m < double.PositiveInfinity))
                return Vector3d.Zero;
            if (m < 1e-150)
                v *= 4.149515568880993E+180;        // 2^600
            else if (m > 1e150)
                v *= 2.409919865102884E-181;        // 2^-600
            double l = v.Length;
            double inv = 1.0 / l;
            return new Vector3d(v.x * inv, v.y * inv, v.z * inv);
        }

        // the unit normal of a triangle as DMesh3.GetTriNormal computes it (MathUtil.Normal: the unit edges a-b and b-c,
        // their cross product made unit), with unit() instead of Normalize: the same bits where both are longer than
        // MathUtil.Epsilon, and no threshold below it
        Vector3d tri_normal(int tid)
        {
            Index3i t = Mesh.GetTriangle(tid);
            Vector3d a = Mesh.GetVertex(t.a), b = Mesh.GetVertex(t.b), c = Mesh.GetVertex(t.c);
            return unit(unit(b - a).Cross(unit(c - b)));
        }

        // the unit in the last place of x >= 0 (a power of two; the smallest subnormal for 0 and subnormals; NaN if not
        // finite)
        static double ulp(double x)
        {
            if (!(x < double.PositiveInfinity))
                return double.NaN;
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            // (2^(e - 1075): a normal number for e > 52, else the subnormal with that one bit)
            return e > 52 ? BitConverter.Int64BitsToDouble((long)(e - 52) << 52)
                : e > 0 ? BitConverter.Int64BitsToDouble(1L << (e - 1)) : double.Epsilon;
        }

        // the positions with vertices of different exact points (PointIdF), each as its vertices in id order; in order
        // of their smallest vertex id (deterministic)
        List<List<int>> false_contacts()
        {
            var groups = new List<List<int>>();
            foreach (List<int> list in atPosition.Values) {
                if (list.Count < 2)
                    continue;
                int first = -1;
                bool differ = false;
                foreach (int v in list) {
                    int id = PointIdF(v);
                    if (id < 0) continue;
                    if (first < 0) first = id;
                    else if (id != first) differ = true;
                }
                if (differ) {
                    var g = new List<int>(list);
                    g.Sort();
                    groups.Add(g);
                }
            }
            groups.Sort((x, y) => x[0].CompareTo(y[0]));
            return groups;
        }

        // the vertices of the contact g that may be moved off it, in the order they are tried
        List<int> contact_vertices(List<int> g)
        {
            // the exact point with the most vertices here stays (where the solid touches itself, its vertices
            // must keep sharing the position; ties: the point of the smallest vertex); of the others only a
            // point with a single vertex here is moved, so no contact of one exact point is broken up (a point
            // with several vertices here stays, and the position is counted as left)
            var count = new Dictionary<int, int>();
            foreach (int v in g) {
                int c;
                count.TryGetValue(PointIdF(v), out c);
                count[PointIdF(v)] = c + 1;
            }
            int keep = PointIdF(g[0]);
            foreach (int v in g)
                if (count[PointIdF(v)] > count[keep]) keep = PointIdF(v);
            var movable = new List<int>();
            foreach (int v in g)
                if (PointIdF(v) != keep && count[PointIdF(v)] == 1) movable.Add(v);
            var order = new List<int>();
            foreach (int v in movable) if (FixedVertexF == null || FixedVertexF(v) == false) order.Add(v);
            foreach (int v in movable) if (FixedVertexF != null && FixedVertexF(v)) order.Add(v);
            return order;
        }

        // separate the contacts the rounding made: move one vertex of a contact off its position, towards the centroid
        // of its neighbours or along its normal (both ways), from a few units in the last place up to maxLength; a move
        // is applied if it adds neither an intersection nor a degenerate triangle (improves, as every edit), so the
        // vertex then meets the other sheet nowhere. Vertices that are not fixed first; a fixed vertex (FixedVertexF,
        // eg an input point) is moved only as a fallback, where no vertex of the contact that is not fixed could be
        // moved (its double is then no longer its exact point, by a few units in the last place: a contact counts as a
        // defect, a moved input point does not). Returns the moves applied
        int separate_false_contacts()
        {
            int moved = 0;
            // a vertex whose moves all failed is not tried again (a later move elsewhere rarely frees it, and each try
            // costs up to three directions per step)
            var failed = new HashSet<int>();
            for (bool again = true; again && EvaluationLimitReached == false; ) {
                again = false;
                foreach (List<int> g in false_contacts()) {
                    List<int> order = contact_vertices(g);
                    if (diag != null) diag_begin_contact(Mesh.GetVertex(g[0]));
                    foreach (int v in order) {
                        if (failed.Contains(v) || Mesh.IsVertex(v) == false || Mesh.IsBoundaryVertex(v) || Mesh.GetVtxEdgeCount(v) == 0)
                            continue;
                        if (try_separate(v)) {
                            moved++;
                            again = true;
                            break;
                        }
                        failed.Add(v);
                    }
                    if (diag != null) diag_end();
                }
            }
            return moved;
        }

        bool try_separate(int v)
        {
            Vector3d c = Mesh.GetVertex(v), ctr = Vector3d.Zero, n = Vector3d.Zero;
            int k = 0;
            foreach (int u in Mesh.VtxVerticesItr(v)) { ctr += Mesh.GetVertex(u); k++; }
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i tv = Mesh.GetTriangle(t);
                Vector3d a = Mesh.GetVertex(tv.a);
                n += (Mesh.GetVertex(tv.b) - a).Cross(Mesh.GetVertex(tv.c) - a);
            }
            var dirs = new List<Vector3d>();
            if (k > 0) dirs.Add(unit(ctr / k - c));
            dirs.Add(unit(n));
            dirs.Add(-unit(n));
            double largest = Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z)));
            // the first step: a few units in the last place of the position; at the origin (no such unit) the unit of
            // the bound of v's component, as in fix_intersection (so the steps do not start in the subnormals)
            double bound = maxLength_of(v);
            double s0 = largest > 0 ? 4 * ulp(largest) : ulp(bound);
            if (!(s0 > 0 && s0 < double.PositiveInfinity))
                return false;
            for (double s = s0; s <= bound; s *= 4)
                foreach (Vector3d d in dirs) {
                    if (d == Vector3d.Zero)
                        continue;
                    if (try_move(v, c + s * d, removesContact: true))
                        return true;
                    if (EvaluationLimitReached)
                        return false;
                }
            return false;
        }

        // the contact pass (see Apply): per group of vertices at one position (in the order of their smallest id), the
        // first vertex of valence 3 whose removal improves; repeated while it removes some (at most once per vertex)
        [MethodImpl(JitHints.Optimize)]
        int remove_contact_vertices()
        {
            int removedNow = 0;
            for (bool again = true; again; ) {
                again = false;
                var groups = new List<List<int>>();
                foreach (List<int> list in atPosition.Values)
                    if (list.Count > 1) {
                        var g = new List<int>(list);
                        g.Sort();
                        groups.Add(g);
                    }
                groups.Sort((x, y) => x[0].CompareTo(y[0]));
                foreach (List<int> g in groups)
                    foreach (int u in g)
                        if (Mesh.IsVertex(u) && coarse_at(u) && try_remove_vertex(u)) {
                            removedNow++;
                            again = true;
                            break;
                        }
            }
            return removedNow;
        }

        // (for tests) the repair without remove_degenerate_corners
        [ThreadStatic] internal static bool NoCornerRemovalOnThisThread;

        // The last resort for degenerate triangles: their corners of valence 3 are removed, then the passes run again. With evaluations of its own
        // (and pair tests, where the stages before it left fewer than a quarter of the budget of a part): the joint stage before it may use up the repair's without reaching the limit, and that is what EvaluationLimitReached is about, so it does not change here
        // (CornerStageStopped says that this budget was used up)
        void corner_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (a repair at its effort limit is over)
            if (EvaluationLimitReached)
                return;
            long evaluationsBefore = maxEvaluations, pairsBefore = pairBudget;
            maxEvaluations = evaluations + (10000 + (long)MaxEvaluationsPerDefect * (bad.Count + pairs.Count)) / CornerEffortDivisor;
            pairBudget = Math.Max(pairBudget, pairTests + part_pair_budget(pairs, bad) / 4 / CornerEffortDivisor);
            if (remove_degenerate_corners(bad) > 0) {
                bad = degenerate_triangles();
                pairs = intersecting_pairs();
                repair_passes(ref pairs, ref bad);
            }
            maxEvaluations = evaluationsBefore;
            pairBudget = pairsBefore;
            CornerStageStopped = EvaluationLimitReached;
            EvaluationLimitReached = StoppedByPairTests = false;
        }
        internal bool CornerStageStopped;

        // removes corners of valence 3 of the degenerate triangles, also where that leaves as many defects (three triangles become one that is
        // still degenerate, whose own corners can then go), again until none is left. Returns how many
        int remove_degenerate_corners(List<int> bad)
        {
            int removedNow = 0;
            var work = new List<int>(bad);
            for (bool again = true; again; ) {
                again = false;
                for (int i = 0; i < work.Count; ++i) {
                    if (Mesh.IsTriangle(work[i]) == false || is_bad(work[i]) == false)
                        continue;
                    Index3i tv = Mesh.GetTriangle(work[i]);
                    for (int k = 0; k < 3; ++k)
                        if (try_remove_vertex(tv[k], true)) {
                            work[i] = addedIds[0];
                            removedNow++;
                            again = true;
                            break;
                        }
                }
            }
            return removedNow;
        }

        // remove u, a vertex of valence 3 with the triangles (u, a, b), (u, b, c), (u, c, a), by the triangle (a, b, c).
        // How far the surface moves: with u moved to its nearest point q in (a, b, c), the three triangles tile (a, b, c)
        // (q in the closed triangle), so the old and the new triangles are within dist(u, (a, b, c)) of each other.
        // (tie: also where it leaves as many defects as before; largestGroup: the new triangle gets the group of the largest of the three, a needle
        // among them does not decide it, else that of the first)
        [MethodImpl(JitHints.Optimize)]
        bool try_remove_vertex(int u, bool largestGroup = false)
        {
            if (Mesh.GetVtxEdgeCount(u) != 3 || Mesh.IsBoundaryVertex(u) || EvaluationLimitReached)
                return false;
            if (hard_fixed(u))
                return false;
            if (has_locks) {
                foreach (int x in Mesh.VtxVerticesItr(u))
                    if (locked(u, x)) return false;
            }
            int[] fan = new int[3];
            int nf = 0;
            foreach (int t in Mesh.VtxTrianglesItr(u)) {
                if (nf == 3) return false;
                fan[nf++] = t;
            }
            if (nf != 3)
                return false;
            // the ring a, b, c in the orientation of the fan
            Index3i t0 = Mesh.GetTriangle(fan[0]);
            int k0 = t0.a == u ? 0 : t0.b == u ? 1 : 2;
            int a = t0[(k0 + 1) % 3], b = t0[(k0 + 2) % 3], c = -1;
            foreach (int t in fan) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (tv[k] != u && tv[k] != a && tv[k] != b)
                        c = tv[k];
            }
            if (c < 0 || runs3(fan, u, b, c) == false || runs3(fan, u, c, a) == false
                || Mesh.FindTriangle(a, b, c) != DMesh3.InvalidID)
                return false;
            begin_edit();
            removed.Add(fan[0]); removed.Add(fan[1]); removed.Add(fan[2]);
            added.Add(new Index3i(a, b, c)); addedFrom.Add(-1);
            var tri = new Triangle3d(pos(a), pos(b), pos(c));
            // (the distance to the nearest point, not DistPoint3Triangle3.Get: its closed form subtracts terms of the
            // triangle's squared size and loses the distance below about 1e-8 of that size)
            var dist = new DistPoint3Triangle3(pos(u), tri);
            dist.GetSquared();
            double surface = Math.Max(pos(u).Distance(dist.TriangleClosest), dist.Get());
            if (improves(0, surface, true, true) == false)
                return false;
            int from = fan[0];
            if (largestGroup)
                for (int i = 1; i < 3; ++i)
                    if (Mesh.GetTriArea(fan[i]) > Mesh.GetTriArea(from))
                        from = fan[i];
            int gid = Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(from) : -1;
            var old = new Index3i[3];
            var oldGid = new int[3];
            var references = save_references(removed);
            for (int i = 0; i < 3; ++i) {
                old[i] = Mesh.GetTriangle(fan[i]);
                oldGid[i] = Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(fan[i]) : -1;
                remove_triangle(fan[i]);
            }
            int tid = Mesh.AppendTriangle(a, b, c, gid);
            if (tid < 0) {
                // (not expected: (a, b, c) does not exist and each of its edges loses a fan triangle) undone
                for (int i = 0; i < 3; ++i) {
                    int back = Mesh.AppendTriangle(old[i].a, old[i].b, old[i].c, oldGid[i]);
                    if (back >= 0) {
                        mark_dirty(back);
                        restore_reference(back, references[i]);
                    }
                }
                return false;
            }
            mark_dirty(tid);
            if (atPosition != null)
                position_remove(u, Mesh.GetVertex(u));
            Mesh.RemoveVertex(u, false, false);
            touched.Add(a); touched.Add(b); touched.Add(c);
            addedIds.Add(tid);
            commit_drift();
            VertexRemovals++;
            return true;
        }

        // does one of the triangles run through u, v, w (in this cyclic order)
        bool runs3(int[] tris, int u, int v, int w)
        {
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                if (runs(tv, u, v) && runs(tv, v, w))
                    return true;
            }
            return false;
        }

        // does triangle t run through u then v
        static bool runs(Index3i t, int u, int v)
        {
            return (t.a == u && t.b == v) || (t.b == u && t.c == v) || (t.c == u && t.a == v);
        }

        // move the boundary vertex v to s from its input position along one of its two boundary edges (not to or
        // past their other ends). So that it stays on the input curve over several edits: only along an edge of the
        // input boundary whose other end u is where it was, and towards the same u as before if v was slid already
        [MethodImpl(JitHints.Optimize)]
        bool try_slide(int v, double s)
        {
            Vector3d p;
            if (stopped || Mesh.IsBowtieVertex(v) || inputBoundary.TryGetValue(v, out p) == false)
                return false;
            int before;
            bool slid = slidTowards.TryGetValue(v, out before);
            foreach (int eid in Mesh.VtxEdgesItr(v)) {
                if (Mesh.IsBoundaryEdge(eid) == false)
                    continue;
                Index2i ev = Mesh.GetEdgeV(eid);
                int u = (ev.a == v) ? ev.b : ev.a;
                Vector3d pu;
                if ((slid && u != before) || inputBoundaryEdges.Contains(new Index2i(Math.Min(v, u), Math.Max(v, u))) == false
                    || inputBoundary.TryGetValue(u, out pu) == false || Mesh.GetVertex(u) != pu)
                    continue;
                Vector3d d = pu - p;
                double len = d.Length;
                if (s < len && try_move(v, p + (s / len) * d)) {
                    slidTowards[v] = u;
                    return true;
                }
            }
            return false;
        }

        // move v to p (a boundary vertex only by try_slide)
        [MethodImpl(JitHints.Optimize)]
        bool try_move(int v, Vector3d p, bool removesContact = false)
        {
            if (p == Mesh.GetVertex(v) || double.IsNaN(p.x + p.y + p.z) || hard_fixed(v))
                return false;
            if (AllowedPositionF != null && AllowedPositionF(v, p) == false)
                return false;
            if (stopped)
                return false;
            begin_edit();
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
                addedFrom.Add(removed.Count - 1);
            }
            movedV = v; movedPos = p;
            bool ok = improves(p.Distance(Mesh.GetVertex(v)), removesContact: removesContact);
            movedV = -1;
            if (ok == false)
                return false;
            set_vertex(v, p);
            foreach (int t in Mesh.VtxTrianglesItr(v))
                mark_dirty(t);
            touched.Add(v);
            commit_drift();
            Moves++;
            return true;
        }

        // the vertices by position
        void index_positions()
        {
            // (sized for the vertices: no rehash while it fills; the capacity does not change the order of its entries)
            atPosition = new Dictionary<Vector3d, List<int>>(Mesh.VertexCount);
            canonId = new int[Mesh.MaxVertexID];
            foreach (int vid in Mesh.VertexIndices())
                position_add(vid, Mesh.GetVertex(vid));
        }

        void set_vertex(int v, Vector3d p)
        {
            meshEdits++;
            snapshot_before_edit();
            if (atPosition != null) {
                position_remove(v, Mesh.GetVertex(v));
                position_add(v, p);
            }
            Mesh.SetVertex(v, p);
            // (the cached azimuth ranges of the triangles at v; the callers mark them dirty as well)
            foreach (int t in Mesh.VtxTrianglesItr(v))
                drop_range(t);
            // (the callers mark the triangles dirty as well; here so that no position change keeps a triangle exact)
            if (exactAtStart != null)
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (t < exactAtStart.Length)
                        exactAtStart[t] = new Index3i(-1, -1, -1);
        }
    }
}
