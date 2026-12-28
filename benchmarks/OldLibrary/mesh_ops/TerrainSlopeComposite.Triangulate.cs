// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeComposite: whole and partial triangles, their exact triangulation and the nudges of crossings
namespace gs
{
    internal partial class SlopeComposite
    {
        // all faces in the region, no catch point, no terrain boundary inside, and covered by the terrain
        bool slope_whole(int ta, List<int> fl)
        {
            foreach (int fi in fl) {
                var f = O.Faces[fi];
                if (f.Region == false || f.C0 != -1) return false;
                foreach (var oe in f.Edges) {
                    if (O.Sign[oe.P] > 0 || O.Sign[oe.Q] > 0) return false;
                    if (SlopeTerrainOverlay.ekind(oe.Key) == 1 && O.EdgeFaces[oe.Key].b == -1) return false;
                }
            }
            Index3i t = A.GetTriangle(ta);
            foreach (int v in new[] { t.a, t.b, t.c })
                if (O.Container(SlopeTerrainOverlay.vkeyA(v)) < 0) return false;
            return true;
        }

        // a terrain triangle wholly in the region: all its faces in it, no catch point, no boundary of the slope surface
        // inside, and its corners on the slope surface; nothing of it stays (the slope replaces all of it)
        // (the clauses overlap: a catch point needs a positive sign and the reverse; a corner off the slope surface needs a
        // boundary of it inside; and only triangles with a region face are tested, where a face outside the region with
        // D < 0 is cut off by the toe, a boundary. Tests: TerrainTriangleAroundThePit_IsNotWhollyReplaced for the boundary,
        // the pairs sign + catch point and boundary + corners by the composite area checks of the stress tests)
        bool terrain_whole(int tb, List<int> fl)
        {
            foreach (int fi in fl) {
                var f = O.Faces[fi];
                if (f.Region == false || f.C0 != -1) return false;
                foreach (var oe in f.Edges) {
                    if (O.Sign[oe.P] > 0 || O.Sign[oe.Q] > 0) return false;
                    if (SlopeTerrainOverlay.ekind(oe.Key) == 0 && A.IsBoundaryEdge(SlopeTerrainOverlay.eedge(oe.Key))) return false;
                }
            }
            Index3i t = B.GetTriangle(tb);
            foreach (int v in new[] { t.a, t.b, t.c })
                if (O.Container(SlopeTerrainOverlay.vkeyB(v)) < 0) return false;
            return true;
        }

        void emit(bool slope, int group, Vector3d a, Vector3d b, Vector3d c, int parent = -1)
        {
            if (ExactPredicates.Orient2d(a.xy, b.xy, c.xy) < 0) { Vector3d x = b; b = c; c = x; }
            Vector3d ja = joined(a), jb = joined(b), jc = joined(c);
            int ca = vertex(Composite, compVerts, ja), cb = vertex(Composite, compVerts, jb), cc = vertex(Composite, compVerts, jc);
            int tid = Composite.AppendTriangle(ca, cb, cc, group);
            if (tid < 0)
                throw new InvalidOperationException("SlopeComposite: non-manifold composite");
            constructed.Add(tid);
            if (slope && (ja != a || jb != b || jc != c)) joinedSlopes.Add(tid);
            if (slope) {
                int ra = vertex(Region, regionVerts, a), rb = vertex(Region, regionVerts, b), rc = vertex(Region, regionVerts, c);
                int rt = Region.AppendTriangle(ra, rb, rc, group);
                if (rt < 0)
                    throw new InvalidOperationException("SlopeComposite: non-manifold slope region");
                if (parent >= 0) {
                    Index3i pt = A.GetTriangle(parent);
                    RegionParent[rt] = new[] { A.GetVertex(pt.a).xy, A.GetVertex(pt.b).xy, A.GetVertex(pt.c).xy };
                }
            }
        }

        static int vertex(DMesh3 m, Dictionary<Vector3d, int> map, Vector3d p)
        {
            int id;
            if (map.TryGetValue(p, out id)) return id;
            id = m.AppendVertex(p);
            map[p] = id;
            return id;
        }

        // ---------------------------------------------------------------- a partial triangle

        bool partial(bool slope, int tri, List<int> fl)
        {
            PartInput inp;
            if (slope || terrainInputs.TryGetValue(tri, out inp) == false) inp = collect(slope, tri, fl, true);
            if (inp == null) return false;
            return triangulate(slope, tri, slope ? A.GetTriangleGroup(tri) + GroupOffset : terrainGroup, inp);
        }

        // the input of a partial triangle: its nodes (realized positions, and for a catch point its key and the composite
        // it belongs to), its constraints as node pairs, and per edge of the triangle its nodes in order with the flag
        // of each gap (in this overlay's region)
        sealed class PartInput
        {
            public readonly List<Vector3d> Pos = new List<Vector3d>();
            public readonly List<bool> IsCatch = new List<bool>();
            public readonly List<SlopeComposite> Owner = new List<SlopeComposite>();
            public readonly List<long> Key = new List<long>();
            public readonly List<Index2i> Constraints = new List<Index2i>();
            public readonly List<int>[] EdgeNodes = { new List<int>(), new List<int>(), new List<int>() };
            public readonly List<bool>[] EdgeFlags = { new List<bool>(), new List<bool>(), new List<bool>() };
        }

        // edgeConstraints: the sub-pieces of the triangle's edges (in the region for the slope, not in it for the terrain)
        // as constraints; else only in EdgeNodes / EdgeFlags (a terrain triangle that both overlays of a mixed run cut)
        PartInput collect(bool slope, int tri, List<int> fl, bool edgeConstraints)
        {
            int[] tv, te;
            if (slope) {
                Index3i t = A.GetTriangle(tri), e = A.GetTriEdges(tri);
                tv = new[] { t.a, t.b, t.c }; te = new[] { e.a, e.b, e.c };
            } else { tv = O.bTriV[tri]; te = O.bTriE[tri]; }
            var inp = new PartInput();
            var nodeIndex = new Dictionary<Node, int>();
            Func<Node, int> idx = (n) => {
                int i;
                if (nodeIndex.TryGetValue(n, out i)) return i;
                i = inp.Pos.Count; nodeIndex[n] = i;
                Vector3d p = position(slope, n);
                p.x += 0.0; p.y += 0.0;     // (-0 is +0, also as a dictionary key)
                inp.Pos.Add(p); inp.IsCatch.Add(n.Catch); inp.Owner.Add(this); inp.Key.Add(n.Key);
                return i;
            };
            var constraints = inp.Constraints;
            int edgeKind = slope ? 0 : 1;
            // the edges of the triangle: the sub-pieces in the region (slope) or not in it (terrain) are constraints
            for (int j = 0; j < 3; ++j) {
                long c0 = slope ? SlopeTerrainOverlay.vkeyA(tv[j]) : SlopeTerrainOverlay.vkeyB(tv[j]);
                long c1 = slope ? SlopeTerrainOverlay.vkeyA(tv[(j + 1) % 3]) : SlopeTerrainOverlay.vkeyB(tv[(j + 1) % 3]);
                var seq = new List<Node>();
                var flags = new List<bool>();
                if (edge_sequence(edgeKind, te[j], fl, c0, c1, seq, flags) == false) return null;
                for (int k = 0; k + 1 < seq.Count; ++k)
                    if (edgeConstraints && flags[k] == slope) constraints.Add(new Index2i(idx(seq[k]), idx(seq[k + 1])));
                foreach (Node n in seq) inp.EdgeNodes[j].Add(idx(n));
                inp.EdgeFlags[j].AddRange(flags);
            }
            // inside: the catch segments, and the boundary of the other surface next to the region
            foreach (int fi in fl) {
                var f = O.Faces[fi];
                if (f.Region == false) continue;
                if (f.C0 != -1) constraints.Add(new Index2i(idx(C(f.C0)), idx(C(f.C1))));
                foreach (var oe in f.Edges) {
                    if (SlopeTerrainOverlay.ekind(oe.Key) == edgeKind) continue;
                    bool onBoundary = slope ? O.EdgeFaces[oe.Key].b == -1 : O.BoundaryKind(SlopeTerrainOverlay.eedge(oe.Key)) != 0;
                    if (onBoundary == false) continue;
                    int sp = O.Sign[oe.P], sq = O.Sign[oe.Q];
                    if (slope == false && step_part(oe, f, tri, (a, b) => constraints.Add(new Index2i(idx(a), idx(b))))) continue;
                    if (sp < 0 && sq < 0) constraints.Add(new Index2i(idx(V(oe.P)), idx(V(oe.Q))));
                    else if (sp < 0) constraints.Add(new Index2i(idx(V(oe.P)), idx(C(oe.Key))));
                    else if (sq < 0) constraints.Add(new Index2i(idx(C(oe.Key)), idx(V(oe.Q))));
                }
            }
            return inp;
        }

        bool same_step(Node a, Node b)
        {
            if (a.Catch || b.Catch || SlopeTerrainOverlay.vkind(a.Key) != 2 || SlopeTerrainOverlay.vkind(b.Key) != 2) return false;
            int o;
            return SlopeTerrainOverlay.vsecond(a.Key) == SlopeTerrainOverlay.vsecond(b.Key)
                && O.StepTwin.TryGetValue(SlopeTerrainOverlay.vfirst(a.Key), out o) && o == SlopeTerrainOverlay.vfirst(b.Key);
        }

        // the edge oe of the slope is one side of a step whose other side is in the region too: the terrain ends only where one of the two
        // slopes is below it. Added once, from the side with the lower edge id; false if it is no such edge
        bool step_part(SlopeTerrainOverlay.OEdge oe, SlopeTerrainOverlay.Face f, int tb, Action<Node, Node> add)
        {
            int e = SlopeTerrainOverlay.eedge(oe.Key), o;
            if (O.StepTwin.TryGetValue(e, out o) == false) return false;
            var g = O.StepNeighbour(o, tb);
            if (g == null || g.Region == false) return false;
            SlopeTerrainOverlay.OEdge ox = default(SlopeTerrainOverlay.OEdge);
            foreach (var x in g.Edges) if (SlopeTerrainOverlay.ekind(x.Key) == 0 && SlopeTerrainOverlay.eedge(x.Key) == o) ox = x;
            int sp = O.Sign[oe.P], sq = O.Sign[oe.Q], tq = O.Sign[ox.P], tp = O.Sign[ox.Q];       // (the other side runs from Q to P)
            if ((sp > 0 && sq > 0) || (tp > 0 && tq > 0)) return false;
            if (e > o) return true;
            Node P = V(oe.P), Q = V(oe.Q), P2 = V(ox.Q), Q2 = V(ox.P), c = C(oe.Key), c2 = C(ox.Key);
            bool all = sp < 0 && sq < 0, all2 = tp < 0 && tq < 0;
            if (all && all2) return true;
            if (all) { if (tp < 0) add(c2, Q); else add(P, c2); return true; }
            if (all2) { if (sp < 0) add(c, Q2); else add(P2, c); return true; }
            if ((sp < 0) == (tp < 0)) { add(c, c2); return true; }
            // (from both ends: apart, or over each other)
            Vector2d a = O.VertexXY(oe.P), d = O.VertexXY(oe.Q) - a;
            double s1 = (catchAt[oe.Key].xy - a).Dot(d), s2 = (catchAt[ox.Key].xy - a).Dot(d);
            if (sp < 0) { if (s1 <= s2) { add(P, c); add(c2, Q2); } else { add(P, c2); add(c, Q2); } }
            else { if (s2 <= s1) { add(P2, c2); add(c, Q); } else { add(P2, c); add(c2, Q); } }
            return true;
        }

        // the moved catch points of a failed partial triangle keep their own positions in the next build
        static void moved_in_failure(PartInput inp)
        {
            for (int i = 0; i < inp.Pos.Count; ++i) {
                if (inp.IsCatch[i] == false) continue;
                SlopeComposite c = inp.Owner[i];
                long k = inp.Key[i];
                if (c.catchAt[k] != c.catchOwn[k]) c.movedInFailure.Add(k);
            }
        }

        // the part of the triangle: an exact CDT of the nodes with the constraints, its part by parity from outside
        bool triangulate(bool slope, int tri, int group, PartInput inp)
        {
            if (ThrowInTriangulateForTests != null && ThrowInTriangulateForTests()) throw new InvalidOperationException("SlopeComposite: thrown in triangulate on request of a test");
            // positions; nodes at the same XY are one point
            var pts = new List<Vector2d>();
            var zs = new List<double>();
            var pointOf = new int[inp.Pos.Count];
            var at = new Dictionary<Vector2d, int>();
            for (int i = 0; i < inp.Pos.Count; ++i) {
                Vector3d p = inp.Pos[i];
                int pi;
                if (at.TryGetValue(p.xy, out pi) == false) { pi = pts.Count; pts.Add(p.xy); zs.Add(p.z); at[p.xy] = pi; }
                else if (inp.IsCatch[i]) zs[pi] = p.z;      // (a catch point is shared with the other part: its z wins)
                pointOf[i] = pi;
            }
            // the constraints mod 2 (a segment twice is no boundary), without zero-length ones
            var cset = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Index2i c in inp.Constraints) {
                int a = pointOf[c.a], b = pointOf[c.b];
                if (a == b) continue;
                long k = ukey(a, b);
                if (cset.Remove(k) == false) cset.Add(k);
            }
            var segs0 = new List<Index2i>();
            foreach (long k in cset) segs0.Add(new Index2i((int)(k >> 32), (int)(k & 0xFFFFFFFF)));
            segs0.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            // points exactly on a constraint split it (degenerate input that SoS decided: a terrain edge on a slope edge,
            // a vertex of one surface on an edge of the other; rounding puts the realized points on the line)
            var segs = new List<Index2i>();
            foreach (Index2i sg in segs0) {
                Vector2d a = pts[sg.a], b = pts[sg.b];
                var on = new List<int>();
                for (int k = 0; k < pts.Count; ++k)
                    if (k != sg.a && k != sg.b && ExactPredicates.Orient2d(a, b, pts[k]) == 0 && (pts[k] - a).Dot(b - a) > 0 && (pts[k] - b).Dot(a - b) > 0)
                        on.Add(k);
                if (on.Count == 0) { segs.Add(sg); continue; }
                on.Sort((x, y) => (pts[x] - a).Dot(b - a).CompareTo((pts[y] - a).Dot(b - a)));
                int prev = sg.a;
                foreach (int k in on) { segs.Add(new Index2i(prev, k)); prev = k; }
                segs.Add(new Index2i(prev, sg.b));
            }
            // (the parity of a split segment is that of the segment; cset keeps the keys of the pieces)
            cset.Clear();
            foreach (Index2i sg in segs) {
                long k = ukey(sg.a, sg.b);
                if (cset.Remove(k) == false) cset.Add(k);
            }
            segs.Clear();
            foreach (long k in cset) segs.Add(new Index2i((int)(k >> 32), (int)(k & 0xFFFFFFFF)));
            segs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            string why;
            if (check_graph(pts, segs, out why) == false) {
                Problem = $"the region boundary in {(slope ? "slope" : "terrain")} triangle {tri} is not simple after rounding ({why})";
                moved_in_failure(inp);
                return false;
            }

            // CDT in a large outer triangle; the part is found by parity from outside
            var box = new AxisAlignedBox2d(pts[0]);
            foreach (var p in pts) box.Contain(p);
            int n0 = pts.Count;
            Vector2d cen = box.Center;
            double S = Math.Max(box.MaxDim, 1e-300) + Math.Max(Math.Abs(cen.x), Math.Abs(cen.y)) * 1e-6;
            pts.Add(new Vector2d(cen.x - 10 * S, cen.y - 10 * S)); pts.Add(new Vector2d(cen.x + 10 * S, cen.y - 10 * S)); pts.Add(new Vector2d(cen.x, cen.y + 10 * S));
            Func<int, int, int, int> orient = (a, b, c) => ExactPredicates.Orient2d(pts[a], pts[b], pts[c]);
            Func<int, int, int, int, int> incircle = (a, b, c, d) => ExactPredicates.InCircle(pts[a], pts[b], pts[c], pts[d]);
            var cdt = new ExactTriangulation2(n0, n0 + 1, n0 + 2, orient, incircle);
            for (int i = 0; i < n0; ++i) cdt.InsertPoint(i);
            foreach (Index2i s in segs) cdt.InsertConstraint(s.a, s.b);
            cdt.MakeDelaunay();
            var tris = new List<Index3i>(cdt.Triangles());
            var label = new int[tris.Count];
            var edgeTris = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            for (int t = 0; t < tris.Count; ++t) {
                label[t] = -1;
                Index3i x = tris[t];
                foreach (long k in new[] { ukey(x.a, x.b), ukey(x.b, x.c), ukey(x.c, x.a) }) {
                    List<int> l;
                    if (edgeTris.TryGetValue(k, out l) == false) { l = new List<int>(); edgeTris[k] = l; }
                    l.Add(t);
                }
            }
            var queue = new Queue<int>();
            for (int t = 0; t < tris.Count; ++t)
                if (tris[t].a >= n0 || tris[t].b >= n0 || tris[t].c >= n0) { label[t] = 0; queue.Enqueue(t); }
            while (queue.Count > 0) {
                int t = queue.Dequeue();
                Index3i x = tris[t];
                foreach (long k in new[] { ukey(x.a, x.b), ukey(x.b, x.c), ukey(x.c, x.a) }) {
                    int want = cset.Contains(k) ? 1 - label[t] : label[t];
                    foreach (int u in edgeTris[k]) {
                        if (u == t) continue;
                        if (label[u] == -1) { label[u] = want; queue.Enqueue(u); }
                        else if (label[u] != want) {
                            Problem = $"inconsistent parity in {(slope ? "slope" : "terrain")} triangle {tri}";
                            moved_in_failure(inp);
                            return false;
                        }
                    }
                }
            }
            for (int t = 0; t < tris.Count; ++t) {
                if (label[t] != 1) continue;
                Index3i x = tris[t];
                if (x.a >= n0 || x.b >= n0 || x.c >= n0) { Problem = "the part reaches the outer triangle"; return false; }
                try {
                    emit(slope, group, new Vector3d(pts[x.a].x, pts[x.a].y, zs[x.a]), new Vector3d(pts[x.b].x, pts[x.b].y, zs[x.b]),
                         new Vector3d(pts[x.c].x, pts[x.c].y, zs[x.c]), slope ? tri : -1);
                } catch (InvalidOperationException) {
                    // (#2335: a piece that another triangle's part has already emitted, or that joins an edge of two triangles already: a catch
                    // point moved by the snap or the merge off the edge it is booked on, into the neighbouring triangle, so that two parts claim the
                    // same area. The moved points keep their own positions in the next build, as for a part that overlaps: Build() tries again)
                    Problem = $"the part of the {(slope ? "slope" : "terrain")} triangle {tri} overlaps one already built (non-manifold composite)";
                    moved_in_failure(inp);
                    return false;
                }
            }
            return true;
        }

        static long ukey(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }

        // no constraint passes through a point or crosses another (exact)
        static bool check_graph(List<Vector2d> pts, List<Index2i> segs, out string why)
        {
            why = "";
            for (int i = 0; i < segs.Count; ++i) {
                Vector2d a = pts[segs[i].a], b = pts[segs[i].b];
                for (int k = 0; k < pts.Count; ++k) {
                    if (k == segs[i].a || k == segs[i].b) continue;
                    if (ExactPredicates.Orient2d(a, b, pts[k]) == 0 && (pts[k] - a).Dot(b - a) > 0 && (pts[k] - b).Dot(a - b) > 0) { why = $"point {pts[k]} on segment {a} {b}"; return false; }
                }
                for (int j = i + 1; j < segs.Count; ++j) {
                    Index2i s = segs[i], t = segs[j];
                    if (s.a == t.a || s.a == t.b || s.b == t.a || s.b == t.b) continue;
                    Vector2d c = pts[t.a], d = pts[t.b];
                    int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d);
                    int o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
                    if (o1 * o2 < 0 && o3 * o4 < 0) { why = $"segments {a} {b} and {c} {d} cross"; return false; }
                }
            }
            return true;
        }

        // the nodes along an edge of the owner triangle (from corner c0 to c1) and, per sub-piece, whether it is in the
        // region; nodes inside a run of equal flags that are not catch points or corners are dropped
        bool edge_sequence(int edgeKind, int edge, List<int> fl, long c0, long c1, List<Node> seq, List<bool> flags)
        {
            // the overlay edges of this edge, each split at its catch point
            var byStart = new Dictionary<long, SlopeTerrainOverlay.OEdge>(EdgeKeyComparer.Instance);
            var ends = new HashSet<long>(EdgeKeyComparer.Instance);
            var region = new Dictionary<long, bool>(EdgeKeyComparer.Instance);
            foreach (int fi in fl) {
                var f = O.Faces[fi];
                foreach (var oe in f.Edges) {
                    if (SlopeTerrainOverlay.ekind(oe.Key) != edgeKind || SlopeTerrainOverlay.eedge(oe.Key) != edge) continue;
                    byStart[oe.P] = oe;
                    ends.Add(oe.Q);
                    region[oe.Key] = f.Region;
                }
            }
            var runs = new List<List<KeyValuePair<Node, bool>>>();
            foreach (var kv in byStart) {
                if (ends.Contains(kv.Key)) continue;
                var run = new List<KeyValuePair<Node, bool>>();
                long cur = kv.Key;
                int guard = 0;
                SlopeTerrainOverlay.OEdge oe;
                while (byStart.TryGetValue(cur, out oe)) {
                    if (++guard > byStart.Count) { Problem = "a cycle along an edge"; return false; }
                    int sp = O.Sign[oe.P], sq = O.Sign[oe.Q];
                    bool r = region[oe.Key];
                    if (sp != sq && r) {
                        run.Add(new KeyValuePair<Node, bool>(V(oe.P), r && sp < 0));
                        run.Add(new KeyValuePair<Node, bool>(C(oe.Key), r && sq < 0));
                    } else run.Add(new KeyValuePair<Node, bool>(V(oe.P), r && sp < 0));
                    cur = oe.Q;
                }
                run.Add(new KeyValuePair<Node, bool>(V(cur), false));
                runs.Add(run);
            }
            Vector2d p0 = O.VertexXY(c0), p1 = O.VertexXY(c1);
            Func<List<KeyValuePair<Node, bool>>, double> param = (run) => (O.VertexXY(run[0].Key.Key) - p0).Dot(p1 - p0);
            // (runs that start at one point, eg at a terrain vertex where several slope edges meet it: the one that
            // ends there first, so that the run that goes on along the edge comes after it)
            Func<List<KeyValuePair<Node, bool>>, double> paramEnd = (run) => (O.VertexXY(run[run.Count - 1].Key.Key) - p0).Dot(p1 - p0);
            runs.Sort((x, y) => {
                int c = param(x).CompareTo(param(y));
                return c != 0 ? c : paramEnd(x).CompareTo(paramEnd(y));
            });
            var raw = new List<KeyValuePair<Node, bool>>();
            if (runs.Count == 0 || runs[0][0].Key.Key != c0) raw.Add(new KeyValuePair<Node, bool>(V(c0), false));
            foreach (var run in runs) {
                // (the slope steps here, and both sides are in the region: no end of it)
                if (raw.Count >= 2 && raw[raw.Count - 2].Value && run[0].Value && same_step(raw[raw.Count - 1].Key, run[0].Key)) raw.RemoveAt(raw.Count - 1);
                raw.AddRange(run);
            }
            if (raw[raw.Count - 1].Key.Key != c1 || raw[raw.Count - 1].Key.Catch) raw.Add(new KeyValuePair<Node, bool>(V(c1), false));
            // (the flag of the last node is the gap after it, so false at the end)
            for (int i = 0; i < raw.Count; ++i) {
                Node n = raw[i].Key;
                bool keep = i == 0 || i == raw.Count - 1 || n.Catch || raw[i - 1].Value != raw[i].Value;
                if (keep == false) continue;
                if (seq.Count > 0 && seq[seq.Count - 1].Equals(n)) continue;
                seq.Add(n);
                flags.Add(raw[i].Value);
            }
            return true;
        }

        // the position of a node on the slope side (z on S̃) or the terrain side (z on the terrain; catch points on S̃)
        Vector3d position(bool slope, Node n)
        {
            if (n.Catch) return catchAt[n.Key];
            long k = n.Key;
            int kind = SlopeTerrainOverlay.vkind(k);
            double zs, zt;
            if (kind == 0 && slope) return A.GetVertex(SlopeTerrainOverlay.vfirst(k));
            if (kind == 1 && slope == false) return B.GetVertex(SlopeTerrainOverlay.vfirst(k));
            O.Heights(k, out zs, out zt);
            Vector2d xy = O.VertexXY(k);
            if (slope) {
                // a crossing on a boundary edge of the slope surface, rounded, can lie off the edge's line on the
                // outside; the slope part's edges to it then leave the slope side, where the terrain nodes on that
                // edge are moved to (nudge), and the parts overlap. It is moved by ulps onto the slope side, the
                // mirror of the nudge (as the catch points on these edges are)
                if (kind == 2 && O.BoundaryKind(SlopeTerrainOverlay.vfirst(k)) != 0)
                    xy = onto_slope_side(SlopeTerrainOverlay.vfirst(k), xy, +1);
                // (on S̃: exactly rounded from the planes of the slope triangles, as 1a realizes its vertices)
                zs = kind == 2 ? edge_z(SlopeTerrainOverlay.vfirst(k), xy) : tri_z(O.Container(k), xy);
            }
            if (kind == 2 && slope == false && O.BoundaryKind(SlopeTerrainOverlay.vfirst(k)) != 0) {
                Vector3d end;
                if (atVertex && at_terrain_vertex(k, xy, out end)) return end;
                xy = nudge(k, xy);
                if (escaped(k, xy, out end)) return end;
            }
            // (#4110: at an end of its terrain edge it is that terrain vertex, and the crossings that are moved to one place there have one
            // height: interpolated along each edge the heights differ by ulps, and the surface has a crack between two vertices)
            if (kind == 2 && slope == false) {
                Index2i ev = B.GetEdgeV(SlopeTerrainOverlay.vsecond(k));
                foreach (int ve in new[] { ev.a, ev.b }) {
                    Vector3d v = B.GetVertex(ve);
                    if (v.x == xy.x && v.y == xy.y) return new Vector3d(v.x + 0.0, v.y + 0.0, v.z + 0.0);
                }
                double z;
                if (terrainZ.TryGetValue(xy, out z)) zt = z;
                else terrainZ[xy] = zt;
            }
            return new Vector3d(xy.x, xy.y, slope ? zs : zt);
        }

        // a nudged terrain node (the crossing of a slope boundary edge with terrain edge eb) that left both terrain
        // triangles at eb across another terrain edge at an end of eb (it lies in a triangle at that end): it takes the
        // position of that end if the end is not on the slope side. Where a boundary edge of the slope runs along
        // terrain edges within ulps (a toe edge through terrain vertices, rounded in a rotated UTM frame), the terrain
        // left between them is a sliver narrower than an ulp, and the nudge off the slope side can carry the crossing
        // across the next terrain edge at that end: the part of its triangle then overlaps the triangle beyond. At the
        // end the sliver has no area, and the end is a terrain vertex the triangles beyond share. (The test is
        // structural, not a distance: the same in every 2^k scaling.)
        bool escaped(long k, Vector2d x, out Vector3d end)
        {
            end = Vector3d.Zero;
            int eb = SlopeTerrainOverlay.vsecond(k);
            if (in_terrain_triangle(B.GetEdgeT(eb), x)) return false;
            // (not near an end, eg out of the terrain across a boundary edge: it stays)
            Index2i ev = B.GetEdgeV(eb);
            int ve = in_terrain_triangle(B.VtxTrianglesItr(ev.a), x) ? ev.a : in_terrain_triangle(B.VtxTrianglesItr(ev.b), x) ? ev.b : -1;
            if (ve < 0) return false;
            Vector3d e = B.GetVertex(ve);
            int ea = SlopeTerrainOverlay.vfirst(k);
            Vector2d e0, e1;
            slope_on_left(ea, out e0, out e1);
            if (ExactPredicates.Orient2d(e0, e1, e.xy) > 0) return false;
            // (as the cut triangles take a terrain vertex: -0 as +0)
            end = new Vector3d(e.x + 0.0, e.y + 0.0, e.z + 0.0);
            return true;
        }

        bool in_terrain_triangle(Index2i et, Vector2d x) { return in_terrain_triangle(new[] { et.a, et.b }, x); }

        // in one of the (closed, not degenerate) terrain triangles 'tris' (-1 for none)
        bool in_terrain_triangle(IEnumerable<int> tris, Vector2d x)
        {
            foreach (int t in tris) {
                if (t < 0) continue;
                Index3i tv = B.GetTriangle(t);
                Vector2d a = B.GetVertex(tv.a).xy, b = B.GetVertex(tv.b).xy, c = B.GetVertex(tv.c).xy;
                int o = ExactPredicates.Orient2d(a, b, c);
                if (o == 0) continue;
                if (ExactPredicates.Orient2d(a, b, x) * o >= 0 && ExactPredicates.Orient2d(b, c, x) * o >= 0 && ExactPredicates.Orient2d(c, a, x) * o >= 0)
                    return true;
            }
            return false;
        }

        // the ends of slope edge ea in the counter-clockwise order of its triangle: the slope is on its left
        void slope_on_left(int ea, out Vector2d e0, out Vector2d e1)
        {
            Index2i ev = A.GetEdgeV(ea);
            Index3i t = A.GetTriangle(A.GetEdgeT(ea).a);
            e0 = A.GetVertex(ev.a).xy; e1 = A.GetVertex(ev.b).xy;
            if (!((t.a == ev.a && t.b == ev.b) || (t.b == ev.a && t.c == ev.b) || (t.c == ev.a && t.a == ev.b))) { Vector2d s = e0; e0 = e1; e1 = s; }
        }

        // the height of the plane through a, b, c at p, rounded to nearest from the exact value
        static double exact_plane_z(Vector3d a, Vector3d b, Vector3d c, Vector2d p)
        {
            ExactDyadic ax = ExactDyadic.Of(a.x), ay = ExactDyadic.Of(a.y), az = ExactDyadic.Of(a.z);
            ExactDyadic ux = ExactDyadic.Of(b.x) - ax, uy = ExactDyadic.Of(b.y) - ay, uz = ExactDyadic.Of(b.z) - az;
            ExactDyadic wx = ExactDyadic.Of(c.x) - ax, wy = ExactDyadic.Of(c.y) - ay, wz = ExactDyadic.Of(c.z) - az;
            ExactDyadic nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
            ExactDyadic num = az * nz - nx * (ExactDyadic.Of(p.x) - ax) - ny * (ExactDyadic.Of(p.y) - ay);
            return ExactDyadic.Quotient(num, nz);
        }

        double tri_z(int ta, Vector2d p)
        {
            Index3i t = A.GetTriangle(ta);
            return exact_plane_z(A.GetVertex(t.a), A.GetVertex(t.b), A.GetVertex(t.c), p);
        }

        // a point on a slope edge: the lower of its triangles' planes there (cut; the higher for fill), as 1a takes
        // the lowest incident plane, so the vertex is on or below (above) both
        double edge_z(int ea, Vector2d p)
        {
            Index2i et = A.GetEdgeT(ea);
            double z = tri_z(et.a, p);
            if (et.b >= 0) {
                double z2 = tri_z(et.b, p);
                z = O.Dir > 0 ? MathUtil.MinExact(z, z2) : MathUtil.MaxExact(z, z2);
            }
            return z;
        }

        // a terrain node on a boundary edge of the slope surface, moved by ulps off the slope side if it is on it (a node
        // exactly on the line stays: it does not overlap the slope, and it may be a vertex both share, eg a toe vertex on
        // a terrain edge)
        Vector2d nudge(long k, Vector2d x)
        {
            Vector2d r;
            if (nudged.TryGetValue(k, out r)) return r;
            int ea = SlopeTerrainOverlay.vfirst(k);
            if (alongEdge == false || nudge_along(ea, SlopeTerrainOverlay.vsecond(k), x, out r) == false)
                r = onto_slope_side(ea, x, -1);
            nudged[k] = r;
            return r;
        }

        // (#4110) set for a build that failed with alongEdge too: the crossings of a boundary edge of the slope with the terrain edges at
        // a terrain vertex that it passes within rounding are one node
        bool atVertex;

        // the crossing k, at x, lies within a few ulps of the coordinates' scale of an end of its terrain edge: it is that terrain
        // vertex, moved off the slope side by ulps if it is on it. All terrain edges at the vertex cross the slope's edge there,
        // closer together than the nudge moves them, so each on its own they can change their order along the edge and the region's
        // boundary crosses itself; as one node they cannot. (Ulps of the scale: the same in every 2^k scaling)
        bool at_terrain_vertex(long k, Vector2d x, out Vector3d end)
        {
            int ea = SlopeTerrainOverlay.vfirst(k);
            Index2i ev = B.GetEdgeV(SlopeTerrainOverlay.vsecond(k));
            Vector2d e0, e1;
            slope_on_left(ea, out e0, out e1);
            foreach (int ve in new[] { ev.a, ev.b }) {
                Vector3d v = B.GetVertex(ve);
                double near = AtVertexUlps * UlpOfScale(Math.Max(Math.Max(Math.Max(Math.Abs(e0.x), Math.Abs(e0.y)), Math.Max(Math.Abs(e1.x), Math.Abs(e1.y))),
                                                                 Math.Max(Math.Abs(v.x), Math.Abs(v.y))));
                if (Math.Abs(x.x - v.x) > near || Math.Abs(x.y - v.y) > near) continue;
                Vector2d at = onto_slope_side(ea, v.xy, -1);
                // (as the cut triangles take a terrain vertex: -0 as +0)
                end = new Vector3d(at.x + 0.0, at.y + 0.0, v.z + 0.0);
                return true;
            }
            end = Vector3d.Zero;
            return false;
        }
        const int AtVertexUlps = 16;

        // (#3817) set for a build that failed otherwise: a nudged node stays on its terrain edge where that edge is
        // parallel to an axis
        bool alongEdge;

        // the nudge of x, a crossing with terrain edge eb, off the slope side of boundary edge ea, along eb. The plain
        // nudge steps both coordinates, so the node leaves eb. From a coordinate of exactly 0 (an edge along y = 0) that
        // step is the ulp of the coordinates' scale, far larger than the gaps between the crossings there, and it can
        // carry the node past the crossing with the next terrain edge at that vertex: the region's boundary then crosses
        // itself. Along eb the crossings keep their order. False where eb is not parallel to an axis, or ea is parallel
        // to eb, or 64 steps are not enough (the plain nudge then)
        bool nudge_along(int ea, int eb, Vector2d x, out Vector2d r)
        {
            r = x;
            Index2i bv = B.GetEdgeV(eb);
            Vector2d b0 = B.GetVertex(bv.a).xy, b1 = B.GetVertex(bv.b).xy;
            bool alongX = b0.y == b1.y;
            if (alongX == false && b0.x != b1.x) return false;
            Vector2d e0, e1;
            slope_on_left(ea, out e0, out e1);
            // (the outward normal of ea along eb; 0: parallel)
            double nrm = alongX ? e1.y - e0.y : e0.x - e1.x;
            if (nrm == 0) return false;
            double u = UlpOfScale(Math.Max(Math.Max(Math.Max(Math.Abs(e0.x), Math.Abs(e0.y)), Math.Max(Math.Abs(e1.x), Math.Abs(e1.y))),
                                             Math.Max(Math.Abs(x.x), Math.Abs(x.y))));
            for (int it = 0; it < 64 && ExactPredicates.Orient2d(e0, e1, r) > 0; ++it) {
                if (alongX) r.x = Step(r.x, nrm > 0, u);
                else r.y = Step(r.y, nrm > 0, u);
            }
            return ExactPredicates.Orient2d(e0, e1, r) <= 0;
        }

        // x moved by ulps until it is not on the given side of the line of boundary edge ea of the slope surface:
        // side -1 off the slope side (on the line or outside), +1 off the outside (on the line or on the slope side)
        Vector2d onto_slope_side(int ea, Vector2d x, int side)
        {
            Vector2d e0, e1;
            slope_on_left(ea, out e0, out e1);
            // (the outward normal; moved along it for side -1, against it for +1)
            Vector2d nrm = new Vector2d(e1.y - e0.y, e0.x - e1.x) * side * -1;
            Vector2d r = x;
            // (from a coordinate of exactly 0 the first step is the ulp of the edge's coordinate scale, not the subnormal
            // 4.9e-324: that one is the same in every frame, so 2^k would not scale the result; a power of two times the
            // scale does. Elsewhere one ulp of the coordinate, as everywhere in a frame without subnormals)
            double u = UlpOfScale(Math.Max(Math.Max(Math.Max(Math.Abs(e0.x), Math.Abs(e0.y)), Math.Max(Math.Abs(e1.x), Math.Abs(e1.y))),
                                             Math.Max(Math.Abs(x.x), Math.Abs(x.y))));
            for (int it = 0; it < 64 && ExactPredicates.Orient2d(e0, e1, r) * side < 0; ++it) {
                if (nrm.x != 0) r.x = Step(r.x, nrm.x > 0, u);
                if (nrm.y != 0) r.y = Step(r.y, nrm.y > 0, u);
            }
            // (#4110: near the origin the ulps of the coordinates are far smaller than the rounding of a crossing, which is that of the
            // edge's scale; LocalFrame puts the origin on the middle of a straight toe. Then on in ulps of the scale)
            for (int it = 0; it < 64 && ExactPredicates.Orient2d(e0, e1, r) * side < 0; ++it) {
                if (nrm.x != 0) r.x += nrm.x > 0 ? u : -u;
                if (nrm.y != 0) r.y += nrm.y > 0 ? u : -u;
            }
            return r;
        }

        // one step up or down: the next double, from exactly 0 (or -0) the scale's ulp u
        internal static double Step(double v, bool up, double u)
        {
            if (v == 0) return up ? u : -u;
            return up ? ExactInterval.Up(v) : ExactInterval.Down(v);
        }

        // the ulp of a positive scale (a power of two; scales with 2^k). (A scale of 0 does not occur: the edge's ends and
        // the point would all be at the origin, Orient2d 0, and nothing moves)
        internal static double UlpOfScale(double m)
        {
            return ExactInterval.Up(m) - m;
        }
    }
}
