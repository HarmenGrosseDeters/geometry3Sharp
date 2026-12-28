using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace RoundingLeftoversG8
{
    /// <summary>
    /// Edits of a rounded result that treat all sheets at a point as one (#3913, real leftovers). DMesh3 stores an edge with one or with more than two
    /// triangles as open edges, and the library's repair holds every vertex there. Here the mesh is the complex glued by exact point: a point has one
    /// position, and an edit changes every triangle at it, in all sheets, so no seam opens.
    /// Two edits. contract: two points of an edge become one. pass: a flat triangle (A, B, P) whose corner P lies next to the edge AB goes; the edge AB is
    /// split at the foot F of P in every triangle that has it, and F becomes P (for an edge of two triangles this is a flip, at a rim the triangle just goes).
    /// Distance: every triangle, also one that an edit made an edge or a point (dead), keeps the triangle it came from (its anchors) and maps affinely
    /// onto it, corner to corner; a split cuts the anchors at the same parameter. So the largest distance of a corner from its anchor, plus the
    /// drift the library booked before, bounds the distance of the surfaces both ways, as in the library's own account. No edit may pass the library's limit.
    /// </summary>
    public sealed class SeamEdits
    {
        sealed class Tri
        {
            public int A, B, C;                  // vertex slots; the point of a slot is pointOf
            public Vector3d A0, B0, C0;          // anchors
            public double Carry;
            public int Comp, Source;             // Source: the triangle of the start mesh it is a piece of, -1 for a ghost of the library
            public bool Gone, Flat;              // replaced by its pieces; one of two small triangles that came to lie on each other, back to back, and went
            public int this[int k] => k == 0 ? A : k == 1 ? B : C;
            public Vector3d Anchor(int k) => k == 0 ? A0 : k == 1 ? B0 : C0;
        }

        readonly RepairSnapshot snap;
        readonly DMesh3 start;
        readonly List<Tri> tris = new List<Tri>();
        readonly List<int> pointOf = new List<int>(), slotParent = new List<int>(), slotComp = new List<int>(), slotStart = new List<int>();
        readonly List<Vector3d> pos = new List<Vector3d>();
        readonly List<bool> isFixed = new List<bool>();
        readonly List<List<int>> slotsAt = new List<List<int>>();
        readonly List<HashSet<int>> trisAt = new List<HashSet<int>>();
        readonly Dictionary<Vector3d, HashSet<int>> pointsAt = new Dictionary<Vector3d, HashSet<int>>();
        readonly List<List<int>> piecesOf = new List<List<int>>();
        readonly DMeshAABBTree3 tree;
        readonly double maxLimit;
        readonly bool closed;                    // a closed result stays closed with the same Euler number: no hole closes
        readonly HashSet<int> bad = new HashSet<int>();
        readonly HashSet<(int, int, int)> passed = new HashSet<(int, int, int)>();

        public int Contractions, Passes, Pinches, Holes, Tests;
        /// <summary>Crumbs: triangles whose edge left the mesh with them; the surface next to them covers them within the limit.</summary>
        public int Crumbs;
        public Dictionary<string, int> Refused = new Dictionary<string, int>();
        bool No(string why) { Refused.TryGetValue(why, out int n); Refused[why] = n + 1; return false; }
        /// <summary>Work limit: exact pair searches.</summary>
        public int MaxTests = 200000;
        /// <summary>1: only edits that lower the number of defects; 2: also ones that keep it; 3: also ones that let a rim touch itself.</summary>
        public int Levels = 3;

        public SeamEdits(RepairSnapshot snapshot, IEnumerable<int> defectTriangles)
        {
            snap = snapshot; start = snap.OrigMesh; maxLimit = snap.MaxLengthC.Max(); closed = start.IsClosed();
            tree = new DMeshAABBTree3(start, true);
            var point = new Dictionary<(int, Vector3d), int>(); var slot = new Dictionary<int, int>();
            int Slot(int v)
            {
                if (slot.TryGetValue(v, out int s)) return s;
                Vector3d p = ExactVerifier.NormPos(start.GetVertex(v)); var key = (snap.PointIdF(v), p);
                if (!point.TryGetValue(key, out int g)) point[key] = g = AddPoint(p);
                if (snap.FixedVertexF != null && snap.FixedVertexF(v)) isFixed[g] = true;
                return slot[v] = AddSlot(g, snap.ComponentOf[v], v);
            }
            for (int t = 0; t < start.MaxTriangleID; ++t) piecesOf.Add(null);
            foreach (int t in start.TriangleIndices()) {
                Index3i tv = start.GetTriangle(t);
                Add(new Tri { A = Slot(tv.a), B = Slot(tv.b), C = Slot(tv.c), A0 = snap.RefAnchor[3 * t], B0 = snap.RefAnchor[3 * t + 1], C0 = snap.RefAnchor[3 * t + 2],
                    Carry = snap.RefCarry[t], Comp = snap.ComponentOf[tv.a], Source = t });
            }
            foreach (var g in snap.Ghosts)
                if (slot.ContainsKey(g.At.a) && slot.ContainsKey(g.At.b) && slot.ContainsKey(g.At.c))
                    Add(new Tri { A = slot[g.At.a], B = slot[g.At.b], C = slot[g.At.c], A0 = g.A0, B0 = g.A1, C0 = g.A2, Carry = g.Carry, Comp = snap.ComponentOf[g.At.a], Source = -1 });
            foreach (int t in defectTriangles) bad.Add(piecesOf[t][0]);
        }

        int AddPoint(Vector3d p)
        {
            pos.Add(p); isFixed.Add(false); slotsAt.Add(new List<int>(1)); trisAt.Add(new HashSet<int>()); Occupy(p, pos.Count - 1);
            return pos.Count - 1;
        }
        int AddSlot(int g, int comp, int v)
        {
            pointOf.Add(g); slotParent.Add(slotParent.Count); slotComp.Add(comp); slotStart.Add(v); slotsAt[g].Add(pointOf.Count - 1);
            return pointOf.Count - 1;
        }
        int Add(Tri t)
        {
            int i = tris.Count; tris.Add(t);
            for (int k = 0; k < 3; ++k) trisAt[pointOf[t[k]]].Add(i);
            if (t.Source >= 0) (piecesOf[t.Source] ??= new List<int>(1)).Add(i);
            return i;
        }
        void Occupy(Vector3d p, int g) { if (!pointsAt.TryGetValue(p, out var l)) pointsAt[p] = l = new HashSet<int>(); l.Add(g); }
        void Leave(Vector3d p, int g) { var l = pointsAt[p]; l.Remove(g); if (l.Count == 0) pointsAt.Remove(p); }
        int Root(int s) { while (slotParent[s] != s) s = slotParent[s] = slotParent[slotParent[s]]; return s; }
        int P(Tri t, int k) => pointOf[t[k]];
        bool Alive(int i) { Tri t = tris[i]; return !t.Gone && !t.Flat && P(t, 0) != P(t, 1) && P(t, 1) != P(t, 2) && P(t, 2) != P(t, 0); }
        bool Has(Tri t, int g) => P(t, 0) == g || P(t, 1) == g || P(t, 2) == g;
        Triangle3d Geo(Tri t) => new Triangle3d(pos[P(t, 0)], pos[P(t, 1)], pos[P(t, 2)]);
        static AxisAlignedBox3d BoxOf(in Triangle3d t) { var b = new AxisAlignedBox3d(t.V0); b.Contain(t.V1); b.Contain(t.V2); return b; }
        int Canon(int g) => pointsAt[pos[g]].Min();
        Index3i CanonIds(Tri t) => new Index3i(Canon(P(t, 0)), Canon(P(t, 1)), Canon(P(t, 2)));
        double Limit(Tri t) => snap.MaxLengthC[t.Comp];
        double Bound(Tri t) => t.Carry + Math.Max(pos[P(t, 0)].Distance(t.A0), Math.Max(pos[P(t, 1)].Distance(t.B0), pos[P(t, 2)].Distance(t.C0)));
        bool Small(int i)
        {
            Tri t = tris[i]; Triangle3d g = Geo(t);
            return !(0.5 * (g.V1 - g.V0).Cross(g.V2 - g.V0).Length >= snap.AreaEpsC[t.Comp]) || ExactTriangleIntersection.IsDegenerate(ref g);
        }

        List<int> Near(AxisAlignedBox3d box)
        {
            var hits = new List<int>(); AxisAlignedBox3d wide = box; wide.Expand(2.5 * maxLimit);
            tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                NextBoxDF = (b, d) => ExactVerifier.BoxesTouch(b, wide),
                NextTriangleF = s => { foreach (int i in piecesOf[s]) if (Alive(i) && ExactVerifier.BoxesTouch(BoxOf(Geo(tris[i])), box)) hits.Add(i); }
            });
            return hits;
        }

        /// <summary>The pairs of alive triangles that cross, with at least one of the set.</summary>
        List<(int, int)> Crossings(List<int> set)
        {
            var inSet = new HashSet<int>(set); var res = new List<(int, int)>(); Tests += set.Count;
            foreach (int i in set) {
                Triangle3d a = Geo(tris[i]); Index3i ia = CanonIds(tris[i]);
                foreach (int j in Near(BoxOf(a))) {
                    if (j == i || (inSet.Contains(j) && j < i)) continue;
                    Triangle3d b = Geo(tris[j]);
                    if (ExactTriangleIntersection.IntersectsBeyondShared(ia, ref a, CanonIds(tris[j]), ref b)) res.Add((i, j));
                }
            }
            return res;
        }

        int EdgeUse(int u, int v) => trisAt[u].Count(i => Alive(i) && Has(tris[i], v));
        HashSet<int> Neighbours(int u)
        {
            var n = new HashSet<int>();
            foreach (int i in trisAt[u]) if (Alive(i)) for (int k = 0; k < 3; ++k) n.Add(P(tris[i], k));
            n.Remove(u); return n;
        }
        bool Irregular(int u) => Neighbours(u).Any(w => EdgeUse(u, w) != 2);
        static (int, int, int) Key(int a, int b, int c) { if (a > b) (a, b) = (b, a); if (b > c) (b, c) = (c, b); if (a > b) (a, b) = (b, a); return (a, b, c); }
        bool Doubled(IEnumerable<int> set) { var seen = new HashSet<(int, int, int)>(); foreach (int i in set) { Tri t = tris[i]; if (!seen.Add(Key(P(t, 0), P(t, 1), P(t, 2)))) return true; } return false; }
        int FalseAt(Vector3d p) => pointsAt.TryGetValue(p, out var l) && l.Count > 1 ? 1 : 0;

        /// <summary>The surface of a triangle that is now an edge or a point is still there: the edge is one of an alive triangle, or an alive triangle is near enough.</summary>
        bool Covered(Tri t)
        {
            int a = P(t, 0), b = P(t, 1) != a ? P(t, 1) : P(t, 2);
            if (!t.Flat && OnEdge(t)) return true;
            int c0 = P(t, 2);
            double room = Limit(t) - Bound(t); if (!(room > 0)) return false;
            var box = new AxisAlignedBox3d(pos[a]); box.Contain(pos[b]); box.Contain(pos[c0]); box.Expand(room);
            foreach (int i in Near(box)) {
                Triangle3d g = Geo(tris[i]);
                if (Math.Sqrt(new DistPoint3Triangle3(pos[a], g).GetSquared()) <= room && Math.Sqrt(new DistPoint3Triangle3(pos[b], g).GetSquared()) <= room
                    && Math.Sqrt(new DistPoint3Triangle3(pos[c0], g).GetSquared()) <= room) return true;
            }
            return false;
        }

        bool OnEdge(Tri t) { int a = P(t, 0), b = P(t, 1) != a ? P(t, 1) : P(t, 2); return a == b ? trisAt[a].Any(Alive) : EdgeUse(a, b) > 0; }

        bool Contract(int u, int v, Vector3d p, bool pinch, bool free)
        {
            var all = new HashSet<int>(trisAt[u]); all.UnionWith(trisAt[v]); all.RemoveWhere(i => tris[i].Gone);
            // the link condition: a common neighbour must be the third corner of a triangle at the edge, and a rim or seam does not close onto another one
            var nv = Neighbours(v);
            // (unless the three points are a hole smaller than the limit: it closes)
            double lim = all.Min(i => Limit(tris[i])); int holes = 0;
            foreach (int w in Neighbours(u)) if (w != v && nv.Contains(w) && !trisAt[u].Any(i => Alive(i) && Has(tris[i], v) && Has(tris[i], w))) {
                if (!pinch || closed || !(Math.Max(pos[u].Distance(pos[v]), Math.Max(pos[u].Distance(pos[w]), pos[v].Distance(pos[w]))) <= lim)) return No("link");
                holes++;
            }
            bool pinches = EdgeUse(u, v) == 2 && Irregular(u) && Irregular(v);
            if (pinches && !pinch) return No("pinch");
            if (pointsAt.TryGetValue(p, out var there) && there.Any(g => g != u && g != v) && p != pos[u] && p != pos[v]) return No("taken");

            var before = all.Where(Alive).ToList(); Vector3d pu = pos[u], pv = pos[v];
            int was = before.Count(Small) + Crossings(before).Count + FalseAt(pu) + (pu == pv ? 0 : FalseAt(pv));
            var keepTris = trisAt[u]; var moved = slotsAt[v];
            Leave(pu, u); Leave(pv, v); foreach (int s in moved) pointOf[s] = u; pos[u] = p; trisAt[u] = all; Occupy(p, u);
            var after = all.Where(Alive).ToList(); var flat = Flatten(after); if (flat.Count > 0) after = after.Where(Alive).ToList();
            string no = all.All(i => Bound(tris[i]) <= Limit(tris[i])) ? Doubled(after) ? "doubled" : "" : "distance"; bool ok = no == ""; List<(int, int)> cross = null;
            if (ok) {
                int now = after.Count(Small) + FalseAt(p) + (pu != p ? FalseAt(pu) : 0) + (pv != p && pv != pu ? FalseAt(pv) : 0);
                ok = free ? now <= was : now < was;
                if (ok) { cross = Crossings(after); now += cross.Count; ok = free ? now <= was : now < was; }
                if (!ok) no = cross == null ? "small" : "crossing";
                else if (!before.Where(i => !Alive(i)).All(i => Covered(tris[i]))) { ok = false; no = "uncovered"; }
            }
            if (!ok) {
                foreach (int i in flat) tris[i].Flat = false;
                Leave(p, u); foreach (int s in moved) pointOf[s] = v; pos[u] = pu; trisAt[u] = keepTris; Occupy(pu, u); Occupy(pv, v);
                return No("contract: " + no);
            }
            slotsAt[u].AddRange(moved); slotsAt[v] = new List<int>(); trisAt[v] = new HashSet<int>(); isFixed[u] |= isFixed[v];
            foreach (int i in all) JoinSlots(tris[i]);
            Crumbs += before.Count(i => !Alive(i) && (tris[i].Flat || !OnEdge(tris[i])));
            Update(before, after, cross); Contractions++; if (pinches) Pinches++; Holes += holes;
            return true;
        }

        /// <summary>Two small triangles with the same three points, back to back, enclose nothing: both go.</summary>
        List<int> Flatten(List<int> set)
        {
            var res = new List<int>(); var first = new Dictionary<(int, int, int), int>();
            foreach (int i in set) {
                Tri t = tris[i]; var key = Key(P(t, 0), P(t, 1), P(t, 2));
                if (!first.TryGetValue(key, out int j)) { first[key] = i; continue; }
                Tri o = tris[j]; int k = Enumerable.Range(0, 3).First(q => P(o, q) == P(t, 0));
                if (P(o, (k + 1) % 3) == P(t, 1) || !Small(i) || !Small(j)) continue;
                t.Flat = o.Flat = true; res.Add(i); res.Add(j); first.Remove(key);
            }
            return res;
        }

        void JoinSlots(Tri t)
        {
            for (int k = 0; k < 3; ++k) { int a = t[k], b = t[(k + 1) % 3]; if (pointOf[a] == pointOf[b] && slotComp[a] == slotComp[b]) slotParent[Root(b)] = Root(a); }
        }
        void Update(List<int> before, List<int> after, List<(int, int)> cross)
        {
            foreach (int i in before) bad.Remove(i);
            foreach (int i in after) if (Small(i)) bad.Add(i);
            foreach (var (i, j) in cross) { bad.Add(i); bad.Add(j); }
        }

        bool Pass(int cap, int k, bool free)
        {
            Tri c = tris[cap]; int p = P(c, k), a = P(c, (k + 1) % 3), b = P(c, (k + 2) % 3);
            Vector3d d = pos[b] - pos[a]; double s = (pos[p] - pos[a]).Dot(d) / d.LengthSquared;
            if (!(s > 0 && s < 1) || EdgeUse(a, b) < 1 || passed.Contains((Math.Min(a, b), Math.Max(a, b), p))) return false;
            var parents = trisAt[a].Where(i => !tris[i].Gone && Has(tris[i], b)).ToList(); var before = parents.Where(Alive).ToList();
            // no triangle may get an edge that is there already in another place
            var np = Neighbours(p);
            foreach (int i in before) if (i != cap) { int x = Enumerable.Range(0, 3).Select(q => P(tris[i], q)).First(q => q != a && q != b); if (x == p || np.Contains(x)) return No("pass: edge there"); }
            int was = before.Count(Small) + Crossings(before).Count, slot0 = pointOf.Count, tri0 = tris.Count;
            var slotOn = new Dictionary<(int, int), int>(); int join = -1;
            foreach (int i in parents) {
                Tri t = tris[i]; t.Gone = true;
                for (int q = 0; q < 3; ++q) {
                    // corner q has the opposite edge on AB, or (a dead triangle) is the single one of its two points
                    int x = P(t, q), y = P(t, (q + 1) % 3), z = P(t, (q + 2) % 3);
                    bool on = (y == a && z == b) || (y == b && z == a), dead = y == z && ((x == a && y == b) || (x == b && y == a));
                    if (!on && !dead) continue;
                    if (on && (x == a || x == b)) continue;          // (a dead one: taken at its single corner)
                    if (on) {
                        double f = y == a ? s : 1 - s; int F = SlotOn(t[(q + 1) % 3], t[(q + 2) % 3], t.Comp); Vector3d F0 = Lerp(t.Anchor((q + 1) % 3), t.Anchor((q + 2) % 3), f);
                        if (i == cap) join = F;
                        Add(new Tri { A = t[q], A0 = t.Anchor(q), B = t[(q + 1) % 3], B0 = t.Anchor((q + 1) % 3), C = F, C0 = F0, Carry = t.Carry, Comp = t.Comp, Source = t.Source });
                        Add(new Tri { A = t[q], A0 = t.Anchor(q), B = F, B0 = F0, C = t[(q + 2) % 3], C0 = t.Anchor((q + 2) % 3), Carry = t.Carry, Comp = t.Comp, Source = t.Source });
                    } else {
                        double f = x == a ? s : 1 - s; int F = c[k]; Vector3d X0 = t.Anchor(q), Y0 = t.Anchor((q + 1) % 3), Z0 = t.Anchor((q + 2) % 3), F1 = Lerp(X0, Y0, f), F2 = Lerp(X0, Z0, f);
                        Add(new Tri { A = t[q], A0 = X0, B = F, B0 = F1, C = F, C0 = F2, Carry = t.Carry, Comp = t.Comp, Source = t.Source });
                        Add(new Tri { A = F, A0 = F1, B = t[(q + 1) % 3], B0 = Y0, C = t[(q + 2) % 3], C0 = Z0, Carry = t.Carry, Comp = t.Comp, Source = t.Source });
                        Add(new Tri { A = F, A0 = F1, B = t[(q + 2) % 3], B0 = Z0, C = F, C0 = F2, Carry = t.Carry, Comp = t.Comp, Source = t.Source });
                    }
                    break;
                }
            }
            int SlotOn(int sa, int sb, int comp)
            {
                sa = Root(sa); sb = Root(sb); var key = (Math.Min(sa, sb), Math.Max(sa, sb));
                if (!slotOn.TryGetValue(key, out int f)) slotOn[key] = f = AddSlot(p, comp, -1);
                return f;
            }
            var pieces = Enumerable.Range(tri0, tris.Count - tri0).ToList(); var after = pieces.Where(Alive).ToList(); List<(int, int)> cross = null;
            string no = pieces.All(i => Bound(tris[i]) <= Limit(tris[i])) ? Doubled(trisAt[p].Where(Alive)) ? "doubled" : "" : "distance"; bool ok = no == "";
            if (ok) {
                int now = after.Count(Small); ok = free ? now <= was : now < was;
                if (ok) { cross = Crossings(after); now += cross.Count; ok = free ? now <= was : now < was; }
                if (!ok) no = cross == null ? "small" : "crossing";
                else if (!pieces.Where(i => !Alive(i)).All(i => Covered(tris[i]))) { ok = false; no = "uncovered"; }
            }
            if (!ok) {
                foreach (int i in pieces) { Tri t = tris[i]; for (int q = 0; q < 3; ++q) trisAt[P(t, q)].Remove(i); if (t.Source >= 0) piecesOf[t.Source].Remove(i); }
                tris.RemoveRange(tri0, tris.Count - tri0); foreach (int i in parents) tris[i].Gone = false;
                slotsAt[p].RemoveAll(q => q >= slot0); int n = pointOf.Count - slot0;
                pointOf.RemoveRange(slot0, n); slotParent.RemoveRange(slot0, n); slotComp.RemoveRange(slot0, n); slotStart.RemoveRange(slot0, n);
                return No("pass: " + no);
            }
            slotParent[Root(join)] = Root(c[k]); passed.Add((Math.Min(a, b), Math.Max(a, b), p));
            Crumbs += pieces.Count(i => !Alive(i) && !OnEdge(tris[i]));
            Update(before, after, cross); Passes++;
            return true;
        }
        static Vector3d Lerp(Vector3d a, Vector3d b, double t) => (1 - t) * a + t * b;

        /// <summary>Edits until none helps: first those that lower the number of defects, then also ones that keep it (each lowers the number of
        /// triangles, or passes an edge not passed before), last those that let a rim touch itself or close a hole smaller than the limit.</summary>
        public void Run()
        {
            int spare = 4 * bad.Count + 16;
            for (int level = 0; level < Levels && bad.Count > 0 && Tests < MaxTests; ) {
                bool any = false; Refused.Clear();
                foreach (int i in bad.OrderBy(i => i).ToList()) {
                    if (!bad.Contains(i) || !Alive(i)) { bad.Remove(i); continue; }
                    if (Tests >= MaxTests) break;
                    bool free = level > 0 && spare > 0;
                    if (Improve(i, level == 2, free)) { any = true; if (free) spare--; }
                }
                level = any ? 0 : level + 1;
            }
        }

        bool Improve(int i, bool pinch, bool free)
        {
            Tri t = tris[i]; var e = Enumerable.Range(0, 3).Select(k => (K: k, U: P(t, k), V: P(t, (k + 1) % 3))).OrderBy(x => pos[x.U].Distance(pos[x.V])).ToArray();
            foreach (var x in e) {
                if (!(pos[x.U].Distance(pos[x.V]) <= 2 * Limit(t))) break;
                bool vFirst = isFixed[x.V] && !isFixed[x.U]; Vector3d pu = pos[x.U], pv = pos[x.V];
                foreach (Vector3d p in new[] { vFirst ? pv : pu, vFirst ? pu : pv, 0.5 * (pu + pv) })
                    if (Contract(x.U, x.V, ExactVerifier.NormPos(p), pinch, free)) return true;
            }
            for (int n = 2; n >= 1; --n)
                if (Pass(i, (e[n].K + 2) % 3, free)) return true;
            return false;
        }

        /// <summary>Diagnostics: the defects left, with lengths in limits and why each edit was refused.</summary>
        public IEnumerable<string> Describe()
        {
            foreach (int i in bad.Where(Alive).OrderBy(i => i).ToList()) {
                Tri t = tris[i]; var g = Geo(t); double lim = Limit(t); Refused.Clear(); Improve(i, true, false);
                yield return $"{(Small(i) ? "small" : "cross")} {string.Join(" ", Enumerable.Range(0, 3).Select(k => $"P{P(t, k)}-P{P(t, (k + 1) % 3)}: {pos[P(t, k)].Distance(pos[P(t, (k + 1) % 3)]) / lim:G3} x{EdgeUse(P(t, k), P(t, (k + 1) % 3))}"))} area {0.5 * (g.V1 - g.V0).Cross(g.V2 - g.V0).Length / snap.AreaEpsC[t.Comp]:G3} used {Bound(t) / lim:G3} | {string.Join(" ", Refused.Select(x => $"[{x.Key} {x.Value}]"))}";
            }
        }

        /// <summary>The start surface that went with crumbs, for the last check: within the limit of the result?</summary>
        public readonly List<(Triangle3d Start, double Carry, double Limit)> Lost = new List<(Triangle3d, double, double)>();

        public int DefectsLeft => bad.Count(Alive);

        /// <summary>The edited mesh with the account of its distances: a snapshot the search with vertex moves can go on from.</summary>
        public RepairSnapshot Result(out bool copied)
        {
            var m = new DMesh3(); var vid = new Dictionary<int, int>(); var pid = new List<int>(); var comp = new List<int>(); var fix = new List<bool>(); copied = false;
            int V(int slot) { slot = Root(slot); return vid.TryGetValue(slot, out int v) ? v : vid[slot] = NewV(slot); }
            int NewV(int slot) { pid.Add(pointOf[slot]); comp.Add(slotComp[slot]); fix.Add(isFixed[pointOf[slot]]); return m.AppendVertex(pos[pointOf[slot]]); }
            var anchor = new List<Vector3d>(); var carry = new List<double>(); var ghosts = new List<RepairSnapshot.GhostRec>(); var dead = new List<Tri>();
            for (int i = 0; i < tris.Count; ++i) {
                Tri t = tris[i]; if (t.Gone) continue;
                if (!Alive(i)) { if (t.Flat || !OnEdge(t)) Lost.Add((new Triangle3d(t.A0, t.B0, t.C0), t.Carry, Limit(t))); else dead.Add(t); continue; }
                int id = m.AppendTriangle(V(t.A), V(t.B), V(t.C));
                if (id < 0) { id = m.AppendTriangle(NewV(t.A), NewV(t.B), NewV(t.C)); copied = true; }
                while (carry.Count <= id) { carry.Add(0); anchor.Add(Vector3d.Zero); anchor.Add(Vector3d.Zero); anchor.Add(Vector3d.Zero); }
                carry[id] = t.Carry; anchor[3 * id] = t.A0; anchor[3 * id + 1] = t.B0; anchor[3 * id + 2] = t.C0;
            }
            foreach (int v in m.VertexIndices().ToList()) if (m.GetVtxEdgeCount(v) == 0) m.RemoveVertex(v);
            var some = new Dictionary<int, int>(); foreach (int v in m.VertexIndices()) if (m.GetVtxEdgeCount(v) > 0) some.TryAdd(pid[v], v);
            foreach (Tri t in dead) if (some.TryGetValue(P(t, 0), out int a) && some.TryGetValue(P(t, 1), out int b) && some.TryGetValue(P(t, 2), out int c))
                ghosts.Add(new RepairSnapshot.GhostRec { At = new Index3i(a, b, c), A0 = t.A0, A1 = t.B0, A2 = t.C0, Carry = t.Carry });
            return new RepairSnapshot { OrigMesh = m, RefAnchor = anchor.ToArray(), RefCarry = carry.ToArray(), ComponentOf = comp.ToArray(), AreaEpsC = snap.AreaEpsC, MaxLengthC = snap.MaxLengthC,
                PointIdF = v => pid[v], FixedVertexF = v => fix[v], InputBoundary = new Dictionary<int, Vector3d>(), InputBoundaryEdges = new HashSet<Index2i>(), Ghosts = ghosts };
        }
    }
}
