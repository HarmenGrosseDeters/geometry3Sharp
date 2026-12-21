// Probe (#2363): removes offset polyhedra contained in the closed union of the input (Outward) or its complement (Inward) and the polyhedra still kept.
using System; using System.Collections.Generic; using System.Diagnostics; using System.Linq; using g3; using gs;
public class Poly { public List<int> Tris = new(); public List<Vector3d> Verts = new(); public List<List<Vector3d>> Faces = new(); public Vector3d[] N; public double[] C; public AxisAlignedBox3d Box; public double Vol; public bool Removed; }
public class Redundancy
{
    public double Eps; public int Steps, Capped, Removed, Total, MaxSteps = 4000; public long Ms; public bool Descending;
    Poly[] P; DMesh3 M; DMeshAABBTree3 tree; bool outward; double d;
    // box tree
    int[] idx; List<(AxisAlignedBox3d b, int l, int r, int s, int n)> nodes = new();
    int Build(int s, int n) {
        var b = AxisAlignedBox3d.Empty; for (int i = s; i < s + n; i++) b.Contain(P[idx[i]].Box);
        int me = nodes.Count; nodes.Add((b, -1, -1, s, n)); if (n <= 4) return me;
        var e = b.Diagonal; int ax = e.x >= e.y && e.x >= e.z ? 0 : e.y >= e.z ? 1 : 2;
        Array.Sort(idx, s, n, Comparer<int>.Create((p, q) => P[p].Box.Center[ax].CompareTo(P[q].Box.Center[ax])));
        int l = Build(s, n / 2), r = Build(s + n / 2, n - n / 2); nodes[me] = (b, l, r, s, n); return me;
    }
    void Query(int k, AxisAlignedBox3d q, List<int> o) { var x = nodes[k]; if (!x.b.Intersects(q)) return; if (x.l < 0) { for (int i = x.s; i < x.s + x.n; i++) if (!P[idx[i]].Removed && P[idx[i]].Box.Intersects(q)) o.Add(idx[i]); return; } Query(x.l, q, o); Query(x.r, q, o); }
    public static Poly[] Split(DMesh3 c) {
        var comp = new int[c.MaxVertexID]; for (int i = 0; i < comp.Length; i++) comp[i] = i;
        int F(int a) { while (comp[a] != a) a = comp[a] = comp[comp[a]]; return a; }
        foreach (int t in c.TriangleIndices()) { var f = c.GetTriangle(t); comp[F(f.a)] = F(f.b); comp[F(f.b)] = F(f.c); }
        var map = new Dictionary<int, Poly>(); var list = new List<Poly>();
        foreach (int t in c.TriangleIndices()) { int r = F(c.GetTriangle(t).a); if (!map.TryGetValue(r, out var p)) { map[r] = p = new Poly(); list.Add(p); } p.Tris.Add(t); }
        foreach (var p in list) {
            p.Box = AxisAlignedBox3d.Empty; var N = new List<Vector3d>(); var C = new List<double>(); var seen = new HashSet<int>(); Vector3d o = Vector3d.Zero; bool first = true;
            foreach (int t in p.Tris) {
                var f = c.GetTriangle(t); Vector3d a = c.GetVertex(f.a), b = c.GetVertex(f.b), e = c.GetVertex(f.c); if (first) { o = a; first = false; }
                foreach (int v in new[] { f.a, f.b, f.c }) if (seen.Add(v)) { p.Verts.Add(c.GetVertex(v)); p.Box.Contain(c.GetVertex(v)); }
                p.Faces.Add(new List<Vector3d> { a, b, e }); p.Vol += (a - o).Dot((b - o).Cross(e - o)) / 6;
                var n = (b - a).Cross(e - a); double L = n.Length; if (L < 1e-300) continue; n /= L; double cc = n.Dot(a); bool dup = false;
                for (int i = 0; i < N.Count; i++) if ((N[i] - n).LengthSquared < 1e-24) { dup = true; if (cc < C[i]) C[i] = cc; break; }
                if (!dup) { N.Add(n); C.Add(cc); }
            }
            p.N = N.ToArray(); p.C = C.ToArray();
        }
        return list.ToArray();
    }
    static double Depth(Poly p, Vector3d x) { double m = double.MaxValue; for (int i = 0; i < p.N.Length; i++) { double s = p.C[i] - p.N[i].Dot(x); if (s < m) { m = s; if (m < -1) return m; } } return m; }
    // clips a convex polytope (face loops); keep n.x <= c
    static List<List<Vector3d>> Clip(List<List<Vector3d>> fs, Vector3d n, double c) {
        var o = new List<List<Vector3d>>(); var cap = new List<Vector3d>();
        foreach (var f in fs) {
            var g = new List<Vector3d>(f.Count + 1);
            for (int i = 0; i < f.Count; i++) { Vector3d a = f[i], b = f[(i + 1) % f.Count]; double sa = n.Dot(a) - c, sb = n.Dot(b) - c;
                if (sa <= 0) { g.Add(a); if (sa == 0) cap.Add(a); }
                if ((sa < 0 && sb > 0) || (sa > 0 && sb < 0)) { var x = a + (b - a) * (sa / (sa - sb)); g.Add(x); cap.Add(x); } }
            if (g.Count >= 3) o.Add(g);
        }
        if (cap.Count >= 3) { Vector3d m = Vector3d.Zero; foreach (var x in cap) m += x; m /= cap.Count; Vector3d u = Vector3d.Zero, v = Vector3d.Zero; Vector3d.MakePerpVectors(ref n, out u, out v);
            var s = cap.Select(x => (Math.Atan2((x - m).Dot(v), (x - m).Dot(u)), x)).OrderBy(t => t.Item1).Select(t => t.x).ToList();
            var h = new List<Vector3d>(); foreach (var x in s) if (h.Count == 0 || (h[^1] - x).LengthSquared > 1e-30) h.Add(x); if (h.Count >= 3) o.Add(h); }
        return o;
    }
    static void Range(List<List<Vector3d>> fs, Vector3d n, double c, out double lo, out double hi) { lo = double.MaxValue; hi = double.MinValue; foreach (var f in fs) foreach (var x in f) { double s = n.Dot(x) - c; if (s < lo) lo = s; if (s > hi) hi = s; } }
    bool InM(Vector3d x) { bool i = tree.IsInside(x); return outward ? i : !i; }
    bool Covered(Vector3d x, List<int> cand) { foreach (int k in cand) if (Depth(P[k], x) >= -Eps) return true; return InM(x); }
    int SplitTri(List<List<Vector3d>> q, AxisAlignedBox3d b) {
        int found = -1; var N = new List<(Vector3d, double)>(); Vector3d qc = Vector3d.Zero; int qn = 0; foreach (var f in q) foreach (var x in f) { qc += x; qn++; } qc /= qn;
        foreach (var f in q) { Vector3d a = Vector3d.Zero; for (int i = 1; i + 1 < f.Count; i++) a += (f[i] - f[0]).Cross(f[i + 1] - f[0]); double L = a.Length; if (L < 1e-300) continue; a /= L; if (a.Dot(qc - f[0]) > 0) a = -a; N.Add((a, a.Dot(f[0]) - 10 * Eps)); }
        var tr = new DMeshAABBTree3.TreeTraversal { NextBoxF = (bx, dd) => found < 0 && bx.Min.x <= b.Max.x + 1e-5 && bx.Max.x >= b.Min.x - 1e-5 && bx.Min.y <= b.Max.y + 1e-5 && bx.Max.y >= b.Min.y - 1e-5 && bx.Min.z <= b.Max.z + 1e-5 && bx.Max.z >= b.Min.z - 1e-5, NextTriangleF = t => {
            if (found >= 0) return; Vector3d v0 = Vector3d.Zero, v1 = v0, v2 = v0; M.GetTriVertices(t, ref v0, ref v1, ref v2); var g = new List<Vector3d> { v0, v1, v2 };
            foreach (var (n, c) in N) { var h = new List<Vector3d>(); for (int i = 0; i < g.Count; i++) { var a = g[i]; var e = g[(i + 1) % g.Count]; double sa = n.Dot(a) - c, se = n.Dot(e) - c; if (sa <= 0) h.Add(a); if ((sa < 0 && se > 0) || (sa > 0 && se < 0)) h.Add(a + (e - a) * (sa / (sa - se))); } g = h; if (g.Count < 3) return; }
            var tn = M.GetTriNormal(t); Range(q, tn, tn.Dot(v0), out double lo, out double hi); if (lo < -20 * Eps && hi > 20 * Eps) found = t; } };
        tree.DoTraversal(tr); return found;
    }
    // is polyhedron j contained in the others that are kept (and M)?
    bool IsRedundant(int j) {
        var p = P[j]; var cand = new List<int>(); Query(0, p.Box, cand); cand.Remove(j);
        Vector3d ctr = Vector3d.Zero; foreach (var v in p.Verts) ctr += v; ctr /= p.Verts.Count;
        foreach (var v in p.Verts) if (!Covered(v + (ctr - v) * 1e-5, cand)) return false;
        foreach (var f in p.Faces) { var m = (f[0] + f[1] + f[2]) / 3; if (!Covered(m + (ctr - m) * 1e-5, cand)) return false; }
        var stack = new Stack<(List<List<Vector3d>> q, List<int> c)>(); stack.Push((p.Faces, cand)); int steps = 0;
        while (stack.Count > 0) {
            if (++steps > MaxSteps) { Capped++; Steps += steps; return false; }
            var (q, cs) = stack.Pop(); if (q.Count < 4) continue;
            Vector3d m = Vector3d.Zero; int nv = 0; var b = AxisAlignedBox3d.Empty; foreach (var f in q) foreach (var x in f) { m += x; nv++; b.Contain(x); } m /= nv; if (b.Diagonal.MaxAbs < 4 * Eps) continue;
            int best = -1; double bd = -Eps; var c2 = new List<int>(cs.Count);
            foreach (int k in cs) { if (!P[k].Box.Intersects(b)) continue; c2.Add(k); double dep = Depth(P[k], m); if (dep > bd) { bd = dep; best = k; } }
            if (best < 0) { if (!InM(m)) { Steps += steps; return false; } int t = SplitTri(q, b); if (t < 0) continue; var tn = M.GetTriNormal(t); double tc = tn.Dot(M.GetTriVertex(t, 0)); stack.Push((Clip(q, tn, tc), c2)); stack.Push((Clip(q, -tn, -tc), c2)); continue; }
            var B = P[best]; var rest = q; c2.Remove(best);
            for (int i = 0; i < B.N.Length && rest.Count >= 4; i++) { Range(rest, B.N[i], B.C[i], out double lo, out double hi); if (hi <= Eps) continue; stack.Push((Clip(rest, -B.N[i], -B.C[i]), c2)); if (lo >= -Eps * 0.01) { rest = new(); break; } rest = Clip(rest, B.N[i], B.C[i]); }
        }
        Steps += steps; return true;
    }
    public int[] RemovedKinds = new int[8];
    public void Run(DMesh3 work, DMesh3 comb, double dw, bool outw) {
        var sw = Stopwatch.StartNew(); M = work; tree = new DMeshAABBTree3(work, true); outward = outw; d = dw; Eps = 1e-9 * dw; P = Split(comb); Total = P.Length; if (Total == 0) return;
        idx = Enumerable.Range(0, P.Length).ToArray(); Build(0, P.Length);
        var order = Enumerable.Range(0, P.Length).OrderBy(i => Descending ? -P[i].Vol : P[i].Vol).ThenBy(i => i).ToArray();
        foreach (int j in order) if (IsRedundant(j)) { P[j].Removed = true; Removed++; foreach (int t in P[j].Tris) comb.RemoveTriangle(t, true, false); }
        Ms = sw.ElapsedMilliseconds;
    }

    // ---- upper bound of a spatial split: cells with a reduced set of polyhedra each ----
    public long CellCount, CoveredCells, Leaves, LeafPieces, LeafCross, LeafActive, DepthStops; public int MaxActive; public long CellMs; public int LeafSize = 8, MaxDepth = 24; public bool NoSplit; public int[] ActHist = new int[12];
    static List<List<Vector3d>> BoxPoly(AxisAlignedBox3d b) { Vector3d V(int i) => new Vector3d((i & 1) == 0 ? b.Min.x : b.Max.x, (i & 2) == 0 ? b.Min.y : b.Max.y, (i & 4) == 0 ? b.Min.z : b.Max.z);
        List<Vector3d> F(int a, int c, int e, int f) => new() { V(a), V(c), V(e), V(f) }; return new() { F(0, 2, 3, 1), F(4, 5, 7, 6), F(0, 1, 5, 4), F(2, 6, 7, 3), F(0, 4, 6, 2), F(1, 3, 7, 5) }; }
    // -1: capped, 0: not covered, 1: covered
    int Cover(List<List<Vector3d>> q0, List<int> cand, int cap) {
        var stack = new Stack<(List<List<Vector3d>> q, List<int> c)>(); stack.Push((q0, cand)); int steps = 0;
        while (stack.Count > 0) {
            if (++steps > cap) { Capped++; return -1; }
            var (q, cs) = stack.Pop(); if (q.Count < 4) continue;
            Vector3d m = Vector3d.Zero; int nv = 0; var b = AxisAlignedBox3d.Empty; foreach (var f in q) foreach (var x in f) { m += x; nv++; b.Contain(x); } m /= nv; if (b.Diagonal.MaxAbs < 4 * Eps) continue;
            int best = -1; double bd = -Eps; var c2 = new List<int>(cs.Count);
            foreach (int k in cs) { if (!P[k].Box.Intersects(b)) continue; c2.Add(k); double dep = Depth(P[k], m); if (dep > bd) { bd = dep; best = k; } }
            if (best < 0) { if (!InM(m)) return 0; int t = SplitTri(q, b); if (t < 0) continue; var tn = M.GetTriNormal(t); double tc = tn.Dot(M.GetTriVertex(t, 0)); stack.Push((Clip(q, tn, tc), c2)); stack.Push((Clip(q, -tn, -tc), c2)); continue; }
            var B = P[best]; var rest = q; c2.Remove(best);
            for (int i = 0; i < B.N.Length && rest.Count >= 4; i++) { Range(rest, B.N[i], B.C[i], out double lo, out double hi); if (hi <= Eps) continue; stack.Push((Clip(rest, -B.N[i], -B.C[i]), c2)); if (lo >= -Eps * 0.01) break; rest = Clip(rest, B.N[i], B.C[i]); }
        }
        return 1;
    }
    static List<Vector3d> ClipPoly(List<Vector3d> g, Vector3d n, double c) { var h = new List<Vector3d>(); for (int i = 0; i < g.Count; i++) { var a = g[i]; var e = g[(i + 1) % g.Count]; double sa = n.Dot(a) - c, se = n.Dot(e) - c; if (sa <= 0) h.Add(a); if ((sa < 0 && se > 0) || (sa > 0 && se < 0)) h.Add(a + (e - a) * (sa / (sa - se))); } return h; }
    static readonly Vector3d[] Ax = { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
    static List<Vector3d> ClipBox(List<Vector3d> g, AxisAlignedBox3d b) { for (int k = 0; k < 3 && g.Count >= 3; k++) { g = ClipPoly(g, Ax[k], b.Max[k]); if (g.Count >= 3) g = ClipPoly(g, -Ax[k], -b.Min[k]); } return g; }
    void Leaf(AxisAlignedBox3d b, List<int> act) {
        Leaves++; LeafActive += act.Count; if (act.Count > MaxActive) MaxActive = act.Count; ActHist[Math.Min(11, act.Count)]++;
        var fs = new List<(int p, List<Vector3d> g, Vector3d n, double c)>();
        foreach (int k in act) foreach (var f in P[k].Faces) { var g = ClipBox(f, b); if (g.Count < 3) continue; var n = (f[1] - f[0]).Cross(f[2] - f[0]); if (n.Normalize() < 1e-300) continue; fs.Add((k, g, n, n.Dot(f[0]))); }
        long cr = 0, pc = 0;
        foreach (var T in fs) {
            var seg = new List<(Vector2d a, Vector2d b)>(); Vector3d n = T.n, u = Vector3d.Zero, v = Vector3d.Zero; Vector3d.MakePerpVectors(ref n, out u, out v); Vector2d R(Vector3d x) => new Vector2d((x - T.g[0]).Dot(u), (x - T.g[0]).Dot(v));
            foreach (var U in fs) { if (U.p == T.p) continue; double pmin = double.MaxValue, pmax = double.MinValue; foreach (var x in U.g) { double s = T.n.Dot(x) - T.c; pmin = Math.Min(pmin, s); pmax = Math.Max(pmax, s); } if (pmin > Eps || pmax < -Eps) continue;
                if (pmax - pmin < 2 * Eps) { for (int i = 0; i < U.g.Count; i++) Add(U.g[i], U.g[(i + 1) % U.g.Count]); continue; }
                var pts = new List<Vector3d>(); for (int i = 0; i < U.g.Count; i++) { var a = U.g[i]; var e = U.g[(i + 1) % U.g.Count]; double sa = T.n.Dot(a) - T.c, se = T.n.Dot(e) - T.c; if (Math.Abs(sa) <= Eps) pts.Add(a); else if ((sa < -Eps && se > Eps) || (sa > Eps && se < -Eps)) pts.Add(a + (e - a) * (sa / (sa - se))); }
                if (pts.Count >= 2) Add(pts[0], pts[^1]); }
            void Add(Vector3d a, Vector3d e) { // clip to T.g
                Vector3d dd = e - a; double t0 = 0, t1 = 1; for (int i = 0; i < T.g.Count; i++) { var o = (T.g[(i + 1) % T.g.Count] - T.g[i]).Cross(T.n); double L = o.Normalize(); if (L < 1e-300) continue; double sa = o.Dot(a - T.g[i]), sd = o.Dot(dd); if (Math.Abs(sd) < 1e-300) { if (sa > Eps) return; continue; } double tt = -sa / sd; if (sd > 0) t1 = Math.Min(t1, tt); else t0 = Math.Max(t0, tt); } if (t1 - t0 <= 1e-9) return; seg.Add((R(a + t0 * dd), R(a + t1 * dd))); }
            long c = 0; var uniq = new HashSet<(long, long, long, long)>(); var s2 = new List<(Vector2d a, Vector2d b)>(); long Q(double x) => (long)Math.Round(x / (100 * Eps)); foreach (var s in seg) { var k1 = (Q(s.a.x), Q(s.a.y)); var k2 = (Q(s.b.x), Q(s.b.y)); if (k1.CompareTo(k2) > 0) (k1, k2) = (k2, k1); if (uniq.Add((k1.Item1, k1.Item2, k2.Item1, k2.Item2))) s2.Add(s); }
            for (int i = 0; i < s2.Count; i++) for (int j = i + 1; j < s2.Count; j++) { var (a1, b1) = s2[i]; var (a2, b2) = s2[j]; double O(Vector2d p, Vector2d q, Vector2d r) => (q - p).DotPerp(r - p); if (O(a1, b1, a2) * O(a1, b1, b2) < 0 && O(a2, b2, a1) * O(a2, b2, b1) < 0) c++; }
            cr += c; pc += 1 + 2 * c + 3 * s2.Count + Math.Max(0, T.g.Count - 3);
        }
        LeafCross += cr; LeafPieces += pc;
    }
    public double MaxSeconds = double.MaxValue; public bool TimedOut; Stopwatch cellWatch;
    void Cell(AxisAlignedBox3d b, List<int> act, int depth) {
        if (TimedOut || cellWatch.Elapsed.TotalSeconds > MaxSeconds) { TimedOut = true; return; }
        CellCount++; var a2 = new List<int>(); foreach (int k in act) if (P[k].Box.Intersects(b)) a2.Add(k);
        var box = BoxPoly(b); if (Cover(box, a2, 400) == 1) { CoveredCells++; return; }
        // P with an empty or redundant part in the cell are inactive
        var part = new Dictionary<int, List<List<Vector3d>>>(); var keep = new List<int>();
        foreach (int k in a2) { var q = box; for (int i = 0; i < P[k].N.Length && q.Count >= 4; i++) { Range(q, P[k].N[i], P[k].C[i], out double lo, out double hi); if (lo >= -Eps) { q = new(); break; } if (hi <= 0) continue; q = Clip(q, P[k].N[i], P[k].C[i]); } if (q.Count >= 4) { part[k] = q; keep.Add(k); } }
        if (keep.Count == 0) return;
        if (keep.Count > 1) foreach (int k in keep.OrderByDescending(k => P[k].Vol).ThenBy(k => k).ToArray()) { var oth = new List<int>(keep); oth.Remove(k); if (Cover(part[k], oth, 200) == 1) keep.Remove(k); }
        if (keep.Count == 0) return; // inside M
        if (keep.Count <= LeafSize || depth >= MaxDepth) { if (depth >= MaxDepth && keep.Count > LeafSize) DepthStops++; Leaf(b, keep); return; }
        var e = b.Diagonal; int ax = e.x >= e.y && e.x >= e.z ? 0 : e.y >= e.z ? 1 : 2; double mid = b.Center[ax]; var b1 = b; var b2 = b; b1.Max[ax] = mid; b2.Min[ax] = mid;
        Cell(b1, keep, depth + 1); Cell(b2, keep, depth + 1);
    }
    public void Cells(DMesh3 work, DMesh3 comb, double dw, bool outw) {
        var sw = cellWatch = Stopwatch.StartNew(); M = work; tree = new DMeshAABBTree3(work, true); outward = outw; d = dw; Eps = 1e-9 * dw; P = Split(comb); Total = P.Length; if (Total == 0) return;
        var b = comb.CachedBounds; b.Contain(work.CachedBounds); double L = b.MaxDim * 1.0371; var c = b.Center + new Vector3d(.0131, .0177, .0093) * L * .1; b = new AxisAlignedBox3d(c, L / 2, L / 2, L / 2);
        if (NoSplit) Leaf(b, Enumerable.Range(0, P.Length).ToList()); else Cell(b, Enumerable.Range(0, P.Length).ToList(), 0); CellMs = sw.ElapsedMilliseconds;
    }
}
