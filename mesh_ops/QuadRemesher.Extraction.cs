// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3.CoreMathPort;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Collections.Generic;
using g3;

// Quad remesher: the extraction graph, crease index, clean-up and face building
namespace gs
{
    public partial class QuadRemesher
    {
        internal sealed class PolyGraph
        {
            public List<Vector3d> Pos = new List<Vector3d>();
            public List<Vector3d> Nrm = new List<Vector3d>();
            public List<List<int>> Adj = new List<List<int>>();
            public List<byte> Kind = new List<byte>();      // 0 interior, 1 boundary or crease, 2 corner
            public List<double> Spc = new List<double>();   // the lattice spacing factor of the vertex (1: uniform spacing; the size field of SizeAdaptation)
            public int Add(Vector3d p, Vector3d n, byte kind) { Pos.Add(p); Nrm.Add(n); Adj.Add(new List<int>()); Kind.Add(kind); Spc.Add(1.0); return Pos.Count - 1; }
            public bool Has(int a, int b) { return Adj[a].Contains(b); }
            public void Link(int a, int b) { if (a == b || Adj[a].Contains(b)) return; Adj[a].Add(b); Adj[b].Add(a); }
            public void Unlink(int a, int b) { Adj[a].Remove(b); Adj[b].Remove(a); }
        }

        static int Find(int[] p, int x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }

        DPolyMesh Extract(PositionField pf, double normalGuardDot = double.NegativeInfinity)
        {
            PositionField.Level L = pf.L0;
            int n = L.N;
            int[] uf = new int[n];
            bool guardNormals = normalGuardDot > -1.5;
            Vector3d[] cNrm = guardNormals ? new Vector3d[n] : null;
            for (int i = 0; i < n; ++i) {
                uf[i] = i;
                if (guardNormals) cNrm[i] = L.Nrm[i];
            }
            var unitA = new List<int>(); var unitB = new List<int>();
            for (int i = 0; i < n; ++i)
                for (int k = L.AS[i]; k < L.AS[i + 1]; ++k) {
                    int j = L.AJ[k];
                    if (j < i) continue;
                    int dq, dt; double mismatch;
                    pf.SlotOffset(i, k, out dq, out dt, out mismatch);
                    if (mismatch > MismatchLimit) continue;
                    if (dq == 0 && dt == 0) {
                        int ri = Find(uf, i), rj = Find(uf, j);
                        if (ri != rj) {
                            bool block = false;
                            if (guardNormals) {
                                if (L.Nrm[i].Dot(L.Nrm[j]) < normalGuardDot) block = true;
                                else {
                                    double la = cNrm[ri].Length, lb = cNrm[rj].Length;
                                    if (la > 0 && lb > 0 && cNrm[ri].Dot(cNrm[rj]) < normalGuardDot * la * lb) block = true;
                                }
                            }
                            if (block) { unitA.Add(i); unitB.Add(j); }
                            else {
                                int mn = Math.Min(ri, rj), mx = Math.Max(ri, rj);
                                uf[mx] = mn;
                                if (guardNormals) cNrm[mn] += cNrm[mx];
                            }
                        }
                    }
                    else if (Math.Abs(dq) + Math.Abs(dt) == 1) { unitA.Add(i); unitB.Add(j); }
                }
            var g = new PolyGraph();
            int[] id = new int[n];
            for (int i = 0; i < n; ++i) id[i] = -1;
            // a cluster is at the mean lattice point of its members; the members of the highest kind decide (a corner of the boundary
            // is a lattice point itself, a boundary vertex is on its lattice line: interior members must not pull them off)
            var sumP = new List<Vector3d>(); var sumN = new List<Vector3d>(); var cnt = new List<int>(); var kinds = new List<byte>(); var sumSpc = new List<double>();
            for (int pass = 0; pass < 2; ++pass)
                for (int i = 0; i < n; ++i) {
                    int r = Find(uf, i);
                    if (pass == 0) {
                        if (id[r] < 0) { id[r] = sumP.Count; sumP.Add(Vector3d.Zero); sumN.Add(Vector3d.Zero); cnt.Add(0); kinds.Add(0); sumSpc.Add(0); }
                        int c0 = id[r];
                        if (!PreserveCreases) sumN[c0] += L.Nrm[i];
                        if (L.Kind[i] > kinds[c0]) kinds[c0] = L.Kind[i];
                    } else {
                        int c = id[r];
                        if (L.Kind[i] != kinds[c]) continue;
                        if (PreserveCreases) sumN[c] += L.Nrm[i];
                        sumP[c] += pf.Origins[i]; cnt[c]++; sumSpc[c] += L.Sc == null ? 1.0 : L.Sc[i];
                    }
                }
            for (int c = 0; c < sumP.Count; ++c) {
                Vector3d nn = sumN[c]; double nl = nn.Length;
                int gi = g.Add(sumP[c] / cnt[c], nl > 0 ? nn / nl : sumN[c], kinds[c]);
                if (L.Sc != null) g.Spc[gi] = sumSpc[c] / cnt[c];
            }
            for (int u = 0; u < unitA.Count; ++u) {
                int a = id[Find(uf, unitA[u])], b = id[Find(uf, unitB[u])];
                if (a != b) g.Link(a, b);
            }
            // (test hook, #2354: the graph as linked, with the cluster of every level 0 vertex; the checker of the extraction invariants)
            if (ExtractionProbe != null) { var clusterOf = new int[n]; for (int i = 0; i < n; ++i) clusterOf[i] = id[Find(uf, i)]; ExtractionProbe("linked", g, pf, clusterOf); }
            CollapsedEdges = 0; RemovedValence2 = 0;
            if (Cleanup) CleanupGraph(g, pf.TargetEdgeLength, CollapseLength, out CollapsedEdges, out RemovedValence2, PreserveCreases, normalGuardDot);
            int dropped;
            // ("traced": after the cleanup, before the faces; with PreserveCreases also before the crease snap and repair below, so the probe sees
            // the graph BuildWithCreaseRepair starts from)
            if (ExtractionProbe != null) ExtractionProbe("traced", g, pf, null);
            if (PreserveCreases) {
                // issue #1452: the lattice graph does not follow the creases exactly (see CreaseIndex): the crease vertices are moved onto
                // them, the links along each crease are made to join consecutive vertices only, and an edge along a curved crease that
                // is too long for the curve is split at the crease
                var creases = new CreaseIndex(Mesh, CreaseAngleDegrees, CornerAngleDegrees, pf.TargetEdgeLength);
                if (creases.Count > 0) return BuildWithCreaseRepair(g, creases, MaxFaceSides, out DroppedFaces, planarize: !SkipCrossingRepair);
            }
            DPolyMesh poly = BuildFaces(g, MaxFaceSides, out dropped);
            PolyGraph repaired = g;
            if (dropped > 0 && !SkipCrossingRepair) poly = TryPlanarize(g, MaxFaceSides, poly, ref dropped, out repaired);     // (g is pruned by BuildFaces: the same edges)
            // the surface directions are applied to the graph the faces come from (the planarized one if the crossing repair was kept), so both repairs combine
            if (dropped > 0 && !SkipCrossingRepair && !SkipSurfaceRepair) poly = SurfaceRotationRepair(repaired, pf.Mesh ?? Mesh, MaxFaceSides, poly, ref dropped);
            DroppedFaces = dropped;
            return poly;
        }

        internal static PolyGraph CopyGraph(PolyGraph g)
        {
            var c = new PolyGraph();
            for (int i = 0; i < g.Pos.Count; ++i) { c.Add(g.Pos[i], g.Nrm[i], g.Kind[i]); c.Spc[i] = g.Spc[i]; }
            for (int i = 0; i < g.Pos.Count; ++i) foreach (int j in g.Adj[i]) if (i < j) c.Link(i, j);
            return c;
        }

        /// <summary>
        /// The creases of the input (MeshTopology with CreaseAngleDegrees) as chains of segments: each chain runs between two vertices where
        /// the crease ends or meets others (degree other than 2), or is a closed loop, with the arc length along it. Used to correct the
        /// lattice graph of PositionField at creases, which the extraction draws only approximately: a crease vertex lies on a straight
        /// lattice line (up to 0.12 s off a curved or facetted crease), a corner cluster is the mean of merged lattice points (up to 0.14 s off
        /// its corner), two lattice points of a stretched crease can be joined over a vertex between them (a chord) while two consecutive ones are
        /// not joined, and a quad edge along a curved crease can be so long that its middle is more than 0.1 s from the curve.
        /// </summary>
        internal sealed class CreaseIndex
        {
            readonly List<Vector3d> A = new List<Vector3d>(), B = new List<Vector3d>();
            readonly List<int> chainOf = new List<int>();
            readonly List<double> arc0 = new List<double>();          // arc length at A along the chain
            readonly List<double> chainLength = new List<double>();
            readonly List<bool> chainClosed = new List<bool>();
            readonly List<Vector3d> corners = new List<Vector3d>();
            readonly Dictionary<long, List<int>> cells = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            readonly double s, cell;

            public int Count { get { return A.Count; } }

            public CreaseIndex(DMesh3 mesh, double creaseAngleDegrees, double cornerAngleDegrees, double edgeLength)
            {
                s = edgeLength; cell = Math.Max(2 * edgeLength, double.Epsilon);
                var topo = new MeshTopology(mesh) { CreaseAngle = creaseAngleDegrees, CorrectlyRoundedThreshold = true };
                topo.Compute();
                var nb = new SortedDictionary<int, List<int>>();       // vertex -> crease edges
                foreach (int eid in topo.CreaseEdges.OrderBy(e => e)) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    if (!nb.ContainsKey(ev.a)) nb[ev.a] = new List<int>();
                    if (!nb.ContainsKey(ev.b)) nb[ev.b] = new List<int>();
                    nb[ev.a].Add(eid); nb[ev.b].Add(eid);
                }
                double cosCorner = CoreMath.Cos(cornerAngleDegrees * Math.PI / 180);
                foreach (var kv in nb) {
                    bool corner = kv.Value.Count != 2;
                    if (!corner) {
                        Index2i e0 = mesh.GetEdgeV(kv.Value[0]), e1 = mesh.GetEdgeV(kv.Value[1]);
                        Vector3d p = mesh.GetVertex(kv.Key);
                        Vector3d d0 = p - mesh.GetVertex(e0.a == kv.Key ? e0.b : e0.a), d1 = mesh.GetVertex(e1.a == kv.Key ? e1.b : e1.a) - p;
                        double l0 = d0.Length, l1 = d1.Length;
                        corner = !(l0 > 0 && l1 > 0) || d0.Dot(d1) / (l0 * l1) < cosCorner;
                    }
                    if (corner) corners.Add(mesh.GetVertex(kv.Key));
                }
                var used = new HashSet<int>();
                // open chains from the vertices of degree != 2, then the loops
                foreach (var kv in nb) {
                    if (kv.Value.Count == 2) continue;
                    foreach (int e in kv.Value) if (!used.Contains(e)) Walk(mesh, nb, used, kv.Key, e, false);
                }
                foreach (var kv in nb) {
                    foreach (int e in kv.Value) if (!used.Contains(e)) Walk(mesh, nb, used, kv.Key, e, true);
                }
                for (int i = 0; i < A.Count; ++i) InsertSegment(i);
            }

            // the cells the segment passes through (a grid traversal), so a long segment costs its length and not the volume of its box
            void InsertSegment(int i)
            {
                Vector3d a = A[i], d = B[i] - A[i];
                var c = new long[3]; var e = new long[3]; var step = new int[3]; var tMax = new double[3]; var tDelta = new double[3];
                long total = 1;
                for (int k = 0; k < 3; ++k) {
                    c[k] = (long)Math.Floor(a[k] / cell); e[k] = (long)Math.Floor(B[i][k] / cell);
                    total += Math.Abs(e[k] - c[k]);
                    if (d[k] > 0) { step[k] = 1; tMax[k] = ((c[k] + 1) * cell - a[k]) / d[k]; tDelta[k] = cell / d[k]; }
                    else if (d[k] < 0) { step[k] = -1; tMax[k] = (c[k] * cell - a[k]) / d[k]; tDelta[k] = -cell / d[k]; }
                    else { tMax[k] = tDelta[k] = double.PositiveInfinity; }
                }
                for (long n = 0; n < total; ++n) {
                    List<int> l; long key = Key(c[0], c[1], c[2]);
                    if (!cells.TryGetValue(key, out l)) { l = new List<int>(); cells[key] = l; }
                    l.Add(i);
                    int m = tMax[0] <= tMax[1] ? (tMax[0] <= tMax[2] ? 0 : 2) : (tMax[1] <= tMax[2] ? 1 : 2);
                    if (c[m] == e[m]) { m = -1; for (int k = 0; k < 3; ++k) if (c[k] != e[k] && (m < 0 || tMax[k] < tMax[m])) m = k; if (m < 0) break; }
                    c[m] += step[m]; tMax[m] += tDelta[m];
                }
            }

            void Walk(DMesh3 mesh, SortedDictionary<int, List<int>> nb, HashSet<int> used, int v0, int e0, bool closed)
            {
                int chain = chainLength.Count; double arc = 0; int v = v0, e = e0;
                while (true) {
                    used.Add(e);
                    Index2i ev = mesh.GetEdgeV(e);
                    int w = ev.a == v ? ev.b : ev.a;
                    Vector3d pa = mesh.GetVertex(v), pb = mesh.GetVertex(w);
                    A.Add(pa); B.Add(pb); chainOf.Add(chain); arc0.Add(arc);
                    arc += (pb - pa).Length;
                    v = w;
                    List<int> es = nb[v];
                    if (es.Count != 2) break;
                    int next = es[0] == e ? es[1] : es[0];
                    if (used.Contains(next)) break;
                    e = next;
                }
                chainLength.Add(arc); chainClosed.Add(closed || (v == v0));
            }

            static long Key(long x, long y, long z) { return (x & 0x1FFFFF) | ((y & 0x1FFFFF) << 21) | ((z & 0x1FFFFF) << 42); }
            Tuple<long, long, long> Cell(Vector3d p) { return Tuple.Create((long)Math.Floor(p.x / cell), (long)Math.Floor(p.y / cell), (long)Math.Floor(p.z / cell)); }

            /// <summary> the crease point nearest to p within maxDist: its segment, the parameter on it and the distance (false if none) </summary>
            public bool Nearest(Vector3d p, double maxDist, out int seg, out double t, out double dist)
            {
                seg = -1; t = 0; dist = double.MaxValue;
                var lo = Cell(new Vector3d(p.x - maxDist, p.y - maxDist, p.z - maxDist)); var hi = Cell(new Vector3d(p.x + maxDist, p.y + maxDist, p.z + maxDist));
                for (long x = lo.Item1; x <= hi.Item1; ++x) for (long y = lo.Item2; y <= hi.Item2; ++y) for (long z = lo.Item3; z <= hi.Item3; ++z) {
                    List<int> l;
                    if (!cells.TryGetValue(Key(x, y, z), out l)) continue;
                    foreach (int i in l) {
                        Vector3d ab = B[i] - A[i]; double l2 = ab.LengthSquared;
                        double tt = l2 > 0 ? Math.Max(0, Math.Min(1, (p - A[i]).Dot(ab) / l2)) : 0;
                        double d = (p - (A[i] + tt * ab)).Length;
                        if (d < dist || (d == dist && i < seg)) { dist = d; seg = i; t = tt; }
                    }
                }
                return seg >= 0 && dist <= maxDist;
            }

            Vector3d PointAt(int seg, double t) { return A[seg] + t * (B[seg] - A[seg]); }
            double ArcAt(int seg, double t) { return arc0[seg] + t * (B[seg] - A[seg]).Length; }

            /// <summary>
            /// Moves the crease vertices (kind 1) within 0.25 edge lengths of a crease onto it (the nearest point), and the corner vertices
            /// (kind 2) within 0.35 edge lengths of a corner of the creases onto it
            /// </summary>
            public int Snap(PolyGraph g)
            {
                int moved = 0;
                for (int v = 0; v < g.Pos.Count; ++v) {
                    if (g.Kind[v] < 1) continue;
                    Vector3d p = g.Pos[v];
                    if (g.Kind[v] == 2) {
                        Vector3d best = p; double bd = double.MaxValue;
                        foreach (Vector3d c in corners) { double d = (p - c).Length; if (d < bd) { bd = d; best = c; } }
                        if (bd > 0 && bd <= 0.35 * s) { g.Pos[v] = best; moved++; }
                        continue;
                    }
                    int seg; double t, dist;
                    if (Nearest(p, 0.25 * s, out seg, out t, out dist) && dist > 0) { g.Pos[v] = PointAt(seg, t); moved++; }
                }
                return moved;
            }

            // the graph vertices of kind 1 and 2 on each chain (within 0.05 s of it), by arc length
            List<List<KeyValuePair<double, int>>> VerticesByChain(PolyGraph g)
            {
                var lists = new List<List<KeyValuePair<double, int>>>();
                for (int c = 0; c < chainLength.Count; ++c) lists.Add(new List<KeyValuePair<double, int>>());
                for (int v = 0; v < g.Pos.Count; ++v) {
                    if (g.Kind[v] < 1) continue;
                    int seg; double t, dist;
                    if (!Nearest(g.Pos[v], 0.05 * s, out seg, out t, out dist)) continue;
                    lists[chainOf[seg]].Add(new KeyValuePair<double, int>(ArcAt(seg, t), v));
                }
                foreach (var l in lists) l.Sort((x, y) => { int c = x.Key.CompareTo(y.Key); return c != 0 ? c : x.Value.CompareTo(y.Value); });
                return lists;
            }

            /// <summary>
            /// The vertices on a crease in order of the arc length: consecutive ones are joined (if the crease between them is at most 2.5 edge
            /// lengths long), two that are joined with another vertex between them (a chord) are not. A closed chain wraps around.
            /// </summary>
            public int RepairLinks(PolyGraph g)
            {
                int changes = 0;
                var lists = VerticesByChain(g);
                for (int c = 0; c < lists.Count; ++c) {
                    var l = lists[c]; int n = l.Count;
                    if (n < 2) continue;
                    bool closed = chainClosed[c];
                    // chords first: a link between vertices that are not neighbours in the order (the shorter way round for a loop)
                    var pos = new Dictionary<int, int>();
                    for (int i = 0; i < n; ++i) pos[l[i].Value] = i;
                    for (int i = 0; i < n; ++i) {
                        int u = l[i].Value;
                        foreach (int w in g.Adj[u].ToArray()) {
                            int j;
                            if (!pos.TryGetValue(w, out j) || j <= i) continue;
                            int gap = j - i; if (closed) gap = Math.Min(gap, n - gap);
                            if (gap > 1 && l[j].Key - l[i].Key > 1e-9 * s && (g.Pos[u] - g.Pos[w]).Length > 0) { g.Unlink(u, w); changes++; }
                        }
                    }
                    int pairs = closed ? n : n - 1;
                    for (int i = 0; i < pairs; ++i) {
                        int u = l[i].Value, w = l[(i + 1) % n].Value;
                        if (u == w || g.Has(u, w)) continue;
                        double gapLen = (i + 1 < n) ? l[i + 1].Key - l[i].Key : chainLength[c] - l[i].Key + l[0].Key;
                        if (gapLen > 1e-9 * s && gapLen <= 2.5 * s) { g.Link(u, w); changes++; }
                    }
                }
                return changes;
            }

            // an edge between two crease vertices is split at the crease if its middle is farther than this from it (in edge lengths)
            const double SplitTolerance = 0.08;

            /// <summary>
            /// An edge between two consecutive vertices of a crease whose middle is farther than 0.08 edge lengths from the crease is split at the
            /// point of the crease nearest to its middle (the farthest first, at most budget splits, at most 6 rounds): the quads of a curved crease (a rim) are straight
            /// chords, and the lattice spacing along it varies by up to a factor 2, so a chord of 1.7 s on a circle of 4 s radius is 0.12 s off.
            /// The two faces at the edge get a corner (a quad becomes a pentagon). True if a vertex was added.
            /// </summary>
            public bool SplitLongEdges(PolyGraph g, int budget)
            {
                bool any = false;
                for (int round = 0; round < 6 && budget > 0; ++round) {
                    // the candidates of this round, the farthest from the crease first (ties by the vertex ids), as many as the budget allows
                    var cand = new List<(double d, int a, int b, int seg, double t)>();
                    var lists = VerticesByChain(g);
                    for (int ci = 0; ci < lists.Count; ++ci) {
                        var l = lists[ci];
                        int n = l.Count, pairs = chainClosed[ci] ? n : n - 1;
                        for (int i = 0; i < pairs && n > 1; ++i) {
                            int a = l[i].Value, b = l[(i + 1) % n].Value;
                            if (a == b || !g.Has(a, b)) continue;
                            double gap = i + 1 < n ? l[i + 1].Key - l[i].Key : chainLength[ci] - l[i].Key + l[0].Key;
                            // the point of the chord farthest from the crease, of the quarter points and the middle (the chord is off most near the middle)
                            int seg = -1; double t = 0, d = 0;
                            foreach (double f in new[] { 0.25, 0.5, 0.75 }) {
                                int sg; double tt, dd;
                                if (Nearest(g.Pos[a] + f * (g.Pos[b] - g.Pos[a]), 0.5 * s, out sg, out tt, out dd) && dd > d) { d = dd; seg = sg; t = tt; }
                            }
                            if (seg < 0 || d <= SplitTolerance * s) continue;
                            double rel = ArcAt(seg, t) - l[i].Key;
                            if (rel < 0 && chainClosed[ci]) rel += chainLength[ci];
                            if (!(rel > 0.2 * gap && rel < 0.8 * gap)) continue;
                            cand.Add((d, a, b, seg, t));
                        }
                    }
                    if (cand.Count == 0) break;
                    cand.Sort((x, y) => { int c = y.d.CompareTo(x.d); if (c != 0) return c; c = x.a.CompareTo(y.a); return c != 0 ? c : x.b.CompareTo(y.b); });
                    foreach (var c in cand) {
                        if (budget <= 0) break;
                        if (!g.Has(c.a, c.b)) continue;
                        Vector3d nn = g.Nrm[c.a] + g.Nrm[c.b]; double nl = nn.Length;
                        int p = g.Add(PointAt(c.seg, c.t), nl > 0 ? nn / nl : g.Nrm[c.a], 1);
                        g.Spc[p] = 0.5 * (g.Spc[c.a] + g.Spc[c.b]);
                        g.Unlink(c.a, c.b); g.Link(c.a, p); g.Link(p, c.b);
                        any = true; budget--;
                    }
                }
                return any;
            }
        }

        /// <summary> removes the vertices of valence 1 and the chains they leave; true if there was one </summary>
        internal static bool PruneDangling(PolyGraph g)
        {
            bool any = false;
            var stack = new Stack<int>();
            for (int k = 0; k < g.Adj.Count; ++k) if (g.Adj[k].Count == 1) stack.Push(k);
            while (stack.Count > 0) {
                int k = stack.Pop();
                if (g.Adj[k].Count != 1) continue;
                int o = g.Adj[k][0];
                any = true;
                g.Unlink(k, o);
                if (g.Adj[o].Count == 1) stack.Push(o);
            }
            return any;
        }
        /// <summary> short edges collapsed and valence 2 vertices removed by the last Compute() </summary>
        public int CollapsedEdges, RemovedValence2;
        /// <summary> faces of the traced graph that are not in the result (the outer loops of an open mesh, folded faces, faces above MaxFaceSides) </summary>
        public int DroppedFaces;

        // The paper's cleanup: collapse of near-coincident points (edges shorter than CollapseLength s, shortest first; a corner
        // of the boundary keeps its position), removal of valence 2 vertices that are not on the boundary (the two edges become
        // one), and the dangling edges that these leave; repeated while something changes.
        internal static void CleanupGraph(PolyGraph g, double s, double collapseLength, out int collapsedEdges, out int removedValence2, bool preserveCreases = false, double normalGuardDot = double.NegativeInfinity)
        {
            collapsedEdges = 0; removedValence2 = 0;
            double lim0 = collapseLength * s;       // the limit is relative to the local spacing (a factor 1 without a size field)
            for (int round = 0; round < 8; ++round) {
                bool changed = false;
                var cand = new List<(double, int, int)>();
                for (int a = 0; a < g.Pos.Count; ++a)
                    foreach (int b in g.Adj[a])
                        if (a < b) { double l = (g.Pos[a] - g.Pos[b]).Length; if (l < lim0 * Math.Min(g.Spc[a], g.Spc[b])) cand.Add((l, a, b)); }
                cand.Sort();
                foreach (var c in cand) {
                    int a = c.Item2, b = c.Item3;
                    if (!g.Has(a, b) || (g.Pos[a] - g.Pos[b]).Length >= lim0 * Math.Min(g.Spc[a], g.Spc[b])) continue;
                    if (g.Kind[a] == 2 && g.Kind[b] == 2) continue;
                    if (normalGuardDot > -1.5 && g.Nrm[a].Dot(g.Nrm[b]) < normalGuardDot) continue;
                    if (g.Kind[b] > g.Kind[a]) { int t = a; a = b; b = t; }
                    // the vertex of the higher kind keeps its place (a boundary/crease vertex stays on its lattice line, a corner on its point)
                    Vector3d p = g.Kind[a] > g.Kind[b] ? g.Pos[a] : 0.5 * (g.Pos[a] + g.Pos[b]);
                    g.Pos[a] = p;
                    g.Spc[a] = 0.5 * (g.Spc[a] + g.Spc[b]);
                    if (!(preserveCreases && g.Kind[a] > g.Kind[b])) {
                        Vector3d nn = g.Nrm[a] + g.Nrm[b]; double nl = nn.Length; if (nl > 0) g.Nrm[a] = nn / nl;
                    }
                    foreach (int x in g.Adj[b].ToArray()) { g.Unlink(b, x); if (x != a) g.Link(a, x); }
                    collapsedEdges++; changed = true;
                }
                for (int v = 0; v < g.Pos.Count; ++v)
                    if (g.Adj[v].Count == 2 && g.Kind[v] == 0) {
                        int a = g.Adj[v][0], b = g.Adj[v][1];
                        g.Unlink(v, a); g.Unlink(v, b); g.Link(a, b);
                        removedValence2++; changed = true;
                    }
                if (PruneDangling(g)) changed = true;
                if (!changed) break;
            }
        }

        // ------------------------------------------------------------------------------------------------ faces

        /// <summary>
        /// the faces of the polygon graph: for every vertex the neighbours sorted counter-clockwise in the tangent plane (normal Nrm),
        /// every directed edge is traced to the face on its left; the faces are turned as a whole to agree with the normals (a majority vote); faces that
        /// face away from the normals (the outer loops of an open graph, folded faces) and faces with more than maxSides sides are
        /// dropped (counted in dropped). Dangling edges are pruned first. Vertices without a face are not in the result.
        /// </summary>
        internal static DPolyMesh BuildFaces(PolyGraph g, int maxSides, out int dropped, Dictionary<int, int[]> rotations = null, Func<int[], bool> rescue = null)
        {
            PruneDangling(g);
            int nv = g.Pos.Count;
            // neighbours around each vertex, counter-clockwise about the normal, from the first neighbour
            var order = new int[nv][];
            for (int k = 0; k < nv; ++k) {
                List<int> nb = g.Adj[k];
                if (nb.Count == 0) { order[k] = new int[0]; continue; }
                Vector3d nk = g.Nrm[k];
                Vector3d d0 = g.Pos[nb[0]] - g.Pos[k]; Vector3d e = d0 - d0.Dot(nk) * nk;
                double el = e.Length; if (el > 0) e /= el;
                Vector3d b = nk.Cross(e);
                var keys = new double[nb.Count]; var ids = nb.ToArray();
                for (int u = 0; u < ids.Length; ++u) { Vector3d d = g.Pos[ids[u]] - g.Pos[k]; keys[u] = CoreMath.Atan2(d.Dot(b), d.Dot(e)); }
                Array.Sort(keys, ids);
                order[k] = ids;
            }
            if (rotations != null) foreach (var kv in rotations) if (kv.Key < nv && kv.Value.Length == order[kv.Key].Length) order[kv.Key] = kv.Value;
            var used = new bool[nv][];
            for (int k = 0; k < nv; ++k) used[k] = new bool[order[k].Length];
            var faces = new List<int[]>();
            for (int u = 0; u < nv; ++u)
                for (int s0 = 0; s0 < order[u].Length; ++s0) {
                    if (used[u][s0]) continue;
                    var face = new List<int>();
                    int a = u, sa = s0; bool closed = true;
                    while (!used[a][sa]) {
                        used[a][sa] = true; face.Add(a);
                        int b = order[a][sa];
                        int r = Array.IndexOf(order[b], a);
                        int sb = (r - 1 + order[b].Length) % order[b].Length;
                        a = b; sa = sb;
                        if (face.Count > 4 * maxSides + 64) { closed = false; break; }
                    }
                    if (closed && a == u && sa == s0) faces.Add(face.ToArray());
                }
            // orientation: face loops are traced with one winding; make it agree with the normals
            double agree = 0;
            var area = new double[faces.Count];
            for (int f = 0; f < faces.Count; ++f) {
                Vector3d nw = Vector3d.Zero, nsum = Vector3d.Zero; int[] fv = faces[f];
                Vector3d p0 = g.Pos[fv[0]];
                for (int k = 1; k + 1 < fv.Length; ++k) nw += (g.Pos[fv[k]] - p0).Cross(g.Pos[fv[k + 1]] - p0);
                foreach (int v in fv) nsum += g.Nrm[v];
                area[f] = nw.Dot(nsum);
                agree += Math.Sign(area[f]);
            }
            bool flip = agree < 0;
            var mesh = new DPolyMesh();
            dropped = 0;
            // the faces that stay, their loops turned to agree with the normals
            var kept = new List<int>(); var loops = new int[faces.Count][];
            for (int f = 0; f < faces.Count; ++f) {
                int[] fv = faces[f];
                double a = flip ? -area[f] : area[f];
                if (fv.Length < 3 || fv.Length > maxSides) { dropped++; continue; }
                if (flip) { fv = (int[])fv.Clone(); Array.Reverse(fv); }
                // the outer loop of an open mesh, a folded face, a hole: dropped, unless rescue (the surface repair) takes it for a face (a sliver across a fold)
                if (!(a > 0) && !(rescue != null && rescue(fv))) { dropped++; continue; }
                loops[f] = fv; kept.Add(f);
            }
            // A vertex whose kept faces form more than one fan (the faces touch only at the vertex: a degenerate star of the extraction, a hole or the outer
            // loop between them) is split into one copy per fan, numbered by the smallest face index of the fan: the polygon mesh is then manifold
            // at every vertex. A mesh without such a vertex is built exactly as before.
            var inc = new List<int>[nv];
            foreach (int f in kept) foreach (int v in loops[f]) { if (inc[v] == null) inc[v] = new List<int>(); inc[v].Add(f); }
            Dictionary<long, int> fanOf = null;      // (face, vertex) -> fan number above 0
            for (int v = 0; v < nv; ++v) {
                List<int> fs = inc[v];
                if (fs == null || fs.Count < 2) continue;
                var parent = new int[fs.Count];
                for (int i = 0; i < parent.Length; ++i) parent[i] = i;
                var byNb = new Dictionary<int, int>();
                for (int i = 0; i < fs.Count; ++i) {
                    int[] lv = loops[fs[i]]; int c = Array.IndexOf(lv, v);
                    foreach (int w in new[] { lv[(c + 1) % lv.Length], lv[(c + lv.Length - 1) % lv.Length] }) {
                        int o;
                        if (byNb.TryGetValue(w, out o)) { int ra = Find(parent, i), rb = Find(parent, o); if (ra != rb) parent[Math.Max(ra, rb)] = Math.Min(ra, rb); }
                        else byNb[w] = i;
                    }
                }
                int fans = 0;
                for (int i = 0; i < fs.Count; ++i) if (Find(parent, i) == i) fans++;
                if (fans < 2) continue;
                var number = new Dictionary<int, int>();     // root -> fan number, in the order of the faces
                for (int i = 0; i < fs.Count; ++i) {
                    int r = Find(parent, i), n;
                    if (!number.TryGetValue(r, out n)) { n = number.Count; number[r] = n; }
                    if (n > 0) { if (fanOf == null) fanOf = new Dictionary<long, int>(EdgeKeyComparer.Instance); fanOf[(long)fs[i] * nv + v] = n; }
                }
            }
            int[] remap = new int[nv];
            for (int k = 0; k < nv; ++k) remap[k] = -1;
            var copies = fanOf == null ? null : new Dictionary<long, int>(EdgeKeyComparer.Instance);      // (vertex, fan) -> mesh vertex
            var buf = new List<int>();
            foreach (int f in kept) {
                int[] fv = loops[f];
                buf.Clear();
                for (int k = 0; k < fv.Length; ++k) {
                    int v = fv[k], fan;
                    if (fanOf != null && fanOf.TryGetValue((long)f * nv + v, out fan)) {
                        long key = (long)v * (nv + 1) + fan; int id;
                        if (!copies.TryGetValue(key, out id)) { id = mesh.AppendVertex(g.Pos[v].x, g.Pos[v].y, g.Pos[v].z); copies[key] = id; }
                        buf.Add(id);
                    } else {
                        if (remap[v] < 0) { remap[v] = mesh.AppendVertex(g.Pos[v].x, g.Pos[v].y, g.Pos[v].z); }
                        buf.Add(remap[v]);
                    }
                }
                mesh.AppendFace(buf, 0);
            }
            return mesh;
        }
    }
}
