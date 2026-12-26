using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary>
    /// Improves the angles of a labelled tet mesh by splits, collapses, swaps and smoothing on the AMIPS energy (paper, section 3.5 and appendix A). "Border": the faces between inside
    /// and outside. A step is taken only if every new tet is positive (exact), every new border face lies within Eps of the input (certified), and the border keeps its topology:
    /// a border point is only merged along a border edge that has exactly two common neighbours on the border (link condition), a border edge is only swapped if the new edge is not on
    /// the border yet. The outside is improved too, but its energy counts only a tenth. No limit depends on the clock.
    /// </summary>
    sealed class Improver
    {
        readonly TetComplex M; readonly DMeshAABBTree3 inputTree; readonly TriangleDeviationBounds bounds;
        internal bool GrowAtOnce = true;       // (to measure what it does)
        public bool Diagnose; public double Eps, Length, TargetEnergy = 7; public int MaxRounds = 80, MaxTets = int.MaxValue / 3;
        public double OutsideWeight = 0.1, KeepBelow = 6;      // a collapse may raise the energy of its surroundings up to KeepBelow
        public Action<string> Log = _ => { }; public bool Bits;
        public long Splits, Collapses, Swaps, FaceSwaps, Moves, EnvelopeAsked, EnvelopeRefused; public int Rounds;

        /// <summary> null: no thin walls are looked for </summary>
        public ThinGuard Guard; bool guarded => Guard != null && Guard.Count > 0;

        double[] energy = new double[1024];                    // per tet, weighted
        double[] size = new double[1024];                      // per vertex, of Length
        int[] changed = new int[1024]; int round = 1;          // per vertex: the last round in which a tet at it changed
        int[] mark = new int[1024], mark2 = new int[1024]; int stamp;

        public Improver(TetComplex mesh, DMesh3 input, double eps, double length)
        {
            M = mesh; Eps = eps; Length = length;
            inputTree = new DMeshAABBTree3(input, true); bounds = new TriangleDeviationBounds(input) { PatchBound = true }; bounds.PrepareFlatRegions(eps);
            grow(); for (int v = 0; v < M.NV; ++v) { size[v] = 1; changed[v] = 1; }
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t)) set_energy(t);
        }
        void grow()
        {
            if (size.Length < M.P.Length) { int n = M.P.Length; Array.Resize(ref size, n); Array.Resize(ref changed, n); Array.Resize(ref mark, n); Array.Resize(ref mark2, n); }
            if (energy.Length < M.Label.Length) Array.Resize(ref energy, M.Label.Length);
        }

        // ---- energy: tr(J^T J) / det(J)^(2/3) for the map J from the regular tet, 3 at best. For a regular tet of edge 1 the trace is half the sum of the squared edges
        // the cube root by multiplications and divisions only. Math.Cbrt is the C library's and differs between its versions (Ubuntu 24.04 and 26.04) in the last bit; the swaps choose between nearly equal
        // energies, and one model came out with other tets
        internal static double Cbrt(double x)
        {
            if (!(x >= 1e-300)) return x > 0 ? 1e-100 : 0;
            double y = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) / 3 + 0x2A9F7893782DA1CEL);      // (within 4 %; Halley's method then triples the digits)
            for (int i = 0; i < 3; ++i) { double c = y * y * y; y *= (c + 2 * x) / (2 * c + x); }
            return y;
        }
        public static double Energy(in Vector3d a, in Vector3d b, in Vector3d c, in Vector3d d)
        {
            double v = TetComplex.Vol6(a, b, c, d); if (!(v > 0)) return 1e100;
            double s = 0.5 * (a.DistanceSquared(b) + a.DistanceSquared(c) + a.DistanceSquared(d) + b.DistanceSquared(c) + b.DistanceSquared(d) + c.DistanceSquared(d));
            double e = s / Cbrt(2 * v * v); return e < 1e100 ? e : 1e100;
        }
        double weighted(double e, byte label) => label == 1 ? e : OutsideWeight * e;
        void set_energy(int t) { int o = 4 * t; energy[t] = weighted(Energy(M.P[M.V[o]], M.P[M.V[o + 1]], M.P[M.V[o + 2]], M.P[M.V[o + 3]]), M.Label[t]); }
        static bool positive(in Vector3d a, in Vector3d b, in Vector3d c, in Vector3d d) => ExactPredicates.Orient3d(a, b, c, d) > 0;

        int add(int a, int b, int c, int d, byte label)
        {
            int t = M.AddTet(a, b, c, d, label); grow(); set_energy(t);
            changed[a] = changed[b] = changed[c] = changed[d] = round; return t;
        }
        void remove(int t) { int o = 4 * t; changed[M.V[o]] = changed[M.V[o + 1]] = changed[M.V[o + 2]] = changed[M.V[o + 3]] = round; M.RemoveTet(t); }
        void touch(int v) { foreach (int t in M.VT[v].Span) { int o = 4 * t; for (int i = 0; i < 4; ++i) changed[M.V[o + i]] = round; } }

        // ---- the border at a vertex: its faces as pairs of the two other corners, ordered so that (v, x, y) is outward from the inside
        readonly List<(int x, int y)> starU = new List<(int, int)>(), starV = new List<(int, int)>();
        bool on_border(int v)
        {
            ref IntList l = ref M.VT[v]; if (l.N == 0) return false;
            byte first = M.Label[l.A[0]]; for (int i = 1; i < l.N; ++i) if (M.Label[l.A[i]] != first) return true;
            return false;
        }
        void border_star(int v, List<(int x, int y)> star)
        {
            star.Clear();
            foreach (int t in M.VT[v].Span) {
                if (M.Label[t] != 1) continue;
                int i = M.IndexOf(t, v), o = 4 * t;
                for (int f = 0; f < 4; ++f) {
                    if (f == i) continue;
                    int nb = M.Neighbour(t, f); if (nb >= 0 && M.Label[nb] == 1) continue;
                    int a = M.V[o + TetComplex.F[3 * f]], b = M.V[o + TetComplex.F[3 * f + 1]], c = M.V[o + TetComplex.F[3 * f + 2]];
                    if (a == v) star.Add((b, c)); else if (b == v) star.Add((c, a)); else star.Add((a, b));
                }
            }
        }
        static bool is_disc(List<(int x, int y)> star)
        {
            // one cycle through all faces
            if (star.Count < 3) return false;
            int start = star[0].x, at = star[0].y, n = 1;
            while (at != start) {
                int next = -1, found = 0;
                foreach (var (x, y) in star) if (x == at) { next = y; found++; }
                if (found != 1 || ++n > star.Count) return false;
                at = next;
            }
            return n == star.Count;
        }
        bool within(int a, int b, int c) => within(M.P[a], M.P[b], M.P[c]);
        TriangleDeviationBounds.QueryCache near_points;       // (the corners are the same in most questions; the answers are too)
        bool within(in Vector3d a, in Vector3d b, in Vector3d c)
        {
            EnvelopeAsked++;
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); if (near_points == null || near_points.Results.Count > 4000000) near_points = new TriangleDeviationBounds.QueryCache(inputTree, Eps);
            bool fits = bounds.IsWithin(inputTree, a, b, c, Eps, 10, near_points); ticks[4] += System.Diagnostics.Stopwatch.GetTimestamp() - t0;
            if (fits) return true;
            EnvelopeRefused++; return false;
        }

        // ---- collapse: u is merged into v
        readonly List<int> ring = new List<int>(), around = new List<int>();
        bool collapse(int u, int v)
        {
            if (M.Hull[u]) return false;
            // cheap first: the energy and the orientation
            double before = 0, insideBefore = KeepBelow; Vector3d pv = M.P[v];
            foreach (int t in M.VT[u].Span) { before = Math.Max(before, energy[t]); if (M.Label[t] == 1) insideBefore = Math.Max(insideBefore, energy[t]); }
            // (the first tet that breaks the rule decides: most collapses are refused)
            foreach (int t in M.VT[u].Span) {
                if (M.Has(t, v)) continue;
                int o = 4 * t; int a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3];
                double e = weighted(Energy(a == u ? pv : M.P[a], b == u ? pv : M.P[b], c == u ? pv : M.P[c], d == u ? pv : M.P[d]), M.Label[t]);
                if (M.Label[t] == 1 && e > insideBefore) return false;      // (a bad outside is no reason to spoil the inside)
                if (e > KeepBelow && !(e < before)) return false;
            }
            bool bu = on_border(u);
            if (bu) {
                border_star(u, starU); int common = 0;
                bool edge = false; foreach (var (x, y) in starU) if (x == v || y == v) { edge = true; break; }
                if (!edge || !is_disc(starU)) return false;
                border_star(v, starV); if (!is_disc(starV)) return false;
                stamp++; foreach (var (x, _) in starU) mark[x] = stamp;
                foreach (var (x, _) in starV) if (mark[x] == stamp) common++;
                if (common != 2) return false;
                // two faces (u, a, b) and (v, a, b) would fall together
                stamp++; foreach (var (x, y) in starV) mark[x] = stamp;
                foreach (var (x, y) in starU) if (x != v && y != v && mark[x] == stamp && mark[y] == stamp) foreach (var (p, q) in starV) if ((p == x && q == y) || (p == y && q == x)) return false;
            }
            foreach (int t in M.VT[u].Span) {
                if (M.Has(t, v)) continue;
                int o = 4 * t; int a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3];
                if (!positive(a == u ? pv : M.P[a], b == u ? pv : M.P[b], c == u ? pv : M.P[c], d == u ? pv : M.P[d])) return false;
            }
            bool held = false;
            if (bu && guarded) {
                Guard.Begin(); foreach (var (x, y) in starU) Guard.Old(u, x, y);
                if (held = Guard.Any) { foreach (var (x, y) in starU) if (x != v && y != v) Guard.New(v, x, y); foreach (var (x, y) in starV) if (x != u && y != u) Guard.New(v, x, y); if (!Guard.Fits()) return false; }
            }
            if (bu) foreach (var (x, y) in starU) if (x != v && y != v && !within(v, x, y)) return false;
            around.Clear(); foreach (int t in M.VT[u].Span) around.Add(t);
            foreach (int t in around) {
                int o = 4 * t; int a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3]; byte label = M.Label[t]; bool gone = M.Has(t, v);
                remove(t);
                if (!gone) add(a == u ? v : a, b == u ? v : b, c == u ? v : c, d == u ? v : d, label);
            }
            if (held) Guard.Commit();
            size[v] = Math.Min(size[v], size[u]);
            Collapses++; return true;
        }

        // ---- split at the middle
        bool split(int p, int q)
        {
            Vector3d m = 0.5 * (M.P[p] + M.P[q]); return split_at(p, q, m) >= 0;
        }
        int split_at(int p, int q, Vector3d m)
        {
            around.Clear(); foreach (int t in M.VT[p].Span) if (M.Has(t, q)) around.Add(t);
            bool hull = false;
            foreach (int t in around) {
                int o = 4 * t, a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3];
                if (!positive(a == p ? m : M.P[a], b == p ? m : M.P[b], c == p ? m : M.P[c], d == p ? m : M.P[d]) || !positive(a == q ? m : M.P[a], b == q ? m : M.P[b], c == q ? m : M.P[c], d == q ? m : M.P[d])) return -1;
                if (M.Hull[p] && M.Hull[q]) { int i = M.IndexOf(t, p), j = M.IndexOf(t, q); for (int f = 0; f < 4; ++f) if (f != i && f != j && M.Neighbour(t, f) < 0) hull = true; }
            }
            bool held = false; if (guarded && on_border(p) && on_border(q)) { border_star(p, starU); Guard.Begin(); foreach (var (x, y) in starU) if (x == q || y == q) Guard.Old(p, x, y); held = Guard.Any; }
            int w = M.AddVertex(m, hull); grow();
            if (held) { foreach (var (x, y) in starU) if (x == q || y == q) { int z = x == q ? y : x; Guard.New(p, w, z); Guard.New(w, q, z); } Guard.Fits(force: true); Guard.Commit(); }      // (a point on the edge: the same surface)
            size[w] = Math.Min(size[p], size[q]);
            foreach (int t in around) {
                int o = 4 * t, a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3]; byte label = M.Label[t];
                remove(t);
                add(a == p ? w : a, b == p ? w : b, c == p ? w : c, d == p ? w : d, label); add(a == q ? w : a, b == q ? w : b, c == q ? w : c, d == q ? w : d, label);
            }
            Splits++; return w;
        }

        // ---- edge swap: the tets around (p, q) are replaced by a triangulation of the ring of their other corners, joined to p and to q
        const int MaxRing = 8;
        readonly double[,] best = new double[MaxRing, MaxRing]; readonly int[,] pick = new int[MaxRing, MaxRing]; readonly List<(int, int, int, byte)> tris = new List<(int, int, int, byte)>();
        bool swap(int p, int q)
        {
            // the ring r[0], r[1], ... : tet i is (p, q, r[i], r[i+1]) and positive, up to an even permutation
            around.Clear(); double before = 0, insideBefore = KeepBelow;
            foreach (int t in M.VT[p].Span) if (M.Has(t, q)) { around.Add(t); before = Math.Max(before, energy[t]); if (M.Label[t] == 1) insideBefore = Math.Max(insideBefore, energy[t]); }
            int n = around.Count; if (n < 3 || n > MaxRing) return false;
            Span<int> from = stackalloc int[n], to = stackalloc int[n], r = stackalloc int[n]; Span<byte> lab = stackalloc byte[n], ringLab = stackalloc byte[n];
            for (int i = 0; i < n; ++i) {
                int o = 4 * around[i], x = -1, y = -1, ip = -1, iq = -1, ix = -1, iy = -1;
                for (int k = 0; k < 4; ++k) { int v = M.V[o + k]; if (v == p) ip = k; else if (v == q) iq = k; else if (x < 0) { x = v; ix = k; } else { y = v; iy = k; } }
                if (odd(ip, iq, ix, iy)) (x, y) = (y, x);
                from[i] = x; to[i] = y; lab[i] = M.Label[around[i]];
            }
            r[0] = from[0]; int at = to[0]; ringLab[0] = lab[0];
            for (int k = 1; k < n; ++k) {
                r[k] = at; int j = -1; for (int i = 0; i < n; ++i) if (from[i] == at) j = i;
                if (j < 0) return false;                      // (an edge on the border of the box)
                ringLab[k] = lab[j]; at = to[j];
            }
            if (at != r[0]) return false;
            // ringLab[k]: the label between r[k] and r[k+1]. The border passes at the ring points where it changes
            int c0 = -1, c1 = -1, changes = 0;
            for (int k = 0; k < n; ++k) if (ringLab[k] != ringLab[(k + n - 1) % n]) { changes++; if (c0 < 0) c0 = k; else c1 = k; }
            if (changes > 2) return false;
            tris.Clear(); bool held = false;
            if (changes == 0) {
                if (!triangulate(p, q, r, 0, n - 1, ringLab[0], out double after) || !(after < before)) return false;
                pick_triangles(r, 0, n - 1, ringLab[0]);
            } else {
                // rotate so that the border passes at r[0] and r[c]
                Span<int> rr = stackalloc int[n]; for (int k = 0; k < n; ++k) rr[k] = r[(k + c0) % n]; rr.CopyTo(r);
                byte l0 = ringLab[c0], l1 = ringLab[c1]; int c = c1 - c0;
                double after = 0;
                if (c > 1) { if (!triangulate(p, q, r, 0, c, l0, out double e) || !(e < before) || l0 == 1 && e > insideBefore) return false; after = e; pick_triangles(r, 0, c, l0); }
                if (n - c > 1) {
                    for (int k = 0; k < n; ++k) rr[k] = r[(k + c) % n];
                    if (!triangulate(p, q, rr, 0, n - c, l1, out double e) || !(e < before) || l1 == 1 && e > insideBefore) return false; after = Math.Max(after, e); pick_triangles(rr, 0, n - c, l1);
                }
                int x = r[0], y = r[c];
                border_star(x, starU); foreach (var (s, u) in starU) if (s == y || u == y) return false;
                border_star(p, starU); if (starU.Count <= 3) return false; border_star(q, starU); if (starU.Count <= 3) return false;
                if (guarded) { Guard.Begin(); Guard.Old(p, q, x); Guard.Old(p, q, y); if (held = Guard.Any) { Guard.New(p, x, y); Guard.New(q, x, y); if (!Guard.Fits()) return false; } }
                if (!within(p, x, y) || !within(q, x, y)) return false;
            }
            foreach (var (a, b, c, _) in tris) if (!positive(M.P[p], M.P[a], M.P[b], M.P[c]) || !positive(M.P[q], M.P[a], M.P[c], M.P[b])) return false;
            if (held) Guard.Commit();
            foreach (int t in around) remove(t);
            foreach (var (a, b, c, l) in tris) { add(p, a, b, c, l); add(q, a, c, b, l); }
            Swaps++; return true;
        }
        static bool odd(int a, int b, int c, int d) { int n = 0; if (a > b) n++; if (a > c) n++; if (a > d) n++; if (b > c) n++; if (b > d) n++; if (c > d) n++; return (n & 1) == 1; }
        // the triangulation of the polygon r[i..j] with the smallest largest energy, by dynamic programming (Klincsek)
        bool triangulate(int p, int q, ReadOnlySpan<int> r, int i0, int j0, byte label, out double worst)
        {
            for (int i = i0; i < j0; ++i) best[i, i + 1] = 0;
            for (int len = 2; len <= j0 - i0; ++len) for (int i = i0; i + len <= j0; ++i) {
                int j = i + len; best[i, j] = double.MaxValue;
                for (int k = i + 1; k < j; ++k) {
                    double e = Math.Max(best[i, k], best[k, j]); if (e >= best[i, j]) continue;
                    e = Math.Max(e, weighted(Energy(M.P[p], M.P[r[i]], M.P[r[k]], M.P[r[j]]), label)); if (e >= best[i, j]) continue;
                    e = Math.Max(e, weighted(Energy(M.P[q], M.P[r[i]], M.P[r[j]], M.P[r[k]]), label)); if (e >= best[i, j]) continue;
                    best[i, j] = e; pick[i, j] = k;
                }
            }
            worst = best[i0, j0]; return worst < 1e99;
        }
        void pick_triangles(ReadOnlySpan<int> r, int i, int j, byte label)
        {
            if (j - i < 2) return; int k = pick[i, j];
            tris.Add((r[i], r[k], r[j], label)); pick_triangles(r, i, k, label); pick_triangles(r, k, j, label);
        }

        // ---- face swap 2-3
        bool swap_face(int t, int f)
        {
            int nb = M.Neighbour(t, f); if (nb < 0 || M.Label[nb] != M.Label[t]) return false;
            int o = 4 * t, a = M.V[o + TetComplex.F[3 * f]], b = M.V[o + TetComplex.F[3 * f + 1]], c = M.V[o + TetComplex.F[3 * f + 2]], d = M.V[o + f], e = M.V[4 * nb + M.FaceIndex(nb, a, b, c)];
            double before = Math.Max(energy[t], energy[nb]); byte l = M.Label[t]; ref Vector3d A = ref M.P[a], B = ref M.P[b], C = ref M.P[c], D = ref M.P[d], E = ref M.P[e];
            // (a, b, c) is outward from t, so (a, b, d, e), (b, c, d, e) and (c, a, d, e) are positive if the segment d-e passes through the face
            if (!(weighted(Energy(A, B, D, E), l) < before) || !(weighted(Energy(B, C, D, E), l) < before) || !(weighted(Energy(C, A, D, E), l) < before)) return false;
            if (!positive(A, B, D, E) || !positive(B, C, D, E) || !positive(C, A, D, E)) return false;
            remove(t); remove(nb); add(a, b, d, e, l); add(b, c, d, e, l); add(c, a, d, e, l);
            FaceSwaps++; return true;
        }

        // ---- smoothing: Newton's method on the sum of the cubed energies, which is rational and follows the worst tet
        readonly double[] g = new double[3]; readonly double[,] H = new double[3, 3];
        bool smooth(int v)
        {
            if (M.Hull[v]) return false;
            bool border = on_border(v); Vector3d p = M.P[v]; double before = 0, sum0 = 0, insideBefore = KeepBelow;
            Array.Clear(g); Array.Clear(H);
            foreach (int t in M.VT[v].Span) {
                double e = energy[t]; before = Math.Max(before, e); sum0 += e * e * e; if (M.Label[t] == 1) insideBefore = Math.Max(insideBefore, e);
                int i = M.IndexOf(t, v), o = 4 * t; Vector3d a = M.P[M.V[o + TetComplex.F[3 * i]]], b = M.P[M.V[o + TetComplex.F[3 * i + 1]]], c = M.P[M.V[o + TetComplex.F[3 * i + 2]]];
                // 6 volume = (a - v) x (b - v) . (c - v) up to sign; its gradient in v is minus the area vector of the face
                Vector3d n = (b - a).Cross(c - a); double vol = M.Vol6(t); if (!(vol > 0)) return false;
                if (n.Dot(p - a) < 0) n = -n;
                double tr = 0.5 * (p.DistanceSquared(a) + p.DistanceSquared(b) + p.DistanceSquared(c) + a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a));
                Vector3d dt = 3 * p - a - b - c; double w = M.Label[t] == 1 ? 1 : OutsideWeight * OutsideWeight * OutsideWeight;
                // f = tr^3 / (2 vol^2)
                double iv2 = w * 0.5 / (vol * vol), k1 = 3 * tr * tr * iv2, k2 = -2 * tr * tr * tr * iv2 / vol, h1 = 6 * tr * iv2, h2 = -6 * tr * tr * iv2 / vol, h3 = 6 * tr * tr * tr * iv2 / (vol * vol);
                for (int x = 0; x < 3; ++x) {
                    g[x] += k1 * dt[x] + k2 * n[x];
                    for (int y = 0; y < 3; ++y) H[x, y] += h1 * dt[x] * dt[y] + h2 * (dt[x] * n[y] + n[x] * dt[y]) + h3 * n[x] * n[y] + (x == y ? 3 * k1 : 0);
                }
            }
            Vector3d step; Vector3d d0 = Vector3d.AxisX, d1 = Vector3d.AxisY, d2 = Vector3d.AxisZ; int free = 3;
            if (border) {
                border_star(v, starU); free = free_directions(v, starU, out d0, out d1); if (free == 0) return false;
            }
            if (!newton_step(free, d0, d1, d2, out step)) return false;
            double limit = 0; foreach (int t in M.VT[v].Span) { int o = 4 * t; for (int i = 0; i < 4; ++i) limit = Math.Max(limit, p.Distance(M.P[M.V[o + i]])); }
            if (step.Length > limit) step *= limit / step.Length;
            for (double s = 1; s > 0.1; s *= 0.5) {
                Vector3d x = p + s * step;
                if (border) { long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); int near = inputTree.FindNearestTriangle(x); ticks[5] += System.Diagnostics.Stopwatch.GetTimestamp() - t0; x = MeshQueries.TriangleDistance(inputTree.Mesh, near, x).TriangleClosest; }
                if (x == p) return false;
                double after = 0, sum = 0; bool ok = true;
                foreach (int t in M.VT[v].Span) {
                    int o = 4 * t, a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3];
                    double e = weighted(Energy(a == v ? x : M.P[a], b == v ? x : M.P[b], c == v ? x : M.P[c], d == v ? x : M.P[d]), M.Label[t]);
                    after = Math.Max(after, e); sum += e * e * e; if (e > before || M.Label[t] == 1 && e > insideBefore) { ok = false; break; }
                }
                if (!ok || !(sum < 0.999 * sum0)) continue;
                foreach (int t in M.VT[v].Span) {
                    int o = 4 * t, a = M.V[o], b = M.V[o + 1], c = M.V[o + 2], d = M.V[o + 3];
                    if (!positive(a == v ? x : M.P[a], b == v ? x : M.P[b], c == v ? x : M.P[c], d == v ? x : M.P[d])) { ok = false; break; }
                }
                bool held = false;
                if (ok && border && guarded) { Guard.Begin(); foreach (var (y, z) in starU) Guard.Old(v, y, z); if (held = Guard.Any) { foreach (var (y, z) in starU) Guard.New(v, y, z, x, M.P[y], M.P[z]); ok = Guard.Fits(); } }
                if (ok && border) foreach (var (y, z) in starU) if (!within(x, M.P[y], M.P[z])) { ok = false; break; }
                if (!ok) continue;
                if (held) Guard.Commit();
                M.P[v] = x; foreach (int t in M.VT[v].Span) set_energy(t); touch(v);
                Moves++; return true;
            }
            return false;
        }
        // the directions in which a border point can move without leaving the surface: 2 on a nearly flat star, 1 along a crease, 0 at a corner
        int free_directions(int v, List<(int x, int y)> star, out Vector3d d0, out Vector3d d1)
        {
            Vector3d sum = Vector3d.Zero; foreach (var (x, y) in star) sum += (M.P[x] - M.P[v]).Cross(M.P[y] - M.P[v]);
            d0 = d1 = Vector3d.Zero; double least = 1; Vector3d n = sum; if (!(n.Normalize() > 0)) return 0;
            foreach (var (x, y) in star) { Vector3d m = (M.P[x] - M.P[v]).Cross(M.P[y] - M.P[v]); if (m.Normalize() > 0) least = Math.Min(least, m.Dot(n)); }
            if (least > 0.95) { Vector3d.MakePerpVectors(ref n, out d0, out d1); return 2; }
            // the two border edges with the sharpest dihedral angle; a crease if they are nearly one line
            int e0 = -1, e1 = -1; double s0 = 1, s1 = 1;
            foreach (var (x, y) in star) foreach (var (z, w) in star) {
                if (z != y) continue;       // faces (v, x, y) and (v, y, w) share the edge v-y
                Vector3d m0 = (M.P[x] - M.P[v]).Cross(M.P[y] - M.P[v]).Normalized, m1 = (M.P[y] - M.P[v]).Cross(M.P[w] - M.P[v]).Normalized; double c = m0.Dot(m1);
                if (c < s0) { s1 = s0; e1 = e0; s0 = c; e0 = y; } else if (c < s1) { s1 = c; e1 = y; }
            }
            if (e0 < 0 || e1 < 0) return 0;
            Vector3d a = (M.P[e0] - M.P[v]).Normalized, b = (M.P[e1] - M.P[v]).Normalized;
            if (a.Dot(b) > -0.95) return 0;
            d0 = (a - b).Normalized; return 1;
        }
        bool newton_step(int free, Vector3d d0, Vector3d d1, Vector3d d2, out Vector3d step)
        {
            step = Vector3d.Zero; Span<double> b = stackalloc double[3]; Span<double> A = stackalloc double[9]; Span<double> x = stackalloc double[3];
            Vector3d[] dir = { d0, d1, d2 }; var gv = new Vector3d(g[0], g[1], g[2]); double trace = 0;
            for (int i = 0; i < free; ++i) {
                b[i] = -dir[i].Dot(gv); var hd = new Vector3d(H[0, 0] * dir[i].x + H[0, 1] * dir[i].y + H[0, 2] * dir[i].z, H[1, 0] * dir[i].x + H[1, 1] * dir[i].y + H[1, 2] * dir[i].z, H[2, 0] * dir[i].x + H[2, 1] * dir[i].y + H[2, 2] * dir[i].z);
                for (int j = 0; j < free; ++j) A[3 * i + j] = dir[j].Dot(hd); trace += Math.Abs(A[4 * i]);
            }
            if (!(trace > 0) || double.IsInfinity(trace)) return false;
            for (double mu = 0; mu < 10; mu = mu == 0 ? 1e-3 : 10 * mu) {
                // Cholesky of A + mu trace I
                double m = mu * trace, l00 = A[0] + m; if (!(l00 > 0)) continue; l00 = Math.Sqrt(l00); double l10 = 0, l11 = 1, l20 = 0, l21 = 0, l22 = 1;
                if (free > 1) { l10 = A[3] / l00; l11 = A[4] + m - l10 * l10; if (!(l11 > 1e-12 * trace)) continue; l11 = Math.Sqrt(l11); }
                if (free > 2) { l20 = A[6] / l00; l21 = (A[7] - l20 * l10) / l11; l22 = A[8] + m - l20 * l20 - l21 * l21; if (!(l22 > 1e-12 * trace)) continue; l22 = Math.Sqrt(l22); }
                double y0 = b[0] / l00, y1 = free > 1 ? (b[1] - l10 * y0) / l11 : 0, y2 = free > 2 ? (b[2] - l20 * y0 - l21 * y1) / l22 : 0;
                x[2] = free > 2 ? y2 / l22 : 0; x[1] = free > 1 ? (y1 - l21 * x[2]) / l11 : 0; x[0] = (y0 - l10 * x[1] - l20 * x[2]) / l00;
                for (int i = 0; i < free; ++i) step += x[i] * dir[i];
                return step.IsFinite && step.Length > 0;
            }
            return false;
        }

        // ---- the rounds
        double length_of(int p, int q) => Length * 0.5 * (size[p] + size[q]);
        // edges (p < q), p in order, where a vertex changed since the last round (all: every edge)
        List<(double len, int p, int q)> edges(Func<int, int, double, bool> want, bool all)
        {
            var r = new List<(double, int, int)>();
            for (int p = 0; p < M.NV; ++p) {
                if (M.VT[p].N == 0) continue; stamp++; bool fresh = all || changed[p] >= round - 1;
                foreach (int t in M.VT[p].Span) for (int i = 0; i < 4; ++i) {
                    int q = M.V[4 * t + i]; if (q <= p || mark[q] == stamp) continue; mark[q] = stamp;
                    if (!fresh && changed[q] < round - 1) continue;
                    double len = M.P[p].Distance(M.P[q]); if (want(p, q, len)) r.Add((len, p, q));
                }
            }
            return r;
        }
        bool is_edge(int p, int q) { if (M.VT[p].N > M.VT[q].N) (p, q) = (q, p); foreach (int t in M.VT[p].Span) if (M.Has(t, q)) return true; return false; }

        // late rounds work only near the bad tets: the rest of a large mesh is good already, and every round over it costs as much as the first (147729: 40 of 50 rounds for less than 200 of 500,000 tets)
        public double NearOnlyBelow = 0; const int NearRings = 3;       // (the share of bad tets; 0: never. With a target energy of 10 the flat tets still fall in those rounds, 509314: 1,413 to 236 on the whole mesh, to 1,011 near the bad ones; with 7 they count as bad themselves)
        bool nearOnly; bool[] close = new bool[0];
        bool near(int v) => !nearOnly || v >= close.Length || close[v];       // (vertices made since then are near)
        bool near(int p, int q) => near(p) || near(q);
        bool near(int a, int b, int c, int d) => near(a) || near(b) || near(c) || near(d);
        public int NearRounds;
        void find_near(int bad)
        {
            nearOnly = bad > 0 && bad < NearOnlyBelow * M.Count; if (!nearOnly) return;
            NearRounds++; close = new bool[M.NV]; var now = new List<int>();
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1 && energy[t] >= TargetEnergy) for (int i = 0; i < 4; ++i) { int v = M.V[4 * t + i]; if (!close[v]) { close[v] = true; now.Add(v); } }
            for (int ring = 0; ring < NearRings; ++ring) {
                var next = new List<int>();
                foreach (int v in now) foreach (int t in M.VT[v].Span) for (int i = 0; i < 4; ++i) { int u = M.V[4 * t + i]; if (!close[u]) { close[u] = true; next.Add(u); } }
                now = next;
            }
        }

        void split_pass()
        {
            // the outside only has to exist (it keeps the border from crossing itself): its own edges are not split and may be longer
            var l = edges((p, q, len) => near(p, q) && len > 4.0 / 3 * length_of(p, q) && has_inside(p, q), true);
            foreach (var (_, p, q) in l.OrderByDescending(e => e.len).ThenBy(e => e.p).ThenBy(e => e.q)) if (is_edge(p, q)) split(p, q);
        }
        bool has_inside(int p, int q) { foreach (int t in M.VT[p].Span) if (M.Label[t] == 1 && M.Has(t, q)) return true; return false; }
        void collapse_pass()
        {
            for (int again = 0; again < 10; ++again) {
                long n = Collapses;
                foreach (var (_, p, q) in edges((p, q, len) => near(p, q) && (len < 0.8 * length_of(p, q) || len < 0.8 * Length && !has_inside(p, q)), again == 0 && round < 3).OrderBy(e => e.len).ThenBy(e => e.p).ThenBy(e => e.q).ToList()) {
                    if (M.VT[p].N == 0 || M.VT[q].N == 0 || !is_edge(p, q)) continue;
                    if (!collapse(p, q)) collapse(q, p);
                }
                round++;       // (what follows looks at what changed in this pass or the one before)
                if (Collapses - n < 0.01 * M.NV) break;
            }
        }
        double worst_around(int p, int q) { double e = 0; foreach (int t in M.VT[p].Span) if (M.Has(t, q)) e = Math.Max(e, energy[t]); return e; }
        void swap_pass()
        {
            foreach (var (_, p, q) in edges((p, q, len) => near(p, q) && worst_around(p, q) > 5, false).OrderByDescending(e => e.len).ThenBy(e => e.p).ThenBy(e => e.q).ToList()) if (is_edge(p, q)) swap(p, q);
            for (int t = 0, n = M.NT; t < n; ++t) if (M.Alive(t) && energy[t] > 5 && near(M.V[4 * t], M.V[4 * t + 1], M.V[4 * t + 2], M.V[4 * t + 3])) for (int f = 0; f < 4 && M.Alive(t); ++f) if (swap_face(t, f)) break;
        }
        void smooth_pass() { for (int v = 0; v < M.NV; ++v) if (M.VT[v].N > 0 && changed[v] >= round - 1 && near(v)) smooth(v); }

        double worst(out int bad, out int inside)
        {
            double w = 0; bad = inside = 0;
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1) { inside++; w = Math.Max(w, energy[t]); if (energy[t] >= TargetEnergy) bad++; }
            return w;
        }

        /// <summary>
        /// Points and edges where the border is not a surface (crossing or touching inputs): the tets of a tube of radius r around them become inside. First no tet may hold two such
        /// places (edges between them are halved), then every edge that leaves the tube is cut at r. The rim of the tube crosses the old border like a cut through a surface,
        /// so the new border is a surface there.
        /// </summary>
        public int Repair(double r) { ThinGuard g = Guard; Guard = null; int n = repair(r); Guard = g; if (guarded) Guard.Attach(3 * Eps); return n; }
        int repair(double r)
        {
            int total = 0;
            for (int k = 0; k < 10; ++k, r *= 0.7) {
                var bad = new HashSet<int>(); var near = new Dictionary<int, List<int>>();
                for (int v = 0; v < M.NV; ++v) if (M.VT[v].N > 0 && on_border(v)) { border_star(v, starU); if (!is_disc(starU)) bad.Add(v); }
                if (bad.Count == 0) return total;
                total += bad.Count;
                void link(int a, int b) { if (!near.TryGetValue(a, out var l)) near[a] = l = new List<int>(); if (!l.Contains(b)) l.Add(b); }
                foreach (int v in bad.OrderBy(v => v).ToList()) { border_star(v, starU); foreach (var g in starU.GroupBy(e => e.x)) if (g.Count() > 1) { link(v, g.Key); link(g.Key, v); bad.Add(g.Key); } }
                bool linked(int a, int b) => near.TryGetValue(a, out var l) && l.Contains(b);
                List<(int p, int q)> at_bad(Func<int, int, bool> want)
                {
                    var set = new HashSet<(int, int)>();
                    foreach (int v in bad) foreach (int t in M.VT[v].Span) for (int i = 0; i < 4; ++i) { int u = M.V[4 * t + i]; if (u != v && want(v, u)) set.Add(bad.Contains(u) ? (Math.Min(u, v), Math.Max(u, v)) : (v, u)); }
                    return set.OrderBy(e => e).ToList();
                }
                // three bad edges around one face: halve one of them
                foreach (int v in bad.OrderBy(v => v).ToList()) if (near.TryGetValue(v, out var l)) foreach (int a in l.ToList()) foreach (int b in near[a].ToList()) if (v < a && a < b && linked(b, v) && linked(a, v) && linked(a, b)) {
                    int m = split_at(a, b, 0.5 * (M.P[a] + M.P[b])); if (m < 0) continue;
                    near[a].Remove(b); near[b].Remove(a); link(a, m); link(m, a); link(b, m); link(m, b); bad.Add(m);
                }
                foreach (var (p, q) in at_bad((a, b) => bad.Contains(b) && !linked(a, b))) if (is_edge(p, q)) split(p, q);
                double out_of(int v, int x)
                {
                    double d = M.P[v].Distance(M.P[x]);
                    if (near.TryGetValue(v, out var l)) foreach (int u in l) d = Math.Min(d, new Segment3d(M.P[v], M.P[u]).DistanceSquared(M.P[x]) is double s ? Math.Sqrt(s) : d);
                    return d;
                }
                for (int again = 0; again < 5; ++again) {
                    var cut = at_bad((v, x) => !bad.Contains(x) && out_of(v, x) > 1.01 * r); if (cut.Count == 0) break;
                    foreach (var (v, x) in cut) if (is_edge(v, x)) split_at(v, x, M.P[v] + (r / M.P[v].Distance(M.P[x])) * (M.P[x] - M.P[v]));
                }
                foreach (int v in bad) foreach (int t in M.VT[v].Span) if (M.Label[t] != 1) { M.Label[t] = 1; set_energy(t); for (int i = 0; i < 4; ++i) changed[M.V[4 * t + i]] = round; }
            }
            return total;
        }

        static double least_angle(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Vector3d[] p = { a, b, c, d }, n = new Vector3d[4]; double least = 180;
            for (int i = 0; i < 4; ++i) { Vector3d q = p[(i + 1) % 4]; n[i] = (p[(i + 2) % 4] - q).Cross(p[(i + 3) % 4] - q).Normalized; if (n[i].Dot(p[i] - q) < 0) n[i] = -n[i]; }
            for (int i = 0; i < 4; ++i) for (int j = 0; j < i; ++j) least = Math.Min(least, 180 - Vector3d.AngleD(n[i], n[j]));
            return least;
        }
        // the inside tets with a dihedral angle below 15 degrees, for the log
        int flat()
        {
            int n = 0;
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1 && least_angle(M.P[M.V[4 * t]], M.P[M.V[4 * t + 1]], M.P[M.V[4 * t + 2]], M.P[M.V[4 * t + 3]]) < 15) n++;
            return n;
        }
        // where the time of the rounds goes, for the log: split, collapse, swap, smooth, and in all of them the envelope and the search for the nearest input triangle
        readonly long[] ticks = new long[6];
        void timed(int what, Action pass) { long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); pass(); ticks[what] += System.Diagnostics.Stopwatch.GetTimestamp() - t0; }
        public string Times() { string s(int i) => (ticks[i] / (double)System.Diagnostics.Stopwatch.Frequency).ToString("F1"); return $"split {s(0)}, collapse {s(1)}, swap {s(2)}, smooth {s(3)} s; of these envelope {s(4)}, nearest {s(5)} s"; }
        void trace(string pass) { if (Bits) Log($"      {pass}: bits {M.Bits()}, asked {EnvelopeAsked}, refused {EnvelopeRefused}, at rims {(Guard == null ? 0 : Guard.Refused)}"); }
        public void Run()
        {
            collapse_pass(); swap_pass(); round++;
            double last = worst(out int bad, out int inside); Log($"    start: {M.Count} tets, {inside} inside, worst energy {last:G4}, {bad} above {TargetEnergy}");
            int lastBad = bad, still = 0, atStart = M.Count; double leastWorst = last; int leastBad = bad;
            for (Rounds = 1; Rounds <= MaxRounds; ++Rounds) {
                timed(0, split_pass); trace("split"); timed(1, collapse_pass); trace("collapse"); timed(2, swap_pass); trace("swap"); round++; timed(3, smooth_pass); round++;
                double w = worst(out bad, out inside);
                Log($"    round {Rounds}: {M.Count} tets, {inside} inside, worst energy {w:G4}, {bad} above {TargetEnergy}; splits {Splits}, collapses {Collapses}, swaps {Swaps} {FaceSwaps}, moves {Moves}, envelope refused {EnvelopeRefused} of {EnvelopeAsked}{(Diagnose ? $", flat {flat()}" : "")}{(Bits ? " | bits " + M.Bits() : "")}");
                if (w < TargetEnergy) break;
                if (M.Count > Math.Max(MaxTets, 3 * atStart)) throw new EnvelopeMesher.TooManyTets("they were improved");
                find_near(bad); bool stuck = w > 0.9 * last && bad > 0.9 * lastBad; if (stuck || GrowAtOnce) set_sizes(stuck);
                last = w; lastBad = bad;
                // (thin places may need tets smaller than the smallest edge asked for: no better for 15 rounds, and closing gaps did not help either)
                if (w < 0.95 * leastWorst || bad < 0.95 * leastBad) { still = 0; leastWorst = Math.Min(w, leastWorst); leastBad = Math.Min(bad, leastBad); } else if (++still >= 15 && Rounds > 21) break;
                if (Rounds >= 20 && Rounds % 10 == 0) { int n = close_gaps(); if (n > 0) { Filled += n; int r = Repair(0.2 * Eps); Log($"    gaps narrower than the envelope closed: {n} tets, {r} places repaired"); } }
            }
            nearOnly = false; coarsen(); diagnose();
        }
        void diagnose()
        {
            int n = 0;
            for (int t = 0; t < M.NT && n < 12; ++t) if (M.Alive(t) && M.Label[t] == 1 && energy[t] > 1.5 * TargetEnergy) {
                n++; string l = $"      tet {t} E {energy[t]:G3} (";
                for (int i = 0; i < 4; ++i) {
                    int v = M.V[4 * t + i]; bool b = on_border(v); border_star(v, starU); int free = b ? free_directions(v, starU, out _, out _) : 3;
                    double wi = 0, wo = 0; foreach (int s in M.VT[v].Span) if (M.Label[s] == 1) wi = Math.Max(wi, energy[s]); else wo = Math.Max(wo, energy[s]);
                    l += $"{v} {(b ? "border" : "in")}{(b && !is_disc(starU) ? "!" : "")} free {free} size {size[v]:G2} in {wi:G3} out {wo:G3}; ";
                }
                l += ") edges/eps"; for (int i = 0; i < 4; ++i) for (int j = 0; j < i; ++j) l += $" {M.P[M.V[4 * t + i]].Distance(M.P[M.V[4 * t + j]]) / Eps:G3}";
                Log(l);
            }
        }
        // where the edges had to be small on the way, they may be long again as long as the energy stays below KeepBelow
        void coarsen()
        {
            for (int v = 0; v < M.NV; ++v) size[v] = 1;
            for (int k = 0; k < 3; ++k) { long n = Collapses; round += 2; for (int v = 0; v < M.NV; ++v) changed[v] = round; collapse_pass(); swap_pass(); round++; smooth_pass(); round++; if (Collapses - n < 0.02 * M.NV) break; }
            Log($"    coarsened: {M.Count} tets, worst energy {worst(out int bad, out int inside):G4}, {inside} inside, {bad} above {TargetEnergy}{(Diagnose ? $", flat {flat()}" : "")}");
        }
        /// <summary>
        /// Bad tets that stay bad have all corners on the border: gaps and tunnels narrower than the envelope, mostly from parts that cross. The border cannot change its topology by
        /// the other steps, so the outside tets close to them (all faces within Eps of the input, all corners within Eps of the bad tet) become inside. Counted in Filled.
        /// </summary>
        int close_gaps()
        {
            var flip = new SortedSet<int>(); var bad = new List<int>();
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1 && energy[t] >= TargetEnergy) { bool all = true; for (int i = 0; i < 4; ++i) all &= on_border(M.V[4 * t + i]); if (all) bad.Add(t); }
            foreach (int t in bad) {
                var seen = new HashSet<int>(); var todo = new Stack<int>(); Vector3d c = M.Centroid(t);
                double reach = Eps; for (int i = 0; i < 4; ++i) { reach = Math.Max(reach, Eps + c.Distance(M.P[M.V[4 * t + i]])); todo.Push(M.V[4 * t + i]); seen.Add(M.V[4 * t + i]); }
                if (reach > 3 * Eps) continue;
                while (todo.Count > 0) {
                    int v = todo.Pop();
                    foreach (int s in M.VT[v].Span) {
                        if (M.Label[s] == 1 || flip.Contains(s)) continue;
                        int o = 4 * s; bool near = true; for (int i = 0; i < 4; ++i) near &= M.P[M.V[o + i]].Distance(c) <= reach;
                        for (int f = 0; f < 4 && near; ++f) near = within(M.V[o + TetComplex.F[3 * f]], M.V[o + TetComplex.F[3 * f + 1]], M.V[o + TetComplex.F[3 * f + 2]]);
                        if (!near) continue;
                        flip.Add(s); for (int i = 0; i < 4; ++i) if (seen.Add(M.V[o + i])) todo.Push(M.V[o + i]);
                    }
                }
            }
            foreach (int s in flip) { M.Label[s] = 1; set_energy(s); for (int i = 0; i < 4; ++i) changed[M.V[4 * s + i]] = round; }
            return flip.Count;
        }
        public int Filled { get; private set; }
        // where the tets are good again, larger edges in every round: else the fine places of all earlier rounds stay as long as the number of bad tets falls (99029: 957,000 tets for 511 bad ones).
        // Smaller ones around the bad tets if nothing gets better
        void set_sizes(bool smaller)
        {
            var at = new List<int>(); stamp++;
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1 && energy[t] >= TargetEnergy) for (int i = 0; i < 4; ++i) { int v = M.V[4 * t + i]; if (mark2[v] != stamp) { mark2[v] = stamp; at.Add(v); } }
            int s0 = stamp;
            for (int v = 0; v < M.NV; ++v) if (M.VT[v].N > 0 && mark2[v] != s0 && near(v)) size[v] = Math.Min(1, 1.5 * size[v]);
            double least = Eps / Length;
            if (smaller) foreach (int v in at) size[v] = Math.Max(least, 0.5 * size[v]);
            // graded: a neighbour at distance x may be larger by x
            var queue = new PriorityQueue<int, (double, int)>(); foreach (int v in at) queue.Enqueue(v, (size[v], v));
            while (queue.TryDequeue(out int v, out var key)) {
                if (key.Item1 > size[v]) continue;
                foreach (int t in M.VT[v].Span) for (int i = 0; i < 4; ++i) { int u = M.V[4 * t + i]; double s = size[v] + 0.5 * M.P[u].Distance(M.P[v]) / Length; if (s < size[u] && near(u)) { size[u] = s; queue.Enqueue(u, (s, u)); } }
            }
        }
    }
}
