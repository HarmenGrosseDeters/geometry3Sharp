using System;
using System.Collections.Generic;

namespace TetCdtReference
{
    /// <summary>
    /// Flips the edges between two triangles that lie in one plane up to a tolerance to the Delaunay choice of that plane (Lawson 1977). An input
    /// file cuts its flat faces into arbitrary, often very thin triangles; the exact mesher would keep each of their edges (#3297).
    /// Vertices and creases stay; the surface moves by at most the tolerance per flip.
    /// </summary>
    sealed class FlatFlips
    {
        readonly List<double[]> p; readonly List<(int, int, int)> tris; readonly double tol, diag;
        readonly Dictionary<(int, int), List<int>> edges = new Dictionary<(int, int), List<int>>();
        readonly Queue<(int, int)> queue = new Queue<(int, int)>(); readonly HashSet<(int, int)> queued = new HashSet<(int, int)>();
        public int Flips, Splits;
        /// <summary>The largest height of a flipped quad (relative to the diagonal): the surface moves at most this far in one flip.</summary>
        public double MaxHeight;

        public FlatFlips(List<double[]> p, List<(int, int, int)> tris, double relTol)
        {
            this.p = p; this.tris = tris;
            var lo = new[] { double.MaxValue, double.MaxValue, double.MaxValue }; var hi = new[] { double.MinValue, double.MinValue, double.MinValue };
            foreach (var q in p) for (int k = 0; k < 3; k++) { lo[k] = Math.Min(lo[k], q[k]); hi[k] = Math.Max(hi[k], q[k]); }
            diag = Len(Sub(hi, lo)); tol = relTol * diag;
            for (int t = 0; t < tris.Count; t++) foreach (var e in Edges(tris[t])) Add(edges, e, t);
        }

        public void FlipAll()
        {
            foreach (var e in new SortedSet<(int, int)>(edges.Keys)) Enqueue(e);
            Drain();
        }
        void Enqueue((int, int) e) { if (queued.Add(e)) queue.Enqueue(e); }
        void Drain()
        {
            for (int budget = 100 * tris.Count; queue.Count > 0 && budget > 0;)
            {
                var e = queue.Dequeue(); queued.Remove(e);
                if (!Quad(e, out int t0, out int t1, out int a, out int b, out int c, out int d, out var n)) continue;
                if (c == d || edges.TryGetValue(Key(c, d), out var cd) && cd.Count > 0) continue;
                if (!(Dot(Normal(p[a], p[d], p[c]), n) > 0) || !(Dot(Normal(p[d], p[b], p[c]), n) > 0)) continue; // the quad is not convex
                if (!(Angle(p[c], p[a], p[b]) + Angle(p[d], p[a], p[b]) > Math.PI + 1e-9)) continue;              // Delaunay already
                double[] n0 = Normal(p[a], p[b], p[c]), n1 = Normal(p[b], p[a], p[d]); bool big = Len(n0) >= Len(n1);
                MaxHeight = Math.Max(MaxHeight, Math.Abs(Dot(n, Sub(p[big ? d : c], p[a]))) / Len(n) / diag);
                Replace(t0, (a, d, c)); Replace(t1, (d, b, c));
                foreach (var x in new[] { Key(a, d), Key(d, b), Key(b, c), Key(c, a) }) Enqueue(x);
                Flips++; budget--;
            }
        }
        // the two triangles (a, b, c) and (b, a, d) at an edge, if they are flat within the tolerance; n: the normal of the larger one
        bool Quad((int, int) e, out int t0, out int t1, out int a, out int b, out int c, out int d, out double[] n)
        {
            t0 = t1 = c = d = -1; n = null; a = e.Item1; b = e.Item2;
            if (!edges.TryGetValue(e, out var ts) || ts.Count != 2) return false;
            t0 = ts[0]; t1 = ts[1];
            if (!Directed(tris[t0], a, b)) (t0, t1) = (t1, t0);
            if (!Directed(tris[t0], a, b) || !Directed(tris[t1], b, a)) return false;   // not consistently oriented
            c = Third(tris[t0], a, b); d = Third(tris[t1], a, b);
            double[] n0 = Normal(p[a], p[b], p[c]), n1 = Normal(p[b], p[a], p[d]);
            bool big0 = Len(n0) >= Len(n1); n = big0 ? n0 : n1; double nl = Len(n);
            return nl > 0 && Math.Abs(Dot(n, Sub(p[big0 ? d : c], p[a]))) <= tol * nl;
        }
        void Replace(int t, (int, int, int) tri)
        {
            if (t == tris.Count) tris.Add(tri);
            else { foreach (var x in Edges(tris[t])) edges[x].Remove(t); tris[t] = tri; }
            foreach (var x in Edges(tri)) Add(edges, x, t);
        }

        /// <summary>
        /// Splits long edges at their midpoint until no triangle has a longest edge above ratio times its shortest one (long thin parts give needle
        /// tets no point inside can cure). The edge to split is the end of the triangle's longest-edge path (Rivara 1997); flat neighbours are
        /// flipped after each split. New edges are at least ratio / 2 times as long as the short edge that asked for them, so it ends without
        /// a size limit. No point leaves the input surface (up to the flip tolerance).
        /// </summary>
        public void Refine(double ratio, int maxSplits)
        {
            Splits = 0;
            for (bool again = true; again;)
            {
                again = false;
                for (int t = 0; t < tris.Count; t++)
                    for (int guard = 0; guard < 1000 && Splits < maxSplits && Needle(tris[t], ratio); guard++)
                    {
                        var e = Longest(tris[t]);
                        for (int cur = t, step = 0; step < tris.Count; step++)
                        {
                            var ts = edges[e]; if (ts.Count != 2) break;
                            int o = ts[0] == cur ? ts[1] : ts[0]; var eo = Longest(tris[o]);
                            if (eo == e || !(Length(eo) > Length(e))) break;
                            e = eo; cur = o;
                        }
                        if (!Split(e)) break;
                        again = true;
                    }
            }
        }
        bool Needle((int, int, int) t, double ratio)
        {
            double lo = double.MaxValue, hi = 0;
            foreach (var e in Edges(t)) { double l = Length(e); lo = Math.Min(lo, l); hi = Math.Max(hi, l); }
            return hi > ratio * lo;
        }
        double Length((int, int) e) { return Len(Sub(p[e.Item1], p[e.Item2])); }
        (int, int) Longest((int, int, int) t)
        {
            var best = (-1, -1); double l = -1;
            foreach (var e in Edges(t)) { double x = Length(e); if (x > l || x == l && e.CompareTo(best) < 0) { l = x; best = e; } }
            return best;
        }
        bool Split((int, int) e)
        {
            int a = e.Item1, b = e.Item2, m = p.Count; var ts = edges[e].ToArray();
            if (ts.Length != 2) return false;
            p.Add(new[] { 0.5 * (p[a][0] + p[b][0]), 0.5 * (p[a][1] + p[b][1]), 0.5 * (p[a][2] + p[b][2]) });
            foreach (int t in ts)
            {
                var old = tris[t]; int c = Third(old, a, b); bool ab = Directed(old, a, b); int u = ab ? a : b, v = ab ? b : a;
                Replace(t, (u, m, c)); Replace(tris.Count, (m, v, c));
                Enqueue(Key(u, c)); Enqueue(Key(v, c)); Enqueue(Key(m, c));
            }
            Enqueue(Key(a, m)); Enqueue(Key(m, b));
            Splits++; Drain();
            return true;
        }

        public static double Volume(List<double[]> p, List<(int, int, int)> tris)
        {
            double v = 0; foreach (var (a, b, c) in tris) v += Dot(Sub(p[a], p[0]), Cross(Sub(p[b], p[0]), Sub(p[c], p[0]))) / 6;
            return v;
        }

        static (int, int) Key(int a, int b) { return a < b ? (a, b) : (b, a); }
        static (int, int)[] Edges((int, int, int) t) { return new[] { Key(t.Item1, t.Item2), Key(t.Item2, t.Item3), Key(t.Item3, t.Item1) }; }
        static void Add(Dictionary<(int, int), List<int>> m, (int, int) e, int t) { if (!m.TryGetValue(e, out var l)) m[e] = l = new List<int>(); l.Add(t); }
        static bool Directed((int, int, int) t, int a, int b) { return t.Item1 == a && t.Item2 == b || t.Item2 == a && t.Item3 == b || t.Item3 == a && t.Item1 == b; }
        static int Third((int, int, int) t, int a, int b) { return t.Item1 != a && t.Item1 != b ? t.Item1 : t.Item2 != a && t.Item2 != b ? t.Item2 : t.Item3; }
        static double[] Sub(double[] a, double[] b) { return new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] }; }
        static double Dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
        static double Len(double[] a) { return Math.Sqrt(Dot(a, a)); }
        static double[] Cross(double[] a, double[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }
        static double[] Normal(double[] a, double[] b, double[] c) { return Cross(Sub(b, a), Sub(c, a)); }
        static double Angle(double[] at, double[] u, double[] v) { var x = Sub(u, at); var y = Sub(v, at); return Math.Atan2(Len(Cross(x, y)), Dot(x, y)); }
    }
}
