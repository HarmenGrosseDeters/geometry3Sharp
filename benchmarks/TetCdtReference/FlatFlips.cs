using System;
using System.Collections.Generic;

namespace TetCdtReference
{
    /// <summary>
    /// Flips the edges between two triangles that lie in one plane up to a tolerance to the Delaunay choice of that plane (Lawson 1977). An input
    /// file cuts its flat faces into arbitrary, often very thin triangles; the exact mesher would keep each of their edges (#3297).
    /// Vertices and creases stay; the surface moves by at most the tolerance per flip.
    /// </summary>
    static class FlatFlips
    {
        public static int Run(List<double[]> p, List<(int, int, int)> tris, double relTol)
        {
            var lo = new[] { double.MaxValue, double.MaxValue, double.MaxValue }; var hi = new[] { double.MinValue, double.MinValue, double.MinValue };
            foreach (var q in p) for (int k = 0; k < 3; k++) { lo[k] = Math.Min(lo[k], q[k]); hi[k] = Math.Max(hi[k], q[k]); }
            double diag = Len(Sub(hi, lo)), tol = relTol * diag;
            var edges = new Dictionary<(int, int), List<int>>();
            for (int t = 0; t < tris.Count; t++) foreach (var e in Edges(tris[t])) Add(edges, e, t);
            var queue = new Queue<(int, int)>(); var queued = new HashSet<(int, int)>();
            foreach (var e in new SortedSet<(int, int)>(edges.Keys)) { queue.Enqueue(e); queued.Add(e); }
            int flips = 0;
            while (queue.Count > 0 && flips < 100 * tris.Count)
            {
                var e = queue.Dequeue(); queued.Remove(e);
                if (!edges.TryGetValue(e, out var ts) || ts.Count != 2) continue;
                int t0 = ts[0], t1 = ts[1];
                if (!Directed(tris[t0], e.Item1, e.Item2)) (t0, t1) = (t1, t0);
                if (!Directed(tris[t0], e.Item1, e.Item2) || !Directed(tris[t1], e.Item2, e.Item1)) continue;   // not consistently oriented
                int a = e.Item1, b = e.Item2, c = Third(tris[t0], a, b), d = Third(tris[t1], a, b);
                if (c == d || edges.TryGetValue(Key(c, d), out var cd) && cd.Count > 0) continue;
                double[] n0 = Normal(p[a], p[b], p[c]), n1 = Normal(p[b], p[a], p[d]);
                bool big0 = Len(n0) >= Len(n1); var n = big0 ? n0 : n1; double nl = Len(n);
                if (!(nl > 0) || !(Math.Abs(Dot(n, Sub(p[big0 ? d : c], p[a]))) <= tol * nl)) continue;           // not flat
                if (!(Dot(Normal(p[a], p[d], p[c]), n) > 0) || !(Dot(Normal(p[d], p[b], p[c]), n) > 0)) continue; // the quad is not convex
                if (!(Angle(p[c], p[a], p[b]) + Angle(p[d], p[a], p[b]) > Math.PI + 1e-9)) continue;              // Delaunay already
                foreach (var x in Edges(tris[t0])) edges[x].Remove(t0);
                foreach (var x in Edges(tris[t1])) edges[x].Remove(t1);
                tris[t0] = (a, d, c); tris[t1] = (d, b, c);
                foreach (var x in Edges(tris[t0])) Add(edges, x, t0);
                foreach (var x in Edges(tris[t1])) Add(edges, x, t1);
                foreach (var x in new[] { Key(a, d), Key(d, b), Key(b, c), Key(c, a) }) if (queued.Add(x)) queue.Enqueue(x);
                flips++;
            }
            return flips;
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
