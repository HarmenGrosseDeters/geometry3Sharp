using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Recuts the flat parts of a closed surface before it is tetrahedralized (#3297, docs/internal/design/TET_KEEP_SURFACE.md): Delaunay flips of edges whose two
    /// triangles are flat within a tolerance (C. L. Lawson 1977), and longest-edge splits of needle triangles (M.-C. Rivara 1997). Thin triangles inside a flat
    /// face otherwise force their edges on the tets. The surface moves by at most the tolerance per flip, and the volume of a part changes by at most MaxVolumeChange of it; the caller checks that no faces cross
    /// afterwards. Basic arithmetic and square roots only: the same result on every platform.
    /// </summary>
    internal sealed class TetSurfaceRecut
    {
        public readonly List<Vector3d> Vertices;
        public readonly List<Index3i> Triangles;
        readonly Dictionary<(int, int), List<int>> edges = new Dictionary<(int, int), List<int>>();
        readonly Queue<(int, int)> queue = new Queue<(int, int)>();
        readonly HashSet<(int, int)> queued = new HashSet<(int, int)>();
        readonly double tolerance;
        // per vertex its part (triangles joined by vertices) and per part the volume its flips may still change: a plate about as thin as the tolerance passes the test for flat
        // across its edges, and flips there would take a share of it away
        internal readonly List<int> part = new List<int>(); readonly double[] volumeLeft;
        internal const double MaxVolumeChange = 1e-5;
        public int Flips { get; private set; }
        public int Splits { get; private set; }

        public TetSurfaceRecut(IEnumerable<Vector3d> vertices, IEnumerable<Index3i> triangles, double tolerance, double maxVolumeChange = MaxVolumeChange)
        {
            Vertices = vertices.ToList(); Triangles = triangles.ToList(); this.tolerance = tolerance;
            for (int t = 0; t < Triangles.Count; ++t) foreach (var e in edges_of(Triangles[t])) add(e, t);
            for (int i = 0; i < Vertices.Count; ++i) part.Add(i);
            int root(int i) { while (part[i] != i) i = part[i] = part[part[i]]; return i; }
            foreach (Index3i t in Triangles) { int a = root(t.a); part[root(t.b)] = a; part[root(t.c)] = a; }
            for (int i = 0; i < part.Count; ++i) part[i] = root(i);
            // (relative to a vertex of the part, so that coordinates far from the origin cancel)
            volumeLeft = new double[part.Count];
            foreach (Index3i t in Triangles) { Vector3d o = Vertices[part[t.a]]; volumeLeft[part[t.a]] += (Vertices[t.a] - o).Dot((Vertices[t.b] - o).Cross(Vertices[t.c] - o)) / 6; }
            for (int i = 0; i < volumeLeft.Length; ++i) volumeLeft[i] = maxVolumeChange * Math.Abs(volumeLeft[i]);
        }

        static (int, int) key(int a, int b) { return a < b ? (a, b) : (b, a); }
        static (int, int)[] edges_of(Index3i t) { return new[] { key(t.a, t.b), key(t.b, t.c), key(t.c, t.a) }; }
        void add((int, int) e, int t) { if (!edges.TryGetValue(e, out List<int> l)) edges[e] = l = new List<int>(); l.Add(t); }
        void enqueue(int a, int b) { var e = key(a, b); if (queued.Add(e)) queue.Enqueue(e); }
        static bool directed(Index3i t, int a, int b) { return (t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b); }
        static int third(Index3i t, int a, int b) { return t.a != a && t.a != b ? t.a : t.b != a && t.b != b ? t.b : t.c; }
        Vector3d normal(int a, int b, int c) { return (Vertices[b] - Vertices[a]).Cross(Vertices[c] - Vertices[a]); }
        double length((int, int) e) { return (Vertices[e.Item1] - Vertices[e.Item2]).Length; }

        void replace(int t, Index3i tri)
        {
            if (t == Triangles.Count) Triangles.Add(tri);
            else { foreach (var e in edges_of(Triangles[t])) edges[e].Remove(t); Triangles[t] = tri; }
            foreach (var e in edges_of(tri)) add(e, t);
        }

        /// <summary> flips every edge of a flat part until it is Delaunay in its plane </summary>
        public void Flip()
        {
            foreach (var e in edges.Keys.OrderBy(e => e)) enqueue(e.Item1, e.Item2);
            drain();
        }

        void drain()
        {
            for (long budget = 100L * Triangles.Count; queue.Count > 0 && budget > 0;) {
                var e = queue.Dequeue(); queued.Remove(e);
                if (try_flip(e.Item1, e.Item2)) --budget;
            }
            queue.Clear(); queued.Clear();
        }

        bool try_flip(int a, int b)
        {
            if (!edges.TryGetValue((a, b), out List<int> ts) || ts.Count != 2) return false;
            int t0 = ts[0], t1 = ts[1];
            if (!directed(Triangles[t0], a, b)) { int x = t0; t0 = t1; t1 = x; }
            if (!directed(Triangles[t0], a, b) || !directed(Triangles[t1], b, a)) return false;
            int c = third(Triangles[t0], a, b), d = third(Triangles[t1], a, b);
            // flat: the far corner of the smaller triangle is within the tolerance of the plane of the larger one
            Vector3d n0 = normal(a, b, c), n1 = normal(b, a, d); bool first = n0.Length >= n1.Length; Vector3d n = first ? n0 : n1; double nl = n.Length;
            if (!(nl > 0) || !(Math.Abs(n.Dot(Vertices[first ? d : c] - Vertices[a])) <= tolerance * nl)) return false;
            if (c == d || (edges.TryGetValue(key(c, d), out List<int> cd) && cd.Count > 0)) return false;
            if (!(normal(a, d, c).Dot(n) > 0) || !(normal(d, b, c).Dot(n) > 0)) return false;       // the quad is not convex
            // not Delaunay: the angles at c and d add up to more than 180 degrees, the sine of the sum is negative
            Vector3d u = Vertices[a] - Vertices[c], v = Vertices[b] - Vertices[c], r = Vertices[a] - Vertices[d], s = Vertices[b] - Vertices[d];
            double sum = u.Cross(v).Length * r.Dot(s) + u.Dot(v) * r.Cross(s).Length;
            if (!(sum < -1e-9 * u.Length * v.Length * r.Length * s.Length)) return false;
            double change = Math.Abs(normal(a, b, c).Dot(Vertices[d] - Vertices[a])) / 6;                // the tet between the old and the new pair of triangles
            if (!(change <= volumeLeft[part[a]])) return false;
            volumeLeft[part[a]] -= change;
            replace(t0, new Index3i(a, d, c)); replace(t1, new Index3i(d, b, c));
            enqueue(a, d); enqueue(d, b); enqueue(b, c); enqueue(c, a);
            ++Flips;
            return true;
        }

        /// <summary>
        /// Splits long edges at their middle until no triangle's longest edge is more than ratio times its shortest, or maxSplits is reached (false). The split
        /// edge is the end of the longest-edge path of the triangle; flat neighbours are flipped after each split.
        /// </summary>
        public bool SplitNeedles(double ratio, int maxSplits)
        {
            for (bool again = true; again;) {
                again = false;
                for (int t = 0; t < Triangles.Count; ++t)
                    while (needle(Triangles[t], ratio)) {
                        if (Splits >= maxSplits) return false;
                        var e = longest(Triangles[t]);
                        for (int cur = t, step = 0; step < Triangles.Count; ++step) {
                            List<int> ts = edges[e]; if (ts.Count != 2) break;
                            int o = ts[0] == cur ? ts[1] : ts[0]; var eo = longest(Triangles[o]);
                            if (eo == e || !(length(eo) > length(e))) break;
                            e = eo; cur = o;
                        }
                        if (!split(e.Item1, e.Item2)) break;
                        again = true;
                    }
            }
            return true;
        }
        bool needle(Index3i t, double ratio)
        {
            double lo = double.MaxValue, hi = 0;
            foreach (var e in edges_of(t)) { double l = length(e); lo = Math.Min(lo, l); hi = Math.Max(hi, l); }
            return hi > ratio * lo;
        }
        (int, int) longest(Index3i t)
        {
            var best = (-1, -1); double l = -1;
            foreach (var e in edges_of(t)) { double x = length(e); if (x > l || (x == l && e.CompareTo(best) < 0)) { l = x; best = e; } }
            return best;
        }
        bool split(int a, int b)
        {
            int[] ts = edges[(a, b)].ToArray(); int m = Vertices.Count;
            if (ts.Length != 2) return false;
            Vertices.Add(0.5 * (Vertices[a] + Vertices[b])); part.Add(part[a]);
            foreach (int t in ts) {
                Index3i old = Triangles[t]; int c = third(old, a, b); bool ab = directed(old, a, b); int u = ab ? a : b, v = ab ? b : a;
                replace(t, new Index3i(u, m, c)); replace(Triangles.Count, new Index3i(m, v, c));
                enqueue(u, c); enqueue(v, c); enqueue(m, c);
            }
            enqueue(a, m); enqueue(m, b);
            ++Splits; drain();
            return true;
        }
    }
}
