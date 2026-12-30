using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace gs
{
    /// <summary>
    /// Delaunay tetrahedralization of exact points by incremental insertion (Bowyer 1981, Watson 1981), for <see cref="ExactMeshTetCdt"/>. Four far
    /// points (0 to 3) make a tetrahedron around the input, so every input face has a cell on both sides. Cospherical points: the cavity is the
    /// set of cells whose sphere strictly contains the new point, so the insertion order decides.
    /// </summary>
    internal sealed class TetCdtDelaunay
    {
        public const int Far = 4;
        public readonly List<TetCdtPoint> Points = new List<TetCdtPoint>();
        /// <summary> positively oriented; the order depends only on the insertion order </summary>
        public List<int[]> Cells { get { return list.Where(c => c != null).ToList(); } }
        // removed cells leave a null, squeezed out when they are half of the list: an insertion costs its cavity, not the whole list
        readonly List<int[]> list = new List<int[]>(); readonly Dictionary<int[], int> place = new Dictionary<int[], int>();
        readonly Dictionary<(int, int, int), int[][]> adjacent = new Dictionary<(int, int, int), int[][]>();
        readonly Dictionary<(int, int), int> edges = new Dictionary<(int, int), int>();
        int[] last; readonly Action<long> visited;

        /// <summary> the points (integers) in the given order; point i of the list is Points[i + Far]. visited: told the number of cells an insertion looks at, may throw </summary>
        public TetCdtDelaunay(IReadOnlyList<TetCdtPoint> pts, bool reversed, Action<long> visited = null)
        {
            this.visited = visited;
            BigInteger lo = pts[0].P.X, hi = lo;
            foreach (TetCdtPoint p in pts) for (int k = 0; k < 3; ++k) { if (p.P[k] < lo) lo = p.P[k]; if (p.P[k] > hi) hi = p.P[k]; }
            BigInteger span = BigInteger.Max(1, hi - lo) * 1000000, c = BigInteger.Divide(lo + hi, 2);
            void AddFar(BigInteger x, BigInteger y, BigInteger z) { Points.Add(new TetCdtPoint(ExactPoint3.FromInteger(x, y, z))); }
            AddFar(c - span, c - span, c - span); AddFar(c + 4 * span, c - span, c - span); AddFar(c - span, c + 4 * span, c - span); AddFar(c - span, c - span, c + 4 * span);
            Points.AddRange(pts);
            last = oriented(0, 1, 2, 3);
            append(last);
            if (reversed) for (int i = pts.Count - 1; i >= 0; --i) insert(i + Far); else for (int i = 0; i < pts.Count; ++i) insert(i + Far);
        }

        public void Add(TetCdtPoint p) { Points.Add(p); insert(Points.Count - 1); }
        public bool IsEdge(int a, int b) { return edges.ContainsKey(EdgeKey(a, b)); }

        public static (int, int) EdgeKey(int a, int b) { return a < b ? (a, b) : (b, a); }
        public static (int, int, int) FaceKey(int a, int b, int c)
        {
            if (a > b) (a, b) = (b, a);
            if (b > c) (b, c) = (c, b);
            if (a > b) (a, b) = (b, a);
            return (a, b, c);
        }
        /// <summary> face i of a positive cell, oriented so that the fourth vertex is on its positive side </summary>
        public static (int a, int b, int c) Face(int[] t, int i)
        {
            switch (i) {
                case 0: return (t[0], t[1], t[2]);
                case 1: return (t[0], t[3], t[1]);
                case 2: return (t[0], t[2], t[3]);
                default: return (t[1], t[3], t[2]);
            }
        }
        static (int, int, int) key_opposite(int[] t, int i) { return FaceKey(t[i == 0 ? 1 : 0], t[i <= 1 ? 2 : 1], t[i == 3 ? 2 : 3]); }

        int[] oriented(int a, int b, int c, int d)
        {
            int o = TetCdtPoint.Orient(Points[a], Points[b], Points[c], Points[d]);
            if (o == 0) throw new TetCdtException(TetCdtFailure.Internal, "a flat cell in the Delaunay tetrahedralization");
            return o > 0 ? new[] { a, b, c, d } : new[] { a, c, b, d };
        }
        bool in_sphere(int[] t, int p) { return TetCdtPoint.InSphere(Points[t[0]], Points[t[1]], Points[t[2]], Points[t[3]], Points[p]) > 0; }

        void link(int[] t)
        {
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { var k = EdgeKey(t[i], t[j]); edges.TryGetValue(k, out int n); edges[k] = n + 1; }
            for (int i = 0; i < 4; ++i) { var f = key_opposite(t, i); if (adjacent.TryGetValue(f, out int[][] o)) o[1] = t; else adjacent[f] = new[] { t, null }; }
        }
        void unlink(int[] t)
        {
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { var k = EdgeKey(t[i], t[j]); if (edges[k] == 1) edges.Remove(k); else edges[k]--; }
            for (int i = 0; i < 4; ++i) {
                var f = key_opposite(t, i); int[][] o = adjacent[f];
                if (ReferenceEquals(o[0], t)) o[0] = o[1];
                o[1] = null;
                if (o[0] == null) adjacent.Remove(f);
            }
        }
        void append(int[] t) { place[t] = list.Count; list.Add(t); link(t); }
        int[] across((int, int, int) f, int[] t) { int[][] o = adjacent[f]; return ReferenceEquals(o[0], t) ? o[1] : o[0]; }

        /// <summary> a cell whose sphere contains p: a walk from the last cell, a scan if the walk fails </summary>
        int[] start_cell(int p)
        {
            int[] c = last;
            for (int step = 0, max = place.Count + 8; step < max && c != null; ++step) {
                int[] next = null; bool outside = false; visited?.Invoke(1);
                for (int i = 0; i < 4 && !outside; ++i) {
                    var f = key_opposite(c, i);
                    int sp = TetCdtPoint.Orient(Points[f.Item1], Points[f.Item2], Points[f.Item3], Points[p]);
                    if (sp == 0 || sp == TetCdtPoint.Orient(Points[f.Item1], Points[f.Item2], Points[f.Item3], Points[c[i]])) continue;
                    outside = true; next = across(f, c);
                }
                if (!outside) { if (in_sphere(c, p)) return c; break; }
                c = next;
            }
            visited?.Invoke(place.Count);
            foreach (int[] t in list) if (t != null && in_sphere(t, p)) return t;
            throw new TetCdtException(TetCdtFailure.Internal, "a point outside the far tetrahedron or a repeated point");
        }

        void insert(int p)
        {
            int[] start = start_cell(p);
            var cavity = new HashSet<int[]> { start }; var outside = new HashSet<int[]>(); var queue = new Queue<int[]>(); queue.Enqueue(start);
            while (queue.Count > 0) {
                int[] c = queue.Dequeue();
                for (int i = 0; i < 4; ++i) {
                    var f = key_opposite(c, i); int[] n = across(f, c);
                    // (no new cell is flat: a point in the plane of f and inside the sphere of c is inside the circle of f, so inside the sphere of n too)
                    if (n == null || cavity.Contains(n) || outside.Contains(n)) continue;
                    if (in_sphere(n, p)) { cavity.Add(n); queue.Enqueue(n); } else outside.Add(n);
                }
            }
            visited?.Invoke(cavity.Count + outside.Count);
            // the cavity's border in the order of the cell list, so the new cells do not depend on the search order
            var count = new Dictionary<(int, int, int), int>(); var order = new List<(int, int, int)>();
            foreach (int[] c in cavity.OrderBy(c => place[c])) {
                for (int i = 0; i < 4; ++i) { var f = key_opposite(c, i); if (count.TryGetValue(f, out int n)) count[f] = n + 1; else { count[f] = 1; order.Add(f); } }
                unlink(c); list[place[c]] = null; place.Remove(c);
            }
            last = null;
            foreach (var f in order) {
                if (count[f] != 1) continue;
                int[] t = oriented(f.Item1, f.Item2, f.Item3, p);
                append(t);
                last = last ?? t;
            }
            if (list.Count > 2 * place.Count + 64) { list.RemoveAll(c => c == null); for (int i = 0; i < list.Count; ++i) place[list[i]] = i; }
        }
    }

    internal enum TetCdtFailure { Input, WorkLimit, Facet, Internal, Cancelled }

    /// <summary> why <see cref="ExactMeshTetCdt"/> gives no result; caught by MeshTetrahedralization, never seen by a caller </summary>
    internal sealed class TetCdtException : Exception
    {
        public readonly TetCdtFailure Kind;
        public TetCdtException(TetCdtFailure kind, string message) : base(message) { Kind = kind; }
    }
}
