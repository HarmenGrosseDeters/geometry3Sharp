using System;
using System.Collections.Generic;
using System.Linq;

namespace TetCdtReference
{
    /// <summary>Exact Delaunay tetrahedralization by incremental Bowyer-Watson insertion, brute force (O(n) cavity search), for the small
    /// reference cases of the P4(c) study. Four far points (a large tetrahedron) stand in for infinity, so the hull is not exact; the edges
    /// between input points that the checks use are not affected unless points are cospherical with a far point's sphere, which the
    /// far scale (1e6 times the bounding box) makes impossible for integer inputs of the sizes used. Ties (cospherical points) are
    /// resolved by the insertion order: the cavity is the set of cells whose circumsphere strictly contains the new point, extended
    /// across boundary faces that are coplanar with it.</summary>
    public sealed class Dt3
    {
        public readonly List<Pt> Points = new List<Pt>();
        readonly List<int[]> cells = new List<int[]>();   // positively oriented
        public IReadOnlyList<int[]> Cells { get { return cells; } }
        public readonly int FarCount = 4;
        /// <summary>true: the original O(n) cavity search of every insertion (kept as the oracle of the differential test); false: walk to a cell containing the point and a breadth-first cavity search over the face neighbours (same cells in the same order).</summary>
        public static bool UseBrute;
        readonly Dictionary<(int, int, int), int[][]> adj = new Dictionary<(int, int, int), int[][]>();   // face -> the (at most two) cells that have it, by reference
        readonly Dictionary<(int, int), int> edgeCount = new Dictionary<(int, int), int>();   // edge -> number of cells that have it (IsEdge in O(1))
        readonly HashSet<Pt> seen = new HashSet<Pt>();
        int[] lastCell;

        public Dt3(IEnumerable<Pt> pts, IList<int> order = null)
        {
            var list = pts.ToList();
            BigIntegerBounds(list, out var lo, out var hi);
            System.Numerics.BigInteger span = System.Numerics.BigInteger.Max(1, hi - lo) * 1000000;
            System.Numerics.BigInteger c = (lo + hi) / 2;
            // four far points around the box; Points[0..3] are the far points, input point i is Points[i + 4]
            Points.Add(new Pt(c - span, c - span, c - span, 1));
            Points.Add(new Pt(c + 4 * span, c - span, c - span, 1));
            Points.Add(new Pt(c - span, c + 4 * span, c - span, 1));
            Points.Add(new Pt(c - span, c - span, c + 4 * span, 1));
            Points.AddRange(list);
            cells.Add(Orient(0, 1, 2, 3)); AddAdj(cells[0]); lastCell = cells[0];
            var ord = order ?? Enumerable.Range(0, list.Count).ToList();
            foreach (int i in ord) Insert(i + FarCount);
        }

        static void BigIntegerBounds(List<Pt> l, out System.Numerics.BigInteger lo, out System.Numerics.BigInteger hi)
        {
            // integer bounds of the box of the points: floor and ceiling of each coordinate, exact (X / W with BigInteger division)
            lo = default; hi = default; bool first = true;
            foreach (var p in l)
                foreach (var (n, w) in new[] { (p.X, p.W), (p.Y, p.W), (p.Z, p.W) })
                {
                    var fl = System.Numerics.BigInteger.Divide(n - (n.Sign < 0 ? w - 1 : 0), w);   // floor for w > 0
                    var ce = fl + (fl * w == n ? 0 : 1);
                    if (first || fl < lo) lo = fl; if (first || ce > hi) hi = ce; first = false;
                }
            if (first) { lo = 0; hi = 1; }
        }

        /// <summary>Insert one more point after the existing ones (it becomes the last in the insertion order). The same result as building from scratch with the points in the order of insertion so far plus this one.</summary>
        public void Add(Pt p) { Points.Add(p); Insert(Points.Count - 1); }

        int[] Orient(int a, int b, int c, int d)
        {
            int o = Pt.Orient(Points[a], Points[b], Points[c], Points[d]);
            if (o == 0) throw new InvalidOperationException("degenerate cell");
            return o > 0 ? new[] { a, b, c, d } : new[] { a, c, b, d };
        }

        bool InCircum(int[] t, int p) { return Pt.InSphere(Points[t[0]], Points[t[1]], Points[t[2]], Points[t[3]], Points[p]) > 0; }
        static readonly int[][] Faces = { new[] { 1, 2, 3 }, new[] { 0, 3, 2 }, new[] { 0, 1, 3 }, new[] { 0, 2, 1 } };   // face i is opposite vertex i, outward when the cell is positive... checked in Insert

        static (int, int) EKey(int a, int b) { return a < b ? (a, b) : (b, a); }
        void AddAdj(int[] t)
        {
            for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) { var k = EKey(t[i], t[j]); edgeCount.TryGetValue(k, out int n); edgeCount[k] = n + 1; }
            AddFaces(t);
        }
        void AddFaces(int[] t) { foreach (var f in FaceKeys(t)) { if (!adj.TryGetValue(f, out var o)) adj[f] = new[] { t, null }; else o[1] = t; } }
        void RemoveAdj(int[] t)
        {
            for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) { var k = EKey(t[i], t[j]); if (--edgeCount[k] == 0) edgeCount.Remove(k); }
            foreach (var f in FaceKeys(t))
            {
                var o = adj[f];
                if (ReferenceEquals(o[0], t)) { o[0] = o[1]; o[1] = null; } else o[1] = null;
                if (o[0] == null) adj.Remove(f);
            }
        }
        int[] Across((int, int, int) f, int[] t) { var o = adj[f]; return ReferenceEquals(o[0], t) ? o[1] : o[0]; }

        // a cell whose circumsphere strictly contains p: walk from the last cell toward p (p outside a face = the opposite vertex and p on different sides), then verify; brute-force scan as the fallback
        int[] StartCell(int p)
        {
            var c = lastCell; int guard = cells.Count + 8;
            for (int step = 0; step < guard && c != null; step++)
            {
                int[] next = null; bool outside = false;
                for (int i = 0; i < 4 && !outside; i++)
                {
                    var f = Faces[i]; int a = c[f[0]], b = c[f[1]], d = c[f[2]];
                    int sp = Pt.Orient(Points[a], Points[b], Points[d], Points[p]), so = Pt.Orient(Points[a], Points[b], Points[d], Points[c[i]]);
                    if (sp * so < 0) { outside = true; var key = Key3(a, b, d); next = adj.TryGetValue(key, out var o) ? (ReferenceEquals(o[0], c) ? o[1] : o[0]) : null; }
                }
                if (!outside) return InCircum(c, p) ? c : null;
                c = next;
            }
            return null;
        }
        static (int, int, int) Key3(int a, int b, int c)
        {
            if (a > b) (a, b) = (b, a);
            if (b > c) (b, c) = (c, b);
            if (a > b) (a, b) = (b, a);
            return (a, b, c);
        }

        void Insert(int p)
        {
            if (!seen.Add(Points[p])) throw new InvalidOperationException("duplicate point");
            if (!UseBrute) { InsertWalk(p); return; }
            var inCavity = new bool[cells.Count];
            for (int i = 0; i < cells.Count; i++) inCavity[i] = InCircum(cells[i], p);
            for (bool grew = true; grew;)
            {
                grew = false;
                // faces of the cavity boundary coplanar with p: add the cell across (it has p on its sphere)
                var faceOwner = new Dictionary<(int, int, int), List<int>>();
                for (int i = 0; i < cells.Count; i++)
                    foreach (var f in FaceKeys(cells[i])) { if (!faceOwner.TryGetValue(f, out var l)) faceOwner[f] = l = new List<int>(); l.Add(i); }
                foreach (var kv in faceOwner)
                {
                    var owners = kv.Value;
                    if (owners.Count == 2 && inCavity[owners[0]] != inCavity[owners[1]])
                    {
                        if (Pt.Orient(Points[kv.Key.Item1], Points[kv.Key.Item2], Points[kv.Key.Item3], Points[p]) == 0)
                        {
                            inCavity[inCavity[owners[0]] ? owners[1] : owners[0]] = true; grew = true;
                        }
                    }
                    else if (owners.Count == 1 && inCavity[owners[0]] && Pt.Orient(Points[kv.Key.Item1], Points[kv.Key.Item2], Points[kv.Key.Item3], Points[p]) == 0)
                        throw new InvalidOperationException("point outside the far tetrahedron");
                }
            }
            if (!inCavity.Any(b => b)) throw new InvalidOperationException("empty cavity (point outside)");
            var count = new Dictionary<(int, int, int), int>();
            foreach (int i in Enumerable.Range(0, cells.Count).Where(i => inCavity[i]))
                foreach (var f in FaceKeys(cells[i])) { count.TryGetValue(f, out int n); count[f] = n + 1; }
            var added = new List<int[]>();
            foreach (var kv in count)
                if (kv.Value == 1) added.Add(Orient(kv.Key.Item1, kv.Key.Item2, kv.Key.Item3, p));
            var keep = new List<int[]>();
            for (int i = 0; i < cells.Count; i++) if (!inCavity[i]) keep.Add(cells[i]);
            keep.AddRange(added);
            cells.Clear(); cells.AddRange(keep); adj.Clear(); edgeCount.Clear(); foreach (var c in cells) AddAdj(c); lastCell = added[0];
        }

        void InsertWalk(int p)
        {
            var start = StartCell(p);
            if (start == null) { foreach (var c in cells) if (InCircum(c, p)) { start = c; break; } }
            if (start == null) throw new InvalidOperationException("empty cavity (point outside)");
            var inCav = new HashSet<int[]> { start }; var queue = new Queue<int[]>(); queue.Enqueue(start);
            var tested = new Dictionary<int[], bool>();   // cells outside the cavity that were tested: their circumsphere does not contain p
            while (queue.Count > 0)
            {
                var c = queue.Dequeue();
                foreach (var f in FaceKeys(c))
                {
                    var n = Across(f, c);
                    if (n == null) { if (Pt.Orient(Points[f.Item1], Points[f.Item2], Points[f.Item3], Points[p]) == 0) throw new InvalidOperationException("point outside the far tetrahedron"); continue; }
                    if (inCav.Contains(n) || tested.ContainsKey(n)) continue;
                    if (InCircum(n, p) || Pt.Orient(Points[f.Item1], Points[f.Item2], Points[f.Item3], Points[p]) == 0) { inCav.Add(n); queue.Enqueue(n); }
                    else tested[n] = false;
                }
            }
            // the same cells in the same order as the brute-force mode: the cavity in list order, the new cells in the order of first occurrence of their boundary face
            var ordered = cells.Where(inCav.Contains).ToList();
            var count = new Dictionary<(int, int, int), int>();
            foreach (var c in ordered) foreach (var f in FaceKeys(c)) { count.TryGetValue(f, out int n); count[f] = n + 1; }
            var added = new List<int[]>();
            foreach (var kv in count) if (kv.Value == 1) added.Add(Orient(kv.Key.Item1, kv.Key.Item2, kv.Key.Item3, p));
            foreach (var c in ordered) RemoveAdj(c);
            var keep = new List<int[]>(cells.Count);
            foreach (var c in cells) if (!inCav.Contains(c)) keep.Add(c);
            keep.AddRange(added); foreach (var a in added) AddAdj(a);
            cells.Clear(); cells.AddRange(keep); lastCell = added[0];
        }

        static IEnumerable<(int, int, int)> FaceKeys(int[] t)
        {
            foreach (var f in Faces)
            {
                int a = t[f[0]], b = t[f[1]], c = t[f[2]];
                if (a > b) (a, b) = (b, a);
                if (b > c) (b, c) = (c, b);
                if (a > b) (a, b) = (b, a);
                yield return (a, b, c);
            }
        }

        /// <summary>Is {u, v, w} (input indices) a face of some cell.</summary>
        public bool IsFace(int u, int v, int w)
        {
            u += FarCount; v += FarCount; w += FarCount;
            foreach (var t in cells) if (Array.IndexOf(t, u) >= 0 && Array.IndexOf(t, v) >= 0 && Array.IndexOf(t, w) >= 0) return true;
            return false;
        }

        /// <summary>Is {u, v} (indices into the input list given to the constructor) an edge of the tetrahedralization.</summary>
        public bool IsEdge(int u, int v)
        {
            u += FarCount; v += FarCount;
            return edgeCount.ContainsKey(EKey(u, v));
        }
    }
}
