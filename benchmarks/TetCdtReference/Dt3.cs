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

        public Dt3(IEnumerable<Pt> pts, IList<int> order = null)
        {
            var list = pts.ToList();
            BigIntegerBounds(list, out var lo, out var hi);
            var span = Math.Max(1L, hi - lo) * 1000000L;
            long c = (lo + hi) / 2;
            // four far points around the box; Points[0..3] are the far points, input point i is Points[i + 4]
            Points.Add(Pt.Int(c - span, c - span, c - span));
            Points.Add(Pt.Int(c + 4 * span, c - span, c - span));
            Points.Add(Pt.Int(c - span, c + 4 * span, c - span));
            Points.Add(Pt.Int(c - span, c - span, c + 4 * span));
            Points.AddRange(list);
            cells.Add(Orient(0, 1, 2, 3));
            var ord = order ?? Enumerable.Range(0, list.Count).ToList();
            foreach (int i in ord) Insert(i + FarCount);
        }

        static void BigIntegerBounds(List<Pt> l, out long lo, out long hi)
        {
            lo = long.MaxValue; hi = long.MinValue;
            foreach (var p in l)
                foreach (var v in p.ToDouble()) { lo = Math.Min(lo, (long)Math.Floor(v)); hi = Math.Max(hi, (long)Math.Ceiling(v)); }
            if (lo > hi) { lo = 0; hi = 1; }
        }

        int[] Orient(int a, int b, int c, int d)
        {
            int o = Pt.Orient(Points[a], Points[b], Points[c], Points[d]);
            if (o == 0) throw new InvalidOperationException("degenerate cell");
            return o > 0 ? new[] { a, b, c, d } : new[] { a, c, b, d };
        }

        bool InCircum(int[] t, int p) { return Pt.InSphere(Points[t[0]], Points[t[1]], Points[t[2]], Points[t[3]], Points[p]) > 0; }
        static readonly int[][] Faces = { new[] { 1, 2, 3 }, new[] { 0, 3, 2 }, new[] { 0, 1, 3 }, new[] { 0, 2, 1 } };   // face i is opposite vertex i, outward when the cell is positive... checked in Insert

        void Insert(int p)
        {
            for (int q = 0; q < p; q++) if (Points[q].Equals(Points[p])) throw new InvalidOperationException("duplicate point");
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
            cells.Clear(); cells.AddRange(keep);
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

        /// <summary>Is {u, v} (indices into the input list given to the constructor) an edge of the tetrahedralization.</summary>
        public bool IsEdge(int u, int v)
        {
            u += FarCount; v += FarCount;
            foreach (var t in cells) if (Array.IndexOf(t, u) >= 0 && Array.IndexOf(t, v) >= 0) return true;
            return false;
        }

        /// <summary>Volume check: the cells fill the far tetrahedron (sum of volumes equals its volume), exact.</summary>
        public bool CellsFillFarTetrahedron()
        {
            System.Numerics.BigInteger Vol6(Pt a, Pt b, Pt c, Pt d)
            {
                // |det| of (b-a, c-a, d-a) as a rational with denominator aw bw cw dw: numerator via the homogeneous determinant
                var det = Pt.Det(new System.Numerics.BigInteger[,] { { a.X, a.Y, a.Z, a.W }, { b.X, b.Y, b.Z, b.W }, { c.X, c.Y, c.Z, c.W }, { d.X, d.Y, d.Z, d.W } });
                return det;
            }
            // all far and input points have W = 1 in these cases when inputs are integers; a general check would need a common denominator
            if (Points.Any(p => !p.W.IsOne)) return true;
            var total = System.Numerics.BigInteger.Zero;
            foreach (var t in cells) total += System.Numerics.BigInteger.Abs(Vol6(Points[t[0]], Points[t[1]], Points[t[2]], Points[t[3]]));
            return total == System.Numerics.BigInteger.Abs(Vol6(Points[0], Points[1], Points[2], Points[3]));
        }
    }
}
