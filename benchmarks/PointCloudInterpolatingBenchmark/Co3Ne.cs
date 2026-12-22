// Prototype of Co3Ne ("concurrent co-cones"), Boltcheva and Levy, "Surface reconstruction by computing restricted Voronoi cells in
// parallel", Computer-Aided Design 90 (2017). Ported in outline from geogram, src/lib/geogram/points/co3ne.cpp (commit 1be32a4):
//
// Copyright (c) 2000-2022 Inria. All rights reserved.
// Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following
// conditions are met:
// * Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer
//   in the documentation and/or other materials provided with the distribution.
// * Neither the name of the ALICE Project-Team nor the names of its contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT
// NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL
// THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
// OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Differences: no smoothing, no strict mode, geogram's post-processing is left to the caller (MeshAutoRepair), double arithmetic.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;

static class Co3Ne
{
    const int Neighbors = 30, DiskSides = 10;
    const double MinNormalDot = -0.8;   // geogram's crease limit between adjacent triangles

    // radius: largest distance at which two points are connected, in median nearest-neighbour distances
    public static DMesh3 Reconstruct(IList<Vector3d> input, double radius = 10, bool parallel = true)
    {
        Vector3d[] p = input.Distinct().ToArray();
        var tree = new KdTree(p);
        var spacing = new double[p.Length];
        For(p.Length, parallel, i => spacing[i] = Math.Sqrt(tree.Nearest(p[i], 2)[^1].d2));
        Array.Sort(spacing);
        double r = radius * spacing[p.Length / 2];

        var found = new List<(int, int, int)>[p.Length];
        For(p.Length, parallel, i => found[i] = Cell(p, tree, i, r));

        // a triangle seen from all three of its points is good, one seen from one or two is a candidate
        var seen = new Dictionary<(int, int, int), int>();
        var order = new List<(int, int, int)>();
        foreach (var list in found)
            foreach (var t in list) {
                if (seen.TryGetValue(t, out int c)) seen[t] = c + 1;
                else { seen[t] = 1; order.Add(t); }
            }
        order.Sort();
        var extract = new Extraction(p);
        extract.AddGood(order.Where(t => seen[t] == 3).ToList());
        extract.AddCandidates(order.Where(t => seen[t] < 3).ToList());
        return extract.ToMesh();
    }

    static void For(int n, bool parallel, Action<int> body)
    {
        if (parallel) System.Threading.Tasks.Parallel.For(0, n, body);
        else for (int i = 0; i < n; ++i) body(i);
    }

    // the Voronoi cell of point i inside a disk in its tangent plane; consecutive cell vertices cut by j and k give triangle (i,j,k)
    static List<(int, int, int)> Cell(Vector3d[] p, KdTree tree, int i, double r)
    {
        var near = tree.Nearest(p[i], Math.Min(Neighbors, p.Length));
        Vector3d center = Vector3d.Zero;
        foreach (var n in near) center += p[n.id];
        center /= near.Length;
        var cov = new double[9];
        foreach (var n in near) {
            Vector3d d = p[n.id] - center;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) cov[3 * a + b] += d[a] * d[b];
        }
        var eigen = new SymmetricEigenSolver(3, 64);
        eigen.Solve(cov, SymmetricEigenSolver.SortType.Increasing);
        double[] e = eigen.GetEigenvector(0);
        Vector3d normal = new Vector3d(e[0], e[1], e[2]).Normalized;
        Vector3d u = normal.Cross(Math.Abs(normal.x) < 0.7 ? Vector3d.AxisX : Vector3d.AxisY).Normalized, v = normal.Cross(u);

        var cell = new List<(Vector3d q, int cut)>(32);
        var next = new List<(Vector3d q, int cut)>(32);
        for (int k = 0; k < DiskSides; ++k) {
            double a = 2 * Math.PI * k / DiskSides;
            cell.Add((p[i] + r * Math.Cos(a) * u + r * Math.Sin(a) * v, -1));
        }
        int done = 0, want = Math.Min(20, p.Length - 1), max = Math.Min(1000, p.Length - 1);
        bool finished = false;
        while (!finished && done < max) {
            var nb = tree.Nearest(p[i], want + 1);          // (the first is the point itself)
            for (; done + 1 < nb.Length; ++done) {
                double d2 = nb[done + 1].d2, cellRadius2 = 0;
                foreach (var c in cell) cellRadius2 = Math.Max(cellRadius2, c.q.DistanceSquared(p[i]));
                if (cell.Count < 3 || d2 > 4 * r * r || d2 > 4 * cellRadius2) { finished = true; break; }
                Clip(cell, next, p[i], p[nb[done + 1].id], nb[done + 1].id);
                (cell, next) = (next, cell);
            }
            want = Math.Min(max, want + Math.Max(1, want / 3));
        }
        var result = new List<(int, int, int)>();
        for (int k = 0; k < cell.Count; ++k) {
            int a = cell[k].cut, b = cell[(k + 1) % cell.Count].cut;
            if (a < 0 || b < 0 || a == b) continue;
            int x = i, y = a, z = b;
            if (x > y) (x, y) = (y, x);
            if (y > z) (y, z) = (z, y);
            if (x > y) (x, y) = (y, x);
            result.Add((x, y, z));
        }
        return result;
    }

    // keep the side of the bisector of (pi, pj) that is closer to pi
    static void Clip(List<(Vector3d q, int cut)> from, List<(Vector3d q, int cut)> to, Vector3d pi, Vector3d pj, int j)
    {
        to.Clear();
        Vector3d n = pi - pj;
        double d = n.Dot(pi + pj);
        var prev = from[^1];
        double prevL = prev.q.Dot(n);
        int prevSide = Math.Sign(2 * prevL - d);
        foreach (var cur in from) {
            double l = cur.q.Dot(n);
            int side = Math.Sign(2 * l - d);
            if (side != prevSide && prevSide != 0) {
                double denom = 2 * (prevL - l), a = Math.Abs(denom) < 1e-20 * Math.Abs(d) ? 0.5 : (d - 2 * l) / denom;
                to.Add((a * prev.q + (1 - a) * cur.q, side > 0 ? prev.cut : j));
            }
            if (side > 0) to.Add(cur);
            (prev, prevL, prevSide) = (cur, l, side);
        }
    }

    // grows an orientable edge- and vertex-manifold triangle set
    sealed class Extraction
    {
        readonly Vector3d[] p;
        readonly List<int[]> tris = new List<int[]>();
        readonly List<int> parent = new List<int>();
        readonly List<bool> flip = new List<bool>();        // relative to parent: orientation by union-find with parity
        readonly Dictionary<long, List<int>> edges = new Dictionary<long, List<int>>(new EdgeKeys());
        readonly List<int>[] around;

        public Extraction(Vector3d[] points) { p = points; around = new List<int>[points.Length]; for (int i = 0; i < points.Length; ++i) around[i] = new List<int>(); }

        // the default hash of a long is (high half) xor (low half): with point ids in scan order neighbouring edges collide in masses
        sealed class EdgeKeys : IEqualityComparer<long>
        {
            public bool Equals(long x, long y) => x == y;
            public int GetHashCode(long k) => (int)(((ulong)k * 0x9E3779B97F4A7C15UL) >> 32);
        }

        static long Key(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        static bool Has(int[] t, int a, int b) => (t[0] == a && t[1] == b) || (t[1] == a && t[2] == b) || (t[2] == a && t[0] == b);

        // root of t's component and whether t is flipped against it; the path is compressed
        (int root, bool flipped) Find(int t)
        {
            int up = parent[t];
            if (up == t) return (t, false);
            var (root, flipped) = Find(up);
            flip[t] ^= flipped;
            parent[t] = root;
            return (root, flip[t]);
        }

        int Append(int[] t)
        {
            int id = tris.Count;
            tris.Add(t); parent.Add(id); flip.Add(false);
            return id;
        }

        void Register(int id)
        {
            int[] t = tris[id];
            for (int k = 0; k < 3; ++k) {
                long key = Key(t[k], t[(k + 1) % 3]);
                if (!edges.TryGetValue(key, out var list)) edges[key] = list = new List<int>(2);
                list.Add(id);
                around[t[k]].Add(id);
            }
        }

        public void AddGood(List<(int, int, int)> good)
        {
            var count = new Dictionary<long, int>(new EdgeKeys());
            foreach (var (a, b, c) in good)
                foreach (long key in new[] { Key(a, b), Key(b, c), Key(c, a) })
                    count[key] = count.GetValueOrDefault(key) + 1;
            foreach (var (a, b, c) in good)
                if (count[Key(a, b)] <= 2 && count[Key(b, c)] <= 2 && count[Key(c, a)] <= 2)
                    TryAdd(new[] { a, b, c }, 0, false);
        }

        public void AddCandidates(List<(int, int, int)> candidates)
        {
            var open = candidates.Select(c => new[] { c.Item1, c.Item2, c.Item3 }).ToList();
            bool changed = true;
            for (int round = 0; round < 50 && changed; ++round) {
                changed = false;
                var later = new List<int[]>();
                foreach (var t in open) {
                    int result = TryAdd(t, 2, true);
                    if (result == 1) changed = true;
                    else if (result == 0) later.Add(t);
                }
                open = later;
            }
        }

        // 1 added, 0 not yet (too few neighbours), -1 never
        int TryAdd(int[] t, int minNeighbors, bool geometric)
        {
            var neighbors = new List<(int tri, bool sameDirection)>(3);
            for (int k = 0; k < 3; ++k) {
                int a = t[k], b = t[(k + 1) % 3];
                if (!edges.TryGetValue(Key(a, b), out var list)) continue;
                if (list.Count >= 2) return -1;
                neighbors.Add((list[0], Has(tris[list[0]], a, b)));
            }
            if (neighbors.Count < minNeighbors) return 0;
            if (geometric) {
                Vector3d n = MathUtil.Normal(p[t[0]], p[t[1]], p[t[2]]);
                foreach (var (other, same) in neighbors) {
                    int[] o = tris[other];
                    double dot = n.Dot(MathUtil.Normal(p[o[0]], p[o[1]], p[o[2]]));
                    if ((same ? -dot : dot) <= MinNormalDot) return -1;
                }
            }
            // no vertex may get a closed fan plus further triangles
            foreach (int v in t)
                if (BadFan(v, t)) return -1;
            // orientation: the flip each neighbour component forces on t must be consistent within a component
            var forced = new Dictionary<int, bool>();
            foreach (var (other, same) in neighbors) {
                var (root, flipped) = Find(other);
                bool need = flipped ^ same;
                if (forced.TryGetValue(root, out bool had) && had != need) return -1;
                forced[root] = need;
            }
            int id = Append(t);
            foreach (var pair in forced) { parent[pair.Key] = id; flip[pair.Key] = pair.Value; }
            Register(id);
            return 1;
        }

        bool BadFan(int v, int[] added)
        {
            if (around[v].Count == 0) return false;
            var link = new Dictionary<int, int>();
            bool cycle = false;
            int components = 0;
            int Root(int x) { while (link[x] != x) x = link[x] = link[link[x]]; return x; }
            foreach (int[] t in around[v].Select(i => tris[i]).Append(added)) {
                int k = Array.IndexOf(t, v), a = t[(k + 1) % 3], b = t[(k + 2) % 3];
                if (!link.ContainsKey(a)) { link[a] = a; ++components; }
                if (!link.ContainsKey(b)) { link[b] = b; ++components; }
                int ra = Root(a), rb = Root(b);
                if (ra == rb) cycle = true;
                else { link[ra] = rb; --components; }
            }
            return cycle && components > 1;
        }

        public DMesh3 ToMesh()
        {
            var mesh = new DMesh3(false, false, false, false);
            foreach (Vector3d q in p) mesh.AppendVertex(q);
            for (int i = 0; i < tris.Count; ++i) {
                int[] t = tris[i];
                mesh.AppendTriangle(t[0], Find(i).flipped ? t[2] : t[1], Find(i).flipped ? t[1] : t[2]);
            }
            foreach (int v in mesh.VertexIndices().ToList())
                if (mesh.GetVtxEdgeCount(v) == 0) mesh.RemoveVertex(v);
            return mesh;
        }
    }

    sealed class KdTree
    {
        readonly Vector3d[] p;
        readonly int[] ids;
        public KdTree(Vector3d[] points) { p = points; ids = Enumerable.Range(0, points.Length).ToArray(); Build(0, ids.Length, 0); }

        void Build(int lo, int hi, int axis)
        {
            if (hi - lo <= 12) return;
            Array.Sort(ids, lo, hi - lo, Comparer<int>.Create((a, b) => p[a][axis] != p[b][axis] ? p[a][axis].CompareTo(p[b][axis]) : a.CompareTo(b)));
            int mid = (lo + hi) / 2;
            Build(lo, mid, (axis + 1) % 3);
            Build(mid + 1, hi, (axis + 1) % 3);
        }

        public (double d2, int id)[] Nearest(Vector3d q, int k)
        {
            var heap = new PriorityQueue<int, (double, int)>(Comparer<(double, int)>.Create((a, b) => b.CompareTo(a)));
            Search(q, k, 0, ids.Length, 0, heap);
            var result = new (double, int)[heap.Count];
            for (int i = result.Length - 1; i >= 0; --i) { heap.TryDequeue(out int id, out var key); result[i] = (key.Item1, id); }
            return result;
        }

        void Visit(Vector3d q, int k, int id, PriorityQueue<int, (double, int)> heap)
        {
            var key = (q.DistanceSquared(p[id]), id);
            if (heap.Count < k) heap.Enqueue(id, key);
            else { heap.TryPeek(out _, out var worst); if (key.CompareTo(worst) < 0) heap.EnqueueDequeue(id, key); }
        }

        void Search(Vector3d q, int k, int lo, int hi, int axis, PriorityQueue<int, (double, int)> heap)
        {
            if (hi - lo <= 12) { for (int i = lo; i < hi; ++i) Visit(q, k, ids[i], heap); return; }
            int mid = (lo + hi) / 2;
            double d = q[axis] - p[ids[mid]][axis];
            Visit(q, k, ids[mid], heap);
            (int a, int b, int c, int e) = d < 0 ? (lo, mid, mid + 1, hi) : (mid + 1, hi, lo, mid);
            Search(q, k, a, b, (axis + 1) % 3, heap);
            heap.TryPeek(out _, out var worst);
            if (heap.Count < k || d * d <= worst.Item1) Search(q, k, c, e, (axis + 1) % 3, heap);
        }
    }
}
