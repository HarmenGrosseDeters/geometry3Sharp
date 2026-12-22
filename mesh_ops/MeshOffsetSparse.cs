// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // The narrow-band (sparse) grid of MeshOffset: docs/design/MESH_OFFSET_NARROW_BAND.md (#2624). It runs where the dense grid would exceed
    // MaxGridNodes (or the hard limits of the dense arrays) and stores only the nodes at the corners of the cells that can hold the surface:
    //  1. hierarchical Lipschitz pruning: F = d - sd is 1-Lipschitz, so a cube of half-diagonal R around c holds a zero of F only if
    //     |u(c) - |d|| <= R (u the unsigned distance; F = 0 means u = |d|), so no sign is needed while pruning. From one cell over the whole
    //     grid down to the cells of the dense grid, each level keeps the cells that pass and splits them in 8;
    //  2. the nodes of the kept finest cells (hash of packed node keys), their distances, their sides (one exact inside test per connected set of
    //     far nodes, as the dense path) and the field values by the formula of the dense path, node by node;
    //  3. the candidate cells: those of the kept ones with a sign change among their corners, in the order of the dense path (z, then y, then x).
    // The values at the nodes and the candidate cells are those of the dense path (same code per node), so the contour is the same bit for bit.
    public partial class MeshOffset
    {
        /// <summary> (tests) use the sparse grid even where the dense one fits (to compare both paths on the same input). Thread-local </summary>
        [ThreadStatic] internal static bool ForceSparseForTests;
        /// <summary> (tests) keep the candidate cells, the node values and the grid size of the last Compute() (FieldCellsForTests, FieldValueForTests, FieldDimsForTests). Thread-local </summary>
        [ThreadStatic] internal static bool KeepFieldForTests;
        internal List<Vector3i> FieldCellsForTests;
        internal Func<Vector3i, double> FieldValueForTests;
        internal Vector3i FieldDimsForTests;
        /// <summary> the last Compute() ran on the narrow-band (sparse) grid, because the dense grid would have exceeded MaxGridNodes (#2624) </summary>
        public bool UsedSparseGrid;
        /// <summary> (tests) nodes stored by the sparse grid of the last Compute() (0 for the dense path) </summary>
        internal long SparseStoredNodes;

        const int SparseKeyBits = 21;
        const long SparseMaxAxis = 1L << SparseKeyBits;

        sealed class SparseBand
        {
            public List<Vector3i> Cells;
            public Func<Vector3i, double> Value;
            public long Stored;
            public bool TooLarge, Cancelled;
            public double MaxInsideU;     // the largest distance among the stored nodes not known to be outside (as maxU of the dense path)
            public bool NothingKept;      // every cell was pruned at some level: F has no zero in the grid (proof)
        }

        /// <summary> (internal) the stored nodes allowed: MaxStoredNodes, at most 2^27 - 16 (2^27 doubles are 1 GB, the arrays stay below the 2 GB limit of net48; the hash table of 2 x the nodes, a power of two, stays at 2^28 ints with the 8 nodes of the last cell added before the check) </summary>
        internal static long EffectiveStoredLimit(long maxStoredNodes) { return Math.Min(maxStoredNodes, (1L << 27) - 16); }
        /// <summary> (internal) the array of the children of a level (8 per kept cell, longs) is refused above 2^27 entries (1 GB): more than 2^24 kept cells </summary>
        internal static bool ChildrenArrayTooLarge(long keptCount, long limitEntries = 1L << 27) { return keptCount * 8 > limitEntries; }
        /// <summary> (tests) a smaller limit for the entries of the children array of a level, on this thread (0: the default 2^27) </summary>
        [ThreadStatic] internal static long ChildrenEntriesLimitForTests;
        /// <summary> (tests) the stored-node limit the last sparse grid ran with (after EffectiveStoredLimit) </summary>
        internal long SparseStoredLimitUsed;

        static long pack(int i, int j, int l) { return ((long)l << (2 * SparseKeyBits)) | ((long)j << SparseKeyBits) | (long)i; }
        static int unpackI(long k) { return (int)(k & (SparseMaxAxis - 1)); }
        static int unpackJ(long k) { return (int)((k >> SparseKeyBits) & (SparseMaxAxis - 1)); }
        static int unpackL(long k) { return (int)(k >> (2 * SparseKeyBits)); }

        // blocks of [0, n) in parallel (or in order): each block writes only its own indices, so the result does not depend on the threads
        void blocks(long n, Action<int, int> body)
        {
            const int B = 256;
            int nb = (int)((n + B - 1) / B);
            Action<int> one = (b) => { int s = b * B; body(s, (int)Math.Min(n, (long)s + B)); };
            if (UseParallel && nb > 1) gParallel.ForEach(Interval1i.Range(nb), one);
            else for (int b = 0; b < nb; ++b) one(b);
        }

        // open addressing hash from node key to slot (the order of insertion)
        sealed class NodeMap
        {
            public long[] Keys = new long[1024];
            public int Count;
            int[] table = new int[4096];
            public NodeMap() { for (int i = 0; i < table.Length; ++i) table[i] = -1; }
            static uint hash(long k) { return (uint)(((ulong)k * 0x9E3779B97F4A7C15UL) >> 32); }
            public int Find(long key)
            {
                uint mask = (uint)table.Length - 1;
                for (uint p = hash(key) & mask; ; p = (p + 1) & mask) {
                    int s = table[p];
                    if (s < 0) return -1;
                    if (Keys[s] == key) return s;
                }
            }
            public void Add(long key)
            {
                if ((long)(Count + 1) * 2 > table.Length) grow();
                uint mask = (uint)table.Length - 1;
                for (uint p = hash(key) & mask; ; p = (p + 1) & mask) {
                    int s = table[p];
                    if (s < 0) {
                        if (Count == Keys.Length) Array.Resize(ref Keys, Math.Min(Keys.Length * 2, int.MaxValue - 64));
                        Keys[Count] = key; table[p] = Count++; return;
                    }
                    if (Keys[s] == key) return;
                }
            }
            void grow()
            {
                int[] t = new int[table.Length * 2];
                for (int i = 0; i < t.Length; ++i) t[i] = -1;
                uint mask = (uint)t.Length - 1;
                for (int s = 0; s < Count; ++s) {
                    uint p = hash(Keys[s]) & mask;
                    while (t[p] >= 0) p = (p + 1) & mask;
                    t[p] = s;
                }
                table = t;
            }
        }

        // The sparse grid of the dense grid (origin, h, nx, ny, nz) of the offset d, nodes valued as the dense path (cap = |d| + 2 h)
        SparseBand build_sparse_band(DMeshAABBTree3 tree, double d, double h, Vector3d origin, int nx, int ny, int nz, double cap, long storedLimit)
        {
            var band = new SparseBand();
            double ad = Math.Abs(d);
            if (nx > SparseMaxAxis || ny > SparseMaxAxis || nz > SparseMaxAxis) { band.TooLarge = true; return band; }
            long maxStored = EffectiveStoredLimit(storedLimit);
            SparseStoredLimitUsed = maxStored;
            double reach = 1.5 * h;
            Func<int, int, int, double> uAt = (i, j, l) => {
                double dsq;
                int t = tree.FindNearestTriangle(new Vector3d(origin.x + h * i, origin.y + h * j, origin.z + h * l), out dsq, cap);
                return (t == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
            };
            // rounding slack of the pruning test (the error of one distance is about 1e-15 in this frame, extent in [1, 2)): generous, it only keeps more cells
            double diag = Math.Sqrt(Math.Pow(nx * h, 2) + Math.Pow(ny * h, 2) + Math.Pow(nz * h, 2));
            double slack = 1e-11 * (1 + diag);
            int ncx = nx - 1, ncy = ny - 1, ncz = nz - 1;       // cells per axis
            int K = 0;
            while ((1L << K) < Math.Max(ncx, Math.Max(ncy, ncz))) ++K;
            double capFinest = maxStored;

            // levels K .. 0: cells of 2^k fine cells per side, as packed (I, J, L)
            long[] cur = { pack(0, 0, 0) };
            int curCount = 1;
            long[] kept = null; int keptCount = 0;
            for (int k = K; k >= 0; --k) {
                if (CancelF()) { band.Cancelled = true; return band; }
                double side = h * (double)(1L << k);
                double R = 0.5 * Math.Sqrt(3) * side + slack;
                bool[] pass = new bool[curCount];
                long[] src = cur; int shift = k;
                blocks(curCount, (a, b) => {
                    for (int q = a; q < b; ++q) {
                        long key = src[q];
                        double cx = origin.x + h * (((double)unpackI(key) * (1L << shift)) + 0.5 * (1L << shift));
                        double cy = origin.y + h * (((double)unpackJ(key) * (1L << shift)) + 0.5 * (1L << shift));
                        double cz = origin.z + h * (((double)unpackL(key) * (1L << shift)) + 0.5 * (1L << shift));
                        double dsq;
                        int t = tree.FindNearestTriangle(new Vector3d(cx, cy, cz), out dsq, cap + R);
                        double u = (t == DMesh3.InvalidID) ? cap + R : Math.Min(Math.Sqrt(dsq), cap + R);
                        pass[q] = Math.Abs(u - ad) <= R;
                    }
                });
                if (kept == null || kept.Length < curCount) kept = new long[curCount];
                keptCount = 0;
                for (int q = 0; q < curCount; ++q)
                    if (pass[q]) kept[keptCount++] = cur[q];
                // memory guard only: no level may keep more cells than the stored nodes allowed. The finest level is an exact refusal (every kept cell has a node of its own,
                // so the stored nodes are at least the kept cells); a coarser level is no bound on the stored nodes, so a level above the limit is refused too
                // (12^3 scattered small cubes keep more cells at a coarse level than the finest needs nodes: a tighter rule per level refused a case that fits)
                if (keptCount > capFinest) { band.TooLarge = true; return band; }
                if (keptCount == 0) { band.Cells = new List<Vector3i>(); band.NothingKept = true; band.Value = (Vector3i nd) => -cap; return band; }
                if (k == 0) break;
                // children inside the grid
                if (ChildrenArrayTooLarge(keptCount, ChildrenEntriesLimitForTests > 0 ? ChildrenEntriesLimitForTests : 1L << 27)) { band.TooLarge = true; return band; }     // the array of the children (about 136 bytes per kept cell are alive at the peak of a level: children, cells, flags)
                long[] next = new long[(long)keptCount * 8];
                int nextCount = 0, km = k - 1;
                for (int q = 0; q < keptCount; ++q) {
                    int I = unpackI(kept[q]) * 2, J = unpackJ(kept[q]) * 2, L = unpackL(kept[q]) * 2;
                    for (int c = 0; c < 8; ++c) {
                        int ci = I + (c & 1), cj = J + ((c >> 1) & 1), cl = L + ((c >> 2) & 1);
                        if (((long)ci << km) < ncx && ((long)cj << km) < ncy && ((long)cl << km) < ncz)
                            next[nextCount++] = pack(ci, cj, cl);
                    }
                }
                cur = next; curCount = nextCount;
            }
            // the kept finest cells in the order of the dense path
            long[] cellKeys = new long[keptCount];
            Array.Copy(kept, cellKeys, keptCount);
            kept = null; cur = null;
            Array.Sort(cellKeys);

            // the nodes at their corners
            var map = new NodeMap();
            for (int q = 0; q < cellKeys.Length; ++q) {
                long key = cellKeys[q];
                int i = unpackI(key), j = unpackJ(key), l = unpackL(key);
                for (int c = 0; c < 8; ++c)
                    map.Add(pack(i + (c & 1), j + ((c >> 1) & 1), l + ((c >> 2) & 1)));
                if (map.Count > maxStored) { band.TooLarge = true; return band; }
                if ((q & 0xFFFF) == 0 && CancelF()) { band.Cancelled = true; return band; }
            }
            int n = map.Count;
            long[] nodeKeys = map.Keys;
            band.Stored = n;

            double[] u = new double[n];
            blocks(n, (a, b) => { for (int s = a; s < b; ++s) u[s] = uAt(unpackI(nodeKeys[s]), unpackJ(nodeKeys[s]), unpackL(nodeKeys[s])); });
            if (CancelF()) { band.Cancelled = true; return band; }

            // sides: one exact inside test per connected set of nodes farther than reach (as the dense path, on the stored nodes)
            Func<int, int, int, bool> inside = (i, j, l) => tree.IsInside(new Vector3d(origin.x + h * i, origin.y + h * j, origin.z + h * l));
            sbyte[] sideOf = new sbyte[n];
            var stack = new Stack<int>();
            long[] dk = { 1, -1, 1L << SparseKeyBits, -(1L << SparseKeyBits), 1L << (2 * SparseKeyBits), -(1L << (2 * SparseKeyBits)) };
            for (int s0 = 0; s0 < n; ++s0) {
                if (sideOf[s0] != 0 || !(u[s0] > reach)) continue;
                sideOf[s0] = inside(unpackI(nodeKeys[s0]), unpackJ(nodeKeys[s0]), unpackL(nodeKeys[s0])) ? (sbyte)-1 : (sbyte)1;
                stack.Push(s0);
                while (stack.Count > 0) {
                    int s = stack.Pop();
                    long key = nodeKeys[s];
                    int i = unpackI(key), j = unpackJ(key), l = unpackL(key);
                    for (int q = 0; q < 6; ++q) {
                        int a = i + (q == 0 ? 1 : q == 1 ? -1 : 0), b = j + (q == 2 ? 1 : q == 3 ? -1 : 0), c = l + (q == 4 ? 1 : q == 5 ? -1 : 0);
                        if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) continue;
                        int m = map.Find(key + dk[q]);
                        if (m < 0 || sideOf[m] != 0) continue;
                        sideOf[m] = sideOf[s];
                        if (u[m] > reach) stack.Push(m);
                    }
                }
            }
            // a node within reach that no far stored node reached: the side of a far neighbour that is not stored (as in the dense path, where
            // every far node has one), else none (the dense path leaves 0 there too)
            Func<int, int, int, sbyte> nearSide = (i, j, l) => {
                for (int q = 0; q < 6; ++q) {
                    int a = i + (q == 0 ? 1 : q == 1 ? -1 : 0), b = j + (q == 2 ? 1 : q == 3 ? -1 : 0), c = l + (q == 4 ? 1 : q == 5 ? -1 : 0);
                    if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) continue;
                    if (uAt(a, b, c) > reach) return inside(a, b, c) ? (sbyte)-1 : (sbyte)1;
                }
                return 0;
            };
            for (int s = 0; s < n; ++s)
                if (sideOf[s] == 0 && !(u[s] > reach))
                    sideOf[s] = nearSide(unpackI(nodeKeys[s]), unpackJ(nodeKeys[s]), unpackL(nodeKeys[s]));
            double maxInsideU = 0;
            for (int s = 0; s < n; ++s)
                if (sideOf[s] <= 0 && u[s] > maxInsideU) maxInsideU = u[s];
            band.MaxInsideU = maxInsideU;
            double[] f = new double[n];
            for (int s = 0; s < n; ++s)
                f[s] = d - (sideOf[s] < 0 ? -u[s] : u[s]);
            u = null; sideOf = null;
            if (CancelF()) { band.Cancelled = true; return band; }

            // the candidate cells: a sign change among the corners
            bool[] change = new bool[cellKeys.Length];
            blocks(cellKeys.Length, (a, b) => {
                for (int q = a; q < b; ++q) {
                    long key = cellKeys[q];
                    int i = unpackI(key), j = unpackJ(key), l = unpackL(key);
                    bool any = false, all = true;
                    for (int c = 0; c < 8; ++c) {
                        bool ins = f[map.Find(pack(i + (c & 1), j + ((c >> 1) & 1), l + ((c >> 2) & 1)))] > 0;
                        any |= ins; all &= ins;
                    }
                    change[q] = any && !all;
                }
            });
            band.Cells = new List<Vector3i>();
            for (int q = 0; q < cellKeys.Length; ++q)
                if (change[q]) band.Cells.Add(new Vector3i(unpackI(cellKeys[q]), unpackJ(cellKeys[q]), unpackL(cellKeys[q])));

            // the value at any node: stored, else computed by the same formula (the contouring asks for a few nodes beyond the cells)
            var beyond = new System.Collections.Concurrent.ConcurrentDictionary<long, double>(EdgeKeyComparer.Instance);      // (the nodes computed on request)
            band.Value = (Vector3i nd) => {
                if (nd.x < 0 || nd.y < 0 || nd.z < 0 || nd.x >= nx || nd.y >= ny || nd.z >= nz) return -cap;
                long key = pack(nd.x, nd.y, nd.z);
                int s = map.Find(key);
                if (s >= 0) return f[s];
                double value;
                if (beyond.TryGetValue(key, out value)) return value;
                double uu = uAt(nd.x, nd.y, nd.z);
                sbyte sd = (uu > reach) ? (inside(nd.x, nd.y, nd.z) ? (sbyte)-1 : (sbyte)1) : nearSide(nd.x, nd.y, nd.z);
                value = d - (sd < 0 ? -uu : uu);
                beyond[key] = value;
                return value;
            };
            return band;
        }
    }
}
