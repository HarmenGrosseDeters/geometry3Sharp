// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // The narrow-band (sparse) grid of MeshOffset: docs/internal/design/MESH_OFFSET_NARROW_BAND.md (#2624). It runs where the dense grid would exceed
    // MaxGridNodes (or the hard limits of the dense arrays) and stores only the nodes at the corners of the cells that can hold the surface:
    //  1. hierarchical Lipschitz pruning: F = d - sd is 1-Lipschitz, so a cube of half-diagonal R around c holds a zero of F only if
    //     |u(c) - |d|| <= R (u the unsigned distance; F = 0 means u = |d|), so no sign is needed while pruning. From one cell over the whole
    //     grid down to the cells of the dense grid, each level keeps the cells that pass and splits them in 8;
    //  2. the nodes of the kept finest cells (rows along x of runs of consecutive nodes), their distances, their sides (one exact inside test per connected set of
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
        /// <summary> the last Compute() ran on the narrow-band (sparse) grid, because the dense grid would have exceeded MaxGridNodes, or because it has more than 4 million nodes or was the retry at the suggested cell (the same mesh either way, in less time) </summary>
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

        /// <summary> (internal) the stored nodes allowed: MaxStoredNodes, at most 2^27 - 16 (2^27 doubles are 1 GB, the arrays stay below the 2 GB limit of net48) </summary>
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

        // The nodes at the corners of the kept cells, by rows along x: a row (j, l) holds runs of consecutive i, the nodes of a run have
        // consecutive indices, and the rows are in the order (l, j). No hash table of the nodes: a node is found by its row and run.
        internal sealed class NodeRows
        {
            public long[] Row;          // packed (j, l) of each node row, ascending
            public int[] RowRun;        // the first run of each row (one entry more at the end)
            public int[] RunI;          // the first i of each run
            public int[] RunNode;       // the first node index of each run (one entry more at the end)
            Dictionary<long, int> rowOf;

            public int Count { get { return RunNode[RunNode.Length - 1]; } }
            public int RowIndex(long rowKey) { int r; return rowOf.TryGetValue(rowKey, out r) ? r : -1; }

            public int Find(int i, int j, int l)
            {
                int r;
                return rowOf.TryGetValue(((long)l << SparseKeyBits) | (long)j, out r) ? FindInRow(r, i) : -1;
            }

            public int FindInRow(int r, int i)
            {
                int lo = RowRun[r], hi = RowRun[r + 1] - 1;
                while (lo < hi) {
                    int mid = (lo + hi + 1) >> 1;
                    if (RunI[mid] <= i) lo = mid;
                    else hi = mid - 1;
                }
                int off = i - RunI[lo];
                return (off >= 0 && off < RunNode[lo + 1] - RunNode[lo]) ? RunNode[lo] + off : -1;
            }

            // The rows of nodes of the cells (packed keys, sorted). rank[node] = 8 * cell + corner of the first cell and corner holding it
            // (the order in which a pass over the cells meets the nodes). Null if there are more than maxStored nodes.
            public static NodeRows Build(MeshOffset owner, long[] cells, long maxStored, out int[] rank)
            {
                rank = null;
                // the rows of cells: ranges of the sorted keys
                var cellRowKey = new List<long>();
                var cellRowStart = new List<int>();
                for (int q = 0; q < cells.Length; ++q) {
                    long r = cells[q] >> SparseKeyBits;
                    if (cellRowKey.Count == 0 || cellRowKey[cellRowKey.Count - 1] != r) { cellRowKey.Add(r); cellRowStart.Add(q); }
                }
                cellRowStart.Add(cells.Length);
                var cellRowOf = new Dictionary<long, int>(cellRowKey.Count, EdgeKeyComparer.Instance);
                for (int c = 0; c < cellRowKey.Count; ++c) cellRowOf[cellRowKey[c]] = c;

                // the rows of nodes: each row of cells gives 4 (at j, j + 1 and l, l + 1)
                long[] all = new long[(long)cellRowKey.Count * 4];
                for (int c = 0; c < cellRowKey.Count; ++c)
                    for (int o = 0; o < 4; ++o)
                        all[4 * c + o] = cellRowKey[c] + (o & 1) + ((long)(o >> 1) << SparseKeyBits);
                Array.Sort(all);
                int rows = 0;
                for (int q = 0; q < all.Length; ++q)
                    if (rows == 0 || all[rows - 1] != all[q]) all[rows++] = all[q];
                var m = new NodeRows { Row = new long[rows], RowRun = new int[rows + 1] };
                Array.Copy(all, m.Row, rows);

                // the rows of cells around a node row, the one with the smallest cell indices first: (j - 1, l - 1), (j, l - 1), (j - 1, l), (j, l)
                Func<long, int, int> source = (rowKey, o) => {
                    int dj = 1 - (o & 1), dl = 1 - (o >> 1);
                    if ((rowKey & (SparseMaxAxis - 1)) < dj || (rowKey >> SparseKeyBits) < dl) return -1;
                    int c;
                    return cellRowOf.TryGetValue(rowKey - dj - ((long)dl << SparseKeyBits), out c) ? c : -1;
                };
                // the runs of a node row: the union of [i, i + 1] of the cells of its (at most 4) rows of cells
                Func<long, int[], int[], int, long> merge = (rowKey, runI, runNode, first) => {
                    int[] at = new int[4], end = new int[4];
                    for (int o = 0; o < 4; ++o) {
                        int c = source(rowKey, o);
                        if (c >= 0) { at[o] = cellRowStart[c]; end[o] = cellRowStart[c + 1]; }
                    }
                    int runs = 0, start = 0, stop = -2;
                    long nodes = 0;
                    while (true) {
                        int best = -1, i = int.MaxValue;
                        for (int o = 0; o < 4; ++o)
                            if (at[o] < end[o] && unpackI(cells[at[o]]) < i) { i = unpackI(cells[at[o]]); best = o; }
                        if (best >= 0) ++at[best];
                        if (best >= 0 && i <= stop + 1) { if (i + 1 > stop) stop = i + 1; continue; }
                        if (stop >= 0) {
                            if (runI != null) { runI[first + runs] = start; runNode[first + runs] = (int)nodes; }
                            ++runs; nodes += stop - start + 1;
                        }
                        if (best < 0) break;
                        start = i; stop = i + 1;
                    }
                    // (counting pass: the runs and the nodes of the row in one value; filling pass: unused)
                    return (nodes << 32) | (uint)runs;
                };

                long[] size = new long[rows];
                owner.blocks(rows, (a, b) => { for (int r = a; r < b; ++r) size[r] = merge(m.Row[r], null, null, 0); });
                long total = 0;
                long[] rowNode = new long[rows];
                for (int r = 0; r < rows; ++r) {
                    rowNode[r] = total;
                    total += size[r] >> 32;
                    m.RowRun[r + 1] = m.RowRun[r] + (int)(uint)size[r];
                }
                if (total > maxStored) return null;
                m.RunI = new int[m.RowRun[rows]];
                m.RunNode = new int[m.RowRun[rows] + 1];
                m.RunNode[m.RowRun[rows]] = (int)total;
                int[] ranks = new int[total];
                owner.blocks(rows, (a, b) => {
                    for (int r = a; r < b; ++r) {
                        int first = m.RowRun[r], last = m.RowRun[r + 1];
                        merge(m.Row[r], m.RunI, m.RunNode, first);
                        // (the fill counts the nodes from 0 in each row)
                        for (int k = first; k < last; ++k) m.RunNode[k] += (int)rowNode[r];
                    }
                });
                m.rowOf = new Dictionary<long, int>(rows, EdgeKeyComparer.Instance);
                for (int r = 0; r < rows; ++r) m.rowOf[m.Row[r]] = r;
                // the ranks: the rows of cells with the largest indices first, each from its last cell, so the smallest is written last
                owner.blocks(rows, (a, b) => {
                    for (int r = a; r < b; ++r)
                        for (int o = 3; o >= 0; --o) {
                            int c = source(m.Row[r], o);
                            if (c < 0) continue;
                            int corner = 2 * (1 - (o & 1)) + 4 * (1 - (o >> 1));
                            for (int q = cellRowStart[c + 1] - 1; q >= cellRowStart[c]; --q) {
                                int s = m.FindInRow(r, unpackI(cells[q]));
                                ranks[s + 1] = 8 * q + corner + 1;
                                ranks[s] = 8 * q + corner;
                            }
                        }
                });
                rank = ranks;
                return m;
            }
        }

        // lock-free union of the far nodes: the root of a set is its node of the smallest rank, whatever the order of the unions
        internal static int root_of(int[] parent, int s)
        {
            while (true) {
                int p = System.Threading.Volatile.Read(ref parent[s]);
                if (p == s) return s;
                int g = System.Threading.Volatile.Read(ref parent[p]);
                if (g != p) System.Threading.Interlocked.CompareExchange(ref parent[s], g, p);
                s = g;
            }
        }

        internal static void unite(int[] parent, int[] rank, int a, int b)
        {
            while (true) {
                a = root_of(parent, a);
                b = root_of(parent, b);
                if (a == b) return;
                if (rank[a] > rank[b]) { int t = a; a = b; b = t; }
                if (System.Threading.Interlocked.CompareExchange(ref parent[b], a, b) == b) return;
            }
        }

        // the nodes of the rows [a, b) in parallel: body(index, i, j, l)
        void each_node(NodeRows map, Action<int, int, int, int> body)
        {
            blocks(map.Row.Length, (a, b) => {
                for (int r = a; r < b; ++r) {
                    int j = (int)(map.Row[r] & (SparseMaxAxis - 1)), l = (int)(map.Row[r] >> SparseKeyBits);
                    for (int k = map.RowRun[r]; k < map.RowRun[r + 1]; ++k)
                        for (int s = map.RunNode[k]; s < map.RunNode[k + 1]; ++s)
                            body(s, map.RunI[k] + (s - map.RunNode[k]), j, l);
                }
            });
        }

        // (internal) the side (-1 inside, 1 outside, 0 unknown) of each node; nearSide: of a near node without a far stored neighbour.
        // Null if cancelled
        internal sbyte[] node_sides(NodeRows map, int[] rank, double[] u, double reach, int nx, int ny, int nz,
            Func<int, int, int, double> uAt, Func<int, int, int, bool> inside, out Func<int, int, int, sbyte> nearSide)
        {
            nearSide = null;
            int n = map.Count, rows = map.Row.Length;
            // sides: one exact inside test per connected set of nodes farther than reach (as the dense path, on the stored nodes).
            // The sets: unions of neighbours along x (in the runs) and along y and z (the runs of two rows side by side)
            int[] parent = new int[n];
            for (int s = 0; s < n; ++s) parent[s] = s;
            blocks(rows, (a, b) => {
                for (int r = a; r < b; ++r) {
                    for (int k = map.RowRun[r]; k < map.RowRun[r + 1]; ++k)
                        for (int s = map.RunNode[k] + 1; s < map.RunNode[k + 1]; ++s)
                            if (u[s] > reach && u[s - 1] > reach) unite(parent, rank, s - 1, s);
                    for (int axis = 0; axis < 2; ++axis) {
                        int other = map.RowIndex(map.Row[r] + (axis == 0 ? 1L : 1L << SparseKeyBits));
                        if (other < 0) continue;
                        int k = map.RowRun[r], m = map.RowRun[other];
                        while (k < map.RowRun[r + 1] && m < map.RowRun[other + 1]) {
                            int k0 = map.RunI[k], k1 = k0 + (map.RunNode[k + 1] - map.RunNode[k]);
                            int m0 = map.RunI[m], m1 = m0 + (map.RunNode[m + 1] - map.RunNode[m]);
                            for (int i = Math.Max(k0, m0); i < Math.Min(k1, m1); ++i) {
                                int s = map.RunNode[k] + (i - k0), t = map.RunNode[m] + (i - m0);
                                if (u[s] > reach && u[t] > reach) unite(parent, rank, s, t);
                            }
                            if (k1 <= m1) ++k;
                            if (m1 <= k1) ++m;
                        }
                    }
                }
            });
            if (CancelF()) return null;
            // the set is judged at its node of the smallest rank
            sbyte[] sideOf = new sbyte[n];
            each_node(map, (s, i, j, l) => {
                if (u[s] > reach && root_of(parent, s) == s) sideOf[s] = inside(i, j, l) ? (sbyte)-1 : (sbyte)1;
            });
            each_node(map, (s, i, j, l) => {
                if (u[s] > reach) { int t = root_of(parent, s); if (t != s) sideOf[s] = sideOf[t]; }
            });
            if (CancelF()) return null;
            // a node within reach: the side of the neighbouring far set of the smallest rank; else the side of a far neighbour that is not
            // stored (as in the dense path, where every far node has one), else none (the dense path leaves 0 there too)
            nearSide = (i, j, l) => {
                for (int q = 0; q < 6; ++q) {
                    int a = i + (q == 0 ? 1 : q == 1 ? -1 : 0), b = j + (q == 2 ? 1 : q == 3 ? -1 : 0), c = l + (q == 4 ? 1 : q == 5 ? -1 : 0);
                    if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) continue;
                    if (uAt(a, b, c) > reach) return inside(a, b, c) ? (sbyte)-1 : (sbyte)1;
                }
                return 0;
            };
            Func<int, int, int, sbyte> near = nearSide;
            each_node(map, (s, i, j, l) => {
                if (u[s] > reach) return;
                int best = -1;
                for (int q = 0; q < 6; ++q) {
                    int a = i + (q == 0 ? 1 : q == 1 ? -1 : 0), b = j + (q == 2 ? 1 : q == 3 ? -1 : 0), c = l + (q == 4 ? 1 : q == 5 ? -1 : 0);
                    if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) continue;
                    int m = map.Find(a, b, c);
                    if (m < 0 || !(u[m] > reach)) continue;
                    int t = root_of(parent, m);
                    if (best < 0 || rank[t] < rank[best]) best = t;
                }
                // (a far node's side is final before this pass; this pass writes only near nodes)
                sideOf[s] = (best >= 0) ? sideOf[best] : near(i, j, l);
            });
            return sideOf;
        }

        /// <summary> (internal) the cells of a level that are tested before its kept cells are compared with the limit again </summary>
        const int SparseTestSegment = 1 << 20;
        /// <summary> (tests) a smaller segment on this thread (0: the default) </summary>
        [ThreadStatic] internal static int SparseTestSegmentForTests;
        /// <summary> (tests) the cells of all levels that the last sparse grid tested </summary>
        internal long SparseCellsTested;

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
            SparseCellsTested = 0;

            // levels K .. 0: cells of 2^k fine cells per side, as packed (I, J, L)
            long[] cur = { pack(0, 0, 0) };
            int curCount = 1;
            long[] kept = null; int keptCount = 0;
            for (int k = K; k >= 0; --k) {
                if (CancelF()) { band.Cancelled = true; return band; }
                double side = h * (double)(1L << k);
                double R = 0.5 * Math.Sqrt(3) * side + slack;
                // in segments: a level over the limit is refused as soon as its kept cells are (the finest level of a band far too
                // large has many times the cells of the limit; the same verdict as testing all of them first)
                bool[] pass = new bool[Math.Min(curCount, SparseTestSegmentForTests > 0 ? SparseTestSegmentForTests : SparseTestSegment)];
                long[] src = cur; int shift = k;
                int room = (int)Math.Max(0, Math.Min(curCount, maxStored + pass.Length));      // (a negative limit refuses everything)
                if (kept == null || kept.Length < room) kept = new long[room];
                keptCount = 0;
                for (int from = 0; from < curCount && keptCount <= capFinest; from += pass.Length) {
                    if (from > 0 && CancelF()) { band.Cancelled = true; return band; }
                    int first = from, m = Math.Min(pass.Length, curCount - from);
                    blocks(m, (a, b) => {
                        for (int q = a; q < b; ++q) {
                            long key = src[first + q];
                            double cx = origin.x + h * (((double)unpackI(key) * (1L << shift)) + 0.5 * (1L << shift));
                            double cy = origin.y + h * (((double)unpackJ(key) * (1L << shift)) + 0.5 * (1L << shift));
                            double cz = origin.z + h * (((double)unpackL(key) * (1L << shift)) + 0.5 * (1L << shift));
                            double dsq;
                            int t = tree.FindNearestTriangle(new Vector3d(cx, cy, cz), out dsq, cap + R);
                            double u = (t == DMesh3.InvalidID) ? cap + R : Math.Min(Math.Sqrt(dsq), cap + R);
                            pass[q] = Math.Abs(u - ad) <= R;
                        }
                    });
                    SparseCellsTested += m;
                    for (int q = 0; q < m; ++q)
                        if (pass[q]) kept[keptCount++] = src[first + q];
                }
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
            int[] rank;
            NodeRows map = NodeRows.Build(this, cellKeys, maxStored, out rank);
            if (map == null) { band.TooLarge = true; return band; }
            if (CancelF()) { band.Cancelled = true; return band; }
            int n = map.Count;
            band.Stored = n;
            double[] u = new double[n];
            each_node(map, (s, i, j, l) => u[s] = uAt(i, j, l));
            if (CancelF()) { band.Cancelled = true; return band; }

            Func<int, int, int, bool> inside = (i, j, l) => tree.IsInside(new Vector3d(origin.x + h * i, origin.y + h * j, origin.z + h * l));
            Func<int, int, int, sbyte> nearSide;
            sbyte[] sideOf = node_sides(map, rank, u, reach, nx, ny, nz, uAt, inside, out nearSide);
            rank = null;
            if (sideOf == null) { band.Cancelled = true; return band; }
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
                long rowKey = -1;
                int[] r = new int[4];
                for (int q = a; q < b; ++q) {
                    long key = cellKeys[q];
                    int i = unpackI(key);
                    if ((key >> SparseKeyBits) != rowKey) {
                        rowKey = key >> SparseKeyBits;
                        for (int o = 0; o < 4; ++o) r[o] = map.RowIndex(rowKey + (o & 1) + ((long)(o >> 1) << SparseKeyBits));
                    }
                    bool any = false, all = true;
                    for (int o = 0; o < 4; ++o) {
                        int s = map.FindInRow(r[o], i);
                        bool ins0 = f[s] > 0, ins1 = f[s + 1] > 0;
                        any |= ins0 | ins1; all &= ins0 & ins1;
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
                int s = map.Find(nd.x, nd.y, nd.z);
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
