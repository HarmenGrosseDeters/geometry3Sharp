// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Certified enclosure [Lower, Upper] of the polyhedral geodesic distance from source vertices, per vertex: the
    /// shortest path along the piecewise flat surface of the mesh lies, for every vertex, between Lower and Upper. A test
    /// oracle (docs/internal/design/GEODESICS_PROOFS.md; owner and coordinator 2026-11-13: internal, for meshes up to about
    /// 10^4 vertices, serial). Window propagation after Mitchell, Mount and Papadimitriou 1987 and Surazhsky et al. 2005,
    /// in outward-rounded interval arithmetic (ExactInterval); the claims are A1-A7 of the design note, Appendix A:
    ///  - every window keeps an outer interval (the lower side) and an inner interval (the upper side, realised by a real
    ///    surface path), and the unfolded source as a disk (centre and radius) carried by rigid frame changes (A.2);
    ///  - a piece is removed from a window only when a real path is certainly shorter over the whole piece (A4), when
    ///    another window subsumes it (its disk, sigma interval and outer interval contain it), or by merging two pending
    ///    windows of the same origin and nearly the same position, at most one of them with a nonempty inner interval (A6);
    ///  - windows on boundary edges are terminal: they record the bounds of their edge ends (M1);
    ///  - boundary vertices and vertices that are neither certainly convex nor exactly flat are pseudo-sources (A5, review
    ///    S1); an exactly flat interior vertex (angle sum exactly 2 pi, an exact test without tolerance) emits nothing: a
    ///    shortest path through it is straight and the ordinary windows carry the straight continuation (A7', Appendix A.6;
    ///    the continuation windows of A7 would duplicate them).
    /// Reach (measured, net10 Release, benchmarks/GeodesicOracleBenchmark, docs/internal/design/GEODESICS_NOTES.md): terrains of 41 x 41
    /// vertices in about 0.46 s and of 101 x 101 in about 3.0 s; plane 101 x 101 in 4.5 s while the aligned ridge 101 x 101
    /// reaches the 300k window limit in 5.2 s since A7'; a saddle of 101 x 101 (no flat vertices) reaches the 300k window limit in about 10.6 s (down from 26 s).
    /// Width (measured, #1058): (Upper - Lower) / Lower is at most about 2e-8 on planes, on domes and saddles from exactly
    /// flat to curved (k (x^2 +- y^2), k from 1e-8 to 0.3), on terrains and on the aligned ridge, from a centre, edge or corner
    /// source; it comes from Lower's re-emission margins (1e-9 per emission, A5; 1e-12 where no vertex emits), and Upper is as
    /// tight. A measured figure on procedural grids, not an a-priori bound: Upper may fall back to edge paths where windows
    /// keep no inner interval (eg the degenerate projections of S2). A limit ends with WindowLimit and NaN arrays.
    /// The result is deterministic (serial, every operation IEEE-rounded and widened) and scales exactly with 2^k scalings
    /// of the input (away from overflow and the subnormal range).
    /// </summary>
    internal sealed class ExactMeshGeodesicDistance
    {
        public enum Result { NotComputed, Ok, NoSource, NonManifoldInput, DegenerateTriangles, WindowLimit, PositionTooWide, LowerBoundMissing }

        public readonly DMesh3 Mesh;
        /// <summary> limit on the windows created; passing it ends Compute with WindowLimit (never with a wrong bound). The count
        /// is checked between propagation steps, so Windows can end somewhat above the limit (by the windows of one step). The default
        /// keeps one Compute below about 20 s (a flat plane of 101 x 101 vertices reaches it; a terrain of that size needs
        /// about 125000 windows, 3 s; benchmarks/GeodesicOracleBenchmark) </summary>
        public int MaxWindows = 300_000;

        // the compaction of the dead (emptied) windows of a side list: speed only, the scan skips dead windows anyway.
        // Internal so a test can force it on every dead window (terrain 41^2 reaches at most 7 dead windows on one side).
        internal bool ForceCompaction;
        internal bool DisableCannotDominateForTests;
        internal bool DisableBvhForTests;
        /// <summary> Test hook: after each window's query and leaf refresh, recompute every BVH node from its items and throw if a stored node differs (a stale bound would prune a needed candidate). </summary>
        internal bool ValidateBvhForTests;
        /// <summary> Place the third vertex of a triangle by exact vector projection (default). false: the law of cosines of the earlier versions (test and comparison only). </summary>
        internal bool UsePlaceVec = true;
        internal int Compactions;
        internal int BvhRebuilds;

        /// <summary> per vertex id: a lower and an upper bound of the polyhedral distance to the nearest source. NaN for
        /// unused ids, vertices without a path to a source, and every vertex when Compute did not return Ok </summary>
        public double[] Lower, Upper;
        public Result Status { get; private set; }
        /// <summary> windows created by the last Compute </summary>
        public long Windows { get; private set; }

        public ExactMeshGeodesicDistance(DMesh3 mesh) { Mesh = mesh ?? throw new ArgumentNullException(nameof(mesh)); }

        // ------------------------------------------------------------------ data

        sealed class Window
        {
            public int E, F, Origin;            // edge, the face it propagates into, origin vertex
            public double SigLo, SigHi;          // the origin's distance
            public double Cx, Cy, R;             // the unfolded origin: within R of (Cx, Cy) in the frame of E (Appendix A.2)
            public double O0, O1, I0, I1;        // outer and inner parameter intervals along E from its first vertex (inner empty if I0 > I1)
            public bool Done;
            public bool Merged;
            public int TreeNode = -1;            // leaf node index inside SideIndex BVH (-1 if in tail or dead)
        }

        const int LeafSize = 8;

        struct Node
        {
            public bool IsLeaf;
            public int Lo, Hi, Left, Right;
            public int LiveCount;
            public ulong OriginMask;
            public double AllMinO0, AllMaxO0, AllMinO1, AllMaxO1;
            public double MaxR, MinSigLo, MaxSigLo, MaxSigHi;
            public double SubMinX, SubMaxX, SubMinY, SubMaxY;
            public double AllBoxMinX, AllBoxMaxX, AllBoxMinY, AllBoxMaxY;
            public double AllCx, AllCy, AllRad;

            public int NearAllCount, NearNoInnerCount;
            public ulong NearAllMask, NearNoInnerMask;
            public double NearAllMinLo, NearAllMaxLo, NearAllMinHi, NearAllMaxHi;
            public double NearNoInnerMinLo, NearNoInnerMaxLo, NearNoInnerMinHi, NearNoInnerMaxHi;

            public bool HasInner;
            public double MinI0, MaxI1, InMinSigHi;
            public double InBoxMinX, InBoxMaxX, InBoxMinY, InBoxMaxY;
            public double InCx, InCy, InRad;
        }

        sealed class SideIndex
        {
            public int[] BvhItems = Array.Empty<int>();
            public readonly List<int> Tail = new List<int>();
            public int DeadCount;
            public int LiveCount;
            public Node[] Nodes = Array.Empty<Node>();
            public int[] Parent = Array.Empty<int>();
            public int NodeCount;

            public int TotalListCount => LiveCount + DeadCount;

            public bool Append(int oi, List<Window> windows, double scale, bool allowBvh)
            {
                Tail.Add(oi);
                ++LiveCount;
                windows[oi].TreeNode = -1;
                if (allowBvh && LiveCount > 64 && Tail.Count > Math.Min(128, Math.Max(32, BvhItems.Length >> 3))) {
                    RebuildBvh(windows, scale);
                    return true;
                }
                return false;
            }

            public void MarkDone(Window w, List<Window> windows, double scale)
            {
                if (w.TreeNode >= 0) RefreshAndPull(w.TreeNode, windows, scale);
            }

            public void Compact(List<Window> windows, double scale, bool allowBvh)
            {
                DeadCount = 0;
                if (!allowBvh || LiveCount <= 64) {
                    var kept = new List<int>(LiveCount);
                    for (int i = 0; i < BvhItems.Length; ++i) {
                        int oi = BvhItems[i];
                        windows[oi].TreeNode = -1;
                        if (windows[oi].O1 > windows[oi].O0) kept.Add(oi);
                    }
                    for (int i = 0; i < Tail.Count; ++i) {
                        int oi = Tail[i];
                        windows[oi].TreeNode = -1;
                        if (windows[oi].O1 > windows[oi].O0) kept.Add(oi);
                    }
                    BvhItems = Array.Empty<int>();
                    Tail.Clear();
                    Tail.AddRange(kept);
                    LiveCount = Tail.Count;
                    NodeCount = 0;
                    return;
                }
                RebuildBvh(windows, scale);
            }

            public void RefreshAndPull(int leafNode, List<Window> windows, double scale)
            {
                ComputeLeaf(leafNode, Nodes[leafNode].Lo, Nodes[leafNode].Hi, windows, scale);
                int cur = Parent[leafNode];
                while (cur >= 0) {
                    MergeNode(cur);
                    cur = Parent[cur];
                }
            }

            public void RebuildBvh(List<Window> windows, double scale)
            {
                int cap = BvhItems.Length + Tail.Count;
                var live = new List<int>(cap);
                for (int i = 0; i < BvhItems.Length; ++i) {
                    int oi = BvhItems[i];
                    Window w = windows[oi];
                    if (w.O1 > w.O0) live.Add(oi); else w.TreeNode = -1;
                }
                for (int i = 0; i < Tail.Count; ++i) {
                    int oi = Tail[i];
                    Window w = windows[oi];
                    if (w.O1 > w.O0) live.Add(oi); else w.TreeNode = -1;
                }
                Tail.Clear();
                BvhItems = live.ToArray();
                LiveCount = BvhItems.Length;
                DeadCount = 0;
                NodeCount = 0;
                if (BvhItems.Length == 0) return;

                int maxNodes = Math.Max(4, 2 * ((BvhItems.Length + LeafSize - 1) / LeafSize) + 2);
                if (Nodes.Length < maxNodes) {
                    Nodes = new Node[maxNodes];
                    Parent = new int[maxNodes];
                }
                double[] keys = new double[BvhItems.Length];
                BuildRange(0, BvhItems.Length, -1, windows, keys, scale);
            }

            int BuildRange(int lo, int hi, int parentIdx, List<Window> windows, double[] keys, double scale)
            {
                int myIdx = NodeCount++;
                if (myIdx >= Nodes.Length) {
                    int nl = Math.Max(Nodes.Length * 2, myIdx + 8);
                    Array.Resize(ref Nodes, nl);
                    Array.Resize(ref Parent, nl);
                }
                Parent[myIdx] = parentIdx;
                int count = hi - lo;
                if (count <= LeafSize) {
                    Nodes[myIdx] = default;
                    Nodes[myIdx].IsLeaf = true;
                    Nodes[myIdx].Lo = lo;
                    Nodes[myIdx].Hi = hi;
                    for (int i = lo; i < hi; ++i) windows[BvhItems[i]].TreeNode = myIdx;
                    ComputeLeaf(myIdx, lo, hi, windows, scale);
                    return myIdx;
                }

                // Choose coordinate axis with widest spread among (Cx, Cy, SigLo, MidO)
                double min0 = double.PositiveInfinity, max0 = double.NegativeInfinity;
                double min1 = double.PositiveInfinity, max1 = double.NegativeInfinity;
                double min2 = double.PositiveInfinity, max2 = double.NegativeInfinity;
                double min3 = double.PositiveInfinity, max3 = double.NegativeInfinity;
                for (int i = lo; i < hi; ++i) {
                    Window w = windows[BvhItems[i]];
                    if (w.Cx < min0) min0 = w.Cx; if (w.Cx > max0) max0 = w.Cx;
                    if (w.Cy < min1) min1 = w.Cy; if (w.Cy > max1) max1 = w.Cy;
                    if (w.SigLo < min2) min2 = w.SigLo; if (w.SigLo > max2) max2 = w.SigLo;
                    double mo = 0.5 * w.O0 + 0.5 * w.O1;
                    if (mo < min3) min3 = mo; if (mo > max3) max3 = mo;
                }
                double s0 = max0 - min0, s1 = max1 - min1, s2 = max2 - min2, s3 = max3 - min3;
                int ax = 0; double best = s0;
                if (s1 > best) { ax = 1; best = s1; }
                if (s2 > best) { ax = 2; best = s2; }
                if (s3 > best) { ax = 3; }

                for (int i = lo; i < hi; ++i) {
                    Window w = windows[BvhItems[i]];
                    keys[i] = ax == 0 ? w.Cx : ax == 1 ? w.Cy : ax == 2 ? w.SigLo : (0.5 * w.O0 + 0.5 * w.O1);
                }

                int mid = (lo + hi) >> 1;
                NthElement(BvhItems, keys, lo, hi, mid);

                Nodes[myIdx] = default;
                Nodes[myIdx].IsLeaf = false;
                Nodes[myIdx].Lo = lo;
                Nodes[myIdx].Hi = hi;
                int leftIdx = BuildRange(lo, mid, myIdx, windows, keys, scale);
                int rightIdx = BuildRange(mid, hi, myIdx, windows, keys, scale);
                Nodes[myIdx].Left = leftIdx;
                Nodes[myIdx].Right = rightIdx;
                MergeNode(myIdx);
                return myIdx;
            }

            static void NthElement(int[] arr, double[] keys, int lo, int hi, int target)
            {
                while (hi - lo > 1) {
                    int m = (lo + hi) >> 1;
                    double ka = keys[lo], kb = keys[m], kc = keys[hi - 1];
                    int pIdx = m;
                    if (ka < kb) {
                        if (kb < kc) pIdx = m;
                        else if (ka < kc) pIdx = hi - 1;
                        else pIdx = lo;
                    } else {
                        if (ka < kc) pIdx = lo;
                        else if (kb < kc) pIdx = hi - 1;
                        else pIdx = m;
                    }
                    double pivKey = keys[pIdx];
                    int pivOi = arr[pIdx];
                    int i = lo, gt = hi, eq = lo;
                    // 3-way partition on (key, oi)
                    while (eq < gt) {
                        double ck = keys[eq];
                        int co = arr[eq];
                        int cmp = ck < pivKey ? -1 : ck > pivKey ? 1 : (co < pivOi ? -1 : co > pivOi ? 1 : 0);
                        if (cmp < 0) {
                            int tmpO = arr[i]; arr[i] = arr[eq]; arr[eq] = tmpO;
                            double tmpK = keys[i]; keys[i] = keys[eq]; keys[eq] = tmpK;
                            ++i; ++eq;
                        } else if (cmp > 0) {
                            --gt;
                            int tmpO = arr[eq]; arr[eq] = arr[gt]; arr[gt] = tmpO;
                            double tmpK = keys[eq]; keys[eq] = keys[gt]; keys[gt] = tmpK;
                        } else {
                            ++eq;
                        }
                    }
                    if (target < i) hi = i;
                    else if (target >= gt) lo = gt;
                    else return;
                }
            }

            void ComputeLeaf(int nodeIdx, int start, int end, List<Window> windows, double scale)
            {
                int live = 0;
                ulong mask = 0;
                bool hasInner = false;
                double allMinO0 = double.PositiveInfinity, allMaxO0 = double.NegativeInfinity;
                double allMinO1 = double.PositiveInfinity, allMaxO1 = double.NegativeInfinity;
                double maxR = 0, minSigLo = double.PositiveInfinity, maxSigLo = double.NegativeInfinity, maxSigHi = double.NegativeInfinity;
                double subMinX = double.PositiveInfinity, subMaxX = double.NegativeInfinity;
                double subMinY = double.PositiveInfinity, subMaxY = double.NegativeInfinity;
                double allBx0 = double.PositiveInfinity, allBx1 = double.NegativeInfinity;
                double allBy0 = double.PositiveInfinity, allBy1 = double.NegativeInfinity;

                int nearAll = 0, nearNoInner = 0;
                ulong nearAllMask = 0, nearNoInnerMask = 0;
                double naLo0 = double.PositiveInfinity, naLo1 = double.NegativeInfinity, naHi0 = double.PositiveInfinity, naHi1 = double.NegativeInfinity;
                double nnLo0 = double.PositiveInfinity, nnLo1 = double.NegativeInfinity, nnHi0 = double.PositiveInfinity, nnHi1 = double.NegativeInfinity;

                double minI0 = double.PositiveInfinity, maxI1 = double.NegativeInfinity;
                double inMinSigHi = double.PositiveInfinity;
                double inBx0 = double.PositiveInfinity, inBx1 = double.NegativeInfinity;
                double inBy0 = double.PositiveInfinity, inBy1 = double.NegativeInfinity;

                for (int i = start; i < end; ++i) {
                    Window b = windows[BvhItems[i]];
                    if (!(b.O1 > b.O0)) continue;
                    ++live;
                    ulong obit = 1UL << (b.Origin & 63);
                    mask |= obit;
                    bool bHasInner = b.I1 > b.I0;

                    if (b.O0 < allMinO0) allMinO0 = b.O0;
                    if (b.O0 > allMaxO0) allMaxO0 = b.O0;
                    if (b.O1 < allMinO1) allMinO1 = b.O1;
                    if (b.O1 > allMaxO1) allMaxO1 = b.O1;
                    if (b.R > maxR) maxR = b.R;
                    if (b.SigLo < minSigLo) minSigLo = b.SigLo;
                    if (b.SigLo > maxSigLo) maxSigLo = b.SigLo;
                    if (b.SigHi > maxSigHi) maxSigHi = b.SigHi;

                    double sx0 = ExactInterval.Down(b.Cx - b.R), sx1 = ExactInterval.Up(b.Cx + b.R);
                    double sy0 = ExactInterval.Down(b.Cy - b.R), sy1 = ExactInterval.Up(b.Cy + b.R);
                    if (sx0 < subMinX) subMinX = sx0;
                    if (sx1 > subMaxX) subMaxX = sx1;
                    if (sy0 < subMinY) subMinY = sy0;
                    if (sy1 > subMaxY) subMaxY = sy1;

                    if (!b.Done && !(b.R > 1e-11 * (scale + Math.Abs(b.Cx) + Math.Abs(b.Cy)))) {
                        ExactInterval sigTol = I(1e-12) * (I(scale) + I(Math.Abs(b.SigHi)));
                        ExactInterval loBand = I(b.SigLo) + new ExactInterval(-sigTol.Hi, sigTol.Hi);
                        ExactInterval hiBand = I(b.SigHi) + new ExactInterval(-sigTol.Hi, sigTol.Hi);
                        double l0 = loBand.Lo, l1 = loBand.Hi, h0 = hiBand.Lo, h1 = hiBand.Hi;
                        ++nearAll; nearAllMask |= obit;
                        if (l0 < naLo0) naLo0 = l0; if (l1 > naLo1) naLo1 = l1;
                        if (h0 < naHi0) naHi0 = h0; if (h1 > naHi1) naHi1 = h1;
                        if (!bHasInner) {
                            ++nearNoInner; nearNoInnerMask |= obit;
                            if (l0 < nnLo0) nnLo0 = l0; if (l1 > nnLo1) nnLo1 = l1;
                            if (h0 < nnHi0) nnHi0 = h0; if (h1 > nnHi1) nnHi1 = h1;
                        }
                    }

                    P2 sb = Box(b);
                    if (sb.X.Lo < allBx0) allBx0 = sb.X.Lo;
                    if (sb.X.Hi > allBx1) allBx1 = sb.X.Hi;
                    if (sb.Y.Lo < allBy0) allBy0 = sb.Y.Lo;
                    if (sb.Y.Hi > allBy1) allBy1 = sb.Y.Hi;

                    if (bHasInner) {
                        hasInner = true;
                        if (b.I0 < minI0) minI0 = b.I0;
                        if (b.I1 > maxI1) maxI1 = b.I1;
                        if (b.SigHi < inMinSigHi) inMinSigHi = b.SigHi;
                        if (sb.X.Lo < inBx0) inBx0 = sb.X.Lo;
                        if (sb.X.Hi > inBx1) inBx1 = sb.X.Hi;
                        if (sb.Y.Lo < inBy0) inBy0 = sb.Y.Lo;
                        if (sb.Y.Hi > inBy1) inBy1 = sb.Y.Hi;
                    }
                }
                if (live == 0) {
                    Nodes[nodeIdx] = new Node { IsLeaf = true, Lo = start, Hi = end };
                    return;
                }
                double allRad = DiskOfBox(new P2(new ExactInterval(allBx0, allBx1), new ExactInterval(allBy0, allBy1)), out double allCx, out double allCy);
                double inCx = 0, inCy = 0, inRad = 0;
                if (hasInner)
                    inRad = DiskOfBox(new P2(new ExactInterval(inBx0, inBx1), new ExactInterval(inBy0, inBy1)), out inCx, out inCy);

                Nodes[nodeIdx] = new Node {
                    IsLeaf = true, Lo = start, Hi = end,
                    LiveCount = live, OriginMask = mask,
                    AllMinO0 = allMinO0, AllMaxO0 = allMaxO0, AllMinO1 = allMinO1, AllMaxO1 = allMaxO1,
                    MaxR = maxR, MinSigLo = minSigLo, MaxSigLo = maxSigLo, MaxSigHi = maxSigHi,
                    SubMinX = subMinX, SubMaxX = subMaxX, SubMinY = subMinY, SubMaxY = subMaxY,
                    AllBoxMinX = allBx0, AllBoxMaxX = allBx1, AllBoxMinY = allBy0, AllBoxMaxY = allBy1,
                    AllCx = allCx, AllCy = allCy, AllRad = allRad,
                    NearAllCount = nearAll, NearNoInnerCount = nearNoInner,
                    NearAllMask = nearAllMask, NearNoInnerMask = nearNoInnerMask,
                    NearAllMinLo = naLo0, NearAllMaxLo = naLo1, NearAllMinHi = naHi0, NearAllMaxHi = naHi1,
                    NearNoInnerMinLo = nnLo0, NearNoInnerMaxLo = nnLo1, NearNoInnerMinHi = nnHi0, NearNoInnerMaxHi = nnHi1,
                    HasInner = hasInner, MinI0 = minI0, MaxI1 = maxI1, InMinSigHi = inMinSigHi,
                    InBoxMinX = inBx0, InBoxMaxX = inBx1, InBoxMinY = inBy0, InBoxMaxY = inBy1,
                    InCx = inCx, InCy = inCy, InRad = inRad
                };
            }

            /// <summary> Test hook: true when every stored node equals the node recomputed from the raw windows of its item range (inner nodes too, independent of MergeNode). </summary>
            public bool IsConsistentForTests(List<Window> windows, double scale)
            {
                if (NodeCount == 0) return true;
                var fresh = new SideIndex { BvhItems = BvhItems, Nodes = (Node[])Nodes.Clone(), Parent = Parent, NodeCount = NodeCount };
                for (int n = NodeCount - 1; n >= 0; --n) {
                    // every node, inner ones too, is recomputed from the raw windows of its item range: independent of MergeNode
                    fresh.ComputeLeaf(n, fresh.Nodes[n].Lo, fresh.Nodes[n].Hi, windows, scale);
                    foreach (var f in typeof(Node).GetFields()) {
                        if (f.Name == nameof(Node.IsLeaf) || f.Name == nameof(Node.Left) || f.Name == nameof(Node.Right)) continue;
                        if (!Equals(f.GetValue(fresh.Nodes[n]), f.GetValue(Nodes[n]))) return false;
                    }
                }
                return true;
            }

            void MergeNode(int n)
            {
                Node meta = Nodes[n];
                Node l = Nodes[meta.Left], r = Nodes[meta.Right];
                int live = l.LiveCount + r.LiveCount;
                if (live == 0) {
                    Nodes[n] = new Node { IsLeaf = false, Lo = meta.Lo, Hi = meta.Hi, Left = meta.Left, Right = meta.Right };
                    return;
                }
                if (l.LiveCount == 0) {
                    Node copy = r; copy.IsLeaf = false; copy.Lo = meta.Lo; copy.Hi = meta.Hi; copy.Left = meta.Left; copy.Right = meta.Right;
                    Nodes[n] = copy; return;
                }
                if (r.LiveCount == 0) {
                    Node copy = l; copy.IsLeaf = false; copy.Lo = meta.Lo; copy.Hi = meta.Hi; copy.Left = meta.Left; copy.Right = meta.Right;
                    Nodes[n] = copy; return;
                }

                double allBx0 = Math.Min(l.AllBoxMinX, r.AllBoxMinX), allBx1 = Math.Max(l.AllBoxMaxX, r.AllBoxMaxX);
                double allBy0 = Math.Min(l.AllBoxMinY, r.AllBoxMinY), allBy1 = Math.Max(l.AllBoxMaxY, r.AllBoxMaxY);
                double allRad = DiskOfBox(new P2(new ExactInterval(allBx0, allBx1), new ExactInterval(allBy0, allBy1)), out double allCx, out double allCy);

                int nearAll = l.NearAllCount + r.NearAllCount;
                ulong nearAllMask = l.NearAllMask | r.NearAllMask;
                double naLo0 = Math.Min(l.NearAllMinLo, r.NearAllMinLo), naLo1 = Math.Max(l.NearAllMaxLo, r.NearAllMaxLo);
                double naHi0 = Math.Min(l.NearAllMinHi, r.NearAllMinHi), naHi1 = Math.Max(l.NearAllMaxHi, r.NearAllMaxHi);

                int nearNoInner = l.NearNoInnerCount + r.NearNoInnerCount;
                ulong nearNoInnerMask = l.NearNoInnerMask | r.NearNoInnerMask;
                double nnLo0 = Math.Min(l.NearNoInnerMinLo, r.NearNoInnerMinLo), nnLo1 = Math.Max(l.NearNoInnerMaxLo, r.NearNoInnerMaxLo);
                double nnHi0 = Math.Min(l.NearNoInnerMinHi, r.NearNoInnerMinHi), nnHi1 = Math.Max(l.NearNoInnerMaxHi, r.NearNoInnerMaxHi);

                bool hasInner = l.HasInner || r.HasInner;
                double minI0 = double.PositiveInfinity, maxI1 = double.NegativeInfinity, inMinSigHi = double.PositiveInfinity;
                double inBx0 = double.PositiveInfinity, inBx1 = double.NegativeInfinity, inBy0 = double.PositiveInfinity, inBy1 = double.NegativeInfinity;
                double inCx = 0, inCy = 0, inRad = 0;
                if (l.HasInner && r.HasInner) {
                    minI0 = Math.Min(l.MinI0, r.MinI0);
                    maxI1 = Math.Max(l.MaxI1, r.MaxI1);
                    inMinSigHi = Math.Min(l.InMinSigHi, r.InMinSigHi);
                    inBx0 = Math.Min(l.InBoxMinX, r.InBoxMinX); inBx1 = Math.Max(l.InBoxMaxX, r.InBoxMaxX);
                    inBy0 = Math.Min(l.InBoxMinY, r.InBoxMinY); inBy1 = Math.Max(l.InBoxMaxY, r.InBoxMaxY);
                    inRad = DiskOfBox(new P2(new ExactInterval(inBx0, inBx1), new ExactInterval(inBy0, inBy1)), out inCx, out inCy);
                } else if (l.HasInner) {
                    minI0 = l.MinI0; maxI1 = l.MaxI1; inMinSigHi = l.InMinSigHi;
                    inBx0 = l.InBoxMinX; inBx1 = l.InBoxMaxX; inBy0 = l.InBoxMinY; inBy1 = l.InBoxMaxY;
                    inCx = l.InCx; inCy = l.InCy; inRad = l.InRad;
                } else if (r.HasInner) {
                    minI0 = r.MinI0; maxI1 = r.MaxI1; inMinSigHi = r.InMinSigHi;
                    inBx0 = r.InBoxMinX; inBx1 = r.InBoxMaxX; inBy0 = r.InBoxMinY; inBy1 = r.InBoxMaxY;
                    inCx = r.InCx; inCy = r.InCy; inRad = r.InRad;
                }

                Nodes[n] = new Node {
                    IsLeaf = false, Lo = meta.Lo, Hi = meta.Hi, Left = meta.Left, Right = meta.Right,
                    LiveCount = live,
                    OriginMask = l.OriginMask | r.OriginMask,
                    AllMinO0 = Math.Min(l.AllMinO0, r.AllMinO0),
                    AllMaxO0 = Math.Max(l.AllMaxO0, r.AllMaxO0),
                    AllMinO1 = Math.Min(l.AllMinO1, r.AllMinO1),
                    AllMaxO1 = Math.Max(l.AllMaxO1, r.AllMaxO1),
                    MaxR = Math.Max(l.MaxR, r.MaxR),
                    MinSigLo = Math.Min(l.MinSigLo, r.MinSigLo),
                    MaxSigLo = Math.Max(l.MaxSigLo, r.MaxSigLo),
                    MaxSigHi = Math.Max(l.MaxSigHi, r.MaxSigHi),
                    SubMinX = Math.Min(l.SubMinX, r.SubMinX), SubMaxX = Math.Max(l.SubMaxX, r.SubMaxX),
                    SubMinY = Math.Min(l.SubMinY, r.SubMinY), SubMaxY = Math.Max(l.SubMaxY, r.SubMaxY),
                    AllBoxMinX = allBx0, AllBoxMaxX = allBx1, AllBoxMinY = allBy0, AllBoxMaxY = allBy1,
                    AllCx = allCx, AllCy = allCy, AllRad = allRad,
                    NearAllCount = nearAll, NearNoInnerCount = nearNoInner,
                    NearAllMask = nearAllMask, NearNoInnerMask = nearNoInnerMask,
                    NearAllMinLo = naLo0, NearAllMaxLo = naLo1, NearAllMinHi = naHi0, NearAllMaxHi = naHi1,
                    NearNoInnerMinLo = nnLo0, NearNoInnerMaxLo = nnLo1, NearNoInnerMinHi = nnHi0, NearNoInnerMaxHi = nnHi1,
                    HasInner = hasInner,
                    MinI0 = minI0, MaxI1 = maxI1, InMinSigHi = inMinSigHi,
                    InBoxMinX = inBx0, InBoxMaxX = inBx1, InBoxMinY = inBy0, InBoxMaxY = inBy1,
                    InCx = inCx, InCy = inCy, InRad = inRad
                };
            }
        }

        internal struct P2 { public ExactInterval X, Y; public P2(ExactInterval x, ExactInterval y) { X = x; Y = y; } }

        // a binary min-heap with a total order: the key, then the insertion number (deterministic ties)
        sealed class Heap
        {
            readonly List<(double key, long seq, long id)> h = new List<(double key, long seq, long id)>();
            readonly int[] vtxPos;
            long next;
            public int Count => h.Count;
            public Heap(int vtxCount = 0)
            {
                if (vtxCount > 0) {
                    vtxPos = new int[vtxCount];
                    for (int i = 0; i < vtxCount; ++i) vtxPos[i] = -1;
                }
            }
            static bool Less((double key, long seq, long id) a, (double key, long seq, long id) b) => a.key < b.key || (a.key == b.key && a.seq < b.seq);
            void SetAt(int idx, (double key, long seq, long id) item)
            {
                h[idx] = item;
                if (item.id < 0 && vtxPos != null) vtxPos[(int)(-item.id - 1)] = idx;
            }
            void SiftUp(int i)
            {
                var item = h[i];
                while (i > 0) {
                    int q = (i - 1) >> 1;
                    if (!Less(item, h[q])) break;
                    SetAt(i, h[q]);
                    i = q;
                }
                SetAt(i, item);
            }
            public void Enqueue(long id, double key)
            {
                int i = h.Count;
                h.Add((key, next++, id));
                if (id < 0 && vtxPos != null) vtxPos[(int)(-id - 1)] = i;
                SiftUp(i);
            }
            public void EnqueueOrDecreaseVertex(int v, double key)
            {
                int pos = vtxPos != null ? vtxPos[v] : -1;
                if (pos >= 0) {
                    if (key < h[pos].key) {
                        h[pos] = (key, next++, h[pos].id);
                        SiftUp(pos);
                    }
                    return;
                }
                Enqueue(-(long)v - 1, key);
            }
            public bool TryDequeue(out long id, out double key)
            {
                if (h.Count == 0) { id = 0; key = 0; return false; }
                id = h[0].id; key = h[0].key;
                if (id < 0 && vtxPos != null) vtxPos[(int)(-id - 1)] = -1;
                var last = h[h.Count - 1]; h.RemoveAt(h.Count - 1);
                if (h.Count > 0) {
                    SetAt(0, last); int i = 0;
                    while (true) {
                        int l = 2 * i + 1, r = l + 1, m = i;
                        if (l < h.Count && Less(h[l], h[m])) m = l;
                        if (r < h.Count && Less(h[r], h[m])) m = r;
                        if (m == i) break;
                        var t = h[m]; SetAt(m, h[i]); SetAt(i, t); i = m;
                    }
                }
                return true;
            }
        }

        List<Window> windows;
        SideIndex[] bySide;
        List<int>[] pendingByOrigin;
        internal long Emissions, Merges, Iterations, DominatedCalls;
        internal long DedupSubsumedW, DedupSupersededB, DedupTrimmedB, DedupRetiredPending;
        Heap queue;
        double[] lo, up, emitted;
        ExactInterval[] edgeLen;
        P2[] sidePlace;
        byte[] kind;                // 0 needs no emission (certainly convex, or exactly flat: A7'), 1 pseudo-source
        bool failed;
        double scale;               // a length scale of the mesh (its largest coordinate extent): scales exactly with 2^k
        Result failure;

        // ------------------------------------------------------------------ interval helpers

        static ExactInterval I(double x) => ExactInterval.Of(x);
        static ExactInterval Sq(ExactInterval a) => ExactInterval.Square(a);
        static ExactInterval Sqrt(ExactInterval a) => ExactInterval.Sqrt(a);
        static double Mid(ExactInterval a) => 0.5 * a.Lo + 0.5 * a.Hi;
        static double HalfWidth(ExactInterval a) => ExactInterval.Up(0.5 * a.Hi - 0.5 * a.Lo);
        static double Ulp(double x) { double a = Math.Abs(x); return ExactInterval.Up(a) - a; }
        static double RoundUpSum(double a, double b) => ExactInterval.Up(a + b);

        ExactInterval Len(int a, int b)
        {
            Vector3d p = Mesh.GetVertex(a), q = Mesh.GetVertex(b);
            return Sqrt(Sq(I(p.x) - I(q.x)) + Sq(I(p.y) - I(q.y)) + Sq(I(p.z) - I(q.z)));
        }

        // position of c in the frame of the edge (a at the origin, b on +x), on the side y > 0
        // x = (B-A).(C-A) / L and y = |(B-A) x (C-A)| / L from the vertex coordinates: the law of cosines below subtracts nearly equal
        // squares on slivers (cancellation: the enclosure of y grows by up to 1e7 and inflates every disk unfolded through the triangle).
        P2 PlaceVec(int a, int b, int c, ExactInterval L)
        {
            Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b), pc = Mesh.GetVertex(c);
            ExactInterval bx = I(pb.x) - I(pa.x), by = I(pb.y) - I(pa.y), bz = I(pb.z) - I(pa.z);
            ExactInterval cx = I(pc.x) - I(pa.x), cy = I(pc.y) - I(pa.y), cz = I(pc.z) - I(pa.z);
            ExactInterval x = (bx * cx + by * cy + bz * cz) / L;
            ExactInterval nx = by * cz - bz * cy, ny = bz * cx - bx * cz, nz = bx * cy - by * cx;
            ExactInterval y = Sqrt(Sq(nx) + Sq(ny) + Sq(nz)) / L;
            return new P2(x, y);
        }

        // both enclosures hold the exact coordinate, so their meet does too: never wider than either, the law-of-cosines range at huge and
        // tiny scales (PlaceVec squares the cross product, about L^4, which overflows earlier and underflows to y.Lo = -4.9e-324),
        // and y >= 0 as before. An empty meet cannot happen for two rigorous enclosures; then the hull (ExactInterval holds no NaN bound: a failed
        // operation gives the whole line, which the meet absorbs).
        internal static ExactInterval Meet(ExactInterval a, ExactInterval b)
        {
            double lo = Math.Max(a.Lo, b.Lo), hi = Math.Min(a.Hi, b.Hi);
            return lo <= hi ? new ExactInterval(lo, hi) : new ExactInterval(Math.Min(a.Lo, b.Lo), Math.Max(a.Hi, b.Hi));
        }

        P2 Place(int a, int b, int c, ExactInterval L)
        {
            if (UsePlaceVec) {
                P2 v = PlaceVec(a, b, c, L), c0 = PlaceCosines(a, b, c, L);
                return new P2(Meet(v.X, c0.X), Meet(v.Y, c0.Y));
            }
            return PlaceCosines(a, b, c, L);
        }

        /// <summary> Test hook: the placement of vertex 2 in the frame of the edge (0, 1) of the three given points; which = 0 the default (meet), 1 PlaceVec alone, 2 the law of cosines alone. </summary>
        internal static (ExactInterval X, ExactInterval Y) PlaceForTests(Vector3d a, Vector3d b, Vector3d c, int which)
        {
            var m = DMesh3.WithoutNormals();
            m.AppendVertex(a); m.AppendVertex(b); m.AppendVertex(c);
            var g = new ExactMeshGeodesicDistance(m);
            ExactInterval L = g.Len(0, 1);
            P2 r = which == 1 ? g.PlaceVec(0, 1, 2, L) : which == 2 ? g.PlaceCosines(0, 1, 2, L) : g.Place(0, 1, 2, L);
            return (r.X, r.Y);
        }

        P2 PlaceCosines(int a, int b, int c, ExactInterval L)
        {
            ExactInterval la = Len(a, c), lb = Len(b, c);
            ExactInterval x = (Sq(la) - Sq(lb) + Sq(L)) / (I(2) * L);
            ExactInterval y = Sqrt(Sq(la) - Sq(x));
            return new P2(x, y);
        }

        static ExactInterval Dist(P2 s, ExactInterval x, ExactInterval y) => Sqrt(Sq(x - s.X) + Sq(y - s.Y));

        // the box of a window's disk; y <= 0 (the origin lies on or behind the edge's line, Appendix A.3)
        static P2 Box(Window w)
        {
            ExactInterval x = I(w.Cx) + new ExactInterval(-w.R, w.R);
            ExactInterval y = I(w.Cy) + new ExactInterval(-w.R, w.R);
            return new P2(x, new ExactInterval(y.Lo, Math.Min(0, y.Hi)));
        }

        // the window's distance function over the parameter interval [l, r] of its edge
        static ExactInterval Fn(Window w, P2 s, double l, double r) => Dist(s, new ExactInterval(l, r), I(0)) + new ExactInterval(w.SigLo, w.SigHi);

        int Third(int f, int a, int b) { Index3i t = Mesh.GetTriangle(f); for (int k = 0; k < 3; ++k) if (t[k] != a && t[k] != b) return t[k]; return -1; }
        int Other(int e, int f) { Index2i et = Mesh.GetEdgeT(e); return et.a == f ? et.b : et.a; }
        int Side(int e, int f) => 2 * e + (Mesh.GetEdgeT(e).a == f ? 0 : 1);

        void SetLower(int v, double d) { if (d < lo[v]) { lo[v] = d; if (kind[v] == 1) queue.EnqueueOrDecreaseVertex(v, d); } }
        void SetUpper(int v, double d) { if (d < up[v]) up[v] = d; }

        // ------------------------------------------------------------------ vertex classification (A5, A7)

        // the vertices around v in fan order (v interior and manifold)
        List<int> Fan(int v)
        {
            var tris = new List<int>(); foreach (int t in Mesh.VtxTrianglesItr(v)) tris.Add(t);
            var order = new List<int>();
            int t0 = tris[0]; Index3i tri = Mesh.GetTriangle(t0);
            int k = tri.a == v ? 0 : tri.b == v ? 1 : 2;
            int first = tri[(k + 1) % 3], cur = tri[(k + 2) % 3], curT = t0;
            order.Add(first);
            for (int guard = 0; guard <= tris.Count && cur != first; ++guard) {
                order.Add(cur);
                int e = Mesh.FindEdge(v, cur); int next = Other(e, curT);
                if (next < 0) break;
                int nb = Third(next, v, cur); curT = next; cur = nb;
            }
            return order;
        }

        // the corner angle at p between u = a - p and w = b - p, enclosed: atan2(|u x w|, u . w) by CoreMath.Atan2 at the
        // corners of the argument box (the box lies in y > 0, so its directions form an arc whose ends are corners), widened
        // by two spacings on each side. An assumption, not a proof: CoreMath.Atan2 is the CORE-MATH port, and its correct
        // rounding (error at most half a spacing) is an empirical claim backed by bit-exact tests against a BigInteger
        // reference, random and on the hard-to-round cases (docs/SOURCES.md, "Correctly rounded sin, cos, atan2, exp, log"),
        // not re-derived for the port. The widening by two spacings leaves a margin of 1.5 spacings beyond that claim.
        ExactInterval CornerAngle(int p, int a, int b) => CornerAngle(Mesh.GetVertex(p), Mesh.GetVertex(a), Mesh.GetVertex(b));

        internal static ExactInterval CornerAngle(Vector3d P, Vector3d A, Vector3d B)
        {
            ExactInterval ux = I(A.x) - I(P.x), uy = I(A.y) - I(P.y), uz = I(A.z) - I(P.z);
            ExactInterval wx = I(B.x) - I(P.x), wy = I(B.y) - I(P.y), wz = I(B.z) - I(P.z);
            ToUnit(ref ux, ref uy, ref uz); ToUnit(ref wx, ref wy, ref wz);
            ExactInterval cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx;
            ExactInterval y = Sqrt(Sq(cx) + Sq(cy) + Sq(cz)), x = ux * wx + uy * wy + uz * wz;
            if (!(y.Lo > 0)) return new ExactInterval(0, Math.PI * 2);
            double mn = double.MaxValue, mx = double.MinValue;
            foreach (double yy in new[] { y.Lo, y.Hi })
                foreach (double xx in new[] { x.Lo, x.Hi }) {
                    double t = CoreMath.Atan2(yy, xx); mn = Math.Min(mn, t); mx = Math.Max(mx, t);
                }
            return new ExactInterval(ExactInterval.Down(ExactInterval.Down(mn)), ExactInterval.Up(ExactInterval.Up(mx)));
        }

        // the vector times the power of two that brings its largest component into [1, 2): the angle stays, and the fourth powers of
        // the lengths in the sums above stay in range at every scale (at 2^300 they overflowed, and a convex vertex became a pseudo-source)
        static void ToUnit(ref ExactInterval x, ref ExactInterval y, ref ExactInterval z)
        {
            double m = Math.Max(Math.Max(Mag(x), Mag(y)), Mag(z));
            if (!(m > 0) || double.IsInfinity(m)) return;
            int e = -gs.IntrinsicTriangulation.binary_exponent(m);
            x = Scaled(x, e); y = Scaled(y, e); z = Scaled(z, e);
        }
        static double Mag(ExactInterval a) => Math.Max(Math.Abs(a.Lo), Math.Abs(a.Hi));
        // exact, except where an end becomes subnormal (or is rounded up from there to 2^-1022): that one is rounded, then moved outward
        internal static ExactInterval Scaled(ExactInterval a, int e)
        {
            double lo = ExactPoint3.ScaleB(a.Lo, e), hi = ExactPoint3.ScaleB(a.Hi, e);
            return new ExactInterval(a.Lo != 0 && Math.Abs(lo) <= MinNormal ? ExactInterval.Down(lo) : lo, a.Hi != 0 && Math.Abs(hi) <= MinNormal ? ExactInterval.Up(hi) : hi);
        }
        const double MinNormal = 2.2250738585072014E-308;      // 2^-1022

        void Classify()
        {
            // a vertex without triangles carries no surface: no path passes through it (it stays unreachable, NaN)
            // FlatVertices counts exactly flat vertices before a source is forced to kind 1 (a flat source still emits)
            FlatVertices = 0;
            foreach (int v in Mesh.VertexIndices()) {
                lastWasFlat = false;
                kind[v] = Mesh.GetVtxTriangleCount(v) == 0 ? (byte)0 : (byte)VertexKind(v);
                if (lastWasFlat && kind[v] == 0) ++FlatVertices;
            }
        }

        /// <summary> 0: the vertex needs no emission: certainly convex (no shortest path passes through it, Fact F), or exactly
        /// flat (an interior vertex of angle sum exactly 2 pi, decided by exact predicates without a tolerance: a shortest path
        /// through it is straight, and the ordinary windows already carry the straight continuation, A7' of the design note,
        /// Appendix A.6). 1: a pseudo-source (a boundary vertex, or neither certainly convex nor exactly flat: a saddle, a
        /// nearly flat vertex whose sum may exceed 2 pi by rounding noise). For tests. </summary>
        internal int VertexKind(int v)
        {
            lastWasFlat = false;
            if (Mesh.IsBoundaryVertex(v)) return 1;
            var fan = Fan(v);
            // a walk that stopped early (or wrapped twice) does not see every corner: never certainly convex
            if (fan.Count != Mesh.GetVtxTriangleCount(v)) return 1;
            ExactInterval sum = I(0);
            for (int i = 0; i < fan.Count; ++i) sum = sum + CornerAngle(v, fan[i], fan[(i + 1) % fan.Count]);
            // Math.PI is the double below pi, so 2 * Math.PI (an exact doubling) is below 2 pi
            if (sum.Hi < 2 * Math.PI) return 0;
            if (!FlatVerticesEmit && IsExactlyFlat(v, fan)) { lastWasFlat = true; return 0; }
            return 1;
        }

        /// <summary> whether the vertex is an interior vertex of angle sum exactly 2 pi (the exact flatness test of A.5), whatever the
        /// run's settings; used by <see cref="PolyhedralGeodesicDistance"/>, whose clips are closed (carry the ray) at these vertices only </summary>
        internal bool IsFlatVertex(int v)
        {
            if (Mesh.GetVtxTriangleCount(v) == 0 || Mesh.IsBoundaryVertex(v)) return false;
            var fan = Fan(v);
            return fan.Count == Mesh.GetVtxTriangleCount(v) && IsExactlyFlat(v, fan);
        }

        /// <summary> the pre-A7' behaviour (S1): every vertex that is not certainly convex is a pseudo-source, flat ones included.
        /// For tests, which compare the two. </summary>
        bool lastWasFlat;           // the last VertexKind call returned 0 because the vertex is exactly flat
        internal bool FlatVerticesEmit;
        /// <summary> the number of vertices of the last run that are exactly flat and so of kind 0 without being certainly
        /// convex. For tests </summary>
        internal int FlatVertices;
        /// <summary> whether the vertex has emitted in the last run. For tests </summary>
        internal bool Emitted(int v) => emitted != null && emitted[v] < double.PositiveInfinity;
        internal int Kind(int v) => kind[v];

        // ---- the exact flatness test of A.5 (all predicates exact, on the double coordinates)

        static Vector2d Project(int axis, Vector3d q) => axis == 0 ? new Vector2d(q.y, q.z) : axis == 1 ? new Vector2d(q.z, q.x) : new Vector2d(q.x, q.y);
        static int Orient2(int axis, Vector3d p, Vector3d a, Vector3d b) => ExactPredicates.Orient2d(Project(axis, p), Project(axis, a), Project(axis, b));
        // a coordinate plane on which the triangle (p, a, b) does not project to a segment; 2 if it is degenerate (all three
        // projections are segments), and then every Orient2 of the callers is 0, so their sign tests reject
        static int RegularAxis(Vector3d p, Vector3d a, Vector3d b)
        {
            for (int ax = 0; ax < 2; ++ax) if (Orient2(ax, p, a, b) != 0) return ax;
            return 2;
        }

        /// <summary> the angle sum at the interior vertex v (neighbours in fan order) is exactly 2 pi: (i) a coplanar fan of
        /// sectors that all turn the same way and wind once, or (ii) a straight fold: two opposite neighbours on a line
        /// through v and each half a coplanar fan on one side of that line (Appendix A.5) </summary>
        internal bool IsExactlyFlat(int v, List<int> fan)
        {
            int k = fan.Count;
            Vector3d P = Mesh.GetVertex(v); var N = new Vector3d[k];
            for (int i = 0; i < k; ++i) N[i] = Mesh.GetVertex(fan[i]);
            return CoplanarFan(P, N) || StraightFold(P, N);
        }

        internal static bool CoplanarFan(Vector3d P, Vector3d[] N)
        {
            int k = N.Length, ax = RegularAxis(P, N[0], N[1]);
            for (int i = 2; i < k; ++i) if (ExactPredicates.Orient3d(P, N[0], N[1], N[i]) != 0) return false;
            int s = Orient2(ax, P, N[0], N[1]), winding = 0;
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                if (s * Orient2(ax, P, N[i], N[j]) <= 0) return false;          // every sector turns the same way, by less than pi
                if (s * Orient2(ax, P, N[i], N[0]) > 0) {                        // the sector starts on the far side of the reference ray: it reaches or passes it?
                    int o = s * Orient2(ax, P, N[0], N[j]);
                    // o == 0: n_j lies on the reference line, and in the same direction as n_0 (the sector starts strictly behind n_0 and
                    // turns by less than pi, so it cannot end opposite to it): it ends exactly on the ray
                    if (o >= 0) ++winding;
                }
            }
            return winding == 1;                                                 // 2 pi times the winding number
        }

        internal static bool StraightFold(Vector3d P, Vector3d[] N)
        {
            int k = N.Length;
            for (int i = 0; i < k; ++i)
                for (int j = i + 1; j < k; ++j) {
                    Vector3d a = N[i], b = N[j];
                    if (Orient2(0, P, a, b) != 0 || Orient2(1, P, a, b) != 0 || Orient2(2, P, a, b) != 0) continue;     // collinear
                    // that a and b are on opposite sides of P needs no test of its own: a half whose last sector (from its last
                    // intermediate neighbour, strictly on one side of the line, to b) turns the same way as its first one ends on the
                    // ray opposite to a
                    if (FoldHalf(P, N, i, j) && FoldHalf(P, N, j, i)) return true;
                }
            return false;
        }

        // the neighbours from index `from` forward to `to` (cyclic): coplanar, all strictly on one side of the fold line, and
        // consecutive sectors turning the same way, so the half spans exactly pi
        internal static bool FoldHalf(Vector3d P, Vector3d[] N, int from, int to)
        {
            int k = N.Length, count = ((to - from + k) % k) - 1;     // intermediate neighbours; none: a and b adjacent, sg = 0 below rejects
            Vector3d a = N[from], m1 = N[(from + 1) % k];
            int ax = RegularAxis(P, a, m1);
            int sg = Orient2(ax, P, a, m1);
            Vector3d prev = a;
            for (int t = 1; t <= count + 1; ++t) {
                Vector3d cur = N[(from + t) % k];
                if (sg * Orient2(ax, P, prev, cur) <= 0) return false;                                  // turns the same way, by less than pi
                if (t <= count) {
                    if (ExactPredicates.Orient3d(P, a, m1, cur) != 0) return false;                    // in the half's plane
                    if (Orient2(ax, P, a, cur) != sg) return false;                                     // strictly on one side of the fold line
                }
                prev = cur;
            }
            return true;
        }

        // ------------------------------------------------------------------ compute

        public Result Compute(IEnumerable<int> sources)
        {
            int n = Mesh.MaxVertexID;
            // NaN until a successful run copies its bounds in, so a failure (or an exception) never leaves values that look valid
            Lower = new double[n]; Upper = new double[n];
            for (int v = 0; v < n; ++v) { Lower[v] = double.NaN; Upper[v] = double.NaN; }
            Status = Result.NotComputed;        // also if run throws: never the old Ok next to NaN arrays
            Status = run(sources);
            return Status;
        }

        Result run(IEnumerable<int> sources)
        {
            int n = Mesh.MaxVertexID;
            windows = new List<Window>();
            queue = new Heap(n);
            pendingByOrigin = new List<int>[n];
            lo = new double[n]; up = new double[n]; emitted = new double[n]; kind = new byte[n]; failed = false; Windows = 0; Compactions = 0;
            Emissions = Merges = Iterations = DominatedCalls = 0;
            DedupSubsumedW = DedupSupersededB = DedupTrimmedB = DedupRetiredPending = 0;
            BvhRebuilds = 0;
            for (int v = 0; v < n; ++v) { lo[v] = up[v] = emitted[v] = double.PositiveInfinity; }
            var src = new List<int>();
            if (sources != null) foreach (int s in sources) if (s >= 0 && s < n && Mesh.IsVertex(s) && !src.Contains(s)) src.Add(s);
            if (src.Count == 0) return Result.NoSource;
            foreach (int v in Mesh.VertexIndices()) if (Mesh.IsBowtieVertex(v)) return Result.NonManifoldInput;
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tri = Mesh.GetTriangle(t);
                Vector3d a = Mesh.GetVertex(tri.a), b = Mesh.GetVertex(tri.b), c = Mesh.GetVertex(tri.c);
                ExactInterval ux = I(b.x) - I(a.x), uy = I(b.y) - I(a.y), uz = I(b.z) - I(a.z), wx = I(c.x) - I(a.x), wy = I(c.y) - I(a.y), wz = I(c.z) - I(a.z);
                ExactInterval area2 = Sq(uy * wz - uz * wy) + Sq(uz * wx - ux * wz) + Sq(ux * wy - uy * wx);
                if (!(area2.Lo > 0)) return Result.DegenerateTriangles;
            }
            int ne = Mesh.MaxEdgeID;
            edgeLen = new ExactInterval[ne];
            sidePlace = new P2[2 * ne];
            bySide = new SideIndex[2 * ne];
            foreach (int e in Mesh.EdgeIndices()) {
                Index2i ev = Mesh.GetEdgeV(e), et = Mesh.GetEdgeT(e);
                ExactInterval el = Len(ev.a, ev.b);
                edgeLen[e] = el;
                sidePlace[2 * e] = Place(ev.a, ev.b, Third(et.a, ev.a, ev.b), el);
                if (et.b != DMesh3.InvalidID) sidePlace[2 * e + 1] = Place(ev.a, ev.b, Third(et.b, ev.a, ev.b), el);
            }
            AxisAlignedBox3d bounds = Mesh.CachedBounds;
            scale = Math.Max(bounds.Max.x - bounds.Min.x, Math.Max(bounds.Max.y - bounds.Min.y, bounds.Max.z - bounds.Min.z));
            Classify();
            foreach (int s in src) { lo[s] = 0; up[s] = 0; queue.EnqueueOrDecreaseVertex(s, 0); kind[s] = 1; }
            while (queue.Count > 0) {
                if (failed) return failure;
                if (Windows > MaxWindows || ++Iterations > 20L * MaxWindows) return Result.WindowLimit;
                queue.TryDequeue(out long id, out _);
                if (id < 0) { int v = (int)(-id - 1); if (lo[v] < emitted[v]) Emit(v); continue; }
                Window w = windows[(int)id];
                if (w.Done || !(w.O1 > w.O0)) continue;
                w.Done = true; bySide[Side(w.E, w.F)]?.MarkDone(w, windows, scale); Propagate(w);
            }
            if (failed) return failure;
            // Upper: an edge path is a real path
            var pq = new Heap();
            foreach (int v in Mesh.VertexIndices()) if (up[v] < double.PositiveInfinity) pq.Enqueue(v, up[v]);
            while (pq.TryDequeue(out long lv, out double key)) {
                int v = (int)lv;
                if (key > up[v]) continue;
                foreach (int u in Mesh.VtxVerticesItr(v)) { double c = (I(up[v]) + Len(v, u)).Hi; if (c < up[u]) { up[u] = c; pq.Enqueue(u, c); } }
            }
            // a vertex with a path (finite Upper) but no lower bound is a gap in the propagation, not an unreachable vertex
            for (int v = 0; v < n; ++v)
                if (Mesh.IsVertex(v) && up[v] < double.PositiveInfinity && !(lo[v] < double.PositiveInfinity)) return Result.LowerBoundMissing;
            for (int v = 0; v < n; ++v)
                if (Mesh.IsVertex(v) && lo[v] < double.PositiveInfinity && up[v] < double.PositiveInfinity) { Lower[v] = lo[v]; Upper[v] = up[v]; }
            return Result.Ok;
        }

        internal static bool ShouldRetirePendingEmission(bool done, bool merged, double o0, double o1) => !done && !merged && o1 > o0;

        // a pseudo-source (re-)emits: windows on the opposite edges of its faces, sigma below its current lower bound (A5)
        void Emit(int v)
        {
            ++Emissions;
            var pend = pendingByOrigin[v];
            if (pend != null && pend.Count > 0) {
                for (int i = 0; i < pend.Count; ++i) {
                    int oi = pend[i];
                    Window old = windows[oi];
                    // pend holds every window of origin v that Add created since the last emission: the emitted windows and also the
                    // windows propagated from them (not only the 1-ring). One that has not been processed (not Done) and not merged is
                    // retired: this emission re-propagates from the same vertex box DiskOfBox(V) with a lower SigLo, so the new
                    // generation reproduces its wedge with a smaller distance bound. This is the argument, not a proof in docs/internal/design;
                    // the evidence is the bit-identity of the bounds with master on the pinned mesh S1 (the UsePlaceVec = false run in MatchesMasterPinnedHash_*), which retires pending emissions and fires Rules 3a and 3b.
                    if (ShouldRetirePendingEmission(old.Done, old.Merged, old.O0, old.O1)) {
                        old.O0 = old.O1;
                        old.I0 = 1;
                        old.I1 = 0;
                        SideIndex oidx = bySide[Side(old.E, old.F)];
                        if (oidx != null) {
                            --oidx.LiveCount;
                            ++oidx.DeadCount;
                            if (old.TreeNode >= 0) {
                                oidx.RefreshAndPull(old.TreeNode, windows, scale);
                                old.TreeNode = -1;
                            }
                        }
                        ++DedupRetiredPending;
                    }
                }
                pend.Clear();
            }
            double sl = Math.Max(0, ExactInterval.Down(lo[v] - lo[v] * 1e-9));
            emitted[v] = sl;
            foreach (int nb in Mesh.VtxVerticesItr(v)) {
                ExactInterval l = Len(v, nb);
                SetLower(nb, (I(sl) + l).Lo);
                if (up[v] < double.PositiveInfinity) SetUpper(nb, (I(up[v]) + l).Hi);
            }
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i tri = Mesh.GetTriangle(t);
                int a = -1, b = -1; for (int k = 0; k < 3; ++k) if (tri[k] != v) { if (a < 0) a = tri[k]; else b = tri[k]; }
                int e = Mesh.FindEdge(a, b); int f2 = Other(e, t);
                if (f2 < 0) continue;               // the opposite edge is a boundary edge: its ends are neighbours of v (recorded above)
                ExactInterval L = edgeLen[e];
                P2 V = sidePlace[Side(e, t)];
                double r0 = DiskOfBox(V, out double vx, out double vy);
                Add(new Window { E = e, F = f2, Origin = v, SigLo = sl, SigHi = up[v], Cx = vx, Cy = -vy, R = r0, O0 = 0, O1 = L.Hi, I0 = 0, I1 = L.Lo });
            }
        }

        /// <summary> a disk (centre, returned radius) containing the box: the centre is the box's computed midpoint, the radius
        /// the sum of the half widths (at least the half diagonal, and no underflow of squares) plus the midpoint's rounding </summary>
        internal static double DiskOfBox(P2 box, out double cx, out double cy)
        {
            cx = Mid(box.X); cy = Mid(box.Y);
            double hx = HalfWidth(box.X), hy = HalfWidth(box.Y);
            return ExactInterval.Up(ExactInterval.Up(hx + hy) + 2 * (Ulp(cx) + Ulp(cy)));
        }

        // ------------------------------------------------------------------ pruning (A4), subsumption, merging (A6)

        // a vertex at (vx, vy) with a certified upper bound reaches every point of [l, r] more cheaply than w
        bool VertexBeats(Window w, P2 s, ExactInterval vx, ExactInterval vy, int v, double l, double r)
        {
            if (!(up[v] < double.PositiveInfinity)) return false;
            double sup = Math.Max(Dist(new P2(vx, vy), I(l), I(0)).Hi, Dist(new P2(vx, vy), I(r), I(0)).Hi);
            return Fn(w, s, l, r).Lo > (I(up[v]) + I(sup)).Hi;
        }

        void TrimByVertex(Window w, P2 s, ExactInterval vx, ExactInterval vy, int v, List<(double l, double r)> segs)
        {
            for (int k = 0; k < segs.Count; ++k) {
                var (l, r) = segs[k];
                if (VertexBeats(w, s, vx, vy, v, l, r)) { segs[k] = (r, r); continue; }
                double a = l, b = r;
                for (int it = 0; it < 8; ++it) { double m = 0.5 * a + 0.5 * b; if (VertexBeats(w, s, vx, vy, v, l, m)) a = m; else b = m; }
                if (a > l) l = a;
                a = l; b = r;
                for (int it = 0; it < 8; ++it) { double m = 0.5 * a + 0.5 * b; if (VertexBeats(w, s, vx, vy, v, m, r)) b = m; else a = m; }
                if (b < r) r = b;
                segs[k] = (l, r);
            }
        }

        // outward-rounded enclosure of phi(u, v) = u / sqrt(u^2 + v^2) (v >= 0): monotone increasing in u;
        // decreasing in v for u > 0, increasing in v for u < 0; ExactInterval division maps underflow/NaN to [-Inf, +Inf], clamped to [-1, 1]
        static double SlopeBound(double u, double v, bool isLo)
        {
            if (u == 0) return v > 0 ? 0 : (isLo ? -1 : 1);
            if (v == 0) return u > 0 ? 1 : -1;
            ExactInterval q = I(u) / Sqrt(Sq(I(u)) + Sq(I(v)));
            return Math.Max(-1, Math.Min(1, isLo ? q.Lo : q.Hi));
        }

        /// <summary> outward-rounded enclosure of d/dt sqrt((t - x)^2 + y^2) over t in [l, r], (x, y) in s (s.Y.Hi &lt;= 0) </summary>
        internal static ExactInterval Slope(P2 s, double l, double r)
        {
            double vLo = -s.Y.Hi, vHi = -s.Y.Lo;
            double uLo = (I(l) - s.X).Lo, uHi = (I(r) - s.X).Hi;
            double slo = SlopeBound(uLo, uLo > 0 ? vHi : vLo, true);
            double shi = SlopeBound(uHi, uHi < 0 ? vHi : vLo, false);
            return new ExactInterval(slo, shi);
        }

        static bool IsFiniteDouble(double x) => !double.IsNaN(x) && !double.IsInfinity(x);

        // Certified witness check for Dominated(a, sa, b, sb, l, r): if some valid pair (pa in sa, pb in sb) with
        // (aSigLo, bSigHi) satisfies dist(pa, (t, 0)) + aSigLo <= dist(pb, (t, 0)) + bSigHi for every t in [l, r],
        // then no outward-rounded interval or Clarke MV check in Dominated can ever prove Fn(a) > Fn(b) on any
        // sub-interval of [l, r]. Here ya = sa.Y.Hi <= 0, yb = sb.Y.Lo <= 0 minimize |t - pa| - |t - pb| on y <= 0
        // against worst-case (y_b), and f(t) = dist(pa, t) - dist(pb, t) + (aSigLo - bSigHi) has at most one interior
        // local maximum (at the line through pa and pb when ya < yb < 0, or the cusp t = xb when yb == 0).
        internal static bool CannotDominate(double aSigLo, P2 sa, double bSigHi, P2 sb, double l, double r)
        {
            double ya = sa.Y.Hi, yb = sb.Y.Lo;
            if (!(ya <= 0 && yb <= 0) || !IsFiniteDouble(ya) || !IsFiniteDouble(yb)) return false;
            if (!IsFiniteDouble(sa.X.Lo) || !IsFiniteDouble(sa.X.Hi) || !IsFiniteDouble(sb.X.Lo) || !IsFiniteDouble(sb.X.Hi)) return false;
            if (!IsFiniteDouble(aSigLo) || !IsFiniteDouble(bSigHi)) return false;

            double xa, xb;
            if (r <= sa.X.Lo && r <= sb.X.Lo) {
                xa = sa.X.Lo; xb = sb.X.Hi;
            } else if (l >= sa.X.Hi && l >= sb.X.Hi) {
                xa = sa.X.Hi; xb = sb.X.Lo;
            } else {
                double ovLo = Math.Max(sa.X.Lo, sb.X.Lo), ovHi = Math.Min(sa.X.Hi, sb.X.Hi);
                if (ovLo <= ovHi) {
                    double m = 0.5 * l + 0.5 * r;
                    double xm = Math.Min(ovHi, Math.Max(ovLo, m));
                    xa = xm; xb = xm;
                } else if (sa.X.Hi < sb.X.Lo) {
                    xa = sa.X.Hi; xb = sb.X.Lo;
                } else {
                    xa = sa.X.Lo; xb = sb.X.Hi;
                }
            }

            if (xa == xb && ya == yb && aSigLo <= bSigHi) return true;

            ExactInterval sigDiff = I(aSigLo) - I(bSigHi);
            ExactInterval pairDist = Sqrt(Sq(I(xa) - I(xb)) + Sq(I(ya) - I(yb)));
            if ((pairDist + sigDiff).Hi <= 0) return true;

            P2 pa = new P2(I(xa), I(ya)), pb = new P2(I(xb), I(yb));
            if (((Dist(pa, I(l), I(0)) - Dist(pb, I(l), I(0))) + sigDiff).Hi > 0) return false;
            if (((Dist(pa, I(r), I(0)) - Dist(pb, I(r), I(0))) + sigDiff).Hi > 0) return false;

            if (yb < 0 && ya >= yb) return true;
            if (yb == 0) return xb <= l || xb >= r;
            ExactInterval ts = (I(ya) * I(xb) - I(yb) * I(xa)) / (I(ya) - I(yb));
            return ts.Hi <= l || ts.Lo >= r;
        }

        // the parts of [l, r] (inside b's inner interval) where a is certainly worse than b, to resolution (r - l) / 2^depth
        // (Hansen-Walster monotonicity + depth-step 1D bisection and Clarke Mean-Value Form in ExactInterval)
        void Dominated(Window a, P2 sa, Window b, P2 sb, double l, double r, int depth, List<(double l, double r)> rem)
        {
            if (!(r > l)) return;
            ++DominatedCalls;
            ExactInterval fa = Fn(a, sa, l, r), fb = Fn(b, sb, l, r);
            if (fa.Lo > fb.Hi) { rem.Add((l, r)); return; }
            if (fa.Hi <= fb.Lo) return;
            if (!DisableCannotDominateForTests && CannotDominate(a.SigLo, sa, b.SigHi, sb, l, r)) return;
            ExactInterval dg = Slope(sa, l, r) - Slope(sb, l, r);
            if (dg.Lo >= 0) {
                if (Fn(a, sa, l, l).Lo > Fn(b, sb, l, l).Hi) { rem.Add((l, r)); return; }
                if (Fn(a, sa, r, r).Lo > Fn(b, sb, r, r).Hi) {
                    double lo = l, hi = r;
                    for (int it = 0; it < depth; ++it) {
                        double mid = 0.5 * lo + 0.5 * hi;
                        if (Fn(a, sa, mid, mid).Lo > Fn(b, sb, mid, mid).Hi) hi = mid; else lo = mid;
                    }
                    if (r > hi) rem.Add((hi, r));
                }
                return;
            }
            if (dg.Hi <= 0) {
                if (Fn(a, sa, r, r).Lo > Fn(b, sb, r, r).Hi) { rem.Add((l, r)); return; }
                if (Fn(a, sa, l, l).Lo > Fn(b, sb, l, l).Hi) {
                    double lo = l, hi = r;
                    for (int it = 0; it < depth; ++it) {
                        double mid = 0.5 * lo + 0.5 * hi;
                        if (Fn(a, sa, mid, mid).Lo > Fn(b, sb, mid, mid).Hi) lo = mid; else hi = mid;
                    }
                    if (lo > l) rem.Add((l, lo));
                }
                return;
            }
            double m = 0.5 * l + 0.5 * r;
            ExactInterval mv = (Fn(a, sa, m, m) - Fn(b, sb, m, m)) + dg * (new ExactInterval(l, r) - I(m));
            if (mv.Lo > 0) { rem.Add((l, r)); return; }
            if (mv.Hi <= 0) return;
            if (depth == 0) return;
            Dominated(a, sa, b, sb, l, m, depth - 1, rem); Dominated(a, sa, b, sb, m, r, depth - 1, rem);
        }

        static List<(double l, double r)> Minus(List<(double l, double r)> segs, List<(double l, double r)> rem)
        {
            var result = new List<(double l, double r)>();
            foreach (var sg in segs) {
                var cur = new List<(double l, double r)> { sg };
                foreach (var x in rem) {
                    var next = new List<(double l, double r)>();
                    foreach (var c in cur) {
                        if (x.r <= c.l || x.l >= c.r) { next.Add(c); continue; }
                        if (x.l > c.l) next.Add((c.l, x.l));
                        if (x.r < c.r) next.Add((x.r, c.r));
                    }
                    cur = next;
                }
                result.AddRange(cur);
            }
            return result;
        }

        static double CentreDistanceUp(Window a, Window b)
        {
            ExactInterval d = Sqrt(Sq(I(a.Cx) - I(b.Cx)) + Sq(I(a.Cy) - I(b.Cy)));
            return d.Hi;
        }

        /// <summary> exact disk containment test: returns true only when every point in inner's disk lies inside outer's disk. </summary>
        internal static bool DiskContains(double outerCx, double outerCy, double outerR, double innerCx, double innerCy, double innerR)
        {
            if (!(innerR <= outerR)) return false;
            if (outerCx == innerCx && outerCy == innerCy) return true;
            ExactInterval dx = I(outerCx) - I(innerCx);
            if (dx.Lo > outerR || -dx.Hi > outerR) return false;
            ExactInterval dy = I(outerCy) - I(innerCy);
            if (dy.Lo > outerR || -dy.Hi > outerR) return false;
            return RoundUpSum(Sqrt(Sq(dx) + Sq(dy)).Hi, innerR) <= outerR;
        }

        static bool DiskContains(Window outer, Window inner) =>
            DiskContains(outer.Cx, outer.Cy, outer.R, inner.Cx, inner.Cy, inner.R);

        /// <summary> applies Cause 3 Rule 3a segment filtering: removes wholly covered segments cleanly without splitting. </summary>
        internal static bool ApplyRule3aSegmentFilter(
            List<(double l, double r)> segs,
            double bO0, double bO1,
            bool fullInnerOk,
            double wI0, double wI1,
            double bI0, double bI1,
            bool innerSubOk)
        {
            if (fullInnerOk) {
                int before = segs.Count;
                segs.RemoveAll(t => t.l >= bO0 && t.r <= bO1);
                return segs.Count < before;
            }
            if (innerSubOk) {
                int before = segs.Count;
                segs.RemoveAll(t => t.l >= bO0 && t.r <= bO1 && bI0 <= Math.Max(wI0, t.l) && Math.Min(wI1, t.r) <= bI1);
                return segs.Count < before;
            }
            return false;
        }

        readonly List<long> queryHits = new List<long>();
        readonly List<int> dirtyLeaves = new List<int>();

        void Add(Window w)
        {
            Index2i ev = Mesh.GetEdgeV(w.E); ExactInterval L = edgeLen[w.E]; P2 s = Box(w);
            double tol = 1e-12 * L.Hi;
            var segs = new List<(double l, double r)> { (w.O0, w.O1) };
            int z = Third(w.F, ev.a, ev.b); int side = Side(w.E, w.F); P2 Z = sidePlace[side];
            TrimByVertex(w, s, I(0), I(0), ev.a, segs); TrimByVertex(w, s, L, I(0), ev.b, segs); TrimByVertex(w, s, Z.X, Z.Y, z, segs);
            segs.RemoveAll(t => !(t.r > t.l)); if (segs.Count == 0) return;      // only empty pieces: a short piece is no certified drop
            SideIndex idx = bySide[side];
            if (idx == null) { idx = new SideIndex(); bySide[side] = idx; }
            if (idx.DeadCount > 0 && (ForceCompaction || idx.DeadCount > 8 && 2 * idx.DeadCount > idx.TotalListCount)) {
                idx.Compact(windows, scale, !DisableBvhForTests);
                ++Compactions;
            }
            if (idx.LiveCount > 0) {
                double segL = double.MaxValue, segR = double.MinValue;
                foreach (var t in segs) { segL = Math.Min(segL, t.l); segR = Math.Max(segR, t.r); }
                CollectHits(idx, windows, w, s, segL, segR, tol, queryHits);
                dirtyLeaves.Clear();
                bool aborted = ProcessHits(idx, queryHits, w, s, L, ev, segL, segR, tol, ref segs);
                for (int i = 0; i < dirtyLeaves.Count; ++i)
                    idx.RefreshAndPull(dirtyLeaves[i], windows, scale);
                if (ValidateBvhForTests && !idx.IsConsistentForTests(windows, scale))
                    throw new InvalidOperationException("stale BVH node after a window changed");
                if (aborted) return;
                SupersedeSameOrigin(idx, queryHits, w, segs, tol);
            }
            foreach (var sg in segs) {
                var c = new Window { E = w.E, F = w.F, Origin = w.Origin, SigLo = w.SigLo, SigHi = w.SigHi, Cx = w.Cx, Cy = w.Cy, R = w.R,
                    O0 = sg.l, O1 = sg.r, I0 = Math.Max(w.I0, sg.l), I1 = Math.Min(w.I1, sg.r) };
                int oi = windows.Count;
                windows.Add(c);
                if (idx.Append(oi, windows, scale, !DisableBvhForTests)) ++BvhRebuilds;
                var pend = pendingByOrigin[c.Origin];
                if (pend == null) { pend = new List<int>(); pendingByOrigin[c.Origin] = pend; }
                pend.Add(oi);
                ++Windows;
                Record(c, L, ev.a, ev.b);
                queue.Enqueue(oi, Fn(c, s, c.O0, c.O1).Lo);
            }
        }

        void MarkLeafDirty(int leafNode)
        {
            if (leafNode < 0) return;
            for (int i = 0; i < dirtyLeaves.Count; ++i) if (dirtyLeaves[i] == leafNode) return;
            dirtyLeaves.Add(leafNode);
        }

        static void QueryBvh(SideIndex idx, List<Window> windows, int nodeIdx, Window w, P2 s, double segL, double segR, double tol,
            double wx0, double wx1, double wy0, double wy1, List<long> hits)
        {
            Node nd = idx.Nodes[nodeIdx];
            if (nd.LiveCount == 0 || nd.AllMaxO1 < segL - tol || nd.AllMinO0 > segR + tol) return;
            ulong originBit = 1UL << (w.Origin & 63);
            bool hasOriginBit = (nd.OriginMask & originBit) != 0;
            bool canSubsume = hasOriginBit && !(nd.MinSigLo > w.SigLo) &&
                !(w.R > nd.MaxR || w.Cx < nd.SubMinX || w.Cx > nd.SubMaxX || w.Cy < nd.SubMinY || w.Cy > nd.SubMaxY);
            bool canMerge;
            if (w.I1 > w.I0) {
                canMerge = nd.NearNoInnerCount > 0 && (nd.NearNoInnerMask & originBit) != 0 &&
                    !(w.SigLo < nd.NearNoInnerMinLo || w.SigLo > nd.NearNoInnerMaxLo || w.SigHi < nd.NearNoInnerMinHi || w.SigHi > nd.NearNoInnerMaxHi);
            } else {
                canMerge = nd.NearAllCount > 0 && (nd.NearAllMask & originBit) != 0 &&
                    !(w.SigLo < nd.NearAllMinLo || w.SigLo > nd.NearAllMaxLo || w.SigHi < nd.NearAllMinHi || w.SigHi > nd.NearAllMaxHi);
            }
            bool canOrigin = canSubsume || canMerge;
            bool canRevSub = hasOriginBit && !(w.SigLo > nd.MaxSigLo) &&
                !(wx1 < nd.SubMinX || wx0 > nd.SubMaxX || wy1 < nd.SubMinY || wy0 > nd.SubMaxY);

            bool canDominateW = false;
            if (nd.HasInner) {
                double ovL = Math.Max(segL, nd.MinI0), ovR = Math.Min(segR, nd.MaxI1);
                if (ovR > ovL) {
                    double bSigEff = (I(nd.InMinSigHi) - I(nd.InRad)).Lo;
                    canDominateW = !CannotDominate(w.SigLo, s, bSigEff, new P2(I(nd.InCx), I(nd.InCy)), ovL, ovR);
                }
            }

            bool canCutB = false;
            if (w.I1 > w.I0) {
                double ovL = Math.Max(nd.AllMinO0, w.I0), ovR = Math.Min(nd.AllMaxO1, w.I1);
                if (ovR > ovL && !(w.I0 > nd.AllMaxO0 && w.I1 < nd.AllMinO1)) {
                    double bSigEff = (I(nd.MaxSigLo) + I(nd.AllRad)).Hi;
                    canCutB = !CannotDominate(bSigEff, new P2(I(nd.AllCx), I(nd.AllCy)), w.SigHi, s, ovL, ovR);
                }
            }

            if (!canOrigin && !canDominateW && !canCutB && !canRevSub) return;

            if (nd.IsLeaf) {
                for (int i = nd.Lo; i < nd.Hi; ++i) {
                    int oi = idx.BvhItems[i];
                    Window b = windows[oi];
                    if (!(b.O1 > b.O0) || b.O1 < segL - tol || b.O0 > segR + tol) continue;
                    int act = 0;
                    if (canOrigin && b.Origin == w.Origin) act |= 1;
                    if (canDominateW && b.I1 > b.I0) act |= 2;
                    if (canCutB && w.I1 > w.I0) act |= 4;
                    if (canRevSub && b.Origin == w.Origin) act |= 8;
                    if (act != 0) hits.Add(((long)oi << 4) | (uint)act);
                }
                return;
            }
            QueryBvh(idx, windows, nd.Left, w, s, segL, segR, tol, wx0, wx1, wy0, wy1, hits);
            QueryBvh(idx, windows, nd.Right, w, s, segL, segR, tol, wx0, wx1, wy0, wy1, hits);
        }

        /// <summary>
        /// The candidates of new window w on one side: the BVH query plus the unindexed tail, in window-index order, the order
        /// of the linear scan this replaces (the order decides merges and the segment splits of ProcessHits).
        /// </summary>
        static void CollectHits(SideIndex idx, List<Window> windows, Window w, P2 s, double segL, double segR, double tol, List<long> hits)
        {
            double wx0 = ExactInterval.Down(w.Cx - w.R), wx1 = ExactInterval.Up(w.Cx + w.R);
            double wy0 = ExactInterval.Down(w.Cy - w.R), wy1 = ExactInterval.Up(w.Cy + w.R);
            hits.Clear();
            if (idx.NodeCount > 0)
                QueryBvh(idx, windows, 0, w, s, segL, segR, tol, wx0, wx1, wy0, wy1, hits);
            for (int i = 0; i < idx.Tail.Count; ++i) {
                int oi = idx.Tail[i];
                Window b = windows[oi];
                if (!(b.O1 > b.O0) || b.O1 < segL - tol || b.O0 > segR + tol) continue;
                int act = 6 | (b.Origin == w.Origin ? 9 : 0);
                hits.Add(((long)oi << 4) | (uint)act);
            }
            if (hits.Count > 1) hits.Sort();
        }

        /// <summary>
        /// Test hook: windows given as rows {origin, sigLo, sigHi, cx, cy, r, o0, o1, i0, i1, done}, indexed in order
        /// (a BVH forms once more than 64 are live); returns the packed (index &lt;&lt; 4 | act) hits of query q.
        /// </summary>
        internal static long[] HitsForTests(double[][] rows, double[] q, double segL, double segR, bool allowBvh, out int bvhNodes)
        {
            Window Make(double[] r) => new Window {
                Origin = (int)r[0], SigLo = r[1], SigHi = r[2], Cx = r[3], Cy = r[4], R = r[5],
                O0 = r[6], O1 = r[7], I0 = r[8], I1 = r[9], Done = r.Length > 10 && r[10] != 0
            };
            var wins = new List<Window>();
            var idx = new SideIndex();
            foreach (var r in rows) {
                wins.Add(Make(r));
                idx.Append(wins.Count - 1, wins, 1.0, allowBvh);
            }
            bvhNodes = idx.NodeCount;
            Window w = Make(q);
            var hits = new List<long>();
            CollectHits(idx, wins, w, Box(w), segL, segR, 1e-12, hits);
            return hits.ToArray();
        }

        /// <summary> Test hook: true when the BVH built over the given window rows (as HitsForTests) has every node equal to its recomputation from the raw windows. </summary>
        internal static bool BvhConsistentForTests(double[][] rows)
        {
            var wins = new List<Window>();
            var idx = new SideIndex();
            foreach (var r in rows) {
                wins.Add(new Window { Origin = (int)r[0], SigLo = r[1], SigHi = r[2], Cx = r[3], Cy = r[4], R = r[5], O0 = r[6], O1 = r[7], I0 = r[8], I1 = r[9], Done = r.Length > 10 && r[10] != 0 });
                idx.Append(wins.Count - 1, wins, 1.0, true);
            }
            return idx.NodeCount > 0 && idx.IsConsistentForTests(wins, 1.0);
        }

        internal static bool BvhRetainsInfiniteSigHiNearCandidateForTests(double scale)
        {
            var wins = new List<Window>(72);
            var idx = new SideIndex();
            for (int i = 0; i < 70; ++i) {
                wins.Add(new Window {
                    Origin = 3, Done = i > 0,
                    SigLo = 1.0, SigHi = i == 0 ? double.PositiveInfinity : 2.0,
                    Cx = -2.0 + i * 0.01, Cy = -3.0, R = 0.0,
                    O0 = 0.0, O1 = 1.0, I0 = 1.0, I1 = 0.0
                });
                idx.Append(i, wins, scale, true);
            }
            // Use q.SigLo < 1.0 (within near tol), finite q.SigHi, and q.R > 0 so canSubsume is false and reach relies strictly on canMerge.
            var q = new Window {
                Origin = 3, SigLo = 1.0 - 1e-13, SigHi = 2.0,
                Cx = -2.0, Cy = -3.0, R = 1e-13,
                O0 = 0.0, O1 = 1.0, I0 = 0.2, I1 = 0.8
            };
            var hits = new List<long>();
            QueryBvh(idx, wins, 0, q, Box(q), 0.0, 1.0, 1e-12, -2.0, -2.0, -3.0, -3.0, hits);
            for (int i = 0; i < hits.Count; ++i)
                if ((int)(hits[i] >> 4) == 0 && ((hits[i] & 1L) != 0)) return true;
            return false;
        }

        internal static bool Rule3aCanSubsume(
            double bSigLo, double bSigHi, double bCx, double bCy, double bR,
            double wSigLo, double wSigHi, double wCx, double wCy, double wR,
            bool wHasInner, bool bHasInner, out bool fullInnerOk, out bool innerSubOk)
        {
            // A relaxation of the linear-scan version, which required wSigHi <= bSigHi for every subsumption: here a w without an
            // inner interval skips that test, so more windows are removed than on master (ValidateControlB: 864 vs 874 windows).
            // Not proven in docs/internal/design. Evidence: the bounds hash of the UsePlaceVec = false run equals master's pre-PlaceVec pin on S1 and MG2 (MatchesMasterPinnedHash_*), and the default run equals master's on every pinned mesh, in particular those with DedupSubsumedW > 0 (A1a, S1, MG2), and on the 72-run probe of
            // the PR review; a change here must keep those tests green.
            fullInnerOk = !wHasInner || wSigHi <= bSigHi;
            innerSubOk = bHasInner && bSigHi <= wSigHi && bR <= wR;
            return bSigLo <= wSigLo && DiskContains(bCx, bCy, bR, wCx, wCy, wR);
        }

        bool ProcessHits(SideIndex idx, List<long> hits, Window w, P2 s, ExactInterval L, Index2i ev,
            double segL, double segR, double tol, ref List<(double l, double r)> segs)
        {
            for (int hi = 0; hi < hits.Count; ++hi) {
                long packed = hits[hi];
                int oi = (int)(packed >> 4);
                int act = (int)(packed & 15L);
                Window b = windows[oi];
                if (!(b.O1 > b.O0) || b.O1 < segL - tol || b.O0 > segR + tol) continue;
                if ((act & 1) != 0 && b.Origin == w.Origin) {
                    if (Rule3aCanSubsume(b.SigLo, b.SigHi, b.Cx, b.Cy, b.R, w.SigLo, w.SigHi, w.Cx, w.Cy, w.R,
                            w.I1 > w.I0, b.I1 > b.I0, out bool fullInnerOk, out bool innerSubOk)) {
                        if (ApplyRule3aSegmentFilter(segs, b.O0, b.O1, fullInnerOk, w.I0, w.I1, b.I0, b.I1, innerSubOk)) {
                            ++DedupSubsumedW;
                            if (segs.Count == 0) return true;
                        }
                    }

                    double bScale = scale + Math.Abs(b.Cx) + Math.Abs(b.Cy);
                    bool maybeNear = !b.Done && !(b.I1 > b.I0 && w.I1 > w.I0) &&
                        !(b.R > 1e-11 * bScale) &&
                        !(Math.Abs(b.SigHi - w.SigHi) > 1e-12 * (scale + Math.Abs(b.SigHi))) &&
                        !(Math.Abs(b.SigLo - w.SigLo) > 1e-12 * (scale + Math.Abs(b.SigHi)));
                    if (maybeNear) {
                        double dc = CentreDistanceUp(b, w);
                        double mr = Math.Max(b.R, w.R), nr = RoundUpSum(dc, w.R) * (1 + 1e-15);
                        bool near = !b.Done && nr <= 2 * mr && Math.Max(b.R, nr) <= 1e-11 * bScale
                            && Math.Abs(b.SigHi - w.SigHi) <= 1e-12 * (scale + Math.Abs(b.SigHi)) && Math.Abs(b.SigLo - w.SigLo) <= 1e-12 * (scale + Math.Abs(b.SigHi));
                        if (near && b.I1 > b.I0 && w.I1 > w.I0) near = false;
                        if (near) {
                            var keep = new List<(double l, double r)>(); bool merged = false;
                            foreach (var sg in segs) {
                                if (sg.l <= b.O1 + tol && sg.r >= b.O0 - tol) { b.O0 = Math.Min(b.O0, sg.l); b.O1 = Math.Max(b.O1, sg.r); merged = true; }
                                else keep.Add(sg);
                            }
                            if (merged) {
                                ++Merges; b.Merged = true; b.R = Math.Max(b.R, nr); b.SigLo = Math.Min(b.SigLo, w.SigLo); b.SigHi = Math.Max(b.SigHi, w.SigHi);
                                if (!(b.I1 > b.I0)) { b.I0 = Math.Max(w.I0, b.O0); b.I1 = Math.Min(w.I1, b.O1); }
                                Record(b, L, ev.a, ev.b);
                                queue.Enqueue(oi, Fn(b, Box(b), b.O0, b.O1).Lo);
                                MarkLeafDirty(b.TreeNode);
                            }
                            segs = keep;
                            if (segs.Count == 0) return true;
                            continue;
                        }
                    }
                }
                bool needDom = (act & 2) != 0 && b.I1 > b.I0;
                bool needCut = (act & 4) != 0 && w.I1 > w.I0;
                if (!needDom && !needCut) continue;
                P2 sb = Box(b);
                if (needDom) {
                    var rem = new List<(double l, double r)>();
                    foreach (var sg in segs) {
                        double l = Math.Max(sg.l, b.I0), r = Math.Min(sg.r, b.I1);
                        if (r > l) Dominated(w, s, b, sb, l, r, 6, rem);
                    }
                    if (rem.Count > 0) {
                        segs = Minus(segs, rem);
                        segs.RemoveAll(t => !(t.r > t.l));
                        if (segs.Count == 0) return true;
                    }
                }
                if (needCut) {
                    double l = Math.Max(b.O0, w.I0), r = Math.Min(b.O1, w.I1);
                    if (r > l && Fn(b, sb, l, r).Lo > Fn(w, s, l, r).Hi) {
                        bool wasAlive = b.O1 > b.O0;
                        int leaf = b.TreeNode;
                        if (l <= b.O0) { b.O0 = r; b.I0 = Math.Max(b.I0, r); MarkLeafDirty(leaf); }
                        else if (r >= b.O1) { b.O1 = l; b.I1 = Math.Min(b.I1, l); MarkLeafDirty(leaf); }
                        if (wasAlive && !(b.O1 > b.O0)) {
                            --idx.LiveCount;
                            ++idx.DeadCount;
                            b.TreeNode = -1;
                        }
                    }
                }
            }
            return false;
        }

        /// <summary> decides Rule 3b (reverse same-origin superseding): true when new window w certifiably supersedes existing window b. </summary>
        internal static bool Rule3bCanSupersede(
            double wCx, double wCy, double wR, double wSigLo, double wSigHi, double wI0, double wI1,
            double bCx, double bCy, double bR, double bSigLo, double bSigHi, double bI0, double bI1, bool bDone)
        {
            bool sameDisk = wCx == bCx && wCy == bCy && wR == bR;
            bool innerOk = !(bI1 > bI0) || (wI1 > wI0 && wSigHi <= bSigHi && wI0 <= bI0 && bI1 <= wI1);
            if (sameDisk && wSigLo <= bSigLo && innerOk) return true;
            return !sameDisk && bDone && !(bI1 > bI0) && wSigLo <= bSigLo && bSigHi <= wSigHi &&
                DiskContains(wCx, wCy, wR, bCx, bCy, bR);
        }

        void SupersedeSameOrigin(SideIndex idx, List<long> hits, Window w, List<(double l, double r)> segs, double tol)
        {
            if (segs.Count == 0 || hits.Count == 0) return;
            double segL = double.MaxValue, segR = double.MinValue;
            foreach (var sg in segs) { segL = Math.Min(segL, sg.l); segR = Math.Max(segR, sg.r); }
            dirtyLeaves.Clear();
            for (int hi = 0; hi < hits.Count; ++hi) {
                long packed = hits[hi];
                if ((packed & 8L) == 0) continue;
                int oi = (int)(packed >> 4);
                Window b = windows[oi];
                if (!(b.O1 > b.O0) || b.Origin != w.Origin || b.O1 < segL - tol || b.O0 > segR + tol) continue;
                if (!Rule3bCanSupersede(w.Cx, w.Cy, w.R, w.SigLo, w.SigHi, w.I0, w.I1,
                        b.Cx, b.Cy, b.R, b.SigLo, b.SigHi, b.I0, b.I1, b.Done))
                    continue;
                bool wCoversAllB = false;
                for (int k = 0; k < segs.Count; ++k)
                    if (segs[k].l <= b.O0 && b.O1 <= segs[k].r) { wCoversAllB = true; break; }
                if (wCoversAllB) {
                    int leaf = b.TreeNode;
                    b.O0 = b.O1; b.I0 = 1; b.I1 = 0;
                    if (leaf >= 0) MarkLeafDirty(leaf);
                    --idx.LiveCount;
                    ++idx.DeadCount;
                    b.TreeNode = -1;
                    ++DedupSupersededB;
                    continue;
                }
                if (!(b.I1 > b.I0)) {
                    for (int k = 0; k < segs.Count; ++k) {
                        var sg = segs[k];
                        if (sg.l <= b.O0 && sg.r > b.O0 && sg.r < b.O1) {
                            b.O0 = sg.r;
                            if (b.TreeNode >= 0) MarkLeafDirty(b.TreeNode);
                            ++DedupTrimmedB;
                        } else if (sg.r >= b.O1 && sg.l < b.O1 && sg.l > b.O0) {
                            b.O1 = sg.l;
                            if (b.TreeNode >= 0) MarkLeafDirty(b.TreeNode);
                            ++DedupTrimmedB;
                        }
                    }
                    if (!(b.O1 > b.O0)) {
                        int leaf = b.TreeNode;
                        b.I0 = 1; b.I1 = 0;
                        if (leaf >= 0) MarkLeafDirty(leaf);
                        --idx.LiveCount;
                        ++idx.DeadCount;
                        b.TreeNode = -1;
                    }
                }
            }
            for (int i = 0; i < dirtyLeaves.Count; ++i)
                idx.RefreshAndPull(dirtyLeaves[i], windows, scale);
        }

        // the bounds a window gives its edge ends
        void Record(Window c, ExactInterval L, int a, int b)
        {
            P2 s = Box(c);
            ExactInterval sig = new ExactInterval(c.SigLo, c.SigHi);
            ExactInterval da = Dist(s, I(0), I(0)) + sig, db = Dist(s, L, I(0)) + sig;
            if (c.O0 <= 0) SetLower(a, da.Lo);
            if (c.O1 >= L.Lo) SetLower(b, db.Lo);
            if (c.I1 > c.I0) {
                if (c.I0 <= 0) SetUpper(a, da.Hi);
                // no counterpart for b: inner intervals are clipped to at most L.Lo < L.Hi, and I1 >= L.Lo would not
                // prove that the inner part reaches b (reviewed); b's bound is the path below
                // a real path: to the nearest inner point, then along the edge
                SetUpper(a, (Fn(c, s, c.I0, c.I0) + I(c.I0)).Hi);
                SetUpper(b, (Fn(c, s, c.I1, c.I1) + (L - I(c.I1))).Hi);
            }
        }

        // ------------------------------------------------------------------ propagation

        void Propagate(Window w)
        {
            Index2i ev = Mesh.GetEdgeV(w.E); ExactInterval L = edgeLen[w.E];
            int c = Third(w.F, ev.a, ev.b); P2 C = sidePlace[Side(w.E, w.F)]; P2 s = Box(w);
            P2 A = new P2(I(0), I(0)), B = new P2(L, I(0));
            ExactInterval sig = new ExactInterval(w.SigLo, w.SigHi);
            // the ray through C: x where the line from the source through C meets the edge
            ExactInterval xc = s.X + (C.X - s.X) * (-s.Y) / (C.Y - s.Y);
            bool cPossible = xc.Hi >= w.O0 && xc.Lo <= w.O1;
            if (cPossible) SetLower(c, (Dist(s, C.X, C.Y) + sig).Lo);
            if (w.I1 > w.I0) {
                if (xc.Lo >= w.I0 && xc.Hi <= w.I1) SetUpper(c, (Dist(s, C.X, C.Y) + sig).Hi);
                else { double x = Math.Min(Math.Max(Mid(xc), w.I0), w.I1); SetUpper(c, (Fn(w, s, x, x) + Dist(new P2(I(x), I(0)), C.X, C.Y)).Hi); }
            }
            if (w.O0 < xc.Hi) Child(w, s, ev.a, c, A, C, w.O0, Math.Min(w.O1, xc.Hi), w.I0, Math.Min(w.I1, xc.Lo));
            if (w.O1 > xc.Lo) Child(w, s, c, ev.b, C, B, Math.Max(w.O0, xc.Lo), w.O1, Math.Max(w.I0, xc.Hi), w.I1);
        }

        // the parameter (0..1 along P->Q) where the line from s through (t, 0) meets PQ
        static ExactInterval Mu(P2 s, double t, P2 P, P2 Q)
        {
            ExactInterval rx = I(t) - s.X, ry = -s.Y, ex = Q.X - P.X, ey = Q.Y - P.Y, dx = s.X - P.X, dy = s.Y - P.Y;
            return (dx * ry - dy * rx) / (ex * ry - ey * rx);
        }

        // the denominator of Mu, ex * ry - ey * rx, certainly nonzero for every source in the box s and every t in [t0, t1]
        static bool DenominatorCertain(P2 s, double t0, double t1, P2 P, P2 Q)
        {
            ExactInterval rx = new ExactInterval(t0, t1) - s.X, ry = -s.Y, ex = Q.X - P.X, ey = Q.Y - P.Y;
            ExactInterval d = ex * ry - ey * rx;
            return d.Lo > 0 || d.Hi < 0;
        }

        // the window w's disk carried into the frame of the edge (pa, pb) whose ends are at the boxes PA, PB in w's frame;
        // the face the new window propagates into lies on y > 0 there (Appendix A.2, with the review's S3 error term)
        static bool Transform(Window w, P2 PA, P2 PB, out double cx, out double cy, out double r) => TransformDisk(w.Cx, w.Cy, w.R, PA, PB, out cx, out cy, out r);

        /// <summary> the disk (wcx, wcy, wr) of a frame carried into the frame of the edge from PA to PB (boxes in the old frame):
        /// PA at the origin, PB on +x, the old origin side on y &lt;= 0. Returns false if the boxes are too wide for the bound. </summary>
        internal static bool TransformDisk(double wcx, double wcy, double wr, P2 PA, P2 PB, out double cx, out double cy, out double r)
        {
            // dP, dQ: the distance of the true ends from the computed midpoints (half widths summed: at least the half
            // diagonal, and no underflow of their squares), plus the midpoints' rounding
            double px = Mid(PA.X), py = Mid(PA.Y), qx = Mid(PB.X), qy = Mid(PB.Y);
            double dP = (HalfWidth(PA.X) + HalfWidth(PA.Y)) * (1 + 1e-15) + 2 * (Ulp(px) + Ulp(py));
            double dQ = (HalfWidth(PB.X) + HalfWidth(PB.Y)) * (1 + 1e-15) + 2 * (Ulp(qx) + Ulp(qy));
            double wx = qx - px, wy = qy - py, len = Hypot(wx, wy);
            cx = cy = r = 0;
            double lenLo = len * (1 - 4e-16) - dP - dQ;
            if (!(lenLo > 0)) return false;
            double dx = wx / len, dy = wy / len;
            double ux = wcx - px, uy = wcy - py;
            cx = ux * dx + uy * dy; cy = -ux * dy + uy * dx;
            if (cy > 0) cy = -cy;              // reflection when the orientation flips (an isometry)
            // 2 asin(z) <= 2 z / sqrt(1 - z^2) for 0 <= z < 1 (asin z <= tan(asin z)): no libm, so the bits are the same on every platform
            double z = (dP + dQ) / (2 * lenLo);
            if (!(z < 0.5)) return false;
            double alpha = 2 * z / Math.Sqrt(1 - z * z) * (1 + 1e-14) + 8 * Ulp(len) / len;
            double cn = Hypot(ux, uy);
            double rot = (cn + dP + wr) * alpha;
            double rounding = 16 * (Ulp(cn) + Ulp(cx) + Ulp(cy) + Ulp(px) + Ulp(py) + Ulp(wcx) + Ulp(wcy));
            r = (wr + dP + rot + rounding) * (1 + 1e-15);
            return true;
        }

        static readonly double TwoP600 = BitConverter.Int64BitsToDouble((long)(1023 + 600) << 52), TwoM600 = BitConverter.Int64BitsToDouble((long)(1023 - 600) << 52);

        /// <summary> sqrt(x^2 + y^2) without underflow or overflow of the squares: the arguments are scaled by powers of two
        /// (exact) so that the larger lies in [1, 2), then the result is scaled back (exact unless it is subnormal, where
        /// the error is at most half the smallest spacing). Relative error below 3 units of 2^-53 otherwise, as for the
        /// plain formula without underflow; reviewed: the plain formula lost the length of edges near 1e-154 </summary>
        internal static double Hypot(double x, double y)
        {
            double ax = Math.Abs(x), ay = Math.Abs(y), m = Math.Max(ax, ay);
            if (!(m > 0) || double.IsInfinity(m)) return m;
            double pre = 1;
            if (m < 1e-300) pre = TwoP600; else if (m > 1e300) pre = TwoM600;
            ax *= pre; ay *= pre; m *= pre;
            int e = (int)((BitConverter.DoubleToInt64Bits(m) >> 52) & 0x7FF);
            double sc = BitConverter.Int64BitsToDouble((long)(2046 - e) << 52);      // 2^(1023 - unbiased): m * sc in [1, 2)
            ax *= sc; ay *= sc;
            return Math.Sqrt(ax * ax + ay * ay) / sc / pre;
        }

        void Child(Window w, P2 s, int p, int q, P2 P, P2 Q, double t0, double t1, double ti0, double ti1)
        {
            int e = Mesh.FindEdge(p, q); int f2 = Other(e, w.F);
            Index2i ev = Mesh.GetEdgeV(e); ExactInterval L2 = edgeLen[e];
            double u0, u1, v0 = 1, v1 = 0;      // outer and inner parameters from p (inner empty if v0 > v1)
            ExactInterval m0 = Mu(s, t0, P, Q), m1 = Mu(s, t1, P, Q);
            // Mu(s, t) is a ratio of two functions affine in t, so for a fixed s it is monotone in t wherever its
            // denominator D keeps its sign; only then do the end values bound the crossings of the whole clip [t0, t1].
            // D is evaluated with t as the interval [t0, t1] (it is affine in t: the interval encloses it over the box
            // and the clip). Reviewed: with t1 = xc.Hi past the ray parallel to PQ the end values gave [0, ~0]
            if (!DenominatorCertain(s, t0, t1, P, Q) ||
                double.IsInfinity(m0.Lo) || double.IsInfinity(m0.Hi) || double.IsInfinity(m1.Lo) || double.IsInfinity(m1.Hi)) {
                // D may be 0 (a ray parallel to the edge within the clip, or only the interval's widening on a thin
                // sliver) or an end crossing overflowed: the whole edge, nothing certain (precision lost, not soundness)
                u0 = 0; u1 = L2.Hi;
            } else {
                // the hull of both ends: the crossing of every clip point lies between its two end crossings
                u0 = Math.Max(0, (I(Math.Min(m0.Lo, m1.Lo)) * L2).Lo); u1 = Math.Min(L2.Hi, (I(Math.Max(m0.Hi, m1.Hi)) * L2).Hi);
                if (ti1 > ti0) {
                    ExactInterval n0 = Mu(s, ti0, P, Q), n1 = Mu(s, ti1, P, Q);
                    if (!double.IsInfinity(n0.Hi) && !double.IsInfinity(n1.Lo)) { v0 = Math.Max(0, (n0 * L2).Hi); v1 = Math.Min(L2.Lo, (n1 * L2).Lo); }
                }
            }
            if (!(u1 > u0)) return;
            double o0, o1, i0, i1;
            if (ev.a == p) { o0 = u0; o1 = u1; i0 = v0; i1 = v1; }
            else {
                o0 = Math.Max(0, (L2 - I(u1)).Lo); o1 = Math.Min(L2.Hi, (L2 - I(u0)).Hi);
                if (v1 > v0) { i0 = (L2 - I(v1)).Hi; i1 = (L2 - I(v0)).Lo; } else { i0 = 1; i1 = 0; }
            }
            P2 PA = ev.a == p ? P : Q, PB = ev.a == p ? Q : P;
            if (!Transform(w, PA, PB, out double cx, out double cy, out double r)) { failed = true; failure = Result.PositionTooWide; return; }
            var cw = new Window { E = e, F = f2, Origin = w.Origin, SigLo = w.SigLo, SigHi = w.SigHi, Cx = cx, Cy = cy, R = r, O0 = o0, O1 = o1, I0 = i0, I1 = i1 };
            if (f2 < 0) { Record(cw, L2, ev.a, ev.b); return; }   // terminal window on a boundary edge (M1)
            Add(cw);
        }
    }
}
