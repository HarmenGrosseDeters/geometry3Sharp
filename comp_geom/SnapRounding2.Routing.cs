using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

// Snap rounding: the trees of hot pixels and the routing of the segments through them
namespace g3
{
    internal partial class SnapRounding2
    {
        readonly struct PixelTree
        {
            public readonly (long x, long y)[] Pts;
            public readonly HotNode[] Nodes;
            public readonly int NodeCount;
            public PixelTree((long x, long y)[] pts, HotNode[] nodes, int nodeCount)
            {
                Pts = pts; Nodes = nodes; NodeCount = nodeCount;
            }
        }

        // deterministic merge sort of pixel slice [lo, hi) by axis (0: (x, y), 1: (y, x)), pure integer comparisons
        static void MergeSortPixels((long x, long y)[] arr, (long x, long y)[] tmp, int lo, int hi, int axis)
        {
            int len = hi - lo;
            if (len <= 16) {
                for (int i = lo + 1; i < hi; ++i) {
                    var key = arr[i];
                    int j = i - 1;
                    while (j >= lo && PixelGreater(arr[j], key, axis)) { arr[j + 1] = arr[j]; --j; }
                    arr[j + 1] = key;
                }
                return;
            }
            int mid = lo + (len >> 1);
            MergeSortPixels(arr, tmp, lo, mid, axis);
            MergeSortPixels(arr, tmp, mid, hi, axis);
            int p = lo, q = mid, dst = lo;
            while (p < mid && q < hi) {
                if (PixelGreater(arr[p], arr[q], axis)) tmp[dst++] = arr[q++];
                else tmp[dst++] = arr[p++];
            }
            while (p < mid) tmp[dst++] = arr[p++];
            while (q < hi) tmp[dst++] = arr[q++];
            for (int i = lo; i < hi; ++i) arr[i] = tmp[i];
        }

        static bool PixelGreater((long x, long y) a, (long x, long y) b, int axis)
            => axis == 0 ? (a.x > b.x || (a.x == b.x && a.y > b.y)) : (a.y > b.y || (a.y == b.y && a.x > b.x));

        static PixelTree BuildPixelTree((long x, long y)[] pts, ref long fallbacks, (long x, long y)[] tmp = null)
        {
            int count = pts.Length;
            if (count == 0) return new PixelTree(pts, new HotNode[0], 0);
            var nodes = new HotNode[Math.Max(1, 2 * count)];
            int nodeCount = 0;
            BuildPixelNode(pts, ref tmp, nodes, ref nodeCount, 0, count, 0, ref fallbacks);
            return new PixelTree(pts, nodes, nodeCount);
        }

        internal static int BuildPixelTreeNodeCountForTests((long x, long y)[] pts)
        {
            long fallbacks = 0;
            return BuildPixelTree(pts, ref fallbacks).NodeCount;
        }

        /// <summary> snap rounding: builds a flat balanced 2D k-d tree over the full hot pixel set </summary>
        void IndexHot()
        {
            int count = hot.Count;
            var pts = new (long x, long y)[count];
            int idx = 0;
            foreach (var p in hot.OrderBy(p => p.Item1).ThenBy(p => p.Item2)) pts[idx++] = p;
            latestFullTree = BuildPixelTree(pts, ref WorkPixelTreeFallbacks);
        }

        PixelTree IndexDeltaHot(List<(long, long)> deltaHot)
        {
            int count = deltaHot.Count;
            var pts = new (long x, long y)[count];
            for (int i = 0; i < count; ++i) pts[i] = deltaHot[i];
            (long x, long y)[] tmp = count > 1 ? new (long x, long y)[count] : null;
            if (count > 1) MergeSortPixels(pts, tmp, 0, count, 0);
            return BuildPixelTree(pts, ref WorkPixelTreeFallbacks, tmp);
        }

        static int PartitionPixels((long x, long y)[] pts, int axis, long pivot, int lo, int hi)
        {
            int l = lo, r = hi - 1;
            if (axis == 0) {
                while (l <= r) {
                    if (pts[l].x <= pivot) ++l;
                    else { var t = pts[l]; pts[l] = pts[r]; pts[r] = t; --r; }
                }
            } else {
                while (l <= r) {
                    if (pts[l].y <= pivot) ++l;
                    else { var t = pts[l]; pts[l] = pts[r]; pts[r] = t; --r; }
                }
            }
            return l;
        }

        static int BuildPixelNode((long x, long y)[] pts, ref (long x, long y)[] tmp, HotNode[] nodes, ref int nodeCount, int lo, int hi, int depth, ref long fallbacks)
        {
            int id = nodeCount++;
            long minX = pts[lo].x, maxX = minX, minY = pts[lo].y, maxY = minY;
            for (int i = lo + 1; i < hi; ++i) {
                long x = pts[i].x, y = pts[i].y;
                if (x < minX) minX = x; else if (x > maxX) maxX = x;
                if (y < minY) minY = y; else if (y > maxY) maxY = y;
            }
            int len = hi - lo;
            if (len <= 16) {
                nodes[id] = new HotNode { MinX = minX, MaxX = maxX, MinY = minY, MaxY = maxY, Start = lo, Count = len, Left = -1, Right = -1 };
                return id;
            }
            ulong spanX = unchecked((ulong)maxX - (ulong)minX);
            ulong spanY = unchecked((ulong)maxY - (ulong)minY);
            int axis = spanX >= spanY ? 0 : 1;
            int mid;
            // Fallback to balanced median split at depth 32 bounds max tree depth to 32 + ceil(log2(count/16)) <= 59
            // (strictly below queryStack.Length == 128) even on exponentially skewed clusters.
            if (depth >= 32) {
                ++fallbacks;
                if (tmp == null) tmp = new (long, long)[pts.Length];
                MergeSortPixels(pts, tmp, lo, hi, axis);
                mid = lo + (len >> 1);
            } else {
                // min <= pivot guarantees PartitionPixels advances at least the minimum element (mid >= lo + 1 > lo).
                // For distinct pixels len > 16 implies span >= 1 and mid < hi; fall back to midpoint split if duplicates
                // ever produce span == 0 (mid == hi) so lo < mid < hi holds unconditionally without reading pts[hi].
                ulong span = axis == 0 ? spanX : spanY;
                long pivot = axis == 0 ? unchecked(minX + (long)(span >> 1)) : unchecked(minY + (long)(span >> 1));
                mid = PartitionPixels(pts, axis, pivot, lo, hi);
                if (mid == hi) mid = lo + (len >> 1);
            }
            int left = BuildPixelNode(pts, ref tmp, nodes, ref nodeCount, lo, mid, depth + 1, ref fallbacks);
            int right = BuildPixelNode(pts, ref tmp, nodes, ref nodeCount, mid, hi, depth + 1, ref fallbacks);
            nodes[id] = new HotNode { MinX = minX, MaxX = maxX, MinY = minY, MaxY = maxY, Start = lo, Count = 0, Left = left, Right = right };
            return id;
        }

        /// <summary>
        /// Appends to <see cref="queryHits"/> all pixels in <paramref name="tree"/> inside [lx, hx] x [ly, hy] that pass
        /// a conservative separating-axis corridor test around segment (ax, ay)-(bx, by) in pixel coordinates
        /// (1.5-pixel half-width + 1e-9 relative margin).
        /// </summary>
        void QueryHotTreeAppend(in PixelTree tree, double ax, double ay, double bx, double by, long lx, long hx, long ly, long hy)
        {
            if (tree.NodeCount == 0) return;
            var nodes = tree.Nodes;
            var root = nodes[0];
            if (root.MaxX < lx || root.MinX > hx || root.MaxY < ly || root.MinY > hy) return;
            var pts = tree.Pts;
            double dx = bx - ax, dy = by - ay;
            double adx = Math.Abs(dx), ady = Math.Abs(dy);
            bool useFilter = !double.IsNaN(dx) && !double.IsNaN(dy) && !double.IsInfinity(dx) && !double.IsInfinity(dy)
                && Math.Abs(ax) <= 1e13 && Math.Abs(ay) <= 1e13 && Math.Abs(bx) <= 1e13 && Math.Abs(by) <= 1e13;
            int top = 0;
            queryStack[top++] = 0;
            while (top > 0) {
                ++WorkPixelTreeNodeVisits;
                var node = nodes[queryStack[--top]];
                if (node.MaxX < lx || node.MinX > hx || node.MaxY < ly || node.MinY > hy) continue;
                if (useFilter) {
                    double cx = 0.5 * ((double)node.MinX + (double)node.MaxX);
                    double cy = 0.5 * ((double)node.MinY + (double)node.MaxY);
                    double halfX = 0.5 * ((double)node.MaxX - (double)node.MinX) + 1.5;
                    double halfY = 0.5 * ((double)node.MaxY - (double)node.MinY) + 1.5;
                    double rx = cx - ax, ry = cy - ay;
                    double val = dx * ry - dy * rx;
                    double rad = adx * halfY + ady * halfX;
                    double err = 1e-9 * (adx * (Math.Abs(ry) + halfY) + ady * (Math.Abs(rx) + halfX) + adx + ady + 1.0);
                    double lim = rad + err;
                    if (!double.IsNaN(val) && !double.IsInfinity(val) && !double.IsNaN(lim) && !double.IsInfinity(lim) && Math.Abs(val) > lim)
                        continue;
                }
                if (node.Count > 0) {
                    int end = node.Start + node.Count;
                    for (int i = node.Start; i < end; ++i) {
                        var p = pts[i];
                        if (p.x < lx || p.x > hx || p.y < ly || p.y > hy) continue;
                        if (useFilter) {
                            double rx = p.x - ax, ry = p.y - ay;
                            double val = dx * ry - dy * rx;
                            double lim = (adx + ady) * 1.5 + 1e-9 * (adx * (Math.Abs(ry) + 1.5) + ady * (Math.Abs(rx) + 1.5) + adx + ady + 1.0);
                            if (!double.IsNaN(val) && !double.IsInfinity(val) && !double.IsNaN(lim) && !double.IsInfinity(lim) && Math.Abs(val) > lim)
                                continue;
                        }
                        queryHits.Add((p.x, p.y));
                    }
                } else {
                    queryStack[top++] = node.Right;
                    queryStack[top++] = node.Left;
                }
            }
        }

        IEnumerable<(long, long)> QueryHotTree(in PixelTree tree, double ax, double ay, double bx, double by, long lx, long hx, long ly, long hy)
        {
            queryHits.Clear();
            QueryHotTreeAppend(in tree, ax, ay, bx, by, lx, hx, ly, hy);
            return queryHits;
        }

        IEnumerable<(long, long)> QueryHotAllTrees(double ax, double ay, double bx, double by, long lx, long hx, long ly, long hy)
        {
            queryHits.Clear();
            int treeCount = roundTrees.Count;
            for (int ti = 0; ti < treeCount; ++ti) {
                var tree = roundTrees[ti];
                QueryHotTreeAppend(in tree, ax, ay, bx, by, lx, hx, ly, hy);
            }
            return queryHits;
        }

        void RouteAll()
        {
            bool incremental = incrementalRound;
            PixelTree queryTree;
            if (!incremental) {
                roundTrees.Clear();
                IndexHot();
                roundTrees.Add(latestFullTree);
                latestDeltaTree = default(PixelTree);
                queryTree = latestFullTree;
                chains = new List<List<(long, long)>>(routed.Count);
                chainChanged = new bool[routed.Count];
                prevRoundCritical = new bool[routed.Count];
            } else {
                latestDeltaTree = IndexDeltaHot(pendingDeltaHot);
                if (roundTrees.Count >= MaxRoundTrees) {
                    // Compact older round trees into one balanced tree while keeping latestDeltaTree separate for unchanged chains.
                    roundTrees.Clear();
                    IndexHot();
                    roundTrees.Add(latestFullTree);
                    ++WorkRoundTreeCompactions;
                } else {
                    roundTrees.Add(latestDeltaTree);
                }
                queryTree = latestDeltaTree;
            }

            long qMinX = 0, qMaxX = -1, qMinY = 0, qMaxY = -1;
            if (queryTree.NodeCount > 0) {
                var r0 = queryTree.Nodes[0];
                qMinX = r0.MinX; qMaxX = r0.MaxX; qMinY = r0.MinY; qMaxY = r0.MaxY;
            }

            bool wFits = W <= (BigInteger)(1L << 40);
            long wL = wFits ? (long)W : 0;
            ExactInterval wI = ExactInterval.Of(w);
            var metLong = new List<MetLong>();
            var metPixels = new List<(long, long)>();
            var order = new List<int>();
            double[] enLoBuf = new double[64];
            double[] enHiBuf = new double[64];
            for (int segIdx = 0; segIdx < routed.Count; ++segIdx) {
                cancel.ThrowIfCancellationRequested();
                var (a, b) = routed[segIdx];
                var ka = (KX[a], KY[a]);
                var kb = (KX[b], KY[b]);
                if (!DisableRouteEndpointFastPathForTests && ka.Equals(kb)) {
                    // Half-open pixel square P(ka) is convex and disjoint from every P(p) with p != ka, so segment ab
                    // lies wholly in P(ka) and meets ka and no other half-open pixel in any round.
                    if (incremental) {
                        chainChanged[segIdx] = false;
                        continue;
                    }
                    if (Rounds >= 2) ++WorkReroutedSegmentsR2Plus;
                    ++WorkRouteEndpointFastHits;
                    chains.Add(new List<(long, long)>(1) { ka });
                    chainChanged[segIdx] = true;
                    continue;
                }
                long lx = Math.Min(ka.Item1, kb.Item1) - 1, hx = Math.Max(ka.Item1, kb.Item1) + 1, ly = Math.Min(ka.Item2, kb.Item2) - 1, hy = Math.Max(ka.Item2, kb.Item2) + 1;
                if (incremental && (queryTree.NodeCount == 0 || hx < qMinX || lx > qMaxX || hy < qMinY || ly > qMaxY)) {
                    chainChanged[segIdx] = false;
                    continue;
                }
                var pa = input.Points[a]; var pb = input.Points[b];
                var hitsEnum = QueryHotTree(in queryTree, pa.x / w, pa.y / w, pb.x / w, pb.y / w, lx, hx, ly, hy);
                if (incremental && queryHits.Count == 0) {
                    chainChanged[segIdx] = false;
                    continue;
                }
                if (!incremental && !DisableRouteEndpointFastPathForTests && queryHits.Count == 2) {
                    // Here ka != kb (ka == kb returned above), and every endpoint pixel is hot and returned by QueryHotTree,
                    // so queryHits == {ka, kb}. Both meet ab; entry(ka) = 0 and exit(kb) = 1. Because pixels are half-open
                    // [min, max), some coordinate has either ka < kb (pa strictly below closed min of kb => entry(kb) > 0)
                    // or ka > kb (pb strictly below closed min of ka => exit(ka) < 1). Thus (entry, exit) strictly orders [ka, kb].
                    if (Rounds >= 2) ++WorkReroutedSegmentsR2Plus;
                    ++WorkRouteEndpointFastHits;
                    chains.Add(new List<(long, long)>(2) { ka, kb });
                    chainChanged[segIdx] = true;
                    continue;
                }

                BigInteger pxB = X[a], pyB = Y[a], qxB = X[b], qyB = Y[b];
                // fast exact 64-bit long contact + span test when all segment & pixel coordinates and cross products stay strictly below 2^60
                bool useLong = false;
                long pxL = 0, pyL = 0, qxL = 0, qyL = 0, dxL = 0, dyL = 0, lxL = 0, hxL = 0, lyL = 0, hyL = 0;
                if (wFits) {
                    long maxAbsK = Math.Max(Math.Max(Math.Abs(lx), Math.Abs(hx)), Math.Max(Math.Abs(ly), Math.Abs(hy))) + 2;
                    if ((double)maxAbsK * (2.0 * wL) < 1e18 && BigInteger.Abs(pxB) <= (BigInteger)1000000000000000000L
                        && BigInteger.Abs(pyB) <= (BigInteger)1000000000000000000L
                        && BigInteger.Abs(qxB) <= (BigInteger)1000000000000000000L
                        && BigInteger.Abs(qyB) <= (BigInteger)1000000000000000000L) {
                        pxL = (long)pxB; pyL = (long)pyB; qxL = (long)qxB; qyL = (long)qyB;
                        dxL = qxL - pxL; dyL = qyL - pyL;
                        lxL = pxL < qxL ? pxL : qxL; hxL = pxL > qxL ? pxL : qxL;
                        lyL = pyL < qyL ? pyL : qyL; hyL = pyL > qyL ? pyL : qyL;
                        double adx = Math.Abs((double)dxL), ady = Math.Abs((double)dyL);
                        double pad = 2.0 * wL + 4.0;
                        if (adx * (ady + pad) < 1e18 && ady * (adx + pad) < 1e18) useLong = true;
                    }
                }
                if (useLong) {
                    long absDxL = dxL < 0 ? -dxL : dxL, absDyL = dyL < 0 ? -dyL : dyL;
                    if (incremental) {
                        deltaHits.Clear();
                        foreach (var p in hitsEnum) {
                            if (MeetsContactLong(pxL, pyL, qxL, qyL, dxL, dyL, lxL, hxL, lyL, hyL, wL, p))
                                deltaHits.Add(p);
                        }
                        if (deltaHits.Count == 0) {
                            chainChanged[segIdx] = false;
                            continue;
                        }
                        chainChanged[segIdx] = true;
                        ++WorkReroutedSegmentsR2Plus;
                        ++WorkReroutedLongR2Plus;
                        var prevChain = chains[segIdx];
                        metLong.Clear();
                        for (int pi = 0; pi < prevChain.Count; ++pi)
                            metLong.Add(SpanLong(pxL, pyL, dxL, dyL, absDxL, absDyL, wL, prevChain[pi]));
                        for (int di = 0; di < deltaHits.Count; ++di)
                            metLong.Add(SpanLong(pxL, pyL, dxL, dyL, absDxL, absDyL, wL, deltaHits[di]));
                    } else {
                        if (Rounds >= 2) ++WorkReroutedSegmentsR2Plus;
                        metLong.Clear();
                        foreach (var p in hitsEnum) {
                            if ((!DisableRouteEndpointFastPathForTests && (p.Equals(ka) || p.Equals(kb)))
                                || MeetsContactLong(pxL, pyL, qxL, qyL, dxL, dyL, lxL, hxL, lyL, hyL, wL, p))
                                metLong.Add(SpanLong(pxL, pyL, dxL, dyL, absDxL, absDyL, wL, p));
                        }
                    }
                    if (metLong.Count > 1) metLong.Sort(CompareMetLong);
                    var chain = new List<(long, long)>(metLong.Count);
                    for (int mi = 0; mi < metLong.Count; ++mi) {
                        var mp = (metLong[mi].X, metLong[mi].Y);
                        if (chain.Count == 0 || !chain[chain.Count - 1].Equals(mp)) chain.Add(mp);
                    }
                    if (incremental) chains[segIdx] = chain;
                    else { chains.Add(chain); chainChanged[segIdx] = true; }
                    continue;
                }
                if (incremental) {
                    deltaHits.Clear();
                    foreach (var p in hitsEnum) {
                        int mf = MeetsFilter(pa, pb, p.Item1, p.Item2, w);
                        bool hit = mf != 0 ? mf > 0 : Meets(pxB, pyB, qxB, qyB, p, false);
                        if (hit) deltaHits.Add(p);
                    }
                    if (deltaHits.Count == 0) {
                        chainChanged[segIdx] = false;
                        continue;
                    }
                    chainChanged[segIdx] = true;
                    ++WorkReroutedSegmentsR2Plus;
                    ++WorkReroutedBigIntR2Plus;
                    metPixels.Clear();
                    var prevChain = chains[segIdx];
                    for (int pi = 0; pi < prevChain.Count; ++pi) metPixels.Add(prevChain[pi]);
                    for (int di = 0; di < deltaHits.Count; ++di) metPixels.Add(deltaHits[di]);
                } else {
                    if (Rounds >= 2) ++WorkReroutedSegmentsR2Plus;
                    metPixels.Clear();
                    foreach (var p in hitsEnum) {
                        if (!DisableRouteEndpointFastPathForTests && (p.Equals(ka) || p.Equals(kb))) {
                            metPixels.Add(p);
                            continue;
                        }
                        int mf = MeetsFilter(pa, pb, p.Item1, p.Item2, w);
                        bool hit = mf != 0 ? mf > 0 : Meets(pxB, pyB, qxB, qyB, p, false);
                        if (hit) metPixels.Add(p);
                    }
                }
                int hitCount = metPixels.Count;
                if (hitCount <= 1) {
                    var chain = new List<(long, long)>(hitCount);
                    if (hitCount == 1) chain.Add(metPixels[0]);
                    if (incremental) chains[segIdx] = chain;
                    else { chains.Add(chain); chainChanged[segIdx] = true; }
                    continue;
                }
                if (!incremental && !DisableRouteEndpointFastPathForTests && hitCount == 2) {
                    // ka != kb (ka == kb returned above) and both ka, kb are in metPixels, so metPixels == {ka, kb} -> [ka, kb].
                    ++WorkRouteEndpointFastHits;
                    chains.Add(new List<(long, long)>(2) { ka, kb });
                    chainChanged[segIdx] = true;
                    continue;
                }
                if (hitCount > enLoBuf.Length) {
                    int newLen = enLoBuf.Length;
                    while (newLen < hitCount) newLen *= 2;
                    enLoBuf = new double[newLen];
                    enHiBuf = new double[newLen];
                }
                ExactInterval axI = ExactInterval.Of(pa.x), ayI = ExactInterval.Of(pa.y);
                ExactInterval dxI = ExactInterval.Of(pb.x) - axI, dyI = ExactInterval.Of(pb.y) - ayI;
                order.Clear();
                for (int i = 0; i < hitCount; ++i) {
                    EntryInterval(pa, pb, axI, ayI, dxI, dyI, wI, metPixels[i].Item1, metPixels[i].Item2, out enLoBuf[i], out enHiBuf[i]);
                    order.Add(i);
                }
                bool[] hasExact = null;
                ((BigInteger num, BigInteger den) entry, (BigInteger num, BigInteger den) exit)[] exactSpans = null;
                bool hasDeltaB = false;
                BigInteger dxB = BigInteger.Zero, dyB = BigInteger.Zero, absDxB = BigInteger.Zero, absDyB = BigInteger.Zero;
                double[] enLoLocal = enLoBuf, enHiLocal = enHiBuf;
                order.Sort((iu, iv) => {
                    if (iu == iv) return 0;
                    if (enHiLocal[iu] < enLoLocal[iv]) return -1;
                    if (enHiLocal[iv] < enLoLocal[iu]) return 1;
                    if (hasExact == null) {
                        hasExact = new bool[hitCount];
                        exactSpans = new ((BigInteger, BigInteger), (BigInteger, BigInteger))[hitCount];
                    }
                    if (!hasDeltaB) {
                        dxB = qxB - pxB; dyB = qyB - pyB;
                        absDxB = BigInteger.Abs(dxB); absDyB = BigInteger.Abs(dyB);
                        hasDeltaB = true;
                    }
                    if (!hasExact[iu]) { exactSpans[iu] = Span(pxB, pyB, dxB, dyB, absDxB, absDyB, metPixels[iu]); hasExact[iu] = true; }
                    if (!hasExact[iv]) { exactSpans[iv] = Span(pxB, pyB, dxB, dyB, absDxB, absDyB, metPixels[iv]); hasExact[iv] = true; }
                    return CompareMet((exactSpans[iu], metPixels[iu]), (exactSpans[iv], metPixels[iv]));
                });
                var chainB = new List<(long, long)>(hitCount);
                for (int i = 0; i < hitCount; ++i) {
                    var mp = metPixels[order[i]];
                    if (chainB.Count == 0 || !chainB[chainB.Count - 1].Equals(mp)) chainB.Add(mp);
                }
                if (incremental) chains[segIdx] = chainB;
                else { chains.Add(chainB); chainChanged[segIdx] = true; }
            }
        }
    }
}
