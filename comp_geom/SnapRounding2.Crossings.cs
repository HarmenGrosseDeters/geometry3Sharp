using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

// Snap rounding: finding the proper crossings of the input segments and their pixels
namespace g3
{
    internal partial class SnapRounding2
    {
        long BucketOf(long k) => k >= 0 ? k / bucket : -((-k + bucket - 1) / bucket);

        /// <summary> the buckets a segment between two pixels may touch: sampled at a quarter bucket, with all neighbours </summary>
        IEnumerable<(long, long)> Buckets((long, long) a, (long, long) b)
        {
            var seen = new HashSet<(long, long)>();
            long dx = b.Item1 - a.Item1, dy = b.Item2 - a.Item2;
            long steps = Math.Max(1, 4 * Math.Max(Math.Abs(dx), Math.Abs(dy)) / bucket + 1);
            for (long i = 0; i <= steps; ++i) {
                long x = a.Item1 + (long)Math.Round((double)dx * i / steps), y = a.Item2 + (long)Math.Round((double)dy * i / steps);
                long gx = BucketOf(x), gy = BucketOf(y);
                for (long ox = -1; ox <= 1; ++ox) for (long oy = -1; oy <= 1; ++oy) if (seen.Add((gx + ox, gy + oy))) yield return (gx + ox, gy + oy);
            }
        }

        // ------------------------------------------------------------ the algorithm

        void Compute()
        {
            for (int i = 0; i < input.Points.Count; ++i) hot.Add((KX[i], KY[i]));
            AddCrossings();
            pendingDeltaHot = null;
            while (true) {
                if (++Rounds > RoundLimit) throw new InvalidOperationException("snap rounding did not settle within " + I(RoundLimit) + " rounds");
                incrementalRound = !DisableIncrementalForTests && pendingDeltaHot != null;
                RouteAll();
                var critical = Critical();
                if (critical.Count == 0) break;
                int before = hot.Count;
                Restore(critical);
                if (hot.Count == before) throw new InvalidOperationException("snap rounding: a round added no hot pixel");
            }
            Build();
        }

        /// <summary>
        /// Conservative double orientation filter (returns 0 when uncertain, so caller falls back to exact BigInteger Orient).
        /// Margin 1e-12 * detsum is > 3000x Shewchuk's (3 + 16*eps)*eps bound; detsum > 1e-290 excludes subnormal underflow.
        /// </summary>
        static int OrientFilter(Vector2d a, Vector2d b, Vector2d c)
        {
            double dl = (b.x - a.x) * (c.y - a.y);
            double dr = (b.y - a.y) * (c.x - a.x);
            double det = dl - dr;
            double sum = Math.Abs(dl) + Math.Abs(dr);
            if (sum > 1e-290 && !double.IsInfinity(sum) && !double.IsNaN(det) && Math.Abs(det) > 1e-12 * sum)
                return det > 0 ? 1 : -1;
            return 0;
        }

        static void MergeSortSegsByMinX(int[] order, int[] tmp, double[] minX, int lo, int hi)
        {
            int len = hi - lo;
            if (len <= 16) {
                for (int i = lo + 1; i < hi; ++i) {
                    int key = order[i];
                    double kx = minX[key];
                    int j = i - 1;
                    while (j >= lo && (minX[order[j]] > kx || (minX[order[j]] == kx && order[j] > key))) { order[j + 1] = order[j]; --j; }
                    order[j + 1] = key;
                }
                return;
            }
            int mid = lo + (len >> 1);
            MergeSortSegsByMinX(order, tmp, minX, lo, mid);
            MergeSortSegsByMinX(order, tmp, minX, mid, hi);
            int p = lo, q = mid, dst = lo;
            while (p < mid && q < hi) {
                int ip = order[p], iq = order[q];
                if (minX[ip] > minX[iq] || (minX[ip] == minX[iq] && ip > iq)) tmp[dst++] = order[q++];
                else tmp[dst++] = order[p++];
            }
            while (p < mid) tmp[dst++] = order[p++];
            while (q < hi) tmp[dst++] = order[q++];
            for (int i = lo; i < hi; ++i) order[i] = tmp[i];
        }

        /// <summary>
        /// Certified interval filter for the crossing pixel of properly intersecting segments ab and cd.
        /// ExactInterval encloses the exact intersection (x*, y*) in [ix.Lo, ix.Hi] x [iy.Lo, iy.Hi].
        /// Because SnapGrid.Pixel(double) is exact and monotone non-decreasing, Pixel(ix.Lo) == Pixel(ix.Hi)
        /// (within |k| &lt; 2^40) proves the exact crossing pixel without BigInteger arithmetic.
        /// </summary>
        internal static bool TryCrossingPixelFast(Vector2d a, Vector2d b, Vector2d c, Vector2d d, SnapGrid grid, out long kx, out long ky)
        {
            kx = 0; ky = 0;
            double gw = grid.W;
            if (!(gw > 0) || double.IsInfinity(gw)) return false;
            ExactInterval ax = ExactInterval.Of(a.x), ay = ExactInterval.Of(a.y);
            ExactInterval bax = ExactInterval.Of(b.x) - ax, bay = ExactInterval.Of(b.y) - ay;
            ExactInterval dcx = ExactInterval.Of(d.x) - ExactInterval.Of(c.x), dcy = ExactInterval.Of(d.y) - ExactInterval.Of(c.y);
            ExactInterval den = bax * dcy - bay * dcx;
            if (!(den.Lo > 0 || den.Hi < 0)) return false;
            ExactInterval num = (ExactInterval.Of(c.x) - ax) * dcy - (ExactInterval.Of(c.y) - ay) * dcx;
            ExactInterval t = num / den;
            ExactInterval ix = ax + t * bax;
            ExactInterval iy = ay + t * bay;
            // Reject NaN, infinity, and coordinates near/beyond 2^40 pixels before calling SnapGrid.Pixel
            // (so SnapGrid.PixelExact cannot overflow long and PixelOf handles the 2^40 ArgumentException).
            const double MaxPixelRatio = 1099511627776.0; // 2^40
            if (!(Math.Abs(ix.Lo / gw) < MaxPixelRatio && Math.Abs(ix.Hi / gw) < MaxPixelRatio
                && Math.Abs(iy.Lo / gw) < MaxPixelRatio && Math.Abs(iy.Hi / gw) < MaxPixelRatio))
                return false;
            long kx0 = grid.Pixel(ix.Lo), kx1 = grid.Pixel(ix.Hi);
            if (kx0 != kx1) return false;
            long ky0 = grid.Pixel(iy.Lo), ky1 = grid.Pixel(iy.Hi);
            if (ky0 != ky1) return false;
            const long PixelLimit = 1L << 40;
            if (kx0 <= -PixelLimit || kx0 >= PixelLimit || ky0 <= -PixelLimit || ky0 >= PixelLimit)
                return false;
            kx = kx0; ky = ky0;
            return true;
        }

        void TestCrossingPair(int i, int j)
        {
            var (a, b) = routed[i]; var (c, d) = routed[j];
            if (!DisableFastAddCrossingsForTests && (a == c || a == d || b == c || b == d)) {
                ++WorkCrossingSharedEndpointSkipped;
                return;
            }
            var pa = input.Points[a]; var pb = input.Points[b]; var pc = input.Points[c]; var pd = input.Points[d];
            int o1 = OrientFilter(pa, pb, pc); if (o1 == 0) o1 = Orient(X[a], Y[a], X[b], Y[b], X[c], Y[c]);
            int o2 = OrientFilter(pa, pb, pd); if (o2 == 0) o2 = Orient(X[a], Y[a], X[b], Y[b], X[d], Y[d]);
            if (o1 * o2 >= 0) return;
            int o3 = OrientFilter(pc, pd, pa); if (o3 == 0) o3 = Orient(X[c], Y[c], X[d], Y[d], X[a], Y[a]);
            int o4 = OrientFilter(pc, pd, pb); if (o4 == 0) o4 = Orient(X[c], Y[c], X[d], Y[d], X[b], Y[b]);
            if (o3 * o4 >= 0) return;
            if (TryCrossingPixelFast(pa, pb, pc, pd, grid, out long ckx, out long cky)) {
                hot.Add((ckx, cky));
                ++Crossings;
                return;
            }
            // a + t (b - a), t = cross(c - a, d - c) / cross(b - a, d - c)
            BigInteger den = (X[b] - X[a]) * (Y[d] - Y[c]) - (Y[b] - Y[a]) * (X[d] - X[c]);
            BigInteger num = (X[c] - X[a]) * (Y[d] - Y[c]) - (Y[c] - Y[a]) * (X[d] - X[c]);
            if (den.Sign < 0) { den = -den; num = -num; }
            hot.Add((PixelOf(X[a] * den + num * (X[b] - X[a]), den), PixelOf(Y[a] * den + num * (Y[b] - Y[a]), den)));
            ++Crossings;
        }

        struct SegBox
        {
            public double MinX, MaxX, MinY, MaxY;
            public int SegId;
        }

        struct SegBvhNode
        {
            public double MinX, MaxX, MinY, MaxY;
            public int Start, Count, Left, Right, MaxSegId;
        }

        static void MergeSortBoxes(SegBox[] boxes, SegBox[] tmp, bool byX, int lo, int hi)
        {
            if (hi - lo <= 16) {
                for (int i = lo + 1; i < hi; ++i) {
                    var v = boxes[i];
                    double kv = byX ? (0.5 * v.MinX + 0.5 * v.MaxX) : (0.5 * v.MinY + 0.5 * v.MaxY);
                    int j = i - 1;
                    while (j >= lo) {
                        double kj = byX ? (0.5 * boxes[j].MinX + 0.5 * boxes[j].MaxX) : (0.5 * boxes[j].MinY + 0.5 * boxes[j].MaxY);
                        if (kj < kv || (kj == kv && boxes[j].SegId <= v.SegId)) break;
                        boxes[j + 1] = boxes[j];
                        --j;
                    }
                    boxes[j + 1] = v;
                }
                return;
            }
            int mid = lo + ((hi - lo) >> 1);
            MergeSortBoxes(boxes, tmp, byX, lo, mid);
            MergeSortBoxes(boxes, tmp, byX, mid, hi);
            int a = lo, b = mid, dst = lo;
            while (a < mid && b < hi) {
                double ka = byX ? (0.5 * boxes[a].MinX + 0.5 * boxes[a].MaxX) : (0.5 * boxes[a].MinY + 0.5 * boxes[a].MaxY);
                double kb = byX ? (0.5 * boxes[b].MinX + 0.5 * boxes[b].MaxX) : (0.5 * boxes[b].MinY + 0.5 * boxes[b].MaxY);
                if (ka < kb || (ka == kb && boxes[a].SegId <= boxes[b].SegId)) tmp[dst++] = boxes[a++];
                else tmp[dst++] = boxes[b++];
            }
            while (a < mid) tmp[dst++] = boxes[a++];
            while (b < hi) tmp[dst++] = boxes[b++];
            for (int i = lo; i < hi; ++i) boxes[i] = tmp[i];
        }

        static int PartitionBoxes(SegBox[] boxes, bool byX, double pivot, int lo, int hi)
        {
            int l = lo, r = hi - 1;
            if (byX) {
                while (l <= r) {
                    if (0.5 * boxes[l].MinX + 0.5 * boxes[l].MaxX < pivot) ++l;
                    else { var t = boxes[l]; boxes[l] = boxes[r]; boxes[r] = t; --r; }
                }
            } else {
                while (l <= r) {
                    if (0.5 * boxes[l].MinY + 0.5 * boxes[l].MaxY < pivot) ++l;
                    else { var t = boxes[l]; boxes[l] = boxes[r]; boxes[r] = t; --r; }
                }
            }
            return l;
        }

        static int BuildSegBvhNode(SegBox[] boxes, SegBvhNode[] nodes, ref int nodeCount, ref SegBox[] sortTmp, int lo, int hi, int depth)
        {
            int id = nodeCount++;
            ref readonly var b0 = ref boxes[lo];
            double bMinX = b0.MinX, bMaxX = b0.MaxX, bMinY = b0.MinY, bMaxY = b0.MaxY;
            double cMinX = 0.5 * bMinX + 0.5 * bMaxX, cMaxX = cMinX;
            double cMinY = 0.5 * bMinY + 0.5 * bMaxY, cMaxY = cMinY;
            int maxSeg = b0.SegId;
            for (int k = lo + 1; k < hi; ++k) {
                ref readonly var b = ref boxes[k];
                if (b.SegId > maxSeg) maxSeg = b.SegId;
                if (b.MinX < bMinX) bMinX = b.MinX;
                if (b.MaxX > bMaxX) bMaxX = b.MaxX;
                if (b.MinY < bMinY) bMinY = b.MinY;
                if (b.MaxY > bMaxY) bMaxY = b.MaxY;
                double cx = 0.5 * b.MinX + 0.5 * b.MaxX;
                double cy = 0.5 * b.MinY + 0.5 * b.MaxY;
                if (cx < cMinX) cMinX = cx; else if (cx > cMaxX) cMaxX = cx;
                if (cy < cMinY) cMinY = cy; else if (cy > cMaxY) cMaxY = cy;
            }
            int len = hi - lo;
            if (len <= 8) {
                nodes[id] = new SegBvhNode {
                    MinX = bMinX, MaxX = bMaxX, MinY = bMinY, MaxY = bMaxY,
                    Start = lo, Count = len, Left = -1, Right = -1, MaxSegId = maxSeg
                };
                return id;
            }
            // Half-scaled spans avoid overflow when finite coordinates lie near +/-1e308 with opposite signs.
            double spanX = 0.5 * cMaxX - 0.5 * cMinX;
            double spanY = 0.5 * cMaxY - 0.5 * cMinY;
            bool splitX = spanX >= spanY;
            int mid;
            if (depth >= 48) {
                if (sortTmp == null) sortTmp = new SegBox[boxes.Length];
                MergeSortBoxes(boxes, sortTmp, splitX, lo, hi);
                mid = lo + (len >> 1);
            } else {
                double pivot = splitX ? (0.5 * cMinX + 0.5 * cMaxX) : (0.5 * cMinY + 0.5 * cMaxY);
                mid = PartitionBoxes(boxes, splitX, pivot, lo, hi);
                if (mid == lo || mid == hi) {
                    double altPivot = splitX ? (0.5 * cMinY + 0.5 * cMaxY) : (0.5 * cMinX + 0.5 * cMaxX);
                    mid = PartitionBoxes(boxes, !splitX, altPivot, lo, hi);
                    if (mid == lo || mid == hi) mid = lo + (len >> 1);
                }
            }
            int left = BuildSegBvhNode(boxes, nodes, ref nodeCount, ref sortTmp, lo, mid, depth + 1);
            int right = BuildSegBvhNode(boxes, nodes, ref nodeCount, ref sortTmp, mid, hi, depth + 1);
            nodes[id] = new SegBvhNode {
                MinX = bMinX, MaxX = bMaxX, MinY = bMinY, MaxY = bMaxY,
                Start = lo, Count = 0, Left = left, Right = right, MaxSegId = maxSeg
            };
            return id;
        }

        /// <summary> the pixels of the proper crossings of the input constraints (touching ends are input points, already hot) </summary>
        void AddCrossings()
        {
            int m = routed.Count;
            if (m > 64) {
                if (!DisableFastAddCrossingsForTests) {
                    var boxes = new SegBox[m];
                    for (int i = 0; i < m; ++i) {
                        var (a, b) = routed[i];
                        var pa = input.Points[a]; var pb = input.Points[b];
                        boxes[i] = new SegBox {
                            MinX = Math.Min(pa.x, pb.x), MaxX = Math.Max(pa.x, pb.x),
                            MinY = Math.Min(pa.y, pb.y), MaxY = Math.Max(pa.y, pb.y),
                            SegId = i
                        };
                    }
                    var nodes = new SegBvhNode[2 * m];
                    int nodeCount = 0;
                    SegBox[] sortTmp = null;
                    BuildSegBvhNode(boxes, nodes, ref nodeCount, ref sortTmp, 0, m, 0);
                    var stack = new int[128];
                    for (int q = 0; q < m; ++q) {
                        if ((q & 63) == 0) cancel.ThrowIfCancellationRequested();
                        ref readonly var qb = ref boxes[q];
                        int i = qb.SegId;
                        if (nodes[0].MaxSegId <= i) continue;
                        double lx = qb.MinX, hx = qb.MaxX, ly = qb.MinY, hy = qb.MaxY;
                        int top = 0;
                        stack[top++] = 0;
                        while (top > 0) {
                            ++WorkCrossingBvhNodeVisits;
                            ref readonly var node = ref nodes[stack[--top]];
                            if (node.MaxSegId <= i || node.MaxX < lx || node.MinX > hx || node.MaxY < ly || node.MinY > hy)
                                continue;
                            if (node.Count > 0) {
                                int end = node.Start + node.Count;
                                for (int k = node.Start; k < end; ++k) {
                                    ref readonly var cb = ref boxes[k];
                                    int j = cb.SegId;
                                    if (j <= i) continue;
                                    ++WorkCrossingBoxTests;
                                    if (cb.MaxX < lx || cb.MinX > hx || cb.MaxY < ly || cb.MinY > hy) continue;
                                    TestCrossingPair(i, j);
                                }
                            } else {
                                stack[top++] = node.Right;
                                stack[top++] = node.Left;
                            }
                        }
                    }
                    return;
                }
                // Sweep along the axis with shorter typical segment span (Y for mostly horizontal bundles, X otherwise).
                var minX = new double[m]; var maxX = new double[m]; var minY = new double[m]; var maxY = new double[m];
                var order = new int[m];
                int moreHorizontal = 0;
                for (int i = 0; i < m; ++i) {
                    var (a, b) = routed[i];
                    var pa = input.Points[a]; var pb = input.Points[b];
                    double lx = Math.Min(pa.x, pb.x), hx = Math.Max(pa.x, pb.x);
                    double ly = Math.Min(pa.y, pb.y), hy = Math.Max(pa.y, pb.y);
                    minX[i] = lx; maxX[i] = hx; minY[i] = ly; maxY[i] = hy;
                    if (hx - lx > hy - ly) ++moreHorizontal;
                    order[i] = i;
                }
                bool sweepY = moreHorizontal > (m >> 1);
                var sweepLo = sweepY ? minY : minX;
                var sweepHi = sweepY ? maxY : maxX;
                var otherLo = sweepY ? minX : minY;
                var otherHi = sweepY ? maxX : maxY;
                MergeSortSegsByMinX(order, new int[m], sweepLo, 0, m);
                for (int u = 0; u < m; ++u) {
                    if ((u & 63) == 0) cancel.ThrowIfCancellationRequested();
                    int i = order[u];
                    double hiS = sweepHi[i], loO = otherLo[i], hiO = otherHi[i];
                    for (int v = u + 1; v < m; ++v) {
                        int j = order[v];
                        if (sweepLo[j] > hiS) break;
                        ++WorkCrossingBoxTests;
                        if (otherHi[j] < loO || otherLo[j] > hiO) continue;
                        TestCrossingPair(i, j);
                    }
                }
                return;
            }
            var byBucket = new Dictionary<(long, long), List<int>>();
            for (int i = 0; i < m; ++i)
                foreach (var key in Buckets((KX[routed[i].a], KY[routed[i].a]), (KX[routed[i].b], KY[routed[i].b]))) {
                    if (!byBucket.TryGetValue(key, out var list)) byBucket[key] = list = new List<int>();
                    list.Add(i);
                }
            var tested = new HashSet<(int, int)>();
            foreach (var key in byBucket.Keys.OrderBy(k => k.Item1).ThenBy(k => k.Item2)) {
                cancel.ThrowIfCancellationRequested();
                var list = byBucket[key];
                for (int u = 0; u < list.Count; ++u)
                    for (int v = u + 1; v < list.Count; ++v) {
                        int i = Math.Min(list[u], list[v]), j = Math.Max(list[u], list[v]);
                        if (!tested.Add((i, j))) continue;
                        var (a, b) = routed[i]; var (c, d) = routed[j];
                        // (a filter in doubles: boxes that do not meet cannot cross; the box test on doubles is exact)
                        var pa = input.Points[a]; var pb = input.Points[b]; var pc = input.Points[c]; var pd = input.Points[d];
                        if (Math.Max(pa.x, pb.x) < Math.Min(pc.x, pd.x) || Math.Max(pc.x, pd.x) < Math.Min(pa.x, pb.x)
                            || Math.Max(pa.y, pb.y) < Math.Min(pc.y, pd.y) || Math.Max(pc.y, pd.y) < Math.Min(pa.y, pb.y)) continue;
                        TestCrossingPair(i, j);
                    }
            }
        }
    }
}
