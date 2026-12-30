// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// TriangleBoxTree: the box tree over triangles and segments used by the arrangement
namespace g3
{
    /// <summary>
    /// Bounding volume hierarchy of boxes with closed overlap tests and no padding, so that it never
    /// misses a pair of touching boxes (for exact computations). Above MedianSplitBelow boxes they are sorted once along
    /// a Morton curve of their centres (as Geogram's MeshFacetsAABB, Lévy; Lauterbach et al. 2009; the coordinates as
    /// ranks where one far box would squeeze the others into a few cells) and every range splits where the highest
    /// differing bit of its codes changes (Karras 2012); smaller trees keep the median split on the longest axis. On
    /// Thingi10K this gives tighter nodes than the median split on the longest axis used before
    /// (docs/internal/perf/EXACT_BOOLEAN_PERFORMANCE.md). The order only steers which boxes share a node: the boxes a query
    /// finds, and the pairs, are the same.
    /// </summary>
    internal class TriangleBoxTree
    {
        List<AxisAlignedBox3d> boxes;       // the input of the build; released at its end (the trees live through the classification)
        readonly int[] order;
        const int LeafSize = 8;
        // small trees (eg SafeRounding's tree of the changed triangles, rebuilt often) take the median split on the
        // longest axis per node, which is cheaper to build; larger ones the Morton order
        const int MedianSplitBelow = 4096;
        readonly bool median;
        double[] keys;              // the median split's sort keys while building (released with boxes)
        long[] sortedCodes;         // the Morton codes in order (while building)
        // nodes (in the order of construction, the root first): box (min x, y, z, max x, y, z), first index into
        // order and count, children (-1 for a leaf)
        int nodeCount;
        double[] nodeBox;
        int[] nodeStart, nodeSize, nodeLeft, nodeRight;
        // the boxes in the order of `order` (6 doubles each), so that the leaves are scanned in sequence
        readonly double[] leafBox;

        [MethodImpl(JitHints.Optimize)]
        public TriangleBoxTree(List<AxisAlignedBox3d> boxes)
        {
            this.boxes = boxes;
            int n = boxes.Count;
            order = new int[n];
            for (int i = 0; i < n; ++i)
                order[i] = i;
            median = n <= MedianSplitBelow;
            // Stryker disable all: the order only decides which boxes share a node (performance, not results)
            if (median) {
                keys = new double[n];
                permute_for_tests(n);
            } else
                morton_order(n);
            // Stryker restore all
            // (at most 2 n / LeafSize * 2 + 1 nodes: every inner node splits a range of more than LeafSize in halves)
            int cap = capacity(n);
            nodeBox = new double[6 * cap];
            nodeStart = new int[cap]; nodeSize = new int[cap]; nodeLeft = new int[cap]; nodeRight = new int[cap];
            if (n > 0) {
                if (median == false && n >= ParallelBuildFrom) {
                    ParallelBuildsOnThisThread++;
                    build_parallel(n);
                }
                else {
                    var nodes = new Nodes(nodeBox, nodeStart, nodeSize, nodeLeft, nodeRight);
                    build(nodes, 0, n);
                    nodeCount = nodes.Count;
                }
            }
            sortedCodes = null;
            leafBox = new double[6 * n];
            if (n >= ParallelBuildFrom && median == false)
                gParallel.ForRange(blocks(n), (b) => {
                    for (int i = b * BlockSize; i < Math.Min(n, (b + 1) * BlockSize); ++i)
                        put(leafBox, i, boxes[order[i]]);
                });
            else
                for (int i = 0; i < n; ++i)
                    put(leafBox, i, boxes[order[i]]);
            // (queries read leafBox and the nodes only: the list of boxes, 48 bytes per triangle, and the sort keys
            // would live as long as the tree)
            this.boxes = null;
            keys = null;
        }

        static int capacity(int n) { return 4 * (n / LeafSize) + 3; }

        // from this many boxes on the tree is built (Morton order, codes, sort, nodes) in parallel over fixed blocks and
        // subtrees, to the same tree as the serial build (tests set it)
        // (8192, down from 262144: the operands of a boolean have 1k-100k triangles, so their trees, and the result's tree in SafeRounding,
        // were built serially; the parallel tree is the serial one node for node, so only the time changes. Above the median split's 4096
        // boxes; benchmarks/BooleanComparison/README.md, "Thread scaling: the tree build threshold")
        internal const int DefaultParallelBuildFrom = 8192;
        internal static volatile int ParallelBuildFrom = DefaultParallelBuildFrom;
        internal const int MedianSplitLimit = MedianSplitBelow;
        // for tests: the parallel builds started on this thread
        [ThreadStatic] internal static int ParallelBuildsOnThisThread;
        const int BlockSize = 4096;
        static int blocks(int n) { return (n + BlockSize - 1) / BlockSize; }
        // the top of the tree down to this depth is built serially, the subtrees below it in parallel
        const int TopDepth = 4;

        // the nodes of a tree or subtree (arrays of the capacity), numbered in the order of construction
        sealed class Nodes
        {
            public readonly double[] Box;
            public readonly int[] Start, Size, Left, Right;
            public int Count;
            public Nodes(int cap) : this(new double[6 * cap], new int[cap], new int[cap], new int[cap], new int[cap]) { }
            public Nodes(double[] box, int[] start, int[] size, int[] left, int[] right)
            {
                Box = box; Start = start; Size = size; Left = left; Right = right;
            }
        }

        // a node of the serially built top of the tree: a range split in two top nodes, or a subtree (task) built apart
        sealed class Top
        {
            public int Start, Count, Left = -1, Right = -1, Task = -1;
        }

        // The tree of the Morton order, built the same as by build(): the top levels serially (only the split points),
        // the subtrees below TopDepth in parallel, each into its own node arrays, then renumbered in the order of
        // construction (the root first, each node before its subtrees, left before right) as the serial build numbers them
        void build_parallel(int n)
        {
            var tops = new List<Top>();
            var tasks = new List<Top>();
            make_top(tops, tasks, 0, n, 0);
            var parts = new Nodes[tasks.Count];
            gParallel.ForRange(tasks.Count, (i) => {
                parts[i] = new Nodes(capacity(tasks[i].Count));
                build(parts[i], tasks[i].Start, tasks[i].Count);
            });
            var all = new Nodes(nodeBox, nodeStart, nodeSize, nodeLeft, nodeRight);
            assign(tops, parts, all, 0);
            nodeCount = all.Count;
        }

        int make_top(List<Top> tops, List<Top> tasks, int start, int count, int depth)
        {
            var t = new Top() { Start = start, Count = count };
            int id = tops.Count;
            tops.Add(t);
            if (depth == TopDepth || count <= LeafSize) {
                t.Task = tasks.Count;
                tasks.Add(t);
                return id;
            }
            int half = split(start, count);
            t.Left = make_top(tops, tasks, start, half, depth + 1);
            t.Right = make_top(tops, tasks, start + half, count - half, depth + 1);
            return id;
        }

        // gives the nodes of top node ti their numbers in `all` (the next free ones, parents first) and returns its number
        int assign(List<Top> tops, Nodes[] parts, Nodes all, int ti)
        {
            Top t = tops[ti];
            int id = all.Count;
            if (t.Task >= 0) {
                Nodes p = parts[t.Task];
                Array.Copy(p.Box, 0, all.Box, 6 * id, 6 * p.Count);
                Array.Copy(p.Start, 0, all.Start, id, p.Count);
                Array.Copy(p.Size, 0, all.Size, id, p.Count);
                for (int j = 0; j < p.Count; ++j) {
                    all.Left[id + j] = p.Left[j] < 0 ? -1 : p.Left[j] + id;
                    all.Right[id + j] = p.Right[j] < 0 ? -1 : p.Right[j] + id;
                }
                all.Count += p.Count;
                return id;
            }
            all.Count++;
            all.Start[id] = t.Start;
            all.Size[id] = t.Count;
            int left = assign(tops, parts, all, t.Left);
            int right = assign(tops, parts, all, t.Right);
            all.Left[id] = left;
            all.Right[id] = right;
            // (the box of a node: that of the boxes of its range, which is the union of its children's)
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int c = 0; c < 2; ++c) {
                int ch = c == 0 ? left : right;
                // (the six-number constructor keeps the box as stored: the vector constructor orders min and max, which an inverted box
                // (AxisAlignedBox3d.Empty) or one with a NaN in only one of them would not survive; the serial build unions the boxes as they are)
                box.Contain(new AxisAlignedBox3d(all.Box[6 * ch], all.Box[6 * ch + 1], all.Box[6 * ch + 2],
                    all.Box[6 * ch + 3], all.Box[6 * ch + 4], all.Box[6 * ch + 5]));
            }
            put(all.Box, id, box);
            return id;
        }

        // tests: the same nodes, order and leaf boxes
        internal bool SameAs(TriangleBoxTree o)
        {
            if (nodeCount != o.nodeCount || order.Length != o.order.Length)
                return false;
            for (int i = 0; i < nodeCount; ++i) {
                if (nodeStart[i] != o.nodeStart[i] || nodeSize[i] != o.nodeSize[i] || nodeLeft[i] != o.nodeLeft[i] || nodeRight[i] != o.nodeRight[i])
                    return false;
                for (int k = 0; k < 6; ++k)
                    if (BitConverter.DoubleToInt64Bits(nodeBox[6 * i + k]) != BitConverter.DoubleToInt64Bits(o.nodeBox[6 * i + k]))
                        return false;
            }
            for (int i = 0; i < order.Length; ++i)
                if (order[i] != o.order[i])
                    return false;
            for (int i = 0; i < leafBox.Length; ++i)
                if (BitConverter.DoubleToInt64Bits(leafBox[i]) != BitConverter.DoubleToInt64Bits(o.leafBox[i]))
                    return false;
            return true;
        }

        // tests: same tree topology and leaf order (independent of coordinate scaling)
        internal bool SameTopologyAndOrder(TriangleBoxTree o)
        {
            if (nodeCount != o.nodeCount || order.Length != o.order.Length)
                return false;
            for (int i = 0; i < nodeCount; ++i)
                if (nodeStart[i] != o.nodeStart[i] || nodeSize[i] != o.nodeSize[i] || nodeLeft[i] != o.nodeLeft[i] || nodeRight[i] != o.nodeRight[i])
                    return false;
            for (int i = 0; i < order.Length; ++i)
                if (order[i] != o.order[i])
                    return false;
            return true;
        }

        // tests: inspect node layout and box order
        internal int[] OrderCopy() { return (int[])order.Clone(); }
        internal void GetNode(int node, out int start, out int size, out int left, out int right)
        {
            start = nodeStart[node]; size = nodeSize[node]; left = nodeLeft[node]; right = nodeRight[node];
        }

        [MethodImpl(JitHints.Optimize)]
        static void put(double[] a, int i, AxisAlignedBox3d b)
        {
            a[6 * i] = b.Min.x; a[6 * i + 1] = b.Min.y; a[6 * i + 2] = b.Min.z;
            a[6 * i + 3] = b.Max.x; a[6 * i + 4] = b.Max.y; a[6 * i + 5] = b.Max.z;
        }

        // the node of the range [start, start + count) and, below it, the nodes of the halves, into nd (numbered from nd.Count)
        [MethodImpl(JitHints.Optimize)]
        int build(Nodes nd, int start, int count)
        {
            int node = nd.Count++;
            nd.Start[node] = start; nd.Size[node] = count; nd.Left[node] = -1; nd.Right[node] = -1;
            if (count <= LeafSize) {
                AxisAlignedBox3d leaf = AxisAlignedBox3d.Empty;
                for (int i = start; i < start + count; ++i)
                    leaf.Contain(boxes[order[i]]);
                put(nd.Box, node, leaf);
                return node;
            }
            int half = count / 2;
            // Stryker disable all: the split only decides which boxes share a node (performance, not results)
            if (median) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int i = start; i < start + count; ++i)
                    box.Contain(boxes[order[i]]);
                put(nd.Box, node, box);
                Vector3d d = box.Diagonal;
                int axis = (d.x >= d.y && d.x >= d.z) ? 0 : (d.y >= d.z) ? 1 : 2;
                for (int i = start; i < start + count; ++i)
                    keys[i] = boxes[order[i]].Min[axis] + boxes[order[i]].Max[axis];
                select(start, start + count - 1, start + half);
                int leftM = build(nd, start, half);
                int rightM = build(nd, start + half, count - half);
                nd.Left[node] = leftM;
                nd.Right[node] = rightM;
                return node;
            }
            half = split(start, count);
            // Stryker restore all
            int left = build(nd, start, half);
            int right = build(nd, start + half, count - half);
            nd.Left[node] = left;
            nd.Right[node] = right;
            AxisAlignedBox3d merged = AxisAlignedBox3d.Empty;
            for (int c = 0; c < 2; ++c) {
                int ch = c == 0 ? left : right;
                merged.Contain(new AxisAlignedBox3d(nd.Box[6 * ch], nd.Box[6 * ch + 1], nd.Box[6 * ch + 2],
                    nd.Box[6 * ch + 3], nd.Box[6 * ch + 4], nd.Box[6 * ch + 5]));
            }
            put(nd.Box, node, merged);
            return node;
        }

        // the size of the left half of a range of Morton-ordered boxes of more than LeafSize
        int split(int start, int count)
        {
            int half = count / 2;
            // Stryker disable all: the split only decides which boxes share a node (performance, not results)
            // the boxes are in Morton order: split where the highest bit in which the range's codes differ changes,
            // so that the halves are octree cells and not the two ends of a jump of the curve; equal codes fall back
            // to a spatial longest-axis median split over [start, start + count) so collapsed clusters do not split
            // in input-index order (#2125); a split that leaves too little on a side falls back to the middle
            long a = sortedCodes[start], b = sortedCodes[start + count - 1];
            if (a == b) {
                split_equal_codes(start, count, half);
                return half;
            }
            long bit = highest_bit(a ^ b);
            int lo = start, hi = start + count - 1;
            // (the codes ascend and share the bits above: the first one with the bit set)
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if ((sortedCodes[mid] & bit) != 0) hi = mid; else lo = mid + 1;
            }
            // Stryker restore all
            // (not performance only, the safety of the arrays: each side at least LeafSize / 2, so the leaves hold
            // 4 or more and the nodes fit the capacity, at most n / 2 - 1; without it a crafted input peels single
            // boxes off and overflows it, BoxTreeMortonTests. And an eighth, so the depth stays below
            // log(n / 4) / log(8 / 7) + 1, 110 for 1e7 boxes, within the query stack of 256; the depth is also
            // bounded without it, by the 63 bits of the codes (one highest-bit split each per path) plus the
            // middle splits of equal codes, so the eighth is balance, and the tests do not see it)
            int h = lo - start, least = Math.Max(count / 8, LeafSize / 2);
            if (h >= least && count - h >= least)
                half = h;
            return half;
        }

        // Stryker disable all: ordering fallback for collapsed equal-code ranges (performance only, #2125)
        void split_equal_codes(int start, int count, int half)
        {
            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
            int end = start + count;
            for (int i = start; i < end; ++i) {
                AxisAlignedBox3d b = boxes[order[i]];
                double cx = 0.5 * b.Min.x + 0.5 * b.Max.x;
                double cy = 0.5 * b.Min.y + 0.5 * b.Max.y;
                double cz = 0.5 * b.Min.z + 0.5 * b.Max.z;
                if (cx < minX) minX = cx; if (cx > maxX) maxX = cx;
                if (cy < minY) minY = cy; if (cy > maxY) maxY = cy;
                if (cz < minZ) minZ = cz; if (cz > maxZ) maxZ = cz;
            }
            double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
            int axis = (dx >= dy && dx >= dz) ? 0 : (dy >= dz) ? 1 : 2;
            double span = axis == 0 ? dx : (axis == 1 ? dy : dz);
            if (!(span > 0))
                return;
            var k = new double[count];
            for (int i = 0; i < count; ++i) {
                AxisAlignedBox3d b = boxes[order[start + i]];
                double v = 0.5 * b.Min[axis] + 0.5 * b.Max[axis];
                k[i] = double.IsNaN(v) ? double.NegativeInfinity : v;
            }
            int lo = 0, hi = count - 1;
            while (lo < hi) {
                double pivot = k[(lo + hi) >> 1];
                int i = lo, j = hi;
                while (i <= j) {
                    while (k[i] < pivot) i++;
                    while (k[j] > pivot) j--;
                    if (i <= j) {
                        double tk = k[i]; k[i] = k[j]; k[j] = tk;
                        int to = order[start + i]; order[start + i] = order[start + j]; order[start + j] = to;
                        i++; j--;
                    }
                }
                if (half <= j) hi = j;
                else if (half >= i) lo = i;
                else return;
            }
        }
        // Stryker restore all

        // tests: the nodes, their capacity, and the depth of the tree (the root at depth 1)
        internal int NodeCount { get { return nodeCount; } }
        internal int NodeCapacity { get { return nodeStart.Length; } }
        internal int Depth()
        {
            int depth = 0;
            var stack = new Stack<(int node, int depth)>();
            if (nodeCount > 0)
                stack.Push((0, 1));
            while (stack.Count > 0) {
                var (node, d) = stack.Pop();
                depth = Math.Max(depth, d);
                if (nodeLeft[node] >= 0) {
                    stack.Push((nodeLeft[node], d + 1));
                    stack.Push((nodeRight[node], d + 1));
                }
            }
            return depth;
        }

        // tests: the nodes a query visits (the traversal of Query, counted; not on the hot path)
        internal long VisitedNodes(AxisAlignedBox3d query)
        {
            if (nodeCount == 0)
                return 0;
            double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
            long visited = 0;
            var stack = new Stack<int>();
            stack.Push(0);
            while (stack.Count > 0) {
                int node = stack.Pop();
                visited++;
                if (overlaps(nodeBox, node, x0, y0, z0, x1, y1, z1) == false || nodeLeft[node] < 0)
                    continue;
                stack.Push(nodeLeft[node]);
                stack.Push(nodeRight[node]);
            }
            return visited;
        }

        [ThreadStatic] static Stack<int> segmentStack;
        /// <summary> call f for every box that the segment p-q intersects, with all boxes expanded by pad </summary>
        [MethodImpl(JitHints.Optimize)]
        public void QuerySegment(Vector3d p, Vector3d q, double pad, Action<int> f)
        {
            var visitor = new ActionVisitor { F = f };
            QuerySegment(p, q, pad, ref visitor);
        }

        /// <summary> receives the indices of QuerySegment (a struct: a query allocates no delegate) </summary>
        internal interface IIndexVisitor
        {
            void Visit(int i);
        }

        struct ActionVisitor : IIndexVisitor
        {
            public Action<int> F;
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Visit(int i) { F(i); }
        }

        /// <summary> QuerySegment with a struct visitor, in the same order </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void QuerySegment<TV>(Vector3d p, Vector3d q, double pad, ref TV f) where TV : struct, IIndexVisitor
        {
            if (nodeCount == 0)
                return;
            // (one stack per thread, reused: the queries of ExactMeshBoolean's tracing are many and short; a callback that
            // queries again on the same thread gets its own)
            Stack<int> stack = segmentStack ?? new Stack<int>();
            segmentStack = null;
            stack.Clear();
            stack.Push(0);
            while (stack.Count > 0) {
                int node = stack.Pop();
                if (segment_hits(nodeBox, node, p, q, pad) == false)
                    continue;
                if (nodeLeft[node] < 0) {
                    for (int i = nodeStart[node]; i < nodeStart[node] + nodeSize[node]; ++i)
                        if (segment_hits(leafBox, i, p, q, pad))
                            f.Visit(order[i]);
                } else {
                    stack.Push(nodeLeft[node]);
                    stack.Push(nodeRight[node]);
                }
            }
            segmentStack = stack;
        }

        // slab test of segment p-q against the box b[6 i ..] expanded by pad (conservative: pad covers the rounding).
        // A near-parallel slab (|q - p| < 1e-300 along k, where the quotients could overflow) rejects only if both
        // ends lie strictly outside on the same side: the segment's projection is [min, max] of the ends, so that is
        // exact, and it leaves t unrestricted (#1673: testing p alone missed a segment whose end q is in the box;
        // tools/Z3Pilot/interval_segment_pilots.py, segment_box, proves the rule sound)
        [MethodImpl(JitHints.Optimize)]
        static bool segment_hits(double[] b, int i, Vector3d p, Vector3d q, double pad)
        {
            double t0 = 0, t1 = 1;
            for (int k = 0; k < 3; ++k) {
                double lo = b[6 * i + k] - pad, hi = b[6 * i + 3 + k] + pad;
                if (pad > 0) {
                    // the padded faces rounded outward: fl(b - pad) can lie up to half an ulp of b inside b - pad, which
                    // the slack does not cover under cancellation (a pad below one ulp of b was lost, #1691); one ulp
                    // out is at or beyond b - pad (ExactInterval.Down / Up: the next double, Rump et al.)
                    lo = ExactInterval.Down(lo);
                    hi = ExactInterval.Up(hi);
                }
                double d = q[k] - p[k];
                if (Math.Abs(d) < 1e-300) {
                    if ((p[k] < lo && q[k] < lo) || (p[k] > hi && q[k] > hi)) return false;
                    continue;
                }
                double ta, tb;
                if (double.IsInfinity(d)) {
                    // q - p overflowed for finite ends (about 2e308 apart): the same quotients from halves, which are
                    // exact for these magnitudes (an end near 0 that halves into the subnormal range moves by at most
                    // 2^-1075, far below the slack); an infinite d made both 0 and culled every such segment
                    double h = q[k] * 0.5 - p[k] * 0.5;
                    ta = (lo * 0.5 - p[k] * 0.5) / h;
                    tb = (hi * 0.5 - p[k] * 0.5) / h;
                } else {
                    ta = (lo - p[k]) / d;
                    tb = (hi - p[k]) / d;
                }
                if (ta > tb) { double tmp = ta; ta = tb; tb = tmp; }
                // widen the interval a little against rounding of the divisions
                double slack = 1e-9 * (Math.Abs(ta) + Math.Abs(tb)) + 1e-12;
                t0 = Math.Max(t0, ta - slack);
                t1 = Math.Min(t1, tb + slack);
                if (t0 > t1) return false;
            }
            return true;
        }

        // Stryker disable all: an ordering heuristic; any permutation gives the same queries and pairs (performance only,
        // measured in docs/internal/perf/EXACT_BOOLEAN_PERFORMANCE.md; BoxTreeOrderTests check the results under random orders)
        // sort order by the Morton code of the box centres: their coordinates over the box of all centres using a
        // uniform isotropic scale (the largest axis span, so thin/planar meshes keep 2D/1D Morton locality), 21 bits per
        // axis; if that squeezes the boxes into few cells (fewer than n / 4 distinct codes), the coordinates as ranks
        // instead (Array.Sort order: NaN first, equal values get equal ranks, scaled to 21 bits). Any remaining subrange
        // whose boxes share one Morton code is split spatially at its exact median along the subrange's longest centre
        // axis (split_equal_codes). Ties of the code: the box index
        [MethodImpl(JitHints.Optimize)]
        void morton_order(int n)
        {
            // the coordinates over the box of all centres first (cheap); if one far box squeezes the others into a few
            // cells (fewer than n / 4 distinct codes), the ranks
            var codes = new long[n];
            var all = AxisAlignedBox3d.Empty;
            for (int i = 0; i < n; ++i)
                all.Contain(boxes[i].Center);
            Vector3d lo = all.Min, ext = all.Max - all.Min;
            const double cells = 2097151;   // 2^21 - 1
            // Isotropic scale from the longest extent so thin or noisy-planar axes are not stretched across all 21 bits (#2125).
            double emax = MathUtil.MaxExact(ext.x, MathUtil.MaxExact(ext.y, ext.z));
            double s = emax > 0 ? cells / emax : 0;
            Action<int, int> encode = (from, to) => {
                for (int i = from; i < to; ++i) {
                    Vector3d c = boxes[i].Center;
                    codes[i] = spread(quantize((c.x - lo.x) * s)) << 2 | spread(quantize((c.y - lo.y) * s)) << 1 | spread(quantize((c.z - lo.z) * s));
                }
            };
            if (n >= ParallelBuildFrom)
                gParallel.ForRange(blocks(n), (b) => encode(b * BlockSize, Math.Min(n, (b + 1) * BlockSize)));    // (per box)
            else
                encode(0, n);
            sort_codes(codes, n);
            int distinct = 1;
            for (int k = 1; k < n; ++k)
                if (codes[k] != codes[k - 1]) distinct++;
            if (4 * distinct < n) {
                for (int i = 0; i < n; ++i)
                    order[i] = i;
                var rx = ranks(n, 0);
                var ry = ranks(n, 1);
                var rz = ranks(n, 2);
                for (int i = 0; i < n; ++i)
                    codes[i] = spread(rx[i]) << 2 | spread(ry[i]) << 1 | spread(rz[i]);
                sort_codes(codes, n);
            }
            sortedCodes = codes;
            permute_for_tests(n);
        }

        static long highest_bit(long x)
        {
            long b = 1;
            while ((x >>= 1) != 0) b <<= 1;
            return b;
        }

        // sort order (and codes) by code; equal codes by box index, the same order on every runtime (only the
        // results' order could depend on it, across net48 and net10, not the results; the runs are short)
        void sort_codes(long[] codes, int n)
        {
            if (n >= ParallelBuildFrom) {
                sort_codes_parallel(codes, n);
                return;
            }
            Array.Sort(codes, order);
            fix_ties(codes, 0, n);
        }

        // the runs of equal codes in [from, to) by box index
        void fix_ties(long[] codes, int from, int to)
        {
            for (int s0 = from, s1; s0 < to; s0 = s1) {
                for (s1 = s0 + 1; s1 < to && codes[s1] == codes[s0]; ++s1) { }
                if (s1 - s0 > 1)
                    Array.Sort(order, s0, s1 - s0);
            }
        }

        // the same order by (code, box index), a total order: SortRuns runs of equal length sorted apart, then merged
        // pairwise (the result does not depend on the schedule, nor on how the ranges are cut)
        const int SortRuns = 8;
        void sort_codes_parallel(long[] codes, int n)
        {
            int len = (n + SortRuns - 1) / SortRuns;
            gParallel.ForRange(SortRuns, (r) => {
                int from = Math.Min(n, r * len), to = Math.Min(n, from + len);
                Array.Sort(codes, order, from, to - from);
                fix_ties(codes, from, to);
            });
            long[] sc = codes, dc = new long[n];
            int[] so = order, dord = new int[n];
            for (long w = len; w < n; w *= 2) {
                int width = (int)w;
                long pairs = (n + 2L * width - 1) / (2L * width);
                long[] fromC = sc, toC = dc;
                int[] fromO = so, toO = dord;
                gParallel.ForRange((int)pairs, (pi) => {
                    long lo = pi * 2L * width, mid = Math.Min(n, lo + width), hi = Math.Min(n, lo + 2L * width);
                    merge_runs(fromC, fromO, toC, toO, (int)lo, (int)mid, (int)hi);
                });
                long[] tc = sc; sc = dc; dc = tc;
                int[] to2 = so; so = dord; dord = to2;
            }
            if (sc != codes) {
                Array.Copy(sc, codes, n);
                Array.Copy(so, order, n);
            }
        }

        // (internal for DeterminismStage1ObligationTests.MergeRuns_EqualCodes_GoByBoxIndex: the sort calls it with runs of ascending index ranges,
        // where the index tie-break never decides; it is what makes the merge a total order on any two runs)
        internal static void merge_runs(long[] c, int[] o, long[] dc, int[] dord, int lo, int mid, int hi)
        {
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                if (c[j] < c[i] || (c[j] == c[i] && o[j] < o[i])) { dc[k] = c[j]; dord[k++] = o[j++]; }
                else { dc[k] = c[i]; dord[k++] = o[i++]; }
            }
            while (i < mid) { dc[k] = c[i]; dord[k++] = o[i++]; }
            while (j < hi) { dc[k] = c[j]; dord[k++] = o[j++]; }
        }

        // a coordinate scaled to the grid; not finite (NaN, an infinite extent): the low end
        static uint quantize(double t)
        {
            return (t >= 0) ? (t < 2097151 ? (uint)t : 2097151u) : 0u;
        }

        // tests (PermutationSeedForTests): a random order, to show that the results do not depend on it
        void permute_for_tests(int n)
        {
            int seed = PermutationSeedForTests;
            if (seed == 0)
                return;
            var rand = new Random(seed);
            for (int i = n - 1; i > 0; --i) {
                int k = rand.Next(i + 1);
                int t = order[i]; order[i] = order[k]; order[k] = t;
            }
            System.Threading.Interlocked.Increment(ref PermutedTrees);      // (trees of several meshes are built in parallel)
        }

        // per box, the rank of its centre's coordinate on the axis among all centres, scaled to 0 .. 2^21 - 1
        uint[] ranks(int n, int axis)
        {
            var c = new double[n];
            var idx = new int[n];
            for (int i = 0; i < n; ++i) {
                c[i] = boxes[i].Center[axis];
                idx[i] = i;
            }
            // (the order among equal values does not matter: they get one rank)
            Array.Sort(c, idx);
            var rank = new uint[n];
            int first = 0;
            for (int k = 0; k < n; ++k) {
                if (k > 0 && c[k].CompareTo(c[k - 1]) != 0)
                    first = k;
                rank[idx[k]] = (uint)((long)first * 2097151 / Math.Max(1, n - 1));
            }
            return rank;
        }

        // tests only: if not 0, the boxes are put in a random order of this seed after sorting (process-wide: the trees
        // are built on worker threads; tests that set it run alone, see BoxTreeMortonTests)
        internal static volatile int PermutationSeedForTests;
        // tests: trees built in a random order (PermutationSeedForTests), to show the hook ran
        internal static long PermutedTrees;

        // the 21 bits of v at every third bit position
        static long spread(uint v)
        {
            ulong x = v & 0x1fffff;
            x = (x | x << 32) & 0x1f00000000ffffUL;
            x = (x | x << 16) & 0x1f0000ff0000ffUL;
            x = (x | x << 8) & 0x100f00f00f00f00fUL;
            x = (x | x << 4) & 0x10c30c30c30c30c3UL;
            x = (x | x << 2) & 0x1249249249249249UL;
            return (long)x;
        }
        // Stryker restore all

        // partial sort of order[lo..hi] by keys so that position k holds its element and the halves are split
        // there (Hoare quickselect)
        [MethodImpl(JitHints.Optimize)]
        void select(int lo, int hi, int k)
        {
            while (lo < hi) {
                double pivot = keys[(lo + hi) >> 1];
                int i = lo, j = hi;
                while (i <= j) {
                    while (keys[i] < pivot) i++;
                    while (keys[j] > pivot) j--;
                    if (i <= j) {
                        double tk = keys[i]; keys[i] = keys[j]; keys[j] = tk;
                        int to = order[i]; order[i] = order[j]; order[j] = to;
                        i++; j--;
                    }
                }
                if (k <= j) hi = j;
                else if (k >= i) lo = i;
                else return;
            }
        }

        // the closed boxes b[6 i ..] and the query (min x, y, z, max x, y, z) overlap
        [MethodImpl(JitHints.Optimize)]
        static bool overlaps(double[] b, int i, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            int o = 6 * i;
            return !(b[o + 3] < x0 || b[o] > x1 || b[o + 4] < y0 || b[o + 1] > y1 || b[o + 5] < z0 || b[o + 2] > z1);
        }

        [ThreadStatic] static int[] queryStack;

        // the closed boxes of nodes a and b overlap
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool nodes_overlap(int a, int b)
        {
            int o = 6 * b;
            return overlaps(nodeBox, a, nodeBox[o], nodeBox[o + 1], nodeBox[o + 2], nodeBox[o + 3], nodeBox[o + 4], nodeBox[o + 5]);
        }

        /// <summary>
        /// The work items of SelfPairs: node pairs (a, a) for the pairs within node a, (a, b) for the pairs between
        /// nodes a and b. Together they give every pair of different overlapping boxes exactly once. Split breadth
        /// first until there are at least minTasks (fewer for small trees); the list is the same for the same tree.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public List<Index2i> SelfPairTasks(int minTasks)
        {
            var tasks = new List<Index2i>();
            if (nodeCount == 0)
                return tasks;
            tasks.Add(new Index2i(0, 0));
            for (bool split = true; split && tasks.Count < minTasks; ) {
                split = false;
                var next = new List<Index2i>(3 * tasks.Count);
                foreach (Index2i t in tasks) {
                    int a = t.a, b = t.b;
                    if (a == b) {
                        if (nodeLeft[a] < 0) { next.Add(t); continue; }
                        int l = nodeLeft[a], r = nodeRight[a];
                        next.Add(new Index2i(l, l)); next.Add(new Index2i(l, r)); next.Add(new Index2i(r, r));
                        split = true;
                    } else if (nodes_overlap(a, b)) {
                        if (nodeLeft[a] < 0 && nodeLeft[b] < 0) { next.Add(t); continue; }
                        if (split_first(a, b)) { next.Add(new Index2i(nodeLeft[a], b)); next.Add(new Index2i(nodeRight[a], b)); }
                        else { next.Add(new Index2i(a, nodeLeft[b])); next.Add(new Index2i(a, nodeRight[b])); }
                        split = true;
                    }
                }
                tasks = next;
            }
            return tasks;
        }

        // of the two nodes (not both leaves), split a (else b): the larger one that is not a leaf
        bool split_first(int a, int b)
        {
            return nodeLeft[a] >= 0 && (nodeLeft[b] < 0 || nodeSize[a] >= nodeSize[b]);
        }

        /// <summary>
        /// the pairs (i, j) of different boxes that overlap (closed, as Query), of the work item t of SelfPairTasks,
        /// appended to result as i, j; in an order that depends only on the tree
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public void SelfPairs(Index2i t, List<Index2i> result)
        {
            var collector = new ListCollector { Result = result };
            SelfPairs(t, ref collector);
        }

        /// <summary>
        /// SelfPairs, handing each pair (i, j) to visit instead of collecting it (no list of all overlapping pairs of a
        /// work item); the order is the same. visit returns false to stop the work item.
        /// </summary>
        public void SelfPairs(Index2i t, Func<int, int, bool> visit)
        {
            var visitor = new FuncVisitor { F = visit };
            SelfPairs(t, ref visitor);
        }

        /// <summary> receives the pairs of SelfPairs; Visit returns false to stop </summary>
        internal interface IPairVisitor
        {
            bool Visit(int i, int j);
        }

        struct ListCollector : IPairVisitor
        {
            public List<Index2i> Result;
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool Visit(int i, int j) { Result.Add(new Index2i(i, j)); return true; }
        }

        struct FuncVisitor : IPairVisitor
        {
            public Func<int, int, bool> F;
            public bool Visit(int i, int j) { return F(i, j); }
        }

        // (one traversal for both: a generic method over a struct visitor is specialised by the JIT, so the list version
        // calls its collector directly, with no delegate)
        [MethodImpl(JitHints.Optimize)]
        void SelfPairs<TVisitor>(Index2i t, ref TVisitor visitor) where TVisitor : struct, IPairVisitor
        {
            var stack = new List<Index2i> { t };
            while (stack.Count > 0) {
                Index2i top = stack[stack.Count - 1];
                stack.RemoveAt(stack.Count - 1);
                int a = top.a, b = top.b;
                if (a == b) {
                    if (nodeLeft[a] < 0) {
                        for (int i = nodeStart[a], e = nodeStart[a] + nodeSize[a]; i < e; ++i)
                            for (int j = i + 1; j < e; ++j)
                                if (leaves_overlap(i, j) && visitor.Visit(order[i], order[j]) == false)
                                    return;
                    } else {
                        int l = nodeLeft[a], r = nodeRight[a];
                        stack.Add(new Index2i(r, r)); stack.Add(new Index2i(l, r)); stack.Add(new Index2i(l, l));
                    }
                    continue;
                }
                if (nodes_overlap(a, b) == false)
                    continue;
                if (nodeLeft[a] < 0 && nodeLeft[b] < 0) {
                    for (int i = nodeStart[a], ei = nodeStart[a] + nodeSize[a]; i < ei; ++i)
                        for (int j = nodeStart[b], ej = nodeStart[b] + nodeSize[b]; j < ej; ++j)
                            if (leaves_overlap(i, j) && visitor.Visit(order[i], order[j]) == false)
                                return;
                } else if (split_first(a, b)) {
                    stack.Add(new Index2i(nodeRight[a], b)); stack.Add(new Index2i(nodeLeft[a], b));
                } else {
                    stack.Add(new Index2i(a, nodeRight[b])); stack.Add(new Index2i(a, nodeLeft[b]));
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool leaves_overlap(int i, int j)
        {
            int o = 6 * j;
            return overlaps(leafBox, i, leafBox[o], leafBox[o + 1], leafBox[o + 2], leafBox[o + 3], leafBox[o + 4], leafBox[o + 5]);
        }

        /// <summary> whether some box overlaps the closed query box (Query, stopping at the first one) </summary>
        [MethodImpl(JitHints.Optimize)]
        public bool Any(AxisAlignedBox3d query)
        {
            if (nodeCount == 0)
                return false;
            double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
            int[] stack = queryStack ?? (queryStack = new int[256]);
            int top = 0;
            stack[top++] = 0;
            while (top > 0) {
                int node = stack[--top];
                if (overlaps(nodeBox, node, x0, y0, z0, x1, y1, z1) == false)
                    continue;
                if (nodeLeft[node] < 0) {
                    for (int i = nodeStart[node], e = nodeStart[node] + nodeSize[node]; i < e; ++i)
                        if (overlaps(leafBox, i, x0, y0, z0, x1, y1, z1))
                            return true;
                } else {
                    stack[top++] = nodeLeft[node];
                    stack[top++] = nodeRight[node];
                }
            }
            return false;
        }

        /// <summary> call f for every box that overlaps the closed query box </summary>
        [MethodImpl(JitHints.Optimize)]
        public void Query(AxisAlignedBox3d query, Action<int> f)
        {
            // (the boxes are collected first, then f is called: f may query this or another tree; the lists are reused
            // per thread and nesting depth, so a query allocates nothing once its list has grown)
            List<int>[] pool = queryLists ?? (queryLists = new List<int>[8]);
            int depth = queryDepth;
            List<int> result = depth < pool.Length ? (pool[depth] ?? (pool[depth] = new List<int>())) : new List<int>();
            result.Clear();
            queryDepth = depth + 1;
            try {
                Query(query, result);
                foreach (int k in result)
                    f(k);
            } finally {
                queryDepth = depth;
                // (a list that grew very large is not kept)
                if (depth < pool.Length && result.Capacity > MaxPooledQueryList)
                    pool[depth] = null;
            }
        }
        [ThreadStatic] static List<int>[] queryLists;
        [ThreadStatic] static int queryDepth;
        const int MaxPooledQueryList = 1 << 16;

        /// <summary>
        /// the boxes that overlap the closed query box, appended to result (in the same order as Query calls f);
        /// thread-safe for different result lists
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public void Query(AxisAlignedBox3d query, List<int> result)
        {
            if (nodeCount == 0)
                return;
            double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
            // (at most depth + 1 entries; the depth is below log(n / 4) / log(8 / 7) + 1: every split leaves an eighth on a side)
            int[] stack = queryStack ?? (queryStack = new int[256]);
            int top = 0;
            stack[top++] = 0;
            while (top > 0) {
                int node = stack[--top];
                if (overlaps(nodeBox, node, x0, y0, z0, x1, y1, z1) == false)
                    continue;
                if (nodeLeft[node] < 0) {
                    for (int i = nodeStart[node], e = nodeStart[node] + nodeSize[node]; i < e; ++i)
                        if (overlaps(leafBox, i, x0, y0, z0, x1, y1, z1))
                            result.Add(order[i]);
                } else {
                    stack[top++] = nodeLeft[node];
                    stack[top++] = nodeRight[node];
                }
            }
        }

        internal interface IHitVisitor
        {
            bool Visit(int index);
        }

        struct HitListCollector : IHitVisitor
        {
            public List<int> Result;
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool Visit(int index) { Result.Add(index); return true; }
        }

        struct HitFuncVisitor : IHitVisitor
        {
            public Func<int, bool> F;
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool Visit(int index) { return F(index); }
        }

        /// <summary>
        /// Like Query(query, result), skipping any internal node or leaf box proved disjoint from the query triangle
        /// by TriangleSeparatingAxes.BoxApart(axes, axesOffset, ...). Preserves traversal order and thread safety.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void QueryAgainstAxes(AxisAlignedBox3d query, double[] axes, int axesOffset, List<int> result)
        {
            var collector = new HitListCollector { Result = result };
            query_against_axes(query, axes, axesOffset, ref collector);
        }

        /// <summary>
        /// Streaming overload of QueryAgainstAxes: invokes visit(boxIndex) per hit and stops early if visit returns false.
        /// Caller contract: visit must not re-enter any TriangleBoxTree query on the same thread (queryStack is held live).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void QueryAgainstAxes(AxisAlignedBox3d query, double[] axes, int axesOffset, Func<int, bool> visit)
        {
            var visitor = new HitFuncVisitor { F = visit };
            query_against_axes(query, axes, axesOffset, ref visitor);
        }

        [MethodImpl(JitHints.Optimize)]
        void query_against_axes<TVisitor>(AxisAlignedBox3d query, double[] axes, int axesOffset, ref TVisitor visitor) where TVisitor : struct, IHitVisitor
        {
            if (nodeCount == 0)
                return;
            double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
            int[] stack = queryStack ?? (queryStack = new int[256]);
            int top = 0;
            stack[top++] = 0;
            while (top > 0) {
                int node = stack[--top];
                if (overlaps(nodeBox, node, x0, y0, z0, x1, y1, z1) == false)
                    continue;
                if (TriangleSeparatingAxes.BoxApart(axes, axesOffset, nodeBox, 6 * node))
                    continue;
                if (nodeLeft[node] < 0) {
                    for (int i = nodeStart[node], e = nodeStart[node] + nodeSize[node]; i < e; ++i)
                        if (overlaps(leafBox, i, x0, y0, z0, x1, y1, z1)
                            && TriangleSeparatingAxes.BoxApart(axes, axesOffset, leafBox, 6 * i) == false
                            && visitor.Visit(order[i]) == false)
                            return;
                } else {
                    stack[top++] = nodeLeft[node];
                    stack[top++] = nodeRight[node];
                }
            }
        }

        /// <summary>
        /// Updates leaf boxes in place from <paramref name="newBoxes"/> (indexed by the original box indices) and
        /// refits every internal node box bottom-up while keeping the tree topology intact. Safe for both serial
        /// and parallel-built trees; empty boxes (+inf..-inf) stay empty and are skipped by overlap tests.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void Refit(List<AxisAlignedBox3d> newBoxes)
        {
            int n = order.Length;
            for (int i = 0; i < n; ++i)
                put(leafBox, i, newBoxes[order[i]]);
            if (nodeCount > 0)
                refit_node(0);
        }

        [MethodImpl(JitHints.Optimize)]
        void refit_node(int node)
        {
            int left = nodeLeft[node];
            int o = 6 * node;
            if (left < 0) {
                double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
                double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
                for (int i = nodeStart[node], e = nodeStart[node] + nodeSize[node]; i < e; ++i) {
                    int lo = 6 * i;
                    double lx0 = leafBox[lo], ly0 = leafBox[lo + 1], lz0 = leafBox[lo + 2];
                    double lx1 = leafBox[lo + 3], ly1 = leafBox[lo + 4], lz1 = leafBox[lo + 5];
                    if (lx0 < x0) x0 = lx0; if (ly0 < y0) y0 = ly0; if (lz0 < z0) z0 = lz0;
                    if (lx1 > x1) x1 = lx1; if (ly1 > y1) y1 = ly1; if (lz1 > z1) z1 = lz1;
                }
                nodeBox[o] = x0; nodeBox[o + 1] = y0; nodeBox[o + 2] = z0;
                nodeBox[o + 3] = x1; nodeBox[o + 4] = y1; nodeBox[o + 5] = z1;
                return;
            }
            int right = nodeRight[node];
            refit_node(left);
            refit_node(right);
            int l = 6 * left, r = 6 * right;
            double ax0 = nodeBox[l], ay0 = nodeBox[l + 1], az0 = nodeBox[l + 2];
            double ax1 = nodeBox[l + 3], ay1 = nodeBox[l + 4], az1 = nodeBox[l + 5];
            double bx0 = nodeBox[r], by0 = nodeBox[r + 1], bz0 = nodeBox[r + 2];
            double bx1 = nodeBox[r + 3], by1 = nodeBox[r + 4], bz1 = nodeBox[r + 5];
            nodeBox[o] = ax0 < bx0 ? ax0 : bx0;
            nodeBox[o + 1] = ay0 < by0 ? ay0 : by0;
            nodeBox[o + 2] = az0 < bz0 ? az0 : bz0;
            nodeBox[o + 3] = ax1 > bx1 ? ax1 : bx1;
            nodeBox[o + 4] = ay1 > by1 ? ay1 : by1;
            nodeBox[o + 5] = az1 > bz1 ? az1 : bz1;
        }
    }
}
