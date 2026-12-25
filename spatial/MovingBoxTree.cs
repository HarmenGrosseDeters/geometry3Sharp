// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// A box tree of linearly moving primitives (docs/internal/design/CCD.md 10.15). A primitive and a node have a box at t = 0
    /// and a box at t = 1. A point of the primitive at time t is (1 - t) p0 + t p1, so each of its coordinates lies between
    /// the same combination of the two boxes' bounds: the box interpolated to time t contains the primitive at time t. Two
    /// such boxes are apart on one side of an axis while a function that is linear in t is positive, so the times at which
    /// they can meet are one interval, found without dividing the step (as the linearly interpolated node bounds of
    /// motion-blur ray tracing). The tree's order only decides which boxes share a node.
    ///
    /// Layout (Stride doubles): min x y z and max x y z at t = 0, then the same at t = 1.
    /// </summary>
    internal sealed class MovingBoxTree
    {
        public const int Stride = 12;
        const int LeafSize = 8;
        readonly int[] order;               // the primitive at each leaf position
        readonly double[] leaf, node;       // the boxes by leaf position, and of the nodes (the root first)
        readonly int[] nodeStart, nodeSize, nodeLeft, nodeRight;
        int nodeCount;

        /// <summary> the tree of n primitives, boxes[Stride i ..] the two boxes of primitive i </summary>
        public MovingBoxTree(double[] boxes, int n, bool parallel)
        {
            // ordered by the mean of the two boxes (the box at t = 1/2)
            var mean = new double[checked(6 * n)];
            SubStepBoxTree.for_blocks(n, parallel, i => {
                for (int c = 0; c < 6; ++c)
                    mean[6 * i + c] = 0.5 * boxes[Stride * i + c] + 0.5 * boxes[Stride * i + 6 + c];
            });
            order = SubStepBoxTree.morton_order(mean, n);
            leaf = new double[checked(n * Stride)];
            SubStepBoxTree.for_blocks(n, parallel, pos => Array.Copy(boxes, Stride * order[pos], leaf, Stride * pos, Stride));
            // (halving leaves at least LeafSize / 2 primitives in every leaf but a root leaf)
            int cap = 2 * (n / (LeafSize / 2)) + 3;
            node = new double[checked(cap * Stride)];
            nodeStart = new int[cap]; nodeSize = new int[cap]; nodeLeft = new int[cap]; nodeRight = new int[cap];
            if (n > 0)
                build(0, n);
        }

        public int Count { get { return order.Length; } }
        public bool IsLeaf(int a) { return nodeLeft[a] < 0; }
        public int Size(int a) { return nodeSize[a]; }
        public int Left(int a) { return nodeLeft[a]; }
        public int Right(int a) { return nodeRight[a]; }
        /// <summary> the leaf positions of node a: Start(a) to Start(a) + Size(a) - 1 </summary>
        public int Start(int a) { return nodeStart[a]; }
        /// <summary> the primitive at a leaf position </summary>
        public int Primitive(int pos) { return order[pos]; }

        /// <summary> widens b to hold every primitive over the whole step </summary>
        public void StepBounds(ref AxisAlignedBox3d b)
        {
            if (nodeCount == 0) return;
            b.Contain(new Vector3d(node[0], node[1], node[2]));
            b.Contain(new Vector3d(node[3], node[4], node[5]));
            b.Contain(new Vector3d(node[6], node[7], node[8]));
            b.Contain(new Vector3d(node[9], node[10], node[11]));
        }

        int build(int start, int count)
        {
            int a = nodeCount++;
            nodeStart[a] = start; nodeSize[a] = count; nodeLeft[a] = nodeRight[a] = -1;
            int o = a * Stride;
            for (int c = 0; c < 3; ++c) {
                node[o + c] = node[o + 6 + c] = double.PositiveInfinity;
                node[o + 3 + c] = node[o + 9 + c] = double.NegativeInfinity;
            }
            if (count <= LeafSize) {
                for (int pos = start; pos < start + count; ++pos)
                    contain(o, leaf, pos * Stride);
                return a;
            }
            int l = nodeLeft[a] = build(start, count / 2);
            int r = nodeRight[a] = build(start + count / 2, count - count / 2);
            contain(o, node, l * Stride);
            contain(o, node, r * Stride);
            return a;
        }

        void contain(int o, double[] src, int so)
        {
            for (int c = 0; c < 3; ++c) {
                node[o + c] = Math.Min(node[o + c], src[so + c]);
                node[o + 3 + c] = Math.Max(node[o + 3 + c], src[so + 3 + c]);
                node[o + 6 + c] = Math.Min(node[o + 6 + c], src[so + 6 + c]);
                node[o + 9 + c] = Math.Max(node[o + 9 + c], src[so + 9 + c]);
            }
        }

        /// <summary>
        /// The padding for Meet that makes it safe for a distance (all lengths per coordinate, >= 0): boxes closer than
        /// distance at some time are not apart, for coordinates of magnitude up to m. Meet computes the gap of two bounds
        /// with two rounded subtractions, an error of at most 2^-53 (2 m + (2 m + pad)) (1 + 2^-53) (differences do not
        /// underflow); m 2^-44 covers the part in m 2^7 times, the factor 1 + 2^-48 the part in pad and the roundings here.
        /// </summary>
        public static double SafePad(double distance, double m)
        {
            return ExactInterval.Up((distance + m * (1.0 / (1L << 44))) * (1.0 + 1.0 / (1L << 48)));
        }

        /// <summary>
        /// False if the two moving boxes a[ao ..] and b[bo ..] are more than the padding's distance (SafePad) apart, on some axis, at
        /// every t in [0, tmax]. Else true, and before every time below first they are that far apart (0 &lt;= first &lt;= tmax).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public static bool Meet(double[] a, int ao, double[] b, int bo, double pad, double tmax, out double first)
        {
            double t0 = 0, t1 = tmax;
            for (int c = 0; c < 3; ++c) {
                // a above b, then b above a
                double g0 = a[ao + c] - b[bo + 3 + c] - pad, g1 = a[ao + 6 + c] - b[bo + 9 + c] - pad;
                if (g0 > 0) {
                    if (g1 > 0) { first = 0; return false; }
                    t0 = Math.Max(t0, crossing_below(g0, g1));
                } else if (g1 > 0)
                    t1 = min_or_first(t1, crossing_above(g0, g1));
                g0 = b[bo + c] - a[ao + 3 + c] - pad; g1 = b[bo + 6 + c] - a[ao + 9 + c] - pad;
                if (g0 > 0) {
                    if (g1 > 0) { first = 0; return false; }
                    t0 = Math.Max(t0, crossing_below(g0, g1));
                } else if (g1 > 0)
                    t1 = min_or_first(t1, crossing_above(g0, g1));
            }
            first = t0;
            return !(t0 > t1);
        }

        // y if it is below x, else x (also for a NaN y: with an infinite pad, no bound)
        static double min_or_first(double x, double y) { return y < x ? y : x; }

        // The zero g0 / (g0 - g1) of (1 - t) g0 + t g1 for g0 and g1 of different signs, rounded down and up: the difference
        // and the quotient are each off by at most a factor 1 +- 2^-53, 2^-50 covers both and the product. Below 2^-1000
        // the quotient may be subnormal, without a relative error bound.
        const double Smallest = 9.3326361850321888e-302;    // 2^-1000
        internal static double crossing_below(double g0, double g1)
        {
            double q = g0 / (g0 - g1);
            return q < Smallest ? 0 : q * (1.0 - 1.0 / (1L << 50));
        }
        internal static double crossing_above(double g0, double g1)
        {
            double q = g0 / (g0 - g1);
            return q < Smallest ? Smallest : q * (1.0 + 1.0 / (1L << 50));
        }

        /// <summary> Meet for node a of this tree and node b of another (or this) </summary>
        public bool NodesMeet(int a, MovingBoxTree other, int b, double pad, double tmax, out double first)
        {
            return Meet(node, a * Stride, other.node, b * Stride, pad, tmax, out first);
        }

        /// <summary> Meet for the primitives at leaf positions i of this tree and j of another (or this) </summary>
        public bool PrimitivesMeet(int i, MovingBoxTree other, int j, double pad, double tmax, out double first)
        {
            return Meet(leaf, i * Stride, other.leaf, j * Stride, pad, tmax, out first);
        }

        /// <summary> Meet for the primitive at leaf position i of this tree and node b of another (or this) </summary>
        public bool PrimitiveMeetsNode(int i, MovingBoxTree other, int b, double pad, double tmax, out double first)
        {
            return Meet(leaf, i * Stride, other.node, b * Stride, pad, tmax, out first);
        }

        /// <summary>
        /// The primitives' closed boxes over the whole step (both boxes together), each widened by half with outward rounding, overlap
        /// </summary>
        public bool StepBoxesMeet(int i, MovingBoxTree other, int j, double half)
        {
            double[] a = leaf, b = other.leaf;
            int ao = i * Stride, bo = j * Stride;
            for (int c = 0; c < 3; ++c) {
                double alo = Math.Min(a[ao + c], a[ao + 6 + c]), ahi = Math.Max(a[ao + 3 + c], a[ao + 9 + c]);
                double blo = Math.Min(b[bo + c], b[bo + 6 + c]), bhi = Math.Max(b[bo + 3 + c], b[bo + 9 + c]);
                if (half > 0) {
                    alo = ExactInterval.Down(alo - half); ahi = ExactInterval.Up(ahi + half);
                    blo = ExactInterval.Down(blo - half); bhi = ExactInterval.Up(bhi + half);
                }
                if (alo > bhi || blo > ahi)
                    return false;
            }
            return true;
        }

        /// <summary> the closed boxes at t = 0 of a node here and one of another tree overlap (exactly) </summary>
        public bool NodesOverlapAtStart(int a, MovingBoxTree other, int b) { return overlap_at_start(node, a * Stride, other.node, b * Stride); }

        static bool overlap_at_start(double[] a, int ao, double[] b, int bo)
        {
            return a[ao] <= b[bo + 3] && b[bo] <= a[ao + 3] && a[ao + 1] <= b[bo + 4] && b[bo + 1] <= a[ao + 4]
                   && a[ao + 2] <= b[bo + 5] && b[bo + 2] <= a[ao + 5];
        }

        /// <summary> true if a pair of nodes (a here, b in other) is split at a, else at b (the larger one, never a leaf unless both are) </summary>
        public bool SplitsFirst(int a, MovingBoxTree other, int b)
        {
            return nodeLeft[a] >= 0 && (other.nodeLeft[b] < 0 || nodeSize[a] >= other.nodeSize[b]);
        }

        /// <summary>
        /// The leaf positions (i here, j in other) of all primitives whose closed boxes at t = 0 overlap, by job: jobs is the
        /// number of jobs, and run(job, found) calls found for each pair of one of them. The jobs depend only on the trees.
        /// </summary>
        public Action<int, Action<int, int>> StartOverlaps(MovingBoxTree other, int minJobs, out int jobs)
        {
            var tasks = new List<Index2i>();
            if (nodeCount > 0 && other.nodeCount > 0 && NodesOverlapAtStart(0, other, 0))
                tasks.Add(new Index2i(0, 0));
            for (bool split = true; split && tasks.Count < minJobs;) {
                split = false;
                var next = new List<Index2i>(2 * tasks.Count);
                foreach (Index2i t in tasks) {
                    if (IsLeaf(t.a) && other.IsLeaf(t.b)) { next.Add(t); continue; }
                    split = true;
                    add_overlapping_children(t, other, next);
                }
                tasks = next;
            }
            jobs = tasks.Count;
            return (job, found) => {
                var stack = new List<Index2i> { tasks[job] };
                while (stack.Count > 0) {
                    Index2i t = stack[stack.Count - 1];
                    stack.RemoveAt(stack.Count - 1);
                    if (IsLeaf(t.a) && other.IsLeaf(t.b)) {
                        for (int i = nodeStart[t.a], ei = i + nodeSize[t.a]; i < ei; ++i)
                            if (overlap_at_start(leaf, i * Stride, other.node, t.b * Stride))
                                for (int j = other.nodeStart[t.b], ej = j + other.nodeSize[t.b]; j < ej; ++j)
                                    if (overlap_at_start(leaf, i * Stride, other.leaf, j * Stride))
                                        found(i, j);
                    } else
                        add_overlapping_children(t, other, stack);
                }
            };
        }

        void add_overlapping_children(Index2i t, MovingBoxTree other, List<Index2i> list)
        {
            bool first = SplitsFirst(t.a, other, t.b);
            for (int k = 0; k < 2; ++k) {
                int a = first ? (k == 0 ? nodeLeft[t.a] : nodeRight[t.a]) : t.a;
                int b = first ? t.b : (k == 0 ? other.nodeLeft[t.b] : other.nodeRight[t.b]);
                if (NodesOverlapAtStart(a, other, b))
                    list.Add(new Index2i(a, b));
            }
        }
    }
}
