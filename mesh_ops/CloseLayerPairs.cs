// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// The self-join of a TriangleBoxTree for meshes with many layers close together (#4050). The box of a tilted triangle is as thick
    /// as the triangle is long, so in a stack of thin layers it overlaps the boxes of all layers around it, and
    /// TriangleBoxTree.SelfPairs gives layers^2 pairs of which none touches. The triangles of one leaf are neighbours and lie
    /// in a thin slab. This join has the corners of the triangles and leaves out the pairs of two leaves, of a triangle and a
    /// leaf, and of two triangles that are apart along a normal.
    ///
    /// Soundness. SelfPairs gives a subset of the pairs of TriangleBoxTree.SelfPairs, each once, and a pair is missing only if the two
    /// triangles have no common point. The interval of a set of points on an axis is that of TriangleSeparatingAxes.Interval: the
    /// least and the largest computed projection, widened by Gamma times the largest magnitude, plus Tiny. Steps 1 to 6 of its class
    /// comment bound the error of each projection by the margin of its own magnitude, and so by that of the largest one; the number of points
    /// is not used. So if two intervals are apart, the exact projections of the two sets are strictly apart, and so are those of
    /// their convex hulls, which contain the triangles. Any vector is a valid axis: how a normal was computed needs no error
    /// bound. A value that is not finite makes an end of an interval infinite on its own side or NaN, and the comparison
    /// says "not apart".
    /// </summary>
    internal sealed class CloseLayerPairs
    {
        // below this the plain join is fast anyway
        internal const int MinTriangles = 2048;
        // the triangles whose overlapping boxes are counted, and the mean number from which this join is used (closed meshes of
        // round triangles have about 12)
        const int Sample = 256;
        internal const int OverlapsFrom = 96;
        const int Block = 4096;

        // tests: off, and always on (also for small meshes); thread-local, so parallel test classes do not interfere
        [ThreadStatic] internal static bool DisableOnThisThread;
        [ThreadStatic] internal static bool ForceOnThisThread;
        // tests: how often this join was used on this thread
        [ThreadStatic] internal static long Activations;

        /// <summary>
        /// The work items for SelfPairs. Many: the layers of one place can fall into one item (with the 256 of the plain join the largest item
        /// took as long as a third of all).
        /// </summary>
        public readonly List<Index2i> Tasks;

        // the nodes of the tree (a leaf: Left = -1), their boxes, and the triangles in the order of its leaves
        readonly int[] start, size, left, right, order;
        readonly double[] nodeBox, triBox;
        // the corners of the triangles in that order (9 each)
        readonly double[] corners;
        // an axis (x, y, z) and the interval of the own points on it: per triangle its normal, per leaf the sum of the normals
        readonly double[] triAxis, leafAxis;

        /// <summary>
        /// the join, or null where the one of the tree should be used: few triangles, or few overlapping boxes in a sample.
        /// boxes are the ones the tree was built from (in any frame), getTri gives the corners by the index of the box.
        /// </summary>
        internal static CloseLayerPairs TryBuild(TriangleBoxTree tree, IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri)
        {
            int n = boxes.Count;
            // (above this the corners don't fit into one array)
            if (DisableOnThisThread || n < 2 || n > int.MaxValue / 16 / 9)
                return null;
            if (ForceOnThisThread == false && (n < MinTriangles || many_overlaps(tree, boxes) == false))
                return null;
            Activations++;
            return new CloseLayerPairs(tree, boxes, getTri);
        }

        /// <summary> TryBuild for the normal triangles of a partition (boxes and getTri: those of all triangles, as given to it) </summary>
        internal static CloseLayerPairs TryBuild(OutlierBoxPartition part, IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri)
        {
            if (part.NormTree == null)
                return null;
            int[] normal = part.NormalIndices;
            var normalBoxes = new List<AxisAlignedBox3d>(normal.Length);
            foreach (int i in normal) normalBoxes.Add(boxes[i]);
            return TryBuild(part.NormTree, normalBoxes, (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => getTri(normal[idx], out v0, out v1, out v2));
        }

        static bool many_overlaps(TriangleBoxTree tree, IList<AxisAlignedBox3d> boxes)
        {
            long found = 0, enough = (long)Sample * OverlapsFrom;
            var hits = new List<int>();
            for (int s = 0; s < Sample && found < enough; ++s) {
                hits.Clear();
                tree.Query(boxes[(int)((long)s * boxes.Count / Sample)], hits);
                found += hits.Count;
            }
            return found >= enough;
        }

        [MethodImpl(JitHints.Optimize)]
        CloseLayerPairs(TriangleBoxTree tree, IList<AxisAlignedBox3d> boxes, OutlierBoxPartition.GetTriangleDelegate getTri)
        {
            Tasks = tree.SelfPairTasks(4096);
            int n = boxes.Count, nodes = tree.NodeCount;
            order = tree.OrderCopy();
            start = new int[nodes]; size = new int[nodes]; left = new int[nodes]; right = new int[nodes];
            nodeBox = new double[6 * nodes]; leafAxis = new double[5 * nodes];
            triBox = new double[6 * n]; triAxis = new double[5 * n]; corners = new double[9 * n];
            gParallel.ForRange((n + Block - 1) / Block, (b) => {
                for (int i = b * Block, e = Math.Min(n, (b + 1) * Block); i < e; ++i)
                    set_triangle(i, boxes[order[i]], getTri);
            });
            for (int a = 0; a < nodes; ++a)
                tree.GetNode(a, out start[a], out size[a], out left[a], out right[a]);
            gParallel.ForRange((nodes + Block - 1) / Block, (b) => {
                for (int a = b * Block, e = Math.Min(nodes, (b + 1) * Block); a < e; ++a)
                    if (left[a] < 0)
                        set_leaf(a);
            });
            // (a node comes before its children)
            for (int a = nodes - 1; a >= 0; --a)
                if (left[a] >= 0) {
                    Array.Copy(nodeBox, 6 * left[a], nodeBox, 6 * a, 6);
                    contain(6 * a, nodeBox, 6 * right[a]);
                }
        }

        void set_triangle(int i, AxisAlignedBox3d box, OutlierBoxPartition.GetTriangleDelegate getTri)
        {
            Vector3d v0, v1, v2;
            getTri(order[i], out v0, out v1, out v2);
            put(triBox, 6 * i, box.Min); put(triBox, 6 * i + 3, box.Max);
            put(corners, 9 * i, v0); put(corners, 9 * i + 3, v1); put(corners, 9 * i + 6, v2);
            put(triAxis, 5 * i, (v1 - v0).Cross(v2 - v0));
            set_interval(triAxis, 5 * i, i, 1);
        }

        void set_leaf(int a)
        {
            int first = start[a];
            Array.Copy(triBox, 6 * first, nodeBox, 6 * a, 6);
            Vector3d sum = Vector3d.Zero;
            for (int i = first; i < first + size[a]; ++i) {
                contain(6 * a, triBox, 6 * i);
                sum += new Vector3d(triAxis[5 * i], triAxis[5 * i + 1], triAxis[5 * i + 2]);
            }
            put(leafAxis, 5 * a, sum);
            set_interval(leafAxis, 5 * a, first, size[a]);
        }

        static void put(double[] data, int o, Vector3d v) { data[o] = v.x; data[o + 1] = v.y; data[o + 2] = v.z; }

        // extends the box of nodeBox at o by the box of b at p
        void contain(int o, double[] b, int p)
        {
            for (int k = 0; k < 3; ++k) {
                nodeBox[o + k] = Math.Min(nodeBox[o + k], b[p + k]);
                nodeBox[o + 3 + k] = Math.Max(nodeBox[o + 3 + k], b[p + 3 + k]);
            }
        }

        void set_interval(double[] axes, int o, int first, int count)
        {
            double lo, hi;
            interval(axes[o], axes[o + 1], axes[o + 2], first, count, out lo, out hi);
            axes[o + 3] = lo; axes[o + 4] = hi;
        }

        // TriangleSeparatingAxes.Interval for the corners of the triangles first .. first + count - 1 (in the order of the leaves)
        [MethodImpl(JitHints.Optimize)]
        void interval(double ax, double ay, double az, int first, int count, out double lo, out double hi)
        {
            double pmin = double.PositiveInfinity, pmax = double.NegativeInfinity, smax = 0;
            double[] p = corners;
            for (int c = 9 * first, e = c + 9 * count; c < e; c += 3) {
                double x = ax * p[c], y = ay * p[c + 1], z = az * p[c + 2];
                double t = (x + y) + z, s = (Math.Abs(x) + Math.Abs(y)) + Math.Abs(z);
                if (t < pmin) pmin = t;
                if (t > pmax) pmax = t;
                smax = Math.Max(smax, s);       // (NaN if a magnitude is NaN)
            }
            double m = TriangleSeparatingAxes.Gamma * smax + TriangleSeparatingAxes.Tiny;
            lo = pmin - m;
            hi = pmax + m;
        }

        // the triangles first .. first + count - 1 are apart from the owner of the axis at o, along that axis
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool apart(double[] axes, int o, int first, int count)
        {
            double lo, hi;
            interval(axes[o], axes[o + 1], axes[o + 2], first, count, out lo, out hi);
            return lo > axes[o + 4] || axes[o + 3] > hi;
        }

        // (as TriangleBoxTree.overlaps: a NaN is not apart. The box of a node has a NaN if one of its triangles has, and the others must not be left out for that)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool overlap(double[] a, int i, int j)
        {
            return !(a[i] > a[j + 3] || a[j] > a[i + 3] || a[i + 1] > a[j + 4] || a[j + 1] > a[i + 4] || a[i + 2] > a[j + 5] || a[j + 2] > a[i + 5]);
        }

        /// <summary>
        /// The pairs of a work item of Tasks, as TriangleBoxTree.SelfPairs, without those proved to have no common point; in an order that
        /// depends only on the tree. visit returns false to stop the work item.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public void SelfPairs(Index2i task, Func<int, int, bool> visit)
        {
            var stack = new Stack<Index2i>();
            stack.Push(task);
            while (stack.Count > 0) {
                Index2i top = stack.Pop();
                int a = top.a, b = top.b;
                if (a == b) {
                    if (left[a] < 0) {
                        for (int i = start[a], e = start[a] + size[a]; i < e; ++i)
                            if (row(i, i + 1, e, visit) == false)
                                return;
                    } else {
                        stack.Push(new Index2i(right[a], right[a])); stack.Push(new Index2i(left[a], right[a])); stack.Push(new Index2i(left[a], left[a]));
                    }
                } else if (overlap(nodeBox, 6 * a, 6 * b) == false) {
                    continue;
                } else if (left[a] < 0 && left[b] < 0) {
                    if (apart(leafAxis, 5 * a, start[b], size[b]) || apart(leafAxis, 5 * b, start[a], size[a]))
                        continue;
                    for (int i = start[a], e = start[a] + size[a]; i < e; ++i)
                        if (apart(leafAxis, 5 * b, i, 1) == false && apart(triAxis, 5 * i, start[b], size[b]) == false
                            && row(i, start[b], start[b] + size[b], visit) == false)
                            return;
                } else if (left[a] >= 0 && (left[b] < 0 || size[a] >= size[b])) {
                    stack.Push(new Index2i(right[a], b)); stack.Push(new Index2i(left[a], b));
                } else {
                    stack.Push(new Index2i(a, right[b])); stack.Push(new Index2i(a, left[b]));
                }
            }
        }

        // triangle i against the triangles from .. to - 1; false: stopped
        [MethodImpl(JitHints.Optimize)]
        bool row(int i, int from, int to, Func<int, int, bool> visit)
        {
            for (int j = from; j < to; ++j)
                if (overlap(triBox, 6 * i, 6 * j) && apart(triAxis, 5 * i, j, 1) == false && apart(triAxis, 5 * j, i, 1) == false
                    && visit(order[i], order[j]) == false)
                    return false;
            return true;
        }
    }
}
