using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    // Far pairs dismissed in the box query (#3736). In a solid full of long thin triangles that lie askew to the axes, an added triangle has thousands of
    // box neighbours that are apart from it (far_apart), and dismissing one took a list entry, two set lookups, the fetch of its corners and its four axes
    // computed anew: 70 % of the rounding. Here the corners and the axes of the unchanged triangles are kept in the order of the box tree, and the query
    // makes the test of far_apart itself.
    //
    // Nothing else changes. The test is the same function on the same numbers, so it dismisses the same triangles. Each is charged as the neighbour
    // it is, and at the same place in the order: before the next listed triangle, as the evaluation may end at any of them. A triangle that shares a corner
    // with the added one is never apart (TriangleSeparatingAxes), so none that the star filter would take is dismissed here.
    public partial class MeshRoundingRepair
    {
        // for tests: Apply on this thread lists every triangle; and dismisses in the query from the first one on, however few triangles a query finds
        [ThreadStatic] internal static bool NoFarQueriesOnThisThread;
        [ThreadStatic] internal static bool ForceFarQueriesOnThisThread;
        // the queries of the last Apply that dismissed far triangles themselves, and how many
        internal long FarQueries, FarQueryPairs;

        bool useFarQueries, forceFarQueries;
        // used where the queries of the edits found more triangles than this on average (else keeping the corners and axes costs more than it saves), and for
        // meshes up to so many triangles (232 bytes each)
        const int FarQueriesFrom = 64, FarQueriesMaxTriangles = 1 << 19;
        long nearQueries, nearFound;

        FarTree farTree, farDirtyTree;
        int[] farLeafOf = new int[0], farDirtyLeafOf = new int[0];
        // the triangles dismissed before each listed one, and in all: a counts all, b the ones that are not degenerate (FarPairs counts only those)
        readonly List<Index2i> dismissedBefore = new List<Index2i>();
        Index2i dismissed;
        // the added triangle of the query, and the places of the removed ones in the tree at hand
        Triangle3d farQueryT;
        readonly List<int> farRemoved = new List<int>();

        void reset_far_queries()
        {
            useFarQueries = useFarPairs && NoFarQueriesOnThisThread == false && ReverseHubQueriesOnThisThread == false;
            forceFarQueries = ForceFarQueriesOnThisThread;
            FarQueries = FarQueryPairs = nearQueries = nearFound = 0;
            farTree = farDirtyTree = null;
        }

        // near for the added triangle i (corners T). true: those of its neighbours that are apart from it are counted (dismissedBefore, dismissed) and not
        // listed (some may be); false: all are listed
        bool near_not_far(int i, Index3i t, ref Triangle3d T, List<int> result)
        {
            // (a triangle that the pass of the old partners has tested is not charged as a neighbour: those edits are few)
            bool use = useFarQueries && witnessTested.Count == 0
                && (forceFarQueries || (nearQueries >= 16 && nearFound > FarQueriesFrom * nearQueries && Mesh.TriangleCount <= FarQueriesMaxTriangles));
            nearQueries++;
            if (use == false) {
                near(box(t), result);
                nearFound += result.Count;
                return false;
            }
            if (farOf != i) {
                TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, farAxes, 0);
                farOf = i;
            }
            farQueryT = T;
            dismissedBefore.Clear();
            dismissed = Index2i.Zero;
            near_core(box(t), result, true);
            nearFound += result.Count + dismissed.a;
            FarQueries++;
            FarQueryPairs += dismissed.a;
            if (check)
                check_far_query(t, result);
            return true;
        }

        // the triangles dismissed up to here are neighbours, and pairs that are apart; counted: the ones that are in the sums already
        void count_dismissed(Index2i before, ref Index2i counted)
        {
            enumeratedNeighbours += before.a - counted.a;
            FarPairs += before.b - counted.b;
            counted = before;
        }

        // triangle t is no longer what the trees were built from
        void drop_from_far_trees(int t)
        {
            farTree?.Drop(t);
            farDirtyTree?.Drop(t);
        }

        // the corners and axes of the triangles tids for the tree of their boxes (called with no proposed position). skip: those changed since it was built
        [MethodImpl(JitHints.Optimize)]
        FarTree far_tree(TriangleBoxTree of, List<int> tids, HashSet<int> skip, ref int[] leafOf)
        {
            if (leafOf.Length < Mesh.MaxTriangleID)
                leafOf = new int[Mesh.MaxTriangleID + Mesh.MaxTriangleID / 4];
            var f = new FarTree(of, tids, leafOf);
            for (int i = 0; i < f.Tid.Length; ++i) {
                int t = f.Tid[i];
                if (skip.Contains(t) || Mesh.IsTriangle(t) == false)
                    continue;
                Index3i tv = Mesh.GetTriangle(t);
                Triangle3d T = triangle(tv);
                f.Set(i, box(tv), ref T, farAxesU, ExactTriangleIntersection.IsDegenerate(ref T) == false);
            }
            f.Finish();
            return f;
        }

        void query_far_tree(FarTree f, AxisAlignedBox3d query, List<int> result)
        {
            // (the removed triangles are no neighbours: they are listed, and the evaluation passes over them)
            farRemoved.Clear();
            foreach (int r in removed) {
                int i = f.LeafOf(r);
                if (i >= 0)
                    farRemoved.Add(i);
            }
            f.Mark(farRemoved, true);
            f.Query(query, farAxes, ref farQueryT, result, dismissedBefore, ref dismissed);
            f.Mark(farRemoved, false);
        }

        // (CheckOnThisThread) the listed triangles are those of near in the same order, and each one left out is apart, not removed, and counted before the
        // same listed triangle
        void check_far_query(Index3i t, List<int> result)
        {
            var all = new List<int>();
            near_core(box(t), all);
            var gone = new HashSet<int>(removed);
            var axes = new double[TriangleSeparatingAxes.Stride];
            int k = 0;
            var n = Index2i.Zero;
            foreach (int x in all) {
                if (k < result.Count && result[k] == x) {
                    if (dismissedBefore[k] != n)
                        throw new InvalidOperationException("MeshRoundingRepair check: a far triangle is counted at another place");
                    ++k;
                    continue;
                }
                Triangle3d U = triangle(Mesh.GetTriangle(x));
                TriangleSeparatingAxes.Compute(U.V0, U.V1, U.V2, axes, 0);
                if (gone.Contains(x) || (TriangleSeparatingAxes.Apart(farAxes, 0, U.V0, U.V1, U.V2) == false
                    && TriangleSeparatingAxes.Apart(axes, 0, farQueryT.V0, farQueryT.V1, farQueryT.V2) == false))
                    throw new InvalidOperationException("MeshRoundingRepair check: a triangle left out of a query is not far");
                n.a++;
                if (ExactTriangleIntersection.IsDegenerate(ref U) == false)
                    n.b++;
            }
            if (k != result.Count || dismissed != n)
                throw new InvalidOperationException($"MeshRoundingRepair check: {result.Count} listed and {dismissed} dismissed, the full list gives {k} and {n}");
        }

        // a TriangleBoxTree with the corners and axes of its triangles beside the boxes
        internal sealed class FarTree
        {
            // the triangles in the order of the leaves
            public readonly int[] Tid;
            // 0: changed since the tree was built, 1: degenerate, 2: neither; Removed is added for a triangle that the edit at hand removes
            readonly byte[] state;
            const byte Removed = 4;
            // per triangle its box (6), its corners (9), and its normal with its own interval on it (5), as TriangleSeparatingAxes has them
            readonly double[] data;
            const int Stride = 20;
            readonly double[] nodeBox;
            readonly int[] start, size, left, right, leafOf;
            int[] stack = new int[64];
            readonly double[] other = new double[TriangleSeparatingAxes.Stride];

            public FarTree(TriangleBoxTree tree, List<int> tids, int[] leafOf)
            {
                Tid = tree.OrderCopy();
                int n = Tid.Length;
                this.leafOf = leafOf;
                for (int i = 0; i < n; ++i) {
                    Tid[i] = tids[Tid[i]];
                    leafOf[Tid[i]] = i;
                }
                state = new byte[n];
                data = new double[Stride * n];
                int m = tree.NodeCount;
                start = new int[m]; size = new int[m]; left = new int[m]; right = new int[m];
                nodeBox = new double[6 * m];
                for (int k = 0; k < m; ++k)
                    tree.GetNode(k, out start[k], out size[k], out left[k], out right[k]);
            }

            // the place of triangle t in the order of the leaves, -1 if it is not in the tree
            public int LeafOf(int t)
            {
                int i = t < leafOf.Length ? leafOf[t] : -1;
                return i >= 0 && i < Tid.Length && Tid[i] == t ? i : -1;
            }

            public void Set(int i, AxisAlignedBox3d b, ref Triangle3d T, double[] axes, bool sound)
            {
                state[i] = (byte)(sound ? 2 : 1);
                int o = Stride * i;
                put(data, o, b.Min); put(data, o + 3, b.Max);
                put(data, o + 6, T.V0); put(data, o + 9, T.V1); put(data, o + 12, T.V2);
                TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, axes, 0);
                data[o + 15] = axes[0]; data[o + 16] = axes[1]; data[o + 17] = axes[2];
                data[o + 18] = axes[12]; data[o + 19] = axes[13];
            }

            static void put(double[] a, int o, Vector3d v) { a[o] = v.x; a[o + 1] = v.y; a[o + 2] = v.z; }

            // the boxes of the nodes (a node comes before its children)
            [MethodImpl(JitHints.Optimize)]
            public void Finish()
            {
                for (int k = start.Length - 1; k >= 0; --k) {
                    double x0 = double.PositiveInfinity, y0 = x0, z0 = x0, x1 = -x0, y1 = -x0, z1 = -x0;
                    bool leaf = left[k] < 0;
                    double[] from = leaf ? data : nodeBox;
                    for (int j = 0, e = leaf ? size[k] : 2; j < e; ++j) {
                        int i = leaf ? start[k] + j : j == 0 ? left[k] : right[k];
                        if (leaf && state[i] == 0)
                            continue;
                        int o = (leaf ? Stride : 6) * i;
                        x0 = Math.Min(x0, from[o]); y0 = Math.Min(y0, from[o + 1]); z0 = Math.Min(z0, from[o + 2]);
                        x1 = Math.Max(x1, from[o + 3]); y1 = Math.Max(y1, from[o + 4]); z1 = Math.Max(z1, from[o + 5]);
                    }
                    int q = 6 * k;
                    nodeBox[q] = x0; nodeBox[q + 1] = y0; nodeBox[q + 2] = z0;
                    nodeBox[q + 3] = x1; nodeBox[q + 4] = y1; nodeBox[q + 5] = z1;
                }
            }

            public void Drop(int t)
            {
                int i = LeafOf(t);
                if (i >= 0)
                    state[i] = 0;
            }

            public void Mark(List<int> places, bool removed)
            {
                foreach (int i in places)
                    if (state[i] != 0)
                        state[i] = (byte)(removed ? state[i] | Removed : state[i] & ~Removed);
            }

            // as TriangleBoxTree.Query, in its order: the triangles whose box overlaps the query. One that is apart from T (axes: its own) is dismissed
            [MethodImpl(JitHints.Optimize)]
            public void Query(AxisAlignedBox3d query, double[] own, ref Triangle3d T, List<int> result, List<Index2i> before, ref Index2i dismissed)
            {
                if (start.Length == 0)
                    return;
                double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
                double[] nb = nodeBox, d = data;
                Vector3d t0 = T.V0, t1 = T.V1, t2 = T.V2;
                int all = 0, sound = 0, top = 0;
                stack[top++] = 0;
                while (top > 0) {
                    int node = stack[--top];
                    int o = 6 * node;
                    if (nb[o + 3] < x0 || nb[o] > x1 || nb[o + 4] < y0 || nb[o + 1] > y1 || nb[o + 5] < z0 || nb[o + 2] > z1)
                        continue;
                    if (left[node] >= 0) {
                        if (top + 2 > stack.Length)
                            Array.Resize(ref stack, 2 * stack.Length);
                        stack[top++] = left[node];
                        stack[top++] = right[node];
                        continue;
                    }
                    for (int i = start[node], e = i + size[node]; i < e; ++i) {
                        int o1 = Stride * i, s = state[i];
                        if (s == 0 || d[o1 + 3] < x0 || d[o1] > x1 || d[o1 + 4] < y0 || d[o1 + 1] > y1 || d[o1 + 5] < z0 || d[o1 + 2] > z1)
                            continue;
                        if (s < Removed) {
                            // (the two normals first: they decide nine of ten pairs)
                            double lo, hi;
                            TriangleSeparatingAxes.Interval(d[o1 + 15], d[o1 + 16], d[o1 + 17], t0, t1, t2, out lo, out hi);
                            bool apart = lo > d[o1 + 19] || d[o1 + 18] > hi;
                            if (apart == false) {
                                Vector3d u0 = new Vector3d(d[o1 + 6], d[o1 + 7], d[o1 + 8]), u1 = new Vector3d(d[o1 + 9], d[o1 + 10], d[o1 + 11]),
                                    u2 = new Vector3d(d[o1 + 12], d[o1 + 13], d[o1 + 14]);
                                apart = TriangleSeparatingAxes.Apart(own, 0, u0, u1, u2);
                                if (apart == false) {
                                    TriangleSeparatingAxes.Compute(u0, u1, u2, other, 0);
                                    apart = TriangleSeparatingAxes.Apart(other, 0, t0, t1, t2);
                                }
                            }
                            if (apart) {
                                all++;
                                sound += s - 1;
                                continue;
                            }
                        }
                        result.Add(Tid[i]);
                        before.Add(new Index2i(dismissed.a + all, dismissed.b + sound));
                    }
                }
                dismissed.a += all;
                dismissed.b += sound;
            }
        }
    }
}
