// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    public sealed partial class DelaunayMesh2
    {
        /// <summary>
        /// Phase 1 opt-in switch for the Option C divide-and-conquer pipeline (#2220):
        /// deterministic alternating x/y median cuts into <see cref="LeafCountFor"/> leaves, parallel leaf builds,
        /// flat half-edge array assembly, and (in Phase 1) a serial reference merge stub.
        /// </summary>
        internal bool DivideAndConquer;

        /// <summary> Diagnostic for tests: whether the last <see cref="Compute"/> call took the Option C D&amp;C path. </summary>
        [ThreadStatic] internal static bool LastComputeUsedDivideAndConquerOnThisThread;

        /// <summary>
        /// Deterministic leaf count K(N) for Option C divide-and-conquer. Depends solely on N (never on thread count
        /// or ProcessorCount) so serial and parallel runs always build the exact same partition tree.
        /// </summary>
        internal static int LeafCountFor(int n, int minPoints = DefaultParallelMinPoints)
        {
            int threshold = Math.Max(2, minPoints);
            if (n < threshold) return 1;
            if (n < 65536) return 4;
            if (n < 262144) return 8;
            return 16;
        }

        /// <summary> One alternating x/y median-cut node in the binary partition tree (Dwyer 1987). </summary>
        internal readonly struct CutNode
        {
            public readonly bool AxisX;
            public readonly int Lo, Mid, Hi;
            public readonly double SplitCoord;
            public readonly int SplitInputIndex;

            public CutNode(bool axisX, int lo, int mid, int hi, double splitCoord, int splitInputIndex)
            {
                AxisX = axisX;
                Lo = lo;
                Mid = mid;
                Hi = hi;
                SplitCoord = splitCoord;
                SplitInputIndex = splitInputIndex;
            }
        }

        /// <summary> Slice of a single leaf in the assembled flat <c>V</c>/<c>H</c> arrays. </summary>
        internal readonly struct LeafSpan
        {
            public readonly int PointLo, PointHi;
            public readonly int TriOffset, TriCount;
            public readonly bool HasArea;

            public LeafSpan(int pointLo, int pointHi, int triOffset, int triCount, bool hasArea)
            {
                PointLo = pointLo;
                PointHi = pointHi;
                TriOffset = triOffset;
                TriCount = triCount;
                HasArea = hasArea;
            }
        }

        /// <summary> Per-leaf build output prior to flat assembly. </summary>
        internal readonly struct LeafBuildResult
        {
            public readonly DelaunayKernel2 Kernel;
            public readonly bool HasArea;
            public readonly int PointLo, PointHi;

            public LeafBuildResult(DelaunayKernel2 kernel, bool hasArea, int pointLo, int pointHi)
            {
                Kernel = kernel;
                HasArea = hasArea;
                PointLo = pointLo;
                PointHi = pointHi;
            }
        }

        /// <summary>
        /// Flat assembled half-edge structure across all <see cref="Leaves"/> (ready for Phase 2/3 Dwyer seam merges):
        /// <see cref="V"/> holds global vertex indices in <c>0..N-1</c> (or <see cref="Infinite"/> = <c>N</c>),
        /// and <see cref="H"/> holds global half-edge twin indices within <c>0..3*TotalSlots-1</c>.
        /// </summary>
        internal sealed class FlatLeafAssembly
        {
            public readonly int[] V;
            public readonly int[] H;
            public readonly int TotalSlots;
            public readonly int Infinite;
            public readonly int[] Perm;
            public readonly CutNode[] Cuts;
            public readonly LeafSpan[] Leaves;
            public readonly LeafBuildResult[] LeafResults;

            public FlatLeafAssembly(int[] v, int[] h, int totalSlots, int infinite,
                int[] perm, CutNode[] cuts, LeafSpan[] leaves, LeafBuildResult[] leafResults)
            {
                V = v;
                H = h;
                TotalSlots = totalSlots;
                Infinite = infinite;
                Perm = perm;
                Cuts = cuts;
                Leaves = leaves;
                LeafResults = leafResults;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        Triangulation2Result ComputeDivideAndConquer(IReadOnlyList<Vector2d> points, int leafCount,
            DelaunayKernel2.ParallelRunner runner, CancellationToken cancellationToken)
        {
            LastComputeUsedDivideAndConquerOnThisThread = true;
            Vector2d[] vertices = runner != null
                ? CopyAndValidateParallel(points, runner)
                : CopyAndValidateSerial(points);
            cancellationToken.ThrowIfCancellationRequested();

            int[] perm = PartitionAlternatingCuts(vertices, leafCount, runner, out var cuts, out var leafLo, out var leafHi);
            cancellationToken.ThrowIfCancellationRequested();

            var leafResults = BuildLeaves(vertices, perm, leafLo, leafHi, runner, cancellationToken);
            var assembly = AssembleFlatLeaves(vertices.Length, perm, cuts, leafResults, runner);

            return MergeStubAndPublish(vertices, assembly, runner, cancellationToken);
        }

        /// <summary>
        /// Deterministic alternating x/y median cuts into <paramref name="leafCount"/> (a power of two) leaves.
        /// Ties in the cut coordinate are broken strictly by input index.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] PartitionAlternatingCuts(Vector2d[] vertices, int leafCount,
            DelaunayKernel2.ParallelRunner runner, out CutNode[] cuts, out int[] leafLo, out int[] leafHi)
        {
            int n = vertices.Length;
            var perm = new int[n];
            if (runner != null && n >= 4096) {
                int blocks = runner.Blocks(n, 4096);
                runner.For(blocks, b => {
                    DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                    for (int i = lo; i < hi; ++i) perm[i] = i;
                });
            } else {
                for (int i = 0; i < n; ++i) perm[i] = i;
            }

            int depth = 0;
            for (int k = leafCount; k > 1; k >>= 1) ++depth;

            cuts = new CutNode[Math.Max(0, leafCount - 1)];
            var curLo = new int[leafCount];
            var curHi = new int[leafCount];
            curLo[0] = 0;
            curHi[0] = n;

            for (int d = 0; d < depth; ++d) {
                int nodesAtLevel = 1 << d;
                int cutBase = nodesAtLevel - 1;
                bool axisX = (d & 1) == 0;
                var nextLo = new int[nodesAtLevel << 1];
                var nextHi = new int[nodesAtLevel << 1];
                var levelCuts = cuts;

                void ProcessNode(int node)
                {
                    int lo = curLo[node], hi = curHi[node];
                    int mid = lo + ((hi - lo) >> 1);
                    if (hi - lo > 1)
                        NthElement(vertices, perm, lo, hi - 1, mid, axisX);
                    int splitIdx = mid < hi ? perm[mid] : (lo < hi ? perm[lo] : 0);
                    double splitCoord = n > 0 ? (axisX ? vertices[splitIdx].x : vertices[splitIdx].y) : 0.0;
                    levelCuts[cutBase + node] = new CutNode(axisX, lo, mid, hi, splitCoord, splitIdx);
                    nextLo[2 * node] = lo;
                    nextHi[2 * node] = mid;
                    nextLo[2 * node + 1] = mid;
                    nextHi[2 * node + 1] = hi;
                }

                if (runner != null && nodesAtLevel > 1) {
                    runner.For(nodesAtLevel, ProcessNode);
                } else {
                    for (int node = 0; node < nodesAtLevel; ++node) ProcessNode(node);
                }
                curLo = nextLo;
                curHi = nextHi;
            }

            leafLo = curLo;
            leafHi = curHi;
            return perm;
        }

        [MethodImpl(JitHints.Optimize)]
        internal static LeafBuildResult[] BuildLeaves(Vector2d[] vertices, int[] perm, int[] leafLo, int[] leafHi,
            DelaunayKernel2.ParallelRunner runner, CancellationToken cancellationToken)
        {
            int leafCount = leafLo.Length;
            var results = new LeafBuildResult[leafCount];

            void BuildOne(int b)
            {
                cancellationToken.ThrowIfCancellationRequested();
                int lo = leafLo[b], hi = leafHi[b], m = hi - lo;
                var leafPts = new Vector2d[m];
                var leafInput = new int[m];
                for (int i = 0; i < m; ++i) {
                    int idx = perm[lo + i];
                    leafPts[i] = vertices[idx];
                    leafInput[i] = idx;
                }
                var localOrder = DelaunayKernel2.InsertionOrder(leafPts);
                var orderedPts = new Vector2d[m];
                var orderedInput = new int[m];
                for (int r = 0; r < m; ++r) {
                    int lr = localOrder[r];
                    orderedPts[r] = leafPts[lr];
                    orderedInput[r] = leafInput[lr];
                }
                var kernel = new DelaunayKernel2(orderedPts, orderedInput);
                bool hasArea = kernel.Build(cancellationToken);
                results[b] = new LeafBuildResult(kernel, hasArea, lo, hi);
            }

            if (runner != null && leafCount > 1) {
                runner.For(leafCount, BuildOne);
            } else {
                for (int b = 0; b < leafCount; ++b) BuildOne(b);
            }
            return results;
        }

        [MethodImpl(JitHints.Optimize)]
        internal static FlatLeafAssembly AssembleFlatLeaves(int totalPoints, int[] perm, CutNode[] cuts,
            LeafBuildResult[] leafResults, DelaunayKernel2.ParallelRunner runner)
        {
            int leafCount = leafResults.Length;
            var spans = new LeafSpan[leafCount];
            int totalSlots = 0;
            for (int b = 0; b < leafCount; ++b) {
                int slots = leafResults[b].Kernel.TriangleSlots;
                spans[b] = new LeafSpan(leafResults[b].PointLo, leafResults[b].PointHi, totalSlots, slots, leafResults[b].HasArea);
                totalSlots += slots;
            }

            var flatV = new int[3 * totalSlots];
            var flatH = new int[3 * totalSlots];
            int globalInf = totalPoints;

            void CopyLeaf(int b)
            {
                var lk = leafResults[b].Kernel;
                int slots = spans[b].TriCount;
                if (slots == 0) return;
                int heOff = 3 * spans[b].TriOffset;
                int heCount = 3 * slots;
                int lInf = lk.Infinite;
                var lv = lk.V;
                var lh = lk.H;
                var lInput = lk.Input;
                for (int e = 0; e < heCount; ++e) {
                    int v = lv[e];
                    flatV[heOff + e] = v == lInf ? globalInf : lInput[v];
                    flatH[heOff + e] = lh[e] + heOff;
                }
            }

            if (runner != null && leafCount > 1) {
                runner.For(leafCount, CopyLeaf);
            } else {
                for (int b = 0; b < leafCount; ++b) CopyLeaf(b);
            }

            return new FlatLeafAssembly(flatV, flatH, totalSlots, globalInf, perm, cuts, spans, leafResults);
        }

        /// <summary>
        /// Phase 1 merge stub: rebuilds serially from all points using the existing kernel and publishes via
        /// <see cref="Publish(DelaunayKernel2, Vector2d[], bool, string, DelaunayKernel2.ParallelRunner)"/>.
        /// Phase 2/3 replaces this stub with the bottom-up Dwyer seam zipper over <paramref name="assembly"/>.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static Triangulation2Result MergeStubAndPublish(Vector2d[] vertices, FlatLeafAssembly assembly,
            DelaunayKernel2.ParallelRunner runner, CancellationToken cancellationToken)
        {
            int n = vertices.Length;
            int[] order = runner != null
                ? DelaunayKernel2.InsertionOrderParallel(vertices, runner)
                : DelaunayKernel2.InsertionOrder(vertices);

            Vector2d[] pts;
            DelaunayKernel2 kernel;
            if (runner != null) {
                PermuteParallel(vertices, order, runner, out pts, out var vertexInit, out var repInit);
                kernel = new DelaunayKernel2(pts, order, vertexInit, repInit);
            } else {
                pts = new Vector2d[n];
                for (int r = 0; r < n; ++r) pts[r] = vertices[order[r]];
                kernel = new DelaunayKernel2(pts, order);
            }

            bool area;
            try {
                area = kernel.Build(cancellationToken);
            } catch (InvalidOperationException e) {
                return Publish(kernel, vertices, false, e.Message, runner);
            }
            return Publish(kernel, vertices, area, null, runner);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool LessCut(Vector2d[] pts, int a, int b, bool axisX)
        {
            double va = axisX ? pts[a].x : pts[a].y;
            double vb = axisX ? pts[b].x : pts[b].y;
            return va < vb || (va == vb && a < b);
        }

        [MethodImpl(JitHints.Optimize)]
        static void NthElement(Vector2d[] pts, int[] idx, int lo, int hi, int k, bool axisX)
        {
            int depthLimit = 64;
            while (lo < hi) {
                if (hi - lo <= 16) {
                    for (int i = lo + 1; i <= hi; ++i) {
                        int key = idx[i], j = i - 1;
                        while (j >= lo && LessCut(pts, key, idx[j], axisX)) {
                            idx[j + 1] = idx[j];
                            --j;
                        }
                        idx[j + 1] = key;
                    }
                    return;
                }
                if (depthLimit-- <= 0) {
                    Array.Sort(idx, lo, hi - lo + 1, Comparer<int>.Create((a, b) => LessCut(pts, a, b, axisX) ? -1 : (a == b ? 0 : 1)));
                    return;
                }

                int mid = lo + ((hi - lo) >> 1);
                if (LessCut(pts, idx[mid], idx[lo], axisX)) { int t = idx[mid]; idx[mid] = idx[lo]; idx[lo] = t; }
                if (LessCut(pts, idx[hi], idx[lo], axisX)) { int t = idx[hi]; idx[hi] = idx[lo]; idx[lo] = t; }
                if (LessCut(pts, idx[hi], idx[mid], axisX)) { int t = idx[hi]; idx[hi] = idx[mid]; idx[mid] = t; }

                int pivPos = hi - 1;
                int piv = idx[mid];
                idx[mid] = idx[pivPos];
                idx[pivPos] = piv;

                int i2 = lo, j2 = pivPos;
                while (true) {
                    while (LessCut(pts, idx[++i2], piv, axisX)) { }
                    while (LessCut(pts, piv, idx[--j2], axisX)) { }
                    if (i2 >= j2) break;
                    int t = idx[i2]; idx[i2] = idx[j2]; idx[j2] = t;
                }
                idx[pivPos] = idx[i2];
                idx[i2] = piv;

                if (i2 == k) return;
                if (k < i2) hi = i2 - 1;
                else lo = i2 + 1;
            }
        }
    }
}
