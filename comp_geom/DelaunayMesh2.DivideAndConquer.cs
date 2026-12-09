// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    public sealed partial class DelaunayMesh2
    {
        bool? divideAndConquerOverride;

        /// <summary>
        /// Switch for the Option C divide-and-conquer pipeline (#2220):
        /// default <c>true</c> from <see cref="DefaultParallelMinPoints"/> (16,384) points up;
        /// deterministic alternating x/y median cuts into <see cref="LeafCountFor"/> leaves, parallel leaf builds,
        /// flat half-edge array assembly, and a bottom-up parallel Dwyer (1987) / Guibas &amp; Stolfi (1985) seam merge tree.
        /// </summary>
        internal bool DivideAndConquer {
            get => divideAndConquerOverride ?? true;
            set => divideAndConquerOverride = value;
        }

        /// <summary> Diagnostic for tests: whether the last <see cref="Compute"/> call took the Option C D&amp;C path. </summary>
        [ThreadStatic] internal static bool LastComputeUsedDivideAndConquerOnThisThread;

        /// <summary> Diagnostic for tests: number of merge nodes that hit the worst-case seam-work guard and fell back serially. </summary>
        [ThreadStatic] internal static int LastDivideAndConquerSeamFallbackCountOnThisThread;

        /// <summary> Diagnostic for tests: number of merge nodes that took a degenerate serial fallback (0 with direct sorted-chain merging of no-area and all-duplicate leaves). </summary>
        [ThreadStatic] internal static int LastDivideAndConquerDegenerateFallbackCountOnThisThread;

        /// <summary> Optional test hook (&gt; 0) to override <see cref="SeamWorkLimit"/>. </summary>
        [ThreadStatic] internal static int SeamWorkLimitOverrideForTests;

        /// <summary>
        /// Deterministic leaf count K(N) for Option C divide-and-conquer. Depends solely on N (never on thread count
        /// or ProcessorCount) so serial and parallel runs always build the exact same partition tree.
        /// </summary>
        internal static int LeafCountFor(int n, int minPoints = DefaultParallelMinPoints)
        {
            int threshold = Math.Max(2, minPoints);
            if (n < threshold) return 1;
            int k = n < 65536 ? 4 : n < 262144 ? 8 : 16;
            while (k > 1 && n < k) k >>= 1;
            return k;
        }

        /// <summary>
        /// Deterministic per-merge seam work budget for a subtree of <paramref name="m"/> points.
        /// Sized at O(m) in 64-bit arithmetic so any valid seam finishes through the zipper without int overflow;
        /// <see cref="SeamWorkLimitOverrideForTests"/> allows tests to exercise the fallback path.
        /// </summary>
        internal static long SeamWorkLimit(int m)
        {
            int ov = SeamWorkLimitOverrideForTests;
            if (ov > 0) return ov;
            return Math.Max(256L, 8L * (long)m);
        }

        /// <summary> One alternating x/y median-cut node in the binary partition tree (Dwyer 1987). </summary>
        internal readonly struct CutNode
        {
            public readonly bool AxisX;
            public readonly int Lo, Mid, Hi;
            public readonly double SplitCoord;
            public readonly int SplitInputIndex;
            public readonly bool HasCrossCutDuplicate;

            public CutNode(bool axisX, int lo, int mid, int hi, double splitCoord, int splitInputIndex, bool hasCrossCutDuplicate)
            {
                AxisX = axisX;
                Lo = lo;
                Mid = mid;
                Hi = hi;
                SplitCoord = splitCoord;
                SplitInputIndex = splitInputIndex;
                HasCrossCutDuplicate = hasCrossCutDuplicate;
            }
        }

        /// <summary> Slice of a single leaf in the assembled flat <c>V</c>/<c>H</c> arrays. </summary>
        internal readonly struct LeafSpan
        {
            public readonly int PointLo, PointHi;
            public readonly int TriOffset, TriCount;
            public readonly int SpareCursor, SpareEnd;
            public readonly int AnyGhost;
            public readonly bool HasArea;
            public readonly int[] Chain;

            public LeafSpan(int pointLo, int pointHi, int triOffset, int triCount, int spareCursor, int spareEnd, int anyGhost, bool hasArea, int[] chain = null)
            {
                PointLo = pointLo;
                PointHi = pointHi;
                TriOffset = triOffset;
                TriCount = triCount;
                SpareCursor = spareCursor;
                SpareEnd = spareEnd;
                AnyGhost = anyGhost;
                HasArea = hasArea;
                Chain = chain;
            }
        }

        /// <summary> Per-leaf build output prior to flat assembly. </summary>
        internal readonly struct LeafBuildResult
        {
            public readonly DelaunayKernel2 Kernel;
            public readonly bool HasArea;
            public readonly int PointLo, PointHi;
            public readonly int[] Chain;
            public readonly int[] SortedChainMembers;

            public LeafBuildResult(DelaunayKernel2 kernel, bool hasArea, int pointLo, int pointHi, int[] chain = null, int[] sortedChainMembers = null)
            {
                Kernel = kernel;
                HasArea = hasArea;
                PointLo = pointLo;
                PointHi = pointHi;
                Chain = chain;
                SortedChainMembers = sortedChainMembers;
            }
        }

        /// <summary>
        /// Flat assembled half-edge structure across all <see cref="Leaves"/>:
        /// each leaf <c>b</c> owns disjoint slot range <c>[2 * PointLo, 2 * PointHi)</c>,
        /// <see cref="V"/> holds global vertex indices in <c>0..N-1</c> (or <see cref="Infinite"/> = <c>N</c>, or <c>-1</c> for unused spare slots),
        /// and <see cref="H"/> holds global half-edge twin indices within <c>0..3*TotalSlots-1</c>.
        /// </summary>
        internal sealed class FlatLeafAssembly
        {
            public readonly int[] V;
            public readonly int[] H;
            public readonly int[] GlobalVertex;
            public readonly int[] GlobalRep;
            public readonly int TotalSlots;
            public readonly int Infinite;
            public readonly int[] Perm;
            public readonly CutNode[] Cuts;
            public readonly LeafSpan[] Leaves;
            public readonly LeafBuildResult[] LeafResults;

            public FlatLeafAssembly(int[] v, int[] h, int[] globalVertex, int[] globalRep, int totalSlots, int infinite,
                int[] perm, CutNode[] cuts, LeafSpan[] leaves, LeafBuildResult[] leafResults)
            {
                V = v;
                H = h;
                GlobalVertex = globalVertex;
                GlobalRep = globalRep;
                TotalSlots = totalSlots;
                Infinite = infinite;
                Perm = perm;
                Cuts = cuts;
                Leaves = leaves;
                LeafResults = leafResults;
            }
        }

        readonly struct SubtreeNode
        {
            public readonly int PointLo, PointHi;
            public readonly bool HasArea;
            public readonly int AnyGhost;
            public readonly int LiveSlots;
            public readonly int SpareCursor, SpareEnd;
            public readonly int[] Chain;

            public SubtreeNode(int pointLo, int pointHi, bool hasArea, int anyGhost, int liveSlots, int spareCursor, int spareEnd, int[] chain = null)
            {
                PointLo = pointLo;
                PointHi = pointHi;
                HasArea = hasArea;
                AnyGhost = anyGhost;
                LiveSlots = liveSlots;
                SpareCursor = spareCursor;
                SpareEnd = spareEnd;
                Chain = chain;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        Triangulation2Result ComputeDivideAndConquer(IReadOnlyList<Vector2d> points, int leafCount,
            DelaunayKernel2.ParallelRunner runner, CancellationToken cancellationToken)
        {
            LastComputeUsedDivideAndConquerOnThisThread = true;
            LastDivideAndConquerSeamFallbackCountOnThisThread = 0;
            LastDivideAndConquerDegenerateFallbackCountOnThisThread = 0;

            Vector2d[] vertices = runner != null
                ? CopyAndValidateParallel(points, runner)
                : CopyAndValidateSerial(points);
            cancellationToken.ThrowIfCancellationRequested();

            int[] perm = PartitionAlternatingCuts(vertices, leafCount, runner, out var cuts, out var leafLo, out var leafHi);
            cancellationToken.ThrowIfCancellationRequested();

            var leafResults = BuildLeaves(vertices, perm, leafLo, leafHi, runner, cancellationToken);
            var assembly = AssembleFlatLeaves(vertices.Length, perm, cuts, leafResults, runner);

            var kernel = MergeTree(vertices, assembly, runner, cancellationToken, out bool hasArea);
            return Publish(kernel, vertices, hasArea, null, runner);
        }

        /// <summary>
        /// Deterministic alternating x/y median cuts into <paramref name="leafCount"/> (a power of two) leaves.
        /// Uses lexicographic <c>(x, y, inputIndex)</c> for vertical cuts and <c>(y, x, inputIndex)</c> for horizontal cuts
        /// so adjacent subtrees have strictly disjoint convex-hull interiors (Guibas &amp; Stolfi 1985; Dwyer 1987).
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

                    // Under lexicographic (x, y, idx) / (y, x, idx), a duplicate straddles the cut iff
                    // some point in [lo, mid) has the exact same coordinates as perm[mid].
                    // When that happens, shift mid deterministically past the duplicate class unless all points in [lo, hi) are identical.
                    bool hasCrossCutDup = false;
                    if (mid > lo && mid < hi) {
                        double px = vertices[splitIdx].x, py = vertices[splitIdx].y;
                        int leftDup = 0;
                        for (int i = lo; i < mid; ++i) {
                            var pt = vertices[perm[i]];
                            if (pt.x == px && pt.y == py) ++leftDup;
                        }
                        if (leftDup > 0) {
                            int rightDup = 0;
                            for (int i = mid; i < hi; ++i) {
                                var pt = vertices[perm[i]];
                                if (pt.x == px && pt.y == py) ++rightDup;
                            }
                            if (mid - leftDup > lo && (mid + rightDup >= hi || leftDup <= rightDup)) {
                                int a = lo, b = mid - 1;
                                while (a < b) {
                                    while (a < b && !(vertices[perm[a]].x == px && vertices[perm[a]].y == py)) ++a;
                                    while (a < b && (vertices[perm[b]].x == px && vertices[perm[b]].y == py)) --b;
                                    if (a < b) { int t = perm[a]; perm[a] = perm[b]; perm[b] = t; ++a; --b; }
                                }
                                mid -= leftDup;
                                int best = perm[mid];
                                for (int i = mid + 1; i < hi; ++i) {
                                    int c = perm[i];
                                    if (vertices[c].x == px && vertices[c].y == py && c < best) best = c;
                                }
                                splitIdx = best;
                            } else if (mid + rightDup < hi) {
                                int a = mid, b = hi - 1;
                                while (a < b) {
                                    while (a < b && (vertices[perm[a]].x == px && vertices[perm[a]].y == py)) ++a;
                                    while (a < b && !(vertices[perm[b]].x == px && vertices[perm[b]].y == py)) --b;
                                    if (a < b) { int t = perm[a]; perm[a] = perm[b]; perm[b] = t; ++a; --b; }
                                }
                                mid += rightDup;
                                int best = perm[mid];
                                for (int i = mid + 1; i < hi; ++i) {
                                    int c = perm[i];
                                    if (LessCut(vertices, c, best, axisX)) best = c;
                                }
                                splitIdx = best;
                            } else {
                                hasCrossCutDup = true;
                            }
                        }
                    }

                    double splitCoord = n > 0 ? (axisX ? vertices[splitIdx].x : vertices[splitIdx].y) : 0.0;
                    levelCuts[cutBase + node] = new CutNode(axisX, lo, mid, hi, splitCoord, splitIdx, hasCrossCutDup);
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
        static bool IsCollinearRange(Vector2d[] pts, int[] perm, int lo, int hi)
        {
            int m = hi - lo;
            if (m < 3) return true;
            var p0 = pts[perm[lo]];
            int j = lo + 1;
            while (j < hi && pts[perm[j]].x == p0.x && pts[perm[j]].y == p0.y) ++j;
            if (j >= hi) return true;
            var p1 = pts[perm[j]];
            for (int i = j + 1; i < hi; ++i) {
                if (ExactPredicates.Orient2d(p0, p1, pts[perm[i]]) != 0)
                    return false;
            }
            return true;
        }

        [MethodImpl(JitHints.Optimize)]
        static int[] BuildSortedChain(Vector2d[] pts, int[] perm, int lo, int hi, out int[] sortedMembers)
        {
            int m = hi - lo;
            if (m <= 0) {
                sortedMembers = null;
                return new int[0];
            }
            var buf = new int[m];
            Array.Copy(perm, lo, buf, 0, m);
            SortByCutX(pts, buf, 0, m - 1);
            int distinct = 1;
            var prev = pts[buf[0]];
            for (int i = 1; i < m; ++i) {
                var cur = pts[buf[i]];
                if (cur.x != prev.x || cur.y != prev.y) {
                    ++distinct;
                    prev = cur;
                }
            }
            if (distinct == m) {
                sortedMembers = null;
                return buf;
            }
            var chain = new int[distinct];
            chain[0] = buf[0];
            int k = 1;
            prev = pts[buf[0]];
            for (int i = 1; i < m; ++i) {
                int idx = buf[i];
                var cur = pts[idx];
                if (cur.x != prev.x || cur.y != prev.y) {
                    chain[k++] = idx;
                    prev = cur;
                }
            }
            sortedMembers = buf;
            return chain;
        }

        [MethodImpl(JitHints.Optimize)]
        static void AssignChainReps(int[] chain, int[] sortedMembers, int[] globalVertex, int[] globalRep)
        {
            if (chain == null || chain.Length == 0) return;
            if (sortedMembers == null) {
                for (int i = 0; i < chain.Length; ++i) {
                    int gIdx = chain[i];
                    globalVertex[gIdx] = gIdx;
                    if (globalRep != null) globalRep[gIdx] = gIdx;
                }
                return;
            }
            int curRep = sortedMembers[0];
            globalVertex[curRep] = curRep;
            if (globalRep != null) globalRep[curRep] = curRep;
            int cIdx = 1;
            int nextRep = cIdx < chain.Length ? chain[cIdx] : -1;
            for (int i = 1; i < sortedMembers.Length; ++i) {
                int gIdx = sortedMembers[i];
                if (gIdx == nextRep) {
                    curRep = gIdx;
                    ++cIdx;
                    nextRep = cIdx < chain.Length ? chain[cIdx] : -1;
                }
                globalVertex[gIdx] = curRep;
                if (globalRep != null) globalRep[gIdx] = gIdx;
            }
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
                if (IsCollinearRange(vertices, perm, lo, hi)) {
                    var chain = BuildSortedChain(vertices, perm, lo, hi, out var sortedMembers);
                    results[b] = new LeafBuildResult(null, false, lo, hi, chain, sortedMembers);
                    return;
                }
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
                if (!hasArea) {
                    var chain = BuildSortedChain(vertices, perm, lo, hi, out var sortedMembers);
                    results[b] = new LeafBuildResult(null, false, lo, hi, chain, sortedMembers);
                } else {
                    results[b] = new LeafBuildResult(kernel, true, lo, hi);
                }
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
            int totalSlots = Math.Max(4, 2 * totalPoints);
            var flatV = new int[3 * totalSlots];
            var flatH = new int[3 * totalSlots];
            var globalVertex = new int[totalPoints];
            var globalRep = new int[totalPoints];
            var spans = new LeafSpan[leafCount];
            int globalInf = totalPoints;

            // Mark any trailing padding slots beyond 2*totalPoints as dead (-1).
            for (int s = 2 * totalPoints; s < totalSlots; ++s) flatV[3 * s] = -1;

            void CopyLeaf(int b)
            {
                var lr = leafResults[b];
                var lk = lr.Kernel;
                int lo = lr.PointLo, hi = lr.PointHi;
                int slotStart = 2 * lo, slotEnd = 2 * hi;
                int used = lr.HasArea ? lk.TriangleSlots : 0;
                int anyGhost = -1;

                if (lr.HasArea) {
                    int heOff = 3 * slotStart;
                    int heCount = 3 * used;
                    int lInf = lk.Infinite;
                    var lv = lk.V;
                    var lh = lk.H;
                    var lRep = lk.Representative;
                    for (int e = 0; e < heCount; ++e) {
                        int v = lv[e];
                        int gv = v == lInf ? globalInf : lRep[v];
                        flatV[heOff + e] = gv;
                        flatH[heOff + e] = lh[e] + heOff;
                        if (gv == globalInf && anyGhost < 0) anyGhost = slotStart + (e / 3);
                    }
                    var lInput = lk.Input;
                    var lVertex = lk.Vertex;
                    int m = hi - lo;
                    for (int r = 0; r < m; ++r) {
                        int gIdx = lInput[r];
                        globalVertex[gIdx] = lRep[lVertex[r]];
                        globalRep[gIdx] = gIdx;
                    }
                } else if (lo < hi) {
                    AssignChainReps(lr.Chain, lr.SortedChainMembers, globalVertex, globalRep);
                }

                for (int s = slotStart + used; s < slotEnd; ++s) flatV[3 * s] = -1;
                spans[b] = new LeafSpan(lo, hi, slotStart, used, slotStart + used, slotEnd, anyGhost, lr.HasArea, lr.Chain);
            }

            if (runner != null && leafCount > 1) {
                runner.For(leafCount, CopyLeaf);
            } else {
                for (int b = 0; b < leafCount; ++b) CopyLeaf(b);
            }

            return new FlatLeafAssembly(flatV, flatH, globalVertex, globalRep, totalSlots, globalInf, perm, cuts, spans, leafResults);
        }

        /// <summary>
        /// Runs the bottom-up parallel Dwyer (1987) / Guibas &amp; Stolfi (1985) merge tree over <paramref name="assembly"/>,
        /// compacts unused slots at the root, and wraps the result in a <see cref="DelaunayKernel2"/> ready for
        /// <see cref="Publish(DelaunayKernel2, Vector2d[], bool, string, DelaunayKernel2.ParallelRunner)"/>.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static DelaunayKernel2 MergeTree(Vector2d[] vertices, FlatLeafAssembly assembly,
            DelaunayKernel2.ParallelRunner runner, CancellationToken cancellationToken, out bool hasArea)
        {
            int n = vertices.Length;
            int leafCount = assembly.Leaves.Length;
            int depth = 0;
            for (int k = leafCount; k > 1; k >>= 1) ++depth;

            var cur = new SubtreeNode[leafCount];
            for (int b = 0; b < leafCount; ++b) {
                var sp = assembly.Leaves[b];
                cur[b] = new SubtreeNode(sp.PointLo, sp.PointHi, sp.HasArea, sp.AnyGhost, sp.TriCount, sp.SpareCursor, sp.SpareEnd, sp.Chain);
            }

            int totalSeamFallbacks = 0;
            int totalDegenerateFallbacks = 0;
            int seamLimitOverride = SeamWorkLimitOverrideForTests;

            for (int level = depth - 1; level >= 0; --level) {
                cancellationToken.ThrowIfCancellationRequested();
                int pairCount = 1 << level;
                int cutBase = pairCount - 1;
                var next = new SubtreeNode[pairCount];
                var pairSeamFb = new int[pairCount];
                var pairDegenFb = new int[pairCount];
                var prevLevel = cur;

                void MergeOne(int p)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var cut = assembly.Cuts[cutBase + p];
                    next[p] = MergePair(vertices, assembly.Perm, cut, prevLevel[2 * p], prevLevel[2 * p + 1],
                        assembly.V, assembly.H, assembly.GlobalVertex, assembly.Infinite, seamLimitOverride,
                        cancellationToken, out bool seamFb, out bool degenFb);
                    if (seamFb) pairSeamFb[p] = 1;
                    if (degenFb) pairDegenFb[p] = 1;
                }

                if (runner != null && pairCount > 1) {
                    runner.For(pairCount, MergeOne);
                } else {
                    for (int p = 0; p < pairCount; ++p) MergeOne(p);
                }

                for (int p = 0; p < pairCount; ++p) {
                    totalSeamFallbacks += pairSeamFb[p];
                    totalDegenerateFallbacks += pairDegenFb[p];
                }
                cur = next;
            }

            LastDivideAndConquerSeamFallbackCountOnThisThread = totalSeamFallbacks;
            LastDivideAndConquerDegenerateFallbackCountOnThisThread = totalDegenerateFallbacks;

            var root = cur[0];
            hasArea = root.HasArea;

            var identityInput = assembly.GlobalRep;
            if (!hasArea) {
                return new DelaunayKernel2(vertices, identityInput, assembly.GlobalVertex, assembly.GlobalRep,
                    assembly.V, assembly.H, 0);
            }

            int liveCount = CompactDeadSlots(assembly.V, assembly.H, assembly.TotalSlots);
            Debug.Assert(liveCount == root.LiveSlots);
            return new DelaunayKernel2(vertices, identityInput, assembly.GlobalVertex, assembly.GlobalRep,
                assembly.V, assembly.H, liveCount);
        }

        [MethodImpl(JitHints.Optimize)]
        static int CompactDeadSlots(int[] flatV, int[] flatH, int totalSlots)
        {
            int lo = 0, hi = totalSlots - 1;
            while (lo < hi) {
                while (lo < hi && flatV[3 * lo] >= 0) ++lo;
                while (lo < hi && flatV[3 * hi] < 0) --hi;
                if (lo >= hi) break;
                int dst = 3 * lo, src = 3 * hi;
                flatV[dst] = flatV[src];
                flatV[dst + 1] = flatV[src + 1];
                flatV[dst + 2] = flatV[src + 2];
                int h0 = flatH[src], h1 = flatH[src + 1], h2 = flatH[src + 2];
                flatH[dst] = h0;
                flatH[dst + 1] = h1;
                flatH[dst + 2] = h2;
                flatH[h0] = dst;
                flatH[h1] = dst + 1;
                flatH[h2] = dst + 2;
                flatV[src] = -1;
                ++lo;
                --hi;
            }
            int live = lo;
            while (live < totalSlots && flatV[3 * live] >= 0) ++live;
            return live;
        }

        [MethodImpl(JitHints.Optimize)]
        static SubtreeNode BuildSubtreeSerial(Vector2d[] vertices, int[] perm, int lo, int hi,
            int[] flatV, int[] flatH, int[] globalVertex, int globalInf, CancellationToken cancellationToken)
        {
            int m = hi - lo;
            if (IsCollinearRange(vertices, perm, lo, hi)) {
                var chain = BuildSortedChain(vertices, perm, lo, hi, out var sortedMembers);
                for (int s = 2 * lo; s < 2 * hi; ++s) flatV[3 * s] = -1;
                if (lo < hi)
                    AssignChainReps(chain, sortedMembers, globalVertex, null);
                return new SubtreeNode(lo, hi, false, -1, 0, 2 * lo, 2 * hi, chain);
            }
            var subPts = new Vector2d[m];
            var subInput = new int[m];
            for (int i = 0; i < m; ++i) {
                int idx = perm[lo + i];
                subPts[i] = vertices[idx];
                subInput[i] = idx;
            }
            var localOrder = DelaunayKernel2.InsertionOrder(subPts);
            var orderedPts = new Vector2d[m];
            var orderedInput = new int[m];
            for (int r = 0; r < m; ++r) {
                int lr = localOrder[r];
                orderedPts[r] = subPts[lr];
                orderedInput[r] = subInput[lr];
            }
            var kernel = new DelaunayKernel2(orderedPts, orderedInput);
            bool hasArea = kernel.Build(cancellationToken);

            int slotStart = 2 * lo, slotEnd = 2 * hi;
            int used = hasArea ? kernel.TriangleSlots : 0;
            int anyGhost = -1;
            int[] resChain = null;
            if (hasArea) {
                int heOff = 3 * slotStart;
                int heCount = 3 * used;
                int lInf = kernel.Infinite;
                var lv = kernel.V;
                var lh = kernel.H;
                var lRep = kernel.Representative;
                for (int e = 0; e < heCount; ++e) {
                    int v = lv[e];
                    int gv = v == lInf ? globalInf : lRep[v];
                    flatV[heOff + e] = gv;
                    flatH[heOff + e] = lh[e] + heOff;
                    if (gv == globalInf && anyGhost < 0) anyGhost = slotStart + (e / 3);
                }
                var lInput = kernel.Input;
                var lVertex = kernel.Vertex;
                for (int r = 0; r < m; ++r)
                    globalVertex[lInput[r]] = lRep[lVertex[r]];
            } else {
                resChain = BuildSortedChain(vertices, perm, lo, hi, out var sortedMembers);
                if (lo < hi)
                    AssignChainReps(resChain, sortedMembers, globalVertex, null);
            }
            for (int s = slotStart + used; s < slotEnd; ++s) flatV[3 * s] = -1;
            return new SubtreeNode(lo, hi, hasArea, anyGhost, used, slotStart + used, slotEnd, resChain);
        }

        // ---------------------------------------------------------------- Dwyer / Guibas-Stolfi seam merge

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int NextHe(int e)
        {
            int rem = e - 3 * (int)((uint)e / 3u);
            return rem == 2 ? e - 2 : e + 1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int PrevHe(int e)
        {
            int rem = e - 3 * (int)((uint)e / 3u);
            return rem == 0 ? e + 2 : e - 1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsGhostSlot(int[] flatV, int t, int inf)
        {
            int i = 3 * t;
            return flatV[i] == inf || flatV[i + 1] == inf || flatV[i + 2] == inf;
        }

        /// <summary>
        /// Reads ghost <paramref name="g"/>'s cyclic hull edge <c>a -&gt; b</c> (interior to the right of <c>a -&gt; b</c>)
        /// and its three half-edges: <c>eInfToA</c> (<c>inf -&gt; a</c>), <c>eAToB</c> (<c>a -&gt; b</c>), <c>eBToInf</c> (<c>b -&gt; inf</c>).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void GhostInfo(int[] flatV, int g, int inf, out int a, out int b, out int eInfToA, out int eAToB, out int eBToInf)
        {
            int i = 3 * g;
            int k = flatV[i] == inf ? 0 : flatV[i + 1] == inf ? 1 : 2;
            eInfToA = i + k;
            eAToB = i + (k == 2 ? 0 : k + 1);
            eBToInf = i + (k == 0 ? 2 : k - 1);
            a = flatV[eAToB];
            b = flatV[eBToInf];
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int NextGhost(int[] flatV, int[] flatH, int g, int inf)
        {
            GhostInfo(flatV, g, inf, out _, out _, out _, out _, out int eBToInf);
            return (int)((uint)flatH[eBToInf] / 3u);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int PrevGhost(int[] flatV, int[] flatH, int g, int inf)
        {
            GhostInfo(flatV, g, inf, out _, out _, out int eInfToA, out _, out _);
            return (int)((uint)flatH[eInfToA] / 3u);
        }

        /// <summary>
        /// Exact check whether collinear point <paramref name="p"/> lies strictly between <paramref name="a"/> and <paramref name="b"/>.
        /// Uses pure coordinate comparisons (zero floating-point arithmetic).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsBetweenExact(Vector2d a, Vector2d b, Vector2d p)
        {
            if (a.x != b.x)
                return (a.x < p.x && p.x < b.x) || (b.x < p.x && p.x < a.x);
            return (a.y < p.y && p.y < b.y) || (b.y < p.y && p.y < a.y);
        }

        /// <summary>
        /// Hill-climbs along a convex hull from <paramref name="startGhost"/> to the unique global maximum
        /// (<paramref name="findMax"/> = true) or minimum (<paramref name="findMax"/> = false) in cut order.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        static int FindExtremeGhost(Vector2d[] pts, int[] flatV, int[] flatH, int inf,
            int startGhost, bool axisX, bool findMax, long workLimit, ref long work)
        {
            int cur = startGhost;
            GhostInfo(flatV, cur, inf, out int curV, out _, out _, out _, out _);
            while (true) {
                if (++work > workLimit) return -1;
                int nxt = NextGhost(flatV, flatH, cur, inf);
                GhostInfo(flatV, nxt, inf, out int nxtV, out _, out _, out _, out _);
                bool nxtBetter = findMax ? LessCut(pts, curV, nxtV, axisX) : LessCut(pts, nxtV, curV, axisX);
                if (nxtBetter) { cur = nxt; curV = nxtV; continue; }

                int prv = PrevGhost(flatV, flatH, cur, inf);
                GhostInfo(flatV, prv, inf, out int prvV, out _, out _, out _, out _);
                bool prvBetter = findMax ? LessCut(pts, curV, prvV, axisX) : LessCut(pts, prvV, curV, axisX);
                if (prvBetter) { cur = prv; curV = prvV; continue; }
                return cur;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int AddBoundary(List<int> bV, List<int> bTwin, List<int> bNext, List<byte> bSpur,
            int[] flatH, int v, int twinHe, byte isSpur)
        {
            int id = bV.Count;
            bV.Add(v);
            bTwin.Add(twinHe);
            bNext.Add(-1);
            bSpur.Add(isSpur);
            if (twinHe >= 0) flatH[twinHe] = -(id + 1);
            return id;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void AppendBoundary(ref int head, ref int tail, List<int> bNext, int id)
        {
            if (head < 0) head = id;
            else bNext[tail] = id;
            tail = id;
        }

        static bool IsCollinearChainUnion(Vector2d[] pts, int[] L, int[] R)
        {
            int p = L.Length, q = R.Length;
            if (p <= 1 && q <= 1) return true;
            if (p == 0 || q == 0) return true;
            if (p >= 2) {
                var pa0 = pts[L[0]];
                var pa1 = pts[L[p - 1]];
                if (ExactPredicates.Orient2d(pa0, pa1, pts[R[0]]) != 0) return false;
                return q <= 1 || ExactPredicates.Orient2d(pa0, pa1, pts[R[q - 1]]) == 0;
            }
            return ExactPredicates.Orient2d(pts[R[0]], pts[R[q - 1]], pts[L[0]]) == 0;
        }

        static int[] MergeSortedChains(Vector2d[] pts, int[] L, int[] R)
        {
            int p = L.Length, q = R.Length;
            var merged = new int[p + q];
            int i = 0, j = 0, k = 0;
            while (i < p && j < q) {
                if (LessCut(pts, L[i], R[j], axisX: true)) merged[k++] = L[i++];
                else merged[k++] = R[j++];
            }
            while (i < p) merged[k++] = L[i++];
            while (j < q) merged[k++] = R[j++];
            return merged;
        }

        static void FindChainChainTangents(Vector2d[] pts, int[] L, int[] R,
            out int lBotIdx, out int rBotIdx, out int lTopIdx, out int rTopIdx)
        {
            int p = L.Length, q = R.Length;
            int lEnd = p > 1 ? p - 1 : 0;
            int rEnd = q > 1 ? q - 1 : 0;

            bool IsValidBridge(int a, int b)
            {
                var pa = pts[a];
                var pb = pts[b];
                for (int pass = 0; pass < 4; ++pass) {
                    int c = pass == 0 ? L[0] : pass == 1 ? L[lEnd] : pass == 2 ? R[0] : R[rEnd];
                    if (c == a || c == b) continue;
                    int o = ExactPredicates.Orient2d(pa, pb, pts[c]);
                    if (o < 0 || (o == 0 && IsBetweenExact(pa, pb, pts[c]))) return false;
                }
                return true;
            }

            lBotIdx = 0; rBotIdx = 0;
            for (int li = 0; li <= 1; ++li) {
                if (li == 1 && lEnd == 0) break;
                int idxL = li == 0 ? 0 : lEnd;
                bool found = false;
                for (int rj = 0; rj <= 1; ++rj) {
                    if (rj == 1 && rEnd == 0) break;
                    int idxR = rj == 0 ? 0 : rEnd;
                    if (IsValidBridge(L[idxL], R[idxR])) {
                        lBotIdx = idxL; rBotIdx = idxR; found = true; break;
                    }
                }
                if (found) break;
            }

            lTopIdx = 0; rTopIdx = 0;
            for (int li = 0; li <= 1; ++li) {
                if (li == 1 && lEnd == 0) break;
                int idxL = li == 0 ? 0 : lEnd;
                bool found = false;
                for (int rj = 0; rj <= 1; ++rj) {
                    if (rj == 1 && rEnd == 0) break;
                    int idxR = rj == 0 ? 0 : rEnd;
                    if (IsValidBridge(R[idxR], L[idxL])) {
                        lTopIdx = idxL; rTopIdx = idxR; found = true; break;
                    }
                }
                if (found) break;
            }
        }

        static void InitLeftChainBoundary(int[] L, int lBotIdx, int lTopIdx, int slotBase, int slotLimit, ref int slotNext,
            int[] flatV, int[] flatH, int inf,
            List<int> bV, List<int> bTwin, List<int> bNext, List<byte> bSpur,
            out int leftHead, out int leftTail, out bool allLeftDeleted,
            out int eInfToLBelow, out int eLAboveToInf)
        {
            int p = L.Length;
            leftHead = -1;
            leftTail = -1;
            eInfToLBelow = -1;
            eLAboveToInf = -1;
            if (p <= 1) {
                allLeftDeleted = true;
                return;
            }
            if (lBotIdx != lTopIdx) {
                allLeftDeleted = false;
                int step = lBotIdx < lTopIdx ? 1 : -1;
                int prevVToInf = -1;
                for (int i = 0; i <= p - 2; ++i) {
                    int u = L[lBotIdx + i * step];
                    int v = L[lBotIdx + (i + 1) * step];
                    int g = slotBase + slotNext++;
                    Debug.Assert(slotNext <= slotLimit);
                    int gb = 3 * g;
                    flatV[gb] = inf;
                    flatV[gb + 1] = u;
                    flatV[gb + 2] = v;
                    if (i == 0) {
                        eInfToLBelow = gb;
                    } else {
                        flatH[gb] = prevVToInf;
                        flatH[prevVToInf] = gb;
                    }
                    prevVToInf = gb + 2;
                    if (i == p - 2) eLAboveToInf = gb + 2;
                    int nodeId = AddBoundary(bV, bTwin, bNext, bSpur, flatH, v, gb + 1, 0);
                    AppendBoundary(ref leftHead, ref leftTail, bNext, nodeId);
                }
            } else {
                allLeftDeleted = true;
                int step = lBotIdx == 0 ? 1 : -1;
                int edges = p - 1;
                int fwdStart = bV.Count;
                for (int i = 0; i < edges; ++i) {
                    int v = L[lBotIdx + (i + 1) * step];
                    int fid = AddBoundary(bV, bTwin, bNext, bSpur, flatH, v, -1, 1);
                    AppendBoundary(ref leftHead, ref leftTail, bNext, fid);
                }
                for (int i = edges - 1; i >= 0; --i) {
                    int u = L[lBotIdx + i * step];
                    int fid = fwdStart + i;
                    int bid = AddBoundary(bV, bTwin, bNext, bSpur, flatH, u, -(fid + 1), 1);
                    bTwin[fid] = -(bid + 1);
                    AppendBoundary(ref leftHead, ref leftTail, bNext, bid);
                }
            }
        }

        static void InitRightChainBoundary(int[] R, int rBotIdx, int rTopIdx, int slotBase, int slotLimit, ref int slotNext,
            int[] flatV, int[] flatH, int inf,
            List<int> bV, List<int> bTwin, List<int> bNext, List<byte> bSpur,
            out int rightHead, out int rightTail, out bool allRightDeleted,
            out int eRBelowToInf, out int eInfToRAbove)
        {
            int q = R.Length;
            rightHead = -1;
            rightTail = -1;
            eRBelowToInf = -1;
            eInfToRAbove = -1;
            if (q <= 1) {
                allRightDeleted = true;
                return;
            }
            if (rBotIdx != rTopIdx) {
                allRightDeleted = false;
                int step = rBotIdx < rTopIdx ? 1 : -1;
                int prevInfToV = -1;
                for (int i = 0; i <= q - 2; ++i) {
                    int u = R[rBotIdx + i * step];
                    int v = R[rBotIdx + (i + 1) * step];
                    int g = slotBase + slotNext++;
                    Debug.Assert(slotNext <= slotLimit);
                    int gb = 3 * g;
                    flatV[gb] = inf;
                    flatV[gb + 1] = v;
                    flatV[gb + 2] = u;
                    if (i == 0) {
                        eRBelowToInf = gb + 2;
                    } else {
                        flatH[gb + 2] = prevInfToV;
                        flatH[prevInfToV] = gb + 2;
                    }
                    prevInfToV = gb;
                    if (i == q - 2) eInfToRAbove = gb;
                    int nodeId = AddBoundary(bV, bTwin, bNext, bSpur, flatH, v, gb + 1, 0);
                    AppendBoundary(ref rightHead, ref rightTail, bNext, nodeId);
                }
            } else {
                allRightDeleted = true;
                int step = rBotIdx == 0 ? 1 : -1;
                int edges = q - 1;
                int fwdStart = bV.Count;
                for (int i = 0; i < edges; ++i) {
                    int v = R[rBotIdx + (i + 1) * step];
                    int fid = AddBoundary(bV, bTwin, bNext, bSpur, flatH, v, -1, 1);
                    AppendBoundary(ref rightHead, ref rightTail, bNext, fid);
                }
                for (int i = edges - 1; i >= 0; --i) {
                    int u = R[rBotIdx + i * step];
                    int fid = fwdStart + i;
                    int bid = AddBoundary(bV, bTwin, bNext, bSpur, flatH, u, -(fid + 1), 1);
                    bTwin[fid] = -(bid + 1);
                    AppendBoundary(ref rightHead, ref rightTail, bNext, bid);
                }
            }
        }

        /// <summary>
        /// Merges two adjacent valid Delaunay subtrees <paramref name="left"/> and <paramref name="right"/> separated by
        /// <paramref name="cut"/> using lower/upper common tangents and a rising zipper with exact predicates only.
        /// Handles no-area collinear subtrees directly as sorted vertex chains and merges (Chain, Chain), (Chain, Area),
        /// (Area, Chain), and (Area, Area) through one unified boundary-node zipper; falls back deterministically to
        /// <see cref="BuildSubtreeSerial"/> only if seam work exceeds <see cref="SeamWorkLimit"/> or a post-zipper
        /// invariant fails.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        static SubtreeNode MergePair(Vector2d[] pts, int[] perm, CutNode cut, SubtreeNode left, SubtreeNode right,
            int[] flatV, int[] flatH, int[] globalVertex, int inf, int seamLimitOverride, CancellationToken cancellationToken,
            out bool hitSeamFallback, out bool hitDegenerateFallback)
        {
            hitSeamFallback = false;
            hitDegenerateFallback = false;

            if (!left.HasArea && left.Chain.Length == 0)
                return new SubtreeNode(cut.Lo, cut.Hi, right.HasArea, right.AnyGhost, right.LiveSlots, right.SpareCursor, right.SpareEnd, right.Chain);
            if (!right.HasArea && right.Chain.Length == 0)
                return new SubtreeNode(cut.Lo, cut.Hi, left.HasArea, left.AnyGhost, left.LiveSlots, left.SpareCursor, left.SpareEnd, left.Chain);

            if (!left.HasArea && !right.HasArea) {
                var L = left.Chain;
                var R = right.Chain;
                if (cut.HasCrossCutDuplicate) {
                    int rep = Math.Min(L[0], R[0]);
                    for (int i = cut.Lo; i < cut.Hi; ++i) globalVertex[perm[i]] = rep;
                    return new SubtreeNode(cut.Lo, cut.Hi, false, -1, 0, 2 * cut.Lo, 2 * cut.Hi, new[] { rep });
                }
                if (IsCollinearChainUnion(pts, L, R)) {
                    var merged = MergeSortedChains(pts, L, R);
                    return new SubtreeNode(cut.Lo, cut.Hi, false, -1, 0, 2 * cut.Lo, 2 * cut.Hi, merged);
                }
            }

            if (cut.HasCrossCutDuplicate) {
                hitDegenerateFallback = true;
                return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
            }

            long seamLimit = seamLimitOverride > 0 ? seamLimitOverride : SeamWorkLimit(cut.Hi - cut.Lo);
            long work = 0;

            int cap = Math.Max(64, (!left.HasArea ? 2 * left.Chain.Length : 0) + (!right.HasArea ? 2 * right.Chain.Length : 0));
            var bV = new List<int>(cap);
            var bTwin = new List<int>(cap);
            var bNext = new List<int>(cap);
            var bSpur = new List<byte>(cap);
            var freeSlots = new List<int>(cap);

            int leftHead = -1, leftTail = -1;
            int rightHead = -1, rightTail = -1;
            bool allLeftDeleted, allRightDeleted;
            int lBot = -1, rBot = -1, lTop = -1, rTop = -1;
            int eRBelowToInf = -1, eInfToRAbove = -1, eInfToLBelow = -1, eLAboveToInf = -1;

            if (!left.HasArea && !right.HasArea) {
                var L = left.Chain;
                var R = right.Chain;
                int p = L.Length, q = R.Length;
                FindChainChainTangents(pts, L, R, out int lBotIdx, out int rBotIdx, out int lTopIdx, out int rTopIdx);
                lBot = L[lBotIdx]; rBot = R[rBotIdx];
                lTop = L[lTopIdx]; rTop = R[rTopIdx];

                int leftBudget = 2 * p;
                int rightBudget = 2 * q - 2;
                Debug.Assert(left.SpareEnd - left.SpareCursor >= leftBudget);
                Debug.Assert(right.SpareEnd - right.SpareCursor >= rightBudget + 2);

                int lUsed = 0;
                InitLeftChainBoundary(L, lBotIdx, lTopIdx, left.SpareCursor, leftBudget, ref lUsed, flatV, flatH, inf,
                    bV, bTwin, bNext, bSpur, out leftHead, out leftTail, out allLeftDeleted, out eInfToLBelow, out eLAboveToInf);
                for (int s = lUsed; s < leftBudget; ++s) freeSlots.Add(left.SpareCursor + s);

                int rUsed = 0;
                InitRightChainBoundary(R, rBotIdx, rTopIdx, right.SpareCursor, rightBudget, ref rUsed, flatV, flatH, inf,
                    bV, bTwin, bNext, bSpur, out rightHead, out rightTail, out allRightDeleted, out eRBelowToInf, out eInfToRAbove);
                for (int s = rUsed; s < rightBudget; ++s) freeSlots.Add(right.SpareCursor + s);
            } else if (!left.HasArea) {
                var L = left.Chain;
                int p = L.Length;
                Debug.Assert(left.SpareEnd - left.SpareCursor >= 2 * p);
                Debug.Assert(right.SpareEnd - right.SpareCursor >= 2);

                int gRStart = FindExtremeGhost(pts, flatV, flatH, inf, right.AnyGhost, cut.AxisX, findMax: false, seamLimit, ref work);
                if (gRStart < 0) {
                    hitSeamFallback = true;
                    return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                }

                int lStartIdx = p <= 1 ? 0 : (LessCut(pts, L[0], L[p - 1], cut.AxisX) ? p - 1 : 0);
                int lBotIdx = lStartIdx;
                int gRBot = gRStart;
                GhostInfo(flatV, gRBot, inf, out rBot, out _, out _, out _, out _);
                int gRBotPrev = PrevGhost(flatV, flatH, gRBot, inf);
                GhostInfo(flatV, gRBotPrev, inf, out int rBotCcw, out _, out _, out _, out _);

                while (true) {
                    if (++work > seamLimit) {
                        hitSeamFallback = true;
                        return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                    }
                    int curLBot = L[lBotIdx];
                    if (p >= 2) {
                        int otherIdx = (p - 1) - lBotIdx;
                        int lOther = L[otherIdx];
                        int oL = ExactPredicates.Orient2d(pts[curLBot], pts[rBot], pts[lOther]);
                        if (oL < 0 || (oL == 0 && IsBetweenExact(pts[curLBot], pts[rBot], pts[lOther]))) {
                            lBotIdx = otherIdx;
                            continue;
                        }
                    }
                    int oR = ExactPredicates.Orient2d(pts[curLBot], pts[rBot], pts[rBotCcw]);
                    if (oR < 0 || (oR == 0 && IsBetweenExact(pts[curLBot], pts[rBot], pts[rBotCcw]))) {
                        gRBot = gRBotPrev;
                        GhostInfo(flatV, gRBot, inf, out rBot, out _, out _, out _, out _);
                        gRBotPrev = PrevGhost(flatV, flatH, gRBot, inf);
                        GhostInfo(flatV, gRBotPrev, inf, out rBotCcw, out _, out _, out _, out _);
                        continue;
                    }
                    break;
                }
                lBot = L[lBotIdx];

                int lTopIdx = lStartIdx;
                int gRTop = gRStart;
                GhostInfo(flatV, gRTop, inf, out rTop, out int rTopCw, out _, out _, out _);
                while (true) {
                    if (++work > seamLimit) {
                        hitSeamFallback = true;
                        return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                    }
                    int curLTop = L[lTopIdx];
                    if (p >= 2) {
                        int otherIdx = (p - 1) - lTopIdx;
                        int lOther = L[otherIdx];
                        int oL = ExactPredicates.Orient2d(pts[rTop], pts[curLTop], pts[lOther]);
                        if (oL < 0 || (oL == 0 && IsBetweenExact(pts[rTop], pts[curLTop], pts[lOther]))) {
                            lTopIdx = otherIdx;
                            continue;
                        }
                    }
                    int oR = ExactPredicates.Orient2d(pts[rTop], pts[curLTop], pts[rTopCw]);
                    if (oR < 0 || (oR == 0 && IsBetweenExact(pts[rTop], pts[curLTop], pts[rTopCw]))) {
                        gRTop = NextGhost(flatV, flatH, gRTop, inf);
                        GhostInfo(flatV, gRTop, inf, out rTop, out rTopCw, out _, out _, out _);
                        continue;
                    }
                    break;
                }
                lTop = L[lTopIdx];

                int leftBudget = 2 * p;
                int lUsed = 0;
                InitLeftChainBoundary(L, lBotIdx, lTopIdx, left.SpareCursor, leftBudget, ref lUsed, flatV, flatH, inf,
                    bV, bTwin, bNext, bSpur, out leftHead, out leftTail, out allLeftDeleted, out eInfToLBelow, out eLAboveToInf);
                for (int s = lUsed; s < leftBudget; ++s) freeSlots.Add(left.SpareCursor + s);

                allRightDeleted = (gRBot == gRTop);
                if (!allRightDeleted) {
                    GhostInfo(flatV, gRBotPrev, inf, out _, out _, out _, out _, out eRBelowToInf);
                    GhostInfo(flatV, gRTop, inf, out _, out _, out eInfToRAbove, out _, out _);
                }
                int g = gRBot;
                if (allRightDeleted) {
                    do {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out _, out int b, out _, out int eHull, out int eNext);
                        int nextG = (int)((uint)flatH[eNext] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, b, flatH[eHull], 0);
                        AppendBoundary(ref rightHead, ref rightTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = nextG;
                    } while (g != gRBot);
                } else {
                    while (g != gRTop) {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out _, out int b, out _, out int eHull, out int eNext);
                        int nextG = (int)((uint)flatH[eNext] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, b, flatH[eHull], 0);
                        AppendBoundary(ref rightHead, ref rightTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = nextG;
                    }
                }
            } else if (!right.HasArea) {
                var R = right.Chain;
                int q = R.Length;
                int rightBudget = 2 * q - 2;
                Debug.Assert(left.SpareEnd - left.SpareCursor >= 2);
                Debug.Assert(right.SpareEnd - right.SpareCursor >= rightBudget + 2);

                int gLStart = FindExtremeGhost(pts, flatV, flatH, inf, left.AnyGhost, cut.AxisX, findMax: true, seamLimit, ref work);
                if (gLStart < 0) {
                    hitSeamFallback = true;
                    return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                }

                int rStartIdx = q <= 1 ? 0 : (LessCut(pts, R[0], R[q - 1], cut.AxisX) ? 0 : q - 1);
                int gLBot = gLStart;
                GhostInfo(flatV, gLBot, inf, out lBot, out int lBotCw, out _, out _, out _);
                int rBotIdx = rStartIdx;

                while (true) {
                    if (++work > seamLimit) {
                        hitSeamFallback = true;
                        return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                    }
                    int curRBot = R[rBotIdx];
                    int oL = ExactPredicates.Orient2d(pts[lBot], pts[curRBot], pts[lBotCw]);
                    if (oL < 0 || (oL == 0 && IsBetweenExact(pts[lBot], pts[curRBot], pts[lBotCw]))) {
                        gLBot = NextGhost(flatV, flatH, gLBot, inf);
                        GhostInfo(flatV, gLBot, inf, out lBot, out lBotCw, out _, out _, out _);
                        continue;
                    }
                    if (q >= 2) {
                        int otherIdx = (q - 1) - rBotIdx;
                        int rOther = R[otherIdx];
                        int oR = ExactPredicates.Orient2d(pts[lBot], pts[curRBot], pts[rOther]);
                        if (oR < 0 || (oR == 0 && IsBetweenExact(pts[lBot], pts[curRBot], pts[rOther]))) {
                            rBotIdx = otherIdx;
                            continue;
                        }
                    }
                    break;
                }
                rBot = R[rBotIdx];

                int gLTop = gLStart;
                GhostInfo(flatV, gLTop, inf, out lTop, out _, out _, out _, out _);
                int gLTopPrev = PrevGhost(flatV, flatH, gLTop, inf);
                GhostInfo(flatV, gLTopPrev, inf, out int lTopCcw, out _, out _, out _, out _);
                int rTopIdx = rStartIdx;

                while (true) {
                    if (++work > seamLimit) {
                        hitSeamFallback = true;
                        return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                    }
                    int curRTop = R[rTopIdx];
                    int oL = ExactPredicates.Orient2d(pts[curRTop], pts[lTop], pts[lTopCcw]);
                    if (oL < 0 || (oL == 0 && IsBetweenExact(pts[curRTop], pts[lTop], pts[lTopCcw]))) {
                        gLTop = gLTopPrev;
                        GhostInfo(flatV, gLTop, inf, out lTop, out _, out _, out _, out _);
                        gLTopPrev = PrevGhost(flatV, flatH, gLTop, inf);
                        GhostInfo(flatV, gLTopPrev, inf, out lTopCcw, out _, out _, out _, out _);
                        continue;
                    }
                    if (q >= 2) {
                        int otherIdx = (q - 1) - rTopIdx;
                        int rOther = R[otherIdx];
                        int oR = ExactPredicates.Orient2d(pts[curRTop], pts[lTop], pts[rOther]);
                        if (oR < 0 || (oR == 0 && IsBetweenExact(pts[curRTop], pts[lTop], pts[rOther]))) {
                            rTopIdx = otherIdx;
                            continue;
                        }
                    }
                    break;
                }
                rTop = R[rTopIdx];

                freeSlots.Add(left.SpareCursor);
                freeSlots.Add(left.SpareCursor + 1);

                int rUsed = 0;
                InitRightChainBoundary(R, rBotIdx, rTopIdx, right.SpareCursor, rightBudget, ref rUsed, flatV, flatH, inf,
                    bV, bTwin, bNext, bSpur, out rightHead, out rightTail, out allRightDeleted, out eRBelowToInf, out eInfToRAbove);
                for (int s = rUsed; s < rightBudget; ++s) freeSlots.Add(right.SpareCursor + s);

                allLeftDeleted = (gLBot == gLTop);
                if (!allLeftDeleted) {
                    GhostInfo(flatV, gLBot, inf, out _, out _, out eInfToLBelow, out _, out _);
                    GhostInfo(flatV, gLTopPrev, inf, out _, out _, out _, out _, out eLAboveToInf);
                }
                int startG = PrevGhost(flatV, flatH, gLBot, inf);
                int g = startG;
                if (allLeftDeleted) {
                    do {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out int a, out _, out int ePrev, out int eHull, out _);
                        int prevG = (int)((uint)flatH[ePrev] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, a, flatH[eHull], 0);
                        AppendBoundary(ref leftHead, ref leftTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = prevG;
                    } while (g != startG);
                } else {
                    while (g != gLTopPrev) {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out int a, out _, out int ePrev, out int eHull, out _);
                        int prevG = (int)((uint)flatH[ePrev] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, a, flatH[eHull], 0);
                        AppendBoundary(ref leftHead, ref leftTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = prevG;
                    }
                }
            } else {
                // (Area, Area)
                Debug.Assert(left.SpareEnd - left.SpareCursor >= 2);
                Debug.Assert(right.SpareEnd - right.SpareCursor >= 2);

                int gLStart = FindExtremeGhost(pts, flatV, flatH, inf, left.AnyGhost, cut.AxisX, findMax: true, seamLimit, ref work);
                if (gLStart < 0) {
                    hitSeamFallback = true;
                    return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                }
                int gRStart = FindExtremeGhost(pts, flatV, flatH, inf, right.AnyGhost, cut.AxisX, findMax: false, seamLimit, ref work);
                if (gRStart < 0) {
                    hitSeamFallback = true;
                    return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                }

                // Lower common tangent L_bot -> R_bot (all of A U B lies on or to the left).
                int gLBot = gLStart, gRBot = gRStart;
                GhostInfo(flatV, gLBot, inf, out lBot, out int lBotCw, out _, out _, out _);
                GhostInfo(flatV, gRBot, inf, out rBot, out _, out _, out _, out _);
                int gRBotPrev = PrevGhost(flatV, flatH, gRBot, inf);
                GhostInfo(flatV, gRBotPrev, inf, out int rBotCcw, out _, out _, out _, out _);

                while (true) {
                    if (++work > seamLimit) {
                        hitSeamFallback = true;
                        return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                    }
                    int oL = ExactPredicates.Orient2d(pts[lBot], pts[rBot], pts[lBotCw]);
                    if (oL < 0) {
                        gLBot = NextGhost(flatV, flatH, gLBot, inf);
                        GhostInfo(flatV, gLBot, inf, out lBot, out lBotCw, out _, out _, out _);
                        continue;
                    }
                    int oR = ExactPredicates.Orient2d(pts[lBot], pts[rBot], pts[rBotCcw]);
                    if (oR < 0) {
                        gRBot = gRBotPrev;
                        GhostInfo(flatV, gRBot, inf, out rBot, out _, out _, out _, out _);
                        gRBotPrev = PrevGhost(flatV, flatH, gRBot, inf);
                        GhostInfo(flatV, gRBotPrev, inf, out rBotCcw, out _, out _, out _, out _);
                        continue;
                    }
                    break;
                }

                // Upper common tangent R_top -> L_top (all of A U B lies on or to the left of R_top -> L_top).
                int gLTop = gLStart, gRTop = gRStart;
                GhostInfo(flatV, gLTop, inf, out lTop, out _, out _, out _, out _);
                int gLTopPrev = PrevGhost(flatV, flatH, gLTop, inf);
                GhostInfo(flatV, gLTopPrev, inf, out int lTopCcw, out _, out _, out _, out _);
                GhostInfo(flatV, gRTop, inf, out rTop, out int rTopCw, out _, out _, out _);

                while (true) {
                    if (++work > seamLimit) {
                        hitSeamFallback = true;
                        return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                    }
                    int oL = ExactPredicates.Orient2d(pts[rTop], pts[lTop], pts[lTopCcw]);
                    if (oL < 0) {
                        gLTop = gLTopPrev;
                        GhostInfo(flatV, gLTop, inf, out lTop, out _, out _, out _, out _);
                        gLTopPrev = PrevGhost(flatV, flatH, gLTop, inf);
                        GhostInfo(flatV, gLTopPrev, inf, out lTopCcw, out _, out _, out _, out _);
                        continue;
                    }
                    int oR = ExactPredicates.Orient2d(pts[rTop], pts[lTop], pts[rTopCw]);
                    if (oR < 0) {
                        gRTop = NextGhost(flatV, flatH, gRTop, inf);
                        GhostInfo(flatV, gRTop, inf, out rTop, out rTopCw, out _, out _, out _);
                        continue;
                    }
                    break;
                }

                allLeftDeleted = (gLBot == gLTop);
                allRightDeleted = (gRBot == gRTop);
                if (!allRightDeleted) {
                    GhostInfo(flatV, gRBotPrev, inf, out _, out _, out _, out _, out eRBelowToInf);
                    GhostInfo(flatV, gRTop, inf, out _, out _, out eInfToRAbove, out _, out _);
                }
                if (!allLeftDeleted) {
                    GhostInfo(flatV, gLBot, inf, out _, out _, out eInfToLBelow, out _, out _);
                    GhostInfo(flatV, gLTopPrev, inf, out _, out _, out _, out _, out eLAboveToInf);
                }

                freeSlots.Add(left.SpareCursor);
                freeSlots.Add(left.SpareCursor + 1);

                int g = gRBot;
                if (allRightDeleted) {
                    do {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out _, out int b, out _, out int eHull, out int eNext);
                        int nextG = (int)((uint)flatH[eNext] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, b, flatH[eHull], 0);
                        AppendBoundary(ref rightHead, ref rightTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = nextG;
                    } while (g != gRBot);
                } else {
                    while (g != gRTop) {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out _, out int b, out _, out int eHull, out int eNext);
                        int nextG = (int)((uint)flatH[eNext] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, b, flatH[eHull], 0);
                        AppendBoundary(ref rightHead, ref rightTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = nextG;
                    }
                }

                int startG = PrevGhost(flatV, flatH, gLBot, inf);
                g = startG;
                if (allLeftDeleted) {
                    do {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out int a, out _, out int ePrev, out int eHull, out _);
                        int prevG = (int)((uint)flatH[ePrev] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, a, flatH[eHull], 0);
                        AppendBoundary(ref leftHead, ref leftTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = prevG;
                    } while (g != startG);
                } else {
                    while (g != gLTopPrev) {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        GhostInfo(flatV, g, inf, out int a, out _, out int ePrev, out int eHull, out _);
                        int prevG = (int)((uint)flatH[ePrev] / 3u);
                        int id = AddBoundary(bV, bTwin, bNext, bSpur, flatH, a, flatH[eHull], 0);
                        AppendBoundary(ref leftHead, ref leftTail, bNext, id);
                        flatV[3 * g] = -1; flatV[3 * g + 1] = -1; flatV[3 * g + 2] = -1;
                        freeSlots.Add(g);
                        g = prevG;
                    }
                }
            }

            if (allLeftDeleted && allRightDeleted) {
                Debug.Assert(false, "Dwyer zipper cannot delete all ghosts on both sides when combined input has area.");
                hitSeamFallback = true;
                return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
            }

            // 5. Emit lower hull ghost gLow = (inf, rBot, lBot).
            int gLow = Pop(freeSlots);
            int lowB = 3 * gLow;
            flatV[lowB] = inf;
            flatV[lowB + 1] = rBot;
            flatV[lowB + 2] = lBot;
            if (!allRightDeleted) {
                flatH[lowB] = eRBelowToInf; flatH[eRBelowToInf] = lowB;
            }
            if (!allLeftDeleted) {
                flatH[lowB + 2] = eInfToLBelow; flatH[eInfToLBelow] = lowB + 2;
            }

            int curL = lBot, curR = rBot;
            int baseOutsideHe = lowB + 1; // rBot -> lBot

            // 6. Rising seam zipper (Guibas & Stolfi 1985 §9.2; Dwyer 1987).
            while (leftHead >= 0 || rightHead >= 0) {
                if (++work > seamLimit) {
                    hitSeamFallback = true;
                    return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                }

                // Prune non-Delaunay right triangles along rightHead (strict InCircle > 0).
                bool rightValid = false;
                int rCand = -1;
                while (rightHead >= 0) {
                    int cur = rightHead;
                    int r1 = bV[cur];
                    if (ExactPredicates.Orient2d(pts[curL], pts[curR], pts[r1]) <= 0) break;
                    int rHe = bTwin[cur];
                    if (bSpur[cur] != 0 || rHe < 0) { rightValid = true; rCand = r1; break; }
                    int tR = (int)((uint)rHe / 3u);
                    if (IsGhostSlot(flatV, tR, inf)) { rightValid = true; rCand = r1; break; }
                    int rNext = NextHe(rHe), rPrev = PrevHe(rHe);
                    int r2 = flatV[rPrev];
                    if (ExactPredicates.InCircle(pts[curL], pts[curR], pts[r1], pts[r2]) > 0) {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        int tw1 = flatH[rNext];
                        int n1;
                        if (tw1 >= 0) {
                            n1 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, r2, tw1, 0);
                        } else {
                            int p1 = -tw1 - 1;
                            n1 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, r2, -(p1 + 1), 1);
                            bTwin[p1] = -(n1 + 1);
                            bSpur[p1] = 1;
                        }
                        int tw2 = flatH[rPrev];
                        int n2;
                        if (tw2 >= 0) {
                            n2 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, r1, tw2, 0);
                        } else {
                            int p2 = -tw2 - 1;
                            n2 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, r1, -(p2 + 1), 1);
                            bTwin[p2] = -(n2 + 1);
                            bSpur[p2] = 1;
                        }
                        bNext[n1] = n2;
                        bNext[n2] = bNext[cur];
                        rightHead = n1;
                        flatV[3 * tR] = -1;
                        freeSlots.Add(tR);
                    } else {
                        rightValid = true;
                        rCand = r1;
                        break;
                    }
                }

                // Prune non-Delaunay left triangles along leftHead (strict InCircle > 0).
                bool leftValid = false;
                int lCand = -1;
                while (leftHead >= 0) {
                    int cur = leftHead;
                    int l1 = bV[cur];
                    if (ExactPredicates.Orient2d(pts[curL], pts[curR], pts[l1]) <= 0) break;
                    int lHe = bTwin[cur];
                    if (bSpur[cur] != 0 || lHe < 0) { leftValid = true; lCand = l1; break; }
                    int tL = (int)((uint)lHe / 3u);
                    if (IsGhostSlot(flatV, tL, inf)) { leftValid = true; lCand = l1; break; }
                    int lNext = NextHe(lHe), lPrev = PrevHe(lHe);
                    int l2 = flatV[lPrev];
                    if (ExactPredicates.InCircle(pts[curL], pts[curR], pts[l1], pts[l2]) > 0) {
                        if (++work > seamLimit) {
                            hitSeamFallback = true;
                            return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                        }
                        int tw1 = flatH[lPrev];
                        int n1;
                        if (tw1 >= 0) {
                            n1 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, l2, tw1, 0);
                        } else {
                            int p1 = -tw1 - 1;
                            n1 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, l2, -(p1 + 1), 1);
                            bTwin[p1] = -(n1 + 1);
                            bSpur[p1] = 1;
                        }
                        int tw2 = flatH[lNext];
                        int n2;
                        if (tw2 >= 0) {
                            n2 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, l1, tw2, 0);
                        } else {
                            int p2 = -tw2 - 1;
                            n2 = AddBoundary(bV, bTwin, bNext, bSpur, flatH, l1, -(p2 + 1), 1);
                            bTwin[p2] = -(n2 + 1);
                            bSpur[p2] = 1;
                        }
                        bNext[n1] = n2;
                        bNext[n2] = bNext[cur];
                        leftHead = n1;
                        flatV[3 * tL] = -1;
                        freeSlots.Add(tL);
                    } else {
                        leftValid = true;
                        lCand = l1;
                        break;
                    }
                }

                if (!leftValid && !rightValid) {
                    Debug.Assert(false, "Dwyer zipper reached unreachable state with non-empty chains and no valid candidate.");
                    hitSeamFallback = true;
                    return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
                }

                bool pickLeft;
                if (!rightValid) {
                    pickLeft = true;
                } else if (!leftValid) {
                    pickLeft = false;
                } else {
                    int s = ExactPredicates.InCircle(pts[curL], pts[curR], pts[lCand], pts[rCand]);
                    // Strict Delaunay: pick left iff rCand is strictly outside (curL, curR, lCand),
                    // or on a cocircular tie (s == 0) break deterministically by global vertex index.
                    pickLeft = s < 0 || (s == 0 && lCand < rCand);
                }

                int slot = Pop(freeSlots);
                int tb = 3 * slot;
                if (pickLeft) {
                    int cur = leftHead;
                    leftHead = bNext[cur];
                    int tw = bTwin[cur];
                    flatV[tb] = curL;
                    flatV[tb + 1] = curR;
                    flatV[tb + 2] = lCand;
                    flatH[tb] = baseOutsideHe; flatH[baseOutsideHe] = tb;
                    if (tw >= 0) {
                        flatH[tb + 2] = tw; flatH[tw] = tb + 2;
                    } else {
                        bTwin[-tw - 1] = tb + 2;
                    }
                    baseOutsideHe = tb + 1; // curR -> lCand
                    curL = lCand;
                } else {
                    int cur = rightHead;
                    rightHead = bNext[cur];
                    int tw = bTwin[cur];
                    flatV[tb] = curL;
                    flatV[tb + 1] = curR;
                    flatV[tb + 2] = rCand;
                    flatH[tb] = baseOutsideHe; flatH[baseOutsideHe] = tb;
                    if (tw >= 0) {
                        flatH[tb + 1] = tw; flatH[tw] = tb + 1;
                    } else {
                        bTwin[-tw - 1] = tb + 1;
                    }
                    baseOutsideHe = tb + 2; // rCand -> curL
                    curR = rCand;
                }
            }

            if (curL != lTop || curR != rTop || freeSlots.Count != 1) {
                Debug.Assert(false, "Dwyer zipper ended with mismatched tangent endpoints or spare slot count.");
                hitSeamFallback = true;
                return BuildSubtreeSerial(pts, perm, cut.Lo, cut.Hi, flatV, flatH, globalVertex, inf, cancellationToken);
            }

            // 7. Close upper hull ghost gHigh = (inf, lTop, rTop).
            int gHigh = Pop(freeSlots);
            int highB = 3 * gHigh;
            flatV[highB] = inf;
            flatV[highB + 1] = lTop;
            flatV[highB + 2] = rTop;
            if (allLeftDeleted) {
                flatH[highB] = lowB + 2; flatH[lowB + 2] = highB;
            } else {
                flatH[highB] = eLAboveToInf; flatH[eLAboveToInf] = highB;
            }
            flatH[highB + 1] = baseOutsideHe; flatH[baseOutsideHe] = highB + 1;
            if (allRightDeleted) {
                flatH[highB + 2] = lowB; flatH[lowB] = highB + 2;
            } else {
                flatH[highB + 2] = eInfToRAbove; flatH[eInfToRAbove] = highB + 2;
            }

            int addedSlots = (left.HasArea ? 0 : 2 * left.Chain.Length - 2)
                + (right.HasArea ? 0 : 2 * right.Chain.Length - 2) + 2;
            int outSpareCursor = right.HasArea
                ? right.SpareCursor
                : right.SpareCursor + (2 * right.Chain.Length - 2);
            return new SubtreeNode(cut.Lo, cut.Hi, true, gLow, left.LiveSlots + right.LiveSlots + addedSlots,
                outSpareCursor, right.SpareEnd);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Pop(List<int> stack)
        {
            int last = stack.Count - 1;
            int val = stack[last];
            stack.RemoveAt(last);
            return val;
        }

        /// <summary>
        /// Strict lexicographic cut order: <c>(x, y, inputIndex)</c> for vertical cuts (<paramref name="axisX"/> = true)
        /// and <c>(y, x, inputIndex)</c> for horizontal cuts (<paramref name="axisX"/> = false).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool LessCut(Vector2d[] pts, int a, int b, bool axisX)
        {
            if (axisX) {
                double ax = pts[a].x, bx = pts[b].x;
                if (ax != bx) return ax < bx;
                double ay = pts[a].y, by = pts[b].y;
                if (ay != by) return ay < by;
                return a < b;
            } else {
                double ay = pts[a].y, by = pts[b].y;
                if (ay != by) return ay < by;
                double ax = pts[a].x, bx = pts[b].x;
                if (ax != bx) return ax < bx;
                return a < b;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static void SortByCutX(Vector2d[] pts, int[] idx, int lo, int hi)
        {
            while (lo < hi) {
                if (hi - lo <= 16) {
                    for (int i = lo + 1; i <= hi; ++i) {
                        int key = idx[i], j = i - 1;
                        while (j >= lo && LessCut(pts, key, idx[j], axisX: true)) {
                            idx[j + 1] = idx[j];
                            --j;
                        }
                        idx[j + 1] = key;
                    }
                    return;
                }
                int mid = lo + ((hi - lo) >> 1);
                if (LessCut(pts, idx[mid], idx[lo], axisX: true)) { int t = idx[mid]; idx[mid] = idx[lo]; idx[lo] = t; }
                if (LessCut(pts, idx[hi], idx[lo], axisX: true)) { int t = idx[hi]; idx[hi] = idx[lo]; idx[lo] = t; }
                if (LessCut(pts, idx[hi], idx[mid], axisX: true)) { int t = idx[hi]; idx[hi] = idx[mid]; idx[mid] = t; }
                int piv = idx[mid];
                int i2 = lo, j2 = hi;
                while (i2 <= j2) {
                    while (LessCut(pts, idx[i2], piv, axisX: true)) ++i2;
                    while (LessCut(pts, piv, idx[j2], axisX: true)) --j2;
                    if (i2 <= j2) {
                        int t = idx[i2]; idx[i2] = idx[j2]; idx[j2] = t;
                        ++i2; --j2;
                    }
                }
                if (j2 - lo < hi - i2) {
                    if (lo < j2) SortByCutX(pts, idx, lo, j2);
                    lo = i2;
                } else {
                    if (i2 < hi) SortByCutX(pts, idx, i2, hi);
                    hi = j2;
                }
            }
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
