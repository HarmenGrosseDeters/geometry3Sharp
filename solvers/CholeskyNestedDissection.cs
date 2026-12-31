// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

// CholeskyNestedDissection: this file holds Order(), the graph build, one bisection step and the leaf ordering. Further parts:
//   CholeskyNestedDissection.Heaps.cs: the indexed max-heaps of the FM refinement
//   CholeskyNestedDissection.Multilevel.cs: patches, coarsening and the initial bisection
//   CholeskyNestedDissection.Separator.cs: edge cut refinement and the vertex separator
namespace g3
{
    /// <summary>
    /// Fill-reducing ordering strategy used by <see cref="SparseCholesky"/> and <see cref="SparseHermitianCholesky"/>.
    /// The default of a new solver is <see cref="NestedDissection"/> for at least 5000 blocks (n / BlockSize: a system of 2 unknowns
    /// per vertex built with BlockSize 1 counts each unknown) and
    /// <see cref="MinimumDegree"/> below, where minimum degree is as fast or faster; an ordering set explicitly is always used.
    /// </summary>
    public enum CholeskyOrdering
    {
        /// <summary>
        /// Approximate minimum degree ordering on the quotient graph (the default below 5000 blocks). Faster than nested
        /// dissection on small systems and on band-like (1D) systems of any size, and the ordering whose factor keeps
        /// <see cref="SparseCholesky.SolveLog"/> as accurate as Solve() on solutions that decay below the double range.
        /// </summary>
        MinimumDegree = 0,

        /// <summary>
        /// Deterministic patch-guided nested dissection with multilevel spectral/FM vertex-separator refinement and
        /// halo-aware local minimum degree on leaves (the default from 5000 blocks). Lower fill-in, fewer flops and a more
        /// balanced elimination tree on medium-to-large 2D/3D mesh systems.
        /// </summary>
        NestedDissection = 1
    }

    /// <summary> the default ordering of a new <see cref="SparseCholesky"/> or <see cref="SparseHermitianCholesky"/> </summary>
    internal static class CholeskyDefaultOrdering
    {
        /// <summary>
        /// blocks from which nested dissection is the default: below it minimum degree factorizes as fast or faster
        /// (benchmarks/SparseCholeskyBenchmark, compare=small: 2D grids break even at about 5000 unknowns)
        /// </summary>
        internal const int NestedDissectionMinBlocks = 5000;

        /// <summary>
        /// test switch: when set, the default of the solvers constructed in this asynchronous flow (and in the parallel
        /// loops it starts), eg inside a caller such as CrossField, to compare the results of both orderings
        /// </summary>
        internal static readonly AsyncLocal<CholeskyOrdering?> Override = new AsyncLocal<CholeskyOrdering?>();

        internal static CholeskyOrdering For(int blocks)
        {
            CholeskyOrdering? o = Override.Value;
            if (o.HasValue) return o.Value;
            return blocks >= NestedDissectionMinBlocks ? CholeskyOrdering.NestedDissection : CholeskyOrdering.MinimumDegree;
        }
    }

    /// <summary>
    /// Deterministic patch-guided nested dissection ordering for the symmetric block graph of <see cref="CholeskyAnalysis"/>.
    ///
    /// Written from published papers (no external code ported):
    /// - A. George, "Nested dissection of a regular finite element mesh", SIAM J. Numer. Anal. 1973.
    /// - A. Pothen, H. D. Simon, K.-P. Liou, "Partitioning sparse matrices with eigenvectors of graphs",
    ///   SIAM J. Matrix Anal. Appl. 1990 (Fiedler spectral bisection on the tiny coarsest graph).
    /// - G. Karypis, V. Kumar, "A fast and high quality multilevel scheme for partitioning irregular graphs",
    ///   SIAM J. Sci. Comput. 1998 (heavy-edge matching coarsening, greedy graph growing, FM edge/node refinement).
    /// - C. Ashcraft, J. W. H. Liu, "Robust ordering of sparse matrices using multisection", SIAM J. Matrix Anal. Appl. 1998
    ///   (bipartite minimum vertex cover separator extraction and halo-aware constrained minimum degree on leaves).
    /// - J. E. Hopcroft, R. M. Karp, "An n^(5/2) algorithm for maximum matchings in bipartite graphs", SIAM J. Comput. 1973.
    /// - B. Zarebavani et al., "Fast Sparse Matrix Permutation for Mesh-Based Direct Solvers", SIGGRAPH 2026
    ///   (single-coarsening greedy patch quotient graph for nested dissection + parallel independent subtrees).
    /// </summary>
    internal static partial class CholeskyNestedDissection
    {
        // Leaf size below which halo-aware local AMD orders the subgraph directly.
        internal const int LeafThreshold = 128;
        // Target patch size for single-coarsening patch quotient graph.
        internal const int PatchSize = 32;
        // Minimum subgraph size to use the precomputed patch quotient graph before falling back to fine multilevel HEM.
        internal const int PatchUseThreshold = 160;

        sealed class Subproblem
        {
            public int Id;
            public int[] Verts;
            public int OutPos;
        }

        sealed class LevelResult
        {
            public List<Subproblem> NextSubproblems;
            public List<Subproblem> NewLeaves;
        }

        // Reusable per-worker workspace for BisectSubproblem to eliminate per-subproblem O(nv) allocations.
        sealed class BisectWorkspace
        {
            public int[] Lxadj = new int[512];
            public int[] Ladj = new int[4096];
            public int[] ExtDeg = new int[512];
            public int[] CompId = new int[512];
            public int[] BfsQ = new int[512];
            public int[] Adj0 = new int[512];
            public int[] Adj1 = new int[512];
            public int[] LockStamp = new int[512];
            public int[] SepMark = new int[512];
            public int[] Pos0 = new int[512];
            public int[] Pos1 = new int[512];
            public int[] BIdx = new int[512];
            public byte[] Where = new byte[512];
            public int[] G2L = new int[0];
            public int[] G2LStamp = new int[0];
            public int G2LCurStamp = 0;
            public int Stamp = 0;

            public BisectWorkspace()
            {
                for (int i = 0; i < Pos0.Length; ++i) Pos0[i] = Pos1[i] = BIdx[i] = -1;
            }

            public void EnsureNv(int nv)
            {
                if (nv + 1 > Lxadj.Length) {
                    int cap = Math.Max(nv + 1, Lxadj.Length * 2);
                    Lxadj = new int[cap];
                }
                if (nv > ExtDeg.Length) {
                    int cap = Math.Max(nv, ExtDeg.Length * 2);
                    ExtDeg = new int[cap];
                    CompId = new int[cap];
                    BfsQ = new int[cap];
                    Adj0 = new int[cap];
                    Adj1 = new int[cap];
                    LockStamp = new int[cap];
                    SepMark = new int[cap];
                    Pos0 = new int[cap];
                    Pos1 = new int[cap];
                    BIdx = new int[cap];
                    Where = new byte[cap];
                    for (int i = 0; i < cap; ++i) Pos0[i] = Pos1[i] = BIdx[i] = -1;
                    Stamp = 0;
                }
            }

            public void EnsureEdges(int ne)
            {
                if (ne > Ladj.Length)
                    Ladj = new int[Math.Max(ne, Ladj.Length * 2)];
            }

            public void EnsureGlobalPatches(int numGlobalPatches)
            {
                if (numGlobalPatches > G2L.Length) {
                    G2L = new int[numGlobalPatches];
                    G2LStamp = new int[numGlobalPatches];
                    G2LCurStamp = 0;
                }
            }

            public int NextStamp()
            {
                if (++Stamp == int.MaxValue) {
                    Array.Clear(LockStamp, 0, LockStamp.Length);
                    Array.Clear(SepMark, 0, SepMark.Length);
                    Stamp = 1;
                }
                return Stamp;
            }
        }

        // Reusable per-worker workspace for flat-array halo-aware local AMD (zero per-leaf List<int> allocations).
        sealed class LeafWorkspace
        {
            public int[] HaloBuf = new int[256];
            public int[] AStart = new int[512];
            public int[] ALen = new int[512];
            public int[] AAdj = new int[4096];
            public int[] EHead = new int[512];
            public int[] EElem = new int[4096];
            public int[] ENext = new int[4096];
            public int[] LStart = new int[512];
            public int[] LLen = new int[512];
            public int[] LData = new int[8192];
            public bool[] Eliminated = new bool[512];
            public bool[] Absorbed = new bool[512];
            public int[] Degree = new int[512];
            public int[] BucketHead = new int[513];
            public int[] BNext = new int[512];
            public int[] BPrev = new int[512];
            public int[] Mark = new int[512];
            public int[] WFlag = new int[512];
            public int[] WVal = new int[512];

            public void EnsureNodeCapacity(int nv, int total)
            {
                if (total > EHead.Length) {
                    int cap = Math.Max(total, EHead.Length * 2);
                    EHead = new int[cap];
                    Eliminated = new bool[cap];
                    Mark = new int[cap];
                }
                if (total + 1 > BucketHead.Length)
                    BucketHead = new int[Math.Max(total + 1, BucketHead.Length * 2)];
                if (nv > AStart.Length) {
                    int cap = Math.Max(nv, AStart.Length * 2);
                    AStart = new int[cap];
                    ALen = new int[cap];
                    LStart = new int[cap];
                    LLen = new int[cap];
                    Absorbed = new bool[cap];
                    Degree = new int[cap];
                    BNext = new int[cap];
                    BPrev = new int[cap];
                    WFlag = new int[cap];
                    WVal = new int[cap];
                }
            }
        }

        /// <summary>
        /// Computes a deterministic nested-dissection block permutation of length n / blockSize.
        /// </summary>
        public static int[] Order(int n, int blockSize, int[] aColPtr, int[] aRow)
        {
            int nb = n / blockSize;
            int[] blockOrder = new int[nb];
            if (nb == 0) return blockOrder;
            if (nb == 1) { blockOrder[0] = 0; return blockOrder; }

            long ndT0 = FlattenDiag.Enabled ? FlattenDiag.Now() : 0;
            BuildBlockCsr(n, blockSize, aColPtr, aRow, out int[] xadj, out int[] adjncy);
            if (FlattenDiag.Enabled) FlattenDiag.RecordStep("nd_build_csr", FlattenDiag.ElapsedMs(ndT0));

            if (nb <= LeafThreshold) {
                int[] allVerts = new int[nb];
                int[] subId = new int[nb];
                int[] localId = new int[nb];
                for (int i = 0; i < nb; ++i) { allVerts[i] = i; subId[i] = 1; localId[i] = i; }
                OrderLeafHaloAmd(xadj, adjncy, subId, localId, 1, allVerts, blockOrder, 0, new LeafWorkspace());
                return blockOrder;
            }

            // Decompose into connected components in deterministic ascending min-vertex order.
            int[] compVisited = new int[nb];
            int[] queue = new int[nb];
            var frontier = new List<Subproblem>();
            var leaves = new List<Subproblem>();
            int nextSubId = 1;
            int outCursor = 0;

            for (int start = 0; start < nb; ++start) {
                if (compVisited[start] != 0) continue;
                if (xadj[start] == xadj[start + 1]) {
                    compVisited[start] = 1;
                    blockOrder[outCursor++] = start;
                    continue;
                }
                int qh = 0, qt = 0;
                compVisited[start] = 1;
                queue[qt++] = start;
                while (qh < qt) {
                    int u = queue[qh++];
                    for (int e = xadj[u]; e < xadj[u + 1]; ++e) {
                        int v = adjncy[e];
                        if (compVisited[v] == 0) {
                            compVisited[v] = 1;
                            queue[qt++] = v;
                        }
                    }
                }
                int[] verts = new int[qt];
                if (qt == nb) {
                    for (int i = 0; i < nb; ++i) verts[i] = i;
                } else {
                    Array.Copy(queue, 0, verts, 0, qt);
                    Array.Sort(verts);
                }
                var sub = new Subproblem { Id = nextSubId++, Verts = verts, OutPos = outCursor };
                outCursor += qt;
                if (qt <= LeafThreshold) leaves.Add(sub);
                else frontier.Add(sub);
                if (qt == nb) break;
            }

            int[] patchOf = null;
            int numGlobalPatches = 0;
            if (frontier.Count > 0) {
                int maxComp = 0;
                for (int i = 0; i < frontier.Count; ++i)
                    if (frontier[i].Verts.Length > maxComp) maxComp = frontier[i].Verts.Length;
                if (maxComp >= PatchUseThreshold) {
                    long tp = FlattenDiag.Enabled ? FlattenDiag.Now() : 0;
                    patchOf = BuildGreedyPatches(nb, xadj, adjncy, PatchSize, out numGlobalPatches);
                    if (FlattenDiag.Enabled) FlattenDiag.RecordStep("nd_patch_build", FlattenDiag.ElapsedMs(tp));
                }
            }

            int[] subIdMap = new int[nb];
            int[] localIdMap = new int[nb];
            var singleWs = new BisectWorkspace();

            while (frontier.Count > 0) {
                int fCount = frontier.Count;
                long tf = FlattenDiag.Enabled ? FlattenDiag.Now() : 0;
                if (fCount == 1) {
                    StampSubproblem(frontier[0], subIdMap, localIdMap);
                } else {
                    gParallel.ForRange(fCount, i => StampSubproblem(frontier[i], subIdMap, localIdMap));
                }

                var results = new LevelResult[fCount];
                if (fCount == 1) {
                    results[0] = BisectSubproblem(xadj, adjncy, patchOf, numGlobalPatches, subIdMap, localIdMap, frontier[0], blockOrder, singleWs);
                    if (FlattenDiag.Enabled) FlattenDiag.RecordStep("nd_top_serial", FlattenDiag.ElapsedMs(tf));
                } else {
                    gParallel.ForRange(fCount, () => new BisectWorkspace(), (i, ws) => {
                        results[i] = BisectSubproblem(xadj, adjncy, patchOf, numGlobalPatches, subIdMap, localIdMap, frontier[i], blockOrder, ws);
                    });
                    if (FlattenDiag.Enabled) FlattenDiag.RecordStep("nd_par_frontier", FlattenDiag.ElapsedMs(tf));
                }

                var nextFrontier = new List<Subproblem>();
                for (int i = 0; i < fCount; ++i) {
                    var res = results[i];
                    if (res.NextSubproblems != null) {
                        for (int k = 0; k < res.NextSubproblems.Count; ++k) {
                            var child = res.NextSubproblems[k];
                            child.Id = nextSubId++;
                            nextFrontier.Add(child);
                        }
                    }
                    if (res.NewLeaves != null) {
                        for (int k = 0; k < res.NewLeaves.Count; ++k) {
                            var leaf = res.NewLeaves[k];
                            leaf.Id = nextSubId++;
                            leaves.Add(leaf);
                        }
                    }
                }
                frontier = nextFrontier;
            }
            singleWs = null;

            if (leaves.Count > 0) {
                long tl = FlattenDiag.Enabled ? FlattenDiag.Now() : 0;
                int lCount = leaves.Count;
                if (lCount == 1) {
                    StampSubproblem(leaves[0], subIdMap, localIdMap);
                    OrderLeafHaloAmd(xadj, adjncy, subIdMap, localIdMap, leaves[0].Id, leaves[0].Verts, blockOrder, leaves[0].OutPos, new LeafWorkspace());
                } else {
                    gParallel.ForRange(lCount, i => StampSubproblem(leaves[i], subIdMap, localIdMap));
                    gParallel.ForRange(lCount, () => new LeafWorkspace(), (i, ws) => {
                        var leaf = leaves[i];
                        OrderLeafHaloAmd(xadj, adjncy, subIdMap, localIdMap, leaf.Id, leaf.Verts, blockOrder, leaf.OutPos, ws);
                    });
                }
                if (FlattenDiag.Enabled) FlattenDiag.RecordStep("nd_par_leaves", FlattenDiag.ElapsedMs(tl));
            }

            return blockOrder;
        }

        static void StampSubproblem(Subproblem sub, int[] subIdMap, int[] localIdMap)
        {
            int id = sub.Id;
            int[] verts = sub.Verts;
            for (int k = 0; k < verts.Length; ++k) {
                int v = verts[k];
                subIdMap[v] = id;
                localIdMap[v] = k;
            }
        }

        // Builds symmetric undirected CSR block graph with sorted, duplicate-free neighbor lists and no self-loops.
        static void BuildBlockCsr(int n, int B, int[] aColPtr, int[] aRow, out int[] xadj, out int[] adjncy)
        {
            int nb = n / B;
            xadj = new int[nb + 1];

            if (B == 1) {
                for (int c = 0; c < n; ++c) {
                    for (int q = aColPtr[c]; q < aColPtr[c + 1]; ++q) {
                        int r = aRow[q];
                        if (r > c) {
                            xadj[c + 1]++;
                            xadj[r + 1]++;
                        }
                    }
                }
                for (int i = 0; i < nb; ++i) xadj[i + 1] += xadj[i];
                adjncy = new int[xadj[nb]];
                int[] next = (int[])xadj.Clone();
                for (int c = 0; c < n; ++c) {
                    for (int q = aColPtr[c]; q < aColPtr[c + 1]; ++q) {
                        int r = aRow[q];
                        if (r > c) {
                            adjncy[next[c]++] = r;
                            adjncy[next[r]++] = c;
                        }
                    }
                }
                return;
            }

            // General B > 1: since aRow[q] >= c, bi != bj implies bi > bj. Deduplicate per block bj in O(nnz(A)).
            int[] mark = new int[nb];
            for (int i = 0; i < nb; ++i) mark[i] = -1;
            for (int bj = 0; bj < nb; ++bj) {
                int c0 = bj * B, c1 = c0 + B;
                for (int c = c0; c < c1; ++c) {
                    for (int q = aColPtr[c]; q < aColPtr[c + 1]; ++q) {
                        int bi = aRow[q] / B;
                        if (bi > bj && mark[bi] != bj) {
                            mark[bi] = bj;
                            xadj[bj + 1]++;
                            xadj[bi + 1]++;
                        }
                    }
                }
            }
            for (int i = 0; i < nb; ++i) xadj[i + 1] += xadj[i];
            adjncy = new int[xadj[nb]];
            int[] nextB = (int[])xadj.Clone();
            for (int i = 0; i < nb; ++i) mark[i] = -1;
            for (int bj = 0; bj < nb; ++bj) {
                int c0 = bj * B, c1 = c0 + B;
                int upperStart = nextB[bj];
                for (int c = c0; c < c1; ++c) {
                    for (int q = aColPtr[c]; q < aColPtr[c + 1]; ++q) {
                        int bi = aRow[q] / B;
                        if (bi > bj && mark[bi] != bj) {
                            mark[bi] = bj;
                            adjncy[nextB[bj]++] = bi;
                            adjncy[nextB[bi]++] = bj;
                        }
                    }
                }
                int upperLen = nextB[bj] - upperStart;
                if (upperLen > 1) {
                    if (upperLen <= 32) {
                        for (int i = upperStart + 1; i < upperStart + upperLen; ++i) {
                            int v = adjncy[i], j = i - 1;
                            while (j >= upperStart && adjncy[j] > v) { adjncy[j + 1] = adjncy[j]; j--; }
                            adjncy[j + 1] = v;
                        }
                    } else {
                        Array.Sort(adjncy, upperStart, upperLen);
                    }
                }
            }
        }

        // Processes one ND subproblem using the reusable thread-local BisectWorkspace.
        static LevelResult BisectSubproblem(
            int[] xadj, int[] adjncy, int[] patchOf, int numGlobalPatches,
            int[] subIdMap, int[] localIdMap,
            Subproblem sub, int[] blockOrder, BisectWorkspace ws)
        {
            var result = new LevelResult();
            int id = sub.Id;
            int[] verts = sub.Verts;
            int nv = verts.Length;

            ws.EnsureNv(nv);
            int[] lxadj = ws.Lxadj;
            int[] extDeg = ws.ExtDeg;

            lxadj[0] = 0;
            for (int i = 0; i < nv; ++i) {
                int gv = verts[i];
                int inDeg = 0, outDeg = 0;
                for (int e = xadj[gv]; e < xadj[gv + 1]; ++e) {
                    if (subIdMap[adjncy[e]] == id) inDeg++;
                    else outDeg++;
                }
                lxadj[i + 1] = lxadj[i] + inDeg;
                extDeg[i] = outDeg;
            }
            int ne = lxadj[nv];
            ws.EnsureEdges(ne);
            int[] ladj = ws.Ladj;
            for (int i = 0; i < nv; ++i) {
                int gv = verts[i];
                int w = lxadj[i];
                for (int e = xadj[gv]; e < xadj[gv + 1]; ++e) {
                    int gu = adjncy[e];
                    if (subIdMap[gu] == id) ladj[w++] = localIdMap[gu];
                }
            }

            // Check connectivity: if disconnected, split cleanly into components without adding a separator.
            int[] compId = ws.CompId;
            int[] bfsQ = ws.BfsQ;
            Array.Clear(compId, 0, nv);
            int numComps = 0;
            var compSizes = new List<int>(4);
            for (int i = 0; i < nv; ++i) {
                if (compId[i] != 0) continue;
                numComps++;
                int cid = numComps;
                int qh = 0, qt = 0;
                compId[i] = cid;
                bfsQ[qt++] = i;
                while (qh < qt) {
                    int u = bfsQ[qh++];
                    for (int e = lxadj[u]; e < lxadj[u + 1]; ++e) {
                        int v = ladj[e];
                        if (compId[v] == 0) { compId[v] = cid; bfsQ[qt++] = v; }
                    }
                }
                compSizes.Add(qt);
                if (qt == nv) break;
            }

            if (numComps > 1) {
                int[][] compVerts = new int[numComps][];
                int[] compWrite = new int[numComps];
                for (int c = 0; c < numComps; ++c) compVerts[c] = new int[compSizes[c]];
                for (int i = 0; i < nv; ++i) {
                    int c = compId[i] - 1;
                    compVerts[c][compWrite[c]++] = verts[i];
                }
                int cursor = sub.OutPos;
                for (int c = 0; c < numComps; ++c) {
                    int sz = compSizes[c];
                    AddChild(result, compVerts[c], cursor, blockOrder);
                    cursor += sz;
                }
                return result;
            }

            // Connected subgraph with nv > LeafThreshold: compute edge-cut bipartition into ws.Where[0..nv).
            bool highQuality = nv >= 1024;
            byte[] side = ws.Where;
            int[] bndCandidates = null;
            int bndCandCount = 0;
            bool usedPatches = false;
            if (patchOf != null && nv >= PatchUseThreshold)
                usedPatches = BipartitionViaPatches(nv, verts, lxadj, ladj, patchOf, numGlobalPatches, side, highQuality, ws, out bndCandidates, out bndCandCount);
            if (!usedPatches) {
                int[] unitW = new int[nv];
                for (int i = 0; i < nv; ++i) unitW[i] = 1;
                int[] unitEw = new int[ne];
                for (int e = 0; e < ne; ++e) unitEw[e] = 1;
                byte[] fineSide = MultilevelBipartition(nv, lxadj, ladj, unitW, unitEw, highQuality);
                Array.Copy(fineSide, 0, side, 0, nv);
            }

            // Extract minimum-cardinality vertex separator S from the cut edges via Hopcroft-Karp + Konig's theorem.
            ExtractMinVertexSeparator(nv, lxadj, ladj, side, bndCandidates, bndCandCount, ws,
                out int w0, out int w1, out int wS, out int[] sepInit);

            // Refine S directly on the fine graph via O(|S|)-pass two-sided FM vertex-separator refinement.
            int fmPasses = highQuality ? 4 : 2;
            if (wS > 0 && (w0 > 0 || w1 > 0))
                RefineVertexSeparatorFM(nv, lxadj, ladj, side, sepInit, fmPasses, ws, ref w0, ref w1, ref wS);

            if (wS == 0 || wS == nv || ((w0 == 0 || w1 == 0) && wS >= nv / 2) ||
                (nv <= 512 && wS > (int)(((long)nv * 3) / 5)) || wS > (int)(((long)nv * 3) / 4)) {
                if (result.NewLeaves == null) result.NewLeaves = new List<Subproblem>();
                result.NewLeaves.Add(new Subproblem { Verts = verts, OutPos = sub.OutPos });
                return result;
            }

            int[] vertsA = w0 > 0 ? new int[w0] : null;
            int[] vertsB = w1 > 0 ? new int[w1] : null;
            int[] sepLocal = new int[wS];
            int ia = 0, ib = 0, isep = 0;
            for (int i = 0; i < nv; ++i) {
                byte wh = side[i];
                if (wh == 0) vertsA[ia++] = verts[i];
                else if (wh == 1) vertsB[ib++] = verts[i];
                else sepLocal[isep++] = i;
            }

            if (wS > 1) {
                Array.Sort(sepLocal, (a, b) => {
                    int c = extDeg[a].CompareTo(extDeg[b]);
                    return c != 0 ? c : verts[a].CompareTo(verts[b]);
                });
            }
            int sepPos = sub.OutPos + w0 + w1;
            for (int k = 0; k < wS; ++k)
                blockOrder[sepPos + k] = verts[sepLocal[k]];

            if (w0 > 0) AddChild(result, vertsA, sub.OutPos, blockOrder);
            if (w1 > 0) AddChild(result, vertsB, sub.OutPos + w0, blockOrder);
            return result;
        }

        static void AddChild(LevelResult result, int[] verts, int outPos, int[] blockOrder)
        {
            if (verts.Length == 1) {
                blockOrder[outPos] = verts[0];
            } else if (verts.Length <= LeafThreshold) {
                if (result.NewLeaves == null) result.NewLeaves = new List<Subproblem>();
                result.NewLeaves.Add(new Subproblem { Verts = verts, OutPos = outPos });
            } else {
                if (result.NextSubproblems == null) result.NextSubproblems = new List<Subproblem>();
                result.NextSubproblems.Add(new Subproblem { Verts = verts, OutPos = outPos });
            }
        }

        // Flat-array halo-aware local AMD (constrained minimum degree on a leaf subgraph with non-eliminable
        // ancestor-separator halo nodes; Ashcraft & Liu 1998 / Amestoy-Davis-Duff 1996).
        static void OrderLeafHaloAmd(
            int[] xadj, int[] adjncy,
            int[] subIdMap, int[] localIdMap,
            int leafId, int[] verts,
            int[] blockOrder, int outPos,
            LeafWorkspace ws)
        {
            int nv = verts.Length;
            if (nv == 0) return;
            if (nv == 1) { blockOrder[outPos] = verts[0]; return; }

            int haloRawCount = 0;
            int totalAdj = 0;
            for (int i = 0; i < nv; ++i) {
                int gv = verts[i];
                int deg = xadj[gv + 1] - xadj[gv];
                totalAdj += deg;
                for (int e = xadj[gv]; e < xadj[gv + 1]; ++e) {
                    int gu = adjncy[e];
                    if (subIdMap[gu] != leafId) {
                        if (haloRawCount == ws.HaloBuf.Length) Array.Resize(ref ws.HaloBuf, ws.HaloBuf.Length * 2);
                        ws.HaloBuf[haloRawCount++] = gu;
                    }
                }
            }

            int nHalo = 0;
            int[] haloIds = ws.HaloBuf;
            if (haloRawCount > 0) {
                Array.Sort(haloIds, 0, haloRawCount);
                for (int i = 0; i < haloRawCount; ++i) {
                    if (nHalo == 0 || haloIds[i] != haloIds[nHalo - 1])
                        haloIds[nHalo++] = haloIds[i];
                }
            }

            int total = nv + nHalo;
            ws.EnsureNodeCapacity(nv, total);
            if (totalAdj > ws.AAdj.Length) ws.AAdj = new int[Math.Max(totalAdj, ws.AAdj.Length * 2)];

            int[] aStart = ws.AStart, aLen = ws.ALen, aAdj = ws.AAdj;
            int aCursor = 0;
            for (int i = 0; i < nv; ++i) {
                int gv = verts[i];
                aStart[i] = aCursor;
                for (int e = xadj[gv]; e < xadj[gv + 1]; ++e) {
                    int gu = adjncy[e];
                    if (subIdMap[gu] == leafId) aAdj[aCursor++] = localIdMap[gu];
                    else aAdj[aCursor++] = nv + Array.BinarySearch(haloIds, 0, nHalo, gu);
                }
                aLen[i] = aCursor - aStart[i];
            }

            int[] eHead = ws.EHead;
            bool[] eliminated = ws.Eliminated;
            bool[] absorbed = ws.Absorbed;
            int[] degree = ws.Degree;
            int[] bucketHead = ws.BucketHead;
            int[] bnext = ws.BNext;
            int[] bprev = ws.BPrev;
            int[] mark = ws.Mark;
            int[] wFlag = ws.WFlag;
            int[] wVal = ws.WVal;
            int[] lStart = ws.LStart;
            int[] lLen = ws.LLen;

            for (int i = 0; i < total; ++i) { eHead[i] = -1; eliminated[i] = false; mark[i] = -1; }
            for (int d = 0; d <= total; ++d) bucketHead[d] = -1;
            for (int i = 0; i < nv; ++i) { absorbed[i] = false; wFlag[i] = -1; }

            for (int i = nv - 1; i >= 0; --i) {
                int d = aLen[i];
                if (d > total) d = total;
                degree[i] = d;
                bprev[i] = -1;
                bnext[i] = bucketHead[d];
                if (bucketHead[d] >= 0) bprev[bucketHead[d]] = i;
                bucketHead[d] = i;
            }

            int lTop = 0;
            int eTop = 0;
            int minDeg = 0;

            for (int k = 0; k < nv; ++k) {
                while (bucketHead[minDeg] < 0) minDeg++;
                int p = bucketHead[minDeg];
                if (bprev[p] >= 0) bnext[bprev[p]] = bnext[p]; else bucketHead[degree[p]] = bnext[p];
                if (bnext[p] >= 0) bprev[bnext[p]] = bprev[p];

                blockOrder[outPos + k] = verts[p];
                eliminated[p] = true;

                int lpStart = lTop;
                mark[p] = k;

                int ap0 = aStart[p], apEnd = ap0 + aLen[p];
                for (int t = ap0; t < apEnd; ++t) {
                    int a = aAdj[t];
                    if (!eliminated[a] && mark[a] != k) {
                        mark[a] = k;
                        if (lTop == ws.LData.Length) Array.Resize(ref ws.LData, ws.LData.Length * 2);
                        ws.LData[lTop++] = a;
                    }
                }
                for (int node = eHead[p]; node != -1; node = ws.ENext[node]) {
                    int e = ws.EElem[node];
                    if (absorbed[e]) continue;
                    int le0 = lStart[e], leEnd = le0 + lLen[e];
                    for (int q = le0; q < leEnd; ++q) {
                        int a = ws.LData[q];
                        if (!eliminated[a] && mark[a] != k) {
                            mark[a] = k;
                            if (lTop == ws.LData.Length) Array.Resize(ref ws.LData, ws.LData.Length * 2);
                            ws.LData[lTop++] = a;
                        }
                    }
                    absorbed[e] = true;
                }
                eHead[p] = -1;
                int lpLen = lTop - lpStart;
                lStart[p] = lpStart;
                lLen[p] = lpLen;

                int[] lData = ws.LData;
                for (int t = lpStart; t < lTop; ++t) {
                    int i = lData[t];
                    for (int node = eHead[i]; node != -1; node = ws.ENext[node]) {
                        int e = ws.EElem[node];
                        if (absorbed[e]) continue;
                        if (wFlag[e] != k) { wFlag[e] = k; wVal[e] = lLen[e]; }
                        wVal[e]--;
                    }
                }

                int remainingTotal = total - k - 1;
                for (int t = lpStart; t < lTop; ++t) {
                    int i = lData[t];
                    int prev = -1, cur = eHead[i], ext = 0;
                    while (cur != -1) {
                        int next = ws.ENext[cur];
                        int e = ws.EElem[cur];
                        if (absorbed[e]) {
                            if (prev < 0) eHead[i] = next; else ws.ENext[prev] = next;
                        } else if (wVal[e] <= 0) {
                            absorbed[e] = true;
                            if (prev < 0) eHead[i] = next; else ws.ENext[prev] = next;
                        } else {
                            ext += wVal[e];
                            prev = cur;
                        }
                        cur = next;
                    }
                    if (eTop == ws.EElem.Length) {
                        int nc = ws.EElem.Length * 2;
                        Array.Resize(ref ws.EElem, nc);
                        Array.Resize(ref ws.ENext, nc);
                    }
                    ws.EElem[eTop] = p;
                    ws.ENext[eTop] = eHead[i];
                    eHead[i] = eTop++;

                    if (i >= nv) continue;

                    int ai0 = aStart[i], aiEnd = ai0 + aLen[i], wPos = ai0;
                    for (int q = ai0; q < aiEnd; ++q) {
                        int a = aAdj[q];
                        if (!eliminated[a] && mark[a] != k) aAdj[wPos++] = a;
                    }
                    int newAiLen = wPos - ai0;
                    aLen[i] = newAiLen;

                    int d = Math.Min(remainingTotal, Math.Min(degree[i] + lpLen - 1, newAiLen + lpLen - 1 + ext));
                    if (d < 0) d = 0;
                    if (d != degree[i]) {
                        if (bprev[i] >= 0) bnext[bprev[i]] = bnext[i]; else bucketHead[degree[i]] = bnext[i];
                        if (bnext[i] >= 0) bprev[bnext[i]] = bprev[i];
                        degree[i] = d;
                        bprev[i] = -1;
                        bnext[i] = bucketHead[d];
                        if (bucketHead[d] >= 0) bprev[bucketHead[d]] = i;
                        bucketHead[d] = i;
                    }
                    if (d < minDeg) minDeg = d;
                }
            }
        }
    }
}
