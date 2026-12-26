// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

// Nested dissection: patches, coarsening and the initial bisection
namespace g3
{
    internal static partial class CholeskyNestedDissection
    {
        // Single-coarsening deterministic greedy BFS patching (inspired by Zarebavani et al., SIGGRAPH 2026).
        static int[] BuildGreedyPatches(int nb, int[] xadj, int[] adjncy, int targetSize, out int numPatches)
        {
            int[] patchOf = new int[nb];
            for (int i = 0; i < nb; ++i) patchOf[i] = -1;

            int[] bfsQ = new int[targetSize + 8];
            int[] frontierQ = new int[nb];
            bool[] inFrontier = new bool[nb];
            int fh = 0, ft = 0;
            int nextUnassigned = 0;

            var patchSizes = new List<int>(nb / targetSize + 16);
            var patchMembersPtr = new List<int>(nb / targetSize + 16);
            int[] patchMembers = new int[nb];
            int memberCursor = 0;

            while (true) {
                int seed = -1;
                while (fh < ft) {
                    int cand = frontierQ[fh++];
                    if (patchOf[cand] == -1) { seed = cand; break; }
                }
                if (seed < 0) {
                    while (nextUnassigned < nb && patchOf[nextUnassigned] != -1) nextUnassigned++;
                    if (nextUnassigned >= nb) break;
                    seed = nextUnassigned++;
                }

                int pid = patchSizes.Count;
                patchMembersPtr.Add(memberCursor);
                int qh = 0, qt = 0;
                patchOf[seed] = pid;
                bfsQ[qt++] = seed;
                patchMembers[memberCursor++] = seed;

                while (qh < qt && qt < targetSize) {
                    int u = bfsQ[qh++];
                    for (int e = xadj[u]; e < xadj[u + 1]; ++e) {
                        int v = adjncy[e];
                        if (patchOf[v] == -1) {
                            patchOf[v] = pid;
                            bfsQ[qt++] = v;
                            patchMembers[memberCursor++] = v;
                            if (qt == targetSize) break;
                        }
                    }
                }
                for (int i = 0; i < qt; ++i) {
                    int u = bfsQ[i];
                    for (int e = xadj[u]; e < xadj[u + 1]; ++e) {
                        int v = adjncy[e];
                        if (patchOf[v] == -1 && !inFrontier[v]) {
                            inFrontier[v] = true;
                            frontierQ[ft++] = v;
                        }
                    }
                }
                patchSizes.Add(qt);
            }
            patchMembersPtr.Add(memberCursor);

            int rawPatches = patchSizes.Count;
            int minKeep = Math.Max(4, targetSize / 3);
            int[] nbrCount = new int[rawPatches];
            int[] nbrMark = new int[rawPatches];
            int[] touchedNbrs = new int[64];
            for (int p = 0; p < rawPatches; ++p) nbrMark[p] = -1;

            for (int pid = 0; pid < rawPatches; ++pid) {
                int sz = patchSizes[pid];
                if (sz == 0 || sz >= minKeep) continue;
                int pStart = patchMembersPtr[pid], pEnd = patchMembersPtr[pid + 1];
                int nTouched = 0;
                for (int t = pStart; t < pEnd; ++t) {
                    int u = patchMembers[t];
                    if (patchOf[u] != pid) continue;
                    for (int e = xadj[u]; e < xadj[u + 1]; ++e) {
                        int np = patchOf[adjncy[e]];
                        if (np == pid) continue;
                        if (nbrMark[np] != pid) {
                            nbrMark[np] = pid;
                            nbrCount[np] = 1;
                            if (nTouched == touchedNbrs.Length) Array.Resize(ref touchedNbrs, touchedNbrs.Length * 2);
                            touchedNbrs[nTouched++] = np;
                        } else {
                            nbrCount[np]++;
                        }
                    }
                }
                int bestNbr = -1, bestShared = -1, bestSize = int.MaxValue;
                for (int t = 0; t < nTouched; ++t) {
                    int np = touchedNbrs[t];
                    int sh = nbrCount[np], nsz = patchSizes[np];
                    if (sh > bestShared || (sh == bestShared && (nsz < bestSize || (nsz == bestSize && np < bestNbr)))) {
                        bestShared = sh; bestSize = nsz; bestNbr = np;
                    }
                }
                if (bestNbr >= 0) {
                    for (int t = pStart; t < pEnd; ++t) {
                        int u = patchMembers[t];
                        if (patchOf[u] == pid) patchOf[u] = bestNbr;
                    }
                    patchSizes[bestNbr] += sz;
                    patchSizes[pid] = 0;
                }
            }

            int[] remap = new int[rawPatches];
            numPatches = 0;
            for (int p = 0; p < rawPatches; ++p)
                remap[p] = patchSizes[p] > 0 ? numPatches++ : -1;
            for (int i = 0; i < nb; ++i)
                patchOf[i] = remap[patchOf[i]];
            return patchOf;
        }

        // Induces the weighted patch quotient graph in O(nv + |E_sub|) using a timestamped O(1) remap table,
        // bipartitions it with multilevel HEM + spectral/GGG + FM, lifts back to fine vertices, and emits only
        // vertices inside boundary patches (skipping ~85-90% of interior vertices for downstream separator steps).
        static bool BipartitionViaPatches(
            int nv, int[] verts, int[] lxadj, int[] ladj, int[] patchOf, int numGlobalPatches,
            byte[] sideOut, bool highQuality, BisectWorkspace ws,
            out int[] bndCandidates, out int bndCandCount)
        {
            bndCandidates = null;
            bndCandCount = 0;

            ws.EnsureGlobalPatches(numGlobalPatches);
            int[] g2l = ws.G2L;
            int[] g2lStamp = ws.G2LStamp;
            if (++ws.G2LCurStamp == int.MaxValue) {
                Array.Clear(g2lStamp, 0, numGlobalPatches);
                ws.G2LCurStamp = 1;
            }
            int curStamp = ws.G2LCurStamp;

            int[] v2p = ws.Adj0; // reuse workspace array (length >= nv)
            int np = 0;
            for (int i = 0; i < nv; ++i) {
                int gp = patchOf[verts[i]];
                int lp;
                if (g2lStamp[gp] != curStamp) {
                    g2lStamp[gp] = curStamp;
                    lp = np++;
                    g2l[gp] = lp;
                } else {
                    lp = g2l[gp];
                }
                v2p[i] = lp;
            }
            if (np < 6) return false;

            int[] pw = new int[np];
            for (int i = 0; i < nv; ++i) pw[v2p[i]]++;

            int[] pOff = new int[np + 1];
            for (int i = 0; i < np; ++i) pOff[i + 1] = pOff[i] + pw[i];
            int[] pNext = (int[])pOff.Clone();
            int[] pVerts = ws.Adj1; // reuse workspace array (length >= nv)
            for (int i = 0; i < nv; ++i) pVerts[pNext[v2p[i]]++] = i;

            int[] pxadj = new int[np + 1];
            var padjList = new List<int>(np * 6);
            var pewList = new List<int>(np * 6);
            int[] mark = new int[np];
            int[] slot = new int[np];
            for (int i = 0; i < np; ++i) mark[i] = -1;

            for (int p = 0; p < np; ++p) {
                pxadj[p] = padjList.Count;
                int start = padjList.Count;
                for (int t = pOff[p]; t < pOff[p + 1]; ++t) {
                    int u = pVerts[t];
                    for (int e = lxadj[u]; e < lxadj[u + 1]; ++e) {
                        int q = v2p[ladj[e]];
                        if (q == p) continue;
                        if (mark[q] != p) {
                            mark[q] = p;
                            slot[q] = padjList.Count;
                            padjList.Add(q);
                            pewList.Add(1);
                        } else {
                            pewList[slot[q]]++;
                        }
                    }
                }
                int len = padjList.Count - start;
                if (len > 1) SortPairedSlice(padjList, pewList, start, len);
            }
            pxadj[np] = padjList.Count;

            byte[] patchSide = MultilevelBipartition(np, pxadj, padjList.ToArray(), pw, pewList.ToArray(), highQuality);

            // Identify boundary patches (patches with at least one opposite-side neighbor patch).
            bool[] isBndPatch = new bool[np];
            int estBnd = 0;
            for (int p = 0; p < np; ++p) {
                byte ps = patchSide[p];
                for (int e = pxadj[p]; e < pxadj[p + 1]; ++e) {
                    if (patchSide[padjList[e]] != ps) {
                        isBndPatch[p] = true;
                        estBnd += pw[p];
                        break;
                    }
                }
            }

            bndCandidates = new int[Math.Max(1, estBnd)];
            for (int i = 0; i < nv; ++i) {
                int lp = v2p[i];
                sideOut[i] = patchSide[lp];
                if (isBndPatch[lp]) bndCandidates[bndCandCount++] = i;
            }
            return true;
        }

        static void SortPairedSlice(List<int> keys, List<int> vals, int start, int len)
        {
            if (len <= 32) {
                for (int i = start + 1; i < start + len; ++i) {
                    int k = keys[i], v = vals[i];
                    int j = i - 1;
                    while (j >= start && keys[j] > k) {
                        keys[j + 1] = keys[j];
                        vals[j + 1] = vals[j];
                        j--;
                    }
                    keys[j + 1] = k;
                    vals[j + 1] = v;
                }
                return;
            }
            int[] ka = new int[len];
            int[] va = new int[len];
            keys.CopyTo(start, ka, 0, len);
            vals.CopyTo(start, va, 0, len);
            Array.Sort(ka, va, 0, len);
            for (int i = 0; i < len; ++i) {
                keys[start + i] = ka[i];
                vals[start + i] = va[i];
            }
        }

        struct CoarseLevel
        {
            public int N;
            public int[] Xadj, Adj, W, Ew;
            public int[] FineToCoarse;
        }

        static byte[] MultilevelBipartition(int n, int[] xadj, int[] adj, int[] w, int[] ew, bool highQuality)
        {
            int totalW = 0;
            for (int i = 0; i < n; ++i) totalW += w[i];
            int maxCoarseW = Math.Max(2, (int)(((long)totalW * 3) / 25));

            var levels = new List<CoarseLevel>();
            levels.Add(new CoarseLevel { N = n, Xadj = xadj, Adj = adj, W = w, Ew = ew });

            int curN = n;
            int[] curX = xadj, curA = adj, curW = w, curEw = ew;
            int depth = 0;

            while (curN > 48 && depth < 16) {
                int nextN = CoarsenHEM(curN, curX, curA, curW, curEw, maxCoarseW, (depth & 1) == 0,
                    out int[] map, out int[] nx, out int[] na, out int[] nw, out int[] newEw);
                if (nextN >= (int)(((long)curN * 85) / 100) || nextN == curN) break;
                var prev = levels[levels.Count - 1];
                prev.FineToCoarse = map;
                levels[levels.Count - 1] = prev;
                levels.Add(new CoarseLevel { N = nextN, Xadj = nx, Adj = na, W = nw, Ew = newEw });
                curN = nextN; curX = nx; curA = na; curW = nw; curEw = newEw;
                depth++;
            }

            var top = levels[levels.Count - 1];
            byte[] part = InitialBipartitionSpectralAndGGG(top.N, top.Xadj, top.Adj, top.W, top.Ew, highQuality);

            int uncoarsePasses = highQuality ? 2 : 1;
            for (int lv = levels.Count - 2; lv >= 0; --lv) {
                var fine = levels[lv];
                byte[] finePart = new byte[fine.N];
                int[] map = fine.FineToCoarse;
                for (int i = 0; i < fine.N; ++i) finePart[i] = part[map[i]];
                RefineEdgeCutFM(fine.N, fine.Xadj, fine.Adj, fine.W, fine.Ew, finePart, uncoarsePasses);
                part = finePart;
            }
            return part;
        }

        static int CoarsenHEM(
            int n, int[] xadj, int[] adj, int[] w, int[] ew, int maxCoarseW, bool forward,
            out int[] map, out int[] cxadj, out int[] cadj, out int[] cw, out int[] cew)
        {
            int[] match = new int[n];
            for (int i = 0; i < n; ++i) match[i] = -1;

            int start = forward ? 0 : n - 1;
            int end = forward ? n : -1;
            int step = forward ? 1 : -1;

            for (int i = start; i != end; i += step) {
                if (match[i] != -1) continue;
                int wi = w[i];
                int bestJ = -1;
                long bestScore = -1;
                int bestW = int.MaxValue;
                if (wi < maxCoarseW) {
                    for (int e = xadj[i]; e < xadj[i + 1]; ++e) {
                        int j = adj[e];
                        if (match[j] != -1 || wi + w[j] > maxCoarseW) continue;
                        long sc = ew[e];
                        if (sc > bestScore || (sc == bestScore && (w[j] < bestW || (w[j] == bestW && j < bestJ)))) {
                            bestScore = sc; bestW = w[j]; bestJ = j;
                        }
                    }
                }
                if (bestJ >= 0) {
                    match[i] = bestJ;
                    match[bestJ] = i;
                } else {
                    match[i] = i;
                }
            }

            map = new int[n];
            for (int i = 0; i < n; ++i) map[i] = -1;
            int cn = 0;
            for (int i = 0; i < n; ++i) {
                if (map[i] != -1) continue;
                int j = match[i];
                map[i] = cn;
                map[j] = cn;
                cn++;
            }

            cw = new int[cn];
            int[] repA = new int[cn];
            int[] repB = new int[cn];
            for (int c = 0; c < cn; ++c) repA[c] = repB[c] = -1;
            for (int i = 0; i < n; ++i) {
                int c = map[i];
                cw[c] += w[i];
                if (repA[c] == -1) repA[c] = i;
                else repB[c] = i;
            }

            cxadj = new int[cn + 1];
            var adjList = new List<int>(adj.Length);
            var ewList = new List<int>(adj.Length);
            int[] mark = new int[cn];
            int[] slot = new int[cn];
            for (int c = 0; c < cn; ++c) mark[c] = -1;

            for (int c = 0; c < cn; ++c) {
                cxadj[c] = adjList.Count;
                int cStart = adjList.Count;
                int u0 = repA[c], u1 = repB[c];
                for (int pass = 0; pass < 2; ++pass) {
                    int u = pass == 0 ? u0 : u1;
                    if (u < 0) continue;
                    for (int e = xadj[u]; e < xadj[u + 1]; ++e) {
                        int nc = map[adj[e]];
                        if (nc == c) continue;
                        if (mark[nc] != c) {
                            mark[nc] = c;
                            slot[nc] = adjList.Count;
                            adjList.Add(nc);
                            ewList.Add(ew[e]);
                        } else {
                            ewList[slot[nc]] += ew[e];
                        }
                    }
                }
                int len = adjList.Count - cStart;
                if (len > 1) SortPairedSlice(adjList, ewList, cStart, len);
            }
            cxadj[cn] = adjList.Count;
            cadj = adjList.ToArray();
            cew = ewList.ToArray();
            return cn;
        }

        // Deterministic initial bipartition on the tiny coarsest graph (<= ~48 nodes):
        // orthogonal spectral Fiedler splits + multi-start GGG, each polished by FM edge-cut refinement.
        static byte[] InitialBipartitionSpectralAndGGG(int n, int[] xadj, int[] adj, int[] w, int[] ew, bool highQuality)
        {
            if (n <= 1) return new byte[n];
            int totalW = 0;
            for (int i = 0; i < n; ++i) totalW += w[i];
            int halfW = totalW / 2;

            int numSeeds = Math.Min(highQuality ? 4 : 3, n);
            int[] seeds = new int[numSeeds];
            int[] dist = new int[n];
            int[] minDist = new int[n];
            int[] bfsQ = new int[n];
            int[] dist0 = new int[n];
            int[] dist2 = new int[n];
            for (int i = 0; i < n; ++i) minDist[i] = int.MaxValue;

            int p0 = FarthestBfsVertex(n, xadj, adj, 0, dist, bfsQ);
            seeds[0] = FarthestBfsVertex(n, xadj, adj, p0, dist, bfsQ);
            for (int s = 0; s < numSeeds; ++s) {
                BfsDistances(n, xadj, adj, seeds[s], dist, bfsQ);
                if (s == 0) Array.Copy(dist, dist0, n);
                else if (s == 2 || (s == 1 && numSeeds == 2)) Array.Copy(dist, dist2, n);
                for (int i = 0; i < n; ++i)
                    if (dist[i] < minDist[i]) minDist[i] = dist[i];
                if (s + 1 < numSeeds) {
                    int bestV = 0, bestD = -1, bestDeg = int.MaxValue;
                    for (int i = 0; i < n; ++i) {
                        int d = minDist[i], dg = xadj[i + 1] - xadj[i];
                        if (d > bestD || (d == bestD && (dg < bestDeg || (dg == bestDeg && i < bestV)))) {
                            bestD = d; bestDeg = dg; bestV = i;
                        }
                    }
                    seeds[s + 1] = bestV;
                }
            }

            byte[] bestPart = null;
            bool bestBalanced = false;
            long bestCut = long.MaxValue;
            int bestImbal = int.MaxValue;
            byte[] part = new byte[n];
            int fmPasses = highQuality ? 3 : 2;

            // 1) Spectral Fiedler candidates (orthogonal starts spanning diagonal and axis-aligned modes).
            double[] degW = new double[n];
            for (int i = 0; i < n; ++i) {
                double s = 0;
                for (int e = xadj[i]; e < xadj[i + 1]; ++e) s += ew[e];
                degW[i] = s;
            }
            double[] x = new double[n];
            double[] nx = new double[n];
            int[] order = new int[n];
            double invTotalW = 1.0 / totalW;

            int numSpectral = numSeeds >= 3 ? (highQuality ? 4 : 3) : 2;
            int spectralIters = highQuality ? 32 : 20;
            for (int init = 0; init < numSpectral; ++init) {
                for (int i = 0; i < n; ++i) {
                    double d0 = dist0[i] == int.MaxValue ? 0.0 : (double)dist0[i];
                    double d2 = dist2[i] == int.MaxValue ? 0.0 : (double)dist2[i];
                    if (init == 0) x[i] = d0;
                    else if (init == 1) x[i] = d0 + d2;
                    else if (init == 2) x[i] = d0 - d2;
                    else x[i] = d2;
                }

                for (int it = 0; it < spectralIters; ++it) {
                    double mean = 0;
                    for (int i = 0; i < n; ++i) mean += w[i] * x[i];
                    mean *= invTotalW;
                    double maxAbs = 0;
                    for (int i = 0; i < n; ++i) {
                        double v = x[i] - mean;
                        x[i] = v;
                        double av = Math.Abs(v);
                        if (av > maxAbs) maxAbs = av;
                    }
                    if (maxAbs == 0.0 || double.IsNaN(maxAbs) || double.IsInfinity(maxAbs)) break;
                    double invMax = 1.0 / maxAbs;
                    for (int i = 0; i < n; ++i) x[i] *= invMax;

                    for (int i = 0; i < n; ++i) {
                        double dw = degW[i];
                        if (dw > 0.0) {
                            double sum = 0;
                            for (int e = xadj[i]; e < xadj[i + 1]; ++e) sum += ew[e] * x[adj[e]];
                            nx[i] = 0.5 * x[i] + 0.5 * (sum / dw);
                        } else {
                            nx[i] = x[i];
                        }
                    }
                    double[] tmp = x; x = nx; nx = tmp;
                }

                for (int i = 0; i < n; ++i) order[i] = i;
                Array.Sort(order, (a, b) => {
                    int c = x[a].CompareTo(x[b]);
                    return c != 0 ? c : a.CompareTo(b);
                });

                for (int i = 0; i < n; ++i) part[i] = 1;
                int w0 = 0;
                for (int k = 0; k < n - 1; ++k) {
                    int v = order[k];
                    if (k > 0 && w0 >= (int)(((long)totalW * 45) / 100) &&
                        Math.Abs((w0 + w[v]) - (totalW - w0 - w[v])) > Math.Abs(w0 - (totalW - w0)))
                        break;
                    part[v] = 0;
                    w0 += w[v];
                    if (w0 >= halfW) break;
                }

                RefineEdgeCutFM(n, xadj, adj, w, ew, part, fmPasses);
                EvaluateCandidate(n, xadj, adj, w, ew, totalW, part, ref bestPart, ref bestBalanced, ref bestCut, ref bestImbal);
            }

            // 2) Multi-start Greedy Graph Growing candidates.
            int numGgg = highQuality ? numSeeds : Math.Min(2, numSeeds);
            var heap = new MaxGainHeap(n);
            int[] gain0 = new int[n];
            for (int s = 0; s < numGgg; ++s) {
                for (int i = 0; i < n; ++i) part[i] = 1;
                heap.Clear();
                int w0 = 0;
                for (int i = 0; i < n; ++i) {
                    int sum = 0;
                    for (int e = xadj[i]; e < xadj[i + 1]; ++e) sum += ew[e];
                    gain0[i] = -sum;
                }

                int cur = seeds[s];
                for (int moved = 0; moved < n - 1; ++moved) {
                    if (moved > 0) {
                        if (heap.Count > 0) cur = heap.Pop();
                        else {
                            cur = -1;
                            for (int i = 0; i < n; ++i) if (part[i] == 1) { cur = i; break; }
                            if (cur < 0) break;
                        }
                    }
                    if (moved > 0 && w0 >= (int)(((long)totalW * 45) / 100) &&
                        Math.Abs((w0 + w[cur]) - (totalW - w0 - w[cur])) > Math.Abs(w0 - (totalW - w0)))
                        break;

                    part[cur] = 0;
                    w0 += w[cur];
                    for (int e = xadj[cur]; e < xadj[cur + 1]; ++e) {
                        int nb = adj[e];
                        if (part[nb] == 1) {
                            gain0[nb] += 2 * ew[e];
                            heap.PushOrUpdate(nb, gain0[nb]);
                        }
                    }
                    if (w0 >= halfW) break;
                }

                RefineEdgeCutFM(n, xadj, adj, w, ew, part, fmPasses);
                EvaluateCandidate(n, xadj, adj, w, ew, totalW, part, ref bestPart, ref bestBalanced, ref bestCut, ref bestImbal);
            }

            if (bestPart == null) {
                bestPart = new byte[n];
                bestPart[0] = 0;
                for (int i = 1; i < n; ++i) bestPart[i] = 1;
            }
            return bestPart;
        }

        static void EvaluateCandidate(
            int n, int[] xadj, int[] adj, int[] w, int[] ew, int totalW, byte[] part,
            ref byte[] bestPart, ref bool bestBalanced, ref long bestCut, ref int bestImbal)
        {
            long cut = 0;
            int pw0 = 0;
            for (int i = 0; i < n; ++i) {
                if (part[i] == 0) {
                    pw0 += w[i];
                    for (int e = xadj[i]; e < xadj[i + 1]; ++e)
                        if (part[adj[e]] == 1) cut += ew[e];
                }
            }
            if (pw0 <= 0 || pw0 >= totalW) return;
            int imbal = Math.Abs(pw0 - (totalW - pw0));
            bool balanced = pw0 >= (int)(((long)totalW * 38) / 100) && pw0 <= (int)(((long)totalW * 62) / 100);
            if ((balanced && !bestBalanced) ||
                (balanced == bestBalanced && (cut < bestCut || (cut == bestCut && imbal < bestImbal)))) {
                bestBalanced = balanced;
                bestCut = cut;
                bestImbal = imbal;
                bestPart = (byte[])part.Clone();
            }
        }

        static int FarthestBfsVertex(int n, int[] xadj, int[] adj, int start, int[] dist, int[] bfsQ)
        {
            BfsDistances(n, xadj, adj, start, dist, bfsQ);
            int bestV = start, bestD = -1, bestDeg = int.MaxValue;
            for (int i = 0; i < n; ++i) {
                int d = dist[i];
                if (d == int.MaxValue) continue;
                int dg = xadj[i + 1] - xadj[i];
                if (d > bestD || (d == bestD && (dg < bestDeg || (dg == bestDeg && i < bestV)))) {
                    bestD = d; bestDeg = dg; bestV = i;
                }
            }
            return bestV;
        }

        static void BfsDistances(int n, int[] xadj, int[] adj, int start, int[] dist, int[] bfsQ)
        {
            for (int i = 0; i < n; ++i) dist[i] = int.MaxValue;
            int qh = 0, qt = 0;
            dist[start] = 0;
            bfsQ[qt++] = start;
            while (qh < qt) {
                int u = bfsQ[qh++];
                int nd = dist[u] + 1;
                for (int e = xadj[u]; e < xadj[u + 1]; ++e) {
                    int v = adj[e];
                    if (dist[v] == int.MaxValue) {
                        dist[v] = nd;
                        bfsQ[qt++] = v;
                    }
                }
            }
        }
    }
}
