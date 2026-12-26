// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

// Nested dissection: edge cut refinement and the vertex separator
namespace g3
{
    internal static partial class CholeskyNestedDissection
    {
        // Boundary-only FM edge-cut refinement (Karypis & Kumar 1998).
        static void RefineEdgeCutFM(int n, int[] xadj, int[] adj, int[] w, int[] ew, byte[] part, int maxPasses)
        {
            int totalW = 0, maxV = 0;
            int w0 = 0, w1 = 0;
            for (int i = 0; i < n; ++i) {
                int wi = w[i];
                totalW += wi;
                if (wi > maxV) maxV = wi;
                if (part[i] == 0) w0 += wi; else w1 += wi;
            }
            if (w0 == 0 || w1 == 0) return;

            int maxPartW = Math.Max((int)(((long)totalW * 53) / 100), totalW / 2 + Math.Min(maxV, totalW / 8));
            int[] intW = new int[n];
            int[] extW = new int[n];
            bool[] locked = new bool[n];
            int[] movedList = new int[n];
            var q0 = new MaxGainHeap(n);
            var q1 = new MaxGainHeap(n);

            for (int pass = 0; pass < maxPasses; ++pass) {
                q0.Clear(); q1.Clear();
                long cut = 0;
                int bndCount = 0;
                for (int i = 0; i < n; ++i) {
                    locked[i] = false;
                    int iw = 0, xw = 0;
                    byte pi = part[i];
                    for (int e = xadj[i]; e < xadj[i + 1]; ++e) {
                        if (part[adj[e]] == pi) iw += ew[e];
                        else xw += ew[e];
                    }
                    intW[i] = iw;
                    extW[i] = xw;
                    if (pi == 0) cut += xw;
                    if (xw > 0) {
                        bndCount++;
                        if (pi == 0) q0.PushOrUpdate(i, xw - iw);
                        else q1.PushOrUpdate(i, xw - iw);
                    }
                }

                long bestCut = cut;
                int bestImbal = Math.Abs(w0 - w1);
                int bestStep = 0;
                int nMoved = 0;
                int noImprove = 0;
                int earlyStop = Math.Max(32, bndCount / 2);

                while (q0.Count > 0 || q1.Count > 0) {
                    bool can0 = q0.Count > 0 && (w0 > w[q0.TopVertex()]) && (w0 > maxPartW || w1 + w[q0.TopVertex()] <= maxPartW);
                    bool can1 = q1.Count > 0 && (w1 > w[q1.TopVertex()]) && (w1 > maxPartW || w0 + w[q1.TopVertex()] <= maxPartW);

                    int moveFrom;
                    if (!can0 && !can1) {
                        if (q0.Count > 0 && (q1.Count == 0 || w0 >= w1)) q0.Pop();
                        else if (q1.Count > 0) q1.Pop();
                        else break;
                        continue;
                    } else if (can0 && !can1) {
                        moveFrom = 0;
                    } else if (!can0 && can1) {
                        moveFrom = 1;
                    } else if (w0 > maxPartW && w1 <= maxPartW) {
                        moveFrom = 0;
                    } else if (w1 > maxPartW && w0 <= maxPartW) {
                        moveFrom = 1;
                    } else {
                        int g0 = q0.TopGain(), g1 = q1.TopGain();
                        if (g0 > g1) moveFrom = 0;
                        else if (g1 > g0) moveFrom = 1;
                        else if (w0 > w1) moveFrom = 0;
                        else if (w1 > w0) moveFrom = 1;
                        else moveFrom = q0.TopVertex() < q1.TopVertex() ? 0 : 1;
                    }

                    int v = moveFrom == 0 ? q0.Pop() : q1.Pop();
                    locked[v] = true;
                    movedList[nMoved++] = v;

                    int gain = extW[v] - intW[v];
                    cut -= gain;
                    if (moveFrom == 0) {
                        part[v] = 1; w0 -= w[v]; w1 += w[v];
                    } else {
                        part[v] = 0; w1 -= w[v]; w0 += w[v];
                    }
                    int tmp = intW[v]; intW[v] = extW[v]; extW[v] = tmp;

                    byte newP = part[v];
                    for (int e = xadj[v]; e < xadj[v + 1]; ++e) {
                        int u = adj[e];
                        int wEdge = ew[e];
                        if (part[u] == newP) { intW[u] += wEdge; extW[u] -= wEdge; }
                        else { intW[u] -= wEdge; extW[u] += wEdge; }
                        if (!locked[u]) {
                            if (extW[u] > 0) {
                                int gu = extW[u] - intW[u];
                                if (part[u] == 0) q0.PushOrUpdate(u, gu);
                                else q1.PushOrUpdate(u, gu);
                            } else {
                                if (part[u] == 0) q0.Remove(u);
                                else q1.Remove(u);
                            }
                        }
                    }

                    int imbal = Math.Abs(w0 - w1);
                    bool balanced = w0 <= maxPartW && w1 <= maxPartW;
                    bool prevBalanced = bestImbal <= Math.Max(0, 2 * maxPartW - totalW);
                    if ((balanced && !prevBalanced) ||
                        (balanced == prevBalanced && (cut < bestCut || (cut == bestCut && imbal < bestImbal)))) {
                        bestCut = cut;
                        bestImbal = imbal;
                        bestStep = nMoved;
                        noImprove = 0;
                    } else {
                        if (++noImprove >= earlyStop) break;
                    }
                }

                for (int k = nMoved - 1; k >= bestStep; --k) {
                    int v = movedList[k];
                    if (part[v] == 0) { part[v] = 1; w0 -= w[v]; w1 += w[v]; }
                    else { part[v] = 0; w1 -= w[v]; w0 += w[v]; }
                }
                if (bestStep == 0) break;
            }
        }

        // Extracts a minimum-cardinality vertex separator S covering all cut edges between side 0 and side 1
        // via Hopcroft-Karp maximum bipartite matching + Konig's theorem (Ashcraft & Liu 1998).
        // When bndCandidates is provided, only those vertices are scanned for cut edges.
        static void ExtractMinVertexSeparator(
            int nv, int[] lxadj, int[] ladj, byte[] where,
            int[] bndCandidates, int bndCandCount, BisectWorkspace ws,
            out int w0, out int w1, out int wS, out int[] sepInit)
        {
            int c0 = 0, c1 = 0;
            for (int i = 0; i < nv; ++i)
                if (where[i] == 0) c0++; else c1++;

            byte leftSide = c0 >= c1 ? (byte)0 : (byte)1;
            byte rightSide = (byte)(1 - leftSide);

            int[] bIdx = ws.BIdx;
            var uLeft = new List<int>();
            var uRight = new List<int>();

            if (bndCandidates != null) {
                for (int t = 0; t < bndCandCount; ++t) {
                    int i = bndCandidates[t];
                    if (bIdx[i] >= 0) continue;
                    byte si = where[i];
                    bool isBnd = false;
                    for (int e = lxadj[i]; e < lxadj[i + 1]; ++e) {
                        if (where[ladj[e]] != si) { isBnd = true; break; }
                    }
                    if (!isBnd) continue;
                    if (si == leftSide) { bIdx[i] = uLeft.Count; uLeft.Add(i); }
                    else { bIdx[i] = uRight.Count; uRight.Add(i); }
                }
            } else {
                for (int i = 0; i < nv; ++i) {
                    byte si = where[i];
                    bool isBnd = false;
                    for (int e = lxadj[i]; e < lxadj[i + 1]; ++e) {
                        if (where[ladj[e]] != si) { isBnd = true; break; }
                    }
                    if (!isBnd) continue;
                    if (si == leftSide) { bIdx[i] = uLeft.Count; uLeft.Add(i); }
                    else { bIdx[i] = uRight.Count; uRight.Add(i); }
                }
            }

            int nL = uLeft.Count, nR = uRight.Count;
            if (nL == 0 || nR == 0) {
                for (int a = 0; a < nL; ++a) bIdx[uLeft[a]] = -1;
                for (int b = 0; b < nR; ++b) bIdx[uRight[b]] = -1;
                w0 = c0; w1 = c1; wS = 0; sepInit = new int[0];
                return;
            }

            int[] bxadj = new int[nL + 1];
            for (int a = 0; a < nL; ++a) {
                int v = uLeft[a];
                int deg = 0;
                for (int e = lxadj[v]; e < lxadj[v + 1]; ++e)
                    if (where[ladj[e]] == rightSide) deg++;
                bxadj[a + 1] = bxadj[a] + deg;
            }
            int[] badj = new int[bxadj[nL]];
            for (int a = 0; a < nL; ++a) {
                int v = uLeft[a];
                int wPos = bxadj[a];
                for (int e = lxadj[v]; e < lxadj[v + 1]; ++e) {
                    int u = ladj[e];
                    if (where[u] == rightSide) badj[wPos++] = bIdx[u];
                }
            }
            // Reset bIdx entries to -1 for workspace reuse.
            for (int a = 0; a < nL; ++a) bIdx[uLeft[a]] = -1;
            for (int b = 0; b < nR; ++b) bIdx[uRight[b]] = -1;

            int[] matchL = new int[nL];
            int[] matchR = new int[nR];
            for (int a = 0; a < nL; ++a) matchL[a] = -1;
            for (int b = 0; b < nR; ++b) matchR[b] = -1;

            for (int a = 0; a < nL; ++a) {
                for (int e = bxadj[a]; e < bxadj[a + 1]; ++e) {
                    int b = badj[e];
                    if (matchR[b] == -1) {
                        matchL[a] = b;
                        matchR[b] = a;
                        break;
                    }
                }
            }

            int[] dist = new int[nL];
            int[] bfsQ = new int[nL];
            int[] curArc = new int[nL];
            int[] dfsStack = new int[nL];
            int[] dfsChosenB = new int[nL];

            while (true) {
                int qh = 0, qt = 0;
                bool foundAug = false;
                for (int a = 0; a < nL; ++a) {
                    if (matchL[a] == -1) { dist[a] = 0; bfsQ[qt++] = a; }
                    else dist[a] = int.MaxValue;
                }
                while (qh < qt) {
                    int a = bfsQ[qh++];
                    int nd = dist[a] + 1;
                    for (int e = bxadj[a]; e < bxadj[a + 1]; ++e) {
                        int b = badj[e];
                        int na = matchR[b];
                        if (na == -1) foundAug = true;
                        else if (dist[na] == int.MaxValue) { dist[na] = nd; bfsQ[qt++] = na; }
                    }
                }
                if (!foundAug) break;

                Array.Copy(bxadj, 0, curArc, 0, nL);
                for (int startA = 0; startA < nL; ++startA) {
                    if (matchL[startA] != -1) continue;
                    int top = 0;
                    dfsStack[0] = startA;
                    while (top >= 0) {
                        int a = dfsStack[top];
                        int endE = bxadj[a + 1];
                        bool advanced = false;
                        while (curArc[a] < endE) {
                            int b = badj[curArc[a]++];
                            int na = matchR[b];
                            if (na == -1) {
                                dfsChosenB[top] = b;
                                for (int k = top; k >= 0; --k) {
                                    int ka = dfsStack[k], kb = dfsChosenB[k];
                                    matchL[ka] = kb;
                                    matchR[kb] = ka;
                                }
                                top = -1;
                                advanced = true;
                                break;
                            } else if (dist[na] == dist[a] + 1) {
                                dfsChosenB[top] = b;
                                dfsStack[++top] = na;
                                advanced = true;
                                break;
                            }
                        }
                        if (!advanced) {
                            dist[a] = int.MaxValue;
                            top--;
                        }
                    }
                }
            }

            bool[] visL = new bool[nL];
            bool[] visR = new bool[nR];
            {
                int qh = 0, qt = 0;
                for (int a = 0; a < nL; ++a)
                    if (matchL[a] == -1) { visL[a] = true; bfsQ[qt++] = a; }
                while (qh < qt) {
                    int a = bfsQ[qh++];
                    for (int e = bxadj[a]; e < bxadj[a + 1]; ++e) {
                        int b = badj[e];
                        if (!visR[b]) {
                            visR[b] = true;
                            int na = matchR[b];
                            if (na != -1 && !visL[na]) { visL[na] = true; bfsQ[qt++] = na; }
                        }
                    }
                }
            }

            w0 = c0; w1 = c1; wS = 0;
            var sep = new List<int>(Math.Min(nL, nR));
            for (int a = 0; a < nL; ++a) {
                if (!visL[a]) {
                    int v = uLeft[a];
                    where[v] = 2;
                    if (leftSide == 0) w0--; else w1--;
                    wS++;
                    sep.Add(v);
                }
            }
            for (int b = 0; b < nR; ++b) {
                if (visR[b]) {
                    int v = uRight[b];
                    where[v] = 2;
                    if (rightSide == 0) w0--; else w1--;
                    wS++;
                    sep.Add(v);
                }
            }
            sepInit = sep.ToArray();
        }

        // Two-sided FM vertex-separator refinement (Karypis & Kumar 1998, Section 3.3), touching only O(|S|)
        // vertices per pass using the reusable BisectWorkspace (zero O(nv) allocations or clears).
        static void RefineVertexSeparatorFM(
            int nv, int[] lxadj, int[] ladj, byte[] where, int[] sepInit, int maxPasses, BisectWorkspace ws,
            ref int w0, ref int w1, ref int wS)
        {
            int[] adj0 = ws.Adj0;
            int[] adj1 = ws.Adj1;
            int[] lockStamp = ws.LockStamp;
            int[] sepMark = ws.SepMark;

            int initUndoCap = Math.Min(nv * 2, Math.Max(256, wS * 4));
            int[] undoVert = new int[initUndoCap];
            byte[] undoOld = new byte[initUndoCap];

            var sepList = new List<int>(wS * 2);
            for (int i = 0; i < sepInit.Length; ++i) sepList.Add(sepInit[i]);

            var q0 = new SparseMaxGainHeap(ws.Pos0, Math.Max(64, wS * 2));
            var q1 = new SparseMaxGainHeap(ws.Pos1, Math.Max(64, wS * 2));

            for (int pass = 0; pass < maxPasses; ++pass) {
                int stamp = ws.NextStamp();
                q0.Clear(); q1.Clear();

                int keep = 0;
                for (int idx = 0; idx < sepList.Count; ++idx) {
                    int i = sepList[idx];
                    if (where[i] != 2 || sepMark[i] == stamp) continue;
                    sepMark[i] = stamp;
                    sepList[keep++] = i;
                    int a0 = 0, a1 = 0;
                    for (int e = lxadj[i]; e < lxadj[i + 1]; ++e) {
                        byte wu = where[ladj[e]];
                        if (wu == 0) a0++;
                        else if (wu == 1) a1++;
                    }
                    adj0[i] = a0;
                    adj1[i] = a1;
                    q0.PushOrUpdate(i, 1 - a1);
                    q1.PushOrUpdate(i, 1 - a0);
                }
                sepList.RemoveRange(keep, sepList.Count - keep);

                int bestWS = wS;
                int bestImbal = Math.Abs(w0 - w1);
                bool bestBothNonEmpty = w0 > 0 && w1 > 0;
                int bestUndoLen = 0;
                int undoLen = 0;
                int noImprove = 0;
                int earlyStop = Math.Max(48, wS / 2);

                while (q0.Count > 0 || q1.Count > 0) {
                    int balLimit = Math.Max((int)(((long)(w0 + w1) * 55) / 100), (w0 + w1) / 2 + 1);
                    bool can0 = q0.Count > 0 && (w0 <= balLimit || w1 > balLimit);
                    bool can1 = q1.Count > 0 && (w1 <= balLimit || w0 > balLimit);

                    int targetSide;
                    if (!can0 && !can1) {
                        break;
                    } else if (can0 && !can1) {
                        targetSide = 0;
                    } else if (!can0 && can1) {
                        targetSide = 1;
                    } else {
                        int g0 = q0.TopGain(), g1 = q1.TopGain();
                        if (g0 > g1) targetSide = 0;
                        else if (g1 > g0) targetSide = 1;
                        else if (w0 < w1) targetSide = 0;
                        else if (w1 < w0) targetSide = 1;
                        else targetSide = q0.TopVertex() < q1.TopVertex() ? 0 : 1;
                    }

                    int v = targetSide == 0 ? q0.Pop() : q1.Pop();
                    if (targetSide == 0) q1.Remove(v); else q0.Remove(v);
                    if (lockStamp[v] == stamp || where[v] != 2) continue;
                    lockStamp[v] = stamp;

                    RecordUndo(ref undoVert, ref undoOld, ref undoLen, v, 2);
                    where[v] = (byte)targetSide;
                    wS--;
                    if (targetSide == 0) w0++; else w1++;

                    byte oppSide = (byte)(1 - targetSide);
                    for (int e = lxadj[v]; e < lxadj[v + 1]; ++e) {
                        int u = ladj[e];
                        byte wu = where[u];
                        if (wu == 2) {
                            if (targetSide == 0) {
                                adj0[u]++;
                                if (lockStamp[u] != stamp) q1.PushOrUpdate(u, 1 - adj0[u]);
                            } else {
                                adj1[u]++;
                                if (lockStamp[u] != stamp) q0.PushOrUpdate(u, 1 - adj1[u]);
                            }
                        } else if (wu == oppSide) {
                            RecordUndo(ref undoVert, ref undoOld, ref undoLen, u, oppSide);
                            where[u] = 2;
                            wS++;
                            if (oppSide == 0) w0--; else w1--;
                            if (sepMark[u] != stamp) { sepMark[u] = stamp; sepList.Add(u); }

                            int ua0 = 0, ua1 = 0;
                            for (int eu = lxadj[u]; eu < lxadj[u + 1]; ++eu) {
                                int z = ladj[eu];
                                byte wz = where[z];
                                if (wz == 0) ua0++;
                                else if (wz == 1) ua1++;
                                else {
                                    if (oppSide == 0) {
                                        adj0[z]--;
                                        if (lockStamp[z] != stamp) q1.PushOrUpdate(z, 1 - adj0[z]);
                                    } else {
                                        adj1[z]--;
                                        if (lockStamp[z] != stamp) q0.PushOrUpdate(z, 1 - adj1[z]);
                                    }
                                }
                            }
                            adj0[u] = ua0;
                            adj1[u] = ua1;
                            if (lockStamp[u] != stamp) {
                                q0.PushOrUpdate(u, 1 - ua1);
                                q1.PushOrUpdate(u, 1 - ua0);
                            }
                        }
                    }

                    bool bothNonEmpty = w0 > 0 && w1 > 0;
                    int imbal = Math.Abs(w0 - w1);
                    int curBalLimit = Math.Max((int)(((long)(w0 + w1) * 55) / 100), (w0 + w1) / 2 + 1);
                    bool curBalanced = w0 <= curBalLimit && w1 <= curBalLimit;
                    bool better = false;
                    if (bothNonEmpty && !bestBothNonEmpty && curBalanced && wS <= bestWS) {
                        better = true;
                    } else if (bothNonEmpty == bestBothNonEmpty && curBalanced) {
                        if (wS < bestWS || (wS == bestWS && imbal < bestImbal))
                            better = true;
                    }

                    if (better) {
                        bestWS = wS;
                        bestImbal = imbal;
                        bestBothNonEmpty = bothNonEmpty;
                        bestUndoLen = undoLen;
                        noImprove = 0;
                    } else {
                        if (++noImprove >= earlyStop) break;
                    }
                }

                for (int k = undoLen - 1; k >= bestUndoLen; --k) {
                    int u = undoVert[k];
                    byte curW = where[u];
                    byte oldW = undoOld[k];
                    if (curW == 0) w0--; else if (curW == 1) w1--; else wS--;
                    where[u] = oldW;
                    if (oldW == 0) w0++; else if (oldW == 1) w1++; else wS++;
                }

                if (bestUndoLen == 0) break;
            }
            q0.Clear(); q1.Clear();
        }

        static void RecordUndo(ref int[] verts, ref byte[] oldWhere, ref int len, int v, byte oldW)
        {
            if (len == verts.Length) {
                int nl = verts.Length * 2;
                Array.Resize(ref verts, nl);
                Array.Resize(ref oldWhere, nl);
            }
            verts[len] = v;
            oldWhere[len] = oldW;
            len++;
        }
    }
}
