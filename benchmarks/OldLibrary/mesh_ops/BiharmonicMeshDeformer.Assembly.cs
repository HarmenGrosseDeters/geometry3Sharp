// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

// Biharmonic deformer: canonical order and assembly of the exact row-sum Laplacian
namespace g3
{
    public partial class BiharmonicMeshDeformer
    {
        static bool AddDD(Dictionary<int, DD> row, int col, double value)
        {
            DD cur; row.TryGetValue(col, out cur);
            DD sum = cur + new DD(value);
            if (!MathUtil.IsFinite(sum.Hi)) return false;
            row[col] = sum;
            return true;
        }

        static int CompareCoord(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        static int[] BuildCanonicalRank(Vector3d[] original, bool[] fixedV, bool[] active)
        {
            int n = original.Length;
            int activeCount = 0;
            for (int i = 0; i < n; ++i) if (active[i]) ++activeCount;
            var order = new int[activeCount];
            int p = 0;
            for (int i = 0; i < n; ++i) if (active[i]) order[p++] = i;
            Array.Sort(order, (a, b) => {
                int c = CompareCoord(original[a], original[b]);
                if (c != 0) return c;
                int f = (fixedV[a] ? 1 : 0).CompareTo(fixedV[b] ? 1 : 0);
                return f != 0 ? f : a.CompareTo(b);
            });
            var rank = new int[n];
            for (int i = 0; i < n; ++i) rank[i] = -1;
            for (int i = 0; i < activeCount; ++i) rank[order[i]] = i;
            return rank;
        }

        static int[] BuildCanonicalSpanExps(Vector3d[] original, List<ComponentList> activeComponents)
        {
            var spanExps = new int[original.Length];
            for (int c = 0; c < activeComponents.Count; ++c) {
                List<int> verts = activeComponents[c].Verts;
                Vector3d p0 = original[verts[0]];
                double minX = p0.x, maxX = p0.x, minY = p0.y, maxY = p0.y, minZ = p0.z, maxZ = p0.z;
                for (int i = 1; i < verts.Count; ++i) {
                    Vector3d p = original[verts[i]];
                    if (p.x < minX) minX = p.x; else if (p.x > maxX) maxX = p.x;
                    if (p.y < minY) minY = p.y; else if (p.y > maxY) maxY = p.y;
                    if (p.z < minZ) minZ = p.z; else if (p.z > maxZ) maxZ = p.z;
                }
                double halfSpan = Math.Max(0.5 * maxX - 0.5 * minX,
                    Math.Max(0.5 * maxY - 0.5 * minY, 0.5 * maxZ - 0.5 * minZ));
                int spanExp = (halfSpan > 0 && MathUtil.IsFinite(halfSpan)) ? MathUtil.FloorLog2(halfSpan) + 1 : 0;
                for (int i = 0; i < verts.Count; ++i) spanExps[verts[i]] = spanExp;
            }
            return spanExps;
        }

        static Vector3d SafeScaledDiff(Vector3d p, Vector3d q, int spanExp)
        {
            Vector3d d = p - q;
            if (d.IsFinite)
                return new Vector3d(
                    ExactPoint3.ScaleB(d.x, -spanExp),
                    ExactPoint3.ScaleB(d.y, -spanExp),
                    ExactPoint3.ScaleB(d.z, -spanExp));
            return new Vector3d(
                ExactPoint3.ScaleB(0.5 * p.x - 0.5 * q.x, 1 - spanExp),
                ExactPoint3.ScaleB(0.5 * p.y - 0.5 * q.y, 1 - spanExp),
                ExactPoint3.ScaleB(0.5 * p.z - 0.5 * q.z, 1 - spanExp));
        }

        struct CanonicalTri
        {
            public int V0, V1, V2, R0, R1, R2;
        }

        sealed class CanonicalTriComparer : IComparer<CanonicalTri>
        {
            public static readonly CanonicalTriComparer Instance = new CanonicalTriComparer();
            public int Compare(CanonicalTri t1, CanonicalTri t2)
            {
                int c0 = t1.R0.CompareTo(t2.R0);
                if (c0 != 0) return c0;
                int c1 = t1.R1.CompareTo(t2.R1);
                return c1 != 0 ? c1 : t1.R2.CompareTo(t2.R2);
            }
        }

        // Re-assembles L with double-double off-diagonal summation and exact negative row-sum diagonals in canonical coordinate order.
        static bool AssembleExactRowSumLaplacian(DMesh3 mesh, Dictionary<int, int> lookup, bool[] active,
            Vector3d[] original, int[] vertSpanExp, int[] canonRank, out Dictionary<int, DD>[] rowsDD,
            out Dictionary<int, double>[] rowsExact, out double[] massEsc)
        {
            int n = original.Length;
            rowsDD = new Dictionary<int, DD>[n];
            for (int i = 0; i < n; ++i) rowsDD[i] = new Dictionary<int, DD>();
            massEsc = new double[n];
            var activeTris = new CanonicalTri[mesh.TriangleCount];
            int triCount = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                int a = lookup[tri.a], b = lookup[tri.b], c = lookup[tri.c];
                if (!active[a]) continue;
                int ra = canonRank[a], rb = canonRank[b], rc = canonRank[c];
                if (ra > rb) { int tv = a; a = b; b = tv; int tr = ra; ra = rb; rb = tr; }
                if (rb > rc) { int tv = b; b = c; c = tv; int tr = rb; rb = rc; rc = tr; }
                if (ra > rb) { int tv = a; a = b; b = tv; int tr = ra; ra = rb; rb = tr; }
                activeTris[triCount++] = new CanonicalTri { V0 = a, V1 = b, V2 = c, R0 = ra, R1 = rb, R2 = rc };
            }
            Array.Sort(activeTris, 0, triCount, CanonicalTriComparer.Instance);
            for (int ti = 0; ti < triCount; ++ti) {
                CanonicalTri ct = activeTris[ti];
                int a = ct.V0, b = ct.V1, c = ct.V2;
                int se = vertSpanExp[a];
                Vector3d ab = SafeScaledDiff(original[b], original[a], se);
                Vector3d ac = SafeScaledDiff(original[c], original[a], se);
                double twiceArea = Length(ab.Cross(ac));
                double da, db, dc;
                if (!(twiceArea > 0) || !MathUtil.IsFinite(twiceArea) ||
                    !Dot(ab, ac, out da) || !Dot(-ab, ac - ab, out db) || !Dot(-ac, ab - ac, out dc)) {
                    rowsExact = null; massEsc = null; return false;
                }
                double wa = 0.5 * da / twiceArea;
                double wb = 0.5 * db / twiceArea;
                double wc = 0.5 * dc / twiceArea;
                double areaShare = twiceArea / 6.0;
                if (!MathUtil.IsFinite(wa) || !MathUtil.IsFinite(wb) || !MathUtil.IsFinite(wc) || !(areaShare > 0)) {
                    rowsExact = null; massEsc = null; return false;
                }
                if (!AddDD(rowsDD[b], c, -wa) || !AddDD(rowsDD[c], b, -wa) ||
                    !AddDD(rowsDD[a], c, -wb) || !AddDD(rowsDD[c], a, -wb) ||
                    !AddDD(rowsDD[a], b, -wc) || !AddDD(rowsDD[b], a, -wc)) {
                    rowsExact = null; massEsc = null; return false;
                }
                massEsc[a] += areaShare; massEsc[b] += areaShare; massEsc[c] += areaShare;
            }
            var diagKeys = new int[32];
            rowsExact = new Dictionary<int, double>[n];
            for (int i = 0; i < n; ++i) {
                int dCount = rowsDD[i].Count;
                rowsExact[i] = new Dictionary<int, double>(dCount + 1);
                if (dCount == 0) continue;
                if (dCount > diagKeys.Length) diagKeys = new int[Math.Max(dCount, diagKeys.Length * 2)];
                int kLen = 0;
                foreach (var kv in rowsDD[i]) diagKeys[kLen++] = kv.Key;
                for (int p = 1; p < kLen; ++p) {
                    int kvId = diagKeys[p], kr = canonRank[kvId], q = p - 1;
                    while (q >= 0 && canonRank[diagKeys[q]] > kr) { diagKeys[q + 1] = diagKeys[q]; --q; }
                    diagKeys[q + 1] = kvId;
                }
                DD sum = new DD(0);
                for (int p = 0; p < kLen; ++p) {
                    int key = diagKeys[p];
                    DD val = rowsDD[i][key];
                    sum = sum + val;
                    rowsExact[i][key] = val.Hi;
                }
                DD diag = new DD(-sum.Hi, -sum.Lo);
                if (!MathUtil.IsFinite(diag.Hi)) { rowsExact = null; massEsc = null; return false; }
                rowsDD[i][i] = diag;
                rowsExact[i][i] = diag.Hi;
            }
            return true;
        }

        internal static bool ComputeAbsScaledInverse(double[,] L, int n, out double[,] absInv)
        {
            absInv = new double[n, n];
            var tmp = new double[n];
            var colOut = new double[n];
            for (int col = 0; col < n; ++col) {
                for (int i = 0; i < n; ++i) tmp[i] = 0.0;
                for (int i = col; i < n; ++i) {
                    double s = i == col ? 1.0 : 0.0;
                    for (int k = col; k < i; ++k) s -= L[i, k] * tmp[k];
                    double v = s / L[i, i];
                    if (!MathUtil.IsFinite(v)) { absInv = null; return false; }
                    tmp[i] = v;
                }
                for (int i = n - 1; i >= 0; --i) {
                    double s = tmp[i];
                    for (int k = i + 1; k < n; ++k) s -= L[k, i] * colOut[k];
                    double v = s / L[i, i];
                    if (!MathUtil.IsFinite(v)) { absInv = null; return false; }
                    colOut[i] = v;
                }
                for (int i = 0; i < n; ++i) absInv[i, col] = Math.Abs(colOut[i]);
            }
            return true;
        }

        sealed class KeyComparer : IComparer<int>
        {
            readonly int[] keys;
            public KeyComparer(int[] keys) { this.keys = keys; }
            public int Compare(int a, int b) { return keys[a].CompareTo(keys[b]); }
        }

        // Produces a topological canonical vertex order for the component using Hopcroft / McKay / Paige-Tarjan
        // 1-WL partition refinement (split by fixedV, degree, and sorted neighbour hit counts), breaking ties only
        // within equivariant cells by canonicalRank (for frame invariance whenever 1-WL yields singletons or orbits).
        static int[] BuildTopologicalCanonicalOrder(List<int> compVerts, bool[] fixedV,
            Dictionary<int, double>[] rowsExact, int[] canonicalRank)
        {
            return BuildTopologicalCanonicalOrder(compVerts, fixedV, rowsExact.Length, g => rowsExact[g].Keys, canonicalRank);
        }

        static int[] BuildTopologicalCanonicalOrder(List<int> compVerts, bool[] fixedV, int n,
            Func<int, IEnumerable<int>> neighbours, int[] canonicalRank)
        {
            int m = compVerts.Count;
            if (m <= 1) return compVerts.ToArray();

            var globalOf = new int[m];
            var localOf = new int[n];
            for (int i = 0; i < n; ++i) localOf[i] = -1;
            var tieRank = new int[m];
            for (int i = 0; i < m; ++i) {
                int g = compVerts[i];
                globalOf[i] = g;
                localOf[g] = i;
                tieRank[i] = canonicalRank != null ? canonicalRank[g] : g;
            }

            // Build symmetrized, deduplicated undirected CSR adjacency in local [0, m) indices (retaining cot==0 edges).
            var rawCount = new int[m];
            for (int li = 0; li < m; ++li) {
                foreach (int key in neighbours(globalOf[li])) {
                    int lu = localOf[key];
                    if (lu >= 0 && lu != li) { rawCount[li]++; rawCount[lu]++; }
                }
            }
            var rawPtr = new int[m + 1];
            for (int i = 0; i < m; ++i) rawPtr[i + 1] = rawPtr[i] + rawCount[i];
            var rawWrite = (int[])rawPtr.Clone();
            var adjIdx = new int[rawPtr[m]];
            for (int li = 0; li < m; ++li) {
                foreach (int key in neighbours(globalOf[li])) {
                    int lu = localOf[key];
                    if (lu >= 0 && lu != li) {
                        adjIdx[rawWrite[li]++] = lu;
                        adjIdx[rawWrite[lu]++] = li;
                    }
                }
            }
            var deg = new int[m];
            var adjPtr = new int[m + 1];
            var mark = new int[m];
            for (int i = 0; i < m; ++i) mark[i] = -1;
            int adjWrite = 0;
            for (int li = 0; li < m; ++li) {
                adjPtr[li] = adjWrite;
                int end = rawPtr[li + 1];
                for (int q = rawPtr[li]; q < end; ++q) {
                    int u = adjIdx[q];
                    if (mark[u] != li) {
                        mark[u] = li;
                        adjIdx[adjWrite++] = u;
                    }
                }
                deg[li] = adjWrite - adjPtr[li];
            }
            adjPtr[m] = adjWrite;

            var order = new int[m];
            for (int i = 0; i < m; ++i) order[i] = i;
            Array.Sort(order, (a, b) => {
                int f = (fixedV[globalOf[a]] ? 1 : 0).CompareTo(fixedV[globalOf[b]] ? 1 : 0);
                if (f != 0) return f;
                int d = deg[a].CompareTo(deg[b]);
                return d != 0 ? d : tieRank[a].CompareTo(tieRank[b]);
            });
            var inv = new int[m];
            for (int p = 0; p < m; ++p) inv[order[p]] = p;

            var cellStart = new int[m];
            var cellSize = new int[m];
            var cellOf = new int[m];
            var cellSorted = new bool[m];
            var inQueue = new bool[m];
            var queue = new int[m];
            int cellCount = 0, qHead = 0, qTail = 0, qCount = 0;

            // Indexed binary min-heap of non-singleton cells keyed by (cellSize asc, cellStart asc).
            var nsHeap = new int[m];
            var nsPos = new int[m];
            for (int i = 0; i < m; ++i) nsPos[i] = -1;
            int nsCount = 0;

            bool HeapLess(int c1, int c2)
            {
                int s1 = cellSize[c1], s2 = cellSize[c2];
                return s1 != s2 ? s1 < s2 : cellStart[c1] < cellStart[c2];
            }
            void HeapSiftUp(int pos)
            {
                int item = nsHeap[pos];
                while (pos > 0) {
                    int par = (pos - 1) >> 1;
                    int pc = nsHeap[par];
                    if (!HeapLess(item, pc)) break;
                    nsHeap[pos] = pc; nsPos[pc] = pos;
                    pos = par;
                }
                nsHeap[pos] = item; nsPos[item] = pos;
            }
            void HeapSiftDown(int pos)
            {
                int item = nsHeap[pos];
                while (true) {
                    int l = (pos << 1) + 1;
                    if (l >= nsCount) break;
                    int best = l;
                    int r = l + 1;
                    if (r < nsCount && HeapLess(nsHeap[r], nsHeap[l])) best = r;
                    if (!HeapLess(nsHeap[best], item)) break;
                    int bc = nsHeap[best];
                    nsHeap[pos] = bc; nsPos[bc] = pos;
                    pos = best;
                }
                nsHeap[pos] = item; nsPos[item] = pos;
            }
            void HeapPush(int c)
            {
                nsHeap[nsCount] = c;
                nsPos[c] = nsCount;
                HeapSiftUp(nsCount++);
            }
            void HeapUpdateOrRemove(int c)
            {
                int pos = nsPos[c];
                if (cellSize[c] > 1) {
                    if (pos < 0) { HeapPush(c); }
                    else { HeapSiftUp(pos); HeapSiftDown(nsPos[c]); }
                } else if (pos >= 0) {
                    int last = nsHeap[--nsCount];
                    nsPos[c] = -1;
                    if (pos < nsCount) {
                        nsHeap[pos] = last; nsPos[last] = pos;
                        HeapSiftUp(pos); HeapSiftDown(nsPos[last]);
                    }
                }
            }
            void Enqueue(int c)
            {
                if (!inQueue[c]) {
                    inQueue[c] = true;
                    queue[qTail++] = c;
                    if (qTail == m) qTail = 0;
                    ++qCount;
                }
            }

            {
                int i = 0;
                while (i < m) {
                    bool fx0 = fixedV[globalOf[order[i]]];
                    int deg0 = deg[order[i]];
                    int j = i + 1;
                    while (j < m && fixedV[globalOf[order[j]]] == fx0 && deg[order[j]] == deg0) ++j;
                    int cid = cellCount++;
                    cellStart[cid] = i;
                    cellSize[cid] = j - i;
                    cellSorted[cid] = true; // initial order already sorted by tieRank within (fixedV, deg)
                    for (int p = i; p < j; ++p) cellOf[order[p]] = cid;
                    if (j - i > 1) HeapPush(cid);
                    Enqueue(cid);
                    i = j;
                }
            }

            var hit = new int[m];
            var cellTouchHead = new int[m];
            for (int i = 0; i < m; ++i) cellTouchHead[i] = -1;
            var cellTouchCount = new int[m];
            var touchNext = new int[m];
            var touchedCells = new int[m];
            var cellStartComp = new KeyComparer(cellStart);
            var hitComp = new KeyComparer(hit);
            var tieComp = new KeyComparer(tieRank);
            int initTmp = m < 128 ? m : 128;
            var tmpVerts = new int[initTmp];
            var subStarts = new int[initTmp + 1];
            var subSizes = new int[initTmp + 1];

            void Refine()
            {
                while (qCount > 0) {
                    int s = queue[qHead++];
                    if (qHead == m) qHead = 0;
                    --qCount;
                    inQueue[s] = false;

                    int touchedCellCount = 0;
                    int s0 = cellStart[s], s1 = s0 + cellSize[s];
                    for (int p = s0; p < s1; ++p) {
                        int u = order[p];
                        int e0 = adjPtr[u], e1 = adjPtr[u + 1];
                        for (int e = e0; e < e1; ++e) {
                            int v = adjIdx[e];
                            if (hit[v] == 0) {
                                int cv = cellOf[v];
                                if (cellTouchCount[cv] == 0) touchedCells[touchedCellCount++] = cv;
                                touchNext[v] = cellTouchHead[cv];
                                cellTouchHead[cv] = v;
                                cellTouchCount[cv]++;
                            }
                            hit[v]++;
                        }
                    }

                    if (touchedCellCount > 1)
                        Array.Sort(touchedCells, 0, touchedCellCount, cellStartComp);

                    for (int tci = 0; tci < touchedCellCount; ++tci) {
                        int c = touchedCells[tci];
                        int k = cellTouchCount[c];
                        if (k > tmpVerts.Length) tmpVerts = new int[Math.Max(k, tmpVerts.Length * 2)];
                        int tv = cellTouchHead[c];
                        for (int ti = 0; ti < k; ++ti) {
                            tmpVerts[ti] = tv;
                            tv = touchNext[tv];
                        }
                        cellTouchHead[c] = -1;
                        cellTouchCount[c] = 0;

                        int st = cellStart[c], sz = cellSize[c];
                        if (sz <= 1) { hit[tmpVerts[0]] = 0; continue; }
                        if (k == sz) {
                            int h0 = hit[tmpVerts[0]];
                            bool allSame = true;
                            for (int ti = 1; ti < k; ++ti) {
                                if (hit[tmpVerts[ti]] != h0) { allSame = false; break; }
                            }
                            if (allSame) {
                                for (int ti = 0; ti < k; ++ti) hit[tmpVerts[ti]] = 0;
                                continue;
                            }
                        }

                        // Partition cell c in-place in O(k): untouched (hit==0) at [st .. boundary-1],
                        // touched (hit>0) moved to [boundary .. st+sz-1] and sorted by ascending hit[v].
                        int boundary = st + sz - k;
                        int back = st + sz - 1;
                        for (int ti = 0; ti < k; ++ti) {
                            int v = tmpVerts[ti];
                            int pos = inv[v];
                            if (pos < boundary) {
                                while (hit[order[back]] > 0) --back;
                                int w = order[back];
                                order[pos] = w; inv[w] = pos;
                                order[back] = v; inv[v] = back;
                                --back;
                            }
                        }

                        if (k <= 16) {
                            for (int i = 1; i < k; ++i) {
                                int vk = tmpVerts[i], hk = hit[vk], p = i - 1;
                                while (p >= 0 && hit[tmpVerts[p]] > hk) { tmpVerts[p + 1] = tmpVerts[p]; --p; }
                                tmpVerts[p + 1] = vk;
                            }
                        } else {
                            Array.Sort(tmpVerts, 0, k, hitComp);
                        }
                        for (int ti = 0; ti < k; ++ti) {
                            int v = tmpVerts[ti];
                            order[boundary + ti] = v;
                            inv[v] = boundary + ti;
                        }

                        if (k + 1 > subStarts.Length) {
                            int nc = Math.Max(k + 1, subStarts.Length * 2);
                            subStarts = new int[nc]; subSizes = new int[nc];
                        }
                        int subCount = 0;
                        if (k < sz) {
                            subStarts[subCount] = st;
                            subSizes[subCount++] = sz - k;
                        }
                        {
                            int p = boundary, end = st + sz;
                            while (p < end) {
                                int hp = hit[order[p]], q = p + 1;
                                while (q < end && hit[order[q]] == hp) ++q;
                                subStarts[subCount] = p;
                                subSizes[subCount++] = q - p;
                                p = q;
                            }
                        }

                        int maxIdx = 0;
                        for (int idx = 1; idx < subCount; ++idx)
                            if (subSizes[idx] > subSizes[maxIdx]) maxIdx = idx;
                        bool wasInQ = inQueue[c];
                        for (int idx = 0; idx < subCount; ++idx) {
                            int sst = subStarts[idx], ssz = subSizes[idx];
                            int cid;
                            if (idx == maxIdx) {
                                cid = c;
                                cellStart[cid] = sst; cellSize[cid] = ssz;
                                cellSorted[cid] = ssz <= 1;
                                HeapUpdateOrRemove(cid);
                            } else {
                                cid = cellCount++;
                                cellStart[cid] = sst; cellSize[cid] = ssz;
                                cellSorted[cid] = ssz <= 1;
                                for (int pp = sst; pp < sst + ssz; ++pp) cellOf[order[pp]] = cid;
                                if (ssz > 1) HeapPush(cid);
                            }
                            if (wasInQ || idx != maxIdx) Enqueue(cid);
                        }

                        for (int ti = 0; ti < k; ++ti) hit[tmpVerts[ti]] = 0;
                    }
                }
            }

            Refine();
            while (nsCount > 0) {
                int bestC = nsHeap[0];
                int st = cellStart[bestC], sz = cellSize[bestC];
                if (!cellSorted[bestC]) {
                    Array.Sort(order, st, sz, tieComp);
                    for (int p = st; p < st + sz; ++p) inv[order[p]] = p;
                    cellSorted[bestC] = true;
                }
                int v = order[st];
                int newC = cellCount++;
                cellStart[newC] = st; cellSize[newC] = 1;
                cellOf[v] = newC;
                cellSorted[newC] = true;
                cellStart[bestC] = st + 1; cellSize[bestC] = sz - 1;
                HeapUpdateOrRemove(bestC);
                Enqueue(newC);
                Refine();
            }

            var result = new int[m];
            for (int p = 0; p < m; ++p) result[p] = globalOf[order[p]];
            return result;
        }
    }
}
