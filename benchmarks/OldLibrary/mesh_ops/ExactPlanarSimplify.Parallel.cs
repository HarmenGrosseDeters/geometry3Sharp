// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact planar simplification: the parallel run over independent patches
namespace g3
{
    internal partial class ExactPlanarSimplify
    {
        // Partition active planar regions into edge-connected same-group patches, union patches coupled by any crease
        // candidate, and run independent components in parallel (each executing removals in dynamic min-degree order
        // with ComparePoints tie-breaks when MinDegreeOrder is enabled, or ComparePoints order otherwise, followed by
        // its own Lawson flips). Every cross-component border-edge query/write is tracked; if any pair of components
        // touches the same border edge (e.g., overlapping double-sided sheets), returns false so Run() falls back to
        // the untouched serial path. Otherwise merges in exact original and k-way (popDeg, candIdx) / (candIdx,
        // localAddIdx) order, producing output bit-identical to run_serial.
        [MethodImpl(JitHints.Optimize)]
        bool try_run_parallel(List<int> candidates)
        {
            int first = Tris.Count;
            int candCount = candidates.Count;
            int candStarCount = 0;

            if (ParallelGate) {
                // Cheap pre-check on candidate-star triangles only (all already have group[t] assigned during discovery):
                // union triangles sharing a candidate vertex or sharing a same-group edge. Flood-filling untouched mesh
                // triangles can only merge components further, never split one component into two, so localComps < 2
                // proves numComps == 1 without allocating O(Tris.Count) arrays or normalizing any untouched plane.
                var candTriToLocal = new Dictionary<int, int>();
                var candLocalTri = new List<int>();
                for (int ci = 0; ci < candCount; ++ci) {
                    int v = candidates[ci];
                    int vs = vtStart[v], ve = vtStart[v + 1];
                    for (int k = vs; k < ve; ++k) {
                        int t = vtTris[k];
                        if (candTriToLocal.ContainsKey(t) == false) {
                            candTriToLocal[t] = candLocalTri.Count;
                            candLocalTri.Add(t);
                        }
                    }
                }
                candStarCount = candLocalTri.Count;
                var localParent = new int[candStarCount];
                for (int i = 0; i < candStarCount; ++i)
                    localParent[i] = i;
                int localComps = candStarCount;
                for (int ci = 0; ci < candCount; ++ci) {
                    int v = candidates[ci];
                    int vs = vtStart[v], ve = vtStart[v + 1];
                    int r0 = uf_find(localParent, candTriToLocal[vtTris[vs]]);
                    for (int k = vs + 1; k < ve; ++k) {
                        int rk = uf_find(localParent, candTriToLocal[vtTris[k]]);
                        if (rk != r0) {
                            uf_union(localParent, r0, rk);
                            r0 = uf_find(localParent, r0);
                            localComps--;
                        }
                    }
                }
                if (localComps > 1) {
                    int edgeCap = (int)Math.Min((long)candStarCount * 2, int.MaxValue);
                    var edgeOwner = new Dictionary<(int, int, int), int>(edgeCap);
                    for (int lt = 0; lt < candStarCount && localComps > 1; ++lt) {
                        int t = candLocalTri[lt];
                        int g = group_of(t);
                        Index3i f = Tris[t];
                        for (int ek = 0; ek < 3; ++ek) {
                            int ea = f[ek], eb = f[(ek + 1) % 3];
                            var key = ea < eb ? (ea, eb, g) : (eb, ea, g);
                            int prev;
                            if (edgeOwner.TryGetValue(key, out prev)) {
                                int ra = uf_find(localParent, prev);
                                int rb = uf_find(localParent, lt);
                                if (ra != rb) {
                                    uf_union(localParent, ra, rb);
                                    localComps--;
                                }
                            } else {
                                edgeOwner[key] = lt;
                            }
                        }
                    }
                }
                if (localComps < 2) {
                    ParallelGateSkipped = true;
                    return false;
                }
            }

            // Global BFS work budget: if serial patch flood-fill visits far more untouched triangles, vertex-star
            // scan iterations, or untouched plane normalizations (4x BigInteger GCD each) than the candidate stars
            // themselves, its serial partitioning cost exceeds run_serial on the active stars, so bail out early.
            int baseSrcGroups = srcGroup.Count;
            long bfsBudget = ParallelGate && ParallelBfsBudgetFactor > 0
                ? (long)ParallelBfsBudgetFactor * candStarCount
                : (long)first;
            long probeBudget = ParallelGate && ParallelBfsProbeLimit > 0
                ? ParallelBfsProbeLimit
                : (ParallelGate && ParallelBfsBudgetFactor > 0 ? bfsBudget * 16 : long.MaxValue);
            long normBudget = ParallelGate && ParallelBfsBudgetFactor > 0
                ? Math.Max(64L, (long)baseSrcGroups * 2)
                : long.MaxValue;
            int initCap = (int)Math.Min((long)first, Math.Max(candStarCount > 0 ? (long)candStarCount * 2 : (long)first, 16L));
            var triPatch = new Dictionary<int, int>(initCap);
            var patchTris = new List<List<int>>();
            var bfs = new Queue<int>();
            int bfsVisited = 0;
            long bfsProbes = 0;

            // flood-fill same-group edge-connected patches starting from all candidate fans
            for (int ci = 0; ci < candCount; ++ci) {
                int v = candidates[ci];
                int vs = vtStart[v], ve = vtStart[v + 1];
                for (int k = vs; k < ve; ++k) {
                    int seed = vtTris[k];
                    if (triPatch.ContainsKey(seed))
                        continue;
                    int pid = patchTris.Count;
                    var pList = new List<int>();
                    patchTris.Add(pList);
                    int g = group_of(seed);
                    triPatch[seed] = pid;
                    bfs.Enqueue(seed);
                    bfsVisited++;
                    while (bfs.Count > 0) {
                        int u = bfs.Dequeue();
                        pList.Add(u);
                        Index3i f = Tris[u];
                        for (int ek = 0; ek < 3; ++ek) {
                            int a = f[ek], b = f[(ek + 1) % 3];
                            int da = vtStart[a + 1] - vtStart[a];
                            int db = vtStart[b + 1] - vtStart[b];
                            int scan = (da <= db) ? a : b;
                            int other = (da <= db) ? b : a;
                            int ss = vtStart[scan], se = vtStart[scan + 1];
                            for (int j = ss; j < se; ++j) {
                                bfsProbes++;
                                if (bfsProbes > probeBudget) {
                                    ParallelBfsVisited = bfsVisited;
                                    ParallelBfsProbes = bfsProbes;
                                    ParallelGateSkipped = true;
                                    return false;
                                }
                                int t2 = vtTris[j];
                                if (triPatch.ContainsKey(t2))
                                    continue;
                                Index3i f2 = Tris[t2];
                                if (f2.a != other && f2.b != other && f2.c != other)
                                    continue;
                                if (same_group_as(u, g, t2)) {
                                    triPatch[t2] = pid;
                                    bfs.Enqueue(t2);
                                    bfsVisited++;
                                }
                                if (bfsVisited > bfsBudget || (srcGroup.Count - baseSrcGroups) > normBudget) {
                                    ParallelBfsVisited = bfsVisited;
                                    ParallelBfsProbes = bfsProbes;
                                    ParallelGateSkipped = true;
                                    return false;
                                }
                            }
                        }
                    }
                }
            }
            ParallelBfsVisited = bfsVisited;
            ParallelBfsProbes = bfsProbes;

            int numPatches = patchTris.Count;
            if (numPatches < 2)
                return false;

            // union patches that share a crease candidate
            var parent = new int[numPatches];
            for (int p = 0; p < numPatches; ++p)
                parent[p] = p;
            for (int ci = 0; ci < candCount; ++ci) {
                int v = candidates[ci];
                int vs = vtStart[v], ve = vtStart[v + 1];
                int p0 = triPatch[vtTris[vs]];
                for (int k = vs + 1; k < ve; ++k) {
                    int pk = triPatch[vtTris[k]];
                    if (pk != p0)
                        uf_union(parent, p0, pk);
                }
            }

            // number connected components 0 .. numComps - 1
            var rootToComp = new int[numPatches];
            for (int p = 0; p < numPatches; ++p)
                rootToComp[p] = -1;
            int numComps = 0;
            for (int p = 0; p < numPatches; ++p) {
                int r = uf_find(parent, p);
                if (rootToComp[r] < 0)
                    rootToComp[r] = numComps++;
            }
            if (numComps < 2)
                return false;

            var compOrigTris = new List<int>[numComps];
            var compCands = new List<int>[numComps];
            for (int m = 0; m < numComps; ++m) {
                compOrigTris[m] = new List<int>();
                compCands[m] = new List<int>();
            }

            // build read-only triComp[t] (-1 outside active components) and triLocalIdx[t] only once parallel dispatch is confirmed
            var triComp = new int[first];
            for (int i = 0; i < first; ++i)
                triComp[i] = -1;
            var triLocalIdx = new int[first];
            for (int p = 0; p < numPatches; ++p) {
                int m = rootToComp[uf_find(parent, p)];
                List<int> src = patchTris[p];
                List<int> dst = compOrigTris[m];
                for (int i = 0; i < src.Count; ++i) {
                    int t = src[i];
                    triComp[t] = m;
                    triLocalIdx[t] = dst.Count;
                    dst.Add(t);
                }
            }

            var candComp = new int[candCount];
            var candLocalPos = new int[candCount];
            var compGlobalCand = new List<int>[numComps];
            for (int m = 0; m < numComps; ++m)
                compGlobalCand[m] = new List<int>();
            for (int ci = 0; ci < candCount; ++ci) {
                int v = candidates[ci];
                int m = triComp[vtTris[vtStart[v]]];
                candComp[ci] = m;
                candLocalPos[ci] = compCands[m].Count;
                compCands[m].Add(v);
                compGlobalCand[m].Add(ci);
            }

            ParallelComponents = numComps;
            var results = new ComponentResult[numComps];
            gParallel.ForRange(numComps, (m) => {
                var worker = new ComponentWorker(this, m, compOrigTris[m], compCands[m], triComp, triLocalIdx);
                results[m] = worker.Run();
            });

            // check for any cross-component border-edge conflict (W_{m1} intersects W_{m2} U Q_{m2} for m1 != m2)
            bool conflict = false;
            var writerComp = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int m = 0; m < numComps && conflict == false; ++m) {
                List<long> written = results[m].ChangedBorder;
                for (int i = 0; i < written.Count; ++i) {
                    long k = written[i];
                    int prev;
                    if (writerComp.TryGetValue(k, out prev)) {
                        if (prev != m) {
                            conflict = true;
                            break;
                        }
                    } else {
                        writerComp[k] = m;
                    }
                }
            }
            if (conflict == false && writerComp.Count > 0) {
                for (int m = 0; m < numComps && conflict == false; ++m) {
                    List<long> queried = results[m].QueriedBorder;
                    for (int i = 0; i < queried.Count; ++i) {
                        int w;
                        if (writerComp.TryGetValue(queried[i], out w) && w != m) {
                            conflict = true;
                            break;
                        }
                    }
                }
            }
            if (conflict) {
                ParallelComponents = 0;
                ParallelConflictFallback = true;
                return false;
            }

            // merge original triangle slots back (disjoint across components)
            for (int m = 0; m < numComps; ++m) {
                ComponentResult res = results[m];
                List<int> orig = compOrigTris[m];
                for (int lt = 0; lt < orig.Count; ++lt) {
                    int t = orig[lt];
                    Tris[t] = res.Tris[lt];
                    alive[t] = res.Alive[lt];
                }
                Removed += res.Removed;
                Flips += res.Flips;
                EarTests += res.EarTests;
                EarExactOrients += res.EarExactOrients;
                KernelFallbacks += res.KernelFallbacks;
                DelaunayScans += res.DelaunayScans;
                RemoveDegreeSum += res.RemoveDegreeSum;
            }
            // append new triangles in the exact global removal order of run_serial
            if (MinDegreeOrder) {
                var ptr = new int[numComps];
                var merge = new MinDegreeHeap(numComps);
                for (int m = 0; m < numComps; ++m) {
                    int[] popOrder = results[m].PopOrder;
                    if (popOrder.Length > 0)
                        merge.Push(m, results[m].PopDeg[0], compGlobalCand[m][popOrder[0]]);
                }
                while (merge.Count > 0) {
                    int poppedDeg;
                    int m = merge.Pop(out poppedDeg);
                    ComponentResult res = results[m];
                    int j = ptr[m]++;
                    int lp = res.PopOrder[j];
                    int ns = res.CandNewStart[lp];
                    int nc = res.CandNewCount[lp];
                    for (int i = 0; i < nc; ++i) {
                        int lt = ns + i;
                        Tris.Add(res.Tris[lt]);
                        group.Add(res.Grp[lt]);
                        alive.Add(res.Alive[lt]);
                    }
                    if (ptr[m] < res.PopOrder.Length) {
                        int nextLp = res.PopOrder[ptr[m]];
                        merge.Push(m, res.PopDeg[ptr[m]], compGlobalCand[m][nextLp]);
                    }
                }
            } else {
                for (int ci = 0; ci < candCount; ++ci) {
                    int m = candComp[ci];
                    int lp = candLocalPos[ci];
                    ComponentResult res = results[m];
                    int ns = res.CandNewStart[lp];
                    int nc = res.CandNewCount[lp];
                    for (int i = 0; i < nc; ++i) {
                        int lt = ns + i;
                        Tris.Add(res.Tris[lt]);
                        group.Add(res.Grp[lt]);
                        alive.Add(res.Alive[lt]);
                    }
                }
            }
            return true;
        }

        sealed class ComponentResult
        {
            public List<Index3i> Tris;
            public List<int> Grp;
            public List<bool> Alive;
            public int[] CandNewStart;
            public int[] CandNewCount;
            public int[] PopOrder;
            public int[] PopDeg;
            public List<long> QueriedBorder;
            public List<long> ChangedBorder;
            public int Removed;
            public int Flips;
            public long EarTests;
            public long EarExactOrients;
            public long KernelFallbacks;
            public long DelaunayScans;
            public long RemoveDegreeSum;
        }

        sealed class ComponentWorker
        {
            readonly ExactPlanarSimplify owner;
            readonly int compId;
            readonly int nOrig;
            readonly List<int> origTris;
            readonly List<int> candVerts;
            readonly int[] triComp;
            readonly int[] triLocalIdx;

            readonly List<Index3i> tris;
            readonly List<int> grp;
            readonly List<bool> alive;
            readonly List<int> triPos;

            readonly Dictionary<int, int> ptMap = new Dictionary<int, int>();
            readonly List<List<int>> lvTris = new List<List<int>>();
            readonly List<bool> lvBorder = new List<bool>();
            readonly List<bool> lvRemoved = new List<bool>();

            readonly HashSet<long> queriedSet = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly List<long> queriedList = new List<long>();
            readonly HashSet<long> changedSet = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly List<long> changedList = new List<long>();

            int removed;
            int flips;
            long earTests;
            long earExactOrients;
            long kernelFallbacks;
            long delaunayScans;
            long removeDegreeSum;

            public ComponentWorker(ExactPlanarSimplify owner, int compId, List<int> origTris, List<int> candVerts, int[] triComp, int[] triLocalIdx)
            {
                this.owner = owner;
                this.compId = compId;
                this.nOrig = origTris.Count;
                this.origTris = origTris;
                this.candVerts = candVerts;
                this.triComp = triComp;
                this.triLocalIdx = triLocalIdx;
                int cap = nOrig + candVerts.Count * 4;
                tris = new List<Index3i>(cap);
                grp = new List<int>(cap);
                alive = new List<bool>(cap);
                triPos = new List<int>(cap * 3);
                for (int i = 0; i < nOrig; ++i) {
                    int t = origTris[i];
                    tris.Add(owner.Tris[t]);
                    grp.Add(owner.group[t]);
                    alive.Add(true);
                    triPos.Add(-1); triPos.Add(-1); triPos.Add(-1);
                }
            }

            [MethodImpl(JitHints.Optimize)]
            int local_vert(int p)
            {
                int lv;
                if (ptMap.TryGetValue(p, out lv))
                    return lv;
                lv = lvTris.Count;
                ptMap[p] = lv;
                int s = owner.vtStart[p], e = owner.vtStart[p + 1];
                var list = new List<int>(Math.Max(6, e - s));
                bool border = false;
                for (int k = s; k < e; ++k) {
                    int t = owner.vtTris[k];
                    if (triComp[t] == compId) {
                        int lt = triLocalIdx[t];
                        set_tri_pos(triPos, tris, lt, p, -1, list.Count);
                        list.Add(lt);
                    } else {
                        border = true;
                    }
                }
                lvTris.Add(list);
                lvBorder.Add(border);
                lvRemoved.Add(false);
                return lv;
            }

            [MethodImpl(JitHints.Optimize)]
            List<int> local_incident(int p)
            {
                int lv = local_vert(p);
                List<int> l = lvTris[lv];
                if (l == null) {
                    l = new List<int>(6);
                    lvRemoved[lv] = false;
                    lvTris[lv] = l;
                }
                return l;
            }

            [MethodImpl(JitHints.Optimize)]
            void local_add_incident(int lt, int corner, int p)
            {
                List<int> l = local_incident(p);
                triPos[3 * lt + corner] = l.Count;
                l.Add(lt);
            }

            [MethodImpl(JitHints.Optimize)]
            void local_remove_incident(int lt, int corner, int p)
            {
                swap_remove(local_incident(p), tris, triPos, lt, corner, p);
            }

            [MethodImpl(JitHints.Optimize)]
            bool is_border(int p)
            {
                return lvBorder[local_vert(p)];
            }

            [MethodImpl(JitHints.Optimize)]
            void record_queried_border(long edgeKey)
            {
                if (queriedSet.Add(edgeKey))
                    queriedList.Add(edgeKey);
            }

            [MethodImpl(JitHints.Optimize)]
            void record_changed_border(long edgeKey)
            {
                if (changedSet.Add(edgeKey))
                    changedList.Add(edgeKey);
            }

            [MethodImpl(JitHints.Optimize)]
            Index3i local_at(int lt, int v)
            {
                Index3i f = tris[lt];
                return (f.a == v) ? f : (f.b == v) ? new Index3i(f.b, f.c, f.a) : new Index3i(f.c, f.a, f.b);
            }

            [MethodImpl(JitHints.Optimize)]
            bool has_external_edge(int a, int b)
            {
                int sa = owner.vtStart[a], ea = owner.vtStart[a + 1];
                int sb = owner.vtStart[b], eb = owner.vtStart[b + 1];
                int s = sa, e = ea, other = b;
                // Perf-only choice (output-equivalent): scanning the shorter CSR range checks the same external edges.
                if (eb - sb < ea - sa) { s = sb; e = eb; other = a; }
                for (int k = s; k < e; ++k) {
                    int t = owner.vtTris[k];
                    if (triComp[t] == compId)
                        continue;
                    Index3i f = owner.Tris[t];
                    if (f.a == other || f.b == other || f.c == other)
                        return true;
                }
                return false;
            }

            [MethodImpl(JitHints.Optimize)]
            bool local_has_edge(int a, int b)
            {
                int lva = local_vert(a);
                if (lvRemoved[lva])
                    return false;
                List<int> la = lvTris[lva];
                if (la != null) {
                    // (a local triangle with the edge is in the lists of both ends: the shorter list is scanned for it, which
                    // is O(1) instead of O(degree) next to a hub; the answer is the same)
                    List<int> scan = la;
                    int other = b;
                    int lvbScan;
                    if (ptMap.TryGetValue(b, out lvbScan) && lvRemoved[lvbScan] == false && lvTris[lvbScan] != null && lvTris[lvbScan].Count < la.Count) {
                        scan = lvTris[lvbScan];
                        other = a;
                    }
                    for (int i = 0; i < scan.Count; ++i) {
                        Index3i f = tris[scan[i]];
                        if (f.a == other || f.b == other || f.c == other)
                            return true;
                    }
                }
                if (lvBorder[lva] == false)
                    return false;
                int lvb = local_vert(b);
                if (lvBorder[lvb] == false)
                    return false;
                // Defensive read-set record: on a valid arrangement, an absent border chord (a, b) cannot be created
                // by another component unless the open segment lies inside both components' regions (in which case the
                // arrangement already contains edges along it), and concurrent creation by two components already collides
                // in changed-border sets.
                // Stryker disable once Statement: defensive read-set guard (equivalent on arrangement inputs)
                record_queried_border(ExactMeshArrangement.EdgeKey(a, b));
                return has_external_edge(a, b);
            }

            // the edges b - c of the triangles (v, b, c) around v, by EdgeKey (the link edges of v), once per removal
            [MethodImpl(JitHints.Optimize)]
            HashSet<long> local_link_edges(int v)
            {
                List<int> lv = local_incident(v);
                var set = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int i = 0; i < lv.Count; ++i) {
                    Index3i f = local_at(lv[i], v);
                    set.Add(ExactMeshArrangement.EdgeKey(f.b, f.c));
                }
                return set;
            }

            [MethodImpl(JitHints.Optimize)]
            List<List<int>> local_fan(int v)
            {
                List<int> list = local_incident(v);
                int n = list.Count;
                if (n < 3)
                    return null;
                var next = new Dictionary<int, int>(n);
                var ends = new HashSet<int>();
                for (int i = 0; i < n; ++i) {
                    int lt = list[i];
                    Index3i f = local_at(lt, v);
                    if (next.ContainsKey(f.b) || ends.Add(f.c) == false)
                        return null;
                    next[f.b] = lt;
                }
                int start = local_at(list[0], v).b;
                for (int i = 1; i < n; ++i) {
                    int b = local_at(list[i], v).b;
                    if (owner.arr.ComparePoints(b, start) < 0)
                        start = b;
                }
                var cycle = new List<int>(n);
                var tri = new List<int>(n);
                int x = start;
                for (int step = 0; step < n; ++step) {
                    int lt;
                    if (next.TryGetValue(x, out lt) == false)
                        return null;
                    cycle.Add(x);
                    tri.Add(lt);
                    x = local_at(lt, v).c;
                    if (x == start) {
                        if (step + 1 != n)
                            return null;
                        break;
                    }
                }
                if (cycle.Count != n || x != start)
                    return null;
                var features = new List<int>(2);
                for (int i = 0; i < n; ++i)
                    if (grp[tri[i]] != grp[tri[(i + n - 1) % n]]) {
                        if (features.Count == 2)
                            return null;
                        features.Add(i);
                    }
                var polys = new List<List<int>>();
                if (features.Count == 0) {
                    cycle.Add(grp[tri[0]]);
                    polys.Add(cycle);
                    return polys;
                }
                if (features.Count != 2)
                    return null;
                int i0 = features[0], i1 = features[1];
                int g0 = grp[tri[i0]], g1 = grp[tri[i1]];
                if (owner.groupPlane[g0] == owner.groupPlane[g1])
                    return null;
                var p0 = new List<int>();
                for (int i = i0; ; i = (i + 1) % n) {
                    p0.Add(cycle[i]);
                    if (i == i1) break;
                }
                var p1 = new List<int>();
                for (int i = i1; ; i = (i + 1) % n) {
                    p1.Add(cycle[i]);
                    if (i == i0) break;
                }
                p0.Add(g0);
                p1.Add(g1);
                polys.Add(p0);
                polys.Add(p1);
                return polys;
            }

            [MethodImpl(JitHints.Optimize)]
            int local_remove(int v, Dictionary<int, int> candOfPoint, MinDegreeHeap heap, List<int> touched)
            {
                List<List<int>> polys = local_fan(v);
                if (polys == null)
                    return 0;
                var add = new List<Index3i>();
                var addGroup = new List<int>();
                for (int pi = 0; pi < polys.Count; ++pi) {
                    List<int> poly = polys[pi];
                    int g = poly[poly.Count - 1];
                    poly.RemoveAt(poly.Count - 1);
                    if (owner.hole_clip(g, v, poly, polys.Count == 2, add, ref earTests, ref earExactOrients, ref kernelFallbacks) == false)
                        return 0;
                    while (addGroup.Count < add.Count)
                        addGroup.Add(g);
                }
                // (the link edges of v as a set: the old scan of v's triangles is linkEdges.Contains(EdgeKey(a, b)), the same answer
                // without a scan of v's triangles per edge)
                HashSet<long> linkEdges = local_link_edges(v);
                for (int i = 0; i < add.Count; ++i) {
                    Index3i f = add[i];
                    for (int k = 0; k < 3; ++k) {
                        int a = f[k], b = f[(k + 1) % 3];
                        if (local_has_edge(a, b) && linkEdges.Contains(ExactMeshArrangement.EdgeKey(a, b)) == false)
                            return 0;
                    }
                }
                for (int i = 0; i < add.Count; ++i) {
                    Index3i f = add[i];
                    for (int k = 0; k < 3; ++k) {
                        int a = f[k], b = f[(k + 1) % 3];
                        if (is_border(a) && is_border(b) && linkEdges.Contains(ExactMeshArrangement.EdgeKey(a, b)) == false)
                            record_changed_border(ExactMeshArrangement.EdgeKey(a, b));
                    }
                }
                int lvv = local_vert(v);
                List<int> lv = local_incident(v);
                removeDegreeSum += lv.Count;
                for (int i = 0; i < lv.Count; ++i) {
                    int lt = lv[i];
                    alive[lt] = false;
                    Index3i f = tris[lt];
                    if (f.a != v) {
                        local_remove_incident(lt, 0, f.a);
                        if (touched != null && candOfPoint.TryGetValue(f.a, out int lpa) && heap.Contains(lpa)) touched.Add(f.a);
                    }
                    if (f.b != v) {
                        local_remove_incident(lt, 1, f.b);
                        if (touched != null && candOfPoint.TryGetValue(f.b, out int lpb) && heap.Contains(lpb)) touched.Add(f.b);
                    }
                    if (f.c != v) {
                        local_remove_incident(lt, 2, f.c);
                        if (touched != null && candOfPoint.TryGetValue(f.c, out int lpc) && heap.Contains(lpc)) touched.Add(f.c);
                    }
                }
                lvTris[lvv] = null;
                lvRemoved[lvv] = true;
                for (int i = 0; i < add.Count; ++i) {
                    int lt = tris.Count;
                    Index3i f = add[i];
                    tris.Add(f);
                    grp.Add(addGroup[i]);
                    alive.Add(true);
                    triPos.Add(-1); triPos.Add(-1); triPos.Add(-1);
                    local_add_incident(lt, 0, f.a);
                    local_add_incident(lt, 1, f.b);
                    local_add_incident(lt, 2, f.c);
                }
                removed++;
                return add.Count;
            }

            [MethodImpl(JitHints.Optimize)]
            void local_delaunay()
            {
                long nGlobalOrig = owner.Tris.Count;
                var triStamp = new long[tris.Count];
                for (int lt = 0; lt < nOrig; ++lt)
                    triStamp[lt] = origTris[lt];
                for (int lt = nOrig; lt < tris.Count; ++lt)
                    triStamp[lt] = nGlobalOrig + (lt - nOrig);
                long stampClock = nGlobalOrig + (tris.Count - nOrig);

                var flipQueue = new List<long>();
                var queued = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int lt = nOrig; lt < tris.Count; ++lt)
                    if (alive[lt])
                        for (int k = 0; k < 3; ++k) {
                            int a = tris[lt][k], b = tris[lt][(k + 1) % 3];
                            if (queued.Add(ExactMeshArrangement.EdgeKey(a, b)))
                                flipQueue.Add(directed(a, b));
                        }
                var pending = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int i = 0; i < flipQueue.Count; ++i) {
                    long d = flipQueue[i];
                    pending.Add(ExactMeshArrangement.EdgeKey((int)(d >> 32), (int)(d & 0xFFFFFFFF)));
                }
                var work = new Queue<long>(flipQueue);
                var two = new List<int>(2);
                while (work.Count > 0) {
                    long e = work.Dequeue();
                    int x = (int)(e >> 32), y = (int)(e & 0xFFFFFFFF);
                    pending.Remove(ExactMeshArrangement.EdgeKey(x, y));
                    int lvx = local_vert(x);
                    if (lvRemoved[lvx])
                        continue;
                    int lvy = local_vert(y);
                    if (lvRemoved[lvy])
                        continue;
                    List<int> lx = lvTris[lvx], ly = lvTris[lvy];
                    List<int> lscan = (ly.Count < lx.Count) ? ly : lx;
                    int other = (ly.Count < lx.Count) ? x : y;
                    delaunayScans += lscan.Count;
                    two.Clear();
                    for (int i = 0; i < lscan.Count; ++i) {
                        int lt = lscan[i];
                        Index3i f = tris[lt];
                        if (f.a == other || f.b == other || f.c == other)
                            two.Add(lt);
                    }
                    if (two.Count != 2)
                        continue;
                    int ia = two[0], ib = two[1];
                    if (triStamp[ia] > triStamp[ib]) { int tmp = ia; ia = ib; ib = tmp; }
                    if (grp[ia] != grp[ib])
                        continue;
                    bool xyBorder = lvBorder[lvx] && lvBorder[lvy];
                    if (xyBorder) {
                        // Defensive read-set record: if has_external_edge(x, y) is true, another component also holds
                        // border edge (x, y) and cannot remove it (neither border endpoint can be removed, and
                        // local_delaunay skips any edge with an external copy). If it is false and this component
                        // flips (x, y), record_changed_border below already records the write.
                        // Stryker disable once Statement: defensive read-set guard (equivalent on arrangement inputs)
                        record_queried_border(ExactMeshArrangement.EdgeKey(x, y));
                        if (has_external_edge(x, y))
                            continue;
                    }
                    int g = grp[ia];
                    Index3i t1 = local_at(ia, x), t2 = local_at(ib, x);
                    if (t1.b != y) { Index3i tmp = t1; t1 = t2; t2 = tmp; }
                    if (t1.b != y || t2.c != y)
                        continue;
                    int p = t1.c, q = t2.b;
                    if (p == q || owner.groupSign[g] * owner.arr.InCircle(owner.groupTri[g], x, y, p, q) <= 0)
                        continue;
                    if (owner.orient(g, p, x, q) <= 0 || owner.orient(g, q, y, p) <= 0 || local_has_edge(p, q))
                        continue;
                    if (xyBorder)
                        record_changed_border(ExactMeshArrangement.EdgeKey(x, y));
                    if (is_border(p) && is_border(q))
                        record_changed_border(ExactMeshArrangement.EdgeKey(p, q));
                    Index3i fa = tris[ia], fb = tris[ib];
                    local_remove_incident(ia, 0, fa.a); local_remove_incident(ia, 1, fa.b); local_remove_incident(ia, 2, fa.c);
                    local_remove_incident(ib, 0, fb.a); local_remove_incident(ib, 1, fb.b); local_remove_incident(ib, 2, fb.c);
                    tris[ia] = new Index3i(p, x, q);
                    tris[ib] = new Index3i(q, y, p);
                    local_add_incident(ia, 0, p); local_add_incident(ia, 1, x); local_add_incident(ia, 2, q);
                    local_add_incident(ib, 0, q); local_add_incident(ib, 1, y); local_add_incident(ib, 2, p);
                    triStamp[ia] = ++stampClock;
                    triStamp[ib] = ++stampClock;
                    flips++;
                    long e0 = directed(x, q), e1 = directed(q, y), e2 = directed(y, p), e3 = directed(p, x);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(x, q))) work.Enqueue(e0);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(q, y))) work.Enqueue(e1);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(y, p))) work.Enqueue(e2);
                    if (pending.Add(ExactMeshArrangement.EdgeKey(p, x))) work.Enqueue(e3);
                }
            }

            [MethodImpl(JitHints.Optimize)]
            public ComponentResult Run()
            {
                int nCand = candVerts.Count;
                var candNewStart = new int[nCand];
                var candNewCount = new int[nCand];
                int[] popOrder = null;
                int[] popDeg = null;
                if (owner.MinDegreeOrder) {
                    popOrder = new int[nCand];
                    popDeg = new int[nCand];
                    var candOfPoint = new Dictionary<int, int>(nCand);
                    var heap = new MinDegreeHeap(nCand);
                    for (int lp = 0; lp < nCand; ++lp) {
                        int v = candVerts[lp];
                        candOfPoint[v] = lp;
                        heap.Push(lp, owner.vtStart[v + 1] - owner.vtStart[v], lp);
                    }
                    var touched = new List<int>(16);
                    int step = 0;
                    while (heap.Count > 0) {
                        int d;
                        int lp = heap.Pop(out d);
                        popOrder[step] = lp;
                        popDeg[step] = d;
                        step++;
                        int v = candVerts[lp];
                        candNewStart[lp] = tris.Count;
                        touched.Clear();
                        int nc = local_remove(v, candOfPoint, heap, touched);
                        candNewCount[lp] = nc;
                        if (nc > 0) {
                            for (int i = 0; i < touched.Count; ++i) {
                                int u = touched[i];
                                int lvu = local_vert(u);
                                List<int> lu = lvTris[lvu];
                                heap.Update(candOfPoint[u], lu != null ? lu.Count : 0);
                            }
                        }
                    }
                } else {
                    for (int i = 0; i < nCand; ++i) {
                        candNewStart[i] = tris.Count;
                        candNewCount[i] = local_remove(candVerts[i], null, null, null);
                    }
                }
                local_delaunay();
                return new ComponentResult {
                    Tris = tris,
                    Grp = grp,
                    Alive = alive,
                    CandNewStart = candNewStart,
                    CandNewCount = candNewCount,
                    PopOrder = popOrder,
                    PopDeg = popDeg,
                    QueriedBorder = queriedList,
                    ChangedBorder = changedList,
                    Removed = removed,
                    Flips = flips,
                    EarTests = earTests,
                    EarExactOrients = earExactOrients,
                    KernelFallbacks = kernelFallbacks,
                    DelaunayScans = delaunayScans,
                    RemoveDegreeSum = removeDegreeSum
                };
            }
        }
    }
}
