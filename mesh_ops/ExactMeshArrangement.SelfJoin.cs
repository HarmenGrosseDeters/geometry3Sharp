// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // P2: candidate pairs, within a mesh and between meshes
    internal partial class ExactMeshArrangement
    {
        // the candidate pairs of triangle ka of mesh ma with the triangles of mesh mb (tree) whose boxes overlap box,
        // appended to found (created when needed); hits: a buffer. Returns the number of pairs within one mesh.
        [ThreadStatic] static double[] candidateAxesBuf;

        [MethodImpl(JitHints.Optimize)]
        int candidates(int ma, int ka, int mb, AxisAlignedBox3d box, TriangleBoxTree tree, List<int> hits, bool useTighterBv, ref List<long> found, ref long cornerPairs)
        {
            InputTriangle T = Triangles[MeshTriangles[ma][ka]];
            if (T.Degenerate || Culled[MeshTriangles[ma][ka]])
                return 0;
            int self = 0;
            hits.Clear();
            // (#2359 Stage 1) for slanted long thin triangles, prune BVH nodes & leaves via TriangleSeparatingAxes.BoxApart
            if (useTighterBv && OutlierBoxPartition.IsSlantedThin(ref box, T.V0, T.V1, T.V2)) {
                double[] ax = candidateAxesBuf ?? (candidateAxesBuf = new double[TriangleSeparatingAxes.Stride]);
                TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, ax, 0);
                tree.QueryAgainstAxes(box, ax, 0, hits);
            } else {
                tree.Query(box, hits);
            }
            foreach (int kb in hits) {
                if (ma == mb && kb <= ka)
                    continue;
                InputTriangle U = Triangles[MeshTriangles[mb][kb]];
                if (U.Degenerate || Culled[MeshTriangles[mb][kb]])
                    continue;
                if (ma == mb) {
                    if (touch_only(T, U))
                        continue;
                } else if (drop_corner_contact(MeshTriangles[ma][ka], MeshTriangles[mb][kb])) {
                    cornerPairs++;
                    continue;
                } else if (separated(T, U))
                    continue;
                if (ma == mb)
                    self++;
                if (found == null)
                    found = new List<long>();
                found.Add(((long)MeshTriangles[ma][ka] << 32) | (uint)MeshTriangles[mb][kb]);
            }
            return self;
        }

        // the candidate pairs within each mesh (boxes overlap, not only touching), appended to pairs as (smaller,
        // larger triangle index); returns their number. The self-join's work items run in parallel, each into a
        // list of its own; the lists are appended in the order of the items, so the result depends only on the trees.
        // A mesh with culled triangles is joined over a tree of its kept triangles only (built here from their boxes, in
        // triangle order): the traversal then costs what the kept part costs, not the whole mesh (T3b: for A ∩ B, A's
        // self-join shrinks to its part near B). The winding queries keep the full tree (Trees).
        [MethodImpl(JitHints.Optimize)]
        int self_pairs(List<AxisAlignedBox3d>[] boxes, TriangleBoxTree[] trees, List<long> pairs)
        {
            int self = 0;
            for (int m = 0; m < Meshes.Count; ++m) {
                List<int> tris = MeshTriangles[m];
                if (tris.Count < 2)
                    continue;
                if (skip_self_pairs(m)) {
                    SkippedSelfJoins++;
                    continue;
                }
                if (has_precomputed_self_pairs(m)) {
                    self += precomputed_self_pairs(m, pairs);
                    continue;
                }
                TriangleBoxTree tree = trees[m];
                // (map: the indices into tris of the kept triangles, increasing; null if none of the mesh is culled)
                int[] map = null;
                int culledHere = 0;
                foreach (int ti in tris)
                    if (Culled[ti])
                        culledHere++;
                List<AxisAlignedBox3d> joinBoxes = boxes[m];
                if (culledHere > 0) {
                    map = new int[tris.Count - culledHere];
                    var keptBoxes = new List<AxisAlignedBox3d>(map.Length);
                    for (int k = 0, j = 0; k < tris.Count; ++k)
                        if (Culled[tris[k]] == false) {
                            map[j++] = k;
                            keptBoxes.Add(boxes[m][k]);
                        }
                    if (map.Length < 2)
                        continue;
                    joinBoxes = keptBoxes;
                }
                // (#2230 Step 1) hub-star decomposition: replace O(d^2) within-star box pairs with MeshStarIntersections
                int hubDegree = HubDegreeOverrideOnThisThread > 0 ? Math.Max(2, HubDegreeOverrideOnThisThread) : DefaultHubDegree;
                if (DisableHubJoinOnThisThread == false && joinBoxes.Count >= hubDegree) {
                    int[] hubPoints, hubIndex;
                    int minPt;
                    if (find_hubs_in_mesh(tris, map, joinBoxes.Count, hubDegree, out hubPoints, out hubIndex, out minPt)) {
                        self += self_pairs_hubs(tris, map, joinBoxes, hubPoints, hubIndex, minPt, pairs);
                        continue;
                    }
                }
                // (#2359 Stage 1) selective outlier partition + BVH node-slab culling for rotated thin strips
                OutlierBoxPartition.GetTriangleDelegate getTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    InputTriangle t = Triangles[tris[map == null ? idx : map[idx]]];
                    v0 = t.V0; v1 = t.V1; v2 = t.V2;
                };
                OutlierBoxPartition part = OutlierBoxPartition.TryBuild(joinBoxes.Count, joinBoxes, getTri);
                if (part != null) {
                    self += self_pairs_partitioned(tris, map, part, getTri, pairs);
                    continue;
                }
                // (#2230 step 2) long thin triangles tilted against the axes: boxes in a frame aligned to them, the same pairs
                List<AxisAlignedBox3d> alignedBoxes = ExactMeshAlignedBoxes.TryBuild(joinBoxes, getTri, out _);
                if (alignedBoxes != null)
                    tree = new TriangleBoxTree(alignedBoxes);
                else if (culledHere > 0)
                    tree = new TriangleBoxTree(joinBoxes);
                List<Index2i> tasks = tree.SelfPairTasks(SelfJoinTasks);
                var found = new List<long>[tasks.Count];
                gParallel.ForRange(tasks.Count, () => new List<Index2i>(), (k, boxPairs) => {
                    boxPairs.Clear();
                    tree.SelfPairs(tasks[k], boxPairs);
                    List<long> list = null;
                    foreach (Index2i bp in boxPairs) {
                        int la = Math.Min(bp.a, bp.b), lb = Math.Max(bp.a, bp.b);
                        int ka = map == null ? la : map[la], kb = map == null ? lb : map[lb];
                        InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                        if (T.Degenerate || U.Degenerate || touch_only(T, U))
                            continue;
                        (list ?? (list = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                    }
                    found[k] = list;
                });
                foreach (List<long> list in found)
                    if (list != null) {
                        pairs.AddRange(list);
                        self += list.Count;
                    }
            }
            return self;
        }

        // (#2359 Stage 1) partitioned self-join: disjoint (N,N), (O,N), (O,O) work items appended in fixed item order
        [MethodImpl(JitHints.Optimize)]
        int self_pairs_partitioned(List<int> tris, int[] map, OutlierBoxPartition part,
            OutlierBoxPartition.GetTriangleDelegate getTri, List<long> pairs)
        {
            int self = 0;
            // 1) Normal-Normal self-join
            if (part.NormTree != null) {
                List<Index2i> normTasks = part.NormTree.SelfPairTasks(SelfJoinTasks);
                var normFound = new List<long>[normTasks.Count];
                int[] normIdx = part.NormalIndices;
                gParallel.ForRange(normTasks.Count, () => new List<Index2i>(), (k, boxPairs) => {
                    boxPairs.Clear();
                    part.NormTree.SelfPairs(normTasks[k], boxPairs);
                    List<long> list = null;
                    foreach (Index2i bp in boxPairs) {
                        int la = normIdx[bp.a], lb = normIdx[bp.b];
                        if (la > lb) { int tmp = la; la = lb; lb = tmp; }
                        int ka = map == null ? la : map[la], kb = map == null ? lb : map[lb];
                        InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                        if (T.Degenerate || U.Degenerate || touch_only(T, U))
                            continue;
                        (list ?? (list = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                    }
                    normFound[k] = list;
                });
                foreach (List<long> list in normFound)
                    if (list != null) { pairs.AddRange(list); self += list.Count; }

                // 2) Outlier -> Normal BVH node-slab culled queries (disjoint from N-N and O-O)
                int outCount = part.OutlierIndices.Length;
                var outNormFound = new List<long>[outCount];
                int[] outIdx = part.OutlierIndices;
                AxisAlignedBox3d[] outBoxes = part.OutlierBoxes;
                double[] outAxes = part.OutlierAxes;
                gParallel.ForRange(outCount, () => new List<int>(), (oi, hits) => {
                    int la0 = outIdx[oi];
                    int ka0 = map == null ? la0 : map[la0];
                    InputTriangle T0 = Triangles[tris[ka0]];
                    if (T0.Degenerate)
                        return;
                    hits.Clear();
                    part.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, hits);
                    List<long> list = null;
                    for (int h = 0; h < hits.Count; ++h) {
                        int lb0 = normIdx[hits[h]];
                        int kb0 = map == null ? lb0 : map[lb0];
                        int ka = ka0, kb = kb0;
                        InputTriangle T = T0, U = Triangles[tris[kb0]];
                        if (U.Degenerate)
                            continue;
                        if (ka > kb) { int tmp = ka; ka = kb; kb = tmp; InputTriangle tmpT = T; T = U; U = tmpT; }
                        if (touch_only(T, U))
                            continue;
                        (list ?? (list = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                    }
                    outNormFound[oi] = list;
                });
                foreach (List<long> list in outNormFound)
                    if (list != null) { pairs.AddRange(list); self += list.Count; }
            }

            // 3) Outlier-Outlier (already axis-filtered and canonically deduplicated)
            long[] ooCands = part.CollectOutlierOutlierCandidates(getTri, out _);
            if (ooCands.Length > 0) {
                const int Block = 1024;
                int blocks = (ooCands.Length + Block - 1) / Block;
                var ooFound = new List<long>[blocks];
                int[] outIdx = part.OutlierIndices;
                gParallel.ForRange(blocks, (b) => {
                    int end = Math.Min(ooCands.Length, (b + 1) * Block);
                    List<long> list = null;
                    for (int q = b * Block; q < end; ++q) {
                        long pr = ooCands[q];
                        int la = outIdx[(int)(pr >> 32)], lb = outIdx[(int)(uint)pr];
                        if (la > lb) { int tmp = la; la = lb; lb = tmp; }
                        int ka = map == null ? la : map[la], kb = map == null ? lb : map[lb];
                        InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                        if (T.Degenerate || U.Degenerate || touch_only(T, U))
                            continue;
                        (list ?? (list = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                    }
                    ooFound[b] = list;
                });
                foreach (List<long> list in ooFound)
                    if (list != null) { pairs.AddRange(list); self += list.Count; }
            }
            return self;
        }

        // (#2230 Step 1) one unit of hub-star self-pair work, each into its own list so output order is schedule-independent
        struct HubJoinItem
        {
            public int Kind;    // 0: withoutHub self, 1: hub group vs withoutHub, 2: hub group vs hub group, 3: star candidates, 4: star fallback all-pairs, 5: withoutHub O->N, 6: withoutHub O-O
            public int A, B, From, To;
        }

        const int HubChunkTriangles = 2048, HubChunkKeys = 4096, HubChunkPairs = 1 << 18;

        // find all exact input point ids with degree >= hubDegree among the kept non-degenerate triangles of one mesh,
        // in strictly ascending point-id order. Uses a dense array when point ids are compact, else sorts 3*activeCount ids.
        bool find_hubs_in_mesh(List<int> tris, int[] map, int count, int hubDegree,
            out int[] hubPoints, out int[] hubIndex, out int minPt)
        {
            hubPoints = null;
            hubIndex = null;
            minPt = 0;
            int activeCount = 0;
            int pMin = int.MaxValue, pMax = int.MinValue;
            for (int i = 0; i < count; ++i) {
                int ti = tris[map == null ? i : map[i]];
                if (triDegenerate[ti])
                    continue;
                Index3i c = triCorners[ti];
                if (c.a == c.b || c.b == c.c || c.c == c.a)
                    continue;
                activeCount++;
                if (c.a < pMin) pMin = c.a; if (c.a > pMax) pMax = c.a;
                if (c.b < pMin) pMin = c.b; if (c.b > pMax) pMax = c.b;
                if (c.c < pMin) pMin = c.c; if (c.c > pMax) pMax = c.c;
            }
            if (activeCount < hubDegree)
                return false;

            long span = (long)pMax - pMin + 1;
            long denseLimit = Math.Min((long)int.MaxValue / 4, Math.Max(4096L, 4L * activeCount));
            if (span > 0 && span <= denseLimit) {
                var deg = new int[(int)span];
                for (int i = 0; i < count; ++i) {
                    int ti = tris[map == null ? i : map[i]];
                    if (triDegenerate[ti])
                        continue;
                    Index3i c = triCorners[ti];
                    if (c.a == c.b || c.b == c.c || c.c == c.a)
                        continue;
                    deg[c.a - pMin]++;
                    deg[c.b - pMin]++;
                    deg[c.c - pMin]++;
                }
                List<int> list = null;
                for (int d = 0; d < deg.Length; ++d)
                    if (deg[d] >= hubDegree)
                        (list ?? (list = new List<int>())).Add(pMin + d);
                if (list == null)
                    return false;
                hubPoints = list.ToArray();
                hubIndex = new int[(int)span];
                for (int d = 0; d < hubIndex.Length; ++d)
                    hubIndex[d] = -1;
                for (int h = 0; h < hubPoints.Length; ++h)
                    hubIndex[hubPoints[h] - pMin] = h;
                minPt = pMin;
                return true;
            }

            var pts = new int[3 * activeCount];
            int pos = 0;
            for (int i = 0; i < count; ++i) {
                int ti = tris[map == null ? i : map[i]];
                if (triDegenerate[ti])
                    continue;
                Index3i c = triCorners[ti];
                if (c.a == c.b || c.b == c.c || c.c == c.a)
                    continue;
                pts[pos++] = c.a;
                pts[pos++] = c.b;
                pts[pos++] = c.c;
            }
            Array.Sort(pts);
            List<int> sparseList = null;
            for (int i = 0; i < pts.Length; ) {
                int p = pts[i], j = i + 1;
                while (j < pts.Length && pts[j] == p) j++;
                if (j - i >= hubDegree)
                    (sparseList ?? (sparseList = new List<int>())).Add(p);
                i = j;
            }
            if (sparseList == null)
                return false;
            hubPoints = sparseList.ToArray();
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int hub_of(int pt, int[] hubPoints, int[] hubIndex, int minPt)
        {
            if (hubIndex != null) {
                int d = pt - minPt;
                return (uint)d < (uint)hubIndex.Length ? hubIndex[d] : -1;
            }
            int idx = Array.BinarySearch(hubPoints, pt);
            return idx >= 0 ? idx : -1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        int shared_hub_of(int ti, int ui, int[] hubPoints, int[] hubIndex, int minPt)
        {
            Index3i x = triCorners[ti], y = triCorners[ui];
            int best = int.MaxValue;
            int h = hub_of(x.a, hubPoints, hubIndex, minPt);
            if (h >= 0 && h < best && (x.a == y.a || x.a == y.b || x.a == y.c)) best = h;
            h = hub_of(x.b, hubPoints, hubIndex, minPt);
            if (h >= 0 && h < best && (x.b == y.a || x.b == y.b || x.b == y.c)) best = h;
            h = hub_of(x.c, hubPoints, hubIndex, minPt);
            if (h >= 0 && h < best && (x.c == y.a || x.c == y.b || x.c == y.c)) best = h;
            return best == int.MaxValue ? -1 : best;
        }

        // (#2230 Step 1) hub-star self-pair join for one mesh, composing with OutlierBoxPartition (#2448) on withoutHub.
        // Every unordered pair of kept non-degenerate triangles is covered in exactly one disjoint work item:
        //   - neither has a hub: Kind 0 (or 0/5/6 with OutlierBoxPartition on withoutHub)
        //   - one has a hub, one has none: Kind 1
        //   - both have hubs, share none: Kind 2 (touching hub-group AABBs, skipping pairs that share a hub)
        //   - share >= 1 hub: Kind 3 (MeshStarIntersections.Candidates) or Kind 4 (all-pairs fallback) of their smallest shared hub
        // Every surviving pair is decided by the same exact touch_only(T, U) and packed as ((long)tris[ka] << 32) | (uint)tris[kb]
        // with ka < kb, appended in fixed item order. Output is 100% bit-identical to the plain box-tree self-join.
        [MethodImpl(JitHints.Optimize)]
        int self_pairs_hubs(List<int> tris, int[] map, List<AxisAlignedBox3d> joinBoxes,
            int[] hubPoints, int[] hubIndex, int minPt, List<long> pairs)
        {
            int count = joinBoxes.Count, nh = hubPoints.Length;
            var members = new List<int>[nh];
            var starLists = new List<int>[nh];
            var withoutHub = new List<int>();
            for (int i = 0; i < count; ++i) {
                int ti = tris[map == null ? i : map[i]];
                if (triDegenerate[ti])
                    continue;
                Index3i c = triCorners[ti];
                if (c.a == c.b || c.b == c.c || c.c == c.a)
                    continue;
                int h0 = hub_of(c.a, hubPoints, hubIndex, minPt);
                int h1 = hub_of(c.b, hubPoints, hubIndex, minPt);
                int h2 = hub_of(c.c, hubPoints, hubIndex, minPt);
                int g = int.MaxValue;
                if (h0 >= 0) {
                    if (h0 < g) g = h0;
                    (starLists[h0] ?? (starLists[h0] = new List<int>())).Add(i);
                }
                if (h1 >= 0 && h1 != h0) {
                    if (h1 < g) g = h1;
                    (starLists[h1] ?? (starLists[h1] = new List<int>())).Add(i);
                }
                if (h2 >= 0 && h2 != h0 && h2 != h1) {
                    if (h2 < g) g = h2;
                    (starLists[h2] ?? (starLists[h2] = new List<int>())).Add(i);
                }
                if (g == int.MaxValue)
                    withoutHub.Add(i);
                else
                    (members[g] ?? (members[g] = new List<int>())).Add(i);
            }

            TriangleBoxTree treeN = null;
            OutlierBoxPartition partN = null;
            long[] ooCandsN = null;
            if (withoutHub.Count > 0) {
                var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                for (int i = 0; i < withoutHub.Count; ++i)
                    nb.Add(joinBoxes[withoutHub[i]]);
                OutlierBoxPartition.GetTriangleDelegate getNoHubTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    int li = withoutHub[idx];
                    InputTriangle t = Triangles[tris[map == null ? li : map[li]]];
                    v0 = t.V0; v1 = t.V1; v2 = t.V2;
                };
                if (Cancellation.IsCancellationRequested)
                    return 0;
                partN = OutlierBoxPartition.TryBuild(withoutHub.Count, nb, getNoHubTri);
                if (partN != null) {
                    if (Cancellation.IsCancellationRequested)
                        return 0;
                    ooCandsN = partN.CollectOutlierOutlierCandidates(getNoHubTri, out _);
                }
            }
            // (#2230 step 2) a tilted fan or wall of long thin triangles: every box below in a frame aligned to them, the same
            // pairs. Not with the partition, whose trees and axes are those of the world boxes
            Matrix3d frame = Matrix3d.Identity;
            if (partN == null) {
                List<AxisAlignedBox3d> aligned = ExactMeshAlignedBoxes.TryBuild(joinBoxes, (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    InputTriangle t = Triangles[tris[map == null ? idx : map[idx]]];
                    v0 = t.V0; v1 = t.V1; v2 = t.V2;
                }, out frame);
                if (aligned != null)
                    joinBoxes = aligned;
                if (withoutHub.Count > 0) {
                    var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                    for (int i = 0; i < withoutHub.Count; ++i)
                        nb.Add(joinBoxes[withoutHub[i]]);
                    treeN = new TriangleBoxTree(nb);
                }
            }

            var treeG = new TriangleBoxTree[nh];
            var boxG = new AxisAlignedBox3d[nh];
            for (int g = 0; g < nh; ++g) {
                if (members[g] == null) continue;
                var gb = new List<AxisAlignedBox3d>(members[g].Count);
                AxisAlignedBox3d u = AxisAlignedBox3d.Empty;
                foreach (int li in members[g]) {
                    AxisAlignedBox3d b = joinBoxes[li];
                    gb.Add(b);
                    u.Contain(b);
                }
                treeG[g] = new TriangleBoxTree(gb);
                boxG[g] = u;
            }

            // star candidates per hub (starLists[h] is already strictly ascending in local index i)
            var starTris = new int[nh][];
            var starKeys = new long[nh][];
            var starAll = new bool[nh];
            gParallel.ForRange(nh, (h) => {
                if (Cancellation.IsCancellationRequested)
                    return;
                List<int> list = starLists[h];
                if (list == null || list.Count < 2) {
                    starTris[h] = list == null ? new int[0] : list.ToArray();
                    starKeys[h] = new long[0];
                    return;
                }
                int hp = hubPoints[h];
                int d = list.Count;
                var a = new Vector3d[d];
                var b = new Vector3d[d];
                Vector3d hubPos = Vector3d.Zero;
                bool hasHubPos = false;
                for (int k = 0; k < d; ++k) {
                    int li = list[k];
                    int ti = tris[map == null ? li : map[li]];
                    Index3i c = triCorners[ti];
                    InputTriangle T = Triangles[ti];
                    int first = -1;
                    for (int corner = 0; corner < 3; ++corner) {
                        int pt = corner == 0 ? c.a : (corner == 1 ? c.b : c.c);
                        Vector3d vp = corner == 0 ? T.V0 : (corner == 1 ? T.V1 : T.V2);
                        if (pt == hp) {
                            if (!hasHubPos) { hubPos = vp; hasHubPos = true; }
                            continue;
                        }
                        if (first < 0) { a[k] = vp; first = corner; }
                        else b[k] = vp;
                    }
                }
                starTris[h] = list.ToArray();
                starKeys[h] = gs.MeshStarIntersections.Candidates(hubPos, a, b, d);
                starAll[h] = starKeys[h] == null;
            });
            if (Cancellation.IsCancellationRequested)
                return 0;

            int allPairsStars = 0;
            for (int h = 0; h < nh; ++h)
                if (starAll[h]) allPairsStars++;
            SelfJoinHubs += nh;
            SelfJoinStarsAllPairs += allPairsStars;

            // build disjoint work items in a fixed deterministic order
            var items = new List<HubJoinItem>();
            TriangleBoxTree selfTree = partN != null ? partN.NormTree : treeN;
            List<Index2i> tasksN = selfTree != null ? selfTree.SelfPairTasks(SelfJoinTasks) : null;
            if (tasksN != null)
                for (int k = 0; k < tasksN.Count; ++k)
                    items.Add(new HubJoinItem { Kind = 0, A = k });
            if (partN != null) {
                if (partN.NormTree != null) {
                    const int OutBlock = 16;
                    for (int from = 0; from < partN.OutlierIndices.Length; from += OutBlock)
                        items.Add(new HubJoinItem { Kind = 5, From = from, To = Math.Min(partN.OutlierIndices.Length, from + OutBlock) });
                }
                if (ooCandsN != null && ooCandsN.Length > 0) {
                    const int OoBlock = 1024;
                    for (int from = 0; from < ooCandsN.Length; from += OoBlock)
                        items.Add(new HubJoinItem { Kind = 6, From = from, To = Math.Min(ooCandsN.Length, from + OoBlock) });
                }
            }
            for (int g = 0; g < nh; ++g) {
                if (members[g] == null) continue;
                if (treeN != null || partN != null)
                    for (int from = 0; from < members[g].Count; from += HubChunkTriangles)
                        items.Add(new HubJoinItem { Kind = 1, A = g, From = from, To = Math.Min(members[g].Count, from + HubChunkTriangles) });
            }

            // hub-group pairs whose boxes overlap, sorted ascending by (g, g2)
            var gids = new List<int>();
            var gboxes = new List<AxisAlignedBox3d>();
            for (int g = 0; g < nh; ++g)
                if (members[g] != null) { gids.Add(g); gboxes.Add(boxG[g]); }
            var touching = new List<Index2i>();
            if (gids.Count > 1) {
                var gTree = new TriangleBoxTree(gboxes);
                var gPairs = new List<Index2i>();
                foreach (Index2i task in gTree.SelfPairTasks(1))
                    gTree.SelfPairs(task, gPairs);
                foreach (Index2i pr in gPairs) {
                    int x = gids[pr.a], y = gids[pr.b];
                    touching.Add(x < y ? new Index2i(x, y) : new Index2i(y, x));
                }
                touching.Sort((u, v) => u.a != v.a ? u.a.CompareTo(v.a) : u.b.CompareTo(v.b));
            }
            foreach (Index2i pr in touching) {
                int g = pr.a, g2 = pr.b;
                int q = members[g].Count <= members[g2].Count ? g : g2, t = q == g ? g2 : g;
                for (int from = 0; from < members[q].Count; from += HubChunkTriangles)
                    items.Add(new HubJoinItem { Kind = 2, A = q, B = t, From = from, To = Math.Min(members[q].Count, from + HubChunkTriangles) });
            }
            for (int h = 0; h < nh; ++h) {
                int d = starTris[h].Length;
                if (d < 2) continue;
                if (starAll[h]) {
                    long rowPairs = Math.Max(1, HubChunkPairs / d);
                    for (long from = 0; from < d - 1; from += rowPairs)
                        items.Add(new HubJoinItem { Kind = 4, A = h, From = (int)from, To = (int)Math.Min(d - 1, from + rowPairs) });
                } else {
                    int nk = starKeys[h].Length;
                    for (int from = 0; from < nk; from += HubChunkKeys)
                        items.Add(new HubJoinItem { Kind = 3, A = h, From = from, To = Math.Min(nk, from + HubChunkKeys) });
                }
            }

            var found = new List<long>[items.Count];
            var boxPairCount = new long[items.Count];
            gParallel.ForRange(items.Count, (k) => {
                if (Cancellation.IsCancellationRequested)
                    return;
                HubJoinItem it = items[k];
                List<long> local = null;
                switch (it.Kind) {
                    case 0: {
                        var boxPairs = new List<Index2i>();
                        if (partN == null) {
                            treeN.SelfPairs(tasksN[it.A], boxPairs);
                            boxPairCount[k] = boxPairs.Count;
                            for (int b = 0; b < boxPairs.Count; ++b) {
                                int li = withoutHub[boxPairs[b].a], lj = withoutHub[boxPairs[b].b];
                                if (li > lj) { int tmp = li; li = lj; lj = tmp; }
                                int ka = map == null ? li : map[li], kb = map == null ? lj : map[lj];
                                InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                                if (touch_only(T, U)) continue;
                                (local ?? (local = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                            }
                        } else {
                            int[] normIdx = partN.NormalIndices;
                            partN.NormTree.SelfPairs(tasksN[it.A], boxPairs);
                            for (int b = 0; b < boxPairs.Count; ++b) {
                                int li = withoutHub[normIdx[boxPairs[b].a]], lj = withoutHub[normIdx[boxPairs[b].b]];
                                if (li > lj) { int tmp = li; li = lj; lj = tmp; }
                                int ka = map == null ? li : map[li], kb = map == null ? lj : map[lj];
                                InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                                if (touch_only(T, U)) continue;
                                (local ?? (local = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                            }
                        }
                        break;
                    }
                    case 5: {
                        int[] normIdx = partN.NormalIndices;
                        int[] outIdx = partN.OutlierIndices;
                        AxisAlignedBox3d[] outBoxes = partN.OutlierBoxes;
                        double[] outAxes = partN.OutlierAxes;
                        var hits = new List<int>();
                        for (int oi = it.From; oi < it.To; ++oi) {
                            if (Cancellation.IsCancellationRequested) break;
                            int li0 = withoutHub[outIdx[oi]];
                            hits.Clear();
                            partN.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, hits);
                            for (int h = 0; h < hits.Count; ++h) {
                                int li = li0, lj = withoutHub[normIdx[hits[h]]];
                                if (li > lj) { int tmp = li; li = lj; lj = tmp; }
                                int ka = map == null ? li : map[li], kb = map == null ? lj : map[lj];
                                InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                                if (touch_only(T, U)) continue;
                                (local ?? (local = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                            }
                        }
                        break;
                    }
                    case 6: {
                        int[] outIdx = partN.OutlierIndices;
                        for (int q = it.From; q < it.To; ++q) {
                            if (Cancellation.IsCancellationRequested) break;
                            long pr = ooCandsN[q];
                            int li = withoutHub[outIdx[(int)(pr >> 32)]], lj = withoutHub[outIdx[(int)(uint)pr]];
                            if (li > lj) { int tmp = li; li = lj; lj = tmp; }
                            int ka = map == null ? li : map[li], kb = map == null ? lj : map[lj];
                            InputTriangle T = Triangles[tris[ka]], U = Triangles[tris[kb]];
                            if (touch_only(T, U)) continue;
                            (local ?? (local = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                        }
                        break;
                    }
                    case 1:
                    case 2: {
                        var hits = new List<int>();
                        List<int> mine = members[it.A];
                        if (it.Kind == 1 && partN != null) {
                            double[] qAxes = null;
                            var rawOut = new List<int>();
                            var outHits = new List<int>();
                            int[] seenStamp = partN.OutBoxOwner != null ? new int[partN.OutlierIndices.Length] : null;
                            int stamp = 0;
                            int[] normIdx = partN.NormalIndices;
                            int[] outIdx = partN.OutlierIndices;
                            for (int pos = it.From; pos < it.To; ++pos) {
                                if (Cancellation.IsCancellationRequested) break;
                                int li0 = mine[pos];
                                AxisAlignedBox3d qBox = joinBoxes[li0];
                                if (partN.NormTree != null) {
                                    hits.Clear();
                                    InputTriangle T0 = Triangles[tris[map == null ? li0 : map[li0]]];
                                    if (OutlierBoxPartition.IsSlantedThin(ref qBox, T0.V0, T0.V1, T0.V2)) {
                                        if (qAxes == null) qAxes = new double[TriangleSeparatingAxes.Stride];
                                        TriangleSeparatingAxes.Compute(T0.V0, T0.V1, T0.V2, qAxes, 0);
                                        partN.NormTree.QueryAgainstAxes(qBox, qAxes, 0, hits);
                                    } else {
                                        partN.NormTree.Query(qBox, hits);
                                    }
                                    for (int h = 0; h < hits.Count; ++h) {
                                        int li = li0, lj = withoutHub[normIdx[hits[h]]];
                                        if (li > lj) { int tmp = li; li = lj; lj = tmp; }
                                        int ka = map == null ? li : map[li], kb = map == null ? lj : map[lj];
                                        if (touch_only(Triangles[tris[ka]], Triangles[tris[kb]])) continue;
                                        (local ?? (local = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                                    }
                                }
                                if (partN.OutTree != null) {
                                    outHits.Clear();
                                    partN.QueryOutliers(qBox, rawOut, seenStamp, ref stamp, outHits);
                                    for (int h = 0; h < outHits.Count; ++h) {
                                        int li = li0, lj = withoutHub[outIdx[outHits[h]]];
                                        if (li > lj) { int tmp = li; li = lj; lj = tmp; }
                                        int ka = map == null ? li : map[li], kb = map == null ? lj : map[lj];
                                        if (touch_only(Triangles[tris[ka]], Triangles[tris[kb]])) continue;
                                        (local ?? (local = new List<long>())).Add(((long)tris[ka] << 32) | (uint)tris[kb]);
                                    }
                                }
                            }
                            break;
                        }
                        TriangleBoxTree targetTree = it.Kind == 1 ? treeN : treeG[it.B];
                        var axes = new double[TriangleSeparatingAxes.Stride];
                        Matrix3d f = frame;
                        for (int pos = it.From; pos < it.To; ++pos) {
                            if (Cancellation.IsCancellationRequested) break;
                            int li0 = mine[pos];
                            int ti0 = tris[map == null ? li0 : map[li0]];
                            hits.Clear();
                            // (#4050) a thin triangle of a fan runs across the face, so no frame makes its box flat, and the box alone
                            // meets all walls up to its far end: its own axes leave out those it does not come near
                            AxisAlignedBox3d box = joinBoxes[li0];
                            InputTriangle T0 = Triangles[ti0];
                            if (ExactMeshAlignedBoxes.ThinAxes(ref f, ref box, T0.V0, T0.V1, T0.V2, axes))
                                targetTree.QueryAgainstAxes(box, axes, 0, hits);
                            else
                                targetTree.Query(box, hits);
                            boxPairCount[k] += hits.Count;
                            for (int h = 0; h < hits.Count; ++h) {
                                int lj0 = it.Kind == 1 ? withoutHub[hits[h]] : members[it.B][hits[h]];
                                int ui0 = tris[map == null ? lj0 : map[lj0]];
                                if (it.Kind == 2 && shared_hub_of(ti0, ui0, hubPoints, hubIndex, minPt) >= 0)
                                    continue;
                                int ta = ti0, tb = ui0;
                                if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; }
                                if (touch_only(Triangles[ta], Triangles[tb])) continue;
                                (local ?? (local = new List<long>())).Add(((long)ta << 32) | (uint)tb);
                            }
                        }
                        break;
                    }
                    case 3: {
                        int[] star = starTris[it.A];
                        long[] keys = starKeys[it.A];
                        for (int q = it.From; q < it.To; ++q) {
                            if (Cancellation.IsCancellationRequested) break;
                            int li = star[(int)(keys[q] >> 32)], lj = star[(int)(uint)keys[q]];
                            int ta = tris[map == null ? li : map[li]], tb = tris[map == null ? lj : map[lj]];
                            if (shared_hub_of(ta, tb, hubPoints, hubIndex, minPt) != it.A) continue;
                            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; }
                            if (touch_only(Triangles[ta], Triangles[tb])) continue;
                            (local ?? (local = new List<long>())).Add(((long)ta << 32) | (uint)tb);
                        }
                        break;
                    }
                    default: {
                        int[] star = starTris[it.A];
                        for (int i = it.From; i < it.To; ++i) {
                            if (Cancellation.IsCancellationRequested) break;
                            int ti0 = tris[map == null ? star[i] : map[star[i]]];
                            for (int j = i + 1; j < star.Length; ++j) {
                                int ui0 = tris[map == null ? star[j] : map[star[j]]];
                                if (shared_hub_of(ti0, ui0, hubPoints, hubIndex, minPt) != it.A) continue;
                                int ta = ti0, tb = ui0;
                                if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; }
                                if (touch_only(Triangles[ta], Triangles[tb])) continue;
                                (local ?? (local = new List<long>())).Add(((long)ta << 32) | (uint)tb);
                            }
                        }
                        break;
                    }
                }
                found[k] = local;
            });
            foreach (long c in boxPairCount)
                SelfJoinBoxPairs += c;

            int self = 0;
            for (int k = 0; k < found.Length; ++k) {
                List<long> list = found[k];
                if (list != null) {
                    pairs.AddRange(list);
                    self += list.Count;
                }
            }
            return self;
        }

        // filter a caller-supplied superset of raw (ta, tb) self-pairs for mesh m into exact arrangement self-pairs
        // (ti < ui, non-degenerate, not culled, deduplicated, !touch_only)
        int precomputed_self_pairs(int m, List<long> pairs)
        {
            if (skip_self_pairs(m)) {
                SkippedSelfJoins++;
                return 0;
            }
            UsedPrecomputedSelfPairs++;
            IReadOnlyList<Index2i> raw = PrecomputedSelfPairs[m];
            if (raw.Count == 0)
                return 0;
            DMesh3 mesh = Meshes[m];
            int maxTid = mesh.MaxTriangleID;
            var tidToIdx = new int[maxTid];
            for (int t = 0; t < maxTid; ++t)
                tidToIdx[t] = -1;
            List<int> tris = MeshTriangles[m];
            for (int k = 0; k < tris.Count; ++k) {
                int ti = tris[k];
                tidToIdx[triTid[ti]] = ti;
            }
            var keys = new long[raw.Count];
            int count = 0;
            for (int k = 0; k < raw.Count; ++k) {
                Index2i pr = raw[k];
                if (pr.a < 0 || pr.a >= maxTid || pr.b < 0 || pr.b >= maxTid)
                    continue;
                int ti = tidToIdx[pr.a], ui = tidToIdx[pr.b];
                if (ti < 0 || ui < 0 || ti == ui)
                    continue;
                if (ti > ui) {
                    int tmp = ti; ti = ui; ui = tmp;
                }
                if (Triangles[ti].Degenerate || Triangles[ui].Degenerate || Culled[ti] || Culled[ui])
                    continue;
                keys[count++] = ((long)ti << 32) | (uint)ui;
            }
            if (count == 0)
                return 0;
            if (count < keys.Length)
                Array.Resize(ref keys, count);
            // sort brings equal normalized keys together so the adjacent dedup below removes non-adjacent duplicates
            ExactMeshEdgeGroups.SortByKey(keys, new int[count]);
            int self = 0;
            for (int k = 0; k < count; ++k) {
                long key = keys[k];
                if (k > 0 && key == keys[k - 1])
                    continue;
                int ti = (int)(key >> 32), ui = (int)(key & 0xFFFFFFFF);
                if (touch_only(Triangles[ti], Triangles[ui]))
                    continue;
                pairs.Add(key);
                self++;
            }
            return self;
        }

        /// <summary> for tests: keep a copy of the candidate pairs (CandidatePairList) </summary>
        internal bool KeepCandidatePairs = false;
        internal List<long> CandidatePairList;
        /// <summary> for tests (with KeepCandidatePairs): the triangles whose planes the intersections needed, ascending </summary>
        internal List<int> NeededList;
        /// <summary> for tests (with KeepCandidatePairs): the triangles the linear coplanar path marked needed by itself (its proxy queries), ascending; empty on the legacy path </summary>
        internal List<int> NeededExtraList;
        /// <summary> for tests: the number of work items the self-join is split into (at least) </summary>
        internal int SelfJoinTasks = 256;
    }
}
