using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        void remove_triangle(int tid, bool removeIsolatedVertices = false)
        {
            meshEdits++;
            drop_range(tid);
            index_changed(tid);
            snapshot_before_edit();
            pairsStale.Add(tid);
            Mesh.RemoveTriangle(tid, removeIsolatedVertices, false);
        }

        // the intersecting pairs of the current mesh (ta < tb, sorted). Incremental: the pairs of the last call whose
        // triangles are unchanged, and the pairs of the changed triangles (the same set as a full search: the
        // intersection test of two unchanged triangles sees the same positions, and their shared vertices are the
        // same, as canonical ids are equal exactly at equal positions)
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs()
        {
            // (the open edge stage asks after every single repair, up to hundreds of them on a large mesh: a new tree each time was most of its time. near knows the triangles
            // that changed since the tree was built)
            bool keepTree = samplePoints && moves_open_edges() && tree != null && lastPairs != null && dirty.Count > 0 && dirty.Count <= OpenEdgeKeepTree && pairsStale.Count <= treeTids.Count / 4;
            if (tree == null || (dirty.Count > 0 && keepTree == false))
                rebuild_tree();
            List<Index2i> pairs;
            if (lastPairs != null && pairsStale.Count == 0) {
                pairs = new List<Index2i>(lastPairs);
                UnchangedPairSearches++;
            } else if (lastPairs != null && pairsStale.Count <= treeTids.Count / 4) {
                pairs = keepTree ? intersecting_pairs_near_changed() : intersecting_pairs_of_changed();
                IncrementalPairSearches++;
            } else {
                pairs = intersecting_pairs_all();
                FullPairSearches++;
            }
            if (check) {
                // (also the full search with the exact pairs skipped, against one that tests every pair)
                List<Index2i> full = keepTree ? intersecting_pairs_of_new_tree() : intersecting_pairs_all(skipExact: false);
                bool same = full.Count == pairs.Count;
                for (int i = 0; same && i < full.Count; ++i)
                    same = full[i] == pairs[i];
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: incremental or skipping intersecting pairs differ from a full search");
            }
            pairsStale.Clear();
            lastPairs = new List<Index2i>(pairs);
            set_partners(pairs);
            return pairs;
        }

        const int LocalScanMaxTriangles = 4096;
        const int LocalScanMinRatio = 16;

        // (#2431) Local initial pair search when CleanUntouchedVertexF certifies that every pair of two untouched
        // triangles is intersection-free and the non-exact (moved) triangle set is small relative to the mesh.
        // Builds a tiny TriangleBoxTree over nonExactTids only and performs one parallel block scan over Mesh
        // guarded by the moved triangles' union AABB, avoiding a full-mesh BVH build when no defects remain.
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_local(List<int> nonExactTids)
        {
            UsedLocalNonExactScan = true;
            FullPairSearches++;
            SkippedExactQueries += Mesh.TriangleCount - nonExactTids.Count;
            List<Index2i> pairs;
            if (nonExactTids.Count == 0) {
                pairs = new List<Index2i>();
            } else {
                int m = nonExactTids.Count;
                var movedBoxes = new List<AxisAlignedBox3d>(m);
                var movedIdx = new Index3i[m];
                var movedTris = new Triangle3d[m];
                var movedDegen = new bool[m];
                var movedUnion = AxisAlignedBox3d.Empty;
                for (int i = 0; i < m; ++i) {
                    Index3i ia = Mesh.GetTriangle(nonExactTids[i]);
                    movedIdx[i] = ia;
                    Triangle3d A = triangle(ia);
                    movedTris[i] = A;
                    movedDegen[i] = ExactTriangleIntersection.IsDegenerate(ref A);
                    AxisAlignedBox3d b = box(ia);
                    movedBoxes.Add(b);
                    if (movedDegen[i] == false)
                        movedUnion.Contain(b);
                }
                if (movedUnion.Min.x > movedUnion.Max.x) {
                    pairs = new List<Index2i>();
                } else {
                    var movedTree = new TriangleBoxTree(movedBoxes);
                    int blocks = triangle_blocks(Mesh);
                    var found = new List<Index2i>[blocks];
                    Action<int> scanBlock = (b) => {
                        int end = Math.Min(Mesh.MaxTriangleID, (b + 1) * TriangleBlock);
                        List<Index2i> local = null;
                        for (int tid = b * TriangleBlock; tid < end; ++tid) {
                            if (Mesh.IsTriangle(tid) == false)
                                continue;
                            Index3i ib = Mesh.GetTriangle(tid);
                            AxisAlignedBox3d bb = box(ib);
                            if (bb.Max.x < movedUnion.Min.x || bb.Min.x > movedUnion.Max.x
                                || bb.Max.y < movedUnion.Min.y || bb.Min.y > movedUnion.Max.y
                                || bb.Max.z < movedUnion.Min.z || bb.Min.z > movedUnion.Max.z)
                                continue;
                            Triangle3d B = triangle(ib);
                            if (ExactTriangleIntersection.IsDegenerate(ref B))
                                continue;
                            bool bExact = exact_triangle(tid);
                            movedTree.Query(bb, (i) => {
                                if (movedDegen[i])
                                    return;
                                int ta = nonExactTids[i];
                                if (ta == tid || (bExact == false && ta > tid))
                                    return;
                                bool hit = ta < tid
                                    ? intersects(movedIdx[i], ref movedTris[i], ib, ref B)
                                    : intersects(ib, ref B, movedIdx[i], ref movedTris[i]);
                                if (hit) {
                                    if (local == null) local = new List<Index2i>();
                                    local.Add(new Index2i(Math.Min(ta, tid), Math.Max(ta, tid)));
                                }
                            });
                        }
                        found[b] = local;
                    };
                    if (blocks <= 1) {
                        if (blocks == 1)
                            scanBlock(0);
                    } else {
                        gParallel.ForRange(blocks, scanBlock);
                    }
                    pairs = new List<Index2i>();
                    for (int b = 0; b < blocks; ++b)
                        if (found[b] != null)
                            pairs.AddRange(found[b]);
                    pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
                }
            }
            if (check) {
                rebuild_tree();
                List<Index2i> full = intersecting_pairs_all(skipExact: false);
                bool same = full.Count == pairs.Count;
                for (int i = 0; same && i < full.Count; ++i)
                    same = full[i] == pairs[i];
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: local non-exact intersecting pairs differ from a full search");
            }
            pairsStale.Clear();
            lastPairs = new List<Index2i>(pairs);
            set_partners(pairs);
            return pairs;
        }

        // a triangle of the start with its vertices at their exact positions, unchanged since (its id may have been reused
        // by an edit for another triangle: then its vertices differ)
        bool exact_triangle(int tid)
        {
            if (exactAtStart == null || tid >= exactAtStart.Length || exactAtStart[tid].a < 0)
                return false;
            return Mesh.IsTriangle(tid) && Mesh.GetTriangle(tid) == exactAtStart[tid];
        }

        // the intersecting pairs of the whole mesh (ta < tb, sorted); with skipExact, the pairs of two exact triangles of
        // the start are not tested: they do not intersect beyond what they share (docs/internal/design/ROUNDING_EXACT_PAIRS.md),
        // so the result is the same
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_all(bool skipExact = true)
        {
            int[] tris = treeTids.ToArray();
            bool skip = skipExact && exactAtStart != null;
            // (#2230 Step 1) hub-star decomposition: replace O(d^2) within-star box pairs with MeshStarIntersections,
            // composing with OutlierBoxPartition (#2448) on the hubless triangles. skipExact == false stays the plain
            // ground-truth reference for CheckOnThisThread; near() is untouched so effort budgeting is unchanged.
            int hubDegree = HubDegreeOverrideOnThisThread > 0 ? Math.Max(2, HubDegreeOverrideOnThisThread) : DefaultHubDegree;
            if (skipExact && DisableHubJoinOnThisThread == false && tris.Length >= hubDegree) {
                int[] hubVertices = find_hub_vertices(tris, hubDegree);
                if (hubVertices != null)
                    return intersecting_pairs_all_hubs(tris, hubVertices, skip);
            }
            // (#2359 Stage 1) selective outlier partition + BVH node-slab culling for meshes with long rotated strips.
            // Only active for normal runs with axes enabled (skipExact == false stays the ground-truth reference for
            // CheckOnThisThread; NoSeparatingAxesOnThisThread stays the axes-off reference). near() is untouched so
            // effort / MaxPairTests budgeting on budget-capped runs is unchanged.
            AxisAlignedBox3d[] aligned = null;
            if (skipExact && useAxes && OutlierBoxPartition.DisableOnThisThread == false && tris.Length >= 2) {
                var triBoxes = new AxisAlignedBox3d[tris.Length];
                gParallel.ForRange((tris.Length + TriangleBlock - 1) / TriangleBlock, (b) => {
                    int end = Math.Min(tris.Length, (b + 1) * TriangleBlock);
                    for (int i = b * TriangleBlock; i < end; ++i)
                        triBoxes[i] = box(Mesh.GetTriangle(tris[i]));
                });
                OutlierBoxPartition.GetTriangleDelegate getTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    Triangle3d t = triangle(Mesh.GetTriangle(tris[idx]));
                    v0 = t.V0; v1 = t.V1; v2 = t.V2;
                };
                OutlierBoxPartition part = OutlierBoxPartition.TryBuild(tris.Length, triBoxes, getTri);
                if (part != null)
                    return intersecting_pairs_all_partitioned(tris, triBoxes, part, getTri, skip);
                // (#2230 step 2) as in the search with hubs, MeshRepairMetrics and ExactMeshArrangement.self_pairs: long thin
                // triangles tilted against the axes get boxes in a frame aligned to them, the same pairs
                aligned = aligned_boxes(tris, triBoxes, out _);
            }
            TriangleBoxTree searchTree = aligned != null ? new TriangleBoxTree(new List<AxisAlignedBox3d>(aligned)) : tree;
            // The separating axes of every triangle of the tree, once (TriangleSeparatingAxes: a pair that is apart
            // along one of them has no common point, so its pair test would say "not intersecting"): on results with
            // long thin triangles on tilted faces a query has hundreds of box neighbours and none of them intersects
            // (docs/research/ROUNDING_COST_2026-11.md section 5). Not for the full search of the check, which tests
            // every pair. The mesh does not change during the search (no edit is pending: the tree is the mesh)
            double[] axes = null;
            if (skipExact && useAxes && tris.Length <= MaxAxesTriangles) {
                axes = new double[TriangleSeparatingAxes.Stride * tris.Length];
                gParallel.ForRange((tris.Length + TriangleBlock - 1) / TriangleBlock, (b) => {
                    int end = Math.Min(tris.Length, (b + 1) * TriangleBlock);
                    for (int i = b * TriangleBlock; i < end; ++i) {
                        // (the corners the pair test sees)
                        Triangle3d T = triangle(Mesh.GetTriangle(tris[i]));
                        TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, axes, TriangleSeparatingAxes.Stride * i);
                    }
                });
            }
            // (per triangle, in triangle order: deterministic without a lock; the skipped triangles and the pairs the axes
            // took are marked or counted per slot and summed afterwards, so the threads share no counter)
            var found = new List<Index2i>[tris.Length];
            bool[] skippedAt = skip ? new bool[tris.Length] : null;
            int[] apartAt = axes != null ? new int[tris.Length] : null;
            gParallel.ForRangeSmall(tris.Length, (k) => {
                int ta = tris[k];
                // (an exact triangle's pairs with the others are found from those)
                if (skip && exact_triangle(ta)) {
                    skippedAt[k] = true;
                    return;
                }
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                List<Index2i> local = null;
                int apartHere = 0;
                searchTree.Query(aligned != null ? aligned[k] : box(ia), (i) => {
                    int tb = tris[i];
                    // (a pair of two triangles that are not skipped once, from the smaller id; one with a skipped
                    // triangle from the other)
                    if (tb == ta || (tb < ta && (skip == false || exact_triangle(tb) == false))) return;
                    Index3i ib = Mesh.GetTriangle(tb);
                    Triangle3d B = triangle(ib);
                    if (axes != null && (TriangleSeparatingAxes.Apart(axes, TriangleSeparatingAxes.Stride * k, B.V0, B.V1, B.V2)
                        || TriangleSeparatingAxes.Apart(axes, TriangleSeparatingAxes.Stride * i, A.V0, A.V1, A.V2))) {
                        apartHere++;
                        // (CheckOnThisThread: the pair test must agree; on the same boxes the counts of the check stay those without the axes)
                        if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                            throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                        return;
                    }
                    if (ExactTriangleIntersection.IsDegenerate(ref B)) return;
                    // (the smaller id first, as without the skip)
                    bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                    if (hit) {
                        if (local == null) local = new List<Index2i>();
                        local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                    }
                });
                found[k] = local;
                if (apartAt != null)
                    apartAt[k] = apartHere;
            });
            if (apartAt != null) {
                long apart = 0;
                foreach (int n in apartAt)
                    apart += n;
                AxisApartPairs += apart;
            }
            if (skip) {
                long skipped = 0;
                foreach (bool b in skippedAt)
                    if (b) ++skipped;
                SkippedExactQueries += skipped;
            }
            var pairs = new List<Index2i>();
            foreach (List<Index2i> local in found)
                if (local != null)
                    pairs.AddRange(local);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        // the boxes of the triangles in a frame aligned to them (ExactMeshAlignedBoxes), or null where the given ones do
        AxisAlignedBox3d[] aligned_boxes(int[] tris, AxisAlignedBox3d[] triBoxes, out Matrix3d frame)
        {
            List<AxisAlignedBox3d> aligned = ExactMeshAlignedBoxes.TryBuild(triBoxes, (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                Triangle3d t = triangle(Mesh.GetTriangle(tris[idx]));
                v0 = t.V0; v1 = t.V1; v2 = t.V2;
            }, out frame);
            return aligned == null ? null : aligned.ToArray();
        }

        // (#2359 Stage 1) partitioned full pair search for meshes with long rotated strips: disjoint (N,N), (O,N), (O,O)
        // when skip == false, or non-exact queries against NormTree (with QueryAgainstAxes for outliers) + OutTree when
        // skip == true. Produces the exact same sorted pair list as the unpartitioned search; near() is untouched.
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_all_partitioned(int[] tris, AxisAlignedBox3d[] triBoxes,
            OutlierBoxPartition part, OutlierBoxPartition.GetTriangleDelegate getTri, bool skip)
        {
            int[] normIdx = part.NormalIndices;
            int[] outIdx = part.OutlierIndices;
            AxisAlignedBox3d[] outBoxes = part.OutlierBoxes;
            double[] outAxes = part.OutlierAxes;
            var pairs = new List<Index2i>();

            if (skip == false) {
                long apartTotal = 0;
                // 1) Normal-Normal self-join
                if (part.NormTree != null) {
                    List<Index2i> normTasks = part.NormTree.SelfPairTasks(256);
                    var normFound = new List<Index2i>[normTasks.Count];
                    gParallel.ForRange(normTasks.Count, (k) => {
                        List<Index2i> local = null;
                        part.NormTree.SelfPairs(normTasks[k], (ni, nj) => {
                            int ta = tris[normIdx[ni]], tb = tris[normIdx[nj]];
                            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; }
                            Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                            Triangle3d A = triangle(ia), B = triangle(ib);
                            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                                return true;
                            if (intersects(ia, ref A, ib, ref B)) {
                                if (local == null) local = new List<Index2i>();
                                local.Add(new Index2i(ta, tb));
                            }
                            return true;
                        });
                        normFound[k] = local;
                    });
                    foreach (List<Index2i> local in normFound)
                        if (local != null) pairs.AddRange(local);

                    // 2) Outlier -> Normal BVH node-slab culled queries + vertex-level Apart
                    int outCount = outIdx.Length;
                    var outNormFound = new List<Index2i>[outCount];
                    var outApart = new int[outCount];
                    gParallel.ForRange(outCount, () => new List<int>(), (oi, hits) => {
                        int ta = tris[outIdx[oi]];
                        Index3i ia = Mesh.GetTriangle(ta);
                        Triangle3d A = triangle(ia);
                        if (ExactTriangleIntersection.IsDegenerate(ref A))
                            return;
                        hits.Clear();
                        if (check)
                            part.NormTree.Query(outBoxes[oi], hits);
                        else
                            part.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, hits);
                        List<Index2i> local = null;
                        int apartHere = 0;
                        for (int h = 0; h < hits.Count; ++h) {
                            int nidx = normIdx[hits[h]];
                            int tb = tris[nidx];
                            Index3i ib = Mesh.GetTriangle(tb);
                            Triangle3d B = triangle(ib);
                            if (check) {
                                AxisAlignedBox3d bb = triBoxes[nidx];
                                if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                    if (ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                        throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                    continue;
                                }
                            }
                            if (TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2)) {
                                apartHere++;
                                if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                    throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                                continue;
                            }
                            if (ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                            bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                            if (hit) {
                                if (local == null) local = new List<Index2i>();
                                local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                            }
                        }
                        outNormFound[oi] = local;
                        outApart[oi] = apartHere;
                    });
                    foreach (List<Index2i> local in outNormFound)
                        if (local != null) pairs.AddRange(local);
                    foreach (int c in outApart) apartTotal += c;
                }

                // 3) Outlier-Outlier (already axis-filtered and canonically deduplicated; in check mode verify dropped pairs too)
                long[] ooCands = part.CollectOutlierOutlierCandidates(getTri, out _, filterAxes: !check);
                if (ooCands.Length > 0) {
                    const int Block = 1024;
                    int blocks = (ooCands.Length + Block - 1) / Block;
                    var ooFound = new List<Index2i>[blocks];
                    gParallel.ForRange(blocks, (b) => {
                        int end = Math.Min(ooCands.Length, (b + 1) * Block);
                        List<Index2i> local = null;
                        for (int q = b * Block; q < end; ++q) {
                            long pr = ooCands[q];
                            int oi = (int)(pr >> 32), oj = (int)(uint)pr;
                            int ta = tris[outIdx[oi]], tb = tris[outIdx[oj]];
                            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; int t2 = oi; oi = oj; oj = t2; }
                            Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                            Triangle3d A = triangle(ia), B = triangle(ib);
                            if (check && (TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2)
                                || TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oj, A.V0, A.V1, A.V2))) {
                                if (ExactTriangleIntersection.IsDegenerate(ref A) == false && ExactTriangleIntersection.IsDegenerate(ref B) == false && intersects(ia, ref A, ib, ref B))
                                    throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                                continue;
                            }
                            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                                continue;
                            if (intersects(ia, ref A, ib, ref B)) {
                                if (local == null) local = new List<Index2i>();
                                local.Add(new Index2i(ta, tb));
                            }
                        }
                        ooFound[b] = local;
                    });
                    foreach (List<Index2i> local in ooFound)
                        if (local != null) pairs.AddRange(local);
                }

                AxisApartPairs += apartTotal;
                pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
                return pairs;
            }

            // skip == true: only non-exact triangles initiate queries (pairs of two exact triangles are skipped,
            // matching intersecting_pairs_all)
            int[] outSlotOf = part.OutlierSlotOf;
            var found = new List<Index2i>[tris.Length];
            var skippedAt = new bool[tris.Length];
            var apartAt = new int[tris.Length];
            bool needStamp = part.OutBoxOwner != null;
            int outLen = outIdx.Length;
            gParallel.ForRange(tris.Length, () => new SkipQueryScratch(needStamp ? outLen : 0), (k, sc) => {
                int ta = tris[k];
                if (exact_triangle(ta)) {
                    skippedAt[k] = true;
                    return;
                }
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                List<Index2i> local = null;
                int apartHere = 0;
                int oi = outSlotOf[k];

                if (part.NormTree != null) {
                    sc.NormHits.Clear();
                    if (oi >= 0 && !check)
                        part.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, sc.NormHits);
                    else
                        part.NormTree.Query(triBoxes[k], sc.NormHits);
                    for (int h = 0; h < sc.NormHits.Count; ++h) {
                        int nidx = normIdx[sc.NormHits[h]];
                        int tb = tris[nidx];
                        if (tb == ta || (tb < ta && exact_triangle(tb) == false)) continue;
                        Index3i ib = Mesh.GetTriangle(tb);
                        Triangle3d B = triangle(ib);
                        if (check && oi >= 0) {
                            AxisAlignedBox3d bb = triBoxes[nidx];
                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                if (ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                continue;
                            }
                        }
                        if (oi >= 0 && TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2)) {
                            apartHere++;
                            if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                            continue;
                        }
                        if (ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                        bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                        if (hit) {
                            if (local == null) local = new List<Index2i>();
                            local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                        }
                    }
                }
                if (part.OutTree != null) {
                    sc.OutHits.Clear();
                    part.QueryOutliers(triBoxes[k], sc.RawOut, sc.SeenStamp, ref sc.Stamp, sc.OutHits, filterBoxApart: !check);
                    for (int h = 0; h < sc.OutHits.Count; ++h) {
                        int oj = sc.OutHits[h];
                        int tb = tris[outIdx[oj]];
                        if (tb == ta || (tb < ta && exact_triangle(tb) == false)) continue;
                        Index3i ib = Mesh.GetTriangle(tb);
                        Triangle3d B = triangle(ib);
                        if (check) {
                            AxisAlignedBox3d ba = triBoxes[k];
                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oj, ba.Min.x, ba.Min.y, ba.Min.z, ba.Max.x, ba.Max.y, ba.Max.z)) {
                                if (ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                continue;
                            }
                        }
                        if (TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oj, A.V0, A.V1, A.V2)
                            || (oi >= 0 && TriangleSeparatingAxes.Apart(outAxes, TriangleSeparatingAxes.Stride * oi, B.V0, B.V1, B.V2))) {
                            apartHere++;
                            if (check && ExactTriangleIntersection.IsDegenerate(ref B) == false && (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A)))
                                throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                            continue;
                        }
                        if (ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                        bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                        if (hit) {
                            if (local == null) local = new List<Index2i>();
                            local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                        }
                    }
                }
                found[k] = local;
                apartAt[k] = apartHere;
            });
            long apart = 0;
            foreach (int n in apartAt) apart += n;
            AxisApartPairs += apart;
            long skipped = 0;
            foreach (bool b in skippedAt) if (b) ++skipped;
            SkippedExactQueries += skipped;
            foreach (List<Index2i> local in found)
                if (local != null) pairs.AddRange(local);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        sealed class SkipQueryScratch
        {
            public readonly List<int> NormHits = new List<int>();
            public readonly List<int> RawOut = new List<int>();
            public readonly List<int> OutHits = new List<int>();
            public readonly int[] SeenStamp;
            public int Stamp;
            public readonly double[] Axes = new double[TriangleSeparatingAxes.Stride];
            public SkipQueryScratch(int stampLen) { if (stampLen > 0) SeenStamp = new int[stampLen]; }
        }

        // (#2230 Step 1) find raw mesh vertex ids with degree >= hubDegree among non-degenerate triangles in tris
        int[] find_hub_vertices(int[] tris, int hubDegree)
        {
            int maxV = Mesh.MaxVertexID;
            if (maxV <= 0)
                return null;
            var degree = new int[maxV];
            for (int k = 0; k < tris.Length; ++k) {
                Index3i tv = Mesh.GetTriangle(tris[k]);
                Triangle3d T = triangle(tv);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                degree[tv.a]++;
                degree[tv.b]++;
                degree[tv.c]++;
            }
            List<int> hubs = null;
            for (int v = 0; v < maxV; ++v)
                if (degree[v] >= hubDegree)
                    (hubs ?? (hubs = new List<int>())).Add(v);
            return hubs == null ? null : hubs.ToArray();
        }

        struct RoundingHubItem
        {
            // 0: withoutHub self (!skip), 1: hub group vs withoutHub, 2: hub group g vs hub group g2,
            // 3: star candidates, 4: star fallback all-pairs, 5: withoutHub O->N (!skip), 6: withoutHub O-O (!skip),
            // 7: non-exact withoutHub -> withoutHub (skip), 8: non-exact withoutHub -> exact in hub group g (skip),
            // 9: non-exact in hub group g2 -> exact in hub group g (skip)
            public int Kind;
            public int A, B, From, To;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int shared_hub_raw(Index3i x, Index3i y, int[] hubIndex)
        {
            int best = int.MaxValue;
            int h = hubIndex[x.a];
            if (h >= 0 && h < best && (x.a == y.a || x.a == y.b || x.a == y.c)) best = h;
            h = hubIndex[x.b];
            if (h >= 0 && h < best && (x.b == y.a || x.b == y.b || x.b == y.c)) best = h;
            h = hubIndex[x.c];
            if (h >= 0 && h < best && (x.c == y.a || x.c == y.b || x.c == y.c)) best = h;
            return best == int.MaxValue ? -1 : best;
        }

        [MethodImpl(JitHints.Optimize)]
        void test_hub_pair(int[] tris, int ki, int kj, double[] triAxes, ref List<Index2i> local, ref int apartHere)
        {
            int ta = tris[ki], tb = tris[kj];
            if (ta > tb) { int tmp = ta; ta = tb; tb = tmp; int tk = ki; ki = kj; kj = tk; }
            Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
            Triangle3d A = triangle(ia), B = triangle(ib);
            if (triAxes != null && (TriangleSeparatingAxes.Apart(triAxes, TriangleSeparatingAxes.Stride * ki, B.V0, B.V1, B.V2)
                || TriangleSeparatingAxes.Apart(triAxes, TriangleSeparatingAxes.Stride * kj, A.V0, A.V1, A.V2))) {
                apartHere++;
                if (check && intersects(ia, ref A, ib, ref B))
                    throw new InvalidOperationException("MeshRoundingRepair: two triangles apart along a separating axis intersect");
                return;
            }
            if (intersects(ia, ref A, ib, ref B)) {
                if (local == null) local = new List<Index2i>();
                local.Add(new Index2i(ta, tb));
            }
        }

        // the triangles in the tree (of[i] for its box i) near triangle ki of a hub's group, in sc.NormHits. (#4050) A thin triangle of a fan runs
        // across the face, so no frame makes its box flat, and the box alone meets all walls up to its far end: its own axes leave out
        // those it does not come near (the check tests these too)
        [MethodImpl(JitHints.Optimize)]
        void query_group_triangle(TriangleBoxTree tree, List<int> of, int[] tris, int ki, AxisAlignedBox3d[] triBoxes, ref Matrix3d frame, bool useAxes, int fan, int done, ref long found, SkipQueryScratch sc)
        {
            sc.NormHits.Clear();
            AxisAlignedBox3d box = triBoxes[ki];
            if (useAxes == false) {
                tree.Query(box, sc.NormHits);
                return;
            }
            Triangle3d T = triangle(Mesh.GetTriangle(tris[ki]));
            if (ExactMeshAlignedBoxes.Query(tree, ref frame, box, T.V0, T.V1, T.V2, fan, done, ref found, sc.Axes, sc.NormHits) == false || check == false)
                return;
            sc.NormHits.Clear();
            tree.Query(box, sc.NormHits);
            foreach (int hit in sc.NormHits) {
                AxisAlignedBox3d bb = triBoxes[of[hit]];
                if (TriangleSeparatingAxes.BoxApart(sc.Axes, 0, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z) == false)
                    continue;
                int ta = tris[ki], tb = tris[of[hit]];
                Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                Triangle3d A = triangle(ia), B = triangle(ib);
                if (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
            }
        }

        // (#2230 Step 1) hub-star full pair search, composing with OutlierBoxPartition (#2448) on withoutHub.
        // Produces the exact same sorted pair list (and SkippedExactQueries) as the unaccelerated intersecting_pairs_all.
        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_all_hubs(int[] tris, int[] hubVertices, bool skip)
        {
            const int HubChunkTriangles = 2048, HubChunkKeys = 4096, HubChunkPairs = 1 << 18, SkipNoHubChunk = 256;
            int n = tris.Length, nh = hubVertices.Length;

            // Count SkippedExactQueries over all tris[k] (including degenerate exact triangles, matching intersecting_pairs_all)
            bool[] isExact = null;
            if (skip) {
                isExact = new bool[n];
                long skipped = 0;
                for (int k = 0; k < n; ++k) {
                    if (exact_triangle(tris[k])) {
                        isExact[k] = true;
                        skipped++;
                    }
                }
                SkippedExactQueries += skipped;
            }

            var triBoxes = new AxisAlignedBox3d[n];
            var isDeg = new bool[n];
            double[] triAxes = (useAxes && n <= MaxAxesTriangles) ? new double[TriangleSeparatingAxes.Stride * n] : null;
            gParallel.ForRange((n + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(n, (b + 1) * TriangleBlock);
                for (int k = b * TriangleBlock; k < end; ++k) {
                    Index3i tv = Mesh.GetTriangle(tris[k]);
                    Triangle3d T = triangle(tv);
                    isDeg[k] = ExactTriangleIntersection.IsDegenerate(ref T);
                    AxisAlignedBox3d bx = new AxisAlignedBox3d(T.V0);
                    bx.Contain(T.V1);
                    bx.Contain(T.V2);
                    triBoxes[k] = bx;
                    if (triAxes != null && isDeg[k] == false)
                        TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, triAxes, TriangleSeparatingAxes.Stride * k);
                }
            });

            var hubIndex = new int[Mesh.MaxVertexID];
            for (int v = 0; v < hubIndex.Length; ++v)
                hubIndex[v] = -1;
            for (int h = 0; h < nh; ++h)
                hubIndex[hubVertices[h]] = h;

            var members = new List<int>[nh];
            var groupNonExact = skip ? new List<int>[nh] : null;
            var groupHasExact = skip ? new bool[nh] : null;
            var starLists = new List<int>[nh];
            var starHasNonExact = skip ? new bool[nh] : null;
            var withoutHub = new List<int>();
            var noHubNonExact = skip ? new List<int>() : null;

            for (int k = 0; k < n; ++k) {
                if (isDeg[k])
                    continue;
                Index3i tv = Mesh.GetTriangle(tris[k]);
                int h0 = hubIndex[tv.a], h1 = hubIndex[tv.b], h2 = hubIndex[tv.c];
                int g = int.MaxValue;
                bool nonEx = skip == false || isExact[k] == false;
                if (h0 >= 0) {
                    if (h0 < g) g = h0;
                    (starLists[h0] ?? (starLists[h0] = new List<int>())).Add(k);
                    if (skip && nonEx) starHasNonExact[h0] = true;
                }
                if (h1 >= 0 && h1 != h0) {
                    if (h1 < g) g = h1;
                    (starLists[h1] ?? (starLists[h1] = new List<int>())).Add(k);
                    if (skip && nonEx) starHasNonExact[h1] = true;
                }
                if (h2 >= 0 && h2 != h0 && h2 != h1) {
                    if (h2 < g) g = h2;
                    (starLists[h2] ?? (starLists[h2] = new List<int>())).Add(k);
                    if (skip && nonEx) starHasNonExact[h2] = true;
                }
                if (g == int.MaxValue) {
                    int wi = withoutHub.Count;
                    withoutHub.Add(k);
                    if (skip && nonEx) noHubNonExact.Add(wi);
                } else {
                    (members[g] ?? (members[g] = new List<int>())).Add(k);
                    if (skip) {
                        if (nonEx) (groupNonExact[g] ?? (groupNonExact[g] = new List<int>())).Add(k);
                        else groupHasExact[g] = true;
                    }
                }
            }

            bool useTighterBv = useAxes && OutlierBoxPartition.DisableOnThisThread == false;
            TriangleBoxTree treeN = null;
            OutlierBoxPartition partN = null;
            long[] ooCandsN = null;
            if (withoutHub.Count > 0) {
                var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                for (int wi = 0; wi < withoutHub.Count; ++wi)
                    nb.Add(triBoxes[withoutHub[wi]]);
                if (useTighterBv) {
                    OutlierBoxPartition.GetTriangleDelegate getNoHubTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                        Triangle3d t = triangle(Mesh.GetTriangle(tris[withoutHub[idx]]));
                        v0 = t.V0; v1 = t.V1; v2 = t.V2;
                    };
                    partN = OutlierBoxPartition.TryBuild(withoutHub.Count, nb, getNoHubTri);
                    if (partN != null && skip == false)
                        ooCandsN = partN.CollectOutlierOutlierCandidates(getNoHubTri, out _, filterAxes: !check);
                }
            }
            // (#2230 step 2) as in ExactMeshArrangement.self_pairs_hubs: without the partition, every box in a frame aligned to the
            // triangles, the same pairs
            Matrix3d frame = Matrix3d.Identity;
            if (partN == null) {
                if (useTighterBv)
                    triBoxes = aligned_boxes(tris, triBoxes, out frame) ?? triBoxes;
                if (withoutHub.Count > 0) {
                    var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                    for (int wi = 0; wi < withoutHub.Count; ++wi)
                        nb.Add(triBoxes[withoutHub[wi]]);
                    treeN = new TriangleBoxTree(nb);
                }
            }

            var treeG = new TriangleBoxTree[nh];
            var boxG = new AxisAlignedBox3d[nh];
            for (int g = 0; g < nh; ++g) {
                if (members[g] == null) continue;
                var gb = new List<AxisAlignedBox3d>(members[g].Count);
                AxisAlignedBox3d u = AxisAlignedBox3d.Empty;
                foreach (int k in members[g]) {
                    AxisAlignedBox3d b = triBoxes[k];
                    gb.Add(b);
                    u.Contain(b);
                }
                treeG[g] = new TriangleBoxTree(gb);
                boxG[g] = u;
            }

            var starTris = new int[nh][];
            var starKeys = new long[nh][];
            var starAll = new bool[nh];
            gParallel.ForRange(nh, (h) => {
                List<int> list = starLists[h];
                if (list == null || list.Count < 2 || (skip && starHasNonExact[h] == false)) {
                    starTris[h] = new int[0];
                    starKeys[h] = new long[0];
                    return;
                }
                int hv = hubVertices[h];
                int d = list.Count;
                var a = new Vector3d[d];
                var b = new Vector3d[d];
                for (int j = 0; j < d; ++j) {
                    Index3i tv = Mesh.GetTriangle(tris[list[j]]);
                    int first = -1;
                    for (int c = 0; c < 3; ++c) {
                        int v = tv[c];
                        if (v == hv) continue;
                        if (first < 0) { a[j] = Mesh.GetVertex(v); first = c; }
                        else b[j] = Mesh.GetVertex(v);
                    }
                }
                starTris[h] = list.ToArray();
                starKeys[h] = gs.MeshStarIntersections.Candidates(Mesh.GetVertex(hv), a, b, d);
                starAll[h] = starKeys[h] == null;
            });

            int allPairsStars = 0;
            for (int h = 0; h < nh; ++h)
                if (starAll[h]) allPairsStars++;
            LastFullSearchHubs = nh;
            LastFullSearchStarsAllPairs = allPairsStars;

            var items = new List<RoundingHubItem>();
            List<Index2i> tasksN = null;
            if (skip == false) {
                TriangleBoxTree selfTree = partN != null ? partN.NormTree : treeN;
                tasksN = selfTree != null ? selfTree.SelfPairTasks(256) : null;
                if (tasksN != null)
                    for (int k = 0; k < tasksN.Count; ++k)
                        items.Add(new RoundingHubItem { Kind = 0, A = k });
                if (partN != null) {
                    if (partN.NormTree != null) {
                        const int OutBlock = 16;
                        for (int from = 0; from < partN.OutlierIndices.Length; from += OutBlock)
                            items.Add(new RoundingHubItem { Kind = 5, From = from, To = Math.Min(partN.OutlierIndices.Length, from + OutBlock) });
                    }
                    if (ooCandsN != null && ooCandsN.Length > 0) {
                        const int OoBlock = 1024;
                        for (int from = 0; from < ooCandsN.Length; from += OoBlock)
                            items.Add(new RoundingHubItem { Kind = 6, From = from, To = Math.Min(ooCandsN.Length, from + OoBlock) });
                    }
                }
                for (int g = 0; g < nh; ++g) {
                    if (members[g] == null) continue;
                    if (treeN != null || partN != null)
                        for (int from = 0; from < members[g].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 1, A = g, From = from, To = Math.Min(members[g].Count, from + HubChunkTriangles) });
                }
            } else {
                if (noHubNonExact.Count > 0)
                    for (int from = 0; from < noHubNonExact.Count; from += SkipNoHubChunk)
                        items.Add(new RoundingHubItem { Kind = 7, From = from, To = Math.Min(noHubNonExact.Count, from + SkipNoHubChunk) });
                for (int g = 0; g < nh; ++g) {
                    if (members[g] == null) continue;
                    if ((treeN != null || partN != null) && groupNonExact[g] != null)
                        for (int from = 0; from < groupNonExact[g].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 1, A = g, From = from, To = Math.Min(groupNonExact[g].Count, from + HubChunkTriangles) });
                    if (groupHasExact[g] && noHubNonExact.Count > 0)
                        for (int from = 0; from < noHubNonExact.Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 8, A = g, From = from, To = Math.Min(noHubNonExact.Count, from + HubChunkTriangles) });
                }
            }

            // hub-group pairs whose AABBs touch, sorted ascending (g, g2)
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
                if (skip == false) {
                    int q = members[g].Count <= members[g2].Count ? g : g2, t = q == g ? g2 : g;
                    for (int from = 0; from < members[q].Count; from += HubChunkTriangles)
                        items.Add(new RoundingHubItem { Kind = 2, A = q, B = t, From = from, To = Math.Min(members[q].Count, from + HubChunkTriangles) });
                } else {
                    if (groupNonExact[g] != null)
                        for (int from = 0; from < groupNonExact[g].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 2, A = g, B = g2, From = from, To = Math.Min(groupNonExact[g].Count, from + HubChunkTriangles) });
                    if (groupHasExact[g] && groupNonExact[g2] != null)
                        for (int from = 0; from < groupNonExact[g2].Count; from += HubChunkTriangles)
                            items.Add(new RoundingHubItem { Kind = 9, A = g2, B = g, From = from, To = Math.Min(groupNonExact[g2].Count, from + HubChunkTriangles) });
                }
            }
            for (int h = 0; h < nh; ++h) {
                int d = starTris[h].Length;
                if (d < 2) continue;
                if (starAll[h]) {
                    long rowPairs = Math.Max(1, HubChunkPairs / d);
                    for (long from = 0; from < d - 1; from += rowPairs)
                        items.Add(new RoundingHubItem { Kind = 4, A = h, From = (int)from, To = (int)Math.Min(d - 1, from + rowPairs) });
                } else {
                    int nk = starKeys[h].Length;
                    for (int from = 0; from < nk; from += HubChunkKeys)
                        items.Add(new RoundingHubItem { Kind = 3, A = h, From = from, To = Math.Min(nk, from + HubChunkKeys) });
                }
            }

            var found = new List<Index2i>[items.Count];
            var apartAt = new int[items.Count];
            bool needStamp = partN != null && partN.OutBoxOwner != null;
            int outLen = partN != null ? partN.OutlierIndices.Length : 0;

            gParallel.ForRange(items.Count, () => new SkipQueryScratch(needStamp ? outLen : 0), (itemIdx, sc) => {
                RoundingHubItem it = items[itemIdx];
                List<Index2i> local = null;
                int apartHere = 0;
                long boxesFound = 0;
                switch (it.Kind) {
                    case 0: {
                        if (partN == null) {
                            treeN.SelfPairs(tasksN[it.A], (i, j) => {
                                test_hub_pair(tris, withoutHub[i], withoutHub[j], triAxes, ref local, ref apartHere);
                                return true;
                            });
                        } else {
                            int[] normIdx = partN.NormalIndices;
                            partN.NormTree.SelfPairs(tasksN[it.A], (ni, nj) => {
                                test_hub_pair(tris, withoutHub[normIdx[ni]], withoutHub[normIdx[nj]], triAxes, ref local, ref apartHere);
                                return true;
                            });
                        }
                        break;
                    }
                    case 5: {
                        int[] normIdx = partN.NormalIndices;
                        int[] outIdx = partN.OutlierIndices;
                        AxisAlignedBox3d[] outBoxes = partN.OutlierBoxes;
                        double[] outAxes = partN.OutlierAxes;
                        for (int oi = it.From; oi < it.To; ++oi) {
                            int ki = withoutHub[outIdx[oi]];
                            sc.NormHits.Clear();
                            if (check)
                                partN.NormTree.Query(outBoxes[oi], sc.NormHits);
                            else
                                partN.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, sc.NormHits);
                            for (int h = 0; h < sc.NormHits.Count; ++h) {
                                int kj = withoutHub[normIdx[sc.NormHits[h]]];
                                if (check) {
                                    AxisAlignedBox3d bb = triBoxes[kj];
                                    if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                        Index3i ia = Mesh.GetTriangle(tris[ki]), ib = Mesh.GetTriangle(tris[kj]);
                                        Triangle3d A = triangle(ia), B = triangle(ib);
                                        if (tris[ki] < tris[kj] ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                            throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                        continue;
                                    }
                                }
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 6: {
                        int[] outIdx = partN.OutlierIndices;
                        for (int q = it.From; q < it.To; ++q) {
                            long pr = ooCandsN[q];
                            int ki = withoutHub[outIdx[(int)(pr >> 32)]], kj = withoutHub[outIdx[(int)(uint)pr]];
                            test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                        }
                        break;
                    }
                    case 7: {
                        // skip == true: non-exact withoutHub -> withoutHub
                        if (partN != null) {
                            int[] normIdx = partN.NormalIndices;
                            int[] outIdx = partN.OutlierIndices;
                            int[] outSlotOf = partN.OutlierSlotOf;
                            AxisAlignedBox3d[] outBoxes = partN.OutlierBoxes;
                            double[] outAxes = partN.OutlierAxes;
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int wi = noHubNonExact[pos];
                                int ki = withoutHub[wi];
                                int ta = tris[ki];
                                int oi = outSlotOf[wi];
                                if (partN.NormTree != null) {
                                    sc.NormHits.Clear();
                                    if (oi >= 0 && !check)
                                        partN.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, sc.NormHits);
                                    else
                                        partN.NormTree.Query(triBoxes[ki], sc.NormHits);
                                    for (int h = 0; h < sc.NormHits.Count; ++h) {
                                        int kj = withoutHub[normIdx[sc.NormHits[h]]];
                                        int tb = tris[kj];
                                        if (tb == ta || (tb < ta && isExact[kj] == false)) continue;
                                        if (check && oi >= 0) {
                                            AxisAlignedBox3d bb = triBoxes[kj];
                                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oi, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                                if (partN.OutTree != null) {
                                    sc.OutHits.Clear();
                                    partN.QueryOutliers(triBoxes[ki], sc.RawOut, sc.SeenStamp, ref sc.Stamp, sc.OutHits, filterBoxApart: !check);
                                    for (int h = 0; h < sc.OutHits.Count; ++h) {
                                        int oj = sc.OutHits[h];
                                        int kj = withoutHub[outIdx[oj]];
                                        int tb = tris[kj];
                                        if (tb == ta || (tb < ta && isExact[kj] == false)) continue;
                                        if (check) {
                                            AxisAlignedBox3d ba = triBoxes[ki];
                                            if (TriangleSeparatingAxes.BoxApart(outAxes, TriangleSeparatingAxes.Stride * oj, ba.Min.x, ba.Min.y, ba.Min.z, ba.Max.x, ba.Max.y, ba.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(ta), ib = Mesh.GetTriangle(tb);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                            }
                        } else {
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int ki = withoutHub[noHubNonExact[pos]];
                                int ta = tris[ki];
                                sc.NormHits.Clear();
                                treeN.Query(triBoxes[ki], sc.NormHits);
                                for (int h = 0; h < sc.NormHits.Count; ++h) {
                                    int kj = withoutHub[sc.NormHits[h]];
                                    int tb = tris[kj];
                                    if (tb == ta || (tb < ta && isExact[kj] == false)) continue;
                                    test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                }
                            }
                        }
                        break;
                    }
                    case 1: {
                        // hub group (all if !skip, non-exact if skip) vs withoutHub
                        List<int> mine = skip ? groupNonExact[it.A] : members[it.A];
                        if (partN != null) {
                            int[] normIdx = partN.NormalIndices;
                            int[] outIdx = partN.OutlierIndices;
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int ki = mine[pos];
                                AxisAlignedBox3d qBox = triBoxes[ki];
                                if (partN.NormTree != null) {
                                    sc.NormHits.Clear();
                                    bool useQAxes = false;
                                    if (triAxes != null) {
                                        Triangle3d T = triangle(Mesh.GetTriangle(tris[ki]));
                                        useQAxes = OutlierBoxPartition.IsSlantedThin(ref qBox, T.V0, T.V1, T.V2);
                                    }
                                    if (useQAxes && !check)
                                        partN.NormTree.QueryAgainstAxes(qBox, triAxes, TriangleSeparatingAxes.Stride * ki, sc.NormHits);
                                    else
                                        partN.NormTree.Query(qBox, sc.NormHits);
                                    for (int h = 0; h < sc.NormHits.Count; ++h) {
                                        int kj = withoutHub[normIdx[sc.NormHits[h]]];
                                        if (check && useQAxes) {
                                            AxisAlignedBox3d bb = triBoxes[kj];
                                            if (TriangleSeparatingAxes.BoxApart(triAxes, TriangleSeparatingAxes.Stride * ki, bb.Min.x, bb.Min.y, bb.Min.z, bb.Max.x, bb.Max.y, bb.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(tris[ki]), ib = Mesh.GetTriangle(tris[kj]);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (tris[ki] < tris[kj] ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                                if (partN.OutTree != null) {
                                    sc.OutHits.Clear();
                                    partN.QueryOutliers(qBox, sc.RawOut, sc.SeenStamp, ref sc.Stamp, sc.OutHits, filterBoxApart: !check);
                                    for (int h = 0; h < sc.OutHits.Count; ++h) {
                                        int oj = sc.OutHits[h];
                                        int kj = withoutHub[outIdx[oj]];
                                        if (check) {
                                            if (TriangleSeparatingAxes.BoxApart(partN.OutlierAxes, TriangleSeparatingAxes.Stride * oj, qBox.Min.x, qBox.Min.y, qBox.Min.z, qBox.Max.x, qBox.Max.y, qBox.Max.z)) {
                                                Index3i ia = Mesh.GetTriangle(tris[ki]), ib = Mesh.GetTriangle(tris[kj]);
                                                Triangle3d A = triangle(ia), B = triangle(ib);
                                                if (tris[ki] < tris[kj] ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                                                    throw new InvalidOperationException("MeshRoundingRepair: box apart along a separating axis intersects");
                                                continue;
                                            }
                                        }
                                        test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                                    }
                                }
                            }
                        } else {
                            for (int pos = it.From; pos < it.To; ++pos) {
                                int ki = mine[pos];
                                query_group_triangle(treeN, withoutHub, tris, ki, triBoxes, ref frame, triAxes != null, mine.Count, pos - it.From, ref boxesFound, sc);
                                for (int h = 0; h < sc.NormHits.Count; ++h)
                                    test_hub_pair(tris, ki, withoutHub[sc.NormHits[h]], triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 8: {
                        // skip == true: non-exact withoutHub -> exact triangles in hub group it.A
                        TriangleBoxTree targetTree = treeG[it.A];
                        List<int> targetMembers = members[it.A];
                        for (int pos = it.From; pos < it.To; ++pos) {
                            int ki = withoutHub[noHubNonExact[pos]];
                            sc.NormHits.Clear();
                            targetTree.Query(triBoxes[ki], sc.NormHits);
                            for (int h = 0; h < sc.NormHits.Count; ++h) {
                                int kj = targetMembers[sc.NormHits[h]];
                                if (isExact[kj] == false) continue;
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 2:
                    case 9: {
                        // hub group it.A -> hub group it.B (Kind 9: skip == true reverse direction, exact in it.B only)
                        List<int> mine = (skip || it.Kind == 9) ? groupNonExact[it.A] : members[it.A];
                        TriangleBoxTree targetTree = treeG[it.B];
                        List<int> targetMembers = members[it.B];
                        bool exactTargetOnly = it.Kind == 9;
                        for (int pos = it.From; pos < it.To; ++pos) {
                            int ki = mine[pos];
                            Index3i ia = Mesh.GetTriangle(tris[ki]);
                            query_group_triangle(targetTree, targetMembers, tris, ki, triBoxes, ref frame, triAxes != null, mine.Count, pos - it.From, ref boxesFound, sc);
                            for (int h = 0; h < sc.NormHits.Count; ++h) {
                                int kj = targetMembers[sc.NormHits[h]];
                                if (exactTargetOnly && isExact[kj] == false) continue;
                                if (shared_hub_raw(ia, Mesh.GetTriangle(tris[kj]), hubIndex) >= 0) continue;
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                    case 3: {
                        int[] star = starTris[it.A];
                        long[] keys = starKeys[it.A];
                        for (int q = it.From; q < it.To; ++q) {
                            int ki = star[(int)(keys[q] >> 32)], kj = star[(int)(uint)keys[q]];
                            if (skip && isExact[ki] && isExact[kj]) continue;
                            if (shared_hub_raw(Mesh.GetTriangle(tris[ki]), Mesh.GetTriangle(tris[kj]), hubIndex) != it.A) continue;
                            test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                        }
                        break;
                    }
                    default: {
                        int[] star = starTris[it.A];
                        for (int i = it.From; i < it.To; ++i) {
                            int ki = star[i];
                            bool exI = skip && isExact[ki];
                            Index3i ia = Mesh.GetTriangle(tris[ki]);
                            for (int j = i + 1; j < star.Length; ++j) {
                                int kj = star[j];
                                if (exI && isExact[kj]) continue;
                                if (shared_hub_raw(ia, Mesh.GetTriangle(tris[kj]), hubIndex) != it.A) continue;
                                test_hub_pair(tris, ki, kj, triAxes, ref local, ref apartHere);
                            }
                        }
                        break;
                    }
                }
                found[itemIdx] = local;
                apartAt[itemIdx] = apartHere;
            });

            if (triAxes != null) {
                long apart = 0;
                for (int k = 0; k < apartAt.Length; ++k)
                    apart += apartAt[k];
                AxisApartPairs += apart;
            }
            var pairs = new List<Index2i>();
            for (int k = 0; k < found.Length; ++k)
                if (found[k] != null)
                    pairs.AddRange(found[k]);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        // the triangles that changed since the last search, in the order of their ids, and (pairs) the pairs found then that they are no part of
        List<int> changed_triangles(List<Index2i> pairs)
        {
            foreach (Index2i p in lastPairs)
                if (pairsStale.Contains(p.a) == false && pairsStale.Contains(p.b) == false)
                    pairs.Add(p);
            var changedTris = new List<int>();
            foreach (int t in pairsStale)
                if (Mesh.IsTriangle(t))
                    changedTris.Add(t);
            changedTris.Sort();
            return changedTris;
        }

        // more changed triangles than this: a new tree
        const int OpenEdgeKeepTree = 1024;
        // for tests: the searches of the last Apply that kept the tree
        internal int KeptTreeSearches;

        // the pairs that intersecting_pairs_of_changed finds, with the tree as it is
        List<Index2i> intersecting_pairs_near_changed()
        {
            var pairs = new List<Index2i>();
            var around = new List<int>();
            KeptTreeSearches++;
            foreach (int ta in changed_triangles(pairs)) {
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    continue;
                near(box(ia), around);
                foreach (int tb in around) {
                    if (tb == ta || (tb < ta && pairsStale.Contains(tb)))
                        continue;
                    Index3i ib = Mesh.GetTriangle(tb);
                    Triangle3d B = triangle(ib);
                    if (ExactTriangleIntersection.IsDegenerate(ref B))
                        continue;
                    if (ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A))
                        pairs.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                }
            }
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }

        // (check) every pair, with a tree of the mesh as it is; the one in use stays
        List<Index2i> intersecting_pairs_of_new_tree()
        {
            TriangleBoxTree oldTree = tree, oldDirtyTree = dirtyTree;
            List<int> oldTids = treeTids, wasDirty = new List<int>(dirty), wasPending = new List<int>(pending);
            rebuild_tree();
            List<Index2i> all = intersecting_pairs_all(skipExact: false);
            tree = oldTree;
            treeTids = oldTids;
            dirtyTree = oldDirtyTree;
            dirty.UnionWith(wasDirty);
            pending.AddRange(wasPending);
            pendingSet.UnionWith(wasPending);
            return all;
        }

        [MethodImpl(JitHints.Optimize)]
        List<Index2i> intersecting_pairs_of_changed()
        {
            var pairs = new List<Index2i>();
            List<int> changedTris = changed_triangles(pairs);
            int[] tris = treeTids.ToArray();
            var found = new List<Index2i>[changedTris.Count];
            gParallel.ForRangeSmall(changedTris.Count, (k) => {
                int ta = changedTris[k];
                Index3i ia = Mesh.GetTriangle(ta);
                Triangle3d A = triangle(ia);
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                List<Index2i> local = null;
                tree.Query(box(ia), (i) => {
                    int tb = tris[i];
                    // (a pair of two changed triangles once, from the smaller one)
                    if (tb == ta || (tb < ta && pairsStale.Contains(tb))) return;
                    Index3i ib = Mesh.GetTriangle(tb);
                    Triangle3d B = triangle(ib);
                    if (ExactTriangleIntersection.IsDegenerate(ref B)) return;
                    // (the smaller id first, as in intersecting_pairs_all)
                    bool hit = ta < tb ? intersects(ia, ref A, ib, ref B) : intersects(ib, ref B, ia, ref A);
                    if (hit) {
                        if (local == null) local = new List<Index2i>();
                        local.Add(new Index2i(Math.Min(ta, tb), Math.Max(ta, tb)));
                    }
                });
                found[k] = local;
            });
            foreach (List<Index2i> local in found)
                if (local != null)
                    pairs.AddRange(local);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
        }
    }
}
