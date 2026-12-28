// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// Rounding repair: tolerances per component, positions, intersection tests and the tree of nearby triangles
namespace g3
{
    public partial class MeshRoundingRepair
    {
        // the components (union-find over the triangles' vertices) and their tolerances: degenerate area DegenerateArea
        // box^2 (box: the diagonal of all triangles, the largest component's if they are far apart; for the degenerate
        // test and the steps that aim at it), the area of the other guards DegenerateArea size^2 (tiny components,
        // triangles that may turn over) and bound
        // max(MaxDisplacement size, UlpFactor ulp(largest coordinate of the component), AbsoluteTolerance), with size the
        // largest component's diagonal, the same for all; only the ulp term is per component. Edits stay
        // within one component (see the class comment), so the drift bound, and the proof of the Hausdorff bound, are per
        // component
        void component_scales()
        {
            List<AxisAlignedBox3d> boxes = gs.MeshRepairMetrics.ComponentBoxes(Mesh, out componentOf);
            nestingMesh = null;
            nestingTree = null;
            int n = Math.Max(boxes.Count, 1);
            measure_parts(boxes);
            areaEpsC = new double[n]; sizeAreaC = new double[n]; maxLengthC = new double[n]; coarseC = new bool[n];
            maxLength = 0;
            // the size: the largest component's diagonal (not the box of all: components far apart would inflate it).
            // A diagonal that is not finite (NaN or infinite: coordinates that are not finite, or finite ones whose extent
            // overflows) makes the size NaN, whatever the order of the components: every edit is rejected (the bound is
            // NaN), no component is removed as tiny or thin (an infinite size would remove every closed component as tiny),
            // and the repair is not clean (ScaleNotFinite: by area nothing is degenerate)
            double size = gs.MeshRepairMetrics.LargestDiagonal(boxes);
            largestDiagonal = size;
            ScaleNotFinite = double.IsNaN(size);
            // the degenerate area: relative to the diagonal of all triangles, as MeshRobustRepair.NotCleanReason, while
            // the components lie close together (that box at most FarApart times the largest component's diagonal):
            // the repair then never calls clean what the evaluator calls degenerate. With the largest component's
            // diagonal, components side by side (eg the pieces of an intersection, box / largest 1.6, or the 29 to 785
            // fragments of a Thingi10K intersection or difference, up to 16) made the test
            // weaker by (box / largest)^2 and the slivers between the two areas stayed. Components far apart (a part
            // 1e4 to 1e12 away) keep the largest component's: with the box's, every triangle of the parts is
            // "degenerate", and the edits that try to fix them deform the far part within its ulp bound (a radius 0.1
            // sphere 1e12 away lost 7e-5 of volume) and cost seconds, while the result stays degenerate by the box
            // anyway (MeshRobustRepair's ScaleDisparity). Not finite (an overflowing box): the largest component's
            var all = AxisAlignedBox3d.Empty;
            foreach (AxisAlignedBox3d bx in boxes)
                all.Contain(bx);
            double areaSize = all.DiagonalLength;
            if (boxes.Count == 0 || double.IsNaN(size) || !(areaSize <= FarApart * size))
                areaSize = size;
            for (int c = 0; c < boxes.Count; ++c) {
                AxisAlignedBox3d bounds = boxes[c];
                double diag = size;
                areaEpsC[c] = relativeDegenerateArea * areaSize * areaSize;
                sizeAreaC[c] = relativeDegenerateArea * diag * diag;
                // (ulp of the largest absolute coordinate, a power of two: 2^k scales keep the same result, bit for bit;
                // a bound that is not finite has no ulp term)
                double largest = Math.Max(bounds.Min.MaxAbs, bounds.Max.MaxAbs);
                double ulpTerm = UlpFactor * ulp(largest);
                if (!(ulpTerm >= 0 && ulpTerm < double.PositiveInfinity))
                    ulpTerm = 0;
                double ml = Math.Max(MaxDisplacement * diag, Math.Max(ulpTerm, AbsoluteTolerance));
                // (a bound that is not finite, from coordinates that are not or a diagonal that overflows, rejects every
                // edit in the component)
                if (!(ml < double.PositiveInfinity))
                    ml = double.NaN;
                maxLengthC[c] = ml;
                coarseC[c] = ulpTerm > MaxDisplacement * diag;
                anyCoarse |= coarseC[c];
                if (!(ml <= maxLength))
                    maxLength = (ml >= 0) ? ml : (maxLength > 0 ? maxLength : ml);
            }
        }

        bool is_bad(int tid)
        {
            return is_bad(Mesh.GetTriangle(tid));
        }

        bool is_bad(Index3i t)
        {
            if (area(t) < areaEps_of(t.a))
                return true;
            Triangle3d tri = triangle(t);
            return ExactTriangleIntersection.IsDegenerate(ref tri);
        }

        static Vector3d key(Vector3d p)
        {
            // -0.0 and 0.0 are the same position
            return new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
        }

        void position_add(int v, Vector3d p)
        {
            List<int> list;
            if (atPosition.TryGetValue(key(p), out list) == false)
                atPosition[key(p)] = list = new List<int>(1);
            list.Add(v);
            int least = list.Count > 1 ? Math.Min(canonId[list[0]], v) : v;
            foreach (int u in list)
                canonId[u] = least;
        }

        void position_remove(int v, Vector3d p)
        {
            List<int> list;
            if (atPosition.TryGetValue(key(p), out list) && list.Remove(v)) {
                if (list.Count == 0)
                    atPosition.Remove(key(p));
                else if (canonId[list[0]] == v) {
                    int least = list[0];
                    foreach (int u in list)
                        least = Math.Min(least, u);
                    foreach (int u in list)
                        canonId[u] = least;
                }
            }
        }

        // the vertex id that stands for all vertices at v's position (SharedPositionsTouch), else v
        [MethodImpl(JitHints.Optimize)]
        int canonical(int v)
        {
            if (atPosition == null)
                return v;
            if (check) {
                int fast = canonical_of(v, true), slow = canonical_of(v, false);
                if (fast != slow)
                    throw new InvalidOperationException("MeshRoundingRepair: canonical id differs from the dictionary");
                return fast;
            }
            return canonical_of(v, true);
        }

        [MethodImpl(JitHints.Optimize)]
        int canonical_of(int v, bool cached)
        {
            // (v is at its position in the mesh, with the smallest id there in canonId: that one, or the moved vertex
            // if it is proposed there with a smaller id; the dictionary only if the moved vertex is the smallest one
            // at v's position, which it leaves, or v is the moved vertex)
            if (cached && v != movedV && movedV2 < 0) {
                int least = canonId[v];
                if (least != movedV) {
                    if (movedV >= 0 && movedV < least && key(movedPos) == key(Mesh.GetVertex(v)))
                        return movedV;
                    return least;
                }
            }
            // the smallest id at v's position: the vertices there, the moved one at its proposed position
            Vector3d p = key(pos(v));
            int best = v;
            List<int> list;
            if (atPosition.TryGetValue(p, out list))
                foreach (int u in list)
                    if (u != movedV && u != movedV2 && u < best)
                        best = u;
            if (movedV >= 0 && movedV < best && key(movedPos) == p)
                best = movedV;
            if (movedV2 >= 0 && movedV2 < best && key(movedPos2) == p)
                best = movedV2;
            return best;
        }

        Index3i canonical(Index3i t)
        {
            return new Index3i(canonical(t.a), canonical(t.b), canonical(t.c));
        }

        // do the non-degenerate triangles t and u intersect beyond what they share (MeshRepairMetrics). The projection
        // filter TriangleTriangleFilter decides first where a projection settles the pair with exact Orient2d and
        // comparisons only (along a common axis plane, along the dominant axis of the first triangle's normal, or with one
        // triangle in an axis plane: coplanar neighbours, caps and walls of CAD parts touching at a rim, whose Orient3d is
        // exactly 0 and slow in its exact stage), else the exact test decides: the same answer either way, so the repair
        // is unchanged bit for bit. (A vertex id shared by both triangles means the same position, as the filter requires: the canonical
        // ids are equal exactly at equal positions)
        [MethodImpl(JitHints.Optimize)]
        bool intersects(Index3i t, ref Triangle3d T, Index3i u, ref Triangle3d U)
        {
            Index3i ct = canonical(t), cu = canonical(u);
            if (check) {
                int decision = TriangleTriangleFilter.BeyondShared(ct, ref T, cu, ref U);
                bool exact = ExactTriangleIntersection.IntersectsBeyondShared(ct, ref T, cu, ref U);
                if (decision != TriangleTriangleFilter.Undecided) {
                    if (exact != (decision == TriangleTriangleFilter.Intersecting))
                        throw new InvalidOperationException("MeshRoundingRepair: the projection filter differs from the exact test");
                    System.Threading.Interlocked.Increment(ref FilterDecisions);
                }
                System.Threading.Interlocked.Increment(ref PairTestsChecked);
                int thread = Environment.CurrentManagedThreadId;
                if (checkedThreads.ContainsKey(thread) == false)   // (lock free; TryAdd takes a lock on every call, #2488)
                    checkedThreads.TryAdd(thread, true);
                return exact;
            }
            return TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, cu, ref U);
        }

        bool intersects(int ta, int tb)
        {
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            Triangle3d A = triangle(a), B = triangle(b);
            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                return false;
            return intersects(a, ref A, b, ref B);
        }


        // ---- spatial queries ----

        [MethodImpl(JitHints.Optimize)]
        void rebuild_tree()
        {
            treeTids = new List<int>(Mesh.TriangleCount);
            foreach (int tid in Mesh.TriangleIndices())
                treeTids.Add(tid);
            // (the boxes per triangle in parallel, each into its own slot: min / max, exact; no edit is pending)
            var boxAt = new AxisAlignedBox3d[treeTids.Count];
            gParallel.ForRange((treeTids.Count + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(treeTids.Count, (b + 1) * TriangleBlock);
                for (int i = b * TriangleBlock; i < end; ++i)
                    boxAt[i] = box(Mesh.GetTriangle(treeTids[i]));
            });
            tree = new TriangleBoxTree(new List<AxisAlignedBox3d>(boxAt));
            dirty.Clear();
            dirtyTree = null;
            farTree = farDirtyTree = null;
            pending.Clear();
            pendingSet.Clear();
            version++;
        }

        void mark_dirty(int tid)
        {
            meshEdits++;
            drop_range(tid);
            index_changed(tid);
            if (exactAtStart != null && tid >= 0 && tid < exactAtStart.Length)
                exactAtStart[tid] = new Index3i(-1, -1, -1);
            dirty.Add(tid);
            drop_from_far_trees(tid);
            pairsStale.Add(tid);
            if (dirtyTree != null && pendingSet.Add(tid))
                pending.Add(tid);
            version++;
            if (Mesh.IsTriangle(tid)) {
                Index3i tv = Mesh.GetTriangle(tid);
                changed.Add(tv.a); changed.Add(tv.b); changed.Add(tv.c);
            }
            // (the changed triangles are searched linearly)
            if (dirty.Count > Math.Max(1024, Mesh.TriangleCount / 16))
                rebuild_tree();
        }

        // the current triangles whose box overlaps query (each once)
        [MethodImpl(JitHints.Optimize)]
        void near(AxisAlignedBox3d query, List<int> result)
        {
            near_core(query, result);
        }

        // the number of triangles near(query) finds, without the list: the same tree queries, rebuilds and scans, so the same
        // count and the same state afterwards (improves no longer adds it to enumeratedNeighbours: the old side counts no neighbours, #2478)
        int near_count(AxisAlignedBox3d query)
        {
            return near_core(query, null);
        }

        // the tree of the dirty triangles, built anew (called by near_core with no proposed position: movedV -1)
        void rebuild_dirty_tree()
        {
            dirtyTids = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (int t in dirty) {
                if (Mesh.IsTriangle(t) == false)
                    continue;
                dirtyTids.Add(t);
                boxes.Add(box(Mesh.GetTriangle(t)));
            }
            dirtyTree = new TriangleBoxTree(boxes);
            farDirtyTree = null;
            DirtyTreeBuilds++;
            dirtyTreeLog?.Add(((long)evaluations << 32) | (uint)dirtyTids.Count);
            pending.Clear();
            pendingSet.Clear();
        }

        // (#2478 lever 2) what a query of near does to its structures, without the query: the dirty tree is rebuilt where near
        // would rebuild it. Where a query is no longer made (the old side from the partner lists, a hub query answered by the hub
        // index), this keeps the structures, and so the order of every later query, as they were
        void sync_near()
        {
            if (dirty.Count == 0 || (dirtyTree != null && pending.Count <= 256))
                return;
            int save = movedV, save2 = movedV2;
            movedV = movedV2 = -1;
            rebuild_dirty_tree();
            movedV = save;
            movedV2 = save2;
        }

        [MethodImpl(JitHints.Optimize)]
        int near_core(AxisAlignedBox3d query, List<int> result, bool notFar = false)
        {
            int count = 0;
            result?.Clear();
            int save = movedV, save2 = movedV2;
            if (notFar) {
                // (near_not_far: the triangles that are apart are counted there)
                movedV = movedV2 = -1;
                if (farTree == null)
                    farTree = far_tree(tree, treeTids, dirty, ref farLeafOf);
                query_far_tree(farTree, query, result);
                movedV = save;
                movedV2 = save2;
            } else {
                // (the list overload: no list and no closure per query)
                hits.Clear();
                tree.Query(query, hits);
                foreach (int i in hits) {
                    int t = treeTids[i];
                    if (dirty.Contains(t) == false && Mesh.IsTriangle(t))
                        { result?.Add(t); count++; }
                }
            }
            if (dirty.Count == 0)
                return count;
            movedV = movedV2 = -1;
            if (dirtyTree == null || pending.Count > 256)
                rebuild_dirty_tree();
            // (a triangle in the tree that changed since is in pending, with its current box; one removed since is skipped)
            if (notFar) {
                if (farDirtyTree == null)
                    farDirtyTree = far_tree(dirtyTree, dirtyTids, pendingSet, ref farDirtyLeafOf);
                query_far_tree(farDirtyTree, query, result);
            } else {
                hits.Clear();
                dirtyTree.Query(query, hits);
                foreach (int i in hits) {
                    int t = dirtyTids[i];
                    if (pendingSet.Contains(t) == false && Mesh.IsTriangle(t))
                        { result?.Add(t); count++; }
                }
            }
            if (pending.Count > MaxPendingScanned)
                MaxPendingScanned = pending.Count;
            if (pendingFromMesh) {
                foreach (int t in pending)
                    if (Mesh.IsTriangle(t) && closed_overlap(box(Mesh.GetTriangle(t)), query))
                        { result?.Add(t); count++; }
            } else if (pending.Count > 0) {
                if (pendingBoxVersion != version)
                    refresh_pending_boxes();
                PendingBoxQueries++;
                double x0 = query.Min.x, y0 = query.Min.y, z0 = query.Min.z, x1 = query.Max.x, y1 = query.Max.y, z1 = query.Max.z;
                double[] pb = pendingBox;
                for (int i = 0, o = 0; i < pending.Count; ++i, o += 6) {
                    int t = pending[i];
                    // (the closed boxes overlap, as closed_overlap)
                    if (Mesh.IsTriangle(t) && !(pb[o + 3] < x0 || pb[o] > x1 || pb[o + 4] < y0 || pb[o + 1] > y1 || pb[o + 5] < z0 || pb[o + 2] > z1))
                        { result?.Add(t); count++; }
                }
            }
            while (notFar && dismissedBefore.Count < result.Count)
                dismissedBefore.Add(dismissed);
            if (check && result != null && notFar == false)
                check_near(query, result);
            movedV = save;
            movedV2 = save2;
            return count;
        }

        // the boxes of the pending triangles from the current mesh (called in near with no proposed position: movedV -1)
        [MethodImpl(JitHints.Optimize)]
        void refresh_pending_boxes()
        {
            if (pendingBox.Length < 6 * pending.Count)
                pendingBox = new double[6 * Math.Max(pending.Count, 256)];
            for (int i = 0, o = 0; i < pending.Count; ++i, o += 6) {
                int t = pending[i];
                // (an entry that is no triangle is skipped by the query; it becomes one again only through mark_dirty)
                if (Mesh.IsTriangle(t) == false)
                    continue;
                AxisAlignedBox3d b = box(Mesh.GetTriangle(t));
                pendingBox[o] = b.Min.x; pendingBox[o + 1] = b.Min.y; pendingBox[o + 2] = b.Min.z;
                pendingBox[o + 3] = b.Max.x; pendingBox[o + 4] = b.Max.y; pendingBox[o + 5] = b.Max.z;
            }
            pendingBoxVersion = version;
            PendingBoxRefreshes++;
        }

        // (CheckOnThisThread) the result of near is the set of current triangles whose current box overlaps query, each
        // once: compared with a scan of all triangles
        void check_near(AxisAlignedBox3d query, List<int> result)
        {
            // (the boxes of the current geometry, from the mesh itself: not through pos, so that a proposed position
            // that leaked into near would show)
            var expected = new List<int>();
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t);
                var b = new AxisAlignedBox3d(Mesh.GetVertex(tv.a));
                b.Contain(Mesh.GetVertex(tv.b)); b.Contain(Mesh.GetVertex(tv.c));
                if (closed_overlap(b, query))
                    expected.Add(t);
            }
            var got = new List<int>(result);
            got.Sort();
            bool same = got.Count == expected.Count;
            for (int i = 0; same && i < got.Count; ++i)
                same = got[i] == expected[i];
            if (same == false)
                throw new InvalidOperationException($"MeshRoundingRepair: near found {got.Count} triangles, a scan {expected.Count}");
            NearChecks++;
        }

        // the closed boxes overlap (as TriangleBoxTree.Query tests; AxisAlignedBox3d.Intersects excludes touching boxes)
        static bool closed_overlap(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return !(a.Max.x < b.Min.x || a.Min.x > b.Max.x || a.Max.y < b.Min.y || a.Min.y > b.Max.y || a.Max.z < b.Min.z || a.Min.z > b.Max.z);
        }

        [MethodImpl(JitHints.Optimize)]
        List<int> degenerate_triangles()
        {
            // (one block: a serial scan, without the marks)
            if (triangle_blocks(Mesh) <= 1) {
                var few = new List<int>();
                foreach (int tid in Mesh.TriangleIndices())
                    if (is_bad(tid))
                        few.Add(tid);
                return few;
            }
            // (the test per triangle in parallel, read only: no proposed edit is pending, movedV = -1; the list in id
            // order, as a serial scan)
            var isBad = new bool[Mesh.MaxTriangleID];
            for_triangles(Mesh, (tid) => isBad[tid] = is_bad(tid));
            var list = new List<int>();
            for (int tid = 0; tid < isBad.Length; ++tid)
                if (isBad[tid])
                    list.Add(tid);
            return list;
        }
    }
}
