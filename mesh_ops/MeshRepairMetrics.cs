// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using g3;
using g3.CoreMathPort;

// MeshRepairMetrics: this file holds the self-intersection counts and pairs, the inconsistently oriented and the folded edges. Further parts of this class are in the MeshRepairMetrics*.cs files beside it:
//   MeshRepairMetrics.Volume.cs: the volume comparisons of a result with its input (volume IoU, lost and missing solid, the readings of the nesting)
//   MeshRepairMetrics.VolumeSampling.cs: the input's solid as the metrics see it, the scaling to the unit frame and the sampled IoU with its interval
//   MeshRepairMetrics.Components.cs: connected parts (lost components, their boxes and sizes) and the region the samples are taken from
namespace gs
{
    /// <summary>
    /// Metrics for judging a repaired (or remeshed, solidified, boolean) mesh against its input, where no
    /// reference result exists (eg Thingi10K):
    ///   - SelfIntersections: exact count of intersecting triangle pairs, including pairs that share a
    ///     vertex or an edge and intersect beyond it (folds lying flat on each other);
    ///   - VolumeIoU: agreement of inside/outside with the input, where "inside" of the input is its
    ///     generalized winding number > 0.5 (Jacobson et al. 2013; also defined for soups and open meshes);
    ///   - certified Hausdorff distances: see MeshHausdorffDistance.
    /// All functions are read-only (the meshes are not modified) and deterministic.
    /// </summary>
    public static partial class MeshRepairMetrics
    {
        /// <summary>
        /// Number of triangle pairs that intersect, exactly (ExactTriangleIntersection). Pairs that share a
        /// vertex count if they intersect anywhere else; pairs that share an edge count if they overlap
        /// (coplanar on the same side). Degenerate (zero area) triangles are skipped.
        /// Builds an AABB tree and runs in parallel; 0 for a mesh without self-intersections.
        /// </summary>
        public static int SelfIntersections(DMesh3 mesh)
        {
            return SelfIntersectionPairs(mesh).Count;
        }

        /// <summary>
        /// SelfIntersections(mesh), but stops counting once more than limit pairs are found (then returns a value
        /// &gt; limit, not the full count): cheap test whether a mesh has more self-intersections than a limit
        /// </summary>
        public static int SelfIntersectionsAtMost(DMesh3 mesh, int limit)
        {
            return SelfIntersectionPairsAtMost(mesh, limit).Count;
        }

        /// <summary>
        /// SelfIntersectionPairs(mesh), but stops once more than limit pairs are found (then returns a list with
        /// Count &gt; limit, not the full set): when Count &lt;= limit, the returned sorted list is the complete set
        /// of self-intersecting non-degenerate triangle pairs of mesh.
        /// </summary>
        internal static List<Index2i> SelfIntersectionPairsAtMost(DMesh3 mesh, int limit, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken), Func<bool> cancelF = null)
        {
            return SelfIntersectionPairsAtMost(mesh, limit, cancel, cancelF, out _);
        }

        internal static List<Index2i> SelfIntersectionPairsAtMost(DMesh3 mesh, int limit, System.Threading.CancellationToken cancel, Func<bool> cancelF, out bool cancelled)
        {
            return self_intersection_pairs(mesh, limit >= int.MaxValue - 1 ? int.MaxValue : Math.Max(limit, 0) + 1, null, cancel, 0, cancelF, out cancelled);
        }

        /// <summary>
        /// true if a triangle pair with a triangle for which isFill is true intersects (as HasSelfIntersections decides); stops at the first
        /// such pair, and pairs of two other triangles are not tested exactly (hole fill check, #2657). Of the pairs that intersect only those
        /// count for which alsoIf (if given) is true; it is called from several threads
        /// </summary>
        internal static bool HasIntersectionWith(DMesh3 mesh, Func<int, bool> isFill, Func<int, int, bool> alsoIf = null)
        {
            return self_intersection_pairs(mesh, 1, pairs_with(mesh, isFill, alsoIf)).Count > 0;
        }

        // all pairs that HasIntersectionWith asks for, each once, sorted
        internal static List<Index2i> IntersectionPairsWith(DMesh3 mesh, Func<int, bool> isFill)
        {
            return self_intersection_pairs(mesh, int.MaxValue, pairs_with(mesh, isFill, null));
        }

        static Func<int, int, bool> pairs_with(DMesh3 mesh, Func<int, bool> isFill, Func<int, int, bool> alsoIf)
        {
            return (ta, tb) => {
                if (!isFill(ta) && !isFill(tb)) return false;
                Triangle3d A = triangle(mesh, ta), B = triangle(mesh, tb);
                return Remesher.pair_intersects(mesh.GetTriangle(ta), ref A, mesh.GetTriangle(tb), ref B) && (alsoIf == null || alsoIf(ta, tb));
            };
        }

        /// <summary> the intersecting triangle pairs (see SelfIntersections), each once, sorted </summary>
        public static List<Index2i> SelfIntersectionPairs(DMesh3 mesh)
        {
            return self_intersection_pairs(mesh, int.MaxValue);
        }

        /// <summary>
        /// SelfIntersections(mesh) &gt; 0, but stops at the first intersecting pair (cheaper for meshes with
        /// self-intersections; the same work for meshes without)
        /// </summary>
        public static bool HasSelfIntersections(DMesh3 mesh)
        {
            return self_intersection_pairs(mesh, 1).Count > 0;
        }

        // true if a triangle pair of after intersects or touches (as HasSelfIntersections decides) where the same pair of before
        // (a copy with the same triangles and other vertex positions, eg a snap to a grid) does not: a pair of before counts only
        // where both triangles are non-degenerate there. Only a pair with a vertex that moved can be new (the others are the same
        // triangles in both), so the exact tests run on those alone. Exact and deterministic: the join stops at the first new pair
        // that any thread finds, and whether there is one does not depend on the threads. Vertices at one position count as one
        // vertex in each mesh (by its lowest ID), so the triangles of an unwelded soup that a snap closes share their edges
        // and corners as in a welded mesh: they touch there without counting
        // A triangle that is not degenerate before and is after (the snap made it a segment or a point) is a fold too: the self-join skips
        // degenerate triangles, so it would not see it (#2216 review). The join polls cancel; a cancelled check returns false and the
        // caller, which polls the token as well, does not use the answer
        internal static bool HasNewSelfIntersections(DMesh3 before, DMesh3 after, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken))
        {
            var moved = new bool[after.MaxVertexID];
            bool any = false;
            foreach (int v in after.VertexIndices()) {
                Vector3d p = before.GetVertex(v), q = after.GetVertex(v);
                moved[v] = p.x != q.x || p.y != q.y || p.z != q.z;
                any |= moved[v];
            }
            if (!any)
                return false;
            foreach (int t in after.TriangleIndices()) {
                Index3i it = after.GetTriangle(t);
                if (!moved[it.a] && !moved[it.b] && !moved[it.c])
                    continue;
                Triangle3d A = triangle(after, t);
                if (!ExactTriangleIntersection.IsDegenerate(ref A))
                    continue;
                A = triangle(before, t);
                if (!ExactTriangleIntersection.IsDegenerate(ref A))
                    return true;
            }
            int[] atAfter = byPosition(after);
            var atBefore = new Lazy<int[]>(() => byPosition(before));     // (only for a pair that intersects after the snap: rare)
            Func<int, int, bool> isNew = new_pair_rule(before, after, moved, atAfter, atBefore);
            return self_intersection_pairs(after, 1, isNew, cancel).Count > 0;
        }

        // the triangle pairs of after that intersect where the same pair of before (the same triangles, other vertex positions) does
        // not, with the pair rule of HasNewSelfIntersections. A triangle that is degenerate after and was not before is paired with
        // itself: the self-join skips degenerate triangles
        internal static List<Index2i> NewSelfIntersectionPairs(DMesh3 before, DMesh3 after)
        {
            var moved = new bool[after.MaxVertexID];
            bool any = false;
            foreach (int v in after.VertexIndices()) {
                Vector3d p = before.GetVertex(v), q = after.GetVertex(v);
                moved[v] = p.x != q.x || p.y != q.y || p.z != q.z;
                any |= moved[v];
            }
            var found = new List<Index2i>();
            if (!any)
                return found;
            foreach (int t in after.TriangleIndices()) {
                Index3i it = after.GetTriangle(t);
                if (!moved[it.a] && !moved[it.b] && !moved[it.c])
                    continue;
                Triangle3d A = triangle(after, t);
                if (!ExactTriangleIntersection.IsDegenerate(ref A))
                    continue;
                A = triangle(before, t);
                if (!ExactTriangleIntersection.IsDegenerate(ref A))
                    found.Add(new Index2i(t, t));
            }
            // (a triangle that collapsed touches its neighbours too: with its vertices back, most of those pairs are gone)
            if (found.Count > 0)
                return found;
            // (vertices that came to one position only now are not one vertex: two walls that lie on each other after the move intersect)
            int[] atAfter = byPosition(after, before);
            var atBefore = new Lazy<int[]>(() => byPosition(before));
            found.AddRange(self_intersection_pairs(after, int.MaxValue, new_pair_rule(before, after, moved, atAfter, atBefore)));
            return found;
        }

        static Func<int, int, bool> new_pair_rule(DMesh3 before, DMesh3 after, bool[] moved, int[] atAfter, Lazy<int[]> atBefore)
        {
            return (ta, tb) => {
                Index3i ia = after.GetTriangle(ta), ib = after.GetTriangle(tb);
                if (!moved[ia.a] && !moved[ia.b] && !moved[ia.c] && !moved[ib.a] && !moved[ib.b] && !moved[ib.c])
                    return false;
                Triangle3d A = triangle(after, ta), B = triangle(after, tb);
                if (!Remesher.pair_intersects(mapped(ia, atAfter), ref A, mapped(ib, atAfter), ref B))
                    return false;
                A = triangle(before, ta); B = triangle(before, tb);
                return ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B)
                    || !Remesher.pair_intersects(mapped(ia, atBefore.Value), ref A, mapped(ib, atBefore.Value), ref B);
            };
        }

        /// <summary>
        /// SelfIntersectionsAtMost(mesh, limit) with the vertices at one position taken as one vertex, so that the triangles of an unwelded
        /// mesh touch at their common edges and corners without counting: ExactMeshArrangement.SelfIntersectingPairs of the mesh (finite
        /// coordinates), without its intersection points. -1 if cancelled
        /// </summary>
        internal static int SelfIntersectionsByPosition(DMesh3 mesh, int limit = int.MaxValue, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken))
        {
            // (a pair that meets beyond its common positions meets beyond its common vertices too, so the positions are needed for those only)
            var at = new Lazy<int[]>(() => byPosition(mesh));
            Func<int, int, bool> meets = (ta, tb) => {
                Index3i ia = mesh.GetTriangle(ta), ib = mesh.GetTriangle(tb);
                Triangle3d A = triangle(mesh, ta), B = triangle(mesh, tb);
                return Remesher.pair_intersects(ia, ref A, ib, ref B)
                    && Remesher.pair_intersects(mapped(ia, at.Value), ref A, mapped(ib, at.Value), ref B);
            };
            int count = self_intersection_pairs(mesh, limit >= int.MaxValue - 1 ? int.MaxValue : Math.Max(limit, 0) + 1, meets, cancel).Count;
            return cancel.IsCancellationRequested ? -1 : count;
        }

        // for each vertex the lowest ID of the vertices at its position (+0.0 makes -0.0 and 0.0 one key)
        // also: only of those that share their position in that mesh too
        static int[] byPosition(DMesh3 mesh, DMesh3 also = null)
        {
            var id = new int[mesh.MaxVertexID];
            var first = new Dictionary<(Vector3d, Vector3d), int>(mesh.VertexCount);
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v), q = also == null ? Vector3d.Zero : also.GetVertex(v);
                var key = (new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0), new Vector3d(q.x + 0.0, q.y + 0.0, q.z + 0.0));
                if (!first.TryGetValue(key, out int f))
                    first.Add(key, f = v);
                id[v] = f;
            }
            return id;
        }

        static Index3i mapped(Index3i t, int[] id) => new Index3i(id[t.a], id[t.b], id[t.c]);

        // vertices of at least this many non-degenerate triangles are hubs of the self-intersection join (#2230): the triangles
        // of a star (all with one vertex in common) have boxes that all overlap, so a box join enumerates d (d - 1) / 2 pairs of a
        // star of degree d. Tests and benchmarks set it for the calling thread only (2: every vertex of a triangle pair is a hub), so a test
        // class that lowers it cannot slow down the tests of other classes that run in parallel; 64 where it is not set
        internal static int HubDegree {
            get { return hubDegreeOverride > 0 ? hubDegreeOverride : DefaultHubDegree; }
            set { hubDegreeOverride = value; }
        }
        internal const int DefaultHubDegree = 64;
        [ThreadStatic] static int hubDegreeOverride;
        // tests: the work of the last join on this thread: box pairs of the tree join, hits of the cross queries, pairs that the
        // star test left as candidates (and, where it gave up, all the pairs of the star)
        [ThreadStatic] internal static long LastJoinWork;
        // tests: the hubs of the last join on this thread, and the stars that gave up (all pairs tested)
        [ThreadStatic] internal static int LastJoinHubs, LastJoinStarsAllPairs;
        // tests: keep the pairs in the order the work items gave them (before the final sort), to check that the order is fixed
        [ThreadStatic] internal static bool RecordUnsorted;
        [ThreadStatic] internal static List<Index2i> LastJoinUnsorted;

        // stop once maxPairs pairs are found (then at least maxPairs pairs are returned if there are as many).
        // The candidates are the pairs of overlapping (closed) boxes of the non-degenerate triangles, from the self-join of
        // a box tree (the one of the exact boolean): every intersecting pair has overlapping closed boxes, so none is
        // missed, and the exact test decides. The work items of the join run in parallel, each into its own list; the
        // pairs are sorted at the end, so with maxPairs = int.MaxValue the result does not depend on the threads
        // (with a smaller maxPairs the pairs found first are kept, which thread timing decides).
        // (pairOf, if given, decides a candidate pair (ta < tb) in place of the exact test of the triangles of mesh)
        // Hubs (#2230): a raw vertex id with at least HubDegree triangles. Every triangle gets the smallest hub among its corners
        // (or none). The triangles without a hub are joined with each other as before; a group of a hub is never joined with itself:
        // its pairs share the hub and are decided by the star of that hub (MeshStarIntersections: the candidates of the star, then
        // the same exact test). A pair of two triangles in groups that share a hub vertex belongs to the star of the smallest hub
        // they share; a pair that shares none is found by the box queries of the one group into the other (and into the triangles
        // without a hub). So every pair of triangles is decided once, by the test that decides it everywhere else, and the set of
        // pairs is the one of the plain join. Pairs that meet at distinct vertices with the same position share no vertex id, so
        // they are never left to a star.
        // (hubDegree, if given, in place of HubDegree)
        internal static List<Index2i> self_intersection_pairs(DMesh3 mesh, int maxPairs, Func<int, int, bool> pairOf = null, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken), int hubDegree = 0, Func<bool> cancelF = null)
        {
            return self_intersection_pairs(mesh, maxPairs, pairOf, cancel, hubDegree, cancelF, out _);
        }

        internal static List<Index2i> self_intersection_pairs(DMesh3 mesh, int maxPairs, Func<int, int, bool> pairOf, System.Threading.CancellationToken cancel, int hubDegree, Func<bool> cancelF, out bool wasCancelled)
        {
            int cancelled = 0;
            wasCancelled = false;
            try {
            bool canCancel = cancelF != null || cancel.CanBeCanceled;
            Func<bool> isCancelledFast = canCancel ? (Func<bool>)(() => System.Threading.Volatile.Read(ref cancelled) != 0) : null;
            Func<bool> isCancelled = canCancel ? (Func<bool>)(() => {
                if (System.Threading.Volatile.Read(ref cancelled) != 0) return true;
                if (cancel.IsCancellationRequested || (cancelF != null && cancelF())) {
                    System.Threading.Volatile.Write(ref cancelled, 1);
                    return true;
                }
                return false;
            }) : null;
            var pairs = new List<Index2i>();
            LastJoinWork = 0; LastJoinHubs = 0; LastJoinStarsAllPairs = 0;
            if (isCancelled != null && isCancelled())
                return pairs;
            var tids = new List<int>(mesh.TriangleCount);
            var boxes = new List<AxisAlignedBox3d>(mesh.TriangleCount);
            int ti = 0;
            foreach (int t in mesh.TriangleIndices()) {
                if (isCancelled != null && (ti++ & 255) == 0 && isCancelled())
                    return pairs;
                Triangle3d T = triangle(mesh, t);
                if (ExactTriangleIntersection.IsDegenerate(ref T)) continue;
                AxisAlignedBox3d box = new AxisAlignedBox3d(T.V0); box.Contain(T.V1); box.Contain(T.V2);
                tids.Add(t); boxes.Add(box);
            }
            if (tids.Count < 2)
                return pairs;
            // the hubs: vertices with enough non-degenerate triangles, in ascending id
            hubDegree = Math.Max(2, hubDegree > 0 ? hubDegree : HubDegree);
            var degree = new int[mesh.MaxVertexID];
            for (int i = 0; i < tids.Count; ++i) {
                Index3i t = mesh.GetTriangle(tids[i]);
                degree[t.a]++; degree[t.b]++; degree[t.c]++;
            }
            List<int> hubList = null;
            for (int v = 0; v < degree.Length; ++v)
                if (degree[v] >= hubDegree)
                    (hubList ?? (hubList = new List<int>())).Add(v);
            Func<int, int, bool> decide = (ta, tb) => {
                if (pairOf != null)
                    return pairOf(ta, tb);
                Triangle3d A = triangle(mesh, ta), B = triangle(mesh, tb);
                return Remesher.pair_intersects(mesh.GetTriangle(ta), ref A, mesh.GetTriangle(tb), ref B);
            };
            int count = 0;
            long work = 0;
            List<Index2i>[] found;
            if (hubList == null) {
                OutlierBoxPartition.GetTriangleDelegate getTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    Index3i tv = mesh.GetTriangle(tids[idx]);
                    v0 = mesh.GetVertex(tv.a); v1 = mesh.GetVertex(tv.b); v2 = mesh.GetVertex(tv.c);
                };
                if (isCancelled != null && isCancelled())
                    return pairs;
                OutlierBoxPartition part = OutlierBoxPartition.TryBuild(tids.Count, boxes, getTri);
                if (isCancelled != null && isCancelled())
                    return pairs;
                align_outliers(part, getTri);
                if (part == null) {
                    if (isCancelled != null && isCancelled())
                        return pairs;
                    // (#2230 step 2) long thin triangles tilted against the axes: boxes in a frame aligned to them, the same pairs
                    List<AxisAlignedBox3d> joinBoxes = ExactMeshAlignedBoxes.TryBuild(boxes, getTri, out _, alongEdges: true) ?? boxes;
                    if (isCancelled != null && isCancelled())
                        return pairs;
                    var tree = new TriangleBoxTree(joinBoxes);
                    if (isCancelled != null && isCancelled())
                        return pairs;
                    // (#4050) many layers close together: without the pairs that are apart along a normal
                    CloseLayerPairs layers = CloseLayerPairs.TryBuild(tree, joinBoxes, getTri);
                    if (isCancelled != null && isCancelled())
                        return pairs;
                    List<Index2i> tasks = layers != null ? layers.Tasks : tree.SelfPairTasks(256);
                    found = new List<Index2i>[tasks.Count];
                    gParallel.ForRangeLargestFirst(tasks.Count, (k) => {
                        if (System.Threading.Volatile.Read(ref count) >= maxPairs || (isCancelled != null && isCancelled())) return;
                        List<Index2i> local = null;
                        long w = 0;
                        Func<int, int, bool> visit = (i, j) => {
                            if (isCancelledFast != null && (isCancelledFast() || ((w & 255) == 0 && isCancelled()))) return false;
                            ++w;
                            int ta = Math.Min(tids[i], tids[j]), tb = Math.Max(tids[i], tids[j]);
                            if (decide(ta, tb)) {
                                (local ?? (local = new List<Index2i>())).Add(new Index2i(ta, tb));
                                // (stop this work item once the limit is reached anywhere)
                                if (maxPairs != int.MaxValue && System.Threading.Interlocked.Increment(ref count) >= maxPairs) return false;
                            }
                            return true;
                        };
                        if (layers != null) layers.SelfPairs(tasks[k], visit); else tree.SelfPairs(tasks[k], visit);
                        found[k] = local;
                        System.Threading.Interlocked.Add(ref work, w);
                    });
                } else {
                    if (isCancelled != null && isCancelled())
                        return pairs;
                    CloseLayerPairs layers = CloseLayerPairs.TryBuild(part, boxes, getTri);
                    found = outlier_join(tids, part, layers, getTri, maxPairs, decide, isCancelled, isCancelledFast, ref count, ref work);
                }
            } else {
                found = hub_join(mesh, tids, boxes, hubList.ToArray(), maxPairs, decide, isCancelled, isCancelledFast, ref count, ref work);
            }
            LastJoinWork = work;
            foreach (var local in found)
                if (local != null) pairs.AddRange(local);
            if (isCancelledFast != null && isCancelledFast())
                return pairs;
            if (RecordUnsorted)
                LastJoinUnsorted = new List<Index2i>(pairs);
            pairs.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return pairs;
            } finally {
                wasCancelled = System.Threading.Volatile.Read(ref cancelled) != 0;
            }
        }

        // the sampled boxes of align_outliers
        const int AlignSample = 512;

        // Gives the partition's outliers a tree in their own aligned frame (OutlierBoxPartition.AlignedOutTree) where that is far better than the
        // slabs on the world axes: at most 1/16 of the sampled overlapping box pairs of their whole boxes, as many as the slabs can save at best (#2230)
        static void align_outliers(OutlierBoxPartition part, OutlierBoxPartition.GetTriangleDelegate getTri)
        {
            if (part == null)
                return;
            int[] outliers = part.OutlierIndices;
            OutlierBoxPartition.GetTriangleDelegate getOutlier = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => getTri(outliers[idx], out v0, out v1, out v2);
            List<AxisAlignedBox3d> aligned = ExactMeshAlignedBoxes.TryBuild(part.OutlierBoxes, getOutlier, out _, alongEdges: true);
            if (aligned == null)
                return;
            int count = outliers.Length, n = Math.Min(AlignSample, count);
            long world = 0, turned = 0;
            for (int i = 0; i < n; ++i) {
                int a = ExactMeshAlignedBoxes.sample_index(i, n, count);
                for (int j = i + 1; j < n; ++j) {
                    int b = ExactMeshAlignedBoxes.sample_index(j, n, count);
                    if (part.OutlierBoxes[a].Intersects(part.OutlierBoxes[b])) world++;
                    if (aligned[a].Intersects(aligned[b])) turned++;
                }
            }
            if (turned <= world / 16)
                part.AlignedOutTree = new TriangleBoxTree(aligned);
        }

        // (#2359 Stage 1) partitioned self-join when hubList == null: disjoint (N,N), (O,N), (O,O) items in fixed order
        static List<Index2i>[] outlier_join(List<int> tids, OutlierBoxPartition part, CloseLayerPairs layers, OutlierBoxPartition.GetTriangleDelegate getTri,
            int maxPairs, Func<int, int, bool> decide, Func<bool> isCancelled, Func<bool> isCancelledFast, ref int count, ref long work)
        {
            List<Index2i> normTasks = layers != null ? layers.Tasks : part.NormTree != null ? part.NormTree.SelfPairTasks(256) : new List<Index2i>();
            int outCount = part.NormTree != null ? part.OutlierIndices.Length : 0;
            const int OutBlock = 16;
            int outBlocks = (outCount + OutBlock - 1) / OutBlock;
            if (isCancelled != null && isCancelled())
                return new List<Index2i>[0];
            long[] ooCands = part.CollectOutlierOutlierCandidates(getTri, out long ooWork);
            System.Threading.Interlocked.Add(ref work, ooWork);
            const int OoBlock = 1024;
            int ooBlocks = (ooCands.Length + OoBlock - 1) / OoBlock;

            int totalItems = normTasks.Count + outBlocks + ooBlocks;
            var found = new List<Index2i>[totalItems];
            int cnt = count;
            long wk = 0;
            int[] normIdx = part.NormalIndices;
            int[] outIdx = part.OutlierIndices;
            AxisAlignedBox3d[] outBoxes = part.OutlierBoxes;
            double[] outAxes = part.OutlierAxes;

            gParallel.ForRangeLargestFirst(totalItems, (item) => {
                if (System.Threading.Volatile.Read(ref cnt) >= maxPairs || (isCancelled != null && isCancelled())) return;
                List<Index2i> local = null;
                long w = 0;
                bool stop = false;
                if (item < normTasks.Count) {
                    Func<int, int, bool> visit = (ni, nj) => {
                        if (isCancelledFast != null && (isCancelledFast() || ((w & 255) == 0 && isCancelled()))) return false;
                        ++w;
                        int a = normIdx[ni], b = normIdx[nj];
                        int ta = Math.Min(tids[a], tids[b]), tb = Math.Max(tids[a], tids[b]);
                        if (decide(ta, tb)) {
                            (local ?? (local = new List<Index2i>())).Add(new Index2i(ta, tb));
                            if (maxPairs != int.MaxValue && System.Threading.Interlocked.Increment(ref cnt) >= maxPairs) return false;
                        }
                        return true;
                    };
                    if (layers != null) layers.SelfPairs(normTasks[item], visit); else part.NormTree.SelfPairs(normTasks[item], visit);
                } else if (item < normTasks.Count + outBlocks) {
                    int bi = item - normTasks.Count;
                    int from = bi * OutBlock, to = Math.Min(outCount, from + OutBlock);
                    for (int oi = from; oi < to && !stop; ++oi) {
                        if (isCancelled != null && isCancelled()) break;
                        int a = outIdx[oi];
                        int ta0 = tids[a];
                        part.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, (ni) => {
                            if (isCancelledFast != null && (isCancelledFast() || ((w & 255) == 0 && isCancelled()))) { stop = true; return false; }
                            ++w;
                            int tb0 = tids[normIdx[ni]];
                            int ta = Math.Min(ta0, tb0), tb = Math.Max(ta0, tb0);
                            if (decide(ta, tb)) {
                                (local ?? (local = new List<Index2i>())).Add(new Index2i(ta, tb));
                                if (maxPairs != int.MaxValue && System.Threading.Interlocked.Increment(ref cnt) >= maxPairs) { stop = true; return false; }
                            }
                            return true;
                        });
                    }
                } else {
                    int bi = item - normTasks.Count - outBlocks;
                    int from = bi * OoBlock, to = Math.Min(ooCands.Length, from + OoBlock);
                    for (int q = from; q < to && !stop; ++q) {
                        if (isCancelledFast != null && (isCancelledFast() || (((q - from) & 255) == 0 && isCancelled()))) break;
                        long pr = ooCands[q];
                        int a = outIdx[(int)(pr >> 32)], b = outIdx[(int)(uint)pr];
                        int ta = Math.Min(tids[a], tids[b]), tb = Math.Max(tids[a], tids[b]);
                        if (decide(ta, tb)) {
                            (local ?? (local = new List<Index2i>())).Add(new Index2i(ta, tb));
                            if (maxPairs != int.MaxValue && System.Threading.Interlocked.Increment(ref cnt) >= maxPairs) stop = true;
                        }
                    }
                }
                found[item] = local;
                System.Threading.Interlocked.Add(ref wk, w);
            });
            count = cnt;
            work += wk;
            return found;
        }

        // one unit of the work of the join with hubs, each into a list of its own (so the result does not depend on the threads)
        struct JoinItem
        {
            public int Kind;        // 0 tree join task, 1 hub group against the triangles without hub, 2 hub group against another group, 3 candidates of a star, 4 rows of the all pairs of a star, 5 withoutHub outlier->normal, 6 withoutHub outlier-outlier
            public int A, B, From, To;
        }

        const int ChunkTriangles = 2048, ChunkKeys = 4096, ChunkPairs = 1 << 18;

        // the smallest hub that both triangles have as a corner (-1: none)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int shared_hub(Index3i x, Index3i y, int[] hubIndex)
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

        // the groups (those with members) whose boxes touch: a self-join of the group boxes (a tree: with many hubs, as in a grid where every vertex
        // is one, all pairs of groups would be nh^2 / 2 box tests), in the order of ascending (g, g2)
        internal static List<Index2i> touching_groups(List<int>[] members, AxisAlignedBox3d[] boxG)
        {
            var gids = new List<int>();
            var gboxes = new List<AxisAlignedBox3d>();
            for (int g = 0; g < members.Length; ++g)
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
            return touching;
        }

        static List<Index2i>[] hub_join(DMesh3 mesh, List<int> tids, List<AxisAlignedBox3d> boxes, int[] hubVertices, int maxPairs,
            Func<int, int, bool> decide, Func<bool> isCancelled, Func<bool> isCancelledFast, ref int count, ref long work)
        {
            int n = tids.Count, nh = hubVertices.Length;
            var hubIndex = new int[mesh.MaxVertexID];
            for (int v = 0; v < hubIndex.Length; ++v)
                hubIndex[v] = -1;
            for (int h = 0; h < nh; ++h)
                hubIndex[hubVertices[h]] = h;
            var localOf = new int[mesh.MaxTriangleID];
            for (int t = 0; t < localOf.Length; ++t)
                localOf[t] = -1;
            for (int i = 0; i < n; ++i)
                localOf[tids[i]] = i;
            // the groups: every triangle goes to its smallest hub (the members in ascending local index)
            var members = new List<int>[nh];
            var withoutHub = new List<int>();
            for (int i = 0; i < n; ++i) {
                Index3i t = mesh.GetTriangle(tids[i]);
                int g = int.MaxValue;
                for (int k = 0; k < 3; ++k) {
                    int h = hubIndex[t[k]];
                    if (h >= 0 && h < g) g = h;
                }
                if (g == int.MaxValue)
                    withoutHub.Add(i);
                else
                    (members[g] ?? (members[g] = new List<int>())).Add(i);
            }
            TriangleBoxTree treeN = null;
            CloseLayerPairs layersN = null;     // (#4050, as in the join without hubs; of treeN or of partN.NormTree)
            OutlierBoxPartition partN = null;
            long[] ooCandsN = null;
            if (withoutHub.Count > 0) {
                var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                foreach (int i in withoutHub) nb.Add(boxes[i]);
                OutlierBoxPartition.GetTriangleDelegate getNoHubTri = (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    Index3i tv = mesh.GetTriangle(tids[withoutHub[idx]]);
                    v0 = mesh.GetVertex(tv.a); v1 = mesh.GetVertex(tv.b); v2 = mesh.GetVertex(tv.c);
                };
                if (isCancelled != null && isCancelled())
                    return new List<Index2i>[0];
                partN = OutlierBoxPartition.TryBuild(withoutHub.Count, nb, getNoHubTri);
                if (isCancelled != null && isCancelled())
                    return new List<Index2i>[0];
                align_outliers(partN, getNoHubTri);
                if (partN != null) {
                    if (isCancelled != null && isCancelled())
                        return new List<Index2i>[0];
                    ooCandsN = partN.CollectOutlierOutlierCandidates(getNoHubTri, out long ooWorkN);
                    System.Threading.Interlocked.Add(ref work, ooWorkN);
                    if (isCancelled != null && isCancelled())
                        return new List<Index2i>[0];
                    layersN = CloseLayerPairs.TryBuild(partN, nb, getNoHubTri);
                }
            }
            // (#2230 step 2) as in ExactMeshArrangement.self_pairs_hubs: without the partition, every box in a frame aligned to the triangles
            Matrix3d frame = Matrix3d.Identity;
            if (partN == null) {
                if (isCancelled != null && isCancelled())
                    return new List<Index2i>[0];
                boxes = ExactMeshAlignedBoxes.TryBuild(boxes, (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                    Index3i tv = mesh.GetTriangle(tids[idx]);
                    v0 = mesh.GetVertex(tv.a); v1 = mesh.GetVertex(tv.b); v2 = mesh.GetVertex(tv.c);
                }, out frame, alongEdges: true) ?? boxes;
                if (withoutHub.Count > 0) {
                    if (isCancelled != null && isCancelled())
                        return new List<Index2i>[0];
                    var nb = new List<AxisAlignedBox3d>(withoutHub.Count);
                    foreach (int i in withoutHub) nb.Add(boxes[i]);
                    treeN = new TriangleBoxTree(nb);
                    if (isCancelled != null && isCancelled())
                        return new List<Index2i>[0];
                    layersN = CloseLayerPairs.TryBuild(treeN, nb, (int idx, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                        Index3i tv = mesh.GetTriangle(tids[withoutHub[idx]]);
                        v0 = mesh.GetVertex(tv.a); v1 = mesh.GetVertex(tv.b); v2 = mesh.GetVertex(tv.c);
                    });
                }
            }
            var treeG = new TriangleBoxTree[nh];
            var boxG = new AxisAlignedBox3d[nh];
            for (int g = 0; g < nh; ++g) {
                if (isCancelled != null && isCancelled())
                    return new List<Index2i>[0];
                if (members[g] == null) continue;
                var gb = new List<AxisAlignedBox3d>(members[g].Count);
                var u = AxisAlignedBox3d.Empty;
                foreach (int i in members[g]) { gb.Add(boxes[i]); u.Contain(boxes[i]); }
                treeG[g] = new TriangleBoxTree(gb);
                boxG[g] = u;
            }
            // the stars: the triangles incident to the hub (also those of a smaller hub's group), their link vertices, and the candidates
            var starTris = new int[nh][];
            var starKeys = new long[nh][];
            var starAll = new bool[nh];
            gParallel.ForRangeLargestFirst(nh, h => {
                if (isCancelled != null && isCancelled()) return;
                int hv = hubVertices[h];
                var list = new List<int>();
                foreach (int tid in mesh.VtxTrianglesItr(hv)) {
                    int li = localOf[tid];
                    if (li >= 0) list.Add(li);
                }
                list.Sort();
                var a = new Vector3d[list.Count];
                var b = new Vector3d[list.Count];
                for (int k = 0; k < list.Count; ++k) {
                    Index3i t = mesh.GetTriangle(tids[list[k]]);
                    int first = -1;
                    for (int c = 0; c < 3; ++c) {
                        if (t[c] == hv) continue;
                        if (first < 0) { a[k] = mesh.GetVertex(t[c]); first = c; }
                        else b[k] = mesh.GetVertex(t[c]);
                    }
                }
                starTris[h] = list.ToArray();
                starKeys[h] = MeshStarIntersections.Candidates(mesh.GetVertex(hv), a, b, list.Count);
                starAll[h] = starKeys[h] == null;
            });
            if (isCancelled != null && isCancelled())
                return new List<Index2i>[0];
            int allPairsStars = 0;
            for (int h = 0; h < nh; ++h)
                if (starAll[h]) allPairsStars++;
            LastJoinHubs = nh; LastJoinStarsAllPairs = allPairsStars;
            // the items, in a fixed order
            var items = new List<JoinItem>();
            TriangleBoxTree selfTree = partN != null ? partN.NormTree : treeN;
            List<Index2i> tasksN = layersN != null ? layersN.Tasks : selfTree != null ? selfTree.SelfPairTasks(256) : null;
            if (tasksN != null)
                for (int k = 0; k < tasksN.Count; ++k)
                    items.Add(new JoinItem { Kind = 0, A = k });
            if (partN != null) {
                if (partN.NormTree != null) {
                    const int OutBlock = 16;
                    for (int from = 0; from < partN.OutlierIndices.Length; from += OutBlock)
                        items.Add(new JoinItem { Kind = 5, From = from, To = Math.Min(partN.OutlierIndices.Length, from + OutBlock) });
                }
                if (ooCandsN != null && ooCandsN.Length > 0) {
                    const int OoBlock = 1024;
                    for (int from = 0; from < ooCandsN.Length; from += OoBlock)
                        items.Add(new JoinItem { Kind = 6, From = from, To = Math.Min(ooCandsN.Length, from + OoBlock) });
                }
            }
            for (int g = 0; g < nh; ++g) {
                if (members[g] == null) continue;
                if (treeN != null || partN != null)
                    for (int from = 0; from < members[g].Count; from += ChunkTriangles)
                        items.Add(new JoinItem { Kind = 1, A = g, From = from, To = Math.Min(members[g].Count, from + ChunkTriangles) });
            }
            foreach (Index2i pr in touching_groups(members, boxG)) {
                int g = pr.a, g2 = pr.b;
                // (the smaller group queries the tree of the larger one)
                int q = members[g].Count <= members[g2].Count ? g : g2, t = q == g ? g2 : g;
                for (int from = 0; from < members[q].Count; from += ChunkTriangles)
                    items.Add(new JoinItem { Kind = 2, A = q, B = t, From = from, To = Math.Min(members[q].Count, from + ChunkTriangles) });
            }
            long starWork = 0;
            for (int h = 0; h < nh; ++h) {
                int d = starTris[h].Length;
                if (d < 2) continue;
                if (starAll[h]) {
                    long rowPairs = Math.Max(1, ChunkPairs / d);
                    for (long from = 0; from < d - 1; from += rowPairs)
                        items.Add(new JoinItem { Kind = 4, A = h, From = (int)from, To = (int)Math.Min(d - 1, from + rowPairs) });
                    starWork += (long)d * (d - 1) / 2;
                } else {
                    int nk = starKeys[h].Length;
                    for (int from = 0; from < nk; from += ChunkKeys)
                        items.Add(new JoinItem { Kind = 3, A = h, From = from, To = Math.Min(nk, from + ChunkKeys) });
                    starWork += nk;
                }
            }
            System.Threading.Interlocked.Add(ref work, starWork);
            var found = new List<Index2i>[items.Count];
            int cnt = count;
            long wk = 0;
            Func<int, int, int> sharedHub = (li, lj) => shared_hub(mesh.GetTriangle(tids[li]), mesh.GetTriangle(tids[lj]), hubIndex);
            gParallel.ForRangeLargestFirst(items.Count, k => {
                if (System.Threading.Volatile.Read(ref cnt) >= maxPairs || (isCancelled != null && isCancelled())) return;
                JoinItem it = items[k];
                List<Index2i> local = null;
                long w = 0;
                bool stop = false;
                Action<int, int> test = (li, lj) => {
                    int ta = Math.Min(tids[li], tids[lj]), tb = Math.Max(tids[li], tids[lj]);
                    if (decide(ta, tb)) {
                        (local ?? (local = new List<Index2i>())).Add(new Index2i(ta, tb));
                        if (maxPairs != int.MaxValue && System.Threading.Interlocked.Increment(ref cnt) >= maxPairs) stop = true;
                    }
                };
                switch (it.Kind) {
                    case 0:
                        if (partN == null) {
                            Func<int, int, bool> visit = (i, j) => {
                                if (isCancelledFast != null && (isCancelledFast() || ((w & 255) == 0 && isCancelled()))) return false;
                                ++w;
                                test(withoutHub[i], withoutHub[j]);
                                return !stop;
                            };
                            if (layersN != null) layersN.SelfPairs(tasksN[it.A], visit); else treeN.SelfPairs(tasksN[it.A], visit);
                        } else {
                            int[] normIdx = partN.NormalIndices;
                            Func<int, int, bool> visit = (ni, nj) => {
                                if (isCancelledFast != null && (isCancelledFast() || ((w & 255) == 0 && isCancelled()))) return false;
                                ++w;
                                test(withoutHub[normIdx[ni]], withoutHub[normIdx[nj]]);
                                return !stop;
                            };
                            if (layersN != null) layersN.SelfPairs(tasksN[it.A], visit); else partN.NormTree.SelfPairs(tasksN[it.A], visit);
                        }
                        break;
                    case 5: {
                        int[] normIdx = partN.NormalIndices;
                        int[] outIdx = partN.OutlierIndices;
                        AxisAlignedBox3d[] outBoxes = partN.OutlierBoxes;
                        double[] outAxes = partN.OutlierAxes;
                        for (int oi = it.From; oi < it.To && !stop; ++oi) {
                            if (isCancelled != null && isCancelled()) break;
                            int li = withoutHub[outIdx[oi]];
                            partN.NormTree.QueryAgainstAxes(outBoxes[oi], outAxes, TriangleSeparatingAxes.Stride * oi, (ni) => {
                                if (isCancelledFast != null && (isCancelledFast() || ((w & 255) == 0 && isCancelled()))) { stop = true; return false; }
                                ++w;
                                test(li, withoutHub[normIdx[ni]]);
                                return !stop;
                            });
                        }
                        break;
                    }
                    case 6: {
                        int[] outIdx = partN.OutlierIndices;
                        for (int q = it.From; q < it.To && !stop; ++q) {
                            if (isCancelledFast != null && (isCancelledFast() || (((q - it.From) & 255) == 0 && isCancelled()))) break;
                            long pr = ooCandsN[q];
                            test(withoutHub[outIdx[(int)(pr >> 32)]], withoutHub[outIdx[(int)(uint)pr]]);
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
                            for (int pos = it.From; pos < it.To && !stop; ++pos) {
                                if (isCancelledFast != null && (isCancelledFast() || (((pos - it.From) & 15) == 0 && isCancelled()))) break;
                                int li = mine[pos];
                                AxisAlignedBox3d qBox = boxes[li];
                                if (partN.NormTree != null) {
                                    hits.Clear();
                                    Index3i tv = mesh.GetTriangle(tids[li]);
                                    Vector3d v0 = mesh.GetVertex(tv.a), v1 = mesh.GetVertex(tv.b), v2 = mesh.GetVertex(tv.c);
                                    if (OutlierBoxPartition.IsSlantedThin(ref qBox, v0, v1, v2)) {
                                        if (qAxes == null) qAxes = new double[TriangleSeparatingAxes.Stride];
                                        TriangleSeparatingAxes.Compute(v0, v1, v2, qAxes, 0);
                                        partN.NormTree.QueryAgainstAxes(qBox, qAxes, 0, hits);
                                    } else {
                                        partN.NormTree.Query(qBox, hits);
                                    }
                                    w += hits.Count;
                                    int hi = 0;
                                    foreach (int hit in hits) {
                                        if (isCancelledFast != null && (isCancelledFast() || ((hi++ & 255) == 0 && isCancelled()))) { stop = true; break; }
                                        test(li, withoutHub[normIdx[hit]]);
                                        if (stop) break;
                                    }
                                }
                                if (!stop && partN.OutTree != null) {
                                    outHits.Clear();
                                    partN.QueryOutliers(qBox, rawOut, seenStamp, ref stamp, outHits);
                                    w += outHits.Count;
                                    int ohi = 0;
                                    foreach (int oi in outHits) {
                                        if (isCancelledFast != null && (isCancelledFast() || ((ohi++ & 255) == 0 && isCancelled()))) { stop = true; break; }
                                        test(li, withoutHub[outIdx[oi]]);
                                        if (stop) break;
                                    }
                                }
                            }
                            break;
                        }
                        TriangleBoxTree targetTree = it.Kind == 1 ? treeN : treeG[it.B];
                        var axes = new double[TriangleSeparatingAxes.Stride];
                        Matrix3d f = frame;
                        for (int pos = it.From; pos < it.To && !stop; ++pos) {
                            if (isCancelledFast != null && (isCancelledFast() || (((pos - it.From) & 15) == 0 && isCancelled()))) break;
                            int li = mine[pos];
                            hits.Clear();
                            // (#4050) a thin triangle of a fan runs across the face, so no frame makes its box flat, and the box alone
                            // meets all walls up to its far end: its own axes leave out those it does not come near
                            Index3i tv = mesh.GetTriangle(tids[li]);
                            ExactMeshAlignedBoxes.Query(targetTree, ref f, boxes[li], mesh.GetVertex(tv.a), mesh.GetVertex(tv.b), mesh.GetVertex(tv.c), mine.Count, pos - it.From, ref w, axes, hits);
                            int hi = 0;
                            foreach (int hit in hits) {
                                if (isCancelledFast != null && (isCancelledFast() || ((hi++ & 255) == 0 && isCancelled()))) { stop = true; break; }
                                int lj = it.Kind == 1 ? withoutHub[hit] : members[it.B][hit];
                                // (two triangles that share a hub belong to the star of the smallest hub they share)
                                if (it.Kind == 2 && sharedHub(li, lj) >= 0) continue;
                                test(li, lj);
                                if (stop) break;
                            }
                        }
                        break;
                    }
                    case 3: {
                        int[] star = starTris[it.A];
                        long[] keys = starKeys[it.A];
                        for (int q = it.From; q < it.To && !stop; ++q) {
                            if (isCancelledFast != null && (isCancelledFast() || (((q - it.From) & 255) == 0 && isCancelled()))) break;
                            int li = star[(int)(keys[q] >> 32)], lj = star[(int)(uint)keys[q]];
                            if (sharedHub(li, lj) != it.A) continue;
                            test(li, lj);
                        }
                        break;
                    }
                    default: {
                        int[] star = starTris[it.A];
                        for (int i = it.From; i < it.To && !stop; ++i) {
                            if (isCancelled != null && isCancelled()) break;
                            for (int j = i + 1; j < star.Length && !stop; ++j) {
                                if (isCancelledFast != null && (isCancelledFast() || (((j - i - 1) & 255) == 0 && isCancelled()))) { stop = true; break; }
                                if (sharedHub(star[i], star[j]) != it.A) continue;
                                test(star[i], star[j]);
                            }
                        }
                        break;
                    }
                }
                found[k] = local;
                System.Threading.Interlocked.Add(ref wk, w);
            });
            count = Math.Max(count, cnt);
            System.Threading.Interlocked.Add(ref work, wk);
            return found;
        }

        /// <summary>
        /// interior edges whose two triangles run through them in the same direction (the orientation is not
        /// consistent there; 0 for a consistently oriented mesh)
        /// </summary>
        public static int InconsistentlyOrientedEdges(DMesh3 mesh)
        {
            int n = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                if (run_the_same_way(mesh, eid, et))
                    n++;
            }
            return n;
        }

        // do both triangles et of the edge run through it in the same direction?
        static bool run_the_same_way(DMesh3 mesh, int eid, Index2i et)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            Index3i ta = mesh.GetTriangle(et.a), tb = mesh.GetTriangle(et.b);
            return (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID);
        }

        /// <summary>
        /// interior edges whose triangles fold over by more than maxAngle degrees (non-degenerate triangles). The orientation does not matter: a flat pair with one
        /// triangle turned over is no fold (InconsistentlyOrientedEdges counts it)
        /// </summary>
        public static List<int> FoldedEdges(DMesh3 mesh, double maxAngle = 175)
        {
            double cos = Math.Cos(maxAngle * MathUtil.Deg2Rad);
            var result = new List<int>();
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b < 0) continue;
                Triangle3d A = triangle(mesh, et.a), B = triangle(mesh, et.b);
                if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                double dot = mesh.GetTriNormal(et.a).Dot(mesh.GetTriNormal(et.b));
                if ((run_the_same_way(mesh, eid, et) ? -dot : dot) < cos)
                    result.Add(eid);
            }
            return result;
        }

        static Triangle3d triangle(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            return new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
        }
    }
}
