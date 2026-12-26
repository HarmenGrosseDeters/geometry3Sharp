using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        // ---- #2478 lever 2 (O3b step 2): the hub queries of the small evaluations by a persistent index ----
        //
        // An added triangle t with a corner at a hub h of this Apply queried near, which returns the whole star of h (every
        // triangle at h has h's position in its box, as t has): deg(h) neighbours per query, of which the star filter takes
        // all but a few, in every evaluation that adds a triangle at h (a collapse at the rim of a fan cap adds two). Here the
        // query lists, from structures that persist through the Apply (built at its first hub query):
        // - the rest index: the current triangles with no corner at a hub of this Apply, in a box tree built once, a tree of the
        //   changed ones and the few changed since (as near's structures; built anew when the changed pass max(1024, n / 16));
        // - the stars of the other hubs whose box (the union of their triangles' boxes, grown with every change) overlaps t's:
        //   their triangles with a box overlapping t's, all of them (the star filter takes none: it decides only pairs at h);
        // - the star of h: the triangles at h whose azimuth range comes within t's (the ranges of O3a, sorted by their start at
        //   the first query at h, when h's axis is fixed as by the star filter, a window as in batch_neighbours), the wide ones,
        //   those changed since the sort (placed by their current range; sorted anew when they pass max(64, deg / 16)) and those
        //   sharing a second corner with t, each with a box that overlaps t's (closed, as near).
        // What it leaves out of near's answer is exactly what star_apart takes; the tests are made in ascending id (the hub
        // queries are ordered, #2407), so the same tests in the same order: the same mesh. The effort counts the neighbours the
        // loop keeps (not removed, not taken by the star filter), as for the batch and for near; a query of near counts those the
        // filter takes too, as near lists them all and the count must bound that work. near's structures are synced as the query
        // would have left them (sync_near), so every other query keeps its order. The effort of the neighbours never exceeds the
        // one of the code before; the scan charge (#2478 lever B, ScanUnits) adds the hub's star size to it, and a run that reached
        // neither the budget nor, in the joint stage, 15/16 of it makes the same edits and tests. A
        // query the index cannot answer (t at two hubs, h moved by the edit or with fewer than HubDegree edges, t wide around h)
        // queries near as before
        [ThreadStatic] internal static bool NoHubIndexOnThisThread;
        bool useHubIndex = true;
        // for tests: the effort of the code before lever 2 (no hub index; every box neighbour counted, the old side's too), the
        // reference of the identity; and the logs of the exact tests ((evaluation, partner): the triangle id, or int.MinValue for
        // a pair of added triangles) and of the effort counted at the start of each evaluation
        [ThreadStatic] internal static bool LegacyEffortOnThisThread;
        bool legacyEffort;
        [ThreadStatic] internal static List<long> TestLogOnThisThread;
        [ThreadStatic] internal static List<long> EffortLogOnThisThread;
        // for tests: the builds of near's dirty tree ((evaluation, triangles in it)): the moments sync_near keeps
        [ThreadStatic] internal static List<long> DirtyTreeLogOnThisThread;
        List<long> testLog, effortLog, dirtyTreeLog;

        void log_test(int partner)
        {
            testLog?.Add(((long)evaluations << 32) | (uint)partner);
        }
        // for tests: the hub queries the index answered, those it left to near, the sorts of a star and the builds of the rest index
        internal long HubIndexQueries, HubIndexFallbacks, HubIndexSorts, HubIndexRestBuilds;
        // for tests: the triangles of a star the index visited (listed or not): the work of the star's listing, not charged
        internal long StarVisits;
        // for tests (CheckOnThisThread): the box neighbours of the new side's queries answered by the index or the batch, not
        // removed, that the star filter takes, listed or not: the effort with the filter is the one without it less these
        internal long StarTakenNeighbours;
        // for tests: the queries left to near, by reason (HubIndexReason)
        internal readonly long[] HubIndexFallbackReasons = new long[8];
        internal enum HubIndexReason { Answered, TwoHubs, MovedHub, FewEdges, Wide, TooManyHubs, OtherStar, NoStar }
        HubIndexReason lastHubIndexReason;
        int lastIndexHub;
        bool hubIndexBuilt;

        // the triangles of a star whose azimuth range is at most W wide, sorted by the start of the range (Lo, Ids: from the sort; CLo,
        // CId: those changed since, placed by their current range): a window [lo - W, hi] over the starts holds every one whose
        // range can overlap [lo, hi]
        sealed class WidthClass
        {
            public double W;
            public double[] Lo = new double[0];
            public int[] Ids = new int[0];
            public int Count;
            public readonly List<double> CLo = new List<double>();
            public readonly List<int> CId = new List<int>();
        }

        sealed class StarIndex
        {
            public int Hub;
            // class k holds the ranges with width in (W0 * 2^(k-1), W0 * 2^k] (class 0: up to W0 = the narrowest width): the wedges of
            // a class are within a factor of two in width, so few of them lie within their width of a range, whatever the distribution
            // of the widths (#2478: a star with a tight cluster of wedges and a long tail of wider ones, the cluster above or below
            // the median)
            public readonly List<WidthClass> Classes = new List<WidthClass>();
            public double Width;
            // the wide ones (rangeOk false, or wider than the last class): listed with every query
            public readonly List<int> Wide = new List<int>();
            // the triangles changed since the sort: Raw (to be placed), then by their current range in its class or in CWide;
            // COf: where each placed one is (Cls -1: in CWide)
            public readonly HashSet<int> ChangedSet = new HashSet<int>();
            public readonly List<int> Raw = new List<int>();
            public readonly HashSet<int> CWide = new HashSet<int>();
            public readonly Dictionary<int, Place> COf = new Dictionary<int, Place>();
            public AxisAlignedBox3d Box;
            public int Degree;
            // sorted (at the first query at the hub, when its axis is fixed, as the star filter fixes it); grown: Box grew since the
            // tree of the stars' boxes was built
            public bool Sorted, Grown;
        }

        struct Place
        {
            public int Cls;
            public double Lo;
        }

        // the class of a range of width w in si (created as needed), or -1: wide (not finite, or beyond the last class)
        static int width_class(StarIndex si, double w)
        {
            if (double.IsNaN(w) || double.IsInfinity(w))
                return -1;
            double wk = si.Width;
            int k = 0;
            if (!(w <= wk)) {
                if (!(wk > 0))
                    return -1;
                while (!(w <= wk)) {
                    wk *= 2;
                    if (++k > 62)
                        return -1;
                }
            }
            while (si.Classes.Count <= k)
                si.Classes.Add(new WidthClass { W = si.Classes.Count == 0 ? si.Width : si.Classes[si.Classes.Count - 1].W * 2 });
            return k;
        }

        // (as near's structures: a tree built once, a tree of the triangles changed since, and the few changed since that, scanned)
        sealed class RestIndex
        {
            public TriangleBoxTree Tree;
            public List<int> Tids;
            public readonly HashSet<int> Changed = new HashSet<int>();
            public TriangleBoxTree ChangedTree;
            public List<int> ChangedTids;
            public readonly List<int> Pending = new List<int>();
            public readonly HashSet<int> PendingSet = new HashSet<int>();
        }

        RestIndex restIndex;
        readonly Dictionary<int, StarIndex> starIndex = new Dictionary<int, StarIndex>();
        // the boxes of the stars in a tree (hubTreeIds: the hub of each), and the stars whose box grew since (scanned)
        TriangleBoxTree hubTree;
        readonly List<int> hubTreeIds = new List<int>();
        readonly List<StarIndex> grownStars = new List<StarIndex>();
        readonly List<int> hubHits = new List<int>();
        readonly List<int> indexHits = new List<int>();
        int[] indexStamp = new int[0];
        int indexStampGen;

        // the box of t at the current positions (not the proposed ones)
        AxisAlignedBox3d box_now(Index3i t)
        {
            var b = new AxisAlignedBox3d(Mesh.GetVertex(t.a));
            b.Contain(Mesh.GetVertex(t.b)); b.Contain(Mesh.GetVertex(t.c));
            return b;
        }

        // triangle tid changed (or is removed next): into the changed sets of the indexes
        void index_changed(int tid)
        {
            if (hubIndexBuilt == false)
                return;
            restIndex.Changed.Add(tid);
            if (restIndex.ChangedTree != null && restIndex.PendingSet.Add(tid))
                restIndex.Pending.Add(tid);
            if (Mesh.IsTriangle(tid) == false)
                return;
            Index3i t = Mesh.GetTriangle(tid);
            for (int c = 0; c < 3; ++c) {
                StarIndex si;
                if (starIndex.TryGetValue(t[c], out si)) {
                    if (si.Sorted) {
                        si.ChangedSet.Add(tid);
                        si.Raw.Add(tid);
                    }
                    si.Box.Contain(box_now(t));
                    if (si.Grown == false) {
                        si.Grown = true;
                        grownStars.Add(si);
                    }
                }
            }
        }

        // the indexes, at the first hub query of the Apply: the rest, and the box of every hub's star (a star is sorted by azimuth
        // at its first query only: the sort reads the hub's axis, which is fixed at its first use, as by the star filter)
        void build_hub_index()
        {
            if (hubIndexBuilt)
                return;
            for (int v = 0; v < hubAtStart.Length; ++v) {
                if (hubAtStart[v] == false || Mesh.IsVertex(v) == false)
                    continue;
                var si = new StarIndex { Hub = v, Box = AxisAlignedBox3d.Empty };
                foreach (int x in Mesh.VtxTrianglesItr(v))
                    si.Box.Contain(box_now(Mesh.GetTriangle(x)));
                starIndex[v] = si;
            }
            build_hub_tree();
            restIndex = new RestIndex();
            build_rest(restIndex);
            hubIndexBuilt = true;
        }

        void build_hub_tree()
        {
            hubTreeIds.Clear();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (KeyValuePair<int, StarIndex> e in starIndex) {
                hubTreeIds.Add(e.Key);
                boxes.Add(e.Value.Box);
                e.Value.Grown = false;
            }
            hubTree = new TriangleBoxTree(boxes);
            grownStars.Clear();
        }

        void build_rest(RestIndex r)
        {
            r.Tids = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                if (has_hub_corner(t))
                    continue;
                r.Tids.Add(tid);
                boxes.Add(box_now(t));
            }
            r.Tree = new TriangleBoxTree(boxes);
            r.Changed.Clear();
            r.ChangedTree = null;
            r.Pending.Clear();
            r.PendingSet.Clear();
            HubIndexRestBuilds++;
        }

        // the star of si.Hub in width classes (W0 = the narrowest width, so that no class holds a cluster of wedges much narrower than its
        // bound; wider by factors of two, at most 62 of them), each sorted by the start of
        // the ranges; those with no range (wide) or wider than the last class apart
        void sort_star(StarIndex si)
        {
            int h = si.Hub;
            var ids = new List<int>();
            if (Mesh.IsVertex(h))
                foreach (int x in Mesh.VtxTrianglesItr(h))
                    ids.Add(x);
            ids.Sort();
            si.Degree = ids.Count;
            si.Box = AxisAlignedBox3d.Empty;
            var widths = new List<double>();
            foreach (int x in ids) {
                Index3i u = Mesh.GetTriangle(x);
                si.Box.Contain(box_now(u));
                if (current_range(x, u, h))
                    widths.Add(rangeHi[x] - rangeLo[x]);
            }
            widths.Sort();
            si.Width = widths.Count > 0 ? widths[0] : 0;
            si.Classes.Clear();
            si.Wide.Clear();
            var cls = new int[ids.Count];
            for (int n = 0; n < ids.Count; ++n) {
                int x = ids[n];
                cls[n] = rangeOk[x] == false ? -1 : width_class(si, rangeHi[x] - rangeLo[x]);
                if (cls[n] >= 0)
                    ++si.Classes[cls[n]].Count;
                else
                    si.Wide.Add(x);
            }
            foreach (WidthClass c in si.Classes) {
                c.Lo = new double[c.Count];
                c.Ids = new int[c.Count];
                c.Count = 0;
            }
            for (int n = 0; n < ids.Count; ++n)
                if (cls[n] >= 0) {
                    WidthClass c = si.Classes[cls[n]];
                    c.Lo[c.Count] = rangeLo[ids[n]];
                    c.Ids[c.Count++] = ids[n];
                }
            foreach (WidthClass c in si.Classes)
                Array.Sort(c.Lo, c.Ids, 0, c.Count);
            si.ChangedSet.Clear();
            si.Raw.Clear();
            si.CWide.Clear(); si.COf.Clear();
            si.Sorted = true;
            HubIndexSorts++;
        }

        // the neighbours of the added triangle t (corners T) at its hub h into list, or false (the caller queries near)
        bool hub_index_neighbours(Index3i t, ref Triangle3d T, List<int> list)
        {
            if (useHubIndex == false || useStarFilter == false || useCanonicalOrder == false || hubAtStart == null)
                return false;
            int h = -1;
            for (int c = 0; c < 3; ++c)
                if (t[c] < hubAtStart.Length && hubAtStart[t[c]]) {
                    if (h >= 0)
                        return fallback(HubIndexReason.TwoHubs);
                    h = t[c];
                }
            if (h < 0)
                return false;
            if ((h == movedV && movedPos != Mesh.GetVertex(h)) || (h == movedV2 && movedPos2 != Mesh.GetVertex(h)))
                return fallback(HubIndexReason.MovedHub);
            if (Mesh.GetVtxEdgeCount(h) < gs.MeshRepairMetrics.HubDegree)
                return fallback(HubIndexReason.FewEdges);
            double lo, hi;
            if (added_range(t, ref T, h, out lo, out hi) == false)
                return fallback(HubIndexReason.Wide);
            build_hub_index();
            AxisAlignedBox3d q = box(t);
            StarIndex si;
            if (starIndex.TryGetValue(h, out si) == false)
                return fallback(HubIndexReason.NoStar);
            lastHubIndexReason = HubIndexReason.Answered;
            lastIndexHub = h;
            // (near's structures as the query of near would leave them)
            sync_near();
            HubIndexQueries++;
            list.Clear();
            if (indexStamp.Length < Mesh.MaxTriangleID)
                indexStamp = new int[Math.Max(Mesh.MaxTriangleID, 2 * indexStamp.Length)];
            if (++indexStampGen == int.MaxValue) {
                Array.Clear(indexStamp, 0, indexStamp.Length);
                indexStampGen = 1;
            }
            // the rest
            RestIndex r = restIndex;
            if (r.Changed.Count > Math.Max(1024, r.Tids.Count / 16))
                build_rest(r);
            indexHits.Clear();
            r.Tree.Query(q, indexHits);
            foreach (int k in indexHits) {
                int x = r.Tids[k];
                if (r.Changed.Contains(x) == false && Mesh.IsTriangle(x))
                    list.Add(x);
            }
            if (r.Changed.Count > 0) {
                if (r.ChangedTree == null || r.Pending.Count > 256) {
                    r.ChangedTids = new List<int>();
                    var boxes = new List<AxisAlignedBox3d>();
                    foreach (int x in r.Changed) {
                        if (Mesh.IsTriangle(x) == false)
                            continue;
                        r.ChangedTids.Add(x);
                        boxes.Add(box_now(Mesh.GetTriangle(x)));
                    }
                    r.ChangedTree = new TriangleBoxTree(boxes);
                    r.Pending.Clear();
                    r.PendingSet.Clear();
                }
                indexHits.Clear();
                r.ChangedTree.Query(q, indexHits);
                foreach (int k in indexHits) {
                    int x = r.ChangedTids[k];
                    if (r.PendingSet.Contains(x) == false && Mesh.IsTriangle(x) && has_hub_corner(Mesh.GetTriangle(x)) == false)
                        list.Add(x);
                }
                foreach (int x in r.Pending)
                    if (Mesh.IsTriangle(x)) {
                        Index3i u = Mesh.GetTriangle(x);
                        if (has_hub_corner(u) == false && closed_overlap(box_now(u), q))
                            list.Add(x);
                    }
            }
            // the stars of the other hubs whose box overlaps t's: their triangles with a box overlapping it (not at h: the star filter
            // takes none of them, they are counted, as near's would be)
            if (grownStars.Count > 64)
                build_hub_tree();
            hubHits.Clear();
            hubTree.Query(q, hubHits);
            foreach (int k in hubHits)
                other_star(starIndex[hubTreeIds[k]], h, q, list);
            foreach (StarIndex g in grownStars)
                other_star(g, h, q, list);
            // the star of h
            if (si.Sorted == false || si.ChangedSet.Count > Math.Max(64, si.Degree / 16))
                sort_star(si);
            foreach (int x in si.Wide)
                star_add(x, h, q, list);
            // (a slack far above the rounding of IntervalsOverlap's shifted ends; the decision is star_apart's)
            const double slack = 1e-9;
            // (the changed ones placed by their current range; then the wide ones and those within the window of t's range)
            place_changed(si);
            foreach (int x in si.CWide)
                star_add(x, h, q, list);
            // (per class, the starts within its width of t's range, at the three shifts)
            foreach (WidthClass c in si.Classes)
                for (int k = -1; k <= 1; ++k) {
                    double shift = k * 2 * Math.PI;
                    double from = lo - shift - c.W - slack, to = hi - shift + slack;
                    if (c.CLo.Count > 0) {
                        int a = lower_bound(c.CLo, from);
                        for (int j = a; j < c.CLo.Count && c.CLo[j] <= to; ++j)
                            star_add(c.CId[j], h, q, list);
                    }
                    if (c.Count > 0) {
                        int a = lower_bound(c.Lo, c.Count, from);
                        for (int j = a; j < c.Count && c.Lo[j] <= to; ++j)
                            star_add(c.Ids[j], h, q, list);
                    }
                }
            // (sharing a second corner with t: star_apart decides nothing for them)
            for (int c = 0; c < 3; ++c) {
                int w = t[c];
                if (w == h || Mesh.IsVertex(w) == false)
                    continue;
                foreach (int x in Mesh.VtxTrianglesItr(w))
                    star_add(x, h, q, list);
            }
            return true;
        }

        // the changed triangles of si not placed yet: out of their old place, into the new one by their current range (none if no
        // longer at the hub)
        void place_changed(StarIndex si)
        {
            int h = si.Hub;
            foreach (int x in si.Raw) {
                Place old;
                if (si.COf.TryGetValue(x, out old)) {
                    if (old.Cls < 0)
                        si.CWide.Remove(x);
                    else {
                        WidthClass oc = si.Classes[old.Cls];
                        int j = lower_bound(oc.CLo, old.Lo);
                        while (oc.CId[j] != x)
                            ++j;
                        oc.CLo.RemoveAt(j);
                        oc.CId.RemoveAt(j);
                    }
                    si.COf.Remove(x);
                }
                if (Mesh.IsTriangle(x) == false)
                    continue;
                Index3i u = Mesh.GetTriangle(x);
                if (u.a != h && u.b != h && u.c != h)
                    continue;
                int k = current_range(x, u, h) == false ? -1 : width_class(si, rangeHi[x] - rangeLo[x]);
                if (k < 0) {
                    si.CWide.Add(x);
                    si.COf[x] = new Place { Cls = -1 };
                } else {
                    WidthClass c = si.Classes[k];
                    double v = rangeLo[x];
                    int j = lower_bound(c.CLo, v);
                    while (j < c.CLo.Count && c.CLo[j] == v && c.CId[j] < x)
                        ++j;
                    c.CLo.Insert(j, v);
                    c.CId.Insert(j, x);
                    si.COf[x] = new Place { Cls = k, Lo = v };
                }
            }
            si.Raw.Clear();
        }

        static int lower_bound(List<double> a, double v)
        {
            int lo = 0, hi = a.Count;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (a[mid] < v) lo = mid + 1; else hi = mid;
            }
            return lo;
        }

        // the triangles of the star of another hub than h with a box overlapping q, once per query
        void other_star(StarIndex o, int h, AxisAlignedBox3d q, List<int> list)
        {
            if (o.Hub == h || closed_overlap(o.Box, q) == false || Mesh.IsVertex(o.Hub) == false)
                return;
            foreach (int x in Mesh.VtxTrianglesItr(o.Hub)) {
                if (indexStamp[x] == indexStampGen)
                    continue;
                Index3i u = Mesh.GetTriangle(x);
                if (u.a == h || u.b == h || u.c == h)
                    continue;    // (in h's star: listed from there)
                indexStamp[x] = indexStampGen;
                if (closed_overlap(box_now(u), q))
                    list.Add(x);
            }
        }

        // for tests: triangle tid of the mesh changed after the Apply (as an edit would mark it)
        internal void MarkChangedForTests(int tid)
        {
            mark_dirty(tid);
        }

        bool fallback(HubIndexReason why)
        {
            HubIndexFallbacks++;
            HubIndexFallbackReasons[(int)why]++;
            lastHubIndexReason = why;
            return false;
        }

        // x into list if it is a current triangle at h with a box overlapping q, once per query
        void star_add(int x, int h, AxisAlignedBox3d q, List<int> list)
        {
            StarVisits++;
            if (x < 0 || x >= indexStamp.Length || indexStamp[x] == indexStampGen || Mesh.IsTriangle(x) == false)
                return;
            Index3i u = Mesh.GetTriangle(x);
            if (u.a != h && u.b != h && u.c != h)
                return;
            indexStamp[x] = indexStampGen;
            if (closed_overlap(box_now(u), q))
                list.Add(x);
        }

        // ---- O3b step 1: the hub's star in one query per evaluation (#1630, owner 2026-12-08, option (A) of #2378 section 7) ----
        //
        // An edit that contracts a vertex onto a hub h adds about deg(h) triangles at h, and each of them used to query the box
        // tree, which returns the whole star of h (every triangle at h has h's position in its box, and so has the added triangle):
        // deg(h)^2 neighbours in one evaluation, most of the rounding of the #1630 fan caps. For the added triangles at h, the
        // evaluation now
        // - queries the structure once with the union of their boxes (near: the same state afterwards, nothing changes it within
        //   an evaluation) and splits the result into star(h) and the rest;
        // - counts, per added triangle, |star(h)| plus its hits in a tree of the rest: the count of near, by construction;
        // - lists as neighbours its hits in the rest, and the triangles of star(h) that the star filter may not take: those whose
        //   range is wide, those that share a second corner with it, and those whose range comes near its own (a window over
        //   the star's ranges sorted by their start; every one of them is then decided by star_apart as before).
        // The neighbours left out are exactly the ones star_apart takes, so the same tests are made, in ascending id (the order
        // of hub queries): the same effort, the same stop, the same mesh. The hub is the vertex of this Apply's hubs shared by the
        // most non-degenerate added triangles, at least HubDegree, at its current position, with at least HubDegree edges now (the
        // star filter's condition)
        // for tests: Apply on this thread queries every added triangle alone (the reference: the results must be the same)
        [ThreadStatic] internal static bool NoHubBatchOnThisThread;
        bool useHubBatch = true;
        // for tests: the evaluations of the last Apply that used the batch, the queries it answered, and the triangles of a star
        // it did not list (the star filter would have taken them)
        internal long HubBatchEvaluations, HubBatchQueries, HubBatchSkippedStar, HubBatchTwoHubQueries;
        int batchHub = -1;
        bool batchBuilt;
        int batchStarCount;
        readonly List<int> batchNear = new List<int>(), batchRest = new List<int>(), batchStar = new List<int>(), batchWide = new List<int>();
        readonly List<int> batchHits = new List<int>();
        TriangleBoxTree batchRestTree;
        // the star's triangles with a range not wider than batchWidth, sorted by the start of their range
        double[] batchLo = new double[0];
        int[] batchIds = new int[0];
        int batchCount;
        double batchWidth;
        int[] batchStamp = new int[0];
        int batchStampGen;

        // the hub of this evaluation's batch, or -1
        int batch_hub(Triangle3d[] tris, bool[] degen)
        {
            if (hubAtStart == null || added.Count < gs.MeshRepairMetrics.HubDegree)
                return -1;
            var count = new Dictionary<int, int>();
            int best = -1, bestCount = 0;
            for (int i = 0; i < added.Count; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                for (int c = 0; c < 3; ++c) {
                    int v = t[c], n;
                    if (v >= hubAtStart.Length || hubAtStart[v] == false)
                        continue;
                    count.TryGetValue(v, out n);
                    count[v] = ++n;
                    if (n > bestCount || (n == bestCount && v < best)) { bestCount = n; best = v; }
                }
            }
            if (bestCount < gs.MeshRepairMetrics.HubDegree)
                return -1;
            // (one point for the added triangles and the star: not moved by the edit, or moved to its own position)
            if ((best == movedV && movedPos != Mesh.GetVertex(best)) || (best == movedV2 && movedPos2 != Mesh.GetVertex(best)))
                return -1;
            if (Mesh.GetVtxEdgeCount(best) < gs.MeshRepairMetrics.HubDegree)
                return -1;
            return best;
        }

        // the neighbours of the added triangle t (at the batch hub) into list, and the count near would give
        int batch_neighbours(Index3i t, ref Triangle3d T, Triangle3d[] tris, bool[] degen, HashSet<int> removedSet, List<int> list)
        {
            int h = batchHub;
            if (batchBuilt == false)
                build_batch(tris, degen);
            HubBatchQueries++;
            list.Clear();
            batchHits.Clear();
            batchRestTree?.Query(box(t), batchHits);
            foreach (int k in batchHits)
                list.Add(batchRest[k]);
            int count = batchStarCount + batchHits.Count;
            double lo, hi;
            int listed = list.Count;
            if (added_range(t, ref T, h, out lo, out hi) == false) {
                list.AddRange(batchStar);
            } else {
                if (++batchStampGen == int.MaxValue) {
                    Array.Clear(batchStamp, 0, batchStamp.Length);
                    batchStampGen = 1;
                }
                foreach (int x in batchWide)
                    batch_add(x, list);
                // (a slack far above the rounding of IntervalsOverlap's shifted ends; the decision is star_apart's)
                const double slack = 1e-9;
                for (int k = -1; k <= 1; ++k) {
                    double shift = k * 2 * Math.PI;
                    double from = lo - shift - batchWidth - slack, to = hi - shift + slack;
                    int a = lower_bound(batchLo, batchCount, from);
                    for (int j = a; j < batchCount && batchLo[j] <= to; ++j)
                        batch_add(batchIds[j], list);
                }
                // (sharing a second corner with t: star_apart decides nothing for them)
                for (int c = 0; c < 3; ++c) {
                    int w = t[c];
                    if (w == h || Mesh.IsVertex(w) == false)
                        continue;
                    foreach (int x in Mesh.VtxTrianglesItr(w)) {
                        Index3i u = Mesh.GetTriangle(x);
                        if (u.a == h || u.b == h || u.c == h)
                            batch_add(x, list);
                    }
                }
            }
            HubBatchSkippedStar += batchStarCount - (list.Count - listed);
            if (check)
                check_batch(t, ref T, count, list, removedSet);
            return count;
        }

        // t is answered by the batch: a corner at the batch hub and no other corner at a hub of this Apply (a triangle at two hubs
        // takes the query of its own, HubBatchTwoHubQueries)
        bool batch_query(Index3i t)
        {
            int h = batchHub;
            if (t.a != h && t.b != h && t.c != h)
                return false;
            bool[] hub = hubAtStart;
            for (int c = 0; c < 3; ++c)
                if (t[c] != h && t[c] < hub.Length && hub[t[c]]) {
                    HubBatchTwoHubQueries++;
                    return false;
                }
            return true;
        }

        // for tests: the added triangles tris (corners T) of an edit that removes nothing, at the current mesh: the batch hub is
        // chosen as in improves (the hubs taken from the mesh now, or kept from the last Apply), and every batched query is
        // checked against near and the star filter (check_batch throws). Returns the number of batched queries
        internal int HubBatchCheckForTests(List<Index3i> tris, Triangle3d[] T, bool hubsFromMesh = true)
        {
            if (hubsFromMesh)
                hubAtStart = hub_vertices();
            bool saveCheck = check;
            check = true;
            useStarFilter = useCanonicalOrder = useHubBatch = true;
            if (dirty == null || tree == null)
                rebuild_tree();
            begin_edit();
            added.AddRange(tris);
            var degen = new bool[T.Length];
            for (int i = 0; i < T.Length; ++i)
                degen[i] = ExactTriangleIntersection.IsDegenerate(ref T[i]);
            batchHub = batch_hub(T, degen);
            batchBuilt = false;
            int n = 0;
            var none = new HashSet<int>();
            try {
                for (int i = 0; i < T.Length; ++i)
                    if (degen[i] == false && batchHub >= 0 && batch_query(added[i])) {
                        batch_neighbours(added[i], ref T[i], T, degen, none, scratch);
                        n++;
                    }
            } finally {
                check = saveCheck;
                batchHub = -1;
                begin_edit();
            }
            return n;
        }

        // for tests: batch_query for t with the batch hub h (the hubs of the last Apply)
        internal bool BatchQueryForTests(Index3i t, int h)
        {
            int save = batchHub;
            batchHub = h;
            try { return batch_query(t); } finally { batchHub = save; }
        }

        void batch_add(int x, List<int> list)
        {
            if (batchStamp[x] == batchStampGen)
                return;
            batchStamp[x] = batchStampGen;
            list.Add(x);
        }

        static int lower_bound(double[] a, int n, double v)
        {
            int lo = 0, hi = n;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (a[mid] < v) lo = mid + 1; else hi = mid;
            }
            return lo;
        }

        // (CheckOnThisThread) the batch gives near's count, and every neighbour it leaves out is removed or taken by star_apart
        void check_batch(Index3i t, ref Triangle3d T, int count, List<int> list, HashSet<int> removedSet)
        {
            check_listed(t, ref T, count, list, removedSet);
        }

        // for tests (CheckOnThisThread): the queries whose charge was checked against near's neighbours
        internal long ChargeChecks;

        // (CheckOnThisThread) the effort the query of the added triangle t (the i-th) was charged is exactly the number of near's
        // neighbours of t that are not removed, not tested by the pass of the old partners and not taken by star_apart (#2478)
        void check_charge(int i, Index3i t, ref Triangle3d T, long charged, HashSet<int> removedSet)
        {
            var plain = new List<int>();
            near(box(t), plain);
            int saveHub = tHub;
            tHub = -1;
            long expected = 0;
            foreach (int x in plain) {
                if (removedSet.Contains(x))
                    continue;
                if (witnessTested.Count > 0 && witnessTested.Contains(witness_key(i, x)))
                    continue;
                if (useStarFilter && star_apart(t, ref T, x, Mesh.GetTriangle(x)))
                    continue;
                ++expected;
            }
            tHub = saveHub;
            if (charged != expected)
                throw new InvalidOperationException($"MeshRoundingRepair: the query of added triangle {i} was charged {charged} neighbours, near's neighbours it keeps are {expected}");
            ChargeChecks++;
        }

        // (CheckOnThisThread) list holds near's neighbours of t except those removed or taken by star_apart, and only those; and
        // near counts count of them (count -1: not checked)
        void check_listed(Index3i t, ref Triangle3d T, int count, List<int> list, HashSet<int> removedSet)
        {
            var plain = new List<int>();
            near(box(t), plain);
            if (count >= 0 && plain.Count != count)
                throw new InvalidOperationException($"MeshRoundingRepair: the hub batch counts {count} neighbours, near {plain.Count}");
            var listed = new HashSet<int>(list);
            int saveHub = tHub;
            tHub = -1;
            foreach (int x in plain) {
                if (listed.Contains(x) || removedSet.Contains(x))
                    continue;
                StarTakenNeighbours++;
                if (star_apart(t, ref T, x, Mesh.GetTriangle(x)) == false)
                    throw new InvalidOperationException($"MeshRoundingRepair: the hub batch left out triangle {x}, which the star filter does not take");
            }
            var near_ = new HashSet<int>(plain);
            foreach (int x in list)
                if (near_.Contains(x) == false)
                    throw new InvalidOperationException($"MeshRoundingRepair: the hub batch lists triangle {x}, which is no box neighbour");
            tHub = saveHub;
        }

        // the azimuth range of the added triangle t (proposed corners T) around h, in h's basis; false where it is wide
        bool added_range(Index3i t, ref Triangle3d T, int h, out double lo, out double hi)
        {
            Vector3d hp = Mesh.GetVertex(h), qa, qb;
            KeyValuePair<Vector3d, Vector3d> basis = hub_basis(h);
            link_of(t, ref T, h, hp, out qa, out qb);
            return gs.MeshStarIntersections.WedgeInterval(qa, qb, basis.Key, basis.Value, out lo, out hi);
        }

        // the azimuth range of the current triangle x = u around h, cached per triangle (rangeLo / rangeHi); false where it is
        // wide
        bool current_range(int x, Index3i u, int h)
        {
            if (x >= rangeHub.Length) {
                int size = Math.Max(Mesh.MaxTriangleID, 2 * x + 1);
                int old = rangeHub.Length;
                Array.Resize(ref rangeHub, size); Array.Resize(ref rangeLo, size); Array.Resize(ref rangeHi, size); Array.Resize(ref rangeOk, size);
                for (int k = old; k < size; ++k) rangeHub[k] = -1;
            }
            if (rangeHub[x] != h) {
                Vector3d hp = Mesh.GetVertex(h), qa, qb;
                KeyValuePair<Vector3d, Vector3d> basis = hub_basis(h);
                Triangle3d U = new Triangle3d(Mesh.GetVertex(u.a), Mesh.GetVertex(u.b), Mesh.GetVertex(u.c));
                link_of(u, ref U, h, hp, out qa, out qb);
                double l, hi;
                rangeOk[x] = gs.MeshStarIntersections.WedgeInterval(qa, qb, basis.Key, basis.Value, out l, out hi);
                rangeLo[x] = l; rangeHi[x] = hi;
                rangeHub[x] = h;
            }
            return rangeOk[x];
        }
    }
}
