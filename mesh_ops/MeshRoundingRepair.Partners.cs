// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// Rounding repair: hub vertices, partner lists of intersecting triangles and the edit's work lists
namespace g3
{
    public partial class MeshRoundingRepair
    {
        // The order of the new side's tests (#1630, owner 2026-12-08, option (A) of #2378 section 7): an added triangle with a
        // corner at a hub of this Apply (a vertex with at least MeshRepairMetrics.HubDegree edges when Apply starts) tests its
        // box neighbours in ascending triangle id, not in the order of the box tree. The decision of improves reads only the
        // count of intersections, so it does not depend on the order; the number of exact tests made before the early exit
        // of a rejected evaluation does, and since #2380 (b2) those tests are part of the effort. With a fixed order the
        // effort no longer depends on how the neighbours are found, so that a faster search of a hub's star (O3b) can give
        // the same count, the same stop and the same mesh
        bool[] hubAtStart;
        // for tests: the queries of the last Apply whose neighbours were put in ascending id
        internal long CanonicalOrderQueries;
        long hubQueries;
        // for tests: Apply on this thread keeps the order of the box tree (the order before the canonical order)
        [ThreadStatic] internal static bool NoCanonicalOrderOnThisThread;
        // for tests: Apply on this thread reverses the neighbours of a query with a hub corner before they are ordered (a
        // different order from the search: the canonical order must give the same effort and the same result)
        [ThreadStatic] internal static bool ReverseHubQueriesOnThisThread;
        // for tests: where set, every exact test of a query with a hub corner appends (the query's number in the Apply, the
        // neighbour's id), in the order the tests are made
        [ThreadStatic] internal static List<Index2i> HubQueryTestsOnThisThread;
        // for tests: where set, every ordered query appends its added triangle's corners
        [ThreadStatic] internal static List<Index3i> OrderedQueriesOnThisThread;

        // for tests: the hubs of the canonical order on this thread are the vertices with at least this many edges (0: HubDegree);
        // the star filter and the added pairs keep HubDegree
        [ThreadStatic] internal static int OrderHubDegreeOnThisThread;

        // the vertices with at least HubDegree edges, or null if there is none
        bool[] hub_vertices()
        {
            bool[] hub = null;
            int n = Mesh.MaxVertexID;
            int degree = OrderHubDegreeOnThisThread > 0 ? OrderHubDegreeOnThisThread : gs.MeshRepairMetrics.HubDegree;
            for (int v = 0; v < n; ++v)
                if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) >= degree) {
                    if (hub == null)
                        hub = new bool[n];
                    hub[v] = true;
                }
            return hub;
        }

        // for tests: v is a hub of the last Apply
        internal bool IsHubOfThisApplyForTests(int v) { return hubAtStart != null && v >= 0 && v < hubAtStart.Length && hubAtStart[v]; }

        // a corner of t is a hub of this Apply (the edits add no vertices: every id is below the length, checked anyway)
        bool has_hub_corner(Index3i t)
        {
            bool[] hub = hubAtStart;
            return hub != null && ((t.a < hub.Length && hub[t.a]) || (t.b < hub.Length && hub[t.b]) || (t.c < hub.Length && hub[t.c]));
        }

        void begin_edit()
        {
            snapshot_before_edit();
            removed.Clear(); added.Clear(); addedFrom.Clear(); addedIds.Clear();
            movedV = movedV2 = -1;
            vanishing = -1;
        }
        int cacheOldI;
        long meshEdits;
        bool recordPending;
        long recordAt;
        // for tests: improves reads no partner lists on this thread (the old loop, as before; the reference of the cross-check)
        [ThreadStatic] internal static bool NoPartnerListsOnThisThread;
        // for tests: the evaluations whose old side came from the partner lists, and those the old loop computed, in the last Apply
        internal long PartnerOldSides, LoopOldSides;
        // for tests: the accepted edits whose old side was the cached one of the evaluation before (the same removed
        // triangles, the mesh unchanged: that evaluation was rejected), in the last Apply
        internal long CachedAccepts;
        bool lastEvalCached;

        void add_partner(int a, int b)
        {
            List<int> list;
            if (partners.TryGetValue(a, out list) == false)
                partners[a] = list = new List<int>();
            list.Add(b);
        }

        // the partner lists of the current mesh from its intersecting pairs (with CheckOnThisThread: the maintained lists
        // must be these, where they were known)
        void set_partners(List<Index2i> pairs)
        {
            if (usePartners == false)
                return;
            if (check && partnersAt == meshEdits) {
                long n = 0;
                foreach (var kv in partners)
                    n += kv.Value.Count;
                bool same = n == 2L * pairs.Count;
                foreach (Index2i p in pairs) {
                    List<int> l;
                    if (same && (partners.TryGetValue(p.a, out l) == false || l.Contains(p.b) == false))
                        same = false;
                }
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: the maintained partner lists differ from a pair search");
            }
            partners.Clear();
            foreach (Index2i p in pairs) {
                add_partner(p.a, p.b);
                add_partner(p.b, p.a);
            }
            partnersAt = meshEdits;
        }

        // the id of the current triangle t (its corners in this cyclic order), or -1; found from its edge whose smaller
        // vertex id has the fewest edges (not through a hub's edge list)
        int find_triangle(Index3i t)
        {
            int best = -1, bestCount = int.MaxValue;
            for (int k = 0; k < 3; ++k) {
                int u = t[k], w = t[(k + 1) % 3];
                int c = Mesh.IsVertex(Math.Min(u, w)) ? Mesh.GetVtxEdgeCount(Math.Min(u, w)) : int.MaxValue;
                if (c < bestCount) { bestCount = c; best = k; }
            }
            if (best < 0)
                return -1;
            int eid = Mesh.FindEdge(t[best], t[(best + 1) % 3]);
            if (eid < 0)
                return -1;
            Index2i et = Mesh.GetEdgeT(eid);
            for (int k = 0; k < 2; ++k) {
                int tid = k == 0 ? et.a : et.b;
                if (tid < 0 || Mesh.IsTriangle(tid) == false)
                    continue;
                Index3i x = Mesh.GetTriangle(tid);
                if (x == t || x == new Index3i(t.b, t.c, t.a) || x == new Index3i(t.c, t.a, t.b))
                    return tid;
            }
            return -1;
        }

        // the edit improves accepted was applied (commit_drift): the removed triangles leave the lists, the added ones come in
        // with the pairs the new loop found. Without that record (the Script, or lists unknown when it was evaluated) or with
        // an added triangle not found, the lists are unknown from here on
        void commit_partners()
        {
            if (partnersAt < 0)
                return;
            if (recordPending == false || recordAt != partnersAt) {
                partnersAt = -1;
                recordPending = false;
                return;
            }
            recordPending = false;
            var ids = new int[added.Count];
            for (int i = 0; i < added.Count; ++i) {
                ids[i] = find_triangle(added[i]);
                if (ids[i] < 0) {
                    partnersAt = -1;
                    return;
                }
            }
            foreach (int r in removed) {
                List<int> list;
                if (partners.TryGetValue(r, out list) == false)
                    continue;
                foreach (int x in list) {
                    List<int> other;
                    if (x != r && partners.TryGetValue(x, out other))
                        other.Remove(r);
                }
                partners.Remove(r);
            }
            foreach (Index2i p in recordPairs) {
                int a = ids[p.a], b = p.b >= 0 ? p.b : ids[~p.b];
                add_partner(a, b);
                add_partner(b, a);
            }
            partnersAt = meshEdits;
        }
    }
}
