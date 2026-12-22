using System;
using System.Collections.Generic;

namespace g3
{
    // The chains of flips of MeshRoundingRepair (#2641)
    public partial class MeshRoundingRepair
    {
        // (for tests) the repair without chain_stage
        [ThreadStatic] internal static bool NoFlipChainsOnThisThread;
        /// <summary> of the edits: chains of flips made as one edit </summary>
        internal int FlipChains;
        // the most flips of one chain
        const int MaxChainFlips = 6;

        // A cap (a triangle whose corner v lies on its long edge a-b) goes by the flip of a-b. Where the triangle across, (b, a, d), is itself flat or
        // has d on the same line, the flip gives another cap: as many defects as before, so try_flip refuses it, although the flip after it would
        // clear the new cap as well. Here the flips are followed on a copy of the triangles concerned, each one an edge of a triangle that is
        // degenerate at that point, and the whole chain is one edit: accepted (improves) only if it leaves fewer defects, within the bound
        void chain_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (a repair at its effort limit is over; a budget of its own as in corner_stage)
            if (EvaluationLimitReached)
                return;
            long evaluationsBefore = maxEvaluations, pairsBefore = pairBudget;
            maxEvaluations = evaluations + 10000 + (long)MaxEvaluationsPerDefect * (bad.Count + pairs.Count);
            pairBudget = pairTests + part_pair_budget(pairs, bad) / 4;
            int before = FlipChains;
            foreach (int t in bad)
                if (Mesh.IsTriangle(t) && is_bad(t))
                    try_flip_chain(t);
            if (FlipChains > before) {
                bad = degenerate_triangles();
                pairs = intersecting_pairs();
                repair_passes(ref pairs, ref bad);
            }
            maxEvaluations = evaluationsBefore;
            pairBudget = pairsBefore;
            EvaluationLimitReached = StoppedByPairTests = false;
        }

        // the state of a chain: the ids of the mesh's triangles it replaces, the triangles in their place now, and a bound on how far the surface
        // moved in all (the sum over its flips, by the triangle inequality in both directions)
        sealed class Chain
        {
            public List<int> Out = new List<int>();
            public List<Index3i> In = new List<Index3i>();
            public double Moved;
        }

        // the chains from the degenerate triangle t, the shorter ones first
        bool try_flip_chain(int t)
        {
            var level = new List<Chain> { new Chain() };
            level[0].Out.Add(t);
            level[0].In.Add(Mesh.GetTriangle(t));
            var seen = new HashSet<string>();
            for (int flips = 1; flips <= MaxChainFlips && level.Count > 0; ++flips) {
                var next = new List<Chain>();
                foreach (Chain c in level)
                    for (int i = 0; i < c.In.Count; ++i) {
                        if (is_bad(c.In[i]) == false)
                            continue;
                        for (int k = 0; k < 3; ++k) {
                            Chain n = flipped(c, i, k);
                            if (n == null || seen.Add(name_of(n)) == false)
                                continue;
                            // (one flip is try_flip's, evaluated before)
                            if (flips > 1 && make_chain(n))
                                return true;
                            if (EvaluationLimitReached)
                                return false;
                            next.Add(n);
                        }
                    }
                level = next;
            }
            return false;
        }

        static string name_of(Chain c)
        {
            var names = new List<string>();
            foreach (Index3i q in c.In) {
                // (the smallest corner first, the orientation kept)
                Index3i o = q.a < q.b && q.a < q.c ? q : q.b < q.c ? new Index3i(q.b, q.c, q.a) : new Index3i(q.c, q.a, q.b);
                names.Add(o.a + "." + o.b + "." + o.c);
            }
            names.Sort(StringComparer.Ordinal);
            return string.Join(" ", names);
        }

        // is there an edge between a and b in the chain's state: one of its triangles, or a triangle of the mesh that it does not replace
        bool has_edge(Chain c, int a, int b)
        {
            foreach (Index3i q in c.In)
                if ((q.a == a || q.b == a || q.c == a) && (q.a == b || q.b == b || q.c == b))
                    return true;
            int e = Mesh.FindEdge(a, b);
            if (e < 0)
                return false;
            Index2i et = Mesh.GetEdgeT(e);
            return c.Out.Contains(et.a) == false || (et.b >= 0 && c.Out.Contains(et.b) == false);
        }

        // the chain with edge k of its triangle i flipped; null where that is no flip, moves the surface past the bound or leaves more degenerate
        // triangles
        Chain flipped(Chain c, int i, int k)
        {
            Index3i q = c.In[i];
            int a = q[k], b = q[(k + 1) % 3], v = q[(k + 2) % 3];
            if (has_locks && locked(a, b))
                return null;
            // the triangle across, (b, a, d)
            int j = -1, id = -1, d = -1;
            for (int m = 0; m < c.In.Count && j < 0; ++m)
                if (m != i && runs(c.In[m], b, a))
                    j = m;
            if (j >= 0)
                d = other_of(c.In[j], a, b);
            else {
                int e = Mesh.FindEdge(a, b);
                if (e < 0)
                    return null;
                Index2i et = Mesh.GetEdgeT(e);
                foreach (int t in new[] { et.a, et.b })
                    if (t >= 0 && c.Out.Contains(t) == false && runs(Mesh.GetTriangle(t), b, a))
                        id = t;
                if (id < 0)
                    return null;
                d = other_of(Mesh.GetTriangle(id), a, b);
            }
            if (d < 0 || d == v || has_edge(c, v, d))
                return null;
            Index3i across = j >= 0 ? c.In[j] : Mesh.GetTriangle(id), n0 = new Index3i(v, d, b), n1 = new Index3i(d, v, a);
            if ((is_bad(n0) ? 1 : 0) + (is_bad(n1) ? 1 : 0) > (is_bad(q) ? 1 : 0) + (is_bad(across) ? 1 : 0))
                return null;
            // (as in try_flip, bound (1): the nearest points of a-b and v-d)
            double moved = c.Moved + 2 * segments_distance(pos(a), pos(b), pos(v), pos(d));
            if (within_bound(moved, maxLength_of(v)) == false)
                return null;
            var n = new Chain { Moved = moved };
            n.Out.AddRange(c.Out);
            if (id >= 0)
                n.Out.Add(id);
            for (int m = 0; m < c.In.Count; ++m)
                if (m != i && m != j)
                    n.In.Add(c.In[m]);
            n.In.Add(n0); n.In.Add(n1);
            return n;
        }

        static int other_of(Index3i t, int a, int b)
        {
            for (int k = 0; k < 3; ++k)
                if (t[k] != a && t[k] != b)
                    return t[k];
            return -1;
        }

        // the chain as one edit
        bool make_chain(Chain c)
        {
            begin_edit();
            removed.AddRange(c.Out);
            foreach (Index3i q in c.In) {
                added.Add(q); addedFrom.Add(-1);
            }
            if (improves(0, c.Moved, true) == false)
                return false;
            List<int> tids = replace_triangles();
            if (tids == null)
                return false;
            foreach (Index3i q in c.In) {
                touched.Add(q.a); touched.Add(q.b); touched.Add(q.c);
            }
            addedIds.AddRange(tids);
            commit_drift();
            FlipChains++;
            return true;
        }
    }
}
