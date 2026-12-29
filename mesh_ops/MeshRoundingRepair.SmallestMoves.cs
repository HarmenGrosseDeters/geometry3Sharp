using System;
using System.Collections.Generic;

namespace g3
{
    // the moves of the cure for what every other stage leaves, made as small as they can be (#4491): docs/internal/design/SAFE_ROUNDING.md section 9.8
    public partial class MeshRoundingRepair
    {
        /// <summary> how often a point that MovePointsAtOpenEdges had moved went back to where it was, or nearer to it </summary>
        internal int SmallerMoves;
        /// <summary> the exact pair tests for that, on top of OpenEdgePairTests </summary>
        internal long SmallestMovePairTests;
        // for tests: the stage with the first moves it finds
        [ThreadStatic] internal static bool FirstMovesOnThisThread;

        // halvings of a move that are tried: 2^-52 of a move is below the last place of every coordinate it can change
        const int SmallestMoveHalvings = 52;
        // its own work limit, per call: the searches before it may have used up theirs
        internal long SmallestMoveMaxPairTests = 250000;

        // the vertices' positions (NaN: no vertex), to come back to
        Vector3d[] positions_now()
        {
            var at = new Vector3d[Mesh.MaxVertexID];
            for (int v = 0; v < at.Length; ++v)
                at[v] = Mesh.IsVertex(v) ? Mesh.GetVertex(v) : new Vector3d(double.NaN, double.NaN, double.NaN);
            return at;
        }

        // the search takes the first move that works, of any size within the bound. Here every group of moved points that share triangles goes back towards from, one by one if that
        // leaves no more defects, then what is left by as many halvings of the move as leave no more, all together and one by one. The same exact tests decide as in the search
        void smallest_moves(Vector3d[] from, ref List<Index2i> pairs, ref List<int> bad)
        {
            if (FirstMovesOnThisThread || stopped)
                return;
            bool points = samplePoints;
            long end = samplePairTestsEnd, before = pairTests;
            int repairs = JointSampleRepairs, sampleMoves = JointSampleMoves, moves = Moves;
            samplePoints = true;
            samplePairTestsEnd = pairTests + SmallestMoveMaxPairTests;
            try {
                List<List<int>> groups = moved_groups(from);
                if (groups.Count == 0)
                    return;
                sampleOpenParts = null;
                sample_find_contacts();
                // (most points can go back alone, which costs little: they leave few for the rest)
                foreach (List<int> g in groups) {
                    if (g.Count > 1) {
                        foreach (int v in g)
                            smaller_move(new List<int>() { v }, from, true);
                        smaller_move(g, from, false);
                    }
                    foreach (int v in g)
                        smaller_move(new List<int>() { v }, from, false);
                }
                // (no more than before, but not always the same ones)
                if (pairs.Count > 0) pairs = intersecting_pairs();
                if (bad.Count > 0) bad = degenerate_triangles();
            } finally {
                sample_clear();
                sampleContacts.Clear();
                sampleCrossedNow.Clear();
                sampleSeen.Clear();
                samplePoints = points;
                samplePairTestsEnd = end;
                JointSampleRepairs = repairs; JointSampleMoves = sampleMoves; Moves = moves;
                SmallestMovePairTests += pairTests - before;
                pairBudget += pairTests - before;
            }
        }

        // the points (their smallest vertex) that are not where they were, in groups that share triangles, in id order
        List<List<int>> moved_groups(Vector3d[] from)
        {
            var group = new Dictionary<int, int>();
            var groups = new List<List<int>>();
            for (int v = 0; v < from.Length; ++v) {
                if (is_moved(v, from) == false)
                    continue;
                sample_copies(v, sampleCopies);
                // (copies that were at different places do not go back together)
                if (sampleCopies[0] == v && sampleCopies.TrueForAll(u => u < from.Length && from[u] == from[v]))
                    group[v] = -1;
            }
            var points = new List<int>(group.Keys);
            points.Sort();
            foreach (int start in points) {
                if (group[start] >= 0)
                    continue;
                var g = new List<int>() { start };
                group[start] = groups.Count;
                for (int i = 0; i < g.Count; ++i) {
                    sample_copies(g[i], sampleCopies);
                    foreach (int u in sampleCopies.ToArray())
                        foreach (int n in Mesh.VtxVerticesItr(u)) {
                            sample_copies(n, sampleCopies);
                            int at;
                            if (group.TryGetValue(sampleCopies[0], out at) && at < 0) {
                                group[sampleCopies[0]] = groups.Count;
                                g.Add(sampleCopies[0]);
                            }
                        }
                }
                g.Sort();
                groups.Add(g);
            }
            return groups;
        }

        bool is_moved(int v, Vector3d[] from) { return Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) > 0 && from[v].IsFinite && from[v] != Mesh.GetVertex(v); }

        void smaller_move(List<int> points, Vector3d[] from, bool onlyBack)
        {
            points = points.FindAll(v => is_moved(v, from));
            if (points.Count == 0)
                return;
            sync_near();
            // (as it is now: no kind of defect may grow)
            smaller_proposal(points, from, 0);
            int uncrossed;
            if (sample_valid(int.MaxValue) == false || sample_crossings(int.MaxValue) == false)
                return;
            int bad = sampleBad, cross = sampleCross.Count, good = 0, fails = SmallestMoveHalvings + 1;
            bool allowed(int halvings)
            {
                smaller_proposal(points, from, halvings);
                return sample_valid(bad) && sample_uncrosses(out uncrossed) && sample_crossings(cross) && moves_to_wrong_side(sampleAt, sampleTris) == false;
            }
            if (allowed(-1)) {
                good = -1;
            } else if (onlyBack == false) {
                while (fails - good > 1) {
                    int k = (good + fails) / 2;
                    if (allowed(k)) good = k; else fails = k;
                }
            }
            if (good == 0) {
                sample_clear();
                return;
            }
            smaller_proposal(points, from, good);
            // (the contact edges are known by the places of their ends)
            bool atContact = false;
            foreach (int t in sampleTris)
                atContact |= sampleContacts.ContainsKey(t);
            sample_commit();
            if (atContact)
                sample_find_contacts();
            SmallerMoves += points.Count;
        }

        // each point where it was, plus its move halved so often (-1: where it was)
        void smaller_proposal(List<int> points, Vector3d[] from, int halvings)
        {
            sample_clear();
            foreach (int v in points) {
                Vector3d p = from[v];
                if (halvings == 0)
                    p = Mesh.GetVertex(v);
                else if (halvings > 0)
                    p += (Mesh.GetVertex(v) - p) / (1L << halvings);
                sample_copies(v, sampleCopies);
                foreach (int u in sampleCopies) {
                    sampleOrder.Add(u);
                    sampleUnit[u] = v;
                    sampleAt[u] = p;
                    foreach (int t in Mesh.VtxTrianglesItr(u))
                        sampleTris.Add(t);
                }
            }
        }
    }
}
