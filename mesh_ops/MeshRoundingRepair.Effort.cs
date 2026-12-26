// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// Rounding repair: the effort budget and the drift bound
namespace g3
{
    public partial class MeshRoundingRepair
    {
        long evaluations, maxEvaluations;
        // the box neighbours the evaluations are charged for (#2478 lever 2): per query of an added triangle, those the edit does not
        // remove and the star filter does not take (the box-tree path also counts the taken ones); the old side counts none
        long enumeratedNeighbours;
        // the effort counted against the budget (#2380, owner 2026-12-07: option (b2), see the design note in PR #2378): the
        // exact pair tests the evaluations made (ExactPairTests, without the tests of CheckOnThisThread) plus the box neighbours
        // they enumerated divided by NeighbourWeight. Before #2380 every enumerated neighbour counted as one pair test; most are
        // not tested since the partner lists and the star filters (O2, O3a, O3c), and the fan caps of #1630 reached the budget
        // with work that was not done. The enumeration still counts, at 1/16, so that its time stays bounded
        long pairTests { get { return ExactPairTests + enumeratedNeighbours / NeighbourWeight + scanUnits / scan_weight(); } }
        internal const long NeighbourWeight = 16;
        // the scan charge (#2478 lever B, owner 2026-12-09): a hub query answered by the hub index or the batch lists the star of
        // its hub by a structure whose work the neighbours it keeps do not show (a search of the sorted azimuth ranges, the wide and
        // the changed wedges). It is charged by a quantity of the mesh, not of the structure: the vertex-star size of the hub
        // (Mesh.GetVtxEdgeCount, the triangles at it before the edit), once per added triangle the query answers, in units
        // that count 1 / ScanWeight pair tests each. So the charge is the same for every way of listing the star (the index, the
        // batch, a different tree or sort), and a change of the structure moves the time, not the stop
        internal const long ScanWeight = 1024;
        // for tests: a weight in place of ScanWeight on this thread (0: ScanWeight)
        [ThreadStatic] internal static long ScanWeightOnThisThread;
        static long scan_weight() { return ScanWeightOnThisThread > 0 ? ScanWeightOnThisThread : ScanWeight; }
        long scanUnits;
        internal long ScanUnits { get { return scanUnits; } }
        // (diagnostics of the effort limit, RC4a of docs/research/BOOLEAN_TRIAGE_2026-11.md: the evaluations and the effort of
        // the last Apply, the evaluation cap, and which of the two limits stopped the repair)
        internal long Evaluations { get { return evaluations; } }

        void reset_effort()
        {
            FarPairs = 0;
            ExactPairTests = ExactPairTestsOld = ExactPairTestsAdded = 0;
            CountRejections = CountRejectionTests = CountRejectionFewestTests = 0;
            WitnessTests = WitnessHits = WitnessExits = TieExits = 0;
            BlockerTests = BlockerHits = 0;
            blockers.Clear();
            refusedInARow = blockedEnough = 0;
            useBlockers = NoBlockersOnThisThread == false && legacyEffort == false;
            Array.Clear(CountRejectionRatios, 0, CountRejectionRatios.Length);
            enumeratedNeighbours = 0;
            scanUnits = 0;
        }

        // #2763: the budget of the defects at the start, per part (PairTestsMaxParts): the defects grouped by connected component, the sum of
        // pair_budget over the (at most PairTestsMaxParts) groups that add most, at most MaxPairTests times PairTestsMaxGrowth. One group: pair_budget of all
        long part_pair_budget(List<Index2i> pairs, List<int> bad)
        {
            long all = pairs.Count + bad.Count + InitialFalseContacts;
            long whole = pair_budget(MaxPairTests, PairTestsDefectScale, PairTestsMaxGrowth, all);
            if (PairTestsMaxParts <= 1 || all == 0 || MaxPairTests <= 0)
                return whole;
            int n = Mesh.MaxTriangleID;
            var comp = new int[n];
            for (int i0 = 0; i0 < n; ++i0)
                comp[i0] = -1;
            int nc = 0;
            foreach (List<int> c in connected_components(Mesh)) {
                foreach (int t in c)
                    comp[t] = nc;
                ++nc;
            }
            if (nc <= 1)
                return whole;
            var parent = new int[nc];
            for (int i = 0; i < nc; ++i)
                parent[i] = i;
            int find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            // (the smaller root wins: the group is named by its smallest component)
            void join(int a, int b) { a = find(a); b = find(b); if (a < b) parent[b] = a; else if (b < a) parent[a] = b; }
            int of_tri(int t) { return t >= 0 && t < n ? comp[t] : -1; }
            foreach (Index2i pr in pairs) {
                int a = of_tri(pr.a), b = of_tri(pr.b);
                if (a >= 0 && b >= 0)
                    join(a, b);
            }
            // (a false contact does not join parts: the sheets it touches are separate work, each with its own defects; it is a defect of every part it touches. Joining them lost 2 of 87 prism pairs, #2763)
            List<List<int>> contactComps = null;
            if (InitialFalseContacts > 0 && atPosition != null) {
                contactComps = new List<List<int>>();
                foreach (List<int> g in false_contacts()) {
                    var cs = new List<int>();
                    foreach (int v in g) {
                        foreach (int tt in Mesh.VtxTrianglesItr(v)) {
                            int a = of_tri(tt);
                            if (a >= 0 && cs.Contains(a) == false)
                                cs.Add(a);
                        }
                    }
                    if (cs.Count > 0)
                        contactComps.Add(cs);
                }
            }
            var counts = new long[nc];
            foreach (Index2i pr in pairs) {
                int a = of_tri(pr.a);
                if (a >= 0) ++counts[find(a)];
            }
            foreach (int t in bad) {
                int a = of_tri(t);
                if (a >= 0) ++counts[find(a)];
            }
            // (a contact is a defect of every part it touches: which vertex lists first does not matter)
            if (contactComps != null) {
                foreach (List<int> cs in contactComps) {
                    var seen = new List<int>();
                    foreach (int a in cs) {
                        int r = find(a);
                        if (seen.Contains(r) == false) {
                            seen.Add(r);
                            ++counts[r];
                        }
                    }
                }
            }
            var tris = new long[nc];
            for (int t = 0; t < n; ++t)
                if (comp[t] >= 0) ++tris[find(comp[t])];
            var roots = new List<int>();
            for (int i = 0; i < nc; ++i)
                if (counts[i] > 0)
                    roots.Add(i);
            if (roots.Count <= 1)
                return whole;
            // (a group with few triangles adds only its share: debris far from the real defects must not raise the budget; the groups are ranked by what
            // they add, so the cap takes the largest contributions and the sum does not depend on how the parts are numbered)
            var add = new double[nc];
            foreach (int r in roots) {
                double share = PairTestsPartTriangles > 0 ? Math.Min(1.0, tris[r] / PairTestsPartTriangles) : 1.0;
                add[r] = (double)pair_budget(MaxPairTests, PairTestsDefectScale, PairTestsMaxGrowth, counts[r]) * share;
            }
            roots.Sort((x, y) => add[y] != add[x] ? add[y].CompareTo(add[x]) : x.CompareTo(y));
            decimal sum = 0;
            for (int i = 0; i < roots.Count && i < PairTestsMaxParts; ++i)
                sum += (decimal)add[roots[i]];
            // (never below the budget of all defects in one, and never above the most one group can reach, as pair_budget grows it: MaxPairTests times
            // PairTestsMaxGrowth, or MaxPairTests where the growth is off (scale or growth not usable). The most that a repair that cannot finish
            // spends in all stays as before, #2763)
            double mult = PairTestsDefectScale > 0 && PairTestsDefectScale < 9.2e18 && PairTestsMaxGrowth > 1 ? PairTestsMaxGrowth : 1.0;
            double reach = (double)MaxPairTests * mult;
            decimal ceiling = reach >= 7e28 || double.IsNaN(reach) ? 7e28m : (decimal)reach;
            sum = Math.Min(sum, ceiling);
            return (long)Math.Min(Math.Max(sum, whole), long.MaxValue);
        }

        // MaxPairTests times min(max(1, defects / scale), maxGrowth), at most long.MaxValue; MaxPairTests where scale is not
        // positive or maxGrowth not above 1
        internal static long pair_budget(long maxPairTests, double scale, double maxGrowth, long defects)
        {
            if (!(scale > 0) || !(maxGrowth > 1) || defects <= scale || maxPairTests <= 0)
                return maxPairTests;
            double b = maxPairTests * Math.Min(defects / scale, maxGrowth);
            return b >= long.MaxValue ? long.MaxValue : Math.Max(maxPairTests, (long)b);
        }
        internal long MaxEvaluations { get { return maxEvaluations; } }
        internal long PairTests { get { return pairTests; } }
        internal long EnumeratedNeighbours { get { return enumeratedNeighbours; } }
        internal bool StoppedByPairTests;
        // editDrift = drift; false (and the smallest rejected drift updated) if it is beyond the bound or not a number
        bool within_bound(double drift, double bound)
        {
            editDrift = drift;
            if (!(drift <= bound)) {
                if (drift < SmallestRejectedDrift)
                    SmallestRejectedDrift = drift;
                return false;
            }
            return true;
        }

        // the bound of triangle t with its corners at the given positions
        double triangle_bound(int t, Vector3d p0, Vector3d p1, Vector3d p2)
        {
            double far = Math.Max(p0.Distance(refAnchor[3 * t]), Math.Max(p1.Distance(refAnchor[3 * t + 1]), p2.Distance(refAnchor[3 * t + 2])));
            return refCarry[t] + far;
        }

        // the bound of a ghost with v (and gone, a vertex vanishing into v, or -1) at p
        double ghost_bound(Ghost g, int v, int gone, Vector3d p)
        {
            // (the second moved vertex of a joint move at its proposed position as well: movedV2 is -1 for every other edit)
            Vector3d p0 = (g.at.a == v || g.at.a == gone) ? p : (g.at.a == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.a);
            Vector3d p1 = (g.at.b == v || g.at.b == gone) ? p : (g.at.b == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.b);
            Vector3d p2 = (g.at.c == v || g.at.c == gone) ? p : (g.at.c == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.c);
            return g.carry + Math.Max(p0.Distance(g.a0), Math.Max(p1.Distance(g.a1), p2.Distance(g.a2)));
        }

        // the largest bound of the ghosts at u with v (and gone) at p; 0 without ghosts
        double ghosts_bound(int u, int v, int gone, Vector3d p)
        {
            double most = 0;
            List<Ghost> list;
            if (u >= 0 && ghostsAt.TryGetValue(u, out list))
                foreach (Ghost g in list)
                    if (g.lost == false)
                        most = Math.Max(most, ghost_bound(g, v, gone, p));
            return most;
        }

        // the drift of the proposed edit (removed, added; movedV, movedPos, vanishing), see the class comment. A
        // displacement edit (a vertex is moved: try_move, try_collapse): the largest bound of the triangles that keep
        // their reference (each added triangle is the removed one it comes from, corner for corner), of the triangles
        // that collapse (they become ghosts) and of the ghosts at the moved and the vanishing vertex, all at the new
        // position. Any other edit: the largest bound of the removed triangles and of the ghosts it loses (those on a
        // vertex or an edge that is none of the mesh afterwards), plus the edit's own bound, step
        double proposed_drift(double step)
        {
            editGhosts.Clear(); editLost.Clear();
            editMoves = movedV >= 0;
            editKept = movedV; editGone = vanishing; editKept2 = movedV2;
            editKeptMoved = editMoves && movedPos != Mesh.GetVertex(movedV);
            double most = 0;
            if (editMoves) {
                editKeptRef.Clear();
                for (int i = 0; i < removed.Count; ++i)
                    editKeptRef.Add(false);
                for (int i = 0; i < added.Count; ++i) {
                    Index3i tv = added[i];
                    editKeptRef[addedFrom[i]] = true;
                    most = Math.Max(most, triangle_bound(removed[addedFrom[i]], pos(tv.a), pos(tv.b), pos(tv.c)));
                }
                for (int i = 0; i < removed.Count; ++i) {
                    if (editKeptRef[i])
                        continue;
                    int t = removed[i];
                    Index3i tv = Mesh.GetTriangle(t);
                    var g = new Ghost {
                        at = new Index3i(tv.a == vanishing ? movedV : tv.a, tv.b == vanishing ? movedV : tv.b, tv.c == vanishing ? movedV : tv.c),
                        a0 = refAnchor[3 * t], a1 = refAnchor[3 * t + 1], a2 = refAnchor[3 * t + 2], carry = refCarry[t] };
                    editGhosts.Add(g);
                    most = Math.Max(most, ghost_bound(g, movedV, -1, movedPos));
                }
                most = Math.Max(most, Math.Max(ghosts_bound(movedV, movedV, vanishing, movedPos), ghosts_bound(vanishing, movedV, vanishing, movedPos)));
                // (a joint move: the ghosts at the second vertex as well)
                if (movedV2 >= 0)
                    most = Math.Max(most, ghosts_bound(movedV2, movedV, vanishing, movedPos));
                // (a step that is not a number, eg from a position that is not finite, rejects the edit)
                return (step >= 0) ? most : double.NaN;
            }
            editRemovedSet.Clear(); editCorners.Clear();
            foreach (int t in removed) {
                Index3i tv = Mesh.GetTriangle(t);
                editRemovedSet.Add(t);
                editCorners.Add(tv.a); editCorners.Add(tv.b); editCorners.Add(tv.c);
                most = Math.Max(most, triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));
            }
            foreach (int v in editCorners) {
                List<Ghost> list;
                if (ghostsAt.TryGetValue(v, out list) == false)
                    continue;
                foreach (Ghost g in list) {
                    if (g.lost || editLost.Contains(g) || stays(g, editRemovedSet))
                        continue;
                    editLost.Add(g);
                    most = Math.Max(most, ghost_bound(g, -1, -1, Vector3d.Zero));
                }
            }
            return most + step;
        }

        // is the vertex or edge that ghost g lies on still one of the mesh after the proposed edit: its vertices in an
        // added triangle or in a triangle that is not removed, and for an edge both in one such triangle
        bool stays(Ghost g, HashSet<int> removedSet)
        {
            int u = g.at.a, v = (g.at.b != u) ? g.at.b : g.at.c;
            if (v == u)
                return vertex_stays(u, removedSet);
            foreach (Index3i tv in added)
                if ((tv.a == u || tv.b == u || tv.c == u) && (tv.a == v || tv.b == v || tv.c == v))
                    return true;
            int eid = Mesh.FindEdge(u, v);
            if (eid < 0)
                return false;
            Index2i et = Mesh.GetEdgeT(eid);
            return removedSet.Contains(et.a) == false || (et.b != DMesh3.InvalidID && removedSet.Contains(et.b) == false);
        }

        bool vertex_stays(int u, HashSet<int> removedSet)
        {
            foreach (Index3i tv in added)
                if (tv.a == u || tv.b == u || tv.c == u)
                    return true;
            foreach (int t in Mesh.VtxTrianglesItr(u))
                if (removedSet.Contains(t) == false)
                    return true;
            return false;
        }
    }
}
