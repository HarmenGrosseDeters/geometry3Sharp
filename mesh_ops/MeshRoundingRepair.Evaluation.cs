// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// Rounding repair: judging an edit (pair tests, witnesses, improves) and committing it
namespace g3
{
    public partial class MeshRoundingRepair
    {
        // The added triangles' pairs among themselves (#1630, O3c): an edit that contracts a vertex onto a hub adds the hub's
        // whole star, and every pair of it was tested (O(k^2) exact tests in one evaluation). Where at least
        // MeshRepairMetrics.HubDegree non-degenerate added triangles share a vertex h, the pairs among them are the candidates of
        // the star test (MeshStarIntersections.Candidates, #2230: no false negative; their proposed positions, which share
        // one position of h); a pair that is not a candidate shares exactly the id h (a second shared vertex puts its direction
        // into both ranges) and does not meet beyond it, which is the answer of the pair test. Candidates may answer "all
        // pairs" (null): then every pair is tested. The other pairs are tested as before. The order of the tests changes, not
        // the count of intersections: the decision is the same. The tests made are charged (count_added_test, #2380 (b2)),
        // so the filter lowers the effort
        bool[] addedStar;
        int[] addedCandStart, addedCandList;
        // for tests: the pairs of added triangles that the star test took from the pair test in the last Apply
        internal long StarSkippedAddedPairs;
        // for tests: the added triangles' pairs are all tested on this thread (the reference of the filter)
        [ThreadStatic] internal static bool NoAddedStarOnThisThread;

        // the intersecting pairs of the added triangle i with the added triangles after it, counted into newI (and recorded for the
        // partner lists); false as soon as newI passes limit. A pair of two triangles of the star of addedHub is tested only if
        // it is a candidate of the star test (added_star_pairs); every other pair is tested
        bool added_pairs(int i, Triangle3d[] tris, bool[] degen, ref int newI, int limit)
        {
            Index3i t = added[i];
            bool starI = addedStar != null && addedStar[i];
            for (int j = i + 1; j < added.Count; ++j)
                if (degen[j] == false && (starI == false || addedStar[j] == false) && count_added_test() && intersects(t, ref tris[i], added[j], ref tris[j])) {
                    if (++newI > limit) { keep_blockers(i, ~j); return false; }
                    if (recording) recordPairs.Add(new Index2i(i, ~j));
                }
            if (starI)
                for (int k = addedCandStart[i]; k < addedCandStart[i + 1]; ++k) {
                    int j = addedCandList[k];
                    if (count_added_test() && intersects(t, ref tris[i], added[j], ref tris[j])) {
                        if (++newI > limit) { keep_blockers(i, ~j); return false; }
                        if (recording) recordPairs.Add(new Index2i(i, ~j));
                    }
                }
            return true;
        }

        // for tests: the intersecting pairs among the triangles tris (corners T), as the new loop of improves counts them (the
        // star filter of added_star_pairs included), and the same by testing every pair; ok is false where the count passed
        // limit (the early exit of improves, which then stops counting)
        internal int AddedPairIntersectionsForTests(List<Index3i> tris, Triangle3d[] T, out int everyPair, out bool ok, int limit = int.MaxValue)
        {
            begin_edit();
            added.AddRange(tris);
            var degen = new bool[T.Length];
            for (int i = 0; i < T.Length; ++i)
                degen[i] = ExactTriangleIntersection.IsDegenerate(ref T[i]);
            added_star_pairs(T, degen);
            int n = 0;
            ok = true;
            for (int i = 0; i < T.Length && ok; ++i)
                if (degen[i] == false)
                    ok = added_pairs(i, T, degen, ref n, limit);
            everyPair = 0;
            for (int i = 0; i < T.Length; ++i)
                for (int j = i + 1; j < T.Length; ++j)
                    if (degen[i] == false && degen[j] == false && intersects(tris[i], ref T[i], tris[j], ref T[j]))
                        everyPair++;
            recordPairs.Clear();
            addedStar = null;
            begin_edit();
            return n;
        }

        // (counts one exact test of two added triangles; true)
        bool count_added_test()
        {
            ExactPairTests++; ExactPairTestsAdded++;
            log_test(int.MinValue);
            return true;
        }

        void added_star_pairs(Triangle3d[] tris, bool[] degen)
        {
            addedStar = null;
            addedHub = -1;
            int k = added.Count;
            if (useAddedStar == false || k < gs.MeshRepairMetrics.HubDegree)
                return;
            // the vertex shared by the most non-degenerate added triangles (the smaller id on a tie)
            var count = new Dictionary<int, int>();
            int best = -1, bestCount = 0;
            for (int i = 0; i < k; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                for (int c = 0; c < 3; ++c) {
                    int v = t[c], n;
                    count.TryGetValue(v, out n);
                    count[v] = ++n;
                    if (n > bestCount || (n == bestCount && v < best)) { bestCount = n; best = v; }
                }
            }
            if (bestCount < gs.MeshRepairMetrics.HubDegree)
                return;
            // the star's triangles in the order of added, their link vertices at their proposed positions, and the hub's
            var local = new int[bestCount];
            var a = new Vector3d[bestCount];
            var b = new Vector3d[bestCount];
            Vector3d hp = Vector3d.Zero;
            int m = 0;
            for (int i = 0; i < k; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                int c = t.a == best ? 0 : t.b == best ? 1 : t.c == best ? 2 : -1;
                if (c < 0)
                    continue;
                Vector3d p0 = tris[i].V0, p1 = tris[i].V1, p2 = tris[i].V2;
                if (c == 0) { hp = p0; a[m] = p1; b[m] = p2; }
                else if (c == 1) { hp = p1; a[m] = p2; b[m] = p0; }
                else { hp = p2; a[m] = p0; b[m] = p1; }
                local[m++] = i;
            }
            long[] keys = gs.MeshStarIntersections.Candidates(hp, a, b, m);
            if (keys == null)
                return;
            // the candidates per added triangle (j > i: local order is added order), as lists
            addedStar = new bool[k];
            for (int q = 0; q < m; ++q)
                addedStar[local[q]] = true;
            addedCandStart = new int[k + 1];
            foreach (long key in keys)
                addedCandStart[local[(int)(key >> 32)] + 1]++;
            for (int i = 0; i < k; ++i)
                addedCandStart[i + 1] += addedCandStart[i];
            addedCandList = new int[keys.Length];
            var fill = (int[])addedCandStart.Clone();
            foreach (long key in keys)
                addedCandList[fill[local[(int)(key >> 32)]]++] = local[(int)(key & 0xffffffffL)];
            addedHub = best;
            long all = (long)m * (m - 1) / 2;
            StarSkippedAddedPairs += all - keys.Length;
        }

        // (CheckOnThisThread) every pair of the star that is not a candidate does not intersect
        void check_added_star_pairs(Triangle3d[] tris, bool[] degen)
        {
            var candidate = new HashSet<long>(g3.EdgeKeyComparer.Instance);
            for (int i = 0; i < added.Count; ++i)
                if (addedStar[i])
                    for (int q = addedCandStart[i]; q < addedCandStart[i + 1]; ++q)
                        candidate.Add(((long)i << 32) | (uint)addedCandList[q]);
            for (int i = 0; i < added.Count; ++i)
                for (int j = i + 1; j < added.Count; ++j)
                    if (addedStar[i] && addedStar[j] && candidate.Contains(((long)i << 32) | (uint)j) == false
                        && intersects(added[i], ref tris[i], added[j], ref tris[j]))
                        throw new InvalidOperationException("MeshRoundingRepair: the star test took an intersecting pair of added triangles");
        }
        // for tests: the new side tests every box neighbour on this thread (the reference of the filter)
        [ThreadStatic] internal static bool NoStarFilterOnThisThread;
        // for tests: the pairs the star filter took from the pair test in the last Apply
        internal long StarSkippedPairs;
        // for tests and the budget measurement (#2378, #2380): the exact pair tests the evaluations made in the last Apply, in all
        // and those of the old loop and of the added triangles among themselves; the tests of CheckOnThisThread are not counted
        // (they are counted against the budget, pairTests)
        internal long ExactPairTests, ExactPairTestsOld, ExactPairTestsAdded;

        // (diagnostics, #1047 / the lever comparison of docs/research/ROUNDING_BUDGET_LEVERS_2026-12.md, 4a; no behaviour change) the
        // evaluations that improves rejects on the count, when the added triangles' intersections pass the removed ones' (newI > oldI):
        // how many, the exact tests of their new side (the added triangles against their box neighbours and each other), and the fewest
        // tests that can reach that exit (oldI + 1, every test a hit). CountRejectionRatios counts them by tests made over that fewest:
        // below 2, 4, 8, 16, 64 and from 64 on. Reset per Apply()
        internal long CountRejections, CountRejectionTests, CountRejectionFewestTests;
        long newSideStart;

        // The tie exit with the old partners first (H1 + 4a of docs/research/ROUNDING_BUDGET_LEVERS_2026-12.md; owner 2026-12-08; #1047,
        // 42327). improves accepts an edit only if it removes a defect: where it removes no degenerate triangle (newB == oldB), removes no
        // contact and is not a neutral contraction, only newI < oldI is accepted, so a tie (newI == oldI) is rejected like newI > oldI and
        // the new side's count can stop at oldI - 1 instead of oldI (the tie exit). Before the added triangles are tested against their box
        // neighbours, they are tested against the old intersecting partners of the removed triangles (the partner lists): an edit moves a
        // few vertices by at most the bound, so these are its likely intersections, and an edit that keeps them reaches the exit after
        // about oldI tests instead of after the neighbours tested before them. The pass tests only pairs the loop after it would test (the
        // same box overlap as near, the same star filter, no degenerate triangle; check mode asserts the first), in ascending id, and the
        // loop skips the pairs it tested. The decision of every evaluation is the same (it depends on the final counts only, not on the
        // order or the point of the exit), and an accepted edit makes the same tests once each and records the same pairs: the result and
        // the evaluations are the same unless the run stops on the pair-test budget. The budget counts fewer tests, so a run that stops
        // makes more evaluations and stops later (the class of O3c, #2394). That it stops no earlier and leaves no more defects is
        // measured, not proved: the pass can test a pair the old order would not have reached before its exit
        // (docs/internal/design/SAFE_ROUNDING.md, "The tie exit with the old partners first")
        [ThreadStatic] internal static bool NoOldPartnersFirstOnThisThread;
        [ThreadStatic] internal static bool NoTieExitOnThisThread;
        // for tests: the evaluations that may accept a tie with oldI > 0 and newB == oldB, [0] neutral contractions, [1] edits that remove a
        // contact (counted where the array is set; the inputs that reach them are few)
        [ThreadStatic] internal static long[] TieKindsOnThisThread;
        // (diagnostics) the pass's exact tests, its intersecting pairs, the evaluations it rejected, and the evaluations rejected at the
        // tie exit (newI reached oldI where a tie cannot be accepted)
        internal long WitnessTests, WitnessHits, WitnessExits, TieExits;

        static long witness_key(int i, int x) => ((long)i << 32) | (uint)x;

        // whether improves rejects a tie (newI == oldI) of an edit: only with as many degenerate triangles as before (newB == oldB; one
        // fewer is better, see the end of improves_core), when it removes no contact and is not a neutral contraction (those accept
        // newI + newB <= oldI + oldB)
        internal static bool TieCannotBeAccepted(int newB, int oldB, bool removesContact, bool neutral)
        {
            return newB == oldB && removesContact == false && neutral == false;
        }

        // the decision of improves on the counts (newB > oldB was rejected before): fewer is better; an edit that removes a contact, or a
        // neutral contraction, may keep the counts
        internal static bool Accepts(int newI, int newB, int oldI, int oldB, bool removesContact, bool neutral)
        {
            return newI + newB < oldI + oldB || ((removesContact || neutral) && newI + newB <= oldI + oldB);
        }

        // the pass: false as soon as newI passes limit (oldI, or oldI - 1 at the tie exit; the caller exits on the count)
        bool witness_pass(Triangle3d[] tris, bool[] degen, HashSet<int> removedSet, ref int newI, int limit)
        {
            witnesses.Clear();
            witnessSet.Clear();
            foreach (int r in removed) {
                List<int> list;
                if (partners.TryGetValue(r, out list))
                    foreach (int x in list)
                        if (removedSet.Contains(x) == false && Mesh.IsTriangle(x) && witnessSet.Add(x))
                            witnesses.Add(x);
            }
            if (witnesses.Count == 0)
                return true;
            witnesses.Sort();
            for (int i = 0; i < added.Count; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                AxisAlignedBox3d bt = box(t);
                tHub = -1;
                bool witnessNearOf = false;
                foreach (int x in witnesses) {
                    Index3i u = Mesh.GetTriangle(x);
                    // (the pairs the loop after the pass tests: x is a box neighbour of t (near: the closed boxes overlap), the star
                    // filter does not take it, and it is not degenerate)
                    if (closed_overlap(box(u), bt) == false)
                        continue;
                    if (useStarFilter && star_apart(t, ref tris[i], x, u))
                        continue;
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (far_apart(i, t, ref tris[i], u, ref U))
                        continue;
                    if (check) {
                        // (the box of the added triangle taken anew, not the pass's own; once per added triangle, not per pair: near
                        // with check_near scans every triangle, which per pair made the checked runs of a fan 18 s, #2488)
                        if (witnessNearOf == false) {
                            witnessNear.Clear();
                            near(box(added[i]), witnessNear);
                            witnessNearSet.Clear();
                            witnessNearSet.UnionWith(witnessNear);
                            witnessNearOf = true;
                        }
                        if (witnessNearSet.Contains(x) == false)
                            throw new InvalidOperationException($"MeshRoundingRepair: the old partner {x} of the pass is no box neighbour of the added triangle {i}");
                    }
                    ExactPairTests++;
                    log_test(x);
                    WitnessTests++;
                    witnessTested.Add(witness_key(i, x));
                    if (intersects(t, ref tris[i], u, ref U)) {
                        WitnessHits++;
                        if (++newI > limit) {
                            WitnessExits++;
                            return false;
                        }
                        if (recording) recordPairs.Add(new Index2i(i, x));
                    }
                }
            }
            return true;
        }

        // The last blockers first (#3384). The searches propose hundreds of moves of the same one or two vertices, and mostly the same pairs of
        // triangles refuse them: an added triangle (its index in the edit) with a triangle of the mesh, or with another added one (~index).
        // The last such pairs are kept, the newest first, and tested before everything else: an edit that has enough intersections among them
        // is refused at once. The decision is that of the full count, which would find these intersections too. Nothing has to be forgotten
        // after an edit: a kept pair is only a guess what to test first.
        // Effort: a refusal here counts the fewest tests that the full count could refuse with (a hit each), and an evaluation that is not refused
        // here counts nothing for them (they are at most BlockersKept per evaluation, and the evaluations are bounded themselves). So no
        // evaluation counts more than without them: a run that stops on the pair-test budget stops no earlier, any other makes the same edits
        // They are tested only in a series of refusals, after BlockersAfter evaluations in a row that were refused on the count: where the edits
        // are mostly accepted the tests would be for nothing
        const int BlockersKept = 128, BlockersAfter = 2;
        int refusedInARow;
        // (CheckOnThisThread: the full count after a refusal by kept pairs, which must refuse too. It charges and keeps what the refusal alone
        // does, so that a checked run stops where the run stops: the intersections the refusal found, 0 outside, and the effort before it)
        int blockedEnough;
        long blockedPairTests, blockedAddedTests, blockedNeighbours, blockedScanUnits, blockedWitnessTests, blockedWitnessHits, blockedWitnessExits;
        // (the intersecting pairs of an evaluation are kept for the partner lists or for the blockers)
        bool recording { get { return usePartners || useBlockers; } }
        // for tests and measurements: Apply without them on this thread; the tests of kept pairs, and the edits they refused
        [ThreadStatic] internal static bool NoBlockersOnThisThread;
        internal long BlockerTests, BlockerHits;

        // after a refusal on the count: the pairs that made it, the last one in front
        void keep_blockers(int i, int x)
        {
            if (blockedEnough > 0)
                return;
            // (mostly the pairs of the last proposal refuse this one too, in the same order: nothing moves)
            int same = 0, most = Math.Min(blockers.Count, recordPairs.Count + 1);
            while (same < most && blockers[same].Equals(same == 0 ? new Index2i(i, x) : recordPairs[recordPairs.Count - same]))
                same++;
            if (same == Math.Min(BlockersKept, recordPairs.Count + 1))
                return;
            blockersBefore.Clear();
            blockersBefore.AddRange(blockers);
            blockers.Clear();
            blockersNow.Clear();
            blockersNow.Add(witness_key(i, x));
            blockers.Add(new Index2i(i, x));
            for (int k = recordPairs.Count - 1; k >= 0 && blockers.Count < BlockersKept; --k)
                if (blockersNow.Add(witness_key(recordPairs[k].a, recordPairs[k].b)))
                    blockers.Add(recordPairs[k]);
            for (int k = 0; k < blockersBefore.Count && blockers.Count < BlockersKept; ++k)
                if (blockersNow.Contains(witness_key(blockersBefore[k].a, blockersBefore[k].b)) == false)
                    blockers.Add(blockersBefore[k]);
        }

        void keep_blocker(Index2i last)
        {
            Index2i pair = last;
            // (in one pass: each pair one place back, up to the place where this one was)
            for (int k = 0; k < blockers.Count; ++k) {
                Index2i next = blockers[k];
                blockers[k] = pair;
                if (next.Equals(last))
                    return;
                pair = next;
            }
            if (blockers.Count < BlockersKept)
                blockers.Add(pair);
        }

        // are enough of the kept pairs intersections of the proposed edit? After BlockerMisses that are none it is counted in full: the last to refuse stand in front, so
        // where the first ones don't, the rest seldom does (up to 128 tests before every edit cost a third of the time of meshes with very many crossings)
        const int BlockerMisses = 16;
        bool blocked_again(Triangle3d[] tris, bool[] degen, HashSet<int> removedSet, int enough)
        {
            int hits = 0;
            for (int k = 0; k < blockers.Count && hits + blockers.Count - k >= enough && k - hits < BlockerMisses; ++k) {
                Index2i pair = blockers[k];
                int i = pair.a, x = pair.b;
                if (i >= tris.Length || degen[i])
                    continue;
                Index3i u;
                Triangle3d U;
                if (x < 0) {
                    if (~x >= tris.Length || degen[~x])
                        continue;
                    u = added[~x];
                    U = tris[~x];
                } else {
                    if (Mesh.IsTriangle(x) == false || removedSet.Contains(x))
                        continue;
                    u = Mesh.GetTriangle(x);
                    U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                }
                BlockerTests++;
                if (intersects(added[i], ref tris[i], u, ref U) && ++hits == enough) {
                    BlockerHits++;
                    keep_blocker(pair);
                    return true;
                }
            }
            return false;
        }

        // the exit of improves on the count (newI > oldI, or newI == oldI at the tie exit): its counters, then false
        bool count_exit(int oldI, int newI, bool tieExit)
        {
            refusedInARow++;
            if (blockedEnough > 0) {
                newSideStart = blockedPairTests;
                ExactPairTests = blockedPairTests + blockedEnough;
                ExactPairTestsAdded = blockedAddedTests;
                enumeratedNeighbours = blockedNeighbours;
                scanUnits = blockedScanUnits;
                WitnessTests = blockedWitnessTests; WitnessHits = blockedWitnessHits; WitnessExits = blockedWitnessExits;
                newI = blockedEnough;
                blockedEnough = 0;
            }
            if (tieExit && newI == oldI)
                TieExits++;
            // (diagnostics: at the tie exit the edit adds no intersection, past it one more than it removes)
            rejectedBy = newI > oldI ? RejectNewDefect : RejectNoGain;
            long made = ExactPairTests - newSideStart;
            CountRejections++;
            CountRejectionTests += made;
            CountRejectionFewestTests += oldI + 1;
            double ratio = made / (double)(oldI + 1);
            int bin = ratio < 2 ? 0 : ratio < 4 ? 1 : ratio < 8 ? 2 : ratio < 16 ? 3 : ratio < 64 ? 4 : 5;
            CountRejectionRatios[bin]++;
            return false;
        }

        void drop_range(int tid)
        {
            if (tid >= 0 && tid < rangeHub.Length)
                rangeHub[tid] = -1;
        }

        KeyValuePair<Vector3d, Vector3d> hub_basis(int h)
        {
            KeyValuePair<Vector3d, Vector3d> b;
            if (hubBasis.TryGetValue(h, out b))
                return b;
            Vector3d hp = Mesh.GetVertex(h), n = Vector3d.Zero;
            foreach (int tid in Mesh.VtxTrianglesItr(h)) {
                Index3i tv = Mesh.GetTriangle(tid);
                Vector3d a = Mesh.GetVertex(tv.a) - hp, c = Mesh.GetVertex(tv.b) - hp, d = Mesh.GetVertex(tv.c) - hp;
                n += (c - a).Cross(d - a);
            }
            Vector3d e1, e2;
            gs.MeshStarIntersections.Basis(n, out e1, out e2);
            b = new KeyValuePair<Vector3d, Vector3d>(e1, e2);
            hubBasis[h] = b;
            return b;
        }

        // the two corners of t other than h, as differences to hp (positions from T, in the order of t's corners)
        static void link_of(Index3i t, ref Triangle3d T, int h, Vector3d hp, out Vector3d qa, out Vector3d qb)
        {
            if (t.a == h) { qa = T.V1 - hp; qb = T.V2 - hp; }
            else if (t.b == h) { qa = T.V2 - hp; qb = T.V0 - hp; }
            else { qa = T.V0 - hp; qb = T.V1 - hp; }
        }
        bool tOk;
        double tLo, tHi;

        // t (added, with its proposed corners T) and the current triangle x = u share exactly one vertex id, a hub, and their
        // azimuth ranges around it do not overlap: they do not meet beyond it
        bool star_apart(Index3i t, ref Triangle3d T, int x, Index3i u)
        {
            int h = -1, shared = 0;
            for (int k = 0; k < 3; ++k)
                if (u[k] == t.a || u[k] == t.b || u[k] == t.c) { h = u[k]; shared++; }
            // (a hub that the edit moves is not one point for t and u; one that is "moved" to its own position, as the kept vertex
            // of a contraction onto it, is)
            if (shared != 1)
                return false;
            if (h != tHub && ((h == movedV && movedPos != Mesh.GetVertex(h)) || (h == movedV2 && movedPos2 != Mesh.GetVertex(h))
                || Mesh.GetVtxEdgeCount(h) < gs.MeshRepairMetrics.HubDegree))
                return false;
            // (t's range first: it is computed once per added triangle and hub; a wide t is tested with every neighbour)
            if (tHub != h) {
                tOk = added_range(t, ref T, h, out tLo, out tHi);
                tHub = h;
            }
            if (tOk == false)
                return false;
            // the current wedge's range, cached
            if (current_range(x, u, h) == false)
                return false;
            return gs.MeshStarIntersections.IntervalsOverlap(tLo, tHi, rangeLo[x], rangeHi[x]) == false;
        }

        // for tests: the query of the added triangle t (corners T) against the current mesh, with the vertex moved (or -1) at
        // movedTo: whether the index answers it, and with what (list) or why not; the hubs of the last Apply
        internal HubIndexReason HubIndexQueryForTests(Index3i t, Triangle3d T, List<int> list, int moved = -1, Vector3d movedTo = default(Vector3d),
            int moved2 = -1, Vector3d movedTo2 = default(Vector3d))
        {
            if (dirty == null || tree == null)
                rebuild_tree();
            int saveV = movedV, saveV2 = movedV2;
            Vector3d savePos = movedPos, savePos2 = movedPos2;
            movedV = moved; movedPos = movedTo; movedV2 = moved2; movedPos2 = movedTo2;
            try {
                lastHubIndexReason = HubIndexReason.NoStar;
                if (hub_index_neighbours(t, ref T, list) == false && lastHubIndexReason == HubIndexReason.Answered)
                    lastHubIndexReason = HubIndexReason.NoStar;
                return lastHubIndexReason;
            } finally {
                movedV = saveV; movedPos = savePos; movedV2 = saveV2; movedPos2 = savePos2;
            }
        }

        // the batch of this evaluation: one query with the union of the boxes of the added triangles at the hub
        void build_batch(Triangle3d[] tris, bool[] degen)
        {
            int h = batchHub;
            AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                if (degen[i] == false && (t.a == h || t.b == h || t.c == h))
                    all.Contain(box(t));
            }
            // (all the triangles at h: also those at a second hub, which query alone; a box that covers more changes no count)
            near(all, batchNear);
            batchStar.Clear(); batchRest.Clear(); batchWide.Clear();
            var restBoxes = new List<AxisAlignedBox3d>();
            int saveV = movedV, saveV2 = movedV2;
            movedV = movedV2 = -1;
            foreach (int x in batchNear) {
                Index3i u = Mesh.GetTriangle(x);
                if (u.a == h || u.b == h || u.c == h)
                    batchStar.Add(x);
                else {
                    batchRest.Add(x);
                    restBoxes.Add(box(u));
                }
            }
            movedV = saveV; movedV2 = saveV2;
            batchStarCount = batchStar.Count;
            batchRestTree = restBoxes.Count > 0 ? new TriangleBoxTree(restBoxes) : null;
            // the star's ranges (O3a's cache; h's basis fixed at its first use in the Apply, as there), sorted by their start;
            // the wide ones and those wider than 8 times the median width are listed with every query
            var widths = new List<double>();
            foreach (int x in batchStar)
                if (current_range(x, Mesh.GetTriangle(x), h))
                    widths.Add(rangeHi[x] - rangeLo[x]);
            widths.Sort();
            batchWidth = widths.Count > 0 ? 8 * widths[widths.Count / 2] : 0;
            if (batchLo.Length < batchStar.Count) {
                batchLo = new double[batchStar.Count];
                batchIds = new int[batchStar.Count];
            }
            batchCount = 0;
            foreach (int x in batchStar) {
                if (rangeOk[x] == false || !(rangeHi[x] - rangeLo[x] <= batchWidth))
                    batchWide.Add(x);
                else {
                    batchLo[batchCount] = rangeLo[x];
                    batchIds[batchCount++] = x;
                }
            }
            Array.Sort(batchLo, batchIds, 0, batchCount);
            if (batchStamp.Length < Mesh.MaxTriangleID)
                batchStamp = new int[Math.Max(Mesh.MaxTriangleID, 2 * batchStamp.Length)];
            batchBuilt = true;
            HubBatchEvaluations++;
        }

        // for tests: star_apart for the added triangle t with the corners T and the current triangle x, with vertex v proposed
        // at p (v -1: none), as the new loop calls it for the first neighbour of t
        internal bool StarApartForTests(Index3i t, Triangle3d T, int x, int v = -1, Vector3d p = default(Vector3d))
        {
            int sv = movedV;
            Vector3d sp = movedPos;
            movedV = v; movedPos = p;
            tHub = -1;
            try {
                return star_apart(t, ref T, x, Mesh.GetTriangle(x));
            } finally {
                movedV = sv; movedPos = sp;
            }
        }

        // for tests: a vertex moved by set_vertex alone (no mark_dirty), and a triangle marked dirty alone
        internal void SetVertexForTests(int v, Vector3d p) { set_vertex(v, p); }
        internal void MarkDirtyForTests(int tid) { mark_dirty(tid); }

        // the old side of improves by box queries and pair tests, as before the partner lists (with movedV -1: the current
        // geometry): the intersecting pairs of the removed triangles with their box neighbours, a pair of two removed ones
        // once, and the box neighbours counted (tests, added to enumeratedNeighbours by the caller)
        [MethodImpl(JitHints.Optimize)]
        int old_side_loop(HashSet<int> removedSet, out long tests, bool charge = true)
        {
            int oldI = 0;
            tests = 0;
            for (int i = 0; i < removed.Count; ++i) {
                int r = removed[i];
                Index3i t = Mesh.GetTriangle(r);
                Triangle3d T = triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                near(box(t), scratch);
                tests += scratch.Count;
                foreach (int x in scratch) {
                    if (x == r || (removedSet.Contains(x) && x < r))
                        continue;
                    Index3i u = Mesh.GetTriangle(x);
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (charge) { ExactPairTests++; ExactPairTestsOld++; log_test(x); }
                    if (intersects(t, ref T, u, ref U))
                        oldI++;
                }
            }
            return oldI;
        }

        // the evaluation of the proposed edit (improves_core), with the record of its intersecting pairs for commit_partners
        bool improves(double displacement = 0, double surface = 0, bool hasSurface = false, bool removesContact = false)
        {
            recordPending = false;
            recordPairs.Clear();
            lastEvalCached = false;
            rejectedBy = RejectNoGain;
            if (RejectFoldingEdits && edit_adds_down_facing()) {
                // (a refused edit returns before diag_note: the diagnostics do not count it; FoldEditsRejected does)
                FoldEditsRejected++;
                return false;
            }
            bool accepted = improves_core(displacement, surface, hasSurface, removesContact);
            if (accepted && AllowPartJumpsOnThisThread == false && (jumps_over_part() || part_moves_in())) {
                PartJumpsRefused++;
                rejectedBy = RejectNewDefect;
                accepted = false;
            }
            // (diagnostics, #1047: read only, after the decision)
            if (diagRec != null)
                diag_note(accepted);
            if (accepted && lastEvalCached)
                CachedAccepts++;
            if (accepted && usePartners && Script == null) {
                recordPending = true;
                recordAt = meshEdits;
            }
            return accepted;
        }

        // (RejectFoldingEdits: the added triangles at their proposed corners, the removed ones at their stored corners)
        bool edit_adds_down_facing()
        {
            var add = new Triangle3d[added.Count];
            for (int i = 0; i < add.Length; ++i)
                add[i] = triangle(added[i]);
            var rem = new Triangle3d[removed.Count];
            for (int i = 0; i < rem.Length; ++i) {
                Index3i r = Mesh.GetTriangle(removed[i]);
                rem[i] = new Triangle3d(Mesh.GetVertex(r.a), Mesh.GetVertex(r.b), Mesh.GetVertex(r.c));
            }
            return AddsDownFacingTriangle(add, rem);
        }

        // (strictly down-facing: the exact orientation of the xy projection is clockwise, ie the normal has a negative z; vertical and degenerate triangles are not)
        static bool IsDownFacing(ref Triangle3d t)
        {
            return ExactPredicates.Orient2d(new Vector2d(t.V0.x, t.V0.y), new Vector2d(t.V1.x, t.V1.y), new Vector2d(t.V2.x, t.V2.y)) < 0;
        }

        // the xy area of the strictly down-facing triangles (sign exact, the area itself in doubles); mag is the sum of the absolute products it was made from
        // (the scale of the rounding error of the area, which cancels in a thin triangle)
        static double DownArea(Triangle3d[] ts, out bool any, out double mag)
        {
            any = false;
            mag = 0;
            double sum = 0;
            for (int i = 0; i < ts.Length; ++i) {
                if (IsDownFacing(ref ts[i]) == false)
                    continue;
                any = true;
                double p = (ts[i].V1.x - ts[i].V0.x) * (ts[i].V2.y - ts[i].V0.y), q = (ts[i].V1.y - ts[i].V0.y) * (ts[i].V2.x - ts[i].V0.x);
                sum -= 0.5 * (p - q);
                mag += 0.5 * (Math.Abs(p) + Math.Abs(q));
            }
            return sum;
        }

        // an edit adds down-facing area (RejectFoldingEdits): the added triangles have a down-facing one and more down-facing xy area than the removed ones, which
        // keeps a sliver that was already down-facing from excusing a large new overhang. The areas are doubles: the added area has to exceed the removed one by
        // more than the rounding error of both (16 units in the last place of the sum of the products they are made of), so a retriangulation that keeps the
        // down-facing area (a flip of a flat bottom, at any coordinates) is not refused for the rounding of its two sums
        // (16 units is a rigorous bound of the rounding of the sums for up to about 12 down-facing triangles per side; a larger star may err either way, a false refusal or a growth just above the tolerance passing)
        internal static bool AddsDownFacingTriangle(Triangle3d[] added, Triangle3d[] removed)
        {
            double a = DownArea(added, out bool anyAdded, out double magA);
            if (anyAdded == false)
                return false;
            double r = DownArea(removed, out bool anyRemoved, out double magR);
            return anyRemoved == false || a > r + 16 * 1.1102230246251565e-16 * (magA + magR);
        }

        // (displacement: how far a vertex moves; surface, if hasSurface: a bound on how far the surface moves, for flips
        // and zips)
        [MethodImpl(JitHints.Optimize)]
        bool improves_core(double displacement, double surface, bool hasSurface, bool removesContact)
        {
            // the drift bound first (it does not count as an evaluation)
            // (a bound that is NaN, eg from distances that overflow, rejects the edit)
            double step = hasSurface ? surface : displacement;
            // (the bound of the edit's component: edits stay within one; every edit removes a triangle, an edit without
            // one would get a NaN bound and be rejected)
            double bound = removed.Count > 0 ? maxLength_of(Mesh.GetTriangle(removed[0]).a) : double.NaN;
            if (within_bound(proposed_drift(step), bound) == false) {
                rejectedBy = RejectDrift;
                return false;
            }
            // (read by try_collapse after an accept only: every path that returns true below sets it or has just cleared it, the Script one included)
            lastAcceptWasNeutral = false;
            if (Script != null)
                return true;
            // (for tests: a proposal within the bound that arrives after the limit; none with the stop)
            if (EvaluationLimitReached)
                ProposalsPastTheLimit++;
            effortLog?.Add(pairTests);
            if (++evaluations > maxEvaluations || pairTests > pairBudget) {
                if (EvaluationLimitReached == false)
                    StoppedByPairTests = pairTests > pairBudget;
                EvaluationLimitReached = true;
                rejectedBy = RejectLimit;
                return false;
            }
            // (every rejection below adds a defect, unless it is marked as one that removes none: rejectedBy)
            rejectedBy = RejectNewDefect;
            int saveV = movedV, saveV2 = movedV2;
            Vector3d savePos = movedPos, savePos2 = movedPos2;
            // (SharedPositionsTouch: a vertex moved onto other vertices would touch them uncounted; the two vertices of a joint move
            // onto one position would touch each other)
            List<int> there;
            if (atPosition != null && saveV >= 0 && savePos != Mesh.GetVertex(saveV) && atPosition.TryGetValue(key(savePos), out there))
                foreach (int u in there)
                    if (u != saveV && u != saveV2 && u != vanishing)
                        return false;
            if (atPosition != null && saveV2 >= 0 && savePos2 != Mesh.GetVertex(saveV2) && atPosition.TryGetValue(key(savePos2), out there))
                foreach (int u in there)
                    if (u != saveV && u != saveV2)
                        return false;
            if (saveV2 >= 0 && movedTogether == false && key(savePos) == key(savePos2))
                return false;
            // the cheap tests first: degenerate triangles and orientation, then the intersections
            movedV = movedV2 = -1;
            int oldI = 0, oldB = 0;
            var oldCross = new Vector3d[removed.Count];
            Vector3d crossSum = Vector3d.Zero;
            for (int i = 0; i < removed.Count; ++i) {
                Index3i t = Mesh.GetTriangle(removed[i]);
                Triangle3d T = triangle(t);
                oldCross[i] = (T.V1 - T.V0).Cross(T.V2 - T.V0);
                if (is_bad(t))
                    oldB++;
                // (slivers just above the degenerate area, and triangles not higher than twice the displacement
                // of the edit, may turn over: tiny folds, intersections are checked)
                double longest = Math.Max(T.V0.Distance(T.V1), Math.Max(T.V1.Distance(T.V2), T.V2.Distance(T.V0)));
                // (a joint move: the displacement of this triangle is that of its own moved corners, not the larger of the two moves)
                double own = saveV2 < 0 ? displacement : own_displacement(t, saveV, savePos, saveV2, savePos2);
                if (oldCross[i].Length < 2 * OrientedArea * sizeArea_of(t.a) || oldCross[i].Length <= 2 * own * longest)
                    oldCross[i] = Vector3d.Zero;
                else
                    crossSum += oldCross[i];
            }
            movedV = saveV; movedPos = savePos; movedV2 = saveV2; movedPos2 = savePos2;
            int newI = 0, newB = 0;
            var tris = new Triangle3d[added.Count];
            var degen = new bool[added.Count];
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                tris[i] = triangle(t);
                Vector3d cross = (tris[i].V1 - tris[i].V0).Cross(tris[i].V2 - tris[i].V0);
                // the replaced triangle's orientation (unless it is a sliver), for flips that of both
                Vector3d reference = (addedFrom[i] >= 0) ? oldCross[addedFrom[i]] : crossSum;
                if (cross.Dot(reference) <= 0 && reference != Vector3d.Zero)
                    return false;
                if (is_bad(t))
                    newB++;
                degen[i] = ExactTriangleIntersection.IsDegenerate(ref tris[i]);
                if (newB > oldB)
                    return false;
            }

            movedV = movedV2 = -1;
            var removedSet = new HashSet<int>(removed);
            farOf = -1;
            // (the same triangles were evaluated for the last proposal, eg a move by another distance: the same count)
            bool cached = version == cacheVersion && removed.Count == cacheRemoved.Count;
            for (int i = 0; cached && i < removed.Count; ++i)
                cached = removed[i] == cacheRemoved[i];
            if (cached)
                oldI = cacheOldI;
            lastEvalCached = cached;
            if (cached == false && usePartners && partnersAt == meshEdits) {
                // (the box neighbours counted as the old loop counts them; the intersecting ones read from the lists)
                long tests = 0;
                for (int i = 0; i < removed.Count; ++i) {
                    int r = removed[i];
                    Index3i t = Mesh.GetTriangle(r);
                    Triangle3d T = triangle(t);
                    if (ExactTriangleIntersection.IsDegenerate(ref T))
                        continue;
                    // (#2478 lever 2: no count of the box neighbours, which the lists make unneeded; near's structures as the count
                    // would leave them)
                    if (legacyEffort)
                        tests += near_count(box(t));
                    else
                        sync_near();
                    List<int> list;
                    if (partners.TryGetValue(r, out list))
                        foreach (int x in list)
                            if (x != r && (removedSet.Contains(x) == false || x > r))
                                oldI++;
                }
                if (check) {
                    long loopTests;
                    int loopI = old_side_loop(removedSet, out loopTests, charge: false);
                    if (loopI != oldI || (legacyEffort && loopTests != tests))
                        throw new InvalidOperationException($"MeshRoundingRepair: the partner lists give {oldI} intersections and {tests} pair tests, the old loop {loopI} and {loopTests}");
                }
                if (legacyEffort)
                    enumeratedNeighbours += tests;
                PartnerOldSides++;
            } else if (cached == false) {
                // (#2478 lever 2: the old side's box neighbours are not counted, as from the partner lists; its exact tests are)
                long tests;
                oldI = old_side_loop(removedSet, out tests);
                if (legacyEffort)
                    enumeratedNeighbours += tests;
                LoopOldSides++;
            }
            cacheVersion = version; cacheOldI = oldI;
            cacheRemoved.Clear(); cacheRemoved.AddRange(removed);
            movedV = saveV; movedPos = savePos; movedV2 = saveV2; movedPos2 = savePos2;
            // (with as many degenerate triangles as before, it must remove an intersection)
            // (the final stage: a contraction that keeps the counts, AcceptNeutralContractionsInStage; the checks above and below already
            // reject every edit with more degenerate triangles or more intersections than before)
            bool neutral = AcceptNeutralContractionsInStage && followRuleLocks && vanishing >= 0;
            if (newB == oldB && oldI == 0 && removesContact == false && neutral == false) {
                rejectedBy = RejectNoGain;
                return false;
            }
            // (the pairs that refused the last edits, before anything else)
            bool tieRefused = useTieExit && TieCannotBeAccepted(newB, oldB, removesContact, neutral);
            int enough = tieRefused ? oldI : oldI + 1;
            bool blocked = useBlockers && refusedInARow >= BlockersAfter && blockers.Count >= enough && blocked_again(tris, degen, removedSet, enough);
            if (blocked && check == false) {
                newSideStart = ExactPairTests;
                ExactPairTests += enough;
                return count_exit(oldI, enough, tieRefused);
            }
            if (blocked) {
                blockedEnough = enough;
                blockedPairTests = ExactPairTests;
                blockedAddedTests = ExactPairTestsAdded;
                blockedNeighbours = enumeratedNeighbours;
                blockedScanUnits = scanUnits;
                blockedWitnessTests = WitnessTests; blockedWitnessHits = WitnessHits; blockedWitnessExits = WitnessExits;
            }
            added_star_pairs(tris, degen);
            if (check && addedStar != null)
                check_added_star_pairs(tris, degen);
            batchHub = useHubBatch && useStarFilter && useCanonicalOrder ? batch_hub(tris, degen) : -1;
            newSideStart = ExactPairTests;
            batchBuilt = false;
            witnessTested.Clear();
            // (the tie exit: where a tie cannot be accepted, the count stops at oldI - 1)
            bool tieExit = useTieExit && TieCannotBeAccepted(newB, oldB, removesContact, neutral);
            int limit = tieExit ? oldI - 1 : oldI;
            // (CheckOnThisThread: the exit fires exactly where the decision on a tie, newI == oldI, is a rejection)
            if (check && useTieExit && tieExit != (Accepts(oldI, newB, oldI, oldB, removesContact, neutral) == false))
                throw new InvalidOperationException("MeshRoundingRepair check: the tie exit (" + tieExit + ") disagrees with the decision on a tie, newB "
                    + newB + ", oldB " + oldB + ", removesContact " + removesContact + ", neutral " + neutral);
            if (TieKindsOnThisThread != null && oldI > 0 && newB == oldB) {
                if (neutral) TieKindsOnThisThread[0]++;
                if (removesContact) TieKindsOnThisThread[1]++;
            }
            if (useOldPartnersFirst && usePartners && partnersAt == meshEdits && oldI > 0
                && witness_pass(tris, degen, removedSet, ref newI, limit) == false)
                return count_exit(oldI, newI, tieExit);
            for (int i = 0; i < added.Count; ++i) {
                if (degen[i])
                    continue;
                Index3i t = added[i];
                // (#2478 lever 2: the effort counts the neighbours the loop below keeps, those not removed and not taken by the
                // star filter: every way of listing them lists those, so the count does not depend on it. A query of near also
                // counts those the filter takes: near lists every one of them, the hub's whole star, and the count must bound
                // that work)
                bool nearListed = false, notFar = false;
                if (batchHub >= 0 && batch_query(t)) {
                    int count = batch_neighbours(t, ref tris[i], tris, degen, removedSet, scratch);
                    if (legacyEffort)
                        enumeratedNeighbours += count;
                    else
                        scanUnits += Mesh.GetVtxEdgeCount(batchHub);
                } else if (hub_index_neighbours(t, ref tris[i], scratch)) {
                    if (legacyEffort == false)
                        scanUnits += Mesh.GetVtxEdgeCount(lastIndexHub);
                    if (check)
                        check_listed(t, ref tris[i], -1, scratch, removedSet);
                } else {
                    notFar = near_not_far(i, t, ref tris[i], scratch);
                    nearListed = true;
                    if (legacyEffort)
                        enumeratedNeighbours += scratch.Count;
                }
                bool hubQuery = has_hub_corner(t);
                if (ReverseHubQueriesOnThisThread && hubQuery)
                    scratch.Reverse();
                if (hubQuery)
                    hubQueries++;
                bool ordered = useCanonicalOrder && hubQuery;
                if (ordered) {
                    CanonicalOrderQueries++;
                    OrderedQueriesOnThisThread?.Add(t);
                }
                List<Index2i> hubTestLog = hubQuery ? HubQueryTestsOnThisThread : null;
                tHub = -1;
                // (ordered: the neighbours that pass the filters below are collected first and tested in ascending id; the
                // filters decide each neighbour alone, so the tests made are the same set, and the sort is over the few that
                // are tested, not the whole star)
                toTest.Clear();
                long chargedBefore = enumeratedNeighbours;
                int listed = 0;
                var counted = Index2i.Zero;
                foreach (int x in scratch) {
                    if (notFar)
                        count_dismissed(dismissedBefore[listed++], ref counted);
                    if (removedSet.Contains(x))
                        continue;
                    // (tested by the pass of the old partners: counted there, once, as an exact test; not as a neighbour, so that the
                    // charge does not depend on whether the listing holds it)
                    if (witnessTested.Count > 0 && witnessTested.Contains(witness_key(i, x)))
                        continue;
                    if (legacyEffort == false)
                        enumeratedNeighbours++;
                    Index3i u = Mesh.GetTriangle(x);
                    // (a wedge of a hub's star that t shares only the hub with, apart from t in azimuth: not intersecting, the
                    // answer of the test below, degenerate or not; with CheckOnThisThread the test confirms it)
                    if (useStarFilter && star_apart(t, ref tris[i], x, u)) {
                        StarSkippedPairs++;
                        if (legacyEffort == false && nearListed == false) {
                            enumeratedNeighbours--;
                            if (check)
                                StarTakenNeighbours++;
                        }
                        if (check) {
                            Triangle3d C = triangle(u);
                            if (ExactTriangleIntersection.IsDegenerate(ref C) == false && intersects(t, ref tris[i], u, ref C))
                                throw new InvalidOperationException("MeshRoundingRepair: the star filter took an intersecting pair from the pair test");
                        }
                        continue;
                    }
                    // (the moved vertex's triangles are all removed: u has the current geometry)
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (far_apart(i, t, ref tris[i], u, ref U))
                        continue;
                    if (ordered) {
                        toTest.Add(x);
                        continue;
                    }
                    ExactPairTests++;
                    log_test(x);
                    hubTestLog?.Add(new Index2i((int)hubQueries, x));
                    if (intersects(t, ref tris[i], u, ref U)) {
                        if (++newI > limit) { keep_blockers(i, x); return count_exit(oldI, newI, tieExit); }
                        if (recording) recordPairs.Add(new Index2i(i, x));
                    }
                }
                if (notFar)
                    count_dismissed(dismissed, ref counted);
                if (check && legacyEffort == false && nearListed == false)
                    check_charge(i, t, ref tris[i], enumeratedNeighbours - chargedBefore, removedSet);
                if (ordered) {
                    toTest.Sort();
                    foreach (int x in toTest) {
                        Index3i u = Mesh.GetTriangle(x);
                        Triangle3d U = triangle(u);
                        ExactPairTests++;
                        log_test(x);
                        hubTestLog?.Add(new Index2i((int)hubQueries, x));
                        if (intersects(t, ref tris[i], u, ref U)) {
                            if (++newI > limit) { keep_blockers(i, x); return count_exit(oldI, newI, tieExit); }
                            if (recording) recordPairs.Add(new Index2i(i, x));
                        }
                    }
                }
                if (added_pairs(i, tris, degen, ref newI, limit) == false)
                    return count_exit(oldI, newI, tieExit);
            }
            // (an edit that removes a contact may keep the counts)
            bool better = newI + newB < oldI + oldB;
            refusedInARow = 0;
            lastAcceptWasNeutral = better == false && neutral && removesContact == false && newI + newB <= oldI + oldB;
            // (here newI and newB are at most oldI and oldB: a rejection removes no defect and adds none)
            rejectedBy = RejectNoGain;
            if (blocked)
                throw new InvalidOperationException("MeshRoundingRepair check: a kept pair refuses an edit that the full count does not");
            return Accepts(newI, newB, oldI, oldB, removesContact, neutral);
        }

        // how far the corners of triangle t that are u (to pu) or w (to pw) move: a joint move turns a triangle over only as far as its own
        // corners move
        internal double own_displacement(Index3i t, int u, Vector3d pu, int w, Vector3d pw)
        {
            double d = 0;
            for (int k = 0; k < 3; ++k) {
                if (t[k] == u) d = Math.Max(d, pu.Distance(Mesh.GetVertex(u)));
                if (t[k] == w) d = Math.Max(d, pw.Distance(Mesh.GetVertex(w)));
            }
            return d;
        }

        // the edits of Script (for tests), then the check of every bound in check mode
        void run_script()
        {
            ScriptAccepted.Clear();
            foreach (ScriptEdit e in Script) {
                bool ok;
                switch (e.Kind) {
                    case ScriptKind.Collapse: ok = try_collapse(e.A, e.B, e.P); break;
                    case ScriptKind.Move: ok = try_move(e.A, e.P); break;
                    case ScriptKind.MovePair: ok = try_move_pair(e.A, e.P, e.B, e.Q); break;
                    case ScriptKind.Measure: ok = measure_at(e.A); break;
                    case ScriptKind.Flip: ok = try_flip(Mesh.FindEdge(e.A, e.B)); break;
                    default: ok = try_remove_vertex(e.A); break;
                }
                ScriptAccepted.Add(ok);
            }
            if (check)
                check_all_bounds();
        }

        // list ghost g at v (a ghost is listed once at each distinct vertex it lies on)
        void ghost_add(int v, Ghost g)
        {
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list) == false)
                ghostsAt[v] = list = new List<Ghost>();
            list.Add(g);
        }

        // list a new ghost at each distinct vertex it lies on
        void ghost_list(Ghost g)
        {
            ghost_add(g.at.a, g);
            if (g.at.b != g.at.a)
                ghost_add(g.at.b, g);
            if (g.at.c != g.at.a && g.at.c != g.at.b)
                ghost_add(g.at.c, g);
        }

        // take a lost ghost off the lists of its vertices
        void ghost_unlist(Ghost g)
        {
            List<Ghost> list;
            for (int k = 0; k < 3; ++k)
                if (ghostsAt.TryGetValue(g.at[k], out list))
                    list.Remove(g);
        }

        // the record of triangle t: its corners now, with the carried bound carry
        void set_reference(int t, double carry)
        {
            if (t >= refCarry.Length) {
                int n = Math.Max(2 * refCarry.Length, t + 1);
                Array.Resize(ref refCarry, n);
                Array.Resize(ref refAnchor, 3 * n);
            }
            Index3i tv = Mesh.GetTriangle(t);
            refAnchor[3 * t] = Mesh.GetVertex(tv.a); refAnchor[3 * t + 1] = Mesh.GetVertex(tv.b); refAnchor[3 * t + 2] = Mesh.GetVertex(tv.c);
            refCarry[t] = carry;
        }

        // the records of the triangles (anchors and carried bounds), to put back if an edit is undone
        KeyValuePair<Vector3d[], double>[] save_references(List<int> tids)
        {
            var saved = new KeyValuePair<Vector3d[], double>[tids.Count];
            for (int i = 0; i < tids.Count; ++i) {
                int t = tids[i];
                saved[i] = new KeyValuePair<Vector3d[], double>(new[] { refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2] }, refCarry[t]);
            }
            return saved;
        }

        // triangle t, appended again with its old corners in their old order, gets its record back
        void restore_reference(int t, KeyValuePair<Vector3d[], double> saved)
        {
            set_reference(t, saved.Value);
            refAnchor[3 * t] = saved.Key[0]; refAnchor[3 * t + 1] = saved.Key[1]; refAnchor[3 * t + 2] = saved.Key[2];
        }

        // the proposed edit (improves) was applied. A displacement edit keeps every reference: the triangles keep their
        // ids and the order of their corners through the contraction; the collapsed triangles become ghosts, and the
        // ghosts of the vanishing vertex are now at the kept one. Any other edit: the added triangles (their ids in
        // addedIds, set by the edit) get their corners now as anchors and the edit's drift as carried bound, and the
        // lost ghosts are dropped (their bound is part of that drift)
        void commit_drift()
        {
            commit_partners();
            if (editMoves) {
                if (check) {
                    for (int i = 0; i < added.Count; ++i) {
                        int t = removed[addedFrom[i]];
                        if (Mesh.IsTriangle(t) == false || Mesh.GetTriangle(t) != added[i])
                            throw new InvalidOperationException("MeshRoundingRepair check: triangle " + t + " did not keep its corners' order, " + added[i]);
                    }
                }
                List<Ghost> list;
                if (editGone >= 0 && ghostsAt.TryGetValue(editGone, out list)) {
                    // (the ghosts at both vertices are listed at both; the shorter list goes into the longer one)
                    var shared = new HashSet<Ghost>();
                    foreach (Ghost g in list) {
                        if (g.at.a == editKept || g.at.b == editKept || g.at.c == editKept)
                            shared.Add(g);
                        g.at = new Index3i(g.at.a == editGone ? editKept : g.at.a, g.at.b == editGone ? editKept : g.at.b, g.at.c == editGone ? editKept : g.at.c);
                    }
                    List<Ghost> keptList;
                    if (ghostsAt.TryGetValue(editKept, out keptList) == false)
                        ghostsAt[editKept] = list;
                    else if (list.Count > keptList.Count) {
                        foreach (Ghost g in keptList)
                            if (shared.Contains(g) == false)
                                list.Add(g);
                        ghostsAt[editKept] = list;
                    } else
                        foreach (Ghost g in list)
                            if (shared.Contains(g) == false)
                                keptList.Add(g);
                    ghostsAt.Remove(editGone);
                }
                foreach (Ghost g in editGhosts) {
                    ghost_list(g);
                    GhostsMade++;
                }
                if (check) {
                    check_bounds(editKeptMoved);
                    check_ghosts(editKept);
                    if (editKept2 >= 0)
                        check_ghosts(editKept2);
                    if (editGone >= 0 && ghostsAt.ContainsKey(editGone))
                        throw new InvalidOperationException("MeshRoundingRepair check: ghosts left at the vanished vertex " + editGone);
                }
            } else {
                if (addedIds.Count != added.Count)
                    throw new InvalidOperationException("MeshRoundingRepair: the ids of the added triangles are not known");
                foreach (Ghost g in editLost) {
                    g.lost = true;
                    ghost_unlist(g);
                    GhostsLost++;
                }
                for (int i = 0; i < added.Count; ++i) {
                    int t = addedIds[i];
                    if (check && (Mesh.IsTriangle(t) == false || Mesh.GetTriangle(t) != added[i]))
                        throw new InvalidOperationException("MeshRoundingRepair check: the added triangle " + added[i] + " is not triangle " + t + " after the edit");
                    set_reference(t, editDrift);
                }
                if (check) {
                    // (every ghost at a vertex of the edit is still on a vertex or an edge of the mesh: a lost one
                    // that the proposal missed is caught here, also at a vertex the edit removed)
                    foreach (int v in editCorners)
                        check_ghosts(v);
                    foreach (Index3i tv in added)
                        for (int k = 0; k < 3; ++k)
                            check_ghosts(tv[k]);
                }
            }
            MaxDrift = Math.Max(MaxDrift, editDrift);
        }
    }
}
