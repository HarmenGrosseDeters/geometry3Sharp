// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

// Rounding repair: joint moves, the position search and the conflict stage
namespace g3
{
    public partial class MeshRoundingRepair
    {
        // move u to pu and w to pw as one edit (a joint move): the triangles of both are removed and added again with their corners
        // in the order they have, the edit is accepted by improves like every other (the counts of the two stars together: no
        // defect more, fewer in all, the orientation rule with the displacement of each triangle's own corners), and its drift is the largest bound of those triangles and of the
        // ghosts at u and w at the new positions. Neither is a boundary vertex or a bowtie, both are in one component (callers: search_pairs)
        [MethodImpl(JitHints.Optimize)]
        internal bool try_move_pair(int u, Vector3d pu, int w, Vector3d pw, bool removesContact = false)
        {
            // (the bound of an edit is that of the component of its first removed triangle, see improves: both vertices must be in it. The
            // callers pass two corners of one triangle; a pair of two components is refused)
            if (movedTogether == false && u != w && componentOf != null && u < componentOf.Length && w < componentOf.Length && componentOf[u] != componentOf[w])
                return false;
            if (u == w || pu == Mesh.GetVertex(u) || pw == Mesh.GetVertex(w) || double.IsNaN(pu.x + pu.y + pu.z) || double.IsNaN(pw.x + pw.y + pw.z)
                || hard_fixed(u) || hard_fixed(w))
                return false;
            if (AllowedPositionF != null && (AllowedPositionF(u, pu) == false || AllowedPositionF(w, pw) == false))
                return false;
            if (stopped)
                return false;
            begin_edit();
            foreach (int t in Mesh.VtxTrianglesItr(u)) {
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
                addedFrom.Add(removed.Count - 1);
            }
            int fromU = removed.Count;
            foreach (int t in Mesh.VtxTrianglesItr(w)) {
                // (a triangle at both: once)
                if (removed.IndexOf(t, 0, fromU) >= 0)
                    continue;
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
                addedFrom.Add(removed.Count - 1);
            }
            movedV = u; movedPos = pu; movedV2 = w; movedPos2 = pw;
            bool ok = improves(Math.Max(pu.Distance(Mesh.GetVertex(u)), pw.Distance(Mesh.GetVertex(w))), removesContact: removesContact);
            movedV = movedV2 = -1;
            if (ok == false)
                return false;
            set_vertex(u, pu);
            set_vertex(w, pw);
            foreach (int t in removed)
                mark_dirty(t);
            touched.Add(u);
            touched.Add(w);
            commit_drift();
            Moves++;
            JointMoves++;
            if (is_fixed(u) || is_fixed(w))
                JointMovesWithFixedCorner++;
            return true;
        }

        // contract one of the edges of the triangles (shortest first, at most maxLength), the kept vertex at
        // a fixed end, else at either end or the midpoint
        [MethodImpl(JitHints.Optimize)]
        bool collapse_any(params int[] tids)
        {
            var edges = new List<KeyValuePair<double, int>>();
            foreach (int t in tids) {
                Index3i te = Mesh.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    Index2i ev = Mesh.GetEdgeV(te[k]);
                    double len = Mesh.GetVertex(ev.a).Distance(Mesh.GetVertex(ev.b));
                    if (len <= maxLength_of(ev.a))
                        edges.Add(new KeyValuePair<double, int>(len, te[k]));
                }
            }
            edges.Sort((x, y) => x.Key.CompareTo(y.Key));
            foreach (var e in edges) {
                if (Mesh.IsEdge(e.Value) == false)
                    continue;
                Index2i ev = Mesh.GetEdgeV(e.Value);
                int a = ev.a, b = ev.b;
                Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
                bool fa = is_fixed(a), fb = is_fixed(b);
                // (keep b at p)
                // (the fixed end stays, except that of a tiny feature on a large face: it would take the face with it, #4682)
                if (fa && fb == false) {
                    if (drags_large_faces(b, a) && try_collapse(a, b, pb)) return true;
                    if (try_collapse(b, a, pa)) return true;
                } else if (fb && fa == false) {
                    if (drags_large_faces(a, b) && try_collapse(b, a, pa)) return true;
                    if (try_collapse(a, b, pb)) return true;
                } else {
                    if ((OrderVariant & 2) != 0 ? (try_collapse(b, a, pa) || try_collapse(a, b, pb)) : (try_collapse(a, b, pb) || try_collapse(b, a, pa))) return true;
                    if (fa == false && try_collapse(a, b, 0.5 * (pa + pb))) return true;
                }
            }
            return false;
        }

        // the limit of a cap, as a ratio (owner decision 2026-11-23): half the product of the shortest and the longest edge over the degenerate
        // area. For a degenerate triangle (area below that area) the ratio is at most 1 / sin of the angle between the two edges, so a cap
        // has a sine below 1 / CapRatio. A ratio and not the distance of the apex from the longest edge (that test breaks an existing
        // test). The value is the owner's decision, not derived: it is backed by the tilted-lens test of RoundingThinVolumeTests (at 4 and
        // 1 the lens is flipped, not contracted) and by the measurement before #1464, where at 4 FoldedCluster 52 8 4 was not clean and
        // at 1 also ShortEdge and DensePatch (on top of #1464 those no longer fail). With 1024 a cap with a ratio of a few hundred was
        // still contracted (a step with a long edge of 4e-5 to 4e-4: 2 contractions, +0.21 % volume); at 32 it is flipped; a cap below
        // 32 (a ratio of 19 in the same step) is still contracted. See docs/research/ROUNDING_THIN_VOLUME_2026-11.md, "Caps first"
        // A cap needs a nonzero shortest edge and a positive area threshold: with a threshold of 0 (DegenerateArea 0, or an underflow)
        // the test 0 >= 0 would make every bad triangle a cap, also one with a zero-length edge, which a contraction removes
        const double CapRatio = 32;

        [MethodImpl(JitHints.Optimize)]
        void fix_degenerate(int t)
        {
            Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
            int[] order = { 0, 1, 2 };
            double[] len = new double[3];
            for (int k = 0; k < 3; ++k)
                len[k] = -pos(tv[k]).Distance(pos(tv[(k + 1) % 3]));
            Array.Sort(len, order);
            // a cap first: a triangle that is degenerate by its angle, not by a short edge (its shortest and longest edge span CapRatio
            // times the degenerate area at a right angle: the sine of the angle between them is below 1 / CapRatio). A flip of its longest edge
            // removes it and moves no vertex; a contraction of its short edge moves a vertex by the edge's length and with it every
            // triangle of that vertex, which on a short edge across a thin strip changes the volume
            // (docs/research/ROUNDING_THIN_VOLUME_2026-11.md, "Caps first")
            double capArea = areaEps_of(tv.a);
            bool cap = len[2] < 0 && capArea > 0 && 0.5 * len[2] * len[0] >= CapRatio * capArea;
            if (cap && try_flip(te[order[0]]))
                return;
            if (collapse_any(t))
                return;
            // caps: flip the longest edge first; else move the corner opposite the longest edge away from it
            // (the flip of a cap's longest edge was refused above and nothing changed since: not evaluated a second time)
            foreach (int k in order)
                if ((cap && k == order[0]) ? try_zip(te[k]) : (try_flip(te[k]) || try_zip(te[k])))
                    return;
            if (try_strip(t))
                return;
            int kl = order[0];
            int apex = tv[(kl + 2) % 3];
            if (-len[0] <= 0)
                return;
            // height for the degenerate area, and more
            double h = 2 * areaEps_of(apex) / -len[0], bound = maxLength_of(apex);
            // the first step: twice that height; where it underflows to 0 (a component of about 2^-537 to 2^-517: its
            // degenerate area is 0 while its edges are not, and an exactly degenerate triangle is left; before, s stayed
            // 0 and the loop never ended), a few units in the last place of the apex, or at the origin the unit of the
            // bound, as the contact separation does
            double s0 = 2 * h;
            if (!(s0 > 0)) {
                Vector3d ca = pos(apex);
                double largest = Math.Max(Math.Abs(ca.x), Math.Max(Math.Abs(ca.y), Math.Abs(ca.z)));
                s0 = largest > 0 ? 4 * ulp(largest) : ulp(bound);
                if (!(s0 > 0))
                    return;
            }
            if (Mesh.IsBoundaryVertex(apex)) {
                // along the boundary
                for (double s = s0; s <= bound; s *= 4)
                    if (try_slide(apex, s))
                        return;
                return;
            }
            Vector3d e0 = pos(tv[kl]), e1 = pos(tv[(kl + 1) % 3]), c = pos(apex);
            // (unit vectors without a threshold: Normalized returns zero below the absolute MathUtil.Epsilon, which made
            // the moves depend on the scale)
            Vector3d dir = unit(e1 - e0);
            Vector3d off = (c - e0) - (c - e0).Dot(dir) * dir;
            if (unit(off) == Vector3d.Zero) {
                // on the line: towards the centroid of the apex's other neighbours
                Vector3d ctr = Vector3d.Zero;
                int n = 0;
                foreach (int u in Mesh.VtxVerticesItr(apex)) { ctr += pos(u); n++; }
                off = ctr / Math.Max(n, 1) - c;
                off -= off.Dot(dir) * dir;
            }
            off = unit(off);
            if (off == Vector3d.Zero)
                return;
            for (double s = s0; s <= bound; s *= 4)
                if (try_move(apex, c + s * off))
                    return;
        }

        // ---- the position search (docs/internal/design/SAFE_ROUNDING.md section 9) ----

        // the sizes of the search: the room of the vertex over 2^j, j < SearchSizes, the smallest first (as the moves of
        // the passes: the surface moves no farther than the defect needs)
        const int SearchSizes = 8;

        static Vector3d[] search_directions()
        {
            var list = new List<Vector3d>();
            for (int a = -1; a <= 1; ++a)
                for (int b = -1; b <= 1; ++b)
                    for (int c = -1; c <= 1; ++c)
                        if (a != 0 || b != 0 || c != 0)
                            list.Add(unit(new Vector3d(a, b, c)));
            return list.ToArray();
        }

        // how far v can still move within the bound: the bound of its component minus the largest bound of its triangles
        // and ghosts where it is now. Only the sizes of the search come from it: the drift of every move it proposes is
        // computed and checked by improves (proposed_drift), as for every edit
        internal double room_at(int v)
        {
            Vector3d p = Mesh.GetVertex(v);
            double most = ghosts_bound(v, v, -1, p);
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i tv = Mesh.GetTriangle(t);
                most = Math.Max(most, triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));
            }
            return maxLength_of(v) - most;
        }

        // after the passes: for each defect that is left (the degenerate triangles by id, then the intersecting pairs in
        // their order, each at its first triangle), the search at its corners; returns the moves made. A move is
        // accepted by improves like every edit, so it removes a defect and adds none
        [MethodImpl(JitHints.Optimize)]
        int position_search(List<int> bad, List<Index2i> pairs)
        {
            int before = PositionSearchMoves;
            searchFailed.Clear();
            // (bad is in id order: it comes from degenerate_triangles)
            foreach (int t in bad) {
                if (stopped)
                    break;
                if (Mesh.IsTriangle(t) && is_bad(t)) {
                    if (diag != null) diag_begin(t, -1);
                    search_corners(t);
                    if (diag != null) diag_end();
                }
            }
            foreach (Index2i p in pairs) {
                if (stopped)
                    break;
                if (Mesh.IsTriangle(p.a) && Mesh.IsTriangle(p.b) && intersects(p.a, p.b)) {
                    if (diag != null) diag_begin(p.a, p.b);
                    search_corners(p.a);
                    if (diag != null) diag_end();
                }
            }
            return PositionSearchMoves - before;
        }

        // the work of the searches that make no move once the extension has been reached (its own rounds, and the rounds 0 after one of its moves,
        // which have its budget) is capped for the whole stage, in proposals that reach improves and in cheap probes: when it is spent, the stage
        // ends. The budget per triangle above is linear in the number of triangles, and so is the cost of the ones the stage cannot repair (about
        // 4 100 proposals and 27 000 probes, 35 to 85 ms each), which a mesh with a few hundred of them would turn into many seconds; with the cap it
        // is the work of about 32 of them. A search that makes a move does not count, so the repairs of any number of triangles go on
        // (docs/internal/design/SAFE_ROUNDING.md section 9.1.1)
        internal const long JointExtensionWastedProposals = 32 * 4096;
        internal const long JointExtensionWastedProbes = 1 << 20;
        // for tests: the caps of this thread are the constants divided by these (0 or 1: the constants; at least 1 remains), so that a test with a
        // divisor reaches the constants themselves (the repair of a Boolean is made inside the thread)
        [ThreadStatic] internal static long WastedProposalsDivisorOnThisThread, WastedProbesDivisorOnThisThread;
        long wastedProposals, wastedProbes;

        bool extension_exhausted()
        {
            return wastedProposals >= Math.Max(1, JointExtensionWastedProposals / Math.Max(1, WastedProposalsDivisorOnThisThread))
                || wastedProbes >= Math.Max(1, JointExtensionWastedProbes / Math.Max(1, WastedProbesDivisorOnThisThread));
        }

        // the largest difference of the two levels (j) of a pair of free corners in the last round of the joint stage (the difference of 3 is
        // the largest an accepted move of the sample of the exact oracle needed); the pairs with a fixed corner have the same level for both
        internal const int JointLevelSpread = 3;

        bool joint_stage_over()
        {
            return evaluations >= jointEvaluationsEnd || pairTests >= jointPairTestsEnd;
        }

        // the joint search at the degenerate triangles that are left: rounds of search_pairs at each, until a round makes no move (every
        // move lowers the number of defects, as every edit: improves). The pairs that failed are not tried again unless a vertex of
        // their stars changed (search_pairs); no component that is closed and inside out is searched (a move there makes it no better)
        void joint_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (its own budget, and not past the repair's: no evaluation of the stage sets EvaluationLimitReached)
            jointEvaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)JointStageEvaluationsPerDefect * bad.Count);
            jointPairTestsEnd = pairBudget - (pairBudget >> 4);
            wastedProposals = wastedProbes = 0;
            for (int i = 0; i < pairFailed.Length; ++i)
                pairFailed[i].Clear();
            var insideOut = new Dictionary<int, bool>();
            // (the rounds: 0 the free pairs with one level for both, as before the extension; when a round of 0 makes no move, the rounds of the
            // extension in their order, each only when the earlier ones made none, and after a move of one the stage starts at 0 again. So an input
            // whose degenerate triangles all go in the rounds of 0 has its result as without the extension. The extension has a budget of its own,
            // set where it is first reached, after the one of the rounds of 0 is spent)
            int round = 0;
            bool extended = false;
            int rounds = JointExtension ? JointRounds : 1;
            int skipped = SkipJointRoundsOnThisThread;
            while (bad.Count > 0 && stopped == false) {
                if (round > 0 && extended == false) {
                    extended = true;
                    // (per triangle the stage works on: not those of a closed component that is inside out)
                    int working = 0;
                    foreach (int t in bad)
                        if (Mesh.IsTriangle(t) && in_inside_out_component(t, insideOut) == false)
                            working++;
                    jointEvaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)JointExtensionEvaluationsPerDefect * working);
                }
                int before = JointMoves;
                for (int i = 0; i < bad.Count; ++i) {
                    int t = bad[i];
                    if (stopped || joint_stage_over() || (extended && extension_exhausted())) {
                        // (diagnostics: the triangles of this round that the stage's budget left unsearched)
                        if (diag != null && stopped == false)
                            diag_unsearched(bad, i, round, insideOut);
                        break;
                    }
                    if (Mesh.IsTriangle(t) && is_bad(t) && in_inside_out_component(t, insideOut) == false) {
                        long proposals = JointSearchProposals, probes = JointProbes;
                        if (diag != null) diag_begin_joint(t, round);
                        bool movedPair = search_pairs(t, round);
                        if (diag != null) diag_end();
                        if (movedPair == false && extended) {
                            // (the work of a search that made no move, once the extension has been reached; a round 0 after a move included)
                            wastedProposals += JointSearchProposals - proposals;
                            wastedProbes += JointProbes - probes;
                        }
                    }
                }
                if (JointMoves == before) {
                    do
                        ++round;
                    while (round < rounds && (skipped >> round & 1) != 0);
                    if (round >= rounds)
                        break;
                    continue;
                }
                // (back to round 0 after a move of any round: round 2 leaves out the pairs of one level, so a free pair of one level whose star a
                // move of the extension changed would never be tried again without it. No test covers the restart: in the 29 states of the
                // oracle sample and in 5 500 search cases (seeds 2 and 3) the result is the same without it)
                round = 0;
                // (also where the budget ended the round: the lists are those of the mesh as the moves left it)
                bad = degenerate_triangles();
                if (pairs.Count > 0)
                    pairs = intersecting_pairs();
                // (the budget of the rounds of 0 spent: the extension has one of its own)
                if (joint_stage_over() && (extended || rounds == 1)) {
                    // (diagnostics: the triangles the moves left, unsearched in the round 0 that would follow)
                    if (diag != null)
                        diag_unsearched(bad, 0, 0, insideOut);
                    break;
                }
            }
        }

        // is triangle t in a closed component that is inside out: of negative volume, and no cavity (the memo: one answer for every triangle of a component;
        // a joint move does not change the connectivity, and the sign of an inside out component is not changed by the stage, which skips it)
        bool in_inside_out_component(int t, Dictionary<int, bool> memo)
        {
            bool known;
            if (memo.TryGetValue(t, out known))
                return known;
            var comp = new List<int> { t };
            var seen = new HashSet<int> { t };
            bool closed = true;
            for (int i = 0; i < comp.Count; ++i) {
                Index3i nb = Mesh.GetTriNeighbourTris(comp[i]);
                for (int k = 0; k < 3; ++k) {
                    if (nb[k] == DMesh3.InvalidID) { closed = false; continue; }
                    if (seen.Add(nb[k]))
                        comp.Add(nb[k]);
                }
            }
            bool negative = false;
            if (closed) {
                Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(t).a);
                double volume = 0;
                foreach (int x in comp) {
                    Index3i tv = Mesh.GetTriangle(x);
                    volume += (Mesh.GetVertex(tv.a) - o).Dot((Mesh.GetVertex(tv.b) - o).Cross(Mesh.GetVertex(tv.c) - o)) / 6;
                }
                negative = volume < 0 && !in_the_solid_of_the_others(comp);
            }
            foreach (int x in comp)
                memo[x] = negative;
            return negative;
        }

        // does the closed part comp lie in the solid that the other components bound (winding number above 0, exact): then its negative volume is right, it is a
        // cavity, eg the inner side of a hollow solid or of a shell. A part that really is inside out is not inside a solid, also where the box of another part
        // holds its own. The vertices are asked at up to NestingProbes places of the part and the majority decides: where a part crosses its neighbour by a
        // rounding error, single vertices lie on the wrong side. False (not searched) if the mesh is open: the winding number is not defined then
        const int NestingProbes = 9;

        bool in_the_solid_of_the_others(List<int> comp)
        {
            int c = componentOf[Mesh.GetTriangle(comp[0]).a];
            if (maxLengthC.Length < 2)
                return false;                          // (the only component)
            if (nestingMesh == null) {
                nestingMesh = new DMesh3(Mesh);        // (the moves of the stages change no nesting, but the tree would not fit any more)
                nestingClosed = nestingMesh.IsClosed();
                if (nestingClosed)
                    nestingTree = new DMeshAABBTree3(nestingMesh, true);
            }
            if (!nestingClosed)
                return false;
            var ids = new HashSet<int>();
            foreach (int t in comp) {
                Index3i tv = Mesh.GetTriangle(t);
                ids.Add(tv.a); ids.Add(tv.b); ids.Add(tv.c);
            }
            var vertices = new List<int>(ids);
            vertices.Sort();
            AxisAlignedBox3d bounds = nestingMesh.CachedBounds;
            int probes = Math.Min(NestingProbes, vertices.Count), inside = 0;
            for (int i = 0; i < probes; ++i) {
                Vector3d p = nestingMesh.GetVertex(vertices[(int)((long)i * vertices.Count / probes)]);
                gs.VolumeSampleCells.ExactWinding(nestingMesh, nestingTree, p, bounds, out int winding, t => componentOf[nestingMesh.GetTriangle(t).a] == c);
                if (winding > 0)
                    inside++;
            }
            return 2 * inside > probes;
        }

        // the pairs of vertices whose joint search found no move (as searchFailed): kept for the whole stage, and dropped where a move
        // changes the stars of a vertex of the pair
        // (one set per round of the joint stage: the pairs of a round are other proposals than those of another)
        const int JointRounds = 3;

        // after a joint move of u and w: the pairs that failed and have a vertex of the stars of u or w (whose triangles and positions the
        // move changed) are searched again. A pair elsewhere whose proposals now meet the moved triangles is not (it only loses a repair)
        internal void forget_failed_pairs(int u, int w)
        {
            bool any = false;
            foreach (HashSet<long> failed in pairFailed)
                any |= failed.Count > 0;
            if (any == false)
                return;
            var changed = new HashSet<int> { u, w };
            foreach (int v in new[] { u, w })
                foreach (int t in Mesh.VtxTrianglesItr(v)) {
                    Index3i tv = Mesh.GetTriangle(t);
                    changed.Add(tv.a); changed.Add(tv.b); changed.Add(tv.c);
                }
            foreach (HashSet<long> failed in pairFailed)
                failed.RemoveWhere(k => changed.Contains((int)(k >> 32)) || changed.Contains((int)(k & 0xFFFFFFFFL)));
        }

        // are there fewer bad triangles at the stars of u and w with u at pu and w at pw than oldBad: the cheap test that
        // improves would apply first (it does not count as an evaluation); with atLeast, also not fewer than that many (the second tier of
        // search_pairs leaves out the proposals that leave none: the first tier had them, and improves refused them)
        internal bool pair_removes_bad(int u, Vector3d pu, int w, Vector3d pw, List<int> star, int oldBad, int atLeast = 0)
        {
            movedV = u; movedPos = pu; movedV2 = w; movedPos2 = pw;
            int n = 0;
            // (stops at the oldBad-th bad triangle: the answer is no)
            foreach (int t in star)
                if (is_bad(Mesh.GetTriangle(t)) && ++n >= oldBad)
                    break;
            movedV = movedV2 = -1;
            return n < oldBad && n >= atLeast;
        }

        // the last resort for degenerate triangle t, where no single corner can move (search_corners found nothing): two of its
        // corners (no boundary vertex, no bowtie) move together, each by its room over 2^j along one of the 26 directions each, the smallest
        // size first. The pairs go in the order of their positions (x, then y, then z), not of their ids; of the proposals only those that
        // leave fewer degenerate triangles at the two stars are given to improves (try_move_pair); the first that improves is made. The
        // rounds of the joint stage (joint_stage) differ in the pairs and the levels j of the two corners:
        //   round 0: the pairs of free corners (not fixed), the same j for both
        //   round 1: the pairs with a fixed corner (FixedVertexF, a preference, never a hard-fixed one: a free corner with a fixed one, then
        //            two fixed ones), the same j for both
        //   round 2: the pairs of free corners with two levels that differ by at most JointLevelSpread (j in the order of their sum)
        // The rounds 1 and 2 go twice over the pairs: first for the proposals that leave no degenerate triangle at the two stars where
        // they have several, then for those that leave fewer but not none (a move that removes one of two triangles that share a corner can
        // make the other one unrepairable; the proposals that leave none were evaluated in the first tier). Proposals probed per pair and tier
        // (the cheap test, no evaluation: with pairFailed once per pair, round and tier until a move changes its stars): 26 * 26 * 8 = 5 408 in
        // rounds 0 and 1, 26 * 26 * 36 = 24 336 in round 2 (the 36 pairs of levels that differ by 1 to 3: 14 + 12 + 10). Per triangle, at most
        // 76 000 with one fixed corner (one free pair, two pairs of round 1, one of round 2, two tiers each in the rounds 1 and 2), 162 000 with three
        // free corners (three pairs, round 2 twice each), against 16 000 for the free pairs alone; the proposals
        // that reach improves are evaluations, bounded by the stage's own budget (JointStageEvaluationsPerDefect, in the rounds after the
        // first JointExtensionEvaluationsPerDefect)
        [MethodImpl(JitHints.Optimize)]
        bool search_pairs(int t, int round = 0)
        {
            Index3i tv = Mesh.GetTriangle(t);
            var free = new List<int>(3);
            var soft = new List<int>(3);
            for (int k = 0; k < 3; ++k) {
                int v = tv[k];
                if (Mesh.IsBoundaryVertex(v) || Mesh.IsBowtieVertex(v))
                    continue;
                // (a hard-fixed corner is in no pair: try_move_pair refuses it; with FixedWhereCoarse false it is not is_fixed in a coarse component)
                if (hard_fixed(v))
                    continue;
                if (is_fixed(v) == false)
                    free.Add(v);
                else
                    soft.Add(v);
            }
            Comparison<int> byPosition = (a, b) => {
                Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
                int c = pa.x.CompareTo(pb.x);
                if (c == 0) c = pa.y.CompareTo(pb.y);
                if (c == 0) c = pa.z.CompareTo(pb.z);
                return c != 0 ? c : a.CompareTo(b);
            };
            free.Sort(byPosition);
            soft.Sort(byPosition);
            var candidates = new List<Index2i>(3);
            if (round != 1) {
                for (int i = 0; i < free.Count; ++i)
                    for (int j = i + 1; j < free.Count; ++j)
                        candidates.Add(new Index2i(free[i], free[j]));
            } else {
                foreach (int f in free)
                    foreach (int x in soft)
                        candidates.Add(new Index2i(f, x));
                for (int i = 0; i < soft.Count; ++i)
                    for (int j = i + 1; j < soft.Count; ++j)
                        candidates.Add(new Index2i(soft[i], soft[j]));
            }
            int spread = round == 2 ? JointLevelSpread : 0;
            var star = new List<int>();
            for (int tier = round == 0 ? 1 : 0; tier < 2; ++tier)
                foreach (Index2i pair in candidates) {
                    int u = pair.a, w = pair.b;
                    long pairKey = LockedKey(u, w);
                    if (pairFailed[2 * round + tier].Contains(pairKey))
                        continue;
                    double ru = room_at(u), rw = room_at(w);
                    if (!(ru > 0) || !(rw > 0)) {
                        if (diagRec != null) diagRec.NoRoom++;
                        continue;
                    }
                    star.Clear();
                    foreach (int x in Mesh.VtxTrianglesItr(u))
                        star.Add(x);
                    foreach (int x in Mesh.VtxTrianglesItr(w))
                        if (star.Contains(x) == false)
                            star.Add(x);
                    int oldBad = 0;
                    foreach (int x in star)
                        if (is_bad(x))
                            oldBad++;
                    if (tier == 0 && oldBad < 2)
                        continue;
                    int need = tier == 0 ? 1 : oldBad;
                    // (the first tier ran for this pair, where it had two or more bad triangles: a proposal that leaves none is the same edit,
                    // which improves refused there)
                    int atLeast = tier == 1 && round > 0 && oldBad >= 2 ? 1 : 0;
                    Vector3d cu = Mesh.GetVertex(u), cw = Mesh.GetVertex(w);
                    double rejected = SmallestRejectedDrift;
                    // (the levels in the order of their sum: for the same level the smallest first, 2 * level; the size is the room over
                    // 2^(SearchSizes - 1 - level), a power of two: the same values as the room over 128, doubled, in the order of before the rounds)
                    for (int sum = 0; sum <= 2 * (SearchSizes - 1); ++sum)
                        for (int lu = Math.Max(0, sum - (SearchSizes - 1)); lu <= Math.Min(SearchSizes - 1, sum); ++lu) {
                            int lw = sum - lu;
                            if (round == 2 ? lu == lw : lu != lw)
                                continue;
                            if (Math.Abs(lu - lw) > spread)
                                continue;
                            double su = ru / (1 << (SearchSizes - 1 - lu)), sw = rw / (1 << (SearchSizes - 1 - lw));
                            foreach (Vector3d du in SearchDirections) {
                                Vector3d pu = cu + su * du;
                                foreach (Vector3d dw in SearchDirections) {
                                    Vector3d pw = cw + sw * dw;
                                    JointProbes++;
                                    if (pair_removes_bad(u, pu, w, pw, star, need, atLeast) == false) {
                                        if (diagRec != null) diagRec.ProbeRejected++;
                                        continue;
                                    }
                                    if (joint_stage_over()) {
                                        if (diagRec != null) diagRec.Limit++;
                                        return false;
                                    }
                                    JointSearchProposals++;
                                    if (try_move_pair(u, pu, w, pw)) {
                                        forget_failed_pairs(u, w);
                                        return true;
                                    }
                                    // (as in search_corners: only the rounding of the positions can put a candidate beyond the bound)
                                    SmallestRejectedDrift = rejected;
                                    if (stopped)
                                        return false;
                                }
                            }
                        }
                    pairFailed[2 * round + tier].Add(pairKey);
                }
            return false;
        }

        // the evaluation counts at which the search of the current crossing and the whole stage end
        long conflictEvaluationsEnd;

        bool conflict_stage_over()
        {
            return stopped || evaluations >= conflictEvaluationsEnd || pairTests >= jointPairTestsEnd;
        }

        // rounds over the crossings that are left, in the order of intersecting_pairs, until a round makes no move (every move lowers the number
        // of defects: improves). A crossing whose search failed is searched again in a later round only after a move
        void conflict_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            long wasted = 0;
            jointPairTestsEnd = pairBudget - (pairBudget >> 4);
            var insideOut = new Dictionary<int, bool>();
            bool any = true;
            while (any && stopped == false) {
                any = false;
                // (a corner of several crossings, eg of all pairs of one triangle, is searched once per round)
                var failed = new HashSet<int>();
                foreach (Index2i p in pairs) {
                    if (wasted >= ConflictWastedProposals || stopped || pairTests >= jointPairTestsEnd)
                        break;
                    if (intersects(p.a, p.b) == false || in_inside_out_component(p.a, insideOut) || in_inside_out_component(p.b, insideOut))
                        continue;
                    long before = ConflictSearchProposals;
                    conflictEvaluationsEnd = Math.Min(maxEvaluations, evaluations + ConflictEvaluationsPerDefect);
                    Index3i a = Mesh.GetTriangle(p.a), b = Mesh.GetTriangle(p.b);
                    var corners = new List<int>(6);
                    for (int k = 0; k < 6; ++k) {
                        int v = k < 3 ? a[k] : b[k - 3];
                        if (corners.Contains(v) == false)
                            corners.Add(v);
                    }
                    corners.Sort(conflict_order);
                    if (search_conflicts(corners, failed, false)) {
                        any = true;
                        failed.Clear();
                    } else
                        wasted += ConflictSearchProposals - before;
                }
                if (InitialFalseContacts > 0) {
                    failed.Clear();
                    foreach (List<int> g in false_contacts()) {
                        if (wasted >= ConflictWastedProposals || stopped || pairTests >= jointPairTestsEnd)
                            break;
                        // (a move may have separated it since)
                        List<int> vertices = contact_vertices(g);
                        if (vertices.TrueForAll(v => key(Mesh.GetVertex(v)) == key(Mesh.GetVertex(g[0]))) == false)
                            continue;
                        long before = ConflictSearchProposals;
                        conflictEvaluationsEnd = Math.Min(maxEvaluations, evaluations + ConflictEvaluationsPerDefect);
                        if (search_conflicts(vertices, failed, true)) {
                            any = true;
                            failed.Clear();
                        } else
                            wasted += ConflictSearchProposals - before;
                    }
                }
                if (any) {
                    pairs = intersecting_pairs();
                    bad = degenerate_triangles();
                }
            }
        }

        // can v be moved by the stage: no boundary vertex, no bowtie, not hard-fixed
        bool conflict_movable(int v)
        {
            return Mesh.IsBoundaryVertex(v) == false && Mesh.IsBowtieVertex(v) == false && hard_fixed(v) == false;
        }

        // free corners first, then the ones of is_fixed (a preference), each in the order of their positions, not of their ids
        int conflict_order(int a, int b)
        {
            bool fa = is_fixed(a), fb = is_fixed(b);
            if (fa != fb)
                return fa ? 1 : -1;
            Vector3d pa = Mesh.GetVertex(a), pb = Mesh.GetVertex(b);
            int c = pa.x.CompareTo(pb.x);
            if (c == 0) c = pa.y.CompareTo(pb.y);
            if (c == 0) c = pa.z.CompareTo(pb.z);
            return c != 0 ? c : a.CompareTo(b);
        }

        // the crossings a kept single move at a contact may make (at a crossing: no more than it removes)
        const int ConflictContactCrossings = 4;

        // the corners of a crossing, or (contact) the vertices of a contact the rounding made: on a thin sheet a move of a corner u removes the defect,
        // but makes a crossing with the next triangle of the sheet, so improves refuses every single move. For each corner u: the moves of the position
        // search (26 directions, the room over 2^j) that remove a crossing at u and leave no more of them (at a contact: that make at most
        // ConflictContactCrossings); the corners w of the crossings they make, the most frequent first; then each of those moves of u with the 26 moves
        // of w at the same level j, the smallest first: the first pair that improves accepts is made (try_move_pair)
        [MethodImpl(JitHints.Optimize)]
        bool search_conflicts(List<int> corners, HashSet<int> failed, bool contact)
        {
            var before = new HashSet<long>(EdgeKeyComparer.Instance);
            var after = new HashSet<long>(EdgeKeyComparer.Instance);
            var kept = new List<KeyValuePair<int, Vector3d>>();
            var count = new Dictionary<int, int>();
            var tris = new HashSet<int>();
            var verts = new HashSet<int>();
            foreach (int u in corners) {
                if (failed.Contains(u) || conflict_movable(u) == false)
                    continue;
                double ru = room_at(u);
                if (!(ru > 0)) {
                    failed.Add(u);
                    continue;
                }
                Vector3d cu = Mesh.GetVertex(u);
                // (the crossings at u now; the budget ended within the scan: the count would be incomplete)
                if (star_crossings(u, cu, int.MaxValue, before) == false)
                    return false;
                kept.Clear();
                count.Clear();
                for (int j = SearchSizes - 1; j >= 0; --j)
                    foreach (Vector3d d in SearchDirections) {
                        Vector3d p = cu + ru / (1 << j) * d;
                        if (conflict_stage_over())
                            return false;
                        evaluations++;
                        ConflictSearchProposals++;
                        if (star_crossings(u, p, before.Count + (contact ? ConflictContactCrossings : 0), after) == false || (contact == false && before.IsSubsetOf(after)))
                            continue;
                        kept.Add(new KeyValuePair<int, Vector3d>(j, p));
                        tris.Clear();
                        verts.Clear();
                        foreach (long k in after)
                            if (before.Contains(k) == false) {
                                tris.Add((int)(k >> 32));
                                tris.Add((int)(k & 0xFFFFFFFFL));
                            }
                        foreach (int t in tris) {
                            Index3i tv = Mesh.GetTriangle(t);
                            verts.Add(tv.a); verts.Add(tv.b); verts.Add(tv.c);
                        }
                        foreach (int v in verts) {
                            int n;
                            count.TryGetValue(v, out n);
                            count[v] = n + 1;
                        }
                    }
                var partnersOfU = new List<int>();
                foreach (int v in count.Keys)
                    // (a pair of two components is refused by try_move_pair: not proposed)
                    if (v != u && componentOf[v] == componentOf[u] && conflict_movable(v))
                        partnersOfU.Add(v);
                partnersOfU.Sort((x, y) => count[x] != count[y] ? count[y].CompareTo(count[x]) : conflict_order(x, y));
                foreach (int w in partnersOfU) {
                    double rw = room_at(w);
                    if (!(rw > 0))
                        continue;
                    Vector3d cw = Mesh.GetVertex(w);
                    double rejected = SmallestRejectedDrift;
                    foreach (KeyValuePair<int, Vector3d> m in kept)
                        foreach (Vector3d d in SearchDirections) {
                            if (conflict_stage_over())
                                return false;
                            ConflictSearchProposals++;
                            if (try_move_pair(u, m.Value, w, cw + rw / (1 << m.Key) * d, contact)) {
                                ConflictMoves++;
                                return true;
                            }
                            // (as in search_corners: only the rounding of the positions can put a candidate beyond the bound)
                            SmallestRejectedDrift = rejected;
                        }
                }
                failed.Add(u);
            }
            return false;
        }

        // the crossings of the triangles at u, with u at p (keys LockedKey of the two triangle ids); false, with the set incomplete, if there are more
        // than most, if a triangle at u is degenerate there that is not degenerate now, or if the stage's pair tests end within the scan. Every pair of
        // two triangles at u is a test, k (k - 1) / 2 of them for k triangles, so the budget is asked for each test; the neighbours are charged as
        // improves charges them
        [MethodImpl(JitHints.Optimize)]
        internal bool star_crossings(int u, Vector3d p, int most, HashSet<long> result)
        {
            result.Clear();
            sync_near();
            var star = new List<int>();
            foreach (int t in Mesh.VtxTrianglesItr(u))
                star.Add(t);
            var inStar = new HashSet<int>(star);
            var badNow = new bool[star.Count];
            for (int i = 0; i < star.Count; ++i)
                badNow[i] = is_bad(Mesh.GetTriangle(star[i]));
            movedV = u; movedPos = p;
            bool ok = true;
            for (int i = 0; i < star.Count && ok; ++i)
                ok = badNow[i] || is_bad(Mesh.GetTriangle(star[i])) == false;
            farOf = -1;
            for (int i = 0; i < star.Count && ok; ++i) {
                Index3i t = Mesh.GetTriangle(star[i]);
                Triangle3d T = triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                near(box(t), scratch);
                enumeratedNeighbours += scratch.Count;
                // (the triangles at u are listed by their boxes in the mesh, not at p: each pair of them is added here, once)
                scratch.RemoveAll(inStar.Contains);
                scratch.AddRange(star.GetRange(i + 1, star.Count - i - 1));
                foreach (int x in scratch) {
                    Index3i c = Mesh.GetTriangle(x);
                    Triangle3d C = triangle(c);
                    if (ExactTriangleIntersection.IsDegenerate(ref C))
                        continue;
                    if (far_apart(i, t, ref T, c, ref C))
                        continue;
                    if (pairTests >= jointPairTestsEnd) {
                        ok = false;
                        break;
                    }
                    ExactPairTests++;
                    if (intersects(t, ref T, c, ref C) == false)
                        continue;
                    result.Add(LockedKey(x, star[i]));
                    if (result.Count > most) {
                        ok = false;
                        break;
                    }
                }
            }
            movedV = -1;
            return ok;
        }

        // move one corner of triangle t (the fixed ones last; no boundary vertex, which moves only along the boundary,
        // and no bowtie) by its room over 2^j, the smallest first, along one of the 26 directions: the first move that
        // improves. At most 26 SearchSizes proposals per corner (at the effort limit try_move returns at once, and
        // position_search goes to no further defect)
        [MethodImpl(JitHints.Optimize)]
        bool search_corners(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            for (int pass = 0; pass < 2; ++pass)
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
                    if (is_fixed(v) == (pass == 0) || Mesh.IsBoundaryVertex(v) || Mesh.IsBowtieVertex(v) || searchFailed.Contains(v))
                        continue;
                    Vector3d c = Mesh.GetVertex(v);
                    double room = room_at(v);
                    // (a room that is 0, negative or not a number: nothing to try)
                    if (!(room > 0)) {
                        if (diagRec != null) diagRec.NoRoom++;
                        continue;
                    }
                    // (room / 2^(SearchSizes - 1), doubled up to the room itself: exact powers of two)
                    double s = room / (1 << (SearchSizes - 1));
                    double rejected = SmallestRejectedDrift;
                    for (int j = 0; j < SearchSizes; ++j, s *= 2)
                        foreach (Vector3d d in SearchDirections) {
                            PositionSearchProposals++;
                            if (try_move(v, c + s * d)) {
                                PositionSearchMoves++;
                                return true;
                            }
                            // (a candidate is within the bound by its size, so only the rounding of its position, a
                            // few ulps of the coordinates, can put it beyond: that is no edit the bound stood against)
                            SmallestRejectedDrift = rejected;
                        }
                    searchFailed.Add(v);
                }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        void fix_intersection(int ta, int tb)
        {
            if (AllowZeroVolumePocketRemoval && try_remove_folded_pair(ta, tb))
                return;
            if (collapse_any(ta, tb))
                return;
            Index3i a = Mesh.GetTriangle(ta), b = Mesh.GetTriangle(tb);
            // (the normals without a threshold: GetTriNormal normalizes with the absolute MathUtil.Epsilon)
            Vector3d na = tri_normal(ta), nb = tri_normal(tb);
            // movable vertices first; each along the other triangle's normal (both ways) or towards the centroid
            // of its neighbours, from a few units in the last place up to maxLength
            var verts = new List<KeyValuePair<int, Vector3d>>();
            for (int pass = 0; pass < 2; ++pass)
                for (int k = 0; k < 6; ++k) {
                    int v = (k < 3) ? a[k] : b[k - 3];
                    if (is_fixed(v) == (pass == 0))
                        continue;
                    verts.Add(new KeyValuePair<int, Vector3d>(v, (k < 3) ? nb : na));
                }
            foreach (var vn in verts) {
                int v = vn.Key;
                if (Mesh.IsVertex(v) == false)
                    continue;
                Vector3d p = Mesh.GetVertex(v);
                Vector3d ctr = Vector3d.Zero;
                int n = 0;
                foreach (int u in Mesh.VtxVerticesItr(v)) { ctr += Mesh.GetVertex(u); n++; }
                Vector3d toCtr = (n > 0) ? unit(ctr / n - p) : Vector3d.Zero;
                // (the first step a few units in the last place of p; for p at the origin, of maxLength: an absolute
                // constant would make the steps depend on the scale)
                double bound = maxLength_of(v);
                double ulp = 8 * 2.220446049250313e-16 * Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                if (!(ulp > 0))
                    ulp = MeshRoundingRepair.ulp(bound);
                if (Mesh.IsBoundaryVertex(v)) {
                    for (double s = ulp; s <= bound; s *= 16)
                        if (try_slide(v, s))
                            return;
                    continue;
                }
                for (double s = ulp; s <= bound; s *= 16) {
                    if (vn.Value.LengthSquared > 0.5 && (try_move(v, p + s * vn.Value) || try_move(v, p - s * vn.Value)))
                        return;
                    if (toCtr.LengthSquared > 0.5 && try_move(v, p + s * toCtr))
                        return;
                }
            }
            Index3i ea = Mesh.GetTriEdges(ta), eb = Mesh.GetTriEdges(tb);
            for (int k = 0; k < 3; ++k)
                if (try_flip(ea[k]) || (Mesh.IsTriangle(tb) && try_flip(eb[k])))
                    return;
        }
    }
}
