using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Coupled rounding: collapses and vertex moves of the coupled phase
namespace g3
{
    public partial class ExactMeshPartition
    {
        static List<Index2i> collect_coupled_pairs(
            CoupledComplexState state,
            List<int> invShells, List<Index2i> crossingPairs, List<int> activeDegens, List<Index2i> blockerPairs)
        {
            var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            var pairs = new List<Index2i>(24);
            void AddPair(int a, int b)
            {
                if (a == b || pairs.Count >= 24) return;
                int lo = a < b ? a : b, hi = a < b ? b : a;
                if (seen.Add(((long)lo << 32) | (uint)hi)) pairs.Add(new Index2i(lo, hi));
            }

            for (int i = 0; i < blockerPairs.Count; ++i) AddPair(blockerPairs[i].a, blockerPairs[i].b);
            for (int i = 0; i < activeDegens.Count; ++i) {
                Index3i t = state.Tris[activeDegens[i]];
                AddPair(t.a, t.b); AddPair(t.b, t.c); AddPair(t.c, t.a);
            }
            for (int i = 0; i < invShells.Count; ++i) {
                var verts = state.Shells[invShells[i]].SortedVerts;
                int lim = verts.Count < 12 ? verts.Count : 12;
                for (int a = 0; a < lim; ++a)
                    for (int b = a + 1; b < lim; ++b)
                        AddPair(verts[a], verts[b]);
            }
            for (int i = 0; i < crossingPairs.Count; ++i) {
                Index3i ta = state.Tris[crossingPairs[i].a], tb = state.Tris[crossingPairs[i].b];
                int[] va = { ta.a, ta.b, ta.c }, vb = { tb.a, tb.b, tb.c };
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        AddPair(va[a], vb[b]);
            }
            return pairs;
        }

        // ==================== Complex-Aware Edge Collapses (O(deg) FIFO Drain) ====================

        internal bool drain_complex_aware_collapses(CoupledComplexState state)
        {
            int nT = state.Tris.Length;
            if (nT == 0 || is_coupled_cancelled()) return false;

            var worklist = new Queue<int>();
            var inQueue = new bool[nT];
            for (int ti = 0; ti < nT; ++ti) {
                if ((ti & 63) == 0 && is_coupled_cancelled()) return false;
                if (is_tri_degen_mode(state, ti, includeAreaFloor: true)) {
                    worklist.Enqueue(ti);
                    inQueue[ti] = true;
                }
            }
            if (worklist.Count == 0) return false;

            bool anyCollapsed = false;
            var queryBuf = new List<int>(64);
            int edits = 0;
            while (worklist.Count > 0 && edits < 512
                && state.TotalCollapseAttempts < CoupledComplexState.MaxTotalCollapseAttempts) {
                if (is_coupled_cancelled()) return anyCollapsed;
                int dtIdx = worklist.Dequeue();
                inQueue[dtIdx] = false;
                if (state.TriDead[dtIdx] || !is_tri_degen_mode(state, dtIdx, includeAreaFloor: true)) continue;
                if (try_complex_aware_edge_collapse(state, dtIdx, queryBuf, worklist, inQueue)) {
                    anyCollapsed = true;
                    edits++;
                }
            }

            if (anyCollapsed && !is_coupled_cancelled()) {
                state.CompactDeadTriangles();
                state.RebuildAdjacencyAndTree();
            }
            return anyCollapsed;
        }

        internal static bool try_complex_aware_edge_collapse(
            CoupledComplexState state, int dtIdx, List<int> queryBuf, Queue<int> worklist, bool[] inQueue)
        {
            Index3i dt = state.Tris[dtIdx];
            double cDiag = state.AreaDiag[state.VComp[dt.a]];
            if (!(cDiag > 0) || !is_finite(cDiag)) return false;

            int[] eu = { dt.a, dt.b, dt.c }, ev = { dt.b, dt.c, dt.a };
            double[] elen = {
                dist_safe(state.Pos[eu[0]], state.Pos[ev[0]]),
                dist_safe(state.Pos[eu[1]], state.Pos[ev[1]]),
                dist_safe(state.Pos[eu[2]], state.Pos[ev[2]])
            };
            int[] eOrd = { 0, 1, 2 };
            if (elen[eOrd[0]] > elen[eOrd[1]]) { int tmp = eOrd[0]; eOrd[0] = eOrd[1]; eOrd[1] = tmp; }
            if (elen[eOrd[1]] > elen[eOrd[2]]) { int tmp = eOrd[1]; eOrd[1] = eOrd[2]; eOrd[2] = tmp; }
            if (elen[eOrd[0]] > elen[eOrd[1]]) { int tmp = eOrd[0]; eOrd[0] = eOrd[1]; eOrd[1] = tmp; }

            for (int ei = 0; ei < 3; ++ei) {
                int u = eu[eOrd[ei]], v = ev[eOrd[ei]];
                if (u == v) continue;
                int lo = u < v ? u : v, hi = u < v ? v : u;

                for (int dirTry = 0; dirTry < 2; ++dirTry) {
                    if (state.TotalCollapseAttempts >= CoupledComplexState.MaxTotalCollapseAttempts)
                        return false;
                    state.TotalCollapseAttempts++;

                    int keepV = dirTry == 0 ? lo : hi;
                    int dropV = dirTry == 0 ? hi : lo;
                    if (!state.WithinBounds(dropV, state.Pos[keepV])) continue;

                    List<int> incK = state.VertTris[keepV], incD = state.VertTris[dropV];
                    if (incK == null || incD == null) continue;

                    var combined = new List<int>(incK.Count + incD.Count);
                    var triSet = new HashSet<int>();
                    for (int k = 0; k < incK.Count; ++k) if (triSet.Add(incK[k])) combined.Add(incK[k]);
                    for (int k = 0; k < incD.Count; ++k) if (triSet.Add(incD[k])) combined.Add(incD[k]);

                    if (!check_per_sheet_link_condition(keepV, dropV, combined, state.Tris, state.Sheets))
                        continue;

                    int beforeDeg = 0;
                    for (int k = 0; k < combined.Count; ++k)
                        if (is_tri_degen_mode(state, combined[k], includeAreaFloor: true)) beforeDeg++;

                    var newTris = new List<Index3i>(combined.Count);
                    int removedCount = 0;
                    for (int k = 0; k < combined.Count; ++k) {
                        Index3i t = state.Tris[combined[k]];
                        int a = t.a == dropV ? keepV : t.a, b = t.b == dropV ? keepV : t.b, c = t.c == dropV ? keepV : t.c;
                        if (a == b || b == c || c == a) { removedCount++; continue; }
                        newTris.Add(new Index3i(a, b, c));
                    }
                    if (removedCount == 0) continue;

                    bool ok = true;
                    int afterDeg = 0;
                    for (int p = 0; p < newTris.Count && ok; ++p) {
                        Index3i nt = newTris[p];
                        var triA = new Triangle3d(state.Pos[nt.a], state.Pos[nt.b], state.Pos[nt.c]);
                        if (ExactTriangleIntersection.IsDegenerate(ref triA)) { ok = false; break; }
                        if (is_area_degenerate_tri(state.Pos[nt.a], state.Pos[nt.b], state.Pos[nt.c], cDiag)) afterDeg++;
                        for (int q = p + 1; q < newTris.Count; ++q)
                            if (shares_all_three(nt, newTris[q])) { ok = false; break; }
                    }
                    if (!ok || afterDeg >= beforeDeg) continue;

                    var ringBox = AxisAlignedBox3d.Empty;
                    for (int p = 0; p < newTris.Count; ++p) {
                        Index3i nt = newTris[p];
                        ringBox.Contain(state.Pos[nt.a]); ringBox.Contain(state.Pos[nt.b]); ringBox.Contain(state.Pos[nt.c]);
                    }
                    if (newTris.Count > 0) state.QueryTree(ringBox, queryBuf); else queryBuf.Clear();

                    for (int p = 0; p < newTris.Count && ok; ++p) {
                        Index3i tA = newTris[p];
                        var triA = new Triangle3d(state.Pos[tA.a], state.Pos[tA.b], state.Pos[tA.c]);
                        var boxA = new AxisAlignedBox3d(triA.V0); boxA.Contain(triA.V1); boxA.Contain(triA.V2);
                        for (int q = p + 1; q < newTris.Count; ++q) {
                            Index3i tB = newTris[q];
                            var triB = new Triangle3d(state.Pos[tB.a], state.Pos[tB.b], state.Pos[tB.c]);
                            if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB)) { ok = false; break; }
                        }
                        for (int q = 0; q < queryBuf.Count && ok; ++q) {
                            int ext = queryBuf[q];
                            if (triSet.Contains(ext)) continue;
                            Index3i tB = state.Tris[ext];
                            if (shares_all_three(tA, tB)) { ok = false; break; }
                            var triB = new Triangle3d(state.Pos[tB.a], state.Pos[tB.b], state.Pos[tB.c]);
                            var boxB = new AxisAlignedBox3d(triB.V0); boxB.Contain(triB.V1); boxB.Contain(triB.V2);
                            if (!boxes_intersect(boxA, boxB) || ExactTriangleIntersection.IsDegenerate(ref triB)) continue;
                            if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB)) { ok = false; break; }
                        }
                    }
                    if (!ok) continue;

                    var nearbyDrop = collect_nearby_for_verts(state, incD, dropV, -1);
                    var nearDrop = precompute_nearby_tris(state, nearbyDrop, build_exempt_tris(state, null, nearbyDrop));
                    if (!passes_swept_antitunnel_single(state, dropV, keepV, state.Pos[dropV], state.Pos[keepV], nearDrop))
                        continue;

                    var affectedShells = new List<int>();
                    for (int k = 0; k < state.VertShells[keepV].Count; ++k) add_sorted_unique(affectedShells, state.VertShells[keepV][k]);
                    for (int k = 0; k < state.VertShells[dropV].Count; ++k) add_sorted_unique(affectedShells, state.VertShells[dropV][k]);

                    for (int si = 0; si < affectedShells.Count && ok; ++si) {
                        var sh = state.Shells[affectedShells[si]];
                        if (!state.ShellCollapseKeepsVolume(sh, dropV, keepV)) { ok = false; break; }
                    }
                    if (!ok) continue;

                    // Commit collapse in-place in O(deg) (incremental shell volume & VertToTris update before mutating Tris/TriDead;
                    // full compaction + AABB rebuild runs once after drain_complex_aware_collapses).
                    state.UpdateShellsBeforeCollapse(dropV, keepV, affectedShells);

                    if (state.MergedVerts[keepV] == null) state.MergedVerts[keepV] = new List<int>();
                    state.MergedVerts[keepV].Add(dropV);
                    if (state.MergedVerts[dropV] != null) {
                        for (int k = 0; k < state.MergedVerts[dropV].Count; ++k)
                            state.MergedVerts[keepV].Add(state.MergedVerts[dropV][k]);
                        state.MergedVerts[dropV] = null;
                    }

                    int[] dropSnapshot = incD.ToArray();
                    for (int k = 0; k < dropSnapshot.Length; ++k) {
                        int ti = dropSnapshot[k];
                        Index3i oldT = state.Tris[ti];
                        int a = oldT.a == dropV ? keepV : oldT.a, b = oldT.b == dropV ? keepV : oldT.b, c = oldT.c == dropV ? keepV : oldT.c;
                        if (a == b || b == c || c == a) {
                            state.TriDead[ti] = true;
                            state.VertTris[oldT.a].Remove(ti); state.VertTris[oldT.b].Remove(ti); state.VertTris[oldT.c].Remove(ti);
                        } else {
                            state.Tris[ti] = new Index3i(a, b, c);
                            state.VertTris[keepV].Add(ti);
                        }
                    }
                    state.VertTris[dropV].Clear();
                    state.VertShells[dropV].Clear();

                    var keepRing = state.VertTris[keepV];
                    for (int k = 0; k < keepRing.Count; ++k) {
                        int ti = keepRing[k];
                        if (!state.TriDead[ti] && !inQueue[ti] && is_tri_degen_mode(state, ti, includeAreaFloor: true)) {
                            worklist.Enqueue(ti);
                            inQueue[ti] = true;
                        }
                    }

                    state.TotalCollapses++;
                    return true;
                }
            }
            return false;
        }

        // ==================== Discrete 1-Vertex & Coupled 26x26 2-Vertex Movers ====================

        internal static bool try_move_single_vertex_discrete(
            CoupledComplexState state, int v, bool includeAreaFloor,
            List<int> blockerVerts, List<Index2i> blockerPairs)
        {
            if (state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) return false;
            List<int> inc = state.VertTris[v];
            if (inc == null || inc.Count == 0) return false;
            List<int> vShells = state.VertShells[v];
            var nearby = collect_nearby_for_verts(state, inc, v, -1);

            int incCount = inc.Count;
            var incTri = new Triangle3d[incCount];
            var incBox = new AxisAlignedBox3d[incCount];
            var incExactDeg = new bool[incCount];
            var near = precompute_nearby_tris(state, nearby, null);

            var crossWit = new List<Index2i>();
            state.Pairs.Reset(incCount, incCount + near.Ids.Count);
            DefectTuple curDef = evaluate_local_defects(state, includeAreaFloor, inc, vShells, near,
                incTri, incBox, incExactDeg, hasTarget: false, default(DefectTuple), crossWit);
            if (curDef.IsZero) return false;
            state.Pairs.SetAsideFixed(v, -1, inc, state.Tris, state.Pos, near.Idx, near.Tri);

            for (int i = 0; i < crossWit.Count; ++i) {
                Index3i tB = state.Tris[crossWit[i].b];
                if (tB.a != v && tB.b != v && tB.c != v) {
                    add_sorted_unique(blockerVerts, tB.a); add_sorted_unique(blockerVerts, tB.b); add_sorted_unique(blockerVerts, tB.c);
                    blockerPairs.Add(new Index2i(v, tB.a)); blockerPairs.Add(new Index2i(v, tB.b)); blockerPairs.Add(new Index2i(v, tB.c));
                }
            }

            double maxStep = ExactMeshBoolean.ldexp_exact(state.VertD2(v), -1); // 0.5 * D2, exact pow2
            double baseStep = state.VertUlp(v);
            if (!(baseStep > 0) || !is_finite(baseStep) || !(maxStep > 0)) return false;

            var exempt = build_exempt_tris(state, crossWit, nearby);
            for (int q = 0; q < near.Ids.Count; ++q)
                near.Exempt[q] = exempt.Contains(near.Ids[q]);

            Vector3d curPos = state.Pos[v];
            DefectTuple bestDef = curDef;
            Vector3d bestPos = curPos;

            int ownerCap = state.Owner.MaxRoundingCandidatesPerVertex;
            int vertCap = (ownerCap > 0 && ownerCap < CoupledComplexState.MaxDiscreteCandidatesPerVertex)
                ? ownerCap : CoupledComplexState.MaxDiscreteCandidatesPerVertex;

            int evals = 0;
            state.LastSweptReject = -1;
            double step = baseStep;
            for (int sIdx = 0; sIdx < 48 && step <= maxStep; ++sIdx) {
                bool foundZero = false;
                for (int di = 0; di < Directions26.Length; ++di) {
                    if (evals >= vertCap || state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) break;
                    Vector3d dir = Directions26[di];
                    Vector3d cand = new Vector3d(curPos.x + dir.x * step, curPos.y + dir.y * step, curPos.z + dir.z * step);
                    if (cand.x == curPos.x && cand.y == curPos.y && cand.z == curPos.z) continue;
                    if (!is_finite_vec(cand) || !state.WithinBounds(v, cand)) continue;
                    evals++;
                    state.TotalSingleEvals++;

                    if (state.LastSweptReject >= 0 && !passes_swept_antitunnel_single(state, v, -1, curPos, cand, near, lastOnly: true)) {
                        state.SweptRejectsFirst++;
                        continue;
                    }

                    state.Pos[v] = cand;
                    DefectTuple cDef = evaluate_local_defects(state, includeAreaFloor, inc, vShells, near,
                        incTri, incBox, incExactDeg, hasTarget: true, bestDef, null,
                        movedU: v, oldU: curPos);
                    state.Pos[v] = curPos;

                    if (cDef.IsStrictlyBetterThan(bestDef)
                        && passes_swept_antitunnel_single(state, v, -1, curPos, cand, near)) {
                        bestDef = cDef; bestPos = cand;
                        if (bestDef.IsZero) { foundZero = true; break; }
                    }
                }
                if (foundZero || evals >= vertCap || state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) break;
                double nextStep = ExactMeshBoolean.ldexp_exact(step, 1);
                if (nextStep <= step || !is_finite(nextStep)) break;
                step = nextStep;
            }

            if (bestDef.IsStrictlyBetterThan(curDef)) {
                state.CommitMoveToShells(v, bestPos, -1, default(Vector3d), vShells);
                return true;
            }
            return false;
        }

        // Coupled 2-vertex 26x26 discrete joint_stage with precomputed nearby cache and lossless early-abort.
        internal static bool try_move_pair_discrete(CoupledComplexState state, int u, int v, bool includeAreaFloor)
        {
            var incPair = new List<int>();
            var vtU = state.VertTris[u];
            if (vtU != null) for (int k = 0; k < vtU.Count; ++k) add_sorted_unique(incPair, vtU[k]);
            var vtV = state.VertTris[v];
            if (vtV != null) for (int k = 0; k < vtV.Count; ++k) add_sorted_unique(incPair, vtV[k]);
            var pairShells = new List<int>();
            for (int k = 0; k < state.VertShells[u].Count; ++k) add_sorted_unique(pairShells, state.VertShells[u][k]);
            for (int k = 0; k < state.VertShells[v].Count; ++k) add_sorted_unique(pairShells, state.VertShells[v][k]);
            var nearby = collect_nearby_for_verts(state, incPair, u, v);

            int incCount = incPair.Count;
            var incTri = new Triangle3d[incCount];
            var incBox = new AxisAlignedBox3d[incCount];
            var incExactDeg = new bool[incCount];
            var near = precompute_nearby_tris(state, nearby, null);

            var crossWit = new List<Index2i>();
            state.Pairs.Reset(incCount, incCount + near.Ids.Count);
            DefectTuple curDef = evaluate_local_defects(state, includeAreaFloor, incPair, pairShells, near,
                incTri, incBox, incExactDeg, hasTarget: false, default(DefectTuple), crossWit);
            if (curDef.IsZero) return false;
            state.Pairs.SetAsideFixed(u, v, incPair, state.Tris, state.Pos, near.Idx, near.Tri);

            double maxRu = ExactMeshBoolean.ldexp_exact(state.VertD2(u), -1);
            double maxRv = ExactMeshBoolean.ldexp_exact(state.VertD2(v), -1);
            if (!(maxRu > 0) || !(maxRv > 0)) return false;

            double[] stepsU = build_joint_step_levels(state.VertUlp(u), maxRu);
            double[] stepsV = build_joint_step_levels(state.VertUlp(v), maxRv);
            int nLevels = stepsU.Length < stepsV.Length ? stepsU.Length : stepsV.Length;

            var exempt = build_exempt_tris(state, crossWit, nearby);
            for (int q = 0; q < near.Ids.Count; ++q)
                near.Exempt[q] = exempt.Contains(near.Ids[q]);
            var incExempt = build_exempt_tris(state, crossWit, incPair);

            Vector3d curU = state.Pos[u], curV = state.Pos[v];
            DefectTuple bestDef = curDef;
            Vector3d bestU = curU, bestV = curV;

            int pairProbes = 0, pairEvals = 0;
            state.LastSweptReject = -1;
            bool needDegenImprove = (curDef.InvShells == 0 && curDef.Crossings == 0 && curDef.Degen > 0);
            int firstInvShell = -1;
            if (curDef.InvShells > 0) {
                for (int si = 0; si < pairShells.Count; ++si) {
                    var sh = state.Shells[pairShells[si]];
                    if (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign) { firstInvShell = pairShells[si]; break; }
                }
            }

            // Round 0: equal power-of-two levels (lu == lv), smallest step first; Round 1: spread |lu - lv| <= 2.
            for (int round = 0; round < 2; ++round) {
                for (int sum = 0; sum <= 2 * (nLevels - 1); ++sum) {
                    for (int lu = 0; lu < nLevels; ++lu) {
                        int lv = sum - lu;
                        if (lv < 0 || lv >= nLevels) continue;
                        if (round == 0 ? (lu != lv) : (lu == lv || Math.Abs(lu - lv) > 2)) continue;

                        double su = stepsU[lu], sv = stepsV[lv];
                        for (int duIdx = 0; duIdx < Directions26.Length; ++duIdx) {
                            Vector3d du = Directions26[duIdx];
                            Vector3d pu = new Vector3d(curU.x + du.x * su, curU.y + du.y * su, curU.z + du.z * su);
                            if (pu.x == curU.x && pu.y == curU.y && pu.z == curU.z) continue;
                            if (!is_finite_vec(pu) || !state.WithinBounds(u, pu)) continue;

                            for (int dvIdx = 0; dvIdx < Directions26.Length; ++dvIdx) {
                                if (pairProbes >= CoupledComplexState.MaxJointProbesPerPair
                                    || pairEvals >= CoupledComplexState.MaxJointEvalsPerPair
                                    || state.TotalJointEvals >= CoupledComplexState.MaxTotalJointEvals
                                    || state.TotalJointProbes >= CoupledComplexState.MaxTotalJointProbes)
                                    goto DoneSearch;

                                Vector3d dv = Directions26[dvIdx];
                                Vector3d pw = new Vector3d(curV.x + dv.x * sv, curV.y + dv.y * sv, curV.z + dv.z * sv);
                                if (pw.x == curV.x && pw.y == curV.y && pw.z == curV.z) continue;
                                if (!is_finite_vec(pw) || !state.WithinBounds(v, pw)) continue;

                                pairProbes++;
                                state.TotalJointProbes++;
                                state.Pos[u] = pu; state.Pos[v] = pw;

                                if (needDegenImprove) {
                                    int deg = 0;
                                    for (int k = 0; k < incCount; ++k) {
                                        if (is_tri_degen_mode(state, incPair[k], includeAreaFloor)) {
                                            deg++;
                                            if (deg >= bestDef.Degen) break;
                                        }
                                    }
                                    if (deg >= bestDef.Degen) { state.Pos[u] = curU; state.Pos[v] = curV; continue; }
                                } else if (firstInvShell >= 0) {
                                    var sh = state.Shells[firstInvShell];
                                    if (state.ShellVolumeSignAfterMove(sh, u, curU, v, curV) != sh.ExpectedSign) { state.Pos[u] = curU; state.Pos[v] = curV; continue; }
                                }

                                pairEvals++;
                                state.TotalJointEvals++;
                                if (state.LastSweptReject >= 0
                                    && !passes_swept_antitunnel_pair(state, u, v, curU, pu, curV, pw, incPair, near, incExempt, lastOnly: true)) {
                                    state.SweptRejectsFirst++;
                                    state.Pos[u] = curU; state.Pos[v] = curV;
                                    continue;
                                }
                                DefectTuple cDef = evaluate_local_defects(state, includeAreaFloor, incPair, pairShells, near,
                                    incTri, incBox, incExactDeg, hasTarget: true, bestDef, null,
                                    movedU: u, oldU: curU, movedV: v, oldV: curV);
                                state.Pos[u] = curU; state.Pos[v] = curV;

                                if (cDef.IsStrictlyBetterThan(bestDef)
                                    && passes_swept_antitunnel_pair(state, u, v, curU, pu, curV, pw, incPair, near, incExempt)) {
                                    bestDef = cDef; bestU = pu; bestV = pw;
                                    if (bestDef.IsZero) goto DoneSearch;
                                }
                            }
                        }
                    }
                }
            }

        DoneSearch:
            if (bestDef.IsStrictlyBetterThan(curDef)) {
                state.CommitMoveToShells(u, bestU, v, bestV, pairShells);
                return true;
            }
            return false;
        }

        static double[] build_joint_step_levels(double ulp, double maxR)
        {
            var list = new List<double>(10);
            double s = ExactMeshBoolean.ldexp_exact(ulp, 1);
            for (int k = 0; k < 4 && s <= maxR; ++k) {
                list.Add(s);
                s = ExactMeshBoolean.ldexp_exact(s, 2);
            }
            double big = ExactMeshBoolean.ldexp_exact(maxR, -5);
            for (int k = 0; k < 6; ++k) {
                if (big > 0 && big <= maxR && (list.Count == 0 || big > list[list.Count - 1]))
                    list.Add(big);
                big = ExactMeshBoolean.ldexp_exact(big, 1);
            }
            if (list.Count == 0 || list[list.Count - 1] < maxR)
                list.Add(maxR);
            return list.ToArray();
        }
    }
}
