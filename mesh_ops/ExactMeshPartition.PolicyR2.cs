using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // Policy R2: coupled seam-vertex moves and short junction-edge collapse
    public sealed partial class ExactMeshPartition
    {
        // Stage 2: Policy R2 coupled seam-vertex moves + coupled short junction-edge collapse (§3.3 req 4).
        void run_policy_r2(
            Vector3d[] workPos, Vector3d[] origPos, int[] vComp, double[] compMaxAbs, double[] compDiag,
            ref Index3i[] tris, ref int[] sheets, ref TriangleProvenance[] prov, List<Index2i> sheetKeys,
            ref List<int> degenTris, ref List<Index2i> crossingPairs, ref List<SharedThreeHit> sharedThreeHits)
        {
            int nV = workPos.Length;
            List<int>[] vertTris = build_vert_tris(nV, tris);
            var mergedVerts = new List<int>[nV];
            r2MergedVerts = mergedVerts;
            // Single O(F log F) padded tree covers all vertex moves within D2(v) with zero per-vertex rebuilds (§3.3 req 3).
            TriangleBoxTree tree = build_padded_tri_tree(workPos, origPos, vComp, compMaxAbs, compDiag, tris);
            var queryBuf = new List<int>(64);
            var defectVerts = new List<int>();
            var defectVertSet = new bool[nV];

            var nearbyIdxBuf = new List<Index3i>(64);
            var nearbyTriBuf = new List<Triangle3d>(64);
            var nearbyBoxBuf = new List<AxisAlignedBox3d>(64);
            var incTriBuf = new List<Triangle3d>(16);
            var incBoxBuf = new List<AxisAlignedBox3d>(16);
            var incExactDegBuf = new List<bool>(16);
            var blockers = new PairOrder();

            for (int pass = 0; pass < 4; ++pass) {
                if (Cancellation.IsCancellationRequested)
                    return;

                defectVerts.Clear();
                for (int i = 0; i < defectVertSet.Length; ++i) defectVertSet[i] = false;
                for (int i = 0; i < degenTris.Count; ++i) {
                    Index3i t = tris[degenTris[i]];
                    if (!defectVertSet[t.a]) { defectVertSet[t.a] = true; defectVerts.Add(t.a); }
                    if (!defectVertSet[t.b]) { defectVertSet[t.b] = true; defectVerts.Add(t.b); }
                    if (!defectVertSet[t.c]) { defectVertSet[t.c] = true; defectVerts.Add(t.c); }
                }
                for (int i = 0; i < crossingPairs.Count; ++i) {
                    Index3i t1 = tris[crossingPairs[i].a], t2 = tris[crossingPairs[i].b];
                    if (!defectVertSet[t1.a]) { defectVertSet[t1.a] = true; defectVerts.Add(t1.a); }
                    if (!defectVertSet[t1.b]) { defectVertSet[t1.b] = true; defectVerts.Add(t1.b); }
                    if (!defectVertSet[t1.c]) { defectVertSet[t1.c] = true; defectVerts.Add(t1.c); }
                    if (!defectVertSet[t2.a]) { defectVertSet[t2.a] = true; defectVerts.Add(t2.a); }
                    if (!defectVertSet[t2.b]) { defectVertSet[t2.b] = true; defectVerts.Add(t2.b); }
                    if (!defectVertSet[t2.c]) { defectVertSet[t2.c] = true; defectVerts.Add(t2.c); }
                }
                defectVerts.Sort();

                bool anyMoved = false;
                for (int vi = 0; vi < defectVerts.Count; ++vi) {
                    if (Cancellation.IsCancellationRequested)
                        return;
                    int v = defectVerts[vi];
                    List<int> incident = vertTris[v];
                    if (incident == null || incident.Count == 0)
                        continue;

                    double cDiag = compDiag[vComp[v]];
                    double floorDiag = (r2FloorDiag ?? compDiag)[vComp[v]];
                    double d2 = vert_d2_bound(v, vComp, compMaxAbs, compDiag);
                    Vector3d oPos = origPos[v];
                    Vector3d curPos = workPos[v];

                    // Query the padded tree once for the full D2-expanded 1-ring box of v and precompute fixed
                    // non-incident triangle boxes/degeneracies (100% invariant while only v moves).
                    var maxRingBox = new AxisAlignedBox3d(curPos);
                    if (d2 > 0 && is_finite(d2)) {
                        AxisAlignedBox3d d2Box = expand_box(new AxisAlignedBox3d(oPos), d2);
                        maxRingBox.Contain(d2Box.Min);
                        maxRingBox.Contain(d2Box.Max);
                    }
                    for (int k = 0; k < incident.Count; ++k) {
                        Index3i t = tris[incident[k]];
                        maxRingBox.Contain(workPos[t.a]);
                        maxRingBox.Contain(workPos[t.b]);
                        maxRingBox.Contain(workPos[t.c]);
                    }
                    queryBuf.Clear();
                    tree.Query(maxRingBox, queryBuf);
                    nearbyIdxBuf.Clear();
                    nearbyTriBuf.Clear();
                    nearbyBoxBuf.Clear();
                    for (int q = 0; q < queryBuf.Count; ++q) {
                        Index3i tB = tris[queryBuf[q]];
                        if (tB.a == v || tB.b == v || tB.c == v)
                            continue;
                        var triB = new Triangle3d(workPos[tB.a], workPos[tB.b], workPos[tB.c]);
                        if (ExactTriangleIntersection.IsDegenerate(ref triB))
                            continue;
                        var boxB = new AxisAlignedBox3d(triB.V0);
                        boxB.Contain(triB.V1);
                        boxB.Contain(triB.V2);
                        nearbyIdxBuf.Add(tB);
                        nearbyTriBuf.Add(triB);
                        nearbyBoxBuf.Add(boxB);
                    }

                    // Exact lower bound on local defects at v: shared=3 face groups and duplicate-index triangles
                    // depend only on vertex IDs and cannot be eliminated by any move of v in R^3.
                    int defectFloor = compute_incident_defect_floor(incident, tris);
                    blockers.Reset(incident.Count, incident.Count + nearbyIdxBuf.Count);

                    int curDef = count_local_defects(incident, workPos, tris, nearbyIdxBuf, nearbyTriBuf, nearbyBoxBuf,
                        incTriBuf, incBoxBuf, incExactDegBuf, floorDiag, int.MaxValue, blockers);
                    if (curDef <= defectFloor)
                        continue;
                    blockers.SetAsideFixed(v, -1, incident, tris, workPos, nearbyIdxBuf, nearbyTriBuf);

                    double maxAbsCoord = MathUtil.MaxExact(Math.Abs(oPos.x), MathUtil.MaxExact(Math.Abs(oPos.y), Math.Abs(oPos.z)));
                    double baseStep = ulp_exact(maxAbsCoord);
                    if (cDiag > 0 && is_finite(cDiag)) {
                        double diagStep = ExactMeshBoolean.ldexp_exact(1.0, ExactMeshBoolean.ilogb_pos(cDiag) - 52);
                        if (diagStep > baseStep) baseStep = diagStep;
                    }
                    if (!(baseStep > 0) || !is_finite(baseStep))
                        continue;

                    int bestDef = curDef;
                    Vector3d bestPos = curPos;
                    int vertCandCount = 0;
                    int candCap = MaxRoundingCandidatesPerVertex;

                    // Power-of-two scale-invariant step ladder up to d2.
                    double step = baseStep;
                    for (int sIdx = 0; sIdx < 48 && step <= d2; ++sIdx) {
                        bool done = false;
                        for (int di = 0; di < Directions26.Length; ++di) {
                            Vector3d dir = Directions26[di];
                            Vector3d cand = new Vector3d(curPos.x + dir.x * step, curPos.y + dir.y * step, curPos.z + dir.z * step);
                            if (cand.x == curPos.x && cand.y == curPos.y && cand.z == curPos.z)
                                continue;
                            if (!is_finite_vec(cand) || !within_orig_bounds(v, cand, origPos, vComp, compMaxAbs, compDiag, mergedVerts))
                                continue;
                            if (candCap > 0 && vertCandCount >= candCap) {
                                inc_count("partition_r2_work_cap_hits");
                                done = true;
                                break;
                            }
                            vertCandCount++;
                            inc_count("partition_r2_candidates");
                            workPos[v] = cand;
                            int cDef = count_local_defects(incident, workPos, tris, nearbyIdxBuf, nearbyTriBuf, nearbyBoxBuf,
                                incTriBuf, incBoxBuf, incExactDegBuf, floorDiag, bestDef, blockers);
                            if (cDef < bestDef) {
                                bestDef = cDef;
                                bestPos = cand;
                                if (bestDef <= defectFloor) {
                                    done = true;
                                    break;
                                }
                            }
                        }
                        if (done) break;
                        double nextStep = ExactMeshBoolean.ldexp_exact(step, 1);
                        if (nextStep <= step || !is_finite(nextStep)) break;
                        step = nextStep;
                    }

                    workPos[v] = bestPos;
                    if (bestDef < curDef)
                        anyMoved = true;
                }

                // If degenerate slivers still remain on short junction edges (<= d2), drain valid coupled junction-edge
                // collapses across all incident sheets via an in-place local worklist (strict per-sheet manifold link
                // condition + global exact non-intersection; O(deg) per collapse, single array/tree compaction at end).
                if (degenTris.Count > 0) {
                    if (try_coupled_edge_collapse(workPos, origPos, vComp, compMaxAbs, compDiag,
                        mergedVerts, ref tris, ref sheets, ref prov, degenTris, ref vertTris, ref tree, queryBuf))
                        anyMoved = true;
                }

                audit_global(workPos, tris, sheets, sheetKeys, vComp, r2FloorDiag ?? compDiag, crossingMemory, out degenTris, out crossingPairs, out sharedThreeHits);
                if (degenTris.Count == 0 && crossingPairs.Count == 0)
                    return;
                if (!anyMoved)
                    return;
            }
        }

        internal static int compute_incident_defect_floor(List<int> incident, Index3i[] tris)
        {
            int n = incident.Count;
            int floor = 0;
            var counted = new bool[n];
            for (int k = 0; k < n; ++k) {
                if (counted[k]) continue;
                Index3i tA = tris[incident[k]];
                if (tA.a == tA.b || tA.b == tA.c || tA.c == tA.a) {
                    counted[k] = true;
                    floor++;
                    continue;
                }
                int groupSize = 1;
                for (int k2 = k + 1; k2 < n; ++k2) {
                    if (counted[k2]) continue;
                    Index3i tB = tris[incident[k2]];
                    if (tB.a == tB.b || tB.b == tB.c || tB.c == tB.a) continue;
                    if (shares_all_three(tA, tB)) {
                        counted[k2] = true;
                        groupSize++;
                    }
                }
                if (groupSize >= 2) {
                    // For a group of m >= 2 incident triangles sharing the same 3 vertex IDs:
                    // if non-exact-degenerate they contribute >= m*(m-1)/2 shared=3 defects;
                    // if exact-degenerate they contribute m degenerate defects.
                    // min(m, m*(m-1)/2) == (m == 2 ? 1 : m) for all m >= 2.
                    floor += groupSize == 2 ? 1 : groupSize;
                }
            }
            return floor;
        }

        static List<int>[] build_vert_tris(int nV, Index3i[] tris)
        {
            var vt = new List<int>[nV];
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                if (vt[t.a] == null) vt[t.a] = new List<int>();
                if (vt[t.b] == null) vt[t.b] = new List<int>();
                if (vt[t.c] == null) vt[t.c] = new List<int>();
                vt[t.a].Add(i);
                vt[t.b].Add(i);
                vt[t.c].Add(i);
            }
            return vt;
        }

        internal static int count_local_defects(
            List<int> incident, Vector3d[] pos, Index3i[] tris,
            List<Index3i> nearbyIdx, List<Triangle3d> nearbyTri, List<AxisAlignedBox3d> nearbyBox,
            List<Triangle3d> incTriBuf, List<AxisAlignedBox3d> incBoxBuf, List<bool> incExactDegBuf,
            double compDiag, int abortAt, PairOrder blockers)
        {
            int incCount = incident.Count;
            incTriBuf.Clear();
            incBoxBuf.Clear();
            incExactDegBuf.Clear();

            int defects = 0;
            for (int k = 0; k < incCount; ++k) {
                Index3i t = tris[incident[k]];
                Vector3d pa = pos[t.a], pb = pos[t.b], pc = pos[t.c];
                var triA = new Triangle3d(pa, pb, pc);
                bool dupIdx = t.a == t.b || t.b == t.c || t.c == t.a;
                bool exactDeg = dupIdx || ExactTriangleIntersection.IsDegenerate(ref triA);
                if (exactDeg || is_area_degenerate_tri(pa, pb, pc, compDiag)) {
                    defects++;
                    if (defects >= abortAt) return defects;
                }
                var boxA = new AxisAlignedBox3d(pa);
                boxA.Contain(pb);
                boxA.Contain(pc);
                incTriBuf.Add(triA);
                incBoxBuf.Add(boxA);
                incExactDegBuf.Add(exactDeg);
            }

            // the pairs that are defects wherever the vertex is
            if (blockers.Fixed.Count > 0) {
                for (int k = 0; k < incCount; ++k)
                    if (!incExactDegBuf[k]) defects += blockers.FixedOf[k];
                if (defects >= abortAt) return defects;
            }

            // the pairs that were defects at an earlier position first: a position that is no better is rejected
            // after about abortAt tests. The count does not depend on the order.
            for (int h = 0; h < blockers.Found.Count; ++h) {
                Index2i pair = blockers.Found[h];
                if (is_defect_pair(pair.a, pair.b, incident, tris, nearbyIdx, nearbyTri, nearbyBox, incTriBuf, incBoxBuf, incExactDegBuf)) {
                    blockers.MoveForward(h);
                    defects++;
                    if (defects >= abortAt) return defects;
                }
            }

            // then every other pair: first incident-vs-incident (b < incCount, each unordered pair once; all shared=3 pairs
            // live here), few and often defects, then incident-vs-nearby non-incident (b = incCount + q; exact-degenerate
            // nearby triangles are already skipped)
            int pairsB = incCount + nearbyIdx.Count;
            for (int k = 0; k < incCount; ++k) {
                if (incExactDegBuf[k]) continue;
                for (int b = k + 1; b < incCount; ++b) {
                    if (blockers.Contains(k, b)) continue;
                    if (is_defect_pair(k, b, incident, tris, nearbyIdx, nearbyTri, nearbyBox, incTriBuf, incBoxBuf, incExactDegBuf)) {
                        blockers.Add(k, b);
                        defects++;
                        if (defects >= abortAt) return defects;
                    }
                }
            }
            for (int k = 0; k < incCount; ++k) {
                if (incExactDegBuf[k]) continue;
                AxisAlignedBox3d boxA = incBoxBuf[k];
                for (int b = incCount; b < pairsB; ++b) {
                    // the box test here, first: with a very fine mesh nearby nearly all pairs end with it
                    if (!boxes_intersect(boxA, nearbyBox[b - incCount]) || blockers.Contains(k, b)) continue;
                    if (is_defect_pair(k, b, incident, tris, nearbyIdx, nearbyTri, nearbyBox, incTriBuf, incBoxBuf, incExactDegBuf)) {
                        blockers.Add(k, b);
                        defects++;
                        if (defects >= abortAt) return defects;
                    }
                }
            }
            return defects;
        }

        static bool is_defect_pair(int k, int b, List<int> incident, Index3i[] tris,
            List<Index3i> nearbyIdx, List<Triangle3d> nearbyTri, List<AxisAlignedBox3d> nearbyBox,
            List<Triangle3d> incTriBuf, List<AxisAlignedBox3d> incBoxBuf, List<bool> incExactDegBuf)
        {
            int incCount = incident.Count;
            if (b >= incCount) {
                int q = b - incCount;
                if (incExactDegBuf[k] || !boxes_intersect(incBoxBuf[k], nearbyBox[q]))
                    return false;
                Triangle3d triA = incTriBuf[k], triB = nearbyTri[q];
                return TriangleTriangleFilter.IntersectsBeyondShared(tris[incident[k]], ref triA, nearbyIdx[q], ref triB);
            } else {
                if (incExactDegBuf[k])
                    return false;
                Index3i tA = tris[incident[k]], tB = tris[incident[b]];
                if (shares_all_three(tA, tB))
                    return true;
                if (incExactDegBuf[b])
                    return false;
                Triangle3d triA = incTriBuf[k], triB = incTriBuf[b];
                return TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB);
            }
        }

        // the defect pairs found at the earlier positions of one vertex, or of two that move together: those that were found again often are ahead
        internal sealed class PairOrder
        {
            public readonly List<Index2i> Found = new List<Index2i>(64);
            /// <summary> pairs set aside from Found: defects at every position of the vertex at which their incident triangle is not degenerate </summary>
            public readonly List<Index2i> Fixed = new List<Index2i>(64);
            /// <summary> the number of them per incident triangle </summary>
            public int[] FixedOf = new int[16];
            // above this many pairs (a vertex with thousands of triangles beside a very fine mesh) none is remembered: the table
            // would take gigabytes or overflow, and the count is right without it
            internal const long MaxPairs = 1 << 26;
            bool[] seen = new bool[1024];
            int stride;
            bool remember;

            /// <summary> for tests: remember nothing, as with too many pairs </summary>
            internal bool ForgetForTest;

            public void Reset(int countA, int countB)
            {
                for (int i = 0; i < Found.Count; ++i)
                    seen[Found[i].a * stride + Found[i].b] = false;
                for (int i = 0; i < Fixed.Count; ++i)
                    seen[Fixed[i].a * stride + Fixed[i].b] = false;
                for (int i = 0; i < Fixed.Count; ++i)
                    FixedOf[Fixed[i].a] = 0;
                Found.Clear();
                Fixed.Clear();
                if (FixedOf.Length < countA) FixedOf = new int[2 * countA];
                stride = countB;
                remember = (long)countA * countB <= MaxPairs && !ForgetForTest;
                if (remember && countA * countB > seen.Length)
                    seen = new bool[countA * countB];
            }

            /// <summary>
            /// Sets the found pairs aside whose incident triangle crosses the other one with its side opposite v already: this side stays where it is when v moves.
            /// w: a second vertex that moves, or -1 (a triangle with both has no side that stays).
            /// </summary>
            public void SetAsideFixed(int v, int w, List<int> incident, Index3i[] tris, Vector3d[] pos, List<Index3i> nearbyIdx, List<Triangle3d> nearbyTri)
            {
                int kept = 0;
                for (int h = 0; h < Found.Count; ++h) {
                    Index2i pair = Found[h];
                    if (pair.b >= incident.Count) {
                        Index3i t = tris[incident[pair.a]], near = nearbyIdx[pair.b - incident.Count];
                        int moved = has_corner(t, v) ? v : w;
                        if (moved == v && w >= 0 && has_corner(t, w)) { Found[kept++] = pair; continue; }
                        int p = t.a == moved ? t.b : t.a, q = t.c == moved ? t.b : t.c;
                        Triangle3d other = nearbyTri[pair.b - incident.Count];
                        if (!has_corner(near, p) && !has_corner(near, q) && ExactTriangleIntersection.SegmentIntersectsTriangle(pos[p], pos[q], ref other)) {
                            Fixed.Add(pair);
                            FixedOf[pair.a]++;
                            continue;
                        }
                    }
                    Found[kept++] = pair;
                }
                Found.RemoveRange(kept, Found.Count - kept);
            }

            static bool has_corner(Index3i t, int v) { return t.a == v || t.b == v || t.c == v; }

            /// <summary> one place forward in Found for a pair that is a defect again, so that the frequent ones come first </summary>
            public void MoveForward(int h)
            {
                if (h == 0) return;
                Index2i pair = Found[h];
                Found[h] = Found[h - 1];
                Found[h - 1] = pair;
            }

            public bool Contains(int a, int b) { return remember && seen[a * stride + b]; }

            public void Add(int a, int b)
            {
                if (!remember)
                    return;
                seen[a * stride + b] = true;
                Found.Add(new Index2i(a, b));
            }
        }

        static bool is_area_degenerate_tri(Vector3d a, Vector3d b, Vector3d c, double compDiag)
        {
            if (compDiag > 0 && is_finite(compDiag)) {
                int shift = -ExactMeshBoolean.ilogb_pos(compDiag);
                Vector3d ab = scale_vec_pow2(b - a, shift);
                Vector3d ac = scale_vec_pow2(c - a, shift);
                double sDiag = ExactMeshBoolean.ldexp_exact(compDiag, shift);
                if (0.5 * ab.Cross(ac).Length < 1e-12 * sDiag * sDiag)
                    return true;
            }
            return false;
        }

        // Checks the strict per-sheet manifold link condition for collapsing dropV -> keepV across every sheet
        // incident to keepV or dropV (§3.3 req 4): on any sheet touching both keepV and dropV, (keepV, dropV) must
        // be an actual edge of that sheet and link_s(keepV) ∩ link_s(dropV) must equal the exact set of opposite
        // vertices of triangles in s sharing (keepV, dropV).
        static bool check_per_sheet_link_condition(int keepV, int dropV, List<int> combined, Index3i[] tris, int[] sheets)
        {
            var touchedSheets = new List<int>();
            for (int k = 0; k < combined.Count; ++k)
                add_sorted_unique(touchedSheets, sheets[combined[k]]);

            var linkKList = new List<int>();
            var linkDList = new List<int>();
            for (int si = 0; si < touchedSheets.Count; ++si) {
                int s = touchedSheets[si];
                bool hasK = false, hasD = false;
                var linkKCount = new Dictionary<int, int>();
                linkKList.Clear();
                var linkDCount = new Dictionary<int, int>();
                linkDList.Clear();
                var edgeOpp = new HashSet<int>();
                for (int k = 0; k < combined.Count; ++k) {
                    int ti = combined[k];
                    if (sheets[ti] != s) continue;
                    Index3i t = tris[ti];
                    bool tk = (t.a == keepV || t.b == keepV || t.c == keepV);
                    bool td = (t.a == dropV || t.b == dropV || t.c == dropV);
                    if (tk) hasK = true;
                    if (td) hasD = true;
                    if (tk && td) {
                        int opp = t.a ^ t.b ^ t.c ^ keepV ^ dropV;
                        edgeOpp.Add(opp);
                        inc_link_count(linkKCount, linkKList, opp);
                        inc_link_count(linkDCount, linkDList, opp);
                    } else if (tk) {
                        if (t.a != keepV) inc_link_count(linkKCount, linkKList, t.a);
                        if (t.b != keepV) inc_link_count(linkKCount, linkKList, t.b);
                        if (t.c != keepV) inc_link_count(linkKCount, linkKList, t.c);
                    } else if (td) {
                        if (t.a != dropV) inc_link_count(linkDCount, linkDList, t.a);
                        if (t.b != dropV) inc_link_count(linkDCount, linkDList, t.b);
                        if (t.c != dropV) inc_link_count(linkDCount, linkDList, t.c);
                    }
                }
                if (!hasK || !hasD)
                    continue;
                if (edgeOpp.Count == 0)
                    return false; // sheet touches keepV and dropV without an edge between them -> would pinch sheet
                bool keepOnBdry = false;
                for (int li = 0; li < linkKList.Count; ++li) {
                    int w = linkKList[li];
                    if (linkDCount.ContainsKey(w) && !edgeOpp.Contains(w))
                        return false; // common link neighbor not opposite (keepV, dropV) -> non-manifold fin/pinch
                    if (linkKCount[w] == 1)
                        keepOnBdry = true;
                }
                if (edgeOpp.Count == 2 && keepOnBdry) {
                    for (int li = 0; li < linkDList.Count; ++li) {
                        if (linkDCount[linkDList[li]] == 1)
                            return false; // interior chord connecting two sheet-boundary vertices -> would create boundary pinch
                    }
                }
            }
            return true;
        }

        static void inc_link_count(Dictionary<int, int> counts, List<int> keys, int v)
        {
            int c;
            if (!counts.TryGetValue(v, out c)) {
                counts[v] = 1;
                keys.Add(v);
            } else {
                counts[v] = c + 1;
            }
        }

        // Coupled junction-edge collapse across all incident sheets for short slivers (<= d2).
        // Drains all valid collapses in one pass via an in-place worklist (O(deg) per collapse, keeping the
        // D2-padded tree valid via within_orig_bounds) and compacts arrays/vertTris/tree once at the end.
        bool try_coupled_edge_collapse(
            Vector3d[] workPos, Vector3d[] origPos, int[] vComp, double[] compMaxAbs, double[] compDiag,
            List<int>[] mergedVerts,
            ref Index3i[] tris, ref int[] sheets, ref TriangleProvenance[] prov,
            List<int> degenTris, ref List<int>[] vertTris, ref TriangleBoxTree tree, List<int> queryBuf)
        {
            var workQueue = new List<int>(degenTris.Count);
            var inQueue = new bool[tris.Length];
            for (int di = 0; di < degenTris.Count; ++di) {
                int ti = degenTris[di];
                inQueue[ti] = true;
                workQueue.Add(ti);
            }

            bool anyCollapsed = false;

            for (int qi = 0; qi < workQueue.Count; ++qi) {
                int dtIdx = workQueue[qi];
                inQueue[dtIdx] = false;
                Index3i dt = tris[dtIdx];
                if (dt.a < 0)
                    continue;
                double cDiag = (r2FloorDiag ?? compDiag)[vComp[dt.a]];
                if (!(cDiag > 0) || !is_finite(cDiag))
                    continue;
                if (!is_degenerate_tri(workPos[dt.a], workPos[dt.b], workPos[dt.c], cDiag))
                    continue;

                // Order all 3 edges of dt by ascending current length.
                int[] eu = { dt.a, dt.b, dt.c };
                int[] ev = { dt.b, dt.c, dt.a };
                double[] elen = {
                    dist_safe(workPos[eu[0]], workPos[ev[0]]),
                    dist_safe(workPos[eu[1]], workPos[ev[1]]),
                    dist_safe(workPos[eu[2]], workPos[ev[2]])
                };
                int[] eOrd = { 0, 1, 2 };
                if (elen[eOrd[0]] > elen[eOrd[1]]) { int tmp = eOrd[0]; eOrd[0] = eOrd[1]; eOrd[1] = tmp; }
                if (elen[eOrd[1]] > elen[eOrd[2]]) { int tmp = eOrd[1]; eOrd[1] = eOrd[2]; eOrd[2] = tmp; }
                if (elen[eOrd[0]] > elen[eOrd[1]]) { int tmp = eOrd[0]; eOrd[0] = eOrd[1]; eOrd[1] = tmp; }

                bool collapsedDt = false;
                for (int ei = 0; ei < 3 && !collapsedDt; ++ei) {
                    int e = eOrd[ei];
                    int u = eu[e], v = ev[e];
                    if (u == v) continue;
                    int lo = u < v ? u : v;
                    int hi = u < v ? v : u;

                    for (int dirTry = 0; dirTry < 2; ++dirTry) {
                        int keepV = dirTry == 0 ? lo : hi;
                        int dropV = dirTry == 0 ? hi : lo;
                        // Enforce cumulative original-position drift bound for dropV and any vertices previously merged into dropV.
                        if (!within_orig_bounds(dropV, workPos[keepV], origPos, vComp, compMaxAbs, compDiag, mergedVerts))
                            continue;

                        List<int> incK = vertTris[keepV];
                        List<int> incD = vertTris[dropV];
                        if (incK == null || incD == null) continue;

                        var combined = new List<int>(incK.Count + incD.Count);
                        var triSet = new HashSet<int>();
                        for (int k = 0; k < incK.Count; ++k) {
                            if (triSet.Add(incK[k])) combined.Add(incK[k]);
                        }
                        for (int k = 0; k < incD.Count; ++k) {
                            if (triSet.Add(incD[k])) combined.Add(incD[k]);
                        }

                        // Strict per-sheet manifold link condition across every incident sheet (§3.3 req 4).
                        if (!check_per_sheet_link_condition(keepV, dropV, combined, tris, sheets))
                            continue;

                        int beforeDeg = 0;
                        for (int k = 0; k < combined.Count; ++k) {
                            Index3i t = tris[combined[k]];
                            if (t.a == t.b || t.b == t.c || t.c == t.a || is_degenerate_tri(workPos[t.a], workPos[t.b], workPos[t.c], cDiag))
                                beforeDeg++;
                        }

                        var newTris = new List<Index3i>(combined.Count);
                        for (int k = 0; k < combined.Count; ++k) {
                            int ti = combined[k];
                            Index3i t = tris[ti];
                            int a = t.a == dropV ? keepV : t.a;
                            int b = t.b == dropV ? keepV : t.b;
                            int c = t.c == dropV ? keepV : t.c;
                            if (a == b || b == c || c == a)
                                continue;
                            newTris.Add(new Index3i(a, b, c));
                        }
                        // dtIdx is in combined and shares edge (keepV, dropV), so >= 1 triangle is always removed.

                        // Reject any collapse that creates a shared=3 double face (same-sheet or cross-sheet)
                        // or any exact-degenerate triangle, and require strict decrease in degenerate count.
                        bool linkOk = true;
                        int afterDeg = 0;
                        for (int p = 0; p < newTris.Count && linkOk; ++p) {
                            Index3i nt = newTris[p];
                            var triA = new Triangle3d(workPos[nt.a], workPos[nt.b], workPos[nt.c]);
                            if (ExactTriangleIntersection.IsDegenerate(ref triA)) {
                                linkOk = false;
                                break;
                            }
                            if (is_degenerate_tri(workPos[nt.a], workPos[nt.b], workPos[nt.c], cDiag))
                                afterDeg++;
                            for (int q = p + 1; q < newTris.Count; ++q) {
                                if (shares_all_three(nt, newTris[q])) {
                                    linkOk = false;
                                    break;
                                }
                            }
                        }
                        if (!linkOk || afterDeg >= beforeDeg) continue;

                        var ringBox = AxisAlignedBox3d.Empty;
                        for (int p = 0; p < newTris.Count; ++p) {
                            Index3i nt = newTris[p];
                            ringBox.Contain(workPos[nt.a]); ringBox.Contain(workPos[nt.b]); ringBox.Contain(workPos[nt.c]);
                        }
                        queryBuf.Clear();
                        if (newTris.Count > 0)
                            tree.Query(ringBox, queryBuf);
                        for (int p = 0; p < newTris.Count && linkOk; ++p) {
                            Index3i tA = newTris[p];
                            var triA = new Triangle3d(workPos[tA.a], workPos[tA.b], workPos[tA.c]);
                            var boxA = new AxisAlignedBox3d(triA.V0);
                            boxA.Contain(triA.V1); boxA.Contain(triA.V2);
                            for (int q = p + 1; q < newTris.Count; ++q) {
                                Index3i tB = newTris[q];
                                var triB = new Triangle3d(workPos[tB.a], workPos[tB.b], workPos[tB.c]);
                                if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB)) {
                                    linkOk = false; break;
                                }
                            }
                            for (int q = 0; q < queryBuf.Count && linkOk; ++q) {
                                int ext = queryBuf[q];
                                if (triSet.Contains(ext)) continue;
                                Index3i tB = tris[ext];
                                if (tB.a < 0) continue;
                                if (shares_all_three(tA, tB)) { linkOk = false; break; }
                                var triB = new Triangle3d(workPos[tB.a], workPos[tB.b], workPos[tB.c]);
                                var boxB = new AxisAlignedBox3d(triB.V0);
                                boxB.Contain(triB.V1); boxB.Contain(triB.V2);
                                if (!boxes_intersect(boxA, boxB)) continue;
                                if (ExactTriangleIntersection.IsDegenerate(ref triB)) continue;
                                if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB)) {
                                    linkOk = false; break;
                                }
                            }
                        }
                        if (!linkOk) continue;

                        // Commit coupled collapse in place across all incident sheets (O(deg)), merge original-position
                        // bounds onto keepV (keeping the D2-padded tree conservatively valid), and enqueue rewritten slivers.
                        if (mergedVerts[keepV] == null) mergedVerts[keepV] = new List<int>();
                        mergedVerts[keepV].Add(dropV);
                        if (mergedVerts[dropV] != null) {
                            for (int k = 0; k < mergedVerts[dropV].Count; ++k)
                                mergedVerts[keepV].Add(mergedVerts[dropV][k]);
                            mergedVerts[dropV] = null;
                        }

                        for (int k = 0; k < combined.Count; ++k) {
                            int ti = combined[k];
                            Index3i t = tris[ti];
                            int a = t.a == dropV ? keepV : t.a;
                            int b = t.b == dropV ? keepV : t.b;
                            int c = t.c == dropV ? keepV : t.c;
                            if (a == b || b == c || c == a) {
                                tris[ti] = new Index3i(-1, -1, -1);
                                if (t.a != dropV) vertTris[t.a].Remove(ti);
                                if (t.b != dropV) vertTris[t.b].Remove(ti);
                                if (t.c != dropV) vertTris[t.c].Remove(ti);
                            } else if (t.a == dropV || t.b == dropV || t.c == dropV) {
                                tris[ti] = new Index3i(a, b, c);
                                incK.Add(ti);
                                if (!inQueue[ti] && is_degenerate_tri(workPos[a], workPos[b], workPos[c], cDiag)) {
                                    inQueue[ti] = true;
                                    workQueue.Add(ti);
                                }
                            }
                        }
                        incD.Clear();
                        anyCollapsed = true;
                        collapsedDt = true;
                        break;
                    }
                }
            }

            if (!anyCollapsed)
                return false;

            var keptTris = new List<Index3i>(tris.Length);
            var keptSheets = new List<int>(tris.Length);
            var keptProv = prov != null ? new List<TriangleProvenance>(tris.Length) : null;
            for (int ti = 0; ti < tris.Length; ++ti) {
                Index3i t = tris[ti];
                if (t.a < 0) continue;
                keptTris.Add(t);
                keptSheets.Add(sheets[ti]);
                if (keptProv != null) keptProv.Add(prov[ti]);
            }
            tris = keptTris.ToArray();
            sheets = keptSheets.ToArray();
            if (keptProv != null) prov = keptProv.ToArray();
            vertTris = build_vert_tris(workPos.Length, tris);
            tree = build_padded_tri_tree(workPos, origPos, vComp, compMaxAbs, compDiag, tris);
            return true;
        }
    }
}
