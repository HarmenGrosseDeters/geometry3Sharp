using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Coupled rounding: unrounded shells, local defects, swept tunnels and the nesting audit
namespace g3
{
    public partial class ExactMeshPartition
    {
        // ==================== Ground-Truth Exact Unrounded Shell Builder ====================

        static List<CoupledShell> build_unrounded_ground_truth_shells(
            ExactMeshArrangement arr,
            List<Index3i> allExactTris,
            List<Index3i> allGlobalTris,
            List<int> allSheets,
            List<Index2i> sheetKeys,
            out int[] shellBack,
            out int[] shellFront)
        {
            int nT = allGlobalTris.Count;
            shellBack = new int[nT];
            shellFront = new int[nT];
            for (int i = 0; i < nT; ++i) { shellBack[i] = -1; shellFront[i] = -1; }

            var shells = new List<CoupledShell>();
            if (nT == 0 || sheetKeys.Count == 0) return shells;

            var matList = collect_sorted_materials(sheetKeys);
            int nm = matList.Count;
            var matToIdx = new Dictionary<int, int>(nm);
            var matFlatIds = new List<int>[nm];
            var matGlobalTris = new List<Index3i>[nm];
            var matExactTris = new List<Index3i>[nm];
            var matIsBack = new List<bool>[nm];
            for (int mi = 0; mi < nm; ++mi) {
                matToIdx[matList[mi]] = mi;
                matFlatIds[mi] = new List<int>();
                matGlobalTris[mi] = new List<Index3i>();
                matExactTris[mi] = new List<Index3i>();
                matIsBack[mi] = new List<bool>();
            }

            for (int ti = 0; ti < nT; ++ti) {
                Index2i sk = sheetKeys[allSheets[ti]];
                Index3i gt = allGlobalTris[ti], et = allExactTris[ti];
                if (sk.a > 0) {
                    int mi = matToIdx[sk.a];
                    matFlatIds[mi].Add(ti); matGlobalTris[mi].Add(gt); matExactTris[mi].Add(et); matIsBack[mi].Add(true);
                }
                if (sk.b > 0) {
                    int mi = matToIdx[sk.b];
                    matFlatIds[mi].Add(ti);
                    matGlobalTris[mi].Add(new Index3i(gt.a, gt.c, gt.b));
                    matExactTris[mi].Add(new Index3i(et.a, et.c, et.b));
                    matIsBack[mi].Add(false);
                }
            }

            for (int mi = 0; mi < nm; ++mi) {
                int m = matList[mi];
                var mGlobal = matGlobalTris[mi];
                var mExact = matExactTris[mi];
                var mFlat = matFlatIds[mi];
                var mBack = matIsBack[mi];
                int mn = mGlobal.Count;
                if (mn == 0) continue;

                var triParent = new int[mn];
                for (int i = 0; i < mn; ++i) triParent[i] = i;

                long[] edgeKeys; int[] edgeTri;
                ExactMeshEdgeGroups.GroupEdges(mn, (idx) => mGlobal[idx], out edgeKeys, out edgeTri);

                var groupList = new List<int>();
                for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                    long key = edgeKeys[g0];
                    g1 = g0 + 1;
                    while (g1 < edgeKeys.Length && edgeKeys[g1] == key) g1++;
                    int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                    groupList.Clear();
                    for (int g = g0; g < g1; ++g)
                        if (groupList.Count == 0 || groupList[groupList.Count - 1] != edgeTri[g])
                            groupList.Add(edgeTri[g]);

                    if (groupList.Count == 2) {
                        int ta = groupList[0], tb = groupList[1];
                        if (tri_runs(mGlobal[ta], u, v) != tri_runs(mGlobal[tb], u, v))
                            uf_union(triParent, ta, tb);
                    } else if (groupList.Count > 2) {
                        int eu = exact_corner_for_global(mExact[groupList[0]], mGlobal[groupList[0]], u);
                        int ev = exact_corner_for_global(mExact[groupList[0]], mGlobal[groupList[0]], v);
                        var ro = ExactMeshBoolean.radial_order(arr, mExact, groupList, eu, ev, false);
                        int cLen = ro.Pieces.Length;
                        var used = new bool[cLen];
                        for (int k = 0; k < cLen; ++k) {
                            if (ro.Direction[k] <= 0 || used[k]) continue;
                            int prev = (k - 1 + cLen) % cLen;
                            if (ro.Direction[prev] < 0 && !used[prev]) {
                                uf_union(triParent, ro.Pieces[k], ro.Pieces[prev]);
                                used[k] = true; used[prev] = true;
                            }
                        }
                    }
                }

                var rootToLocal = new Dictionary<int, int>();
                var localExact = new List<List<Index3i>>();
                var localIdxs = new List<List<int>>();
                for (int i = 0; i < mn; ++i) {
                    int r = uf_find(triParent, i);
                    int sid;
                    if (!rootToLocal.TryGetValue(r, out sid)) {
                        sid = localExact.Count;
                        rootToLocal[r] = sid;
                        localExact.Add(new List<Index3i>());
                        localIdxs.Add(new List<int>());
                    }
                    localExact[sid].Add(mExact[i]);
                    localIdxs[sid].Add(i);
                }

                for (int s = 0; s < localExact.Count; ++s) {
                    int expSign = compute_unrounded_shell_volume_sign(arr, localExact[s]);
                    // Valid closed exact arrangement shells always have non-zero exact signed volume (+1 outer, -1 cavity);
                    // if a degenerate/open unrounded shell ever yields 0, require +1 so a 0-volume rounded shell never certifies clean.
                    if (expSign == 0) expSign = 1;
                    int gid = shells.Count;
                    var idxs = localIdxs[s];
                    var sh = new CoupledShell {
                        MaterialId = m,
                        ExpectedSign = expSign,
                        FlatTris = new List<int>(idxs.Count),
                        SortedVerts = new List<int>()
                    };
                    for (int k = 0; k < idxs.Count; ++k) {
                        int li = idxs[k];
                        int flatTi = mFlat[li];
                        sh.FlatTris.Add(flatTi);
                        if (mBack[li]) shellBack[flatTi] = gid; else shellFront[flatTi] = gid;
                    }
                    shells.Add(sh);
                }
            }
            return shells;
        }

        internal static int compute_unrounded_shell_volume_sign(ExactMeshArrangement arr, List<Index3i> exactTris, bool forceExact = false)
        {
            if (exactTris.Count == 0) return 0;

            int originId = exactTris[0].a;
            var usedPts = new List<int>();
            var seenPt = new HashSet<int>();
            for (int k = 0; k < exactTris.Count; ++k) {
                Index3i t = exactTris[k];
                if (arr.ComparePoints(t.a, originId) < 0) originId = t.a;
                if (arr.ComparePoints(t.b, originId) < 0) originId = t.b;
                if (arr.ComparePoints(t.c, originId) < 0) originId = t.c;
                if (seenPt.Add(t.a)) usedPts.Add(t.a);
                if (seenPt.Add(t.b)) usedPts.Add(t.b);
                if (seenPt.Add(t.c)) usedPts.Add(t.c);
            }
            var points = new Dictionary<int, ExactPoint3>(usedPts.Count);
            foreach (int pid in usedPts) points[pid] = arr.Exact(pid);
            return exact_shell_volume_sign(points, usedPts, originId, exactTris, forceExact);
        }

        // the sign of the volume in a closed shell, exact. points: the exact point of each of its vertices (usedPts), originId: the one to sum from
        static int exact_shell_volume_sign(Dictionary<int, ExactPoint3> points, List<int> usedPts, int originId, List<Index3i> exactTris, bool forceExact)
        {
            ExactPoint3 origin = points[originId];

            long normExp = long.MinValue;
            var diffs = new Dictionary<int, (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den)>(usedPts.Count);
            for (int k = 0; k < usedPts.Count; ++k) {
                int pid = usedPts[k];
                ExactPoint3 ep = points[pid];
                BigInteger dx = ep.X * origin.W - origin.X * ep.W;
                BigInteger dy = ep.Y * origin.W - origin.Y * ep.W;
                BigInteger dz = ep.Z * origin.W - origin.Z * ep.W;
                BigInteger den = ep.W * origin.W;
                if (den.Sign < 0) { dx = -dx; dy = -dy; dz = -dz; den = -den; }
                diffs[pid] = (dx, dy, dz, den);
                long mx = Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dx)),
                          Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dy)), ExactPoint3.BitLength(BigInteger.Abs(dz))));
                if (mx > 0) {
                    long e = mx - ExactPoint3.BitLength(den) + 1;
                    if (e > normExp) normExp = e;
                }
            }
            if (normExp == long.MinValue) return 0;

            if (!forceExact) {
                int shiftExp = clamp_exp(-normExp);
                var ptIv = new Dictionary<int, ExactInterval3>(usedPts.Count);
                for (int k = 0; k < usedPts.Count; ++k) {
                    int pid = usedPts[k];
                    var d = diffs[pid];
                    ptIv[pid] = new ExactInterval3(
                        enclose_rational(d.dx, d.den, shiftExp),
                        enclose_rational(d.dy, d.den, shiftExp),
                        enclose_rational(d.dz, d.den, shiftExp));
                }
                ExactInterval v6Iv = ExactInterval.Of(0);
                for (int k = 0; k < exactTris.Count; ++k) {
                    Index3i t = exactTris[k];
                    ExactInterval3 p0 = ptIv[t.a], p1 = ptIv[t.b], p2 = ptIv[t.c];
                    v6Iv = v6Iv + p0.Dot((p1 - p0).Cross(p2 - p0));
                }
                if (v6Iv.Lo > 0.0) return 1;
                if (v6Iv.Hi < 0.0) return -1;
            }

            // Fallback (#2153 item 3, Lever 2): balanced pairwise ExactRational.Sum.
            var terms = new List<ExactRational>(exactTris.Count);
            for (int k = 0; k < exactTris.Count; ++k) {
                Index3i t = exactTris[k];
                var d0 = diffs[t.a]; var d1 = diffs[t.b]; var d2 = diffs[t.c];
                BigInteger tNum =
                    d0.dx * (d1.dy * d2.dz - d1.dz * d2.dy)
                    - d0.dy * (d1.dx * d2.dz - d1.dz * d2.dx)
                    + d0.dz * (d1.dx * d2.dy - d1.dy * d2.dx);
                if (!tNum.IsZero)
                    terms.Add(ExactRational.Create(tNum, d0.den * d1.den * d2.den));
            }
            return ExactRational.Sum(terms).Sign;
        }

        // ==================== Unified Defect Evaluator & Two-Layer Anti-Tunneling ====================

        static bool has_any_exact_degen(CoupledComplexState state, List<int> degenTris)
        {
            for (int i = 0; i < degenTris.Count; ++i)
                if (is_tri_degen_mode(state, degenTris[i], includeAreaFloor: false)) return true;
            return false;
        }

        static List<int> find_inverted_shells(CoupledComplexState state)
        {
            var inv = new List<int>();
            for (int s = 0; s < state.Shells.Count; ++s) {
                var sh = state.Shells[s];
                if (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign)
                    inv.Add(s);
            }
            return inv;
        }

        static List<int> find_inverted_shells_fresh(CoupledComplexState state)
        {
            var inv = new List<int>();
            for (int s = 0; s < state.Shells.Count; ++s) {
                var sh = state.Shells[s];
                if (sh.LiveTriCount > 0 && state.ShellVolumeSignFresh(sh) != sh.ExpectedSign)
                    inv.Add(s);
            }
            return inv;
        }

        static bool is_tri_degen_mode(CoupledComplexState state, int ti, bool includeAreaFloor)
        {
            Index3i t = state.Tris[ti];
            if (t.a == t.b || t.b == t.c || t.c == t.a) return true;
            Vector3d a = state.Pos[t.a], b = state.Pos[t.b], c = state.Pos[t.c];
            var tri = new Triangle3d(a, b, c);
            if (ExactTriangleIntersection.IsDegenerate(ref tri)) return true;
            return includeAreaFloor && is_area_degenerate_tri(a, b, c, state.AreaDiag[state.VComp[t.a]]);
        }

        internal struct NearTrisCache
        {
            public List<int> Ids;
            public List<Index3i> Idx;
            public List<Triangle3d> Tri;
            public List<AxisAlignedBox3d> Box;
            public List<bool> Exempt;
        }

        static NearTrisCache precompute_nearby_tris(CoupledComplexState state, List<int> nearby, HashSet<int> exemptTris)
        {
            int n = nearby.Count;
            var cache = new NearTrisCache {
                Ids = new List<int>(n), Idx = new List<Index3i>(n), Tri = new List<Triangle3d>(n),
                Box = new List<AxisAlignedBox3d>(n), Exempt = new List<bool>(n)
            };
            for (int q = 0; q < n; ++q) {
                int tj = nearby[q];
                if (state.TriDead != null && state.TriDead[tj]) continue;
                Index3i tB = state.Tris[tj];
                Vector3d ba = state.Pos[tB.a], bb = state.Pos[tB.b], bc = state.Pos[tB.c];
                var triB = new Triangle3d(ba, bb, bc);
                if (ExactTriangleIntersection.IsDegenerate(ref triB)) continue;
                var boxB = new AxisAlignedBox3d(ba); boxB.Contain(bb); boxB.Contain(bc);
                cache.Ids.Add(tj); cache.Idx.Add(tB); cache.Tri.Add(triB); cache.Box.Add(boxB);
                cache.Exempt.Add(exemptTris != null && exemptTris.Contains(tj));
            }
            return cache;
        }

        // Unified local defect evaluator: supports both full witness collection (hasTarget == false) and lossless
        // lexicographic early-abort against beatTarget (hasTarget == true) using precomputed nearby triangles.
        internal static DefectTuple evaluate_local_defects(
            CoupledComplexState state, bool includeAreaFloor,
            List<int> inc, List<int> shellsToCheck, NearTrisCache near,
            Triangle3d[] incTri, AxisAlignedBox3d[] incBox, bool[] incExactDeg,
            bool hasTarget, DefectTuple beatTarget, List<Index2i> crossWitnesses,
            int movedU = -1, Vector3d oldU = default(Vector3d), int movedV = -1, Vector3d oldV = default(Vector3d))
        {
            crossWitnesses?.Clear();
            var tup = new DefectTuple();
            int incCount = inc.Count;
            if (incCount == 0) return tup;

            // 1. Check InvShells first (highest lexicographic priority; O(1)/O(deg) incremental exact volume sign).
            for (int k = 0; k < shellsToCheck.Count; ++k) {
                var sh = state.Shells[shellsToCheck[k]];
                if (sh.LiveTriCount == 0) continue;
                int vSign = movedU >= 0
                    ? state.ShellVolumeSignAfterMove(sh, movedU, oldU, movedV, oldV)
                    : state.ShellVolumeSignCurrent(sh);
                if (vSign != sh.ExpectedSign) {
                    tup.InvShells++;
                    if (hasTarget && tup.InvShells > beatTarget.InvShells) return tup;
                }
            }
            bool sameInv = hasTarget && (tup.InvShells == beatTarget.InvShells);

            // 2. Incident degeneracies.
            for (int k = 0; k < incCount; ++k) {
                Index3i t = state.Tris[inc[k]];
                Vector3d pa = state.Pos[t.a], pb = state.Pos[t.b], pc = state.Pos[t.c];
                var tri = new Triangle3d(pa, pb, pc);
                bool exDeg = t.a == t.b || t.b == t.c || t.c == t.a || ExactTriangleIntersection.IsDegenerate(ref tri);
                incTri[k] = tri; incExactDeg[k] = exDeg;
                var b = new AxisAlignedBox3d(pa); b.Contain(pb); b.Contain(pc);
                incBox[k] = b;
                if (exDeg || (includeAreaFloor && is_area_degenerate_tri(pa, pb, pc, state.AreaDiag[state.VComp[t.a]]))) {
                    tup.Degen++;
                    if (sameInv && beatTarget.Shared3 == 0 && beatTarget.Crossings == 0 && tup.Degen >= beatTarget.Degen)
                        return tup;
                }
            }

            // 3. Double faces.
            for (int k = 0; k < incCount; ++k)
                for (int k2 = k + 1; k2 < incCount; ++k2) {
                    if (!shares_all_three(state.Tris[inc[k]], state.Tris[inc[k2]])) continue;
                    tup.Shared3++;
                    if (sameInv && tup.Shared3 > beatTarget.Shared3) return tup;
                }

            // 4. Crossings, up to so many that the position is no better: first those that no move ends, then the pairs that crossed at an earlier position, then
            // all others (the numbers do not depend on the order).
            PairOrder known = state.Pairs;
            int limit = int.MaxValue;
            if (sameInv && tup.Shared3 == beatTarget.Shared3)
                limit = tup.Degen >= beatTarget.Degen ? beatTarget.Crossings : beatTarget.Crossings + 1;
            for (int k = 0; k < incCount && known.Fixed.Count > 0; ++k)
                if (!incExactDeg[k]) tup.Crossings += known.FixedOf[k];
            if (tup.Crossings >= limit) return tup;
            for (int h = 0; h < known.Found.Count; ++h) {
                Index2i pair = known.Found[h];
                if (!crosses(state, pair.a, pair.b, inc, near, incTri, incBox, incExactDeg)) continue;
                known.MoveForward(h);
                if (++tup.Crossings >= limit) return tup;
            }
            // (nearby excludes the triangles of the moved vertices, so a double face with one is impossible)
            int nearCount = near.Idx.Count;
            for (int part = 0; part < 2; ++part)
                for (int k = 0; k < incCount; ++k) {
                    if (incExactDeg[k]) continue;
                    AxisAlignedBox3d bA = incBox[k];
                    int end = part == 0 ? incCount : incCount + nearCount;
                    for (int b = part == 0 ? k + 1 : incCount; b < end; ++b) {
                        if (!boxes_intersect(bA, part == 0 ? incBox[b] : near.Box[b - incCount]) || known.Contains(k, b)
                            || !crosses(state, k, b, inc, near, incTri, incBox, incExactDeg)) continue;
                        known.Add(k, b);
                        crossWitnesses?.Add(new Index2i(inc[k], part == 0 ? inc[b] : near.Ids[b - incCount]));
                        if (++tup.Crossings >= limit) return tup;
                    }
                }
            return tup;
        }

        // whether the incident triangle k crosses the incident triangle b, or from inc.Count on the nearby one b - inc.Count (double faces are counted on their own)
        static bool crosses(CoupledComplexState state, int k, int b, List<int> inc, NearTrisCache near, Triangle3d[] incTri, AxisAlignedBox3d[] incBox, bool[] incExactDeg)
        {
            if (incExactDeg[k]) return false;
            Index3i tA = state.Tris[inc[k]];
            int q = b - inc.Count;
            if (q >= 0) {
                Triangle3d other = near.Tri[q];
                return boxes_intersect(incBox[k], near.Box[q]) && TriangleTriangleFilter.IntersectsBeyondShared(tA, ref incTri[k], near.Idx[q], ref other);
            }
            Index3i tB = state.Tris[inc[b]];
            return !incExactDeg[b] && boxes_intersect(incBox[k], incBox[b]) && !shares_all_three(tA, tB)
                && TriangleTriangleFilter.IntersectsBeyondShared(tA, ref incTri[k], tB, ref incTri[b]);
        }

        static List<int> collect_nearby_for_verts(CoupledComplexState state, List<int> inc, int u, int v)
        {
            var box = new AxisAlignedBox3d(state.Pos[u]);
            if (v >= 0) box.Contain(state.Pos[v]);
            for (int vi = 0; vi < 2; ++vi) {
                int vid = vi == 0 ? u : v;
                if (vid < 0) continue;
                double d2 = state.VertD2(vid);
                if (d2 > 0 && is_finite(d2)) {
                    AxisAlignedBox3d db = expand_box(new AxisAlignedBox3d(state.OrigPos[vid]), d2);
                    box.Contain(db.Min); box.Contain(db.Max);
                }
            }
            for (int k = 0; k < inc.Count; ++k) {
                Index3i t = state.Tris[inc[k]];
                box.Contain(state.Pos[t.a]); box.Contain(state.Pos[t.b]); box.Contain(state.Pos[t.c]);
            }
            var qBuf = new List<int>(64);
            state.QueryTree(box, qBuf);
            var nearby = new List<int>(qBuf.Count);
            for (int q = 0; q < qBuf.Count; ++q) {
                int tj = qBuf[q];
                Index3i tB = state.Tris[tj];
                if (tB.a == u || tB.b == u || tB.c == u) continue;
                if (v >= 0 && (tB.a == v || tB.b == v || tB.c == v)) continue;
                nearby.Add(tj);
            }
            return nearby;
        }

        // Layer 1 Anti-Tunneling: exact swept-tetrahedron check against all non-exempt nearby triangles.
        // See docs/internal/design/EXACT_PARTITION_COUPLED_ROUNDING.md Theorem 3 for why excluding {id0, id1, idA, idB}
        // from point_in_closed_tet when id1 = keepV loses zero tunneling cases (shares_all_three + IntersectsBeyondShared).
        static bool passes_swept_antitunnel_single(
            CoupledComplexState state, int v, int destVid, Vector3d oldP, Vector3d newP, NearTrisCache near, bool lastOnly = false)
        {
            if (oldP.x == newP.x && oldP.y == newP.y && oldP.z == newP.z) return true;
            var inc = state.VertTris[v];
            if (inc == null || inc.Count == 0 || near.Idx.Count == 0) return true;
            for (int i = 0; i < (lastOnly ? 1 : inc.Count); ++i) {
                int k = swept_order(state, i, inc.Count);
                Index3i tA = state.Tris[inc[k]];
                int a = (tA.a == v) ? tA.b : (tA.b == v ? tA.c : tA.a);
                int b = (tA.a == v) ? tA.c : (tA.b == v ? tA.a : tA.b);
                if (destVid >= 0 && (a == destVid || b == destVid)) continue;
                if (!swept_tet_clear(state, v, destVid, a, b, oldP, newP, state.Pos[a], state.Pos[b], near))
                    return swept_reject(state, k);
            }
            return true;
        }

        static bool passes_swept_antitunnel_pair(
            CoupledComplexState state, int u, int v, Vector3d oldU, Vector3d newU, Vector3d oldV, Vector3d newV,
            List<int> incPair, NearTrisCache near, HashSet<int> incExempt, bool lastOnly = false)
        {
            var vOnlyAtOld = new NearTrisCache {
                Ids = new List<int>(), Idx = new List<Index3i>(), Tri = new List<Triangle3d>(),
                Box = new List<AxisAlignedBox3d>(), Exempt = new List<bool>()
            };
            var uOnlyAtNew = new NearTrisCache {
                Ids = new List<int>(), Idx = new List<Index3i>(), Tri = new List<Triangle3d>(),
                Box = new List<AxisAlignedBox3d>(), Exempt = new List<bool>()
            };
            for (int k = 0; k < incPair.Count; ++k) {
                int ti = incPair[k];
                if (incExempt != null && incExempt.Contains(ti)) continue;
                Index3i t = state.Tris[ti];
                bool hasU = (t.a == u || t.b == u || t.c == u);
                bool hasV = (t.a == v || t.b == v || t.c == v);
                if (hasV && !hasU) {
                    Vector3d pa = t.a == v ? oldV : state.Pos[t.a];
                    Vector3d pb = t.b == v ? oldV : state.Pos[t.b];
                    Vector3d pc = t.c == v ? oldV : state.Pos[t.c];
                    var tri = new Triangle3d(pa, pb, pc);
                    if (!ExactTriangleIntersection.IsDegenerate(ref tri)) {
                        var box = new AxisAlignedBox3d(pa); box.Contain(pb); box.Contain(pc);
                        vOnlyAtOld.Ids.Add(ti); vOnlyAtOld.Idx.Add(t); vOnlyAtOld.Tri.Add(tri);
                        vOnlyAtOld.Box.Add(box); vOnlyAtOld.Exempt.Add(false);
                    }
                } else if (hasU && !hasV) {
                    Vector3d pa = t.a == u ? newU : state.Pos[t.a];
                    Vector3d pb = t.b == u ? newU : state.Pos[t.b];
                    Vector3d pc = t.c == u ? newU : state.Pos[t.c];
                    var tri = new Triangle3d(pa, pb, pc);
                    if (!ExactTriangleIntersection.IsDegenerate(ref tri)) {
                        var box = new AxisAlignedBox3d(pa); box.Contain(pb); box.Contain(pc);
                        // Map u -> -1 so Step 2 shared-triangle swept tets (idA = -1 at newU) match shared vertex IDs.
                        Index3i mapped = new Index3i(t.a == u ? -1 : t.a, t.b == u ? -1 : t.b, t.c == u ? -1 : t.c);
                        uOnlyAtNew.Ids.Add(ti); uOnlyAtNew.Idx.Add(mapped); uOnlyAtNew.Tri.Add(tri);
                        uOnlyAtNew.Box.Add(box); uOnlyAtNew.Exempt.Add(false);
                    }
                }
            }

            if (near.Idx.Count == 0 && vOnlyAtOld.Idx.Count == 0 && uOnlyAtNew.Idx.Count == 0) return true;
            for (int i = 0; i < (lastOnly ? 1 : incPair.Count); ++i) {
                int k = swept_order(state, i, incPair.Count);
                Index3i tA = state.Tris[incPair[k]];
                bool hasU = (tA.a == u || tA.b == u || tA.c == u);
                bool hasV = (tA.a == v || tA.b == v || tA.c == v);
                if (hasU && !hasV) {
                    int a = (tA.a == u) ? tA.b : (tA.b == u ? tA.c : tA.a);
                    int b = (tA.a == u) ? tA.c : (tA.b == u ? tA.a : tA.b);
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, u, -1, a, b, oldU, newU, state.Pos[a], state.Pos[b], near)) return swept_reject(state, k);
                    if (vOnlyAtOld.Idx.Count > 0 && !swept_tet_clear(state, u, -1, a, b, oldU, newU, state.Pos[a], state.Pos[b], vOnlyAtOld)) return swept_reject(state, k);
                } else if (hasV && !hasU) {
                    int a = (tA.a == v) ? tA.b : (tA.b == v ? tA.c : tA.a);
                    int b = (tA.a == v) ? tA.c : (tA.b == v ? tA.a : tA.b);
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, v, -2, a, b, oldV, newV, state.Pos[a], state.Pos[b], near)) return swept_reject(state, k);
                    if (uOnlyAtNew.Idx.Count > 0 && !swept_tet_clear(state, v, -2, a, b, oldV, newV, state.Pos[a], state.Pos[b], uOnlyAtNew)) return swept_reject(state, k);
                } else if (hasU && hasV) {
                    int w = tA.a ^ tA.b ^ tA.c ^ u ^ v;
                    Vector3d pw = state.Pos[w];
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, u, -1, v, w, oldU, newU, oldV, pw, near)) return swept_reject(state, k);
                    if (vOnlyAtOld.Idx.Count > 0 && !swept_tet_clear(state, u, -1, v, w, oldU, newU, oldV, pw, vOnlyAtOld)) return swept_reject(state, k);
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, v, -2, -1, w, oldV, newV, newU, pw, near)) return swept_reject(state, k);
                    if (uOnlyAtNew.Idx.Count > 0 && !swept_tet_clear(state, v, -2, -1, w, oldV, newV, newU, pw, uOnlyAtNew)) return swept_reject(state, k);
                }
            }
            return true;
        }

        // The order in which the sweeps go through the incident triangles: the one whose sweep was rejected last comes first. While a corner is tried at place after
        // place it is mostly the same one, so the callers ask for it alone (lastOnly) before they count the defects of a place, and a place it rejects costs one
        // sweep in place of all of them (hundreds, against thousands of nearby triangles). A place is taken only if it is better and no sweep is
        // rejected, so neither the order nor which of the two is asked first changes the place taken.
        internal static int swept_order(CoupledComplexState state, int i, int count)
        {
            int first = state.LastSweptReject;
            if (first < 0 || first >= count) return i;
            return i == 0 ? first : (i <= first ? i - 1 : i);
        }

        static bool swept_reject(CoupledComplexState state, int k)
        {
            if (!state.ForgetSweepForTest) state.LastSweptReject = k;
            return false;
        }

        // Direct internal entry point for unit-testing swept-tetrahedron tunneling rejection.
        internal static bool TestSweptTetClear(
            int id0, int id1, int idA, int idB,
            Vector3d p0, Vector3d p1, Vector3d pa, Vector3d pb,
            Index3i tB, Triangle3d triB)
        {
            var boxB = new AxisAlignedBox3d(triB.V0); boxB.Contain(triB.V1); boxB.Contain(triB.V2);
            var near = new NearTrisCache {
                Ids = new List<int> { 0 }, Idx = new List<Index3i> { tB }, Tri = new List<Triangle3d> { triB },
                Box = new List<AxisAlignedBox3d> { boxB }, Exempt = new List<bool> { false }
            };
            return swept_tet_clear(null, id0, id1, idA, idB, p0, p1, pa, pb, near);
        }

        // Direct internal entry point for unit-testing Layer 2 shell-based cross-material nesting audit.
        internal static bool TestAuditCrossMaterialNesting(
            Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys)
        {
            return audit_cross_material_nesting(pos, tris, sheets, sheetKeys);
        }

        // Direct internal entry point for unit-testing complex-aware edge collapse gates (including ShellCollapseKeepsVolume).
        internal bool TestTryCollapse(
            Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys,
            int dtIdx, int shellMatId, int expectedSign, double compDiag)
        {
            int nV = pos.Length;
            int nT = tris.Length;
            var vComp = new int[nV];
            var shellBack = new int[nT];
            var shellFront = new int[nT];
            for (int ti = 0; ti < nT; ++ti) {
                Index2i sk = sheetKeys[sheets[ti]];
                shellBack[ti] = sk.a == shellMatId ? 0 : -1;
                shellFront[ti] = sk.b == shellMatId ? 0 : -1;
            }
            var sh = new CoupledShell {
                MaterialId = shellMatId,
                ExpectedSign = expectedSign,
                FlatTris = new List<int>(nT),
                SortedVerts = new List<int>(nV)
            };
            double maxAbs = 0.0;
            for (int v = 0; v < nV; ++v) {
                maxAbs = MathUtil.MaxExact(maxAbs, MathUtil.MaxExact(Math.Abs(pos[v].x), MathUtil.MaxExact(Math.Abs(pos[v].y), Math.Abs(pos[v].z))));
            }
            var state = new CoupledComplexState {
                Owner = this,
                Pos = (Vector3d[])pos.Clone(),
                OrigPos = (Vector3d[])pos.Clone(),
                VComp = vComp,
                CompMaxAbs = new[] { maxAbs },
                CompDiag = new[] { compDiag },
                AreaDiag = new[] { compDiag },
                MergedVerts = new List<int>[nV],
                Tris = (Index3i[])tris.Clone(),
                Sheets = (int[])sheets.Clone(),
                SheetKeys = sheetKeys,
                ShellBack = shellBack,
                ShellFront = shellFront,
                Shells = new List<CoupledShell> { sh }
            };
            state.RebuildAdjacencyAndTree();
            var queryBuf = new List<int>(32);
            var worklist = new Queue<int>();
            var inQueue = new bool[nT];
            return try_complex_aware_edge_collapse(state, dtIdx, queryBuf, worklist, inQueue);
        }

        static bool swept_tet_clear(
            CoupledComplexState state, int id0, int id1, int idA, int idB,
            Vector3d p0, Vector3d p1, Vector3d pa, Vector3d pb, NearTrisCache near)
        {
            if (p0.x == p1.x && p0.y == p1.y && p0.z == p1.z) return true;
            var tetBox = new AxisAlignedBox3d(p0);
            tetBox.Contain(p1); tetBox.Contain(pa); tetBox.Contain(pb);
            int tetOrient = ExactPredicates.Orient3d(p0, p1, pa, pb);

            var sideA = new Triangle3d(p0, p1, pa);
            var sideB = new Triangle3d(p0, p1, pb);
            bool sideADeg = ExactTriangleIntersection.IsDegenerate(ref sideA);
            bool sideBDeg = ExactTriangleIntersection.IsDegenerate(ref sideB);
            var idxSideA = new Index3i(id0, id1, idA);
            var idxSideB = new Index3i(id0, id1, idB);

            int nearCount = near.Idx.Count;
            for (int q = 0; q < nearCount; ++q) {
                if (near.Exempt != null && near.Exempt[q]) continue;
                if (!boxes_intersect(tetBox, near.Box[q])) continue;
                Index3i tB = near.Idx[q];
                Triangle3d triB = near.Tri[q];

                if ((!sideADeg && TriangleTriangleFilter.IntersectsBeyondShared(idxSideA, ref sideA, tB, ref triB))
                    || (!sideBDeg && TriangleTriangleFilter.IntersectsBeyondShared(idxSideB, ref sideB, tB, ref triB))) {
                    if (state != null) state.AntiTunnelRejects++;
                    return false;
                }
                if (tetOrient != 0) {
                    if ((tB.a != id0 && tB.a != id1 && tB.a != idA && tB.a != idB && point_in_closed_tet(triB.V0, p0, p1, pa, pb, tetOrient))
                        || (tB.b != id0 && tB.b != id1 && tB.b != idA && tB.b != idB && point_in_closed_tet(triB.V1, p0, p1, pa, pb, tetOrient))
                        || (tB.c != id0 && tB.c != id1 && tB.c != idA && tB.c != idB && point_in_closed_tet(triB.V2, p0, p1, pa, pb, tetOrient))) {
                        if (state != null) state.AntiTunnelRejects++;
                        return false;
                    }
                }
            }
            return true;
        }

        static bool point_in_closed_tet(Vector3d p, Vector3d a, Vector3d b, Vector3d c, Vector3d d, int tetOrient)
        {
            int s0 = ExactPredicates.Orient3d(a, b, c, p);
            if (s0 != 0 && s0 != tetOrient) return false;
            int s1 = ExactPredicates.Orient3d(b, a, d, p);
            if (s1 != 0 && s1 != tetOrient) return false;
            int s2 = ExactPredicates.Orient3d(c, b, d, p);
            if (s2 != 0 && s2 != tetOrient) return false;
            int s3 = ExactPredicates.Orient3d(a, c, d, p);
            return s3 == 0 || s3 == tetOrient;
        }

        static HashSet<int> build_exempt_tris(CoupledComplexState state, List<Index2i> initialCrossWit, List<int> trisToCheck)
        {
            var exempt = new HashSet<int>();
            if (initialCrossWit != null) {
                for (int i = 0; i < initialCrossWit.Count; ++i) {
                    exempt.Add(initialCrossWit[i].a);
                    exempt.Add(initialCrossWit[i].b);
                }
            }
            var shellStatus = new byte[state.Shells.Count];
            for (int q = 0; q < trisToCheck.Count; ++q) {
                int tj = trisToCheck[q];
                int sb = state.ShellBack[tj], sf = state.ShellFront[tj];
                if (sb >= 0 && shellStatus[sb] == 0) {
                    var sh = state.Shells[sb];
                    shellStatus[sb] = (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign) ? (byte)2 : (byte)1;
                }
                if (sf >= 0 && shellStatus[sf] == 0) {
                    var sh = state.Shells[sf];
                    shellStatus[sf] = (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign) ? (byte)2 : (byte)1;
                }
                if ((sb >= 0 && shellStatus[sb] == 2) || (sf >= 0 && shellStatus[sf] == 2))
                    exempt.Add(tj);
            }
            return exempt;
        }

        static void track_min_exp_vec(Vector3d p, ref int minExp, ref bool any)
        {
            track_min_exp_coord(p.x, ref minExp, ref any);
            track_min_exp_coord(p.y, ref minExp, ref any);
            track_min_exp_coord(p.z, ref minExp, ref any);
        }

        static void track_min_exp_coord(double v, ref int minExp, ref bool any)
        {
            if (v == 0.0) return;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero) {
                if (!any || e < minExp) minExp = e;
                any = true;
            }
        }

        static BigInteger coord_to_int(double v, int minExp)
        {
            if (v == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            return m.IsZero ? BigInteger.Zero : (m << (e - minExp));
        }

        // Exact SoS sign of Orient2d((py, pz), (qy, qz), (eps, eps^2)) for infinitesimal 0 < eps^2 << eps << 1.
        static int sos_yz_edge_sign(BigInteger py, BigInteger pz, BigInteger qy, BigInteger qz)
        {
            int s = (py * qz - pz * qy).Sign;
            if (s != 0) return s;
            s = (pz - qz).Sign;
            if (s != 0) return s;
            return (qy - py).Sign;
        }

        // S2: Exact rational barycentre c = (pos[t.a] + pos[t.b] + pos[t.c]) / 3 +X perturbed ray-parity test
        // against shell triangles using exact BigInteger arithmetic (zero double rounding of the sample point).
        static bool try_exact_barycentre_ray_parity(Vector3d[] pos, Index3i sampleTri, ShellWalls shell, out int hits)
        {
            hits = 0;
            Vector3d pa = pos[sampleTri.a], pb = pos[sampleTri.b], pc = pos[sampleTri.c];
            foreach (int i in shell.AheadOf(box_of(sampleTri, pos))) {
                Index3i qt = shell.Tris[i];
                Vector3d qa = pos[qt.a], qb = pos[qt.b], qc = pos[qt.c];

                int minExp = 0;
                bool any = false;
                track_min_exp_vec(pa, ref minExp, ref any);
                track_min_exp_vec(pb, ref minExp, ref any);
                track_min_exp_vec(pc, ref minExp, ref any);
                track_min_exp_vec(qa, ref minExp, ref any);
                track_min_exp_vec(qb, ref minExp, ref any);
                track_min_exp_vec(qc, ref minExp, ref any);
                if (!any) return false;

                BigInteger sx = coord_to_int(pa.x, minExp) + coord_to_int(pb.x, minExp) + coord_to_int(pc.x, minExp);
                BigInteger sy = coord_to_int(pa.y, minExp) + coord_to_int(pb.y, minExp) + coord_to_int(pc.y, minExp);
                BigInteger sz = coord_to_int(pa.z, minExp) + coord_to_int(pb.z, minExp) + coord_to_int(pc.z, minExp);

                BigInteger ax = 3 * coord_to_int(qa.x, minExp) - sx;
                BigInteger ay = 3 * coord_to_int(qa.y, minExp) - sy;
                BigInteger az = 3 * coord_to_int(qa.z, minExp) - sz;
                BigInteger bx = 3 * coord_to_int(qb.x, minExp) - sx;
                BigInteger by = 3 * coord_to_int(qb.y, minExp) - sy;
                BigInteger bz = 3 * coord_to_int(qb.z, minExp) - sz;
                BigInteger cx = 3 * coord_to_int(qc.x, minExp) - sx;
                BigInteger cy = 3 * coord_to_int(qc.y, minExp) - sy;
                BigInteger cz = 3 * coord_to_int(qc.z, minExp) - sz;

                BigInteger ux = bx - ax, uy = by - ay, uz = bz - az;
                BigInteger vx = cx - ax, vy = cy - ay, vz = cz - az;
                BigInteger nx = uy * vz - uz * vy;
                BigInteger ny = uz * vx - ux * vz;
                BigInteger nz = ux * vy - uy * vx;
                if (nx.IsZero && ny.IsZero && nz.IsZero) continue;

                BigInteger planeVal = nx * ax + ny * ay + nz * az;
                if (nx.IsZero) {
                    if (planeVal.IsZero) {
                        // Exact barycentre lies on supporting plane of an X-parallel triangle: check closed 2D containment.
                        BigInteger e0, e1, e2;
                        int domSign;
                        if (BigInteger.Abs(ny) >= BigInteger.Abs(nz)) {
                            domSign = ny.Sign;
                            e0 = az * bx - ax * bz; e1 = bz * cx - bx * cz; e2 = cz * ax - cx * az;
                        } else {
                            domSign = nz.Sign;
                            e0 = ax * by - ay * bx; e1 = bx * cy - by * cx; e2 = cx * ay - cy * ax;
                        }
                        if (e0.Sign * domSign >= 0 && e1.Sign * domSign >= 0 && e2.Sign * domSign >= 0)
                            return false; // AtOrigin
                    }
                    continue;
                }

                int nxSign = nx.Sign;
                if (planeVal.IsZero) {
                    BigInteger e0 = ay * bz - az * by;
                    BigInteger e1 = by * cz - bz * cy;
                    BigInteger e2 = cy * az - cz * ay;
                    if (e0.Sign * nxSign >= 0 && e1.Sign * nxSign >= 0 && e2.Sign * nxSign >= 0)
                        return false; // AtOrigin
                }

                if (sos_yz_edge_sign(ay, az, by, bz) == nxSign &&
                    sos_yz_edge_sign(by, bz, cy, cz) == nxSign &&
                    sos_yz_edge_sign(cy, cz, ay, az) == nxSign) {
                    if (planeVal.Sign * nxSign > 0)
                        hits++;
                }
            }
            return true;
        }

        // Layer 2 Final Cross-Material Non-Overlap Audit: partitions each material m1 into closed 2-manifold shells
        // (matching audit_rounded_orientations so pinch-connected shells are never merged) and verifies that for every
        // distinct material m2 != m1, no shell of m1 lies strictly inside m2 (exact ray parity on off-boundary vertices,
        // with exact rational triangle barycentre fallback and conservative refusal if uncertifiable).
        static bool audit_cross_material_nesting(Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys)
        {
            if (tris.Length == 0 || sheetKeys.Count == 0) return true;
            var matList = collect_sorted_materials(sheetKeys);
            int nm = matList.Count;
            if (nm <= 1) return true;

            var matToIdx = new Dictionary<int, int>(nm);
            var matTris = new List<Index3i>[nm];
            var matOtherMat = new List<int>[nm];
            var matWalls = new ShellWalls[nm];
            var matBoxes = new AxisAlignedBox3d[nm];
            for (int mi = 0; mi < nm; ++mi) {
                matToIdx[matList[mi]] = mi;
                matTris[mi] = new List<Index3i>();
                matOtherMat[mi] = new List<int>();
                matWalls[mi] = new ShellWalls(pos, matTris[mi]);
                matBoxes[mi] = AxisAlignedBox3d.Empty;
            }
            for (int ti = 0; ti < tris.Length; ++ti) {
                Index2i sk = sheetKeys[sheets[ti]];
                Index3i t = tris[ti];
                if (sk.a > 0) {
                    int mi = matToIdx[sk.a];
                    matTris[mi].Add(t); matOtherMat[mi].Add(sk.b);
                    matBoxes[mi].Contain(pos[t.a]); matBoxes[mi].Contain(pos[t.b]); matBoxes[mi].Contain(pos[t.c]);
                }
                if (sk.b > 0) {
                    int mi = matToIdx[sk.b];
                    matTris[mi].Add(new Index3i(t.a, t.c, t.b)); matOtherMat[mi].Add(sk.a);
                    matBoxes[mi].Contain(pos[t.a]); matBoxes[mi].Contain(pos[t.b]); matBoxes[mi].Contain(pos[t.c]);
                }
            }

            var groupList = new List<int>();
            for (int m1i = 0; m1i < nm; ++m1i) {
                var m1Tris = matTris[m1i];
                var m1Other = matOtherMat[m1i];
                int nT1 = m1Tris.Count;
                if (nT1 == 0) continue;

                // Split m1 into closed 2-manifold shells via half-edge & exact radial pairing (never merging pinch vertices).
                var triParent = new int[nT1];
                for (int i = 0; i < nT1; ++i) triParent[i] = i;
                long[] edgeKeys; int[] edgeTri;
                ExactMeshEdgeGroups.GroupEdges(nT1, (t) => m1Tris[t], out edgeKeys, out edgeTri);
                for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                    long key = edgeKeys[g0];
                    g1 = g0 + 1;
                    while (g1 < edgeKeys.Length && edgeKeys[g1] == key) g1++;
                    int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                    groupList.Clear();
                    for (int g = g0; g < g1; ++g)
                        if (groupList.Count == 0 || groupList[groupList.Count - 1] != edgeTri[g])
                            groupList.Add(edgeTri[g]);
                    if (groupList.Count == 2) {
                        int ta = groupList[0], tb = groupList[1];
                        if (tri_runs(m1Tris[ta], u, v) != tri_runs(m1Tris[tb], u, v))
                            uf_union(triParent, ta, tb);
                    } else if (groupList.Count > 2) {
                        pair_nonmanifold_shell_edge(pos, m1Tris, groupList, u, v, triParent);
                    }
                }

                var rootToShell = new Dictionary<int, List<int>>();
                var shellRoots = new List<int>();
                for (int i = 0; i < nT1; ++i) {
                    int r = uf_find(triParent, i);
                    List<int> lst;
                    if (!rootToShell.TryGetValue(r, out lst)) {
                        lst = new List<int>();
                        rootToShell[r] = lst;
                        shellRoots.Add(r);
                    }
                    lst.Add(i);
                }

                for (int si = 0; si < shellRoots.Count; ++si) {
                    var sTris = rootToShell[shellRoots[si]];
                    var sBox = AxisAlignedBox3d.Empty;
                    for (int k = 0; k < sTris.Count; ++k) {
                        Index3i t = m1Tris[sTris[k]];
                        sBox.Contain(pos[t.a]); sBox.Contain(pos[t.b]); sBox.Contain(pos[t.c]);
                    }
                    for (int m2i = 0; m2i < nm; ++m2i) {
                        if (m2i == m1i || !boxes_intersect(sBox, matBoxes[m2i])) continue;
                        int m2Id = matList[m2i];
                        bool tested = false;
                        bool hasOffBoundaryGeometry = false;
                        var seen = new HashSet<int>();
                        for (int k = 0; k < sTris.Count && !tested; ++k) {
                            Index3i t = m1Tris[sTris[k]];
                            for (int corner = 0; corner < 3; ++corner) {
                                int gv = corner == 0 ? t.a : (corner == 1 ? t.b : t.c);
                                if (!seen.Add(gv) || matWalls[m2i].Corners.Contains(gv)) continue;
                                hasOffBoundaryGeometry = true;
                                Vector3d p = pos[gv];
                                if (!box_contains(matBoxes[m2i], p)) { tested = true; break; }
                                int hits;
                                if (try_exact_ray_parity(pos, p, matWalls[m2i], out hits)) {
                                    if ((hits & 1) == 1) return false;
                                    tested = true;
                                    break;
                                }
                            }
                        }
                        // Fallback when every vertex of the shell lies on ∂m2: test exact rational barycentres
                        // (pos[a] + pos[b] + pos[c]) / 3 of triangles not on sheet (m1, m2).
                        if (!tested) {
                            for (int k = 0; k < sTris.Count && !tested; ++k) {
                                int idx = sTris[k];
                                if (m1Other[idx] == m2Id) continue;
                                hasOffBoundaryGeometry = true;
                                Index3i t = m1Tris[idx];
                                int hits;
                                if (try_exact_barycentre_ray_parity(pos, t, matWalls[m2i], out hits)) {
                                    if ((hits & 1) == 1) return false;
                                    tested = true;
                                    break;
                                }
                            }
                        }
                        if (hasOffBoundaryGeometry && !tested)
                            return false;
                    }
                }
            }
            return true;
        }
    }
}
