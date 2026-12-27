using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // per-sheet manifold meshes and the bounds of the rounding
    public sealed partial class ExactMeshPartition
    {
        static void mark_vert_sheet(int[] firstSheet, bool[] isSeam, int gv, int s)
        {
            if (firstSheet[gv] < 0) firstSheet[gv] = s;
            else if (firstSheet[gv] != s) isSeam[gv] = true;
        }

        static double largest_component_diag(DMesh3 mesh)
        {
            if (mesh.TriangleCount == 0)
                return 0;
            int maxV = mesh.MaxVertexID;
            int maxT = mesh.MaxTriangleID;
            var parent = new int[maxV];
            for (int v = 0; v < maxV; ++v) parent[v] = v;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!mesh.IsTriangle(tid)) continue;
                Index3i t = mesh.GetTriangle(tid);
                uf_union(parent, t.a, t.b);
                uf_union(parent, t.a, t.c);
            }
            var rootToComp = new int[maxV];
            for (int v = 0; v < maxV; ++v) rootToComp[v] = -1;
            int nComp = 0;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!mesh.IsTriangle(tid)) continue;
                int r = uf_find(parent, mesh.GetTriangle(tid).a);
                if (rootToComp[r] < 0) rootToComp[r] = nComp++;
            }
            var boxes = new AxisAlignedBox3d[nComp];
            for (int c = 0; c < nComp; ++c) boxes[c] = AxisAlignedBox3d.Empty;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!mesh.IsTriangle(tid)) continue;
                Index3i t = mesh.GetTriangle(tid);
                int c = rootToComp[uf_find(parent, t.a)];
                boxes[c].Contain(mesh.GetVertex(t.a));
                boxes[c].Contain(mesh.GetVertex(t.b));
                boxes[c].Contain(mesh.GetVertex(t.c));
            }
            double best = 0;
            for (int c = 0; c < nComp; ++c) {
                double d = box_diag(boxes[c]);
                if (d > best) best = d;
            }
            return best;
        }

        // Builds a strictly 2-manifold DMesh3 for a single interface sheet, splitting any self-contact non-manifold
        // edges (paired via ExactMeshBoolean.radial_order) and bowtie pinch vertices deterministically.
        static DMesh3 build_manifold_sheet_mesh(
            ExactMeshArrangement arr,
            List<Index3i> exactTris,
            List<Index3i> globalTris,
            Vector3d[] origPos,
            bool[] isSeamGlobal,
            out List<int> localToGlobal,
            out bool[] localFixed,
            out int[] localTriToInputIdx)
        {
            int nT = globalTris.Count;
            var slotParent = new int[3 * nT];
            for (int i = 0; i < slotParent.Length; ++i) slotParent[i] = i;

            long[] edgeKeys;
            int[] edgeTri;
            ExactMeshEdgeGroups.GroupEdges(nT, (t) => globalTris[t], out edgeKeys, out edgeTri);

            var nmSelfSeam = new HashSet<int>();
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
                    bool da = tri_runs(globalTris[ta], u, v);
                    bool db = tri_runs(globalTris[tb], u, v);
                    if (da != db) {
                        uf_union(slotParent, slot_of(globalTris[ta], ta, u), slot_of(globalTris[tb], tb, u));
                        uf_union(slotParent, slot_of(globalTris[ta], ta, v), slot_of(globalTris[tb], tb, v));
                    } else {
                        nmSelfSeam.Add(u); nmSelfSeam.Add(v);
                    }
                } else if (groupList.Count > 2) {
                    nmSelfSeam.Add(u); nmSelfSeam.Add(v);
                    // Pair opposing wedges around the exact edge using radial_order (matching ExactMeshBoolean.pair_around_edge).
                    int eu = exact_corner_for_global(exactTris[groupList[0]], globalTris[groupList[0]], u);
                    int ev = exact_corner_for_global(exactTris[groupList[0]], globalTris[groupList[0]], v);
                    var ro = ExactMeshBoolean.radial_order(arr, exactTris, groupList, eu, ev, false);
                    var used = new bool[ro.Pieces.Length];
                    int cLen = ro.Pieces.Length;
                    for (int k = 0; k < cLen; ++k) {
                        if (ro.Direction[k] <= 0 || used[k]) continue;
                        int prev = (k - 1 + cLen) % cLen;
                        if (ro.Direction[prev] < 0 && !used[prev]) {
                            int ta = ro.Pieces[k], tb = ro.Pieces[prev];
                            uf_union(slotParent, slot_of(globalTris[ta], ta, u), slot_of(globalTris[tb], tb, u));
                            uf_union(slotParent, slot_of(globalTris[ta], ta, v), slot_of(globalTris[tb], tb, v));
                            used[k] = true; used[prev] = true;
                        }
                    }
                }
            }

            var mesh = DMesh3.WithoutNormals();
            var l2g = new List<int>();
            var rootToLocal = new int[3 * nT];
            for (int i = 0; i < rootToLocal.Length; ++i) rootToLocal[i] = -1;

            int GetLocal(int slot, int gv)
            {
                int r = uf_find(slotParent, slot);
                int lv = rootToLocal[r];
                if (lv < 0) {
                    lv = mesh.AppendVertex(origPos[gv]);
                    rootToLocal[r] = lv;
                    while (l2g.Count <= lv) l2g.Add(-1);
                    l2g[lv] = gv;
                }
                return lv;
            }

            var triToIdxList = new List<int>(nT);
            for (int t = 0; t < nT; ++t) {
                Index3i gt = globalTris[t];
                int la = GetLocal(3 * t, gt.a);
                int lb = GetLocal(3 * t + 1, gt.b);
                int lc = GetLocal(3 * t + 2, gt.c);
                int tid = mesh.AppendTriangle(la, lb, lc);
                if (tid < 0) {
                    // Fallback: duplicate fresh vertices for this triangle so AppendTriangle always succeeds.
                    la = mesh.AppendVertex(origPos[gt.a]); l2g.Add(gt.a);
                    lb = mesh.AppendVertex(origPos[gt.b]); l2g.Add(gt.b);
                    lc = mesh.AppendVertex(origPos[gt.c]); l2g.Add(gt.c);
                    nmSelfSeam.Add(gt.a); nmSelfSeam.Add(gt.b); nmSelfSeam.Add(gt.c);
                    tid = mesh.AppendTriangle(la, lb, lc);
                }
                while (triToIdxList.Count <= tid) triToIdxList.Add(-1);
                triToIdxList[tid] = t;
            }

            // Split any bowtie/pinch vertices cleanly (marking split vertices fixed so seam conformality is preserved).
            int beforeSplitV = mesh.MaxVertexID;
            ExactMeshBoolean.split_bowties(mesh, l2g);
            var globalUseCount = new Dictionary<int, int>(l2g.Count);
            for (int lv = 0; lv < l2g.Count; ++lv) {
                int gv = l2g[lv];
                if (gv < 0) continue;
                int cnt;
                globalUseCount.TryGetValue(gv, out cnt);
                globalUseCount[gv] = cnt + 1;
            }
            var bowtieGlobals = new HashSet<int>();
            for (int lv = beforeSplitV; lv < l2g.Count; ++lv)
                if (l2g[lv] >= 0) bowtieGlobals.Add(l2g[lv]);

            localToGlobal = l2g;
            localFixed = new bool[mesh.MaxVertexID];
            for (int lv = 0; lv < localFixed.Length; ++lv) {
                int gv = lv < l2g.Count ? l2g[lv] : -1;
                if (gv >= 0 && (isSeamGlobal[gv] || nmSelfSeam.Contains(gv) || bowtieGlobals.Contains(gv)
                    || (globalUseCount.TryGetValue(gv, out int useCnt) && useCnt > 1)))
                    localFixed[lv] = true;
            }
            localTriToInputIdx = triToIdxList.ToArray();
            return mesh;
        }

        static bool tri_runs(Index3i t, int u, int v)
        {
            return (t.a == u && t.b == v) || (t.b == u && t.c == v) || (t.c == u && t.a == v);
        }

        static int slot_of(Index3i t, int tid, int v)
        {
            return 3 * tid + (t.a == v ? 0 : (t.b == v ? 1 : 2));
        }

        static int exact_corner_for_global(Index3i et, Index3i gt, int gv)
        {
            return gt.a == gv ? et.a : (gt.b == gv ? et.b : et.c);
        }

        static TriangleBoxTree build_tri_tree(Vector3d[] pos, Index3i[] tris)
        {
            var boxes = new List<AxisAlignedBox3d>(tris.Length);
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                var b = new AxisAlignedBox3d(pos[t.a]);
                b.Contain(pos[t.b]);
                b.Contain(pos[t.c]);
                boxes.Add(b);
            }
            return new TriangleBoxTree(boxes);
        }

        // Builds a TriangleBoxTree where each triangle's box around origPos (and current workPos) is padded by the
        // maximum Policy R2 displacement bound D2 of its three vertices so vertex moves within D2 need zero tree rebuilds.
        TriangleBoxTree build_padded_tri_tree(Vector3d[] workPos, Vector3d[] origPos, int[] vComp, double[] compMaxAbs, double[] compDiag, Index3i[] tris)
        {
            var boxes = new List<AxisAlignedBox3d>(tris.Length);
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                var b = new AxisAlignedBox3d(origPos[t.a]);
                b.Contain(origPos[t.b]);
                b.Contain(origPos[t.c]);
                b.Contain(workPos[t.a]);
                b.Contain(workPos[t.b]);
                b.Contain(workPos[t.c]);
                double dA = vert_d2_bound(t.a, vComp, compMaxAbs, compDiag);
                double dB = vert_d2_bound(t.b, vComp, compMaxAbs, compDiag);
                double dC = vert_d2_bound(t.c, vComp, compMaxAbs, compDiag);
                double pad = MathUtil.MaxExact(dA, MathUtil.MaxExact(dB, dC));
                if (pad > 0 && is_finite(pad))
                    b = expand_box(b, pad);
                boxes.Add(b);
            }
            return new TriangleBoxTree(boxes);
        }

        static AxisAlignedBox3d expand_box(AxisAlignedBox3d b, double pad)
        {
            return new AxisAlignedBox3d(
                new Vector3d(b.Min.x - pad, b.Min.y - pad, b.Min.z - pad),
                new Vector3d(b.Max.x + pad, b.Max.y + pad, b.Max.z + pad));
        }

        static bool boxes_intersect(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && a.Max.x >= b.Min.x
                && a.Min.y <= b.Max.y && a.Max.y >= b.Min.y
                && a.Min.z <= b.Max.z && a.Max.z >= b.Min.z;
        }

        static bool box_contains(AxisAlignedBox3d b, Vector3d p)
        {
            return p.x >= b.Min.x && p.x <= b.Max.x
                && p.y >= b.Min.y && p.y <= b.Max.y
                && p.z >= b.Min.z && p.z <= b.Max.z;
        }

        double vert_d2_bound(int v, int[] vComp, double[] compMaxAbs, double[] compDiag)
        {
            int c = vComp[v];
            double d = compDiag[c];
            double rel = (RoundingMaxDisplacement > 0 && d > 0 && is_finite(d))
                ? RoundingMaxDisplacement * d
                : 0.0;
            return MathUtil.MaxExact(rel, 256.0 * ulp_exact(compMaxAbs[c]));
        }

        // Certified hard cap ||cand - orig||_exact <= cap via outward-rounded ExactInterval (power-of-two rescaled on extreme scales).
        static bool within_hard_cap(Vector3d cand, Vector3d orig, double cap)
        {
            if (!(cap >= 0) || !is_finite(cap))
                return false;
            if (cand.x == orig.x && cand.y == orig.y && cand.z == orig.z)
                return true;
            if (cap == 0)
                return false;
            ExactInterval dx = ExactInterval.Of(cand.x) - ExactInterval.Of(orig.x);
            ExactInterval dy = ExactInterval.Of(cand.y) - ExactInterval.Of(orig.y);
            ExactInterval dz = ExactInterval.Of(cand.z) - ExactInterval.Of(orig.z);
            ExactInterval dist2 = dx * dx + dy * dy + dz * dz;
            ExactInterval cap2 = ExactInterval.Of(cap) * ExactInterval.Of(cap);
            if (!double.IsInfinity(dist2.Hi) && !double.IsInfinity(cap2.Lo) && dist2.Hi > 0 && cap2.Lo > 0)
                return dist2.Hi <= cap2.Lo;
            double m = MathUtil.MaxExact(Math.Abs(cand.x - orig.x), MathUtil.MaxExact(Math.Abs(cand.y - orig.y), Math.Abs(cand.z - orig.z)));
            if (!is_finite(m)) {
                ExactInterval mx = ExactInterval.Of(MathUtil.MaxExact(Math.Abs(dx.Lo), Math.Abs(dx.Hi)));
                ExactInterval my = ExactInterval.Of(MathUtil.MaxExact(Math.Abs(dy.Lo), Math.Abs(dy.Hi)));
                ExactInterval mz = ExactInterval.Of(MathUtil.MaxExact(Math.Abs(dz.Lo), Math.Abs(dz.Hi)));
                if (mx.Hi > cap || my.Hi > cap || mz.Hi > cap) return false;
            } else if (m > cap) {
                return false;
            }
            double scaleRef = is_finite(m) ? MathUtil.MaxExact(m, cap) : cap;
            if (!(scaleRef > 0) || !is_finite(scaleRef))
                return false;
            // Scaled fallback for extreme magnitudes where direct squaring overflows/underflows double.
            // Policy R2 never runs outside Stage 1's supported range [2^-200, 2^200] (early return above),
            // so ldexp_exact cannot underflow into subnormal rounding on reachable inputs.
            int shift = -ExactMeshBoolean.ilogb_pos(scaleRef);
            ExactInterval sdx = ExactInterval.Of(ExactMeshBoolean.ldexp_exact(cand.x, shift)) - ExactInterval.Of(ExactMeshBoolean.ldexp_exact(orig.x, shift));
            ExactInterval sdy = ExactInterval.Of(ExactMeshBoolean.ldexp_exact(cand.y, shift)) - ExactInterval.Of(ExactMeshBoolean.ldexp_exact(orig.y, shift));
            ExactInterval sdz = ExactInterval.Of(ExactMeshBoolean.ldexp_exact(cand.z, shift)) - ExactInterval.Of(ExactMeshBoolean.ldexp_exact(orig.z, shift));
            ExactInterval sdist2 = sdx * sdx + sdy * sdy + sdz * sdz;
            double scap = ExactMeshBoolean.ldexp_exact(cap, shift);
            ExactInterval scap2 = ExactInterval.Of(scap) * ExactInterval.Of(scap);
            return sdist2.Hi <= scap2.Lo;
        }

        bool within_orig_bounds(int v, Vector3d cand, Vector3d[] origPos, int[] vComp, double[] compMaxAbs, double[] compDiag, List<int>[] mergedVerts)
        {
            if (!within_hard_cap(cand, origPos[v], vert_d2_bound(v, vComp, compMaxAbs, compDiag)))
                return false;
            List<int> extras = mergedVerts[v];
            if (extras != null) {
                for (int i = 0; i < extras.Count; ++i) {
                    int u = extras[i];
                    if (!within_hard_cap(cand, origPos[u], vert_d2_bound(u, vComp, compMaxAbs, compDiag)))
                        return false;
                }
            }
            return true;
        }

        static void sort3(int a, int b, int c, out int s0, out int s1, out int s2)
        {
            if (a > b) { int t = a; a = b; b = t; }
            if (b > c) { int t = b; b = c; c = t; }
            if (a > b) { int t = a; a = b; b = t; }
            s0 = a; s1 = b; s2 = c;
        }
    }
}
