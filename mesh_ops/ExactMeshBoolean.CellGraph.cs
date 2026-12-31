// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        // a triangle can run a -> b: no edge (a, b) yet, or one with one triangle that runs it b -> a
        [MethodImpl(JitHints.Optimize)]
        static bool can_add_edge(DMesh3 mesh, int a, int b)
        {
            int eid = mesh.FindEdge(a, b);
            return eid == DMesh3.InvalidID || (mesh.IsBoundaryEdge(eid) && runs_existing(mesh, a, b) == false);
        }

        // the edge (a, b) of the mesh exists and a triangle at it runs a -> b
        [MethodImpl(JitHints.Optimize)]
        static bool runs_existing(DMesh3 mesh, int a, int b)
        {
            int eid = mesh.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                return false;
            Index2i et = mesh.GetEdgeT(eid);
            return runs(mesh.GetTriangle(et.a), a, b) || (et.b != DMesh3.InvalidID && runs(mesh.GetTriangle(et.b), a, b));
        }

        // pairs of triangles that are neighbours across edge (u, v): for two triangles the pair, for more each
        // triangle with the next one around the edge on its back (solid) side, which runs the other way
        [MethodImpl(JitHints.Optimize)]
        internal List<KeyValuePair<int, int>> pair_around_edge(List<Index3i> tris, List<int> list, int u, int v)
        {
            var pairs = new List<KeyValuePair<int, int>>();
            if (list.Count < 2)
                return pairs;
            if (list.Count == 2) {
                pairs.Add(new KeyValuePair<int, int>(list[0], list[1]));
                return pairs;
            }
            RadialOrder order = radial_order(arr, tris, list, u, v, false);
            // a triangle running u -> v has its normal towards increasing angle: its solid is at decreasing angle
            // (Direction is relative to the axis from the smaller to the larger point; the pairs do not depend on which end is u)
            var used = new HashSet<int>();
            int n = order.Pieces.Length;
            for (int k = 0; k < n; ++k) {
                int t = order.Pieces[k];
                if (order.Direction[k] <= 0 || used.Contains(t))
                    continue;
                int prev = (k - 1 + n) % n;
                int next = order.Pieces[prev];
                if (order.Direction[prev] < 0 && used.Contains(next) == false) {
                    pairs.Add(new KeyValuePair<int, int>(t, next));
                    used.Add(t); used.Add(next);
                }
            }
            return pairs;
        }

        /// <summary>
        /// The exact cyclic order of pieces around an edge, from <see cref="radial_order"/>.
        /// </summary>
        internal sealed class RadialOrder
        {
            /// <summary> the point ids of the axis, Low smaller than High by <see cref="ExactMeshArrangement.ComparePoints"/> (not by id) </summary>
            public int Low, High;
            /// <summary> the pieces (the triangle ids of the input list) in the order of increasing angle around the axis Low -> High; the
            /// first angle is the half-plane of the first piece of the input list (the piece at position 0 if no other piece of the list
            /// lies in that half-plane with a smaller id; the input list is expected in ascending order of ids, as the assembly gives it) </summary>
            public int[] Pieces;
            /// <summary> per position: 1 if the piece runs Low -> High, -1 if it runs High -> Low (the piece's solid is then at the
            /// decreasing, respectively increasing, angle side: a piece running Low -> High has its normal towards increasing angle) </summary>
            public int[] Direction;
            /// <summary> per position k, only if asked for: true if the piece at k lies in the same half-plane as the piece at k - 1
            /// (never at 0, never across the wrap-around; such pieces are ordered by id); null if not asked for </summary>
            public bool[] SameHalfPlane;
        }

        /// <summary>
        /// The pieces (triangles that have the edge u, v as a side) sorted by their exact angle around the axis of the edge. Exact:
        /// half-planes can differ by less than the rounding of the points; a half-plane class (0: the first piece's half-plane,
        /// 1: angle in (0, pi), 2: pi, 3: (pi, 2 pi)) by the signs of two exact dot products, pieces of one open class by the
        /// sign of a cross product, pieces of one half-plane (angle equal, also for coincident ones) by the triangle id. No error
        /// bound and no floating-point decision; the same signs the assembly's pairing uses.
        /// </summary>
        /// <param name="arr">the arrangement whose points the ids in <paramref name="tris"/> name</param>
        /// <param name="tris">the pieces by id: three point ids per piece, wound as the piece; every piece in <paramref name="list"/> has u and v among them</param>
        /// <param name="list">the ids of the pieces at the edge, no duplicates (any number: for one or two pieces the result is the same
        /// computation, so a caller that needs no order for them skips the call and saves the exact points); the first one is the reference of angle 0</param>
        /// <param name="u">one end of the edge; the order does not depend on which one is u and which is v (the axis goes from the smaller point to the larger one by ComparePoints, not by id: ids depend on the thread schedule)</param>
        /// <param name="v">the other end</param>
        /// <param name="reportTies">fill <see cref="RadialOrder.SameHalfPlane"/> (one more sign per neighbouring pair in an open class); the result order is the same either way</param>
        /// <returns>the order, increasing angle seen as the right-hand turn around Low -> High; pieces in one half-plane are neighbours in the order of ascending id</returns>
        internal static RadialOrder radial_order(ExactMeshArrangement arr, List<Index3i> tris, List<int> list, int u, int v, bool reportTies)
        {
            if (arr.ComparePoints(u, v) > 0) { int tmp = u; u = v; v = tmp; }
            ExactPoint3 U = arr.Exact(u), V = arr.Exact(v);
            BigInteger[] axis = scaled_difference(V, U);
            var dir = new Dictionary<int, BigInteger[]>();
            var half = new Dictionary<int, int>();
            BigInteger[] r = null, y = null;
            foreach (int t in list) {
                Index3i f = tris[t];
                BigInteger[] d = scaled_difference(arr.Exact(f.a + f.b + f.c - u - v), U);
                if (r == null) {
                    r = d;
                    y = cross(axis, r);
                }
                dir[t] = d;
                // 0: the first half-plane, 1: angle in (0, pi), 2: pi, 3: (pi, 2 pi)
                int s = dot(y, d).Sign;
                half[t] = (s > 0) ? 1 : (s < 0) ? 3 : (dot(cross(axis, d), y).Sign > 0) ? 0 : 2;
            }
            // the order of a and b without the final tie by id
            Func<int, int, int> angle_compare = (a, b) => {
                int c = half[a].CompareTo(half[b]);
                if (c == 0 && (half[a] & 1) == 1)
                    c = -dot(cross(axis, dir[a]), dir[b]).Sign;      // b at a larger angle than a: positive
                return c;
            };
            var sorted = new List<int>(list);
            sorted.Sort((a, b) => {
                int c = angle_compare(a, b);
                return (c != 0) ? c : a.CompareTo(b);
            });
            int n = sorted.Count;
            var order = new RadialOrder { Low = u, High = v, Pieces = sorted.ToArray(), Direction = new int[n] };
            for (int k = 0; k < n; ++k)
                order.Direction[k] = runs(tris[sorted[k]], u, v) ? 1 : runs(tris[sorted[k]], v, u) ? -1 : 0;
            if (reportTies) {
                order.SameHalfPlane = new bool[n];
                for (int k = 1; k < n; ++k)
                    order.SameHalfPlane[k] = angle_compare(sorted[k - 1], sorted[k]) == 0;
            }
            return order;
        }

        // p - q times the positive factor p.W q.W
        static BigInteger[] scaled_difference(ExactPoint3 p, ExactPoint3 q)
        {
            return new[] { p.X * q.W - q.X * p.W, p.Y * q.W - q.Y * p.W, p.Z * q.W - q.Z * p.W };
        }

        static BigInteger[] cross(BigInteger[] a, BigInteger[] b)
        {
            return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        }

        static BigInteger dot(BigInteger[] a, BigInteger[] b)
        {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        }

        static bool runs(Index3i t, int u, int v)
        {
            return (t.a == u && t.b == v) || (t.b == u && t.c == v) || (t.c == u && t.a == v);
        }

        // -----------------------------------------------------------------------------------------------------------------
        // Stage 3A (4A-1, docs/internal/design/EXACT_MESH_PARTITION.md §2): Patch-Level Cell-Graph DFS for dense closed-solid
        // arrangements. Populates patchWinding[k] for every join_pieces patch k (firsts[k]) with the exact
        // same sparse [m0, w0, ...] contents as patch_winding(r, ...), using 1 exact anchor ray per connected cell-graph
        // component instead of O(Patches) rays.
        // -----------------------------------------------------------------------------------------------------------------

        struct CellDfsFrame
        {
            public int AdjPos, AdjEnd, UndoPatch, UndoSign;
        }

        static bool runs_piece(ExactMeshArrangement.OutputTriangle ot, int u, int v)
        {
            return (ot.A == u && ot.B == v) || (ot.B == u && ot.C == v) || (ot.C == u && ot.A == v);
        }

        static int cg_find(int[] p, int x)
        {
            while (p[x] != x) {
                p[x] = p[p[x]];
                x = p[x];
            }
            return x;
        }

        static void cg_union(int[] p, int a, int b)
        {
            a = cg_find(p, a);
            b = cg_find(p, b);
            if (a == b)
                return;
            if (a < b) p[b] = a; else p[a] = b;
        }

        static int cg_after(int pid, int dir) { return dir > 0 ? 2 * pid : 2 * pid + 1; }
        static int cg_before(int pid, int dir) { return dir > 0 ? 2 * pid + 1 : 2 * pid; }

        // Canonical sorted sparse wall delta for representative piece i:
        // null represents the common single-entry [(output[i].Mesh, +1)];
        // noWinding (length 0) represents an empty net delta (e.g. two opposite coplanar faces of one mesh cancelling);
        // otherwise alternating [m0, d0, m1, d1, ...] in strictly ascending mesh order with d_k != 0.
        [MethodImpl(JitHints.Optimize)]
        int[] cg_canonical_delta(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, int i, List<int> scratchM, List<int> scratchD)
        {
            List<int> st = stack[i];
            if (st == null) {
                int often = arr.WeightOf(output[i].Source);
                return often == 1 ? null : new int[] { output[i].Mesh, often };
            }
            scratchM.Clear();
            scratchD.Clear();
            var src = arr.Triangles[output[i].Source];
            for (int k = 0; k < st.Count; ++k) {
                int ti = st[k];
                if (RegionClipping && region_listed_before(st, ti))
                    continue;
                var U = arr.Triangles[ti];
                int s = ExactLimbSigns.Dot(src.NX, src.NY, src.NZ, U.NX, U.NY, U.NZ) > 0 ? arr.WeightOf(ti) : -arr.WeightOf(ti);
                int m = U.Mesh;
                // Representative stacks list ot.Source followed by Coplanar in ascending triangle-index (hence non-decreasing Mesh) order.
                int last = scratchM.Count - 1;
                if (last >= 0 && scratchM[last] == m) {
                    scratchD[last] += s;
                } else {
                    scratchM.Add(m);
                    scratchD.Add(s);
                }
            }
            int nz = 0;
            for (int k = 0; k < scratchM.Count; ++k) {
                if (scratchD[k] != 0) {
                    scratchM[nz] = scratchM[k];
                    scratchD[nz] = scratchD[k];
                    nz++;
                }
            }
            if (nz == 0)
                return noWinding;
            if (nz == 1 && scratchM[0] == output[i].Mesh && scratchD[0] == 1)
                return null;
            var res = new int[2 * nz];
            for (int k = 0; k < nz; ++k) {
                res[2 * k] = scratchM[k];
                res[2 * k + 1] = scratchD[k];
            }
            return res;
        }

        [MethodImpl(JitHints.Optimize)]
        static bool cg_same_delta(List<ExactMeshArrangement.OutputTriangle> output, int[][] deltas, int a, int b)
        {
            int[] da = deltas[a], db = deltas[b];
            if (da == null && db == null)
                return output[a].Mesh == output[b].Mesh;
            if (da == null)
                return db.Length == 2 && db[0] == output[a].Mesh && db[1] == 1;
            if (db == null)
                return da.Length == 2 && da[0] == output[b].Mesh && da[1] == 1;
            if (da.Length != db.Length)
                return false;
            for (int k = 0; k < da.Length; ++k)
                if (da[k] != db[k])
                    return false;
            return true;
        }

        [MethodImpl(JitHints.Optimize)]
        bool cg_opposite_half_planes(List<ExactMeshArrangement.OutputTriangle> output, int ti, int di, int cpi, int tj, int dj, int cpj)
        {
            if (cpi != cpj)
                return false;
            var Ti = arr.Triangles[output[ti].Source];
            var Tj = arr.Triangles[output[tj].Source];
            int ndot = ExactLimbSigns.Dot(Ti.NX, Ti.NY, Ti.NZ, Tj.NX, Tj.NY, Tj.NZ);
            return ndot * (di * dj) < 0;
        }

        // Seed comparison for Fast Case 2 (double arithmetic only — zero libm/trig/sqrt, purely a hint verified by 4 exact filtered Orient3d calls).
        [MethodImpl(JitHints.Optimize)]
        static int cg_seed_compare(int a, int b, int ha, int hb, ref Vector3d ax, ref Vector3d va, ref Vector3d vb)
        {
            int c = ha.CompareTo(hb);
            if (c != 0)
                return c;
            if ((ha & 1) == 1) {
                // cross(ax, va) . vb > 0 means vb is at a larger angle than va, so a comes before b (-1).
                double cx = ax.y * va.z - ax.z * va.y;
                double cy = ax.z * va.x - ax.x * va.z;
                double cz = ax.x * va.y - ax.y * va.x;
                double d = cx * vb.x + cy * vb.y + cz * vb.z;
                if (d > 0) return -1;
                if (d < 0) return 1;
            }
            return a.CompareTo(b);
        }

        // Filtered degree-4 Orient3d fast path (§2.4): Fast Case 1 (1 Orient3d on opposite half-plane pairs) and Fast Case 2
        // (4 consecutive strict positive Orient3d turns). Returns false to fall back unconditionally to ExactMeshBoolean.radial_order.
        [MethodImpl(JitHints.Optimize)]
        bool cg_try_deg4_fast(List<ExactMeshArrangement.OutputTriangle> output, int u, int v,
            int t0, int t1, int t2, int t3, out int o0, out int o1, out int o2, out int o3)
        {
            o0 = o1 = o2 = o3 = -1;
            if (DisableFilters)
                return false;

            var ot0 = output[t0]; var ot1 = output[t1]; var ot2 = output[t2]; var ot3 = output[t3];
            int p0 = ot0.A ^ ot0.B ^ ot0.C ^ u ^ v;
            int p1 = ot1.A ^ ot1.B ^ ot1.C ^ u ^ v;
            int p2 = ot2.A ^ ot2.B ^ ot2.C ^ u ^ v;
            int p3 = ot3.A ^ ot3.B ^ ot3.C ^ u ^ v;

            Vector3d uPos = arr.Approx(u), vPos = arr.Approx(v);
            double eu = arr.ApproxError(u), ev = arr.ApproxError(v);
            Vector3d q0 = arr.Approx(p0), q1 = arr.Approx(p1), q2 = arr.Approx(p2), q3 = arr.Approx(p3);
            double e0 = arr.ApproxError(p0), e1 = arr.ApproxError(p1), e2 = arr.ApproxError(p2), e3 = arr.ApproxError(p3);

            int d0 = runs_piece(ot0, u, v) ? 1 : -1;
            int d1 = runs_piece(ot1, u, v) ? 1 : -1;
            int d2 = runs_piece(ot2, u, v) ? 1 : -1;
            int d3 = runs_piece(ot3, u, v) ? 1 : -1;
            int cp0 = arr.CanonicalPlane(4 * ot0.Source);
            int cp1 = arr.CanonicalPlane(4 * ot1.Source);
            int cp2 = arr.CanonicalPlane(4 * ot2.Source);
            int cp3 = arr.CanonicalPlane(4 * ot3.Source);

            // Fast Case 1: two opposite half-plane pairs -> 1 certified Orient3d decides cyclic orientation.
            int fc1A1 = -1, fc1A2 = -1, fc1A3 = -1;
            if (cg_opposite_half_planes(output, t0, d0, cp0, t1, d1, cp1) && cg_opposite_half_planes(output, t2, d2, cp2, t3, d3, cp3)) {
                fc1A1 = 2; fc1A2 = 1; fc1A3 = 3;
            } else if (cg_opposite_half_planes(output, t0, d0, cp0, t2, d2, cp2) && cg_opposite_half_planes(output, t1, d1, cp1, t3, d3, cp3)) {
                fc1A1 = 1; fc1A2 = 2; fc1A3 = 3;
            } else if (cg_opposite_half_planes(output, t0, d0, cp0, t3, d3, cp3) && cg_opposite_half_planes(output, t1, d1, cp1, t2, d2, cp2)) {
                fc1A1 = 1; fc1A2 = 3; fc1A3 = 2;
            }
            if (fc1A1 >= 0) {
                Vector3d qa1 = fc1A1 == 1 ? q1 : q2;
                double ea1 = fc1A1 == 1 ? e1 : e2;
                int turn = -orient3d_filtered_err(ref uPos, ref vPos, ref q0, ref qa1, eu, ev, e0, ea1);
                if (turn == 1 || turn == -1) {
                    int ta1 = fc1A1 == 1 ? t1 : t2;
                    int ta2 = fc1A2 == 1 ? t1 : (fc1A2 == 2 ? t2 : t3);
                    int ta3 = fc1A3 == 2 ? t2 : t3;
                    if (turn == 1) {
                        o0 = t0; o1 = ta1; o2 = ta2; o3 = ta3;
                    } else {
                        o0 = t0; o1 = ta3; o2 = ta2; o3 = ta1;
                    }
                    CellGraphFastCase1++;
                    return true;
                }
                return false;
            }

            // Fast Case 2: general convex transverse crease -> seed candidate cyclic order and verify all 4 strict turns.
            Vector3d ax = new Vector3d(vPos.x - uPos.x, vPos.y - uPos.y, vPos.z - uPos.z);
            Vector3d r0 = new Vector3d(q0.x - uPos.x, q0.y - uPos.y, q0.z - uPos.z);
            Vector3d r1 = new Vector3d(q1.x - uPos.x, q1.y - uPos.y, q1.z - uPos.z);
            Vector3d r2 = new Vector3d(q2.x - uPos.x, q2.y - uPos.y, q2.z - uPos.z);
            Vector3d r3 = new Vector3d(q3.x - uPos.x, q3.y - uPos.y, q3.z - uPos.z);
            Vector3d y = ax.Cross(r0);

            int h1 = cg_half_class(ref ax, ref y, ref r1);
            int h2 = cg_half_class(ref ax, ref y, ref r2);
            int h3 = cg_half_class(ref ax, ref y, ref r3);

            int i1 = 1, i2 = 2, i3 = 3;
            int hi1 = h1, hi2 = h2, hi3 = h3;
            Vector3d vi1 = r1, vi2 = r2, vi3 = r3;
            if (cg_seed_compare(i1, i2, hi1, hi2, ref ax, ref vi1, ref vi2) > 0) {
                int ti = i1; i1 = i2; i2 = ti;
                int th = hi1; hi1 = hi2; hi2 = th;
                Vector3d tv = vi1; vi1 = vi2; vi2 = tv;
            }
            if (cg_seed_compare(i2, i3, hi2, hi3, ref ax, ref vi2, ref vi3) > 0) {
                int ti = i2; i2 = i3; i3 = ti;
                int th = hi2; hi2 = hi3; hi3 = th;
                Vector3d tv = vi2; vi2 = vi3; vi3 = tv;
            }
            if (cg_seed_compare(i1, i2, hi1, hi2, ref ax, ref vi1, ref vi2) > 0) {
                int ti = i1; i1 = i2; i2 = ti;
            }

            Vector3d pA = i1 == 1 ? q1 : (i1 == 2 ? q2 : q3);
            Vector3d pB = i2 == 1 ? q1 : (i2 == 2 ? q2 : q3);
            Vector3d pC = i3 == 1 ? q1 : (i3 == 2 ? q2 : q3);
            double eA = i1 == 1 ? e1 : (i1 == 2 ? e2 : e3);
            double eB = i2 == 1 ? e1 : (i2 == 2 ? e2 : e3);
            double eC = i3 == 1 ? e1 : (i3 == 2 ? e2 : e3);

            if (-orient3d_filtered_err(ref uPos, ref vPos, ref q0, ref pA, eu, ev, e0, eA) == 1
                && -orient3d_filtered_err(ref uPos, ref vPos, ref pA, ref pB, eu, ev, eA, eB) == 1
                && -orient3d_filtered_err(ref uPos, ref vPos, ref pB, ref pC, eu, ev, eB, eC) == 1
                && -orient3d_filtered_err(ref uPos, ref vPos, ref pC, ref q0, eu, ev, eC, e0) == 1) {
                o0 = t0;
                o1 = i1 == 1 ? t1 : (i1 == 2 ? t2 : t3);
                o2 = i2 == 1 ? t1 : (i2 == 2 ? t2 : t3);
                o3 = i3 == 1 ? t1 : (i3 == 2 ? t2 : t3);
                CellGraphFastCase2++;
                return true;
            }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        static int cg_half_class(ref Vector3d ax, ref Vector3d y, ref Vector3d d)
        {
            double s = y.x * d.x + y.y * d.y + y.z * d.z;
            if (s > 0) return 1;
            if (s < 0) return 3;
            double cx = ax.y * d.z - ax.z * d.y;
            double cy = ax.z * d.x - ax.x * d.z;
            double cz = ax.x * d.y - ax.y * d.x;
            return (cx * y.x + cy * y.y + cz * y.z > 0) ? 0 : 2;
        }

        [MethodImpl(JitHints.Optimize)]
        void cg_order_deg4(List<ExactMeshArrangement.OutputTriangle> output, int u, int v,
            int t0, int t1, int t2, int t3, List<Index3i> localTris, List<int> localIdx,
            out int o0, out int o1, out int o2, out int o3)
        {
            if (cg_try_deg4_fast(output, u, v, t0, t1, t2, t3, out o0, out o1, out o2, out o3))
                return;
            CellGraphRadialFallbacks++;
            localTris.Clear();
            localIdx.Clear();
            var a0 = output[t0]; localTris.Add(new Index3i(a0.A, a0.B, a0.C)); localIdx.Add(0);
            var a1 = output[t1]; localTris.Add(new Index3i(a1.A, a1.B, a1.C)); localIdx.Add(1);
            var a2 = output[t2]; localTris.Add(new Index3i(a2.A, a2.B, a2.C)); localIdx.Add(2);
            var a3 = output[t3]; localTris.Add(new Index3i(a3.A, a3.B, a3.C)); localIdx.Add(3);
            RadialOrder ro = radial_order(arr, localTris, localIdx, u, v, false);
            int[] map = { t0, t1, t2, t3 };
            o0 = map[ro.Pieces[0]];
            o1 = map[ro.Pieces[1]];
            o2 = map[ro.Pieces[2]];
            o3 = map[ro.Pieces[3]];
        }

        [MethodImpl(JitHints.Optimize)]
        static void cg_glue_deg4(List<ExactMeshArrangement.OutputTriangle> output, int[] cgPatch, int[] cellParent,
            int u, int v, int o0, int o1, int o2, int o3)
        {
            int p0 = cgPatch[o0], p1 = cgPatch[o1], p2 = cgPatch[o2], p3 = cgPatch[o3];
            int d0 = runs_piece(output[o0], u, v) ? 1 : -1;
            int d1 = runs_piece(output[o1], u, v) ? 1 : -1;
            int d2 = runs_piece(output[o2], u, v) ? 1 : -1;
            int d3 = runs_piece(output[o3], u, v) ? 1 : -1;
            cg_union(cellParent, cg_after(p0, d0), cg_before(p1, d1));
            cg_union(cellParent, cg_after(p1, d1), cg_before(p2, d2));
            cg_union(cellParent, cg_after(p2, d2), cg_before(p3, d3));
            cg_union(cellParent, cg_after(p3, d3), cg_before(p0, d0));
        }

        [MethodImpl(JitHints.Optimize)]
        static void cg_sort4(ref int a, ref int b, ref int c, ref int d)
        {
            int t;
            if (a > b) { t = a; a = b; b = t; }
            if (c > d) { t = c; c = d; d = t; }
            if (a > c) { t = a; a = c; c = t; }
            if (b > d) { t = b; b = d; d = t; }
            if (b > c) { t = b; b = c; c = t; }
        }

        [MethodImpl(JitHints.Optimize)]
        int cg_compare_edge(List<int> beU, List<int> beV, int eA, int eB)
        {
            int c = arr.ComparePoints(beU[eA], beU[eB]);
            return c != 0 ? c : arr.ComparePoints(beV[eA], beV[eB]);
        }

        [MethodImpl(JitHints.Optimize)]
        static void cg_apply_delta(List<ExactMeshArrangement.OutputTriangle> output, int[] firstPiece, int[][] patchDeltas,
            int[] w, ref int nonZeroCount, int pid, int sign)
        {
            int[] d = patchDeltas[pid];
            if (d == null) {
                int m = output[firstPiece[pid]].Mesh;
                int oldV = w[m];
                int newV = oldV + sign;
                w[m] = newV;
                if (oldV == 0 && newV != 0) nonZeroCount++;
                else if (oldV != 0 && newV == 0) nonZeroCount--;
                return;
            }
            for (int k = 0; k < d.Length; k += 2) {
                int m = d[k];
                int dv = d[k + 1] * sign;
                int oldV = w[m];
                int newV = oldV + dv;
                w[m] = newV;
                if (oldV == 0 && newV != 0) nonZeroCount++;
                else if (oldV != 0 && newV == 0) nonZeroCount--;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static void cg_emit_cell(int cell, int[] w, int nonZeroCount, int nm,
            int[] cellRootOff, int[] cellRootIds, int[][] patchWinding)
        {
            int r0 = cellRootOff[cell], r1 = cellRootOff[cell + 1];
            if (r0 == r1)
                return;
            int[] sparse;
            if (nonZeroCount == 0) {
                sparse = noWinding;
            } else {
                sparse = new int[2 * nonZeroCount];
                int pos = 0;
                for (int m = 0; m < nm; ++m) {
                    int val = w[m];
                    if (val != 0) {
                        sparse[pos++] = m;
                        sparse[pos++] = val;
                    }
                }
            }
            for (int k = r0; k < r1; ++k)
                patchWinding[cellRootIds[k]] = sparse;
        }

        [MethodImpl(JitHints.Optimize)]
        void classify_cell_graph(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, bool[] representative,
            long[] edgeKeys, int[] edgeTri, List<int> firsts, int[][] patchWinding,
            TriangleBoxTree closedTree, List<int> noOpen, int nm)
        {
            int n = output.Count;
            // 1. Canonical stack deltas for representative pieces (§2.3).
            var deltas = new int[n][];
            var scratchM = new List<int>();
            var scratchD = new List<int>();
            for (int i = 0; i < n; ++i)
                if (representative[i] && (stack[i] != null || TriangleWeights != null))
                    deltas[i] = cg_canonical_delta(output, stack, i, scratchM, scratchD);

            // 2. Build cell-graph patches (cgPatch) by merging across degree-2 representative-piece edges with
            //    opposite half-edge directions and identical canonical stack deltas; record all remaining edges as
            //    patch-boundary edges (§2.3).
            var cgParent = new int[n];
            for (int i = 0; i < n; ++i)
                cgParent[i] = i;

            int numPoints = arr.PointCount;
            var bndVertDeg = new int[numPoints];
            var bndVertEdge0 = new int[numPoints];
            var bndVertEdge1 = new int[numPoints];
            var beU = new List<int>();
            var beV = new List<int>();
            var beStart = new List<int>();
            var beLen = new List<int>();
            var bePieces = new List<int>();
            var repAtEdge = new List<int>();

            int mEdges = edgeKeys.Length;
            for (int g0 = 0, g1; g0 < mEdges; g0 = g1) {
                long key = edgeKeys[g0];
                g1 = g0 + 1;
                while (g1 < mEdges && edgeKeys[g1] == key) g1++;

                repAtEdge.Clear();
                int prev = -1;
                for (int g = g0; g < g1; ++g) {
                    int t = edgeTri[g];
                    if (representative[t] && t != prev) {
                        repAtEdge.Add(t);
                        prev = t;
                    }
                }
                int deg = repAtEdge.Count;
                if (deg == 0)
                    continue;
                int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                if (deg == 2) {
                    int a = repAtEdge[0], b = repAtEdge[1];
                    // (the direction guard: a and b are the only walls at the edge, so a turn around it gives
                    // d_a * delta(a) + d_b * delta(b) = 0 (d = +-1 the half-edge direction); with equal directions and equal
                    // deltas both deltas are zero (two zero-net stacks, e.g. a zero-thickness input whose stacks have
                    // representatives of opposite orientation). Merging them would change no winding number, but the merged
                    // patch would have no consistent front side and would glue the cells on both sides of the wall into one;
                    // the guard keeps every cell-graph patch oriented (EXACT_MESH_PARTITION.md section 2.3,
                    // ExactBooleanCellGraphTests.DegreeTwoSameDirection_ZeroNetStacks_StayApartAndMatchPerPatch))
                    if (runs_piece(output[a], u, v) != runs_piece(output[b], u, v) && cg_same_delta(output, deltas, a, b)) {
                        cg_union(cgParent, a, b);
                        continue;
                    }
                }
                if (arr.ComparePoints(u, v) > 0) {
                    int tmp = u; u = v; v = tmp;
                }
                int eIdx = beU.Count;
                beU.Add(u);
                beV.Add(v);
                beStart.Add(bePieces.Count);
                beLen.Add(deg);
                for (int k = 0; k < deg; ++k)
                    bePieces.Add(repAtEdge[k]);

                int du = bndVertDeg[u];
                if (du == 0) bndVertEdge0[u] = eIdx;
                else if (du == 1) bndVertEdge1[u] = eIdx;
                bndVertDeg[u] = du + 1;

                int dv = bndVertDeg[v];
                if (dv == 0) bndVertEdge0[v] = eIdx;
                else if (dv == 1) bndVertEdge1[v] = eIdx;
                bndVertDeg[v] = dv + 1;
            }

            // Compact cgPatch ids deterministically by lowest representative piece index.
            var rootToPatch = new int[n];
            var cgPatch = new int[n];
            for (int i = 0; i < n; ++i) {
                rootToPatch[i] = -1;
                cgPatch[i] = -1;
            }
            var firstPieceList = new List<int>();
            for (int i = 0; i < n; ++i) {
                if (representative[i] == false)
                    continue;
                int r = cg_find(cgParent, i);
                int pid = rootToPatch[r];
                if (pid < 0) {
                    pid = firstPieceList.Count;
                    rootToPatch[r] = pid;
                    firstPieceList.Add(i);
                }
                cgPatch[i] = pid;
            }
            int numCgPatches = firstPieceList.Count;
            CellGraphPatches = numCgPatches;
            int[] firstPiece = firstPieceList.ToArray();
            var patchDeltas = new int[numCgPatches][];
            for (int pid = 0; pid < numCgPatches; ++pid)
                patchDeltas[pid] = deltas[firstPiece[pid]];
            deltas = null;

            // 3. Patch-boundary radial sort, connected-chain dedup, and cell union-find (§2.4, §2.6).
            var cellParent = new int[2 * numCgPatches];
            for (int s = 0; s < cellParent.Length; ++s)
                cellParent[s] = s;

            int numBnd = beU.Count;
            var isChainable = new bool[numBnd];
            var chainKey0 = new int[numBnd];
            var chainKey1 = new int[numBnd];
            var chainKey2 = new int[numBnd];
            var chainKey3 = new int[numBnd];
            if (CellGraphChainDedup) {
                for (int eIdx = 0; eIdx < numBnd; ++eIdx) {
                    if (beLen[eIdx] != 4)
                        continue;
                    int st = beStart[eIdx];
                    int p0 = cgPatch[bePieces[st]], p1 = cgPatch[bePieces[st + 1]], p2 = cgPatch[bePieces[st + 2]], p3 = cgPatch[bePieces[st + 3]];
                    cg_sort4(ref p0, ref p1, ref p2, ref p3);
                    if (p0 != p1 && p1 != p2 && p2 != p3) {
                        isChainable[eIdx] = true;
                        chainKey0[eIdx] = p0; chainKey1[eIdx] = p1; chainKey2[eIdx] = p2; chainKey3[eIdx] = p3;
                    }
                }
            }

            var edgeHandled = new bool[numBnd];
            var localTris = new List<Index3i>(8);
            var localIdx = new List<int>(8);
            var fwdEdges = new List<int>();
            var fwdVerts = new List<int>();
            var bwdEdges = new List<int>();
            var bwdVerts = new List<int>();
            var chainEdges = new List<int>();
            var chainVerts = new List<int>();

            for (int eIdx = 0; eIdx < numBnd; ++eIdx) {
                if (edgeHandled[eIdx])
                    continue;
                if (Cancellation.IsCancellationRequested)
                    return;
                int deg = beLen[eIdx];
                if (deg < 2) {
                    edgeHandled[eIdx] = true;
                    continue;
                }
                int u = beU[eIdx], v = beV[eIdx], st = beStart[eIdx];
                if (deg == 2) {
                    edgeHandled[eIdx] = true;
                    int a = bePieces[st], b = bePieces[st + 1];
                    int da = runs_piece(output[a], u, v) ? 1 : -1;
                    int db = runs_piece(output[b], u, v) ? 1 : -1;
                    int pa = cgPatch[a], pb = cgPatch[b];
                    cg_union(cellParent, cg_after(pa, da), cg_before(pb, db));
                    cg_union(cellParent, cg_after(pb, db), cg_before(pa, da));
                    continue;
                }
                if (deg == 4) {
                    if (isChainable[eIdx]) {
                        int k0 = chainKey0[eIdx], k1 = chainKey1[eIdx], k2 = chainKey2[eIdx], k3 = chainKey3[eIdx];
                        fwdEdges.Clear();
                        fwdVerts.Clear();
                        fwdEdges.Add(eIdx);
                        fwdVerts.Add(u);
                        fwdVerts.Add(v);
                        bool isLoop = false;
                        int curE = eIdx, curV = v;
                        // (only through vertices of boundary degree 2: at a junction the edge with the same 4 patches
                        // need not keep the cyclic order (section 2.4), and bndVertEdge0 / 1 hold only two of its edges;
                        // ExactBooleanCellGraphTests.ChainWalk_StopsAtJunctions_SameKeyThroughDegreeFourVertex)
                        while (bndVertDeg[curV] == 2) {
                            int nextE = (bndVertEdge0[curV] == curE) ? bndVertEdge1[curV] : bndVertEdge0[curV];
                            if (isChainable[nextE] == false
                                || chainKey0[nextE] != k0 || chainKey1[nextE] != k1
                                || chainKey2[nextE] != k2 || chainKey3[nextE] != k3)
                                break;
                            if (nextE == eIdx) {
                                isLoop = true;
                                break;
                            }
                            int nextV = (beU[nextE] == curV) ? beV[nextE] : beU[nextE];
                            fwdEdges.Add(nextE);
                            fwdVerts.Add(nextV);
                            curE = nextE;
                            curV = nextV;
                        }

                        chainEdges.Clear();
                        chainVerts.Clear();
                        if (isLoop) {
                            int L = fwdEdges.Count;
                            int bestIdx = 0;
                            for (int k = 1; k < L; ++k)
                                if (cg_compare_edge(beU, beV, fwdEdges[k], fwdEdges[bestIdx]) < 0)
                                    bestIdx = k;
                            int e0 = fwdEdges[bestIdx];
                            bool fwdAtBest = (beU[e0] == fwdVerts[bestIdx] && beV[e0] == fwdVerts[bestIdx + 1]);
                            if (fwdAtBest) {
                                for (int s = 0; s < L; ++s) {
                                    int idx = (bestIdx + s) % L;
                                    chainEdges.Add(fwdEdges[idx]);
                                    chainVerts.Add(fwdVerts[idx]);
                                }
                                chainVerts.Add(fwdVerts[bestIdx]);
                            } else {
                                for (int s = 0; s < L; ++s) {
                                    int idx = (bestIdx - s + L) % L;
                                    chainEdges.Add(fwdEdges[idx]);
                                    chainVerts.Add(fwdVerts[idx + 1]);
                                }
                                chainVerts.Add(fwdVerts[bestIdx + 1]);
                            }
                        } else {
                            bwdEdges.Clear();
                            bwdVerts.Clear();
                            curE = eIdx; curV = u;
                            while (bndVertDeg[curV] == 2) {
                                int prevE = (bndVertEdge0[curV] == curE) ? bndVertEdge1[curV] : bndVertEdge0[curV];
                                if (isChainable[prevE] == false
                                    || chainKey0[prevE] != k0 || chainKey1[prevE] != k1
                                    || chainKey2[prevE] != k2 || chainKey3[prevE] != k3)
                                    break;
                                int prevV = (beU[prevE] == curV) ? beV[prevE] : beU[prevE];
                                bwdEdges.Add(prevE);
                                bwdVerts.Add(prevV);
                                curE = prevE;
                                curV = prevV;
                            }
                            for (int k = bwdEdges.Count - 1; k >= 0; --k)
                                chainEdges.Add(bwdEdges[k]);
                            for (int k = 0; k < fwdEdges.Count; ++k)
                                chainEdges.Add(fwdEdges[k]);
                            for (int k = bwdVerts.Count - 1; k >= 0; --k)
                                chainVerts.Add(bwdVerts[k]);
                            for (int k = 0; k < fwdVerts.Count; ++k)
                                chainVerts.Add(fwdVerts[k]);

                            int L = chainEdges.Count;
                            if (L >= 2 && cg_compare_edge(beU, beV, chainEdges[L - 1], chainEdges[0]) < 0) {
                                chainEdges.Reverse();
                                chainVerts.Reverse();
                            }
                        }

                        int chainLen = chainEdges.Count;
                        for (int k = 0; k < chainLen; ++k)
                            edgeHandled[chainEdges[k]] = true;

                        int headE = chainEdges[0];
                        int hu = beU[headE], hv = beV[headE], hst = beStart[headE];
                        int o0, o1, o2, o3;
                        cg_order_deg4(output, hu, hv,
                            bePieces[hst], bePieces[hst + 1], bePieces[hst + 2], bePieces[hst + 3],
                            localTris, localIdx, out o0, out o1, out o2, out o3);
                        cg_glue_deg4(output, cgPatch, cellParent, hu, hv, o0, o1, o2, o3);

                        if (chainLen > 1) {
                            int c0 = cgPatch[o0], c1 = cgPatch[o1], c2 = cgPatch[o2], c3 = cgPatch[o3];
                            bool headForward = (hu == chainVerts[0] && hv == chainVerts[1]);
                            int dp0 = c0, dp1 = headForward ? c1 : c3, dp2 = c2, dp3 = headForward ? c3 : c1;
                            for (int k = 1; k < chainLen; ++k) {
                                int ek = chainEdges[k];
                                int ku = beU[ek], kv = beV[ek], kst = beStart[ek];
                                bool sameDir = (ku == chainVerts[k] && kv == chainVerts[k + 1]);
                                int wp0 = dp0, wp1 = sameDir ? dp1 : dp3, wp2 = dp2, wp3 = sameDir ? dp3 : dp1;
                                int tA = bePieces[kst], tB = bePieces[kst + 1], tC = bePieces[kst + 2], tD = bePieces[kst + 3];
                                int pA = cgPatch[tA], pB = cgPatch[tB], pC = cgPatch[tC];
                                int k0t = (pA == wp0) ? tA : (pB == wp0) ? tB : (pC == wp0) ? tC : tD;
                                int k1t = (pA == wp1) ? tA : (pB == wp1) ? tB : (pC == wp1) ? tC : tD;
                                int k2t = (pA == wp2) ? tA : (pB == wp2) ? tB : (pC == wp2) ? tC : tD;
                                int k3t = (pA == wp3) ? tA : (pB == wp3) ? tB : (pC == wp3) ? tC : tD;
                                cg_glue_deg4(output, cgPatch, cellParent, ku, kv, k0t, k1t, k2t, k3t);
                                CellGraphChainReused++;
                            }
                        }
                        continue;
                    }

                    edgeHandled[eIdx] = true;
                    int u0, u1, u2, u3;
                    cg_order_deg4(output, u, v,
                        bePieces[st], bePieces[st + 1], bePieces[st + 2], bePieces[st + 3],
                        localTris, localIdx, out u0, out u1, out u2, out u3);
                    cg_glue_deg4(output, cgPatch, cellParent, u, v, u0, u1, u2, u3);
                    continue;
                }

                // Degree 3 or >= 5: exact BigInteger radial_order fallback.
                edgeHandled[eIdx] = true;
                CellGraphRadialFallbacks++;
                localTris.Clear();
                localIdx.Clear();
                for (int k = 0; k < deg; ++k) {
                    var ot = output[bePieces[st + k]];
                    localTris.Add(new Index3i(ot.A, ot.B, ot.C));
                    localIdx.Add(k);
                }
                RadialOrder ro = radial_order(arr, localTris, localIdx, u, v, false);
                int cLen = ro.Pieces.Length;
                for (int j = 0; j < cLen; ++j) {
                    int p = bePieces[st + ro.Pieces[j]];
                    int q = bePieces[st + ro.Pieces[(j + 1) % cLen]];
                    int dp = ro.Direction[j], dq = ro.Direction[(j + 1) % cLen];
                    if (dp == 0 || dq == 0)
                        continue;
                    cg_union(cellParent, cg_after(cgPatch[p], dp), cg_before(cgPatch[q], dq));
                }
            }

            // 4. Compact cells deterministically by lowest side index (§2.6).
            var sideCell = new int[2 * numCgPatches];
            var rootToCell = new int[2 * numCgPatches];
            for (int s = 0; s < rootToCell.Length; ++s)
                rootToCell[s] = -1;
            int numCells = 0;
            for (int s = 0; s < sideCell.Length; ++s) {
                int r = cg_find(cellParent, s);
                int cid = rootToCell[r];
                if (cid < 0) {
                    cid = numCells++;
                    rootToCell[r] = cid;
                }
                sideCell[s] = cid;
            }
            CellGraphCells = numCells;

            // 5. Build deterministic per-cell CSR adjacency sorted by (patchId, side) and lowest-index front anchor patch (§2.6).
            // Because every patch pid connects its front side (2*pid) and back side (2*pid+1) in the same connected component
            // and cells are numbered in ascending side order, the first unvisited cell startCell of any component always has an
            // even minimum side 2*pid (so startCell is always on the front side of its lowest-indexed incident patch).
            var anchorPatch = new int[numCells];
            var adjDeg = new int[numCells];
            for (int c = 0; c < numCells; ++c)
                anchorPatch[c] = -1;
            for (int pid = 0; pid < numCgPatches; ++pid) {
                int cf = sideCell[2 * pid], cb = sideCell[2 * pid + 1];
                if (anchorPatch[cf] < 0)
                    anchorPatch[cf] = pid;
                if (cf != cb) {
                    adjDeg[cf]++;
                    adjDeg[cb]++;
                }
            }
            var adjOff = new int[numCells + 1];
            for (int c = 0; c < numCells; ++c)
                adjOff[c + 1] = adjOff[c] + adjDeg[c];
            int totalAdj = adjOff[numCells];
            var adjTo = new int[totalAdj];
            var adjPatch = new int[totalAdj];
            var adjSign = new int[totalAdj];
            var adjWrite = new int[numCells];
            for (int c = 0; c < numCells; ++c)
                adjWrite[c] = adjOff[c];
            for (int pid = 0; pid < numCgPatches; ++pid) {
                int cf = sideCell[2 * pid], cb = sideCell[2 * pid + 1];
                if (cf != cb) {
                    int pf = adjWrite[cf]++;
                    adjTo[pf] = cb; adjPatch[pf] = pid; adjSign[pf] = 1;
                    int pb = adjWrite[cb]++;
                    adjTo[pb] = cf; adjPatch[pb] = pid; adjSign[pb] = -1;
                }
            }

            // Map every join_pieces root in firsts to the cell containing its front side (2 * cgPatch[r]).
            var cellRootDeg = new int[numCells];
            for (int k = 0; k < firsts.Count; ++k) {
                int r = firsts[k];
                cellRootDeg[sideCell[2 * cgPatch[r]]]++;
            }
            var cellRootOff = new int[numCells + 1];
            for (int c = 0; c < numCells; ++c)
                cellRootOff[c + 1] = cellRootOff[c] + cellRootDeg[c];
            var cellRootIds = new int[firsts.Count];
            var cellRootWrite = new int[numCells];
            for (int c = 0; c < numCells; ++c)
                cellRootWrite[c] = cellRootOff[c];
            for (int k = 0; k < firsts.Count; ++k) {
                int r = firsts[k];
                int c = sideCell[2 * cgPatch[r]];
                cellRootIds[cellRootWrite[c]++] = k;
            }

            // 6. Exact per-component anchoring (1 patch_winding ray per connected cell-graph component) + iterative DFS (§2.6).
            //    6a. The components and their start cells (the lowest cell of each), serially; integers only.
            var visited = new bool[numCells];
            var compStart = new List<int>();
            var reach = new int[numCells];
            for (int startCell = 0; startCell < numCells; ++startCell) {
                if (visited[startCell])
                    continue;
                compStart.Add(startCell);
                visited[startCell] = true;
                int rp = 0;
                reach[rp++] = startCell;
                while (rp > 0) {
                    int c = reach[--rp];
                    for (int pos = adjOff[c]; pos < adjOff[c + 1]; ++pos) {
                        int nc = adjTo[pos];
                        if (visited[nc] == false) {
                            visited[nc] = true;
                            reach[rp++] = nc;
                        }
                    }
                }
            }
            //    6b. One exact anchor ray per component, the components in parallel (as the per-patch path casts its rays).
            int[][] anchorWinding = cg_anchor_rays(compStart, anchorPatch, firstPiece, stack, closedTree, noOpen);
            if (Cancellation.IsCancellationRequested)
                return;
            CellGraphAnchorRays = compStart.Count;

            //    6c. The DFS from each start cell in ascending order, serially.
            Array.Clear(visited, 0, numCells);
            var w = new int[nm];
            int nonZeroCount = 0;
            var dfsStack = new CellDfsFrame[numCells];

            for (int comp = 0; comp < compStart.Count; ++comp) {
                int startCell = compStart[comp];
                if (Cancellation.IsCancellationRequested)
                    return;
                int[] anchorSparse = anchorWinding[comp];

                for (int k = 0; k < anchorSparse.Length; k += 2) {
                    int m = anchorSparse[k], val = anchorSparse[k + 1];
                    if (val != 0) {
                        w[m] = val;
                        nonZeroCount++;
                    }
                }

                visited[startCell] = true;
                cg_emit_cell(startCell, w, nonZeroCount, nm, cellRootOff, cellRootIds, patchWinding);
                int sp = 0;
                dfsStack[sp++] = new CellDfsFrame {
                    AdjPos = adjOff[startCell],
                    AdjEnd = adjOff[startCell + 1],
                    UndoPatch = -1,
                    UndoSign = 0
                };
                while (sp > 0) {
                    int idx = sp - 1;
                    int pos = dfsStack[idx].AdjPos;
                    if (pos < dfsStack[idx].AdjEnd) {
                        dfsStack[idx].AdjPos = pos + 1;
                        int nextCell = adjTo[pos];
                        if (visited[nextCell])
                            continue;
                        int crossPatch = adjPatch[pos];
                        int crossSign = adjSign[pos];
                        cg_apply_delta(output, firstPiece, patchDeltas, w, ref nonZeroCount, crossPatch, crossSign);
                        visited[nextCell] = true;
                        cg_emit_cell(nextCell, w, nonZeroCount, nm, cellRootOff, cellRootIds, patchWinding);
                        dfsStack[sp++] = new CellDfsFrame {
                            AdjPos = adjOff[nextCell],
                            AdjEnd = adjOff[nextCell + 1],
                            UndoPatch = crossPatch,
                            UndoSign = -crossSign
                        };
                    } else {
                        int undoP = dfsStack[idx].UndoPatch;
                        if (undoP >= 0)
                            cg_apply_delta(output, firstPiece, patchDeltas, w, ref nonZeroCount, undoP, dfsStack[idx].UndoSign);
                        sp--;
                    }
                }

                for (int k = 0; k < anchorSparse.Length; k += 2) {
                    int m = anchorSparse[k], val = anchorSparse[k + 1];
                    if (val != 0) {
                        w[m] = 0;
                        nonZeroCount--;
                    }
                }
            }
        }

        // The exact winding numbers in front of each component's anchor patch (the lowest patch on the front side of
        // the component's start cell): one patch_winding ray per component, each independent of the others and written
        // to its own slot (exact integers, no reduction across threads), with a candidate list per worker; the same
        // evaluation the per-patch path runs in parallel, one per patch. Many disjoint components (one anchor each) would
        // otherwise cast their rays serially.
        int[][] cg_anchor_rays(List<int> compStart, int[] anchorPatch, int[] firstPiece, List<int>[] stack,
            TriangleBoxTree closedTree, List<int> noOpen)
        {
            var anchorWinding = new int[compStart.Count][];
            gParallel.ForRange(compStart.Count, () => new List<int>(), (k, candidates) => {
                if (Cancellation.IsCancellationRequested)
                    return;
                int fp = firstPiece[anchorPatch[compStart[k]]];
                anchorWinding[k] = patch_winding(fp, stack[fp], closedTree, noOpen, candidates);
            });
            return anchorWinding;
        }

        /// <summary> internal diagnostic: parallel components merged by ExactPlanarSimplify in the last Compute </summary>
        internal int SimplifyParallelComponents;
        /// <summary> internal diagnostic: holes of ExactPlanarSimplify that kernel_ears left to ear_clip in the last Compute (0 for a
        /// valid arrangement, docs/internal/design/PLANAR_SIMPLIFY_REGIONS.md section 9) </summary>
        internal long SimplifyKernelFallbacks;
        /// <summary> internal diagnostic: sum of removed-vertex degrees in ExactPlanarSimplify in the last Compute </summary>
        internal long SimplifyRemoveDegreeSum;
        /// <summary> internal diagnostic: edge-lookup scans in ExactPlanarSimplify.delaunay / local_delaunay in the last Compute </summary>
        internal long SimplifyDelaunayScans;
        /// <summary> tests and benchmarks: false runs ExactPlanarSimplify as before V2 (ear_clip) </summary>
        internal bool SimplifyKernelEars = true;
        /// <summary> tests and benchmarks: false runs ExactPlanarSimplify in ComparePoints order (Step A) instead of dynamic min-degree order (Step B) </summary>
        internal bool SimplifyMinDegreeOrder = true;
    }
}
