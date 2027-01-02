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

        // O(1) exact normal dot sign for two triangles on the same CanonicalPlane (falls back to ExactLimbSigns.Dot otherwise).
        // Proof:
        //   Both ExactMeshArrangement.Candidates.cs (same_plane checks all six exact 2x2 minors of (A, B, C, D)) and
        //   ExactMeshArrangementRegions.LinearPairs.cs (coplanar_with_ref / NormalizedPlaneKey.FromPlane) assign the same
        //   CanonicalPlane only when (N_j, D_j) = lambda * (N_i, D_i) for a nonzero rational lambda != 0 on non-degenerate
        //   triangles (||N_i|| > 0). Scaling all three normal components by |lambda| > 0 preserves component-magnitude ordering
        //   and exact ties, so both triangles pick the same dominant axis a (Ti.Axis == Tj.Axis) with |N_{i,a}| > 0.
        //   On axis a, N_{j,a} = lambda * N_{i,a}, so:
        //     sign(N_i . N_j) = sign(lambda * ||N_i||^2) = sign(lambda) = sign(N_{i,a}) * sign(N_{j,a}) = Ti.Sign * Tj.Sign.
        //   This holds identically for both orientations (lambda > 0 and lambda < 0) and every dominant axis in {0, 1, 2}.
        //   Checking Ti.Axis == Tj.Axis guards against any future change to plane-representative invariants.
        [MethodImpl(JitHints.Optimize)]
        internal int same_plane_normal_dot_sign(int si, int sj)
        {
            if (si == sj)
                return 1;
            var Ti = arr.Triangles[si];
            var Tj = arr.Triangles[sj];
            if (arr.CanonicalPlane(4 * si) == arr.CanonicalPlane(4 * sj) && Ti.Axis == Tj.Axis)
                return Ti.Sign * Tj.Sign;
            return ExactLimbSigns.Dot(Ti.NX, Ti.NY, Ti.NZ, Tj.NX, Tj.NY, Tj.NZ);
        }

        internal struct BigVec3
        {
            public BigInteger X, Y, Z;
        }

        [MethodImpl(JitHints.Optimize)]
        static BigVec3 bv_diff(ExactPoint3 p, ExactPoint3 q)
        {
            return new BigVec3 {
                X = p.X * q.W - q.X * p.W,
                Y = p.Y * q.W - q.Y * p.W,
                Z = p.Z * q.W - q.Z * p.W
            };
        }

        [MethodImpl(JitHints.Optimize)]
        static BigVec3 bv_cross(BigVec3 a, BigVec3 b)
        {
            return new BigVec3 {
                X = a.Y * b.Z - a.Z * b.Y,
                Y = a.Z * b.X - a.X * b.Z,
                Z = a.X * b.Y - a.Y * b.X
            };
        }

        [MethodImpl(JitHints.Optimize)]
        static BigInteger bv_dot(BigVec3 a, BigVec3 b)
        {
            return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        }

        // Reusable per-worker scratch buffers for classify_cell_graph (zero Dictionary/List.Sort/closure allocations).
        internal sealed class CgRadialScratch
        {
            public BigVec3[] Dir = new BigVec3[8];
            public int[] Half = new int[8];
            public int[] Order = new int[8];
            public int[] TmpOrder = new int[8];
            public int[] DirSign = new int[8];
            public List<int> ChainEdges;
            public List<int> ChainVerts;

            public void Ensure(int deg)
            {
                if (Dir.Length < deg) {
                    int cap = Math.Max(deg, Dir.Length * 2);
                    Dir = new BigVec3[cap];
                    Half = new int[cap];
                    Order = new int[cap];
                    TmpOrder = new int[cap];
                    DirSign = new int[cap];
                }
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static int cg_radial_cmp(int a, int b, BigVec3 axis, BigVec3[] dir, int[] half)
        {
            int c = half[a].CompareTo(half[b]);
            if (c == 0 && (half[a] & 1) == 1)
                c = -bv_dot(bv_cross(axis, dir[a]), dir[b]).Sign;
            return (c != 0) ? c : a.CompareTo(b);
        }

        // Exact cyclic order of bePieces[st .. st + deg - 1] around Low -> High, writing local indices 0..deg-1 into sc.Order
        // and half-edge directions (+1 / -1 / 0) into sc.DirSign. Bit-identical math to radial_order without heap Dictionaries.
        [MethodImpl(JitHints.Optimize)]
        internal static void cg_radial_order(ExactMeshArrangement arr, List<ExactMeshArrangement.OutputTriangle> output, int[] bePieces, int st, int deg, int u, int v, CgRadialScratch sc)
        {
            if (arr.ComparePoints(u, v) > 0) {
                int tmp = u; u = v; v = tmp;
            }
            sc.Ensure(deg);
            BigVec3[] dir = sc.Dir;
            int[] half = sc.Half;
            int[] order = sc.Order;
            int[] dirSign = sc.DirSign;

            ExactPoint3 U = arr.Exact(u), V = arr.Exact(v);
            BigVec3 axis = bv_diff(V, U);
            BigVec3 y = default(BigVec3);
            for (int k = 0; k < deg; ++k) {
                var ot = output[bePieces[st + k]];
                BigVec3 d = bv_diff(arr.Exact(ot.A + ot.B + ot.C - u - v), U);
                if (k == 0)
                    y = bv_cross(axis, d);
                dir[k] = d;
                int s = bv_dot(y, d).Sign;
                half[k] = (s > 0) ? 1 : (s < 0) ? 3 : (bv_dot(bv_cross(axis, d), y).Sign > 0) ? 0 : 2;
                order[k] = k;
            }
            if (deg <= 32) {
                for (int i = 1; i < deg; ++i) {
                    int key = order[i];
                    int j = i - 1;
                    while (j >= 0 && cg_radial_cmp(order[j], key, axis, dir, half) > 0) {
                        order[j + 1] = order[j];
                        j--;
                    }
                    order[j + 1] = key;
                }
            } else {
                int[] src = order, dst = sc.TmpOrder;
                for (int width = 1; width < deg; width <<= 1) {
                    for (int lo = 0; lo < deg; lo += width << 1) {
                        int mid = Math.Min(lo + width, deg);
                        int hi = Math.Min(lo + (width << 1), deg);
                        int p = lo, q = mid, outIdx = lo;
                        while (p < mid && q < hi) {
                            if (cg_radial_cmp(src[p], src[q], axis, dir, half) <= 0)
                                dst[outIdx++] = src[p++];
                            else
                                dst[outIdx++] = src[q++];
                        }
                        while (p < mid) dst[outIdx++] = src[p++];
                        while (q < hi) dst[outIdx++] = src[q++];
                    }
                    int[] swap = src; src = dst; dst = swap;
                }
                if (src != order)
                    Array.Copy(src, 0, order, 0, deg);
            }
            for (int k = 0; k < deg; ++k) {
                var ot = output[bePieces[st + order[k]]];
                dirSign[k] = runs_piece(ot, u, v) ? 1 : runs_piece(ot, v, u) ? -1 : 0;
            }
        }

        // Canonical sorted sparse wall delta for representative piece i:
        // null represents the common single-entry [(output[i].Mesh, +1)];
        // noWinding (length 0) represents an empty net delta (e.g. two opposite coplanar faces of one mesh cancelling);
        // otherwise alternating [m0, d0, m1, d1, ...] in strictly ascending mesh order with d_k != 0.
        [MethodImpl(JitHints.Optimize)]
        int[] cg_canonical_delta(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, int i, ref List<int> scratchM, ref List<int> scratchD)
        {
            List<int> st = stack[i];
            if (st == null) {
                int often = arr.WeightOf(output[i].Source);
                return often == 1 ? null : new int[] { output[i].Mesh, often };
            }
            if (scratchM == null) {
                scratchM = new List<int>(st.Count);
                scratchD = new List<int>(st.Count);
            } else {
                scratchM.Clear();
                scratchD.Clear();
            }
            int srcIdx = output[i].Source;
            for (int k = 0; k < st.Count; ++k) {
                int ti = st[k];
                if (RegionClipping && region_listed_before(st, ti))
                    continue;
                var U = arr.Triangles[ti];
                int s = same_plane_normal_dot_sign(srcIdx, ti) > 0 ? arr.WeightOf(ti) : -arr.WeightOf(ti);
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
            int ndot = same_plane_normal_dot_sign(output[ti].Source, output[tj].Source);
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

        // Filtered degree-4 Orient3d fast path (§2.4): returns 1 (Fast Case 1), 2 (Fast Case 2), or 0 (fall back to cg_radial_order).
        [MethodImpl(JitHints.Optimize)]
        int cg_try_deg4_fast(List<ExactMeshArrangement.OutputTriangle> output, int u, int v,
            int t0, int t1, int t2, int t3, out int o0, out int o1, out int o2, out int o3)
        {
            o0 = o1 = o2 = o3 = -1;
            if (DisableFilters)
                return 0;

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
                    return 1;
                }
                return 0;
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
                return 2;
            }
            return 0;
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
            int[] bePieces, int st, CgRadialScratch sc, ref int fast1, ref int fast2, ref int radFb,
            out int o0, out int o1, out int o2, out int o3)
        {
            int t0 = bePieces[st], t1 = bePieces[st + 1], t2 = bePieces[st + 2], t3 = bePieces[st + 3];
            int hit = cg_try_deg4_fast(output, u, v, t0, t1, t2, t3, out o0, out o1, out o2, out o3);
            if (hit == 1) { fast1++; return; }
            if (hit == 2) { fast2++; return; }
            radFb++;
            cg_radial_order(arr, output, bePieces, st, 4, u, v, sc);
            int[] ord = sc.Order;
            o0 = bePieces[st + ord[0]];
            o1 = bePieces[st + ord[1]];
            o2 = bePieces[st + ord[2]];
            o3 = bePieces[st + ord[3]];
        }

        [MethodImpl(JitHints.Optimize)]
        static void cg_glue_deg4(List<ExactMeshArrangement.OutputTriangle> output, int[] cgPatch, int[] cellParent,
            int u, int v, int o0, int o1, int o2, int o3, bool atomic)
        {
            int p0 = cgPatch[o0], p1 = cgPatch[o1], p2 = cgPatch[o2], p3 = cgPatch[o3];
            int d0 = runs_piece(output[o0], u, v) ? 1 : -1;
            int d1 = runs_piece(output[o1], u, v) ? 1 : -1;
            int d2 = runs_piece(output[o2], u, v) ? 1 : -1;
            int d3 = runs_piece(output[o3], u, v) ? 1 : -1;
            ExactMeshEdgeGroups.Union(cellParent, cg_after(p0, d0), cg_before(p1, d1), atomic);
            ExactMeshEdgeGroups.Union(cellParent, cg_after(p1, d1), cg_before(p2, d2), atomic);
            ExactMeshEdgeGroups.Union(cellParent, cg_after(p2, d2), cg_before(p3, d3), atomic);
            ExactMeshEdgeGroups.Union(cellParent, cg_after(p3, d3), cg_before(p0, d0), atomic);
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
        int cg_compare_edge(int[] beU, int[] beV, int eA, int eB)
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
        static int cg_chain_next(int eIdx, int v, int[] bndVertDeg, int[] bndVertEdge0, int[] bndVertEdge1,
            bool[] isChainable, int[] k0, int[] k1, int[] k2, int[] k3)
        {
            if (bndVertDeg[v] != 2)
                return -1;
            int nextE = (bndVertEdge0[v] == eIdx) ? bndVertEdge1[v] : bndVertEdge0[v];
            if (isChainable[nextE] == false
                || k0[nextE] != k0[eIdx] || k1[nextE] != k1[eIdx]
                || k2[nextE] != k2[eIdx] || k3[nextE] != k3[eIdx])
                return -1;
            return nextE;
        }

        [MethodImpl(JitHints.Optimize)]
        static void cg_glue_chain(List<ExactMeshArrangement.OutputTriangle> output, int[] cgPatch, int[] cellParent,
            int[] beU, int[] beV, int[] beStart, int[] bePieces, List<int> chainEdges, List<int> chainVerts,
            int o0, int o1, int o2, int o3, int chainLen, bool atomic)
        {
            int headE = chainEdges[0];
            int hu = beU[headE], hv = beV[headE];
            cg_glue_deg4(output, cgPatch, cellParent, hu, hv, o0, o1, o2, o3, atomic);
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
                    cg_glue_deg4(output, cgPatch, cellParent, ku, kv, k0t, k1t, k2t, k3t, atomic);
                }
            }
        }

        [MethodImpl(JitHints.Optimize)]
        void cg_scan_edges_all(List<ExactMeshArrangement.OutputTriangle> output, bool[] representative, int[][] deltas, int[] cgParent,
            ref long[] edgeKeys, ref int[] edgeTri, out int numBnd, out int[] beU, out int[] beV, out int[] beStart, out int[] beLen, out int[] bePieces)
        {
            long[] ek = edgeKeys;
            int[] et = edgeTri;
            int mEdges = ek.Length;
            int eBlocks = ExactMeshEdgeGroups.Blocks(mEdges);
            int ePer = ExactMeshEdgeGroups.Per(mEdges, eBlocks);
            bool atomicCg = eBlocks > 1;
            var blkU = new List<int>[eBlocks];
            var blkV = new List<int>[eBlocks];
            var blkLen = new List<int>[eBlocks];
            var blkPieces = new List<int>[eBlocks];

            ExactMeshEdgeGroups.ForBlocks(eBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int hi = Math.Min(mEdges, (b + 1) * ePer), g0 = b * ePer;
                while (g0 > 0 && g0 < hi && ek[g0] == ek[g0 - 1])
                    g0++;
                var bU = new List<int>();
                var bV = new List<int>();
                var bLen = new List<int>();
                var bPieces = new List<int>();
                var repAtEdge = new List<int>(8);
                for (int g1; g0 < hi; g0 = g1) {
                    long key = ek[g0];
                    g1 = g0 + 1;
                    while (g1 < mEdges && ek[g1] == key) g1++;

                    repAtEdge.Clear();
                    int prev = -1;
                    for (int g = g0; g < g1; ++g) {
                        int t = et[g];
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
                        int a = repAtEdge[0], bb = repAtEdge[1];
                        // (the direction guard: a and b are the only walls at the edge, so a turn around it gives
                        // d_a * delta(a) + d_b * delta(b) = 0 (d = +-1 the half-edge direction); with equal directions and equal
                        // deltas both deltas are zero (two zero-net stacks, e.g. a zero-thickness input whose stacks have
                        // representatives of opposite orientation). Merging them would change no winding number, but the merged
                        // patch would have no consistent front side and would glue the cells on both sides of the wall into one;
                        // the guard keeps every cell-graph patch oriented (EXACT_MESH_PARTITION.md section 2.3,
                        // ExactBooleanCellGraphTests.DegreeTwoSameDirection_ZeroNetStacks_StayApartAndMatchPerPatch))
                        if (runs_piece(output[a], u, v) != runs_piece(output[bb], u, v) && cg_same_delta(output, deltas, a, bb)) {
                            ExactMeshEdgeGroups.Union(cgParent, a, bb, atomicCg);
                            continue;
                        }
                    }
                    if (arr.ComparePoints(u, v) > 0) {
                        int tmp = u; u = v; v = tmp;
                    }
                    bU.Add(u);
                    bV.Add(v);
                    bLen.Add(deg);
                    for (int k = 0; k < deg; ++k)
                        bPieces.Add(repAtEdge[k]);
                }
                blkU[b] = bU;
                blkV[b] = bV;
                blkLen[b] = bLen;
                blkPieces[b] = bPieces;
            });

            // Release the full 3n edge arrays before allocating the boundary-edge arrays.
            ek = null;
            et = null;
            edgeKeys = null;
            edgeTri = null;

            var beEdgeOff = new int[eBlocks + 1];
            var bePieceOff = new int[eBlocks + 1];
            for (int b = 0; b < eBlocks; ++b) {
                beEdgeOff[b + 1] = beEdgeOff[b] + blkU[b].Count;
                bePieceOff[b + 1] = bePieceOff[b] + blkPieces[b].Count;
            }
            numBnd = beEdgeOff[eBlocks];
            int totalBndPieces = bePieceOff[eBlocks];
            var outU = new int[numBnd];
            var outV = new int[numBnd];
            var outStart = new int[numBnd];
            var outLen = new int[numBnd];
            var outPieces = new int[totalBndPieces];

            ExactMeshEdgeGroups.ForBlocks(eBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                var bU = blkU[b];
                var bV = blkV[b];
                var bLen = blkLen[b];
                var bPieces = blkPieces[b];
                int eOff = beEdgeOff[b], pOff = bePieceOff[b];
                int cnt = bU.Count;
                int pCur = pOff;
                for (int k = 0; k < cnt; ++k) {
                    int idx = eOff + k;
                    outU[idx] = bU[k];
                    outV[idx] = bV[k];
                    outStart[idx] = pCur;
                    int d = bLen[k];
                    outLen[idx] = d;
                    pCur += d;
                }
                int pCnt = bPieces.Count;
                for (int k = 0; k < pCnt; ++k)
                    outPieces[pOff + k] = bPieces[k];
                blkU[b] = null;
                blkV[b] = null;
                blkLen[b] = null;
                blkPieces[b] = null;
            });
            beU = outU;
            beV = outV;
            beStart = outStart;
            beLen = outLen;
            bePieces = outPieces;
        }

        [MethodImpl(JitHints.Optimize)]
        void classify_cell_graph(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, bool[] representative,
            ref long[] edgeKeys, ref int[] edgeTri, List<int> firsts, int[][] patchWinding,
            TriangleBoxTree closedTree, List<int> noOpen, int nm)
        {
            int n = output.Count;
            // 1. Canonical stack deltas for representative pieces (§2.3), parallel over disjoint piece ranges.
            var deltas = new int[n][];
            int nBlocks = ExactMeshEdgeGroups.Blocks(n);
            int nPer = ExactMeshEdgeGroups.Per(n, nBlocks);
            ExactMeshEdgeGroups.ForBlocks(nBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * nPer, hi = Math.Min(n, lo + nPer);
                List<int> scratchM = null, scratchD = null;
                for (int i = lo; i < hi; ++i)
                    if (representative[i] && (stack[i] != null || TriangleWeights != null))
                        deltas[i] = cg_canonical_delta(output, stack, i, ref scratchM, ref scratchD);
            });

            // 2. Build cell-graph patches (cgPatch) by merging across degree-2 representative-piece edges with
            //    opposite half-edge directions and identical canonical stack deltas; record all remaining edges as
            //    patch-boundary edges (§2.3). Block-parallel scan + atomic min-root union-find (order-independent roots).
            var cgParent = new int[n];
            ExactMeshEdgeGroups.ForBlocks(nBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * nPer, hi = Math.Min(n, lo + nPer);
                for (int i = lo; i < hi; ++i)
                    cgParent[i] = i;
            });

            int numBnd;
            int[] beU, beV, beStart, beLen, bePieces;
            cg_scan_edges_all(output, representative, deltas, cgParent, ref edgeKeys, ref edgeTri, out numBnd, out beU, out beV, out beStart, out beLen, out bePieces);

            int numPoints = arr.PointCount;
            var bndVertDeg = new int[numPoints];
            var bndVertEdge0 = new int[numPoints];
            var bndVertEdge1 = new int[numPoints];
            for (int eIdx = 0; eIdx < numBnd; ++eIdx) {
                int u = beU[eIdx], v = beV[eIdx];
                int du = bndVertDeg[u];
                if (du == 0) bndVertEdge0[u] = eIdx;
                else if (du == 1) bndVertEdge1[u] = eIdx;
                bndVertDeg[u] = du + 1;

                int dv = bndVertDeg[v];
                if (dv == 0) bndVertEdge0[v] = eIdx;
                else if (dv == 1) bndVertEdge1[v] = eIdx;
                bndVertDeg[v] = dv + 1;
            }

            // Compact cgPatch ids deterministically by lowest representative piece index (3-pass parallel compaction).
            var patchBlockStart = new int[nBlocks + 1];
            ExactMeshEdgeGroups.ForBlocks(nBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * nPer, hi = Math.Min(n, lo + nPer), c = 0;
                for (int i = lo; i < hi; ++i)
                    if (representative[i] && cgParent[i] == i)
                        c++;
                patchBlockStart[b + 1] = c;
            });
            for (int b = 0; b < nBlocks; ++b)
                patchBlockStart[b + 1] += patchBlockStart[b];
            int numCgPatches = patchBlockStart[nBlocks];
            CellGraphPatches = numCgPatches;
            var cgPatch = new int[n];
            var firstPiece = new int[numCgPatches];
            ExactMeshEdgeGroups.ForBlocks(nBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * nPer, hi = Math.Min(n, lo + nPer), next = patchBlockStart[b];
                for (int i = lo; i < hi; ++i) {
                    if (representative[i] == false) {
                        cgPatch[i] = -1;
                    } else if (cgParent[i] == i) {
                        cgPatch[i] = next;
                        firstPiece[next++] = i;
                    }
                }
            });
            ExactMeshEdgeGroups.ForBlocks(nBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * nPer, hi = Math.Min(n, lo + nPer);
                for (int i = lo; i < hi; ++i)
                    if (representative[i] && cgParent[i] != i)
                        cgPatch[i] = cgPatch[ExactMeshEdgeGroups.Find(cgParent, i)];
            });
            cgParent = null;
            patchBlockStart = null;
            var patchDeltas = new int[numCgPatches][];
            for (int pid = 0; pid < numCgPatches; ++pid)
                patchDeltas[pid] = deltas[firstPiece[pid]];
            deltas = null;

            // 3. Patch-boundary radial sort, connected-chain dedup, and cell union-find (§2.4, §2.6).
            int numSides = 2 * numCgPatches;
            var cellParent = new int[numSides];
            int sBlocks = ExactMeshEdgeGroups.Blocks(numSides);
            int sPer = ExactMeshEdgeGroups.Per(numSides, sBlocks);
            ExactMeshEdgeGroups.ForBlocks(sBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * sPer, hi = Math.Min(numSides, lo + sPer);
                for (int s = lo; s < hi; ++s)
                    cellParent[s] = s;
            });

            int bBlocks = ExactMeshEdgeGroups.Blocks(numBnd);
            int bPer = ExactMeshEdgeGroups.Per(numBnd, bBlocks);
            bool[] isChainable = CellGraphChainDedup ? new bool[numBnd] : null;
            int[] chainKey0 = CellGraphChainDedup ? new int[numBnd] : null;
            int[] chainKey1 = CellGraphChainDedup ? new int[numBnd] : null;
            int[] chainKey2 = CellGraphChainDedup ? new int[numBnd] : null;
            int[] chainKey3 = CellGraphChainDedup ? new int[numBnd] : null;
            byte[] chainMask = CellGraphChainDedup ? new byte[numBnd] : null;
            byte[] chainVisited = CellGraphChainDedup ? new byte[numBnd] : null;

            if (CellGraphChainDedup) {
                ExactMeshEdgeGroups.ForBlocks(bBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                    int lo = b * bPer, hi = Math.Min(numBnd, lo + bPer);
                    for (int eIdx = lo; eIdx < hi; ++eIdx) {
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
                });
                ExactMeshEdgeGroups.ForBlocks(bBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                    int lo = b * bPer, hi = Math.Min(numBnd, lo + bPer);
                    for (int eIdx = lo; eIdx < hi; ++eIdx) {
                        if (isChainable[eIdx] == false)
                            continue;
                        byte mask = 0;
                        if (cg_chain_next(eIdx, beU[eIdx], bndVertDeg, bndVertEdge0, bndVertEdge1, isChainable, chainKey0, chainKey1, chainKey2, chainKey3) >= 0)
                            mask |= 1;
                        if (cg_chain_next(eIdx, beV[eIdx], bndVertDeg, bndVertEdge0, bndVertEdge1, isChainable, chainKey0, chainKey1, chainKey2, chainKey3) >= 0)
                            mask |= 2;
                        chainMask[eIdx] = mask;
                    }
                });
            }

            bool atomicCell = bBlocks > 1;
            var blkReused = new int[bBlocks];
            var blkFast1 = new int[bBlocks];
            var blkFast2 = new int[bBlocks];
            var blkRadFb = new int[bBlocks];

            ExactMeshEdgeGroups.ForBlocks(bBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * bPer, hi = Math.Min(numBnd, lo + bPer);
                var sc = new CgRadialScratch();
                int reused = 0, f1 = 0, f2 = 0, rfb = 0;
                for (int eIdx = lo; eIdx < hi; ++eIdx) {
                    if ((eIdx & 63) == 0 && Cancellation.IsCancellationRequested)
                        return;
                    int deg = beLen[eIdx];
                    if (deg < 2)
                        continue;
                    int u = beU[eIdx], v = beV[eIdx], st = beStart[eIdx];
                    if (deg == 2) {
                        int a = bePieces[st], bb = bePieces[st + 1];
                        int da = runs_piece(output[a], u, v) ? 1 : -1;
                        int db = runs_piece(output[bb], u, v) ? 1 : -1;
                        int pa = cgPatch[a], pb = cgPatch[bb];
                        ExactMeshEdgeGroups.Union(cellParent, cg_after(pa, da), cg_before(pb, db), atomicCell);
                        ExactMeshEdgeGroups.Union(cellParent, cg_after(pb, db), cg_before(pa, da), atomicCell);
                        continue;
                    }
                    if (deg == 4) {
                        if (CellGraphChainDedup && isChainable[eIdx]) {
                            byte mask = chainMask[eIdx];
                            if (mask == 3)
                                continue; // interior of open chain or closed loop (closed loops run in Pass 3b-iii)
                            if (mask == 0) {
                                int i0, i1, i2, i3;
                                cg_order_deg4(output, u, v, bePieces, st, sc, ref f1, ref f2, ref rfb, out i0, out i1, out i2, out i3);
                                cg_glue_deg4(output, cgPatch, cellParent, u, v, i0, i1, i2, i3, atomicCell);
                                continue;
                            }
                            // Open chain endpoint (mask == 1: step via u; mask == 2: step via v).
                            var chainEdges = sc.ChainEdges ?? (sc.ChainEdges = new List<int>(16));
                            var chainVerts = sc.ChainVerts ?? (sc.ChainVerts = new List<int>(17));
                            chainEdges.Clear();
                            chainVerts.Clear();
                            chainEdges.Add(eIdx);
                            int startV = (mask == 2) ? u : v;
                            int curV = (mask == 2) ? v : u;
                            chainVerts.Add(startV);
                            chainVerts.Add(curV);
                            int curE = eIdx;
                            while (true) {
                                int nextE = cg_chain_next(curE, curV, bndVertDeg, bndVertEdge0, bndVertEdge1, isChainable, chainKey0, chainKey1, chainKey2, chainKey3);
                                if (nextE < 0)
                                    break;
                                int nextV = (beU[nextE] == curV) ? beV[nextE] : beU[nextE];
                                chainEdges.Add(nextE);
                                chainVerts.Add(nextV);
                                curE = nextE;
                                curV = nextV;
                            }
                            int otherE = curE;
                            if (eIdx > otherE)
                                continue; // the smaller endpoint owns this chain
                            int chainLen = chainEdges.Count;
                            for (int k = 0; k < chainLen; ++k)
                                chainVisited[chainEdges[k]] = 1;
                            if (chainLen >= 2 && cg_compare_edge(beU, beV, otherE, eIdx) < 0) {
                                chainEdges.Reverse();
                                chainVerts.Reverse();
                            }
                            int headE = chainEdges[0];
                            int o0, o1, o2, o3;
                            cg_order_deg4(output, beU[headE], beV[headE], bePieces, beStart[headE], sc, ref f1, ref f2, ref rfb, out o0, out o1, out o2, out o3);
                            cg_glue_chain(output, cgPatch, cellParent, beU, beV, beStart, bePieces, chainEdges, chainVerts, o0, o1, o2, o3, chainLen, atomicCell);
                            reused += chainLen - 1;
                            continue;
                        }

                        int u0, u1, u2, u3;
                        cg_order_deg4(output, u, v, bePieces, st, sc, ref f1, ref f2, ref rfb, out u0, out u1, out u2, out u3);
                        cg_glue_deg4(output, cgPatch, cellParent, u, v, u0, u1, u2, u3, atomicCell);
                        continue;
                    }

                    // Degree 3 or >= 5: exact BigInteger cg_radial_order fallback.
                    rfb++;
                    cg_radial_order(arr, output, bePieces, st, deg, u, v, sc);
                    int[] ord = sc.Order;
                    int[] ds = sc.DirSign;
                    for (int j = 0; j < deg; ++j) {
                        int jNext = (j + 1 == deg) ? 0 : j + 1;
                        int dp = ds[j], dq = ds[jNext];
                        if (dp == 0 || dq == 0)
                            continue;
                        int p = bePieces[st + ord[j]];
                        int q = bePieces[st + ord[jNext]];
                        ExactMeshEdgeGroups.Union(cellParent, cg_after(cgPatch[p], dp), cg_before(cgPatch[q], dq), atomicCell);
                    }
                }
                blkReused[b] = reused;
                blkFast1[b] = f1;
                blkFast2[b] = f2;
                blkRadFb[b] = rfb;
            });

            if (Cancellation.IsCancellationRequested)
                return;

            int totReused = 0, totF1 = 0, totF2 = 0, totRfb = 0;
            for (int b = 0; b < bBlocks; ++b) {
                totReused += blkReused[b];
                totF1 += blkFast1[b];
                totF2 += blkFast2[b];
                totRfb += blkRadFb[b];
            }

            // Pass 3b-iii: closed degree-4 chains (every edge has chainMask == 3 and was not visited by an open chain).
            if (CellGraphChainDedup) {
                var loopEdges = new List<int>();
                var loopVerts = new List<int>();
                var loopEdgeOff = new List<int>();
                var loopVertOff = new List<int>();
                for (int eIdx = 0; eIdx < numBnd; ++eIdx) {
                    if (chainMask[eIdx] != 3 || chainVisited[eIdx] != 0)
                        continue;
                    if (Cancellation.IsCancellationRequested)
                        return;
                    loopEdgeOff.Add(loopEdges.Count);
                    loopVertOff.Add(loopVerts.Count);
                    int u = beU[eIdx], v = beV[eIdx];
                    loopEdges.Add(eIdx);
                    loopVerts.Add(u);
                    loopVerts.Add(v);
                    chainVisited[eIdx] = 1;
                    int curE = eIdx, curV = v;
                    while (true) {
                        int nextE = cg_chain_next(curE, curV, bndVertDeg, bndVertEdge0, bndVertEdge1, isChainable, chainKey0, chainKey1, chainKey2, chainKey3);
                        if (nextE < 0 || nextE == eIdx)
                            break;
                        chainVisited[nextE] = 1;
                        int nextV = (beU[nextE] == curV) ? beV[nextE] : beU[nextE];
                        loopEdges.Add(nextE);
                        loopVerts.Add(nextV);
                        curE = nextE;
                        curV = nextV;
                    }
                }
                int numLoops = loopEdgeOff.Count;
                if (numLoops > 0) {
                    loopEdgeOff.Add(loopEdges.Count);
                    loopVertOff.Add(loopVerts.Count);
                    int lBlocks = numLoops < 64 ? 1 : Math.Min(numLoops, 64);
                    int lPer = ExactMeshEdgeGroups.Per(numLoops, lBlocks);
                    bool atomicLoop = lBlocks > 1;
                    var lReused = new int[lBlocks];
                    var lFast1 = new int[lBlocks];
                    var lFast2 = new int[lBlocks];
                    var lRadFb = new int[lBlocks];
                    ExactMeshEdgeGroups.ForBlocks(lBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                        int lo = b * lPer, hi = Math.Min(numLoops, lo + lPer);
                        var sc = new CgRadialScratch();
                        var cEdges = new List<int>(16);
                        var cVerts = new List<int>(17);
                        int reused = 0, f1 = 0, f2 = 0, rfb = 0;
                        for (int li = lo; li < hi; ++li) {
                            if (Cancellation.IsCancellationRequested)
                                return;
                            int e0Off = loopEdgeOff[li], L = loopEdgeOff[li + 1] - e0Off;
                            int v0Off = loopVertOff[li];
                            int bestIdx = 0;
                            for (int k = 1; k < L; ++k)
                                if (cg_compare_edge(beU, beV, loopEdges[e0Off + k], loopEdges[e0Off + bestIdx]) < 0)
                                    bestIdx = k;
                            int bestE = loopEdges[e0Off + bestIdx];
                            bool fwdAtBest = (beU[bestE] == loopVerts[v0Off + bestIdx] && beV[bestE] == loopVerts[v0Off + bestIdx + 1]);
                            cEdges.Clear();
                            cVerts.Clear();
                            if (fwdAtBest) {
                                for (int s = 0; s < L; ++s) {
                                    int idx = (bestIdx + s) % L;
                                    cEdges.Add(loopEdges[e0Off + idx]);
                                    cVerts.Add(loopVerts[v0Off + idx]);
                                }
                                cVerts.Add(loopVerts[v0Off + bestIdx]);
                            } else {
                                for (int s = 0; s < L; ++s) {
                                    int idx = (bestIdx - s + L) % L;
                                    cEdges.Add(loopEdges[e0Off + idx]);
                                    cVerts.Add(loopVerts[v0Off + idx + 1]);
                                }
                                cVerts.Add(loopVerts[v0Off + bestIdx + 1]);
                            }
                            int headE = cEdges[0];
                            int o0, o1, o2, o3;
                            cg_order_deg4(output, beU[headE], beV[headE], bePieces, beStart[headE], sc, ref f1, ref f2, ref rfb, out o0, out o1, out o2, out o3);
                            cg_glue_chain(output, cgPatch, cellParent, beU, beV, beStart, bePieces, cEdges, cVerts, o0, o1, o2, o3, L, atomicLoop);
                            reused += L - 1;
                        }
                        lReused[b] = reused;
                        lFast1[b] = f1;
                        lFast2[b] = f2;
                        lRadFb[b] = rfb;
                    });
                    if (Cancellation.IsCancellationRequested)
                        return;
                    for (int b = 0; b < lBlocks; ++b) {
                        totReused += lReused[b];
                        totF1 += lFast1[b];
                        totF2 += lFast2[b];
                        totRfb += lRadFb[b];
                    }
                }
            }

            CellGraphChainReused = totReused;
            CellGraphFastCase1 = totF1;
            CellGraphFastCase2 = totF2;
            CellGraphRadialFallbacks = totRfb;

            // 4. Compact cells deterministically by lowest side index (§2.6), parallel via ExactMeshEdgeGroups.NumberClasses.
            int numCells = ExactMeshEdgeGroups.NumberClasses(cellParent, out int[] sideCell, out _);
            CellGraphCells = numCells;
            cellParent = null;
            isChainable = null;
            chainKey0 = chainKey1 = chainKey2 = chainKey3 = null;
            chainMask = null;
            chainVisited = null;
            beU = beV = beStart = beLen = bePieces = null;
            bndVertDeg = bndVertEdge0 = bndVertEdge1 = null;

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
            cgPatch = null;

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
