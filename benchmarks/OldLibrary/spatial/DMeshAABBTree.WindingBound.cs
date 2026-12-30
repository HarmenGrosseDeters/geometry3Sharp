using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

// Box tree: the certified error bound of the fast winding number
namespace g3
{
    public partial class DMeshAABBTree3
    {
        // Dimensionless signed order-3 octupole tensor and conservative cubic moment for
        // fast-winding error certification (docs/internal/design/FWN_OPEN_PROPAGATION_BOUND.md).
        // Normalized by RBound = max(R, max_v |v - cen|) * (1 + 1e-12) so cache entries stay O(1) across 2^k scales.
        struct FWNBoundInfo
        {
            public double RBound;
            public double M3Norm;
            public double Drift;    // what rounding moves the triangles of the box (see eval_box_octupole_and_bound)
            public double S00, S01, S02, S03, S04, S05;
            public double S10, S11, S12, S13, S14, S15;
            public double S20, S21, S22, S23, S24, S25;
        }

        struct BoundCluster
        {
            public int BoxIndex;
            public double W;
            public double T3;
            public double B4;
        }

        struct Top4Clusters
        {
            public BoundCluster C0, C1, C2, C3;
            public int Count;

            static bool beats(double a, double b)
            {
                bool aInf = double.IsPositiveInfinity(a) || double.IsNaN(a);
                bool bInf = double.IsPositiveInfinity(b) || double.IsNaN(b);
                if (aInf) return !bInf;
                if (bInf) return false;
                return a > b;
            }

            public void TryAdd(int boxIndex, double w, double t3, double b4)
            {
                if (Count == 4 && b4 <= C3.B4)
                    return;
                add_slow(new BoundCluster { BoxIndex = boxIndex, W = w, T3 = t3, B4 = b4 });
            }

            void add_slow(BoundCluster cand)
            {
                if (Count == 4 && !beats(cand.B4, C3.B4))
                    return;
                if (Count == 0) { C0 = cand; Count = 1; return; }
                if (Count == 1) {
                    if (beats(cand.B4, C0.B4)) { C1 = C0; C0 = cand; }
                    else { C1 = cand; }
                    Count = 2; return;
                }
                if (Count == 2) {
                    if (beats(cand.B4, C0.B4)) { C2 = C1; C1 = C0; C0 = cand; }
                    else if (beats(cand.B4, C1.B4)) { C2 = C1; C1 = cand; }
                    else { C2 = cand; }
                    Count = 3; return;
                }
                if (Count == 3) {
                    if (beats(cand.B4, C0.B4)) { C3 = C2; C2 = C1; C1 = C0; C0 = cand; }
                    else if (beats(cand.B4, C1.B4)) { C3 = C2; C2 = C1; C1 = cand; }
                    else if (beats(cand.B4, C2.B4)) { C3 = C2; C2 = cand; }
                    else { C3 = cand; }
                    Count = 4; return;
                }
                if (beats(cand.B4, C0.B4)) { C3 = C2; C2 = C1; C1 = C0; C0 = cand; }
                else if (beats(cand.B4, C1.B4)) { C3 = C2; C2 = C1; C1 = cand; }
                else if (beats(cand.B4, C2.B4)) { C3 = C2; C2 = cand; }
                else { C3 = cand; }
            }
        }

        struct SmallClusterPool
        {
            public BoundCluster S0, S1, S2, S3, S4, S5, S6, S7;
            public int InlineCount;
            public List<BoundCluster> Overflow;

            public int TotalCount => InlineCount + (Overflow != null ? Overflow.Count : 0);

            public void Add(BoundCluster item)
            {
                switch (InlineCount) {
                    case 0: S0 = item; InlineCount = 1; return;
                    case 1: S1 = item; InlineCount = 2; return;
                    case 2: S2 = item; InlineCount = 3; return;
                    case 3: S3 = item; InlineCount = 4; return;
                    case 4: S4 = item; InlineCount = 5; return;
                    case 5: S5 = item; InlineCount = 6; return;
                    case 6: S6 = item; InlineCount = 7; return;
                    case 7: S7 = item; InlineCount = 8; return;
                    default:
                        if (Overflow == null)
                            Overflow = new List<BoundCluster>(8);
                        Overflow.Add(item);
                        return;
                }
            }

            public BoundCluster Get(int idx)
            {
                switch (idx) {
                    case 0: return S0;
                    case 1: return S1;
                    case 2: return S2;
                    case 3: return S3;
                    case 4: return S4;
                    case 5: return S5;
                    case 6: return S6;
                    case 7: return S7;
                    default: return Overflow[idx - 8];
                }
            }

            void Set(int idx, BoundCluster val)
            {
                switch (idx) {
                    case 0: S0 = val; return;
                    case 1: S1 = val; return;
                    case 2: S2 = val; return;
                    case 3: S3 = val; return;
                    case 4: S4 = val; return;
                    case 5: S5 = val; return;
                    case 6: S6 = val; return;
                    case 7: S7 = val; return;
                    default: Overflow[idx - 8] = val; return;
                }
            }

            public BoundCluster RemoveSwap(int idx)
            {
                BoundCluster removed = Get(idx);
                if (Overflow != null && Overflow.Count > 0) {
                    int lastO = Overflow.Count - 1;
                    BoundCluster lastItem = Overflow[lastO];
                    Overflow.RemoveAt(lastO);
                    if (idx < TotalCount)
                        Set(idx, lastItem);
                } else {
                    int last = InlineCount - 1;
                    if (idx < last)
                        Set(idx, Get(last));
                    InlineCount = last;
                }
                return removed;
            }
        }

        FWNBoundInfo[] fast_winding_bound_cache;

        /// <summary>
        /// Lazily build the per-box signed order-3 / order-4 remainder cache alongside FastWindingCache.
        /// Separate from build_fast_winding_cache so normal FastWindingNumber callers pay zero overhead.
        /// </summary>
        internal void EnsureFastWindingBoundCache()
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.EnsureFastWindingBoundCache: mesh has been modified since tree construction");
            if (FastWindingCache == null || fast_winding_cache_timestamp != mesh.ShapeTimestamp)
                FastWindingNumber(Vector3d.Zero);
            if (fast_winding_bound_cache == null || fast_winding_bound_cache_timestamp != mesh.ShapeTimestamp) {
                lock (fast_winding_bound_cache_lock) {
                    if (fast_winding_bound_cache == null || fast_winding_bound_cache_timestamp != mesh.ShapeTimestamp) {
                        var cache = new FWNBoundInfo[box_centers.size];
                        if (box_centers.size > 0 && root_index >= 0) {
                            List<int> unused;
                            build_fast_winding_bound_lists(root_index, 0, 1, cache, out unused);
                        }
                        fast_winding_bound_cache = cache;
                        fast_winding_bound_cache_timestamp = mesh.ShapeTimestamp;
                    }
                }
            }
        }

        static double safe_vec_length(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0.0) || double.IsInfinity(m))
                return m;
            return m * Math.Sqrt((v / m).LengthSquared);
        }

        int build_fast_winding_bound_lists(int iBox, int depth, int tri_count_thresh, FWNBoundInfo[] cache, out List<int> tri_list)
        {
            tri_list = null;
            int idx = box_to_index[iBox];
            if (idx < triangles_end)
                return index_list[idx];

            int iChild1 = index_list[idx];
            if (iChild1 < 0)
                return build_fast_winding_bound_lists((-iChild1) - 1, depth + 1, tri_count_thresh, cache, out tri_list);

            iChild1 = iChild1 - 1;
            int iChild2 = index_list[idx + 1] - 1;
            List<int> child2_list;
            int num_tris_1, num_tris_2;
            if (depth < FastWindingParallelDepth) {
                var lists = new List<int>[2];
                var counts = new int[2];
                gParallel.ForRange(2, (k) => counts[k] = build_fast_winding_bound_lists(k == 0 ? iChild1 : iChild2, depth + 1, tri_count_thresh, cache, out lists[k]));
                num_tris_1 = counts[0]; num_tris_2 = counts[1];
                tri_list = lists[0]; child2_list = lists[1];
            } else {
                num_tris_1 = build_fast_winding_bound_lists(iChild1, depth + 1, tri_count_thresh, cache, out tri_list);
                num_tris_2 = build_fast_winding_bound_lists(iChild2, depth + 1, tri_count_thresh, cache, out child2_list);
            }
            bool build_cache = fast_winding_slot[iBox] >= 0 || (num_tris_1 + num_tris_2 > tri_count_thresh);
            if (depth == 0)
                return num_tris_1 + num_tris_2;

            if (tri_list != null || child2_list != null || build_cache) {
                if (tri_list == null && child2_list != null) {
                    var merged = new List<int>(num_tris_1 + num_tris_2);
                    merged.AddRange(child2_list);
                    collect_triangles(iChild1, merged);
                    tri_list = merged;
                } else {
                    var merged = new List<int>(num_tris_1 + num_tris_2);
                    if (tri_list == null) collect_triangles(iChild1, merged);
                    else merged.AddRange(tri_list);
                    if (child2_list == null) collect_triangles(iChild2, merged);
                    else merged.AddRange(child2_list);
                    tri_list = merged;
                }
            }
            if (fast_winding_slot[iBox] >= 0)
                cache[iBox] = compute_box_bound_info(iBox, tri_list);
            return num_tris_1 + num_tris_2;
        }

        FWNBoundInfo compute_box_bound_info(int iBox, List<int> triangles)
        {
            FWNBoundInfo info = new FWNBoundInfo();
            ref FWNInfo baseInfo = ref FastWindingCache[fast_winding_slot[iBox]];
            Vector3d cen = baseInfo.Center;
            if (!MathUtil.IsFinite(cen.x) || !MathUtil.IsFinite(cen.y) || !MathUtil.IsFinite(cen.z)) {
                info.M3Norm = double.PositiveInfinity;
                return info;
            }

            Vector3d p0 = Vector3d.Zero, p1 = Vector3d.Zero, p2 = Vector3d.Zero;
            double rMax = baseInfo.R;
            for (int k = 0; k < triangles.Count; ++k) {
                mesh.GetTriVertices(triangles[k], ref p0, ref p1, ref p2);
                double d0 = safe_vec_length(p0 - cen);
                double d1 = safe_vec_length(p1 - cen);
                double d2 = safe_vec_length(p2 - cen);
                double dm = MathUtil.Max(d0, d1, d2);
                if (double.IsNaN(dm) || double.IsInfinity(dm)) {
                    info.M3Norm = double.PositiveInfinity;
                    return info;
                }
                if (dm > rMax)
                    rMax = dm;
            }

            if (rMax == 0.0)
                return info; // zero-radius point cluster has identically zero higher-order moments

            double rBound = rMax * (1.0 + 1e-12);
            if (!MathUtil.IsFinite(rBound)) {
                info.M3Norm = double.PositiveInfinity;
                return info;
            }
            double invR = 1.0 / rBound;
            if (!MathUtil.IsFinite(invR)) {
                info.M3Norm = double.PositiveInfinity;
                return info;
            }
            info.RBound = rBound;

            double m3Norm = 0.0, area = 0.0;
            for (int k = 0; k < triangles.Count; ++k) {
                mesh.GetTriVertices(triangles[k], ref p0, ref p1, ref p2);
                // (the differences first: far from the origin they are exact, those of scaled points are not)
                Vector3d d0 = (p0 - cen) * invR;
                Vector3d d1 = (p1 - cen) * invR;
                Vector3d d2 = (p2 - cen) * invR;
                Vector3d dm = (1.0 / 3.0) * (d0 + d1 + d2);

                Vector3d e1 = (p1 - p0) * invR;
                Vector3d e2 = (p2 - p0) * invR;
                Vector3d cr = e1.Cross(e2);
                double crLen = safe_vec_length(cr);
                double aNorm = 0.5 * crLen;
                if (aNorm == 0.0)
                    continue;
                area += aNorm;
                Vector3d n = cr / crLen;

                double c12 = aNorm / 12.0;
                double q00 = c12 * (d0.x * d0.x + d1.x * d1.x + d2.x * d2.x + 9.0 * dm.x * dm.x);
                double q01 = c12 * (d0.x * d0.y + d1.x * d1.y + d2.x * d2.y + 9.0 * dm.x * dm.y);
                double q02 = c12 * (d0.x * d0.z + d1.x * d1.z + d2.x * d2.z + 9.0 * dm.x * dm.z);
                double q11 = c12 * (d0.y * d0.y + d1.y * d1.y + d2.y * d2.y + 9.0 * dm.y * dm.y);
                double q12 = c12 * (d0.y * d0.z + d1.y * d1.z + d2.y * d2.z + 9.0 * dm.y * dm.z);
                double q22 = c12 * (d0.z * d0.z + d1.z * d1.z + d2.z * d2.z + 9.0 * dm.z * dm.z);

                double m2i = q00 + q11 + q22;
                double ri = MathUtil.Max(d0.Length, d1.Length, d2.Length);
                m3Norm += ri * m2i;

                info.S00 += n.x * q00; info.S01 += n.x * q01; info.S02 += n.x * q02;
                info.S03 += n.x * q11; info.S04 += n.x * q12; info.S05 += n.x * q22;
                info.S10 += n.y * q00; info.S11 += n.y * q01; info.S12 += n.y * q02;
                info.S13 += n.y * q11; info.S14 += n.y * q12; info.S15 += n.y * q22;
                info.S20 += n.z * q00; info.S21 += n.z * q01; info.S22 += n.z * q02;
                info.S23 += n.z * q11; info.S24 += n.z * q12; info.S25 += n.z * q22;
            }

            info.Drift = Inv4Pi * DriftUnit * (safe_vec_length(cen) * invR + 1.0) * area;
            if (!MathUtil.IsFinite(m3Norm) || !MathUtil.IsFinite(info.Drift)
                || !MathUtil.IsFinite(info.S00) || !MathUtil.IsFinite(info.S03) || !MathUtil.IsFinite(info.S05)
                || !MathUtil.IsFinite(info.S10) || !MathUtil.IsFinite(info.S13) || !MathUtil.IsFinite(info.S15)
                || !MathUtil.IsFinite(info.S20) || !MathUtil.IsFinite(info.S23) || !MathUtil.IsFinite(info.S25)) {
                info.M3Norm = double.PositiveInfinity;
                return info;
            }
            info.M3Norm = m3Norm;
            return info;
        }

        static double octupole_row(double s00, double s01, double s02, double s11, double s12, double s22, double ux, double uy, double uz, int c, double uc)
        {
            double sux = s00 * ux + s01 * uy + s02 * uz;
            double suy = s01 * ux + s11 * uy + s12 * uz;
            double suz = s02 * ux + s12 * uy + s22 * uz;
            double uSu = ux * sux + uy * suy + uz * suz;
            double trS = s00 + s11 + s22;
            double suc = (c == 0) ? sux : (c == 1 ? suy : suz);
            return uc * (5.0 * uSu - trS) - 2.0 * suc;
        }

        const double Inv8Pi3 = 3.0 / (8.0 * Math.PI);
        const double Inv4Pi = 1.0 / (4.0 * Math.PI);
        // The expansion takes the centroids of the triangles against the centre of the box. Rounding moves a centroid by up to 6.4 units of 2^-53 of its distance from the origin, and the winding number of an area A at
        // the distance r changes by at most 2 A / (4 pi r^3) for each unit of length: twice 8.1 units. Only a box smaller than about 1e-11 of its distance from the origin has anything of it
        const double DriftUnit = 1.8e-15;

        void eval_box_octupole_and_bound(int iBox, double dx, double dy, double dz, double dist_qp, out double t3, out double b4)
        {
            ref FWNBoundInfo bi = ref fast_winding_bound_cache[iBox];
            if (double.IsInfinity(bi.M3Norm) || double.IsNaN(bi.M3Norm)) {
                t3 = 0.0;
                b4 = double.PositiveInfinity;
                return;
            }
            if (bi.RBound == 0.0) {
                t3 = 0.0;
                b4 = 0.0;
                return;
            }
            double rho = bi.RBound / dist_qp;
            if (!(rho < 1.0 - 1e-9)) {
                t3 = 0.0;
                b4 = double.PositiveInfinity;
                return;
            }

            double invD = 1.0 / dist_qp;
            double ux = dx * invD;
            double uy = dy * invD;
            double uz = dz * invD;

            double inner =
                  octupole_row(bi.S00, bi.S01, bi.S02, bi.S03, bi.S04, bi.S05, ux, uy, uz, 0, ux)
                + octupole_row(bi.S10, bi.S11, bi.S12, bi.S13, bi.S14, bi.S15, ux, uy, uz, 1, uy)
                + octupole_row(bi.S20, bi.S21, bi.S22, bi.S23, bi.S24, bi.S25, ux, uy, uz, 2, uz);

            double rho2 = rho * rho;
            double rho4 = rho2 * rho2;
            t3 = Inv8Pi3 * rho4 * inner;
            double oneMinusRho = 1.0 - rho, near = rho / oneMinusRho;
            b4 = (bi.M3Norm * Inv4Pi) * (rho4 * rho) * ((4.0 - 3.0 * rho) / (oneMinusRho * oneMinusRho))
                + bi.Drift * (near * near * near);
            if (!MathUtil.IsFinite(t3) || !MathUtil.IsFinite(b4)) {
                t3 = 0.0;
                b4 = double.PositiveInfinity;
            }
        }

        const double BoundSafetyFactor = 1.0 + 1e-6;

        static double combine_certified_bound(double w, double sumT3, double sumAbsT3, double sumB4)
        {
            if (!MathUtil.IsFinite(sumT3) || !MathUtil.IsFinite(sumB4) || !MathUtil.IsFinite(w))
                return double.PositiveInfinity;
            return (Math.Abs(sumT3) + sumB4) * BoundSafetyFactor + 1e-12 * (1.0 + Math.Abs(w) + sumAbsT3);
        }

        bool can_expand_flat_box(int iBox, ref Vector3d p, out double dx, out double dy, out double dz, out double dist_qp)
        {
            ref FWFlatBox f = ref fast_winding_flat[iBox];
            if (f.Cached
                && (f.MinX <= p.x && f.MinY <= p.y && f.MinZ <= p.z && f.MaxX >= p.x && f.MaxY >= p.y && f.MaxZ >= p.z) == false) {
                dx = f.CX - p.x; dy = f.CY - p.y; dz = f.CZ - p.z;
                double d2 = dx * dx + dy * dy + dz * dz;
                double thr = FWNBeta * f.R;
                if (thr <= 1e150 && d2 < 0.98 * (thr * thr)) {
                    dist_qp = 0.0;
                    return false;
                }
                dist_qp = Math.Sqrt(d2);
                double magnitude = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)))
                    + Math.Max(Math.Abs(f.CX), Math.Max(Math.Abs(f.CY), Math.Abs(f.CZ)));
                if (dist_qp > thr + 3.552713678800501e-15 * magnitude) {
                    double d2s = dist_qp * dist_qp, d5 = d2s * d2s * dist_qp;
                    return d5 >= 2.2250738585072014e-308 && d5 <= 5.617791046444737e306;
                }
            }
            dx = 0.0; dy = 0.0; dz = 0.0;
            dist_qp = 0.0;
            return false;
        }

        double flat_leaf_sum(int iBox, int idx, ref Vector3d p)
        {
            double leafSum = 0.0;
            add_leaf_terms(iBox, fast_winding_flat_index_list[idx], ref p, ref leafSum);
            return leafSum;
        }

        double flat_with_bound_child(int iBox, ref Vector3d p, ref double sumT3, ref double sumAbsT3, ref double sumB4, ref Top4Clusters top4)
        {
            if (can_expand_flat_box(iBox, ref p, out double dx, out double dy, out double dz, out double dist_qp)) {
                eval_box_octupole_and_bound(iBox, dx, dy, dz, dist_qp, out double t3, out double b4);
                double wC = evaluate_box_fast_winding_cache(iBox, ref p);
                sumT3 += t3;
                sumAbsT3 += Math.Abs(t3);
                sumB4 += b4;
                top4.TryAdd(iBox, wC, t3, b4);
                return wC;
            }
            return flat_with_bound_num(iBox, ref p, ref sumT3, ref sumAbsT3, ref sumB4, ref top4);
        }

        double flat_with_bound_num(int iBox, ref Vector3d p, ref double sumT3, ref double sumAbsT3, ref double sumB4, ref Top4Clusters top4)
        {
            double branch_sum = 0.0;
            int idx = fast_winding_flat_to_index[iBox];
            int[] list = fast_winding_flat_index_list;
            if (idx < triangles_end)
                return flat_leaf_sum(iBox, idx, ref p);

            int iChild1 = list[idx];
            if (iChild1 < 0) {
                branch_sum += flat_with_bound_child((-iChild1) - 1, ref p, ref sumT3, ref sumAbsT3, ref sumB4, ref top4);
            } else {
                branch_sum += flat_with_bound_child(iChild1 - 1, ref p, ref sumT3, ref sumAbsT3, ref sumB4, ref top4);
                branch_sum += flat_with_bound_child(list[idx + 1] - 1, ref p, ref sumT3, ref sumAbsT3, ref sumB4, ref top4);
            }
            return branch_sum;
        }

        void collect_clusters_child(int iBox, ref Vector3d p, ref double wLeaves, ref double sumWC, ref double sumT3, ref double sumAbsT3, ref double sumB4, List<BoundCluster> clusters)
        {
            if (can_expand_flat_box(iBox, ref p, out double dx, out double dy, out double dz, out double dist_qp)) {
                eval_box_octupole_and_bound(iBox, dx, dy, dz, dist_qp, out double t3, out double b4);
                double wC = evaluate_box_fast_winding_cache(iBox, ref p);
                clusters.Add(new BoundCluster { BoxIndex = iBox, W = wC, T3 = t3, B4 = b4 });
                sumWC += wC;
                sumT3 += t3;
                sumAbsT3 += Math.Abs(t3);
                sumB4 += b4;
                return;
            }
            collect_clusters_num(iBox, ref p, ref wLeaves, ref sumWC, ref sumT3, ref sumAbsT3, ref sumB4, clusters);
        }

        void collect_clusters_num(int iBox, ref Vector3d p, ref double wLeaves, ref double sumWC, ref double sumT3, ref double sumAbsT3, ref double sumB4, List<BoundCluster> clusters)
        {
            int idx = fast_winding_flat_to_index[iBox];
            if (idx < triangles_end) {
                wLeaves += flat_leaf_sum(iBox, idx, ref p);
                return;
            }
            int[] list = fast_winding_flat_index_list;
            int iChild1 = list[idx];
            if (iChild1 < 0) {
                collect_clusters_child((-iChild1) - 1, ref p, ref wLeaves, ref sumWC, ref sumT3, ref sumAbsT3, ref sumB4, clusters);
            } else {
                collect_clusters_child(iChild1 - 1, ref p, ref wLeaves, ref sumWC, ref sumT3, ref sumAbsT3, ref sumB4, clusters);
                collect_clusters_child(list[idx + 1] - 1, ref p, ref wLeaves, ref sumWC, ref sumT3, ref sumAbsT3, ref sumB4, clusters);
            }
        }

        void split_collect_child(int iBox, ref Vector3d p, ref double curW, ref double curT3, ref double curAbsT3, ref double curB4, ref SmallClusterPool pool)
        {
            if (can_expand_flat_box(iBox, ref p, out double dx, out double dy, out double dz, out double dist_qp)) {
                eval_box_octupole_and_bound(iBox, dx, dy, dz, dist_qp, out double t3, out double b4);
                double wC = evaluate_box_fast_winding_cache(iBox, ref p);
                pool.Add(new BoundCluster { BoxIndex = iBox, W = wC, T3 = t3, B4 = b4 });
                curW += wC;
                curT3 += t3;
                curAbsT3 += Math.Abs(t3);
                curB4 += b4;
                return;
            }
            split_collect_num(iBox, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
        }

        void split_collect_num(int iBox, ref Vector3d p, ref double curW, ref double curT3, ref double curAbsT3, ref double curB4, ref SmallClusterPool pool)
        {
            int idx = fast_winding_flat_to_index[iBox];
            if (idx < triangles_end) {
                curW += flat_leaf_sum(iBox, idx, ref p);
                return;
            }
            int[] list = fast_winding_flat_index_list;
            int iChild1 = list[idx];
            if (iChild1 < 0) {
                split_collect_child((-iChild1) - 1, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
            } else {
                split_collect_child(iChild1 - 1, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
                split_collect_child(list[idx + 1] - 1, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
            }
        }

        void fast_winding_split2_fast(ref Vector3d p, double iso, double wOrig, double sumT3, double sumAbsT3, double sumB4, ref Top4Clusters top4, out double certifiedWinding, out double bound, out int splitRounds)
        {
            splitRounds = 0;
            double curW = wOrig;
            double curT3 = sumT3;
            double curAbsT3 = sumAbsT3;
            double curB4 = sumB4;
            double baseScale = Math.Abs(wOrig) + sumAbsT3 + sumB4;
            double slack = 0.0;

            SmallClusterPool pool = new SmallClusterPool();
            if (top4.Count >= 1) pool.Add(top4.C0);
            if (top4.Count >= 2) pool.Add(top4.C1);
            if (top4.Count >= 3) pool.Add(top4.C2);
            if (top4.Count >= 4) pool.Add(top4.C3);

            double curB = combine_certified_bound(curW, curT3, curAbsT3, curB4);
            for (int round = 1; round <= 2; ++round) {
                int count = pool.TotalCount;
                int toSplit = Math.Min(2, count);
                if (toSplit == 0)
                    break;
                bool anySplit = false;
                for (int k = 0; k < toSplit; ++k) {
                    int total = pool.TotalCount;
                    int bestIdx = -1;
                    double bestB = 0.0;
                    for (int i = 0; i < total; ++i) {
                        double bi = pool.Get(i).B4;
                        if (double.IsPositiveInfinity(bi) || double.IsNaN(bi)) {
                            bestB = bi;
                            bestIdx = i;
                            break;
                        }
                        if (bi > bestB) {
                            bestB = bi;
                            bestIdx = i;
                        }
                    }
                    if (bestIdx < 0)
                        break;

                    BoundCluster ce = pool.RemoveSwap(bestIdx);
                    curW -= ce.W;
                    curT3 -= ce.T3;
                    curAbsT3 -= Math.Abs(ce.T3);
                    curB4 -= ce.B4;
                    slack += 1e-13 * (Math.Abs(curW) + Math.Abs(ce.W) + Math.Abs(ce.T3) + ce.B4) + 1e-14 * baseScale;

                    int idx = fast_winding_flat_to_index[ce.BoxIndex];
                    if (idx < triangles_end) {
                        curW += flat_leaf_sum(ce.BoxIndex, idx, ref p);
                    } else {
                        int[] list = fast_winding_flat_index_list;
                        int c1 = list[idx];
                        if (c1 < 0) {
                            split_collect_child((-c1) - 1, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
                        } else {
                            split_collect_child(c1 - 1, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
                            split_collect_child(list[idx + 1] - 1, ref p, ref curW, ref curT3, ref curAbsT3, ref curB4, ref pool);
                        }
                    }
                    anySplit = true;
                }
                if (!anySplit)
                    break;

                splitRounds = round;
                if (!MathUtil.IsFinite(curW) || !MathUtil.IsFinite(curT3) || !MathUtil.IsFinite(curB4) || !MathUtil.IsFinite(slack)) {
                    curB = double.PositiveInfinity;
                    break;
                }
                double safeB4 = curB4 > 0.0 ? curB4 : 0.0;
                double safeAbsT3 = curAbsT3 > 0.0 ? curAbsT3 : 0.0;
                curB = combine_certified_bound(curW, curT3, safeAbsT3, safeB4) + slack;
                if (Math.Abs(curW - iso) > curB)
                    break;
            }

            certifiedWinding = curW;
            bound = curB;
        }

        void fast_winding_split2_full_walk(ref Vector3d p, double iso, out double certifiedWinding, out double bound, out int splitRounds)
        {
            splitRounds = 0;
            double wLeaves = 0.0, sumWC = 0.0;
            double sumT3 = 0.0, sumAbsT3 = 0.0, sumB4 = 0.0;
            var clusters = new List<BoundCluster>(128);
            collect_clusters_num(root_index, ref p, ref wLeaves, ref sumWC, ref sumT3, ref sumAbsT3, ref sumB4, clusters);

            double curW = wLeaves + sumWC;
            double curB = combine_certified_bound(curW, sumT3, sumAbsT3, sumB4);
            for (int round = 1; round <= 2; ++round) {
                int toSplit = Math.Min(2, clusters.Count);
                if (toSplit == 0)
                    break;
                bool anySplit = false;
                for (int k = 0; k < toSplit; ++k) {
                    int bestIdx = -1;
                    double bestB = 0.0;
                    for (int i = 0; i < clusters.Count; ++i) {
                        double bi = clusters[i].B4;
                        if (double.IsPositiveInfinity(bi) || double.IsNaN(bi)) {
                            bestB = bi;
                            bestIdx = i;
                            break;
                        }
                        if (bi > bestB) {
                            bestB = bi;
                            bestIdx = i;
                        }
                    }
                    if (bestIdx < 0)
                        break;

                    BoundCluster ce = clusters[bestIdx];
                    int last = clusters.Count - 1;
                    clusters[bestIdx] = clusters[last];
                    clusters.RemoveAt(last);

                    int idx = fast_winding_flat_to_index[ce.BoxIndex];
                    if (idx < triangles_end) {
                        wLeaves += flat_leaf_sum(ce.BoxIndex, idx, ref p);
                    } else {
                        int[] list = fast_winding_flat_index_list;
                        int c1 = list[idx];
                        double dummyWC = 0.0, dummyT3 = 0.0, dummyAbsT3 = 0.0, dummyB4 = 0.0;
                        if (c1 < 0) {
                            collect_clusters_child((-c1) - 1, ref p, ref wLeaves, ref dummyWC, ref dummyT3, ref dummyAbsT3, ref dummyB4, clusters);
                        } else {
                            collect_clusters_child(c1 - 1, ref p, ref wLeaves, ref dummyWC, ref dummyT3, ref dummyAbsT3, ref dummyB4, clusters);
                            collect_clusters_child(list[idx + 1] - 1, ref p, ref wLeaves, ref dummyWC, ref dummyT3, ref dummyAbsT3, ref dummyB4, clusters);
                        }
                    }
                    anySplit = true;
                }
                if (!anySplit)
                    break;

                sumWC = 0.0; sumT3 = 0.0; sumAbsT3 = 0.0; sumB4 = 0.0;
                for (int i = 0; i < clusters.Count; ++i) {
                    BoundCluster c = clusters[i];
                    sumWC += c.W;
                    sumT3 += c.T3;
                    sumAbsT3 += Math.Abs(c.T3);
                    sumB4 += c.B4;
                }

                splitRounds = round;
                curW = wLeaves + sumWC;
                curB = combine_certified_bound(curW, sumT3, sumAbsT3, sumB4);
                if (Math.Abs(curW - iso) > curB)
                    break;
            }

            certifiedWinding = curW;
            bound = curB;
        }

        double fast_winding_number_with_bound_core(Vector3d p, double iso, out double certifiedWinding, out double bound, out int splitRounds)
        {
            splitRounds = 0;
            // (flat arrays with padded boxes, built below FWNBeta sqrt 3 and kept after a change of FWNBeta: no bound, FastWindingNumber's value)
            if (fast_winding_flat == null || fast_winding_flat_padded || fast_winding_bound_cache == null
                || !(FWNBeta >= 2.0) || double.IsInfinity(FWNBeta) || FWNApproxOrder != 2
                || box_centers.size == 0 || root_index < 0) {
                double wf = FastWindingNumber(p);
                certifiedWinding = wf;
                bound = double.PositiveInfinity;
                return wf;
            }

            // Fast zero-allocation pass matching FastWindingNumber bit-for-bit on the default tree traversal
            double sumT3 = 0.0, sumAbsT3 = 0.0, sumB4 = 0.0;
            Top4Clusters top4 = new Top4Clusters();
            double wOrig = flat_with_bound_num(root_index, ref p, ref sumT3, ref sumAbsT3, ref sumB4, ref top4);
            double b0 = combine_certified_bound(wOrig, sumT3, sumAbsT3, sumB4);
            float fvOrig = (float)wOrig;
            double fpSlop = Math.Abs(wOrig - fvOrig);
            if (Math.Abs(wOrig - iso) > b0 + fpSlop && ((fvOrig > iso) == (wOrig > iso))) {
                certifiedWinding = wOrig;
                bound = b0;
                return wOrig;
            }

            if (MathUtil.IsFinite(wOrig) && MathUtil.IsFinite(sumT3) && MathUtil.IsFinite(sumAbsT3) && MathUtil.IsFinite(sumB4) && top4.Count > 0) {
                fast_winding_split2_fast(ref p, iso, wOrig, sumT3, sumAbsT3, sumB4, ref top4, out certifiedWinding, out bound, out splitRounds);
            } else {
                fast_winding_split2_full_walk(ref p, iso, out certifiedWinding, out bound, out splitRounds);
            }
            return wOrig;
        }

        /// <summary>
        /// Evaluate FastWindingNumber(p) alongside a provable signed order-3 + order-4 remainder bound (with selective
        /// top-2 cluster splitting up to 2 rounds if the initial pass does not certify the side of iso). Requires
        /// EnsureFastWindingBoundCache(), FWNBeta >= 2.0, and FWNApproxOrder == 2; returns +Infinity bound otherwise.
        /// </summary>
        internal double FastWindingNumberWithBound(Vector3d p, double iso, out double certifiedWinding, out double bound)
        {
            return fast_winding_number_with_bound_core(p, iso, out certifiedWinding, out bound, out _);
        }

        internal double FastWindingErrorBoundForTests(Vector3d p, double iso, out double wOrig, out double wCert, out int splitRounds)
        {
            EnsureFastWindingBoundCache();
            wOrig = fast_winding_number_with_bound_core(p, iso, out wCert, out double bound, out splitRounds);
            return bound;
        }
    }
}
