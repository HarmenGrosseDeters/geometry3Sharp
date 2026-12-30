// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact winding cache: direct sum and line crossings for rows of queries
namespace g3
{
    internal partial class ExactWindingCache
    {
        /// <summary> the winding number of one triangle as the direct sum counts it: 0 for a point in its plane </summary>
        internal static double TriangleTerm(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            return in_plane_within_box(p, a, b, c) ? 0 : safe_tri_solid_angle(a, b, c, p) / MathUtil.FourPI;
        }

        /// <summary> (tests) how often a term was taken for every triangle on this thread </summary>
        [ThreadStatic] internal static long DirectSums;

        double direct_sum(Vector3d p)
        {
            ++DirectSums;
            double sum = 0.0;
            FlatTri[] t = tris;
            for (int i = 0; i < t.Length; ++i) {
                if (in_plane_within_box(p, t[i].A, t[i].B, t[i].C))
                    continue;   // p in the plane of the triangle: its solid angle is exactly 0 (and the rounded formula is at its branch cut)
                sum += safe_tri_solid_angle(t[i].A, t[i].B, t[i].C, p);
            }
            return sum / MathUtil.FourPI;
        }

        // ---- Row-ray evaluation along +x (MeshWindingNumberGrid) ----

        /// <summary>
        /// Collect all exact perturbed +x line-triangle crossings and overlapping leaf box indices along the
        /// line (y, z) in one BVH pass. The caller supplies reusable lists to avoid per-row heap allocations.
        /// </summary>
        internal void CollectLineCrossingsX(double y, double z, List<LineHit> hits, List<int> rowLeaves)
        {
            hits.Clear();
            rowLeaves.Clear();
            if (triCount == 0 || useDirectSum || !is_finite(y) || !is_finite(z))
                return;
            collect_line_crossings_x(rootIndex, y, z, hits, rowLeaves);
        }

        /// <summary>
        /// Evaluate the exact winding number for every sample i in [0, ni) along the grid row
        /// x_i = originX + i * dx, (y, z) fixed, using a single BVH line traversal.
        /// Bit-for-bit identical to calling Evaluate(new Vector3d(i * dx + originX, y, z)) per sample.
        /// </summary>
        internal void EvaluateFullRowX(double originX, double dx, int ni, double y, double z, List<LineHit> hits, List<int> rowLeaves, int[] diffBuf, float[] outRow)
        {
            if (ni <= 0)
                return;
            if (triCount == 0 || !is_finite(y) || !is_finite(z)) {
                for (int i = 0; i < ni; ++i) outRow[i] = 0.0f;
                return;
            }
            if (!is_finite(originX) || !is_finite(dx)) {
                for (int i = 0; i < ni; ++i)
                    outRow[i] = (float)Evaluate(new Vector3d((double)i * dx + originX, y, z));
                return;
            }
            if (useDirectSum) {
                for (int i = 0; i < ni; ++i) {
                    double xi = (double)i * dx + originX;
                    outRow[i] = is_finite(xi) ? (float)direct_sum(new Vector3d(xi, y, z)) : 0.0f;
                }
                return;
            }

            CollectLineCrossingsX(y, z, hits, rowLeaves);

            double x0 = originX;
            double xLast = (double)(ni - 1) * dx + originX;
            if (dx <= 0.0 || !is_finite(xLast)) {
                for (int i = 0; i < ni; ++i)
                    outRow[i] = (float)EvaluateOnRowX((double)i * dx + originX, y, z, hits, rowLeaves);
                return;
            }

            Array.Clear(diffBuf, 0, ni);

            int hCount = hits.Count;
            for (int h = 0; h < hCount; ++h) {
                LineHit hit = hits[h];
                int s = hit.Sign;
                if (xLast < hit.MinX) {
                    // Every sample on the row lies strictly before the triangle: +s for all i in [0, ni).
                    diffBuf[0] += s;
                    continue;
                }
                if (x0 > hit.MaxX)
                    continue;

                // Find first index iMin with x_i >= hit.MinX, and last index iMax with x_i <= hit.MaxX.
                int iMin = first_index_ge(originX, dx, ni, hit.MinX);
                if (iMin > 0) {
                    diffBuf[0] += s;
                    if (iMin < ni)
                        diffBuf[iMin] -= s;
                }
                int iMax = last_index_le(originX, dx, ni, hit.MaxX);
                FlatTri tri = tris[hit.TriIndex];
                for (int i = iMin; i <= iMax; ++i) {
                    double xi = (double)i * dx + originX;
                    if (is_ahead_x(xi, y, z, tri.A, tri.B, tri.C, s)) {
                        diffBuf[i] += s;
                        if (i + 1 < ni)
                            diffBuf[i + 1] -= s;
                    }
                }
            }

            int chi = 0;
            bool hasBoundary = boundary.Length > 0;
            bool hasRowLeaves = rowLeaves.Count > 0;
            BoundaryScratch sc = null;
            if (hasBoundary) {
                sc = get_boundary_scratch();
                prepare_boundary_row_x(y, z, sc);
            }
            for (int i = 0; i < ni; ++i) {
                chi += diffBuf[i];
                double w = (double)chi;
                if (hasBoundary || hasRowLeaves) {
                    double xi = (double)i * dx + originX;
                    if (hasBoundary)
                        w += boundary_sum_prepared_row_x(xi, y, z, sc);
                    if (hasRowLeaves) {
                        double scVal = row_surface_correction(xi, y, z, rowLeaves);
                        if (scVal != 0.0)
                            w -= scVal;
                    }
                }
                outRow[i] = (float)w;
            }
        }

        /// <summary>
        /// Evaluate the exact winding number at the sparse sample indices xIndices[0 .. xCount - 1]
        /// along the grid row x_i = originX + i * dx, (y, z) fixed, reusing one BVH line traversal
        /// and one (y, z) boundary-row preparation across all samples.
        /// Bit-for-bit identical to calling Evaluate(new Vector3d(i * dx + originX, y, z)) per sample.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void EvaluateSparseRowX(double originX, double dx, int[] xIndices, int xCount, double y, double z, List<LineHit> hits, List<int> rowLeaves, float[] outValues)
        {
            if (xCount <= 0)
                return;
            if (triCount == 0 || !is_finite(y) || !is_finite(z)) {
                for (int m = 0; m < xCount; ++m) outValues[m] = 0.0f;
                return;
            }
            if (useDirectSum) {
                for (int m = 0; m < xCount; ++m) {
                    double xi = (double)xIndices[m] * dx + originX;
                    outValues[m] = is_finite(xi) ? (float)direct_sum(new Vector3d(xi, y, z)) : 0.0f;
                }
                return;
            }

            CollectLineCrossingsX(y, z, hits, rowLeaves);
            int hCount = hits.Count;
            bool hasBoundary = boundary.Length > 0;
            bool hasRowLeaves = rowLeaves.Count > 0;
            BoundaryScratch sc = null;
            if (hasBoundary) {
                sc = get_boundary_scratch();
                prepare_boundary_row_x(y, z, sc);
            }

            for (int m = 0; m < xCount; ++m) {
                double xi = (double)xIndices[m] * dx + originX;
                if (!is_finite(xi)) {
                    outValues[m] = 0.0f;
                    continue;
                }
                int chi = 0;
                for (int h = 0; h < hCount; ++h) {
                    LineHit hit = hits[h];
                    if (xi < hit.MinX) {
                        chi += hit.Sign;
                    } else if (xi <= hit.MaxX) {
                        FlatTri tri = tris[hit.TriIndex];
                        if (is_ahead_x(xi, y, z, tri.A, tri.B, tri.C, hit.Sign))
                            chi += hit.Sign;
                    }
                }
                double w = (double)chi;
                if (hasBoundary)
                    w += boundary_sum_prepared_row_x(xi, y, z, sc);
                if (hasRowLeaves) {
                    double scVal = row_surface_correction(xi, y, z, rowLeaves);
                    if (scVal != 0.0)
                        w -= scVal;
                }
                outValues[m] = (float)w;
            }
        }

        /// <summary>
        /// Evaluate the exact winding number at a single sample (x, y, z) on a row whose line hits
        /// and overlapping leaves were already collected with <see cref="CollectLineCrossingsX"/>.
        /// Bit-for-bit identical to Evaluate(new Vector3d(x, y, z)).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal double EvaluateOnRowX(double x, double y, double z, List<LineHit> hits, List<int> rowLeaves)
        {
            if (triCount == 0 || !is_finite(x) || !is_finite(y) || !is_finite(z))
                return 0.0;
            if (useDirectSum)
                return direct_sum(new Vector3d(x, y, z));

            int chi = 0;
            int hCount = hits.Count;
            for (int h = 0; h < hCount; ++h) {
                LineHit hit = hits[h];
                if (x < hit.MinX) {
                    chi += hit.Sign;
                } else if (x <= hit.MaxX) {
                    FlatTri tri = tris[hit.TriIndex];
                    if (is_ahead_x(x, y, z, tri.A, tri.B, tri.C, hit.Sign))
                        chi += hit.Sign;
                }
            }
            double w = (double)chi;
            if (boundary.Length > 0)
                w += boundary_sum_x(new Vector3d(x, y, z));
            if (rowLeaves.Count > 0) {
                double sc = row_surface_correction(x, y, z, rowLeaves);
                if (sc != 0.0)
                    w -= sc;
            }
            return w;
        }

        [MethodImpl(JitHints.Optimize)]
        double row_surface_correction(double px, double py, double pz, List<int> rowLeaves)
        {
            double sc = 0.0;
            List<int> pending = pendingOnBoundary;
            if (pending != null && pending.Count > 0)
                pending.Clear();   // left by an evaluation that threw
            int count = rowLeaves.Count;
            for (int r = 0; r < count; ++r) {
                ref FlatBox box = ref boxes[rowLeaves[r]];
                if (px < box.MinX || px > box.MaxX)
                    continue;
                int start = box.Child1;
                int end = start - (box.Child2 + 2);
                for (int i = start; i < end; ++i) {
                    ref FlatTri t = ref tris[i];
                    int cls = tri_on_surface_class(px, py, pz, t.A, t.B, t.C, out double half);
                    if (cls == 2)
                        sc += half;
                    else if (cls == 1)
                        add_pending_on_boundary(i);
                }
            }
            pending = pendingOnBoundary;
            if (pending != null && pending.Count > 0)
                sc += resolve_pending_on_boundary(px, py, pz, pending);
            return sc;
        }

        static int first_index_ge(double originX, double dx, int ni, double target)
        {
            int lo = 0, hi = ni;
            while (lo < hi) {
                int mid = lo + ((hi - lo) >> 1);
                if ((double)mid * dx + originX < target)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            return lo;
        }

        static int last_index_le(double originX, double dx, int ni, double target)
        {
            int lo = -1, hi = ni - 1;
            while (lo < hi) {
                int mid = lo + ((hi - lo + 1) >> 1);
                if ((double)mid * dx + originX <= target)
                    lo = mid;
                else
                    hi = mid - 1;
            }
            return lo;
        }

        // ---- Exact +x BVH traversals ----

        // chi(p_eps) and the on-surface correction: the sum of w_T(p_eps) over the triangles T that contain p
        [MethodImpl(JitHints.Optimize)]
        int signed_crossings_x(int iBox, double px, double py, double pz, ref double surfaceCorrection)
        {
            List<int> pending = pendingOnBoundary;
            if (pending != null && pending.Count > 0)
                pending.Clear();   // left by an evaluation that threw
            int chi = signed_crossings_x_rec(iBox, px, py, pz, ref surfaceCorrection);
            pending = pendingOnBoundary;
            if (pending != null && pending.Count > 0)
                surfaceCorrection += resolve_pending_on_boundary(px, py, pz, pending);
            return chi;
        }

        [MethodImpl(JitHints.Optimize)]
        int signed_crossings_x_rec(int iBox, double px, double py, double pz, ref double surfaceCorrection)
        {
            ref FlatBox box = ref boxes[iBox];
            if (py < box.MinY || py > box.MaxY || pz < box.MinZ || pz > box.MaxZ || px > box.MaxX)
                return 0;

            if (box.Child2 <= -2) {
                int start = box.Child1;
                int end = start - (box.Child2 + 2);
                bool mayContainP = px >= box.MinX;
                int sum = 0;
                for (int i = start; i < end; ++i) {
                    ref FlatTri t = ref tris[i];
                    int s = line_crossing_x(py, pz, t.A, t.B, t.C);
                    if (s != 0 && is_ahead_x(px, py, pz, t.A, t.B, t.C, s))
                        sum += s;
                    if (mayContainP) {
                        int cls = tri_on_surface_class(px, py, pz, t.A, t.B, t.C, out double half);
                        if (cls == 2)
                            surfaceCorrection += half;
                        else if (cls == 1)
                            add_pending_on_boundary(i);
                    }
                }
                return sum;
            }

            int total = signed_crossings_x_rec(box.Child1, px, py, pz, ref surfaceCorrection);
            if (box.Child2 >= 0)
                total += signed_crossings_x_rec(box.Child2, px, py, pz, ref surfaceCorrection);
            return total;
        }

        [MethodImpl(JitHints.Optimize)]
        void collect_line_crossings_x(int iBox, double py, double pz, List<LineHit> hits, List<int> rowLeaves)
        {
            ref FlatBox box = ref boxes[iBox];
            if (py < box.MinY || py > box.MaxY || pz < box.MinZ || pz > box.MaxZ)
                return;

            if (box.Child2 <= -2) {
                rowLeaves.Add(iBox);
                int start = box.Child1;
                int end = start - (box.Child2 + 2);
                for (int i = start; i < end; ++i) {
                    ref FlatTri t = ref tris[i];
                    int s = line_crossing_x(py, pz, t.A, t.B, t.C);
                    if (s != 0) {
                        double minX = Math.Min(t.A.x, Math.Min(t.B.x, t.C.x));
                        double maxX = Math.Max(t.A.x, Math.Max(t.B.x, t.C.x));
                        hits.Add(new LineHit { TriIndex = i, MinX = minX, MaxX = maxX, Sign = s });
                    }
                }
                return;
            }

            collect_line_crossings_x(box.Child1, py, pz, hits, rowLeaves);
            if (box.Child2 >= 0)
                collect_line_crossings_x(box.Child2, py, pz, hits, rowLeaves);
        }
    }
}
