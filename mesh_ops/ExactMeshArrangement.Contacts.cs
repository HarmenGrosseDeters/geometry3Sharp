// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact arrangement: triangles that only touch, and the points where a triangle meets a plane
namespace g3
{
    internal partial class ExactMeshArrangement
    {
        // all corners of one triangle strictly on one side of the other's plane (exact double predicates)
        [MethodImpl(JitHints.Optimize)]
        bool separated(InputTriangle T, InputTriangle U)
        {
            Vector3d t0 = input_vertex(T, 0), t1 = input_vertex(T, 1), t2 = input_vertex(T, 2);
            Vector3d u0 = input_vertex(U, 0), u1 = input_vertex(U, 1), u2 = input_vertex(U, 2);
            int a = ExactPredicates.Orient3d(u0, u1, u2, t0), b = ExactPredicates.Orient3d(u0, u1, u2, t1), c = ExactPredicates.Orient3d(u0, u1, u2, t2);
            if ((a > 0 && b > 0 && c > 0) || (a < 0 && b < 0 && c < 0))
                return true;
            a = ExactPredicates.Orient3d(t0, t1, t2, u0); b = ExactPredicates.Orient3d(t0, t1, t2, u1); c = ExactPredicates.Orient3d(t0, t1, t2, u2);
            return (a > 0 && b > 0 && c > 0) || (a < 0 && b < 0 && c < 0);
        }

        // triangles of one mesh that share vertices and do not intersect anywhere else (exact)
        [MethodImpl(JitHints.Optimize)]
        internal bool touch_only(InputTriangle T, InputTriangle U)
        {
            int shared = 0;
            for (int k = 0; k < 3; ++k) {
                int c = U.Corners[k];
                if (c == T.Corners[0] || c == T.Corners[1] || c == T.Corners[2])
                    shared++;
            }
            // quick test: the corners of one triangle that are not shared all strictly on one side of the other's
            // plane: then they meet at most in the shared vertices (for a shared edge: the triangles are not
            // coplanar, so the plane of one meets the other only in the edge)
            int st = -1;       // (shared = 3: the general code, as before)
            if (shared < 3) {
                st = one_side_except_shared(T, U);
                if (st > 0 || (st < 0 && shared < 2 && one_side_except_shared(U, T) > 0))
                    return true;
            }
            // corners by point id, so that coincident (unwelded) vertices count as shared
            Index3i pa = new Index3i(T.Corners[0], T.Corners[1], T.Corners[2]), pb = new Index3i(U.Corners[0], U.Corners[1], U.Corners[2]);
            Triangle3d A = new Triangle3d(T.V0, T.V1, T.V2), B = new Triangle3d(U.V0, U.V1, U.V2);
            // the projection filter first: it answers only where the exact test's answer is known (TriangleTriangleFilter, it
            // never changes a decision of IntersectsBeyondShared), and decides 96 % of the pairs that reach here
            // (docs/perf/BOOLEAN_THREAD_SCALING.md, section 7.1)
            int decided = TriangleTriangleFilter.BeyondShared(pa, ref A, pb, ref B);
            if (decided != TriangleTriangleFilter.Undecided)
                return decided != TriangleTriangleFilter.Intersecting;
            // (all non-shared corners of U in T's plane: the coplanar branches of IntersectsBeyondShared without their
            // Orient3d, which are 0; docs/design/CHEAPER_CONSTRUCTIONS.md, section 4.1)
            if (st == 0 && shared > 0)
                return ExactTriangleIntersection.IntersectsBeyondSharedCoplanar(pa, ref A, pb, ref B) == false;
            return ExactTriangleIntersection.IntersectsBeyondShared(pa, ref A, pb, ref B) == false;
        }

        // two triangles of one mesh that share an edge (two corners by point id). #3165: a coplanar triangle T that shares an edge e with the
        // owner of a non-coplanar segment must still carry the split points that other-mesh coplanar flat edges put on e; touch_only alone
        // would skip it and leave a collinear T-junction
        [MethodImpl(JitHints.Optimize)]
        internal static bool shares_edge(InputTriangle T, InputTriangle U)
        {
            int shared = 0;
            for (int k = 0; k < 3; ++k) {
                int c = U.Corners[k];
                if (c == T.Corners[0] || c == T.Corners[1] || c == T.Corners[2])
                    shared++;
            }
            return shared >= 2;
        }

        // the corners of U not shared with T against T's plane (T and U share at most two corners): 1 all strictly on
        // one side; 0 all in the plane; -1 otherwise (on both sides, or some in the plane and some not)
        [MethodImpl(JitHints.Optimize)]
        int one_side_except_shared(InputTriangle T, InputTriangle U)
        {
            Vector3d t0 = input_vertex(T, 0), t1 = input_vertex(T, 1), t2 = input_vertex(T, 2);
            int side = 0;
            bool zero = false;
            for (int k = 0; k < 3; ++k) {
                int c = U.Corners[k];
                if (c == T.Corners[0] || c == T.Corners[1] || c == T.Corners[2])
                    continue;
                int o = ExactPredicates.Orient3d(t0, t1, t2, input_vertex(U, k));
                if (o == 0) {
                    if (side != 0)
                        return -1;
                    zero = true;
                } else {
                    if (zero || (side != 0 && o != side))
                        return -1;
                    side = o;
                }
            }
            return zero ? 0 : (side != 0) ? 1 : -1;
        }

        // pairs of two meshes that meet in a common corner and nowhere else (#3669). Where two solids touch at a vertex with n and m
        // triangles there are n * m of them, so they are counted and not kept as candidate pairs
        long cornerContactPairs;
        /// <summary> for tests: the pairs of the last Compute() that were not kept </summary>
        internal long CornerContactPairs { get { return cornerContactPairs; } }

        /// <summary>
        /// true if the triangles ti and ui, of two meshes and neither degenerate, meet exactly in one corner of both (the same point id):
        /// the two other corners of one lie strictly on one side of the other's plane, so that it meets that plane in the corner alone,
        /// which the other holds. Of what intersect() does with such a pair only the count matters: the common corner as a point of each
        /// triangle is removed again (prepare_touched), and the other mesh is marked as touching by the shared corner itself (Compute)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        bool drop_corner_contact(int ti, int ui)
        {
            // (with covers, intersect() looks at covered cells and points)
            if (has_covers || DropCornerContactPairs == false)
                return false;
            InputTriangle T = Triangles[ti], U = Triangles[ui];
            int shared = 0;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b)
                    if (T.Corners[a] == U.Corners[b])
                        shared++;
            // (two shared corners: the pair can meet along the edge, which is recorded as a segment and as partners)
            return shared == 1 && (one_side_except_shared(T, U) > 0 || one_side_except_shared(U, T) > 0);
        }

        // the points where the boundary of t meets the plane (key; t is not in the plane)
        [MethodImpl(JitHints.Optimize)]
        List<int> plane_points(InputTriangle t, int[] side, int plane)
        {
            var pts = new List<int>();
            for (int k = 0; k < 3; ++k) {
                if (side[k] == 0)
                    pts.Add(t.Corners[k]);
                int k1 = (k + 1) % 3;
                if (side[k] * side[k1] < 0)
                    pts.Add(EdgePlanePointImplicit(t.Corners[k], t.Corners[k1], plane));
            }
            return pts;
        }

        [MethodImpl(JitHints.Optimize)]
        void min_max(List<int> pts, in Direction d, out int lo, out int hi)
        {
            lo = hi = pts[0];
            for (int k = 1; k < pts.Count; ++k) {
                if (compare_along(d, pts[k], lo) < 0) lo = pts[k];
                if (compare_along(d, pts[k], hi) > 0) hi = pts[k];
            }
        }

        // extremes (by ComparePoints) of the points where the boundary of t meets the plane (key; t is not in the plane)
        // A non-coplanar triangle meeting a plane has 1 or 2 boundary intersection points (never 3).
        [MethodImpl(JitHints.Optimize)]
        void plane_points_min_max(InputTriangle t, int s0, int s1, int s2, int plane, out int lo, out int hi, KeyCache cache = null)
        {
            Index3i tc = t.Corners;
            int c0 = tc.a, c1 = tc.b, c2 = tc.c;
            int p0 = 0, p1 = 0, n = 0;
            if (s0 == 0) { p0 = c0; n = 1; }
            if (s0 * s1 < 0) { int x = EdgePlanePointImplicit(c0, c1, plane, cache); if (n == 0) p0 = x; else p1 = x; n++; }
            if (s1 == 0) { if (n == 0) p0 = c1; else p1 = c1; n++; }
            if (s1 * s2 < 0) { int x = EdgePlanePointImplicit(c1, c2, plane, cache); if (n == 0) p0 = x; else p1 = x; n++; }
            if (s2 == 0) { if (n == 0) p0 = c2; else p1 = c2; n++; }
            if (s2 * s0 < 0) { int x = EdgePlanePointImplicit(c2, c0, plane, cache); if (n == 0) p0 = x; else p1 = x; n++; }
            if (n > 1 && ComparePoints(p0, p1) > 0) {
                lo = p1; hi = p0;
            } else {
                lo = p0; hi = (n > 1) ? p1 : p0;
            }
        }

        // clip segment p-q (an edge of a triangle in the plane of t, on the line t.P ∩ line) to the closed triangle t,
        // add the result to t
        [MethodImpl(JitHints.Optimize)]
        bool clip_into(InputTriangle t, int p, int q, int line, IntersectWorker worker = null)
        {
            Index3i tc = t.Corners;
            int c0 = tc.a, c1 = tc.b, c2 = tc.c;
            int op0 = Orient(t, c0, c1, p), oq0 = Orient(t, c0, c1, q);
            if (op0 < 0 && oq0 < 0)
                return false;
            int op1 = Orient(t, c1, c2, p), oq1 = Orient(t, c1, c2, q);
            if (op1 < 0 && oq1 < 0)
                return false;
            int op2 = Orient(t, c2, c0, p), oq2 = Orient(t, c2, c0, q);
            if (op2 < 0 && oq2 < 0)
                return false;

            bool pIn = op0 >= 0 && op1 >= 0 && op2 >= 0;
            bool qIn = oq0 >= 0 && oq1 >= 0 && oq2 >= 0;
            if (pIn && qIn) {
                int cmp = ComparePoints(p, q);
                if (worker != null && worker.StageWrites) {
                    if (cmp == 0)
                        worker.AddPt(t.Index, p);
                    else if (cmp < 0)
                        worker.AddSeg(t.Index, p, q, line);
                    else
                        worker.AddSeg(t.Index, q, p, line);
                } else if (worker != null && worker.DirectNoLock) {
                    if (cmp == 0)
                        t.AddPoint(p);
                    else
                        t.AddSegment(cmp < 0 ? new Segment(p, q, line) : new Segment(q, p, line));
                } else {
                    lock (t.Lock) {
                        if (cmp == 0)
                            t.AddPoint(p);
                        else
                            t.AddSegment(cmp < 0 ? new Segment(p, q, line) : new Segment(q, p, line));
                    }
                }
                return true;
            }

            int oc0 = Orient(t, p, q, c0);
            int oc1 = Orient(t, p, q, c1);
            int oc2 = Orient(t, p, q, c2);
            if ((oc0 > 0 && oc1 > 0 && oc2 > 0) || (oc0 < 0 && oc1 < 0 && oc2 < 0))
                return false;

            KeyCache cache = worker?.Cache;
            int lo = 0, hi = 0, n = 0;
            if (pIn) { lo = hi = p; n = 1; }
            if (qIn) add_clip_cand(q, ref lo, ref hi, ref n);
            if (oc0 == 0 && strictly_between_points(p, q, c0))
                add_clip_cand(c0, ref lo, ref hi, ref n);
            if (oc0 * oc1 < 0 && op0 * oq0 < 0)
                add_clip_cand(SegmentsPointImplicit(p, q, c0, c1, t.Axis, cache), ref lo, ref hi, ref n);
            if (oc1 == 0 && strictly_between_points(p, q, c1))
                add_clip_cand(c1, ref lo, ref hi, ref n);
            if (oc1 * oc2 < 0 && op1 * oq1 < 0)
                add_clip_cand(SegmentsPointImplicit(p, q, c1, c2, t.Axis, cache), ref lo, ref hi, ref n);
            if (oc2 == 0 && strictly_between_points(p, q, c2))
                add_clip_cand(c2, ref lo, ref hi, ref n);
            if (oc2 * oc0 < 0 && op2 * oq2 < 0)
                add_clip_cand(SegmentsPointImplicit(p, q, c2, c0, t.Axis, cache), ref lo, ref hi, ref n);

            if (n == 0)
                return false;
            bool isPt = lo == hi || ComparePoints(lo, hi) == 0;
            // (the lines are cut in cut_coplanar_lines, once the flat edges are known)
            if (isPt && UsedCoverFacets && covered_point(lo, t.Index, line >> 2, out _))
                return true;
            if (worker != null && worker.StageWrites) {
                if (isPt)
                    worker.AddPt(t.Index, lo);
                else
                    worker.AddSeg(t.Index, lo, hi, line);
            } else if (worker != null && worker.DirectNoLock) {
                if (isPt)
                    t.AddPoint(lo);
                else
                    t.AddSegment(new Segment(lo, hi, line));
            } else {
                lock (t.Lock) {
                    if (isPt)
                        t.AddPoint(lo);
                    else
                        t.AddSegment(new Segment(lo, hi, line));
                }
            }
            return true;
        }

        [MethodImpl(JitHints.Optimize)]
        void add_clip_cand(int x, ref int lo, ref int hi, ref int n)
        {
            if (n == 0) {
                lo = hi = x;
                n = 1;
            } else {
                if (ComparePoints(x, lo) < 0) lo = x;
                else if (ComparePoints(x, hi) > 0) hi = x;
                n++;
            }
        }

        // r (on the line p-q) is in the closed segment p-q
        [MethodImpl(JitHints.Optimize)]
        bool between(in Direction d, int p, int q, int r)
        {
            int a = compare_along(d, p, r), b = compare_along(d, r, q);
            return (a <= 0 && b <= 0) || (a >= 0 && b >= 0);
        }

        // r (on the line p-q, p != q) is strictly between p and q (ComparePoints is strictly monotonic along any line)
        [MethodImpl(JitHints.Optimize)]
        bool strictly_between_points(int p, int q, int r)
        {
            int a = ComparePoints(p, r);
            if (a == 0) return false;
            int b = ComparePoints(r, q);
            return (a < 0) ? (b < 0) : (b > 0);
        }
    }
}
