// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact planar simplification: triangulating the hole of a removed vertex (kernel ears and ear clipping)
namespace g3
{
    internal partial class ExactPlanarSimplify
    {
        /// <summary> orient() calls of ear_clip made because the floating-point filter left the sign open (for tests: the exact calls the filter saves) </summary>
        internal long EarExactOrients;
        /// <summary> points x that ear_clip tested against a triangle </summary>
        internal long EarTests;

        // x lies in the closed counter-clockwise triangle (a, b, c): orient(a, b, x), orient(b, c, x) and orient(c, a, x) are all
        // >= 0. Any one of them that the floating-point filter shows to be negative decides the answer false (the exact sign has the
        // sign of the filter's, see ExactMeshArrangement.EdgeSign), so the exact orient (which for x on a line of the triangle is 0 and always
        // runs the exact stage) is called only for the signs the filter left open, and only if none is negative. The value is the
        // AND of the same three exact signs as before.
        [MethodImpl(JitHints.Optimize)]
        internal bool in_closed_triangle(int g, int a, int b, int c, int x)
        {
            var f = arr.BeginTriangleFilter(groupTri[g], a, b, c);
            return in_closed_triangle(g, a, b, c, x, ref f, ref EarTests, ref EarExactOrients);
        }

        [MethodImpl(JitHints.Optimize)]
        bool in_closed_triangle(int g, int a, int b, int c, int x, ref ExactMeshArrangement.TriangleFilter f, ref long earTests, ref long earExactOrients)
        {
            earTests++;
            int sg = groupSign[g];
            int s1 = sg * arr.EdgeSign(ref f, 0, x);
            if (s1 < 0) return false;
            int s2 = sg * arr.EdgeSign(ref f, 1, x);
            if (s2 < 0) return false;
            int s3 = sg * arr.EdgeSign(ref f, 2, x);
            if (s3 < 0) return false;
            if (s1 == 0) { earExactOrients++; if (orient(g, a, b, x) < 0) return false; }
            if (s2 == 0) { earExactOrients++; if (orient(g, b, c, x) < 0) return false; }
            if (s3 == 0) { earExactOrients++; if (orient(g, c, a, x) < 0) return false; }
            return true;
        }

        // the box of a point in the coordinates (i, j): its approximation widened by its error and by a relative margin that covers the
        // roundings of the widening (2^-50 of the largest magnitude involved). A coordinate that is not finite gives the whole line, so
        // that the point is never skipped
        [MethodImpl(JitHints.Optimize)]
        void point_box(int x, int i, int j, out double loI, out double hiI, out double loJ, out double hiJ)
        {
            Vector3d a = arr.Approx(x);
            double e = arr.ApproxError(x);
            box_axis(a[i], e, out loI, out hiI);
            box_axis(a[j], e, out loJ, out hiJ);
        }

        [MethodImpl(JitHints.Optimize)]
        internal static void box_axis(double v, double e, out double lo, out double hi)
        {
            double w = (v < 0 ? -v : v) + e;
            double margin = w * 8.8817841970012523e-16 + 1e-300;     // 2^-50 w
            if (!(w <= double.MaxValue / 4) || !(e >= 0)) {
                lo = double.NegativeInfinity; hi = double.PositiveInfinity;
                return;
            }
            lo = v - e - margin;
            hi = v + e + margin;
        }

        // true if the floating-point filter shows that the point j lies strictly on the outer side of one of the edges (a, b), (b, c),
        // (c, a) of the counter-clockwise ear triangle: the same decision as the first stage of in_closed_triangle (EdgeSign: the same
        // orient2d_approx, the same bounds), from local copies of the approximations. sgn is the product of the group's sign and the
        // plane's, so that a negative filtered sign (the point is outside) is a negative product. False where the filter does not decide
        // or an error bound is not a number
        [MethodImpl(JitHints.Optimize)]
        // what both ear loops know of a polygon point: its error-widened box in the plane's axes, its approximation and the error bound of
        // the approximation (the half-plane filter's input)
        internal void ear_point(int p, int axI, int axJ, out double loI, out double hiI, out double loJ, out double hiJ, out Vector3d apx, out double apxErr)
        {
            point_box(p, axI, axJ, out loI, out hiI, out loJ, out hiJ);
            apx = arr.Approx(p);
            apxErr = arr.ApproxError(p);
        }

        internal static bool outside_by_filter(Vector3d[] ap, double[] er, int ia, int ib, int ic, int jx, int axI, int axJ, int sgn)
        {
            double ex = er[jx];
            for (int edge = 0; edge < 3; ++edge) {
                int u = edge == 0 ? ia : (edge == 1 ? ib : ic);
                int w = edge == 0 ? ib : (edge == 1 ? ic : ia);
                double e = er[u];
                if (!(e >= 0) || !(er[w] >= 0) || !(ex >= 0))
                    return false;
                if (er[w] > e) e = er[w];
                if (ex > e) e = ex;
                double err;
                double fdet = ExactMeshArrangement.orient2d_approx(ap[u], ap[w], ap[jx], axI, axJ, e, out err);
                if (fdet > err) { if (sgn < 0) return true; }
                else if (-fdet > err) { if (sgn > 0) return true; }
            }
            return false;
        }
        /// <summary> holes that kernel_ears did not triangulate, so ear_clip did (design note section 9: none for a valid star) </summary>
        internal long KernelFallbacks;

        // the hole of v: kernel ears, or ear_clip where kernel_ears gives up (counted)
        [MethodImpl(JitHints.Optimize)]
        internal bool hole_clip(int g, int v, List<int> poly, bool half, List<Index3i> add, ref long earTests, ref long earExactOrients, ref long kernelFallbacks)
        {
            // (a side of fewer than three points: one triangle on a side of a crease point, which an exact arrangement does not have,
            // because a point inside the straight edge of two planes would make it of zero area; the point stays. ear_clip would read
            // p[2] past the end)
            if (poly.Count < 3)
                return false;
            if (KernelEars) {
                int start = add.Count;
                if (kernel_ears(g, v, poly, half, add))
                    return true;
                while (add.Count > start)
                    add.RemoveAt(add.Count - 1);
                kernelFallbacks++;
            }
            return ear_clip(g, poly, add, ref earTests, ref earExactOrients);
        }

        // Triangulates the hole of the removed point v by kernel ears (design note PLANAR_SIMPLIFY_REGIONS.md section 9): poly is the
        // link of v, counter-clockwise; whole star (half false): v inside the polygon; half star (half true): v on the closing edge
        // poly[m-1] - poly[0]. A link point k is an ear when the quad (v, prev, k, next) is strictly convex: prev, k, next turn strictly
        // left and v lies strictly on the other side of the chord prev - next. Clipping it is the flip of the spoke v - k, and the star
        // stays a star. Every point is tested again only when a neighbour was clipped (a queue in link order), so the hole costs O(m)
        // exact orientations and no emptiness test. Ends with one triangle, or with the two of a quadrilateral whose diagonal holds v
        // (section 9.2). False, with add unchanged in meaning (the caller drops what was added), where the precondition does not hold
        // (a star triangle not strictly counter-clockwise, a link that turns around v other than once, or for a half star v not
        // strictly inside the closing edge) or no end state is reached: then ear_clip triangulates the hole
        [MethodImpl(JitHints.Optimize)]
        internal bool kernel_ears(int g, int v, List<int> poly, bool half, List<Index3i> add)
        {
            int m = poly.Count;
            if (m < 3)
                return false;
            int p0 = poly[0], p1 = poly[1];
            // the star triangles (v, poly[k], poly[k + 1]) strictly counter-clockwise (v strictly inside the kernel)
            int pairs = half ? m - 1 : m;
            for (int k = 0; k < pairs; ++k)
                if (orient(g, v, poly[k], poly[k + 1 == m ? 0 : k + 1]) <= 0)
                    return false;
            // the turn of the link around v (section 9.1): the side of each point to the line v - p0. A whole star: no point after p1 in
            // the direction of p0 and no step from the right side to the left side (each would be one more turn). A half star: every
            // inner point strictly left, the last one on the line (then opposite p0: the star triangle before it turns by less than pi)
            int prevSide = orient(g, v, p0, p1);
            for (int k = 2; k < m; ++k) {
                int side = orient(g, v, p0, poly[k]);
                if (half) {
                    if (k < m - 1 ? side <= 0 : side != 0)
                        return false;
                } else {
                    if (side == 0 && orient(g, v, p1, poly[k]) < 0)
                        return false;
                    if (prevSide < 0 && side > 0)
                        return false;
                }
                prevSide = side;
            }
            var prv = new int[m];
            var nxt = new int[m];
            var gone = new bool[m];
            for (int k = 0; k < m; ++k) {
                prv[k] = k == 0 ? m - 1 : k - 1;
                nxt[k] = k + 1 == m ? 0 : k + 1;
            }
            // (the ends of a half star enter the queue too, but are never ears: v lies on the segment between them, on the end's side
            // of its chord, section 9.3)
            var work = new Queue<int>();
            for (int k = 0; k < m; ++k)
                work.Enqueue(k);
            int count = m;
            while (count > 3 && work.Count > 0) {
                int k = work.Dequeue();
                if (gone[k])
                    continue;
                int a = prv[k], c = nxt[k];
                int pa = poly[a], pk = poly[k], pc = poly[c];
                if (orient(g, pa, pk, pc) <= 0 || orient(g, pa, pc, v) <= 0)
                    continue;
                add.Add(new Index3i(pa, pk, pc));
                gone[k] = true;
                nxt[a] = c;
                prv[c] = a;
                count--;
                work.Enqueue(a);
                work.Enqueue(c);
            }
            var r = new int[4];
            int nr = 0;
            for (int k = 0; k < m && nr <= 4; ++k)
                if (gone[k] == false) {
                    if (nr < 4)
                        r[nr] = poly[k];
                    nr++;
                }
            if (nr == 3) {
                add.Add(new Index3i(r[0], r[1], r[2]));
                return true;
            }
            // no ear and four points left: v lies on a diagonal (section 9.2; only a whole star gets here)
            if (nr == 4 && half == false) {
                if (orient(g, r[0], r[2], v) == 0) {
                    add.Add(new Index3i(r[0], r[1], r[2]));
                    add.Add(new Index3i(r[2], r[3], r[0]));
                    return true;
                }
                if (orient(g, r[1], r[3], v) == 0) {
                    add.Add(new Index3i(r[1], r[2], r[3]));
                    add.Add(new Index3i(r[3], r[0], r[1]));
                    return true;
                }
            }
            return false;
        }

        // triangulates a simple counter-clockwise polygon (no repeated vertices) without new vertices
        [MethodImpl(JitHints.Optimize)]
        internal bool ear_clip(int g, List<int> poly, List<Index3i> add)
        {
            return ear_clip(g, poly, add, ref EarTests, ref EarExactOrients);
        }

        [MethodImpl(JitHints.Optimize)]
        bool ear_clip(int g, List<int> poly, List<Index3i> add, ref long earTests, ref long earExactOrients)
        {
            if (EarPrefilter && arr.DisableFilters == false && poly.Count >= EarIndexFrom) {
                int r = ear_clip_indexed(g, poly, add, ref earTests, ref earExactOrients);
                if (r >= 0)
                    return r == 1;
            }
            var p = new List<int>(poly);
            // the boxes of the points (their approximations widened by their errors, in the projection of the group's plane): a point whose
            // box is disjoint from the box of an ear's three corners lies outside the closed triangle, so the closed-triangle test would
            // say false; it is not run for it. The ear chosen is the same, only the tests that cannot say true are saved (#2257: a
            // polygon of m points cost m tests per ear, and the polygons grow with the size of the flat region)
            double[] loI = null, hiI = null, loJ = null, hiJ = null;
            Vector3d[] apx = null;
            double[] apxErr = null;
            int axI = 0, axJ = 0;
            if (EarPrefilter && arr.DisableFilters == false && p.Count > 8) {
                axI = (groupTri[g].Axis + 1) % 3; axJ = (groupTri[g].Axis + 2) % 3;
                loI = new double[p.Count]; hiI = new double[p.Count]; loJ = new double[p.Count]; hiJ = new double[p.Count];
                apx = new Vector3d[p.Count]; apxErr = new double[p.Count];
                for (int k = 0; k < p.Count; ++k)
                    ear_point(p[k], axI, axJ, out loI[k], out hiI[k], out loJ[k], out hiJ[k], out apx[k], out apxErr[k]);
            }
            while (p.Count > 3) {
                int n = p.Count;
                bool found = false;
                for (int i = 0; i < n && found == false; ++i) {
                    int ia = (i + n - 1) % n, ic = (i + 1) % n;
                    int a = p[ia], b = p[i], c = p[ic];
                    if (orient(g, a, b, c) <= 0)
                        continue;
                    bool empty = true;
                    var filter = arr.BeginTriangleFilter(groupTri[g], a, b, c);
                    double minI = 0, maxI = 0, minJ = 0, maxJ = 0;
                    int sgn = groupSign[g] * groupTri[g].Sign;
                    if (loI != null) {
                        // (no NaN: the bounds are finite or infinite, see box_axis)
                        minI = loI[ia]; if (loI[i] < minI) minI = loI[i]; if (loI[ic] < minI) minI = loI[ic];
                        maxI = hiI[ia]; if (hiI[i] > maxI) maxI = hiI[i]; if (hiI[ic] > maxI) maxI = hiI[ic];
                        minJ = loJ[ia]; if (loJ[i] < minJ) minJ = loJ[i]; if (loJ[ic] < minJ) minJ = loJ[ic];
                        maxJ = hiJ[ia]; if (hiJ[i] > maxJ) maxJ = hiJ[i]; if (hiJ[ic] > maxJ) maxJ = hiJ[ic];
                    }
                    for (int j = 0; j < n && empty; ++j) {
                        int x = p[j];
                        if (x == a || x == b || x == c)
                            continue;
                        // (the boxes are !(<) and !(>) tests: a NaN bound never skips a point)
                        if (loI != null && (hiI[j] < minI || loI[j] > maxI || hiJ[j] < minJ || loJ[j] > maxJ))
                            continue;
                        if (loI != null && outside_by_filter(apx, apxErr, ia, i, ic, j, axI, axJ, sgn))
                            continue;
                        if (in_closed_triangle(g, a, b, c, x, ref filter, ref earTests, ref earExactOrients))
                            empty = false;
                    }
                    if (empty == false)
                        continue;
                    add.Add(new Index3i(a, b, c));
                    p.RemoveAt(i);
                    if (loI != null) {
                        // (the boxes follow the points)
                        Array.Copy(loI, i + 1, loI, i, n - 1 - i); Array.Copy(hiI, i + 1, hiI, i, n - 1 - i);
                        Array.Copy(loJ, i + 1, loJ, i, n - 1 - i); Array.Copy(hiJ, i + 1, hiJ, i, n - 1 - i);
                        Array.Copy(apx, i + 1, apx, i, n - 1 - i); Array.Copy(apxErr, i + 1, apxErr, i, n - 1 - i);
                    }
                    found = true;
                }
                if (found == false)
                    return false;
            }
            if (orient(g, p[0], p[1], p[2]) <= 0)
                return false;
            add.Add(new Index3i(p[0], p[1], p[2]));
            return true;
        }
        internal const int DefaultEarIndexFrom = 256;
        /// <summary> polygons clipped by ear_clip_indexed (for tests) </summary>
        internal long EarIndexedPolygons;
        /// <summary> points that ear_clip_indexed's emptiness tests visited (for tests: the work the tree saves) </summary>
        internal long EarPointVisits;

        // ear_clip for large polygons (#2257, B2 lever 2), the same ears in the same order: the polygon is a doubly linked list
        // walked from its first point, as the loop over p from index 0 is (clipping p[i] removes it from the list; the first
        // point is then the next one if p[0] was clipped), so no List.RemoveAt and no shift of the boxes per ear; and the
        // emptiness test asks a LooseQuadtree2d of the points' boxes for the points whose box meets the ear's box. That is a
        // superset of the points the box prefilter of ear_clip keeps (the same closed test: boxes that touch meet), each of
        // which gets the same three tests (the box, the half-plane filter, the exact closed triangle); the others the box
        // prefilter skips anyway. So an ear is empty here iff it is empty there, and every choice is the same. A clipped point
        // leaves the tree (it is no longer a point of the polygon, as it leaves p). Returns 1 / 0 as ear_clip, or -1 where a box
        // is not finite (the tree takes finite boxes only): then ear_clip runs as before
        [MethodImpl(JitHints.Optimize)]
        int ear_clip_indexed(int g, List<int> poly, List<Index3i> add, ref long earTests, ref long earExactOrients)
        {
            int m = poly.Count;
            int axI = (groupTri[g].Axis + 1) % 3, axJ = (groupTri[g].Axis + 2) % 3;
            var v = new EarVisitor {
                LoI = new double[m], HiI = new double[m], LoJ = new double[m], HiJ = new double[m],
                Apx = new Vector3d[m], ApxErr = new double[m], AxI = axI, AxJ = axJ, Poly = poly, Owner = this, G = g,
                Sgn = groupSign[g] * groupTri[g].Sign
            };
            var boxes = new AxisAlignedBox2d[m];
            for (int k = 0; k < m; ++k) {
                ear_point(poly[k], axI, axJ, out v.LoI[k], out v.HiI[k], out v.LoJ[k], out v.HiJ[k], out v.Apx[k], out v.ApxErr[k]);
                if (double.IsInfinity(v.LoI[k]) || double.IsInfinity(v.HiI[k]) || double.IsInfinity(v.LoJ[k]) || double.IsInfinity(v.HiJ[k]))
                    return -1;
                boxes[k] = new AxisAlignedBox2d(new Vector2d(v.LoI[k], v.LoJ[k]), new Vector2d(v.HiI[k], v.HiJ[k]));
            }
            EarIndexedPolygons++;
            var tree = new LooseQuadtree2d(boxes, false);
            var next = new int[m];
            var prev = new int[m];
            for (int k = 0; k < m; ++k) {
                next[k] = k + 1 < m ? k + 1 : 0;
                prev[k] = k > 0 ? k - 1 : m - 1;
            }
            int head = 0, n = m;
            // (m - 2 triangles: one growth of add instead of a doubling chain per polygon)
            if (add.Capacity < add.Count + m)
                add.Capacity = add.Count + m;
            v.EarTests = earTests;
            v.EarExactOrients = earExactOrients;
            v.Visits = 0;
            try {
                while (n > 3) {
                    bool found = false;
                    for (int i = head, tried = 0; tried < n && found == false; i = next[i], ++tried) {
                        int ia = prev[i], ic = next[i];
                        int a = poly[ia], b = poly[i], c = poly[ic];
                        if (orient(g, a, b, c) <= 0)
                            continue;
                        v.A = a; v.B = b; v.C = c; v.Ia = ia; v.Ib = i; v.Ic = ic;
                        v.Filter = arr.BeginTriangleFilter(groupTri[g], a, b, c);
                        // (as in ear_clip; no NaN: the bounds are finite here)
                        v.MinI = v.LoI[ia]; if (v.LoI[i] < v.MinI) v.MinI = v.LoI[i]; if (v.LoI[ic] < v.MinI) v.MinI = v.LoI[ic];
                        v.MaxI = v.HiI[ia]; if (v.HiI[i] > v.MaxI) v.MaxI = v.HiI[i]; if (v.HiI[ic] > v.MaxI) v.MaxI = v.HiI[ic];
                        v.MinJ = v.LoJ[ia]; if (v.LoJ[i] < v.MinJ) v.MinJ = v.LoJ[i]; if (v.LoJ[ic] < v.MinJ) v.MinJ = v.LoJ[ic];
                        v.MaxJ = v.HiJ[ia]; if (v.HiJ[i] > v.MaxJ) v.MaxJ = v.HiJ[i]; if (v.HiJ[ic] > v.MaxJ) v.MaxJ = v.HiJ[ic];
                        // (Traverse is true iff the visitor found a point in the closed ear: then it is no ear)
                        if (tree.Traverse(ref v))
                            continue;
                        add.Add(new Index3i(a, b, c));
                        next[ia] = ic;
                        prev[ic] = ia;
                        if (head == i)
                            head = ic;
                        --n;
                        tree.Remove(i);
                        found = true;
                    }
                    if (found == false)
                        return 0;
                }
                int p1 = next[head], p2 = next[p1];
                if (orient(g, poly[head], poly[p1], poly[p2]) <= 0)
                    return 0;
                add.Add(new Index3i(poly[head], poly[p1], poly[p2]));
                return 1;
            } finally {
                earTests = v.EarTests;
                earExactOrients = v.EarExactOrients;
                EarPointVisits += v.Visits;
            }
        }

        // the emptiness test of one ear over the tree: the points of ear_clip's loop, in the tree's order (the answer, whether
        // any point is in the closed ear, does not depend on the order)
        struct EarVisitor : IQuadtreeVisitor2d
        {
            public double[] LoI, HiI, LoJ, HiJ, ApxErr;
            public Vector3d[] Apx;
            public List<int> Poly;
            public ExactPlanarSimplify Owner;
            public ExactMeshArrangement.TriangleFilter Filter;
            public int G, AxI, AxJ, Sgn, A, B, C, Ia, Ib, Ic;
            public double MinI, MaxI, MinJ, MaxJ;
            public long EarTests, EarExactOrients, Visits;

            public bool TestRegion(AxisAlignedBox2d region)
            {
                return region.Min.x <= MaxI && region.Max.x >= MinI && region.Min.y <= MaxJ && region.Max.y >= MinJ;
            }

            public bool Visit(int j)
            {
                Visits++;
                int x = Poly[j];
                if (x == A || x == B || x == C)
                    return false;
                // (the tests of ear_clip's loop, in its order)
                if (HiI[j] < MinI || LoI[j] > MaxI || HiJ[j] < MinJ || LoJ[j] > MaxJ)
                    return false;
                if (outside_by_filter(Apx, ApxErr, Ia, Ib, Ic, j, AxI, AxJ, Sgn))
                    return false;
                return Owner.in_closed_triangle(G, A, B, C, x, ref Filter, ref EarTests, ref EarExactOrients);
            }
        }
    }
}
