// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Traced open winding: the projected boundary segments, local frames, crossing grid and side cache
namespace g3
{
    public partial class ExactMeshBoolean
    {
        /// <summary>
        /// T5: the boundary segments of an open mesh seen from one of its far points R, for the candidates of the pierce
        /// test (design note 4.2): a segment that meets the hull of some triangles and R lies on rays from R through the hull
        /// of the triangles, so its central projection from R meets the projection of their corners' hull. The projection
        /// is onto the plane x_k = const for the axis k along which R is farthest from the box of all meshes (every point
        /// of the box then has x_k - R_k of one sign and far from 0, so the projection maps segments to segments and
        /// hulls to hulls): (x_i - R_i, x_j - R_j) / (x_k - R_k). Each point is a double within e_x = 2.3e-16 max_k |x_k| per
        /// coordinate of the exact one (R's too); a quotient n / d with n, d computed within dn = e_x + e_R + u |n|,
        /// dd = e_x + e_R + u |d| is within (dn + |n / d| dd) / (|d| - dd) + u |n / d| of the exact one, and the projected
        /// boxes are widened by 1.01 times that. A segment's box and the query's box then contain the exact projections,
        /// so a segment whose box misses the query's cannot meet the hull. Where |d| &lt;= 2 dd, it invalidates the
        /// projection (never in practice: R is 4000 extents away), and then every segment is a candidate
        /// </summary>
        internal sealed class SegmentProjection
        {
            const double u = 1.1102230246251565e-16;
            readonly int i, j, k;
            readonly int sk;                // the sign of x_k - R_k at the first segment end; every point must have it
            readonly Vector3d r;
            readonly double er;
            public readonly bool Valid = true;
            // the cells: a uniform grid over the projected boxes, each cell the segments (indices s) whose box meets it
            readonly double x0, y0, cw, ch;
            readonly int nx, ny;
            readonly int[] start, items;
            readonly double[] box;          // per segment its projected box (min x, y, max x, y), widened by the errors
            public readonly int Count;
            static readonly int[] None = new int[0];
            /// <summary> the axis k of the projection (tests) </summary>
            public int Axis { get { return k; } }

            public static double[] L1(Vector3d[] g)
            {
                // (|g[k]|_1, and their maximum last)
                var gl = new double[g.Length + 1];
                for (int q = 0; q < g.Length; ++q) {
                    gl[q] = l1(g[q]);
                    gl[g.Length] = MathUtil.MaxExact(gl[g.Length], gl[q]);
                }
                return gl;
            }

            public SegmentProjection(Vector3d[] g, Vector3d r)
            {
                this.r = r;
                er = 2.3e-16 * max_abs(r);
                k = Math.Abs(r.x) >= Math.Abs(r.y) && Math.Abs(r.x) >= Math.Abs(r.z) ? 0 : Math.Abs(r.y) >= Math.Abs(r.z) ? 1 : 2;
                i = (k + 1) % 3; j = (k + 2) % 3;
                Count = g.Length / 2;
                // (#719: sign, not Math.Sign, which throws on the NaN of an infinite grid double; the projection is then
                // invalid, every segment a candidate)
                sk = Count > 0 ? sign(g[0][k] - r[k]) : 0;
                box = new double[4 * Count];
                double bx0 = double.PositiveInfinity, by0 = double.PositiveInfinity, bx1 = double.NegativeInfinity, by1 = double.NegativeInfinity;
                for (int s = 0; s < Count && Valid; ++s) {
                    double ax, ay, ae, bxx, byy, be;
                    bool va = Project(g[2 * s], out ax, out ay, out ae), vb = Project(g[2 * s + 1], out bxx, out byy, out be);
                    Valid = va && vb;
                    box[4 * s] = MathUtil.MinExact(ax - ae, bxx - be);
                    box[4 * s + 1] = MathUtil.MinExact(ay - ae, byy - be);
                    box[4 * s + 2] = MathUtil.MaxExact(ax + ae, bxx + be);
                    box[4 * s + 3] = MathUtil.MaxExact(ay + ae, byy + be);
                    bx0 = MathUtil.MinExact(bx0, box[4 * s]); by0 = MathUtil.MinExact(by0, box[4 * s + 1]);
                    bx1 = MathUtil.MaxExact(bx1, box[4 * s + 2]); by1 = MathUtil.MaxExact(by1, box[4 * s + 3]);
                }
                if (Valid == false || Count == 0) {
                    Valid = false;
                    return;
                }
                int side = Math.Max(1, (int)Math.Sqrt(Count / 2.0));
                nx = ny = side;
                x0 = bx0; y0 = by0;
                cw = MathUtil.MaxExact((bx1 - bx0) / nx, 1e-300);
                ch = MathUtil.MaxExact((by1 - by0) / ny, 1e-300);
                var counts = new int[nx * ny + 1];
                for (int pass = 0; pass < 2; ++pass) {
                    if (pass == 1) {
                        start = new int[nx * ny + 1];
                        for (int c = 0; c < nx * ny; ++c)
                            start[c + 1] = start[c] + counts[c];
                        items = new int[start[nx * ny]];
                        Array.Clear(counts, 0, counts.Length);
                    }
                    for (int s = 0; s < Count; ++s) {
                        int cx0, cy0, cx1, cy1;
                        Cells(box[4 * s], box[4 * s + 1], box[4 * s + 2], box[4 * s + 3], out cx0, out cy0, out cx1, out cy1);
                        for (int cy = cy0; cy <= cy1; ++cy)
                            for (int cx = cx0; cx <= cx1; ++cx) {
                                int c = cy * nx + cx;
                                if (pass == 1)
                                    items[start[c] + counts[c]] = 2 * s;
                                counts[c]++;
                            }
                    }
                }
            }

            void Cells(double ax, double ay, double bx, double by, out int cx0, out int cy0, out int cx1, out int cy1)
            {
                cx0 = clamp((ax - x0) / cw, nx); cx1 = clamp((bx - x0) / cw, nx);
                cy0 = clamp((ay - y0) / ch, ny); cy1 = clamp((by - y0) / ch, ny);
            }
            // (a cell index; the cells only sort the boxes, so rounding here costs no soundness: every box is in every
            // cell its clamped range covers, and a query visits the cells of its own clamped range, with the exact box test)
            // (Math.Sign without its exception for NaN, which gives 0)
            static int sign(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }
            static int clamp(double t, int n)
            {
                if (double.IsNaN(t) || t < 0) return 0;
                return t >= n - 1 ? n - 1 : (int)t;
            }

            // the projection of x with its error bound (false where x_k - R_k is not certainly away from 0)
            public bool Project(Vector3d x, out double px, out double py, out double pe)
            {
                double ex = 2.3e-16 * max_abs(x);
                double d = x[k] - r[k], ni = x[i] - r[i], nj = x[j] - r[j];
                double dd = ex + er + u * Math.Abs(d);
                px = ni / d; py = nj / d;
                double di = ex + er + u * Math.Abs(ni), dj = ex + er + u * Math.Abs(nj);
                double ad = Math.Abs(d) - dd;
                // (all points on one side of the plane x_k = R_k: else the projection does not map hulls to hulls)
                if (sign(d) != sk) {
                    pe = double.NaN;
                    return false;
                }
                pe = 1.01 * MathUtil.MaxExact((di + Math.Abs(px) * dd) / ad + u * Math.Abs(px), (dj + Math.Abs(py) * dd) / ad + u * Math.Abs(py)) + 1e-300;
                return Math.Abs(d) > 2 * dd && double.IsNaN(pe + px + py) == false && double.IsInfinity(pe + px + py) == false;
            }

            /// <summary> the segments (indices s, ascending) whose projected box meets that of the points v; null: all </summary>
            public int[] Query(Vector3d[] v) { return Query(v, v.Length); }
            // (the first count points of v: lever 4, the caller's array without a copy)
            public int[] Query(Vector3d[] v, int count)
            {
                if (Valid == false)
                    return null;
                double ax = double.PositiveInfinity, ay = double.PositiveInfinity, bx = double.NegativeInfinity, by = double.NegativeInfinity;
                for (int k = 0; k < count; ++k) {
                    double px, py, pe;
                    if (Project(v[k], out px, out py, out pe) == false)
                        return null;
                    ax = MathUtil.MinExact(ax, px - pe); ay = MathUtil.MinExact(ay, py - pe);
                    bx = MathUtil.MaxExact(bx, px + pe); by = MathUtil.MaxExact(by, py + pe);
                }
                int cx0, cy0, cx1, cy1;
                Cells(ax, ay, bx, by, out cx0, out cy0, out cx1, out cy1);
                List<int> found = null;
                for (int cy = cy0; cy <= cy1; ++cy)
                    for (int cx = cx0; cx <= cx1; ++cx) {
                        int c = cy * nx + cx;
                        for (int q = start[c]; q < start[c + 1]; ++q) {
                            int t = items[q] / 2;
                            if (box[4 * t] <= bx && box[4 * t + 2] >= ax && box[4 * t + 1] <= by && box[4 * t + 3] >= ay)
                                (found ?? (found = new List<int>())).Add(items[q]);
                        }
                    }
                if (found == null)
                    return None;
                found.Sort();
                var result = new List<int>(found.Count);
                for (int q = 0; q < found.Count; ++q)
                    if (q == 0 || found[q] != found[q - 1])
                        result.Add(found[q]);
                return result.ToArray();
            }
        }

        /// <summary>
        /// The segments g[s], g[s + 1] (s even) not wholly outside a supporting plane of the hull of v (the tetrahedron
        /// v[0..3], or for a cross step of T5 the hull of two input triangles and the far point), as the indices s: a
        /// segment with both ends strictly outside one such plane cannot meet the hull, nor a triangle in it. A plane
        /// through three points of v supports the hull where every other point is certified on one side of it (as the
        /// fourth vertex's guard below); for four points those are the tetrahedron's faces, in the former order.
        /// Every point is a double within e_x = 2.3e-16 max_k |x_k| per coordinate of the exact one (the exact value
        /// rounded once). A face a, b, c's test is certified against the exact points (u = 2^-53):
        /// - the rows d1 = b - a, d2 = c - a are within ε1 = e_a + e_b + u max_k (|a_k| + |b_k|) (and ε2) per coordinate
        ///   of the exact rows; m1 = max_k |d1_k|, M1 = m1 + ε1 bound the computed and the exact one;
        /// - a component of n = d1 x d2 is within dn = 2 (ε1 M2 + M1 ε2) + 7 u m1 m2 of the exact normal's: two products,
        ///   each within ε1 M2 + M1 ε2 of the exact one, and the roundings of the two products and the subtraction;
        /// - so for a point x, n . x - n . a is within err(x) = (|x|_1 + |a|_1) (dn + 7e-16 |n|_1) of N . (X - A): the
        ///   normal's error against |x - a|_1, the points' error on |N|_1 &lt;= |n|_1 + 3 dn (e_x + e_a &lt;=
        ///   2.3e-16 (|x|_1 + |a|_1)), and the roundings of the two dot products and their difference (at most 4.5e-16
        ///   |n|_1 (|x|_1 + |a|_1)); dn's own share of the points' term is in the factor 1.01.
        /// A point is outside a face if n . x - n . a exceeds 1.01 err(x) plus the margin 1e-9 S |n|_1 kept from before (S
        /// the largest |x|_1 of all points). This does not shrink with |n| for a sliver face (an angle below about 1e-10),
        /// where the margin alone left out segments that pierce (review of #633). A face whose fourth vertex is on its
        /// plane within the same bound is not used: its normal's orientation is not certain.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] pierce_prefilter(Vector3d[] v, Vector3d[] g)
        {
            return pierce_prefilter(v, g, SegmentProjection.L1(g), null);
        }

        // the same on the segments `subset` only (ascending, null: all), with gl[k] = |g[k]|_1 (and S still over all of g,
        // so that the margin, and the list, are those of the whole set)
        [MethodImpl(JitHints.Optimize)]
        internal static int[] pierce_prefilter(Vector3d[] v, Vector3d[] g, double[] gl, int[] subset)
        {
            const double u = 1.1102230246251565e-16;
            if (subset != null && subset.Length == 0)
                return subset;
            double size = gl[gl.Length - 1];
            foreach (Vector3d x in v)
                size = MathUtil.MaxExact(size, l1(x));
            // (the tetrahedron's faces in their former order, so that n = 4 gives the same planes bit for bit; else every
            // triple, each a supporting plane where all other points are certified on one side of it)
            var faces = new List<int[]>();
            if (v.Length == 4)
                faces.AddRange(new[] { new[] { 0, 1, 2 }, new[] { 0, 1, 3 }, new[] { 1, 2, 3 }, new[] { 2, 0, 3 } });
            else
                for (int i = 0; i < v.Length; ++i)
                    for (int j = i + 1; j < v.Length; ++j)
                        for (int k = j + 1; k < v.Length; ++k)
                            faces.Add(new[] { i, j, k });
            int nf = faces.Count;
            var normal = new Vector3d[nf];
            var offset = new double[nf];
            var slope = new double[nf];      // err(x) = slope (|x|_1 + |a|_1)
            var al = new double[nf];
            var margin = new double[nf];
            var usable = new bool[nf];
            for (int k = 0; k < nf; ++k) {
                int[] f = faces[k];
                Vector3d a = v[f[0]], b = v[f[1]], c = v[f[2]];
                Vector3d d1 = b - a, d2 = c - a;
                Vector3d n = d1.Cross(d2);
                double ea = 2.3e-16 * max_abs(a), eb = 2.3e-16 * max_abs(b), ec = 2.3e-16 * max_abs(c);
                double e1 = ea + eb + u * max_sum(a, b), e2 = ea + ec + u * max_sum(a, c);
                double m1 = max_abs(d1), m2 = max_abs(d2);
                double dn = 2 * (e1 * (m2 + e2) + (m1 + e1) * e2) + 7 * u * m1 * m2;
                double n1 = l1(n);
                slope[k] = 1.01 * (dn + 7e-16 * n1);
                al[k] = l1(a);
                margin[k] = 1e-9 * size * n1 + 1e-300;
                // (another point on the face's plane within the bound, or points on both sides: the plane does not support
                // the hull, or its normal's orientation is not certain)
                usable[k] = slope[k] < double.MaxValue && margin[k] < double.MaxValue;
                int sign = 0;
                for (int o = 0; o < v.Length && usable[k]; ++o) {
                    if (o == f[0] || o == f[1] || o == f[2])
                        continue;
                    double side = n.Dot(v[o]) - n.Dot(a);
                    int so = side > 0 ? 1 : -1;
                    usable[k] = Math.Abs(side) > slope[k] * (l1(v[o]) + al[k]) + margin[k] && (sign == 0 || so == sign);
                    sign = so;
                }
                if (sign > 0)
                    n = -n;
                normal[k] = n;
                offset[k] = n.Dot(a);
            }
            var list = new List<int>();
            int count = subset == null ? g.Length / 2 : subset.Length;
            for (int si = 0; si < count; ++si) {
                int s = subset == null ? 2 * si : subset[si];
                bool outside = false;
                for (int k = 0; k < nf && outside == false; ++k)
                    outside = usable[k] && normal[k].Dot(g[s]) - offset[k] > slope[k] * (gl[s] + al[k]) + margin[k]
                        && normal[k].Dot(g[s + 1]) - offset[k] > slope[k] * (gl[s + 1] + al[k]) + margin[k];
                if (outside == false)
                    list.Add(s);
            }
            return list.ToArray();
        }

        static double l1(Vector3d x) { return Math.Abs(x.x) + Math.Abs(x.y) + Math.Abs(x.z); }
        static double max_abs(Vector3d x) { return MathUtil.MaxExact(Math.Abs(x.x), MathUtil.MaxExact(Math.Abs(x.y), Math.Abs(x.z))); }
        static double max_sum(Vector3d x, Vector3d y) { return MathUtil.MaxExact(Math.Abs(x.x) + Math.Abs(y.x), MathUtil.MaxExact(Math.Abs(x.y) + Math.Abs(y.y), Math.Abs(x.z) + Math.Abs(y.z))); }

        /// <summary>
        /// L2: coordinates relative to an origin (an input triangle's first corner, an integer grid point), as doubles: each
        /// the exact difference rounded once (relative error at most 2^-53, or NaN below TinyCoordinate, grid_coord). The
        /// filters of orient3d are translation-invariant in exact arithmetic, so they decide on these the same signs as
        /// on the grid coordinates, but the pieces of a dense region, far smaller than the model, keep their relative
        /// precision. Cached per point id, far point and boundary segment end.
        /// </summary>
        internal sealed class LocalFrame
        {
            readonly ExactMeshBoolean b;
            BigInteger ox, oy, oz;
            bool hasOriginBig;
            readonly int originFixedRef;
            readonly Dictionary<int, Vector3d> corners = new Dictionary<int, Vector3d>();
            readonly Dictionary<long, Vector3d> others = new Dictionary<long, Vector3d>(EdgeKeyComparer.Instance);
            readonly Dictionary<long, bool> inPlane = new Dictionary<long, bool>(EdgeKeyComparer.Instance);
            readonly ExactMeshArrangement.InputTriangle triangle;

            readonly Vector3d od;           // the origin as doubles
            public Vector3d Origin { get { return od; } }
            readonly bool odIsExact;        // od is the origin exactly (lever 4: Corner's fast path)
            readonly double odError;        // their absolute error (0 where they are exact)

            public LocalFrame(ExactMeshBoolean b, ExactMeshArrangement.InputTriangle triangle)
            {
                this.b = b;
                this.triangle = triangle;
                int r = b.arr.ExactRef(triangle.Corners[0]);
                if (r > 0) {
                    ref FixedPoint3 fo = ref b.arr.FixedPoint(r);
                    // (an input point: an integer grid point)
                    if (fo.WIsOne == false)
                        throw new InvalidOperationException("ExactMeshBoolean: the origin of a local frame is not a grid point");
                    originFixedRef = r;
                    if (fo.IsDouble) {
                        od = fo.D;
                        odIsExact = true;
                    } else {
                        ExactPoint3 o = b.arr.Exact(triangle.Corners[0]);
                        ox = o.X; oy = o.Y; oz = o.Z;
                        hasOriginBig = true;
                        od = new Vector3d(ExactPoint3.ToDoubleNearest(ox), ExactPoint3.ToDoubleNearest(oy), ExactPoint3.ToDoubleNearest(oz));
                        odIsExact = false;
                    }
                } else {
                    originFixedRef = 0;
                    ExactPoint3 o = b.arr.Exact(triangle.Corners[0]);
                    // (an input point: an integer grid point)
                    if (o.W.IsOne == false)
                        throw new InvalidOperationException("ExactMeshBoolean: the origin of a local frame is not a grid point");
                    ox = o.X; oy = o.Y; oz = o.Z;
                    hasOriginBig = true;
                    od = new Vector3d(ExactPoint3.ToDoubleNearest(ox), ExactPoint3.ToDoubleNearest(oy), ExactPoint3.ToDoubleNearest(oz));
                    Vector3d oe;
                    odIsExact = FixedPoint3.DoubleOf(o, out oe) && oe.x == od.x && oe.y == od.y && oe.z == od.z;
                }
                odError = 0;
                for (int k = 0; k < 3; ++k)
                    odError = MathUtil.MaxExact(odError, 2.3e-16 * Math.Abs(od[k]));
            }

            /// <summary>
            /// a point given by local doubles with an absolute error bound per coordinate, in grid coordinates (+ the origin),
            /// and the bound of the result's error per coordinate: that one, the origin's rounding (charged as relative 2^-52; ExactPoint3.ToDoubleNearest
            /// rounds to nearest, at most 2^-53) and the addition's
            /// (2^-53 of the magnitudes)
            /// </summary>
            public Vector3d ToGrid(Vector3d l, double error, out double gridError)
            {
                Vector3d g = l + od;
                double m = 0;
                for (int k = 0; k < 3; ++k)
                    m = MathUtil.MaxExact(m, Math.Abs(l[k]) + Math.Abs(od[k]));
                gridError = (error + odError) * (1 + 1e-15) + 1.2e-16 * m;
                return g;
            }

            /// <summary> the error bound per coordinate of a point given by Point (each the exact value rounded once) </summary>
            public static double PointError(Vector3d l)
            {
                return 2.3e-16 * MathUtil.MaxExact(Math.Abs(l.x), MathUtil.MaxExact(Math.Abs(l.y), Math.Abs(l.z)));
            }

            public Vector3d Point(ExactPoint3 p)
            {
                if (hasOriginBig == false) {
                    ExactPoint3 o = b.arr.Exact(triangle.Corners[0]);
                    ox = o.X; oy = o.Y; oz = o.Z;
                    hasOriginBig = true;
                }
                return new Vector3d(grid_coord(p.X - ox * p.W, p.W), grid_coord(p.Y - oy * p.W, p.W), grid_coord(p.Z - oz * p.W, p.W));
            }

            public Vector3d Corner(int id)
            {
                Vector3d v;
                if (corners.TryGetValue(id, out v) == false)
                    corners[id] = v = corner_point(id);
                return v;
            }

            // Point(Exact(id)), without the exact point where the point and the origin are integers with double
            // coordinates and each difference is a double (lever 4), or on stack limbs via FixedArith.LocalCoord
            // where both are fixed-width points (#1047, bit-identical to Point(Exact(id)) without BigInteger allocations)
            [MethodImpl(JitHints.Optimize)]
            internal Vector3d corner_point(int id)
            {
                int r = b.arr.ExactRef(id);
                if (r > 0) {
                    ref FixedPoint3 fp = ref b.arr.FixedPoint(r);
                    if (odIsExact && fp.IsDouble) {
                        double x, y, z;
                        if (exact_difference(fp.D.x, od.x, out x) && exact_difference(fp.D.y, od.y, out y) && exact_difference(fp.D.z, od.z, out z))
                            return new Vector3d(grid_coord_of(x), grid_coord_of(y), grid_coord_of(z));
                    }
                    if (originFixedRef > 0) {
                        double x, y, z;
                        FixedArith.LocalCoord(ref fp, ref b.arr.FixedPoint(originFixedRef), out x, out y, out z);
                        return new Vector3d(grid_coord_of(x), grid_coord_of(y), grid_coord_of(z));
                    }
                } else {
                    Vector3d d;
                    if (odIsExact && b.arr.TryExactDouble(id, out d)) {
                        double x, y, z;
                        if (exact_difference(d.x, od.x, out x) && exact_difference(d.y, od.y, out y) && exact_difference(d.z, od.z, out z))
                            return new Vector3d(grid_coord_of(x), grid_coord_of(y), grid_coord_of(z));
                    }
                }
                return Point(b.arr.Exact(id));
            }

            // a - b, true iff the double is the exact difference (TwoSum's error term is 0; a, b finite)
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool exact_difference(double a, double b, out double s)
            {
                s = a - b;
                double bv = a - s, av = s + bv;
                return double.IsInfinity(s) == false && (a - av) + (bv - b) == 0;
            }

            // grid_coord of an exact double: NaN for a nonzero value below TinyCoordinate
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static double grid_coord_of(double r)
            {
                return (r != 0 && !(Math.Abs(r) >= TinyCoordinate)) ? double.NaN : r;
            }

            // the far point f of mesh m (key 2 m + 1 + 4 f... as a long), the end k of a boundary segment of mesh m
            public Vector3d Far(int m, int f)
            {
                long key = ((long)m << 40) | ((long)1 << 39) | (uint)f;
                Vector3d v;
                if (others.TryGetValue(key, out v) == false)
                    others[key] = v = Point(b.antipodalFar[m].R[f]);
                return v;
            }

            /// <summary>
            /// both ends of boundary segment t of mesh m (ends t, t + 1) in the plane of the frame's triangle (or of tri), exactly: then
            /// orient3d of them with any two points of the triangle is 0 (all four in one plane), without arithmetic on
            /// those points. Cached
            /// </summary>
            public bool InPlane(int m, int t)
            {
                return InPlane(m, t, triangle, inPlane);
            }
            // (T5: a frame shared by several input triangles, for the plane of one of them, ti)
            readonly Dictionary<int, Dictionary<long, bool>> inPlaneOf = new Dictionary<int, Dictionary<long, bool>>();
            public bool InPlane(int m, int t, ExactMeshArrangement.InputTriangle tri, int ti)
            {
                Dictionary<long, bool> cache;
                if (inPlaneOf.TryGetValue(ti, out cache) == false)
                    inPlaneOf[ti] = cache = new Dictionary<long, bool>(EdgeKeyComparer.Instance);
                return InPlane(m, t, tri, cache);
            }
            bool InPlane(int m, int t, ExactMeshArrangement.InputTriangle tri, Dictionary<long, bool> cache)
            {
                long key = ((long)m << 40) | (uint)t;
                bool v;
                if (cache.TryGetValue(key, out v) == false) {
                    ExactPoint3[] e = b.antipodalExact[m];
                    var P = tri.P;
                    v = (P.A * e[t].X + P.B * e[t].Y + P.C * e[t].Z - P.D * e[t].W).IsZero
                        && (P.A * e[t + 1].X + P.B * e[t + 1].Y + P.C * e[t + 1].Z - P.D * e[t + 1].W).IsZero;
                    cache[key] = v;
                }
                return v;
            }

            public Vector3d BoundaryEnd(int m, int k)
            {
                long key = ((long)m << 40) | (uint)k;
                Vector3d v;
                if (others.TryGetValue(key, out v) == false)
                    others[key] = v = Point(b.antipodalExact[m][k]);
                return v;
            }
        }

        /// <summary>
        /// L2: the triangles of mesh m that a segment between two points of input triangle t can cross. A triangle crossed
        /// there meets t along a segment through the crossing point, so it is one of t's Partners (the triangles that met
        /// t along a segment in the arrangement; not the triangles named by t's Segments, which keep one of several equal
        /// segments), and the crossing point lies in its box and t's. The candidates are t's partners of mesh m, in a
        /// uniform grid of their boxes clipped to t's box, in the projection that drops t's axis; a query returns those
        /// whose clipped boxes meet the segment's box (widened by the rounding of its ends), each once.
        /// </summary>
        internal sealed class CrossingGrid
        {
            readonly int i, j;
            readonly double x0, y0, cw, ch;
            readonly int nx, ny;
            readonly List<int>[] cells;
            readonly int[] tri;
            readonly double[] box;      // per candidate: min i, min j, max i, max j
            readonly int[] stamp;
            int query;
            // #2409 B1: per candidate k, fp[6k..6k+5] = (x, y of the two footprint centres, half-extents rx, ry): the 2D segment
            // U ∩ plane(t) lies within the segment of the centres padded by (rx, ry); fp[6k] is NaN where there is no footprint
            // (corners on or near the plane, near-parallel or coplanar U: the clipped box alone decides); pl[4k..4k+3] = U.PlaneApprox
            // (the plane guard of footprint_dropped). Null with CrossingFootprint off
            readonly double[] fp, pl;
            // (scratch of build_footprint, one candidate at a time)
            readonly Vector3d[] scratchC = new Vector3d[3];
            readonly double[] scratchCe = new double[3], scratchG = new double[3], scratchGe = new double[3];
            readonly int[] scratchSg = new int[3];

            public CrossingGrid(ExactMeshBoolean b, ExactMeshArrangement.InputTriangle t, int m)
            {
                ExactMeshArrangement arr = b.arr;
                i = (t.Axis + 1) % 3; j = (t.Axis + 2) % 3;
                // (grid coordinates: the corners' approximations widened by their error bounds contain the exact corners)
                double[] tb = corner_box(arr, t);
                // (in a fixed order: the partners are found in parallel, sorted here)
                var partners = new List<int>(t.Partners);
                partners.Sort();
                var ids = new List<int>();
                var boxes = new List<double>();
                int last = -1;
                foreach (int u in partners) {
                    if (u == last)
                        continue;
                    last = u;
                    var U = arr.Triangles[u];
                    if (U.Degenerate || U.Mesh != m)
                        continue;
                    double[] ub = corner_box(arr, U);
                    ids.Add(u);
                    boxes.Add(MathUtil.MaxExact(ub[i], tb[i])); boxes.Add(MathUtil.MaxExact(ub[j], tb[j]));
                    boxes.Add(MathUtil.MinExact(ub[i + 3], tb[i + 3])); boxes.Add(MathUtil.MinExact(ub[j + 3], tb[j + 3]));
                }
                tri = ids.ToArray();
                box = boxes.ToArray();
                stamp = new int[tri.Length];
                if (b.CrossingFootprint && b.DisableFilters == false) {
                    fp = new double[6 * tri.Length];
                    pl = new double[4 * tri.Length];
                    for (int k = 0; k < tri.Length; ++k)
                        build_footprint(arr, t, arr.Triangles[tri[k]], fp, 6 * k, pl, 4 * k);
                }
                int n = tri.Length;
                int side = Math.Max(1, (int)Math.Sqrt(n));
                nx = ny = side;
                x0 = tb[i]; y0 = tb[j];
                cw = (tb[i + 3] - tb[i]) / nx; ch = (tb[j + 3] - tb[j]) / ny;
                if (!(cw > 0) || !(ch > 0) || n == 0) {
                    nx = ny = 1;
                    cw = ch = double.PositiveInfinity;
                }
                cells = new List<int>[nx * ny];
                for (int k = 0; k < n; ++k)
                    for (int cx = cell(box[4 * k], x0, cw, nx); cx <= cell(box[4 * k + 2], x0, cw, nx); ++cx)
                        for (int cy = cell(box[4 * k + 1], y0, ch, ny); cy <= cell(box[4 * k + 3], y0, ch, ny); ++cy)
                            (cells[cx * ny + cy] ?? (cells[cx * ny + cy] = new List<int>())).Add(k);
            }

            // the box of a triangle's corners in grid coordinates (min x, y, z, max x, y, z), widened by their error bounds
            static double[] corner_box(ExactMeshArrangement arr, ExactMeshArrangement.InputTriangle t)
            {
                var r = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
                for (int k = 0; k < 3; ++k) {
                    Vector3d a = arr.Approx(t.Corners[k]);
                    double e = arr.ApproxError(t.Corners[k]) * (1 + 1e-15);
                    for (int q = 0; q < 3; ++q) {
                        r[q] = MathUtil.MinExact(r[q], a[q] - e);
                        r[q + 3] = MathUtil.MaxExact(r[q + 3], a[q] + e);
                    }
                }
                return r;
            }

            internal static int cell(double v, double v0, double w, int count)
            {
                if (double.IsInfinity(w))
                    return 0;
                double c = Math.Floor((v - v0) / w);
                return !(c >= 0) ? 0 : c >= count ? count - 1 : (int)c;      // (NaN: 0 on every runtime, #804)
            }

            // the exact-bound distance of corner c of U to plane(t) (sign of A x + B y + C z - D, as plane_side_abs): the computed
            // value g, and eps with |exact - g| <= eps for the exact corner within e of c per coordinate
            static double plane_dist(double[] pa, Vector3d c, double e, out double eps)
            {
                double a = pa[0] * c.x, b = pa[1] * c.y, cc = pa[2] * c.z, d = pa[3];
                double mag = Math.Abs(a) + Math.Abs(b) + Math.Abs(cc) + Math.Abs(d);
                // (as plane_side_abs: below this magnitude 1e-14 mag does not bound the roundings; no footprint)
                eps = (mag < 1e-290) ? double.PositiveInfinity : 1e-14 * mag + (Math.Abs(pa[0]) + Math.Abs(pa[1]) + Math.Abs(pa[2])) * e * (1 + 1e-12);
                return a + b + cc - d;
            }

            // one end of the footprint: on the edge a-b (a the corner alone on its side of plane(t), |g| the distances), where the
            // parameter s = |ga| / (|ga| + |gb|) of the exact point lies in [lo, hi] from the distances' error bounds; the centre and
            // half-extents in the projection (i, j) of a box that holds every point (1 - s) a + s b with the exact corners within
            // ea, eb of the approximations
            internal void foot_end(Vector3d ca, Vector3d cb, double ga, double gb, double ea, double eb, double ua, double ub, out double cx, out double cy, out double rx, out double ry)
            {
                double alo = ga - ea, ahi = ga + ea, blo = gb - eb, bhi = gb + eb;
                double lo = alo / (alo + bhi), hi = ahi / (ahi + blo);
                lo = MathUtil.MaxExact(0.0, lo * (1 - 1e-12)); hi = MathUtil.MinExact(1.0, hi * (1 + 1e-12));
                double e = MathUtil.MaxExact(ua, ub);
                double x0 = ca[i] + lo * (cb[i] - ca[i]), x1 = ca[i] + hi * (cb[i] - ca[i]);
                double y0 = ca[j] + lo * (cb[j] - ca[j]), y1 = ca[j] + hi * (cb[j] - ca[j]);
                double mx = 1e-14 * (Math.Abs(ca[i]) + Math.Abs(cb[i])), my = 1e-14 * (Math.Abs(ca[j]) + Math.Abs(cb[j]));
                cx = (x0 + x1) / 2; cy = (y0 + y1) / 2;
                rx = Math.Abs(x1 - x0) / 2 + e + mx; ry = Math.Abs(y1 - y0) / 2 + e + my;
            }

            // #2409 B1: the footprint of U in plane(t), where the signs of its corners' distances to plane(t) are certain (more than
            // twice their error bound) and not all alike: the segment between the points of the two edges at the corner alone on
            // its side. Otherwise fp[o] = NaN: no footprint
            void build_footprint(ExactMeshArrangement arr, ExactMeshArrangement.InputTriangle t, ExactMeshArrangement.InputTriangle U, double[] f, int o, double[] pls, int po)
            {
                f[o] = double.NaN;
                double[] ua = U.PlaneApprox;
                for (int q = 0; q < 4; ++q)
                    pls[po + q] = ua[q];
                double[] pt = t.PlaneApprox;
                Vector3d[] c = scratchC;
                double[] ce = scratchCe, g = scratchG, ge = scratchGe;
                int[] sg = scratchSg;
                for (int k = 0; k < 3; ++k) {
                    c[k] = arr.Approx(U.Corners[k]);
                    ce[k] = arr.ApproxError(U.Corners[k]) * (1 + 1e-15);
                    g[k] = plane_dist(pt, c[k], ce[k], out ge[k]);
                    if (!(Math.Abs(g[k]) > 2 * ge[k]) || !(Math.Abs(g[k]) < double.MaxValue) || !(ge[k] < double.MaxValue))
                        return;
                    sg[k] = g[k] > 0 ? 1 : -1;
                }
                int a;
                if (sg[0] == sg[1] && sg[1] == sg[2])
                    return;
                a = sg[1] == sg[2] ? 0 : sg[0] == sg[2] ? 1 : 2;
                int b1 = (a + 1) % 3, b2 = (a + 2) % 3;
                double ax1, ay1, rx1, ry1, ax2, ay2, rx2, ry2;
                foot_end(c[a], c[b1], Math.Abs(g[a]), Math.Abs(g[b1]), ge[a], ge[b1], ce[a], ce[b1], out ax1, out ay1, out rx1, out ry1);
                foot_end(c[a], c[b2], Math.Abs(g[a]), Math.Abs(g[b2]), ge[a], ge[b2], ce[a], ce[b2], out ax2, out ay2, out rx2, out ry2);
                double rx = MathUtil.MaxExact(rx1, rx2), ry = MathUtil.MaxExact(ry1, ry2);
                if (!(Math.Abs(ax1) < double.MaxValue && Math.Abs(ay1) < double.MaxValue && Math.Abs(ax2) < double.MaxValue && Math.Abs(ay2) < double.MaxValue
                    && rx < double.MaxValue && ry < double.MaxValue))
                    return;
                f[o] = ax1; f[o + 1] = ay1; f[o + 2] = ax2; f[o + 3] = ay2; f[o + 4] = rx; f[o + 5] = ry;
            }

            // true where the footprint of candidate k provably misses the query box [ax, bx] x [ay, by]: the segment of the centres,
            // padded by (rx, ry), against the box (the separating axes of the box and of the segment's line, with a margin for
            // the roundings); false (keep) where the footprint is missing or a value is not finite
            internal bool footprint_misses(int k, double ax, double ay, double bx, double by)
            {
                int o = 6 * k;
                double c1x = fp[o], c1y = fp[o + 1], c2x = fp[o + 2], c2y = fp[o + 3], rx = fp[o + 4], ry = fp[o + 5];
                if (c1x != c1x)
                    return false;
                if (MathUtil.MinExact(c1x, c2x) - rx > bx || MathUtil.MaxExact(c1x, c2x) + rx < ax
                    || MathUtil.MinExact(c1y, c2y) - ry > by || MathUtil.MaxExact(c1y, c2y) + ry < ay)
                    return true;
                double dx = c2x - c1x, dy = c2y - c1y;
                double mx = (ax + bx) / 2, my = (ay + by) / 2, hx = (bx - ax) / 2, hy = (by - ay) / 2;
                double cr = dx * (my - c1y) - dy * (mx - c1x);
                double reach = (hx + rx) * Math.Abs(dy) + (hy + ry) * Math.Abs(dx);
                double s = Math.Abs(mx) + Math.Abs(my) + Math.Abs(c1x) + Math.Abs(c1y) + Math.Abs(c2x) + Math.Abs(c2y) + hx + hy + rx + ry;
                double tol = 1e-12 * (Math.Abs(dx) + Math.Abs(dy)) * s;
                return Math.Abs(cr) > reach + tol;
            }

            // #2409 B1: arms the footprint filter for the next Query (p and q within ep and eq of the exact centroids per
            // coordinate, for the plane guard): the grid belongs to one thread's cluster, and Query disarms it
            public void ArmFootprint(double ep, double eq)
            {
                armed = fp != null;
                armedEp = ep; armedEq = eq;
            }
            bool armed;
            double armedEp, armedEq;
            // the candidates of the last armed Query that the footprint dropped and that it passed (the box test passed both)
            public int LastDropped, LastPassed;

            // f(triangle) for each candidate of the segment p-q (grid coordinates, each within error of the exact point); armed
            // (ArmFootprint): without the candidates whose footprint U ∩ plane(t) misses the query box, unless a centroid may lie
            // in U's plane (where visit counts a degenerate step without a crossing: the plane guard)
            public void Query<TV>(Vector3d p, Vector3d q, double error, ref TV f) where TV : struct, TriangleBoxTree.IIndexVisitor
            {
                bool useFp = armed;
                armed = false;
                LastDropped = LastPassed = 0;
                if (tri.Length == 0)
                    return;
                double pad = error * (1 + 1e-12) + 1e-15 * (Math.Abs(p[i]) + Math.Abs(p[j]) + Math.Abs(q[i]) + Math.Abs(q[j])) + 1e-300;
                double ax = MathUtil.MinExact(p[i], q[i]) - pad, ay = MathUtil.MinExact(p[j], q[j]) - pad, bx = MathUtil.MaxExact(p[i], q[i]) + pad, by = MathUtil.MaxExact(p[j], q[j]) + pad;
                useFp = useFp && Math.Abs(ax) < double.MaxValue && Math.Abs(ay) < double.MaxValue && Math.Abs(bx) < double.MaxValue && Math.Abs(by) < double.MaxValue;
                ++query;
                for (int cx = cell(ax, x0, cw, nx); cx <= cell(bx, x0, cw, nx); ++cx)
                    for (int cy = cell(ay, y0, ch, ny); cy <= cell(by, y0, ch, ny); ++cy) {
                        List<int> c = cells[cx * ny + cy];
                        if (c == null)
                            continue;
                        foreach (int k in c) {
                            if (stamp[k] == query || box[4 * k] > bx || box[4 * k + 2] < ax || box[4 * k + 1] > by || box[4 * k + 3] < ay)
                                continue;
                            stamp[k] = query;
                            if (useFp && footprint_misses(k, ax, ay, bx, by)
                                && plane_side_abs(pl, 4 * k, p, armedEp) != 2 && plane_side_abs(pl, 4 * k, q, armedEq) != 2) {
                                ++LastDropped;
                                continue;
                            }
                            ++LastPassed;
                            f.Visit(tri[k]);
                        }
                    }
            }
        }

        /// <summary>
        /// Compact open-addressed per-piece memo of exact plane sides (ui -&gt; -1 / 0 / +1) for trace_open_winding.
        /// Each occupied slot packs ((ulong)(uint)(side + 2) &lt;&lt; 32) | (uint)ui; 0 denotes an empty slot (side + 2 is 1..3).
        /// Starts at 16 slots (128 bytes, two L1 cache lines) and is pooled per cluster as BFS pieces retire.
        /// </summary>
        internal sealed class PieceSideCache
        {
            ulong[] entries = new ulong[16];
            int count;

            public int Capacity { get { return entries.Length; } }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static int hash(uint k, int mask)
            {
                unchecked {
                    uint h = k * 0x9E3779B1u;
                    return (int)(h ^ (h >> 16)) & mask;
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool TryGet(int ui, out int side, out int slot)
            {
                ulong[] e = entries;
                int mask = e.Length - 1;
                uint k = (uint)ui;
                int s = hash(k, mask);
                while (true) {
                    ulong v = e[s];
                    if (v == 0) {
                        side = 0;
                        slot = s;
                        return false;
                    }
                    if ((uint)v == k) {
                        side = (int)(v >> 32) - 2;
                        slot = s;
                        return true;
                    }
                    s = (s + 1) & mask;
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void PutAt(int ui, int side, int slot)
            {
                ulong[] e = entries;
                if (count + 1 > e.Length - (e.Length >> 2)) {
                    grow_and_insert(ui, side);
                    return;
                }
                e[slot] = ((ulong)(uint)(side + 2) << 32) | (uint)ui;
                count++;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Put(int ui, int side)
            {
                ulong[] e = entries;
                if (count + 1 > e.Length - (e.Length >> 2)) {
                    grow_and_insert(ui, side);
                    return;
                }
                int mask = e.Length - 1;
                uint k = (uint)ui;
                int s = hash(k, mask);
                while (e[s] != 0)
                    s = (s + 1) & mask;
                e[s] = ((ulong)(uint)(side + 2) << 32) | k;
                count++;
            }

            [MethodImpl(JitHints.Optimize)]
            void grow_and_insert(int ui, int side)
            {
                ulong[] old = entries;
                int newCap = old.Length * 2;
                ulong[] next = new ulong[newCap];
                int mask = newCap - 1;
                for (int i = 0; i < old.Length; ++i) {
                    ulong v = old[i];
                    if (v == 0)
                        continue;
                    int s = hash((uint)v, mask);
                    while (next[s] != 0)
                        s = (s + 1) & mask;
                    next[s] = v;
                }
                uint k = (uint)ui;
                int ins = hash(k, mask);
                while (next[ins] != 0)
                    ins = (ins + 1) & mask;
                next[ins] = ((ulong)(uint)(side + 2) << 32) | k;
                entries = next;
                count++;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Clear()
            {
                if (count > 0) {
                    Array.Clear(entries, 0, entries.Length);
                    count = 0;
                }
            }
        }

        // carried_crossings' test of one candidate triangle (lever 4: a struct, so that a call allocates no closure and no
        // delegates; the same tests in the same order as the lambda it replaces)
        struct CrossVisit : TriangleBoxTree.IIndexVisitor
        {
            public ExactMeshBoolean B;
            public ExactMeshArrangement.InputTriangle Sp, Sq;
            public int SrcP, SrcQ;
            public Func<int, int, int> InteriorSide;
            public bool Prefilter;          // the box tree's candidates (no crossing grid): the plane prefilter first
            public Vector3d Xp, Xq, Gp, Gq;
            public double Ap, Aq, Lp, Lq;
            public LocalFrame Frame;
            public Center Cp, Cq;
            public PieceSideCache CacheP, CacheQ;   // per-piece local_side memos (null until first filter miss)
            public Stack<PieceSideCache> MemoPool;  // cluster pool (null when MemoTracedSides is false)
            public int Crossings;
            public bool Degenerate;
            // (the box tree's queries: k indexes Tris, degenerate triangles are skipped, Found counts the others)
            public List<int> Tris;
            public long Found;

            [MethodImpl(JitHints.Optimize)]
            public void Visit(int k)
            {
                if (Tris == null) {
                    visit(k);
                    return;
                }
                if (B.arr.Triangles[Tris[k]].Degenerate)
                    return;
                ++Found;
                visit(Tris[k]);
            }

            [MethodImpl(JitHints.Optimize)]
            void visit(int ui)
            {
                if (Degenerate) return;
                if (SrcP != SrcQ && (ui == SrcP || ui == SrcQ)) {
                    // (T5: the pieces' own input triangles, met by a step between them where they are triangles of M. The
                    // centroid in U lies in its plane; the other's side of that plane is that of its triangle's interior.
                    // Where that is decided, the segment meets U's plane only at the end in U, an interior point of U:
                    // a crossing exactly where the displaced ends lie on different sides, as the general test finds it)
                    int a0 = ui == SrcP ? 0 : InteriorSide(ui, SrcP), b0 = ui == SrcQ ? 0 : InteriorSide(ui, SrcQ);
                    if (a0 != 2 && b0 != 2) {
                        // (an end in U's plane: the side its own piece's normal points to, as in the general test; both
                        // in the plane on different sides, a flap folded onto U with the opposite orientation (review of
                        // #675): degenerate)
                        // (lever 4: each sign only where own_triangle_crossing reads it, an end in U's plane; on stack limbs)
                        var U0 = B.arr.Triangles[ui];
                        int own = own_triangle_crossing(a0, b0,
                            a0 != 0 ? 0 : ExactLimbSigns.Dot(Sp.NX, Sp.NY, Sp.NZ, U0.NX, U0.NY, U0.NZ),
                            b0 != 0 ? 0 : ExactLimbSigns.Dot(Sq.NX, Sq.NY, Sq.NZ, U0.NX, U0.NY, U0.NZ));
                        if (own == 2)
                            Degenerate = true;
                        else
                            Crossings += own;
                        return;
                    }
                }
                if (Prefilter) {
                    // (T5: the box tree's candidates around the step's corners, most with both centroids strictly on one
                    // side of their plane: no crossing and no degenerate case, decided on the grid approximations with
                    // their absolute errors before the corners are converted into the frame)
                    double[] pa = B.arr.Triangles[ui].PlaneApprox;
                    int sa = plane_side_abs(pa, Xp, Ap);
                    if (sa != 2 && sa == plane_side_abs(pa, Xq, Aq))
                        return;
                }
                var U = B.arr.Triangles[ui];
                int c0 = U.Corners[0], c1 = U.Corners[1], c2 = U.Corners[2];
                Vector3d d0 = Frame.Corner(c0), d1 = Frame.Corner(c1), d2 = Frame.Corner(c2);
                double e0 = LocalFrame.PointError(d0), e1 = LocalFrame.PointError(d1), e2 = LocalFrame.PointError(d2);
                int a = B.local_side(U, ui, SrcP, InteriorSide, Cp, ref d0, ref d1, ref d2, ref Gp, e0, e1, e2, Lp, ref CacheP, MemoPool),
                    b = B.local_side(U, ui, SrcQ, InteriorSide, Cq, ref d0, ref d1, ref d2, ref Gq, e0, e1, e2, Lq, ref CacheQ, MemoPool);
                // (a centroid in the plane: the side its piece's front points to)
                int ae = a != 0 ? a : ExactLimbSigns.Dot(Sp.NX, Sp.NY, Sp.NZ, U.NX, U.NY, U.NZ);
                int be = b != 0 ? b : ExactLimbSigns.Dot(Sq.NX, Sq.NY, Sq.NZ, U.NX, U.NY, U.NZ);
                if (ae == 0 || be == 0) { Degenerate = true; return; }
                if (ae == be) return;
                // (both centroids in the plane, on different sides of it: where the displaced segment crosses it is not
                // determined here)
                if (a == 0 && b == 0) { Degenerate = true; return; }
                int o0 = B.DisableFilters ? 2 : orient3d_filtered_err(ref Gp, ref Gq, ref d0, ref d1, Lp, Lq, e0, e1);
                int o1 = B.DisableFilters ? 2 : orient3d_filtered_err(ref Gp, ref Gq, ref d1, ref d2, Lp, Lq, e1, e2);
                int o2 = B.DisableFilters ? 2 : orient3d_filtered_err(ref Gp, ref Gq, ref d2, ref d0, Lp, Lq, e2, e0);
                if (o0 == 2 || o1 == 2 || o2 == 2) {
                    ExactPoint3 x0 = B.arr.Exact(c0), x1 = B.arr.Exact(c1), x2 = B.arr.Exact(c2);
                    if (o0 == 2) o0 = orient3d_exact(Cp.P, Cq.P, x0, x1);
                    if (o1 == 2) o1 = orient3d_exact(Cp.P, Cq.P, x1, x2);
                    if (o2 == 2) o2 = orient3d_exact(Cp.P, Cq.P, x2, x0);
                }
                if (o0 == 0 || o1 == 0 || o2 == 0) {
                    if ((o0 >= 0 && o1 >= 0 && o2 >= 0) || (o0 <= 0 && o1 <= 0 && o2 <= 0))
                        Degenerate = true;
                    return;
                }
                if (o0 == o1 && o1 == o2)
                    Crossings += be;
            }
        }
    }
}
