using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // Leaves out the parts of the cut lines that lie strictly inside a closed polyhedron of CoverMesh
    // (docs/design/MITERED_COVERED_CUT_LINES.md; #2363, #1806). The caller guarantees that no point strictly inside such a
    // polyhedron is on the boundary of its result; every point outside keeps its vertices and constraints.
    internal partial class ExactMeshArrangement
    {
        /// <summary>
        /// closed oriented triangle meshes (one per connected component of its vertex ids; a component that is not closed covers nothing) whose kernels cover: a point strictly inside the
        /// planes of all triangles of a component has winding number at least 1 there, whatever its shape (all solid angles have one sign).
        /// Null: nothing is left out. The triangles only give planes and points of the grid: they are in no pair, tree or output.
        /// </summary>
        internal DMesh3 CoverMesh;
        /// <summary>
        /// the caller could not show for every component that its winding number is 0 or more everywhere. Then a component counts as positive only if its vertex
        /// centroid is certainly inside all its planes (it is star-shaped then), and no component covers whose box meets the box of another one: outside that box the
        /// other's winding number is 0, so inside the cover the sum stays at least 1.
        /// </summary>
        internal bool CoversMayBeNegative;
        /// <summary> of the last Compute: closed components that cover, and with CoversMayBeNegative those not shown positive and those not used for that reason </summary>
        internal int CoverComponents, CoversNotPositive, CoversNearNegative;
        /// <summary> of the last Compute: lines that were asked, left out completely, and cut; and the points kept between two covers </summary>
        internal long CoverLines, CoverLinesDropped, CoverLinesCut, CoverPointsKept, CoverFilterDropped;
        /// <summary> of the last Compute: input triangles that lie in a cover </summary>
        internal int CoverCulled;

        int[] coverVertexPoints;
        int coverFirst = -1;                    // the first cover triangle in Triangles (-1: none)
        List<int> coverTris;                    // the cover triangles, component after component: one for each of the component's planes
        PreparedLimbs[] coverLimbs;             // their exact planes, loaded once
        List<int> coverStart;                   // per component its first entry in coverTris (and the end)
        TriangleBoxTree coverTree;              // the components' boxes, in grid approximations (a filter only: a cover it misses only leaves more)
        [ThreadStatic] static int lastCover;
        [ThreadStatic] static CoverScratch coverScratch;

        bool has_covers { get { return coverTris != null; } }

        sealed class CoverScratch
        {
            public readonly List<int> Hits = new List<int>();
            public readonly List<CoverInterval> Found = new List<CoverInterval>(), Used = new List<CoverInterval>();
            public PreparedLimbs Lo, Hi;        // the exact ends of the line at hand, computed when a plane first needs them
            public ExactPoint3 LoPoint, HiPoint;
            public readonly double[] Points = new double[20];       // covered_line_filter: four points with their error and order key
            public sbyte[] S0 = new sbyte[32], S1 = new sbyte[32];
        }

        // the open part of a line inside one component: between the points where the line meets the cover planes A and B (indices in coverTris; -1: beyond
        // the line's end); TA, TB their approximate parameters and EA, EB the errors
        struct CoverInterval
        {
            public int Component, A, B;
            public double TA, TB, EA, EB;
        }

        // the components of CoverMesh, its non-degenerate triangles by component (after build_triangles)
        [MethodImpl(JitHints.Optimize)]
        void build_covers(List<int> coverTids)
        {
            var root = new int[CoverMesh.MaxVertexID];
            for (int i = 0; i < root.Length; ++i) root[i] = i;
            foreach (int tid in coverTids) {
                Index3i t = CoverMesh.GetTriangle(tid);
                int a = find_root(root, t.a), b = find_root(root, t.b);
                if (a != b) root[Math.Max(a, b)] = Math.Min(a, b);
                a = find_root(root, t.a); b = find_root(root, t.c);
                if (a != b) root[Math.Max(a, b)] = Math.Min(a, b);
            }
            var component = new Dictionary<int, int>();
            var lists = new List<List<int>>();
            for (int k = 0; k < coverTids.Count; ++k) {
                if (triDegenerate[coverFirst + k])
                    continue;
                int r = find_root(root, CoverMesh.GetTriangle(coverTids[k]).a), c;
                if (component.TryGetValue(r, out c) == false) {
                    component[r] = c = lists.Count;
                    lists.Add(new List<int>());
                }
                lists[c].Add(coverFirst + k);
            }
            // only closed components cover: each edge as often in one direction as in the other (a polyhedron that was built from parts with their own vertices
            // is several open components here, and the planes of a part alone bound a larger region)
            var open = new bool[lists.Count];
            var balance = new Dictionary<long, int>(3 * coverTids.Count, EdgeKeyComparer.Instance);
            foreach (int tid in coverTids) {
                Index3i t = CoverMesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3], n;
                    long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                    balance.TryGetValue(key, out n);
                    balance[key] = n + (a < b ? 1 : -1);
                }
            }
            foreach (int tid in coverTids) {
                Index3i t = CoverMesh.GetTriangle(tid);
                int c;
                if (component.TryGetValue(find_root(root, t.a), out c) == false)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3];
                    open[c] |= balance[a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a] != 0;
                }
            }
            coverTris = new List<int>(coverTids.Count);
            coverStart = new List<int>(lists.Count + 1);
            var boxes = new List<AxisAlignedBox3d>(lists.Count);
            CoversNotPositive = CoversNearNegative = 0;
            if (CoversMayBeNegative)
                exclude_negative(lists, open);
            // one triangle for each plane of a component
            var planes = new List<int>[lists.Count];
            gParallel.ForRange(lists.Count, (i) => {
                if (open[i])
                    return;
                var distinct = new List<int>();
                foreach (int ti in lists[i]) {
                    bool known = false;
                    for (int k = 0; k < distinct.Count && known == false; ++k)
                        known = same_side(distinct[k], ti);
                    if (known == false)
                        distinct.Add(ti);
                }
                planes[i] = distinct;
            });
            for (int i = 0; i < lists.Count; ++i) {
                if (open[i])
                    continue;
                coverStart.Add(coverTris.Count);
                foreach (int ti in planes[i])
                    coverTris.Add(ti);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int ti in lists[i]) {
                    for (int k = 0; k < 3; ++k)
                        box.Contain(approx[triCorners[ti][k]]);
                }
                boxes.Add(box);
            }
            coverStart.Add(coverTris.Count);
            coverTree = new TriangleBoxTree(boxes);
            coverLimbs = new PreparedLimbs[coverTris.Count];
            CoverComponents = boxes.Count;
        }

        // CoversMayBeNegative: marks as open (no cover) the components not shown positive and those whose box meets the box of one
        void exclude_negative(List<List<int>> lists, bool[] open)
        {
            var boxes = new AxisAlignedBox3d[lists.Count];
            var negative = new List<AxisAlignedBox3d>();
            // (open components are parts of polyhedra: only all of them together have winding number 0 outside their box)
            AxisAlignedBox3d parts = AxisAlignedBox3d.Empty;
            bool anyParts = false;
            for (int i = 0; i < lists.Count; ++i) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                Vector3d sum = Vector3d.Zero;
                foreach (int ti in lists[i])
                    for (int k = 0; k < 3; ++k) {
                        Vector3d x = approx[triCorners[ti][k]];
                        box.Contain(x);
                        sum += x;
                    }
                // (the approximations are off by a few units in the last place)
                double pad = 1e-9 * ((box.Max.x - box.Min.x) + (box.Max.y - box.Min.y) + (box.Max.z - box.Min.z));
                var margin = new Vector3d(pad, pad, pad);
                box.Contain(box.Min - margin);
                box.Contain(box.Max + margin);
                boxes[i] = box;
                if (open[i]) {
                    parts.Contain(box);
                    anyParts = true;
                } else if (inside_all_planes(lists[i], sum / (3 * lists[i].Count)) == false) {
                    negative.Add(box);
                    open[i] = true;
                    CoversNotPositive++;
                }
            }
            if (anyParts)
                negative.Add(parts);
            if (negative.Count == 0)
                return;
            var tree = new TriangleBoxTree(negative);
            var hits = new List<int>();
            for (int i = 0; i < lists.Count; ++i) {
                if (open[i])
                    continue;
                hits.Clear();
                tree.Query(boxes[i], hits);
                if (hits.Count > 0) {
                    open[i] = true;
                    CoversNearNegative++;
                }
            }
        }

        bool inside_all_planes(List<int> tris, Vector3d x)
        {
            foreach (int ti in tris) {
                double err, v = plane_value(Triangles[ti].PlaneApprox, 0, x, 0, out err);
                if (!(v < -err))
                    return false;
            }
            return true;
        }

        static int find_root(int[] root, int x)
        {
            while (root[x] != x)
                x = root[x] = root[root[x]];
            return x;
        }

        // the planes of s and t are equal and have the same side in front (nearly parallel in doubles, then exact)
        bool same_side(int s, int t)
        {
            double[] a = Triangles[s].PlaneApprox, b = Triangles[t].PlaneApprox;
            Vector3d m = new Vector3d(a[0], a[1], a[2]), n = new Vector3d(b[0], b[1], b[2]);
            double mm = m.LengthSquared, nn = n.LengthSquared, x = m.Cross(n).LengthSquared;
            if (m.Dot(n) <= 0 || x > 1e-16 * mm * nn)
                return false;
            return same_plane(Triangles[s].P, Triangles[t].P);
        }

        // PlaneApprox and the limbs of every cover plane, before the parallel use
        void prepare_covers()
        {
            gParallel.ForRange(coverTris.Count, (k) => {
                Plane p = Triangles[coverTris[k]].P;
                coverLimbs[k] = new PreparedLimbs(p.A, p.B, p.C, p.D);
            });
        }

        // the triangles with all three corners certainly strictly inside one cover (a kernel is convex, so the whole triangle is): no part of them is on the result's
        // boundary, and the lines in which they cut other triangles are covered too, so they are in no pair and give no piece. In doubles with their error bounds;
        // a triangle that is missed only stays
        void cull_covered()
        {
            gParallel.ForRange(coverFirst, (ti) => {
                if (triDegenerate[ti] || Culled[ti])
                    return;
                Index3i t = triCorners[ti];
                double[] q = (coverScratch ?? (coverScratch = new CoverScratch())).Points;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int k = 0; k < 3; ++k) {
                    Vector3d x = approx[t[k]];
                    q[5 * k] = x.x; q[5 * k + 1] = x.y; q[5 * k + 2] = x.z; q[5 * k + 3] = approxErr[t[k]];
                    box.Contain(x);
                }
                if (find_cover(box, q, 3))
                    Culled[ti] = true;
            });
            CoverCulled = 0;
            for (int ti = 0; ti < coverFirst; ++ti)
                if (Culled[ti])
                    CoverCulled++;
        }

        // the side of point id to the plane of triangle ti: -1 behind it (inside), 0 on it, +1 in front. Exact
        [MethodImpl(JitHints.Optimize)]
        int cover_side(int id, int ti)
        {
            double err, v = plane_value(Triangles[ti].PlaneApprox, 0, approx[id], approxErr[id], out err);
            if (DisableFilters == false && (v > err || v < -err))
                return v > 0 ? 1 : -1;
            if (OnPlaneByConstruction(id, CanonicalPlane(4 * ti)))
                return 0;
            ExactPoint3 x = Exact(id);
            Plane p = Triangles[ti].P;
            return ExactLimbSigns.PlaneSide(p.A, p.B, p.C, p.D, x.X, x.Y, x.Z, x.W);
        }

        // cover_side after the filter, for an end of the line at hand (loaded: its exact point, kept for the next plane) and the cover plane k
        [MethodImpl(JitHints.Optimize)]
        int end_side(int id, int k, ref PreparedLimbs loaded, ref ExactPoint3 point)
        {
            if (OnPlaneByConstruction(id, CanonicalPlane(4 * coverTris[k])))
                return 0;
            load_end(id, ref loaded, ref point);
            return PreparedLimbs.PlaneSide(coverLimbs[k], loaded);
        }

        // the exact point of an end of the line at hand, not stored for others (publish_exact would serialize the threads on its lock, for points of which most
        // are left out)
        void load_end(int id, ref PreparedLimbs loaded, ref ExactPoint3 x)
        {
            if (loaded != null)
                return;
            if (keys[id].Kind == PointKind.Input || System.Threading.Volatile.Read(ref exactRef.Ref(id)) != 0)
                x = Exact(id);
            else
                x = compute_exact(keys[id], false);
            loaded = new PreparedLimbs(x.X, x.Y, x.Z, x.W);
        }

        // the point where the boundary of t (sides s0, s1, s2 to the plane, not all 0) meets the plane, as approximations; false: fewer than two
        [MethodImpl(JitHints.Optimize)]
        bool approx_plane_points(InputTriangle t, int s0, int s1, int s2, double[] pa, double[] q, int at)
        {
            Index3i c = t.Corners;
            int n = 0;
            for (int k = 0; k < 3; ++k) {
                int sa = k == 0 ? s0 : k == 1 ? s1 : s2, sb = k == 0 ? s1 : k == 1 ? s2 : s0;
                Vector3d x; double e;
                if (sa == 0) {
                    x = approx[c[k]]; e = approxErr[c[k]];
                } else if (sa * sb < 0) {
                    int a = c[k], b = c[(k + 1) % 3];
                    double esp, esq;
                    double sp = plane_value(pa, 0, approx[a], approxErr[a], out esp), sq = plane_value(pa, 0, approx[b], approxErr[b], out esq);
                    x = segment_point(approx[a], approxErr[a], approx[b], approxErr[b], sp, esp, sq, esq, out e);
                } else
                    continue;
                if (n == 2 || finite(x) == false)
                    return false;
                int o = at + 5 * n++;
                q[o] = x.x; q[o + 1] = x.y; q[o + 2] = x.z; q[o + 3] = e;
                double ek;
                q[o + 4] = order_key(x, e, out ek);
                if (!(ek < double.MaxValue)) return false;
            }
            return n == 2;
        }

        // true: the line in which t and u meet lies strictly inside one component (decided in doubles with their error bounds, before any point is made)
        [MethodImpl(JitHints.Optimize)]
        bool covered_line_filter(InputTriangle t, int st0, int st1, int st2, InputTriangle u, int su0, int su1, int su2)
        {
            if (DisableFilters)
                return false;
            double[] q = (coverScratch ?? (coverScratch = new CoverScratch())).Points;
            if (approx_plane_points(t, st0, st1, st2, u.PlaneApprox, q, 0) == false || approx_plane_points(u, su0, su1, su2, t.PlaneApprox, q, 10) == false)
                return false;
            // the ends of the common part are the second and third of the four points along the line: by the approximate order, and every point that
            // the errors do not separate from them
            double k0 = q[4], k1 = q[9], k2 = q[14], k3 = q[19], w;
            if (k0 > k1) { w = k0; k0 = k1; k1 = w; }
            if (k2 > k3) { w = k2; k2 = k3; k3 = w; }
            double lo = MathUtil.MaxExact(k0, k2), hi = MathUtil.MinExact(k1, k3), tol = 0;
            for (int i = 0; i < 4; ++i) {
                double ek;
                order_key(new Vector3d(q[5 * i], q[5 * i + 1], q[5 * i + 2]), q[5 * i + 3], out ek);
                tol = MathUtil.MaxExact(tol, ek);
            }
            tol *= 2.1;
            int n = 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int i = 0; i < 4; ++i) {
                double k = q[5 * i + 4];
                if (Math.Abs(k - lo) > tol && Math.Abs(k - hi) > tol)
                    continue;
                for (int j = 0; j < 4; ++j)
                    q[5 * n + j] = q[5 * i + j];
                box.Contain(new Vector3d(q[5 * n], q[5 * n + 1], q[5 * n + 2]));
                n++;
            }
            return find_cover(box, q, n);
        }

        // some component has the n points of q (their approximations in box) certainly strictly inside
        [MethodImpl(JitHints.Optimize)]
        bool find_cover(AxisAlignedBox3d box, double[] q, int n)
        {
            int last = lastCover;
            if (last < coverStart.Count - 1 && covered_by(last, q, n))
                return true;
            CoverScratch s = coverScratch ?? (coverScratch = new CoverScratch());
            s.Hits.Clear();
            coverTree.Query(box, s.Hits);
            foreach (int c in s.Hits)
                if (c != last && covered_by(c, q, n)) {
                    lastCover = c;
                    return true;
                }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        bool covered_by(int c, double[] q, int n)
        {
            for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                double[] pa = Triangles[coverTris[k]].PlaneApprox;
                for (int i = 0; i < n; ++i) {
                    double err, v = plane_value(pa, 0, new Vector3d(q[5 * i], q[5 * i + 1], q[5 * i + 2]), q[5 * i + 3], out err);
                    if (!(v < -err))
                        return false;
                }
            }
            return true;
        }

        /// <summary>
        /// The parts of the segment lo-hi (lo before hi in the order of ComparePoints), which lies in the planes k1 and k2, that are not strictly inside
        /// a component: appended to parts, a single point as a segment with equal ends. Exact; the covers that are tried are a choice, a cover
        /// left out only leaves more.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        void uncovered_parts(int lo, int hi, int k1, int k2, int line, List<Segment> parts)
        {
            CoverScratch s = coverScratch ?? (coverScratch = new CoverScratch());
            Vector3d a = approx[lo], b = approx[hi];
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            box.Contain(a); box.Contain(b);
            s.Hits.Clear(); s.Found.Clear(); s.Used.Clear();
            s.Lo = s.Hi = null;
            coverTree.Query(box, s.Hits);
            System.Threading.Interlocked.Increment(ref CoverLines);
            foreach (int c in s.Hits) {
                CoverInterval v;
                if (cover_interval(s, c, lo, hi, out v) == false)
                    continue;
                if (v.A < 0 && v.B < 0) {
                    System.Threading.Interlocked.Increment(ref CoverLinesDropped);
                    return;
                }
                s.Found.Add(v);
            }
            if (s.Found.Count == 0) {
                parts.Add(new Segment(lo, hi, line));
                return;
            }
            choose_covers(s.Found, s.Used);
            List<CoverInterval> used = s.Used;
            // by their begins (few: insertion)
            for (int i = 1; i < used.Count; ++i) {
                CoverInterval v = used[i];
                int j = i - 1;
                while (j >= 0 && used[j].A >= 0 && (v.A < 0 || order_crossings(s, lo, hi, used[j].A, used[j].TA, used[j].EA, v.A, v.TA, v.EA) > 0)) { used[j + 1] = used[j]; j--; }
                used[j + 1] = v;
            }
            // (the points are made for the parts that stay only)
            int before = parts.Count;
            CoverInterval end = used[0];
            if (end.A >= 0)
                parts.Add(new Segment(lo, cover_end(end.A, lo, hi, k1, k2, end.TA), line));
            for (int i = 1; i < used.Count && end.B >= 0; ++i) {
                CoverInterval v = used[i];
                int cmp = v.A < 0 ? -1 : order_crossings(s, lo, hi, v.A, v.TA, v.EA, end.B, end.TB, end.EB);
                if (cmp > 0) {
                    parts.Add(new Segment(cover_end(end.B, lo, hi, k1, k2, end.TB), cover_end(v.A, lo, hi, k1, k2, v.TA), line));
                    end = v;
                } else if (cmp == 0) {
                    int point = cover_end(end.B, lo, hi, k1, k2, end.TB);
                    if (one_wall(point, end, v) == false) {
                        parts.Add(new Segment(point, point, line));
                        System.Threading.Interlocked.Increment(ref CoverPointsKept);
                    }
                    end = v;
                } else if (v.B < 0 || order_crossings(s, lo, hi, v.B, v.TB, v.EB, end.B, end.TB, end.EB) > 0)
                    end = v;
            }
            if (end.B >= 0)
                parts.Add(new Segment(cover_end(end.B, lo, hi, k1, k2, end.TB), hi, line));
            System.Threading.Interlocked.Increment(ref (parts.Count == before ? ref CoverLinesDropped : ref CoverLinesCut));
        }

        // the end of an interval: the segment's own end where the plane passes through it, else the point of the three planes
        int cover_end(int k, int lo, int hi, int k1, int k2, double t)
        {
            if (t == 0) return lo;      // (cover_interval gives 0 and 1 only to a plane through that end)
            if (t == 1) return hi;
            return PlanesPointImplicit(k1, k2, 4 * coverTris[k]);
        }

        // two covers that touch at the point where one ends and the other begins, in one plane, the point strictly inside all their other planes: both sides of
        // that plane near the point are covered, so no sheet that crosses it there bounds the result
        [MethodImpl(JitHints.Optimize)]
        bool one_wall(int point, CoverInterval e, CoverInterval b)
        {
            Plane p = Triangles[coverTris[e.B]].P;
            if (same_plane(p, Triangles[coverTris[b.A]].P) == false)
                return false;
            for (int m = 0; m < 2; ++m) {
                int c = m == 0 ? e.Component : b.Component;
                for (int k = coverStart[c]; k < coverStart[c + 1]; ++k)
                    if (cover_side(point, coverTris[k]) >= 0 && same_plane(p, Triangles[coverTris[k]].P) == false)
                        return false;
            }
            return true;
        }

        const int Unknown = 2;

        // where a line crosses a plane, from the plane's values at the ends: the part t of the way, strictly between 0 and 1, and its error
        static void crossing(double v0, double e0, double v1, double e1, out double t, out double dt)
        {
            double den = Math.Abs(v0) + Math.Abs(v1), ee = 1.01 * (e0 + e1);
            t = Math.Abs(v0) / den;
            dt = den > 2 * ee ? ee / (den - ee) + 4 * U : 1;
            if (!(t >= 0 && t <= 1) || !(dt <= 1)) { t = 0.5; dt = 1; }
            // (0 and 1 are kept for the planes through the ends)
            if (t == 0) t = double.Epsilon;
            else if (t == 1) t = 1 - 0.5 * U;
        }

        // the order along the line, from lo to hi, of the points where it meets the cover planes p and q (each has lo and hi on different sides, or one of
        // them on it). Exact, without the points: with the values p0, p1 and q0, q1 of the planes at the ends, the parts of the way are |p0| / (|p0| + |p1|)
        // and |q0| / (|q0| + |q1|), and the weights of lo and hi are factors of both products
        [MethodImpl(JitHints.Optimize)]
        int compare_crossings(CoverScratch s, int lo, int hi, int p, int q)
        {
            Plane a = Triangles[coverTris[p]].P, b = Triangles[coverTris[q]].P;
            load_end(lo, ref s.Lo, ref s.LoPoint);
            load_end(hi, ref s.Hi, ref s.HiPoint);
            ExactPoint3 x = s.LoPoint, y = s.HiPoint;
            BigInteger p0 = plane_value(a, x), p1 = plane_value(a, y), q0 = plane_value(b, x), q1 = plane_value(b, y);
            return (BigInteger.Abs(p0) * BigInteger.Abs(q1)).CompareTo(BigInteger.Abs(q0) * BigInteger.Abs(p1));
        }

        // compare_crossings after the approximations t of the parts of the way and their errors e
        int order_crossings(CoverScratch s, int lo, int hi, int p, double tp, double ep, int q, double tq, double eq)
        {
            if (p == q) return 0;
            if (tp + ep < tq - eq) return -1;
            if (tp - ep > tq + eq) return 1;
            return compare_crossings(s, lo, hi, p, q);
        }

        static BigInteger plane_value(Plane p, ExactPoint3 x) { return p.A * x.X + p.B * x.Y + p.C * x.Z - p.D * x.W; }

        // the part of lo-hi strictly inside component c; false: none
        [MethodImpl(JitHints.Optimize)]
        bool cover_interval(CoverScratch s, int c, int lo, int hi, out CoverInterval v)
        {
            v = new CoverInterval() { Component = c, A = -1, B = -1, TA = double.NegativeInfinity, TB = double.PositiveInfinity };
            Vector3d a = approx[lo], b = approx[hi];
            double ea = approxErr[lo], eb = approxErr[hi];
            // first in doubles: a plane with both ends certainly in front, or an exit certainly before an entry
            int first = coverStart[c], n = coverStart[c + 1] - first;
            if (s.S0.Length < n) { s.S0 = new sbyte[2 * n]; s.S1 = new sbyte[2 * n]; }
            sbyte[] side0 = s.S0, side1 = s.S1;
            double enter = double.NegativeInfinity, leave = double.PositiveInfinity;
            for (int i = 0; i < n; ++i) {
                double[] pa = Triangles[coverTris[first + i]].PlaneApprox;
                double e0, e1, v0 = plane_value(pa, 0, a, ea, out e0), v1 = plane_value(pa, 0, b, eb, out e1);
                int s0 = Unknown, s1 = Unknown;
                if (DisableFilters == false) {
                    s0 = v0 > e0 ? 1 : v0 < -e0 ? -1 : Unknown;
                    s1 = v1 > e1 ? 1 : v1 < -e1 ? -1 : Unknown;
                }
                // (one end in front and the other within the error of the plane: at most a sliver at that end could be covered, not worth an exact sign)
                if (s0 + s1 >= 2 && s0 + s1 != 2 * Unknown)
                    return false;
                side0[i] = (sbyte)s0; side1[i] = (sbyte)s1;
                if (s0 * s1 == -1) {
                    double t, dt;
                    crossing(v0, e0, v1, e1, out t, out dt);
                    if (s0 < 0) leave = MathUtil.MinExact(leave, t + dt);
                    else enter = MathUtil.MaxExact(enter, t - dt);
                    if (enter > leave)
                        return false;
                }
            }
            for (int i = 0; i < n; ++i) {
                int s0 = side0[i], s1 = side1[i];
                if (s0 == Unknown) s0 = end_side(lo, first + i, ref s.Lo, ref s.LoPoint);
                if (s0 >= 0 && s1 == 1)
                    return false;
                if (s1 == Unknown) s1 = end_side(hi, first + i, ref s.Hi, ref s.HiPoint);
                if (s0 < 0 && s1 < 0)
                    continue;
                if (s0 >= 0 && s1 >= 0)
                    return false;
                double t, dt;
                if (s0 == 0) { t = 0; dt = 0; } else if (s1 == 0) { t = 1; dt = 0; } else {
                    double e0, e1;
                    double[] pa = Triangles[coverTris[first + i]].PlaneApprox;
                    double v0 = plane_value(pa, 0, a, ea, out e0), v1 = plane_value(pa, 0, b, eb, out e1);
                    crossing(v0, e0, v1, e1, out t, out dt);
                }
                if (s0 < 0) {
                    // the line leaves here: the earliest exit counts
                    if (v.B < 0 || t + dt < v.TB - v.EB || (t - dt <= v.TB + v.EB && compare_crossings(s, lo, hi, first + i, v.B) < 0)) {
                        v.B = first + i; v.TB = t; v.EB = dt;
                    }
                } else if (v.A < 0 || t - dt > v.TA + v.EA || (t + dt >= v.TA - v.EA
                    && compare_crossings(s, lo, hi, first + i, v.A) > 0)) {
                    v.A = first + i; v.TA = t; v.EA = dt;
                }
            }
            if (v.A >= 0 && v.B >= 0 && !(v.TA + v.EA < v.TB - v.EB))
                return v.TA - v.EA <= v.TB + v.EB && compare_crossings(s, lo, hi, v.A, v.B) < 0;
            return true;
        }

        // a few of the intervals with the same union, by their approximate ends (a union that is smaller only leaves more)
        [MethodImpl(JitHints.Optimize)]
        static void choose_covers(List<CoverInterval> found, List<CoverInterval> used)
        {
            double cur = double.NegativeInfinity, curErr = 0;
            bool begun = false;
            while (cur < double.PositiveInfinity) {
                // the longest of those that certainly begin before the covered part ends
                int best = -1;
                for (int i = 0; i < found.Count; ++i) {
                    CoverInterval v = found[i];
                    bool certain = begun ? (v.A < 0 || v.TA + v.EA < cur - curErr) : v.A < 0;
                    if (certain && v.TB > cur && (best < 0 || v.TB > found[best].TB))
                        best = i;
                }
                if (best >= 0) {
                    used.Add(found[best]);
                    cur = found[best].TB; curErr = found[best].EB; begun = true;
                    continue;
                }
                // those that begin about there: the exact order decides
                double next = double.PositiveInfinity;
                for (int i = 0; i < found.Count; ++i)
                    if (found[i].TB > cur && found[i].A >= 0 && found[i].TA - found[i].EA < next)
                        next = found[i].TA - found[i].EA;
                if (next == double.PositiveInfinity)
                    return;
                double from = begun ? MathUtil.MaxExact(next, cur + curErr) : next, reach = cur, reachErr = curErr;
                for (int i = 0; i < found.Count; ++i) {
                    CoverInterval v = found[i];
                    if (v.TB > cur && v.A >= 0 && v.TA - v.EA <= from) {
                        used.Add(v);
                        if (v.TB > reach) { reach = v.TB; reachErr = v.EB; }
                    }
                }
                if (!(reach > cur))
                    return;
                cur = reach; curErr = reachErr; begun = true;
            }
        }

        // edge k of triangle ui is a flat edge of a clipped region: its clips are no constraints of the triangles they cross
        internal bool is_ghost_edge(int ui, int k) { return is_ghost_segment(new Segment(-1, -1, 4 * ui + 1 + k)); }

        // the clipped edges of coplanar triangles (find_intersections adds them whole, as the ghosts are only known after it)
        [MethodImpl(JitHints.Optimize)]
        void cut_coplanar_lines()
        {
            gParallel.ForRange(Triangles.Count, (ti) => {
                if (Cancellation.IsCancellationRequested || is_culled(ti))
                    return;
                InputTriangle t = Triangles[ti];
                List<Segment> segments = t.Segments;
                bool any = false;
                for (int k = 0; k < segments.Count && any == false; ++k)
                    any = (segments[k].Line & 3) != 0 && is_ghost_segment(segments[k]) == false;
                if (any == false)
                    return;
                var kept = new List<Segment>(segments.Count);
                var parts = new List<Segment>();
                for (int k = 0; k < segments.Count; ++k) {
                    Segment s = segments[k];
                    if ((s.Line & 3) == 0 || is_ghost_segment(s)) {
                        kept.Add(s);
                        continue;
                    }
                    parts.Clear();
                    uncovered_parts(s.P, s.Q, 4 * ti, s.Line, s.Line, parts);
                    foreach (Segment p in parts) {
                        if (p.P == p.Q) t.AddPoint(p.P);
                        else kept.Add(p);
                    }
                }
                t.Segments = kept;
            });
        }
    }
}
