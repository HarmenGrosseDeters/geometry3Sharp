// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        /// <summary>
        /// L2: chi_R(q) - chi_R(p) = N(p, q, R) - I(p -> q) for the far point R = antipodalFar[m].R[f] (see
        /// trace_open_winding), exactly; false where a test is degenerate (the caller then evaluates q with its own ray).
        /// I counts the triangles of mesh m crossed by the segment from p's centroid to q's, each displaced to its piece's
        /// front side (a centroid in a triangle's plane is on the side its piece's normal points to there), +1 where the
        /// segment passes to the triangle's front side, as front_crossings counts; N counts the boundary segments of m
        /// that pierce the triangle (p, q, R), each with the sign -orient3d(p, q, R, b) of its end b (the linking number
        /// with the orientation of the boundary as the triangles run it; the verify mode of the tests checks it: with the
        /// opposite sign every traced piece behind a pierce differs from its own evaluation).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        bool carried_crossings(int p, int q, int m, int f, Center cp, Center cq, CrossingGrid grid, int[] pierceCandidates, LocalFrame frame,
            bool inPlaneZero, Func<int, int, int> interiorSide, ref PieceSideCache cacheP, ref PieceSideCache cacheQ, Stack<PieceSideCache> memoPool,
            out int delta, out int crossed, ref long treeCandidates)
        {
            delta = 0;
            crossed = 0;
            var sp = arr.Triangles[arr.Output[p].Source];
            var sq = arr.Triangles[arr.Output[q].Source];
            // (the filters on the centroids' approximations in the input triangle's frame, with their error bounds; the
            // exact stages on the exact points, the centroids computed only then)
            double ap, aq, lp, lq;
            Vector3d gp = cp.Local(out lp), gq = cq.Local(out lq);
            Vector3d xp = cp.Approx(out ap), xq = cq.Approx(out aq);
            if (double.IsNaN(gp.x + gp.y + gp.z + gq.x + gq.y + gq.z))
                return false;
            int srcP = arr.Output[p].Source, srcQ = arr.Output[q].Source;
            var v = new CrossVisit {
                B = this, Sp = sp, Sq = sq, SrcP = srcP, SrcQ = srcQ, InteriorSide = interiorSide, Prefilter = grid == null,
                Xp = xp, Xq = xq, Ap = ap, Aq = aq, Gp = gp, Gq = gq, Lp = lp, Lq = lq, Frame = frame, Cp = cp, Cq = cq,
                CacheP = cacheP, CacheQ = cacheQ, MemoPool = memoPool
            };
            if (grid != null) {
                CrossVisit all = default(CrossVisit);
                if (VerifyCrossingFootprint)
                    all = v;
                grid.ArmFootprint(ap, aq);
                grid.Query(xp, xq, MathUtil.MaxExact(ap, aq), ref v);
                if (CountFootprint) {
                    System.Threading.Interlocked.Add(ref footprintDropped, grid.LastDropped);
                    System.Threading.Interlocked.Add(ref footprintPassed, grid.LastPassed);
                }
                if (VerifyCrossingFootprint) {
                    grid.Query(xp, xq, MathUtil.MaxExact(ap, aq), ref all);
                    if (grid.LastDropped != 0)
                        throw new InvalidOperationException("CrossingFootprint: the verifying query was filtered");
                    if (all.Degenerate != v.Degenerate || (v.Degenerate == false && all.Crossings != v.Crossings))
                        throw new InvalidOperationException("CrossingFootprint: a filtered step differs from the step on all candidates");
                }
            } else {
                // (T5, a step between two input triangles: every triangle of M that meets the segment, from M's box tree in
                // input coordinates; design note 4.1)
                Vector3d ip, iq;
                double pad;
                if (input_segment(xp, ap, xq, aq, out ip, out iq, out pad) == false)
                    return false;
                v.Tris = arr.MeshTriangles[m];
                arr.Trees[m].QuerySegment(ip, iq, pad, ref v);
                System.Threading.Interlocked.Add(ref treeCandidates, v.Found);
            }
            cacheP = v.CacheP;
            cacheQ = v.CacheQ;
            int crossings = v.Crossings;
            bool degenerate = v.Degenerate;
            if (degenerate)
                return false;
            // the boundary segments piercing the triangle (p, q, R)
            FarPoints far = antipodalFar[m];
            ExactPoint3 R = far.R[f];
            Vector3d gr = frame.Far(m, f);
            double er = LocalFrame.PointError(gr);
            ExactPoint3[] e = antipodalExact[m];
            int pierces = 0;
            foreach (int t in pierceCandidates) {
                Vector3d ga = frame.BoundaryEnd(m, t), gb = frame.BoundaryEnd(m, t + 1);
                double ea = LocalFrame.PointError(ga), eb = LocalFrame.PointError(gb);
                int sa = DisableFilters ? 2 : orient3d_filtered_err(ref gp, ref gq, ref gr, ref ga, lp, lq, er, ea);
                if (sa == 2) sa = orient3d_exact(cp.P, cq.P, R, e[t]);
                int sb = DisableFilters ? 2 : orient3d_filtered_err(ref gp, ref gq, ref gr, ref gb, lp, lq, er, eb);
                if (sb == 2) sb = orient3d_exact(cp.P, cq.P, R, e[t + 1]);
                if (sa == 0 || sb == 0)
                    return false;
                if (sa == sb)
                    continue;
                // (0 if a and b lie in the triangle's plane, which p and q are in: the boundary edges of the triangle and
                // of its coplanar neighbours; for a step into another input triangle only if that one lies exactly in this
                // one's plane (inPlaneZero), since q is in its own triangle's plane (design note 4.4); else orient3d(a, b, p, q) = orient3d(p, q, a, b), an even permutation, by the
                // filter for a short segment a-b far from p, q)
                int t0 = inPlaneZero && frame.InPlane(m, t, sp, srcP) ? 0 : DisableFilters ? 2 : orient3d_filtered_err_near(ref gp, ref gq, ref ga, ref gb, lp, lq, ea, eb);
                if (t0 == 2) t0 = orient3d_exact(e[t], e[t + 1], cp.P, cq.P);
                int t1 = DisableFilters ? 2 : orient3d_filtered_err(ref ga, ref gb, ref gq, ref gr, ea, eb, lq, er);
                if (t1 == 2) t1 = orient3d_exact(e[t], e[t + 1], cq.P, R);
                int t2 = DisableFilters ? 2 : orient3d_filtered_err(ref ga, ref gb, ref gr, ref gp, ea, eb, er, lp);
                if (t2 == 2) t2 = orient3d_exact(e[t], e[t + 1], R, cp.P);
                if (t0 == 0 || t1 == 0 || t2 == 0) {
                    if ((t0 >= 0 && t1 >= 0 && t2 >= 0) || (t0 <= 0 && t1 <= 0 && t2 <= 0))
                        return false;
                    continue;
                }
                if (t0 == t1 && t1 == t2)
                    pierces -= sb;
            }
            delta = pierces - crossings;
            crossed = crossings;
            return true;
        }

        // #1047: the plane of input triangle ui with its operands' limbs loaded (PreparedLimbs), built when its first exact side
        // needs it and shared by the threads: the cache holds immutable objects, and two threads that build one at once build
        // equal ones (one wins; the loser's is dropped)
        PreparedLimbs[] planeLimbs;

        PreparedLimbs plane_limbs(ExactMeshArrangement.InputTriangle U, int ui)
        {
            PreparedLimbs[] cache = System.Threading.Volatile.Read(ref planeLimbs);
            if (cache == null) {
                System.Threading.Interlocked.CompareExchange(ref planeLimbs, new PreparedLimbs[arr.Triangles.Count], null);
                cache = planeLimbs;
            }
            PreparedLimbs l = System.Threading.Volatile.Read(ref cache[ui]);
            if (l == null) {
                ExactMeshArrangement.Plane pl = U.P;
                l = new PreparedLimbs(pl.A, pl.B, pl.C, pl.D);
                System.Threading.Volatile.Write(ref cache[ui], l);
            }
            return l;
        }

        // the side of the piece centroid c of triangle U's plane: the filter of -orient3d(corners, c) on frame coordinates
        // with their error bounds (orient3d's sign is that of -(b - a) x (c - a) . (d - a), the plane's normal), else the
        // exact side of src's relative interior where interiorSide decides it (0, +1, or -1: every piece centroid lies in
        // src's strict relative interior), else exact PlaneSide on prepared limbs
        [MethodImpl(JitHints.Optimize)]
        int local_side(ExactMeshArrangement.InputTriangle U, int ui, int src, Func<int, int, int> interiorSide, Center c, ref Vector3d d0, ref Vector3d d1,
            ref Vector3d d2, ref Vector3d g, double e0, double e1, double e2, double eg, ref PieceSideCache memo, Stack<PieceSideCache> memoPool)
        {
            int o = DisableFilters ? 2 : orient3d_filtered_err(ref d0, ref d1, ref d2, ref g, e0, e1, e2, eg);
            if (o != 2)
                return -o;
            // (#1047: the side of the piece's exact centroid, which the filter certifies where it decides: one value per
            // triangle and piece, whatever frame the step evaluates it in)
            int r, slot = 0;
            if (memo != null && memo.TryGet(ui, out r, out slot))
                return r;
            System.Threading.Interlocked.Increment(ref tracedExactSides);
            int iside;
            if (ui == src)
                r = 0;
            else if ((iside = interiorSide(ui, src)) != 2)
                r = iside;
            else {
                // (#1047: the operands' limbs of the plane and of the centroid are loaded once, not on each of the up to
                // dozens of sides that share them; the same integers and FixedArith operations, so the same sign)
                r = PreparedLimbs.PlaneSide(plane_limbs(U, ui), c.Prepared);
            }
            if (memoPool != null) {
                if (memo == null) {
                    memo = memoPool.Count > 0 ? memoPool.Pop() : new PieceSideCache();
                    memo.Put(ui, r);
                } else
                    memo.PutAt(ui, r, slot);
            }
            return r;
        }

        // the side of the exact point P (grid doubles g) of triangle U's plane: filtered, else exact
        [MethodImpl(JitHints.Optimize)]
        int side(ExactMeshArrangement.InputTriangle U, ExactPoint3 P, Vector3d g)
        {
            int s = DisableFilters ? 2 : plane_side_filtered(U.PlaneApprox, g.x, g.y, g.z);
            if (s == 2)
                s = ExactLimbSigns.PlaneSide(U.P.A, U.P.B, U.P.C, U.P.D, P.X, P.Y, P.Z, P.W);
            return s;
        }

        // generalized winding numbers are thresholded at 1/2: ceil(w - 1/2) > 0 iff w > 1/2, and it commutes with adding
        // the integer changes across a piece (clamped, so that adding the changes cannot overflow; NaN gives 0)
        static int threshold_generalized(double w)
        {
            double g = Math.Ceiling(w - 0.5);
            return (g > 1e6) ? 1000000 : (g < -1e6) ? -1000000 : double.IsNaN(g) ? 0 : (int)g;
        }

        // the undirected edges of n triangles, sorted: edgeKeys[k] is the edge, edgeTri[k] the triangle; equal
        // edges are adjacent
        static void group_edges(int n, Func<int, Index3i> tri, out long[] edgeKeys, out int[] edgeTri)
        {
            ExactMeshEdgeGroups.GroupEdges(n, tri, out edgeKeys, out edgeTri);
        }

        // the root of x in the union-find forest parent, halving the path
        static int find_root(int[] parent, int x)
        {
            return ExactMeshEdgeGroups.Find(parent, x);
        }

        // the corner slot 3 t + k of point p in triangle t
        static int slot_of(List<Index3i> tris, int t, int p)
        {
            Index3i f = tris[t];
            return 3 * t + ((f.a == p) ? 0 : (f.b == p) ? 1 : 2);
        }

        /// <summary>
        /// sorts keys (non-negative) and items by the keys, stably (equal keys keep the order of their items): a radix
        /// sort by 11-bit digits, in parallel for long arrays (ExactMeshEdgeGroups.SortByKey; Array.Sort of two arrays is
        /// not stable, and the runtime's generic sort over these types starts as unoptimized code.)
        /// </summary>
        internal static void sort_by_key(long[] keysIn, int[] itemsIn)
        {
            ExactMeshEdgeGroups.SortByKey(keysIn, itemsIn);
        }

        [MethodImpl(JitHints.Optimize)]
        static bool same_stack(List<int> a, List<int> b)
        {
            if (a == null || b == null)
                return a == b;
            if (a.Count != b.Count)
                return false;
            var set = new HashSet<int>(a);
            foreach (int x in b)
                if (set.Contains(x) == false)
                    return false;
            return true;
        }


        // the exact centroid of a piece (not added to the arrangement); canonical (reduced by the gcd) only if asked for:
        // the ray of front_crossings needs only its value
        [MethodImpl(JitHints.Optimize)]
        ExactPoint3 centroid_point(ExactMeshArrangement.OutputTriangle ot, bool canonical)
        {
            ExactPoint3 a = arr.Exact(ot.A), b = arr.Exact(ot.B), c = arr.Exact(ot.C);
            BigInteger wbc = b.W * c.W, wac = a.W * c.W, wab = a.W * b.W;
            if (canonical == false)
                return ExactPoint3.CreateUnreduced(
                    a.X * wbc + b.X * wac + c.X * wab,
                    a.Y * wbc + b.Y * wac + c.Y * wab,
                    a.Z * wbc + b.Z * wac + c.Z * wab,
                    3 * a.W * wbc);
            return ExactPoint3.Create(
                a.X * wbc + b.X * wac + c.X * wab,
                a.Y * wbc + b.Y * wac + c.Y * wab,
                a.Z * wbc + b.Z * wac + c.Z * wab,
                3 * a.W * wbc);
        }

        // indirect centroid p (in the common plane of t and u) is in the closed triangle u
        [MethodImpl(JitHints.Optimize)]
        bool inside_coplanar(ExactMeshArrangement.InputTriangle t, ExactMeshArrangement.InputTriangle u, ref ExactMeshArrangement.CentroidQuery p)
        {
            int s = arr.Orient(t, u.Corners[0], u.Corners[1], u.Corners[2]);
            for (int k = 0; k < 3; ++k)
                if (arr.OrientCentroid(t, u.Corners[k], u.Corners[(k + 1) % 3], ref p) * s < 0)
                    return false;
            return true;
        }

        // (CoverMesh) per piece the edges of coplanar triangles that run through its centroid: they were left out of the piece, so the result does not change across them,
        // but the winding number does. Null: none
        List<Index2i>[] leftOutEdges;

        // (CoverMesh) the centroid p of piece i, of triangle t, is in the closed coplanar triangle ui: whether a point next to p is in ui. The next point lies from p towards
        // the piece's corner A and, much closer, towards B. The rays of the piece start on the same side of the edges that decide (front_crossings), so the winding numbers
        // in front of the piece and behind it are those of one place
        [MethodImpl(JitHints.Optimize)]
        bool on_left_out_edge(int i, ExactMeshArrangement.OutputTriangle ot, ExactMeshArrangement.InputTriangle t, int ui, ref ExactMeshArrangement.CentroidQuery p)
        {
            Index3i c = arr.Triangles[ui].Corners;
            int s = 0;
            bool inside = true;
            for (int k = 0; k < 3; ++k) {
                int a = c[k], b = c[(k + 1) % 3];
                if (arr.is_ghost_edge(ui, k) || arr.OrientCentroid(t, a, b, ref p) != 0)
                    continue;
                if (s == 0) s = arr.Orient(t, c[0], c[1], c[2]);
                int side = arr.Orient(t, a, b, ot.A);
                if (side == 0) side = arr.Orient(t, a, b, ot.B);
                inside &= side * s > 0;
                (leftOutEdges[i] ?? (leftOutEdges[i] = new List<Index2i>())).Add(new Index2i(a, b));
            }
            return inside;
        }

        // the side of the point x (a corner, or a far point with W = 1) to the plane through the edge e and the normal of src
        static int side_of_edge(ExactMeshArrangement.InputTriangle src, ExactPoint3 a, ExactPoint3 b, ExactPoint3 x)
        {
            BigInteger ex = b.X * a.W - a.X * b.W, ey = b.Y * a.W - a.Y * b.W, ez = b.Z * a.W - a.Z * b.W;
            BigInteger rx = x.X * a.W - a.X * x.W, ry = x.Y * a.W - a.Y * x.W, rz = x.Z * a.W - a.Z * x.W;
            BigInteger d = src.NX * (ey * rz - ez * ry) + src.NY * (ez * rx - ex * rz) + src.NZ * (ex * ry - ey * rx);
            return d.Sign * a.W.Sign * b.W.Sign * a.W.Sign * x.W.Sign;
        }

        // the ray of piece i to the far point r starts, seen from the front, on the side of its left out edges that on_left_out_edge took
        bool starts_beside_edges(int i, ExactMeshArrangement.InputTriangle src, ExactPoint3 r)
        {
            ExactMeshArrangement.OutputTriangle ot = arr.Output[i];
            foreach (Index2i e in leftOutEdges[i]) {
                ExactPoint3 a = arr.Exact(e.a), b = arr.Exact(e.b);
                int side = side_of_edge(src, a, b, arr.Exact(ot.A));
                if (side == 0) side = side_of_edge(src, a, b, arr.Exact(ot.B));
                if (side_of_edge(src, a, b, r) != side)
                    return false;
            }
            return true;
        }

        // v (or v negated, for flip) scaled by a power of two so that its largest component has the given number of bits, rounded down; zero stays zero
        static BigInteger[] with_bits(BigInteger x, BigInteger y, BigInteger z, bool flip, int bits)
        {
            long size = Math.Max(ExactPoint3.BitLength(x), Math.Max(ExactPoint3.BitLength(y), ExactPoint3.BitLength(z)));
            int up = Math.Max(0, bits - (int)size), down = Math.Max(0, (int)size - bits);
            var v = new BigInteger[] { (x << up) >> down, (y << up) >> down, (z << up) >> down };
            for (int k = 0; k < 3 && flip; ++k)
                v[k] = -v[k];
            return v;
        }

        // a far point for the ray of piece i that starts beside its left out edges: random far points miss the sector between two of these edges where many of them meet at
        // the centroid p (nine edges there: 4 % of them hit it). The direction is the one to the corner A, plus 2^-s of the one to B, plus 2^-s of the normal and of a
        // random vector. s grows with the attempt, so the direction gets into every sector, however thin; the caller tests it exactly
        ExactPoint3 far_point_beside_edges(int i, ExactMeshArrangement.InputTriangle src, ExactPoint3 p, BigInteger ext, FarRng rng, int attempt)
        {
            int s = 2 + attempt % 200, bits = s + 64;
            ExactMeshArrangement.OutputTriangle ot = arr.Output[i];
            ExactPoint3 a = arr.Exact(ot.A), b = arr.Exact(ot.B);
            BigInteger[] toA = with_bits(a.X * p.W - p.X * a.W, a.Y * p.W - p.Y * a.W, a.Z * p.W - p.Z * a.W, a.W.Sign * p.W.Sign < 0, bits);
            BigInteger[] toB = with_bits(b.X * p.W - p.X * b.W, b.Y * p.W - p.Y * b.W, b.Z * p.W - p.Z * b.W, b.W.Sign * p.W.Sign < 0, bits);
            BigInteger[] normal = with_bits(src.NX, src.NY, src.NZ, false, bits);
            var r = new BigInteger[3];
            for (int k = 0; k < 3; ++k)
                r[k] = p[k] / p.W + (toA[k] + ((toB[k] + normal[k] + (new BigInteger((long)rng.Next(-1000, 1001)) << (bits - 12))) >> s)) * ext;
            return ExactPoint3.FromInteger(r[0], r[1], r[2]);
        }

        /// <summary>
        /// Winding number of the mesh just in front of output piece i (on the side its source triangle's normal
        /// points to): signed crossings of a segment from the piece's centroid to a far point in front, without
        /// the triangles of the piece's stack. Exact; a new random direction is used if the segment passes
        /// through an edge or vertex.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        int front_winding(int i, int mesh, TriangleBoxTree tree, FarRng rng, List<int> stack, Center center)
        {
            int farIndex;
            return front_crossings(i, mesh, tree, rng, stack, center, true, null, out farIndex);
        }

        /// <summary>
        /// front_winding's signed crossings of the segment from the piece's centroid to the far point in front, and the far
        /// point used (its index in far, -1 without far). outsideBoxIsZero: a point outside the mesh's box has
        /// winding number 0 (true for a closed mesh; an open mesh's crossings are counted wherever the point is)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        int front_crossings(int i, int mesh, TriangleBoxTree tree, FarRng rng, List<int> stack, Center center, bool outsideBoxIsZero,
            FarPoints far, out int farIndex, int firstAttempt = 0, int sourceTriangle = -1)
        {
            farIndex = -1;
            // (i < 0: the crossings at the point itself, a point on no triangle of the mesh: no source triangle to skip and
            // no front side, t3a_cull; or, with sourceTriangle, the point is on that input triangle, which is skipped, and
            // the ray starts into its front side: front_of_triangle)
            int source = i >= 0 ? arr.Output[i].Source : sourceTriangle;
            bool hasSrc = source >= 0;
            ExactMeshArrangement.InputTriangle src = hasSrc ? arr.Triangles[source] : default(ExactMeshArrangement.InputTriangle);
            bool besideEdges = i >= 0 && leftOutEdges != null && leftOutEdges[i] != null;
            List<int> tris = arr.MeshTriangles[mesh];

            BigInteger[] min, max;
            mesh_bounds(mesh, out min, out max);
            ExactPoint3 P = center.P;
            // outside the box of the mesh: winding number 0
            for (int k = 0; k < 3 && outsideBoxIsZero; ++k)
                if (P[k] < min[k] * P.W || P[k] > max[k] * P.W)
                    return 0;
            BigInteger ext = BigInteger.One;
            for (int k = 0; k < 3 && far == null; ++k)
                ext = BigInteger.Max(ext, max[k] - min[k] + 1);

            Vector3d pv = center.Input;
            // pad: the rounding of the point to double (relative 1e-16), with a wide margin
            double pad = 1e-9 * (Math.Abs(pv.x) + Math.Abs(pv.y) + Math.Abs(pv.z)) + 1e-300;
            // grid coordinates of the point as doubles, for the filtered plane sides
            Vector3d g = center.Grid();
            double gx = g.x, gy = g.y, gz = g.z;
            for (int attempt = firstAttempt; attempt < firstAttempt + 200; ++attempt) {
                ExactPoint3 Rp;
                double rx, ry, rz;
                Vector3d rv;
                int j = -1;
                if (far != null) {
                    // (one of the mesh's precomputed far points, FarPoints, chosen by a hash of the seed, the piece and the
                    // attempt: deterministic in any thread order, no generator per piece)
                    ulong h = unchecked((ulong)(uint)Seed * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)i * 0xBF58476D1CE4E5B9UL ^ (ulong)(uint)attempt * 0x94D049BB133111EBUL);
                    h = (h ^ (h >> 31)) * 0xD6E8FEB86659FD93UL;
                    h ^= h >> 32;
                    j = (int)(h % (ulong)far.R.Length);
                    Rp = far.R[j];
                    rx = far.Grid[j].x; ry = far.Grid[j].y; rz = far.Grid[j].z;
                    rv = far.Input[j];
                } else {
                    Rp = besideEdges ? far_point_beside_edges(i, src, P, ext, rng, attempt) : far_point(min, max, ext, rng);
                    rx = ExactPoint3.ToDoubleNearest(Rp.X); ry = ExactPoint3.ToDoubleNearest(Rp.Y); rz = ExactPoint3.ToDoubleNearest(Rp.Z);
                    rv = Vector3d.Zero;
                }
                // the segment must start into the front side of the piece: the sign of n . (R - P), in doubles where the
                // error bound decides (R is far: almost always), else exact
                if (hasSrc) {
                    int frontSign = DisableFilters ? 2 : front_side_filtered(src.PlaneApprox, rx, ry, rz, gx, gy, gz);
                    if (frontSign == 2) {
                        BigInteger front = src.NX * (Rp.X * P.W - P.X) + src.NY * (Rp.Y * P.W - P.Y) + src.NZ * (Rp.Z * P.W - P.Z);
                        frontSign = front.Sign;
                    }
                    if (frontSign <= 0)
                        continue;
                    if (besideEdges && starts_beside_edges(i, src, Rp) == false)
                        continue;
                }
                if (far == null)
                    rv = arr.ToInputVector(Rp);
                Vector3d gp = new Vector3d(gx, gy, gz), gr = new Vector3d(rx, ry, rz);

                int winding = 0;
                bool degenerate = false;
                long sides = 0, exactSides = 0;
                tree.QuerySegment(pv, rv, pad, (k) => {
                    if (degenerate) return;
                    int ti = tris[k];
                    var U = arr.Triangles[ti];
                    if (U.Degenerate || ti == source || (stack != null && stack.Contains(ti))) return;
                    // sides of the plane: in doubles where the error bound decides, else exact
                    sides++;
                    int sr = DisableFilters ? 2 : plane_side_filtered(U.PlaneApprox, rx, ry, rz);
                    if (sr == 2) {
                        sr = ExactLimbSigns.PlaneSide(U.P.A, U.P.B, U.P.C, U.P.D, Rp.X, Rp.Y, Rp.Z);
                        exactSides++;
                    }
                    if (sr == 0) { degenerate = true; return; }
                    sides++;
                    int sp = DisableFilters ? 2 : plane_side_filtered(U.PlaneApprox, gx, gy, gz);
                    if (sp == 2) {
                        sp = PreparedLimbs.PlaneSide(plane_limbs(U, ti), center.Prepared);
                        exactSides++;
                    }
                    // sp == 0: the point is in the plane but not in the triangle (it would be in the stack)
                    if (sp == 0 || sp == sr) return;
                    // (the corners' exact points only when a filter fails: most are integer points with double
                    // coordinates, whose doubles the arrangement keeps)
                    int c0 = U.Corners[0], c1 = U.Corners[1], c2 = U.Corners[2];
                    Vector3d d0 = corner_double(c0), d1 = corner_double(c1), d2 = corner_double(c2);
                    int o0 = orient3d_filter(ref gp, ref gr, ref d0, ref d1);
                    int o1 = orient3d_filter(ref gp, ref gr, ref d1, ref d2);
                    int o2 = orient3d_filter(ref gp, ref gr, ref d2, ref d0);
                    if (o0 == 2 || o1 == 2 || o2 == 2) {
                        // (the corners' exact points once, for the orientations the filter did not decide)
                        ExactPoint3 e0 = arr.Exact(c0), e1 = arr.Exact(c1), e2 = arr.Exact(c2);
                        if (o0 == 2) o0 = orient3d_exact(P, Rp, e0, e1);
                        if (o1 == 2) o1 = orient3d_exact(P, Rp, e1, e2);
                        if (o2 == 2) o2 = orient3d_exact(P, Rp, e2, e0);
                    }
                    if (o0 == 0 || o1 == 0 || o2 == 0) {
                        // the line passes through an edge or vertex: only a problem if it is the triangle's
                        if ((o0 >= 0 && o1 >= 0 && o2 >= 0) || (o0 <= 0 && o1 <= 0 && o2 <= 0))
                            degenerate = true;
                        return;
                    }
                    // leaving through the front side (towards the normal) counts +1, entering -1
                    if (o0 == o1 && o1 == o2)
                        winding += sr;
                });
                System.Threading.Interlocked.Add(ref windingSides, sides);
                System.Threading.Interlocked.Add(ref windingExactSides, exactSides);
                if (degenerate == false) {
                    farIndex = j;
                    return winding;
                }
            }
            throw new InvalidOperationException("ExactMeshBoolean: no non-degenerate ray found");
        }

        // the point a patch's winding numbers are evaluated at, with its doubles (computed once per patch)
        internal sealed class Center
        {
            ExactPoint3 p;
            bool hasP;
            readonly ExactMeshBoolean owner;
            readonly ExactMeshArrangement.OutputTriangle piece;
            Vector3d input;
            bool hasInput;
            Vector3d grid;
            bool hasGrid;
            public Center(ExactPoint3 p) { this.p = p; hasP = true; }
            readonly LocalFrame frame;
            // (L2: the exact centroid of a piece only when it is needed: a filter that fails, or the piece's own ray;
            // the filters take it from its corners in the frame of its input triangle)
            public Center(ExactMeshBoolean owner, ExactMeshArrangement.OutputTriangle piece, LocalFrame frame) { this.owner = owner; this.piece = piece; this.frame = frame; }
            // (T5: the same piece in another input triangle's frame; its exact centroid is the other's, computed once)
            readonly Center same;
            public Center(ExactMeshBoolean owner, ExactMeshArrangement.OutputTriangle piece, LocalFrame frame, Center same) : this(owner, piece, frame) { this.same = same; }
            PreparedLimbs prepared;
            bool countedExact;
            void count_exact()
            {
                if (frame != null && countedExact == false) {
                    countedExact = true;
                    System.Threading.Interlocked.Increment(ref owner.tracedExactCentroids);
                }
            }
            /// <summary> P's limbs, loaded once (#1047: a centroid meets the planes of many triangles) </summary>
            public PreparedLimbs Prepared
            {
                get {
                    if (same != null)
                        return same.Prepared;
                    PreparedLimbs l = System.Threading.Volatile.Read(ref prepared);
                    if (l == null) {
                        if (hasP == false && owner != null) {
                            ExactMeshArrangement a = owner.arr;
                            int ra = a.ExactRef(piece.A), rb = a.ExactRef(piece.B), rc = a.ExactRef(piece.C);
                            if (ra > 0 && rb > 0 && rc > 0) {
                                l = PreparedLimbs.FromCentroid(ref a.FixedPoint(ra), ref a.FixedPoint(rb), ref a.FixedPoint(rc));
                                if (l != null)
                                    count_exact();
                            }
                        }
                        if (l == null) {
                            ExactPoint3 q = P;
                            l = new PreparedLimbs(q.X, q.Y, q.Z, q.W);
                        }
                        System.Threading.Volatile.Write(ref prepared, l);
                    }
                    return l;
                }
            }
            public ExactPoint3 P
            {
                get {
                    if (same != null)
                        return same.P;
                    if (hasP == false) {
                        p = owner.centroid_point(piece, false);
                        count_exact();
                        hasP = true;
                    }
                    return p;
                }
            }
            /// <summary> ToInputVector(P) </summary>
            public Vector3d Input
            {
                get {
                    if (hasInput == false) {
                        input = owner.arr.ToInputVector(P);
                        hasInput = true;
                    }
                    return input;
                }
                set { input = value; hasInput = true; }
            }
            Vector3d gridDouble;
            bool hasGridDouble;
            // the grid coordinates as doubles, without the tiny-coordinate check of Grid (for the Antipodal boundary sum),
            // when first needed (L2 asks for them several times per piece)
            public Vector3d GridDouble()
            {
                if (hasGridDouble == false) {
                    gridDouble = new Vector3d(ExactPoint3.ToDouble(P.X, P.W, 0), ExactPoint3.ToDouble(P.Y, P.W, 0), ExactPoint3.ToDouble(P.Z, P.W, 0));
                    hasGridDouble = true;
                }
                return gridDouble;
            }
            // (#719: in grid units times 2^-shift, FarPoints.Shift; GridDouble for 0)
            public Vector3d GridDouble(int shift)
            {
                if (shift == 0)
                    return GridDouble();
                return new Vector3d(ExactPoint3.ToDouble(P.X, P.W, -shift), ExactPoint3.ToDouble(P.Y, P.W, -shift), ExactPoint3.ToDouble(P.Z, P.W, -shift));
            }
            Vector3d local;
            double localError;
            bool hasLocal;
            /// <summary>
            /// L2: the centroid in the frame of its input triangle, from its corners there (each the exact difference to the
            /// frame's origin, rounded once: error at most LocalFrame.PointError per coordinate), and a bound of its absolute
            /// error per coordinate: the exact centroid is (A + B + C) / 3 (centroid_point), so a third of the corners'
            /// bounds, plus the rounding of both sums and the division, at most 2 u m (1 + u) / 3 + u m (1 + 2u) / 3 &lt;=
            /// u m (1 + 3u) for m the sum of the corners' magnitudes (u = 2^-53), taken as 1.2e-16 m. NaN where a corner is
            /// (tiny coordinates)
            /// </summary>
            public Vector3d Local(out double error)
            {
                if (hasLocal == false) {
                    Vector3d a = frame.Corner(piece.A), b = frame.Corner(piece.B), c = frame.Corner(piece.C);
                    local = (a + b + c) / 3;
                    double m = 0;
                    for (int k = 0; k < 3; ++k)
                        m = MathUtil.MaxExact(m, Math.Abs(a[k]) + Math.Abs(b[k]) + Math.Abs(c[k]));
                    localError = (LocalFrame.PointError(a) + LocalFrame.PointError(b) + LocalFrame.PointError(c)) / 3 * (1 + 1e-15) + 1.2e-16 * m;
                    hasLocal = true;
                }
                error = localError;
                return local;
            }
            /// <summary>
            /// L2: the centroid in grid coordinates from Local and the frame's origin, and a bound of its absolute error per
            /// coordinate (LocalFrame.ToGrid)
            /// </summary>
            public Vector3d Approx(out double error)
            {
                double le;
                Vector3d l = Local(out le);
                return frame.ToGrid(l, le, out error);
            }
            // the grid coordinates as doubles (grid_coord), when first needed
            public Vector3d Grid()
            {
                if (hasGrid == false) {
                    grid = new Vector3d(grid_coord(P.X, P.W), grid_coord(P.Y, P.W), grid_coord(P.Z, P.W));
                    hasGrid = true;
                }
                return grid;
            }
        }

        // the generator of the far points (#2266): SplitMix64, owned by the library, so that the far points, and with them the
        // winding numbers' evaluation order for open inputs, do not depend on the runtime's System.Random sequence
        internal sealed class FarRng
        {
            ulong state;
            public FarRng(int seed) { state = unchecked((ulong)(long)seed); }
            ulong next64()
            {
                unchecked {
                    ulong z = (state += 0x9E3779B97F4A7C15UL);
                    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                    z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                    return z ^ (z >> 31);
                }
            }
            /// <summary> 0 .. n - 1 </summary>
            internal int Next(int n) { return (int)(next64() % (ulong)n); }
            /// <summary> lo .. hi - 1 </summary>
            public int Next(int lo, int hi) { return lo + Next(hi - lo); }
        }

        // a far point for the ray of front_crossings: centre of the mesh's box plus a random direction (one axis at full length
        // 1000, the others in -1000..1000) times 4 times the box's extent, so the segment leaves the box
        internal static ExactPoint3 far_point(BigInteger[] min, BigInteger[] max, BigInteger ext, FarRng rng)
        {
            int axis = rng.Next(3);
            long[] dir = new long[3];
            for (int k = 0; k < 3; ++k)
                dir[k] = rng.Next(-1000, 1001);
            dir[axis] = (rng.Next(2) == 0) ? -1000 : 1000;
            BigInteger[] R = new BigInteger[3];
            for (int k = 0; k < 3; ++k)
                R[k] = (min[k] + max[k]) / 2 + dir[k] * ext * 4;
            return ExactPoint3.FromInteger(R[0], R[1], R[2]);
        }

        // far points of a mesh, computed once (exact, as doubles in grid units and in input coordinates): the per-piece rays of
        // the Antipodal Method pick one of them instead of constructing a new one per attempt (no exact arithmetic per ray)
        sealed class FarPoints
        {
            public ExactPoint3[] R;
            public Vector3d[] Grid, Input;
            // (#719: the Antipodal sums of the mesh in grid units times 2^-Shift, Shift > 0 only where a difference of two
            // points of the far points' box could exceed 2^500, so that no square overflows; Scaled the far points and
            // Segments the boundary segments at that scale, Grid and the mesh's antipodalSegments themselves for Shift 0)
            public int Shift;
            public double Scale = 1;
            public Vector3d[] Scaled, Segments;
            // (lever 1: the tree over Segments' chains, null for a short boundary or with AntipodalHierarchical off)
            public AntipodalTree Tree;
        }

        FarPoints far_points(int mesh, int count)
        {
            BigInteger[] min, max;
            mesh_bounds(mesh, out min, out max);
            // (the extent of the box of all meshes: every centroid lies within it, so the segment to a far point leaves the
            // mesh's box for good, whatever the direction; with the mesh's own extent, a piece of a much larger mesh far away
            // could see the line come back into the box beyond the far point)
            BigInteger ext = BigInteger.One;
            for (int m = 0; m < arr.Meshes.Count; ++m) {
                BigInteger[] mmin, mmax;
                mesh_bounds(m, out mmin, out mmax);
                for (int k = 0; k < 3; ++k)
                    ext = BigInteger.Max(ext, BigInteger.Max(mmax[k], max[k]) - BigInteger.Min(mmin[k], min[k]) + 1);
            }
            var rng = new FarRng(unchecked(Seed + 7919 * (mesh + 1)));
            var f = new FarPoints() { R = new ExactPoint3[count], Grid = new Vector3d[count], Input = new Vector3d[count] };
            for (int j = 0; j < count; ++j) {
                f.R[j] = far_point(min, max, ext, rng);
                f.Grid[j] = new Vector3d(ExactPoint3.ToDoubleNearest(f.R[j].X), ExactPoint3.ToDoubleNearest(f.R[j].Y), ExactPoint3.ToDoubleNearest(f.R[j].Z));
                f.Input[j] = arr.ToInputVector(f.R[j]);
            }
            // (#719: the far points lie within 4001 ext of the box's centre on each axis, so every difference of the
            // Antipodal sum, of a far point, a centroid or a segment end, has a norm below 2^13 ext; above 2^500 its square
            // could overflow, and the doubles of the grid themselves above 2^1024: the sums of this mesh are then evaluated
            // at the exact scale 2^-Shift, converted from the exact coordinates, which leaves every term's angle and the
            // ratios of its error bound as they are)
            f.Shift = Math.Max(0, (int)ExactPoint3.BitLength(ext) + 13 - 500);
            if (f.Shift > 0) {
                f.Scale = ExactPoint3.ScaleB(1, -f.Shift);
                f.Scaled = new Vector3d[count];
                for (int j = 0; j < count; ++j)
                    f.Scaled[j] = new Vector3d(ExactPoint3.ToDouble(f.R[j].X, BigInteger.One, -f.Shift),
                        ExactPoint3.ToDouble(f.R[j].Y, BigInteger.One, -f.Shift), ExactPoint3.ToDouble(f.R[j].Z, BigInteger.One, -f.Shift));
            } else
                f.Scaled = f.Grid;
            return f;
        }

        // plane sides evaluated by front_winding, and how many of them exactly (the filter could not decide)
        long windingSides, windingExactSides;

        /// <summary>
        /// sign of n . (r - g) for the normal n = pa[0..2] (doubles with relative error at most 2^-52 each,
        /// InputTriangle.PlaneApprox) and points r, g given by doubles with relative error at most 2^-52 each; 2 if the error
        /// bound does not decide (also for overflow or tiny values, and for coordinates below TinyCoordinate)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int front_side_filtered(double[] pa, double rx, double ry, double rz, double gx, double gy, double gz)
        {
            if (tiny(rx) || tiny(ry) || tiny(rz) || tiny(gx) || tiny(gy) || tiny(gz))
                return 2;
            double a = pa[0] * (rx - gx), b = pa[1] * (ry - gy), c = pa[2] * (rz - gz);
            double mag = Math.Abs(pa[0]) * (Math.Abs(rx) + Math.Abs(gx)) + Math.Abs(pa[1]) * (Math.Abs(ry) + Math.Abs(gy))
                + Math.Abs(pa[2]) * (Math.Abs(rz) + Math.Abs(gz));
            // per term: 2^-52 (coefficient) + 2^-52 (each coordinate) + 2^-53 (difference) + 2^-53 (product), of mag;
            // the sum adds 2 * 2^-53 of mag: below 6 * 2^-52 * mag, taken generously
            double bound = 1e-14 * mag;
            if (!(mag < double.MaxValue) || mag < 1e-290)
                return 2;
            double v = a + b + c;
            if (v > bound) return 1;
            if (v < -bound) return -1;
            return 2;
        }

        /// <summary>
        /// sign of A x + B y + C z - D for a plane given by doubles pa[0..3] (each with relative error at most
        /// 2^-52, ExactMeshArrangement.InputTriangle.PlaneApprox) at a point given by doubles (relative error at
        /// most 2^-52 each); 2 if the error bound does not decide (also for overflow or tiny values, and for
        /// coordinates below TinyCoordinate, where the relative error of the rounding is not bounded)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int plane_side_filtered(double[] pa, double x, double y, double z)
        {
            if (tiny(x) || tiny(y) || tiny(z))
                return 2;
            double a = pa[0] * x, b = pa[1] * y, c = pa[2] * z, d = pa[3];
            double mag = Math.Abs(a) + Math.Abs(b) + Math.Abs(c) + Math.Abs(d);
            // per term: 2^-52 (coefficient) + 2^-52 (coordinate) + 2^-53 (product); the sum adds 3 * 2^-53 of
            // mag: below 8 * 2^-52 * mag, taken generously
            double bound = 1e-14 * mag;
            if (!(mag < double.MaxValue) || mag < 1e-290)
                return 2;
            double v = a + b + c - d;
            if (v > bound) return 1;
            if (v < -bound) return -1;
            return 2;
        }

        /// <summary>
        /// T5: the sign of A x + B y + C z - D for a plane given by doubles pa[0..3] (each with relative error at most 2^-52,
        /// as plane_side_filtered) at a point given by doubles within e of the exact one per coordinate: the exact value at
        /// the exact point differs from the computed one by at most (|A| + |B| + |C|) e for the coordinates' errors (the
        /// coefficients |pa_k| (1 + 2^-52) bound |A| etc.) plus, as in plane_side_filtered, below 8 * 2^-52 of the terms'
        /// magnitudes for the coefficients' errors and the roundings (taken as 1e-14); 2 where that does not decide
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int plane_side_abs(double[] pa, Vector3d x, double e)
        {
            return plane_side_abs(pa, 0, x, e);
        }

        // plane_side_abs of the plane pa[o..o+3]
        [MethodImpl(JitHints.Optimize)]
        internal static int plane_side_abs(double[] pa, int o, Vector3d x, double e)
        {
            double a = pa[o] * x.x, b = pa[o + 1] * x.y, c = pa[o + 2] * x.z, d = pa[o + 3];
            double mag = Math.Abs(a) + Math.Abs(b) + Math.Abs(c) + Math.Abs(d);
            if (!(mag < double.MaxValue) || mag < 1e-290)
                return 2;
            double bound = 1e-14 * mag + (Math.Abs(pa[o]) + Math.Abs(pa[o + 1]) + Math.Abs(pa[o + 2])) * e * (1 + 1e-15);
            double v = a + b + c - d;
            if (v > bound) return 1;
            if (v < -bound) return -1;
            return 2;
        }

        readonly Dictionary<int, DMeshAABBTree3> windingTrees = new Dictionary<int, DMeshAABBTree3>();
        // #1587 / #2371: per Antipodal mesh, its fast-winding tree for the rim's branch of antipodal_front_winding,
        // built at most once on first use under a per-slot lock (Builds counts calls to new_winding_tree for tests)
        readonly Dictionary<int, TreeSlot> antipodalWindingTrees = new Dictionary<int, TreeSlot>();
        sealed class TreeSlot { public DMeshAABBTree3 Tree; public long Builds; }

        // the tree of an open mesh for its fast winding numbers: classify builds one for every open mesh off the Antipodal
        // path before its parallel loops, which only read here (#882: a lazy build inside them raced on the dictionary).
        // Asking for any other mesh's tree is a defect of the caller
        [MethodImpl(JitHints.Optimize)]
        DMeshAABBTree3 winding_tree(int mesh)
        {
            DMeshAABBTree3 tree;
            TreeSlot slot;
            // (#1587 / #2371: an Antipodal mesh's tree, for the rim's branch: built at most once on first use under a
            // double-checked lock on slot, so concurrent threads do not build and discard duplicate trees)
            if (windingTrees.TryGetValue(mesh, out tree) == false && antipodalWindingTrees.TryGetValue(mesh, out slot)) {
                tree = System.Threading.Volatile.Read(ref slot.Tree);
                if (tree == null) {
                    lock (slot) {
                        tree = slot.Tree;
                        if (tree == null) {
                            slot.Builds++;
                            tree = new_winding_tree(mesh);
                            System.Threading.Volatile.Write(ref slot.Tree, tree);
                        }
                    }
                }
                return tree;
            }
            if (tree == null)
                throw new InvalidOperationException("ExactMeshBoolean: no fast-winding tree was built for open mesh " + mesh);
            return tree;
        }

        // the stored winding tree of an open mesh after Compute, null if none (FastWindingParallelBuildTests)
        internal DMeshAABBTree3 StoredWindingTree(int mesh)
        {
            return windingTrees.TryGetValue(mesh, out DMeshAABBTree3 tree) ? tree : null;
        }

        // the number of lazy fast-winding tree builds for Antipodal mesh `mesh` in the last Compute (0 if never needed)
        internal long AntipodalWindingTreeBuilds(int mesh)
        {
            return antipodalWindingTrees.TryGetValue(mesh, out TreeSlot slot) ? slot.Builds : 0;
        }

        // a tree with its fast-winding cache built (reads only the mesh: safe to call concurrently for different meshes)
        DMeshAABBTree3 new_winding_tree(int mesh)
        {
            var tree = new DMeshAABBTree3(arr.Meshes[mesh], true);
            tree.FastWindingNumber(Vector3d.Zero);
            return tree;
        }

        /// <summary>
        /// Generalized winding number of an open mesh just in front of output piece i: the fast winding number at
        /// the piece's centroid without the triangles the centroid lies on (they are evaluated directly by the
        /// tree, so subtracting the same terms removes them), each of which adds -1/2 in front (+1/2 behind)
        /// if oriented like the piece, the opposite otherwise.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        double front_generalized_winding(int i, int mesh, List<int> stack)
        {
            var ot = arr.Output[i];
            var src = arr.Triangles[ot.Source];
            DMesh3 m = arr.Meshes[mesh];
            DMeshAABBTree3 tree = winding_tree(mesh);
            // (the generalized winding number is approximate: the centroid of the corners in doubles is enough)
            Vector3d pv = (arr.PointToVector(ot.A) + arr.PointToVector(ot.B) + arr.PointToVector(ot.C)) / 3;
            double w = tree.FastWindingNumber(pv);
            List<int> on = stack ?? new List<int>() { ot.Source };
            foreach (int ti in on) {
                var U = arr.Triangles[ti];
                if (U.Mesh != mesh || U.Degenerate)
                    continue;
                Index3i t = m.GetTriangle(U.Tid);
                w -= MathUtil.TriSolidAngle(m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c), ref pv) / MathUtil.FourPI;
                // (RegionClipping: a centroid on a flat edge of a region lies in two of its triangles: one sheet, one -1/2 or +1/2; the solid angles
                // above stay per triangle, the tree evaluates each of them)
                if (stack != null && RegionClipping && region_listed_before(stack, ti))
                    continue;
                int dot = ExactLimbSigns.Dot(src.NX, src.NY, src.NZ, U.NX, U.NY, U.NZ);
                w -= (dot > 0) ? 0.5 : -0.5;
            }
            return w;
        }

        // per open mesh evaluated by the Antipodal Method: its boundary segments (pairs of input points, BoundarySegments)
        readonly Dictionary<int, Vector3d[]> antipodalSegments = new Dictionary<int, Vector3d[]>();
        // and its far points for the rays (far_points)
        readonly Dictionary<int, FarPoints> antipodalFar = new Dictionary<int, FarPoints>();

        /// <summary>
        /// Generalized winding number of an open mesh just in front of output piece i by the Antipodal Method (Martens,
        /// Trettner, Bessmeltsev, The Antipodal Method, 2026, eq. 6 and 9): the exact signed crossings chi of a ray from the
        /// piece's centroid into its front side (front_crossings: the triangles of the piece's stack skipped, so chi is the
        /// count just in front of the piece), plus 1/(4 pi) times the sum over the mesh's boundary segments (a, b) of the
        /// signed area 2 atan2(A.(B x x1), 1 + A.B + A.x1 + B.x1) of the spherical triangle of A, B (the unit vectors from
        /// the centroid to a and b) and x1, the direction opposite to the ray (Van Oosterom and Strackee). The boundary sum
        /// is continuous across the mesh's own triangles, so no correction for the triangles the piece lies on is needed
        /// (unlike the fast winding number on the surface). Exact up to the rounding of the boundary sum; no far-field
        /// approximation. A ray whose opposite direction passes through a boundary segment (the term is undefined) is
        /// replaced by another. A value within the error bound of the sum of a half-integer is returned as that
        /// half-integer (in front of a flat part of an open sheet the value is exactly k + 1/2: the tie of the threshold is
        /// then decided by its rule, not by the rounding of the sum, so the same with every ray). A true value within the
        /// bound of k + 1/2 but not equal to it is read as k + 1/2 too (the threshold gives k): the one place where the
        /// result is not exact; the bound is about 1e-13 per boundary segment (1e-10 at 1000 segments), more for a
        /// centroid next to a segment, at most 1e-6 in all (a ray with a larger bound, or with an ill-conditioned term, is
        /// replaced). #1587: a value that no ray decides so is evaluated once more with the wide bound (WideBound), taken
        /// only where it decides the threshold, and a centroid that this does not decide either (within the rounding of a
        /// segment) gets the fast winding number (the rim's branch, counted). The bound depends on the ray: an exact tie is snapped with every
        /// ray, a value within the bound of a tie but not on it can be snapped with one ray and not with another (one Seed
        /// gives one result). The sum uses portable_atan2, so the value is the same bits on CoreCLR and .NET Framework.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        double antipodal_front_winding(int i, int mesh, List<int> stack, Vector3d[] segments, Center center)
        {
            double bound;
            return antipodal_front_winding(i, mesh, stack, segments, center, out bound);
        }

        // as above; bound: the error bound of the value, or -1 where it was snapped to a half-integer or is undecided
        [MethodImpl(JitHints.Optimize)]
        double antipodal_front_winding(int i, int mesh, List<int> stack, Vector3d[] segments, Center center, out double usedBound)
        {
            int chi, far;
            return antipodal_front_winding(i, mesh, stack, segments, center, out usedBound, out chi, out far);
        }

        // as above, also with the signed crossings chi of the ray that gave the value and the index of its far point (-1 where
        // the value is undecided)
        [MethodImpl(JitHints.Optimize)]
        double antipodal_front_winding(int i, int mesh, List<int> stack, Vector3d[] segments, Center center, out double usedBound,
            out int usedChi, out int usedFar)
        {
            usedBound = -1;
            usedChi = 0;
            usedFar = -1;
            // (in grid coordinates, relative to the arrangement's centre: their rounding is relative to the model's size,
            // not to its distance from the origin, eg UTM coordinates; the segments are converted once, antipodal_grid)
            FarPoints far = antipodalFar[mesh];
            // (#719: at the mesh's scale, the segments of that scale)
            Vector3d p = center.GridDouble(far.Shift);
            double pm = Math.Abs(p.x) + Math.Abs(p.y) + Math.Abs(p.z);
            if (far.Shift > 0)
                segments = far.Segments;
            // (#1587: the rays whose bound was too large, for the wide bound below)
            int[] rays = null;
            int tried = 0;
            bool onSegment = false;
            bool earlyWide = false;
            for (int attempt = 0; attempt < 20; ++attempt) {
                int j;
                // (attempts continue the hash sequence of front_crossings: a new far point each time)
                int chi = front_crossings(i, mesh, arr.Trees[mesh], null, stack, center, false, far, out j, 200 * attempt);
                Vector3d x1 = -(far.Scaled[j] - p).Normalized;
                if (earlyWide == false) {
                    double w, bound;
                    // (lever 1: the hierarchical sum first, taken where its interval decides the threshold of the full sum,
                    // which then does not snap: design note section 2)
                    if (far.Tree != null) {
                        double wh, bh, fb;
                        if (antipodal_tree_value(p, pm, x1, chi, far.Segments, far.Tree, AntipodalTheta, 0, 0, out wh, out bh, out fb) == 0 && tree_decides(wh, bh, fb)) {
                            System.Threading.Interlocked.Increment(ref hierUsed);
                            usedBound = bh;
                            usedChi = chi;
                            usedFar = j;
                            return wh;
                        }
                        System.Threading.Interlocked.Increment(ref hierFallbacks);
                    }
                    int status = antipodal_value(p, pm, x1, chi, segments, out w, out bound);
                    if (status == 1) {
                        // (the centroid on or next to a segment: undecided whatever the ray; #1587: within about 1.2 tol of
                        // the angle, no ray and no wider bound decides it: straight to the rim's branch below)
                        onSegment = true;
                        break;
                    }
                    if (status == 0) {
                        // a value within the error of a half-integer is that half-integer: just in front of a flat part of an
                        // open sheet the winding number is exactly k + 1/2, and the rounding of the sum must not decide the
                        // threshold (ceil(w - 1/2) reads k + 1/2 as k, whatever the ray)
                        double snapped = snap_half(w, bound);
                        if (snapped != w)
                            System.Threading.Interlocked.Increment(ref antipodalSnapped);
                        else
                            usedBound = bound;
                        usedChi = chi;
                        usedFar = j;
                        return snapped;
                    }
                    // (status == 2: #2409 lever 2 checks once on attempt 0 whether any ray can meet 1e-6 or WideBound)
                    if (attempt == 0 && AntipodalEarlyExit) {
                        bool wideImpossible;
                        double minBound = antipodal_min_bound(p, pm, segments, out wideImpossible);
                        if (wideImpossible || minBound > WideBound) {
                            System.Threading.Interlocked.Increment(ref AntipodalEarlyExits);
                            tried = 0;
                            break;
                        }
                        if (minBound > 1e-6)
                            earlyWide = true;
                    }
                    if (earlyWide == false) {
                        if (rays == null)
                            rays = new int[40];
                        rays[2 * tried] = chi;
                        rays[2 * tried + 1] = j;
                        tried++;
                        continue;
                    }
                }
                // (#2409 lever 2: minBound > 1e-6 proves all 20 attempts fail 1e-6, so test WideBound in exact order k = 0..19)
                double rw, rbound, rrb;
                int rstatus = antipodal_value(p, pm, x1, chi, segments, out rw, out rbound, out rrb, 0, 0, WideBound);
                if (rstatus == 1) {
                    onSegment = true;
                    break;
                }
                if (rstatus == 0 && Math.Abs(rw - (Math.Floor(rw) + 0.5)) > rbound) {
                    if (attempt < 19)
                        System.Threading.Interlocked.Increment(ref AntipodalEarlyExits);
                    System.Threading.Interlocked.Increment(ref antipodalUndecided);
                    System.Threading.Interlocked.Increment(ref antipodalWide);
                    return rw;
                }
            }
            // (no usable ray: undecided. #1587: not read as outside. The same rays once more with the wide bound, taken
            // only where it decides the threshold: the value farther than its bound from every half-integer, so no snap;
            // a bound above 1e-6 is no more a guess there, it is a bound, and the threshold of the exact value is that of
            // w. Not used for the per-patch or traced margins (usedBound stays -1))
            System.Threading.Interlocked.Increment(ref antipodalUndecided);
            for (int k = 0; k < (onSegment ? 0 : tried); ++k) {
                int chi = rays[2 * k], j = rays[2 * k + 1];
                Vector3d x1 = -(far.Scaled[j] - p).Normalized;
                double w, bound, roundingBound;
                int status = antipodal_value(p, pm, x1, chi, segments, out w, out bound, out roundingBound, 0, 0, WideBound);
                if (status == 1)
                    break;
                if (status == 0 && Math.Abs(w - (Math.Floor(w) + 0.5)) > bound) {
                    System.Threading.Interlocked.Increment(ref antipodalWide);
                    return w;
                }
            }
            // (#1587, the rim's branch: nothing above decides it, the centroid is within the rounding error of a boundary
            // segment (or no ray's bound decides), where the winding number takes every value between its two sides.
            // Owner decision 2026-11-25: the fast winding number of the piece (front_generalized_winding, the route of an
            // open mesh above the cap of segments: no error bound, a value read as it is), counted in
            // Counts["antipodal_fast_winding"]; with UnresolvedByFastWinding false Compute() fails with Status OpenInput
            // instead. Never 0.5 read as outside. The fast value is deterministic on one runtime (its tree is built once,
            // from the mesh only, and read concurrently), but it uses Math.Atan2 (MathUtil.TriSolidAngle), whose last bit
            // may differ between runtimes, as on the fast-winding route)
            System.Threading.Interlocked.Increment(ref antipodalUnresolved);
            if (UnresolvedByFastWinding) {
                System.Threading.Interlocked.Increment(ref antipodalFastWinding);
                return front_generalized_winding(i, mesh, stack);
            }
            return 0.5;
        }

        /// <summary>
        /// #2409 lever 2: ray-independent lower bound on the error bound of antipodal_sum(p, pm, x1, chi, segments)
        /// across all unit ray directions x1 (and x1 == Zero), plus wideImpossible = true where some segment fails
        /// tol &lt;= 0.4 * hypot for every ray.
        /// Derivation: la, lb, ea, eb, tol, a, b, ab = a + b and abLen = ab.Length depend only on (p, pm, segments).
        /// Requiring normal norms la, lb &gt;= 2^-1022 guarantees computed unit vectors satisfy |a|, |b| in [1 - 4u, 1 + 4u]
        /// (subnormal norms from scaled_norm round to 2^-1074 and can violate |a|, |b| &lt;= 1 + 4u, so we conservatively
        /// return 0, wideImpossible = false there), and either x1 == 0 or |x1| in [1 - 5u, 1 + 5u] (u = 2^-53).
        /// For exact unit vectors ua, ub, ux (or ux == 0), A = |ua + ub| in [0, 2]:
        ///   num_*^2 + den_*^2 = 2 (1 + ua.ub)(1 + ua.ux)(1 + ub.ux) = A^2 (1 + ua.ux)(1 + ub.ux) &lt;= A^2 (1 + A / 2)^2
        /// by AM-GM (and for ux == 0, den_* = A^2 / 2 &lt;= A (1 + A / 2)), so hypot_* &lt;= A (1 + A / 2).
        /// Perturbation and floating-point rounding bounds:
        ///   |fl(num) - num_*| &lt;= 20u, |fl(den) - den_*| &lt;= 45u, sqrt rounding &lt;= 6.1u =&gt; fl(hypot) &lt;= hypot_* + 56u;
        ///   A &lt;= abLen + 16u with f'(A) = 1 + A &lt;= 3 =&gt; hypot_* &lt;= abLen (1 + abLen / 2) + 49u;
        ///   together fl(hypot) &lt;= abLen (1 + abLen / 2) + 105u.
        /// Computing h0 = fl(abLen * (1 + 0.5 * abLen)) loses at most 8.1u; adding 128u (exact 2^-46) loses at most 4.1u,
        /// leaving maxHypot &gt;= abLen (1 + abLen / 2) + 115.8u &gt; fl(hypot) for every ray x1.
        /// By IEEE-754 monotonicity of *, / and +, (1) !(tol &lt;= 0.4 * maxHypot) implies !(tol &lt;= 0.4 * hypot) for every x1,
        /// and (2) accumulating err += 4 * tol / maxHypot + 2 * PortableAtan2Error in the same order as antipodal_sum
        /// yields err / FourPI &lt;= bound(x1) for every ray x1 and any segment count without an extra summation factor.
        /// Returns 0 (wideImpossible = false) on NaN, subnormal norms, empty segments, or status-1 terms (conservative).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static double antipodal_min_bound(Vector3d p, double pm, Vector3d[] segments, out bool wideImpossible)
        {
            wideImpossible = false;
            if (segments == null || segments.Length == 0)
                return 0;
            double err = 0;
            for (int k = 0; k < segments.Length; k += 2) {
                Vector3d a = segments[k] - p, b = segments[k + 1] - p;
                double sa = a.x * a.x + a.y * a.y + a.z * a.z, sb = b.x * b.x + b.y * b.y + b.z * b.z;
                double la = sa >= 1e-200 && sa <= 1e300 ? Math.Sqrt(sa) : scaled_norm(a.x, a.y, a.z);
                double lb = sb >= 1e-200 && sb <= 1e300 ? Math.Sqrt(sb) : scaled_norm(b.x, b.y, b.z);
                if (!(la >= 2.2250738585072014E-308 && lb >= 2.2250738585072014E-308)) {
                    wideImpossible = false;
                    return 0;
                }
                double ea = (2.3e-16 * (pm + Math.Abs(segments[k].x) + Math.Abs(segments[k].y) + Math.Abs(segments[k].z))) / la;
                double eb = (2.3e-16 * (pm + Math.Abs(segments[k + 1].x) + Math.Abs(segments[k + 1].y) + Math.Abs(segments[k + 1].z))) / lb;
                double tol = 16 * (ea + eb + 1e-15);
                if (double.IsNaN(tol) || !(tol < 0.01)) {
                    wideImpossible = false;
                    return 0;
                }
                a /= la;
                b /= lb;
                double abLen = (a + b).Length;
                if (double.IsNaN(abLen) || abLen <= tol) {
                    wideImpossible = false;
                    return 0;
                }
                double maxHypot = abLen * (1 + 0.5 * abLen) + 128 * U;
                if (!(tol <= 0.4 * maxHypot))
                    wideImpossible = true;
                err += 4 * tol / maxHypot + 2 * PortableAtan2Error;
            }
            double minBound = err / MathUtil.FourPI;
            if (double.IsNaN(minBound)) {
                wideImpossible = false;
                return 0;
            }
            return minBound;
        }

        // #1587: the rim's branch of antipodal_front_winding: true (owner decision 2026-11-25) takes the fast winding number
        // where nothing else decides, false makes Compute() fail with Status OpenInput (tests)
        internal bool UnresolvedByFastWinding = true;

        // #1587: the limit of the error bound of an undecided Antipodal value evaluated once more (antipodal_front_winding):
        // below 1/2, so a value farther than its bound from every half-integer is possible; each term then needs
        // tol <= 0.4 hypot (antipodal_sum)
        internal const double WideBound = 0.25;


        /// <summary>
        /// The Antipodal value chi + (the boundary sum) / (4 pi) at the point p (grid doubles, pm its L1 size) for the ray
        /// whose opposite direction is x1, chi that ray's signed crossings, and its error bound. Returns 0 (w, bound), 1 if
        /// the point is on or next to a segment (undecided whatever the ray), 2 if this ray does not give a value within
        /// the bound (the ray through a segment, an ill-conditioned term, or a bound above maxBound: another ray). maxBound
        /// is 1e-6, except where L2 evaluates at an approximated centroid and accepts a larger bound only for a value far
        /// enough from every half-integer.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        static int antipodal_value(Vector3d p, double pm, Vector3d x1, int chi, Vector3d[] segments, out double w, out double bound)
        {
            double roundingBound;
            return antipodal_value(p, pm, x1, chi, segments, out w, out bound, out roundingBound, 0, 0, 1e-6);
        }

        /// <summary>
        /// antipodal_value at a point with a further error (pointError as a distance, directionError of x1); roundingBound
        /// is the bound without them, as the evaluation at the exact point computes it (up to the change of the distances
        /// and of the terms' conditioning under the displacement, which the full bound's terms bound)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int antipodal_value(Vector3d p, double pm, Vector3d x1, int chi, Vector3d[] segments, out double w, out double bound,
            out double roundingBound, double pointError, double directionError, double maxBound)
        {
            // (#719: the sum with the plain norms; where a squared norm leaves [1e-200, 1e300], which the scale of the
            // mesh's sums (FarPoints.Shift) leaves only to differences next to the underflow range, once more with
            // scaled_norm out of it: no call and no further branch in the loop of the normal case)
            int status = antipodal_sum<PlainNorms>(p, pm, x1, chi, segments, out w, out bound, out roundingBound, pointError, directionError, maxBound);
            if (status == 3)
                status = antipodal_sum<SafeNorms>(p, pm, x1, chi, segments, out w, out bound, out roundingBound, pointError, directionError, maxBound);
            return status;
        }

        interface INormPolicy { bool Safe { get; } }
        struct PlainNorms : INormPolicy { public bool Safe { get { return false; } } }
        struct SafeNorms : INormPolicy { public bool Safe { get { return true; } } }

        // antipodal_value's sum; with PlainNorms 3 where a squared norm is out of range
        [MethodImpl(JitHints.Optimize)]
        static int antipodal_sum<T>(Vector3d p, double pm, Vector3d x1, int chi, Vector3d[] segments, out double w, out double bound,
            out double roundingBound, double pointError, double directionError, double maxBound) where T : struct, INormPolicy
        {
            w = 0.5;
            bound = 0;
            roundingBound = 0;
            double sum = 0, err = 0, abs = 0, errRounding = 0;
            for (int k = 0; k < segments.Length; k += 2) {
                Vector3d a = segments[k] - p, b = segments[k + 1] - p;
                // (#719: the squares in range, as Vector3d.Length computes the norm; out of it without them)
                double sa = a.x * a.x + a.y * a.y + a.z * a.z, sb = b.x * b.x + b.y * b.y + b.z * b.z;
                double la, lb;
                if (default(T).Safe) {
                    la = sa >= 1e-200 && sa <= 1e300 ? Math.Sqrt(sa) : scaled_norm(a.x, a.y, a.z);
                    lb = sb >= 1e-200 && sb <= 1e300 ? Math.Sqrt(sb) : scaled_norm(b.x, b.y, b.z);
                } else {
                    if (!(sa >= 1e-200 && sa <= 1e300 && sb >= 1e-200 && sb <= 1e300))
                        return 3;
                    la = Math.Sqrt(sa);
                    lb = Math.Sqrt(sb);
                }
                // the error of the unit vectors: the rounding of p and of the ends (relative 2^-52 of their L1 size, as
                // a distance), divided by the distance, plus the normalization; num and den are sums of a few products
                // of unit vectors, so their errors are a small multiple of it (taken generously: 16 times)
                // (pointError: a further error of p as a distance, directionError: of x1, both 0 for an exact point's
                // rounding alone, L2's approximated centroids give them)
                double ea = (2.3e-16 * (pm + Math.Abs(segments[k].x) + Math.Abs(segments[k].y) + Math.Abs(segments[k].z)) + pointError) / la;
                double eb = (2.3e-16 * (pm + Math.Abs(segments[k + 1].x) + Math.Abs(segments[k + 1].y) + Math.Abs(segments[k + 1].z)) + pointError) / lb;
                double tol = 16 * (ea + eb + 1e-15 + directionError);
                double tolRounding = pointError == 0 && directionError == 0 ? tol
                    : 16 * (2.3e-16 * (pm + Math.Abs(segments[k].x) + Math.Abs(segments[k].y) + Math.Abs(segments[k].z)) / la
                        + 2.3e-16 * (pm + Math.Abs(segments[k + 1].x) + Math.Abs(segments[k + 1].y) + Math.Abs(segments[k + 1].z)) / lb + 1e-15);
                // (no error bound: a NaN point or end, or an infinite one, as on a grid whose doubles overflowed; not "on
                // the segment", which would decide 1/2 for every ray: another ray, and undecided if none gives a value;
                // review of #759)
                if (double.IsNaN(tol))
                    return 2;
                // (the point on or next to an end of the segment)
                if (!(tol < 0.01))
                    return 1;
                a /= la;
                b /= lb;
                // (a and b opposite: the point on or next to the segment. #1587: |a + b|, linear in the angle between -a and
                // b, against tol: the computed norm is within 2.01 (ea + eb) + 10u of the exact |A + B| of the exact unit
                // vectors, so a point on the segment (A + B = 0) always gives 1, a point that gives 1 has |A + B| at most
                // 1.2 tol, an angle of about 1.2 tol (a distance of about 1.2 tol la lb / (la + lb) from the segment), and
                // whatever gives 1 here also gave 1 to the test before it, 1 + a.b <= tol, so a value that was decided is
                // the same bits (tools/Z3Pilot/antipodal_segment.py, S1-S3; its relative-error model fails where an
                // operation's result is subnormal, eg the square of one tiny coordinate of a + b or a tiny product in a.b:
                // that error is absolute, at most a few times 2^-1075, and the margins of the lemmas absorb it). The old
                // test was quadratic in the angle against
                // a linear tol: it fired up to about tol^(1/2) away, u^(1/3) of the segment's length for a far point)
                Vector3d ab = a + b;
                if (ab.Length <= tol)
                    return 1;
                double num = a.Dot(b.Cross(x1)), den = 1 + a.Dot(b) + a.Dot(x1) + b.Dot(x1);
                // the branch cut of 2 atan2(num, den) is num = 0, den < 0 (the ray passes through the segment, where the
                // exact crossing count and the rounded sum could disagree by 1), and both near 0 is the singular point:
                // within the error, another ray
                if (Math.Abs(num) <= tol && den <= tol)
                    return 2;
                // (portable_atan2, not Math.Atan2: the runtime's atan2 differs by an ulp between runtimes, and a value
                // next to the edge of the snap could then be decided differently)
                // the error of the term: a perturbation of (den, num) by at most sqrt(2) tol turns its angle by at most
                // arcsin(sqrt(2) tol / hypot), below 1.0001 sqrt(2) tol / hypot while that ratio is below 0.02, so
                // twice the angle stays below 4 tol / hypot (the limit maxBound, at most 1e-4, on the whole sum keeps every
                // tol / hypot below pi 1e-4); num and den both small, the ray nearly through an end of the segment, makes
                // the term ill-conditioned and the bound large, so another ray is taken there
                // (#1587, the wide bound of an undecided value, maxBound above 1e-4: there the sum's limit does not keep
                // the ratio small, so each term needs tol <= 0.4 hypot; 4 tol / hypot then still bounds twice the angle,
                // which is at most 2 arcsin(sqrt 2 tol / hypot): T1 of tools/Z3Pilot/antipodal_segment.py)
                double hypot = Math.Sqrt(num * num + den * den);
                if (maxBound > 1e-4 && !(tol <= 0.4 * hypot))
                    return 2;
                double termError = 4 * tol / hypot;
                errRounding += 4 * tolRounding / hypot + 2 * PortableAtan2Error;
                double theta = 2 * portable_atan2(num, den);
                sum += theta;
                abs += Math.Abs(theta);
                // plus twice the error of portable_atan2 (PortableAtan2Error)
                err += termError + 2 * PortableAtan2Error;
            }
            // (the recursive summation: at most n u times the sum of the absolute terms)
            err += 2.3e-16 * (segments.Length / 2) * abs;
            w = chi + sum / MathUtil.FourPI;
            // (and the roundings of the division by 4 pi (also of 4 pi itself) and of the addition of chi)
            bound = err / MathUtil.FourPI + 2.3e-16 * (abs / MathUtil.FourPI + Math.Abs(w));
            roundingBound = (errRounding + 2.3e-16 * (segments.Length / 2) * abs) / MathUtil.FourPI + 2.3e-16 * (abs / MathUtil.FourPI + Math.Abs(w));
            // (a bound above 1e-6 would make the snap a guess: another ray; the bound is about 1e-13 per segment for a
            // point not next to one)
            if (!(bound <= maxBound))
                return 2;
            return 0;
        }

        // w, or the half-integer nearest to w (floor(w) + 1/2, exact for |w| below 2^52) if it is within bound of it
        internal static double snap_half(double w, double bound)
        {
            double half = Math.Floor(w) + 0.5;
            return Math.Abs(w - half) <= bound ? half : w;
        }

        // the bound of the absolute error of portable_atan2 (its result is at most pi; measured below 1e-15 against
        // Math.Atan2, PortableAtan2Tests; taken with a wide margin)
        internal const double PortableAtan2Error = 4e-15;

        /// <summary>
        /// atan2(y, x) from +, -, *, / and the square root only (IEEE, correctly rounded; the CoreCLR and .NET Framework
        /// JITs do not contract them to FMA; x87 on 32-bit .NET Framework rounds to 53 bits and differs only in the
        /// subnormal range, which the caller does not reach), so the same bits on these runtimes, unlike Math.Atan2. Reduced to atan(t), t in [0, 1], halved
        /// twice by atan(t) = 2 atan(t / (1 + sqrt(1 + t^2))) to |v| at most tan(pi / 16) (v^2 below 0.04), then the
        /// Taylor series to v^25 (the rest below 1e-17 v). atan2(+-0, +-0) is 0; otherwise the signs and quadrants of Math.Atan2.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static double portable_atan2(double y, double x)
        {
            double ax = Math.Abs(x), ay = Math.Abs(y);
            if (ax == 0 && ay == 0)
                return 0;
            bool swap = ay > ax;
            double t = swap ? ax / ay : ay / ax;
            double u = t / (1 + Math.Sqrt(1 + t * t));
            double v = u / (1 + Math.Sqrt(1 + u * u));
            double v2 = v * v;
            // sum over k of (-1)^k v^(2k+1) / (2k+1), k = 0..12, by Horner in v^2
            double s = 1.0 / 25;
            s = s * -v2 + 1.0 / 23; s = s * -v2 + 1.0 / 21; s = s * -v2 + 1.0 / 19; s = s * -v2 + 1.0 / 17;
            s = s * -v2 + 1.0 / 15; s = s * -v2 + 1.0 / 13; s = s * -v2 + 1.0 / 11; s = s * -v2 + 1.0 / 9;
            s = s * -v2 + 1.0 / 7; s = s * -v2 + 1.0 / 5; s = s * -v2 + 1.0 / 3; s = s * -v2 + 1;
            double a = 4 * (v * s);
            if (swap)
                a = Math.PI / 2 - a;
            if (x < 0)
                a = Math.PI - a;
            // (the sign bit of y, as Math.Atan2: atan2(-0, -1) is -pi)
            return BitConverter.DoubleToInt64Bits(y) < 0 ? -a : a;
        }
    }
}
