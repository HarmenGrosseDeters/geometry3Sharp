// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        // the cull test of the early-out (ExactMeshArrangement.CullTest): input triangle ti, whose box meets no box of the
        // closed mesh m, is wholly outside it (winding number 0 or less: the predicates of Difference and Intersection need
        // it positive): the exact crossings of a ray from its first corner, which lies on no triangle of mesh m. RefuseInsideOutInputs keeps
        // the triangles where that number is negative: what they show is that the solid around them is missing
        bool cull_outside(int m, int ti)
        {
            var center = new Center(arr.Exact(arr.Triangles[ti].Corners[0]));
            center.Input = arr.ToInputVector(center.P);
            var rng = new FarRng(unchecked(Seed + 1000003 * ti + 7919 * m + 7));
            int farIndex;
            int winding = front_crossings(-1, m, arr.Trees[m], rng, null, center, true, null, out farIndex);
            return RefuseInsideOutInputs ? winding == 0 : winding <= 0;
        }

        // pieces whose Antipodal value could not be decided (the centroid on or next to a boundary segment, or no usable ray);
        // #1587: of them, those decided by the wide bound, and those that nothing decided (Compute() fails)
        long antipodalUndecided, antipodalWide, antipodalUnresolved, antipodalFastWinding;
        // L1: the (patch, open mesh) pairs decided per patch, and the per-piece evaluations they saved
        long perPatchDecided, perPatchSaved;
        // L2: the evaluations by a carried ray, and the direct ones of the traced input triangles (references and fallbacks)
        long tracedCount, tracedDirect, tracedCarried, tracedExactCentroids, tracedCrossSteps, tracedCrossFallbacks, tracedCrossCandidates, tracedClusters;
        // #2371 PR 3 (test-only counter): L2 status == 1 pieces resolved directly via the rim branch without casting a redundant ray
        internal long TracedStatus1RaySkipped;
        // #2409 lever 1 (test-only counters): steps decided via surface carry before carried_crossings, per-mesh carries, and deferred steps replayed
        internal long TracedSurfaceCarried, TracedSurfaceReplayed;
        internal long[] TracedSurfaceCarriedPerMesh;
        // #2409 lever 1: per-(piece, localEdge 0..2) flag written race-free in join_pieces and consumed by trace_open_winding
        byte[] safeSurfaceEdges;
        // #2409 lever 2 (test-only counter): antipodal_front_winding calls that exited the 20-ray retry loop early via antipodal_min_bound
        internal long AntipodalEarlyExits;
        long coplanarTests, tracedExactSides;
        // #2409 B1: the candidates of carried_crossings' grid that the footprint dropped, and the others it passed (for tests and benchmarks)
        long footprintDropped, footprintPassed;
        internal long FootprintDropped { get { return footprintDropped; } set { footprintDropped = value; } }
        internal long FootprintPassed { get { return footprintPassed; } set { footprintPassed = value; } }
        // L2: the boundary segments of the Antipodal meshes as exact grid points (antipodalSegments as doubles)
        readonly Dictionary<int, ExactPoint3[]> antipodalExact = new Dictionary<int, ExactPoint3[]>();
        // values the Antipodal Method snapped to a half-integer (snap_half)
        long antipodalSnapped;
        long hierUsed, hierFallbacks;

        /// <summary>
        /// Lever 1 (docs/internal/design/EXACT_BOOLEAN_ANTIPODAL_HIERARCHICAL.md): the boundary chains of an Antipodal mesh and a
        /// binary tree over each chain. A chain runs head to tail; every segment keeps its a -> b direction, and a vertex
        /// with several outgoing segments starts another chain. A node is a run of consecutive segments of a chain. It
        /// stores, in the units of the segments it was built from (FarPoints.Segments, the mesh's scale):
        /// - its centre c, the mean of its points, and its radius r about it (rounded up);
        /// - the vector area va and the unsigned area AAbs about c of the closed polygon of the run and its chord;
        /// - the length Len of that polygon (rounded up) and the largest L1 norm M1 of its points;
        /// - the moment Mom, a bound of the unsigned area times its distance from c.
        /// Closed chains (loops) are grouped (#4548: a mesh of thousands of small patches has as many loops): a group node stands for all loops below it, with a ball about all
        /// their points. Its polygons are the loops, each with the fan about its own centre, so va, AAbs, Len and Mom are sums over them, and it has no chord.
        /// Built once per mesh, serially; the queries only read it.
        /// </summary>
        internal sealed class AntipodalTree
        {
            internal const int LeafSegments = 4;
            /// <summary> a node is taken whole only if the remainder of its dipole is below this angle (12.6 is a winding number of 1): the error of the value is otherwise larger than its distance
            /// from the threshold, and the full sum has to run (#4548). The full sum costs as much as the mesh has segments: with less than ManySegments a looser limit, which saves more visits than
            /// it costs full sums. The limit changes no decision, only what it costs </summary>
            public double MaxRemainder;
            internal const int ManySegments = 6000;
            internal static bool OldTrees;   // (run branch of #4548: one tree per loop, no limit on the remainder, the early cull by the tree)
            // per chain position, the segment's first index k in the segment array (its ends k and k + 1)
            public int[] Seg;
            public int[] Roots, Lo, Hi, Left, Right;
            public double[] Cx, Cy, Cz, R, Vx, Vy, Vz, AAbs, Len, M1, VaErr, Mom;
            /// <summary> the node is a group of loops: Hi is its number of segments, Lo is 0 (they are no run of Seg) </summary>
            public bool[] Group;
            readonly List<bool> grp = new List<bool>();
            readonly List<double> vaErr = new List<double>(), mom = new List<double>();
            readonly List<double> cx = new List<double>(), cy = new List<double>(), cz = new List<double>(), rr = new List<double>(),
                vx = new List<double>(), vy = new List<double>(), vz = new List<double>(), aa = new List<double>(), len = new List<double>(), m1 = new List<double>();
            readonly List<int> lo = new List<int>(), hi = new List<int>(), left = new List<int>(), right = new List<int>();

            public static AntipodalTree Build(Vector3d[] g)
            {
                int n = g.Length / 2;
                var starts = new Dictionary<Vector3d, List<int>>();
                var indegree = new Dictionary<Vector3d, int>();
                for (int s = 0; s < n; ++s) {
                    List<int> list;
                    if (starts.TryGetValue(g[2 * s], out list) == false)
                        starts[g[2 * s]] = list = new List<int>();
                    list.Add(s);
                    int c;
                    indegree.TryGetValue(g[2 * s + 1], out c);
                    indegree[g[2 * s + 1]] = c + 1;
                }
                var t = new AntipodalTree { MaxRemainder = OldTrees ? double.PositiveInfinity : n < ManySegments ? 1e-2 : 3e-3 };
                var used = new bool[n];
                var order = new List<int>(n);
                var chains = new List<int>();
                // (chains from the segments whose start no segment ends at, then the loops)
                for (int pass = 0; pass < 2; ++pass)
                    for (int s0 = 0; s0 < n; ++s0) {
                        if (used[s0] || (pass == 0 && indegree.ContainsKey(g[2 * s0])))
                            continue;
                        chains.Add(order.Count);
                        int s = s0;
                        while (s >= 0) {
                            used[s] = true;
                            order.Add(2 * s);
                            int next = -1;
                            List<int> list;
                            if (starts.TryGetValue(g[2 * s + 1], out list))
                                foreach (int q in list)
                                    if (used[q] == false) {
                                        next = q;
                                        break;
                                    }
                            s = next;
                        }
                    }
                chains.Add(order.Count);
                t.Seg = order.ToArray();
                var roots = new int[chains.Count - 1];
                for (int c = 0; c + 1 < chains.Count; ++c)
                    roots[c] = t.node(g, chains[c], chains[c + 1]);
                t.Roots = t.group_loops(g, chains, roots);
                t.Group = t.grp.ToArray(); t.Mom = t.mom.ToArray();
                t.Lo = t.lo.ToArray(); t.Hi = t.hi.ToArray(); t.Left = t.left.ToArray(); t.Right = t.right.ToArray();
                t.Cx = t.cx.ToArray(); t.Cy = t.cy.ToArray(); t.Cz = t.cz.ToArray(); t.R = t.rr.ToArray();
                t.Vx = t.vx.ToArray(); t.Vy = t.vy.ToArray(); t.Vz = t.vz.ToArray(); t.AAbs = t.aa.ToArray(); t.Len = t.len.ToArray(); t.M1 = t.m1.ToArray(); t.VaErr = t.vaErr.ToArray();
                return t;
            }

            // the roots with one node above all closed chains; an open chain has a chord and stays a root of its own
            int[] group_loops(Vector3d[] g, List<int> chains, int[] roots)
            {
                var loops = new List<int>();
                var result = new List<int>();
                for (int c = 0; c < roots.Length; ++c)
                    (g[Seg[chains[c]]] == g[Seg[chains[c + 1] - 1] + 1] ? loops : result).Add(roots[c]);
                if (loops.Count < 2 || OldTrees)
                    return roots;
                result.Add(group(g, loops.ToArray()));
                return result.ToArray();
            }

            // the node of the loops with the roots ls and its subtree: halves along the longest side of the box of their centres, down to the loops' own nodes
            int group(Vector3d[] g, int[] ls)
            {
                if (ls.Length == 1)
                    return ls[0];
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                Vector3d sum = Vector3d.Zero;
                int count = 0;
                foreach (int l in ls) {
                    var own = new Vector3d(cx[l], cy[l], cz[l]);
                    box.Contain(own);
                    sum += (hi[l] - lo[l]) * own;
                    count += hi[l] - lo[l];
                }
                Vector3d c = sum / count;
                double r = 0, l1 = 0, length = 0, areas = 0, moment = 0, vaError = 0;
                Vector3d va = Vector3d.Zero;
                foreach (int l in ls) {
                    // (the fan lies in the convex hull of the loop's points and its centre)
                    double far = (new Vector3d(cx[l], cy[l], cz[l]) - c).Length;
                    for (int q = lo[l]; q < hi[l]; ++q)
                        far = MathUtil.MaxExact(far, (g[Seg[q]] - c).Length);
                    r = MathUtil.MaxExact(r, far);
                    moment += aa[l] * far;
                    areas += aa[l];
                    va += new Vector3d(vx[l], vy[l], vz[l]);
                    vaError += vaErr[l];
                    length += len[l];
                    l1 = MathUtil.MaxExact(l1, m1[l]);
                }
                int k = lo.Count;
                lo.Add(0); hi.Add(count); left.Add(-1); right.Add(-1); grp.Add(true);
                cx.Add(c.x); cy.Add(c.y); cz.Add(c.z);
                rr.Add(r * (1 + 1e-14));
                vx.Add(va.x); vy.Add(va.y); vz.Add(va.z);
                // (sums of ls.Length values, each addition within u of the sum of the sizes so far; every |va| is at most its AAbs)
                double sums = 1 + (ls.Length + 8) * 4.5e-16;
                vaErr.Add((vaError + areas * (ls.Length + 8) * 2.3e-16) * sums);
                aa.Add(areas * sums);
                len.Add(length * sums);
                mom.Add(moment * sums * (1 + 1e-14));
                m1.Add(l1);
                Vector3d size = box.Diagonal;
                List<double> key = size.x >= size.y && size.x >= size.z ? cx : size.y >= size.z ? cy : cz;
                Array.Sort(ls, (x, y) => key[x] != key[y] ? key[x].CompareTo(key[y]) : x.CompareTo(y));
                int mid = ls.Length / 2;
                var low = new int[mid];
                var high = new int[ls.Length - mid];
                Array.Copy(ls, low, mid);
                Array.Copy(ls, mid, high, 0, high.Length);
                int first = group(g, low), second = group(g, high);
                left[k] = first;
                right[k] = second;
                return k;
            }

            // the node of the chain positions lo .. hi - 1 and its subtree
            int node(Vector3d[] g, int a, int b)
            {
                int k = lo.Count;
                lo.Add(a); hi.Add(b); left.Add(-1); right.Add(-1); grp.Add(false);
                // the points: the start of every segment and the end of the last
                int count = b - a + 1;
                Vector3d sum = Vector3d.Zero;
                for (int q = a; q < b; ++q)
                    sum += g[Seg[q]];
                Vector3d last = g[Seg[b - 1] + 1];
                sum += last;
                Vector3d c = sum / count;
                double r = 0, l1 = 0, length = 0, abs = 0, prods = 0;
                Vector3d va = Vector3d.Zero;
                for (int q = a; q <= b; ++q) {
                    Vector3d v = q < b ? g[Seg[q]] : last, w = q + 1 < b ? g[Seg[q + 1]] : (q + 1 == b ? last : g[Seg[a]]);
                    r = MathUtil.MaxExact(r, (v - c).Length);
                    l1 = MathUtil.MaxExact(l1, Math.Abs(v.x) + Math.Abs(v.y) + Math.Abs(v.z));
                    length += (w - v).Length;
                    Vector3d cr = (v - c).Cross(w - c);
                    va += cr;
                    abs += cr.Length;
                    prods += (v - c).Length * (w - c).Length;
                }
                cx.Add(c.x); cy.Add(c.y); cz.Add(c.z);
                // (rounded up: the roundings of the differences, the squares and the root, relative a few ulps)
                rr.Add(r * (1 + 1e-14));
                vx.Add(0.5 * va.x); vy.Add(0.5 * va.y); vz.Add(0.5 * va.z);
                // (the error of va per component, review of #813: a cross product of two rounded differences errs by a few
                // u times |v - c| |w - c|, not times its own size, which can be about 0 on a nearly straight run; the sum
                // of count + 1 of them adds (count + 1) u of the sum of their sizes: (count + 8) 4.5e-16 times the sum
                // of |v - c| |w - c|, as an absolute bound; AAbs, rounded up by the same absolute amount, bounds the true
                // unsigned area)
                double vaError = 0.5 * prods * (count + 8) * 4.5e-16;
                vaErr.Add(vaError);
                aa.Add(0.5 * abs + vaError);
                mom.Add(aa[k] * rr[k] * (1 + 1e-15));
                len.Add(length * (1 + (count + 4) * 4.5e-16));
                m1.Add(l1);
                if (b - a > LeafSegments) {
                    int mid = (a + b) / 2;
                    int l = node(g, a, mid), rt = node(g, mid, b);
                    left[k] = l;
                    right[k] = rt;
                }
                return k;
            }
        }

        [ThreadStatic] static int[] antipodalTreeStack;

        /// <summary>
        /// test hook for the four platform-libm calls of antipodal_tree_value (Acos, Asin, two Cos), which differ by an ulp between
        /// C libraries: 0 = off; n &gt; 0 moves each result n ulps up, n &lt; 0 down (LibmPerturbRandomForTests: the direction
        /// by the low bit of the value). They enter only the bound fullBound, which tree_decides compares with 0.999e-6, 0.1% below
        /// the limit 1e-6 of the full sum, so a perturbation that flips the decision hands the piece to the full sum, which
        /// decides the same threshold (the slack argument of DETERMINISM_CROSS_RUNTIME_2026-11.md, F2; ExactMeshBooleanTestsAntipodalTree)
        /// </summary>
        internal static int LibmPerturbForTests;
        internal static bool LibmPerturbRandomForTests;
        /// <summary> which of the four calls the hook moves, one bit each: 1 Acos, 2 Asin, 4 Cos(2 alpha), 8 Cos(beta) </summary>
        internal static int LibmPerturbMaskForTests = 15;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double libm_value(double v, int call)
        {
            int n = LibmPerturbForTests;
            if (n == 0)
                return v;
            return (LibmPerturbMaskForTests & call) == 0 ? v : libm_moved(v, n, LibmPerturbRandomForTests);
        }

        // (a value that the move would take to zero, a subnormal below it, infinity or NaN stays: not reached with the
        // arguments of the four calls, which are gated; the test hook only)
        static double libm_moved(double v, int n, bool byLowBit)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            bool up = n > 0;
            if (byLowBit && (bits & 1) != 0)
                up = !up;
            long k = Math.Abs((long)n);
            if (v == 0)
                return up ? k * double.Epsilon : -k * double.Epsilon;
            // (the bit pattern of a double is monotone in |v|: away from zero adds, towards zero subtracts)
            long magnitude = bits & long.MaxValue, moved = (v > 0) == up ? magnitude + k : magnitude - k;
            if (moved <= 0 || moved >= 0x7FF0000000000000L)
                return v;
            return BitConverter.Int64BitsToDouble(v < 0 ? moved | long.MinValue : moved);
        }

        /// <summary>
        /// lever 1: whether the tree's value w (bound, and fullBound, the upper bound of the full sum's bound with the same
        /// ray) decides: the full sum then gives a value with this ray (fullBound below its limit 1e-6), the same threshold,
        /// and does not snap (design note section 2). Else the full sum runs as before
        /// </summary>
        internal static bool tree_decides(double w, double bound, double fullBound)
        {
            return Math.Abs(w - (Math.Floor(w) + 0.5)) > bound + 2e-6 && fullBound <= 0.999e-6;
        }

        /// <summary>
        /// Lever 1: the Antipodal value at p (as antipodal_value: grid doubles at the mesh's scale, pm its L1 size, x1, chi,
        /// pointError and directionError) by the tree. A node is taken whole where r &lt; theta d and the cone test passes:
        /// -x1 (the ray's direction) outside the cap of the node's ball seen from p, with the margin eps of the design note.
        /// Its sum is then the chord term S(A_0, A_k) plus the dipole va . (c - p) / d^3 of the closed polygon, with the
        /// remainder 2 Mom / (d - r)^3 and the roundings in the error (it must be below AntipodalTree.MaxRemainder; a group of loops has no chord). A leaf block's segments are today's terms. 0 with
        /// (w, bound), bound covering |w - w*| with every rounding, or 3 where a term fails a test or a norm is out of range:
        /// the full sum then decides. The caller takes w only where |w - h| &gt; bound + 2e-6 (design note section 2)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int antipodal_tree_value(Vector3d p, double pm, Vector3d x1, int chi, Vector3d[] segments, AntipodalTree t,
            double theta, double pointError, double directionError, out double w, out double bound)
        {
            double fullBound;
            return antipodal_tree_value(p, pm, x1, chi, segments, t, theta, pointError, directionError, out w, out bound, out fullBound);
        }

        /// <summary>
        /// as above, and fullBound, an upper bound of the bound the full sum (antipodal_sum) gets with this ray at the exact
        /// point: the leaves' terms with their hypot lowered by twice their tol (the displacement to the exact point), the
        /// node's segments with hypot at least sqrt(2 (1 + cos 2 alpha)) (1 - cos beta) (num^2 + den^2 = 2 (1 + A.B)
        /// (1 + A.x1) (1 + B.x1), beta the smallest angle between -x1 and the cap) and |theta| at most 2 pi per
        /// segment (a principal value of 2 atan2). Where it is at most 1e-6 the full sum gives a value with this ray, so a value of the tree that
        /// decides the threshold decides the full sum's: the caller requires it, so that a piece the full sum leaves
        /// undecided (every ray above its bound) stays undecided (bit-identical)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int antipodal_tree_value(Vector3d p, double pm, Vector3d x1, int chi, Vector3d[] segments, AntipodalTree t,
            double theta, double pointError, double directionError, out double w, out double bound, out double fullBound)
        {
            w = 0.5;
            bound = double.PositiveInfinity;
            fullBound = double.PositiveInfinity;
            double errU = 0, absU = 0;
            int[] stack = antipodalTreeStack ?? (antipodalTreeStack = new int[256]);
            double sum = 0, err = 0, abs = 0, th, te;
            long terms = 0;
            // (the displacement of p: its rounding and pointError, as a distance)
            double delta = 2.3e-16 * pm + pointError;
            double maxRemainder = t.MaxRemainder;
            foreach (int root in t.Roots) {
                int sp = 0;
                stack[sp++] = root;
                while (sp > 0) {
                    int k = stack[--sp];
                    double dx = t.Cx[k] - p.x, dy = t.Cy[k] - p.y, dz = t.Cz[k] - p.z;
                    double dd = dx * dx + dy * dy + dz * dz;
                    if (!(dd >= 1e-200 && dd <= 1e300))
                        return 3;
                    double dn = Math.Sqrt(dd), d = dn * (1 - 1e-15), r = t.R[k];
                    if (r < theta * d) {
                        // (r rounded up, d down; the margin covers the roundings of u and of x1 . u, the displacement of p and of
                        // the points, and exceeds sqrt(2 tol), the angle at which the full sum's "ray through the segment"
                        // test can fire for a segment of the node, with tol bounded for the node)
                        double dr = d - r;
                        double tolNode = 16 * (2 * (2.3e-16 * (pm + t.M1[k]) + pointError) / dr + 1e-15 + directionError);
                        double eps = 1e-12 + 2 * Math.Sqrt(2 * tolNode) + 4 * (2.3e-16 * t.M1[k] + delta) / dr + 2 * directionError;
                        double rd = r / d, cosA = Math.Sqrt(1 - rd * rd);
                        double minusX1U = -(x1.x * dx + x1.y * dy + x1.z * dz) / dn;
                        double dr2 = dr * dr, remainder = 2 * t.Mom[k] / (dr2 * dr);
                        if (minusX1U < cosA - eps && remainder < maxRemainder) {
                            th = te = 0;
                            if (t.Group[k] == false && tree_term(segments[t.Seg[t.Lo[k]]], segments[t.Seg[t.Hi[k] - 1] + 1], p, pm, x1, pointError, directionError, out th, out te) != 0)
                                return 3;
                            // (the full sum's terms of the node's segments: beta, the smallest angle between -x1 and a point
                            // of the cap, with the margin; hypot from below; |theta| of a term at most pi times its side's
                            // angle, at most its length over d - r)
                            double gamma = libm_value(Math.Acos(MathUtil.MinExact(1, minusX1U)), 1), alpha = libm_value(Math.Asin(MathUtil.MinExact(1, rd)), 2);
                            double beta = gamma - alpha - 1e-9 - eps;
                            int nk = t.Hi[k] - t.Lo[k];
                            if (beta > 0) {
                                double hmin = Math.Sqrt(2 * (1 + libm_value(Math.Cos(2 * alpha), 4))) * (1 - libm_value(Math.Cos(beta), 8)) * (1 - 1e-12);
                                double tolU = tolNode * 1.01;
                                // (at the exact point hypot is at least hmin - 2 tol: (num, den) move by at most sqrt 2 tol; the term's
                                // error derivation needs hypot above 2 sqrt 2 tol, so at least 3 tolU here, whatever the gate's
                                // constant; review of #813)
                                errU += hmin > 3 * tolU ? nk * (4 * tolU / (hmin - 2 * tolU) + 2 * PortableAtan2Error) : double.PositiveInfinity;
                            } else
                                errU = double.PositiveInfinity;
                            // (|theta| of any term is at most 2 pi: a principal value of 2 atan2)
                            absU += 2 * Math.PI * nk;
                            double omega = (t.Vx[k] * dx + t.Vy[k] * dy + t.Vz[k] * dz) / (dd * dn);
                            // (the dipole's remainder, the displacement of p and of the points by the Biot-Savart bound of a
                            // closed curve's solid angle, Len / (d - r)^2 per unit, and the roundings of the dipole term)
                            // (va's error times |f| <= 1 / dr^2 per component, sqrt 3 of them; the dipole's roundings: three
                            // products and two sums over dd dn, within 8 u of the sum of their sizes)
                            double e = (remainder + (2 * 2.3e-16 * t.M1[k] + delta) * t.Len[k] / dr2
                                + 1.7320508075688774 * t.VaErr[k] / dr2
                                + (Math.Abs(t.Vx[k] * dx) + Math.Abs(t.Vy[k] * dy) + Math.Abs(t.Vz[k] * dz)) / (dd * dn) * 2e-15) * 1.01;
                            sum += th + omega;
                            abs += Math.Abs(th) + Math.Abs(omega);
                            err += te + 2 * PortableAtan2Error + e;
                            terms += 2;
                            continue;
                        }
                    }
                    if (t.Left[k] >= 0) {
                        stack[sp++] = t.Right[k];
                        stack[sp++] = t.Left[k];
                        continue;
                    }
                    for (int q = t.Lo[k]; q < t.Hi[k]; ++q) {
                        int s = t.Seg[q];
                        double tt, hy;
                        if (tree_term(segments[s], segments[s + 1], p, pm, x1, pointError, directionError, out th, out te, out tt, out hy) != 0)
                            return 3;
                        // (the full sum's term at the exact point: its tol is at most tt, having no pointError or
                        // directionError, and its hypot is within sqrt 2 tt < 2 tt of hy)
                        errU += hy > 3 * tt ? 4 * tt / (hy - 2 * tt) + 2 * PortableAtan2Error : double.PositiveInfinity;
                        absU += Math.Abs(th) + te;
                        sum += th;
                        abs += Math.Abs(th);
                        err += te + 2 * PortableAtan2Error;
                        terms++;
                    }
                }
            }
            err += 2.3e-16 * terms * abs;
            w = chi + sum / MathUtil.FourPI;
            bound = err / MathUtil.FourPI + 2.3e-16 * (abs / MathUtil.FourPI + Math.Abs(w));
            int all = segments.Length / 2;
            fullBound = ((errU + 2.3e-16 * all * absU) / MathUtil.FourPI + 2.3e-16 * (absU / MathUtil.FourPI + Math.Abs(w) + bound)) * 1.01;
            return 0;
        }

        // lever 1: one term of the boundary sum with its error, as antipodal_sum computes it; 3 where any of its tests fails,
        // a norm is out of range or the term is ill-conditioned (tol above 0.005 of hypot): the full sum then decides
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int tree_term(Vector3d sa0, Vector3d sb0, Vector3d p, double pm, Vector3d x1, double pointError, double directionError,
            out double theta, out double termError)
        {
            double tol, hypot;
            return tree_term(sa0, sb0, p, pm, x1, pointError, directionError, out theta, out termError, out tol, out hypot);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int tree_term(Vector3d sa0, Vector3d sb0, Vector3d p, double pm, Vector3d x1, double pointError, double directionError,
            out double theta, out double termError, out double tol, out double hypot)
        {
            theta = 0;
            termError = double.PositiveInfinity;
            tol = hypot = 0;
            Vector3d a = sa0 - p, b = sb0 - p;
            double sa = a.x * a.x + a.y * a.y + a.z * a.z, sb = b.x * b.x + b.y * b.y + b.z * b.z;
            if (!(sa >= 1e-200 && sa <= 1e300 && sb >= 1e-200 && sb <= 1e300))
                return 3;
            double la = Math.Sqrt(sa), lb = Math.Sqrt(sb);
            double ea = (2.3e-16 * (pm + Math.Abs(sa0.x) + Math.Abs(sa0.y) + Math.Abs(sa0.z)) + pointError) / la;
            double eb = (2.3e-16 * (pm + Math.Abs(sb0.x) + Math.Abs(sb0.y) + Math.Abs(sb0.z)) + pointError) / lb;
            tol = 16 * (ea + eb + 1e-15 + directionError);
            if (!(tol < 0.01))
                return 3;
            a /= la;
            b /= lb;
            // (at a displaced point, L2's approximated centroid, the full sum at the exact one must not take its status-1
            // test there either: 1 + a.b moves by at most about tol between the two, so twice tol; review of #813. Since
            // #1587 the full sum's test is |a + b| <= tol, which implies 1 + a.b <= tol (S3 of
            // tools/Z3Pilot/antipodal_segment.py), so this test, kept as it was (the tree's values keep their bits), still
            // refuses wherever the full sum's test fires)
            if (1 + a.Dot(b) <= ((pointError > 0 || directionError > 0) ? 2 * tol : tol))
                return 3;
            double num = a.Dot(b.Cross(x1)), den = 1 + a.Dot(b) + a.Dot(x1) + b.Dot(x1);
            if (Math.Abs(num) <= tol && den <= tol)
                return 3;
            hypot = Math.Sqrt(num * num + den * den);
            if (!(tol <= 0.005 * hypot))
                return 3;
            termError = 4 * tol / hypot;
            theta = 2 * portable_atan2(num, den);
            return 0;
        }

        // the boundary segments of a mesh in grid coordinates (relative to the arrangement's centre, as doubles)
        Vector3d[] antipodal_grid(Vector3d[] segments)
        {
            var g = new Vector3d[segments.Length];
            for (int k = 0; k < segments.Length; ++k)
                g[k] = new Vector3d(ExactPoint3.ToDoubleNearest(arr.GridValue(segments[k].x, 0)), ExactPoint3.ToDoubleNearest(arr.GridValue(segments[k].y, 1)), ExactPoint3.ToDoubleNearest(arr.GridValue(segments[k].z, 2)));
            return g;
        }

        // (#719: the same in grid units times 2^-shift, each coordinate rounded once from its exact value)
        Vector3d[] antipodal_grid(Vector3d[] segments, int shift)
        {
            var g = new Vector3d[segments.Length];
            for (int k = 0; k < segments.Length; ++k)
                g[k] = new Vector3d(ExactPoint3.ToDouble(arr.GridValue(segments[k].x, 0), BigInteger.One, -shift),
                    ExactPoint3.ToDouble(arr.GridValue(segments[k].y, 1), BigInteger.One, -shift),
                    ExactPoint3.ToDouble(arr.GridValue(segments[k].z, 2), BigInteger.One, -shift));
            return g;
        }
    }
}
