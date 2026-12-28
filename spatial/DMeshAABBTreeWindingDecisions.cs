// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
#if NET8_0_OR_GREATER
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
#endif

namespace g3
{
    // What a caller of FastWindingNumber does with the value (a comparison, a stored float), three to four times faster and with the same outcome bit for bit (#2429). Near a triangle most of the
    // time of a query goes into one correctly rounded atan2 per exact term, about 1,000 of them. A term is the angle of the complex number (bottom, top) of MathUtil.TriSolidAngle: here these numbers
    // are multiplied, the full turns counted, and one atan2 per lane is taken at the end. The sum differs from FastWindingNumber's in the last digits, by less than a proven bound; where that could
    // matter, FastWindingNumber decides. Bound and proof: docs/internal/design/FAST_WINDING_DECISIONS.md
    public partial class DMeshAABBTree3
    {
        /// <summary> (tests) FastWindingFor and FastWindingFloat always take FastWindingNumber </summary>
        [ThreadStatic] internal static bool WindingDecisionsOff;

        /// <summary>
        /// a number that compares with t and -t (greater, less, equal) as FastWindingNumber(p) does, and with t2, -t2, t3 and -t3 where they are given. For comparisons only: its value can differ in the last digits
        /// </summary>
        internal double FastWindingFor(Vector3d p, double t, double t2 = double.NaN, double t3 = double.NaN)
        {
#if NET8_0_OR_GREATER
            double w = decided_winding(ref p, out double error);
            double a = Math.Abs(w);
            if (error < double.PositiveInfinity && Math.Abs(a - Math.Abs(t)) > error && !(Math.Abs(a - Math.Abs(t2)) <= error) && !(Math.Abs(a - Math.Abs(t3)) <= error))
                return w;
#endif
            return FastWindingNumber(p);
        }

        /// <summary>
        /// a number that compares with t and t2 as FastWindingNumber(p) does, and that minus less compares with them as FastWindingNumber(p) - less does. For comparisons only
        /// </summary>
        internal double FastWindingBetween(Vector3d p, double t, double t2, double less)
        {
#if NET8_0_OR_GREATER
            double w = decided_winding(ref p, out double error);
            // (the difference is rounded, by less than 1e-15 of its terms)
            error += 1e-15 * (Math.Abs(w) + Math.Abs(less) + 1);
            if (error < double.PositiveInfinity && Math.Abs(w - t) > error && Math.Abs(w - t2) > error && Math.Abs(w - less - t) > error && Math.Abs(w - less - t2) > error)
                return w;
#endif
            return FastWindingNumber(p);
        }

        /// <summary> (float)FastWindingNumber(p), bit for bit </summary>
        internal float FastWindingFloat(Vector3d p)
        {
#if NET8_0_OR_GREATER
            double w = decided_winding(ref p, out double error);
            float low = (float)(w - error);
            // (0 and -0 are equal, but not the same)
            if (low == (float)(w + error) && low != 0)
                return low;
#endif
            return (float)FastWindingNumber(p);
        }

        /// <summary>
        /// the winding number up to error, which is proven: FastWindingNumberWithBound's bound for the boxes it takes as a whole, and that of the last digits. Infinite where this sum is not computed, as
        /// at a point on a triangle; FastWindingNumberWithBound has an answer there. EnsureFastWindingBoundCache comes first
        /// </summary>
        internal double FastWindingWithin(Vector3d p, out double error)
        {
#if NET8_0_OR_GREATER
            var sums = new BoundSums();
            // (as FastWindingNumberWithBound: no bound below 2, and none for padded boxes)
            if (fast_winding_bound_cache != null && fast_winding_flat_padded == false && FWNBeta >= 2 && double.IsInfinity(FWNBeta) == false) {
                double w = decided_winding(ref p, out error, ref sums, true);
                if (error < double.PositiveInfinity)
                    error += combine_certified_bound(w, sums.T3, sums.AbsT3, sums.B4);
                return w;
            }
#endif
            error = double.PositiveInfinity;
            return 0;
        }

        /// <summary> (tests) the fast sum at p, and the bound of its distance from FastWindingNumber(p); infinite where it is not computed (always on targets without it) </summary>
        internal double FastWindingSumForTests(Vector3d p, out double error)
        {
#if NET8_0_OR_GREATER
            return decided_winding(ref p, out error);
#else
            error = double.PositiveInfinity;
            return 0;
#endif
        }

#if NET8_0_OR_GREATER
        // the boxes in the order of the traversal (a box, then the boxes below it), the order of the triangles in fast_winding_corners too
        sealed class WindingRuns
        {
            public FWNInfo[] Cache;     // (of which these are)
            public double Beta;
            public Node[] Nodes;
            public Far[] Fars;          // (only of the boxes that have an expansion)
            public double[][] Corners;  // (fast_winding_corners)
            public double MaxCoordinate;
            public int Additions;       // the longest chain of additions in FastWindingNumber
        }
        struct Node
        {
            public double CX, CY, CZ;
            // squared distance from the centre: above High the expansion is taken, below Low it is not, between them FastWindingNumber's own test decides
            public double Low, High;
            // the next box after this one and all below it; the triangles of a leaf (else Start is -1, and End the place of the box in Fars, or -1)
            public int Skip, Start, End, Box;
        }
        struct Far
        {
            public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
            public double X, Y, Z, XX, YY, ZZ, XY, XZ, YZ, Trace;
            public double Largest;      // a bound of the sum of the absolute values of the parts of the expansion, wherever it is taken
        }
        volatile WindingRuns winding_runs;
        int winding_run_queries;
        readonly object winding_runs_lock = new object();

        // (of eval_box_octupole_and_bound over the boxes taken as a whole)
        struct BoundSums { public double T3, AbsT3, B4; }

        // the fast sum, and how far it can be from FastWindingNumber(p) (infinite: not computed)
        double decided_winding(ref Vector3d p, out double error)
        {
            var sums = new BoundSums();
            return decided_winding(ref p, out error, ref sums, false);
        }

        // withBound: also what the bound against the true winding number needs of the boxes taken as a whole
        double decided_winding(ref Vector3d p, out double error, ref BoundSums sums, bool withBound)
        {
            error = double.PositiveInfinity;
            if (WindingDecisionsOff || TriangleFilterF != null || FastWindingForceScalar || FastWindingLeafKernel.Available == false || FWNApproxOrder != 2 || !(FWNBeta >= 0))
                return 0;
            // (first: this timestamp is written last when another thread computes the expansions again, and the arrays below may be built only from finished ones)
            if (fast_winding_cache_timestamp != mesh.ShapeTimestamp || mesh_timestamp != mesh.ShapeTimestamp)
                return 0;
            WindingRuns runs = winding_runs;
            if (runs == null || runs.Cache != FastWindingCache || runs.Beta != FWNBeta) {
                // (worth it only for a tree that is asked often. The count is not exact when several threads ask, it decides only when the arrays are built)
                if (FastWindingCache == null || ++winding_run_queries < 32 + mesh.TriangleCount / 1024)
                    return 0;
                runs = build_winding_runs();
            }
            if (runs == null || runs.Nodes == null)
                return 0;
            double reach = 8 * runs.MaxCoordinate;
            if (!(Math.Abs(p.x) <= reach && Math.Abs(p.y) <= reach && Math.Abs(p.z) <= reach))
                return 0;

            Node[] nodes = runs.Nodes;
            FastWindingLeafKernel.Product z = FastWindingLeafKernel.Product.One();
            double far = 0, largest = 0;
            int fars = 0, exact = 0, start = 0, end = 0;
            for (int i = 0; i < nodes.Length; ) {
                ref Node n = ref nodes[i];
                double dx = p.x - n.CX, dy = p.y - n.CY, dz = p.z - n.CZ, d2 = dx * dx + dy * dy + dz * dz;
                if (d2 >= n.Low) {
                    if (d2 <= n.High && takes_expansion(n.Box, ref p, out bool tiny) == false) {
                        if (tiny)
                            return 0;
                    } else {
                        ref Far f = ref runs.Fars[n.End];
                        if ((f.MinX <= p.x && f.MinY <= p.y && f.MinZ <= p.z && f.MaxX >= p.x && f.MaxY >= p.y && f.MaxZ >= p.z) == false) {
                            // -o.d / r^3 + trace(M) / r^3 - 3 d.M.d / r^5, without the factor 1 / 4 pi
                            double inv2 = 1 / d2, m = f.XX * dx * dx + f.YY * dy * dy + f.ZZ * dz * dz + f.XY * dx * dy + f.XZ * dx * dz + f.YZ * dy * dz;
                            far += inv2 * Math.Sqrt(inv2) * (f.Trace - (f.X * dx + f.Y * dy + f.Z * dz) - 3 * inv2 * m);
                            largest += f.Largest;
                            ++fars;
                            if (withBound) {
                                eval_box_octupole_and_bound(n.Box, -dx, -dy, -dz, Math.Sqrt(d2), out double t3, out double b4);
                                sums.T3 += t3;
                                sums.AbsT3 += Math.Abs(t3);
                                sums.B4 += b4;
                            }
                            i = n.Skip;
                            continue;
                        }
                    }
                }
                if (n.Start >= 0) {
                    if (n.Start != end) {
                        FastWindingLeafKernel.Multiply(runs.Corners, start, end, ref p, ref z);
                        exact += end - start;
                        start = n.Start;
                    }
                    end = n.End;
                }
                ++i;
            }
            FastWindingLeafKernel.Multiply(runs.Corners, start, end, ref p, ref z);
            exact += end - start;
            if (z.IsBad)
                return 0;
            error = 1.2e-16 * (200.0 + runs.Additions + fars) * (0.5 * exact + largest + 1);
            return far / MathUtil.FourPI + z.Turns();
        }

        // FastWindingNumber's test for the expansion of a box, without that for a point in the box. tiny: the distance is one where the terms of the fast sum could leave the range of a double
        bool takes_expansion(int iBox, ref Vector3d p, out bool tiny)
        {
            tiny = false;
            if (can_use_fast_winding_cache(iBox, ref p) == false)
                return false;
            Vector3d d = p - FastWindingCache[fast_winding_slot[iBox]].Center;
            tiny = d.LengthSquared < SmallestDistance;
            return tiny == false;
        }
        const double SmallestDistance = 1e-110;

        WindingRuns build_winding_runs()
        {
            bool taken = false;
            try {
                // (never block concurrent callers while one thread builds the flat decision arrays: racing callers fall back to FastWindingNumber)
                System.Threading.Monitor.TryEnter(winding_runs_lock, ref taken);
                if (!taken)
                    return null;
                WindingRuns runs = winding_runs;
                if (runs != null && runs.Cache == FastWindingCache && runs.Beta == FWNBeta)
                    return runs;
                runs = new WindingRuns { Cache = FastWindingCache, Beta = FWNBeta };
                AxisAlignedBox3d bounds = get_boxd(root_index);
                runs.MaxCoordinate = Math.Max(Math.Max(Math.Max(Math.Abs(bounds.Min.x), Math.Abs(bounds.Min.y)), Math.Max(Math.Abs(bounds.Min.z), Math.Abs(bounds.Max.x))), Math.Max(Math.Abs(bounds.Max.y), Math.Abs(bounds.Max.z)));
                // (2^95: the coordinates relative to a point in reach stay below 2^100, where MathUtil.TriSolidAngle starts to rescale)
                if (runs.MaxCoordinate <= 3.9614081257132169e28 && fast_winding_flat != null && fast_winding_flat_padded == fast_winding_pads_boxes()) {
                    var nodes = new Node[fast_winding_boxes];
                    runs.Fars = new Far[FastWindingCache.Length];
                    runs.Corners = fast_winding_corners;
                    int boxes = 0, fars = 0;
                    add_winding_run(root_index, 0, runs, nodes, ref boxes, ref fars);
                    runs.Nodes = nodes;
                }
                winding_runs = runs;
                return runs;
            } finally {
                if (taken)
                    System.Threading.Monitor.Exit(winding_runs_lock);
            }
        }

        void add_winding_run(int iBox, int additions, WindingRuns runs, Node[] nodes, ref int boxes, ref int fars)
        {
            int me = boxes++;
            FWFlatBox flat = fast_winding_flat[iBox];
            var n = new Node { CX = flat.CX, CY = flat.CY, CZ = flat.CZ, Low = double.PositiveInfinity, High = double.PositiveInfinity, Start = -1, End = -1, Box = iBox };
            if (flat.Cached) {       // (never the root, and never a leaf)
                var f = new Far { MinX = flat.MinX, MinY = flat.MinY, MinZ = flat.MinZ, MaxX = flat.MaxX, MaxY = flat.MaxY, MaxZ = flat.MaxZ };
                double near = FWNBeta * flat.R, reach = near + 3.552713678800501e-15 * 9 * runs.MaxCoordinate;
                n.Low = near * near * (1 - 1e-12);
                n.High = Math.Max(reach * reach * (1 + 1e-12), SmallestDistance);
                Vector3d o = FastWindingCache[fast_winding_slot[iBox]].Order1Vec;
                Matrix3d m = FastWindingCache[fast_winding_slot[iBox]].Order2Mat;
                f.X = o.x; f.Y = o.y; f.Z = o.z;
                f.XX = m.Row0.x; f.YY = m.Row1.y; f.ZZ = m.Row2.z;
                f.XY = m.Row0.y + m.Row1.x; f.XZ = m.Row0.z + m.Row2.x; f.YZ = m.Row1.z + m.Row2.y;
                f.Trace = f.XX + f.YY + f.ZZ;
                double sum = m.Row0.Abs.Dot(Vector3d.One) + m.Row1.Abs.Dot(Vector3d.One) + m.Row2.Abs.Dot(Vector3d.One);
                f.Largest = (o.Length == 0 ? 0 : o.Length / (near * near)) + (sum == 0 ? 0 : 4 * sum / (near * near * near));
                n.End = fars;
                runs.Fars[fars++] = f;
            }
            int idx = fast_winding_flat_to_index[iBox];
            int[] list = fast_winding_flat_index_list;
            if (idx < triangles_end) {
                n.Start = fast_winding_leaf_start[iBox];
                n.End = n.Start + list[idx];
                runs.Additions = Math.Max(runs.Additions, additions + list[idx]);
            } else if (list[idx] < 0) {
                add_winding_run(-list[idx] - 1, additions + 1, runs, nodes, ref boxes, ref fars);
            } else {
                add_winding_run(list[idx] - 1, additions + 2, runs, nodes, ref boxes, ref fars);
                add_winding_run(list[idx + 1] - 1, additions + 2, runs, nodes, ref boxes, ref fars);
            }
            n.Skip = boxes;
            nodes[me] = n;
        }
#endif
    }
}
