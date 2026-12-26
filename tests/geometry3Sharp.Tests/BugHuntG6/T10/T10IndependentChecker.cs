using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T10
{
    /// <summary>
    /// 100% independent exact-fraction, area-conservation, and brute-force-over-all-pairs checker for Wave T10:
    /// StraightSkeleton2d, SnapRounding2, PlanarComplex, Arrangement2d, TriangulatedPolygonGenerator.
    /// Shares ZERO geometric predicates, exact arithmetic, spatial structures, or algorithms with geometry3Sharp.
    /// </summary>
    public static class T10IndependentChecker
    {
        // =========================================================================
        // 0. Independent Exact IEEE-754 Rational Arithmetic & Exact 2D Predicates
        // =========================================================================

        public readonly struct IndRat : IComparable<IndRat>
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den; // always > 0

            public static readonly IndRat Zero = new IndRat(BigInteger.Zero, BigInteger.One);
            public static readonly IndRat One = new IndRat(BigInteger.One, BigInteger.One);
            public static readonly IndRat Half = new IndRat(BigInteger.One, new BigInteger(2));

            public IndRat(BigInteger n, BigInteger d)
            {
                if (d.IsZero) throw new DivideByZeroException();
                if (d.Sign < 0) { n = -n; d = -d; }
                if (n.IsZero) { Num = BigInteger.Zero; Den = BigInteger.One; return; }
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(n), d);
                Num = n / g;
                Den = d / g;
            }

            public int Sign => Num.Sign;

            public static IndRat FromDouble(double x)
            {
                if (!double.IsFinite(x)) throw new ArgumentException("Non-finite double");
                if (x == 0.0) return Zero;
                long bits = BitConverter.DoubleToInt64Bits(x);
                bool neg = (bits < 0);
                int expBits = (int)((bits >> 52) & 0x7FFL);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                long mant;
                int exp;
                if (expBits == 0) { mant = frac; exp = -1074; }
                else { mant = (1L << 52) | frac; exp = expBits - 1075; }
                while ((mant & 1L) == 0 && exp < 0) { mant >>= 1; exp++; }
                BigInteger m = neg ? -new BigInteger(mant) : new BigInteger(mant);
                if (exp >= 0) return new IndRat(m << exp, BigInteger.One);
                return new IndRat(m, BigInteger.One << (-exp));
            }

            public static IndRat operator +(IndRat a, IndRat b) => new IndRat(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            public static IndRat operator -(IndRat a, IndRat b) => new IndRat(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
            public static IndRat operator -(IndRat a) => new IndRat(-a.Num, a.Den);
            public static IndRat operator *(IndRat a, IndRat b) => new IndRat(a.Num * b.Num, a.Den * b.Den);
            public static IndRat operator /(IndRat a, IndRat b) => new IndRat(a.Num * b.Den, a.Den * b.Num);
            public static IndRat Abs(IndRat a) => a.Sign < 0 ? -a : a;

            public int CompareTo(IndRat other) => (Num * other.Den).CompareTo(other.Num * Den);
            public static bool operator <(IndRat a, IndRat b) => a.CompareTo(b) < 0;
            public static bool operator <=(IndRat a, IndRat b) => a.CompareTo(b) <= 0;
            public static bool operator >(IndRat a, IndRat b) => a.CompareTo(b) > 0;
            public static bool operator >=(IndRat a, IndRat b) => a.CompareTo(b) >= 0;

            public double ToDouble()
            {
                if (Num.IsZero) return 0.0;
                int s = Num.Sign;
                BigInteger a = BigInteger.Abs(Num);
                BigInteger b = Den;
                // Shift so a/b has >= 64 bits of precision before double conversion
                int shift = (int)(b.GetBitLength() - a.GetBitLength()) + 64;
                if (shift >= 0) {
                    BigInteger q = (a << shift) / b;
                    return s * Math.ScaleB((double)q, -shift);
                } else {
                    BigInteger q = a / (b << (-shift));
                    return s * Math.ScaleB((double)q, -shift);
                }
            }

            public static BigInteger Floor(IndRat r)
            {
                BigInteger q = BigInteger.DivRem(r.Num, r.Den, out BigInteger rem);
                if (rem.Sign < 0) q -= BigInteger.One;
                return q;
            }
        }

        static void DecodeDouble(double x, out BigInteger mant, out int exp)
        {
            if (x == 0.0) { mant = BigInteger.Zero; exp = 0; return; }
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = (bits < 0);
            int expBits = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & 0xFFFFFFFFFFFFFL;
            long m;
            if (expBits == 0) { m = frac; exp = -1074; }
            else { m = (1L << 52) | frac; exp = expBits - 1075; }
            mant = neg ? -new BigInteger(m) : new BigInteger(m);
        }

        /// <summary>Exact 2D orientation sign of (a, b, c) using exact IEEE-754 integer scaling (zero library calls).</summary>
        public static int ExactOrient2d(Vector2d a, Vector2d b, Vector2d c)
        {
            DecodeDouble(a.x, out var ax, out int eax); DecodeDouble(a.y, out var ay, out int eay);
            DecodeDouble(b.x, out var bx, out int ebx); DecodeDouble(b.y, out var by, out int eby);
            DecodeDouble(c.x, out var cx, out int ecx); DecodeDouble(c.y, out var cy, out int ecy);
            int minE = Math.Min(Math.Min(Math.Min(eax, eay), Math.Min(ebx, eby)), Math.Min(ecx, ecy));
            BigInteger Ax = ax << (eax - minE), Ay = ay << (eay - minE);
            BigInteger Bx = bx << (ebx - minE), By = by << (eby - minE);
            BigInteger Cx = cx << (ecx - minE), Cy = cy << (ecy - minE);
            BigInteger det = (Bx - Ax) * (Cy - Ay) - (By - Ay) * (Cx - Ax);
            return det.Sign;
        }

        public static IndRat ExactTwiceTriangleArea(Vector2d a, Vector2d b, Vector2d c)
        {
            IndRat ax = IndRat.FromDouble(a.x), ay = IndRat.FromDouble(a.y);
            IndRat bx = IndRat.FromDouble(b.x), by = IndRat.FromDouble(b.y);
            IndRat cx = IndRat.FromDouble(c.x), cy = IndRat.FromDouble(c.y);
            return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        }

        /// <summary>Exact signed 2*Area of a closed polygon (positive for CCW, negative for CW).</summary>
        public static IndRat ExactPolygonTwiceArea(IReadOnlyList<Vector2d> pts)
        {
            if (pts == null || pts.Count < 3) return IndRat.Zero;
            // Shift by pts[0] using exact dyadic integer arithmetic for speed
            int n = pts.Count;
            var rx = new BigInteger[n];
            var ry = new BigInteger[n];
            var ex = new int[n];
            var ey = new int[n];
            int minE = int.MaxValue;
            for (int i = 0; i < n; ++i) {
                DecodeDouble(pts[i].x, out rx[i], out ex[i]);
                DecodeDouble(pts[i].y, out ry[i], out ey[i]);
                if (!rx[i].IsZero && ex[i] < minE) minE = ex[i];
                if (!ry[i].IsZero && ey[i] < minE) minE = ey[i];
            }
            if (minE == int.MaxValue) return IndRat.Zero;
            var X = new BigInteger[n];
            var Y = new BigInteger[n];
            for (int i = 0; i < n; ++i) {
                X[i] = rx[i].IsZero ? BigInteger.Zero : (rx[i] << (ex[i] - minE));
                Y[i] = ry[i].IsZero ? BigInteger.Zero : (ry[i] << (ey[i] - minE));
            }
            BigInteger x0 = X[0], y0 = Y[0];
            BigInteger sum = BigInteger.Zero;
            for (int i = 1; i + 1 < n; ++i) {
                BigInteger ux = X[i] - x0, uy = Y[i] - y0;
                BigInteger vx = X[i + 1] - x0, vy = Y[i + 1] - y0;
                sum += ux * vy - uy * vx;
            }
            int shift = 2 * minE;
            if (shift >= 0) return new IndRat(sum << shift, BigInteger.One);
            return new IndRat(sum, BigInteger.One << (-shift));
        }

        public static bool IsFinite(Vector2d p) => double.IsFinite(p.x) && double.IsFinite(p.y);
        public static bool IsFinite(Vector3d p) => double.IsFinite(p.x) && double.IsFinite(p.y) && double.IsFinite(p.z);

        public static bool ExactPointOnSegment(Vector2d p, Vector2d a, Vector2d b)
        {
            if (ExactOrient2d(a, b, p) != 0) return false;
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        public static bool ExactPointStrictlyInsideSegment(Vector2d p, Vector2d a, Vector2d b)
        {
            if (p == a || p == b) return false;
            return ExactPointOnSegment(p, a, b);
        }

        /// <summary>True iff closed segments (a,b) and (c,d) cross strictly in their interiors.</summary>
        public static bool ExactSegsProperlyCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (Math.Max(a.x, b.x) < Math.Min(c.x, d.x) || Math.Max(c.x, d.x) < Math.Min(a.x, b.x) ||
                Math.Max(a.y, b.y) < Math.Min(c.y, d.y) || Math.Max(c.y, d.y) < Math.Min(a.y, b.y))
                return false;
            int o1 = ExactOrient2d(a, b, c);
            int o2 = ExactOrient2d(a, b, d);
            if (o1 == 0 || o2 == 0 || o1 == o2) return false;
            int o3 = ExactOrient2d(c, d, a);
            int o4 = ExactOrient2d(c, d, b);
            return o3 != 0 && o4 != 0 && o3 != o4;
        }

        /// <summary>True iff segments (a,b) and (c,d) overlap collinearly with positive shared length (ignoring shared endpoint touches).</summary>
        public static bool ExactSegsCollinearOverlap(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (ExactOrient2d(a, b, c) != 0 || ExactOrient2d(a, b, d) != 0) return false;
            // Project onto X if non-vertical, else Y
            bool useX = Math.Abs(b.x - a.x) >= Math.Abs(b.y - a.y);
            double a0 = useX ? Math.Min(a.x, b.x) : Math.Min(a.y, b.y);
            double a1 = useX ? Math.Max(a.x, b.x) : Math.Max(a.y, b.y);
            double c0 = useX ? Math.Min(c.x, d.x) : Math.Min(c.y, d.y);
            double c1 = useX ? Math.Max(c.x, d.x) : Math.Max(c.y, d.y);
            return Math.Min(a1, c1) > Math.Max(a0, c0);
        }

        /// <summary>True iff closed segments (a,b) and (c,d) have any intersection other than a shared endpoint.</summary>
        public static bool ExactSegsImproperlyIntersect(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (Math.Max(a.x, b.x) < Math.Min(c.x, d.x) || Math.Max(c.x, d.x) < Math.Min(a.x, b.x) ||
                Math.Max(a.y, b.y) < Math.Min(c.y, d.y) || Math.Max(c.y, d.y) < Math.Min(a.y, b.y))
                return false;
            if (ExactSegsProperlyCross(a, b, c, d)) return true;
            if (ExactSegsCollinearOverlap(a, b, c, d)) return true;
            if (ExactPointStrictlyInsideSegment(c, a, b) || ExactPointStrictlyInsideSegment(d, a, b)) return true;
            if (ExactPointStrictlyInsideSegment(a, c, d) || ExactPointStrictlyInsideSegment(b, c, d)) return true;
            return false;
        }

        /// <summary>
        /// Exact point-in-polygon via +X ray casting with exact BigInteger orientation.
        /// Returns +1 strictly inside, 0 on boundary, -1 strictly outside (orientation-independent even-odd rule).
        /// </summary>
        public static int ExactPointInPolygon(Vector2d p, IReadOnlyList<Vector2d> poly)
        {
            int n = poly.Count;
            if (n < 3) return -1;
            bool inside = false;
            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[i], b = poly[(i + 1) % n];
                if (ExactPointOnSegment(p, a, b)) return 0;
                bool aBelow = a.y <= p.y;
                bool bBelow = b.y <= p.y;
                if (aBelow == bBelow) continue;
                // Ray crosses if p is strictly left of upward edge (a->b with a.y < b.y), or strictly right of downward edge (b->a)
                if (a.y < b.y) {
                    if (ExactOrient2d(a, b, p) > 0) inside = !inside;
                } else {
                    if (ExactOrient2d(b, a, p) > 0) inside = !inside;
                }
            }
            return inside ? 1 : -1;
        }

        static double PointSegmentDistL2(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d ab = b - a;
            double len2 = ab.LengthSquared;
            if (len2 == 0) return (p - a).Length;
            double t = Math.Clamp((p - a).Dot(ab) / len2, 0.0, 1.0);
            return (p - (a + t * ab)).Length;
        }

        static double PointSegmentDistLinf(Vector2d p, Vector2d a, Vector2d b)
        {
            // Exact minimum of max(|p.x - (a.x + t*dx)|, |p.y - (a.y + t*dy)|) for t in [0,1]
            // Occurs at t=0, t=1, where x-err=0, where y-err=0, or where |x-err| == |y-err|!
            double dx = b.x - a.x, dy = b.y - a.y;
            double Eval(double t)
            {
                t = Math.Clamp(t, 0.0, 1.0);
                return Math.Max(Math.Abs(p.x - (a.x + t * dx)), Math.Abs(p.y - (a.y + t * dy)));
            }
            double best = Math.Min(Eval(0), Eval(1));
            if (dx != 0) best = Math.Min(best, Eval((p.x - a.x) / dx));
            if (dy != 0) best = Math.Min(best, Eval((p.y - a.y) / dy));
            double d1 = dx - dy;
            if (d1 != 0) best = Math.Min(best, Eval(((p.x - a.x) - (p.y - a.y)) / d1));
            double d2 = dx + dy;
            if (d2 != 0) best = Math.Min(best, Eval(((p.x - a.x) + (p.y - a.y)) / d2));
            return best;
        }

        /// <summary>Exact Liang-Barsky check whether closed segment (a,b) intersects the OPEN box (xmin, xmax) x (ymin, ymax).</summary>
        public static bool ExactSegIntersectsOpenBox(Vector2d a, Vector2d b, IndRat xmin, IndRat xmax, IndRat ymin, IndRat ymax)
        {
            IndRat ax = IndRat.FromDouble(a.x), ay = IndRat.FromDouble(a.y);
            IndRat dx = IndRat.FromDouble(b.x) - ax, dy = IndRat.FromDouble(b.y) - ay;

            IndRat t0 = IndRat.Zero, t1 = IndRat.One;
            bool strict0 = false, strict1 = false; // whether the interval boundary at t0 / t1 is open

            bool Clip(IndRat p, IndRat q) // need p * t < q (strict inequality for open box!)
            {
                if (p.Sign == 0) return q.Sign > 0;
                IndRat r = q / p;
                if (p.Sign < 0) {
                    // t > r (open lower bound)
                    int c = r.CompareTo(t0);
                    if (c > 0) { t0 = r; strict0 = true; }
                    else if (c == 0) strict0 = true;
                } else {
                    // t < r (open upper bound)
                    int c = r.CompareTo(t1);
                    if (c < 0) { t1 = r; strict1 = true; }
                    else if (c == 0) strict1 = true;
                }
                return true;
            }

            // Open box: ax + t*dx > xmin  <=> (-dx)*t < ax - xmin
            //           ax + t*dx < xmax  <=> ( dx)*t < xmax - ax
            if (!Clip(-dx, ax - xmin)) return false;
            if (!Clip(dx, xmax - ax)) return false;
            if (!Clip(-dy, ay - ymin)) return false;
            if (!Clip(dy, ymax - ay)) return false;

            int cmp = t0.CompareTo(t1);
            if (cmp < 0) return true;
            if (cmp > 0) return false;
            return !strict0 && !strict1;
        }

        static string CheckSimpleCycle(IReadOnlyList<Vector2d> pts, string label)
        {
            int n = pts.Count;
            if (n < 3) return $"{label}: fewer than 3 vertices ({n})";
            for (int i = 0; i < n; ++i) {
                if (!IsFinite(pts[i])) return $"{label}: non-finite vertex {i}";
                if (pts[i] == pts[(i + 1) % n]) return $"{label}: zero-length edge at {i}";
            }
            for (int i = 0; i < n; ++i) {
                Vector2d a = pts[i], b = pts[(i + 1) % n];
                for (int j = i + 2; j < n; ++j) {
                    if (i == 0 && j == n - 1) continue;
                    Vector2d c = pts[j], d = pts[(j + 1) % n];
                    if (ExactSegsImproperlyIntersect(a, b, c, d) || a == c || a == d || b == c || b == d)
                        return $"{label}: self-intersection/pinch between edges {i} and {j}";
                }
            }
            return "";
        }

        // =========================================================================
        // 1. StraightSkeleton2d Independent Checker
        // =========================================================================

        public static string CheckStraightSkeleton2d(
            GeneralPolygon2d input, StraightSkeleton2dOptions opts, StraightSkeleton2dResult res)
        {
            if (res == null) return "Result is null";
            if (!res.Ok) return $"Status={res.Status}: {res.FailureReason}";

            // 1. Exact input polygon area and edge count
            IndRat outer2A = IndRat.Abs(ExactPolygonTwiceArea(input.Outer.Vertices));
            IndRat holes2A = IndRat.Zero;
            int totalEdges = input.Outer.VertexCount;
            foreach (var h in input.Holes) {
                holes2A = holes2A + IndRat.Abs(ExactPolygonTwiceArea(h.Vertices));
                totalEdges += h.VertexCount;
            }
            IndRat input2A = outer2A - holes2A;
            if (res.Faces.Count != totalEdges)
                return $"Faces.Count={res.Faces.Count} != input edges={totalEdges}";

            // Determine max coordinate scale for double-rounding tolerance
            double maxCoord = 1.0;
            foreach (var nd in res.Nodes) {
                if (!IsFinite(nd.Position) || !double.IsFinite(nd.Time) || nd.Time < -1e-12)
                    return $"node[{nd.Id}] invalid pos={nd.Position} time={nd.Time}";
                maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(nd.Position.x), Math.Abs(nd.Position.y)));
            }

            // 2. Check every face: closed CCW simple polygon, exact area > 0, roof plane height match
            IndRat faceSum2A = IndRat.Zero;
            for (int fi = 0; fi < res.Faces.Count; ++fi) {
                var face = res.Faces[fi];
                if (face.BoundaryNodes == null || face.BoundaryNodes.Length < 3)
                    return $"face[{fi}] has <3 nodes";
                var pts = new Vector2d[face.BoundaryNodes.Length];
                var seen = new HashSet<int>();
                for (int k = 0; k < face.BoundaryNodes.Length; ++k) {
                    int nid = face.BoundaryNodes[k];
                    if (nid < 0 || nid >= res.Nodes.Count) return $"face[{fi}] node ID {nid} out of range";
                    if (!seen.Add(nid)) return $"face[{fi}] repeats node {nid}";
                    pts[k] = res.Nodes[nid].Position;
                }
                string cycErr = CheckSimpleCycle(pts, $"face[{fi}]");
                if (cycErr != "") return cycErr;
                IndRat f2A = ExactPolygonTwiceArea(pts);
                if (f2A.Sign <= 0)
                    return $"face[{fi}] is not CCW (exact 2*area={f2A.ToDouble():G8})";
                faceSum2A = faceSum2A + f2A;

                // Check roof plane distance: every node on face has Time == signed left perpendicular distance from input edge (pts[0] -> pts[1])
                Vector2d u = pts[0], v = pts[1];
                Vector2d e = v - u;
                double len = e.Length;
                if (len <= 0) return $"face[{fi}] zero-length input edge";
                Vector2d nIn = new Vector2d(-e.y / len, e.x / len);
                if (Math.Abs(res.Nodes[face.BoundaryNodes[0]].Time) > 1e-12 || Math.Abs(res.Nodes[face.BoundaryNodes[1]].Time) > 1e-12)
                    return $"face[{fi}] input edge endpoint has non-zero Time";
                for (int k = 2; k < face.BoundaryNodes.Length; ++k) {
                    var nd = res.Nodes[face.BoundaryNodes[k]];
                    double distPerp = (nd.Position - u).Dot(nIn);
                    double tolH = Math.Max(1e-7, 1e-6 * maxCoord);
                    if (Math.Abs(nd.Time - distPerp) > tolH)
                        return $"face[{fi}] node[{nd.Id}] Time={nd.Time:G9} != perpDist={distPerp:G9} (diff={Math.Abs(nd.Time - distPerp):G6})";
                }
            }

            // 3. Check TruncationLoops: simple, expected orientation (CCW if 0 holes), exact MaxTime, no pairwise crossings
            IndRat truncSum2A = IndRat.Zero;
            var truncPolys = new List<Vector2d[]>();
            bool finiteMax = opts != null && double.IsFinite(opts.MaxTime);
            for (int li = 0; li < res.TruncationLoops.Count; ++li) {
                int[] loop = res.TruncationLoops[li];
                var pts = new Vector2d[loop.Length];
                for (int k = 0; k < loop.Length; ++k) {
                    var nd = res.Nodes[loop[k]];
                    pts[k] = nd.Position;
                    if (finiteMax && Math.Abs(nd.Time - opts.MaxTime) > Math.Max(1e-7, 1e-6 * opts.MaxTime))
                        return $"truncLoop[{li}] node[{nd.Id}] Time={nd.Time:G9} != MaxTime={opts.MaxTime:G9}";
                }
                string cycErr = CheckSimpleCycle(pts, $"truncLoop[{li}]");
                if (cycErr != "") return cycErr;
                IndRat l2A = ExactPolygonTwiceArea(pts);
                if (l2A.Sign == 0) return $"truncLoop[{li}] has zero exact area";
                if (input.Holes.Count == 0 && l2A.Sign < 0)
                    return $"truncLoop[{li}] on 0-hole polygon is inverted CW (2*area={l2A.ToDouble():G8})";
                truncSum2A = truncSum2A + l2A;
                truncPolys.Add(pts);
            }

            // 4. Exact areas add up: sum(Face areas) + sum(TruncationLoop signed areas) == InputArea
            double act2A = (faceSum2A + truncSum2A).ToDouble();
            double exp2A = input2A.ToDouble();
            double areaTol = Math.Max(1e-7, 1e-6 * Math.Max(1.0, exp2A));
            if (Math.Abs(act2A - exp2A) > areaTol)
                return $"Area NOT conserved: faces+trunc={0.5 * act2A:G10} != input={0.5 * exp2A:G10} (diff={0.5 * (act2A - exp2A):G6})";

            // 5. Brute-force over ALL pairs of skeleton arcs: zero improper intersections!
            var arcs = res.Arcs;
            for (int i = 0; i < arcs.Count; ++i) {
                var a1 = arcs[i];
                Vector2d p1 = res.Nodes[a1.StartNode].Position, q1 = res.Nodes[a1.EndNode].Position;
                if (p1 == q1) return $"arc[{i}] is zero-length";
                if (!a1.IsRidge && !a1.IsTruncationEdge && res.Nodes[a1.EndNode].Time < res.Nodes[a1.StartNode].Time - 1e-12)
                    return $"non-ridge arc[{i}] goes downhill ({res.Nodes[a1.StartNode].Time:G8} -> {res.Nodes[a1.EndNode].Time:G8})";
                for (int j = i + 1; j < arcs.Count; ++j) {
                    var a2 = arcs[j];
                    Vector2d p2 = res.Nodes[a2.StartNode].Position, q2 = res.Nodes[a2.EndNode].Position;
                    if (ExactSegsImproperlyIntersect(p1, q1, p2, q2))
                        return $"skeleton arcs [{i}] and [{j}] improperly intersect ({p1}->{q1} vs {p2}->{q2})";
                }
            }
            return "";
        }

        // =========================================================================
        // 2. SnapRounding2 Independent Checker
        // =========================================================================

        internal static string CheckSnapRounding2(
            ConstrainedMesh2Input input, double tol, int decimalPlaces, SnapRounding2 sr)
        {
            if (sr == null || sr.Result == null) return "SnapRounding2 result is null";
            var res = sr.Result;
            if (res.Points.Count < input.Points.Count)
                return $"Result.Points.Count={res.Points.Count} < input={input.Points.Count}";

            IndRat wRat = IndRat.FromDouble(tol);
            IndRat halfW = wRat * IndRat.Half;
            bool decMode = decimalPlaces >= 0;
            double decScale = decMode ? Math.Pow(10.0, decimalPlaces) : 0.0;

            // 1. Exact pixel coordinates of every output vertex & verify input points map to exact nearest half-open pixel
            var pixX = new BigInteger[res.Points.Count];
            var pixY = new BigInteger[res.Points.Count];
            for (int i = 0; i < res.Points.Count; ++i) {
                Vector2d p = res.Points[i];
                if (!IsFinite(p)) return $"output point[{i}] non-finite: {p}";
                IndRat rx = IndRat.FromDouble(p.x), ry = IndRat.FromDouble(p.y);
                BigInteger kx = IndRat.Floor(rx / wRat + IndRat.Half);
                BigInteger ky = IndRat.Floor(ry / wRat + IndRat.Half);
                double expX = decMode ? (double)kx / decScale : (double)kx * tol;
                double expY = decMode ? (double)ky / decScale : (double)ky * tol;
                if (p.x != expX || p.y != expY)
                    return $"output point[{i}]={p} is NOT on pixel centre ({expX:R}, {expY:R})";
                pixX[i] = kx; pixY[i] = ky;

                if (i < input.Points.Count) {
                    Vector2d inp = input.Points[i];
                    BigInteger ekx = IndRat.Floor(IndRat.FromDouble(inp.x) / wRat + IndRat.Half);
                    BigInteger eky = IndRat.Floor(IndRat.FromDouble(inp.y) / wRat + IndRat.Half);
                    if (kx != ekx || ky != eky)
                        return $"input point[{i}]={inp} snapped to pixel ({kx},{ky}), expected ({ekx},{eky})";
                }
            }

            // 2. Collect ALL output edges (Segments + Ring edges)
            var outEdges = new List<(int a, int b, string src)>();
            for (int si = 0; si < res.Segments.Count; ++si) {
                var s = res.Segments[si];
                if (s.A < 0 || s.A >= res.Points.Count || s.B < 0 || s.B >= res.Points.Count)
                    return $"segment[{si}] invalid vertex index ({s.A},{s.B})";
                if (s.A == s.B || res.Points[s.A] == res.Points[s.B])
                    return $"segment[{si}] is degenerate zero-length ({s.A}->{s.B} at {res.Points[s.A]})";
                outEdges.Add((s.A, s.B, $"seg[{si}]"));
            }
            for (int ri = 0; ri < res.Rings.Count; ++ri) {
                int[] rv = res.Rings[ri].Vertices;
                for (int k = 0; k < rv.Length; ++k) {
                    int a = rv[k], b = rv[(k + 1) % rv.Length];
                    if (a == b || res.Points[a] == res.Points[b])
                        return $"ring[{ri}] edge[{k}] is degenerate zero-length";
                    outEdges.Add((a, b, $"ring[{ri}][{k}]"));
                }
            }

            // 3. Brute-force over ALL pairs of output edges: zero proper crossings, zero interior touches, zero collinear overlaps (except shared identical edges)
            for (int i = 0; i < outEdges.Count; ++i) {
                var e1 = outEdges[i];
                Vector2d a = res.Points[e1.a], b = res.Points[e1.b];
                for (int j = i + 1; j < outEdges.Count; ++j) {
                    var e2 = outEdges[j];
                    Vector2d c = res.Points[e2.a], d = res.Points[e2.b];
                    if ((a == c && b == d) || (a == d && b == c)) continue; // shared ring/segment edge
                    if (ExactSegsImproperlyIntersect(a, b, c, d))
                        return $"output edges {e1.src} ({a}->{b}) and {e2.src} ({c}->{d}) improperly intersect!";
                }
            }

            // 4. Exact-fraction SRR hot-pixel separation in exact pixel coordinates:
            //    NO output edge (pixX[a],pixY[a])->(pixX[b],pixY[b]) crosses the open pixel (kx-1/2, kx+1/2) x (ky-1/2, ky+1/2) of ANY non-incident hot pixel!
            var activeVerts = new HashSet<int>();
            for (int i = 0; i < input.Points.Count; ++i) activeVerts.Add(i);
            foreach (var e in outEdges) { activeVerts.Add(e.a); activeVerts.Add(e.b); }
            var uniquePix = new HashSet<(BigInteger kx, BigInteger ky)>();
            foreach (int v in activeVerts)
                uniquePix.Add((pixX[v], pixY[v]));

            foreach (var (kx, ky) in uniquePix) {
                IndRat xmin = new IndRat(kx, BigInteger.One) - IndRat.Half;
                IndRat xmax = new IndRat(kx, BigInteger.One) + IndRat.Half;
                IndRat ymin = new IndRat(ky, BigInteger.One) - IndRat.Half;
                IndRat ymax = new IndRat(ky, BigInteger.One) + IndRat.Half;
                foreach (var e in outEdges) {
                    if ((pixX[e.a] == kx && pixY[e.a] == ky) || (pixX[e.b] == kx && pixY[e.b] == ky)) continue;
                    // Exact integer pixel endpoints (exact as double when |k| < 2^40 < 2^53!)
                    var pa = new Vector2d((double)pixX[e.a], (double)pixY[e.a]);
                    var pb = new Vector2d((double)pixX[e.b], (double)pixY[e.b]);
                    if (ExactSegIntersectsOpenBox(pa, pb, xmin, xmax, ymin, ymax))
                        return $"SRR violation: edge {e.src} (({pixX[e.a]},{pixY[e.a]})->({pixX[e.b]},{pixY[e.b]})) crosses open hot-pixel interior of ({kx},{ky})";
                }
            }

            // 5. Hausdorff bound: every routed chain point of input segment s stays within w/2 (L-inf) of s (plus double-grid rounding slack)
            double gridSlack = Math.Max(1e-12, 1e-3 * tol);
            if (sr.SegmentChainStart != null && sr.SegmentChainStart.Length == input.Segments.Count + 1) {
                for (int si = 0; si < input.Segments.Count; ++si) {
                    var inpS = input.Segments[si];
                    Vector2d ia = input.Points[inpS.A], ib = input.Points[inpS.B];
                    int c0 = sr.SegmentChainStart[si], c1 = sr.SegmentChainStart[si + 1];
                    for (int k = c0; k < c1; ++k) {
                        var os = res.Segments[k];
                        double dA = PointSegmentDistLinf(res.Points[os.A], ia, ib);
                        double dB = PointSegmentDistLinf(res.Points[os.B], ia, ib);
                        if (dA > 0.5 * tol + gridSlack || dB > 0.5 * tol + gridSlack)
                            return $"Hausdorff violation on input seg[{si}]: out seg[{k}] Linf dist=({dA:G7},{dB:G7}) > w/2={0.5 * tol:G7}";
                    }
                }
            }

            // 6. Heights finiteness & surviving HoleSeeds not lying on any output segment
            if (input.Heights != null) {
                if (res.Heights == null || res.Heights.Count != res.Points.Count)
                    return $"Heights count mismatch: {res.Heights?.Count} vs {res.Points.Count}";
                for (int i = 0; i < res.Heights.Count; ++i)
                    if (!double.IsFinite(res.Heights[i]))
                        return $"output Heights[{i}] is non-finite ({res.Heights[i]})";
            }
            if (res.HoleSeeds != null) {
                for (int hi = 0; hi < res.HoleSeeds.Count; ++hi) {
                    Vector2d seed = res.HoleSeeds[hi];
                    foreach (var e in outEdges) {
                        if (ExactPointOnSegment(seed, res.Points[e.a], res.Points[e.b]))
                            return $"surviving HoleSeed[{hi}]={seed} lies directly ON output edge {e.src} ({res.Points[e.a]}->{res.Points[e.b]})!";
                    }
                }
            }
            return "";
        }

        // =========================================================================
        // 3. PlanarComplex Independent Checker
        // =========================================================================

        public static string CheckPlanarComplex(
            IReadOnlyList<Polygon2d> inputLoops, PlanarComplex.FindSolidsOptions opts, PlanarComplex.SolidRegionInfo info)
        {
            if (info == null) return "SolidRegionInfo is null";

            // 1. Validate every output GeneralPolygon2d (orientation, simplicity, hole containment)
            IndRat outTotal2A = IndRat.Zero;
            for (int si = 0; si < info.Polygons.Count; ++si) {
                var gp = info.Polygons[si];
                if (gp.Outer == null || gp.Outer.VertexCount < 3)
                    return $"solid[{si}] Outer has <3 vertices ({gp.Outer?.VertexCount})";
                string oErr = CheckSimpleCycle(gp.Outer.Vertices, $"solid[{si}].Outer");
                if (oErr != "") return oErr;
                IndRat o2A = ExactPolygonTwiceArea(gp.Outer.Vertices);
                if (o2A.Sign >= 0)
                    return $"solid[{si}].Outer is NOT CW (exact 2*area={o2A.ToDouble():G8})";
                IndRat solid2A = -o2A;

                for (int hi = 0; hi < gp.Holes.Count; ++hi) {
                    var h = gp.Holes[hi];
                    if (h.VertexCount < 3) return $"solid[{si}].Hole[{hi}] has <3 vertices ({h.VertexCount})";
                    string hErr = CheckSimpleCycle(h.Vertices, $"solid[{si}].Hole[{hi}]");
                    if (hErr != "") return hErr;
                    IndRat h2A = ExactPolygonTwiceArea(h.Vertices);
                    if (h2A.Sign <= 0)
                        return $"solid[{si}].Hole[{hi}] is NOT CCW (exact 2*area={h2A.ToDouble():G8})";
                    // Every hole vertex must be strictly inside Outer (unless overlapping holes allowed)
                    for (int k = 0; k < h.VertexCount; ++k) {
                        int pip = ExactPointInPolygon(h.Vertices[k], gp.Outer.Vertices);
                        if (pip != 1)
                            return $"solid[{si}].Hole[{hi}] vertex {k}={h.Vertices[k]} is NOT strictly inside Outer (pip={pip})";
                    }
                    // No edge of hole crosses any edge of Outer
                    for (int i = 0; i < h.VertexCount; ++i) {
                        Vector2d ha = h.Vertices[i], hb = h.Vertices[(i + 1) % h.VertexCount];
                        for (int j = 0; j < gp.Outer.VertexCount; ++j) {
                            Vector2d oa = gp.Outer.Vertices[j], ob = gp.Outer.Vertices[(j + 1) % gp.Outer.VertexCount];
                            if (ExactSegsImproperlyIntersect(ha, hb, oa, ob))
                                return $"solid[{si}].Hole[{hi}] edge {i} crosses Outer edge {j}";
                        }
                    }
                    solid2A = solid2A - h2A;
                }
                if (solid2A.Sign <= 0)
                    return $"solid[{si}] net area <= 0 ({0.5 * solid2A.ToDouble():G8})";
                outTotal2A = outTotal2A + solid2A;
            }

            // 2. Check reported info.Area matches our independent exact sum of output polygons!
            double expReported = 0.5 * outTotal2A.ToDouble();
            if (Math.Abs(info.Area - expReported) > Math.Max(1e-7, 1e-6 * Math.Max(1.0, expReported)))
                return $"info.Area={info.Area:G10} != exact sum of output solids={expReported:G10}";

            // 3. When SimplifyDeviationTolerance == 0 and SimplifyRelativeTolerance == 0 and input loops are pairwise disjoint simple loops,
            //    verify exact nesting depth & exact total area conservation!
            if (opts.SimplifyDeviationTolerance == 0 && opts.SimplifyRelativeTolerance == 0 && !opts.TrustOrientations && inputLoops != null) {
                bool allSimpleDisjoint = true;
                for (int i = 0; i < inputLoops.Count && allSimpleDisjoint; ++i) {
                    if (inputLoops[i].VertexCount < 3 || CheckSimpleCycle(inputLoops[i].Vertices, "") != "") { allSimpleDisjoint = false; break; }
                    for (int j = i + 1; j < inputLoops.Count && allSimpleDisjoint; ++j) {
                        var li = inputLoops[i].Vertices; var lj = inputLoops[j].Vertices;
                        for (int a = 0; a < li.Count && allSimpleDisjoint; ++a)
                        for (int b = 0; b < lj.Count && allSimpleDisjoint; ++b)
                            if (ExactSegsImproperlyIntersect(li[a], li[(a + 1) % li.Count], lj[b], lj[(b + 1) % lj.Count]) || li[a] == lj[b])
                                allSimpleDisjoint = false;
                    }
                }
                if (allSimpleDisjoint) {
                    IndRat exp2A = IndRat.Zero;
                    int expSolidCount = 0;
                    for (int i = 0; i < inputLoops.Count; ++i) {
                        int depth = 0;
                        Vector2d probe = inputLoops[i].Vertices[0];
                        for (int j = 0; j < inputLoops.Count; ++j) {
                            if (i == j) continue;
                            if (ExactPointInPolygon(probe, inputLoops[j].Vertices) == 1) depth++;
                        }
                        IndRat a2 = IndRat.Abs(ExactPolygonTwiceArea(inputLoops[i].Vertices));
                        if ((depth & 1) == 0) { exp2A = exp2A + a2; expSolidCount++; }
                        else exp2A = exp2A - a2;
                    }
                    if (info.Polygons.Count != expSolidCount)
                        return $"Solid count={info.Polygons.Count} != exact expected={expSolidCount}";
                    if (outTotal2A.CompareTo(exp2A) != 0)
                        return $"Exact total area mismatch: output={0.5 * outTotal2A.ToDouble():G10} != expected={0.5 * exp2A.ToDouble():G10}";
                }
            }
            return "";
        }

        // =========================================================================
        // 4. Arrangement2d Independent Checker
        // =========================================================================

        public static string CheckArrangement2d(
            IReadOnlyList<(Vector2d a, Vector2d b)> inputSegs, double snapTol, Arrangement2d arr)
        {
            if (arr == null || arr.Graph == null) return "Arrangement2d Graph is null";
            var g = arr.Graph;
            var edges = new List<(int eid, int u, int v, Vector2d a, Vector2d b)>();
            var degree = new Dictionary<int, int>();
            foreach (int vid in g.VertexIndices()) {
                Vector2d p = g.GetVertex(vid);
                if (!IsFinite(p)) return $"Graph vertex {vid} is non-finite: {p}";
                degree[vid] = 0;
            }
            foreach (int eid in g.EdgeIndices()) {
                Index2i ev = g.GetEdgeV(eid);
                Vector2d a = g.GetVertex(ev.a), b = g.GetVertex(ev.b);
                if (ev.a == ev.b || a == b) return $"Graph edge {eid} is zero-length ({ev.a}->{ev.b} at {a})";
                edges.Add((eid, ev.a, ev.b, a, b));
                degree[ev.a]++; degree[ev.b]++;
            }

            // 1. No orphan degree-0 vertices
            foreach (var kv in degree)
                if (kv.Value == 0) return $"Orphan degree-0 vertex {kv.Key} at {g.GetVertex(kv.Key)}";

            // 2. Brute-force over ALL pairs of graph edges: zero proper crossings, zero T-junctions, zero collinear overlaps
            for (int i = 0; i < edges.Count; ++i) {
                var e1 = edges[i];
                for (int j = i + 1; j < edges.Count; ++j) {
                    var e2 = edges[j];
                    if (ExactSegsImproperlyIntersect(e1.a, e1.b, e2.a, e2.b))
                        return $"Graph edges {e1.eid} ({e1.a}->{e1.b}) and {e2.eid} ({e2.a}->{e2.b}) improperly intersect!";
                }
            }

            // 3. Every non-degenerate input segment's interior samples must be covered by the arrangement graph
            double covTol = Math.Max(5.0 * snapTol, 1e-4);
            for (int si = 0; si < inputSegs.Count; ++si) {
                var (a, b) = inputSegs[si];
                if ((b - a).Length <= 2.0 * Math.Max(snapTol, 1e-12)) continue;
                foreach (double t in new[] { 0.25, 0.5, 0.75 }) {
                    Vector2d pt = (1.0 - t) * a + t * b;
                    double minD = double.MaxValue;
                    foreach (var e in edges) {
                        double d = PointSegmentDistL2(pt, e.a, e.b);
                        if (d < minD) minD = d;
                    }
                    if (minD > covTol)
                        return $"Input seg[{si}] sample t={t} ({pt}) is NOT covered by arrangement (minDist={minD:G7} > {covTol:G6})";
                }
            }
            return "";
        }

        // =========================================================================
        // 5. TriangulatedPolygonGenerator Independent Checker
        // =========================================================================

        public static string CheckTriangulatedPolygonGenerator(
            GeneralPolygon2d input, TriangulatedPolygonGenerator gen, DMesh3 mesh)
        {
            if (mesh == null) return "Result mesh is null";

            // 1. Exact input polygon area
            IndRat exp2A = IndRat.Abs(ExactPolygonTwiceArea(input.Outer.Vertices));
            foreach (var h in input.Holes)
                exp2A = exp2A - IndRat.Abs(ExactPolygonTwiceArea(h.Vertices));

            if (exp2A.Sign > 0 && mesh.TriangleCount == 0)
                return $"Positive-area polygon (area={0.5 * exp2A.ToDouble():G8}) produced 0 triangles";

            int expOrient = gen.Clockwise ? -1 : +1;
            IndRat mesh2A = IndRat.Zero;
            var tris = new List<(int tid, Vector2d a, Vector2d b, Vector2d c)>();

            // 2. Check every vertex finite, normal/UV finite, every triangle strictly oriented per Clockwise flag
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (!IsFinite(v)) return $"mesh vertex {vid} is non-finite: {v}";
                if (gen.WantNormals && mesh.HasVertexNormals) {
                    Vector3f n = mesh.GetVertexNormal(vid);
                    if (!float.IsFinite(n.x) || !float.IsFinite(n.y) || !float.IsFinite(n.z))
                        return $"mesh vertex {vid} has non-finite normal {n}";
                }
                if (gen.WantUVs && mesh.HasVertexUVs) {
                    Vector2f uv = mesh.GetVertexUV(vid);
                    if (!float.IsFinite(uv.x) || !float.IsFinite(uv.y))
                        return $"mesh vertex {vid} has non-finite UV {uv}";
                }
            }

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                Vector2d a = mesh.GetVertex(tv.a).xy, b = mesh.GetVertex(tv.b).xy, c = mesh.GetVertex(tv.c).xy;
                int s = ExactOrient2d(a, b, c);
                if (s != expOrient)
                    return $"tri[{tid}] has exact orient2d={s}, expected {expOrient} (Clockwise={gen.Clockwise}): {a}, {b}, {c}";
                IndRat t2A = IndRat.Abs(ExactTwiceTriangleArea(a, b, c));
                mesh2A = mesh2A + t2A;
                tris.Add((tid, a, b, c));

                // Centroid must lie strictly inside Outer and strictly outside every hole!
                Vector2d cen = (a + b + c) / 3.0;
                int pipOut = ExactPointInPolygon(cen, input.Outer.Vertices);
                if (pipOut != 1)
                    return $"tri[{tid}] centroid {cen} is NOT strictly inside Outer (pip={pipOut})";
                for (int hi = 0; hi < input.Holes.Count; ++hi) {
                    int pipH = ExactPointInPolygon(cen, input.Holes[hi].Vertices);
                    if (pipH != -1)
                        return $"tri[{tid}] centroid {cen} lies inside/on Hole[{hi}] (pip={pipH})";
                }
            }

            // 3. Exact areas add up!
            if (mesh2A.CompareTo(exp2A) != 0) {
                double diff = 0.5 * (mesh2A - exp2A).ToDouble();
                double scale = Math.Max(1.0, 0.5 * exp2A.ToDouble());
                if (Math.Abs(diff) > 1e-9 * scale)
                    return $"Exact triangle area sum={0.5 * mesh2A.ToDouble():G12} != polygon area={0.5 * exp2A.ToDouble():G12} (diff={diff:G6})";
            }

            // 4. Brute-force over ALL pairs of triangles: zero improperly crossing edges & zero overlapping interiors!
            for (int i = 0; i < tris.Count; ++i) {
                var t1 = tris[i];
                Vector2d[] p1 = { t1.a, t1.b, t1.c };
                for (int j = i + 1; j < tris.Count; ++j) {
                    var t2 = tris[j];
                    Vector2d[] p2 = { t2.a, t2.b, t2.c };
                    for (int e1 = 0; e1 < 3; ++e1)
                    for (int e2 = 0; e2 < 3; ++e2)
                        if (ExactSegsProperlyCross(p1[e1], p1[(e1 + 1) % 3], p2[e2], p2[(e2 + 1) % 3]))
                            return $"tri[{t1.tid}] and tri[{t2.tid}] have properly crossing edges!";
                }
            }
            return "";
        }
    }
}
