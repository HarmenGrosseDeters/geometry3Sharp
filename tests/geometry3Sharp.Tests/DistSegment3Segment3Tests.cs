using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for <see cref="DistSegment3Segment3"/> verified against an independent exact BigInteger rational
    /// quadratic-minimization checker over IEEE-754 dyadic double coordinates.
    /// Covers skew, crossing, touching, parallel, collinear, zero-length, nearly parallel, and UTM/map-coordinate cases,
    /// plus Similarity.All() invariance, reuse, symmetry, and determinism.
    /// </summary>
    public class DistSegment3Segment3Tests
    {
        // =====================================================================
        // Independent exact rational checker (BigInteger num / den, den > 0)
        // =====================================================================

        readonly struct BigRat : IComparable<BigRat>
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den; // always > 0

            public static readonly BigRat Zero = new BigRat(BigInteger.Zero, BigInteger.One);

            public BigRat(BigInteger num, BigInteger den)
            {
                if (den.IsZero)
                    throw new DivideByZeroException();
                if (den.Sign < 0) {
                    num = -num;
                    den = -den;
                }
                if (num.IsZero) {
                    Num = BigInteger.Zero;
                    Den = BigInteger.One;
                } else {
                    BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
                    Num = num / g;
                    Den = den / g;
                }
            }

            public static BigRat FromDouble(double x)
            {
                if (!MathUtil.IsFinite(x))
                    throw new ArgumentException("non-finite double");
                if (x == 0.0)
                    return Zero;
                long bits = BitConverter.DoubleToInt64Bits(x);
                bool neg = (bits < 0);
                int exp = (int)((bits >> 52) & 0x7FFL);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                BigInteger mant;
                int shift;
                if (exp == 0) {
                    mant = new BigInteger(frac);
                    shift = -1074;
                } else {
                    mant = new BigInteger(frac | (1L << 52));
                    shift = exp - 1075;
                }
                if (neg) mant = -mant;
                if (shift >= 0)
                    return new BigRat(mant << shift, BigInteger.One);
                return new BigRat(mant, BigInteger.One << (-shift));
            }

            public int Sign => Num.Sign;

            public static BigRat operator -(BigRat a) => new BigRat(-a.Num, a.Den);
            public static BigRat operator +(BigRat a, BigRat b) => new BigRat(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            public static BigRat operator -(BigRat a, BigRat b) => new BigRat(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
            public static BigRat operator *(BigRat a, BigRat b) => new BigRat(a.Num * b.Num, a.Den * b.Den);
            public static BigRat operator /(BigRat a, BigRat b) => new BigRat(a.Num * b.Den, a.Den * b.Num);

            public int CompareTo(BigRat other) => (Num * other.Den).CompareTo(other.Num * Den);
            public static bool operator <(BigRat a, BigRat b) => a.CompareTo(b) < 0;
            public static bool operator >(BigRat a, BigRat b) => a.CompareTo(b) > 0;
            public static bool operator <=(BigRat a, BigRat b) => a.CompareTo(b) <= 0;
            public static bool operator >=(BigRat a, BigRat b) => a.CompareTo(b) >= 0;

            public static BigRat Clamp(BigRat v, BigRat lo, BigRat hi)
            {
                if (v < lo) return lo;
                if (v > hi) return hi;
                return v;
            }

            public double ToDouble()
            {
                if (Num.IsZero) return 0.0;
                // Convert with >= 64 bits of quotient precision via integer scaling.
                int nBits = BitLength(BigInteger.Abs(Num));
                int dBits = BitLength(Den);
                int shift = 64 - (nBits - dBits);
                BigInteger scaled = shift >= 0 ? (Num << shift) / Den : Num / (Den << (-shift));
                return (double)scaled * Math.Pow(2.0, -shift);
            }

            static int BitLength(BigInteger v)
            {
                if (v.IsZero) return 0;
                byte[] bytes = v.ToByteArray();
                int idx = bytes.Length - 1;
                while (idx > 0 && bytes[idx] == 0) idx--;
                int b = bytes[idx];
                int top = 0;
                while (b != 0) { top++; b >>= 1; }
                return idx * 8 + top;
            }
        }

        readonly struct Vec3R
        {
            public readonly BigRat X, Y, Z;
            public Vec3R(BigRat x, BigRat y, BigRat z) { X = x; Y = y; Z = z; }
            public static Vec3R From(Vector3d v) => new Vec3R(BigRat.FromDouble(v.x), BigRat.FromDouble(v.y), BigRat.FromDouble(v.z));
            public static Vec3R operator +(Vec3R a, Vec3R b) => new Vec3R(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static Vec3R operator -(Vec3R a, Vec3R b) => new Vec3R(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static Vec3R operator *(BigRat s, Vec3R a) => new Vec3R(s * a.X, s * a.Y, s * a.Z);
            public BigRat Dot(Vec3R b) => X * b.X + Y * b.Y + Z * b.Z;
            public BigRat LengthSquared => Dot(this);
        }

        /// <summary>
        /// Exact global minimum of ||(C0 + s0*D0) - (C1 + s1*D1)||^2 over [-E0, E0] x [-E1, E1]
        /// evaluated in exact BigInteger rational arithmetic on the segment's exact IEEE-754 double values.
        /// </summary>
        static (BigRat SqrDist, BigRat S0, BigRat S1) ExactMinSquared(Segment3d seg0, Segment3d seg1)
        {
            Vec3R c0 = Vec3R.From(seg0.Center), d0 = Vec3R.From(seg0.Direction);
            Vec3R c1 = Vec3R.From(seg1.Center), d1 = Vec3R.From(seg1.Direction);
            BigRat e0 = seg0.Extent > 0 ? BigRat.FromDouble(seg0.Extent) : BigRat.Zero;
            BigRat e1 = seg1.Extent > 0 ? BigRat.FromDouble(seg1.Extent) : BigRat.Zero;

            BigRat a = d0.Dot(d0);
            BigRat b = d0.Dot(d1);
            BigRat c = d1.Dot(d1);
            Vec3R w = c0 - c1;
            BigRat d = w.Dot(d0);
            BigRat e = w.Dot(d1);

            BigRat Eval(BigRat s0, BigRat s1) => (w + s0 * d0 - s1 * d1).LengthSquared;

            var candidates = new List<(BigRat s0, BigRat s1)>();
            // 1. Interior unconstrained critical point if strictly convex (det = a*c - b^2 > 0)
            BigRat det = a * c - b * b;
            if (det.Sign > 0) {
                BigRat s0 = (b * e - c * d) / det;
                BigRat s1 = (a * e - b * d) / det;
                if (s0 >= -e0 && s0 <= e0 && s1 >= -e1 && s1 <= e1)
                    candidates.Add((s0, s1));
            }

            // 2. All 4 boundary edges (one parameter fixed, other minimized and clamped)
            BigRat[] e0Ends = e0.Sign > 0 ? new[] { -e0, e0 } : new[] { BigRat.Zero };
            BigRat[] e1Ends = e1.Sign > 0 ? new[] { -e1, e1 } : new[] { BigRat.Zero };

            foreach (BigRat s0 in e0Ends) {
                BigRat s1 = (c.Sign > 0 && e1.Sign > 0) ? BigRat.Clamp((b * s0 + e) / c, -e1, e1) : BigRat.Zero;
                candidates.Add((s0, s1));
            }
            foreach (BigRat s1 in e1Ends) {
                BigRat s0 = (a.Sign > 0 && e0.Sign > 0) ? BigRat.Clamp((b * s1 - d) / a, -e0, e0) : BigRat.Zero;
                candidates.Add((s0, s1));
            }

            // 3. All corners
            foreach (BigRat s0 in e0Ends)
                foreach (BigRat s1 in e1Ends)
                    candidates.Add((s0, s1));

            BigRat bestQ = Eval(candidates[0].s0, candidates[0].s1);
            BigRat bestS0 = candidates[0].s0;
            BigRat bestS1 = candidates[0].s1;
            for (int i = 1; i < candidates.Count; i++) {
                BigRat q = Eval(candidates[i].s0, candidates[i].s1);
                if (q < bestQ) {
                    bestQ = q;
                    bestS0 = candidates[i].s0;
                    bestS1 = candidates[i].s1;
                }
            }
            return (bestQ, bestS0, bestS1);
        }

        static void AssertMatchesExact(Segment3d s0, Segment3d s1, double distRelTol = 1e-11, double distAbsFloor = 1e-12, string label = "")
        {
            var exact = ExactMinSquared(s0, s1);
            double exactDist = Math.Sqrt(Math.Max(0.0, exact.SqrDist.ToDouble()));

            var query = new DistSegment3Segment3(s0, s1).Compute();
            Assert.True(MathUtil.IsFinite(query.DistanceSquared) && query.DistanceSquared >= 0, $"{label}: non-finite/negative DistanceSquared={query.DistanceSquared}");
            Assert.True(query.Segment1Closest.IsFinite && query.Segment2Closest.IsFinite, $"{label}: non-finite closest points");
            Assert.True(MathUtil.IsFinite(query.Segment1Parameter) && MathUtil.IsFinite(query.Segment2Parameter), $"{label}: non-finite params");

            double ext0 = Math.Max(0.0, s0.Extent);
            double ext1 = Math.Max(0.0, s1.Extent);
            Assert.InRange(query.Segment1Parameter, -ext0 - 1e-12 * Math.Max(1.0, ext0), ext0 + 1e-12 * Math.Max(1.0, ext0));
            Assert.InRange(query.Segment2Parameter, -ext1 - 1e-12 * Math.Max(1.0, ext1), ext1 + 1e-12 * Math.Max(1.0, ext1));

            // Verify closest points match PointAt(param)
            double ptTol = 1e-12 * Math.Max(1.0, Math.Max(s0.Center.Length + ext0, s1.Center.Length + ext1));
            Assert.True(query.Segment1Closest.Distance(s0.PointAt(query.Segment1Parameter)) <= ptTol, $"{label}: Segment1Closest mismatch");
            Assert.True(query.Segment2Closest.Distance(s1.PointAt(query.Segment2Parameter)) <= ptTol, $"{label}: Segment2Closest mismatch");

            // Evaluate exact distance AT the returned parameters (must not beat exact min, and must be close to exact min)
            Vec3R p0Actual = Vec3R.From(s0.Center) + BigRat.FromDouble(query.Segment1Parameter) * Vec3R.From(s0.Direction);
            Vec3R p1Actual = Vec3R.From(s1.Center) + BigRat.FromDouble(query.Segment2Parameter) * Vec3R.From(s1.Direction);
            double actualAtParams = Math.Sqrt(Math.Max(0.0, (p0Actual - p1Actual).LengthSquared.ToDouble()));

            double scale = Math.Max(1.0, Math.Max(ext0, Math.Max(ext1, (s0.Center - s1.Center).Length)));
            double tol = Math.Max(distAbsFloor, distRelTol * Math.Max(exactDist, scale * 1e-12));
            double reportedDist = Math.Sqrt(query.DistanceSquared);
            Assert.True(Math.Abs(reportedDist - exactDist) <= tol,
                $"{label}: reported={reportedDist:G17}, exact={exactDist:G17}, diff={Math.Abs(reportedDist - exactDist):E3}, tol={tol:E3}");
            Assert.True(Math.Abs(actualAtParams - exactDist) <= tol * 4.0 + 1e-11 * scale,
                $"{label}: atParams={actualAtParams:G17}, exact={exactDist:G17}, diff={Math.Abs(actualAtParams - exactDist):E3}");
        }

        // =====================================================================
        // 1. Sanity check the exact checker itself on known closed-form cases
        // =====================================================================

        [Fact]
        public void ExactChecker_MatchesAnalyticalClosedFormCases()
        {
            // Skew orthogonal lines at distance 3
            var skew = ExactMinSquared(
                new Segment3d(new Vector3d(-2, 0, 0), new Vector3d(2, 0, 0)),
                new Segment3d(new Vector3d(0, -2, 3), new Vector3d(0, 2, 3)));
            Assert.Equal(9.0, skew.SqrDist.ToDouble(), 15);

            // Crossing at origin
            var cross = ExactMinSquared(
                new Segment3d(new Vector3d(-1, -1, 0), new Vector3d(1, 1, 0)),
                new Segment3d(new Vector3d(-1, 1, 0), new Vector3d(1, -1, 0)));
            Assert.Equal(0.0, cross.SqrDist.ToDouble(), 15);

            // Parallel separated by 5
            var par = ExactMinSquared(
                new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0)),
                new Segment3d(new Vector3d(2, 3, 4), new Vector3d(12, 3, 4)));
            Assert.Equal(25.0, par.SqrDist.ToDouble(), 15);
        }

        // =====================================================================
        // 2. Canonical configurations: crossing, touching, parallel, skew, zero-length
        // =====================================================================

        [Fact]
        public void CrossingAndTouchingSegments_ReturnZeroDistance()
        {
            // Interior crossing
            var s0 = new Segment3d(new Vector3d(-2, 0, 0), new Vector3d(2, 0, 0));
            var s1 = new Segment3d(new Vector3d(0, -3, 0), new Vector3d(0, 3, 0));
            AssertMatchesExact(s0, s1, label: "interior_crossing");
            Assert.Equal(0.0, DistSegment3Segment3.MinDistance(s0, s1), 14);

            // Endpoint-to-endpoint touching
            var t0 = new Segment3d(new Vector3d(0, 0, 0), new Vector3d(3, 4, 0));
            var t1 = new Segment3d(new Vector3d(3, 4, 0), new Vector3d(3, 4, 5));
            AssertMatchesExact(t0, t1, label: "endpoint_touch");
            Assert.Equal(0.0, DistSegment3Segment3.MinDistance(t0, t1), 14);

            // T-junction (endpoint of s1 touches interior of s0)
            var tj0 = new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0));
            var tj1 = new Segment3d(new Vector3d(4, 0, 0), new Vector3d(4, 5, 2));
            AssertMatchesExact(tj0, tj1, label: "t_junction");
            Assert.Equal(0.0, DistSegment3Segment3.MinDistance(tj0, tj1), 14);

            // Collinear touching at shared endpoint
            var ct0 = new Segment3d(new Vector3d(0, 0, 0), new Vector3d(5, 0, 0));
            var ct1 = new Segment3d(new Vector3d(5, 0, 0), new Vector3d(9, 0, 0));
            AssertMatchesExact(ct0, ct1, label: "collinear_touch");
            Assert.Equal(0.0, DistSegment3Segment3.MinDistance(ct0, ct1), 14);
        }

        [Fact]
        public void ParallelAndCollinearSegments_MatchExact()
        {
            // Overlapping parallel (same direction)
            AssertMatchesExact(
                new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0)),
                new Segment3d(new Vector3d(3, 3, 4), new Vector3d(15, 3, 4)),
                label: "parallel_overlap_same");

            // Overlapping parallel (opposite direction)
            AssertMatchesExact(
                new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0)),
                new Segment3d(new Vector3d(15, 3, 4), new Vector3d(3, 3, 4)),
                label: "parallel_overlap_opposite");

            // Non-overlapping parallel (seg1 before seg0)
            AssertMatchesExact(
                new Segment3d(new Vector3d(10, 0, 0), new Vector3d(20, 0, 0)),
                new Segment3d(new Vector3d(0, 3, 4), new Vector3d(5, 3, 4)),
                label: "parallel_disjoint_before");

            // Non-overlapping parallel (seg1 after seg0, opposite direction)
            AssertMatchesExact(
                new Segment3d(new Vector3d(0, 0, 0), new Vector3d(5, 0, 0)),
                new Segment3d(new Vector3d(20, 3, 4), new Vector3d(10, 3, 4)),
                label: "parallel_disjoint_after_opp");

            // Collinear overlapping
            AssertMatchesExact(
                new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0)),
                new Segment3d(new Vector3d(4, 0, 0), new Vector3d(8, 0, 0)),
                label: "collinear_overlap");

            // Collinear disjoint
            AssertMatchesExact(
                new Segment3d(new Vector3d(0, 0, 0), new Vector3d(4, 0, 0)),
                new Segment3d(new Vector3d(7, 0, 0), new Vector3d(12, 0, 0)),
                label: "collinear_disjoint");
        }

        [Fact]
        public void ZeroLengthSegments_MatchExact()
        {
            var seg = new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0));

            // Point-like segment (equal endpoints -> Direction = Zero, Extent = 0)
            var ptMid = new Segment3d(new Vector3d(4, 3, 4), new Vector3d(4, 3, 4));
            var ptEnd = new Segment3d(new Vector3d(14, 3, 0), new Vector3d(14, 3, 0));
            // Explicit zero-extent with unit direction
            var ptUnit = new Segment3d(new Vector3d(5, 0, 2), Vector3d.AxisY, 0.0);

            AssertMatchesExact(ptMid, seg, label: "zero_first_mid");
            AssertMatchesExact(seg, ptMid, label: "zero_second_mid");
            AssertMatchesExact(ptEnd, seg, label: "zero_first_end");
            AssertMatchesExact(seg, ptEnd, label: "zero_second_end");
            AssertMatchesExact(ptUnit, seg, label: "zero_extent_unit_dir");
            AssertMatchesExact(ptMid, ptEnd, label: "both_zero_length");
            AssertMatchesExact(ptMid, ptMid, label: "both_zero_coincident");
        }

        [Fact]
        public void NearlyParallelSegments_AcrossAnglesAndMapCoordinates_MatchExact()
        {
            Vector3d[] offsets = new[] { Vector3d.Zero, new Vector3d(632000.0, 5712000.0, 120.5) };
            double[] angles = new[] { 1e-2, 1e-4, 1e-6, 1e-8, 1e-9, 1e-12 };

            foreach (Vector3d origin in offsets) {
                string tag = origin == Vector3d.Zero ? "local" : "utm";
                foreach (double ang in angles) {
                    Vector3d d0 = Vector3d.AxisX;
                    Vector3d d1 = new Vector3d(Math.Cos(ang), Math.Sin(ang), 0.0).Normalized;

                    // 1. Crossing near-parallel segments (crossing at x = 0)
                    var c0 = new Segment3d(origin + new Vector3d(-1000, 0, 0), d0, 1000.0);
                    var c1 = new Segment3d(origin + new Vector3d(0, 0, 0), d1, 1000.0);
                    AssertMatchesExact(c0, c1, distRelTol: 1e-9, distAbsFloor: 1e-9, label: $"{tag}_np_cross_{ang:E0}");

                    // 2. Skew near-parallel segments separated in Z by 0.25
                    var sk0 = new Segment3d(origin + new Vector3d(0, 0, 0), d0, 5000.0);
                    var sk1 = new Segment3d(origin + new Vector3d(100, 0, 0.25), d1, 5000.0);
                    AssertMatchesExact(sk0, sk1, distRelTol: 1e-9, distAbsFloor: 1e-9, label: $"{tag}_np_skew_{ang:E0}");

                    // 3. Diverging / endpoint-clamped near-parallel segments
                    var cl0 = new Segment3d(origin + new Vector3d(0, 0, 0), origin + new Vector3d(100, 0, 0));
                    var cl1 = new Segment3d(origin + new Vector3d(0, 1.0, 0), origin + new Vector3d(100, 1.0 + 100.0 * ang, 0));
                    AssertMatchesExact(cl0, cl1, distRelTol: 1e-9, distAbsFloor: 1e-9, label: $"{tag}_np_clamp_{ang:E0}");

                    // 4. Converging endpoint-clamped near-parallel (very long, 1e5, gap closes at far end!)
                    var cv0 = new Segment3d(origin + new Vector3d(0, 0, 0), d0, 5e4);
                    var cv1 = new Segment3d(origin + new Vector3d(0, 2.0, 0), new Vector3d(Math.Cos(-ang), Math.Sin(-ang), 0).Normalized, 5e4);
                    AssertMatchesExact(cv0, cv1, distRelTol: 1e-8, distAbsFloor: 1e-8, label: $"{tag}_np_conv_{ang:E0}");
                }
            }
        }

        [Fact]
        public void MapCoordinates_UtmParallelSkewAndTouching_PreservePrecision()
        {
            Vector3d utm = new Vector3d(632117.25, 5712043.5, 142.75);

            // Parallel segments separated by exact dyadic gap (1/8192 m ~ 1.22e-4 m) at UTM coordinates!
            double dyadicGap = 1.0 / 8192.0;
            var pd0 = new Segment3d(utm + new Vector3d(0, 0, 0), utm + new Vector3d(50, 0, 0));
            var pd1 = new Segment3d(utm + new Vector3d(10, dyadicGap, 0), utm + new Vector3d(60, dyadicGap, 0));
            AssertMatchesExact(pd0, pd1, distRelTol: 1e-12, distAbsFloor: 1e-13, label: "utm_parallel_dyadic");
            Assert.Equal(dyadicGap, DistSegment3Segment3.MinDistance(pd0, pd1), 14);

            // Decimal 1e-4 m gap at UTM (note 5712043.5 + 1e-4 rounds to nearest 2^-30 ULP ~ 1.7e-10)
            double actualInputGap = (utm.y + 1e-4) - utm.y;
            var p0 = new Segment3d(utm + new Vector3d(0, 0, 0), utm + new Vector3d(50, 0, 0));
            var p1 = new Segment3d(utm + new Vector3d(10, 1e-4, 0), utm + new Vector3d(60, 1e-4, 0));
            AssertMatchesExact(p0, p1, distRelTol: 1e-12, distAbsFloor: 1e-13, label: "utm_parallel_1e-4");
            Assert.Equal(actualInputGap, DistSegment3Segment3.MinDistance(p0, p1), 14);

            // Skew segments separated by 3e-3 m at UTM coordinates!
            var sk0 = new Segment3d(utm + new Vector3d(-20, 0, 0), utm + new Vector3d(20, 0, 0));
            var sk1 = new Segment3d(utm + new Vector3d(0, -20, 3e-3), utm + new Vector3d(0, 20, 3e-3));
            AssertMatchesExact(sk0, sk1, distRelTol: 1e-12, distAbsFloor: 1e-13, label: "utm_skew_3e-3");
            Assert.Equal(3e-3, DistSegment3Segment3.MinDistance(sk0, sk1), 10);

            // Touching at UTM
            var t0 = new Segment3d(utm, utm + new Vector3d(10, 5, 2));
            var t1 = new Segment3d(utm + new Vector3d(10, 5, 2), utm + new Vector3d(10, 15, -3));
            AssertMatchesExact(t0, t1, distRelTol: 1e-12, distAbsFloor: 1e-13, label: "utm_touch");
            Assert.Equal(0.0, DistSegment3Segment3.MinDistance(t0, t1), 12);
        }

        [Fact]
        public void NonUnitDirectionsExtremeScalesAndNonFinite_AreHandledSafely()
        {
            // Non-unit Direction: P0(s0) = (0,0,0) + s0*(3,0,0) for s0 in [-2, 2] spans [-6, 6] on X
            var nu0 = new Segment3d(Vector3d.Zero, new Vector3d(3, 0, 0), 2.0);
            var nu1 = new Segment3d(new Vector3d(5, 0, 2), new Vector3d(0, 4, 0), 1.5);
            AssertMatchesExact(nu0, nu1, label: "non_unit_dir");

            // Extreme tiny and huge scales (including > 1e154 where raw squared coordinates overflow without pow2 scaling)
            foreach (double s in new[] { 1e-150, 1e-120, 1e120 }) {
                var a = new Segment3d(new Vector3d(-2 * s, 0, 0), new Vector3d(2 * s, 0, 0));
                var b = new Segment3d(new Vector3d(0, -2 * s, 3 * s), new Vector3d(0, 2 * s, 3 * s));
                double d = DistSegment3Segment3.MinDistance(a, b);
                Assert.True(MathUtil.IsFinite(d));
                Assert.InRange(d / s, 3.0 - 1e-12, 3.0 + 1e-12);
            }

            // Mixed extreme scale: huge center offset/extents (1e160, squares overflow double) with small true distance 3.0
            var huge0 = new Segment3d(Vector3d.Zero, Vector3d.AxisX, 1e160);
            var huge1 = new Segment3d(new Vector3d(1e155, 0, 3.0), Vector3d.AxisY, 1e160);
            double dHuge = DistSegment3Segment3.MinDistance(huge0, huge1);
            Assert.True(MathUtil.IsFinite(dHuge), $"Expected finite distance 3.0, got {dHuge}");
            Assert.InRange(dHuge, 3.0 - 1e-12, 3.0 + 1e-12);

            // Non-finite input returns NaN without throwing or hanging
            var bad = new Segment3d(new Vector3d(double.NaN, 0, 0), Vector3d.AxisX, 1.0);
            var good = new Segment3d(Vector3d.Zero, Vector3d.AxisY, 1.0);
            Assert.True(double.IsNaN(new DistSegment3Segment3(bad, good).GetSquared()));
        }

        [Fact]
        public void TiltedNearlyParallel_RequiresCompensatedCrossProduct()
        {
            // Diagonal unit direction where naive a*b - c*d cross product loses ~8 digits at angle = 2e-8 rad,
            // leaking ~1e-6 error from the 100-unit in-plane offset into the 1e-5 out-of-plane distance.
            Vector3d d0 = new Vector3d(1.0, 1.0, 1.0).Normalized;
            Vector3d u = new Vector3d(1.0, -1.0, 0.0).Normalized;
            Vector3d v = d0.Cross(u).Normalized;
            double theta = 2e-8;
            Vector3d d1 = (d0 + theta * u).Normalized;

            var s0 = new Segment3d(Vector3d.Zero, d0, 1e10);
            var s1 = new Segment3d(1e-5 * v + 100.0 * u, d1, 1e10);

            var exact = ExactMinSquared(s0, s1);
            double exactDist = Math.Sqrt(Math.Max(0.0, exact.SqrDist.ToDouble()));
            double got = DistSegment3Segment3.MinDistance(s0, s1);

            Assert.True(Math.Abs(got - exactDist) <= 1e-9,
                $"Tilted near-parallel: got={got:G17}, exact={exactDist:G17}, diff={Math.Abs(got - exactDist):E3}");
        }

        [Fact]
        public void RandomConfigurations_IncludingNearParallelAndUtm_MatchExactOracle()
        {
            var rng = new Random(20261225);
            for (int i = 0; i < 200; i++) {
                Vector3d baseOff = (i % 4 == 0) ? new Vector3d(632000.0, 5712000.0, 120.0) : Vector3d.Zero;
                Vector3d c0 = baseOff + new Vector3d(rng.NextDouble() * 20 - 10, rng.NextDouble() * 20 - 10, rng.NextDouble() * 20 - 10);
                Vector3d c1 = baseOff + new Vector3d(rng.NextDouble() * 20 - 10, rng.NextDouble() * 20 - 10, rng.NextDouble() * 20 - 10);
                Vector3d d0 = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1).Normalized;
                Vector3d d1;
                if (i % 5 == 0) {
                    // Nearly parallel perturbation
                    double eps = Math.Pow(10.0, -(3 + (i % 8)));
                    d1 = (d0 + eps * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5)).Normalized;
                } else if (i % 7 == 0) {
                    d1 = (i % 2 == 0) ? d0 : -d0;
                } else {
                    d1 = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1).Normalized;
                }
                double e0 = (i % 13 == 0) ? 0.0 : (0.1 + rng.NextDouble() * 30.0);
                double e1 = (i % 17 == 0) ? 0.0 : (0.1 + rng.NextDouble() * 30.0);

                var s0 = new Segment3d(c0, d0, e0);
                var s1 = new Segment3d(c1, d1, e1);
                AssertMatchesExact(s0, s1, distRelTol: 1e-8, distAbsFloor: 1e-9, label: $"rand_{i}");

                // Symmetry: dist(s0, s1) == dist(s1, s0)
                double dAB = DistSegment3Segment3.MinDistance(s0, s1);
                double dBA = DistSegment3Segment3.MinDistance(s1, s0);
                Assert.True(Math.Abs(dAB - dBA) <= 1e-10 * Math.Max(1.0, dAB), $"symmetry_{i}: {dAB} vs {dBA}");
            }
        }

        [Fact]
        public void SimilarityInvariance_AllFramesAndExactPowerOfTwoScaling()
        {
            var baseCases = new (string name, Segment3d s0, Segment3d s1)[] {
                ("skew", new Segment3d(new Vector3d(-2, 0, 0), new Vector3d(2, 0, 0)), new Segment3d(new Vector3d(0, -2, 1.5), new Vector3d(0, 2, 1.5))),
                ("endpoint_clamped", new Segment3d(new Vector3d(0, 0, 0), new Vector3d(3, 1, 0)), new Segment3d(new Vector3d(5, 2, 1), new Vector3d(8, 4, 2))),
                ("parallel_overlap", new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0)), new Segment3d(new Vector3d(2, 1, 2), new Vector3d(12, 1, 2))),
                ("near_parallel_skew", new Segment3d(new Vector3d(0, 0, 0), new Vector3d(1000, 0, 0)), new Segment3d(new Vector3d(0, -0.5, 0.25), new Vector3d(1000, 0.5, 0.25))),
                ("zero_length", new Segment3d(new Vector3d(3, 4, 5), new Vector3d(3, 4, 5)), new Segment3d(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0)))
            };

            foreach (var (name, b0, b1) in baseCases) {
                var rRef = new DistSegment3Segment3(b0, b1).Compute();
                double dRef = Math.Sqrt(rRef.DistanceSquared);

                foreach (Similarity sim in Similarity.All()) {
                    Segment3d t0 = new Segment3d(sim.Apply(b0.Center), sim.ApplyDirection(b0.Direction), b0.Extent * sim.Scale);
                    Segment3d t1 = new Segment3d(sim.Apply(b1.Center), sim.ApplyDirection(b1.Direction), b1.Extent * sim.Scale);
                    var r = new DistSegment3Segment3(t0, t1).Compute();
                    double dScaled = Math.Sqrt(r.DistanceSquared) / sim.Scale;

                    if (sim.IsExact) {
                        Assert.Equal(dRef, dScaled);
                        Assert.Equal(rRef.Segment1Parameter, r.Segment1Parameter / sim.Scale);
                        Assert.Equal(rRef.Segment2Parameter, r.Segment2Parameter / sim.Scale);
                    } else {
                        double tol = 1e-8 * Math.Max(1.0, dRef) + 64.0 * sim.Resolution(1000.0);
                        Assert.True(Math.Abs(dScaled - dRef) <= tol, $"{name} {sim.Name}: {dScaled} vs {dRef} (tol={tol})");
                    }
                }
            }
        }

        [Fact]
        public void ReuseAndDeterminism_MutatingSegmentsResetsCacheAndMatchesFresh()
        {
            var a0 = new Segment3d(new Vector3d(0, 0, 0), new Vector3d(4, 0, 0));
            var a1 = new Segment3d(new Vector3d(2, 3, 0), new Vector3d(2, 7, 0));
            var b0 = new Segment3d(new Vector3d(-1, 0, 2), new Vector3d(3, 4, 2));
            var b1 = new Segment3d(new Vector3d(5, -2, 0), new Vector3d(5, 6, 4));

            var q = new DistSegment3Segment3(a0, a1);
            double d1 = q.Get();
            Assert.Equal(3.0, d1, 14);
            Assert.Equal(d1, q.Get()); // cached

            q.Segment1 = b0;
            Assert.Equal(-1.0, q.DistanceSquared);
            q.Segment2 = b1;
            double d2 = q.Get();

            var fresh = new DistSegment3Segment3(b0, b1).Compute();
            Assert.Equal(fresh.DistanceSquared, q.DistanceSquared);
            Assert.Equal(fresh.Segment1Closest, q.Segment1Closest);
            Assert.Equal(fresh.Segment2Closest, q.Segment2Closest);
            Assert.Equal(fresh.Segment1Parameter, q.Segment1Parameter);
            Assert.Equal(fresh.Segment2Parameter, q.Segment2Parameter);

            // Mutating Segment2 alone (after DistanceSquared is cached) must also reset the cache and recompute.
            var b1Moved = new Segment3d(new Vector3d(5, -2, 10), new Vector3d(5, 6, 14));
            Assert.True(q.DistanceSquared >= 0.0);
            q.Segment2 = b1Moved;
            Assert.Equal(-1.0, q.DistanceSquared);
            double d3 = q.Get();
            var freshMoved = new DistSegment3Segment3(b0, b1Moved).Compute();
            Assert.NotEqual(d2, d3);
            Assert.Equal(freshMoved.DistanceSquared, q.DistanceSquared);
            Assert.Equal(freshMoved.Segment1Closest, q.Segment1Closest);
            Assert.Equal(freshMoved.Segment2Closest, q.Segment2Closest);
            Assert.Equal(freshMoved.Segment1Parameter, q.Segment1Parameter);
            Assert.Equal(freshMoved.Segment2Parameter, q.Segment2Parameter);
        }

        [Fact]
        public void SmallAngleSkew_RefinementKeepsClosestConnectorOrthogonalToBothSegments()
        {
            // Below SmallDetThreshold (n2 < 1e-4), independent Cramer-rule dot products (w x d1).n / n2 and
            // (w x d0).n / n2 accumulate ~1e-13 longitudinal mismatch between t0 and t1 on a 1e-5 skew gap
            // (> 1e-8 * len, ~25,000 ULPs in squared distance). The post-solve orthogonal projection refinement
            // restores O(eps * len) alignment between Segment1Closest and Segment2Closest.
            Vector3d d0 = new Vector3d(1.0, 2.0, 3.0).Normalized;
            Vector3d u = new Vector3d(-2.0, 1.0, 0.0).Normalized;
            Vector3d v = d0.Cross(u).Normalized;

            foreach (double theta in new[] { 1.05e-8, 2.0e-8 }) {
                Vector3d d1 = (d0 + theta * u).Normalized;
                var s0 = new Segment3d(Vector3d.Zero, d0, 1.0);
                var s1 = new Segment3d(0.5 * d0 + (0.5 * theta) * u + 1e-5 * v, d1, 1.0);

                var q = new DistSegment3Segment3(s0, s1).Compute();
                Vector3d conn = q.Segment1Closest - q.Segment2Closest;
                double len = conn.Length;

                Assert.InRange(len, 1e-5 - 1e-13, 1e-5 + 1e-13);
                Assert.True(Math.Abs(conn.Dot(d0)) <= 1e-10 * len,
                    $"theta={theta:E2}: |conn.d0|={Math.Abs(conn.Dot(d0)):E3} (len={len:G17})");
                Assert.True(Math.Abs(conn.Dot(d1)) <= 1e-10 * len,
                    $"theta={theta:E2}: |conn.d1|={Math.Abs(conn.Dot(d1)):E3} (len={len:G17})");
            }
        }
    }
}
