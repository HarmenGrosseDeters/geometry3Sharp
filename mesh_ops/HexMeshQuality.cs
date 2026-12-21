// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    /// <summary>
    /// Summary quality statistics for a hexahedral mesh computed by <see cref="HexMeshQuality.Measure"/>.
    /// Scaled Jacobian follows Verdict (SAND2007-1751) over all 8 corner triples plus the 9th principal-axes triple.
    /// </summary>
    public class HexQualityStatistics
    {
        /// <summary> Number of hexahedra evaluated. </summary>
        public int Hexes;
        /// <summary> Number of hexahedra failing exact validity (<see cref="HexMeshQuality.IsHexValid"/>). </summary>
        public int Invalid;
        /// <summary> Sum of signed hex volumes computed via the exact symmetric trilinear formula (average of the two complementary 5-tetrahedron decompositions). </summary>
        public double TotalVolume;
        /// <summary> Minimum Scaled Jacobian across all hexahedra (-1 if invalid or empty). </summary>
        public double MinScaledJacobian;
        /// <summary> Arithmetic mean Scaled Jacobian across all hexahedra (0 if empty). </summary>
        public double AverageScaledJacobian;
        /// <summary> 1st-percentile Scaled Jacobian across all hexahedra (0 if empty). </summary>
        public double Percentile01ScaledJacobian;
    }

    /// <summary>
    /// Exact validity oracle and Verdict (SAND2007-1751) Scaled Jacobian quality measures for hexahedral meshes.
    /// Every hex uses standard VTK vertex ordering: bottom face (0,1,2,3) counter-clockwise viewed from +Z,
    /// top face (4,5,6,7) directly above (0,1,2,3).
    /// All quality formulas use IEEE 754 arithmetic and <see cref="Math.Sqrt"/> only. Exact orientation checks use
    /// <see cref="ExactPredicates.Orient3d(Vector3d, Vector3d, Vector3d, Vector3d)"/> on the 8 corner tetrahedra, and a
    /// power-of-two scaled floating-point filter with an exact <see cref="BigInteger"/> fallback on the 9th principal-axes subtet.
    /// </summary>
    public static class HexMeshQuality
    {
        /// <summary> Six outward-oriented quad faces per hex in VTK vertex order. </summary>
        internal static readonly int[][] LocalFaces = {
            new[] { 0, 3, 2, 1 },
            new[] { 4, 5, 6, 7 },
            new[] { 0, 1, 5, 4 },
            new[] { 1, 2, 6, 5 },
            new[] { 2, 3, 7, 6 },
            new[] { 3, 0, 4, 7 }
        };

        /// <summary> Twelve edges per hex in VTK vertex order. </summary>
        internal static readonly int[][] LocalEdges = {
            new[] { 0, 1 }, new[] { 1, 2 }, new[] { 2, 3 }, new[] { 3, 0 },
            new[] { 4, 5 }, new[] { 5, 6 }, new[] { 6, 7 }, new[] { 7, 4 },
            new[] { 0, 4 }, new[] { 1, 5 }, new[] { 2, 6 }, new[] { 3, 7 }
        };

        /// <summary>
        /// Eight corner tetrahedra per hex as {i0, i1, i2, origin} such that
        /// ExactPredicates.Orient3d(origin, i0, i1, i2) &gt; 0 matches positive corner volume.
        /// </summary>
        internal static readonly int[][] CornerTets = {
            new[] { 1, 3, 4, 0 },
            new[] { 2, 0, 5, 1 },
            new[] { 3, 1, 6, 2 },
            new[] { 0, 2, 7, 3 },
            new[] { 7, 5, 0, 4 },
            new[] { 4, 6, 1, 5 },
            new[] { 5, 7, 2, 6 },
            new[] { 6, 4, 3, 7 }
        };

        static bool IsFinite(double v) => Math.Abs(v) <= double.MaxValue;

        static bool IsFinite(in Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        static Vector3d NormalizeOrZero(in Vector3d v, out bool ok)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!IsFinite(m) || m == 0.0) {
                ok = false;
                return Vector3d.Zero;
            }
            double vx = v.x / m;
            double vy = v.y / m;
            double vz = v.z / m;
            double l2 = vx * vx + vy * vy + vz * vz;
            if (!IsFinite(l2) || l2 <= 0.0) {
                ok = false;
                return Vector3d.Zero;
            }
            double invL = 1.0 / Math.Sqrt(l2);
            Vector3d n = new Vector3d(vx * invL, vy * invL, vz * invL);
            ok = IsFinite(n);
            return n;
        }

        static double Triple(in Vector3d a, in Vector3d b, in Vector3d c)
        {
            return a.Dot(b.Cross(c));
        }

        /// <summary> Exact IEEE 754 ceiling binary exponent so 2^exp &gt;= extent &gt; 2^(exp-1). </summary>
        static int PowerScaleExp(double extent)
        {
            long bits = BitConverter.DoubleToInt64Bits(extent);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long mant = bits & ((1L << 52) - 1L);
            if (rawExp == 0) {
                if (mant == 0L) return 0;
                int e = -1022;
                while ((mant & (1L << 52)) == 0) {
                    mant <<= 1;
                    e--;
                }
                return mant == (1L << 52) ? e : e + 1;
            }
            int exp = rawExp - 1023;
            return mant == 0L ? exp : exp + 1;
        }

        static double MaxAbsComp(in Vector3d v)
        {
            double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
            double m = ax > ay ? ax : ay;
            return m > az ? m : az;
        }

        static Vector3d ScaleVec(in Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static void DecomposeDouble(double d, out long mant, out int exp)
        {
            long bits = BitConverter.DoubleToInt64Bits(d);
            if ((bits & 0x7FFFFFFFFFFFFFFFL) == 0L) {
                mant = 0L;
                exp = 0;
                return;
            }
            bool neg = bits < 0;
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & ((1L << 52) - 1L);
            if (rawExp == 0) {
                exp = -1074;
                mant = frac;
            } else {
                exp = rawExp - 1075;
                mant = (1L << 52) | frac;
            }
            if (neg) mant = -mant;
        }

        static int PrincipalAxesSignExact(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7)
        {
            var pts = new[] { p0, p1, p2, p3, p4, p5, p6, p7 };
            var x0 = new BigInteger[3];
            var x1 = new BigInteger[3];
            var x2 = new BigInteger[3];

            // Scaling each coordinate axis by a strictly positive 2^-minExp[c] preserves the sign of det([x0, x1, x2]).
            for (int c = 0; c < 3; c++) {
                var mants = new long[8];
                var exps = new int[8];
                int minExp = int.MaxValue;
                for (int i = 0; i < 8; i++) {
                    double v = c == 0 ? pts[i].x : (c == 1 ? pts[i].y : pts[i].z);
                    DecomposeDouble(v, out mants[i], out exps[i]);
                    if (mants[i] != 0L && exps[i] < minExp) minExp = exps[i];
                }
                if (minExp == int.MaxValue) return 0;

                var q = new BigInteger[8];
                for (int i = 0; i < 8; i++) {
                    q[i] = mants[i] == 0L ? BigInteger.Zero : (new BigInteger(mants[i]) << (exps[i] - minExp));
                }
                x0[c] = (q[1] - q[0]) + (q[2] - q[3]) + (q[5] - q[4]) + (q[6] - q[7]);
                x1[c] = (q[3] - q[0]) + (q[2] - q[1]) + (q[7] - q[4]) + (q[6] - q[5]);
                x2[c] = (q[4] - q[0]) + (q[5] - q[1]) + (q[6] - q[2]) + (q[7] - q[3]);
            }

            BigInteger det = x0[0] * (x1[1] * x2[2] - x1[2] * x2[1])
                           - x0[1] * (x1[0] * x2[2] - x1[2] * x2[0])
                           + x0[2] * (x1[0] * x2[1] - x1[1] * x2[0]);
            return det.Sign;
        }

        static bool IsScaledSafe(in Vector3d p, in Vector3d s)
        {
            const double minSafe = 1e-250;
            return (p.x == 0.0 || Math.Abs(s.x) >= minSafe)
                && (p.y == 0.0 || Math.Abs(s.y) >= minSafe)
                && (p.z == 0.0 || Math.Abs(s.z) >= minSafe);
        }

        /// <summary>
        /// Attempts to certify the sign (+1 or -1) of det([x0, x1, x2]) for the 9th principal-axes subtet using an
        /// overflow-free power-of-two scaled floating-point filter. Returns <c>false</c> (setting <paramref name="sign"/> to 0)
        /// whenever the scaled coordinates risk underflow or the determinant lies within the error bound.
        /// </summary>
        internal static bool TryPrincipalAxesFilter(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7,
            out int sign)
        {
            sign = 0;
            double maxP = MaxAbsComp(p0);
            maxP = Math.Max(maxP, MaxAbsComp(p1));
            maxP = Math.Max(maxP, MaxAbsComp(p2));
            maxP = Math.Max(maxP, MaxAbsComp(p3));
            maxP = Math.Max(maxP, MaxAbsComp(p4));
            maxP = Math.Max(maxP, MaxAbsComp(p5));
            maxP = Math.Max(maxP, MaxAbsComp(p6));
            maxP = Math.Max(maxP, MaxAbsComp(p7));
            if (!(maxP > 0.0) || !IsFinite(maxP)) return false;

            int shift = -PowerScaleExp(maxP);
            Vector3d s0 = ScaleVec(p0, shift), s1 = ScaleVec(p1, shift), s2 = ScaleVec(p2, shift), s3 = ScaleVec(p3, shift);
            Vector3d s4 = ScaleVec(p4, shift), s5 = ScaleVec(p5, shift), s6 = ScaleVec(p6, shift), s7 = ScaleVec(p7, shift);

            // Guard against underflow/subnormal rounding inside the filter: check the UNSCALED component
            // so a non-zero coordinate that underflows to 0.0 on mixed-exponent input falls back to exact BigInteger.
            bool filterSafe =
                IsScaledSafe(p0, s0) && IsScaledSafe(p1, s1) && IsScaledSafe(p2, s2) && IsScaledSafe(p3, s3) &&
                IsScaledSafe(p4, s4) && IsScaledSafe(p5, s5) && IsScaledSafe(p6, s6) && IsScaledSafe(p7, s7);

            if (filterSafe) {
                Vector3d x0 = (s1 - s0) + (s2 - s3) + (s5 - s4) + (s6 - s7);
                Vector3d x1 = (s3 - s0) + (s2 - s1) + (s7 - s4) + (s6 - s5);
                Vector3d x2 = (s4 - s0) + (s5 - s1) + (s6 - s2) + (s7 - s3);
                double det = Triple(x0, x1, x2);

                const double u = 1.0 / 9007199254740992.0; // 2^-53
                double sumX = Math.Abs(s0.x) + Math.Abs(s1.x) + Math.Abs(s2.x) + Math.Abs(s3.x)
                            + Math.Abs(s4.x) + Math.Abs(s5.x) + Math.Abs(s6.x) + Math.Abs(s7.x);
                double sumY = Math.Abs(s0.y) + Math.Abs(s1.y) + Math.Abs(s2.y) + Math.Abs(s3.y)
                            + Math.Abs(s4.y) + Math.Abs(s5.y) + Math.Abs(s6.y) + Math.Abs(s7.y);
                double sumZ = Math.Abs(s0.z) + Math.Abs(s1.z) + Math.Abs(s2.z) + Math.Abs(s3.z)
                            + Math.Abs(s4.z) + Math.Abs(s5.z) + Math.Abs(s6.z) + Math.Abs(s7.z);
                double delta = 8.0 * u * Math.Max(sumX, Math.Max(sumY, sumZ));
                double m0 = MaxAbsComp(x0) + delta;
                double m1 = MaxAbsComp(x1) + delta;
                double m2 = MaxAbsComp(x2) + delta;
                // Each component of x0/x1/x2 sums 4 differences (rounding error <= 4u * sum <= delta/2).
                // By multilinearity, input perturbation changes det by at most 6 * delta * (m1*m2 + m0*m2 + m0*m1),
                // and triple-product rounding is bounded by 32u * m0*m1*m2 (implied by the delta term; kept explicitly).
                double bound = 6.0 * delta * (m1 * m2 + m0 * m2 + m0 * m1) + 32.0 * u * m0 * m1 * m2;
                if (IsFinite(det) && IsFinite(bound)) {
                    if (det > bound) { sign = 1; return true; }
                    if (-det > bound) { sign = -1; return true; }
                }
            }

            return false;
        }

        /// <summary>
        /// Exact sign (+1, 0, -1) of det([x0, x1, x2]) for the 9th principal-axes subtet.
        /// Uses an overflow-free power-of-two scaled floating-point filter with an exact BigInteger fallback.
        /// </summary>
        internal static int PrincipalAxesSign(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7)
        {
            int sign;
            if (TryPrincipalAxesFilter(p0, p1, p2, p3, p4, p5, p6, p7, out sign))
                return sign;
            return PrincipalAxesSignExact(p0, p1, p2, p3, p4, p5, p6, p7);
        }

        static bool HasPositiveScaledVolume(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7,
            out double scaledVol)
        {
            double maxP = MaxAbsComp(p0);
            maxP = Math.Max(maxP, MaxAbsComp(p1));
            maxP = Math.Max(maxP, MaxAbsComp(p2));
            maxP = Math.Max(maxP, MaxAbsComp(p3));
            maxP = Math.Max(maxP, MaxAbsComp(p4));
            maxP = Math.Max(maxP, MaxAbsComp(p5));
            maxP = Math.Max(maxP, MaxAbsComp(p6));
            maxP = Math.Max(maxP, MaxAbsComp(p7));
            if (!(maxP > 0.0) || !IsFinite(maxP)) {
                scaledVol = 0.0;
                return false;
            }
            int shift = -PowerScaleExp(maxP);
            Vector3d s0 = ScaleVec(p0, shift), s1 = ScaleVec(p1, shift), s2 = ScaleVec(p2, shift), s3 = ScaleVec(p3, shift);
            Vector3d s4 = ScaleVec(p4, shift), s5 = ScaleVec(p5, shift), s6 = ScaleVec(p6, shift), s7 = ScaleVec(p7, shift);
            Vector3d d1 = s1 - s0, d2 = s2 - s0, d3 = s3 - s0, d4 = s4 - s0, d5 = s5 - s0, d6 = s6 - s0, d7 = s7 - s0;
            double maxD = MaxAbsComp(d1);
            maxD = Math.Max(maxD, MaxAbsComp(d2));
            maxD = Math.Max(maxD, MaxAbsComp(d3));
            maxD = Math.Max(maxD, MaxAbsComp(d4));
            maxD = Math.Max(maxD, MaxAbsComp(d5));
            maxD = Math.Max(maxD, MaxAbsComp(d6));
            maxD = Math.Max(maxD, MaxAbsComp(d7));
            if (!(maxD > 0.0) || !IsFinite(maxD)) {
                scaledVol = 0.0;
                return false;
            }
            int shift2 = -PowerScaleExp(maxD);
            Vector3d q0 = Vector3d.Zero;
            Vector3d q1 = ScaleVec(d1, shift2), q2 = ScaleVec(d2, shift2), q3 = ScaleVec(d3, shift2);
            Vector3d q4 = ScaleVec(d4, shift2), q5 = ScaleVec(d5, shift2), q6 = ScaleVec(d6, shift2), q7 = ScaleVec(d7, shift2);
            scaledVol = HexVolume(q0, q1, q2, q3, q4, q5, q6, q7);
            return IsFinite(scaledVol) && scaledVol > 0.0;
        }

        /// <summary>
        /// Computes the Verdict (SAND2007-1751) Scaled Jacobian of one hexahedron as the minimum normalized determinant
        /// over all 8 corner edge triples and the 9th principal-axes triple (x0, x1, x2).
        /// Returns -1 if any vertex is non-finite, any edge or principal axis has zero length, or the value exceeds 1.0001.
        /// </summary>
        public static double ScaledJacobian(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7)
        {
            if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2) || !IsFinite(p3) ||
                !IsFinite(p4) || !IsFinite(p5) || !IsFinite(p6) || !IsFinite(p7))
                return -1.0;

            Vector3d e0 = p1 - p0, e1 = p2 - p1, e2 = p3 - p2, e3 = p3 - p0;
            Vector3d e4 = p4 - p0, e5 = p5 - p1, e6 = p6 - p2, e7 = p7 - p3;
            Vector3d e8 = p5 - p4, e9 = p6 - p5, e10 = p7 - p6, e11 = p7 - p4;
            if (!IsFinite(e0) || !IsFinite(e1) || !IsFinite(e2) || !IsFinite(e3) ||
                !IsFinite(e4) || !IsFinite(e5) || !IsFinite(e6) || !IsFinite(e7) ||
                !IsFinite(e8) || !IsFinite(e9) || !IsFinite(e10) || !IsFinite(e11))
                return -1.0;

            double maxE = MaxAbsComp(e0);
            maxE = Math.Max(maxE, MaxAbsComp(e1));
            maxE = Math.Max(maxE, MaxAbsComp(e2));
            maxE = Math.Max(maxE, MaxAbsComp(e3));
            maxE = Math.Max(maxE, MaxAbsComp(e4));
            maxE = Math.Max(maxE, MaxAbsComp(e5));
            maxE = Math.Max(maxE, MaxAbsComp(e6));
            maxE = Math.Max(maxE, MaxAbsComp(e7));
            maxE = Math.Max(maxE, MaxAbsComp(e8));
            maxE = Math.Max(maxE, MaxAbsComp(e9));
            maxE = Math.Max(maxE, MaxAbsComp(e10));
            maxE = Math.Max(maxE, MaxAbsComp(e11));
            if (!(maxE > 0.0) || !IsFinite(maxE))
                return -1.0;

            int shift = -PowerScaleExp(maxE);
            Vector3d s0 = ScaleVec(e0, shift), s1 = ScaleVec(e1, shift), s2 = ScaleVec(e2, shift), s3 = ScaleVec(e3, shift);
            Vector3d s4 = ScaleVec(e4, shift), s5 = ScaleVec(e5, shift), s6 = ScaleVec(e6, shift), s7 = ScaleVec(e7, shift);
            Vector3d s8 = ScaleVec(e8, shift), s9 = ScaleVec(e9, shift), s10 = ScaleVec(e10, shift), s11 = ScaleVec(e11, shift);

            bool ok0, ok1, ok2, ok3, ok4, ok5, ok6, ok7, ok8, ok9, ok10, ok11, okx0, okx1, okx2;
            Vector3d l0 = NormalizeOrZero(s0, out ok0);
            Vector3d l1 = NormalizeOrZero(s1, out ok1);
            Vector3d l2 = NormalizeOrZero(s2, out ok2);
            Vector3d l3 = NormalizeOrZero(s3, out ok3);
            Vector3d l4 = NormalizeOrZero(s4, out ok4);
            Vector3d l5 = NormalizeOrZero(s5, out ok5);
            Vector3d l6 = NormalizeOrZero(s6, out ok6);
            Vector3d l7 = NormalizeOrZero(s7, out ok7);
            Vector3d l8 = NormalizeOrZero(s8, out ok8);
            Vector3d l9 = NormalizeOrZero(s9, out ok9);
            Vector3d l10 = NormalizeOrZero(s10, out ok10);
            Vector3d l11 = NormalizeOrZero(s11, out ok11);

            Vector3d x0 = NormalizeOrZero(s0 - s2 + s8 - s10, out okx0);
            Vector3d x1 = NormalizeOrZero(s3 + s1 + s11 + s9, out okx1);
            Vector3d x2 = NormalizeOrZero(s4 + s5 + s6 + s7, out okx2);

            if (!(ok0 && ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7 &&
                  ok8 && ok9 && ok10 && ok11 && okx0 && okx1 && okx2))
                return -1.0;

            double msj = Triple(l0, l3, l4);
            msj = Math.Min(msj, Triple(l1, -l0, l5));
            msj = Math.Min(msj, Triple(l2, -l1, l6));
            msj = Math.Min(msj, Triple(-l3, -l2, l7));
            msj = Math.Min(msj, Triple(l11, l8, -l4));
            msj = Math.Min(msj, Triple(-l8, l9, -l5));
            msj = Math.Min(msj, Triple(-l9, l10, -l6));
            msj = Math.Min(msj, Triple(-l10, -l11, -l7));
            msj = Math.Min(msj, Triple(x0, x1, x2));
            if (!IsFinite(msj) || msj > 1.0001) return -1.0;
            return msj;
        }

        /// <summary>
        /// Exact validity check for a single hexahedron: all 8 vertices finite, all 8 corner tetrahedra and the 9th
        /// principal-axes triple strictly positive (exact orientations, with power-of-two scaled filter and BigInteger fallback),
        /// Verdict <see cref="ScaledJacobian"/> strictly positive, and positive scaled trilinear hex volume
        /// (power-of-two scaled IEEE 754 double check matching <see cref="NotValidReason"/>).
        /// </summary>
        public static bool IsHexValid(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7,
            out double scaledJacobian)
        {
            scaledJacobian = -1.0;
            if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2) || !IsFinite(p3) ||
                !IsFinite(p4) || !IsFinite(p5) || !IsFinite(p6) || !IsFinite(p7))
                return false;

            if (ExactPredicates.Orient3d(p0, p1, p3, p4) <= 0 ||
                ExactPredicates.Orient3d(p1, p2, p0, p5) <= 0 ||
                ExactPredicates.Orient3d(p2, p3, p1, p6) <= 0 ||
                ExactPredicates.Orient3d(p3, p0, p2, p7) <= 0 ||
                ExactPredicates.Orient3d(p4, p7, p5, p0) <= 0 ||
                ExactPredicates.Orient3d(p5, p4, p6, p1) <= 0 ||
                ExactPredicates.Orient3d(p6, p5, p7, p2) <= 0 ||
                ExactPredicates.Orient3d(p7, p6, p4, p3) <= 0)
                return false;

            if (PrincipalAxesSign(p0, p1, p2, p3, p4, p5, p6, p7) <= 0)
                return false;

            double sj = ScaledJacobian(p0, p1, p2, p3, p4, p5, p6, p7);
            if (!IsFinite(sj) || sj <= 0.0) {
                scaledJacobian = sj;
                return false;
            }

            double scaledVol;
            if (!HasPositiveScaledVolume(p0, p1, p2, p3, p4, p5, p6, p7, out scaledVol)) {
                scaledJacobian = -1.0;
                return false;
            }

            scaledJacobian = sj;
            return true;
        }

        static double SignedTetVolume(in Vector3d a, in Vector3d b, in Vector3d c, in Vector3d d)
        {
            return (b - a).Cross(c - a).Dot(d - a) / 6.0;
        }

        /// <summary>
        /// Exact signed volume of a trilinear hexahedron computed as the average of the two complementary
        /// 5-tetrahedron decompositions (equal to the 24-tet face-centroid volume and invariant under all 24 cube rotations).
        /// Direct calls are subject to IEEE 754 double range (intermediate tet products overflow around edge length ~1e103).
        /// </summary>
        public static double HexVolume(
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7)
        {
            double volA = SignedTetVolume(p0, p1, p3, p4)
                        + SignedTetVolume(p1, p2, p3, p6)
                        + SignedTetVolume(p1, p4, p5, p6)
                        + SignedTetVolume(p3, p4, p6, p7)
                        + SignedTetVolume(p1, p3, p4, p6);
            double volB = SignedTetVolume(p0, p1, p2, p5)
                        + SignedTetVolume(p0, p2, p3, p7)
                        + SignedTetVolume(p0, p5, p7, p4)
                        + SignedTetVolume(p2, p5, p6, p7)
                        + SignedTetVolume(p0, p5, p2, p7);
            return 0.5 * volA + 0.5 * volB;
        }

        struct DirectedQuadKey : IEquatable<DirectedQuadKey>
        {
            public readonly int A, B, C, D;

            public DirectedQuadKey(int a, int b, int c, int d)
            {
                if (b < a && b <= c && b <= d) { A = b; B = c; C = d; D = a; }
                else if (c < a && c <= b && c <= d) { A = c; B = d; C = a; D = b; }
                else if (d < a && d <= b && d <= c) { A = d; B = a; C = b; D = c; }
                else { A = a; B = b; C = c; D = d; }
            }

            public DirectedQuadKey Reversed() => new DirectedQuadKey(A, D, C, B);

            public bool Equals(DirectedQuadKey other) =>
                A == other.A && B == other.B && C == other.C && D == other.D;

            public override bool Equals(object obj) => obj is DirectedQuadKey other && Equals(other);

            public override int GetHashCode()
            {
                unchecked {
                    int h = A * 73856093;
                    h = (h * 397) ^ B;
                    h = (h * 397) ^ C;
                    h = (h * 397) ^ D;
                    return h;
                }
            }
        }

        struct DirectedEdgeKey : IEquatable<DirectedEdgeKey>
        {
            public readonly int A, B;
            public DirectedEdgeKey(int a, int b) { A = a; B = b; }
            public bool Equals(DirectedEdgeKey other) => A == other.A && B == other.B;
            public override bool Equals(object obj) => obj is DirectedEdgeKey other && Equals(other);
            public override int GetHashCode()
            {
                unchecked { return (A * 397) ^ B; }
            }
        }

        /// <summary>
        /// Independent exact validity check for a hexahedral mesh. Returns <c>null</c> if valid, otherwise the first
        /// violation found: finite vertices, valid distinct indices, all 8 corner tets strictly positive under
        /// <see cref="ExactPredicates.Orient3d(Vector3d, Vector3d, Vector3d, Vector3d)"/>, the 9th principal-axes triple
        /// strictly positive under the scaled filter with exact <see cref="BigInteger"/> fallback,
        /// strictly positive Verdict <see cref="ScaledJacobian"/>, positive hex volume, opposite-oriented internal face
        /// pairing, and a non-empty closed 2-manifold quad boundary (every vertex has a single quad fan cycle).
        /// </summary>
        public static string NotValidReason(IReadOnlyList<Vector3d> vertices, IReadOnlyList<int[]> hexes)
        {
            if (vertices == null) return "vertices list is null";
            if (hexes == null) return "hexes list is null";
            if (vertices.Count == 0) return "zero vertices";
            if (hexes.Count == 0) return "zero hexes";

            int nv = vertices.Count;
            for (int i = 0; i < nv; i++) {
                Vector3d v = vertices[i];
                if (!IsFinite(v))
                    return "non-finite vertex " + i;
            }

            if (hexes.Count > int.MaxValue / 6)
                return "too many hexes";
            var faces = new Dictionary<DirectedQuadKey, int>(hexes.Count * 6);
            for (int hid = 0; hid < hexes.Count; hid++) {
                int[] h = hexes[hid];
                if (h == null || h.Length != 8)
                    return "hex " + hid + " does not have 8 vertices";

                for (int i = 0; i < 8; i++) {
                    if (h[i] < 0 || h[i] >= nv)
                        return "hex " + hid + " has vertex index out of range";
                    for (int j = i + 1; j < 8; j++) {
                        if (h[i] == h[j])
                            return "hex " + hid + " repeats vertex " + h[i];
                    }
                }

                Vector3d p0 = vertices[h[0]], p1 = vertices[h[1]], p2 = vertices[h[2]], p3 = vertices[h[3]];
                Vector3d p4 = vertices[h[4]], p5 = vertices[h[5]], p6 = vertices[h[6]], p7 = vertices[h[7]];

                if (ExactPredicates.Orient3d(p0, p1, p3, p4) <= 0 ||
                    ExactPredicates.Orient3d(p1, p2, p0, p5) <= 0 ||
                    ExactPredicates.Orient3d(p2, p3, p1, p6) <= 0 ||
                    ExactPredicates.Orient3d(p3, p0, p2, p7) <= 0 ||
                    ExactPredicates.Orient3d(p4, p7, p5, p0) <= 0 ||
                    ExactPredicates.Orient3d(p5, p4, p6, p1) <= 0 ||
                    ExactPredicates.Orient3d(p6, p5, p7, p2) <= 0 ||
                    ExactPredicates.Orient3d(p7, p6, p4, p3) <= 0)
                    return "hex " + hid + " has a non-positive corner orientation";

                if (PrincipalAxesSign(p0, p1, p2, p3, p4, p5, p6, p7) <= 0)
                    return "hex " + hid + " has a non-positive principal-axes orientation";

                double sj = ScaledJacobian(p0, p1, p2, p3, p4, p5, p6, p7);
                if (!IsFinite(sj) || sj <= 0.0)
                    return "hex " + hid + " has non-positive ScaledJacobian (" + sj + ")";

                double vol;
                if (!HasPositiveScaledVolume(p0, p1, p2, p3, p4, p5, p6, p7, out vol))
                    return "hex " + hid + " has non-positive volume (" + vol + ")";

                for (int f = 0; f < 6; f++) {
                    int[] lf = LocalFaces[f];
                    var fk = new DirectedQuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    if (faces.ContainsKey(fk))
                        return "a quad face occurs twice with the same orientation (hex " + hid + ")";
                    faces[fk] = hid;
                }
            }

            var boundaryQuads = new List<DirectedQuadKey>();
            foreach (var kv in faces) {
                if (!faces.ContainsKey(kv.Key.Reversed()))
                    boundaryQuads.Add(kv.Key);
            }
            if (boundaryQuads.Count == 0)
                return "empty boundary";
            if (boundaryQuads.Count > int.MaxValue / 4)
                return "too many boundary quads";

            var edgeToQuad = new Dictionary<DirectedEdgeKey, int>(boundaryQuads.Count * 4);
            var vtxQuads = new Dictionary<int, List<int>>();
            for (int qi = 0; qi < boundaryQuads.Count; qi++) {
                DirectedQuadKey q = boundaryQuads[qi];
                int[] qv = { q.A, q.B, q.C, q.D };
                for (int j = 0; j < 4; j++) {
                    int u = qv[j], v = qv[(j + 1) & 3];
                    var ek = new DirectedEdgeKey(u, v);
                    if (edgeToQuad.ContainsKey(ek))
                        return "a boundary edge occurs twice with the same direction";
                    edgeToQuad[ek] = qi;
                    List<int> list;
                    if (!vtxQuads.TryGetValue(u, out list)) {
                        list = new List<int>(4);
                        vtxQuads[u] = list;
                    }
                    list.Add(qi);
                }
            }

            foreach (var kv in edgeToQuad) {
                if (!edgeToQuad.ContainsKey(new DirectedEdgeKey(kv.Key.B, kv.Key.A)))
                    return "the boundary is not closed";
            }

            foreach (var kv in vtxQuads) {
                int v = kv.Key;
                List<int> fan = kv.Value;
                int start = fan[0];
                int cur = start;
                int count = 0;
                do {
                    DirectedQuadKey q = boundaryQuads[cur];
                    int w;
                    if (q.A == v) w = q.D;
                    else if (q.B == v) w = q.A;
                    else if (q.C == v) w = q.B;
                    else w = q.C;
                    if (!edgeToQuad.TryGetValue(new DirectedEdgeKey(v, w), out cur))
                        return "the boundary is not closed";
                    count++;
                } while (cur != start && count <= fan.Count);

                if (count != fan.Count)
                    return "the boundary is not a manifold at vertex " + v;
            }

            return null;
        }

        /// <summary> Computes Verdict Scaled Jacobian statistics and total signed volume for a hexahedral mesh. </summary>
        public static HexQualityStatistics Measure(IReadOnlyList<Vector3d> vertices, IReadOnlyList<int[]> hexes)
        {
            var stats = new HexQualityStatistics();
            if (vertices == null || hexes == null || hexes.Count == 0)
                return stats;

            int n = hexes.Count;
            stats.Hexes = n;
            var sjs = new double[n];
            double sumSJ = 0.0;
            double totalVol = 0.0;
            double minSJ = double.MaxValue;
            int invalid = 0;
            int nv = vertices.Count;

            for (int hid = 0; hid < n; hid++) {
                int[] h = hexes[hid];
                bool indicesOk = h != null && h.Length == 8;
                if (indicesOk) {
                    for (int i = 0; i < 8 && indicesOk; i++) {
                        if (h[i] < 0 || h[i] >= nv) { indicesOk = false; break; }
                        for (int j = i + 1; j < 8; j++) {
                            if (h[i] == h[j]) { indicesOk = false; break; }
                        }
                    }
                }
                if (!indicesOk) {
                    invalid++;
                    sjs[hid] = -1.0;
                    sumSJ += -1.0;
                    minSJ = -1.0;
                    continue;
                }

                Vector3d p0 = vertices[h[0]], p1 = vertices[h[1]], p2 = vertices[h[2]], p3 = vertices[h[3]];
                Vector3d p4 = vertices[h[4]], p5 = vertices[h[5]], p6 = vertices[h[6]], p7 = vertices[h[7]];

                double sj;
                bool valid = IsHexValid(p0, p1, p2, p3, p4, p5, p6, p7, out sj);
                if (!valid) invalid++;
                double vol = HexVolume(p0, p1, p2, p3, p4, p5, p6, p7);
                if (IsFinite(vol)) totalVol += vol;
                sjs[hid] = sj;
                sumSJ += sj;
                if (sj < minSJ) minSJ = sj;
            }

            Array.Sort(sjs);
            int p01Idx = (int)Math.Floor(0.01 * (n - 1));
            stats.Invalid = invalid;
            stats.TotalVolume = totalVol;
            stats.MinScaledJacobian = minSJ;
            stats.AverageScaledJacobian = sumSJ / n;
            stats.Percentile01ScaledJacobian = sjs[p01Idx];
            return stats;
        }
    }
}
