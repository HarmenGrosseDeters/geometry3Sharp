// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// StraightSkeleton2dKernel, the exact arithmetic of the straight skeleton: this file holds the frame and the roof planes. Further parts:
//   StraightSkeleton2dKernel.Radicals.cs: exact radical sums, their sign and correct rounding
//   StraightSkeleton2dKernel.Events.cs: plane determinants, event triples, their times and points, corner rays and ray order
//   StraightSkeleton2dKernel.CutHits.cs: exact node references and the hits of collinear cuts
namespace g3
{
    /// <summary>
    /// Exact algebraic kernel for unweighted 2D straight skeletons (<see cref="StraightSkeleton2d"/>).
    /// <para>
    /// Every input edge <c>e_i</c> (oriented so the polygon interior lies on its left) defines a unit-slope roof plane
    /// <c>A_i x + B_i y + C_i - L_i t = 0</c>, where <c>A_i, B_i, C_i</c> are exact dyadic rationals and
    /// <c>L_i = sqrt(A_i^2 + B_i^2)</c>. Both edge events and split events are 3-plane intersections
    /// <c>t_ijk = N_ijk / M_ijk</c> with zero nested square roots.
    /// </para>
    /// <para>
    /// All sign decisions use a two-stage filter:
    /// (1) outward-rounded <see cref="ExactInterval"/> arithmetic (fast path; certified when the interval excludes 0),
    /// (2) exact radical-sum reduction <see cref="RadicalSumSign"/> over <see cref="BigInteger"/>: pairwise square-class
    /// merging (<c>sqrt(q_a)</c> and <c>sqrt(q_b)</c> are Q-commensurable iff <c>q_a * q_b</c> is a perfect integer square)
    /// proves exact zeros when all classes cancel, handles 1- and 2-class sums by integer squaring, and relies on
    /// Besicovitch's theorem (1940) for >= 3 pairwise incommensurable classes (which guarantees the sum is strictly non-zero)
    /// to certify the exact sign via adaptive-precision integer square-root intervals up to <c>maxRadicalBits</c>.
    /// If the precision cap is hit, predicates return <see cref="ExactSignResult.Undecidable"/> so the solver refuses cleanly
    /// rather than guessing with an epsilon.
    /// </para>
    /// </summary>
    internal static partial class StraightSkeleton2dKernel
    {
        internal enum ExactSignResult
        {
            Negative = -1,
            Zero = 0,
            Positive = 1,
            Undecidable = 2
        }

        /// <summary>
        /// Exact power-of-two + Sterbenz-shift coordinate frame. Every input scaled by 2^k (remaining in normal
        /// binary64 range) maps to the bit-identical normalized coordinates in [-2, 2], guaranteeing bit-identical
        /// event ordering, topology, and scaled outputs under 2^k scaling and preventing overflow/underflow in
        /// <see cref="ExactInterval"/>.
        /// </summary>
        internal readonly struct NormalizedFrame
        {
            public readonly int Exp0;
            public readonly int Exp1;
            public readonly double OriginX; // in Exp0-normalized space
            public readonly double OriginY; // in Exp0-normalized space
            public readonly int TotalExp;   // Exp0 + Exp1

            public NormalizedFrame(int exp0, int exp1, double ox, double oy)
            {
                Exp0 = exp0;
                Exp1 = exp1;
                OriginX = ox;
                OriginY = oy;
                TotalExp = exp0 + exp1;
            }

            public Vector2d ToNormalized(Vector2d p)
            {
                double x1 = ExactPoint3.ScaleB(p.x, -Exp0);
                double y1 = ExactPoint3.ScaleB(p.y, -Exp0);
                double x2 = x1 - OriginX;
                double y2 = y1 - OriginY;
                return new Vector2d(ExactPoint3.ScaleB(x2, -Exp1), ExactPoint3.ScaleB(y2, -Exp1));
            }

            public double ScaleTimeToNormalized(double t)
            {
                return ExactPoint3.ScaleB(t, -TotalExp);
            }

            public double ScaleTimeToWorld(double tNorm)
            {
                return ExactPoint3.ScaleB(tNorm, TotalExp);
            }
        }

        /// <summary>
        /// Exact binary exponent floor(log2(|x|)) for finite non-zero double x.
        /// </summary>
        internal static int BinaryExponent(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(Math.Abs(x));
            int exp = (int)((bits >> 52) & 0x7FFL);
            if (exp != 0)
                return exp - 1023;
            long frac = bits & 0xFFFFFFFFFFFFFL;
            if (frac == 0) return 0;
            int shift = 0;
            while ((frac & (1L << 52)) == 0) {
                frac <<= 1;
                shift++;
            }
            return -1022 - shift;
        }

        /// <summary>
        /// Builds the exact normalized frame for a non-empty list of finite input points.
        /// Returns false if coordinates are degenerate (all identical) or span a dynamic range so extreme
        /// that power-of-two normalization would lose bits to subnormal rounding.
        /// </summary>
        internal static bool TryBuildFrame(IReadOnlyList<Vector2d> points, out NormalizedFrame frame, out string error)
        {
            frame = default(NormalizedFrame);
            error = null;
            if (points == null || points.Count < 3) {
                error = "Polygon has fewer than 3 vertices.";
                return false;
            }

            double maxAbs = 0.0;
            for (int i = 0; i < points.Count; ++i) {
                Vector2d p = points[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y)) {
                    error = "Polygon contains non-finite coordinates.";
                    return false;
                }
                double ax = Math.Abs(p.x), ay = Math.Abs(p.y);
                if (ax > maxAbs) maxAbs = ax;
                if (ay > maxAbs) maxAbs = ay;
            }
            if (maxAbs == 0.0) {
                error = "All polygon vertices are at the origin.";
                return false;
            }

            int exp0 = BinaryExponent(maxAbs);
            if (exp0 < -900 || exp0 > 900) {
                error = "Input coordinate exponent exceeds supported binary64 normalization range [-900, 900].";
                return false;
            }

            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
            var p1 = new Vector2d[points.Count];
            for (int i = 0; i < points.Count; ++i) {
                double sx = ExactPoint3.ScaleB(points[i].x, -exp0);
                double sy = ExactPoint3.ScaleB(points[i].y, -exp0);
                if (!MathUtil.IsFinite(sx) || !MathUtil.IsFinite(sy)) {
                    error = "Coordinate normalization overflowed.";
                    return false;
                }
                if (ExactPoint3.ScaleB(sx, exp0) != points[i].x || ExactPoint3.ScaleB(sy, exp0) != points[i].y) {
                    error = "Input coordinates span too many binary orders of magnitude for exact power-of-two scaling.";
                    return false;
                }
                p1[i] = new Vector2d(sx, sy);
                if (sx < minX) minX = sx;
                if (sx > maxX) maxX = sx;
                if (sy < minY) minY = sy;
                if (sy > maxY) maxY = sy;
            }

            // Exact Sterbenz shift for far-from-origin inputs (e.g. UTM): only shift along an axis when the polygon
            // does not straddle 0 and subtracting the anchor is exact (TwoSum residual == 0) for every vertex.
            double ox = 0.0;
            if (minX > 0.0 || maxX < 0.0) {
                double anchorX = minX > 0.0 ? minX : maxX;
                bool allExactX = true;
                for (int i = 0; i < p1.Length; ++i) {
                    if (!ExactSlopeKernel.ExactDifference(p1[i].x, anchorX)) {
                        allExactX = false;
                        break;
                    }
                }
                if (allExactX) ox = anchorX;
            }
            double oy = 0.0;
            if (minY > 0.0 || maxY < 0.0) {
                double anchorY = minY > 0.0 ? minY : maxY;
                bool allExactY = true;
                for (int i = 0; i < p1.Length; ++i) {
                    if (!ExactSlopeKernel.ExactDifference(p1[i].y, anchorY)) {
                        allExactY = false;
                        break;
                    }
                }
                if (allExactY) oy = anchorY;
            }

            double maxAbs2 = 0.0;
            for (int i = 0; i < p1.Length; ++i) {
                double x2 = p1[i].x - ox;
                double y2 = p1[i].y - oy;
                double ax = Math.Abs(x2), ay = Math.Abs(y2);
                if (ax > maxAbs2) maxAbs2 = ax;
                if (ay > maxAbs2) maxAbs2 = ay;
            }
            if (maxAbs2 == 0.0) {
                error = "All polygon vertices coincide.";
                return false;
            }

            int exp1 = BinaryExponent(maxAbs2);
            if (exp0 + exp1 < -900 || exp0 + exp1 > 900) {
                error = "Shifted coordinate exponent exceeds supported binary64 normalization range [-900, 900].";
                return false;
            }
            for (int i = 0; i < p1.Length; ++i) {
                double x2 = p1[i].x - ox;
                double y2 = p1[i].y - oy;
                double sx = ExactPoint3.ScaleB(x2, -exp1);
                double sy = ExactPoint3.ScaleB(y2, -exp1);
                if (!MathUtil.IsFinite(sx) || !MathUtil.IsFinite(sy) ||
                    ExactPoint3.ScaleB(sx, exp1) != x2 || ExactPoint3.ScaleB(sy, exp1) != y2) {
                    error = "Shifted coordinates span too many binary orders of magnitude for exact power-of-two scaling.";
                    return false;
                }
            }

            frame = new NormalizedFrame(exp0, exp1, ox, oy);
            return true;
        }

        // =========================================================================
        // Exact roof plane representation: A x + B y + C - L t = 0
        // =========================================================================

        /// <summary>
        /// Supporting plane of a wavefront edge (L = sqrt(A^2 + B^2) > 0) or a vertical bisector plane
        /// for a 180-degree collinear vertex (L = 0).
        /// </summary>
        internal sealed class RoofPlane
        {
            public readonly int Id;
            public readonly Vector2d U;
            public readonly Vector2d V;
            public readonly bool IsVertical;

            // Stage-1 certified intervals (always populated in normalized coordinates)
            public readonly ExactInterval iA, iB, iC, iL;

            // Stage-2 exact dyadics (lazily populated on first exact fallback)
            bool hasExact;
            ExactDyadic eA, eB, eC;
            // L = exactLScale * 2^eLShift * sqrt(qL), where qL > 0 is an exact odd/2-stripped primitive BigInteger
            // (qL == 1 iff L is an exact dyadic/rational length; 0 for vertical plane).
            BigInteger qL;
            BigInteger exactLScale;
            int eLShift;

            public RoofPlane(int id, Vector2d u, Vector2d v, bool isVertical)
            {
                Id = id;
                U = u;
                V = v;
                IsVertical = isVertical;
                ExactInterval ux = ExactInterval.Of(u.x), uy = ExactInterval.Of(u.y);
                ExactInterval vx = ExactInterval.Of(v.x), vy = ExactInterval.Of(v.y);
                ExactInterval dx = vx - ux;
                ExactInterval dy = vy - uy;
                if (!isVertical) {
                    // A = -dy, B = dx, C = ux*vy - uy*vx == ux*dy - uy*dx (avoids cancellation on short edges), L = sqrt(A^2 + B^2)
                    iA = -dy;
                    iB = dx;
                    iC = ux * dy - uy * dx;
                    iL = ExactInterval.Sqrt(ExactInterval.Square(iA) + ExactInterval.Square(iB));
                } else {
                    // Vertical plane through U perpendicular to (dx, dy):
                    // dx * x + dy * y - (dx * ux + dy * uy) = 0, L = 0
                    iA = dx;
                    iB = dy;
                    iC = -(dx * ux + dy * uy);
                    iL = ExactInterval.Of(0.0);
                }
            }

            /// <summary>
            /// Constructs a vertical bisector plane (<c>L = 0</c>) directly from exact dyadic coefficients
            /// <c>A x + B y + C = 0</c> with outward-rounded Stage-1 intervals.
            /// </summary>
            public RoofPlane(int id, ExactDyadic exactA, ExactDyadic exactB, ExactDyadic exactC)
            {
                Id = id;
                U = Vector2d.Zero;
                V = Vector2d.Zero;
                IsVertical = true;
                eA = exactA;
                eB = exactB;
                eC = exactC;
                qL = BigInteger.Zero;
                exactLScale = BigInteger.Zero;
                eLShift = 0;
                hasExact = true;
                iA = exactA.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(exactA.M, exactA.M, BigInteger.One, -exactA.E);
                iB = exactB.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(exactB.M, exactB.M, BigInteger.One, -exactB.E);
                iC = exactC.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(exactC.M, exactC.M, BigInteger.One, -exactC.E);
                iL = ExactInterval.Of(0.0);
            }

            void EnsureExact()
            {
                if (hasExact) return;
                ExactDyadic ux = ExactDyadic.Of(U.x), uy = ExactDyadic.Of(U.y);
                ExactDyadic vx = ExactDyadic.Of(V.x), vy = ExactDyadic.Of(V.y);
                ExactDyadic dx = vx - ux;
                ExactDyadic dy = vy - uy;
                if (!IsVertical) {
                    eA = -dy;
                    eB = dx;
                    eC = ux * vy - uy * vx;

                    // Factor out the exact primitive GCD of (eA, eB), strip powers of 4, and fold perfect squares
                    // ONCE per input edge. Parallel, collinear, antiparallel, and perpendicular edges of arbitrary
                    // lengths then share the exact same minimal qL (and axis-aligned / Pythagorean edges get qL == 1).
                    if (eA.M.IsZero) {
                        exactLScale = BigInteger.Abs(eB.M);
                        eLShift = eB.E;
                        qL = BigInteger.One;
                    } else if (eB.M.IsZero) {
                        exactLScale = BigInteger.Abs(eA.M);
                        eLShift = eA.E;
                        qL = BigInteger.One;
                    } else {
                        int eMin = eA.E < eB.E ? eA.E : eB.E;
                        BigInteger mA = eA.E == eMin ? BigInteger.Abs(eA.M) : (BigInteger.Abs(eA.M) << (eA.E - eMin));
                        BigInteger mB = eB.E == eMin ? BigInteger.Abs(eB.M) : (BigInteger.Abs(eB.M) << (eB.E - eMin));
                        BigInteger g = BigInteger.GreatestCommonDivisor(mA, mB);
                        BigInteger pA = g > BigInteger.One ? mA / g : mA;
                        BigInteger pB = g > BigInteger.One ? mB / g : mB;
                        BigInteger q = pA * pA + pB * pB;
                        int shift = eMin;
                        while (q.IsEven) {
                            BigInteger half = q >> 1;
                            if (!half.IsEven) break;
                            q = half >> 1;
                            shift++;
                        }
                        BigInteger sq = IntegerSqrt(q);
                        if (sq * sq == q) {
                            exactLScale = g * sq;
                            eLShift = shift;
                            qL = BigInteger.One;
                        } else {
                            exactLScale = g;
                            eLShift = shift;
                            qL = q;
                        }
                    }
                } else {
                    eA = dx;
                    eB = dy;
                    eC = -(dx * ux + dy * uy);
                    qL = BigInteger.Zero;
                    exactLScale = BigInteger.Zero;
                    eLShift = 0;
                }
                hasExact = true;
            }

            BigInteger sqrtP128;
            bool hasSqrtP128;

            public ExactDyadic ExactA { get { EnsureExact(); return eA; } }
            public ExactDyadic ExactB { get { EnsureExact(); return eB; } }
            public ExactDyadic ExactC { get { EnsureExact(); return eC; } }
            public BigInteger ExactRadicand { get { EnsureExact(); return qL; } }

            /// <summary> Cached <c>floor(sqrt(qL * 2^256))</c> computed lazily at most once per input edge. </summary>
            public BigInteger ExactSqrtP128
            {
                get
                {
                    if (!hasSqrtP128) {
                        EnsureExact();
                        sqrtP128 = qL.IsZero ? BigInteger.Zero : (qL.IsOne ? (BigInteger.One << 128) : IntegerSqrt(qL << 256));
                        hasSqrtP128 = true;
                    }
                    return sqrtP128;
                }
            }

            /// <summary>
            /// Exact dyadic coefficient of (coeff * L): returns (coeff * exactLScale * 2^eLShift, qL).
            /// If vertical (L == 0) or coeff == 0, returns zero term.
            /// </summary>
            public RadicalTerm ScaleL(ExactDyadic coeff)
            {
                EnsureExact();
                if (IsVertical || coeff.Sign == 0)
                    return RadicalTerm.Zero;
                BigInteger m = exactLScale.IsOne ? coeff.M : (coeff.M * exactLScale);
                return new RadicalTerm(new ExactDyadic(m, coeff.E + eLShift), qL, this);
            }
        }
    }
}
