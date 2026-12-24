// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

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
    internal static class StraightSkeleton2dKernel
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
            public int ExactSqrtShift { get { EnsureExact(); return eLShift; } }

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

        // =========================================================================
        // Exact radical sum: sum_r (coeff_r * sqrt(q_r)), coeff_r dyadic, q_r > 0 integer
        // =========================================================================

        internal readonly struct RadicalTerm
        {
            public readonly ExactDyadic Coeff;
            public readonly BigInteger Radicand; // > 0 when Coeff != 0
            public readonly RoofPlane SourcePlane; // optional, supplies cached ExactSqrtP128

            public static readonly RadicalTerm Zero = new RadicalTerm(ExactDyadic.Zero, BigInteger.One, null);

            public RadicalTerm(ExactDyadic coeff, BigInteger radicand, RoofPlane sourcePlane = null)
            {
                Coeff = coeff;
                Radicand = radicand;
                SourcePlane = sourcePlane;
            }

            public bool IsZero { get { return Coeff.Sign == 0 || Radicand.IsZero; } }
        }

        /// <summary>
        /// Exact rational number Num / Den with Den > 0, reduced by gcd.
        /// </summary>
        internal readonly struct BigRat
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den;

            public static readonly BigRat Zero = new BigRat(BigInteger.Zero, BigInteger.One, true);

            BigRat(BigInteger num, BigInteger den, bool _)
            {
                Num = num;
                Den = den;
            }

            public static BigRat Create(BigInteger num, BigInteger den)
            {
                if (num.IsZero) return Zero;
                if (den.Sign < 0) { num = -num; den = -den; }
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
                if (!g.IsOne) { num /= g; den /= g; }
                return new BigRat(num, den, true);
            }

            public static BigRat FromDyadic(ExactDyadic d)
            {
                if (d.M.IsZero) return Zero;
                if (d.E >= 0) return new BigRat(d.M << d.E, BigInteger.One, true);
                return Create(d.M, BigInteger.One << (-d.E));
            }

            public int Sign { get { return Num.Sign; } }
            public bool IsZero { get { return Num.IsZero; } }

            public static BigRat operator +(BigRat a, BigRat b)
            {
                if (a.IsZero) return b;
                if (b.IsZero) return a;
                if (a.Den == b.Den) return Create(a.Num + b.Num, a.Den);
                return Create(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            }

            public static BigRat operator *(BigRat a, BigRat b)
            {
                if (a.IsZero || b.IsZero) return Zero;
                return Create(a.Num * b.Num, a.Den * b.Den);
            }
        }

        /// <summary>
        /// Exact integer floor square root: returns floor(sqrt(n)) for n >= 0.
        /// Verified via Newton's method with exact post-condition w^2 &lt;= n &lt; (w + 1)^2.
        /// </summary>
        internal static BigInteger IntegerSqrt(BigInteger n)
        {
            if (n.Sign < 0) throw new ArgumentOutOfRangeException(nameof(n));
            if (n.IsZero) return BigInteger.Zero;
            if (n < 4) return BigInteger.One;
            int bits = (int)ExactPoint3.BitLength(n);
            BigInteger x = BigInteger.One << ((bits + 1) >> 1);
            while (true) {
                BigInteger y = (x + n / x) >> 1;
                if (y >= x) break;
                x = y;
            }
            while (x * x > n) x -= BigInteger.One;
            while ((x + BigInteger.One) * (x + BigInteger.One) <= n) x += BigInteger.One;
            return x;
        }

        /// <summary>
        /// Combines terms with identical normalized radicands in pure <see cref="ExactDyadic"/> arithmetic (zero GCD,
        /// zero pairwise <see cref="IntegerSqrt"/>) and drops cancelled zero terms. Terms sourced from a
        /// <see cref="RoofPlane"/> already have primitive, 4-stripped, square-folded radicands cached once per edge.
        /// </summary>
        static int CombineMatchingRadicandsDyadic(RadicalTerm[] terms, int count, RadicalTerm[] dst)
        {
            int n = 0;
            for (int i = 0; i < count; ++i) {
                RadicalTerm t = terms[i];
                if (t.IsZero) continue;

                BigInteger q = t.Radicand;
                ExactDyadic coeff = t.Coeff;
                RoofPlane src = t.SourcePlane;

                if (src == null && !q.IsOne) {
                    int shift2 = 0;
                    while (q.IsEven) {
                        BigInteger half = q >> 1;
                        if (!half.IsEven) break;
                        q = half >> 1;
                        shift2++;
                    }
                    if (shift2 != 0)
                        coeff = new ExactDyadic(coeff.M, coeff.E + shift2);
                    BigInteger sq = IntegerSqrt(q);
                    if (sq * sq == q) {
                        coeff = new ExactDyadic(coeff.M * sq, coeff.E);
                        q = BigInteger.One;
                    }
                }

                bool merged = false;
                for (int c = 0; c < n; ++c) {
                    if (dst[c].Radicand == q) {
                        ExactDyadic sum = dst[c].Coeff + coeff;
                        RoofPlane keepSrc = dst[c].SourcePlane ?? src;
                        dst[c] = new RadicalTerm(sum, q, keepSrc);
                        merged = true;
                        break;
                    }
                }
                if (!merged)
                    dst[n++] = new RadicalTerm(coeff, q, src);
            }

            int outCount = 0;
            for (int c = 0; c < n; ++c) {
                if (!dst[c].IsZero)
                    dst[outCount++] = dst[c];
            }
            return outCount;
        }

        /// <summary>
        /// Reduces a list of <see cref="RadicalTerm"/>s into pairwise Q-incommensurable non-zero classes:
        /// <c>sum_c (classCoeffs[c] * sqrt(classRads[c]))</c>, where every perfect square is folded into <c>q == 1</c>
        /// and any two terms with <c>q_a * q_b == w^2</c> are merged exactly.
        /// </summary>
        static void ReduceRadicalClasses(
            RadicalTerm[] terms, int count,
            out List<BigRat> classCoeffs, out List<BigInteger> classRads)
        {
            var pre = new RadicalTerm[count];
            int preCount = CombineMatchingRadicandsDyadic(terms, count, pre);
            if (preCount == 0) {
                classCoeffs = new List<BigRat>(0);
                classRads = new List<BigInteger>(0);
                return;
            }
            if (preCount == 1) {
                classCoeffs = new List<BigRat>(1) { BigRat.FromDyadic(pre[0].Coeff) };
                classRads = new List<BigInteger>(1) { pre[0].Radicand };
                return;
            }

            var rawCoeffs = new List<BigRat>(preCount);
            var rawRads = new List<BigInteger>(preCount);

            for (int i = 0; i < preCount; ++i) {
                RadicalTerm t = pre[i];
                BigInteger q = t.Radicand;
                BigRat cRat = BigRat.FromDyadic(t.Coeff);

                bool merged = false;
                for (int c = 0; c < rawRads.Count; ++c) {
                    BigInteger qa = rawRads[c];
                    if (qa.IsOne || q.IsOne) continue;
                    BigInteger prod = qa * q;
                    BigInteger w = IntegerSqrt(prod);
                    if (w * w == prod) {
                        BigRat ratio = BigRat.Create(w, qa);
                        rawCoeffs[c] = rawCoeffs[c] + (cRat * ratio);
                        merged = true;
                        break;
                    }
                }
                if (!merged) {
                    rawCoeffs.Add(cRat);
                    rawRads.Add(q);
                }
            }

            classCoeffs = new List<BigRat>(rawCoeffs.Count);
            classRads = new List<BigInteger>(rawRads.Count);
            for (int c = 0; c < rawCoeffs.Count; ++c) {
                if (!rawCoeffs[c].IsZero) {
                    classCoeffs.Add(rawCoeffs[c]);
                    classRads.Add(rawRads[c]);
                }
            }
        }

        /// <summary>
        /// Evaluates sound certified 128-bit bounds <c>[lo, hi]</c> for <c>2^(128 - minExp) * sum_i (coeff_i * sqrt(q_i))</c>
        /// directly on raw terms using each plane's lazily cached <see cref="RoofPlane.ExactSqrtP128"/> (zero GCD, zero
        /// pairwise radical reduction). Returns false if all terms are zero.
        /// </summary>
        static bool EvalRawTermsP128(
            RadicalTerm[] terms, int count,
            out BigInteger lo, out BigInteger hi, out int minExp)
        {
            lo = BigInteger.Zero;
            hi = BigInteger.Zero;
            minExp = int.MaxValue;
            bool any = false;
            for (int i = 0; i < count; ++i) {
                if (terms[i].IsZero) continue;
                any = true;
                if (terms[i].Coeff.E < minExp) minExp = terms[i].Coeff.E;
            }
            if (!any) {
                minExp = 0;
                return false;
            }

            for (int i = 0; i < count; ++i) {
                RadicalTerm t = terms[i];
                if (t.IsZero) continue;
                BigInteger a = t.Coeff.E == minExp ? t.Coeff.M : (t.Coeff.M << (t.Coeff.E - minExp));
                BigInteger q = t.Radicand;
                if (q.IsOne) {
                    BigInteger v = a << 128;
                    lo += v;
                    hi += v;
                } else {
                    BigInteger w = t.SourcePlane != null ? t.SourcePlane.ExactSqrtP128 : IntegerSqrt(q << 256);
                    if (a.Sign > 0) {
                        lo += a * w;
                        hi += a * (w + BigInteger.One);
                    } else {
                        lo += a * (w + BigInteger.One);
                        hi += a * w;
                    }
                }
            }
            return true;
        }

        /// <summary>
        /// Decides the exact sign of <c>sum_{r} coeff_r * sqrt(radicand_r)</c>.
        /// <list type="number">
        /// <item>Fast dyadic combine: merges matching radicands in pure <see cref="ExactDyadic"/> (zero GCD/ISqrt);
        /// exact zeros, single surviving classes, and uniform-sign sums decide immediately.</item>
        /// <item>Stage 0 (when <paramref name="maxRadicalBits"/> &gt;= 128): evaluates certified 128-bit bounds directly on
        /// reduced terms using each plane's cached <see cref="RoofPlane.ExactSqrtP128"/>; non-overlapping bounds prove
        /// the exact sign immediately without GCD or pairwise radical reduction.</item>
        /// <item>Stage 1: merges any two terms whose radicands have product equal to a perfect square (exact Q-commensurability)
        /// and drops zero-coefficient classes (0 classes remaining proves exact 0).</item>
        /// <item>1 class: sign of coefficient. 2 classes: exact integer squared comparison.</item>
        /// <item>&gt;= 3 classes: by Besicovitch's theorem (1940), the remaining radicals have pairwise distinct square-free
        /// parts and are linearly independent over Q, so the sum is guaranteed non-zero; adaptive certified BigInteger
        /// ISqrt intervals up to <paramref name="maxRadicalBits"/> decide the exact sign (or return Undecidable).</item>
        /// </list>
        /// </summary>
        internal static ExactSignResult RadicalSumSign(RadicalTerm[] terms, int count, int maxRadicalBits)
        {
            var pre = new RadicalTerm[count];
            int preCount = CombineMatchingRadicandsDyadic(terms, count, pre);
            if (preCount == 0) return ExactSignResult.Zero;
            if (preCount == 1) return pre[0].Coeff.Sign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;

            bool prePos = false, preNeg = false;
            for (int c = 0; c < preCount; ++c) {
                if (pre[c].Coeff.Sign > 0) prePos = true;
                else preNeg = true;
            }
            if (!preNeg) return ExactSignResult.Positive;
            if (!prePos) return ExactSignResult.Negative;

            if (maxRadicalBits >= 128) {
                if (!EvalRawTermsP128(pre, preCount, out BigInteger rawLo, out BigInteger rawHi, out _))
                    return ExactSignResult.Zero;
                if (rawLo.Sign > 0) return ExactSignResult.Positive;
                if (rawHi.Sign < 0) return ExactSignResult.Negative;
            }

            ReduceRadicalClasses(pre, preCount, out List<BigRat> classCoeffs, out List<BigInteger> classRads);

            int m = classCoeffs.Count;
            if (m == 0) return ExactSignResult.Zero;
            if (m == 1) return classCoeffs[0].Sign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;

            bool anyPos = false, anyNeg = false;
            for (int c = 0; c < m; ++c) {
                if (classCoeffs[c].Sign > 0) anyPos = true;
                else anyNeg = true;
            }
            if (!anyNeg) return ExactSignResult.Positive;
            if (!anyPos) return ExactSignResult.Negative;

            if (m == 2) {
                BigInteger lhs = classCoeffs[0].Num * classCoeffs[0].Num * classRads[0] * classCoeffs[1].Den * classCoeffs[1].Den;
                BigInteger rhs = classCoeffs[1].Num * classCoeffs[1].Num * classRads[1] * classCoeffs[0].Den * classCoeffs[0].Den;
                int cmp = lhs.CompareTo(rhs);
                if (cmp == 0) return ExactSignResult.Zero;
                bool pos = (cmp > 0) ? (classCoeffs[0].Sign > 0) : (classCoeffs[1].Sign > 0);
                return pos ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            // m >= 3 pairwise incommensurable classes with non-zero rational coefficients -> guaranteed non-zero (Besicovitch 1940).
            BigInteger commonDen = BigInteger.One;
            for (int c = 0; c < m; ++c) {
                BigInteger g = BigInteger.GreatestCommonDivisor(commonDen, classCoeffs[c].Den);
                commonDen = (commonDen / g) * classCoeffs[c].Den;
            }
            var intCoeffs = new BigInteger[m];
            for (int c = 0; c < m; ++c)
                intCoeffs[c] = classCoeffs[c].Num * (commonDen / classCoeffs[c].Den);

            int limit = Math.Max(64, maxRadicalBits);
            int startP = maxRadicalBits >= 128 ? 256 : 64;
            if (startP > limit) startP = limit;
            for (int p = startP; ; p = (p < limit) ? Math.Min(limit, p * 2) : limit + 1) {
                if (p > limit) break;
                BigInteger lo = BigInteger.Zero;
                BigInteger hi = BigInteger.Zero;
                for (int c = 0; c < m; ++c) {
                    BigInteger ac = intCoeffs[c];
                    BigInteger qc = classRads[c];
                    if (qc.IsOne) {
                        BigInteger val = ac << p;
                        lo += val;
                        hi += val;
                    } else {
                        BigInteger w = IntegerSqrt(qc << (2 * p));
                        if (ac.Sign > 0) {
                            lo += ac * w;
                            hi += ac * (w + BigInteger.One);
                        } else {
                            lo += ac * (w + BigInteger.One);
                            hi += ac * w;
                        }
                    }
                }
                if (lo.Sign > 0) return ExactSignResult.Positive;
                if (hi.Sign < 0) return ExactSignResult.Negative;
            }

            return ExactSignResult.Undecidable;
        }

        /// <summary>
        /// Rounds the exact value <c>ScaleB(addInExp0Space + ScaleB(num / den, exp1), exp0)</c> to the nearest binary64
        /// double (ties to even) in a single rounding directly at the world exponent (no premature underflow when
        /// <paramref name="exp0"/> &gt; 0 and no subnormal double-rounding when <paramref name="exp0"/> &lt; 0).
        /// </summary>
        internal static bool TryRoundRadicalRatioToDouble(
            RadicalTerm[] numTerms, int numCount,
            RadicalTerm[] denTerms, int denCount,
            double addInExp0Space,
            int exp1,
            int exp0,
            int maxRadicalBits,
            out double result)
        {
            result = double.NaN;
            ExactDyadic addDy = ExactDyadic.Of(addInExp0Space);
            ExactDyadic worldAddDy = addDy.M.IsZero ? ExactDyadic.Zero : new ExactDyadic(addDy.M, addDy.E + exp0);
            int worldExp1 = exp1 + exp0;

            // Stage 0: Fast certified 128-bit cached-sqrt rounding directly on raw terms (zero GCD / radical reduction)
            if (maxRadicalBits >= 128 && EvalRawTermsP128(denTerms, denCount, out BigInteger dLo0, out BigInteger dHi0, out int dExp0)) {
                if (dLo0.Sign > 0 || dHi0.Sign < 0) {
                    if (!EvalRawTermsP128(numTerms, numCount, out BigInteger nLo0, out BigInteger nHi0, out int nExp0)) {
                        double exactAdd = ExactDyadic.Quotient(worldAddDy, new ExactDyadic(BigInteger.One, 0));
                        if (!MathUtil.IsFinite(exactAdd)) return false;
                        result = exactAdd == 0.0 ? 0.0 : exactAdd;
                        return true;
                    }
                    if (dHi0.Sign < 0) {
                        BigInteger tLo = -nHi0, tHi = -nLo0; nLo0 = tLo; nHi0 = tHi;
                        BigInteger tdLo = -dHi0, tdHi = -dLo0; dLo0 = tdLo; dHi0 = tdHi;
                    }
                    int ratioExp0 = worldExp1 + (nExp0 - dExp0);
                    BigInteger qMinNum = nLo0;
                    BigInteger qMinDen = nLo0.Sign >= 0 ? dHi0 : dLo0;
                    BigInteger qMaxNum = nHi0;
                    BigInteger qMaxDen = nHi0.Sign >= 0 ? dLo0 : dHi0;
                    double nearLo = RoundRationalNearest(qMinNum, qMinDen, ratioExp0, worldAddDy);
                    double nearHi = RoundRationalNearest(qMaxNum, qMaxDen, ratioExp0, worldAddDy);
                    if (nearLo == nearHi && MathUtil.IsFinite(nearLo)) {
                        result = nearLo == 0.0 ? 0.0 : nearLo;
                        return true;
                    }
                }
            }

            ReduceRadicalClasses(numTerms, numCount, out List<BigRat> numCoeffs, out List<BigInteger> numRads);
            ReduceRadicalClasses(denTerms, denCount, out List<BigRat> denCoeffs, out List<BigInteger> denRads);

            if (denCoeffs.Count == 0) return false;
            if (numCoeffs.Count == 0) {
                double exactAdd = ExactDyadic.Quotient(worldAddDy, new ExactDyadic(BigInteger.One, 0));
                if (!MathUtil.IsFinite(exactAdd)) return false;
                result = exactAdd == 0.0 ? 0.0 : exactAdd;
                return true;
            }

            // Fast exact path when numerator and denominator are exact rational multiples of the same multi-class
            // radical sum (e.g., c1*sqrt(q) / (c2*sqrt(q)) or (r * M_p*) / M_p* = r). Cancelling the common radical
            // factor immediately rounds exact binary64 midpoints in one step without adaptive interval refinement.
            if (numCoeffs.Count == denCoeffs.Count && numCoeffs.Count >= 1 &&
                TryCancelExactRationalRatio(numCoeffs, numRads, denCoeffs, denRads, out BigInteger exactRatNum, out BigInteger exactRatDen)) {
                double exactVal = RoundRationalNearest(exactRatNum, exactRatDen, worldExp1, worldAddDy);
                if (!MathUtil.IsFinite(exactVal)) return false;
                result = exactVal == 0.0 ? 0.0 : exactVal;
                return true;
            }

            // Clear rational denominators of numCoeffs and denCoeffs:
            //   num = (1 / D_num) * sum_i A_i sqrt(q_i),  den = (1 / D_den) * sum_j B_j sqrt(r_j)
            //   num / den = (D_den * S_num) / (D_num * S_den)
            ClearRationalDenominators(numCoeffs, out BigInteger[] numA, out BigInteger dNum);
            ClearRationalDenominators(denCoeffs, out BigInteger[] denB, out BigInteger dDen);
            BigInteger[] numQ = numRads.ToArray();
            BigInteger[] denR = denRads.ToArray();

            int limit = Math.Max(128, maxRadicalBits);
            for (int p = 128; ; p = (p < limit) ? Math.Min(limit, p * 2) : limit + 1) {
                if (p > limit) break;

                EvalCertifiedRadicalInterval(numA, numQ, p, out BigInteger nLo, out BigInteger nHi);
                EvalCertifiedRadicalInterval(denB, denR, p, out BigInteger dLo, out BigInteger dHi);

                if (dLo.Sign <= 0 && dHi.Sign >= 0) continue;

                // Multiply by D_den (numerator) and D_num (denominator)
                nLo *= dDen;
                nHi *= dDen;
                dLo *= dNum;
                dHi *= dNum;

                if (dHi.Sign < 0) {
                    BigInteger tLo = -nHi, tHi = -nLo;
                    nLo = tLo; nHi = tHi;
                    BigInteger tdLo = -dHi, tdHi = -dLo;
                    dLo = tdLo; dHi = tdHi;
                }

                BigInteger qMinNum = nLo;
                BigInteger qMinDen = nLo.Sign >= 0 ? dHi : dLo;
                BigInteger qMaxNum = nHi;
                BigInteger qMaxDen = nHi.Sign >= 0 ? dLo : dHi;

                // Monotonicity of IEEE-754 round-to-nearest-even at the world exponent: RN(qMin) == RN(qMax) certifies RN(exact) == RN(qMin).
                double nearLo = RoundRationalNearest(qMinNum, qMinDen, worldExp1, worldAddDy);
                double nearHi = RoundRationalNearest(qMaxNum, qMaxDen, worldExp1, worldAddDy);
                if (nearLo == nearHi && MathUtil.IsFinite(nearLo)) {
                    result = nearLo == 0.0 ? 0.0 : nearLo;
                    return true;
                }
            }

            return false;
        }

        /// <summary>
        /// Checks whether two reduced radical sums <c>sum_i numCoeffs[i]*sqrt(numRads[i])</c> and
        /// <c>sum_j denCoeffs[j]*sqrt(denRads[j])</c> of equal class count <c>k &gt;= 1</c> satisfy
        /// <c>num == (ratioNum / ratioDen) * den</c> identically (with <c>ratioDen &gt; 0</c>).
        /// </summary>
        static bool TryCancelExactRationalRatio(
            List<BigRat> numCoeffs, List<BigInteger> numRads,
            List<BigRat> denCoeffs, List<BigInteger> denRads,
            out BigInteger ratioNum, out BigInteger ratioDen)
        {
            ratioNum = BigInteger.Zero;
            ratioDen = BigInteger.One;
            int k = numCoeffs.Count;
            if (k == 0 || k != denCoeffs.Count) return false;

            var usedDen = new bool[k];
            for (int i = 0; i < k; ++i) {
                BigInteger qn = numRads[i];
                int matchedJ = -1;
                BigInteger rNum = BigInteger.Zero, rDen = BigInteger.Zero;

                for (int j = 0; j < k; ++j) {
                    if (usedDen[j]) continue;
                    BigInteger qd = denRads[j];
                    if (qn == qd) {
                        rNum = numCoeffs[i].Num * denCoeffs[j].Den;
                        rDen = numCoeffs[i].Den * denCoeffs[j].Num;
                        matchedJ = j;
                        break;
                    }
                    if (!qn.IsOne && !qd.IsOne) {
                        BigInteger prod = qn * qd;
                        BigInteger w = IntegerSqrt(prod);
                        if (w * w == prod) {
                            // sqrt(qn) / sqrt(qd) = w / qd
                            rNum = numCoeffs[i].Num * denCoeffs[j].Den * w;
                            rDen = numCoeffs[i].Den * denCoeffs[j].Num * qd;
                            matchedJ = j;
                            break;
                        }
                    }
                }
                if (matchedJ < 0 || rDen.IsZero) return false;
                usedDen[matchedJ] = true;

                if (rDen.Sign < 0) { rNum = -rNum; rDen = -rDen; }
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(rNum), rDen);
                if (g > BigInteger.One) { rNum /= g; rDen /= g; }

                if (i == 0) {
                    ratioNum = rNum;
                    ratioDen = rDen;
                } else if (rNum != ratioNum || rDen != ratioDen) {
                    return false;
                }
            }
            return true;
        }

        static void ClearRationalDenominators(List<BigRat> rats, out BigInteger[] intCoeffs, out BigInteger commonDen)
        {
            commonDen = BigInteger.One;
            for (int i = 0; i < rats.Count; ++i) {
                BigInteger g = BigInteger.GreatestCommonDivisor(commonDen, rats[i].Den);
                commonDen = (commonDen / g) * rats[i].Den;
            }
            intCoeffs = new BigInteger[rats.Count];
            for (int i = 0; i < rats.Count; ++i)
                intCoeffs[i] = rats[i].Num * (commonDen / rats[i].Den);
        }

        static void EvalCertifiedRadicalInterval(
            BigInteger[] coeffs, BigInteger[] rads, int p,
            out BigInteger lo, out BigInteger hi)
        {
            lo = BigInteger.Zero;
            hi = BigInteger.Zero;
            for (int i = 0; i < coeffs.Length; ++i) {
                BigInteger a = coeffs[i];
                BigInteger q = rads[i];
                if (q.IsOne) {
                    BigInteger v = a << p;
                    lo += v;
                    hi += v;
                } else {
                    BigInteger w = IntegerSqrt(q << (2 * p));
                    if (a.Sign > 0) {
                        lo += a * w;
                        hi += a * (w + BigInteger.One);
                    } else {
                        lo += a * (w + BigInteger.One);
                        hi += a * w;
                    }
                }
            }
        }

        /// <summary>
        /// Evaluates addDy + (num / den) * 2^ratioExp (with den > 0) rounded to nearest double (ties to even).
        /// </summary>
        static double RoundRationalNearest(BigInteger num, BigInteger den, int ratioExp, ExactDyadic addDy)
        {
            CombineWithAdd(num, den, ratioExp, addDy, out BigInteger cNum, out BigInteger cDen, out int cExp);
            return ExactDyadic.Quotient(new ExactDyadic(cNum, cExp), new ExactDyadic(cDen, 0));
        }

        static void CombineWithAdd(
            BigInteger num, BigInteger den, int ratioExp, ExactDyadic addDy,
            out BigInteger outNum, out BigInteger outDen, out int outExp)
        {
            if (addDy.M.IsZero) {
                outNum = num;
                outDen = den;
                outExp = ratioExp;
                return;
            }
            if (addDy.E == ratioExp) {
                outNum = addDy.M * den + num;
                outDen = den;
                outExp = ratioExp;
            } else if (addDy.E > ratioExp) {
                outNum = ((addDy.M * den) << (addDy.E - ratioExp)) + num;
                outDen = den;
                outExp = ratioExp;
            } else {
                outNum = addDy.M * den + (num << (ratioExp - addDy.E));
                outDen = den;
                outExp = addDy.E;
            }
        }

        // =========================================================================
        // 2x2 and 3x3 exact plane determinants
        // =========================================================================

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static ExactInterval Det2Interval(RoofPlane p, RoofPlane q)
        {
            return p.iA * q.iB - q.iA * p.iB;
        }

        internal static ExactDyadic Det2Exact(RoofPlane p, RoofPlane q)
        {
            return p.ExactA * q.ExactB - q.ExactA * p.ExactB;
        }

        /// <summary>
        /// Exact sign of D_pq = A_p B_q - A_q B_p = d_p x d_q:
        /// +1 left turn (convex), -1 right turn (reflex), 0 parallel/antiparallel.
        /// </summary>
        internal static int Det2Sign(RoofPlane p, RoofPlane q)
        {
            int s = Det2Interval(p, q).Sign();
            if (s != 2) return s;
            return Det2Exact(p, q).Sign;
        }

        /// <summary>
        /// Exact sign of dot product d_p . d_q = B_p B_q + A_p A_q (for parallel edges: +1 same dir, -1 antiparallel).
        /// </summary>
        internal static int DotDirSign(RoofPlane p, RoofPlane q)
        {
            ExactInterval dot = p.iA * q.iA + p.iB * q.iB;
            int s = dot.Sign();
            if (s != 2) return s;
            return (p.ExactA * q.ExactA + p.ExactB * q.ExactB).Sign;
        }

        /// <summary>
        /// Exact 3x3 determinant N_ijk = C_i D_jk + C_j D_ki + C_k D_ij.
        /// </summary>
        internal static ExactDyadic Det3NExact(RoofPlane pi, RoofPlane pj, RoofPlane pk)
        {
            ExactDyadic djk = Det2Exact(pj, pk);
            ExactDyadic dki = Det2Exact(pk, pi);
            ExactDyadic dij = Det2Exact(pi, pj);
            return pi.ExactC * djk + pj.ExactC * dki + pk.ExactC * dij;
        }

        // =========================================================================
        // 3-plane event triple (covers ALL edge events and ALL split events)
        // =========================================================================

        /// <summary>
        /// Exact 3-plane event intersection Pi_i cap Pi_j cap Pi_k with certified interval bounds on (x, y, t).
        /// </summary>
        internal readonly struct EventTriple
        {
            const byte FlagTimeTightened = 1;
            const byte FlagHasXY = 2;

            public readonly RoofPlane Pi, Pj, Pk;
            public readonly ExactInterval TimeInterval;
            public readonly ExactInterval XInterval;
            public readonly ExactInterval YInterval;
            public readonly int SignM; // +1 or -1 (never 0 for a valid event triple)
            readonly byte flags;

            public bool IsTimeTightened { get { return (flags & FlagTimeTightened) != 0; } }
            public bool HasXY { get { return (flags & FlagHasXY) != 0; } }

            public EventTriple(RoofPlane pi, RoofPlane pj, RoofPlane pk,
                ExactInterval timeIv, ExactInterval xIv, ExactInterval yIv, int signM,
                bool isTimeTightened = false, bool hasXY = true)
            {
                Pi = pi; Pj = pj; Pk = pk;
                TimeInterval = timeIv;
                XInterval = xIv;
                YInterval = yIv;
                SignM = signM;
                flags = (byte)((isTimeTightened ? FlagTimeTightened : 0) | (hasXY ? FlagHasXY : 0));
            }
        }

        /// <summary>
        /// Precomputed plane-pair coefficients and certified 2D ray bounds for a fixed reflex vertex
        /// <c>v = (Pi, Pj)</c>, enabling O(1) certified rejection of non-approaching and out-of-window split
        /// edges and certified best-first dual-plane BVH pruning without false negatives.
        /// </summary>
        internal readonly struct SplitVertexPrecomp
        {
            public readonly RoofPlane Pi, Pj;
            public readonly ExactInterval Ux, Uy, UL;
            public readonly ExactInterval Wx, Wy;
            public readonly ExactInterval X0, Y0, Vx, Vy;
            public readonly bool HasFiniteRay;
            public readonly double TRayExitHi;

            public SplitVertexPrecomp(RoofPlane pi, RoofPlane pj)
                : this(pi, pj, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, 128)
            {
            }

            public SplitVertexPrecomp(
                RoofPlane pi, RoofPlane pj,
                double bboxMinX, double bboxMaxX, double bboxMinY, double bboxMaxY,
                int maxRadicalBits)
            {
                Pi = pi; Pj = pj;
                ExactInterval ul = Det2Interval(pi, pj);
                ExactInterval ux = pi.iB * pj.iL - pj.iB * pi.iL;
                ExactInterval uy = pj.iA * pi.iL - pi.iA * pj.iL;
                ExactInterval wx = pi.iB * pj.iC - pj.iB * pi.iC;
                ExactInterval wy = pj.iA * pi.iC - pi.iA * pj.iC;

                // On near-180-degree reflex corners (e.g. curved STL fillets), Stage-1 double subtraction loses bits.
                // Refine UL, Wx, Wy, Ux, Uy once per reflex vertex using exact dyadics and cached 128-bit sqrts so
                // the certified ray (X0, Y0) + t * (Vx, Vy) remains 1-ULP tight for BVH pruning and bbox exit bounds.
                bool wideUl = ul.Hi >= 0.0 || !MathUtil.IsFinite(ul.Hi - ul.Lo) || (ul.Hi - ul.Lo) > 1e-10 * Math.Abs(ul.Lo);
                if (wideUl) {
                    ExactDyadic dEx = Det2Exact(pi, pj);
                    if (dEx.Sign < 0) {
                        ExactInterval ulTight = CertifiedBigIntRatioInterval(dEx.M, dEx.M, BigInteger.One, -dEx.E);
                        if (ulTight.Hi < 0.0) ul = ulTight;
                    }
                    ExactDyadic wxEx = pi.ExactB * pj.ExactC - pj.ExactB * pi.ExactC;
                    ExactDyadic wyEx = pj.ExactA * pi.ExactC - pi.ExactA * pj.ExactC;
                    wx = wxEx.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(wxEx.M, wxEx.M, BigInteger.One, -wxEx.E);
                    wy = wyEx.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(wyEx.M, wyEx.M, BigInteger.One, -wyEx.E);

                    if (maxRadicalBits >= 128) {
                        var uTerms = new RadicalTerm[2];
                        uTerms[0] = pj.ScaleL(pi.ExactB);
                        uTerms[1] = pi.ScaleL(-pj.ExactB);
                        if (!EvalRawTermsP128(uTerms, 2, out BigInteger uxLo, out BigInteger uxHi, out int uxExp)) {
                            ux = ExactInterval.Of(0.0);
                        } else {
                            ExactInterval uxTight = CertifiedBigIntRatioInterval(uxLo, uxHi, BigInteger.One, 128 - uxExp);
                            double lo = Math.Max(ux.Lo, uxTight.Lo), hi = Math.Min(ux.Hi, uxTight.Hi);
                            if (lo <= hi) ux = new ExactInterval(lo, hi);
                        }

                        uTerms[0] = pi.ScaleL(pj.ExactA);
                        uTerms[1] = pj.ScaleL(-pi.ExactA);
                        if (!EvalRawTermsP128(uTerms, 2, out BigInteger uyLo, out BigInteger uyHi, out int uyExp)) {
                            uy = ExactInterval.Of(0.0);
                        } else {
                            ExactInterval uyTight = CertifiedBigIntRatioInterval(uyLo, uyHi, BigInteger.One, 128 - uyExp);
                            double lo = Math.Max(uy.Lo, uyTight.Lo), hi = Math.Min(uy.Hi, uyTight.Hi);
                            if (lo <= hi) uy = new ExactInterval(lo, hi);
                        }
                    }
                }

                UL = ul;
                Ux = ux;
                Uy = uy;
                Wx = wx;
                Wy = wy;

                if (ul.Hi < 0.0) {
                    if (!pi.IsVertical && !pj.IsVertical && pi.V.x == pj.U.x && pi.V.y == pj.U.y) {
                        X0 = ExactInterval.Of(pi.V.x);
                        Y0 = ExactInterval.Of(pi.V.y);
                    } else {
                        X0 = wx / ul;
                        Y0 = wy / ul;
                    }
                    Vx = (-ux) / ul;
                    Vy = (-uy) / ul;
                    HasFiniteRay =
                        MathUtil.IsFinite(X0.Lo) && MathUtil.IsFinite(X0.Hi) &&
                        MathUtil.IsFinite(Y0.Lo) && MathUtil.IsFinite(Y0.Hi) &&
                        MathUtil.IsFinite(Vx.Lo) && MathUtil.IsFinite(Vx.Hi) &&
                        MathUtil.IsFinite(Vy.Lo) && MathUtil.IsFinite(Vy.Hi);
                } else {
                    X0 = Y0 = Vx = Vy = new ExactInterval(double.NegativeInfinity, double.PositiveInfinity);
                    HasFiniteRay = false;
                }

                // Certified upper bound on time t when ray (X0, Y0) + t * (Vx, Vy) exits [bboxMinX, bboxMaxX] x [bboxMinY, bboxMaxY].
                // Any split at t > TRayExitHi is proven strictly outside the outer polygon bounding box (zero false negatives).
                double tExit = double.PositiveInfinity;
                if (HasFiniteRay && MathUtil.IsFinite(bboxMinX) && MathUtil.IsFinite(bboxMaxX) &&
                    MathUtil.IsFinite(bboxMinY) && MathUtil.IsFinite(bboxMaxY)) {
                    if (Vx.Lo > 0.0) {
                        double num = ExactInterval.Up(bboxMaxX - X0.Lo);
                        double tx = num <= 0.0 ? 0.0 : ExactInterval.Up(num / Vx.Lo);
                        if (MathUtil.IsFinite(tx) && tx < tExit) tExit = tx;
                    } else if (Vx.Hi < 0.0) {
                        double num = ExactInterval.Up(X0.Hi - bboxMinX);
                        double tx = num <= 0.0 ? 0.0 : ExactInterval.Up(num / (-Vx.Hi));
                        if (MathUtil.IsFinite(tx) && tx < tExit) tExit = tx;
                    }
                    if (Vy.Lo > 0.0) {
                        double num = ExactInterval.Up(bboxMaxY - Y0.Lo);
                        double ty = num <= 0.0 ? 0.0 : ExactInterval.Up(num / Vy.Lo);
                        if (MathUtil.IsFinite(ty) && ty < tExit) tExit = ty;
                    } else if (Vy.Hi < 0.0) {
                        double num = ExactInterval.Up(Y0.Hi - bboxMinY);
                        double ty = num <= 0.0 ? 0.0 : ExactInterval.Up(num / (-Vy.Hi));
                        if (MathUtil.IsFinite(ty) && ty < tExit) tExit = ty;
                    }
                }
                TRayExitHi = tExit;
            }

            /// <summary>
            /// Returns true iff edge <paramref name="pk"/> is CERTIFIED not to be a valid reflex split event
            /// with <c>M &lt; 0</c> and <c>t in [tMinLo, tMaxHi]</c>. Never has false positives.
            /// </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool CanCertifyRejectSplit(RoofPlane pk, double tMinLo, double tMaxHi)
            {
                ExactInterval iM = pk.iA * Ux + pk.iB * Uy + pk.iL * UL;
                if (iM.Lo >= 0.0) return true;
                if (iM.Hi < 0.0) {
                    ExactInterval iN = (!pk.IsVertical && HasFiniteRay)
                        ? UL * (pk.iA * (X0 - ExactInterval.Of(pk.U.x)) + pk.iB * (Y0 - ExactInterval.Of(pk.U.y)))
                        : (pk.iA * Wx + pk.iB * Wy + pk.iC * UL);
                    if (tMinLo >= 0.0) {
                        ExactInterval rhsMin = new ExactInterval(tMinLo, tMinLo) * iM;
                        if (iN.Lo > rhsMin.Hi) return true;
                    }
                    if (MathUtil.IsFinite(tMaxHi)) {
                        ExactInterval rhsMax = new ExactInterval(tMaxHi, tMaxHi) * iM;
                        if (iN.Hi < rhsMax.Lo) return true;
                    }
                }
                return false;
            }
        }

        /// <summary>
        /// Certified 2D motion ray <c>(X0, Y0) + t * (Vx, Vy)</c> for any non-antiparallel wavefront corner
        /// defined by two incident planes <c>(p1, p2)</c> (convex, collinear, or reflex). Used by Idea A to compute
        /// sound segment endpoint enclosures at candidate split times without false rejections.
        /// </summary>
        internal readonly struct CornerRay
        {
            public readonly ExactInterval X0, Y0, Vx, Vy;
            public readonly bool HasFiniteRay;

            public CornerRay(ExactInterval x0, ExactInterval y0, ExactInterval vx, ExactInterval vy, bool hasFiniteRay)
            {
                X0 = x0; Y0 = y0; Vx = vx; Vy = vy;
                HasFiniteRay = hasFiniteRay;
            }
        }

        /// <summary>
        /// Computes a certified 2D ray <c>(X0, Y0) + t * (Vx, Vy)</c> enclosing the exact trajectory of the corner
        /// <c>p1 cap p2</c>. Returns <c>HasFiniteRay == false</c> whenever <c>Det2(p1, p2)</c> cannot be separated
        /// from zero or any endpoint is non-finite (conservative: caller skips rejection).
        /// </summary>
        internal static CornerRay ComputeCornerRay(RoofPlane p1, RoofPlane p2, int maxRadicalBits)
        {
            ExactInterval d = Det2Interval(p1, p2);
            int dSign = d.Sign();
            if (dSign == 0)
                return default(CornerRay);

            ExactInterval ux = p1.iB * p2.iL - p2.iB * p1.iL;
            ExactInterval uy = p2.iA * p1.iL - p1.iA * p2.iL;
            ExactInterval wx = p1.iB * p2.iC - p2.iB * p1.iC;
            ExactInterval wy = p2.iA * p1.iC - p1.iA * p2.iC;

            bool wideD = (dSign == 2) || !MathUtil.IsFinite(d.Hi - d.Lo) ||
                         (d.Hi - d.Lo) > 1e-10 * Math.Max(Math.Abs(d.Lo), Math.Abs(d.Hi));
            if (wideD) {
                ExactDyadic dEx = Det2Exact(p1, p2);
                if (dEx.Sign == 0)
                    return default(CornerRay);
                ExactInterval dTight = CertifiedBigIntRatioInterval(dEx.M, dEx.M, BigInteger.One, -dEx.E);
                if (dTight.Sign() == dEx.Sign)
                    d = dTight;
                else if (dSign == 2)
                    return default(CornerRay);

                ExactDyadic wxEx = p1.ExactB * p2.ExactC - p2.ExactB * p1.ExactC;
                ExactDyadic wyEx = p2.ExactA * p1.ExactC - p1.ExactA * p2.ExactC;
                wx = wxEx.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(wxEx.M, wxEx.M, BigInteger.One, -wxEx.E);
                wy = wyEx.M.IsZero ? ExactInterval.Of(0.0) : CertifiedBigIntRatioInterval(wyEx.M, wyEx.M, BigInteger.One, -wyEx.E);

                if (maxRadicalBits >= 128) {
                    var uTerms = new RadicalTerm[2];
                    uTerms[0] = p2.ScaleL(p1.ExactB);
                    uTerms[1] = p1.ScaleL(-p2.ExactB);
                    if (!EvalRawTermsP128(uTerms, 2, out BigInteger uxLo, out BigInteger uxHi, out int uxExp)) {
                        ux = ExactInterval.Of(0.0);
                    } else {
                        ExactInterval uxTight = CertifiedBigIntRatioInterval(uxLo, uxHi, BigInteger.One, 128 - uxExp);
                        double lo = Math.Max(ux.Lo, uxTight.Lo), hi = Math.Min(ux.Hi, uxTight.Hi);
                        if (lo <= hi) ux = new ExactInterval(lo, hi);
                    }

                    uTerms[0] = p1.ScaleL(p2.ExactA);
                    uTerms[1] = p2.ScaleL(-p1.ExactA);
                    if (!EvalRawTermsP128(uTerms, 2, out BigInteger uyLo, out BigInteger uyHi, out int uyExp)) {
                        uy = ExactInterval.Of(0.0);
                    } else {
                        ExactInterval uyTight = CertifiedBigIntRatioInterval(uyLo, uyHi, BigInteger.One, 128 - uyExp);
                        double lo = Math.Max(uy.Lo, uyTight.Lo), hi = Math.Min(uy.Hi, uyTight.Hi);
                        if (lo <= hi) uy = new ExactInterval(lo, hi);
                    }
                }
            }

            if (d.Sign() == 0 || d.Sign() == 2)
                return default(CornerRay);

            ExactInterval x0, y0;
            if (!p1.IsVertical && !p2.IsVertical && p1.V.x == p2.U.x && p1.V.y == p2.U.y) {
                x0 = ExactInterval.Of(p1.V.x);
                y0 = ExactInterval.Of(p1.V.y);
            } else if (p1.IsVertical && !p2.IsVertical && (p1.V.x != p1.U.x || p1.V.y != p1.U.y) &&
                       p1.U.x == p2.U.x && p1.U.y == p2.U.y) {
                x0 = ExactInterval.Of(p2.U.x);
                y0 = ExactInterval.Of(p2.U.y);
            } else {
                x0 = wx / d;
                y0 = wy / d;
            }
            ExactInterval vx = (-ux) / d;
            ExactInterval vy = (-uy) / d;
            bool finite =
                MathUtil.IsFinite(x0.Lo) && MathUtil.IsFinite(x0.Hi) &&
                MathUtil.IsFinite(y0.Lo) && MathUtil.IsFinite(y0.Hi) &&
                MathUtil.IsFinite(vx.Lo) && MathUtil.IsFinite(vx.Hi) &&
                MathUtil.IsFinite(vy.Lo) && MathUtil.IsFinite(vy.Hi);
            return new CornerRay(x0, y0, vx, vy, finite);
        }

        /// <summary>
        /// Converts a certified BigInteger interval <c>[lo / den, hi / den]</c> (with <c>den &gt; 0</c>)
        /// into a sound outward-rounded <see cref="ExactInterval"/>.
        /// </summary>
        internal static ExactInterval CertifiedBigIntRatioInterval(BigInteger lo, BigInteger hi, BigInteger den, int pow2Shift)
        {
            double qLo = ExactDyadic.Quotient(new ExactDyadic(lo, -pow2Shift), new ExactDyadic(den, 0));
            double qHi = ExactDyadic.Quotient(new ExactDyadic(hi, -pow2Shift), new ExactDyadic(den, 0));
            double outLo = !MathUtil.IsFinite(qLo)
                ? (qLo > 0.0 ? double.MaxValue : double.NegativeInfinity)
                : (qLo == 0.0 ? (lo.Sign >= 0 ? 0.0 : -double.Epsilon) : ExactInterval.Down(qLo));
            double outHi = !MathUtil.IsFinite(qHi)
                ? (qHi < 0.0 ? -double.MaxValue : double.PositiveInfinity)
                : (qHi == 0.0 ? (hi.Sign <= 0 ? 0.0 : double.Epsilon) : ExactInterval.Up(qHi));
            // Preserve proven strict sign when non-zero
            if (lo.Sign > 0 && outLo < 0.0) outLo = 0.0;
            if (hi.Sign < 0 && outHi > 0.0) outHi = 0.0;
            return new ExactInterval(outLo, outHi);
        }

        /// <summary>
        /// Refines a wide Stage-1 event time interval <paramref name="stage1T"/> to a certified 1-ULP enclosure
        /// using exact <see cref="Det3NExact"/> and cached 128-bit <see cref="EvalRawTermsP128"/> bounds on <c>M_ijk</c>.
        /// Always returns a mathematically sound enclosure containing exact <c>N_ijk / M_ijk</c>.
        /// </summary>
        internal static ExactInterval TryTightenEventTimeIntervalP128(
            RoofPlane pi, RoofPlane pj, RoofPlane pk,
            int signM,
            ExactInterval stage1T,
            bool hasP128M,
            BigInteger mLo128,
            BigInteger mHi128,
            int mExp128)
        {
            ExactDyadic nEx = Det3NExact(pi, pj, pk);
            if (nEx.M.IsZero)
                return ExactInterval.Of(0.0);

            if (!hasP128M) {
                var mTerms = new RadicalTerm[3];
                mTerms[0] = pi.ScaleL(Det2Exact(pj, pk));
                mTerms[1] = pj.ScaleL(Det2Exact(pk, pi));
                mTerms[2] = pk.ScaleL(Det2Exact(pi, pj));
                if (!EvalRawTermsP128(mTerms, 3, out mLo128, out mHi128, out mExp128))
                    return stage1T;
            }

            if (signM > 0) {
                if (mLo128.Sign <= 0) return stage1T;
            } else {
                if (mHi128.Sign >= 0) return stage1T;
            }

            BigInteger mSmall = signM > 0 ? mLo128 : -mHi128;
            BigInteger mLarge = signM > 0 ? mHi128 : -mLo128;
            BigInteger absN = BigInteger.Abs(nEx.M);
            // |N| / |M| = (absN * 2^nEx.E) / (|mScaled| * 2^(mExp128 - 128)) = (absN / |mScaled|) * 2^(nEx.E - mExp128 + 128)
            int pow2Shift = mExp128 - 128 - nEx.E;
            double absLo = CertifiedBigIntRatioInterval(absN, absN, mLarge, pow2Shift).Lo;
            double absHi = CertifiedBigIntRatioInterval(absN, absN, mSmall, pow2Shift).Hi;
            int tSign = nEx.Sign * signM;
            ExactInterval tight = tSign > 0
                ? new ExactInterval(absLo, absHi)
                : new ExactInterval(-absHi, -absLo);

            double lo = Math.Max(stage1T.Lo, tight.Lo);
            double hi = Math.Min(stage1T.Hi, tight.Hi);
            return lo <= hi ? new ExactInterval(lo, hi) : tight;
        }

        /// <summary>
        /// Computes the 3-plane intersection (Pi_i, Pi_j, Pi_k), deciding the exact sign of M_ijk = D_jk L_i + D_ki L_j + D_ij L_k.
        /// When the double interval <c>iM</c> straddles 0, refines <c>iM</c> via exact certified BigInteger radical
        /// intervals; when <c>TimeInterval</c> suffers near-cancellation (width &gt; 1e-12 * scale), refines it once via
        /// cached 128-bit bounds so downstream <see cref="CompareEventTimes(EventTriple, EventTriple, int)"/> calls resolve in O(1) doubles.
        /// </summary>
        internal static ExactSignResult TryCreateEventTriple(
            RoofPlane pi, RoofPlane pj, RoofPlane pk,
            int maxRadicalBits,
            out EventTriple triple,
            bool computeXY = true)
        {
            triple = default(EventTriple);

            ExactInterval djk = Det2Interval(pj, pk);
            ExactInterval dki = Det2Interval(pk, pi);
            ExactInterval dij = Det2Interval(pi, pj);

            ExactInterval iM = djk * pi.iL + dki * pj.iL + dij * pk.iL;
            int signM = iM.Sign();
            bool hasP128M = false;
            BigInteger mLo128 = BigInteger.Zero, mHi128 = BigInteger.Zero;
            int mExp128 = 0;

            if (signM == 2) {
                var mTerms = new RadicalTerm[3];
                mTerms[0] = pi.ScaleL(Det2Exact(pj, pk));
                mTerms[1] = pj.ScaleL(Det2Exact(pk, pi));
                mTerms[2] = pk.ScaleL(Det2Exact(pi, pj));

                bool resolved = false;
                if (maxRadicalBits >= 128) {
                    if (!EvalRawTermsP128(mTerms, 3, out BigInteger rawLo, out BigInteger rawHi, out int rawExp))
                        return ExactSignResult.Zero;
                    if (rawLo.Sign > 0) {
                        signM = 1;
                        iM = CertifiedBigIntRatioInterval(rawLo, rawHi, BigInteger.One, 128 - rawExp);
                        hasP128M = true; mLo128 = rawLo; mHi128 = rawHi; mExp128 = rawExp;
                        resolved = true;
                    } else if (rawHi.Sign < 0) {
                        signM = -1;
                        iM = CertifiedBigIntRatioInterval(rawLo, rawHi, BigInteger.One, 128 - rawExp);
                        hasP128M = true; mLo128 = rawLo; mHi128 = rawHi; mExp128 = rawExp;
                        resolved = true;
                    }
                }

                if (!resolved) {
                    ReduceRadicalClasses(mTerms, 3, out List<BigRat> mCoeffs, out List<BigInteger> mRads);
                    if (mCoeffs.Count == 0)
                        return ExactSignResult.Zero;

                    ClearRationalDenominators(mCoeffs, out BigInteger[] intCoeffs, out BigInteger commonDen);
                    BigInteger[] rads = mRads.ToArray();

                    int limit = Math.Max(64, maxRadicalBits);
                    int startP = maxRadicalBits >= 128 ? 256 : 64;
                    if (startP > limit) startP = limit;
                    for (int p = startP; ; p = (p < limit) ? Math.Min(limit, p * 2) : limit + 1) {
                        if (p > limit) break;
                        EvalCertifiedRadicalInterval(intCoeffs, rads, p, out BigInteger mLo, out BigInteger mHi);
                        if (mLo.Sign > 0) {
                            signM = 1;
                            iM = CertifiedBigIntRatioInterval(mLo, mHi, commonDen, p);
                            resolved = true;
                            break;
                        }
                        if (mHi.Sign < 0) {
                            signM = -1;
                            iM = CertifiedBigIntRatioInterval(mLo, mHi, commonDen, p);
                            resolved = true;
                            break;
                        }
                    }
                }
                if (!resolved)
                    return ExactSignResult.Undecidable;
            } else if (signM == 0) {
                return ExactSignResult.Zero;
            }

            // Shift Stage-1 origin to an exact vertex on one (or two) of the incident planes so
            // C'_p = A_p*(ox - U_p.x) + B_p*(oy - U_p.y) vanishes identically on the anchored plane(s)
            // and eliminates catastrophic cancellation in iN, iXNum, iYNum without changing any exact value.
            double ox = 0.0, oy = 0.0;
            bool ciZero = false, cjZero = false, ckZero = false;
            if (!pi.IsVertical && !pj.IsVertical && pi.V.x == pj.U.x && pi.V.y == pj.U.y) {
                ox = pi.V.x; oy = pi.V.y;
                ciZero = true; cjZero = true;
            } else if (!pj.IsVertical && !pk.IsVertical && pj.V.x == pk.U.x && pj.V.y == pk.U.y) {
                ox = pj.V.x; oy = pj.V.y;
                cjZero = true; ckZero = true;
            } else if (!pi.IsVertical) {
                ox = pi.V.x; oy = pi.V.y;
                ciZero = true;
            } else if (!pj.IsVertical) {
                ox = pj.U.x; oy = pj.U.y;
                cjZero = true;
            } else if (!pk.IsVertical) {
                ox = pk.U.x; oy = pk.U.y;
                ckZero = true;
            }

            ExactInterval iN;
            ExactInterval iXNum = default(ExactInterval), iYNum = default(ExactInterval);
            if (ciZero && cjZero) {
                ExactInterval ck = ShiftedPlaneC(pk, ox, oy);
                iN = ck * dij;
                if (computeXY) {
                    iXNum = ck * (pj.iB * pi.iL - pi.iB * pj.iL);
                    iYNum = ck * (pi.iA * pj.iL - pj.iA * pi.iL);
                }
            } else if (cjZero && ckZero) {
                ExactInterval ci = ShiftedPlaneC(pi, ox, oy);
                iN = ci * djk;
                if (computeXY) {
                    iXNum = ci * (pk.iB * pj.iL - pj.iB * pk.iL);
                    iYNum = ci * (pj.iA * pk.iL - pk.iA * pj.iL);
                }
            } else {
                ExactInterval ci = ciZero ? ExactInterval.Of(0.0) : ShiftedPlaneC(pi, ox, oy);
                ExactInterval cj = cjZero ? ExactInterval.Of(0.0) : ShiftedPlaneC(pj, ox, oy);
                ExactInterval ck = ckZero ? ExactInterval.Of(0.0) : ShiftedPlaneC(pk, ox, oy);
                iN = ci * djk + cj * dki + ck * dij;
                if (computeXY) {
                    iXNum = (pj.iB * ck - pk.iB * cj) * pi.iL
                          + (pk.iB * ci - pi.iB * ck) * pj.iL
                          + (pi.iB * cj - pj.iB * ci) * pk.iL;
                    iYNum = (cj * pk.iA - ck * pj.iA) * pi.iL
                          + (ck * pi.iA - ci * pk.iA) * pj.iL
                          + (ci * pj.iA - cj * pi.iA) * pk.iL;
                }
            }

            ExactInterval iT = iN / iM;

            double widthT = iT.Hi - iT.Lo;
            double scaleT = Math.Max(1.0, Math.Max(Math.Abs(iT.Lo), Math.Abs(iT.Hi)));
            bool isTimeTightened = MathUtil.IsFinite(widthT) && widthT <= 1e-14 * scaleT;
            if (!isTimeTightened && maxRadicalBits >= 128 && (hasP128M || !MathUtil.IsFinite(widthT))) {
                iT = TryTightenEventTimeIntervalP128(pi, pj, pk, signM, iT, hasP128M, mLo128, mHi128, mExp128);
                isTimeTightened = true;
            }

            if (computeXY) {
                ExactInterval iX = ExactInterval.Of(ox) + (iXNum / iM);
                ExactInterval iY = ExactInterval.Of(oy) + (iYNum / iM);
                triple = new EventTriple(pi, pj, pk, iT, iX, iY, signM, isTimeTightened, hasXY: true);
            } else {
                triple = new EventTriple(pi, pj, pk, iT, default(ExactInterval), default(ExactInterval), signM, isTimeTightened, hasXY: false);
            }
            return signM > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Fused certified split-candidate rejection and <see cref="EventTriple"/> creation reusing
        /// <paramref name="pre"/> so <c>iM</c> and <c>iN</c> are computed once and <c>(XInterval, YInterval)</c>
        /// divisions are deferred (B.1). Returns <see cref="ExactSignResult.Negative"/> iff <c>M &lt; 0</c> and the
        /// event was not certified outside <c>[tMinLo, tMaxHi]</c>; returns <see cref="ExactSignResult.Positive"/>
        /// or <see cref="ExactSignResult.Zero"/> on certified rejection; <see cref="ExactSignResult.Undecidable"/> on cap hit.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static ExactSignResult TryCreateSplitEventTriple(
            in SplitVertexPrecomp pre,
            RoofPlane pk,
            double tMinLo,
            double tMaxHi,
            int maxRadicalBits,
            out EventTriple triple)
        {
            triple = default(EventTriple);
            ExactInterval iM = pk.iA * pre.Ux + pk.iB * pre.Uy + pk.iL * pre.UL;
            if (iM.Lo >= 0.0)
                return ExactSignResult.Positive;

            if (iM.Hi < 0.0) {
                ExactInterval iN = (!pk.IsVertical && pre.HasFiniteRay)
                    ? pre.UL * (pk.iA * (pre.X0 - ExactInterval.Of(pk.U.x)) + pk.iB * (pre.Y0 - ExactInterval.Of(pk.U.y)))
                    : (pk.iA * pre.Wx + pk.iB * pre.Wy + pk.iC * pre.UL);

                if (tMinLo >= 0.0) {
                    ExactInterval rhsMin = new ExactInterval(tMinLo, tMinLo) * iM;
                    if (iN.Lo > rhsMin.Hi) return ExactSignResult.Positive;
                }
                if (MathUtil.IsFinite(tMaxHi)) {
                    ExactInterval rhsMax = new ExactInterval(tMaxHi, tMaxHi) * iM;
                    if (iN.Hi < rhsMax.Lo) return ExactSignResult.Positive;
                }

                ExactInterval iT = iN / iM;
                double widthT = iT.Hi - iT.Lo;
                double scaleT = Math.Max(1.0, Math.Max(Math.Abs(iT.Lo), Math.Abs(iT.Hi)));
                bool isTimeTightened = MathUtil.IsFinite(widthT) && widthT <= 1e-14 * scaleT;
                if (!isTimeTightened && maxRadicalBits >= 128 && !MathUtil.IsFinite(widthT)) {
                    iT = TryTightenEventTimeIntervalP128(pre.Pi, pre.Pj, pk, -1, iT, false, BigInteger.Zero, BigInteger.Zero, 0);
                    isTimeTightened = true;
                }
                triple = new EventTriple(pre.Pi, pre.Pj, pk, iT, default(ExactInterval), default(ExactInterval), -1, isTimeTightened, hasXY: false);
                return ExactSignResult.Negative;
            }

            return TryCreateEventTriple(pre.Pi, pre.Pj, pk, maxRadicalBits, out triple, computeXY: false);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static EventTriple WithEventXY(in EventTriple e, in ExactInterval xIv, in ExactInterval yIv)
        {
            return new EventTriple(e.Pi, e.Pj, e.Pk, e.TimeInterval, xIv, yIv, e.SignM, e.IsTimeTightened, hasXY: true);
        }

        /// <summary>
        /// Returns certified Stage-1 <c>(XInterval, YInterval)</c> for <paramref name="e"/>, computing them lazily
        /// via the shifted local-anchor Cramer identity when <see cref="EventTriple.HasXY"/> is false.
        /// </summary>
        internal static void ComputeEventXY(in EventTriple e, out ExactInterval xIv, out ExactInterval yIv)
        {
            if (e.HasXY) {
                xIv = e.XInterval;
                yIv = e.YInterval;
                return;
            }
            RoofPlane pi = e.Pi, pj = e.Pj, pk = e.Pk;
            ExactInterval djk = Det2Interval(pj, pk);
            ExactInterval dki = Det2Interval(pk, pi);
            ExactInterval dij = Det2Interval(pi, pj);
            ExactInterval iM = djk * pi.iL + dki * pj.iL + dij * pk.iL;
            if (iM.Sign() == 2 || iM.Sign() == 0) {
                // Stage-1 denominator straddles 0: fall back to whole interval (always sound for Stage-1 filters)
                xIv = new ExactInterval(double.NegativeInfinity, double.PositiveInfinity);
                yIv = new ExactInterval(double.NegativeInfinity, double.PositiveInfinity);
                return;
            }

            double ox = 0.0, oy = 0.0;
            bool ciZero = false, cjZero = false, ckZero = false;
            if (!pi.IsVertical && !pj.IsVertical && pi.V.x == pj.U.x && pi.V.y == pj.U.y) {
                ox = pi.V.x; oy = pi.V.y;
                ciZero = true; cjZero = true;
            } else if (!pj.IsVertical && !pk.IsVertical && pj.V.x == pk.U.x && pj.V.y == pk.U.y) {
                ox = pj.V.x; oy = pj.V.y;
                cjZero = true; ckZero = true;
            } else if (!pi.IsVertical) {
                ox = pi.V.x; oy = pi.V.y;
                ciZero = true;
            } else if (!pj.IsVertical) {
                ox = pj.U.x; oy = pj.U.y;
                cjZero = true;
            } else if (!pk.IsVertical) {
                ox = pk.U.x; oy = pk.U.y;
                ckZero = true;
            }

            ExactInterval iXNum, iYNum;
            if (ciZero && cjZero) {
                ExactInterval ck = ShiftedPlaneC(pk, ox, oy);
                iXNum = ck * (pj.iB * pi.iL - pi.iB * pj.iL);
                iYNum = ck * (pi.iA * pj.iL - pj.iA * pi.iL);
            } else if (cjZero && ckZero) {
                ExactInterval ci = ShiftedPlaneC(pi, ox, oy);
                iXNum = ci * (pk.iB * pj.iL - pj.iB * pk.iL);
                iYNum = ci * (pj.iA * pk.iL - pk.iA * pj.iL);
            } else {
                ExactInterval ci = ciZero ? ExactInterval.Of(0.0) : ShiftedPlaneC(pi, ox, oy);
                ExactInterval cj = cjZero ? ExactInterval.Of(0.0) : ShiftedPlaneC(pj, ox, oy);
                ExactInterval ck = ckZero ? ExactInterval.Of(0.0) : ShiftedPlaneC(pk, ox, oy);
                iXNum = (pj.iB * ck - pk.iB * cj) * pi.iL
                      + (pk.iB * ci - pi.iB * ck) * pj.iL
                      + (pi.iB * cj - pj.iB * ci) * pk.iL;
                iYNum = (cj * pk.iA - ck * pj.iA) * pi.iL
                      + (ck * pi.iA - ci * pk.iA) * pj.iL
                      + (ci * pj.iA - cj * pi.iA) * pk.iL;
            }

            xIv = ExactInterval.Of(ox) + (iXNum / iM);
            yIv = ExactInterval.Of(oy) + (iYNum / iM);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ExactInterval ShiftedPlaneC(RoofPlane p, double ox, double oy)
        {
            if (!p.IsVertical) {
                if ((ox == p.U.x && oy == p.U.y) || (ox == p.V.x && oy == p.V.y))
                    return ExactInterval.Of(0.0);
                return p.iA * (ExactInterval.Of(ox) - ExactInterval.Of(p.U.x))
                     + p.iB * (ExactInterval.Of(oy) - ExactInterval.Of(p.U.y));
            }
            return p.iA * ExactInterval.Of(ox) + p.iB * ExactInterval.Of(oy) + p.iC;
        }

        /// <summary>
        /// Lazily refines <see cref="EventTriple.TimeInterval"/> at most once using exact <see cref="Det3NExact"/>
        /// and cached 128-bit <see cref="EvalRawTermsP128"/> bounds, marking <see cref="EventTriple.IsTimeTightened"/>.
        /// </summary>
        internal static EventTriple TightenEventTime(in EventTriple e, int maxRadicalBits)
        {
            if (e.IsTimeTightened || maxRadicalBits < 128)
                return e;
            ExactInterval tight = TryTightenEventTimeIntervalP128(
                e.Pi, e.Pj, e.Pk, e.SignM, e.TimeInterval,
                hasP128M: false, BigInteger.Zero, BigInteger.Zero, 0);
            return new EventTriple(e.Pi, e.Pj, e.Pk, tight, e.XInterval, e.YInterval, e.SignM, isTimeTightened: true, hasXY: e.HasXY);
        }

        /// <summary>
        /// Exact comparison of event time <paramref name="e"/> against an exact dyadic double time <paramref name="tDouble"/>
        /// (in normalized coordinates). Returns sign(e.t - tDouble).
        /// </summary>
        internal static ExactSignResult CompareEventTimeToDouble(in EventTriple e, double tDouble, int maxRadicalBits)
        {
            if (e.TimeInterval.Lo > tDouble) return ExactSignResult.Positive;
            if (e.TimeInterval.Hi < tDouble) return ExactSignResult.Negative;

            ExactDyadic n = Det3NExact(e.Pi, e.Pj, e.Pk);
            if (tDouble == 0.0) {
                int s = n.Sign * e.SignM;
                return s > 0 ? ExactSignResult.Positive : s < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }

            ExactDyadic negT = -ExactDyadic.Of(tDouble);
            var terms = new RadicalTerm[4];
            terms[0] = new RadicalTerm(n, BigInteger.One);
            terms[1] = e.Pi.ScaleL(negT * Det2Exact(e.Pj, e.Pk));
            terms[2] = e.Pj.ScaleL(negT * Det2Exact(e.Pk, e.Pi));
            terms[3] = e.Pk.ScaleL(negT * Det2Exact(e.Pi, e.Pj));

            ExactSignResult numSign = RadicalSumSign(terms, 4, maxRadicalBits);
            if (numSign == ExactSignResult.Undecidable || numSign == ExactSignResult.Zero)
                return numSign;
            int finalSign = (int)numSign * e.SignM;
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact comparison of two 3-plane event times: returns sign(a.t - b.t).
        /// Stage 1: disjoint <see cref="ExactInterval"/> check in O(1) doubles.
        /// Stage 1b: lazy one-time 128-bit <see cref="TightenEventTime"/> refinement written back to <paramref name="a"/>
        /// and/or <paramref name="b"/> on interval overlap.
        /// Stage 2: exact 6-term <see cref="RadicalSumSign"/> on <c>(N_a M_b - N_b M_a) / (M_a M_b)</c>.
        /// </summary>
        internal static ExactSignResult CompareEventTimes(ref EventTriple a, ref EventTriple b, int maxRadicalBits)
        {
            if (a.TimeInterval.Hi < b.TimeInterval.Lo) return ExactSignResult.Negative;
            if (a.TimeInterval.Lo > b.TimeInterval.Hi) return ExactSignResult.Positive;

            if (maxRadicalBits >= 128) {
                if (!a.IsTimeTightened) {
                    a = TightenEventTime(a, maxRadicalBits);
                    if (a.TimeInterval.Hi < b.TimeInterval.Lo) return ExactSignResult.Negative;
                    if (a.TimeInterval.Lo > b.TimeInterval.Hi) return ExactSignResult.Positive;
                }
                if (!b.IsTimeTightened) {
                    b = TightenEventTime(b, maxRadicalBits);
                    if (a.TimeInterval.Hi < b.TimeInterval.Lo) return ExactSignResult.Negative;
                    if (a.TimeInterval.Lo > b.TimeInterval.Hi) return ExactSignResult.Positive;
                }
            }

            if (a.Pi.Id == b.Pi.Id && a.Pj.Id == b.Pj.Id && a.Pk.Id == b.Pk.Id)
                return ExactSignResult.Zero;

            ExactDyadic na = Det3NExact(a.Pi, a.Pj, a.Pk);
            ExactDyadic nb = Det3NExact(b.Pi, b.Pj, b.Pk);
            ExactDyadic negNb = -nb;

            var terms = new RadicalTerm[6];
            terms[0] = b.Pi.ScaleL(na * Det2Exact(b.Pj, b.Pk));
            terms[1] = b.Pj.ScaleL(na * Det2Exact(b.Pk, b.Pi));
            terms[2] = b.Pk.ScaleL(na * Det2Exact(b.Pi, b.Pj));
            terms[3] = a.Pi.ScaleL(negNb * Det2Exact(a.Pj, a.Pk));
            terms[4] = a.Pj.ScaleL(negNb * Det2Exact(a.Pk, a.Pi));
            terms[5] = a.Pk.ScaleL(negNb * Det2Exact(a.Pi, a.Pj));

            ExactSignResult numSign = RadicalSumSign(terms, 6, maxRadicalBits);
            if (numSign == ExactSignResult.Undecidable || numSign == ExactSignResult.Zero)
                return numSign;
            int prodM = a.SignM * b.SignM;
            int finalSign = (int)numSign * prodM;
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact comparison of two 3-plane event times (non-mutating overload).
        /// </summary>
        internal static ExactSignResult CompareEventTimes(EventTriple a, EventTriple b, int maxRadicalBits)
        {
            if (a.TimeInterval.Hi < b.TimeInterval.Lo) return ExactSignResult.Negative;
            if (a.TimeInterval.Lo > b.TimeInterval.Hi) return ExactSignResult.Positive;
            return CompareEventTimes(ref a, ref b, maxRadicalBits);
        }

        /// <summary>
        /// Exact sign of roof plane <paramref name="p"/> evaluated at the 3-plane event point <paramref name="e"/>:
        /// <c>Pi_p(x_e, y_e, t_e) = A_p x_e + B_p y_e + C_p - L_p t_e</c>.
        /// Uses identity <c>M_e * Pi_p(e) = N_pjk L_i + N_ipk L_j + N_ijp L_k - N_ijk L_p</c>.
        /// </summary>
        internal static ExactSignResult EvaluatePlaneAtEvent(RoofPlane p, in EventTriple e, int maxRadicalBits)
        {
            if (p.Id == e.Pi.Id || p.Id == e.Pj.Id || p.Id == e.Pk.Id)
                return ExactSignResult.Zero;

            ComputeEventXY(e, out ExactInterval ex, out ExactInterval ey);
            ExactInterval val = !p.IsVertical
                ? (p.iA * (ex - ExactInterval.Of(p.U.x)) + p.iB * (ey - ExactInterval.Of(p.U.y)) - p.iL * e.TimeInterval)
                : (p.iA * ex + p.iB * ey + p.iC - p.iL * e.TimeInterval);
            int ivSign = val.Sign();
            if (ivSign != 2)
                return ivSign > 0 ? ExactSignResult.Positive : ivSign < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            var terms = new RadicalTerm[4];
            terms[0] = e.Pi.ScaleL(Det3NExact(p, e.Pj, e.Pk));
            terms[1] = e.Pj.ScaleL(Det3NExact(e.Pi, p, e.Pk));
            terms[2] = e.Pk.ScaleL(Det3NExact(e.Pi, e.Pj, p));
            terms[3] = p.ScaleL(-Det3NExact(e.Pi, e.Pj, e.Pk));

            ExactSignResult numSign = RadicalSumSign(terms, 4, maxRadicalBits);
            if (numSign == ExactSignResult.Undecidable || numSign == ExactSignResult.Zero)
                return numSign;
            int finalSign = (int)numSign * e.SignM;
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact spatial equality test between two events <paramref name="a"/> and <paramref name="b"/>
        /// that are already known to have equal time (<c>a.t == b.t</c>).
        /// Returns Positive if identical point, Negative if distinct points, Undecidable if precision cap hit.
        /// </summary>
        internal static ExactSignResult SameEventPointAtEqualTime(in EventTriple a, in EventTriple b, int maxRadicalBits)
        {
            ComputeEventXY(a, out ExactInterval ax, out ExactInterval ay);
            ComputeEventXY(b, out ExactInterval bx, out ExactInterval by);
            if (ax.Hi < bx.Lo || bx.Hi < ax.Lo ||
                ay.Hi < by.Lo || by.Hi < ay.Lo)
                return ExactSignResult.Negative;

            EventTriple aXY = a.HasXY ? a : WithEventXY(a, ax, ay);
            ExactSignResult s0 = EvaluatePlaneAtEvent(b.Pi, aXY, maxRadicalBits);
            if (s0 == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
            if (s0 != ExactSignResult.Zero) return ExactSignResult.Negative;

            ExactSignResult s1 = EvaluatePlaneAtEvent(b.Pj, aXY, maxRadicalBits);
            if (s1 == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
            if (s1 != ExactSignResult.Zero) return ExactSignResult.Negative;

            ExactSignResult s2 = EvaluatePlaneAtEvent(b.Pk, aXY, maxRadicalBits);
            if (s2 == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
            if (s2 != ExactSignResult.Zero) return ExactSignResult.Negative;

            return ExactSignResult.Positive;
        }

        /// <summary>
        /// Exact comparison of projections of two event points along edge direction <c>d_k = (B_k, -A_k)</c>:
        /// returns sign((p_a - p_b) . d_k).
        /// </summary>
        internal static ExactSignResult CompareEventPointsAlongEdge(
            in EventTriple a, in EventTriple b, RoofPlane edgeK, int maxRadicalBits)
        {
            ComputeEventXY(a, out ExactInterval ax, out ExactInterval ay);
            ComputeEventXY(b, out ExactInterval bx, out ExactInterval by);
            ExactInterval dx = edgeK.iB;
            ExactInterval dy = -edgeK.iA;
            ExactInterval iv = (ax - bx) * dx + (ay - by) * dy;
            int sIv = iv.Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            var pa = new RadicalTerm[3];
            var ma = new RadicalTerm[3];
            var pb = new RadicalTerm[3];
            var mb = new RadicalTerm[3];

            BuildProjectedAndM(a, edgeK.ExactA, edgeK.ExactB, pa, ma);
            BuildProjectedAndM(b, edgeK.ExactA, edgeK.ExactB, pb, mb);

            var prod = new RadicalTerm[18];
            int idx = 0;
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    prod[idx++] = MultiplyTerms(pa[i], mb[j]);
                    prod[idx++] = MultiplyTermsNeg(pb[i], ma[j]);
                }
            }

            ExactSignResult numSign = RadicalSumSign(prod, 18, maxRadicalBits);
            if (numSign == ExactSignResult.Undecidable || numSign == ExactSignResult.Zero)
                return numSign;
            int finalSign = (int)numSign * (a.SignM * b.SignM);
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        static void BuildProjectedAndM(
            in EventTriple e, ExactDyadic ak, ExactDyadic bk,
            RadicalTerm[] pTerms, RadicalTerm[] mTerms)
        {
            RoofPlane p0 = e.Pi, p1 = e.Pj, p2 = e.Pk;
            ExactDyadic x0 = p1.ExactB * p2.ExactC - p2.ExactB * p1.ExactC;
            ExactDyadic x1 = p2.ExactB * p0.ExactC - p0.ExactB * p2.ExactC;
            ExactDyadic x2 = p0.ExactB * p1.ExactC - p1.ExactB * p0.ExactC;
            ExactDyadic y0 = p1.ExactC * p2.ExactA - p2.ExactC * p1.ExactA;
            ExactDyadic y1 = p2.ExactC * p0.ExactA - p0.ExactC * p2.ExactA;
            ExactDyadic y2 = p0.ExactC * p1.ExactA - p1.ExactC * p0.ExactA;

            pTerms[0] = p0.ScaleL(x0 * bk - y0 * ak);
            pTerms[1] = p1.ScaleL(x1 * bk - y1 * ak);
            pTerms[2] = p2.ScaleL(x2 * bk - y2 * ak);

            mTerms[0] = p0.ScaleL(Det2Exact(p1, p2));
            mTerms[1] = p1.ScaleL(Det2Exact(p2, p0));
            mTerms[2] = p2.ScaleL(Det2Exact(p0, p1));
        }

        static RadicalTerm MultiplyTerms(in RadicalTerm a, in RadicalTerm b)
        {
            if (a.IsZero || b.IsZero) return RadicalTerm.Zero;
            return new RadicalTerm(a.Coeff * b.Coeff, a.Radicand * b.Radicand);
        }

        static RadicalTerm MultiplyTermsNeg(in RadicalTerm a, in RadicalTerm b)
        {
            if (a.IsZero || b.IsZero) return RadicalTerm.Zero;
            return new RadicalTerm(-(a.Coeff * b.Coeff), a.Radicand * b.Radicand);
        }

        /// <summary>
        /// Exact comparison of the positions along ray <c>+d_out = (B_out, -A_out)</c> of two wavefront endpoints
        /// <c>u(t*) = Pi_p cap Pi_in</c> and <c>w(t*) = Pi_out cap Pi_q</c> at an antiparallel event time <paramref name="tEvent"/>
        /// (where <c>Pi_in</c> and <c>Pi_out</c> are antiparallel and coincident at <c>t*</c>).
        /// Returns sign((u(t*) - w(t*)) . d_out):
        ///   &lt; 0 means u is closer to p* than w (in-edge is shorter),
        ///   &gt; 0 means w is closer to p* than u (out-edge is shorter),
        ///   == 0 means u(t*) == w(t*) (equal length / 2-edge loop collapse).
        /// </summary>
        internal static ExactSignResult CompareAntiparallelEndpointsAtEventTime(
            RoofPlane pLeftOfIn, RoofPlane eIn,
            RoofPlane eOut, RoofPlane pRightOfOut,
            in EventTriple tEvent,
            int maxRadicalBits)
        {
            ExactInterval ivU = VertexProjectionAtTimeInterval(pLeftOfIn, eIn, tEvent.TimeInterval, eOut.iA, eOut.iB, out int dU);
            ExactInterval ivW = VertexProjectionAtTimeInterval(eOut, pRightOfOut, tEvent.TimeInterval, eOut.iA, eOut.iB, out int dW);
            if (dU == 0 || dW == 0) return ExactSignResult.Undecidable;

            ExactInterval diffIv = ivU - ivW;
            int sIv = diffIv.Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            ExactDyadic dUEx = Det2Exact(pLeftOfIn, eIn);
            ExactDyadic dWEx = Det2Exact(eOut, pRightOfOut);
            if (dUEx.Sign == 0 || dWEx.Sign == 0) return ExactSignResult.Undecidable;

            ExactDyadic ak = eOut.ExactA;
            ExactDyadic bk = eOut.ExactB;
            ExactDyadic nStar = Det3NExact(tEvent.Pi, tEvent.Pj, tEvent.Pk);
            ExactDyadic m0 = Det2Exact(tEvent.Pj, tEvent.Pk);
            ExactDyadic m1 = Det2Exact(tEvent.Pk, tEvent.Pi);
            ExactDyadic m2 = Det2Exact(tEvent.Pi, tEvent.Pj);

            ExactDyadic u_cP = pLeftOfIn.ExactB * bk + pLeftOfIn.ExactA * ak;
            ExactDyadic u_cQ = eIn.ExactB * bk + eIn.ExactA * ak;
            ExactDyadic w_cP = eOut.ExactB * bk + eOut.ExactA * ak;
            ExactDyadic w_cQ = pRightOfOut.ExactB * bk + pRightOfOut.ExactA * ak;

            ExactDyadic uMcoeff = eIn.ExactC * u_cP - pLeftOfIn.ExactC * u_cQ;
            ExactDyadic wMcoeff = pRightOfOut.ExactC * w_cP - eOut.ExactC * w_cQ;
            ExactDyadic totalMcoeff = dWEx * uMcoeff - dUEx * wMcoeff;

            var terms = new RadicalTerm[7];
            terms[0] = pLeftOfIn.ScaleL(dWEx * nStar * u_cQ);
            terms[1] = eIn.ScaleL(-(dWEx * nStar * u_cP));
            terms[2] = eOut.ScaleL(-(dUEx * nStar * w_cQ));
            terms[3] = pRightOfOut.ScaleL(dUEx * nStar * w_cP);
            terms[4] = tEvent.Pi.ScaleL(totalMcoeff * m0);
            terms[5] = tEvent.Pj.ScaleL(totalMcoeff * m1);
            terms[6] = tEvent.Pk.ScaleL(totalMcoeff * m2);

            ExactSignResult numSign = RadicalSumSign(terms, 7, maxRadicalBits);
            if (numSign == ExactSignResult.Undecidable || numSign == ExactSignResult.Zero)
                return numSign;
            int denomSign = dUEx.Sign * dWEx.Sign * tEvent.SignM;
            int finalSign = (int)numSign * denomSign;
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        static ExactInterval VertexProjectionAtTimeInterval(
            RoofPlane p, RoofPlane q, ExactInterval tIv, ExactInterval ak, ExactInterval bk, out int detSign)
        {
            ExactInterval det = Det2Interval(p, q);
            detSign = det.Sign();
            if (detSign == 2) detSign = Det2Exact(p, q).Sign;
            if (detSign == 0) return new ExactInterval(double.NegativeInfinity, double.PositiveInfinity);

            ExactInterval rhsP = p.iL * tIv - p.iC;
            ExactInterval rhsQ = q.iL * tIv - q.iC;
            ExactInterval x = (rhsP * q.iB - rhsQ * p.iB) / det;
            ExactInterval y = (p.iA * rhsQ - q.iA * rhsP) / det;
            return x * bk - y * ak;
        }

        /// <summary>
        /// Computes correctly-rounded world coordinates (x, y) and time t of a 3-plane event triple.
        /// </summary>
        internal static bool TryRoundEventPosition(
            in EventTriple e,
            in NormalizedFrame frame,
            int maxRadicalBits,
            out Vector2d worldPos,
            out double worldTime)
        {
            worldPos = Vector2d.Zero;
            worldTime = double.NaN;

            RoofPlane p0 = e.Pi, p1 = e.Pj, p2 = e.Pk;

            ExactDyadic d12 = Det2Exact(p1, p2);
            ExactDyadic d20 = Det2Exact(p2, p0);
            ExactDyadic d01 = Det2Exact(p0, p1);
            var mTerms = new RadicalTerm[3];
            mTerms[0] = p0.ScaleL(d12);
            mTerms[1] = p1.ScaleL(d20);
            mTerms[2] = p2.ScaleL(d01);

            var nTerms = new RadicalTerm[1];
            nTerms[0] = new RadicalTerm(p0.ExactC * d12 + p1.ExactC * d20 + p2.ExactC * d01, BigInteger.One);
            if (!TryRoundRadicalRatioToDouble(nTerms, 1, mTerms, 3, 0.0, frame.Exp1, frame.Exp0, maxRadicalBits, out worldTime))
                return false;

            var xTerms = new RadicalTerm[3];
            xTerms[0] = p0.ScaleL(p1.ExactB * p2.ExactC - p2.ExactB * p1.ExactC);
            xTerms[1] = p1.ScaleL(p2.ExactB * p0.ExactC - p0.ExactB * p2.ExactC);
            xTerms[2] = p2.ScaleL(p0.ExactB * p1.ExactC - p1.ExactB * p0.ExactC);
            if (!TryRoundRadicalRatioToDouble(xTerms, 3, mTerms, 3, frame.OriginX, frame.Exp1, frame.Exp0, maxRadicalBits, out double wx))
                return false;

            var yTerms = new RadicalTerm[3];
            yTerms[0] = p0.ScaleL(p1.ExactC * p2.ExactA - p2.ExactC * p1.ExactA);
            yTerms[1] = p1.ScaleL(p2.ExactC * p0.ExactA - p0.ExactC * p2.ExactA);
            yTerms[2] = p2.ScaleL(p0.ExactC * p1.ExactA - p1.ExactC * p0.ExactA);
            if (!TryRoundRadicalRatioToDouble(yTerms, 3, mTerms, 3, frame.OriginY, frame.Exp1, frame.Exp0, maxRadicalBits, out double wy))
                return false;

            worldPos = new Vector2d(wx, wy);
            return true;
        }

        /// <summary>
        /// Computes correctly-rounded world coordinates of wavefront vertex (p, q) evaluated at an exact double time
        /// <paramref name="tNorm"/> (used for bevel truncation at MaxTime).
        /// </summary>
        internal static bool TryRoundVertexAtTime(
            RoofPlane p, RoofPlane q,
            double tNorm,
            in NormalizedFrame frame,
            int maxRadicalBits,
            out Vector2d worldPos)
        {
            worldPos = Vector2d.Zero;
            ExactDyadic det = Det2Exact(p, q);
            if (det.Sign == 0) return false;

            ExactDyadic td = ExactDyadic.Of(tNorm);
            var xTerms = new RadicalTerm[3];
            xTerms[0] = p.ScaleL(td * q.ExactB);
            xTerms[1] = q.ScaleL(-(td * p.ExactB));
            xTerms[2] = new RadicalTerm(q.ExactC * p.ExactB - p.ExactC * q.ExactB, BigInteger.One);

            var yTerms = new RadicalTerm[3];
            yTerms[0] = q.ScaleL(td * p.ExactA);
            yTerms[1] = p.ScaleL(-(td * q.ExactA));
            yTerms[2] = new RadicalTerm(p.ExactC * q.ExactA - q.ExactC * p.ExactA, BigInteger.One);

            var denTerms = new RadicalTerm[1];
            denTerms[0] = new RadicalTerm(det, BigInteger.One);

            if (!TryRoundRadicalRatioToDouble(xTerms, 3, denTerms, 1, frame.OriginX, frame.Exp1, frame.Exp0, maxRadicalBits, out double wx))
                return false;
            if (!TryRoundRadicalRatioToDouble(yTerms, 3, denTerms, 1, frame.OriginY, frame.Exp1, frame.Exp0, maxRadicalBits, out double wy))
                return false;

            worldPos = new Vector2d(wx, wy);
            return true;
        }

        /// <summary>
        /// Attempts to construct an exact vertical bisector <see cref="RoofPlane"/> (<c>L = 0</c>) through event
        /// <paramref name="ev"/> perpendicular to <paramref name="edgePlane"/>. Succeeds whenever the projection
        /// <c>(B_e x_e - A_e y_e)</c> simplifies to an exact rational <c>P / Q</c> within the coefficient bit cap
        /// (covering all rational points, non-dyadic fractions, tilted walls, and symmetric irrational-slope notches
        /// where radicals cancel along the wall direction).
        /// </summary>
        internal static bool TryCreateExactRationalVerticalPlane(
            int planeId,
            in EventTriple ev,
            RoofPlane edgePlane,
            int maxRadicalBits,
            out RoofPlane verticalPlane)
        {
            verticalPlane = null;
            RoofPlane p0 = ev.Pi, p1 = ev.Pj, p2 = ev.Pk;

            ExactDyadic d12 = Det2Exact(p1, p2);
            ExactDyadic d20 = Det2Exact(p2, p0);
            ExactDyadic d01 = Det2Exact(p0, p1);
            var mTerms = new RadicalTerm[3];
            mTerms[0] = p0.ScaleL(d12);
            mTerms[1] = p1.ScaleL(d20);
            mTerms[2] = p2.ScaleL(d01);

            ExactDyadic x0 = p1.ExactB * p2.ExactC - p2.ExactB * p1.ExactC;
            ExactDyadic x1 = p2.ExactB * p0.ExactC - p0.ExactB * p2.ExactC;
            ExactDyadic x2 = p0.ExactB * p1.ExactC - p1.ExactB * p0.ExactC;
            ExactDyadic y0 = p1.ExactC * p2.ExactA - p2.ExactC * p1.ExactA;
            ExactDyadic y1 = p2.ExactC * p0.ExactA - p0.ExactC * p2.ExactA;
            ExactDyadic y2 = p0.ExactC * p1.ExactA - p1.ExactC * p0.ExactA;

            ExactDyadic eb = edgePlane.ExactB;
            ExactDyadic ea = edgePlane.ExactA;
            var projTerms = new RadicalTerm[3];
            projTerms[0] = p0.ScaleL(eb * x0 - ea * y0);
            projTerms[1] = p1.ScaleL(eb * x1 - ea * y1);
            projTerms[2] = p2.ScaleL(eb * x2 - ea * y2);

            ReduceRadicalClasses(projTerms, 3, out List<BigRat> numCoeffs, out List<BigInteger> numRads);
            ReduceRadicalClasses(mTerms, 3, out List<BigRat> denCoeffs, out List<BigInteger> denRads);
            if (denCoeffs.Count == 0) return false;

            BigInteger ratioNum, ratioDen;
            if (numCoeffs.Count == 0) {
                ratioNum = BigInteger.Zero;
                ratioDen = BigInteger.One;
            } else if (numCoeffs.Count == 1 && denCoeffs.Count == 1) {
                BigInteger qn = numRads[0], qd = denRads[0];
                if (qn == qd) {
                    ratioNum = numCoeffs[0].Num * denCoeffs[0].Den;
                    ratioDen = numCoeffs[0].Den * denCoeffs[0].Num;
                } else if (!qn.IsOne && !qd.IsOne) {
                    BigInteger prod = qn * qd;
                    BigInteger w = IntegerSqrt(prod);
                    if (w * w != prod) return false;
                    ratioNum = numCoeffs[0].Num * denCoeffs[0].Den * w;
                    ratioDen = numCoeffs[0].Den * denCoeffs[0].Num * qd;
                } else {
                    return false;
                }
            } else {
                return false;
            }

            if (ratioDen.Sign == 0) return false;
            if (ratioDen.Sign < 0) { ratioNum = -ratioNum; ratioDen = -ratioDen; }
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(ratioNum), ratioDen);
            if (g > BigInteger.One) { ratioNum /= g; ratioDen /= g; }

            // Vertical plane: (Q * B_e) x + (-Q * A_e) y - P = 0
            ExactDyadic vA = new ExactDyadic(ratioDen, 0) * eb;
            ExactDyadic vB = new ExactDyadic(-ratioDen, 0) * ea;
            ExactDyadic vC = new ExactDyadic(-ratioNum, 0);

            long bitCap = Math.Min(maxRadicalBits, 512);
            if (ExactPoint3.BitLength(BigInteger.Abs(vA.M)) > bitCap ||
                ExactPoint3.BitLength(BigInteger.Abs(vB.M)) > bitCap ||
                ExactPoint3.BitLength(BigInteger.Abs(vC.M)) > bitCap)
                return false;

            // Normalize by a common power of two so ExactInterval stays O(1) and bit-identical under 2^k scaling
            int maxBitExp = int.MinValue;
            if (!vA.M.IsZero) maxBitExp = Math.Max(maxBitExp, (int)ExactPoint3.BitLength(BigInteger.Abs(vA.M)) + vA.E);
            if (!vB.M.IsZero) maxBitExp = Math.Max(maxBitExp, (int)ExactPoint3.BitLength(BigInteger.Abs(vB.M)) + vB.E);
            if (!vC.M.IsZero) maxBitExp = Math.Max(maxBitExp, (int)ExactPoint3.BitLength(BigInteger.Abs(vC.M)) + vC.E);
            if (maxBitExp == int.MinValue) return false;

            vA = vA.M.IsZero ? ExactDyadic.Zero : new ExactDyadic(vA.M, vA.E - maxBitExp);
            vB = vB.M.IsZero ? ExactDyadic.Zero : new ExactDyadic(vB.M, vB.E - maxBitExp);
            vC = vC.M.IsZero ? ExactDyadic.Zero : new ExactDyadic(vC.M, vC.E - maxBitExp);

            var cand = new RoofPlane(planeId, vA, vB, vC);
            if (Det2Sign(cand, edgePlane) == 0 || DotDirSign(cand, edgePlane) != 0)
                return false;
            if (EvaluatePlaneAtEvent(cand, ev, maxRadicalBits) != ExactSignResult.Zero)
                return false;

            verticalPlane = cand;
            return true;
        }

        // =========================================================================
        // Exact CCW cyclic ray ordering around an event cluster (zero trigonometry)
        // =========================================================================

        /// <summary>
        /// Compares two non-zero 2D direction vectors <paramref name="planeA"/> and <paramref name="planeB"/>
        /// in exact counter-clockwise cyclic order starting from the positive x-axis [0, 2*pi).
        /// Uses only exact half-plane classification and exact 2D cross product (zero Atan2 / libm).
        /// Returns -1 if a precedes b, +1 if a follows b, 0 if a and b have the exact same ray direction.
        /// </summary>
        internal static int CompareRayDirectionCCW(RoofPlane planeA, bool reverseA, RoofPlane planeB, bool reverseB)
        {
            int halfA = RayHalfPlane(planeA, reverseA);
            int halfB = RayHalfPlane(planeB, reverseB);
            if (halfA != halfB) return halfA < halfB ? -1 : 1;

            int dSign = Det2Sign(planeA, planeB);
            int flip = (reverseA == reverseB) ? 1 : -1;
            int crossSign = dSign * flip;
            if (crossSign > 0) return -1;
            if (crossSign < 0) return 1;
            return 0;
        }

        static int RayHalfPlane(RoofPlane p, bool reverse)
        {
            int s = reverse ? -1 : 1;
            int sA = p.iA.Sign();
            if (sA == 2) sA = p.ExactA.Sign;
            int rySign = -s * sA;
            if (rySign > 0) return 0;
            if (rySign < 0) return 1;

            int sB = p.iB.Sign();
            if (sB == 2) sB = p.ExactB.Sign;
            int rxSign = s * sB;
            return rxSign > 0 ? 0 : 1;
        }

        // =========================================================================
        // Exact deferred collinear merge ray-hit predicates & rounding (#3451)
        // =========================================================================

        internal enum ExactNodeKind : byte
        {
            Input = 0,
            Event = 1,
            Truncation = 2
        }

        /// <summary>
        /// Exact algebraic provenance of a pre-compaction straight-skeleton node in normalized space.
        /// Materialized lazily only when a coplanar collinear union requires post-propagation chord splitting (#3451).
        /// </summary>
        internal readonly struct ExactNodeRef
        {
            public readonly ExactNodeKind Kind;
            public readonly Vector2d InputNormPos;
            public readonly EventTriple Event;
            public readonly RoofPlane TruncPlaneA;
            public readonly RoofPlane TruncPlaneB;
            public readonly double TruncTimeNorm;

            ExactNodeRef(ExactNodeKind kind, Vector2d inputNormPos, in EventTriple ev, RoofPlane pA, RoofPlane pB, double tNorm)
            {
                Kind = kind;
                InputNormPos = inputNormPos;
                Event = ev;
                TruncPlaneA = pA;
                TruncPlaneB = pB;
                TruncTimeNorm = tNorm;
            }

            public static ExactNodeRef FromInput(Vector2d normPos)
                => new ExactNodeRef(ExactNodeKind.Input, normPos, default(EventTriple), null, null, 0.0);

            public static ExactNodeRef FromEvent(in EventTriple ev)
                => new ExactNodeRef(ExactNodeKind.Event, Vector2d.Zero, ev, null, null, 0.0);

            public static ExactNodeRef FromTruncation(RoofPlane pA, RoofPlane pB, double tNorm)
                => new ExactNodeRef(ExactNodeKind.Truncation, Vector2d.Zero, default(EventTriple), pA, pB, tNorm);
        }

        /// <summary>
        /// Exact representation of the intersection of a vertical bisector ray <c>B_e x - A_e y = sigma(cutEvent)</c>
        /// with a boundary arc of a coplanar union face (either a bisector/ridge arc with <see cref="OtherPlane"/>
        /// or a bevel truncation edge at <see cref="TruncTimeNorm"/>). Zero nested square roots.
        /// </summary>
        internal readonly struct CutHitExact
        {
            public readonly bool IsTruncation;
            public readonly EventTriple CutEvent;
            public readonly RoofPlane EdgePlane;
            public readonly RoofPlane OtherPlane;
            public readonly double TruncTimeNorm;
            public readonly ExactInterval TimeInterval;
            public readonly int SignK; // sign of K_ek = dot_ek * L_e - L_e^2 * L_k (non-zero; +1 for truncation)

            public CutHitExact(
                bool isTruncation,
                in EventTriple cutEvent,
                RoofPlane edgePlane,
                RoofPlane otherPlane,
                double truncTimeNorm,
                ExactInterval timeInterval,
                int signK)
            {
                IsTruncation = isTruncation;
                CutEvent = cutEvent;
                EdgePlane = edgePlane;
                OtherPlane = otherPlane;
                TruncTimeNorm = truncTimeNorm;
                TimeInterval = timeInterval;
                SignK = signK;
            }
        }

        /// <summary>
        /// Exact comparison of <c>sigma(node)</c> against <c>sigma(cutEvent)</c> along <paramref name="edgePlane"/>
        /// where <c>sigma(x, y) = B_e x - A_e y</c>.
        /// Returns Negative if <c>sigma(node) &lt; sigma(cutEvent)</c>, Positive if greater, Zero if equal.
        /// </summary>
        internal static ExactSignResult CompareExactNodeAlongEdge(
            in ExactNodeRef node,
            in EventTriple cutEvent,
            RoofPlane edgePlane,
            int maxRadicalBits)
        {
            if (node.Kind == ExactNodeKind.Event)
                return CompareEventPointsAlongEdge(node.Event, cutEvent, edgePlane, maxRadicalBits);

            ComputeEventXY(cutEvent, out ExactInterval cutX, out ExactInterval cutY);
            ExactInterval cutProjIv = cutX * edgePlane.iB - cutY * edgePlane.iA;

            if (node.Kind == ExactNodeKind.Input) {
                ExactInterval nodeProjIv = ExactInterval.Of(node.InputNormPos.x) * edgePlane.iB - ExactInterval.Of(node.InputNormPos.y) * edgePlane.iA;
                int sIv = (nodeProjIv - cutProjIv).Sign();
                if (sIv != 2)
                    return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

                ExactDyadic ae = edgePlane.ExactA, be = edgePlane.ExactB;
                ExactDyadic sigmaNode = be * ExactDyadic.Of(node.InputNormPos.x) - ae * ExactDyadic.Of(node.InputNormPos.y);
                var pTerms = new RadicalTerm[3];
                var mTerms = new RadicalTerm[3];
                BuildProjectedAndM(cutEvent, ae, be, pTerms, mTerms);
                var diff = new RadicalTerm[6];
                for (int i = 0; i < 3; ++i) {
                    diff[i] = mTerms[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(sigmaNode * mTerms[i].Coeff, mTerms[i].Radicand, mTerms[i].SourcePlane);
                    diff[3 + i] = pTerms[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(-pTerms[i].Coeff, pTerms[i].Radicand, pTerms[i].SourcePlane);
                }
                ExactSignResult ns = RadicalSumSign(diff, 6, maxRadicalBits);
                if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
                return ((int)ns * cutEvent.SignM) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            // node.Kind == ExactNodeKind.Truncation
            ExactInterval truncProjIv = VertexProjectionAtTimeInterval(
                node.TruncPlaneA, node.TruncPlaneB, ExactInterval.Of(node.TruncTimeNorm),
                edgePlane.iA, edgePlane.iB, out int dSignIv);
            if (dSignIv == 0) return ExactSignResult.Undecidable;
            int sTrIv = (truncProjIv - cutProjIv).Sign();
            if (sTrIv != 2)
                return sTrIv > 0 ? ExactSignResult.Positive : sTrIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            ExactDyadic dAB = Det2Exact(node.TruncPlaneA, node.TruncPlaneB);
            if (dAB.Sign == 0) return ExactSignResult.Undecidable;
            BuildTruncationProjected(node.TruncPlaneA, node.TruncPlaneB, node.TruncTimeNorm, edgePlane.ExactA, edgePlane.ExactB, out RadicalTerm[] trProj);
            var cP = new RadicalTerm[3];
            var cM = new RadicalTerm[3];
            BuildProjectedAndM(cutEvent, edgePlane.ExactA, edgePlane.ExactB, cP, cM);

            // sigma(trunc) - sigma(cut) = (trProj * cM - dAB * cP) / (dAB * cM)
            var terms = new RadicalTerm[12];
            int idx = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    terms[idx++] = MultiplyTerms(trProj[i], cM[j]);
            for (int j = 0; j < 3; ++j)
                terms[idx++] = cP[j].IsZero ? RadicalTerm.Zero : new RadicalTerm(-(dAB * cP[j].Coeff), cP[j].Radicand, cP[j].SourcePlane);

            ExactSignResult tSign = RadicalSumSign(terms, 12, maxRadicalBits);
            if (tSign == ExactSignResult.Undecidable || tSign == ExactSignResult.Zero) return tSign;
            int finalSign = (int)tSign * (dAB.Sign * cutEvent.SignM);
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact comparison of <c>sigma(a)</c> against <c>sigma(b)</c> along <paramref name="edgePlane"/>
        /// for two arbitrary <see cref="ExactNodeRef"/> endpoints (used to determine orientation along horizontal ridges/truncation arcs).
        /// </summary>
        internal static ExactSignResult CompareExactNodesAlongEdge(
            in ExactNodeRef a,
            in ExactNodeRef b,
            RoofPlane edgePlane,
            int maxRadicalBits)
        {
            if (b.Kind == ExactNodeKind.Event)
                return CompareExactNodeAlongEdge(a, b.Event, edgePlane, maxRadicalBits);
            if (a.Kind == ExactNodeKind.Event) {
                ExactSignResult r = CompareExactNodeAlongEdge(b, a.Event, edgePlane, maxRadicalBits);
                return r == ExactSignResult.Positive ? ExactSignResult.Negative : r == ExactSignResult.Negative ? ExactSignResult.Positive : r;
            }

            ExactDyadic ae = edgePlane.ExactA, be = edgePlane.ExactB;
            if (a.Kind == ExactNodeKind.Input && b.Kind == ExactNodeKind.Input) {
                ExactDyadic sa = be * ExactDyadic.Of(a.InputNormPos.x) - ae * ExactDyadic.Of(a.InputNormPos.y);
                ExactDyadic sb = be * ExactDyadic.Of(b.InputNormPos.x) - ae * ExactDyadic.Of(b.InputNormPos.y);
                int s = (sa - sb).Sign;
                return s > 0 ? ExactSignResult.Positive : s < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }

            ExactInterval ivA = a.Kind == ExactNodeKind.Input
                ? ExactInterval.Of(a.InputNormPos.x) * edgePlane.iB - ExactInterval.Of(a.InputNormPos.y) * edgePlane.iA
                : VertexProjectionAtTimeInterval(a.TruncPlaneA, a.TruncPlaneB, ExactInterval.Of(a.TruncTimeNorm), edgePlane.iA, edgePlane.iB, out _);
            ExactInterval ivB = b.Kind == ExactNodeKind.Input
                ? ExactInterval.Of(b.InputNormPos.x) * edgePlane.iB - ExactInterval.Of(b.InputNormPos.y) * edgePlane.iA
                : VertexProjectionAtTimeInterval(b.TruncPlaneA, b.TruncPlaneB, ExactInterval.Of(b.TruncTimeNorm), edgePlane.iA, edgePlane.iB, out _);
            int sIv = (ivA - ivB).Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            ExactDyadic denA = a.Kind == ExactNodeKind.Input ? new ExactDyadic(BigInteger.One, 0) : Det2Exact(a.TruncPlaneA, a.TruncPlaneB);
            ExactDyadic denB = b.Kind == ExactNodeKind.Input ? new ExactDyadic(BigInteger.One, 0) : Det2Exact(b.TruncPlaneA, b.TruncPlaneB);
            if (denA.Sign == 0 || denB.Sign == 0) return ExactSignResult.Undecidable;

            RadicalTerm[] numA;
            if (a.Kind == ExactNodeKind.Input)
                numA = new[] { new RadicalTerm(be * ExactDyadic.Of(a.InputNormPos.x) - ae * ExactDyadic.Of(a.InputNormPos.y), BigInteger.One), RadicalTerm.Zero, RadicalTerm.Zero };
            else
                BuildTruncationProjected(a.TruncPlaneA, a.TruncPlaneB, a.TruncTimeNorm, ae, be, out numA);

            RadicalTerm[] numB;
            if (b.Kind == ExactNodeKind.Input)
                numB = new[] { new RadicalTerm(be * ExactDyadic.Of(b.InputNormPos.x) - ae * ExactDyadic.Of(b.InputNormPos.y), BigInteger.One), RadicalTerm.Zero, RadicalTerm.Zero };
            else
                BuildTruncationProjected(b.TruncPlaneA, b.TruncPlaneB, b.TruncTimeNorm, ae, be, out numB);

            var terms = new RadicalTerm[6];
            for (int i = 0; i < 3; ++i) {
                terms[i] = numA[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(denB * numA[i].Coeff, numA[i].Radicand, numA[i].SourcePlane);
                terms[3 + i] = numB[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(-(denA * numB[i].Coeff), numB[i].Radicand, numB[i].SourcePlane);
            }
            ExactSignResult ns = RadicalSumSign(terms, 6, maxRadicalBits);
            if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
            return ((int)ns * (denA.Sign * denB.Sign)) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        static void BuildTruncationProjected(
            RoofPlane pA, RoofPlane pB, double tNorm,
            ExactDyadic ae, ExactDyadic be,
            out RadicalTerm[] projTerms)
        {
            ExactDyadic td = ExactDyadic.Of(tNorm);
            ExactDyadic cA = td * (be * pB.ExactB + ae * pB.ExactA);
            ExactDyadic cB = -(td * (be * pA.ExactB + ae * pA.ExactA));
            ExactDyadic cConst = be * (pB.ExactC * pA.ExactB - pA.ExactC * pB.ExactB)
                               - ae * (pA.ExactC * pB.ExactA - pB.ExactC * pA.ExactA);
            projTerms = new RadicalTerm[3];
            projTerms[0] = pA.ScaleL(cA);
            projTerms[1] = pB.ScaleL(cB);
            projTerms[2] = new RadicalTerm(cConst, BigInteger.One);
        }

        /// <summary>
        /// Exact comparison of node time <c>t(node)</c> against <c>t(ev)</c>.
        /// </summary>
        internal static ExactSignResult CompareExactNodeTimeToEvent(
            in ExactNodeRef node,
            in EventTriple ev,
            int maxRadicalBits)
        {
            if (node.Kind == ExactNodeKind.Event)
                return CompareEventTimes(node.Event, ev, maxRadicalBits);
            double tNode = node.Kind == ExactNodeKind.Input ? 0.0 : node.TruncTimeNorm;
            ExactSignResult evVsNode = CompareEventTimeToDouble(ev, tNode, maxRadicalBits);
            if (evVsNode == ExactSignResult.Positive) return ExactSignResult.Negative;
            if (evVsNode == ExactSignResult.Negative) return ExactSignResult.Positive;
            return evVsNode;
        }

        /// <summary>
        /// Computes the exact intersection <see cref="CutHitExact"/> of the vertical ray <c>sigma = sigma(cutEvent)</c>
        /// with a boundary arc of <paramref name="edgePlane"/> (either a truncation edge at <paramref name="truncTimeNorm"/>
        /// or a bisector/ridge/vertical arc shared with <paramref name="otherPlane"/>), and certifies strictly that
        /// <c>t_hit &gt; t(cutEvent)</c>.
        /// </summary>
        internal static bool TryCreateCutHitOnArc(
            in EventTriple cutEvent,
            RoofPlane edgePlane,
            RoofPlane otherPlane,
            bool isTruncation,
            double truncTimeNorm,
            int maxRadicalBits,
            out CutHitExact hit,
            out bool undecidable)
        {
            hit = default(CutHitExact);
            undecidable = false;

            if (isTruncation) {
                ExactSignResult cmpCut = CompareEventTimeToDouble(cutEvent, truncTimeNorm, maxRadicalBits);
                if (cmpCut == ExactSignResult.Undecidable) { undecidable = true; return false; }
                if (cmpCut != ExactSignResult.Negative) return false;
                hit = new CutHitExact(true, cutEvent, edgePlane, null, truncTimeNorm, ExactInterval.Of(truncTimeNorm), 1);
                return true;
            }

            if (otherPlane == null) return false;

            ExactDyadic ae = edgePlane.ExactA, be = edgePlane.ExactB, ce = edgePlane.ExactC;
            ExactDyadic ak = otherPlane.ExactA, bk = otherPlane.ExactB, ck = otherPlane.ExactC;
            ExactDyadic l2e = ae * ae + be * be;
            ExactDyadic dotEK = ae * ak + be * bk;
            ExactDyadic detEK = ae * bk - be * ak;

            // K_ek = dot_ek * L_e - L_e^2 * L_k
            var kTerms = new RadicalTerm[2];
            kTerms[0] = edgePlane.ScaleL(dotEK);
            kTerms[1] = otherPlane.ScaleL(-l2e);
            ExactSignResult signK = RadicalSumSign(kTerms, 2, maxRadicalBits);
            if (signK == ExactSignResult.Undecidable) { undecidable = true; return false; }
            if (signK == ExactSignResult.Zero) return false;

            ComputeEventXY(cutEvent, out ExactInterval cutX, out ExactInterval cutY);
            ExactInterval iDot = edgePlane.iA * otherPlane.iA + edgePlane.iB * otherPlane.iB;
            ExactInterval iL2 = ExactInterval.Square(edgePlane.iA) + ExactInterval.Square(edgePlane.iB);
            ExactInterval iDet = edgePlane.iA * otherPlane.iB - edgePlane.iB * otherPlane.iA;
            ExactInterval iK = iDot * edgePlane.iL - iL2 * otherPlane.iL;
            ExactInterval iSigma = cutX * edgePlane.iB - cutY * edgePlane.iA;
            ExactInterval tIv = (iDot * edgePlane.iC - iL2 * otherPlane.iC + iDet * iSigma) / iK;

            // Certify strictly t_hit > t(cutEvent) via 5-term exact test:
            //   t_hit - t(cutEvent) = (N_t - N_star * K_ek) / (K_ek * M_star)
            int sIv = (tIv - cutEvent.TimeInterval).Sign();
            if (sIv == -1 || sIv == 0) return false;
            if (sIv != 1) {
                var ntTerms = new RadicalTerm[3];
                BuildCutHitNt(cutEvent, edgePlane, otherPlane, dotEK, l2e, detEK, ntTerms);
                ExactDyadic nStar = Det3NExact(cutEvent.Pi, cutEvent.Pj, cutEvent.Pk);
                var diffTerms = new RadicalTerm[5];
                diffTerms[0] = ntTerms[0];
                diffTerms[1] = ntTerms[1];
                diffTerms[2] = ntTerms[2];
                diffTerms[3] = edgePlane.ScaleL(-(nStar * dotEK));
                diffTerms[4] = otherPlane.ScaleL(nStar * l2e);
                ExactSignResult ds = RadicalSumSign(diffTerms, 5, maxRadicalBits);
                if (ds == ExactSignResult.Undecidable) { undecidable = true; return false; }
                if (ds == ExactSignResult.Zero) return false;
                int finalSign = (int)ds * ((int)signK * cutEvent.SignM);
                if (finalSign <= 0) return false;
            }

            hit = new CutHitExact(false, cutEvent, edgePlane, otherPlane, 0.0, tIv, (int)signK);
            return true;
        }

        static void BuildCutHitNt(
            in EventTriple cutEvent,
            RoofPlane edgePlane,
            RoofPlane otherPlane,
            ExactDyadic dotEK, ExactDyadic l2e, ExactDyadic detEK,
            RadicalTerm[] ntTerms)
        {
            ExactDyadic cScale = dotEK * edgePlane.ExactC - l2e * otherPlane.ExactC;
            RoofPlane[] ps = { cutEvent.Pi, cutEvent.Pj, cutEvent.Pk };
            for (int i = 0; i < 3; ++i) {
                ExactDyadic dM = i == 0 ? Det2Exact(cutEvent.Pj, cutEvent.Pk)
                               : i == 1 ? Det2Exact(cutEvent.Pk, cutEvent.Pi)
                               : Det2Exact(cutEvent.Pi, cutEvent.Pj);
                ExactDyadic xC = i == 0 ? (cutEvent.Pj.ExactB * cutEvent.Pk.ExactC - cutEvent.Pk.ExactB * cutEvent.Pj.ExactC)
                               : i == 1 ? (cutEvent.Pk.ExactB * cutEvent.Pi.ExactC - cutEvent.Pi.ExactB * cutEvent.Pk.ExactC)
                               : (cutEvent.Pi.ExactB * cutEvent.Pj.ExactC - cutEvent.Pj.ExactB * cutEvent.Pi.ExactC);
                ExactDyadic yC = i == 0 ? (cutEvent.Pj.ExactC * cutEvent.Pk.ExactA - cutEvent.Pk.ExactC * cutEvent.Pj.ExactA)
                               : i == 1 ? (cutEvent.Pk.ExactC * cutEvent.Pi.ExactA - cutEvent.Pi.ExactC * cutEvent.Pk.ExactA)
                               : (cutEvent.Pi.ExactC * cutEvent.Pj.ExactA - cutEvent.Pj.ExactC * cutEvent.Pi.ExactA);
                ExactDyadic pCoeff = edgePlane.ExactB * xC - edgePlane.ExactA * yC;
                ntTerms[i] = ps[i].ScaleL(cScale * dM + detEK * pCoeff);
            }
        }

        static void BuildCutHitKAndDen(
            in CutHitExact hit,
            out RadicalTerm[] kTerms,
            out RadicalTerm[] ntTerms,
            out RadicalTerm[] mTerms)
        {
            RoofPlane e = hit.EdgePlane, k = hit.OtherPlane;
            ExactDyadic ae = e.ExactA, be = e.ExactB;
            ExactDyadic l2e = ae * ae + be * be;
            ExactDyadic dotEK = ae * k.ExactA + be * k.ExactB;
            ExactDyadic detEK = ae * k.ExactB - be * k.ExactA;
            kTerms = new RadicalTerm[2];
            kTerms[0] = e.ScaleL(dotEK);
            kTerms[1] = k.ScaleL(-l2e);
            ntTerms = new RadicalTerm[3];
            BuildCutHitNt(hit.CutEvent, e, k, dotEK, l2e, detEK, ntTerms);
            var pDummy = new RadicalTerm[3];
            mTerms = new RadicalTerm[3];
            BuildProjectedAndM(hit.CutEvent, ae, be, pDummy, mTerms);
        }

        /// <summary>
        /// Exact comparison of <c>t(hit)</c> against <c>t(node)</c>.
        /// </summary>
        internal static ExactSignResult CompareCutHitToNodeTime(
            in CutHitExact hit,
            in ExactNodeRef node,
            int maxRadicalBits)
        {
            if (hit.IsTruncation) {
                if (node.Kind == ExactNodeKind.Truncation) {
                    int c = hit.TruncTimeNorm.CompareTo(node.TruncTimeNorm);
                    return c > 0 ? ExactSignResult.Positive : c < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
                }
                if (node.Kind == ExactNodeKind.Input)
                    return hit.TruncTimeNorm > 0.0 ? ExactSignResult.Positive : ExactSignResult.Zero;
                ExactSignResult evVsT = CompareEventTimeToDouble(node.Event, hit.TruncTimeNorm, maxRadicalBits);
                return evVsT == ExactSignResult.Positive ? ExactSignResult.Negative : evVsT == ExactSignResult.Negative ? ExactSignResult.Positive : evVsT;
            }

            ExactInterval nodeTIv = node.Kind == ExactNodeKind.Input ? ExactInterval.Of(0.0)
                                  : node.Kind == ExactNodeKind.Truncation ? ExactInterval.Of(node.TruncTimeNorm)
                                  : node.Event.TimeInterval;
            int sIv = (hit.TimeInterval - nodeTIv).Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            BuildCutHitKAndDen(hit, out RadicalTerm[] kTerms, out RadicalTerm[] ntTerms, out RadicalTerm[] mTerms);
            int denSign = hit.SignK * hit.CutEvent.SignM;

            if (node.Kind == ExactNodeKind.Input || node.Kind == ExactNodeKind.Truncation) {
                double tVal = node.Kind == ExactNodeKind.Input ? 0.0 : node.TruncTimeNorm;
                ExactDyadic tDy = ExactDyadic.Of(tVal);
                var terms = new RadicalTerm[9];
                int idx = 0;
                for (int i = 0; i < 3; ++i) terms[idx++] = ntTerms[i];
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < 3; ++j) {
                        RadicalTerm prod = MultiplyTerms(kTerms[i], mTerms[j]);
                        terms[idx++] = prod.IsZero || tDy.Sign == 0
                            ? RadicalTerm.Zero
                            : new RadicalTerm(-(tDy * prod.Coeff), prod.Radicand);
                    }
                ExactSignResult ns = RadicalSumSign(terms, 9, maxRadicalBits);
                if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
                return ((int)ns * denSign) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            ExactDyadic nV = Det3NExact(node.Event.Pi, node.Event.Pj, node.Event.Pk);
            var mvTerms = new RadicalTerm[3];
            mvTerms[0] = node.Event.Pi.ScaleL(Det2Exact(node.Event.Pj, node.Event.Pk));
            mvTerms[1] = node.Event.Pj.ScaleL(Det2Exact(node.Event.Pk, node.Event.Pi));
            mvTerms[2] = node.Event.Pk.ScaleL(Det2Exact(node.Event.Pi, node.Event.Pj));

            var diff15 = new RadicalTerm[15];
            int kIdx = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    diff15[kIdx++] = MultiplyTerms(ntTerms[i], mvTerms[j]);
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 3; ++j) {
                    RadicalTerm prod = MultiplyTerms(kTerms[i], mTerms[j]);
                    diff15[kIdx++] = prod.IsZero || nV.Sign == 0
                        ? RadicalTerm.Zero
                        : new RadicalTerm(-(nV * prod.Coeff), prod.Radicand);
                }
            ExactSignResult evSign = RadicalSumSign(diff15, 15, maxRadicalBits);
            if (evSign == ExactSignResult.Undecidable || evSign == ExactSignResult.Zero) return evSign;
            return ((int)evSign * (denSign * node.Event.SignM)) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact comparison of <c>t(a)</c> against <c>t(b)</c> for two <see cref="CutHitExact"/> hits
        /// (handles both same-cutEvent 12-term fast path and distinct-cutEvent 36-term general path, plus truncation hits).
        /// </summary>
        internal static ExactSignResult CompareCutHitTimes(
            in CutHitExact a,
            in CutHitExact b,
            int maxRadicalBits)
        {
            if (a.IsTruncation && b.IsTruncation) {
                int c = a.TruncTimeNorm.CompareTo(b.TruncTimeNorm);
                return c > 0 ? ExactSignResult.Positive : c < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }
            if (b.IsTruncation)
                return CompareCutHitToNodeTime(a, ExactNodeRef.FromTruncation(null, null, b.TruncTimeNorm), maxRadicalBits);
            if (a.IsTruncation) {
                ExactSignResult r = CompareCutHitToNodeTime(b, ExactNodeRef.FromTruncation(null, null, a.TruncTimeNorm), maxRadicalBits);
                return r == ExactSignResult.Positive ? ExactSignResult.Negative : r == ExactSignResult.Negative ? ExactSignResult.Positive : r;
            }

            int sIv = (a.TimeInterval - b.TimeInterval).Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            BuildCutHitKAndDen(a, out RadicalTerm[] kA, out RadicalTerm[] ntA, out RadicalTerm[] mA);
            BuildCutHitKAndDen(b, out RadicalTerm[] kB, out RadicalTerm[] ntB, out RadicalTerm[] mB);

            bool sameCut = a.CutEvent.Pi.Id == b.CutEvent.Pi.Id &&
                           a.CutEvent.Pj.Id == b.CutEvent.Pj.Id &&
                           a.CutEvent.Pk.Id == b.CutEvent.Pk.Id;
            if (sameCut) {
                var terms12 = new RadicalTerm[12];
                int idx = 0;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 2; ++j) {
                        terms12[idx++] = MultiplyTerms(ntA[i], kB[j]);
                        terms12[idx++] = MultiplyTermsNeg(ntB[i], kA[j]);
                    }
                ExactSignResult ns = RadicalSumSign(terms12, 12, maxRadicalBits);
                if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
                int dSign = a.SignK * b.SignK * a.CutEvent.SignM;
                return ((int)ns * dSign) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            var denA = new RadicalTerm[6];
            var denB = new RadicalTerm[6];
            int di = 0;
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 3; ++j) {
                    denA[di] = MultiplyTerms(kA[i], mA[j]);
                    denB[di] = MultiplyTerms(kB[i], mB[j]);
                    di++;
                }

            var terms36 = new RadicalTerm[36];
            int ti = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 6; ++j) {
                    terms36[ti++] = MultiplyTerms(ntA[i], denB[j]);
                    terms36[ti++] = MultiplyTermsNeg(ntB[i], denA[j]);
                }
            ExactSignResult gSign = RadicalSumSign(terms36, 36, maxRadicalBits);
            if (gSign == ExactSignResult.Undecidable || gSign == ExactSignResult.Zero) return gSign;
            int gDenSign = (a.SignK * a.CutEvent.SignM) * (b.SignK * b.CutEvent.SignM);
            return ((int)gSign * gDenSign) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Rounds the exact world position <c>(x_q, y_q)</c> and time <c>t_q</c> of a <see cref="CutHitExact"/>
        /// in a single IEEE-754 rounding directly at the world exponent (100% <c>2^k</c> bit-identical).
        /// </summary>
        internal static bool TryRoundCutHitPosition(
            in CutHitExact hit,
            in NormalizedFrame frame,
            double maxTimeWorld,
            int maxRadicalBits,
            out Vector2d worldPos,
            out double worldTime)
        {
            worldPos = Vector2d.Zero;
            worldTime = double.NaN;

            RoofPlane e = hit.EdgePlane;
            ExactDyadic ae = e.ExactA, be = e.ExactB, ce = e.ExactC;
            ExactDyadic l2e = ae * ae + be * be;

            RoofPlane p0 = hit.CutEvent.Pi, p1 = hit.CutEvent.Pj, p2 = hit.CutEvent.Pk;
            RoofPlane[] ps = { p0, p1, p2 };
            ExactDyadic[] dM = { Det2Exact(p1, p2), Det2Exact(p2, p0), Det2Exact(p0, p1) };
            ExactDyadic[] xC = {
                p1.ExactB * p2.ExactC - p2.ExactB * p1.ExactC,
                p2.ExactB * p0.ExactC - p0.ExactB * p2.ExactC,
                p0.ExactB * p1.ExactC - p1.ExactB * p0.ExactC
            };
            ExactDyadic[] yC = {
                p1.ExactC * p2.ExactA - p2.ExactC * p1.ExactA,
                p2.ExactC * p0.ExactA - p0.ExactC * p2.ExactA,
                p0.ExactC * p1.ExactA - p1.ExactC * p0.ExactA
            };
            ExactDyadic[] pCoeff = {
                be * xC[0] - ae * yC[0],
                be * xC[1] - ae * yC[1],
                be * xC[2] - ae * yC[2]
            };

            if (hit.IsTruncation) {
                worldTime = maxTimeWorld;
                ExactDyadic tDy = ExactDyadic.Of(hit.TruncTimeNorm);
                var denTerms = new RadicalTerm[3];
                var xTerms = new RadicalTerm[6];
                var yTerms = new RadicalTerm[6];
                RadicalTerm eUnit = e.ScaleL(new ExactDyadic(BigInteger.One, 0));
                for (int i = 0; i < 3; ++i) {
                    denTerms[i] = ps[i].ScaleL(l2e * dM[i]);
                    xTerms[i] = MultiplyTerms(eUnit, ps[i].ScaleL(ae * tDy * dM[i]));
                    xTerms[3 + i] = ps[i].ScaleL(be * pCoeff[i] - ae * ce * dM[i]);
                    yTerms[i] = MultiplyTerms(eUnit, ps[i].ScaleL(be * tDy * dM[i]));
                    yTerms[3 + i] = ps[i].ScaleL(-(ae * pCoeff[i]) - be * ce * dM[i]);
                }
                if (!TryRoundRadicalRatioToDouble(xTerms, 6, denTerms, 3, frame.OriginX, frame.Exp1, frame.Exp0, maxRadicalBits, out double wx))
                    return false;
                if (!TryRoundRadicalRatioToDouble(yTerms, 6, denTerms, 3, frame.OriginY, frame.Exp1, frame.Exp0, maxRadicalBits, out double wy))
                    return false;
                worldPos = new Vector2d(wx, wy);
                return true;
            }

            RoofPlane k = hit.OtherPlane;
            ExactDyadic ak = k.ExactA, bk = k.ExactB, ck = k.ExactC;
            ExactDyadic dotEK = ae * ak + be * bk;
            ExactDyadic detEK = ae * bk - be * ak;

            RadicalTerm eUnitL = e.ScaleL(new ExactDyadic(BigInteger.One, 0));
            RadicalTerm kUnitL = k.ScaleL(new ExactDyadic(BigInteger.One, 0));
            var kFactor = new RadicalTerm[] { e.ScaleL(dotEK), k.ScaleL(-l2e) };

            var denQ = new RadicalTerm[6];
            var ntQ = new RadicalTerm[3];
            var xQ = new RadicalTerm[6];
            var yQ = new RadicalTerm[6];

            ExactDyadic cScale = dotEK * ce - l2e * ck;
            for (int i = 0; i < 3; ++i) {
                RadicalTerm mT = ps[i].ScaleL(dM[i]);
                denQ[i] = MultiplyTerms(kFactor[0], mT);
                denQ[3 + i] = MultiplyTerms(kFactor[1], mT);

                ntQ[i] = ps[i].ScaleL(cScale * dM[i] + detEK * pCoeff[i]);

                xQ[i] = MultiplyTerms(eUnitL, ps[i].ScaleL(bk * pCoeff[i] - ae * ck * dM[i]));
                xQ[3 + i] = MultiplyTerms(kUnitL, ps[i].ScaleL(-(be * pCoeff[i] - ae * ce * dM[i])));

                yQ[i] = MultiplyTerms(eUnitL, ps[i].ScaleL(-(ak * pCoeff[i]) - be * ck * dM[i]));
                yQ[3 + i] = MultiplyTerms(kUnitL, ps[i].ScaleL(ae * pCoeff[i] + be * ce * dM[i]));
            }

            if (!TryRoundRadicalRatioToDouble(ntQ, 3, denQ, 6, 0.0, frame.Exp1, frame.Exp0, maxRadicalBits, out worldTime))
                return false;
            if (!TryRoundRadicalRatioToDouble(xQ, 6, denQ, 6, frame.OriginX, frame.Exp1, frame.Exp0, maxRadicalBits, out double rwx))
                return false;
            if (!TryRoundRadicalRatioToDouble(yQ, 6, denQ, 6, frame.OriginY, frame.Exp1, frame.Exp0, maxRadicalBits, out double rwy))
                return false;

            worldPos = new Vector2d(rwx, rwy);
            return true;
        }
    }
}
