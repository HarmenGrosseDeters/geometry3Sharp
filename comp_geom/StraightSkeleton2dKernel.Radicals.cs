// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Straight skeleton kernel: exact radical sums, their sign and correct rounding
namespace g3
{
    internal static partial class StraightSkeleton2dKernel
    {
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
    }
}
