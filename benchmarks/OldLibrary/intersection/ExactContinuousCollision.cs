// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;

namespace g3
{
    /// <summary>Outcome of an exact continuous collision query (<see cref="ExactContinuousCollision"/>).</summary>
    public enum ExactCcdStatus
    {
        /// <summary>Non-finite coordinate or invalid timeLimit; nothing is proven (zero value so default proves nothing).</summary>
        InvalidInput,
        /// <summary>Exact proof: no (t, u, v) in [0, timeLimit] x Omega satisfies F(t, u, v) = 0.</summary>
        NoCollision,
        /// <summary>Exact proof: F(t*, u*, v*) = 0 has a solution in [0, timeLimit] x Omega; Time is the exact earliest t*.</summary>
        Collision
    }

    /// <summary>
    /// Exact first time of contact in [0, 1] represented either as a canonical rational Num/Den
    /// or as the unique real root of a primitive square-free integer polynomial S(t) (degree 2 or 3,
    /// leading coefficient &gt; 0) inside a strictly isolating dyadic interval (LoNum / 2^Shift, HiNum / 2^Shift)
    /// satisfying S(lo) * S(hi) &lt; 0. Pre-refined to adjacent IEEE-754 doubles (TimeLo &lt;= t* &lt;= TimeHi)
    /// with exact correctly rounded <see cref="ToDoubleNearest"/>.
    /// </summary>
    public readonly struct ExactCcdTime : IComparable<ExactCcdTime>, IEquatable<ExactCcdTime>
    {
        /// <summary>Sentinel representing no contact (+infinity).</summary>
        public static readonly ExactCcdTime NoContact = default(ExactCcdTime);
        /// <summary>Exact rational 0.</summary>
        public static readonly ExactCcdTime Zero = FromRational(BigInteger.Zero, BigInteger.One);
        /// <summary>Exact rational 1.</summary>
        public static readonly ExactCcdTime One = FromRational(BigInteger.One, BigInteger.One);

        readonly bool hasValue;
        readonly bool isRational;
        readonly BigInteger num;      // rational numerator (canonical, den > 0, gcd = 1)
        readonly BigInteger den;      // rational denominator (> 0 when isRational)
        readonly IntPoly poly;        // primitive square-free polynomial (LC > 0, deg 2 or 3) when algebraic
        readonly BigInteger loNum;    // isolating interval lower numerator: loNum / 2^shift
        readonly BigInteger hiNum;    // isolating interval upper numerator: hiNum / 2^shift
        readonly int shift;           // dyadic exponent shift (>= 0)
        readonly int loSign;          // sign of poly at loNum / 2^shift (-1 or +1)
        readonly double timeLo;
        readonly double timeHi;
        readonly double nearest;

        ExactCcdTime(BigInteger num, BigInteger den, double lo, double hi, double nearest)
        {
            this.hasValue = true;
            this.isRational = true;
            this.num = num;
            this.den = den;
            this.poly = default(IntPoly);
            this.loNum = BigInteger.Zero;
            this.hiNum = BigInteger.Zero;
            this.shift = 0;
            this.loSign = 0;
            this.timeLo = lo;
            this.timeHi = hi;
            this.nearest = nearest;
        }

        ExactCcdTime(IntPoly poly, BigInteger loNum, BigInteger hiNum, int shift, int loSign, double lo, double hi, double nearest)
        {
            this.hasValue = true;
            this.isRational = false;
            this.num = BigInteger.Zero;
            this.den = BigInteger.Zero;
            this.poly = poly;
            this.loNum = loNum;
            this.hiNum = hiNum;
            this.shift = shift;
            this.loSign = loSign;
            this.timeLo = lo;
            this.timeHi = hi;
            this.nearest = nearest;
        }

        /// <summary>True if this represents a finite contact time in [0, 1]; false for <see cref="NoContact"/>.</summary>
        public bool HasValue { get { return hasValue; } }
        /// <summary>True if this contact time is stored as an exact rational number (including 0 and 1).</summary>
        public bool IsExactRational { get { return hasValue && isRational; } }
        /// <summary>Exact conservative lower double bound (TimeLo &lt;= t*); +infinity for <see cref="NoContact"/>.</summary>
        public double TimeLo { get { return hasValue ? timeLo : double.PositiveInfinity; } }
        /// <summary>Exact conservative upper double bound (t* &lt;= TimeHi); +infinity for <see cref="NoContact"/>.</summary>
        public double TimeHi { get { return hasValue ? timeHi : double.PositiveInfinity; } }

        /// <summary>Returns the IEEE-754 binary64 value nearest to the exact contact time (ties to even); +infinity for <see cref="NoContact"/>.</summary>
        public double ToDoubleNearest() { return hasValue ? nearest : double.PositiveInfinity; }

        internal BigInteger RationalNum { get { return num; } }
        internal BigInteger RationalDen { get { return den; } }
        internal IntPoly Poly { get { return poly; } }
        internal BigInteger LoNum { get { return loNum; } }
        internal BigInteger HiNum { get { return hiNum; } }
        internal int Shift { get { return shift; } }

        /// <summary>Creates an exact time from a finite IEEE-754 double in [0, 1].</summary>
        public static ExactCcdTime FromDouble(double t)
        {
            if (double.IsNaN(t) || double.IsInfinity(t) || t < 0.0 || t > 1.0)
                throw new ArgumentOutOfRangeException(nameof(t), "ExactCcdTime.FromDouble requires a finite value in [0, 1].");
            if (t == 0.0) return Zero;
            if (t == 1.0) return One;
            BigInteger m;
            int e;
            ExactPoint3.Decompose(t, out m, out e);
            if (e >= 0)
                return FromRational(m << e, BigInteger.One);
            return FromRational(m, BigInteger.One << (-e));
        }

        internal static ExactCcdTime FromRational(BigInteger n, BigInteger d)
        {
            if (d.Sign == 0)
                throw new DivideByZeroException();
            if (d.Sign < 0) {
                n = -n;
                d = -d;
            }
            if (n.IsZero)
                return new ExactCcdTime(BigInteger.Zero, BigInteger.One, 0.0, 0.0, 0.0);
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(n), d);
            if (!g.IsOne) {
                n /= g;
                d /= g;
            }
            double near = ExactPoint3.ToDouble(n, d, 0);
            // Determine exact lower and upper bracketing doubles around n / d
            double lo, hi;
            int cmp = CompareRationalToDouble(n, d, near);
            if (cmp == 0) {
                lo = near;
                hi = near;
            } else if (cmp > 0) {
                lo = near;
                hi = ExactInterval.Up(near);
            } else {
                hi = near;
                lo = near == 0.0 ? 0.0 : ExactInterval.Down(near);
            }
            return new ExactCcdTime(n, d, lo, hi, near);
        }

        internal static ExactCcdTime FromAlgebraic(IntPoly s, BigInteger a, BigInteger b, int sh)
        {
            // Assumes s is primitive square-free, LC > 0, deg >= 1, 0 <= a/2^sh < b/2^sh <= 1, s(a)*s(b) < 0.
            // First strip trivial edge case deg 1 (always rational).
            if (s.Degree == 1)
                return FromRational(-s.C[0], s.C[1]);

            int sa = IntPoly.EvalDyadicSign(s, a, sh);
            // Refine interval until strictly inside a single binade and width <= 1 ulp.
            if (a.IsZero) {
                // Never widen (a, b, sh) or probe outside it (preserves isolation when sibling roots lie below 2^-1075).
                bool bLe1075 = (sh >= 1075) && (b <= (BigInteger.One << (sh - 1075)));
                if (bLe1075) {
                    // 0 < t* < b/2^sh <= 2^-1075: TimeLo = 0, TimeHi = 2^-1074, Nearest = 0.0.
                    return new ExactCcdTime(s, a, b, sh, sa, 0.0, double.Epsilon, 0.0);
                }
                // Strictly 0 < 2^-1075 < b/2^sh: probe 2^-1075 (midpoint between 0 and smallest subnormal 2^-1074).
                int s1075 = IntPoly.EvalDyadicSign(s, BigInteger.One, 1075);
                if (s1075 == 0)
                    return FromRational(BigInteger.One, BigInteger.One << 1075);
                if (sa * s1075 < 0) {
                    // Shrink (0, b/2^sh) to (0, 2^-1075).
                    return new ExactCcdTime(s, BigInteger.Zero, BigInteger.One, 1075, sa, 0.0, double.Epsilon, 0.0);
                }
                // Shrink lower bound to 2^-1075 while keeping the exact upper bound b/2^sh.
                int curSh = Math.Max(sh, 1075);
                BigInteger curA = BigInteger.One << (curSh - 1075);
                BigInteger curB = b << (curSh - sh);
                int eLo = -1075;
                int eHi = Math.Min(0, (int)(ExactPoint3.BitLength(b - BigInteger.One) - sh));
                sh = curSh;
                a = curA;
                b = curB;
                sa = s1075;
                // Invariant: 2^eLo <= a/2^sh < t* < b/2^sh <= 2^eHi, and 2^(eHi-1) < b/2^sh.
                while (eHi - eLo > 1) {
                    int midE = (eLo + eHi) >> 1; // floor average, strictly between eLo and eHi
                    int sm = IntPoly.EvalDyadicSign(s, BigInteger.One, -midE);
                    if (sm == 0)
                        return FromRational(BigInteger.One, BigInteger.One << (-midE));
                    BigInteger powPt = BigInteger.One << (midE + sh);
                    if (sa * sm < 0) {
                        b = powPt;
                        eHi = midE;
                    } else {
                        a = powPt;
                        sa = sm;
                        eLo = midE;
                    }
                }
                if (eLo == -1075) {
                    // 2^-1075 <= a/2^sh < t* < b/2^sh <= 2^-1074: TimeLo = 0, TimeHi = 2^-1074, Nearest = 2^-1074.
                    return new ExactCcdTime(s, a, b, sh, sa, 0.0, double.Epsilon, double.Epsilon);
                }
                // Fall through to binade refinement with shrunk (a, b, sh) inside [2^eLo, 2^(eLo+1)].
            }

            // Ensure (a, b) lies within one binade [2^e, 2^(e+1)] (where a > 0).
            while (true) {
                long bitA = ExactPoint3.BitLength(a);
                int eA = (int)(bitA - 1 - sh);
                BigInteger nextPow2 = BigInteger.One << (eA + 1 + sh);
                if (b <= nextPow2)
                    break;
                int sPow = IntPoly.EvalDyadicSign(s, nextPow2, sh);
                if (sPow == 0)
                    return FromRational(nextPow2, BigInteger.One << sh);
                if (sa * sPow < 0) {
                    b = nextPow2;
                } else {
                    a = nextPow2;
                    sa = sPow;
                }
            }

            long bitFinal = ExactPoint3.BitLength(a);
            int eBin = (int)(bitFinal - 1 - sh);
            if (eBin < -1074) {
                // Compare (a/2^sh, b/2^sh) against 2^-1075 without probing outside (a, b).
                int cmpSh = Math.Max(sh, 1075);
                BigInteger aC = a << (cmpSh - sh);
                BigInteger bC = b << (cmpSh - sh);
                BigInteger midC = BigInteger.One << (cmpSh - 1075);
                if (bC <= midC)
                    return new ExactCcdTime(s, a, b, sh, sa, 0.0, double.Epsilon, 0.0);
                if (aC >= midC)
                    return new ExactCcdTime(s, a, b, sh, sa, 0.0, double.Epsilon, double.Epsilon);
                int s1075 = IntPoly.EvalDyadicSign(s, BigInteger.One, 1075);
                if (s1075 == 0)
                    return FromRational(BigInteger.One, BigInteger.One << 1075);
                if (sa * s1075 < 0)
                    return new ExactCcdTime(s, aC, midC, cmpSh, sa, 0.0, double.Epsilon, 0.0);
                return new ExactCcdTime(s, midC, bC, cmpSh, s1075, 0.0, double.Epsilon, double.Epsilon);
            }

            int targetShift = (eBin >= -1022) ? (52 - eBin) : 1074;
            if (sh < targetShift) {
                int grow = targetShift - sh;
                a <<= grow;
                b <<= grow;
                sh = targetShift;
            }
            // Bisect while width > 1 ulp (when sh == targetShift, 1 ulp is b - a == 1).
            while ((b - a) > (BigInteger.One << (sh - targetShift))) {
                BigInteger mid = a + b;
                int newSh = sh + 1;
                int sm = IntPoly.EvalDyadicSign(s, mid, newSh);
                if (sm == 0)
                    return FromRational(mid, BigInteger.One << newSh);
                if (sa * sm < 0) {
                    a <<= 1;
                    b = mid;
                } else {
                    a = mid;
                    b <<= 1;
                    sa = sm;
                }
                sh = newSh;
            }

            // Compute exact consecutive IEEE-754 double bounds [dLo, dHi] enclosing t*
            // while keeping (a, b, sh) strictly isolating (never widening over a sibling root < 1 ulp away).
            BigInteger aT, bT;
            if (sh == targetShift) {
                aT = a;
                bT = b;
            } else {
                int drop = sh - targetShift;
                aT = a >> drop;
                bT = aT + BigInteger.One;
                BigInteger gridPt = bT << drop;
                if (b > gridPt) {
                    // Straddles grid point bT / 2^targetShift: narrow (a, b) to one side.
                    int sg = IntPoly.EvalDyadicSign(s, bT, targetShift);
                    if (sg == 0)
                        return FromRational(bT, BigInteger.One << targetShift);
                    if (sa * sg < 0) {
                        b = gridPt;
                    } else {
                        a = gridPt;
                        sa = sg;
                        aT = bT;
                        bT = aT + BigInteger.One;
                    }
                }
            }

            double dLo = ExactPoint3.ToDouble(aT, BigInteger.One, -targetShift);
            double dHi = ExactPoint3.ToDouble(bT, BigInteger.One, -targetShift);
            // Midpoint test for exact 0.5-ulp nearest (ties to even), respecting strict isolating (a, b, sh).
            BigInteger midNum = aT + bT;
            int midShift = targetShift + 1;
            BigInteger midAtSh = (sh >= midShift) ? (midNum << (sh - midShift)) : midNum;
            BigInteger aAtCmp = (sh >= midShift) ? a : (a << (midShift - sh));
            BigInteger bAtCmp = (sh >= midShift) ? b : (b << (midShift - sh));
            double near;
            if (bAtCmp <= midAtSh) {
                near = dLo;
            } else if (aAtCmp >= midAtSh) {
                near = dHi;
            } else {
                int sMid = IntPoly.EvalDyadicSign(s, midNum, midShift);
                if (sMid == 0)
                    return FromRational(midNum, BigInteger.One << midShift);
                near = (sa * sMid < 0) ? dLo : dHi;
            }
            return new ExactCcdTime(s, a, b, sh, sa, dLo, dHi, near);
        }

        static int CompareRationalToDouble(BigInteger n, BigInteger d, double x)
        {
            if (x == 0.0) return n.Sign;
            BigInteger xm;
            int xe;
            ExactPoint3.Decompose(x, out xm, out xe);
            if (xe >= 0)
                return n.CompareTo((xm << xe) * d);
            return (n << (-xe)).CompareTo(xm * d);
        }

        static int CompareRationalToAlgebraic(BigInteger n, BigInteger d, ExactCcdTime alg)
        {
            // Compare rational q = n / d against algebraic root t* in (a/2^s, b/2^s) with s(a) = loSign.
            // Check q <= a/2^s  =>  n * 2^s <= a * d
            BigInteger lhs = n << alg.shift;
            if (lhs <= alg.loNum * d) return -1;
            // Check q >= b/2^s  =>  n * 2^s >= b * d
            if (lhs >= alg.hiNum * d) return 1;
            // Strictly inside (a/2^s, b/2^s): sign of poly at q tells which side of t* q is on.
            int sq = IntPoly.EvalRationalSign(alg.poly, n, d);
            if (sq == 0) return 0;
            // Since poly transitions from alg.loSign at lo to -alg.loSign at hi,
            // sq == alg.loSign means q < t*, sq == -alg.loSign means q > t*.
            return (sq == alg.loSign) ? -1 : 1;
        }

        /// <summary>Exact total order comparison (NoContact sorts after 1).</summary>
        public int CompareTo(ExactCcdTime other)
        {
            if (!hasValue && !other.hasValue) return 0;
            if (!hasValue) return 1;
            if (!other.hasValue) return -1;

            // Fast disjoint double-bracket exit.
            if (timeHi < other.timeLo) return -1;
            if (timeLo > other.timeHi) return 1;

            if (isRational && other.isRational)
                return (num * other.den).CompareTo(other.num * den);
            if (isRational)
                return CompareRationalToAlgebraic(num, den, other);
            if (other.isRational)
                return -CompareRationalToAlgebraic(other.num, other.den, this);

            // Both algebraic: compute common dyadic shift and test overlap.
            int s = Math.Max(shift, other.shift);
            BigInteger a1 = loNum << (s - shift), b1 = hiNum << (s - shift);
            BigInteger a2 = other.loNum << (s - other.shift), b2 = other.hiNum << (s - other.shift);
            if (b1 <= a2) return -1;
            if (b2 <= a1) return 1;

            // Overlap (lo, hi) is non-empty and strictly contained inside both isolating intervals.
            BigInteger lo = a1 > a2 ? a1 : a2;
            BigInteger hi = b1 < b2 ? b1 : b2;
            IntPoly g = IntPoly.Gcd(poly, other.poly);
            if (g.Degree >= 1) {
                int glo = IntPoly.EvalDyadicSign(g, lo, s);
                int ghi = IntPoly.EvalDyadicSign(g, hi, s);
                // Because poly and other.poly are non-zero at all four endpoints, neither glo nor ghi can be 0
                // when lo/hi comes strictly from them; if one happened to vanish (not possible for strict brackets),
                // fall through to refinement.
                if (glo != 0 && ghi != 0 && glo * ghi < 0)
                    return 0;
            }

            // Distinct roots: bisect both intervals until disjoint.
            int s1 = loSign, s2 = other.loSign;
            int sh1 = shift, sh2 = other.shift;
            BigInteger la1 = loNum, lb1 = hiNum;
            BigInteger la2 = other.loNum, lb2 = other.hiNum;
            while (true) {
                int sc = Math.Max(sh1, sh2);
                BigInteger ca1 = la1 << (sc - sh1), cb1 = lb1 << (sc - sh1);
                BigInteger ca2 = la2 << (sc - sh2), cb2 = lb2 << (sc - sh2);
                if (cb1 <= ca2) return -1;
                if (cb2 <= ca1) return 1;

                // Bisect the first interval
                BigInteger m1 = la1 + lb1;
                int nsh1 = sh1 + 1;
                int sm1 = IntPoly.EvalDyadicSign(poly, m1, nsh1);
                if (sm1 == 0) {
                    // Exact rational root discovered during refinement: compare directly against second.
                    var rat = FromRational(m1, BigInteger.One << nsh1);
                    return CompareRationalToAlgebraic(rat.num, rat.den, other);
                }
                if (s1 * sm1 < 0) {
                    la1 <<= 1;
                    lb1 = m1;
                } else {
                    la1 = m1;
                    lb1 <<= 1;
                    s1 = sm1;
                }
                sh1 = nsh1;

                // Bisect the second interval
                BigInteger m2 = la2 + lb2;
                int nsh2 = sh2 + 1;
                int sm2 = IntPoly.EvalDyadicSign(other.poly, m2, nsh2);
                if (sm2 == 0) {
                    var rat = FromRational(m2, BigInteger.One << nsh2);
                    return -CompareRationalToAlgebraic(rat.num, rat.den, this);
                }
                if (s2 * sm2 < 0) {
                    la2 <<= 1;
                    lb2 = m2;
                } else {
                    la2 = m2;
                    lb2 <<= 1;
                    s2 = sm2;
                }
                sh2 = nsh2;
            }
        }

        /// <summary>Exact equality test.</summary>
        public bool Equals(ExactCcdTime other) { return CompareTo(other) == 0; }
        /// <summary>Exact equality test.</summary>
        public override bool Equals(object obj) { return obj is ExactCcdTime && Equals((ExactCcdTime)obj); }

        /// <summary>Hash code consistent with <see cref="Equals(ExactCcdTime)"/>.</summary>
        public override int GetHashCode()
        {
            if (!hasValue) return 0;
            unchecked {
                // Equal exact times have identical [timeLo, timeHi] brackets (1-ulp canonical refinement)
                // and identical nearest double.
                long bLo = BitConverter.DoubleToInt64Bits(timeLo == 0.0 ? 0.0 : timeLo);
                long bHi = BitConverter.DoubleToInt64Bits(timeHi == 0.0 ? 0.0 : timeHi);
                return (int)(bLo ^ (bLo >> 32)) * 31 + (int)(bHi ^ (bHi >> 32));
            }
        }

        public static bool operator ==(ExactCcdTime a, ExactCcdTime b) { return a.CompareTo(b) == 0; }
        public static bool operator !=(ExactCcdTime a, ExactCcdTime b) { return a.CompareTo(b) != 0; }
        public static bool operator <(ExactCcdTime a, ExactCcdTime b) { return a.CompareTo(b) < 0; }
        public static bool operator <=(ExactCcdTime a, ExactCcdTime b) { return a.CompareTo(b) <= 0; }
        public static bool operator >(ExactCcdTime a, ExactCcdTime b) { return a.CompareTo(b) > 0; }
        public static bool operator >=(ExactCcdTime a, ExactCcdTime b) { return a.CompareTo(b) >= 0; }

        /// <summary>Human-readable representation.</summary>
        public override string ToString()
        {
            if (!hasValue) return "+inf";
            if (isRational) return den.IsOne ? num.ToString() : (num.ToString() + "/" + den.ToString());
            return nearest.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        }
    }

    /// <summary>Result of an exact continuous collision query (<see cref="ExactContinuousCollision"/>).</summary>
    public struct ExactCcdResult
    {
        /// <summary>Exact status (<see cref="ExactCcdStatus.Collision"/> iff an exact contact exists in [0, timeLimit]).</summary>
        public ExactCcdStatus Status;
        /// <summary>Exact algebraic/rational first time of contact (<see cref="ExactCcdTime.NoContact"/> if not colliding).</summary>
        public ExactCcdTime Time;
        /// <summary>
        /// Exact lower double bound (<c>TimeLo</c>) on Collision (preserving "no contact on [0, TimeOfImpact)");
        /// <c>timeLimit</c> on NoCollision if <c>timeLimit &lt; 1</c>, else +infinity; +infinity on InvalidInput.
        /// </summary>
        public double TimeOfImpact;
        /// <summary>Exact lower 1-ulp double bracket of the first contact time (+infinity if none).</summary>
        public double TimeLo;
        /// <summary>Exact upper 1-ulp double bracket of the first contact time (+infinity if none).</summary>
        public double TimeHi;
        /// <summary>True if the exact algebraic Stage 2 ran; false if Stage 1 (<see cref="ContinuousCollision"/>) proved NoCollision.</summary>
        public bool UsedExactStage;
    }

    /// <summary>
    /// Exact-predicate continuous collision detection (zero false negatives and zero false positives)
    /// for linearly moving vertex-triangle and edge-edge primitive pairs at MinSeparation == 0.
    ///
    /// Two-stage architecture (docs/internal/design/EXACT_CCD.md):
    /// Stage 1 runs conservative Tight Inclusion (<see cref="CcdSolver"/>) to reject separated pairs quickly.
    /// Stage 2 runs an exact integer Sturm/GCD algebraic solver over Z[t] on surviving candidates to
    /// eliminate all false positives and compute the exact algebraic first time of contact (<see cref="ExactCcdTime"/>).
    /// </summary>
    public static class ExactContinuousCollision
    {
        /// <summary>
        /// Exact vertex-triangle CCD: vertex p against triangle (a, b, c) moving linearly from t = 0 to t = 1.
        /// </summary>
        public static ExactCcdResult VertexTriangle(Vector3d p0, Vector3d a0, Vector3d b0, Vector3d c0,
                                                    Vector3d p1, Vector3d a1, Vector3d b1, Vector3d c1,
                                                    double timeLimit = 1.0)
        {
            return Query(true, p0, a0, b0, c0, p1, a1, b1, c1, timeLimit);
        }

        /// <summary>
        /// Exact edge-edge CCD: edge (a, b) against edge (c, d) moving linearly from t = 0 to t = 1.
        /// </summary>
        public static ExactCcdResult EdgeEdge(Vector3d a0, Vector3d b0, Vector3d c0, Vector3d d0,
                                              Vector3d a1, Vector3d b1, Vector3d c1, Vector3d d1,
                                              double timeLimit = 1.0)
        {
            return Query(false, a0, b0, c0, d0, a1, b1, c1, d1, timeLimit);
        }

        static bool IsFinite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }

        static bool AllFinite(Vector3d v) { return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z); }

        static bool WithinInputRange(Vector3d v)
        {
            double r = CcdSolver.InputRange;
            return Math.Abs(v.x) <= r && Math.Abs(v.y) <= r && Math.Abs(v.z) <= r;
        }

        static ExactCcdResult Invalid()
        {
            return new ExactCcdResult {
                Status = ExactCcdStatus.InvalidInput,
                Time = ExactCcdTime.NoContact,
                TimeOfImpact = double.PositiveInfinity,
                TimeLo = double.PositiveInfinity,
                TimeHi = double.PositiveInfinity,
                UsedExactStage = false
            };
        }

        static ExactCcdResult NoCollision(double timeLimit, bool usedExact)
        {
            return new ExactCcdResult {
                Status = ExactCcdStatus.NoCollision,
                Time = ExactCcdTime.NoContact,
                TimeOfImpact = timeLimit < 1.0 ? timeLimit : double.PositiveInfinity,
                TimeLo = double.PositiveInfinity,
                TimeHi = double.PositiveInfinity,
                UsedExactStage = usedExact
            };
        }

        static ExactCcdResult Hit(ExactCcdTime t)
        {
            double lo = t.TimeLo;
            double hi = t.TimeHi;
            return new ExactCcdResult {
                Status = ExactCcdStatus.Collision,
                Time = t,
                TimeOfImpact = lo,
                TimeLo = lo,
                TimeHi = hi,
                UsedExactStage = true
            };
        }

        static ExactCcdResult Query(bool vf, Vector3d s0, Vector3d s1, Vector3d s2, Vector3d s3,
                                    Vector3d e0, Vector3d e1, Vector3d e2, Vector3d e3,
                                    double timeLimit)
        {
            if (double.IsNaN(timeLimit) || timeLimit < 0.0 || timeLimit > 1.0)
                return Invalid();
            if (timeLimit == 0.0) timeLimit = 0.0;
            if (!AllFinite(s0) || !AllFinite(s1) || !AllFinite(s2) || !AllFinite(s3)
                || !AllFinite(e0) || !AllFinite(e1) || !AllFinite(e2) || !AllFinite(e3))
                return Invalid();

            // Stage 1: conservative Tight Inclusion filter (zero false negatives) when within InputRange.
            if (WithinInputRange(s0) && WithinInputRange(s1) && WithinInputRange(s2) && WithinInputRange(s3)
                && WithinInputRange(e0) && WithinInputRange(e1) && WithinInputRange(e2) && WithinInputRange(e3)) {
                var solver = new CcdSolver();
                solver.Set(s0, s1, s2, s3, e0, e1, e2, e3);
                var opts = new CcdOptions { MinSeparation = 0.0, TimeLimit = timeLimit };
                CcdResult r1 = solver.Solve(vf, opts);
                if (r1.Status == CcdStatus.NoCollision)
                    return NoCollision(timeLimit, false);
            }

            // Stage 2: exact algebraic certification over Z[t].
            return SolveExactStage(vf, s0, s1, s2, s3, e0, e1, e2, e3, timeLimit);
        }

        /// <summary>
        /// Runs the exact algebraic Stage 2 directly (bypassing Stage 1). Assumes all inputs are finite
        /// and 0 &lt;= timeLimit &lt;= 1 (still validated safely).
        /// </summary>
        internal static ExactCcdResult SolveExactStage(bool vf, Vector3d s0, Vector3d s1, Vector3d s2, Vector3d s3,
                                                       Vector3d e0, Vector3d e1, Vector3d e2, Vector3d e3,
                                                       double timeLimit)
        {
            if (double.IsNaN(timeLimit) || timeLimit < 0.0 || timeLimit > 1.0)
                return Invalid();
            if (timeLimit == 0.0) timeLimit = 0.0;
            if (!AllFinite(s0) || !AllFinite(s1) || !AllFinite(s2) || !AllFinite(s3)
                || !AllFinite(e0) || !AllFinite(e1) || !AllFinite(e2) || !AllFinite(e3))
                return Invalid();

            // Per-axis exact integer normalization: X_i(t) = P_i + t * D_i in Z[t]^3.
            var p = new BigInteger[4, 3];
            var d = new BigInteger[4, 3];
            var sv = new[] { s0, s1, s2, s3 };
            var ev = new[] { e0, e1, e2, e3 };
            for (int c = 0; c < 3; ++c) {
                var sm = new BigInteger[4];
                var se = new int[4];
                var em = new BigInteger[4];
                var ee = new int[4];
                bool any = false;
                int eMin = int.MaxValue;
                for (int i = 0; i < 4; ++i) {
                    ExactPoint3.Decompose(sv[i][c], out sm[i], out se[i]);
                    if (!sm[i].IsZero) {
                        any = true;
                        if (se[i] < eMin) eMin = se[i];
                    }
                    ExactPoint3.Decompose(ev[i][c], out em[i], out ee[i]);
                    if (!em[i].IsZero) {
                        any = true;
                        if (ee[i] < eMin) eMin = ee[i];
                    }
                }
                if (!any) continue;
                for (int i = 0; i < 4; ++i) {
                    BigInteger ps = sm[i].IsZero ? BigInteger.Zero : (sm[i] << (se[i] - eMin));
                    BigInteger pe = em[i].IsZero ? BigInteger.Zero : (em[i] << (ee[i] - eMin));
                    p[i, c] = ps;
                    d[i, c] = pe - ps;
                }
            }

            // Build unified bilinear system u * w1(t) + v * w2(t) = r(t)
            var r = new IntPoly[3];
            var w1 = new IntPoly[3];
            var w2 = new IntPoly[3];
            if (vf) {
                // VF (p, a, b, c): r = p - a, w1 = b - a, w2 = c - a
                for (int c = 0; c < 3; ++c) {
                    r[c] = IntPoly.Linear(p[0, c] - p[1, c], d[0, c] - d[1, c]);
                    w1[c] = IntPoly.Linear(p[2, c] - p[1, c], d[2, c] - d[1, c]);
                    w2[c] = IntPoly.Linear(p[3, c] - p[1, c], d[3, c] - d[1, c]);
                }
            } else {
                // EE (a, b, c, d): r = c - a, w1 = b - a, w2 = c - d
                for (int c = 0; c < 3; ++c) {
                    r[c] = IntPoly.Linear(p[2, c] - p[0, c], d[2, c] - d[0, c]);
                    w1[c] = IntPoly.Linear(p[1, c] - p[0, c], d[1, c] - d[0, c]);
                    w2[c] = IntPoly.Linear(p[2, c] - p[3, c], d[2, c] - d[3, c]);
                }
            }

            // Cross product n = w1 x w2 (deg <= 2) and coplanarity P = r . n (deg <= 3).
            IntPoly[] n = Cross(w1, w2);
            IntPoly copl = Dot(r, n);

            // Check t = 0 exactly first.
            if (ContainsAtTime(vf, r, w1, w2, n, copl, ExactCcdTime.Zero))
                return Hit(ExactCcdTime.Zero);
            if (timeLimit == 0.0)
                return NoCollision(timeLimit, true);

            ExactCcdTime limitTime = ExactCcdTime.FromDouble(timeLimit);

            if (!copl.IsZero) {
                // Case 1: coplanarity polynomial is non-zero (deg <= 3).
                List<ExactCcdTime> roots = IntPoly.IsolateRootsInOpenUnitInterval(IntPoly.SquareFree(copl));
                for (int i = 0; i < roots.Count; ++i) {
                    ExactCcdTime t = roots[i];
                    if (t.CompareTo(limitTime) > 0)
                        return NoCollision(timeLimit, true);
                    if (ContainsAtTime(vf, r, w1, w2, n, copl, t))
                        return Hit(t);
                }
                if (timeLimit == 1.0 && ContainsAtTime(vf, r, w1, w2, n, copl, ExactCcdTime.One))
                    return Hit(ExactCcdTime.One);
                return NoCollision(timeLimit, true);
            }

            // Case 2: P(t) === 0 (identically coplanar for all t in [0, 1]).
            // Since t = 0 is disjoint, the earliest contact in (0, 1] must be a root of at least one
            // degeneracy or domain-boundary polynomial.
            var candidates = new List<ExactCcdTime>();
            AddCandidateRoots(candidates, n[0]);
            AddCandidateRoots(candidates, n[1]);
            AddCandidateRoots(candidates, n[2]);

            IntPoly[] rxw2 = Cross(r, w2);
            IntPoly[] w1xr = Cross(w1, r);
            for (int k = 0; k < 3; ++k) {
                if (!n[k].IsZero) {
                    AddCandidateRoots(candidates, w1xr[k]);
                    if (vf) {
                        AddCandidateRoots(candidates, IntPoly.Sub(IntPoly.Sub(n[k], rxw2[k]), w1xr[k]));
                    } else {
                        AddCandidateRoots(candidates, IntPoly.Sub(n[k], rxw2[k]));
                        AddCandidateRoots(candidates, IntPoly.Sub(n[k], w1xr[k]));
                    }
                }
            }

            IntPoly[] rxw1 = Cross(r, w1);
            for (int k = 0; k < 3; ++k) {
                AddCandidateRoots(candidates, rxw1[k]);
                AddCandidateRoots(candidates, rxw2[k]);
            }

            if (n[0].IsZero && n[1].IsZero && n[2].IsZero) {
                // Always degenerate (collinear/collapsed): add all pairwise linear coordinate differences.
                for (int c = 0; c < 3; ++c) {
                    AddCandidateRoots(candidates, r[c]);
                    AddCandidateRoots(candidates, IntPoly.Sub(r[c], w1[c]));
                    AddCandidateRoots(candidates, IntPoly.Sub(r[c], w2[c]));
                    if (!vf)
                        AddCandidateRoots(candidates, IntPoly.Sub(IntPoly.Sub(r[c], w1[c]), w2[c]));
                }
            }

            candidates.Sort();
            for (int i = 0; i < candidates.Count; ++i) {
                ExactCcdTime t = candidates[i];
                if (i > 0 && t.CompareTo(candidates[i - 1]) == 0)
                    continue;
                if (t.CompareTo(limitTime) > 0)
                    return NoCollision(timeLimit, true);
                if (ContainsAtTime(vf, r, w1, w2, n, copl, t))
                    return Hit(t);
            }
            if (timeLimit == 1.0 && ContainsAtTime(vf, r, w1, w2, n, copl, ExactCcdTime.One))
                return Hit(ExactCcdTime.One);
            return NoCollision(timeLimit, true);
        }

        static void AddCandidateRoots(List<ExactCcdTime> list, IntPoly p)
        {
            if (p.Degree < 1)
                return;
            List<ExactCcdTime> rs = IntPoly.IsolateRootsInOpenUnitInterval(IntPoly.SquareFree(p));
            for (int i = 0; i < rs.Count; ++i)
                list.Add(rs[i]);
        }

        static IntPoly[] Cross(IntPoly[] a, IntPoly[] b)
        {
            return new[] {
                IntPoly.Sub(IntPoly.Mul(a[1], b[2]), IntPoly.Mul(a[2], b[1])),
                IntPoly.Sub(IntPoly.Mul(a[2], b[0]), IntPoly.Mul(a[0], b[2])),
                IntPoly.Sub(IntPoly.Mul(a[0], b[1]), IntPoly.Mul(a[1], b[0]))
            };
        }

        static IntPoly Dot(IntPoly[] a, IntPoly[] b)
        {
            return IntPoly.Add(IntPoly.Add(IntPoly.Mul(a[0], b[0]), IntPoly.Mul(a[1], b[1])), IntPoly.Mul(a[2], b[2]));
        }

        static int SignAtTime(ExactCcdTime t, IntPoly p)
        {
            if (p.IsZero) return 0;
            if (p.Degree == 0) return p.C[0].Sign;
            if (t.IsExactRational)
                return IntPoly.EvalRationalSign(p, t.RationalNum, t.RationalDen);
            return IntPoly.SignAtRoot(t.Poly, t.LoNum, t.HiNum, t.Shift, p);
        }

        static bool ContainsAtTime(bool vf, IntPoly[] r, IntPoly[] w1, IntPoly[] w2, IntPoly[] n, IntPoly copl, ExactCcdTime t)
        {
            // Must be coplanar at t.
            if (!copl.IsZero && SignAtTime(t, copl) != 0)
                return false;

            // Branch A: non-degenerate (some n_k(t) != 0).
            for (int k = 0; k < 3; ++k) {
                int sN = SignAtTime(t, n[k]);
                if (sN == 0)
                    continue;
                // Compute Cramer numerators U_k = (r x w2)_k, V_k = (w1 x r)_k on axis k only.
                int k1 = (k + 1) % 3;
                int k2 = (k + 2) % 3;
                IntPoly uNum = IntPoly.Sub(IntPoly.Mul(r[k1], w2[k2]), IntPoly.Mul(r[k2], w2[k1]));
                IntPoly vNum = IntPoly.Sub(IntPoly.Mul(w1[k1], r[k2]), IntPoly.Mul(w1[k2], r[k1]));

                int sU = SignAtTime(t, uNum);
                if (sN * sU < 0) return false;
                int sV = SignAtTime(t, vNum);
                if (sN * sV < 0) return false;
                if (vf) {
                    IntPoly rem = IntPoly.Sub(IntPoly.Sub(n[k], uNum), vNum);
                    if (sN * SignAtTime(t, rem) < 0) return false;
                } else {
                    IntPoly remU = IntPoly.Sub(n[k], uNum);
                    if (sN * SignAtTime(t, remU) < 0) return false;
                    IntPoly remV = IntPoly.Sub(n[k], vNum);
                    if (sN * SignAtTime(t, remV) < 0) return false;
                }
                return true;
            }

            // Branch B: degenerate (n(t) == 0: parallel edges, collinear triangle, or collapsed primitive).
            // Find any non-zero edge vector e in {w1, w2} and an axis m with e_m(t) != 0.
            IntPoly[] edge = null;
            int axisM = -1;
            for (int m = 0; m < 3; ++m) {
                if (SignAtTime(t, w1[m]) != 0) { edge = w1; axisM = m; break; }
            }
            if (edge == null) {
                for (int m = 0; m < 3; ++m) {
                    if (SignAtTime(t, w2[m]) != 0) { edge = w2; axisM = m; break; }
                }
            }
            if (edge == null) {
                // Both w1(t) == 0 and w2(t) == 0: contact iff r(t) == 0.
                return SignAtTime(t, r[0]) == 0 && SignAtTime(t, r[1]) == 0 && SignAtTime(t, r[2]) == 0;
            }

            // Check collinearity: r(t) x edge(t) == 0 on all 3 axes.
            IntPoly[] rxe = Cross(r, edge);
            if (SignAtTime(t, rxe[0]) != 0 || SignAtTime(t, rxe[1]) != 0 || SignAtTime(t, rxe[2]) != 0)
                return false;

            // Check exact 1D interval overlap along axisM.
            if (vf) {
                // Relative to a(t): p is at r_m, triangle vertices (a, b, c) are at (0, w1_m, w2_m).
                // Contact iff min(0, w1_m, w2_m) <= r_m <= max(0, w1_m, w2_m).
                int s0 = SignAtTime(t, r[axisM]);                              // r_m - 0
                int s1 = SignAtTime(t, IntPoly.Sub(r[axisM], w1[axisM]));      // r_m - w1_m
                int s2 = SignAtTime(t, IntPoly.Sub(r[axisM], w2[axisM]));      // r_m - w2_m
                bool geSome = (s0 >= 0) || (s1 >= 0) || (s2 >= 0);
                bool leSome = (s0 <= 0) || (s1 <= 0) || (s2 <= 0);
                return geSome && leSome;
            } else {
                // Relative to a(t): segment 1 is [0, w1_m], segment 2 is [r_m, r_m - w2_m].
                // Intervals overlap iff NOT (max(seg1) < min(seg2)) AND NOT (max(seg2) < min(seg1)).
                // Pairwise signs (seg1 endpoint - seg2 endpoint):
                // a-c = -r, a-d = w2-r, b-c = w1-r, b-d = w1+w2-r.
                IntPoly ac = r[axisM];                              // c - a
                IntPoly ad = IntPoly.Sub(r[axisM], w2[axisM]);      // d - a
                IntPoly bc = IntPoly.Sub(r[axisM], w1[axisM]);      // c - b
                IntPoly bd = IntPoly.Sub(ad, w1[axisM]);            // d - b
                int sAC = SignAtTime(t, ac);
                int sAD = SignAtTime(t, ad);
                int sBC = SignAtTime(t, bc);
                int sBD = SignAtTime(t, bd);
                // seg1 strictly below seg2 iff both a,b < both c,d (all four c/d - a/b > 0).
                if (sAC > 0 && sAD > 0 && sBC > 0 && sBD > 0) return false;
                // seg2 strictly below seg1 iff both c,d < both a,b (all four c/d - a/b < 0).
                if (sAC < 0 && sAD < 0 && sBC < 0 && sBD < 0) return false;
                return true;
            }
        }
    }

    /// <summary>
    /// Exact univariate polynomial over BigInteger (C[0] + C[1]*t + ... + C[d]*t^d),
    /// trimmed so C[C.Length - 1] != 0. Zero polynomial has C == null or Length == 0.
    /// </summary>
    internal readonly struct IntPoly
    {
        public readonly BigInteger[] C;

        static readonly BigInteger[] Empty = new BigInteger[0];
        public static readonly IntPoly Zero = new IntPoly(Empty);
        public static readonly IntPoly One = new IntPoly(new[] { BigInteger.One });

        public IntPoly(BigInteger[] coeffs)
        {
            if (coeffs == null || coeffs.Length == 0) {
                C = Empty;
                return;
            }
            int top = coeffs.Length - 1;
            while (top >= 0 && coeffs[top].IsZero)
                top--;
            if (top < 0) {
                C = Empty;
            } else if (top == coeffs.Length - 1) {
                C = coeffs;
            } else {
                var trimmed = new BigInteger[top + 1];
                Array.Copy(coeffs, trimmed, top + 1);
                C = trimmed;
            }
        }

        public int Degree { get { return (C == null ? 0 : C.Length) - 1; } }
        public bool IsZero { get { return C == null || C.Length == 0; } }

        public static IntPoly Linear(BigInteger c0, BigInteger c1)
        {
            if (c1.IsZero) {
                if (c0.IsZero) return Zero;
                return new IntPoly(new[] { c0 });
            }
            return new IntPoly(new[] { c0, c1 });
        }

        public static IntPoly Negate(IntPoly a)
        {
            if (a.IsZero) return Zero;
            var r = new BigInteger[a.C.Length];
            for (int i = 0; i < r.Length; ++i) r[i] = -a.C[i];
            return new IntPoly(r);
        }

        public static IntPoly Add(IntPoly a, IntPoly b)
        {
            if (a.IsZero) return b;
            if (b.IsZero) return a;
            int len = Math.Max(a.C.Length, b.C.Length);
            var r = new BigInteger[len];
            for (int i = 0; i < len; ++i) {
                BigInteger av = i < a.C.Length ? a.C[i] : BigInteger.Zero;
                BigInteger bv = i < b.C.Length ? b.C[i] : BigInteger.Zero;
                r[i] = av + bv;
            }
            return new IntPoly(r);
        }

        public static IntPoly Sub(IntPoly a, IntPoly b)
        {
            if (b.IsZero) return a;
            if (a.IsZero) return Negate(b);
            int len = Math.Max(a.C.Length, b.C.Length);
            var r = new BigInteger[len];
            for (int i = 0; i < len; ++i) {
                BigInteger av = i < a.C.Length ? a.C[i] : BigInteger.Zero;
                BigInteger bv = i < b.C.Length ? b.C[i] : BigInteger.Zero;
                r[i] = av - bv;
            }
            return new IntPoly(r);
        }

        public static IntPoly Mul(IntPoly a, IntPoly b)
        {
            if (a.IsZero || b.IsZero) return Zero;
            var r = new BigInteger[a.C.Length + b.C.Length - 1];
            for (int i = 0; i < a.C.Length; ++i) {
                if (a.C[i].IsZero) continue;
                for (int j = 0; j < b.C.Length; ++j) {
                    if (b.C[j].IsZero) continue;
                    r[i + j] += a.C[i] * b.C[j];
                }
            }
            return new IntPoly(r);
        }

        public IntPoly Derivative()
        {
            if (Degree <= 0) return Zero;
            var r = new BigInteger[C.Length - 1];
            for (int i = 1; i < C.Length; ++i)
                r[i - 1] = C[i] * i;
            return new IntPoly(r);
        }

        /// <summary>Divides by positive content (gcd of coefficients), preserving overall sign.</summary>
        public static IntPoly PrimitivePos(IntPoly a)
        {
            if (a.IsZero) return Zero;
            BigInteger g = BigInteger.Zero;
            for (int i = 0; i < a.C.Length; ++i) {
                if (a.C[i].IsZero) continue;
                g = g.IsZero ? BigInteger.Abs(a.C[i]) : BigInteger.GreatestCommonDivisor(g, BigInteger.Abs(a.C[i]));
                if (g.IsOne) return a;
            }
            var r = new BigInteger[a.C.Length];
            for (int i = 0; i < r.Length; ++i) r[i] = a.C[i] / g;
            return new IntPoly(r);
        }

        /// <summary>Divides by content and ensures leading coefficient &gt; 0.</summary>
        public static IntPoly PrimitiveCanonical(IntPoly a)
        {
            if (a.IsZero) return Zero;
            IntPoly p = PrimitivePos(a);
            if (p.C[p.C.Length - 1].Sign < 0)
                return Negate(p);
            return p;
        }

        /// <summary>
        /// Sign-preserving pseudo-remainder: each elimination step multiplies by |lc(b)| / gcd(|lc(r)|, |lc(b)|) &gt; 0,
        /// so the resulting remainder satisfies r(t) == c * a(t) (mod b(t)) with strictly positive c.
        /// </summary>
        public static IntPoly PseudoRemPos(IntPoly a, IntPoly b)
        {
            if (b.IsZero) throw new DivideByZeroException();
            int db = b.Degree;
            if (a.Degree < db) return a;
            var r = (BigInteger[])a.C.Clone();
            BigInteger bm = b.C[db];
            BigInteger abm = BigInteger.Abs(bm);
            bool negBm = bm.Sign < 0;
            for (int dr = r.Length - 1; dr >= db; --dr) {
                BigInteger rc = r[dr];
                if (rc.IsZero) continue;
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(rc), abm);
                BigInteger mult = abm / g;
                BigInteger q = rc / g;
                if (negBm) q = -q;
                for (int i = 0; i < dr; ++i)
                    r[i] *= mult;
                int off = dr - db;
                for (int j = 0; j < db; ++j)
                    r[off + j] -= q * b.C[j];
                r[dr] = BigInteger.Zero;
            }
            return new IntPoly(r);
        }

        /// <summary>Exact polynomial division a / b (assumes b divides a cleanly over Z or Q).</summary>
        public static IntPoly ExactDiv(IntPoly a, IntPoly b)
        {
            if (b.IsZero) throw new DivideByZeroException();
            if (a.IsZero) return Zero;
            int da = a.Degree;
            int db = b.Degree;
            if (da < db) throw new InvalidOperationException("ExactDiv: dividend degree smaller than divisor.");
            var r = (BigInteger[])a.C.Clone();
            var q = new BigInteger[da - db + 1];
            BigInteger bm = b.C[db];
            for (int i = da - db; i >= 0; --i) {
                BigInteger rc = r[i + db];
                if (rc.IsZero) continue;
                BigInteger rem;
                BigInteger qi = BigInteger.DivRem(rc, bm, out rem);
                if (!rem.IsZero)
                    throw new InvalidOperationException("ExactDiv: non-zero remainder in exact division.");
                q[i] = qi;
                for (int j = 0; j <= db; ++j)
                    r[i + j] -= qi * b.C[j];
            }
            return new IntPoly(q);
        }

        public static IntPoly Gcd(IntPoly a, IntPoly b)
        {
            IntPoly x = PrimitiveCanonical(a);
            IntPoly y = PrimitiveCanonical(b);
            while (!y.IsZero) {
                IntPoly r = PseudoRemPos(x, y);
                x = y;
                y = PrimitiveCanonical(r);
            }
            return x.IsZero ? Zero : PrimitiveCanonical(x);
        }

        public static IntPoly SquareFree(IntPoly p)
        {
            if (p.IsZero) return Zero;
            if (p.Degree == 0) return One;
            p = PrimitiveCanonical(p);
            if (p.Degree == 1) return p;
            IntPoly g = Gcd(p, p.Derivative());
            if (g.Degree <= 0) return p;
            return PrimitiveCanonical(ExactDiv(p, g));
        }

        /// <summary>Exact sign of p(num / 2^shift) in {-1, 0, +1}.</summary>
        public static int EvalDyadicSign(IntPoly p, BigInteger num, int shift)
        {
            if (p.IsZero) return 0;
            int d = p.Degree;
            if (d == 0) return p.C[0].Sign;
            if (num.IsZero) return p.C[0].Sign;
            // Horner scaled by 2^(shift * d): acc = c[d]; acc = acc * num + c[i] * 2^(shift * (d - i))
            BigInteger acc = p.C[d];
            for (int i = d - 1; i >= 0; --i) {
                acc *= num;
                if (!p.C[i].IsZero)
                    acc += p.C[i] << (shift * (d - i));
            }
            return acc.Sign;
        }

        /// <summary>Exact sign of p(num / den) with den &gt; 0 in {-1, 0, +1}.</summary>
        public static int EvalRationalSign(IntPoly p, BigInteger num, BigInteger den)
        {
            if (p.IsZero) return 0;
            int d = p.Degree;
            if (d == 0) return p.C[0].Sign;
            if (num.IsZero) return p.C[0].Sign;
            BigInteger acc = p.C[d];
            BigInteger denPow = BigInteger.One;
            for (int i = d - 1; i >= 0; --i) {
                acc *= num;
                denPow *= den;
                if (!p.C[i].IsZero)
                    acc += p.C[i] * denPow;
            }
            return acc.Sign;
        }

        /// <summary>
        /// Exact BigInteger Bernstein hull sign test of p (deg &lt;= 3) on dyadic interval [nA/2^shift, nB/2^shift].
        /// Returns +1 if all control values &gt; 0, -1 if all &lt; 0, 0 if inconclusive.
        /// </summary>
        public static int BernsteinSignOnDyadicInterval(IntPoly p, BigInteger nA, BigInteger nB, int shift)
        {
            if (p.IsZero) return 0;
            int d = p.Degree;
            if (d == 0) return p.C[0].Sign;
            if (d > 3)
                throw new ArgumentOutOfRangeException(nameof(p), "BernsteinSignOnDyadicInterval supports degree <= 3.");
            BigInteger w = nB - nA;
            // Expand P((nA + x*w) / 2^shift) * 2^(shift*d) into power basis a[0..d] of x in [0, 1].
            BigInteger a0 = BigInteger.Zero, a1 = BigInteger.Zero, a2 = BigInteger.Zero, a3 = BigInteger.Zero;
            for (int i = 0; i <= d; ++i) {
                BigInteger ci = p.C[i];
                if (ci.IsZero) continue;
                int sPow = shift * (d - i);
                if (sPow > 0) ci <<= sPow;
                if (i == 0) {
                    a0 += ci;
                } else if (i == 1) {
                    a0 += ci * nA;
                    a1 += ci * w;
                } else if (i == 2) {
                    BigInteger nA2 = nA * nA;
                    BigInteger nAw = nA * w;
                    BigInteger w2 = w * w;
                    a0 += ci * nA2;
                    a1 += ci * (nAw << 1);
                    a2 += ci * w2;
                } else {
                    BigInteger nA2 = nA * nA;
                    BigInteger nA3 = nA2 * nA;
                    BigInteger w2 = w * w;
                    BigInteger w3 = w2 * w;
                    a0 += ci * nA3;
                    a1 += ci * (3 * nA2 * w);
                    a2 += ci * (3 * nA * w2);
                    a3 += ci * w3;
                }
            }
            BigInteger b0, b1, b2, b3;
            if (d == 1) {
                b0 = a0;
                b1 = a0 + a1;
                if (b0.Sign > 0 && b1.Sign > 0) return 1;
                if (b0.Sign < 0 && b1.Sign < 0) return -1;
                return 0;
            }
            if (d == 2) {
                // Scaled by 2 to stay integral.
                b0 = a0 << 1;
                b1 = (a0 << 1) + a1;
                b2 = (a0 + a1 + a2) << 1;
                if (b0.Sign > 0 && b1.Sign > 0 && b2.Sign > 0) return 1;
                if (b0.Sign < 0 && b1.Sign < 0 && b2.Sign < 0) return -1;
                return 0;
            }
            // d == 3: scaled by 3 to stay integral.
            b0 = 3 * a0;
            b1 = 3 * a0 + a1;
            b2 = 3 * a0 + (a1 << 1) + a2;
            b3 = 3 * (a0 + a1 + a2 + a3);
            if (b0.Sign > 0 && b1.Sign > 0 && b2.Sign > 0 && b3.Sign > 0) return 1;
            if (b0.Sign < 0 && b1.Sign < 0 && b2.Sign < 0 && b3.Sign < 0) return -1;
            return 0;
        }

        /// <summary>
        /// Exact sign of g(t*) at the unique root t* of primitive square-free s inside (nA/2^sh, nB/2^sh)
        /// where s(nA/2^sh) * s(nB/2^sh) &lt; 0. Guaranteed to terminate.
        /// </summary>
        public static int SignAtRoot(IntPoly s, BigInteger nA, BigInteger nB, int sh, IntPoly g)
        {
            if (g.IsZero) return 0;
            if (g.Degree == 0) return g.C[0].Sign;

            // Exact zero check via GCD.
            IntPoly h = Gcd(s, g);
            if (h.Degree >= 1) {
                int ha = EvalDyadicSign(h, nA, sh);
                int hb = EvalDyadicSign(h, nB, sh);
                if (ha != 0 && hb != 0 && ha * hb < 0)
                    return 0;
            }

            // g(t*) != 0 is guaranteed: refine until Bernstein hull of g on [nA/2^sh, nB/2^sh] has strict sign.
            int sLo = EvalDyadicSign(s, nA, sh);
            BigInteger a = nA, b = nB;
            int shift = sh;
            while (true) {
                int bs = BernsteinSignOnDyadicInterval(g, a, b, shift);
                if (bs != 0)
                    return bs;
                BigInteger mid = a + b;
                int newShift = shift + 1;
                int sMid = EvalDyadicSign(s, mid, newShift);
                if (sMid == 0)
                    return EvalDyadicSign(g, mid, newShift);
                if (sLo * sMid < 0) {
                    a <<= 1;
                    b = mid;
                } else {
                    a = mid;
                    b <<= 1;
                    sLo = sMid;
                }
                shift = newShift;
            }
        }

        /// <summary>Integer floor(sqrt(n)) for n &gt;= 0.</summary>
        static BigInteger IntSqrt(BigInteger n)
        {
            if (n.Sign <= 0) return BigInteger.Zero;
            long bits = ExactPoint3.BitLength(n);
            BigInteger x = BigInteger.One << (int)((bits + 1) >> 1);
            while (true) {
                BigInteger y = (x + n / x) >> 1;
                if (y >= x) return x;
                x = y;
            }
        }

        static IntPoly[] BuildSturmSequence(IntPoly s)
        {
            var seq = new List<IntPoly>(s.Degree + 1);
            seq.Add(s);
            seq.Add(PrimitivePos(s.Derivative()));
            while (seq[seq.Count - 1].Degree > 0) {
                IntPoly rem = PseudoRemPos(seq[seq.Count - 2], seq[seq.Count - 1]);
                if (rem.IsZero) break;
                seq.Add(Negate(PrimitivePos(rem)));
            }
            return seq.ToArray();
        }

        static int SturmVariations(IntPoly[] seq, BigInteger num, int shift)
        {
            int variations = 0;
            int prev = 0;
            for (int i = 0; i < seq.Length; ++i) {
                int s = EvalDyadicSign(seq[i], num, shift);
                if (s == 0) continue;
                if (prev != 0 && s != prev)
                    variations++;
                prev = s;
            }
            return variations;
        }

        static IntPoly DivideOutRationalRoot(IntPoly p, BigInteger num, int shift)
        {
            BigInteger den = BigInteger.One << shift;
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
            IntPoly lin = Linear(-(num / g), den / g); // (den/g)*t - (num/g)
            return PrimitiveCanonical(ExactDiv(p, lin));
        }

        /// <summary>
        /// Isolates all real roots of a primitive square-free integer polynomial s in the open interval (0, 1),
        /// returned in strictly ascending order.
        /// </summary>
        public static List<ExactCcdTime> IsolateRootsInOpenUnitInterval(IntPoly s)
        {
            var result = new List<ExactCcdTime>();
            if (s.Degree < 1)
                return result;

            s = PrimitiveCanonical(s);
            // Strip factor t (root at 0).
            if (s.C[0].IsZero) {
                var shifted = new BigInteger[s.C.Length - 1];
                Array.Copy(s.C, 1, shifted, 0, shifted.Length);
                s = PrimitiveCanonical(new IntPoly(shifted));
            }
            if (s.Degree < 1)
                return result;

            // Strip factor (t - 1) (root at 1).
            if (EvalDyadicSign(s, BigInteger.One, 0) == 0) {
                s = PrimitiveCanonical(ExactDiv(s, Linear(-BigInteger.One, BigInteger.One)));
            }
            if (s.Degree < 1)
                return result;

            // Linear: c0 + c1*t = 0 => t = -c0 / c1 (c1 > 0).
            if (s.Degree == 1) {
                BigInteger n = -s.C[0];
                BigInteger d = s.C[1];
                if (n.Sign > 0 && n < d)
                    result.Add(ExactCcdTime.FromRational(n, d));
                return result;
            }

            // Quadratic: resolve exact rationals immediately if discriminant is a perfect square.
            if (s.Degree == 2) {
                BigInteger a = s.C[2], b = s.C[1], c = s.C[0];
                BigInteger disc = b * b - 4 * a * c;
                if (disc.Sign < 0)
                    return result;
                BigInteger sq = IntSqrt(disc);
                if (sq * sq == disc) {
                    BigInteger twoA = a << 1;
                    BigInteger n1 = -b - sq;
                    BigInteger n2 = -b + sq;
                    if (n1.Sign > 0 && n1 < twoA)
                        result.Add(ExactCcdTime.FromRational(n1, twoA));
                    if (n2 != n1 && n2.Sign > 0 && n2 < twoA)
                        result.Add(ExactCcdTime.FromRational(n2, twoA));
                    return result;
                }
            }

            // General square-free Sturm isolation on (0, 1) (deg 2 irreducible or deg 3).
            IntPoly[] seq = BuildSturmSequence(s);
            int v0 = SturmVariations(seq, BigInteger.Zero, 0);
            int v1 = SturmVariations(seq, BigInteger.One, 0);
            if (v0 - v1 <= 0)
                return result;

            BigInteger hitNum;
            int hitShift;
            bool hitMid = IsolateIterative(s, seq, BigInteger.Zero, BigInteger.One, 0, v0, v1, result, out hitNum, out hitShift);
            if (hitMid) {
                // Divide out the exact rational root discovered at a midpoint and restart cleanly on the lower-degree quotient.
                ExactCcdTime rat = ExactCcdTime.FromRational(hitNum, BigInteger.One << hitShift);
                IntPoly q = DivideOutRationalRoot(s, hitNum, hitShift);
                List<ExactCcdTime> rest = IsolateRootsInOpenUnitInterval(q);
                rest.Add(rat);
                rest.Sort();
                return rest;
            }
            return result;
        }

        readonly struct IsolateFrame
        {
            public readonly BigInteger A;
            public readonly BigInteger B;
            public readonly int Shift;
            public readonly int Va;
            public readonly int Vb;

            public IsolateFrame(BigInteger a, BigInteger b, int shift, int va, int vb)
            {
                A = a;
                B = b;
                Shift = shift;
                Va = va;
                Vb = vb;
            }
        }

        // Iterative Sturm isolation with explicit stack (avoids StackOverflowException on deeply separated roots).
        // Returns true if a midpoint hit an exact root of s (out hitNum, hitShift).
        static bool IsolateIterative(IntPoly s, IntPoly[] seq,
                                     BigInteger a0, BigInteger b0, int shift0, int va0, int vb0,
                                     List<ExactCcdTime> output,
                                     out BigInteger hitNum, out int hitShift)
        {
            hitNum = BigInteger.Zero;
            hitShift = 0;
            var stack = new Stack<IsolateFrame>();
            stack.Push(new IsolateFrame(a0, b0, shift0, va0, vb0));
            while (stack.Count > 0) {
                IsolateFrame f = stack.Pop();
                int count = f.Va - f.Vb;
                if (count <= 0)
                    continue;
                if (count == 1) {
                    output.Add(ExactCcdTime.FromAlgebraic(s, f.A, f.B, f.Shift));
                    continue;
                }
                BigInteger mid = f.A + f.B;
                int newShift = f.Shift + 1;
                if (EvalDyadicSign(s, mid, newShift) == 0) {
                    hitNum = mid;
                    hitShift = newShift;
                    return true;
                }
                int vm = SturmVariations(seq, mid, newShift);
                // Push right first so left is popped first (strictly ascending root order).
                stack.Push(new IsolateFrame(mid, f.B << 1, newShift, vm, f.Vb));
                stack.Push(new IsolateFrame(f.A << 1, mid, newShift, f.Va, vm));
            }
            return false;
        }
    }
}
