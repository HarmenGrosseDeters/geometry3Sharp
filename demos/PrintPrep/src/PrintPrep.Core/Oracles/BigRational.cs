using System.Numerics;

namespace PrintPrep.Core.Oracles;

/// <summary>
/// Minimal independent exact rational arithmetic over BigInteger, used solely by PrintPrep oracles.
/// Shares zero code with geometry3Sharp exact predicates.
/// </summary>
public readonly struct BigRational : IComparable<BigRational>, IEquatable<BigRational>
{
    public static readonly BigRational Zero = new(BigInteger.Zero, BigInteger.One, false);
    public static readonly BigRational One = new(BigInteger.One, BigInteger.One, false);

    public BigInteger Numerator { get; }
    public BigInteger Denominator { get; }

    public int Sign => Numerator.Sign;
    public bool IsZero => Numerator.IsZero;

    public BigRational(BigInteger numerator, BigInteger denominator)
        : this(numerator, denominator, true)
    {
    }

    private BigRational(BigInteger numerator, BigInteger denominator, bool normalize)
    {
        if (denominator.IsZero)
            throw new DivideByZeroException("BigRational denominator cannot be zero.");

        if (!normalize)
        {
            Numerator = numerator;
            Denominator = denominator;
            return;
        }

        if (numerator.IsZero)
        {
            Numerator = BigInteger.Zero;
            Denominator = BigInteger.One;
            return;
        }

        if (denominator.Sign < 0)
        {
            numerator = -numerator;
            denominator = -denominator;
        }

        BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(numerator), denominator);
        Numerator = g.IsOne ? numerator : numerator / g;
        Denominator = g.IsOne ? denominator : denominator / g;
    }

    /// <summary>
    /// Exact conversion of a finite IEEE-754 binary64 value to mantissa * 2^exponent.
    /// </summary>
    public static void DecomposeDouble(double value, out BigInteger mantissa, out int exponent)
    {
        if (!double.IsFinite(value))
            throw new ArgumentOutOfRangeException(nameof(value), "Value must be finite.");

        long bits = BitConverter.DoubleToInt64Bits(value);
        bool negative = (bits & unchecked((long)0x8000_0000_0000_0000)) != 0;
        int rawExp = (int)((bits >> 52) & 0x7FF);
        long rawFrac = bits & 0x000F_FFFF_FFFF_FFFFL;

        if (rawExp == 0 && rawFrac == 0)
        {
            mantissa = BigInteger.Zero;
            exponent = 0;
            return;
        }

        long m;
        int e;
        if (rawExp == 0)
        {
            m = rawFrac;
            e = 1 - 1023 - 52;
        }
        else
        {
            m = (1L << 52) | rawFrac;
            e = rawExp - 1023 - 52;
        }

        // Strip trailing zero bits to keep BigInteger values small.
        int tz = BitOperations.TrailingZeroCount((ulong)m);
        m >>= tz;
        e += tz;

        mantissa = negative ? new BigInteger(-m) : new BigInteger(m);
        exponent = e;
    }

    public static BigRational FromDouble(double value)
    {
        DecomposeDouble(value, out BigInteger m, out int e);
        if (m.IsZero)
            return Zero;
        if (e >= 0)
            return new BigRational(m << e, BigInteger.One, false);
        return new BigRational(m, BigInteger.One << (-e), true);
    }

    public static BigRational Abs(BigRational v) => v.Sign < 0 ? -v : v;

    public static BigRational operator -(BigRational a) => new(-a.Numerator, a.Denominator, false);

    public static BigRational operator +(BigRational a, BigRational b)
    {
        if (a.IsZero) return b;
        if (b.IsZero) return a;
        if (a.Denominator == b.Denominator)
            return new BigRational(a.Numerator + b.Numerator, a.Denominator);
        return new BigRational(a.Numerator * b.Denominator + b.Numerator * a.Denominator, a.Denominator * b.Denominator);
    }

    public static BigRational operator -(BigRational a, BigRational b)
    {
        if (b.IsZero) return a;
        if (a.IsZero) return -b;
        if (a.Denominator == b.Denominator)
            return new BigRational(a.Numerator - b.Numerator, a.Denominator);
        return new BigRational(a.Numerator * b.Denominator - b.Numerator * a.Denominator, a.Denominator * b.Denominator);
    }

    public static BigRational operator *(BigRational a, BigRational b)
    {
        if (a.IsZero || b.IsZero) return Zero;
        return new BigRational(a.Numerator * b.Numerator, a.Denominator * b.Denominator);
    }

    public static BigRational operator /(BigRational a, BigRational b)
    {
        if (b.IsZero)
            throw new DivideByZeroException();
        if (a.IsZero) return Zero;
        return new BigRational(a.Numerator * b.Denominator, a.Denominator * b.Numerator);
    }

    public int CompareTo(BigRational other)
    {
        if (Sign != other.Sign)
            return Sign.CompareTo(other.Sign);
        if (Denominator == other.Denominator)
            return Numerator.CompareTo(other.Numerator);
        return (Numerator * other.Denominator).CompareTo(other.Numerator * Denominator);
    }

    public bool Equals(BigRational other) => Numerator == other.Numerator && Denominator == other.Denominator;
    public override bool Equals(object? obj) => obj is BigRational r && Equals(r);
    public override int GetHashCode() => HashCode.Combine(Numerator, Denominator);

    public static bool operator ==(BigRational a, BigRational b) => a.Equals(b);
    public static bool operator !=(BigRational a, BigRational b) => !a.Equals(b);
    public static bool operator <(BigRational a, BigRational b) => a.CompareTo(b) < 0;
    public static bool operator >(BigRational a, BigRational b) => a.CompareTo(b) > 0;
    public static bool operator <=(BigRational a, BigRational b) => a.CompareTo(b) <= 0;
    public static bool operator >=(BigRational a, BigRational b) => a.CompareTo(b) >= 0;

    /// <summary>
    /// Converts to the nearest finite double without throwing on large intermediate numerator/denominator sizes.
    /// </summary>
    public double ToDouble()
    {
        if (IsZero)
            return 0.0;

        bool neg = Numerator.Sign < 0;
        BigInteger n = BigInteger.Abs(Numerator);
        BigInteger d = Denominator;

        // Compute binary floating-point approximation with 64 bits of precision via integer shift.
        int nBits = (int)n.GetBitLength();
        int dBits = (int)d.GetBitLength();
        int shift = 64 - (nBits - dBits);

        BigInteger scaledNum = shift >= 0 ? n << shift : n;
        BigInteger scaledDen = shift >= 0 ? d : d << (-shift);
        BigInteger q = BigInteger.DivRem(scaledNum, scaledDen, out BigInteger rem);
        if (!rem.IsZero)
        {
            // Round half to even using remainder comparison.
            int cmp = (rem << 1).CompareTo(scaledDen);
            if (cmp > 0 || (cmp == 0 && !q.IsEven))
                q += BigInteger.One;
        }

        double result = (double)q * Math.ScaleB(1.0, -shift);
        return neg ? -result : result;
    }

    public override string ToString() => Denominator.IsOne ? Numerator.ToString() : $"{Numerator}/{Denominator}";
}
