/*******************************************************************************
* Author    :  Angus Johnson                                                   *
* Date      :  12 December 2025                                                *
* Website   :  https://www.angusj.com                                          *
* Copyright :  Angus Johnson 2010-2025                                         *
* Purpose   :  Core structures and functions for the Clipper Library           *
* License   :  https://www.boost.org/LICENSE_1_0.txt                           *
*******************************************************************************/

#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

#if USINGZ
namespace Clipper2ZLib
#else
namespace g3.Clipper2.Vendored
#endif
{
  internal struct Point64
  {
    public long X;
    public long Y;

#if USINGZ
    public long Z;
#endif

    public Point64(Point64 pt)
    {
      X = pt.X;
      Y = pt.Y;
#if USINGZ
      Z = pt.Z;
#endif
    }

    public Point64(Point64 pt, double scale)
    {
      X = (long) Math.Round(pt.X * scale, MidpointRounding.AwayFromZero);
      Y = (long) Math.Round(pt.Y * scale, MidpointRounding.AwayFromZero);
#if USINGZ
      Z = (long) Math.Round(pt.Z * scale, MidpointRounding.AwayFromZero);
#endif
    }
    
    public Point64(long x, long y
#if USINGZ
      , long z = 0
#endif
    ) {
      X = x;
      Y = y;
#if USINGZ
      Z = z;
#endif
    }

    public Point64(double x, double y
#if USINGZ
      , double z = 0.0
#endif
    ) {
      X = (long) Math.Round(x, MidpointRounding.AwayFromZero);
      Y = (long) Math.Round(y, MidpointRounding.AwayFromZero);
#if USINGZ
      Z = (long) Math.Round(z, MidpointRounding.AwayFromZero);
#endif
    }

    public Point64(PointD pt)
    {
      X = (long) Math.Round(pt.x, MidpointRounding.AwayFromZero);
      Y = (long) Math.Round(pt.y, MidpointRounding.AwayFromZero);
#if USINGZ
      Z = pt.z;
#endif
    }

    public Point64(PointD pt, double scale)
    {
      X = (long) Math.Round(pt.x * scale, MidpointRounding.AwayFromZero);
      Y = (long) Math.Round(pt.y * scale, MidpointRounding.AwayFromZero);
#if USINGZ
      Z = pt.z;
#endif
    }

    public static bool operator ==(Point64 lhs, Point64 rhs)
    {
      return lhs.X == rhs.X && lhs.Y == rhs.Y;
    }

    public static bool operator !=(Point64 lhs, Point64 rhs)
    {
      return lhs.X != rhs.X || lhs.Y != rhs.Y;
    }

    public static Point64 operator +(Point64 lhs, Point64 rhs)
    {
      return new Point64(lhs.X + rhs.X, lhs.Y + rhs.Y
#if USINGZ
        , lhs.Z + rhs.Z
#endif
      );
    }

    public static Point64 operator -(Point64 lhs, Point64 rhs)
    {
      return new Point64(lhs.X - rhs.X, lhs.Y - rhs.Y
#if USINGZ
        , lhs.Z - rhs.Z
#endif
      );
    }

    public readonly override string ToString()
    {
      // nb: trailing space
#if USINGZ
      return $"{X},{Y},{Z} ";
#else
      return $"{X},{Y} ";
#endif

    }

    public readonly override bool Equals(object? obj)
    {
      if (obj != null && obj is Point64 p)
        return this == p;
      return false;
    }

    public readonly override int GetHashCode()
    {
      return HashCode.Combine(X, Y); //#599
    }

  }

  internal struct PointD
  {
    public double x;
    public double y;

#if USINGZ
    public long z;
#endif

    public PointD(PointD pt)
    {
      x = pt.x;
      y = pt.y;
#if USINGZ
      z = pt.z;
#endif
    }

    public PointD(Point64 pt)
    {
      x = pt.X;
      y = pt.Y;
#if USINGZ
      z = pt.Z;
#endif
    }

    public PointD(Point64 pt, double scale)
    {
      x = pt.X * scale;
      y = pt.Y * scale;
#if USINGZ
      z = pt.Z;
#endif
    }

    public PointD(PointD pt, double scale)
    {
      x = pt.x * scale;
      y = pt.y * scale;
#if USINGZ
      z = pt.z;
#endif
    }

    public PointD(long x, long y
#if USINGZ
      , long z = 0
#endif
    ) {
      this.x = x;
      this.y = y;
#if USINGZ
      this.z = z;
#endif
    }

    public PointD(double x, double y
#if USINGZ
      , long z = 0
#endif
    ) {
      this.x = x;
      this.y = y;
#if USINGZ
      this.z = z;
#endif
    }

    public readonly string ToString(int precision = 2)
    {
#if USINGZ
      return string.Format($"{{0:F{precision}}},{{1:F{precision}}},{{2:D}}", x,y,z);
#else
      return string.Format($"{{0:F{precision}}},{{1:F{precision}}}", x,y);
#endif
    }

    public static bool operator ==(PointD lhs, PointD rhs)
    {
      return InternalClipper.IsAlmostZero(lhs.x - rhs.x) && 
        InternalClipper.IsAlmostZero(lhs.y - rhs.y);
    }

    public static bool operator !=(PointD lhs, PointD rhs)
    {
      return !InternalClipper.IsAlmostZero(lhs.x - rhs.x) || 
        !InternalClipper.IsAlmostZero(lhs.y - rhs.y);
    }

    public readonly override bool Equals(object? obj)
    {
      if (obj != null && obj is PointD p)
        return this == p;
      return false;
    }

    public void Negate() { x = -x; y = -y; }

    public readonly override int GetHashCode()
    {
      return HashCode.Combine(x, y); //#599
    }

  }

  internal struct Rect64
  {
    public long left;
    public long top;
    public long right;
    public long bottom;

    public Rect64(long l, long t, long r, long b)
    {
      left = l;
      top = t;
      right = r;
      bottom = b;
    }

    public Rect64(bool isValid)
    {
      if (isValid)
      {
        left = 0; top = 0; right = 0; bottom = 0;
      }
      else
      {
        left = long.MaxValue; top = long.MaxValue; 
        right = long.MinValue; bottom = long.MinValue;
      }
    }

    public Rect64(Rect64 rec)
    {
      left = rec.left;
      top = rec.top;
      right = rec.right;
      bottom = rec.bottom;
    }

    public long Width
    { readonly get => right - left;
      set => right = left + value;
    }

    public long Height
    { readonly get => bottom - top;
      set => bottom = top + value;
    }

    public readonly bool IsEmpty()
    {
      return bottom <= top || right <= left;
    }

    public readonly bool IsValid()
    {
      return left < long.MaxValue;
    }

    public readonly Point64 MidPoint()
    {
      return new Point64((left + right) /2, (top + bottom)/2);
    }

    public readonly bool Contains(Point64 pt)
    {
      return pt.X > left && pt.X < right &&
        pt.Y > top && pt.Y < bottom;
    }

    public readonly bool Contains(Rect64 rec)
    {
      return rec.left >= left && rec.right <= right &&
        rec.top >= top && rec.bottom <= bottom;
    }

    public readonly bool Intersects(Rect64 rec)
    {
      return (Math.Max(left, rec.left) <= Math.Min(right, rec.right)) &&
        (Math.Max(top, rec.top) <= Math.Min(bottom, rec.bottom));
    }

    public readonly Path64 AsPath()
    {
      Path64 result = new Path64(4)
      {
        new Point64(left, top),
        new Point64(right, top),
        new Point64(right, bottom),
        new Point64(left, bottom)
      };
      return result;
    }

  }

  internal struct RectD
  {
    public double left;
    public double top;
    public double right;
    public double bottom;

    public RectD(double l, double t, double r, double b)
    {
      left = l;
      top = t;
      right = r;
      bottom = b;
    }

    public RectD(RectD rec)
    {
      left = rec.left;
      top = rec.top;
      right = rec.right;
      bottom = rec.bottom;
    }

    public RectD(bool isValid)
    {
      if (isValid)
      {
        left = 0; top = 0; right = 0; bottom = 0;
      }
      else
      {
        left = double.MaxValue; top = double.MaxValue;
        right = -double.MaxValue; bottom = -double.MaxValue;
      }
    }
    public double Width
    { readonly get => right - left;
      set => right = left + value;
    }

    public double Height
    { readonly get => bottom - top;
      set => bottom = top + value;
    }

    public readonly bool IsEmpty()
    {
      return bottom <= top || right <= left;
    }

    public readonly PointD MidPoint()
    {
      return new PointD((left + right) / 2, (top + bottom) / 2);
    }

    public readonly bool Contains(PointD pt)
    {
      return pt.x > left && pt.x < right &&
        pt.y > top && pt.y < bottom;
    }

    public readonly bool Contains(RectD rec)
    {
      return rec.left >= left && rec.right <= right &&
        rec.top >= top && rec.bottom <= bottom;
    }

    public readonly bool Intersects(RectD rec)
    {
      return (Math.Max(left, rec.left) < Math.Min(right, rec.right)) &&
        (Math.Max(top, rec.top) < Math.Min(bottom, rec.bottom));
    }

    public readonly PathD AsPath()
    {
      PathD result = new PathD(4)
      {
        new PointD(left, top),
        new PointD(right, top),
        new PointD(right, bottom),
        new PointD(left, bottom)
      };
      return result;
    }

  }

  internal class Path64 : List<Point64> 
  {
    public Path64() : base() { }
    public Path64(int capacity = 0) : base(capacity) { }
    public Path64(IEnumerable<Point64> path) : base(path) { }
    public override string ToString()
    {
      return string.Join(", ", this);
    }
  }

  internal class Paths64 : List<Path64>
  {
    public Paths64() : base() { }
    public Paths64(int capacity = 0) : base(capacity) { }
    public Paths64(IEnumerable<Path64> paths) : base(paths) { }
    public override string ToString()
    {
      return string.Join(Environment.NewLine, this);
    }
  }

  internal class PathD : List<PointD>
  {
    public PathD() : base() { }
    public PathD(int capacity = 0) : base(capacity) { }
    public PathD(IEnumerable<PointD> path) : base(path) { }
    public string ToString(int precision = 2)
    {
      return string.Join(", ", ConvertAll(x => x.ToString(precision)));
    }
  }

  internal class PathsD : List<PathD>
  {
    public PathsD() : base() { }
    public PathsD(int capacity = 0) : base(capacity) { }
    public PathsD(IEnumerable<PathD> paths) : base(paths) { }
    public string ToString(int precision = 2)
    {
      return string.Join(Environment.NewLine, ConvertAll(x => x.ToString(precision)));
    }
  }

  // Note: all clipping operations except for Difference are commutative.
  internal enum ClipType
  {
    NoClip,
    Intersection,
    Union,
    Difference,
    Xor
  }

  internal enum PathType
  {
    Subject,
    Clip
  }

  // By far the most widely used filling rules for polygons are EvenOdd
  // and NonZero, sometimes called Alternate and Winding respectively.
  // https://en.wikipedia.org/wiki/Nonzero-rule
  internal enum FillRule
  {
    EvenOdd,
    NonZero,
    Positive,
    Negative
  }

  /// <summary>
  /// Two's complement 192-bit signed integer for exact integer polygon area, intersection determinants,
  /// and geometric predicates without floating-point cancellation across both netstandard2.0 and net10.0.
  /// </summary>
  internal readonly struct Int192 : IComparable<Int192>, IEquatable<Int192>
  {
    public readonly ulong W0;
    public readonly ulong W1;
    public readonly long W2;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Int192(ulong w0, ulong w1, long w2)
    {
      W0 = w0;
      W1 = w1;
      W2 = w2;
    }

    public static Int192 Zero => default;

    public bool IsZero => (W0 | W1 | (ulong) W2) == 0;

    public int Sign => W2 < 0 ? -1 : ((W0 | W1 | (ulong) W2) == 0 ? 0 : 1);

    public bool FitsUInt128 => W2 == 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static explicit operator Int192(long value)
    {
      return value < 0
        ? new Int192((ulong) value, ulong.MaxValue, -1L)
        : new Int192((ulong) value, 0UL, 0L);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Int192 Abs() => W2 < 0 ? -this : this;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Int192 ShiftLeft1()
    {
      return new Int192(
        W0 << 1,
        (W1 << 1) | (W0 >> 63),
        unchecked((W2 << 1) | (long) (W1 >> 63)));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Int192 operator +(Int192 a, Int192 b)
    {
      ulong w0 = unchecked(a.W0 + b.W0);
      ulong c0 = w0 < a.W0 ? 1UL : 0UL;
      ulong s1 = unchecked(a.W1 + b.W1);
      ulong c1a = s1 < a.W1 ? 1UL : 0UL;
      ulong w1 = unchecked(s1 + c0);
      ulong c1 = c1a + (w1 < s1 ? 1UL : 0UL);
      long w2 = unchecked(a.W2 + b.W2 + (long) c1);
      return new Int192(w0, w1, w2);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Int192 operator -(Int192 a)
    {
      ulong w0 = unchecked(~a.W0 + 1UL);
      ulong c0 = w0 == 0 ? 1UL : 0UL;
      ulong w1 = unchecked(~a.W1 + c0);
      ulong c1 = (w1 == 0 && c0 == 1UL) ? 1UL : 0UL;
      long w2 = unchecked(~a.W2 + (long) c1);
      return new Int192(w0, w1, w2);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Int192 operator -(Int192 a, Int192 b)
    {
      ulong w0 = unchecked(a.W0 - b.W0);
      ulong br0 = a.W0 < b.W0 ? 1UL : 0UL;
      ulong d1 = unchecked(a.W1 - b.W1);
      ulong br1a = a.W1 < b.W1 ? 1UL : 0UL;
      ulong w1 = unchecked(d1 - br0);
      ulong br1 = br1a + (d1 < br0 ? 1UL : 0UL);
      long w2 = unchecked(a.W2 - b.W2 - (long) br1);
      return new Int192(w0, w1, w2);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool operator ==(Int192 a, Int192 b) => a.Equals(b);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool operator !=(Int192 a, Int192 b) => !a.Equals(b);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool operator <(Int192 a, Int192 b) => a.CompareTo(b) < 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool operator >(Int192 a, Int192 b) => a.CompareTo(b) > 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool operator <=(Int192 a, Int192 b) => a.CompareTo(b) <= 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool operator >=(Int192 a, Int192 b) => a.CompareTo(b) >= 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int CompareTo(Int192 other)
    {
      if (W2 != other.W2) return W2.CompareTo(other.W2);
      if (W1 != other.W1) return W1.CompareTo(other.W1);
      return W0.CompareTo(other.W0);
    }

    public bool Equals(Int192 other) => W0 == other.W0 && W1 == other.W1 && W2 == other.W2;

    public override bool Equals(object? obj) => obj is Int192 other && Equals(other);

    public override int GetHashCode()
    {
      unchecked
      {
        int h = W0.GetHashCode();
        h = (h * 397) ^ W1.GetHashCode();
        h = (h * 397) ^ W2.GetHashCode();
        return h;
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Int192 MulSigned(long a, long b)
    {
      if (a == 0 || b == 0) return Zero;
      ulong ua = a < 0 ? unchecked((ulong) (-a)) : (ulong) a;
      ulong ub = b < 0 ? unchecked((ulong) (-b)) : (ulong) b;
      InternalClipper.UInt128Struct prod = InternalClipper.MultiplyUInt64(ua, ub);
      Int192 res = new Int192(prod.lo64, prod.hi64, 0L);
      return (a < 0) ^ (b < 0) ? -res : res;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Int192 MulDiffSigned(long a1, long a2, long b1, long b2)
    {
      if (a1 == a2 || b1 == b2) return Zero;
      bool negA = a1 < a2;
      ulong absA = negA ? unchecked((ulong) a2 - (ulong) a1) : unchecked((ulong) a1 - (ulong) a2);
      bool negB = b1 < b2;
      ulong absB = negB ? unchecked((ulong) b2 - (ulong) b1) : unchecked((ulong) b1 - (ulong) b2);
      InternalClipper.UInt128Struct prod = InternalClipper.MultiplyUInt64(absA, absB);
      Int192 res = new Int192(prod.lo64, prod.hi64, 0L);
      return (negA ^ negB) ? -res : res;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Int192 CrossDiff(Point64 a1, Point64 a2, Point64 b1, Point64 b2)
    {
      return MulDiffSigned(a2.X, a1.X, b2.Y, b1.Y)
           - MulDiffSigned(a2.Y, a1.Y, b2.X, b1.X);
    }

    public BigInteger ToBigInteger()
    {
      byte[] bytes = new byte[25];
      WriteUInt64LE(bytes, 0, W0);
      WriteUInt64LE(bytes, 8, W1);
      WriteUInt64LE(bytes, 16, unchecked((ulong) W2));
      bytes[24] = W2 < 0 ? (byte) 0xFF : (byte) 0x00;
      return new BigInteger(bytes);
    }

    private static void WriteUInt64LE(byte[] dst, int offset, ulong v)
    {
      for (int i = 0; i < 8; ++i)
        dst[offset + i] = (byte) (v >> (i * 8));
    }
  }

  internal static class InternalClipper
  {
    internal const long MaxInt64 = 9223372036854775807;
    internal const long MaxCoord = MaxInt64 / 4;
    internal const double max_coord = MaxCoord;
    internal const double min_coord = -MaxCoord;
    internal const long Invalid64 = MaxInt64;

    internal const double floatingPointTolerance = 1E-12;
    internal const double defaultMinimumEdgeLength = 0.1;

    private static readonly string
      precision_range_error = "Error: Precision is out of range.";

    public static double CrossProduct(Point64 pt1, Point64 pt2, Point64 pt3)
    {
      // typecast to double to avoid potential int overflow
      return ((double) (pt2.X - pt1.X) * (pt3.Y - pt2.Y) -
              (double) (pt2.Y - pt1.Y) * (pt3.X - pt2.X));
    }

    public static int CrossProductSign(Point64 pt1, Point64 pt2, Point64 pt3)
    {
      long a = pt2.X - pt1.X;
      long b = pt3.Y - pt2.Y;
      long c = pt2.Y - pt1.Y;
      long d = pt3.X - pt2.X;
      UInt128Struct ab = MultiplyUInt64((ulong) Math.Abs(a), (ulong) Math.Abs(b));
      UInt128Struct cd = MultiplyUInt64((ulong) Math.Abs(c), (ulong) Math.Abs(d));
      int signAB = TriSign(a) * TriSign(b);
      int signCD = TriSign(c) * TriSign(d);

      if (signAB == signCD)
      {
        int result;
        if (ab.hi64 == cd.hi64)
        {
          if (ab.lo64 == cd.lo64) return 0;
          result = (ab.lo64 > cd.lo64) ? 1 : -1;
        }
        else result = (ab.hi64 > cd.hi64) ? 1 : -1;
        return (signAB > 0) ? result : -result;
      }
      return (signAB > signCD) ? 1 : -1;
    }

#if USINGZ
    public static Path64 SetZ(Path64 path, long Z)
    {
      Path64 result = new Path64(path.Count);
      foreach (Point64 pt in path) result.Add(new Point64(pt.X, pt.Y, Z));
      return result;
    }
#endif

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static void CheckPrecision(int precision)
    {
      if (precision < -8 || precision > 8)
        throw new Exception(precision_range_error);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool IsAlmostZero(double value)
    {
      return (Math.Abs(value) <= floatingPointTolerance);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static int TriSign(long x) // returns 0, 1 or -1
    {
      return (x < 0) ? -1 : (x > 0) ? 1 : 0;
    }

    public struct UInt128Struct
    {
      public ulong lo64;
      public ulong hi64;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static UInt128Struct MultiplyUInt64(ulong a, ulong b) // #834,#835
    {
      ulong x1 = (a & 0xFFFFFFFF) * (b & 0xFFFFFFFF);
      ulong x2 = (a >> 32) * (b & 0xFFFFFFFF) + (x1 >> 32);
      ulong x3 = (a & 0xFFFFFFFF) * (b >> 32) + (x2 & 0xFFFFFFFF);
      UInt128Struct result; 
      result.lo64 = (x3 & 0xFFFFFFFF) << 32 | (x1 & 0xFFFFFFFF);
      result.hi64 = (a >> 32) * (b >> 32) + (x2 >> 32) + (x3 >> 32);
      return result;
    }

    // returns true if (and only if) a * b == c * d
    internal static bool ProductsAreEqual(long a, long b, long c, long d)
    {
      // nb: unsigned values will be needed for CalcOverflowCarry()
      ulong absA = (ulong) Math.Abs(a);
      ulong absB = (ulong) Math.Abs(b);
      ulong absC = (ulong) Math.Abs(c);
      ulong absD = (ulong) Math.Abs(d);

      UInt128Struct mul_ab = MultiplyUInt64(absA, absB);
      UInt128Struct mul_cd = MultiplyUInt64(absC, absD);

      // nb: it's important to differentiate 0 values here from other values
      int sign_ab = TriSign(a) * TriSign(b);
      int sign_cd = TriSign(c) * TriSign(d);

      return mul_ab.lo64 == mul_cd.lo64 && mul_ab.hi64 == mul_cd.hi64 && sign_ab == sign_cd;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool IsCollinear(Point64 pt1, Point64 sharedPt, Point64 pt2)
    {
      long a = sharedPt.X - pt1.X;
      long b = pt2.Y - sharedPt.Y;
      long c = sharedPt.Y - pt1.Y;
      long d = pt2.X - sharedPt.X;
      // When checking for collinearity with very large coordinate values
      // then ProductsAreEqual is more accurate than using CrossProduct.
      return ProductsAreEqual(a, b, c, d);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static double DotProduct(Point64 pt1, Point64 pt2, Point64 pt3)
    {
      // typecast to double to avoid potential int overflow
      return ((double) (pt2.X - pt1.X) * (pt3.X - pt2.X) +
              (double) (pt2.Y - pt1.Y) * (pt3.Y - pt2.Y));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static double CrossProduct(PointD vec1, PointD vec2)
    {
      return (vec1.y * vec2.x - vec2.y * vec1.x);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static double DotProduct(PointD vec1, PointD vec2)
    {
      return (vec1.x * vec2.x + vec1.y * vec2.y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static long CheckCastInt64(double val)
    {
      if ((val >= max_coord) || (val <= min_coord)) return Invalid64;
      return (long)Math.Round(val, MidpointRounding.AwayFromZero);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static int HighestBit64(ulong v)
    {
      int r = 0;
      if ((v >> 32) != 0) { v >>= 32; r += 32; }
      if ((v >> 16) != 0) { v >>= 16; r += 16; }
      if ((v >> 8) != 0) { v >>= 8; r += 8; }
      if ((v >> 4) != 0) { v >>= 4; r += 4; }
      if ((v >> 2) != 0) { v >>= 2; r += 2; }
      if ((v >> 1) != 0) { r += 1; }
      return r;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static long RoundAddQuotRemToEven(long origin, ulong q, ulong rem, ulong den, bool neg)
    {
      long baseVal = neg ? unchecked(origin - (long) q) : unchecked(origin + (long) q);
      ulong half = den >> 1;
      int cmp = (den & 1UL) == 0
        ? rem.CompareTo(half)
        : (rem <= half ? -1 : 1);
      if (cmp > 0 || (cmp == 0 && (baseVal & 1L) != 0))
        return neg ? unchecked(baseVal - 1L) : unchecked(baseVal + 1L);
      return baseVal;
    }

    internal static long RoundAddMulDivToEven(long origin, long a1, long a2, long b1, long b2, long d1, long d2)
    {
      if (a1 == a2 || b1 == b2) return origin;
      bool neg = (a1 < a2) ^ (b1 < b2) ^ (d1 < d2);
      if (d1 == d2) return ((a1 < a2) ^ (b1 < b2)) ? long.MinValue : long.MaxValue;
      ulong ua = a1 < a2 ? unchecked((ulong) a2 - (ulong) a1) : unchecked((ulong) a1 - (ulong) a2);
      ulong ub = b1 < b2 ? unchecked((ulong) b2 - (ulong) b1) : unchecked((ulong) b1 - (ulong) b2);
      ulong uDen = d1 < d2 ? unchecked((ulong) d2 - (ulong) d1) : unchecked((ulong) d1 - (ulong) d2);
      const ulong MaxFilterInt = 1UL << 52;
      if ((ua | ub | uDen) <= MaxFilterInt && origin >= -(1L << 62) && origin <= (1L << 62))
      {
        double q = ((double) ua * (double) ub) / (double) uDen;
        if (q < 2251799813685248.0) // 2^51
        {
          double k = Math.Round(q);
          double err = 4.4408920985006262e-16 * q; // 4 * 2^-53 * q
          if (Math.Abs(q - k) + err < 0.49999999999999645) // 0.5 - 2^-48
          {
            long ki = (long) k;
            return neg ? unchecked(origin - ki) : unchecked(origin + ki);
          }
        }
      }
      ulong maxSafeQ = neg
        ? unchecked((ulong) origin - (ulong) long.MinValue)
        : unchecked((ulong) long.MaxValue - (ulong) origin);
#if NET7_0_OR_GREATER
      UInt128 prod128 = (UInt128) ua * (UInt128) ub;
      (UInt128 q128, UInt128 rem128) = UInt128.DivRem(prod128, (UInt128) uDen);
      if (q128 < (UInt128) maxSafeQ)
        return RoundAddQuotRemToEven(origin, (ulong) q128, (ulong) rem128, uDen, neg);
#endif
      UInt128Struct prod = MultiplyUInt64(ua, ub);
      if (prod.hi64 == 0)
      {
        ulong q = prod.lo64 / uDen;
        if (q < maxSafeQ)
        {
          ulong rem = prod.lo64 % uDen;
          return RoundAddQuotRemToEven(origin, q, rem, uDen, neg);
        }
      }
      else if (prod.hi64 < uDen)
      {
        ulong rem = prod.hi64;
        ulong lo = prod.lo64;
        ulong q = 0;
        for (int i = 0; i < 64; ++i)
        {
          bool carryOut = (rem >> 63) != 0;
          rem = (rem << 1) | (lo >> 63);
          lo <<= 1;
          q <<= 1;
          if (carryOut || rem >= uDen)
          {
            rem = unchecked(rem - uDen);
            q |= 1UL;
          }
        }
        if (q < maxSafeQ)
          return RoundAddQuotRemToEven(origin, q, rem, uDen, neg);
      }
      BigInteger bigNum = (BigInteger) ua * (BigInteger) ub;
      if (neg) bigNum = -bigNum;
      BigInteger bigDen = (BigInteger) uDen;
      BigInteger fullNum = (BigInteger) origin * bigDen + bigNum;
      BigInteger bigQ = BigInteger.DivRem(fullNum, bigDen, out BigInteger bigRem);
      BigInteger twiceAbsRem = BigInteger.Abs(bigRem) << 1;
      int cmp = twiceAbsRem.CompareTo(bigDen);
      if (cmp > 0 || (cmp == 0 && !bigQ.IsEven))
        bigQ += bigRem.Sign;
      if (bigQ > long.MaxValue) return long.MaxValue;
      if (bigQ < long.MinValue) return long.MinValue;
      return (long) bigQ;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static long TopX(long botX, long botY, long topX, long topY, double dx, long currentY)
    {
      if ((currentY == topY) || (topX == botX)) return topX;
      if (currentY == botY) return botX;
      if (topY == botY) return ((topX > botX) ^ (currentY < botY)) ? long.MinValue : long.MaxValue;
      const long Bias = 1L << 51;
      const ulong Mask = ~((1UL << 52) - 1UL);
      if (((unchecked((ulong) (botX + Bias)) |
            unchecked((ulong) (botY + Bias)) |
            unchecked((ulong) (topX + Bias)) |
            unchecked((ulong) (topY + Bias)) |
            unchecked((ulong) (currentY + Bias))) & Mask) == 0UL)
      {
        double off = dx * (double) (currentY - botY);
        double absOff = Math.Abs(off);
        if (absOff < 2251799813685248.0) // 2^51
        {
          double k = Math.Round(off);
          double err = 4.4408920985006262e-16 * absOff; // 4 * 2^-53 * |off|
          if (Math.Abs(off - k) + err < 0.49999999999999645) // 0.5 - 2^-48
            return unchecked(botX + (long) k);
        }
      }
      return RoundAddMulDivToEven(botX, topX, botX, currentY, botY, topY, botY);
    }

    internal static long RoundAddMulDiv192ToEven(long origin, Int192 numPos, long endVal, long startVal, Int192 denPos)
    {
      if (endVal == startVal || numPos.IsZero) return origin;
      bool neg = endVal < startVal;
      ulong absD = neg ? unchecked((ulong) startVal - (ulong) endVal) : unchecked((ulong) endVal - (ulong) startVal);
      if (numPos.W2 == 0 && numPos.W1 == 0 && denPos.W2 == 0 && denPos.W1 == 0)
      {
        ulong n0 = numPos.W0;
        ulong d0 = denPos.W0;
#if NET7_0_OR_GREATER
        UInt128 prod128 = (UInt128) n0 * (UInt128) absD;
        (UInt128 q128, UInt128 rem128) = UInt128.DivRem(prod128, (UInt128) d0);
        if (q128 <= (UInt128) ulong.MaxValue)
          return RoundAddQuotRemToEven(origin, (ulong) q128, (ulong) rem128, d0, neg);
#endif
        UInt128Struct prod = MultiplyUInt64(n0, absD);
        if (prod.hi64 == 0)
          return RoundAddQuotRemToEven(origin, prod.lo64 / d0, prod.lo64 % d0, d0, neg);
        ulong rem64 = prod.hi64;
        ulong lo64 = prod.lo64;
        ulong q64 = 0;
        for (int i = 0; i < 64; ++i)
        {
          bool carryOut = (rem64 >> 63) != 0;
          rem64 = (rem64 << 1) | (lo64 >> 63);
          lo64 <<= 1;
          q64 <<= 1;
          if (carryOut || rem64 >= d0)
          {
            rem64 = unchecked(rem64 - d0);
            q64 |= 1UL;
          }
        }
        return RoundAddQuotRemToEven(origin, q64, rem64, d0, neg);
      }

      int bit = HighestBit64(absD);
      Int192 rem = Int192.Zero;
      ulong q = 0;
      for (int k = bit; k >= 0; --k)
      {
        q <<= 1;
        rem = rem.ShiftLeft1();
        if (((absD >> k) & 1UL) != 0)
          rem += numPos;
        if (rem >= denPos)
        {
          rem -= denPos;
          q |= 1UL;
          if (rem >= denPos)
          {
            rem -= denPos;
            q += 1UL;
          }
        }
      }
      long baseVal = neg ? unchecked(origin - (long) q) : unchecked(origin + (long) q);
      int cmp = rem.ShiftLeft1().CompareTo(denPos);
      if (cmp > 0 || (cmp == 0 && (baseVal & 1L) != 0))
        return neg ? unchecked(baseVal - 1L) : unchecked(baseVal + 1L);
      return baseVal;
    }

    public static Int192 ExactTwiceAreaTriangle(Point64 pt1, Point64 pt2, Point64 pt3)
    {
      return Int192.CrossDiff(pt1, pt2, pt1, pt3);
    }

    public static Int192 ExactTwiceArea(Path64 path)
    {
      int n = path.Count;
      if (n < 3) return Int192.Zero;
      Point64 o = path[0];
      Int192 twice = Int192.Zero;
      for (int i = 1; i < n - 1; ++i)
        twice += Int192.CrossDiff(o, path[i], o, path[i + 1]);
      return twice;
    }

    internal static bool PerpendicDistFromLineSqrdGreaterThanOne(Point64 pt, Point64 line1, Point64 line2)
    {
      if (line1.X == line2.X && line1.Y == line2.Y) return false;
      ulong absC = line2.X < line1.X ? unchecked((ulong) line1.X - (ulong) line2.X) : unchecked((ulong) line2.X - (ulong) line1.X);
      ulong absD = line2.Y < line1.Y ? unchecked((ulong) line1.Y - (ulong) line2.Y) : unchecked((ulong) line2.Y - (ulong) line1.Y);
      UInt128Struct c2 = MultiplyUInt64(absC, absC);
      UInt128Struct d2 = MultiplyUInt64(absD, absD);
      Int192 lenSq = new Int192(c2.lo64, c2.hi64, 0L) + new Int192(d2.lo64, d2.hi64, 0L);

      Int192 absCross = Int192.CrossDiff(line1, pt, line1, line2).Abs();
      if (absCross.W2 != 0 || absCross.W1 >= 2) return true;
      if (absCross.W1 == 0)
      {
        UInt128Struct crossSq = MultiplyUInt64(absCross.W0, absCross.W0);
        return new Int192(crossSq.lo64, crossSq.hi64, 0L) > lenSq;
      }
      UInt128Struct loSq = MultiplyUInt64(absCross.W0, absCross.W0);
      ulong addMid = absCross.W0 << 1;
      ulong mid = unchecked(loSq.hi64 + addMid);
      ulong carry = mid < loSq.hi64 ? 1UL : 0UL;
      long w2 = 1L + (long) (absCross.W0 >> 63) + (long) carry;
      return new Int192(loSq.lo64, mid, w2) > lenSq;
    }

    // GetLineIntersectPt - a 'true' result is non-parallel. The 'ip' will also
    // be constrained to seg1. However, it's possible that 'ip' won't be inside
    // seg2, even when 'ip' hasn't been constrained (ie 'ip' is inside seg1).

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool GetLineIntersectPt(Point64 seg1a,
      Point64 seg1b, Point64 seg2a, Point64 seg2b, out Point64 ip)
    {
      // geometry3Sharp change (port of PolyClipping/Clipper2 f774daf, BSL-1.0): the segments are evaluated from their
      // bottom end, as the sweep does, so that a shared edge rounds to the same point whichever way round it is given;
      // exact 128/192-bit rational interpolation avoids floating-point cancellation on steep or nearly parallel edges.
      bool rev1 = seg1b.Y > seg1a.Y || (seg1b.Y == seg1a.Y && seg1b.X < seg1a.X);
      bool rev2 = seg2b.Y > seg2a.Y || (seg2b.Y == seg2a.Y && seg2b.X < seg2a.X);
      Point64 ln1a = rev1 ? seg1b : seg1a, ln1b = rev1 ? seg1a : seg1b;
      Point64 ln2a = rev2 ? seg2b : seg2a, ln2b = rev2 ? seg2a : seg2b;
      const long Bias = 1L << 51;
      const ulong Mask = ~((1UL << 52) - 1UL);
      if (((unchecked((ulong) (ln1a.X + Bias)) | unchecked((ulong) (ln1a.Y + Bias)) |
            unchecked((ulong) (ln1b.X + Bias)) | unchecked((ulong) (ln1b.Y + Bias)) |
            unchecked((ulong) (ln2a.X + Bias)) | unchecked((ulong) (ln2a.Y + Bias)) |
            unchecked((ulong) (ln2b.X + Bias)) | unchecked((ulong) (ln2b.Y + Bias))) & Mask) == 0UL)
      {
        const double FourU = 4.4408920985006262e-16; // 4 * 2^-53 = 2^-51
        double dy1 = (double) (ln1b.Y - ln1a.Y);
        double dx1 = (double) (ln1b.X - ln1a.X);
        double dy2 = (double) (ln2b.Y - ln2a.Y);
        double dx2 = (double) (ln2b.X - ln2a.X);
        double p1 = dy1 * dx2;
        double p2 = dy2 * dx1;
        double detD = p1 - p2;
        double errDet = FourU * (Math.Abs(p1) + Math.Abs(p2));
        if (Math.Abs(detD) > errDet * 1.0625)
        {
          double rx = (double) (ln1a.X - ln2a.X);
          double ry = (double) (ln1a.Y - ln2a.Y);
          double n1 = rx * dy2;
          double n2 = ry * dx2;
          double numTD = n1 - n2;
          double errNum = FourU * (Math.Abs(n1) + Math.Abs(n2));
          if (detD < 0.0) { detD = -detD; numTD = -numTD; }

          double errNumPad = errNum * 1.0625;
          double errDetPad = errDet * 1.0625;
          if (numTD < -errNumPad)
          {
            ip = ln1a;
            return true;
          }
          if (numTD - errNumPad > detD + errDetPad)
          {
            ip = ln1b;
            return true;
          }
          if (numTD > errNumPad && numTD + errNumPad < detD - errDetPad)
          {
            double t = numTD / detD;
            double errT = ((errNum + errDet) / (detD - errDet) + FourU) * 1.0625;
            double ox = t * dx1;
            double oy = t * dy1;
            if (Math.Abs(ox) < 2251799813685248.0 && Math.Abs(oy) < 2251799813685248.0) // 2^51
            {
              double kx = Math.Round(ox);
              double ky = Math.Round(oy);
              double errX = (errT + FourU) * Math.Abs(dx1);
              double errY = (errT + FourU) * Math.Abs(dy1);
              if (Math.Abs(ox - kx) + errX < 0.49999999999999645 &&
                  Math.Abs(oy - ky) + errY < 0.49999999999999645)
              {
                ip = new Point64(unchecked(ln1a.X + (long) kx), unchecked(ln1a.Y + (long) ky));
                return true;
              }
            }
          }
        }
      }

      Int192 det = Int192.MulDiffSigned(ln1b.Y, ln1a.Y, ln2b.X, ln2a.X)
                 - Int192.MulDiffSigned(ln2b.Y, ln2a.Y, ln1b.X, ln1a.X);
      if (det.IsZero)
      {
        ip = new Point64();
        return false;
      }

      Int192 numT = Int192.MulDiffSigned(ln1a.X, ln2a.X, ln2b.Y, ln2a.Y)
                  - Int192.MulDiffSigned(ln1a.Y, ln2a.Y, ln2b.X, ln2a.X);
      if (det.W2 < 0)
      {
        det = -det;
        numT = -numT;
      }

      if (numT.W2 < 0 || numT.IsZero) ip = ln1a;
      else if (numT >= det) ip = ln1b;
      else
      {
        ip = new Point64();
        ip.X = RoundAddMulDiv192ToEven(ln1a.X, numT, ln1b.X, ln1a.X, det);
        ip.Y = RoundAddMulDiv192ToEven(ln1a.Y, numT, ln1b.Y, ln1a.Y, det);
#if USINGZ
        ip.Z = 0;
#endif
      }
      return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool GetLineIntersectPt(PointD ln1a,
      PointD ln1b, PointD ln2a, PointD ln2b, out PointD ip)
    {
      double dy1 = (ln1b.y - ln1a.y);
      double dx1 = (ln1b.x - ln1a.x);
      double dy2 = (ln2b.y - ln2a.y);
      double dx2 = (ln2b.x - ln2a.x);
      double det = dy1 * dx2 - dy2 * dx1;
      if (det == 0.0)
      {
        ip = new PointD();
        return false;
      }

      double t = ((ln1a.x - ln2a.x) * dy2 - (ln1a.y - ln2a.y) * dx2) / det;
      if (t <= 0.0) ip = ln1a;
      else if (t >= 1.0) ip = ln1b;
      else
      {
        // avoid using constructor (and rounding too) as they affect performance //664
        ip.x = (ln1a.x + t * dx1);
        ip.y = (ln1a.y + t * dy1);
#if USINGZ
        ip.z = 0;
#endif
      }
      return true;
    }

    internal static bool SegsIntersect(Point64 seg1a,
      Point64 seg1b, Point64 seg2a, Point64 seg2b, bool inclusive = false)
    {
      const long Bias = 1L << 51;
      const ulong Mask = ~((1UL << 52) - 1UL);
      if (((unchecked((ulong) (seg1a.X + Bias)) | unchecked((ulong) (seg1a.Y + Bias)) |
            unchecked((ulong) (seg1b.X + Bias)) | unchecked((ulong) (seg1b.Y + Bias)) |
            unchecked((ulong) (seg2a.X + Bias)) | unchecked((ulong) (seg2a.Y + Bias)) |
            unchecked((ulong) (seg2b.X + Bias)) | unchecked((ulong) (seg2b.Y + Bias))) & Mask) == 0UL)
      {
        const double FourU = 4.4408920985006262e-16; // 4 * 2^-53 = 2^-51
        double dy1 = (double) (seg1b.Y - seg1a.Y);
        double dx1 = (double) (seg1b.X - seg1a.X);
        double dy2 = (double) (seg2b.Y - seg2a.Y);
        double dx2 = (double) (seg2b.X - seg2a.X);
        double p1 = dy1 * dx2;
        double p2 = dy2 * dx1;
        double cpD = p1 - p2;
        double errCp = FourU * (Math.Abs(p1) + Math.Abs(p2)) * 1.0625;
        if (Math.Abs(cpD) > errCp)
        {
          double rx = (double) (seg1a.X - seg2a.X);
          double ry = (double) (seg1a.Y - seg2a.Y);
          double t1 = rx * dy2;
          double t2 = ry * dx2;
          double tD = t1 - t2;
          double errT = FourU * (Math.Abs(t1) + Math.Abs(t2)) * 1.0625;
          bool flip = cpD < 0.0;
          if (flip) { cpD = -cpD; tD = -tD; }
          if (tD < -errT || tD - errT > cpD + errCp) return false;
          if (tD > errT && tD + errT < cpD - errCp)
          {
            double u1 = rx * dy1;
            double u2 = ry * dx1;
            double uD = flip ? u2 - u1 : u1 - u2;
            double errU = FourU * (Math.Abs(u1) + Math.Abs(u2)) * 1.0625;
            if (uD < -errU || uD - errU > cpD + errCp) return false;
            if (uD > errU && uD + errU < cpD - errCp) return true;
          }
        }
      }

      Int192 cp = Int192.MulDiffSigned(seg1b.Y, seg1a.Y, seg2b.X, seg2a.X)
                - Int192.MulDiffSigned(seg2b.Y, seg2a.Y, seg1b.X, seg1a.X);
      if (cp.IsZero) return false; // ie parallel segments

      Int192 t = Int192.MulDiffSigned(seg1a.X, seg2a.X, seg2b.Y, seg2a.Y)
               - Int192.MulDiffSigned(seg1a.Y, seg2a.Y, seg2b.X, seg2a.X);
      int tSign = t.Sign;
      int cpSign = cp.Sign;
      if (inclusive)
      {
        //result **includes** segments that touch at an end point
        if (tSign == 0) return true;
        if (tSign > 0)
        {
          if (cpSign < 0 || t > cp) return false;
        }
        else if (cpSign > 0 || t < cp) return false; // false when t more neg. than cp

        Int192 u = Int192.MulDiffSigned(seg1a.X, seg2a.X, seg1b.Y, seg1a.Y)
                 - Int192.MulDiffSigned(seg1a.Y, seg2a.Y, seg1b.X, seg1a.X);
        int uSign = u.Sign;
        if (uSign == 0) return true;
        if (uSign > 0) return (cpSign > 0 && u <= cp);
        else return (cpSign < 0 && u >= cp);        // true when u less neg. than cp
      }
      else
      {
        //result **excludes** segments that touch at an end point
        if (tSign == 0) return false;
        if (tSign > 0)
        {
          if (cpSign < 0 || t >= cp) return false;
        }
        else if (cpSign > 0 || t <= cp) return false; // false when t more neg. than cp

        Int192 u = Int192.MulDiffSigned(seg1a.X, seg2a.X, seg1b.Y, seg1a.Y)
                 - Int192.MulDiffSigned(seg1a.Y, seg2a.Y, seg1b.X, seg1a.X);
        int uSign = u.Sign;
        if (uSign == 0) return false;
        if (uSign > 0) return (cpSign > 0 && u < cp);
        else return (cpSign < 0 && u > cp); // true when u less neg. than cp
      }
    }

    public static Rect64 GetBounds(Path64 path)
    {
      if (path.Count == 0) return new Rect64();
      Rect64 result = Clipper.InvalidRect64;
      foreach (Point64 pt in path)
      {
        if (pt.X < result.left) result.left = pt.X;
        if (pt.X > result.right) result.right = pt.X;
        if (pt.Y < result.top) result.top = pt.Y;
        if (pt.Y > result.bottom) result.bottom = pt.Y;
      }
      return result;
    }

    public static Point64 GetClosestPtOnSegment(Point64 offPt,
    Point64 seg1, Point64 seg2)
    {
      if (seg1.X == seg2.X && seg1.Y == seg2.Y) return seg1;
      double dx = (seg2.X - seg1.X);
      double dy = (seg2.Y - seg1.Y);
      double q = ((offPt.X - seg1.X) * dx +
        (offPt.Y - seg1.Y) * dy) / ((dx*dx) + (dy*dy));
      if (q < 0) q = 0; else if (q > 1) q = 1;
      return new Point64(
        // use MidpointRounding.ToEven in order to explicitly match the nearbyint behaviour on the C++ side
        seg1.X + Math.Round(q * dx, MidpointRounding.ToEven),
        seg1.Y + Math.Round(q * dy, MidpointRounding.ToEven)
      );
    }

    public static PointInPolygonResult PointInPolygon(Point64 pt, Path64 polygon)
    {
      int len = polygon.Count, start = 0;
      if (len < 3) return PointInPolygonResult.IsOutside;

      while (start < len && polygon[start].Y == pt.Y) start++;
      if (start == len) return PointInPolygonResult.IsOutside;

      bool isAbove = polygon[start].Y < pt.Y, startingAbove = isAbove;
      int val = 0, i = start + 1, end = len;
      while (true)
      {
        if (i == end)
        {
          if (end == 0 || start == 0) break;  
          end = start;
          i = 0;
        }
        
        if (isAbove)
        {
          while (i < end && polygon[i].Y < pt.Y) i++;
        }
        else
        {
          while (i < end && polygon[i].Y > pt.Y) i++;
        }

        if (i == end) continue;

        Point64 curr = polygon[i], prev;
        if (i > 0) prev = polygon[i - 1];
        else prev = polygon[len - 1];

        if (curr.Y == pt.Y)
        {
          if (curr.X == pt.X || (curr.Y == prev.Y &&
            ((pt.X < prev.X) != (pt.X < curr.X))))
            return PointInPolygonResult.IsOn;
          i++;
          if (i == start) break;
          continue;
        }

        if (pt.X < curr.X && pt.X < prev.X)
        {
          // we're only interested in edges crossing on the left
        }
        else if (pt.X > prev.X && pt.X > curr.X)
        {
          val = 1 - val; // toggle val
        }
        else
        {
          int cps2 = CrossProductSign(prev, curr, pt);
          if (cps2 == 0) return PointInPolygonResult.IsOn;
          if ((cps2 < 0) == isAbove) val = 1 - val;
        }
        isAbove = !isAbove;
        i++;
      }

      if (isAbove == startingAbove) return val == 0 ? PointInPolygonResult.IsOutside : PointInPolygonResult.IsInside;
      if (i == len) i = 0;
      int cps = (i == 0) ?
        CrossProductSign(polygon[len - 1], polygon[0], pt) :
        CrossProductSign(polygon[i - 1], polygon[i], pt);

      if (cps == 0) return PointInPolygonResult.IsOn;
      if ((cps < 0) == isAbove) val = 1 - val;
      return val == 0 ? PointInPolygonResult.IsOutside : PointInPolygonResult.IsInside;
    }

    public static bool Path2ContainsPath1(Path64 path1, Path64 path2)
    {
      // we need to make some accommodation for rounding errors
      // so we won't jump if the first vertex is found outside
      PointInPolygonResult pip = PointInPolygonResult.IsOn;
      foreach (Point64 pt in path1)
      {
        switch (PointInPolygon(pt, path2))
        {
          case PointInPolygonResult.IsOutside:
            if (pip == PointInPolygonResult.IsOutside) return false;
            pip = PointInPolygonResult.IsOutside;
            break;
          case PointInPolygonResult.IsInside:
            if (pip == PointInPolygonResult.IsInside) return true;
            pip = PointInPolygonResult.IsInside;
            break;
          default: break;
        }
      }
      // since path1's location is still equivocal, check its midpoint
      Point64 mp = GetBounds(path1).MidPoint();
      return InternalClipper.PointInPolygon(mp, path2) != PointInPolygonResult.IsOutside;
    }


  } // InternalClipper

} // namespace
