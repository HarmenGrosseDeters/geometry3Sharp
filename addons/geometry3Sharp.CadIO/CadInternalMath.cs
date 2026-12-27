// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Internal exception used by <see cref="ByteLimitedStream"/> to surface byte-limit exhaustion cleanly.
    /// </summary>
    internal sealed class CadLimitExceededException : Exception
    {
        public CadLimitExceededException(string message) : base(message) { }
    }

    /// <summary>
    /// Non-owning stream wrapper enforcing a hard byte cap and cooperative cancellation on every read.
    /// </summary>
    internal sealed class ByteLimitedStream : Stream
    {
        private readonly Stream inner;
        private readonly long maxBytes;
        private readonly CancellationToken cancellationToken;
        private long totalRead;

        public ByteLimitedStream(Stream inner, long maxBytes, CancellationToken cancellationToken)
        {
            this.inner = inner;
            this.maxBytes = maxBytes;
            this.cancellationToken = cancellationToken;
        }

        public long BytesRead => totalRead;

        public override bool CanRead => inner.CanRead;
        public override bool CanSeek => false;
        public override bool CanWrite => false;
        public override long Length => throw new NotSupportedException();
        public override long Position {
            get => totalRead;
            set => throw new NotSupportedException();
        }

        public override void Flush() { }

        public override int Read(byte[] buffer, int offset, int count)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (count <= 0)
                return 0;

            long remaining = maxBytes - totalRead;
            if (remaining < 0)
                throw new CadLimitExceededException("Input exceeds maximum allowed size of " + maxBytes + " bytes.");

            // Read up to remaining + 1 bytes so we detect exceeding maxBytes without loading an unbounded payload.
            int toRead = count;
            if (remaining < int.MaxValue - 1 && toRead > (int)remaining + 1)
                toRead = (int)remaining + 1;

            int read = inner.Read(buffer, offset, toRead);
            if (read > 0) {
                totalRead += read;
                if (totalRead > maxBytes)
                    throw new CadLimitExceededException("Input exceeds maximum allowed size of " + maxBytes + " bytes.");
            }
            return read;
        }

        public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
        public override void SetLength(long value) => throw new NotSupportedException();
        public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
    }

    /// <summary>
    /// Bit-exact 3D vertex coordinate key used for scale-invariant welding (normalizes -0.0 to +0.0).
    /// </summary>
    internal readonly struct CadVec3Key : IEquatable<CadVec3Key>
    {
        public readonly long Bx;
        public readonly long By;
        public readonly long Bz;

        public CadVec3Key(Vector3d v)
        {
            Bx = BitConverter.DoubleToInt64Bits(v.x == 0.0 ? 0.0 : v.x);
            By = BitConverter.DoubleToInt64Bits(v.y == 0.0 ? 0.0 : v.y);
            Bz = BitConverter.DoubleToInt64Bits(v.z == 0.0 ? 0.0 : v.z);
        }

        public bool Equals(CadVec3Key other) => Bx == other.Bx && By == other.By && Bz == other.Bz;

        public override bool Equals(object? obj) => obj is CadVec3Key other && Equals(other);

        public override int GetHashCode()
        {
            unchecked {
                ulong h = (ulong)Bx * 0x9e3779b97f4a7c15UL;
                h ^= (ulong)By * 0xbf58476d1ce4e5b9UL;
                h = (h << 17) | (h >> 47);
                h ^= (ulong)Bz * 0x94d049bb133111ebUL;
                h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9UL;
                h = h ^ (h >> 27);
                return (int)(h ^ (h >> 32));
            }
        }
    }

    internal enum CadNumberParseResult
    {
        Ok = 0,
        Invalid = 1,
        NonFinite = 2
    }

    /// <summary>
    /// Deterministic math, formatting, parsing, and planar triangulation helpers for <c>geometry3Sharp.CadIO</c>.
    /// Curve tessellation uses <see cref="Math.Sin"/>, <see cref="Math.Cos"/>, and <see cref="Math.Atan2"/> with exact
    /// quarter-turn short-circuits for degree multiples of 90; all topological nesting and polygon triangulation
    /// decisions use exact core predicates (<see cref="ExactPredicates.Orient2d"/> and <see cref="ConstrainedDelaunayMesh2"/>).
    /// </summary>
    internal static class CadInternalMath
    {
        public static bool IsFinite(double v) => MathUtil.IsFinite(v);
        public static bool IsFinite(Vector2d v) => MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y);
        public static bool IsFinite(Vector3d v) => MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z);

        public static double NormalizeZero(double v) => v == 0.0 ? 0.0 : v;

        public static Vector2d NormalizeZero(Vector2d v) => new Vector2d(NormalizeZero(v.x), NormalizeZero(v.y));
        public static Vector3d NormalizeZero(Vector3d v) => new Vector3d(NormalizeZero(v.x), NormalizeZero(v.y), NormalizeZero(v.z));

        /// <summary>
        /// Formats a double using core's shortest exact round-trip invariant decimal representation (normalizing -0.0 to 0).
        /// </summary>
        public static string FormatDouble(double v) => MeshIOUtil.FormatDouble(NormalizeZero(v));

        public static string FormatInt(int v) => v.ToString(CultureInfo.InvariantCulture);

        public static bool TryParseStrictInt(string s, out int value)
        {
            value = 0;
            if (s == null) return false;
            string t = TrimAscii(s);
            if (t.Length == 0) return false;
            int start = (t[0] == '+' || t[0] == '-') ? 1 : 0;
            if (start >= t.Length) return false;
            for (int i = start; i < t.Length; ++i) {
                char c = t[i];
                if (c < '0' || c > '9') return false;
            }
            return int.TryParse(t, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value);
        }

        public static bool TryParseStrictLong(string s, out long value)
        {
            value = 0;
            if (s == null) return false;
            string t = TrimAscii(s);
            if (t.Length == 0) return false;
            int start = (t[0] == '+' || t[0] == '-') ? 1 : 0;
            if (start >= t.Length) return false;
            for (int i = start; i < t.Length; ++i) {
                char c = t[i];
                if (c < '0' || c > '9') return false;
            }
            return long.TryParse(t, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value);
        }

        /// <summary>
        /// Strictly parses an ASCII decimal floating-point literal using invariant culture, distinguishing
        /// syntactic invalidity from non-finite values (<c>NaN</c>, <c>Infinity</c>, overflow like <c>1e400</c>).
        /// Accepts trailing-dot STEP reals such as <c>1.</c> and <c>1.E-5</c>.
        /// </summary>
        public static CadNumberParseResult TryParseStrictDouble(string s, out double value)
        {
            value = 0.0;
            if (s == null) return CadNumberParseResult.Invalid;
            string t = TrimAscii(s);
            if (t.Length == 0) return CadNumberParseResult.Invalid;

            if (IsNonFiniteToken(t, out double special)) {
                value = special;
                return CadNumberParseResult.NonFinite;
            }

            int i = 0;
            int n = t.Length;
            bool neg = false;
            if (t[i] == '+' || t[i] == '-') {
                neg = t[i] == '-';
                ++i;
            }

            int digits = 0;
            bool anyNonZero = false;
            bool seenDot = false;
            int intDigits = 0;
            int leadingZerosAfterDot = 0;
            bool seenNonZeroAfterDot = false;

            while (i < n) {
                char c = t[i];
                if (c >= '0' && c <= '9') {
                    ++digits;
                    if (c != '0') anyNonZero = true;
                    if (!seenDot) {
                        if (anyNonZero) ++intDigits;
                    } else if (!seenNonZeroAfterDot) {
                        if (c == '0') ++leadingZerosAfterDot;
                        else seenNonZeroAfterDot = true;
                    }
                    ++i;
                } else if (c == '.' && !seenDot) {
                    seenDot = true;
                    ++i;
                } else {
                    break;
                }
            }

            if (digits == 0)
                return CadNumberParseResult.Invalid;

            long exp = 0;
            bool expOverflow = false;
            if (i < n) {
                if (t[i] != 'e' && t[i] != 'E')
                    return CadNumberParseResult.Invalid;
                ++i;
                bool expNeg = false;
                if (i < n && (t[i] == '+' || t[i] == '-')) {
                    expNeg = t[i] == '-';
                    ++i;
                }
                if (i >= n)
                    return CadNumberParseResult.Invalid;
                for (; i < n; ++i) {
                    char c = t[i];
                    if (c < '0' || c > '9')
                        return CadNumberParseResult.Invalid;
                    if (exp < 1000000)
                        exp = exp * 10 + (c - '0');
                    else
                        expOverflow = true;
                }
                if (expNeg) exp = -exp;
            }

            if (!anyNonZero) {
                value = 0.0;
                return CadNumberParseResult.Ok;
            }

            long leadingDecExp = (intDigits > 0) ? (intDigits - 1) : -(leadingZerosAfterDot + 1);
            if (expOverflow) {
                if (exp > 0) {
                    value = neg ? double.NegativeInfinity : double.PositiveInfinity;
                    return CadNumberParseResult.NonFinite;
                }
                value = 0.0;
                return CadNumberParseResult.Ok;
            }

            long totalLeadExp = leadingDecExp + exp;
            if (totalLeadExp > 310) {
                value = neg ? double.NegativeInfinity : double.PositiveInfinity;
                return CadNumberParseResult.NonFinite;
            }
            if (totalLeadExp < -330) {
                value = 0.0;
                return CadNumberParseResult.Ok;
            }

            if (!double.TryParse(t, NumberStyles.Float, CultureInfo.InvariantCulture, out value)) {
                value = neg ? double.NegativeInfinity : double.PositiveInfinity;
                return CadNumberParseResult.NonFinite;
            }
            if (!MathUtil.IsFinite(value))
                return CadNumberParseResult.NonFinite;

            value = NormalizeZero(value);
            return CadNumberParseResult.Ok;
        }

        private static bool IsNonFiniteToken(string t, out double value)
        {
            value = 0.0;
            int start = 0;
            bool neg = false;
            if (t[0] == '+' || t[0] == '-') {
                neg = t[0] == '-';
                start = 1;
            }
            string body = (start > 0) ? t.Substring(start) : t;
            if (string.Equals(body, "NaN", StringComparison.OrdinalIgnoreCase)) {
                value = double.NaN;
                return true;
            }
            if (string.Equals(body, "Infinity", StringComparison.OrdinalIgnoreCase) ||
                string.Equals(body, "Inf", StringComparison.OrdinalIgnoreCase)) {
                value = neg ? double.NegativeInfinity : double.PositiveInfinity;
                return true;
            }
            return false;
        }

        private static string TrimAscii(string s)
        {
            int start = 0;
            int end = s.Length;
            while (start < end && IsAsciiSpace(s[start])) ++start;
            while (end > start && IsAsciiSpace(s[end - 1])) --end;
            return (start == 0 && end == s.Length) ? s : s.Substring(start, end - start);
        }

        private static bool IsAsciiSpace(char c) => c == ' ' || c == '\t' || c == '\r' || c == '\n';

        /// <summary>
        /// Returns an exact power of two near <c>1 / x</c> so scaling by it changes only exponents (no mantissa rounding).
        /// </summary>
        public static double Pow2Inv(double x)
        {
            if (!(x > 0.0) || !MathUtil.IsFinite(x))
                return 1.0;
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exp = (int)((bits >> 52) & 0x7FF) - 1023;
            if (exp > 1022) exp = 1022;
            if (exp < -1022) exp = -1022;
            long invBits = (long)(1023 - exp) << 52;
            return BitConverter.Int64BitsToDouble(invBits);
        }

        /// <summary>
        /// Overflow- and underflow-safe normalization of a 3D vector using exact power-of-two pre-scaling.
        /// Returns <see cref="Vector3d.Zero"/> and <paramref name="length"/> = 0 for zero or non-finite input.
        /// </summary>
        public static Vector3d ScaleAndNormalize(Vector3d v, out double length)
        {
            length = 0.0;
            if (!IsFinite(v))
                return Vector3d.Zero;
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(maxAbs > 0.0))
                return Vector3d.Zero;
            double s = Pow2Inv(maxAbs);
            double sx = v.x * s;
            double sy = v.y * s;
            double sz = v.z * s;
            double lenS = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            if (!(lenS > 0.0) || !MathUtil.IsFinite(lenS))
                return Vector3d.Zero;
            length = lenS / s;
            return new Vector3d(sx / lenS, sy / lenS, sz / lenS);
        }

        public static Vector3d ScaleAndNormalize(Vector3d v) => ScaleAndNormalize(v, out _);

        /// <summary>
        /// Deterministic sin/cos for angles in degrees with exact values for multiples of 90 degrees.
        /// Non-right angles use <see cref="Math.Sin"/> and <see cref="Math.Cos"/>.
        /// </summary>
        public static void SinCosDeg(double angleDeg, out double sin, out double cos)
        {
            if (!MathUtil.IsFinite(angleDeg)) {
                sin = double.NaN;
                cos = double.NaN;
                return;
            }
            double mod = angleDeg % 360.0;
            if (mod < 0.0) mod += 360.0;
            if (mod == 0.0) { sin = 0.0; cos = 1.0; return; }
            if (mod == 90.0) { sin = 1.0; cos = 0.0; return; }
            if (mod == 180.0) { sin = 0.0; cos = -1.0; return; }
            if (mod == 270.0) { sin = -1.0; cos = 0.0; return; }
            double rad = mod * MathUtil.Deg2Rad;
            sin = Math.Sin(rad);
            cos = Math.Cos(rad);
        }

        /// <summary>
        /// Computes the DXF Arbitrary Axis Algorithm orthonormal frame (ax, ay, az) from an extrusion normal.
        /// Returns the exact identity frame when extrusion is default (0, 0, 1).
        /// </summary>
        public static Matrix3d DxfArbitraryAxisBasis(Vector3d extrusion)
        {
            if (extrusion.x == 0.0 && extrusion.y == 0.0 && extrusion.z == 1.0)
                return Matrix3d.Identity;
            Vector3d az = ScaleAndNormalize(extrusion);
            if (az.x == 0.0 && az.y == 0.0 && az.z == 0.0)
                return Matrix3d.Identity;
            const double threshold = 1.0 / 64.0;
            Vector3d refAxis = (Math.Abs(az.x) < threshold && Math.Abs(az.y) < threshold)
                ? Vector3d.AxisY
                : Vector3d.AxisZ;
            Vector3d ax = ScaleAndNormalize(refAxis.Cross(az));
            if (ax.x == 0.0 && ax.y == 0.0 && ax.z == 0.0)
                return Matrix3d.Identity;
            Vector3d ay = ScaleAndNormalize(az.Cross(ax));
            return new Matrix3d(ax, ay, az, false);
        }

        /// <summary>
        /// Returns exact <c>2^exp</c> for normal IEEE-754 exponents in <c>[-1022, 1022]</c> (clamped).
        /// </summary>
        public static double Pow2(int exp)
        {
            if (exp > 1022) exp = 1022;
            if (exp < -1022) exp = -1022;
            return BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }

        /// <summary>
        /// Extracts the exact binary exponent <c>floor(log2(x))</c> of a finite positive double, including subnormals.
        /// </summary>
        public static int ExtractExp2(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int biased = (int)((bits >> 52) & 0x7FF);
            if (biased != 0)
                return biased - 1023;
            long mant = bits & 0xFFFFFFFFFFFFFL;
            int len = 0;
            while (mant != 0) {
                ++len;
                mant >>= 1;
            }
            return len - 1075;
        }

        /// <summary>
        /// Builds a right-handed orthonormal frame (columns x, y, z) following IFC4 <c>IfcBuildAxes</c>.
        /// Treats reference directions within <c>1e-12</c> rad of collinearity as parallel to avoid amplifying rounding noise.
        /// </summary>
        public static Matrix3d BuildIfcAxes(Vector3d axis, Vector3d refDirection)
        {
            Vector3d z = ScaleAndNormalize(axis);
            if (z.x == 0.0 && z.y == 0.0 && z.z == 0.0)
                z = Vector3d.AxisZ;

            Vector3d r = ScaleAndNormalize(refDirection);
            if (r.x == 0.0 && r.y == 0.0 && r.z == 0.0)
                r = (Math.Abs(z.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY;

            Vector3d perp = r - r.Dot(z) * z;
            double perpLen = perp.Length;
            Vector3d x;
            if (!(perpLen >= 1e-12)) {
                Vector3d fallback = (Math.Abs(z.x) < 0.9) ? Vector3d.AxisX : Vector3d.AxisY;
                x = ScaleAndNormalize(fallback - fallback.Dot(z) * z);
            } else {
                x = ScaleAndNormalize(perp);
            }
            Vector3d y = ScaleAndNormalize(z.Cross(x));
            return new Matrix3d(x, y, z, false);
        }

        /// <summary>
        /// Computes signed area of a 2D loop normalized as <c>signedMantissa * 2^exp2</c> with <c>1 &lt;= |signedMantissa| &lt; 2</c>,
        /// avoiding overflow and underflow even at extreme scales such as <c>2^±540</c>.
        /// </summary>
        public static bool TryComputeScaledSignedArea2d(IReadOnlyList<Vector2d> pts, out double signedMantissa, out int exp2)
        {
            signedMantissa = 0.0;
            exp2 = 0;
            int n = pts.Count;
            if (n < 3) return false;

            double maxCoord = 0.0;
            for (int i = 0; i < n; ++i) {
                if (!IsFinite(pts[i])) return false;
                double m = Math.Max(Math.Abs(pts[i].x), Math.Abs(pts[i].y));
                if (m > maxCoord) maxCoord = m;
            }
            if (!(maxCoord > 0.0)) return false;

            // Fast path: shift relative to pts[0] directly if all differences stay finite (keeps full precision at UTM).
            Vector2d o = pts[0];
            bool directOk = true;
            double maxDiff = 0.0;
            for (int i = 1; i < n; ++i) {
                double dx = pts[i].x - o.x;
                double dy = pts[i].y - o.y;
                if (!MathUtil.IsFinite(dx) || !MathUtil.IsFinite(dy)) {
                    directOk = false;
                    break;
                }
                double m = Math.Max(Math.Abs(dx), Math.Abs(dy));
                if (m > maxDiff) maxDiff = m;
            }

            int scaleExp;
            double sum = 0.0;
            if (directOk) {
                if (!(maxDiff > 0.0)) return false;
                scaleExp = ExtractExp2(maxDiff);
                double s;
                if (scaleExp >= -1022 && scaleExp <= 1022) {
                    s = Pow2(-scaleExp);
                    for (int i = 1; i + 1 < n; ++i) {
                        double x1 = (pts[i].x - o.x) * s;
                        double y1 = (pts[i].y - o.y) * s;
                        double x2 = (pts[i + 1].x - o.x) * s;
                        double y2 = (pts[i + 1].y - o.y) * s;
                        sum += x1 * y2 - y1 * x2;
                    }
                } else {
                    // Subnormal or extreme differences: scale toward [1, 2) in two normal power-of-two steps.
                    int s1 = scaleExp > 0 ? -512 : 512;
                    int s2 = -scaleExp - s1;
                    double f1 = Pow2(s1);
                    double f2 = Pow2(s2);
                    for (int i = 1; i + 1 < n; ++i) {
                        double x1 = ((pts[i].x - o.x) * f1) * f2;
                        double y1 = ((pts[i].y - o.y) * f1) * f2;
                        double x2 = ((pts[i + 1].x - o.x) * f1) * f2;
                        double y2 = ((pts[i + 1].y - o.y) * f1) * f2;
                        sum += x1 * y2 - y1 * x2;
                    }
                }
            } else {
                // Differences overflowed (e.g. -1e308 to +1e308): pre-scale vertices into [-2, 2] before shifting.
                scaleExp = ExtractExp2(maxCoord);
                double s = Pow2(-scaleExp);
                Vector2d os = new Vector2d(o.x * s, o.y * s);
                for (int i = 1; i + 1 < n; ++i) {
                    double x1 = pts[i].x * s - os.x;
                    double y1 = pts[i].y * s - os.y;
                    double x2 = pts[i + 1].x * s - os.x;
                    double y2 = pts[i + 1].y * s - os.y;
                    sum += x1 * y2 - y1 * x2;
                }
            }

            if (!(sum != 0.0) || !MathUtil.IsFinite(sum))
                return false;

            double absSum = Math.Abs(sum);
            int sumExp = ExtractExp2(absSum);
            // Area = 0.5 * sum * 2^(2 * scaleExp).
            exp2 = 2 * scaleExp - 1 + sumExp;
            if (sumExp >= -1022 && sumExp <= 1022) {
                signedMantissa = sum * Pow2(-sumExp);
            } else {
                int s1 = sumExp > 0 ? -512 : 512;
                int s2 = -sumExp - s1;
                signedMantissa = (sum * Pow2(s1)) * Pow2(s2);
            }
            return true;
        }

        /// <summary>Compares two normalized positive scaled area magnitudes <c>(absMantissa, exp2)</c>.</summary>
        public static int CompareScaledArea((double mant, int exp) a, (double mant, int exp) b)
        {
            int cmpExp = a.exp.CompareTo(b.exp);
            return cmpExp != 0 ? cmpExp : a.mant.CompareTo(b.mant);
        }

        /// <summary>
        /// Computes signed area of a 2D loop relative to its first vertex to avoid catastrophic cancellation at UTM coordinates.
        /// </summary>
        public static double SignedArea2d(IReadOnlyList<Vector2d> pts)
        {
            if (!TryComputeScaledSignedArea2d(pts, out double m, out int e))
                return 0.0;
            if (e > 1023) return m > 0.0 ? double.PositiveInfinity : double.NegativeInfinity;
            if (e < -1074) return 0.0;
            if (e >= -1022 && e <= 1022) return m * Pow2(e);
            int e1 = e > 0 ? 512 : -512;
            return (m * Pow2(e1)) * Pow2(e - e1);
        }

        /// <summary>
        /// Exact 2D point-in-polygon test using <see cref="ExactPredicates.Orient2d"/> (ray to +X).
        /// Returns +1 strictly inside, 0 on boundary, -1 strictly outside.
        /// Caller ensures coordinates are within <see cref="ExactPredicates"/> range (or shifts relative to loop origin).
        /// </summary>
        public static int ExactPointInPolygon2d(Vector2d p, IReadOnlyList<Vector2d> loop)
        {
            int n = loop.Count;
            if (n < 3) return -1;
            bool inside = false;
            for (int i = 0, j = n - 1; i < n; j = i++) {
                Vector2d a = loop[j];
                Vector2d b = loop[i];

                // Exact boundary check (horizontal or collinear on closed segment).
                if (ExactPredicates.Orient2d(a, b, p) == 0) {
                    double minX = Math.Min(a.x, b.x);
                    double maxX = Math.Max(a.x, b.x);
                    double minY = Math.Min(a.y, b.y);
                    double maxY = Math.Max(a.y, b.y);
                    if (p.x >= minX && p.x <= maxX && p.y >= minY && p.y <= maxY)
                        return 0;
                }

                if (a.y <= p.y && b.y > p.y) {
                    if (ExactPredicates.Orient2d(a, b, p) > 0)
                        inside = !inside;
                } else if (b.y <= p.y && a.y > p.y) {
                    if (ExactPredicates.Orient2d(b, a, p) > 0)
                        inside = !inside;
                }
            }
            return inside ? 1 : -1;
        }

        /// <summary>
        /// Triangulates a planar 3D face (outer loop + optional inner void loops) preserving the outer loop's Newell orientation.
        /// Uses core <see cref="ConstrainedDelaunayMesh2"/> with power-of-two scaling in an orthonormal local frame.
        /// Returns false with a reason message if degenerate, non-planar/zero-normal, or crossing constraints fail triangulation.
        /// </summary>
        public static bool TryTriangulatePlanarFace(
            IReadOnlyList<Vector3d> outer3d,
            IReadOnlyList<int> outerVertexIds,
            IReadOnlyList<IReadOnlyList<Vector3d>>? holes3d,
            IReadOnlyList<IReadOnlyList<int>>? holeVertexIds,
            out List<Index3i> triangles,
            out string? error,
            CancellationToken cancellationToken)
        {
            triangles = new List<Index3i>();
            error = null;

            int nOuter = outer3d.Count;
            if (nOuter < 3 || outerVertexIds.Count != nOuter) {
                error = "Face outer loop has fewer than 3 vertices.";
                return false;
            }

            bool hasHoles = holes3d != null && holes3d.Count > 0 && holeVertexIds != null;
            if (!hasHoles && nOuter == 3) {
                int a = outerVertexIds[0];
                int b = outerVertexIds[1];
                int c = outerVertexIds[2];
                if (a == b || b == c || a == c) {
                    error = "Degenerate triangular face with repeated vertex index.";
                    return false;
                }
                triangles.Add(new Index3i(a, b, c));
                return true;
            }

            // Shift relative to outer[0] and power-of-two scale so extreme scales preserve exact orientation.
            Vector3d origin = outer3d[0];
            double maxAbs = 0.0;
            for (int i = 0; i < nOuter; ++i) {
                Vector3d d = outer3d[i] - origin;
                if (!IsFinite(d)) {
                    error = "Non-finite vertex coordinate in planar face.";
                    return false;
                }
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > maxAbs) maxAbs = m;
            }
            if (hasHoles) {
                for (int h = 0; h < holes3d!.Count; ++h) {
                    var hole = holes3d[h];
                    for (int i = 0; i < hole.Count; ++i) {
                        Vector3d d = hole[i] - origin;
                        if (!IsFinite(d)) {
                            error = "Non-finite vertex coordinate in planar face hole.";
                            return false;
                        }
                        double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                        if (m > maxAbs) maxAbs = m;
                    }
                }
            }

            if (!(maxAbs > 0.0)) {
                error = "Zero-extent degenerate face.";
                return false;
            }

            double scale = Pow2Inv(maxAbs);
            Vector3d normalSum = Vector3d.Zero;
            for (int i = 0; i < nOuter; ++i) {
                Vector3d a = (outer3d[i] - origin) * scale;
                Vector3d b = (outer3d[(i + 1) % nOuter] - origin) * scale;
                normalSum += a.Cross(b);
            }

            Vector3d normal = ScaleAndNormalize(normalSum, out double normLen);
            if (!(normLen > 0.0)) {
                error = "Zero-area or collinear planar face.";
                return false;
            }

            Vector3d exSeed = (Math.Abs(normal.x) < 0.6) ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d ex = ScaleAndNormalize(exSeed - exSeed.Dot(normal) * normal);
            Vector3d ey = ScaleAndNormalize(normal.Cross(ex));

            var input = new ConstrainedMesh2Input();
            var vidMap = new List<int>(nOuter + (hasHoles ? 16 : 0));

            var outerRing = new int[nOuter];
            for (int i = 0; i < nOuter; ++i) {
                Vector3d p = (outer3d[i] - origin) * scale;
                outerRing[i] = input.Points.Count;
                input.Points.Add(new Vector2d(p.Dot(ex), p.Dot(ey)));
                vidMap.Add(outerVertexIds[i]);
            }
            input.Rings.Add(new Mesh2Ring(outerRing, hole: false));

            if (hasHoles) {
                for (int h = 0; h < holes3d!.Count; ++h) {
                    var hole = holes3d[h];
                    var holeVids = holeVertexIds![h];
                    if (hole.Count < 3 || holeVids.Count != hole.Count) {
                        error = "Face void loop has fewer than 3 vertices.";
                        return false;
                    }
                    var holeRing = new int[hole.Count];
                    for (int i = 0; i < hole.Count; ++i) {
                        Vector3d p = (hole[i] - origin) * scale;
                        holeRing[i] = input.Points.Count;
                        input.Points.Add(new Vector2d(p.Dot(ex), p.Dot(ey)));
                        vidMap.Add(holeVids[i]);
                    }
                    input.Rings.Add(new Mesh2Ring(holeRing, hole: true));
                }
            }

            ConstrainedTriangulation2Result result;
            try {
                var cdt = new ConstrainedDelaunayMesh2 { ResolveCrossings = false };
                result = cdt.Compute(input, cancellationToken);
            } catch (OperationCanceledException) {
                throw;
            } catch (Exception exCdt) {
                error = "Planar face triangulation failed: " + exCdt.Message;
                return false;
            }

            if (result.Status != Triangulation2Status.Success || result.Mesh == null) {
                error = "Planar face triangulation returned " + result.Status +
                        (result.FailureDetail != null ? ": " + result.FailureDetail : ".");
                return false;
            }
            if (result.Mesh.SteinerLimitReached) {
                error = "Planar face triangulation hit Steiner limit.";
                return false;
            }

            var meshTris = result.Mesh.Triangles;
            triangles.Capacity = meshTris.Count;
            for (int i = 0; i < meshTris.Count; ++i) {
                Index3i t = meshTris[i];
                if (t.a < 0 || t.a >= vidMap.Count || t.b < 0 || t.b >= vidMap.Count || t.c < 0 || t.c >= vidMap.Count) {
                    error = "Planar face triangulation produced an unexpected Steiner vertex.";
                    return false;
                }
                int va = vidMap[t.a];
                int vb = vidMap[t.b];
                int vc = vidMap[t.c];
                if (va == vb || vb == vc || va == vc)
                    continue;
                triangles.Add(new Index3i(va, vb, vc));
            }

            if (triangles.Count == 0) {
                error = "Planar face triangulation produced zero triangles.";
                return false;
            }
            return true;
        }
    }
}
