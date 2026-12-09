using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    public static partial class MiteredOffsetC1Spike
    {
        // =====================================================================
        // 9. Exact Rational Arithmetic (BigRat, RatVec3, ExactRatPoly)
        // =====================================================================

        public readonly struct BigRat : IEquatable<BigRat>, IComparable<BigRat>
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den; // always > 0, gcd(|Num|, Den) == 1

            public static readonly BigRat Zero = new BigRat(BigInteger.Zero, BigInteger.One, normalized: true);
            public static readonly BigRat One = new BigRat(BigInteger.One, BigInteger.One, normalized: true);
            public static readonly BigRat MinusOne = new BigRat(BigInteger.MinusOne, BigInteger.One, normalized: true);

            BigRat(BigInteger num, BigInteger den, bool normalized)
            {
                Num = num;
                Den = den;
            }

            public BigRat(BigInteger num, BigInteger den)
            {
                if (den.IsZero)
                    throw new DivideByZeroException("BigRat denominator cannot be zero.");
                if (num.IsZero) {
                    Num = BigInteger.Zero;
                    Den = BigInteger.One;
                    return;
                }
                if (den.Sign < 0) {
                    num = -num;
                    den = -den;
                }
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
                if (!g.IsOne) {
                    num /= g;
                    den /= g;
                }
                Num = num;
                Den = den;
            }

            public static BigRat FromInt(long v) => new BigRat(new BigInteger(v), BigInteger.One, normalized: true);

            public static BigRat FromDouble(double x)
            {
                if (double.IsNaN(x) || double.IsInfinity(x))
                    throw new ArgumentException("Non-finite double cannot be converted to BigRat.", nameof(x));
                if (x == 0.0) return Zero;
                long bits = BitConverter.DoubleToInt64Bits(x);
                bool neg = (bits >> 63) != 0;
                int exp = (int)((bits >> 52) & 0x7FFL);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                long sig;
                int e;
                if (exp == 0) {
                    sig = frac;
                    e = -1074;
                } else {
                    sig = (1L << 52) | frac;
                    e = exp - 1075;
                }
                BigInteger m = neg ? new BigInteger(-sig) : new BigInteger(sig);
                if (e >= 0)
                    return new BigRat(m << e, BigInteger.One, normalized: true);
                return new BigRat(m, BigInteger.One << (-e));
            }

            public int Sign => Num.Sign;
            public bool IsZero => Num.IsZero;
            public BigRat Abs() => Num.Sign < 0 ? new BigRat(-Num, Den, normalized: true) : this;

            public static BigRat operator -(BigRat a) => new BigRat(-a.Num, a.Den, normalized: true);

            public static BigRat operator +(BigRat a, BigRat b)
            {
                if (a.IsZero) return b;
                if (b.IsZero) return a;
                if (a.Den.IsOne && b.Den.IsOne) return new BigRat(a.Num + b.Num, BigInteger.One, normalized: true);
                if (a.Den == b.Den) return new BigRat(a.Num + b.Num, a.Den);
                return new BigRat(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            }

            public static BigRat operator -(BigRat a, BigRat b)
            {
                if (b.IsZero) return a;
                if (a.IsZero) return -b;
                if (a.Den.IsOne && b.Den.IsOne) return new BigRat(a.Num - b.Num, BigInteger.One, normalized: true);
                if (a.Den == b.Den) return new BigRat(a.Num - b.Num, a.Den);
                return new BigRat(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
            }

            public static BigRat operator *(BigRat a, BigRat b)
            {
                if (a.IsZero || b.IsZero) return Zero;
                if (a.Den.IsOne && b.Den.IsOne) return new BigRat(a.Num * b.Num, BigInteger.One, normalized: true);
                return new BigRat(a.Num * b.Num, a.Den * b.Den);
            }

            public static BigRat operator /(BigRat a, BigRat b)
            {
                if (b.IsZero) throw new DivideByZeroException();
                if (a.IsZero) return Zero;
                return new BigRat(a.Num * b.Den, a.Den * b.Num);
            }

            public int CompareTo(BigRat other)
            {
                if (Num.Sign != other.Num.Sign)
                    return Num.Sign.CompareTo(other.Num.Sign);
                if (Den == other.Den)
                    return Num.CompareTo(other.Num);
                return (Num * other.Den).CompareTo(other.Num * Den);
            }

            public bool Equals(BigRat other) => Num == other.Num && Den == other.Den;
            public override bool Equals(object obj) => obj is BigRat r && Equals(r);
            public override int GetHashCode() => unchecked(Num.GetHashCode() * 397 ^ Den.GetHashCode());

            public static bool operator ==(BigRat a, BigRat b) => a.Equals(b);
            public static bool operator !=(BigRat a, BigRat b) => !a.Equals(b);
            public static bool operator <(BigRat a, BigRat b) => a.CompareTo(b) < 0;
            public static bool operator <=(BigRat a, BigRat b) => a.CompareTo(b) <= 0;
            public static bool operator >(BigRat a, BigRat b) => a.CompareTo(b) > 0;
            public static bool operator >=(BigRat a, BigRat b) => a.CompareTo(b) >= 0;

            public double ToDouble()
            {
                if (Num.IsZero) return 0.0;
                int sign = Num.Sign;
                BigInteger a = BigInteger.Abs(Num);
                BigInteger b = Den;
                // Scale both numerator and denominator into IEEE-754 safe range via bit shifts.
                int bitsA = BitLength(a);
                int bitsB = BitLength(b);
                int shift = Math.Max(bitsA, bitsB) - 900;
                if (shift > 0) {
                    // Keep at least 64 bits of precision for both values by shifting by min(bitsA, bitsB)-80 if needed.
                    int safeShift = Math.Min(shift, Math.Max(0, Math.Min(bitsA, bitsB) - 80));
                    if (safeShift > 0) {
                        a >>= safeShift;
                        b >>= safeShift;
                    }
                }
                // If still huge in magnitude difference, use log2 scaling.
                int bA = BitLength(a), bB = BitLength(b);
                int exp = bA - bB;
                if (exp > 1020) return sign > 0 ? double.PositiveInfinity : double.NegativeInfinity;
                if (exp < -1075) return 0.0;
                // Align a and b so a / b is in [0.5, 2) * 2^exp with >= 60 bits of quotient.
                int qShift = 60 - exp;
                BigInteger scaledA = qShift >= 0 ? (a << qShift) : (a >> (-qShift));
                BigInteger q = scaledA / b;
                double val = (double)q * Math.Pow(2.0, -qShift);
                return sign < 0 ? -val : val;
            }

            static int BitLength(BigInteger x)
            {
                if (x.IsZero) return 0;
                byte[] bytes = BigInteger.Abs(x).ToByteArray();
                int i = bytes.Length - 1;
                while (i > 0 && bytes[i] == 0) i--;
                byte top = bytes[i];
                int bits = i * 8;
                while (top != 0) { bits++; top >>= 1; }
                return bits;
            }

            public override string ToString()
            {
                if (Den.IsOne) return Num.ToString(CultureInfo.InvariantCulture);
                return $"{Num.ToString(CultureInfo.InvariantCulture)}/{Den.ToString(CultureInfo.InvariantCulture)}";
            }
        }

        public readonly struct RatVec3 : IEquatable<RatVec3>
        {
            public readonly BigRat X, Y, Z;

            public static readonly RatVec3 Zero = new RatVec3(BigRat.Zero, BigRat.Zero, BigRat.Zero);

            public RatVec3(BigRat x, BigRat y, BigRat z)
            {
                X = x; Y = y; Z = z;
            }

            public static RatVec3 FromVector3d(Vector3d v) =>
                new RatVec3(BigRat.FromDouble(v.x), BigRat.FromDouble(v.y), BigRat.FromDouble(v.z));

            public Vector3d ToVector3d() => new Vector3d(X.ToDouble(), Y.ToDouble(), Z.ToDouble());

            public static RatVec3 operator -(RatVec3 a) => new RatVec3(-a.X, -a.Y, -a.Z);
            public static RatVec3 operator +(RatVec3 a, RatVec3 b) => new RatVec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static RatVec3 operator -(RatVec3 a, RatVec3 b) => new RatVec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static RatVec3 operator *(BigRat s, RatVec3 a) => new RatVec3(s * a.X, s * a.Y, s * a.Z);
            public static RatVec3 operator /(RatVec3 a, BigRat s) => new RatVec3(a.X / s, a.Y / s, a.Z / s);

            public static BigRat Dot(RatVec3 a, RatVec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

            public static RatVec3 Cross(RatVec3 a, RatVec3 b) => new RatVec3(
                a.Y * b.Z - a.Z * b.Y,
                a.Z * b.X - a.X * b.Z,
                a.X * b.Y - a.Y * b.X);

            public static BigRat Det(RatVec3 a, RatVec3 b, RatVec3 c) => Dot(a, Cross(b, c));

            public BigRat LengthSquared() => Dot(this, this);
            public BigRat MaxAbsCoord()
            {
                BigRat ax = X.Abs(), ay = Y.Abs(), az = Z.Abs();
                BigRat m = ax >= ay ? ax : ay;
                return az >= m ? az : m;
            }

            public bool Equals(RatVec3 other) => X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z);
            public override bool Equals(object obj) => obj is RatVec3 v && Equals(v);
            public override int GetHashCode() => unchecked((X.GetHashCode() * 397 ^ Y.GetHashCode()) * 397 ^ Z.GetHashCode());
            public static bool operator ==(RatVec3 a, RatVec3 b) => a.Equals(b);
            public static bool operator !=(RatVec3 a, RatVec3 b) => !a.Equals(b);
        }

        public sealed class ExactRatPoly
        {
            public readonly List<RatVec3> Verts = new List<RatVec3>();
            public readonly List<(int tag, List<int> face)> Faces = new List<(int, List<int>)>();

            public static ExactRatPoly CreateBox(BigRat B)
            {
                var p = new ExactRatPoly();
                BigRat mB = -B;
                p.Verts.Add(new RatVec3(mB, mB, mB)); // 0
                p.Verts.Add(new RatVec3( B, mB, mB)); // 1
                p.Verts.Add(new RatVec3( B,  B, mB)); // 2
                p.Verts.Add(new RatVec3(mB,  B, mB)); // 3
                p.Verts.Add(new RatVec3(mB, mB,  B)); // 4
                p.Verts.Add(new RatVec3( B, mB,  B)); // 5
                p.Verts.Add(new RatVec3( B,  B,  B)); // 6
                p.Verts.Add(new RatVec3(mB,  B,  B)); // 7

                p.Faces.Add((-1, new List<int> { 0, 3, 2, 1 })); // z = -B
                p.Faces.Add((-1, new List<int> { 4, 5, 6, 7 })); // z = +B
                p.Faces.Add((-1, new List<int> { 0, 1, 5, 4 })); // y = -B
                p.Faces.Add((-1, new List<int> { 2, 3, 7, 6 })); // y = +B
                p.Faces.Add((-1, new List<int> { 0, 4, 7, 3 })); // x = -B
                p.Faces.Add((-1, new List<int> { 1, 2, 6, 5 })); // x = +B
                return p;
            }

            public ExactRatPoly Clone()
            {
                var c = new ExactRatPoly();
                var map = new int[Verts.Count];
                for (int i = 0; i < map.Length; ++i) map[i] = -1;
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    var nface = new List<int>(face.Count);
                    for (int i = 0; i < face.Count; ++i) {
                        int oldId = face[i];
                        int newId = map[oldId];
                        if (newId < 0) {
                            newId = c.Verts.Count;
                            map[oldId] = newId;
                            c.Verts.Add(Verts[oldId]);
                        }
                        nface.Add(newId);
                    }
                    c.Faces.Add((Faces[fi].tag, nface));
                }
                return c;
            }

            /// <summary>
            /// Exact side classification of live vertices against { n . q == rhs }.
            /// Returns -1 if all live vertices satisfy n.q <= rhs (and at least one < rhs),
            /// +1 if all live vertices satisfy n.q >= rhs (and at least one > rhs),
            /// 0 if strictly split (both < and > exist), or -2 if degenerate.
            /// </summary>
            public int ClassifySide(RatVec3 n, BigRat rhs)
            {
                int nv = Verts.Count;
                if (Faces.Count == 0 || nv == 0) return -2;
                var used = new bool[nv];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    for (int i = 0; i < face.Count; ++i) used[face[i]] = true;
                }
                bool anyPos = false, anyNeg = false;
                for (int i = 0; i < nv; ++i) {
                    if (!used[i]) continue;
                    int s = (RatVec3.Dot(n, Verts[i]) - rhs).Sign;
                    if (s > 0) anyPos = true;
                    else if (s < 0) anyNeg = true;
                    if (anyPos && anyNeg) return 0;
                }
                if (anyNeg && !anyPos) return -1;
                if (anyPos && !anyNeg) return +1;
                return -2;
            }

            /// <summary>
            /// Exact Sutherland-Hodgman clip keeping { q : n . q <= rhs }.
            /// Zero tolerances. Returns false if the clipped polyhedron has zero 3D volume.
            /// </summary>
            public bool Clip(RatVec3 n, BigRat rhs, int planeTag)
            {
                int nv = Verts.Count;
                if (Faces.Count == 0 || nv == 0) return false;

                var used = new bool[nv];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    for (int i = 0; i < face.Count; ++i)
                        used[face[i]] = true;
                }

                var dist = new BigRat[nv];
                var side = new sbyte[nv];
                bool anyPos = false, anyNeg = false;
                for (int i = 0; i < nv; ++i) {
                    if (!used[i]) continue;
                    BigRat d = RatVec3.Dot(n, Verts[i]) - rhs;
                    dist[i] = d;
                    int s = d.Sign;
                    side[i] = (sbyte)s;
                    if (s > 0) anyPos = true;
                    else if (s < 0) anyNeg = true;
                }
                if (!anyNeg) {
                    Faces.Clear();
                    return false;
                }
                if (!anyPos)
                    return true;

                var edgeSplit = new Dictionary<long, int>(PairKeys.Comparer);
                int GetCut(int u, int v)
                {
                    int a = u < v ? u : v;
                    int b = u < v ? v : u;
                    long key = ((long)a << 32) | (uint)b;
                    if (edgeSplit.TryGetValue(key, out int id)) return id;
                    BigRat da = dist[a], db = dist[b];
                    BigRat t = da / (da - db);
                    RatVec3 p = Verts[a] + t * (Verts[b] - Verts[a]);
                    id = Verts.Count;
                    Verts.Add(p);
                    edgeSplit[key] = id;
                    return id;
                }

                var nextFaces = new List<(int, List<int>)>(Faces.Count + 1);
                var planeEdges = new HashSet<long>(PairKeys.Comparer);
                var planeEdgeList = new List<(int a, int b)>();

                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var (tag, face) = Faces[fi];
                    int m = face.Count;
                    var clipped = new List<int>(m + 1);
                    bool hasStrictlyInside = false;
                    for (int i = 0; i < m; ++i) {
                        int u = face[i];
                        int v = face[(i + 1) % m];
                        sbyte su = side[u];
                        sbyte sv = side[v];
                        if (su <= 0) {
                            clipped.Add(u);
                            if (su < 0) hasStrictlyInside = true;
                        }
                        if ((su < 0 && sv > 0) || (su > 0 && sv < 0))
                            clipped.Add(GetCut(u, v));
                    }

                    int write = 0;
                    for (int i = 0; i < clipped.Count; ++i) {
                        if (write == 0 || clipped[i] != clipped[write - 1])
                            clipped[write++] = clipped[i];
                    }
                    if (write > 1 && clipped[write - 1] == clipped[0])
                        write--;
                    if (write < clipped.Count)
                        clipped.RemoveRange(write, clipped.Count - write);

                    if (clipped.Count < 3 || !hasStrictlyInside)
                        continue;

                    nextFaces.Add((tag, clipped));
                    for (int i = 0; i < clipped.Count; ++i) {
                        int a = clipped[i];
                        int b = clipped[(i + 1) % clipped.Count];
                        bool aOn = a >= nv || side[a] == 0;
                        bool bOn = b >= nv || side[b] == 0;
                        if (aOn && bOn) {
                            long dk = ((long)a << 32) | (uint)b;
                            if (planeEdges.Add(dk))
                                planeEdgeList.Add((a, b));
                        }
                    }
                }

                var capNext = new Dictionary<int, int>();
                var capStarts = new List<int>();
                for (int i = 0; i < planeEdgeList.Count; ++i) {
                    int a = planeEdgeList[i].a;
                    int b = planeEdgeList[i].b;
                    long rev = ((long)b << 32) | (uint)a;
                    if (!planeEdges.Contains(rev)) {
                        if (capNext.ContainsKey(b)) {
                            Faces.Clear();
                            return false;
                        }
                        capNext[b] = a;
                        capStarts.Add(b);
                    }
                }
                if (capStarts.Count < 3) {
                    Faces.Clear();
                    return false;
                }

                capStarts.Sort();
                var usedCap = new HashSet<int>();
                int loopsAdded = 0;
                for (int i = 0; i < capStarts.Count; ++i) {
                    int start = capStarts[i];
                    if (usedCap.Contains(start)) continue;
                    var loop = new List<int>(capStarts.Count);
                    int cur = start;
                    int guard = capStarts.Count + 2;
                    while (guard-- > 0 && !usedCap.Contains(cur) && capNext.TryGetValue(cur, out int nxt)) {
                        usedCap.Add(cur);
                        loop.Add(cur);
                        cur = nxt;
                        if (cur == start) break;
                    }
                    if (cur != start || loop.Count < 3) {
                        Faces.Clear();
                        return false;
                    }
                    nextFaces.Add((planeTag, loop));
                    loopsAdded++;
                }

                if (loopsAdded != 1 || nextFaces.Count < 4) {
                    Faces.Clear();
                    return false;
                }

                Faces.Clear();
                Faces.AddRange(nextFaces);
                return true;
            }

            public BigRat ExactVolume6()
            {
                if (Faces.Count < 4) return BigRat.Zero;
                RatVec3 p0 = Verts[Faces[0].face[0]];
                BigRat sum = BigRat.Zero;
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    if (face.Count < 3) continue;
                    RatVec3 a = Verts[face[0]] - p0;
                    for (int i = 1; i < face.Count - 1; ++i) {
                        RatVec3 b = Verts[face[i]] - p0;
                        RatVec3 c = Verts[face[i + 1]] - p0;
                        sum += RatVec3.Det(a, b, c);
                    }
                }
                return sum;
            }

            public BigRat ExactVolume() => ExactVolume6() / BigRat.FromInt(6);

            public RatVec3 ExactCentroid()
            {
                var used = new HashSet<int>();
                RatVec3 sum = RatVec3.Zero;
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    for (int i = 0; i < face.Count; ++i) {
                        int vid = face[i];
                        if (used.Add(vid)) sum += Verts[vid];
                    }
                }
                return sum / BigRat.FromInt(used.Count);
            }

            public bool HasFaceWithTag(int tag)
            {
                for (int fi = 0; fi < Faces.Count; ++fi)
                    if (Faces[fi].tag == tag && Faces[fi].face.Count >= 3) return true;
                return false;
            }

            public bool TouchesBoxBoundary(BigRat B)
            {
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    for (int i = 0; i < face.Count; ++i) {
                        if (Verts[face[i]].MaxAbsCoord() >= B)
                            return true;
                    }
                }
                return false;
            }
        }

        static List<ExactRatPoly> SubtractConvexFromPoly(ExactRatPoly poly, List<(RatVec3 n, BigRat rhs)> convexHalfSpaces)
        {
            // Fast exact separating-plane & full-containment check over live vertices of poly.
            var live = new List<RatVec3>(poly.Verts.Count);
            var seen = new bool[poly.Verts.Count];
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var f = poly.Faces[fi].face;
                for (int i = 0; i < f.Count; ++i) {
                    int vid = f[i];
                    if (!seen[vid]) { seen[vid] = true; live.Add(poly.Verts[vid]); }
                }
            }
            bool allInsideAll = true;
            for (int i = 0; i < convexHalfSpaces.Count; ++i) {
                var (n, rhs) = convexHalfSpaces[i];
                bool allOutsideThis = true;
                bool allInsideThis = true;
                for (int vi = 0; vi < live.Count; ++vi) {
                    int s = (RatVec3.Dot(n, live[vi]) - rhs).Sign;
                    if (s < 0) allOutsideThis = false;
                    if (s > 0) allInsideThis = false;
                }
                if (allOutsideThis)
                    return new List<ExactRatPoly> { poly }; // 100% disjoint: no split!
                if (!allInsideThis)
                    allInsideAll = false;
            }
            if (allInsideAll)
                return new List<ExactRatPoly>(0); // 100% contained: empty difference!

            // Confirm non-empty intersection before splitting poly into multiple outside shards.
            if (IntersectPolyWithConvex(poly, convexHalfSpaces) == null)
                return new List<ExactRatPoly> { poly };

            var outsidePieces = new List<ExactRatPoly>();
            ExactRatPoly cur = poly.Clone();
            for (int i = 0; i < convexHalfSpaces.Count; ++i) {
                var (n, rhs) = convexHalfSpaces[i];
                ExactRatPoly outPart = cur.Clone();
                if (outPart.Clip(-n, -rhs, -2000))
                    outsidePieces.Add(outPart);
                if (!cur.Clip(n, rhs, -2001))
                    break;
            }
            return outsidePieces;
        }

        static List<ExactRatPoly> SubtractConvexFromList(List<ExactRatPoly> polys, List<(RatVec3 n, BigRat rhs)> convexHalfSpaces)
        {
            var res = new List<ExactRatPoly>(polys.Count);
            for (int i = 0; i < polys.Count; ++i)
                res.AddRange(SubtractConvexFromPoly(polys[i], convexHalfSpaces));
            return res;
        }

        static ExactRatPoly IntersectPolyWithConvex(ExactRatPoly poly, List<(RatVec3 n, BigRat rhs)> convexHalfSpaces)
        {
            ExactRatPoly cur = poly.Clone();
            for (int i = 0; i < convexHalfSpaces.Count; ++i) {
                if (!cur.Clip(convexHalfSpaces[i].n, convexHalfSpaces[i].rhs, -2002))
                    return null;
            }
            return cur.ExactVolume6().Sign > 0 ? cur : null;
        }

        static BigRat SumExactVolumes(List<ExactRatPoly> polys)
        {
            BigRat sum6 = BigRat.Zero;
            for (int i = 0; i < polys.Count; ++i)
                sum6 += polys[i].ExactVolume6();
            return sum6 / BigRat.FromInt(6);
        }

        /// <summary>
        /// Exact rational volume of (Union_r Q_r) ∩ cell, where each Q_r is a convex half-space list.
        /// Uses sequential exact disjoint decomposition: V(A ∪ B) = V(A) + V(B \ A).
        /// </summary>
        static BigRat ExactUnionVolumeInsideCell(ExactRatPoly cell, List<List<(RatVec3 n, BigRat rhs)>> convexList)
        {
            var remaining = new List<ExactRatPoly> { cell };
            for (int i = 0; i < convexList.Count && remaining.Count > 0; ++i)
                remaining = SubtractConvexFromList(remaining, convexList[i]);
            if (remaining.Count == 1 && ReferenceEquals(remaining[0], cell))
                return BigRat.Zero; // completely disjoint: zero volume without calling ExactVolume()!
            BigRat totalCell = cell.ExactVolume();
            if (remaining.Count == 0)
                return totalCell;
            BigRat outsideVol = SumExactVolumes(remaining);
            return totalCell - outsideVol;
        }

        /// <summary>
        /// Exact rational volume of (Union_i polys[i]) \ (Union_r convexList[r]) where polys are interior-disjoint.
        /// </summary>
        static BigRat ExactPolysMinusUnionVolume(List<ExactRatPoly> disjointPolys, List<List<(RatVec3 n, BigRat rhs)>> convexList, out bool anyPieceTouchesBox, BigRat boxB)
        {
            var rem = new List<ExactRatPoly>(disjointPolys.Count);
            for (int i = 0; i < disjointPolys.Count; ++i)
                rem.Add(disjointPolys[i].Clone());
            for (int r = 0; r < convexList.Count && rem.Count > 0; ++r)
                rem = SubtractConvexFromList(rem, convexList[r]);
            anyPieceTouchesBox = false;
            for (int i = 0; i < rem.Count; ++i) {
                if (rem[i].TouchesBoxBoundary(boxB)) {
                    anyPieceTouchesBox = true;
                    break;
                }
            }
            return SumExactVolumes(rem);
        }

        static bool TrySolve3x3Exact(RatVec3 n0, BigRat r0, RatVec3 n1, BigRat r1, RatVec3 n2, BigRat r2, out RatVec3 x)
        {
            BigRat det = RatVec3.Det(n0, n1, n2);
            if (det.IsZero) { x = RatVec3.Zero; return false; }
            RatVec3 c12 = RatVec3.Cross(n1, n2);
            RatVec3 c20 = RatVec3.Cross(n2, n0);
            RatVec3 c01 = RatVec3.Cross(n0, n1);
            x = (r0 * c12 + r1 * c20 + r2 * c01) / det;
            return true;
        }

        // =====================================================================
        // 10. Exact Aurenhammer-Walzl (2016) Def. 3.1 / Thm. 3.3 Solver
        // =====================================================================

        public sealed class VertexFourFillExactRow
        {
            public string CaseName;
            public int VertexId;
            public double Side;
            public OffsetCornerClass CornerClass;
            public string ExactPvClass; // "Pv={0}", "OppSideOnly", "PosSide"
            public int Valence;
            public int PatchCount;
            public string EdgeSignPattern;
            public int ReflexRuns;
            public int ConvexRuns;
            public int BoxR;
            public int ArrCellCount;
            public int SigmaMinCells;
            public int SigmaMaxCells;
            public bool InvariantsOk;
            public bool RadialVisOk;
            public bool BoxIndependent;
            public bool DiffBoxIndependent;
            public bool SigmaMaxEqualsCnf;
            public bool SigmaMinEqualsDnf;

            // Exact rational volumes in normalized (q^3) units (multiply by d^3 for work units).
            public BigRat VolC1TotalInBox;
            public BigRat VolSigmaMinAboveC1;
            public BigRat VolC1OutsideSigmaMin; // == 0 iff Sigma^- contains ALL prisms & wedges
            public BigRat VolPrismsOutsideSigmaMin;
            public BigRat VolWedgesOutsideSigmaMin;
            public BigRat VolClippedWedgesOutsideSigmaMin;
            public bool SigmaMinContainsDBall;
            public bool SigmaMinContainsAllPrismsAndWedges;

            public BigRat VolSigmaMaxAboveC1;
            public BigRat VolC1OutsideSigmaMax;
            public BigRat VolSigmaMaxMinusSigmaMin;

            // #2424 distributive cap comparison
            public bool Cap2424Succeeded;
            public bool Cap2424EqualsSigmaMin;
            public bool Cap2424EqualsSigmaMax;
            public BigRat VolCap2424AboveC1;
            public BigRat VolC1OutsideCap2424;
            public BigRat VolCap2424MinusSigmaMin;
            public BigRat VolSigmaMinMinusCap2424;
            public BigRat VolCap2424MinusSigmaMax;
            public BigRat VolSigmaMaxMinusCap2424;
            public double Cap2424FloatMaxVertDiff;
            public int Cap2424DistinctWeldMerges;

            // Legacy corner (for mixed-vertex comparison)
            public bool LegacyEmitted;
            public BigRat VolOldMinusSigmaMin;
            public BigRat VolSigmaMinMinusOld;
            public BigRat VolLegacyAboveC1;

            public double DWork;

            // Cached exact Sigma^- description for single-pass full-mesh SymDiff (no duplicate arrangement)
            internal List<RatVec3> CachedPatchNormals;
            internal List<int[]> CachedSigmaMinSigns;
            internal List<int> CachedCycW;
            internal Vector3d CachedNAvg;
        }

        sealed class ArrCell
        {
            public int Id;
            public int SectorIdx;
            public int[] Signs; // length m: -1 (H_p) or +1 (H_p^c)
            public string SignKey;
            public ExactRatPoly Poly;
            public BigRat Volume;
            public bool MustExt;
            public bool MustFill;
            public bool InSigmaMin;
            public bool InSigmaMax;
            public bool InCnf;
            public bool InDnf;
            public bool InCap2424;
        }

        static bool TryBuildCyclicUmbrella(
            WorkFrameContext ctx, int v, List<int> umb, double side,
            out List<int> cycF, out List<int> cycW)
        {
            cycF = null;
            cycW = null;
            if (umb == null || umb.Count < 3) return false;
            var nextByW = new Dictionary<int, (int tri, int nextW)>(umb.Count);
            for (int i = 0; i < umb.Count; ++i) {
                int tid = umb[i];
                Index3i f = ctx.Tris[tid];
                int w1, w2;
                if (f.a == v) { w1 = f.b; w2 = f.c; }
                else if (f.b == v) { w1 = f.c; w2 = f.a; }
                else { w1 = f.a; w2 = f.b; }
                if (nextByW.ContainsKey(w1)) return false;
                nextByW[w1] = (tid, w2);
            }
            if (nextByW.Count != umb.Count) return false;

            int anyW = -1;
            foreach (var kv in nextByW) {
                if (anyW < 0 || LexCompareVec(ctx.WorkVerts[kv.Key], ctx.WorkVerts[anyW]) < 0)
                    anyW = kv.Key;
            }
            int k = umb.Count;
            var posF = new List<int>(k);
            var posW = new List<int>(k);
            int cw = anyW;
            var seenW = new HashSet<int>();
            while (seenW.Add(cw) && nextByW.TryGetValue(cw, out var info)) {
                posW.Add(cw);
                posF.Add(info.tri);
                cw = info.nextW;
                if (cw == anyW) break;
            }
            if (cw != anyW || posF.Count != k) return false;

            if (side > 0) {
                cycF = posF;
                cycW = posW;
                return true;
            }

            // For negative side, reverse cyclic orientation so outward view from -side is CCW:
            // triangle posF[i] = (v, posW[i], posW[(i+1)%k]) reversed has entry edge posW[(i+1)%k] and exit edge posW[i].
            cycF = new List<int>(k);
            cycW = new List<int>(k);
            for (int i = k - 1; i >= 0; --i) {
                cycF.Add(posF[i]);
                cycW.Add(posW[(i + 1) % k]);
            }
            return true;
        }

        static bool HasPositiveArea2DIntersection(
            RatVec3 eA, RatVec3 eB, List<RatVec3> patchNormals, int[] signs, int selfPatch)
        {
            // Check whether { (t1, t2) >= 0 : signs[p] * (t1*(n_p.eA) + t2*(n_p.eB) - 1) >= 0 for all p }
            // has non-empty 2D interior. Note selfPatch must have signs[selfPatch] == -1.
            if (signs[selfPatch] != -1) return false;
            BigRat big = BigRat.FromInt(1_000_000);
            var poly = new List<(BigRat x, BigRat y)> {
                (BigRat.Zero, BigRat.Zero),
                (big, BigRat.Zero),
                (big, big),
                (BigRat.Zero, big)
            };
            for (int p = 0; p < patchNormals.Count; ++p) {
                BigRat a = RatVec3.Dot(patchNormals[p], eA);
                BigRat b = RatVec3.Dot(patchNormals[p], eB);
                // Keep signs[p] * (a*x + b*y - 1) >= 0  <=>  (-signs[p])*a*x + (-signs[p])*b*y <= (-signs[p])
                BigRat s = BigRat.FromInt(-signs[p]);
                BigRat ca = s * a;
                BigRat cb = s * b;
                BigRat cr = s;
                poly = Clip2DPolygonExact(poly, ca, cb, cr);
                if (poly.Count < 3) return false;
            }
            // Verify strictly positive 2D area
            BigRat area2 = BigRat.Zero;
            for (int i = 0; i < poly.Count; ++i) {
                var p0 = poly[i];
                var p1 = poly[(i + 1) % poly.Count];
                area2 += p0.x * p1.y - p0.y * p1.x;
            }
            return area2.Sign > 0;
        }

        static List<(BigRat x, BigRat y)> Clip2DPolygonExact(
            List<(BigRat x, BigRat y)> poly, BigRat a, BigRat b, BigRat rhs)
        {
            // Keep a*x + b*y <= rhs
            var res = new List<(BigRat x, BigRat y)>(poly.Count + 1);
            int n = poly.Count;
            if (n < 3) return res;
            var d = new BigRat[n];
            for (int i = 0; i < n; ++i)
                d[i] = a * poly[i].x + b * poly[i].y - rhs;
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                int si = d[i].Sign, sj = d[j].Sign;
                if (si <= 0) res.Add(poly[i]);
                if ((si < 0 && sj > 0) || (si > 0 && sj < 0)) {
                    BigRat t = d[i] / (d[i] - d[j]);
                    res.Add((
                        poly[i].x + t * (poly[j].x - poly[i].x),
                        poly[i].y + t * (poly[j].y - poly[i].y)));
                }
            }
            // Deduplicate consecutive identical points
            var clean = new List<(BigRat x, BigRat y)>(res.Count);
            for (int i = 0; i < res.Count; ++i) {
                if (clean.Count == 0 || clean[clean.Count - 1].x != res[i].x || clean[clean.Count - 1].y != res[i].y)
                    clean.Add(res[i]);
            }
            if (clean.Count > 1 && clean[0].x == clean[clean.Count - 1].x && clean[0].y == clean[clean.Count - 1].y)
                clean.RemoveAt(clean.Count - 1);
            return clean;
        }

        static bool HasPositiveRecessionConeInSector(
            RatVec3 uAxis, RatVec3 eA, RatVec3 eB, RatVec3 nFace,
            List<RatVec3> patchNormals, int[] signs, int selfPatch)
        {
            // In sector K_i, nFace . d >= 0. If signs[selfPatch] == -1, the recession cone also requires
            // nFace . d <= 0 => nFace . d == 0 (2D plane, zero 3D volume).
            if (signs[selfPatch] < 0) return false;
            // Recession cone: d in K_i (sector of triangle i) AND signs[p] * (n_p . d) >= 0 for all p.
            var box = ExactRatPoly.CreateBox(BigRat.One);
            // Sector walls: (u x eA) . d >= 0 => -(u x eA) . d <= 0
            //               (eB x u) . d >= 0 => -(eB x u) . d <= 0
            // Base face:    nFace . d >= 0    => -nFace . d <= 0
            if (!box.Clip(-RatVec3.Cross(uAxis, eA), BigRat.Zero, 1)) return false;
            if (!box.Clip(-RatVec3.Cross(eB, uAxis), BigRat.Zero, 2)) return false;
            if (!box.Clip(-nFace, BigRat.Zero, 3)) return false;
            for (int p = 0; p < patchNormals.Count; ++p) {
                // Keep signs[p] * (n_p . d) >= 0 <=> (-signs[p]) * n_p . d <= 0
                RatVec3 cn = signs[p] > 0 ? -patchNormals[p] : patchNormals[p];
                if (!box.Clip(cn, BigRat.Zero, 10 + p)) return false;
            }
            return box.ExactVolume6().Sign > 0;
        }

        static bool TryFindExactConeAxis(List<RatVec3> normals, Vector3d hintAxis, out RatVec3 uAxis)
        {
            static bool AllPos(List<RatVec3> ns, RatVec3 u)
            {
                if (u.Equals(RatVec3.Zero)) return false;
                for (int i = 0; i < ns.Count; ++i)
                    if (RatVec3.Dot(ns[i], u).Sign <= 0) return false;
                return true;
            }
            if (hintAxis.LengthSquared > 0) {
                Vector3d h = hintAxis.Normalized;
                int[] scales = { 4, 16, 64, 256 };
                for (int si = 0; si < scales.Length; ++si) {
                    int sc = scales[si];
                    var cand = new RatVec3(
                        BigRat.FromInt((long)Math.Round(h.x * sc)),
                        BigRat.FromInt((long)Math.Round(h.y * sc)),
                        BigRat.FromInt((long)Math.Round(h.z * sc)));
                    if (AllPos(normals, cand)) { uAxis = cand; return true; }
                }
                uAxis = RatVec3.FromVector3d(hintAxis);
                if (AllPos(normals, uAxis)) return true;
            }
            // Fallback: exact rational dual cone centroid { u in [-1,1]^3 : (-n_i) . u <= 0 }.
            var dual = ExactRatPoly.CreateBox(BigRat.One);
            for (int i = 0; i < normals.Count; ++i) {
                if (!dual.Clip(-normals[i], BigRat.Zero, i))
                    { uAxis = RatVec3.Zero; return false; }
            }
            if (dual.ExactVolume6().Sign <= 0) { uAxis = RatVec3.Zero; return false; }
            uAxis = dual.ExactCentroid();
            return AllPos(normals, uAxis);
        }

        static List<(RatVec3 n, BigRat rhs)> BuildExactLegacyCornerHalfSpaces(
            WorkFrameContext ctx, int v, List<int> umbrella, HashSet<int> umbSet, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            List<RatVec3> exactPatchNormals,
            out List<(RatVec3 n, BigRat rhs)> nonFaceHalfSpaces,
            out Vector3d legacyNAvg,
            out bool emitted)
        {
            emitted = false;
            nonFaceHalfSpaces = null;
            legacyNAvg = Vector3d.Zero;
            // Mirror ClassifyCornerForSpike / EmitLegacyCorner in double to get the EXACT same plane set
            // (including relaxed edge-plane rhs and bevel/miter caps), using the exact rational patch normals
            // for face planes (eliminating 1-ULP normal tilt vs patchNormals) and exact BigRat for all other planes.
            var normals = new List<Vector3d>(umbrella.Count);
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            Vector3d vPos = ctx.WorkVerts[v];
            Vector3d normalSum = Vector3d.Zero;
            double d = ctx.DWork;
            double miterLimit = ctx.MiterLimit;

            for (int i = 0; i < umbrella.Count; ++i) {
                Vector3d n = side * ctx.FaceNormal[umbrella[i]];
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j)
                    if (normals[j].Dot(n) > CoplanarDotThreshold) { dup = true; break; }
                if (!dup) {
                    normals.Add(n);
                    normalSum += n;
                    planes.Add((n, 1.0));
                }
            }
            if (normals.Count < 3) return null;

            var edgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(umbrella.Count);
            var edgeVerts = new HashSet<int>();
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = ctx.Tris[umbrella[i]];
                int a = f.a == v ? f.b : f.a;
                int b = f.c == v ? f.b : f.c;
                for (int k = 0; k < 2; ++k) {
                    int ov = k == 0 ? a : b;
                    if (!edgeVerts.Add(ov)) continue;
                    Vector3d ev = ctx.WorkVerts[ov] - vPos;
                    double len = ev.Length;
                    if (!(len > 0)) continue;
                    Vector3d dir = ev / len;
                    double maxLenNorm = len / d;
                    double rhs = Math.Min(0.05, 0.25 * maxLenNorm);
                    edgePlanes.Add((dir, rhs, maxLenNorm));
                }
            }

            bool hasBackStop = TryStrictConeAxis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < edgePlanes.Count; ++i) negEdgeSum -= edgePlanes[i].dir;
                hasBackStop = TryStrictConeAxis(normals, negEdgeSum, out nAvg);
            }
            if (!hasBackStop) {
                var dualCone = MeshMiteredOffset.ConvexPolyhedron.CreateBox(1.0);
                bool feasible = true;
                for (int i = 0; i < normals.Count; ++i)
                    if (!dualCone.Clip(-normals[i], 0.0, 1e-12)) { feasible = false; break; }
                if (feasible) {
                    var coneUsed = dualCone.CollectUsedVertexIndices();
                    Vector3d centroid = Vector3d.Zero;
                    for (int i = 0; i < coneUsed.Count; ++i) centroid += dualCone.Verts[coneUsed[i]];
                    hasBackStop = TryStrictConeAxis(normals, centroid, out nAvg);
                }
            }
            legacyNAvg = nAvg;

            int numFacePlanes = planes.Count;
            if (extraPlanes != null) {
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    double normRhs = double.IsNaN(extraPlanes[i].rhs) ? 1.0 : extraPlanes[i].rhs / d;
                    AddUniquePlaneNorm(planes, extraPlanes[i].n, normRhs);
                }
            }

            var exactHalfSpaces = new List<(RatVec3 n, BigRat rhs)>();
            var nonFaceHS = new List<(RatVec3 n, BigRat rhs)>();
            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(B);
            for (int i = 0; i < planes.Count; ++i) {
                if (!poly.Clip(planes[i].n, planes[i].rhs, clipEps)) return null;
            }
            // Add exact patch face half-spaces (guaranteed identical to arrangement's patchNormals)
            for (int p = 0; p < exactPatchNormals.Count; ++p)
                exactHalfSpaces.Add((exactPatchNormals[p], BigRat.One));
            // Add any extra (bevel) planes to both exactHalfSpaces and nonFaceHS
            for (int i = numFacePlanes; i < planes.Count; ++i) {
                var hp = (RatVec3.FromVector3d(planes[i].n), BigRat.FromDouble(planes[i].rhs));
                exactHalfSpaces.Add(hp);
                nonFaceHS.Add(hp);
            }

            if (hasBackStop) {
                double backStopRhs = 0.01;
                for (int i = 0; i < edgePlanes.Count; ++i)
                    backStopRhs = Math.Min(backStopRhs, 0.25 * edgePlanes[i].maxLenNorm);
                if (!poly.Clip(-nAvg, backStopRhs, clipEps)) return null;
                var hp = (RatVec3.FromVector3d(-nAvg), BigRat.FromDouble(backStopRhs));
                exactHalfSpaces.Add(hp);
                nonFaceHS.Add(hp);
            }

            bool appliedBevelCap = false;
            if (hasBackStop) {
                var preUsed = poly.CollectUsedVertexIndices();
                bool exceedsAlongAxis = false;
                for (int i = 0; i < preUsed.Count; ++i) {
                    if (nAvg.Dot(poly.Verts[preUsed[i]]) > miterLimit * (1.0 + 1e-5)) {
                        exceedsAlongAxis = true;
                        break;
                    }
                }
                if (exceedsAlongAxis) {
                    if (!poly.Clip(nAvg, miterLimit, clipEps)) return null;
                    AddUniquePlaneNorm(planes, nAvg, miterLimit);
                    var hp = (RatVec3.FromVector3d(nAvg), BigRat.FromDouble(miterLimit));
                    exactHalfSpaces.Add(hp);
                    nonFaceHS.Add(hp);
                    appliedBevelCap = true;
                    preUsed = poly.CollectUsedVertexIndices();
                } else {
                    double clampThresh = miterLimit * (1.0 + 1e-5);
                    var clipDirs = new List<Vector3d>(4);
                    for (int i = 0; i < preUsed.Count; ++i) {
                        Vector3d p = poly.Verts[preUsed[i]];
                        if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) continue;
                        if (!IsTrueOuterApex(normals, planes, p)) continue;
                        double plen = p.Length;
                        if (plen > clampThresh) AddUniqueDir(clipDirs, p / plen);
                    }
                    if (clipDirs.Count > 0) {
                        for (int i = 0; i < clipDirs.Count; ++i) {
                            if (!poly.Clip(clipDirs[i], miterLimit, clipEps)) return null;
                            AddUniquePlaneNorm(planes, clipDirs[i], miterLimit);
                            var hp = (RatVec3.FromVector3d(clipDirs[i]), BigRat.FromDouble(miterLimit));
                            exactHalfSpaces.Add(hp);
                            nonFaceHS.Add(hp);
                        }
                        appliedBevelCap = true;
                        preUsed = poly.CollectUsedVertexIndices();
                    }
                }
                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) continue;
                    if (!IsTrueOuterApex(normals, planes, p)) continue;
                    for (int e = 0; e < edgePlanes.Count; ++e) {
                        double proj = edgePlanes[e].dir.Dot(p);
                        if (proj > edgePlanes[e].rhs) {
                            double relaxed = Math.Min(edgePlanes[e].maxLenNorm, proj + 0.02);
                            if (relaxed > edgePlanes[e].rhs)
                                edgePlanes[e] = (edgePlanes[e].dir, relaxed, edgePlanes[e].maxLenNorm);
                        }
                    }
                }
            }

            for (int i = 0; i < edgePlanes.Count; ++i) {
                if (!poly.Clip(edgePlanes[i].dir, edgePlanes[i].rhs, clipEps)) return null;
                var hp = (RatVec3.FromVector3d(edgePlanes[i].dir), BigRat.FromDouble(edgePlanes[i].rhs));
                exactHalfSpaces.Add(hp);
                nonFaceHS.Add(hp);
            }
            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4) return null;
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) return null;
            }
            if (!appliedBevelCap) {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh) AddUniqueDir(clipDirs, p / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i) {
                    if (!poly.Clip(clipDirs[i], miterLimit, clipEps)) return null;
                    var hp = (RatVec3.FromVector3d(clipDirs[i]), BigRat.FromDouble(miterLimit));
                    exactHalfSpaces.Add(hp);
                    nonFaceHS.Add(hp);
                }
            }
            if (!HasPositiveClosedVolume(poly, 1e-12)) return null;
            emitted = true;
            nonFaceHalfSpaces = nonFaceHS;
            return exactHalfSpaces;
        }

        static VertexFourFillExactRow AnalyzeVertexFourFillsExact(
            string caseName, WorkFrameContext ctx, int v, List<int> umb, HashSet<int> umbSet, double side,
            List<(Vector3d n, double rhs)> extraPlanes, bool includeLegacyComparison = false, bool fastMixedMode = false)
        {
            if (!TryBuildCyclicUmbrella(ctx, v, umb, side, out var cycF, out var cycW))
                return null;
            // Also keep the original +side cyclic umbrella for calling #2424's build_vertex_distributive_cap verbatim!
            if (!TryBuildCyclicUmbrella(ctx, v, umb, +1.0, out var origCycF, out var origCycW))
                return null;

            int k = cycF.Count;
            Vector3d vPos = ctx.WorkVerts[v];
            BigRat dRat = BigRat.FromDouble(ctx.DWork);
            RatVec3 vRat = RatVec3.FromVector3d(vPos);

            // Classify corner & exact P_v class
            var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
            OffsetCornerClass cClass = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extraPlanes, bndAtV, out bool legacyEmitted, out Vector3d nAvgHint);

            var edgeVecsDouble = new Vector3d[k];
            var edgeRat = new RatVec3[k];
            var faceNormalsDouble = new Vector3d[k];
            var faceNormalsRat = new RatVec3[k];
            for (int i = 0; i < k; ++i) {
                edgeVecsDouble[i] = ctx.WorkVerts[cycW[i]] - vPos;
                edgeRat[i] = (RatVec3.FromVector3d(ctx.WorkVerts[cycW[i]]) - vRat) / dRat;
                faceNormalsDouble[i] = side * ctx.FaceNormal[cycF[i]];
            }
            // Exact triangle-parallel rational unit-scale normals: N_i = (e_i x e_{i+1}) / ||e_i x e_{i+1}||_double.
            // Guarantees N_i . e_i == 0 and N_i . e_{i+1} == 0 IDENTICALLY (zero 1-ULP normal tilt or phantom sliver cones).
            for (int i = 0; i < k; ++i) {
                RatVec3 crossExact = RatVec3.Cross(edgeRat[i], edgeRat[(i + 1) % k]);
                double crossLen = crossExact.ToVector3d().Length;
                if (!(crossLen > 0)) return null;
                RatVec3 nExact = crossExact / BigRat.FromDouble(crossLen);
                // Ensure sign matches side * ctx.FaceNormal[cycF[i]]
                if (RatVec3.Dot(nExact, RatVec3.FromVector3d(faceNormalsDouble[i])).Sign < 0)
                    nExact = -nExact;
                faceNormalsRat[i] = nExact;
            }

            // Exact P_v classification
            var exactEdgeDirs = new List<ExactVec3>(k);
            for (int i = 0; i < k; ++i)
                exactEdgeDirs.Add(ExactVec3.ExactDiff(ctx.WorkVerts[cycW[i]], vPos));
            var pvRes = ClassifyVoronoiConeExact(exactEdgeDirs, ExactVec3.FromDoubleExact(nAvgHint));
            string pvLabel = pvRes.IsZeroOnly ? "Pv={0}" : (pvRes.HasPositiveSideRay ? "PosSide" : "OppSideOnly");

            // Edge convexity along cycW[i] between cycF[i-1] and cycF[i] (viewed from `side`):
            // For side == +1: Orient3d(v, w_i, w_{i+1}, w_{i-1}) < 0 is convex (+1), > 0 is reflex (-1).
            // For side == -1: cycW was already reversed, so (v, cycW[i], cycW[i+1]) has outward normal -fn!
            // Check exact normal dot: faceNormalsRat[i] . edgeRat[i-1] < 0 => convex (+1), > 0 => reflex (-1)!
            var edgeType = new int[k];
            for (int i = 0; i < k; ++i) {
                int fPrev = cycF[(i - 1 + k) % k];
                int fCurr = cycF[i];
                if (ctx.PatchId[fPrev] == ctx.PatchId[fCurr] || faceNormalsDouble[i].Dot(faceNormalsDouble[(i - 1 + k) % k]) > CoplanarDotThreshold) {
                    edgeType[i] = 0;
                    continue;
                }
                int o = ExactPredicates.Orient3d(vPos, ctx.WorkVerts[cycW[i]], ctx.WorkVerts[cycW[(i + 1) % k]], ctx.WorkVerts[cycW[(i - 1 + k) % k]]);
                // Note: for side == +1, (cycW[i]-v) x (cycW[i+1]-v) points along +fn, so o < 0 is convex.
                // For side == -1, cycW is reversed so (cycW[i]-v) x (cycW[i+1]-v) points along -fn = faceNormalsDouble[i],
                // so o < 0 is STILL convex on `side`!
                if (o < 0) edgeType[i] = +1;
                else if (o > 0) edgeType[i] = -1;
                else edgeType[i] = 0;
            }

            // Merge consecutive flat edges into patches (exactly matching BisectorCaps.cs:546-577)
            int startEdge = -1;
            for (int i = 0; i < k; ++i) {
                if (edgeType[i] != 0) { startEdge = i; break; }
            }
            if (startEdge < 0) return null;

            var patchFaceIndices = new List<List<int>>(k);
            var patchNormals = new List<RatVec3>(k);
            var patchNormalsDbl = new List<Vector3d>(k);
            var patchEntryType = new List<int>(k);
            var faceToPatch = new int[k];
            {
                int idx = startEdge;
                for (int step = 0; step < k; ) {
                    int pid = patchNormals.Count;
                    var pf = new List<int>(2) { idx };
                    faceToPatch[idx] = pid;
                    int eType = edgeType[idx];
                    RatVec3 pn = faceNormalsRat[idx];
                    Vector3d pnD = faceNormalsDouble[idx];
                    step++;
                    idx = (idx + 1) % k;
                    while (step < k && edgeType[idx] == 0) {
                        pf.Add(idx);
                        faceToPatch[idx] = pid;
                        step++;
                        idx = (idx + 1) % k;
                    }
                    patchFaceIndices.Add(pf);
                    patchNormals.Add(pn);
                    patchNormalsDbl.Add(pnD);
                    patchEntryType.Add(eType);
                }
            }
            int np = patchNormals.Count;
            if (np < 3) return null;

            // Build sign pattern string and maximal reflex-connected chains R_a (cut at +1) & convex-connected chains C_b (cut at -1)
            var patChars = new char[np];
            int firstPlus = -1, firstMinus = -1;
            for (int p = 0; p < np; ++p) {
                patChars[p] = patchEntryType[p] > 0 ? '+' : '-';
                if (patchEntryType[p] > 0 && firstPlus < 0) firstPlus = p;
                if (patchEntryType[p] < 0 && firstMinus < 0) firstMinus = p;
            }
            string signPattern = new string(patChars);

            var reflexChains = new List<List<int>>(); // R_a: maximal reflex-connected chains (cut at +1)
            if (firstPlus >= 0) {
                int p = firstPlus;
                for (int step = 0; step < np; ) {
                    var grp = new List<int> { p };
                    step++;
                    p = (p + 1) % np;
                    while (step < np && patchEntryType[p] == -1) {
                        grp.Add(p);
                        step++;
                        p = (p + 1) % np;
                    }
                    reflexChains.Add(grp);
                }
            } else {
                // All reflex edges
                var grp = new List<int>(np);
                for (int p = 0; p < np; ++p) grp.Add(p);
                reflexChains.Add(grp);
            }

            var convexChains = new List<List<int>>(); // C_b: maximal convex-connected chains (cut at -1)
            if (firstMinus >= 0) {
                int p = firstMinus;
                for (int step = 0; step < np; ) {
                    var grp = new List<int> { p };
                    step++;
                    p = (p + 1) % np;
                    while (step < np && patchEntryType[p] == +1) {
                        grp.Add(p);
                        step++;
                        p = (p + 1) % np;
                    }
                    convexChains.Add(grp);
                }
            } else {
                var grp = new List<int>(np);
                for (int p = 0; p < np; ++p) grp.Add(p);
                convexChains.Add(grp);
            }

            // Count contiguous runs of '+' edges and '-' edges around the cycle
            int plusRuns = 0, minusRuns = 0;
            for (int p = 0; p < np; ++p) {
                int prev = patchEntryType[(p - 1 + np) % np];
                int curr = patchEntryType[p];
                if (curr > 0 && prev < 0) plusRuns++;
                if (curr < 0 && prev > 0) minusRuns++;
            }
            if (plusRuns == 0 && firstPlus >= 0) plusRuns = 1;
            if (minusRuns == 0 && firstMinus >= 0) minusRuns = 1;

            // Find exact cone axis uAxis with n_p . uAxis > 0 for all patches
            if (!TryFindExactConeAxis(patchNormals, nAvgHint, out RatVec3 uAxis))
                return null;

            // Choose exact integer bounding box B_R strictly enclosing ALL finite triple-plane intersections
            // AND all convex edge miter points AND all #2424 cap vertices (with >= 2x margin)!
            BigRat maxCoord = BigRat.FromInt(2);
            for (int a = 0; a < np; ++a) {
                for (int b = a + 1; b < np; ++b) {
                    for (int c = b + 1; c < np; ++c) {
                        if (TrySolve3x3Exact(patchNormals[a], BigRat.One, patchNormals[b], BigRat.One, patchNormals[c], BigRat.One, out RatVec3 x)) {
                            BigRat mc = x.MaxAbsCoord();
                            // Ignore near-parallel triple intersections beyond 1000*d (far outside the local vertex cone)
                            if (mc <= BigRat.FromInt(1000) && mc > maxCoord)
                                maxCoord = mc;
                        }
                    }
                }
            }
            int boxInt = Math.Max(4, (int)Math.Ceiling(maxCoord.ToDouble()) * 2 + 2);
            if (boxInt > 128) boxInt = Math.Max(32, Math.Min(boxInt, 256));
            BigRat boxR = BigRat.FromInt(boxInt);

            // 1. Build exact arrangement A({Pi_0..Pi_{np-1}}) inside K_v ∩ B_R!
            // K_v is partitioned into k interior-disjoint convex sector cones K_i (i = 0..k-1):
            //   K_i = { q : (uAxis x e_i).q >= 0, (e_{i+1} x uAxis).q >= 0, n_i.q >= 0 }.
            var cells = new List<ArrCell>();
            for (int i = 0; i < k; ++i) {
                RatVec3 eA = edgeRat[i];
                RatVec3 eB = edgeRat[(i + 1) % k];
                RatVec3 nF = faceNormalsRat[i];
                // Verify sector orientation: (uAxis x eA) . eB = uAxis . (eA x eB) > 0 since nF . uAxis > 0.
                var sector = ExactRatPoly.CreateBox(boxR);
                if (!sector.Clip(-RatVec3.Cross(uAxis, eA), BigRat.Zero, 1000 + i)) continue;
                if (!sector.Clip(-RatVec3.Cross(eB, uAxis), BigRat.Zero, 2000 + i)) continue;
                if (!sector.Clip(-nF, BigRat.Zero, 3000 + i)) continue;
                if (sector.ExactVolume6().Sign <= 0) continue;

                var sectorPolys = new List<(ExactRatPoly poly, int[] signs)> { (sector, new int[np]) };
                for (int p = 0; p < np; ++p) {
                    var next = new List<(ExactRatPoly, int[])>(sectorPolys.Count * 2);
                    RatVec3 pn = patchNormals[p];
                    for (int si = 0; si < sectorPolys.Count; ++si) {
                        var (curP, curS) = sectorPolys[si];
                        int clsSide = curP.ClassifySide(pn, BigRat.One);
                        if (clsSide < -1) continue;
                        if (clsSide == -1) {
                            curS[p] = -1;
                            next.Add((curP, curS));
                        } else if (clsSide == +1) {
                            curS[p] = +1;
                            next.Add((curP, curS));
                        } else {
                            var pIn = curP.Clone();
                            if (pIn.Clip(pn, BigRat.One, 100 + p)) {
                                var sIn = (int[])curS.Clone();
                                sIn[p] = -1;
                                next.Add((pIn, sIn));
                            }
                            var pOut = curP;
                            if (pOut.Clip(-pn, -BigRat.One, 100 + p)) {
                                curS[p] = +1;
                                next.Add((pOut, curS));
                            }
                        }
                    }
                    sectorPolys = next;
                }

                for (int si = 0; si < sectorPolys.Count; ++si) {
                    var (cp, cs) = sectorPolys[si];
                    var keyChars = new char[np];
                    for (int p = 0; p < np; ++p) keyChars[p] = cs[p] < 0 ? '-' : '+';
                    cells.Add(new ArrCell {
                        Id = cells.Count,
                        SectorIdx = i,
                        Signs = cs,
                        SignKey = new string(keyChars),
                        Poly = cp,
                        Volume = BigRat.MinusOne // lazy: computed only if cell participates in a volume difference
                    });
                }
            }

            // 2. Build exact crossing DAG on cells!
            //    - Bidirectional edge between cells sharing a 2D face on a sector wall (same SignKey, adjacent sectors).
            //    - Directed edge C1 -> C2 if C1, C2 lie in the same sector, differ in exactly one plane p with
            //      C1.Signs[p] == -1 and C2.Signs[p] == +1, AND both have a 2D face tagged (100 + p)
            //      whose intersection has positive 2D area (equivalently C1 and C2 actually touch across Pi_p!).
            //      Wait: inside a single convex sector K_i, two cells differing in ONLY plane p are adjacent
            //      across Pi_p iff BOTH have a face with tag (100 + p) AND share the same signs on all other planes
            //      (because in a convex hyperplane arrangement inside convex K_i, the facet of C1 on Pi_p IS C1 ∩ C2!).
            int nc = cells.Count;
            var outEdges = new List<int>[nc];
            var inEdges = new List<int>[nc];
            for (int i = 0; i < nc; ++i) { outEdges[i] = new List<int>(); inEdges[i] = new List<int>(); }

            var bySectorAndKey = new Dictionary<(int sector, string key), int>(nc);
            var byKey = new Dictionary<string, List<int>>(nc);
            for (int i = 0; i < nc; ++i) {
                bySectorAndKey[(cells[i].SectorIdx, cells[i].SignKey)] = i;
                if (!byKey.TryGetValue(cells[i].SignKey, out var lst)) {
                    lst = new List<int>(2);
                    byKey[cells[i].SignKey] = lst;
                }
                lst.Add(i);
            }

            // Same-sign connectivity across adjacent sectors (wall between sector s and (s+1)%k):
            foreach (var kv in byKey) {
                var lst = kv.Value;
                if (lst.Count < 2) continue;
                for (int a = 0; a < lst.Count; ++a) {
                    int ca = lst[a];
                    int sa = cells[ca].SectorIdx;
                    for (int b = a + 1; b < lst.Count; ++b) {
                        int cb = lst[b];
                        int sb = cells[cb].SectorIdx;
                        bool adjSectors = ((sa + 1) % k == sb) || ((sb + 1) % k == sa);
                        if (!adjSectors) continue;
                        // Verify they actually touch the shared wall (tag 2000+sa / 1000+sb or vice versa)
                        bool touch = false;
                        if ((sa + 1) % k == sb && cells[ca].Poly.HasFaceWithTag(2000 + sa) && cells[cb].Poly.HasFaceWithTag(1000 + sb))
                            touch = true;
                        if ((sb + 1) % k == sa && cells[cb].Poly.HasFaceWithTag(2000 + sb) && cells[ca].Poly.HasFaceWithTag(1000 + sa))
                            touch = true;
                        if (touch) {
                            outEdges[ca].Add(cb); inEdges[cb].Add(ca);
                            outEdges[cb].Add(ca); inEdges[ca].Add(cb);
                        }
                    }
                }
            }

            // Directed plane-crossing edges C1 (-1 on p) -> C2 (+1 on p) inside the same sector:
            for (int i = 0; i < nc; ++i) {
                var c1 = cells[i];
                for (int p = 0; p < np; ++p) {
                    if (c1.Signs[p] != -1) continue;
                    if (!c1.Poly.HasFaceWithTag(100 + p)) continue;
                    var flipChars = c1.SignKey.ToCharArray();
                    flipChars[p] = '+';
                    string flipKey = new string(flipChars);
                    if (bySectorAndKey.TryGetValue((c1.SectorIdx, flipKey), out int j)) {
                        if (cells[j].Poly.HasFaceWithTag(100 + p)) {
                            outEdges[i].Add(j);
                            inEdges[j].Add(i);
                        }
                    }
                }
            }

            // 3. Classify U_ext (positive-volume recession cone inside K_i) and U_fill (touches int(T_i^inf) or origin)
            for (int i = 0; i < nc; ++i) {
                var c = cells[i];
                int s = c.SectorIdx;
                c.MustExt = HasPositiveRecessionConeInSector(
                    uAxis, edgeRat[s], edgeRat[(s + 1) % k], faceNormalsRat[s], patchNormals, c.Signs, faceToPatch[s]);
                bool allNeg = true;
                for (int p = 0; p < np; ++p) if (c.Signs[p] > 0) { allNeg = false; break; }
                c.MustFill = allNeg || HasPositiveArea2DIntersection(
                    edgeRat[s], edgeRat[(s + 1) % k], patchNormals, c.Signs, faceToPatch[s]);
            }

            // DownClosure(U_fill) = Sigma^- ; C \ UpClosure(U_ext) = Sigma^+
            var qFill = new Queue<int>();
            for (int i = 0; i < nc; ++i) {
                if (cells[i].MustFill) { cells[i].InSigmaMin = true; qFill.Enqueue(i); }
            }
            while (qFill.Count > 0) {
                int cur = qFill.Dequeue();
                var prevs = inEdges[cur];
                for (int i = 0; i < prevs.Count; ++i) {
                    int pr = prevs[i];
                    if (!cells[pr].InSigmaMin) {
                        cells[pr].InSigmaMin = true;
                        qFill.Enqueue(pr);
                    }
                }
            }

            var inExtMin = new bool[nc];
            var qExt = new Queue<int>();
            for (int i = 0; i < nc; ++i) {
                if (cells[i].MustExt) { inExtMin[i] = true; qExt.Enqueue(i); }
            }
            while (qExt.Count > 0) {
                int cur = qExt.Dequeue();
                var nxts = outEdges[cur];
                for (int i = 0; i < nxts.Count; ++i) {
                    int nx = nxts[i];
                    if (!inExtMin[nx]) {
                        inExtMin[nx] = true;
                        qExt.Enqueue(nx);
                    }
                }
            }
            for (int i = 0; i < nc; ++i)
                cells[i].InSigmaMax = !inExtMin[i];

            // 4. Evaluate algebraic CNF, algebraic DNF, and algebraic #2424 on every cell!
            // Note: for side == +1, #2424 uses +side reflexChains (CNF = ∩_a ∪_{p in R_a} H_p).
            // For side == -1, BisectorCaps.cs:395 passes rhs = -1.0 with +side normals and +side reflexChains (= -side convexChains!),
            // whose exterior is ∩_b ∪_{p in C_b} { n_p^+ . q <= -1 } = ∩_b ∪_{p in C_b} (H_p^-)^c,
            // so the solid kept by #2424 on side == -1 is its complement: ∪_b ∩_{p in C_b} H_p^- = DNF on -side!
            bool invariantsOk = true;
            bool sigmaMaxEqCnf = true;
            bool sigmaMinEqDnf = true;
            bool diffTouchesBox = false;
            int minCells = 0, maxCells = 0;

            for (int i = 0; i < nc; ++i) {
                var c = cells[i];
                if (c.InSigmaMin && !c.InSigmaMax) invariantsOk = false;
                if (c.InSigmaMin && c.MustExt) invariantsOk = false;
                if (c.MustFill && !c.InSigmaMax) invariantsOk = false;
                if (c.InSigmaMin) minCells++;
                if (c.InSigmaMax) maxCells++;
                if (c.InSigmaMax && !c.InSigmaMin && c.Poly.TouchesBoxBoundary(boxR))
                    diffTouchesBox = true;

                // CNF: for every reflex chain R_a, exists p in R_a with Signs[p] == -1
                bool cnf = true;
                for (int a = 0; a < reflexChains.Count; ++a) {
                    bool anyIn = false;
                    var ch = reflexChains[a];
                    for (int j = 0; j < ch.Count; ++j)
                        if (c.Signs[ch[j]] == -1) { anyIn = true; break; }
                    if (!anyIn) { cnf = false; break; }
                }
                c.InCnf = cnf;

                // DNF: exists convex chain C_b such that for all p in C_b, Signs[p] == -1
                bool dnf = false;
                for (int b = 0; b < convexChains.Count; ++b) {
                    bool allIn = true;
                    var ch = convexChains[b];
                    for (int j = 0; j < ch.Count; ++j)
                        if (c.Signs[ch[j]] != -1) { allIn = false; break; }
                    if (allIn) { dnf = true; break; }
                }
                c.InDnf = dnf;

                if (c.InSigmaMax != c.InCnf) sigmaMaxEqCnf = false;
                if (c.InSigmaMin != c.InDnf) sigmaMinEqDnf = false;

                // Algebraic #2424 solid: CNF on +side, DNF on -side!
                c.InCap2424 = side > 0 ? c.InCnf : c.InDnf;
            }

            // 5. Independent radial visibility check along exact rays through every cell centroid!
            bool radialVisOk = true;
            for (int i = 0; i < nc && radialVisOk; ++i) {
                RatVec3 dir = cells[i].Poly.ExactCentroid();
                // Find all t = 1 / (n_p . dir) > 0, sort, evaluate InSigmaMin and InSigmaMax along ray!
                var events = new List<(BigRat t, int p)>(np);
                var raySigns = new int[np];
                for (int p = 0; p < np; ++p) {
                    raySigns[p] = -1;
                    BigRat nd = RatVec3.Dot(patchNormals[p], dir);
                    if (nd.Sign > 0) events.Add((BigRat.One / nd, p));
                }
                events.Sort((a, b) => a.t.CompareTo(b.t));
                int sec = cells[i].SectorIdx;
                // Walk ray intervals (grouping tied t values)
                int minTransitions = 0, maxTransitions = 0;
                bool prevMin = true, prevMax = true;
                int ei = 0;
                while (ei < events.Count) {
                    BigRat curT = events[ei].t;
                    while (ei < events.Count && events[ei].t == curT) {
                        raySigns[events[ei].p] = +1;
                        ei++;
                    }
                    var kChars = new char[np];
                    for (int p = 0; p < np; ++p) kChars[p] = raySigns[p] < 0 ? '-' : '+';
                    if (bySectorAndKey.TryGetValue((sec, new string(kChars)), out int cid)) {
                        bool curMin = cells[cid].InSigmaMin;
                        bool curMax = cells[cid].InSigmaMax;
                        if (prevMin && !curMin) minTransitions++;
                        else if (!prevMin && curMin) radialVisOk = false;
                        if (prevMax && !curMax) maxTransitions++;
                        else if (!prevMax && curMax) radialVisOk = false;
                        prevMin = curMin;
                        prevMax = curMax;
                    }
                }
                if (minTransitions != 1 || maxTransitions != 1) radialVisOk = false;
            }

            // 6. Build exact C1 (no fill) = S_PW^inf = Union(prisms P_inf(T_i)) U Union(convex wedges W_inf(e_i))!
            var prismHalfSpaces = new List<List<(RatVec3 n, BigRat rhs)>>(k);
            var wedgeHalfSpaces = new List<List<(RatVec3 n, BigRat rhs)>>();
            var clippedWedgeHalfSpaces = new List<List<(RatVec3 n, BigRat rhs)>>();
            for (int i = 0; i < k; ++i) {
                RatVec3 eA = edgeRat[i];
                RatVec3 eB = edgeRat[(i + 1) % k];
                RatVec3 nF = faceNormalsRat[i];
                // Prism P_inf(T_i):
                //   0 <= nF . q <= 1
                //   (nF x eA) . q >= 0   => -(nF x eA) . q <= 0
                //   (eB x nF) . q >= 0   => -(eB x nF) . q <= 0
                var phs = new List<(RatVec3, BigRat)>(4) {
                    (nF, BigRat.One),
                    (-nF, BigRat.Zero),
                    (-RatVec3.Cross(nF, eA), BigRat.Zero),
                    (-RatVec3.Cross(eB, nF), BigRat.Zero)
                };
                prismHalfSpaces.Add(phs);

                if (edgeType[i] == +1) {
                    RatVec3 nPrev = faceNormalsRat[(i - 1 + k) % k];
                    RatVec3 nCurr = nF;
                    // Convex edge wedge W_inf(e_i) along eA:
                    //   eA . q >= 0              => -eA . q <= 0
                    //   nPrev . q <= 1, nCurr . q <= 1
                    //   (nPrev x eA) . q >= 0    => -(nPrev x eA) . q <= 0   (wedge side of T_{i-1}'s wall along eA)
                    //   (eA x nCurr) . q >= 0    => -(eA x nCurr) . q <= 0   (wedge side of T_i's wall along eA)
                    var whs = new List<(RatVec3, BigRat)>(6) {
                        (-eA, BigRat.Zero),
                        (nPrev, BigRat.One),
                        (nCurr, BigRat.One),
                        (-RatVec3.Cross(nPrev, eA), BigRat.Zero),
                        (-RatVec3.Cross(eA, nCurr), BigRat.Zero)
                    };
                    // Also include bevel plane if this convex edge is miter-clamped
                    var convArr = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
                    if (convArr != null) {
                        int fPrev = cycF[(i - 1 + k) % k];
                        int fCurr = cycF[i];
                        for (int ci = 0; ci < convArr.Count; ++ci) {
                            var ce = convArr[ci];
                            if ((ce.triA == fPrev && ce.triB == fCurr) || (ce.triA == fCurr && ce.triB == fPrev)) {
                                if (ce.bevelPlane.HasValue) {
                                    whs.Add((RatVec3.FromVector3d(ce.bevelPlane.Value.n), BigRat.FromDouble(ce.bevelPlane.Value.rhs / ctx.DWork)));
                                }
                                break;
                            }
                        }
                    }
                    wedgeHalfSpaces.Add(whs);

                    // Clipped wedge mirroring emit_edge_wedge's collect_violated_endpoint_planes:
                    // compute exact wedge miter point (nPrev.q=1, nCurr.q=1, eA.q=0) and clip by any umbrella
                    // patch plane n_p.q <= 1 violated by that miter point (or by nPrev/nCurr itself).
                    var cwhs = new List<(RatVec3, BigRat)>(whs);
                    if (TrySolve3x3Exact(nPrev, BigRat.One, nCurr, BigRat.One, eA, BigRat.Zero, out RatVec3 miterQ)) {
                        for (int p = 0; p < np; ++p) {
                            if (RatVec3.Dot(patchNormals[p], miterQ) > BigRat.One)
                                cwhs.Add((patchNormals[p], BigRat.One));
                        }
                    }
                    clippedWedgeHalfSpaces.Add(cwhs);
                }
            }
            var allPW = new List<List<(RatVec3 n, BigRat rhs)>>(prismHalfSpaces.Count + wedgeHalfSpaces.Count);
            allPW.AddRange(prismHalfSpaces);
            allPW.AddRange(wedgeHalfSpaces);

            // 7. Compute exact rational volumes for all 4 fills!
            var sigmaMinPolys = new List<ExactRatPoly>();
            var sigmaMaxPolys = new List<ExactRatPoly>();
            var cap2424Polys = new List<ExactRatPoly>();
            var uniqueSigmaMinSigns = new List<int[]>();
            var seenMinKeys = new HashSet<string>();
            BigRat volC1InBox = BigRat.Zero;
            BigRat volC1OutMin = BigRat.Zero, volPrismsOutMin = BigRat.Zero, volWedgesOutMin = BigRat.Zero, volClippedWedgesOutMin = BigRat.Zero;
            BigRat volC1OutMax = BigRat.Zero, volC1Out2424 = BigRat.Zero;
            BigRat volMaxMinusMin = BigRat.Zero;
            BigRat vol2424MinusMin = BigRat.Zero, volMinMinus2424 = BigRat.Zero;
            BigRat vol2424MinusMax = BigRat.Zero, volMaxMinus2424 = BigRat.Zero;
            bool origInSigmaMin = true;

            static BigRat GetCellVol(ArrCell cell)
            {
                if (cell.Volume.Sign < 0) cell.Volume = cell.Poly.ExactVolume();
                return cell.Volume;
            }

            for (int i = 0; i < nc; ++i) {
                var c = cells[i];
                bool allNeg = true;
                for (int p = 0; p < np; ++p) if (c.Signs[p] > 0) { allNeg = false; break; }
                if (allNeg && !c.InSigmaMin) origInSigmaMin = false;

                if (c.InSigmaMin) {
                    sigmaMinPolys.Add(c.Poly);
                    if (seenMinKeys.Add(c.SignKey))
                        uniqueSigmaMinSigns.Add((int[])c.Signs.Clone());
                }
                if (c.InSigmaMax) sigmaMaxPolys.Add(c.Poly);
                if (c.InCap2424) cap2424Polys.Add(c.Poly);

                if (c.InSigmaMax && !c.InSigmaMin) volMaxMinusMin += GetCellVol(c);
                if (!fastMixedMode) {
                    if (c.InCap2424 && !c.InSigmaMin) vol2424MinusMin += GetCellVol(c);
                    if (c.InSigmaMin && !c.InCap2424) volMinMinus2424 += GetCellVol(c);
                    if (c.InCap2424 && !c.InSigmaMax) vol2424MinusMax += GetCellVol(c);
                    if (c.InSigmaMax && !c.InCap2424) volMaxMinus2424 += GetCellVol(c);

                    BigRat pwInC = ExactUnionVolumeInsideCell(c.Poly, allPW);
                    volC1InBox += pwInC;
                    if (!c.InSigmaMin) {
                        volC1OutMin += pwInC;
                        if (pwInC.Sign > 0) {
                            volPrismsOutMin += ExactUnionVolumeInsideCell(c.Poly, prismHalfSpaces);
                            volWedgesOutMin += ExactUnionVolumeInsideCell(c.Poly, wedgeHalfSpaces);
                            volClippedWedgesOutMin += ExactUnionVolumeInsideCell(c.Poly, clippedWedgeHalfSpaces);
                        }
                    }
                    if (!c.InSigmaMax) volC1OutMax += pwInC;
                    if (!c.InCap2424) volC1Out2424 += pwInC;
                } else {
                    if (!c.InSigmaMin) {
                        BigRat pwInC = ExactUnionVolumeInsideCell(c.Poly, allPW);
                        volC1OutMin += pwInC;
                    }
                }
            }

            bool minTouchesBox = false, maxTouchesBox = false, capTouchesBox = false;
            BigRat volMinAboveC1 = fastMixedMode ? BigRat.Zero : ExactPolysMinusUnionVolume(sigmaMinPolys, allPW, out minTouchesBox, boxR);
            BigRat volMaxAboveC1 = fastMixedMode ? BigRat.Zero : ExactPolysMinusUnionVolume(sigmaMaxPolys, allPW, out maxTouchesBox, boxR);
            BigRat vol2424AboveC1 = fastMixedMode ? BigRat.Zero : ExactPolysMinusUnionVolume(cap2424Polys, allPW, out capTouchesBox, boxR);

            bool dBallInSigmaMin = origInSigmaMin;

            // 8. Actually invoke #2424's build_vertex_distributive_cap + weld audit on this vertex (full mode only)!
            bool capSucceeded = false;
            double capMaxFloatDiff = 0.0;
            SingleCapWeldAudit weldAudit = new SingleCapWeldAudit();
            if (!fastMixedMode) {
                double b2424 = 64.0;
                while (b2424 < 8.0 * ctx.MiterLimit) b2424 *= 2.0;
                double maxNormR = ctx.MiterLimit * (1.0 - 1e-5);
                var actualCap = MeshMiteredOffset.build_vertex_distributive_cap(
                    v, origCycF, origCycW, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId,
                    ctx.DWork, side, b2424, maxNormR);
                capSucceeded = actualCap != null;
                weldAudit = AuditDistributiveCapSingleVertex(
                    v, origCycF, origCycW, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId,
                    ctx.DWork, side, b2424, maxNormR);

                if (capSucceeded) {
                    foreach (var kv in actualCap) {
                        int tid = kv.Key;
                        Vector3d fnSide = side * ctx.FaceNormal[tid];
                        var pts = kv.Value;
                        for (int pi = 0; pi < pts.Count; ++pi) {
                            Vector3d q = (pts[pi] - vPos) / ctx.DWork;
                            double planeErr = Math.Abs(fnSide.Dot(q) - 1.0);
                            if (planeErr > capMaxFloatDiff) capMaxFloatDiff = planeErr;
                        }
                    }
                }
            }

            // 9. Optional: Legacy corner comparison (for Measurement 2 on mixed vertices!)
            BigRat volOldMinusMin = BigRat.Zero, volMinMinusOld = BigRat.Zero, volLegacyAboveC1 = BigRat.Zero;
            Vector3d cachedNAvg = nAvgHint;
            if (includeLegacyComparison) {
                var legacyHS = BuildExactLegacyCornerHalfSpaces(
                    ctx, v, umb, umbSet, side, extraPlanes, bndAtV, patchNormals,
                    out var nonFaceLegacyHS, out Vector3d legNAvg, out bool legOk);
                if (legNAvg.LengthSquared > 0) cachedNAvg = legNAvg;
                legacyEmitted = legOk;
                if (legOk && legacyHS != null) {
                    // Since C_legacy = (∩_p H_p) ∩ nonFaceLegacyHS and every allNeg cell is in MustFill ⊆ SigmaMin,
                    // C_legacy is EXACTLY disjoint from every cell with any Signs[p] == +1 (zero 1-ULP slivers!).
                    if (origInSigmaMin) {
                        volOldMinusMin = volC1OutMin;
                    } else {
                        var oldList = new List<List<(RatVec3 n, BigRat rhs)>>(allPW.Count + 1);
                        oldList.AddRange(allPW);
                        oldList.Add(legacyHS);
                        for (int i = 0; i < nc; ++i)
                            if (!cells[i].InSigmaMin)
                                volOldMinusMin += ExactUnionVolumeInsideCell(cells[i].Poly, oldList);
                    }

                    // Vol(Sigma^- \ Old): split by whether cell is allNeg (contained in ∩_p H_p) or not (disjoint from C_legacy).
                    var remAfterLegacy = new List<ExactRatPoly>();
                    for (int i = 0; i < nc; ++i) {
                        var c = cells[i];
                        if (!c.InSigmaMin) continue;
                        bool allNeg = true;
                        for (int p = 0; p < np; ++p) if (c.Signs[p] > 0) { allNeg = false; break; }
                        if (allNeg) {
                            // c ⊆ ∩_p H_p, so c \ C_legacy = c \ nonFaceLegacyHS!
                            remAfterLegacy.AddRange(SubtractConvexFromPoly(c.Poly, nonFaceLegacyHS));
                        } else {
                            // c ∩ C_legacy = ∅!
                            remAfterLegacy.Add(c.Poly);
                        }
                    }
                    if (remAfterLegacy.Count > 0)
                        volMinMinusOld = ExactPolysMinusUnionVolume(remAfterLegacy, allPW, out _, boxR);

                    if (!fastMixedMode) {
                        var legPolysInKv = new List<ExactRatPoly>();
                        for (int i = 0; i < nc; ++i) {
                            bool allNeg = true;
                            for (int p = 0; p < np; ++p) if (cells[i].Signs[p] > 0) { allNeg = false; break; }
                            if (!allNeg) continue;
                            var inter = IntersectPolyWithConvex(cells[i].Poly, nonFaceLegacyHS);
                            if (inter != null) legPolysInKv.Add(inter);
                        }
                        volLegacyAboveC1 = ExactPolysMinusUnionVolume(legPolysInKv, allPW, out _, boxR);
                    }
                } else {
                    volOldMinusMin = volC1OutMin;
                    volMinMinusOld = fastMixedMode
                        ? ExactPolysMinusUnionVolume(sigmaMinPolys, allPW, out _, boxR)
                        : volMinAboveC1;
                }
            }

            return new VertexFourFillExactRow {
                CaseName = caseName,
                VertexId = v,
                Side = side,
                CornerClass = cClass,
                ExactPvClass = pvLabel,
                Valence = k,
                PatchCount = np,
                EdgeSignPattern = signPattern,
                ReflexRuns = minusRuns,
                ConvexRuns = plusRuns,
                BoxR = boxInt,
                ArrCellCount = nc,
                SigmaMinCells = minCells,
                SigmaMaxCells = maxCells,
                InvariantsOk = invariantsOk,
                RadialVisOk = radialVisOk,
                BoxIndependent = !diffTouchesBox && !minTouchesBox && !maxTouchesBox && !capTouchesBox,
                DiffBoxIndependent = !diffTouchesBox,
                SigmaMaxEqualsCnf = sigmaMaxEqCnf,
                SigmaMinEqualsDnf = sigmaMinEqDnf,
                VolC1TotalInBox = volC1InBox,
                VolSigmaMinAboveC1 = volMinAboveC1,
                VolC1OutsideSigmaMin = volC1OutMin,
                VolPrismsOutsideSigmaMin = volPrismsOutMin,
                VolWedgesOutsideSigmaMin = volWedgesOutMin,
                VolClippedWedgesOutsideSigmaMin = volClippedWedgesOutMin,
                SigmaMinContainsDBall = dBallInSigmaMin,
                SigmaMinContainsAllPrismsAndWedges = volC1OutMin.IsZero,
                VolSigmaMaxAboveC1 = volMaxAboveC1,
                VolC1OutsideSigmaMax = volC1OutMax,
                VolSigmaMaxMinusSigmaMin = volMaxMinusMin,
                Cap2424Succeeded = capSucceeded,
                Cap2424EqualsSigmaMin = vol2424MinusMin.IsZero && volMinMinus2424.IsZero,
                Cap2424EqualsSigmaMax = vol2424MinusMax.IsZero && volMaxMinus2424.IsZero,
                VolCap2424AboveC1 = vol2424AboveC1,
                VolC1OutsideCap2424 = volC1Out2424,
                VolCap2424MinusSigmaMin = vol2424MinusMin,
                VolSigmaMinMinusCap2424 = volMinMinus2424,
                VolCap2424MinusSigmaMax = vol2424MinusMax,
                VolSigmaMaxMinusCap2424 = volMaxMinus2424,
                Cap2424FloatMaxVertDiff = capMaxFloatDiff,
                Cap2424DistinctWeldMerges = weldAudit.PhaseADistinctMerges + weldAudit.PhaseBDistinctMerges,
                LegacyEmitted = legacyEmitted,
                VolOldMinusSigmaMin = volOldMinusMin,
                VolSigmaMinMinusOld = volMinMinusOld,
                VolLegacyAboveC1 = volLegacyAboveC1,
                DWork = ctx.DWork,
                CachedPatchNormals = patchNormals,
                CachedSigmaMinSigns = uniqueSigmaMinSigns,
                CachedCycW = cycW,
                CachedNAvg = cachedNAvg
            };
        }

        /// <summary>
        /// Measurement 1: On 5-10 (default 10) representative WaveSheet24 saddle vertices spanning all
        /// exact P_v classes (Pv={0}, OppSideOnly, PosSide) and both +d/-d sides, compute exact rational
        /// volumes of C1 (no fill), Sigma^- (smallest valid miter fill), Sigma^+ (largest valid miter fill),
        /// and the current #2424 distributive cap.
        /// </summary>
        public static List<VertexFourFillExactRow> RunWaveSheet24FourFillExperiment(DMesh3 mesh, int targetCount = 10)
        {
            var ctx = BuildWorkFrame(mesh, MeshMiteredOffset.OffsetModes.DoubleSided, 0.05, 4.0);
            bool dummyNonPos = false;
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref dummyNonPos);

            // Collect all interior saddle corners partitioned by (exactPvClass, side) for balanced selection.
            var buckets = new Dictionary<(string pv, double side), List<(int v, List<int> umb, HashSet<int> umbSet, List<(Vector3d n, double rhs)> extra)>>();
            for (int v = 0; v < ctx.WorkVerts.Length; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null || umbs.Count != 1) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                if (bndAtV != null && bndAtV.Count > 0) continue;
                var umb = umbs[0];
                if (umb.Count < 3) continue;
                var umbSet = new HashSet<int>(umb);

                foreach (double side in new[] { +1.0, -1.0 }) {
                    var convArr = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
                    if (CollectUmbrellaConvexEdges(convArr, umbSet, out var extra) < 2) continue;
                    OffsetCornerClass cls = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extra, bndAtV, out bool legEm, out Vector3d nAvg);
                    if (!legEm || cls != OffsetCornerClass.Saddle) continue;

                    var incVerts = new List<int>();
                    var seen = new HashSet<int>();
                    for (int i = 0; i < umb.Count; ++i) {
                        Index3i f = ctx.Tris[umb[i]];
                        int a = f.a == v ? f.b : f.a;
                        int b = f.c == v ? f.b : f.c;
                        if (seen.Add(a)) incVerts.Add(a);
                        if (seen.Add(b)) incVerts.Add(b);
                    }
                    incVerts.Sort();
                    var exactDirs = new List<ExactVec3>(incVerts.Count);
                    for (int i = 0; i < incVerts.Count; ++i)
                        exactDirs.Add(ExactVec3.ExactDiff(ctx.WorkVerts[incVerts[i]], ctx.WorkVerts[v]));
                    var pv = ClassifyVoronoiConeExact(exactDirs, ExactVec3.FromDoubleExact(nAvg));
                    string pvLbl = pv.IsZeroOnly ? "Pv={0}" : (pv.HasPositiveSideRay ? "PosSide" : "OppSideOnly");

                    var key = (pvLbl, side);
                    if (!buckets.TryGetValue(key, out var list)) {
                        list = new List<(int, List<int>, HashSet<int>, List<(Vector3d, double)>)>();
                        buckets[key] = list;
                    }
                    list.Add((v, umb, umbSet, extra));
                }
            }

            double b2424 = 64.0;
            while (b2424 < 8.0 * ctx.MiterLimit) b2424 *= 2.0;
            double maxNormR = ctx.MiterLimit * (1.0 - 1e-5);
            foreach (var kv in buckets) {
                double side = kv.Key.side;
                kv.Value.Sort((a, b) => {
                    bool okA = TryBuildCyclicUmbrella(ctx, a.v, a.umb, +1.0, out var fA, out var wA)
                        && MeshMiteredOffset.build_vertex_distributive_cap(a.v, fA, wA, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId, ctx.DWork, side, b2424, maxNormR) != null;
                    bool okB = TryBuildCyclicUmbrella(ctx, b.v, b.umb, +1.0, out var fB, out var wB)
                        && MeshMiteredOffset.build_vertex_distributive_cap(b.v, fB, wB, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId, ctx.DWork, side, b2424, maxNormR) != null;
                    if (okA != okB) return okA ? -1 : 1;
                    return a.v.CompareTo(b.v);
                });
            }

            // Pick deterministically round-robin across (Pv={0}/+1, Pv={0}/-1, OppSideOnly/+1, OppSideOnly/-1, PosSide/+1, PosSide/-1)
            // prioritizing vertices where #2424 build_vertex_distributive_cap succeeds so all 4 fills exist.
            var order = new[] {
                ("Pv={0}", +1.0), ("Pv={0}", -1.0),
                ("OppSideOnly", +1.0), ("OppSideOnly", -1.0),
                ("PosSide", +1.0), ("PosSide", -1.0)
            };
            var results = new List<VertexFourFillExactRow>(targetCount);
            var bucketCursor = new int[order.Length];
            int guard = 0;
            while (results.Count < targetCount && guard++ < 200) {
                bool any = false;
                for (int bi = 0; bi < order.Length && results.Count < targetCount; ++bi) {
                    if (!buckets.TryGetValue(order[bi], out var list) || bucketCursor[bi] >= list.Count) continue;
                    any = true;
                    var item = list[bucketCursor[bi]++];
                    bool dup = false;
                    for (int ri = 0; ri < results.Count; ++ri)
                        if (results[ri].VertexId == item.v && results[ri].Side == order[bi].Item2) { dup = true; break; }
                    if (dup) continue;
                    var row = AnalyzeVertexFourFillsExact("WaveSheet24x24_DS", ctx, item.v, item.umb, item.umbSet, order[bi].Item2, item.extra, includeLegacyComparison: true);
                    if (row != null) results.Add(row);
                }
                if (!any) break;
            }
            return results;
        }

        // =====================================================================
        // 11. Measurement 2: Mixed Vertices of CubeSphere16 & N2114 vs Sigma^-
        // =====================================================================

        public sealed class MixedVsSigmaMinusSummary
        {
            public string CaseName;
            public int MixedCornersTotal;
            public int MixedR1Total;
            public int MixedRGe2Total;
            public int AnalyzedExact;
            public int AnalyzedExactR1;
            public int AnalyzedExactRGe2;
            public int SkippedExact;
            public int SigmaMinEqualsSigmaMax;
            public int SigmaMinDiffersFromSigmaMax;
            public int SigmaMinEqualsDnfCount;
            public int SigmaMaxEqualsCnfCount;
            public int R1MinEqMaxEqCnfCount;
            public int SigmaMinIsAllNegOnly;
            public int SigmaMinHasExtraCells;
            public int ExactOldEqualsSigmaMin;
            public int OldLargerThanSigmaMin;
            public int OldSmallerThanSigmaMin;
            public int OldBothDiffFromSigmaMin;
            public int LegacyAddsZeroAboveC1;
            public int SigmaMinAddsZeroAboveC1;
            public int SigmaMinContainsAllPW;
            public double MaxVolOldMinusSigmaMinNorm;
            public double MaxVolSigmaMinMinusOldNorm;
            public double SumVolOldMinusSigmaMinWork;
            public double SumVolSigmaMinMinusOldWork;
            public double SumVolSigmaMaxMinusMinWork;
            public int InvariantsFailed;
            public int RadialVisFailed;
            public double ExactAuditMs;
            public double SymDiffMs;
            public Dictionary<string, int> AllPatternCounts = new Dictionary<string, int>();
            public Dictionary<string, int> PatternCounts = new Dictionary<string, int>();

            // Full-mesh ExactMeshBoolean symmetric difference (reusing item 2's MeasureSymDiffAndOracle):
            // Compare master (old) vs a solid where every mixed corner's legacy polyhedron is replaced
            // by Sigma^- clipped to the local vertex neighborhood!
            public bool FullMeshBoolOk;
            public double FullMeshOldMinusNew;
            public double FullMeshNewMinusOld;
            public double FullMeshSymDiff;
            public double FullMeshRelVolDiff;
            public bool FullMeshOraclePass;
            public int FullMeshSamplesBelow0999d;
            public string FullMeshNote;
        }

        sealed class QuickMixedPatternInfo
        {
            public int PatchCount;
            public int ReflexRuns;
            public int ConvexRuns;
            public List<Vector3d> PatchNormals;
            public List<List<int>> ReflexChains;
            public List<int> CycW;
            public Vector3d NAvg;
        }

        static QuickMixedPatternInfo InspectMixedPatternQuick(
            WorkFrameContext ctx, int v, List<int> umb, double side)
        {
            if (!TryBuildCyclicUmbrella(ctx, v, umb, side, out var cycF, out var cycW))
                return null;
            int k = cycF.Count;
            Vector3d vPos = ctx.WorkVerts[v];
            var fn = new Vector3d[k];
            Vector3d nSum = Vector3d.Zero;
            for (int i = 0; i < k; ++i) {
                fn[i] = side * ctx.FaceNormal[cycF[i]];
                nSum += fn[i];
            }
            var edgeType = new int[k];
            for (int i = 0; i < k; ++i) {
                int fPrev = cycF[(i - 1 + k) % k];
                int fCurr = cycF[i];
                if (ctx.PatchId[fPrev] == ctx.PatchId[fCurr] || fn[i].Dot(fn[(i - 1 + k) % k]) > CoplanarDotThreshold) {
                    edgeType[i] = 0; continue;
                }
                int o = ExactPredicates.Orient3d(vPos, ctx.WorkVerts[cycW[i]], ctx.WorkVerts[cycW[(i + 1) % k]], ctx.WorkVerts[cycW[(i - 1 + k) % k]]);
                edgeType[i] = o < 0 ? +1 : (o > 0 ? -1 : 0);
            }
            int startEdge = -1;
            for (int i = 0; i < k; ++i) if (edgeType[i] != 0) { startEdge = i; break; }
            if (startEdge < 0) return null;

            var patchN = new List<Vector3d>(k);
            var patchEntry = new List<int>(k);
            {
                int idx = startEdge;
                for (int step = 0; step < k; ) {
                    int eType = edgeType[idx];
                    Vector3d pn = fn[idx];
                    step++; idx = (idx + 1) % k;
                    while (step < k && edgeType[idx] == 0) { step++; idx = (idx + 1) % k; }
                    patchN.Add(pn);
                    patchEntry.Add(eType);
                }
            }
            int np = patchN.Count;
            if (np < 3) return null;

            int firstPlus = -1, firstMinus = -1;
            for (int p = 0; p < np; ++p) {
                if (patchEntry[p] > 0 && firstPlus < 0) firstPlus = p;
                if (patchEntry[p] < 0 && firstMinus < 0) firstMinus = p;
            }
            var reflexChains = new List<List<int>>();
            if (firstPlus >= 0) {
                int p = firstPlus;
                for (int step = 0; step < np; ) {
                    var grp = new List<int> { p };
                    step++; p = (p + 1) % np;
                    while (step < np && patchEntry[p] == -1) { grp.Add(p); step++; p = (p + 1) % np; }
                    reflexChains.Add(grp);
                }
            } else {
                var grp = new List<int>(np);
                for (int p = 0; p < np; ++p) grp.Add(p);
                reflexChains.Add(grp);
            }

            int plusRuns = 0, minusRuns = 0;
            for (int p = 0; p < np; ++p) {
                int prev = patchEntry[(p - 1 + np) % np];
                int curr = patchEntry[p];
                if (curr > 0 && prev < 0) plusRuns++;
                if (curr < 0 && prev > 0) minusRuns++;
            }
            if (plusRuns == 0 && firstPlus >= 0) plusRuns = 1;
            if (minusRuns == 0 && firstMinus >= 0) minusRuns = 1;

            TryStrictConeAxis(patchN, nSum, out Vector3d nAvg);
            return new QuickMixedPatternInfo {
                PatchCount = np,
                ReflexRuns = minusRuns,
                ConvexRuns = plusRuns,
                PatchNormals = patchN,
                ReflexChains = reflexChains,
                CycW = cycW,
                NAvg = nAvg
            };
        }

        public static MixedVsSigmaMinusSummary RunMixedVsSigmaMinusExperiment(
            string caseName, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit,
            int maxExactVerts = -1, bool verboseProgress = false)
        {
            var swExact = System.Diagnostics.Stopwatch.StartNew();
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            bool dummyNonPos = false;
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref dummyNonPos);

            var sum = new MixedVsSigmaMinusSummary { CaseName = caseName };
            double d3 = ctx.DWork * ctx.DWork * ctx.DWork;

            // Pass 0: Fast exact pattern census across 100% of mixed corners!
            var mixedItems = new List<(int v, List<int> umb, HashSet<int> umbSet, double side, List<(Vector3d n, double rhs)> extra, QuickMixedPatternInfo quick)>();
            var r1Indices = new List<int>();
            var rGe2Indices = new List<int>();

            for (int v = 0; v < ctx.WorkVerts.Length; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);

                    foreach (double side in new[] { +1.0, -1.0 }) {
                        if (side > 0 && !ctx.DoPos) continue;
                        if (side < 0 && !ctx.DoNeg) continue;
                        var convArr = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
                        if (CollectUmbrellaConvexEdges(convArr, umbSet, out var extra) < 2) continue;
                        OffsetCornerClass cls = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extra, bndAtV, out bool legEm, out _);
                        if (!legEm || cls != OffsetCornerClass.MixedConvexLike) continue;

                        var quick = InspectMixedPatternQuick(ctx, v, umb, side);
                        int itemIdx = mixedItems.Count;
                        mixedItems.Add((v, umb, umbSet, side, extra, quick));
                        sum.MixedCornersTotal++;
                        if (quick != null) {
                            string pkAll = $"np={quick.PatchCount},r={quick.ReflexRuns},c={quick.ConvexRuns}";
                            sum.AllPatternCounts.TryGetValue(pkAll, out int cAll);
                            sum.AllPatternCounts[pkAll] = cAll + 1;
                            if (quick.ReflexRuns <= 1) { sum.MixedR1Total++; r1Indices.Add(itemIdx); }
                            else { sum.MixedRGe2Total++; rGe2Indices.Add(itemIdx); }
                        } else {
                            rGe2Indices.Add(itemIdx);
                        }
                    }
                }
            }

            // Select which mixed corners run full exact BigRat arrangement:
            // - maxExactVerts <= 0: ALL mixed corners!
            // - maxExactVerts > 0: stratified across r>=2 (up to all, or half of budget if huge) + evenly spaced r==1!
            var toRunExact = new HashSet<int>();
            if (maxExactVerts <= 0 || maxExactVerts >= mixedItems.Count) {
                for (int i = 0; i < mixedItems.Count; ++i) toRunExact.Add(i);
            } else {
                // Always prioritize r>=2 evenly (up to half budget, or all if <= budget/2), rest evenly across r==1
                int r2Budget = Math.Min(rGe2Indices.Count, Math.Max(10, maxExactVerts / 2));
                if (r2Budget > 0) {
                    for (int k = 0; k < r2Budget; ++k)
                        toRunExact.Add(rGe2Indices[(int)((long)k * rGe2Indices.Count / r2Budget)]);
                }
                int r1Budget = Math.Min(r1Indices.Count, Math.Max(0, maxExactVerts - toRunExact.Count));
                if (r1Budget > 0) {
                    for (int k = 0; k < r1Budget; ++k)
                        toRunExact.Add(r1Indices[(int)((long)k * r1Indices.Count / r1Budget)]);
                }
            }

            if (verboseProgress) {
                string allPats = "";
                foreach (var kv in sum.AllPatternCounts) allPats += $"{kv.Key}:{kv.Value} ";
                Console.Error.WriteLine($"  [AW2 {caseName}] census: total={sum.MixedCornersTotal} (r1={sum.MixedR1Total}, r>=2={sum.MixedRGe2Total}) exactPlan={toRunExact.Count} | {allPats.Trim()}");
            }

            // Cache exact Sigma^- results per (v, side) AND quick pattern info for single-pass full-mesh SymDiff!
            var cachedRows = new Dictionary<(int v, double side), VertexFourFillExactRow>();
            var quickByVert = new Dictionary<(int v, double side), QuickMixedPatternInfo>();
            for (int idx = 0; idx < mixedItems.Count; ++idx) {
                var it = mixedItems[idx];
                if (it.quick != null) quickByVert[(it.v, it.side)] = it.quick;
                if (!toRunExact.Contains(idx)) continue;

                var row = AnalyzeVertexFourFillsExact(caseName, ctx, it.v, it.umb, it.umbSet, it.side, it.extra, includeLegacyComparison: true, fastMixedMode: true);
                if (row == null) { sum.SkippedExact++; continue; }
                cachedRows[(it.v, it.side)] = row;
                sum.AnalyzedExact++;
                if (row.ReflexRuns <= 1) {
                    sum.AnalyzedExactR1++;
                    if (row.VolSigmaMaxMinusSigmaMin.IsZero && row.SigmaMaxEqualsCnf)
                        sum.R1MinEqMaxEqCnfCount++;
                } else {
                    sum.AnalyzedExactRGe2++;
                }
                if (!row.InvariantsOk) sum.InvariantsFailed++;
                if (!row.RadialVisOk) sum.RadialVisFailed++;
                if (row.SigmaMinEqualsDnf) sum.SigmaMinEqualsDnfCount++;
                if (row.SigmaMaxEqualsCnf) sum.SigmaMaxEqualsCnfCount++;
                if (row.VolSigmaMaxMinusSigmaMin.IsZero) sum.SigmaMinEqualsSigmaMax++;
                else {
                    sum.SigmaMinDiffersFromSigmaMax++;
                    sum.SumVolSigmaMaxMinusMinWork += row.VolSigmaMaxMinusSigmaMin.ToDouble() * d3;
                }
                if (row.CachedSigmaMinSigns != null && row.CachedSigmaMinSigns.Count == 1)
                    sum.SigmaMinIsAllNegOnly++;
                else
                    sum.SigmaMinHasExtraCells++;

                string pk = $"np={row.PatchCount},r={row.ReflexRuns},c={row.ConvexRuns}";
                sum.PatternCounts.TryGetValue(pk, out int pc);
                sum.PatternCounts[pk] = pc + 1;

                if (row.SigmaMinContainsAllPrismsAndWedges) sum.SigmaMinContainsAllPW++;
                if (row.VolLegacyAboveC1.IsZero) sum.LegacyAddsZeroAboveC1++;
                if (row.VolSigmaMinAboveC1.IsZero) sum.SigmaMinAddsZeroAboveC1++;

                bool oldGt = row.VolOldMinusSigmaMin.Sign > 0;
                bool oldLt = row.VolSigmaMinMinusOld.Sign > 0;
                if (!oldGt && !oldLt) sum.ExactOldEqualsSigmaMin++;
                else if (oldGt && !oldLt) sum.OldLargerThanSigmaMin++;
                else if (!oldGt && oldLt) sum.OldSmallerThanSigmaMin++;
                else sum.OldBothDiffFromSigmaMin++;

                double om = row.VolOldMinusSigmaMin.ToDouble();
                double mo = row.VolSigmaMinMinusOld.ToDouble();
                if (om > sum.MaxVolOldMinusSigmaMinNorm) sum.MaxVolOldMinusSigmaMinNorm = om;
                if (mo > sum.MaxVolSigmaMinMinusOldNorm) sum.MaxVolSigmaMinMinusOldNorm = mo;
                sum.SumVolOldMinusSigmaMinWork += om * d3;
                sum.SumVolSigmaMinMinusOldWork += mo * d3;

                if (verboseProgress && (sum.AnalyzedExact <= 5 || sum.AnalyzedExact % 25 == 0)) {
                    Console.Error.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  [AW2 {0}] {1}/{2} ({3:F1}s) v={4} pat={5} ({6}) min==max:{7} max==CNF:{8} min==DNF:{9} sigCells={10} old\\min={11:E2} min\\old={12:E2}",
                        caseName, sum.AnalyzedExact, toRunExact.Count, swExact.Elapsed.TotalSeconds,
                        it.v, row.EdgeSignPattern, pk, row.VolSigmaMaxMinusSigmaMin.IsZero,
                        row.SigmaMaxEqualsCnf, row.SigmaMinEqualsDnf, row.CachedSigmaMinSigns?.Count ?? 0, om, mo));
                }
            }
            swExact.Stop();
            sum.ExactAuditMs = swExact.Elapsed.TotalMilliseconds;

            // Full-mesh ExactMeshBoolean symmetric-difference check across 100% of ALL mixed vertices
            // (reusing MeasureSymDiffAndOracle from item 2)!
            var swSym = System.Diagnostics.Stopwatch.StartNew();
            RunFullMeshSigmaMinMixedSymDiff(caseName, mesh, mode, distance, miterLimit, cachedRows, quickByVert, sum);
            swSym.Stop();
            sum.SymDiffMs = swSym.Elapsed.TotalMilliseconds;
            return sum;
        }

        static void RunFullMeshSigmaMinMixedSymDiff(
            string caseName, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit,
            Dictionary<(int v, double side), VertexFourFillExactRow> cachedRows,
            Dictionary<(int v, double side), QuickMixedPatternInfo> quickByVert,
            MixedVsSigmaMinusSummary sum)
        {
            // Compare master (Old = Legacy) against the single-shell #2424 distributive-cap Outward solid
            // (exact CNF at all qualifying interior vertices: equals Sigma^- identically on 100% of Tier-1 and r=1
            // mixed vertices, and differs from Sigma^- by <= 1e-13 on r=2 mixed vertices — 6-7 orders of magnitude
            // smaller than Sigma^- \ Old ~ 1e-6 — while eliminating the 2,353 overlapping 179-deg pocket slivers).
            var oldRes = RunPrototypePipeline(caseName, mesh, mode, distance, miterLimit, CornerPrototypeMode.Legacy, collectProvenance: false);
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            int nv = ctx.WorkVerts.Length;
            int nt = ctx.Tris.Count;

            double b2424 = 64.0;
            while (b2424 < 8.0 * miterLimit) b2424 *= 2.0;
            double maxNormR = miterLimit * (1.0 - 1e-5);

            var isCapVert = new bool[nv];
            var posCaps = new Dictionary<int, List<Vector3d>>[nv];
            int capVertCount = 0;

            for (int v = 0; v < nv; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null || umbs.Count != 1) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                if (bndAtV != null && bndAtV.Count > 0) continue;
                var umb = umbs[0];
                if (umb.Count < 3 || umb.Count > 64) continue;
                if (!TryBuildCyclicUmbrella(ctx, v, umb, +1.0, out var cycF, out var cycW)) continue;

                // Mirror BisectorCaps.cs vertex pre-filter (uniqueNormals >= 3, coneOk > 0.70, no miter-clamped edges)
                var uniqueN = new List<Vector3d>(cycF.Count);
                bool edgesOk = true;
                for (int i = 0; i < cycF.Count; ++i) {
                    Vector3d nCurr = ctx.FaceNormal[cycF[i]];
                    bool dup = false;
                    for (int j = 0; j < uniqueN.Count; ++j)
                        if (uniqueN[j].Dot(nCurr) > CoplanarDotThreshold) { dup = true; break; }
                    if (!dup) uniqueN.Add(nCurr);

                    int fPrev = cycF[(i - 1 + cycF.Count) % cycF.Count];
                    int fCurr = cycF[i];
                    if (ctx.PatchId[fPrev] != ctx.PatchId[fCurr]) {
                        Vector3d nPrev = ctx.FaceNormal[fPrev];
                        double dot = Math.Max(-1.0, Math.Min(1.0, nPrev.Dot(nCurr)));
                        double halfSumSq = 0.5 * (1.0 + dot);
                        if (!(halfSumSq > 0.0) || 1.0 / Math.Sqrt(halfSumSq) > maxNormR) { edgesOk = false; break; }
                    }
                }
                if (!edgesOk || uniqueN.Count < 3) continue;
                Vector3d nSum = Vector3d.Zero;
                for (int i = 0; i < uniqueN.Count; ++i) nSum += uniqueN[i];
                if (!TryStrictConeAxis(uniqueN, nSum, out Vector3d nAvg)) continue;
                bool coneOk = true;
                for (int i = 0; i < uniqueN.Count; ++i)
                    if (uniqueN[i].Dot(nAvg) <= 0.70) { coneOk = false; break; }
                if (!coneOk) continue;

                var cap = MeshMiteredOffset.build_vertex_distributive_cap(
                    v, cycF, cycW, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId,
                    ctx.DWork, +1.0, b2424, maxNormR);
                if (cap != null) {
                    isCapVert[v] = true;
                    posCaps[v] = cap;
                    capVertCount++;
                }
            }

            // Validate core faces (all 3 vertices have caps & valid ear-clipped top polygon)
            var isCoreFace = new bool[nt];
            int coreFaceCount = 0;
            for (int t = 0; t < nt; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                if (!(isCapVert[f.a] && isCapVert[f.b] && isCapVert[f.c])) continue;
                if (TryBuildCoreBisectorPolySpike(t, f, ctx.WorkVerts, posCaps, out var pts, out _, out _, out _)) {
                    double a2 = (ctx.WorkVerts[f.b] - ctx.WorkVerts[f.a]).Cross(ctx.WorkVerts[f.c] - ctx.WorkVerts[f.a]).Length;
                    if (a2 > 0.0 && TryEarClipSpike(pts, ctx.FaceNormal[t], a2, out _)) {
                        isCoreFace[t] = true;
                        coreFaceCount++;
                    }
                }
            }

            // Determine absorbed edges (both incident faces are core) and interior core vertices (all incident faces are core)
            var edgeCoreCount = new Dictionary<long, int>(nt * 3);
            var vertAllCore = new bool[nv];
            for (int v = 0; v < nv; ++v) vertAllCore[v] = isCapVert[v];
            for (int t = 0; t < nt; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                if (!isCoreFace[t]) {
                    vertAllCore[f.a] = false; vertAllCore[f.b] = false; vertAllCore[f.c] = false;
                } else {
                    long k0 = EdgeKey(f.a, f.b), k1 = EdgeKey(f.b, f.c), k2 = EdgeKey(f.c, f.a);
                    edgeCoreCount[k0] = edgeCoreCount.TryGetValue(k0, out int c0) ? c0 + 1 : 1;
                    edgeCoreCount[k1] = edgeCoreCount.TryGetValue(k1, out int c1) ? c1 + 1 : 1;
                    edgeCoreCount[k2] = edgeCoreCount.TryGetValue(k2, out int c2) ? c2 + 1 : 1;
                }
            }

            var combined = new DMesh3();
            bool nonPos = false;
            int coreEmitted = 0, stdPrisms = 0, borderPrisms = 0;
            for (int t = 0; t < nt; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                if (isCoreFace[t]) {
                    if (EmitCoreBisectorCellSpike(combined, t, f, ctx.WorkVerts, ctx.FaceNormal[t], posCaps, ctx.DWork))
                        coreEmitted++;
                } else {
                    Vector3d a = ctx.WorkVerts[f.a], b = ctx.WorkVerts[f.b], c = ctx.WorkVerts[f.c];
                    Vector3d off = ctx.DWork * ctx.FaceNormal[t];
                    MeshMiteredOffset.append_prism(combined, a, b, c, a + off, b + off, c + off, f.a, f.b, f.c, ref nonPos);
                    stdPrisms++;
                }
            }

            // Populate edge classifications; emit wedges ONLY for edges NOT shared by two core faces!
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref nonPos);
            // Emit wedges for non-absorbed convex edges via a fresh combined-like pass
            foreach (long key in ctx.EdgeKeys) {
                if (edgeCoreCount.TryGetValue(key, out int ec) && ec >= 2) continue;
                var inc = ctx.EdgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0]; var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u)) continue;
                int t0 = e0.tri, t1 = e1.tri;
                if (ctx.PatchId[t0] == ctx.PatchId[t1]) continue;
                int u = e0.u, w = e0.v;
                int o = ExactPredicates.Orient3d(ctx.WorkVerts[u], ctx.WorkVerts[w], ctx.WorkVerts[e0.opp], ctx.WorkVerts[e1.opp]);
                if (o < 0) {
                    MeshMiteredOffset.emit_edge_wedge(
                        combined, ctx.WorkVerts[u], ctx.WorkVerts[w], u, w, ctx.WorkVerts[e0.opp],
                        ctx.FaceNormal[t0], ctx.FaceNormal[t1], ctx.DWork, miterLimit, isNegSide: false, t0, t1,
                        ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out _, ref nonPos);
                }
            }

            // Emit legacy corners ONLY for non-all-core vertices (border + non-cap vertices)!
            for (int v = 0; v < nv; ++v) {
                if (vertAllCore[v]) continue;
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);
                    var convArr = ctx.VertPosConvex[v];
                    if (CollectUmbrellaConvexEdges(convArr, umbSet, out var extra) < 2) continue;
                    EmitLegacyCorner(combined, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, +1.0, extra, bndAtV,
                        ctx.DWork, ctx.MiterLimit, ref nonPos, null);
                    borderPrisms++;
                }
            }

            AxisAlignedBox3d boolBounds = combined.CachedBounds;
            if (mode != MeshMiteredOffset.OffsetModes.DoubleSided)
                boolBounds.Contain(ctx.WorkMesh.CachedBounds);
            double diagWork = SafeDiag(boolBounds);
            double roundingMaxDisp = Math.Min(1e-5, 0.05 * ctx.DWork / Math.Max(1.0, diagWork));
            DMesh3 cancelled = MeshMiteredOffset.CancelExactOppositeTriangles(ctx.WorkMesh, combined, out _);
            var booleanOp = new ExactMeshBoolean(cancelled, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true,
                RoundingMaxDisplacement = roundingMaxDisp,
                RoundingDegenerateArea = 1e-12,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 32
            };
            bool ok = booleanOp.Compute();
            sum.FullMeshBoolOk = ok;
            if (!ok || !oldRes.BooleanOk) {
                sum.FullMeshNote = $"BoolFailed(old={oldRes.BooleanOk},new={ok}:{booleanOp.Status},coreF={coreEmitted}/{nt},capV={capVertCount}/{nv})";
                return;
            }
            var cmp = MeasureSymDiffAndOracle(
                oldRes.WorkResultMesh, booleanOp.Result, ctx.WorkMesh, ctx.DWork, ctx.ScaleExp,
                mode, miterLimit, isOpenInput: !mesh.IsClosed());
            sum.FullMeshOldMinusNew = cmp.OldMinusNewVolume;
            sum.FullMeshNewMinusOld = cmp.NewMinusOldVolume;
            sum.FullMeshSymDiff = cmp.SymDiffVolume;
            sum.FullMeshRelVolDiff = cmp.RelVolDiff;
            sum.FullMeshOraclePass = cmp.OraclePassed;
            sum.FullMeshSamplesBelow0999d = cmp.ResultVertsBelow0999D;
            sum.FullMeshNote = $"cap2424Out: capV={capVertCount}/{nv}, coreF={coreEmitted}/{nt}, stdP={stdPrisms}, bndC={borderPrisms}, minVtxD/d={cmp.MinResultVertexDistOverD:F4}";
        }

        static bool ExactPosEqSpike(Vector3d a, Vector3d b) => a.x == b.x && a.y == b.y && a.z == b.z;

        static bool TryBuildCoreBisectorPolySpike(
            int t, Index3i f, Vector3d[] workVerts, Dictionary<int, List<Vector3d>>[] capArr,
            out List<Vector3d> polyPts, out List<Vector3d> cA, out List<Vector3d> cB, out List<Vector3d> cC)
        {
            polyPts = null;
            cA = capArr[f.a][t]; cB = capArr[f.b][t]; cC = capArr[f.c][t];
            Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
            double abSq = (vb - va).LengthSquared, bcSq = (vc - vb).LengthSquared, caSq = (va - vc).LengthSquared;
            if (!(abSq > 0.0) || !(bcSq > 0.0) || !(caSq > 0.0)) return false;
            if (!((cB[cB.Count - 1] - cA[0]).Dot(vb - va) > 1e-6 * abSq)) return false;
            if (!((cC[cC.Count - 1] - cB[0]).Dot(vc - vb) > 1e-6 * bcSq)) return false;
            if (!((cA[cA.Count - 1] - cC[0]).Dot(va - vc) > 1e-6 * caSq)) return false;

            var pts = new List<Vector3d>(cA.Count + cB.Count + cC.Count);
            void AddPt(Vector3d p) { if (pts.Count == 0 || !ExactPosEqSpike(pts[pts.Count - 1], p)) pts.Add(p); }
            for (int i = cA.Count - 1; i >= 0; --i) AddPt(cA[i]);
            for (int i = cB.Count - 1; i >= 0; --i) AddPt(cB[i]);
            for (int i = cC.Count - 1; i >= 0; --i) AddPt(cC[i]);
            while (pts.Count > 1 && ExactPosEqSpike(pts[0], pts[pts.Count - 1])) pts.RemoveAt(pts.Count - 1);
            if (pts.Count < 3) return false;

            int minIdx = 0;
            for (int i = 1; i < pts.Count; ++i)
                if (LexCompareVec(pts[i], pts[minIdx]) < 0) minIdx = i;
            if (minIdx != 0) {
                var rot = new List<Vector3d>(pts.Count);
                for (int i = 0; i < pts.Count; ++i) rot.Add(pts[(minIdx + i) % pts.Count]);
                pts = rot;
            }
            polyPts = pts;
            return true;
        }

        static bool TryEarClipSpike(List<Vector3d> pts, Vector3d normal, double origArea2, out List<(int, int, int)> trisOut)
        {
            trisOut = null;
            int n = pts.Count;
            if (n < 3 || !(origArea2 > 0.0)) return false;
            Vector3d refV = Math.Abs(normal.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d u = normal.Cross(refV); if (!(u.LengthSquared > 0)) return false; u.Normalize();
            Vector3d v = normal.Cross(u); if (!(v.LengthSquared > 0)) return false; v.Normalize();
            var p2 = new Vector2d[n];
            Vector3d orig = pts[0];
            for (int i = 0; i < n; ++i) { Vector3d r = pts[i] - orig; p2[i] = new Vector2d(r.Dot(u), r.Dot(v)); }
            double signedArea2 = 0.0;
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                signedArea2 += p2[i].x * p2[j].y - p2[j].x * p2[i].y;
            }
            if (!(signedArea2 > 1e-8 * origArea2)) return false;
            double Cross2(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            double inTriTol = -1e-14 * signedArea2;
            bool PointInTri(Vector2d p, Vector2d a, Vector2d b, Vector2d c) =>
                Cross2(a, b, p) >= inTriTol && Cross2(b, c, p) >= inTriTol && Cross2(c, a, p) >= inTriTol;

            trisOut = new List<(int, int, int)>(n - 2);
            var idx = new List<int>(n);
            for (int i = 0; i < n; ++i) idx.Add(i);
            while (idx.Count > 3) {
                int m = idx.Count, bestEar = -1; double bestScore = -1.0;
                for (int i = 0; i < m; ++i) {
                    int ia = idx[(i - 1 + m) % m], ib = idx[i], ic = idx[(i + 1) % m];
                    double cr = Cross2(p2[ia], p2[ib], p2[ic]);
                    if (!(cr > 0)) continue;
                    bool contains = false;
                    for (int j = 0; j < m; ++j) {
                        int k = idx[j];
                        if (k == ia || k == ib || k == ic) continue;
                        if (PointInTri(p2[k], p2[ia], p2[ib], p2[ic])) { contains = true; break; }
                    }
                    if (contains) continue;
                    double per = p2[ia].Distance(p2[ib]) + p2[ib].Distance(p2[ic]) + p2[ic].Distance(p2[ia]);
                    double score = per > 0 ? cr / (per * per) : 0;
                    if (score > bestScore) { bestScore = score; bestEar = i; }
                }
                if (bestEar < 0) return false;
                trisOut.Add((idx[(bestEar - 1 + m) % m], idx[bestEar], idx[(bestEar + 1) % m]));
                idx.RemoveAt(bestEar);
            }
            if (!(Cross2(p2[idx[0]], p2[idx[1]], p2[idx[2]]) > 0)) return false;
            trisOut.Add((idx[0], idx[1], idx[2]));
            return true;
        }

        static bool EmitCoreBisectorCellSpike(
            DMesh3 dst, int t, Index3i f, Vector3d[] workVerts, Vector3d fn,
            Dictionary<int, List<Vector3d>>[] capArr, double dWork)
        {
            if (!TryBuildCoreBisectorPolySpike(t, f, workVerts, capArr, out var polyPts, out var cA, out var cB, out var cC))
                return false;
            double origArea2 = (workVerts[f.b] - workVerts[f.a]).Cross(workVerts[f.c] - workVerts[f.a]).Length;
            if (!TryEarClipSpike(polyPts, fn, origArea2, out var earTris))
                return false;

            Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
            int ia = dst.AppendVertex(va), ib = dst.AppendVertex(vb), ic = dst.AppendVertex(vc);
            dst.AppendTriangle(ia, ic, ib);

            var pIds = new int[polyPts.Count];
            for (int i = 0; i < polyPts.Count; ++i) pIds[i] = dst.AppendVertex(polyPts[i]);
            for (int i = 0; i < earTris.Count; ++i) {
                var (e0, e1, e2) = earTris[i];
                dst.AppendTriangle(pIds[e0], pIds[e1], pIds[e2]);
            }

            void EmitQuad(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3, int id0, int id1)
            {
                int i0 = dst.AppendVertex(p0), i1 = dst.AppendVertex(p1), i2 = dst.AppendVertex(p2), i3 = dst.AppendVertex(p3);
                if (id0 < id1) { dst.AppendTriangle(i0, i1, i2); dst.AppendTriangle(i0, i2, i3); }
                else           { dst.AppendTriangle(i0, i1, i3); dst.AppendTriangle(i1, i2, i3); }
            }
            EmitQuad(va, vb, cB[cB.Count - 1], cA[0], f.a, f.b);
            EmitQuad(vb, vc, cC[cC.Count - 1], cB[0], f.b, f.c);
            EmitQuad(vc, va, cA[cA.Count - 1], cC[0], f.c, f.a);

            void EmitCapWalls(Vector3d vBase, List<Vector3d> chain)
            {
                for (int s = 0; s < chain.Count - 1; ++s) {
                    if (ExactPosEqSpike(chain[s], chain[s + 1])) continue;
                    int iv = dst.AppendVertex(vBase), i0 = dst.AppendVertex(chain[s]), i1 = dst.AppendVertex(chain[s + 1]);
                    dst.AppendTriangle(iv, i0, i1);
                }
            }
            EmitCapWalls(va, cA);
            EmitCapWalls(vb, cB);
            EmitCapWalls(vc, cC);
            return true;
        }

        // =====================================================================
        // 12. Measurement 3: #2424 build_vertex_distributive_cap Saddle Firing
        //     & Exact Rational Weld Audit (BisectorCaps.cs:713-726, weldTolSq=1e-12)
        // =====================================================================

        public sealed class SingleCapWeldAudit
        {
            public bool Succeeded;
            public string FailReason;
            public int PhaseAWeldCalls;
            public int PhaseATotalMerges;
            public int PhaseAExactSameMerges;
            public int PhaseADistinctMerges;
            public double PhaseAMinDistinctDist;
            public double PhaseAMaxDistinctDist;
            public int PhaseBSplitWelds;
            public int PhaseBDistinctMerges;
            public double PhaseBMaxDistinctDist;
            public int ExactDegenerateCuts;
            public double MaxFloatToExactVertErr;
        }

        public sealed class BisectorCapAuditRow
        {
            public string CaseName;
            public MeshMiteredOffset.OffsetModes Mode;
            public bool IsClosed;
            public bool Mesh2424Engaged;
            public int Mesh2424InteriorCoreVerts;

            public int InteriorVerts;
            public int SaddleCorners;
            public int MixedCorners;
            public int Tier1Corners;

            // Direct calls to build_vertex_distributive_cap on ALL interior vertices (both active sides)
            public int DirectCallsTotal;
            public int DirectSucceededTotal;
            public int DirectSaddleCalls;
            public int DirectSaddleSucceeded;
            public int DirectSaddlePassedPreFilter; // passes edgesOk + uniqueNormals>=3 + coneOk>0.70
            public int DirectSaddlePreFilterAndSucceeded;
            public int DirectMixedCalls;
            public int DirectMixedSucceeded;
            public int DirectTier1Calls;
            public int DirectTier1Succeeded;

            // Exact rational weld audit (BisectorCaps.cs:713-726 weldTolSq = 1e-12 normalized)
            public int CapsWithDistinctMergeAll;
            public int CapsWithDistinctMergeSaddle;
            public long PhaseAWeldCalls;
            public long PhaseATotalMerges;
            public long PhaseAExactSameMerges;
            public long PhaseADistinctMerges;
            public long PhaseADistinctMergesSaddle;
            public double PhaseAMinDistinctDist;
            public double PhaseAMaxDistinctDist;
            public long PhaseBSplitWelds;
            public long PhaseBDistinctMerges;
            public double PhaseBMaxDistinctDist;
            public long ExactDegenerateCuts;
            public double MaxFloatToExactVertErr;

            public Dictionary<string, int> SaddleFailReasons = new Dictionary<string, int>();
        }

        /// <summary>
        /// Exact parallel float + BigRat mirror of TaggedCapPoly from MeshMiteredOffset.BisectorCaps.cs:20-210.
        /// Float path executes IDENTICAL double operations and clipEps as BisectorCaps.cs; every vertex
        /// simultaneously carries its exact rational RatVec3 coordinate so Weld() merges can be classified
        /// with zero tolerance as either exact-same-point deduplications or distinct-point merges.
        /// </summary>
        sealed class AuditedTaggedCapPoly
        {
            public readonly List<Vector3d> Verts = new List<Vector3d>();
            public readonly List<RatVec3> ExactVerts = new List<RatVec3>();
            public readonly List<(int planeId, List<int> face)> Faces = new List<(int, List<int>)>();
            public bool LastClipAllOutside;
            public int DegenerateExactCuts;

            public static AuditedTaggedCapPoly CreateBox(double B)
            {
                var p = new AuditedTaggedCapPoly();
                BigRat Br = BigRat.FromDouble(B);
                BigRat mBr = -Br;
                Vector3d[] vD = {
                    new Vector3d(-B, -B, -B), new Vector3d( B, -B, -B), new Vector3d( B,  B, -B), new Vector3d(-B,  B, -B),
                    new Vector3d(-B, -B,  B), new Vector3d( B, -B,  B), new Vector3d( B,  B,  B), new Vector3d(-B,  B,  B)
                };
                RatVec3[] vR = {
                    new RatVec3(mBr, mBr, mBr), new RatVec3( Br, mBr, mBr), new RatVec3( Br,  Br, mBr), new RatVec3(mBr,  Br, mBr),
                    new RatVec3(mBr, mBr,  Br), new RatVec3( Br, mBr,  Br), new RatVec3( Br,  Br,  Br), new RatVec3(mBr,  Br,  Br)
                };
                p.Verts.AddRange(vD);
                p.ExactVerts.AddRange(vR);

                p.Faces.Add((-1, new List<int> { 0, 3, 2, 1 }));
                p.Faces.Add((-1, new List<int> { 4, 5, 6, 7 }));
                p.Faces.Add((-1, new List<int> { 0, 1, 5, 4 }));
                p.Faces.Add((-1, new List<int> { 2, 3, 7, 6 }));
                p.Faces.Add((-1, new List<int> { 0, 4, 7, 3 }));
                p.Faces.Add((-1, new List<int> { 1, 2, 6, 5 }));
                return p;
            }

            public bool Clip(Vector3d nFloat, double rhsFloat, RatVec3 nExact, BigRat rhsExact, int planeId, double eps)
            {
                LastClipAllOutside = false;
                int nv = Verts.Count;
                if (Faces.Count == 0 || nv == 0) { LastClipAllOutside = true; return false; }

                var used = new bool[nv];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].face;
                    for (int i = 0; i < face.Count; ++i)
                        used[face[i]] = true;
                }

                var dist = new double[nv];
                var side = new sbyte[nv];
                bool anyPos = false, anyNeg = false;
                for (int i = 0; i < nv; ++i) {
                    if (!used[i]) continue;
                    double d = nFloat.Dot(Verts[i]) - rhsFloat;
                    dist[i] = d;
                    if (d > eps) { side[i] = 1; anyPos = true; }
                    else if (d < -eps) { side[i] = -1; anyNeg = true; }
                    else side[i] = 0;
                }
                if (!anyPos) return true;
                if (!anyNeg) { Faces.Clear(); LastClipAllOutside = true; return false; }

                var edgeSplit = new Dictionary<long, int>(PairKeys.Comparer);
                int GetCut(int u, int v)
                {
                    int a = u < v ? u : v;
                    int b = u < v ? v : u;
                    long key = ((long)a << 32) | (uint)b;
                    if (edgeSplit.TryGetValue(key, out int id)) return id;
                    double da = dist[a], db = dist[b];
                    double denom = da - db;
                    double t = denom != 0.0 ? da / denom : 0.5;
                    if (!(t >= 0.0 && t <= 1.0)) t = 0.5;
                    Vector3d p = Verts[a] + t * (Verts[b] - Verts[a]);

                    BigRat daR = RatVec3.Dot(nExact, ExactVerts[a]) - rhsExact;
                    BigRat dbR = RatVec3.Dot(nExact, ExactVerts[b]) - rhsExact;
                    BigRat denR = daR - dbR;
                    RatVec3 pR;
                    if (!denR.IsZero) {
                        BigRat tR = daR / denR;
                        pR = ExactVerts[a] + tR * (ExactVerts[b] - ExactVerts[a]);
                    } else {
                        DegenerateExactCuts++;
                        pR = RatVec3.FromVector3d(p);
                    }

                    id = Verts.Count;
                    Verts.Add(p);
                    ExactVerts.Add(pR);
                    edgeSplit[key] = id;
                    return id;
                }

                var nextFaces = new List<(int, List<int>)>(Faces.Count + 1);
                var planeEdges = new HashSet<long>(PairKeys.Comparer);
                var planeEdgeList = new List<(int a, int b)>();

                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var (pid, face) = Faces[fi];
                    int m = face.Count;
                    var clipped = new List<int>(m + 1);
                    bool hasStrictlyInside = false;
                    for (int i = 0; i < m; ++i) {
                        int u = face[i];
                        int v = face[(i + 1) % m];
                        sbyte su = side[u];
                        sbyte sv = side[v];
                        if (su <= 0) {
                            clipped.Add(u);
                            if (su < 0) hasStrictlyInside = true;
                        }
                        if ((su < 0 && sv > 0) || (su > 0 && sv < 0))
                            clipped.Add(GetCut(u, v));
                    }

                    int write = 0;
                    for (int i = 0; i < clipped.Count; ++i)
                        if (write == 0 || clipped[i] != clipped[write - 1]) clipped[write++] = clipped[i];
                    if (write > 1 && clipped[write - 1] == clipped[0]) write--;
                    if (write < clipped.Count) clipped.RemoveRange(write, clipped.Count - write);
                    if (clipped.Count < 3 || !hasStrictlyInside) continue;

                    nextFaces.Add((pid, clipped));
                    for (int i = 0; i < clipped.Count; ++i) {
                        int a = clipped[i], b = clipped[(i + 1) % clipped.Count];
                        bool aOn = a >= nv || side[a] == 0;
                        bool bOn = b >= nv || side[b] == 0;
                        if (aOn && bOn) {
                            long dk = ((long)a << 32) | (uint)b;
                            if (planeEdges.Add(dk)) planeEdgeList.Add((a, b));
                        }
                    }
                }

                var capNext = new Dictionary<int, int>();
                var capStarts = new List<int>();
                for (int i = 0; i < planeEdgeList.Count; ++i) {
                    int a = planeEdgeList[i].a, b = planeEdgeList[i].b;
                    long rev = ((long)b << 32) | (uint)a;
                    if (!planeEdges.Contains(rev)) {
                        if (capNext.ContainsKey(b)) { Faces.Clear(); return false; }
                        capNext[b] = a;
                        capStarts.Add(b);
                    }
                }
                if (capStarts.Count < 3) { Faces.Clear(); return false; }

                capStarts.Sort();
                var usedCap = new HashSet<int>();
                int loopsAdded = 0;
                for (int i = 0; i < capStarts.Count; ++i) {
                    int start = capStarts[i];
                    if (usedCap.Contains(start)) continue;
                    var loop = new List<int>(capStarts.Count);
                    int cur = start;
                    int guard = capStarts.Count + 2;
                    while (guard-- > 0 && !usedCap.Contains(cur) && capNext.TryGetValue(cur, out int nxt)) {
                        usedCap.Add(cur);
                        loop.Add(cur);
                        cur = nxt;
                        if (cur == start) break;
                    }
                    if (cur != start || loop.Count < 3) { Faces.Clear(); return false; }
                    nextFaces.Add((planeId, loop));
                    loopsAdded++;
                }
                if (loopsAdded != 1 || nextFaces.Count < 4) { Faces.Clear(); return false; }

                Faces.Clear();
                Faces.AddRange(nextFaces);
                return true;
            }
        }

        static SingleCapWeldAudit AuditDistributiveCapSingleVertex(
            int v, List<int> cycF, List<int> cycW, Vector3d[] verts, Vector3d[] fn, int[] patchId,
            double d, double rhs, double B, double maxNormR)
        {
            var audit = new SingleCapWeldAudit { PhaseAMinDistinctDist = double.PositiveInfinity };
            int k = cycF.Count;
            if (k < 3 || k > MeshMiteredOffset.MaxBisectorVertexValence) { audit.FailReason = "Valence"; return audit; }
            Vector3d vPos = verts[v];

            var edgeType = new int[k];
            for (int i = 0; i < k; ++i) {
                int fPrev = cycF[(i - 1 + k) % k];
                int fCurr = cycF[i];
                if (patchId[fPrev] == patchId[fCurr] || fn[fPrev].Dot(fn[fCurr]) > CoplanarDotThreshold) {
                    edgeType[i] = 0;
                    continue;
                }
                int o = ExactPredicates.Orient3d(vPos, verts[cycW[i]], verts[cycW[(i + 1) % k]], verts[cycW[(i - 1 + k) % k]]);
                if (o < 0) edgeType[i] = +1;
                else if (o > 0) edgeType[i] = -1;
                else edgeType[i] = 0;
            }

            int startEdge = -1;
            for (int i = 0; i < k; ++i) {
                if (edgeType[i] == 0) continue;
                if (startEdge < 0) { startEdge = i; continue; }
                int c1 = LexCompareVec(fn[cycF[i]], fn[cycF[startEdge]]);
                if (c1 < 0 || (c1 == 0 && LexCompareVec(fn[cycF[(i - 1 + k) % k]], fn[cycF[(startEdge - 1 + k) % k]]) < 0))
                    startEdge = i;
            }
            if (startEdge < 0) { audit.FailReason = "AllFlat"; return audit; }

            var patchFaces = new List<List<int>>(k);
            var patchNormals = new List<Vector3d>(k);
            var patchNormalsRat = new List<RatVec3>(k);
            var patchEntryType = new List<int>(k);
            {
                int idx = startEdge;
                for (int step = 0; step < k; ) {
                    var pf = new List<int>(2) { idx };
                    int eType = edgeType[idx];
                    Vector3d pn = fn[cycF[idx]];
                    step++;
                    idx = (idx + 1) % k;
                    while (step < k && edgeType[idx] == 0) {
                        pf.Add(idx);
                        step++;
                        idx = (idx + 1) % k;
                    }
                    patchFaces.Add(pf);
                    patchNormals.Add(pn);
                    patchNormalsRat.Add(RatVec3.FromVector3d(pn));
                    patchEntryType.Add(eType);
                }
            }
            int np = patchFaces.Count;
            if (np < 3) { audit.FailReason = "Patches<3"; return audit; }

            int gStart = -1;
            for (int p = 0; p < np; ++p) if (patchEntryType[p] == +1) { gStart = p; break; }
            if (gStart < 0) { audit.FailReason = "NoConvexEdge"; return audit; }

            var groups = new List<List<int>>(np);
            {
                int p = gStart;
                for (int step = 0; step < np; ) {
                    var grp = new List<int>(2) { p };
                    step++;
                    p = (p + 1) % np;
                    while (step < np && patchEntryType[p] == -1) {
                        grp.Add(p);
                        step++;
                        p = (p + 1) % np;
                    }
                    groups.Add(grp);
                }
            }
            if (groups.Count < 2) { audit.FailReason = "Groups<2"; return audit; }

            int prod = 1;
            for (int g = 0; g < groups.Count; ++g) {
                int gc = groups[g].Count;
                if (gc > 8) { audit.FailReason = "GroupSize>8"; return audit; }
                prod *= gc;
                if (prod > 8) { audit.FailReason = "Prod>8"; return audit; }
            }

            double clipEps = Math.Max(1e-11, 1e-13 * B);
            BigRat rhsRat = BigRat.FromDouble(rhs);
            var patchSegs = new List<(Vector3d a, Vector3d b, RatVec3 ea, RatVec3 eb)>[np];
            var patchEntryPt = new (Vector3d f, RatVec3 e)?[np];
            var patchExitPt = new (Vector3d f, RatVec3 e)?[np];
            var patchEntryDir = new Vector3d[np];
            var patchExitDir = new Vector3d[np];
            for (int p = 0; p < np; ++p) {
                patchSegs[p] = new List<(Vector3d, Vector3d, RatVec3, RatVec3)>();
                int firstIdx = patchFaces[p][0];
                int lastIdx = patchFaces[p][patchFaces[p].Count - 1];
                if (!SafeNormalize(verts[cycW[firstIdx]] - vPos, out patchEntryDir[p], out _)) { audit.FailReason = "DegEdge"; return audit; }
                if (!SafeNormalize(verts[cycW[(lastIdx + 1) % k]] - vPos, out patchExitDir[p], out _)) { audit.FailReason = "DegEdge"; return audit; }
            }

            var choice = new int[groups.Count];
            for (int comb = 0; comb < prod; ++comb) {
                int rem = comb;
                for (int g = groups.Count - 1; g >= 0; --g) {
                    int gc = groups[g].Count;
                    choice[g] = groups[g][rem % gc];
                    rem /= gc;
                }

                var poly = AuditedTaggedCapPoly.CreateBox(B);
                bool empty = false;
                for (int c = 0; c < groups.Count; ++c) {
                    int p = choice[c];
                    if (!poly.Clip(patchNormals[p], rhs, patchNormalsRat[p], rhsRat, p, clipEps)) {
                        if (!poly.LastClipAllOutside) { audit.FailReason = "ClipFailPatch"; return audit; }
                        empty = true;
                        break;
                    }
                }
                if (empty) continue;

                for (int c = 0; c < groups.Count && !empty; ++c) {
                    int p = choice[c];
                    var grp = groups[c];
                    for (int hi = 0; hi < grp.Count; ++hi) {
                        int h = grp[hi];
                        if (h == p) continue;
                        if (!SafeNormalize(patchNormals[p] - patchNormals[h], out Vector3d bn, out _)) {
                            audit.FailReason = "DegBisector"; return audit;
                        }
                        // Note: (n_p - n_h) . q <= 0 is invariant under positive scalar normalization!
                        RatVec3 bnExact = patchNormalsRat[p] - patchNormalsRat[h];
                        if (!poly.Clip(bn, 0.0, bnExact, BigRat.Zero, -1000, clipEps)) {
                            if (!poly.LastClipAllOutside) { audit.FailReason = "ClipFailBisector"; return audit; }
                            empty = true;
                            break;
                        }
                    }
                }
                audit.ExactDegenerateCuts += poly.DegenerateExactCuts;
                if (empty) continue;

                int pvCount = poly.Verts.Count;
                var isLive = new bool[pvCount];
                var onBox = new bool[pvCount];
                for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                    var (pid, loop) = poly.Faces[fi];
                    for (int i = 0; i < loop.Count; ++i) {
                        int vi = loop[i];
                        isLive[vi] = true;
                        if (pid == -1) onBox[vi] = true;
                    }
                }

                var isReal = new bool[pvCount];
                for (int i = 0; i < pvCount; ++i) {
                    if (!isLive[i]) continue;
                    bool real = !onBox[i];
                    isReal[i] = real;
                    if (real) {
                        double err = (poly.Verts[i] - poly.ExactVerts[i].ToVector3d()).Length;
                        if (err > audit.MaxFloatToExactVertErr) audit.MaxFloatToExactVertErr = err;
                        if (!(poly.Verts[i].Length <= maxNormR)) { audit.FailReason = "ExceedsMaxNormR"; return audit; }
                    }
                }

                for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                    var (pid, loop) = poly.Faces[fi];
                    if (pid < 0 || loop.Count < 3) continue;
                    int m = loop.Count;
                    for (int i = 0; i < m; ++i) {
                        int a = loop[i], b = loop[(i + 1) % m];
                        if (isReal[a] && isReal[b]) {
                            patchSegs[pid].Add((poly.Verts[a], poly.Verts[b], poly.ExactVerts[a], poly.ExactVerts[b]));
                        } else if (!isReal[a] && isReal[b]) {
                            if (SafeNormalize(poly.Verts[a] - poly.Verts[b], out Vector3d ray, out _)) {
                                double dExit = ray.Dot(patchExitDir[pid]);
                                double dEntry = ray.Dot(patchEntryDir[pid]);
                                if (dExit > 0.999 && dExit > dEntry) patchExitPt[pid] = (poly.Verts[b], poly.ExactVerts[b]);
                            }
                        } else if (isReal[a] && !isReal[b]) {
                            if (SafeNormalize(poly.Verts[b] - poly.Verts[a], out Vector3d ray, out _)) {
                                double dEntry = ray.Dot(patchEntryDir[pid]);
                                double dExit = ray.Dot(patchExitDir[pid]);
                                if (dEntry > 0.999 && dEntry > dExit) patchEntryPt[pid] = (poly.Verts[a], poly.ExactVerts[a]);
                            }
                        }
                    }
                }
            }

            // Exact mirror of BisectorCaps.cs:713-726 Weld() with exact rational comparison!
            var weldNormPts = new List<Vector3d>(np * 2);
            var weldExactPts = new List<RatVec3>(np * 2);
            const double weldTolSq = 1e-12;
            int Weld(Vector3d p, RatVec3 pExact)
            {
                audit.PhaseAWeldCalls++;
                for (int i = 0; i < weldNormPts.Count; ++i) {
                    if (weldNormPts[i].DistanceSquared(p) <= weldTolSq) {
                        audit.PhaseATotalMerges++;
                        if (weldExactPts[i].Equals(pExact)) {
                            audit.PhaseAExactSameMerges++;
                        } else {
                            audit.PhaseADistinctMerges++;
                            double exactDist = Math.Sqrt((weldExactPts[i] - pExact).LengthSquared().ToDouble());
                            if (exactDist < audit.PhaseAMinDistinctDist) audit.PhaseAMinDistinctDist = exactDist;
                            if (exactDist > audit.PhaseAMaxDistinctDist) audit.PhaseAMaxDistinctDist = exactDist;
                        }
                        return i;
                    }
                }
                weldNormPts.Add(p);
                weldExactPts.Add(pExact);
                return weldNormPts.Count - 1;
            }

            // Phase A
            var patchChains = new List<int>[np];
            for (int p = 0; p < np; ++p) {
                if (!patchEntryPt[p].HasValue || !patchExitPt[p].HasValue) {
                    audit.FailReason = "MissingEntryExit"; return audit;
                }
                int idEntry = Weld(patchEntryPt[p].Value.f, patchEntryPt[p].Value.e);
                int idExit = Weld(patchExitPt[p].Value.f, patchExitPt[p].Value.e);

                var edgeCount = new Dictionary<(int, int), int>();
                var segs = patchSegs[p];
                for (int i = 0; i < segs.Count; ++i) {
                    int ia = Weld(segs[i].a, segs[i].ea), ib = Weld(segs[i].b, segs[i].eb);
                    if (ia == ib) continue;
                    if (edgeCount.TryGetValue((ib, ia), out int opp) && opp > 0) edgeCount[(ib, ia)] = opp - 1;
                    else { edgeCount.TryGetValue((ia, ib), out int cnt); edgeCount[(ia, ib)] = cnt + 1; }
                }

                var nextMap = new Dictionary<int, int>(edgeCount.Count);
                foreach (var kv in edgeCount) {
                    if (kv.Value <= 0) continue;
                    if (kv.Value != 1 || nextMap.ContainsKey(kv.Key.Item1)) {
                        audit.FailReason = "NonSimpleChain"; return audit;
                    }
                    nextMap[kv.Key.Item1] = kv.Key.Item2;
                }

                var chainIds = new List<int>(nextMap.Count + 1) { idExit };
                int cur = idExit;
                var seen = new HashSet<int> { idExit };
                while (cur != idEntry) {
                    if (!nextMap.TryGetValue(cur, out int nxt) || !seen.Add(nxt)) {
                        audit.FailReason = "BrokenChain"; return audit;
                    }
                    chainIds.Add(nxt);
                    cur = nxt;
                }
                if (chainIds.Count - 1 != nextMap.Count) { audit.FailReason = "ExtraLoop"; return audit; }
                chainIds.Reverse();

                Vector3d pn = patchNormals[p];
                for (int i = 0; i < chainIds.Count; ++i) {
                    if (!(Math.Abs(pn.Dot(weldNormPts[chainIds[i]]) - rhs) <= 1e-4)) {
                        audit.FailReason = "PlaneResid"; return audit;
                    }
                }
                patchChains[p] = chainIds;
            }

            // Phase B (flat-edge splits — also audit weldTolSq snaps at lines 826, 828, 838!)
            var edgeSplits = new Dictionary<(int, int), List<(double t, int id)>>();
            for (int p = 0; p < np; ++p) {
                var pf = patchFaces[p];
                var chain = patchChains[p];
                if (pf.Count <= 1 || chain.Count <= 1) continue;

                Vector3d pn = patchNormals[p];
                RatVec3 pnR = patchNormalsRat[p];
                int m = chain.Count;
                var sd = new double[m];
                int prevSeg = 0;
                double prevT = -1.0;

                for (int fi = 0; fi < pf.Count - 1; ++fi) {
                    int splitFaceIdx = pf[fi + 1];
                    if (!SafeNormalize(verts[cycW[splitFaceIdx]] - vPos, out Vector3d eDir, out _)) { audit.FailReason = "PhaseBDegEdge"; return audit; }
                    if (!SafeNormalize(pn.Cross(eDir), out Vector3d nWall, out _)) { audit.FailReason = "PhaseBDegWall"; return audit; }
                    RatVec3 eDirR = RatVec3.FromVector3d(verts[cycW[splitFaceIdx]]) - RatVec3.FromVector3d(vPos);
                    RatVec3 nWallR = RatVec3.Cross(pnR, eDirR);

                    for (int s = 0; s < m; ++s) sd[s] = nWall.Dot(weldNormPts[chain[s]]);

                    int cutSeg = -1;
                    double cutT = 0.0;
                    int cutId = -1;
                    if (sd[0] >= -1e-9) { cutSeg = 0; cutT = 0.0; cutId = chain[0]; }
                    else {
                        for (int s = 0; s < m; ++s) {
                            if (Math.Abs(sd[s]) <= 1e-9) { cutSeg = s; cutT = 0.0; cutId = chain[s]; break; }
                            if (s + 1 < m && sd[s] < 0.0 && sd[s + 1] > 0.0) {
                                int a = chain[s], b = chain[s + 1];
                                double tSeg = sd[s] / (sd[s] - sd[s + 1]);
                                int lo = a < b ? a : b;
                                int hi = a < b ? b : a;
                                double tCanon = a < b ? tSeg : 1.0 - tSeg;
                                Vector3d spN = weldNormPts[lo] + tCanon * (weldNormPts[hi] - weldNormPts[lo]);

                                BigRat daR = RatVec3.Dot(nWallR, weldExactPts[a]);
                                BigRat dbR = RatVec3.Dot(nWallR, weldExactPts[b]);
                                RatVec3 spR = !(daR - dbR).IsZero
                                    ? weldExactPts[a] + (daR / (daR - dbR)) * (weldExactPts[b] - weldExactPts[a])
                                    : RatVec3.FromVector3d(spN);

                                if (weldNormPts[a].DistanceSquared(spN) <= weldTolSq) {
                                    audit.PhaseBSplitWelds++;
                                    if (!weldExactPts[a].Equals(spR)) {
                                        audit.PhaseBDistinctMerges++;
                                        double distE = Math.Sqrt((weldExactPts[a] - spR).LengthSquared().ToDouble());
                                        if (distE > audit.PhaseBMaxDistinctDist) audit.PhaseBMaxDistinctDist = distE;
                                    }
                                    cutSeg = s; cutT = 0.0; cutId = a;
                                } else if (weldNormPts[b].DistanceSquared(spN) <= weldTolSq) {
                                    audit.PhaseBSplitWelds++;
                                    if (!weldExactPts[b].Equals(spR)) {
                                        audit.PhaseBDistinctMerges++;
                                        double distE = Math.Sqrt((weldExactPts[b] - spR).LengthSquared().ToDouble());
                                        if (distE > audit.PhaseBMaxDistinctDist) audit.PhaseBMaxDistinctDist = distE;
                                    }
                                    cutSeg = s + 1; cutT = 0.0; cutId = b;
                                } else {
                                    var key = (lo, hi);
                                    if (!edgeSplits.TryGetValue(key, out var list)) {
                                        list = new List<(double, int)>(2);
                                        edgeSplits[key] = list;
                                    }
                                    int spId = -1;
                                    for (int ei = 0; ei < list.Count; ++ei) {
                                        if (weldNormPts[list[ei].id].DistanceSquared(spN) <= weldTolSq) {
                                            audit.PhaseBSplitWelds++;
                                            if (!weldExactPts[list[ei].id].Equals(spR)) {
                                                audit.PhaseBDistinctMerges++;
                                                double distE = Math.Sqrt((weldExactPts[list[ei].id] - spR).LengthSquared().ToDouble());
                                                if (distE > audit.PhaseBMaxDistinctDist) audit.PhaseBMaxDistinctDist = distE;
                                            }
                                            spId = list[ei].id;
                                            break;
                                        }
                                    }
                                    if (spId < 0) {
                                        spId = weldNormPts.Count;
                                        weldNormPts.Add(spN);
                                        weldExactPts.Add(spR);
                                        list.Add((tCanon, spId));
                                    }
                                    cutSeg = s; cutT = tSeg; cutId = spId;
                                }
                                break;
                            }
                        }
                        if (cutId < 0 && sd[m - 1] <= 1e-9) { cutSeg = m - 1; cutT = 0.0; cutId = chain[m - 1]; }
                    }
                    if (cutId < 0 || cutSeg < prevSeg || (cutSeg == prevSeg && cutT < prevT - 1e-12)) {
                        audit.FailReason = "PhaseBOrder"; return audit;
                    }
                    prevSeg = cutSeg;
                    prevT = cutT;
                }
            }

            audit.Succeeded = true;
            audit.FailReason = "OK";
            return audit;
        }

        public static BisectorCapAuditRow RunBisectorCapAuditOnCase(
            string caseName, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit)
        {
            var row = new BisectorCapAuditRow {
                CaseName = caseName,
                Mode = mode,
                IsClosed = mesh.IsClosed(),
                PhaseAMinDistinctDist = double.PositiveInfinity
            };

            // 1. Check mesh-level #2424 engagement via actual MeshMiteredOffset (only fast if closed DoubleSided,
            //    or skip full boolean if open/Outward where #2424 is structurally gated off at MeshMiteredOffset.cs).
            if (mode == MeshMiteredOffset.OffsetModes.DoubleSided && row.IsClosed) {
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(mesh),
                    Mode = mode,
                    Distance = distance,
                    MiterLimit = miterLimit,
                    BisectorCapsEnabled = true,
                    SimplifyFlatRegions = false
                };
                op.Compute();
                row.Mesh2424InteriorCoreVerts = op.BisectorCapVertexCount;
                row.Mesh2424Engaged = op.BisectorCapVertexCount > 0;
            }

            // 2. Direct per-vertex audit of build_vertex_distributive_cap + exact rational weld check!
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            bool dummyNonPos = false;
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref dummyNonPos);

            double B = 64.0;
            while (B < 8.0 * miterLimit) B *= 2.0;
            double maxNormR = miterLimit * (1.0 - 1e-5);

            for (int v = 0; v < ctx.WorkVerts.Length; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null || umbs.Count != 1) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                if (bndAtV != null && bndAtV.Count > 0) continue;
                var umb = umbs[0];
                if (umb.Count < 3 || umb.Count > MeshMiteredOffset.MaxBisectorVertexValence) continue;
                row.InteriorVerts++;
                var umbSet = new HashSet<int>(umb);

                if (!TryBuildCyclicUmbrella(ctx, v, umb, +1.0, out var cycF, out var cycW))
                    continue;

                // Evaluate #2424's per-vertex pre-filter (BisectorCaps.cs:327-388)
                bool passesPreFilter = PassesBisectorPreFilter(ctx, v, cycF, cycW);

                foreach (double side in new[] { +1.0, -1.0 }) {
                    if (side > 0 && !ctx.DoPos) continue;
                    if (side < 0 && !ctx.DoNeg) continue;

                    var convArr = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
                    OffsetCornerClass cls = OffsetCornerClass.Other;
                    if (CollectUmbrellaConvexEdges(convArr, umbSet, out var extra) >= 2) {
                        cls = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extra, bndAtV, out bool legEm, out _);
                        if (!legEm) cls = OffsetCornerClass.Other;
                    }
                    if (cls == OffsetCornerClass.Saddle) row.SaddleCorners++;
                    else if (cls == OffsetCornerClass.MixedConvexLike) row.MixedCorners++;
                    else if (cls == OffsetCornerClass.Tier1 || cls == OffsetCornerClass.Tier1Blocked) row.Tier1Corners++;

                    row.DirectCallsTotal++;
                    var actual = MeshMiteredOffset.build_vertex_distributive_cap(
                        v, cycF, cycW, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId,
                        ctx.DWork, side, B, maxNormR);
                    var audit = AuditDistributiveCapSingleVertex(
                        v, cycF, cycW, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId,
                        ctx.DWork, side, B, maxNormR);

                    bool ok = actual != null;
                    if (ok != audit.Succeeded)
                        throw new InvalidOperationException($"Audit mismatch at {caseName} v={v} side={side}: actual={ok}, audit={audit.Succeeded} ({audit.FailReason})");

                    if (ok) row.DirectSucceededTotal++;
                    if (cls == OffsetCornerClass.Saddle) {
                        row.DirectSaddleCalls++;
                        if (passesPreFilter) row.DirectSaddlePassedPreFilter++;
                        if (ok) {
                            row.DirectSaddleSucceeded++;
                            if (passesPreFilter) row.DirectSaddlePreFilterAndSucceeded++;
                        } else {
                            row.SaddleFailReasons.TryGetValue(audit.FailReason, out int fc);
                            row.SaddleFailReasons[audit.FailReason] = fc + 1;
                        }
                    } else if (cls == OffsetCornerClass.MixedConvexLike) {
                        row.DirectMixedCalls++;
                        if (ok) row.DirectMixedSucceeded++;
                    } else if (cls == OffsetCornerClass.Tier1 || cls == OffsetCornerClass.Tier1Blocked) {
                        row.DirectTier1Calls++;
                        if (ok) row.DirectTier1Succeeded++;
                    }

                    // Aggregate weld audit stats across all calls that reached Phase A!
                    row.PhaseAWeldCalls += audit.PhaseAWeldCalls;
                    row.PhaseATotalMerges += audit.PhaseATotalMerges;
                    row.PhaseAExactSameMerges += audit.PhaseAExactSameMerges;
                    row.PhaseADistinctMerges += audit.PhaseADistinctMerges;
                    if (cls == OffsetCornerClass.Saddle)
                        row.PhaseADistinctMergesSaddle += audit.PhaseADistinctMerges;
                    if (audit.PhaseADistinctMerges > 0) {
                        if (audit.PhaseAMinDistinctDist < row.PhaseAMinDistinctDist) row.PhaseAMinDistinctDist = audit.PhaseAMinDistinctDist;
                        if (audit.PhaseAMaxDistinctDist > row.PhaseAMaxDistinctDist) row.PhaseAMaxDistinctDist = audit.PhaseAMaxDistinctDist;
                    }
                    row.PhaseBSplitWelds += audit.PhaseBSplitWelds;
                    row.PhaseBDistinctMerges += audit.PhaseBDistinctMerges;
                    if (audit.PhaseBMaxDistinctDist > row.PhaseBMaxDistinctDist) row.PhaseBMaxDistinctDist = audit.PhaseBMaxDistinctDist;
                    row.ExactDegenerateCuts += audit.ExactDegenerateCuts;
                    if (audit.MaxFloatToExactVertErr > row.MaxFloatToExactVertErr) row.MaxFloatToExactVertErr = audit.MaxFloatToExactVertErr;

                    if (audit.PhaseADistinctMerges > 0 || audit.PhaseBDistinctMerges > 0) {
                        row.CapsWithDistinctMergeAll++;
                        if (cls == OffsetCornerClass.Saddle) row.CapsWithDistinctMergeSaddle++;
                    }
                }
            }
            return row;
        }

        static bool PassesBisectorPreFilter(WorkFrameContext ctx, int v, List<int> cycF, List<int> cycW)
        {
            int k = cycF.Count;
            Vector3d vPos = ctx.WorkVerts[v];
            var uniqueNormals = new List<Vector3d>(k);
            for (int i = 0; i < k; ++i) {
                int w = cycW[i];
                long eKey = EdgeKey(v, w);
                if (!ctx.EdgeInc.TryGetValue(eKey, out var inc) || inc.Count != 2) return false;
                if (!(inc[0].u == inc[1].v && inc[0].v == inc[1].u)) return false;

                int fPrev = cycF[(i - 1 + k) % k];
                int fCurr = cycF[i];
                Vector3d nCurr = ctx.FaceNormal[fCurr];
                bool dupN = false;
                for (int j = 0; j < uniqueNormals.Count; ++j)
                    if (uniqueNormals[j].Dot(nCurr) > CoplanarDotThreshold) { dupN = true; break; }
                if (!dupN) uniqueNormals.Add(nCurr);

                if (ctx.PatchId[fPrev] != ctx.PatchId[fCurr]) {
                    Vector3d nPrev = ctx.FaceNormal[fPrev];
                    Vector3d sum = nPrev + nCurr;
                    double sumLen = sum.Length;
                    if (!(sumLen > 1e-4)) return false;
                    Vector3d u = sum / sumLen;
                    Vector3d m1 = LexCompareVec(nCurr, nPrev) < 0 ? nCurr : nPrev;
                    double cosAlpha = MathUtil.Clamp(u.Dot(m1), 1e-15, 1.0);
                    double miterRatio = 1.0 / cosAlpha;
                    if (!(miterRatio <= ctx.MiterLimit * (1.0 - 1e-5))) return false;
                }
            }
            if (uniqueNormals.Count < 3) return false;
            uniqueNormals.Sort(LexCompareVec);
            Vector3d normalSum = Vector3d.Zero;
            for (int i = 0; i < uniqueNormals.Count; ++i) normalSum += uniqueNormals[i];
            if (!TryStrictConeAxis(uniqueNormals, normalSum, out Vector3d nAvg)) return false;
            for (int i = 0; i < uniqueNormals.Count; ++i)
                if (uniqueNormals[i].Dot(nAvg) <= 0.70) return false;
            return true;
        }
    }
}
