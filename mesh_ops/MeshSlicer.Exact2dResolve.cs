#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;

namespace g3
{
    public sealed partial class MeshSlicer
    {
        private readonly struct ExactRat : IEquatable<ExactRat>, IComparable<ExactRat>
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den; // always > 0, gcd(|Num|, Den) == 1

            public static readonly ExactRat Zero = new ExactRat(BigInteger.Zero, BigInteger.One, true);
            public static readonly ExactRat One = new ExactRat(BigInteger.One, BigInteger.One, true);

            private ExactRat(BigInteger num, BigInteger den, bool normalized)
            {
                Num = num;
                Den = den;
            }

            public static ExactRat Create(BigInteger num, BigInteger den)
            {
                if (den.IsZero)
                    throw new DivideByZeroException();
                if (num.IsZero)
                    return Zero;
                if (den.Sign < 0) {
                    num = -num;
                    den = -den;
                }
                if (den.IsOne)
                    return new ExactRat(num, den, true);
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
                if (!g.IsOne) {
                    num /= g;
                    den /= g;
                }
                return new ExactRat(num, den, true);
            }

            public static ExactRat FromDouble(double v)
            {
                if (v == 0.0)
                    return Zero;
                ExactPoint3.Decompose(v, out BigInteger m, out int e);
                if (e >= 0)
                    return new ExactRat(m << e, BigInteger.One, true);
                return new ExactRat(m, BigInteger.One << (-e), true);
            }

            public bool TryToExactDouble(out double d)
            {
                if (Num.IsZero) {
                    d = 0.0;
                    return true;
                }
                // A reduced fraction Num / Den is an exact binary floating-point number only if Den is a power of two.
                if (!(Den & (Den - BigInteger.One)).IsZero) {
                    d = 0.0;
                    return false;
                }
                d = ExactPoint3.ToDouble(Num, Den, 0);
                if (!MathUtil.IsFinite(d))
                    return false;
                if (d == 0.0)
                    return false;
                ExactPoint3.Decompose(d, out BigInteger m, out int e);
                if (e >= 0)
                    return Den.IsOne && (m << e) == Num;
                return m == Num && Den == (BigInteger.One << (-e));
            }

            public double ToDouble(int scaleExp = 0)
            {
                return ExactPoint3.ToDouble(Num, Den, scaleExp);
            }

            public int Sign => Num.Sign;
            public bool IsZero => Num.IsZero;

            public int CompareTo(ExactRat other) => (Num * other.Den).CompareTo(other.Num * Den);
            public bool Equals(ExactRat other) => Num == other.Num && Den == other.Den;
            public override bool Equals(object? obj) => obj is ExactRat other && Equals(other);

            public override int GetHashCode()
            {
                unchecked {
                    return (Num.GetHashCode() * 397) ^ Den.GetHashCode();
                }
            }

            public static bool operator ==(ExactRat a, ExactRat b) => a.Equals(b);
            public static bool operator !=(ExactRat a, ExactRat b) => !a.Equals(b);
            public static bool operator <(ExactRat a, ExactRat b) => a.CompareTo(b) < 0;
            public static bool operator <=(ExactRat a, ExactRat b) => a.CompareTo(b) <= 0;
            public static bool operator >(ExactRat a, ExactRat b) => a.CompareTo(b) > 0;
            public static bool operator >=(ExactRat a, ExactRat b) => a.CompareTo(b) >= 0;
        }

        private readonly struct DoublePtKey : IEquatable<DoublePtKey>
        {
            public readonly long X, Y;

            public DoublePtKey(double x, double y)
            {
                X = BitConverter.DoubleToInt64Bits(x == 0.0 ? 0.0 : x);
                Y = BitConverter.DoubleToInt64Bits(y == 0.0 ? 0.0 : y);
            }

            public bool Equals(DoublePtKey other) => X == other.X && Y == other.Y;
            public override bool Equals(object? obj) => obj is DoublePtKey other && Equals(other);

            public override int GetHashCode()
            {
                unchecked {
                    ulong h = (ulong)X * 0x9e3779b97f4a7c15UL ^ (ulong)Y;
                    h ^= h >> 30;
                    h *= 0xbf58476d1ce4e5b9UL;
                    return (int)(h ^ (h >> 32));
                }
            }
        }

        private readonly struct RatPtKey : IEquatable<RatPtKey>
        {
            public readonly ExactRat X, Y;

            public RatPtKey(ExactRat x, ExactRat y)
            {
                X = x;
                Y = y;
            }

            public bool Equals(RatPtKey other) => X.Equals(other.X) && Y.Equals(other.Y);
            public override bool Equals(object? obj) => obj is RatPtKey other && Equals(other);

            public override int GetHashCode()
            {
                unchecked {
                    return (X.GetHashCode() * 397) ^ Y.GetHashCode();
                }
            }
        }

        private readonly struct ArrVert
        {
            public readonly bool IsRational;
            public readonly double X;       // exact when !IsRational; single-rounded scaled approx when IsRational
            public readonly double Y;
            public readonly ExactRat RX;    // valid when IsRational
            public readonly ExactRat RY;

            public ArrVert(double x, double y)
            {
                IsRational = false;
                X = x == 0.0 ? 0.0 : x;
                Y = y == 0.0 ? 0.0 : y;
                RX = ExactRat.Zero;
                RY = ExactRat.Zero;
            }

            public ArrVert(ExactRat rx, ExactRat ry)
            {
                IsRational = true;
                RX = rx;
                RY = ry;
                X = rx.ToDouble(0);
                Y = ry.ToDouble(0);
            }

            public ExactRat GetExactX() => IsRational ? RX : ExactRat.FromDouble(X);
            public ExactRat GetExactY() => IsRational ? RY : ExactRat.FromDouble(Y);
        }

        private static int CompareArrVertX(in ArrVert a, in ArrVert b)
        {
            if (!a.IsRational && !b.IsRational)
                return a.X < b.X ? -1 : (a.X > b.X ? 1 : 0);
            return a.GetExactX().CompareTo(b.GetExactX());
        }

        private static int CompareArrVertY(in ArrVert a, in ArrVert b)
        {
            if (!a.IsRational && !b.IsRational)
                return a.Y < b.Y ? -1 : (a.Y > b.Y ? 1 : 0);
            return a.GetExactY().CompareTo(b.GetExactY());
        }

        private static int CompareArrVertLex(in ArrVert a, in ArrVert b)
        {
            int cx = CompareArrVertX(a, b);
            return cx != 0 ? cx : CompareArrVertY(a, b);
        }

        private static int ArrOrient2d(in ArrVert a, in ArrVert b, in ArrVert c)
        {
            if (!a.IsRational && !b.IsRational && !c.IsRational)
                return ExactPredicates.Orient2d(new Vector2d(a.X, a.Y), new Vector2d(b.X, b.Y), new Vector2d(c.X, c.Y));

            ExactRat ax = a.GetExactX(), ay = a.GetExactY();
            ExactRat bx = b.GetExactX(), by = b.GetExactY();
            ExactRat cx = c.GetExactX(), cy = c.GetExactY();

            // dx1 = bx - ax = (bx.Num * ax.Den - ax.Num * bx.Den) / (bx.Den * ax.Den) (no gcd needed for sign)
            BigInteger dx1N = bx.Num * ax.Den - ax.Num * bx.Den;
            BigInteger dx1D = bx.Den * ax.Den;
            BigInteger dy1N = by.Num * ay.Den - ay.Num * by.Den;
            BigInteger dy1D = by.Den * ay.Den;
            BigInteger dx2N = cx.Num * ax.Den - ax.Num * cx.Den;
            BigInteger dx2D = cx.Den * ax.Den;
            BigInteger dy2N = cy.Num * ay.Den - ay.Num * cy.Den;
            BigInteger dy2D = cy.Den * ay.Den;

            BigInteger lhs = (dx1N * dy2N) * (dy1D * dx2D);
            BigInteger rhs = (dy1N * dx2N) * (dx1D * dy2D);
            return lhs.CompareTo(rhs);
        }

        private static int ArrDirCompareCCW(in ArrVert orig, in ArrVert a, in ArrVert b)
        {
            if (!orig.IsRational && !a.IsRational && !b.IsRational) {
                int ha = (a.Y > orig.Y || (a.Y == orig.Y && a.X > orig.X)) ? 0 : 1;
                int hb = (b.Y > orig.Y || (b.Y == orig.Y && b.X > orig.X)) ? 0 : 1;
                if (ha != hb)
                    return ha < hb ? -1 : 1;
                return -ExactPredicates.Orient2d(new Vector2d(orig.X, orig.Y), new Vector2d(a.X, a.Y), new Vector2d(b.X, b.Y));
            }

            int cyA = CompareArrVertY(a, orig);
            int haR = (cyA > 0 || (cyA == 0 && CompareArrVertX(a, orig) > 0)) ? 0 : 1;
            int cyB = CompareArrVertY(b, orig);
            int hbR = (cyB > 0 || (cyB == 0 && CompareArrVertX(b, orig) > 0)) ? 0 : 1;
            if (haR != hbR)
                return haR < hbR ? -1 : 1;
            return -ArrOrient2d(orig, a, b);
        }

        // ---- Stage 3 Trigger (5 exact conditions) ----

        private struct SweepEdge2d
        {
            public int RingIdx;
            public int EdgeIdx;
            public Vector2d A;
            public Vector2d B;
            public double MinX;
            public double MaxX;
            public double MinY;
            public double MaxY;
        }

        private static bool NeedsExact2dResolve(List<RingInfo> rings)
        {
            int ringCount = rings.Count;
            if (ringCount == 0)
                return false;

            // Condition 3 (same-sign nesting or mismatched multiplicity) and Condition 4 (top-level negative ring).
            // Directions == 3 rings are double-sided coincident surfaces (PR #4801) already normalized by parity.
            for (int i = 0; i < ringCount; ++i) {
                if (rings[i].Directions == 3)
                    continue;
                int deltaW = rings[i].SignedAreaS > 0.0 ? rings[i].PosCount : -rings[i].NegCount;
                if (rings[i].Parent < 0) {
                    if (deltaW < 0)
                        return true;
                } else {
                    int ew = rings[i].ExtWinding;
                    if ((ew > 0 && deltaW > 0) || (ew <= 0 && deltaW < 0) || (deltaW < 0 && ew + deltaW != 0))
                        return true;
                }
            }

            // Fast O(V0 + V1) zero-allocation exact check for clean two-ring hollow cross-sections
            // (e.g. concentric spheres/cylinders): proves Conditions 1, 2 (ancestor), and 5 false at once.
            if (ringCount == 2 && rings[1].Parent == 0 &&
                IsTwoRingStrictlyNestedXMonotone(rings[0].ScaledPoly, rings[0].BoundsS, rings[1].ScaledPoly, rings[1].BoundsS))
                return false;

            // Condition 1: proper edge crossing (between any two rings outside touching wall tolerance, or within one ring)
            // or same-ring self-touch/self-overlap.
            if (HasProperOrSelfEdgeCrossing(rings))
                return true;

            // Condition 2: partial overlap / mixed containment between distinct rings (including ancestor pairs).
            // (Catches overlapping polygons that meet only at vertices or collinear edges, with no proper crossing.)
            if (ringCount > 1 && HasPartialOverlapBetweenRings(rings))
                return true;

            // Condition 5: opposite-sign nested flush wall (island flush with cavity wall, or cavity flush with outer wall).
            if (ringCount > 1 && HasOppositeSignNestedFlushWall(rings))
                return true;

            return false;
        }

        private static bool TryExtractTwoChainXMonotoneSimpleRing(
            Polygon2d poly,
            out int loStart, out int loEnd, out int loStep,
            out int hiStart, out int hiEnd, out int hiStep)
        {
            loStart = loEnd = loStep = hiStart = hiEnd = hiStep = 0;
            int n = poly.VertexCount;
            if (n < 3)
                return false;

            int anyMin = 0, anyMax = 0;
            double minX = poly[0].x, maxX = minX;
            for (int i = 1; i < n; ++i) {
                double x = poly[i].x;
                if (x < minX) { minX = x; anyMin = i; }
                if (x > maxX) { maxX = x; anyMax = i; }
            }
            if (!(maxX > minX))
                return false;

            int Next(int i) => i + 1 == n ? 0 : i + 1;
            int Prev(int i) => i == 0 ? n - 1 : i - 1;

            // Find maximal contiguous cyclic run at x == minX and verify strict Y-monotonicity along it.
            int minStart = anyMin, minEnd = anyMin;
            int minRunEdges = 0;
            while (poly[Prev(minStart)].x == minX) {
                minStart = Prev(minStart);
                if (++minRunEdges >= n)
                    return false;
            }
            while (poly[Next(minEnd)].x == minX) {
                minEnd = Next(minEnd);
                if (++minRunEdges >= n)
                    return false;
            }
            if (minRunEdges > 0) {
                int yDir = 0;
                int c = minStart;
                for (int k = 0; k < minRunEdges; ++k) {
                    int nx = Next(c);
                    double dy = poly[nx].y - poly[c].y;
                    if (dy == 0.0)
                        return false;
                    int d = dy > 0.0 ? 1 : -1;
                    if (yDir == 0) yDir = d;
                    else if (d != yDir) return false;
                    c = nx;
                }
            }

            // Find maximal contiguous cyclic run at x == maxX and verify strict Y-monotonicity along it.
            int maxStart = anyMax, maxEnd = anyMax;
            int maxRunEdges = 0;
            while (poly[Prev(maxStart)].x == maxX) {
                maxStart = Prev(maxStart);
                if (++maxRunEdges >= n)
                    return false;
            }
            while (poly[Next(maxEnd)].x == maxX) {
                maxEnd = Next(maxEnd);
                if (++maxRunEdges >= n)
                    return false;
            }
            if (maxRunEdges > 0) {
                int yDir = 0;
                int c = maxStart;
                for (int k = 0; k < maxRunEdges; ++k) {
                    int nx = Next(c);
                    double dy = poly[nx].y - poly[c].y;
                    if (dy == 0.0)
                        return false;
                    int d = dy > 0.0 ? 1 : -1;
                    if (yDir == 0) yDir = d;
                    else if (d != yDir) return false;
                    c = nx;
                }
            }

            // Verify Chain A (minEnd -> maxStart via Next) and Chain B (minStart -> maxEnd via Prev)
            // are strictly X-increasing and together with the minX/maxX runs account for all n edges.
            int aEdges = 0, bEdges = 0;
            int cur = minEnd;
            while (cur != maxStart) {
                int nxt = Next(cur);
                if (!(poly[nxt].x > poly[cur].x))
                    return false;
                cur = nxt;
                if (++aEdges >= n)
                    return false;
            }
            cur = minStart;
            while (cur != maxEnd) {
                int nxt = Prev(cur);
                if (!(poly[nxt].x > poly[cur].x))
                    return false;
                cur = nxt;
                if (++bEdges >= n)
                    return false;
            }
            if (minRunEdges + maxRunEdges + aEdges + bEdges != n)
                return false;

            // Two-pointer O(n) exact sweep over overlapping (Chain A, Chain B) edge pairs.
            int a0i = minEnd, a1i = Next(a0i);
            int b0i = minStart, b1i = Prev(b0i);
            bool chainAIsLower;
            if (a0i == b0i) {
                int ori = ExactPredicates.Orient2d(poly[a0i], poly[a1i], poly[b1i]);
                if (ori == 0)
                    return false;
                chainAIsLower = ori > 0;
            } else {
                chainAIsLower = poly[a0i].y < poly[b0i].y;
            }

            while (true) {
                Vector2d a0 = poly[a0i], a1 = poly[a1i];
                Vector2d b0 = poly[b0i], b1 = poly[b1i];

                if (a0i != b0i && a1i != b1i) {
                    if (SegmentsMeetClosedExact(a0, a1, b0, b1))
                        return false;
                } else if (a1i == b1i) {
                    if (ExactPredicates.Orient2d(poly[a1i], a0, b0) == 0)
                        return false;
                    break;
                }

                if (a1.x < b1.x) {
                    a0i = a1i;
                    a1i = Next(a0i);
                } else if (b1.x < a1.x) {
                    b0i = b1i;
                    b1i = Prev(b0i);
                } else {
                    if (a1i == maxStart && b1i == maxEnd)
                        break;
                    if (a1 == b1)
                        return false;
                    a0i = a1i;
                    a1i = Next(a0i);
                    b0i = b1i;
                    b1i = Prev(b0i);
                }
            }

            if (chainAIsLower) {
                loStart = minEnd; loEnd = maxStart; loStep = 1;
                hiStart = minStart; hiEnd = maxEnd; hiStep = -1;
            } else {
                loStart = minStart; loEnd = maxEnd; loStep = -1;
                hiStart = minEnd; hiEnd = maxStart; hiStep = 1;
            }
            return true;
        }

        private static bool IsTwoChainXMonotoneSimpleRing(Polygon2d poly)
        {
            return TryExtractTwoChainXMonotoneSimpleRing(poly, out _, out _, out _, out _, out _, out _);
        }

        private static bool IsTwoRingStrictlyNestedXMonotone(
            Polygon2d outer, in AxisAlignedBox2d outerBox,
            Polygon2d inner, in AxisAlignedBox2d innerBox)
        {
            if (!(innerBox.Min.x > outerBox.Min.x && innerBox.Max.x < outerBox.Max.x &&
                  innerBox.Min.y > outerBox.Min.y && innerBox.Max.y < outerBox.Max.y))
                return false;

            if (!TryExtractTwoChainXMonotoneSimpleRing(outer,
                    out int oLoStart, out int oLoEnd, out int oLoStep,
                    out int oHiStart, out int oHiEnd, out int oHiStep))
                return false;

            if (!TryExtractTwoChainXMonotoneSimpleRing(inner,
                    out int iLoStart, out int iLoEnd, out int iLoStep,
                    out int iHiStart, out int iHiEnd, out int iHiStep))
                return false;

            return IsChainStrictlyBelowChain(outer, oLoStart, oLoEnd, oLoStep, inner, iLoStart, iLoEnd, iLoStep) &&
                   IsChainStrictlyBelowChain(inner, iHiStart, iHiEnd, iHiStep, outer, oHiStart, oHiEnd, oHiStep);
        }

        private static bool IsChainStrictlyBelowChain(
            Polygon2d lowPoly, int lowStart, int lowEnd, int lowStep,
            Polygon2d highPoly, int highStart, int highEnd, int highStep)
        {
            int nLow = lowPoly.VertexCount;
            int nHigh = highPoly.VertexCount;
            int AdvLow(int i) => lowStep > 0 ? (i + 1 == nLow ? 0 : i + 1) : (i == 0 ? nLow - 1 : i - 1);
            int AdvHigh(int i) => highStep > 0 ? (i + 1 == nHigh ? 0 : i + 1) : (i == 0 ? nHigh - 1 : i - 1);

            int a0i = lowStart, a1i = AdvLow(a0i);
            int b0i = highStart, b1i = AdvHigh(b0i);

            while (lowPoly[a1i].x <= highPoly[b0i].x) {
                if (a1i == lowEnd)
                    return false;
                a0i = a1i;
                a1i = AdvLow(a0i);
            }
            while (highPoly[b1i].x <= lowPoly[a0i].x) {
                if (b1i == highEnd)
                    return false;
                b0i = b1i;
                b1i = AdvHigh(b0i);
            }

            while (true) {
                Vector2d a0 = lowPoly[a0i], a1 = lowPoly[a1i];
                Vector2d b0 = highPoly[b0i], b1 = highPoly[b1i];

                if (b0.x >= a0.x && b0.x <= a1.x && ExactPredicates.Orient2d(a0, a1, b0) <= 0)
                    return false;
                if (b1.x >= a0.x && b1.x <= a1.x && ExactPredicates.Orient2d(a0, a1, b1) <= 0)
                    return false;
                if (a0.x >= b0.x && a0.x <= b1.x && ExactPredicates.Orient2d(b0, b1, a0) >= 0)
                    return false;
                if (a1.x >= b0.x && a1.x <= b1.x && ExactPredicates.Orient2d(b0, b1, a1) >= 0)
                    return false;

                if (a1.x < b1.x) {
                    if (a1i == lowEnd)
                        return true;
                    a0i = a1i;
                    a1i = AdvLow(a0i);
                } else if (b1.x < a1.x) {
                    if (b1i == highEnd)
                        return true;
                    b0i = b1i;
                    b1i = AdvHigh(b0i);
                } else {
                    if (a1i == lowEnd || b1i == highEnd)
                        return true;
                    a0i = a1i;
                    a1i = AdvLow(a0i);
                    b0i = b1i;
                    b1i = AdvHigh(b0i);
                }
            }
        }

        private static double DistPointToLineSq(Vector2d p, Vector2d a, Vector2d b, double lenSq)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double cross = dx * (p.y - a.y) - dy * (p.x - a.x);
            return (cross * cross) / lenSq;
        }

        private static bool EdgesAgreeAsWalls(Vector2d a0, Vector2d a1, Vector2d b0, Vector2d b1, double tol)
        {
            double ax = a1.x - a0.x, ay = a1.y - a0.y;
            double bx = b1.x - b0.x, by = b1.y - b0.y;
            double lenASq = ax * ax + ay * ay;
            double lenBSq = bx * bx + by * by;
            if (!(lenASq > 0.0) || !(lenBSq > 0.0))
                return false;
            // Require near-parallel walls (|sin(theta)| <= 1e-3) so perpendicular micro-edges cannot match.
            double cross = ax * by - ay * bx;
            if (cross * cross > 1e-6 * lenASq * lenBSq)
                return false;
            double tolSq = tol * tol;
            if (lenASq <= lenBSq)
                return DistPointToLineSq(a0, b0, b1, lenBSq) <= tolSq && DistPointToLineSq(a1, b0, b1, lenBSq) <= tolSq;
            return DistPointToLineSq(b0, a0, a1, lenASq) <= tolSq && DistPointToLineSq(b1, a0, a1, lenASq) <= tolSq;
        }

        private static bool IsWallAgreeingTouch(
            Polygon2d polyI, int edgeIdxI, Vector2d iA, Vector2d iB,
            Polygon2d polyJ, int edgeIdxJ, Vector2d jA, Vector2d jB,
            double tol)
        {
            if (!(tol > 0.0) || !MathUtil.IsFinite(tol))
                return false;

            // 1. Both edges run along the same wall within tol.
            if (EdgesAgreeAsWalls(iA, iB, jA, jB, tol))
                return true;

            double tolSq = tol * tol;

            // 2. Corner-to-corner touch within tol.
            if (iA.DistanceSquared(jA) <= tolSq || iA.DistanceSquared(jB) <= tolSq ||
                iB.DistanceSquared(jA) <= tolSq || iB.DistanceSquared(jB) <= tolSq)
                return true;

            // 3. Wall corner touching the interior of an agreeing wall: endpoint within tol of other edge
            //    and its adjacent edge in the same ring runs along the other edge within tol.
            var segJ = new Segment2d(jA, jB);
            int ni = polyI.VertexCount;
            if (segJ.DistanceSquared(iA) <= tolSq) {
                Vector2d prevI = polyI[(edgeIdxI - 1 + ni) % ni];
                if (EdgesAgreeAsWalls(prevI, iA, jA, jB, tol))
                    return true;
            }
            if (segJ.DistanceSquared(iB) <= tolSq) {
                Vector2d nextI = polyI[(edgeIdxI + 2) % ni];
                if (EdgesAgreeAsWalls(iB, nextI, jA, jB, tol))
                    return true;
            }

            var segI = new Segment2d(iA, iB);
            int nj = polyJ.VertexCount;
            if (segI.DistanceSquared(jA) <= tolSq) {
                Vector2d prevJ = polyJ[(edgeIdxJ - 1 + nj) % nj];
                if (EdgesAgreeAsWalls(prevJ, jA, iA, iB, tol))
                    return true;
            }
            if (segI.DistanceSquared(jB) <= tolSq) {
                Vector2d nextJ = polyJ[(edgeIdxJ + 2) % nj];
                if (EdgesAgreeAsWalls(jB, nextJ, iA, iB, tol))
                    return true;
            }

            return false;
        }

        private static bool HasProperOrSelfEdgeCrossing(List<RingInfo> rings)
        {
            if (rings.Count == 1 && IsTwoChainXMonotoneSimpleRing(rings[0].ScaledPoly))
                return false;

            int totalEdges = 0;
            for (int r = 0; r < rings.Count; ++r)
                totalEdges += rings[r].ScaledPoly.VertexCount;
            if (totalEdges < 2)
                return false;

            var ringTols = new double[rings.Count];
            for (int r = 0; r < rings.Count; ++r)
                ringTols[r] = ToleranceOf(rings[r].BoundsS);

            var edges = new SweepEdge2d[totalEdges];
            var keys = new double[totalEdges];
            var order = new int[totalEdges];
            int idx = 0;
            for (int r = 0; r < rings.Count; ++r) {
                Polygon2d poly = rings[r].ScaledPoly;
                int n = poly.VertexCount;
                for (int i = 0; i < n; ++i) {
                    Vector2d a = poly[i];
                    Vector2d b = poly[(i + 1) % n];
                    double minX = a.x < b.x ? a.x : b.x;
                    edges[idx] = new SweepEdge2d {
                        RingIdx = r,
                        EdgeIdx = i,
                        A = a,
                        B = b,
                        MinX = minX,
                        MaxX = a.x > b.x ? a.x : b.x,
                        MinY = a.y < b.y ? a.y : b.y,
                        MaxY = a.y > b.y ? a.y : b.y
                    };
                    keys[idx] = minX;
                    order[idx] = idx;
                    idx++;
                }
            }

            Array.Sort(keys, order);

            for (int oi = 0; oi < totalEdges; ++oi) {
                SweepEdge2d ei = edges[order[oi]];
                Polygon2d polyI = rings[ei.RingIdx].ScaledPoly;
                int rni = polyI.VertexCount;
                for (int oj = oi + 1; oj < totalEdges; ++oj) {
                    if (keys[oj] > ei.MaxX)
                        break;
                    SweepEdge2d ej = edges[order[oj]];
                    if (ej.MaxY < ei.MinY || ej.MinY > ei.MaxY)
                        continue;

                    if (ei.RingIdx == ej.RingIdx) {
                        int diff = Math.Abs(ei.EdgeIdx - ej.EdgeIdx);
                        if (diff <= 1 || diff == rni - 1)
                            continue;
                        // Any contact between non-adjacent edges of the same ring is a self-intersection or self-touch.
                        if (SegmentsMeetClosedExact(ei.A, ei.B, ej.A, ej.B))
                            return true;
                        continue;
                    }

                    // Distinct rings: trigger on any strict proper crossing except walls agreeing within RingTolerance.
                    int o1 = ExactPredicates.Orient2d(ei.A, ei.B, ej.A);
                    int o2 = ExactPredicates.Orient2d(ei.A, ei.B, ej.B);
                    if ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) {
                        int o3 = ExactPredicates.Orient2d(ej.A, ej.B, ei.A);
                        int o4 = ExactPredicates.Orient2d(ej.A, ej.B, ei.B);
                        if ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)) {
                            double tol = Math.Max(ringTols[ei.RingIdx], ringTols[ej.RingIdx]);
                            if (!IsWallAgreeingTouch(polyI, ei.EdgeIdx, ei.A, ei.B,
                                                     rings[ej.RingIdx].ScaledPoly, ej.EdgeIdx, ej.A, ej.B, tol))
                                return true;
                        }
                    }
                }
            }
            return false;
        }

        private static bool HasWorldProperInterRingCrossing(List<RingInfo> rings, int exp)
        {
            if (rings.Count == 2 && rings[1].Parent == 0 &&
                IsTwoRingStrictlyNestedXMonotone(rings[0].WorldPoly, rings[0].WorldPoly.GetBounds(),
                                                 rings[1].WorldPoly, rings[1].WorldPoly.GetBounds()))
                return false;

            int totalEdges = 0;
            for (int r = 0; r < rings.Count; ++r)
                totalEdges += rings[r].WorldPoly.VertexCount;
            if (totalEdges < 2)
                return false;

            var ringWorldTols = new double[rings.Count];
            for (int r = 0; r < rings.Count; ++r)
                ringWorldTols[r] = ScaleByPow2(ToleranceOf(rings[r].BoundsS), exp);

            var edges = new SweepEdge2d[totalEdges];
            var keys = new double[totalEdges];
            var order = new int[totalEdges];
            int idx = 0;
            for (int r = 0; r < rings.Count; ++r) {
                Polygon2d poly = rings[r].WorldPoly;
                int n = poly.VertexCount;
                for (int i = 0; i < n; ++i) {
                    Vector2d a = poly[i];
                    Vector2d b = poly[(i + 1) % n];
                    double minX = a.x < b.x ? a.x : b.x;
                    edges[idx] = new SweepEdge2d {
                        RingIdx = r,
                        EdgeIdx = i,
                        A = a,
                        B = b,
                        MinX = minX,
                        MaxX = a.x > b.x ? a.x : b.x,
                        MinY = a.y < b.y ? a.y : b.y,
                        MaxY = a.y > b.y ? a.y : b.y
                    };
                    keys[idx] = minX;
                    order[idx] = idx;
                    idx++;
                }
            }

            Array.Sort(keys, order);

            for (int oi = 0; oi < totalEdges; ++oi) {
                SweepEdge2d ei = edges[order[oi]];
                Polygon2d polyI = rings[ei.RingIdx].WorldPoly;
                for (int oj = oi + 1; oj < totalEdges; ++oj) {
                    if (keys[oj] > ei.MaxX)
                        break;
                    SweepEdge2d ej = edges[order[oj]];
                    if (ej.RingIdx == ei.RingIdx)
                        continue;
                    if (ej.MaxY < ei.MinY || ej.MinY > ei.MaxY)
                        continue;
                    int o1 = ExactPredicates.Orient2d(ei.A, ei.B, ej.A);
                    int o2 = ExactPredicates.Orient2d(ei.A, ei.B, ej.B);
                    if ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) {
                        int o3 = ExactPredicates.Orient2d(ej.A, ej.B, ei.A);
                        int o4 = ExactPredicates.Orient2d(ej.A, ej.B, ei.B);
                        if ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)) {
                            double tol = Math.Max(ringWorldTols[ei.RingIdx], ringWorldTols[ej.RingIdx]);
                            if (!IsWallAgreeingTouch(polyI, ei.EdgeIdx, ei.A, ei.B,
                                                     rings[ej.RingIdx].WorldPoly, ej.EdgeIdx, ej.A, ej.B, tol))
                                return true;
                        }
                    }
                }
            }
            return false;
        }

        private static bool IsRingAncestor(List<RingInfo> rings, int ancestor, int desc)
        {
            int p = rings[desc].Parent;
            while (p >= 0) {
                if (p == ancestor)
                    return true;
                p = rings[p].Parent;
            }
            return false;
        }

        private static bool HasPartialOverlapBetweenRings(List<RingInfo> rings)
        {
            int n = rings.Count;
            for (int i = 0; i < n; ++i) {
                AxisAlignedBox2d bi = rings[i].BoundsS;
                for (int j = i + 1; j < n; ++j) {
                    AxisAlignedBox2d bj = rings[j].BoundsS;
                    if (bi.Max.x < bj.Min.x || bj.Max.x < bi.Min.x || bi.Max.y < bj.Min.y || bj.Max.y < bi.Min.y)
                        continue;

                    if (IsRingAncestor(rings, i, j)) {
                        if (RingHasPointOutside(rings[i].ScaledPoly, bi, rings[j].ScaledPoly))
                            return true;
                        continue;
                    }
                    if (IsRingAncestor(rings, j, i)) {
                        if (RingHasPointOutside(rings[j].ScaledPoly, bj, rings[i].ScaledPoly))
                            return true;
                        continue;
                    }

                    if (RingHasInteriorPointInOther(rings[i].ScaledPoly, bi, rings[j].ScaledPoly) ||
                        RingHasInteriorPointInOther(rings[j].ScaledPoly, bj, rings[i].ScaledPoly))
                        return true;
                }
            }
            return false;
        }

        private static bool RingHasPointOutside(Polygon2d outer, in AxisAlignedBox2d outerBox, Polygon2d desc)
        {
            double tol = ToleranceOf(outerBox);
            int hint = 0;
            int no = outer.VertexCount;
            int m = desc.VertexCount;

            for (int k = 0; k < m; ++k) {
                Vector2d p = desc[k];
                if (IsOnRing(outer, p, tol, ref hint))
                    continue;
                if (!outerBox.Contains(p) || PointInPolygonExact(outer, p) < 0)
                    return true;
            }

            for (int k = 0; k < m; ++k) {
                Vector2d a = desc[k];
                Vector2d b = desc[(k + 1) % m];
                Vector2d mid = new Vector2d(0.5 * a.x + 0.5 * b.x, 0.5 * a.y + 0.5 * b.y);
                if (!IsOnRing(outer, mid, tol, ref hint)) {
                    if (!outerBox.Contains(mid) || PointInPolygonExact(outer, mid) < 0)
                        return true;
                } else if (!EdgesAgreeAsWalls(a, b, outer[hint], outer[(hint + 1) % no], tol)) {
                    // Midpoint grazed a non-collinear boundary vertex/edge; probe quarter-points along the segment.
                    Vector2d q1 = new Vector2d(0.75 * a.x + 0.25 * b.x, 0.75 * a.y + 0.25 * b.y);
                    if (!IsOnRing(outer, q1, tol, ref hint) && (!outerBox.Contains(q1) || PointInPolygonExact(outer, q1) < 0))
                        return true;
                    Vector2d q3 = new Vector2d(0.25 * a.x + 0.75 * b.x, 0.25 * a.y + 0.75 * b.y);
                    if (!IsOnRing(outer, q3, tol, ref hint) && (!outerBox.Contains(q3) || PointInPolygonExact(outer, q3) < 0))
                        return true;
                }
            }
            return false;
        }

        private static bool RingHasInteriorPointInOther(Polygon2d outer, in AxisAlignedBox2d outerBox, Polygon2d probe)
        {
            double tol = ToleranceOf(outerBox);
            int hint = 0;
            int m = probe.VertexCount;

            for (int k = 0; k < m; ++k) {
                Vector2d p = probe[k];
                if (!outerBox.Contains(p))
                    continue;
                if (IsOnRing(outer, p, tol, ref hint))
                    continue;
                if (PointInPolygonExact(outer, p) > 0)
                    return true;
            }

            // Check edge midpoints for polygons whose vertices all lie on the other ring's boundary (e.g. notched prisms).
            for (int k = 0; k < m; ++k) {
                Vector2d a = probe[k];
                Vector2d b = probe[(k + 1) % m];
                if (Math.Max(a.x, b.x) < outerBox.Min.x || Math.Min(a.x, b.x) > outerBox.Max.x ||
                    Math.Max(a.y, b.y) < outerBox.Min.y || Math.Min(a.y, b.y) > outerBox.Max.y)
                    continue;
                Vector2d mid = new Vector2d(0.5 * a.x + 0.5 * b.x, 0.5 * a.y + 0.5 * b.y);
                if (IsOnRing(outer, mid, tol, ref hint))
                    continue;
                if (PointInPolygonExact(outer, mid) > 0)
                    return true;
            }
            return false;
        }

        private static bool HasOppositeSignNestedFlushWall(List<RingInfo> rings)
        {
            for (int i = 0; i < rings.Count; ++i) {
                int p = rings[i].Parent;
                if (p < 0)
                    continue;
                int si = rings[i].SignedAreaS > 0.0 ? 1 : -1;
                int sp = rings[p].SignedAreaS > 0.0 ? 1 : -1;
                if (si == sp)
                    continue; // Same-sign nesting is Condition 3.

                // Check whether child ring i and opposite-sign parent ring p share a positive-length collinear boundary stretch.
                if (RingsShareCollinearStretchExact(rings[i].ScaledPoly, rings[i].BoundsS, rings[p].ScaledPoly))
                    return true;
            }
            return false;
        }

        private static bool RingsShareCollinearStretchExact(Polygon2d a, in AxisAlignedBox2d boxA, Polygon2d b)
        {
            int na = a.VertexCount;
            int nb = b.VertexCount;

            // Collect only edges of b whose bounding box intersects boxA.
            var bCand = new List<int>();
            for (int j = 0; j < nb; ++j) {
                Vector2d p = b[j];
                Vector2d q = b[(j + 1) % nb];
                double qMinX = p.x < q.x ? p.x : q.x, qMaxX = p.x > q.x ? p.x : q.x;
                double qMinY = p.y < q.y ? p.y : q.y, qMaxY = p.y > q.y ? p.y : q.y;
                if (qMaxX >= boxA.Min.x && qMinX <= boxA.Max.x && qMaxY >= boxA.Min.y && qMinY <= boxA.Max.y)
                    bCand.Add(j);
            }
            if (bCand.Count == 0)
                return false;

            // Sweep-sort edges of a by MinX when na * bCand.Count is large.
            if ((long)na * bCand.Count > 256) {
                var aKeys = new double[na];
                var aOrder = new int[na];
                var aMaxX = new double[na];
                for (int i = 0; i < na; ++i) {
                    double x0 = a[i].x, x1 = a[(i + 1) % na].x;
                    aKeys[i] = x0 < x1 ? x0 : x1;
                    aMaxX[i] = x0 > x1 ? x0 : x1;
                    aOrder[i] = i;
                }
                Array.Sort(aKeys, aOrder);

                for (int bi = 0; bi < bCand.Count; ++bi) {
                    int j = bCand[bi];
                    Vector2d p = b[j];
                    Vector2d q = b[(j + 1) % nb];
                    double qMinX = p.x < q.x ? p.x : q.x, qMaxX = p.x > q.x ? p.x : q.x;
                    double qMinY = p.y < q.y ? p.y : q.y, qMaxY = p.y > q.y ? p.y : q.y;
                    for (int ai = 0; ai < na; ++ai) {
                        if (aKeys[ai] > qMaxX)
                            break;
                        int i = aOrder[ai];
                        if (aMaxX[i] < qMinX)
                            continue;
                        if (EdgesShareCollinearStretchExact(a[i], a[(i + 1) % na], p, q, qMinX, qMaxX, qMinY, qMaxY))
                            return true;
                    }
                }
                return false;
            }

            for (int bi = 0; bi < bCand.Count; ++bi) {
                int j = bCand[bi];
                Vector2d p = b[j];
                Vector2d q = b[(j + 1) % nb];
                double qMinX = p.x < q.x ? p.x : q.x, qMaxX = p.x > q.x ? p.x : q.x;
                double qMinY = p.y < q.y ? p.y : q.y, qMaxY = p.y > q.y ? p.y : q.y;

                for (int i = 0; i < na; ++i) {
                    if (EdgesShareCollinearStretchExact(a[i], a[(i + 1) % na], p, q, qMinX, qMaxX, qMinY, qMaxY))
                        return true;
                }
            }
            return false;
        }

        private static bool EdgesShareCollinearStretchExact(
            Vector2d u, Vector2d v, Vector2d p, Vector2d q,
            double qMinX, double qMaxX, double qMinY, double qMaxY)
        {
            if ((u.x < v.x ? v.x : u.x) < qMinX || (u.x < v.x ? u.x : v.x) > qMaxX ||
                (u.y < v.y ? v.y : u.y) < qMinY || (u.y < v.y ? u.y : v.y) > qMaxY)
                return false;
            if (ExactPredicates.Orient2d(u, v, p) != 0 || ExactPredicates.Orient2d(u, v, q) != 0)
                return false;
            if (Math.Abs(v.x - u.x) >= Math.Abs(v.y - u.y)) {
                double lo = Math.Max(Math.Min(u.x, v.x), qMinX);
                double hi = Math.Min(Math.Max(u.x, v.x), qMaxX);
                return hi > lo;
            }
            double loY = Math.Max(Math.Min(u.y, v.y), qMinY);
            double hiY = Math.Min(Math.Max(u.y, v.y), qMaxY);
            return hiY > loY;
        }

        private static bool SegmentsMeetClosedExact(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);
            if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)))
                return true;
            if (o1 == 0 && OnSegmentBox(a, b, c)) return true;
            if (o2 == 0 && OnSegmentBox(a, b, d)) return true;
            if (o3 == 0 && OnSegmentBox(c, d, a)) return true;
            if (o4 == 0 && OnSegmentBox(c, d, b)) return true;
            return false;
        }

        // ---- Stage 3 Exact 2D Positive-Winding Planar Arrangement ----

        private enum ResolveOutcome
        {
            Ok = 0,
            Cancelled = 1,
            ExceededMaxSegments = 2
        }

        private struct InputSeg2d
        {
            public Vector2d A;
            public Vector2d B;
            public double MinX;
            public double MaxX;
            public double MinY;
            public double MaxY;
            public int Weight;
        }

        private struct ArrHalfEdge
        {
            public int From;
            public int To;
            public int Twin;
            public int SignedMult; // w(left) - w(right)
            public int Next;
            public int Face;
            public bool Keep;
        }

        private ResolveOutcome ResolveRingsExact2d(
            List<RingInfo> rings,
            int exp,
            double originU,
            double originV,
            int maxSegmentsPerSlice,
            object? cancelLock,
            volatileBool cancelledFlag,
            out List<GeneralPolygon2d> outPolys,
            out double netAreaS,
            out bool hasPostRoundingCrossing,
            out bool hasNegativeWinding)
        {
            outPolys = new List<GeneralPolygon2d>();
            netAreaS = 0.0;
            hasPostRoundingCrossing = false;
            hasNegativeWinding = false;

            // 1. Collect directed segments of all rings with their merged-ring multiplicity per direction.
            // Double-sided coincident surfaces (Directions == 3) that survived cancellation count once with
            // CCW (+1) at even depth and CW (-1) at odd depth (matching PR #4801).
            var segs = new List<InputSeg2d>();
            for (int r = 0; r < rings.Count; ++r) {
                Polygon2d poly = rings[r].ScaledPoly;
                bool flipDir = false;
                int weight;
                if (rings[r].Directions == 3) {
                    bool wantCCW = (rings[r].Depth & 1) == 0;
                    bool isCCW = rings[r].SignedAreaS > 0.0;
                    flipDir = wantCCW != isCCW;
                    weight = 1;
                } else {
                    weight = rings[r].SignedAreaS > 0.0 ? rings[r].PosCount : rings[r].NegCount;
                }
                if (weight <= 0)
                    continue;
                int n = poly.VertexCount;
                for (int i = 0; i < n; ++i) {
                    Vector2d a = flipDir ? poly[(i + 1) % n] : poly[i];
                    Vector2d b = flipDir ? poly[i] : poly[(i + 1) % n];
                    if (a == b)
                        continue;
                    segs.Add(new InputSeg2d {
                        A = a,
                        B = b,
                        MinX = a.x < b.x ? a.x : b.x,
                        MaxX = a.x > b.x ? a.x : b.x,
                        MinY = a.y < b.y ? a.y : b.y,
                        MaxY = a.y > b.y ? a.y : b.y,
                        Weight = weight
                    });
                }
            }

            int m = segs.Count;
            if (m == 0)
                return ResolveOutcome.Ok;

            // 2. Find all exact segment-segment splits via MinX sweep + ExactPredicates.Orient2d filter.
            var keys = new double[m];
            var order = new int[m];
            for (int i = 0; i < m; ++i) {
                keys[i] = segs[i].MinX;
                order[i] = i;
            }
            Array.Sort(keys, order);
            var splits = new List<ExactRat>?[m];

            void AddSplit(int segIdx, ExactRat t)
            {
                if (t.Sign > 0 && t < ExactRat.One) {
                    List<ExactRat>? list = splits[segIdx];
                    if (list == null) {
                        list = new List<ExactRat>(4);
                        splits[segIdx] = list;
                    }
                    list.Add(t);
                }
            }

            int totalSplits = 0;
            int cancelTicks = 0;
            bool CheckCancelTick(int mask)
            {
                if ((++cancelTicks & mask) == 0 && (cancelledFlag.Value || IsCancelled(cancelLock))) {
                    cancelledFlag.Value = true;
                    return true;
                }
                return false;
            }

            for (int oi = 0; oi < m; ++oi) {
                if (CheckCancelTick(255))
                    return ResolveOutcome.Cancelled;
                int i = order[oi];
                InputSeg2d si = segs[i];
                for (int oj = oi + 1; oj < m; ++oj) {
                    if (keys[oj] > si.MaxX)
                        break;
                    if (CheckCancelTick(4095))
                        return ResolveOutcome.Cancelled;
                    int j = order[oj];
                    InputSeg2d sj = segs[j];
                    if (sj.MaxY < si.MinY || sj.MinY > si.MaxY)
                        continue;

                    // Fast-skip non-collinear shared-endpoint touches with a single Orient2d predicate.
                    bool shareA = si.A == sj.A || si.A == sj.B;
                    bool shareB = si.B == sj.A || si.B == sj.B;
                    if (shareA ^ shareB) {
                        Vector2d other = (sj.A == si.A || sj.A == si.B) ? sj.B : sj.A;
                        if (ExactPredicates.Orient2d(si.A, si.B, other) != 0)
                            continue;
                    }

                    int o1 = ExactPredicates.Orient2d(si.A, si.B, sj.A);
                    int o2 = ExactPredicates.Orient2d(si.A, si.B, sj.B);
                    if ((o1 > 0 && o2 > 0) || (o1 < 0 && o2 < 0))
                        continue;
                    int o3 = ExactPredicates.Orient2d(sj.A, sj.B, si.A);
                    int o4 = ExactPredicates.Orient2d(sj.A, sj.B, si.B);
                    if ((o3 > 0 && o4 > 0) || (o3 < 0 && o4 < 0))
                        continue;

                    ComputeExactSplits(si.A, si.B, sj.A, sj.B, i, j, AddSplit, ref totalSplits);
                    if ((long)m + totalSplits > (long)maxSegmentsPerSlice * 2L + 64L) {
                        // Guard against quadratic blowup before allocating exact vertices; exact atomic edge check below.
                        if (CountEstimatedAtomicEdges(m, splits) > maxSegmentsPerSlice)
                            return ResolveOutcome.ExceededMaxSegments;
                    }
                }
            }

            // 3. Build hybrid exact vertex table (Kind 0 input/exact doubles, Kind 1 non-double rationals)
            //    and net atomic directed edge multiplicities.
            var doubleVertMap = new Dictionary<DoublePtKey, int>(m);
            var ratVertMap = new Dictionary<RatPtKey, int>();
            var verts = new List<ArrVert>(m);

            int GetDoubleVid(double x, double y)
            {
                var k = new DoublePtKey(x, y);
                if (!doubleVertMap.TryGetValue(k, out int id)) {
                    id = verts.Count;
                    doubleVertMap[k] = id;
                    verts.Add(new ArrVert(x, y));
                }
                return id;
            }

            int GetRatVid(ExactRat rx, ExactRat ry)
            {
                if (rx.TryToExactDouble(out double dx) && ry.TryToExactDouble(out double dy))
                    return GetDoubleVid(dx, dy);
                var k = new RatPtKey(rx, ry);
                if (!ratVertMap.TryGetValue(k, out int id)) {
                    id = verts.Count;
                    ratVertMap[k] = id;
                    verts.Add(new ArrVert(rx, ry));
                }
                return id;
            }

            var edgeNet = new Dictionary<long, int>(m, EdgeKeyComparer.Instance);
            int atomicCount = 0;

            bool AddAtomic(int u, int v, int weight)
            {
                if (u == v)
                    return true;
                long k = MakeUndirectedKey(u, v);
                int delta = u < v ? weight : -weight;
                if (!edgeNet.TryGetValue(k, out int cur)) {
                    atomicCount++;
                    if (atomicCount > maxSegmentsPerSlice)
                        return false;
                    edgeNet[k] = delta;
                } else {
                    edgeNet[k] = cur + delta;
                }
                return true;
            }

            for (int i = 0; i < m; ++i) {
                if (CheckCancelTick(255))
                    return ResolveOutcome.Cancelled;
                InputSeg2d s = segs[i];
                List<ExactRat>? sp = splits[i];
                if (sp == null || sp.Count == 0) {
                    if (!AddAtomic(GetDoubleVid(s.A.x, s.A.y), GetDoubleVid(s.B.x, s.B.y), s.Weight))
                        return ResolveOutcome.ExceededMaxSegments;
                    continue;
                }
                sp.Sort();
                ExactRat ax = ExactRat.FromDouble(s.A.x), ay = ExactRat.FromDouble(s.A.y);
                ExactRat bx = ExactRat.FromDouble(s.B.x), by = ExactRat.FromDouble(s.B.y);
                BigInteger dxN = bx.Num * ax.Den - ax.Num * bx.Den, dxD = bx.Den * ax.Den;
                BigInteger dyN = by.Num * ay.Den - ay.Num * by.Den, dyD = by.Den * ay.Den;

                int prevV = GetDoubleVid(s.A.x, s.A.y);
                ExactRat prevT = ExactRat.Zero;
                for (int k = 0; k < sp.Count; ++k) {
                    if (CheckCancelTick(255))
                        return ResolveOutcome.Cancelled;
                    ExactRat t = sp[k];
                    if (t == prevT)
                        continue;
                    prevT = t;
                    // a + t * (b - a)
                    BigInteger pxN = ax.Num * (t.Den * dxD) + (t.Num * dxN) * ax.Den;
                    BigInteger pxD = ax.Den * t.Den * dxD;
                    BigInteger pyN = ay.Num * (t.Den * dyD) + (t.Num * dyN) * ay.Den;
                    BigInteger pyD = ay.Den * t.Den * dyD;
                    int curV = GetRatVid(ExactRat.Create(pxN, pxD), ExactRat.Create(pyN, pyD));
                    if (!AddAtomic(prevV, curV, s.Weight))
                        return ResolveOutcome.ExceededMaxSegments;
                    prevV = curV;
                }
                if (!AddAtomic(prevV, GetDoubleVid(s.B.x, s.B.y), s.Weight))
                    return ResolveOutcome.ExceededMaxSegments;
            }

            // 4. Build planar half-edge DCEL for surviving edges with nonzero net multiplicity using flat CSR adjacency.
            var hes = new List<ArrHalfEdge>(edgeNet.Count * 2);
            var outDeg = new int[verts.Count];

            foreach (var kv in edgeNet) {
                if (CheckCancelTick(1023))
                    return ResolveOutcome.Cancelled;
                int net = kv.Value;
                if (net == 0)
                    continue;
                int u = (int)(kv.Key >> 32);
                int v = (int)(kv.Key & 0xFFFFFFFFL);
                int h0 = hes.Count;
                int h1 = h0 + 1;
                hes.Add(new ArrHalfEdge { From = u, To = v, Twin = h1, SignedMult = net, Next = -1, Face = -1 });
                hes.Add(new ArrHalfEdge { From = v, To = u, Twin = h0, SignedMult = -net, Next = -1, Face = -1 });
                outDeg[u]++;
                outDeg[v]++;
            }

            if (hes.Count == 0)
                return ResolveOutcome.Ok;

            var outOffset = new int[verts.Count + 1];
            for (int v = 0; v < verts.Count; ++v)
                outOffset[v + 1] = outOffset[v] + outDeg[v];
            var outData = new int[hes.Count];
            var outWrite = new int[verts.Count];
            Array.Copy(outOffset, outWrite, verts.Count);
            for (int h = 0; h < hes.Count; ++h)
                outData[outWrite[hes[h].From]++] = h;

            // Sort outgoing half-edges strictly CCW around each vertex (starting from +x).
            var outPos = new int[hes.Count];
            var tempHighDeg = (List<int>?)null;
            for (int v = 0; v < verts.Count; ++v) {
                if (CheckCancelTick(1023))
                    return ResolveOutcome.Cancelled;
                int start = outOffset[v];
                int deg = outOffset[v + 1] - start;
                if (deg == 0)
                    continue;
                if (deg == 1) {
                    outPos[outData[start]] = 0;
                    continue;
                }
                ArrVert orig = verts[v];
                if (deg == 2) {
                    if (ArrDirCompareCCW(orig, verts[hes[outData[start]].To], verts[hes[outData[start + 1]].To]) > 0) {
                        int tmp = outData[start];
                        outData[start] = outData[start + 1];
                        outData[start + 1] = tmp;
                    }
                    outPos[outData[start]] = 0;
                    outPos[outData[start + 1]] = 1;
                } else {
                    tempHighDeg ??= new List<int>(deg);
                    tempHighDeg.Clear();
                    for (int k = 0; k < deg; ++k)
                        tempHighDeg.Add(outData[start + k]);
                    tempHighDeg.Sort((hA, hB) => ArrDirCompareCCW(orig, verts[hes[hA].To], verts[hes[hB].To]));
                    for (int k = 0; k < deg; ++k) {
                        int h = tempHighDeg[k];
                        outData[start + k] = h;
                        outPos[h] = k;
                    }
                }
            }

            for (int i = 0; i < hes.Count; ++i) {
                if (CheckCancelTick(1023))
                    return ResolveOutcome.Cancelled;
                ArrHalfEdge he = hes[i];
                int start = outOffset[he.To];
                int deg = outOffset[he.To + 1] - start;
                int nextIdx = (outPos[he.Twin] - 1 + deg) % deg;
                he.Next = outData[start + nextIdx];
                hes[i] = he;
            }

            // 5. Trace planar faces.
            var faceHalfEdges = new List<List<int>>();
            for (int i = 0; i < hes.Count; ++i) {
                if (hes[i].Face >= 0)
                    continue;
                int fid = faceHalfEdges.Count;
                var fhe = new List<int>();
                int cur = i;
                while (true) {
                    if (CheckCancelTick(1023))
                        return ResolveOutcome.Cancelled;
                    ArrHalfEdge he = hes[cur];
                    he.Face = fid;
                    hes[cur] = he;
                    fhe.Add(cur);
                    cur = he.Next;
                    if (cur == i)
                        break;
                }
                faceHalfEdges.Add(fhe);
            }

            // 6. Group faces into connected planar graph components via twin edges.
            //    Find each component's exact unbounded outer face from its lex-min vertex (zero area arithmetic!).
            int numFaces = faceHalfEdges.Count;
            var faceComp = new int[numFaces];
            for (int i = 0; i < numFaces; ++i)
                faceComp[i] = -1;
            var localW = new int[numFaces];
            var wVisited = new bool[numFaces];
            var compOuterFace = new List<int>();
            var compFaces = new List<List<int>>();
            var compMinVert = new List<int>();
            var compVerts = new List<List<int>>();
            var vertComp = new int[verts.Count];
            for (int i = 0; i < verts.Count; ++i)
                vertComp[i] = -1;
            var q = new Queue<int>();

            for (int fid = 0; fid < numFaces; ++fid) {
                if (faceComp[fid] >= 0)
                    continue;
                int cid = compOuterFace.Count;
                var cfaces = new List<int>();
                var cverts = new List<int>();
                int minV = -1;

                faceComp[fid] = cid;
                q.Enqueue(fid);
                while (q.Count > 0) {
                    if (CheckCancelTick(1023))
                        return ResolveOutcome.Cancelled;
                    int f = q.Dequeue();
                    cfaces.Add(f);
                    List<int> fhe = faceHalfEdges[f];
                    for (int k = 0; k < fhe.Count; ++k) {
                        int h = fhe[k];
                        int fv = hes[h].From;
                        if (vertComp[fv] < 0) {
                            vertComp[fv] = cid;
                            cverts.Add(fv);
                            if (minV < 0 || CompareArrVertLex(verts[fv], verts[minV]) < 0)
                                minV = fv;
                        }
                        int nf = hes[hes[h].Twin].Face;
                        if (faceComp[nf] < 0) {
                            faceComp[nf] = cid;
                            q.Enqueue(nf);
                        }
                    }
                }

                // At lex-min vertex minV, every outgoing edge goes right (dx > 0) or straight up (dx == 0, dy > 0).
                // The outgoing edge with largest angle in (-90 deg, +90 deg] has the unbounded outer face on its LEFT.
                int mStart = outOffset[minV];
                int mEnd = outOffset[minV + 1];
                int outerEdge = outData[mEnd - 1];
                for (int k = mEnd - 1; k >= mStart; --k) {
                    ArrVert toV = verts[hes[outData[k]].To];
                    int cy = CompareArrVertY(toV, verts[minV]);
                    if (cy > 0 || (cy == 0 && CompareArrVertX(toV, verts[minV]) > 0)) {
                        outerEdge = outData[k];
                        break;
                    }
                }
                int outerF = hes[outerEdge].Face;

                compOuterFace.Add(outerF);
                compFaces.Add(cfaces);
                compMinVert.Add(minV);
                compVerts.Add(cverts);

                // BFS exact local winding from outerF (localW = 0).
                wVisited[outerF] = true;
                localW[outerF] = 0;
                q.Enqueue(outerF);
                while (q.Count > 0) {
                    if (CheckCancelTick(1023))
                        return ResolveOutcome.Cancelled;
                    int f = q.Dequeue();
                    List<int> fhe = faceHalfEdges[f];
                    for (int k = 0; k < fhe.Count; ++k) {
                        int h = fhe[k];
                        int nf = hes[hes[h].Twin].Face;
                        if (!wVisited[nf]) {
                            wVisited[nf] = true;
                            localW[nf] = localW[f] - hes[h].SignedMult;
                            q.Enqueue(nf);
                        }
                    }
                }
            }

            // 7. Disconnected component nesting via exact -x ray-shooting from each component's lex-min vertex.
            //    Sorting components by ascending exact lex-min vertex gives a guaranteed topological order!
            int numComps = compOuterFace.Count;
            var globalW = new int[numFaces];
            var compEnclosingFace = new int[numComps];
            for (int c = 0; c < numComps; ++c)
                compEnclosingFace[c] = -1;

            if (numComps == 1) {
                Array.Copy(localW, globalW, numFaces);
            } else {
                var compOrder = new int[numComps];
                for (int c = 0; c < numComps; ++c)
                    compOrder[c] = c;
                Array.Sort(compOrder, (a, b) => CompareArrVertLex(verts[compMinVert[a]], verts[compMinVert[b]]));

                // Precompute component double Y-bounds (padded generously for fast skip before exact check).
                var compMinY = new double[numComps];
                var compMaxY = new double[numComps];
                var compMinX = new double[numComps];
                var compEdges = new List<int>[numComps]; // one representative half-edge per undirected edge (even index h0)
                for (int c = 0; c < numComps; ++c) {
                    compMinY[c] = double.PositiveInfinity;
                    compMaxY[c] = double.NegativeInfinity;
                    compMinX[c] = double.PositiveInfinity;
                    compEdges[c] = new List<int>();
                }
                for (int h = 0; h < hes.Count; h += 2) {
                    int c = vertComp[hes[h].From];
                    compEdges[c].Add(h);
                    ArrVert va = verts[hes[h].From];
                    ArrVert vb = verts[hes[h].To];
                    double loY = va.Y < vb.Y ? va.Y : vb.Y;
                    double hiY = va.Y > vb.Y ? va.Y : vb.Y;
                    double loX = va.X < vb.X ? va.X : vb.X;
                    if (loY < compMinY[c]) compMinY[c] = loY;
                    if (hiY > compMaxY[c]) compMaxY[c] = hiY;
                    if (loX < compMinX[c]) compMinX[c] = loX;
                }

                for (int oi = 0; oi < numComps; ++oi) {
                    if ((oi & 31) == 0 && (cancelledFlag.Value || IsCancelled(cancelLock))) {
                        cancelledFlag.Value = true;
                        return ResolveOutcome.Cancelled;
                    }
                    int c = compOrder[oi];
                    ArrVert probe = verts[compMinVert[c]];
                    int enclosingFace = -1;
                    bool hasBestX = false;
                    ExactRat bestX = ExactRat.Zero;
                    double bestXApprox = double.NegativeInfinity;

                    // Only components appearing earlier in ascending lex-min order can lie to the left of probe!
                    for (int oj = 0; oj < oi; ++oj) {
                        int oc = compOrder[oj];
                        if (probe.Y < compMinY[oc] - 1e-12 || probe.Y > compMaxY[oc] + 1e-12)
                            continue;
                        if (compMinX[oc] > probe.X + 1e-12)
                            continue;

                        // Check edge interior crossings of horizontal line y = probe.Y strictly left of probe.X.
                        List<int> oEdges = compEdges[oc];
                        for (int k = 0; k < oEdges.Count; ++k) {
                            if (CheckCancelTick(1023))
                                return ResolveOutcome.Cancelled;
                            int h = oEdges[k];
                            ArrVert va = verts[hes[h].From];
                            ArrVert vb = verts[hes[h].To];
                            double eMinY = va.Y < vb.Y ? va.Y : vb.Y;
                            double eMaxY = va.Y > vb.Y ? va.Y : vb.Y;
                            if (probe.Y < eMinY - 1e-12 || probe.Y > eMaxY + 1e-12)
                                continue;
                            double eMaxX = va.X > vb.X ? va.X : vb.X;
                            if (hasBestX && eMaxX < bestXApprox - 1e-12)
                                continue;

                            int ca = CompareArrVertY(va, probe);
                            int cb = CompareArrVertY(vb, probe);
                            if ((ca < 0 && cb > 0) || (ca > 0 && cb < 0)) {
                                // Strict crossing of y = probe.Y. Check strictly left of probe via exact Orient2d.
                                int ori = ArrOrient2d(va, vb, probe);
                                bool isLeft = ca < 0 ? (ori < 0) : (ori > 0);
                                if (!isLeft)
                                    continue;

                                ExactRat xHit = ComputeHorizontalCrossingX(va, vb, probe);
                                if (!hasBestX || xHit > bestX) {
                                    hasBestX = true;
                                    bestX = xHit;
                                    bestXApprox = xHit.ToDouble(0);
                                    // If edge goes UP (ca < 0 < cb), +x is to its RIGHT -> twin.Face.
                                    // If edge goes DOWN (ca > 0 > cb), +x is to its LEFT -> he.Face.
                                    enclosingFace = ca < 0 ? hes[hes[h].Twin].Face : hes[h].Face;
                                }
                            }
                        }

                        // Check vertices of oc with exact v.Y == probe.Y and v.X < probe.X.
                        List<int> oVerts = compVerts[oc];
                        for (int k = 0; k < oVerts.Count; ++k) {
                            int ov = oVerts[k];
                            ArrVert vPt = verts[ov];
                            if (Math.Abs(vPt.Y - probe.Y) > 1e-12)
                                continue;
                            if (hasBestX && vPt.X < bestXApprox - 1e-12)
                                continue;
                            if (CompareArrVertY(vPt, probe) != 0 || CompareArrVertX(vPt, probe) >= 0)
                                continue;

                            ExactRat xHit = vPt.GetExactX();
                            if (!hasBestX || xHit > bestX) {
                                // If an outgoing edge leaves ov straight along +x, its far endpoint has larger X < probe.X
                                // and will strictly win over ov; otherwise the last CCW edge around ov has +x on its LEFT.
                                int hitFace = hes[outData[outOffset[ov + 1] - 1]].Face;
                                hasBestX = true;
                                bestX = xHit;
                                bestXApprox = vPt.X;
                                enclosingFace = hitFace;
                            }
                        }
                    }

                    compEnclosingFace[c] = enclosingFace;
                    int baseW = enclosingFace >= 0 ? globalW[enclosingFace] : 0;
                    List<int> cfaces = compFaces[c];
                    for (int k = 0; k < cfaces.Count; ++k) {
                        int f = cfaces[k];
                        globalW[f] = localW[f] + baseW;
                    }
                }
            }

            // Warn whenever any face in the exact planar arrangement has negative winding, because that region is dropped.
            for (int f = 0; f < numFaces; ++f) {
                if (globalW[f] < 0) {
                    hasNegativeWinding = true;
                    break;
                }
            }

            // 8. Mark kept boundary half-edges (w > 0 on left, w <= 0 on right) and group w > 0 faces into
            //    connected solid regions via Union-Find (so each outer CCW boundary pairs directly with its CW holes).
            var faceParent = new int[numFaces];
            for (int f = 0; f < numFaces; ++f)
                faceParent[f] = f;

            int FindFace(int x)
            {
                while (faceParent[x] != x) {
                    faceParent[x] = faceParent[faceParent[x]];
                    x = faceParent[x];
                }
                return x;
            }
            void UnionFace(int a, int b)
            {
                int ra = FindFace(a), rb = FindFace(b);
                if (ra != rb)
                    faceParent[rb] = ra;
            }

            bool anyKept = false;
            for (int i = 0; i < hes.Count; ++i) {
                if (CheckCancelTick(1023))
                    return ResolveOutcome.Cancelled;
                ArrHalfEdge he = hes[i];
                int fL = he.Face;
                int fR = hes[he.Twin].Face;
                bool leftIn = globalW[fL] > 0;
                bool rightIn = globalW[fR] > 0;
                if (leftIn && !rightIn) {
                    he.Keep = true;
                    hes[i] = he;
                    anyKept = true;
                } else if (leftIn && rightIn && i < he.Twin) {
                    UnionFace(fL, fR);
                }
            }
            if (!anyKept)
                return ResolveOutcome.Ok;

            // Connect floating holes to their enclosing w > 0 face so holes belong to their host solid region.
            for (int c = 0; c < numComps; ++c) {
                int enc = compEnclosingFace[c];
                if (enc >= 0 && globalW[enc] > 0)
                    UnionFace(compOuterFace[c], enc);
            }

            // 9. Extract strictly simple exact boundary loops (tightest solid-on-left turn + Eulerian simple-cycle split).
            var usedHe = new bool[hes.Count];
            var rawCycles = new List<(int SolidRoot, List<int> VertIds)>();
            var stackVerts = new List<int>();
            var stackPos = new Dictionary<int, int>();

            for (int i = 0; i < hes.Count; ++i) {
                if (!hes[i].Keep || usedHe[i])
                    continue;
                int solidRoot = FindFace(hes[i].Face);
                stackVerts.Clear();
                stackPos.Clear();

                int cur = i;
                while (true) {
                    if (CheckCancelTick(1023))
                        return ResolveOutcome.Cancelled;
                    usedHe[cur] = true;
                    ArrHalfEdge he = hes[cur];
                    int vFrom = he.From;
                    if (stackPos.TryGetValue(vFrom, out int prevPos)) {
                        // Pinch vertex encountered: pop simple sub-cycle [prevPos .. end) cleanly.
                        var sub = new List<int>(stackVerts.Count - prevPos);
                        for (int k = prevPos; k < stackVerts.Count; ++k) {
                            sub.Add(stackVerts[k]);
                            if (k > prevPos)
                                stackPos.Remove(stackVerts[k]);
                        }
                        stackVerts.RemoveRange(prevPos + 1, stackVerts.Count - (prevPos + 1));
                        if (sub.Count >= 3)
                            rawCycles.Add((solidRoot, sub));
                    } else {
                        stackPos[vFrom] = stackVerts.Count;
                        stackVerts.Add(vFrom);
                    }

                    // Walk CW from twin(he) around he.To to pick the tightest solid-on-left turn.
                    int start = outOffset[he.To];
                    int deg = outOffset[he.To + 1] - start;
                    int idx = outPos[he.Twin];
                    int nextHe = -1;
                    for (int step = 1; step <= deg; ++step) {
                        int cand = outData[start + ((idx - step + deg) % deg)];
                        if (hes[cand].Keep && !usedHe[cand]) {
                            nextHe = cand;
                            break;
                        }
                        if (cand == i) {
                            nextHe = i;
                            break;
                        }
                    }
                    if (nextHe < 0 || nextHe == i) {
                        if (stackVerts.Count >= 3)
                            rawCycles.Add((solidRoot, new List<int>(stackVerts)));
                        break;
                    }
                    cur = nextHe;
                }
            }

            // Count vertex usage across kept cycles so redundant collinear rational intersection vertices
            // not shared by another cycle can be dropped before single rounding.
            var vertCycleUse = new int[verts.Count];
            for (int ci = 0; ci < rawCycles.Count; ++ci) {
                List<int> vids = rawCycles[ci].VertIds;
                for (int k = 0; k < vids.Count; ++k)
                    vertCycleUse[vids[k]]++;
            }

            // 10. Classify each simple cycle (CCW outer vs CW hole via exact Orient2d at lex-min vertex),
            //     round ONCE directly to world double via ExactPoint3.ToDouble, and group into GeneralPolygon2d.
            var solidGroups = new Dictionary<int, (List<ResolvedRing> Outers, List<ResolvedRing> Holes)>();

            for (int ci = 0; ci < rawCycles.Count; ++ci) {
                if (CheckCancelTick(1023))
                    return ResolveOutcome.Cancelled;
                int solidRoot = rawCycles[ci].SolidRoot;
                List<int> vids = rawCycles[ci].VertIds;
                int n = vids.Count;
                if (n < 3)
                    continue;

                // Classify CCW vs CW strictly in exact arithmetic at the cycle's lex-min vertex.
                int minIdx = 0;
                for (int k = 1; k < n; ++k) {
                    if (CompareArrVertLex(verts[vids[k]], verts[vids[minIdx]]) < 0)
                        minIdx = k;
                }
                int exactTurn = ArrOrient2d(
                    verts[vids[(minIdx - 1 + n) % n]],
                    verts[vids[minIdx]],
                    verts[vids[(minIdx + 1) % n]]);
                if (exactTurn == 0)
                    continue;
                bool isOuterCCW = exactTurn > 0;

                // Drop redundant degree-2 collinear rational vertices not shared with any other cycle.
                var simplified = new List<int>(n);
                for (int k = 0; k < n; ++k) {
                    if (CheckCancelTick(1023))
                        return ResolveOutcome.Cancelled;
                    int vCur = vids[k];
                    if (verts[vCur].IsRational && vertCycleUse[vCur] == 1) {
                        int vPrev = vids[(k - 1 + n) % n];
                        int vNext = vids[(k + 1) % n];
                        if (ArrOrient2d(verts[vPrev], verts[vCur], verts[vNext]) == 0)
                            continue;
                    }
                    simplified.Add(vCur);
                }
                if (simplified.Count < 3)
                    continue;

                // Round ONCE to final world double (and scaled double for area/sorting).
                var worldPts = new List<Vector2d>(simplified.Count);
                var scaledPts = new List<Vector2d>(simplified.Count);
                for (int k = 0; k < simplified.Count; ++k) {
                    ArrVert av = verts[simplified[k]];
                    Vector2d ps = new Vector2d(av.X, av.Y);
                    Vector2d pw = av.IsRational
                        ? ToWorld2dExact(av.RX, av.RY, exp, originU, originV)
                        : ToWorld2d(ps, exp, originU, originV);
                    if (worldPts.Count == 0 || worldPts[worldPts.Count - 1] != pw) {
                        worldPts.Add(pw);
                        scaledPts.Add(ps);
                    }
                }
                while (worldPts.Count > 1 && worldPts[worldPts.Count - 1] == worldPts[0]) {
                    worldPts.RemoveAt(worldPts.Count - 1);
                    scaledPts.RemoveAt(scaledPts.Count - 1);
                }
                if (worldPts.Count < 3)
                    continue;

                double areaS = ShiftedSignedArea(scaledPts);
                if (areaS == 0.0 || !MathUtil.IsFinite(areaS))
                    continue;

                // Ensure polygon winding matches exact classification (guards against near-zero collapse).
                if (isOuterCCW && areaS < 0.0)
                    continue;
                if (!isOuterCCW && areaS > 0.0)
                    continue;

                Vector2d lexMinS = scaledPts[0];
                for (int k = 1; k < scaledPts.Count; ++k) {
                    Vector2d p = scaledPts[k];
                    if (p.x < lexMinS.x || (p.x == lexMinS.x && p.y < lexMinS.y))
                        lexMinS = p;
                }

                var rr = new ResolvedRing {
                    WorldPoly = new Polygon2d(worldPts),
                    ScaledPoly = new Polygon2d(scaledPts),
                    AbsAreaS = Math.Abs(areaS),
                    LexMinS = lexMinS
                };

                if (!solidGroups.TryGetValue(solidRoot, out var group)) {
                    group = (new List<ResolvedRing>(1), new List<ResolvedRing>());
                    solidGroups[solidRoot] = group;
                }
                if (isOuterCCW)
                    group.Outers.Add(rr);
                else
                    group.Holes.Add(rr);
            }

            // Assemble deterministic sorted GeneralPolygon2d entries.
            var assembled = new List<(ResolvedRing Outer, List<ResolvedRing> Holes)>(solidGroups.Count);
            foreach (var group in solidGroups.Values) {
                if (group.Outers.Count == 0)
                    continue;
                group.Outers.Sort(CompareResolvedRing);
                group.Holes.Sort(CompareResolvedRing);
                if (group.Outers.Count == 1) {
                    assembled.Add((group.Outers[0], group.Holes));
                } else {
                    // Defensive: if multiple outer rings landed in one group, assign each hole to its enclosing outer.
                    var perOuter = new List<ResolvedRing>[group.Outers.Count];
                    for (int oi = 0; oi < group.Outers.Count; ++oi)
                        perOuter[oi] = new List<ResolvedRing>();
                    for (int hi = 0; hi < group.Holes.Count; ++hi) {
                        for (int oi = group.Outers.Count - 1; oi >= 0; --oi) {
                            if (IsRingInsideRing(group.Outers[oi].ScaledPoly, group.Holes[hi].ScaledPoly)) {
                                perOuter[oi].Add(group.Holes[hi]);
                                break;
                            }
                        }
                    }
                    for (int oi = 0; oi < group.Outers.Count; ++oi)
                        assembled.Add((group.Outers[oi], perOuter[oi]));
                }
            }

            assembled.Sort((a, b) => CompareResolvedRing(a.Outer, b.Outer));
            for (int i = 0; i < assembled.Count; ++i) {
                var gp = new GeneralPolygon2d(assembled[i].Outer.WorldPoly);
                netAreaS += assembled[i].Outer.AbsAreaS;
                List<ResolvedRing> holes = assembled[i].Holes;
                for (int h = 0; h < holes.Count; ++h) {
                    gp.AddHole(holes[h].WorldPoly, bCheckContainment: false, bCheckOrientation: false);
                    netAreaS -= holes[h].AbsAreaS;
                }
                outPolys.Add(gp);
            }

            // 11. Post-rounding exact crossing check on emitted world rings (Requirement 4).
            if (outPolys.Count > 0) {
                if (!CheckPostRoundingCrossings(outPolys, exp, cancelLock, cancelledFlag, out hasPostRoundingCrossing))
                    return ResolveOutcome.Cancelled;
            }

            return ResolveOutcome.Ok;
        }

        private struct ResolvedRing
        {
            public Polygon2d WorldPoly;
            public Polygon2d ScaledPoly;
            public double AbsAreaS;
            public Vector2d LexMinS;
        }

        private static int CompareResolvedRing(ResolvedRing a, ResolvedRing b)
        {
            int c = b.AbsAreaS.CompareTo(a.AbsAreaS);
            if (c != 0) return c;
            c = a.LexMinS.x.CompareTo(b.LexMinS.x);
            if (c != 0) return c;
            return a.LexMinS.y.CompareTo(b.LexMinS.y);
        }

        private static Vector2d ToWorld2dExact(ExactRat rx, ExactRat ry, int exp, double originU, double originV)
        {
            double u;
            if (originU == 0.0) {
                u = ExactPoint3.ToDouble(rx.Num, rx.Den, exp);
            } else {
                ExactRat ou = ExactRat.FromDouble(originU);
                BigInteger num = ou.Num * rx.Den + rx.Num * ou.Den;
                BigInteger den = ou.Den * rx.Den;
                u = ExactPoint3.ToDouble(num, den, exp);
            }

            double v;
            if (originV == 0.0) {
                v = ExactPoint3.ToDouble(ry.Num, ry.Den, exp);
            } else {
                ExactRat ov = ExactRat.FromDouble(originV);
                BigInteger num = ov.Num * ry.Den + ry.Num * ov.Den;
                BigInteger den = ov.Den * ry.Den;
                v = ExactPoint3.ToDouble(num, den, exp);
            }
            return new Vector2d(u, v);
        }

        private static void ComputeExactSplits(
            Vector2d a1, Vector2d b1,
            Vector2d a2, Vector2d b2,
            int segI, int segJ,
            Action<int, ExactRat> addSplit,
            ref int totalSplits)
        {
            // Decompose x and y independently to a common integer scale per axis (no scale factor leaks into t, u).
            ExactPoint3.Decompose(a1.x, out BigInteger ma1x, out int ea1x);
            ExactPoint3.Decompose(b1.x, out BigInteger mb1x, out int eb1x);
            ExactPoint3.Decompose(a2.x, out BigInteger ma2x, out int ea2x);
            ExactPoint3.Decompose(b2.x, out BigInteger mb2x, out int eb2x);
            int minEx = MinNonZeroExp(ma1x, ea1x, mb1x, eb1x, ma2x, ea2x, mb2x, eb2x);

            BigInteger ax1 = ShiftMant(ma1x, ea1x, minEx);
            BigInteger bx1 = ShiftMant(mb1x, eb1x, minEx);
            BigInteger ax2 = ShiftMant(ma2x, ea2x, minEx);
            BigInteger bx2 = ShiftMant(mb2x, eb2x, minEx);

            ExactPoint3.Decompose(a1.y, out BigInteger ma1y, out int ea1y);
            ExactPoint3.Decompose(b1.y, out BigInteger mb1y, out int eb1y);
            ExactPoint3.Decompose(a2.y, out BigInteger ma2y, out int ea2y);
            ExactPoint3.Decompose(b2.y, out BigInteger mb2y, out int eb2y);
            int minEy = MinNonZeroExp(ma1y, ea1y, mb1y, eb1y, ma2y, ea2y, mb2y, eb2y);

            BigInteger ay1 = ShiftMant(ma1y, ea1y, minEy);
            BigInteger by1 = ShiftMant(mb1y, eb1y, minEy);
            BigInteger ay2 = ShiftMant(ma2y, ea2y, minEy);
            BigInteger by2 = ShiftMant(mb2y, eb2y, minEy);

            BigInteger d1x = bx1 - ax1, d1y = by1 - ay1;
            BigInteger d2x = bx2 - ax2, d2y = by2 - ay2;
            BigInteger den = d1x * d2y - d1y * d2x;

            if (!den.IsZero) {
                BigInteger qx = ax2 - ax1, qy = ay2 - ay1;
                BigInteger numT = qx * d2y - qy * d2x;
                BigInteger numU = qx * d1y - qy * d1x;
                if (den.Sign < 0) {
                    den = -den;
                    numT = -numT;
                    numU = -numU;
                }
                if (numT.Sign >= 0 && numT <= den && numU.Sign >= 0 && numU <= den) {
                    if (numT.Sign > 0 && numT < den) {
                        addSplit(segI, ExactRat.Create(numT, den));
                        totalSplits++;
                    }
                    if (numU.Sign > 0 && numU < den) {
                        addSplit(segJ, ExactRat.Create(numU, den));
                        totalSplits++;
                    }
                }
            } else {
                // Collinear segments: project endpoints onto each other's open interior.
                if (!d1x.IsZero) {
                    AddCollinearSplit(segI, ax2 - ax1, d1x, addSplit, ref totalSplits);
                    AddCollinearSplit(segI, bx2 - ax1, d1x, addSplit, ref totalSplits);
                } else if (!d1y.IsZero) {
                    AddCollinearSplit(segI, ay2 - ay1, d1y, addSplit, ref totalSplits);
                    AddCollinearSplit(segI, by2 - ay1, d1y, addSplit, ref totalSplits);
                }

                if (!d2x.IsZero) {
                    AddCollinearSplit(segJ, ax1 - ax2, d2x, addSplit, ref totalSplits);
                    AddCollinearSplit(segJ, bx1 - ax2, d2x, addSplit, ref totalSplits);
                } else if (!d2y.IsZero) {
                    AddCollinearSplit(segJ, ay1 - ay2, d2y, addSplit, ref totalSplits);
                    AddCollinearSplit(segJ, by1 - ay2, d2y, addSplit, ref totalSplits);
                }
            }
        }

        private static void AddCollinearSplit(int segIdx, BigInteger num, BigInteger den, Action<int, ExactRat> addSplit, ref int totalSplits)
        {
            if (den.Sign < 0) {
                num = -num;
                den = -den;
            }
            if (num.Sign > 0 && num < den) {
                addSplit(segIdx, ExactRat.Create(num, den));
                totalSplits++;
            }
        }

        private static int MinNonZeroExp(
            BigInteger m0, int e0, BigInteger m1, int e1,
            BigInteger m2, int e2, BigInteger m3, int e3)
        {
            int minE = int.MaxValue;
            if (!m0.IsZero && e0 < minE) minE = e0;
            if (!m1.IsZero && e1 < minE) minE = e1;
            if (!m2.IsZero && e2 < minE) minE = e2;
            if (!m3.IsZero && e3 < minE) minE = e3;
            return minE == int.MaxValue ? 0 : minE;
        }

        private static BigInteger ShiftMant(BigInteger m, int e, int minE)
        {
            if (m.IsZero)
                return BigInteger.Zero;
            int shift = e - minE;
            return shift > 0 ? (m << shift) : m;
        }

        private static long CountEstimatedAtomicEdges(int segCount, List<ExactRat>?[] splits)
        {
            long est = segCount;
            for (int i = 0; i < segCount; ++i) {
                if (splits[i] != null)
                    est += splits[i]!.Count;
            }
            return est;
        }

        private static ExactRat ComputeHorizontalCrossingX(in ArrVert a, in ArrVert b, in ArrVert probe)
        {
            // x = a.X + ((probe.Y - a.Y) / (b.Y - a.Y)) * (b.X - a.X), exact.
            ExactRat ax = a.GetExactX(), ay = a.GetExactY();
            ExactRat bx = b.GetExactX(), by = b.GetExactY();
            ExactRat py = probe.GetExactY();

            BigInteger tNumN = py.Num * ay.Den - ay.Num * py.Den;
            BigInteger tNumD = py.Den * ay.Den;
            BigInteger tDenN = by.Num * ay.Den - ay.Num * by.Den;
            BigInteger tDenD = by.Den * ay.Den;
            // t = (tNumN * tDenD) / (tNumD * tDenN)
            BigInteger tN = tNumN * tDenD;
            BigInteger tD = tNumD * tDenN;

            BigInteger dxN = bx.Num * ax.Den - ax.Num * bx.Den;
            BigInteger dxD = bx.Den * ax.Den;

            // x = ax + (tN * dxN) / (tD * dxD)
            BigInteger resN = ax.Num * (tD * dxD) + (tN * dxN) * ax.Den;
            BigInteger resD = ax.Den * tD * dxD;
            return ExactRat.Create(resN, resD);
        }

        // ---- Post-Rounding Exact Crossing Check (Requirement 4) ----

        private struct PostEdge2d
        {
            public int RingId;
            public int EdgeIdx;
            public int Va;
            public int Vb;
            public Vector2d A;
            public Vector2d B;
            public double MinX;
            public double MaxX;
            public double MinY;
            public double MaxY;
        }

        private bool CheckPostRoundingCrossings(
            List<GeneralPolygon2d> polys,
            int exp,
            object? cancelLock,
            volatileBool cancelledFlag,
            out bool hasCrossing)
        {
            hasCrossing = false;
            var allRings = new List<Polygon2d>(polys.Count * 2);
            int totalVerts = 0;
            for (int i = 0; i < polys.Count; ++i) {
                allRings.Add(polys[i].Outer);
                totalVerts += polys[i].Outer.VertexCount;
                for (int h = 0; h < polys[i].Holes.Count; ++h) {
                    allRings.Add(polys[i].Holes[h]);
                    totalVerts += polys[i].Holes[h].VertexCount;
                }
            }
            if (totalVerts < 2)
                return true;

            var ringWorldTols = new double[allRings.Count];
            double scaledEpsTol = ScaleByPow2(16.0 * MathUtil.Epsilon, exp);
            for (int r = 0; r < allRings.Count; ++r) {
                AxisAlignedBox2d wb = allRings[r].GetBounds();
                ringWorldTols[r] = RingTolerance * Math.Max(wb.Width, wb.Height) + scaledEpsTol;
            }

            var ptToVid = new Dictionary<DoublePtKey, int>(totalVerts);
            var uniquePts = new List<Vector2d>(totalVerts);
            var edges = new PostEdge2d[totalVerts];
            int m = 0;

            for (int r = 0; r < allRings.Count; ++r) {
                Polygon2d poly = allRings[r];
                int n = poly.VertexCount;
                var seenInRing = new HashSet<int>();
                for (int i = 0; i < n; ++i) {
                    Vector2d a = poly[i];
                    Vector2d b = poly[(i + 1) % n];
                    if (a == b) {
                        hasCrossing = true;
                        return true;
                    }
                    int va = GetOrAddPostVid(a, ptToVid, uniquePts);
                    int vb = GetOrAddPostVid(b, ptToVid, uniquePts);
                    if (!seenInRing.Add(va)) {
                        // Rounding collapsed two distinct vertices of the same simple ring onto one point.
                        hasCrossing = true;
                        return true;
                    }
                    edges[m++] = new PostEdge2d {
                        RingId = r,
                        EdgeIdx = i,
                        Va = va,
                        Vb = vb,
                        A = a,
                        B = b,
                        MinX = a.x < b.x ? a.x : b.x,
                        MaxX = a.x > b.x ? a.x : b.x,
                        MinY = a.y < b.y ? a.y : b.y,
                        MaxY = a.y > b.y ? a.y : b.y
                    };
                }
            }

            if (m < 2)
                return true;

            // 1. Check shared vertices: fast zero-allocation check for degree-2 vertices;
            //    full angular sort + chord-diagram planarity only at degree >= 3 pinch vertices.
            int numPts = uniquePts.Count;
            var vEdge0 = new int[numPts];
            var vEdge1 = new int[numPts];
            for (int v = 0; v < numPts; ++v) {
                vEdge0[v] = -1;
                vEdge1[v] = -1;
            }
            Dictionary<int, List<int>>? highDeg = null;

            void AddIncident(int v, int eIdx)
            {
                if (vEdge0[v] < 0) {
                    vEdge0[v] = eIdx;
                } else if (vEdge1[v] < 0) {
                    vEdge1[v] = eIdx;
                } else {
                    highDeg ??= new Dictionary<int, List<int>>();
                    if (!highDeg.TryGetValue(v, out List<int>? list)) {
                        list = new List<int>(4) { vEdge0[v], vEdge1[v] };
                        highDeg[v] = list;
                    }
                    list.Add(eIdx);
                }
            }

            for (int i = 0; i < m; ++i) {
                AddIncident(edges[i].Va, i);
                AddIncident(edges[i].Vb, i);
            }

            for (int v = 0; v < numPts; ++v) {
                if ((v & 1023) == 0 && (cancelledFlag.Value || IsCancelled(cancelLock))) {
                    cancelledFlag.Value = true;
                    return false;
                }
                int e0 = vEdge0[v];
                int e1 = vEdge1[v];
                if (e1 < 0)
                    continue;
                if (highDeg != null && highDeg.ContainsKey(v))
                    continue;
                Vector2d p = uniquePts[v];
                Vector2d a = uniquePts[edges[e0].Va == v ? edges[e0].Vb : edges[e0].Va];
                Vector2d b = uniquePts[edges[e1].Va == v ? edges[e1].Vb : edges[e1].Va];
                if (ExactPredicates.Orient2d(p, a, b) == 0) {
                    int sax = a.x > p.x ? 1 : (a.x < p.x ? -1 : 0);
                    int sbx = b.x > p.x ? 1 : (b.x < p.x ? -1 : 0);
                    int say = a.y > p.y ? 1 : (a.y < p.y ? -1 : 0);
                    int sby = b.y > p.y ? 1 : (b.y < p.y ? -1 : 0);
                    if (sax == sbx && say == sby) {
                        hasCrossing = true;
                        return true;
                    }
                }
            }

            if (highDeg != null) {
                int hdCount = 0;
                foreach (var kv in highDeg) {
                    if ((++hdCount & 255) == 0 && (cancelledFlag.Value || IsCancelled(cancelLock))) {
                        cancelledFlag.Value = true;
                        return false;
                    }
                    int v = kv.Key;
                    List<int> inc = kv.Value;
                    Vector2d p = uniquePts[v];
                    int OtherV(int eIdx) => edges[eIdx].Va == v ? edges[eIdx].Vb : edges[eIdx].Va;

                    inc.Sort((x, y) => {
                        int c = CompareDirAroundExact(p, uniquePts[OtherV(x)], uniquePts[OtherV(y)]);
                        return c != 0 ? c : x.CompareTo(y);
                    });

                    for (int k = 0; k < inc.Count; ++k) {
                        int e0 = inc[k];
                        int e1 = inc[(k + 1) % inc.Count];
                        if (CompareDirAroundExact(p, uniquePts[OtherV(e0)], uniquePts[OtherV(e1)]) == 0) {
                            hasCrossing = true;
                            return true;
                        }
                    }

                    // If multiple rings meet at pinch vertex v (degree >= 4), verify their cyclic edge pairs
                    // are properly parenthesized (non-crossing chord diagram): no two rings interleave A-B-A-B.
                    if (inc.Count >= 4) {
                        var stack = new List<int>(inc.Count);
                        var openRings = new HashSet<int>();
                        for (int k = 0; k < inc.Count; ++k) {
                            int rid = edges[inc[k]].RingId;
                            if (openRings.Add(rid)) {
                                stack.Add(rid);
                            } else {
                                if (stack.Count == 0 || stack[stack.Count - 1] != rid) {
                                    hasCrossing = true;
                                    return true;
                                }
                                stack.RemoveAt(stack.Count - 1);
                                openRings.Remove(rid);
                            }
                        }
                        if (stack.Count != 0) {
                            hasCrossing = true;
                            return true;
                        }
                    }
                }
            }

            // 2. X-sorted sweep over all edge pairs that do NOT share an endpoint: any closed intersection is a crossing,
            //    except distinct rings whose walls agree within the existing RingTolerance (touching bodies).
            var keys = new double[m];
            var order = new int[m];
            for (int i = 0; i < m; ++i) {
                keys[i] = edges[i].MinX;
                order[i] = i;
            }
            Array.Sort(keys, order);

            for (int oi = 0; oi < m; ++oi) {
                if ((oi & 255) == 0 && (cancelledFlag.Value || IsCancelled(cancelLock))) {
                    cancelledFlag.Value = true;
                    return false;
                }
                PostEdge2d ei = edges[order[oi]];
                for (int oj = oi + 1; oj < m; ++oj) {
                    if (keys[oj] > ei.MaxX)
                        break;
                    PostEdge2d ej = edges[order[oj]];
                    if (ej.MaxY < ei.MinY || ej.MinY > ei.MaxY)
                        continue;
                    if (ei.Va == ej.Va || ei.Va == ej.Vb || ei.Vb == ej.Va || ei.Vb == ej.Vb)
                        continue;
                    if (SegmentsMeetClosedExact(ei.A, ei.B, ej.A, ej.B)) {
                        if (ei.RingId != ej.RingId) {
                            double tol = Math.Max(ringWorldTols[ei.RingId], ringWorldTols[ej.RingId]);
                            if (IsWallAgreeingTouch(allRings[ei.RingId], ei.EdgeIdx, ei.A, ei.B,
                                                    allRings[ej.RingId], ej.EdgeIdx, ej.A, ej.B, tol))
                                continue;
                        }
                        hasCrossing = true;
                        return true;
                    }
                }
            }
            return true;
        }

        private static int GetOrAddPostVid(Vector2d p, Dictionary<DoublePtKey, int> map, List<Vector2d> pts)
        {
            var key = new DoublePtKey(p.x, p.y);
            if (!map.TryGetValue(key, out int id)) {
                id = pts.Count;
                map[key] = id;
                pts.Add(p);
            }
            return id;
        }

        private static int CompareDirAroundExact(Vector2d p, Vector2d a, Vector2d b)
        {
            int ha = (a.y > p.y || (a.y == p.y && a.x > p.x)) ? 0 : 1;
            int hb = (b.y > p.y || (b.y == p.y && b.x > p.x)) ? 0 : 1;
            if (ha != hb)
                return ha < hb ? -1 : 1;
            return -ExactPredicates.Orient2d(p, a, b);
        }
    }
}
