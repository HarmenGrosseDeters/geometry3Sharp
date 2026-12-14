using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using g3;

namespace RealData2DBenchmark
{
    public readonly struct ExactRat : IComparable<ExactRat>
    {
        public readonly BigInteger Num;
        public readonly BigInteger Den; // always > 0

        public ExactRat(BigInteger num, BigInteger den)
        {
            if (den.IsZero) throw new DivideByZeroException();
            if (den.Sign < 0)
            {
                num = -num;
                den = -den;
            }
            Num = num;
            Den = den;
        }

        public static ExactRat FromDouble(double v)
        {
            ExactMath.DecomposeDouble(v, out BigInteger m, out int e);
            if (m.IsZero) return new ExactRat(BigInteger.Zero, BigInteger.One);
            if (e >= 0) return new ExactRat(m << e, BigInteger.One);
            return new ExactRat(m, BigInteger.One << (-e));
        }

        public static ExactRat Midpoint(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den + b.Num * a.Den, 2 * a.Den * b.Den);

        public static ExactRat operator +(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);

        public static ExactRat operator -(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);

        public static ExactRat operator *(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Num, a.Den * b.Den);

        public static ExactRat operator /(ExactRat a, ExactRat b)
            => new ExactRat(a.Num * b.Den, a.Den * b.Num);

        public int CompareTo(ExactRat other)
            => (Num * other.Den).CompareTo(other.Num * Den);

        public static bool operator <(ExactRat a, ExactRat b) => a.CompareTo(b) < 0;
        public static bool operator >(ExactRat a, ExactRat b) => a.CompareTo(b) > 0;
        public static bool operator <=(ExactRat a, ExactRat b) => a.CompareTo(b) <= 0;
        public static bool operator >=(ExactRat a, ExactRat b) => a.CompareTo(b) >= 0;
        public static bool operator ==(ExactRat a, ExactRat b) => a.CompareTo(b) == 0;
        public static bool operator !=(ExactRat a, ExactRat b) => a.CompareTo(b) != 0;

        public override bool Equals(object obj) => obj is ExactRat r && this == r;
        public override int GetHashCode() => HashCode.Combine(Num.Sign);
    }

    public readonly struct DyadicVal : IEquatable<DyadicVal>, IComparable<DyadicVal>
    {
        public readonly BigInteger Mantissa; // odd, or 0
        public readonly int Exp;

        public static readonly DyadicVal Zero = new DyadicVal(BigInteger.Zero, 0);

        public DyadicVal(BigInteger mantissa, int exp)
        {
            if (mantissa.IsZero)
            {
                Mantissa = BigInteger.Zero;
                Exp = 0;
                return;
            }
            while (mantissa.IsEven)
            {
                mantissa >>= 1;
                exp++;
            }
            Mantissa = mantissa;
            Exp = exp;
        }

        public int Sign => Mantissa.Sign;
        public DyadicVal Abs() => Mantissa.Sign < 0 ? new DyadicVal(-Mantissa, Exp) : this;

        public static DyadicVal operator -(DyadicVal a) => new DyadicVal(-a.Mantissa, a.Exp);

        public static DyadicVal operator +(DyadicVal a, DyadicVal b)
        {
            if (a.Mantissa.IsZero) return b;
            if (b.Mantissa.IsZero) return a;
            int lo = Math.Min(a.Exp, b.Exp);
            BigInteger s = (a.Mantissa << (a.Exp - lo)) + (b.Mantissa << (b.Exp - lo));
            return new DyadicVal(s, lo);
        }

        public static DyadicVal operator -(DyadicVal a, DyadicVal b) => a + (-b);

        public int CompareTo(DyadicVal other) => (this - other).Sign;

        public bool Equals(DyadicVal other) => Mantissa == other.Mantissa && Exp == other.Exp;
        public override bool Equals(object obj) => obj is DyadicVal d && Equals(d);
        public override int GetHashCode() => HashCode.Combine(Mantissa, Exp);
    }

    public static class ExactMath
    {
        public static void DecomposeDouble(double v, out BigInteger mantissa, out int exp)
        {
            if (!double.IsFinite(v))
                throw new ArgumentException($"Non-finite coordinate {v}", nameof(v));
            if (v == 0.0)
            {
                mantissa = BigInteger.Zero;
                exp = 0;
                return;
            }
            ulong bits = BitConverter.DoubleToUInt64Bits(v);
            bool neg = (bits >> 63) != 0;
            int rawExp = (int)((bits >> 52) & 0x7FF);
            ulong sig = bits & 0x000F_FFFF_FFFF_FFFFUL;
            if (rawExp == 0)
            {
                exp = -1074;
            }
            else
            {
                sig |= 1UL << 52;
                exp = rawExp - 1023 - 52;
            }
            int tz = BitOperations.TrailingZeroCount(sig);
            sig >>= tz;
            exp += tz;
            mantissa = neg ? -new BigInteger(sig) : new BigInteger(sig);
        }

        public static double CanonicalZero(double v) => v == 0.0 ? 0.0 : v;

        public static Vector2d CanonicalPoint(Vector2d p)
            => new Vector2d(CanonicalZero(p.x), CanonicalZero(p.y));

        public static bool PointsEqual(Vector2d a, Vector2d b)
            => a.x == b.x && a.y == b.y; // handles -0.0 == +0.0 properly in IEEE-754

        public static int ExactCompareLex(Vector2d a, Vector2d b)
        {
            int cx = CanonicalZero(a.x).CompareTo(CanonicalZero(b.x));
            if (cx != 0) return cx;
            return CanonicalZero(a.y).CompareTo(CanonicalZero(b.y));
        }

        public static int ExactOrient(Vector2d a, Vector2d b, Vector2d c)
        {
            DecomposeDouble(a.x, out var axm, out int axe);
            DecomposeDouble(a.y, out var aym, out int aye);
            DecomposeDouble(b.x, out var bxm, out int bxe);
            DecomposeDouble(b.y, out var bym, out int bye);
            DecomposeDouble(c.x, out var cxm, out int cxe);
            DecomposeDouble(c.y, out var cym, out int cye);

            int minX = int.MaxValue;
            if (!axm.IsZero) minX = Math.Min(minX, axe);
            if (!bxm.IsZero) minX = Math.Min(minX, bxe);
            if (!cxm.IsZero) minX = Math.Min(minX, cxe);
            if (minX == int.MaxValue) return 0;

            int minY = int.MaxValue;
            if (!aym.IsZero) minY = Math.Min(minY, aye);
            if (!bym.IsZero) minY = Math.Min(minY, bye);
            if (!cym.IsZero) minY = Math.Min(minY, cye);
            if (minY == int.MaxValue) return 0;

            BigInteger ax = axm.IsZero ? BigInteger.Zero : axm << (axe - minX);
            BigInteger bx = bxm.IsZero ? BigInteger.Zero : bxm << (bxe - minX);
            BigInteger cx = cxm.IsZero ? BigInteger.Zero : cxm << (cxe - minX);
            BigInteger ay = aym.IsZero ? BigInteger.Zero : aym << (aye - minY);
            BigInteger by = bym.IsZero ? BigInteger.Zero : bym << (bye - minY);
            BigInteger cy = cym.IsZero ? BigInteger.Zero : cym << (cye - minY);

            BigInteger det = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            return det.Sign;
        }

        public static int ExactOrient(Vector2d a, Vector2d b, ExactRat px, ExactRat py)
        {
            // Sign of (bx - ax)*(py - ay) - (by - ay)*(px - ax)
            // Expand rational denominators: px = pxn / pxd, py = pyn / pyd
            var vals = new[] { a.x, a.y, b.x, b.y };
            var m = new BigInteger[4];
            var e = new int[4];
            int minX = int.MaxValue;
            int minY = int.MaxValue;
            for (int i = 0; i < 4; ++i)
            {
                DecomposeDouble(vals[i], out m[i], out e[i]);
                if (!m[i].IsZero)
                {
                    if ((i & 1) == 0) minX = Math.Min(minX, e[i]);
                    else minY = Math.Min(minY, e[i]);
                }
            }
            if (minX == int.MaxValue) minX = 0;
            if (minY == int.MaxValue) minY = 0;

            // Align binary part with px/py: note 2^minX and 2^minY scale X and Y independently.
            // Better: compute X in units of (2^minX / pxd) if minX <= 0? Just scale each axis by its own minExp!
            // If minX < 0, ax * 2^(-minX) is integer; wait: exact rational (pxn / pxd) is NOT shifted by minX unless we handle sign(minX).
            // Use ExactRat directly for X and Y relative to minX/minY: easiest zero-bug form:
            // Compare in global shift loX = min(minX, 0), loY = min(minY, 0):
            int sx = Math.Min(minX, 0);
            int sy = Math.Min(minY, 0);
            BigInteger Ax = m[0].IsZero ? BigInteger.Zero : m[0] << (e[0] - sx);
            BigInteger Bx = m[2].IsZero ? BigInteger.Zero : m[2] << (e[2] - sx);
            BigInteger Ay = m[1].IsZero ? BigInteger.Zero : m[1] << (e[1] - sy);
            BigInteger By = m[3].IsZero ? BigInteger.Zero : m[3] << (e[3] - sy);

            // Now P_x * 2^(-sx) = (px.Num << (-sx)) / px.Den
            BigInteger Dx = Bx - Ax;
            BigInteger Dy = By - Ay;
            BigInteger PxScaled = px.Num << (-sx);
            BigInteger PyScaled = py.Num << (-sy);

            BigInteger Cx = PxScaled - Ax * px.Den;
            BigInteger Cy = PyScaled - Ay * py.Den;
            // Denominator px.Den * py.Den > 0, so sign of det equals sign of Dx*Cy*px.Den - Dy*Cx*py.Den
            BigInteger det = Dx * Cy * px.Den - Dy * Cx * py.Den;
            return det.Sign;
        }

        public static int ExactInCircle(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double[] coords = { a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y };
            var m = new BigInteger[8];
            var e = new int[8];
            int lo = int.MaxValue;
            for (int i = 0; i < 8; ++i)
            {
                DecomposeDouble(coords[i], out m[i], out e[i]);
                if (!m[i].IsZero) lo = Math.Min(lo, e[i]);
            }
            if (lo == int.MaxValue) return 0;

            BigInteger U(int idx) => m[idx].IsZero ? BigInteger.Zero : m[idx] << (e[idx] - lo);
            BigInteger dx = U(6), dy = U(7);
            BigInteger adx = U(0) - dx, ady = U(1) - dy;
            BigInteger bdx = U(2) - dx, bdy = U(3) - dy;
            BigInteger cdx = U(4) - dx, cdy = U(5) - dy;

            BigInteger abdet = adx * bdy - bdx * ady;
            BigInteger bcdet = bdx * cdy - cdx * bdy;
            BigInteger cadet = cdx * ady - adx * cdy;

            BigInteger alift = adx * adx + ady * ady;
            BigInteger blift = bdx * bdx + bdy * bdy;
            BigInteger clift = cdx * cdx + cdy * cdy;

            BigInteger det = alift * bcdet + blift * cadet + clift * abdet;
            return det.Sign;
        }

        /// <summary>
        /// Checks whether point d is strictly inside the circumcircle of non-degenerate triangle (a, b, c),
        /// independent of triangle orientation. Enforces BOTH Orient and InCircle filter bounds before
        /// trusting floating-point sign (#2666 lesson).
        /// </summary>
        public static bool FilteredDelaunayViolation(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double adx = a.x - d.x, ady = a.y - d.y;
            double bdx = b.x - d.x, bdy = b.y - d.y;
            double cdx = c.x - d.x, cdy = c.y - d.y;

            double maxCoord = Math.Max(
                Math.Max(Math.Max(Math.Abs(adx), Math.Abs(ady)), Math.Max(Math.Abs(bdx), Math.Abs(bdy))),
                Math.Max(Math.Abs(cdx), Math.Abs(cdy)));

            if (maxCoord == 0.0) return false;

            if (double.IsFinite(maxCoord) && maxCoord >= 1e-70 && maxCoord <= 1e70)
            {
                double acx = a.x - c.x, acy = a.y - c.y;
                double bcx = b.x - c.x, bcy = b.y - c.y;
                double oLeft = acx * bcy;
                double oRight = acy * bcx;
                double o = oLeft - oRight;
                double oPerm = Math.Abs(oLeft) + Math.Abs(oRight);
                double oErr = 1e-12 * oPerm;

                double bdxcdy = bdx * cdy, cdxbdy = cdx * bdy;
                double cdxady = cdx * ady, adxcdy = adx * cdy;
                double adxbdy = adx * bdy, bdxady = bdx * ady;
                double alift = adx * adx + ady * ady;
                double blift = bdx * bdx + bdy * bdy;
                double clift = cdx * cdx + cdy * cdy;

                double ic = alift * (bdxcdy - cdxbdy)
                          + blift * (cdxady - adxcdy)
                          + clift * (adxbdy - bdxady);
                double icPerm = (Math.Abs(bdxcdy) + Math.Abs(cdxbdy)) * alift
                              + (Math.Abs(cdxady) + Math.Abs(adxcdy)) * blift
                              + (Math.Abs(adxbdy) + Math.Abs(bdxady)) * clift;
                double icScale = alift + blift + clift
                               + Math.Abs(bdxcdy) + Math.Abs(cdxbdy)
                               + Math.Abs(cdxady) + Math.Abs(adxcdy)
                               + Math.Abs(adxbdy) + Math.Abs(bdxady);
                double icErr = 1e-10 * icPerm + 1e-305 * icScale;

                if (double.IsFinite(oErr) && double.IsFinite(icErr) &&
                    oPerm >= 1e-290 && icPerm >= 1e-290 &&
                    Math.Abs(o) > oErr && Math.Abs(ic) > icErr)
                {
                    return (o > 0.0) ? (ic > 0.0) : (ic < 0.0);
                }
            }

            int exactO = ExactOrient(a, b, c);
            if (exactO == 0) return false;
            int exactIc = ExactInCircle(a, b, c, d);
            return exactO > 0 ? exactIc > 0 : exactIc < 0;
        }

        public static bool BBoxOverlaps(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double minAx = Math.Min(a.x, b.x), maxAx = Math.Max(a.x, b.x);
            double minAy = Math.Min(a.y, b.y), maxAy = Math.Max(a.y, b.y);
            double minCx = Math.Min(c.x, d.x), maxCx = Math.Max(c.x, d.x);
            double minCy = Math.Min(c.y, d.y), maxCy = Math.Max(c.y, d.y);
            return maxAx >= minCx && maxCx >= minAx && maxAy >= minCy && maxCy >= minAy;
        }

        public static bool PointInClosedBox(Vector2d p, Vector2d a, Vector2d b)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        public static bool ExactProperCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (!BBoxOverlaps(a, b, c, d)) return false;
            int o1 = ExactOrient(a, b, c);
            int o2 = ExactOrient(a, b, d);
            if (o1 * o2 >= 0) return false;
            int o3 = ExactOrient(c, d, a);
            int o4 = ExactOrient(c, d, b);
            return o3 * o4 < 0;
        }

        public static bool ExactVertexOnSegmentInterior(Vector2d p, Vector2d a, Vector2d b)
        {
            if (PointsEqual(p, a) || PointsEqual(p, b)) return false;
            if (!PointInClosedBox(p, a, b)) return false;
            return ExactOrient(a, b, p) == 0;
        }

        public static bool ExactCollinearOverlap(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            if (PointsEqual(a, b) || PointsEqual(c, d)) return false;
            if (!BBoxOverlaps(a, b, c, d)) return false;
            if (ExactOrient(a, b, c) != 0 || ExactOrient(a, b, d) != 0) return false;

            if (a.x != b.x)
            {
                double lo1 = Math.Min(a.x, b.x), hi1 = Math.Max(a.x, b.x);
                double lo2 = Math.Min(c.x, d.x), hi2 = Math.Max(c.x, d.x);
                return Math.Max(lo1, lo2) < Math.Min(hi1, hi2);
            }
            else
            {
                double lo1 = Math.Min(a.y, b.y), hi1 = Math.Max(a.y, b.y);
                double lo2 = Math.Min(c.y, d.y), hi2 = Math.Max(c.y, d.y);
                return Math.Max(lo1, lo2) < Math.Min(hi1, hi2);
            }
        }

        public static DyadicVal ExactTwiceArea(IReadOnlyList<Vector2d> ring)
        {
            int n = ring.Count;
            if (n < 3) return DyadicVal.Zero;

            var mx = new BigInteger[n];
            var ex = new int[n];
            var my = new BigInteger[n];
            var ey = new int[n];
            int minX = int.MaxValue;
            int minY = int.MaxValue;
            for (int i = 0; i < n; ++i)
            {
                DecomposeDouble(ring[i].x, out mx[i], out ex[i]);
                DecomposeDouble(ring[i].y, out my[i], out ey[i]);
                if (!mx[i].IsZero) minX = Math.Min(minX, ex[i]);
                if (!my[i].IsZero) minY = Math.Min(minY, ey[i]);
            }
            if (minX == int.MaxValue || minY == int.MaxValue) return DyadicVal.Zero;

            var xScaled = new BigInteger[n];
            var yScaled = new BigInteger[n];
            for (int i = 0; i < n; ++i)
            {
                xScaled[i] = mx[i].IsZero ? BigInteger.Zero : mx[i] << (ex[i] - minX);
                yScaled[i] = my[i].IsZero ? BigInteger.Zero : my[i] << (ey[i] - minY);
            }

            BigInteger sum = BigInteger.Zero;
            for (int i = 0; i < n; ++i)
            {
                int j = (i + 1) % n;
                sum += xScaled[i] * yScaled[j] - xScaled[j] * yScaled[i];
            }
            return new DyadicVal(sum, minX + minY);
        }

        public static DyadicVal ExactTriangleTwiceArea(Vector2d a, Vector2d b, Vector2d c)
        {
            DecomposeDouble(a.x, out var axm, out int axe);
            DecomposeDouble(a.y, out var aym, out int aye);
            DecomposeDouble(b.x, out var bxm, out int bxe);
            DecomposeDouble(b.y, out var bym, out int bye);
            DecomposeDouble(c.x, out var cxm, out int cxe);
            DecomposeDouble(c.y, out var cym, out int cye);

            int minX = int.MaxValue;
            if (!axm.IsZero) minX = Math.Min(minX, axe);
            if (!bxm.IsZero) minX = Math.Min(minX, bxe);
            if (!cxm.IsZero) minX = Math.Min(minX, cxe);
            if (minX == int.MaxValue) return DyadicVal.Zero;

            int minY = int.MaxValue;
            if (!aym.IsZero) minY = Math.Min(minY, aye);
            if (!bym.IsZero) minY = Math.Min(minY, bye);
            if (!cym.IsZero) minY = Math.Min(minY, cye);
            if (minY == int.MaxValue) return DyadicVal.Zero;

            BigInteger ax = axm.IsZero ? BigInteger.Zero : axm << (axe - minX);
            BigInteger bx = bxm.IsZero ? BigInteger.Zero : bxm << (bxe - minX);
            BigInteger cx = cxm.IsZero ? BigInteger.Zero : cxm << (cxe - minX);
            BigInteger ay = aym.IsZero ? BigInteger.Zero : aym << (aye - minY);
            BigInteger by = bym.IsZero ? BigInteger.Zero : bym << (bye - minY);
            BigInteger cy = cym.IsZero ? BigInteger.Zero : cym << (cye - minY);

            BigInteger det = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            return new DyadicVal(det, minX + minY);
        }

        /// <summary> Exact Dan Sunday winding number of rational point (px, py) with respect to ring. Assumes point is not on any edge. </summary>
        public static int ExactWinding(IReadOnlyList<Vector2d> ring, ExactRat px, ExactRat py)
        {
            int n = ring.Count;
            int wn = 0;
            // Fast Y-cmp helper via exact denominator shift
            int CmpY(double y)
            {
                DecomposeDouble(y, out var ym, out int ye);
                int s = Math.Min(ye, 0);
                BigInteger lhs = ym.IsZero ? BigInteger.Zero : (ym << (ye - s)) * py.Den;
                BigInteger rhs = py.Num << (-s);
                return lhs.CompareTo(rhs);
            }

            for (int i = 0; i < n; ++i)
            {
                Vector2d a = ring[i];
                Vector2d b = ring[(i + 1) % n];
                int ca = CmpY(a.y);
                int cb = CmpY(b.y);
                if (ca <= 0)
                {
                    if (cb > 0)
                    {
                        if (ExactOrient(a, b, px, py) > 0) wn++;
                    }
                }
                else
                {
                    if (cb <= 0)
                    {
                        if (ExactOrient(a, b, px, py) < 0) wn--;
                    }
                }
            }
            return wn;
        }

        public static bool RatInBox(ExactRat px, ExactRat py, AxisAlignedBox2d box)
        {
            bool InAxis(ExactRat r, double lo, double hi)
            {
                DecomposeDouble(lo, out var lm, out int le);
                DecomposeDouble(hi, out var hm, out int he);
                int s = Math.Min(Math.Min(le, he), 0);
                BigInteger rS = r.Num << (-s);
                BigInteger lS = (lm.IsZero ? BigInteger.Zero : lm << (le - s)) * r.Den;
                BigInteger hS = (hm.IsZero ? BigInteger.Zero : hm << (he - s)) * r.Den;
                return rS >= lS && rS <= hS;
            }
            return InAxis(px, box.Min.x, box.Max.x) && InAxis(py, box.Min.y, box.Max.y);
        }

        /// <summary>
        /// Finds an exact rational witness strictly inside the region bounded by targetRing and outside all excludeRings
        /// (with targetWinding = +1 for CCW or -1 for CW), guaranteed not to lie on any vertex Y coordinate of any ring in allRings.
        /// </summary>
        public static bool FindExactInteriorWitness(
            IReadOnlyList<Vector2d> targetRing,
            int targetWinding,
            IReadOnlyList<IReadOnlyList<Vector2d>> excludeRings,
            out ExactRat wx,
            out ExactRat wy)
        {
            wx = default;
            wy = default;
            var ysList = new List<double>(targetRing.Count + 16);
            for (int i = 0; i < targetRing.Count; ++i) ysList.Add(CanonicalZero(targetRing[i].y));
            if (excludeRings != null)
            {
                for (int r = 0; r < excludeRings.Count; ++r)
                    for (int i = 0; i < excludeRings[r].Count; ++i)
                        ysList.Add(CanonicalZero(excludeRings[r][i].y));
            }
            ysList.Sort();
            var uniqueY = new List<double>(ysList.Count);
            for (int i = 0; i < ysList.Count; ++i)
            {
                if (uniqueY.Count == 0 || ysList[i] > uniqueY[^1])
                    uniqueY.Add(ysList[i]);
            }
            if (uniqueY.Count < 2) return false;

            // Build candidate slab indices starting near middle of Y range, then outward.
            int slabCount = uniqueY.Count - 1;
            int midSlab = slabCount / 2;
            var slabOrder = new List<int>(slabCount);
            slabOrder.Add(midSlab);
            for (int d = 1; d < slabCount; ++d)
            {
                if (midSlab - d >= 0) slabOrder.Add(midSlab - d);
                if (midSlab + d < slabCount) slabOrder.Add(midSlab + d);
            }

            foreach (int si in slabOrder)
            {
                ExactRat yLo = ExactRat.FromDouble(uniqueY[si]);
                ExactRat yHi = ExactRat.FromDouble(uniqueY[si + 1]);
                ExactRat yMid = ExactRat.Midpoint(yLo, yHi);

                // Collect exact X crossings across targetRing and excludeRings.
                var xCross = new List<(ExactRat x, int deltaWinding)>();

                void AddRingCrossings(IReadOnlyList<Vector2d> ring, int signMult)
                {
                    int n = ring.Count;
                    for (int i = 0; i < n; ++i)
                    {
                        Vector2d a = ring[i];
                        Vector2d b = ring[(i + 1) % n];
                        double ayD = CanonicalZero(a.y);
                        double byD = CanonicalZero(b.y);
                        // Because uniqueY contains all vertices of targetRing and excludeRings,
                        // yMid is strictly between all vertex Y values!
                        bool up = ayD <= uniqueY[si] && byD >= uniqueY[si + 1];
                        bool down = ayD >= uniqueY[si + 1] && byD <= uniqueY[si];
                        if (!up && !down) continue;

                        ExactRat ax = ExactRat.FromDouble(a.x);
                        ExactRat ay = ExactRat.FromDouble(a.y);
                        ExactRat bx = ExactRat.FromDouble(b.x);
                        ExactRat by = ExactRat.FromDouble(b.y);
                        // x = ax + (bx - ax) * (yMid - ay) / (by - ay)
                        ExactRat xInt = ax + ((bx - ax) * (yMid - ay)) / (by - ay);
                        // Sweeping left-to-right: crossing a downward edge enters CCW interior (+1);
                        // crossing an upward edge exits CCW interior (-1).
                        int dw = down ? signMult : -signMult;
                        xCross.Add((xInt, dw));
                    }
                }

                AddRingCrossings(targetRing, 1);
                if (excludeRings != null)
                {
                    for (int r = 0; r < excludeRings.Count; ++r)
                        AddRingCrossings(excludeRings[r], 1); // exclude rings are CW holes (-1) inside CCW (+1), so net sum drops from +1 to 0!
                }

                if (xCross.Count < 2) continue;
                xCross.Sort((u, v) => u.x.CompareTo(v.x));

                int runningW = 0;
                ExactRat bestWidth = new ExactRat(BigInteger.Zero, BigInteger.One);
                bool found = false;
                for (int k = 0; k < xCross.Count - 1; ++k)
                {
                    runningW += xCross[k].deltaWinding;
                    // Group coincident crossings before evaluating interval
                    if (k + 1 < xCross.Count && xCross[k].x == xCross[k + 1].x) continue;

                    if (runningW == targetWinding && xCross[k].x < xCross[k + 1].x)
                    {
                        ExactRat width = xCross[k + 1].x - xCross[k].x;
                        if (!found || width > bestWidth)
                        {
                            ExactRat candX = ExactRat.Midpoint(xCross[k].x, xCross[k + 1].x);
                            // Double check exact winding inside targetRing == targetWinding and excludeRings == 0
                            if (ExactWinding(targetRing, candX, yMid) == targetWinding)
                            {
                                bool okExcl = true;
                                if (excludeRings != null)
                                {
                                    for (int r = 0; r < excludeRings.Count; ++r)
                                    {
                                        if (ExactWinding(excludeRings[r], candX, yMid) != 0)
                                        {
                                            okExcl = false;
                                            break;
                                        }
                                    }
                                }
                                if (okExcl)
                                {
                                    bestWidth = width;
                                    wx = candX;
                                    wy = yMid;
                                    found = true;
                                }
                            }
                        }
                    }
                }
                if (found) return true;
            }
            return false;
        }

        // Exact SnapRounding grid math matching SnapRounding2.SnapGrid
        public static long ExactPixelIndex(double x, double w, int decimalPlaces)
        {
            if (decimalPlaces >= 0)
            {
                // SnapGrid uses DecimalScale = 10^decimalPlaces and W = 1.0 / DecimalScale; verify pixel index directly with W first,
                // Wait: in SnapGrid line 1324 Pixel(x) computes floor(x / W + 1/2) exact against W!
                // Wait: what if w == 0 in decimal mode? Caller passes W = 1.0 / Pow10(decimalPlaces).
            }
            DecomposeDouble(x, out var mx, out int ex);
            DecomposeDouble(w, out var mw, out int ew);
            if (mw.Sign <= 0) throw new ArgumentException("Pixel width must be positive", nameof(w));
            int lo = mx.IsZero ? ew : Math.Min(ex, ew);
            BigInteger num = mx.IsZero ? BigInteger.Zero : mx << (ex - lo);
            BigInteger den = mw << (ew - lo);
            BigInteger q = BigInteger.DivRem(2 * num + den, 2 * den, out var r);
            if (!r.IsZero && r.Sign < 0) q -= 1;
            return (long)q;
        }

        public static double ExactDecimalCentre(long k, int decimalPlaces)
        {
            double s = 1.0;
            for (int i = 0; i < decimalPlaces; ++i) s *= 10.0;
            return k / s;
        }

        public static bool IsOnSnapGrid(Vector2d p, double w, int decimalPlaces)
        {
            long kx = ExactPixelIndex(p.x, w, decimalPlaces);
            long ky = ExactPixelIndex(p.y, w, decimalPlaces);
            double cx = decimalPlaces >= 0 ? ExactDecimalCentre(kx, decimalPlaces) : kx * w;
            double cy = decimalPlaces >= 0 ? ExactDecimalCentre(ky, decimalPlaces) : ky * w;
            return p.x == cx && p.y == cy;
        }

        /// <summary> Exact check whether p equals the nearest IEEE-754 double to round(p * 10^d) / 10^d. </summary>
        public static bool IsExactDecimalRounded(double p, int decimalPlaces, out long roundedInt)
        {
            DecomposeDouble(p, out var mp, out int ep);
            BigInteger scale = BigInteger.Pow(10, decimalPlaces);
            // Multiply p * scale, round half away or to even via BigInteger, check exact equality
            // Even cleaner: compute k = round(p * scale) using p * 10^d as double only if exact;
            // actually double division k / Pow10(d) rounds k / 10^d in binary64!
            if (mp.IsZero)
            {
                roundedInt = 0;
                return p == 0.0;
            }
            BigInteger num = mp * scale;
            BigInteger k;
            if (ep >= 0)
            {
                k = num << ep;
            }
            else
            {
                BigInteger den = BigInteger.One << (-ep);
                BigInteger q = BigInteger.DivRem(BigInteger.Abs(num), den, out var rem);
                BigInteger twiceRem = rem << 1;
                if (twiceRem > den || (twiceRem == den && !q.IsEven)) q += 1;
                k = num.Sign < 0 ? -q : q;
            }
            if (BigInteger.Abs(k) > (BigInteger.One << 51))
            {
                roundedInt = 0;
                return false;
            }
            roundedInt = (long)k;
            return p == ExactDecimalCentre(roundedInt, decimalPlaces);
        }

        public static bool ExactMeetsPixelCentreInterior(Vector2d a, Vector2d b, long kx, long ky, double w)
        {
            double[] vals = { a.x, a.y, b.x, b.y, w };
            var m = new BigInteger[5];
            var e = new int[5];
            int lo = int.MaxValue;
            for (int i = 0; i < 5; ++i)
            {
                DecomposeDouble(vals[i], out m[i], out e[i]);
                if (!m[i].IsZero) lo = Math.Min(lo, e[i]);
            }
            BigInteger U(int i) => m[i].IsZero ? BigInteger.Zero : 2 * (m[i] << (e[i] - lo));
            BigInteger px = U(0), py = U(1), qx = U(2), qy = U(3), halfW = U(4) / 2;
            BigInteger x0 = (2 * kx - 1) * halfW, x1 = (2 * kx + 1) * halfW;
            BigInteger y0 = (2 * ky - 1) * halfW, y1 = (2 * ky + 1) * halfW;

            if (BigInteger.Max(px, qx) <= x0 || BigInteger.Min(px, qx) >= x1 ||
                BigInteger.Max(py, qy) <= y0 || BigInteger.Min(py, qy) >= y1)
                return false;

            if (px == qx && py == qy) return true;

            int pos = 0, neg = 0;
            void Corner(BigInteger cx, BigInteger cy)
            {
                int s = ((qx - px) * (cy - py) - (qy - py) * (cx - px)).Sign;
                if (s > 0) pos++;
                else if (s < 0) neg++;
            }
            Corner(x0, y0);
            Corner(x1, y0);
            Corner(x1, y1);
            Corner(x0, y1);
            return pos > 0 && neg > 0;
        }

        public static bool ExactMeetsIntegerPixelInterior(long ax, long ay, long bx, long by, long kx, long ky)
        {
            BigInteger px = new BigInteger(ax) << 1, py = new BigInteger(ay) << 1;
            BigInteger qx = new BigInteger(bx) << 1, qy = new BigInteger(by) << 1;
            BigInteger x0 = (new BigInteger(kx) << 1) - 1, x1 = (new BigInteger(kx) << 1) + 1;
            BigInteger y0 = (new BigInteger(ky) << 1) - 1, y1 = (new BigInteger(ky) << 1) + 1;

            if (BigInteger.Max(px, qx) <= x0 || BigInteger.Min(px, qx) >= x1 ||
                BigInteger.Max(py, qy) <= y0 || BigInteger.Min(py, qy) >= y1)
                return false;

            if (px == qx && py == qy) return true;

            int pos = 0, neg = 0;
            void Corner(BigInteger cx, BigInteger cy)
            {
                int s = ((qx - px) * (cy - py) - (qy - py) * (cx - px)).Sign;
                if (s > 0) pos++;
                else if (s < 0) neg++;
            }
            Corner(x0, y0);
            Corner(x1, y0);
            Corner(x1, y1);
            Corner(x0, y1);
            return pos > 0 && neg > 0;
        }
    }

    public sealed class OracleReport
    {
        public bool Ok => Failures.Count == 0;
        public readonly List<string> Failures = new List<string>();
        public readonly HashSet<string> FailureKinds = new HashSet<string>();

        public void Add(string kind, string detail)
        {
            FailureKinds.Add(kind);
            if (Failures.Count < 8)
                Failures.Add($"{kind}: {detail}");
        }
    }

    public readonly struct Seg2
    {
        public readonly Vector2d A, B;
        public readonly int RingId, EdgeId;
        public readonly double MinX, MinY, MaxX, MaxY;

        public Seg2(Vector2d a, Vector2d b, int ringId, int edgeId)
        {
            A = a; B = b; RingId = ringId; EdgeId = edgeId;
            MinX = Math.Min(a.x, b.x);
            MaxX = Math.Max(a.x, b.x);
            MinY = Math.Min(a.y, b.y);
            MaxY = Math.Max(a.y, b.y);
        }
    }

    /// <summary> Exact AABB static BVH over 2D segments for O((N+K) log N) intersection / pixel checks. </summary>
    public sealed class SegmentBvh
    {
        private struct Node
        {
            public double MinX, MinY, MaxX, MaxY;
            public int Left, Right, Start, Count;
        }

        private readonly Seg2[] _segs;
        private readonly int[] _order;
        private readonly Node[] _nodes;
        private int _nodeCount;

        public SegmentBvh(IReadOnlyList<Seg2> segs)
        {
            int n = segs.Count;
            _segs = new Seg2[n];
            _order = new int[n];
            for (int i = 0; i < n; ++i)
            {
                _segs[i] = segs[i];
                _order[i] = i;
            }
            _nodes = n == 0 ? Array.Empty<Node>() : new Node[Math.Max(1, 2 * n)];
            if (n > 0) Build(0, n);
        }

        private int Build(int start, int count)
        {
            int idx = _nodeCount++;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
            for (int i = start; i < start + count; ++i)
            {
                ref readonly Seg2 s = ref _segs[_order[i]];
                if (s.MinX < minX) minX = s.MinX;
                if (s.MinY < minY) minY = s.MinY;
                if (s.MaxX > maxX) maxX = s.MaxX;
                if (s.MaxY > maxY) maxY = s.MaxY;
            }

            if (count <= 8)
            {
                _nodes[idx] = new Node
                {
                    MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
                    Left = -1, Right = -1, Start = start, Count = count
                };
                return idx;
            }

            bool splitX = (maxX - minX) >= (maxY - minY);
            Array.Sort(_order, start, count, Comparer<int>.Create((u, v) =>
            {
                ref readonly Seg2 su = ref _segs[u];
                ref readonly Seg2 sv = ref _segs[v];
                return splitX
                    ? (su.MinX + su.MaxX).CompareTo(sv.MinX + sv.MaxX)
                    : (su.MinY + su.MaxY).CompareTo(sv.MinY + sv.MaxY);
            }));

            int mid = count / 2;
            int left = Build(start, mid);
            int right = Build(start + mid, count - mid);
            _nodes[idx] = new Node
            {
                MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
                Left = left, Right = right, Start = -1, Count = 0
            };
            return idx;
        }

        public void QueryBox(double qMinX, double qMinY, double qMaxX, double qMaxY, Action<int> onHit)
        {
            if (_nodeCount == 0) return;
            var stack = new Stack<int>(64);
            stack.Push(0);
            while (stack.Count > 0)
            {
                int ni = stack.Pop();
                ref readonly Node n = ref _nodes[ni];
                if (qMaxX < n.MinX || n.MaxX < qMinX || qMaxY < n.MinY || n.MaxY < qMinY)
                    continue;
                if (n.Left < 0)
                {
                    for (int i = n.Start; i < n.Start + n.Count; ++i)
                    {
                        int si = _order[i];
                        ref readonly Seg2 s = ref _segs[si];
                        if (qMaxX >= s.MinX && s.MaxX >= qMinX && qMaxY >= s.MinY && s.MaxY >= qMinY)
                            onHit(si);
                    }
                }
                else
                {
                    stack.Push(n.Left);
                    stack.Push(n.Right);
                }
            }
        }

        public void CheckAllIntersections(OracleReport report, bool allowSharedEndpoints = true)
        {
            if (_segs.Length <= 1) return;
            for (int i = 0; i < _segs.Length; ++i)
            {
                Seg2 si = _segs[i];
                QueryBox(si.MinX, si.MinY, si.MaxX, si.MaxY, j =>
                {
                    if (j <= i) return;
                    Seg2 sj = _segs[j];
                    if (ExactMath.ExactCollinearOverlap(si.A, si.B, sj.A, sj.B))
                    {
                        report.Add("CollinearOverlap", $"seg {i} and seg {j} overlap");
                        return;
                    }
                    bool shareEndpoint =
                        ExactMath.PointsEqual(si.A, sj.A) || ExactMath.PointsEqual(si.A, sj.B) ||
                        ExactMath.PointsEqual(si.B, sj.A) || ExactMath.PointsEqual(si.B, sj.B);
                    if (ExactMath.ExactProperCross(si.A, si.B, sj.A, sj.B))
                    {
                        report.Add("ProperCrossing", $"seg {i} and seg {j} cross");
                        return;
                    }
                    if (!shareEndpoint || !allowSharedEndpoints)
                    {
                        if (ExactMath.ExactVertexOnSegmentInterior(si.A, sj.A, sj.B) ||
                            ExactMath.ExactVertexOnSegmentInterior(si.B, sj.A, sj.B) ||
                            ExactMath.ExactVertexOnSegmentInterior(sj.A, si.A, si.B) ||
                            ExactMath.ExactVertexOnSegmentInterior(sj.B, si.A, si.B))
                        {
                            report.Add("VertexOnSegmentInterior", $"endpoint touches interior between seg {i} and seg {j}");
                        }
                    }
                });
            }
        }
    }

    public static class ExactOracles
    {
        private sealed class PtComparer : IEqualityComparer<Vector2d>
        {
            public bool Equals(Vector2d a, Vector2d b) => a.x == b.x && a.y == b.y;
            public int GetHashCode(Vector2d p)
            {
                double x = p.x == 0.0 ? 0.0 : p.x;
                double y = p.y == 0.0 ? 0.0 : p.y;
                return HashCode.Combine(x, y);
            }
        }

        private static HashSet<int> CollectUsedVertexIds(
            int vertexCount,
            IReadOnlyList<int> inputToVertex,
            IReadOnlyList<Index3i> triangles,
            IReadOnlyList<Mesh2Subsegment> subsegments = null)
        {
            var used = new HashSet<int>();
            if (triangles != null)
            {
                for (int t = 0; t < triangles.Count; ++t)
                {
                    Index3i tri = triangles[t];
                    used.Add(tri.a);
                    used.Add(tri.b);
                    used.Add(tri.c);
                }
            }
            if (subsegments != null)
            {
                for (int i = 0; i < subsegments.Count; ++i)
                {
                    used.Add(subsegments[i].A);
                    used.Add(subsegments[i].B);
                }
            }
            if (inputToVertex != null)
            {
                for (int i = 0; i < inputToVertex.Count; ++i)
                {
                    int vi = inputToVertex[i];
                    if (vi >= 0 && vi < vertexCount)
                        used.Add(vi);
                }
            }
            return used;
        }

        private static bool CheckAndBuildUniqueVertices(
            IReadOnlyList<Vector2d> vertices,
            OracleReport report,
            out List<Vector2d> pts,
            HashSet<int> usedVertexIds = null)
        {
            pts = new List<Vector2d>(vertices.Count);
            var seen = new HashSet<Vector2d>(new PtComparer());
            for (int i = 0; i < vertices.Count; ++i)
            {
                Vector2d v = vertices[i];
                bool check = usedVertexIds == null || usedVertexIds.Contains(i);
                if (check && (!double.IsFinite(v.x) || !double.IsFinite(v.y)))
                {
                    report.Add("NonFiniteVertex", $"vertex {i} = ({v.x}, {v.y})");
                    return false;
                }
                if (check && !seen.Add(v))
                {
                    report.Add("DuplicateVertex", $"duplicate used vertex coordinate at index {i}");
                    return false;
                }
                pts.Add(v);
            }
            return true;
        }

        private static (long, long) UndirEdge(int u, int v) => u < v ? (u, v) : (v, u);

        // Exact polar angle comparison around center o relative to +X axis in [0, 2pi)
        private static int ExactAngleQuad(Vector2d o, Vector2d p)
        {
            int sx = p.x.CompareTo(o.x);
            int sy = p.y.CompareTo(o.y);
            if (sy > 0 || (sy == 0 && sx >= 0)) return sx >= 0 ? 0 : 1;
            return sx <= 0 ? 2 : 3;
        }

        private static int ExactCompareCcwAngle(Vector2d o, Vector2d a, Vector2d b)
        {
            int qa = ExactAngleQuad(o, a);
            int qb = ExactAngleQuad(o, b);
            if (qa != qb) return qa.CompareTo(qb);
            int orient = ExactMath.ExactOrient(o, a, b);
            if (orient > 0) return -1;
            if (orient < 0) return 1;
            return 0;
        }

        /// <summary> Checks fan topology, manifold symmetry, CCW orientation, and vertex winding &lt;= 1 turn per component. </summary>
        private static void CheckMeshManifoldAndNoOverlaps(
            IReadOnlyList<Vector2d> vertices,
            IReadOnlyList<Index3i> triangles,
            IReadOnlyList<Index3i> neighbours,
            bool requireBoundaryClosedLoops,
            bool requireConvexHull,
            OracleReport report,
            out List<(int u, int v)> boundaryEdges,
            out Dictionary<(long, long), (int tri, int opp, int tri2, int opp2)> interiorEdges)
        {
            boundaryEdges = new List<(int, int)>();
            interiorEdges = new Dictionary<(long, long), (int, int, int, int)>();
            int nv = vertices.Count;
            int nt = triangles.Count;
            if (neighbours.Count != nt)
            {
                report.Add("NeighbourLengthMismatch", $"triangles={nt}, neighbours={neighbours.Count}");
                return;
            }

            var edgeMap = new Dictionary<(long, long), List<(int tri, int u, int v, int opp)>>();
            var vertexFans = new List<(Vector2d inPt, Vector2d outPt)>[nv];

            for (int t = 0; t < nt; ++t)
            {
                Index3i tri = triangles[t];
                int a = tri.a, b = tri.b, c = tri.c;
                if (a < 0 || a >= nv || b < 0 || b >= nv || c < 0 || c >= nv || a == b || b == c || c == a)
                {
                    report.Add("InvalidTriangleIndices", $"tri {t} = ({a},{b},{c})");
                    return;
                }
                Vector2d va = vertices[a], vb = vertices[b], vc = vertices[c];
                if (ExactMath.ExactOrient(va, vb, vc) <= 0)
                {
                    report.Add("NonPositiveTriangle", $"tri {t} is degenerate or CW");
                    if (report.Failures.Count >= 8) return;
                }

                // Store corner interior sectors around each vertex: at a, CCW from (a->b) to (a->c)
                (vertexFans[a] ??= new List<(Vector2d, Vector2d)>()).Add((vc, vb));
                (vertexFans[b] ??= new List<(Vector2d, Vector2d)>()).Add((va, vc));
                (vertexFans[c] ??= new List<(Vector2d, Vector2d)>()).Add((vb, va));

                Index3i nb = neighbours[t];
                for (int k = 0; k < 3; ++k)
                {
                    int opp = tri[k];
                    int u = tri[(k + 1) % 3];
                    int v = tri[(k + 2) % 3];
                    int n = nb[k];
                    var key = UndirEdge(u, v);
                    if (!edgeMap.TryGetValue(key, out var list))
                    {
                        list = new List<(int, int, int, int)>(2);
                        edgeMap[key] = list;
                    }
                    list.Add((t, u, v, opp));

                    if (n == -1)
                    {
                        boundaryEdges.Add((u, v));
                    }
                    else
                    {
                        if (n < 0 || n >= nt || n == t)
                        {
                            report.Add("InvalidNeighbourIndex", $"tri {t} edge opposite v{opp} neighbour={n}");
                            return;
                        }
                        Index3i ntri = triangles[n];
                        Index3i nnb = neighbours[n];
                        bool matched = false;
                        for (int nk = 0; nk < 3; ++nk)
                        {
                            if (ntri[(nk + 1) % 3] == v && ntri[(nk + 2) % 3] == u && nnb[nk] == t)
                            {
                                matched = true;
                                break;
                            }
                        }
                        if (!matched)
                        {
                            report.Add("AsymmetricNeighbour", $"tri {t} ({u},{v}) <-> neighbour {n} mismatch");
                            if (report.Failures.Count >= 8) return;
                        }
                    }
                }
            }

            foreach (var kv in edgeMap)
            {
                var list = kv.Value;
                if (list.Count == 2)
                {
                    if (list[0].u == list[1].u && list[0].v == list[1].v)
                    {
                        report.Add("DuplicateEdgeOrientation", $"edge {kv.Key} has two matching directed half-edges");
                        return;
                    }
                    interiorEdges[kv.Key] = (list[0].tri, list[0].opp, list[1].tri, list[1].opp);
                }
                else if (list.Count != 1)
                {
                    report.Add("NonManifoldEdge", $"edge {kv.Key} incident to {list.Count} triangles");
                    return;
                }
            }

            // Check that around EVERY vertex, the triangle corner wedges are pairwise disjoint in cyclic CCW order
            // (this immediately proves no vertex fan double-covers 720 deg and no two sectors overlap at any vertex!).
            for (int v = 0; v < nv; ++v)
            {
                var wedges = vertexFans[v];
                if (wedges == null || wedges.Count <= 1) continue;
                Vector2d o = vertices[v];
                // Interior sector at corner (inPt, outPt) sweeps CCW from ray outPt -> ray inPt!
                // Sort by start ray outPt CCW around o; adjacent wedges must never overlap.
                var ranked = new List<(Vector2d start, Vector2d end)>(wedges.Count);
                for (int i = 0; i < wedges.Count; ++i)
                    ranked.Add((wedges[i].outPt, wedges[i].inPt));
                ranked.Sort((w1, w2) => ExactCompareCcwAngle(o, w1.start, w2.start));

                // Check two consecutive wedges: wedge i sweeps CCW from start_i to end_i, must end at or before start_{i+1}!
                // Specifically: ray d lies STRICTLY inside wedge (s, e) iff Ccw(s -> d -> e) (with <=pi interior angle, guaranteed by positive triangle!).
                for (int i = 0; i < ranked.Count; ++i)
                {
                    var w1 = ranked[i];
                    var w2 = ranked[(i + 1) % ranked.Count];
                    if (ExactCompareCcwAngle(o, w1.start, w2.start) == 0)
                    {
                        report.Add("OverlappingVertexFan", $"coincident corner start ray at vertex {v}");
                        break;
                    }
                    // w1 is CCW convex corner (< 180 deg because ExactOrient(o, w1.start, w1.end) > 0).
                    // So ray r lies strictly inside (w1.start, w1.end) iff Orient(o, w1.start, r) > 0 && Orient(o, r, w1.end) > 0!
                    if (ExactMath.ExactOrient(o, w1.start, w2.start) > 0 && ExactMath.ExactOrient(o, w2.start, w1.end) > 0)
                    {
                        report.Add("OverlappingVertexFan", $"overlapping corner sectors at vertex {v}");
                        break;
                    }
                }
            }

            // Boundary edges must not intersect each other (BVH check!)
            var bSegs = new List<Seg2>(boundaryEdges.Count);
            var nextOnBoundary = new Dictionary<int, List<int>>();
            for (int i = 0; i < boundaryEdges.Count; ++i)
            {
                var (u, v) = boundaryEdges[i];
                bSegs.Add(new Seg2(vertices[u], vertices[v], 0, i));
                if (!nextOnBoundary.TryGetValue(u, out var lst))
                {
                    lst = new List<int>(1);
                    nextOnBoundary[u] = lst;
                }
                lst.Add(v);
            }
            new SegmentBvh(bSegs).CheckAllIntersections(report, allowSharedEndpoints: true);

            if (requireConvexHull && boundaryEdges.Count >= 3)
            {
                // Every boundary vertex must have out-degree 1 on convex hull (single closed boundary cycle)
                if (nextOnBoundary.Count != boundaryEdges.Count)
                {
                    report.Add("DisconnectedOrPinchedHull", $"unique hull vertices {nextOnBoundary.Count} != hull edges {boundaryEdges.Count}");
                    return;
                }
                var hullOut = new Dictionary<int, int>(boundaryEdges.Count);
                foreach (var kv in nextOnBoundary)
                {
                    if (kv.Value.Count != 1)
                    {
                        report.Add("NonSimpleHullVertex", $"hull vertex {kv.Key} outdeg {kv.Value.Count}");
                        return;
                    }
                    hullOut[kv.Key] = kv.Value[0];
                }
                // Trace one closed cycle, assert it covers ALL boundary edges and turns strictly left or collinear without foldback
                int startU = boundaryEdges[0].u;
                int prevU = startU;
                int curU = hullOut[startU];
                int visited = 0;
                int hullCycles = 0;
                var seenHull = new HashSet<int>();
                while (true)
                {
                    if (!seenHull.Add(prevU)) break;
                    visited++;
                    if (!hullOut.TryGetValue(curU, out int nextU))
                    {
                        report.Add("OpenConvexHull", $"open hull chain at vertex {curU}");
                        break;
                    }
                    int turn = ExactMath.ExactOrient(vertices[prevU], vertices[curU], vertices[nextU]);
                    if (turn < 0)
                    {
                        report.Add("NonConvexHull", $"reflex hull corner at {curU}");
                        break;
                    }
                    if (turn == 0 && ExactMath.ExactCollinearOverlap(vertices[prevU], vertices[curU], vertices[curU], vertices[nextU]))
                    {
                        report.Add("HullFoldback", $"collinear foldback at {curU}");
                        break;
                    }
                    prevU = curU;
                    curU = nextU;
                    if (prevU == startU) { hullCycles++; break; }
                }
                if (visited != boundaryEdges.Count)
                {
                    report.Add("MultiComponentHull", $"hull cycle visited {visited}/{boundaryEdges.Count} edges");
                }
                else
                {
                    // Euler formula check on valid convex triangulation: V_used - E + F == 1 (1 simple connected planar disk)
                    var usedVerts = new HashSet<int>();
                    for (int t = 0; t < nt; ++t)
                    {
                        usedVerts.Add(triangles[t].a);
                        usedVerts.Add(triangles[t].b);
                        usedVerts.Add(triangles[t].c);
                    }
                    int euler = usedVerts.Count - edgeMap.Count + nt;
                    if (euler != 1)
                        report.Add("EulerMismatch", $"expected Euler=1 for Delaunay disk, got {euler}");
                }
            }
        }

        public static OracleReport VerifyDelaunay(IReadOnlyList<Vector2d> inputPoints, TriangulationMesh2 mesh)
        {
            var report = new OracleReport();
            if (mesh == null)
            {
                report.Add("NullMesh", "mesh is null");
                return report;
            }
            return VerifyDelaunayData(inputPoints, mesh.Vertices, mesh.InputToVertex, mesh.Triangles, mesh.Neighbours);
        }

        public static OracleReport VerifyDelaunayData(
            IReadOnlyList<Vector2d> inputPoints,
            IReadOnlyList<Vector2d> vertices,
            IReadOnlyList<int> inputToVertex,
            IReadOnlyList<Index3i> triangles,
            IReadOnlyList<Index3i> neighbours)
        {
            var report = new OracleReport();
            if (vertices == null || triangles == null || neighbours == null)
            {
                report.Add("NullMesh", "null mesh arrays");
                return report;
            }
            var used = CollectUsedVertexIds(vertices.Count, inputToVertex, triangles);
            if (!CheckAndBuildUniqueVertices(vertices, report, out var pts, used))
                return report;

            if (inputToVertex == null || inputToVertex.Count != inputPoints.Count)
            {
                report.Add("InputToVertexLengthMismatch", $"expected {inputPoints.Count}");
                return report;
            }

            bool allCollinear = true;
            Vector2d? p0 = null, p1 = null;
            for (int i = 0; i < inputPoints.Count; ++i)
            {
                Vector2d ip = inputPoints[i];
                if (!double.IsFinite(ip.x) || !double.IsFinite(ip.y)) continue;
                int vi = inputToVertex[i];
                if (vi < 0 || vi >= pts.Count || !ExactMath.PointsEqual(pts[vi], ip))
                {
                    report.Add("MissingOrMovedInputPoint", $"input[{i}] -> vertex[{vi}] mismatch");
                    if (report.Failures.Count >= 8) return report;
                }
                if (p0 == null) p0 = ip;
                else if (p1 == null && !ExactMath.PointsEqual(p0.Value, ip)) p1 = ip;
                else if (p1 != null && ExactMath.ExactOrient(p0.Value, p1.Value, ip) != 0) allCollinear = false;
            }

            if (triangles.Count == 0)
            {
                if (!allCollinear)
                    report.Add("EmptyNonCollinearDelaunay", "non-collinear point set produced 0 triangles");
                return report;
            }
            if (allCollinear)
            {
                report.Add("NonEmptyCollinearDelaunay", "collinear points produced triangles");
                return report;
            }

            CheckMeshManifoldAndNoOverlaps(
                pts, triangles, neighbours,
                requireBoundaryClosedLoops: true,
                requireConvexHull: true,
                report, out _, out var interiorEdges);

            foreach (var kv in interiorEdges)
            {
                var (t0, opp0, t1, opp1) = kv.Value;
                Index3i tri0 = triangles[t0];
                if (ExactMath.FilteredDelaunayViolation(pts[tri0.a], pts[tri0.b], pts[tri0.c], pts[opp1]))
                {
                    report.Add("DelaunayViolation", $"interior edge ({kv.Key.Item1},{kv.Key.Item2}) violates circumcircle");
                    if (report.Failures.Count >= 8) break;
                }
            }
            return report;
        }

        public static OracleReport VerifyCdt(
            ConstrainedMesh2Input input,
            ConstrainedMesh2 mesh,
            bool hasBoundaryRings,
            bool isSnappedOrCollapsed,
            bool hadBoundaryCrossings,
            bool checkAreaParity,
            bool allowApproxAreaParity = false,
            bool allowCarvedRingEdges = false)
        {
            var report = new OracleReport();
            if (mesh == null)
            {
                report.Add("NullMesh", "mesh is null");
                return report;
            }
            return VerifyCdtData(
                input, mesh.Vertices, mesh.InputToVertex, mesh.Triangles, mesh.Neighbours, mesh.Subsegments,
                hasBoundaryRings, isSnappedOrCollapsed, hadBoundaryCrossings, checkAreaParity, allowApproxAreaParity, allowCarvedRingEdges);
        }

        public static OracleReport VerifyCdtData(
            ConstrainedMesh2Input input,
            IReadOnlyList<Vector2d> vertices,
            IReadOnlyList<int> inputToVertex,
            IReadOnlyList<Index3i> triangles,
            IReadOnlyList<Index3i> neighbours,
            IReadOnlyList<Mesh2Subsegment> subsegments,
            bool hasBoundaryRings,
            bool isSnappedOrCollapsed,
            bool hadBoundaryCrossings,
            bool checkAreaParity,
            bool allowApproxAreaParity = false,
            bool allowCarvedRingEdges = false)
        {
            var report = new OracleReport();
            if (vertices == null || triangles == null || neighbours == null || subsegments == null)
            {
                report.Add("NullMesh", "null CDT mesh arrays");
                return report;
            }
            var used = CollectUsedVertexIds(vertices.Count, inputToVertex, triangles, subsegments);
            if (!CheckAndBuildUniqueVertices(vertices, report, out var pts, used))
                return report;

            var triEdgeSet = new HashSet<(long, long)>();
            var triAndSubsegVerts = new HashSet<int>();
            for (int t = 0; t < triangles.Count; ++t)
            {
                Index3i tri = triangles[t];
                triAndSubsegVerts.Add(tri.a);
                triAndSubsegVerts.Add(tri.b);
                triAndSubsegVerts.Add(tri.c);
                triEdgeSet.Add(UndirEdge(tri.a, tri.b));
                triEdgeSet.Add(UndirEdge(tri.b, tri.c));
                triEdgeSet.Add(UndirEdge(tri.c, tri.a));
            }

            var subsegEdges = new HashSet<(long, long)>();
            var subsegAdj = new Dictionary<int, List<int>>();
            var subsegList = new List<Seg2>(subsegments.Count);
            for (int i = 0; i < subsegments.Count; ++i)
            {
                var s = subsegments[i];
                if (s.A < 0 || s.A >= pts.Count || s.B < 0 || s.B >= pts.Count || s.A == s.B)
                {
                    report.Add("InvalidSubsegment", $"subseg[{i}] = ({s.A},{s.B})");
                    continue;
                }
                triAndSubsegVerts.Add(s.A);
                triAndSubsegVerts.Add(s.B);
                var key = UndirEdge(s.A, s.B);
                subsegEdges.Add(key);
                if (triangles.Count > 0 && !triEdgeSet.Contains(key))
                {
                    report.Add("MissingSubsegmentEdgeInMesh", $"subseg ({s.A},{s.B}) absent from triangles");
                }
                subsegList.Add(new Seg2(pts[s.A], pts[s.B], 0, i));
                if (!subsegAdj.TryGetValue(s.A, out var lA)) subsegAdj[s.A] = lA = new List<int>(2);
                lA.Add(s.B);
                if (!subsegAdj.TryGetValue(s.B, out var lB)) subsegAdj[s.B] = lB = new List<int>(2);
                lB.Add(s.A);
            }

            // Subsegments must never cross, overlap collinearly, or touch interior of another subsegment
            new SegmentBvh(subsegList).CheckAllIntersections(report, allowSharedEndpoints: true);

            if (triangles.Count > 0)
            {
                CheckMeshManifoldAndNoOverlaps(
                    pts, triangles, neighbours,
                    requireBoundaryClosedLoops: false,
                    requireConvexHull: !hasBoundaryRings,
                    report, out var boundaryEdges, out var interiorEdges);

                if (hasBoundaryRings && !isSnappedOrCollapsed)
                {
                    for (int i = 0; i < boundaryEdges.Count; ++i)
                    {
                        var (u, v) = boundaryEdges[i];
                        if (!subsegEdges.Contains(UndirEdge(u, v)))
                        {
                            report.Add("BoundaryNotConstrained", $"boundary edge ({u},{v}) is not a subsegment");
                            if (report.Failures.Count >= 8) break;
                        }
                    }
                }

                // Constrained Delaunay check on EVERY interior non-constrained edge
                foreach (var kv in interiorEdges)
                {
                    if (subsegEdges.Contains(kv.Key)) continue;
                    var (t0, _, _, opp1) = kv.Value;
                    Index3i tri0 = triangles[t0];
                    if (ExactMath.FilteredDelaunayViolation(pts[tri0.a], pts[tri0.b], pts[tri0.c], pts[opp1]))
                    {
                        report.Add("CdtDelaunayViolation", $"non-constrained edge ({kv.Key.Item1},{kv.Key.Item2}) violates Delaunay");
                        if (report.Failures.Count >= 8) break;
                    }
                }
            }

            bool hairpinCollapsed = false;
            // Check unsnapped non-collapsed constraints are present as subsegment chains (strictly collinear when !hadBoundaryCrossings)
            if (!isSnappedOrCollapsed && input != null && inputToVertex != null && inputToVertex.Count == input.Points.Count)
            {
                double inputMag = 0, minX = double.PositiveInfinity, maxX = double.NegativeInfinity, minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
                for (int i = 0; i < input.Points.Count; ++i)
                {
                    Vector2d ip = input.Points[i];
                    if (!double.IsFinite(ip.x) || !double.IsFinite(ip.y)) continue;
                    inputMag = Math.Max(inputMag, Math.Max(Math.Abs(ip.x), Math.Abs(ip.y)));
                    if (ip.x < minX) minX = ip.x; if (ip.x > maxX) maxX = ip.x;
                    if (ip.y < minY) minY = ip.y; if (ip.y > maxY) maxY = ip.y;
                }
                if (minX <= maxX && minY <= maxY)
                    inputMag = Math.Max(inputMag, Math.Max(maxX - minX, maxY - minY));
                double autoTol = inputMag * ConstrainedDelaunayMesh2.AutoToleranceFactor;
                double crossingTube = Math.Max(1.01 * autoTol, 4.0 * Math.Max(inputMag, 1e-300) * 2.220446049250313e-16);

                bool HasSubsegPathBetweenVerts(int va, int vb, Vector2d pa, Vector2d pb, bool allowCrossingTube)
                {
                    if (va < 0 || vb < 0 || va >= pts.Count || vb >= pts.Count) return false;
                    if (va == vb) return true;
                    if (subsegEdges.Contains(UndirEdge(va, vb))) return true;

                    var q = new Queue<int>();
                    var seen = new HashSet<int> { va };
                    q.Enqueue(va);
                    Vector2d d = pb - pa;
                    double len = Math.Sqrt(d.x * d.x + d.y * d.y);
                    while (q.Count > 0)
                    {
                        int cur = q.Dequeue();
                        if (cur == vb) return true;
                        if (!subsegAdj.TryGetValue(cur, out var nbrs)) continue;
                        foreach (int nxt in nbrs)
                        {
                            if (seen.Contains(nxt)) continue;
                            Vector2d pn = pts[nxt];
                            bool onSeg;
                            if (!allowCrossingTube)
                            {
                                onSeg = ExactMath.ExactOrient(pa, pb, pn) == 0 && ExactMath.PointInClosedBox(pn, pa, pb);
                            }
                            else
                            {
                                bool inBox = pn.x >= Math.Min(pa.x, pb.x) - crossingTube && pn.x <= Math.Max(pa.x, pb.x) + crossingTube &&
                                             pn.y >= Math.Min(pa.y, pb.y) - crossingTube && pn.y <= Math.Max(pa.y, pb.y) + crossingTube;
                                double perp = len > 0
                                    ? Math.Abs(d.x * (pn.y - pa.y) - d.y * (pn.x - pa.x)) / len
                                    : Math.Sqrt((pn.x - pa.x) * (pn.x - pa.x) + (pn.y - pa.y) * (pn.y - pa.y));
                                onSeg = inBox && perp <= crossingTube;
                            }
                            if (onSeg)
                            {
                                seen.Add(nxt);
                                q.Enqueue(nxt);
                            }
                        }
                    }
                    return false;
                }

                bool IsCollapsedHairpinEdge(int[] rv, int pos, int ia, int ib)
                {
                    int rn = rv.Length;
                    int va = inputToVertex[ia], vb = inputToVertex[ib];
                    if (va < 0 || vb < 0 || va >= pts.Count || vb >= pts.Count) return false;
                    bool aUsed = triAndSubsegVerts.Contains(va);
                    bool bUsed = triAndSubsegVerts.Contains(vb);
                    if (aUsed == bUsed) return false;
                    int iDead = bUsed ? ia : ib;
                    int iPrev = bUsed ? rv[(pos - 1 + rn) % rn] : ia;
                    int iNext = bUsed ? ib : rv[(pos + 2) % rn];
                    int vPrev = inputToVertex[iPrev], vNext = inputToVertex[iNext];
                    if (vPrev < 0 || vNext < 0 || !triAndSubsegVerts.Contains(vPrev) || !triAndSubsegVerts.Contains(vNext))
                        return false;

                    Vector2d pPrev = input.Points[iPrev], pDead = input.Points[iDead], pNext = input.Points[iNext];
                    double baseLen = Math.Sqrt((pNext.x - pPrev.x) * (pNext.x - pPrev.x) + (pNext.y - pPrev.y) * (pNext.y - pPrev.y));
                    bool zeroOrThin;
                    if (ExactMath.ExactOrient(pPrev, pNext, pDead) == 0)
                    {
                        zeroOrThin = true;
                    }
                    else if (baseLen > 0)
                    {
                        double perp = Math.Abs((pNext.x - pPrev.x) * (pDead.y - pPrev.y) - (pNext.y - pPrev.y) * (pDead.x - pPrev.x)) / baseLen;
                        zeroOrThin = perp <= 1.01 * autoTol;
                    }
                    else
                    {
                        double dist = Math.Sqrt((pDead.x - pPrev.x) * (pDead.x - pPrev.x) + (pDead.y - pPrev.y) * (pDead.y - pPrev.y));
                        zeroOrThin = dist <= 1.01 * autoTol;
                    }
                    if (!zeroOrThin) return false;
                    return vPrev == vNext || HasSubsegPathBetweenVerts(vPrev, vNext, pPrev, pNext, hadBoundaryCrossings);
                }

                bool IsEdgeCarvedByOtherRing(int ringIdx, int ia, int ib)
                {
                    int va = inputToVertex[ia], vb = inputToVertex[ib];
                    if (!triAndSubsegVerts.Contains(va) || !triAndSubsegVerts.Contains(vb))
                        return true;
                    Vector2d pa = input.Points[ia], pb = input.Points[ib];
                    Vector2d mid = new Vector2d(0.5 * (pa.x + pb.x), 0.5 * (pa.y + pb.y));
                    for (int rOther = 0; rOther < input.Rings.Count; ++rOther)
                    {
                        if (rOther == ringIdx) continue;
                        int[] orv = input.Rings[rOther].Vertices;
                        if (orv == null || orv.Length < 3) continue;
                        bool inside = false;
                        for (int k = 0; k < orv.Length; ++k)
                        {
                            Vector2d u = input.Points[orv[k]], v = input.Points[orv[(k + 1) % orv.Length]];
                            if ((u.y > mid.y) != (v.y > mid.y))
                            {
                                double x = u.x + (mid.y - u.y) * (v.x - u.x) / (v.y - u.y);
                                if (mid.x < x) inside = !inside;
                            }
                            if (ExactMath.ExactProperCross(pa, pb, u, v) ||
                                ExactMath.ExactVertexOnSegmentInterior(pa, pb, u) ||
                                ExactMath.ExactVertexOnSegmentInterior(pa, pb, v) ||
                                ExactMath.ExactVertexOnSegmentInterior(u, v, pa) ||
                                ExactMath.ExactVertexOnSegmentInterior(u, v, pb) ||
                                ExactMath.ExactCollinearOverlap(pa, pb, u, v))
                            {
                                return true;
                            }
                        }
                        if (inside) return true;
                    }
                    return false;
                }

                bool CheckInputConstraint(int ia, int ib, string srcTag, int ringIdx, int posInRing)
                {
                    if (ia < 0 || ia >= input.Points.Count || ib < 0 || ib >= input.Points.Count) return true;
                    Vector2d pa = input.Points[ia], pb = input.Points[ib];
                    if (ExactMath.PointsEqual(pa, pb)) return true;
                    int va = inputToVertex[ia], vb = inputToVertex[ib];
                    if (va < 0 || vb < 0 || va >= pts.Count || vb >= pts.Count)
                    {
                        report.Add("MissingConstraintVertex", $"{srcTag} ({ia},{ib}) missing InputToVertex");
                        return false;
                    }
                    if (HasSubsegPathBetweenVerts(va, vb, pa, pb, hadBoundaryCrossings)) return true;

                    if (ringIdx >= 0 && IsCollapsedHairpinEdge(input.Rings[ringIdx].Vertices, posInRing, ia, ib))
                    {
                        hairpinCollapsed = true;
                        return true;
                    }
                    if (allowCarvedRingEdges && ringIdx >= 0 && IsEdgeCarvedByOtherRing(ringIdx, ia, ib))
                    {
                        return true;
                    }

                    report.Add("MissingConstraintChain", $"{srcTag} ({ia},{ib}) has no {(hadBoundaryCrossings ? "connected" : "collinear")} subsegment path");
                    return false;
                }

                if (input.Segments != null)
                {
                    for (int i = 0; i < input.Segments.Count; ++i)
                    {
                        if (!CheckInputConstraint(input.Segments[i].A, input.Segments[i].B, "seg", -1, i))
                            if (report.Failures.Count >= 8) break;
                    }
                }
                if (input.Rings != null)
                {
                    for (int r = 0; r < input.Rings.Count; ++r)
                    {
                        int[] rv = input.Rings[r].Vertices;
                        if (rv == null || rv.Length < 3) continue;
                        for (int i = 0; i < rv.Length; ++i)
                        {
                            if (!CheckInputConstraint(rv[i], rv[(i + 1) % rv.Length], $"ring[{r}]", r, i))
                                if (report.Failures.Count >= 8) break;
                        }
                    }
                }
            }

            if (checkAreaParity && hasBoundaryRings && !isSnappedOrCollapsed && !hadBoundaryCrossings && input != null)
            {
                DyadicVal triArea = DyadicVal.Zero;
                for (int t = 0; t < triangles.Count; ++t)
                {
                    Index3i tri = triangles[t];
                    triArea += ExactMath.ExactTriangleTwiceArea(pts[tri.a], pts[tri.b], pts[tri.c]);
                }

                DyadicVal expectedArea = DyadicVal.Zero;
                for (int r = 0; r < input.Rings.Count; ++r)
                {
                    var ring = input.Rings[r];
                    if (ring.Vertices == null || ring.Vertices.Length < 3) continue;
                    var rpts = new Vector2d[ring.Vertices.Length];
                    for (int k = 0; k < ring.Vertices.Length; ++k) rpts[k] = input.Points[ring.Vertices[k]];
                    DyadicVal a = ExactMath.ExactTwiceArea(rpts);
                    if (a.Sign < 0) a = -a;
                    expectedArea = ring.Hole ? (expectedArea - a) : (expectedArea + a);
                }

                if (allowApproxAreaParity || hairpinCollapsed)
                {
                    int lo = Math.Min(triArea.Exp, expectedArea.Exp);
                    BigInteger tInt = triArea.Mantissa.IsZero ? BigInteger.Zero : (triArea.Mantissa << (triArea.Exp - lo));
                    BigInteger eInt = expectedArea.Mantissa.IsZero ? BigInteger.Zero : (expectedArea.Mantissa << (expectedArea.Exp - lo));
                    BigInteger scaleOne = lo < 0 ? (BigInteger.One << (-lo)) : BigInteger.One;
                    if (BigInteger.Abs(tInt - eInt) * 1_000_000_000 > BigInteger.Max(BigInteger.Abs(eInt), scaleOne))
                    {
                        report.Add("AreaParityMismatch", $"mesh 2*area={triArea.Mantissa}*2^{triArea.Exp} != expected {expectedArea.Mantissa}*2^{expectedArea.Exp} (tol 1e-9)");
                    }
                }
                else if (!triArea.Equals(expectedArea))
                {
                    report.Add("AreaParityMismatch", $"mesh 2*area={triArea.Mantissa}*2^{triArea.Exp} != expected {expectedArea.Mantissa}*2^{expectedArea.Exp}");
                }
            }

            return report;
        }

        public static OracleReport VerifySnapRoundingTopology(
            ConstrainedMesh2 mesh,
            double gridWidth,
            int decimalPlaces,
            IReadOnlyList<Vector2d> inputPoints,
            bool skipOriginHalfPixelCheck)
        {
            var report = new OracleReport();
            if (mesh == null)
            {
                report.Add("NullMesh", "mesh is null");
                return report;
            }
            return VerifySnapRoundingData(
                mesh.Vertices, mesh.InputToVertex, mesh.Subsegments,
                gridWidth, decimalPlaces, inputPoints, skipOriginHalfPixelCheck, mesh.Triangles);
        }

        public static OracleReport VerifySnapRoundingData(
            IReadOnlyList<Vector2d> vertices,
            IReadOnlyList<int> inputToVertex,
            IReadOnlyList<Mesh2Subsegment> subsegments,
            double gridWidth,
            int decimalPlaces,
            IReadOnlyList<Vector2d> inputPoints,
            bool skipOriginHalfPixelCheck,
            IReadOnlyList<Index3i> triangles = null)
        {
            var report = new OracleReport();
            if (vertices == null || subsegments == null)
            {
                report.Add("NullMesh", "null snap-rounding arrays");
                return report;
            }
            var used = CollectUsedVertexIds(vertices.Count, inputToVertex, triangles, subsegments);
            if (!CheckAndBuildUniqueVertices(vertices, report, out var pts, used))
                return report;

            var segs = new List<Seg2>(subsegments.Count);
            var subsegVerts = new HashSet<int>();
            for (int i = 0; i < subsegments.Count; ++i)
            {
                var s = subsegments[i];
                if (s.A < 0 || s.A >= pts.Count || s.B < 0 || s.B >= pts.Count || s.A == s.B)
                {
                    report.Add("InvalidSubsegment", $"subseg[{i}] = ({s.A},{s.B})");
                    continue;
                }
                subsegVerts.Add(s.A);
                subsegVerts.Add(s.B);
                segs.Add(new Seg2(pts[s.A], pts[s.B], 0, i));
            }

            // 1. Every used/referenced vertex lies on the snap grid (and decimal rounded when decimalPlaces >= 0)
            var decX = decimalPlaces >= 0 ? new long[pts.Count] : null;
            var decY = decimalPlaces >= 0 ? new long[pts.Count] : null;
            var hasDec = decimalPlaces >= 0 ? new bool[pts.Count] : null;
            IEnumerable<int> gridCheckVerts = used.Count > 0 ? used : Enumerable.Range(0, pts.Count);
            foreach (int vi in gridCheckVerts)
            {
                Vector2d v = pts[vi];
                if (decimalPlaces >= 0)
                {
                    bool okX = ExactMath.IsExactDecimalRounded(v.x, decimalPlaces, out long rkx);
                    bool okY = ExactMath.IsExactDecimalRounded(v.y, decimalPlaces, out long rky);
                    decX[vi] = rkx;
                    decY[vi] = rky;
                    hasDec[vi] = okX && okY;
                    if (!hasDec[vi])
                    {
                        report.Add("NotDecimalGridAligned", $"vertex[{vi}] = ({v.x}, {v.y}) not exact at {decimalPlaces} decimals");
                        if (report.Failures.Count >= 8) break;
                    }
                }
                if (!ExactMath.IsOnSnapGrid(v, gridWidth, decimalPlaces))
                {
                    report.Add("OffSnapGrid", $"vertex[{vi}] = ({v.x}, {v.y}) not on grid centre");
                    if (report.Failures.Count >= 8) break;
                }
            }

            // 2. Zero crossings / collinear overlaps / T-junctions among output subsegments
            var bvh = new SegmentBvh(segs);
            bvh.CheckAllIntersections(report, allowSharedEndpoints: true);

            // 3. Zero SRR critical pixels: no segment passes through the open pixel interior of ANY other subsegment vertex
            if (segs.Count > 0 && subsegVerts.Count > 0)
            {
                double halfW = 0.5000001 * gridWidth;
                foreach (int vi in subsegVerts)
                {
                    Vector2d p = pts[vi];
                    long kx = ExactMath.ExactPixelIndex(p.x, gridWidth, decimalPlaces);
                    long ky = ExactMath.ExactPixelIndex(p.y, gridWidth, decimalPlaces);
                    bvh.QueryBox(p.x - halfW, p.y - halfW, p.x + halfW, p.y + halfW, si =>
                    {
                        var ms = subsegments[segs[si].EdgeId];
                        if (ms.A == vi || ms.B == vi) return;
                        bool crit = (decimalPlaces >= 0 && hasDec[vi] && hasDec[ms.A] && hasDec[ms.B])
                            ? ExactMath.ExactMeetsIntegerPixelInterior(decX[ms.A], decY[ms.A], decX[ms.B], decY[ms.B], decX[vi], decY[vi])
                            : ExactMath.ExactMeetsPixelCentreInterior(segs[si].A, segs[si].B, kx, ky, gridWidth);
                        if (crit)
                        {
                            report.Add("CriticalPixelViolation", $"subseg ({ms.A},{ms.B}) crosses interior of pixel for vertex {vi}");
                        }
                    });
                    if (report.Failures.Count >= 8) break;
                }
            }

            // 4. Input endpoint pixel mapping check (SnapRounding2 keeps endpoints in their own pixel; skip only for wedge)
            if (!skipOriginHalfPixelCheck && inputPoints != null && inputToVertex != null && inputToVertex.Count == inputPoints.Count)
            {
                for (int i = 0; i < inputPoints.Count; ++i)
                {
                    int vi = inputToVertex[i];
                    if (vi < 0 || vi >= pts.Count) continue;
                    long ikx = ExactMath.ExactPixelIndex(inputPoints[i].x, gridWidth, decimalPlaces);
                    long iky = ExactMath.ExactPixelIndex(inputPoints[i].y, gridWidth, decimalPlaces);
                    long okx = ExactMath.ExactPixelIndex(pts[vi].x, gridWidth, decimalPlaces);
                    long oky = ExactMath.ExactPixelIndex(pts[vi].y, gridWidth, decimalPlaces);
                    if (ikx != okx || iky != oky)
                    {
                        report.Add("InputEndpointPixelMoved", $"input[{i}] pixel ({ikx},{iky}) -> ({okx},{oky})");
                        if (report.Failures.Count >= 8) break;
                    }
                }
            }

            return report;
        }

        public static OracleReport VerifyClipper2(IReadOnlyList<GeneralPolygon2d> polygons)
        {
            var report = new OracleReport();
            if (polygons == null)
            {
                report.Add("NullResult", "polygons list is null");
                return report;
            }
            if (polygons.Count == 0) return report;

            var allEdges = new List<Seg2>();
            var sharedVertexCorners = new Dictionary<Vector2d, List<(Vector2d inPt, Vector2d outPt)>>(new PtComparer());
            var outerBoxes = new AxisAlignedBox2d[polygons.Count];
            var holeBoxes = new AxisAlignedBox2d[polygons.Count][];

            for (int pi = 0; pi < polygons.Count; ++pi)
            {
                GeneralPolygon2d gp = polygons[pi];
                if (gp == null || gp.Outer == null)
                {
                    report.Add("NullOuter", $"polygon {pi} outer is null");
                    return report;
                }

                void ValidateRing(Polygon2d ring, bool isHole, int ringId)
                {
                    int n = ring.VertexCount;
                    if (n < 3)
                    {
                        report.Add("TooFewVertices", $"poly {pi} ring {ringId} count={n}");
                        return;
                    }
                    var rverts = ring.Vertices;
                    for (int k = 0; k < n; ++k)
                    {
                        Vector2d v = rverts[k];
                        if (!double.IsFinite(v.x) || !double.IsFinite(v.y))
                        {
                            report.Add("NonFiniteVertex", $"poly {pi} ring {ringId} v[{k}]");
                            return;
                        }
                    }

                    DyadicVal twiceArea = ExactMath.ExactTwiceArea(rverts);
                    if (!isHole && twiceArea.Sign <= 0)
                        report.Add("OuterNotCCW", $"poly {pi} outer signed 2*area <= 0 (sign={twiceArea.Sign})");
                    if (isHole && twiceArea.Sign >= 0)
                        report.Add("HoleNotCW", $"poly {pi} hole signed 2*area >= 0 (sign={twiceArea.Sign})");

                    for (int k = 0; k < n; ++k)
                    {
                        Vector2d prev = rverts[(k + n - 1) % n];
                        Vector2d cur = rverts[k];
                        Vector2d nxt = rverts[(k + 1) % n];
                        if (ExactMath.PointsEqual(cur, nxt))
                        {
                            report.Add("ZeroLengthEdge", $"poly {pi} ring {ringId} v[{k}] == v[{k + 1}]");
                            return;
                        }
                        allEdges.Add(new Seg2(cur, nxt, ringId, k));
                        if (!sharedVertexCorners.TryGetValue(cur, out var list))
                        {
                            list = new List<(Vector2d, Vector2d)>(1);
                            sharedVertexCorners[cur] = list;
                        }
                        list.Add((prev, nxt));
                    }
                }

                ValidateRing(gp.Outer, false, pi * 10000);
                outerBoxes[pi] = gp.Outer.Bounds;
                var holes = gp.Holes;
                holeBoxes[pi] = new AxisAlignedBox2d[holes.Count];
                for (int hi = 0; hi < holes.Count; ++hi)
                {
                    if (holes[hi] == null)
                    {
                        report.Add("NullHole", $"poly {pi} hole {hi} is null");
                        return report;
                    }
                    ValidateRing(holes[hi], true, pi * 10000 + hi + 1);
                    holeBoxes[pi][hi] = holes[hi].Bounds;
                }
            }

            if (!report.Ok) return report;

            // 1. Exact BVH check for ProperCross, CollinearOverlap (incl. adjacent 180° foldback!), and VertexOnSegmentInterior
            new SegmentBvh(allEdges).CheckAllIntersections(report, allowSharedEndpoints: true);

            // 2. Shared vertex topological crossing / bowtie check via exact cyclic chord interleaving
            foreach (var kv in sharedVertexCorners)
            {
                var corners = kv.Value;
                if (corners.Count <= 1) continue;
                Vector2d o = kv.Key;

                bool InOpenCcwArc(Vector2d start, Vector2d end, Vector2d r)
                {
                    int se = ExactMath.ExactOrient(o, start, end);
                    if (se > 0)
                        return ExactMath.ExactOrient(o, start, r) > 0 && ExactMath.ExactOrient(o, r, end) > 0;
                    if (se == 0)
                        return ExactMath.ExactOrient(o, start, r) > 0;
                    return !(ExactMath.ExactOrient(o, end, r) >= 0 && ExactMath.ExactOrient(o, r, start) >= 0);
                }

                // Coincident ray check across all outgoing/incoming corner directions around o
                var rays = new List<Vector2d>(corners.Count * 2);
                for (int i = 0; i < corners.Count; ++i)
                {
                    rays.Add(corners[i].outPt);
                    rays.Add(corners[i].inPt);
                }
                rays.Sort((r1, r2) => ExactCompareCcwAngle(o, r1, r2));
                bool badVertex = false;
                for (int i = 0; i + 1 < rays.Count; ++i)
                {
                    if (ExactCompareCcwAngle(o, rays[i], rays[i + 1]) == 0)
                    {
                        report.Add("VertexPinchCrossing", $"coincident ray / tangent overlap at ({o.x},{o.y})");
                        badVertex = true;
                        break;
                    }
                }
                if (badVertex)
                {
                    if (report.Failures.Count >= 8) break;
                    continue;
                }

                // Cyclic chord interleaving: cj crosses ci at o iff cj.outPt and cj.inPt are on opposite sides of ci arc
                for (int i = 0; i < corners.Count && !badVertex; ++i)
                {
                    var ci = corners[i];
                    for (int j = i + 1; j < corners.Count; ++j)
                    {
                        var cj = corners[j];
                        bool outIn = InOpenCcwArc(ci.outPt, ci.inPt, cj.outPt);
                        bool inIn = InOpenCcwArc(ci.outPt, ci.inPt, cj.inPt);
                        if (outIn != inIn)
                        {
                            report.Add("VertexPinchCrossing", $"bowtie / crossing corners at ({o.x},{o.y})");
                            badVertex = true;
                            break;
                        }
                    }
                }
                if (report.Failures.Count >= 8) break;
            }

            if (!report.Ok) return report;

            // 3. Exact hole containment, disjoint holes, and ResultCount == 1 (zero overlapping polygons)
            int EvaluatePolygonContainment(int polyIdx, ExactRat px, ExactRat py)
            {
                if (!ExactMath.RatInBox(px, py, outerBoxes[polyIdx])) return 0;
                int w = ExactMath.ExactWinding(polygons[polyIdx].Outer.Vertices, px, py);
                if (w == 0) return 0;
                var holes = polygons[polyIdx].Holes;
                for (int hi = 0; hi < holes.Count; ++hi)
                {
                    if (ExactMath.RatInBox(px, py, holeBoxes[polyIdx][hi]))
                        w += ExactMath.ExactWinding(holes[hi].Vertices, px, py);
                }
                return w;
            }

            for (int pi = 0; pi < polygons.Count; ++pi)
            {
                var gp = polygons[pi];
                var holeRings = new IReadOnlyList<Vector2d>[gp.Holes.Count];
                for (int hi = 0; hi < gp.Holes.Count; ++hi)
                    holeRings[hi] = gp.Holes[hi].Vertices;

                if (!ExactMath.FindExactInteriorWitness(gp.Outer.Vertices, +1, holeRings, out var px, out var py))
                {
                    report.Add("UnwitnessablePolygon", $"poly {pi} has no non-degenerate interior slab");
                    continue;
                }

                int totalResultCount = 0;
                for (int pj = 0; pj < polygons.Count; ++pj)
                {
                    totalResultCount += EvaluatePolygonContainment(pj, px, py);
                }
                if (totalResultCount != 1)
                {
                    report.Add("OverlappingResultPolygons", $"poly {pi} witness ResultCount={totalResultCount} != 1");
                }

                // Check each hole is strictly inside Outer_pi and outside sibling holes of poly pi
                for (int hi = 0; hi < gp.Holes.Count; ++hi)
                {
                    if (!ExactMath.FindExactInteriorWitness(gp.Holes[hi].Vertices, -1, null, out var hx, out var hy))
                    {
                        report.Add("UnwitnessableHole", $"poly {pi} hole {hi} has no non-degenerate interior slab");
                        continue;
                    }
                    int outerW = ExactMath.ExactWinding(gp.Outer.Vertices, hx, hy);
                    if (outerW != 1)
                    {
                        report.Add("HoleOutsideOuter", $"poly {pi} hole {hi} witness has Outer winding={outerW}");
                    }
                    for (int h2 = 0; h2 < gp.Holes.Count; ++h2)
                    {
                        if (h2 == hi) continue;
                        if (ExactMath.RatInBox(hx, hy, holeBoxes[pi][h2]))
                        {
                            int hw = ExactMath.ExactWinding(gp.Holes[h2].Vertices, hx, hy);
                            if (hw != 0)
                                report.Add("OverlappingHoles", $"poly {pi} hole {hi} witness inside hole {h2} (w={hw})");
                        }
                    }
                }
                if (report.Failures.Count >= 8) break;
            }

            return report;
        }

        // Exact 2^k bit-identity helpers
        public static bool CheckScaleBitIdentity(TriangulationMesh2 baseMesh, TriangulationMesh2 scaledMesh, double scalePow2)
        {
            if ((baseMesh == null) != (scaledMesh == null)) return false;
            if (baseMesh == null) return true;
            if (baseMesh.Vertices.Count != scaledMesh.Vertices.Count) return false;
            if (baseMesh.Triangles.Count != scaledMesh.Triangles.Count) return false;
            for (int i = 0; i < baseMesh.Vertices.Count; ++i)
            {
                Vector2d vb = baseMesh.Vertices[i], vs = scaledMesh.Vertices[i];
                if (vs.x != vb.x * scalePow2 || vs.y != vb.y * scalePow2) return false;
            }
            for (int i = 0; i < baseMesh.Triangles.Count; ++i)
            {
                Index3i tb = baseMesh.Triangles[i], ts = scaledMesh.Triangles[i];
                if (tb.a != ts.a || tb.b != ts.b || tb.c != ts.c) return false;
            }
            return true;
        }

        public static bool CheckScaleBitIdentity(ConstrainedMesh2 baseMesh, ConstrainedMesh2 scaledMesh, double scalePow2)
        {
            if ((baseMesh == null) != (scaledMesh == null)) return false;
            if (baseMesh == null) return true;
            if (baseMesh.Vertices.Count != scaledMesh.Vertices.Count) return false;
            if (baseMesh.Triangles.Count != scaledMesh.Triangles.Count) return false;
            if (baseMesh.Subsegments.Count != scaledMesh.Subsegments.Count) return false;
            for (int i = 0; i < baseMesh.Vertices.Count; ++i)
            {
                Vector2d vb = baseMesh.Vertices[i], vs = scaledMesh.Vertices[i];
                if (vs.x != vb.x * scalePow2 || vs.y != vb.y * scalePow2) return false;
            }
            for (int i = 0; i < baseMesh.Triangles.Count; ++i)
            {
                Index3i tb = baseMesh.Triangles[i], ts = scaledMesh.Triangles[i];
                if (tb.a != ts.a || tb.b != ts.b || tb.c != ts.c) return false;
            }
            for (int i = 0; i < baseMesh.Subsegments.Count; ++i)
            {
                var sb = baseMesh.Subsegments[i];
                var ss = scaledMesh.Subsegments[i];
                if (sb.A != ss.A || sb.B != ss.B) return false;
            }
            return true;
        }

        public static bool CheckScaleBitIdentity(IReadOnlyList<GeneralPolygon2d> basePolys, IReadOnlyList<GeneralPolygon2d> scaledPolys, double scalePow2)
        {
            if ((basePolys == null) != (scaledPolys == null)) return false;
            if (basePolys == null) return true;
            if (basePolys.Count != scaledPolys.Count) return false;
            for (int i = 0; i < basePolys.Count; ++i)
            {
                var pb = basePolys[i];
                var ps = scaledPolys[i];
                if (pb.Outer.VertexCount != ps.Outer.VertexCount) return false;
                if (pb.Holes.Count != ps.Holes.Count) return false;
                for (int k = 0; k < pb.Outer.VertexCount; ++k)
                {
                    if (ps.Outer[k].x != pb.Outer[k].x * scalePow2 || ps.Outer[k].y != pb.Outer[k].y * scalePow2)
                        return false;
                }
                for (int h = 0; h < pb.Holes.Count; ++h)
                {
                    var hb = pb.Holes[h];
                    var hs = ps.Holes[h];
                    if (hb.VertexCount != hs.VertexCount) return false;
                    for (int k = 0; k < hb.VertexCount; ++k)
                    {
                        if (hs[k].x != hb[k].x * scalePow2 || hs[k].y != hb[k].y * scalePow2)
                            return false;
                    }
                }
            }
            return true;
        }
    }
}
