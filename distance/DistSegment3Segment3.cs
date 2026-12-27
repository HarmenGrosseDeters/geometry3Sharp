using System;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Experimental: the class may change. Minimum Euclidean distance and closest points between two 3D line segments
    /// (<see cref="Segment3d"/>). Handles skew, crossing, touching, parallel, collinear, zero-length, and nearly parallel
    /// segments, as well as large map/UTM offsets and extreme coordinate scales without quadratic-form cancellation.
    /// Segments within 1e-8 rad count as parallel: a crossing between their ends is then not found, and the distance
    /// can be too large by up to about 1e-8 times the length.
    /// </summary>
    [Experimental("G3EXP004")]
    public class DistSegment3Segment3
    {
        Segment3d segment0;

        /// <summary>First 3D segment. Setting this resets the cached <see cref="DistanceSquared"/>.</summary>
        public Segment3d Segment1
        {
            get { return segment0; }
            set { segment0 = value; DistanceSquared = -1.0; }
        }

        Segment3d segment1;

        /// <summary>Second 3D segment. Setting this resets the cached <see cref="DistanceSquared"/>.</summary>
        public Segment3d Segment2
        {
            get { return segment1; }
            set { segment1 = value; DistanceSquared = -1.0; }
        }

        /// <summary>Cached squared minimum distance, or -1 before <see cref="Compute"/> / <see cref="GetSquared"/>.</summary>
        public double DistanceSquared = -1.0;

        /// <summary>Closest point on <see cref="Segment1"/> after <see cref="Compute"/>.</summary>
        public Vector3d Segment1Closest;

        /// <summary>Closest point on <see cref="Segment2"/> after <see cref="Compute"/>.</summary>
        public Vector3d Segment2Closest;

        /// <summary>Parameter on <see cref="Segment1"/> in [-Extent, +Extent] such that <see cref="Segment1Closest"/> = Center + param * Direction.</summary>
        public double Segment1Parameter;

        /// <summary>Parameter on <see cref="Segment2"/> in [-Extent, +Extent] such that <see cref="Segment2Closest"/> = Center + param * Direction.</summary>
        public double Segment2Parameter;

        /// <summary>Create a distance query between <paramref name="Segment1"/> and <paramref name="Segment2"/>.</summary>
        public DistSegment3Segment3(Segment3d Segment1, Segment3d Segment2)
        {
            this.segment0 = Segment1;
            this.segment1 = Segment2;
        }

        /// <summary>Convenience helper returning the Euclidean distance between two 3D segments.</summary>
        public static double MinDistance(Segment3d Segment1, Segment3d Segment2)
        {
            return new DistSegment3Segment3(Segment1, Segment2).Get();
        }

        /// <summary>Compute the distance and closest points and return this instance for chaining.</summary>
        public DistSegment3Segment3 Compute()
        {
            GetSquared();
            return this;
        }

        /// <summary>Return the Euclidean minimum distance between the two segments (computes if needed).</summary>
        public double Get()
        {
            return Math.Sqrt(GetSquared());
        }

        /// <summary>Return the squared minimum distance between the two segments (computes if needed).</summary>
        public double GetSquared()
        {
            if (DistanceSquared >= 0.0)
                return DistanceSquared;

            if (!IsSegmentFinite(segment0) || !IsSegmentFinite(segment1)) {
                Segment1Parameter = double.NaN;
                Segment2Parameter = double.NaN;
                Segment1Closest = new Vector3d(double.NaN, double.NaN, double.NaN);
                Segment2Closest = new Vector3d(double.NaN, double.NaN, double.NaN);
                DistanceSquared = double.NaN;
                return DistanceSquared;
            }

            // Subtract centers first so large shared offsets (eg UTM map coordinates) cancel cleanly.
            Vector3d diff = segment0.Center - segment1.Center;
            if (!diff.IsFinite) {
                // Extreme opposite signs can overflow c0 - c1; scale centers before subtracting.
                int cExp = ExtractExponent(MaxAbs(segment0.Center, segment1.Center));
                Vector3d c0s = ScaleByPow2(segment0.Center, -cExp);
                Vector3d c1s = ScaleByPow2(segment1.Center, -cExp);
                return SolveScaled(c0s - c1s, cExp);
            }

            return SolveScaled(diff, 0);
        }

        double SolveScaled(Vector3d rawDiff, int preExp)
        {
            bool deg0 = !TryNormalizeDirection(segment0.Direction, segment0.Extent, out Vector3d d0, out double dirLen0);
            bool deg1 = !TryNormalizeDirection(segment1.Direction, segment1.Extent, out Vector3d d1, out double dirLen1);

            double e0Orig = deg0 ? 0.0 : (dirLen0 == 1.0 ? segment0.Extent : segment0.Extent * dirLen0);
            double e1Orig = deg1 ? 0.0 : (dirLen1 == 1.0 ? segment1.Extent : segment1.Extent * dirLen1);

            double e0Pre = preExp == 0 ? e0Orig : ScaleByPow2(e0Orig, -preExp);
            double e1Pre = preExp == 0 ? e1Orig : ScaleByPow2(e1Orig, -preExp);

            double maxMag = Math.Max(MaxAbs(rawDiff), Math.Max(e0Pre, e1Pre));
            if (maxMag == 0.0) {
                Segment1Parameter = 0.0;
                Segment2Parameter = 0.0;
                Segment1Closest = segment0.Center;
                Segment2Closest = segment1.Center;
                DistanceSquared = 0.0;
                return 0.0;
            }

            // Normalize problem geometry by an exact power of two so maxMag is in [1, 2).
            // This eliminates intermediate overflow/underflow and keeps 2^k scaling bit-identical.
            int localExp = ExtractExponent(maxMag);
            int totalExp = preExp + localExp;
            Vector3d diff = ScaleByPow2(rawDiff, -localExp);
            double e0 = ScaleByPow2(e0Pre, -localExp);
            double e1 = ScaleByPow2(e1Pre, -localExp);

            double s0, s1, sqrDist;

            if (deg0 && deg1) {
                s0 = 0.0;
                s1 = 0.0;
                sqrDist = diff.LengthSquared;
            } else if (deg0) {
                s0 = 0.0;
                s1 = Clamp(d1.Dot(diff), -e1, e1);
                sqrDist = (diff - s1 * d1).LengthSquared;
            } else if (deg1) {
                s1 = 0.0;
                s0 = Clamp(-d0.Dot(diff), -e0, e0);
                sqrDist = (diff + s0 * d0).LengthSquared;
            } else {
                // Compensated cross product keeps relative precision even for angles down to ~1e-8 rad.
                Vector3d n = CrossCompensated(d0, d1);
                double n2 = n.LengthSquared;

                if (n2 >= NearParallelDistance.MinSinSquared) {
                    Vector3d w = -diff; // c1 - c0
                    double t0 = CrossCompensated(w, d1).Dot(n) / n2;
                    double t1 = CrossCompensated(w, d0).Dot(n) / n2;

                    if (MathUtil.IsFinite(t0) && MathUtil.IsFinite(t1) &&
                        t0 >= -e0 && t0 <= e0 && t1 >= -e1 && t1 <= e1) {
                        // Refine longitudinal coupling at small angles so P0(s0) - P1(s1) stays orthogonal to both lines.
                        if (n2 < NearParallelDistance.SmallDetThreshold) {
                            double curD2 = (diff + t0 * d0 - t1 * d1).LengthSquared;
                            double t1Ref = Clamp(d1.Dot(diff + t0 * d0), -e1, e1);
                            double refD2 = (diff + t0 * d0 - t1Ref * d1).LengthSquared;
                            if (refD2 < curD2) {
                                t1 = t1Ref;
                                curD2 = refD2;
                            }
                            double t0Ref = Clamp(-d0.Dot(diff - t1 * d1), -e0, e0);
                            if ((diff + t0Ref * d0 - t1 * d1).LengthSquared < curD2)
                                t0 = t0Ref;
                        }

                        s0 = t0;
                        s1 = t1;
                        double wn = w.Dot(n);
                        sqrDist = wn * wn / n2;
                    } else {
                        EvaluateBoundaryEdges(diff, d0, e0, d1, e1, out s0, out s1, out sqrDist);
                    }
                } else {
                    // Parallel or ultra-near-parallel (angle < 1e-8 rad):
                    // Start from the symmetric overlap midpoint (preserving symmetry for true parallel pairs),
                    // then check all four boundary edges so long converging pairs (eg 1e-9 rad over 1e5 length)
                    // still find their true closer-endpoint minimum.
                    double a01 = -d0.Dot(d1);
                    double sign = (a01 > 0.0) ? -1.0 : 1.0;
                    double b0 = diff.Dot(d0);
                    double b1 = -diff.Dot(d1);
                    double b0Avr = 0.5 * (b0 - sign * b1);
                    double e0pe1 = e0 + e1;
                    double lambda = Clamp(-b0Avr, -e0pe1, e0pe1);
                    s1 = Clamp(-sign * lambda * (e1 / e0pe1), -e1, e1);
                    s0 = Clamp(lambda + sign * s1, -e0, e0);
                    sqrDist = (diff + s0 * d0 - s1 * d1).LengthSquared;

                    EvaluateBoundaryEdges(diff, d0, e0, d1, e1, out double bs0, out double bs1, out double bSqr);
                    if (bSqr < sqrDist) {
                        s0 = bs0;
                        s1 = bs1;
                        sqrDist = bSqr;
                    }
                }
            }

            if (sqrDist < 0.0)
                sqrDist = 0.0;

            // Unscale parameters and squared distance by exact powers of two.
            double outS0 = deg0 ? 0.0 : ScaleByPow2(s0, totalExp);
            double outS1 = deg1 ? 0.0 : ScaleByPow2(s1, totalExp);
            if (!deg0 && dirLen0 != 1.0)
                outS0 = Clamp(outS0 / dirLen0, -segment0.Extent, segment0.Extent);
            else if (!deg0)
                outS0 = Clamp(outS0, -segment0.Extent, segment0.Extent);

            if (!deg1 && dirLen1 != 1.0)
                outS1 = Clamp(outS1 / dirLen1, -segment1.Extent, segment1.Extent);
            else if (!deg1)
                outS1 = Clamp(outS1, -segment1.Extent, segment1.Extent);

            Segment1Parameter = outS0;
            Segment2Parameter = outS1;
            Segment1Closest = segment0.Center + outS0 * segment0.Direction;
            Segment2Closest = segment1.Center + outS1 * segment1.Direction;
            DistanceSquared = ScaleByPow2(sqrDist, 2 * totalExp);
            return DistanceSquared;
        }

        static void EvaluateBoundaryEdges(
            Vector3d diff, Vector3d d0, double e0, Vector3d d1, double e1,
            out double bestS0, out double bestS1, out double bestSqr)
        {
            bestS0 = 0.0;
            bestS1 = 0.0;
            bestSqr = double.PositiveInfinity;

            // Candidate 1 & 2: fix s0 at -e0 and +e0, minimize over s1 in [-e1, e1].
            CandidateFixS0(diff, d0, -e0, d1, e1, ref bestS0, ref bestS1, ref bestSqr);
            CandidateFixS0(diff, d0, e0, d1, e1, ref bestS0, ref bestS1, ref bestSqr);

            // Candidate 3 & 4: fix s1 at -e1 and +e1, minimize over s0 in [-e0, e0].
            CandidateFixS1(diff, d0, e0, d1, -e1, ref bestS0, ref bestS1, ref bestSqr);
            CandidateFixS1(diff, d0, e0, d1, e1, ref bestS0, ref bestS1, ref bestSqr);
        }

        static void CandidateFixS0(
            Vector3d diff, Vector3d d0, double s0, Vector3d d1, double e1,
            ref double bestS0, ref double bestS1, ref double bestSqr)
        {
            Vector3d r = diff + s0 * d0;
            double s1 = Clamp(d1.Dot(r), -e1, e1);
            double d2 = (r - s1 * d1).LengthSquared;
            if (d2 < bestSqr) {
                bestSqr = d2;
                bestS0 = s0;
                bestS1 = s1;
            }
        }

        static void CandidateFixS1(
            Vector3d diff, Vector3d d0, double e0, Vector3d d1, double s1,
            ref double bestS0, ref double bestS1, ref double bestSqr)
        {
            Vector3d r = diff - s1 * d1;
            double s0 = Clamp(-d0.Dot(r), -e0, e0);
            double d2 = (r + s0 * d0).LengthSquared;
            if (d2 < bestSqr) {
                bestSqr = d2;
                bestS0 = s0;
                bestS1 = s1;
            }
        }

        static bool TryNormalizeDirection(Vector3d dir, double extent, out Vector3d unitDir, out double dirLen)
        {
            if (!(extent > 0.0)) {
                unitDir = Vector3d.Zero;
                dirLen = 0.0;
                return false;
            }
            double maxC = MaxAbs(dir);
            if (maxC == 0.0) {
                unitDir = Vector3d.Zero;
                dirLen = 0.0;
                return false;
            }
            double lenSq = dir.LengthSquared;
            if (Math.Abs(lenSq - 1.0) <= 1e-14) {
                unitDir = dir;
                dirLen = 1.0;
                return true;
            }
            int exp = ExtractExponent(maxC);
            Vector3d scaled = ScaleByPow2(dir, -exp);
            double scaledLen = scaled.Length;
            unitDir = scaled / scaledLen;
            dirLen = ScaleByPow2(scaledLen, exp);
            return true;
        }

        static bool IsSegmentFinite(Segment3d s)
        {
            return s.Center.IsFinite && s.Direction.IsFinite && MathUtil.IsFinite(s.Extent);
        }

        static double Clamp(double v, double lo, double hi)
        {
            if (v < lo) return lo;
            if (v > hi) return hi;
            return v;
        }

        static double MaxAbs(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static double MaxAbs(Vector3d a, Vector3d b)
        {
            return Math.Max(MaxAbs(a), MaxAbs(b));
        }

        static Vector3d CrossCompensated(Vector3d a, Vector3d b)
        {
            return new Vector3d(
                DiffProd(a.y, b.z, a.z, b.y),
                DiffProd(a.z, b.x, a.x, b.z),
                DiffProd(a.x, b.y, a.y, b.x));
        }

        // Dekker compensated a*b - c*d (netstandard2.0 compatible, no FMA required).
        const double Splitter = 134217729.0; // 2^27 + 1

        static double DiffProd(double a, double b, double c, double d)
        {
            double p = a * b, pe = ProdError(a, b, p);
            double q = c * d, qe = ProdError(c, d, q);
            return (p - q) + (pe - qe);
        }

        static double ProdError(double a, double b, double product)
        {
            double t = Splitter * a, ahi = t - (t - a), alo = a - ahi;
            double u = Splitter * b, bhi = u - (u - b), blo = b - bhi;
            return alo * blo - (product - ahi * bhi - alo * bhi - ahi * blo);
        }

        static int ExtractExponent(double positiveFinite)
        {
            long bits = BitConverter.DoubleToInt64Bits(positiveFinite);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased == 0) {
                // Subnormal: normalize by multiplying by 2^54.
                double norm = positiveFinite * 18014398509481984.0;
                long nbits = BitConverter.DoubleToInt64Bits(norm);
                return (int)((nbits >> 52) & 0x7FFL) - 1023 - 54;
            }
            return biased - 1023;
        }

        static double ScaleByPow2(double v, int exp)
        {
            if (v == 0.0 || exp == 0 || !MathUtil.IsFinite(v))
                return v;
            while (exp > 1023) {
                v *= Pow2(1023);
                exp -= 1023;
            }
            while (exp < -1022) {
                v *= Pow2(-1022);
                exp += 1022;
            }
            return v * Pow2(exp);
        }

        static Vector3d ScaleByPow2(Vector3d v, int exp)
        {
            if (exp == 0)
                return v;
            return new Vector3d(ScaleByPow2(v.x, exp), ScaleByPow2(v.y, exp), ScaleByPow2(v.z, exp));
        }

        static double Pow2(int exp)
        {
            return BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }
    }
}
