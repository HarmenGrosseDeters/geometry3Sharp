using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

// Path section: the exact and filtered parameters and heights of points in a panel
namespace gs
{
    public partial class PathSection
    {
        // Exact rational fraction Num / Den with Den > 0 (used on exact fallback and coplanar triangle clipping).
        readonly struct ExactFrac
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den;

            public ExactFrac(BigInteger num, BigInteger den)
            {
                if (den.Sign < 0) {
                    Num = -num;
                    Den = -den;
                } else {
                    Num = num;
                    Den = den;
                }
            }

            public static readonly ExactFrac Zero = new ExactFrac(BigInteger.Zero, BigInteger.One);
            public static readonly ExactFrac One = new ExactFrac(BigInteger.One, BigInteger.One);

            public bool IsZero { get { return Num.IsZero; } }

            public static int Compare(ExactFrac a, ExactFrac b)
            {
                return (a.Num * b.Den).CompareTo(b.Num * a.Den);
            }

            public static bool Equal(ExactFrac a, ExactFrac b)
            {
                return a.Num * b.Den == b.Num * a.Den;
            }

            public static ExactFrac Sub(ExactFrac a, ExactFrac b)
            {
                if (a.Den == b.Den)
                    return new ExactFrac(a.Num - b.Num, a.Den);
                return new ExactFrac(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
            }

            public static ExactFrac Add(ExactFrac a, ExactFrac b)
            {
                if (a.Den == b.Den)
                    return new ExactFrac(a.Num + b.Num, a.Den);
                return new ExactFrac(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            }

            public static ExactFrac Mul(ExactFrac a, ExactFrac b)
            {
                return new ExactFrac(a.Num * b.Num, a.Den * b.Den);
            }

            public static ExactFrac Div(ExactFrac a, ExactFrac b)
            {
                return new ExactFrac(a.Num * b.Den, a.Den * b.Num);
            }

            public static ExactFrac Normalize(ExactFrac f)
            {
                if (f.Num.IsZero) return Zero;
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(f.Num), f.Den);
                return g > BigInteger.One ? new ExactFrac(f.Num / g, f.Den / g) : f;
            }
        }

        // Exact parameter t in [0, 1] along path segment AB with fast error-bounded double approximation.
        struct CurtainParam
        {
            // 0 = exact 0 (A), 1 = exact 1 (B), 2 = exact vertex P0 on line AB (0 < t < 1),
            // 3 = strict edge crossing (P0, P1) with line AB (0 < t < 1), 4 = exact BigInteger fraction (0 < t < 1).
            public byte Kind;
            public Vector2d P0, P1;
            public double Approx;
            public double Err;
            public bool NeedsExact;
            public BigInteger ExactNum;
            public BigInteger ExactDen;

            public static CurtainParam Zero { get { return new CurtainParam { Kind = 0, Approx = 0.0, Err = 0.0 }; } }
            public static CurtainParam One { get { return new CurtainParam { Kind = 1, Approx = 1.0, Err = 0.0 }; } }
        }

        // Exact height h along UpAxis with fast error-bounded double approximation.
        struct CurtainHeight
        {
            // 0 = exact double Approx (Err = 0),
            // 1 = edge crossing height along canonicalized (V0, V1) crossing line AB,
            // 2 = exact BigInteger rational (ExactNum / ExactDen) * 2^ExactExp.
            public byte Kind;
            public Vector3d V0, V1;
            public double Approx;
            public double Err;
            public bool NeedsExact;
            public BigInteger ExactNum;
            public BigInteger ExactDen;
            public int ExactExp;

            public static CurtainHeight FromExactDouble(double h)
            {
                return new CurtainHeight { Kind = 0, Approx = h, Err = 0.0, NeedsExact = false };
            }

            public static CurtainHeight FromExactRational(BigInteger num, BigInteger den, int exp)
            {
                if (den.Sign < 0) { num = -num; den = -den; }
                double val = ExactPoint3.ToDouble(num, den, exp);
                return new CurtainHeight {
                    Kind = 2,
                    Approx = val,
                    Err = 0.0,
                    NeedsExact = false,
                    ExactNum = num,
                    ExactDen = den,
                    ExactExp = exp
                };
            }
        }

        struct PendingSegment
        {
            public int TriangleId;
            public PathSectionSegmentKind Kind;
            public CurtainParam T0, T1;
            public CurtainHeight H0, H1;
            public bool SameT;
            public bool SameH;
        }

        static CurtainParam MakeExactRationalParam(ExactFrac t)
        {
            if (t.IsZero) return CurtainParam.Zero;
            if (t.Num == t.Den) return CurtainParam.One;
            double dbl = ExactPoint3.ToDouble(t.Num, t.Den, 0);
            return new CurtainParam {
                Kind = 4,
                Approx = dbl,
                Err = 0.0,
                NeedsExact = false,
                ExactNum = t.Num,
                ExactDen = t.Den
            };
        }

        static int ClassifyVertexParam(Vector2d V, Vector2d A, Vector2d B)
        {
            if (V.x == A.x && V.y == A.y) return BucketZero;
            if (V.x == B.x && V.y == B.y) return BucketOne;

            bool useX = TerrainProfile.UseXAxis(A, B);
            double ac = useX ? A.x : A.y;
            double bc = useX ? B.x : B.y;
            double vc = useX ? V.x : V.y;
            if (bc > ac) {
                if (vc < ac) return BucketBelow;
                if (vc == ac) return BucketZero;
                if (vc < bc) return BucketInside;
                if (vc == bc) return BucketOne;
                return BucketAbove;
            } else {
                if (vc > ac) return BucketBelow;
                if (vc == ac) return BucketZero;
                if (vc > bc) return BucketInside;
                if (vc == bc) return BucketOne;
                return BucketAbove;
            }
        }

        static int ComparePointsAlongLine(Vector2d pa, Vector2d pb, Vector2d A, Vector2d B)
        {
            bool useX = TerrainProfile.UseXAxis(A, B);
            if (useX)
                return B.x > A.x ? pa.x.CompareTo(pb.x) : pb.x.CompareTo(pa.x);
            return B.y > A.y ? pa.y.CompareTo(pb.y) : pb.y.CompareTo(pa.y);
        }

        static bool WouldUnderflowShift(double val, double minNormalThreshold)
        {
            return val != 0.0 && Math.Abs(val) < minNormalThreshold;
        }

        static CurtainParam MakeVertexParam(Vector2d V, int bucket, Vector2d A, Vector2d B)
        {
            if (bucket == BucketZero) return CurtainParam.Zero;
            if (bucket == BucketOne) return CurtainParam.One;

            bool useX = TerrainProfile.UseXAxis(A, B);
            double ac = useX ? A.x : A.y;
            double bc = useX ? B.x : B.y;
            double vc = useX ? V.x : V.y;

            double maxAbs = Math.Max(Math.Abs(ac), Math.Max(Math.Abs(bc), Math.Abs(vc)));
            double approx;
            bool needsExact;
            double err;
            if (maxAbs == 0.0) {
                approx = 0.5; err = 1.0; needsExact = true;
            } else {
                int maxExp = TerrainProfile.BinaryExponent(maxAbs);
                bool underflowRisk = false;
                if (maxExp > 0) {
                    double threshold = TerrainProfile.ScalePow2(MinNormal, maxExp);
                    underflowRisk = WouldUnderflowShift(ac, threshold) ||
                                    WouldUnderflowShift(bc, threshold) ||
                                    WouldUnderflowShift(vc, threshold);
                }
                if (underflowRisk) {
                    approx = 0.5; err = 1.0; needsExact = true;
                } else {
                    int shift = -maxExp;
                    double aS = TerrainProfile.ScalePow2(ac, shift);
                    double bS = TerrainProfile.ScalePow2(bc, shift);
                    double vS = TerrainProfile.ScalePow2(vc, shift);
                    double num = vS - aS;
                    double den = bS - aS;
                    double magNum = Math.Abs(vS) + Math.Abs(aS);
                    double magDen = Math.Abs(bS) + Math.Abs(aS);
                    approx = num / den;
                    bool ok = TerrainContours.IsFinite(approx) &&
                              Math.Abs(den) > MinNormal * 1e16 &&
                              Math.Abs(num) > 0.0;
                    if (!ok) {
                        approx = 0.5; err = 1.0; needsExact = true;
                    } else {
                        double errNum = 2.0 * EpsUnit * magNum;
                        double errDen = 2.0 * EpsUnit * magDen;
                        double absNum = Math.Abs(num);
                        double absDen = Math.Abs(den);
                        if (errDen >= 0.25 * absDen) {
                            approx = 0.5; err = 1.0; needsExact = true;
                        } else {
                            err = 2.0 * (errNum / absDen + Math.Abs(approx) * errDen / absDen) + 4.0 * EpsUnit;
                            needsExact = (errNum > 2.842170943040401e-14 * absNum) ||
                                         (errDen > 2.842170943040401e-14 * absDen);
                        }
                    }
                }
            }

            return new CurtainParam {
                Kind = 2,
                P0 = V,
                Approx = approx,
                Err = err,
                NeedsExact = needsExact
            };
        }

        // Exact classification of crossing of edge (vA, vB) (strictly opposite sides of AB) against panel [0, 1].
        static void ClassifyAndBuildEdgeCrossing(
            Vector3d vA, int sA, Vector3d vB, int sB,
            Vector2d A, Vector2d B,
            out int bucket, out CurtainParam param, out CurtainHeight height,
            ref long exactFallbacks)
        {
            // Canonicalize edge orientation by (u, v, h) so adjacent triangles execute identical math.
            if (CompareUVH(vA, vB) > 0) {
                Vector3d tv = vA; vA = vB; vB = tv;
                int ts = sA; sA = sB; sB = ts;
            }

            Vector2d p0 = new Vector2d(vA.x, vA.y);
            Vector2d p1 = new Vector2d(vB.x, vB.y);

            int oA = ExactPredicates.Orient2d(p0, p1, A);
            int oB = ExactPredicates.Orient2d(p0, p1, B);

            if (oA == 0) {
                bucket = BucketZero;
                param = CurtainParam.Zero;
                height = EvaluateCollinearEdgeHeightExact(vA, vB, A);
                return;
            }
            if (oB == 0) {
                bucket = BucketOne;
                param = CurtainParam.One;
                height = EvaluateCollinearEdgeHeightExact(vA, vB, B);
                return;
            }

            if ((oA > 0) == (oB > 0)) {
                // Strictly outside [0, 1]: sign(det(p0,p1,A) - det(p0,p1,B)) == sign(det(A,B,p1) - det(A,B,p0)) == sB.
                bucket = (oA * sB < 0) ? BucketBelow : BucketAbove;
                param = default(CurtainParam);
                height = default(CurtainHeight);
                return;
            }

            // Strictly inside (0, 1): oA and oB have opposite signs, so ComputeOrientRatio applies directly.
            bucket = BucketInside;
            double approx, err;
            bool needsExact;
            ComputeOrientRatioFast(p0, p1, A, B, out approx, out err, out needsExact, ref exactFallbacks);
            param = new CurtainParam {
                Kind = 3,
                P0 = p0,
                P1 = p1,
                Approx = approx,
                Err = err,
                NeedsExact = needsExact
            };
            height = BuildEdgeCrossingHeight(vA, vB, A, B, ref exactFallbacks);
        }

        // Fast double filter (TerrainProfile.ComputeOrientRatio) -> zero-allocation certified DoubleWord -> BigInteger fallback.
        // Pre-normalizes by TerrainProfile.BinaryExponent / ScalePow2 so all stages are bit-identical under 2^k scaling,
        // and bails directly to exact BigInteger if extreme mixed exponents (> 2^1022 spread) would subnormal-round on shift.
        static void ComputeOrientRatioFast(
            Vector2d e0, Vector2d e1, Vector2d p0, Vector2d p1,
            out double approx, out double err, out bool needsExact,
            ref long exactFallbacks)
        {
            double maxAbs = Math.Max(
                Math.Max(Math.Max(Math.Abs(e0.x), Math.Abs(e0.y)), Math.Max(Math.Abs(e1.x), Math.Abs(e1.y))),
                Math.Max(Math.Max(Math.Abs(p0.x), Math.Abs(p0.y)), Math.Max(Math.Abs(p1.x), Math.Abs(p1.y))));
            if (maxAbs == 0.0) {
                approx = 0.5; err = 1.0; needsExact = true;
                exactFallbacks++;
                return;
            }

            int maxExp = TerrainProfile.BinaryExponent(maxAbs);
            if (maxExp > 0) {
                double threshold = TerrainProfile.ScalePow2(MinNormal, maxExp);
                if (WouldUnderflowShift(e0.x, threshold) || WouldUnderflowShift(e0.y, threshold) ||
                    WouldUnderflowShift(e1.x, threshold) || WouldUnderflowShift(e1.y, threshold) ||
                    WouldUnderflowShift(p0.x, threshold) || WouldUnderflowShift(p0.y, threshold) ||
                    WouldUnderflowShift(p1.x, threshold) || WouldUnderflowShift(p1.y, threshold)) {
                    approx = 0.5; err = 1.0; needsExact = true;
                    exactFallbacks++;
                    return;
                }
            }

            TerrainProfile.ComputeOrientRatio(e0, e1, p0, p1, out approx, out err, out needsExact);
            if (!needsExact) return;

            int shift = -maxExp;
            double e0x = TerrainProfile.ScalePow2(e0.x, shift), e0y = TerrainProfile.ScalePow2(e0.y, shift);
            double e1x = TerrainProfile.ScalePow2(e1.x, shift), e1y = TerrainProfile.ScalePow2(e1.y, shift);
            double p0x = TerrainProfile.ScalePow2(p0.x, shift), p0y = TerrainProfile.ScalePow2(p0.y, shift);
            double p1x = TerrainProfile.ScalePow2(p1.x, shift), p1y = TerrainProfile.ScalePow2(p1.y, shift);

            DoubleWord dx = DoubleWord.Diff(e1x, e0x);
            DoubleWord dy = DoubleWord.Diff(e1y, e0y);
            DoubleWord dA = (dx * DoubleWord.Diff(p0y, e0y) - dy * DoubleWord.Diff(p0x, e0x)).Abs;
            DoubleWord dB = (dx * DoubleWord.Diff(p1y, e0y) - dy * DoubleWord.Diff(p1x, e0x)).Abs;
            DoubleWord ratio = DoubleWord.Div(dA, dA + dB);
            if (ratio.IsValid && ratio.Hi >= 0.0 && ratio.Hi <= 1.0) {
                double dwErr = Math.Abs(ratio.Lo) + ratio.Err + EpsUnit;
                if (dwErr <= 8.0 * EpsUnit) {
                    approx = ratio.Hi;
                    err = dwErr;
                    needsExact = false;
                    return;
                }
            }
            exactFallbacks++;
        }

        static CurtainHeight BuildEdgeCrossingHeight(
            Vector3d v0, Vector3d v1, Vector2d A, Vector2d B,
            ref long exactFallbacks)
        {
            if (v0.z == v1.z)
                return CurtainHeight.FromExactDouble(v0.z);

            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            double sApprox, sErr;
            bool sNeedsExact;
            ComputeOrientRatioFast(A, B, p0, p1, out sApprox, out sErr, out sNeedsExact, ref exactFallbacks);

            double s;
            double hErr;
            if (sNeedsExact) {
                BigInteger num, den;
                TerrainProfile.ExactOrientRatio(A, B, p0, p1, out num, out den);
                s = ExactPoint3.ToDouble(num, den, 0);
                sErr = EpsUnit;
            } else {
                s = sApprox;
            }

            double hApprox = TerrainProfile.LerpSafe(v0.z, v1.z, s);
            double maxH = Math.Max(Math.Abs(v0.z), Math.Abs(v1.z));
            double spanH = Math.Abs(v1.z - v0.z);
            if (!TerrainContours.IsFinite(spanH)) spanH = 2.0 * maxH;
            hErr = sErr * spanH + 8.0 * EpsUnit * maxH;
            bool hNeedsExact = !TerrainContours.IsFinite(hApprox) || !TerrainContours.IsFinite(hErr) || maxH < 1e-290;

            return new CurtainHeight {
                Kind = 1,
                V0 = v0,
                V1 = v1,
                Approx = hApprox,
                Err = hErr,
                NeedsExact = hNeedsExact
            };
        }

        // Exact rational height along a canonicalized edge (va, vb) at a collinear plan point P (A or B).
        static CurtainHeight EvaluateCollinearEdgeHeightExact(Vector3d va, Vector3d vb, Vector2d P)
        {
            if (CompareUVH(va, vb) > 0) {
                Vector3d tmp = va; va = vb; vb = tmp;
            }
            if (va.z == vb.z)
                return CurtainHeight.FromExactDouble(va.z);

            Vector2d pa = new Vector2d(va.x, va.y);
            Vector2d pb = new Vector2d(vb.x, vb.y);
            bool useX = TerrainProfile.UseXAxis(pa, pb);
            double ac = useX ? pa.x : pa.y;
            double bc = useX ? pb.x : pb.y;
            double pc = useX ? P.x : P.y;

            int cExp = int.MaxValue;
            TerrainProfile.AccumMinExp(ac, ref cExp);
            TerrainProfile.AccumMinExp(bc, ref cExp);
            TerrainProfile.AccumMinExp(pc, ref cExp);
            if (cExp == int.MaxValue) cExp = 0;

            BigInteger ai = TerrainProfile.ScaledInt(ac, cExp);
            BigInteger bi = TerrainProfile.ScaledInt(bc, cExp);
            BigInteger pi = TerrainProfile.ScaledInt(pc, cExp);
            BigInteger sNum = pi - ai;
            BigInteger sDen = bi - ai;
            if (sDen.Sign < 0) { sNum = -sNum; sDen = -sDen; }

            int hExp = int.MaxValue;
            TerrainProfile.AccumMinExp(va.z, ref hExp);
            TerrainProfile.AccumMinExp(vb.z, ref hExp);
            if (hExp == int.MaxValue) hExp = 0;

            BigInteger h0i = TerrainProfile.ScaledInt(va.z, hExp);
            BigInteger h1i = TerrainProfile.ScaledInt(vb.z, hExp);
            BigInteger hNum = h0i * sDen + (h1i - h0i) * sNum;
            return CurtainHeight.FromExactRational(hNum, sDen, hExp);
        }

        // Exact rational height of non-vertical triangle (v0, v1, v2) above plan point P (A or B).
        // Vertices and shared edges are handled identically across incident triangles (including T-junctions).
        static CurtainHeight EvaluateTriangleHeightAtPointExact(Vector3d v0, Vector3d v1, Vector3d v2, Vector2d P)
        {
            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            Vector2d p2 = new Vector2d(v2.x, v2.y);

            if (P.x == p0.x && P.y == p0.y) return CurtainHeight.FromExactDouble(v0.z);
            if (P.x == p1.x && P.y == p1.y) return CurtainHeight.FromExactDouble(v1.z);
            if (P.x == p2.x && P.y == p2.y) return CurtainHeight.FromExactDouble(v2.z);

            if (v0.z == v1.z && v1.z == v2.z)
                return CurtainHeight.FromExactDouble(v0.z);

            if (ExactPredicates.Orient2d(p0, p1, P) == 0)
                return EvaluateCollinearEdgeHeightExact(v0, v1, P);
            if (ExactPredicates.Orient2d(p1, p2, P) == 0)
                return EvaluateCollinearEdgeHeightExact(v1, v2, P);
            if (ExactPredicates.Orient2d(p2, p0, P) == 0)
                return EvaluateCollinearEdgeHeightExact(v2, v0, P);

            // Exact BigInteger barycentric height: h(P) = (h0 * w0 + h1 * w1 + h2 * w2) / det * 2^hExp.
            int cExp = int.MaxValue;
            TerrainProfile.AccumMinExp(p0.x, ref cExp); TerrainProfile.AccumMinExp(p0.y, ref cExp);
            TerrainProfile.AccumMinExp(p1.x, ref cExp); TerrainProfile.AccumMinExp(p1.y, ref cExp);
            TerrainProfile.AccumMinExp(p2.x, ref cExp); TerrainProfile.AccumMinExp(p2.y, ref cExp);
            TerrainProfile.AccumMinExp(P.x, ref cExp); TerrainProfile.AccumMinExp(P.y, ref cExp);
            if (cExp == int.MaxValue) cExp = 0;

            BigInteger x0 = TerrainProfile.ScaledInt(p0.x, cExp), y0 = TerrainProfile.ScaledInt(p0.y, cExp);
            BigInteger x1 = TerrainProfile.ScaledInt(p1.x, cExp), y1 = TerrainProfile.ScaledInt(p1.y, cExp);
            BigInteger x2 = TerrainProfile.ScaledInt(p2.x, cExp), y2 = TerrainProfile.ScaledInt(p2.y, cExp);
            BigInteger px = TerrainProfile.ScaledInt(P.x, cExp), py = TerrainProfile.ScaledInt(P.y, cExp);

            BigInteger e1x = x1 - x0, e1y = y1 - y0;
            BigInteger e2x = x2 - x0, e2y = y2 - y0;
            BigInteger dpx = px - x0, dpy = py - y0;

            BigInteger det = e1x * e2y - e1y * e2x;
            BigInteger w1 = dpx * e2y - dpy * e2x;
            BigInteger w2 = e1x * dpy - e1y * dpx;
            BigInteger w0 = det - w1 - w2;

            int hExp = int.MaxValue;
            TerrainProfile.AccumMinExp(v0.z, ref hExp);
            TerrainProfile.AccumMinExp(v1.z, ref hExp);
            TerrainProfile.AccumMinExp(v2.z, ref hExp);
            if (hExp == int.MaxValue) hExp = 0;

            BigInteger h0i = TerrainProfile.ScaledInt(v0.z, hExp);
            BigInteger h1i = TerrainProfile.ScaledInt(v1.z, hExp);
            BigInteger h2i = TerrainProfile.ScaledInt(v2.z, hExp);

            BigInteger hNum = h0i * w0 + h1i * w1 + h2i * w2;
            return CurtainHeight.FromExactRational(hNum, det, hExp);
        }

        static int ComparePending(PendingSegment x, PendingSegment y, Vector2d A, Vector2d B)
        {
            int c = CompareParam(x.T0, y.T0, A, B);
            if (c != 0) return c;
            c = CompareParam(x.T1, y.T1, A, B);
            if (c != 0) return c;
            c = CompareHeight(x.H0, y.H0, A, B);
            if (c != 0) return c;
            c = CompareHeight(x.H1, y.H1, A, B);
            if (c != 0) return c;
            c = ((int)x.Kind).CompareTo((int)y.Kind);
            if (c != 0) return c;
            return x.TriangleId.CompareTo(y.TriangleId);
        }

        static int CompareParam(CurtainParam x, CurtainParam y, Vector2d A, Vector2d B)
        {
            if (x.Kind == 0) return y.Kind == 0 ? 0 : -1;
            if (y.Kind == 0) return 1;
            if (x.Kind == 1) return y.Kind == 1 ? 0 : 1;
            if (y.Kind == 1) return -1;

            if (x.Kind == 2 && y.Kind == 2) {
                if (x.P0.x == y.P0.x && x.P0.y == y.P0.y) return 0;
                return ComparePointsAlongLine(x.P0, y.P0, A, B);
            }

            if (x.Kind == 3 && y.Kind == 3 &&
                x.P0.x == y.P0.x && x.P0.y == y.P0.y &&
                x.P1.x == y.P1.x && x.P1.y == y.P1.y)
                return 0;

            double diff = x.Approx - y.Approx;
            double bound = x.Err + y.Err;
            if (TerrainContours.IsFinite(diff) && TerrainContours.IsFinite(bound) && Math.Abs(diff) > bound)
                return diff < 0.0 ? -1 : 1;

            BigInteger xn, xd, yn, yd;
            ExactParamFraction(x, A, B, out xn, out xd);
            ExactParamFraction(y, A, B, out yn, out yd);
            return (xn * yd).CompareTo(yn * xd);
        }

        static void ExactParamFraction(CurtainParam p, Vector2d A, Vector2d B, out BigInteger num, out BigInteger den)
        {
            if (p.Kind == 0) { num = BigInteger.Zero; den = BigInteger.One; return; }
            if (p.Kind == 1) { num = BigInteger.One; den = BigInteger.One; return; }
            if (p.Kind == 4) { num = p.ExactNum; den = p.ExactDen; return; }

            if (p.Kind == 2) {
                bool useX = TerrainProfile.UseXAxis(A, B);
                double ac = useX ? A.x : A.y;
                double bc = useX ? B.x : B.y;
                double vc = useX ? p.P0.x : p.P0.y;
                int minExp = int.MaxValue;
                TerrainProfile.AccumMinExp(ac, ref minExp);
                TerrainProfile.AccumMinExp(bc, ref minExp);
                TerrainProfile.AccumMinExp(vc, ref minExp);
                if (minExp == int.MaxValue) minExp = 0;
                BigInteger ai = TerrainProfile.ScaledInt(ac, minExp);
                BigInteger bi = TerrainProfile.ScaledInt(bc, minExp);
                BigInteger vi = TerrainProfile.ScaledInt(vc, minExp);
                num = vi - ai;
                den = bi - ai;
                if (den.Sign < 0) { num = -num; den = -den; }
                return;
            }

            TerrainProfile.ExactOrientRatio(p.P0, p.P1, A, B, out num, out den);
        }

        static double ResolveDoubleParam(CurtainParam p, Vector2d A, Vector2d B, out bool isExact)
        {
            if (p.Kind == 0) { isExact = true; return 0.0; }
            if (p.Kind == 1) { isExact = true; return 1.0; }
            if (p.Kind == 4) { isExact = true; return p.Approx; }
            if (!p.NeedsExact) { isExact = false; return p.Approx; }
            isExact = true;
            return ResolveExactDoubleParam(p, A, B);
        }

        static double ResolveExactDoubleParam(CurtainParam p, Vector2d A, Vector2d B)
        {
            if (p.Kind == 0) return 0.0;
            if (p.Kind == 1) return 1.0;
            if (p.Kind == 4) return p.Approx;
            BigInteger num, den;
            ExactParamFraction(p, A, B, out num, out den);
            return ExactPoint3.ToDouble(num, den, 0);
        }

        static int CompareHeight(CurtainHeight x, CurtainHeight y, Vector2d A, Vector2d B)
        {
            if (x.Kind == 0 && y.Kind == 0)
                return x.Approx.CompareTo(y.Approx);

            if (x.Kind == 1 && y.Kind == 1 &&
                x.V0 == y.V0 && x.V1 == y.V1)
                return 0;

            if (!x.NeedsExact && !y.NeedsExact) {
                double diff = x.Approx - y.Approx;
                double bound = x.Err + y.Err;
                if (TerrainContours.IsFinite(diff) && Math.Abs(diff) > bound)
                    return diff < 0.0 ? -1 : 1;
            }

            BigInteger xn, xd, yn, yd;
            int xe, ye;
            ExactHeightFraction(x, A, B, out xn, out xd, out xe);
            ExactHeightFraction(y, A, B, out yn, out yd, out ye);

            int sx = xn.Sign;
            int sy = yn.Sign;
            if (sx != sy) return sx.CompareTo(sy);
            if (sx == 0) return 0;

            // Both xe and ye are IEEE-754 double binary exponents in [-1074, 971], so |xe - ye| <= 2045.
            int minExp = xe < ye ? xe : ye;
            BigInteger lhs = (xe > minExp ? (xn << (xe - minExp)) : xn) * yd;
            BigInteger rhs = (ye > minExp ? (yn << (ye - minExp)) : yn) * xd;
            return lhs.CompareTo(rhs);
        }

        static void ExactHeightFraction(
            CurtainHeight h, Vector2d A, Vector2d B,
            out BigInteger num, out BigInteger den, out int exp)
        {
            if (h.Kind == 2) {
                num = h.ExactNum;
                den = h.ExactDen;
                exp = h.ExactExp;
                return;
            }
            if (h.Kind == 0) {
                if (h.Approx == 0.0) {
                    num = BigInteger.Zero; den = BigInteger.One; exp = 0;
                    return;
                }
                int minExp = int.MaxValue;
                TerrainProfile.AccumMinExp(h.Approx, ref minExp);
                num = TerrainProfile.ScaledInt(h.Approx, minExp);
                den = BigInteger.One;
                exp = minExp;
                return;
            }

            // Kind 1: edge crossing along canonicalized (V0, V1) crossing line AB.
            Vector2d p0 = new Vector2d(h.V0.x, h.V0.y);
            Vector2d p1 = new Vector2d(h.V1.x, h.V1.y);
            BigInteger sNum, sDen;
            TerrainProfile.ExactOrientRatio(A, B, p0, p1, out sNum, out sDen);

            int hExp = int.MaxValue;
            TerrainProfile.AccumMinExp(h.V0.z, ref hExp);
            TerrainProfile.AccumMinExp(h.V1.z, ref hExp);
            if (hExp == int.MaxValue) hExp = 0;

            BigInteger h0i = TerrainProfile.ScaledInt(h.V0.z, hExp);
            BigInteger h1i = TerrainProfile.ScaledInt(h.V1.z, hExp);
            num = h0i * sDen + (h1i - h0i) * sNum;
            den = sDen;
            exp = hExp;
        }

        static double ResolveDoubleHeight(CurtainHeight h, Vector2d A, Vector2d B, out bool isExact)
        {
            if (h.Kind == 0 || h.Kind == 2) { isExact = true; return h.Approx; }
            if (!h.NeedsExact) { isExact = false; return h.Approx; }
            isExact = true;
            return ResolveExactDoubleHeight(h, A, B);
        }

        static double ResolveExactDoubleHeight(CurtainHeight h, Vector2d A, Vector2d B)
        {
            if (h.Kind == 0 || h.Kind == 2) return h.Approx;
            BigInteger num, den;
            int exp;
            ExactHeightFraction(h, A, B, out num, out den, out exp);
            return ExactPoint3.ToDouble(num, den, exp);
        }
    }
}
