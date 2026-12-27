// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using g3.CoreMathPort;

namespace g3
{
    /// <summary> Knot spacing parameterization for <see cref="CatmullRomCurve3"/>. </summary>
    public enum CatmullRomParameterization
    {
        /// <summary> Uniform knot spacing (alpha = 0). </summary>
        Uniform = 0,
        /// <summary> Centripetal knot spacing (alpha = 0.5, cusp- and loop-free per Yuksel et al. 2011). </summary>
        Centripetal = 1,
        /// <summary> Chordal knot spacing (alpha = 1). </summary>
        Chordal = 2
    }

    /// <summary>
    /// Interpolating 3D Catmull-Rom spline supporting open curves and closed loops (including 2-point loops).
    /// Each segment is derived from Barry-Goldman pyramidal interpolation using local relative edge deltas
    /// with power-of-two exponent tracking (no absolute phantom-point synthesis), preventing overflow and underflow
    /// at extreme coordinates (e.g. 1e308, 2^540, 2^-540) and extreme chord ratios (e.g. 1e-160 : 1e160).
    /// Clean-room implementation from Barry and Goldman (SIGGRAPH 1988) and Yuksel, Schaefer, and Keyser (CAD 2011).
    /// </summary>
    public class CatmullRomCurve3 : IParametricCurve3d
    {
        /// <summary> Hard upper bound on output points for uniform sampling and <see cref="ToPolyLine3d"/>. </summary>
        public const int MaxUniformOutputSamples = 1_000_000;

        const int MaxAdaptiveDepth = 24;

        static readonly double[] GlNodes = {
            -0.96028985649753623, -0.79666647741362674, -0.52553240991632899, -0.18343464249564980,
             0.18343464249564980,  0.52553240991632899,  0.79666647741362674,  0.96028985649753623
        };
        static readonly double[] GlWeights = {
            0.10122853629037626, 0.22238103445337447, 0.31370664587788729, 0.36268378337836198,
            0.36268378337836198, 0.31370664587788729, 0.22238103445337447, 0.10122853629037626
        };

        readonly struct SegmentData
        {
            public readonly Vector3d P1;
            public readonly Vector3d P2;
            public readonly Vector3d C1;
            public readonly Vector3d C2;
            public readonly Vector3d C3;
            public readonly int ScaleExp;
            public readonly bool IsConstant;

            public SegmentData(Vector3d p1, Vector3d p2, Vector3d c1, Vector3d c2, Vector3d c3, int scaleExp, bool isConstant)
            {
                P1 = p1; P2 = p2; C1 = c1; C2 = c2; C3 = c3; ScaleExp = scaleExp; IsConstant = isConstant;
            }
        }

        Vector3d[] controlPoints;
        readonly bool closed;
        readonly CatmullRomParameterization parameterization;
        SegmentData[] segments;

        readonly object arcLengthLock = new object();
        double[]? segmentArcOffsets;
        double cachedArcLength = -1.0;

        /// <summary> Read-only view of the interpolated control points. </summary>
        public IReadOnlyList<Vector3d> ControlPoints { get; private set; }

        /// <summary> True if the curve forms a closed loop. </summary>
        public bool IsClosed => closed;

        /// <summary> Knot parameterization mode. </summary>
        public CatmullRomParameterization Parameterization => parameterization;

        /// <summary> Number of cubic segments (<c>ControlPoints.Count - 1</c> if open, <c>ControlPoints.Count</c> if closed). </summary>
        public int SegmentCount => segments.Length;

        /// <inheritdoc />
        public double ParamLength => segments.Length;

        /// <inheritdoc />
        public bool HasArcLength => true;

        /// <summary>
        /// Total arc length computed via single-panel 8-point Gauss-Legendre quadrature per cubic segment
        /// (may lose precision on extreme chord ratios with sharp loops).
        /// </summary>
        public double ArcLength
        {
            get {
                EnsureArcLengthCache();
                return cachedArcLength;
            }
        }

        /// <summary>
        /// Constructs a 3D Catmull-Rom spline interpolating <paramref name="controlPoints"/>.
        /// Parameter domain is <c>[0, SegmentCount]</c>, where segment <c>i</c> spans <c>[i, i + 1]</c>.
        /// </summary>
        public CatmullRomCurve3(
            IReadOnlyList<Vector3d> controlPoints,
            bool closed = false,
            CatmullRomParameterization parameterization = CatmullRomParameterization.Centripetal)
        {
            if (controlPoints == null) throw new ArgumentNullException(nameof(controlPoints));
            if (controlPoints.Count < 2)
                throw new ArgumentException("CatmullRomCurve3 requires at least 2 control points.", nameof(controlPoints));
            if (parameterization != CatmullRomParameterization.Uniform &&
                parameterization != CatmullRomParameterization.Centripetal &&
                parameterization != CatmullRomParameterization.Chordal)
                throw new ArgumentOutOfRangeException(nameof(parameterization), "Unknown CatmullRomParameterization value.");

            var pts = new Vector3d[controlPoints.Count];
            for (int i = 0; i < pts.Length; ++i) {
                Vector3d p = controlPoints[i];
                if (!p.IsFinite)
                    throw new ArgumentException("Control points must be finite.", nameof(controlPoints));
                pts[i] = p;
            }

            this.controlPoints = pts;
            this.closed = closed;
            this.parameterization = parameterization;
            this.ControlPoints = new ReadOnlyCollection<Vector3d>(this.controlPoints);
            this.segments = BuildSegments(pts, closed, parameterization);
        }

        CatmullRomCurve3(Vector3d[] pts, bool closed, CatmullRomParameterization parameterization, SegmentData[] segments)
        {
            this.controlPoints = pts;
            this.closed = closed;
            this.parameterization = parameterization;
            this.ControlPoints = new ReadOnlyCollection<Vector3d>(this.controlPoints);
            this.segments = segments;
        }

        static SegmentData[] BuildSegments(Vector3d[] pts, bool closed, CatmullRomParameterization mode)
        {
            int n = pts.Length;
            int segCount = closed ? n : n - 1;
            var segs = new SegmentData[segCount];

            for (int i = 0; i < segCount; ++i) {
                Vector3d p1 = pts[i];
                Vector3d p2 = closed ? pts[(i + 1) % n] : pts[i + 1];

                SafeSub(p2, p1, out Vector3d e1S, out double l1, out int e1Exp);
                if (!(l1 > 0.0)) {
                    segs[i] = new SegmentData(p1, p2, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, 0, isConstant: true);
                    continue;
                }

                Vector3d e0S, e2S;
                double l0, l2;
                int e0Exp, e2Exp;

                if (closed) {
                    Vector3d p0 = pts[(i - 1 + n) % n];
                    Vector3d p3 = pts[(i + 2) % n];
                    SafeSub(p1, p0, out e0S, out l0, out e0Exp);
                    SafeSub(p3, p2, out e2S, out l2, out e2Exp);
                } else {
                    if (i == 0) {
                        // Local relative reflection (no absolute 2*P1 - P2 phantom point).
                        e0S = e1S; l0 = l1; e0Exp = e1Exp;
                    } else {
                        SafeSub(p1, pts[i - 1], out e0S, out l0, out e0Exp);
                    }
                    if (i == n - 2) {
                        // Local relative reflection (no absolute 2*P2 - P1 phantom point).
                        e2S = e1S; l2 = l1; e2Exp = e1Exp;
                    } else {
                        SafeSub(pts[i + 2], p2, out e2S, out l2, out e2Exp);
                    }
                }

                // Knot intervals as (mantissa, binaryExponent) to prevent underflow/overflow at 1e-160:1e160 ratios.
                ComputeKnotInterval(l0, e0Exp, mode, out double dt0M, out int dt0E);
                ComputeKnotInterval(l1, e1Exp, mode, out double dt1M, out int dt1E);
                ComputeKnotInterval(l2, e2Exp, mode, out double dt2M, out int dt2E);

                // Exact Barry-Goldman tangent vectors m1 = C'(0+), m2 = C'(1-) wrt local s in [0, 1]:
                //   m1 = (dt1^2 / (dt0 * (dt0 + dt1))) * e0 + (dt0 / (dt0 + dt1)) * e1
                //   m2 = (dt2 / (dt1 + dt2)) * e1 + (dt1^2 / (dt2 * (dt1 + dt2))) * e2
                ComputeLeftTangentTerm(e0S, e0Exp, dt0M, dt0E, dt1M, dt1E,
                    out Vector3d t0A, out int t0AExp, out double w1FromE1);
                ComputeLeftTangentTerm(e2S, e2Exp, dt2M, dt2E, dt1M, dt1E,
                    out Vector3d t2B, out int t2BExp, out double w2FromE1);

                // Determine a single common binary exponent for (e1, m1, m2) without overflow.
                int segExp = e1Exp;
                if (MaxAbsComponent(t0A) > 0.0 && t0AExp > segExp) segExp = t0AExp;
                if (MaxAbsComponent(t2B) > 0.0 && t2BExp > segExp) segExp = t2BExp;

                Vector3d e1N = ScaleVec(e1S, e1Exp - segExp);
                Vector3d m1 = ScaleVec(t0A, t0AExp - segExp) + w1FromE1 * e1N;
                Vector3d m2 = w2FromE1 * e1N + ScaleVec(t2B, t2BExp - segExp);

                // Normalize polynomial coefficients so max(|c1|, |c2|, |c3|) is well-scaled.
                Vector3d c1 = m1;
                Vector3d c2 = 3.0 * e1N - 2.0 * m1 - m2;
                Vector3d c3 = m1 + m2 - 2.0 * e1N;

                double maxC = Math.Max(MaxAbsComponent(c1), Math.Max(MaxAbsComponent(c2), MaxAbsComponent(c3)));
                if (maxC > 0.0 && MathUtil.IsFinite(maxC)) {
                    int ce = GetBinaryExponent(maxC);
                    if (ce != 0) {
                        c1 = ScaleVec(c1, -ce);
                        c2 = ScaleVec(c2, -ce);
                        c3 = ScaleVec(c3, -ce);
                        segExp += ce;
                    }
                }

                segs[i] = new SegmentData(p1, p2, c1, c2, c3, segExp, isConstant: false);
            }
            return segs;
        }

        static void ComputeKnotInterval(double length, int exp, CatmullRomParameterization mode, out double mant, out int dtExp)
        {
            if (!(length > 0.0)) {
                mant = 0.0;
                dtExp = 0;
                return;
            }
            if (mode == CatmullRomParameterization.Uniform) {
                mant = 1.0;
                dtExp = 0;
            } else if (mode == CatmullRomParameterization.Chordal) {
                int le = GetBinaryExponent(length);
                mant = CoreMath.Ldexp(length, -le);
                dtExp = exp + le;
            } else {
                // Centripetal: sqrt(length * 2^exp) = sqrt(length * 2^(exp & 1)) * 2^(exp >> 1)
                int halfExp = exp >> 1;
                double s = Math.Sqrt(CoreMath.Ldexp(length, exp & 1));
                int se = GetBinaryExponent(s);
                mant = CoreMath.Ldexp(s, -se);
                dtExp = halfExp + se;
            }
        }

        static void ComputeLeftTangentTerm(
            Vector3d eAdjS, int eAdjExp,
            double dtAdjM, int dtAdjE,
            double dt1M, int dt1E,
            out Vector3d adjTermScaled, out int adjTermExp,
            out double wE1)
        {
            if (!(dtAdjM > 0.0) || !(MaxAbsComponent(eAdjS) > 0.0)) {
                adjTermScaled = Vector3d.Zero;
                adjTermExp = 0;
                wE1 = 1.0;
                return;
            }

            // Compute sum = dtAdj + dt1 safely in the larger exponent.
            double sumM;
            int sumE;
            if (dtAdjE >= dt1E) {
                sumM = dtAdjM + CoreMath.Ldexp(dt1M, dt1E - dtAdjE);
                sumE = dtAdjE;
            } else {
                sumM = dt1M + CoreMath.Ldexp(dtAdjM, dtAdjE - dt1E);
                sumE = dt1E;
            }

            wE1 = CoreMath.Ldexp(dtAdjM / sumM, dtAdjE - sumE);

            double coef = (dt1M * dt1M) / (dtAdjM * sumM);
            int ce = GetBinaryExponent(coef);
            double cMant = CoreMath.Ldexp(coef, -ce);
            adjTermScaled = cMant * eAdjS;
            adjTermExp = 2 * dt1E - dtAdjE - sumE + eAdjExp + ce;
        }

        void ResolveParameter(double t, out int segIdx, out double s)
        {
            if (!MathUtil.IsFinite(t))
                throw new ArgumentOutOfRangeException(nameof(t), "Parameter t must be finite.");

            int segCount = segments.Length;
            if (closed) {
                double wrapped = t - Math.Floor(t / segCount) * segCount;
                if (wrapped < 0.0 || wrapped >= segCount)
                    wrapped = 0.0;
                segIdx = (int)Math.Floor(wrapped);
                if (segIdx >= segCount) segIdx = 0;
                s = wrapped - segIdx;
            } else {
                if (t <= 0.0) {
                    segIdx = 0;
                    s = 0.0;
                } else if (t >= segCount) {
                    segIdx = segCount - 1;
                    s = 1.0;
                } else {
                    segIdx = (int)Math.Floor(t);
                    if (segIdx >= segCount) segIdx = segCount - 1;
                    s = t - segIdx;
                }
            }
        }

        static Vector3d EvaluateOffsetScaled(in SegmentData seg, double s)
        {
            return s * (seg.C1 + s * (seg.C2 + s * seg.C3));
        }

        static Vector3d EvaluateWorldPosition(in SegmentData seg, double s)
        {
            if (seg.IsConstant || s == 0.0) return seg.P1;
            if (s == 1.0) return seg.P2;
            Vector3d offS = EvaluateOffsetScaled(in seg, s);
            Vector3d delta = ScaleVec(offS, seg.ScaleExp);
            Vector3d res = seg.P1 + delta;
            if (res.IsFinite) return res;
            // Handle opposite-sign cancellation near +/-double.MaxValue.
            double mP1 = MaxAbsComponent(seg.P1);
            int pExp = mP1 > 0.0 ? GetBinaryExponent(mP1) : 0;
            int commonExp = Math.Max(pExp, seg.ScaleExp);
            Vector3d sum = ScaleVec(seg.P1, -commonExp) + ScaleVec(offS, seg.ScaleExp - commonExp);
            return ScaleVec(sum, commonExp);
        }

        /// <summary> Evaluates the curve position at parameter <paramref name="t"/> in [0, SegmentCount]. </summary>
        public Vector3d Position(double t)
        {
            ResolveParameter(t, out int i, out double s);
            return EvaluateWorldPosition(in segments[i], s);
        }

        /// <summary> Evaluates the analytic first derivative dC/dt at parameter <paramref name="t"/>. </summary>
        public Vector3d Derivative1(double t)
        {
            ResolveParameter(t, out int i, out double s);
            ref readonly SegmentData seg = ref segments[i];
            if (seg.IsConstant) return Vector3d.Zero;
            Vector3d d1S = seg.C1 + s * (2.0 * seg.C2 + 3.0 * s * seg.C3);
            return ScaleVec(d1S, seg.ScaleExp);
        }

        /// <summary> Evaluates the analytic second derivative d2C/dt2 at parameter <paramref name="t"/>. </summary>
        public Vector3d Derivative2(double t)
        {
            ResolveParameter(t, out int i, out double s);
            ref readonly SegmentData seg = ref segments[i];
            if (seg.IsConstant) return Vector3d.Zero;
            Vector3d d2S = 2.0 * seg.C2 + 6.0 * s * seg.C3;
            return ScaleVec(d2S, seg.ScaleExp);
        }

        /// <summary> Evaluates the analytic third derivative d3C/dt3 at parameter <paramref name="t"/>. </summary>
        public Vector3d Derivative3(double t)
        {
            ResolveParameter(t, out int i, out double s);
            ref readonly SegmentData seg = ref segments[i];
            if (seg.IsConstant) return Vector3d.Zero;
            return ScaleVec(6.0 * seg.C3, seg.ScaleExp);
        }

        /// <summary> Evaluates the unit tangent vector at parameter <paramref name="t"/>. </summary>
        public Vector3d Tangent(double t)
        {
            ResolveParameter(t, out int i, out double s);
            ref readonly SegmentData seg = ref segments[i];
            if (seg.IsConstant) return Vector3d.Zero;
            Vector3d d1S = seg.C1 + s * (2.0 * seg.C2 + 3.0 * s * seg.C3);
            return SafeNormalize(d1S, out _);
        }

        /// <summary> Evaluates the unsigned scalar curvature |C' x C''| / |C'|^3 at parameter <paramref name="t"/>. </summary>
        public double Curvature(double t)
        {
            ResolveParameter(t, out int i, out double s);
            ref readonly SegmentData seg = ref segments[i];
            if (seg.IsConstant) return 0.0;
            Vector3d d1 = seg.C1 + s * (2.0 * seg.C2 + 3.0 * s * seg.C3);
            Vector3d d2 = 2.0 * seg.C2 + 6.0 * s * seg.C3;
            double m1 = MaxAbsComponent(d1);
            double m2 = MaxAbsComponent(d2);
            if (!(m1 > 0.0) || !(m2 > 0.0)) return 0.0;
            int e1 = GetBinaryExponent(m1);
            int e2 = GetBinaryExponent(m2);
            Vector3d u1 = ScaleVec(d1, -e1);
            Vector3d u2 = ScaleVec(d2, -e2);
            double l1 = SafeLength(u1);
            double lc = SafeLength(u1.Cross(u2));
            if (!(lc > 0.0) || !(l1 > 0.0)) return 0.0;
            return CoreMath.Ldexp(lc / (l1 * l1 * l1), e2 - 2 * e1 - seg.ScaleExp);
        }

        /// <summary> Evaluates the signed torsion ((C' x C'') . C''') / |C' x C''|^2 at parameter <paramref name="t"/>. </summary>
        public double Torsion(double t)
        {
            ResolveParameter(t, out int i, out double s);
            ref readonly SegmentData seg = ref segments[i];
            if (seg.IsConstant) return 0.0;
            Vector3d d1 = seg.C1 + s * (2.0 * seg.C2 + 3.0 * s * seg.C3);
            Vector3d d2 = 2.0 * seg.C2 + 6.0 * s * seg.C3;
            Vector3d d3 = 6.0 * seg.C3;
            double m1 = MaxAbsComponent(d1);
            double m2 = MaxAbsComponent(d2);
            double m3 = MaxAbsComponent(d3);
            if (!(m1 > 0.0) || !(m2 > 0.0) || !(m3 > 0.0)) return 0.0;
            int e1 = GetBinaryExponent(m1);
            int e2 = GetBinaryExponent(m2);
            int e3 = GetBinaryExponent(m3);
            Vector3d u1 = ScaleVec(d1, -e1);
            Vector3d u2 = ScaleVec(d2, -e2);
            Vector3d u3 = ScaleVec(d3, -e3);
            double l1 = SafeLength(u1);
            double l2 = SafeLength(u2);
            Vector3d c = u1.Cross(u2);
            double lc = SafeLength(c);
            if (!(lc > 1e-13 * l1 * l2)) return 0.0;
            return CoreMath.Ldexp(c.Dot(u3) / (lc * lc), e3 - e1 - e2 - seg.ScaleExp);
        }

        /// <summary> Uniformly samples <paramref name="sampleCount"/> vertices over [0, SegmentCount]. </summary>
        public PolyLine3d SampleUniform(int sampleCount)
        {
            if (sampleCount < 2 || sampleCount > MaxUniformOutputSamples)
                throw new ArgumentOutOfRangeException(nameof(sampleCount), $"sampleCount must be in [2, {MaxUniformOutputSamples}].");

            var line = new PolyLine3d();
            double len = segments.Length;
            int last = sampleCount - 1;
            for (int i = 0; i < sampleCount; ++i) {
                double t = (i == last) ? (closed ? 0.0 : len) : (len * i) / last;
                line.AppendVertex(Position(t));
            }
            return line;
        }

        /// <summary> Converts the spline to a polyline with <paramref name="samplesPerSegment"/> subdivisions per segment. </summary>
        public PolyLine3d ToPolyLine3d(int samplesPerSegment = 16)
        {
            if (samplesPerSegment < 1)
                throw new ArgumentOutOfRangeException(nameof(samplesPerSegment), "samplesPerSegment must be at least 1.");
            long total = 1L + (long)segments.Length * samplesPerSegment;
            if (total > MaxUniformOutputSamples)
                throw new ArgumentOutOfRangeException(nameof(samplesPerSegment), $"Total sample count {total} exceeds MaxUniformOutputSamples ({MaxUniformOutputSamples}).");

            var line = new PolyLine3d();
            line.AppendVertex(controlPoints[0]);
            for (int si = 0; si < segments.Length; ++si) {
                ref readonly SegmentData seg = ref segments[si];
                for (int j = 1; j <= samplesPerSegment; ++j) {
                    double s = (double)j / samplesPerSegment;
                    line.AppendVertex(EvaluateWorldPosition(in seg, s));
                }
            }
            return line;
        }

        /// <summary>
        /// Adaptively tessellates the spline in local segment-relative scaled coordinates to meet
        /// chord-distance and tangent-angle error bounds (capped at <paramref name="maxSamples"/> vertices).
        /// </summary>
        public PolyLine3d SampleAdaptive(double maxChordError, double maxAngleDegrees = 15.0, int maxSamples = MaxUniformOutputSamples)
        {
            if (!(maxChordError > 0.0) || !MathUtil.IsFinite(maxChordError))
                throw new ArgumentOutOfRangeException(nameof(maxChordError), "maxChordError must be strictly positive and finite.");
            if (!(maxAngleDegrees > 0.0) || maxAngleDegrees > 180.0 || !MathUtil.IsFinite(maxAngleDegrees))
                throw new ArgumentOutOfRangeException(nameof(maxAngleDegrees), "maxAngleDegrees must be in (0, 180].");
            if (maxSamples < 2 || maxSamples > MaxUniformOutputSamples)
                throw new ArgumentOutOfRangeException(nameof(maxSamples), $"maxSamples must be in [2, {MaxUniformOutputSamples}].");

            double cosTol = CoreMath.Cos(maxAngleDegrees * MathUtil.Deg2Rad);
            int segCount = segments.Length;
            var line = new PolyLine3d();

            if (segCount + 1 >= maxSamples) {
                int last = maxSamples - 1;
                for (int i = 0; i < maxSamples; ++i) {
                    int idx = (int)(((long)i * segCount) / last);
                    line.AppendVertex(idx == segCount ? (closed ? controlPoints[0] : controlPoints[controlPoints.Length - 1]) : controlPoints[idx]);
                }
                return line;
            }

            line.AppendVertex(controlPoints[0]);
            var stack = new Stack<AdaptiveSpan>();
            for (int si = segCount - 1; si >= 0; --si) {
                ref readonly SegmentData seg = ref segments[si];
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = seg.IsConstant ? Vector3d.Zero : EvaluateOffsetScaled(in seg, 1.0);
                Vector3d t0 = seg.IsConstant ? Vector3d.Zero : SafeNormalize(seg.C1, out _);
                Vector3d t1 = seg.IsConstant ? Vector3d.Zero : SafeNormalize(seg.C1 + 2.0 * seg.C2 + 3.0 * seg.C3, out _);
                stack.Push(new AdaptiveSpan(si, 0.0, 1.0, p0, t0, p1, t1, 0));
            }

            int emitted = 1;
            while (stack.Count > 0) {
                AdaptiveSpan sp = stack.Pop();
                bool canSplit = !segments[sp.SegIdx].IsConstant && sp.Depth < MaxAdaptiveDepth && ((long)emitted + stack.Count + 1L) < maxSamples;
                ref readonly SegmentData seg = ref segments[sp.SegIdx];
                double sm = 0.5 * (sp.S0 + sp.S1);
                bool split = false;
                Vector3d pm = Vector3d.Zero;
                Vector3d tm = Vector3d.Zero;

                if (canSplit && sm > sp.S0 && sm < sp.S1) {
                    double localTol = CoreMath.Ldexp(maxChordError, -seg.ScaleExp);
                    pm = EvaluateOffsetScaled(in seg, sm);
                    Vector3d dm = seg.C1 + sm * (2.0 * seg.C2 + 3.0 * sm * seg.C3);
                    tm = SafeNormalize(dm, out _);

                    bool angleFail = false;
                    if (sp.T0 != Vector3d.Zero && sp.T1 != Vector3d.Zero && sp.T0.Dot(sp.T1) < cosTol)
                        angleFail = true;
                    else if (tm != Vector3d.Zero &&
                             ((sp.T0 != Vector3d.Zero && sp.T0.Dot(tm) < cosTol) ||
                              (sp.T1 != Vector3d.Zero && tm.Dot(sp.T1) < cosTol)))
                        angleFail = true;

                    if (angleFail) {
                        split = true;
                    } else if (PointToSegmentDistance(pm, sp.P0, sp.P1) > localTol) {
                        split = true;
                    } else {
                        Vector3d pq1 = EvaluateOffsetScaled(in seg, 0.5 * (sp.S0 + sm));
                        Vector3d pq3 = EvaluateOffsetScaled(in seg, 0.5 * (sm + sp.S1));
                        if (PointToSegmentDistance(pq1, sp.P0, sp.P1) > localTol ||
                            PointToSegmentDistance(pq3, sp.P0, sp.P1) > localTol)
                            split = true;
                    }
                }

                if (split) {
                    stack.Push(new AdaptiveSpan(sp.SegIdx, sm, sp.S1, pm, tm, sp.P1, sp.T1, sp.Depth + 1));
                    stack.Push(new AdaptiveSpan(sp.SegIdx, sp.S0, sm, sp.P0, sp.T0, pm, tm, sp.Depth + 1));
                } else {
                    line.AppendVertex(EvaluateWorldPosition(in seg, sp.S1));
                    emitted++;
                }
            }

            return line;
        }

        readonly struct AdaptiveSpan
        {
            public readonly int SegIdx;
            public readonly double S0, S1;
            public readonly Vector3d P0, T0, P1, T1;
            public readonly int Depth;
            public AdaptiveSpan(int segIdx, double s0, double s1, Vector3d p0, Vector3d t0, Vector3d p1, Vector3d t1, int depth)
            {
                SegIdx = segIdx; S0 = s0; S1 = s1; P0 = p0; T0 = t0; P1 = p1; T1 = t1; Depth = depth;
            }
        }

        void EnsureArcLengthCache()
        {
            if (segmentArcOffsets != null && cachedArcLength >= 0.0)
                return;
            lock (arcLengthLock) {
                if (segmentArcOffsets != null && cachedArcLength >= 0.0)
                    return;
                var offsets = new double[segments.Length + 1];
                double sum = 0.0;
                for (int i = 0; i < segments.Length; ++i) {
                    sum += IntegrateSegmentLength(in segments[i], 0.0, 1.0);
                    offsets[i + 1] = sum;
                }
                segmentArcOffsets = offsets;
                cachedArcLength = sum;
            }
        }

        // Single-panel 8-point Gauss-Legendre quadrature per cubic segment (accurate on smooth spans;
        // highly asymmetric chord ratios with sharp loops may lose precision relative to subdivided quadrature).
        static double IntegrateSegmentLength(in SegmentData seg, double s0, double s1)
        {
            if (seg.IsConstant) return 0.0;
            double mid = 0.5 * (s0 + s1);
            double half = 0.5 * (s1 - s0);
            double sum = 0.0;
            for (int i = 0; i < GlNodes.Length; ++i) {
                double s = mid + half * GlNodes[i];
                Vector3d d1 = seg.C1 + s * (2.0 * seg.C2 + 3.0 * s * seg.C3);
                sum += GlWeights[i] * SafeLength(d1);
            }
            return CoreMath.Ldexp(half * sum, seg.ScaleExp);
        }

        /// <inheritdoc />
        public Vector3d SampleT(double t)
        {
            return Position(t);
        }

        /// <inheritdoc />
        public Vector3d TangentT(double t)
        {
            return Tangent(t);
        }

        /// <inheritdoc />
        public Vector3d SampleArcLength(double a)
        {
            EnsureArcLengthCache();
            if (!MathUtil.IsFinite(a))
                throw new ArgumentOutOfRangeException(nameof(a), "Arc length must be finite.");
            if (cachedArcLength <= 0.0)
                return controlPoints[0];

            double[] offsets = segmentArcOffsets!;
            double target = a;
            if (closed) {
                target -= Math.Floor(target / cachedArcLength) * cachedArcLength;
                if (target < 0.0 || target >= cachedArcLength) target = 0.0;
            } else {
                target = MathUtil.Clamp(target, 0.0, cachedArcLength);
            }

            int loIdx = 0;
            int hiIdx = offsets.Length - 1;
            while (loIdx + 1 < hiIdx) {
                int midIdx = loIdx + ((hiIdx - loIdx) >> 1);
                if (offsets[midIdx] <= target) loIdx = midIdx;
                else hiIdx = midIdx;
            }

            ref readonly SegmentData seg = ref segments[loIdx];
            double targetInSeg = target - offsets[loIdx];
            double lo = 0.0, hi = 1.0;
            for (int iter = 0; iter < 52; ++iter) {
                double mid = 0.5 * (lo + hi);
                if (mid == lo || mid == hi) break;
                if (IntegrateSegmentLength(in seg, 0.0, mid) < targetInSeg) lo = mid;
                else hi = mid;
            }
            return EvaluateWorldPosition(in seg, 0.5 * (lo + hi));
        }

        /// <inheritdoc />
        public void Reverse()
        {
            int n = controlPoints.Length;
            var rev = new Vector3d[n];
            if (closed) {
                // Keep P[0] as the loop start so t = 0 stays anchored at the same vertex.
                rev[0] = controlPoints[0];
                for (int i = 1; i < n; ++i)
                    rev[i] = controlPoints[n - i];
            } else {
                for (int i = 0; i < n; ++i)
                    rev[i] = controlPoints[n - 1 - i];
            }
            controlPoints = rev;
            ControlPoints = new ReadOnlyCollection<Vector3d>(controlPoints);
            segments = BuildSegments(controlPoints, closed, parameterization);
            lock (arcLengthLock) {
                segmentArcOffsets = null;
                cachedArcLength = -1.0;
            }
        }

        /// <inheritdoc />
        public IParametricCurve3d Clone()
        {
            return new CatmullRomCurve3(
                (Vector3d[])controlPoints.Clone(),
                closed,
                parameterization,
                (SegmentData[])segments.Clone());
        }

        static double PointToSegmentDistance(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double mAB = MaxAbsComponent(ab);
            if (!(mAB > 0.0))
                return SafeLength(p - a);
            int e = GetBinaryExponent(mAB);
            Vector3d abS = ScaleVec(ab, -e);
            Vector3d apS = ScaleVec(p - a, -e);
            double t = apS.Dot(abS) / abS.Dot(abS);
            t = MathUtil.Clamp(t, 0.0, 1.0);
            Vector3d proj = a + t * ab;
            return SafeLength(p - proj);
        }

        static void SafeSub(Vector3d b, Vector3d a, out Vector3d scaled, out double length, out int scaleExp)
        {
            double maxComp = Math.Max(
                Math.Max(Math.Abs(b.x), Math.Abs(a.x)),
                Math.Max(Math.Max(Math.Abs(b.y), Math.Abs(a.y)), Math.Max(Math.Abs(b.z), Math.Abs(a.z))));
            if (!(maxComp > 0.0) || !MathUtil.IsFinite(maxComp)) {
                scaled = Vector3d.Zero;
                length = 0.0;
                scaleExp = 0;
                return;
            }
            int e = GetBinaryExponent(maxComp);
            double dx = CoreMath.Ldexp(b.x, -e) - CoreMath.Ldexp(a.x, -e);
            double dy = CoreMath.Ldexp(b.y, -e) - CoreMath.Ldexp(a.y, -e);
            double dz = CoreMath.Ldexp(b.z, -e) - CoreMath.Ldexp(a.z, -e);
            double dMax = Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz)));
            if (!(dMax > 0.0)) {
                scaled = Vector3d.Zero;
                length = 0.0;
                scaleExp = 0;
                return;
            }
            int de = GetBinaryExponent(dMax);
            scaled = new Vector3d(CoreMath.Ldexp(dx, -de), CoreMath.Ldexp(dy, -de), CoreMath.Ldexp(dz, -de));
            length = Math.Sqrt(scaled.x * scaled.x + scaled.y * scaled.y + scaled.z * scaled.z);
            scaleExp = e + de;
        }

        static double MaxAbsComponent(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static Vector3d ScaleVec(Vector3d v, int exp)
        {
            if (exp == 0) return v;
            return new Vector3d(CoreMath.Ldexp(v.x, exp), CoreMath.Ldexp(v.y, exp), CoreMath.Ldexp(v.z, exp));
        }

        static int GetBinaryExponent(double x)
        {
            ulong bits = (ulong)BitConverter.DoubleToInt64Bits(x);
            int rawExp = (int)((bits >> 52) & 0x7FFUL);
            if (rawExp != 0)
                return rawExp - 1023;
            ulong mant = bits & ((1UL << 52) - 1);
            if (mant == 0) return 0;
            int exp = -1022;
            while ((mant & (1UL << 52)) == 0) {
                mant <<= 1;
                exp--;
            }
            return exp;
        }

        static double SafeLength(Vector3d v)
        {
            double maxAbs = MaxAbsComponent(v);
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs))
                return 0.0;
            int e = GetBinaryExponent(maxAbs);
            Vector3d s = ScaleVec(v, -e);
            return CoreMath.Ldexp(Math.Sqrt(s.x * s.x + s.y * s.y + s.z * s.z), e);
        }

        static Vector3d SafeNormalize(Vector3d v, out double length)
        {
            double maxAbs = MaxAbsComponent(v);
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs)) {
                length = 0.0;
                return Vector3d.Zero;
            }
            int e = GetBinaryExponent(maxAbs);
            Vector3d s = ScaleVec(v, -e);
            double sLen = Math.Sqrt(s.x * s.x + s.y * s.y + s.z * s.z);
            length = CoreMath.Ldexp(sLen, e);
            if (!(sLen > 0.0) || !MathUtil.IsFinite(sLen))
                return Vector3d.Zero;
            return new Vector3d(s.x / sLen, s.y / sLen, s.z / sLen);
        }
    }
}
